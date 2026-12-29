/*
 * 250 Hz fixed-point attitude, auto-zeroing gyro bias, vibration RMS / surface classifier,
 * directional bump detector, and lift detector for QMI8658.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_filter.h"

#include <stdlib.h>
#include <string.h>

#include "portable_util.h"

/* Detection thresholds (tuned for 250 Hz QMI8658). */
#define IMU_STILL_ACC_TOL_MG   65   /* | |a| - 1000 | < 65 mg counts as still */
#define IMU_STILL_GYR_MAX_DDPS 120  /* < 12 dps counts as still */
#define IMU_CAL_LOCK_SAMPLES   75U  /* ~0.3 s quiet to lock gyro bias */
#define IMU_BUMP_THRESH_MG     340U /* High-pass shock spike threshold */
#define IMU_BUMP_COOLDOWN_MS   450U
#define IMU_LIFT_MAG_MG        680U /* |a| < 0.68 g freefall/lift threshold */
#define IMU_LIFT_STREAK_MIN    12U  /* ~48 ms continuous low-g */
#define IMU_LIFT_COOLDOWN_MS   1800U
#define IMU_STALE_MS           1000U
#define IMU_HIST_DECIM         8U   /* 250 Hz / 8 = 31.25 Hz seismograph */

static const char *const surface_names[MOUSE_SURF_COUNT] = {
	[MOUSE_SURF_STILL] = "still",
	[MOUSE_SURF_SMOOTH] = "smooth",
	[MOUSE_SURF_ROUGH] = "rough",
	[MOUSE_SURF_BUMP] = "bump",
	[MOUSE_SURF_LIFTED] = "lifted",
};

static const char *const bump_dir_names[MOUSE_BUMP_COUNT] = {
	[MOUSE_BUMP_NONE] = "none",
	[MOUSE_BUMP_FRONT] = "front",
	[MOUSE_BUMP_REAR] = "rear",
	[MOUSE_BUMP_LEFT] = "left",
	[MOUSE_BUMP_RIGHT] = "right",
	[MOUSE_BUMP_VERT] = "vert",
};

const char *mouse_surface_name(enum mouse_surface_state s)
{
	if ((unsigned int)s >= (unsigned int)MOUSE_SURF_COUNT) {
		return "still";
	}
	return surface_names[s];
}

const char *mouse_bump_dir_name(enum mouse_bump_dir d)
{
	if ((unsigned int)d >= (unsigned int)MOUSE_BUMP_COUNT) {
		return "none";
	}
	return bump_dir_names[d];
}

uint32_t mouse_imu_isqrt32(uint32_t x)
{
	uint32_t op = x;
	uint32_t res = 0U;
	uint32_t one = 1UL << 30;
	while (one > op) {
		one >>= 2;
	}
	while (one != 0U) {
		if (op >= (res + one)) {
			op -= res + one;
			res = (res >> 1) + one;
		} else {
			res >>= 1;
		}
		one >>= 2;
	}
	return res;
}

/*
 * Fast integer quadrant-accurate atan2 in tenths of a degree (-1800..+1800).
 * Uses octant reduction with atan(r) ~= r * (450 + 157 * (1 - r)) (max error < 0.3 deg).
 */
int16_t mouse_imu_atan2_ddeg(int32_t y, int32_t x)
{
	if ((x == 0) && (y == 0)) {
		return 0;
	}
	const int64_t ax = (x < 0) ? -(int64_t)x : (int64_t)x;
	const int64_t ay = (y < 0) ? -(int64_t)y : (int64_t)y;
	const int64_t mn = (ax < ay) ? ax : ay;
	const int64_t mx = (ax < ay) ? ay : ax;

	/* r in Q10 (0..1024). */
	const int32_t r = (int32_t)((mn << 10) / mx);
	int32_t ang = (int32_t)(((int64_t)r * (450 + (((1024 - r) * 157) >> 10))) >> 10);

	if (ay > ax) {
		ang = 900 - ang;
	}
	if (x < 0) {
		ang = 1800 - ang;
	}
	if (y < 0) {
		ang = -ang;
	}
	return (int16_t)ang;
}

static int32_t wrap_ddeg_q8(int32_t a_q8)
{
	const int32_t half = 1800 * 256;
	const int32_t full = 3600 * 256;
	while (a_q8 > half) {
		a_q8 -= full;
	}
	while (a_q8 < -half) {
		a_q8 += full;
	}
	return a_q8;
}

void mouse_imu_filter_init(struct mouse_imu_filter *f)
{
	if (f == NULL) {
		return;
	}
	memset(f, 0, sizeof(*f));
}

static enum mouse_surface_state classify_surface(const struct mouse_imu_filter *f, uint32_t now_ms)
{
	if ((f->last_lift_ms != 0U) && ((uint32_t)(now_ms - f->last_lift_ms) < 1200U)) {
		return MOUSE_SURF_LIFTED;
	}
	if ((f->last_bump_ms != 0U) && ((uint32_t)(now_ms - f->last_bump_ms) < 900U)) {
		return MOUSE_SURF_BUMP;
	}
	if (f->vib_rms_mg >= 95U) {
		return MOUSE_SURF_ROUGH;
	}
	if (f->vib_rms_mg >= 22U) {
		return MOUSE_SURF_SMOOTH;
	}
	return MOUSE_SURF_STILL;
}

void mouse_imu_filter_update(struct mouse_imu_filter *f, int16_t ax_mg, int16_t ay_mg,
			     int16_t az_mg, int16_t gx_ddps, int16_t gy_ddps, int16_t gz_ddps,
			     uint16_t dt_ms, uint32_t now_ms, struct mouse_imu_events *ev)
{
	if (ev != NULL) {
		memset(ev, 0, sizeof(*ev));
	}
	if (f == NULL) {
		return;
	}

	const uint16_t dt = (uint16_t)MOUSE_CLAMP(dt_ms, 1U, 50U);

	f->ax_mg = ax_mg;
	f->ay_mg = ay_mg;
	f->az_mg = az_mg;
	f->gx_ddps = gx_ddps;
	f->gy_ddps = gy_ddps;
	f->gz_ddps = gz_ddps;
	f->last_sample_ms = now_ms;

	/* Total acceleration magnitude (mg). */
	const uint64_t a2 = ((uint64_t)((int64_t)ax_mg * ax_mg)) +
			    ((uint64_t)((int64_t)ay_mg * ay_mg)) +
			    ((uint64_t)((int64_t)az_mg * az_mg));
	const uint32_t a_mag = mouse_imu_isqrt32((a2 > UINT32_MAX) ? UINT32_MAX : (uint32_t)a2);
	const int32_t a_err = abs((int32_t)a_mag - 1000);

	/* Accelerometer gravity attitude (pitch: +top raised; roll: +right edge raised). */
	const int16_t pitch_acc = mouse_imu_atan2_ddeg(ax_mg, -az_mg);
	const uint64_t xz2 = ((uint64_t)((int64_t)ax_mg * ax_mg)) +
			     ((uint64_t)((int64_t)az_mg * az_mg));
	const uint32_t xz_mag = mouse_imu_isqrt32((xz2 > UINT32_MAX) ? UINT32_MAX : (uint32_t)xz2);
	const int16_t roll_acc = mouse_imu_atan2_ddeg(ay_mg, (int32_t)xz_mag);

	if (!f->initialized) {
		f->initialized = true;
		f->pitch_ddeg_q8 = (int32_t)pitch_acc * 256;
		f->roll_ddeg_q8 = (int32_t)roll_acc * 256;
		f->lp_ax_q4 = (int32_t)ax_mg * 16;
		f->lp_ay_q4 = (int32_t)ay_mg * 16;
		f->lp_az_q4 = (int32_t)az_mg * 16;
		f->gx_bias_q8 = (int32_t)gx_ddps * 256;
		f->gy_bias_q8 = (int32_t)gy_ddps * 256;
		f->gz_bias_q8 = (int32_t)gz_ddps * 256;
		return;
	}

	/* Auto-zeroing gyro bias tracker when board is stationary. */
	const int32_t raw_gx_delta = (int32_t)gx_ddps - (f->gx_bias_q8 / 256);
	const int32_t raw_gy_delta = (int32_t)gy_ddps - (f->gy_bias_q8 / 256);
	const int32_t raw_gz_delta = (int32_t)gz_ddps - (f->gz_bias_q8 / 256);
	const int32_t g_max_delta = MOUSE_MAX(abs(raw_gx_delta),
					      MOUSE_MAX(abs(raw_gy_delta), abs(raw_gz_delta)));

	if ((a_err < IMU_STILL_ACC_TOL_MG) && (g_max_delta < IMU_STILL_GYR_MAX_DDPS)) {
		/* Faster bias convergence before lock (1/16), gentle drift tracking after lock (1/64). */
		const int32_t div = f->gyro_cal_locked ? 64 : 16;
		f->gx_bias_q8 += (((int32_t)gx_ddps * 256) - f->gx_bias_q8) / div;
		f->gy_bias_q8 += (((int32_t)gy_ddps * 256) - f->gy_bias_q8) / div;
		f->gz_bias_q8 += (((int32_t)gz_ddps * 256) - f->gz_bias_q8) / div;
		if (f->still_count < IMU_CAL_LOCK_SAMPLES) {
			f->still_count++;
			if (f->still_count >= IMU_CAL_LOCK_SAMPLES) {
				f->gyro_cal_locked = true;
			}
		}
	} else {
		f->still_count = 0U;
	}

	/* High-pass filter acceleration (~10 Hz cutoff at 250 Hz) for vibration, bumps, and surge gating. */
	f->lp_ax_q4 += (((int32_t)ax_mg * 16) - f->lp_ax_q4) / 16;
	f->lp_ay_q4 += (((int32_t)ay_mg * 16) - f->lp_ay_q4) / 16;
	f->lp_az_q4 += (((int32_t)az_mg * 16) - f->lp_az_q4) / 16;

	const int32_t hx = (int32_t)ax_mg - (f->lp_ax_q4 / 16);
	const int32_t hy = (int32_t)ay_mg - (f->lp_ay_q4 / 16);
	const int32_t hz = (int32_t)az_mg - (f->lp_az_q4 / 16);

	const uint64_t h2 = ((uint64_t)((int64_t)hx * hx)) + ((uint64_t)((int64_t)hy * hy)) +
			    ((uint64_t)((int64_t)hz * hz));
	const uint32_t h2_sat = (h2 > 4000000ULL) ? 4000000U : (uint32_t)h2;
	const uint32_t h_mag = mouse_imu_isqrt32(h2_sat);

	/* Bias-corrected gyro rates (tenths of deg/s). */
	const int32_t gx_c = (int32_t)gx_ddps - (f->gx_bias_q8 / 256);
	const int32_t gy_c = (int32_t)gy_ddps - (f->gy_bias_q8 / 256);
	const int32_t gz_c = (int32_t)gz_ddps - (f->gz_bias_q8 / 256);
	f->yaw_ddps = (int16_t)MOUSE_CLAMP(gz_c, -32000, 32000);

	/*
	 * Complementary filter at 250 Hz:
	 *   +gy rotates top edge up (+pitch); -gx rotates right edge up (+roll).
	 *   ddeg_q8 delta = rate_ddps * dt_ms * 256 / 1000.
	 */
	const int32_t dpitch_q8 = (int32_t)(((int64_t)gy_c * (int32_t)dt * 256) / 1000);
	const int32_t droll_q8 = (int32_t)(((int64_t)(-gx_c) * (int32_t)dt * 256) / 1000);

	f->pitch_ddeg_q8 = wrap_ddeg_q8(f->pitch_ddeg_q8 + dpitch_q8);
	f->roll_ddeg_q8 =
		MOUSE_CLAMP(f->roll_ddeg_q8 + droll_q8, -(900 * 256), (900 * 256));

	/*
	 * Fuse accelerometer gravity only when total acceleration is near 1 g and free of
	 * sudden linear acceleration surges, so forward/lateral thrusts do not jerk pitch/roll.
	 */
	if ((a_err < 90) && (h_mag < 160U)) {
		const int32_t pitch_err = wrap_ddeg_q8(((int32_t)pitch_acc * 256) - f->pitch_ddeg_q8);
		const int32_t roll_err = ((int32_t)roll_acc * 256) - f->roll_ddeg_q8;
		/* ~0.78% correction per 4 ms step (~512 ms time constant -> steady & responsive). */
		f->pitch_ddeg_q8 = wrap_ddeg_q8(f->pitch_ddeg_q8 + (pitch_err / 128));
		f->roll_ddeg_q8 = MOUSE_CLAMP(f->roll_ddeg_q8 + (roll_err / 128), -(900 * 256),
					      (900 * 256));
	}

	/* Rolling RMS (~128 ms EMA window). */
	if (h2_sat >= f->vib_var_ema) {
		f->vib_var_ema += (h2_sat - f->vib_var_ema) >> 5;
	} else {
		f->vib_var_ema -= (f->vib_var_ema - h2_sat) >> 5;
	}
	f->vib_rms_mg = (uint16_t)mouse_imu_isqrt32(f->vib_var_ema);

	/* Decaying shock peak display tracker. */
	if (h_mag > f->peak_mg) {
		f->peak_mg = (uint16_t)MOUSE_MIN(h_mag, 8000U);
	} else if (f->peak_mg > 4U) {
		f->peak_mg = (uint16_t)(f->peak_mg - (f->peak_mg >> 6) - 1U);
	} else {
		f->peak_mg = 0U;
	}

	/* Seismograph history (peak-hold every 8 samples -> 31.25 Hz waveform). */
	if (h_mag > f->hist_peak) {
		f->hist_peak = (uint16_t)MOUSE_MIN(h_mag, 2000U);
	}
	if (++f->hist_decim >= IMU_HIST_DECIM) {
		f->hist_decim = 0U;
		f->hist_ring[f->hist_head] = f->hist_peak;
		f->hist_head = (uint8_t)((f->hist_head + 1U) % MOUSE_IMU_HIST_LEN);
		f->hist_peak = 0U;
	}

	/* Clear expired cooldown markers to prevent 24.9-day wrap resurrection. */
	if ((f->last_bump_ms != 0U) &&
	    ((uint32_t)(now_ms - f->last_bump_ms) >= 5000U)) {
		f->last_bump_ms = 0U;
		f->last_bump_dir = MOUSE_BUMP_NONE;
		f->last_bump_mg = 0U;
	}
	if ((f->last_lift_ms != 0U) &&
	    ((uint32_t)(now_ms - f->last_lift_ms) >= 5000U)) {
		f->last_lift_ms = 0U;
	}

	/* Directional bump detection. */
	const bool bump_cooled = (f->last_bump_ms == 0U) ||
				 ((uint32_t)(now_ms - f->last_bump_ms) >= IMU_BUMP_COOLDOWN_MS);
	if ((h_mag >= IMU_BUMP_THRESH_MG) && bump_cooled) {
		const int32_t ahx = abs(hx);
		const int32_t ahy = abs(hy);
		const int32_t ahz = abs(hz);
		enum mouse_bump_dir dir = MOUSE_BUMP_VERT;
		if ((ahx >= ahy) && (ahx >= ahz)) {
			/* Impact on top/front pushes board toward -X; rear impact pushes +X. */
			dir = (hx < 0) ? MOUSE_BUMP_FRONT : MOUSE_BUMP_REAR;
		} else if ((ahy >= ahx) && (ahy >= ahz)) {
			/* Impact on left pushes board toward +Y; right impact pushes -Y. */
			dir = (hy > 0) ? MOUSE_BUMP_LEFT : MOUSE_BUMP_RIGHT;
		}
		f->last_bump_ms = (now_ms == 0U) ? 1U : now_ms;
		f->last_bump_dir = dir;
		f->last_bump_mg = (uint16_t)MOUSE_MIN(h_mag, 8000U);
		if (ev != NULL) {
			ev->bump_detected = true;
			ev->bump_dir = dir;
			ev->bump_mg = f->last_bump_mg;
		}
	}

	/* Sustained low-g lift / freefall detection (rejects single-sample bounces). */
	if (a_mag < IMU_LIFT_MAG_MG) {
		if (f->lift_streak < 255U) {
			f->lift_streak++;
		}
		const bool lift_cooled =
			(f->last_lift_ms == 0U) ||
			((uint32_t)(now_ms - f->last_lift_ms) >= IMU_LIFT_COOLDOWN_MS);
		if ((f->lift_streak == IMU_LIFT_STREAK_MIN) && lift_cooled) {
			f->last_lift_ms = (now_ms == 0U) ? 1U : now_ms;
			if (ev != NULL) {
				ev->lift_detected = true;
			}
		}
	} else {
		f->lift_streak = 0U;
	}
}

void mouse_imu_filter_snapshot(const struct mouse_imu_filter *f, uint32_t now_ms,
			       struct mouse_imu_snapshot *out)
{
	if (out == NULL) {
		return;
	}
	memset(out, 0, sizeof(*out));
	if ((f == NULL) || !f->initialized) {
		return;
	}

	const bool fresh = ((uint32_t)(now_ms - f->last_sample_ms) <= IMU_STALE_MS);
	out->valid = fresh;
	out->gyro_cal_locked = f->gyro_cal_locked;
	out->ax_mg = f->ax_mg;
	out->ay_mg = f->ay_mg;
	out->az_mg = f->az_mg;
	out->gx_ddps = f->gx_ddps;
	out->gy_ddps = f->gy_ddps;
	out->gz_ddps = f->gz_ddps;
	out->pitch_ddeg = (int16_t)(f->pitch_ddeg_q8 / 256);
	out->roll_ddeg = (int16_t)(f->roll_ddeg_q8 / 256);
	out->yaw_ddps = f->yaw_ddps;
	out->vib_rms_mg = f->vib_rms_mg;
	out->peak_mg = f->peak_mg;
	out->surface = classify_surface(f, now_ms);
	out->last_bump_dir = f->last_bump_dir;
	out->last_bump_mg = f->last_bump_mg;
	out->last_bump_ms = f->last_bump_ms;
	out->last_lift_ms = f->last_lift_ms;
	out->last_sample_ms = f->last_sample_ms;

	/* Linearize ring buffer oldest -> newest for the seismograph renderer. */
	for (size_t i = 0U; i < MOUSE_IMU_HIST_LEN; ++i) {
		const size_t idx = (f->hist_head + i) % MOUSE_IMU_HIST_LEN;
		out->vib_hist_mg[i] = f->hist_ring[idx];
	}
}
