/*
 * 250 Hz fixed-point 3D attitude (gyro + accel unit gravity vector complementary filter),
 * validated auto-zeroing gyro bias, vibration RMS / surface classifier, directional bump
 * detector, and lift detector for QMI8658.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_filter.h"

#include <stdlib.h>
#include <string.h>

#include "portable_util.h"

/* Fixed-point scale constants. */
#define IMU_GRAV_Q18_ONE     262144  /* 2^18 = 1.0 unit vector internally */
#define IMU_GRAV_PITCH_MIN   26214U  /* 0.10 g XZ projection required to update pitch */
#define IMU_DDPS_MS_TO_Q20   1830125 /* round(pi * 2^20 / 1,800,000) */
#define IMU_RAD_Q20_ONE      1048576 /* 2^20 */

/* Calibration & detection thresholds (tuned for 250 Hz sampling). */
#define IMU_STILL_ACC_TOL_MG     65   /* | |a| - 1000 | < 65 mg counts as still */
#define IMU_STILL_HP_MAX_MG      35U  /* < 35 mg high-pass residual counts as still */
#define IMU_CAL_MAX_RAW_DDPS     120  /* <= 12.0 dps plausible resting QMI8658 raw bias */
#define IMU_CAL_MAX_JITTER_DDPS  18   /* <= 1.8 dps sample-to-sample gyro stability */
#define IMU_CAL_TRACK_MAX_DDPS   25   /* <= 2.5 dps bias-corrected residual for slow drift */
#define IMU_CAL_LOCK_SAMPLES     75U  /* ~0.3 s quiet window to lock initial bias */
#define IMU_BUMP_THRESH_MG         340U /* High-pass shock spike threshold */
#define IMU_BUMP_ESCALATE_DELTA_MG 150U /* Minimum jump to escalate a stronger shock during cooldown */
#define IMU_BUMP_MIN_AMAG_MG       820U /* Reject low-g unloading/freefall as a bump */
#define IMU_BUMP_COOLDOWN_MS     450U
#define IMU_LIFT_MAG_MG          680U /* |a| < 0.68 g freefall/lift threshold */
#define IMU_LIFT_STREAK_MIN      12U  /* ~48 ms continuous low-g */
#define IMU_LIFT_COOLDOWN_MS     1800U
#define IMU_GAP_RESEED_MS        150U /* Acquisition gap above which filter reseeds cleanly */
#define IMU_STALE_MS             1000U
#define IMU_HIST_DECIM           8U   /* 250 Hz / 8 = 31.25 Hz seismograph */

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

static uint32_t isqrt64(uint64_t x)
{
	uint64_t op = x;
	uint64_t res = 0ULL;
	uint64_t one = 1ULL << 62;
	while (one > op) {
		one >>= 2;
	}
	while (one != 0ULL) {
		if (op >= (res + one)) {
			op -= res + one;
			res = (res >> 1) + one;
		} else {
			res >>= 1;
		}
		one >>= 2;
	}
	return (uint32_t)res;
}

/*
 * Fast integer quadrant-accurate atan2 in tenths of a degree (-1800..+1800).
 * Uses octant reduction with 2-term minimax polynomial:
 *   atan(r) ~= r * (450 + (1 - r) * (140 + 38 * r))  (max error < 0.1 deg across all angles).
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
	const int32_t inner = 140 + (((int32_t)38 * r) >> 10);
	const int32_t corr = ((1024 - r) * inner) >> 10;
	int32_t ang = (int32_t)(((int64_t)r * (450 + corr)) >> 10);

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

static void normalize_grav_q18(struct mouse_imu_filter *f)
{
	const uint64_t n2 = ((uint64_t)((int64_t)f->grav_x_q18 * f->grav_x_q18)) +
			    ((uint64_t)((int64_t)f->grav_y_q18 * f->grav_y_q18)) +
			    ((uint64_t)((int64_t)f->grav_z_q18 * f->grav_z_q18));
	const uint32_t norm = isqrt64(n2);
	if (norm < 1024U) {
		f->grav_x_q18 = 0;
		f->grav_y_q18 = 0;
		f->grav_z_q18 = -IMU_GRAV_Q18_ONE;
		return;
	}
	f->grav_x_q18 = (int32_t)(((int64_t)f->grav_x_q18 * IMU_GRAV_Q18_ONE) / (int64_t)norm);
	f->grav_y_q18 = (int32_t)(((int64_t)f->grav_y_q18 * IMU_GRAV_Q18_ONE) / (int64_t)norm);
	f->grav_z_q18 = (int32_t)(((int64_t)f->grav_z_q18 * IMU_GRAV_Q18_ONE) / (int64_t)norm);
}

static void derive_angles_from_grav(struct mouse_imu_filter *f)
{
	const uint64_t xz2 = ((uint64_t)((int64_t)f->grav_x_q18 * f->grav_x_q18)) +
			     ((uint64_t)((int64_t)f->grav_z_q18 * f->grav_z_q18));
	const uint32_t xz_mag = isqrt64(xz2);
	f->roll_ddeg = mouse_imu_atan2_ddeg(f->grav_y_q18, (int32_t)xz_mag);
	/* Preserve last meaningful pitch near the roll = +/-90 deg singularity. */
	if (xz_mag >= IMU_GRAV_PITCH_MIN) {
		f->pitch_ddeg = mouse_imu_atan2_ddeg(f->grav_x_q18, -f->grav_z_q18);
	}
}

static void seed_from_accel(struct mouse_imu_filter *f, int16_t ax_mg, int16_t ay_mg, int16_t az_mg,
			    uint32_t a_mag)
{
	if (a_mag >= 100U) {
		f->grav_x_q18 = (int32_t)(((int64_t)ax_mg * IMU_GRAV_Q18_ONE) / (int64_t)a_mag);
		f->grav_y_q18 = (int32_t)(((int64_t)ay_mg * IMU_GRAV_Q18_ONE) / (int64_t)a_mag);
		f->grav_z_q18 = (int32_t)(((int64_t)az_mg * IMU_GRAV_Q18_ONE) / (int64_t)a_mag);
		normalize_grav_q18(f);
	} else {
		f->grav_x_q18 = 0;
		f->grav_y_q18 = 0;
		f->grav_z_q18 = -IMU_GRAV_Q18_ONE;
	}
	derive_angles_from_grav(f);

	f->lp_ax_q4 = (int32_t)ax_mg * 16;
	f->lp_ay_q4 = (int32_t)ay_mg * 16;
	f->lp_az_q4 = (int32_t)az_mg * 16;
	f->lift_streak = 0U;
	f->still_count = 0U;
	f->cal_sum_x = 0;
	f->cal_sum_y = 0;
	f->cal_sum_z = 0;
	f->hist_peak = 0U;
	f->hist_decim = 0U;
}

void mouse_imu_filter_init(struct mouse_imu_filter *f)
{
	if (f == NULL) {
		return;
	}
	memset(f, 0, sizeof(*f));
	f->session_id = 1U;
}

void mouse_imu_filter_reset_session(struct mouse_imu_filter *f)
{
	if (f == NULL) {
		return;
	}
	uint32_t next_id = f->session_id + 1U;
	if (next_id == 0U) {
		next_id = 1U;
	}
	memset(f, 0, sizeof(*f));
	f->session_id = next_id;
}

static enum mouse_surface_state classify_surface(const struct mouse_imu_filter *f, uint32_t now_ms)
{
	if ((f->last_lift_ms != 0U) && ((int32_t)(now_ms - f->last_lift_ms) >= 0) &&
	    ((uint32_t)(now_ms - f->last_lift_ms) < 1200U)) {
		return MOUSE_SURF_LIFTED;
	}
	if ((f->last_bump_ms != 0U) && ((int32_t)(now_ms - f->last_bump_ms) >= 0) &&
	    ((uint32_t)(now_ms - f->last_bump_ms) < 900U)) {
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

	/* Total acceleration magnitude (mg). */
	const uint64_t a2 = ((uint64_t)((int64_t)ax_mg * ax_mg)) +
			    ((uint64_t)((int64_t)ay_mg * ay_mg)) +
			    ((uint64_t)((int64_t)az_mg * az_mg));
	const uint32_t a_mag = mouse_imu_isqrt32((a2 > UINT32_MAX) ? UINT32_MAX : (uint32_t)a2);
	const int32_t a_err = abs((int32_t)a_mag - 1000);

	/* First sample of session, or acquisition gap > 150 ms: reseed cleanly without false events. */
	const bool long_gap =
		f->initialized && ((int32_t)(now_ms - f->last_sample_ms) > (int32_t)IMU_GAP_RESEED_MS);
	if (!f->initialized || long_gap) {
		if (!f->initialized) {
			f->initialized = true;
			if (f->session_id == 0U) {
				f->session_id = 1U;
			}
			f->gx_bias_q8 = 0;
			f->gy_bias_q8 = 0;
			f->gz_bias_q8 = 0;
			f->gyro_cal_locked = false;
		} else {
			/* Long gap starts a fresh attitude/vibration session while keeping gyro bias. */
			f->session_id++;
			if (f->session_id == 0U) {
				f->session_id = 1U;
			}
		}
		f->ax_mg = ax_mg;
		f->ay_mg = ay_mg;
		f->az_mg = az_mg;
		f->gx_ddps = gx_ddps;
		f->gy_ddps = gy_ddps;
		f->gz_ddps = gz_ddps;
		f->last_sample_ms = now_ms;
		f->yaw_ddps = (int16_t)MOUSE_CLAMP((int32_t)gz_ddps - (f->gz_bias_q8 / 256), -32000,
						   32000);
		seed_from_accel(f, ax_mg, ay_mg, az_mg, a_mag);
		return;
	}

	const int32_t dgx_raw = abs((int32_t)gx_ddps - (int32_t)f->gx_ddps);
	const int32_t dgy_raw = abs((int32_t)gy_ddps - (int32_t)f->gy_ddps);
	const int32_t dgz_raw = abs((int32_t)gz_ddps - (int32_t)f->gz_ddps);
	const int32_t g_jitter = MOUSE_MAX(dgx_raw, MOUSE_MAX(dgy_raw, dgz_raw));

	f->ax_mg = ax_mg;
	f->ay_mg = ay_mg;
	f->az_mg = az_mg;
	f->gx_ddps = gx_ddps;
	f->gy_ddps = gy_ddps;
	f->gz_ddps = gz_ddps;
	f->last_sample_ms = now_ms;

	/* High-pass filter acceleration (~2.5 Hz pole at 250 Hz) for vibration, bumps & gating. */
	f->lp_ax_q4 += (((int32_t)ax_mg * 16) - f->lp_ax_q4) / 16;
	f->lp_ay_q4 += (((int32_t)ay_mg * 16) - f->lp_ay_q4) / 16;
	f->lp_az_q4 += (((int32_t)az_mg * 16) - f->lp_az_q4) / 16;

	const int32_t hx = (int32_t)ax_mg - (f->lp_ax_q4 / 16);
	const int32_t hy = (int32_t)ay_mg - (f->lp_ay_q4 / 16);
	const int32_t hz = (int32_t)az_mg - (f->lp_az_q4 / 16);

	const uint64_t h2 = ((uint64_t)((int64_t)hx * hx)) + ((uint64_t)((int64_t)hy * hy)) +
			    ((uint64_t)((int64_t)hz * hz));
	/* Shock magnitude up to 8000 mg (8 g full range); separate 2 g saturation for RMS EMA. */
	const uint32_t h2_shock = (h2 > 64000000ULL) ? 64000000U : (uint32_t)h2;
	const uint32_t h_mag = mouse_imu_isqrt32(h2_shock);
	const uint32_t h2_vib = (h2 > 4000000ULL) ? 4000000U : (uint32_t)h2;

	/*
	 * Validated auto-zeroing gyro bias:
	 * - Never initializes bias from a single sample (prevents locking onto startup motion).
	 * - Requires 1 g accel, low high-pass residual, low gyro jitter, and plausible absolute
	 *   raw bias (<= 12 dps).
	 * - Once locked, only adapts gently within +/-2.5 dps after a full quiet window so genuine
	 *   slow rotations (e.g. 10 dps yaw) are never absorbed into the bias.
	 */
	const int32_t g_raw_max =
		MOUSE_MAX(abs((int32_t)gx_ddps),
			  MOUSE_MAX(abs((int32_t)gy_ddps), abs((int32_t)gz_ddps)));
	const int32_t pre_gx_c = (int32_t)gx_ddps - (f->gx_bias_q8 / 256);
	const int32_t pre_gy_c = (int32_t)gy_ddps - (f->gy_bias_q8 / 256);
	const int32_t pre_gz_c = (int32_t)gz_ddps - (f->gz_bias_q8 / 256);
	const int32_t g_corr_max =
		MOUSE_MAX(abs(pre_gx_c), MOUSE_MAX(abs(pre_gy_c), abs(pre_gz_c)));

	const bool still_kinematics = (a_err < IMU_STILL_ACC_TOL_MG) &&
				      (h_mag < IMU_STILL_HP_MAX_MG) &&
				      (g_raw_max <= IMU_CAL_MAX_RAW_DDPS) &&
				      (g_jitter <= IMU_CAL_MAX_JITTER_DDPS);

	if (!f->gyro_cal_locked) {
		if (still_kinematics) {
			f->cal_sum_x += (int32_t)gx_ddps;
			f->cal_sum_y += (int32_t)gy_ddps;
			f->cal_sum_z += (int32_t)gz_ddps;
			f->still_count++;
			if (f->still_count >= IMU_CAL_LOCK_SAMPLES) {
				const int32_t n = (int32_t)f->still_count;
				f->gx_bias_q8 = (f->cal_sum_x * 256) / n;
				f->gy_bias_q8 = (f->cal_sum_y * 256) / n;
				f->gz_bias_q8 = (f->cal_sum_z * 256) / n;
				f->gyro_cal_locked = true;
			}
		} else {
			f->still_count = 0U;
			f->cal_sum_x = 0;
			f->cal_sum_y = 0;
			f->cal_sum_z = 0;
		}
	} else {
		if (still_kinematics && (g_corr_max <= IMU_CAL_TRACK_MAX_DDPS)) {
			if (f->still_count < IMU_CAL_LOCK_SAMPLES) {
				f->still_count++;
			} else {
				/* Slow thermal drift tracking (1/256 per 4 ms ~= 1.0 s tau). */
				f->gx_bias_q8 += (((int32_t)gx_ddps * 256) - f->gx_bias_q8) / 256;
				f->gy_bias_q8 += (((int32_t)gy_ddps * 256) - f->gy_bias_q8) / 256;
				f->gz_bias_q8 += (((int32_t)gz_ddps * 256) - f->gz_bias_q8) / 256;
			}
		} else {
			f->still_count = 0U;
		}
	}

	/* Bias-corrected gyro rates (tenths of deg/s). */
	const int32_t gx_c = (int32_t)gx_ddps - (f->gx_bias_q8 / 256);
	const int32_t gy_c = (int32_t)gy_ddps - (f->gy_bias_q8 / 256);
	const int32_t gz_c = (int32_t)gz_ddps - (f->gz_bias_q8 / 256);
	f->yaw_ddps = (int16_t)MOUSE_CLAMP(gz_c, -32000, 32000);

	/*
	 * 3D normalized gravity-vector integration via RK2 midpoint:
	 *   World-UP unit vector u in rotating body frame obeys du/dt = u x omega.
	 *   Angle increment dtheta (Q20 rad) = rate_ddps * dt_ms * (pi * 2^20 / 1,800,000).
	 */
	const int64_t wx_q20 = ((int64_t)gx_c * (int64_t)dt * IMU_DDPS_MS_TO_Q20) / 1000000LL;
	const int64_t wy_q20 = ((int64_t)gy_c * (int64_t)dt * IMU_DDPS_MS_TO_Q20) / 1000000LL;
	const int64_t wz_q20 = ((int64_t)gz_c * (int64_t)dt * IMU_DDPS_MS_TO_Q20) / 1000000LL;

	const int64_t ux0 = f->grav_x_q18;
	const int64_t uy0 = f->grav_y_q18;
	const int64_t uz0 = f->grav_z_q18;

	const int64_t k1x = ((uy0 * wz_q20) - (uz0 * wy_q20)) / IMU_RAD_Q20_ONE;
	const int64_t k1y = ((uz0 * wx_q20) - (ux0 * wz_q20)) / IMU_RAD_Q20_ONE;
	const int64_t k1z = ((ux0 * wy_q20) - (uy0 * wx_q20)) / IMU_RAD_Q20_ONE;

	const int64_t mx = ux0 + (k1x / 2);
	const int64_t my = uy0 + (k1y / 2);
	const int64_t mz = uz0 + (k1z / 2);

	const int64_t k2x = ((my * wz_q20) - (mz * wy_q20)) / IMU_RAD_Q20_ONE;
	const int64_t k2y = ((mz * wx_q20) - (mx * wz_q20)) / IMU_RAD_Q20_ONE;
	const int64_t k2z = ((mx * wy_q20) - (my * wx_q20)) / IMU_RAD_Q20_ONE;

	f->grav_x_q18 = (int32_t)(ux0 + k2x);
	f->grav_y_q18 = (int32_t)(uy0 + k2y);
	f->grav_z_q18 = (int32_t)(uz0 + k2z);

	/*
	 * Complementary gravity blend (~99.22% gyro / 0.78% accel per 4 ms step, ~512 ms tau).
	 * Gated to acceleration near 1 g and free of linear acceleration surges so thrusts
	 * do not jerk pitch/roll.
	 */
	if ((a_err < 90) && (h_mag < 160U) && (a_mag >= 100U)) {
		const int32_t acc_ux =
			(int32_t)(((int64_t)ax_mg * IMU_GRAV_Q18_ONE) / (int64_t)a_mag);
		const int32_t acc_uy =
			(int32_t)(((int64_t)ay_mg * IMU_GRAV_Q18_ONE) / (int64_t)a_mag);
		const int32_t acc_uz =
			(int32_t)(((int64_t)az_mg * IMU_GRAV_Q18_ONE) / (int64_t)a_mag);
		f->grav_x_q18 += (acc_ux - f->grav_x_q18) / 128;
		f->grav_y_q18 += (acc_uy - f->grav_y_q18) / 128;
		f->grav_z_q18 += (acc_uz - f->grav_z_q18) / 128;
	}

	normalize_grav_q18(f);
	derive_angles_from_grav(f);

	/* Rolling vibration RMS (~128 ms EMA window). */
	if (h2_vib >= f->vib_var_ema) {
		f->vib_var_ema += (h2_vib - f->vib_var_ema) >> 5;
	} else {
		f->vib_var_ema -= (f->vib_var_ema - h2_vib) >> 5;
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
	if ((f->last_bump_ms != 0U) && ((uint32_t)(now_ms - f->last_bump_ms) >= 5000U)) {
		f->last_bump_ms = 0U;
		f->last_bump_dir = MOUSE_BUMP_NONE;
		f->last_bump_mg = 0U;
	}
	if ((f->last_lift_ms != 0U) && ((uint32_t)(now_ms - f->last_lift_ms) >= 5000U)) {
		f->last_lift_ms = 0U;
	}

	/*
	 * Directional bump detection:
	 * Require a_mag >= 0.82 g so freefall/unloading onset does not falsely fire a bump and
	 * consume the cooldown before the actual landing impact arrives.
	 */
	const bool bump_cooled = (f->last_bump_ms == 0U) ||
				 ((uint32_t)(now_ms - f->last_bump_ms) >= IMU_BUMP_COOLDOWN_MS);
	if ((h_mag >= IMU_BUMP_THRESH_MG) && (a_mag >= IMU_BUMP_MIN_AMAG_MG)) {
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
		const uint16_t clamped_mg = (uint16_t)MOUSE_MIN(h_mag, 8000U);
		/*
		 * Allow immediate escalation during cooldown when a stronger impact arrives
		 * (e.g. a 450 mg ramp leading into a 1000 mg peak 4 ms later, or lateral/vertical
		 * chatter preceding a genuine frontal hit) so cooldown never hides real collisions.
		 */
		const bool escalate_peak =
			!bump_cooled &&
			((uint32_t)clamped_mg >=
			 ((uint32_t)f->last_bump_mg + IMU_BUMP_ESCALATE_DELTA_MG));
		const bool escalate_vert_to_horiz =
			!bump_cooled && (f->last_bump_dir == MOUSE_BUMP_VERT) &&
			(dir != MOUSE_BUMP_VERT) && (clamped_mg >= IMU_BUMP_THRESH_MG);
		if (bump_cooled || escalate_peak || escalate_vert_to_horiz) {
			f->last_bump_ms = (now_ms == 0U) ? 1U : now_ms;
			f->last_bump_dir = dir;
			f->last_bump_mg = clamped_mg;
			if (ev != NULL) {
				ev->bump_detected = true;
				ev->bump_dir = dir;
				ev->bump_mg = f->last_bump_mg;
			}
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

	/* Signed age handles 32-bit wrap AND prevents 1 ms preemption skew from invalidating. */
	const int32_t age_ms = (int32_t)(now_ms - f->last_sample_ms);
	const bool fresh = (age_ms <= (int32_t)IMU_STALE_MS);

	out->valid = fresh;
	out->gyro_cal_locked = f->gyro_cal_locked;
	out->session_id = f->session_id;
	out->ax_mg = f->ax_mg;
	out->ay_mg = f->ay_mg;
	out->az_mg = f->az_mg;
	out->gx_ddps = f->gx_ddps;
	out->gy_ddps = f->gy_ddps;
	out->gz_ddps = f->gz_ddps;
	out->grav_x_q14 = (int16_t)MOUSE_CLAMP(f->grav_x_q18 / 16, -MOUSE_IMU_GRAV_ONE,
					       MOUSE_IMU_GRAV_ONE);
	out->grav_y_q14 = (int16_t)MOUSE_CLAMP(f->grav_y_q18 / 16, -MOUSE_IMU_GRAV_ONE,
					       MOUSE_IMU_GRAV_ONE);
	out->grav_z_q14 = (int16_t)MOUSE_CLAMP(f->grav_z_q18 / 16, -MOUSE_IMU_GRAV_ONE,
					       MOUSE_IMU_GRAV_ONE);
	out->pitch_ddeg = f->pitch_ddeg;
	out->roll_ddeg = f->roll_ddeg;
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
