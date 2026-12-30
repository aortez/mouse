/*
 * 250 Hz fixed-point 3D attitude (gyro + accel gravity-vector complementary filter),
 * validated auto-zeroing gyro bias, vibration RMS / surface classifier, directional bump
 * detector, and lift detector. Pure integer C — zero floating point, zero dynamic allocation.
 *
 * Portrait body axes on Waveshare RP2040-Touch-LCD-1.69 (aerospace NED convention):
 *   +X = up along display (top edge / nose)
 *   +Y = right along display (right edge / starboard)
 *   +Z = into display (away from viewer / belly)
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef MOUSE_CONSOLE_IMU_FILTER_H_
#define MOUSE_CONSOLE_IMU_FILTER_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MOUSE_IMU_SAMPLE_HZ 250U
#define MOUSE_IMU_HIST_LEN  48U
#define MOUSE_IMU_GRAV_ONE  16384 /* Q14 unit gravity vector magnitude in snapshots */

enum mouse_surface_state {
	MOUSE_SURF_STILL = 0,
	MOUSE_SURF_SMOOTH,
	MOUSE_SURF_ROUGH,
	MOUSE_SURF_BUMP,
	MOUSE_SURF_LIFTED,
	MOUSE_SURF_COUNT
};

enum mouse_bump_dir {
	MOUSE_BUMP_NONE = 0,
	MOUSE_BUMP_FRONT, /* Top edge impact */
	MOUSE_BUMP_REAR,  /* Bottom edge impact */
	MOUSE_BUMP_LEFT,  /* Left edge impact */
	MOUSE_BUMP_RIGHT, /* Right edge impact */
	MOUSE_BUMP_VERT,  /* Face / vertical impact */
	MOUSE_BUMP_COUNT
};

struct mouse_imu_events {
	bool bump_detected;
	enum mouse_bump_dir bump_dir;
	uint16_t bump_mg;
	bool lift_detected;
};

struct mouse_imu_snapshot {
	bool valid;
	bool gyro_cal_locked;
	uint32_t session_id;
	int16_t ax_mg;
	int16_t ay_mg;
	int16_t az_mg;
	int16_t gx_ddps;
	int16_t gy_ddps;
	int16_t gz_ddps;
	/* Normalized world-UP vector expressed in body frame (Q14, |grav| ~= 16384). */
	int16_t grav_x_q14;
	int16_t grav_y_q14;
	int16_t grav_z_q14;
	int16_t pitch_ddeg;   /* Tenths of a degree, -1800..+1800 (+ = top raised) */
	int16_t roll_ddeg;    /* Tenths of a degree, -900..+900 (+ = right edge raised) */
	int16_t yaw_ddps;     /* Bias-corrected clockwise yaw rate (tenths of deg/s) */
	uint16_t vib_rms_mg;  /* Rolling high-pass vibration RMS (mg) */
	uint16_t peak_mg;     /* Recent transient shock peak (mg, up to 8000 mg) */
	enum mouse_surface_state surface;
	enum mouse_bump_dir last_bump_dir;
	uint16_t last_bump_mg;
	uint32_t last_bump_ms;
	uint32_t last_lift_ms;
	uint32_t last_sample_ms;
	/* Chronological rolling seismograph history (oldest at [0], newest at [HIST_LEN-1]). */
	uint16_t vib_hist_mg[MOUSE_IMU_HIST_LEN];
};

struct mouse_imu_filter {
	bool initialized;
	bool gyro_cal_locked;
	uint32_t session_id;
	uint16_t still_count;

	/* Initial stationary calibration window sums (raw ddps). */
	int32_t cal_sum_x;
	int32_t cal_sum_y;
	int32_t cal_sum_z;

	/* Q8 gyro bias accumulators (256 * ddps). */
	int32_t gx_bias_q8;
	int32_t gy_bias_q8;
	int32_t gz_bias_q8;

	/* Q18 unit world-UP vector in body frame (|grav| = 262144). */
	int32_t grav_x_q18;
	int32_t grav_y_q18;
	int32_t grav_z_q18;

	/* Derived display attitude angles & bias-corrected yaw rate. */
	int16_t pitch_ddeg;
	int16_t roll_ddeg;
	int16_t yaw_ddps;

	/* High-pass vibration & shock trackers (Q4 low-pass accel, ~2.5 Hz cutoff at 250 Hz). */
	int32_t lp_ax_q4;
	int32_t lp_ay_q4;
	int32_t lp_az_q4;
	uint32_t vib_var_ema; /* EMA of saturated h_mag^2 (mg^2) */
	uint16_t vib_rms_mg;
	uint16_t peak_mg;

	/* Event detectors & cooldowns. */
	uint8_t lift_streak;
	uint32_t last_bump_ms;
	enum mouse_bump_dir last_bump_dir;
	uint16_t last_bump_mg;
	uint32_t last_lift_ms;
	uint32_t last_sample_ms;

	/* Raw last sample (also used for gyro sample-to-sample jitter check). */
	int16_t ax_mg;
	int16_t ay_mg;
	int16_t az_mg;
	int16_t gx_ddps;
	int16_t gy_ddps;
	int16_t gz_ddps;

	/* Seismograph downsampler (peak-hold every 8 samples -> ~31 Hz waveform). */
	uint8_t hist_decim;
	uint16_t hist_peak;
	uint8_t hist_head;
	uint16_t hist_ring[MOUSE_IMU_HIST_LEN];
};

const char *mouse_surface_name(enum mouse_surface_state s);
const char *mouse_bump_dir_name(enum mouse_bump_dir d);

/* Exposed for unit tests: integer sqrt and quadrant-accurate atan2 in tenths of a degree. */
uint32_t mouse_imu_isqrt32(uint32_t x);
int16_t mouse_imu_atan2_ddeg(int32_t y, int32_t x);

void mouse_imu_filter_init(struct mouse_imu_filter *f);

/*
 * Reset filter state for a new hardware acquisition session (e.g. after I2C failure/reinit).
 * Increments session_id so UI consumers re-anchor relative baselines cleanly.
 */
void mouse_imu_filter_reset_session(struct mouse_imu_filter *f);

/*
 * Feed one raw QMI8658 sample at dt_ms (nominally 4 ms = 250 Hz).
 * Updates 3D gravity attitude, gyro bias, vibration RMS, surface classification, and events.
 */
void mouse_imu_filter_update(struct mouse_imu_filter *f, int16_t ax_mg, int16_t ay_mg,
			     int16_t az_mg, int16_t gx_ddps, int16_t gy_ddps, int16_t gz_ddps,
			     uint16_t dt_ms, uint32_t now_ms, struct mouse_imu_events *ev);

void mouse_imu_filter_snapshot(const struct mouse_imu_filter *f, uint32_t now_ms,
			       struct mouse_imu_snapshot *out);

#endif /* MOUSE_CONSOLE_IMU_FILTER_H_ */
