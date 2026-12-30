/*
 * Shared state model for the Mouse RP2040-Touch-LCD-1.69 console.
 * Pure C header shared by Zephyr firmware and the native host simulator.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef MOUSE_CONSOLE_STATE_H_
#define MOUSE_CONSOLE_STATE_H_

#include <stdbool.h>
#include <stdint.h>

#include "imu_filter.h"

#define MOUSE_CONSOLE_PILL_MAX    20U
#define MOUSE_CONSOLE_THOUGHT_MAX 128U
#define MOUSE_CONSOLE_TOAST_MAX   24U
#define MOUSE_CONSOLE_LIDAR_OCTS  8U
#define MOUSE_CONSOLE_TOF_BANDS   4U

enum mouse_mood {
	MOUSE_MOOD_READY = 0,
	MOUSE_MOOD_HAPPY,
	MOUSE_MOOD_THINKING,
	MOUSE_MOOD_EXPLORING,
	MOUSE_MOOD_ALERT,
	MOUSE_MOOD_DROP,
	MOUSE_MOOD_CHARGING,
	MOUSE_MOOD_LOW_BATT,
	MOUSE_MOOD_SLEEPY,
	MOUSE_MOOD_PETTED,
	MOUSE_MOOD_SURPRISED,
	MOUSE_MOOD_COUNT
};

enum mouse_page {
	MOUSE_PAGE_FACE = 0,
	MOUSE_PAGE_RADAR = 1,
	MOUSE_PAGE_CONTROLS = 2,
	MOUSE_PAGE_THOUGHT = 3,
	MOUSE_PAGE_IMU = 4,
	MOUSE_PAGE_CANVAS = 5,
	MOUSE_PAGE_COUNT = 6
};

enum mouse_touch_action {
	MOUSE_ACT_NONE = 0,
	MOUSE_ACT_STOP,
	MOUSE_ACT_UNPLUGGED,
	MOUSE_ACT_CRUISE,
	MOUSE_ACT_POWER_OFF,
	MOUSE_ACT_PET
};

enum mouse_ctrl_id {
	MOUSE_CTRL_NONE = 0,
	MOUSE_CTRL_FACE,
	MOUSE_CTRL_STOP,
	MOUSE_CTRL_UNPLUGGED,
	MOUSE_CTRL_CRUISE,
	MOUSE_CTRL_POWER_OFF,
	MOUSE_CTRL_THOUGHT_CARD,
	MOUSE_CTRL_TOP_PREV,
	MOUSE_CTRL_TOP_NEXT
};

struct mouse_console_state {
	/* Host-driven sentiment & caption state. */
	enum mouse_mood mood;
	char pill[MOUSE_CONSOLE_PILL_MAX];
	char thought[MOUSE_CONSOLE_THOUGHT_MAX];
	int8_t gaze_x; /* -100..+100 (left..right) */
	int8_t gaze_y; /* -100..+100 (up..down) */

	/* Rover vitals from moused + explicit field presence flags. */
	bool has_batt;
	bool has_tether;
	bool has_front_tof;
	bool has_rear_tof;
	bool has_lidar;
	uint16_t batt_mv;    /* 0 = unknown */
	int8_t soc_pct;      /* -1 = unknown, 0..100 */
	bool charging;
	bool tether_connected;
	bool tether_unknown;
	bool host_lifted;
	bool host_shutdown;
	int8_t cpu_temp_c;   /* -128 = unknown */

	/* Obstacle & cliff telemetry (mm; 0 = clear/none when corresponding has_* is true). */
	uint16_t front_low_mm;
	bool front_drop;
	uint16_t rear_low_mm;
	bool rear_drop;
	/* 8 clockwise octants starting at chassis forward (0=N, 2=E, 4=S, 6=W). */
	uint16_t lidar_oct_mm[MOUSE_CONSOLE_LIDAR_OCTS];
	/* 4 horizontal ToF bands ordered chassis left -> right. */
	uint16_t front_tof_mm[MOUSE_CONSOLE_TOF_BANDS];
	uint16_t rear_tof_mm[MOUSE_CONSOLE_TOF_BANDS];

	/* Link & display settings. */
	bool host_linked;
	bool host_ever_linked;
	uint32_t last_host_rx_ms;
	uint8_t backlight_pct;
	uint16_t audio_cpu_pct10; /* Tenths of Core-0 % used by PWM-DAC audio ISR */

	/* Local QMI8658 IMU sample, 250 Hz DSP snapshot & health. */
	struct mouse_imu_snapshot imu;
	int16_t imu_ax_mg;
	int16_t imu_ay_mg;
	int16_t imu_az_mg;
	int16_t imu_gx_ddps;
	int16_t imu_gy_ddps;
	int16_t imu_gz_ddps;
	bool imu_valid;
	uint32_t imu_session_id;
	uint32_t last_imu_ok_ms;
	int16_t imu_base_ax_mg;
	int32_t imu_base_pitch_q8;
	bool imu_base_pitch_valid;
	int16_t tilt_eye_x;
	int16_t tilt_eye_y;

	/* UI navigation & transient reactions. */
	enum mouse_page page;
	uint32_t now_ms;
	uint32_t last_interaction_ms;
	uint32_t pet_until_ms;
	uint32_t surprise_until_ms;
	uint32_t last_imu_spike_ms;
	uint32_t toast_until_ms;
	bool toast_is_error;
	char toast[MOUSE_CONSOLE_TOAST_MAX];

	/* Touch ownership, swipe deduplication, deferred tap & hold-to-power-off state. */
	bool touch_down;
	bool touch_swiped;
	bool touch_cancelled;
	enum mouse_page touch_origin_page;
	uint8_t touch_origin_ctrl;
	int16_t touch_start_x;
	int16_t touch_start_y;
	int16_t touch_x;
	int16_t touch_y;
	uint32_t touch_last_contact_ms;
	bool last_contact_swiped;
	uint32_t last_contact_end_ms;
	uint32_t last_swipe_ms;

	/* Deferred tap commitment (allows CST8xx post-release hardware gesture to cancel taps). */
	uint8_t pending_tap_ctrl;
	enum mouse_page pending_tap_page;
	int16_t pending_tap_x;
	int16_t pending_tap_y;
	uint32_t pending_tap_commit_ms;

	bool poweroff_holding;
	bool poweroff_fired;
	uint32_t poweroff_hold_start_ms;
	uint8_t poweroff_hold_pct;

	/* Double-buffered color canvas metadata (pixel buffers live in console_canvas.c). */
	bool canvas_has_image;
	uint32_t canvas_active_id;
	uint32_t user_page_seq;
	uint32_t canvas_begin_page_seq;
};

#endif /* MOUSE_CONSOLE_STATE_H_ */
