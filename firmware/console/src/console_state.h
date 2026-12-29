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
	MOUSE_PAGE_COUNT = 4
};

enum mouse_touch_action {
	MOUSE_ACT_NONE = 0,
	MOUSE_ACT_STOP,
	MOUSE_ACT_UNPLUGGED,
	MOUSE_ACT_CRUISE,
	MOUSE_ACT_POWER_OFF,
	MOUSE_ACT_PET
};

struct mouse_console_state {
	/* Host-driven sentiment & caption state. */
	enum mouse_mood mood;
	char pill[MOUSE_CONSOLE_PILL_MAX];
	char thought[MOUSE_CONSOLE_THOUGHT_MAX];
	int8_t gaze_x; /* -100..+100 (left..right) */
	int8_t gaze_y; /* -100..+100 (up..down) */

	/* Rover vitals from moused. */
	uint16_t batt_mv;    /* 0 = unknown */
	int8_t soc_pct;      /* -1 = unknown, 0..100 */
	bool charging;
	bool tether_connected;
	int8_t cpu_temp_c;   /* -128 = unknown */

	/* Obstacle & cliff telemetry (mm; 0 = unknown/clear). */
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
	uint32_t last_host_rx_ms;
	uint8_t backlight_pct;

	/* Local QMI8658 IMU sample. */
	int16_t imu_ax_mg;
	int16_t imu_ay_mg;
	int16_t imu_az_mg;
	int16_t imu_gx_ddps;
	int16_t imu_gy_ddps;
	int16_t imu_gz_ddps;
	bool imu_valid;
	int16_t imu_base_ax_mg;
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
	char toast[MOUSE_CONSOLE_TOAST_MAX];

	/* Touch tracking & hold-to-power-off state. */
	bool touch_down;
	bool touch_swiped;
	int16_t touch_start_x;
	int16_t touch_start_y;
	int16_t touch_x;
	int16_t touch_y;
	uint32_t last_swipe_ms;
	bool poweroff_holding;
	bool poweroff_fired;
	uint32_t poweroff_hold_start_ms;
	uint8_t poweroff_hold_pct;
};

#endif /* MOUSE_CONSOLE_STATE_H_ */
