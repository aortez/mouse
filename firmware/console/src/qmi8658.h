/*
 * Minimal Zephyr I2C driver for the QMI8658 6-axis IMU on Waveshare RP2040-Touch-LCD-1.69.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef MOUSE_CONSOLE_QMI8658_H_
#define MOUSE_CONSOLE_QMI8658_H_

#include <stdbool.h>
#include <stdint.h>

struct mouse_imu_sample {
	/* Accelerometer in milli-g (1000 = 1.0 g). */
	int16_t ax_mg;
	int16_t ay_mg;
	int16_t az_mg;
	/* Gyroscope in tenths of deg/s (10 = 1.0 dps). */
	int16_t gx_ddps;
	int16_t gy_ddps;
	int16_t gz_ddps;
	bool valid;
};

int mouse_qmi8658_init(void);
int mouse_qmi8658_read(struct mouse_imu_sample *out);
uint8_t mouse_qmi8658_addr(void);

#endif /* MOUSE_CONSOLE_QMI8658_H_ */
