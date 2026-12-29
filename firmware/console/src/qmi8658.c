/*
 * Minimal Zephyr I2C driver for the QMI8658 6-axis IMU (I2C1, addr 0x6B or 0x6A).
 * Register sequence verified against Waveshare RP2040-Touch-LCD-1.69 QMI8658.c.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "qmi8658.h"

#include <errno.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

#define QMI8658_ADDR_H 0x6bU
#define QMI8658_ADDR_L 0x6aU
#define QMI8658_WHOAMI 0x05U

#define QMI_REG_WHO_AM_I 0x00U
#define QMI_REG_CTRL1    0x02U
#define QMI_REG_CTRL2    0x03U
#define QMI_REG_CTRL3    0x04U
#define QMI_REG_CTRL5    0x06U
#define QMI_REG_CTRL7    0x08U
#define QMI_REG_AX_L     0x35U

/* +/-8g range -> 4096 LSB/g; +/-512 dps -> 64 LSB/dps; ODR = 250 Hz (0x05). */
#define QMI_CTRL1_ADDR_AI   0x60U
#define QMI_CTRL2_ACC_8G    0x25U
#define QMI_CTRL3_GYR_512   0x55U
#define QMI_CTRL7_ACC_GYR   0x03U
#define QMI_ACC_LSB_PER_G   4096
#define QMI_GYR_LSB_PER_DPS 64

static const struct device *const i2c_bus = DEVICE_DT_GET(DT_NODELABEL(i2c1));
static atomic_t imu_addr = ATOMIC_INIT(0);
static bool imu_ready;

static int write_reg(uint8_t reg, uint8_t val)
{
	const uint8_t buf[2] = {reg, val};
	return i2c_write(i2c_bus, buf, sizeof(buf), (uint8_t)atomic_get(&imu_addr));
}

static int read_regs(uint8_t reg, uint8_t *buf, size_t len)
{
	return i2c_write_read(i2c_bus, (uint8_t)atomic_get(&imu_addr), &reg, 1U, buf, len);
}

uint8_t mouse_qmi8658_addr(void)
{
	return (uint8_t)atomic_get(&imu_addr);
}

int mouse_qmi8658_init(void)
{
	imu_ready = false;
	atomic_set(&imu_addr, 0);

	if (!device_is_ready(i2c_bus)) {
		return -ENODEV;
	}

	const uint8_t candidates[2] = {QMI8658_ADDR_H, QMI8658_ADDR_L};
	uint8_t whoami = 0U;
	for (size_t i = 0U; i < 2U; ++i) {
		atomic_set(&imu_addr, candidates[i]);
		for (int tries = 0; tries < 3; ++tries) {
			if ((read_regs(QMI_REG_WHO_AM_I, &whoami, 1U) == 0) &&
			    (whoami == QMI8658_WHOAMI)) {
				break;
			}
			k_msleep(5);
		}
		if (whoami == QMI8658_WHOAMI) {
			break;
		}
	}
	if (whoami != QMI8658_WHOAMI) {
		atomic_set(&imu_addr, 0);
		return -ENODEV;
	}

	int err = write_reg(QMI_REG_CTRL1, QMI_CTRL1_ADDR_AI);
	if (err == 0) {
		err = write_reg(QMI_REG_CTRL2, QMI_CTRL2_ACC_8G);
	}
	if (err == 0) {
		err = write_reg(QMI_REG_CTRL3, QMI_CTRL3_GYR_512);
	}
	if (err == 0) {
		err = write_reg(QMI_REG_CTRL5, 0x00U);
	}
	if (err == 0) {
		err = write_reg(QMI_REG_CTRL7, QMI_CTRL7_ACC_GYR);
	}
	if (err != 0) {
		return err;
	}

	imu_ready = true;
	return 0;
}

static int16_t clamp_i16(int32_t v)
{
	if (v > 32767) {
		return 32767;
	}
	if (v < -32768) {
		return -32768;
	}
	return (int16_t)v;
}

int mouse_qmi8658_read(struct mouse_imu_sample *out)
{
	if (out == NULL) {
		return -EINVAL;
	}
	out->valid = false;
	if (!imu_ready) {
		return -ENODEV;
	}

	uint8_t raw[12];
	const int err = read_regs(QMI_REG_AX_L, raw, sizeof(raw));
	if (err != 0) {
		return err;
	}

	const int16_t ax = (int16_t)((uint16_t)raw[0] | ((uint16_t)raw[1] << 8));
	const int16_t ay = (int16_t)((uint16_t)raw[2] | ((uint16_t)raw[3] << 8));
	const int16_t az = (int16_t)((uint16_t)raw[4] | ((uint16_t)raw[5] << 8));
	const int16_t gx = (int16_t)((uint16_t)raw[6] | ((uint16_t)raw[7] << 8));
	const int16_t gy = (int16_t)((uint16_t)raw[8] | ((uint16_t)raw[9] << 8));
	const int16_t gz = (int16_t)((uint16_t)raw[10] | ((uint16_t)raw[11] << 8));

	out->ax_mg = clamp_i16(((int32_t)ax * 1000) / QMI_ACC_LSB_PER_G);
	out->ay_mg = clamp_i16(((int32_t)ay * 1000) / QMI_ACC_LSB_PER_G);
	out->az_mg = clamp_i16(((int32_t)az * 1000) / QMI_ACC_LSB_PER_G);
	out->gx_ddps = clamp_i16(((int32_t)gx * 10) / QMI_GYR_LSB_PER_DPS);
	out->gy_ddps = clamp_i16(((int32_t)gy * 10) / QMI_GYR_LSB_PER_DPS);
	out->gz_ddps = clamp_i16(((int32_t)gz * 10) / QMI_GYR_LSB_PER_DPS);
	out->valid = true;
	return 0;
}
