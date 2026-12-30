/*
 * RP2040 I2C1 hardware bus recovery and diagnostics for shared QMI8658 + CST816T bus.
 *
 * Pin map on Waveshare RP2040-Touch-LCD-1.69:
 *   GP6  = I2C1_SDA
 *   GP7  = I2C1_SCL
 *   GP21 = CST816T TP_INT (active-low)
 *   GP22 = CST816T TP_RST (active-low)
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "i2c1_recover.h"

#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

#include <hardware/gpio.h>
#include <hardware/resets.h>
#include <hardware/structs/i2c.h>

#define I2C1_SDA_PIN   6U
#define I2C1_SCL_PIN   7U
#define TP_INT_PIN     21U
#define TP_RST_PIN     22U
#define CST816T_ADDR   0x15U

/* Non-static hook exported by Zephyr's drivers/i2c/i2c_dw.c. */
extern void i2c_dw_register_recover_bus_cb(const struct device *dw_i2c_dev,
					   i2c_api_recover_bus_t recover_bus_cb,
					   const struct device *wrapper_dev);

static const struct device *const i2c1_dev = DEVICE_DT_GET(DT_NODELABEL(i2c1));

static atomic_t diag_qmi_ok = ATOMIC_INIT(0);
static atomic_t diag_qmi_err = ATOMIC_INIT(0);
static atomic_t diag_last_err = ATOMIC_INIT(0);
static atomic_t diag_recoveries = ATOMIC_INIT(0);
static atomic_t diag_last_rec_stat = ATOMIC_INIT(0);
static atomic_t diag_last_rec_abrt = ATOMIC_INIT(0);
static atomic_t force_touch_reset = ATOMIC_INIT(0);
static atomic_t touch_reinit_needed = ATOMIC_INIT(0);

static void od_low(uint32_t pin)
{
	gpio_put(pin, false);
	gpio_set_dir(pin, GPIO_OUT);
}

static void od_release(uint32_t pin)
{
	gpio_set_dir(pin, GPIO_IN);
}

static void bitbang_clock_and_stop(int max_pulses)
{
	od_release(I2C1_SDA_PIN);
	od_release(I2C1_SCL_PIN);
	k_busy_wait(10U);

	for (int i = 0; i < max_pulses; ++i) {
		if (gpio_get(I2C1_SDA_PIN)) {
			break;
		}
		od_low(I2C1_SCL_PIN);
		k_busy_wait(10U);
		od_release(I2C1_SCL_PIN);
		k_busy_wait(10U);
	}

	/* Generate a clean STOP condition: SDA low -> SCL high -> SDA high. */
	od_low(I2C1_SDA_PIN);
	k_busy_wait(10U);
	od_release(I2C1_SCL_PIN);
	k_busy_wait(10U);
	od_release(I2C1_SDA_PIN);
	k_busy_wait(10U);
}

/*
 * Invoked by Zephyr's i2c_dw_recovery_bus() while dw->bus_sem is held, so no other thread
 * (neither CST816T nor QMI8658) can race on I2C1 registers or GP6/GP7 during recovery.
 */
static int rp2040_i2c1_recover_cb(const struct device *dev)
{
	atomic_set(&diag_last_rec_stat, (atomic_val_t)i2c1_hw->status);
	atomic_set(&diag_last_rec_abrt, (atomic_val_t)i2c1_hw->tx_abrt_source);

	/* 1) Gracefully disable DW_apb_i2c controller (bounded wait for IC_ENABLE_STATUS). */
	i2c1_hw->enable = 0U;
	for (int i = 0; i < 200; ++i) {
		if ((i2c1_hw->enable_status & 1U) == 0U) {
			break;
		}
		k_busy_wait(10U);
	}

	/* 2) Take GP6/GP7 as open-drain SIO GPIOs and clock out any slave stuck mid-byte. */
	gpio_set_function(I2C1_SDA_PIN, GPIO_FUNC_SIO);
	gpio_set_function(I2C1_SCL_PIN, GPIO_FUNC_SIO);
	gpio_pull_up(I2C1_SDA_PIN);
	gpio_pull_up(I2C1_SCL_PIN);
	bitbang_clock_and_stop(16);

	/* 3) If SDA is still held low or touch reset was requested, reset CST816T via TP_RST. */
	const bool do_tp_reset = atomic_cas(&force_touch_reset, 1, 0) || !gpio_get(I2C1_SDA_PIN);
	if (do_tp_reset) {
		gpio_set_function(TP_RST_PIN, GPIO_FUNC_SIO);
		gpio_put(TP_RST_PIN, false);
		gpio_set_dir(TP_RST_PIN, GPIO_OUT);
		k_msleep(5U);
		gpio_put(TP_RST_PIN, true);
		k_msleep(50U);
		bitbang_clock_and_stop(9);
		atomic_set(&touch_reinit_needed, 1);
	}

	/* 4) Hard-reset RP2040 I2C1 silicon to clear any stuck ACTIVITY/FIFO/abort latch. */
	reset_block(RESETS_RESET_I2C1_BITS);
	unreset_block_wait(RESETS_RESET_I2C1_BITS);

	/* 5) Hand GP6/GP7 back to I2C1 with pull-ups enabled and re-apply i2c_dw config. */
	gpio_set_function(I2C1_SDA_PIN, GPIO_FUNC_I2C);
	gpio_set_function(I2C1_SCL_PIN, GPIO_FUNC_I2C);
	gpio_pull_up(I2C1_SDA_PIN);
	gpio_pull_up(I2C1_SCL_PIN);

	const int cfg_err =
		i2c_configure(dev, I2C_SPEED_SET(I2C_SPEED_FAST) | I2C_MODE_CONTROLLER);
	atomic_inc(&diag_recoveries);
	return cfg_err;
}

void mouse_i2c1_configure_touch(void)
{
	if (!device_is_ready(i2c1_dev)) {
		return;
	}
	/* Mirror Zephyr input_cst8xx.c init + disable auto-sleep so touch stays responsive. */
	static const uint8_t regs[3][2] = {
		{0xecU, 0x01U}, /* MOTION_MASK: DCLICK */
		{0xfaU, 0x70U}, /* IRQ_CTL: TOUCH | CHANGE | MOTION */
		{0xfeU, 0x01U}, /* DIS_AUTO_SLEEP: stay awake */
	};
	for (size_t i = 0U; i < 3U; ++i) {
		(void)i2c_write(i2c1_dev, regs[i], 2U, CST816T_ADDR);
	}
}

void mouse_i2c1_init_recovery(void)
{
	if (!device_is_ready(i2c1_dev)) {
		return;
	}
	i2c_dw_register_recover_bus_cb(i2c1_dev, rp2040_i2c1_recover_cb, i2c1_dev);
	mouse_i2c1_configure_touch();
}

bool mouse_i2c1_touch_irq_active(void)
{
	return !gpio_get(TP_INT_PIN);
}

void mouse_i2c1_service_touch_reinit(void)
{
	if (atomic_cas(&touch_reinit_needed, 1, 0)) {
		mouse_i2c1_configure_touch();
	}
}

int mouse_i2c1_recover(bool reset_touch)
{
	if (!device_is_ready(i2c1_dev)) {
		return -ENODEV;
	}
	if (reset_touch) {
		atomic_set(&force_touch_reset, 1);
	}
	const int err = i2c_recover_bus(i2c1_dev);
	mouse_i2c1_service_touch_reinit();
	return err;
}

void mouse_i2c1_note_qmi_ok(void)
{
	atomic_inc(&diag_qmi_ok);
}

void mouse_i2c1_note_qmi_err(int err)
{
	atomic_inc(&diag_qmi_err);
	atomic_set(&diag_last_err, (atomic_val_t)err);
}

void mouse_i2c1_get_diag(struct mouse_i2c1_diag *out)
{
	if (out == NULL) {
		return;
	}
	memset(out, 0, sizeof(*out));
	out->qmi_ok = (uint32_t)atomic_get(&diag_qmi_ok);
	out->qmi_err = (uint32_t)atomic_get(&diag_qmi_err);
	out->last_err = (int32_t)atomic_get(&diag_last_err);
	out->recoveries = (uint32_t)atomic_get(&diag_recoveries);
	out->i2c_stat = i2c1_hw->status;
	out->i2c_en = i2c1_hw->enable_status;
	out->last_rec_stat = (uint32_t)atomic_get(&diag_last_rec_stat);
	out->last_rec_abrt = (uint32_t)atomic_get(&diag_last_rec_abrt);
	out->sda_lvl = gpio_get(I2C1_SDA_PIN) ? 1U : 0U;
	out->scl_lvl = gpio_get(I2C1_SCL_PIN) ? 1U : 0U;
}
