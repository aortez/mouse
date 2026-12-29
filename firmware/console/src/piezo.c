/*
 * Bounded PWM buzzer driver with automatic silence timer.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "piezo.h"

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>

#define PIEZO_MIN_HZ          150U
#define PIEZO_MAX_HZ          5000U
#define PIEZO_MAX_DURATION_MS 600U

static const struct pwm_dt_spec piezo_pwm = PWM_DT_SPEC_GET(DT_NODELABEL(piezo));
static bool piezo_ready;

static void silence_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	(void)pwm_set_pulse_dt(&piezo_pwm, 0U);
}

K_WORK_DELAYABLE_DEFINE(piezo_silence_work, silence_work_handler);

int mouse_piezo_init(void)
{
	if (!pwm_is_ready_dt(&piezo_pwm)) {
		return -ENODEV;
	}
	int err = pwm_set_pulse_dt(&piezo_pwm, 0U);
	if (err != 0) {
		return err;
	}
	piezo_ready = true;
	return 0;
}

int mouse_piezo_play(uint32_t frequency_hz, uint32_t duration_ms)
{
	if (!piezo_ready) {
		return -ENODEV;
	}
	if ((frequency_hz < PIEZO_MIN_HZ) || (frequency_hz > PIEZO_MAX_HZ) || (duration_ms == 0U) ||
	    (duration_ms > PIEZO_MAX_DURATION_MS)) {
		return -EINVAL;
	}

	struct k_work_sync sync;
	(void)k_work_cancel_delayable_sync(&piezo_silence_work, &sync);

	const uint32_t period_ns = PWM_SEC(1U) / frequency_hz;
	/* Gentle 20% duty keeps chirps crisp without being overly piercing. */
	const uint32_t pulse_ns = period_ns / 5U;
	int err = pwm_set_dt(&piezo_pwm, period_ns, pulse_ns);
	if (err != 0) {
		(void)pwm_set_pulse_dt(&piezo_pwm, 0U);
		return err;
	}

	err = k_work_reschedule(&piezo_silence_work, K_MSEC(duration_ms));
	if (err < 0) {
		(void)pwm_set_pulse_dt(&piezo_pwm, 0U);
		return err;
	}
	return 0;
}
