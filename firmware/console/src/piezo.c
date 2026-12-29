/*
 * Bounded 200 Hz modulated PWM piezo + 62.5 kHz ultrasonic PWM-DAC driver (GP2, PWM slice 1A).
 * Drives voice synth, 1-ch C64 arp, 4-ch NES poly synth, and real 4-ch ProTracker .MOD playback.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "piezo.h"

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <hardware/pwm.h>
#include <hardware/regs/intctrl.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>

#include "mod_demo_data.h"
#include "mod_player.h"

#define PIEZO_VOICE_STEP_MS 5U    /* 200 Hz voice modulation */
#define PIEZO_ARP_STEP_MS   16U   /* ~60 Hz C64-style arpeggio sequencer */
#define PIEZO_PWM_SLICE     1U    /* GP2 = PWM_1A_P2 (channel 2 -> slice 1, chan A) */
#define PIEZO_DAC_DECIM     3U    /* 62,500 Hz / 3 = 20,833 Hz audio sample rate */
#define PIEZO_CPU_WINDOW    1000U /* Measure ISR CPU load across 1000 samples (~48 ms) */

enum piezo_mode {
	PIEZO_MODE_IDLE = 0,
	PIEZO_MODE_VOICE,
	PIEZO_MODE_ARP,
	PIEZO_MODE_DAC_CHIP,
	PIEZO_MODE_DAC_MOD,
};

static const struct pwm_dt_spec piezo_pwm = PWM_DT_SPEC_GET(DT_NODELABEL(piezo));
static struct k_spinlock piezo_lock;
static struct mouse_voice_synth piezo_synth;
static struct mouse_chiptune piezo_chip;
static struct mouse_mod_player piezo_mod;
static enum piezo_mode active_mode;
static uint8_t dac_decim;
static bool piezo_ready;

/* Real-time audio ISR CPU telemetry (tenths of a percent of Core 0, e.g. 38 = 3.8%). */
static uint32_t cpu_win_cycles;
static uint32_t cpu_win_start_cyc;
static uint16_t cpu_win_samples;
static volatile uint16_t audio_cpu_pct10;

static void piezo_tick_handler(struct k_work *work);
K_WORK_DELAYABLE_DEFINE(piezo_tick_work, piezo_tick_handler);

static void apply_pwm_output(uint32_t hz, uint8_t duty_pct)
{
	if ((hz < MOUSE_VOICE_MIN_HZ) || (hz > MOUSE_VOICE_MAX_HZ) || (duty_pct == 0U)) {
		(void)pwm_set_pulse_dt(&piezo_pwm, 0U);
		return;
	}
	const uint32_t period_ns = PWM_SEC(1U) / hz;
	const uint32_t pulse_ns = (uint32_t)(((uint64_t)period_ns * duty_pct) / 100U);
	if (pwm_set_dt(&piezo_pwm, period_ns, pulse_ns) != 0) {
		(void)pwm_set_pulse_dt(&piezo_pwm, 0U);
	}
}

static void stop_dac_hardware_locked(void)
{
	pwm_set_irq_enabled(PIEZO_PWM_SLICE, false);
	pwm_clear_irq(PIEZO_PWM_SLICE);
	pwm_set_chan_level(PIEZO_PWM_SLICE, PWM_CHAN_A, 0U);
	dac_decim = 0U;
	cpu_win_cycles = 0U;
	cpu_win_samples = 0U;
	audio_cpu_pct10 = 0U;
}

static void start_dac_hardware_locked(enum piezo_mode mode)
{
	active_mode = mode;
	dac_decim = 0U;
	cpu_win_cycles = 0U;
	cpu_win_samples = 0U;
	cpu_win_start_cyc = k_cycle_get_32();
	audio_cpu_pct10 = 0U;

	pwm_set_enabled(PIEZO_PWM_SLICE, false);
	pwm_set_clkdiv_int_frac(PIEZO_PWM_SLICE, 1U, 0U);
	pwm_set_wrap(PIEZO_PWM_SLICE, MOUSE_MOD_PWM_TOP);
	pwm_set_chan_level(PIEZO_PWM_SLICE, PWM_CHAN_A, MOUSE_MOD_PWM_TOP / 2U);
	pwm_clear_irq(PIEZO_PWM_SLICE);
	pwm_set_irq_enabled(PIEZO_PWM_SLICE, true);
	pwm_set_enabled(PIEZO_PWM_SLICE, true);
}

static void piezo_pwm_wrap_isr(const void *arg)
{
	ARG_UNUSED(arg);

	if ((pwm_get_irq_status_mask() & (1U << PIEZO_PWM_SLICE)) == 0U) {
		return;
	}
	pwm_clear_irq(PIEZO_PWM_SLICE);

	if (++dac_decim < PIEZO_DAC_DECIM) {
		return;
	}
	dac_decim = 0U;

	const uint32_t t0 = k_cycle_get_32();
	k_spinlock_key_t key = k_spin_lock(&piezo_lock);
	uint16_t level = MOUSE_MOD_PWM_TOP / 2U;
	bool keep_going = false;

	if (active_mode == PIEZO_MODE_DAC_CHIP) {
		keep_going = mouse_chiptune_next_dac_sample(&piezo_chip, &level);
	} else if (active_mode == PIEZO_MODE_DAC_MOD) {
		keep_going = mouse_mod_next_sample(&piezo_mod, &level);
	} else {
		stop_dac_hardware_locked();
		k_spin_unlock(&piezo_lock, key);
		return;
	}

	if (keep_going) {
		pwm_set_chan_level(PIEZO_PWM_SLICE, PWM_CHAN_A, level);
		const uint32_t t1 = k_cycle_get_32();
		cpu_win_cycles += (uint32_t)(t1 - t0);
		if (++cpu_win_samples >= PIEZO_CPU_WINDOW) {
			const uint32_t wall = (uint32_t)(t1 - cpu_win_start_cyc);
			if (wall > 0U) {
				const uint32_t pct10 =
					(uint32_t)(((uint64_t)cpu_win_cycles * 1000ULL) / wall);
				audio_cpu_pct10 = (pct10 > 1000U) ? 1000U : (uint16_t)pct10;
			}
			cpu_win_cycles = 0U;
			cpu_win_samples = 0U;
			cpu_win_start_cyc = t1;
		}
	} else {
		stop_dac_hardware_locked();
		active_mode = PIEZO_MODE_IDLE;
	}
	k_spin_unlock(&piezo_lock, key);
}

static void piezo_tick_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	if (!piezo_ready) {
		return;
	}

	uint32_t hz = 0U;
	uint8_t duty = 0U;
	bool keep_going = false;
	uint32_t next_ms = PIEZO_VOICE_STEP_MS;

	k_spinlock_key_t key = k_spin_lock(&piezo_lock);
	if (active_mode == PIEZO_MODE_VOICE) {
		keep_going = mouse_voice_step(&piezo_synth, PIEZO_VOICE_STEP_MS, &hz, &duty);
		next_ms = PIEZO_VOICE_STEP_MS;
		if (!keep_going && (duty == 0U)) {
			active_mode = PIEZO_MODE_IDLE;
		}
	} else if (active_mode == PIEZO_MODE_ARP) {
		keep_going = mouse_chiptune_step_arp(&piezo_chip, &hz, &duty);
		next_ms = PIEZO_ARP_STEP_MS;
		if (!keep_going) {
			active_mode = PIEZO_MODE_IDLE;
		}
	} else if (active_mode == PIEZO_MODE_IDLE) {
		/* Silence final note slice cleanly (e.g. final tick of Track A or Voice). */
		k_spin_unlock(&piezo_lock, key);
		apply_pwm_output(0U, 0U);
		return;
	} else {
		k_spin_unlock(&piezo_lock, key);
		return;
	}
	k_spin_unlock(&piezo_lock, key);

	apply_pwm_output(hz, duty);
	if (keep_going || (duty > 0U)) {
		(void)k_work_reschedule(&piezo_tick_work, K_MSEC(next_ms));
	}
}

static int start_direct_playback(enum piezo_mode mode, uint32_t step_ms)
{
	uint32_t hz = 0U;
	uint8_t duty = 0U;
	bool keep_going = false;

	k_spinlock_key_t key = k_spin_lock(&piezo_lock);
	stop_dac_hardware_locked();
	active_mode = mode;
	if (mode == PIEZO_MODE_VOICE) {
		keep_going = mouse_voice_step(&piezo_synth, PIEZO_VOICE_STEP_MS, &hz, &duty);
	} else if (mode == PIEZO_MODE_ARP) {
		keep_going = mouse_chiptune_step_arp(&piezo_chip, &hz, &duty);
	}
	k_spin_unlock(&piezo_lock, key);

	apply_pwm_output(hz, duty);
	if (keep_going || (duty > 0U)) {
		const int err = k_work_reschedule(&piezo_tick_work, K_MSEC(step_ms));
		if (err < 0) {
			(void)pwm_set_pulse_dt(&piezo_pwm, 0U);
			return err;
		}
	}
	return 0;
}

int mouse_piezo_init(void)
{
	if (!pwm_is_ready_dt(&piezo_pwm)) {
		return -ENODEV;
	}
	int err = pwm_set_pulse_dt(&piezo_pwm, 0U);
	if (err != 0) {
		return err;
	}

	k_spinlock_key_t key = k_spin_lock(&piezo_lock);
	mouse_voice_init(&piezo_synth);
	mouse_chiptune_init(&piezo_chip);
	mouse_mod_init(&piezo_mod);
	active_mode = PIEZO_MODE_IDLE;
	dac_decim = 0U;
	audio_cpu_pct10 = 0U;
	k_spin_unlock(&piezo_lock, key);

	IRQ_CONNECT(PWM_IRQ_WRAP, 0, piezo_pwm_wrap_isr, NULL, 0);
	irq_enable(PWM_IRQ_WRAP);

	piezo_ready = true;
	return 0;
}

uint16_t mouse_piezo_audio_cpu_pct10(void)
{
	return audio_cpu_pct10;
}

void mouse_piezo_stop(void)
{
	if (!piezo_ready) {
		return;
	}
	(void)k_work_cancel_delayable(&piezo_tick_work);
	k_spinlock_key_t key = k_spin_lock(&piezo_lock);
	stop_dac_hardware_locked();
	mouse_voice_stop(&piezo_synth);
	mouse_chiptune_stop(&piezo_chip);
	mouse_mod_stop(&piezo_mod);
	active_mode = PIEZO_MODE_IDLE;
	k_spin_unlock(&piezo_lock, key);
	(void)pwm_set_pulse_dt(&piezo_pwm, 0U);
}

void mouse_piezo_set_volume(uint8_t volume_pct)
{
	k_spinlock_key_t key = k_spin_lock(&piezo_lock);
	mouse_voice_set_volume(&piezo_synth, volume_pct);
	mouse_chiptune_set_volume(&piezo_chip, volume_pct);
	mouse_mod_set_volume(&piezo_mod, volume_pct);
	const bool in_dac = (active_mode == PIEZO_MODE_DAC_CHIP) ||
			    (active_mode == PIEZO_MODE_DAC_MOD);
	k_spin_unlock(&piezo_lock, key);
	/* Never call pwm_set_pulse_dt() in DAC mode; it would overwrite the 62.5 kHz carrier. */
	if ((volume_pct == 0U) && piezo_ready && !in_dac) {
		(void)pwm_set_pulse_dt(&piezo_pwm, 0U);
	}
}

int mouse_piezo_play(uint32_t frequency_hz, uint32_t duration_ms)
{
	if (!piezo_ready) {
		return -ENODEV;
	}
	if ((frequency_hz < MOUSE_VOICE_MIN_HZ) || (frequency_hz > MOUSE_VOICE_MAX_HZ) ||
	    (duration_ms == 0U) || (duration_ms > MOUSE_VOICE_MAX_DUR_MS)) {
		return -EINVAL;
	}
	k_spinlock_key_t key = k_spin_lock(&piezo_lock);
	mouse_chiptune_stop(&piezo_chip);
	mouse_mod_stop(&piezo_mod);
	const bool ok = mouse_voice_load_tone(&piezo_synth, frequency_hz, duration_ms);
	k_spin_unlock(&piezo_lock, key);
	return ok ? start_direct_playback(PIEZO_MODE_VOICE, PIEZO_VOICE_STEP_MS) : -EINVAL;
}

int mouse_piezo_play_voice(enum mouse_voice_id id)
{
	if (!piezo_ready) {
		return -ENODEV;
	}
	k_spinlock_key_t key = k_spin_lock(&piezo_lock);
	mouse_chiptune_stop(&piezo_chip);
	mouse_mod_stop(&piezo_mod);
	const bool ok = mouse_voice_load_preset(&piezo_synth, id);
	k_spin_unlock(&piezo_lock, key);
	return ok ? start_direct_playback(PIEZO_MODE_VOICE, PIEZO_VOICE_STEP_MS) : -EINVAL;
}

int mouse_piezo_play_chirp(const struct mouse_voice_syllable *syl)
{
	if (!piezo_ready) {
		return -ENODEV;
	}
	k_spinlock_key_t key = k_spin_lock(&piezo_lock);
	mouse_chiptune_stop(&piezo_chip);
	mouse_mod_stop(&piezo_mod);
	const bool ok = mouse_voice_load_chirp(&piezo_synth, syl);
	k_spin_unlock(&piezo_lock, key);
	return ok ? start_direct_playback(PIEZO_MODE_VOICE, PIEZO_VOICE_STEP_MS) : -EINVAL;
}

int mouse_piezo_speak(const char *text)
{
	if (!piezo_ready) {
		return -ENODEV;
	}
	k_spinlock_key_t key = k_spin_lock(&piezo_lock);
	mouse_chiptune_stop(&piezo_chip);
	mouse_mod_stop(&piezo_mod);
	const bool ok = mouse_voice_load_babble(&piezo_synth, text);
	k_spin_unlock(&piezo_lock, key);
	return ok ? start_direct_playback(PIEZO_MODE_VOICE, PIEZO_VOICE_STEP_MS) : -EINVAL;
}

int mouse_piezo_play_song(enum mouse_song_id song)
{
	if (!piezo_ready) {
		return -ENODEV;
	}
	if (song == MOUSE_SONG_NONE) {
		mouse_piezo_stop();
		return 0;
	}

	(void)k_work_cancel_delayable(&piezo_tick_work);

	if (song == MOUSE_SONG_MOD) {
		k_spinlock_key_t key = k_spin_lock(&piezo_lock);
		stop_dac_hardware_locked();
		mouse_voice_stop(&piezo_synth);
		mouse_chiptune_stop(&piezo_chip);
		const bool ok =
			mouse_mod_load(&piezo_mod, mouse_demo_mod_data, mouse_demo_mod_data_len,
				       false);
		if (ok) {
			start_dac_hardware_locked(PIEZO_MODE_DAC_MOD);
		}
		k_spin_unlock(&piezo_lock, key);
		return ok ? 0 : -EINVAL;
	}

	k_spinlock_key_t key = k_spin_lock(&piezo_lock);
	stop_dac_hardware_locked();
	mouse_voice_stop(&piezo_synth);
	mouse_mod_stop(&piezo_mod);
	const bool ok = mouse_chiptune_start(&piezo_chip, song);
	const bool dac = ok && mouse_chiptune_is_dac_mode(&piezo_chip);
	if (dac) {
		start_dac_hardware_locked(PIEZO_MODE_DAC_CHIP);
	}
	k_spin_unlock(&piezo_lock, key);

	if (!ok) {
		return -EINVAL;
	}
	if (dac) {
		return 0;
	}
	return start_direct_playback(PIEZO_MODE_ARP, PIEZO_ARP_STEP_MS);
}
