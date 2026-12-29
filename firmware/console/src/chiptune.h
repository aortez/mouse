/*
 * Portable retro chiptune engine for Mouse Console:
 *   - Track A (ARP):  1-channel loud C64/ZX-style fast arpeggio + drum bursts (direct PWM)
 *   - Track B (POLY): True 4-channel NES/Game Boy synth (2x Pulse + Saw Bass + LFSR Drums)
 *   - Track C (MOD):  4-channel Amiga-style wavetable/pluck tracker preview
 *
 * Pure integer fixed-point math; runs at 20,833 Hz on RP2040 (62.5 kHz PWM-DAC) and in host tests.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef MOUSE_CONSOLE_CHIPTUNE_H_
#define MOUSE_CONSOLE_CHIPTUNE_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MOUSE_CHIP_SAMPLE_RATE 20833U /* 62,500 Hz PWM carrier / 3 */
#define MOUSE_CHIP_PWM_TOP     1999U  /* 125 MHz / 2000 = 62.5 kHz ultrasonic carrier */

enum mouse_song_id {
	MOUSE_SONG_NONE = 0,
	MOUSE_SONG_ARP,  /* Track A: loud 1-channel direct PWM arpeggio + drums */
	MOUSE_SONG_POLY, /* Track B: true 4-channel polyphonic NES/GB PWM-DAC */
	MOUSE_SONG_MOD,  /* Track C: 4-channel Amiga-style wavetable MOD preview */
	MOUSE_SONG_COUNT
};

struct mouse_chip_channel {
	uint32_t phase;     /* 32-bit phase accumulator */
	uint32_t phase_inc; /* phase increment per sample */
	uint16_t env;       /* 0..1024 envelope amplitude */
	uint16_t decay;     /* envelope decrement per 60 Hz tick */
	uint8_t wave;       /* 0=pulse25, 1=pulse50, 2=saw, 3=noise, 4=pluck, 5=bell */
	uint8_t kick_ticks; /* >0 for rapid pitch-drop kick drum */
};

struct mouse_chiptune {
	enum mouse_song_id song;
	bool active;
	uint8_t volume_pct; /* 0..100 */

	/* Sequencer state (60 Hz tick / 16th-note rows). */
	uint16_t row;
	uint8_t row_ticks;
	uint8_t ticks_per_row;
	uint16_t sample_tick_rem;

	/* Track A (direct resonant PWM) instantaneous state. */
	uint16_t arp_notes[3];
	uint8_t arp_count;
	uint8_t arp_idx;
	uint8_t arp_drum; /* 0=none, 1=kick, 2=snare, 3=hat */
	uint8_t arp_drum_ticks;
	uint8_t arp_duty;

	/* Track B & C (4-channel 20.8 kHz PWM-DAC) channels + LFSR noise. */
	struct mouse_chip_channel ch[4];
	uint16_t lfsr;
};

const char *mouse_song_name(enum mouse_song_id id);
bool mouse_song_from_name(const char *name, enum mouse_song_id *out);

void mouse_chiptune_init(struct mouse_chiptune *chip);
void mouse_chiptune_set_volume(struct mouse_chiptune *chip, uint8_t volume_pct);
bool mouse_chiptune_start(struct mouse_chiptune *chip, enum mouse_song_id song);
void mouse_chiptune_stop(struct mouse_chiptune *chip);
bool mouse_chiptune_is_dac_mode(const struct mouse_chiptune *chip);

/*
 * Track A (direct PWM): advance by 16 ms (~60 Hz) and output resonant PWM freq & duty.
 * Returns true while song remains active.
 */
bool mouse_chiptune_step_arp(struct mouse_chiptune *chip, uint32_t *out_hz, uint8_t *out_duty_pct);

/*
 * Track B & C (62.5 kHz PWM-DAC): synthesize next sample at 20,833 Hz.
 * Writes PWM level in 0..MOUSE_CHIP_PWM_TOP (centered at 1000).
 * Returns true while song remains active.
 */
bool mouse_chiptune_next_dac_sample(struct mouse_chiptune *chip, uint16_t *out_pwm_level);

#endif /* MOUSE_CONSOLE_CHIPTUNE_H_ */
