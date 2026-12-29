/*
 * Standard 4-channel Amiga ProTracker (M.K. / 4CHN / FLT4) .MOD player.
 * Pure fixed-point integer C, zero heap allocation, XIP-flash safe.
 * Includes piezo high-pass pre-emphasis and soft-clipping for loud 62.5 kHz PWM-DAC playback.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef MOUSE_CONSOLE_MOD_PLAYER_H_
#define MOUSE_CONSOLE_MOD_PLAYER_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MOUSE_MOD_SAMPLE_RATE 20833U /* 62,500 Hz PWM carrier / 3 */
#define MOUSE_MOD_PWM_TOP     1999U  /* 125 MHz / 2000 = 62.5 kHz ultrasonic carrier */
#define MOUSE_MOD_MAX_SAMPLES 31U
#define MOUSE_MOD_CHANNELS    4U

struct mouse_mod_sample_info {
	const int8_t *data;
	uint32_t len_bytes;
	uint32_t loop_start;
	uint32_t loop_len;
	uint8_t volume;    /* 0..64 */
	int8_t finetune;   /* -8..+7 */
};

struct mouse_mod_channel {
	uint8_t sample_idx; /* 1..31, 0 = none */
	uint8_t volume;     /* 0..64 */
	uint16_t period;    /* Amiga PAL period (113..856) */
	uint16_t target_period;
	uint32_t pos_fp;    /* 20.12 fixed-point sample position */
	uint32_t step_fp;   /* 20.12 fixed-point increment per output sample */
	bool playing;

	/* Effect memory */
	uint8_t effect;
	uint8_t param;
	uint8_t porta_speed;
	uint8_t vib_speed;
	uint8_t vib_depth;
	uint8_t vib_phase;
};

struct mouse_mod_player {
	const uint8_t *mod_data;
	size_t mod_size;
	const uint8_t *patterns;
	uint8_t song_len;
	uint8_t order[128];
	uint16_t num_patterns;
	struct mouse_mod_sample_info samples[MOUSE_MOD_MAX_SAMPLES];

	struct mouse_mod_channel ch[MOUSE_MOD_CHANNELS];
	bool active;
	bool loop_song;
	uint8_t volume_pct; /* 0..100 */

	/* Timing & deferred pattern jump/break */
	uint8_t speed; /* ticks per row (default 6) */
	uint8_t bpm;   /* CIA BPM (default 125) */
	uint16_t samples_per_tick;
	uint16_t tick_sample_rem;
	uint8_t tick;
	uint8_t order_idx;
	uint8_t row;
	bool pending_jump;
	uint8_t jump_order;
	uint8_t jump_row;

	/* Piezo pre-emphasis high-pass state */
	int32_t hp_lp_state;
};

void mouse_mod_init(struct mouse_mod_player *mp);
void mouse_mod_set_volume(struct mouse_mod_player *mp, uint8_t volume_pct);
void mouse_mod_stop(struct mouse_mod_player *mp);

/*
 * Parse and start a standard 4-channel ProTracker .MOD binary in ROM/flash/RAM.
 * Validates header signature, pattern count, and every sample offset against `len`.
 */
bool mouse_mod_load(struct mouse_mod_player *mp, const uint8_t *data, size_t len, bool loop_song);

/*
 * Synthesize one audio sample at MOUSE_MOD_SAMPLE_RATE (20,833 Hz).
 * Writes ultrasonic PWM level in 0..MOUSE_MOD_PWM_TOP. Returns true while active.
 */
bool mouse_mod_next_sample(struct mouse_mod_player *mp, uint16_t *out_pwm_level);

#endif /* MOUSE_CONSOLE_MOD_PLAYER_H_ */
