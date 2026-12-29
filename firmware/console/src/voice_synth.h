/*
 * Portable 200 Hz PWM modulation voice synthesizer for Mouse's passive piezo buzzer.
 * Supports pitch glides, triangle vibrato, duty-cycle attack/release envelopes,
 * expressive multi-syllable Mouse presets, and procedural text-to-babble speech.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef MOUSE_CONSOLE_VOICE_SYNTH_H_
#define MOUSE_CONSOLE_VOICE_SYNTH_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MOUSE_VOICE_MAX_SYLLABLES 12U
#define MOUSE_VOICE_MIN_HZ        150U
#define MOUSE_VOICE_MAX_HZ        5000U
#define MOUSE_VOICE_MAX_DUR_MS    600U
#define MOUSE_VOICE_MAX_DUTY_PCT  45U

enum mouse_voice_id {
	MOUSE_VOICE_NONE = 0,
	MOUSE_VOICE_BOOT,
	MOUSE_VOICE_SQUEAK,
	MOUSE_VOICE_HAPPY,
	MOUSE_VOICE_CURIOUS,
	MOUSE_VOICE_THINKING,
	MOUSE_VOICE_WHOA,
	MOUSE_VOICE_ALERT,
	MOUSE_VOICE_UH_OH,
	MOUSE_VOICE_SLEEPY,
	MOUSE_VOICE_CHARGING,
	MOUSE_VOICE_ERROR,
	MOUSE_VOICE_TICK,
	MOUSE_VOICE_COUNT
};

struct mouse_voice_syllable {
	uint16_t start_hz;
	uint16_t end_hz;
	uint16_t duration_ms;
	uint16_t pause_ms;
	uint8_t duty_pct;        /* Peak duty 1..45% (shaped by attack/release envelope) */
	uint8_t vibrato_hz;      /* 0 = none, 1..60 Hz FM wobble */
	uint8_t vibrato_pct;     /* 0..25% frequency deviation */
};

struct mouse_voice_synth {
	struct mouse_voice_syllable queue[MOUSE_VOICE_MAX_SYLLABLES];
	uint8_t count;
	uint8_t index;
	uint16_t elapsed_ms;
	bool in_pause;
	bool active;
	uint8_t volume_pct; /* Master volume scaling 0..100% (default 80%) */
};

const char *mouse_voice_name(enum mouse_voice_id id);
bool mouse_voice_from_name(const char *name, enum mouse_voice_id *out);

void mouse_voice_init(struct mouse_voice_synth *synth);
void mouse_voice_set_volume(struct mouse_voice_synth *synth, uint8_t volume_pct);
void mouse_voice_stop(struct mouse_voice_synth *synth);

bool mouse_voice_load_preset(struct mouse_voice_synth *synth, enum mouse_voice_id id);
bool mouse_voice_load_tone(struct mouse_voice_synth *synth, uint32_t hz, uint32_t duration_ms);
bool mouse_voice_load_chirp(struct mouse_voice_synth *synth,
			    const struct mouse_voice_syllable *syl);
bool mouse_voice_load_babble(struct mouse_voice_synth *synth, const char *text);

/*
 * Advance synthesizer by `dt_ms` (typically 5 ms at 200 Hz).
 * Outputs instantaneous `out_hz` and `out_duty_pct` (0 = silent during pause/end).
 * Returns true while synth remains active (caller should keep ticking).
 */
bool mouse_voice_step(struct mouse_voice_synth *synth, uint16_t dt_ms, uint32_t *out_hz,
		      uint8_t *out_duty_pct);

#endif /* MOUSE_CONSOLE_VOICE_SYNTH_H_ */
