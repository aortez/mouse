/*
 * Portable 200 Hz PWM modulation voice synthesizer for Mouse's passive piezo buzzer.
 * Pure integer arithmetic — zero floating point, zero dynamic allocation.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "voice_synth.h"

#include <ctype.h>
#include <stddef.h>
#include <string.h>

#include "portable_util.h"

static const char *const voice_names[MOUSE_VOICE_COUNT] = {
	[MOUSE_VOICE_NONE] = "none",
	[MOUSE_VOICE_BOOT] = "boot",
	[MOUSE_VOICE_SQUEAK] = "squeak",
	[MOUSE_VOICE_HAPPY] = "happy",
	[MOUSE_VOICE_CURIOUS] = "curious",
	[MOUSE_VOICE_THINKING] = "thinking",
	[MOUSE_VOICE_WHOA] = "whoa",
	[MOUSE_VOICE_ALERT] = "alert",
	[MOUSE_VOICE_UH_OH] = "uh_oh",
	[MOUSE_VOICE_SLEEPY] = "sleepy",
	[MOUSE_VOICE_CHARGING] = "charging",
	[MOUSE_VOICE_ERROR] = "error",
	[MOUSE_VOICE_TICK] = "tick",
};

const char *mouse_voice_name(enum mouse_voice_id id)
{
	if ((unsigned int)id >= (unsigned int)MOUSE_VOICE_COUNT) {
		return "none";
	}
	return voice_names[id];
}

static bool streq_ci(const char *a, const char *b)
{
	while ((*a != '\0') && (*b != '\0')) {
		if (tolower((unsigned char)*a) != tolower((unsigned char)*b)) {
			return false;
		}
		++a;
		++b;
	}
	return (*a == '\0') && (*b == '\0');
}

bool mouse_voice_from_name(const char *name, enum mouse_voice_id *out)
{
	if ((name == NULL) || (out == NULL)) {
		return false;
	}
	for (size_t i = 1U; i < MOUSE_ARRAY_SIZE(voice_names); ++i) {
		if (streq_ci(name, voice_names[i])) {
			*out = (enum mouse_voice_id)i;
			return true;
		}
	}
	return false;
}

void mouse_voice_init(struct mouse_voice_synth *synth)
{
	if (synth == NULL) {
		return;
	}
	memset(synth, 0, sizeof(*synth));
	synth->volume_pct = 80U;
}

void mouse_voice_set_volume(struct mouse_voice_synth *synth, uint8_t volume_pct)
{
	if (synth == NULL) {
		return;
	}
	synth->volume_pct = (uint8_t)MOUSE_MIN(volume_pct, 100U);
}

void mouse_voice_stop(struct mouse_voice_synth *synth)
{
	if (synth == NULL) {
		return;
	}
	synth->count = 0U;
	synth->index = 0U;
	synth->elapsed_ms = 0U;
	synth->in_pause = false;
	synth->active = false;
}

static struct mouse_voice_syllable clamp_syllable(const struct mouse_voice_syllable *in)
{
	struct mouse_voice_syllable s = *in;
	s.start_hz = (uint16_t)MOUSE_CLAMP(s.start_hz, MOUSE_VOICE_MIN_HZ, MOUSE_VOICE_MAX_HZ);
	s.end_hz = (uint16_t)MOUSE_CLAMP(s.end_hz, MOUSE_VOICE_MIN_HZ, MOUSE_VOICE_MAX_HZ);
	s.duration_ms = (uint16_t)MOUSE_CLAMP(s.duration_ms, 10U, MOUSE_VOICE_MAX_DUR_MS);
	s.pause_ms = (uint16_t)MOUSE_MIN(s.pause_ms, 250U);
	s.duty_pct = (uint8_t)MOUSE_CLAMP(s.duty_pct, 2U, MOUSE_VOICE_MAX_DUTY_PCT);
	s.vibrato_hz = (uint8_t)MOUSE_MIN(s.vibrato_hz, 60U);
	s.vibrato_pct = (uint8_t)MOUSE_MIN(s.vibrato_pct, 25U);
	return s;
}

static bool load_sequence(struct mouse_voice_synth *synth,
			  const struct mouse_voice_syllable *seq, size_t len)
{
	if ((synth == NULL) || (seq == NULL) || (len == 0U)) {
		return false;
	}
	const size_t n = MOUSE_MIN(len, (size_t)MOUSE_VOICE_MAX_SYLLABLES);
	for (size_t i = 0U; i < n; ++i) {
		synth->queue[i] = clamp_syllable(&seq[i]);
	}
	synth->count = (uint8_t)n;
	synth->index = 0U;
	synth->elapsed_ms = 0U;
	synth->in_pause = false;
	synth->active = true;
	return true;
}

bool mouse_voice_load_tone(struct mouse_voice_synth *synth, uint32_t hz, uint32_t duration_ms)
{
	const struct mouse_voice_syllable syl = {
		.start_hz = (uint16_t)MOUSE_CLAMP(hz, MOUSE_VOICE_MIN_HZ, MOUSE_VOICE_MAX_HZ),
		.end_hz = (uint16_t)MOUSE_CLAMP(hz, MOUSE_VOICE_MIN_HZ, MOUSE_VOICE_MAX_HZ),
		.duration_ms = (uint16_t)MOUSE_CLAMP(duration_ms, 10U, MOUSE_VOICE_MAX_DUR_MS),
		.pause_ms = 0U,
		.duty_pct = 20U,
		.vibrato_hz = 0U,
		.vibrato_pct = 0U,
	};
	return load_sequence(synth, &syl, 1U);
}

bool mouse_voice_load_chirp(struct mouse_voice_synth *synth,
			    const struct mouse_voice_syllable *syl)
{
	if (syl == NULL) {
		return false;
	}
	return load_sequence(synth, syl, 1U);
}

bool mouse_voice_load_preset(struct mouse_voice_synth *synth, enum mouse_voice_id id)
{
	static const struct mouse_voice_syllable seq_boot[] = {
		{660, 880, 55, 20, 18, 0, 0},
		{990, 1320, 60, 20, 22, 16, 2},
		{1480, 1860, 85, 0, 24, 24, 3},
	};
	static const struct mouse_voice_syllable seq_squeak[] = {
		/* Cute rapid mouse double-squeak! */
		{1950, 3250, 55, 30, 22, 28, 4},
		{2350, 3650, 70, 0, 24, 32, 5},
	};
	static const struct mouse_voice_syllable seq_happy[] = {
		{1080, 1520, 60, 20, 20, 18, 3},
		{1440, 2120, 65, 20, 24, 24, 4},
		{1960, 2720, 95, 0, 26, 28, 5},
	};
	static const struct mouse_voice_syllable seq_curious[] = {
		/* Inquisitive Wall-E upward "hmm?" warble + tiny follow-up chirp. */
		{680, 1360, 120, 35, 22, 22, 5},
		{1520, 1880, 45, 0, 18, 0, 0},
	};
	static const struct mouse_voice_syllable seq_thinking[] = {
		{640, 590, 45, 40, 12, 12, 2},
		{720, 790, 50, 40, 13, 14, 2},
		{690, 650, 55, 0, 12, 12, 2},
	};
	static const struct mouse_voice_syllable seq_whoa[] = {
		/* Startled jump + wobbly recovery when picked up or bumped. */
		{860, 2380, 65, 15, 28, 34, 6},
		{2050, 1280, 95, 0, 22, 26, 7},
	};
	static const struct mouse_voice_syllable seq_alert[] = {
		{980, 760, 65, 30, 28, 0, 0},
		{920, 680, 75, 0, 28, 0, 0},
	};
	static const struct mouse_voice_syllable seq_uh_oh[] = {
		/* Unmistakable descending "uh-oh!" cliff warning. */
		{1420, 1020, 75, 30, 30, 18, 3},
		{940, 360, 165, 0, 32, 20, 4},
	};
	static const struct mouse_voice_syllable seq_sleepy[] = {
		/* Gentle slow descending yawn. */
		{780, 320, 250, 0, 12, 8, 4},
	};
	static const struct mouse_voice_syllable seq_charging[] = {
		{523, 659, 65, 15, 16, 0, 0},
		{659, 784, 65, 15, 18, 0, 0},
		{784, 1047, 110, 0, 20, 14, 2},
	};
	static const struct mouse_voice_syllable seq_error[] = {
		{370, 260, 70, 25, 24, 0, 0},
		{280, 200, 95, 0, 24, 0, 0},
	};
	static const struct mouse_voice_syllable seq_tick[] = {
		{1480, 1920, 18, 0, 15, 0, 0},
	};

	switch (id) {
	case MOUSE_VOICE_BOOT:
		return load_sequence(synth, seq_boot, MOUSE_ARRAY_SIZE(seq_boot));
	case MOUSE_VOICE_SQUEAK:
		return load_sequence(synth, seq_squeak, MOUSE_ARRAY_SIZE(seq_squeak));
	case MOUSE_VOICE_HAPPY:
		return load_sequence(synth, seq_happy, MOUSE_ARRAY_SIZE(seq_happy));
	case MOUSE_VOICE_CURIOUS:
		return load_sequence(synth, seq_curious, MOUSE_ARRAY_SIZE(seq_curious));
	case MOUSE_VOICE_THINKING:
		return load_sequence(synth, seq_thinking, MOUSE_ARRAY_SIZE(seq_thinking));
	case MOUSE_VOICE_WHOA:
		return load_sequence(synth, seq_whoa, MOUSE_ARRAY_SIZE(seq_whoa));
	case MOUSE_VOICE_ALERT:
		return load_sequence(synth, seq_alert, MOUSE_ARRAY_SIZE(seq_alert));
	case MOUSE_VOICE_UH_OH:
		return load_sequence(synth, seq_uh_oh, MOUSE_ARRAY_SIZE(seq_uh_oh));
	case MOUSE_VOICE_SLEEPY:
		return load_sequence(synth, seq_sleepy, MOUSE_ARRAY_SIZE(seq_sleepy));
	case MOUSE_VOICE_CHARGING:
		return load_sequence(synth, seq_charging, MOUSE_ARRAY_SIZE(seq_charging));
	case MOUSE_VOICE_ERROR:
		return load_sequence(synth, seq_error, MOUSE_ARRAY_SIZE(seq_error));
	case MOUSE_VOICE_TICK:
		return load_sequence(synth, seq_tick, MOUSE_ARRAY_SIZE(seq_tick));
	case MOUSE_VOICE_NONE:
	default:
		return false;
	}
}

/*
 * Deterministic R2-D2 / Mouse babble generator from arbitrary short text.
 * Maps words/vowels/punctuation into 3..8 musical gliding syllables using a
 * pentatonic-ish base table so every phrase sounds playful and speech-like.
 */
bool mouse_voice_load_babble(struct mouse_voice_synth *synth, const char *text)
{
	if ((synth == NULL) || (text == NULL) || (text[0] == '\0')) {
		return false;
	}

	static const uint16_t notes_hz[8] = {784, 880, 1047, 1175, 1319, 1568, 1760, 2093};

	/* Compute deterministic FNV-1a hash and inspect ending punctuation. */
	uint32_t h = 2166136261U;
	size_t len = 0U;
	char last_nonspace = '\0';
	for (const char *p = text; *p != '\0'; ++p) {
		h ^= (uint8_t)*p;
		h *= 16777619U;
		if (*p != ' ') {
			last_nonspace = *p;
		}
		++len;
	}

	const bool is_question = (last_nonspace == '?');
	const bool is_excited = (last_nonspace == '!');
	const size_t n_syl = (size_t)MOUSE_CLAMP((int)((len / 5U) + 3U), 3, 8);

	struct mouse_voice_syllable seq[8];
	uint32_t rng = h ^ 0x9e3779b9U;
	for (size_t i = 0U; i < n_syl; ++i) {
		/* xorshift32 for crisp deterministic melodic variety per syllable. */
		rng ^= rng << 13;
		rng ^= rng >> 17;
		rng ^= rng << 5;

		uint16_t base = notes_hz[rng & 7U];
		if (is_excited) {
			base = (uint16_t)((uint32_t)base * 5U / 4U);
		}
		const int32_t bend_pct = ((int32_t)((rng >> 3) % 41U) - 20); /* -20%..+20% */
		uint16_t end = (uint16_t)(((int32_t)base * (100 + bend_pct)) / 100);
		uint16_t dur = (uint16_t)(42U + ((rng >> 9) % 48U));
		uint16_t pause = (uint16_t)(18U + ((rng >> 15) % 28U));
		uint8_t vib_hz = (uint8_t)(((rng >> 20) & 1U) ? (18U + ((rng >> 21) % 16U)) : 0U);
		uint8_t vib_pct = (vib_hz > 0U) ? (uint8_t)(3U + ((rng >> 25) % 4U)) : 0U;

		/* Inflect the final syllable according to sentence punctuation. */
		if (i + 1U == n_syl) {
			pause = 0U;
			if (is_question) {
				base = (uint16_t)MOUSE_CLAMP(base, 880U, 1500U);
				end = (uint16_t)((uint32_t)base * 165U / 100U);
				dur = 110U;
				vib_hz = 22U;
				vib_pct = 4U;
			} else if (is_excited) {
				base = (uint16_t)MOUSE_CLAMP(base, 1400U, 2400U);
				end = (uint16_t)((uint32_t)base * 145U / 100U);
				dur = 80U;
				vib_hz = 30U;
				vib_pct = 5U;
			} else {
				/* Calm falling cadence on statements. */
				end = (uint16_t)((uint32_t)base * 82U / 100U);
				dur = 75U;
			}
		}

		seq[i].start_hz = base;
		seq[i].end_hz = end;
		seq[i].duration_ms = dur;
		seq[i].pause_ms = pause;
		seq[i].duty_pct = is_excited ? 24U : 20U;
		seq[i].vibrato_hz = vib_hz;
		seq[i].vibrato_pct = vib_pct;
	}

	return load_sequence(synth, seq, n_syl);
}

/* Signed triangle wave in -256..+256 for smooth integer vibrato. */
static int32_t tri_wave_256(uint32_t elapsed_ms, uint8_t vib_hz)
{
	if (vib_hz == 0U) {
		return 0;
	}
	const uint32_t period_ms = MOUSE_MAX(1000U / (uint32_t)vib_hz, 4U);
	const uint32_t phase = elapsed_ms % period_ms;
	const uint32_t quarter = period_ms / 4U;
	if (quarter == 0U) {
		return 0;
	}
	if (phase < quarter) {
		return (int32_t)((phase * 256U) / quarter);
	}
	if (phase < (3U * quarter)) {
		return 256 - (int32_t)(((phase - quarter) * 512U) / (2U * quarter));
	}
	return -256 + (int32_t)(((phase - (3U * quarter)) * 256U) / quarter);
}

bool mouse_voice_step(struct mouse_voice_synth *synth, uint16_t dt_ms, uint32_t *out_hz,
		      uint8_t *out_duty_pct)
{
	if (out_hz != NULL) {
		*out_hz = 0U;
	}
	if (out_duty_pct != NULL) {
		*out_duty_pct = 0U;
	}
	if ((synth == NULL) || !synth->active || (synth->index >= synth->count)) {
		if (synth != NULL) {
			synth->active = false;
		}
		return false;
	}

	const struct mouse_voice_syllable *syl = &synth->queue[synth->index];
	uint32_t hz = 0U;
	uint8_t duty = 0U;

	if (!synth->in_pause && (synth->volume_pct > 0U)) {
		/* Linear pitch glide from start_hz -> end_hz across syllable duration. */
		const uint32_t dur = MOUSE_MAX((uint32_t)syl->duration_ms, 1U);
		const uint32_t t = MOUSE_MIN((uint32_t)synth->elapsed_ms, dur);
		int32_t f = (int32_t)syl->start_hz +
			    (((int32_t)syl->end_hz - (int32_t)syl->start_hz) * (int32_t)t) /
				    (int32_t)dur;

		/* Optional FM vibrato wobble. */
		if ((syl->vibrato_hz > 0U) && (syl->vibrato_pct > 0U)) {
			const int32_t tri = tri_wave_256(synth->elapsed_ms, syl->vibrato_hz);
			const int32_t delta = (f * (int32_t)syl->vibrato_pct * tri) / (100 * 256);
			f += delta;
		}
		hz = (uint32_t)MOUSE_CLAMP(f, (int32_t)MOUSE_VOICE_MIN_HZ,
					   (int32_t)MOUSE_VOICE_MAX_HZ);

		/* Smooth attack (first 15%) and release (last 25%) duty envelope to eliminate clicks. */
		uint32_t env_256 = 256U;
		const uint32_t atk_ms = MOUSE_MAX(dur / 7U, 1U);
		const uint32_t rel_ms = MOUSE_MAX(dur / 4U, 1U);
		if (t < atk_ms) {
			env_256 = 64U + ((t * 192U) / atk_ms);
		} else if ((dur - t) < rel_ms) {
			env_256 = 48U + (((dur - t) * 208U) / rel_ms);
		}

		const uint32_t scaled_duty =
			((uint32_t)syl->duty_pct * (uint32_t)synth->volume_pct * env_256) /
			(100U * 256U);
		duty = (uint8_t)MOUSE_CLAMP(scaled_duty, 1U, MOUSE_VOICE_MAX_DUTY_PCT);
	}

	if (out_hz != NULL) {
		*out_hz = hz;
	}
	if (out_duty_pct != NULL) {
		*out_duty_pct = duty;
	}

	/* Advance playback cursor. */
	const uint32_t next_elapsed = (uint32_t)synth->elapsed_ms + (uint32_t)dt_ms;
	if (!synth->in_pause) {
		if (next_elapsed >= syl->duration_ms) {
			if (syl->pause_ms > 0U) {
				synth->in_pause = true;
				synth->elapsed_ms = 0U;
			} else {
				synth->index++;
				synth->elapsed_ms = 0U;
			}
		} else {
			synth->elapsed_ms = (uint16_t)next_elapsed;
		}
	} else {
		if (next_elapsed >= syl->pause_ms) {
			synth->in_pause = false;
			synth->index++;
			synth->elapsed_ms = 0U;
		} else {
			synth->elapsed_ms = (uint16_t)next_elapsed;
		}
	}

	if (synth->index >= synth->count) {
		synth->active = false;
	}
	return synth->active;
}
