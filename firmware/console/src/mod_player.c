/*
 * Standard 4-channel Amiga ProTracker (M.K. / 4CHN / FLT4) .MOD player.
 * Pure fixed-point integer math; zero heap allocation.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "mod_player.h"

#include <string.h>

#include "portable_util.h"

/* Amiga PAL Paula clock = 3,546,895 Hz; fixed-point 20.12 scale = 4096. */
#define AMIGA_PAL_CLOCK_HZ 3546895ULL
#define MOD_FP_SHIFT       12U
#define MOD_FP_ONE         (1U << MOD_FP_SHIFT)
#define MOD_HEADER_BYTES   1084U
#define MOD_PATTERN_BYTES  1024U /* 64 rows * 4 channels * 4 bytes */
#define MOD_MIN_PERIOD     113U
#define MOD_MAX_PERIOD     856U

/* Standard ProTracker 32-entry sine table for vibrato (0..255). */
static const uint8_t mod_sine_tbl[32] = {
	0,   24,  49,  74,  97,  120, 141, 161, 180, 197, 212, 224, 235, 244, 250, 253,
	255, 253, 250, 244, 235, 224, 212, 197, 180, 161, 141, 120, 97,  74,  49,  24,
};

/* Standard ProTracker period table (C-1..B-3, 36 semitones) for arpeggio lookup. */
static const uint16_t mod_periods[36] = {
	856, 808, 762, 720, 678, 640, 604, 570, 538, 508, 480, 453,
	428, 404, 381, 360, 339, 320, 302, 285, 269, 254, 240, 226,
	214, 202, 190, 180, 170, 160, 151, 143, 135, 127, 120, 113,
};

static uint16_t rd_be16(const uint8_t *p)
{
	return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static uint32_t period_to_step_fp(uint16_t period)
{
	if (period == 0U) {
		return 0U;
	}
	const uint32_t clamped = (uint32_t)MOUSE_CLAMP(period, MOD_MIN_PERIOD, MOD_MAX_PERIOD);
	/* step_fp = (AMIGA_PAL_CLOCK_HZ / period) * 4096 / MOUSE_MOD_SAMPLE_RATE */
	const uint64_t num = AMIGA_PAL_CLOCK_HZ << MOD_FP_SHIFT;
	const uint64_t den = (uint64_t)clamped * (uint64_t)MOUSE_MOD_SAMPLE_RATE;
	return (uint32_t)(num / den);
}

static uint16_t bpm_to_samples_per_tick(uint8_t bpm)
{
	const uint32_t b = (bpm < 32U) ? 32U : (uint32_t)bpm;
	/* ProTracker tick rate = BPM * 2 / 5 Hz -> samples/tick = sr * 5 / (2 * BPM). */
	return (uint16_t)((MOUSE_MOD_SAMPLE_RATE * 5U) / (2U * b));
}

static uint16_t arpeggio_period(uint16_t base_period, uint8_t semitones)
{
	if ((base_period == 0U) || (semitones == 0U)) {
		return base_period;
	}
	size_t best = 0U;
	uint32_t best_diff = 0xffffU;
	for (size_t i = 0U; i < MOUSE_ARRAY_SIZE(mod_periods); ++i) {
		const uint32_t d = (mod_periods[i] > base_period) ? (mod_periods[i] - base_period)
								  : (base_period - mod_periods[i]);
		if (d < best_diff) {
			best_diff = d;
			best = i;
		}
	}
	const size_t target = best + semitones;
	if (target >= MOUSE_ARRAY_SIZE(mod_periods)) {
		return mod_periods[MOUSE_ARRAY_SIZE(mod_periods) - 1U];
	}
	return mod_periods[target];
}

void mouse_mod_init(struct mouse_mod_player *mp)
{
	if (mp == NULL) {
		return;
	}
	memset(mp, 0, sizeof(*mp));
	mp->volume_pct = 95U;
}

void mouse_mod_set_volume(struct mouse_mod_player *mp, uint8_t volume_pct)
{
	if (mp == NULL) {
		return;
	}
	mp->volume_pct = (uint8_t)MOUSE_MIN(volume_pct, 100U);
}

void mouse_mod_stop(struct mouse_mod_player *mp)
{
	if (mp == NULL) {
		return;
	}
	mp->active = false;
	for (size_t i = 0U; i < MOUSE_MOD_CHANNELS; ++i) {
		mp->ch[i].playing = false;
	}
	mp->hp_lp_state = 0;
}

static void process_row(struct mouse_mod_player *mp)
{
	if (mp->order_idx >= mp->song_len) {
		if (mp->loop_song && (mp->song_len > 0U)) {
			mp->order_idx = 0U;
			mp->row = 0U;
		} else {
			mp->active = false;
			return;
		}
	}

	const uint8_t pat_idx = mp->order[mp->order_idx];
	if (pat_idx >= mp->num_patterns) {
		mp->active = false;
		return;
	}

	const uint8_t *row_ptr =
		mp->patterns + ((size_t)pat_idx * MOD_PATTERN_BYTES) + ((size_t)mp->row * 16U);

	bool jumped = false;
	uint8_t next_order = mp->order_idx;
	uint8_t next_row = 0U;
	mp->pending_jump = false;

	for (size_t c = 0U; c < MOUSE_MOD_CHANNELS; ++c) {
		const uint8_t b0 = row_ptr[(c * 4U) + 0U];
		const uint8_t b1 = row_ptr[(c * 4U) + 1U];
		const uint8_t b2 = row_ptr[(c * 4U) + 2U];
		const uint8_t b3 = row_ptr[(c * 4U) + 3U];

		const uint8_t samp = (uint8_t)((b0 & 0xf0U) | (b2 >> 4));
		const uint16_t period = (uint16_t)(((uint16_t)(b0 & 0x0fU) << 8) | b1);
		const uint8_t eff = (uint8_t)(b2 & 0x0fU);
		const uint8_t param = b3;

		struct mouse_mod_channel *ch = &mp->ch[c];
		ch->effect = eff;
		ch->param = param;

		if ((samp >= 1U) && (samp <= MOUSE_MOD_MAX_SAMPLES)) {
			ch->sample_idx = samp;
			ch->volume = mp->samples[samp - 1U].volume;
		}

		if (period > 0U) {
			if (eff == 0x3U) {
				/* Tone portamento: glide toward new target without retriggering. */
				ch->target_period = period;
			} else {
				ch->period = period;
				ch->target_period = period;
				ch->step_fp = period_to_step_fp(period);
				ch->pos_fp = 0U;
				ch->vib_phase = 0U;
				ch->playing = (ch->sample_idx >= 1U) &&
					      (mp->samples[ch->sample_idx - 1U].len_bytes > 0U);
			}
		} else if (ch->playing && (ch->period > 0U)) {
			/* Restore base pitch on tick 0 so prior row arpeggio/vibrato never latches. */
			ch->step_fp = period_to_step_fp(ch->period);
		}

		/* Tick-0 effects */
		switch (eff) {
		case 0x3U: /* Tone portamento speed memory */
			if (param > 0U) {
				ch->porta_speed = param;
			}
			break;
		case 0x4U: /* Vibrato speed/depth memory */
			if ((param >> 4) != 0U) {
				ch->vib_speed = (uint8_t)(param >> 4);
			}
			if ((param & 0x0fU) != 0U) {
				ch->vib_depth = (uint8_t)(param & 0x0fU);
			}
			break;
		case 0x9U: /* Sample offset */
			if (ch->sample_idx >= 1U) {
				const uint32_t off_bytes = (uint32_t)param * 256U;
				const struct mouse_mod_sample_info *si =
					&mp->samples[ch->sample_idx - 1U];
				if (off_bytes < si->len_bytes) {
					ch->pos_fp = off_bytes << MOD_FP_SHIFT;
				} else {
					ch->playing = false;
				}
			}
			break;
		case 0xbU: /* Position jump */
			next_order = param;
			next_row = 0U;
			jumped = true;
			break;
		case 0xcU: /* Set volume */
			ch->volume = (uint8_t)MOUSE_MIN(param, 64U);
			break;
		case 0xdU: { /* Pattern break (BCD row) */
			const uint8_t target_r = (uint8_t)(((param >> 4) * 10U) + (param & 0x0fU));
			if (!jumped) {
				next_order = (uint8_t)(mp->order_idx + 1U);
			}
			next_row = (target_r < 64U) ? target_r : 0U;
			jumped = true;
			break;
		}
		case 0xfU: /* Set speed / BPM */
			if (param == 0U) {
				mp->active = false;
			} else if (param < 32U) {
				mp->speed = param;
			} else {
				mp->bpm = param;
				mp->samples_per_tick = bpm_to_samples_per_tick(mp->bpm);
				mp->tick_sample_rem = mp->samples_per_tick;
			}
			break;
		default:
			break;
		}
	}

	if (jumped) {
		mp->pending_jump = true;
		mp->jump_order = next_order;
		mp->jump_row = next_row;
	}
}

static void process_tick_effects(struct mouse_mod_player *mp)
{
	for (size_t c = 0U; c < MOUSE_MOD_CHANNELS; ++c) {
		struct mouse_mod_channel *ch = &mp->ch[c];
		if (!ch->playing || (ch->period == 0U)) {
			continue;
		}

		uint16_t eff_period = ch->period;

		switch (ch->effect) {
		case 0x0U: /* Arpeggio */
			if (ch->param != 0U) {
				const uint8_t step = (uint8_t)(mp->tick % 3U);
				if (step == 1U) {
					eff_period = arpeggio_period(ch->period,
								     (uint8_t)(ch->param >> 4));
				} else if (step == 2U) {
					eff_period = arpeggio_period(ch->period,
								     (uint8_t)(ch->param & 0x0fU));
				}
			}
			break;
		case 0x1U: /* Portamento up (decrease period) */
			if (ch->period > (MOD_MIN_PERIOD + ch->param)) {
				ch->period = (uint16_t)(ch->period - ch->param);
			} else {
				ch->period = MOD_MIN_PERIOD;
			}
			eff_period = ch->period;
			break;
		case 0x2U: /* Portamento down (increase period) */
			ch->period = (uint16_t)MOUSE_MIN((uint32_t)ch->period + ch->param,
							 (uint32_t)MOD_MAX_PERIOD);
			eff_period = ch->period;
			break;
		case 0x3U: /* Tone portamento */
			if (ch->target_period > 0U) {
				if (ch->period < ch->target_period) {
					const uint32_t p = (uint32_t)ch->period + ch->porta_speed;
					ch->period = (uint16_t)MOUSE_MIN(p, ch->target_period);
				} else if (ch->period > ch->target_period) {
					ch->period = (ch->period > (ch->target_period + ch->porta_speed))
							     ? (uint16_t)(ch->period - ch->porta_speed)
							     : ch->target_period;
				}
				eff_period = ch->period;
			}
			break;
		case 0x4U: { /* Vibrato */
			const uint8_t idx = (uint8_t)(ch->vib_phase & 31U);
			int32_t delta = ((int32_t)mod_sine_tbl[idx] * (int32_t)ch->vib_depth) >> 7;
			if ((ch->vib_phase & 32U) != 0U) {
				delta = -delta;
			}
			eff_period = (uint16_t)MOUSE_CLAMP((int32_t)ch->period + delta,
							   (int32_t)MOD_MIN_PERIOD,
							   (int32_t)MOD_MAX_PERIOD);
			ch->vib_phase = (uint8_t)((ch->vib_phase + ch->vib_speed) & 63U);
			break;
		}
		case 0xaU: { /* Volume slide */
			const uint8_t up = (uint8_t)(ch->param >> 4);
			const uint8_t dn = (uint8_t)(ch->param & 0x0fU);
			if (up > 0U) {
				ch->volume = (uint8_t)MOUSE_MIN((uint32_t)ch->volume + up, 64U);
			} else if (dn > 0U) {
				ch->volume = (ch->volume > dn) ? (uint8_t)(ch->volume - dn) : 0U;
			}
			break;
		}
		default:
			break;
		}

		ch->step_fp = period_to_step_fp(eff_period);
	}
}

bool mouse_mod_load(struct mouse_mod_player *mp, const uint8_t *data, size_t len, bool loop_song)
{
	if ((mp == NULL) || (data == NULL) || (len < MOD_HEADER_BYTES)) {
		return false;
	}

	/* Verify standard 4-channel ProTracker signature at offset 1080. */
	const uint8_t *sig = &data[1080];
	const bool valid_sig = (memcmp(sig, "M.K.", 4U) == 0) || (memcmp(sig, "M!K!", 4U) == 0) ||
			       (memcmp(sig, "4CHN", 4U) == 0) || (memcmp(sig, "FLT4", 4U) == 0);
	if (!valid_sig) {
		return false;
	}

	const uint8_t vol = mp->volume_pct;
	memset(mp, 0, sizeof(*mp));
	mp->volume_pct = vol;
	mp->mod_data = data;
	mp->mod_size = len;
	mp->loop_song = loop_song;

	mp->song_len = data[950];
	if ((mp->song_len == 0U) || (mp->song_len > 128U)) {
		return false;
	}

	uint16_t max_pat = 0U;
	for (size_t i = 0U; i < 128U; ++i) {
		mp->order[i] = data[952U + i];
		if (mp->order[i] > max_pat) {
			max_pat = mp->order[i];
		}
	}
	mp->num_patterns = (uint16_t)(max_pat + 1U);

	const size_t pat_bytes = (size_t)mp->num_patterns * MOD_PATTERN_BYTES;
	if ((MOD_HEADER_BYTES + pat_bytes) > len) {
		return false;
	}
	mp->patterns = &data[MOD_HEADER_BYTES];

	/* Parse 31 sample descriptors (offset 20, 30 bytes each) and validate sample byte bounds. */
	size_t sample_off = MOD_HEADER_BYTES + pat_bytes;
	for (size_t i = 0U; i < MOUSE_MOD_MAX_SAMPLES; ++i) {
		const uint8_t *sd = &data[20U + (i * 30U)];
		const uint32_t slen = (uint32_t)rd_be16(&sd[22]) * 2U;
		const uint8_t ft_raw = (uint8_t)(sd[24] & 0x0fU);
		const int8_t ft = (ft_raw >= 8U) ? (int8_t)((int)ft_raw - 16) : (int8_t)ft_raw;
		const uint8_t svol = (uint8_t)MOUSE_MIN(sd[25], 64U);
		uint32_t lstart = (uint32_t)rd_be16(&sd[26]) * 2U;
		uint32_t llen = (uint32_t)rd_be16(&sd[28]) * 2U;

		if ((sample_off + slen) > len) {
			return false;
		}
		if (llen <= 2U) {
			lstart = 0U;
			llen = 0U;
		} else if (lstart >= slen) {
			lstart = 0U;
			llen = 0U;
		} else if ((lstart + llen) > slen) {
			llen = slen - lstart;
		}

		mp->samples[i].data = (slen > 0U) ? (const int8_t *)&data[sample_off] : NULL;
		mp->samples[i].len_bytes = slen;
		mp->samples[i].loop_start = lstart;
		mp->samples[i].loop_len = llen;
		mp->samples[i].volume = svol;
		mp->samples[i].finetune = ft;

		sample_off += slen;
	}

	mp->speed = 6U;
	mp->bpm = 125U;
	mp->samples_per_tick = bpm_to_samples_per_tick(mp->bpm);
	mp->tick_sample_rem = mp->samples_per_tick;
	mp->tick = 0U;
	mp->order_idx = 0U;
	mp->row = 0U;
	mp->active = true;

	process_row(mp);
	return mp->active;
}

/* Gentle piecewise-linear soft clipper mapping roughly -1800..+1800 -> -999..+999. */
static inline int32_t soft_clip_999(int32_t x)
{
	if (x > 700) {
		const int32_t over = x - 700;
		const int32_t comp = 700 + (over / 3);
		return (comp > 999) ? 999 : comp;
	}
	if (x < -700) {
		const int32_t over = -700 - x;
		const int32_t comp = -700 - (over / 3);
		return (comp < -999) ? -999 : comp;
	}
	return x;
}

bool mouse_mod_next_sample(struct mouse_mod_player *mp, uint16_t *out_pwm_level)
{
	if (out_pwm_level != NULL) {
		*out_pwm_level = MOUSE_MOD_PWM_TOP / 2U;
	}
	if ((mp == NULL) || !mp->active) {
		return false;
	}

	/* Mix all 4 ProTracker PCM channels in fixed-point arithmetic. */
	int32_t mix = 0;
	for (size_t c = 0U; c < MOUSE_MOD_CHANNELS; ++c) {
		struct mouse_mod_channel *ch = &mp->ch[c];
		if (!ch->playing || (ch->sample_idx == 0U)) {
			continue;
		}
		const struct mouse_mod_sample_info *si = &mp->samples[ch->sample_idx - 1U];
		if ((si->data == NULL) || (si->len_bytes == 0U)) {
			ch->playing = false;
			continue;
		}

		const uint32_t idx = ch->pos_fp >> MOD_FP_SHIFT;
		if ((ch->volume > 0U) && (idx < si->len_bytes)) {
			mix += (int32_t)si->data[idx] * (int32_t)ch->volume; /* -8192..+8128 */
		}

		/* Advance playback cursor even while muted (C00) to match Paula hardware. */
		ch->pos_fp += ch->step_fp;
		const uint32_t next_idx = ch->pos_fp >> MOD_FP_SHIFT;
		if (si->loop_len > 0U) {
			const uint32_t loop_end = si->loop_start + si->loop_len;
			if (next_idx >= loop_end) {
				const uint32_t loop_start_fp = si->loop_start << MOD_FP_SHIFT;
				const uint32_t loop_len_fp = si->loop_len << MOD_FP_SHIFT;
				const uint32_t loop_end_fp = loop_end << MOD_FP_SHIFT;
				/* O(1) wrap so tiny loops can never spin inside the audio ISR. */
				ch->pos_fp = loop_start_fp + ((ch->pos_fp - loop_end_fp) % loop_len_fp);
			}
		} else if (next_idx >= si->len_bytes) {
			ch->playing = false;
		}
	}

	/*
	 * Strip inaudible sub-250 Hz DC/mud via 1-pole high-pass so 100% of PWM swing
	 * drives the tiny SMD piezo's audible 500 Hz..5 kHz band, then soft-clip loudly!
	 */
	const int32_t scaled = mix >> 4; /* ~ -1500..+1500 typical */
	mp->hp_lp_state = ((mp->hp_lp_state * 15) + scaled) >> 4;
	const int32_t hp = scaled - mp->hp_lp_state;
	const int32_t boosted = (hp * 5 * (int32_t)mp->volume_pct) / 200;
	const int32_t shaped = soft_clip_999(boosted);

	if (out_pwm_level != NULL) {
		*out_pwm_level = (uint16_t)((int32_t)(MOUSE_MOD_PWM_TOP / 2U) + shaped);
	}

	/* Advance ProTracker tick / row clock. */
	if (mp->tick_sample_rem > 1U) {
		mp->tick_sample_rem--;
	} else {
		mp->tick_sample_rem = mp->samples_per_tick;
		mp->tick++;
		if (mp->tick >= mp->speed) {
			mp->tick = 0U;
			if (mp->pending_jump) {
				mp->order_idx = mp->jump_order;
				mp->row = mp->jump_row;
				mp->pending_jump = false;
			} else {
				mp->row++;
				if (mp->row >= 64U) {
					mp->row = 0U;
					mp->order_idx++;
				}
			}
			process_row(mp);
		} else {
			process_tick_effects(mp);
		}
	}

	return mp->active;
}
