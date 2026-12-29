/*
 * Portable retro chiptune engine (1-channel C64 arp + 4-channel 20.8 kHz PWM-DAC synth/MOD).
 * Pure integer math — zero floating point, zero dynamic allocation.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "chiptune.h"

#include <ctype.h>
#include <string.h>

#include "portable_util.h"

/* 60 Hz sequencer tick inside 20,833 Hz audio stream (~347 samples per 16.67 ms tick). */
#define SAMPLES_PER_TICK 347U

/* MIDI note frequency table (C3=48 .. C7=96, 49 notes in Hz). */
#define NOTE_BASE_MIDI 48U
static const uint16_t midi_hz[49] = {
	/* C3..B3 */ 131,  139,  147,  156,  165,  175,  185,  196,  208,  220,  233,  247,
	/* C4..B4 */ 262,  277,  294,  311,  330,  349,  370,  392,  415,  440,  466,  494,
	/* C5..B5 */ 523,  554,  587,  622,  659,  698,  740,  784,  831,  880,  932,  988,
	/* C6..B6 */ 1047, 1109, 1175, 1245, 1319, 1397, 1480, 1568, 1661, 1760, 1865, 1976,
	/* C7 */ 2093,
};

/* Shorthand MIDI note constants (bright register tuned so SMD piezo sings clearly!). */
enum {
	___ = 0, /* rest / sustain */
	OFF = 1, /* explicit note cut */
	C4 = 60, D4 = 62, E4 = 64, F4 = 65, G4 = 67, A4 = 69, B4 = 71,
	C5 = 72, D5 = 74, E5 = 76, F5 = 77, G5 = 79, A5 = 81, B5 = 83,
	C6 = 84, D6 = 86, E6 = 88, F6 = 89, G6 = 91, A6 = 93, B6 = 95,
	C7 = 96,
};

enum {
	DR_NONE = 0,
	DR_KICK = 1,
	DR_SNARE = 2,
	DR_HAT = 3,
};

struct pattern_row {
	uint8_t lead; /* Ch 0 melody */
	uint8_t harm; /* Ch 1 chord/counter-melody */
	uint8_t bass; /* Ch 2 bouncy bass */
	uint8_t drum; /* Ch 3 percussion */
};

/*
 * 64-step upbeat 8-bit adventure theme ("Mouse's Midnight Dash", ~8 seconds at 140 BPM).
 * Pitched in C5-C7 / C4-C5 so both the melody AND bass harmonics sing on a tiny SMD piezo!
 */
static const struct pattern_row song_adventure[64] = {
	/* Bar 1: C major hero riff */
	{E6, C6, C5, DR_KICK},  {___, ___, ___, DR_HAT},  {G6, E6, G4, DR_HAT},   {___, ___, ___, DR_NONE},
	{A6, F6, C5, DR_SNARE}, {G6, E6, ___, DR_HAT},    {E6, C6, G4, DR_KICK},  {C6, G5, ___, DR_HAT},
	{D6, B5, G4, DR_KICK},  {E6, C6, ___, DR_HAT},    {G6, D6, B4, DR_HAT},   {___, ___, ___, DR_NONE},
	{E6, C6, G4, DR_SNARE}, {___, ___, ___, DR_HAT},  {D6, B5, B4, DR_HAT},   {C6, G5, ___, DR_NONE},

	/* Bar 2: F major -> G major climb */
	{F6, C6, F4, DR_KICK},  {___, ___, ___, DR_HAT},  {A6, F6, C5, DR_HAT},   {___, ___, ___, DR_NONE},
	{C7, A6, F4, DR_SNARE}, {A6, F6, ___, DR_HAT},    {G6, E6, C5, DR_KICK},  {F6, C6, ___, DR_HAT},
	{G6, D6, G4, DR_KICK},  {___, ___, ___, DR_HAT},  {B6, G6, D5, DR_HAT},   {A6, F6, ___, DR_NONE},
	{G6, D6, G4, DR_SNARE}, {E6, C6, ___, DR_HAT},    {D6, B5, D5, DR_KICK},  {___, ___, ___, DR_HAT},

	/* Bar 3: A minor -> F major energetic turn */
	{A6, E6, A4, DR_KICK},  {___, ___, ___, DR_HAT},  {C7, A6, E5, DR_HAT},   {B6, G6, ___, DR_NONE},
	{A6, E6, A4, DR_SNARE}, {G6, D6, ___, DR_HAT},    {E6, C6, E5, DR_KICK},  {___, ___, ___, DR_HAT},
	{F6, C6, F4, DR_KICK},  {G6, D6, ___, DR_HAT},    {A6, F6, C5, DR_HAT},   {___, ___, ___, DR_NONE},
	{G6, E6, G4, DR_SNARE}, {F6, D6, ___, DR_HAT},    {E6, C6, C5, DR_KICK},  {D6, B5, ___, DR_HAT},

	/* Bar 4: Triumphant turnaround & C6 resolve */
	{E6, C6, C5, DR_KICK},  {G6, E6, ___, DR_HAT},    {C7, G6, G4, DR_KICK},  {___, ___, ___, DR_HAT},
	{B6, G6, G4, DR_SNARE}, {A6, F6, ___, DR_HAT},    {G6, D6, D5, DR_KICK},  {B6, G6, ___, DR_HAT},
	{C7, G6, C5, DR_KICK},  {___, ___, ___, DR_HAT},  {G6, E6, G4, DR_SNARE}, {E6, C6, ___, DR_HAT},
	{C6, G5, C5, DR_KICK},  {___, ___, ___, DR_NONE}, {OFF, OFF, OFF, DR_NONE}, {___, ___, ___, DR_NONE},
};

/*
 * 64-step Amiga .MOD-style dreamy pluck & chime tracker demo ("Crystal Maze").
 * Showcases distinct wavetable instruments (harp pluck + FM bell + punchy bass + snare).
 */
static const struct pattern_row song_mod_demo[64] = {
	/* Bar 1: Am9 dreamy arpeggiated harp + bell */
	{A6, E6, A4, DR_KICK},  {E6, C6, ___, DR_NONE},   {B6, E6, E5, DR_HAT},   {C7, A6, ___, DR_NONE},
	{E6, B5, A4, DR_SNARE}, {A6, E6, ___, DR_HAT},    {G6, D6, E5, DR_KICK},  {E6, C6, ___, DR_NONE},
	{F6, C6, F4, DR_KICK},  {C6, A5, ___, DR_NONE},   {G6, C6, C5, DR_HAT},   {A6, F6, ___, DR_NONE},
	{C6, A5, F4, DR_SNARE}, {F6, C6, ___, DR_HAT},    {E6, B5, C5, DR_KICK},  {D6, A5, ___, DR_NONE},

	/* Bar 2: Cmaj7 -> G6 shimmer */
	{E6, C6, C5, DR_KICK},  {G6, E6, ___, DR_NONE},   {B6, G6, G4, DR_HAT},   {C7, G6, ___, DR_NONE},
	{G6, E6, C5, DR_SNARE}, {E6, C6, ___, DR_HAT},    {D6, B5, G4, DR_KICK},  {G6, D6, ___, DR_NONE},
	{D6, B5, G4, DR_KICK},  {G6, D6, ___, DR_NONE},   {A6, E6, D5, DR_HAT},   {B6, G6, ___, DR_NONE},
	{A6, F6, G4, DR_SNARE}, {G6, D6, ___, DR_HAT},    {E6, C6, D5, DR_KICK},  {D6, B5, ___, DR_NONE},

	/* Bar 3: Rising Am -> F -> G chorus */
	{C7, A6, A4, DR_KICK},  {B6, G6, ___, DR_HAT},    {A6, E6, E5, DR_KICK},  {E6, C6, ___, DR_HAT},
	{A6, E6, A4, DR_SNARE}, {___, ___, ___, DR_HAT},  {G6, D6, E5, DR_KICK},  {A6, E6, ___, DR_HAT},
	{A6, F6, F4, DR_KICK},  {G6, D6, ___, DR_HAT},    {F6, C6, C5, DR_KICK},  {A6, F6, ___, DR_HAT},
	{G6, D6, G4, DR_SNARE}, {B6, G6, ___, DR_HAT},    {A6, E6, D5, DR_KICK},  {G6, D6, ___, DR_HAT},

	/* Bar 4: Sparkling chime resolve */
	{E6, C6, C5, DR_KICK},  {A6, E6, ___, DR_HAT},    {C7, G6, G4, DR_KICK},  {E6, C6, ___, DR_HAT},
	{B6, G6, G4, DR_SNARE}, {G6, D6, ___, DR_HAT},    {D6, B5, D5, DR_KICK},  {G6, D6, ___, DR_HAT},
	{A6, E6, A4, DR_KICK},  {___, ___, ___, DR_HAT},  {E6, C6, E5, DR_SNARE}, {___, ___, ___, DR_NONE},
	{A6, E6, A4, DR_KICK},  {___, ___, ___, DR_NONE}, {OFF, OFF, OFF, DR_NONE}, {___, ___, ___, DR_NONE},
};

/*
 * 64-entry Amiga-style 8-bit signed wavetables (bright plucked harp + metallic FM bell).
 * Rich upper harmonics ensure strong acoustic presence on small SMD piezo discs.
 */
static const int8_t wave_pluck[64] = {
	0,   42,  79,  106, 120, 122, 113, 98,  80,  62,  48,  39,  36,  38,  43,  48,
	50,  47,  39,  27,  13,  -1,  -13, -21, -24, -22, -16, -7,  2,   10,  15,  15,
	10,  0,   -13, -28, -42, -52, -56, -54, -46, -34, -20, -8,  0,   4,   3,   -3,
	-14, -29, -46, -63, -78, -90, -98, -101,-99, -92, -81, -67, -51, -35, -20, -8,
};

static const int8_t wave_bell[64] = {
	0,   68,  112, 118, 86,  32,  -22, -58, -68, -52, -18, 22,  54,  70,  68,  48,
	16,  -20, -52, -74, -82, -74, -52, -20, 18,  52,  74,  80,  68,  40,  4,   -34,
	-64, -80, -78, -58, -24, 16,  52,  76,  82,  70,  44,  10,  -24, -52, -68, -68,
	-52, -24, 10,  42,  64,  72,  62,  36,  -2,  -44, -82, -108,-116,-102,-68, -28,
};

static const char *const song_names[MOUSE_SONG_COUNT] = {
	[MOUSE_SONG_NONE] = "stop",
	[MOUSE_SONG_ARP] = "arp",
	[MOUSE_SONG_POLY] = "poly",
	[MOUSE_SONG_MOD] = "mod",
};

const char *mouse_song_name(enum mouse_song_id id)
{
	if ((unsigned int)id >= (unsigned int)MOUSE_SONG_COUNT) {
		return "stop";
	}
	return song_names[id];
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

bool mouse_song_from_name(const char *name, enum mouse_song_id *out)
{
	if ((name == NULL) || (out == NULL)) {
		return false;
	}
	for (size_t i = 0U; i < MOUSE_ARRAY_SIZE(song_names); ++i) {
		if (streq_ci(name, song_names[i])) {
			*out = (enum mouse_song_id)i;
			return true;
		}
	}
	return false;
}

static uint16_t note_to_hz(uint8_t midi)
{
	if ((midi < NOTE_BASE_MIDI) || (midi >= (NOTE_BASE_MIDI + MOUSE_ARRAY_SIZE(midi_hz)))) {
		return 0U;
	}
	return midi_hz[midi - NOTE_BASE_MIDI];
}

static uint32_t hz_to_phase_inc(uint16_t hz)
{
	if (hz == 0U) {
		return 0U;
	}
	/* (hz * 2^32) / MOUSE_CHIP_SAMPLE_RATE */
	return (uint32_t)(((uint64_t)hz << 32) / (uint64_t)MOUSE_CHIP_SAMPLE_RATE);
}

void mouse_chiptune_init(struct mouse_chiptune *chip)
{
	if (chip == NULL) {
		return;
	}
	memset(chip, 0, sizeof(*chip));
	chip->volume_pct = 90U;
	chip->lfsr = 0x7fffU;
}

void mouse_chiptune_set_volume(struct mouse_chiptune *chip, uint8_t volume_pct)
{
	if (chip == NULL) {
		return;
	}
	chip->volume_pct = (uint8_t)MOUSE_MIN(volume_pct, 100U);
}

void mouse_chiptune_stop(struct mouse_chiptune *chip)
{
	if (chip == NULL) {
		return;
	}
	const uint8_t vol = chip->volume_pct;
	memset(chip, 0, sizeof(*chip));
	chip->volume_pct = vol;
	chip->lfsr = 0x7fffU;
}

bool mouse_chiptune_is_dac_mode(const struct mouse_chiptune *chip)
{
	if ((chip == NULL) || !chip->active) {
		return false;
	}
	return (chip->song == MOUSE_SONG_POLY) || (chip->song == MOUSE_SONG_MOD);
}

static void trigger_row(struct mouse_chiptune *chip)
{
	const struct pattern_row *pat =
		(chip->song == MOUSE_SONG_MOD) ? song_mod_demo : song_adventure;
	if (chip->row >= 64U) {
		chip->active = false;
		return;
	}
	const struct pattern_row *r = &pat[chip->row];

	if (chip->song == MOUSE_SONG_ARP) {
		/* Track A: build fast 3-note arpeggio chord + drum burst. */
		if (r->lead == OFF) {
			chip->arp_count = 0U;
		} else if ((r->lead != ___) || (r->harm != ___) || (r->bass != ___)) {
			uint8_t n = 0U;
			if (r->lead >= NOTE_BASE_MIDI) {
				chip->arp_notes[n++] = note_to_hz(r->lead);
			}
			if (r->harm >= NOTE_BASE_MIDI) {
				chip->arp_notes[n++] = note_to_hz(r->harm);
			}
			if (r->bass >= NOTE_BASE_MIDI) {
				/* Lift bass up 1 octave in 1-ch mode so piezo resonance projects it! */
				const uint16_t bhz = note_to_hz(r->bass);
				chip->arp_notes[n++] = (bhz < 500U) ? (uint16_t)(bhz * 2U) : bhz;
			}
			if (n > 0U) {
				chip->arp_count = n;
				chip->arp_idx = 0U;
				chip->arp_duty = 36U;
			}
		}
		if (r->drum != DR_NONE) {
			chip->arp_drum = r->drum;
			chip->arp_drum_ticks = (r->drum == DR_HAT) ? 1U : 2U;
		}
		return;
	}

	/* Track B (NES 4-channel) & Track C (Amiga wavetable MOD 4-channel). */
	const bool is_mod = (chip->song == MOUSE_SONG_MOD);

	/* Ch 0: Lead */
	if (r->lead == OFF) {
		chip->ch[0].env = 0U;
	} else if (r->lead >= NOTE_BASE_MIDI) {
		chip->ch[0].phase_inc = hz_to_phase_inc(note_to_hz(r->lead));
		chip->ch[0].env = 1024U;
		chip->ch[0].decay = is_mod ? 52U : 38U;
		chip->ch[0].wave = is_mod ? 4U : 0U; /* pluck vs 25% pulse */
	}

	/* Ch 1: Harmony */
	if (r->harm == OFF) {
		chip->ch[1].env = 0U;
	} else if (r->harm >= NOTE_BASE_MIDI) {
		chip->ch[1].phase_inc = hz_to_phase_inc(note_to_hz(r->harm));
		chip->ch[1].env = 780U;
		chip->ch[1].decay = is_mod ? 44U : 48U;
		chip->ch[1].wave = is_mod ? 5U : 1U; /* FM bell vs 50% pulse */
	}

	/* Ch 2: Bass (bright sawtooth so upper harmonics punch cleanly on tiny piezo!) */
	if (r->bass == OFF) {
		chip->ch[2].env = 0U;
	} else if (r->bass >= NOTE_BASE_MIDI) {
		/* Keep bass >= 260 Hz fundamental (saw harmonics fill 500..2500 Hz). */
		uint16_t bhz = note_to_hz(r->bass);
		if (bhz < 260U) {
			bhz = (uint16_t)(bhz * 2U);
		}
		chip->ch[2].phase_inc = hz_to_phase_inc(bhz);
		chip->ch[2].env = 880U;
		chip->ch[2].decay = 46U;
		chip->ch[2].wave = 2U; /* sawtooth */
	}

	/* Ch 3: Percussion (pitch-drop kick or LFSR snare/hat) */
	if (r->drum == DR_KICK) {
		chip->ch[3].wave = 1U; /* square kick snap */
		chip->ch[3].phase_inc = hz_to_phase_inc(1400U);
		chip->ch[3].env = 1024U;
		chip->ch[3].decay = 210U;
		chip->ch[3].kick_ticks = 4U;
	} else if (r->drum == DR_SNARE) {
		chip->ch[3].wave = 3U; /* LFSR noise */
		chip->ch[3].phase_inc = hz_to_phase_inc(3800U);
		chip->ch[3].env = 960U;
		chip->ch[3].decay = 160U;
		chip->ch[3].kick_ticks = 0U;
	} else if (r->drum == DR_HAT) {
		chip->ch[3].wave = 3U;
		chip->ch[3].phase_inc = hz_to_phase_inc(6200U);
		chip->ch[3].env = 520U;
		chip->ch[3].decay = 240U;
		chip->ch[3].kick_ticks = 0U;
	}
}

bool mouse_chiptune_start(struct mouse_chiptune *chip, enum mouse_song_id song)
{
	if (chip == NULL) {
		return false;
	}
	if ((song == MOUSE_SONG_NONE) || ((unsigned int)song >= (unsigned int)MOUSE_SONG_COUNT)) {
		mouse_chiptune_stop(chip);
		return false;
	}
	const uint8_t vol = chip->volume_pct;
	memset(chip, 0, sizeof(*chip));
	chip->volume_pct = vol;
	chip->song = song;
	chip->active = true;
	chip->lfsr = 0x7fffU;
	chip->ticks_per_row = (song == MOUSE_SONG_MOD) ? 8U : 7U; /* ~125-140 BPM 16th notes */
	chip->row = 0U;
	chip->row_ticks = 0U;
	chip->sample_tick_rem = SAMPLES_PER_TICK;
	trigger_row(chip);
	return true;
}

static void advance_sequencer_tick(struct mouse_chiptune *chip)
{
	/* Decay all 4 DAC channel envelopes + kick pitch drop. */
	for (int i = 0; i < 4; ++i) {
		if (chip->ch[i].env > chip->ch[i].decay) {
			chip->ch[i].env = (uint16_t)(chip->ch[i].env - chip->ch[i].decay);
		} else {
			chip->ch[i].env = 0U;
		}
		if (chip->ch[i].kick_ticks > 0U) {
			chip->ch[i].kick_ticks--;
			chip->ch[i].phase_inc = (chip->ch[i].phase_inc * 5U) / 8U;
		}
	}

	chip->row_ticks++;
	if (chip->row_ticks >= chip->ticks_per_row) {
		chip->row_ticks = 0U;
		chip->row++;
		if (chip->row >= 64U) {
			chip->active = false;
			return;
		}
		trigger_row(chip);
	}
}

bool mouse_chiptune_step_arp(struct mouse_chiptune *chip, uint32_t *out_hz, uint8_t *out_duty_pct)
{
	if (out_hz != NULL) {
		*out_hz = 0U;
	}
	if (out_duty_pct != NULL) {
		*out_duty_pct = 0U;
	}
	if ((chip == NULL) || !chip->active || (chip->song != MOUSE_SONG_ARP)) {
		return false;
	}

	uint32_t hz = 0U;
	uint8_t duty = 0U;

	if (chip->volume_pct > 0U) {
		if (chip->arp_drum_ticks > 0U) {
			/* Punchy 1-channel drum burst overriding melody for 1-2 ticks. */
			if (chip->arp_drum == DR_KICK) {
				hz = (chip->arp_drum_ticks == 2U) ? 1200U : 320U;
				duty = 40U;
			} else if (chip->arp_drum == DR_SNARE) {
				chip->lfsr = (uint16_t)((chip->lfsr >> 1) ^
							((-(chip->lfsr & 1U)) & 0xb400U));
				hz = 1600U + (chip->lfsr % 2200U);
				duty = 34U;
			} else {
				chip->lfsr = (uint16_t)((chip->lfsr >> 1) ^
							((-(chip->lfsr & 1U)) & 0xb400U));
				hz = 3200U + (chip->lfsr % 1400U);
				duty = 16U;
			}
			chip->arp_drum_ticks--;
		} else if (chip->arp_count > 0U) {
			hz = chip->arp_notes[chip->arp_idx % chip->arp_count];
			chip->arp_idx = (uint8_t)((chip->arp_idx + 1U) % chip->arp_count);
			duty = chip->arp_duty;
			if (chip->arp_duty > 14U) {
				chip->arp_duty = (uint8_t)(chip->arp_duty - 3U);
			}
		}
		if (duty > 0U) {
			duty = (uint8_t)MOUSE_CLAMP(((uint32_t)duty * chip->volume_pct) / 100U, 2U,
						    45U);
		}
	}

	if (out_hz != NULL) {
		*out_hz = hz;
	}
	if (out_duty_pct != NULL) {
		*out_duty_pct = duty;
	}

	advance_sequencer_tick(chip);
	return chip->active;
}

static inline int32_t eval_channel_sample(struct mouse_chip_channel *ch, uint16_t *lfsr)
{
	if ((ch->env == 0U) || (ch->phase_inc == 0U)) {
		return 0;
	}

	const uint32_t prev = ch->phase;
	ch->phase += ch->phase_inc;
	const uint8_t top6 = (uint8_t)(ch->phase >> 26); /* 0..63 */
	int32_t raw = 0;

	switch (ch->wave) {
	case 0U: /* 25% duty punchy NES pulse */
		raw = (top6 < 16U) ? 120 : -40;
		break;
	case 1U: /* 50% duty square */
		raw = (top6 < 32U) ? 105 : -105;
		break;
	case 2U: /* Sawtooth (rich harmonics for piezo bass) */
		raw = ((int32_t)top6 * 4) - 126;
		break;
	case 3U: /* Clocked 15-bit LFSR noise */
		if (ch->phase < prev) {
			const uint16_t bit = (uint16_t)(((*lfsr) ^ ((*lfsr) >> 1)) & 1U);
			*lfsr = (uint16_t)((*lfsr >> 1) | (bit << 14));
		}
		raw = ((*lfsr & 1U) != 0U) ? 115 : -115;
		break;
	case 4U: /* Amiga plucked harp wavetable */
		raw = wave_pluck[top6];
		break;
	case 5U: /* Amiga metallic FM bell wavetable */
	default:
		raw = wave_bell[top6];
		break;
	}

	return (raw * (int32_t)ch->env) >> 10; /* -126..+126 */
}

bool mouse_chiptune_next_dac_sample(struct mouse_chiptune *chip, uint16_t *out_pwm_level)
{
	if (out_pwm_level != NULL) {
		*out_pwm_level = MOUSE_CHIP_PWM_TOP / 2U;
	}
	if ((chip == NULL) || !chip->active || !mouse_chiptune_is_dac_mode(chip)) {
		return false;
	}

	/* Mix all 4 channels simultaneously in integer arithmetic. */
	int32_t mix = 0;
	for (int i = 0; i < 4; ++i) {
		mix += eval_channel_sample(&chip->ch[i], &chip->lfsr);
	}

	/* Scale with gentle overdrive headroom so 4-channel mix stays loud on a small piezo! */
	mix = (mix * (int32_t)chip->volume_pct) / 100;
	int32_t level = (int32_t)(MOUSE_CHIP_PWM_TOP / 2U) + (mix * 4);
	if (level < 0) {
		level = 0;
	} else if (level > (int32_t)MOUSE_CHIP_PWM_TOP) {
		level = (int32_t)MOUSE_CHIP_PWM_TOP;
	}
	if (out_pwm_level != NULL) {
		*out_pwm_level = (uint16_t)level;
	}

	/* Advance 60 Hz sequencer clock. */
	if (chip->sample_tick_rem > 1U) {
		chip->sample_tick_rem--;
	} else {
		chip->sample_tick_rem = SAMPLES_PER_TICK;
		advance_sequencer_tick(chip);
	}
	return chip->active;
}
