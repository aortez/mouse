/*
 * Compact NDJSON protocol parser and event formatter for the Mouse RP2040 console.
 * Zero dynamic allocation; compiles identically on RP2040 Zephyr and host C tests.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef MOUSE_CONSOLE_PROTO_H_
#define MOUSE_CONSOLE_PROTO_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "chiptune.h"
#include "console_state.h"
#include "voice_synth.h"

#define MOUSE_PROTO_SPEAK_MAX 96U

struct mouse_proto_result {
	bool parsed_ok;
	bool state_updated;
	bool req_ping;
	bool req_diag;
	bool req_bootloader;
	bool has_beep;
	uint32_t beep_hz;
	uint32_t beep_ms;
	bool has_voice;
	enum mouse_voice_id voice;
	bool has_chirp;
	struct mouse_voice_syllable chirp;
	bool has_speak;
	char speak[MOUSE_PROTO_SPEAK_MAX];
	bool has_song;
	enum mouse_song_id song;
	bool has_volume;
	uint8_t volume_pct;
	bool has_backlight;
	uint8_t backlight_pct;
	bool has_page;
	enum mouse_page page;
	bool has_canvas_ack;
	bool has_canvas_chunk_ack;
	uint32_t canvas_ack_id;
	uint32_t canvas_ack_off;
	bool canvas_ack_ok;
	enum mouse_page canvas_ack_page;
};

const char *mouse_mood_name(enum mouse_mood mood);
bool mouse_mood_from_name(const char *name, enum mouse_mood *out);
const char *mouse_page_name(enum mouse_page page);
bool mouse_page_from_name(const char *name, enum mouse_page *out);
const char *mouse_action_name(enum mouse_touch_action action);

/*
 * Parse a single NDJSON object from an explicit byte slice (rejecting embedded NUL bytes)
 * and atomically apply updates to `state`. Leaves `state` untouched on syntax error.
 */
bool mouse_proto_apply_bytes(struct mouse_console_state *state, const char *data, size_t len,
			     uint32_t now_ms, struct mouse_proto_result *out);

/* Convenience wrapper for NUL-terminated strings. */
bool mouse_proto_apply_line(struct mouse_console_state *state, const char *line, uint32_t now_ms,
			    struct mouse_proto_result *out);

/* Outgoing newline-terminated NDJSON formatters. Returns bytes written (excluding NUL). */
size_t mouse_proto_fmt_boot(char *buf, size_t cap, bool imu_ok, uint8_t imu_addr);
size_t mouse_proto_fmt_pong(char *buf, size_t cap, const struct mouse_console_state *state);
size_t mouse_proto_fmt_action(char *buf, size_t cap, enum mouse_touch_action action, int16_t x,
			      int16_t y, uint32_t now_ms);
size_t mouse_proto_fmt_page(char *buf, size_t cap, enum mouse_page page, uint32_t now_ms);
size_t mouse_proto_fmt_imu(char *buf, size_t cap, const struct mouse_console_state *state,
			   uint32_t now_ms);
size_t mouse_proto_fmt_bump(char *buf, size_t cap, enum mouse_bump_dir dir, uint16_t peak_mg,
			    uint32_t now_ms);
size_t mouse_proto_fmt_lift(char *buf, size_t cap, uint32_t now_ms);

#endif /* MOUSE_CONSOLE_PROTO_H_ */
