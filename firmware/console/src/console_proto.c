/*
 * Compact NDJSON protocol parser and event formatter for the Mouse RP2040 console.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "console_proto.h"

#include <ctype.h>
#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "console_canvas.h"
#include "portable_util.h"

#define PROTO_MAX_SKIP_DEPTH 8U
#define PROTO_MAX_SIG_DIGITS 12U

static const char *const mood_names[MOUSE_MOOD_COUNT] = {
	[MOUSE_MOOD_READY] = "ready",
	[MOUSE_MOOD_HAPPY] = "happy",
	[MOUSE_MOOD_THINKING] = "thinking",
	[MOUSE_MOOD_EXPLORING] = "exploring",
	[MOUSE_MOOD_ALERT] = "alert",
	[MOUSE_MOOD_DROP] = "drop",
	[MOUSE_MOOD_CHARGING] = "charging",
	[MOUSE_MOOD_LOW_BATT] = "low_batt",
	[MOUSE_MOOD_SLEEPY] = "sleepy",
	[MOUSE_MOOD_PETTED] = "petted",
	[MOUSE_MOOD_SURPRISED] = "surprised",
};

static const char *const page_names[MOUSE_PAGE_COUNT] = {
	[MOUSE_PAGE_FACE] = "face",
	[MOUSE_PAGE_RADAR] = "radar",
	[MOUSE_PAGE_CONTROLS] = "controls",
	[MOUSE_PAGE_THOUGHT] = "thought",
	[MOUSE_PAGE_IMU] = "imu",
	[MOUSE_PAGE_CANVAS] = "canvas",
};

const char *mouse_mood_name(enum mouse_mood mood)
{
	if ((unsigned int)mood >= (unsigned int)MOUSE_MOOD_COUNT) {
		return "ready";
	}
	return mood_names[mood];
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

bool mouse_mood_from_name(const char *name, enum mouse_mood *out)
{
	if ((name == NULL) || (out == NULL)) {
		return false;
	}
	for (size_t i = 0U; i < MOUSE_ARRAY_SIZE(mood_names); ++i) {
		if (streq_ci(name, mood_names[i])) {
			*out = (enum mouse_mood)i;
			return true;
		}
	}
	return false;
}

const char *mouse_page_name(enum mouse_page page)
{
	if ((unsigned int)page >= (unsigned int)MOUSE_PAGE_COUNT) {
		return "face";
	}
	return page_names[page];
}

bool mouse_page_from_name(const char *name, enum mouse_page *out)
{
	if ((name == NULL) || (out == NULL)) {
		return false;
	}
	for (size_t i = 0U; i < MOUSE_ARRAY_SIZE(page_names); ++i) {
		if (streq_ci(name, page_names[i])) {
			*out = (enum mouse_page)i;
			return true;
		}
	}
	return false;
}

const char *mouse_action_name(enum mouse_touch_action action)
{
	switch (action) {
	case MOUSE_ACT_STOP:
		return "stop";
	case MOUSE_ACT_UNPLUGGED:
		return "unplugged";
	case MOUSE_ACT_CRUISE:
		return "cruise";
	case MOUSE_ACT_POWER_OFF:
		return "power_off";
	case MOUSE_ACT_PET:
		return "pet";
	case MOUSE_ACT_NONE:
	default:
		return "none";
	}
}

struct json_cursor {
	const char *p;
	const char *end;
};

static inline bool cur_eof(const struct json_cursor *c)
{
	return c->p >= c->end;
}

static inline char cur_peek(const struct json_cursor *c)
{
	return cur_eof(c) ? '\0' : *c->p;
}

static void skip_ws(struct json_cursor *c)
{
	while (!cur_eof(c) &&
	       ((*c->p == ' ') || (*c->p == '\t') || (*c->p == '\r') || (*c->p == '\n'))) {
		++c->p;
	}
}

static bool match_lit(struct json_cursor *c, const char *lit, size_t len)
{
	if ((size_t)(c->end - c->p) < len) {
		return false;
	}
	if (memcmp(c->p, lit, len) != 0) {
		return false;
	}
	c->p += len;
	return true;
}

static int hex_val(char ch)
{
	if ((ch >= '0') && (ch <= '9')) {
		return ch - '0';
	}
	if ((ch >= 'a') && (ch <= 'f')) {
		return 10 + (ch - 'a');
	}
	if ((ch >= 'A') && (ch <= 'F')) {
		return 10 + (ch - 'A');
	}
	return -1;
}

static bool parse_string(struct json_cursor *c, char *dst, size_t cap, bool uppercase)
{
	skip_ws(c);
	if (cur_peek(c) != '"') {
		return false;
	}
	++c->p;

	size_t out_len = 0U;
	while (!cur_eof(c)) {
		char ch = *c->p++;
		if (ch == '"') {
			if ((dst != NULL) && (cap > 0U)) {
				dst[out_len] = '\0';
			}
			return true;
		}
		if (ch == '\\') {
			if (cur_eof(c)) {
				return false;
			}
			const char esc = *c->p++;
			switch (esc) {
			case '"':
			case '\\':
			case '/':
				ch = esc;
				break;
			case 'n':
			case 'r':
			case 't':
			case 'b':
			case 'f':
				ch = ' ';
				break;
			case 'u': {
				uint32_t code = 0U;
				for (int i = 0; i < 4; ++i) {
					if (cur_eof(c)) {
						return false;
					}
					const int hv = hex_val(*c->p++);
					if (hv < 0) {
						return false;
					}
					code = (code << 4) | (uint32_t)hv;
				}
				if ((code >= 0x20U) && (code <= 0x7eU)) {
					ch = (char)code;
				} else if ((code == 0x09U) || (code == 0x0aU) || (code == 0x0dU)) {
					ch = ' ';
				} else {
					ch = '?';
				}
				break;
			}
			default:
				return false;
			}
		} else if ((unsigned char)ch < 0x20U) {
			return false;
		}

		if ((dst != NULL) && (cap > 1U) && (out_len + 1U < cap)) {
			if (((unsigned char)ch < 0x20U) || ((unsigned char)ch > 0x7eU)) {
				ch = '?';
			} else if (uppercase) {
				ch = (char)toupper((unsigned char)ch);
			}
			dst[out_len++] = ch;
		}
	}
	return false;
}

/*
 * RFC 8259 compliant JSON number parser with integer conversion.
 * Enforces no leading zeros, applies decimal/scientific exponents accurately,
 * and saturates cleanly to INT32_MIN..INT32_MAX without signed overflow.
 */
static bool parse_int(struct json_cursor *c, int32_t *out)
{
	skip_ws(c);
	bool neg = false;
	if (cur_peek(c) == '-') {
		neg = true;
		++c->p;
	}
	if (cur_eof(c) || !isdigit((unsigned char)*c->p)) {
		return false;
	}

	uint64_t mantissa = 0U;
	unsigned int sig_digits = 0U;
	int32_t scale10 = 0;

	/* Integer part: enforce JSON no-leading-zero rule (only bare "0" may start with '0'). */
	if (*c->p == '0') {
		++c->p;
		if (!cur_eof(c) && isdigit((unsigned char)*c->p)) {
			return false;
		}
	} else {
		while (!cur_eof(c) && isdigit((unsigned char)*c->p)) {
			const uint32_t d = (uint32_t)(*c->p - '0');
			if (sig_digits < PROTO_MAX_SIG_DIGITS) {
				mantissa = (mantissa * 10U) + d;
				++sig_digits;
			} else if (scale10 < 1000) {
				++scale10;
			}
			++c->p;
		}
	}

	/* Optional fractional part. */
	if (cur_peek(c) == '.') {
		++c->p;
		if (cur_eof(c) || !isdigit((unsigned char)*c->p)) {
			return false;
		}
		while (!cur_eof(c) && isdigit((unsigned char)*c->p)) {
			const uint32_t d = (uint32_t)(*c->p - '0');
			if ((mantissa == 0U) && (d == 0U)) {
				/* Leading zero after decimal point: keep shifting scale when nonzero arrives. */
				if (scale10 > -1000) {
					--scale10;
				}
			} else if (sig_digits < PROTO_MAX_SIG_DIGITS) {
				mantissa = (mantissa * 10U) + d;
				++sig_digits;
				if (scale10 > -1000) {
					--scale10;
				}
			}
			++c->p;
		}
	}

	/* Optional exponent part. */
	if ((cur_peek(c) == 'e') || (cur_peek(c) == 'E')) {
		++c->p;
		bool exp_neg = false;
		if (cur_peek(c) == '+') {
			++c->p;
		} else if (cur_peek(c) == '-') {
			exp_neg = true;
			++c->p;
		}
		if (cur_eof(c) || !isdigit((unsigned char)*c->p)) {
			return false;
		}
		int32_t exp_val = 0;
		while (!cur_eof(c) && isdigit((unsigned char)*c->p)) {
			if (exp_val < 1000) {
				exp_val = (exp_val * 10) + (*c->p - '0');
			}
			++c->p;
		}
		scale10 += exp_neg ? -exp_val : exp_val;
	}

	if (out == NULL) {
		return true;
	}

	/* Apply base-10 exponent cleanly with saturation. */
	uint64_t mag = mantissa;
	if (mag != 0U) {
		if (scale10 > 0) {
			for (int32_t i = 0; i < scale10; ++i) {
				if (mag > 0x100000000ULL) {
					mag = 0x100000000ULL;
					break;
				}
				mag *= 10U;
			}
		} else if (scale10 < 0) {
			for (int32_t i = 0; (i < -scale10) && (mag > 0U); ++i) {
				mag /= 10U;
			}
		}
	}

	if (neg) {
		if (mag >= 0x80000000ULL) {
			*out = INT32_MIN;
		} else {
			*out = -(int32_t)mag;
		}
	} else {
		if (mag >= (uint64_t)INT32_MAX) {
			*out = INT32_MAX;
		} else {
			*out = (int32_t)mag;
		}
	}
	return true;
}

static bool parse_u32(struct json_cursor *c, uint32_t *out)
{
	skip_ws(c);
	if (cur_eof(c) || !isdigit((unsigned char)*c->p)) {
		return false;
	}
	/* Reject leading zeros like 01 (only bare "0" is valid JSON integer). */
	if ((*c->p == '0') && ((c->p + 1) < c->end) && isdigit((unsigned char)c->p[1])) {
		return false;
	}
	uint32_t val = 0U;
	while (!cur_eof(c) && isdigit((unsigned char)*c->p)) {
		const uint32_t digit = (uint32_t)(*c->p - '0');
		if (val > ((UINT32_MAX - digit) / 10U)) {
			return false;
		}
		val = (val * 10U) + digit;
		++c->p;
	}
	/* Reject fractional or exponent forms so IDs/offsets/dimensions are exact integers. */
	if (!cur_eof(c) && ((*c->p == '.') || (*c->p == 'e') || (*c->p == 'E'))) {
		return false;
	}
	if (out != NULL) {
		*out = val;
	}
	return true;
}

static bool parse_bool_like(struct json_cursor *c, bool *out)
{
	skip_ws(c);
	if (match_lit(c, "true", 4U)) {
		*out = true;
		return true;
	}
	if (match_lit(c, "false", 5U)) {
		*out = false;
		return true;
	}
	int32_t v = 0;
	if (parse_int(c, &v)) {
		*out = (v != 0);
		return true;
	}
	return false;
}

static bool parse_int_array(struct json_cursor *c, int32_t *dst, size_t max_items,
			    size_t *out_count)
{
	skip_ws(c);
	if (cur_peek(c) != '[') {
		return false;
	}
	++c->p;
	skip_ws(c);

	size_t count = 0U;
	if (cur_peek(c) == ']') {
		++c->p;
		if (out_count != NULL) {
			*out_count = 0U;
		}
		return true;
	}

	for (;;) {
		int32_t v = 0;
		if (!parse_int(c, &v)) {
			return false;
		}
		if (count < max_items) {
			dst[count] = v;
		}
		++count;

		skip_ws(c);
		if (cur_peek(c) == ',') {
			++c->p;
			continue;
		}
		if (cur_peek(c) == ']') {
			++c->p;
			if (out_count != NULL) {
				*out_count = count;
			}
			return true;
		}
		return false;
	}
}

static bool skip_json_value(struct json_cursor *c, uint8_t depth)
{
	if (depth > PROTO_MAX_SKIP_DEPTH) {
		return false;
	}
	skip_ws(c);
	const char ch = cur_peek(c);
	if (ch == '"') {
		return parse_string(c, NULL, 0U, false);
	}
	if ((ch == '-') || isdigit((unsigned char)ch)) {
		return parse_int(c, NULL);
	}
	if (match_lit(c, "true", 4U) || match_lit(c, "false", 5U) || match_lit(c, "null", 4U)) {
		return true;
	}
	if (ch == '[') {
		++c->p;
		skip_ws(c);
		if (cur_peek(c) == ']') {
			++c->p;
			return true;
		}
		for (;;) {
			if (!skip_json_value(c, (uint8_t)(depth + 1U))) {
				return false;
			}
			skip_ws(c);
			if (cur_peek(c) == ',') {
				++c->p;
				continue;
			}
			if (cur_peek(c) == ']') {
				++c->p;
				return true;
			}
			return false;
		}
	}
	if (ch == '{') {
		++c->p;
		skip_ws(c);
		if (cur_peek(c) == '}') {
			++c->p;
			return true;
		}
		for (;;) {
			if (!parse_string(c, NULL, 0U, false)) {
				return false;
			}
			skip_ws(c);
			if (cur_peek(c) != ':') {
				return false;
			}
			++c->p;
			if (!skip_json_value(c, (uint8_t)(depth + 1U))) {
				return false;
			}
			skip_ws(c);
			if (cur_peek(c) == ',') {
				++c->p;
				continue;
			}
			if (cur_peek(c) == '}') {
				++c->p;
				return true;
			}
			return false;
		}
	}
	return false;
}

static void cancel_gesture_on_host_page_change(struct mouse_console_state *s)
{
	if (s->touch_down) {
		s->touch_cancelled = true;
	}
	s->pending_tap_ctrl = MOUSE_CTRL_NONE;
	s->poweroff_holding = false;
	s->poweroff_fired = false;
	s->poweroff_hold_pct = 0U;
}

static bool parse_raw_string_slice(struct json_cursor *cur, const char **out_ptr, size_t *out_len)
{
	if (cur_peek(cur) != '"') {
		return false;
	}
	++cur->p;
	const char *start = cur->p;
	while (!cur_eof(cur)) {
		const unsigned char c = (unsigned char)*cur->p++;
		if (c == '"') {
			*out_ptr = start;
			*out_len = (size_t)((cur->p - 1) - start);
			return true;
		}
		if ((c == '\\') || (c < 0x20U)) {
			return false;
		}
	}
	return false;
}

bool mouse_proto_apply_bytes(struct mouse_console_state *state, const char *data, size_t len,
			     uint32_t now_ms, struct mouse_proto_result *out)
{
	struct mouse_proto_result res = {0};
	if ((state == NULL) || (data == NULL) || (len == 0U)) {
		if (out != NULL) {
			*out = res;
		}
		return false;
	}
	/* Reject embedded NUL bytes so trailing garbage cannot hide behind a valid prefix. */
	if (memchr(data, '\0', len) != NULL) {
		if (out != NULL) {
			*out = res;
		}
		return false;
	}

	struct mouse_console_state next = *state;
	struct json_cursor cur = {.p = data, .end = data + len};
	bool clear_tether = false;
	bool clear_front_tof = false;
	bool clear_rear_tof = false;
	bool clear_lidar = false;

	enum {
		CANVAS_CMD_NONE = 0,
		CANVAS_CMD_BEGIN,
		CANVAS_CMD_CHUNK,
		CANVAS_CMD_COMMIT,
		CANVAS_CMD_CLEAR,
	} canvas_cmd = CANVAS_CMD_NONE;
	bool has_canvas_id = false;
	uint32_t canvas_id = 0U;
	bool has_canvas_w = false;
	uint16_t canvas_w = 0U;
	bool has_canvas_h = false;
	uint16_t canvas_h = 0U;
	bool has_canvas_off = false;
	uint32_t canvas_off = 0U;
	bool canvas_show = true;
	bool canvas_chunk_ack = false;
	const char *canvas_pal_ptr = NULL;
	size_t canvas_pal_len = 0U;
	const char *canvas_rle_ptr = NULL;
	size_t canvas_rle_len = 0U;
	char canvas_title[MOUSE_CANVAS_TITLE_MAX] = {0};
	char canvas_sub[MOUSE_CANVAS_SUB_MAX] = {0};

	skip_ws(&cur);
	if (cur_peek(&cur) != '{') {
		goto parse_fail;
	}
	++cur.p;
	skip_ws(&cur);

	if (cur_peek(&cur) != '}') {
		for (;;) {
			char key[24];
			if (!parse_string(&cur, key, sizeof(key), false)) {
				goto parse_fail;
			}
			skip_ws(&cur);
			if (cur_peek(&cur) != ':') {
				goto parse_fail;
			}
			++cur.p;
			skip_ws(&cur);

			if (strcmp(key, "mood") == 0) {
				char val[24];
				enum mouse_mood mood = MOUSE_MOOD_READY;
				if (!parse_string(&cur, val, sizeof(val), false)) {
					goto parse_fail;
				}
				if (mouse_mood_from_name(val, &mood)) {
					next.mood = mood;
					res.state_updated = true;
				}
			} else if (strcmp(key, "pill") == 0) {
				if (!parse_string(&cur, next.pill, sizeof(next.pill), true)) {
					goto parse_fail;
				}
				res.state_updated = true;
			} else if (strcmp(key, "txt") == 0) {
				if (!parse_string(&cur, next.thought, sizeof(next.thought),
						  false)) {
					goto parse_fail;
				}
				res.state_updated = true;
			} else if (strcmp(key, "batt_mv") == 0) {
				int32_t v = 0;
				if (!parse_int(&cur, &v)) {
					goto parse_fail;
				}
				next.batt_mv = (uint16_t)MOUSE_CLAMP(v, 0, 30000);
				next.has_batt = (next.batt_mv > 0U);
				res.state_updated = true;
			} else if (strcmp(key, "soc") == 0) {
				int32_t v = 0;
				if (!parse_int(&cur, &v)) {
					goto parse_fail;
				}
				next.soc_pct = (int8_t)MOUSE_CLAMP(v, -1, 100);
				res.state_updated = true;
			} else if (strcmp(key, "chg") == 0) {
				bool b = false;
				if (!parse_bool_like(&cur, &b)) {
					goto parse_fail;
				}
				next.charging = b;
				next.has_tether = true;
				next.tether_unknown = false;
				res.state_updated = true;
			} else if (strcmp(key, "tether") == 0) {
				bool b = false;
				if (!parse_bool_like(&cur, &b)) {
					goto parse_fail;
				}
				next.tether_connected = b;
				next.has_tether = true;
				next.tether_unknown = false;
				res.state_updated = true;
			} else if (strcmp(key, "t_ok") == 0) {
				bool b = false;
				if (!parse_bool_like(&cur, &b)) {
					goto parse_fail;
				}
				if (!b) {
					clear_tether = true;
				} else {
					next.tether_unknown = false;
				}
				res.state_updated = true;
			} else if (strcmp(key, "f_ok") == 0) {
				bool b = false;
				if (!parse_bool_like(&cur, &b)) {
					goto parse_fail;
				}
				if (!b) {
					clear_front_tof = true;
					res.state_updated = true;
				}
			} else if (strcmp(key, "r_ok") == 0) {
				bool b = false;
				if (!parse_bool_like(&cur, &b)) {
					goto parse_fail;
				}
				if (!b) {
					clear_rear_tof = true;
					res.state_updated = true;
				}
			} else if (strcmp(key, "l_ok") == 0) {
				bool b = false;
				if (!parse_bool_like(&cur, &b)) {
					goto parse_fail;
				}
				if (!b) {
					clear_lidar = true;
					res.state_updated = true;
				}
			} else if (strcmp(key, "temp_c") == 0) {
				int32_t v = 0;
				if (!parse_int(&cur, &v)) {
					goto parse_fail;
				}
				next.cpu_temp_c = (int8_t)MOUSE_CLAMP(v, -40, 125);
				res.state_updated = true;
			} else if (strcmp(key, "gaze") == 0) {
				int32_t arr[2] = {0, 0};
				size_t cnt = 0U;
				if (!parse_int_array(&cur, arr, 2U, &cnt) || (cnt < 2U)) {
					goto parse_fail;
				}
				next.gaze_x = (int8_t)MOUSE_CLAMP(arr[0], -100, 100);
				next.gaze_y = (int8_t)MOUSE_CLAMP(arr[1], -100, 100);
				res.state_updated = true;
			} else if (strcmp(key, "f_mm") == 0) {
				int32_t v = 0;
				if (!parse_int(&cur, &v)) {
					goto parse_fail;
				}
				next.front_low_mm = (uint16_t)MOUSE_CLAMP(v, 0, 10000);
				next.has_front_tof = true;
				res.state_updated = true;
			} else if (strcmp(key, "lifted") == 0) {
				bool b = false;
				if (!parse_bool_like(&cur, &b)) {
					goto parse_fail;
				}
				next.host_lifted = b;
				res.state_updated = true;
			} else if (strcmp(key, "shutdown") == 0) {
				bool b = false;
				if (!parse_bool_like(&cur, &b)) {
					goto parse_fail;
				}
				next.host_shutdown = b;
				res.state_updated = true;
			} else if (strcmp(key, "f_drop") == 0) {
				bool b = false;
				if (!parse_bool_like(&cur, &b)) {
					goto parse_fail;
				}
				next.front_drop = b;
				next.has_front_tof = true;
				res.state_updated = true;
			} else if (strcmp(key, "r_mm") == 0) {
				int32_t v = 0;
				if (!parse_int(&cur, &v)) {
					goto parse_fail;
				}
				next.rear_low_mm = (uint16_t)MOUSE_CLAMP(v, 0, 10000);
				next.has_rear_tof = true;
				res.state_updated = true;
			} else if (strcmp(key, "r_drop") == 0) {
				bool b = false;
				if (!parse_bool_like(&cur, &b)) {
					goto parse_fail;
				}
				next.rear_drop = b;
				next.has_rear_tof = true;
				res.state_updated = true;
			} else if (strcmp(key, "oct") == 0) {
				int32_t arr[MOUSE_CONSOLE_LIDAR_OCTS] = {0};
				size_t cnt = 0U;
				if (!parse_int_array(&cur, arr, MOUSE_CONSOLE_LIDAR_OCTS, &cnt)) {
					goto parse_fail;
				}
				for (size_t i = 0U; i < MOUSE_CONSOLE_LIDAR_OCTS; ++i) {
					next.lidar_oct_mm[i] =
						(i < cnt) ? (uint16_t)MOUSE_CLAMP(arr[i], 0, 12000)
							  : 0U;
				}
				next.has_lidar = true;
				res.state_updated = true;
			} else if (strcmp(key, "ftof") == 0) {
				int32_t arr[MOUSE_CONSOLE_TOF_BANDS] = {0};
				size_t cnt = 0U;
				if (!parse_int_array(&cur, arr, MOUSE_CONSOLE_TOF_BANDS, &cnt)) {
					goto parse_fail;
				}
				for (size_t i = 0U; i < MOUSE_CONSOLE_TOF_BANDS; ++i) {
					next.front_tof_mm[i] =
						(i < cnt) ? (uint16_t)MOUSE_CLAMP(arr[i], 0, 4000)
							  : 0U;
				}
				next.has_front_tof = true;
				res.state_updated = true;
			} else if (strcmp(key, "rtof") == 0) {
				int32_t arr[MOUSE_CONSOLE_TOF_BANDS] = {0};
				size_t cnt = 0U;
				if (!parse_int_array(&cur, arr, MOUSE_CONSOLE_TOF_BANDS, &cnt)) {
					goto parse_fail;
				}
				for (size_t i = 0U; i < MOUSE_CONSOLE_TOF_BANDS; ++i) {
					next.rear_tof_mm[i] =
						(i < cnt) ? (uint16_t)MOUSE_CLAMP(arr[i], 0, 4000)
							  : 0U;
				}
				next.has_rear_tof = true;
				res.state_updated = true;
			} else if (strcmp(key, "bl") == 0) {
				int32_t v = 0;
				if (!parse_int(&cur, &v)) {
					goto parse_fail;
				}
				next.backlight_pct = (uint8_t)MOUSE_CLAMP(v, 10, 100);
				res.has_backlight = true;
				res.backlight_pct = next.backlight_pct;
				res.state_updated = true;
			} else if (strcmp(key, "page") == 0) {
				if (cur_peek(&cur) == '"') {
					char pval[16];
					enum mouse_page pg = MOUSE_PAGE_FACE;
					if (!parse_string(&cur, pval, sizeof(pval), false)) {
						goto parse_fail;
					}
					if (mouse_page_from_name(pval, &pg)) {
						if (pg != next.page) {
							cancel_gesture_on_host_page_change(&next);
						}
						next.page = pg;
						next.last_interaction_ms = now_ms;
						res.has_page = true;
						res.page = pg;
						res.state_updated = true;
					}
				} else {
					int32_t v = 0;
					if (!parse_int(&cur, &v)) {
						goto parse_fail;
					}
					if ((v >= 0) && (v < (int32_t)MOUSE_PAGE_COUNT)) {
						const enum mouse_page pg = (enum mouse_page)v;
						if (pg != next.page) {
							cancel_gesture_on_host_page_change(&next);
						}
						next.page = pg;
						next.last_interaction_ms = now_ms;
						res.has_page = true;
						res.page = pg;
						res.state_updated = true;
					}
				}
			} else if (strcmp(key, "beep") == 0) {
				int32_t arr[2] = {0, 0};
				size_t cnt = 0U;
				if (!parse_int_array(&cur, arr, 2U, &cnt) || (cnt < 2U)) {
					goto parse_fail;
				}
				res.has_beep = true;
				res.beep_hz = (uint32_t)MOUSE_CLAMP(arr[0], 150, 5000);
				res.beep_ms = (uint32_t)MOUSE_CLAMP(arr[1], 10, 500);
			} else if (strcmp(key, "voice") == 0) {
				char vname[24];
				enum mouse_voice_id vid = MOUSE_VOICE_NONE;
				if (!parse_string(&cur, vname, sizeof(vname), false)) {
					goto parse_fail;
				}
				if (mouse_voice_from_name(vname, &vid)) {
					res.has_voice = true;
					res.voice = vid;
				}
			} else if (strcmp(key, "speak") == 0) {
				if (!parse_string(&cur, res.speak, sizeof(res.speak), false)) {
					goto parse_fail;
				}
				if (res.speak[0] != '\0') {
					res.has_speak = true;
				}
			} else if (strcmp(key, "chirp") == 0) {
				/* [start_hz, end_hz, dur_ms] or [start, end, dur, duty, vib_hz, vib_pct] */
				int32_t arr[6] = {1000, 1800, 80, 22, 0, 0};
				size_t cnt = 0U;
				if (!parse_int_array(&cur, arr, 6U, &cnt) || (cnt < 3U)) {
					goto parse_fail;
				}
				res.has_chirp = true;
				res.chirp.start_hz = (uint16_t)MOUSE_CLAMP(arr[0], 150, 5000);
				res.chirp.end_hz = (uint16_t)MOUSE_CLAMP(arr[1], 150, 5000);
				res.chirp.duration_ms = (uint16_t)MOUSE_CLAMP(arr[2], 10, 600);
				res.chirp.pause_ms = 0U;
				res.chirp.duty_pct =
					(cnt >= 4U) ? (uint8_t)MOUSE_CLAMP(arr[3], 2, 45) : 22U;
				res.chirp.vibrato_hz =
					(cnt >= 5U) ? (uint8_t)MOUSE_CLAMP(arr[4], 0, 60) : 0U;
				res.chirp.vibrato_pct =
					(cnt >= 6U) ? (uint8_t)MOUSE_CLAMP(arr[5], 0, 25) : 0U;
			} else if (strcmp(key, "vol") == 0) {
				int32_t v = 0;
				if (!parse_int(&cur, &v)) {
					goto parse_fail;
				}
				res.has_volume = true;
				res.volume_pct = (uint8_t)MOUSE_CLAMP(v, 0, 100);
			} else if (strcmp(key, "song") == 0) {
				char sname[16];
				enum mouse_song_id sid = MOUSE_SONG_NONE;
				if (!parse_string(&cur, sname, sizeof(sname), false)) {
					goto parse_fail;
				}
				if (mouse_song_from_name(sname, &sid)) {
					res.has_song = true;
					res.song = sid;
				}
			} else if (strcmp(key, "cmd") == 0) {
				char cmd[24];
				if (!parse_string(&cur, cmd, sizeof(cmd), false)) {
					goto parse_fail;
				}
				if (strcmp(cmd, "ping") == 0) {
					res.req_ping = true;
				} else if (strcmp(cmd, "diag") == 0) {
					res.req_diag = true;
				} else if (strcmp(cmd, "bootloader") == 0) {
					res.req_bootloader = true;
				} else if (strcmp(cmd, "canvas_begin") == 0) {
					canvas_cmd = CANVAS_CMD_BEGIN;
				} else if (strcmp(cmd, "canvas_chunk") == 0) {
					canvas_cmd = CANVAS_CMD_CHUNK;
				} else if (strcmp(cmd, "canvas_commit") == 0) {
					canvas_cmd = CANVAS_CMD_COMMIT;
				} else if (strcmp(cmd, "canvas_clear") == 0) {
					canvas_cmd = CANVAS_CMD_CLEAR;
				}
			} else if (strcmp(key, "id") == 0) {
				uint32_t v = 0U;
				if (!parse_u32(&cur, &v)) {
					goto parse_fail;
				}
				has_canvas_id = true;
				canvas_id = v;
			} else if (strcmp(key, "w") == 0) {
				uint32_t v = 0U;
				if (!parse_u32(&cur, &v) || (v > 65535U)) {
					goto parse_fail;
				}
				has_canvas_w = true;
				canvas_w = (uint16_t)v;
			} else if (strcmp(key, "h") == 0) {
				uint32_t v = 0U;
				if (!parse_u32(&cur, &v) || (v > 65535U)) {
					goto parse_fail;
				}
				has_canvas_h = true;
				canvas_h = (uint16_t)v;
			} else if (strcmp(key, "off") == 0) {
				uint32_t v = 0U;
				if (!parse_u32(&cur, &v)) {
					goto parse_fail;
				}
				has_canvas_off = true;
				canvas_off = v;
			} else if (strcmp(key, "show") == 0) {
				bool b = true;
				if (!parse_bool_like(&cur, &b)) {
					goto parse_fail;
				}
				canvas_show = b;
			} else if (strcmp(key, "ack") == 0) {
				bool b = false;
				if (!parse_bool_like(&cur, &b)) {
					goto parse_fail;
				}
				canvas_chunk_ack = b;
			} else if (strcmp(key, "pal") == 0) {
				if (!parse_raw_string_slice(&cur, &canvas_pal_ptr,
							    &canvas_pal_len)) {
					goto parse_fail;
				}
			} else if (strcmp(key, "rle") == 0) {
				if (!parse_raw_string_slice(&cur, &canvas_rle_ptr,
							    &canvas_rle_len)) {
					goto parse_fail;
				}
			} else if (strcmp(key, "title") == 0) {
				if (!parse_string(&cur, canvas_title, sizeof(canvas_title), true)) {
					goto parse_fail;
				}
			} else if (strcmp(key, "sub") == 0) {
				if (!parse_string(&cur, canvas_sub, sizeof(canvas_sub), false)) {
					goto parse_fail;
				}
			} else {
				if (!skip_json_value(&cur, 0U)) {
					goto parse_fail;
				}
			}

			skip_ws(&cur);
			if (cur_peek(&cur) == ',') {
				++cur.p;
				continue;
			}
			if (cur_peek(&cur) == '}') {
				break;
			}
			goto parse_fail;
		}
	}

	++cur.p; /* consume '}' */
	skip_ws(&cur);
	if (!cur_eof(&cur)) {
		goto parse_fail;
	}

	if (clear_tether) {
		next.has_tether = true;
		next.tether_unknown = true;
		next.charging = false;
		next.tether_connected = true;
	}
	if (clear_front_tof) {
		next.has_front_tof = false;
		next.front_low_mm = 0U;
		next.front_drop = false;
		memset(next.front_tof_mm, 0, sizeof(next.front_tof_mm));
	}
	if (clear_rear_tof) {
		next.has_rear_tof = false;
		next.rear_low_mm = 0U;
		next.rear_drop = false;
		memset(next.rear_tof_mm, 0, sizeof(next.rear_tof_mm));
	}
	if (clear_lidar) {
		next.has_lidar = false;
		memset(next.lidar_oct_mm, 0, sizeof(next.lidar_oct_mm));
	}

	switch (canvas_cmd) {
	case CANVAS_CMD_BEGIN:
		if (has_canvas_id && has_canvas_w && has_canvas_h && (canvas_pal_ptr != NULL)) {
			if (mouse_canvas_begin(canvas_id, canvas_w, canvas_h, canvas_pal_ptr,
					       canvas_pal_len, canvas_title, canvas_sub)) {
				next.canvas_begin_page_seq = next.user_page_seq;
			}
		}
		break;
	case CANVAS_CMD_CHUNK:
		if (has_canvas_id && has_canvas_off && (canvas_rle_ptr != NULL)) {
			const bool ok = mouse_canvas_chunk_rle_b64(
				canvas_id, canvas_off, canvas_rle_ptr, canvas_rle_len);
			if (canvas_chunk_ack) {
				res.has_canvas_chunk_ack = true;
				res.canvas_ack_id = canvas_id;
				res.canvas_ack_off = canvas_off;
				res.canvas_ack_ok = ok;
			}
		}
		break;
	case CANVAS_CMD_COMMIT:
		if (has_canvas_id) {
			const bool ok = mouse_canvas_commit(canvas_id);
			res.has_canvas_ack = true;
			res.canvas_ack_id = canvas_id;
			res.canvas_ack_ok = ok;
			if (ok) {
				next.canvas_has_image = true;
				next.canvas_active_id = canvas_id;
				res.state_updated = true;
				/*
				 * Never hijack an active touch, deferred STOP tap, power-off hold,
				 * or manual page navigation performed since canvas_begin. The
				 * completed image stays published in the active slot either way.
				 */
				const bool user_busy =
					next.touch_down || next.poweroff_holding ||
					(next.pending_tap_ctrl != MOUSE_CTRL_NONE);
				const bool user_navigated =
					(next.user_page_seq != next.canvas_begin_page_seq);
				if (canvas_show && !user_busy && !user_navigated) {
					next.page = MOUSE_PAGE_CANVAS;
					next.last_interaction_ms = now_ms;
					res.has_page = true;
					res.page = MOUSE_PAGE_CANVAS;
				}
			}
			res.canvas_ack_page = next.page;
		}
		break;
	case CANVAS_CMD_CLEAR:
		mouse_canvas_clear();
		next.canvas_has_image = false;
		next.canvas_active_id = 0U;
		res.state_updated = true;
		if (next.page == MOUSE_PAGE_CANVAS) {
			cancel_gesture_on_host_page_change(&next);
			next.page = MOUSE_PAGE_FACE;
			res.has_page = true;
			res.page = MOUSE_PAGE_FACE;
		}
		break;
	case CANVAS_CMD_NONE:
	default:
		break;
	}

	next.host_linked = true;
	next.host_ever_linked = true;
	next.last_host_rx_ms = now_ms;
	*state = next;
	res.parsed_ok = true;
	if (out != NULL) {
		*out = res;
	}
	return true;

parse_fail:
	if (out != NULL) {
		memset(out, 0, sizeof(*out));
	}
	return false;
}

bool mouse_proto_apply_line(struct mouse_console_state *state, const char *line, uint32_t now_ms,
			    struct mouse_proto_result *out)
{
	if (line == NULL) {
		if (out != NULL) {
			memset(out, 0, sizeof(*out));
		}
		return false;
	}
	return mouse_proto_apply_bytes(state, line, strlen(line), now_ms, out);
}

static size_t clamp_written(int n, size_t cap)
{
	if ((n < 0) || (cap == 0U)) {
		return 0U;
	}
	if ((size_t)n >= cap) {
		return cap - 1U;
	}
	return (size_t)n;
}

size_t mouse_proto_fmt_boot(char *buf, size_t cap, bool imu_ok, uint8_t imu_addr)
{
	const int n = snprintf(
		buf, cap,
		"{\"ev\":\"boot\",\"fw\":\"mouse-console-0.3\",\"w\":240,\"h\":280,"
		"\"imu\":%s,\"imu_addr\":%u,\"esc\":true,\"canvas\":true,\"cw\":%u,\"ch\":%u}\n",
		imu_ok ? "true" : "false", (unsigned int)imu_addr, (unsigned int)MOUSE_CANVAS_W,
		(unsigned int)MOUSE_CANVAS_H);
	return clamp_written(n, cap);
}

size_t mouse_proto_fmt_pong(char *buf, size_t cap, const struct mouse_console_state *state)
{
	const int n = snprintf(
		buf, cap,
		"{\"ev\":\"pong\",\"ms\":%lu,\"fw\":\"mouse-console-0.3\",\"mood\":\"%s\","
		"\"page\":\"%s\",\"bl\":%u,\"imu\":%s,\"esc\":true,\"canvas\":true,"
		"\"cw\":%u,\"ch\":%u,\"audio_cpu_pct10\":%u}\n",
		(unsigned long)state->now_ms, mouse_mood_name(state->mood),
		mouse_page_name(state->page), (unsigned int)state->backlight_pct,
		state->imu_valid ? "true" : "false", (unsigned int)MOUSE_CANVAS_W,
		(unsigned int)MOUSE_CANVAS_H, (unsigned int)state->audio_cpu_pct10);
	return clamp_written(n, cap);
}

size_t mouse_proto_fmt_action(char *buf, size_t cap, enum mouse_touch_action action, int16_t x,
			      int16_t y, uint32_t now_ms)
{
	const int n = snprintf(
		buf, cap,
		"{\"ev\":\"action\",\"act\":\"%s\",\"x\":%d,\"y\":%d,\"ms\":%lu}\n",
		mouse_action_name(action), (int)x, (int)y, (unsigned long)now_ms);
	return clamp_written(n, cap);
}

size_t mouse_proto_fmt_page(char *buf, size_t cap, enum mouse_page page, uint32_t now_ms)
{
	const int n = snprintf(buf, cap, "{\"ev\":\"page\",\"page\":\"%s\",\"ms\":%lu}\n",
			       mouse_page_name(page), (unsigned long)now_ms);
	return clamp_written(n, cap);
}

size_t mouse_proto_fmt_imu(char *buf, size_t cap, const struct mouse_console_state *state,
			   uint32_t now_ms)
{
	const int n = snprintf(
		buf, cap,
		"{\"ev\":\"imu\",\"p\":%d,\"r\":%d,\"yr\":%d,\"vib\":%u,\"surf\":\"%s\","
		"\"cal\":%s,\"ax\":%d,\"ay\":%d,\"az\":%d,\"gx\":%d,\"gy\":%d,\"gz\":%d,"
		"\"ms\":%lu}\n",
		(int)state->imu.pitch_ddeg, (int)state->imu.roll_ddeg, (int)state->imu.yaw_ddps,
		(unsigned int)state->imu.vib_rms_mg, mouse_surface_name(state->imu.surface),
		state->imu.gyro_cal_locked ? "true" : "false", (int)state->imu_ax_mg,
		(int)state->imu_ay_mg, (int)state->imu_az_mg, (int)state->imu_gx_ddps,
		(int)state->imu_gy_ddps, (int)state->imu_gz_ddps, (unsigned long)now_ms);
	return clamp_written(n, cap);
}

size_t mouse_proto_fmt_bump(char *buf, size_t cap, enum mouse_bump_dir dir, uint16_t peak_mg,
			    uint32_t now_ms)
{
	const int n = snprintf(buf, cap, "{\"ev\":\"bump\",\"dir\":\"%s\",\"mg\":%u,\"ms\":%lu}\n",
			       mouse_bump_dir_name(dir), (unsigned int)peak_mg,
			       (unsigned long)now_ms);
	return clamp_written(n, cap);
}

size_t mouse_proto_fmt_lift(char *buf, size_t cap, uint32_t now_ms)
{
	const int n = snprintf(buf, cap, "{\"ev\":\"lift\",\"ms\":%lu}\n", (unsigned long)now_ms);
	return clamp_written(n, cap);
}
