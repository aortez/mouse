/*
 * Compact NDJSON protocol parser and event formatter for the Mouse RP2040 console.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "console_proto.h"

#include <ctype.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "portable_util.h"

#define PROTO_MAX_SKIP_DEPTH 8U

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
};

static void skip_ws(struct json_cursor *c)
{
	while ((*c->p == ' ') || (*c->p == '\t') || (*c->p == '\r') || (*c->p == '\n')) {
		++c->p;
	}
}

static bool parse_string(struct json_cursor *c, char *dst, size_t cap, bool uppercase)
{
	skip_ws(c);
	if (*c->p != '"') {
		return false;
	}
	++c->p;

	size_t out_len = 0U;
	while (*c->p != '\0') {
		char ch = *c->p++;
		if (ch == '"') {
			if ((dst != NULL) && (cap > 0U)) {
				dst[out_len] = '\0';
			}
			return true;
		}
		if (ch == '\\') {
			const char esc = *c->p++;
			if (esc == '\0') {
				return false;
			}
			switch (esc) {
			case '"':
			case '\\':
			case '/':
				ch = esc;
				break;
			case 'n':
			case 'r':
			case 't':
				ch = ' ';
				break;
			case 'b':
			case 'f':
				ch = ' ';
				break;
			case 'u':
				/* Consume 4 hex digits; substitute '?' for non-ASCII escapes. */
				for (int i = 0; i < 4; ++i) {
					if (!isxdigit((unsigned char)*c->p)) {
						return false;
					}
					++c->p;
				}
				ch = '?';
				break;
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

static bool parse_int(struct json_cursor *c, int32_t *out)
{
	skip_ws(c);
	bool neg = false;
	if (*c->p == '-') {
		neg = true;
		++c->p;
	}
	if (!isdigit((unsigned char)*c->p)) {
		return false;
	}

	int64_t val = 0;
	while (isdigit((unsigned char)*c->p)) {
		const int digit = *c->p - '0';
		if (val < 100000000LL) {
			val = (val * 10LL) + digit;
		}
		++c->p;
	}

	/* Accept and truncate fractional/exponent tails for JSON number compatibility. */
	if (*c->p == '.') {
		++c->p;
		if (!isdigit((unsigned char)*c->p)) {
			return false;
		}
		while (isdigit((unsigned char)*c->p)) {
			++c->p;
		}
	}
	if ((*c->p == 'e') || (*c->p == 'E')) {
		++c->p;
		if ((*c->p == '+') || (*c->p == '-')) {
			++c->p;
		}
		if (!isdigit((unsigned char)*c->p)) {
			return false;
		}
		while (isdigit((unsigned char)*c->p)) {
			++c->p;
		}
	}

	if (neg) {
		val = -val;
	}
	if (val > INT32_MAX) {
		val = INT32_MAX;
	} else if (val < INT32_MIN) {
		val = INT32_MIN;
	}
	if (out != NULL) {
		*out = (int32_t)val;
	}
	return true;
}

static bool parse_bool_like(struct json_cursor *c, bool *out)
{
	skip_ws(c);
	if (strncmp(c->p, "true", 4U) == 0) {
		c->p += 4U;
		*out = true;
		return true;
	}
	if (strncmp(c->p, "false", 5U) == 0) {
		c->p += 5U;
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
	if (*c->p != '[') {
		return false;
	}
	++c->p;
	skip_ws(c);

	size_t count = 0U;
	if (*c->p == ']') {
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
		if (*c->p == ',') {
			++c->p;
			continue;
		}
		if (*c->p == ']') {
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
	const char ch = *c->p;
	if (ch == '"') {
		return parse_string(c, NULL, 0U, false);
	}
	if ((ch == '-') || isdigit((unsigned char)ch)) {
		return parse_int(c, NULL);
	}
	if (strncmp(c->p, "true", 4U) == 0) {
		c->p += 4U;
		return true;
	}
	if (strncmp(c->p, "false", 5U) == 0) {
		c->p += 5U;
		return true;
	}
	if (strncmp(c->p, "null", 4U) == 0) {
		c->p += 4U;
		return true;
	}
	if (ch == '[') {
		++c->p;
		skip_ws(c);
		if (*c->p == ']') {
			++c->p;
			return true;
		}
		for (;;) {
			if (!skip_json_value(c, (uint8_t)(depth + 1U))) {
				return false;
			}
			skip_ws(c);
			if (*c->p == ',') {
				++c->p;
				continue;
			}
			if (*c->p == ']') {
				++c->p;
				return true;
			}
			return false;
		}
	}
	if (ch == '{') {
		++c->p;
		skip_ws(c);
		if (*c->p == '}') {
			++c->p;
			return true;
		}
		for (;;) {
			if (!parse_string(c, NULL, 0U, false)) {
				return false;
			}
			skip_ws(c);
			if (*c->p != ':') {
				return false;
			}
			++c->p;
			if (!skip_json_value(c, (uint8_t)(depth + 1U))) {
				return false;
			}
			skip_ws(c);
			if (*c->p == ',') {
				++c->p;
				continue;
			}
			if (*c->p == '}') {
				++c->p;
				return true;
			}
			return false;
		}
	}
	return false;
}

bool mouse_proto_apply_line(struct mouse_console_state *state, const char *line, uint32_t now_ms,
			    struct mouse_proto_result *out)
{
	struct mouse_proto_result res = {0};
	if ((state == NULL) || (line == NULL)) {
		if (out != NULL) {
			*out = res;
		}
		return false;
	}

	struct mouse_console_state next = *state;
	struct json_cursor cur = {.p = line};

	skip_ws(&cur);
	if (*cur.p != '{') {
		if (out != NULL) {
			*out = res;
		}
		return false;
	}
	++cur.p;
	skip_ws(&cur);

	if (*cur.p != '}') {
		for (;;) {
			char key[24];
			if (!parse_string(&cur, key, sizeof(key), false)) {
				goto parse_fail;
			}
			skip_ws(&cur);
			if (*cur.p != ':') {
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
				res.state_updated = true;
			} else if (strcmp(key, "tether") == 0) {
				bool b = false;
				if (!parse_bool_like(&cur, &b)) {
					goto parse_fail;
				}
				next.tether_connected = b;
				res.state_updated = true;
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
				res.state_updated = true;
			} else if (strcmp(key, "f_drop") == 0) {
				bool b = false;
				if (!parse_bool_like(&cur, &b)) {
					goto parse_fail;
				}
				next.front_drop = b;
				res.state_updated = true;
			} else if (strcmp(key, "r_mm") == 0) {
				int32_t v = 0;
				if (!parse_int(&cur, &v)) {
					goto parse_fail;
				}
				next.rear_low_mm = (uint16_t)MOUSE_CLAMP(v, 0, 10000);
				res.state_updated = true;
			} else if (strcmp(key, "r_drop") == 0) {
				bool b = false;
				if (!parse_bool_like(&cur, &b)) {
					goto parse_fail;
				}
				next.rear_drop = b;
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
				if (*cur.p == '"') {
					char pval[16];
					enum mouse_page pg = MOUSE_PAGE_FACE;
					if (!parse_string(&cur, pval, sizeof(pval), false)) {
						goto parse_fail;
					}
					if (mouse_page_from_name(pval, &pg)) {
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
						next.page = (enum mouse_page)v;
						next.last_interaction_ms = now_ms;
						res.has_page = true;
						res.page = next.page;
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
			} else if (strcmp(key, "cmd") == 0) {
				char cmd[24];
				if (!parse_string(&cur, cmd, sizeof(cmd), false)) {
					goto parse_fail;
				}
				if (strcmp(cmd, "ping") == 0) {
					res.req_ping = true;
				} else if (strcmp(cmd, "bootloader") == 0) {
					res.req_bootloader = true;
				}
			} else {
				if (!skip_json_value(&cur, 0U)) {
					goto parse_fail;
				}
			}

			skip_ws(&cur);
			if (*cur.p == ',') {
				++cur.p;
				continue;
			}
			if (*cur.p == '}') {
				break;
			}
			goto parse_fail;
		}
	}

	++cur.p; /* consume '}' */
	skip_ws(&cur);
	if (*cur.p != '\0') {
		goto parse_fail;
	}

	next.host_linked = true;
	next.last_host_rx_ms = now_ms;
	*state = next;
	res.parsed_ok = true;
	if (out != NULL) {
		*out = res;
	}
	return true;

parse_fail:
	if (out != NULL) {
		*out = res;
	}
	return false;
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
		"{\"ev\":\"boot\",\"fw\":\"mouse-console-0.1\",\"w\":240,\"h\":280,"
		"\"imu\":%s,\"imu_addr\":%u}\n",
		imu_ok ? "true" : "false", (unsigned int)imu_addr);
	return clamp_written(n, cap);
}

size_t mouse_proto_fmt_pong(char *buf, size_t cap, const struct mouse_console_state *state)
{
	const int n = snprintf(
		buf, cap,
		"{\"ev\":\"pong\",\"ms\":%lu,\"mood\":\"%s\",\"page\":\"%s\","
		"\"bl\":%u,\"imu\":%s}\n",
		(unsigned long)state->now_ms, mouse_mood_name(state->mood),
		mouse_page_name(state->page), (unsigned int)state->backlight_pct,
		state->imu_valid ? "true" : "false");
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
		"{\"ev\":\"imu\",\"ax\":%d,\"ay\":%d,\"az\":%d,"
		"\"gx\":%d,\"gy\":%d,\"gz\":%d,\"ms\":%lu}\n",
		(int)state->imu_ax_mg, (int)state->imu_ay_mg, (int)state->imu_az_mg,
		(int)state->imu_gx_ddps, (int)state->imu_gy_ddps, (int)state->imu_gz_ddps,
		(unsigned long)now_ms);
	return clamp_written(n, cap);
}
