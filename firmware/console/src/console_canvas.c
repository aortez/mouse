/*
 * Double-buffered 104x104 16-color RGB565 canvas store & PackBits-RLE chunk decoder.
 * Pure portable C11 with zero dynamic allocation.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "console_canvas.h"

#include <stdio.h>
#include <string.h>

#define CANVAS_CHUNK_MAX_ENCODED_BYTES 280U

struct canvas_slot {
	bool valid;
	uint32_t id;
	uint32_t written;
	char title[MOUSE_CANVAS_TITLE_MAX];
	char subtitle[MOUSE_CANVAS_SUB_MAX];
	mouse_color_t palette[MOUSE_CANVAS_PALETTE_COLORS];
	uint8_t pixels[MOUSE_CANVAS_BYTES];
};

static struct canvas_slot staging_slot;
static struct canvas_slot active_slot;
static uint8_t chunk_decode_buf[CANVAS_CHUNK_MAX_ENCODED_BYTES];

static int hex_nibble(char ch)
{
	if ((ch >= '0') && (ch <= '9')) {
		return ch - '0';
	}
	if ((ch >= 'a') && (ch <= 'f')) {
		return (ch - 'a') + 10;
	}
	if ((ch >= 'A') && (ch <= 'F')) {
		return (ch - 'A') + 10;
	}
	return -1;
}

static int b64_val(char ch)
{
	if ((ch >= 'A') && (ch <= 'Z')) {
		return ch - 'A';
	}
	if ((ch >= 'a') && (ch <= 'z')) {
		return (ch - 'a') + 26;
	}
	if ((ch >= '0') && (ch <= '9')) {
		return (ch - '0') + 52;
	}
	if (ch == '+') {
		return 62;
	}
	if (ch == '/') {
		return 63;
	}
	return -1;
}

static bool decode_base64(const char *src, size_t src_len, uint8_t *dst, size_t dst_cap,
			  size_t *out_len)
{
	if ((src == NULL) || (dst == NULL) || (out_len == NULL)) {
		return false;
	}
	if ((src_len == 0U) || ((src_len % 4U) != 0U)) {
		return false;
	}

	size_t produced = 0U;
	for (size_t i = 0U; i < src_len; i += 4U) {
		const int v0 = b64_val(src[i]);
		const int v1 = b64_val(src[i + 1U]);
		if ((v0 < 0) || (v1 < 0)) {
			return false;
		}
		const bool pad2 = (src[i + 2U] == '=');
		const bool pad3 = (src[i + 3U] == '=');
		if (pad2 && !pad3) {
			return false;
		}
		if ((pad2 || pad3) && ((i + 4U) != src_len)) {
			return false;
		}
		const int v2 = pad2 ? 0 : b64_val(src[i + 2U]);
		const int v3 = pad3 ? 0 : b64_val(src[i + 3U]);
		if ((v2 < 0) || (v3 < 0)) {
			return false;
		}

		if (produced >= dst_cap) {
			return false;
		}
		dst[produced++] = (uint8_t)(((uint32_t)v0 << 2) | ((uint32_t)v1 >> 4));
		if (!pad2) {
			if (produced >= dst_cap) {
				return false;
			}
			dst[produced++] =
				(uint8_t)((((uint32_t)v1 & 0x0FU) << 4) | ((uint32_t)v2 >> 2));
		}
		if (!pad3) {
			if (produced >= dst_cap) {
				return false;
			}
			dst[produced++] =
				(uint8_t)((((uint32_t)v2 & 0x03U) << 6) | (uint32_t)v3);
		}
	}

	*out_len = produced;
	return true;
}

static bool decode_packbits_append(const uint8_t *src, size_t src_len, uint8_t *dst,
				   uint32_t dst_cap, uint32_t *io_written)
{
	if ((src == NULL) || (dst == NULL) || (io_written == NULL)) {
		return false;
	}
	size_t si = 0U;
	uint32_t di = *io_written;
	while (si < src_len) {
		const uint8_t ctrl = src[si++];
		if (ctrl < 128U) {
			const uint32_t run = (uint32_t)ctrl + 1U;
			if (((size_t)run > (src_len - si)) || (run > (dst_cap - di))) {
				return false;
			}
			memcpy(&dst[di], &src[si], run);
			si += run;
			di += run;
		} else if (ctrl > 128U) {
			const uint32_t run = 257U - (uint32_t)ctrl;
			if ((si >= src_len) || (run > (dst_cap - di))) {
				return false;
			}
			const uint8_t val = src[si++];
			memset(&dst[di], val, run);
			di += run;
		}
	}
	*io_written = di;
	return true;
}

static void copy_ascii_clean(char *dst, size_t cap, const char *src)
{
	if ((dst == NULL) || (cap == 0U)) {
		return;
	}
	if (src == NULL) {
		dst[0] = '\0';
		return;
	}
	size_t out = 0U;
	for (size_t i = 0U; (src[i] != '\0') && ((out + 1U) < cap); ++i) {
		const unsigned char c = (unsigned char)src[i];
		dst[out++] = ((c >= 0x20U) && (c <= 0x7EU)) ? (char)c : ' ';
	}
	dst[out] = '\0';
}

void mouse_canvas_reset_all(void)
{
	memset(&staging_slot, 0, sizeof(staging_slot));
	memset(&active_slot, 0, sizeof(active_slot));
}

bool mouse_canvas_begin(uint32_t id, uint16_t width, uint16_t height, const char *pal_hex,
			size_t pal_hex_len, const char *title, const char *subtitle)
{
	if ((id == 0U) || (width != MOUSE_CANVAS_W) || (height != MOUSE_CANVAS_H) ||
	    (pal_hex == NULL) || (pal_hex_len != (MOUSE_CANVAS_PALETTE_COLORS * 4U))) {
		staging_slot.valid = false;
		return false;
	}

	mouse_color_t parsed_pal[MOUSE_CANVAS_PALETTE_COLORS];
	for (size_t i = 0U; i < MOUSE_CANVAS_PALETTE_COLORS; ++i) {
		const int h0 = hex_nibble(pal_hex[(i * 4U) + 0U]);
		const int h1 = hex_nibble(pal_hex[(i * 4U) + 1U]);
		const int h2 = hex_nibble(pal_hex[(i * 4U) + 2U]);
		const int h3 = hex_nibble(pal_hex[(i * 4U) + 3U]);
		if ((h0 < 0) || (h1 < 0) || (h2 < 0) || (h3 < 0)) {
			staging_slot.valid = false;
			return false;
		}
		parsed_pal[i] = (mouse_color_t)(((uint16_t)h0 << 12) | ((uint16_t)h1 << 8) |
						((uint16_t)h2 << 4) | (uint16_t)h3);
	}

	staging_slot.valid = true;
	staging_slot.id = id;
	staging_slot.written = 0U;
	memcpy(staging_slot.palette, parsed_pal, sizeof(parsed_pal));
	copy_ascii_clean(staging_slot.title, sizeof(staging_slot.title), title);
	copy_ascii_clean(staging_slot.subtitle, sizeof(staging_slot.subtitle), subtitle);
	memset(staging_slot.pixels, 0, sizeof(staging_slot.pixels));
	return true;
}

bool mouse_canvas_chunk_rle_b64(uint32_t id, uint32_t off, const char *b64, size_t b64_len)
{
	if (!staging_slot.valid || (id == 0U) || (id != staging_slot.id) ||
	    (off != staging_slot.written)) {
		if (staging_slot.valid && (id == staging_slot.id)) {
			staging_slot.valid = false;
		}
		return false;
	}

	size_t enc_len = 0U;
	if (!decode_base64(b64, b64_len, chunk_decode_buf, sizeof(chunk_decode_buf), &enc_len)) {
		staging_slot.valid = false;
		return false;
	}

	uint32_t next_written = staging_slot.written;
	if (!decode_packbits_append(chunk_decode_buf, enc_len, staging_slot.pixels,
				    MOUSE_CANVAS_BYTES, &next_written) ||
	    (next_written <= staging_slot.written)) {
		staging_slot.valid = false;
		return false;
	}
	staging_slot.written = next_written;
	return true;
}

bool mouse_canvas_commit(uint32_t id)
{
	if (!staging_slot.valid || (id == 0U) || (id != staging_slot.id) ||
	    (staging_slot.written != MOUSE_CANVAS_BYTES)) {
		if (staging_slot.valid && (id == staging_slot.id)) {
			staging_slot.valid = false;
		}
		return false;
	}

	active_slot = staging_slot;
	active_slot.valid = true;
	staging_slot.valid = false;
	return true;
}

void mouse_canvas_clear(void)
{
	mouse_canvas_reset_all();
}

void mouse_canvas_get_active(struct mouse_canvas_view *out)
{
	if (out == NULL) {
		return;
	}
	out->has_image = active_slot.valid;
	out->id = active_slot.valid ? active_slot.id : 0U;
	out->title = active_slot.title;
	out->subtitle = active_slot.subtitle;
	out->palette = active_slot.palette;
	out->pixels = active_slot.pixels;
}
