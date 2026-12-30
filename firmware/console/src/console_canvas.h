/*
 * Double-buffered 104x104 4-bit (16-color RGB565 palette) canvas store and
 * PackBits-RLE / base64 chunk decoder for the Mouse RP2040-Touch-LCD-1.69 console.
 *
 * Keeps large pixel buffers in static BSS rather than `struct mouse_console_state`
 * so atomic protocol parsing never blows the Zephyr main thread stack.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef MOUSE_CONSOLE_CANVAS_H_
#define MOUSE_CONSOLE_CANVAS_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "graphics.h"

#define MOUSE_CANVAS_W              104U
#define MOUSE_CANVAS_H              104U
#define MOUSE_CANVAS_PALETTE_COLORS 16U
#define MOUSE_CANVAS_BYTES          ((MOUSE_CANVAS_W * MOUSE_CANVAS_H) / 2U)
#define MOUSE_CANVAS_TITLE_MAX      24U
#define MOUSE_CANVAS_SUB_MAX        28U

struct mouse_canvas_view {
	bool has_image;
	uint32_t id;
	const char *title;
	const char *subtitle;
	const mouse_color_t *palette;
	const uint8_t *pixels;
};

/* Reset both staging and active canvas buffers (call on boot / UI init / clear). */
void mouse_canvas_reset_all(void);

/* Begin a new staged 104x104 16-color upload. Invalidates any previous staging state. */
bool mouse_canvas_begin(uint32_t id, uint16_t width, uint16_t height, const char *pal_hex,
			size_t pal_hex_len, const char *title, const char *subtitle);

/* Decode one base64 PackBits-RLE chunk into staging at exact sequential offset `off`. */
bool mouse_canvas_chunk_rle_b64(uint32_t id, uint32_t off, const char *b64, size_t b64_len);

/* Atomically publish staging -> active iff staging is valid, matches `id`, and is complete. */
bool mouse_canvas_commit(uint32_t id);

/* Clear active & staging canvas buffers. */
void mouse_canvas_clear(void);

/* Inspect currently committed active canvas for rendering/tests. */
void mouse_canvas_get_active(struct mouse_canvas_view *out);

#endif /* MOUSE_CONSOLE_CANVAS_H_ */
