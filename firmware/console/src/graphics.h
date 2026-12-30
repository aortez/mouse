/*
 * Mouse Console 240x280 RGB565X graphics interface.
 * Shared between the Zephyr RP2040 target and the native host simulator.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef MOUSE_CONSOLE_GRAPHICS_H_
#define MOUSE_CONSOLE_GRAPHICS_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MOUSE_GFX_WIDTH             240U
#define MOUSE_GFX_HEIGHT            280U
#define MOUSE_GFX_FRAMEBUFFER_BYTES (MOUSE_GFX_WIDTH * MOUSE_GFX_HEIGHT * 2U)

typedef uint16_t mouse_color_t;

static inline mouse_color_t mouse_rgb565(uint8_t r, uint8_t g, uint8_t b)
{
	return (mouse_color_t)((((uint16_t)r & 0xf8U) << 8) | (((uint16_t)g & 0xfcU) << 3) |
			       ((uint16_t)b >> 3));
}

static inline mouse_color_t mouse_blend_color(mouse_color_t bg, mouse_color_t fg, uint8_t alpha)
{
	if (alpha == 0U) {
		return bg;
	}
	if (alpha == 255U) {
		return fg;
	}
	const uint32_t inv = 255U - alpha;
	const uint32_t r = ((((bg >> 11) & 0x1fU) * inv) + (((fg >> 11) & 0x1fU) * alpha) + 127U) /
			   255U;
	const uint32_t g =
		((((bg >> 5) & 0x3fU) * inv) + (((fg >> 5) & 0x3fU) * alpha) + 127U) / 255U;
	const uint32_t b = (((bg & 0x1fU) * inv) + ((fg & 0x1fU) * alpha) + 127U) / 255U;
	return (mouse_color_t)((r << 11) | (g << 5) | b);
}

/* Display hardware lifecycle (Zephyr target only). */
int mouse_gfx_init(void);
int mouse_gfx_enable_output(uint8_t backlight_pct);
int mouse_gfx_set_backlight(uint8_t percent);
int mouse_gfx_present_full(void);

/* Portable 2D RGB565X framebuffer drawing primitives. */
void mouse_gfx_clear(mouse_color_t color);
void mouse_gfx_draw_pixel(int16_t x, int16_t y, mouse_color_t color);
void mouse_gfx_blend_pixel(int16_t x, int16_t y, mouse_color_t color, uint8_t alpha);
void mouse_gfx_fill_rect(int16_t x, int16_t y, uint16_t w, uint16_t h, mouse_color_t color);
void mouse_gfx_draw_rect(int16_t x, int16_t y, uint16_t w, uint16_t h, mouse_color_t color);
void mouse_gfx_fill_round_rect(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t radius,
			       mouse_color_t color);
void mouse_gfx_draw_round_rect(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t radius,
			       uint16_t thickness, mouse_color_t color);
void mouse_gfx_draw_line(int16_t x0, int16_t y0, int16_t x1, int16_t y1, mouse_color_t color);
void mouse_gfx_draw_thick_line(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t radius,
			       mouse_color_t color);
void mouse_gfx_fill_circle(int16_t cx, int16_t cy, uint16_t radius, mouse_color_t color);
void mouse_gfx_draw_circle_ring(int16_t cx, int16_t cy, uint16_t outer_r, uint16_t thickness,
				mouse_color_t color);
void mouse_gfx_fill_ellipse(int16_t cx, int16_t cy, uint16_t rx, uint16_t ry, mouse_color_t color);
void mouse_gfx_fill_triangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t x2, int16_t y2,
			     mouse_color_t color);

/* Readable 5x7 ASCII font helpers (supports A-Z, a-z, 0-9, punctuation). */
uint16_t mouse_gfx_text_width(const char *text, uint8_t scale);
void mouse_gfx_draw_text(int16_t x, int16_t y, const char *text, uint8_t scale,
			 mouse_color_t color);
void mouse_gfx_draw_text_centered(int16_t cx, int16_t y, const char *text, uint8_t scale,
				  mouse_color_t color);
void mouse_gfx_blit_indexed4_2x(int16_t dst_x, int16_t dst_y, uint16_t src_w, uint16_t src_h,
				const uint8_t *packed_4bit, const mouse_color_t palette[16]);

#endif /* MOUSE_CONSOLE_GRAPHICS_H_ */
