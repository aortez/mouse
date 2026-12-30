/*
 * Portable 240x280 RGB565X (big-endian) 2D framebuffer rasterizer.
 * Zero OS dependencies: compiles identically on RP2040 Zephyr and host C simulator.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "graphics_raster.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

#include "portable_util.h"

union mouse_framebuffer_storage {
	uint16_t pixels[MOUSE_GFX_WIDTH * MOUSE_GFX_HEIGHT];
	uint32_t pairs[(MOUSE_GFX_WIDTH * MOUSE_GFX_HEIGHT) / 2U];
};

static union mouse_framebuffer_storage framebuffer __attribute__((aligned(4)));

_Static_assert(sizeof(framebuffer.pixels) == MOUSE_GFX_FRAMEBUFFER_BYTES,
	       "framebuffer size must match 240x280 RGB565");

static inline uint16_t to_be16(mouse_color_t c)
{
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
	return (uint16_t)((c >> 8) | (c << 8));
#else
	return c;
#endif
}

static inline mouse_color_t from_be16(uint16_t raw)
{
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
	return (mouse_color_t)((raw >> 8) | (raw << 8));
#else
	return raw;
#endif
}

uint16_t *mouse_gfx_raster_pixels(void)
{
	return framebuffer.pixels;
}

const uint8_t *mouse_gfx_raster_bytes(void)
{
	return (const uint8_t *)framebuffer.pixels;
}

size_t mouse_gfx_raster_byte_count(void)
{
	return sizeof(framebuffer.pixels);
}

mouse_color_t mouse_gfx_raster_get_pixel(uint16_t x, uint16_t y)
{
	if ((x >= MOUSE_GFX_WIDTH) || (y >= MOUSE_GFX_HEIGHT)) {
		return 0U;
	}
	return from_be16(framebuffer.pixels[((size_t)y * MOUSE_GFX_WIDTH) + x]);
}

void mouse_gfx_clear(mouse_color_t color)
{
	const uint16_t encoded = to_be16(color);
	const uint32_t packed = ((uint32_t)encoded << 16) | encoded;
	for (size_t i = 0U; i < MOUSE_ARRAY_SIZE(framebuffer.pairs); ++i) {
		framebuffer.pairs[i] = packed;
	}
}

void mouse_gfx_draw_pixel(int16_t x, int16_t y, mouse_color_t color)
{
	if ((x < 0) || (y < 0) || (x >= (int16_t)MOUSE_GFX_WIDTH) ||
	    (y >= (int16_t)MOUSE_GFX_HEIGHT)) {
		return;
	}
	framebuffer.pixels[((size_t)y * MOUSE_GFX_WIDTH) + (size_t)x] = to_be16(color);
}

void mouse_gfx_blend_pixel(int16_t x, int16_t y, mouse_color_t color, uint8_t alpha)
{
	if ((x < 0) || (y < 0) || (x >= (int16_t)MOUSE_GFX_WIDTH) ||
	    (y >= (int16_t)MOUSE_GFX_HEIGHT)) {
		return;
	}
	const size_t idx = ((size_t)y * MOUSE_GFX_WIDTH) + (size_t)x;
	const mouse_color_t bg = from_be16(framebuffer.pixels[idx]);
	framebuffer.pixels[idx] = to_be16(mouse_blend_color(bg, color, alpha));
}

static void draw_hline_span(int16_t x0, int16_t x1, int16_t y, uint16_t encoded)
{
	if ((y < 0) || (y >= (int16_t)MOUSE_GFX_HEIGHT)) {
		return;
	}
	if (x0 > x1) {
		const int16_t tmp = x0;
		x0 = x1;
		x1 = tmp;
	}
	if ((x1 < 0) || (x0 >= (int16_t)MOUSE_GFX_WIDTH)) {
		return;
	}
	if (x0 < 0) {
		x0 = 0;
	}
	if (x1 >= (int16_t)MOUSE_GFX_WIDTH) {
		x1 = (int16_t)MOUSE_GFX_WIDTH - 1;
	}
	uint16_t *row = &framebuffer.pixels[(size_t)y * MOUSE_GFX_WIDTH];
	for (int16_t x = x0; x <= x1; ++x) {
		row[x] = encoded;
	}
}

void mouse_gfx_fill_rect(int16_t x, int16_t y, uint16_t w, uint16_t h, mouse_color_t color)
{
	if ((w == 0U) || (h == 0U)) {
		return;
	}
	const int32_t x0 = MOUSE_MAX((int32_t)x, 0);
	const int32_t y0 = MOUSE_MAX((int32_t)y, 0);
	const int32_t x1 = MOUSE_MIN((int32_t)x + (int32_t)w, (int32_t)MOUSE_GFX_WIDTH);
	const int32_t y1 = MOUSE_MIN((int32_t)y + (int32_t)h, (int32_t)MOUSE_GFX_HEIGHT);
	if ((x0 >= x1) || (y0 >= y1)) {
		return;
	}
	const uint16_t encoded = to_be16(color);
	for (int32_t py = y0; py < y1; ++py) {
		uint16_t *row = &framebuffer.pixels[(size_t)py * MOUSE_GFX_WIDTH];
		for (int32_t px = x0; px < x1; ++px) {
			row[px] = encoded;
		}
	}
}

void mouse_gfx_draw_rect(int16_t x, int16_t y, uint16_t w, uint16_t h, mouse_color_t color)
{
	if ((w == 0U) || (h == 0U)) {
		return;
	}
	mouse_gfx_fill_rect(x, y, w, 1U, color);
	mouse_gfx_fill_rect(x, (int16_t)(y + (int16_t)h - 1), w, 1U, color);
	mouse_gfx_fill_rect(x, y, 1U, h, color);
	mouse_gfx_fill_rect((int16_t)(x + (int16_t)w - 1), y, 1U, h, color);
}

static int32_t round_rect_row_inset(int32_t ly, int32_t h, int32_t r)
{
	if (r <= 0) {
		return 0;
	}
	int32_t dy = 0;
	if (ly < r) {
		dy = r - 1 - ly;
	} else if (ly >= (h - r)) {
		dy = ly - (h - r);
	} else {
		return 0;
	}
	int32_t inset = 0;
	const int32_t r2 = r * r;
	while ((inset < r) && ((((r - 1 - inset) * (r - 1 - inset)) + (dy * dy)) > r2)) {
		++inset;
	}
	return inset;
}

void mouse_gfx_fill_round_rect(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t radius,
			       mouse_color_t color)
{
	if ((w == 0U) || (h == 0U)) {
		return;
	}
	const int32_t max_r = (int32_t)MOUSE_MIN(w, h) / 2;
	const int32_t r = MOUSE_MIN((int32_t)radius, max_r);
	const uint16_t encoded = to_be16(color);

	for (int32_t ly = 0; ly < (int32_t)h; ++ly) {
		const int32_t py = (int32_t)y + ly;
		if ((py < 0) || (py >= (int32_t)MOUSE_GFX_HEIGHT)) {
			continue;
		}
		const int32_t inset = round_rect_row_inset(ly, (int32_t)h, r);
		draw_hline_span((int16_t)(x + inset), (int16_t)(x + (int32_t)w - 1 - inset),
				(int16_t)py, encoded);
	}
}

void mouse_gfx_draw_round_rect(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t radius,
			       uint16_t thickness, mouse_color_t color)
{
	if ((w == 0U) || (h == 0U) || (thickness == 0U)) {
		return;
	}
	const int32_t t = (int32_t)thickness;
	const int32_t iw = (int32_t)w - (2 * t);
	const int32_t ih = (int32_t)h - (2 * t);
	if ((iw <= 0) || (ih <= 0)) {
		mouse_gfx_fill_round_rect(x, y, w, h, radius, color);
		return;
	}
	const int32_t r_out = MOUSE_MIN((int32_t)radius, (int32_t)MOUSE_MIN(w, h) / 2);
	const int32_t r_in = MOUSE_MAX(0, r_out - t);
	const uint16_t encoded = to_be16(color);

	for (int32_t ly = 0; ly < (int32_t)h; ++ly) {
		const int32_t py = (int32_t)y + ly;
		if ((py < 0) || (py >= (int32_t)MOUSE_GFX_HEIGHT)) {
			continue;
		}
		const int32_t out_inset = round_rect_row_inset(ly, (int32_t)h, r_out);
		const int32_t out_l = (int32_t)x + out_inset;
		const int32_t out_r = (int32_t)x + (int32_t)w - 1 - out_inset;
		if ((ly < t) || (ly >= ((int32_t)h - t))) {
			draw_hline_span((int16_t)out_l, (int16_t)out_r, (int16_t)py, encoded);
		} else {
			const int32_t in_inset = round_rect_row_inset(ly - t, ih, r_in);
			const int32_t in_l = (int32_t)x + t + in_inset;
			const int32_t in_r = (int32_t)x + (int32_t)w - 1 - t - in_inset;
			if (out_l < in_l) {
				draw_hline_span((int16_t)out_l, (int16_t)(in_l - 1), (int16_t)py,
						encoded);
			}
			if (in_r < out_r) {
				draw_hline_span((int16_t)(in_r + 1), (int16_t)out_r, (int16_t)py,
						encoded);
			}
		}
	}
}

void mouse_gfx_draw_line(int16_t x0, int16_t y0, int16_t x1, int16_t y1, mouse_color_t color)
{
	int32_t dx = abs((int32_t)x1 - (int32_t)x0);
	int32_t sx = (x0 < x1) ? 1 : -1;
	int32_t dy = -abs((int32_t)y1 - (int32_t)y0);
	int32_t sy = (y0 < y1) ? 1 : -1;
	int32_t err = dx + dy;

	for (;;) {
		mouse_gfx_draw_pixel(x0, y0, color);
		if ((x0 == x1) && (y0 == y1)) {
			break;
		}
		const int32_t e2 = 2 * err;
		if (e2 >= dy) {
			err += dy;
			x0 = (int16_t)(x0 + sx);
		}
		if (e2 <= dx) {
			err += dx;
			y0 = (int16_t)(y0 + sy);
		}
	}
}

void mouse_gfx_draw_thick_line(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t radius,
			       mouse_color_t color)
{
	if (radius <= 1U) {
		mouse_gfx_draw_line(x0, y0, x1, y1, color);
		return;
	}
	int32_t dx = abs((int32_t)x1 - (int32_t)x0);
	int32_t sx = (x0 < x1) ? 1 : -1;
	int32_t dy = -abs((int32_t)y1 - (int32_t)y0);
	int32_t sy = (y0 < y1) ? 1 : -1;
	int32_t err = dx + dy;

	for (;;) {
		mouse_gfx_fill_circle(x0, y0, radius, color);
		if ((x0 == x1) && (y0 == y1)) {
			break;
		}
		const int32_t e2 = 2 * err;
		if (e2 >= dy) {
			err += dy;
			x0 = (int16_t)(x0 + sx);
		}
		if (e2 <= dx) {
			err += dx;
			y0 = (int16_t)(y0 + sy);
		}
	}
}

void mouse_gfx_fill_circle(int16_t cx, int16_t cy, uint16_t radius, mouse_color_t color)
{
	const uint16_t encoded = to_be16(color);
	if (radius == 0U) {
		mouse_gfx_draw_pixel(cx, cy, color);
		return;
	}
	const int32_t r = (int32_t)radius;
	const int32_t r2 = r * r;
	for (int32_t dy = -r; dy <= r; ++dy) {
		const int32_t rem = r2 - (dy * dy);
		int32_t dx = 0;
		while (((dx + 1) * (dx + 1)) <= rem) {
			++dx;
		}
		draw_hline_span((int16_t)(cx - dx), (int16_t)(cx + dx), (int16_t)(cy + dy),
				encoded);
	}
}

void mouse_gfx_draw_circle_ring(int16_t cx, int16_t cy, uint16_t outer_r, uint16_t thickness,
				mouse_color_t color)
{
	if ((outer_r == 0U) || (thickness == 0U)) {
		return;
	}
	const int32_t ro = (int32_t)outer_r;
	const int32_t ri = MOUSE_MAX(0, ro - (int32_t)thickness);
	const int32_t ro2 = ro * ro;
	const int32_t ri2 = ri * ri;
	const uint16_t encoded = to_be16(color);

	const int32_t y0 = MOUSE_MAX((int32_t)cy - ro, 0);
	const int32_t y1 = MOUSE_MIN((int32_t)cy + ro, (int32_t)MOUSE_GFX_HEIGHT - 1);
	const int32_t x0 = MOUSE_MAX((int32_t)cx - ro, 0);
	const int32_t x1 = MOUSE_MIN((int32_t)cx + ro, (int32_t)MOUSE_GFX_WIDTH - 1);

	for (int32_t py = y0; py <= y1; ++py) {
		const int32_t dy = py - (int32_t)cy;
		const int32_t dy2 = dy * dy;
		uint16_t *row = &framebuffer.pixels[(size_t)py * MOUSE_GFX_WIDTH];
		for (int32_t px = x0; px <= x1; ++px) {
			const int32_t dx = px - (int32_t)cx;
			const int32_t d2 = (dx * dx) + dy2;
			if ((d2 <= ro2) && (d2 >= ri2)) {
				row[px] = encoded;
			}
		}
	}
}

void mouse_gfx_fill_ellipse(int16_t cx, int16_t cy, uint16_t rx, uint16_t ry, mouse_color_t color)
{
	if ((rx == 0U) || (ry == 0U)) {
		return;
	}
	const int64_t rx2 = (int64_t)rx * (int64_t)rx;
	const int64_t ry2 = (int64_t)ry * (int64_t)ry;
	const int64_t lim = rx2 * ry2;
	const uint16_t encoded = to_be16(color);

	const int32_t y0 = MOUSE_MAX((int32_t)cy - (int32_t)ry, 0);
	const int32_t y1 = MOUSE_MIN((int32_t)cy + (int32_t)ry, (int32_t)MOUSE_GFX_HEIGHT - 1);
	const int32_t x0 = MOUSE_MAX((int32_t)cx - (int32_t)rx, 0);
	const int32_t x1 = MOUSE_MIN((int32_t)cx + (int32_t)rx, (int32_t)MOUSE_GFX_WIDTH - 1);

	for (int32_t py = y0; py <= y1; ++py) {
		const int64_t dy = (int64_t)py - (int64_t)cy;
		const int64_t dy_term = dy * dy * rx2;
		uint16_t *row = &framebuffer.pixels[(size_t)py * MOUSE_GFX_WIDTH];
		for (int32_t px = x0; px <= x1; ++px) {
			const int64_t dx = (int64_t)px - (int64_t)cx;
			if (((dx * dx * ry2) + dy_term) <= lim) {
				row[px] = encoded;
			}
		}
	}
}

static int32_t edge_fn(int32_t ax, int32_t ay, int32_t bx, int32_t by, int32_t px, int32_t py)
{
	return ((px - ax) * (by - ay)) - ((py - ay) * (bx - ax));
}

void mouse_gfx_fill_triangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t x2, int16_t y2,
			     mouse_color_t color)
{
	const int32_t min_x = MOUSE_MAX(0, MOUSE_MIN(x0, MOUSE_MIN(x1, x2)));
	const int32_t max_x =
		MOUSE_MIN((int32_t)MOUSE_GFX_WIDTH - 1, MOUSE_MAX(x0, MOUSE_MAX(x1, x2)));
	const int32_t min_y = MOUSE_MAX(0, MOUSE_MIN(y0, MOUSE_MIN(y1, y2)));
	const int32_t max_y =
		MOUSE_MIN((int32_t)MOUSE_GFX_HEIGHT - 1, MOUSE_MAX(y0, MOUSE_MAX(y1, y2)));
	const int32_t area = edge_fn(x0, y0, x1, y1, x2, y2);
	if (area == 0) {
		return;
	}
	const uint16_t encoded = to_be16(color);
	for (int32_t py = min_y; py <= max_y; ++py) {
		uint16_t *row = &framebuffer.pixels[(size_t)py * MOUSE_GFX_WIDTH];
		for (int32_t px = min_x; px <= max_x; ++px) {
			const int32_t w0 = edge_fn(x1, y1, x2, y2, px, py);
			const int32_t w1 = edge_fn(x2, y2, x0, y0, px, py);
			const int32_t w2 = edge_fn(x0, y0, x1, y1, px, py);
			if (area > 0) {
				if ((w0 >= 0) && (w1 >= 0) && (w2 >= 0)) {
					row[px] = encoded;
				}
			} else {
				if ((w0 <= 0) && (w1 <= 0) && (w2 <= 0)) {
					row[px] = encoded;
				}
			}
		}
	}
}

/* Crisp 5x7 printable ASCII font (0x20..0x5F, lowercase folds to uppercase cleanly). */
static const uint8_t font5x7[64][7] = {
	{0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}, /* ' ' */
	{0x04, 0x04, 0x04, 0x04, 0x04, 0x00, 0x04}, /* '!' */
	{0x0a, 0x0a, 0x00, 0x00, 0x00, 0x00, 0x00}, /* '"' */
	{0x0a, 0x1f, 0x0a, 0x0a, 0x1f, 0x0a, 0x00}, /* '#' */
	{0x04, 0x0f, 0x14, 0x0e, 0x05, 0x1e, 0x04}, /* '$' */
	{0x19, 0x19, 0x02, 0x04, 0x08, 0x13, 0x13}, /* '%' */
	{0x0c, 0x12, 0x14, 0x08, 0x15, 0x12, 0x0d}, /* '&' */
	{0x04, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00}, /* ''' */
	{0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02}, /* '(' */
	{0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08}, /* ')' */
	{0x00, 0x04, 0x15, 0x0e, 0x15, 0x04, 0x00}, /* '*' */
	{0x00, 0x04, 0x04, 0x1f, 0x04, 0x04, 0x00}, /* '+' */
	{0x00, 0x00, 0x00, 0x00, 0x04, 0x04, 0x08}, /* ',' */
	{0x00, 0x00, 0x00, 0x1f, 0x00, 0x00, 0x00}, /* '-' */
	{0x00, 0x00, 0x00, 0x00, 0x00, 0x06, 0x06}, /* '.' */
	{0x01, 0x01, 0x02, 0x04, 0x08, 0x10, 0x10}, /* '/' */
	{0x0e, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0e}, /* '0' */
	{0x04, 0x0c, 0x04, 0x04, 0x04, 0x04, 0x0e}, /* '1' */
	{0x0e, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1f}, /* '2' */
	{0x1f, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0e}, /* '3' */
	{0x02, 0x06, 0x0a, 0x12, 0x1f, 0x02, 0x02}, /* '4' */
	{0x1f, 0x10, 0x1e, 0x01, 0x01, 0x11, 0x0e}, /* '5' */
	{0x06, 0x08, 0x10, 0x1e, 0x11, 0x11, 0x0e}, /* '6' */
	{0x1f, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08}, /* '7' */
	{0x0e, 0x11, 0x11, 0x0e, 0x11, 0x11, 0x0e}, /* '8' */
	{0x0e, 0x11, 0x11, 0x0f, 0x01, 0x02, 0x0c}, /* '9' */
	{0x00, 0x06, 0x06, 0x00, 0x06, 0x06, 0x00}, /* ':' */
	{0x00, 0x06, 0x06, 0x00, 0x06, 0x06, 0x08}, /* ';' */
	{0x02, 0x04, 0x08, 0x10, 0x08, 0x04, 0x02}, /* '<' */
	{0x00, 0x00, 0x1f, 0x00, 0x1f, 0x00, 0x00}, /* '=' */
	{0x08, 0x04, 0x02, 0x01, 0x02, 0x04, 0x08}, /* '>' */
	{0x0e, 0x11, 0x01, 0x02, 0x04, 0x00, 0x04}, /* '?' */
	{0x0e, 0x11, 0x17, 0x15, 0x17, 0x10, 0x0e}, /* '@' */
	{0x0e, 0x11, 0x11, 0x1f, 0x11, 0x11, 0x11}, /* 'A' */
	{0x1e, 0x11, 0x11, 0x1e, 0x11, 0x11, 0x1e}, /* 'B' */
	{0x0e, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0e}, /* 'C' */
	{0x1c, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1c}, /* 'D' */
	{0x1f, 0x10, 0x10, 0x1e, 0x10, 0x10, 0x1f}, /* 'E' */
	{0x1f, 0x10, 0x10, 0x1e, 0x10, 0x10, 0x10}, /* 'F' */
	{0x0e, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0f}, /* 'G' */
	{0x11, 0x11, 0x11, 0x1f, 0x11, 0x11, 0x11}, /* 'H' */
	{0x0e, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0e}, /* 'I' */
	{0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0c}, /* 'J' */
	{0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11}, /* 'K' */
	{0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1f}, /* 'L' */
	{0x11, 0x1b, 0x15, 0x15, 0x11, 0x11, 0x11}, /* 'M' */
	{0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11}, /* 'N' */
	{0x0e, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0e}, /* 'O' */
	{0x1e, 0x11, 0x11, 0x1e, 0x10, 0x10, 0x10}, /* 'P' */
	{0x0e, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0d}, /* 'Q' */
	{0x1e, 0x11, 0x11, 0x1e, 0x14, 0x12, 0x11}, /* 'R' */
	{0x0e, 0x11, 0x10, 0x0e, 0x01, 0x11, 0x0e}, /* 'S' */
	{0x1f, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04}, /* 'T' */
	{0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0e}, /* 'U' */
	{0x11, 0x11, 0x11, 0x11, 0x0a, 0x0a, 0x04}, /* 'V' */
	{0x11, 0x11, 0x11, 0x15, 0x15, 0x1b, 0x11}, /* 'W' */
	{0x11, 0x11, 0x0a, 0x04, 0x0a, 0x11, 0x11}, /* 'X' */
	{0x11, 0x11, 0x0a, 0x04, 0x04, 0x04, 0x04}, /* 'Y' */
	{0x1f, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1f}, /* 'Z' */
	{0x0e, 0x08, 0x08, 0x08, 0x08, 0x08, 0x0e}, /* '[' */
	{0x10, 0x10, 0x08, 0x04, 0x02, 0x01, 0x01}, /* '\' */
	{0x0e, 0x02, 0x02, 0x02, 0x02, 0x02, 0x0e}, /* ']' */
	{0x04, 0x0a, 0x11, 0x00, 0x00, 0x00, 0x00}, /* '^' */
	{0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1f}, /* '_' */
};

static const uint8_t *lookup_glyph(char ch)
{
	unsigned char c = (unsigned char)ch;
	if ((c >= 'a') && (c <= 'z')) {
		c = (unsigned char)(c - ('a' - 'A'));
	}
	if ((c >= 0x20U) && (c <= 0x5fU)) {
		return font5x7[c - 0x20U];
	}
	return font5x7['?' - 0x20U];
}

uint16_t mouse_gfx_text_width(const char *text, uint8_t scale)
{
	if ((text == NULL) || (*text == '\0') || (scale == 0U)) {
		return 0U;
	}
	size_t n = 0U;
	while (text[n] != '\0') {
		++n;
	}
	return (uint16_t)(((n * 6U) - 1U) * scale);
}

void mouse_gfx_draw_text(int16_t x, int16_t y, const char *text, uint8_t scale,
			 mouse_color_t color)
{
	if ((text == NULL) || (scale == 0U)) {
		return;
	}
	int16_t cursor = x;
	for (const char *p = text; *p != '\0'; ++p) {
		const uint8_t *glyph = lookup_glyph(*p);
		for (uint8_t row = 0U; row < 7U; ++row) {
			const uint8_t bits = glyph[row];
			for (uint8_t col = 0U; col < 5U; ++col) {
				if ((bits & (1U << (4U - col))) != 0U) {
					mouse_gfx_fill_rect((int16_t)(cursor + (col * scale)),
							    (int16_t)(y + (row * scale)), scale,
							    scale, color);
				}
			}
		}
		cursor = (int16_t)(cursor + (6 * scale));
	}
}

void mouse_gfx_draw_text_centered(int16_t cx, int16_t y, const char *text, uint8_t scale,
				  mouse_color_t color)
{
	const uint16_t w = mouse_gfx_text_width(text, scale);
	mouse_gfx_draw_text((int16_t)(cx - (int16_t)(w / 2U)), y, text, scale, color);
}

void mouse_gfx_blit_indexed4_2x(int16_t dst_x, int16_t dst_y, uint16_t src_w, uint16_t src_h,
				const uint8_t *packed_4bit, const mouse_color_t palette[16])
{
	if ((packed_4bit == NULL) || (palette == NULL) || (src_w == 0U) || (src_h == 0U) ||
	    ((src_w & 1U) != 0U)) {
		return;
	}

	uint16_t pal_be[16];
	uint32_t pal_pair[16];
	for (size_t i = 0U; i < 16U; ++i) {
		pal_be[i] = to_be16(palette[i]);
		pal_pair[i] = ((uint32_t)pal_be[i] << 16) | (uint32_t)pal_be[i];
	}

	const bool aligned_fast =
		(dst_x >= 0) && (dst_y >= 0) && ((dst_x & 1) == 0) &&
		(((int32_t)dst_x + ((int32_t)src_w * 2)) <= (int32_t)MOUSE_GFX_WIDTH) &&
		(((int32_t)dst_y + ((int32_t)src_h * 2)) <= (int32_t)MOUSE_GFX_HEIGHT);

	const size_t row_bytes = src_w / 2U;
	if (aligned_fast) {
		const size_t pair_stride = MOUSE_GFX_WIDTH / 2U;
		const size_t pair_x0 = (size_t)dst_x / 2U;
		for (uint16_t sy = 0U; sy < src_h; ++sy) {
			const uint8_t *src = &packed_4bit[(size_t)sy * row_bytes];
			const size_t dy0 = (size_t)dst_y + ((size_t)sy * 2U);
			uint32_t *out0 = &framebuffer.pairs[(dy0 * pair_stride) + pair_x0];
			uint32_t *out1 = &framebuffer.pairs[((dy0 + 1U) * pair_stride) + pair_x0];
			for (size_t bx = 0U; bx < row_bytes; ++bx) {
				const uint8_t byte = src[bx];
				const uint32_t p0 = pal_pair[(byte >> 4) & 0x0FU];
				const uint32_t p1 = pal_pair[byte & 0x0FU];
				out0[(bx * 2U) + 0U] = p0;
				out0[(bx * 2U) + 1U] = p1;
				out1[(bx * 2U) + 0U] = p0;
				out1[(bx * 2U) + 1U] = p1;
			}
		}
		return;
	}

	for (uint16_t sy = 0U; sy < src_h; ++sy) {
		const uint8_t *src = &packed_4bit[(size_t)sy * row_bytes];
		const int16_t py = (int16_t)(dst_y + (int16_t)(sy * 2U));
		for (size_t bx = 0U; bx < row_bytes; ++bx) {
			const uint8_t byte = src[bx];
			const int16_t px0 = (int16_t)(dst_x + (int16_t)(bx * 4U));
			mouse_gfx_fill_rect(px0, py, 2U, 2U, palette[(byte >> 4) & 0x0FU]);
			mouse_gfx_fill_rect((int16_t)(px0 + 2), py, 2U, 2U,
					    palette[byte & 0x0FU]);
		}
	}
}
