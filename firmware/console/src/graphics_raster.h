/*
 * Internal framebuffer access for Zephyr display presentation and host simulator export.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef MOUSE_CONSOLE_GRAPHICS_RASTER_H_
#define MOUSE_CONSOLE_GRAPHICS_RASTER_H_

#include <stddef.h>
#include <stdint.h>

#include "graphics.h"

uint16_t *mouse_gfx_raster_pixels(void);
const uint8_t *mouse_gfx_raster_bytes(void);
size_t mouse_gfx_raster_byte_count(void);
mouse_color_t mouse_gfx_raster_get_pixel(uint16_t x, uint16_t y);

#endif /* MOUSE_CONSOLE_GRAPHICS_RASTER_H_ */
