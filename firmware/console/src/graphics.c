/*
 * Zephyr ST7789V2 240x280 display + PWM backlight driver for Mouse Console.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "graphics.h"
#include "graphics_raster.h"

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/display.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>

#define CONSOLE_DISPLAY_NODE   DT_CHOSEN(zephyr_display)
#define CONSOLE_BACKLIGHT_NODE DT_NODELABEL(lcd_backlight)

#define DISPLAY_WIDTH  DT_PROP(CONSOLE_DISPLAY_NODE, width)
#define DISPLAY_HEIGHT DT_PROP(CONSOLE_DISPLAY_NODE, height)

BUILD_ASSERT(DISPLAY_WIDTH == MOUSE_GFX_WIDTH);
BUILD_ASSERT(DISPLAY_HEIGHT == MOUSE_GFX_HEIGHT);

static const struct device *const display = DEVICE_DT_GET(CONSOLE_DISPLAY_NODE);
static const struct pwm_dt_spec backlight = PWM_DT_SPEC_GET(CONSOLE_BACKLIGHT_NODE);
static bool gfx_ready;

int mouse_gfx_set_backlight(uint8_t percent)
{
	if (percent > 100U) {
		percent = 100U;
	}
	if (!pwm_is_ready_dt(&backlight)) {
		return -ENODEV;
	}
	const uint32_t pulse = (uint32_t)(((uint64_t)backlight.period * percent) / 100U);
	return pwm_set_pulse_dt(&backlight, pulse);
}

int mouse_gfx_init(void)
{
	gfx_ready = false;

	if (!pwm_is_ready_dt(&backlight)) {
		return -ENODEV;
	}
	int err = mouse_gfx_set_backlight(0U);
	if (err != 0) {
		return err;
	}

	if (!device_is_ready(display)) {
		return -ENODEV;
	}

	struct display_capabilities caps;
	display_get_capabilities(display, &caps);
	if ((caps.x_resolution != DISPLAY_WIDTH) || (caps.y_resolution != DISPLAY_HEIGHT)) {
		return -ENOTSUP;
	}

	err = display_set_pixel_format(display, PIXEL_FORMAT_RGB_565X);
	if (err != 0) {
		return err;
	}

	err = display_blanking_on(display);
	if (err != 0) {
		return err;
	}

	gfx_ready = true;
	return 0;
}

int mouse_gfx_enable_output(uint8_t backlight_pct)
{
	if (!gfx_ready) {
		return -EINVAL;
	}
	int err = display_blanking_off(display);
	if (err != 0) {
		return err;
	}
	return mouse_gfx_set_backlight(backlight_pct);
}

int mouse_gfx_present_full(void)
{
	if (!gfx_ready) {
		return -EINVAL;
	}
	const struct display_buffer_descriptor desc = {
		.buf_size = MOUSE_GFX_FRAMEBUFFER_BYTES,
		.width = DISPLAY_WIDTH,
		.height = DISPLAY_HEIGHT,
		.pitch = DISPLAY_WIDTH,
		.frame_incomplete = false,
	};
	return display_write(display, 0U, 0U, &desc, mouse_gfx_raster_pixels());
}
