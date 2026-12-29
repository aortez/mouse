/*
 * Mouse Console firmware entry point for Waveshare RP2040-Touch-LCD-1.69.
 * Drives ST7789V2 (240x280 RGB565X), CST816T capacitive touch, QMI8658 IMU,
 * GP2 PWM buzzer, and framed NDJSON communication over USB-CDC.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/dt-bindings/input/cst8xx-gesture-codes.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/retention/bootmode.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/sys/ring_buffer.h>

#include "console_proto.h"
#include "console_state.h"
#include "console_ui.h"
#include "graphics.h"
#include "piezo.h"
#include "qmi8658.h"

#define FRAME_PERIOD_MS       16U
#define IMU_TX_PERIOD_MS      200U
#define USB_RX_RING_BYTES     1024U
#define USB_LINE_MAX_BYTES    512U
#define BOOTLOADER_DELAY_MS   120U

static const struct gpio_dt_spec bat_pwr_latch =
	GPIO_DT_SPEC_GET(DT_NODELABEL(bat_pwr_latch), gpios);
static const struct device *const cdc_dev = DEVICE_DT_GET(DT_NODELABEL(board_cdc_acm_uart));
static const struct device *const touch_dev = DEVICE_DT_GET(DT_NODELABEL(touchscreen));

RING_BUF_DECLARE(usb_rx_ring, USB_RX_RING_BYTES);

enum input_msg_kind {
	MSG_TOUCH_DOWN = 1,
	MSG_TOUCH_MOVE = 2,
	MSG_TOUCH_UP = 3,
	MSG_PWR_KEY = 4,
	MSG_SWIPE_LEFT = 5,
	MSG_SWIPE_RIGHT = 6,
};

struct input_msg {
	uint8_t kind;
	int16_t x;
	int16_t y;
};

K_MSGQ_DEFINE(input_queue, sizeof(struct input_msg), 48U, 4U);

/* Pending touch accumulator updated solely by Zephyr's input workqueue thread. */
static int16_t pending_touch_x;
static int16_t pending_touch_y;
static bool touch_active;

static void input_event_cb(struct input_event *evt, void *user_data)
{
	ARG_UNUSED(user_data);

	if (evt->dev == touch_dev) {
		if (evt->type == INPUT_EV_ABS) {
			if (evt->code == INPUT_ABS_X) {
				pending_touch_x = (int16_t)evt->value;
			} else if (evt->code == INPUT_ABS_Y) {
				pending_touch_y = (int16_t)evt->value;
			}
		} else if ((evt->type == INPUT_EV_KEY) && (evt->code == INPUT_BTN_TOUCH)) {
			struct input_msg msg = {
				.x = pending_touch_x,
				.y = pending_touch_y,
			};
			if (evt->value != 0) {
				msg.kind = touch_active ? MSG_TOUCH_MOVE : MSG_TOUCH_DOWN;
				touch_active = true;
			} else {
				msg.kind = MSG_TOUCH_UP;
				touch_active = false;
			}
			(void)k_msgq_put(&input_queue, &msg, K_NO_WAIT);
		} else if (evt->type == INPUT_EV_DEVICE) {
			if (evt->code == CST8XX_GESTURE_CODE_SWIPE_LEFT) {
				struct input_msg msg = {.kind = MSG_SWIPE_LEFT};
				(void)k_msgq_put(&input_queue, &msg, K_NO_WAIT);
			} else if (evt->code == CST8XX_GESTURE_CODE_SWIPE_RIGHT) {
				struct input_msg msg = {.kind = MSG_SWIPE_RIGHT};
				(void)k_msgq_put(&input_queue, &msg, K_NO_WAIT);
			}
		}
		return;
	}

	if ((evt->type == INPUT_EV_KEY) && (evt->code == INPUT_KEY_POWER) && (evt->value != 0)) {
		struct input_msg msg = {.kind = MSG_PWR_KEY};
		(void)k_msgq_put(&input_queue, &msg, K_NO_WAIT);
	}
}

INPUT_CALLBACK_DEFINE(NULL, input_event_cb, NULL);

static void usb_uart_isr(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);

	while (uart_irq_update(dev) && uart_irq_rx_ready(dev)) {
		uint8_t chunk[64];
		const int len = uart_fifo_read(dev, chunk, sizeof(chunk));
		if (len <= 0) {
			break;
		}
		(void)ring_buf_put(&usb_rx_ring, chunk, (uint32_t)len);
	}
}

static bool usb_dtr_high(void)
{
	if (!device_is_ready(cdc_dev)) {
		return false;
	}
	uint32_t dtr = 0U;
	if (uart_line_ctrl_get(cdc_dev, UART_LINE_CTRL_DTR, &dtr) != 0) {
		return false;
	}
	return dtr != 0U;
}

static void usb_send_bytes(const char *data, size_t len)
{
	if ((data == NULL) || (len == 0U) || !usb_dtr_high()) {
		return;
	}
	for (size_t i = 0U; i < len; ++i) {
		uart_poll_out(cdc_dev, (unsigned char)data[i]);
	}
}

static void handle_ui_events(const struct mouse_ui_events *ev, const struct mouse_console_state *st,
			     uint32_t now_ms)
{
	char tx[160];

	if (ev->play_tone) {
		(void)mouse_piezo_play(ev->tone_hz, ev->tone_ms);
	}
	if (ev->action != MOUSE_ACT_NONE) {
		const size_t n = mouse_proto_fmt_action(tx, sizeof(tx), ev->action, ev->action_x,
							ev->action_y, now_ms);
		usb_send_bytes(tx, n);
	}
	if (ev->page_changed) {
		const size_t n = mouse_proto_fmt_page(tx, sizeof(tx), st->page, now_ms);
		usb_send_bytes(tx, n);
	}
}

static void enter_usb_bootloader(void)
{
	mouse_ui_render_bootloader();
	(void)mouse_gfx_present_full();
	(void)mouse_piezo_play(1568U, 70U);
	k_msleep(BOOTLOADER_DELAY_MS);
	(void)bootmode_set(BOOT_MODE_TYPE_BOOTLOADER);
	k_msleep(20U);
	sys_reboot(SYS_REBOOT_COLD);
}

static void drain_usb_rx(struct mouse_console_state *st, uint32_t now_ms, char *line_buf,
			 size_t *line_len, bool *line_overflow)
{
	uint8_t chunk[64];
	char tx[160];

	for (;;) {
		const uint32_t got = ring_buf_get(&usb_rx_ring, chunk, sizeof(chunk));
		if (got == 0U) {
			break;
		}
		for (uint32_t i = 0U; i < got; ++i) {
			const char ch = (char)chunk[i];
			if ((ch == '\n') || (ch == '\r')) {
				if ((*line_len > 0U) && !(*line_overflow)) {
					line_buf[*line_len] = '\0';
					struct mouse_proto_result res = {0};
					if (mouse_proto_apply_line(st, line_buf, now_ms, &res)) {
						if (res.has_backlight) {
							(void)mouse_gfx_set_backlight(
								res.backlight_pct);
						}
						if (res.has_beep) {
							(void)mouse_piezo_play(res.beep_hz,
									       res.beep_ms);
						}
						if (res.req_ping) {
							const size_t n = mouse_proto_fmt_pong(
								tx, sizeof(tx), st);
							usb_send_bytes(tx, n);
						}
						if (res.req_bootloader) {
							enter_usb_bootloader();
						}
					}
				}
				*line_len = 0U;
				*line_overflow = false;
			} else if (*line_len + 1U < USB_LINE_MAX_BYTES) {
				line_buf[(*line_len)++] = ch;
			} else {
				*line_overflow = true;
			}
		}
	}
}

int main(void)
{
	/* Assert ETA6098 power latch immediately so board stays alive on battery or USB. */
	if (gpio_is_ready_dt(&bat_pwr_latch)) {
		(void)gpio_pin_configure_dt(&bat_pwr_latch, GPIO_OUTPUT_ACTIVE);
	}

	struct mouse_console_state state;
	mouse_ui_init(&state);
	state.now_ms = (uint32_t)k_uptime_get();

	const bool gfx_ok = (mouse_gfx_init() == 0);
	if (gfx_ok) {
		mouse_ui_render(&state);
		(void)mouse_gfx_present_full();
		(void)mouse_gfx_enable_output(state.backlight_pct);
	}

	if (mouse_piezo_init() == 0) {
		(void)mouse_piezo_play(880U, 45U);
		k_msleep(55U);
		(void)mouse_piezo_play(1320U, 55U);
	}

	const bool imu_ok = (mouse_qmi8658_init() == 0);

	/* Keep CST816T awake (DisAutoSleep=1) so the start of quick swipes is never dropped. */
	const struct device *const i2c1 = DEVICE_DT_GET(DT_NODELABEL(i2c1));
	if (device_is_ready(i2c1)) {
		static const uint8_t dis_sleep[2] = {0xfeU, 0x01U};
		(void)i2c_write(i2c1, dis_sleep, sizeof(dis_sleep), 0x15U);
	}

	if (device_is_ready(cdc_dev)) {
		uart_irq_callback_set(cdc_dev, usb_uart_isr);
		uart_irq_rx_enable(cdc_dev);
	}

	char rx_line[USB_LINE_MAX_BYTES];
	size_t rx_len = 0U;
	bool rx_overflow = false;
	bool prev_dtr = false;
	uint32_t last_imu_tx_ms = 0U;

	for (;;) {
		const uint32_t now_ms = (uint32_t)k_uptime_get();
		state.now_ms = now_ms;

		/* Announce boot identity whenever a host opens the USB-CDC port. */
		const bool dtr = usb_dtr_high();
		if (dtr && !prev_dtr) {
			char boot_tx[160];
			const size_t n = mouse_proto_fmt_boot(boot_tx, sizeof(boot_tx), imu_ok,
							      mouse_qmi8658_addr());
			usb_send_bytes(boot_tx, n);
		}
		prev_dtr = dtr;

		/* Process incoming NDJSON host frames. */
		drain_usb_rx(&state, now_ms, rx_line, &rx_len, &rx_overflow);

		/* Drain queued touch & physical button events. */
		struct input_msg msg;
		while (k_msgq_get(&input_queue, &msg, K_NO_WAIT) == 0) {
			struct mouse_ui_events ev = {0};
			switch (msg.kind) {
			case MSG_TOUCH_DOWN:
				mouse_ui_touch_down(&state, msg.x, msg.y, now_ms, &ev);
				break;
			case MSG_TOUCH_MOVE:
				mouse_ui_touch_move(&state, msg.x, msg.y, now_ms, &ev);
				break;
			case MSG_TOUCH_UP:
				mouse_ui_touch_up(&state, now_ms, &ev);
				break;
			case MSG_PWR_KEY:
				mouse_ui_cycle_page(&state, 1, now_ms, &ev);
				break;
			case MSG_SWIPE_LEFT:
				mouse_ui_hardware_swipe(&state, 1, now_ms, &ev);
				break;
			case MSG_SWIPE_RIGHT:
				mouse_ui_hardware_swipe(&state, -1, now_ms, &ev);
				break;
			default:
				break;
			}
			handle_ui_events(&ev, &state, now_ms);
		}

		/* Poll QMI8658 6-axis IMU for local tilt/pickup reactions + throttled stream. */
		if (imu_ok) {
			struct mouse_imu_sample imu = {0};
			if ((mouse_qmi8658_read(&imu) == 0) && imu.valid) {
				struct mouse_ui_events imu_ev = {0};
				mouse_ui_apply_imu(&state, imu.ax_mg, imu.ay_mg, imu.az_mg,
						   imu.gx_ddps, imu.gy_ddps, imu.gz_ddps, now_ms,
						   &imu_ev);
				handle_ui_events(&imu_ev, &state, now_ms);

				if (dtr && ((uint32_t)(now_ms - last_imu_tx_ms) >= IMU_TX_PERIOD_MS)) {
					char imu_tx[144];
					const size_t n = mouse_proto_fmt_imu(imu_tx, sizeof(imu_tx),
									     &state, now_ms);
					usb_send_bytes(imu_tx, n);
					last_imu_tx_ms = now_ms;
				}
			}
		}

		/* Advance timers (2s power-off hold, 30s idle home). */
		struct mouse_ui_events tick_ev = {0};
		mouse_ui_tick(&state, now_ms, &tick_ev);
		handle_ui_events(&tick_ev, &state, now_ms);

		/* Render and push full frame over SPI1. */
		if (gfx_ok) {
			mouse_ui_render(&state);
			(void)mouse_gfx_present_full();
		}

		k_msleep(FRAME_PERIOD_MS);
	}
	return 0;
}
