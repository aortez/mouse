/*
 * Mouse Console firmware entry point for Waveshare RP2040-Touch-LCD-1.69.
 * Drives ST7789V2 (240x280 RGB565X over SPI1 DMA), CST816T capacitive touch,
 * 250 Hz QMI8658 fixed-point attitude/vibration/bump thread, GP2 dual-mode piezo synth,
 * and frame-safe prioritized NDJSON over USB-CDC.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/dt-bindings/input/cst8xx-gesture-codes.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/retention/bootmode.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/sys/ring_buffer.h>

#include "console_link.h"
#include "console_proto.h"
#include "console_state.h"
#include "console_ui.h"
#include "graphics.h"
#include "i2c1_recover.h"
#include "imu_filter.h"
#include "piezo.h"
#include "qmi8658.h"

#define FRAME_PERIOD_MS       16U
#define IMU_PERIOD_MS         4U    /* 250 Hz QMI8658 DSP sampling */
#define IMU_TX_PERIOD_MS      200U  /* 5 Hz enriched IMU telemetry stream */
#define IMU_RETRY_BACKOFF_MS  2000U
#define IMU_RECOVER_MIN_MS    500U
#define IMU_REINIT_STALE_MS   1500U
#define IMU_THREAD_STACK_SIZE 1536U
#define USB_RX_RING_BYTES     12288U
#define BOOTLOADER_DELAY_MS   120U

static const struct gpio_dt_spec bat_pwr_latch =
	GPIO_DT_SPEC_GET(DT_NODELABEL(bat_pwr_latch), gpios);
static const struct device *const cdc_dev = DEVICE_DT_GET(DT_NODELABEL(board_cdc_acm_uart));
static const struct device *const touch_dev = DEVICE_DT_GET(DT_NODELABEL(touchscreen));

/* --- Dedicated 250 Hz QMI8658 DSP worker thread --- */

struct imu_queued_ev {
	struct mouse_imu_events ev;
	uint32_t ms;
};

K_THREAD_STACK_DEFINE(imu_thread_stack, IMU_THREAD_STACK_SIZE);
static struct k_thread imu_thread_data;
K_MUTEX_DEFINE(imu_mutex);
static struct mouse_imu_filter imu_filter;
static atomic_t imu_hw_ready = ATOMIC_INIT(0);
static atomic_t touch_event_count = ATOMIC_INIT(0);
K_MSGQ_DEFINE(imu_event_queue, sizeof(struct imu_queued_ev), 8U, 4U);

static void imu_thread_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	bool ok = (atomic_get(&imu_hw_ready) != 0);
	int64_t next_tick_ms = k_uptime_get() + IMU_PERIOD_MS;
	uint32_t prev_ms = (uint32_t)k_uptime_get();
	uint32_t last_ok_ms = prev_ms;
	uint32_t last_rec_ms = 0U;
	uint32_t next_retry_ms = prev_ms + IMU_RETRY_BACKOFF_MS;
	uint8_t consec_err = 0U;

	for (;;) {
		const uint32_t now_ms = (uint32_t)k_uptime_get();
		mouse_i2c1_service_touch_reinit();
		if ((last_rec_ms != 0U) &&
		    ((uint32_t)(now_ms - last_rec_ms) >= IMU_RECOVER_MIN_MS)) {
			last_rec_ms = 0U;
		}

		if (!ok) {
			if ((int32_t)(now_ms - next_retry_ms) >= 0) {
				(void)mouse_i2c1_recover(true);
				const uint32_t rec_now = (uint32_t)k_uptime_get();
				last_rec_ms = (rec_now == 0U) ? 1U : rec_now;
				ok = (mouse_qmi8658_init() == 0);
				atomic_set(&imu_hw_ready, ok ? 1 : 0);
				next_retry_ms = rec_now + IMU_RETRY_BACKOFF_MS;
				if (ok) {
					(void)k_mutex_lock(&imu_mutex, K_FOREVER);
					mouse_imu_filter_reset_session(&imu_filter);
					(void)k_mutex_unlock(&imu_mutex);
					last_ok_ms = rec_now;
					prev_ms = rec_now;
					consec_err = 0U;
					next_tick_ms = k_uptime_get() + IMU_PERIOD_MS;
				}
			}
			k_msleep(20U);
			continue;
		}

		/* Yield briefly if CST816T TP_INT is asserted right now to avoid bus collision. */
		if (mouse_i2c1_touch_irq_active()) {
			k_msleep(1U);
		}

		struct mouse_imu_sample sample = {0};
		const int rerr = mouse_qmi8658_read(&sample);
		if ((rerr == 0) && sample.valid) {
			mouse_i2c1_note_qmi_ok();
			consec_err = 0U;
			const uint32_t sample_ms = (uint32_t)k_uptime_get();
			uint32_t dt = (uint32_t)(sample_ms - prev_ms);
			if (dt == 0U) {
				dt = IMU_PERIOD_MS;
			} else if (dt > 50U) {
				dt = 50U;
			}
			prev_ms = sample_ms;
			last_ok_ms = sample_ms;

			struct mouse_imu_events ev = {0};
			(void)k_mutex_lock(&imu_mutex, K_FOREVER);
			mouse_imu_filter_update(&imu_filter, sample.ax_mg, sample.ay_mg,
						sample.az_mg, sample.gx_ddps, sample.gy_ddps,
						sample.gz_ddps, (uint16_t)dt, sample_ms, &ev);
			(void)k_mutex_unlock(&imu_mutex);

			if (ev.bump_detected || ev.lift_detected) {
				const struct imu_queued_ev qev = {.ev = ev, .ms = sample_ms};
				(void)k_msgq_put(&imu_event_queue, &qev, K_NO_WAIT);
			}
		} else {
			mouse_i2c1_note_qmi_err(rerr);
			if (consec_err < 255U) {
				consec_err++;
			}
			const bool bus_wedged = (rerr == -EBUSY) || (rerr == -ETIMEDOUT) ||
						(rerr == -ETIME) || (consec_err >= 3U);
			if (bus_wedged && (last_rec_ms == 0U)) {
				/* Only pulse TP_RST automatically if SDA remains stuck low. */
				(void)mouse_i2c1_recover(false);
				const uint32_t rec_now = (uint32_t)k_uptime_get();
				last_rec_ms = (rec_now == 0U) ? 1U : rec_now;
				consec_err = 0U;
				if (mouse_qmi8658_init() == 0) {
					(void)k_mutex_lock(&imu_mutex, K_FOREVER);
					mouse_imu_filter_reset_session(&imu_filter);
					(void)k_mutex_unlock(&imu_mutex);
					last_ok_ms = rec_now;
					prev_ms = rec_now;
					next_tick_ms = k_uptime_get() + IMU_PERIOD_MS;
				}
			} else if ((uint32_t)(now_ms - last_ok_ms) >= IMU_REINIT_STALE_MS) {
				ok = false;
				atomic_set(&imu_hw_ready, 0);
				(void)k_mutex_lock(&imu_mutex, K_FOREVER);
				mouse_imu_filter_reset_session(&imu_filter);
				(void)k_mutex_unlock(&imu_mutex);
				next_retry_ms = now_ms + IMU_RETRY_BACKOFF_MS;
			}
		}

		const int64_t cur_ms = k_uptime_get();
		if (next_tick_ms <= cur_ms) {
			next_tick_ms = cur_ms + IMU_PERIOD_MS;
		}
		k_sleep(K_TIMEOUT_ABS_MS(next_tick_ms));
		next_tick_ms += IMU_PERIOD_MS;
	}
}

/* --- Input queue (discrete transitions) + coalesced move slot --- */

enum input_msg_kind {
	MSG_TOUCH_DOWN = 1,
	MSG_TOUCH_UP = 2,
	MSG_PWR_KEY = 3,
	MSG_SWIPE_LEFT = 4,
	MSG_SWIPE_RIGHT = 5,
};

struct input_msg {
	uint8_t kind;
	int16_t x;
	int16_t y;
};

/* Only discrete transitions enter input_queue; continuous drags coalesce below. */
K_MSGQ_DEFINE(input_queue, sizeof(struct input_msg), 32U, 4U);

static struct k_spinlock input_move_lock;
static bool coalesced_move_pending;
static int16_t coalesced_move_x;
static int16_t coalesced_move_y;
static atomic_t input_overflow_flag = ATOMIC_INIT(0);

/* Pending touch accumulator updated solely by Zephyr's input workqueue thread. */
static int16_t pending_touch_x;
static int16_t pending_touch_y;
static bool touch_active;

static void enqueue_discrete_input(const struct input_msg *msg)
{
	if (k_msgq_put(&input_queue, msg, K_NO_WAIT) != 0) {
		/* Treat any dropped discrete event as gesture loss and cancel active touch. */
		atomic_set(&input_overflow_flag, 1);
		touch_active = false;
	}
}

static void input_event_cb(struct input_event *evt, void *user_data)
{
	ARG_UNUSED(user_data);

	if (evt->dev == touch_dev) {
		atomic_inc(&touch_event_count);
		if (evt->type == INPUT_EV_ABS) {
			if (evt->code == INPUT_ABS_X) {
				pending_touch_x = (int16_t)evt->value;
			} else if (evt->code == INPUT_ABS_Y) {
				pending_touch_y = (int16_t)evt->value;
			}
		} else if ((evt->type == INPUT_EV_KEY) && (evt->code == INPUT_BTN_TOUCH)) {
			if (evt->value != 0) {
				if (!touch_active) {
					struct input_msg msg = {
						.kind = MSG_TOUCH_DOWN,
						.x = pending_touch_x,
						.y = pending_touch_y,
					};
					if (k_msgq_put(&input_queue, &msg, K_NO_WAIT) == 0) {
						touch_active = true;
					} else {
						atomic_set(&input_overflow_flag, 1);
					}
				} else {
					/* Coalesce moves so drag traffic can never starve UP. */
					k_spinlock_key_t key = k_spin_lock(&input_move_lock);
					coalesced_move_x = pending_touch_x;
					coalesced_move_y = pending_touch_y;
					coalesced_move_pending = true;
					k_spin_unlock(&input_move_lock, key);
				}
			} else {
				struct input_msg msg = {
					.kind = MSG_TOUCH_UP,
					.x = pending_touch_x,
					.y = pending_touch_y,
				};
				touch_active = false;
				enqueue_discrete_input(&msg);
			}
		} else if (evt->type == INPUT_EV_DEVICE) {
			if (evt->code == CST8XX_GESTURE_CODE_SWIPE_LEFT) {
				struct input_msg msg = {.kind = MSG_SWIPE_LEFT};
				enqueue_discrete_input(&msg);
			} else if (evt->code == CST8XX_GESTURE_CODE_SWIPE_RIGHT) {
				struct input_msg msg = {.kind = MSG_SWIPE_RIGHT};
				enqueue_discrete_input(&msg);
			}
		}
		return;
	}

	if ((evt->type == INPUT_EV_KEY) && (evt->code == INPUT_KEY_POWER) && (evt->value != 0)) {
		struct input_msg msg = {.kind = MSG_PWR_KEY};
		enqueue_discrete_input(&msg);
	}
}

INPUT_CALLBACK_DEFINE(NULL, input_event_cb, NULL);

/* --- USB-CDC interrupt-driven RX ring + prioritized TX framer --- */

RING_BUF_DECLARE(usb_rx_ring, USB_RX_RING_BYTES);
static struct k_spinlock usb_rx_lock;
static atomic_t usb_rx_overflow_flag = ATOMIC_INIT(0);

static struct k_spinlock usb_tx_lock;
static struct mouse_tx_queue usb_tx_queue;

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

static void usb_uart_isr(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);

	while (uart_irq_update(dev) && uart_irq_is_pending(dev)) {
		if (uart_irq_rx_ready(dev)) {
			uint8_t chunk[64];
			const int len = uart_fifo_read(dev, chunk, sizeof(chunk));
			if (len > 0) {
				k_spinlock_key_t key = k_spin_lock(&usb_rx_lock);
				const uint32_t put =
					ring_buf_put(&usb_rx_ring, chunk, (uint32_t)len);
				k_spin_unlock(&usb_rx_lock, key);
				if (put < (uint32_t)len) {
					atomic_set(&usb_rx_overflow_flag, 1);
				}
			}
		}

		if (uart_irq_tx_ready(dev)) {
			k_spinlock_key_t key = k_spin_lock(&usb_tx_lock);
			const uint8_t *ptr = NULL;
			size_t rem = 0U;
			if (!mouse_tx_queue_peek(&usb_tx_queue, &ptr, &rem)) {
				k_spin_unlock(&usb_tx_lock, key);
				uart_irq_tx_disable(dev);
				continue;
			}
			const int sent = uart_fifo_fill(dev, ptr, (int)rem);
			if (sent > 0) {
				mouse_tx_queue_advance(&usb_tx_queue, (size_t)sent);
			}
			const bool still_pending = mouse_tx_queue_has_pending(&usb_tx_queue);
			k_spin_unlock(&usb_tx_lock, key);

			if (!still_pending) {
				uart_irq_tx_disable(dev);
			} else if (sent <= 0) {
				/* TX FIFO currently full; wait for next TX-ready callback. */
				break;
			}
		}
	}
}

static bool usb_enqueue_frame(enum mouse_tx_prio prio, const char *data, size_t len)
{
	if ((data == NULL) || (len == 0U) || !usb_dtr_high()) {
		return false;
	}
	k_spinlock_key_t key = k_spin_lock(&usb_tx_lock);
	const bool ok = mouse_tx_queue_enqueue(&usb_tx_queue, prio, data, len);
	k_spin_unlock(&usb_tx_lock, key);
	if (ok) {
		uart_irq_tx_enable(cdc_dev);
	}
	return ok;
}

static void usb_clear_tx_queue(void)
{
	if (device_is_ready(cdc_dev)) {
		uart_irq_tx_disable(cdc_dev);
	}
	k_spinlock_key_t key = k_spin_lock(&usb_tx_lock);
	mouse_tx_queue_clear(&usb_tx_queue);
	k_spin_unlock(&usb_tx_lock, key);
}

static void play_ui_audio(const struct mouse_ui_events *ev, const struct mouse_console_state *st)
{
	if ((ev->action == MOUSE_ACT_PET) && (st->page == MOUSE_PAGE_THOUGHT) &&
	    (st->thought[0] != '\0')) {
		(void)mouse_piezo_speak(st->thought);
	} else if (ev->voice != MOUSE_VOICE_NONE) {
		(void)mouse_piezo_play_voice(ev->voice);
	} else if (ev->play_tone && (ev->tone_hz > 0U) && (ev->tone_ms > 0U)) {
		(void)mouse_piezo_play(ev->tone_hz, ev->tone_ms);
	}
}

static void handle_ui_events(const struct mouse_ui_events *ev, struct mouse_console_state *st,
			     uint32_t now_ms)
{
	char tx[MOUSE_LINK_TX_FRAME_MAX];

	play_ui_audio(ev, st);
	if (ev->action != MOUSE_ACT_NONE) {
		const size_t n = mouse_proto_fmt_action(tx, sizeof(tx), ev->action, ev->action_x,
							ev->action_y, now_ms);
		const bool queued = usb_enqueue_frame(MOUSE_TX_PRIO_HIGH, tx, n);
		struct mouse_ui_events tx_ev = {0};
		mouse_ui_report_tx_result(st, ev->action, queued, now_ms, &tx_ev);
		play_ui_audio(&tx_ev, st);
	}
	if (ev->page_changed) {
		const size_t n = mouse_proto_fmt_page(tx, sizeof(tx), st->page, now_ms);
		(void)usb_enqueue_frame(MOUSE_TX_PRIO_HIGH, tx, n);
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

static void drain_usb_rx(struct mouse_console_state *st, uint32_t now_ms,
			 struct mouse_rx_framer *rx)
{
	uint8_t chunk[64];
	char line[MOUSE_LINK_RX_LINE_MAX];
	char tx[MOUSE_LINK_TX_FRAME_MAX];

	/* If ISR ring overflowed, flush contaminated bytes and resync on next clean newline. */
	if (atomic_cas(&usb_rx_overflow_flag, 1, 0)) {
		k_spinlock_key_t key = k_spin_lock(&usb_rx_lock);
		ring_buf_reset(&usb_rx_ring);
		k_spin_unlock(&usb_rx_lock, key);
		mouse_rx_framer_mark_drop(rx);
	}

	for (;;) {
		k_spinlock_key_t key = k_spin_lock(&usb_rx_lock);
		const uint32_t got = ring_buf_get(&usb_rx_ring, chunk, sizeof(chunk));
		k_spin_unlock(&usb_rx_lock, key);
		if (got == 0U) {
			break;
		}
		for (uint32_t i = 0U; i < got; ++i) {
			size_t line_len = 0U;
			if (!mouse_rx_framer_feed(rx, chunk[i], line, sizeof(line), &line_len)) {
				continue;
			}
			struct mouse_proto_result res = {0};
			if (mouse_proto_apply_bytes(st, line, line_len, now_ms, &res)) {
				if (res.has_backlight) {
					(void)mouse_gfx_set_backlight(res.backlight_pct);
				}
				if (res.has_volume) {
					mouse_piezo_set_volume(res.volume_pct);
				}
				if (res.has_song) {
					(void)mouse_piezo_play_song(res.song);
				} else if (res.has_speak) {
					(void)mouse_piezo_speak(res.speak);
				} else if (res.has_voice) {
					(void)mouse_piezo_play_voice(res.voice);
				} else if (res.has_chirp) {
					(void)mouse_piezo_play_chirp(&res.chirp);
				} else if (res.has_beep) {
					(void)mouse_piezo_play(res.beep_hz, res.beep_ms);
				}
				if (res.req_ping) {
					st->audio_cpu_pct10 = mouse_piezo_audio_cpu_pct10();
					const size_t n = mouse_proto_fmt_pong(tx, sizeof(tx), st);
					(void)usb_enqueue_frame(MOUSE_TX_PRIO_LOW, tx, n);
				}
				if (res.has_canvas_chunk_ack) {
					const int n = snprintf(
						tx, sizeof(tx),
						"{\"ev\":\"canvas_ack\",\"id\":%lu,\"off\":%lu,"
						"\"ok\":%s,\"ms\":%lu}\n",
						(unsigned long)res.canvas_ack_id,
						(unsigned long)res.canvas_ack_off,
						res.canvas_ack_ok ? "true" : "false",
						(unsigned long)now_ms);
					if ((n > 0) && ((size_t)n < sizeof(tx))) {
						(void)usb_enqueue_frame(MOUSE_TX_PRIO_MED, tx,
									(size_t)n);
					}
				}
				if (res.has_canvas_ack) {
					const int n = snprintf(
						tx, sizeof(tx),
						"{\"ev\":\"canvas\",\"id\":%lu,\"ok\":%s,"
						"\"page\":\"%s\",\"ms\":%lu}\n",
						(unsigned long)res.canvas_ack_id,
						res.canvas_ack_ok ? "true" : "false",
						mouse_page_name(res.canvas_ack_page),
						(unsigned long)now_ms);
					if ((n > 0) && ((size_t)n < sizeof(tx))) {
						(void)usb_enqueue_frame(MOUSE_TX_PRIO_MED, tx,
									(size_t)n);
					}
				}
				if (res.req_diag) {
					struct mouse_i2c1_diag dg;
					mouse_i2c1_get_diag(&dg);
					const int n = snprintf(
						tx, sizeof(tx),
						"{\"ev\":\"diag\",\"ok\":%lu,\"err\":%lu,"
						"\"last\":%ld,\"rec\":%lu,\"st\":%lu,\"en\":%lu,"
						"\"rst\":%lu,\"abrt\":%lu,\"sda\":%u,\"scl\":%u,"
						"\"tch\":%lu}\n",
						(unsigned long)dg.qmi_ok,
						(unsigned long)dg.qmi_err, (long)dg.last_err,
						(unsigned long)dg.recoveries,
						(unsigned long)dg.i2c_stat,
						(unsigned long)dg.i2c_en,
						(unsigned long)dg.last_rec_stat,
						(unsigned long)dg.last_rec_abrt,
						(unsigned int)dg.sda_lvl, (unsigned int)dg.scl_lvl,
						(unsigned long)atomic_get(&touch_event_count));
					if ((n > 0) && ((size_t)n < sizeof(tx))) {
						(void)usb_enqueue_frame(MOUSE_TX_PRIO_LOW, tx,
									(size_t)n);
					}
				}
				if (res.req_bootloader) {
					enter_usb_bootloader();
				}
			}
		}
	}
}

static void drain_input_events(struct mouse_console_state *state, uint32_t now_ms)
{
	if (atomic_cas(&input_overflow_flag, 1, 0)) {
		k_msgq_purge(&input_queue);
		k_spinlock_key_t key = k_spin_lock(&input_move_lock);
		coalesced_move_pending = false;
		k_spin_unlock(&input_move_lock, key);
		mouse_ui_cancel_touch(state);
		return;
	}

	/* Apply latest coalesced touch contact/move before any queued release. */
	bool has_move = false;
	int16_t mx = 0;
	int16_t my = 0;
	k_spinlock_key_t key = k_spin_lock(&input_move_lock);
	if (coalesced_move_pending) {
		has_move = true;
		mx = coalesced_move_x;
		my = coalesced_move_y;
		coalesced_move_pending = false;
	}
	k_spin_unlock(&input_move_lock, key);
	if (has_move) {
		struct mouse_ui_events ev = {0};
		mouse_ui_touch_move(state, mx, my, now_ms, &ev);
		handle_ui_events(&ev, state, now_ms);
	}

	struct input_msg msg;
	while (k_msgq_get(&input_queue, &msg, K_NO_WAIT) == 0) {
		struct mouse_ui_events ev = {0};
		switch (msg.kind) {
		case MSG_TOUCH_DOWN:
			mouse_ui_touch_down(state, msg.x, msg.y, now_ms, &ev);
			break;
		case MSG_TOUCH_UP:
			if (state->touch_down) {
				struct mouse_ui_events move_ev = {0};
				mouse_ui_touch_move(state, msg.x, msg.y, now_ms, &move_ev);
				handle_ui_events(&move_ev, state, now_ms);
			}
			mouse_ui_touch_up(state, now_ms, &ev);
			break;
		case MSG_PWR_KEY:
			mouse_ui_cycle_page(state, 1, now_ms, &ev);
			break;
		case MSG_SWIPE_LEFT:
			mouse_ui_hardware_swipe(state, 1, now_ms, &ev);
			break;
		case MSG_SWIPE_RIGHT:
			mouse_ui_hardware_swipe(state, -1, now_ms, &ev);
			break;
		default:
			break;
		}
		handle_ui_events(&ev, state, now_ms);
	}
}

struct imu_tx_tracker {
	bool has_sent;
	uint32_t last_sample_ms;
	uint32_t last_session_id;
	uint32_t last_tx_ms;
};

static void sync_imu_state(struct mouse_console_state *state, bool dtr,
			   struct imu_tx_tracker *imu_tx)
{
	/* Read clock while holding imu_mutex so snap_ms is always >= snap.last_sample_ms. */
	struct mouse_imu_snapshot snap;
	(void)k_mutex_lock(&imu_mutex, K_FOREVER);
	const uint32_t snap_ms = (uint32_t)k_uptime_get();
	mouse_imu_filter_snapshot(&imu_filter, snap_ms, &snap);
	(void)k_mutex_unlock(&imu_mutex);

	bool had_event = false;
	struct imu_queued_ev qev;
	while (k_msgq_get(&imu_event_queue, &qev, K_NO_WAIT) == 0) {
		had_event = true;
		struct mouse_ui_events ui_ev = {0};
		mouse_ui_apply_imu_snapshot(state, &snap, &qev.ev, qev.ms, &ui_ev);
		handle_ui_events(&ui_ev, state, qev.ms);

		if (dtr) {
			char tx[MOUSE_LINK_TX_FRAME_MAX];
			if (qev.ev.bump_detected) {
				const size_t n = mouse_proto_fmt_bump(tx, sizeof(tx),
								      qev.ev.bump_dir,
								      qev.ev.bump_mg, qev.ms);
				(void)usb_enqueue_frame(MOUSE_TX_PRIO_MED, tx, n);
			}
			if (qev.ev.lift_detected) {
				const size_t n = mouse_proto_fmt_lift(tx, sizeof(tx), qev.ms);
				(void)usb_enqueue_frame(MOUSE_TX_PRIO_MED, tx, n);
			}
		}
	}

	if (!had_event) {
		mouse_ui_apply_imu_snapshot(state, &snap, NULL, snap_ms, NULL);
	}

	/* Only transmit IMU telemetry when a genuinely new sample has been acquired. */
	const bool sample_is_new = !imu_tx->has_sent ||
				   (snap.last_sample_ms != imu_tx->last_sample_ms) ||
				   (snap.session_id != imu_tx->last_session_id);
	const bool tx_due = !imu_tx->has_sent ||
			    ((uint32_t)(snap.last_sample_ms - imu_tx->last_tx_ms) >=
			     IMU_TX_PERIOD_MS);
	if (dtr && snap.valid && sample_is_new && tx_due) {
		char imu_tx_buf[MOUSE_LINK_TX_FRAME_MAX];
		const size_t n =
			mouse_proto_fmt_imu(imu_tx_buf, sizeof(imu_tx_buf), state,
					    snap.last_sample_ms);
		if (usb_enqueue_frame(MOUSE_TX_PRIO_LOW, imu_tx_buf, n)) {
			imu_tx->has_sent = true;
			imu_tx->last_sample_ms = snap.last_sample_ms;
			imu_tx->last_session_id = snap.session_id;
			imu_tx->last_tx_ms = snap.last_sample_ms;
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

	struct mouse_rx_framer rx_framer;
	mouse_rx_framer_init(&rx_framer);
	mouse_tx_queue_init(&usb_tx_queue);
	mouse_imu_filter_init(&imu_filter);

	const bool gfx_ok = (mouse_gfx_init() == 0);
	if (gfx_ok) {
		mouse_ui_render(&state);
		(void)mouse_gfx_present_full();
		(void)mouse_gfx_enable_output(state.backlight_pct);
	}

	if (mouse_piezo_init() == 0) {
		(void)mouse_piezo_play_voice(MOUSE_VOICE_BOOT);
	}

	/* Register RP2040 I2C1 hardware bus recovery & keep CST816T awake (DisAutoSleep=1). */
	mouse_i2c1_init_recovery();

	const bool imu_boot_ok = (mouse_qmi8658_init() == 0);
	atomic_set(&imu_hw_ready, imu_boot_ok ? 1 : 0);
	(void)k_thread_create(&imu_thread_data, imu_thread_stack,
			      K_THREAD_STACK_SIZEOF(imu_thread_stack), imu_thread_entry, NULL, NULL,
			      NULL, K_PRIO_PREEMPT(2), 0U, K_NO_WAIT);

	if (device_is_ready(cdc_dev)) {
		uart_irq_callback_set(cdc_dev, usb_uart_isr);
		uart_irq_rx_enable(cdc_dev);
	}

	bool prev_dtr = false;
	struct imu_tx_tracker imu_tx = {0};

	for (;;) {
		const uint32_t now_ms = (uint32_t)k_uptime_get();
		state.now_ms = now_ms;

		/* Manage USB-CDC DTR transitions cleanly. */
		const bool dtr = usb_dtr_high();
		if (dtr && !prev_dtr) {
			const uint8_t imu_addr = mouse_qmi8658_addr();
			char boot_tx[MOUSE_LINK_TX_FRAME_MAX];
			const size_t n = mouse_proto_fmt_boot(boot_tx, sizeof(boot_tx),
							      imu_addr != 0U, imu_addr);
			(void)usb_enqueue_frame(MOUSE_TX_PRIO_HIGH, boot_tx, n);
			imu_tx.has_sent = false;
		} else if (!dtr && prev_dtr) {
			usb_clear_tx_queue();
			imu_tx.has_sent = false;
		}
		prev_dtr = dtr;

		/* Process incoming NDJSON host frames. */
		drain_usb_rx(&state, now_ms, &rx_framer);

		/* Drain coalesced touch moves and discrete touch/button/gesture events. */
		drain_input_events(&state, now_ms);

		/* Pull latest 250 Hz QMI8658 DSP snapshot & emit bump/lift/IMU telemetry. */
		sync_imu_state(&state, dtr, &imu_tx);

		/* Advance timers with a fresh post-snapshot clock so preemption never stales IMU. */
		const uint32_t tick_ms = (uint32_t)k_uptime_get();
		struct mouse_ui_events tick_ev = {0};
		mouse_ui_tick(&state, tick_ms, &tick_ev);
		handle_ui_events(&tick_ev, &state, tick_ms);

		/* Render and push full frame over SPI1 DMA. */
		if (gfx_ok) {
			mouse_ui_render(&state);
			(void)mouse_gfx_present_full();
		}

		/* Drain USB RX again post-DMA so windowed canvas chunks ACK promptly. */
		drain_usb_rx(&state, (uint32_t)k_uptime_get(), &rx_framer);

		k_msleep(FRAME_PERIOD_MS);
	}
	return 0;
}
