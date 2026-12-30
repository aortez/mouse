/*
 * Portable UI renderer and touch/IMU interaction controller for the Mouse console.
 * Renders directly into the 240x280 RGB565X framebuffer via graphics.h.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef MOUSE_CONSOLE_UI_H_
#define MOUSE_CONSOLE_UI_H_

#include <stdbool.h>
#include <stdint.h>

#include "console_state.h"
#include "voice_synth.h"

struct mouse_ui_events {
	enum mouse_touch_action action;
	int16_t action_x;
	int16_t action_y;
	bool page_changed;
	bool play_tone;
	uint32_t tone_hz;
	uint32_t tone_ms;
	enum mouse_voice_id voice;
};

void mouse_ui_init(struct mouse_console_state *state);
enum mouse_mood mouse_ui_effective_mood(const struct mouse_console_state *state);

void mouse_ui_touch_down(struct mouse_console_state *state, int16_t x, int16_t y, uint32_t now_ms,
			 struct mouse_ui_events *ev);
void mouse_ui_touch_move(struct mouse_console_state *state, int16_t x, int16_t y, uint32_t now_ms,
			 struct mouse_ui_events *ev);
void mouse_ui_touch_up(struct mouse_console_state *state, uint32_t now_ms,
		       struct mouse_ui_events *ev);
void mouse_ui_cancel_touch(struct mouse_console_state *state);

void mouse_ui_cycle_page(struct mouse_console_state *state, int8_t delta, uint32_t now_ms,
			 struct mouse_ui_events *ev);
void mouse_ui_hardware_swipe(struct mouse_console_state *state, int8_t delta, uint32_t now_ms,
			     struct mouse_ui_events *ev);

/* Record actual USB TX queue outcome for control actions so UI feedback stays honest. */
void mouse_ui_report_tx_result(struct mouse_console_state *state, enum mouse_touch_action action,
			       bool queued, uint32_t now_ms, struct mouse_ui_events *ev);

void mouse_ui_apply_imu(struct mouse_console_state *state, int16_t ax_mg, int16_t ay_mg,
			int16_t az_mg, int16_t gx_ddps, int16_t gy_ddps, int16_t gz_ddps,
			uint32_t now_ms, struct mouse_ui_events *ev);
void mouse_ui_apply_imu_snapshot(struct mouse_console_state *state,
				 const struct mouse_imu_snapshot *snap,
				 const struct mouse_imu_events *imu_ev, uint32_t now_ms,
				 struct mouse_ui_events *ev);

void mouse_ui_tick(struct mouse_console_state *state, uint32_t now_ms, struct mouse_ui_events *ev);
void mouse_ui_render(const struct mouse_console_state *state);
void mouse_ui_render_bootloader(void);

#endif /* MOUSE_CONSOLE_UI_H_ */
