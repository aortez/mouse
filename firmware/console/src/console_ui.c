/*
 * Portable UI renderer and touch/IMU interaction controller for the Mouse console.
 * Pure integer arithmetic; designed for the 240x280 rounded-corner 1.69" IPS glass.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "console_ui.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "console_canvas.h"
#include "console_proto.h"
#include "graphics.h"
#include "portable_util.h"

/* Interaction timings (ms). */
#define UI_SWIPE_THRESHOLD_PX      26
#define UI_SWIPE_DEBOUNCE_MS       260U
#define UI_TAP_SLOP_PX             22
#define UI_TAP_DEFER_MS            35U
#define UI_POST_RELEASE_GESTURE_MS 250U
#define UI_POWEROFF_HOLD_MS        2000U
#define UI_HOLD_CONTACT_TIMEOUT_MS 350U
#define UI_IDLE_HOME_MS            30000U
#define UI_PET_DURATION_MS         2600U
#define UI_SURPRISE_DUR_MS         1600U
#define UI_IMU_SPIKE_COOLDOWN      3500U
#define UI_IMU_STALE_MS            1000U
#define UI_TOAST_DURATION_MS       1800U
#define UI_HOST_LINK_TIMEOUT       15000U

/* Control button hitboxes on PAGE_CONTROLS (well inside 36 px corner radius). */
#define BTN_X        24
#define BTN_W        192
#define BTN_H        44
#define BTN_STOP_Y   48
#define BTN_UNPLUG_Y 100
#define BTN_CRUISE_Y 152
#define BTN_PWROFF_X 30
#define BTN_PWROFF_Y 206
#define BTN_PWROFF_W 180
#define BTN_PWROFF_H 46

/* Quarter-sine lookup table: sin(i * pi / 32) * 256 for i = 0..16. */
static const uint16_t qsin_lut[17] = {
	0, 25, 50, 74, 98, 121, 142, 162, 181, 198, 213, 226, 237, 245, 251, 255, 256,
};

static int16_t sin64(int idx)
{
	const int m = ((idx % 64) + 64) % 64;
	if (m <= 16) {
		return (int16_t)qsin_lut[m];
	}
	if (m <= 32) {
		return (int16_t)qsin_lut[32 - m];
	}
	if (m <= 48) {
		return (int16_t)(-(int32_t)qsin_lut[m - 32]);
	}
	return (int16_t)(-(int32_t)qsin_lut[64 - m]);
}

static int16_t cos64(int idx)
{
	return sin64(idx + 16);
}

/* Smooth 0..255 triangle pulse with given period_ms. */
static uint8_t pulse_u8(uint32_t now_ms, uint32_t period_ms)
{
	if (period_ms < 2U) {
		return 255U;
	}
	const uint32_t half = period_ms / 2U;
	const uint32_t phase = now_ms % period_ms;
	if (phase < half) {
		return (uint8_t)((phase * 255U) / half);
	}
	return (uint8_t)(((period_ms - phase) * 255U) / half);
}

static uint32_t make_deadline(uint32_t now_ms, uint32_t dur_ms)
{
	const uint32_t d = now_ms + dur_ms;
	return (d == 0U) ? 1U : d;
}

static bool time_before(uint32_t now_ms, uint32_t deadline_ms)
{
	return (deadline_ms != 0U) && ((int32_t)(deadline_ms - now_ms) > 0);
}

static void set_toast(struct mouse_console_state *state, const char *msg, bool is_error,
		      uint32_t now_ms)
{
	if ((state == NULL) || (msg == NULL)) {
		return;
	}
	snprintf(state->toast, sizeof(state->toast), "%s", msg);
	state->toast_is_error = is_error;
	state->toast_until_ms = make_deadline(now_ms, UI_TOAST_DURATION_MS);
}

static void emit_voice(struct mouse_ui_events *ev, enum mouse_voice_id voice)
{
	if (ev != NULL) {
		ev->voice = voice;
		ev->play_tone = (voice != MOUSE_VOICE_NONE);
	}
}

static bool point_in_rect(int16_t x, int16_t y, int16_t rx, int16_t ry, int16_t rw, int16_t rh)
{
	return (x >= rx) && (x < (rx + rw)) && (y >= ry) && (y < (ry + rh));
}

static enum mouse_ctrl_id hit_test_control(enum mouse_page page, int16_t x, int16_t y)
{
	if (y < 38) {
		if (x < 110) {
			return MOUSE_CTRL_TOP_PREV;
		}
		if (x > 130) {
			return MOUSE_CTRL_TOP_NEXT;
		}
		return MOUSE_CTRL_NONE;
	}

	if (page == MOUSE_PAGE_FACE) {
		if ((y >= 44) && (y <= 228)) {
			return MOUSE_CTRL_FACE;
		}
		return MOUSE_CTRL_NONE;
	}

	if (page == MOUSE_PAGE_CONTROLS) {
		if (point_in_rect(x, y, BTN_X, BTN_STOP_Y, BTN_W, BTN_H)) {
			return MOUSE_CTRL_STOP;
		}
		if (point_in_rect(x, y, BTN_X, BTN_UNPLUG_Y, BTN_W, BTN_H)) {
			return MOUSE_CTRL_UNPLUGGED;
		}
		if (point_in_rect(x, y, BTN_X, BTN_CRUISE_Y, BTN_W, BTN_H)) {
			return MOUSE_CTRL_CRUISE;
		}
		if (point_in_rect(x, y, BTN_PWROFF_X, BTN_PWROFF_Y, BTN_PWROFF_W, BTN_PWROFF_H)) {
			return MOUSE_CTRL_POWER_OFF;
		}
		return MOUSE_CTRL_NONE;
	}

	if (page == MOUSE_PAGE_THOUGHT) {
		if ((y >= 70) && (y <= 228)) {
			return MOUSE_CTRL_THOUGHT_CARD;
		}
		return MOUSE_CTRL_NONE;
	}

	return MOUSE_CTRL_NONE;
}

static void cancel_active_gesture(struct mouse_console_state *state)
{
	if (state == NULL) {
		return;
	}
	if (state->touch_down) {
		state->touch_cancelled = true;
	}
	state->pending_tap_ctrl = MOUSE_CTRL_NONE;
	state->poweroff_holding = false;
	state->poweroff_fired = false;
	state->poweroff_hold_pct = 0U;
}

void mouse_ui_init(struct mouse_console_state *state)
{
	if (state == NULL) {
		return;
	}
	memset(state, 0, sizeof(*state));
	mouse_canvas_reset_all();
	state->mood = MOUSE_MOOD_READY;
	snprintf(state->pill, sizeof(state->pill), "READY");
	snprintf(state->thought, sizeof(state->thought),
		 "Hi! I am Mouse. Swipe for radar & controls, or tap my face!");
	state->soc_pct = -1;
	state->cpu_temp_c = -128;
	state->backlight_pct = 75U;
	state->page = MOUSE_PAGE_FACE;
}

enum mouse_mood mouse_ui_effective_mood(const struct mouse_console_state *state)
{
	if (state == NULL) {
		return MOUSE_MOOD_READY;
	}
	/* Safety hazards always take top visual priority while live (lift supersedes drop). */
	if (state->host_linked && state->host_lifted) {
		return MOUSE_MOOD_SURPRISED;
	}
	if (state->host_linked &&
	    (state->front_drop || state->rear_drop || (state->mood == MOUSE_MOOD_DROP))) {
		return MOUSE_MOOD_DROP;
	}
	if (state->host_linked && (state->mood == MOUSE_MOOD_ALERT)) {
		return MOUSE_MOOD_ALERT;
	}
	if (time_before(state->now_ms, state->pet_until_ms)) {
		return MOUSE_MOOD_PETTED;
	}
	if (time_before(state->now_ms, state->surprise_until_ms)) {
		return MOUSE_MOOD_SURPRISED;
	}
	return state->mood;
}

void mouse_ui_cancel_touch(struct mouse_console_state *state)
{
	if (state == NULL) {
		return;
	}
	state->touch_down = false;
	state->touch_swiped = false;
	state->touch_cancelled = true;
	state->touch_origin_ctrl = MOUSE_CTRL_NONE;
	state->pending_tap_ctrl = MOUSE_CTRL_NONE;
	state->poweroff_holding = false;
	state->poweroff_fired = false;
	state->poweroff_hold_pct = 0U;
}

void mouse_ui_cycle_page(struct mouse_console_state *state, int8_t delta, uint32_t now_ms,
			 struct mouse_ui_events *ev)
{
	if (state == NULL) {
		return;
	}
	cancel_active_gesture(state);
	const int next = (((int)state->page + (int)delta) % (int)MOUSE_PAGE_COUNT +
			  (int)MOUSE_PAGE_COUNT) %
			 (int)MOUSE_PAGE_COUNT;
	state->page = (enum mouse_page)next;
	state->user_page_seq++;
	state->last_interaction_ms = now_ms;
	if (ev != NULL) {
		ev->page_changed = true;
	}
	emit_voice(ev, MOUSE_VOICE_TICK);
}

static void trigger_swipe(struct mouse_console_state *state, int8_t delta, uint32_t now_ms,
			  struct mouse_ui_events *ev)
{
	state->touch_swiped = true;
	state->last_contact_swiped = true;
	state->pending_tap_ctrl = MOUSE_CTRL_NONE;
	state->poweroff_holding = false;
	state->poweroff_fired = false;
	state->poweroff_hold_pct = 0U;
	if ((state->last_swipe_ms != 0U) &&
	    ((uint32_t)(now_ms - state->last_swipe_ms) < UI_SWIPE_DEBOUNCE_MS)) {
		return;
	}
	state->last_swipe_ms = (now_ms == 0U) ? 1U : now_ms;
	mouse_ui_cycle_page(state, delta, now_ms, ev);
}

void mouse_ui_hardware_swipe(struct mouse_console_state *state, int8_t delta, uint32_t now_ms,
			     struct mouse_ui_events *ev)
{
	if (ev != NULL) {
		memset(ev, 0, sizeof(*ev));
	}
	if ((state == NULL) || (delta == 0) || state->poweroff_holding) {
		return;
	}
	state->now_ms = now_ms;

	/* Always cancel any deferred tap that belongs to this same swipe contact. */
	state->pending_tap_ctrl = MOUSE_CTRL_NONE;

	/* Suppress duplicate hardware gesture when this contact already swiped in software. */
	if (state->touch_down) {
		if (state->touch_swiped) {
			return;
		}
		trigger_swipe(state, delta, now_ms, ev);
		return;
	}

	if (state->last_contact_swiped) {
		return;
	}
	trigger_swipe(state, delta, now_ms, ev);
}

void mouse_ui_touch_down(struct mouse_console_state *state, int16_t x, int16_t y, uint32_t now_ms,
			 struct mouse_ui_events *ev)
{
	if (ev != NULL) {
		memset(ev, 0, sizeof(*ev));
	}
	if (state == NULL) {
		return;
	}

	state->now_ms = now_ms;
	state->pending_tap_ctrl = MOUSE_CTRL_NONE;
	state->touch_down = true;
	state->touch_swiped = false;
	state->touch_cancelled = false;
	state->last_contact_swiped = false;
	state->last_contact_end_ms = 0U;
	state->touch_origin_page = state->page;
	state->touch_origin_ctrl = (uint8_t)hit_test_control(state->page, x, y);
	state->touch_start_x = x;
	state->touch_start_y = y;
	state->touch_x = x;
	state->touch_y = y;
	state->touch_last_contact_ms = now_ms;
	state->last_interaction_ms = now_ms;

	if ((state->page == MOUSE_PAGE_CONTROLS) &&
	    (state->touch_origin_ctrl == MOUSE_CTRL_POWER_OFF)) {
		state->poweroff_holding = true;
		state->poweroff_fired = false;
		state->poweroff_hold_start_ms = now_ms;
		state->poweroff_hold_pct = 1U;
	} else {
		state->poweroff_holding = false;
		state->poweroff_fired = false;
		state->poweroff_hold_pct = 0U;
	}
}

void mouse_ui_touch_move(struct mouse_console_state *state, int16_t x, int16_t y, uint32_t now_ms,
			 struct mouse_ui_events *ev)
{
	if (ev != NULL) {
		memset(ev, 0, sizeof(*ev));
	}
	if ((state == NULL) || !state->touch_down) {
		return;
	}

	state->now_ms = now_ms;
	state->touch_x = x;
	state->touch_y = y;
	state->touch_last_contact_ms = now_ms;
	state->last_interaction_ms = now_ms;

	if (state->touch_cancelled) {
		return;
	}

	const int16_t dx = (int16_t)(x - state->touch_start_x);
	const int16_t dy = (int16_t)(y - state->touch_start_y);
	const int16_t adx = (int16_t)abs(dx);
	const int16_t ady = (int16_t)abs(dy);

	if (state->poweroff_holding &&
	    !point_in_rect(x, y, BTN_PWROFF_X - 6, BTN_PWROFF_Y - 6, BTN_PWROFF_W + 12,
			   BTN_PWROFF_H + 12)) {
		/* Leaving the power-off button cancels the whole gesture so it cannot hit CRUISE. */
		cancel_active_gesture(state);
		return;
	}

	if (!state->touch_swiped && !state->poweroff_holding && (adx >= UI_SWIPE_THRESHOLD_PX) &&
	    ((adx * 3) >= (ady * 2))) {
		trigger_swipe(state, (dx < 0) ? 1 : -1, now_ms, ev);
	}
}

void mouse_ui_touch_up(struct mouse_console_state *state, uint32_t now_ms,
		       struct mouse_ui_events *ev)
{
	if (ev != NULL) {
		memset(ev, 0, sizeof(*ev));
	}
	if ((state == NULL) || !state->touch_down) {
		return;
	}

	state->now_ms = now_ms;
	const int16_t dx = (int16_t)(state->touch_x - state->touch_start_x);
	const int16_t dy = (int16_t)(state->touch_y - state->touch_start_y);
	const int16_t adx = (int16_t)abs(dx);
	const int16_t ady = (int16_t)abs(dy);
	const bool was_cancelled = state->touch_cancelled;
	const bool was_swiped = state->touch_swiped;
	const bool was_pwroff_fired = state->poweroff_fired;
	const enum mouse_page origin_page = state->touch_origin_page;
	const uint8_t origin_ctrl = state->touch_origin_ctrl;
	const int16_t tap_x = state->touch_x;
	const int16_t tap_y = state->touch_y;

	state->touch_down = false;
	state->touch_swiped = false;
	state->touch_cancelled = false;
	state->touch_origin_ctrl = MOUSE_CTRL_NONE;
	state->poweroff_holding = false;
	state->poweroff_fired = false;
	state->poweroff_hold_pct = 0U;
	state->last_contact_swiped = was_swiped;
	state->last_contact_end_ms = (now_ms == 0U) ? 1U : now_ms;
	state->last_interaction_ms = now_ms;

	if (was_cancelled || was_swiped || was_pwroff_fired || (state->page != origin_page)) {
		return;
	}
	if ((adx >= UI_SWIPE_THRESHOLD_PX) && ((adx * 3) >= (ady * 2))) {
		trigger_swipe(state, (dx < 0) ? 1 : -1, now_ms, ev);
		return;
	}
	if ((adx > UI_TAP_SLOP_PX) || (ady > UI_TAP_SLOP_PX)) {
		return;
	}

	const enum mouse_ctrl_id release_ctrl = hit_test_control(state->page, tap_x, tap_y);
	if ((origin_ctrl == MOUSE_CTRL_NONE) || ((uint8_t)release_ctrl != origin_ctrl)) {
		return;
	}

	/*
	 * Defer tap commitment briefly so a post-release CST8xx hardware swipe gesture
	 * (which Zephyr emits immediately after INPUT_BTN_TOUCH=0) can cancel it cleanly.
	 */
	state->pending_tap_ctrl = origin_ctrl;
	state->pending_tap_page = state->page;
	state->pending_tap_x = tap_x;
	state->pending_tap_y = tap_y;
	state->pending_tap_commit_ms = make_deadline(now_ms, UI_TAP_DEFER_MS);
}

static void commit_pending_tap(struct mouse_console_state *state, uint32_t now_ms,
			       struct mouse_ui_events *ev)
{
	const enum mouse_ctrl_id ctrl = (enum mouse_ctrl_id)state->pending_tap_ctrl;
	const enum mouse_page tap_page = state->pending_tap_page;
	const int16_t tap_x = state->pending_tap_x;
	const int16_t tap_y = state->pending_tap_y;

	state->pending_tap_ctrl = MOUSE_CTRL_NONE;
	state->pending_tap_commit_ms = 0U;

	if ((ctrl == MOUSE_CTRL_NONE) || (state->page != tap_page)) {
		return;
	}

	switch (ctrl) {
	case MOUSE_CTRL_TOP_PREV:
		mouse_ui_cycle_page(state, -1, now_ms, ev);
		break;
	case MOUSE_CTRL_TOP_NEXT:
		mouse_ui_cycle_page(state, 1, now_ms, ev);
		break;
	case MOUSE_CTRL_FACE:
		state->pet_until_ms = make_deadline(now_ms, UI_PET_DURATION_MS);
		set_toast(state, "PETTED!", false, now_ms);
		if (ev != NULL) {
			ev->action = MOUSE_ACT_PET;
			ev->action_x = tap_x;
			ev->action_y = tap_y;
		}
		emit_voice(ev, MOUSE_VOICE_SQUEAK);
		break;
	case MOUSE_CTRL_THOUGHT_CARD:
		state->pet_until_ms = make_deadline(now_ms, UI_PET_DURATION_MS);
		set_toast(state, "CHIRP!", false, now_ms);
		if (ev != NULL) {
			ev->action = MOUSE_ACT_PET;
			ev->action_x = tap_x;
			ev->action_y = tap_y;
		}
		emit_voice(ev, MOUSE_VOICE_HAPPY);
		break;
	case MOUSE_CTRL_STOP:
		if (ev != NULL) {
			ev->action = MOUSE_ACT_STOP;
			ev->action_x = tap_x;
			ev->action_y = tap_y;
		}
		break;
	case MOUSE_CTRL_UNPLUGGED:
		if (ev != NULL) {
			ev->action = MOUSE_ACT_UNPLUGGED;
			ev->action_x = tap_x;
			ev->action_y = tap_y;
		}
		break;
	case MOUSE_CTRL_CRUISE:
		if (ev != NULL) {
			ev->action = MOUSE_ACT_CRUISE;
			ev->action_x = tap_x;
			ev->action_y = tap_y;
		}
		break;
	case MOUSE_CTRL_POWER_OFF:
		set_toast(state, "HOLD 2S", false, now_ms);
		emit_voice(ev, MOUSE_VOICE_TICK);
		break;
	case MOUSE_CTRL_NONE:
	default:
		break;
	}
}

void mouse_ui_report_tx_result(struct mouse_console_state *state, enum mouse_touch_action action,
			       bool queued, uint32_t now_ms, struct mouse_ui_events *ev)
{
	if (ev != NULL) {
		memset(ev, 0, sizeof(*ev));
	}
	if ((state == NULL) || (action == MOUSE_ACT_NONE) || (action == MOUSE_ACT_PET)) {
		return;
	}

	if (!queued) {
		set_toast(state, state->host_linked ? "TX BUSY!" : "NO USB LINK", true, now_ms);
		emit_voice(ev, MOUSE_VOICE_ERROR);
		return;
	}

	switch (action) {
	case MOUSE_ACT_STOP:
		set_toast(state, "STOP QUEUED", false, now_ms);
		emit_voice(ev, MOUSE_VOICE_ALERT);
		break;
	case MOUSE_ACT_UNPLUGGED:
		set_toast(state, "UNPLUG SENT", false, now_ms);
		emit_voice(ev, MOUSE_VOICE_HAPPY);
		break;
	case MOUSE_ACT_CRUISE:
		set_toast(state, "CRUISE SENT", false, now_ms);
		emit_voice(ev, MOUSE_VOICE_CURIOUS);
		break;
	case MOUSE_ACT_POWER_OFF:
		set_toast(state, "PWR OFF SENT", false, now_ms);
		emit_voice(ev, MOUSE_VOICE_SLEEPY);
		break;
	default:
		break;
	}
}

void mouse_ui_apply_imu(struct mouse_console_state *state, int16_t ax_mg, int16_t ay_mg,
			int16_t az_mg, int16_t gx_ddps, int16_t gy_ddps, int16_t gz_ddps,
			uint32_t now_ms, struct mouse_ui_events *ev)
{
	if (ev != NULL) {
		memset(ev, 0, sizeof(*ev));
	}
	if (state == NULL) {
		return;
	}

	const bool first_imu = !state->imu_valid;
	state->imu_ax_mg = ax_mg;
	state->imu_ay_mg = ay_mg;
	state->imu_az_mg = az_mg;
	state->imu_gx_ddps = gx_ddps;
	state->imu_gy_ddps = gy_ddps;
	state->imu_gz_ddps = gz_ddps;
	state->imu_valid = true;
	state->last_imu_ok_ms = now_ms;

	/*
	 * Waveshare RP2040-Touch-LCD-1.69 QMI8658 orientation in portrait mode:
	 *   +X points toward the top of the screen (pitch),
	 *   +Y points toward the right edge (roll),
	 *   +Z points into the display (away from the viewer).
	 * Track a slow resting baseline on pitch (ax) so Mouse stays centered whether flat,
	 * angled on the rover deck, or held upright, while roll (+ay) follows the raised edge.
	 */
	if (first_imu) {
		state->imu_base_ax_mg = ax_mg;
	} else {
		state->imu_base_ax_mg =
			(int16_t)(((int32_t)state->imu_base_ax_mg * 63 + (int32_t)ax_mg) / 64);
	}
	const int32_t pitch_delta_mg = (int32_t)ax_mg - (int32_t)state->imu_base_ax_mg;
	/* Both roll (+ay) and pitch (-ax_delta) look toward the raised/upward side consistently. */
	const int32_t target_x = MOUSE_CLAMP((int32_t)ay_mg / 7, -100, 100);
	const int32_t target_y = MOUSE_CLAMP(-pitch_delta_mg / 5, -100, 100);
	state->tilt_eye_x = (int16_t)(((int32_t)state->tilt_eye_x + target_x) / 2);
	state->tilt_eye_y = (int16_t)(((int32_t)state->tilt_eye_y + target_y) / 2);

	/* Detect pickup / shake / bump via squared acceleration magnitude or high gyro rate. */
	const int64_t a2 = ((int64_t)ax_mg * ax_mg) + ((int64_t)ay_mg * ay_mg) +
			   ((int64_t)az_mg * az_mg);
	const int32_t gmax = MOUSE_MAX(abs(gx_ddps), MOUSE_MAX(abs(gy_ddps), abs(gz_ddps)));
	/* 620^2 = 384400 (freefall/lift), 1650^2 = 2722500 (bump/shake), gyro > 220 dps. */
	const bool spike = (a2 < 384400LL) || (a2 > 2722500LL) || (gmax > 2200);
	const bool cooled = (state->last_imu_spike_ms == 0U) ||
			    ((uint32_t)(now_ms - state->last_imu_spike_ms) >=
			     UI_IMU_SPIKE_COOLDOWN);

	if (spike && cooled &&
	    !(state->host_linked &&
	      ((state->mood == MOUSE_MOOD_DROP) || (state->mood == MOUSE_MOOD_ALERT) ||
	       state->host_lifted || state->front_drop || state->rear_drop))) {
		state->last_imu_spike_ms = (now_ms == 0U) ? 1U : now_ms;
		state->surprise_until_ms = make_deadline(now_ms, UI_SURPRISE_DUR_MS);
		set_toast(state, "WHOA!", false, now_ms);
		emit_voice(ev, MOUSE_VOICE_WHOA);
	}
}

void mouse_ui_apply_imu_snapshot(struct mouse_console_state *state,
				 const struct mouse_imu_snapshot *snap,
				 const struct mouse_imu_events *imu_ev, uint32_t now_ms,
				 struct mouse_ui_events *ev)
{
	if (ev != NULL) {
		memset(ev, 0, sizeof(*ev));
	}
	if ((state == NULL) || (snap == NULL)) {
		return;
	}

	state->imu = *snap;
	state->imu_ax_mg = snap->ax_mg;
	state->imu_ay_mg = snap->ay_mg;
	state->imu_az_mg = snap->az_mg;
	state->imu_gx_ddps = snap->gx_ddps;
	state->imu_gy_ddps = snap->gy_ddps;
	state->imu_gz_ddps = snap->gz_ddps;
	state->imu_valid = snap->valid;
	if (!snap->valid) {
		state->imu_base_pitch_valid = false;
	} else {
		if (snap->session_id != state->imu_session_id) {
			state->imu_session_id = snap->session_id;
			state->imu_base_pitch_valid = false;
		}
		state->last_imu_ok_ms = snap->last_sample_ms;

		/* Gyro-stabilized complementary roll & baseline-centered pitch for buttery eye parallax. */
		if (!state->imu_base_pitch_valid) {
			state->imu_base_pitch_valid = true;
			state->imu_base_pitch_q8 = (int32_t)snap->pitch_ddeg * 256;
		} else {
			int32_t err_q8 =
				((int32_t)snap->pitch_ddeg * 256) - state->imu_base_pitch_q8;
			const int32_t half_q8 = 1800 * 256;
			const int32_t full_q8 = 3600 * 256;
			if (err_q8 > half_q8) {
				err_q8 -= full_q8;
			} else if (err_q8 < -half_q8) {
				err_q8 += full_q8;
			}
			state->imu_base_pitch_q8 += err_q8 / 64;
			if (state->imu_base_pitch_q8 > half_q8) {
				state->imu_base_pitch_q8 -= full_q8;
			} else if (state->imu_base_pitch_q8 < -half_q8) {
				state->imu_base_pitch_q8 += full_q8;
			}
		}
		int32_t pitch_delta =
			(int32_t)snap->pitch_ddeg - (state->imu_base_pitch_q8 / 256);
		if (pitch_delta > 1800) {
			pitch_delta -= 3600;
		} else if (pitch_delta < -1800) {
			pitch_delta += 3600;
		}
		/* +/-40 deg roll/pitch -> +/-100 gaze units; both look toward the raised edge. */
		const int32_t target_x = MOUSE_CLAMP(((int32_t)snap->roll_ddeg * 100) / 400, -100, 100);
		const int32_t target_y = MOUSE_CLAMP((-pitch_delta * 100) / 320, -100, 100);
		state->tilt_eye_x = (int16_t)(((int32_t)state->tilt_eye_x + target_x) / 2);
		state->tilt_eye_y = (int16_t)(((int32_t)state->tilt_eye_y + target_y) / 2);
	}

	if (imu_ev == NULL) {
		return;
	}

	const bool hazard_active =
		state->host_linked && ((state->mood == MOUSE_MOOD_DROP) ||
				       (state->mood == MOUSE_MOOD_ALERT) || state->host_lifted ||
				       state->front_drop || state->rear_drop);
	const bool error_toast_active =
		state->toast_is_error && time_before(now_ms, state->toast_until_ms);

	if (imu_ev->lift_detected && !hazard_active) {
		state->surprise_until_ms = make_deadline(now_ms, UI_SURPRISE_DUR_MS);
		if (!error_toast_active) {
			set_toast(state, "LIFTED!", false, now_ms);
		}
		emit_voice(ev, MOUSE_VOICE_WHOA);
	} else if (imu_ev->bump_detected) {
		if (state->page == MOUSE_PAGE_IMU) {
			/* Tactile feedback when testing directional taps on the IMU Lab page. */
			emit_voice(ev, MOUSE_VOICE_TICK);
		} else if ((imu_ev->bump_mg >= 520U) && !hazard_active) {
			state->surprise_until_ms = make_deadline(now_ms, UI_SURPRISE_DUR_MS);
			if (!error_toast_active) {
				set_toast(state, "WHOA!", false, now_ms);
			}
			emit_voice(ev, MOUSE_VOICE_WHOA);
		}
	}
}

void mouse_ui_tick(struct mouse_console_state *state, uint32_t now_ms, struct mouse_ui_events *ev)
{
	if (ev != NULL) {
		memset(ev, 0, sizeof(*ev));
	}
	if (state == NULL) {
		return;
	}
	state->now_ms = now_ms;

	/* Clear expired transient deadlines so long uptimes (~24.9 days) cannot resurrect them. */
	if ((state->pet_until_ms != 0U) && !time_before(now_ms, state->pet_until_ms)) {
		state->pet_until_ms = 0U;
	}
	if ((state->surprise_until_ms != 0U) && !time_before(now_ms, state->surprise_until_ms)) {
		state->surprise_until_ms = 0U;
	}
	if ((state->toast_until_ms != 0U) && !time_before(now_ms, state->toast_until_ms)) {
		state->toast_until_ms = 0U;
		state->toast_is_error = false;
		state->toast[0] = '\0';
	}
	if ((state->last_imu_spike_ms != 0U) &&
	    ((uint32_t)(now_ms - state->last_imu_spike_ms) >= UI_IMU_SPIKE_COOLDOWN)) {
		state->last_imu_spike_ms = 0U;
	}
	if ((state->last_swipe_ms != 0U) &&
	    ((uint32_t)(now_ms - state->last_swipe_ms) >= UI_SWIPE_DEBOUNCE_MS)) {
		state->last_swipe_ms = 0U;
	}
	if (!state->touch_down && (state->last_contact_end_ms != 0U) &&
	    ((uint32_t)(now_ms - state->last_contact_end_ms) >= UI_POST_RELEASE_GESTURE_MS)) {
		state->last_contact_swiped = false;
		state->last_contact_end_ms = 0U;
	}

	/* Expire host link and drop stale hazard latches if telemetry stops arriving. */
	if (state->host_linked &&
	    ((uint32_t)(now_ms - state->last_host_rx_ms) > UI_HOST_LINK_TIMEOUT)) {
		state->host_linked = false;
		state->host_lifted = false;
		state->host_shutdown = false;
		state->front_drop = false;
		state->rear_drop = false;
	}

	/* Invalidate stale IMU (signed age avoids 1 ms worker preemption skew) & relax tilt. */
	if (state->imu_valid &&
	    ((int32_t)(now_ms - state->last_imu_ok_ms) > (int32_t)UI_IMU_STALE_MS)) {
		state->imu_valid = false;
		state->imu.valid = false;
		state->imu_base_pitch_valid = false;
	}
	if (!state->imu_valid) {
		state->tilt_eye_x = (int16_t)((state->tilt_eye_x * 3) / 4);
		state->tilt_eye_y = (int16_t)((state->tilt_eye_y * 3) / 4);
	}

	/* Commit deferred tap once post-release hardware gesture window passes. */
	if ((state->pending_tap_ctrl != MOUSE_CTRL_NONE) && !state->touch_down &&
	    !time_before(now_ms, state->pending_tap_commit_ms)) {
		commit_pending_tap(state, now_ms, ev);
		return;
	}

	/* Advance destructive power-off hold only with verified active contact on Controls. */
	if (state->poweroff_holding && !state->poweroff_fired) {
		const bool valid_contact =
			state->touch_down && !state->touch_cancelled &&
			(state->page == MOUSE_PAGE_CONTROLS) &&
			(state->touch_origin_ctrl == MOUSE_CTRL_POWER_OFF) &&
			((uint32_t)(now_ms - state->touch_last_contact_ms) <=
			 UI_HOLD_CONTACT_TIMEOUT_MS);
		if (!valid_contact) {
			cancel_active_gesture(state);
			return;
		}
		const uint32_t held_ms = now_ms - state->poweroff_hold_start_ms;
		const uint32_t pct = (held_ms * 100U) / UI_POWEROFF_HOLD_MS;
		state->poweroff_hold_pct = (uint8_t)MOUSE_MIN(pct, 100U);
		if (held_ms >= UI_POWEROFF_HOLD_MS) {
			state->poweroff_fired = true;
			state->poweroff_holding = false;
			state->poweroff_hold_pct = 100U;
			if (ev != NULL) {
				ev->action = MOUSE_ACT_POWER_OFF;
				ev->action_x = state->touch_x;
				ev->action_y = state->touch_y;
			}
		}
		return;
	}

	const bool hold_canvas =
		(state->page == MOUSE_PAGE_CANVAS) && state->canvas_has_image && state->host_linked;
	if (!state->host_linked && state->canvas_has_image &&
	    ((uint32_t)(now_ms - state->last_host_rx_ms) >= UI_IDLE_HOME_MS)) {
		/* Drop stale cached maps/sketches after prolonged link loss. */
		mouse_canvas_clear();
		state->canvas_has_image = false;
		state->canvas_active_id = 0U;
	}
	if ((state->page != MOUSE_PAGE_FACE) && !hold_canvas && !state->touch_down &&
	    (state->pending_tap_ctrl == MOUSE_CTRL_NONE) &&
	    ((uint32_t)(now_ms - state->last_interaction_ms) >= UI_IDLE_HOME_MS)) {
		state->page = MOUSE_PAGE_FACE;
		if (ev != NULL) {
			ev->page_changed = true;
		}
	}
}

/* --- Palette & Mood Accent Helpers --- */

static mouse_color_t mood_accent(enum mouse_mood mood)
{
	switch (mood) {
	case MOUSE_MOOD_READY:
		return mouse_rgb565(48, 224, 168);
	case MOUSE_MOOD_HAPPY:
		return mouse_rgb565(112, 238, 138);
	case MOUSE_MOOD_THINKING:
		return mouse_rgb565(172, 132, 255);
	case MOUSE_MOOD_EXPLORING:
		return mouse_rgb565(56, 206, 255);
	case MOUSE_MOOD_ALERT:
		return mouse_rgb565(255, 178, 42);
	case MOUSE_MOOD_DROP:
		return mouse_rgb565(255, 68, 78);
	case MOUSE_MOOD_CHARGING:
		return mouse_rgb565(96, 240, 120);
	case MOUSE_MOOD_LOW_BATT:
		return mouse_rgb565(255, 102, 56);
	case MOUSE_MOOD_SLEEPY:
		return mouse_rgb565(118, 150, 222);
	case MOUSE_MOOD_PETTED:
		return mouse_rgb565(255, 128, 180);
	case MOUSE_MOOD_SURPRISED:
		return mouse_rgb565(255, 228, 88);
	default:
		return mouse_rgb565(48, 224, 168);
	}
}

static const char *mood_default_pill(enum mouse_mood mood)
{
	switch (mood) {
	case MOUSE_MOOD_READY:
		return "READY";
	case MOUSE_MOOD_HAPPY:
		return "HAPPY";
	case MOUSE_MOOD_THINKING:
		return "THINKING";
	case MOUSE_MOOD_EXPLORING:
		return "EXPLORING";
	case MOUSE_MOOD_ALERT:
		return "CAUTION";
	case MOUSE_MOOD_DROP:
		return "DROP ALERT";
	case MOUSE_MOOD_CHARGING:
		return "CHARGING";
	case MOUSE_MOOD_LOW_BATT:
		return "LOW BATT";
	case MOUSE_MOOD_SLEEPY:
		return "SLEEPY";
	case MOUSE_MOOD_PETTED:
		return "PETTED!";
	case MOUSE_MOOD_SURPRISED:
		return "WHOA!";
	default:
		return "MOUSE";
	}
}

/* --- Shared Chrome --- */

static void draw_bezel_and_dots(const struct mouse_console_state *state, mouse_color_t accent)
{
	const mouse_color_t bg = mouse_rgb565(10, 14, 24);
	mouse_gfx_clear(bg);

	const enum mouse_mood mood = mouse_ui_effective_mood(state);
	const uint32_t period = (mood == MOUSE_MOOD_DROP)    ? 700U
				: (mood == MOUSE_MOOD_ALERT) ? 1100U
							     : 2400U;
	const uint8_t p = pulse_u8(state->now_ms, period);
	const uint8_t alpha = (uint8_t)(110U + ((uint32_t)p * 145U) / 255U);
	const mouse_color_t ring = mouse_blend_color(bg, accent, alpha);
	const mouse_color_t outer_glow = mouse_blend_color(bg, accent, (uint8_t)(alpha / 4U));

	/* Traces the physical 36 px rounded glass corners of the 1.69" IPS display. */
	mouse_gfx_draw_round_rect(7, 7, 226, 266, 33, 2, outer_glow);
	mouse_gfx_draw_round_rect(3, 3, 234, 274, 36, 4, ring);

	/* Centered page dots at y = 12 (active pill 18 px, others 6 px, 6 px gaps). */
	const int16_t dots_w = (int16_t)(18 + (((int16_t)MOUSE_PAGE_COUNT - 1) * 12));
	const int16_t start_x = (int16_t)(120 - (dots_w / 2));
	const mouse_color_t dim_dot = mouse_rgb565(56, 68, 92);
	int16_t cur_x = start_x;
	for (int i = 0; i < (int)MOUSE_PAGE_COUNT; ++i) {
		if (i == (int)state->page) {
			mouse_gfx_fill_round_rect(cur_x, 12, 18, 6, 3, accent);
			cur_x += 24;
		} else {
			mouse_gfx_fill_round_rect(cur_x, 12, 6, 6, 3, dim_dot);
			cur_x += 12;
		}
	}
}

static void draw_tiny_heart(int16_t cx, int16_t cy, mouse_color_t color)
{
	mouse_gfx_fill_circle((int16_t)(cx - 5), (int16_t)(cy - 2), 5U, color);
	mouse_gfx_fill_circle((int16_t)(cx + 5), (int16_t)(cy - 2), 5U, color);
	mouse_gfx_fill_triangle((int16_t)(cx - 10), cy, (int16_t)(cx + 10), cy, cx,
				(int16_t)(cy + 11), color);
}

static void draw_bolt_icon(int16_t cx, int16_t cy, mouse_color_t color)
{
	mouse_gfx_fill_triangle((int16_t)(cx + 3), (int16_t)(cy - 11), (int16_t)(cx - 6),
				(int16_t)(cy + 1), (int16_t)(cx + 1), (int16_t)(cy + 1), color);
	mouse_gfx_fill_triangle((int16_t)(cx - 1), (int16_t)(cy - 1), (int16_t)(cx + 6),
				(int16_t)(cy - 1), (int16_t)(cx - 3), (int16_t)(cy + 11), color);
}

/* --- Page 0: Expressive Mouse Face & Sentiment --- */

static void draw_happy_arc_eye(int16_t ex, int16_t ey, mouse_color_t line_col,
			       mouse_color_t head_col)
{
	mouse_gfx_fill_ellipse(ex, (int16_t)(ey + 3), 13U, 10U, line_col);
	mouse_gfx_fill_ellipse(ex, (int16_t)(ey + 7), 12U, 9U, head_col);
	mouse_gfx_fill_rect((int16_t)(ex - 14), (int16_t)(ey + 5), 29U, 10U, head_col);
}

static void draw_page_face(const struct mouse_console_state *state, mouse_color_t accent)
{
	const enum mouse_mood mood = mouse_ui_effective_mood(state);
	const mouse_color_t bg = mouse_rgb565(10, 14, 24);
	const mouse_color_t text_muted = mouse_rgb565(150, 168, 198);
	const mouse_color_t amber = mouse_rgb565(255, 184, 46);
	const mouse_color_t red = mouse_rgb565(255, 72, 82);

	/* Compact top battery/link line centered at y = 26 (never shows stale voltage as live). */
	char top_buf[24];
	mouse_color_t link_col = accent;
	if (!state->host_linked) {
		if (state->host_ever_linked) {
			snprintf(top_buf, sizeof(top_buf), "LINK OFFLINE");
			link_col = amber;
		} else {
			snprintf(top_buf, sizeof(top_buf), "BENCH READY");
		}
	} else if (state->has_batt && (state->batt_mv > 0U)) {
		const unsigned int v_whole = state->batt_mv / 1000U;
		const unsigned int v_dec = (state->batt_mv % 1000U) / 100U;
		if (state->soc_pct >= 0) {
			snprintf(top_buf, sizeof(top_buf), "%u.%uV %d%%%s", v_whole, v_dec,
				 (int)state->soc_pct, state->charging ? " +" : "");
		} else {
			snprintf(top_buf, sizeof(top_buf), "%u.%uV%s", v_whole, v_dec,
				 state->charging ? " CHG" : "");
		}
		link_col = mouse_rgb565(72, 232, 144);
	} else {
		snprintf(top_buf, sizeof(top_buf), "MOUSE ONLINE");
		link_col = mouse_rgb565(72, 232, 144);
	}
	const uint16_t top_w = mouse_gfx_text_width(top_buf, 1U);
	const int16_t dot_x = (int16_t)(120 - (int16_t)(top_w / 2U) - 8);
	mouse_gfx_fill_circle(dot_x, 29, 3U, link_col);
	mouse_gfx_draw_text_centered(124, 26, top_buf, 1U, text_muted);

	/* Gentle idle breathing bob + lively IMU tilt parallax (head leans, ears trail). */
	const int16_t bob = (int16_t)(((int32_t)pulse_u8(state->now_ms, 2600U) * 4) / 255 - 2);
	const int16_t lean_x = (int16_t)((state->tilt_eye_x * 9) / 100);
	const int16_t lean_y = (int16_t)((state->tilt_eye_y * 6) / 100);
	const int16_t ear_px = (int16_t)((state->tilt_eye_x * 4) / 100);
	const int16_t ear_py = (int16_t)((state->tilt_eye_y * 3) / 100);
	const int16_t cx = (int16_t)(120 + lean_x);
	const int16_t cy = (int16_t)(126 + bob + lean_y);

	/* Subtle mood aura behind the head. */
	const mouse_color_t aura = mouse_blend_color(bg, accent, 32U);
	mouse_gfx_fill_circle(cx, (int16_t)(cy + 2), 82U, aura);

	/* Palette for Mouse character. */
	const mouse_color_t outline = mouse_rgb565(34, 44, 64);
	const mouse_color_t fur_main = mouse_rgb565(204, 214, 230);
	const mouse_color_t fur_hi = mouse_rgb565(228, 236, 246);
	const mouse_color_t fur_shade = mouse_rgb565(174, 186, 206);
	const mouse_color_t ear_pink = mouse_rgb565(238, 144, 170);
	const mouse_color_t ear_pink_hi = mouse_rgb565(248, 174, 194);
	const mouse_color_t nose_pink = mouse_rgb565(244, 108, 144);
	const mouse_color_t blush_col = mouse_rgb565(246, 146, 174);
	const mouse_color_t eye_dark = mouse_rgb565(18, 24, 38);
	const mouse_color_t white = mouse_rgb565(255, 255, 255);

	/* Slight ear wiggle when petted/happy + 3D tilt parallax. */
	const int16_t ear_wiggle =
		((mood == MOUSE_MOOD_PETTED) || (mood == MOUSE_MOOD_HAPPY))
			? (int16_t)(((int32_t)pulse_u8(state->now_ms, 520U) * 6) / 255 - 3)
			: 0;
	const int16_t ear_lx = (int16_t)(120 + ear_px - 48);
	const int16_t ear_rx = (int16_t)(120 + ear_px + 48);
	const int16_t ear_y = (int16_t)(126 + bob + ear_py - 44 + ear_wiggle);

	/* Outer & inner round mouse ears. */
	mouse_gfx_fill_circle(ear_lx, ear_y, 30U, outline);
	mouse_gfx_fill_circle(ear_rx, ear_y, 30U, outline);
	mouse_gfx_fill_circle(ear_lx, ear_y, 27U, fur_main);
	mouse_gfx_fill_circle(ear_rx, ear_y, 27U, fur_main);
	mouse_gfx_fill_circle((int16_t)(ear_lx + 2), (int16_t)(ear_y + 2), 17U, ear_pink);
	mouse_gfx_fill_circle((int16_t)(ear_rx - 2), (int16_t)(ear_y + 2), 17U, ear_pink);
	mouse_gfx_fill_circle((int16_t)(ear_lx + 4), (int16_t)(ear_y + 4), 10U, ear_pink_hi);
	mouse_gfx_fill_circle((int16_t)(ear_rx - 4), (int16_t)(ear_y + 4), 10U, ear_pink_hi);

	/* Head silhouette with soft forehead highlight & bright cream muzzle. */
	mouse_gfx_fill_ellipse(cx, cy, 67U, 53U, outline);
	mouse_gfx_fill_ellipse(cx, cy, 64U, 50U, fur_shade);
	mouse_gfx_fill_ellipse(cx, (int16_t)(cy - 3), 62U, 46U, fur_main);
	mouse_gfx_fill_ellipse(cx, (int16_t)(cy - 22), 38U, 16U, fur_hi);
	mouse_gfx_fill_ellipse((int16_t)(cx + (lean_x / 3)), (int16_t)(cy + 20 + (lean_y / 3)), 34U,
			       22U, fur_hi);

	/* Eye coordinates + gaze tracking (host gaze + idle scan + expressive IMU tilt). */
	int32_t gx = state->host_linked ? state->gaze_x : 0;
	int32_t gy = state->host_linked ? state->gaze_y : 0;
	if (mood == MOUSE_MOOD_THINKING) {
		gx = 65;
		gy = -55;
	} else if (mood == MOUSE_MOOD_DROP) {
		gx = 0;
		gy = 75;
	} else if ((mood == MOUSE_MOOD_EXPLORING) && (gx == 0) && (gy == 0) && !state->imu_valid) {
		const int32_t sweep = ((int32_t)pulse_u8(state->now_ms, 2800U) * 120) / 255 - 60;
		gx = sweep;
	}
	const int16_t face_shift_x = (int16_t)((state->tilt_eye_x * 5) / 100);
	const int16_t face_shift_y = (int16_t)((state->tilt_eye_y * 4) / 100);
	const int16_t pupil_dx =
		(int16_t)MOUSE_CLAMP(((gx + state->tilt_eye_x) * 7) / 100, -7, 7);
	const int16_t pupil_dy =
		(int16_t)MOUSE_CLAMP(((gy + state->tilt_eye_y) * 6) / 100, -6, 6);

	const int16_t ex_l = (int16_t)(cx - 24 + face_shift_x);
	const int16_t ex_r = (int16_t)(cx + 24 + face_shift_x);
	const int16_t ey = (int16_t)(cy - 6 + face_shift_y);

	const bool blink_allowed = (mood == MOUSE_MOOD_READY) || (mood == MOUSE_MOOD_EXPLORING) ||
				   (mood == MOUSE_MOOD_THINKING) || (mood == MOUSE_MOOD_CHARGING);
	const bool is_blinking = blink_allowed && ((state->now_ms % 3800U) > 3660U);

	if ((mood == MOUSE_MOOD_PETTED) || (mood == MOUSE_MOOD_HAPPY) ||
	    (mood == MOUSE_MOOD_CHARGING)) {
		draw_happy_arc_eye(ex_l, ey, eye_dark, fur_main);
		draw_happy_arc_eye(ex_r, ey, eye_dark, fur_main);
		mouse_gfx_fill_ellipse((int16_t)(cx - 38), (int16_t)(cy + 11), 10U, 6U, blush_col);
		mouse_gfx_fill_ellipse((int16_t)(cx + 38), (int16_t)(cy + 11), 10U, 6U, blush_col);
	} else if (is_blinking) {
		mouse_gfx_draw_thick_line((int16_t)(ex_l - 11), ey, (int16_t)(ex_l + 11), ey, 2U,
					  eye_dark);
		mouse_gfx_draw_thick_line((int16_t)(ex_r - 11), ey, (int16_t)(ex_r + 11), ey, 2U,
					  eye_dark);
	} else {
		const bool wide = (mood == MOUSE_MOOD_DROP) || (mood == MOUSE_MOOD_SURPRISED);
		const uint16_t eye_r = wide ? 15U : 13U;
		const mouse_color_t iris_tint = mouse_blend_color(eye_dark, accent, 140U);

		for (int side = 0; side < 2; ++side) {
			const int16_t ex = (side == 0) ? ex_l : ex_r;
			if (wide) {
				mouse_gfx_fill_circle(ex, ey, eye_r, white);
				mouse_gfx_draw_circle_ring(ex, ey, eye_r, 2U, outline);
				mouse_gfx_fill_circle((int16_t)(ex + pupil_dx),
						      (int16_t)(ey + pupil_dy), 8U, eye_dark);
				mouse_gfx_fill_circle((int16_t)(ex + pupil_dx - 3),
						      (int16_t)(ey + pupil_dy - 3), 2U, white);
			} else {
				mouse_gfx_fill_circle(ex, ey, eye_r, eye_dark);
				mouse_gfx_fill_circle((int16_t)(ex + pupil_dx / 2),
						      (int16_t)(ey + 4 + pupil_dy / 2), 8U,
						      iris_tint);
				mouse_gfx_fill_circle((int16_t)(ex + pupil_dx),
						      (int16_t)(ey + pupil_dy), 6U, eye_dark);
				mouse_gfx_fill_circle((int16_t)(ex + pupil_dx - 4),
						      (int16_t)(ey + pupil_dy - 4), 3U, white);
				mouse_gfx_fill_circle((int16_t)(ex + pupil_dx + 4),
						      (int16_t)(ey + pupil_dy + 4), 1U, white);
			}
		}

		/* Mood-specific curved eyelids & eyebrows. */
		if ((mood == MOUSE_MOOD_SLEEPY) || (mood == MOUSE_MOOD_LOW_BATT)) {
			const int16_t lid_y = (mood == MOUSE_MOOD_SLEEPY) ? (int16_t)(ey + 1)
									  : (int16_t)(ey - 4);
			for (int side = 0; side < 2; ++side) {
				const int16_t ex = (side == 0) ? ex_l : ex_r;
				for (int16_t dy = -(int16_t)eye_r; (ey + dy) <= lid_y; ++dy) {
					for (int16_t dx = -(int16_t)eye_r; dx <= (int16_t)eye_r;
					     ++dx) {
						if (((int32_t)dx * dx + (int32_t)dy * dy) <=
						    ((int32_t)eye_r * eye_r)) {
							mouse_gfx_draw_pixel((int16_t)(ex + dx),
									     (int16_t)(ey + dy),
									     fur_main);
						}
					}
				}
				mouse_gfx_draw_thick_line((int16_t)(ex - 13), lid_y,
							  (int16_t)(ex + 13), lid_y, 1U, outline);
			}
		} else if (mood == MOUSE_MOOD_ALERT) {
			mouse_gfx_draw_thick_line((int16_t)(ex_l - 12), (int16_t)(ey - 18),
						  (int16_t)(ex_l + 10), (int16_t)(ey - 12), 2U,
						  outline);
			mouse_gfx_draw_thick_line((int16_t)(ex_r + 12), (int16_t)(ey - 18),
						  (int16_t)(ex_r - 10), (int16_t)(ey - 12), 2U,
						  outline);
		}
	}

	/* Cute pink button nose + highlight. */
	mouse_gfx_fill_ellipse(cx, (int16_t)(cy + 14), 9U, 6U, nose_pink);
	mouse_gfx_fill_circle((int16_t)(cx - 3), (int16_t)(cy + 12), 2U,
			      mouse_rgb565(255, 206, 222));

	/* Expressive mouth. */
	if (mood == MOUSE_MOOD_SURPRISED) {
		mouse_gfx_fill_circle(cx, (int16_t)(cy + 28), 6U, eye_dark);
		mouse_gfx_fill_circle(cx, (int16_t)(cy + 28), 3U, nose_pink);
	} else if ((mood == MOUSE_MOOD_DROP) || (mood == MOUSE_MOOD_ALERT) ||
		   (mood == MOUSE_MOOD_LOW_BATT)) {
		mouse_gfx_draw_thick_line((int16_t)(cx - 10), (int16_t)(cy + 30), cx,
					  (int16_t)(cy + 25), 1U, outline);
		mouse_gfx_draw_thick_line(cx, (int16_t)(cy + 25), (int16_t)(cx + 10),
					  (int16_t)(cy + 30), 1U, outline);
	} else if ((mood == MOUSE_MOOD_PETTED) || (mood == MOUSE_MOOD_HAPPY)) {
		mouse_gfx_draw_line(cx, (int16_t)(cy + 20), cx, (int16_t)(cy + 24), outline);
		mouse_gfx_fill_ellipse(cx, (int16_t)(cy + 28), 11U, 6U, nose_pink);
		mouse_gfx_fill_rect((int16_t)(cx - 12), (int16_t)(cy + 22), 25U, 5U, fur_hi);
		mouse_gfx_draw_thick_line((int16_t)(cx - 12), (int16_t)(cy + 26), cx,
					  (int16_t)(cy + 28), 1U, outline);
		mouse_gfx_draw_thick_line(cx, (int16_t)(cy + 28), (int16_t)(cx + 12),
					  (int16_t)(cy + 26), 1U, outline);
	} else if ((mood == MOUSE_MOOD_THINKING) || (mood == MOUSE_MOOD_SLEEPY)) {
		mouse_gfx_draw_thick_line((int16_t)(cx - 8), (int16_t)(cy + 27),
					  (int16_t)(cx + 8), (int16_t)(cy + 27), 1U, outline);
	} else {
		/* Classic friendly mouse W-smile. */
		mouse_gfx_draw_line(cx, (int16_t)(cy + 20), cx, (int16_t)(cy + 25), outline);
		mouse_gfx_draw_thick_line((int16_t)(cx - 10), (int16_t)(cy + 26),
					  (int16_t)(cx - 4), (int16_t)(cy + 29), 1U, outline);
		mouse_gfx_draw_thick_line((int16_t)(cx - 4), (int16_t)(cy + 29), cx,
					  (int16_t)(cy + 25), 1U, outline);
		mouse_gfx_draw_thick_line(cx, (int16_t)(cy + 25), (int16_t)(cx + 4),
					  (int16_t)(cy + 29), 1U, outline);
		mouse_gfx_draw_thick_line((int16_t)(cx + 4), (int16_t)(cy + 29),
					  (int16_t)(cx + 10), (int16_t)(cy + 26), 1U, outline);
	}

	/* Delicate whiskers on both cheeks. */
	const mouse_color_t whisker_col = mouse_rgb565(132, 148, 174);
	for (int s = -1; s <= 1; s += 2) {
		const int16_t wx0 = (int16_t)(cx + s * 36);
		const int16_t wx1 = (int16_t)(cx + s * 68);
		mouse_gfx_draw_line(wx0, (int16_t)(cy + 11), wx1, (int16_t)(cy + 5), whisker_col);
		mouse_gfx_draw_line(wx0, (int16_t)(cy + 16), (int16_t)(wx1 + s * 3),
				    (int16_t)(cy + 16), whisker_col);
		mouse_gfx_draw_line(wx0, (int16_t)(cy + 21), wx1, (int16_t)(cy + 27), whisker_col);
	}

	/* Floating mood embellishments. */
	if (mood == MOUSE_MOOD_PETTED) {
		const int16_t hy = (int16_t)(48 - ((int32_t)pulse_u8(state->now_ms, 900U) * 5) / 255);
		draw_tiny_heart(192, hy, mouse_rgb565(255, 108, 168));
	} else if (mood == MOUSE_MOOD_THINKING) {
		const uint32_t step = (state->now_ms / 350U) % 4U;
		const mouse_color_t dim = mouse_blend_color(bg, accent, 90U);
		mouse_gfx_fill_circle(172, 62, 3U, (step >= 1U) ? accent : dim);
		mouse_gfx_fill_circle(182, 52, 4U, (step >= 2U) ? accent : dim);
		mouse_gfx_fill_circle(195, 42, 5U, (step >= 3U) ? accent : dim);
	} else if (mood == MOUSE_MOOD_SLEEPY) {
		const int16_t drift = (int16_t)((state->now_ms / 220U) % 8U);
		const mouse_color_t z_col = mouse_rgb565(166, 194, 255);
		mouse_gfx_draw_text(174, (int16_t)(52 - drift / 2), "z", 1U, z_col);
		mouse_gfx_draw_text(186, (int16_t)(38 - drift / 2), "Z", 2U, z_col);
	} else if (mood == MOUSE_MOOD_DROP) {
		mouse_gfx_fill_circle(190, 52, 13U, accent);
		mouse_gfx_draw_text_centered(190, 45, "!", 2U, white);
	} else if (mood == MOUSE_MOOD_CHARGING) {
		draw_bolt_icon(192, 50, accent);
	}

	/* Bottom status pill (toast overrides host pill temporarily). */
	const bool show_toast =
		time_before(state->now_ms, state->toast_until_ms) && (state->toast[0] != '\0');
	const char *pill_text = NULL;
	mouse_color_t pill_border = accent;
	if (show_toast) {
		pill_text = state->toast;
		if (state->toast_is_error) {
			pill_border = red;
		}
	} else if ((mood != state->mood) || (state->pill[0] == '\0')) {
		pill_text = mood_default_pill(mood);
	} else {
		pill_text = state->pill;
	}

	const mouse_color_t pill_bg = mouse_blend_color(bg, pill_border, 42U);
	mouse_gfx_fill_round_rect(32, 216, 176, 34, 17, pill_bg);
	mouse_gfx_draw_round_rect(32, 216, 176, 34, 17, 2, pill_border);

	const uint8_t scale = (mouse_gfx_text_width(pill_text, 2U) <= 156U) ? 2U : 1U;
	const int16_t ty = (scale == 2U) ? 226 : 230;
	mouse_gfx_draw_text_centered(120, ty, pill_text, scale, white);
}

/* --- Page 1: Live Condition & Mini-Radar --- */

static mouse_color_t range_color(uint16_t mm)
{
	if (mm < 250U) {
		return mouse_rgb565(255, 72, 78);
	}
	if (mm < 550U) {
		return mouse_rgb565(255, 184, 46);
	}
	if (mm < 1000U) {
		return mouse_rgb565(56, 214, 248);
	}
	return mouse_rgb565(64, 218, 152);
}

static void draw_radar_arc(int16_t cx, int16_t cy, int16_t radius, int octant, mouse_color_t col)
{
	/* Octant 0 = North (up, angle -90 deg -> sin64 index 48), clockwise (+8 steps per octant). */
	const int center_idx = 48 + (octant * 8);
	int16_t prev_x = 0;
	int16_t prev_y = 0;
	for (int s = -3; s <= 3; ++s) {
		const int idx = center_idx + s;
		const int16_t px = (int16_t)(cx + (((int32_t)cos64(idx) * radius) >> 8));
		const int16_t py = (int16_t)(cy + (((int32_t)sin64(idx) * radius) >> 8));
		if (s > -3) {
			mouse_gfx_draw_thick_line(prev_x, prev_y, px, py, 2U, col);
		}
		prev_x = px;
		prev_y = py;
	}
}

static void draw_page_radar(const struct mouse_console_state *state)
{
	const mouse_color_t white = mouse_rgb565(242, 246, 255);
	const mouse_color_t muted = mouse_rgb565(132, 150, 178);
	const mouse_color_t grid = mouse_rgb565(28, 42, 64);
	const mouse_color_t arena_bg = mouse_rgb565(14, 20, 34);
	const mouse_color_t amber = mouse_rgb565(255, 184, 46);
	const mouse_color_t cyan = mouse_rgb565(62, 218, 246);
	const mouse_color_t red = mouse_rgb565(255, 70, 82);
	const mouse_color_t green = mouse_rgb565(72, 232, 148);
	const bool live = state->host_linked;

	mouse_gfx_draw_text_centered(120, 24, "RADAR", 2U, live ? white : amber);

	const int16_t cx = 120;
	const int16_t cy = 116;
	const int16_t max_r = 68;

	/* Radar arena backing + concentric range rings (50, 100, 150 cm). */
	mouse_gfx_fill_circle(cx, cy, (uint16_t)(max_r + 2), arena_bg);
	mouse_gfx_draw_line((int16_t)(cx - max_r), cy, (int16_t)(cx + max_r), cy, grid);
	mouse_gfx_draw_line(cx, (int16_t)(cy - max_r), cx, (int16_t)(cy + max_r), grid);
	mouse_gfx_draw_circle_ring(cx, cy, 24U, 1U, grid);
	mouse_gfx_draw_circle_ring(cx, cy, 46U, 1U, grid);
	mouse_gfx_draw_circle_ring(cx, cy, (uint16_t)max_r, 1U, mouse_rgb565(46, 66, 98));

	/* Render obstacle/drop geometry ONLY when live telemetry is flowing. */
	if (live && state->has_lidar) {
		for (int oct = 0; oct < (int)MOUSE_CONSOLE_LIDAR_OCTS; ++oct) {
			const uint16_t mm = state->lidar_oct_mm[oct];
			if ((mm == 0U) || (mm > 1500U)) {
				continue;
			}
			const int16_t r =
				(int16_t)MOUSE_CLAMP(((int32_t)mm * max_r) / 1500, 18, max_r);
			draw_radar_arc(cx, cy, r, oct, range_color(mm));
		}
	}

	if (live && state->has_front_tof) {
		if (state->front_drop) {
			mouse_gfx_fill_round_rect((int16_t)(cx - 26), (int16_t)(cy - 34), 52, 7, 3,
						  red);
		} else {
			for (int i = 0; i < (int)MOUSE_CONSOLE_TOF_BANDS; ++i) {
				const uint16_t mm = state->front_tof_mm[i];
				if ((mm == 0U) || (mm > 1200U)) {
					continue;
				}
				const int16_t dist =
					(int16_t)MOUSE_CLAMP(((int32_t)mm * 42) / 1200, 19, 58);
				const int16_t bx = (int16_t)(cx - 22 + (i * 12));
				mouse_gfx_fill_round_rect(bx, (int16_t)(cy - dist), 9, 4, 2,
							  (mm < 300U) ? red : amber);
			}
		}
	}

	if (live && state->has_rear_tof) {
		if (state->rear_drop) {
			mouse_gfx_fill_round_rect((int16_t)(cx - 26), (int16_t)(cy + 27), 52, 7, 3,
						  red);
		} else {
			for (int i = 0; i < (int)MOUSE_CONSOLE_TOF_BANDS; ++i) {
				const uint16_t mm = state->rear_tof_mm[i];
				if ((mm == 0U) || (mm > 1200U)) {
					continue;
				}
				const int16_t dist =
					(int16_t)MOUSE_CLAMP(((int32_t)mm * 42) / 1200, 19, 58);
				const int16_t bx = (int16_t)(cx - 22 + (i * 12));
				mouse_gfx_fill_round_rect(bx, (int16_t)(cy + dist - 4), 9, 4, 2,
							  (mm < 300U) ? red : cyan);
			}
		}
	}

	/* Top-down Mouse chassis icon at radar center. */
	const mouse_color_t wheel_col = mouse_rgb565(74, 88, 112);
	mouse_gfx_fill_rect((int16_t)(cx - 14), (int16_t)(cy - 11), 4, 8, wheel_col);
	mouse_gfx_fill_rect((int16_t)(cx + 10), (int16_t)(cy - 11), 4, 8, wheel_col);
	mouse_gfx_fill_rect((int16_t)(cx - 14), (int16_t)(cy + 3), 4, 8, wheel_col);
	mouse_gfx_fill_rect((int16_t)(cx + 10), (int16_t)(cy + 3), 4, 8, wheel_col);
	mouse_gfx_fill_round_rect((int16_t)(cx - 11), (int16_t)(cy - 14), 22, 28, 6,
				  mouse_rgb565(52, 70, 102));
	mouse_gfx_draw_round_rect((int16_t)(cx - 11), (int16_t)(cy - 14), 22, 28, 6, 1,
				  live ? white : muted);
	mouse_gfx_fill_triangle(cx, (int16_t)(cy - 10), (int16_t)(cx - 5), (int16_t)(cy - 2),
				(int16_t)(cx + 5), (int16_t)(cy - 2), live ? green : amber);

	if (!live) {
		const char *badge = state->host_ever_linked ? "OFFLINE" : "NO LINK";
		mouse_gfx_fill_round_rect((int16_t)(cx - 46), (int16_t)(cy + 30), 92, 22, 11,
					  mouse_rgb565(52, 34, 14));
		mouse_gfx_draw_round_rect((int16_t)(cx - 46), (int16_t)(cy + 30), 92, 22, 11, 1,
					  amber);
		mouse_gfx_draw_text_centered(cx, (int16_t)(cy + 38), badge, 1U, amber);
	}

	/* Front / Rear distance chips (y = 194): distinguish unknown/stale from confirmed clear. */
	char f_buf[12];
	char r_buf[12];
	mouse_color_t f_col = muted;
	mouse_color_t r_col = muted;

	if (!live || !state->has_front_tof) {
		snprintf(f_buf, sizeof(f_buf), "F:--");
	} else if (state->front_drop) {
		snprintf(f_buf, sizeof(f_buf), "F:DROP");
		f_col = red;
	} else if (state->front_low_mm > 0U) {
		snprintf(f_buf, sizeof(f_buf), "F:%ucm",
			 (unsigned int)((state->front_low_mm + 5U) / 10U));
		f_col = (state->front_low_mm < 300U) ? red : amber;
	} else {
		snprintf(f_buf, sizeof(f_buf), "F:CLR");
		f_col = green;
	}

	if (!live || !state->has_rear_tof) {
		snprintf(r_buf, sizeof(r_buf), "R:--");
	} else if (state->rear_drop) {
		snprintf(r_buf, sizeof(r_buf), "R:DROP");
		r_col = red;
	} else if (state->rear_low_mm > 0U) {
		snprintf(r_buf, sizeof(r_buf), "R:%ucm",
			 (unsigned int)((state->rear_low_mm + 5U) / 10U));
		r_col = (state->rear_low_mm < 300U) ? red : cyan;
	} else {
		snprintf(r_buf, sizeof(r_buf), "R:CLR");
		r_col = green;
	}

	mouse_gfx_draw_text_centered(72, 194, f_buf, 2U, f_col);
	mouse_gfx_draw_text_centered(168, 194, r_buf, 2U, r_col);

	/* Battery + temp + tether strip (y = 218..244). */
	char batt_buf[24];
	if (!live) {
		snprintf(batt_buf, sizeof(batt_buf), "%s",
			 state->host_ever_linked ? "LINK LOST" : "NO TELEM");
	} else if (state->has_batt && (state->batt_mv > 0U)) {
		const unsigned int vw = state->batt_mv / 1000U;
		const unsigned int vd = (state->batt_mv % 1000U) / 100U;
		if (state->soc_pct >= 0) {
			snprintf(batt_buf, sizeof(batt_buf), "%u.%uV %d%%", vw, vd,
				 (int)state->soc_pct);
		} else {
			snprintf(batt_buf, sizeof(batt_buf), "%u.%uV", vw, vd);
		}
	} else {
		snprintf(batt_buf, sizeof(batt_buf), "BATT --");
	}
	mouse_gfx_draw_text_centered(120, 218, batt_buf, 2U, live ? white : amber);

	char sub_buf[28];
	if (!live) {
		snprintf(sub_buf, sizeof(sub_buf), "WAITING FOR HOST");
		mouse_gfx_draw_text_centered(120, 240, sub_buf, 1U, muted);
	} else {
		const char *mode_str = !state->has_tether        ? "ONLINE"
				       : state->tether_unknown   ? "TETHER?"
				       : state->charging         ? "CHARGING"
				       : state->tether_connected ? "TETHERED"
								 : "FREE";
		if (state->cpu_temp_c > -100) {
			snprintf(sub_buf, sizeof(sub_buf), "%dC  %s", (int)state->cpu_temp_c,
				 mode_str);
		} else {
			snprintf(sub_buf, sizeof(sub_buf), "%s", mode_str);
		}
		mouse_gfx_draw_text_centered(
			120, 240, sub_buf, 1U,
			(state->has_tether && (state->tether_connected || state->tether_unknown))
				? amber
				: muted);
	}
}

/* --- Page 2: Touch Controls --- */

static void draw_button(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t r,
			mouse_color_t fill, mouse_color_t border, const char *label, bool pressed)
{
	const mouse_color_t white = mouse_rgb565(250, 252, 255);
	const mouse_color_t bg = pressed ? mouse_blend_color(fill, white, 55U) : fill;
	mouse_gfx_fill_round_rect(x, y, w, h, r, bg);
	mouse_gfx_draw_round_rect(x, y, w, h, r, 2U, border);
	mouse_gfx_draw_text_centered((int16_t)(x + (int16_t)(w / 2U)),
				     (int16_t)(y + (int16_t)(h / 2U) - 7), label, 2U, white);
}

static void draw_page_controls(const struct mouse_console_state *state)
{
	const mouse_color_t white = mouse_rgb565(248, 250, 255);
	const bool has_toast =
		time_before(state->now_ms, state->toast_until_ms) && (state->toast[0] != '\0');
	const mouse_color_t hdr_col = !has_toast           ? white
				      : state->toast_is_error ? mouse_rgb565(255, 88, 96)
							      : mouse_rgb565(255, 224, 96);
	mouse_gfx_draw_text_centered(120, 24, has_toast ? state->toast : "CONTROLS", 2U, hdr_col);

	const bool press_ok = state->touch_down && !state->touch_cancelled &&
			      (state->touch_origin_page == MOUSE_PAGE_CONTROLS);
	const bool p_stop = press_ok && (state->touch_origin_ctrl == MOUSE_CTRL_STOP) &&
			    point_in_rect(state->touch_x, state->touch_y, BTN_X, BTN_STOP_Y, BTN_W,
					  BTN_H);
	const bool p_unplug = press_ok && (state->touch_origin_ctrl == MOUSE_CTRL_UNPLUGGED) &&
			      point_in_rect(state->touch_x, state->touch_y, BTN_X, BTN_UNPLUG_Y,
					    BTN_W, BTN_H);
	const bool p_cruise = press_ok && (state->touch_origin_ctrl == MOUSE_CTRL_CRUISE) &&
			      point_in_rect(state->touch_x, state->touch_y, BTN_X, BTN_CRUISE_Y,
					    BTN_W, BTN_H);

	draw_button(BTN_X, BTN_STOP_Y, BTN_W, BTN_H, 14U, mouse_rgb565(156, 26, 38),
		    mouse_rgb565(255, 92, 102), "STOP", p_stop);
	draw_button(BTN_X, BTN_UNPLUG_Y, BTN_W, BTN_H, 14U, mouse_rgb565(18, 86, 94),
		    mouse_rgb565(60, 226, 214), "UNPLUGGED", p_unplug);
	draw_button(BTN_X, BTN_CRUISE_Y, BTN_W, BTN_H, 14U, mouse_rgb565(26, 68, 146),
		    mouse_rgb565(88, 178, 255), "CRUISE", p_cruise);

	/* Hold-2s Power Off button with smooth horizontal progress fill. */
	const mouse_color_t pwr_bg = mouse_rgb565(64, 38, 18);
	const mouse_color_t pwr_border = mouse_rgb565(255, 168, 48);
	const mouse_color_t pwr_fill = mouse_rgb565(228, 72, 38);
	mouse_gfx_fill_round_rect(BTN_PWROFF_X, BTN_PWROFF_Y, BTN_PWROFF_W, BTN_PWROFF_H, 18U,
				  pwr_bg);
	if (state->poweroff_hold_pct > 0U) {
		const uint16_t fill_w =
			(uint16_t)(((uint32_t)(BTN_PWROFF_W - 6U) * state->poweroff_hold_pct) /
				   100U);
		if (fill_w >= 8U) {
			mouse_gfx_fill_round_rect((int16_t)(BTN_PWROFF_X + 3),
						  (int16_t)(BTN_PWROFF_Y + 3), fill_w,
						  (uint16_t)(BTN_PWROFF_H - 6U), 15U, pwr_fill);
		}
	}
	mouse_gfx_draw_round_rect(BTN_PWROFF_X, BTN_PWROFF_Y, BTN_PWROFF_W, BTN_PWROFF_H, 18U, 2U,
				  pwr_border);

	const char *pwr_label = state->poweroff_fired     ? "POWER OFF!"
				: state->poweroff_holding ? "HOLDING..."
							  : "HOLD: PWR OFF";
	mouse_gfx_draw_text_centered(120, (int16_t)(BTN_PWROFF_Y + 16), pwr_label, 2U, white);
}

/* --- Page 3: Last Thought / Sentiment --- */

static int draw_wrapped_text(int16_t x, int16_t y, uint16_t max_w, uint8_t scale, uint8_t max_lines,
			     const char *text, mouse_color_t color, bool dry_run)
{
	const uint16_t char_step = (uint16_t)(6U * scale);
	const uint16_t line_h = (uint16_t)((9U * scale) + 2U);
	const size_t max_chars = (char_step > 0U) ? (size_t)(max_w / char_step) : 1U;
	const char *p = text;
	int lines = 0;

	while ((*p != '\0') && (lines < (int)max_lines)) {
		while (*p == ' ') {
			++p;
		}
		if (*p == '\0') {
			break;
		}

		size_t len = 0U;
		size_t last_space = 0U;
		while ((p[len] != '\0') && (len < max_chars)) {
			if (p[len] == ' ') {
				last_space = len;
			}
			++len;
		}
		if ((p[len] != '\0') && (p[len] != ' ') && (last_space > 0U)) {
			len = last_space;
		}

		if (!dry_run) {
			char line_buf[48];
			const size_t copy_len = MOUSE_MIN(len, sizeof(line_buf) - 1U);
			memcpy(line_buf, p, copy_len);
			line_buf[copy_len] = '\0';
			mouse_gfx_draw_text(x, (int16_t)(y + (lines * (int)line_h)), line_buf,
					    scale, color);
		}
		p += len;
		++lines;
	}
	return (*p == '\0') ? lines : -1;
}

static void draw_page_thought(const struct mouse_console_state *state, mouse_color_t accent)
{
	const enum mouse_mood mood = mouse_ui_effective_mood(state);
	const mouse_color_t bg = mouse_rgb565(10, 14, 24);
	const mouse_color_t card_bg = mouse_rgb565(18, 25, 42);
	const mouse_color_t white = mouse_rgb565(244, 248, 255);
	const mouse_color_t muted = mouse_rgb565(132, 150, 178);

	mouse_gfx_draw_text_centered(120, 24, "THOUGHT", 2U, white);

	/* Mood pill at y = 46..66. */
	const char *m_label = mood_default_pill(mood);
	const uint16_t pill_w = (uint16_t)MOUSE_CLAMP((int)mouse_gfx_text_width(m_label, 1U) + 28,
						      84, 156);
	const int16_t pill_x = (int16_t)(120 - (int16_t)(pill_w / 2U));
	mouse_gfx_fill_round_rect(pill_x, 46, pill_w, 20, 10, mouse_blend_color(bg, accent, 48U));
	mouse_gfx_draw_round_rect(pill_x, 46, pill_w, 20, 10, 1, accent);
	mouse_gfx_fill_circle((int16_t)(pill_x + 12), 56, 3U, accent);
	mouse_gfx_draw_text((int16_t)(pill_x + 20), 53, m_label, 1U, white);

	/* Rounded thought card (y = 74..220). */
	mouse_gfx_fill_round_rect(18, 74, 204, 146, 18, card_bg);
	mouse_gfx_draw_round_rect(18, 74, 204, 146, 18, 2,
				  mouse_blend_color(card_bg, accent, 140U));

	const char *body = (state->thought[0] != '\0')
				   ? state->thought
				   : "Quietly watching the room and waiting for the next mission.";

	/* Use crisp scale 2 if it fits in 6 lines, otherwise cleanly fall back to scale 1. */
	if (draw_wrapped_text(28, 86, 184U, 2U, 6U, body, white, true) >= 0) {
		(void)draw_wrapped_text(28, 86, 184U, 2U, 6U, body, white, false);
	} else {
		(void)draw_wrapped_text(28, 86, 184U, 1U, 11U, body, white, false);
	}

	const bool has_toast =
		time_before(state->now_ms, state->toast_until_ms) && (state->toast[0] != '\0');
	mouse_gfx_draw_text_centered(120, 234, has_toast ? state->toast : "SWIPE < >   TAP CARD",
				     1U, has_toast ? accent : muted);
}

/* --- Page 4: IMU Lab (Avionics Artificial Horizon + 250 Hz Vibration Seismograph) --- */

static const char *bump_banner_label(enum mouse_bump_dir dir)
{
	switch (dir) {
	case MOUSE_BUMP_FRONT:
		return "BUMP FRONT";
	case MOUSE_BUMP_REAR:
		return "BUMP REAR";
	case MOUSE_BUMP_LEFT:
		return "BUMP LEFT";
	case MOUSE_BUMP_RIGHT:
		return "BUMP RIGHT";
	case MOUSE_BUMP_VERT:
		return "BUMP TOP";
	case MOUSE_BUMP_NONE:
	default:
		return "BUMP!";
	}
}

static void draw_page_imu(const struct mouse_console_state *state)
{
	const mouse_color_t white = mouse_rgb565(244, 248, 255);
	const mouse_color_t muted = mouse_rgb565(132, 150, 178);
	const mouse_color_t bg = mouse_rgb565(10, 14, 24);
	const mouse_color_t sky_col = mouse_rgb565(24, 92, 172);
	const mouse_color_t earth_col = mouse_rgb565(112, 66, 28);
	const mouse_color_t horizon_col = mouse_rgb565(102, 236, 255);
	const mouse_color_t reticle_col = mouse_rgb565(255, 196, 48);
	const mouse_color_t green = mouse_rgb565(72, 232, 148);
	const mouse_color_t cyan = mouse_rgb565(56, 214, 248);
	const mouse_color_t amber = mouse_rgb565(255, 184, 46);
	const mouse_color_t red = mouse_rgb565(255, 72, 82);

	const struct mouse_imu_snapshot *im = &state->imu;
	const bool live = im->valid;

	/* Header + gyro calibration lock dot. */
	mouse_gfx_draw_text_centered(112, 24, "IMU LAB", 2U, live ? white : amber);
	mouse_gfx_fill_circle(172, 31, 4U,
			      !live ? red : (im->gyro_cal_locked ? green : amber));
	mouse_gfx_draw_text(180, 28, "CAL", 1U, live && im->gyro_cal_locked ? green : muted);

	/* Circular Artificial Horizon dial (cx=120, cy=96, r=46). */
	const int16_t cx = 120;
	const int16_t cy = 96;
	const int16_t r = 46;
	const int32_t r2 = (int32_t)r * r;

	if (!live) {
		mouse_gfx_fill_circle(cx, cy, (uint16_t)r, mouse_rgb565(18, 26, 42));
		mouse_gfx_draw_circle_ring(cx, cy, (uint16_t)(r + 2), 2U, amber);
		mouse_gfx_draw_text_centered(cx, (int16_t)(cy - 7), "NO IMU", 2U, amber);
	} else {
		/*
		 * 3D singularity-free ADI projection directly from the Q14 unit world-UP vector
		 * (ux=+nose/top, uy=+starboard/right, uz=+belly/into-screen).
		 * Continuous across roll +/-90 deg and inverted pitch +/-180 deg with zero trig.
		 */
		int32_t ux = im->grav_x_q14;
		int32_t uy = im->grav_y_q14;
		int32_t uz = im->grav_z_q14;
		if ((ux == 0) && (uy == 0) && (uz == 0)) {
			uz = -MOUSE_IMU_GRAV_ONE;
		}
		const int32_t df = 40; /* Perspective focal depth (~45 deg at dial rim) */
		const uint32_t grad_sq = (uint32_t)((int64_t)uy * uy + (int64_t)uz * uz);
		const int32_t grad = (int32_t)mouse_imu_isqrt32(grad_sq);
		const bool draw_lines = (grad >= 4096);
		const int32_t horiz_half = (grad * 3) / 2;
		const int32_t tick_center = grad * 11; /* ~15 deg pitch ladder bars */
		const int32_t tick_half = grad / 2;
		const int32_t lat_limit = grad * 12;

		for (int16_t dy = -r; dy <= r; ++dy) {
			const int32_t dy2 = (int32_t)dy * dy;
			const int32_t base_elev = (df * ux) + ((int32_t)dy * uz);
			const int32_t base_lat = (int32_t)dy * uy;
			for (int16_t dx = -r; dx <= r; ++dx) {
				if (((int32_t)dx * dx + dy2) > r2) {
					continue;
				}
				const int32_t elev = base_elev + ((int32_t)dx * uy);
				mouse_color_t c = (elev >= 0) ? sky_col : earth_col;
				if (draw_lines) {
					const int32_t ae = (elev < 0) ? -elev : elev;
					if (ae <= horiz_half) {
						c = horizon_col;
					} else {
						const int32_t td = abs(ae - tick_center);
						if (td <= tick_half) {
							const int32_t lat =
								base_lat - ((int32_t)dx * uz);
							if (abs(lat) <= lat_limit) {
								c = mouse_blend_color(c, white,
										      140U);
							}
						}
					}
				}
				mouse_gfx_draw_pixel((int16_t)(cx + dx), (int16_t)(cy + dy), c);
			}
		}

		/* Dial outer ring + fixed center Mouse/aircraft reticle wings. */
		mouse_gfx_draw_circle_ring(cx, cy, (uint16_t)(r + 2), 2U,
					   mouse_rgb565(84, 118, 162));
		mouse_gfx_fill_rect((int16_t)(cx - 22), (int16_t)(cy - 1), 15U, 3U, reticle_col);
		mouse_gfx_fill_rect((int16_t)(cx + 8), (int16_t)(cy - 1), 15U, 3U, reticle_col);
		mouse_gfx_fill_rect((int16_t)(cx - 9), cy, 3U, 6U, reticle_col);
		mouse_gfx_fill_rect((int16_t)(cx + 7), cy, 3U, 6U, reticle_col);
		mouse_gfx_fill_circle(cx, cy, 3U, reticle_col);
	}

	/* Attitude readout (P & R in degrees) + horizontal yaw-rate indicator. */
	char att_buf[28];
	if (live) {
		const int p_abs = abs((int)im->pitch_ddeg);
		const int r_abs = abs((int)im->roll_ddeg);
		snprintf(att_buf, sizeof(att_buf), "P:%c%d.%d  R:%c%d.%d",
			 (im->pitch_ddeg < 0) ? '-' : '+', p_abs / 10, p_abs % 10,
			 (im->roll_ddeg < 0) ? '-' : '+', r_abs / 10, r_abs % 10);
	} else {
		snprintf(att_buf, sizeof(att_buf), "P:--.-  R:--.-");
	}
	mouse_gfx_draw_text_centered(120, 148, att_buf, 1U, white);

	/* Centered yaw-rate bar at y = 160 (full bar = +/-180 dps). */
	mouse_gfx_fill_round_rect(42, 159, 156, 6, 3, mouse_rgb565(24, 34, 54));
	mouse_gfx_fill_rect(119, 158, 2U, 8U, muted);
	if (live) {
		const int32_t yaw_px = MOUSE_CLAMP(((int32_t)im->yaw_ddps * 74) / 1800, -74, 74);
		if (yaw_px > 0) {
			mouse_gfx_fill_round_rect(120, 159, (uint16_t)yaw_px, 6U, 2U, cyan);
		} else if (yaw_px < 0) {
			mouse_gfx_fill_round_rect((int16_t)(120 + yaw_px), 159,
						  (uint16_t)(-yaw_px), 6U, 2U, cyan);
		}
	}

	/* Live 250 Hz vibration seismograph box (x=22..218, y=170..214, 48 samples @ 4 px). */
	const int16_t gx = 22;
	const int16_t gy = 170;
	const uint16_t gw = 196;
	const uint16_t gh = 44;
	mouse_gfx_fill_round_rect(gx, gy, gw, gh, 10U, mouse_rgb565(14, 20, 34));
	mouse_gfx_draw_round_rect(gx, gy, gw, gh, 10U, 1U, mouse_rgb565(44, 64, 96));
	/* Subtle rough-threshold dashed line (~100 mg -> 1/4 height). */
	mouse_gfx_draw_line((int16_t)(gx + 4), (int16_t)(gy + gh - 12), (int16_t)(gx + gw - 5),
			    (int16_t)(gy + gh - 12), mouse_rgb565(28, 42, 66));

	if (live) {
		for (size_t i = 0U; i < MOUSE_IMU_HIST_LEN; ++i) {
			const uint16_t mg = im->vib_hist_mg[i];
			const uint16_t bar_h =
				(uint16_t)MOUSE_CLAMP(((uint32_t)mg * (gh - 8U)) / 400U, 1U,
						      gh - 8U);
			const mouse_color_t col = (mg >= 280U) ? red
						  : (mg >= 95U) ? amber
						  : (mg >= 25U) ? cyan
								: green;
			const int16_t bx = (int16_t)(gx + 3 + ((int16_t)i * 4));
			const int16_t by = (int16_t)(gy + (int16_t)gh - 4 - (int16_t)bar_h);
			mouse_gfx_fill_rect(bx, by, 3U, bar_h, col);
		}
	}

	/* Bottom surface / directional bump pill (y=222..252). */
	char pill_buf[24];
	mouse_color_t pill_col = green;
	if (!live) {
		snprintf(pill_buf, sizeof(pill_buf), "IMU OFFLINE");
		pill_col = amber;
	} else if (im->surface == MOUSE_SURF_BUMP) {
		snprintf(pill_buf, sizeof(pill_buf), "%s", bump_banner_label(im->last_bump_dir));
		pill_col = red;
	} else if (im->surface == MOUSE_SURF_LIFTED) {
		snprintf(pill_buf, sizeof(pill_buf), "LIFTED!");
		pill_col = amber;
	} else if (im->surface == MOUSE_SURF_ROUGH) {
		snprintf(pill_buf, sizeof(pill_buf), "ROUGH %uMG", (unsigned int)im->vib_rms_mg);
		pill_col = amber;
	} else if (im->surface == MOUSE_SURF_SMOOTH) {
		snprintf(pill_buf, sizeof(pill_buf), "SMOOTH %uMG", (unsigned int)im->vib_rms_mg);
		pill_col = cyan;
	} else {
		snprintf(pill_buf, sizeof(pill_buf), "STILL %uMG", (unsigned int)im->vib_rms_mg);
		pill_col = green;
	}

	mouse_gfx_fill_round_rect(28, 222, 184, 30, 15U, mouse_blend_color(bg, pill_col, 44U));
	mouse_gfx_draw_round_rect(28, 222, 184, 30, 15U, 2U, pill_col);
	const uint8_t pscale = (mouse_gfx_text_width(pill_buf, 2U) <= 164U) ? 2U : 1U;
	mouse_gfx_draw_text_centered(120, (pscale == 2U) ? 230 : 234, pill_buf, pscale, white);
}

/* --- Page 5: 104x104 16-Color Map & Sketch Canvas (2x crisp = 208x208) --- */

static void draw_page_canvas(const struct mouse_console_state *state, mouse_color_t accent)
{
	const mouse_color_t bg = mouse_rgb565(10, 14, 24);
	const mouse_color_t white = mouse_rgb565(240, 246, 255);
	const mouse_color_t muted = mouse_rgb565(150, 174, 204);
	const mouse_color_t amber = mouse_rgb565(255, 184, 46);
	const mouse_color_t red = mouse_rgb565(255, 72, 82);

	struct mouse_canvas_view view;
	mouse_canvas_get_active(&view);

	const char *title = (view.has_image && (view.title[0] != '\0')) ? view.title : "MAP / SKETCH";
	mouse_gfx_draw_text_centered(120, 25, title, 1U, white);

	/* 208x208 viewport at (16, 40) sits strictly inside the 36 px rounded glass corners. */
	const mouse_color_t border = (state->host_linked && state->host_shutdown)
					     ? red
					     : mouse_blend_color(bg, accent, 140U);
	mouse_gfx_draw_rect(15, 39, 210U, 210U, border);
	if (view.has_image) {
		mouse_gfx_blit_indexed4_2x(16, 40, MOUSE_CANVAS_W, MOUSE_CANVAS_H, view.pixels,
					   view.palette);
	} else {
		mouse_gfx_fill_rect(16, 40, 208U, 208U, mouse_rgb565(14, 20, 34));
		mouse_gfx_draw_text_centered(120, 126, "NO MAP OR SKETCH", 1U, muted);
		mouse_gfx_draw_text_centered(120, 144, "NAVIGATE OR SEND ART", 1U,
					     mouse_rgb565(96, 120, 152));
	}

	/*
	 * Safety & local-hazard visibility priority on Canvas footer:
	 *   shutdown > host lift > front/rear drop > active local toast (LIFTED!/WHOA!/err)
	 *   > canvas subtitle > battery.
	 */
	const enum mouse_mood mood = mouse_ui_effective_mood(state);
	const bool has_local_toast = (state->toast_until_ms != 0U) &&
				     time_before(state->now_ms, state->toast_until_ms) &&
				     (state->toast[0] != '\0');
	if (state->host_linked && state->host_shutdown) {
		mouse_gfx_fill_round_rect(36, 252, 168, 18, 9U, mouse_blend_color(bg, red, 96U));
		mouse_gfx_draw_text_centered(120, 257, "POWERING OFF", 1U, white);
	} else if (state->host_linked && state->host_lifted) {
		mouse_gfx_fill_round_rect(48, 252, 144, 18, 9U, mouse_blend_color(bg, amber, 60U));
		mouse_gfx_draw_text_centered(120, 257, "LIFTED!", 1U, amber);
	} else if (state->host_linked &&
		   ((mood == MOUSE_MOOD_DROP) || state->front_drop || state->rear_drop)) {
		const char *drop_msg = (state->front_drop && !state->rear_drop) ? "FRONT DROP!"
				       : (state->rear_drop && !state->front_drop) ? "REAR DROP!"
										  : "DROP ALERT!";
		mouse_gfx_fill_round_rect(48, 252, 144, 18, 9U, mouse_blend_color(bg, red, 64U));
		mouse_gfx_draw_text_centered(120, 257, drop_msg, 1U, white);
	} else if (has_local_toast) {
		const mouse_color_t pill_col = state->toast_is_error ? red : amber;
		const mouse_color_t txt_col = state->toast_is_error ? white : amber;
		mouse_gfx_fill_round_rect(42, 252, 156, 18, 9U,
					  mouse_blend_color(bg, pill_col, 64U));
		mouse_gfx_draw_text_centered(120, 257, state->toast, 1U, txt_col);
	} else if (view.has_image && (view.subtitle[0] != '\0')) {
		mouse_gfx_draw_text_centered(120, 256, view.subtitle, 1U, muted);
	} else if (state->host_linked && state->has_batt && (state->batt_mv > 0U)) {
		char batt_buf[24];
		snprintf(batt_buf, sizeof(batt_buf), "%u.%uV %d%%", state->batt_mv / 1000U,
			 (state->batt_mv % 1000U) / 100U,
			 (state->soc_pct >= 0) ? (int)state->soc_pct : 0);
		mouse_gfx_draw_text_centered(120, 256, batt_buf, 1U, muted);
	}
}

void mouse_ui_render(const struct mouse_console_state *state)
{
	if (state == NULL) {
		return;
	}
	const enum mouse_mood mood = mouse_ui_effective_mood(state);
	const mouse_color_t accent = mood_accent(mood);

	draw_bezel_and_dots(state, accent);

	switch (state->page) {
	case MOUSE_PAGE_RADAR:
		draw_page_radar(state);
		break;
	case MOUSE_PAGE_CONTROLS:
		draw_page_controls(state);
		break;
	case MOUSE_PAGE_THOUGHT:
		draw_page_thought(state, accent);
		break;
	case MOUSE_PAGE_IMU:
		draw_page_imu(state);
		break;
	case MOUSE_PAGE_CANVAS:
		draw_page_canvas(state, accent);
		break;
	case MOUSE_PAGE_FACE:
	default:
		draw_page_face(state, accent);
		break;
	}
}

void mouse_ui_render_bootloader(void)
{
	const mouse_color_t bg = mouse_rgb565(12, 16, 28);
	const mouse_color_t accent = mouse_rgb565(96, 196, 255);
	const mouse_color_t white = mouse_rgb565(245, 250, 255);

	mouse_gfx_clear(bg);
	mouse_gfx_draw_round_rect(3, 3, 234, 274, 36, 4, accent);
	mouse_gfx_draw_text_centered(120, 108, "USB UF2", 3U, accent);
	mouse_gfx_draw_text_centered(120, 146, "BOOTLOADER", 2U, white);
	mouse_gfx_draw_text_centered(120, 184, "RPI-RP2 READY", 1U, mouse_rgb565(150, 174, 204));
}
