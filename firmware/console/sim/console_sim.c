/*
 * Native host unit tests and PNG preview generator for the Mouse RP2040 console.
 * Zero external libraries: includes a minimal uncompressed PNG writer.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "chiptune.h"
#include "console_canvas.h"
#include "console_link.h"
#include "console_proto.h"
#include "console_state.h"
#include "console_ui.h"
#include "graphics.h"
#include "graphics_raster.h"
#include "imu_filter.h"
#include "mod_demo_data.h"
#include "mod_player.h"
#include "voice_synth.h"

/* --- Minimal Zero-Dependency Uncompressed RGB24 PNG Writer --- */

static uint32_t crc32_update(uint32_t crc, const uint8_t *buf, size_t len)
{
	for (size_t i = 0U; i < len; ++i) {
		crc ^= buf[i];
		for (int b = 0; b < 8; ++b) {
			crc = (crc & 1U) ? ((crc >> 1) ^ 0xedb88320U) : (crc >> 1);
		}
	}
	return crc;
}

static void put_be32(uint8_t *dst, uint32_t v)
{
	dst[0] = (uint8_t)((v >> 24) & 0xffU);
	dst[1] = (uint8_t)((v >> 16) & 0xffU);
	dst[2] = (uint8_t)((v >> 8) & 0xffU);
	dst[3] = (uint8_t)(v & 0xffU);
}

static bool write_png_chunk(FILE *fp, const char type[4], const uint8_t *data, uint32_t len)
{
	uint8_t hdr[8];
	put_be32(hdr, len);
	memcpy(&hdr[4], type, 4U);
	if (fwrite(hdr, 1U, 8U, fp) != 8U) {
		return false;
	}
	if ((len > 0U) && (fwrite(data, 1U, len, fp) != len)) {
		return false;
	}
	uint32_t crc = crc32_update(0xffffffffU, (const uint8_t *)type, 4U);
	if (len > 0U) {
		crc = crc32_update(crc, data, len);
	}
	crc ^= 0xffffffffU;
	uint8_t crc_buf[4];
	put_be32(crc_buf, crc);
	return fwrite(crc_buf, 1U, 4U, fp) == 4U;
}

static bool save_rgb24_png(const char *path, uint32_t w, uint32_t h, const uint8_t *rgb)
{
	FILE *fp = fopen(path, "wb");
	if (fp == NULL) {
		perror(path);
		return false;
	}

	static const uint8_t sig[8] = {137, 80, 78, 71, 13, 10, 26, 10};
	if (fwrite(sig, 1U, sizeof(sig), fp) != sizeof(sig)) {
		fclose(fp);
		return false;
	}

	uint8_t ihdr[13];
	put_be32(&ihdr[0], w);
	put_be32(&ihdr[4], h);
	ihdr[8] = 8U;
	ihdr[9] = 2U;
	ihdr[10] = 0U;
	ihdr[11] = 0U;
	ihdr[12] = 0U;
	if (!write_png_chunk(fp, "IHDR", ihdr, sizeof(ihdr))) {
		fclose(fp);
		return false;
	}

	const size_t row_raw = 1U + ((size_t)w * 3U);
	const size_t raw_total = row_raw * (size_t)h;
	const size_t num_blocks = (raw_total + 65534U) / 65535U;
	const size_t zlib_cap = 2U + (num_blocks * 5U) + raw_total + 4U;

	uint8_t *raw = (uint8_t *)malloc(raw_total);
	uint8_t *zbuf = (uint8_t *)malloc(zlib_cap);
	if ((raw == NULL) || (zbuf == NULL)) {
		free(raw);
		free(zbuf);
		fclose(fp);
		return false;
	}

	for (uint32_t y = 0U; y < h; ++y) {
		raw[(size_t)y * row_raw] = 0U;
		memcpy(&raw[((size_t)y * row_raw) + 1U], &rgb[(size_t)y * (size_t)w * 3U],
		       (size_t)w * 3U);
	}

	size_t zpos = 0U;
	zbuf[zpos++] = 0x78U;
	zbuf[zpos++] = 0x01U;

	uint32_t s1 = 1U;
	uint32_t s2 = 0U;
	size_t off = 0U;
	while (off < raw_total) {
		const size_t chunk = ((raw_total - off) > 65535U) ? 65535U : (raw_total - off);
		const bool final_blk = (off + chunk) >= raw_total;
		const uint16_t len16 = (uint16_t)chunk;
		const uint16_t nlen16 = (uint16_t)(~len16);

		zbuf[zpos++] = final_blk ? 0x01U : 0x00U;
		zbuf[zpos++] = (uint8_t)(len16 & 0xffU);
		zbuf[zpos++] = (uint8_t)((len16 >> 8) & 0xffU);
		zbuf[zpos++] = (uint8_t)(nlen16 & 0xffU);
		zbuf[zpos++] = (uint8_t)((nlen16 >> 8) & 0xffU);
		memcpy(&zbuf[zpos], &raw[off], chunk);
		zpos += chunk;

		for (size_t i = 0U; i < chunk; ++i) {
			s1 = (s1 + raw[off + i]) % 65521U;
			s2 = (s2 + s1) % 65521U;
		}
		off += chunk;
	}
	put_be32(&zbuf[zpos], (s2 << 16) | s1);
	zpos += 4U;

	const bool ok = write_png_chunk(fp, "IDAT", zbuf, (uint32_t)zpos) &&
			write_png_chunk(fp, "IEND", NULL, 0U);
	free(raw);
	free(zbuf);
	fclose(fp);
	return ok;
}

static void unpack_framebuffer_rgb24(uint8_t *dst_rgb)
{
	for (uint16_t y = 0U; y < MOUSE_GFX_HEIGHT; ++y) {
		for (uint16_t x = 0U; x < MOUSE_GFX_WIDTH; ++x) {
			const mouse_color_t c = mouse_gfx_raster_get_pixel(x, y);
			const uint8_t r5 = (uint8_t)((c >> 11) & 0x1fU);
			const uint8_t g6 = (uint8_t)((c >> 5) & 0x3fU);
			const uint8_t b5 = (uint8_t)(c & 0x1fU);
			const size_t idx = (((size_t)y * MOUSE_GFX_WIDTH) + x) * 3U;
			dst_rgb[idx + 0U] = (uint8_t)((r5 << 3) | (r5 >> 2));
			dst_rgb[idx + 1U] = (uint8_t)((g6 << 2) | (g6 >> 4));
			dst_rgb[idx + 2U] = (uint8_t)((b5 << 3) | (b5 >> 2));
		}
	}
}

static bool save_framebuffer_png(const char *path)
{
	uint8_t rgb[MOUSE_GFX_WIDTH * MOUSE_GFX_HEIGHT * 3U];
	unpack_framebuffer_rgb24(rgb);
	return save_rgb24_png(path, MOUSE_GFX_WIDTH, MOUSE_GFX_HEIGHT, rgb);
}

static uint32_t framebuffer_checksum(void)
{
	return crc32_update(0xffffffffU, mouse_gfx_raster_bytes(), mouse_gfx_raster_byte_count()) ^
	       0xffffffffU;
}

/* --- Unit Tests --- */

static void test_protocol(void)
{
	struct mouse_console_state st;
	struct mouse_proto_result res;
	mouse_ui_init(&st);

	const char *full_line =
		"{\"mood\":\"exploring\",\"pill\":\"cruising\",\"txt\":\"Checking behind \\\"box\\\"\\nnow!\","
		"\"batt_mv\":11840,\"soc\":76,\"chg\":false,\"tether\":0,\"temp_c\":46,"
		"\"gaze\":[40,-20],\"f_mm\":420,\"f_drop\":0,\"r_mm\":290,\"r_drop\":false,"
		"\"oct\":[1200,800,450,300,260,900,1400,1100],\"ftof\":[600,420,450,800],"
		"\"rtof\":[500,320,290,610],\"bl\":85,\"beep\":[1320,60],"
		"\"extra\":{\"nested\":[1,true,null,\"ok\"]}}\n";
	assert(mouse_proto_apply_line(&st, full_line, 1000U, &res));
	assert(res.parsed_ok && res.state_updated);
	assert(st.host_linked && st.host_ever_linked);
	assert(st.has_batt && st.has_tether && st.has_front_tof && st.has_rear_tof && st.has_lidar);
	assert(st.mood == MOUSE_MOOD_EXPLORING);
	assert(strcmp(st.pill, "CRUISING") == 0);
	assert(strcmp(st.thought, "Checking behind \"box\" now!") == 0);
	assert(st.batt_mv == 11840U && st.soc_pct == 76 && st.cpu_temp_c == 46);
	assert(st.front_low_mm == 420U && st.rear_low_mm == 290U);
	assert(res.has_backlight && res.backlight_pct == 85U);
	assert(res.has_beep && res.beep_hz == 1320U && res.beep_ms == 60U);

	/* N1: Scientific notation, printable ASCII \u00XX escapes, leading-zero rejection. */
	assert(mouse_proto_apply_line(
		&st,
		"{\"batt_mv\":1.184e4,\"soc\":8e1,\"f_mm\":4.2e2,\"txt\":\"\\u0041BC\",\"m\\u006fod\":\"happy\"}",
		1500U, &res));
	assert(st.batt_mv == 11840U);
	assert(st.soc_pct == 80);
	assert(st.front_low_mm == 420U);
	assert(strcmp(st.thought, "ABC") == 0);
	assert(st.mood == MOUSE_MOOD_HAPPY);

	assert(!mouse_proto_apply_line(&st, "{\"soc\":012}", 1600U, &res));
	assert(!mouse_proto_apply_line(&st, "{\"cmd\":\"ping\",\"foo\":000}", 1600U, &res));
	assert(!res.req_ping);

	/* Malformed line must NOT leak partial command flags like req_bootloader. */
	assert(!mouse_proto_apply_line(&st, "{\"cmd\":\"bootloader\",\"batt_mv\":}", 1700U, &res));
	assert(!res.parsed_ok && !res.req_bootloader);

	/* Embedded NUL must be rejected even if the prefix is valid JSON. */
	const char nul_frame[] = "{\"cmd\":\"ping\"}\0garbage";
	assert(!mouse_proto_apply_bytes(&st, nul_frame, sizeof(nul_frame) - 1U, 1800U, &res));
	assert(!res.req_ping);

	/* Commands & clamping. */
	assert(mouse_proto_apply_line(&st, "{\"cmd\":\"ping\",\"bl\":999,\"page\":\"radar\"}",
				      2500U, &res));
	assert(res.req_ping);
	assert(res.has_backlight && res.backlight_pct == 100U);
	assert(res.has_page && res.page == MOUSE_PAGE_RADAR && st.page == MOUSE_PAGE_RADAR);

	assert(mouse_proto_apply_line(&st, "{\"cmd\":\"diag\"}", 2550U, &res));
	assert(res.req_diag);

	assert(mouse_proto_apply_line(&st, "{\"cmd\":\"bootloader\"}", 2600U, &res));
	assert(res.req_bootloader);

	/* Sensor expiry, unknown-tether flag, and explicit thought/gaze reset. */
	assert(mouse_proto_apply_line(
		&st,
		"{\"chg\":false,\"t_ok\":false,\"tether\":true,\"f_ok\":false,\"r_ok\":false,"
		"\"l_ok\":false,\"oct\":[0,0,0,0,0,0,0,0],\"txt\":\"\",\"gaze\":[0,0]}",
		2700U, &res));
	assert(st.has_tether && st.tether_unknown && st.tether_connected && !st.charging);
	assert(!st.has_front_tof && st.front_low_mm == 0U && !st.front_drop);
	assert(!st.has_rear_tof && st.rear_low_mm == 0U && !st.rear_drop);
	assert(!st.has_lidar && st.lidar_oct_mm[0] == 0U);
	assert(st.thought[0] == '\0' && st.gaze_x == 0 && st.gaze_y == 0);

	/* Subsequent explicit disconnected tether clears tether_unknown. */
	assert(mouse_proto_apply_line(&st, "{\"chg\":false,\"tether\":false}", 2800U, &res));
	assert(st.has_tether && !st.tether_unknown && !st.tether_connected);

	/* N1 regression: explicit lifted state supersedes front/rear drop on Face while preserving
	 * raw front_drop/rear_drop flags for the Radar page. */
	assert(mouse_proto_apply_line(
		&st,
		"{\"mood\":\"surprised\",\"pill\":\"LIFTED!\",\"lifted\":true,"
		"\"f_drop\":true,\"r_drop\":true}",
		2850U, &res));
	assert(st.host_lifted && st.front_drop && st.rear_drop);
	assert(mouse_ui_effective_mood(&st) == MOUSE_MOOD_SURPRISED);
	assert(strcmp(st.pill, "LIFTED!") == 0);
	/* Clearing lifted while front_drop remains returns to DROP priority. */
	assert(mouse_proto_apply_line(
		&st,
		"{\"mood\":\"drop\",\"pill\":\"FRONT DROP!\",\"lifted\":false,"
		"\"f_drop\":true,\"r_drop\":false}",
		2900U, &res));
	assert(!st.host_lifted && st.front_drop && !st.rear_drop);
	assert(mouse_ui_effective_mood(&st) == MOUSE_MOOD_DROP);

	/* Outgoing NDJSON formatters. */
	char buf[MOUSE_LINK_TX_FRAME_MAX];
	const size_t n_boot = mouse_proto_fmt_boot(buf, sizeof(buf), true, 0x6bU);
	assert((n_boot > 10U) && (strstr(buf, "\"ev\":\"boot\"") != NULL) &&
	       (strstr(buf, "\"esc\":true") != NULL) &&
	       (strstr(buf, "\"canvas\":true") != NULL) &&
	       (strstr(buf, "\"cw\":104") != NULL) && (buf[n_boot - 1U] == '\n'));

	const size_t n_act = mouse_proto_fmt_action(buf, sizeof(buf), MOUSE_ACT_STOP, 120, 70, 3000U);
	assert((n_act > 10U) && (strstr(buf, "\"act\":\"stop\"") != NULL));

	const size_t n_pong = mouse_proto_fmt_pong(buf, sizeof(buf), &st);
	assert((n_pong > 10U) && (strstr(buf, "\"ev\":\"pong\"") != NULL) &&
	       (strstr(buf, "\"canvas\":true") != NULL) && (buf[n_pong - 1U] == '\n'));
}

static void test_touch_ownership_and_gestures(void)
{
	struct mouse_console_state st;
	struct mouse_ui_events ev;
	struct mouse_proto_result res;
	mouse_ui_init(&st);

	/* Normal tap on face commits after the 35 ms post-release gesture window. */
	mouse_ui_touch_down(&st, 120, 120, 1000U, &ev);
	mouse_ui_touch_up(&st, 1060U, &ev);
	assert(ev.action == MOUSE_ACT_NONE); /* Deferred */
	mouse_ui_tick(&st, 1080U, &ev);
	assert(ev.action == MOUSE_ACT_NONE);
	mouse_ui_tick(&st, 1096U, &ev);
	assert(ev.action == MOUSE_ACT_PET);
	assert(mouse_ui_effective_mood(&st) == MOUSE_MOOD_PETTED);

	/* B1.1: Press on Radar (120,170), host switches to Controls, release -> MUST NOT fire CRUISE. */
	st.page = MOUSE_PAGE_RADAR;
	mouse_ui_touch_down(&st, 120, 170, 2000U, &ev);
	assert(mouse_proto_apply_line(&st, "{\"page\":\"controls\"}", 2020U, &res));
	mouse_ui_touch_up(&st, 2080U, &ev);
	mouse_ui_tick(&st, 2200U, &ev);
	assert(ev.action == MOUSE_ACT_NONE);

	/* B1.2: Press on Radar (120,170), PWR key advances to Controls, release -> MUST NOT fire CRUISE. */
	st.page = MOUSE_PAGE_RADAR;
	mouse_ui_touch_down(&st, 120, 170, 3000U, &ev);
	mouse_ui_cycle_page(&st, 1, 3020U, &ev);
	assert(st.page == MOUSE_PAGE_CONTROLS);
	mouse_ui_touch_up(&st, 3080U, &ev);
	mouse_ui_tick(&st, 3200U, &ev);
	assert(ev.action == MOUSE_ACT_NONE);

	/* B1.3: Press Power Off at (120,210), drift 17 px onto CRUISE (120,193), release -> MUST NOT fire CRUISE. */
	st.page = MOUSE_PAGE_CONTROLS;
	mouse_ui_touch_down(&st, 120, 210, 4000U, &ev);
	mouse_ui_touch_move(&st, 120, 193, 4080U, &ev);
	mouse_ui_touch_up(&st, 4120U, &ev);
	mouse_ui_tick(&st, 4250U, &ev);
	assert(ev.action == MOUSE_ACT_NONE);

	/* B1.4: Begin Power Off hold, host switches to Face, wait 2s -> MUST NOT fire POWER_OFF. */
	st.page = MOUSE_PAGE_CONTROLS;
	mouse_ui_touch_down(&st, 120, 225, 5000U, &ev);
	assert(mouse_proto_apply_line(&st, "{\"page\":\"face\"}", 5100U, &res));
	for (uint32_t t = 5200U; t <= 7200U; t += 100U) {
		mouse_ui_tick(&st, t, &ev);
		assert(ev.action == MOUSE_ACT_NONE);
	}
	mouse_ui_touch_up(&st, 7300U, &ev);

	/* B2.1: Fast swipe starting on CRUISE where Zephyr reports TOUCH_UP before SWIPE_LEFT -> page only, NO CRUISE. */
	st.page = MOUSE_PAGE_CONTROLS;
	mouse_ui_touch_down(&st, 120, 170, 8000U, &ev);
	mouse_ui_touch_up(&st, 8040U, &ev);
	assert(ev.action == MOUSE_ACT_NONE);
	mouse_ui_hardware_swipe(&st, 1, 8040U, &ev);
	assert(ev.page_changed && (st.page == MOUSE_PAGE_THOUGHT));
	mouse_ui_tick(&st, 8150U, &ev);
	assert(ev.action == MOUSE_ACT_NONE);

	/* B2.2: Slow swipe (> 260 ms) triggers software swipe, then post-release hardware gesture MUST NOT double-advance. */
	st.page = MOUSE_PAGE_FACE;
	mouse_ui_touch_down(&st, 180, 120, 9000U, &ev);
	mouse_ui_touch_move(&st, 145, 120, 9060U, &ev);
	assert(ev.page_changed && (st.page == MOUSE_PAGE_RADAR));
	mouse_ui_touch_up(&st, 9500U, &ev);
	mouse_ui_hardware_swipe(&st, 1, 9500U, &ev);
	assert(!ev.page_changed && (st.page == MOUSE_PAGE_RADAR));

	/* B3: Missed release during Power Off hold MUST cancel within 350 ms and NEVER fire power_off. */
	st.page = MOUSE_PAGE_CONTROLS;
	mouse_ui_touch_down(&st, 120, 225, 10000U, &ev);
	mouse_ui_tick(&st, 10200U, &ev);
	assert(st.poweroff_holding && (ev.action == MOUSE_ACT_NONE));
	mouse_ui_tick(&st, 10500U, &ev); /* > 350 ms with no fresh contact report */
	assert(!st.poweroff_holding && (ev.action == MOUSE_ACT_NONE));
	mouse_ui_tick(&st, 12500U, &ev);
	assert(ev.action == MOUSE_ACT_NONE);
	mouse_ui_cancel_touch(&st);

	/* Valid 2-second Power Off hold WITH periodic contact heartbeats fires exactly once. */
	st.page = MOUSE_PAGE_CONTROLS;
	mouse_ui_touch_down(&st, 120, 225, 13000U, &ev);
	for (uint32_t t = 13100U; t < 15000U; t += 100U) {
		mouse_ui_touch_move(&st, 120, 225, t, &ev);
		mouse_ui_tick(&st, t, &ev);
		assert(ev.action == MOUSE_ACT_NONE);
	}
	mouse_ui_touch_move(&st, 120, 225, 15000U, &ev);
	mouse_ui_tick(&st, 15000U, &ev);
	assert(ev.action == MOUSE_ACT_POWER_OFF);
	mouse_ui_tick(&st, 15100U, &ev);
	assert(ev.action == MOUSE_ACT_NONE);
	mouse_ui_touch_up(&st, 15200U, &ev);

	/* B4: Honest TX feedback: STOP without USB link shows NO USB LINK error, not STOP SENT. */
	st.host_linked = false;
	mouse_ui_touch_down(&st, 120, 70, 16000U, &ev);
	mouse_ui_touch_up(&st, 16050U, &ev);
	mouse_ui_tick(&st, 16100U, &ev);
	assert(ev.action == MOUSE_ACT_STOP);
	assert(st.toast[0] == '\0'); /* Must not claim sent before TX! */
	mouse_ui_report_tx_result(&st, ev.action, false, 16100U, &ev);
	assert(st.toast_is_error && (strcmp(st.toast, "NO USB LINK") == 0));

	mouse_ui_report_tx_result(&st, MOUSE_ACT_STOP, true, 16200U, &ev);
	assert(!st.toast_is_error && (strcmp(st.toast, "STOP QUEUED") == 0));

	/* Idle 30s returns automatically to FACE page. */
	mouse_ui_tick(&st, 50000U, &ev);
	assert(ev.page_changed && (st.page == MOUSE_PAGE_FACE));

	/* Long-uptime wrap (~24.9 days): expired toast must stay cleared and never resurrect. */
	mouse_ui_tick(&st, 55000U, &ev);
	assert((st.toast_until_ms == 0U) && (st.toast[0] == '\0'));
	mouse_ui_tick(&st, 0x80000000U + 60000U, &ev);
	assert((st.toast_until_ms == 0U) && (st.toast[0] == '\0'));
}

static void test_imu_and_link_framing(void)
{
	struct mouse_console_state st;
	struct mouse_ui_events ev;
	mouse_ui_init(&st);

	/* IMU roll (+ay) and pitch (-ax_delta) look toward the raised side; resting pitch stays centered; bump triggers SURPRISED. */
	mouse_ui_apply_imu(&st, 580, 0, -815, 0, 0, 0, 1000U, &ev);
	assert(st.imu_valid && (st.tilt_eye_x == 0) && (st.tilt_eye_y == 0));
	mouse_ui_apply_imu(&st, 580, 400, -710, 0, 0, 0, 1100U, &ev);
	assert(st.tilt_eye_x > 0);
	mouse_ui_apply_imu(&st, 2200, 0, 500, 0, 0, 0, 1200U, &ev);
	assert(ev.play_tone);
	st.now_ms = 1300U;
	assert(mouse_ui_effective_mood(&st) == MOUSE_MOOD_SURPRISED);

	/* N3: After >1s without fresh IMU samples, imu_valid clears and tilt relaxes toward neutral. */
	const int16_t prev_x = st.tilt_eye_x;
	mouse_ui_tick(&st, 2400U, &ev);
	assert(!st.imu_valid);
	assert(abs(st.tilt_eye_x) < abs(prev_x));

	/* B5: RX ring drop between {"f_mm":1250}\n and {"f_mm":80}\n must NEVER splice into 1280! */
	struct mouse_rx_framer rx;
	mouse_rx_framer_init(&rx);
	char line[MOUSE_LINK_RX_LINE_MAX];
	size_t len = 0U;

	const char *part1 = "{\"f_mm\":12";
	for (size_t i = 0U; part1[i] != '\0'; ++i) {
		assert(!mouse_rx_framer_feed(&rx, (uint8_t)part1[i], line, sizeof(line), &len));
	}
	/* Simulate ISR ring overflow dropping "50}\n{\"f_mm\":" */
	mouse_rx_framer_mark_drop(&rx);
	const char *rem2 = "80}\n";
	for (size_t i = 0U; rem2[i] != '\0'; ++i) {
		assert(!mouse_rx_framer_feed(&rx, (uint8_t)rem2[i], line, sizeof(line), &len));
	}
	/* Subsequent clean line must parse properly. */
	const char *clean = "{\"f_mm\":340}\n";
	bool got_clean = false;
	for (size_t i = 0U; clean[i] != '\0'; ++i) {
		if (mouse_rx_framer_feed(&rx, (uint8_t)clean[i], line, sizeof(line), &len)) {
			got_clean = true;
		}
	}
	assert(got_clean && (strcmp(line, "{\"f_mm\":340}") == 0));

	/* Embedded NUL in RX stream discards the whole line cleanly. */
	const uint8_t bad_nul[] = {'{', '"', 'a', '"', ':', '1', '}', 0, 'x', '\n'};
	for (size_t i = 0U; i < sizeof(bad_nul); ++i) {
		assert(!mouse_rx_framer_feed(&rx, bad_nul[i], line, sizeof(line), &len));
	}

	/* B4: Prioritized TX queue serves HIGH (STOP) ahead of LOW (IMU/pong) without partial frames. */
	struct mouse_tx_queue tx;
	mouse_tx_queue_init(&tx);
	assert(mouse_tx_queue_enqueue(&tx, MOUSE_TX_PRIO_LOW, "{\"ev\":\"imu\"}\n", 13U));
	for (uint32_t i = 1U; i < MOUSE_LINK_TX_LO_SLOTS; ++i) {
		assert(mouse_tx_queue_enqueue(&tx, MOUSE_TX_PRIO_LOW, "{\"ev\":\"pong\"}\n", 14U));
	}
	assert(!mouse_tx_queue_enqueue(&tx, MOUSE_TX_PRIO_LOW, "{\"ev\":\"imu\"}\n", 13U));
	/* High priority still succeeds even when low priority is full! */
	assert(mouse_tx_queue_enqueue(&tx, MOUSE_TX_PRIO_HIGH, "{\"ev\":\"action\",\"act\":\"stop\"}\n",
				      29U));

	const uint8_t *ptr = NULL;
	size_t rem = 0U;
	assert(mouse_tx_queue_peek(&tx, &ptr, &rem));
	assert((rem == 29U) && (memcmp(ptr, "{\"ev\":\"action\",\"act\":\"stop\"}\n", 29U) == 0));
	/* Partial UART FIFO acceptance advances cleanly without losing bytes. */
	mouse_tx_queue_advance(&tx, 10U);
	assert(mouse_tx_queue_peek(&tx, &ptr, &rem));
	assert((rem == 19U) && (memcmp(ptr, "ion\",\"act\":\"stop\"}\n", 19U) == 0));
	mouse_tx_queue_advance(&tx, 19U);
	assert(mouse_tx_queue_peek(&tx, &ptr, &rem));
	assert((rem == 13U) && (memcmp(ptr, "{\"ev\":\"imu\"}\n", 13U) == 0));
	/* Voice synth tests: presets, pitch glides, vibrato, volume mute, babble determinism, protocol. */
	struct mouse_voice_synth vs;
	mouse_voice_init(&vs);
	for (int id = MOUSE_VOICE_BOOT; id < MOUSE_VOICE_COUNT; ++id) {
		assert(mouse_voice_load_preset(&vs, (enum mouse_voice_id)id));
		uint32_t hz = 0U;
		uint8_t duty = 0U;
		unsigned int steps = 0U;
		unsigned int audible = 0U;
		while (steps < 400U) {
			const bool active = mouse_voice_step(&vs, 5U, &hz, &duty);
			if (duty > 0U) {
				assert((hz >= MOUSE_VOICE_MIN_HZ) && (hz <= MOUSE_VOICE_MAX_HZ));
				++audible;
			}
			++steps;
			if (!active) {
				break;
			}
		}
		assert((audible > 0U) && (steps < 400U));
	}

	/* Verify mute (volume = 0) produces strictly zero duty. */
	mouse_voice_set_volume(&vs, 0U);
	assert(mouse_voice_load_preset(&vs, MOUSE_VOICE_SQUEAK));
	for (int i = 0; i < 60; ++i) {
		uint32_t hz = 0U;
		uint8_t duty = 99U;
		const bool active = mouse_voice_step(&vs, 5U, &hz, &duty);
		assert(duty == 0U);
		if (!active) {
			break;
		}
	}
	mouse_voice_set_volume(&vs, 80U);

	/* Verify procedural babble is deterministic and questions end with upward glide. */
	struct mouse_voice_synth b1, b2;
	mouse_voice_init(&b1);
	mouse_voice_init(&b2);
	assert(mouse_voice_load_babble(&b1, "What is behind that box?"));
	assert(mouse_voice_load_babble(&b2, "What is behind that box?"));
	assert(b1.count == b2.count && b1.count >= 3U);
	assert(b1.queue[b1.count - 1U].end_hz > b1.queue[b1.count - 1U].start_hz);
	assert(memcmp(b1.queue, b2.queue, sizeof(b1.queue)) == 0);

	/* Verify NDJSON voice / speak / chirp / vol / song parsing. */
	struct mouse_proto_result vres;
	assert(mouse_proto_apply_line(
		&st,
		"{\"voice\":\"squeak\",\"speak\":\"Hi human!\",\"chirp\":[900,2400,120,25,24,5],\"vol\":65,\"song\":\"poly\"}",
		2000U, &vres));
	assert(vres.has_voice && (vres.voice == MOUSE_VOICE_SQUEAK));
	assert(vres.has_speak && (strcmp(vres.speak, "Hi human!") == 0));
	assert(vres.has_chirp && (vres.chirp.start_hz == 900U) && (vres.chirp.end_hz == 2400U) &&
	       (vres.chirp.vibrato_hz == 24U));
	assert(vres.has_volume && (vres.volume_pct == 65U));
	assert(vres.has_song && (vres.song == MOUSE_SONG_POLY));

	/* Chiptune engine tests: Track A (arp) and Track B/C (4-channel PWM-DAC). */
	struct mouse_chiptune chip;
	mouse_chiptune_init(&chip);
	assert(mouse_chiptune_start(&chip, MOUSE_SONG_ARP));
	assert(!mouse_chiptune_is_dac_mode(&chip));
	unsigned int arp_ticks = 0U;
	unsigned int arp_audible = 0U;
	while (arp_ticks < 600U) {
		uint32_t hz = 0U;
		uint8_t duty = 0U;
		const bool active = mouse_chiptune_step_arp(&chip, &hz, &duty);
		if (duty > 0U) {
			++arp_audible;
		}
		++arp_ticks;
		if (!active) {
			break;
		}
	}
	assert((arp_audible > 100U) && (arp_ticks < 600U));

	for (int s = MOUSE_SONG_POLY; s <= MOUSE_SONG_MOD; ++s) {
		assert(mouse_chiptune_start(&chip, (enum mouse_song_id)s));
		assert(mouse_chiptune_is_dac_mode(&chip));
		uint16_t min_lvl = MOUSE_CHIP_PWM_TOP;
		uint16_t max_lvl = 0U;
		unsigned int samples = 0U;
		while (samples < 250000U) {
			uint16_t lvl = 0U;
			const bool active = mouse_chiptune_next_dac_sample(&chip, &lvl);
			assert(lvl <= MOUSE_CHIP_PWM_TOP);
			if (lvl < min_lvl) {
				min_lvl = lvl;
			}
			if (lvl > max_lvl) {
				max_lvl = lvl;
			}
			++samples;
			if (!active) {
				break;
			}
		}
		assert((max_lvl > (min_lvl + 500U)) && (samples < 250000U));
	}

	/* Real ProTracker 4-channel M.K. .MOD player tests (valid embedded track + malformed rejects). */
	struct mouse_mod_player mp;
	mouse_mod_init(&mp);
	static const uint8_t bad_mod[16] = {0};
	assert(!mouse_mod_load(&mp, bad_mod, sizeof(bad_mod), false));
	assert(!mouse_mod_load(&mp, mouse_demo_mod_data, 1084U, false)); /* truncated patterns/samples */

	assert(mouse_mod_load(&mp, mouse_demo_mod_data, mouse_demo_mod_data_len, false));
	uint16_t m_min = MOUSE_MOD_PWM_TOP;
	uint16_t m_max = 0U;
	unsigned int m_samples = 0U;
	while (m_samples < 400000U) {
		uint16_t lvl = 0U;
		const bool active = mouse_mod_next_sample(&mp, &lvl);
		assert(lvl <= MOUSE_MOD_PWM_TOP);
		if (lvl < m_min) {
			m_min = lvl;
		}
		if (lvl > m_max) {
			m_max = lvl;
		}
		++m_samples;
		if (!active) {
			break;
		}
	}
	assert((m_max > (m_min + 800U)) && (m_samples > 100000U) && (m_samples < 400000U));

	/* Regression tests for ProTracker Bxx/Dxx exact landing, arpeggio reset, C00 cursor, and O(1) tiny loop. */
	uint8_t mod_copy[sizeof(mouse_demo_mod_data)];
	memcpy(mod_copy, mouse_demo_mod_data, sizeof(mod_copy));
	/* D12 on row 0 must land at order 1, row 12 (not row 13) after speed ticks. */
	mod_copy[1084U + 2U] = (uint8_t)((mod_copy[1084U + 2U] & 0xf0U) | 0x0dU);
	mod_copy[1084U + 3U] = 0x12U;
	mouse_mod_init(&mp);
	assert(mouse_mod_load(&mp, mod_copy, sizeof(mod_copy), false));
	const uint8_t spd = mp.speed;
	for (uint8_t t = 0U; t < spd; ++t) {
		const uint16_t n = mp.tick_sample_rem;
		for (uint16_t i = 0U; i < n; ++i) {
			uint16_t lvl = 0U;
			assert(mouse_mod_next_sample(&mp, &lvl));
		}
	}
	assert((mp.order_idx == 1U) && (mp.row == 12U));

	/* B01 on row 0 must land at order 1, row 0. */
	memcpy(mod_copy, mouse_demo_mod_data, sizeof(mod_copy));
	mod_copy[1084U + 2U] = (uint8_t)((mod_copy[1084U + 2U] & 0xf0U) | 0x0bU);
	mod_copy[1084U + 3U] = 0x01U;
	mouse_mod_init(&mp);
	assert(mouse_mod_load(&mp, mod_copy, sizeof(mod_copy), false));
	for (uint8_t t = 0U; t < mp.speed; ++t) {
		const uint16_t n = mp.tick_sample_rem;
		for (uint16_t i = 0U; i < n; ++i) {
			uint16_t lvl = 0U;
			assert(mouse_mod_next_sample(&mp, &lvl));
		}
	}
	assert((mp.order_idx == 1U) && (mp.row == 0U));

	/* C00 mute must still advance sample cursor like Paula hardware. */
	memcpy(mod_copy, mouse_demo_mod_data, sizeof(mod_copy));
	mod_copy[1084U + 6U] = 0x3cU; /* ch1 sample 3 + C00 */
	mod_copy[1084U + 7U] = 0x00U;
	mouse_mod_init(&mp);
	assert(mouse_mod_load(&mp, mod_copy, sizeof(mod_copy), false));
	assert(mp.ch[1].volume == 0U && mp.ch[1].playing);
	for (int i = 0; i < 200; ++i) {
		uint16_t lvl = 0U;
		assert(mouse_mod_next_sample(&mp, &lvl));
	}
	assert(mp.ch[1].pos_fp > 0U);

	/* O(1) tiny 2-byte loop with sample offset past loop_end must complete immediately without spinning. */
	memcpy(mod_copy, mouse_demo_mod_data, sizeof(mod_copy));
	/* Sample 1: loop_start=0, loop_len=2 words (4 bytes); ch0 triggers sample 1 with 904 (offset 1024). */
	mod_copy[20U + 26U] = 0U;
	mod_copy[20U + 27U] = 0U;
	mod_copy[20U + 28U] = 0U;
	mod_copy[20U + 29U] = 2U;
	mod_copy[1084U + 0U] = 0x01U;
	mod_copy[1084U + 1U] = 0xacU; /* C-2 = 428 */
	mod_copy[1084U + 2U] = 0x19U; /* sample 1, effect 9xx */
	mod_copy[1084U + 3U] = 0x04U; /* offset 1024 bytes >> loop_end 4 */
	mouse_mod_init(&mp);
	assert(mouse_mod_load(&mp, mod_copy, sizeof(mod_copy), false));
	uint16_t tiny_lvl = 0U;
	assert(mouse_mod_next_sample(&mp, &tiny_lvl));
	assert((mp.ch[0].pos_fp >> 12) < 4U);

	/* 250 Hz fixed-point IMU DSP filter tests. */
	assert(mouse_imu_isqrt32(0U) == 0U);
	assert(mouse_imu_isqrt32(1000000U) == 1000U);
	assert(abs(mouse_imu_atan2_ddeg(0, 1000)) <= 1);
	assert(abs(mouse_imu_atan2_ddeg(1000, 1000) - 450) <= 1);
	assert(abs(mouse_imu_atan2_ddeg(-1000, 1000) + 450) <= 1);
	assert(abs(mouse_imu_atan2_ddeg(1000, 0) - 900) <= 1);
	assert(abs(mouse_imu_atan2_ddeg(-1000, 0) + 900) <= 1);
	assert(abs(mouse_imu_atan2_ddeg(0, -1000) - 1800) <= 1);

	struct mouse_imu_filter f;
	struct mouse_imu_events iev;
	struct mouse_imu_snapshot snap;
	mouse_imu_filter_init(&f);

	/* 1) Gyro bias auto-lock at rest with +45 ddps constant drift on all axes. */
	uint32_t t_ms = 100U;
	for (int i = 0; i < 100; ++i, t_ms += 4U) {
		mouse_imu_filter_update(&f, 0, 0, -1000, 45, 45, 45, 4U, t_ms, &iev);
		assert(!iev.bump_detected && !iev.lift_detected);
	}
	mouse_imu_filter_snapshot(&f, t_ms, &snap);
	assert(snap.valid && snap.gyro_cal_locked);
	assert((abs(snap.pitch_ddeg) <= 10) && (abs(snap.roll_ddeg) <= 10));
	assert(abs(snap.yaw_ddps) <= 10);
	assert(snap.surface == MOUSE_SURF_STILL);

	/* B1.1: Startup while spinning (+30 dps on Y/Z, or +90 dps on Z) MUST NOT lock onto motion. */
	mouse_imu_filter_init(&f);
	t_ms = 100U;
	for (int i = 0; i < 150; ++i, t_ms += 4U) {
		mouse_imu_filter_update(&f, 0, 0, -1000, 0, 0, 900, 4U, t_ms, &iev);
	}
	mouse_imu_filter_snapshot(&f, t_ms, &snap);
	assert(!snap.gyro_cal_locked && (abs(snap.yaw_ddps - 900) <= 10));
	/* Sitting stationary afterward must cleanly recover & lock to true resting bias (+25 ddps). */
	for (int i = 0; i < 120; ++i, t_ms += 4U) {
		mouse_imu_filter_update(&f, 0, 0, -1000, 25, 25, 25, 4U, t_ms, &iev);
	}
	mouse_imu_filter_snapshot(&f, t_ms, &snap);
	assert(snap.gyro_cal_locked && (abs(snap.yaw_ddps) <= 5));

	/* B1.2: Sustained slow +10 dps (100 ddps) yaw for 3 s MUST NOT be absorbed into bias. */
	for (int i = 0; i < 750; ++i, t_ms += 4U) {
		mouse_imu_filter_update(&f, 0, 0, -1000, 25, 25, 125, 4U, t_ms, &iev);
	}
	mouse_imu_filter_snapshot(&f, t_ms, &snap);
	assert(snap.gyro_cal_locked && (abs(snap.yaw_ddps - 100) <= 10));

	/* 2) Linear acceleration surge (~0.5 g, no rotation) must be rejected by gyro filter. */
	mouse_imu_filter_init(&f);
	t_ms = 100U;
	for (int i = 0; i < 100; ++i, t_ms += 4U) {
		mouse_imu_filter_update(&f, 0, 0, -1000, 45, 45, 45, 4U, t_ms, &iev);
	}
	for (int i = 0; i < 15; ++i, t_ms += 4U) {
		mouse_imu_filter_update(&f, 500, 0, -1000, 45, 45, 45, 4U, t_ms, &iev);
	}
	mouse_imu_filter_snapshot(&f, t_ms, &snap);
	assert(abs(snap.pitch_ddeg) <= 15); /* Does not jump toward atan2(500, 1000) = 26.6 deg! */

	/* 3) B2 3D attitude integration across all orientations (face-up, upright, face-down). */
	/* 3a: Face-up +Y at 30 dps for 1.0 s -> pitch +30 deg. */
	mouse_imu_filter_init(&f);
	t_ms = 100U;
	mouse_imu_filter_update(&f, 0, 0, -1000, 0, 0, 0, 4U, t_ms, &iev);
	t_ms += 4U;
	for (int i = 0; i < 250; ++i, t_ms += 4U) {
		/* Use accel > 1.2 g to test pure 3D gyro integration without gravity pull. */
		mouse_imu_filter_update(&f, 0, 0, -1500, 0, 300, 0, 4U, t_ms, &iev);
	}
	mouse_imu_filter_snapshot(&f, t_ms, &snap);
	assert(abs(snap.pitch_ddeg - 300) <= 15);

	/* 3b: Upright (+X = world UP), spin around +X at +90 dps for 1.0 s -> gravity unchanged, roll stays 0. */
	mouse_imu_filter_init(&f);
	t_ms = 100U;
	mouse_imu_filter_update(&f, 1000, 0, 0, 0, 0, 0, 4U, t_ms, &iev);
	t_ms += 4U;
	for (int i = 0; i < 250; ++i, t_ms += 4U) {
		mouse_imu_filter_update(&f, 1000, 0, 0, 900, 0, 0, 4U, t_ms, &iev);
	}
	mouse_imu_filter_snapshot(&f, t_ms, &snap);
	assert((abs(snap.pitch_ddeg - 900) <= 15) && (abs(snap.roll_ddeg) <= 15));

	/* 3c: Upright (+X = world UP), +Z at +90 dps for 0.5 s -> roll -45 deg. */
	mouse_imu_filter_init(&f);
	t_ms = 100U;
	mouse_imu_filter_update(&f, 1000, 0, 0, 0, 0, 0, 4U, t_ms, &iev);
	t_ms += 4U;
	for (int i = 0; i < 125; ++i, t_ms += 4U) {
		mouse_imu_filter_update(&f, 1500, 0, 0, 0, 0, 900, 4U, t_ms, &iev);
	}
	mouse_imu_filter_snapshot(&f, t_ms, &snap);
	assert(abs(snap.roll_ddeg + 450) <= 20);

	/* 3d: Face-down (+Z = world UP), +X at +90 dps for 0.5 s -> roll +45 deg. */
	mouse_imu_filter_init(&f);
	t_ms = 100U;
	mouse_imu_filter_update(&f, 0, 0, 1000, 0, 0, 0, 4U, t_ms, &iev);
	t_ms += 4U;
	for (int i = 0; i < 125; ++i, t_ms += 4U) {
		mouse_imu_filter_update(&f, 0, 0, 1500, 900, 0, 0, 4U, t_ms, &iev);
	}
	mouse_imu_filter_snapshot(&f, t_ms, &snap);
	assert(abs(snap.roll_ddeg - 450) <= 20);

	/* 3e: Roll through 90 deg singularity (+120 deg from face-up) -> pitch ~180 deg, roll ~60 deg. */
	mouse_imu_filter_init(&f);
	t_ms = 100U;
	mouse_imu_filter_update(&f, 0, 0, -1000, 0, 0, 0, 4U, t_ms, &iev);
	t_ms += 4U;
	for (int i = 0; i < 333; ++i, t_ms += 4U) {
		mouse_imu_filter_update(&f, 0, 0, -1500, -900, 0, 0, 4U, t_ms, &iev);
	}
	mouse_imu_filter_snapshot(&f, t_ms, &snap);
	assert((abs(abs(snap.pitch_ddeg) - 1800) <= 30) && (abs(snap.roll_ddeg - 600) <= 30));

	/* 4) Broadband rug vibration (~140 mg alternating) classifies as ROUGH. */
	mouse_imu_filter_init(&f);
	t_ms = 5000U;
	for (int i = 0; i < 120; ++i, t_ms += 4U) {
		const int16_t jitter = (i & 1) ? 160 : -160;
		mouse_imu_filter_update(&f, jitter, 0, (int16_t)(-1000 + jitter / 2), 0, 0, 0, 4U,
					t_ms, &iev);
	}
	mouse_imu_filter_snapshot(&f, t_ms, &snap);
	assert((snap.vib_rms_mg >= 100U) && (snap.surface == MOUSE_SURF_ROUGH));

	/* 5) Directional bump detection (impact from LEFT pushes +Y) + cooldown + 4 g full-scale (N4). */
	mouse_imu_filter_init(&f);
	t_ms = 10000U;
	for (int i = 0; i < 30; ++i, t_ms += 4U) {
		mouse_imu_filter_update(&f, 0, 0, -1000, 0, 0, 0, 4U, t_ms, &iev);
	}
	mouse_imu_filter_update(&f, 0, 480, -1000, 0, 0, 0, 4U, t_ms, &iev);
	assert(iev.bump_detected && (iev.bump_dir == MOUSE_BUMP_LEFT) && (iev.bump_mg >= 340U));
	/* Immediate similar-magnitude sample within 450 ms cooldown must NOT re-trigger. */
	t_ms += 4U;
	mouse_imu_filter_update(&f, 0, 500, -1000, 0, 0, 0, 4U, t_ms, &iev);
	assert(!iev.bump_detected);
	/* B1 regression: stronger frontal impact 4 ms after lateral chatter MUST escalate immediately. */
	t_ms += 4U;
	mouse_imu_filter_update(&f, -1050, 0, -1000, 0, 0, 0, 4U, t_ms, &iev);
	assert(iev.bump_detected && (iev.bump_dir == MOUSE_BUMP_FRONT) && (iev.bump_mg >= 900U));
	/* Subsequent decaying tail below peak must NOT re-trigger. */
	t_ms += 4U;
	mouse_imu_filter_update(&f, -950, 0, -1000, 0, 0, 0, 4U, t_ms, &iev);
	assert(!iev.bump_detected);
	/* B1 regression: 450 mg frontal leading edge followed 4 ms later by 1004 mg peak escalates. */
	mouse_imu_filter_init(&f);
	t_ms = 15000U;
	for (int i = 0; i < 30; ++i, t_ms += 4U) {
		mouse_imu_filter_update(&f, 0, 0, -1000, 0, 0, 0, 4U, t_ms, &iev);
	}
	mouse_imu_filter_update(&f, -480, 0, -1000, 0, 0, 0, 4U, t_ms, &iev);
	assert(iev.bump_detected && (iev.bump_dir == MOUSE_BUMP_FRONT) && (iev.bump_mg >= 420U));
	t_ms += 4U;
	mouse_imu_filter_update(&f, -1100, 0, -1000, 0, 0, 0, 4U, t_ms, &iev);
	assert(iev.bump_detected && (iev.bump_dir == MOUSE_BUMP_FRONT) && (iev.bump_mg >= 950U));
	/* N4: 4 g impact after cooldown must report > 3000 mg (not silently clamp at 2000 mg). */
	for (int i = 0; i < 130; ++i, t_ms += 4U) {
		mouse_imu_filter_update(&f, 0, 0, -1000, 0, 0, 0, 4U, t_ms, &iev);
	}
	mouse_imu_filter_update(&f, -4000, 0, -1000, 0, 0, 0, 4U, t_ms, &iev);
	assert(iev.bump_detected && (iev.bump_dir == MOUSE_BUMP_FRONT) && (iev.bump_mg > 3000U));

	/* 6) N3: Full pickup/freefall -> LIFT -> 3.5 g landing -> BUMP sequence (zero pre-lift bump!). */
	mouse_imu_filter_init(&f);
	t_ms = 20000U;
	for (int i = 0; i < 30; ++i, t_ms += 4U) {
		mouse_imu_filter_update(&f, 0, 0, -1000, 0, 0, 0, 4U, t_ms, &iev);
	}
	/* Single low-g glitch must NOT trigger lift OR bump. */
	mouse_imu_filter_update(&f, 0, 0, -300, 0, 0, 0, 4U, t_ms, &iev);
	assert(!iev.lift_detected && !iev.bump_detected);
	t_ms += 4U;
	mouse_imu_filter_update(&f, 0, 0, -1000, 0, 0, 0, 4U, t_ms, &iev);
	t_ms += 4U;
	/* Sustained 0.3 g freefall (~64 ms): fires LIFT cleanly with ZERO false pre-lift bump. */
	bool lifted = false;
	for (int i = 0; i < 16; ++i, t_ms += 4U) {
		mouse_imu_filter_update(&f, 0, 0, -300, 0, 0, 0, 4U, t_ms, &iev);
		assert(!iev.bump_detected);
		if (iev.lift_detected) {
			lifted = true;
		}
	}
	assert(lifted);
	mouse_imu_filter_snapshot(&f, t_ms, &snap);
	assert(snap.surface == MOUSE_SURF_LIFTED);
	/* 3.5 g landing immediately afterward MUST still fire a vertical bump (cooldown unused!). */
	mouse_imu_filter_update(&f, 0, 0, -3500, 0, 0, 0, 4U, t_ms, &iev);
	assert(iev.bump_detected && (iev.bump_dir == MOUSE_BUMP_VERT) && (iev.bump_mg > 2500U));

	/* 7) B3: Long gap / session reset after outage must NOT fire false bump or stale lift streak. */
	mouse_imu_filter_init(&f);
	t_ms = 30000U;
	for (int i = 0; i < 20; ++i, t_ms += 4U) {
		mouse_imu_filter_update(&f, 0, 0, -1000, 0, 0, 0, 4U, t_ms, &iev);
	}
	for (int i = 0; i < 11; ++i, t_ms += 4U) {
		mouse_imu_filter_update(&f, 0, 0, -300, 0, 0, 0, 4U, t_ms, &iev);
		assert(!iev.lift_detected);
	}
	/* 3 second outage while moved upright -> reseed must produce ZERO false bump & ZERO lift. */
	t_ms += 3000U;
	mouse_imu_filter_update(&f, 1000, 0, 0, 0, 0, 0, 4U, t_ms, &iev);
	assert(!iev.bump_detected && !iev.lift_detected);
	mouse_imu_filter_snapshot(&f, t_ms, &snap);
	assert(abs(snap.pitch_ddeg - 900) <= 15);
	/* Explicit hardware recovery reset increments session_id cleanly. */
	const uint32_t old_sess = snap.session_id;
	mouse_imu_filter_reset_session(&f);
	t_ms += 4U;
	mouse_imu_filter_update(&f, 0, 0, -1000, 0, 0, 0, 4U, t_ms, &iev);
	assert(!iev.bump_detected && !iev.lift_detected);
	mouse_imu_filter_snapshot(&f, t_ms, &snap);
	assert(snap.session_id != old_sess);

	/* 8) N1: Snapshot preemption skew (now_ms 1 ms behind last_sample_ms) remains valid. */
	mouse_imu_filter_snapshot(&f, t_ms - 1U, &snap);
	assert(snap.valid);

	/* 9) B4: Saturated MED bump queue MUST NEVER block HIGH STOP command; HIGH dequeues first. */
	struct mouse_tx_queue txq;
	mouse_tx_queue_init(&txq);
	const char *bump_f = "{\"ev\":\"bump\",\"dir\":\"left\",\"mg\":500,\"ms\":1}\n";
	for (size_t i = 0U; i < MOUSE_LINK_TX_MED_SLOTS; ++i) {
		assert(mouse_tx_queue_enqueue(&txq, MOUSE_TX_PRIO_MED, bump_f, strlen(bump_f)));
	}
	assert(!mouse_tx_queue_enqueue(&txq, MOUSE_TX_PRIO_MED, bump_f, strlen(bump_f)));
	const char *stop_f = "{\"ev\":\"action\",\"act\":\"stop\",\"x\":120,\"y\":70,\"ms\":2}\n";
	assert(mouse_tx_queue_enqueue(&txq, MOUSE_TX_PRIO_HIGH, stop_f, strlen(stop_f)));
	assert(mouse_tx_queue_peek(&txq, &ptr, &len));
	assert((len == strlen(stop_f)) && (memcmp(ptr, stop_f, len) == 0));

	/* 10) Production UI path via mouse_ui_apply_imu_snapshot(): parallax, session reset, error toast. */
	struct mouse_console_state ust;
	struct mouse_ui_events uev;
	mouse_ui_init(&ust);
	mouse_imu_filter_init(&f);
	t_ms = 40000U;
	mouse_imu_filter_update(&f, 0, 500, -866, 0, 0, 0, 4U, t_ms, &iev);
	mouse_imu_filter_snapshot(&f, t_ms, &snap);
	mouse_ui_apply_imu_snapshot(&ust, &snap, NULL, t_ms, &uev);
	assert(ust.imu_valid && (ust.tilt_eye_x > 0));
	/* Active error toast ("NO USB LINK") must NOT be overwritten by a WHOA! bump toast. */
	mouse_ui_report_tx_result(&ust, MOUSE_ACT_STOP, false, t_ms, &uev);
	assert(ust.toast_is_error && (strcmp(ust.toast, "NO USB LINK") == 0));
	struct mouse_imu_events big_bump = {
		.bump_detected = true,
		.bump_dir = MOUSE_BUMP_FRONT,
		.bump_mg = 700U,
	};
	mouse_ui_apply_imu_snapshot(&ust, &snap, &big_bump, t_ms + 20U, &uev);
	assert(ust.toast_is_error && (strcmp(ust.toast, "NO USB LINK") == 0));
	assert(uev.voice == MOUSE_VOICE_WHOA);
	/* N1 UI tick with 1 ms preemption skew must keep IMU valid. */
	mouse_ui_tick(&ust, t_ms - 1U, &uev);
	assert(ust.imu_valid);

	/* 11) Backwards-compatible enriched IMU/bump/lift NDJSON formatting & PAGE_IMU parsing. */
	char ibuf[MOUSE_LINK_TX_FRAME_MAX];
	ust.imu = snap;
	const size_t ni = mouse_proto_fmt_imu(ibuf, sizeof(ibuf), &ust, t_ms);
	assert((ni > 20U) && (ni < MOUSE_LINK_TX_FRAME_MAX) &&
	       (strstr(ibuf, "\"vib\":") != NULL) && (strstr(ibuf, "\"gx\":") != NULL) &&
	       (strstr(ibuf, "\"gy\":") != NULL) && (strstr(ibuf, "\"gz\":") != NULL));
	const size_t nb = mouse_proto_fmt_bump(ibuf, sizeof(ibuf), MOUSE_BUMP_FRONT, 520U, t_ms);
	assert((nb > 15U) && (strstr(ibuf, "\"dir\":\"front\"") != NULL));
	const size_t nl = mouse_proto_fmt_lift(ibuf, sizeof(ibuf), t_ms);
	assert((nl > 10U) && (strstr(ibuf, "\"ev\":\"lift\"") != NULL));

	struct mouse_proto_result ires;
	assert(mouse_proto_apply_line(&ust, "{\"page\":\"imu\"}", t_ms, &ires));
	assert(ires.has_page && (ust.page == MOUSE_PAGE_IMU));
}

static void test_render_and_stale_radar(void)
{
	struct mouse_console_state st;
	struct mouse_ui_events ev;
	struct mouse_proto_result res;
	mouse_ui_init(&st);

	assert(mouse_proto_apply_line(
		&st,
		"{\"batt_mv\":11980,\"soc\":82,\"page\":\"radar\",\"f_mm\":420,\"r_mm\":280,"
		"\"oct\":[600,450,900,1200,300,800,400,500]}",
		50U, &res));
	mouse_ui_tick(&st, 1000U, &ev);
	mouse_ui_render(&st);
	const uint32_t crc_radar_live = framebuffer_checksum();

	/* N2: After 15s disconnect, Radar MUST visibly switch to offline/stale rendering. */
	mouse_ui_tick(&st, 16000U, &ev);
	assert(!st.host_linked);
	mouse_ui_render(&st);
	const uint32_t crc_radar_offline = framebuffer_checksum();
	assert(crc_radar_live != crc_radar_offline);

	st.page = MOUSE_PAGE_FACE;
	mouse_ui_render(&st);
	const uint32_t crc_face = framebuffer_checksum();

	st.page = MOUSE_PAGE_CONTROLS;
	mouse_ui_render(&st);
	const uint32_t crc_ctrl = framebuffer_checksum();

	st.page = MOUSE_PAGE_THOUGHT;
	mouse_ui_render(&st);
	const uint32_t crc_thought = framebuffer_checksum();

	st.page = MOUSE_PAGE_IMU;
	st.imu.valid = true;
	st.imu.gyro_cal_locked = true;
	st.imu.grav_x_q14 = 3811;
	st.imu.grav_y_q14 = -5199;
	st.imu.grav_z_q14 = -15062;
	st.imu.pitch_ddeg = 145;
	st.imu.roll_ddeg = -185;
	st.imu.yaw_ddps = 620;
	st.imu.vib_rms_mg = 48U;
	st.imu.surface = MOUSE_SURF_SMOOTH;
	mouse_ui_render(&st);
	const uint32_t crc_imu = framebuffer_checksum();

	/* N5: Horizon must be continuous across the +/-180 deg inverted pitch wrap (no flip). */
	st.imu.grav_x_q14 = 29;
	st.imu.grav_y_q14 = 0;
	st.imu.grav_z_q14 = 16384;
	st.imu.pitch_ddeg = 1799;
	st.imu.roll_ddeg = 0;
	mouse_ui_render(&st);
	const mouse_color_t top_plus = mouse_gfx_raster_get_pixel(120, 70);
	const mouse_color_t bot_plus = mouse_gfx_raster_get_pixel(120, 122);

	st.imu.grav_x_q14 = -29;
	st.imu.grav_y_q14 = 0;
	st.imu.grav_z_q14 = 16384;
	st.imu.pitch_ddeg = -1799;
	st.imu.roll_ddeg = 0;
	mouse_ui_render(&st);
	const mouse_color_t top_minus = mouse_gfx_raster_get_pixel(120, 70);
	const mouse_color_t bot_minus = mouse_gfx_raster_get_pixel(120, 122);
	assert((top_plus == top_minus) && (bot_plus == bot_minus) && (top_plus != bot_plus));

	mouse_ui_render_bootloader();
	const uint32_t crc_boot = framebuffer_checksum();

	/* N1 end-to-end render assertion: Face renders LIFTED! (identical to clean surprised
	 * LIFTED!, NOT DROP ALERT) when lifted=true alongside f_drop=true & r_drop=true, while
	 * Radar still displays the raw front/rear drop markers, and link timeout clears host_lifted. */
	struct mouse_console_state st_lift_clean;
	struct mouse_console_state st_lift_drops;
	struct mouse_console_state st_drop_alert;
	mouse_ui_init(&st_lift_clean);
	mouse_ui_init(&st_lift_drops);
	mouse_ui_init(&st_drop_alert);
	assert(mouse_proto_apply_line(
		&st_lift_clean,
		"{\"mood\":\"surprised\",\"pill\":\"LIFTED!\",\"lifted\":true,"
		"\"f_mm\":0,\"f_drop\":false,\"r_mm\":0,\"r_drop\":false}",
		500U, &res));
	assert(mouse_proto_apply_line(
		&st_lift_drops,
		"{\"mood\":\"surprised\",\"pill\":\"LIFTED!\",\"lifted\":true,"
		"\"f_mm\":0,\"f_drop\":true,\"r_mm\":0,\"r_drop\":true}",
		500U, &res));
	assert(mouse_proto_apply_line(
		&st_drop_alert,
		"{\"mood\":\"drop\",\"pill\":\"DROP ALERT\",\"lifted\":false,"
		"\"f_mm\":0,\"f_drop\":true,\"r_mm\":0,\"r_drop\":true}",
		500U, &res));
	mouse_ui_tick(&st_lift_clean, 600U, &ev);
	mouse_ui_tick(&st_lift_drops, 600U, &ev);
	mouse_ui_tick(&st_drop_alert, 600U, &ev);
	mouse_ui_render(&st_lift_clean);
	const uint32_t crc_face_lift_clean = framebuffer_checksum();
	mouse_ui_render(&st_lift_drops);
	const uint32_t crc_face_lift_drops = framebuffer_checksum();
	mouse_ui_render(&st_drop_alert);
	const uint32_t crc_face_drop_alert = framebuffer_checksum();
	assert(crc_face_lift_drops == crc_face_lift_clean);
	assert(crc_face_lift_drops != crc_face_drop_alert);

	st_lift_clean.page = MOUSE_PAGE_RADAR;
	st_lift_drops.page = MOUSE_PAGE_RADAR;
	mouse_ui_render(&st_lift_clean);
	const uint32_t crc_radar_lift_clean = framebuffer_checksum();
	mouse_ui_render(&st_lift_drops);
	const uint32_t crc_radar_lift_drops = framebuffer_checksum();
	assert(crc_radar_lift_drops != crc_radar_lift_clean);

	mouse_ui_tick(&st_lift_drops, 16500U, &ev);
	assert(!st_lift_drops.host_linked && !st_lift_drops.host_lifted &&
	       !st_lift_drops.front_drop && !st_lift_drops.rear_drop);

	assert(crc_face != crc_radar_live);
	assert(crc_radar_live != crc_ctrl);
	assert(crc_ctrl != crc_thought);
	assert(crc_thought != crc_imu);
	assert(crc_imu != crc_boot);
}

/* --- Preview Generator (individual PNGs + 4x3 contact sheet) --- */

struct preview_case {
	const char *name;
	void (*setup)(struct mouse_console_state *st);
};

static void setup_base(struct mouse_console_state *st)
{
	mouse_ui_init(st);
	st->host_linked = true;
	st->host_ever_linked = true;
	st->has_batt = true;
	st->has_tether = true;
	st->now_ms = 650U;
	st->last_host_rx_ms = 600U;
	st->batt_mv = 11840U;
	st->soc_pct = 76;
	st->cpu_temp_c = 46;
}

static void setup_ready(struct mouse_console_state *st)
{
	setup_base(st);
	st->mood = MOUSE_MOOD_READY;
	snprintf(st->pill, sizeof(st->pill), "READY");
}

static void setup_exploring(struct mouse_console_state *st)
{
	setup_base(st);
	st->mood = MOUSE_MOOD_EXPLORING;
	st->gaze_x = 55;
	st->gaze_y = -15;
	snprintf(st->pill, sizeof(st->pill), "CRUISING");
}

static void setup_thinking(struct mouse_console_state *st)
{
	setup_base(st);
	st->mood = MOUSE_MOOD_THINKING;
	st->now_ms = 1100U;
	snprintf(st->pill, sizeof(st->pill), "THINKING");
}

static void setup_petted(struct mouse_console_state *st)
{
	setup_base(st);
	st->mood = MOUSE_MOOD_READY;
	st->pet_until_ms = 3000U;
	snprintf(st->toast, sizeof(st->toast), "PETTED!");
	st->toast_until_ms = 2500U;
}

static void setup_alert(struct mouse_console_state *st)
{
	setup_base(st);
	st->mood = MOUSE_MOOD_ALERT;
	st->gaze_x = -40;
	snprintf(st->pill, sizeof(st->pill), "BOX AHEAD");
}

static void setup_drop(struct mouse_console_state *st)
{
	setup_base(st);
	st->mood = MOUSE_MOOD_DROP;
	st->rear_drop = true;
	st->has_rear_tof = true;
	snprintf(st->pill, sizeof(st->pill), "REAR DROP!");
}

static void setup_charging(struct mouse_console_state *st)
{
	setup_base(st);
	st->mood = MOUSE_MOOD_CHARGING;
	st->charging = true;
	st->tether_connected = true;
	st->batt_mv = 12360U;
	st->soc_pct = 94;
	snprintf(st->pill, sizeof(st->pill), "CHARGING");
}

static void setup_sleepy(struct mouse_console_state *st)
{
	setup_base(st);
	st->mood = MOUSE_MOOD_SLEEPY;
	snprintf(st->pill, sizeof(st->pill), "STANDBY");
}

static void setup_radar(struct mouse_console_state *st)
{
	setup_base(st);
	st->mood = MOUSE_MOOD_EXPLORING;
	st->page = MOUSE_PAGE_RADAR;
	st->has_lidar = true;
	st->has_front_tof = true;
	st->has_rear_tof = true;
	st->front_low_mm = 420U;
	st->rear_low_mm = 290U;
	st->lidar_oct_mm[0] = 680U;
	st->lidar_oct_mm[1] = 440U;
	st->lidar_oct_mm[2] = 920U;
	st->lidar_oct_mm[3] = 1350U;
	st->lidar_oct_mm[4] = 310U;
	st->lidar_oct_mm[5] = 880U;
	st->lidar_oct_mm[6] = 220U;
	st->lidar_oct_mm[7] = 520U;
	st->front_tof_mm[0] = 740U;
	st->front_tof_mm[1] = 420U;
	st->front_tof_mm[2] = 460U;
	st->front_tof_mm[3] = 820U;
	st->rear_tof_mm[0] = 610U;
	st->rear_tof_mm[1] = 290U;
	st->rear_tof_mm[2] = 330U;
	st->rear_tof_mm[3] = 580U;
}

static void setup_controls(struct mouse_console_state *st)
{
	setup_base(st);
	st->mood = MOUSE_MOOD_READY;
	st->page = MOUSE_PAGE_CONTROLS;
	st->poweroff_holding = true;
	st->poweroff_hold_pct = 55U;
}

static void setup_thought(struct mouse_console_state *st)
{
	setup_base(st);
	st->mood = MOUSE_MOOD_THINKING;
	st->page = MOUSE_PAGE_THOUGHT;
	snprintf(st->thought, sizeof(st->thought),
		 "Found a cozy gap beside the cardboard boxes. Checking rear clearance first!");
}

static void setup_imu_lab(struct mouse_console_state *st)
{
	setup_base(st);
	st->mood = MOUSE_MOOD_EXPLORING;
	st->page = MOUSE_PAGE_IMU;
	st->imu.valid = true;
	st->imu.gyro_cal_locked = true;
	st->imu.grav_x_q14 = 3811;
	st->imu.grav_y_q14 = -5199;
	st->imu.grav_z_q14 = -15062;
	st->imu.pitch_ddeg = 142;  /* +14.2 deg */
	st->imu.roll_ddeg = -185;  /* -18.5 deg */
	st->imu.yaw_ddps = 720;    /* +72 dps clockwise */
	st->imu.vib_rms_mg = 64U;
	st->imu.surface = MOUSE_SURF_BUMP;
	st->imu.last_bump_dir = MOUSE_BUMP_FRONT;
	st->imu.last_bump_mg = 420U;
	for (size_t i = 0U; i < MOUSE_IMU_HIST_LEN; ++i) {
		st->imu.vib_hist_mg[i] = (uint16_t)(18U + ((i * 7U) % 55U));
	}
	st->imu.vib_hist_mg[36] = 140U;
	st->imu.vib_hist_mg[37] = 385U;
	st->imu.vib_hist_mg[38] = 240U;
	st->imu.vib_hist_mg[39] = 110U;
}

static int generate_previews(const char *dir)
{
	static const struct preview_case cases[12] = {
		{"01_face_ready", setup_ready},
		{"02_face_exploring", setup_exploring},
		{"03_face_thinking", setup_thinking},
		{"04_face_petted", setup_petted},
		{"05_face_alert", setup_alert},
		{"06_face_drop", setup_drop},
		{"07_face_charging", setup_charging},
		{"08_face_sleepy", setup_sleepy},
		{"09_page_imu", setup_imu_lab},
		{"10_page_radar", setup_radar},
		{"11_page_controls", setup_controls},
		{"12_page_thought", setup_thought},
	};

	const uint32_t cols = 4U;
	const uint32_t rows = 3U;
	const uint32_t pad = 12U;
	const uint32_t sheet_w = (cols * MOUSE_GFX_WIDTH) + ((cols + 1U) * pad);
	const uint32_t sheet_h = (rows * MOUSE_GFX_HEIGHT) + ((rows + 1U) * pad);
	uint8_t *sheet = (uint8_t *)calloc((size_t)sheet_w * sheet_h * 3U, 1U);
	uint8_t *tile = (uint8_t *)malloc(MOUSE_GFX_WIDTH * MOUSE_GFX_HEIGHT * 3U);
	if ((sheet == NULL) || (tile == NULL)) {
		free(sheet);
		free(tile);
		return 1;
	}
	for (size_t i = 0U; i < (size_t)sheet_w * sheet_h; ++i) {
		sheet[(i * 3U) + 0U] = 24U;
		sheet[(i * 3U) + 1U] = 28U;
		sheet[(i * 3U) + 2U] = 38U;
	}

	char path[512];
	for (size_t i = 0U; i < 12U; ++i) {
		struct mouse_console_state st;
		cases[i].setup(&st);
		mouse_ui_render(&st);

		snprintf(path, sizeof(path), "%s/%s.png", dir, cases[i].name);
		if (!save_framebuffer_png(path)) {
			free(sheet);
			free(tile);
			return 1;
		}

		unpack_framebuffer_rgb24(tile);
		const uint32_t col = (uint32_t)(i % cols);
		const uint32_t row = (uint32_t)(i / cols);
		const uint32_t ox = pad + (col * (MOUSE_GFX_WIDTH + pad));
		const uint32_t oy = pad + (row * (MOUSE_GFX_HEIGHT + pad));
		for (uint32_t y = 0U; y < MOUSE_GFX_HEIGHT; ++y) {
			memcpy(&sheet[(((size_t)(oy + y) * sheet_w) + ox) * 3U],
			       &tile[(size_t)y * MOUSE_GFX_WIDTH * 3U], MOUSE_GFX_WIDTH * 3U);
		}
	}

	snprintf(path, sizeof(path), "%s/contact_sheet.png", dir);
	const bool ok = save_rgb24_png(path, sheet_w, sheet_h, sheet);
	free(sheet);
	free(tile);
	if (!ok) {
		return 1;
	}
	printf("Wrote 12 PNG previews + %s\n", path);
	return 0;
}

static size_t sim_b64_encode(const uint8_t *src, size_t len, char *dst, size_t cap)
{
	static const char tbl[] =
		"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
	size_t out = 0U;
	for (size_t i = 0U; i < len; i += 3U) {
		const uint32_t b0 = src[i];
		const uint32_t b1 = ((i + 1U) < len) ? src[i + 1U] : 0U;
		const uint32_t b2 = ((i + 2U) < len) ? src[i + 2U] : 0U;
		const uint32_t triple = (b0 << 16) | (b1 << 8) | b2;
		assert((out + 4U) < cap);
		dst[out++] = tbl[(triple >> 18) & 0x3FU];
		dst[out++] = tbl[(triple >> 12) & 0x3FU];
		dst[out++] = ((i + 1U) < len) ? tbl[(triple >> 6) & 0x3FU] : '=';
		dst[out++] = ((i + 2U) < len) ? tbl[triple & 0x3FU] : '=';
	}
	dst[out] = '\0';
	return out;
}

static void test_color_canvas(void)
{
	struct mouse_console_state st;
	struct mouse_proto_result res;
	struct mouse_ui_events ev;
	mouse_ui_init(&st);

	/* 16-entry palette: index 0 = dark navy (0x0843), index 1 = bright cyan (0x07FF),
	 * index 2 = warm amber (0xFD20), others = white (0xFFFF). */
	const char *pal = "084307FFFD20FFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFF";
	char line[MOUSE_LINK_RX_LINE_MAX];
	snprintf(line, sizeof(line),
		 "{\"cmd\":\"canvas_begin\",\"id\":7,\"w\":104,\"h\":104,\"pal\":\"%s\","
		 "\"title\":\"GOTO SEG 2/3\",\"sub\":\"0.42M LEFT\"}",
		 pal);
	assert(mouse_proto_apply_line(&st, line, 1000U, &res));
	assert(!st.canvas_has_image);

	/* Encode 5408 bytes via PackBits RLE across chunks: first 52 bytes = 0x12 (px0=1, px1=2),
	 * remaining 5356 bytes = 0x00 (index 0). */
	uint32_t off = 0U;
	{
		/* Repeat 0x12 52 times: ctrl = 257 - 52 = 205 (0xCD), val = 0x12. */
		const uint8_t rle0[2] = {205U, 0x12U};
		char b64[16];
		sim_b64_encode(rle0, sizeof(rle0), b64, sizeof(b64));
		snprintf(line, sizeof(line),
			 "{\"cmd\":\"canvas_chunk\",\"id\":7,\"off\":%lu,\"rle\":\"%s\"}",
			 (unsigned long)off, b64);
		assert(mouse_proto_apply_line(&st, line, 1010U, &res));
		off += 52U;
	}
	while (off < MOUSE_CANVAS_BYTES) {
		uint8_t rle[128];
		size_t rlen = 0U;
		const uint32_t chunk_start = off;
		while ((off < MOUSE_CANVAS_BYTES) && ((rlen + 2U) <= sizeof(rle))) {
			uint32_t rem = MOUSE_CANVAS_BYTES - off;
			if (rem > 128U) {
				rem = 128U;
			}
			rle[rlen++] = (uint8_t)(257U - rem);
			rle[rlen++] = 0x00U;
			off += rem;
		}
		char b64[256];
		sim_b64_encode(rle, rlen, b64, sizeof(b64));
		snprintf(line, sizeof(line),
			 "{\"cmd\":\"canvas_chunk\",\"id\":7,\"off\":%lu,\"rle\":\"%s\"}",
			 (unsigned long)chunk_start, b64);
		assert(mouse_proto_apply_line(&st, line, 1020U, &res));
	}
	assert(off == MOUSE_CANVAS_BYTES);

	/* Commit id=7 -> activates canvas, switches to canvas page, emits ACK. */
	assert(mouse_proto_apply_line(&st, "{\"cmd\":\"canvas_commit\",\"id\":7,\"show\":true}",
				      1030U, &res));
	assert(res.has_canvas_ack && (res.canvas_ack_id == 7U) && res.canvas_ack_ok);
	assert(st.canvas_has_image && (st.canvas_active_id == 7U));
	assert(st.page == MOUSE_PAGE_CANVAS);

	/* Verify 2x pixel-crisp blit colors at top-left of viewport (16, 40). */
	mouse_ui_render(&st);
	assert(mouse_gfx_raster_get_pixel(16, 40) == 0x07FFU);
	assert(mouse_gfx_raster_get_pixel(17, 41) == 0x07FFU);
	assert(mouse_gfx_raster_get_pixel(18, 40) == 0xFD20U);
	assert(mouse_gfx_raster_get_pixel(19, 41) == 0xFD20U);
	assert(mouse_gfx_raster_get_pixel(16, 42) == 0x0843U);

	/* Active canvas while linked must NOT auto-home to FACE after 30 s. */
	st.last_host_rx_ms = 39000U;
	mouse_ui_tick(&st, 40000U, &ev);
	assert(st.page == MOUSE_PAGE_CANVAS);

	/* Double-buffering safety: incomplete/out-of-order upload id=8 must NOT disturb id=7. */
	snprintf(line, sizeof(line),
		 "{\"cmd\":\"canvas_begin\",\"id\":8,\"w\":104,\"h\":104,\"pal\":\"%s\"}", pal);
	assert(mouse_proto_apply_line(&st, line, 40050U, &res));
	/* Wrong offset (10 instead of 0) invalidates staging id=8. */
	assert(mouse_proto_apply_line(
		&st, "{\"cmd\":\"canvas_chunk\",\"id\":8,\"off\":10,\"rle\":\"/wA=\"}", 40060U,
		&res));
	assert(mouse_proto_apply_line(&st, "{\"cmd\":\"canvas_commit\",\"id\":8,\"show\":true}",
				      40070U, &res));
	assert(res.has_canvas_ack && (res.canvas_ack_id == 8U) && !res.canvas_ack_ok);
	assert(st.canvas_has_image && (st.canvas_active_id == 7U));

	/* Malformed JSON carrying canvas_clear must leave active canvas untouched. */
	assert(!mouse_proto_apply_line(&st, "{\"cmd\":\"canvas_clear\",\"bad\":}", 40080U, &res));
	assert(st.canvas_has_image && (st.canvas_active_id == 7U));

	/* Valid canvas_clear wipes active canvas and returns to FACE. */
	assert(mouse_proto_apply_line(&st, "{\"cmd\":\"canvas_clear\"}", 40090U, &res));
	assert(!st.canvas_has_image && (st.canvas_active_id == 0U));
	assert(st.page == MOUSE_PAGE_FACE);

	/* Helper to stream a minimal valid canvas (all 0x11) with explicit id + ack test. */
	/* B1 (released STOP deferred tap): canvas_commit(show:true) must NOT cancel STOP! */
	st.page = MOUSE_PAGE_CONTROLS;
	snprintf(line, sizeof(line),
		 "{\"cmd\":\"canvas_begin\",\"id\":9,\"w\":104,\"h\":104,\"pal\":\"%s\"}", pal);
	assert(mouse_proto_apply_line(&st, line, 50000U, &res));
	{
		uint32_t boff = 0U;
		while (boff < MOUSE_CANVAS_BYTES) {
			uint8_t rle[128];
			size_t rlen = 0U;
			const uint32_t start_off = boff;
			while ((boff < MOUSE_CANVAS_BYTES) && ((rlen + 2U) <= sizeof(rle))) {
				uint32_t rem = MOUSE_CANVAS_BYTES - boff;
				if (rem > 128U) {
					rem = 128U;
				}
				rle[rlen++] = (uint8_t)(257U - rem);
				rle[rlen++] = 0x11U;
				boff += rem;
			}
			char b64[256];
			sim_b64_encode(rle, rlen, b64, sizeof(b64));
			snprintf(line, sizeof(line),
				 "{\"cmd\":\"canvas_chunk\",\"id\":9,\"off\":%lu,\"rle\":\"%s\","
				 "\"ack\":true}",
				 (unsigned long)start_off, b64);
			assert(mouse_proto_apply_line(&st, line, 50005U, &res));
			assert(res.has_canvas_chunk_ack && (res.canvas_ack_id == 9U) &&
			       (res.canvas_ack_off == start_off) && res.canvas_ack_ok);
		}
	}
	/* Touch STOP at 50010, release STOP at 50050 (enters 35 ms deferred window). */
	mouse_ui_touch_down(&st, 120, 76, 50010U, &ev);
	mouse_ui_touch_up(&st, 50050U, &ev);
	assert(st.pending_tap_ctrl == MOUSE_CTRL_STOP);
	/* Receive canvas_commit(show:true) at 50060 BEFORE deferred tap commits! */
	assert(mouse_proto_apply_line(&st, "{\"cmd\":\"canvas_commit\",\"id\":9,\"show\":true}",
				      50060U, &res));
	assert(res.has_canvas_ack && res.canvas_ack_ok &&
	       (res.canvas_ack_page == MOUSE_PAGE_CONTROLS));
	assert(st.canvas_has_image && (st.canvas_active_id == 9U));
	assert(st.page == MOUSE_PAGE_CONTROLS);
	assert(st.pending_tap_ctrl == MOUSE_CTRL_STOP);
	/* Deferred tap fires cleanly at 50100 -> emits MOUSE_ACT_STOP! */
	mouse_ui_tick(&st, 50100U, &ev);
	assert(ev.action == MOUSE_ACT_STOP);

	/* B1 (pressed STOP contact): canvas_commit(show:true) while finger is DOWN on STOP. */
	snprintf(line, sizeof(line),
		 "{\"cmd\":\"canvas_begin\",\"id\":10,\"w\":104,\"h\":104,\"pal\":\"%s\"}", pal);
	assert(mouse_proto_apply_line(&st, line, 51000U, &res));
	{
		uint32_t boff = 0U;
		while (boff < MOUSE_CANVAS_BYTES) {
			uint8_t rle[128];
			size_t rlen = 0U;
			const uint32_t start_off = boff;
			while ((boff < MOUSE_CANVAS_BYTES) && ((rlen + 2U) <= sizeof(rle))) {
				uint32_t rem = MOUSE_CANVAS_BYTES - boff;
				if (rem > 128U) {
					rem = 128U;
				}
				rle[rlen++] = (uint8_t)(257U - rem);
				rle[rlen++] = 0x22U;
				boff += rem;
			}
			char b64[256];
			sim_b64_encode(rle, rlen, b64, sizeof(b64));
			snprintf(line, sizeof(line),
				 "{\"cmd\":\"canvas_chunk\",\"id\":10,\"off\":%lu,\"rle\":\"%s\"}",
				 (unsigned long)start_off, b64);
			assert(mouse_proto_apply_line(&st, line, 51005U, &res));
		}
	}
	mouse_ui_touch_down(&st, 120, 76, 51010U, &ev);
	assert(mouse_proto_apply_line(&st, "{\"cmd\":\"canvas_commit\",\"id\":10,\"show\":true}",
				      51020U, &res));
	assert(res.has_canvas_ack && res.canvas_ack_ok &&
	       (res.canvas_ack_page == MOUSE_PAGE_CONTROLS));
	assert(st.page == MOUSE_PAGE_CONTROLS && st.touch_down && !st.touch_cancelled);
	mouse_ui_touch_up(&st, 51040U, &ev);
	mouse_ui_tick(&st, 51090U, &ev);
	assert(ev.action == MOUSE_ACT_STOP);

	/* N1 (user swipe after canvas_begin): commit(show:true) publishes without snapping back. */
	snprintf(line, sizeof(line),
		 "{\"cmd\":\"canvas_begin\",\"id\":11,\"w\":104,\"h\":104,\"pal\":\"%s\"}", pal);
	assert(mouse_proto_apply_line(&st, line, 52000U, &res));
	mouse_ui_cycle_page(&st, 1, 52005U, &ev); /* User leaves Controls -> Thought */
	assert(st.page == MOUSE_PAGE_THOUGHT);
	{
		uint32_t boff = 0U;
		while (boff < MOUSE_CANVAS_BYTES) {
			uint8_t rle[128];
			size_t rlen = 0U;
			const uint32_t start_off = boff;
			while ((boff < MOUSE_CANVAS_BYTES) && ((rlen + 2U) <= sizeof(rle))) {
				uint32_t rem = MOUSE_CANVAS_BYTES - boff;
				if (rem > 128U) {
					rem = 128U;
				}
				rle[rlen++] = (uint8_t)(257U - rem);
				rle[rlen++] = 0x11U;
				boff += rem;
			}
			char b64[256];
			sim_b64_encode(rle, rlen, b64, sizeof(b64));
			snprintf(line, sizeof(line),
				 "{\"cmd\":\"canvas_chunk\",\"id\":11,\"off\":%lu,\"rle\":\"%s\"}",
				 (unsigned long)start_off, b64);
			assert(mouse_proto_apply_line(&st, line, 52010U, &res));
		}
	}
	assert(mouse_proto_apply_line(&st, "{\"cmd\":\"canvas_commit\",\"id\":11,\"show\":true}",
				      52020U, &res));
	assert(res.has_canvas_ack && res.canvas_ack_ok &&
	       (res.canvas_ack_page == MOUSE_PAGE_THOUGHT));
	assert(st.canvas_active_id == 11U);
	assert(st.page == MOUSE_PAGE_THOUGHT);

	/* B4: Canvas page renders distinct visuals for shutdown and local IMU lift toast! */
	st.page = MOUSE_PAGE_CANVAS;
	st.host_linked = true;
	st.last_host_rx_ms = 53000U;
	st.now_ms = 53000U;
	st.host_lifted = false;
	st.front_drop = false;
	st.rear_drop = false;
	st.host_shutdown = false;
	st.mood = MOUSE_MOOD_SLEEPY;
	mouse_ui_render(&st);
	const uint32_t crc_standby = framebuffer_checksum();

	assert(mouse_proto_apply_line(
		&st, "{\"mood\":\"sleepy\",\"pill\":\"POWER OFF\",\"shutdown\":true}", 53010U,
		&res));
	assert(st.host_shutdown);
	mouse_ui_render(&st);
	const uint32_t crc_shutdown = framebuffer_checksum();
	assert(crc_shutdown != crc_standby);

	/* Clear shutdown and verify local IMU LIFTED! toast renders distinctly from plain surprise. */
	assert(mouse_proto_apply_line(&st, "{\"mood\":\"surprised\",\"shutdown\":false}", 53020U,
				      &res));
	st.toast_until_ms = 0U;
	st.toast[0] = '\0';
	mouse_ui_render(&st);
	const uint32_t crc_plain_surp = framebuffer_checksum();

	struct mouse_imu_snapshot snap = {0};
	snap.valid = true;
	struct mouse_imu_events imu_ev = {0};
	imu_ev.lift_detected = true;
	mouse_ui_apply_imu_snapshot(&st, &snap, &imu_ev, 53030U, &ev);
	st.now_ms = 53030U;
	mouse_ui_render(&st);
	const uint32_t crc_local_lift = framebuffer_checksum();
	assert(crc_local_lift != crc_plain_surp);

	/* N3: Checked uint32_t ID parsing does NOT alias INT32_MAX, INT32_MAX+1, UINT32_MAX,
	 * and rejects overflow, negative, or fractional IDs. */
	snprintf(line, sizeof(line),
		 "{\"cmd\":\"canvas_begin\",\"id\":2147483647,\"w\":104,\"h\":104,\"pal\":\"%s\"}",
		 pal);
	assert(mouse_proto_apply_line(&st, line, 54000U, &res));
	/* Chunk with INT32_MAX+1 (2147483648) must NOT match INT32_MAX staging slot! */
	assert(mouse_proto_apply_line(
		&st,
		"{\"cmd\":\"canvas_chunk\",\"id\":2147483648,\"off\":0,\"rle\":\"/wA=\",\"ack\":true}",
		54010U, &res));
	assert(res.has_canvas_chunk_ack && (res.canvas_ack_id == 2147483648U) &&
	       !res.canvas_ack_ok);
	/* Commit with UINT32_MAX (4294967295) must NOT commit INT32_MAX! */
	assert(mouse_proto_apply_line(
		&st, "{\"cmd\":\"canvas_commit\",\"id\":4294967295,\"show\":true}", 54020U,
		&res));
	assert(res.has_canvas_ack && (res.canvas_ack_id == 4294967295U) && !res.canvas_ack_ok);
	/* Overflow (UINT32_MAX+1), negative, and fractional IDs must fail parse. */
	assert(!mouse_proto_apply_line(&st, "{\"cmd\":\"canvas_commit\",\"id\":4294967296}", 54030U,
				       &res));
	assert(!mouse_proto_apply_line(&st, "{\"cmd\":\"canvas_commit\",\"id\":-1}", 54031U, &res));
	assert(!mouse_proto_apply_line(&st, "{\"cmd\":\"canvas_commit\",\"id\":1.5}", 54032U,
				       &res));

	/* N2: MED priority canvas ACK survives a full LOW queue while HIGH STOP preempts MED. */
	struct mouse_tx_queue txq;
	mouse_tx_queue_init(&txq);
	for (uint32_t i = 0U; i < MOUSE_LINK_TX_LO_SLOTS; ++i) {
		assert(mouse_tx_queue_enqueue(&txq, MOUSE_TX_PRIO_LOW, "{\"ev\":\"imu\"}\n", 13U));
	}
	assert(!mouse_tx_queue_enqueue(&txq, MOUSE_TX_PRIO_LOW, "{\"ev\":\"imu\"}\n", 13U));
	assert(mouse_tx_queue_enqueue(&txq, MOUSE_TX_PRIO_MED,
				      "{\"ev\":\"canvas\",\"id\":11,\"ok\":true}\n", 33U));
	assert(mouse_tx_queue_enqueue(&txq, MOUSE_TX_PRIO_HIGH, "{\"ev\":\"action\",\"act\":\"stop\"}\n",
				      29U));
	const uint8_t *p = NULL;
	size_t n = 0U;
	assert(mouse_tx_queue_peek(&txq, &p, &n));
	assert((n == 29U) && (memcmp(p, "{\"ev\":\"action\",\"act\":\"stop\"}\n", 29U) == 0));
	mouse_tx_queue_advance(&txq, n);
	assert(mouse_tx_queue_peek(&txq, &p, &n));
	assert((n == 33U) && (memcmp(p, "{\"ev\":\"canvas\",\"id\":11,\"ok\":true}\n", 33U) == 0));

	/* B3: Prolonged link loss clears stale cached canvas so reconnect cannot re-pin it. */
	st.host_linked = false;
	st.last_host_rx_ms = 53000U;
	assert(st.canvas_has_image);
	mouse_ui_tick(&st, 85000U, &ev);
	assert(!st.canvas_has_image && (st.canvas_active_id == 0U));
}

int main(int argc, char **argv)
{
	if ((argc >= 2) && (strcmp(argv[1], "--test") == 0)) {
		test_protocol();
		test_color_canvas();
		test_touch_ownership_and_gestures();
		test_imu_and_link_framing();
		test_render_and_stale_radar();
		printf("console-sim: all unit tests passed.\n");
		return 0;
	}
	if ((argc >= 3) && (strcmp(argv[1], "--preview") == 0)) {
		return generate_previews(argv[2]);
	}

	fprintf(stderr, "Usage:\n  %s --test\n  %s --preview <out-dir>\n", argv[0], argv[0]);
	return 2;
}
