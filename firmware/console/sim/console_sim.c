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

#include "console_proto.h"
#include "console_state.h"
#include "console_ui.h"
#include "graphics.h"
#include "graphics_raster.h"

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
	ihdr[8] = 8U;  /* bit depth */
	ihdr[9] = 2U;  /* RGB */
	ihdr[10] = 0U; /* deflate */
	ihdr[11] = 0U; /* filter */
	ihdr[12] = 0U; /* non-interlaced */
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
		raw[(size_t)y * row_raw] = 0U; /* filter type None */
		memcpy(&raw[((size_t)y * row_raw) + 1U], &rgb[(size_t)y * (size_t)w * 3U],
		       (size_t)w * 3U);
	}

	/* Wrap raw scanlines in valid zlib stream of uncompressed DEFLATE stored blocks. */
	size_t zpos = 0U;
	zbuf[zpos++] = 0x78U; /* CMF: 32K window, deflate */
	zbuf[zpos++] = 0x01U; /* FLG: no dict, check bits */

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
	assert(res.parsed_ok);
	assert(res.state_updated);
	assert(st.host_linked);
	assert(st.last_host_rx_ms == 1000U);
	assert(st.mood == MOUSE_MOOD_EXPLORING);
	assert(strcmp(st.pill, "CRUISING") == 0);
	assert(strcmp(st.thought, "Checking behind \"box\" now!") == 0);
	assert(st.batt_mv == 11840U);
	assert(st.soc_pct == 76);
	assert(!st.charging);
	assert(!st.tether_connected);
	assert(st.cpu_temp_c == 46);
	assert(st.gaze_x == 40 && st.gaze_y == -20);
	assert(st.front_low_mm == 420U && !st.front_drop);
	assert(st.rear_low_mm == 290U && !st.rear_drop);
	assert(st.lidar_oct_mm[0] == 1200U && st.lidar_oct_mm[4] == 260U);
	assert(st.front_tof_mm[1] == 420U && st.rear_tof_mm[2] == 290U);
	assert(res.has_backlight && res.backlight_pct == 85U && st.backlight_pct == 85U);
	assert(res.has_beep && res.beep_hz == 1320U && res.beep_ms == 60U);

	/* Malformed/truncated line must fail atomically without mutating state. */
	assert(!mouse_proto_apply_line(&st, "{\"mood\":\"drop\",\"batt_mv\":999", 2000U, &res));
	assert(!res.parsed_ok);
	assert(st.mood == MOUSE_MOOD_EXPLORING);
	assert(st.batt_mv == 11840U);

	/* Commands & clamping. */
	assert(mouse_proto_apply_line(&st, "{\"cmd\":\"ping\",\"bl\":999,\"page\":\"radar\"}",
				      2500U, &res));
	assert(res.req_ping);
	assert(res.has_backlight && res.backlight_pct == 100U);
	assert(res.has_page && res.page == MOUSE_PAGE_RADAR && st.page == MOUSE_PAGE_RADAR);

	assert(mouse_proto_apply_line(&st, "{\"cmd\":\"bootloader\"}", 2600U, &res));
	assert(res.req_bootloader);

	/* Outgoing NDJSON formatters. */
	char buf[160];
	const size_t n_boot = mouse_proto_fmt_boot(buf, sizeof(buf), true, 0x6bU);
	assert((n_boot > 10U) && (strstr(buf, "\"ev\":\"boot\"") != NULL) &&
	       (buf[n_boot - 1U] == '\n'));

	const size_t n_act = mouse_proto_fmt_action(buf, sizeof(buf), MOUSE_ACT_STOP, 120, 70, 3000U);
	assert((n_act > 10U) && (strstr(buf, "\"act\":\"stop\"") != NULL));

	const size_t n_pong = mouse_proto_fmt_pong(buf, sizeof(buf), &st);
	assert((n_pong > 10U) && (strstr(buf, "\"ev\":\"pong\"") != NULL));
}

static void test_touch_and_imu(void)
{
	struct mouse_console_state st;
	struct mouse_ui_events ev;
	mouse_ui_init(&st);

	/* Tap on face triggers PETTED + MOUSE_ACT_PET. */
	mouse_ui_touch_down(&st, 120, 120, 1000U, &ev);
	mouse_ui_touch_up(&st, 1080U, &ev);
	assert(ev.action == MOUSE_ACT_PET);
	assert(ev.play_tone);
	assert(mouse_ui_effective_mood(&st) == MOUSE_MOOD_PETTED);

	/* Swipe left advances FACE -> RADAR; hardware gesture within debounce must not double-skip. */
	mouse_ui_touch_down(&st, 190, 140, 1200U, &ev);
	mouse_ui_touch_move(&st, 150, 142, 1250U, &ev);
	assert(ev.page_changed && st.page == MOUSE_PAGE_RADAR);
	mouse_ui_hardware_swipe(&st, 1, 1270U, &ev);
	assert(!ev.page_changed && st.page == MOUSE_PAGE_RADAR);
	mouse_ui_touch_up(&st, 1280U, &ev);

	/* Standalone hardware swipe left advances RADAR -> CONTROLS cleanly. */
	mouse_ui_hardware_swipe(&st, 1, 1600U, &ev);
	assert(ev.page_changed && st.page == MOUSE_PAGE_CONTROLS);

	/* Tap STOP button. */
	mouse_ui_touch_down(&st, 120, 70, 1600U, &ev);
	mouse_ui_touch_up(&st, 1660U, &ev);
	assert(ev.action == MOUSE_ACT_STOP);

	/* Tap UNPLUGGED clears tether. */
	st.tether_connected = true;
	mouse_ui_touch_down(&st, 120, 120, 1800U, &ev);
	mouse_ui_touch_up(&st, 1860U, &ev);
	assert(ev.action == MOUSE_ACT_UNPLUGGED);
	assert(!st.tether_connected);

	/* Partial hold on POWER OFF must NOT fire. */
	mouse_ui_touch_down(&st, 120, 225, 2000U, &ev);
	mouse_ui_tick(&st, 3200U, &ev);
	assert(ev.action == MOUSE_ACT_NONE);
	assert(st.poweroff_hold_pct >= 50U && st.poweroff_hold_pct < 100U);
	mouse_ui_touch_up(&st, 3250U, &ev);
	assert(ev.action == MOUSE_ACT_NONE);
	assert(st.poweroff_hold_pct == 0U);

	/* Full 2s hold on POWER OFF fires exactly once. */
	mouse_ui_touch_down(&st, 120, 225, 4000U, &ev);
	mouse_ui_tick(&st, 5999U, &ev);
	assert(ev.action == MOUSE_ACT_NONE);
	mouse_ui_tick(&st, 6000U, &ev);
	assert(ev.action == MOUSE_ACT_POWER_OFF);
	mouse_ui_tick(&st, 6500U, &ev);
	assert(ev.action == MOUSE_ACT_NONE);
	mouse_ui_touch_up(&st, 6600U, &ev);

	/* Idle 30s returns automatically to FACE page. */
	mouse_ui_tick(&st, 40000U, &ev);
	assert(ev.page_changed && st.page == MOUSE_PAGE_FACE);

	/* IMU roll (-ay) shifts eyes right/left; resting pitch (ax) stays centered; bump triggers SURPRISED. */
	mouse_ui_apply_imu(&st, 580, 0, -815, 0, 0, 0, 40900U, &ev);
	assert(st.imu_valid && (st.tilt_eye_x == 0) && (st.tilt_eye_y == 0));
	mouse_ui_apply_imu(&st, 580, -400, -710, 0, 0, 0, 41000U, &ev);
	assert(st.tilt_eye_x > 0);
	mouse_ui_apply_imu(&st, 2200, 0, 500, 0, 0, 0, 41200U, &ev);
	assert(ev.play_tone);
	st.now_ms = 41300U;
	assert(mouse_ui_effective_mood(&st) == MOUSE_MOOD_SURPRISED);

	st.rear_drop = true;
	assert(mouse_ui_effective_mood(&st) == MOUSE_MOOD_DROP);
}

static void test_render_smoke(void)
{
	struct mouse_console_state st;
	mouse_ui_init(&st);
	st.now_ms = 500U;
	st.batt_mv = 11920U;
	st.soc_pct = 82;
	st.host_linked = true;

	mouse_ui_render(&st);
	const uint32_t crc_face = framebuffer_checksum();

	st.page = MOUSE_PAGE_RADAR;
	st.front_low_mm = 420U;
	st.rear_low_mm = 280U;
	st.lidar_oct_mm[0] = 600U;
	st.lidar_oct_mm[2] = 450U;
	mouse_ui_render(&st);
	const uint32_t crc_radar = framebuffer_checksum();

	st.page = MOUSE_PAGE_CONTROLS;
	mouse_ui_render(&st);
	const uint32_t crc_ctrl = framebuffer_checksum();

	st.page = MOUSE_PAGE_THOUGHT;
	mouse_ui_render(&st);
	const uint32_t crc_thought = framebuffer_checksum();

	mouse_ui_render_bootloader();
	const uint32_t crc_boot = framebuffer_checksum();

	assert(crc_face != crc_radar);
	assert(crc_radar != crc_ctrl);
	assert(crc_ctrl != crc_thought);
	assert(crc_thought != crc_boot);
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

static void setup_surprised(struct mouse_console_state *st)
{
	setup_base(st);
	st->mood = MOUSE_MOOD_SURPRISED;
	snprintf(st->pill, sizeof(st->pill), "WHOA!");
}

static void setup_radar(struct mouse_console_state *st)
{
	setup_base(st);
	st->mood = MOUSE_MOOD_EXPLORING;
	st->page = MOUSE_PAGE_RADAR;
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
		{"09_face_surprised", setup_surprised},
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
	/* Neutral slate background for contact sheet gutters. */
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

int main(int argc, char **argv)
{
	if ((argc >= 2) && (strcmp(argv[1], "--test") == 0)) {
		test_protocol();
		test_touch_and_imu();
		test_render_smoke();
		printf("console-sim: all unit tests passed.\n");
		return 0;
	}
	if ((argc >= 3) && (strcmp(argv[1], "--preview") == 0)) {
		return generate_previews(argv[2]);
	}

	fprintf(stderr, "Usage:\n  %s --test\n  %s --preview <out-dir>\n", argv[0], argv[0]);
	return 2;
}
