//! 128×32 1-bit monochrome pixel canvas, variable-width 5 px micro font, comic
//! speech bubble renderer, PackBits RLE + `T=31` UART encoder, and tiny animated
//! pixel-mouse actor for Mouse's SSD1306 OLED (ESP32 firmware v8+).

use std::fmt::Write as _;

use crate::motion::OledStatus;

pub const OLED_WIDTH: usize = 128;
pub const OLED_HEIGHT: usize = 32;
pub const OLED_BYTES: usize = (OLED_WIDTH * OLED_HEIGHT) / 8;

/// 128×32 1-bit monochrome framebuffer in native SSD1306 page layout
/// (`buf[(y / 8) * 128 + x] & (1 << (y % 8))`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct OledCanvas {
    buf: [u8; OLED_BYTES],
}

impl Default for OledCanvas {
    fn default() -> Self {
        Self::new()
    }
}

impl OledCanvas {
    pub const fn new() -> Self {
        Self {
            buf: [0u8; OLED_BYTES],
        }
    }

    pub const fn from_raw(buf: [u8; OLED_BYTES]) -> Self {
        Self { buf }
    }

    pub const fn as_bytes(&self) -> &[u8; OLED_BYTES] {
        &self.buf
    }

    pub fn clear(&mut self) {
        self.buf.fill(0);
    }

    #[inline]
    pub fn set_px(&mut self, x: i32, y: i32, on: bool) {
        if !(0..OLED_WIDTH as i32).contains(&x) || !(0..OLED_HEIGHT as i32).contains(&y) {
            return;
        }
        let ux = x as usize;
        let uy = y as usize;
        let idx = (uy / 8) * OLED_WIDTH + ux;
        let mask = 1u8 << (uy % 8);
        if on {
            self.buf[idx] |= mask;
        } else {
            self.buf[idx] &= !mask;
        }
    }

    #[inline]
    pub fn get_px(&self, x: i32, y: i32) -> bool {
        if !(0..OLED_WIDTH as i32).contains(&x) || !(0..OLED_HEIGHT as i32).contains(&y) {
            return false;
        }
        let ux = x as usize;
        let uy = y as usize;
        let idx = (uy / 8) * OLED_WIDTH + ux;
        (self.buf[idx] & (1u8 << (uy % 8))) != 0
    }

    pub fn fill_rect(&mut self, x: i32, y: i32, w: i32, h: i32, on: bool) {
        if w <= 0 || h <= 0 {
            return;
        }
        for py in y..(y + h) {
            for px in x..(x + w) {
                self.set_px(px, py, on);
            }
        }
    }

    pub fn draw_hline(&mut self, x: i32, y: i32, w: i32, on: bool) {
        for px in x..(x + w) {
            self.set_px(px, y, on);
        }
    }

    pub fn draw_vline(&mut self, x: i32, y: i32, h: i32, on: bool) {
        for py in y..(y + h) {
            self.set_px(x, py, on);
        }
    }

    /// Draw a 1 px outline box with single-pixel rounded corners.
    pub fn draw_rounded_box(&mut self, x: i32, y: i32, w: i32, h: i32) {
        if w < 4 || h < 4 {
            return;
        }
        self.draw_hline(x + 1, y, w - 2, true);
        self.draw_hline(x + 1, y + h - 1, w - 2, true);
        self.draw_vline(x, y + 1, h - 2, true);
        self.draw_vline(x + w - 1, y + 1, h - 2, true);
    }

    /// Blit an ASCII-art pixel sprite: `'#'` sets pixel ON, `'.'` clears pixel
    /// OFF (opaque dark cutout for eyes), and `' '` is transparent.
    pub fn draw_sprite(&mut self, x: i32, y: i32, rows: &[&str], flip_x: bool) {
        let width = rows.iter().map(|r| r.len()).max().unwrap_or(0) as i32;
        for (dy, row) in rows.iter().enumerate() {
            for (dx, ch) in row.bytes().enumerate() {
                let px = if flip_x {
                    x + (width - 1 - dx as i32)
                } else {
                    x + dx as i32
                };
                let py = y + dy as i32;
                match ch {
                    b'#' => self.set_px(px, py, true),
                    b'.' => self.set_px(px, py, false),
                    _ => {}
                }
            }
        }
    }

    /// Draw a single variable-width 5 px-tall glyph and return its advance width.
    pub fn draw_char_5px(&mut self, x: i32, y: i32, ch: char, on: bool) -> i32 {
        let (w, rows) = glyph_5px(ch);
        for (dy, &bits) in rows.iter().enumerate() {
            for dx in 0..w {
                if (bits & (1u8 << (w - 1 - dx))) != 0 {
                    self.set_px(x + dx as i32, y + dy as i32, on);
                }
            }
        }
        w as i32
    }

    /// Draw a string in the crisp 5 px pixel font with 1 px inter-glyph spacing.
    pub fn draw_text_5px(&mut self, x: i32, y: i32, text: &str, on: bool) -> i32 {
        let mut cursor = x;
        for (idx, ch) in text.chars().enumerate() {
            if idx > 0 {
                cursor += 1;
            }
            cursor += self.draw_char_5px(cursor, y, ch, on);
        }
        cursor - x
    }

    /// Encode this 512-byte framebuffer as an ESP32 `v8` `T=31` UART JSON line,
    /// using PackBits RLE (`"r"`) whenever smaller than raw (`"b"`).
    pub fn encode_t31_uart_line(&self) -> String {
        let rle = encode_packbits_rle(&self.buf);
        if rle.len() < self.buf.len() {
            let b64 = base64_encode(&rle);
            format!("{{\"T\":31,\"r\":\"{b64}\"}}\n")
        } else {
            let b64 = base64_encode(&self.buf);
            format!("{{\"T\":31,\"b\":\"{b64}\"}}\n")
        }
    }

    /// Encode the raw 512-byte framebuffer as standard base64 (for HTTP/API inspection).
    pub fn to_raw_base64(&self) -> String {
        base64_encode(&self.buf)
    }

    /// Render a 128×32 ASCII preview (useful for diagnostics and snapshot tests).
    pub fn to_ascii_preview(&self) -> String {
        let mut out = String::with_capacity((OLED_WIDTH + 1) * OLED_HEIGHT);
        for y in 0..OLED_HEIGHT as i32 {
            for x in 0..OLED_WIDTH as i32 {
                let _ = out.write_char(if self.get_px(x, y) { '#' } else { '.' });
            }
            out.push('\n');
        }
        out
    }
}

/// Measure rendered pixel width of `text` in the 5 px micro font.
pub fn measure_text_5px(text: &str) -> i32 {
    let mut total = 0i32;
    for (idx, ch) in text.chars().enumerate() {
        if idx > 0 {
            total += 1;
        }
        total += glyph_5px(ch).0 as i32;
    }
    total
}

/// Word-wrap `text` into pixel-width-bounded lines for the 5 px micro font.
pub fn wrap_text_px(text: &str, max_px: i32) -> Vec<String> {
    let max_px = max_px.max(12);
    let mut lines = Vec::new();
    for raw_line in text.lines() {
        let words: Vec<&str> = raw_line.split_whitespace().collect();
        if words.is_empty() {
            continue;
        }
        let mut cur = String::new();
        for word in words {
            let clean: String = word
                .chars()
                .map(|c| if c.is_ascii_graphic() { c } else { ' ' })
                .collect();
            let clean = clean.trim();
            if clean.is_empty() {
                continue;
            }
            let candidate = if cur.is_empty() {
                clean.to_owned()
            } else {
                format!("{cur} {clean}")
            };
            if measure_text_5px(&candidate) <= max_px {
                cur = candidate;
            } else {
                if !cur.is_empty() {
                    lines.push(std::mem::take(&mut cur));
                }
                if measure_text_5px(clean) <= max_px {
                    cur = clean.to_owned();
                } else {
                    // Hard-split an unbreakable long token by pixel width.
                    let mut chunk = String::new();
                    for ch in clean.chars() {
                        let mut next = chunk.clone();
                        next.push(ch);
                        if !chunk.is_empty() && measure_text_5px(&next) > max_px {
                            lines.push(chunk);
                            chunk = String::new();
                        }
                        chunk.push(ch);
                    }
                    cur = chunk;
                }
            }
        }
        if !cur.is_empty() {
            lines.push(cur);
        }
    }
    lines
}

/// Decode a caller-supplied base64 128×32 bitmap (either 512 raw SSD1306 bytes
/// or PackBits-RLE compressed to exactly 512 bytes).
pub fn decode_oled_bitmap_b64(b64: &str) -> Result<[u8; OLED_BYTES], String> {
    let trimmed = b64.trim();
    let bytes = base64_decode(trimmed).ok_or_else(|| "invalid base64 in bitmap_b64".to_owned())?;
    if bytes.len() == OLED_BYTES {
        let mut out = [0u8; OLED_BYTES];
        out.copy_from_slice(&bytes);
        return Ok(out);
    }
    decode_packbits_rle(&bytes)
        .ok_or_else(|| "bitmap_b64 must decode to 512 raw bytes or valid PackBits RLE".to_owned())
}

pub fn encode_packbits_rle(data: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(data.len() / 2);
    let mut i = 0;
    while i < data.len() {
        let mut run = 1;
        while i + run < data.len() && run < 128 && data[i + run] == data[i] {
            run += 1;
        }
        if run >= 3 {
            out.push((257 - run) as u8);
            out.push(data[i]);
            i += run;
        } else {
            let start = i;
            let mut lit = 0;
            while i < data.len() && lit < 128 {
                let mut ahead = 1;
                while i + ahead < data.len() && ahead < 3 && data[i + ahead] == data[i] {
                    ahead += 1;
                }
                if ahead >= 3 {
                    break;
                }
                i += 1;
                lit += 1;
            }
            out.push((lit - 1) as u8);
            out.extend_from_slice(&data[start..start + lit]);
        }
    }
    out
}

pub fn decode_packbits_rle(src: &[u8]) -> Option<[u8; OLED_BYTES]> {
    let mut out = [0u8; OLED_BYTES];
    let mut si = 0usize;
    let mut di = 0usize;
    while si < src.len() {
        let ctrl = src[si];
        si += 1;
        if ctrl < 128 {
            let run = ctrl as usize + 1;
            if si + run > src.len() || di + run > OLED_BYTES {
                return None;
            }
            out[di..di + run].copy_from_slice(&src[si..si + run]);
            si += run;
            di += run;
        } else if ctrl > 128 {
            let run = 257usize - ctrl as usize;
            if si >= src.len() || di + run > OLED_BYTES {
                return None;
            }
            let val = src[si];
            si += 1;
            out[di..di + run].fill(val);
            di += run;
        }
    }
    (di == OLED_BYTES).then_some(out)
}

pub fn base64_encode(data: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(data.len().div_ceil(3) * 4);
    for chunk in data.chunks(3) {
        let b0 = chunk[0] as u32;
        let b1 = chunk.get(1).copied().unwrap_or(0) as u32;
        let b2 = chunk.get(2).copied().unwrap_or(0) as u32;
        let triple = (b0 << 16) | (b1 << 8) | b2;
        out.push(TABLE[((triple >> 18) & 0x3F) as usize] as char);
        out.push(TABLE[((triple >> 12) & 0x3F) as usize] as char);
        out.push(if chunk.len() > 1 {
            TABLE[((triple >> 6) & 0x3F) as usize] as char
        } else {
            '='
        });
        out.push(if chunk.len() > 2 {
            TABLE[(triple & 0x3F) as usize] as char
        } else {
            '='
        });
    }
    out
}

pub fn base64_decode(src: &str) -> Option<Vec<u8>> {
    let bytes = src.as_bytes();
    if !bytes.len().is_multiple_of(4) {
        return None;
    }
    let val = |b: u8| -> Option<u8> {
        match b {
            b'A'..=b'Z' => Some(b - b'A'),
            b'a'..=b'z' => Some(b - b'a' + 26),
            b'0'..=b'9' => Some(b - b'0' + 52),
            b'+' => Some(62),
            b'/' => Some(63),
            _ => None,
        }
    };
    let mut out = Vec::with_capacity((bytes.len() / 4) * 3);
    let (chunks, _) = bytes.as_chunks::<4>();
    for (idx, chunk) in chunks.iter().enumerate() {
        let last = idx * 4 + 4 == bytes.len();
        let v0 = val(chunk[0])?;
        let v1 = val(chunk[1])?;
        let pad2 = chunk[2] == b'=';
        let pad3 = chunk[3] == b'=';
        if pad2 && !pad3 {
            return None;
        }
        if (pad2 || pad3) && !last {
            return None;
        }
        let v2 = if pad2 { 0 } else { val(chunk[2])? };
        let v3 = if pad3 { 0 } else { val(chunk[3])? };
        out.push((v0 << 2) | (v1 >> 4));
        if !pad2 {
            out.push(((v1 & 0x0F) << 4) | (v2 >> 2));
        }
        if !pad3 {
            out.push(((v2 & 0x03) << 6) | v3);
        }
    }
    Some(out)
}

/// High-level scene request rendered onto the 128×32 OLED by [`OledMouseActor`].
#[derive(Clone, Debug)]
pub enum OledScene<'a> {
    CriticalBattery,
    RawBitmap(&'a [u8; OLED_BYTES]),
    Speech {
        text: &'a str,
        mood: Option<&'a str>,
        show_battery: bool,
    },
    Moving {
        label: &'a str,
        l_mps: f64,
        r_mps: f64,
    },
    Standby,
    Idle,
}

/// Stateful tiny pixel-mouse animator for the 128×32 monochrome OLED.
#[derive(Clone, Debug)]
pub struct OledMouseActor {
    x: i32,
    target_x: i32,
    facing_right: bool,
    pause_ticks: u16,
    tick: u64,
    ground_scroll: i32,
    rng: u32,
    last_sent_fb: Option<[u8; OLED_BYTES]>,
}

impl Default for OledMouseActor {
    fn default() -> Self {
        Self::new()
    }
}

impl OledMouseActor {
    pub const fn new() -> Self {
        Self {
            x: 24,
            target_x: 84,
            facing_right: true,
            pause_ticks: 0,
            tick: 0,
            ground_scroll: 0,
            rng: 0x5EED_4D05,
            last_sent_fb: None,
        }
    }

    pub fn last_frame(&self) -> Option<&[u8; OLED_BYTES]> {
        self.last_sent_fb.as_ref()
    }

    pub fn clear_dirty_cache(&mut self) {
        self.last_sent_fb = None;
    }

    fn next_rand(&mut self) -> u32 {
        let mut x = self.rng;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.rng = x;
        x
    }

    /// Advance animation by one tick and render the next 128×32 canvas.
    pub fn step_and_render(
        &mut self,
        status: &OledStatus<'_>,
        scene: &OledScene<'_>,
    ) -> OledCanvas {
        self.tick = self.tick.wrapping_add(1);
        let mut canvas = OledCanvas::new();

        match scene {
            OledScene::CriticalBattery => {
                draw_critical_battery_screen(&mut canvas, status, self.tick);
                return canvas;
            }
            OledScene::RawBitmap(raw) => {
                return OledCanvas::from_raw(**raw);
            }
            OledScene::Standby => {
                // Gently curl up in the left corner with rising floating z/Z.
                self.x = 18;
                self.facing_right = true;
                draw_floor(&mut canvas, 0, false);
                draw_battery_icon(&mut canvas, status, self.tick);
                draw_sleeping_mouse(&mut canvas, self.x, self.tick);
                let nap_tag = match (status.soc_pct, status.v_volts) {
                    (Some(soc), Some(v)) => format!("zzz {soc:.0}% {v:.1}V"),
                    (Some(soc), None) => format!("zzz {soc:.0}%"),
                    _ => "zzz standby".to_owned(),
                };
                // Subtle floating text to the right of the sleeping mouse.
                canvas.draw_text_5px(44, 23, &nap_tag, true);
                return canvas;
            }
            OledScene::Moving {
                label,
                l_mps,
                r_mps,
            } => {
                self.advance_scurry(*l_mps, *r_mps);
                draw_floor(&mut canvas, self.ground_scroll, true);
                draw_battery_icon(&mut canvas, status, self.tick);
                draw_running_mouse(&mut canvas, self.x, self.facing_right, self.tick);
                if !label.trim().is_empty() {
                    let head_x = mouse_head_x(self.x, self.facing_right, 15);
                    draw_speech_bubble(&mut canvas, label, head_x, 110, self.tick);
                }
                return canvas;
            }
            OledScene::Speech {
                text,
                mood,
                show_battery,
            } => {
                let m = mood.unwrap_or("mouse");
                let max_bubble_w = if *show_battery { 110 } else { 126 };
                if *show_battery {
                    draw_battery_icon(&mut canvas, status, self.tick);
                }
                match m {
                    "scurry" | "drive" => {
                        self.advance_scurry(0.0, 0.0);
                        draw_floor(&mut canvas, self.ground_scroll, true);
                        draw_running_mouse(&mut canvas, self.x, self.facing_right, self.tick);
                    }
                    "sleep" | "nap" => {
                        self.x = 22;
                        self.facing_right = true;
                        draw_floor(&mut canvas, 0, false);
                        draw_sleeping_mouse(&mut canvas, self.x, self.tick);
                    }
                    "happy" => {
                        self.x = self.x.clamp(28, 86);
                        draw_floor(&mut canvas, 0, false);
                        draw_happy_mouse(&mut canvas, self.x, self.facing_right, self.tick);
                    }
                    "curious" | "look" => {
                        self.x = self.x.clamp(28, 86);
                        if self.tick.is_multiple_of(12) {
                            self.facing_right = !self.facing_right;
                        }
                        draw_floor(&mut canvas, 0, false);
                        draw_curious_mouse(&mut canvas, self.x, self.facing_right, self.tick);
                    }
                    "alert" | "hazard" => {
                        self.x = self.x.clamp(28, 86);
                        draw_floor(&mut canvas, 0, false);
                        draw_alert_mouse(&mut canvas, self.x, self.facing_right, self.tick);
                    }
                    _ => {
                        self.advance_idle_wander();
                        draw_floor(&mut canvas, 0, false);
                        if self.pause_ticks > 0 {
                            draw_idle_mouse(&mut canvas, self.x, self.facing_right, self.tick);
                        } else {
                            draw_running_mouse(&mut canvas, self.x, self.facing_right, self.tick);
                        }
                    }
                }
                if !text.trim().is_empty() {
                    let sprite_w = match m {
                        "sleep" | "nap" => 11,
                        "curious" | "look" | "alert" | "hazard" => 10,
                        _ => 14,
                    };
                    let head_x = mouse_head_x(self.x, self.facing_right, sprite_w);
                    draw_speech_bubble(&mut canvas, text, head_x, max_bubble_w, self.tick);
                }
                return canvas;
            }
            OledScene::Idle => {
                self.advance_idle_wander();
                draw_floor(&mut canvas, 0, false);
                draw_battery_icon(&mut canvas, status, self.tick);
                let sprite_w = if self.pause_ticks > 0 {
                    draw_idle_mouse(&mut canvas, self.x, self.facing_right, self.tick);
                    14
                } else {
                    draw_running_mouse(&mut canvas, self.x, self.facing_right, self.tick);
                    15
                };
                // Periodically (~every 18 s for ~3.6 s at 5 Hz) pop up a short
                // speech bubble with battery/IP status, or immediately on low battery.
                let bubble_msg = idle_status_bubble(status, self.tick);
                if let Some(msg) = bubble_msg {
                    let head_x = mouse_head_x(self.x, self.facing_right, sprite_w);
                    draw_speech_bubble(&mut canvas, &msg, head_x, 110, self.tick);
                }
            }
        }
        canvas
    }

    /// Commit `canvas` and return `Some(t31_uart_line)` only if pixels changed.
    pub fn encode_if_changed(&mut self, canvas: &OledCanvas) -> Option<String> {
        let raw = canvas.as_bytes();
        if self.last_sent_fb.as_ref() == Some(raw) {
            return None;
        }
        self.last_sent_fb = Some(*raw);
        Some(canvas.encode_t31_uart_line())
    }

    fn advance_idle_wander(&mut self) {
        if self.pause_ticks > 0 {
            self.pause_ticks -= 1;
            if self.pause_ticks == 0 {
                // Pick a fresh destination at least 24 px away along the floor.
                let mut next = 8 + (self.next_rand() % 96) as i32;
                if (next - self.x).abs() < 24 {
                    next = if self.x < 60 { 92 } else { 14 };
                }
                self.target_x = next.clamp(6, 106);
                self.facing_right = self.target_x >= self.x;
            }
            return;
        }

        let step = 3;
        let diff = self.target_x - self.x;
        if diff.abs() <= step {
            self.x = self.target_x;
            // Pause 10..=24 ticks (2.0..=4.8 s at 5 Hz) to blink, sniff, or wag tail.
            self.pause_ticks = 10 + (self.next_rand() % 15) as u16;
        } else if diff > 0 {
            self.facing_right = true;
            self.x += step;
        } else {
            self.facing_right = false;
            self.x -= step;
        }
    }

    fn advance_scurry(&mut self, l_mps: f64, r_mps: f64) {
        self.pause_ticks = 0;
        let turn_diff = l_mps - r_mps;
        if turn_diff > 0.025 {
            self.facing_right = true;
        } else if turn_diff < -0.025 {
            self.facing_right = false;
        }
        let step = 5;
        if self.facing_right {
            self.x += step;
            self.ground_scroll = (self.ground_scroll + 2).rem_euclid(8);
            if self.x >= 106 {
                self.x = 106;
                if turn_diff <= 0.025 {
                    self.facing_right = false;
                } else {
                    // Sustained right turn wraps Mouse smoothly back onto the left side.
                    self.x = 4;
                }
            }
        } else {
            self.x -= step;
            self.ground_scroll = (self.ground_scroll - 2).rem_euclid(8);
            if self.x <= 6 {
                self.x = 6;
                if turn_diff >= -0.025 {
                    self.facing_right = true;
                } else {
                    self.x = 108;
                }
            }
        }
    }
}

fn mouse_head_x(x: i32, facing_right: bool, sprite_w: i32) -> i32 {
    if facing_right {
        x + sprite_w - 4
    } else {
        x + 3
    }
}

fn idle_status_bubble(status: &OledStatus<'_>, tick: u64) -> Option<String> {
    if status.battery_level == "low" {
        return Some(match (status.soc_pct, status.v_volts) {
            (Some(s), Some(v)) => format!("Low batt! {s:.0}% {v:.1}V"),
            _ => "Low battery!".to_owned(),
        });
    }
    // 90-tick cycle (~18 s at 5 Hz): show a brief 18-tick (~3.6 s) status bubble.
    let phase = tick % 90;
    if phase >= 18 {
        return None;
    }
    let slot = (tick / 90) % 3;
    match slot {
        0 => {
            let tag = if status.power_state == "full" {
                "full"
            } else if status.power_state == "charging" {
                "chg"
            } else if status.tether_state == "disconnected" {
                "free"
            } else if status.tether_state == "connected" {
                "cord"
            } else {
                "ok"
            };
            match (status.soc_pct, status.v_volts) {
                (Some(soc), Some(v)) => Some(format!("{soc:.0}% {v:.1}V {tag}")),
                (Some(v), None) => Some(format!("{v:.0}% {tag}")),
                _ => Some("Mouse ready!".to_owned()),
            }
        }
        1 => status
            .ipv4
            .map(ToOwned::to_owned)
            .or_else(|| Some("mouse.local".to_owned())),
        _ => {
            if status.tether_state == "disconnected" {
                Some("Ready to roam!".to_owned())
            } else {
                Some("Hi! I'm Mouse".to_owned())
            }
        }
    }
}

fn draw_floor(canvas: &mut OledCanvas, scroll: i32, moving: bool) {
    canvas.draw_hline(0, 31, OLED_WIDTH as i32, true);
    if moving {
        // Subtle 1 px pebbles scrolling opposite Mouse's travel direction.
        for base in (0..OLED_WIDTH as i32).step_by(8) {
            let px = (base - scroll).rem_euclid(OLED_WIDTH as i32);
            canvas.set_px(px, 30, true);
        }
    }
}

/// Draw a tiny 13×7 battery badge at the top-right corner (`x = 114..126, y = 1..7`).
fn draw_battery_icon(canvas: &mut OledCanvas, status: &OledStatus<'_>, tick: u64) {
    let x = 114;
    let y = 1;
    // Clear behind badge so overlapping bubbles/text stay crisp.
    canvas.fill_rect(x - 1, 0, 15, 9, false);
    if status.battery_level == "low" && (tick / 3).is_multiple_of(2) {
        // Blink outline on low battery.
        return;
    }
    canvas.draw_hline(x, y, 11, true);
    canvas.draw_hline(x, y + 6, 11, true);
    canvas.draw_vline(x, y, 7, true);
    canvas.draw_vline(x + 10, y, 7, true);
    // Positive terminal nub on right.
    canvas.draw_vline(x + 11, y + 2, 3, true);
    canvas.draw_vline(x + 12, y + 2, 3, true);

    let pct = status.soc_pct.unwrap_or(50.0).clamp(0.0, 100.0);
    let bars = if pct >= 85.0 {
        4
    } else if pct >= 60.0 {
        3
    } else if pct >= 35.0 {
        2
    } else if pct >= 12.0 {
        1
    } else {
        0
    };
    let is_charging = status.power_state == "charging";
    let show_bars = if is_charging {
        ((tick / 4) % 5) as i32
    } else {
        bars
    };
    for b in 0..show_bars.min(4) {
        let bx = x + 2 + b * 2;
        canvas.draw_vline(bx, y + 2, 3, true);
    }
}

/// Draw a rounded comic speech bubble above Mouse with a pointer tail aimed at
/// `head_x`. Wraps up to 2 lines and pages longer text smoothly.
fn draw_speech_bubble(canvas: &mut OledCanvas, text: &str, head_x: i32, max_right: i32, tick: u64) {
    let max_bubble_w = (max_right - 1).clamp(36, 126);
    let max_text_px = (max_bubble_w - 8).max(20);
    let all_lines = wrap_text_px(text, max_text_px);
    if all_lines.is_empty() {
        return;
    }

    // Page 2 lines at a time if the message has > 2 lines (~2.8 s per page at 5 Hz).
    let page_count = all_lines.len().div_ceil(2);
    let page = if page_count > 1 {
        ((tick / 14) as usize) % page_count
    } else {
        0
    };
    let start = page * 2;
    let shown = &all_lines[start..(start + 2).min(all_lines.len())];

    let content_w = shown
        .iter()
        .map(|l| measure_text_5px(l))
        .max()
        .unwrap_or(12);
    let bubble_w = (content_w + 8).clamp(24, max_bubble_w);
    let bubble_h = if shown.len() == 1 { 11 } else { 17 };
    let bubble_y = if shown.len() == 1 { 3 } else { 0 };
    let bubble_x = (head_x - bubble_w / 2).clamp(1, (max_right - bubble_w).max(1));

    // Clear interior + draw crisp 1 px rounded comic outline.
    canvas.fill_rect(
        bubble_x + 1,
        bubble_y + 1,
        bubble_w - 2,
        bubble_h - 2,
        false,
    );
    canvas.draw_rounded_box(bubble_x, bubble_y, bubble_w, bubble_h);

    for (idx, line) in shown.iter().enumerate() {
        let ty = bubble_y + 3 + (idx as i32) * 6;
        canvas.draw_text_5px(bubble_x + 4, ty, line, true);
    }

    // Little 3 px pointer tail aimed straight down toward Mouse's head.
    let bottom = bubble_y + bubble_h - 1;
    let tail_x = head_x.clamp(bubble_x + 4, bubble_x + bubble_w - 5);
    canvas.set_px(tail_x - 1, bottom, false);
    canvas.set_px(tail_x, bottom, false);
    canvas.set_px(tail_x + 1, bottom, false);
    canvas.set_px(tail_x - 1, bottom + 1, true);
    canvas.set_px(tail_x + 1, bottom + 1, true);
    canvas.set_px(tail_x, bottom + 2, true);
}

fn draw_critical_battery_screen(canvas: &mut OledCanvas, status: &OledStatus<'_>, tick: u64) {
    let flash = (tick / 2).is_multiple_of(2);
    if flash {
        canvas.draw_rounded_box(0, 0, OLED_WIDTH as i32, OLED_HEIGHT as i32);
    }
    canvas.draw_text_5px(14, 3, "!! CRITICAL BATT !!", true);
    let detail = match (status.v_volts, status.soc_pct) {
        (Some(v), Some(soc)) => format!("{v:.2}V ({soc:.0}%)"),
        (Some(v), None) => format!("{v:.2}V LOW"),
        _ => "LOW VOLTAGE".to_owned(),
    };
    canvas.draw_text_5px(20, 12, &detail, true);
    let action = match status.critical_shutdown_in_s {
        Some(0) => "SHUTTING DOWN...",
        Some(_) => "PLUG IN CHARGER!",
        None => "PLUG IN CHARGER!",
    };
    canvas.draw_text_5px(16, 22, action, true);
}

// ---------------------------------------------------------------------------
// Tiny pixel-mouse sprites (~11..15 px wide × 6..8 px tall)
// '#' = white pixel ON, '.' = black pixel OFF (eye cutout), ' ' = transparent
// ---------------------------------------------------------------------------

const SPRITE_IDLE_A: &[&str] = &[
    "        ##    ",
    "      #####   ",
    "    #######.# ",
    "#  ###########",
    " #############",
    "   #########  ",
    "    # #  # #  ",
];

const SPRITE_IDLE_BLINK: &[&str] = &[
    "        ##    ",
    "      #####   ",
    "    ######### ",
    "#  ###########",
    " #############",
    "   #########  ",
    "    # #  # #  ",
];

const SPRITE_IDLE_SNIFF: &[&str] = &[
    "        ##    ",
    "      #####   ",
    "#   #######.# ",
    " # ###########",
    "   ########## ",
    "   #########  ",
    "    # #  # #  ",
];

const SPRITE_RUN_A: &[&str] = &[
    "         ##    ",
    "       #####   ",
    "     #######.# ",
    "#### ##########",
    "    ########## ",
    "   ##       ## ",
    "  #           #",
];

const SPRITE_RUN_B: &[&str] = &[
    "               ",
    "         ##    ",
    "       #####   ",
    " ### #######.# ",
    "    ###########",
    "     ######### ",
    "      # #  # # ",
];

const SPRITE_SLEEP: &[&str] = &[
    "    ##     ",
    "  ######   ",
    " ########  ",
    "######.### ",
    "########## ",
    " ########  ",
];

const SPRITE_SIT: &[&str] = &[
    "     ##   ",
    "    ####  ",
    "   ####.# ",
    "   #######",
    "  ######  ",
    "# ######  ",
    " #######  ",
    "  #####   ",
];

const SPRITE_HEART: &[&str] = &[" # # ", "#####", " ### ", "  #  "];

const SPRITE_Z_SMALL: &[&str] = &["###", " # ", "###"];

fn draw_idle_mouse(canvas: &mut OledCanvas, x: i32, facing_right: bool, tick: u64) {
    let phase = tick % 24;
    let sprite = if phase == 10 {
        SPRITE_IDLE_BLINK
    } else if phase == 18 || phase == 19 {
        SPRITE_IDLE_SNIFF
    } else {
        SPRITE_IDLE_A
    };
    canvas.draw_sprite(x, 24, sprite, !facing_right);
}

fn draw_running_mouse(canvas: &mut OledCanvas, x: i32, facing_right: bool, tick: u64) {
    let frame_a = tick.is_multiple_of(2);
    let sprite = if frame_a { SPRITE_RUN_A } else { SPRITE_RUN_B };
    canvas.draw_sprite(x, 24, sprite, !facing_right);
    // Tiny animated 1 px dust puffs kicking up behind Mouse's paws.
    let dust_x = if facing_right { x - 3 } else { x + 17 };
    if frame_a {
        canvas.set_px(dust_x, 29, true);
        canvas.set_px(dust_x + if facing_right { -3 } else { 3 }, 27, true);
    } else {
        canvas.set_px(dust_x + if facing_right { -1 } else { 1 }, 28, true);
    }
}

fn draw_happy_mouse(canvas: &mut OledCanvas, x: i32, facing_right: bool, tick: u64) {
    let hop = if tick.is_multiple_of(2) { 0 } else { -2 };
    canvas.draw_sprite(x, 24 + hop, SPRITE_IDLE_A, !facing_right);
    // Tiny bouncing heart beside Mouse's head.
    let hx = if facing_right { x + 15 } else { x - 7 };
    let hy = 21 + if tick.is_multiple_of(2) { 0 } else { -2 };
    canvas.draw_sprite(hx, hy, SPRITE_HEART, false);
}

fn draw_curious_mouse(canvas: &mut OledCanvas, x: i32, facing_right: bool, tick: u64) {
    canvas.draw_sprite(x, 23, SPRITE_SIT, !facing_right);
    let qx = if facing_right { x + 12 } else { x - 5 };
    let qy = 22 + if (tick / 2).is_multiple_of(2) { 0 } else { -1 };
    canvas.draw_char_5px(qx, qy, '?', true);
}

fn draw_alert_mouse(canvas: &mut OledCanvas, x: i32, facing_right: bool, tick: u64) {
    let shake = if tick.is_multiple_of(2) { 0 } else { 1 };
    canvas.draw_sprite(x + shake, 23, SPRITE_SIT, !facing_right);
    if tick.is_multiple_of(2) {
        let ax = if facing_right { x + 12 } else { x - 4 };
        canvas.draw_char_5px(ax, 21, '!', true);
    }
}

fn draw_sleeping_mouse(canvas: &mut OledCanvas, x: i32, tick: u64) {
    canvas.draw_sprite(x, 25, SPRITE_SLEEP, false);
    // Floating animated z -> Z drifting upward-right from the sleeping ball.
    match tick % 3 {
        0 => {
            canvas.draw_sprite(x + 12, 21, SPRITE_Z_SMALL, false);
        }
        1 => {
            canvas.draw_sprite(x + 13, 19, SPRITE_Z_SMALL, false);
            canvas.draw_char_5px(x + 18, 13, 'Z', true);
        }
        _ => {
            canvas.draw_char_5px(x + 19, 10, 'Z', true);
        }
    }
}

// ---------------------------------------------------------------------------
// Variable-width crisp 5 px bitmap font (1..=5 px wide × 5 px tall)
// Each row stores pixels in the least-significant `width` bits (MSB = left).
// ---------------------------------------------------------------------------

fn glyph_5px(ch: char) -> (u8, [u8; 5]) {
    match ch {
        ' ' => (2, [0, 0, 0, 0, 0]),
        '!' => (1, [1, 1, 1, 0, 1]),
        '"' => (3, [5, 5, 0, 0, 0]),
        '#' => (5, [10, 31, 10, 31, 10]),
        '$' => (3, [3, 6, 2, 3, 6]),
        '%' => (5, [25, 26, 4, 11, 19]),
        '&' => (4, [6, 9, 6, 10, 7]),
        '\'' => (1, [1, 1, 0, 0, 0]),
        '(' => (2, [1, 2, 2, 2, 1]),
        ')' => (2, [2, 1, 1, 1, 2]),
        '*' => (3, [5, 2, 5, 0, 0]),
        '+' => (3, [0, 2, 7, 2, 0]),
        ',' => (2, [0, 0, 0, 1, 2]),
        '-' => (3, [0, 0, 7, 0, 0]),
        '.' => (1, [0, 0, 0, 0, 1]),
        '/' => (3, [1, 1, 2, 4, 4]),
        '0' => (3, [7, 5, 5, 5, 7]),
        '1' => (2, [1, 3, 1, 1, 1]),
        '2' => (3, [7, 1, 7, 4, 7]),
        '3' => (3, [7, 1, 7, 1, 7]),
        '4' => (3, [5, 5, 7, 1, 1]),
        '5' => (3, [7, 4, 7, 1, 7]),
        '6' => (3, [7, 4, 7, 5, 7]),
        '7' => (3, [7, 1, 1, 2, 2]),
        '8' => (3, [7, 5, 7, 5, 7]),
        '9' => (3, [7, 5, 7, 1, 7]),
        ':' => (1, [0, 1, 0, 1, 0]),
        ';' => (2, [0, 1, 0, 1, 2]),
        '<' => (3, [1, 2, 4, 2, 1]),
        '=' => (3, [0, 7, 0, 7, 0]),
        '>' => (3, [4, 2, 1, 2, 4]),
        '?' => (3, [7, 1, 2, 0, 2]),
        '@' => (4, [6, 9, 11, 8, 6]),
        'A' => (4, [6, 9, 15, 9, 9]),
        'B' => (4, [14, 9, 14, 9, 14]),
        'C' => (4, [7, 8, 8, 8, 7]),
        'D' => (4, [14, 9, 9, 9, 14]),
        'E' => (4, [15, 8, 14, 8, 15]),
        'F' => (4, [15, 8, 14, 8, 8]),
        'G' => (4, [7, 8, 11, 9, 7]),
        'H' => (4, [9, 9, 15, 9, 9]),
        'I' => (3, [7, 2, 2, 2, 7]),
        'J' => (4, [1, 1, 1, 9, 6]),
        'K' => (4, [9, 10, 12, 10, 9]),
        'L' => (3, [4, 4, 4, 4, 7]),
        'M' => (5, [17, 27, 21, 17, 17]),
        'N' => (4, [9, 13, 15, 11, 9]),
        'O' => (4, [6, 9, 9, 9, 6]),
        'P' => (4, [14, 9, 14, 8, 8]),
        'Q' => (4, [6, 9, 9, 10, 5]),
        'R' => (4, [14, 9, 14, 10, 9]),
        'S' => (4, [7, 8, 6, 1, 14]),
        'T' => (3, [7, 2, 2, 2, 2]),
        'U' => (4, [9, 9, 9, 9, 6]),
        'V' => (3, [5, 5, 5, 5, 2]),
        'W' => (5, [17, 17, 21, 27, 17]),
        'X' => (3, [5, 5, 2, 5, 5]),
        'Y' => (3, [5, 5, 2, 2, 2]),
        'Z' => (4, [15, 2, 4, 8, 15]),
        '[' => (2, [3, 2, 2, 2, 3]),
        '\\' => (3, [4, 4, 2, 1, 1]),
        ']' => (2, [3, 1, 1, 1, 3]),
        '^' => (3, [2, 5, 0, 0, 0]),
        '_' => (3, [0, 0, 0, 0, 7]),
        '`' => (2, [2, 1, 0, 0, 0]),
        // Crisp lowercase glyphs tuned for 5 px height legibility on 0.91" OLED.
        'a' => (3, [0, 6, 3, 5, 3]),
        'b' => (3, [4, 6, 5, 5, 6]),
        'c' => (3, [0, 3, 4, 4, 3]),
        'd' => (3, [1, 3, 5, 5, 3]),
        'e' => (3, [0, 7, 7, 4, 3]),
        'f' => (3, [3, 4, 6, 4, 4]),
        'g' => (3, [3, 5, 3, 1, 6]),
        'h' => (3, [4, 6, 5, 5, 5]),
        'i' => (1, [1, 0, 1, 1, 1]),
        'j' => (2, [1, 0, 1, 1, 2]),
        'k' => (3, [4, 5, 6, 5, 5]),
        'l' => (2, [2, 2, 2, 2, 1]),
        'm' => (5, [0, 26, 21, 21, 17]),
        'n' => (3, [0, 6, 5, 5, 5]),
        'o' => (3, [0, 2, 5, 5, 2]),
        'p' => (3, [6, 5, 6, 4, 4]),
        'q' => (3, [3, 5, 3, 1, 1]),
        'r' => (3, [0, 3, 4, 4, 4]),
        's' => (3, [0, 3, 6, 1, 6]),
        't' => (3, [2, 7, 2, 2, 1]),
        'u' => (3, [0, 5, 5, 5, 3]),
        'v' => (3, [0, 5, 5, 5, 2]),
        'w' => (5, [0, 17, 21, 21, 10]),
        'x' => (3, [0, 5, 2, 2, 5]),
        'y' => (3, [5, 5, 3, 1, 6]),
        'z' => (3, [0, 7, 2, 4, 7]),
        '{' => (3, [1, 2, 6, 2, 1]),
        '|' => (1, [1, 1, 1, 1, 1]),
        '}' => (3, [4, 2, 3, 2, 4]),
        '~' => (4, [0, 6, 12, 0, 0]),
        _ => (3, [7, 5, 5, 5, 7]),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_status() -> OledStatus<'static> {
        OledStatus {
            v_volts: Some(12.05),
            soc_pct: Some(92.0),
            remaining_minutes: Some(180.0),
            power_state: "discharging",
            battery_level: "ok",
            tether_state: "disconnected",
            power_w: Some(5.4),
            ipv4: Some("192.0.2.42"),
            wifi_rssi_dbm: Some(-52.0),
            cpu_temp_c: Some(46.0),
            fw_ver: Some(8),
            standby: false,
            critical_shutdown_in_s: None,
        }
    }

    #[test]
    fn packbits_rle_and_base64_round_trip_sparse_and_dense_frames() {
        let mut canvas = OledCanvas::new();
        canvas.draw_rounded_box(4, 2, 80, 15);
        canvas.draw_text_5px(8, 5, "Found Totoro!", true);
        canvas.draw_sprite(40, 24, SPRITE_IDLE_A, false);

        let rle = encode_packbits_rle(canvas.as_bytes());
        assert!(
            rle.len() < 180,
            "typical pixel mouse frame should compress tightly, got {} bytes",
            rle.len()
        );
        let decoded = decode_packbits_rle(&rle).expect("valid RLE");
        assert_eq!(&decoded, canvas.as_bytes());

        let b64_rle = base64_encode(&rle);
        assert_eq!(
            decode_oled_bitmap_b64(&b64_rle).unwrap(),
            *canvas.as_bytes()
        );

        let b64_raw = canvas.to_raw_base64();
        assert_eq!(
            decode_oled_bitmap_b64(&b64_raw).unwrap(),
            *canvas.as_bytes()
        );

        let line = canvas.encode_t31_uart_line();
        assert!(line.starts_with("{\"T\":31,\"r\":\""));
        assert!(line.ends_with("\"}\n"));
        assert!(line.len() < 260);
    }

    #[test]
    fn pixel_mouse_scurries_across_screen_speaks_in_bubble_and_sleeps_in_standby() {
        let status = sample_status();
        let mut actor = OledMouseActor::new();

        // Moving scene shifts Mouse horizontally across frames and scrolls pebbles.
        let f1 = actor.step_and_render(
            &status,
            &OledScene::Moving {
                label: "Cruising!",
                l_mps: 0.14,
                r_mps: 0.14,
            },
        );
        let x1 = actor.x;
        let f2 = actor.step_and_render(
            &status,
            &OledScene::Moving {
                label: "Cruising!",
                l_mps: 0.14,
                r_mps: 0.14,
            },
        );
        assert_ne!(actor.x, x1);
        assert_ne!(f1, f2);
        // Speech bubble occupies top half while Mouse runs along bottom floor.
        assert!(f1.get_px(0, 31));
        assert!(
            (0..110).any(|x| (0..18).any(|y| f1.get_px(x, y))),
            "speech bubble should light pixels in top region"
        );

        // LLM speech with happy mood renders rounded bubble + bouncing pixel mouse.
        let happy = actor.step_and_render(
            &status,
            &OledScene::Speech {
                text: "Found a green Totoro by the box!",
                mood: Some("happy"),
                show_battery: true,
            },
        );
        let line = actor.encode_if_changed(&happy).expect("first happy frame");
        assert!(line.starts_with("{\"T\":31,"));
        // Unchanged frame emits nothing (dirty-frame dedup).
        assert!(actor.encode_if_changed(&happy).is_none());

        // Standby renders cozy curled mouse + rising zZ animation.
        let nap1 = actor.step_and_render(&status, &OledScene::Standby);
        let nap2 = actor.step_and_render(&status, &OledScene::Standby);
        assert_ne!(nap1, nap2);

        // Critical battery overrides with flashing warning frame.
        let crit = actor.step_and_render(&status, &OledScene::CriticalBattery);
        assert!(crit.as_bytes().iter().any(|&b| b != 0));
    }
}
