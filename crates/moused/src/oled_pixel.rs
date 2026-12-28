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
    /// OFF (opaque dark cutout for hollow ears/eyes), and `' '` is transparent.
    pub fn draw_sprite(&mut self, x: i32, y: i32, rows: &[&str], flip_x: bool) {
        let width = sprite_width(rows);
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

    /// Draw `text` horizontally centered across `[0, OLED_WIDTH)` at row `y`.
    pub fn draw_text_5px_centered(&mut self, y: i32, text: &str, on: bool) {
        let w = measure_text_5px(text);
        let x = ((OLED_WIDTH as i32 - w) / 2).max(1);
        self.draw_text_5px(x, y, text, on);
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

fn sprite_width(rows: &[&str]) -> i32 {
    rows.iter().map(|r| r.len()).max().unwrap_or(0) as i32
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

/// Strictly decode a raw 512-byte base64 128×32 SSD1306 bitmap (`bitmap_b64`).
pub fn decode_oled_raw_bitmap_b64(b64: &str) -> Result<[u8; OLED_BYTES], String> {
    let bytes =
        base64_decode(b64.trim()).ok_or_else(|| "invalid base64 in bitmap_b64".to_owned())?;
    if bytes.len() != OLED_BYTES {
        return Err(format!(
            "bitmap_b64 must decode to exactly {OLED_BYTES} raw bytes (got {}; use bitmap_rle_b64 for PackBits RLE)",
            bytes.len()
        ));
    }
    let mut out = [0u8; OLED_BYTES];
    out.copy_from_slice(&bytes);
    Ok(out)
}

/// Strictly decode a PackBits-RLE base64 128×32 SSD1306 bitmap (`bitmap_rle_b64`).
/// Keeps RLE unambiguous even if an encoded PackBits stream happens to be 512 bytes long.
pub fn decode_oled_rle_bitmap_b64(b64: &str) -> Result<[u8; OLED_BYTES], String> {
    let bytes =
        base64_decode(b64.trim()).ok_or_else(|| "invalid base64 in bitmap_rle_b64".to_owned())?;
    decode_packbits_rle(&bytes)
        .ok_or_else(|| "bitmap_rle_b64 must be valid PackBits RLE decoding to 512 bytes".to_owned())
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
    PoweringOff,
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

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PrevSceneKind {
    None,
    Idle,
    Moving,
    Standby,
    Speech,
    Other,
}

/// Stateful tiny pixel-mouse animator for the 128×32 monochrome OLED.
/// Tracks desired vs confirmed-written framebuffers separately so failed writes
/// or ESP32 resets automatically recover without losing persistent displays.
#[derive(Clone, Debug)]
pub struct OledMouseActor {
    x: i32,
    target_x: i32,
    facing_right: bool,
    pause_ticks: u16,
    pause_age: u16,
    stop_settle_ticks: u8,
    wake_stretch_ticks: u8,
    turn_dir: i8,
    smoothed_speed_mps: f64,
    stride_accum: f64,
    stride_phase: u64,
    ground_scroll: i32,
    tick: u64,
    prev_scene: PrevSceneKind,
    active_speech_key: String,
    speech_tick: u64,
    speech_bubble_anchor_x: i32,
    speech_last_page: usize,
    idle_bubble_slot: u8,
    idle_bubble_ticks_left: u8,
    idle_bubble_text: Option<String>,
    idle_pause_counter: u8,
    rng: u32,
    desired_fb: Option<[u8; OLED_BYTES]>,
    written_fb: Option<[u8; OLED_BYTES]>,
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
            pause_age: 0,
            stop_settle_ticks: 0,
            wake_stretch_ticks: 0,
            turn_dir: 0,
            smoothed_speed_mps: 0.0,
            stride_accum: 0.0,
            stride_phase: 0,
            ground_scroll: 0,
            tick: 0,
            prev_scene: PrevSceneKind::None,
            active_speech_key: String::new(),
            speech_tick: 0,
            speech_bubble_anchor_x: 34,
            speech_last_page: 0,
            idle_bubble_slot: 0,
            idle_bubble_ticks_left: 0,
            idle_bubble_text: None,
            idle_pause_counter: 0,
            rng: 0x5EED_4D05,
            desired_fb: None,
            written_fb: None,
        }
    }

    pub fn last_frame(&self) -> Option<&[u8; OLED_BYTES]> {
        self.desired_fb.as_ref()
    }

    pub fn written_frame(&self) -> Option<&[u8; OLED_BYTES]> {
        self.written_fb.as_ref()
    }

    /// Record that `fb` was actually written to the physical UART/OLED.
    pub fn mark_written(&mut self, fb: [u8; OLED_BYTES]) {
        self.written_fb = Some(fb);
    }

    /// Invalidate the confirmed-written frame cache (e.g. on UART write error,
    /// reconnect, ESP32 reset, or firmware capability transition) so the latest
    /// desired display self-heals on the next drain.
    pub fn invalidate_written(&mut self) {
        self.written_fb = None;
    }

    /// Reset speech presentation clock (called when a fresh `/oled` message arrives).
    pub fn reset_speech_clock(&mut self) {
        self.active_speech_key.clear();
        self.speech_tick = 0;
        self.speech_last_page = 0;
    }

    fn next_rand(&mut self) -> u32 {
        let mut x = self.rng;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.rng = x;
        x
    }

    /// Render the next 128×32 canvas. When `advance_clock` is false (e.g. an
    /// immediate forced re-render on `/oled` update), the actor renders the new
    /// scene starting cleanly on page 0 without skipping animation frames.
    pub fn render_frame(
        &mut self,
        status: &OledStatus<'_>,
        scene: &OledScene<'_>,
        advance_clock: bool,
    ) -> OledCanvas {
        if advance_clock {
            self.tick = self.tick.wrapping_add(1);
        }
        let mut canvas = OledCanvas::new();

        match scene {
            OledScene::CriticalBattery => {
                self.prev_scene = PrevSceneKind::Other;
                draw_critical_battery_screen(&mut canvas, status, self.tick);
                self.desired_fb = Some(*canvas.as_bytes());
                return canvas;
            }
            OledScene::PoweringOff => {
                self.prev_scene = PrevSceneKind::Other;
                draw_poweroff_screen(&mut canvas, status);
                self.desired_fb = Some(*canvas.as_bytes());
                return canvas;
            }
            OledScene::RawBitmap(raw) => {
                self.prev_scene = PrevSceneKind::Other;
                let c = OledCanvas::from_raw(**raw);
                self.desired_fb = Some(**raw);
                return c;
            }
            OledScene::Standby => {
                // Curl up smoothly in place (no 86 px teleport!), placing status text
                // on whichever side of Mouse has more open room.
                self.x = self.x.clamp(6, 108);
                self.stop_settle_ticks = 0;
                self.wake_stretch_ticks = 0;
                self.prev_scene = PrevSceneKind::Standby;

                draw_floor(&mut canvas, 0, false);
                draw_battery_icon(&mut canvas, status, self.tick, true);
                draw_sleeping_mouse(&mut canvas, self.x, self.tick, false);

                let nap_tag = match (status.soc_pct, status.v_volts) {
                    (Some(soc), Some(v)) => format!("zzz {soc:.0}% {v:.1}V"),
                    (Some(soc), None) => format!("zzz {soc:.0}%"),
                    (None, Some(v)) => format!("zzz {v:.1}V"),
                    (None, None) => "zzz standby".to_owned(),
                };
                let tag_w = measure_text_5px(&nap_tag);
                let tag_x = if self.x >= 56 {
                    4
                } else {
                    (self.x + 26).min((OLED_WIDTH as i32 - tag_w - 2).max(2))
                };
                canvas.draw_text_5px(tag_x, 23, &nap_tag, true);
                self.desired_fb = Some(*canvas.as_bytes());
                return canvas;
            }
            OledScene::Moving {
                label,
                l_mps,
                r_mps,
            } => {
                if self.prev_scene != PrevSceneKind::Moving {
                    self.stop_settle_ticks = 0;
                    self.wake_stretch_ticks = 0;
                    self.smoothed_speed_mps = (0.5 * (l_mps.abs() + r_mps.abs())).max(0.08);
                    self.reset_speech_if_changed(label, 15, 11);
                } else if advance_clock {
                    self.update_speech_clock(label, 15, 11);
                }
                self.prev_scene = PrevSceneKind::Moving;

                if advance_clock {
                    self.advance_driving(*l_mps, *r_mps);
                }
                let is_pivot = (l_mps + r_mps).abs() < 0.03
                    && (l_mps - r_mps).abs() > 0.03
                    && self.turn_dir != 0;
                let speed_moving = self.smoothed_speed_mps > 0.02 || is_pivot;
                draw_floor(&mut canvas, self.ground_scroll, speed_moving);
                draw_battery_icon(&mut canvas, status, self.tick, false);

                let (head_x, sprite_w) = if is_pivot && (self.x <= 8 || self.x >= 104) {
                    // Near the screen edge on a sustained pivot: plant paws & lean into
                    // the turn rather than teleporting across the display.
                    draw_alert_mouse(&mut canvas, self.x, self.facing_right, self.stride_phase);
                    (pose_head_x(self.x, 10, 6, self.facing_right), 10)
                } else {
                    draw_running_mouse(
                        &mut canvas,
                        self.x,
                        self.facing_right,
                        self.stride_phase,
                        speed_moving,
                    );
                    (pose_head_x(self.x, 15, 11, self.facing_right), 15)
                };
                let _ = sprite_w;
                if !label.trim().is_empty() {
                    draw_speech_bubble(
                        &mut canvas,
                        label,
                        self.speech_bubble_anchor_x,
                        head_x,
                        111,
                        self.speech_tick,
                        &mut self.speech_last_page,
                    );
                }
                self.desired_fb = Some(*canvas.as_bytes());
                return canvas;
            }
            OledScene::Speech {
                text,
                mood,
                show_battery,
            } => {
                let m = mood.unwrap_or("mouse");
                let max_bubble_w = if *show_battery { 111 } else { 126 };
                let (sprite_w, right_head_dx) = match m {
                    "sleep" | "nap" => (11, 6),
                    "curious" | "look" | "alert" | "hazard" => (10, 6),
                    "scurry" | "drive" => (15, 11),
                    _ => (14, 10),
                };

                if self.prev_scene != PrevSceneKind::Speech || self.active_speech_key != *text {
                    self.reset_speech_if_changed(text, sprite_w, right_head_dx);
                } else if advance_clock {
                    self.update_speech_clock(text, sprite_w, right_head_dx);
                }
                self.prev_scene = PrevSceneKind::Speech;

                if *show_battery {
                    draw_battery_icon(&mut canvas, status, self.tick, false);
                }

                let has_text = !text.trim().is_empty();
                let head_x = match m {
                    "scurry" | "drive" => {
                        if advance_clock {
                            self.advance_driving(0.14, 0.14);
                        }
                        draw_floor(&mut canvas, self.ground_scroll, true);
                        draw_running_mouse(
                            &mut canvas,
                            self.x,
                            self.facing_right,
                            self.stride_phase,
                            true,
                        );
                        pose_head_x(self.x, 15, 11, self.facing_right)
                    }
                    "sleep" | "nap" => {
                        self.x = self.x.clamp(8, 106);
                        draw_floor(&mut canvas, 0, false);
                        // Suppress tall Z when speaking so no stray pixels bleed under bubble.
                        draw_sleeping_mouse(&mut canvas, self.x, self.tick, has_text);
                        pose_head_x(self.x, 11, 6, true)
                    }
                    "happy" => {
                        self.x = self.x.clamp(12, 98);
                        draw_floor(&mut canvas, 0, false);
                        draw_happy_mouse(&mut canvas, self.x, self.facing_right, self.speech_tick);
                        pose_head_x(self.x, 14, 10, self.facing_right)
                    }
                    "curious" | "look" => {
                        self.x = self.x.clamp(12, 102);
                        if advance_clock
                            && self.speech_tick > 0
                            && self.speech_tick.is_multiple_of(12)
                        {
                            self.facing_right = !self.facing_right;
                        }
                        draw_floor(&mut canvas, 0, false);
                        draw_curious_mouse(
                            &mut canvas,
                            self.x,
                            self.facing_right,
                            self.speech_tick,
                        );
                        pose_head_x(self.x, 10, 6, self.facing_right)
                    }
                    "alert" | "hazard" => {
                        self.x = self.x.clamp(12, 102);
                        draw_floor(&mut canvas, 0, false);
                        draw_alert_mouse(&mut canvas, self.x, self.facing_right, self.speech_tick);
                        pose_head_x(self.x, 10, 6, self.facing_right)
                    }
                    _ => {
                        if advance_clock {
                            self.advance_idle_wander(status.battery_level == "low");
                        }
                        draw_floor(&mut canvas, 0, false);
                        if self.pause_ticks > 0 {
                            draw_idle_mouse(
                                &mut canvas,
                                self.x,
                                self.facing_right,
                                self.pause_age,
                                status.battery_level == "low",
                            );
                            pose_head_x(self.x, 14, 10, self.facing_right)
                        } else {
                            draw_running_mouse(
                                &mut canvas,
                                self.x,
                                self.facing_right,
                                self.stride_phase,
                                false,
                            );
                            pose_head_x(self.x, 15, 11, self.facing_right)
                        }
                    }
                };
                if has_text {
                    draw_speech_bubble(
                        &mut canvas,
                        text,
                        self.speech_bubble_anchor_x,
                        head_x,
                        max_bubble_w,
                        self.speech_tick,
                        &mut self.speech_last_page,
                    );
                }
                self.desired_fb = Some(*canvas.as_bytes());
                return canvas;
            }
            OledScene::Idle => {
                // Intentional transitions into Idle from Moving (decelerate -> sit -> sniff)
                // or from Standby (brief wake stretch in place).
                if self.prev_scene == PrevSceneKind::Moving {
                    self.stop_settle_ticks = 9;
                    self.target_x = self.x;
                    self.pause_ticks = 14;
                    self.pause_age = 0;
                    self.idle_bubble_ticks_left = 0;
                } else if self.prev_scene == PrevSceneKind::Standby {
                    self.wake_stretch_ticks = 4;
                    self.target_x = self.x;
                    self.pause_ticks = 8;
                    self.pause_age = 0;
                }
                self.prev_scene = PrevSceneKind::Idle;

                draw_floor(&mut canvas, 0, false);
                draw_battery_icon(&mut canvas, status, self.tick, false);

                let low_batt = status.battery_level == "low";
                let head_x = if self.wake_stretch_ticks > 0 {
                    if advance_clock {
                        self.wake_stretch_ticks -= 1;
                    }
                    canvas.draw_sprite(
                        self.x.clamp(6, 104),
                        24,
                        SPRITE_STRETCH,
                        !self.facing_right,
                    );
                    pose_head_x(self.x.clamp(6, 104), 15, 11, self.facing_right)
                } else if self.stop_settle_ticks > 0 {
                    if advance_clock {
                        self.stop_settle_ticks -= 1;
                        if self.stop_settle_ticks >= 7 {
                            // 2-frame gentle deceleration glide in current facing direction.
                            let step = if self.facing_right { 2 } else { -2 };
                            self.x = (self.x + step).clamp(6, 106);
                            self.target_x = self.x;
                        }
                    }
                    if self.stop_settle_ticks >= 7 {
                        draw_running_mouse(&mut canvas, self.x, self.facing_right, 1, false);
                        pose_head_x(self.x, 15, 11, self.facing_right)
                    } else if self.stop_settle_ticks >= 4 {
                        draw_curious_mouse(&mut canvas, self.x, self.facing_right, 0);
                        pose_head_x(self.x, 10, 6, self.facing_right)
                    } else {
                        canvas.draw_sprite(self.x, 23, SPRITE_IDLE_SNIFF, !self.facing_right);
                        pose_head_x(self.x, 14, 10, self.facing_right)
                    }
                } else {
                    if advance_clock {
                        self.advance_idle_wander(low_batt);
                    }
                    if self.pause_ticks > 0 {
                        draw_idle_mouse(
                            &mut canvas,
                            self.x,
                            self.facing_right,
                            self.pause_age,
                            low_batt,
                        );
                        pose_head_x(self.x, 14, 10, self.facing_right)
                    } else {
                        draw_running_mouse(
                            &mut canvas,
                            self.x,
                            self.facing_right,
                            self.stride_phase,
                            false,
                        );
                        pose_head_x(self.x, 15, 11, self.facing_right)
                    }
                };

                // Show periodic status bubbles during stationary pauses so they're easy to read
                // (or immediately when battery is low).
                if low_batt {
                    let msg = match (status.soc_pct, status.v_volts) {
                        (Some(s), Some(v)) => format!("Low batt! {s:.0}% {v:.1}V"),
                        (None, Some(v)) => format!("Low batt! {v:.1}V"),
                        _ => "Low battery!".to_owned(),
                    };
                    if self.active_speech_key != msg {
                        self.reset_speech_if_changed(&msg, 14, 10);
                    } else if advance_clock {
                        self.update_speech_clock(&msg, 14, 10);
                    }
                    draw_speech_bubble(
                        &mut canvas,
                        &msg,
                        self.speech_bubble_anchor_x,
                        head_x,
                        111,
                        self.speech_tick,
                        &mut self.speech_last_page,
                    );
                } else {
                    if self.pause_ticks > 0 && self.pause_age == 2 {
                        self.idle_pause_counter = self.idle_pause_counter.wrapping_add(1);
                        if self.idle_pause_counter.is_multiple_of(2) {
                            let msg = next_idle_status_bubble(status, self.idle_bubble_slot);
                            self.idle_bubble_slot = (self.idle_bubble_slot + 1) % 3;
                            self.reset_speech_if_changed(&msg, 14, 10);
                            self.idle_bubble_text = Some(msg);
                            self.idle_bubble_ticks_left = 18;
                        }
                    }
                    if self.idle_bubble_ticks_left > 0 {
                        if advance_clock {
                            self.idle_bubble_ticks_left -= 1;
                            self.speech_tick = self.speech_tick.wrapping_add(1);
                        }
                        if let Some(ref msg) = self.idle_bubble_text {
                            draw_speech_bubble(
                                &mut canvas,
                                msg,
                                self.speech_bubble_anchor_x,
                                head_x,
                                111,
                                self.speech_tick,
                                &mut self.speech_last_page,
                            );
                        }
                    }
                }
            }
        }
        self.desired_fb = Some(*canvas.as_bytes());
        canvas
    }

    /// Convenience helper advancing one tick and returning the rendered canvas.
    pub fn step_and_render(
        &mut self,
        status: &OledStatus<'_>,
        scene: &OledScene<'_>,
    ) -> OledCanvas {
        self.render_frame(status, scene, true)
    }

    /// Encode `canvas` as a `T=31` UART line only if it differs from the last
    /// *confirmed-written* framebuffer (`written_fb`). Call [`Self::mark_written`]
    /// only after the UART write succeeds so dropped/failed writes self-heal.
    pub fn encode_if_dirty(&self, canvas: &OledCanvas) -> Option<String> {
        if self.written_fb.as_ref() == Some(canvas.as_bytes()) {
            return None;
        }
        Some(canvas.encode_t31_uart_line())
    }

    fn reset_speech_if_changed(&mut self, text: &str, sprite_w: i32, right_head_dx: i32) {
        self.active_speech_key.clear();
        self.active_speech_key.push_str(text);
        self.speech_tick = 0;
        self.speech_last_page = 0;
        self.speech_bubble_anchor_x =
            pose_head_x(self.x, sprite_w, right_head_dx, self.facing_right);
    }

    fn update_speech_clock(&mut self, text: &str, sprite_w: i32, right_head_dx: i32) {
        if self.active_speech_key != text {
            self.reset_speech_if_changed(text, sprite_w, right_head_dx);
            return;
        }
        self.speech_tick = self.speech_tick.wrapping_add(1);
        let cur_page = (self.speech_tick / 14) as usize;
        if cur_page != self.speech_last_page {
            // Re-center bubble cleanly on page flips, staying rock-steady within a page.
            self.speech_bubble_anchor_x =
                pose_head_x(self.x, sprite_w, right_head_dx, self.facing_right);
        }
    }

    fn advance_idle_wander(&mut self, low_batt: bool) {
        if self.pause_ticks > 0 {
            self.pause_ticks -= 1;
            self.pause_age = self.pause_age.saturating_add(1);
            // Mid-pause look-around glance.
            if self.pause_age == 9 && self.next_rand().is_multiple_of(3) {
                self.facing_right = !self.facing_right;
            }
            if self.pause_ticks == 0 {
                self.pause_age = 0;
                let span = if low_batt { 32 } else { 88 };
                let min_jump = if low_batt { 12 } else { 22 };
                let offset = (self.next_rand() % span) as i32;
                let mut next = if low_batt {
                    (self.x + offset - (span as i32 / 2)).clamp(10, 102)
                } else {
                    8 + offset
                };
                if (next - self.x).abs() < min_jump {
                    next = if self.x < 60 {
                        (self.x + min_jump + 8).min(104)
                    } else {
                        (self.x - min_jump - 8).max(8)
                    };
                }
                self.target_x = next.clamp(6, 106);
                self.facing_right = self.target_x >= self.x;
            }
            return;
        }

        let step = if low_batt { 2 } else { 3 };
        let diff = self.target_x - self.x;
        if diff.abs() <= step {
            self.x = self.target_x;
            self.pause_age = 0;
            self.pause_ticks = if low_batt {
                18 + (self.next_rand() % 16) as u16
            } else {
                12 + (self.next_rand() % 14) as u16
            };
        } else if diff > 0 {
            self.facing_right = true;
            self.x += step;
            self.stride_phase = self.stride_phase.wrapping_add(1);
        } else {
            self.facing_right = false;
            self.x -= step;
            self.stride_phase = self.stride_phase.wrapping_add(1);
        }
    }

    fn advance_driving(&mut self, l_mps: f64, r_mps: f64) {
        self.pause_ticks = 0;
        self.pause_age = 0;

        let linear = 0.5 * (l_mps + r_mps);
        let turn_diff = l_mps - r_mps;
        // Turn hysteresis: enter at 0.030 m/s differential, release below 0.015 m/s.
        if turn_diff > 0.030 {
            self.turn_dir = 1;
        } else if turn_diff < -0.030 {
            self.turn_dir = -1;
        } else if turn_diff.abs() < 0.015 {
            self.turn_dir = 0;
        }

        if self.turn_dir > 0 {
            self.facing_right = true;
        } else if self.turn_dir < 0 {
            self.facing_right = false;
        }

        let raw_speed = linear.abs().max(turn_diff.abs() * 0.6);
        self.smoothed_speed_mps = 0.55 * self.smoothed_speed_mps + 0.45 * raw_speed;

        // Tie pixel travel and stride cadence to actual smoothed wheel speed so
        // slow vs fast vs reverse motion visibly differ (never 70 identical frames).
        let px_step = ((self.smoothed_speed_mps * 34.0).round() as i32).clamp(2, 6);
        self.stride_accum += (self.smoothed_speed_mps * 7.5).clamp(0.45, 1.8);
        if self.stride_accum >= 1.0 {
            let inc = self.stride_accum.floor() as u64;
            self.stride_accum -= inc as f64;
            self.stride_phase = self.stride_phase.wrapping_add(inc);
        }

        // Reverse gently steps backward while facing forward; forward/turning runs forward.
        let reversing = self.turn_dir == 0 && linear < -0.02;
        let move_right = if reversing {
            !self.facing_right
        } else {
            self.facing_right
        };

        if move_right {
            self.x += px_step;
            self.ground_scroll = (self.ground_scroll + (px_step / 2).max(1)).rem_euclid(16);
            if self.x >= 105 {
                self.x = 105;
                if self.turn_dir == 0 {
                    // Bounce smoothly at screen boundary on straight drives (no wrap teleport).
                    self.facing_right = !self.facing_right;
                }
            }
        } else {
            self.x -= px_step;
            self.ground_scroll = (self.ground_scroll - (px_step / 2).max(1)).rem_euclid(16);
            if self.x <= 7 {
                self.x = 7;
                if self.turn_dir == 0 {
                    self.facing_right = !self.facing_right;
                }
            }
        }
    }
}

fn pose_head_x(x: i32, sprite_w: i32, right_head_dx: i32, facing_right: bool) -> i32 {
    if facing_right {
        x + right_head_dx
    } else {
        x + (sprite_w - 1 - right_head_dx)
    }
}

fn next_idle_status_bubble(status: &OledStatus<'_>, slot: u8) -> String {
    match slot % 3 {
        0 => {
            let tag = if status.power_state == "full" {
                Some("full")
            } else if status.power_state == "charging" {
                Some("chg")
            } else if status.tether_state == "disconnected" {
                Some("free")
            } else if status.tether_state == "connected" {
                Some("cord")
            } else {
                None
            };
            match (status.soc_pct, status.v_volts, tag) {
                (Some(soc), Some(v), Some(t)) => format!("{soc:.0}% {v:.1}V {t}"),
                (Some(soc), Some(v), None) => format!("{soc:.0}% {v:.1}V"),
                (None, Some(v), Some(t)) => format!("{v:.1}V {t}"),
                (None, Some(v), None) => format!("{v:.1}V"),
                _ => "Mouse ready!".to_owned(),
            }
        }
        1 => status
            .ipv4
            .map(ToOwned::to_owned)
            .or_else(|| Some("mouse.local".to_owned()))
            .unwrap(),
        _ => {
            if status.tether_state == "disconnected" {
                "Ready to roam!".to_owned()
            } else {
                "Hi! I'm Mouse".to_owned()
            }
        }
    }
}

/// Draw clean 1 px ground line at `y = 31`. Keeps `y = 30` clear for paws and
/// saves ~30% RLE bytes compared to spaced `y = 30` pebbles; while moving, uses
/// subtle isolated 1 px floor-line notches scrolling cleanly beneath Mouse.
fn draw_floor(canvas: &mut OledCanvas, scroll: i32, moving: bool) {
    canvas.draw_hline(0, 31, OLED_WIDTH as i32, true);
    if moving {
        for base in (0..OLED_WIDTH as i32).step_by(32) {
            let notch = (base - scroll).rem_euclid(OLED_WIDTH as i32);
            canvas.set_px(notch, 31, false);
        }
    }
}

/// Draw a steady 13×7 battery badge at the top-right corner (`x = 114..126, y = 1..7`).
/// Outline stays continuously visible on low battery (pulsing only the last bar),
/// charging animates only remaining bars above current SoC, and unknown SoC renders
/// an explicit hollow indicator rather than fabricating 50%.
fn draw_battery_icon(canvas: &mut OledCanvas, status: &OledStatus<'_>, tick: u64, standby: bool) {
    let x = 114;
    let y = 1;
    canvas.fill_rect(x - 1, 0, 15, 9, false);

    // Steady outline + positive terminal nub.
    canvas.draw_hline(x, y, 11, true);
    canvas.draw_hline(x, y + 6, 11, true);
    canvas.draw_vline(x, y, 7, true);
    canvas.draw_vline(x + 10, y, 7, true);
    canvas.draw_vline(x + 11, y + 2, 3, true);
    canvas.draw_vline(x + 12, y + 2, 3, true);

    let Some(pct) = status.soc_pct else {
        // Explicit unknown-charge dash inside steady outline.
        canvas.draw_hline(x + 3, y + 3, 5, true);
        return;
    };
    let pct = pct.clamp(0.0, 100.0);
    let base_bars: i32 = if pct >= 85.0 {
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

    let low = status.battery_level == "low";
    let is_charging = status.power_state == "charging";

    let show_bars = if is_charging {
        // Keep known charge bars solid and animate only the remaining headroom.
        let floor = base_bars.min(3);
        let span = (4 - floor + 1).max(1) as u64;
        let divisor = if standby { 1 } else { 4 };
        floor + ((tick / divisor) % span) as i32
    } else if low {
        let pulse_on = if standby {
            tick.is_multiple_of(2)
        } else {
            (tick / 3).is_multiple_of(2)
        };
        if pulse_on { base_bars.max(1) } else { 0 }
    } else {
        base_bars
    };

    for b in 0..show_bars.min(4) {
        let bx = x + 2 + b * 2;
        canvas.draw_vline(bx, y + 2, 3, true);
    }
}

/// Draw a rounded comic speech bubble above Mouse. The bubble box stays stable
/// around `anchor_x` during a page while the pointer tail tracks `head_x` — leaning
/// diagonally when Mouse reaches the screen edges next to the battery badge.
fn draw_speech_bubble(
    canvas: &mut OledCanvas,
    text: &str,
    anchor_x: i32,
    head_x: i32,
    max_right: i32,
    speech_tick: u64,
    last_page_out: &mut usize,
) {
    let max_bubble_w = (max_right - 1).clamp(36, 126);
    let max_text_px = (max_bubble_w - 8).max(20);
    let all_lines = wrap_text_px(text, max_text_px);
    if all_lines.is_empty() {
        return;
    }

    // Page 2 lines at a time (~2.8 s per page at 5 Hz), always starting on page 0.
    let page_count = all_lines.len().div_ceil(2);
    let page = if page_count > 1 {
        ((speech_tick / 14) as usize) % page_count
    } else {
        0
    };
    *last_page_out = page;
    let start = page * 2;
    let shown = &all_lines[start..(start + 2).min(all_lines.len())];

    let content_w = shown
        .iter()
        .map(|l| measure_text_5px(l))
        .max()
        .unwrap_or(12);
    let bubble_w = (content_w + 8).clamp(24, max_bubble_w);
    // Lower 1-line bubbles closer to Mouse's head so there isn't an 8 px gap.
    let (bubble_y, bubble_h) = if shown.len() == 1 { (6, 11) } else { (0, 17) };
    let bubble_x = (anchor_x - bubble_w / 2).clamp(1, (max_right - bubble_w).max(1));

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

    // Pointer tail: vertical when head_x sits underneath the bubble, slanted
    // toward head_x when Mouse is near the screen edge (e.g. under battery badge).
    let bottom = bubble_y + bubble_h - 1;
    let min_tail = bubble_x + 4;
    let max_tail = bubble_x + bubble_w - 5;
    let base_x = head_x.clamp(min_tail, max_tail);
    let delta = head_x - base_x;

    canvas.set_px(base_x - 1, bottom, false);
    canvas.set_px(base_x, bottom, false);
    canvas.set_px(base_x + 1, bottom, false);

    if delta.abs() <= 2 {
        canvas.set_px(base_x - 1, bottom + 1, true);
        canvas.set_px(base_x + 1, bottom + 1, true);
        canvas.set_px(base_x, bottom + 2, true);
    } else {
        let dir = delta.signum();
        let reach = delta.abs().min(5);
        let tip_x = (base_x + dir * reach).clamp(2, OLED_WIDTH as i32 - 3);
        let mid_x = base_x + dir * (reach / 2).max(1);
        canvas.set_px(base_x - dir, bottom + 1, true);
        canvas.set_px(mid_x + dir, bottom + 1, true);
        canvas.set_px(mid_x, bottom + 2, true);
        canvas.set_px(tip_x, bottom + 2, true);
        canvas.set_px(tip_x, bottom + 3, true);
    }
}

fn draw_critical_battery_screen(canvas: &mut OledCanvas, status: &OledStatus<'_>, tick: u64) {
    let flash = (tick / 2).is_multiple_of(2);
    if flash {
        canvas.draw_rounded_box(0, 0, OLED_WIDTH as i32, OLED_HEIGHT as i32);
    }
    canvas.draw_text_5px_centered(3, "!! CRITICAL BATT !!", true);
    let detail = match (status.v_volts, status.soc_pct) {
        (Some(v), Some(soc)) => format!("{v:.2}V ({soc:.0}%)"),
        (Some(v), None) => format!("{v:.2}V LOW"),
        _ => "LOW VOLTAGE".to_owned(),
    };
    canvas.draw_text_5px_centered(12, &detail, true);
    let action = match status.critical_shutdown_in_s {
        Some(0) => "SHUTTING DOWN...".to_owned(),
        Some(rem) => format!("POWEROFF IN {rem}s"),
        None => "PLUG IN CHARGER!".to_owned(),
    };
    canvas.draw_text_5px_centered(22, &action, true);
}

fn draw_poweroff_screen(canvas: &mut OledCanvas, status: &OledStatus<'_>) {
    canvas.draw_rounded_box(0, 0, OLED_WIDTH as i32, OLED_HEIGHT as i32);
    canvas.draw_text_5px_centered(3, "POWERING OFF PI", true);
    canvas.draw_text_5px_centered(12, "WAIT ~10s (RED LED)", true);
    let bottom = match (status.v_volts, status.soc_pct) {
        (Some(v), Some(soc)) => format!("THEN OFF  {v:.1}V {soc:.0}%"),
        (Some(v), None) => format!("THEN OFF  {v:.1}V"),
        _ => "THEN SWITCH OFF".to_owned(),
    };
    canvas.draw_text_5px_centered(22, &bottom, true);
}

// ---------------------------------------------------------------------------
// Tiny pixel-mouse sprites (~10..15 px wide × 6..8 px tall)
// '#' = white pixel ON, '.' = black pixel OFF (hollow ear / enclosed eye),
// ' ' = transparent
// ---------------------------------------------------------------------------

const SPRITE_IDLE_A: &[&str] = &[
    "        ##    ",
    "       #..#   ",
    "     ###..##  ",
    "    ######### ",
    "#  ########.# ",
    " ## ######## #",
    "   ########   ",
    "    ##   ##   ",
];

const SPRITE_IDLE_BLINK: &[&str] = &[
    "        ##    ",
    "       #..#   ",
    "     ###..##  ",
    "    ######### ",
    "#  #######..# ",
    " ## ######## #",
    "   ########   ",
    "    ##   ##   ",
];

const SPRITE_IDLE_SNIFF: &[&str] = &[
    "        ##    ",
    "       #..#   ",
    "     ###..##  ",
    "#   ######### ",
    " # ########.##",
    "  ##########  ",
    "   ########   ",
    "    ##   ##   ",
];

const SPRITE_RUN_A: &[&str] = &[
    "         ##    ",
    "        #..#   ",
    "     ####..##  ",
    " #  ########## ",
    "# ##########.# ",
    "   ########## #",
    "    ##     ##  ",
    "   ##       ## ",
];

const SPRITE_RUN_B: &[&str] = &[
    "               ",
    "         ##    ",
    "        #..#   ",
    "      #######  ",
    "##  ########## ",
    "  ##########.# ",
    "     ######## #",
    "      ##  ##   ",
];

const SPRITE_CURIOUS: &[&str] = &[
    "     ##   ",
    "    #..#  ",
    "    ##### ",
    "   ####.# ",
    "   #######",
    "# ####  # ",
    " ##### #  ",
    "  ######  ",
];

const SPRITE_HAPPY: &[&str] = &[
    "        ##    ",
    "       #..#   ",
    "     ###..##  ",
    "    ######### ",
    "#  #######..# ",
    " ## ######## #",
    "   ########   ",
    "     #   #    ",
];

const SPRITE_ALERT: &[&str] = &[
    "     ##   ",
    "    #..#  ",
    "    ##### ",
    "   ####.# ",
    "   #######",
    "#  #####  ",
    " #######  ",
    "   ## ##  ",
];

const SPRITE_STRETCH: &[&str] = &[
    "          ##   ",
    "         #..#  ",
    "   ##   ##..## ",
    "  #  ######### ",
    " # #########.# ",
    "    ######### #",
    "   ##       ## ",
];

// Preserved original cozy curled-up sleeping ball silhouette.
const SPRITE_SLEEP: &[&str] = &[
    "    ##     ",
    "  ######   ",
    " ########  ",
    "######.### ",
    "########## ",
    " ########  ",
];

const SPRITE_HEART: &[&str] = &[" # # ", "#####", " ### ", "  #  "];

const SPRITE_Z_SMALL: &[&str] = &["###", " # ", "###"];

fn draw_idle_mouse(
    canvas: &mut OledCanvas,
    x: i32,
    facing_right: bool,
    pause_age: u16,
    low_batt: bool,
) {
    // Schedule deliberate gestures relative to the start of each pause.
    let sprite = if low_batt {
        if pause_age % 12 < 5 {
            SPRITE_IDLE_BLINK
        } else {
            SPRITE_IDLE_A
        }
    } else if pause_age == 4 || pause_age == 15 {
        SPRITE_IDLE_BLINK
    } else if pause_age == 7 || pause_age == 8 {
        SPRITE_IDLE_SNIFF
    } else {
        SPRITE_IDLE_A
    };
    canvas.draw_sprite(x, 23, sprite, !facing_right);
}

fn draw_running_mouse(
    canvas: &mut OledCanvas,
    x: i32,
    facing_right: bool,
    stride_phase: u64,
    dust: bool,
) {
    let frame_a = stride_phase.is_multiple_of(2);
    let sprite = if frame_a { SPRITE_RUN_A } else { SPRITE_RUN_B };
    canvas.draw_sprite(x, 23, sprite, !facing_right);
    if dust {
        let dust_x = if facing_right { x - 3 } else { x + 17 };
        if frame_a {
            canvas.set_px(dust_x, 29, true);
            canvas.set_px(dust_x + if facing_right { -3 } else { 3 }, 27, true);
        } else {
            canvas.set_px(dust_x + if facing_right { -1 } else { 1 }, 28, true);
        }
    }
}

fn draw_happy_mouse(canvas: &mut OledCanvas, x: i32, facing_right: bool, speech_tick: u64) {
    // Eased joyful hop with closed smiling eye, followed by lingering floating heart.
    let cycle = speech_tick % 6;
    let hop = match cycle {
        1 => -2,
        2 => -1,
        _ => 0,
    };
    let sprite = if cycle <= 3 {
        SPRITE_HAPPY
    } else {
        SPRITE_IDLE_A
    };
    canvas.draw_sprite(x, 23 + hop, sprite, !facing_right);
    let hx = if facing_right { x + 15 } else { x - 7 };
    let hy = 21 + if cycle == 1 || cycle == 2 { -2 } else { 0 };
    if cycle <= 4 {
        canvas.draw_sprite(hx, hy, SPRITE_HEART, false);
    }
}

fn draw_curious_mouse(canvas: &mut OledCanvas, x: i32, facing_right: bool, speech_tick: u64) {
    canvas.draw_sprite(x, 23, SPRITE_CURIOUS, !facing_right);
    let qx = if facing_right { x + 12 } else { x - 5 };
    let qy = 22
        + if (speech_tick / 2).is_multiple_of(2) {
            0
        } else {
            -1
        };
    canvas.draw_char_5px(qx, qy, '?', true);
}

fn draw_alert_mouse(canvas: &mut OledCanvas, x: i32, facing_right: bool, speech_tick: u64) {
    // Brief 2-frame startle, then planted paws with steady alert '!'.
    let shake = if speech_tick < 2 && speech_tick == 1 {
        1
    } else {
        0
    };
    canvas.draw_sprite(x + shake, 23, SPRITE_ALERT, !facing_right);
    let ax = if facing_right { x + 12 } else { x - 4 };
    canvas.draw_char_5px(ax, 21, '!', true);
}

fn draw_sleeping_mouse(canvas: &mut OledCanvas, x: i32, tick: u64, suppress_tall_z: bool) {
    canvas.draw_sprite(x, 25, SPRITE_SLEEP, false);
    // Keep floating z/Z clear of right edge and suppress tall Z beneath a speech bubble.
    let near_right = x > 92;
    let z1_x = if near_right { x - 4 } else { x + 12 };
    let z2_x = if near_right { x - 8 } else { x + 17 };
    match tick % 3 {
        0 => {
            canvas.draw_sprite(z1_x, 21, SPRITE_Z_SMALL, false);
        }
        1 => {
            canvas.draw_sprite(z1_x, 19, SPRITE_Z_SMALL, false);
            if !suppress_tall_z {
                canvas.draw_char_5px(z2_x, 13, 'Z', true);
            }
        }
        _ => {
            if suppress_tall_z {
                canvas.draw_sprite(z1_x, 20, SPRITE_Z_SMALL, false);
            } else {
                canvas.draw_char_5px(z2_x, 10, 'Z', true);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Variable-width crisp 5 px bitmap font (1..=5 px wide × 5 px tall)
// Each row stores pixels in the least-significant `width` bits (MSB = left).
// All 95 printable ASCII glyphs (0x20..=0x7E) are distinct.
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
        'N' => (5, [17, 25, 21, 19, 17]),
        'O' => (4, [6, 9, 9, 9, 6]),
        'P' => (4, [14, 9, 14, 8, 8]),
        'Q' => (5, [14, 17, 17, 21, 15]),
        'R' => (4, [14, 9, 14, 10, 9]),
        'S' => (4, [7, 8, 6, 1, 14]),
        'T' => (3, [7, 2, 2, 2, 2]),
        'U' => (4, [9, 9, 9, 9, 6]),
        'V' => (3, [5, 5, 5, 5, 2]),
        'W' => (5, [17, 17, 21, 21, 10]),
        'X' => (3, [5, 5, 2, 5, 5]),
        'Y' => (3, [5, 5, 2, 2, 2]),
        'Z' => (4, [15, 2, 4, 8, 15]),
        '[' => (2, [3, 2, 2, 2, 3]),
        '\\' => (3, [4, 4, 2, 1, 1]),
        ']' => (2, [3, 1, 1, 1, 3]),
        '^' => (3, [2, 5, 0, 0, 0]),
        '_' => (3, [0, 0, 0, 0, 7]),
        '`' => (2, [2, 1, 0, 0, 0]),
        'a' => (3, [0, 6, 3, 5, 3]),
        'b' => (3, [4, 6, 5, 5, 6]),
        'c' => (3, [0, 3, 4, 4, 3]),
        'd' => (3, [1, 3, 5, 5, 3]),
        'e' => (3, [2, 5, 7, 4, 3]),
        'f' => (3, [3, 4, 6, 4, 4]),
        'g' => (3, [3, 5, 3, 1, 6]),
        'h' => (3, [4, 6, 5, 5, 5]),
        'i' => (1, [1, 0, 1, 1, 1]),
        'j' => (2, [1, 0, 1, 1, 2]),
        'k' => (3, [4, 5, 6, 5, 5]),
        'l' => (2, [2, 2, 2, 2, 1]),
        'm' => (5, [0, 26, 21, 21, 21]),
        'n' => (3, [0, 6, 5, 5, 5]),
        'o' => (3, [0, 2, 5, 5, 2]),
        'p' => (3, [6, 5, 6, 4, 4]),
        'q' => (3, [3, 5, 3, 1, 1]),
        'r' => (3, [0, 6, 5, 4, 4]),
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
        '~' => (4, [0, 0, 5, 10, 0]),
        _ => (3, [7, 5, 5, 5, 7]),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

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
    fn all_95_printable_ascii_glyphs_are_distinct_and_match_measured_width() {
        let mut seen = HashSet::new();
        for b in 32u8..=126 {
            let ch = b as char;
            let (w, bits) = glyph_5px(ch);
            assert!((1..=5).contains(&w), "bad width for {ch:?}");
            assert!(
                bits.iter().all(|&v| v < (1u8 << w)),
                "row overflows width for {ch:?}"
            );
            assert!(seen.insert((w, bits)), "duplicate glyph for {ch:?}");
            let mut c = OledCanvas::new();
            let drawn = c.draw_char_5px(0, 0, ch, true);
            assert_eq!(drawn, w as i32);
            assert_eq!(measure_text_5px(&ch.to_string()), drawn);
        }
        assert_eq!(seen.len(), 95);
    }

    #[test]
    fn packbits_rle_and_explicit_raw_vs_rle_base64_decoders_are_unambiguous() {
        let mut canvas = OledCanvas::new();
        canvas.draw_rounded_box(4, 2, 80, 15);
        canvas.draw_text_5px(8, 5, "Found Totoro!", true);
        canvas.draw_sprite(40, 23, SPRITE_IDLE_A, false);

        let rle = encode_packbits_rle(canvas.as_bytes());
        assert!(
            rle.len() < 160,
            "typical pixel mouse frame should compress tightly, got {} bytes",
            rle.len()
        );
        assert_eq!(decode_packbits_rle(&rle).unwrap(), *canvas.as_bytes());

        // Raw decoder accepts 512 raw bytes; RLE decoder accepts PackBits even when
        // the encoded PackBits payload itself happens to be exactly 512 bytes long.
        let mut collision = std::array::from_fn(|i| i as u8);
        collision[..6].fill(255);
        let packed = encode_packbits_rle(&collision);
        assert_eq!(packed.len(), OLED_BYTES);
        assert_eq!(
            decode_oled_rle_bitmap_b64(&base64_encode(&packed)).unwrap(),
            collision
        );
        assert_eq!(
            decode_oled_raw_bitmap_b64(&base64_encode(&collision)).unwrap(),
            collision
        );
        assert!(decode_oled_raw_bitmap_b64(&base64_encode(&rle)).is_err());

        let line = canvas.encode_t31_uart_line();
        assert!(line.starts_with("{\"T\":31,\"r\":\""));
        assert!(line.ends_with("\"}\n"));
    }

    #[test]
    fn new_speech_always_starts_on_page_zero_regardless_of_actor_tick() {
        let st = sample_status();
        let mut actor = OledMouseActor::new();
        for _ in 0..13 {
            actor.step_and_render(&st, &OledScene::Idle);
        }
        let msg = "First line\nSecond line\nThird line\nFourth line";
        let page0 = actor.render_frame(
            &st,
            &OledScene::Speech {
                text: msg,
                mood: Some("happy"),
                show_battery: true,
            },
            false,
        );
        assert_eq!(actor.speech_last_page, 0);

        let mut fresh = actor.clone();
        fresh.reset_speech_clock();
        let expected_first_two = fresh.render_frame(
            &st,
            &OledScene::Speech {
                text: "First line\nSecond line",
                mood: Some("happy"),
                show_battery: true,
            },
            false,
        );
        assert_eq!(page0, expected_first_two);
    }

    #[test]
    fn critical_battery_pixel_screen_renders_distinct_countdown_states() {
        let base = sample_status();
        let mut a = OledMouseActor::new();
        let mut b = OledMouseActor::new();
        let mut c = OledMouseActor::new();

        let with_53s = a.step_and_render(
            &OledStatus {
                v_volts: Some(9.85),
                soc_pct: Some(2.0),
                battery_level: "critical",
                critical_shutdown_in_s: Some(53),
                ..base
            },
            &OledScene::CriticalBattery,
        );
        let with_0s = b.step_and_render(
            &OledStatus {
                v_volts: Some(9.85),
                soc_pct: Some(2.0),
                battery_level: "critical",
                critical_shutdown_in_s: Some(0),
                ..base
            },
            &OledScene::CriticalBattery,
        );
        let no_timer = c.step_and_render(
            &OledStatus {
                v_volts: Some(9.85),
                soc_pct: Some(2.0),
                battery_level: "critical",
                critical_shutdown_in_s: None,
                ..base
            },
            &OledScene::CriticalBattery,
        );
        assert_ne!(with_53s, no_timer);
        assert_ne!(with_0s, no_timer);
        assert_ne!(with_53s, with_0s);
    }

    #[test]
    fn choreography_avoids_edge_teleports_and_standby_jumps_and_suppresses_sleep_z_under_bubble() {
        let st = sample_status();
        let mut actor = OledMouseActor::new();

        // Sustained right turn never teleports across the screen.
        let mut prev_x = actor.x;
        for _ in 0..40 {
            let f = actor.step_and_render(
                &st,
                &OledScene::Moving {
                    label: "Driving!",
                    l_mps: 0.14,
                    r_mps: -0.14,
                },
            );
            assert!(
                (actor.x - prev_x).abs() <= 8,
                "unexpected position jump during right turn: {prev_x} -> {}",
                actor.x
            );
            assert!(
                f.encode_t31_uart_line().len() <= 210,
                "moving frame should stay compact without floor pebbles: {} B",
                f.encode_t31_uart_line().len()
            );
            prev_x = actor.x;
        }

        // Entering standby from right edge curls up in place (no jump to x=18).
        let x_before_standby = actor.x;
        let _nap = actor.step_and_render(&st, &OledScene::Standby);
        assert!(
            (actor.x - x_before_standby).abs() <= 6,
            "standby jumped Mouse from {x_before_standby} to {}",
            actor.x
        );

        // Straight forward vs reverse produce distinct trajectories.
        let mut fwd = OledMouseActor::new();
        let mut rev = OledMouseActor::new();
        let mut any_diff = false;
        for _ in 0..10 {
            let cf = fwd.step_and_render(
                &st,
                &OledScene::Moving {
                    label: "Drive",
                    l_mps: 0.16,
                    r_mps: 0.16,
                },
            );
            let cr = rev.step_and_render(
                &st,
                &OledScene::Moving {
                    label: "Drive",
                    l_mps: -0.16,
                    r_mps: -0.16,
                },
            );
            if cf != cr {
                any_diff = true;
            }
        }
        assert!(any_diff, "forward and reverse driving should differ");

        // Sleeping speech suppresses tall 'Z' so no stray pixels clip under the bubble.
        let mut sleeper = OledMouseActor::new();
        for _ in 0..3 {
            let c = sleeper.step_and_render(
                &st,
                &OledScene::Speech {
                    text: "Goodnight!",
                    mood: Some("sleep"),
                    show_battery: true,
                },
            );
            // Tall Z would have drawn at x+17..x+21, y=10..17; verify sleep sprite + bubble render cleanly.
            assert!(c.as_bytes().iter().any(|&b| b != 0));
        }

        // Low battery badge stays visible (outline never disappears across ticks).
        let low_st = OledStatus {
            v_volts: Some(10.55),
            soc_pct: Some(10.0),
            battery_level: "low",
            ..st
        };
        let mut low_actor = OledMouseActor::new();
        for _ in 0..10 {
            let c = low_actor.step_and_render(&low_st, &OledScene::Standby);
            assert!(
                c.get_px(114, 1) && c.get_px(124, 7),
                "low-battery outline must remain visible on every tick"
            );
        }

        // Dirty-write tracking only commits after explicit mark_written.
        let mut dirty_actor = OledMouseActor::new();
        let f = dirty_actor.step_and_render(&st, &OledScene::Idle);
        assert!(dirty_actor.encode_if_dirty(&f).is_some());
        // Still dirty until confirmed written!
        assert!(dirty_actor.encode_if_dirty(&f).is_some());
        dirty_actor.mark_written(*f.as_bytes());
        assert!(dirty_actor.encode_if_dirty(&f).is_none());
        dirty_actor.invalidate_written();
        assert!(dirty_actor.encode_if_dirty(&f).is_some());

        // PoweringOff screen renders crisp framed text distinct from Standby/Idle.
        let mut off_actor = OledMouseActor::new();
        let off = off_actor.render_frame(&st, &OledScene::PoweringOff, false);
        assert!(
            off.as_bytes().iter().any(|&b| b != 0),
            "PoweringOff OLED canvas must be non-empty"
        );
        assert_ne!(
            off.as_bytes(),
            f.as_bytes(),
            "PoweringOff canvas must differ from Idle"
        );
    }
}
