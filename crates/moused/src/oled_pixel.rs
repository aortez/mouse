//! 128×32 1-bit monochrome single-row instrument display renderer, PackBits RLE +
//! `T=31` UART encoder, and framebuffer dirty-tracker for Mouse's 0.91" SSD1306
//! OLED (ESP32 firmware v8+).
//!
//! Layout (Variant A, single full-height row):
//! `[Vertical Battery Gauge 13×26]  [20 px %]  [20 px W]  [State Icon 20×22]`
//!
//! Every element keeps >= 2 px margin on all four edges so standby burn-in
//! pixel shifting (`±2 px`) never clips. Safety takeovers (`CriticalBattery`,
//! `PoweringOff`, `Lifted`) render full-width bold inverted single-row banners.

use std::fmt::Write as _;

use crate::motion::OledStatus;

pub const OLED_WIDTH: usize = 128;
pub const OLED_HEIGHT: usize = 32;
pub const OLED_BYTES: usize = (OLED_WIDTH * OLED_HEIGHT) / 8;

/// Maximum `T=31` wire bytes permitted while actively driving (~43 ms @ 115200 baud,
/// leaving headroom inside the 50 ms 20 Hz drive cadence while deferring dense ~695 B
/// custom bitmaps until idle).
pub const OLED_MOVING_MAX_WIRE_BYTES: usize = 500;

/// Gentle 14-step `±2 px` pixel-shift orbit used during standby to prevent OLED burn-in.
const STANDBY_SHIFT_ORBIT: [(i32, i32); 14] = [
    (0, 0),
    (1, 0),
    (2, 0),
    (2, 1),
    (1, 2),
    (0, 2),
    (-1, 2),
    (-2, 1),
    (-2, 0),
    (-2, -1),
    (-1, -2),
    (0, -2),
    (1, -2),
    (2, -1),
];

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

    pub fn invert(&mut self) {
        for byte in &mut self.buf {
            *byte = !*byte;
        }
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

    pub fn draw_frame(&mut self, x: i32, y: i32, w: i32, h: i32, t: i32, on: bool) {
        if w <= 0 || h <= 0 || t <= 0 {
            return;
        }
        self.fill_rect(x, y, w, t, on);
        self.fill_rect(x, y + h - t, w, t, on);
        self.fill_rect(x, y, t, h, on);
        self.fill_rect(x + w - t, y, t, h, on);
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

    pub fn draw_line(&mut self, x0: i32, y0: i32, x1: i32, y1: i32, thick: i32, on: bool) {
        let steps = (x1 - x0).abs().max((y1 - y0).abs()).max(1);
        for i in 0..=steps {
            let x = x0 + ((x1 - x0) * i * 2 + steps * (x1 - x0).signum()) / (2 * steps);
            let y = y0 + ((y1 - y0) * i * 2 + steps * (y1 - y0).signum()) / (2 * steps);
            self.fill_rect(x, y, thick, thick, on);
        }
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
    Lifted,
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
enum StateIcon {
    Idle,
    Sleep,
    Cord,
    Charging,
    Full,
    Driving,
    Active,
    Alert,
}

/// Stateful single-row instrument display renderer for the 128×32 monochrome OLED.
/// Tracks desired vs confirmed-written framebuffers separately so failed UART writes
/// or ESP32 resets automatically self-heal without unnecessary redraw traffic.
#[derive(Clone, Debug, Default)]
pub struct OledMouseActor {
    desired_fb: Option<[u8; OLED_BYTES]>,
    written_fb: Option<[u8; OLED_BYTES]>,
}

impl OledMouseActor {
    pub fn new() -> Self {
        Self::default()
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

    /// Retained hook called when `/oled` updates arrive.
    pub fn reset_speech_clock(&mut self) {}

    /// Render the 128×32 Variant A instrument canvas for `(status, scene)`.
    pub fn render_frame(
        &mut self,
        status: &OledStatus<'_>,
        scene: &OledScene<'_>,
        _advance_clock: bool,
    ) -> OledCanvas {
        let mut canvas = OledCanvas::new();
        match scene {
            OledScene::CriticalBattery => {
                let text = match status.critical_shutdown_in_s {
                    Some(0) => "OFF...".to_owned(),
                    Some(rem) if rem <= 99 => format!("OFF {rem}S"),
                    Some(rem) if rem < 600 => format!("OFF {}M", rem.div_ceil(60)),
                    Some(_) => "! CRIT !".to_owned(),
                    None => match status.v_volts.filter(|v| v.is_finite() && *v >= 0.0) {
                        Some(v) => format!("! {:.1}V !", (v + 0.0).clamp(0.0, 99.9)),
                        None => "! CRIT !".to_owned(),
                    },
                };
                draw_inverted_alert(&mut canvas, &text);
            }
            OledScene::PoweringOff => {
                draw_inverted_alert(&mut canvas, "OFF...");
            }
            OledScene::Lifted => {
                draw_inverted_alert(&mut canvas, "! LIFTED !");
            }
            OledScene::RawBitmap(raw) => {
                canvas = OledCanvas::from_raw(**raw);
            }
            OledScene::Standby => {
                let (dx, dy) = standby_shift_offset(status.standby_shift_step);
                let icon = select_icon(status, scene);
                draw_variant_a(&mut canvas, status, icon, dx, dy);
            }
            OledScene::Moving { .. } => {
                let icon = select_icon(status, scene);
                draw_variant_a(&mut canvas, status, icon, 0, 0);
                // Safety net: guarantee built-in driving frames always fit the active
                // motion UART wire budget so they are never deferred until stop (B1).
                if canvas.encode_t31_uart_line().len() > OLED_MOVING_MAX_WIRE_BYTES {
                    canvas.clear();
                    draw_variant_a_compact(&mut canvas, status, icon);
                }
            }
            OledScene::Speech { .. } | OledScene::Idle => {
                let icon = select_icon(status, scene);
                draw_variant_a(&mut canvas, status, icon, 0, 0);
            }
        }
        self.desired_fb = Some(*canvas.as_bytes());
        canvas
    }

    /// Convenience helper rendering a frame for `(status, scene)`.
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
}

fn standby_shift_offset(step: u64) -> (i32, i32) {
    STANDBY_SHIFT_ORBIT[(step as usize) % STANDBY_SHIFT_ORBIT.len()]
}

fn select_icon(status: &OledStatus<'_>, scene: &OledScene<'_>) -> StateIcon {
    if status.battery_level == "low" {
        return StateIcon::Alert;
    }
    let charged_done = status.power_state == "full"
        || (status.power_state == "charging" && status.charge_alert_reached);
    match scene {
        OledScene::Moving { .. } => {
            if charged_done {
                StateIcon::Full
            } else if status.power_state == "charging" {
                StateIcon::Charging
            } else {
                StateIcon::Driving
            }
        }
        OledScene::Standby => {
            if charged_done {
                StateIcon::Full
            } else if status.power_state == "charging" {
                StateIcon::Charging
            } else {
                StateIcon::Sleep
            }
        }
        OledScene::Speech { mood, .. } => {
            if charged_done {
                StateIcon::Full
            } else if status.power_state == "charging" {
                StateIcon::Charging
            } else if matches!(*mood, Some("sleep" | "nap" | "tired")) {
                StateIcon::Sleep
            } else {
                StateIcon::Active
            }
        }
        OledScene::Idle
        | OledScene::CriticalBattery
        | OledScene::PoweringOff
        | OledScene::Lifted
        | OledScene::RawBitmap(_) => {
            if charged_done {
                StateIcon::Full
            } else if status.power_state == "charging" {
                StateIcon::Charging
            } else if status.tether_state == "connected" {
                StateIcon::Cord
            } else {
                StateIcon::Idle
            }
        }
    }
}

fn valid_soc_pct(status: &OledStatus<'_>) -> Option<f64> {
    status.soc_pct.filter(|v| v.is_finite())
}

fn valid_volts(status: &OledStatus<'_>) -> Option<f64> {
    status
        .v_volts
        .filter(|v| v.is_finite() && *v >= 0.0)
        .map(|v| (v + 0.0).clamp(0.0, 99.9))
}

fn valid_watts(status: &OledStatus<'_>) -> Option<f64> {
    status
        .power_w
        .filter(|v| v.is_finite() && *v >= 0.0)
        .map(|v| (v + 0.0).clamp(0.0, 99.0))
}

fn format_primary_battery(status: &OledStatus<'_>) -> (String, Option<u8>) {
    if let Some(soc) = valid_soc_pct(status) {
        let pct = (soc + 0.0).round().clamp(0.0, 100.0) as u8;
        (format!("{pct}%"), Some(pct))
    } else if let Some(v) = valid_volts(status) {
        (format!("{v:.1}V"), None)
    } else {
        ("--%".to_owned(), None)
    }
}

fn format_power_readout(status: &OledStatus<'_>) -> String {
    if let Some(w) = valid_watts(status) {
        if w < 9.95 {
            format!("{w:.1}W")
        } else {
            format!("{w:.0}W")
        }
    } else if valid_soc_pct(status).is_some()
        && let Some(v) = valid_volts(status)
    {
        if v < 9.95 {
            format!("{v:.1}V")
        } else {
            format!("{v:.0}V")
        }
    } else {
        "--W".to_owned()
    }
}

/// Compact Variant A fallback omitting the vertical gauge if a moving frame ever
/// needed extra RLE compression headroom under [`OLED_MOVING_MAX_WIRE_BYTES`].
fn draw_variant_a_compact(canvas: &mut OledCanvas, status: &OledStatus<'_>, icon: StateIcon) {
    let (batt_text, _) = format_primary_battery(status);
    let power_text = format_power_readout(status);
    const DIGIT_W: i32 = 9;
    const DIGIT_H: i32 = 20;
    const STROKE: i32 = 2;
    const GAP: i32 = 2;
    let pw = measure_bold_text(&batt_text, DIGIT_W, STROKE, GAP);
    let ww = measure_bold_text(&power_text, DIGIT_W, STROKE, GAP);
    let sep = 8;
    let total = pw + sep + ww;
    let start_x = 4 + ((98 - total) / 2).max(0);
    draw_bold_text(
        canvas, start_x, 6, &batt_text, DIGIT_W, DIGIT_H, STROKE, GAP, true,
    );
    draw_bold_text(
        canvas,
        start_x + pw + sep,
        6,
        &power_text,
        DIGIT_W,
        DIGIT_H,
        STROKE,
        GAP,
        true,
    );
    draw_state_icon(canvas, 106, 5, 20, 22, icon);
}

/// Render Variant A:
/// `[Vert Battery 13×26 @ x=2]  [20 px %]  [20 px W]  [State Icon 20×22 @ x=106]`
/// with optional burn-in offset `(dx, dy)` in `[-2..=2]`.
fn draw_variant_a(
    canvas: &mut OledCanvas,
    status: &OledStatus<'_>,
    icon: StateIcon,
    dx: i32,
    dy: i32,
) {
    let (batt_text, pct_opt) = format_primary_battery(status);
    let power_text = format_power_readout(status);

    draw_vert_battery(canvas, 2 + dx, 3 + dy, 13, 26, pct_opt);

    const DIGIT_W: i32 = 9;
    const DIGIT_H: i32 = 20;
    const STROKE: i32 = 2;
    const GAP: i32 = 2;
    const BAND_LEFT: i32 = 18;
    const BAND_RIGHT: i32 = 103;
    const BAND_W: i32 = BAND_RIGHT - BAND_LEFT;

    let pw = measure_bold_text(&batt_text, DIGIT_W, STROKE, GAP);
    let ww = measure_bold_text(&power_text, DIGIT_W, STROKE, GAP);
    let sep = if pw + ww + 4 <= BAND_W {
        ((BAND_W - pw - ww) / 2).clamp(4, 10)
    } else {
        (BAND_W - pw - ww).max(2)
    };
    let total = pw + sep + ww;
    let start_x = BAND_LEFT + ((BAND_W - total) / 2).max(0) + dx;
    let text_y = 6 + dy;

    draw_bold_text(
        canvas, start_x, text_y, &batt_text, DIGIT_W, DIGIT_H, STROKE, GAP, true,
    );
    draw_bold_text(
        canvas,
        start_x + pw + sep,
        text_y,
        &power_text,
        DIGIT_W,
        DIGIT_H,
        STROKE,
        GAP,
        true,
    );

    draw_state_icon(canvas, 106 + dx, 5 + dy, 20, 22, icon);
}

fn draw_inverted_alert(canvas: &mut OledCanvas, text: &str) {
    const DIGIT_W: i32 = 9;
    const DIGIT_H: i32 = 20;
    const STROKE: i32 = 2;
    const GAP: i32 = 2;

    let tw = measure_bold_text(text, DIGIT_W, STROKE, GAP);
    let x = ((OLED_WIDTH as i32 - tw) / 2).max(2);
    draw_bold_text(canvas, x, 6, text, DIGIT_W, DIGIT_H, STROKE, GAP, true);
    canvas.invert();
}

// ---------------------------------------------------------------------------
// Bold geometric sans glyph renderer (20 px tall, 2 px stroke)
// ---------------------------------------------------------------------------

fn bold_glyph_width(ch: char, digit_w: i32, stroke: i32) -> i32 {
    match ch {
        '1' => (stroke + 2).max(digit_w / 2 + 1),
        'I' => (stroke + 4).max(digit_w - 3),
        '.' => stroke,
        '%' => digit_w.max(8),
        'W' | 'M' => digit_w + 2,
        ' ' => (digit_w / 3).max(3),
        '!' => stroke + 1,
        '-' => digit_w - 2,
        _ => digit_w,
    }
}

fn measure_bold_text(text: &str, digit_w: i32, stroke: i32, gap: i32) -> i32 {
    let mut total = 0i32;
    for (count, ch) in text.chars().enumerate() {
        if count > 0 {
            total += gap;
        }
        total += bold_glyph_width(ch, digit_w, stroke);
    }
    total
}

#[allow(clippy::too_many_arguments)]
fn draw_bold_text(
    canvas: &mut OledCanvas,
    x: i32,
    y: i32,
    text: &str,
    digit_w: i32,
    h: i32,
    stroke: i32,
    gap: i32,
    on: bool,
) -> i32 {
    let mut cx = x;
    for ch in text.chars() {
        let w = draw_bold_glyph(canvas, cx, y, ch, digit_w, h, stroke, on);
        cx += w + gap;
    }
    cx - gap
}

#[allow(clippy::too_many_arguments)]
fn draw_bold_glyph(
    canvas: &mut OledCanvas,
    x: i32,
    y: i32,
    ch: char,
    digit_w: i32,
    h: i32,
    stroke: i32,
    on: bool,
) -> i32 {
    let w = bold_glyph_width(ch, digit_w, stroke);
    let t = stroke;
    let mid = y + (h - t) / 2;

    match ch {
        ' ' => return w,
        '.' => {
            canvas.fill_rect(x, y + h - t, t, t, on);
            return w;
        }
        '-' => {
            canvas.fill_rect(x + 1, mid, w - 2, t, on);
            return w;
        }
        '!' => {
            let cx = x + (w - t) / 2;
            canvas.fill_rect(cx, y, t, h - t * 2 - 2, on);
            canvas.fill_rect(cx, y + h - t, t, t, on);
            return w;
        }
        '1' => {
            let rx = x + w - t;
            canvas.fill_rect(rx, y, t, h, on);
            canvas.fill_rect(rx - t + 1, y + t - 1, (t - 1).max(1), t, on);
            return w;
        }
        'I' => {
            canvas.fill_rect(x, y, w, t, on);
            canvas.fill_rect(x, y + h - t, w, t, on);
            canvas.fill_rect(x + (w - t) / 2, y, t, h, on);
            return w;
        }
        'D' => {
            canvas.fill_rect(x, y, t, h, on);
            canvas.fill_rect(x, y, w - 2, t, on);
            canvas.fill_rect(x, y + h - t, w - 2, t, on);
            canvas.fill_rect(x + w - t, y + 2, t, h - 4, on);
            return w;
        }
        '%' => {
            let r = (t * 2).max(4);
            let rt = (t - 1).max(1);
            canvas.draw_frame(x, y + 1, r, r, rt, on);
            canvas.draw_frame(x + w - r, y + h - r - 1, r, r, rt, on);
            canvas.draw_line(x + 1, y + h - 2, x + w - 2, y + 1, rt, on);
            return w;
        }
        'W' => {
            let wt = if w <= 12 { (t - 1).max(2) } else { t };
            canvas.fill_rect(x, y, wt, h - 2, on);
            canvas.fill_rect(x + w - wt, y, wt, h - 2, on);
            let mx = x + (w - wt) / 2;
            canvas.fill_rect(mx, y + h / 3, wt, h - h / 3 - 1, on);
            canvas.fill_rect(x + 1, y + h - t, w - 2, t, on);
            return w;
        }
        'M' => {
            let wt = if w <= 12 { (t - 1).max(2) } else { t };
            canvas.fill_rect(x, y + 2, wt, h - 2, on);
            canvas.fill_rect(x + w - wt, y + 2, wt, h - 2, on);
            let mx = x + (w - wt) / 2;
            canvas.fill_rect(mx, y + 1, wt, (h * 2) / 3, on);
            canvas.fill_rect(x + 1, y, w - 2, t, on);
            return w;
        }
        'T' => {
            canvas.fill_rect(x, y, w, t, on);
            canvas.fill_rect(x + (w - t) / 2, y, t, h, on);
            return w;
        }
        'V' => {
            canvas.fill_rect(x, y, t, h - 5, on);
            canvas.fill_rect(x + w - t, y, t, h - 5, on);
            let mx = x + (w - t) / 2;
            canvas.draw_line(x, y + h - 6, mx, y + h - t, t, on);
            canvas.draw_line(x + w - t, y + h - 6, mx, y + h - t, t, on);
            return w;
        }
        'R' => {
            // Bold R (left stem, top bowl, diagonal right leg)
            canvas.fill_rect(x, y, t, h, on);
            canvas.fill_rect(x, y, w - 1, t, on);
            canvas.fill_rect(x, mid, w - 1, t, on);
            canvas.fill_rect(x + w - t, y + 1, t, mid - y + t - 1, on);
            canvas.draw_line(x + w / 2, mid + t - 1, x + w - t, y + h - t, t, on);
            return w;
        }
        _ => {}
    }

    let segs = match ch {
        '0' | 'O' => "abcdef",
        '2' => "abged",
        '3' => "abgcd",
        '4' => "fgbc",
        '5' | 'S' => "afgcd",
        '6' => "afgedc",
        '7' => "abc",
        '8' => "abcdefg",
        '9' => "abfgcd",
        'F' => "afge",
        'L' => "fed",
        'E' => "afged",
        'C' => "afed",
        'P' => "abfge",
        _ => "",
    };

    if segs.contains('a') {
        canvas.fill_rect(x + 1, y, w - 2, t, on);
    }
    if segs.contains('d') {
        canvas.fill_rect(x + 1, y + h - t, w - 2, t, on);
    }
    if segs.contains('g') {
        canvas.fill_rect(x + 1, mid, w - 2, t, on);
    }
    if segs.contains('f') {
        canvas.fill_rect(x, y + 1, t, mid - y + t - 1, on);
    }
    if segs.contains('e') {
        canvas.fill_rect(x, mid, t, (y + h - 1) - mid, on);
    }
    if segs.contains('b') {
        canvas.fill_rect(x + w - t, y + 1, t, mid - y + t - 1, on);
    }
    if segs.contains('c') {
        canvas.fill_rect(x + w - t, mid, t, (y + h - 1) - mid, on);
    }

    if ch == '7' {
        canvas.fill_rect(x, y, w - 1, t, on);
        canvas.fill_rect(x + w - t, y + 1, t, h - 1, on);
    } else if ch == '4' {
        canvas.fill_rect(x, y, t, mid - y + t, on);
        canvas.fill_rect(x + w - t, y, t, h, on);
    }
    w
}

// ---------------------------------------------------------------------------
// Vertical battery gauge & bold 20×22 state icons
// ---------------------------------------------------------------------------

fn draw_vert_battery(canvas: &mut OledCanvas, x: i32, y: i32, w: i32, h: i32, pct_opt: Option<u8>) {
    let nub_w = (w / 2).max(4);
    let nub_x = x + (w - nub_w) / 2;
    canvas.fill_rect(nub_x, y, nub_w, 2, true);

    let by = y + 2;
    let bh = h - 2;
    canvas.draw_frame(x, by, w, bh, 2, true);

    if let Some(pct) = pct_opt {
        let inner_x = x + 3;
        let inner_w = w - 6;
        let inner_top = by + 3;
        let inner_h = bh - 6;
        let mut fill_h = ((inner_h * i32::from(pct) + 50) / 100).clamp(0, inner_h);
        if pct > 0 && fill_h == 0 {
            fill_h = 1;
        }
        if fill_h > 0 {
            canvas.fill_rect(
                inner_x,
                inner_top + (inner_h - fill_h),
                inner_w,
                fill_h,
                true,
            );
        }
    }
}

fn draw_state_icon(canvas: &mut OledCanvas, x: i32, y: i32, w: i32, h: i32, icon: StateIcon) {
    let cx = x + w / 2;
    let cy = y + h / 2;

    match icon {
        StateIcon::Sleep => {
            // Bold Z (bottom-left) + smaller z (top-right)
            let (zx, zy, zw, zh) = (x + 1, y + h - 15, 11, 14);
            canvas.fill_rect(zx, zy, zw, 2, true);
            canvas.fill_rect(zx, zy + zh - 2, zw, 2, true);
            canvas.draw_line(zx + zw - 2, zy + 2, zx, zy + zh - 3, 2, true);

            let (sx, sy, sw, sh) = (x + w - 9, y + 1, 8, 9);
            canvas.fill_rect(sx, sy, sw, 2, true);
            canvas.fill_rect(sx, sy + sh - 2, sw, 2, true);
            canvas.draw_line(sx + sw - 2, sy + 2, sx, sy + sh - 3, 1, true);
        }
        StateIcon::Charging => {
            // Bold lightning bolt
            canvas.draw_line(cx + 3, y + 1, cx - 5, cy + 1, 3, true);
            canvas.fill_rect(cx - 5, cy - 1, 11, 3, true);
            canvas.draw_line(cx + 4, cy + 1, cx - 4, y + h - 3, 3, true);
        }
        StateIcon::Cord => {
            // Bold AC wall plug (two prongs, body, cord tail)
            canvas.fill_rect(cx - 5, y + 1, 3, 6, true);
            canvas.fill_rect(cx + 2, y + 1, 3, 6, true);
            canvas.fill_rect(cx - 8, y + 7, 16, 8, true);
            canvas.fill_rect(cx - 5, y + 15, 10, 3, true);
            canvas.fill_rect(cx - 2, y + 18, 4, (h - 19).max(2), true);
        }
        StateIcon::Full => {
            // Bold checkmark
            canvas.draw_line(x + 2, cy + 1, cx - 2, y + h - 4, 3, true);
            canvas.draw_line(cx - 2, y + h - 4, x + w - 3, y + 3, 3, true);
        }
        StateIcon::Idle => {
            // Calm armed/ready target ring + center dot
            let r = w.min(h) / 2 - 2;
            let r_outer2 = r * r;
            let r_inner2 = (r - 2) * (r - 2);
            for py in y..(y + h) {
                for px in x..(x + w) {
                    let dx = px - cx;
                    let dy = py - cy;
                    let d2 = dx * dx + dy * dy;
                    if (r_inner2..=r_outer2).contains(&d2) || d2 <= 9 {
                        canvas.set_px(px, py, true);
                    }
                }
            }
        }
        StateIcon::Driving => {
            // Bold double forward chevrons >>
            for offset in [-5, 3] {
                let ox = cx + offset;
                canvas.draw_line(ox - 4, y + 3, ox + 3, cy, 3, true);
                canvas.draw_line(ox + 3, cy, ox - 4, y + h - 5, 3, true);
            }
        }
        StateIcon::Active => {
            // 8-ray active/thinking star
            canvas.fill_rect(cx - 2, y + 1, 4, h - 2, true);
            canvas.fill_rect(x + 2, cy - 2, w - 4, 4, true);
            canvas.draw_line(cx - 6, cy - 6, cx + 5, cy + 5, 2, true);
            canvas.draw_line(cx + 5, cy - 6, cx - 6, cy + 5, 2, true);
            canvas.fill_rect(cx - 2, cy - 2, 4, 4, false);
        }
        StateIcon::Alert => {
            // Bold warning triangle with !
            let top_y = y + 1;
            let bot_y = y + h - 2;
            canvas.draw_line(cx, top_y, x + 1, bot_y, 2, true);
            canvas.draw_line(cx, top_y, x + w - 3, bot_y, 2, true);
            canvas.fill_rect(x + 1, bot_y - 1, w - 2, 2, true);
            canvas.fill_rect(cx - 1, y + 7, 2, (h - 14).max(3), true);
            canvas.fill_rect(cx - 1, bot_y - 5, 2, 2, true);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_status() -> OledStatus<'static> {
        OledStatus {
            v_volts: Some(11.84),
            soc_pct: Some(79.0),
            remaining_minutes: Some(95.0),
            power_state: "discharging",
            battery_level: "ok",
            tether_state: "disconnected",
            power_w: Some(4.2),
            ipv4: Some("192.168.1.42"),
            wifi_rssi_dbm: Some(-52.0),
            cpu_temp_c: Some(49.0),
            fw_ver: Some(8),
            critical_shutdown_in_s: None,
            standby: false,
            standby_shift_step: 0,
            charge_alert_reached: false,
        }
    }

    fn count_lit(c: &OledCanvas) -> usize {
        let mut n = 0;
        for y in 0..OLED_HEIGHT as i32 {
            for x in 0..OLED_WIDTH as i32 {
                if c.get_px(x, y) {
                    n += 1;
                }
            }
        }
        n
    }

    fn bounding_box(c: &OledCanvas) -> Option<(i32, i32, i32, i32)> {
        let mut min_x = OLED_WIDTH as i32;
        let mut max_x = -1;
        let mut min_y = OLED_HEIGHT as i32;
        let mut max_y = -1;
        for y in 0..OLED_HEIGHT as i32 {
            for x in 0..OLED_WIDTH as i32 {
                if c.get_px(x, y) {
                    min_x = min_x.min(x);
                    max_x = max_x.max(x);
                    min_y = min_y.min(y);
                    max_y = max_y.max(y);
                }
            }
        }
        (max_x >= 0).then_some((min_x, min_y, max_x, max_y))
    }

    #[test]
    fn packbits_rle_and_base64_roundtrip_all_patterns() {
        let mut actor = OledMouseActor::new();
        let canvas = actor.step_and_render(&sample_status(), &OledScene::Idle);
        let raw = canvas.as_bytes();
        let packed = encode_packbits_rle(raw);
        let unpacked = decode_packbits_rle(&packed).expect("rle decode");
        assert_eq!(&unpacked, raw);
        let b64 = base64_encode(&packed);
        assert_eq!(decode_oled_rle_bitmap_b64(&b64).unwrap(), *raw);
        let raw_b64 = base64_encode(raw);
        assert_eq!(decode_oled_raw_bitmap_b64(&raw_b64).unwrap(), *raw);

        // Incompressible alternating bytes still roundtrip cleanly.
        let mut noise = [0u8; OLED_BYTES];
        for (i, b) in noise.iter_mut().enumerate() {
            *b = ((i * 73 + 19) & 0xFF) as u8;
        }
        let packed_n = encode_packbits_rle(&noise);
        assert_eq!(decode_packbits_rle(&packed_n).unwrap(), noise);
    }

    #[test]
    fn variant_a_renders_distinct_icons_and_respects_all_edge_margins() {
        let mut actor = OledMouseActor::new();
        let base = sample_status();

        let idle = actor.step_and_render(&base, &OledScene::Idle);
        let sleep = actor.step_and_render(
            &OledStatus {
                standby: true,
                ..base
            },
            &OledScene::Standby,
        );
        let charging = actor.step_and_render(
            &OledStatus {
                power_state: "charging",
                ..base
            },
            &OledScene::Idle,
        );
        let cord = actor.step_and_render(
            &OledStatus {
                tether_state: "connected",
                ..base
            },
            &OledScene::Idle,
        );
        let full = actor.step_and_render(
            &OledStatus {
                soc_pct: Some(100.0),
                power_state: "full",
                ..base
            },
            &OledScene::Idle,
        );
        let driving = actor.step_and_render(
            &OledStatus {
                power_w: Some(12.4),
                ..base
            },
            &OledScene::Moving {
                label: "FORWARD",
                l_mps: 0.15,
                r_mps: 0.15,
            },
        );
        let active = actor.step_and_render(
            &base,
            &OledScene::Speech {
                text: "Surveying room",
                mood: Some("happy"),
                show_battery: true,
            },
        );
        let low = actor.step_and_render(
            &OledStatus {
                soc_pct: Some(12.0),
                battery_level: "low",
                ..base
            },
            &OledScene::Idle,
        );

        let frames = [
            &idle, &sleep, &charging, &cord, &full, &driving, &active, &low,
        ];
        for (i, f) in frames.iter().enumerate() {
            let (min_x, min_y, max_x, max_y) = bounding_box(f).expect("lit pixels");
            assert!(
                min_x >= 2 && max_x <= 125 && min_y >= 3 && max_y <= 28,
                "frame {i} exceeded safe burn-in margins: ({min_x}..={max_x}, {min_y}..={max_y})"
            );
            for (j, other) in frames.iter().enumerate() {
                if i != j {
                    assert_ne!(
                        f.as_bytes(),
                        other.as_bytes(),
                        "frames {i} and {j} must differ"
                    );
                }
            }
        }
    }

    #[test]
    fn worst_case_width_and_missing_telemetry_render_cleanly() {
        let mut actor = OledMouseActor::new();
        let base = sample_status();
        // 100% + 9.9W + icon must fit without touching the battery or icon columns.
        let max_w = actor.step_and_render(
            &OledStatus {
                soc_pct: Some(100.0),
                power_w: Some(9.94),
                ..base
            },
            &OledScene::Idle,
        );
        let (min_x, _, max_x, _) = bounding_box(&max_w).unwrap();
        assert!(min_x >= 2 && max_x <= 125);

        // 9.96W rounds to "10W" (never "10.0W").
        assert_eq!(
            format_power_readout(&OledStatus {
                power_w: Some(9.96),
                ..base
            }),
            "10W"
        );
        assert_eq!(
            format_power_readout(&OledStatus {
                power_w: Some(9.94),
                ..base
            }),
            "9.9W"
        );

        // Missing, negative, -0.0, or non-finite telemetry falls back cleanly without
        // panicking, duplicating voltage, or overlapping the battery/icon columns (N2).
        for st in [
            OledStatus {
                v_volts: Some(f64::NAN),
                soc_pct: None,
                power_w: Some(f64::INFINITY),
                ..base
            },
            OledStatus {
                v_volts: Some(20.0),
                soc_pct: Some(f64::NAN),
                power_w: None,
                ..base
            },
            OledStatus {
                v_volts: Some(-0.0),
                soc_pct: Some(-0.0),
                power_w: Some(-2.5),
                ..base
            },
        ] {
            let f = actor.step_and_render(&st, &OledScene::Idle);
            assert!(count_lit(&f) > 40);
            // Verify clear vertical gutter between text band (x<=103) and right icon (x>=106).
            for y in 0..OLED_HEIGHT as i32 {
                assert!(!f.get_px(104, y), "text leaked into gutter x=104 at y={y}");
                assert!(!f.get_px(105, y), "text leaked into gutter x=105 at y={y}");
            }
        }
        assert_eq!(
            format_power_readout(&OledStatus {
                power_w: Some(-2.5),
                v_volts: None,
                ..base
            }),
            "--W"
        );
        // NaN SoC with missing watts must NOT duplicate voltage in the right column.
        assert_eq!(
            format_power_readout(&OledStatus {
                soc_pct: Some(f64::NAN),
                v_volts: Some(20.0),
                power_w: None,
                ..base
            }),
            "--W"
        );
    }

    #[test]
    fn exhaustive_driving_combinations_fit_moving_wire_budget() {
        // B1: Sweep every integer percentage (0..=100) × wattage display (0.0..=9.9 + 10..=99)
        // plus voltage-fallback and every moving icon to guarantee zero deferred driving frames.
        let mut actor = OledMouseActor::new();
        let base = sample_status();
        let scene = OledScene::Moving {
            label: "FWD",
            l_mps: 0.15,
            r_mps: 0.15,
        };
        let mut worst = 0usize;
        for pct in 0..=100u8 {
            for tenths in 0..=99u32 {
                let w = f64::from(tenths) / 10.0;
                let c = actor.render_frame(
                    &OledStatus {
                        soc_pct: Some(f64::from(pct)),
                        power_w: Some(w),
                        ..base
                    },
                    &scene,
                    false,
                );
                let n = c.encode_t31_uart_line().len();
                worst = worst.max(n);
                assert!(
                    n <= OLED_MOVING_MAX_WIRE_BYTES,
                    "moving frame {pct}% {w:.1}W exceeded budget: {n} > {OLED_MOVING_MAX_WIRE_BYTES}"
                );
            }
            for whole in 10..=99u32 {
                let c = actor.render_frame(
                    &OledStatus {
                        soc_pct: Some(f64::from(pct)),
                        power_w: Some(f64::from(whole)),
                        ..base
                    },
                    &scene,
                    false,
                );
                let n = c.encode_t31_uart_line().len();
                worst = worst.max(n);
                assert!(n <= OLED_MOVING_MAX_WIRE_BYTES);
            }
            // Voltage fallback (missing watts) and low-battery / charging moving icons.
            for (power_state, battery_level, v_volts) in [
                ("discharging", "ok", Some(12.2)),
                ("discharging", "low", Some(10.5)),
                ("charging", "ok", Some(12.6)),
            ] {
                let c = actor.render_frame(
                    &OledStatus {
                        soc_pct: Some(f64::from(pct)),
                        v_volts,
                        power_w: None,
                        power_state,
                        battery_level,
                        ..base
                    },
                    &scene,
                    false,
                );
                let n = c.encode_t31_uart_line().len();
                worst = worst.max(n);
                assert!(n <= OLED_MOVING_MAX_WIRE_BYTES);
            }
        }
        assert!(worst <= OLED_MOVING_MAX_WIRE_BYTES);
    }

    #[test]
    fn standby_burn_in_shift_moves_without_clipping_pixels() {
        let mut actor = OledMouseActor::new();
        let base = OledStatus {
            standby: true,
            ..sample_status()
        };
        let baseline = actor.step_and_render(&base, &OledScene::Standby);
        let expected_lit = count_lit(&baseline);

        let mut distinct = std::collections::HashSet::new();
        for step in 0..STANDBY_SHIFT_ORBIT.len() as u64 {
            let shifted = actor.step_and_render(
                &OledStatus {
                    standby_shift_step: step,
                    ..base
                },
                &OledScene::Standby,
            );
            assert_eq!(
                count_lit(&shifted),
                expected_lit,
                "standby shift step {step} clipped pixels!"
            );
            distinct.insert(*shifted.as_bytes());
        }
        assert_eq!(distinct.len(), STANDBY_SHIFT_ORBIT.len());
    }

    #[test]
    fn alerts_are_full_width_inverted_and_dirty_tracking_suppresses_unchanged_frames() {
        let mut actor = OledMouseActor::new();
        let base = sample_status();

        let lifted = actor.render_frame(&base, &OledScene::Lifted, false);
        let off = actor.render_frame(&base, &OledScene::PoweringOff, false);
        let crit = actor.render_frame(
            &OledStatus {
                v_volts: Some(9.6),
                battery_level: "critical",
                critical_shutdown_in_s: Some(15),
                ..base
            },
            &OledScene::CriticalBattery,
            false,
        );

        // Inverted alert screens light the vast majority of the 128×32 canvas.
        assert!(count_lit(&lifted) > 2500);
        assert!(count_lit(&off) > 2500);
        assert!(count_lit(&crit) > 2500);
        assert_ne!(lifted.as_bytes(), off.as_bytes());
        assert_ne!(off.as_bytes(), crit.as_bytes());

        // Dirty suppression: once marked written, identical render produces None.
        let crit_99 = actor.render_frame(
            &OledStatus {
                v_volts: Some(9.6),
                battery_level: "critical",
                critical_shutdown_in_s: Some(99),
                ..base
            },
            &OledScene::CriticalBattery,
            false,
        );
        let crit_300 = actor.render_frame(
            &OledStatus {
                v_volts: Some(9.6),
                battery_level: "critical",
                critical_shutdown_in_s: Some(300),
                ..base
            },
            &OledScene::CriticalBattery,
            false,
        );
        assert_ne!(
            crit_99.as_bytes(),
            crit_300.as_bytes(),
            "300s countdown must render as OFF 5M rather than clamping to OFF 99S (N3)"
        );

        let idle = actor.render_frame(&base, &OledScene::Idle, false);
        assert!(actor.encode_if_dirty(&idle).is_some());
        actor.mark_written(*idle.as_bytes());
        assert!(actor.encode_if_dirty(&idle).is_none());
        actor.invalidate_written();
        assert!(actor.encode_if_dirty(&idle).is_some());
    }

    #[test]
    fn charging_with_charge_alert_reached_renders_checkmark_icon() {
        let mut actor = OledMouseActor::new();
        let base = sample_status();
        let charging_bolt = actor.render_frame(
            &OledStatus {
                soc_pct: Some(90.0),
                power_state: "charging",
                charge_alert_reached: false,
                ..base
            },
            &OledScene::Idle,
            false,
        );
        let charging_ready = actor.render_frame(
            &OledStatus {
                soc_pct: Some(90.0),
                power_state: "charging",
                charge_alert_reached: true,
                ..base
            },
            &OledScene::Idle,
            false,
        );
        let full_check = actor.render_frame(
            &OledStatus {
                soc_pct: Some(90.0),
                power_state: "full",
                charge_alert_reached: true,
                ..base
            },
            &OledScene::Idle,
            false,
        );
        assert_ne!(
            charging_bolt.as_bytes(),
            charging_ready.as_bytes(),
            "reaching charge alert target while charging must switch bolt icon to checkmark"
        );
        assert_eq!(
            charging_ready.as_bytes(),
            full_check.as_bytes(),
            "charging with charge_alert_reached must render identical checkmark icon as Full"
        );
        let (min_x, min_y, max_x, max_y) = bounding_box(&charging_ready).unwrap();
        assert!(min_x >= 2 && max_x <= 125 && min_y >= 3 && max_y <= 28);
    }
}
