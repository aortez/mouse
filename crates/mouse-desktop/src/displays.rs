//! Live dual-display mirror widget for `mouse-desktop`:
//! - 0.91" `128×32` monochrome SSD1306 OLED (pixel-exact `GET /oled` framebuffer)
//! - 1.69" `240×280` color touch LCD (`mouse-console`, live `GET /console` telemetry +
//!   pixel-exact `104×104` 16-color canvas artwork and interactive page switching)

use std::time::{Duration, Instant};

use eframe::egui::{
    self, Align2, Color32, ColorImage, CornerRadius, FontId, Pos2, Rect, RichText, Sense, Shape,
    Stroke, StrokeKind, TextureHandle, TextureOptions, Ui, Vec2, pos2, vec2,
};
use moused::daemon::{CONSOLE_CANVAS_BYTES, CONSOLE_CANVAS_H, CONSOLE_CANVAS_W};
use moused::oled_pixel::{
    OLED_BYTES, OLED_HEIGHT, OLED_WIDTH, base64_decode, decode_oled_raw_bitmap_b64,
};

/// Maximum age before mirrored display snapshots are treated as stale.
pub const DISPLAY_FRESH_TTL: Duration = Duration::from_secs(2);

/// Canonical console page descriptors matching `firmware/console/src/console_ui.c`.
pub const CONSOLE_PAGES: [(&str, &str); 6] = [
    ("face", "Face"),
    ("radar", "Radar"),
    ("controls", "Ctrl"),
    ("thought", "Note"),
    ("imu", "IMU"),
    ("canvas", "Art"),
];

/// Snapshot of Mouse's 0.91" `128×32` SSD1306 OLED parsed from `GET /oled`.
#[derive(Clone, Debug)]
pub struct LiveOledDisplay {
    pub mode: String,
    pub layout: String,
    pub pixel_capable: bool,
    pub bitmap: Option<[u8; OLED_BYTES]>,
    pub lines: [String; 4],
    pub override_active: bool,
    pub source: Option<String>,
    pub received_at: Instant,
}

impl LiveOledDisplay {
    pub fn is_fresh(&self) -> bool {
        self.received_at.elapsed() <= DISPLAY_FRESH_TTL
    }
}

/// Active `104×104` 16-color indexed artwork/map streamed to the 1.69" console.
#[derive(Clone, Debug)]
pub struct LiveConsoleCanvas {
    pub id: u32,
    pub title: String,
    pub subtitle: String,
    pub show: bool,
    pub palette_rgb565: [u16; 16],
    pub pixels: Vec<u8>,
}

/// Live telemetry payload pushed to the 1.69" console (`GET /console` → `display`).
#[derive(Clone, Debug, Default)]
pub struct LiveConsoleDisplayTelemetry {
    pub mood: String,
    pub pill: String,
    pub txt: String,
    pub gaze: [i8; 2],
    pub batt_mv: Option<u32>,
    pub soc: Option<i32>,
    pub chg: bool,
    pub tether: bool,
    pub tether_ok: bool,
    pub temp_c: Option<i32>,
    pub lifted: bool,
    pub shutdown: bool,
    pub f_mm: Option<u16>,
    pub f_drop: bool,
    pub f_ok: bool,
    pub ftof: [u8; 4],
    pub r_mm: Option<u16>,
    pub r_drop: bool,
    pub r_ok: bool,
    pub rtof: [u8; 4],
    pub oct: [u16; 8],
    pub l_ok: bool,
}

/// Latest QMI8658 IMU summary reported by the 1.69" console (`GET /console` → `imu`).
#[derive(Clone, Debug, Default)]
pub struct LiveConsoleImu {
    pub pitch_deg: f64,
    pub roll_deg: f64,
    pub yaw_dps: f64,
    pub vib_rms_mg: u16,
    pub surface: String,
    pub cal_locked: bool,
    pub fresh: bool,
}

/// Snapshot of Mouse's 1.69" `240×280` touch LCD parsed from `GET /console`.
#[derive(Clone, Debug)]
pub struct LiveConsoleDisplay {
    pub enabled: bool,
    pub connected: bool,
    pub session_ready: bool,
    pub standby_usb_off: bool,
    pub fw: Option<String>,
    pub page: String,
    pub backlight_pct: u8,
    pub canvas_capable: bool,
    pub lift_latched: bool,
    pub lift_hold_active: bool,
    /// True when the daemon included a structured `display` telemetry object (`moused` with live mirror support).
    pub has_display: bool,
    pub display: LiveConsoleDisplayTelemetry,
    pub imu: Option<LiveConsoleImu>,
    pub canvas: Option<LiveConsoleCanvas>,
    pub received_at: Instant,
}

impl LiveConsoleDisplay {
    pub fn is_fresh(&self) -> bool {
        self.received_at.elapsed() <= DISPLAY_FRESH_TTL
    }
}

/// GPU texture cache for both mirrored displays (re-uploads only when pixels change).
#[derive(Default)]
pub struct DisplayMirrorTextures {
    oled: Option<([u8; OLED_BYTES], TextureHandle)>,
    canvas: Option<(u32, [u16; 16], Vec<u8>, TextureHandle)>,
}

/// Parse `GET /oled` JSON into a [`LiveOledDisplay`].
pub fn parse_oled_display(v: &serde_json::Value) -> LiveOledDisplay {
    let mode = v
        .get("mode")
        .and_then(serde_json::Value::as_str)
        .unwrap_or("text")
        .to_owned();
    let layout = v
        .get("layout")
        .and_then(serde_json::Value::as_str)
        .unwrap_or_else(|| {
            if mode == "pixel" {
                "instrument_single_row"
            } else {
                "text_4line"
            }
        })
        .to_owned();
    let pixel_capable = v
        .get("pixel_capable")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(mode == "pixel");
    let bitmap = v
        .get("bitmap_b64")
        .and_then(serde_json::Value::as_str)
        .and_then(|b64| decode_oled_raw_bitmap_b64(b64).ok());
    let mut lines: [String; 4] = Default::default();
    if let Some(arr) = v.get("lines").and_then(serde_json::Value::as_array) {
        for (dst, src) in lines.iter_mut().zip(arr.iter()) {
            if let Some(s) = src.as_str() {
                *dst = s.to_owned();
            }
        }
    }
    let override_active = v
        .get("override_active")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false);
    let source = v
        .get("source")
        .and_then(serde_json::Value::as_str)
        .map(ToOwned::to_owned);
    LiveOledDisplay {
        mode,
        layout,
        pixel_capable,
        bitmap,
        lines,
        override_active,
        source,
        received_at: Instant::now(),
    }
}

/// Parse `GET /console` JSON into a [`LiveConsoleDisplay`].
pub fn parse_console_display(v: &serde_json::Value) -> LiveConsoleDisplay {
    let enabled = v
        .get("enabled")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false);
    let connected = v
        .get("connected")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false);
    let session_ready = v
        .get("session_ready")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false);
    let standby_usb_off = v
        .get("standby_usb_off")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false);
    let fw = v
        .get("fw")
        .and_then(serde_json::Value::as_str)
        .map(ToOwned::to_owned);
    let page = v
        .get("page")
        .and_then(serde_json::Value::as_str)
        .unwrap_or("face")
        .to_owned();
    let backlight_pct = v
        .get("backlight_pct")
        .and_then(serde_json::Value::as_u64)
        .unwrap_or(75)
        .clamp(0, 100) as u8;
    let canvas_capable = v
        .get("canvas_capable")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false);
    let lift_latched = v
        .get("lift_latched")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false);
    let lift_hold_active = v
        .get("lift_hold_active")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false);

    let display_obj = v.get("display").and_then(serde_json::Value::as_object);
    let has_display = display_obj.is_some();
    let d = &v["display"];
    let mut gaze = [0i8; 2];
    if has_display
        && let Some(arr) = d.get("gaze").and_then(serde_json::Value::as_array)
        && arr.len() == 2
    {
        gaze[0] = arr[0].as_i64().unwrap_or(0).clamp(-100, 100) as i8;
        gaze[1] = arr[1].as_i64().unwrap_or(0).clamp(-100, 100) as i8;
    }
    let mut ftof = [0u8; 4];
    if has_display && let Some(arr) = d.get("ftof").and_then(serde_json::Value::as_array) {
        for (dst, src) in ftof.iter_mut().zip(arr.iter()) {
            *dst = src.as_u64().unwrap_or(0).min(255) as u8;
        }
    }
    let mut rtof = [0u8; 4];
    if has_display && let Some(arr) = d.get("rtof").and_then(serde_json::Value::as_array) {
        for (dst, src) in rtof.iter_mut().zip(arr.iter()) {
            *dst = src.as_u64().unwrap_or(0).min(255) as u8;
        }
    }
    let mut oct = [0u16; 8];
    if has_display && let Some(arr) = d.get("oct").and_then(serde_json::Value::as_array) {
        for (dst, src) in oct.iter_mut().zip(arr.iter()) {
            *dst = src.as_u64().unwrap_or(0).min(u16::MAX as u64) as u16;
        }
    }

    let display = if has_display {
        LiveConsoleDisplayTelemetry {
            mood: d
                .get("mood")
                .and_then(serde_json::Value::as_str)
                .unwrap_or("ready")
                .to_owned(),
            pill: d
                .get("pill")
                .and_then(serde_json::Value::as_str)
                .unwrap_or("READY")
                .to_owned(),
            txt: d
                .get("txt")
                .and_then(serde_json::Value::as_str)
                .unwrap_or("")
                .to_owned(),
            gaze,
            batt_mv: d
                .get("batt_mv")
                .and_then(serde_json::Value::as_u64)
                .map(|x| x.min(u32::MAX as u64) as u32),
            soc: d
                .get("soc")
                .and_then(serde_json::Value::as_i64)
                .map(|x| x.clamp(-1, 100) as i32),
            chg: d
                .get("chg")
                .and_then(serde_json::Value::as_bool)
                .unwrap_or(false),
            tether: d
                .get("tether")
                .and_then(serde_json::Value::as_bool)
                .unwrap_or(false),
            tether_ok: d
                .get("t_ok")
                .and_then(serde_json::Value::as_bool)
                .unwrap_or(true),
            temp_c: d
                .get("temp_c")
                .and_then(serde_json::Value::as_i64)
                .map(|x| x.clamp(-40, 125) as i32),
            lifted: d
                .get("lifted")
                .and_then(serde_json::Value::as_bool)
                .unwrap_or(false),
            shutdown: d
                .get("shutdown")
                .and_then(serde_json::Value::as_bool)
                .unwrap_or(false),
            f_mm: d
                .get("f_mm")
                .and_then(serde_json::Value::as_u64)
                .map(|x| x.min(u16::MAX as u64) as u16),
            f_drop: d
                .get("f_drop")
                .and_then(serde_json::Value::as_bool)
                .unwrap_or(false),
            f_ok: d
                .get("f_ok")
                .and_then(serde_json::Value::as_bool)
                .unwrap_or(true),
            ftof,
            r_mm: d
                .get("r_mm")
                .and_then(serde_json::Value::as_u64)
                .map(|x| x.min(u16::MAX as u64) as u16),
            r_drop: d
                .get("r_drop")
                .and_then(serde_json::Value::as_bool)
                .unwrap_or(false),
            r_ok: d
                .get("r_ok")
                .and_then(serde_json::Value::as_bool)
                .unwrap_or(true),
            rtof,
            oct,
            l_ok: d
                .get("l_ok")
                .and_then(serde_json::Value::as_bool)
                .unwrap_or(true),
        }
    } else {
        LiveConsoleDisplayTelemetry {
            f_ok: false,
            r_ok: false,
            l_ok: false,
            tether_ok: false,
            ..Default::default()
        }
    };

    let imu = v
        .get("imu")
        .filter(|x| x.is_object())
        .map(|im| LiveConsoleImu {
            pitch_deg: im
                .get("pitch_deg")
                .and_then(serde_json::Value::as_f64)
                .filter(|x| x.is_finite())
                .unwrap_or(0.0),
            roll_deg: im
                .get("roll_deg")
                .and_then(serde_json::Value::as_f64)
                .filter(|x| x.is_finite())
                .unwrap_or(0.0),
            yaw_dps: im
                .get("yaw_dps")
                .and_then(serde_json::Value::as_f64)
                .filter(|x| x.is_finite())
                .unwrap_or(0.0),
            vib_rms_mg: im
                .get("vib_rms_mg")
                .and_then(serde_json::Value::as_u64)
                .unwrap_or(0)
                .min(u16::MAX as u64) as u16,
            surface: im
                .get("surface")
                .and_then(serde_json::Value::as_str)
                .unwrap_or("still")
                .to_owned(),
            cal_locked: im
                .get("cal_locked")
                .and_then(serde_json::Value::as_bool)
                .unwrap_or(false),
            fresh: im
                .get("fresh")
                .and_then(serde_json::Value::as_bool)
                .unwrap_or(false),
        });

    let canvas = v.get("canvas").filter(|x| x.is_object()).and_then(|cv| {
        let id = cv.get("id").and_then(serde_json::Value::as_u64)? as u32;
        let title = cv
            .get("title")
            .and_then(serde_json::Value::as_str)
            .unwrap_or("")
            .to_owned();
        let subtitle = cv
            .get("subtitle")
            .and_then(serde_json::Value::as_str)
            .unwrap_or("")
            .to_owned();
        let show = cv
            .get("show")
            .and_then(serde_json::Value::as_bool)
            .unwrap_or(false);
        let mut palette_rgb565 = [0u16; 16];
        if let Some(arr) = cv
            .get("palette_rgb565")
            .and_then(serde_json::Value::as_array)
        {
            for (dst, src) in palette_rgb565.iter_mut().zip(arr.iter()) {
                *dst = src.as_u64().unwrap_or(0).min(u16::MAX as u64) as u16;
            }
        }
        let pixels = cv
            .get("pixels_b64")
            .and_then(serde_json::Value::as_str)
            .and_then(|s| base64_decode(s.trim()))
            .filter(|buf| buf.len() == CONSOLE_CANVAS_BYTES)
            .unwrap_or_default();
        Some(LiveConsoleCanvas {
            id,
            title,
            subtitle,
            show,
            palette_rgb565,
            pixels,
        })
    });

    LiveConsoleDisplay {
        enabled,
        connected,
        session_ready,
        standby_usb_off,
        fw,
        page,
        backlight_pct,
        canvas_capable,
        lift_latched,
        lift_hold_active,
        has_display,
        display,
        imu,
        canvas,
        received_at: Instant::now(),
    }
}

/// Convert an SSD1306 512-byte page-column bitmap into a crisp `128×32` `ColorImage`.
pub fn decode_oled_color_image(raw: &[u8; OLED_BYTES]) -> ColorImage {
    let on = Color32::from_rgb(198, 244, 255);
    let off = Color32::from_rgb(6, 10, 16);
    let mut pixels = vec![off; OLED_WIDTH * OLED_HEIGHT];
    for page in 0..4usize {
        for x in 0..OLED_WIDTH {
            let byte = raw[page * OLED_WIDTH + x];
            for bit in 0..8usize {
                if (byte >> bit) & 1 != 0 {
                    let y = page * 8 + bit;
                    pixels[y * OLED_WIDTH + x] = on;
                }
            }
        }
    }
    ColorImage {
        size: [OLED_WIDTH, OLED_HEIGHT],
        source_size: vec2(OLED_WIDTH as f32, OLED_HEIGHT as f32),
        pixels,
    }
}

/// Convert a 16-bit RGB565 console color into an 8-bit `Color32` via bit replication.
pub fn rgb565_to_color32(c: u16) -> Color32 {
    let r5 = ((c >> 11) & 0x1F) as u8;
    let g6 = ((c >> 5) & 0x3F) as u8;
    let b5 = (c & 0x1F) as u8;
    Color32::from_rgb(
        (r5 << 3) | (r5 >> 2),
        (g6 << 2) | (g6 >> 4),
        (b5 << 3) | (b5 >> 2),
    )
}

/// Decode a `104×104` 4-bit indexed console canvas (`high nibble = even x, low nibble = odd x`).
pub fn decode_console_canvas_image(cv: &LiveConsoleCanvas) -> Option<ColorImage> {
    if cv.pixels.len() != CONSOLE_CANVAS_BYTES {
        return None;
    }
    let palette: [Color32; 16] = std::array::from_fn(|i| rgb565_to_color32(cv.palette_rgb565[i]));
    let mut out = Vec::with_capacity(CONSOLE_CANVAS_W * CONSOLE_CANVAS_H);
    for &byte in &cv.pixels {
        out.push(palette[((byte >> 4) & 0x0F) as usize]);
        out.push(palette[(byte & 0x0F) as usize]);
    }
    Some(ColorImage {
        size: [CONSOLE_CANVAS_W, CONSOLE_CANVAS_H],
        source_size: vec2(CONSOLE_CANVAS_W as f32, CONSOLE_CANVAS_H as f32),
        pixels: out,
    })
}

/// Render both Mouse displays inside the `Rover Displays` inspector card.
/// Returns `Some(page)` if the operator clicked a console page button.
pub fn render_rover_displays_card(
    ui: &mut Ui,
    oled: Option<&LiveOledDisplay>,
    console: Option<&LiveConsoleDisplay>,
    standby_usb_off: bool,
    textures: &mut DisplayMirrorTextures,
) -> Option<&'static str> {
    // ── 1. 0.91" Monochrome SSD1306 OLED (128×32) ─────────────────────────────
    ui.horizontal(|ui| {
        ui.label(
            RichText::new("0.91\" OLED · 128×32")
                .font(FontId::monospace(11.0))
                .strong()
                .color(Color32::from_rgb(194, 214, 232)),
        );
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let (badge, col) = match oled {
                Some(o) if !o.is_fresh() => ("STALE", Color32::from_rgb(255, 187, 105)),
                Some(o) if o.layout == "custom_bitmap" => {
                    ("CUSTOM", Color32::from_rgb(255, 187, 105))
                }
                Some(o) if o.mode == "pixel" => ("LIVE · PIXEL", Color32::from_rgb(71, 240, 166)),
                Some(_) => ("4-LINE", Color32::from_rgb(154, 176, 194)),
                None => ("WAIT", Color32::from_rgb(122, 140, 158)),
            };
            ui.label(RichText::new(badge).font(FontId::monospace(9.5)).color(col));
        });
    });

    render_oled_bezel(ui, oled, textures);

    ui.add_space(10.0);

    // ── 2. 1.69" Color Touch Console (240×280) ────────────────────────────────
    let console_fresh = console.is_some_and(LiveConsoleDisplay::is_fresh);
    let is_usb_standby =
        standby_usb_off || console.is_some_and(|c| c.is_fresh() && c.standby_usb_off);
    ui.horizontal(|ui| {
        ui.label(
            RichText::new("1.69\" Console · 240×280")
                .font(FontId::monospace(11.0))
                .strong()
                .color(Color32::from_rgb(194, 214, 232)),
        );
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let (badge, col) = if let Some(c) = console {
                if !console_fresh {
                    ("STALE", Color32::from_rgb(255, 187, 105))
                } else if is_usb_standby {
                    ("USB STANDBY", Color32::from_rgb(255, 187, 105))
                } else if !c.enabled {
                    ("DISABLED", Color32::from_rgb(122, 140, 158))
                } else if !c.connected {
                    ("OFFLINE", Color32::from_rgb(255, 126, 126))
                } else if !c.has_display {
                    ("NO DISPLAY", Color32::from_rgb(255, 187, 105))
                } else if c.session_ready {
                    ("LIVE", Color32::from_rgb(71, 240, 166))
                } else {
                    ("SYNCING", Color32::from_rgb(255, 187, 105))
                }
            } else if standby_usb_off {
                ("USB STANDBY", Color32::from_rgb(255, 187, 105))
            } else {
                ("WAIT", Color32::from_rgb(122, 140, 158))
            };
            ui.label(RichText::new(badge).font(FontId::monospace(9.5)).color(col));
        });
    });

    // Interactive page selector pills for the 1.69" display.
    let mut clicked_page: Option<&'static str> = None;
    let active_page = console
        .filter(|c| c.is_fresh())
        .map_or("face", |c| c.page.as_str());
    let can_switch =
        console_fresh && !is_usb_standby && console.is_some_and(|c| c.enabled && c.connected);
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing = vec2(4.0, 4.0);
        for &(key, label) in &CONSOLE_PAGES {
            let is_active = active_page == key;
            let btn = egui::Button::new(RichText::new(label).font(FontId::monospace(9.5)).color(
                if is_active {
                    Color32::from_rgb(10, 18, 26)
                } else if can_switch {
                    Color32::from_rgb(190, 212, 232)
                } else {
                    Color32::from_rgb(108, 126, 144)
                },
            ))
            .fill(if is_active {
                Color32::from_rgb(82, 228, 204)
            } else {
                Color32::from_rgb(18, 30, 42)
            })
            .stroke(Stroke::new(
                1.0_f32,
                if is_active {
                    Color32::from_rgb(124, 245, 224)
                } else {
                    Color32::from_rgb(42, 62, 82)
                },
            ))
            .corner_radius(CornerRadius::same(4))
            .min_size(vec2(34.0, 18.0));
            if ui.add_enabled(can_switch, btn).clicked() {
                clicked_page = Some(key);
            }
        }
    });

    ui.add_space(4.0);
    render_console_bezel(ui, console, is_usb_standby, textures);

    clicked_page
}

fn render_oled_bezel(
    ui: &mut Ui,
    oled: Option<&LiveOledDisplay>,
    textures: &mut DisplayMirrorTextures,
) {
    let avail_w = ui.available_width().clamp(160.0, 320.0);
    let inner_w = (avail_w - 14.0).max(128.0);
    let screen_w = (inner_w / 128.0).floor().max(1.0) * 128.0;
    let screen_h = screen_w / 4.0;
    let bezel_size = vec2(avail_w, screen_h + 14.0);
    let (bezel_rect, resp) = ui.allocate_exact_size(bezel_size, Sense::hover());
    let painter = ui.painter();

    // Outer anodized OLED module bezel.
    painter.rect_filled(
        bezel_rect,
        CornerRadius::same(6),
        Color32::from_rgb(9, 13, 19),
    );
    painter.rect_stroke(
        bezel_rect,
        CornerRadius::same(6),
        Stroke::new(1.2_f32, Color32::from_rgb(44, 62, 80)),
        StrokeKind::Inside,
    );

    let screen_rect = Rect::from_center_size(bezel_rect.center(), vec2(screen_w, screen_h));
    painter.rect_filled(
        screen_rect,
        CornerRadius::same(2),
        Color32::from_rgb(6, 10, 16),
    );

    if let Some(o) = oled {
        if !o.is_fresh() {
            painter.text(
                screen_rect.center(),
                Align2::CENTER_CENTER,
                "OLED STALE (no recent /oled)",
                FontId::monospace(10.0),
                Color32::from_rgb(255, 187, 105),
            );
            painter.rect_stroke(
                screen_rect.expand(1.0),
                CornerRadius::same(2),
                Stroke::new(1.0_f32, Color32::from_rgb(28, 42, 56)),
                StrokeKind::Inside,
            );
            return;
        }
        if let Some(raw) = &o.bitmap {
            let needs_upload = textures
                .oled
                .as_ref()
                .is_none_or(|(cached, _)| cached != raw);
            if needs_upload {
                let img = decode_oled_color_image(raw);
                let tex = ui
                    .ctx()
                    .load_texture("mouse_oled_mirror", img, TextureOptions::NEAREST);
                textures.oled = Some((*raw, tex));
            }
            if let Some((_, tex)) = &textures.oled {
                painter.image(
                    tex.id(),
                    screen_rect,
                    Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)),
                    Color32::WHITE,
                );
            }
        } else {
            // 4-line text fallback (ESP32 fw <= v7).
            let line_h = screen_h / 4.0;
            for (idx, line) in o.lines.iter().enumerate() {
                painter.text(
                    pos2(
                        screen_rect.min.x + 6.0,
                        screen_rect.min.y + idx as f32 * line_h + 1.0,
                    ),
                    Align2::LEFT_TOP,
                    line,
                    FontId::monospace((line_h * 0.78).clamp(8.0, 13.0)),
                    Color32::from_rgb(198, 244, 255),
                );
            }
        }
        painter.rect_stroke(
            screen_rect.expand(1.0),
            CornerRadius::same(2),
            Stroke::new(1.0_f32, Color32::from_rgb(28, 42, 56)),
            StrokeKind::Inside,
        );
        let tip = format!(
            "0.91\" SSD1306 OLED (128×32)\nMode: {} · Layout: {}\n{}",
            o.mode,
            o.layout,
            o.lines
                .iter()
                .filter(|l| !l.trim().is_empty())
                .cloned()
                .collect::<Vec<_>>()
                .join("\n")
        );
        resp.on_hover_text(tip);
    } else {
        textures.oled = None;
        painter.text(
            screen_rect.center(),
            Align2::CENTER_CENTER,
            "Waiting for GET /oled…",
            FontId::monospace(10.5),
            Color32::from_rgb(110, 132, 152),
        );
    }
}

fn console_mood_accent(mood: &str, lifted: bool, drop_alert: bool, shutdown: bool) -> Color32 {
    if shutdown || drop_alert || mood == "drop" || mood == "alert" {
        Color32::from_rgb(255, 78, 88)
    } else if lifted || mood == "surprised" || mood == "low_batt" {
        Color32::from_rgb(255, 184, 46)
    } else {
        match mood {
            "happy" | "charging" => Color32::from_rgb(72, 232, 144),
            "thinking" | "exploring" => Color32::from_rgb(78, 214, 255),
            "petted" => Color32::from_rgb(246, 146, 174),
            "sleepy" => Color32::from_rgb(142, 156, 212),
            _ => Color32::from_rgb(82, 228, 204),
        }
    }
}

fn render_console_bezel(
    ui: &mut Ui,
    console: Option<&LiveConsoleDisplay>,
    is_usb_standby: bool,
    textures: &mut DisplayMirrorTextures,
) {
    let avail_w = ui.available_width().clamp(160.0, 320.0);
    // Preserve exact 240:280 (6:7) portrait ratio centered cleanly inside the column.
    let screen_w = (avail_w - 20.0).clamp(156.0, 228.0);
    let screen_h = screen_w * (280.0 / 240.0);
    let (alloc_rect, resp) = ui.allocate_exact_size(vec2(avail_w, screen_h + 14.0), Sense::hover());
    let bezel_rect =
        Rect::from_center_size(alloc_rect.center(), vec2(screen_w + 12.0, screen_h + 12.0));
    let screen_rect = Rect::from_center_size(alloc_rect.center(), vec2(screen_w, screen_h));
    let scale = screen_w / 240.0;
    let glass_r = (32.0 * scale).round() as u8;
    let bezel_r = (36.0 * scale).round() as u8;

    let painter = ui.painter();
    painter.rect_filled(
        bezel_rect,
        CornerRadius::same(bezel_r),
        Color32::from_rgb(12, 16, 22),
    );
    painter.rect_stroke(
        bezel_rect,
        CornerRadius::same(bezel_r),
        Stroke::new(1.5_f32, Color32::from_rgb(52, 70, 88)),
        StrokeKind::Inside,
    );

    if console.is_none() {
        textures.canvas = None;
    }

    let unavailable = match console {
        None if is_usb_standby => Some(("SCREEN OFF", "USB VBUS gated in standby")),
        None => Some(("CONSOLE", "Waiting for GET /console…")),
        Some(c) if !c.is_fresh() => Some(("STALE", "No recent GET /console reply")),
        Some(c) if !c.enabled => Some(("CONSOLE", "Disabled on moused")),
        Some(_) if is_usb_standby => Some(("SCREEN OFF", "USB VBUS gated in standby")),
        Some(c) if !c.connected => Some(("OFFLINE", "Console USB disconnected")),
        Some(c) if !c.has_display => Some(("TELEMETRY N/A", "Upgrade moused for live mirror")),
        Some(_) => None,
    };

    if let Some((title, sub)) = unavailable {
        painter.rect_filled(
            screen_rect,
            CornerRadius::same(glass_r),
            Color32::from_rgb(7, 10, 15),
        );
        painter.rect_stroke(
            screen_rect,
            CornerRadius::same(glass_r),
            Stroke::new(1.0_f32, Color32::from_rgb(28, 38, 50)),
            StrokeKind::Inside,
        );
        painter.text(
            screen_rect.center() - vec2(0.0, 9.0),
            Align2::CENTER_CENTER,
            title,
            FontId::monospace(11.5),
            if title == "STALE" || title == "TELEMETRY N/A" {
                Color32::from_rgb(255, 187, 105)
            } else {
                Color32::from_rgb(118, 138, 158)
            },
        );
        painter.text(
            screen_rect.center() + vec2(0.0, 9.0),
            Align2::CENTER_CENTER,
            sub,
            FontId::monospace(9.0),
            Color32::from_rgb(82, 98, 116),
        );
        return;
    }

    let c = console.expect("checked Some above");
    let d = &c.display;
    let bg = Color32::from_rgb(10, 14, 24);
    let drop_alert = d.f_drop || d.r_drop;
    let accent = console_mood_accent(&d.mood, d.lifted, drop_alert, d.shutdown);

    painter.rect_filled(screen_rect, CornerRadius::same(glass_r), bg);

    // Helper mapping firmware 240×280 coordinates into `screen_rect`.
    let pt = |x: f32, y: f32| pos2(screen_rect.min.x + x * scale, screen_rect.min.y + y * scale);
    let sz = |w: f32, h: f32| vec2(w * scale, h * scale);
    let clipped = painter.with_clip_rect(screen_rect);

    // Top 6-dot page indicator matching `draw_page_dots` in console_ui.c.
    let active_idx = CONSOLE_PAGES
        .iter()
        .position(|(k, _)| *k == c.page)
        .unwrap_or(0);
    let dot_y = 12.0;
    let dot_spacing = 12.0;
    let dot_x0 = 120.0 - ((CONSOLE_PAGES.len() - 1) as f32 * dot_spacing) * 0.5;
    for i in 0..CONSOLE_PAGES.len() {
        let col = if i == active_idx {
            accent
        } else {
            Color32::from_rgb(48, 62, 82)
        };
        clipped.circle_filled(
            pt(dot_x0 + i as f32 * dot_spacing, dot_y),
            (if i == active_idx { 3.2 } else { 2.0 }) * scale,
            col,
        );
    }

    match c.page.as_str() {
        "radar" => paint_console_radar(&clipped, d, accent, scale, &pt, &sz),
        "controls" => paint_console_controls(&clipped, d, scale, &pt, &sz),
        "thought" => paint_console_thought(&clipped, d, accent, scale, &pt, &sz),
        "imu" => paint_console_imu(&clipped, c.imu.as_ref(), accent, scale, &pt, &sz),
        "canvas" => paint_console_canvas(ui, &clipped, c, accent, scale, &pt, &sz, textures),
        _ => paint_console_face(&clipped, d, accent, scale, &pt, &sz),
    }

    painter.rect_stroke(
        screen_rect,
        CornerRadius::same(glass_r),
        Stroke::new(1.2_f32, Color32::from_rgb(40, 56, 74)),
        StrokeKind::Inside,
    );

    let fw = c.fw.as_deref().unwrap_or("unknown");
    let tip = format!(
        "1.69\" Mouse Console (240×280)\nFW: {fw} · Page: {} · Backlight: {}%\nMood: {} · Pill: {}",
        c.page, c.backlight_pct, d.mood, d.pill
    );
    resp.on_hover_text(tip);
}

fn format_console_batt_line(d: &LiveConsoleDisplayTelemetry) -> String {
    if let Some(mv) = d.batt_mv
        && mv > 0
    {
        let volts = mv as f32 / 1000.0;
        let chg = if d.chg { " +" } else { "" };
        if let Some(soc) = d.soc
            && soc >= 0
        {
            format!("{volts:.1}V {soc}%{chg}")
        } else {
            format!("{volts:.1}V{chg}")
        }
    } else {
        "MOUSE ONLINE".to_owned()
    }
}

fn paint_console_face(
    painter: &egui::Painter,
    d: &LiveConsoleDisplayTelemetry,
    accent: Color32,
    scale: f32,
    pt: &impl Fn(f32, f32) -> Pos2,
    sz: &impl Fn(f32, f32) -> Vec2,
) {
    let muted = Color32::from_rgb(150, 168, 198);
    let top_text = format_console_batt_line(d);
    painter.circle_filled(pt(74.0, 29.0), 3.0 * scale, Color32::from_rgb(72, 232, 144));
    painter.text(
        pt(124.0, 29.0),
        Align2::CENTER_CENTER,
        top_text,
        FontId::monospace((11.0 * scale).max(8.0)),
        muted,
    );

    // Subtle mood aura behind the Mouse character.
    let cx = 120.0;
    let cy = 126.0;
    let aura = Color32::from_rgba_unmultiplied(accent.r(), accent.g(), accent.b(), 34);
    painter.circle_filled(pt(cx, cy + 2.0), 80.0 * scale, aura);

    // Mouse character palette matching firmware/console/src/console_ui.c.
    let outline = Color32::from_rgb(34, 44, 64);
    let fur_main = Color32::from_rgb(204, 214, 230);
    let fur_hi = Color32::from_rgb(228, 236, 246);
    let ear_pink = Color32::from_rgb(238, 144, 170);
    let ear_pink_hi = Color32::from_rgb(248, 174, 194);
    let nose_pink = Color32::from_rgb(244, 108, 144);
    let blush = Color32::from_rgba_unmultiplied(246, 146, 174, 150);
    let eye_dark = Color32::from_rgb(18, 24, 38);

    // Round ears.
    for sign in [-1.0_f32, 1.0_f32] {
        let ex = cx + sign * 48.0;
        let ey = cy - 44.0;
        painter.circle_filled(pt(ex, ey), 30.0 * scale, outline);
        painter.circle_filled(pt(ex, ey), 27.0 * scale, fur_main);
        painter.circle_filled(pt(ex - sign * 2.0, ey + 2.0), 17.0 * scale, ear_pink);
        painter.circle_filled(pt(ex - sign * 4.0, ey + 4.0), 10.0 * scale, ear_pink_hi);
    }

    // Head oval + subtle highlight.
    painter.circle_filled(pt(cx, cy + 2.0), 56.0 * scale, outline);
    painter.circle_filled(pt(cx, cy + 2.0), 53.0 * scale, fur_main);
    painter.circle_filled(pt(cx, cy - 10.0), 34.0 * scale, fur_hi);

    // Rosy cheeks.
    let cheek_col = if matches!(d.mood.as_str(), "happy" | "petted") {
        Color32::from_rgba_unmultiplied(246, 146, 174, 210)
    } else {
        blush
    };
    painter.circle_filled(pt(cx - 32.0, cy + 16.0), 9.0 * scale, cheek_col);
    painter.circle_filled(pt(cx + 32.0, cy + 16.0), 9.0 * scale, cheek_col);

    // Expressive eyes with live gaze offset.
    let gx = (f32::from(d.gaze[0]) / 100.0) * 6.0;
    let gy = (f32::from(d.gaze[1]) / 100.0) * 5.0;
    let effective_mood = if d.lifted {
        "surprised"
    } else if d.f_drop || d.r_drop {
        "drop"
    } else {
        d.mood.as_str()
    };
    for sign in [-1.0_f32, 1.0_f32] {
        let ex = cx + sign * 22.0;
        let ey = cy - 4.0;
        match effective_mood {
            "happy" | "petted" => {
                // Cheerful curved happy eye arcs (^ ^).
                let pts = [
                    pt(ex - 11.0, ey + 3.0),
                    pt(ex - 5.0, ey - 6.0),
                    pt(ex, ey - 8.0),
                    pt(ex + 5.0, ey - 6.0),
                    pt(ex + 11.0, ey + 3.0),
                ];
                painter.add(Shape::line(
                    pts.to_vec(),
                    Stroke::new(3.2 * scale, eye_dark),
                ));
            }
            "sleepy" => {
                painter.line_segment(
                    [pt(ex - 11.0, ey + 2.0), pt(ex + 11.0, ey + 2.0)],
                    Stroke::new(3.0 * scale, eye_dark),
                );
            }
            "surprised" | "drop" | "alert" => {
                painter.circle_filled(pt(ex, ey), 14.0 * scale, Color32::WHITE);
                painter.circle_stroke(pt(ex, ey), 14.0 * scale, Stroke::new(2.0 * scale, eye_dark));
                painter.circle_filled(pt(ex + gx * 0.5, ey + gy * 0.5), 6.0 * scale, eye_dark);
                painter.circle_filled(
                    pt(ex + gx * 0.5 - 2.0, ey + gy * 0.5 - 2.0),
                    2.2 * scale,
                    Color32::WHITE,
                );
            }
            _ => {
                painter.circle_filled(pt(ex, ey), 12.5 * scale, eye_dark);
                let pupil_col = if effective_mood == "charging" {
                    Color32::from_rgb(72, 232, 144)
                } else {
                    Color32::WHITE
                };
                painter.circle_filled(pt(ex + gx - 3.5, ey + gy - 4.0), 4.0 * scale, pupil_col);
                painter.circle_filled(
                    pt(ex + gx + 3.5, ey + gy + 3.0),
                    1.8 * scale,
                    Color32::from_rgba_unmultiplied(255, 255, 255, 190),
                );
            }
        }
    }

    // Pink nose & whiskers.
    painter.circle_filled(pt(cx, cy + 16.0), 6.5 * scale, nose_pink);
    painter.circle_filled(
        pt(cx - 2.0, cy + 14.0),
        2.0 * scale,
        Color32::from_rgb(255, 210, 224),
    );
    for sign in [-1.0_f32, 1.0_f32] {
        painter.line_segment(
            [
                pt(cx + sign * 24.0, cy + 14.0),
                pt(cx + sign * 48.0, cy + 10.0),
            ],
            Stroke::new(1.5 * scale, outline),
        );
        painter.line_segment(
            [
                pt(cx + sign * 24.0, cy + 20.0),
                pt(cx + sign * 48.0, cy + 24.0),
            ],
            Stroke::new(1.5 * scale, outline),
        );
    }

    // Status pill (`READY`, `CHARGING`, `CHARGED`, `LIFTED!`, etc.).
    let pill_text = if d.shutdown {
        "POWER OFF"
    } else if d.lifted {
        "LIFTED!"
    } else if d.f_drop || d.r_drop {
        "DROP ALERT"
    } else if !d.pill.is_empty() {
        d.pill.as_str()
    } else {
        "READY"
    };
    let pill_rect = Rect::from_center_size(pt(120.0, 224.0), sz(164.0, 26.0));
    painter.rect_filled(
        pill_rect,
        CornerRadius::same((13.0 * scale).round() as u8),
        Color32::from_rgba_unmultiplied(accent.r(), accent.g(), accent.b(), 44),
    );
    painter.rect_stroke(
        pill_rect,
        CornerRadius::same((13.0 * scale).round() as u8),
        Stroke::new(1.3 * scale, accent),
        StrokeKind::Inside,
    );
    painter.text(
        pill_rect.center(),
        Align2::CENTER_CENTER,
        pill_text,
        FontId::monospace((12.0 * scale).max(8.5)),
        Color32::from_rgb(240, 248, 255),
    );

    // Compact footer tether/thought hint.
    let footer = if !d.txt.is_empty() {
        truncate_chars(&d.txt, 26)
    } else if d.chg {
        "CHARGING".to_owned()
    } else if !d.tether_ok {
        "TETHER?".to_owned()
    } else if d.tether {
        "TETHERED".to_owned()
    } else {
        "FREE".to_owned()
    };
    painter.text(
        pt(120.0, 254.0),
        Align2::CENTER_CENTER,
        footer,
        FontId::monospace((9.5 * scale).max(7.5)),
        muted,
    );
}

fn paint_console_radar(
    painter: &egui::Painter,
    d: &LiveConsoleDisplayTelemetry,
    accent: Color32,
    scale: f32,
    pt: &impl Fn(f32, f32) -> Pos2,
    sz: &impl Fn(f32, f32) -> Vec2,
) {
    let muted = Color32::from_rgb(150, 168, 198);
    painter.text(
        pt(120.0, 27.0),
        Align2::CENTER_CENTER,
        "RADAR",
        FontId::monospace((11.5 * scale).max(8.5)),
        Color32::from_rgb(235, 245, 255),
    );

    let center = pt(120.0, 134.0);
    for r in [28.0_f32, 54.0, 80.0] {
        painter.circle_stroke(
            center,
            r * scale,
            Stroke::new(1.0 * scale, Color32::from_rgb(34, 52, 72)),
        );
    }

    // 8 LiDAR octants (index 0 = forward/up, clockwise every 45 deg).
    if d.l_ok {
        for (i, &mm) in d.oct.iter().enumerate() {
            if mm == 0 {
                continue;
            }
            let dist_frac = (f32::from(mm) / 2500.0).clamp(0.15, 1.0);
            let r = dist_frac * 80.0 * scale;
            let ang = -std::f32::consts::FRAC_PI_2 + i as f32 * std::f32::consts::FRAC_PI_4;
            let col = if mm < 350 {
                Color32::from_rgb(255, 88, 96)
            } else if mm < 700 {
                Color32::from_rgb(255, 187, 105)
            } else {
                accent
            };
            let p1 = center + vec2(ang.cos() * r, ang.sin() * r);
            painter.line_segment([center, p1], Stroke::new(3.0 * scale, col));
            painter.circle_filled(p1, 3.5 * scale, col);
        }
    } else {
        painter.text(
            center,
            Align2::CENTER_CENTER,
            "LIDAR STALE",
            FontId::monospace((10.0 * scale).max(8.0)),
            Color32::from_rgb(255, 187, 105),
        );
    }

    // Rover center icon.
    let body = Rect::from_center_size(center, sz(22.0, 28.0));
    painter.rect_filled(body, CornerRadius::same(4), Color32::from_rgb(28, 44, 62));
    painter.rect_stroke(
        body,
        CornerRadius::same(4),
        Stroke::new(1.2 * scale, accent),
        StrokeKind::Inside,
    );

    // Front & rear ToF summary badges.
    let f_label = if !d.f_ok {
        "F: OFF".to_owned()
    } else if d.f_drop {
        "F: DROP!".to_owned()
    } else if let Some(mm) = d.f_mm.filter(|&m| m > 0) {
        format!("F: {:.2}m", f32::from(mm) / 1000.0)
    } else {
        "F: CLR".to_owned()
    };
    let r_label = if !d.r_ok {
        "R: OFF".to_owned()
    } else if d.r_drop {
        "R: DROP!".to_owned()
    } else if let Some(mm) = d.r_mm.filter(|&m| m > 0) {
        format!("R: {:.2}m", f32::from(mm) / 1000.0)
    } else {
        "R: CLR".to_owned()
    };
    painter.text(
        pt(68.0, 240.0),
        Align2::CENTER_CENTER,
        f_label,
        FontId::monospace((10.0 * scale).max(8.0)),
        if d.f_drop {
            Color32::from_rgb(255, 88, 96)
        } else {
            muted
        },
    );
    painter.text(
        pt(172.0, 240.0),
        Align2::CENTER_CENTER,
        r_label,
        FontId::monospace((10.0 * scale).max(8.0)),
        if d.r_drop {
            Color32::from_rgb(255, 88, 96)
        } else {
            muted
        },
    );
}

fn paint_console_controls(
    painter: &egui::Painter,
    d: &LiveConsoleDisplayTelemetry,
    scale: f32,
    pt: &impl Fn(f32, f32) -> Pos2,
    sz: &impl Fn(f32, f32) -> Vec2,
) {
    let (hdr, hdr_col) = if d.shutdown {
        ("POWERING OFF", Color32::from_rgb(255, 88, 96))
    } else if d.lifted {
        ("LIFTED!", Color32::from_rgb(255, 187, 105))
    } else if d.f_drop || d.r_drop || d.mood == "drop" {
        let msg = if d.f_drop && !d.r_drop {
            "FRONT DROP!"
        } else if d.r_drop && !d.f_drop {
            "REAR DROP!"
        } else {
            "DROP ALERT!"
        };
        (msg, Color32::from_rgb(255, 88, 96))
    } else {
        ("CONTROLS", Color32::from_rgb(235, 245, 255))
    };
    painter.text(
        pt(120.0, 27.0),
        Align2::CENTER_CENTER,
        hdr,
        FontId::monospace((11.5 * scale).max(8.5)),
        hdr_col,
    );
    let buttons = [
        (
            48.0_f32,
            44.0,
            "STOP",
            Color32::from_rgb(156, 26, 38),
            Color32::from_rgb(255, 92, 102),
        ),
        (
            100.0,
            44.0,
            "UNPLUGGED",
            Color32::from_rgb(18, 86, 94),
            Color32::from_rgb(60, 226, 214),
        ),
        (
            152.0,
            44.0,
            "CRUISE",
            Color32::from_rgb(26, 68, 146),
            Color32::from_rgb(88, 178, 255),
        ),
        (
            206.0,
            46.0,
            if d.shutdown {
                "POWER OFF!"
            } else {
                "HOLD: PWR OFF"
            },
            Color32::from_rgb(64, 38, 18),
            Color32::from_rgb(255, 168, 48),
        ),
    ];
    for (y, h, label, fill, border) in buttons {
        let r = Rect::from_min_size(pt(24.0, y), sz(192.0, h));
        let cr = CornerRadius::same((10.0 * scale).round() as u8);
        painter.rect_filled(r, cr, fill);
        painter.rect_stroke(r, cr, Stroke::new(1.4 * scale, border), StrokeKind::Inside);
        painter.text(
            r.center(),
            Align2::CENTER_CENTER,
            label,
            FontId::monospace((11.5 * scale).max(8.0)),
            Color32::from_rgb(245, 250, 255),
        );
    }
}

fn paint_console_thought(
    painter: &egui::Painter,
    d: &LiveConsoleDisplayTelemetry,
    accent: Color32,
    scale: f32,
    pt: &impl Fn(f32, f32) -> Pos2,
    sz: &impl Fn(f32, f32) -> Vec2,
) {
    painter.text(
        pt(120.0, 27.0),
        Align2::CENTER_CENTER,
        "THOUGHT",
        FontId::monospace((11.5 * scale).max(8.5)),
        Color32::from_rgb(235, 245, 255),
    );
    let card = Rect::from_min_size(pt(18.0, 50.0), sz(204.0, 178.0));
    let cr = CornerRadius::same((12.0 * scale).round() as u8);
    painter.rect_filled(card, cr, Color32::from_rgb(16, 24, 38));
    painter.rect_stroke(
        card,
        cr,
        Stroke::new(1.3 * scale, accent),
        StrokeKind::Inside,
    );

    let body = if d.txt.is_empty() {
        "No active thought or note."
    } else {
        d.txt.as_str()
    };
    let wrapped = wrap_lines(body, 22, 6);
    for (idx, line) in wrapped.iter().enumerate() {
        painter.text(
            pt(30.0, 68.0 + idx as f32 * 22.0),
            Align2::LEFT_TOP,
            line,
            FontId::monospace((11.0 * scale).max(8.0)),
            Color32::from_rgb(224, 236, 248),
        );
    }
    painter.text(
        pt(120.0, 248.0),
        Align2::CENTER_CENTER,
        format_console_batt_line(d),
        FontId::monospace((10.0 * scale).max(8.0)),
        Color32::from_rgb(150, 168, 198),
    );
}

fn paint_console_imu(
    painter: &egui::Painter,
    imu: Option<&LiveConsoleImu>,
    accent: Color32,
    scale: f32,
    pt: &impl Fn(f32, f32) -> Pos2,
    sz: &impl Fn(f32, f32) -> Vec2,
) {
    painter.text(
        pt(120.0, 27.0),
        Align2::CENTER_CENTER,
        "IMU LAB",
        FontId::monospace((11.5 * scale).max(8.5)),
        Color32::from_rgb(235, 245, 255),
    );
    let box_rect = Rect::from_min_size(pt(24.0, 48.0), sz(192.0, 114.0));
    painter.rect_filled(
        box_rect,
        CornerRadius::same(8),
        Color32::from_rgb(14, 22, 34),
    );
    painter.rect_stroke(
        box_rect,
        CornerRadius::same(8),
        Stroke::new(1.0 * scale, Color32::from_rgb(44, 62, 82)),
        StrokeKind::Inside,
    );

    if let Some(im) = imu.filter(|i| i.fresh) {
        let roll_rad = (im.roll_deg as f32).to_radians();
        let pitch_px = (im.pitch_deg as f32).clamp(-45.0, 45.0) * 0.9 * scale;
        let c = box_rect.center() + vec2(0.0, pitch_px);
        let half = 76.0 * scale;
        let dx = roll_rad.cos() * half;
        let dy = roll_rad.sin() * half;
        let box_clip = painter.with_clip_rect(box_rect.shrink(2.0));
        box_clip.line_segment(
            [c - vec2(dx, dy), c + vec2(dx, dy)],
            Stroke::new(2.2 * scale, accent),
        );
        box_clip.circle_stroke(
            box_rect.center(),
            4.5 * scale,
            Stroke::new(1.2 * scale, Color32::WHITE),
        );

        painter.text(
            pt(120.0, 182.0),
            Align2::CENTER_CENTER,
            format!("P {:+.1}°  R {:+.1}°", im.pitch_deg, im.roll_deg),
            FontId::monospace((11.0 * scale).max(8.0)),
            Color32::from_rgb(232, 242, 252),
        );
        painter.text(
            pt(120.0, 206.0),
            Align2::CENTER_CENTER,
            format!("YAW {:+.1}°/s · VIB {}mg", im.yaw_dps, im.vib_rms_mg),
            FontId::monospace((10.0 * scale).max(7.5)),
            Color32::from_rgb(154, 178, 202),
        );
        let surf_col = match im.surface.as_str() {
            "bump" => Color32::from_rgb(255, 88, 96),
            "rough" => Color32::from_rgb(255, 187, 105),
            _ => Color32::from_rgb(72, 232, 144),
        };
        painter.text(
            pt(120.0, 234.0),
            Align2::CENTER_CENTER,
            format!(
                "SURF {} · {}",
                im.surface.to_ascii_uppercase(),
                if im.cal_locked { "CAL" } else { "UNCAL" }
            ),
            FontId::monospace((10.0 * scale).max(7.5)),
            surf_col,
        );
    } else {
        let (msg, col) = if imu.is_some() {
            ("IMU STALE", Color32::from_rgb(255, 187, 105))
        } else {
            ("WAITING FOR IMU…", Color32::from_rgb(130, 150, 172))
        };
        painter.text(
            box_rect.center(),
            Align2::CENTER_CENTER,
            msg,
            FontId::monospace((10.0 * scale).max(8.0)),
            col,
        );
    }
}

#[allow(clippy::too_many_arguments)]
fn paint_console_canvas(
    ui: &Ui,
    painter: &egui::Painter,
    c: &LiveConsoleDisplay,
    accent: Color32,
    scale: f32,
    pt: &impl Fn(f32, f32) -> Pos2,
    sz: &impl Fn(f32, f32) -> Vec2,
    textures: &mut DisplayMirrorTextures,
) {
    let title = c
        .canvas
        .as_ref()
        .map(|cv| cv.title.as_str())
        .filter(|s| !s.is_empty())
        .unwrap_or("MAP / SKETCH");
    painter.text(
        pt(120.0, 27.0),
        Align2::CENTER_CENTER,
        truncate_chars(title, 22),
        FontId::monospace((11.0 * scale).max(8.0)),
        Color32::from_rgb(240, 246, 255),
    );

    let viewport = Rect::from_min_size(pt(16.0, 40.0), sz(208.0, 208.0));
    painter.rect_filled(viewport, CornerRadius::ZERO, Color32::from_rgb(14, 20, 34));

    if let Some(cv) = &c.canvas
        && cv.pixels.len() == CONSOLE_CANVAS_BYTES
    {
        let needs_upload = textures.canvas.as_ref().is_none_or(|(id, pal, pix, _)| {
            *id != cv.id || *pal != cv.palette_rgb565 || pix.as_slice() != cv.pixels.as_slice()
        });
        if needs_upload && let Some(img) = decode_console_canvas_image(cv) {
            let tex =
                ui.ctx()
                    .load_texture("mouse_console_canvas_mirror", img, TextureOptions::NEAREST);
            textures.canvas = Some((cv.id, cv.palette_rgb565, cv.pixels.clone(), tex));
        }
        if let Some((_, _, _, tex)) = &textures.canvas {
            painter.image(
                tex.id(),
                viewport,
                Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)),
                Color32::WHITE,
            );
        }
    } else {
        textures.canvas = None;
        painter.text(
            viewport.center() - vec2(0.0, 8.0 * scale),
            Align2::CENTER_CENTER,
            "NO MAP OR SKETCH",
            FontId::monospace((10.0 * scale).max(8.0)),
            Color32::from_rgb(150, 174, 204),
        );
        painter.text(
            viewport.center() + vec2(0.0, 10.0 * scale),
            Align2::CENTER_CENTER,
            "NAVIGATE OR SEND ART",
            FontId::monospace((9.0 * scale).max(7.5)),
            Color32::from_rgb(96, 120, 152),
        );
    }

    painter.rect_stroke(
        viewport.expand(1.0),
        CornerRadius::ZERO,
        Stroke::new(1.2 * scale, accent),
        StrokeKind::Inside,
    );

    // Match firmware Canvas footer warning precedence:
    // shutdown > host lift > front/rear drop > canvas subtitle > battery.
    let d = &c.display;
    let footer_pill = if d.shutdown {
        Some((
            "POWERING OFF",
            Color32::from_rgb(138, 32, 42),
            Color32::WHITE,
        ))
    } else if d.lifted || c.lift_latched {
        Some((
            "LIFTED!",
            Color32::from_rgb(76, 54, 20),
            Color32::from_rgb(255, 196, 78),
        ))
    } else if d.f_drop || d.r_drop || d.mood == "drop" {
        let drop_msg = if d.f_drop && !d.r_drop {
            "FRONT DROP!"
        } else if d.r_drop && !d.f_drop {
            "REAR DROP!"
        } else {
            "DROP ALERT!"
        };
        Some((drop_msg, Color32::from_rgb(138, 32, 42), Color32::WHITE))
    } else {
        None
    };

    if let Some((msg, bg_col, txt_col)) = footer_pill {
        let pill_rect = Rect::from_center_size(pt(120.0, 261.0), sz(156.0, 18.0));
        let cr = CornerRadius::same((9.0 * scale).round() as u8);
        painter.rect_filled(pill_rect, cr, bg_col);
        painter.text(
            pill_rect.center(),
            Align2::CENTER_CENTER,
            msg,
            FontId::monospace((9.5 * scale).max(7.5)),
            txt_col,
        );
    } else {
        let sub = c
            .canvas
            .as_ref()
            .map(|cv| cv.subtitle.as_str())
            .filter(|s| !s.is_empty())
            .map(|s| truncate_chars(s, 26))
            .unwrap_or_else(|| format_console_batt_line(&c.display));
        painter.text(
            pt(120.0, 260.0),
            Align2::CENTER_CENTER,
            sub,
            FontId::monospace((9.5 * scale).max(7.5)),
            Color32::from_rgb(150, 174, 204),
        );
    }
}

fn truncate_chars(s: &str, max_chars: usize) -> String {
    if s.chars().count() <= max_chars {
        s.to_owned()
    } else {
        let mut out: String = s.chars().take(max_chars.saturating_sub(1)).collect();
        out.push('…');
        out
    }
}

fn wrap_lines(s: &str, max_cols: usize, max_lines: usize) -> Vec<String> {
    let mut lines = Vec::new();
    let mut cur = String::new();
    for word in s.split_whitespace() {
        let add_len = if cur.is_empty() {
            word.chars().count()
        } else {
            cur.chars().count() + 1 + word.chars().count()
        };
        if !cur.is_empty() && add_len > max_cols {
            lines.push(std::mem::take(&mut cur));
            if lines.len() >= max_lines {
                return lines;
            }
        }
        if !cur.is_empty() {
            cur.push(' ');
        }
        if word.chars().count() > max_cols {
            cur.push_str(&truncate_chars(word, max_cols));
        } else {
            cur.push_str(word);
        }
    }
    if !cur.is_empty() && lines.len() < max_lines {
        lines.push(cur);
    }
    lines
}

#[cfg(test)]
mod tests {
    use super::*;
    use moused::oled_pixel::base64_encode;
    use serde_json::json;

    #[test]
    fn oled_parse_and_decode_maps_page_column_bits_accurately() {
        let mut raw = [0u8; OLED_BYTES];
        raw[0] = 0b0000_0001; // (x=0, y=0)
        raw[127] = 0b1000_0000; // (x=127, y=7)
        raw[3 * OLED_WIDTH + 64] = 0b1000_0000; // (x=64, y=31)
        let payload = json!({
            "mode": "pixel",
            "layout": "instrument_single_row",
            "pixel_capable": true,
            "bitmap_b64": base64_encode(&raw),
            "lines": [" 90% 12.2V CHG", "MOUSE READY", "", ""]
        });
        let disp = parse_oled_display(&payload);
        assert_eq!(disp.layout, "instrument_single_row");
        let bits = disp.bitmap.expect("valid 512-byte bitmap decoded");
        let img = decode_oled_color_image(&bits);
        assert_eq!(img.size, [OLED_WIDTH, OLED_HEIGHT]);
        let lit = Color32::from_rgb(198, 244, 255);
        let dark = Color32::from_rgb(6, 10, 16);
        assert_eq!(img.pixels[0], lit);
        assert_eq!(img.pixels[7 * OLED_WIDTH + 127], lit);
        assert_eq!(img.pixels[31 * OLED_WIDTH + 64], lit);
        assert_eq!(img.pixels[1], dark);
    }

    #[test]
    fn console_canvas_decode_uses_high_nibble_even_and_low_nibble_odd() {
        assert_eq!(rgb565_to_color32(0xF800), Color32::from_rgb(255, 0, 0));
        assert_eq!(rgb565_to_color32(0x07E0), Color32::from_rgb(0, 255, 0));
        assert_eq!(rgb565_to_color32(0x001F), Color32::from_rgb(0, 0, 255));
        assert_eq!(rgb565_to_color32(0xFFFF), Color32::WHITE);
        assert_eq!(rgb565_to_color32(0x0000), Color32::BLACK);

        let mut pixels = vec![0u8; CONSOLE_CANVAS_BYTES];
        pixels[0] = 0x12; // x=0 -> pal[1] (red), x=1 -> pal[2] (green)
        let mut pal = [0u16; 16];
        pal[1] = 0xF800;
        pal[2] = 0x07E0;
        let payload = json!({
            "enabled": true,
            "connected": true,
            "session_ready": true,
            "standby_usb_off": false,
            "fw": "mouse-console-0.3",
            "page": "canvas",
            "backlight_pct": 80,
            "canvas_capable": true,
            "display": {
                "mood": "happy",
                "pill": "CHARGED",
                "txt": "90% charged - ready to unplug!",
                "batt_mv": 12240,
                "soc": 90,
                "chg": true
            },
            "canvas": {
                "id": 7,
                "title": "ARENA SKETCH",
                "subtitle": "Totoro & boxes",
                "show": true,
                "palette_rgb565": pal,
                "pixels_b64": base64_encode(&pixels)
            }
        });
        let disp = parse_console_display(&payload);
        assert_eq!(disp.page, "canvas");
        assert_eq!(disp.display.pill, "CHARGED");
        let cv = disp.canvas.expect("canvas parsed");
        let img = decode_console_canvas_image(&cv).expect("canvas decoded");
        assert_eq!(img.size, [CONSOLE_CANVAS_W, CONSOLE_CANVAS_H]);
        assert_eq!(img.pixels[0], Color32::from_rgb(255, 0, 0));
        assert_eq!(img.pixels[1], Color32::from_rgb(0, 255, 0));
        assert_eq!(img.pixels[2], Color32::BLACK);
    }

    #[test]
    fn missing_display_stale_disconnect_and_canvas_content_cache_behave_safely() {
        // B5: Legacy daemon response without `display` must mark sensor validity false (never CLR).
        let legacy = parse_console_display(&json!({
            "enabled": true,
            "connected": true,
            "session_ready": true,
            "page": "radar"
        }));
        assert!(!legacy.has_display);
        assert!(!legacy.display.f_ok);
        assert!(!legacy.display.r_ok);
        assert!(!legacy.display.l_ok);
        assert!(!legacy.display.tether_ok);

        // B5: Freshness guard flags old display snapshots as stale.
        let mut stale_oled = parse_oled_display(&json!({"mode": "pixel"}));
        stale_oled.received_at = Instant::now() - Duration::from_secs(5);
        assert!(!stale_oled.is_fresh());

        let mut stale_console = parse_console_display(&json!({
            "enabled": true,
            "connected": true,
            "session_ready": true,
            "display": {"mood": "happy", "pill": "CHARGED"}
        }));
        stale_console.received_at = Instant::now() - Duration::from_secs(5);
        assert!(!stale_console.is_fresh());

        // N4: Render two different 104x104 canvases with identical ID & palette -> cache updates.
        let ctx = egui::Context::default();
        let mut textures = DisplayMirrorTextures::default();
        let pal = [
            0x0000, 0xF800, 0x07E0, 0xFFFF, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        ];
        let mut p1 = vec![0x11u8; CONSOLE_CANVAS_BYTES];
        let mut p2 = vec![0x22u8; CONSOLE_CANVAS_BYTES];
        p1[0] = 0x12;
        p2[0] = 0x21;
        let make_cv = |pix: &[u8]| {
            parse_console_display(&json!({
                "enabled": true,
                "connected": true,
                "session_ready": true,
                "page": "canvas",
                "display": {"mood": "ready", "pill": "READY"},
                "canvas": {
                    "id": 1,
                    "title": "TEST",
                    "subtitle": "SAFE",
                    "show": true,
                    "palette_rgb565": pal,
                    "pixels_b64": base64_encode(pix)
                }
            }))
        };
        let c1 = make_cv(&p1);
        let c2 = make_cv(&p2);
        let _ = ctx.run_ui(egui::RawInput::default(), |ui| {
            let _ = render_rover_displays_card(ui, None, Some(&c1), false, &mut textures);
        });
        assert_eq!(textures.canvas.as_ref().unwrap().2[0], 0x12);
        let _ = ctx.run_ui(egui::RawInput::default(), |ui| {
            let _ = render_rover_displays_card(ui, None, Some(&c2), false, &mut textures);
        });
        assert_eq!(
            textures.canvas.as_ref().unwrap().2[0],
            0x21,
            "N4: canvas texture cache must refresh when pixel bytes change under the same id/palette"
        );
    }
}
