//! Integrated overhead arena camera (`mouse-arena`) live stream, display decoder,
//! runtime mock hook, and loopback HTTP bridge for `playtime-chat` (`look_arena`).
//!
//! Spawns the host's local `mouse-arena --frames` helper (no RTSP credentials or
//! GStreamer bindings inside `mouse-desktop`) and shares the latest live JPEG
//! frame over an ephemeral `127.0.0.1:<port>` loopback endpoint so Mouse Chat can
//! inspect the arena without opening a competing RTSP stream.

use std::fs;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use serde_json::{Value, json};

const MAX_HEADER_LINE_BYTES: usize = 4096;
const MAX_FRAME_JPEG_BYTES: usize = 16 * 1024 * 1024;
const MAX_BRIDGE_CLIENTS: usize = 4;
const BRIDGE_IO_TIMEOUT: Duration = Duration::from_secs(5);
const FRESH_FRAME_WAIT_TIMEOUT: Duration = Duration::from_secs(3);
const STALE_FALLBACK_MAX_AGE: Duration = Duration::from_secs(2);
const DISPLAY_DECODE_MIN_INTERVAL: Duration = Duration::from_millis(80);
const DISPLAY_MAX_DIM_PX: u32 = 1280;
const SNAP_TIMEOUT: Duration = Duration::from_secs(10);

static SNAP_SEQ: AtomicU64 = AtomicU64::new(1);

/// Decoded RGBA frame ready for upload to an `egui` texture.
#[derive(Clone)]
pub struct ArenaDisplayFrame {
    pub seq: u64,
    pub width: usize,
    pub height: usize,
    pub rgba: Vec<u8>,
    pub received_at: Instant,
}

/// Startup configuration for [`ArenaCameraController`].
#[derive(Clone, Debug, Default)]
pub struct ArenaCameraConfig {
    /// Optional explicit path override for the `mouse-arena` helper binary.
    pub bin_override: Option<PathBuf>,
    /// Start streaming and allow Mouse Chat access automatically when `mouse-arena` is found.
    /// Defaults to `false` in `DesktopConfig::default()` so headless tests stay hermetic;
    /// interactive `mouse-desktop` sets this to `true`.
    pub autostart: bool,
}

/// Compact read-only status snapshot exposed to UI and the UI Control API.
#[derive(Clone, Debug)]
pub struct ArenaCameraStatus {
    pub available: bool,
    pub helper_path: Option<PathBuf>,
    pub stream_enabled: bool,
    pub allow_agent_view: bool,
    pub mocked: bool,
    pub frame_seq: u64,
    pub width: Option<usize>,
    pub height: Option<usize>,
    pub fps: f32,
    pub error: Option<String>,
    pub bridge_url: Option<String>,
}

struct MockArenaFrame {
    jpeg: Arc<Vec<u8>>,
    display: ArenaDisplayFrame,
    raw_dims: (usize, usize),
}

struct ArenaState {
    stream_enabled: bool,
    allow_agent_view: bool,
    mock: Option<MockArenaFrame>,
    latest_jpeg: Option<Arc<Vec<u8>>>,
    latest_seq: u64,
    latest_raw_dims: Option<(usize, usize)>,
    latest_received_at: Option<Instant>,
    display_frame: Option<ArenaDisplayFrame>,
    fps: f32,
    error: Option<String>,
}

struct ArenaShared {
    helper_path: Option<PathBuf>,
    stop: AtomicBool,
    active_child: Mutex<Option<Child>>,
    active_clients: AtomicUsize,
    state: Mutex<ArenaState>,
    cvar: Condvar,
}

impl ArenaShared {
    fn is_available_locked(&self, st: &ArenaState) -> bool {
        st.mock.is_some() || self.helper_path.is_some()
    }

    fn kill_active_child(&self) {
        if let Ok(mut guard) = self.active_child.lock()
            && let Some(child) = guard.as_mut()
        {
            let _ = child.kill();
        }
    }

    fn reap_active_child(&self) {
        let taken = self.active_child.lock().ok().and_then(|mut g| g.take());
        if let Some(mut child) = taken {
            let _ = child.kill();
            let _ = child.wait();
        }
    }
}

/// Owns the background `mouse-arena --frames` stream worker and the loopback HTTP bridge.
pub struct ArenaCameraController {
    shared: Arc<ArenaShared>,
    bridge_url: Option<String>,
    reader_handle: Option<JoinHandle<()>>,
    bridge_handle: Option<JoinHandle<()>>,
}

impl Drop for ArenaCameraController {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::SeqCst);
        self.shared.kill_active_child();
        self.shared.cvar.notify_all();
        if let Some(h) = self.reader_handle.take() {
            let _ = h.join();
        }
        if let Some(h) = self.bridge_handle.take() {
            let _ = h.join();
        }
        self.shared.reap_active_child();
    }
}

impl ArenaCameraController {
    pub fn new(config: ArenaCameraConfig) -> Self {
        let helper_path = resolve_mouse_arena_bin(config.bin_override.as_deref());
        let start_on = config.autostart && helper_path.is_some();
        let shared = Arc::new(ArenaShared {
            helper_path,
            stop: AtomicBool::new(false),
            active_child: Mutex::new(None),
            active_clients: AtomicUsize::new(0),
            state: Mutex::new(ArenaState {
                stream_enabled: start_on,
                allow_agent_view: start_on,
                mock: None,
                latest_jpeg: None,
                latest_seq: 0,
                latest_raw_dims: None,
                latest_received_at: None,
                display_frame: None,
                fps: 0.0,
                error: None,
            }),
            cvar: Condvar::new(),
        });

        let (bridge_url, bridge_handle) = spawn_loopback_bridge(Arc::clone(&shared));
        let reader_shared = Arc::clone(&shared);
        let reader_handle = thread::Builder::new()
            .name("mouse-arena-stream".into())
            .spawn(move || arena_stream_loop(reader_shared))
            .ok();

        Self {
            shared,
            bridge_url,
            reader_handle,
            bridge_handle,
        }
    }

    /// Ephemeral loopback HTTP base URL (`http://127.0.0.1:<port>`) passed to `playtime-chat --arena-cam`.
    pub fn bridge_url(&self) -> Option<&str> {
        self.bridge_url.as_deref()
    }

    pub fn status(&self) -> ArenaCameraStatus {
        let Ok(st) = self.shared.state.lock() else {
            return ArenaCameraStatus {
                available: self.shared.helper_path.is_some(),
                helper_path: self.shared.helper_path.clone(),
                stream_enabled: false,
                allow_agent_view: false,
                mocked: false,
                frame_seq: 0,
                width: None,
                height: None,
                fps: 0.0,
                error: Some("arena state lock poisoned".into()),
                bridge_url: self.bridge_url.clone(),
            };
        };
        let (frame_seq, dims) = if let Some(ref m) = st.mock {
            (m.display.seq, Some(m.raw_dims))
        } else {
            (st.latest_seq, st.latest_raw_dims)
        };
        ArenaCameraStatus {
            available: self.shared.is_available_locked(&st),
            helper_path: self.shared.helper_path.clone(),
            stream_enabled: st.stream_enabled,
            allow_agent_view: st.allow_agent_view,
            mocked: st.mock.is_some(),
            frame_seq,
            width: dims.map(|d| d.0),
            height: dims.map(|d| d.1),
            fps: st.fps,
            error: st.error.clone(),
            bridge_url: self.bridge_url.clone(),
        }
    }

    pub fn status_json(&self) -> Value {
        let s = self.status();
        json!({
            "available": s.available,
            "stream_enabled": s.stream_enabled,
            "allow_agent_view": s.allow_agent_view,
            "mocked": s.mocked,
            "frame_seq": s.frame_seq,
            "width": s.width,
            "height": s.height,
            "fps": (s.fps * 10.0).round() / 10.0,
            "error": s.error,
            "bridge_url": s.bridge_url,
        })
    }

    /// Return the latest decoded RGBA display frame if its sequence number is newer than `last_seq`.
    pub fn take_newer_display_frame(&self, last_seq: u64) -> Option<ArenaDisplayFrame> {
        let st = self.shared.state.lock().ok()?;
        let frame = st
            .mock
            .as_ref()
            .map(|m| &m.display)
            .or(st.display_frame.as_ref())?;
        (frame.seq != last_seq).then(|| frame.clone())
    }

    pub fn set_stream_enabled(&self, enabled: bool) {
        if let Ok(mut st) = self.shared.state.lock() {
            if st.stream_enabled == enabled {
                return;
            }
            st.stream_enabled = enabled;
            if !enabled {
                st.fps = 0.0;
                st.error = None;
            }
        }
        if !enabled {
            self.shared.kill_active_child();
        }
        self.shared.cvar.notify_all();
    }

    pub fn set_allow_agent_view(&self, allow: bool) {
        if let Ok(mut st) = self.shared.state.lock() {
            st.allow_agent_view = allow;
        }
        self.shared.cvar.notify_all();
    }

    /// Inject a deterministic synthetic arena frame (for automated functional tests and offline previews).
    pub fn set_mock_frame_rgb(
        &self,
        width: u32,
        height: u32,
        rgb: [u8; 3],
    ) -> Result<ArenaCameraStatus, String> {
        let w = width.clamp(16, 1920);
        let h = height.clamp(16, 1080);
        let mut img = image::RgbImage::from_pixel(w, h, image::Rgb(rgb));
        // Draw a distinct centered blue LiDAR-cap target marker so automated visual checks can verify orientation.
        let cx = (w / 2) as i32;
        let cy = (h / 2) as i32;
        let r = (w.min(h) / 10).max(4) as i32;
        for y in (cy - r).max(0)..=(cy + r).min(h as i32 - 1) {
            for x in (cx - r).max(0)..=(cx + r).min(w as i32 - 1) {
                let dx = x - cx;
                let dy = y - cy;
                if dx * dx + dy * dy <= r * r {
                    img.put_pixel(x as u32, y as u32, image::Rgb([48, 132, 244]));
                }
            }
        }
        let mut jpeg = Vec::with_capacity(32 * 1024);
        let mut enc = image::codecs::jpeg::JpegEncoder::new_with_quality(&mut jpeg, 88);
        enc.encode(img.as_raw(), w, h, image::ExtendedColorType::Rgb8)
            .map_err(|e| format!("failed to encode mock arena JPEG: {e}"))?;
        self.set_mock_jpeg(jpeg)
    }

    /// Inject raw JPEG/PNG image bytes as the synthetic arena frame.
    pub fn set_mock_jpeg(&self, raw: Vec<u8>) -> Result<ArenaCameraStatus, String> {
        if raw.is_empty() || raw.len() > MAX_FRAME_JPEG_BYTES {
            return Err("mock arena frame size out of bounds".into());
        }
        let decoded =
            image::load_from_memory(&raw).map_err(|e| format!("invalid mock arena image: {e}"))?;
        let raw_dims = (decoded.width() as usize, decoded.height() as usize);
        let jpeg = if raw.starts_with(&[0xFF, 0xD8]) {
            raw
        } else {
            let rgb = decoded.to_rgb8();
            let mut out = Vec::with_capacity(32 * 1024);
            let mut enc = image::codecs::jpeg::JpegEncoder::new_with_quality(&mut out, 88);
            enc.encode(
                rgb.as_raw(),
                rgb.width(),
                rgb.height(),
                image::ExtendedColorType::Rgb8,
            )
            .map_err(|e| format!("failed to encode mock JPEG: {e}"))?;
            out
        };
        let display_img =
            if decoded.width() > DISPLAY_MAX_DIM_PX || decoded.height() > DISPLAY_MAX_DIM_PX {
                decoded.resize(
                    DISPLAY_MAX_DIM_PX,
                    DISPLAY_MAX_DIM_PX,
                    image::imageops::FilterType::Triangle,
                )
            } else {
                decoded
            };
        let rgba = display_img.to_rgba8();
        let (dw, dh) = (rgba.width() as usize, rgba.height() as usize);
        {
            let mut st = self
                .shared
                .state
                .lock()
                .map_err(|_| "arena state lock poisoned".to_owned())?;
            st.latest_seq = st.latest_seq.saturating_add(1);
            let seq = st.latest_seq;
            st.mock = Some(MockArenaFrame {
                jpeg: Arc::new(jpeg),
                display: ArenaDisplayFrame {
                    seq,
                    width: dw,
                    height: dh,
                    rgba: rgba.into_raw(),
                    received_at: Instant::now(),
                },
                raw_dims,
            });
            st.error = None;
            st.fps = 0.0;
        }
        self.shared.kill_active_child();
        self.shared.cvar.notify_all();
        Ok(self.status())
    }

    pub fn clear_mock_frame(&self) -> ArenaCameraStatus {
        if let Ok(mut st) = self.shared.state.lock() {
            st.mock = None;
            st.latest_seq = st.latest_seq.saturating_add(1);
        }
        self.shared.cvar.notify_all();
        self.status()
    }
}

fn is_executable_file(path: &Path) -> bool {
    let Ok(meta) = fs::metadata(path) else {
        return false;
    };
    if !meta.is_file() {
        return false;
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        meta.permissions().mode() & 0o111 != 0
    }
    #[cfg(not(unix))]
    {
        true
    }
}

/// Resolve the local `mouse-arena` helper executable (`override` -> `MOUSE_ARENA_BIN` -> `PATH` -> `~/.local/bin/mouse-arena`).
pub fn resolve_mouse_arena_bin(explicit: Option<&Path>) -> Option<PathBuf> {
    if let Some(p) = explicit {
        return is_executable_file(p).then(|| p.to_path_buf());
    }
    if let Some(env_bin) = std::env::var_os("MOUSE_ARENA_BIN")
        && !env_bin.is_empty()
    {
        let p = PathBuf::from(env_bin);
        return is_executable_file(&p).then_some(p);
    }
    if let Some(path_env) = std::env::var_os("PATH") {
        for dir in std::env::split_paths(&path_env) {
            let candidate = dir.join("mouse-arena");
            if is_executable_file(&candidate) {
                return Some(candidate);
            }
        }
    }
    if let Some(home) = std::env::var_os("HOME") {
        let candidate = PathBuf::from(home).join(".local/bin/mouse-arena");
        if is_executable_file(&candidate) {
            return Some(candidate);
        }
    }
    None
}

fn arena_stream_loop(shared: Arc<ArenaShared>) {
    let mut backoff_ms = 250u64;
    while !shared.stop.load(Ordering::Relaxed) {
        let should_run = {
            let Ok(mut st) = shared.state.lock() else {
                return;
            };
            while !shared.stop.load(Ordering::Relaxed)
                && (!st.stream_enabled || st.mock.is_some() || shared.helper_path.is_none())
            {
                let (next_st, _) = match shared.cvar.wait_timeout(st, Duration::from_millis(200)) {
                    Ok(res) => res,
                    Err(_) => return,
                };
                st = next_st;
            }
            !shared.stop.load(Ordering::Relaxed)
                && st.stream_enabled
                && st.mock.is_none()
                && shared.helper_path.is_some()
        };
        if !should_run {
            break;
        }
        let Some(ref helper) = shared.helper_path else {
            break;
        };

        let mut child = match Command::new(helper)
            .arg("--frames")
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
        {
            Ok(c) => c,
            Err(err) => {
                if let Ok(mut st) = shared.state.lock() {
                    st.error = Some(format!("failed to start mouse-arena: {err}"));
                    st.fps = 0.0;
                }
                shared.cvar.notify_all();
                sleep_interruptible(&shared, Duration::from_millis(backoff_ms));
                backoff_ms = (backoff_ms * 2).min(4_000);
                continue;
            }
        };

        let Some(stdout) = child.stdout.take() else {
            let _ = child.kill();
            let _ = child.wait();
            continue;
        };
        let stderr = child.stderr.take();
        if let Ok(mut g) = shared.active_child.lock() {
            *g = Some(child);
        }

        let mut reader = BufReader::with_capacity(64 * 1024, stdout);
        let mut last_frame_at: Option<Instant> = None;
        let mut last_decode_at: Option<Instant> = None;
        let mut got_any_frame = false;
        let mut stream_err: Option<String> = None;

        loop {
            if shared.stop.load(Ordering::Relaxed) {
                break;
            }
            let keep_going = shared
                .state
                .lock()
                .map(|st| st.stream_enabled && st.mock.is_none())
                .unwrap_or(false);
            if !keep_going {
                break;
            }

            let header_line = match read_capped_line(&mut reader, MAX_HEADER_LINE_BYTES) {
                Ok(Some(line)) => line,
                Ok(None) => break,
                Err(err) => {
                    stream_err = Some(err);
                    break;
                }
            };
            let header: Value = match serde_json::from_str(&header_line) {
                Ok(v) => v,
                Err(err) => {
                    stream_err = Some(format!("malformed arena frame header: {err}"));
                    break;
                }
            };
            let byte_len = match header.get("bytes").and_then(Value::as_u64) {
                Some(n) if n > 0 && n <= MAX_FRAME_JPEG_BYTES as u64 => n as usize,
                _ => {
                    stream_err = Some("invalid arena frame byte length".into());
                    break;
                }
            };

            let mut jpeg = vec![0u8; byte_len];
            if let Err(err) = reader.read_exact(&mut jpeg) {
                stream_err = Some(format!("arena stream truncated: {err}"));
                break;
            }

            got_any_frame = true;
            backoff_ms = 250;
            let now = Instant::now();
            let dt_fps = last_frame_at
                .map(|prev| {
                    let dt = now.saturating_duration_since(prev).as_secs_f32();
                    if dt > 0.005 {
                        (1.0 / dt).clamp(0.1, 60.0)
                    } else {
                        30.0
                    }
                })
                .unwrap_or(0.0);
            last_frame_at = Some(now);

            let raw_dims = jpeg_dimensions(&jpeg).map(|(w, h)| (w as usize, h as usize));
            let need_decode = last_decode_at.is_none_or(|prev| {
                now.saturating_duration_since(prev) >= DISPLAY_DECODE_MIN_INTERVAL
            });
            let decoded_rgba = if need_decode {
                last_decode_at = Some(now);
                decode_display_frame(&jpeg)
            } else {
                None
            };

            let jpeg_arc = Arc::new(jpeg);
            if let Ok(mut st) = shared.state.lock() {
                if st.mock.is_some() || !st.stream_enabled {
                    break;
                }
                st.latest_seq = st.latest_seq.saturating_add(1);
                let seq = st.latest_seq;
                st.latest_jpeg = Some(jpeg_arc);
                st.latest_raw_dims = raw_dims.or(st.latest_raw_dims);
                st.latest_received_at = Some(now);
                if dt_fps > 0.0 {
                    st.fps = if st.fps <= 0.05 {
                        dt_fps
                    } else {
                        0.8 * st.fps + 0.2 * dt_fps
                    };
                }
                st.error = None;
                if let Some((dw, dh, rgba)) = decoded_rgba {
                    st.display_frame = Some(ArenaDisplayFrame {
                        seq,
                        width: dw,
                        height: dh,
                        rgba,
                        received_at: now,
                    });
                }
            }
            shared.cvar.notify_all();
        }

        // Kill & reap the helper process cleanly.
        shared.reap_active_child();
        let stderr_msg = stderr.and_then(|s| {
            let mut buf = String::new();
            let _ = s.take(512).read_to_string(&mut buf);
            let t = buf.trim();
            (!t.is_empty()).then(|| t.to_owned())
        });

        let still_wanted = !shared.stop.load(Ordering::Relaxed)
            && shared
                .state
                .lock()
                .map(|st| st.stream_enabled && st.mock.is_none())
                .unwrap_or(false);
        if still_wanted {
            let msg = stderr_msg
                .or(stream_err)
                .unwrap_or_else(|| "arena camera stream stopped; reconnecting...".into());
            if let Ok(mut st) = shared.state.lock() {
                st.error = Some(msg);
                st.fps = 0.0;
            }
            shared.cvar.notify_all();
            let wait_ms = if got_any_frame { 500 } else { backoff_ms };
            sleep_interruptible(&shared, Duration::from_millis(wait_ms));
            backoff_ms = (backoff_ms * 2).min(4_000);
        }
    }
}

fn sleep_interruptible(shared: &ArenaShared, dur: Duration) {
    let deadline = Instant::now() + dur;
    let Ok(mut st) = shared.state.lock() else {
        return;
    };
    while !shared.stop.load(Ordering::Relaxed) {
        let Some(rem) = deadline.checked_duration_since(Instant::now()) else {
            break;
        };
        if !st.stream_enabled || st.mock.is_some() {
            break;
        }
        let Ok((next, timeout)) = shared.cvar.wait_timeout(st, rem) else {
            break;
        };
        st = next;
        if timeout.timed_out() {
            break;
        }
    }
}

fn read_capped_line<R: BufRead>(
    reader: &mut R,
    max_bytes: usize,
) -> Result<Option<String>, String> {
    let mut buf = Vec::with_capacity(128);
    let mut total = 0usize;
    loop {
        let available = reader
            .fill_buf()
            .map_err(|e| format!("failed reading arena header: {e}"))?;
        if available.is_empty() {
            return if buf.is_empty() {
                Ok(None)
            } else {
                Err("unexpected EOF in arena frame header".into())
            };
        }
        if let Some(pos) = available.iter().position(|&b| b == b'\n') {
            let take = pos + 1;
            if total + take > max_bytes {
                return Err("arena frame header exceeds limit".into());
            }
            buf.extend_from_slice(&available[..pos]);
            reader.consume(take);
            let s = String::from_utf8(buf)
                .map_err(|e| format!("arena frame header is not UTF-8: {e}"))?;
            return Ok(Some(s.trim().to_owned()));
        }
        let n = available.len();
        if total + n > max_bytes {
            return Err("arena frame header exceeds limit".into());
        }
        buf.extend_from_slice(available);
        total += n;
        reader.consume(n);
    }
}

fn decode_display_frame(jpeg: &[u8]) -> Option<(usize, usize, Vec<u8>)> {
    let img = image::load_from_memory_with_format(jpeg, image::ImageFormat::Jpeg).ok()?;
    let resized = if img.width() > DISPLAY_MAX_DIM_PX || img.height() > DISPLAY_MAX_DIM_PX {
        img.resize(
            DISPLAY_MAX_DIM_PX,
            DISPLAY_MAX_DIM_PX,
            image::imageops::FilterType::Triangle,
        )
    } else {
        img
    };
    let rgba = resized.to_rgba8();
    Some((
        rgba.width() as usize,
        rgba.height() as usize,
        rgba.into_raw(),
    ))
}

fn jpeg_dimensions(bytes: &[u8]) -> Option<(u32, u32)> {
    if bytes.len() < 4 || bytes[0] != 0xFF || bytes[1] != 0xD8 {
        return None;
    }
    let mut i = 2usize;
    while i + 9 < bytes.len() {
        if bytes[i] != 0xFF {
            i += 1;
            continue;
        }
        while i < bytes.len() && bytes[i] == 0xFF {
            i += 1;
        }
        if i >= bytes.len() {
            break;
        }
        let marker = bytes[i];
        i += 1;
        if marker == 0xD9 || marker == 0xDA {
            break;
        }
        if i + 2 > bytes.len() {
            break;
        }
        let len = u16::from_be_bytes([bytes[i], bytes[i + 1]]) as usize;
        if len < 2 || i + len > bytes.len() {
            break;
        }
        if matches!(
            marker,
            0xC0 | 0xC1
                | 0xC2
                | 0xC3
                | 0xC5
                | 0xC6
                | 0xC7
                | 0xC9
                | 0xCA
                | 0xCB
                | 0xCD
                | 0xCE
                | 0xCF
        ) && len >= 7
        {
            let h = u16::from_be_bytes([bytes[i + 3], bytes[i + 4]]) as u32;
            let w = u16::from_be_bytes([bytes[i + 5], bytes[i + 6]]) as u32;
            return (w > 0 && h > 0).then_some((w, h));
        }
        i += len;
    }
    None
}

// ---------------------------------------------------------------------------
// Loopback HTTP bridge (`127.0.0.1:<port>`) for `playtime-chat --arena-cam`
// ---------------------------------------------------------------------------

fn spawn_loopback_bridge(shared: Arc<ArenaShared>) -> (Option<String>, Option<JoinHandle<()>>) {
    let listener = match TcpListener::bind("127.0.0.1:0") {
        Ok(l) => l,
        Err(_) => return (None, None),
    };
    let addr = match listener.local_addr() {
        Ok(a) => a,
        Err(_) => return (None, None),
    };
    let _ = listener.set_nonblocking(true);
    let url = format!("http://{addr}");
    let handle = thread::Builder::new()
        .name("mouse-arena-bridge".into())
        .spawn(move || {
            while !shared.stop.load(Ordering::Relaxed) {
                match listener.accept() {
                    Ok((stream, _)) => {
                        let prev = shared.active_clients.fetch_add(1, Ordering::SeqCst);
                        if prev >= MAX_BRIDGE_CLIENTS {
                            shared.active_clients.fetch_sub(1, Ordering::SeqCst);
                            let _ = write_json_response(
                                &mut { stream },
                                "503 Service Unavailable",
                                &json!({"error": "too many concurrent arena camera requests"}),
                            );
                            continue;
                        }
                        let s = Arc::clone(&shared);
                        let _ = thread::Builder::new()
                            .name("mouse-arena-bridge-req".into())
                            .spawn(move || {
                                struct Guard(Arc<ArenaShared>);
                                impl Drop for Guard {
                                    fn drop(&mut self) {
                                        self.0.active_clients.fetch_sub(1, Ordering::SeqCst);
                                    }
                                }
                                let _guard = Guard(Arc::clone(&s));
                                handle_bridge_client(stream, &s);
                            });
                    }
                    Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                        thread::sleep(Duration::from_millis(25));
                    }
                    Err(_) => {
                        thread::sleep(Duration::from_millis(50));
                    }
                }
            }
        })
        .ok();
    (Some(url), handle)
}

fn handle_bridge_client(mut stream: TcpStream, shared: &ArenaShared) {
    let _ = stream.set_nonblocking(false);
    let _ = stream.set_read_timeout(Some(BRIDGE_IO_TIMEOUT));
    let _ = stream.set_write_timeout(Some(BRIDGE_IO_TIMEOUT));

    let mut buf = [0u8; 2048];
    let mut filled = 0usize;
    while filled < buf.len() {
        match stream.read(&mut buf[filled..]) {
            Ok(0) => break,
            Ok(n) => {
                filled += n;
                if buf[..filled].windows(2).any(|w| w == b"\r\n") || buf[..filled].contains(&b'\n')
                {
                    break;
                }
            }
            Err(_) => return,
        }
    }
    if filled == 0 {
        return;
    }
    let req_line = String::from_utf8_lossy(&buf[..filled])
        .lines()
        .next()
        .unwrap_or("")
        .to_owned();
    let mut parts = req_line.split_whitespace();
    let method = parts.next().unwrap_or("");
    let target = parts.next().unwrap_or("");
    if method != "GET" {
        let _ = write_json_response(
            &mut stream,
            "405 Method Not Allowed",
            &json!({"error": "only GET is supported"}),
        );
        return;
    }

    let (path, query) = target.split_once('?').unwrap_or((target, ""));
    match path {
        "/status" => {
            let body = match shared.state.lock() {
                Ok(st) => {
                    let dims = st.mock.as_ref().map(|m| m.raw_dims).or(st.latest_raw_dims);
                    json!({
                        "available": shared.is_available_locked(&st),
                        "enabled": st.allow_agent_view,
                        "streaming": st.stream_enabled,
                        "mocked": st.mock.is_some(),
                        "frame_seq": st.mock.as_ref().map(|m| m.display.seq).unwrap_or(st.latest_seq),
                        "width": dims.map(|d| d.0),
                        "height": dims.map(|d| d.1),
                    })
                }
                Err(_) => json!({"available": false, "enabled": false}),
            };
            let _ = write_json_response(&mut stream, "200 OK", &body);
        }
        "/arena.jpg" => {
            let want_fresh = query
                .split('&')
                .any(|kv| kv == "fresh=1" || kv == "fresh=true");
            match fetch_bridge_jpeg(shared, want_fresh) {
                Ok(jpeg) => {
                    let header = format!(
                        "HTTP/1.1 200 OK\r\nContent-Type: image/jpeg\r\nContent-Length: {}\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n",
                        jpeg.len()
                    );
                    let _ = stream.write_all(header.as_bytes());
                    let _ = stream.write_all(&jpeg);
                    let _ = stream.flush();
                }
                Err((status, msg)) => {
                    let _ = write_json_response(&mut stream, status, &json!({"error": msg}));
                }
            }
        }
        _ => {
            let _ = write_json_response(
                &mut stream,
                "404 Not Found",
                &json!({"error": "unknown endpoint"}),
            );
        }
    }
}

fn fetch_bridge_jpeg(
    shared: &ArenaShared,
    want_fresh: bool,
) -> Result<Arc<Vec<u8>>, (&'static str, String)> {
    let need_oneshot_helper: Option<PathBuf>;
    {
        let mut st = shared.state.lock().map_err(|_| {
            (
                "503 Service Unavailable",
                "arena state lock poisoned".into(),
            )
        })?;
        if !st.allow_agent_view {
            return Err((
                "403 Forbidden",
                "Arena camera disabled by desktop toggle; use onboard look and sensors.".into(),
            ));
        }
        if let Some(ref mock) = st.mock {
            return Ok(Arc::clone(&mock.jpeg));
        }
        let Some(ref helper) = shared.helper_path else {
            return Err((
                "503 Service Unavailable",
                "mouse-arena helper not installed on host".into(),
            ));
        };
        if st.stream_enabled {
            let start_seq = st.latest_seq;
            if want_fresh || st.latest_jpeg.is_none() {
                let deadline = Instant::now() + FRESH_FRAME_WAIT_TIMEOUT;
                while !shared.stop.load(Ordering::Relaxed)
                    && st.stream_enabled
                    && st.allow_agent_view
                    && st.mock.is_none()
                    && st.latest_seq <= start_seq
                {
                    let Some(rem) = deadline.checked_duration_since(Instant::now()) else {
                        break;
                    };
                    let Ok((next, timeout)) = shared.cvar.wait_timeout(st, rem) else {
                        return Err(("503 Service Unavailable", "arena wait interrupted".into()));
                    };
                    st = next;
                    if timeout.timed_out() {
                        break;
                    }
                }
                if !st.allow_agent_view {
                    return Err((
                        "403 Forbidden",
                        "Arena camera disabled by desktop toggle.".into(),
                    ));
                }
                if let Some(ref mock) = st.mock {
                    return Ok(Arc::clone(&mock.jpeg));
                }
            }
            if st.latest_seq > start_seq
                && let Some(ref jpeg) = st.latest_jpeg
            {
                return Ok(Arc::clone(jpeg));
            }
            if let (Some(jpeg), Some(at)) = (&st.latest_jpeg, st.latest_received_at)
                && at.elapsed() <= STALE_FALLBACK_MAX_AGE
            {
                return Ok(Arc::clone(jpeg));
            }
            let detail = st
                .error
                .clone()
                .unwrap_or_else(|| "arena camera stream timed out waiting for frame".into());
            return Err(("503 Service Unavailable", detail));
        }
        need_oneshot_helper = Some(helper.clone());
    }

    // Stream is paused, but Mouse access is allowed: take a single on-demand snapshot.
    let helper = need_oneshot_helper.ok_or((
        "503 Service Unavailable",
        "arena camera helper unavailable".into(),
    ))?;
    let bytes =
        run_oneshot_snap(&helper, &shared.stop).map_err(|msg| ("503 Service Unavailable", msg))?;
    Ok(Arc::new(bytes))
}

fn run_oneshot_snap(helper: &Path, stop: &AtomicBool) -> Result<Vec<u8>, String> {
    let seq = SNAP_SEQ.fetch_add(1, Ordering::Relaxed);
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let priv_dir = std::env::temp_dir().join(format!(
        "mouse-desktop-arena-snap-{}-{seq}-{nanos}",
        std::process::id()
    ));
    fs::create_dir_all(&priv_dir)
        .map_err(|e| format!("failed creating private arena snap dir: {e}"))?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let _ = fs::set_permissions(&priv_dir, fs::Permissions::from_mode(0o700));
    }
    let tmp_path = priv_dir.join("snap.jpg");
    struct TempDirGuard(PathBuf);
    impl Drop for TempDirGuard {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }
    let _guard = TempDirGuard(priv_dir);

    let mut child = Command::new(helper)
        .arg("--snap")
        .arg(&tmp_path)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| format!("failed to spawn {}: {e}", helper.display()))?;

    let deadline = Instant::now() + SNAP_TIMEOUT;
    loop {
        if stop.load(Ordering::Relaxed) {
            let _ = child.kill();
            let _ = child.wait();
            return Err("arena snapshot cancelled".into());
        }
        match child.try_wait() {
            Ok(Some(status)) => {
                if !status.success() {
                    let mut stderr = String::new();
                    if let Some(s) = child.stderr.take() {
                        let _ = s.take(512).read_to_string(&mut stderr);
                    }
                    let msg = stderr.trim();
                    return Err(if msg.is_empty() {
                        format!("mouse-arena --snap exited with {status}")
                    } else {
                        msg.to_owned()
                    });
                }
                break;
            }
            Ok(None) => {
                if Instant::now() >= deadline {
                    let _ = child.kill();
                    let _ = child.wait();
                    return Err("mouse-arena --snap timed out".into());
                }
                thread::sleep(Duration::from_millis(25));
            }
            Err(err) => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(format!("mouse-arena --snap failed: {err}"));
            }
        }
    }

    let meta = fs::metadata(&tmp_path)
        .map_err(|e| format!("mouse-arena --snap did not write snapshot: {e}"))?;
    if meta.len() == 0 || meta.len() > MAX_FRAME_JPEG_BYTES as u64 {
        return Err("arena snapshot size out of bounds".into());
    }
    fs::read(&tmp_path).map_err(|e| format!("failed to read arena snapshot: {e}"))
}

fn write_json_response(stream: &mut TcpStream, status: &str, body: &Value) -> std::io::Result<()> {
    let payload = serde_json::to_string(body).unwrap_or_else(|_| "{}".into());
    let resp = format!(
        "HTTP/1.1 {status}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n{payload}",
        payload.len()
    );
    stream.write_all(resp.as_bytes())?;
    stream.flush()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn http_get(base: &str, path: &str) -> (u16, Vec<u8>) {
        let addr = base.trim_start_matches("http://");
        let mut s = TcpStream::connect(addr).unwrap();
        s.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let req = format!("GET {path} HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n");
        s.write_all(req.as_bytes()).unwrap();
        let mut raw = Vec::new();
        s.read_to_end(&mut raw).unwrap();
        let split = raw
            .windows(4)
            .position(|w| w == b"\r\n\r\n")
            .expect("HTTP response header separator");
        let header = String::from_utf8_lossy(&raw[..split]);
        let code: u16 = header
            .lines()
            .next()
            .unwrap()
            .split_whitespace()
            .nth(1)
            .unwrap()
            .parse()
            .unwrap();
        (code, raw[split + 4..].to_vec())
    }

    #[test]
    fn mock_frame_and_permission_gating_work_over_loopback_bridge() {
        let ctrl = ArenaCameraController::new(ArenaCameraConfig {
            bin_override: Some(PathBuf::from("/nonexistent/mouse-arena")),
            autostart: false,
        });
        let base = ctrl.bridge_url().expect("loopback bridge URL").to_owned();
        let st = ctrl.status();
        assert!(!st.available);
        assert!(!st.stream_enabled);
        assert!(!st.allow_agent_view);

        // Inject synthetic mock frame and verify /status + /arena.jpg gating.
        let mocked = ctrl.set_mock_frame_rgb(320, 180, [40, 80, 120]).unwrap();
        assert!(mocked.available);
        assert!(mocked.mocked);
        assert_eq!(mocked.width, Some(320));
        assert_eq!(mocked.height, Some(180));
        let frame = ctrl.take_newer_display_frame(0).expect("display frame");
        assert_eq!((frame.width, frame.height), (320, 180));

        // Disabled -> 403 and enabled=false in /status.
        let (code, body) = http_get(&base, "/status");
        assert_eq!(code, 200);
        let sv: Value = serde_json::from_slice(&body).unwrap();
        assert_eq!(sv["available"], json!(true));
        assert_eq!(sv["enabled"], json!(false));

        let (code, _) = http_get(&base, "/arena.jpg?fresh=1");
        assert_eq!(code, 403);

        // Enable -> /status enabled=true and /arena.jpg returns valid JPEG.
        ctrl.set_allow_agent_view(true);
        let (code, body) = http_get(&base, "/status");
        assert_eq!(code, 200);
        let sv: Value = serde_json::from_slice(&body).unwrap();
        assert_eq!(sv["enabled"], json!(true));

        let (code, jpg) = http_get(&base, "/arena.jpg?fresh=1");
        assert_eq!(code, 200);
        assert_eq!(jpeg_dimensions(&jpg), Some((320, 180)));

        // Clearing mock returns to unavailable.
        let cleared = ctrl.clear_mock_frame();
        assert!(!cleared.available);
        assert!(!cleared.mocked);
        let (code, _) = http_get(&base, "/arena.jpg?fresh=1");
        assert_eq!(code, 503);
    }

    #[cfg(unix)]
    #[test]
    fn framed_stream_and_paused_oneshot_snap_work_with_fake_helper() {
        use std::os::unix::fs::PermissionsExt;

        let dir = std::env::temp_dir().join(format!(
            "mouse-arena-cam-test-{}-{}",
            std::process::id(),
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        fs::create_dir_all(&dir).unwrap();
        let fixture_jpg = dir.join("frame.jpg");
        let mut jpg_bytes = Vec::new();
        {
            let img = image::RgbImage::from_pixel(160, 90, image::Rgb([12, 180, 90]));
            let mut enc = image::codecs::jpeg::JpegEncoder::new_with_quality(&mut jpg_bytes, 85);
            enc.encode(img.as_raw(), 160, 90, image::ExtendedColorType::Rgb8)
                .unwrap();
        }
        fs::write(&fixture_jpg, &jpg_bytes).unwrap();

        let helper = dir.join("fake-mouse-arena");
        let script = format!(
            r#"#!/usr/bin/python3
import json, shutil, sys, time
jpg = open({jpg:?}, "rb").read()
if len(sys.argv) >= 3 and sys.argv[1] == "--snap":
    shutil.copyfile({jpg:?}, sys.argv[2])
    sys.exit(0)
if len(sys.argv) >= 2 and sys.argv[1] == "--frames":
    hdr = (json.dumps({{"bytes": len(jpg), "received_ns": 1}}) + "\n").encode("ascii")
    while True:
        sys.stdout.buffer.write(hdr)
        sys.stdout.buffer.write(jpg)
        sys.stdout.buffer.flush()
        time.sleep(0.05)
"#,
            jpg = fixture_jpg.display().to_string()
        );
        fs::write(&helper, script).unwrap();
        let mut perms = fs::metadata(&helper).unwrap().permissions();
        perms.set_mode(0o755);
        fs::set_permissions(&helper, perms).unwrap();

        let ctrl = ArenaCameraController::new(ArenaCameraConfig {
            bin_override: Some(helper),
            autostart: true,
        });
        let base = ctrl.bridge_url().unwrap().to_owned();
        assert!(ctrl.status().available);
        assert!(ctrl.status().stream_enabled);
        assert!(ctrl.status().allow_agent_view);

        // Wait up to 2 s for streamed display frame.
        let deadline = Instant::now() + Duration::from_secs(2);
        let mut got_display = None;
        while Instant::now() < deadline {
            if let Some(f) = ctrl.take_newer_display_frame(0) {
                got_display = Some(f);
                break;
            }
            thread::sleep(Duration::from_millis(25));
        }
        let disp = got_display.expect("expected streamed display frame");
        assert_eq!((disp.width, disp.height), (160, 90));

        // Fresh JPEG served straight from live stream.
        let (code, body) = http_get(&base, "/arena.jpg?fresh=1");
        assert_eq!(code, 200);
        assert_eq!(jpeg_dimensions(&body), Some((160, 90)));

        // Pausing stream kills child, but /arena.jpg still succeeds via one-shot --snap fallback.
        ctrl.set_stream_enabled(false);
        thread::sleep(Duration::from_millis(60));
        let (code, body) = http_get(&base, "/arena.jpg?fresh=1");
        assert_eq!(code, 200);
        assert_eq!(jpeg_dimensions(&body), Some((160, 90)));

        drop(ctrl);
        let _ = fs::remove_dir_all(&dir);
    }
}
