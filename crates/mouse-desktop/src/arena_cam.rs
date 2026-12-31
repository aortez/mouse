//! Integrated overhead arena camera (`mouse-arena`) live stream, display decoder,
//! runtime mock hook, and loopback HTTP bridge for `playtime-chat` (`look_arena`).
//!
//! Spawns the host's local `mouse-arena --frames` helper (no RTSP credentials or
//! GStreamer bindings inside `mouse-desktop`) and shares the latest validated JPEG
//! frame over an ephemeral `127.0.0.1:<port>` loopback endpoint so Mouse Chat can
//! inspect the arena without opening a competing RTSP stream.

use std::fs::{self, File};
use std::io::{BufRead, BufReader, Cursor, Read, Write};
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
const MAX_DECODE_DIM_PX: u32 = 8192;
const MAX_DECODE_ALLOC_BYTES: u64 = 128 * 1024 * 1024;
const MAX_STDERR_DIAG_BYTES: usize = 4096;
const MAX_BRIDGE_CLIENTS: usize = 4;
const BRIDGE_IO_TIMEOUT: Duration = Duration::from_secs(5);
const FRESH_FRAME_WAIT_TIMEOUT: Duration = Duration::from_secs(3);
const STALE_FALLBACK_MAX_AGE: Duration = Duration::from_secs(2);
const LIVE_DISPLAY_STALE_AGE: Duration = Duration::from_secs(3);
const STREAM_STALL_TIMEOUT: Duration = Duration::from_secs(12);
const DISPLAY_DECODE_MIN_INTERVAL: Duration = Duration::from_millis(80);
const DISPLAY_MAX_DIM_PX: u32 = 1280;
const SNAP_TIMEOUT: Duration = Duration::from_secs(10);

static SNAP_SEQ: AtomicU64 = AtomicU64::new(1);

#[cfg(unix)]
unsafe extern "C" {
    fn kill(pid: i32, sig: i32) -> i32;
}

#[cfg(unix)]
fn kill_process_group_force(pgid: i32) {
    if pgid > 0 {
        // SIGKILL = 9 on Linux/macOS/POSIX; negative pid signals the entire process group.
        unsafe {
            let _ = kill(-pgid, 9);
        }
    }
}

/// Decoded RGBA frame ready for upload to an `egui` texture.
#[derive(Clone)]
pub struct ArenaDisplayFrame {
    pub display_gen: u64,
    pub width: usize,
    pub height: usize,
    pub rgba: Vec<u8>,
    pub received_at: Instant,
}

/// Incremental texture update returned to the UI thread on each frame.
pub enum ArenaTextureUpdate {
    Unchanged,
    Clear,
    Frame(ArenaDisplayFrame),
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
    pub stale: bool,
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
    seq: u64,
}

struct ArenaState {
    stream_enabled: bool,
    allow_agent_view: bool,
    mock: Option<MockArenaFrame>,
    /// Strictly monotonic counter incremented ONLY when a new validated live JPEG arrives.
    live_seq: u64,
    /// Strictly monotonic epoch incremented on pause, error, mock transition, or reconnect.
    stream_epoch: u64,
    /// Strictly monotonic counter for UI display texture changes/invalidations.
    display_gen: u64,
    latest_jpeg: Option<Arc<Vec<u8>>>,
    latest_raw_dims: Option<(usize, usize)>,
    latest_received_at: Option<Instant>,
    display_frame: Option<ArenaDisplayFrame>,
    fps: f32,
    error: Option<String>,
    bridge_error: Option<String>,
}

/// Decoded and encoded synthetic mock arena frame ready to install on the UI thread.
pub struct PreparedMockArenaFrame {
    jpeg: Vec<u8>,
    display_width: usize,
    display_height: usize,
    display_rgba: Vec<u8>,
    raw_dims: (usize, usize),
}

struct PendingDisplayDecode {
    stream_epoch: u64,
    live_seq: u64,
    jpeg: Arc<Vec<u8>>,
    received_at: Instant,
}

/// Latest-frame-wins mailbox decouples raw JPEG arrival/bridge freshness from UI display decode.
struct DisplayDecodeMailbox {
    pending: Mutex<Option<PendingDisplayDecode>>,
    cvar: Condvar,
    closed: AtomicBool,
}

impl DisplayDecodeMailbox {
    fn new() -> Self {
        Self {
            pending: Mutex::new(None),
            cvar: Condvar::new(),
            closed: AtomicBool::new(false),
        }
    }

    fn post(&self, stream_epoch: u64, live_seq: u64, jpeg: Arc<Vec<u8>>, received_at: Instant) {
        if let Ok(mut g) = self.pending.lock() {
            *g = Some(PendingDisplayDecode {
                stream_epoch,
                live_seq,
                jpeg,
                received_at,
            });
            self.cvar.notify_one();
        }
    }

    fn clear(&self) {
        if let Ok(mut g) = self.pending.lock() {
            *g = None;
        }
    }

    fn close(&self) {
        self.closed.store(true, Ordering::SeqCst);
        if let Ok(mut g) = self.pending.lock() {
            *g = None;
        }
        self.cvar.notify_all();
    }

    fn take_blocking(&self) -> Option<PendingDisplayDecode> {
        let mut g = self.pending.lock().ok()?;
        loop {
            if self.closed.load(Ordering::Relaxed) {
                return None;
            }
            if let Some(item) = g.take() {
                return Some(item);
            }
            g = self.cvar.wait(g).ok()?;
        }
    }
}

struct ArenaShared {
    helper_path: Option<PathBuf>,
    stop: AtomicBool,
    /// Incremented on every `allow_agent_view` toggle so any in-flight snapshot started
    /// before a revocation (even across off->on) is cancelled and rejected immediately.
    permission_gen: AtomicU64,
    active_stream_pgid: Mutex<Option<i32>>,
    active_child: Mutex<Option<Child>>,
    active_snap_pgids: Mutex<Vec<i32>>,
    active_clients: AtomicUsize,
    bridge_workers: Mutex<Vec<JoinHandle<()>>>,
    decode_mailbox: DisplayDecodeMailbox,
    state: Mutex<ArenaState>,
    cvar: Condvar,
}

impl ArenaShared {
    fn is_available_locked(&self, st: &ArenaState) -> bool {
        st.mock.is_some() || self.helper_path.is_some()
    }

    fn kill_active_stream_child(&self) {
        #[cfg(unix)]
        if let Ok(g) = self.active_stream_pgid.lock()
            && let Some(pgid) = *g
        {
            kill_process_group_force(pgid);
        }
        if let Ok(mut guard) = self.active_child.lock()
            && let Some(child) = guard.as_mut()
        {
            let _ = child.kill();
        }
    }

    fn kill_all_snap_children(&self) {
        #[cfg(unix)]
        if let Ok(g) = self.active_snap_pgids.lock() {
            for &pgid in g.iter() {
                kill_process_group_force(pgid);
            }
        }
    }

    fn reap_active_stream_child(&self) {
        #[cfg(unix)]
        let pgid = self
            .active_stream_pgid
            .lock()
            .ok()
            .and_then(|mut g| g.take());
        #[cfg(unix)]
        if let Some(p) = pgid {
            kill_process_group_force(p);
        }
        let taken = self.active_child.lock().ok().and_then(|mut g| g.take());
        if let Some(mut child) = taken {
            let _ = child.kill();
            let _ = child.wait();
        }
    }

    fn register_snap_pgid(&self, pgid: Option<i32>) {
        if let Some(p) = pgid
            && let Ok(mut g) = self.active_snap_pgids.lock()
        {
            g.push(p);
        }
    }

    fn unregister_snap_pgid(&self, pgid: Option<i32>) {
        if let Some(p) = pgid
            && let Ok(mut g) = self.active_snap_pgids.lock()
            && let Some(pos) = g.iter().position(|&x| x == p)
        {
            g.swap_remove(pos);
        }
    }

    fn prune_finished_bridge_workers(&self) {
        let finished: Vec<JoinHandle<()>> = {
            let Ok(mut g) = self.bridge_workers.lock() else {
                return;
            };
            let mut done = Vec::new();
            let mut i = 0;
            while i < g.len() {
                if g[i].is_finished() {
                    done.push(g.swap_remove(i));
                } else {
                    i += 1;
                }
            }
            done
        };
        for h in finished {
            let _ = h.join();
        }
    }

    fn join_all_bridge_workers(&self) {
        let handles: Vec<JoinHandle<()>> = self
            .bridge_workers
            .lock()
            .map(|mut g| std::mem::take(&mut *g))
            .unwrap_or_default();
        for h in handles {
            let _ = h.join();
        }
    }

    fn invalidate_live_frames_locked(st: &mut ArenaState) {
        st.latest_jpeg = None;
        st.latest_received_at = None;
        st.display_frame = None;
        st.fps = 0.0;
        st.stream_epoch = st.stream_epoch.saturating_add(1);
        st.display_gen = st.display_gen.saturating_add(1);
    }
}

/// Owns the background `mouse-arena --frames` stream worker, display decoder, and loopback HTTP bridge.
pub struct ArenaCameraController {
    shared: Arc<ArenaShared>,
    bridge_url: Option<String>,
    reader_handle: Option<JoinHandle<()>>,
    decoder_handle: Option<JoinHandle<()>>,
    bridge_handle: Option<JoinHandle<()>>,
}

impl Drop for ArenaCameraController {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::SeqCst);
        self.shared.permission_gen.fetch_add(1, Ordering::SeqCst);
        self.shared.decode_mailbox.close();
        self.shared.kill_active_stream_child();
        self.shared.kill_all_snap_children();
        self.shared.cvar.notify_all();
        if let Some(h) = self.bridge_handle.take() {
            let _ = h.join();
        }
        self.shared.join_all_bridge_workers();
        if let Some(h) = self.reader_handle.take() {
            let _ = h.join();
        }
        if let Some(h) = self.decoder_handle.take() {
            let _ = h.join();
        }
        self.shared.reap_active_stream_child();
    }
}

impl ArenaCameraController {
    pub fn new(config: ArenaCameraConfig) -> Self {
        let helper_path = resolve_mouse_arena_bin(config.bin_override.as_deref());
        let start_on = config.autostart && helper_path.is_some();
        let shared = Arc::new(ArenaShared {
            helper_path,
            stop: AtomicBool::new(false),
            permission_gen: AtomicU64::new(1),
            active_stream_pgid: Mutex::new(None),
            active_child: Mutex::new(None),
            active_snap_pgids: Mutex::new(Vec::new()),
            active_clients: AtomicUsize::new(0),
            bridge_workers: Mutex::new(Vec::new()),
            decode_mailbox: DisplayDecodeMailbox::new(),
            state: Mutex::new(ArenaState {
                stream_enabled: start_on,
                allow_agent_view: start_on,
                mock: None,
                live_seq: 0,
                stream_epoch: 1,
                display_gen: 1,
                latest_jpeg: None,
                latest_raw_dims: None,
                latest_received_at: None,
                display_frame: None,
                fps: 0.0,
                error: None,
                bridge_error: None,
            }),
            cvar: Condvar::new(),
        });

        let (bridge_url, bridge_handle, bridge_err) = spawn_loopback_bridge(Arc::clone(&shared));
        if let Some(err) = bridge_err
            && let Ok(mut st) = shared.state.lock()
        {
            st.bridge_error = Some(err);
        }

        let decoder_shared = Arc::clone(&shared);
        let decoder_handle = thread::Builder::new()
            .name("mouse-arena-decoder".into())
            .spawn(move || arena_display_decode_loop(decoder_shared))
            .ok();

        let reader_shared = Arc::clone(&shared);
        let reader_handle = thread::Builder::new()
            .name("mouse-arena-stream".into())
            .spawn(move || arena_stream_loop(reader_shared))
            .ok();

        Self {
            shared,
            bridge_url,
            reader_handle,
            decoder_handle,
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
                stale: false,
                frame_seq: 0,
                width: None,
                height: None,
                fps: 0.0,
                error: Some("arena state lock poisoned".into()),
                bridge_url: self.bridge_url.clone(),
            };
        };
        let is_mocked = st.mock.is_some();
        let live_stale = !is_mocked
            && st.stream_enabled
            && st
                .latest_received_at
                .is_some_and(|at| at.elapsed() > LIVE_DISPLAY_STALE_AGE);
        let (frame_seq, dims) = if let Some(ref m) = st.mock {
            (m.seq, Some(m.raw_dims))
        } else {
            (st.live_seq, st.latest_raw_dims)
        };
        let fps = if is_mocked || !st.stream_enabled || live_stale {
            0.0
        } else {
            st.fps
        };
        let error = st
            .error
            .clone()
            .or_else(|| {
                live_stale
                    .then(|| "arena camera stream stalled; waiting for fresh frames...".into())
            })
            .or_else(|| st.bridge_error.clone());
        ArenaCameraStatus {
            available: self.shared.is_available_locked(&st),
            helper_path: self.shared.helper_path.clone(),
            stream_enabled: st.stream_enabled,
            allow_agent_view: st.allow_agent_view,
            mocked: is_mocked,
            stale: live_stale,
            frame_seq,
            width: dims.map(|d| d.0),
            height: dims.map(|d| d.1),
            fps,
            error,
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
            "stale": s.stale,
            "frame_seq": s.frame_seq,
            "width": s.width,
            "height": s.height,
            "fps": (s.fps * 10.0).round() / 10.0,
            "error": s.error,
            "bridge_url": s.bridge_url,
        })
    }

    /// Return the incremental display texture update for the UI thread, clearing
    /// stale, paused, errored, or invalidated live frames immediately.
    pub fn poll_display_frame(&self, last_gen: u64) -> ArenaTextureUpdate {
        let Ok(st) = self.shared.state.lock() else {
            return ArenaTextureUpdate::Clear;
        };
        if let Some(ref mock) = st.mock {
            return if mock.display.display_gen != last_gen {
                ArenaTextureUpdate::Frame(mock.display.clone())
            } else {
                ArenaTextureUpdate::Unchanged
            };
        }
        if !st.stream_enabled || st.error.is_some() {
            return ArenaTextureUpdate::Clear;
        }
        let Some(ref frame) = st.display_frame else {
            return ArenaTextureUpdate::Clear;
        };
        if frame.received_at.elapsed() > LIVE_DISPLAY_STALE_AGE {
            return ArenaTextureUpdate::Clear;
        }
        if frame.display_gen != last_gen {
            ArenaTextureUpdate::Frame(frame.clone())
        } else {
            ArenaTextureUpdate::Unchanged
        }
    }

    pub fn set_stream_enabled(&self, enabled: bool) {
        if let Ok(mut st) = self.shared.state.lock() {
            if st.stream_enabled == enabled {
                return;
            }
            st.stream_enabled = enabled;
            st.error = None;
            ArenaShared::invalidate_live_frames_locked(&mut st);
        }
        self.shared.decode_mailbox.clear();
        if !enabled {
            self.shared.kill_active_stream_child();
        }
        self.shared.cvar.notify_all();
    }

    pub fn set_allow_agent_view(&self, allow: bool) {
        let mut changed = false;
        if let Ok(mut st) = self.shared.state.lock()
            && st.allow_agent_view != allow
        {
            st.allow_agent_view = allow;
            changed = true;
        }
        if changed {
            self.shared.permission_gen.fetch_add(1, Ordering::SeqCst);
            if !allow {
                self.shared.kill_all_snap_children();
            }
            self.shared.cvar.notify_all();
        }
    }

    /// Inject a deterministic synthetic arena frame (for automated functional tests and offline previews).
    pub fn set_mock_frame_rgb(
        &self,
        width: u32,
        height: u32,
        rgb: [u8; 3],
    ) -> Result<ArenaCameraStatus, String> {
        let prepared = prepare_mock_frame_rgb(width, height, rgb)?;
        self.apply_prepared_mock_frame(prepared)
    }

    /// Load a regular image file with strict byte and decoded-image resource limits as a mock frame.
    pub fn set_mock_frame_file(&self, path: &Path) -> Result<ArenaCameraStatus, String> {
        let prepared = prepare_mock_frame_file(path)?;
        self.apply_prepared_mock_frame(prepared)
    }

    /// Inject raw JPEG/PNG image bytes as the synthetic arena frame.
    pub fn set_mock_jpeg(&self, raw: Vec<u8>) -> Result<ArenaCameraStatus, String> {
        let prepared = prepare_mock_jpeg(raw)?;
        self.apply_prepared_mock_frame(prepared)
    }

    /// Install a previously prepared synthetic arena frame quickly on the UI thread.
    pub fn apply_prepared_mock_frame(
        &self,
        prepared: PreparedMockArenaFrame,
    ) -> Result<ArenaCameraStatus, String> {
        {
            let mut st = self
                .shared
                .state
                .lock()
                .map_err(|_| "arena state lock poisoned".to_owned())?;
            ArenaShared::invalidate_live_frames_locked(&mut st);
            let next_mock_seq = st.mock.as_ref().map_or(1, |m| m.seq.saturating_add(1));
            let dgen = st.display_gen;
            st.mock = Some(MockArenaFrame {
                jpeg: Arc::new(prepared.jpeg),
                display: ArenaDisplayFrame {
                    display_gen: dgen,
                    width: prepared.display_width,
                    height: prepared.display_height,
                    rgba: prepared.display_rgba,
                    received_at: Instant::now(),
                },
                raw_dims: prepared.raw_dims,
                seq: next_mock_seq,
            });
            st.error = None;
        }
        self.shared.decode_mailbox.clear();
        self.shared.kill_active_stream_child();
        self.shared.cvar.notify_all();
        Ok(self.status())
    }

    /// Clear any active mock frame. Idempotent when no mock is active so it never
    /// perturbs live-frame sequencing or freshness checks.
    pub fn clear_mock_frame(&self) -> ArenaCameraStatus {
        let mut cleared = false;
        if let Ok(mut st) = self.shared.state.lock()
            && st.mock.is_some()
        {
            st.mock = None;
            ArenaShared::invalidate_live_frames_locked(&mut st);
            cleared = true;
        }
        if cleared {
            self.shared.decode_mailbox.clear();
            self.shared.cvar.notify_all();
        }
        self.status()
    }
}

/// Prepare a synthetic solid+target RGB mock frame off the UI thread.
pub fn prepare_mock_frame_rgb(
    width: u32,
    height: u32,
    rgb: [u8; 3],
) -> Result<PreparedMockArenaFrame, String> {
    if !(16..=1920).contains(&width) || !(16..=1080).contains(&height) {
        return Err("mock arena width must be 16..=1920 and height 16..=1080".into());
    }
    let mut img = image::RgbImage::from_pixel(width, height, image::Rgb(rgb));
    // Draw a distinct centered blue LiDAR-cap target marker so automated visual checks can verify orientation.
    let cx = (width / 2) as i32;
    let cy = (height / 2) as i32;
    let r = (width.min(height) / 10).max(4) as i32;
    for y in (cy - r).max(0)..=(cy + r).min(height as i32 - 1) {
        for x in (cx - r).max(0)..=(cx + r).min(width as i32 - 1) {
            let dx = x - cx;
            let dy = y - cy;
            if dx * dx + dy * dy <= r * r {
                img.put_pixel(x as u32, y as u32, image::Rgb([48, 132, 244]));
            }
        }
    }
    let mut jpeg = Vec::with_capacity(32 * 1024);
    let mut enc = image::codecs::jpeg::JpegEncoder::new_with_quality(&mut jpeg, 88);
    enc.encode(img.as_raw(), width, height, image::ExtendedColorType::Rgb8)
        .map_err(|e| format!("failed to encode mock arena JPEG: {e}"))?;
    let dyn_img = image::DynamicImage::ImageRgb8(img);
    let display_img = if width > DISPLAY_MAX_DIM_PX || height > DISPLAY_MAX_DIM_PX {
        dyn_img.resize(
            DISPLAY_MAX_DIM_PX,
            DISPLAY_MAX_DIM_PX,
            image::imageops::FilterType::Triangle,
        )
    } else {
        dyn_img
    };
    let rgba = display_img.to_rgba8();
    Ok(PreparedMockArenaFrame {
        jpeg,
        display_width: rgba.width() as usize,
        display_height: rgba.height() as usize,
        display_rgba: rgba.into_raw(),
        raw_dims: (width as usize, height as usize),
    })
}

/// Read, validate, decode, and prepare a regular image file as a mock arena frame off the UI thread.
pub fn prepare_mock_frame_file(path: &Path) -> Result<PreparedMockArenaFrame, String> {
    let meta = fs::metadata(path).map_err(|e| {
        format!(
            "failed inspecting mock arena image '{}': {e}",
            path.display()
        )
    })?;
    if !meta.is_file() {
        return Err(format!(
            "mock arena image '{}' must be a regular file",
            path.display()
        ));
    }
    if meta.len() == 0 || meta.len() > MAX_FRAME_JPEG_BYTES as u64 {
        return Err(format!(
            "mock arena image '{}' size out of bounds",
            path.display()
        ));
    }
    let file = File::open(path)
        .map_err(|e| format!("failed opening mock arena image '{}': {e}", path.display()))?;
    let mut bytes = Vec::with_capacity((meta.len() as usize).min(256 * 1024));
    file.take((MAX_FRAME_JPEG_BYTES + 1) as u64)
        .read_to_end(&mut bytes)
        .map_err(|e| format!("failed reading mock arena image '{}': {e}", path.display()))?;
    if bytes.is_empty() || bytes.len() > MAX_FRAME_JPEG_BYTES {
        return Err(format!(
            "mock arena image '{}' exceeds 16 MiB limit",
            path.display()
        ));
    }
    prepare_mock_jpeg(bytes)
}

/// Validate, decode, and prepare raw JPEG/PNG image bytes as a mock arena frame.
pub fn prepare_mock_jpeg(raw: Vec<u8>) -> Result<PreparedMockArenaFrame, String> {
    if raw.is_empty() || raw.len() > MAX_FRAME_JPEG_BYTES {
        return Err("mock arena frame size out of bounds".into());
    }
    let decoded = decode_image_bounded(&raw)?;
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
    Ok(PreparedMockArenaFrame {
        jpeg,
        display_width: rgba.width() as usize,
        display_height: rgba.height() as usize,
        display_rgba: rgba.into_raw(),
        raw_dims,
    })
}

fn decode_image_bounded(raw: &[u8]) -> Result<image::DynamicImage, String> {
    let mut reader = image::ImageReader::new(Cursor::new(raw))
        .with_guessed_format()
        .map_err(|e| format!("failed reading arena image format: {e}"))?;
    let mut limits = image::Limits::default();
    limits.max_image_width = Some(MAX_DECODE_DIM_PX);
    limits.max_image_height = Some(MAX_DECODE_DIM_PX);
    limits.max_alloc = Some(MAX_DECODE_ALLOC_BYTES);
    reader.limits(limits);
    let img = reader
        .decode()
        .map_err(|e| format!("invalid arena image: {e}"))?;
    if img.width() == 0 || img.height() == 0 {
        return Err("arena image has zero dimensions".into());
    }
    Ok(img)
}

fn validate_jpeg_payload(raw: &[u8]) -> Result<(usize, usize), String> {
    if raw.len() < 4 || raw[0] != 0xFF || raw[1] != 0xD8 {
        return Err("arena payload is not a valid JPEG (missing SOI)".into());
    }
    // Check EOI marker (allowing small trailing zero padding if any) and SOF dimensions.
    let trimmed_end = raw.iter().rposition(|&b| b != 0).map_or(0, |idx| idx + 1);
    if trimmed_end < 4 || raw[trimmed_end - 2] != 0xFF || raw[trimmed_end - 1] != 0xD9 {
        return Err("arena JPEG is truncated (missing EOI)".into());
    }
    let Some((w, h)) = jpeg_dimensions(raw) else {
        return Err("arena JPEG missing valid frame dimensions".into());
    };
    if w == 0 || h == 0 || w > MAX_DECODE_DIM_PX || h > MAX_DECODE_DIM_PX {
        return Err(format!("arena JPEG dimensions out of bounds ({w}x{h})"));
    }
    Ok((w as usize, h as usize))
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

fn spawn_stderr_drainer(stderr: Option<std::process::ChildStderr>) -> Option<JoinHandle<String>> {
    let mut pipe = stderr?;
    thread::Builder::new()
        .name("mouse-arena-stderr".into())
        .spawn(move || {
            let mut captured = Vec::with_capacity(512);
            let mut scratch = [0u8; 2048];
            loop {
                match pipe.read(&mut scratch) {
                    Ok(0) | Err(_) => break,
                    Ok(n) => {
                        if captured.len() < MAX_STDERR_DIAG_BYTES {
                            let take = (MAX_STDERR_DIAG_BYTES - captured.len()).min(n);
                            captured.extend_from_slice(&scratch[..take]);
                        }
                    }
                }
            }
            String::from_utf8_lossy(&captured).trim().to_owned()
        })
        .ok()
}

fn arena_display_decode_loop(shared: Arc<ArenaShared>) {
    let mut last_decode_at: Option<Instant> = None;
    while let Some(PendingDisplayDecode {
        stream_epoch,
        live_seq,
        jpeg,
        received_at,
    }) = shared.decode_mailbox.take_blocking()
    {
        if shared.stop.load(Ordering::Relaxed) {
            break;
        }
        if let Some(prev) = last_decode_at {
            let elapsed = prev.elapsed();
            if elapsed < DISPLAY_DECODE_MIN_INTERVAL {
                thread::sleep(DISPLAY_DECODE_MIN_INTERVAL - elapsed);
            }
        }
        last_decode_at = Some(Instant::now());
        match decode_display_frame(&jpeg) {
            Ok((dw, dh, rgba)) => {
                if let Ok(mut st) = shared.state.lock()
                    && st.stream_enabled
                    && st.mock.is_none()
                    && st.stream_epoch == stream_epoch
                {
                    st.display_gen = st.display_gen.saturating_add(1);
                    let dgen = st.display_gen;
                    st.display_frame = Some(ArenaDisplayFrame {
                        display_gen: dgen,
                        width: dw,
                        height: dh,
                        rgba,
                        received_at,
                    });
                }
            }
            Err(err) => {
                if let Ok(mut st) = shared.state.lock()
                    && st.stream_enabled
                    && st.mock.is_none()
                    && st.stream_epoch == stream_epoch
                    && st.live_seq == live_seq
                {
                    st.error = Some(err);
                    ArenaShared::invalidate_live_frames_locked(&mut st);
                }
                shared.cvar.notify_all();
            }
        }
    }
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

        let mut cmd = Command::new(helper);
        cmd.arg("--frames")
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        #[cfg(unix)]
        {
            use std::os::unix::process::CommandExt;
            cmd.process_group(0);
        }

        let mut child = match cmd.spawn() {
            Ok(c) => c,
            Err(err) => {
                if let Ok(mut st) = shared.state.lock() {
                    st.error = Some(format!("failed to start mouse-arena: {err}"));
                    ArenaShared::invalidate_live_frames_locked(&mut st);
                }
                shared.cvar.notify_all();
                sleep_interruptible(&shared, Duration::from_millis(backoff_ms));
                backoff_ms = (backoff_ms * 2).min(4_000);
                continue;
            }
        };

        let pgid = i32::try_from(child.id()).ok();
        let Some(stdout) = child.stdout.take() else {
            #[cfg(unix)]
            if let Some(p) = pgid {
                kill_process_group_force(p);
            }
            let _ = child.kill();
            let _ = child.wait();
            continue;
        };
        let stderr_handle = spawn_stderr_drainer(child.stderr.take());
        if let Ok(mut g) = shared.active_stream_pgid.lock() {
            *g = pgid;
        }
        if let Ok(mut g) = shared.active_child.lock() {
            *g = Some(child);
        }

        // Watchdog thread kills the helper's process group if the stream stalls without progress
        // so blocked pipe reads recover automatically and never hang indefinitely.
        let watchdog_done = Arc::new(AtomicBool::new(false));
        let last_activity_ms = Arc::new(AtomicU64::new(0));
        let session_start = Instant::now();
        let wd_done = Arc::clone(&watchdog_done);
        let wd_act = Arc::clone(&last_activity_ms);
        let wd_shared = Arc::clone(&shared);
        let watchdog_handle = thread::Builder::new()
            .name("mouse-arena-watchdog".into())
            .spawn(move || {
                while !wd_done.load(Ordering::Relaxed) && !wd_shared.stop.load(Ordering::Relaxed) {
                    thread::sleep(Duration::from_millis(50));
                    if wd_done.load(Ordering::Relaxed) || wd_shared.stop.load(Ordering::Relaxed) {
                        break;
                    }
                    let elapsed_ms = session_start.elapsed().as_millis() as u64;
                    let last_ms = wd_act.load(Ordering::Relaxed);
                    if elapsed_ms.saturating_sub(last_ms) >= STREAM_STALL_TIMEOUT.as_millis() as u64
                    {
                        wd_shared.kill_active_stream_child();
                        break;
                    }
                }
            })
            .ok();

        let mut reader = BufReader::with_capacity(64 * 1024, stdout);
        let mut last_frame_at: Option<Instant> = None;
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

            let raw_dims = match validate_jpeg_payload(&jpeg) {
                Ok(dims) => dims,
                Err(err) => {
                    if let Ok(mut st) = shared.state.lock() {
                        st.error = Some(err);
                        ArenaShared::invalidate_live_frames_locked(&mut st);
                    }
                    shared.decode_mailbox.clear();
                    shared.cvar.notify_all();
                    continue;
                }
            };

            got_any_frame = true;
            backoff_ms = 250;
            last_activity_ms.store(
                session_start.elapsed().as_millis() as u64,
                Ordering::Relaxed,
            );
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

            let jpeg_arc = Arc::new(jpeg);
            let (published_epoch, published_seq) = {
                let Ok(mut st) = shared.state.lock() else {
                    break;
                };
                if st.mock.is_some() || !st.stream_enabled {
                    break;
                }
                st.live_seq = st.live_seq.saturating_add(1);
                let seq = st.live_seq;
                let epoch = st.stream_epoch;
                st.latest_jpeg = Some(Arc::clone(&jpeg_arc));
                st.latest_raw_dims = Some(raw_dims);
                st.latest_received_at = Some(now);
                if dt_fps > 0.0 {
                    st.fps = if st.fps <= 0.05 {
                        dt_fps
                    } else {
                        0.8 * st.fps + 0.2 * dt_fps
                    };
                }
                st.error = None;
                (epoch, seq)
            };
            // Wake fresh=1 bridge callers immediately before display resizing runs.
            shared.cvar.notify_all();
            shared
                .decode_mailbox
                .post(published_epoch, published_seq, jpeg_arc, now);
        }

        watchdog_done.store(true, Ordering::SeqCst);
        shared.reap_active_stream_child();
        drop(reader);
        if let Some(h) = watchdog_handle {
            let _ = h.join();
        }
        let stderr_msg = stderr_handle
            .and_then(|h| h.join().ok())
            .filter(|s| !s.is_empty());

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
                ArenaShared::invalidate_live_frames_locked(&mut st);
            }
            shared.decode_mailbox.clear();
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

fn decode_display_frame(jpeg: &[u8]) -> Result<(usize, usize, Vec<u8>), String> {
    let img = decode_image_bounded(jpeg)?;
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
    Ok((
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

fn spawn_loopback_bridge(
    shared: Arc<ArenaShared>,
) -> (Option<String>, Option<JoinHandle<()>>, Option<String>) {
    let listener = match TcpListener::bind("127.0.0.1:0") {
        Ok(l) => l,
        Err(err) => {
            return (
                None,
                None,
                Some(format!("failed to bind arena loopback bridge: {err}")),
            );
        }
    };
    let addr = match listener.local_addr() {
        Ok(a) => a,
        Err(err) => {
            return (
                None,
                None,
                Some(format!("failed to read arena bridge address: {err}")),
            );
        }
    };
    if let Err(err) = listener.set_nonblocking(true) {
        return (
            None,
            None,
            Some(format!("failed configuring arena bridge socket: {err}")),
        );
    }
    let url = format!("http://{addr}");
    match thread::Builder::new()
        .name("mouse-arena-bridge".into())
        .spawn(move || {
            while !shared.stop.load(Ordering::Relaxed) {
                shared.prune_finished_bridge_workers();
                match listener.accept() {
                    Ok((stream, _)) => {
                        let prev = shared.active_clients.fetch_add(1, Ordering::SeqCst);
                        if prev >= MAX_BRIDGE_CLIENTS {
                            shared.active_clients.fetch_sub(1, Ordering::SeqCst);
                            let mut s = stream;
                            let _ = write_json_response(
                                &mut s,
                                "503 Service Unavailable",
                                &json!({"error": "too many concurrent arena camera requests"}),
                            );
                            continue;
                        }
                        let s = Arc::clone(&shared);
                        match thread::Builder::new()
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
                            }) {
                            Ok(handle) => {
                                if let Ok(mut g) = shared.bridge_workers.lock() {
                                    g.push(handle);
                                }
                            }
                            Err(_) => {
                                shared.active_clients.fetch_sub(1, Ordering::SeqCst);
                            }
                        }
                    }
                    Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                        thread::sleep(Duration::from_millis(25));
                    }
                    Err(_) => {
                        thread::sleep(Duration::from_millis(50));
                    }
                }
            }
        }) {
        Ok(handle) => (Some(url), Some(handle), None),
        Err(err) => (
            None,
            None,
            Some(format!("failed to spawn arena bridge thread: {err}")),
        ),
    }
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
                        "frame_seq": st.mock.as_ref().map(|m| m.seq).unwrap_or(st.live_seq),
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
    let req_started = Instant::now();
    let req_perm_gen: u64;
    let need_oneshot_helper: PathBuf;

    {
        let mut st = shared.state.lock().map_err(|_| {
            (
                "503 Service Unavailable",
                "arena state lock poisoned".into(),
            )
        })?;
        req_perm_gen = shared.permission_gen.load(Ordering::SeqCst);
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
            let start_live_seq = st.live_seq;
            if want_fresh || st.latest_jpeg.is_none() {
                let deadline = Instant::now() + FRESH_FRAME_WAIT_TIMEOUT;
                while !shared.stop.load(Ordering::Relaxed)
                    && st.stream_enabled
                    && st.allow_agent_view
                    && shared.permission_gen.load(Ordering::SeqCst) == req_perm_gen
                    && st.mock.is_none()
                    && !(st.live_seq > start_live_seq
                        && st.latest_received_at.is_some_and(|at| at >= req_started))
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
                if !st.allow_agent_view
                    || shared.permission_gen.load(Ordering::SeqCst) != req_perm_gen
                {
                    return Err((
                        "403 Forbidden",
                        "Arena camera disabled by desktop toggle.".into(),
                    ));
                }
                if let Some(ref mock) = st.mock {
                    return Ok(Arc::clone(&mock.jpeg));
                }
            }
            if st.stream_enabled {
                if st.live_seq > start_live_seq
                    && st.latest_received_at.is_some_and(|at| at >= req_started)
                    && let Some(ref jpeg) = st.latest_jpeg
                {
                    return Ok(Arc::clone(jpeg));
                }
                if !want_fresh
                    && let (Some(jpeg), Some(at)) = (&st.latest_jpeg, st.latest_received_at)
                    && at.elapsed() <= STALE_FALLBACK_MAX_AGE
                {
                    return Ok(Arc::clone(jpeg));
                }
                let detail = st.error.clone().unwrap_or_else(|| {
                    "arena camera stream timed out waiting for fresh frame".into()
                });
                return Err(("503 Service Unavailable", detail));
            }
            // Stream was paused while waiting: fall through to one-shot snapshot ONLY if still allowed.
        }
        need_oneshot_helper = helper.clone();
    }

    // Stream is paused, but Mouse access is allowed: take a single on-demand snapshot
    // strictly bound to `req_perm_gen` so revoking Allow Mouse cancels & rejects immediately.
    let bytes = run_oneshot_snap(&need_oneshot_helper, shared, req_perm_gen)?;

    // Final permission generation verification right before returning bytes.
    let st = shared.state.lock().map_err(|_| {
        (
            "503 Service Unavailable",
            "arena state lock poisoned".into(),
        )
    })?;
    if !st.allow_agent_view || shared.permission_gen.load(Ordering::SeqCst) != req_perm_gen {
        return Err((
            "403 Forbidden",
            "Arena camera disabled by desktop toggle.".into(),
        ));
    }
    Ok(Arc::new(bytes))
}

fn run_oneshot_snap(
    helper: &Path,
    shared: &ArenaShared,
    req_perm_gen: u64,
) -> Result<Vec<u8>, (&'static str, String)> {
    let seq = SNAP_SEQ.fetch_add(1, Ordering::Relaxed);
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let priv_dir = std::env::temp_dir().join(format!(
        "mouse-desktop-arena-snap-{}-{seq}-{nanos}",
        std::process::id()
    ));
    fs::create_dir_all(&priv_dir).map_err(|e| {
        (
            "503 Service Unavailable",
            format!("failed creating private arena snap dir: {e}"),
        )
    })?;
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

    let mut cmd = Command::new(helper);
    cmd.arg("--snap")
        .arg(&tmp_path)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::piped());
    #[cfg(unix)]
    {
        use std::os::unix::process::CommandExt;
        cmd.process_group(0);
    }

    let mut child = cmd.spawn().map_err(|e| {
        (
            "503 Service Unavailable",
            format!("failed to spawn {}: {e}", helper.display()),
        )
    })?;
    let pgid = i32::try_from(child.id()).ok();
    shared.register_snap_pgid(pgid);
    let stderr_handle = spawn_stderr_drainer(child.stderr.take());

    let kill_and_reap = |child: &mut Child| {
        #[cfg(unix)]
        if let Some(p) = pgid {
            kill_process_group_force(p);
        }
        let _ = child.kill();
        let _ = child.wait();
    };

    let deadline = Instant::now() + SNAP_TIMEOUT;
    let status = loop {
        if shared.stop.load(Ordering::Relaxed) {
            kill_and_reap(&mut child);
            shared.unregister_snap_pgid(pgid);
            if let Some(h) = stderr_handle {
                let _ = h.join();
            }
            return Err(("503 Service Unavailable", "arena snapshot cancelled".into()));
        }
        if shared.permission_gen.load(Ordering::SeqCst) != req_perm_gen {
            kill_and_reap(&mut child);
            shared.unregister_snap_pgid(pgid);
            if let Some(h) = stderr_handle {
                let _ = h.join();
            }
            return Err((
                "403 Forbidden",
                "Arena camera disabled by desktop toggle.".into(),
            ));
        }
        match child.try_wait() {
            Ok(Some(st)) => break st,
            Ok(None) => {
                if Instant::now() >= deadline {
                    kill_and_reap(&mut child);
                    shared.unregister_snap_pgid(pgid);
                    if let Some(h) = stderr_handle {
                        let _ = h.join();
                    }
                    return Err((
                        "503 Service Unavailable",
                        "mouse-arena --snap timed out".into(),
                    ));
                }
                thread::sleep(Duration::from_millis(20));
            }
            Err(err) => {
                kill_and_reap(&mut child);
                shared.unregister_snap_pgid(pgid);
                if let Some(h) = stderr_handle {
                    let _ = h.join();
                }
                return Err((
                    "503 Service Unavailable",
                    format!("mouse-arena --snap failed: {err}"),
                ));
            }
        }
    };

    // Ensure no background descendant in the snapshot process group lingers after main exit.
    #[cfg(unix)]
    if let Some(p) = pgid {
        kill_process_group_force(p);
    }
    shared.unregister_snap_pgid(pgid);
    let stderr_msg = stderr_handle
        .and_then(|h| h.join().ok())
        .filter(|s| !s.is_empty());

    if !status.success() {
        let msg = stderr_msg.unwrap_or_else(|| format!("mouse-arena --snap exited with {status}"));
        return Err(("503 Service Unavailable", msg));
    }

    if shared.permission_gen.load(Ordering::SeqCst) != req_perm_gen {
        return Err((
            "403 Forbidden",
            "Arena camera disabled by desktop toggle.".into(),
        ));
    }

    let meta = fs::metadata(&tmp_path).map_err(|e| {
        (
            "503 Service Unavailable",
            format!("mouse-arena --snap did not write snapshot: {e}"),
        )
    })?;
    if !meta.is_file() || meta.len() == 0 || meta.len() > MAX_FRAME_JPEG_BYTES as u64 {
        return Err((
            "503 Service Unavailable",
            "arena snapshot size out of bounds".into(),
        ));
    }
    let file = File::open(&tmp_path).map_err(|e| {
        (
            "503 Service Unavailable",
            format!("failed to open arena snapshot: {e}"),
        )
    })?;
    let mut bytes = Vec::with_capacity((meta.len() as usize).min(256 * 1024));
    file.take((MAX_FRAME_JPEG_BYTES + 1) as u64)
        .read_to_end(&mut bytes)
        .map_err(|e| {
            (
                "503 Service Unavailable",
                format!("failed to read arena snapshot: {e}"),
            )
        })?;
    if bytes.is_empty() || bytes.len() > MAX_FRAME_JPEG_BYTES {
        return Err((
            "503 Service Unavailable",
            "arena snapshot size out of bounds".into(),
        ));
    }
    validate_jpeg_payload(&bytes).map_err(|e| ("503 Service Unavailable", e))?;
    decode_image_bounded(&bytes).map_err(|e| ("503 Service Unavailable", e))?;
    Ok(bytes)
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
        s.set_read_timeout(Some(Duration::from_secs(6))).unwrap();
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

    fn sample_jpeg(w: u32, h: u32, rgb: [u8; 3]) -> Vec<u8> {
        let mut out = Vec::new();
        let img = image::RgbImage::from_pixel(w, h, image::Rgb(rgb));
        let mut enc = image::codecs::jpeg::JpegEncoder::new_with_quality(&mut out, 85);
        enc.encode(img.as_raw(), w, h, image::ExtendedColorType::Rgb8)
            .unwrap();
        out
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

        // Clearing an absent mock must be idempotent and never bump live_seq.
        let before = ctrl.status();
        let after = ctrl.clear_mock_frame();
        assert_eq!(before.frame_seq, after.frame_seq);

        // Inject synthetic mock frame and verify /status + /arena.jpg gating.
        let mocked = ctrl.set_mock_frame_rgb(320, 180, [40, 80, 120]).unwrap();
        assert!(mocked.available);
        assert!(mocked.mocked);
        assert_eq!(mocked.width, Some(320));
        assert_eq!(mocked.height, Some(180));
        let ArenaTextureUpdate::Frame(frame) = ctrl.poll_display_frame(0) else {
            panic!("expected Frame update");
        };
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

        // Clearing mock returns Clear for display and 503 for bridge.
        let cleared = ctrl.clear_mock_frame();
        assert!(!cleared.available);
        assert!(!cleared.mocked);
        assert!(matches!(
            ctrl.poll_display_frame(frame.display_gen),
            ArenaTextureUpdate::Clear
        ));
        let (code, _) = http_get(&base, "/arena.jpg?fresh=1");
        assert_eq!(code, 503);
    }

    #[cfg(unix)]
    #[test]
    fn framed_stream_paused_snap_revocation_invalid_jpeg_and_descendant_teardown() {
        use std::os::unix::fs::PermissionsExt;

        let dir = std::env::temp_dir().join(format!(
            "ma-test-{}-{}",
            std::process::id(),
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        fs::create_dir_all(&dir).unwrap();
        let fixture_jpg = dir.join("frame.jpg");
        fs::write(&fixture_jpg, sample_jpeg(160, 90, [12, 180, 90])).unwrap();

        // 1. Streaming helper writing noisy stderr + valid frames + paused --snap fallback.
        let helper = dir.join("fake-mouse-arena");
        let script = format!(
            r#"#!/usr/bin/python3
import json, shutil, sys, time
jpg = open({jpg:?}, "rb").read()
if len(sys.argv) >= 3 and sys.argv[1] == "--snap":
    shutil.copyfile({jpg:?}, sys.argv[2])
    sys.exit(0)
if len(sys.argv) >= 2 and sys.argv[1] == "--frames":
    # N1: Write >200 KiB to stderr before first frame; concurrent drainer must prevent deadlock.
    sys.stderr.write("diag\n" * 50000)
    sys.stderr.flush()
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

        // Wait up to 3 s for streamed display frame despite heavy stderr output.
        let deadline = Instant::now() + Duration::from_secs(3);
        let mut got_display = None;
        while Instant::now() < deadline {
            if let ArenaTextureUpdate::Frame(f) = ctrl.poll_display_frame(0) {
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

        // Pausing clears display texture immediately (B4) and falls back to one-shot --snap.
        ctrl.set_stream_enabled(false);
        assert!(matches!(
            ctrl.poll_display_frame(disp.display_gen),
            ArenaTextureUpdate::Clear
        ));
        let (code, body) = http_get(&base, "/arena.jpg?fresh=1");
        assert_eq!(code, 200);
        assert_eq!(jpeg_dimensions(&body), Some((160, 90)));
        drop(ctrl);

        // 2. B1: Revoking Allow Mouse mid-flight (even off->on) cancels delayed --snap with 403.
        let started_flag = dir.join("snap_started");
        let slow_helper = dir.join("slow-snap-arena");
        let slow_script = format!(
            r#"#!/usr/bin/python3
import shutil, sys, time
if len(sys.argv) >= 3 and sys.argv[1] == "--snap":
    open({started:?}, "w").write("1")
    time.sleep(0.55)
    shutil.copyfile({jpg:?}, sys.argv[2])
    sys.exit(0)
"#,
            started = started_flag.display().to_string(),
            jpg = fixture_jpg.display().to_string()
        );
        fs::write(&slow_helper, slow_script).unwrap();
        let mut sperms = fs::metadata(&slow_helper).unwrap().permissions();
        sperms.set_mode(0o755);
        fs::set_permissions(&slow_helper, sperms).unwrap();

        let ctrl_b1 = ArenaCameraController::new(ArenaCameraConfig {
            bin_override: Some(slow_helper),
            autostart: false,
        });
        ctrl_b1.set_allow_agent_view(true);
        let base_b1 = ctrl_b1.bridge_url().unwrap().to_owned();
        let base_req = base_b1.clone();
        let req_thread = thread::spawn(move || http_get(&base_req, "/arena.jpg?fresh=1"));
        let wait_start = Instant::now() + Duration::from_secs(2);
        while !started_flag.exists() && Instant::now() < wait_start {
            thread::sleep(Duration::from_millis(10));
        }
        assert!(started_flag.exists(), "delayed snap helper did not start");
        // Flip OFF then immediately ON: the in-flight capture from the old generation MUST be rejected!
        ctrl_b1.set_allow_agent_view(false);
        ctrl_b1.set_allow_agent_view(true);
        let (code, _) = req_thread.join().unwrap();
        assert_eq!(
            code, 403,
            "B1: in-flight snapshot across permission revocation must return 403"
        );
        drop(ctrl_b1);

        // 3. N2 + B5: Invalid JPEG payload must NOT advance live_seq or return 200; and a stream
        //    helper spawning a long-sleeping descendant inheriting pipes must drop promptly (< 500 ms).
        let bad_helper = dir.join("bad-desc-arena");
        let bad_script = r#"#!/bin/sh
if [ "$1" = "--frames" ]; then
    (sleep 5) &
    printf '{"bytes":5}\nwrong'
    sleep 5
fi
"#;
        fs::write(&bad_helper, bad_script).unwrap();
        let mut bperms = fs::metadata(&bad_helper).unwrap().permissions();
        bperms.set_mode(0o755);
        fs::set_permissions(&bad_helper, bperms).unwrap();

        let ctrl_n2 = ArenaCameraController::new(ArenaCameraConfig {
            bin_override: Some(bad_helper),
            autostart: true,
        });
        let wait_err = Instant::now() + Duration::from_secs(2);
        while ctrl_n2.status().error.is_none() && Instant::now() < wait_err {
            thread::sleep(Duration::from_millis(20));
        }
        let st_n2 = ctrl_n2.status();
        assert_eq!(
            st_n2.frame_seq, 0,
            "N2: invalid JPEG bytes must not advance frame_seq"
        );
        assert!(st_n2.error.is_some(), "N2: invalid JPEG must surface error");
        let drop_t0 = Instant::now();
        drop(ctrl_n2);
        assert!(
            drop_t0.elapsed() < Duration::from_millis(800),
            "B5: drop must kill descendant holding inherited pipes promptly (took {:?})",
            drop_t0.elapsed()
        );

        // 4. B5: Dropping the controller while a delayed --snap is in flight cancels the helper
        //    and joins its bridge worker before Drop returns (leaving no completed snapshot file).
        let snap_marker = dir.join("snap_drop_started");
        let snap_done_marker = dir.join("snap_drop_completed");
        let drop_helper = dir.join("drop-snap-arena");
        let drop_script = format!(
            r#"#!/usr/bin/python3
import shutil, sys, time
if len(sys.argv) >= 3 and sys.argv[1] == "--snap":
    open({started:?}, "w").write("1")
    time.sleep(0.4)
    shutil.copyfile({jpg:?}, sys.argv[2])
    open({done:?}, "w").write("1")
    sys.exit(0)
"#,
            started = snap_marker.display().to_string(),
            done = snap_done_marker.display().to_string(),
            jpg = fixture_jpg.display().to_string()
        );
        fs::write(&drop_helper, drop_script).unwrap();
        let mut dperms = fs::metadata(&drop_helper).unwrap().permissions();
        dperms.set_mode(0o755);
        fs::set_permissions(&drop_helper, dperms).unwrap();

        let ctrl_b5 = ArenaCameraController::new(ArenaCameraConfig {
            bin_override: Some(drop_helper),
            autostart: false,
        });
        ctrl_b5.set_allow_agent_view(true);
        let base_b5 = ctrl_b5.bridge_url().unwrap().to_owned();
        let req_b5 = thread::spawn(move || http_get(&base_b5, "/arena.jpg?fresh=1"));
        let wait_b5 = Instant::now() + Duration::from_secs(2);
        while !snap_marker.exists() && Instant::now() < wait_b5 {
            thread::sleep(Duration::from_millis(10));
        }
        assert!(snap_marker.exists(), "drop snap helper did not start");
        drop(ctrl_b5);
        let (code_b5, _) = req_b5.join().unwrap();
        assert_eq!(
            code_b5, 503,
            "B5: in-flight snap cancelled by drop returns 503"
        );
        thread::sleep(Duration::from_millis(500));
        assert!(
            !snap_done_marker.exists(),
            "B5: killed snapshot helper must not complete after controller Drop"
        );

        // 5. B3: A stalled stream must reject `fresh=1` even if `clear_mock_frame()` is called
        //    while waiting, and pausing during a `fresh=1` wait must not return the old cached JPEG.
        let one_frame_helper = dir.join("one-frame-stall-arena");
        let one_frame_script = format!(
            r#"#!/usr/bin/python3
import json, sys, time
jpg = open({jpg:?}, "rb").read()
if len(sys.argv) >= 3 and sys.argv[1] == "--snap":
    sys.stderr.write("snap unavailable in test\n")
    sys.exit(2)
if len(sys.argv) >= 2 and sys.argv[1] == "--frames":
    hdr = (json.dumps({{"bytes": len(jpg), "received_ns": 1}}) + "\n").encode("ascii")
    sys.stdout.buffer.write(hdr)
    sys.stdout.buffer.write(jpg)
    sys.stdout.buffer.flush()
    time.sleep(10)
"#,
            jpg = fixture_jpg.display().to_string()
        );
        fs::write(&one_frame_helper, one_frame_script).unwrap();
        let mut operms = fs::metadata(&one_frame_helper).unwrap().permissions();
        operms.set_mode(0o755);
        fs::set_permissions(&one_frame_helper, operms).unwrap();

        let ctrl_b3 = ArenaCameraController::new(ArenaCameraConfig {
            bin_override: Some(one_frame_helper),
            autostart: true,
        });
        let base_b3 = ctrl_b3.bridge_url().unwrap().to_owned();
        let wait_one = Instant::now() + Duration::from_secs(2);
        while ctrl_b3.status().frame_seq == 0 && Instant::now() < wait_one {
            thread::sleep(Duration::from_millis(15));
        }
        assert_eq!(ctrl_b3.status().frame_seq, 1);

        // Start fresh=1 wait, call clear_mock_frame() (absent mock -> idempotent), then pause:
        // must NEVER return the old sequence-1 frame!
        let base_b3_req = base_b3.clone();
        let req_b3 = thread::spawn(move || http_get(&base_b3_req, "/arena.jpg?fresh=1"));
        thread::sleep(Duration::from_millis(80));
        let st_cleared = ctrl_b3.clear_mock_frame();
        assert_eq!(
            st_cleared.frame_seq, 1,
            "idempotent clear must not bump frame_seq"
        );
        thread::sleep(Duration::from_millis(80));
        ctrl_b3.set_stream_enabled(false);
        let (code_b3, _) = req_b3.join().unwrap();
        assert_eq!(
            code_b3, 503,
            "B3: clear_mock_frame + pause during fresh=1 wait must not return stale cached frame"
        );
        drop(ctrl_b3);

        let _ = fs::remove_dir_all(&dir);
    }
}
