//! Optional Waveshare RP2040-Touch-LCD-1.69 USB-CDC NDJSON console bridge.
//!
//! Streams live vitals, LiDAR/ToF mini-radar, mood, and Playtime thoughts to the
//! secondary color touch console (~5 Hz + immediate on commands/overrides), and
//! ingests 250 Hz DSP IMU snapshots, bump/lift events, and physical touch controls
//! (`stop`, `unplugged`, `cruise`, `power_off`, `pet`).
//!
//! Serial I/O is completely decoupled from `HubState`: the lock is only held briefly
//! to snapshot telemetry or apply parsed incoming events, never across `open`/`poll`/`read`/`write`.

use super::{
    CameraStream, DaemonConfig, HubState, OledOverride, RoamConfig, SafeShutdownHook, now_unix_s,
};
use crate::{
    StreamEvent,
    host::HostSnapshot,
    log,
    motion::StopReason,
    power::{BatteryLevel, PowerState, TetherState},
};
use mouse_brain::perception::LidarSector;
use mouse_brain::terrain::live::LiveFrontHazard;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::{
    collections::VecDeque,
    fs::{self, File},
    io::{self, Read, Write},
    os::{
        fd::AsRawFd,
        unix::fs::{MetadataExt, OpenOptionsExt},
    },
    path::{Component, Path, PathBuf},
    process::Command,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

const PORTS_DIR: &str = "/dev/serial/by-id";
const CONSOLE_BY_ID_PREFIX: &str = "usb-Mouse_Mouse_Console_1.69_";
const CONSOLE_BY_ID_SUFFIX: &str = "-if00";
const CONSOLE_USB_VID: &str = "2fe3";
const CONSOLE_USB_PID: &str = "0004";
const CONSOLE_USB_MANUFACTURER: &str = "Mouse";
const CONSOLE_USB_PRODUCT: &str = "Mouse Console 1.69";

const MAX_RX_LINE_BYTES: usize = 1024;
const MAX_TX_LINE_BYTES: usize = 510; // Firmware RX framer limit is 512 bytes incl. '\n' + NUL
const MAX_PENDING_CMDS: usize = 24;
const MAX_RECENT_EVENTS: usize = 32;
const TELEMETRY_PERIOD: Duration = Duration::from_millis(200);
const POLL_TIMEOUT_MS: i32 = 25;
const WRITE_STALL_TIMEOUT: Duration = Duration::from_secs(2);
const RECONNECT_BACKOFF: Duration = Duration::from_secs(1);
const DEFAULT_OVERRIDE_TTL_S: f64 = 30.0;
const CONSOLE_SHUTDOWN_DELAY_MS: u64 = 600;

const VALID_MOODS: &[&str] = &[
    "ready",
    "happy",
    "thinking",
    "exploring",
    "alert",
    "drop",
    "charging",
    "low_batt",
    "sleepy",
    "petted",
    "surprised",
];

const VALID_PAGES: &[&str] = &["face", "radar", "controls", "thought", "imu"];

const VALID_VOICES: &[&str] = &[
    "squeak", "happy", "curious", "thinking", "whoa", "alert", "uh_oh", "sleepy", "charging",
    "boot", "error", "tick",
];

const VALID_SONGS: &[&str] = &["arp", "poly", "mod", "stop"];

/// Latest parsed 250 Hz QMI8658 DSP telemetry received from the RP2040 console.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ConsoleImuSample {
    pub mono_ms: u64,
    pub device_ms: u64,
    pub pitch_deg: f64,
    pub roll_deg: f64,
    pub yaw_dps: f64,
    pub vib_rms_mg: u16,
    pub surface: String,
    pub cal_locked: bool,
    pub ax_mg: i16,
    pub ay_mg: i16,
    pub az_mg: i16,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gx_ddps: Option<i16>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gy_ddps: Option<i16>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gz_ddps: Option<i16>,
}

/// Recorded asynchronous console event (`bump`, `lift`, `action`, `page`) exposed via
/// `GET /console`, `GET /status`, and `StreamEvent::Console`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ConsoleEventRecord {
    pub seq: u64,
    pub unix_s: u64,
    pub mono_ms: u64,
    pub device_ms: u64,
    pub kind: String,
    pub detail: Value,
}

#[derive(Clone, Debug)]
pub struct ConsoleOverride {
    pub mood: Option<String>,
    pub pill: Option<String>,
    pub txt: Option<String>,
    pub gaze: Option<[i8; 2]>,
    pub source: String,
    pub expires_at: Option<Instant>,
}

impl ConsoleOverride {
    fn is_expired(&self, now: Instant) -> bool {
        self.expires_at.is_some_and(|exp| now >= exp)
    }
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct ConsoleHttpBody {
    #[serde(default)]
    pub clear: Option<bool>,
    #[serde(default)]
    pub source: Option<String>,
    #[serde(default)]
    pub mood: Option<String>,
    #[serde(default)]
    pub pill: Option<String>,
    #[serde(default)]
    pub txt: Option<String>,
    #[serde(default)]
    pub thought: Option<String>,
    #[serde(default)]
    pub gaze: Option<[i16; 2]>,
    #[serde(default)]
    pub ttl_s: Option<f64>,
    #[serde(default)]
    pub page: Option<String>,
    #[serde(default)]
    pub bl: Option<u8>,
    #[serde(default)]
    pub voice: Option<String>,
    #[serde(default)]
    pub speak: Option<String>,
    #[serde(default)]
    pub chirp: Option<[i32; 6]>,
    #[serde(default)]
    pub song: Option<String>,
    #[serde(default)]
    pub vol: Option<u8>,
    #[serde(default)]
    pub beep: Option<[u32; 2]>,
    #[serde(default)]
    pub ping: Option<bool>,
    #[serde(default)]
    pub diag: Option<bool>,
}

/// Persistent console bridge state held inside `HubState` when `--console` is configured.
pub struct ConsoleState {
    pub device_spec: String,
    pub resolved_path: Option<String>,
    pub connected: bool,
    pub fw: Option<String>,
    pub page: String,
    pub backlight_pct: u8,
    pub imu_ok: bool,
    pub imu_addr: Option<u8>,
    pub audio_cpu_pct10: u16,
    pub last_imu: Option<ConsoleImuSample>,
    pub last_diag: Option<Value>,
    pub last_rx_mono_ms: Option<u64>,
    pub last_tx_mono_ms: Option<u64>,
    pub tx_frames: u64,
    pub rx_frames: u64,
    pub rx_errors: u64,
    pub reconnects: u64,
    pub override_state: Option<ConsoleOverride>,
    pub pending_cmds: VecDeque<String>,
    pub recent_events: VecDeque<ConsoleEventRecord>,
    pub next_event_seq: u64,
    pub dirty: bool,
}

impl ConsoleState {
    pub fn new(device_spec: String) -> Self {
        Self {
            device_spec,
            resolved_path: None,
            connected: false,
            fw: None,
            page: "face".to_owned(),
            backlight_pct: 75,
            imu_ok: false,
            imu_addr: None,
            audio_cpu_pct10: 0,
            last_imu: None,
            last_diag: None,
            last_rx_mono_ms: None,
            last_tx_mono_ms: None,
            tx_frames: 0,
            rx_frames: 0,
            rx_errors: 0,
            reconnects: 0,
            override_state: None,
            pending_cmds: VecDeque::new(),
            recent_events: VecDeque::new(),
            next_event_seq: 1,
            dirty: true,
        }
    }

    pub fn expire_override(&mut self, now: Instant) {
        if self
            .override_state
            .as_ref()
            .is_some_and(|ov| ov.is_expired(now))
        {
            self.override_state = None;
            self.dirty = true;
        }
    }

    pub fn enqueue_cmd(&mut self, line: String) {
        if line.is_empty() || line.len() > MAX_TX_LINE_BYTES + 1 {
            return;
        }
        if self.pending_cmds.len() >= MAX_PENDING_CMDS {
            self.pending_cmds.pop_front();
        }
        self.pending_cmds.push_back(line);
        self.dirty = true;
    }

    fn record_event(
        &mut self,
        mono_ms: u64,
        unix_s: u64,
        device_ms: u64,
        kind: &str,
        detail: Value,
    ) -> ConsoleEventRecord {
        let rec = ConsoleEventRecord {
            seq: self.next_event_seq,
            unix_s,
            mono_ms,
            device_ms,
            kind: kind.to_owned(),
            detail,
        };
        self.next_event_seq = self.next_event_seq.wrapping_add(1);
        if self.recent_events.len() >= MAX_RECENT_EVENTS {
            self.recent_events.pop_front();
        }
        self.recent_events.push_back(rec.clone());
        rec
    }

    pub fn status_json(&mut self, now_ms: u64) -> Value {
        let now = Instant::now();
        self.expire_override(now);
        let imu_json = self.last_imu.as_ref().map(|s| {
            let age_ms = now_ms.saturating_sub(s.mono_ms);
            let mut v = json!(s);
            if let Some(obj) = v.as_object_mut() {
                obj.insert("age_ms".into(), json!(age_ms));
                obj.insert("fresh".into(), json!(age_ms <= 1_500));
            }
            v
        });
        let ov_json = self.override_state.as_ref().map(|ov| {
            let expires_in_s = ov.expires_at.map(|exp| {
                (exp.saturating_duration_since(now).as_secs_f64() * 10.0).round() / 10.0
            });
            json!({
                "mood": ov.mood,
                "pill": ov.pill,
                "txt": ov.txt,
                "gaze": ov.gaze,
                "source": ov.source,
                "expires_in_s": expires_in_s,
            })
        });
        let recent: Vec<&ConsoleEventRecord> = self.recent_events.iter().rev().take(20).collect();
        json!({
            "enabled": true,
            "connected": self.connected,
            "device": self.device_spec,
            "resolved_path": self.resolved_path,
            "fw": self.fw,
            "page": self.page,
            "backlight_pct": self.backlight_pct,
            "imu_ok": self.imu_ok,
            "imu_addr": self.imu_addr,
            "audio_cpu_pct10": self.audio_cpu_pct10,
            "last_rx_age_ms": self.last_rx_mono_ms.map(|m| now_ms.saturating_sub(m)),
            "last_tx_age_ms": self.last_tx_mono_ms.map(|m| now_ms.saturating_sub(m)),
            "tx_frames": self.tx_frames,
            "rx_frames": self.rx_frames,
            "rx_errors": self.rx_errors,
            "reconnects": self.reconnects,
            "imu": imu_json,
            "override": ov_json,
            "diag": self.last_diag,
            "recent_events": recent,
        })
    }

    pub fn apply_http_request(&mut self, req: ConsoleHttpBody, now_ms: u64) -> (u16, Value) {
        let now = Instant::now();
        self.expire_override(now);

        let mut cleared = false;
        if req.clear == Some(true) {
            self.override_state = None;
            self.dirty = true;
            cleared = true;
        }

        // Validate all fields before mutating state so invalid payloads apply atomically.
        let mood = match req.mood.as_deref().map(str::trim).filter(|s| !s.is_empty()) {
            Some(m) => {
                let lower = m.to_ascii_lowercase();
                if !VALID_MOODS.contains(&lower.as_str()) {
                    return (
                        400,
                        json!({"error": format!("mood must be one of: {}", VALID_MOODS.join(", "))}),
                    );
                }
                Some(lower)
            }
            None => None,
        };

        let page = match req.page.as_deref().map(str::trim).filter(|s| !s.is_empty()) {
            Some(p) => {
                let lower = p.to_ascii_lowercase();
                if !VALID_PAGES.contains(&lower.as_str()) {
                    return (
                        400,
                        json!({"error": format!("page must be one of: {}", VALID_PAGES.join(", "))}),
                    );
                }
                Some(lower)
            }
            None => None,
        };

        let voice = match req
            .voice
            .as_deref()
            .map(str::trim)
            .filter(|s| !s.is_empty())
        {
            Some(v) => {
                let lower = v.to_ascii_lowercase();
                if !VALID_VOICES.contains(&lower.as_str()) {
                    return (
                        400,
                        json!({"error": format!("voice must be one of: {}", VALID_VOICES.join(", "))}),
                    );
                }
                Some(lower)
            }
            None => None,
        };

        let song = match req.song.as_deref().map(str::trim).filter(|s| !s.is_empty()) {
            Some(s) => {
                let lower = s.to_ascii_lowercase();
                if !VALID_SONGS.contains(&lower.as_str()) {
                    return (
                        400,
                        json!({"error": format!("song must be one of: {}", VALID_SONGS.join(", "))}),
                    );
                }
                Some(lower)
            }
            None => None,
        };

        if let Some(bl) = req.bl
            && bl > 100
        {
            return (400, json!({"error": "bl must be in 0..=100"}));
        }
        if let Some(vol) = req.vol
            && vol > 100
        {
            return (400, json!({"error": "vol must be in 0..=100"}));
        }
        if let Some(ttl) = req.ttl_s
            && (!ttl.is_finite() || !(0.0..=3600.0).contains(&ttl))
        {
            return (400, json!({"error": "ttl_s must be in 0..=3600"}));
        }
        if let Some([hz, ms]) = req.beep
            && (!(100..=12_000).contains(&hz) || !(10..=2_000).contains(&ms))
        {
            return (
                400,
                json!({"error": "beep must be [hz(100..=12000), ms(10..=2000)]"}),
            );
        }

        let pill = req
            .pill
            .as_deref()
            .map(|s| sanitize_ascii(s, 20))
            .filter(|s| !s.is_empty());
        let txt = req
            .txt
            .as_deref()
            .or(req.thought.as_deref())
            .map(|s| sanitize_ascii(s, 160))
            .filter(|s| !s.is_empty());
        let speak = req
            .speak
            .as_deref()
            .map(|s| sanitize_ascii(s, 95))
            .filter(|s| !s.is_empty());
        let gaze = req
            .gaze
            .map(|[gx, gy]| [gx.clamp(-100, 100) as i8, gy.clamp(-100, 100) as i8]);

        let has_override_fields =
            mood.is_some() || pill.is_some() || txt.is_some() || gaze.is_some();
        if has_override_fields {
            let ttl_s = req.ttl_s.unwrap_or(DEFAULT_OVERRIDE_TTL_S);
            let expires_at = (ttl_s > 0.0).then(|| now + Duration::from_secs_f64(ttl_s));
            let source = req
                .source
                .as_deref()
                .map(|s| sanitize_ascii(s, 24))
                .filter(|s| !s.is_empty())
                .unwrap_or_else(|| "operator".to_owned());
            let mut next = self.override_state.clone().unwrap_or(ConsoleOverride {
                mood: None,
                pill: None,
                txt: None,
                gaze: None,
                source: source.clone(),
                expires_at,
            });
            if mood.is_some() {
                next.mood = mood;
            }
            if pill.is_some() {
                next.pill = pill;
            }
            if txt.is_some() {
                next.txt = txt;
            }
            if gaze.is_some() {
                next.gaze = gaze;
            }
            next.source = source;
            next.expires_at = expires_at;
            self.override_state = Some(next);
            self.dirty = true;
        }

        // Build immediate one-shot command frame for display/audio/diagnostic controls.
        let mut cmd = serde_json::Map::new();
        if let Some(p) = page {
            self.page = p.clone();
            cmd.insert("page".into(), json!(p));
        }
        if let Some(bl) = req.bl {
            self.backlight_pct = bl;
            cmd.insert("bl".into(), json!(bl));
        }
        if let Some(vol) = req.vol {
            cmd.insert("vol".into(), json!(vol));
        }
        if let Some(s) = song {
            cmd.insert("song".into(), json!(s));
        } else if let Some(sp) = speak {
            cmd.insert("speak".into(), json!(sp));
        } else if let Some(v) = voice {
            cmd.insert("voice".into(), json!(v));
        } else if let Some(ch) = req.chirp {
            let clamped = [
                ch[0].clamp(150, 9000),
                ch[1].clamp(150, 9000),
                ch[2].clamp(15, 600),
                ch[3].clamp(5, 50),
                ch[4].clamp(0, 60),
                ch[5].clamp(0, 25),
            ];
            cmd.insert("chirp".into(), json!(clamped));
        } else if let Some(bp) = req.beep {
            cmd.insert("beep".into(), json!(bp));
        }
        if !cmd.is_empty()
            && let Ok(mut s) = serde_json::to_string(&Value::Object(cmd))
        {
            s.push('\n');
            self.enqueue_cmd(s);
        }
        if req.ping == Some(true) {
            self.enqueue_cmd("{\"cmd\":\"ping\"}\n".to_owned());
        }
        if req.diag == Some(true) {
            self.enqueue_cmd("{\"cmd\":\"diag\"}\n".to_owned());
        }

        let mut resp = self.status_json(now_ms);
        if cleared {
            resp["cleared"] = json!(true);
        }
        (200, resp)
    }
}

/// Sanitize text for the console's ASCII bitmap font and single-line NDJSON framing.
fn sanitize_ascii(raw: &str, max_chars: usize) -> String {
    let mut out = String::new();
    let mut prev_space = false;
    for ch in raw.chars() {
        let mapped = match ch {
            '\n' | '\r' | '\t' => ' ',
            c if c.is_ascii() && !c.is_ascii_control() => c,
            _ => continue,
        };
        if mapped == ' ' {
            if out.is_empty() || prev_space {
                continue;
            }
            prev_space = true;
        } else {
            prev_space = false;
        }
        out.push(mapped);
        if out.len() >= max_chars {
            break;
        }
    }
    while out.ends_with(' ') {
        out.pop();
    }
    out
}

fn normalize_device_path(raw: &str) -> Option<PathBuf> {
    let p = Path::new(raw);
    if !p.is_absolute() {
        return None;
    }
    let mut out = PathBuf::new();
    for c in p.components() {
        match c {
            Component::RootDir => out.push("/"),
            Component::Normal(seg) => out.push(seg),
            Component::CurDir => {}
            Component::ParentDir | Component::Prefix(_) => return None,
        }
    }
    Some(out)
}

fn same_device_identity(a: &str, b: &str) -> bool {
    if a == b {
        return true;
    }
    let (Some(na), Some(nb)) = (normalize_device_path(a), normalize_device_path(b)) else {
        return false;
    };
    if na == nb {
        return true;
    }
    match (fs::canonicalize(&na), fs::canonicalize(&nb)) {
        (Ok(ca), Ok(cb)) => ca == cb,
        _ => false,
    }
}

fn is_console_by_id(path: &Path) -> bool {
    path.parent() == Some(Path::new(PORTS_DIR))
        && path.file_name().and_then(|s| s.to_str()).is_some_and(|s| {
            s.starts_with(CONSOLE_BY_ID_PREFIX) && s.ends_with(CONSOLE_BY_ID_SUFFIX)
        })
}

fn is_pty_path(path: &Path) -> bool {
    path.to_str()
        .and_then(|s| s.strip_prefix("/dev/pts/"))
        .is_some_and(|n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()))
}

pub(super) fn validate_config(c: &DaemonConfig) -> io::Result<()> {
    let Some(dev) = c.console_dev.as_deref() else {
        return Ok(());
    };
    if dev == "auto" {
        return Ok(());
    }
    let Some(norm) = normalize_device_path(dev) else {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "expected a dedicated Mouse Console by-id device or auto",
        ));
    };
    let lidar_norm = normalize_device_path(&c.lidar_dev);
    let uart_norm = c.uart_dev.as_deref().and_then(normalize_device_path);
    let allow_pty = is_pty_path(&norm)
        && (c.replay_bytes.is_some()
            || (!c.enable_motion
                && lidar_norm.as_deref().is_some_and(is_pty_path)
                && c.uart_dev
                    .as_deref()
                    .is_none_or(|_| uart_norm.as_deref().is_some_and(is_pty_path))));
    let valid_path = allow_pty || is_console_by_id(&norm);
    let collides = same_device_identity(dev, &c.lidar_dev)
        || c.uart_dev
            .as_deref()
            .is_some_and(|u| same_device_identity(dev, u))
        || c.tof_dev
            .as_deref()
            .is_some_and(|t| same_device_identity(dev, t))
        || c.rear_tof_dev
            .as_deref()
            .is_some_and(|t| same_device_identity(dev, t));
    if !valid_path || collides {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "expected a dedicated Mouse Console by-id device or auto",
        ));
    }
    Ok(())
}

fn resolve_device(spec: &str) -> io::Result<PathBuf> {
    if spec != "auto" {
        return Ok(PathBuf::from(spec));
    }
    let mut ports = fs::read_dir(PORTS_DIR)?
        .filter_map(Result::ok)
        .map(|d| d.path())
        .filter(|p| is_console_by_id(p));
    let path = ports.next().ok_or_else(|| {
        io::Error::new(io::ErrorKind::NotFound, "no Mouse Console 1.69 USB device")
    })?;
    if ports.next().is_some() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "multiple Mouse Console devices present; specify explicit by-id path",
        ));
    }
    Ok(path)
}

#[cfg(target_os = "linux")]
struct ConsolePort {
    file: File,
    old: libc::termios,
    resolved: PathBuf,
    is_pty: bool,
}

#[cfg(target_os = "linux")]
impl ConsolePort {
    fn open(spec: &str) -> io::Result<Self> {
        let resolved = resolve_device(spec)?;
        let is_pty = normalize_device_path(&resolved.to_string_lossy())
            .as_deref()
            .is_some_and(is_pty_path);
        let file = File::options()
            .read(true)
            .write(true)
            .custom_flags(libc::O_NONBLOCK | libc::O_NOCTTY)
            .open(&resolved)?;

        if !is_pty {
            // Verify actual open device identity via sysfs before writing anything.
            let dev = file.metadata()?.rdev();
            let sys = fs::canonicalize(format!(
                "/sys/dev/char/{}:{}/device",
                libc::major(dev),
                libc::minor(dev)
            ))?;
            let usb = sys
                .ancestors()
                .find(|p| p.join("idVendor").is_file())
                .ok_or_else(|| io::Error::other("expected USB serial console"))?;
            let vid = fs::read_to_string(usb.join("idVendor"))?.trim().to_owned();
            let pid = fs::read_to_string(usb.join("idProduct"))?.trim().to_owned();
            let mfg = fs::read_to_string(usb.join("manufacturer"))
                .unwrap_or_default()
                .trim()
                .to_owned();
            let prod = fs::read_to_string(usb.join("product"))
                .unwrap_or_default()
                .trim()
                .to_owned();
            if vid != CONSOLE_USB_VID
                || pid != CONSOLE_USB_PID
                || mfg != CONSOLE_USB_MANUFACTURER
                || prod != CONSOLE_USB_PRODUCT
            {
                return Err(io::Error::other(format!(
                    "unexpected console USB identity ({vid}:{pid} {mfg}/{prod})"
                )));
            }
        }

        let fd = file.as_raw_fd();
        // SAFETY: fd belongs to `file`; tcgetattr initializes `old` on success.
        unsafe {
            let mut old: libc::termios = std::mem::zeroed();
            if libc::flock(fd, libc::LOCK_EX | libc::LOCK_NB) < 0
                || libc::tcgetattr(fd, &mut old) < 0
                || libc::ioctl(fd, libc::TIOCEXCL) < 0
            {
                return Err(io::Error::last_os_error());
            }
            let port = Self {
                file,
                old,
                resolved,
                is_pty,
            };
            let mut raw = old;
            libc::cfmakeraw(&mut raw);
            raw.c_cflag &= !(libc::CSTOPB | libc::CRTSCTS);
            raw.c_cflag |= libc::CREAD | libc::CLOCAL | libc::HUPCL;
            raw.c_cc[libc::VMIN] = 1;
            raw.c_cc[libc::VTIME] = 0;
            if libc::cfsetspeed(&mut raw, libc::B115200) < 0
                || libc::tcsetattr(fd, libc::TCSANOW, &raw) < 0
            {
                return Err(io::Error::last_os_error());
            }
            if !is_pty {
                // Toggle DTR low -> high so the RP2040 firmware clears any stale pre-connect TX
                // queue (preventing replay of old bump/action frames) and emits a fresh boot frame.
                let dtr: libc::c_int = libc::TIOCM_DTR;
                let _ = libc::ioctl(fd, libc::TIOCMBIC, &dtr);
                thread::sleep(Duration::from_millis(90));
                let _ = libc::tcflush(fd, libc::TCIOFLUSH);
                let _ = libc::ioctl(fd, libc::TIOCMBIS, &dtr);
            } else if libc::tcflush(fd, libc::TCIOFLUSH) < 0 {
                return Err(io::Error::last_os_error());
            }
            Ok(port)
        }
    }
}

#[cfg(target_os = "linux")]
impl Drop for ConsolePort {
    fn drop(&mut self) {
        // SAFETY: descriptor remains open and `old` came from this tty.
        unsafe {
            let fd = self.file.as_raw_fd();
            if !self.is_pty {
                let dtr: libc::c_int = libc::TIOCM_DTR;
                let _ = libc::ioctl(fd, libc::TIOCMBIC, &dtr);
            }
            let _ = libc::tcsetattr(fd, libc::TCSANOW, &self.old);
            let _ = libc::tcflush(fd, libc::TCOFLUSH);
            let _ = libc::ioctl(fd, libc::TIOCNXCL);
        }
    }
}

fn map_oled_mood(oled_mood: &str) -> &'static str {
    match oled_mood {
        "happy" => "happy",
        "curious" => "thinking",
        "scurry" => "exploring",
        "sleep" => "sleepy",
        "alert" => "alert",
        _ => "ready",
    }
}

fn octants_from_sectors(sectors: &[LidarSector]) -> Option<[u16; 8]> {
    let mut mins = [u16::MAX; 8];
    let mut any = false;
    for s in sectors {
        if s.masked {
            continue;
        }
        let Some(m) = s.min_m else {
            continue;
        };
        if !m.is_finite() || m <= 0.0 {
            continue;
        }
        let norm = ((s.bearing_deg % 360) + 360) % 360;
        let oct = (((norm + 22) / 45) % 8) as usize;
        let mm = (m * 1000.0).round().clamp(1.0, 6000.0) as u16;
        mins[oct] = mins[oct].min(mm);
        any = true;
    }
    if !any {
        return None;
    }
    for v in &mut mins {
        if *v == u16::MAX {
            *v = 0;
        }
    }
    Some(mins)
}

fn tof_bands_from_hazard(hazard: &LiveFrontHazard) -> [u16; 4] {
    let mut bands = [u16::MAX; 4];
    for pt in &hazard.low_points {
        // body_xy_m = [right_m, forward_m]; map left -> right across 4 bands.
        let right_m = pt.body_xy_m[0];
        let fwd_m = pt.body_xy_m[1];
        let range_mm = (f64::from(right_m).hypot(f64::from(fwd_m)) * 1000.0)
            .round()
            .clamp(1.0, 4000.0) as u16;
        let idx = if right_m < -0.10 {
            0
        } else if right_m < 0.0 {
            1
        } else if right_m < 0.10 {
            2
        } else {
            3
        };
        bands[idx] = bands[idx].min(range_mm);
    }
    for v in &mut bands {
        if *v == u16::MAX {
            *v = 0;
        }
    }
    bands
}

fn extract_oled_thought(ov: &OledOverride) -> Option<String> {
    if let Some(ref s) = ov.speech_text {
        let clean = sanitize_ascii(s, 140);
        if !clean.is_empty() {
            return Some(clean);
        }
    }
    let joined = ov
        .lines
        .iter()
        .skip(if ov.show_header { 1 } else { 0 })
        .map(|l| l.trim())
        .filter(|l| !l.is_empty())
        .collect::<Vec<_>>()
        .join(" ");
    let clean = sanitize_ascii(&joined, 140);
    (!clean.is_empty()).then_some(clean)
}

/// Synthesize a compact, <= 510-byte NDJSON state frame for the RP2040 console.
pub(super) fn build_telemetry_frame(hub: &mut HubState, host: Option<&HostSnapshot>) -> String {
    let now = Instant::now();
    let now_ms = hub.mono_ms();
    let power = hub.power.snapshot();
    let live_front = hub.world.live_front_hazard(now_ms);
    let live_rear = hub.world.live_rear_hazard(now_ms);
    let front_drop = !live_front.drop_points.is_empty();
    let rear_drop = !live_rear.drop_points.is_empty();
    let active_oled = hub
        .oled_override
        .as_ref()
        .filter(|ov| !ov.is_expired(now))
        .cloned();
    let active_console = hub.console.as_mut().and_then(|c| {
        c.expire_override(now);
        c.override_state.clone()
    });

    // Mood & pill priority: safety/shutdown > drop > critical/low battery > override > live activity.
    let (mood, pill) = if hub.operator_shutdown_initiated {
        ("sleepy".to_owned(), "POWER OFF".to_owned())
    } else if front_drop {
        ("drop".to_owned(), "FRONT DROP!".to_owned())
    } else if rear_drop {
        ("drop".to_owned(), "REAR DROP!".to_owned())
    } else if power.level == BatteryLevel::Critical || power.level == BatteryLevel::Low {
        ("low_batt".to_owned(), "LOW BATT".to_owned())
    } else if let Some(ref ov) = active_console
        && ov.mood.is_some()
    {
        let m = ov.mood.clone().unwrap_or_else(|| "ready".to_owned());
        let p = ov.pill.clone().unwrap_or_else(|| m.to_ascii_uppercase());
        (m, p)
    } else if let Some(ref ov) = active_oled
        && let Some(m) = ov.pixel_mood.as_deref().or(ov.mood.as_deref())
    {
        let mapped = map_oled_mood(m).to_owned();
        let p = active_console
            .as_ref()
            .and_then(|c| c.pill.clone())
            .unwrap_or_else(|| mapped.to_ascii_uppercase());
        (mapped, p)
    } else if hub.active_roam.is_some() {
        (
            "exploring".to_owned(),
            active_console
                .as_ref()
                .and_then(|c| c.pill.clone())
                .unwrap_or_else(|| "CRUISING".to_owned()),
        )
    } else if !hub.motion.is_idle() {
        (
            "exploring".to_owned(),
            active_console
                .as_ref()
                .and_then(|c| c.pill.clone())
                .unwrap_or_else(|| "MOVING".to_owned()),
        )
    } else if power.state == PowerState::Charging {
        ("charging".to_owned(), "CHARGING".to_owned())
    } else if hub.standby.is_standby() {
        ("sleepy".to_owned(), "STANDBY".to_owned())
    } else {
        (
            "ready".to_owned(),
            active_console
                .as_ref()
                .and_then(|c| c.pill.clone())
                .unwrap_or_else(|| "READY".to_owned()),
        )
    };

    let mut txt = active_console
        .as_ref()
        .and_then(|c| c.txt.clone())
        .or_else(|| active_oled.as_ref().and_then(extract_oled_thought))
        .or_else(|| {
            hub.chat_history.back().and_then(|entry| {
                entry
                    .answer
                    .as_deref()
                    .or(entry.scene_summary.as_deref())
                    .map(|s| sanitize_ascii(s, 140))
                    .filter(|s| !s.is_empty())
            })
        });

    let mut obj = serde_json::Map::new();
    obj.insert("mood".into(), json!(mood));
    obj.insert("pill".into(), json!(sanitize_ascii(&pill, 20)));

    if power.v_volts > 0.5 && power.v_volts.is_finite() {
        let mv = (power.v_volts * 1000.0).round().clamp(0.0, 30_000.0) as u32;
        let soc = power.soc_pct.round().clamp(0.0, 100.0) as i32;
        obj.insert("batt_mv".into(), json!(mv));
        obj.insert("soc".into(), json!(soc));
    }
    obj.insert("chg".into(), json!(power.state == PowerState::Charging));
    obj.insert(
        "tether".into(),
        json!(power.tether_state == TetherState::Connected),
    );
    if let Some(temp) = host.and_then(|h| h.cpu_temp_c).filter(|t| t.is_finite()) {
        obj.insert(
            "temp_c".into(),
            json!(temp.round().clamp(-40.0, 125.0) as i32),
        );
    }
    if let Some(g) = active_console.as_ref().and_then(|c| c.gaze) {
        obj.insert("gaze".into(), json!(g));
    }
    if live_front.available {
        let f_mm = live_front
            .nearest_low_m
            .map(|m| (f64::from(m) * 1000.0).round().clamp(0.0, 4000.0) as u16)
            .unwrap_or(0);
        obj.insert("f_mm".into(), json!(f_mm));
        obj.insert("f_drop".into(), json!(front_drop));
        obj.insert("ftof".into(), json!(tof_bands_from_hazard(&live_front)));
    }
    if live_rear.available {
        let r_mm = live_rear
            .nearest_low_m
            .map(|m| (f64::from(m) * 1000.0).round().clamp(0.0, 4000.0) as u16)
            .unwrap_or(0);
        obj.insert("r_mm".into(), json!(r_mm));
        obj.insert("r_drop".into(), json!(rear_drop));
        obj.insert("rtof".into(), json!(tof_bands_from_hazard(&live_rear)));
    }
    if let Some(oct) = octants_from_sectors(&hub.world.point().sectors()) {
        obj.insert("oct".into(), json!(oct));
    }

    // Fit `txt` cleanly within firmware's 512-byte RX line buffer.
    if let Some(mut t) = txt.take() {
        loop {
            obj.insert("txt".into(), json!(t));
            if let Ok(line) = serde_json::to_string(&Value::Object(obj.clone()))
                && line.len() <= MAX_TX_LINE_BYTES
            {
                return format!("{line}\n");
            }
            if t.len() <= 16 {
                obj.remove("txt");
                break;
            }
            t.truncate(t.len() - 16);
            while t.ends_with(' ') {
                t.pop();
            }
        }
    }

    let mut line = serde_json::to_string(&Value::Object(obj)).unwrap_or_else(|_| "{}".to_owned());
    line.push('\n');
    line
}

pub(super) enum DeferredConsoleAction {
    None,
    ShutdownHook(SafeShutdownHook, String),
    ShutdownLiveSpawn,
}

fn spawn_console_shutdown(
    action: DeferredConsoleAction,
    hub: &Arc<Mutex<HubState>>,
    camera: &Arc<CameraStream>,
) {
    match action {
        DeferredConsoleAction::None => {}
        DeferredConsoleAction::ShutdownHook(hook, detail) => {
            camera.force_stop();
            if let Err(err) = hook(&detail)
                && let Ok(mut g) = hub.lock()
            {
                g.report_operator_shutdown_failure(&err);
            }
        }
        DeferredConsoleAction::ShutdownLiveSpawn => {
            camera.force_stop();
            let weak_hub = Arc::downgrade(hub);
            thread::spawn(move || {
                thread::sleep(Duration::from_millis(CONSOLE_SHUTDOWN_DELAY_MS));
                let res = match Command::new("sudo")
                    .args(["-n", "systemctl", "poweroff"])
                    .status()
                {
                    Ok(st) if st.success() => Ok(()),
                    Ok(st) => Err(format!("systemctl poweroff exited with status {st}")),
                    Err(err) => Err(format!("failed to invoke systemctl poweroff: {err}")),
                };
                if let Err(err) = res {
                    if let Some(hub_arc) = weak_hub.upgrade() {
                        if let Ok(mut g) = hub_arc.lock() {
                            g.report_operator_shutdown_failure(&err);
                        }
                    } else {
                        log::error("power", &err);
                    }
                }
            });
        }
    }
}

/// Apply one decoded NDJSON line from the RP2040 console into `HubState`.
/// Returns an optional deferred shutdown action so subprocess spawning never runs under `hub.lock()`.
pub(super) fn handle_incoming_line(hub: &mut HubState, line: &str) -> DeferredConsoleAction {
    let trimmed = line.trim();
    if trimmed.is_empty() {
        return DeferredConsoleAction::None;
    }
    let now_ms = hub.mono_ms();
    let unix_s = now_unix_s();

    let parsed: Value = match serde_json::from_str(trimmed) {
        Ok(v) => v,
        Err(_) => {
            if let Some(ref mut c) = hub.console {
                c.rx_errors += 1;
            }
            return DeferredConsoleAction::None;
        }
    };

    let Some(ev_name) = parsed.get("ev").and_then(Value::as_str) else {
        if let Some(ref mut c) = hub.console {
            c.rx_errors += 1;
        }
        return DeferredConsoleAction::None;
    };

    if let Some(ref mut c) = hub.console {
        c.rx_frames += 1;
        c.last_rx_mono_ms = Some(now_ms);
    }

    let device_ms = parsed.get("ms").and_then(Value::as_u64).unwrap_or(0);

    match ev_name {
        "boot" => {
            let fw = parsed
                .get("fw")
                .and_then(Value::as_str)
                .map(|s| sanitize_ascii(s, 32));
            let imu_ok = parsed.get("imu").and_then(Value::as_bool).unwrap_or(false);
            let imu_addr = parsed
                .get("imu_addr")
                .and_then(Value::as_u64)
                .and_then(|v| u8::try_from(v).ok())
                .filter(|&a| a != 0);
            if let Some(ref mut c) = hub.console {
                c.fw = fw.clone();
                c.imu_ok = imu_ok;
                c.imu_addr = imu_addr;
                c.dirty = true;
            }
            log::info(
                "console",
                &format!(
                    "console boot fw={} imu={} addr={}",
                    fw.as_deref().unwrap_or("?"),
                    imu_ok,
                    imu_addr
                        .map(|a| format!("0x{a:02x}"))
                        .unwrap_or_else(|| "none".to_owned())
                ),
            );
            DeferredConsoleAction::None
        }
        "pong" => {
            if let Some(ref mut c) = hub.console {
                if let Some(p) = parsed.get("page").and_then(Value::as_str) {
                    c.page = sanitize_ascii(p, 16);
                }
                if let Some(bl) = parsed.get("bl").and_then(Value::as_u64) {
                    c.backlight_pct = bl.min(100) as u8;
                }
                if let Some(ok) = parsed.get("imu").and_then(Value::as_bool) {
                    c.imu_ok = ok;
                }
                if let Some(cpu) = parsed.get("audio_cpu_pct10").and_then(Value::as_u64) {
                    c.audio_cpu_pct10 = cpu.min(1000) as u16;
                }
            }
            DeferredConsoleAction::None
        }
        "diag" => {
            if let Some(ref mut c) = hub.console {
                c.last_diag = Some(parsed);
            }
            DeferredConsoleAction::None
        }
        "page" => {
            let page = parsed
                .get("page")
                .and_then(Value::as_str)
                .map(|s| sanitize_ascii(s, 16))
                .unwrap_or_else(|| "face".to_owned());
            if let Some(ref mut c) = hub.console {
                c.page = page.clone();
                let rec = c.record_event(now_ms, unix_s, device_ms, "page", json!({"page": page}));
                let ev = StreamEvent::Console {
                    mono_ms: now_ms,
                    event: rec,
                };
                hub.broadcast_event(&ev);
            }
            DeferredConsoleAction::None
        }
        "imu" => {
            let get_i16 = |k: &str| {
                parsed
                    .get(k)
                    .and_then(Value::as_i64)
                    .map(|v| v.clamp(i64::from(i16::MIN), i64::from(i16::MAX)) as i16)
            };
            let pitch_ddeg = get_i16("p").unwrap_or(0);
            let roll_ddeg = get_i16("r").unwrap_or(0);
            let yaw_ddps = get_i16("yr").unwrap_or(0);
            let vib_rms_mg = parsed
                .get("vib")
                .and_then(Value::as_u64)
                .unwrap_or(0)
                .min(u64::from(u16::MAX)) as u16;
            let surface = parsed
                .get("surf")
                .and_then(Value::as_str)
                .map(|s| sanitize_ascii(s, 16))
                .unwrap_or_else(|| "still".to_owned());
            let cal_locked = parsed.get("cal").and_then(Value::as_bool).unwrap_or(false);
            let sample = ConsoleImuSample {
                mono_ms: now_ms,
                device_ms,
                pitch_deg: (f64::from(pitch_ddeg) / 10.0),
                roll_deg: (f64::from(roll_ddeg) / 10.0),
                yaw_dps: (f64::from(yaw_ddps) / 10.0),
                vib_rms_mg,
                surface,
                cal_locked,
                ax_mg: get_i16("ax").unwrap_or(0),
                ay_mg: get_i16("ay").unwrap_or(0),
                az_mg: get_i16("az").unwrap_or(0),
                gx_ddps: get_i16("gx"),
                gy_ddps: get_i16("gy"),
                gz_ddps: get_i16("gz"),
            };
            if let Some(ref mut c) = hub.console {
                c.imu_ok = true;
                c.last_imu = Some(sample);
            }
            DeferredConsoleAction::None
        }
        "bump" => {
            let dir = parsed
                .get("dir")
                .and_then(Value::as_str)
                .map(|s| sanitize_ascii(s, 16))
                .unwrap_or_else(|| "vert".to_owned());
            let mg = parsed
                .get("mg")
                .and_then(Value::as_u64)
                .unwrap_or(0)
                .min(u64::from(u16::MAX)) as u16;
            log::info("console", &format!("console bump dir={dir} mg={mg}"));
            if let Some(ref mut c) = hub.console {
                let rec = c.record_event(
                    now_ms,
                    unix_s,
                    device_ms,
                    "bump",
                    json!({"dir": dir, "mg": mg}),
                );
                let ev = StreamEvent::Console {
                    mono_ms: now_ms,
                    event: rec,
                };
                hub.broadcast_event(&ev);
            }
            DeferredConsoleAction::None
        }
        "lift" => {
            log::warn("console", "console lift detected (sustained low-g)");
            if let Some(ref mut c) = hub.console {
                let rec = c.record_event(now_ms, unix_s, device_ms, "lift", json!({}));
                let ev = StreamEvent::Console {
                    mono_ms: now_ms,
                    event: rec,
                };
                hub.broadcast_event(&ev);
            }
            DeferredConsoleAction::None
        }
        "action" => {
            let act = parsed
                .get("act")
                .and_then(Value::as_str)
                .map(|s| sanitize_ascii(s, 24))
                .unwrap_or_default();
            let x = parsed.get("x").and_then(Value::as_i64).unwrap_or(0);
            let y = parsed.get("y").and_then(Value::as_i64).unwrap_or(0);
            handle_console_action(hub, &act, x, y, now_ms, unix_s, device_ms)
        }
        _ => DeferredConsoleAction::None,
    }
}

fn handle_console_action(
    hub: &mut HubState,
    act: &str,
    x: i64,
    y: i64,
    now_ms: u64,
    unix_s: u64,
    device_ms: u64,
) -> DeferredConsoleAction {
    hub.standby.note_activity();
    match act {
        "stop" => {
            hub.pending_replan = None;
            let req_us = hub.mono_us();
            let stop_ms = req_us / 1_000;
            hub.finish_roam(stop_ms, "console_stop", None);
            let out = hub.motion.operator_stop_at_us(stop_ms, req_us);
            hub.apply_motion_outputs(stop_ms, out);
            log::info("console", "console action STOP -> immediate zero-stop");
            if let Some(ref mut c) = hub.console {
                c.dirty = true;
                let rec = c.record_event(
                    now_ms,
                    unix_s,
                    device_ms,
                    "action",
                    json!({"act": "stop", "x": x, "y": y, "accepted": true}),
                );
                let ev = StreamEvent::Console {
                    mono_ms: now_ms,
                    event: rec,
                };
                hub.broadcast_event(&ev);
            }
            DeferredConsoleAction::None
        }
        "unplugged" => {
            let (accepted, reason) = hub.apply_operator_tether_disconnect();
            if accepted {
                log::info("console", "console action UNPLUGGED -> tether disconnected");
            } else {
                log::warn(
                    "console",
                    &format!(
                        "console action UNPLUGGED rejected: {}",
                        reason.as_deref().unwrap_or("blocked")
                    ),
                );
            }
            if let Some(ref mut c) = hub.console {
                c.enqueue_cmd(if accepted {
                    "{\"voice\":\"happy\"}\n".to_owned()
                } else {
                    "{\"voice\":\"uh_oh\"}\n".to_owned()
                });
                let rec = c.record_event(
                    now_ms,
                    unix_s,
                    device_ms,
                    "action",
                    json!({
                        "act": "unplugged",
                        "x": x,
                        "y": y,
                        "accepted": accepted,
                        "reason": reason,
                    }),
                );
                let ev = StreamEvent::Console {
                    mono_ms: now_ms,
                    event: rec,
                };
                hub.broadcast_event(&ev);
            }
            DeferredConsoleAction::None
        }
        "cruise" => {
            let (code, val) = hub.start_roam(now_ms, RoamConfig::default());
            let accepted = code == 202;
            let reason = (!accepted).then(|| {
                val.get("error")
                    .and_then(Value::as_str)
                    .unwrap_or("cruise rejected")
                    .to_owned()
            });
            if accepted {
                log::info("console", "console action CRUISE -> roam started");
            } else {
                log::warn(
                    "console",
                    &format!(
                        "console action CRUISE rejected ({code}): {}",
                        reason.as_deref().unwrap_or("rejected")
                    ),
                );
            }
            if let Some(ref mut c) = hub.console {
                c.enqueue_cmd(if accepted {
                    "{\"voice\":\"happy\"}\n".to_owned()
                } else {
                    "{\"voice\":\"uh_oh\"}\n".to_owned()
                });
                let rec = c.record_event(
                    now_ms,
                    unix_s,
                    device_ms,
                    "action",
                    json!({
                        "act": "cruise",
                        "x": x,
                        "y": y,
                        "accepted": accepted,
                        "status_code": code,
                        "reason": reason,
                    }),
                );
                let ev = StreamEvent::Console {
                    mono_ms: now_ms,
                    event: rec,
                };
                hub.broadcast_event(&ev);
            }
            DeferredConsoleAction::None
        }
        "power_off" => {
            let (deferred, accepted, reason) = if hub.operator_shutdown_initiated {
                (
                    DeferredConsoleAction::None,
                    true,
                    Some("already shutting down".to_owned()),
                )
            } else if hub.on_safe_shutdown.is_none() && hub.source != "live" {
                (
                    DeferredConsoleAction::None,
                    false,
                    Some("host shutdown is only available on live rover".to_owned()),
                )
            } else {
                hub.finish_roam(now_ms, "console_shutdown", None);
                let stop_out = hub.motion.stop(now_ms, StopReason::OperatorStop);
                hub.apply_motion_outputs(now_ms, stop_out);
                hub.operator_shutdown_initiated = true;
                hub.oled_dirty = true;
                let ev = hub
                    .power
                    .record_operator_shutdown(now_ms, unix_s, "console_power_off");
                log::info("power", &ev.detail);
                hub.record_power_history(ev.clone());
                hub.force_refresh_oled();
                let power_ev =
                    super::build_power_stream_event(now_ms, &hub.power.snapshot(), Some(&ev));
                hub.broadcast_event(&power_ev);
                if let Some(hook) = hub.on_safe_shutdown.clone() {
                    (
                        DeferredConsoleAction::ShutdownHook(hook, ev.detail),
                        true,
                        None,
                    )
                } else {
                    (DeferredConsoleAction::ShutdownLiveSpawn, true, None)
                }
            };
            if let Some(ref mut c) = hub.console {
                c.enqueue_cmd(if accepted {
                    "{\"mood\":\"sleepy\",\"pill\":\"POWER OFF\",\"txt\":\"Shutting down Pi...\",\"voice\":\"sleepy\"}\n"
                        .to_owned()
                } else {
                    "{\"voice\":\"uh_oh\"}\n".to_owned()
                });
                let rec = c.record_event(
                    now_ms,
                    unix_s,
                    device_ms,
                    "action",
                    json!({
                        "act": "power_off",
                        "x": x,
                        "y": y,
                        "accepted": accepted,
                        "reason": reason,
                    }),
                );
                let ev = StreamEvent::Console {
                    mono_ms: now_ms,
                    event: rec,
                };
                hub.broadcast_event(&ev);
            }
            deferred
        }
        "pet" => {
            log::info("console", &format!("console petted at ({x},{y})"));
            if let Some(ref mut c) = hub.console {
                let rec = c.record_event(
                    now_ms,
                    unix_s,
                    device_ms,
                    "action",
                    json!({"act": "pet", "x": x, "y": y, "accepted": true}),
                );
                let ev = StreamEvent::Console {
                    mono_ms: now_ms,
                    event: rec,
                };
                hub.broadcast_event(&ev);
            }
            DeferredConsoleAction::None
        }
        other => {
            if let Some(ref mut c) = hub.console {
                let rec = c.record_event(
                    now_ms,
                    unix_s,
                    device_ms,
                    "action",
                    json!({"act": other, "x": x, "y": y, "accepted": false}),
                );
                let ev = StreamEvent::Console {
                    mono_ms: now_ms,
                    event: rec,
                };
                hub.broadcast_event(&ev);
            }
            DeferredConsoleAction::None
        }
    }
}

#[cfg(target_os = "linux")]
fn run_session(
    port: &mut ConsolePort,
    hub: &Arc<Mutex<HubState>>,
    camera: &Arc<CameraStream>,
    stop: &AtomicBool,
    standby: &crate::standby::StandbyCoordinator,
) -> io::Result<()> {
    let fd = port.file.as_raw_fd();
    let mut rx_line = Vec::<u8>::with_capacity(256);
    let mut rx_oversize = false;
    let mut rx_buf = [0u8; 1024];

    let mut tx_queue: VecDeque<Vec<u8>> = VecDeque::new();
    let mut tx_active: Vec<u8> = Vec::new();
    let mut tx_off: usize = 0;
    let mut tx_stall_since: Option<Instant> = None;

    // Force an immediate telemetry frame + ping right after link open.
    let mut last_telemetry = Instant::now() - TELEMETRY_PERIOD;
    let mut cached_host: Option<(Instant, HostSnapshot)> = None;
    tx_queue.push_back(b"{\"cmd\":\"ping\"}\n".to_vec());

    while !stop.load(Ordering::Relaxed) && !standby.is_standby() {
        // 1) Periodically sample host temp outside hub.lock() (every 5 s, lightweight).
        let need_host = cached_host
            .as_ref()
            .is_none_or(|(t, _)| t.elapsed() >= Duration::from_secs(5));
        if need_host && let Some(snap) = super::sample_host_outside_lock(hub) {
            cached_host = Some((Instant::now(), snap));
        }

        // 2) Pull queued immediate commands & periodic telemetry frame under brief lock.
        let due_telemetry = last_telemetry.elapsed() >= TELEMETRY_PERIOD;
        if let Ok(mut g) = hub.lock() {
            let mut need_push = due_telemetry;
            if let Some(ref mut c) = g.console {
                if c.dirty {
                    need_push = true;
                    c.dirty = false;
                }
                while let Some(cmd) = c.pending_cmds.pop_front() {
                    if tx_queue.len() >= MAX_PENDING_CMDS {
                        tx_queue.pop_front();
                    }
                    tx_queue.push_back(cmd.into_bytes());
                }
            }
            if need_push && tx_queue.len() < MAX_PENDING_CMDS {
                let frame = build_telemetry_frame(&mut g, cached_host.as_ref().map(|(_, s)| s));
                tx_queue.push_back(frame.into_bytes());
                last_telemetry = Instant::now();
            }
        }

        if tx_off >= tx_active.len() {
            tx_active.clear();
            tx_off = 0;
            if let Some(next) = tx_queue.pop_front() {
                tx_active = next;
            }
        }

        let want_write = tx_off < tx_active.len();
        let mut pfd = libc::pollfd {
            fd,
            events: libc::POLLIN | if want_write { libc::POLLOUT } else { 0 },
            revents: 0,
        };
        // SAFETY: valid single pollfd struct and open fd.
        let prc = unsafe { libc::poll(&mut pfd, 1, POLL_TIMEOUT_MS) };
        if prc < 0 {
            let err = io::Error::last_os_error();
            if err.kind() == io::ErrorKind::Interrupted {
                continue;
            }
            return Err(err);
        }
        if (pfd.revents & (libc::POLLERR | libc::POLLNVAL)) != 0 {
            return Err(io::Error::other("console USB port error"));
        }

        // 3) Drain incoming NDJSON lines before checking POLLHUP so trailing frames are not lost.
        if (pfd.revents & libc::POLLIN) != 0 {
            loop {
                match port.file.read(&mut rx_buf) {
                    Ok(0) => return Err(io::Error::other("console USB port EOF")),
                    Ok(n) => {
                        for &b in &rx_buf[..n] {
                            if b == b'\n' || b == b'\r' {
                                if !rx_oversize && !rx_line.is_empty() {
                                    if let Ok(s) = std::str::from_utf8(&rx_line) {
                                        let deferred = if let Ok(mut g) = hub.lock() {
                                            handle_incoming_line(&mut g, s)
                                        } else {
                                            DeferredConsoleAction::None
                                        };
                                        spawn_console_shutdown(deferred, hub, camera);
                                    } else if let Ok(mut g) = hub.lock()
                                        && let Some(ref mut c) = g.console
                                    {
                                        c.rx_errors += 1;
                                    }
                                }
                                rx_line.clear();
                                rx_oversize = false;
                            } else if !rx_oversize {
                                if rx_line.len() < MAX_RX_LINE_BYTES {
                                    rx_line.push(b);
                                } else {
                                    rx_oversize = true;
                                    if let Ok(mut g) = hub.lock()
                                        && let Some(ref mut c) = g.console
                                    {
                                        c.rx_errors += 1;
                                    }
                                }
                            }
                        }
                    }
                    Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                    Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                    Err(e) => return Err(e),
                }
            }
        }
        if (pfd.revents & libc::POLLHUP) != 0 {
            return Err(io::Error::other("console USB port disconnected"));
        }

        // 4) Non-blocking TX write with bounded stall detection.
        if want_write && (pfd.revents & libc::POLLOUT) != 0 {
            match port.file.write(&tx_active[tx_off..]) {
                Ok(0) => return Err(io::Error::other("console USB write returned 0")),
                Ok(n) => {
                    tx_off += n;
                    tx_stall_since = None;
                    if tx_off >= tx_active.len() {
                        tx_active.clear();
                        tx_off = 0;
                        if let Ok(mut g) = hub.lock() {
                            let now_ms = g.mono_ms();
                            if let Some(ref mut c) = g.console {
                                c.tx_frames += 1;
                                c.last_tx_mono_ms = Some(now_ms);
                            }
                        }
                    }
                }
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                    let since = *tx_stall_since.get_or_insert_with(Instant::now);
                    if since.elapsed() >= WRITE_STALL_TIMEOUT {
                        return Err(io::Error::new(
                            io::ErrorKind::TimedOut,
                            "console USB TX stalled",
                        ));
                    }
                }
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) => return Err(e),
            }
        } else if want_write {
            let since = *tx_stall_since.get_or_insert_with(Instant::now);
            if since.elapsed() >= WRITE_STALL_TIMEOUT {
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "console USB TX stalled (not writable)",
                ));
            }
        } else {
            tx_stall_since = None;
        }
    }

    Ok(())
}

#[cfg(target_os = "linux")]
pub(super) fn run(
    spec: &str,
    hub: Arc<Mutex<HubState>>,
    camera: Arc<CameraStream>,
    stop: Arc<AtomicBool>,
    standby: Arc<crate::standby::StandbyCoordinator>,
) {
    let mut warned = false;
    let mut opened_once = false;

    while !stop.load(Ordering::Relaxed) {
        if standby.is_standby() {
            standby.set_console_paused(true);
            if let Ok(mut g) = hub.lock()
                && let Some(ref mut c) = g.console
            {
                c.connected = false;
            }
            thread::sleep(Duration::from_millis(40));
            continue;
        }
        standby.set_console_paused(false);

        match ConsolePort::open(spec) {
            Ok(mut port) => {
                warned = false;
                let resolved_str = port.resolved.to_string_lossy().into_owned();
                if let Ok(mut g) = hub.lock()
                    && let Some(ref mut c) = g.console
                {
                    if opened_once {
                        c.reconnects += 1;
                    }
                    c.connected = true;
                    c.resolved_path = Some(resolved_str.clone());
                    c.dirty = true;
                }
                opened_once = true;
                log::info("console", &format!("connected to {resolved_str}"));

                let res = run_session(&mut port, &hub, &camera, &stop, &standby);
                drop(port);

                if let Ok(mut g) = hub.lock()
                    && let Some(ref mut c) = g.console
                {
                    c.connected = false;
                }

                if stop.load(Ordering::Relaxed) {
                    break;
                }
                if standby.is_standby() {
                    standby.set_console_paused(true);
                    continue;
                }
                if let Err(err) = res
                    && !standby.in_wake_grace()
                {
                    log::warn(
                        "console",
                        &format!("console link lost ({err}); reconnecting"),
                    );
                }
            }
            Err(err) => {
                if !warned && !standby.in_wake_grace() {
                    log::warn("console", &format!("waiting for console ({spec}): {err}"));
                    warned = true;
                }
            }
        }

        // Interruptible backoff sleep so SIGTERM or standby triggers exit promptly.
        let deadline = Instant::now() + RECONNECT_BACKOFF;
        while Instant::now() < deadline && !stop.load(Ordering::Relaxed) && !standby.is_standby() {
            thread::sleep(Duration::from_millis(25));
        }
    }

    standby.set_console_paused(true);
    if let Ok(mut g) = hub.lock()
        && let Some(ref mut c) = g.console
    {
        c.connected = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::daemon::run_daemon;
    use std::net::TcpStream;

    fn make_test_hub(enable_motion: bool, source: &'static str) -> HubState {
        let mut hub = HubState::new(
            source.to_owned(),
            Instant::now(),
            None,
            None,
            0,
            None,
            false,
            None,
            enable_motion,
            None,
        );
        hub.console = Some(ConsoleState::new("auto".to_owned()));
        hub
    }

    fn http_req(addr: &str, method: &str, path: &str, body: &str) -> (u16, String) {
        let mut stream = TcpStream::connect(addr).expect("connect http");
        let _ = stream.set_read_timeout(Some(Duration::from_secs(3)));
        let req = format!(
            "{method} {path} HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
            body.len()
        );
        stream.write_all(req.as_bytes()).expect("write http");
        let mut resp = String::new();
        stream.read_to_string(&mut resp).expect("read http");
        let code = resp
            .lines()
            .next()
            .and_then(|l| l.split_whitespace().nth(1))
            .and_then(|s| s.parse::<u16>().ok())
            .unwrap_or(0);
        let body_str = resp
            .split_once("\r\n\r\n")
            .map(|(_, b)| b.to_owned())
            .unwrap_or_default();
        (code, body_str)
    }

    #[test]
    fn validate_config_enforces_console_identity_and_collisions() {
        let mut cfg = DaemonConfig::default();
        assert!(validate_config(&cfg).is_ok());

        cfg.console_dev = Some("auto".to_owned());
        assert!(validate_config(&cfg).is_ok());

        cfg.console_dev =
            Some("/dev/serial/by-id/usb-Mouse_Mouse_Console_1.69_E463947653292226-if00".to_owned());
        assert!(validate_config(&cfg).is_ok());

        // Reject ToF Pico path, raw ttyACM, relative path, traversal.
        for bad in [
            "/dev/serial/by-id/usb-Raspberry_Pi_Pico_1234-if00",
            "/dev/ttyACM0",
            "usb-Mouse_Mouse_Console_1.69_ABC-if00",
            "/dev/serial/by-id/../ttyACM0",
            "/dev/pts/42", // disallowed in live mode
        ] {
            cfg.console_dev = Some(bad.to_owned());
            assert!(
                validate_config(&cfg).is_err(),
                "expected {bad} to be rejected in live mode"
            );
        }

        // PTY is allowed in replay mode when distinct from other ports.
        cfg.replay_bytes = Some(Vec::new());
        cfg.console_dev = Some("/dev/pts/42".to_owned());
        assert!(validate_config(&cfg).is_ok());

        // Reject collision with lidar_dev.
        cfg.lidar_dev = "/dev/pts/42".to_owned();
        assert!(validate_config(&cfg).is_err());
    }

    #[test]
    fn http_request_validates_inputs_and_queues_frames() {
        let mut st = ConsoleState::new("auto".to_owned());

        // Invalid enum/range fields fail atomically with 400.
        let (c, _) = st.apply_http_request(
            ConsoleHttpBody {
                mood: Some("furious".to_owned()),
                page: Some("imu".to_owned()),
                ..Default::default()
            },
            1000,
        );
        assert_eq!(c, 400);
        assert!(st.override_state.is_none());
        assert!(st.pending_cmds.is_empty());

        let (c, _) = st.apply_http_request(
            ConsoleHttpBody {
                bl: Some(105),
                ..Default::default()
            },
            1000,
        );
        assert_eq!(c, 400);

        // Valid request sets override and queues one-shot audio/page/bl + ping + diag.
        let (c, v) = st.apply_http_request(
            ConsoleHttpBody {
                mood: Some("happy".to_owned()),
                pill: Some("HELLO!".to_owned()),
                thought: Some("Found a cozy box!".to_owned()),
                gaze: Some([150, -200]), // clamped to [100, -100]
                page: Some("imu".to_owned()),
                bl: Some(80),
                speak: Some("Found a cozy box!".to_owned()),
                ping: Some(true),
                diag: Some(true),
                ..Default::default()
            },
            1000,
        );
        assert_eq!(c, 200);
        assert_eq!(v["page"], "imu");
        assert_eq!(v["backlight_pct"], 80);
        assert_eq!(v["override"]["mood"], "happy");
        assert_eq!(v["override"]["gaze"], json!([100, -100]));
        assert_eq!(st.pending_cmds.len(), 3);
        let cmd0: Value = serde_json::from_str(st.pending_cmds[0].trim()).unwrap();
        assert_eq!(cmd0["page"], "imu");
        assert_eq!(cmd0["bl"], 80);
        assert_eq!(cmd0["speak"], "Found a cozy box!");
        assert_eq!(st.pending_cmds[1], "{\"cmd\":\"ping\"}\n");
        assert_eq!(st.pending_cmds[2], "{\"cmd\":\"diag\"}\n");

        // Clear removes override while still executing one-shot voice command.
        st.pending_cmds.clear();
        let (c, v) = st.apply_http_request(
            ConsoleHttpBody {
                clear: Some(true),
                voice: Some("tick".to_owned()),
                ..Default::default()
            },
            1100,
        );
        assert_eq!(c, 200);
        assert_eq!(v["cleared"], true);
        assert!(v["override"].is_null());
        assert_eq!(st.pending_cmds.len(), 1);
        assert!(st.pending_cmds[0].contains("\"voice\":\"tick\""));
    }

    #[test]
    fn telemetry_frame_fits_rx_buffer_and_respects_safety_priority() {
        let mut hub = make_test_hub(false, "replay");
        hub.console.as_mut().unwrap().apply_http_request(
            ConsoleHttpBody {
                mood: Some("happy".to_owned()),
                pill: Some("CUSTOM".to_owned()),
                txt: Some("A".repeat(200)),
                gaze: Some([40, -15]),
                ..Default::default()
            },
            500,
        );
        let line = build_telemetry_frame(&mut hub, None);
        assert!(line.ends_with('\n'));
        assert!(line.len() <= MAX_TX_LINE_BYTES + 1);
        let v: Value = serde_json::from_str(line.trim()).unwrap();
        assert_eq!(v["mood"], "happy");
        assert_eq!(v["pill"], "CUSTOM");
        assert_eq!(v["gaze"], json!([40, -15]));

        // Operator shutdown overrides user mood to sleepy / POWER OFF.
        hub.operator_shutdown_initiated = true;
        let line2 = build_telemetry_frame(&mut hub, None);
        let v2: Value = serde_json::from_str(line2.trim()).unwrap();
        assert_eq!(v2["mood"], "sleepy");
        assert_eq!(v2["pill"], "POWER OFF");
    }

    #[test]
    fn incoming_events_and_actions_drive_hub_state_safely() {
        let mut hub = make_test_hub(true, "live");
        let shutdown_called = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&shutdown_called);
        hub.on_safe_shutdown = Some(Arc::new(move |_detail| {
            flag.store(true, Ordering::SeqCst);
            Ok(())
        }));

        // Boot, IMU, bump, lift, pet, bad JSON.
        assert!(matches!(
            handle_incoming_line(
                &mut hub,
                r#"{"ev":"boot","fw":"mouse-console-0.1","w":240,"h":280,"imu":true,"imu_addr":107}"#
            ),
            DeferredConsoleAction::None
        ));
        assert!(matches!(
            handle_incoming_line(
                &mut hub,
                r#"{"ev":"imu","p":142,"r":-185,"yr":720,"vib":64,"surf":"smooth","cal":true,"ax":200,"ay":-300,"az":-920,"gx":10,"gy":20,"gz":710,"ms":5000}"#
            ),
            DeferredConsoleAction::None
        ));
        assert!(matches!(
            handle_incoming_line(
                &mut hub,
                r#"{"ev":"bump","dir":"front","mg":520,"ms":5010}"#
            ),
            DeferredConsoleAction::None
        ));
        assert!(matches!(
            handle_incoming_line(&mut hub, r#"{"ev":"lift","ms":5020}"#),
            DeferredConsoleAction::None
        ));
        assert!(matches!(
            handle_incoming_line(
                &mut hub,
                r#"{"ev":"action","act":"pet","x":120,"y":130,"ms":5030}"#
            ),
            DeferredConsoleAction::None
        ));
        assert!(matches!(
            handle_incoming_line(&mut hub, "not json at all"),
            DeferredConsoleAction::None
        ));

        let c = hub.console.as_ref().unwrap();
        assert_eq!(c.fw.as_deref(), Some("mouse-console-0.1"));
        assert_eq!(c.imu_addr, Some(107));
        assert_eq!(c.rx_errors, 1);
        let imu = c.last_imu.as_ref().unwrap();
        assert!((imu.pitch_deg - 14.2).abs() < 1e-6);
        assert!((imu.roll_deg - -18.5).abs() < 1e-6);
        assert!((imu.yaw_dps - 72.0).abs() < 1e-6);
        assert_eq!(imu.vib_rms_mg, 64);
        assert_eq!(imu.surface, "smooth");
        assert!(imu.cal_locked);
        assert_eq!(imu.gz_ddps, Some(710));
        assert_eq!(c.recent_events.len(), 3); // bump, lift, pet

        // Action UNPLUGGED disconnects tether when not blocked by active charging.
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"action","act":"unplugged","x":120,"y":120,"ms":5040}"#,
        );
        assert_eq!(hub.power.snapshot().tether_state, TetherState::Disconnected);
        assert!(
            hub.console
                .as_ref()
                .unwrap()
                .pending_cmds
                .back()
                .is_some_and(|s| s.contains("\"voice\":\"happy\""))
        );

        // Action STOP executes immediately without error.
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"action","act":"stop","x":120,"y":70,"ms":5050}"#,
        );

        // Action POWER_OFF returns deferred hook and sets operator_shutdown_initiated.
        let def = handle_incoming_line(
            &mut hub,
            r#"{"ev":"action","act":"power_off","x":120,"y":225,"ms":5060}"#,
        );
        assert!(hub.operator_shutdown_initiated);
        match def {
            DeferredConsoleAction::ShutdownHook(hook, detail) => {
                hook(&detail).unwrap();
                assert!(shutdown_called.load(Ordering::SeqCst));
            }
            _ => panic!("expected ShutdownHook for live console power_off"),
        }
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn pty_end_to_end_bridge_streams_telemetry_handles_post_and_ingests_events() {
        use std::ffi::CStr;
        use std::os::fd::FromRawFd;

        // Create a real Linux PTY pair to simulate the RP2040 USB-CDC device.
        let (mut master, slave_path) = unsafe {
            let mfd = libc::posix_openpt(libc::O_RDWR | libc::O_NOCTTY);
            assert!(mfd >= 0, "posix_openpt failed");
            assert_eq!(libc::grantpt(mfd), 0);
            assert_eq!(libc::unlockpt(mfd), 0);
            let name_ptr = libc::ptsname(mfd);
            assert!(!name_ptr.is_null());
            let path = CStr::from_ptr(name_ptr).to_string_lossy().into_owned();
            let flags = libc::fcntl(mfd, libc::F_GETFL);
            libc::fcntl(mfd, libc::F_SETFL, flags | libc::O_NONBLOCK);
            (File::from_raw_fd(mfd), path)
        };

        // Pick ephemeral ports for TCP & HTTP.
        let tcp_probe = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let tcp_addr = tcp_probe.local_addr().unwrap().to_string();
        drop(tcp_probe);
        let http_probe = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let http_addr = http_probe.local_addr().unwrap().to_string();
        drop(http_probe);

        let cfg = DaemonConfig {
            listen_addr: tcp_addr,
            http_addr: Some(http_addr.clone()),
            lidar_dev: String::new(),
            uart_dev: None,
            camera_dev: None,
            console_dev: Some(slave_path),
            replay_bytes: Some(Vec::new()),
            status_interval_secs: 0,
            ..DaemonConfig::default()
        };

        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);
        let daemon_handle = thread::spawn(move || {
            let _ = run_daemon(cfg, stop_bg);
        });

        // Wait for HTTP server + PTY link to connect.
        let deadline = Instant::now() + Duration::from_secs(4);
        let mut connected = false;
        while Instant::now() < deadline {
            if let Ok(s) = TcpStream::connect(&http_addr) {
                drop(s);
                let (code, body) = http_req(&http_addr, "GET", "/console", "");
                if code == 200
                    && let Ok(v) = serde_json::from_str::<Value>(&body)
                    && v["connected"] == true
                {
                    connected = true;
                    break;
                }
            }
            thread::sleep(Duration::from_millis(25));
        }
        assert!(connected, "console bridge did not connect to PTY in time");

        // Send simulated console events over the PTY master into moused.
        master
            .write_all(
                concat!(
                    "{\"ev\":\"boot\",\"fw\":\"mouse-console-0.1\",\"w\":240,\"h\":280,\"imu\":true,\"imu_addr\":107}\n",
                    "{\"ev\":\"imu\",\"p\":125,\"r\":-40,\"yr\":15,\"vib\":12,\"surf\":\"still\",\"cal\":true,\"ax\":210,\"ay\":-70,\"az\":-975,\"gx\":2,\"gy\":3,\"gz\":14,\"ms\":1200}\n",
                    "{\"ev\":\"bump\",\"dir\":\"left\",\"mg\":440,\"ms\":1210}\n",
                    "{\"ev\":\"action\",\"act\":\"pet\",\"x\":120,\"y\":120,\"ms\":1220}\n"
                )
                .as_bytes(),
            )
            .expect("write console events");

        // Post an override + speak command over HTTP.
        let (code, body) = http_req(
            &http_addr,
            "POST",
            "/console",
            r#"{"mood":"exploring","pill":"BENCH","txt":"PTY works!","speak":"hello","page":"imu"}"#,
        );
        assert_eq!(code, 200, "POST /console failed: {body}");

        // Read back NDJSON written by moused to the PTY master until we see our command & state.
        let mut received = String::new();
        let mut buf = [0u8; 1024];
        let read_deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < read_deadline {
            match master.read(&mut buf) {
                Ok(0) => break,
                Ok(n) => {
                    received.push_str(&String::from_utf8_lossy(&buf[..n]));
                    if received.contains("\"speak\":\"hello\"")
                        && received.contains("\"pill\":\"BENCH\"")
                    {
                        break;
                    }
                }
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                    thread::sleep(Duration::from_millis(20));
                }
                Err(_) => break,
            }
        }
        assert!(
            received.contains("\"speak\":\"hello\""),
            "expected speak command on PTY, got: {received}"
        );
        assert!(
            received.contains("\"pill\":\"BENCH\"") && received.contains("\"txt\":\"PTY works!\""),
            "expected telemetry override on PTY, got: {received}"
        );

        // Verify GET /console and GET /status reflect the ingested IMU + events.
        let check_deadline = Instant::now() + Duration::from_secs(2);
        let mut saw_imu = false;
        while Instant::now() < check_deadline {
            let (c, b) = http_req(&http_addr, "GET", "/console", "");
            if c == 200
                && let Ok(v) = serde_json::from_str::<Value>(&b)
                && v["fw"] == "mouse-console-0.1"
                && v["imu"]["vib_rms_mg"] == 12
                && v["recent_events"].as_array().is_some_and(|a| a.len() >= 2)
            {
                saw_imu = true;
                break;
            }
            thread::sleep(Duration::from_millis(25));
        }
        assert!(
            saw_imu,
            "GET /console did not observe ingested IMU & events"
        );

        let (sc, sb) = http_req(&http_addr, "GET", "/status", "");
        assert_eq!(sc, 200);
        let sv: Value = serde_json::from_str(&sb).unwrap();
        assert_eq!(sv["console"]["connected"], true);
        assert_eq!(sv["console"]["fw"], "mouse-console-0.1");

        // Enter standby and verify console worker cleanly pauses & disconnects.
        let (sbc, _) = http_req(&http_addr, "POST", "/standby", r#"{"enabled":true}"#);
        assert_eq!(sbc, 200);
        let (cc, cb) = http_req(&http_addr, "GET", "/console", "");
        assert_eq!(cc, 200);
        let cv: Value = serde_json::from_str(&cb).unwrap();
        assert_eq!(cv["connected"], false);

        stop.store(true, Ordering::SeqCst);
        let _ = daemon_handle.join();
    }
}
