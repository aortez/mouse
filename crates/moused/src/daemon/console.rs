//! Optional Waveshare RP2040-Touch-LCD-1.69 USB-CDC NDJSON console bridge.
//!
//! Streams live vitals, LiDAR/ToF mini-radar, mood, and Playtime thoughts to the
//! secondary color touch console (~5 Hz + immediate on commands/overrides), and
//! ingests 250 Hz DSP IMU snapshots, bump/lift events, and physical touch controls
//! (`stop`, `unplugged`, `cruise`, `power_off`, `pet`).
//!
//! Serial I/O and power-log persistence are completely decoupled from `HubState`:
//! the lock is only held briefly to snapshot telemetry or apply parsed incoming events,
//! never across `open`/`poll`/`read`/`write` or filesystem flushes.

#[cfg(target_os = "linux")]
use super::CameraStream;
use super::{DaemonConfig, HubState, OledOverride, SafeShutdownHook, now_unix_s};
use crate::{
    StreamEvent, log,
    motion::StopReason,
    power::{BatteryLevel, PendingPowerIo, PowerState, TetherState},
};
use mouse_brain::perception::LidarSector;
use mouse_brain::terrain::live::LiveFrontHazard;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::{
    collections::VecDeque,
    fs, io,
    path::{Component, Path, PathBuf},
    time::{Duration, Instant},
};
#[cfg(target_os = "linux")]
use std::{
    fs::File,
    io::{Read, Write},
    os::{
        fd::AsRawFd,
        unix::fs::{MetadataExt, OpenOptionsExt},
    },
    process::Command,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    thread,
};

const PORTS_DIR: &str = "/dev/serial/by-id";
const CONSOLE_BY_ID_PREFIX: &str = "usb-Mouse_Mouse_Console_1.69_";
const CONSOLE_BY_ID_SUFFIX: &str = "-if00";
#[cfg(target_os = "linux")]
const CONSOLE_USB_VID: &str = "2fe3";
#[cfg(target_os = "linux")]
const CONSOLE_USB_PID: &str = "0004";
#[cfg(target_os = "linux")]
const CONSOLE_USB_MANUFACTURER: &str = "Mouse";
#[cfg(target_os = "linux")]
const CONSOLE_USB_PRODUCT: &str = "Mouse Console 1.69";

// Firmware capacities (`firmware/console/src/console_state.h` and `console_proto.{h,c}`).
const CONSOLE_PILL_MAX_CHARS: usize = 19; // MOUSE_CONSOLE_PILL_MAX (20) - NUL
const CONSOLE_THOUGHT_MAX_CHARS: usize = 127; // MOUSE_CONSOLE_THOUGHT_MAX (128) - NUL
const CONSOLE_SPEAK_MAX_CHARS: usize = 95; // MOUSE_PROTO_SPEAK_MAX (96) - NUL
const MAX_TX_LINE_BYTES: usize = 510; // Firmware RX framer limit is 512 bytes incl. '\n' + NUL
const MAX_PENDING_CMDS: usize = 24;
const MAX_RECENT_EVENTS: usize = 32;
const LIDAR_FRESH_MS: u64 = 1_500;
const IMU_FRESH_MS: u64 = 1_500;
const LIFT_IDLE_HOLD_MS: u64 = 2_000;
const LIFT_GROUND_REST_MS: u64 = 1_000;
pub(super) const DUAL_TOF_MAX_AGE_MS: u64 = 160;
pub(super) const DUAL_TOF_MAX_SKEW_MS: u64 = 120;
pub(super) const MIN_CONFIRMED_FLOOR_POINTS: usize = 4;
const TOF_GROUND_REST_MAX_GAP_MS: u64 = 350;
// Measured D03 4WD carpet baseline: 86-134 mg RMS vibration with 370-460 mg lateral
// motor-breakaway / skid-steer chatter on the rear console tray. Escalation-capable firmware
// (`esc: true`, mouse-console-0.2+) re-emits stronger shocks during cooldown so moused can
// gate longitudinal impacts at 700 mg + 4x vib_rms SNR; legacy 0.1 firmware suppresses peaks
// during its 450 ms cooldown, so keep a conservative 420 mg longitudinal floor on legacy 0.1.
const BUMP_REFLEX_LONGITUDINAL_MIN_MG: u16 = 700;
const BUMP_REFLEX_LEGACY_LONGITUDINAL_MIN_MG: u16 = 420;
const BUMP_REFLEX_LATERAL_MIN_MG: u16 = 950;
const BUMP_REFLEX_VIB_SNR_MULT: u16 = 4;
const BUMP_DEVICE_MS_REORDER_TOL_MS: u32 = 250;
const TACTILE_RETREAT_WINDOW_MS: u64 = 1_000;
const TACTILE_SIDE_RETREAT_WINDOW_MS: u64 = 1_800;
const SURFACE_ROUGH_VIB_MG: u16 = 160;
const SURFACE_SMOOTH_CLEAR_VIB_MG: u16 = 120;
const SURFACE_STILL_MAX_VIB_MG: u16 = 22;
const SURFACE_ROUGH_STREAK_MS: u64 = 400;
const DEFAULT_OVERRIDE_TTL_S: f64 = 30.0;

fn bump_reflex_threshold_mg(dir: &str, vib_rms_mg: u16, bump_escalation: bool) -> Option<u16> {
    match dir {
        "front" | "rear" => {
            if bump_escalation {
                Some(
                    BUMP_REFLEX_LONGITUDINAL_MIN_MG
                        .max(vib_rms_mg.saturating_mul(BUMP_REFLEX_VIB_SNR_MULT)),
                )
            } else {
                // Legacy firmware cannot escalate a 1 g peak behind a 450 mg leading edge.
                Some(BUMP_REFLEX_LEGACY_LONGITUDINAL_MIN_MG)
            }
        }
        "left" | "right" => Some(
            BUMP_REFLEX_LATERAL_MIN_MG.max(vib_rms_mg.saturating_mul(BUMP_REFLEX_VIB_SNR_MULT)),
        ),
        _ => None,
    }
}

fn device_ms_within_window(event_ms: u64, sample_ms: u64, max_age_ms: u64) -> bool {
    let ev = event_ms as u32;
    let sm = sample_ms as u32;
    let fwd = ev.wrapping_sub(sm);
    let rev = sm.wrapping_sub(ev);
    u64::from(fwd) <= max_age_ms || rev <= BUMP_DEVICE_MS_REORDER_TOL_MS
}

#[cfg(target_os = "linux")]
const MAX_RX_LINE_BYTES: usize = 1024;
#[cfg(target_os = "linux")]
const MAX_RX_BYTES_PER_TICK: usize = 4096;
#[cfg(target_os = "linux")]
const TELEMETRY_PERIOD: Duration = Duration::from_millis(200);
#[cfg(target_os = "linux")]
const POLL_TIMEOUT_MS: i32 = 25;
#[cfg(target_os = "linux")]
const WRITE_STALL_TIMEOUT: Duration = Duration::from_secs(2);
#[cfg(target_os = "linux")]
const RECONNECT_BACKOFF: Duration = Duration::from_secs(1);
#[cfg(target_os = "linux")]
const SESSION_HANDSHAKE_TIMEOUT: Duration = Duration::from_secs(3);
#[cfg(target_os = "linux")]
const SESSION_PING_RETRY: Duration = Duration::from_secs(1);
#[cfg(target_os = "linux")]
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

const VALID_PAGES: &[&str] = &["face", "radar", "controls", "thought", "imu", "canvas"];

pub const CONSOLE_CANVAS_W: usize = 104;
pub const CONSOLE_CANVAS_H: usize = 104;
pub const CONSOLE_CANVAS_PALETTE_COLORS: usize = 16;
pub const CONSOLE_CANVAS_BYTES: usize = (CONSOLE_CANVAS_W * CONSOLE_CANVAS_H) / 2;
const CONSOLE_CANVAS_TITLE_MAX_CHARS: usize = 23;
const CONSOLE_CANVAS_SUB_MAX_CHARS: usize = 27;
const CANVAS_CHUNK_MAX_ENCODED_BYTES: usize = 240;
/// Flow-control window: request an explicit firmware checkpoint ACK every N chunks
/// (<= 1,750 B in flight out of the RP2040's 12,288 B USB RX ring).
const CANVAS_ACK_WINDOW_CHUNKS: usize = 4;
const CANVAS_ACK_TIMEOUT: Duration = Duration::from_millis(1_500);
const CANVAS_MAX_RETRIES: u8 = 2;
const DEFAULT_CANVAS_LLM_TTL_S: f64 = 120.0;
const DEFAULT_CANVAS_ACTIVITY_TTL_S: f64 = 15.0;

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

#[derive(Clone, Copy, Debug)]
pub struct PendingChargeAlert {
    pub soc_pct: u8,
    pub target_pct: u8,
    pub expires_at: Instant,
}

#[derive(Clone, Copy, Debug)]
pub struct ChargeAlertBanner {
    pub soc_pct: u8,
    pub target_pct: u8,
    pub expires_at: Instant,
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

#[derive(Clone, Debug)]
pub enum CanvasTxItem {
    Begin(String),
    Chunk {
        line: String,
        canvas_id: u32,
        expect_ack_off: Option<u32>,
    },
    Commit {
        canvas_id: u32,
    },
    Clear,
}

#[derive(Clone, Debug)]
pub struct CanvasInflightAck {
    pub canvas_id: u32,
    pub expect_chunk_off: Option<u32>,
    pub sent_at: Instant,
}

#[derive(Clone, Debug)]
pub struct ConsoleCanvasState {
    pub id: u32,
    pub title: String,
    pub subtitle: String,
    pub palette_rgb565: [u16; CONSOLE_CANVAS_PALETTE_COLORS],
    pub pixels: Box<[u8; CONSOLE_CANVAS_BYTES]>,
    pub show: bool,
    pub source: String,
    pub expires_at: Option<Instant>,
}

impl ConsoleCanvasState {
    fn is_expired(&self, now: Instant) -> bool {
        self.expires_at.is_some_and(|exp| now >= exp)
    }
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct ConsoleCanvasHttpBody {
    #[serde(default)]
    pub title: Option<String>,
    #[serde(default)]
    pub subtitle: Option<String>,
    pub palette_rgb565: Vec<u16>,
    #[serde(default)]
    pub pixels_b64: Option<String>,
    #[serde(default)]
    pub pixels_rle_b64: Option<String>,
    #[serde(default)]
    pub show: Option<bool>,
    #[serde(default)]
    pub ttl_s: Option<f64>,
    #[serde(default)]
    pub source: Option<String>,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct ConsoleHttpBody {
    #[serde(default)]
    pub clear: Option<bool>,
    #[serde(default)]
    pub clear_canvas: Option<bool>,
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
    #[serde(default)]
    pub canvas: Option<ConsoleCanvasHttpBody>,
}

/// Rolling console IMU surface/vibration summary derived from 250 Hz QMI8658 DSP frames.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ConsoleSurfaceSnapshot {
    pub surface: String,
    pub vib_rms_mg: u16,
    pub vib_ema_mg: f64,
    pub rough_streak_ms: u64,
    pub rough_transitions: u64,
    pub rough_active: bool,
    pub age_ms: u64,
}

#[derive(Clone, Debug, Default)]
struct ConsoleSurfaceTracker {
    initialized: bool,
    vib_ema_mg: f64,
    rough_streak_ms: u64,
    rough_transitions: u64,
    was_rough: bool,
    last_mono_ms: u64,
}

impl ConsoleSurfaceTracker {
    fn reset_transient(&mut self) {
        self.initialized = false;
        self.vib_ema_mg = 0.0;
        self.rough_streak_ms = 0;
        self.was_rough = false;
    }

    fn observe(&mut self, now_ms: u64, sample: &ConsoleImuSample, is_moving: bool) {
        // N2: Reset transient EMA/streak state across IMU freshness gaps so stale high
        // vibration never reactivates rough-surface moderation on a fresh still sample.
        if self.initialized && now_ms.saturating_sub(self.last_mono_ms) > IMU_FRESH_MS {
            self.reset_transient();
        }
        let vib = f64::from(sample.vib_rms_mg);
        let sample_rough = sample.vib_rms_mg >= SURFACE_ROUGH_VIB_MG;
        let sample_calm = sample.vib_rms_mg < SURFACE_SMOOTH_CLEAR_VIB_MG;
        if !self.initialized {
            self.initialized = true;
            self.vib_ema_mg = vib;
            self.last_mono_ms = now_ms;
            self.was_rough = sample_rough;
            if sample_rough && is_moving {
                self.rough_transitions = self.rough_transitions.saturating_add(1);
            }
        } else {
            let dt_ms = now_ms.saturating_sub(self.last_mono_ms).min(500);
            self.last_mono_ms = now_ms;
            self.vib_ema_mg = 0.65 * self.vib_ema_mg + 0.35 * vib;
            if sample_rough {
                self.rough_streak_ms = self.rough_streak_ms.saturating_add(dt_ms);
                if is_moving && !self.was_rough {
                    self.rough_transitions = self.rough_transitions.saturating_add(1);
                }
                self.was_rough = true;
            } else if sample_calm {
                self.rough_streak_ms = 0;
                self.was_rough = false;
            } else if self.rough_streak_ms < SURFACE_ROUGH_STREAK_MS {
                // Only hold hysteresis once rough_active has activated; isolated spikes separated
                // by deadband samples (120..160 mg) must not accumulate into rough activation.
                self.rough_streak_ms = 0;
                self.was_rough = false;
            }
        }
    }

    fn snapshot(
        &self,
        now_ms: u64,
        last_imu: Option<&ConsoleImuSample>,
    ) -> Option<ConsoleSurfaceSnapshot> {
        let imu = last_imu?;
        let age_ms = now_ms.saturating_sub(imu.mono_ms);
        if age_ms > IMU_FRESH_MS {
            return None;
        }
        let vib_ema_rounded = (self.vib_ema_mg * 10.0).round() / 10.0;
        let rough_active = self.rough_streak_ms >= SURFACE_ROUGH_STREAK_MS
            || self.vib_ema_mg >= f64::from(SURFACE_ROUGH_VIB_MG);
        let surface = if imu.surface == "lifted" {
            "lifted"
        } else if rough_active || imu.vib_rms_mg >= SURFACE_ROUGH_VIB_MG {
            "rough"
        } else if imu.surface == "still" && imu.vib_rms_mg < SURFACE_STILL_MAX_VIB_MG {
            "still"
        } else {
            "smooth"
        };
        Some(ConsoleSurfaceSnapshot {
            surface: surface.to_owned(),
            vib_rms_mg: imu.vib_rms_mg,
            vib_ema_mg: vib_ema_rounded,
            rough_streak_ms: self.rough_streak_ms,
            rough_transitions: self.rough_transitions,
            rough_active,
            age_ms,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum GroundRestMode {
    ImuAndTof,
    DualTofOnly,
}

#[derive(Clone, Debug, Serialize)]
pub(super) struct TofGroundClearance {
    pub grounded: bool,
    pub reason: &'static str,
    pub front_configured: bool,
    pub rear_configured: bool,
    pub front_available: bool,
    pub rear_available: bool,
    pub front_age_ms: Option<u64>,
    pub rear_age_ms: Option<u64>,
    pub front_floor_points: usize,
    pub rear_floor_points: usize,
    pub front_drop_points: usize,
    pub rear_drop_points: usize,
    pub front_post_lift: bool,
    pub rear_post_lift: bool,
}

#[derive(Clone, Debug, Serialize)]
pub(super) struct LiftAckDiagnostics {
    pub acknowledged: bool,
    pub reason: &'static str,
    pub lift_event_id: Option<u64>,
    pub tof_clearance: TofGroundClearance,
}

/// Persistent lift safety interlock shared across console IMU and dual-ToF detectors,
/// owned directly by `HubState` so motion blocking, SLAM suppression, and `POST /stop`
/// acknowledgement behave identically with or without `--console`.
#[derive(Clone, Debug, Default)]
pub(super) struct LiftInterlockState {
    /// Latched when lifted during active motion; blocks motion until explicit operator STOP acknowledgement.
    pub latched: bool,
    /// Monotonic ID of the most recent lift cutout event (required for explicit HTTP acknowledgement).
    pub event_id: u64,
    /// Host monotonic timestamp of the most recent lift cutout.
    pub detected_mono_ms: Option<u64>,
    /// Earliest host monotonic timestamp at which an idle lift hold may clear once steady flat
    /// ground rest (`LIFT_GROUND_REST_MS`) is positively confirmed.
    pub hold_until_mono_ms: Option<u64>,
    /// Start of continuous upright stationary ground rest observed after an idle lift.
    pub ground_rest_since_mono_ms: Option<u64>,
    /// Most recent sample timestamp that advanced `ground_rest_since_mono_ms` (detects evidence gaps).
    ground_rest_last_sample_mono_ms: Option<u64>,
    /// Modality advancing continuous ground rest (prevents bridging across IMU <-> ToF-only transitions).
    ground_rest_mode: Option<GroundRestMode>,
    /// Total distinct lift episodes triggered across console IMU and dual-ToF detectors.
    pub count: u64,
    /// Last source that triggered the active lift episode.
    pub last_source: Option<String>,
    /// Temporal-coherence gate: both front and rear ToFs must publish drop-confirming frames strictly
    /// after this timestamp before promoting a raw dual-drop overlap into a confirmed lift.
    pub dual_tof_pending_after_mono_ms: Option<u64>,
    /// True while the current dual-ToF lift episode is active; rearmed immediately on ground clearance.
    pub dual_tof_episode_active: bool,
}

impl LiftInterlockState {
    /// Samples in the cutout's millisecond may have arrived before the stop.
    /// Require a later timestamp for both wheel telemetry and depth bursts.
    pub(super) fn after_last_cutout(&self, sample_ms: u64) -> bool {
        self.detected_mono_ms
            .is_none_or(|cutoff| sample_ms > cutoff)
    }

    pub fn is_airborne(&self) -> bool {
        self.latched || self.hold_until_mono_ms.is_some()
    }

    pub fn block_reason(&self) -> Option<String> {
        if self.latched {
            return Some(format!(
                "rover lifted during motion (lift_event_id={}); inspect and POST /stop with {{\"acknowledge_lift\":true,\"lift_event_id\":{}}} once stationary to resume",
                self.event_id, self.event_id
            ));
        }
        if self.hold_until_mono_ms.is_some() {
            return Some(format!(
                "rover recently lifted (lift_event_id={}); waiting for steady flat ground rest or POST /stop acknowledgement",
                self.event_id
            ));
        }
        None
    }

    pub fn reset_ground_rest(&mut self) {
        self.ground_rest_since_mono_ms = None;
        self.ground_rest_last_sample_mono_ms = None;
        self.ground_rest_mode = None;
    }

    /// Advance continuous ground-rest tracking for an idle (non-latched) lift hold.
    /// Returns `true` once `hold_until_mono_ms` has passed AND continuous unbroken ground rest
    /// has been observed for at least `LIFT_GROUND_REST_MS` without modality switches or gaps.
    pub fn advance_ground_rest(
        &mut self,
        now_ms: u64,
        mode: GroundRestMode,
        max_gap_ms: u64,
    ) -> bool {
        let Some(hold_until) = self.hold_until_mono_ms else {
            return false;
        };
        if self.latched {
            return false;
        }
        let discontinuity = self.ground_rest_mode != Some(mode)
            || self
                .ground_rest_last_sample_mono_ms
                .is_some_and(|prev| now_ms.saturating_sub(prev) > max_gap_ms);
        if discontinuity {
            self.ground_rest_since_mono_ms = None;
        }
        self.ground_rest_mode = Some(mode);
        self.ground_rest_last_sample_mono_ms = Some(now_ms);
        let rest_since = *self.ground_rest_since_mono_ms.get_or_insert(now_ms);
        now_ms >= hold_until && now_ms.saturating_sub(rest_since) >= LIFT_GROUND_REST_MS
    }

    pub fn clear_interlock(&mut self) -> bool {
        let had_any = self.latched
            || self.hold_until_mono_ms.is_some()
            || self.ground_rest_since_mono_ms.is_some()
            || self.dual_tof_episode_active
            || self.dual_tof_pending_after_mono_ms.is_some();
        self.latched = false;
        self.hold_until_mono_ms = None;
        self.reset_ground_rest();
        // Rearm immediately once ground placement & clearance are confirmed so a second moving
        // lift shortly after resuming motion always receives a fresh event_id and latch.
        self.dual_tof_episode_active = false;
        self.dual_tof_pending_after_mono_ms = None;
        had_any
    }
}

/// Persistent console bridge state held inside `HubState` when `--console` is configured.
pub struct ConsoleState {
    pub device_spec: String,
    pub resolved_path: Option<String>,
    pub connected: bool,
    pub session_ready: bool,
    pub simulated_transport: bool,
    pub fw: Option<String>,
    pub bump_escalation: bool,
    pub canvas_capable: bool,
    pub canvas_width: u16,
    pub canvas_height: u16,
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
    pub bump_count: u64,
    pub bump_reflex_count: u64,
    surface: ConsoleSurfaceTracker,
    pub override_state: Option<ConsoleOverride>,
    pub pending_charge_alert: Option<PendingChargeAlert>,
    pub pending_charge_chime: Option<String>,
    pub charge_alert_banner: Option<ChargeAlertBanner>,
    pub active_canvas: Option<ConsoleCanvasState>,
    pub next_canvas_id: u32,
    pub canvas_tx_chunks: VecDeque<CanvasTxItem>,
    pub canvas_inflight: Option<CanvasInflightAck>,
    pub canvas_retry_count: u8,
    pub last_canvas_ack: Option<(u32, bool)>,
    pub pending_cmds: VecDeque<String>,
    pub recent_events: VecDeque<ConsoleEventRecord>,
    pub next_event_seq: u64,
    pub dirty: bool,
}

impl ConsoleState {
    pub fn new(device_spec: String) -> Self {
        let simulated_transport = normalize_device_path(&device_spec)
            .as_deref()
            .is_some_and(is_pty_path);
        Self {
            device_spec,
            resolved_path: None,
            connected: false,
            session_ready: false,
            simulated_transport,
            fw: None,
            bump_escalation: false,
            canvas_capable: false,
            canvas_width: CONSOLE_CANVAS_W as u16,
            canvas_height: CONSOLE_CANVAS_H as u16,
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
            bump_count: 0,
            bump_reflex_count: 0,
            surface: ConsoleSurfaceTracker::default(),
            override_state: None,
            pending_charge_alert: None,
            pending_charge_chime: None,
            charge_alert_banner: None,
            active_canvas: None,
            next_canvas_id: 1,
            canvas_tx_chunks: VecDeque::new(),
            canvas_inflight: None,
            canvas_retry_count: 0,
            last_canvas_ack: None,
            pending_cmds: VecDeque::new(),
            recent_events: VecDeque::new(),
            next_event_seq: 1,
            dirty: true,
        }
    }

    pub(super) fn invalidate_imu_session(&mut self) {
        self.last_imu = None;
        self.surface.reset_transient();
    }

    pub fn surface_snapshot(&self, now_ms: u64) -> Option<ConsoleSurfaceSnapshot> {
        self.surface.snapshot(now_ms, self.last_imu.as_ref())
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

    pub fn expire_canvas(&mut self, now: Instant) {
        if self
            .active_canvas
            .as_ref()
            .is_some_and(|cv| cv.is_expired(now))
        {
            self.active_canvas = None;
            self.canvas_tx_chunks.clear();
            self.canvas_inflight = None;
            self.canvas_retry_count = 0;
            self.last_canvas_ack = None;
            if self.canvas_capable {
                self.canvas_tx_chunks.push_back(CanvasTxItem::Clear);
            }
            if self.page == "canvas" {
                self.page = "face".to_owned();
            }
            self.dirty = true;
        }
    }

    fn reset_canvas_session_state(&mut self) {
        self.canvas_tx_chunks.clear();
        self.canvas_inflight = None;
        self.canvas_retry_count = 0;
        self.last_canvas_ack = None;
    }

    fn queue_active_canvas_upload(&mut self) {
        self.canvas_tx_chunks.clear();
        self.canvas_inflight = None;
        self.last_canvas_ack = None;
        if !self.canvas_capable {
            return;
        }
        if let Some(ref cv) = self.active_canvas {
            for item in encode_canvas_wire_frames(cv) {
                self.canvas_tx_chunks.push_back(item);
            }
            self.dirty = true;
        }
    }

    fn reconcile_canvas_on_capable_handshake(&mut self, now: Instant) {
        self.reset_canvas_session_state();
        self.expire_canvas(now);
        if self.canvas_capable {
            if self.active_canvas.is_some() {
                self.queue_active_canvas_upload();
            } else {
                // Always clear device SRAM on reconnect when host has no active canvas so
                // expired or cleared images from a prior session never linger indefinitely.
                self.canvas_tx_chunks.clear();
                self.canvas_tx_chunks.push_back(CanvasTxItem::Clear);
            }
        } else if self.page == "canvas" {
            self.page = "face".to_owned();
        }
    }

    pub fn handle_canvas_delivery_failure(&mut self, failed_id: u32, now: Instant) {
        self.canvas_inflight = None;
        self.expire_canvas(now);
        let still_current = self
            .active_canvas
            .as_ref()
            .is_some_and(|cv| cv.id == failed_id);
        if !still_current {
            return;
        }
        if self.canvas_capable && self.canvas_retry_count < CANVAS_MAX_RETRIES {
            self.canvas_retry_count += 1;
            log::warn(
                "console",
                &format!(
                    "retrying console canvas upload id={failed_id} (attempt {}/{})",
                    self.canvas_retry_count + 1,
                    CANVAS_MAX_RETRIES + 1
                ),
            );
            self.queue_active_canvas_upload();
        } else {
            self.canvas_tx_chunks.clear();
            self.last_canvas_ack = Some((failed_id, false));
            log::warn(
                "console",
                &format!("console canvas upload failed permanently for id={failed_id}"),
            );
        }
    }

    /// Pop the next flow-controlled canvas NDJSON frame ready for USB transmission.
    /// Returns `None` while waiting for a window checkpoint or commit ACK (retrying on timeout).
    pub fn pop_next_canvas_wire_frame(&mut self, now: Instant) -> Option<String> {
        self.expire_canvas(now);
        if let Some(ref inflight) = self.canvas_inflight {
            if now.saturating_duration_since(inflight.sent_at) >= CANVAS_ACK_TIMEOUT {
                let id = inflight.canvas_id;
                self.handle_canvas_delivery_failure(id, now);
            } else {
                return None;
            }
        }
        if !self.canvas_capable {
            return None;
        }
        while let Some(item) = self.canvas_tx_chunks.pop_front() {
            match item {
                CanvasTxItem::Clear => return Some("{\"cmd\":\"canvas_clear\"}\n".to_owned()),
                CanvasTxItem::Begin(line) => return Some(line),
                CanvasTxItem::Chunk {
                    line,
                    canvas_id,
                    expect_ack_off,
                } => {
                    if self
                        .active_canvas
                        .as_ref()
                        .is_none_or(|cv| cv.id != canvas_id)
                    {
                        continue;
                    }
                    if expect_ack_off.is_some() {
                        self.canvas_inflight = Some(CanvasInflightAck {
                            canvas_id,
                            expect_chunk_off: expect_ack_off,
                            sent_at: now,
                        });
                    }
                    return Some(line);
                }
                CanvasTxItem::Commit { canvas_id } => {
                    let Some(cv) = self.active_canvas.as_ref().filter(|cv| cv.id == canvas_id)
                    else {
                        continue;
                    };
                    // Serialize `show` from LIVE state right before transmission so HTTP or
                    // physical page changes made mid-upload always take effect atomically.
                    let show = cv.show;
                    self.canvas_inflight = Some(CanvasInflightAck {
                        canvas_id,
                        expect_chunk_off: None,
                        sent_at: now,
                    });
                    return Some(format!(
                        "{{\"cmd\":\"canvas_commit\",\"id\":{canvas_id},\"show\":{show}}}\n"
                    ));
                }
            }
        }
        None
    }

    fn apply_page_navigation(&mut self, new_page: &str) {
        self.page = new_page.to_owned();
        if new_page != "canvas"
            && let Some(ref mut cv) = self.active_canvas
        {
            cv.show = false;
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

    /// Queue a one-shot "I'm charged!" chime + banner for the 1.69" console.
    /// Delivers immediately when `connected && session_ready`, or right after the next
    /// boot/pong handshake (e.g. ~2 s after waking USB VBUS from standby).
    pub fn trigger_charge_alert(&mut self, soc_pct: u8, target_pct: u8, now: Instant) {
        self.pending_charge_alert = Some(PendingChargeAlert {
            soc_pct,
            target_pct,
            expires_at: now + Duration::from_secs(30),
        });
        self.deliver_pending_charge_alert(now);
    }

    pub fn clear_charge_alert(&mut self) {
        let had_state = self.pending_charge_alert.is_some()
            || self.pending_charge_chime.is_some()
            || self.charge_alert_banner.is_some();
        self.pending_charge_alert = None;
        self.pending_charge_chime = None;
        self.charge_alert_banner = None;
        if had_state {
            self.dirty = true;
        }
    }

    pub fn expire_charge_alert_banner(&mut self, now: Instant) {
        if self
            .charge_alert_banner
            .is_some_and(|b| now >= b.expires_at)
        {
            self.charge_alert_banner = None;
            self.dirty = true;
        }
    }

    pub fn deliver_pending_charge_alert(&mut self, now: Instant) {
        let Some(alert) = self.pending_charge_alert else {
            return;
        };
        if now >= alert.expires_at {
            self.pending_charge_alert = None;
            return;
        }
        if !(self.connected && self.session_ready) {
            return;
        }
        self.pending_charge_alert = None;
        self.pending_charge_chime = Some("{\"voice\":\"happy\"}\n".to_owned());
        self.charge_alert_banner = Some(ChargeAlertBanner {
            soc_pct: alert.soc_pct,
            target_pct: alert.target_pct,
            expires_at: now + Duration::from_secs(60),
        });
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

    pub fn status_json(&mut self, now_ms: u64, lift: &LiftInterlockState) -> Value {
        self.status_json_with_display(now_ms, lift, None, false, None)
    }

    pub fn status_json_with_display(
        &mut self,
        now_ms: u64,
        lift: &LiftInterlockState,
        display: Option<Value>,
        include_canvas_pixels: bool,
        standby_usb_off: Option<bool>,
    ) -> Value {
        let now = Instant::now();
        self.expire_override(now);
        self.expire_charge_alert_banner(now);
        self.expire_canvas(now);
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
        let canvas_json = self.active_canvas.as_ref().map(|cv| {
            let expires_in_s = cv.expires_at.map(|exp| {
                (exp.saturating_duration_since(now).as_secs_f64() * 10.0).round() / 10.0
            });
            let ack_ok = self
                .last_canvas_ack
                .filter(|(id, _)| *id == cv.id)
                .map(|(_, ok)| ok);
            let mut obj = json!({
                "id": cv.id,
                "title": cv.title,
                "subtitle": cv.subtitle,
                "source": cv.source,
                "show": cv.show,
                "expires_in_s": expires_in_s,
                "ack_ok": ack_ok,
            });
            if include_canvas_pixels && let Some(map) = obj.as_object_mut() {
                map.insert("palette_rgb565".into(), json!(cv.palette_rgb565));
                map.insert(
                    "pixels_b64".into(),
                    json!(crate::oled_pixel::base64_encode(cv.pixels.as_slice())),
                );
            }
            obj
        });
        let recent: Vec<&ConsoleEventRecord> = self.recent_events.iter().rev().take(20).collect();
        let surface = self.surface_snapshot(now_ms);
        let lift_hold_active = lift.hold_until_mono_ms.is_some();
        let mut out = json!({
            "enabled": true,
            "connected": self.connected,
            "session_ready": self.session_ready,
            "device": self.device_spec,
            "resolved_path": self.resolved_path,
            "fw": self.fw,
            "canvas_capable": self.canvas_capable,
            "canvas_size": [self.canvas_width, self.canvas_height],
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
            "lift_latched": lift.latched,
            "lift_event_id": (lift.event_id > 0).then_some(lift.event_id),
            "lift_hold_active": lift_hold_active,
            "lift_count": lift.count,
            "bump_count": self.bump_count,
            "bump_reflex_count": self.bump_reflex_count,
            "surface": surface,
            "imu": imu_json,
            "override": ov_json,
            "canvas": canvas_json,
            "diag": self.last_diag,
            "recent_events": recent,
        });
        if let Some(map) = out.as_object_mut() {
            if let Some(disp) = display {
                map.insert("display".into(), disp);
            }
            if let Some(usb_off) = standby_usb_off {
                map.insert("standby_usb_off".into(), json!(usb_off));
            }
        }
        out
    }

    pub fn apply_http_request(
        &mut self,
        req: ConsoleHttpBody,
        now_ms: u64,
        lift: &LiftInterlockState,
    ) -> (u16, Value) {
        let now = Instant::now();
        self.expire_override(now);
        self.expire_charge_alert_banner(now);
        self.expire_canvas(now);

        // Validate ALL fields before mutating any state (including `clear`) so invalid payloads
        // are completely atomic and never erase an existing override.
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
                if lower == "canvas" && self.connected && self.session_ready && !self.canvas_capable
                {
                    return (
                        400,
                        json!({"error": "connected console firmware does not support canvas page"}),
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
            && !(10..=100).contains(&bl)
        {
            return (400, json!({"error": "bl must be in 10..=100"}));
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
            && (!(150..=5_000).contains(&hz) || !(10..=500).contains(&ms))
        {
            return (
                400,
                json!({"error": "beep must be [hz(150..=5000), ms(10..=500)]"}),
            );
        }
        if let Some(ch) = req.chirp
            && (!(150..=5_000).contains(&ch[0])
                || !(150..=5_000).contains(&ch[1])
                || !(10..=600).contains(&ch[2])
                || !(2..=45).contains(&ch[3])
                || !(0..=60).contains(&ch[4])
                || !(0..=25).contains(&ch[5]))
        {
            return (
                400,
                json!({
                    "error": "chirp must be [start_hz(150..=5000), end_hz(150..=5000), dur_ms(10..=600), duty_pct(2..=45), vib_hz(0..=60), vib_pct(0..=25)]"
                }),
            );
        }

        // Normalize string fields to exact firmware capacities so HTTP reports effective device values.
        let pill = req
            .pill
            .as_deref()
            .map(|s| sanitize_ascii(s, CONSOLE_PILL_MAX_CHARS).to_ascii_uppercase())
            .filter(|s| !s.is_empty());
        let txt = req
            .txt
            .as_deref()
            .or(req.thought.as_deref())
            .map(|s| sanitize_ascii(s, CONSOLE_THOUGHT_MAX_CHARS))
            .filter(|s| !s.is_empty());
        let speak = req
            .speak
            .as_deref()
            .map(|s| sanitize_ascii(s, CONSOLE_SPEAK_MAX_CHARS))
            .filter(|s| !s.is_empty());
        let gaze = req
            .gaze
            .map(|[gx, gy]| [gx.clamp(-100, 100) as i8, gy.clamp(-100, 100) as i8]);

        // Validate optional color canvas payload completely before mutating any state.
        let validated_canvas = match req.canvas {
            Some(ref cv) => {
                match validate_console_canvas_body(cv, req.source.as_deref(), req.ttl_s, now) {
                    Ok(parsed) => Some(parsed),
                    Err(msg) => return (400, json!({"error": msg})),
                }
            }
            None => None,
        };

        // Commit state changes atomically after validation succeeds.
        let mut cleared = false;
        let mut canvas_cleared = false;
        if req.clear == Some(true) {
            self.override_state = None;
            self.dirty = true;
            cleared = true;
        }
        if req.clear == Some(true) || req.clear_canvas == Some(true) {
            let had_canvas = self.active_canvas.is_some();
            self.active_canvas = None;
            self.reset_canvas_session_state();
            if self.canvas_capable && (had_canvas || req.clear_canvas == Some(true)) {
                // Idempotent clear: explicit clear_canvas transmits even when host cache is empty.
                self.canvas_tx_chunks.push_back(CanvasTxItem::Clear);
                self.dirty = true;
            }
            if self.page == "canvas" && page.is_none() {
                self.page = "face".to_owned();
                self.dirty = true;
            }
            if req.clear_canvas == Some(true) {
                cleared = true;
                canvas_cleared = true;
            }
        }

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
        if let Some(ref p) = page {
            self.apply_page_navigation(p);
            cmd.insert("page".into(), json!(p));
        }
        if let Some(mut cv) = validated_canvas {
            let id = self.next_canvas_id;
            self.next_canvas_id = self.next_canvas_id.wrapping_add(1).max(1);
            cv.id = id;
            if page.is_some() && page.as_deref() != Some("canvas") {
                cv.show = false;
            }
            if cv.show && self.canvas_capable {
                self.page = "canvas".to_owned();
            }
            self.canvas_retry_count = 0;
            self.active_canvas = Some(cv);
            self.queue_active_canvas_upload();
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
            cmd.insert("chirp".into(), json!(ch));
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

        let mut resp = self.status_json(now_ms, lift);
        if cleared {
            resp["cleared"] = json!(true);
        }
        if canvas_cleared {
            resp["canvas_cleared"] = json!(true);
        }
        (200, resp)
    }
}

fn decode_packbits_exact(src: &[u8], expected_len: usize) -> Option<Vec<u8>> {
    let mut out = Vec::with_capacity(expected_len);
    let mut i = 0usize;
    while i < src.len() {
        let ctrl = src[i];
        i += 1;
        if ctrl < 128 {
            let run = usize::from(ctrl) + 1;
            if i + run > src.len() || out.len() + run > expected_len {
                return None;
            }
            out.extend_from_slice(&src[i..i + run]);
            i += run;
        } else if ctrl > 128 {
            let run = 257usize - usize::from(ctrl);
            if i >= src.len() || out.len() + run > expected_len {
                return None;
            }
            out.resize(out.len() + run, src[i]);
            i += 1;
        }
    }
    (out.len() == expected_len).then_some(out)
}

fn encode_packbits_chunk(src: &[u8], max_encoded: usize) -> (Vec<u8>, usize) {
    let mut out = Vec::with_capacity(max_encoded.min(src.len() + 2));
    let mut i = 0usize;
    while i < src.len() {
        let mut run = 1usize;
        while i + run < src.len() && src[i + run] == src[i] && run < 128 {
            run += 1;
        }
        if run >= 3 {
            if out.len() + 2 > max_encoded {
                break;
            }
            out.push((257usize - run) as u8);
            out.push(src[i]);
            i += run;
            continue;
        }
        if out.len() + 2 > max_encoded {
            break;
        }
        let max_lit = (max_encoded - out.len() - 1).min(128);
        let lit_start = i;
        let mut lit_len = 0usize;
        while i < src.len() && lit_len < max_lit {
            if i + 2 < src.len() && src[i] == src[i + 1] && src[i] == src[i + 2] {
                break;
            }
            i += 1;
            lit_len += 1;
        }
        if lit_len == 0 {
            // Remaining starts with a 3+ run that didn't fit above, or single byte.
            break;
        }
        out.push((lit_len - 1) as u8);
        out.extend_from_slice(&src[lit_start..lit_start + lit_len]);
    }
    (out, i)
}

fn validate_console_canvas_body(
    cv: &ConsoleCanvasHttpBody,
    outer_source: Option<&str>,
    outer_ttl_s: Option<f64>,
    now: Instant,
) -> Result<ConsoleCanvasState, String> {
    if cv.palette_rgb565.len() != CONSOLE_CANVAS_PALETTE_COLORS {
        return Err(format!(
            "canvas.palette_rgb565 must contain exactly {CONSOLE_CANVAS_PALETTE_COLORS} RGB565 u16 colors"
        ));
    }
    let mut palette_rgb565 = [0u16; CONSOLE_CANVAS_PALETTE_COLORS];
    palette_rgb565.copy_from_slice(&cv.palette_rgb565);

    let decoded = match (&cv.pixels_b64, &cv.pixels_rle_b64) {
        (Some(raw_b64), None) => {
            let bytes = crate::oled_pixel::base64_decode(raw_b64.trim())
                .ok_or_else(|| "canvas.pixels_b64 is not valid base64".to_owned())?;
            if bytes.len() != CONSOLE_CANVAS_BYTES {
                return Err(format!(
                    "canvas.pixels_b64 must decode to exactly {CONSOLE_CANVAS_BYTES} bytes (got {})",
                    bytes.len()
                ));
            }
            bytes
        }
        (None, Some(rle_b64)) => {
            let packed = crate::oled_pixel::base64_decode(rle_b64.trim())
                .ok_or_else(|| "canvas.pixels_rle_b64 is not valid base64".to_owned())?;
            decode_packbits_exact(&packed, CONSOLE_CANVAS_BYTES).ok_or_else(|| {
                format!(
                    "canvas.pixels_rle_b64 failed PackBits-RLE decode to {CONSOLE_CANVAS_BYTES} bytes"
                )
            })?
        }
        (Some(_), Some(_)) => {
            return Err("canvas must specify only one of pixels_b64 or pixels_rle_b64".to_owned());
        }
        (None, None) => {
            return Err("canvas requires pixels_b64 or pixels_rle_b64".to_owned());
        }
    };

    let mut pixels = Box::new([0u8; CONSOLE_CANVAS_BYTES]);
    pixels.copy_from_slice(&decoded);

    let source = cv
        .source
        .as_deref()
        .or(outer_source)
        .map(|s| sanitize_ascii(s, 24))
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "operator".to_owned());

    let default_ttl = if source == "activity" {
        DEFAULT_CANVAS_ACTIVITY_TTL_S
    } else {
        DEFAULT_CANVAS_LLM_TTL_S
    };
    let ttl_s = cv.ttl_s.or(outer_ttl_s).unwrap_or(default_ttl);
    if !ttl_s.is_finite() || !(0.0..=3600.0).contains(&ttl_s) {
        return Err("canvas.ttl_s must be in 0..=3600".to_owned());
    }
    let expires_at = (ttl_s > 0.0).then(|| now + Duration::from_secs_f64(ttl_s));

    let title = cv
        .title
        .as_deref()
        .map(|s| sanitize_ascii(s, CONSOLE_CANVAS_TITLE_MAX_CHARS).to_ascii_uppercase())
        .unwrap_or_default();
    let subtitle = cv
        .subtitle
        .as_deref()
        .map(|s| sanitize_ascii(s, CONSOLE_CANVAS_SUB_MAX_CHARS))
        .unwrap_or_default();

    Ok(ConsoleCanvasState {
        id: 0,
        title,
        subtitle,
        palette_rgb565,
        pixels,
        show: cv.show.unwrap_or(true),
        source,
        expires_at,
    })
}

fn encode_canvas_wire_frames(cv: &ConsoleCanvasState) -> Vec<CanvasTxItem> {
    let mut frames = Vec::new();
    let mut pal_hex = String::with_capacity(CONSOLE_CANVAS_PALETTE_COLORS * 4);
    for &c in &cv.palette_rgb565 {
        use std::fmt::Write as _;
        let _ = write!(&mut pal_hex, "{c:04X}");
    }
    let mut begin = json!({
        "cmd": "canvas_begin",
        "id": cv.id,
        "w": CONSOLE_CANVAS_W,
        "h": CONSOLE_CANVAS_H,
        "pal": pal_hex,
    });
    if let Some(obj) = begin.as_object_mut() {
        if !cv.title.is_empty() {
            obj.insert("title".into(), json!(cv.title));
        }
        if !cv.subtitle.is_empty() {
            obj.insert("sub".into(), json!(cv.subtitle));
        }
    }
    if let Ok(mut s) = serde_json::to_string(&begin) {
        s.push('\n');
        frames.push(CanvasTxItem::Begin(s));
    }

    let mut off = 0usize;
    let mut chunk_idx = 0usize;
    while off < CONSOLE_CANVAS_BYTES {
        let (packed, consumed) =
            encode_packbits_chunk(&cv.pixels[off..], CANVAS_CHUNK_MAX_ENCODED_BYTES);
        if consumed == 0 {
            break;
        }
        let next_off = off + consumed;
        let need_window_ack = next_off < CONSOLE_CANVAS_BYTES
            && (chunk_idx % CANVAS_ACK_WINDOW_CHUNKS == CANVAS_ACK_WINDOW_CHUNKS - 1);
        let b64 = crate::oled_pixel::base64_encode(&packed);
        let line = if need_window_ack {
            format!(
                "{{\"cmd\":\"canvas_chunk\",\"id\":{},\"off\":{off},\"rle\":\"{b64}\",\"ack\":true}}\n",
                cv.id
            )
        } else {
            format!(
                "{{\"cmd\":\"canvas_chunk\",\"id\":{},\"off\":{off},\"rle\":\"{b64}\"}}\n",
                cv.id
            )
        };
        frames.push(CanvasTxItem::Chunk {
            line,
            canvas_id: cv.id,
            expect_ack_off: need_window_ack.then_some(off as u32),
        });
        off = next_off;
        chunk_idx += 1;
    }

    frames.push(CanvasTxItem::Commit { canvas_id: cv.id });
    frames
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

#[cfg(target_os = "linux")]
fn collides_with_reserved(
    resolved: &Path,
    opened_rdev: Option<u64>,
    reserved_devs: &[String],
) -> Option<String> {
    let resolved_str = resolved.to_string_lossy();
    for r in reserved_devs {
        if r.is_empty() {
            continue;
        }
        if same_device_identity(&resolved_str, r) {
            return Some(r.clone());
        }
        if let Some(dev) = opened_rdev
            && fs::metadata(r).ok().map(|m| m.rdev()) == Some(dev)
        {
            return Some(r.clone());
        }
    }
    None
}

pub(super) fn validate_config(c: &DaemonConfig) -> io::Result<()> {
    let Some(dev) = c.console_dev.as_deref() else {
        return Ok(());
    };
    #[cfg(not(target_os = "linux"))]
    {
        let _ = dev;
        return Err(io::Error::new(
            io::ErrorKind::Unsupported,
            "the Mouse Console bridge requires Linux",
        ));
    }
    #[cfg(target_os = "linux")]
    {
        if dev == "auto" {
            return Ok(());
        }
        let Some(norm) = normalize_device_path(dev) else {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "expected a dedicated Mouse Console by-id device or auto",
            ));
        };
        // Restrict simulated PTY consoles strictly to replay mode so a synthetic bench
        // transport can never classify as live or invoke real host poweroff.
        let allow_pty = is_pty_path(&norm) && c.replay_bytes.is_some();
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
}

#[cfg(target_os = "linux")]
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
    fn open(spec: &str, reserved_devs: &[String]) -> io::Result<Self> {
        let resolved = resolve_device(spec)?;
        if let Some(other) = collides_with_reserved(&resolved, None, reserved_devs) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!(
                    "console device {} collides with reserved port {other}",
                    resolved.display()
                ),
            ));
        }
        let is_pty = normalize_device_path(&resolved.to_string_lossy())
            .as_deref()
            .is_some_and(is_pty_path);
        let file = File::options()
            .read(true)
            .write(true)
            .custom_flags(libc::O_NONBLOCK | libc::O_NOCTTY)
            .open(&resolved)?;

        let dev = file.metadata()?.rdev();
        if let Some(other) = collides_with_reserved(&resolved, Some(dev), reserved_devs) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!(
                    "console device {} collides with reserved port {other}",
                    resolved.display()
                ),
            ));
        }

        if !is_pty {
            // Verify actual open device identity via sysfs before writing anything.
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
                if libc::ioctl(fd, libc::TIOCMBIC, &dtr) < 0 {
                    return Err(io::Error::last_os_error());
                }
                thread::sleep(Duration::from_millis(90));
                if libc::tcflush(fd, libc::TCIOFLUSH) < 0 {
                    return Err(io::Error::last_os_error());
                }
                if libc::ioctl(fd, libc::TIOCMBIS, &dtr) < 0 {
                    return Err(io::Error::last_os_error());
                }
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

/// Lock-free, subprocess-free SoC temperature read so the console loop can never stall on
/// `vcgencmd` or host-metrics mutexes while polling for a physical touchscreen STOP.
#[cfg(target_os = "linux")]
fn read_cpu_temp_c() -> Option<f64> {
    let raw = fs::read_to_string("/sys/class/thermal/thermal_zone0/temp").ok()?;
    let milli: f64 = raw.trim().parse().ok()?;
    let c = milli / 1000.0;
    (c.is_finite() && (-40.0..=125.0).contains(&c)).then_some(c)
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
        let clean = sanitize_ascii(s, CONSOLE_THOUGHT_MAX_CHARS);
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
    let clean = sanitize_ascii(&joined, CONSOLE_THOUGHT_MAX_CHARS);
    (!clean.is_empty()).then_some(clean)
}

/// Synthesize a compact, <= 510-byte NDJSON state frame for the RP2040 console.
pub(super) fn build_telemetry_frame(hub: &mut HubState, cpu_temp_c: Option<f64>) -> String {
    let val = build_telemetry_value(hub, cpu_temp_c);
    let mut line = serde_json::to_string(&val).unwrap_or_else(|_| "{}".to_owned());
    line.push('\n');
    line
}

/// Build the structured live telemetry JSON object rendered by the 1.69" RP2040 console
/// (shared between USB NDJSON transmission and `GET /console` desktop display mirroring).
pub(super) fn build_telemetry_value(hub: &mut HubState, cpu_temp_c: Option<f64>) -> Value {
    let now = Instant::now();
    let now_ms = hub.mono_ms();
    let power = hub.power.snapshot();
    let on_charger = matches!(power.state, PowerState::Charging | PowerState::Full);
    let live_front = hub.world.live_front_hazard(now_ms);
    let live_rear = hub.world.live_rear_hazard(now_ms);
    let front_drop = live_front.available && !live_front.drop_points.is_empty();
    let rear_drop = live_rear.available && !live_rear.drop_points.is_empty();
    let active_oled = hub
        .oled_override
        .as_ref()
        .filter(|ov| !ov.is_expired(now))
        .cloned();
    let active_console = hub.console.as_mut().and_then(|c| {
        c.expire_override(now);
        c.override_state.clone()
    });
    let active_charge_banner = hub.console.as_mut().and_then(|c| {
        c.expire_charge_alert_banner(now);
        c.charge_alert_banner
    });

    // Mood & pill priority: safety/shutdown > lift > drop > critical/low battery > override > live activity.
    let lifted = hub.lift.is_airborne() || hub.is_dual_tof_drop_confirmed_at(now_ms);
    let supports_lifted_field = hub.console.as_ref().is_some_and(|c| c.bump_escalation);
    let (mood, pill) = if hub.operator_shutdown_initiated {
        ("sleepy".to_owned(), "POWER OFF".to_owned())
    } else if lifted {
        ("surprised".to_owned(), "LIFTED!".to_owned())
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
    } else if active_charge_banner.is_some()
        || (power.state == PowerState::Charging && power.charge_alert_reached)
    {
        ("happy".to_owned(), "CHARGED".to_owned())
    } else if power.state == PowerState::Charging {
        ("charging".to_owned(), "CHARGING".to_owned())
    } else if power.state == PowerState::Full {
        ("happy".to_owned(), "FULL".to_owned())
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

    let charge_banner_txt = active_charge_banner.map(|b| {
        if b.soc_pct >= b.target_pct {
            format!(
                "{}% charged (target {}%) - ready to unplug!",
                b.soc_pct, b.target_pct
            )
        } else {
            format!("{}% charged (pack full) - ready to unplug!", b.soc_pct)
        }
    });
    let txt = active_console
        .as_ref()
        .and_then(|c| c.txt.clone())
        .or(charge_banner_txt)
        .or_else(|| active_oled.as_ref().and_then(extract_oled_thought))
        .or_else(|| {
            hub.chat_history.back().and_then(|entry| {
                entry
                    .answer
                    .as_deref()
                    .or(entry.scene_summary.as_deref())
                    .map(|s| sanitize_ascii(s, CONSOLE_THOUGHT_MAX_CHARS))
                    .filter(|s| !s.is_empty())
            })
        })
        .unwrap_or_default();

    let mut obj = serde_json::Map::new();
    obj.insert("mood".into(), json!(mood));
    obj.insert(
        "pill".into(),
        json!(sanitize_ascii(&pill, CONSOLE_PILL_MAX_CHARS).to_ascii_uppercase()),
    );
    obj.insert("lifted".into(), json!(lifted));
    obj.insert("shutdown".into(), json!(hub.operator_shutdown_initiated));

    if power.v_volts > 0.5 && power.v_volts.is_finite() {
        let mv = (power.v_volts * 1000.0).round().clamp(0.0, 30_000.0) as u32;
        let soc = power.soc_pct.round().clamp(0.0, 100.0) as i32;
        obj.insert("batt_mv".into(), json!(mv));
        obj.insert("soc".into(), json!(soc));
    }
    // Fail-safe tether reporting: unknown tether never renders as FREE. Older firmware skips
    // `t_ok:false` and displays TETHERED; updated firmware displays TETHER?.
    let tether_unknown = !on_charger && power.tether_state == TetherState::Unknown;
    obj.insert("chg".into(), json!(on_charger));
    obj.insert(
        "tether".into(),
        json!(on_charger || power.tether_state != TetherState::Disconnected),
    );
    if tether_unknown {
        obj.insert("t_ok".into(), json!(false));
    }
    if let Some(temp) = cpu_temp_c.filter(|t| t.is_finite()) {
        obj.insert(
            "temp_c".into(),
            json!(temp.round().clamp(-40.0, 125.0) as i32),
        );
    }
    // Always emit `gaze` so expired/cleared overrides immediately reset eye position on device.
    obj.insert(
        "gaze".into(),
        json!(
            active_console
                .as_ref()
                .and_then(|c| c.gaze)
                .unwrap_or([0, 0])
        ),
    );
    if live_front.available {
        let f_mm = live_front
            .nearest_low_m
            .map(|m| (f64::from(m) * 1000.0).round().clamp(0.0, 4000.0) as u16)
            .unwrap_or(0);
        obj.insert("f_mm".into(), json!(f_mm));
        // Firmware 0.2+ (`esc:true`) understands `lifted:true` and keeps raw drop markers on
        // Radar while rendering `LIFTED!` on Face. Legacy 0.1 firmware lets `f_drop`/`r_drop`
        // override the Face pill with `DROP ALERT`, so suppress them while lifted on legacy 0.1.
        obj.insert(
            "f_drop".into(),
            json!(front_drop && (!lifted || supports_lifted_field)),
        );
        obj.insert("ftof".into(), json!(tof_bands_from_hazard(&live_front)));
    } else {
        obj.insert("f_ok".into(), json!(false));
    }
    if live_rear.available {
        let r_mm = live_rear
            .nearest_low_m
            .map(|m| (f64::from(m) * 1000.0).round().clamp(0.0, 4000.0) as u16)
            .unwrap_or(0);
        obj.insert("r_mm".into(), json!(r_mm));
        obj.insert(
            "r_drop".into(),
            json!(rear_drop && (!lifted || supports_lifted_field)),
        );
        obj.insert("rtof".into(), json!(tof_bands_from_hazard(&live_rear)));
    } else {
        obj.insert("r_ok".into(), json!(false));
    }
    let scan_fresh = hub
        .last_scan_mono_ms
        .is_some_and(|m| now_ms.saturating_sub(m) <= LIDAR_FRESH_MS);
    if scan_fresh && let Some(oct) = octants_from_sectors(&hub.world.point().sectors()) {
        obj.insert("oct".into(), json!(oct));
    } else {
        obj.insert("oct".into(), json!([0, 0, 0, 0, 0, 0, 0, 0]));
        obj.insert("l_ok".into(), json!(false));
    }

    // Always emit `txt` (including "" on clear/expiry) while fitting within firmware's 512-byte RX buffer.
    let mut t = txt;
    loop {
        obj.insert("txt".into(), json!(t));
        if let Ok(line) = serde_json::to_string(&Value::Object(obj.clone()))
            && line.len() <= MAX_TX_LINE_BYTES
        {
            return Value::Object(obj);
        }
        if t.is_empty() {
            break;
        }
        let next_len = t.len().saturating_sub(16);
        t.truncate(next_len);
        while t.ends_with(' ') {
            t.pop();
        }
    }

    Value::Object(obj)
}

pub(super) enum DeferredConsoleAction {
    None,
    ShutdownHook(SafeShutdownHook, String),
    ShutdownLiveSpawn,
}

/// Side effects deferred out of `hub.lock()` after processing an incoming console line.
pub(super) struct IncomingOutcome {
    pub shutdown: DeferredConsoleAction,
    pub power_io: PendingPowerIo,
}

impl IncomingOutcome {
    fn none() -> Self {
        Self {
            shutdown: DeferredConsoleAction::None,
            power_io: PendingPowerIo::default(),
        }
    }
}

#[cfg(target_os = "linux")]
fn spawn_console_shutdown(
    action: DeferredConsoleAction,
    hub: &Arc<Mutex<HubState>>,
    camera: &Arc<CameraStream>,
) {
    match action {
        DeferredConsoleAction::None => {}
        DeferredConsoleAction::ShutdownHook(hook, detail) => {
            camera.force_stop();
            let standby = hub.lock().ok().map(|g| Arc::clone(&g.standby));
            let poweroff_gen = standby.as_ref().map(|sb| sb.begin_host_poweroff());
            if let Err(err) = hook(&detail) {
                if let Ok(mut g) = hub.lock() {
                    g.report_operator_shutdown_failure(&err);
                }
                if let (Some(sb), Some(attempt_gen)) = (&standby, poweroff_gen) {
                    let _ = sb.cancel_host_poweroff(attempt_gen);
                }
            }
        }
        DeferredConsoleAction::ShutdownLiveSpawn => {
            camera.force_stop();
            let standby = hub.lock().ok().map(|g| Arc::clone(&g.standby));
            let poweroff_gen = standby.as_ref().map(|sb| sb.begin_host_poweroff());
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
                    if let (Some(sb), Some(attempt_gen)) = (&standby, poweroff_gen) {
                        let _ = sb.cancel_host_poweroff(attempt_gen);
                    }
                }
            });
        }
    }
}

/// Apply one decoded NDJSON line from the RP2040 console into `HubState`.
/// Returns deferred shutdown + power disk I/O so blocking calls never run under `hub.lock()`.
pub(super) fn handle_incoming_line(hub: &mut HubState, line: &str) -> IncomingOutcome {
    let trimmed = line.trim();
    if trimmed.is_empty() {
        return IncomingOutcome::none();
    }
    let now_ms = hub.mono_ms();
    let unix_s = now_unix_s();

    let parsed: Value = match serde_json::from_str(trimmed) {
        Ok(v) => v,
        Err(_) => {
            if let Some(ref mut c) = hub.console {
                c.rx_errors += 1;
            }
            return IncomingOutcome::none();
        }
    };

    let Some(ev_name) = parsed.get("ev").and_then(Value::as_str) else {
        if let Some(ref mut c) = hub.console {
            c.rx_errors += 1;
        }
        return IncomingOutcome::none();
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
            let bump_escalation = parsed.get("esc").and_then(Value::as_bool).unwrap_or(false);
            let canvas_capable = parsed
                .get("canvas")
                .and_then(Value::as_bool)
                .unwrap_or(false);
            let cw = parsed
                .get("cw")
                .and_then(Value::as_u64)
                .and_then(|v| u16::try_from(v).ok())
                .filter(|&v| v > 0);
            let ch = parsed
                .get("ch")
                .and_then(Value::as_u64)
                .and_then(|v| u16::try_from(v).ok())
                .filter(|&v| v > 0);
            if let Some(ref mut c) = hub.console {
                c.fw = fw.clone();
                c.bump_escalation = bump_escalation;
                c.canvas_capable = canvas_capable;
                if let Some(w) = cw {
                    c.canvas_width = w;
                }
                if let Some(h) = ch {
                    c.canvas_height = h;
                }
                c.imu_ok = imu_ok;
                c.imu_addr = imu_addr;
                c.session_ready = true;
                c.reconcile_canvas_on_capable_handshake(Instant::now());
                if !hub.operator_shutdown_initiated {
                    c.deliver_pending_charge_alert(Instant::now());
                }
                c.dirty = true;
            }
            hub.invalidate_console_imu_session();
            log::info(
                "console",
                &format!(
                    "console boot fw={} imu={} addr={} canvas={}",
                    fw.as_deref().unwrap_or("?"),
                    imu_ok,
                    imu_addr
                        .map(|a| format!("0x{a:02x}"))
                        .unwrap_or_else(|| "none".to_owned()),
                    canvas_capable
                ),
            );
            IncomingOutcome::none()
        }
        "pong" => {
            let mut imu_lost = false;
            if let Some(ref mut c) = hub.console {
                let prev_canvas = c.canvas_capable;
                if let Some(fw) = parsed.get("fw").and_then(Value::as_str) {
                    c.fw = Some(sanitize_ascii(fw, 32));
                }
                if let Some(esc) = parsed.get("esc").and_then(Value::as_bool) {
                    c.bump_escalation = esc;
                }
                if let Some(cv) = parsed.get("canvas").and_then(Value::as_bool) {
                    c.canvas_capable = cv;
                }
                if let Some(w) = parsed
                    .get("cw")
                    .and_then(Value::as_u64)
                    .and_then(|v| u16::try_from(v).ok())
                    .filter(|&v| v > 0)
                {
                    c.canvas_width = w;
                }
                if let Some(h) = parsed
                    .get("ch")
                    .and_then(Value::as_u64)
                    .and_then(|v| u16::try_from(v).ok())
                    .filter(|&v| v > 0)
                {
                    c.canvas_height = h;
                }
                if let Some(p) = parsed.get("page").and_then(Value::as_str) {
                    c.page = sanitize_ascii(p, 16);
                }
                if let Some(bl) = parsed.get("bl").and_then(Value::as_u64) {
                    c.backlight_pct = bl.clamp(10, 100) as u8;
                }
                if let Some(ok) = parsed.get("imu").and_then(Value::as_bool) {
                    c.imu_ok = ok;
                    if !ok {
                        imu_lost = true;
                    }
                }
                if let Some(cpu) = parsed.get("audio_cpu_pct10").and_then(Value::as_u64) {
                    c.audio_cpu_pct10 = cpu.min(1000) as u16;
                }
                c.session_ready = true;
                if !prev_canvas && c.canvas_capable {
                    c.reconcile_canvas_on_capable_handshake(Instant::now());
                } else {
                    c.expire_canvas(Instant::now());
                    if !c.canvas_capable && c.page == "canvas" {
                        c.page = "face".to_owned();
                    }
                }
                if !hub.operator_shutdown_initiated {
                    c.deliver_pending_charge_alert(Instant::now());
                }
                c.dirty = true;
            }
            if imu_lost {
                hub.invalidate_console_imu_session();
            }
            IncomingOutcome::none()
        }
        "canvas_ack" => {
            let id = parsed
                .get("id")
                .and_then(Value::as_u64)
                .and_then(|v| u32::try_from(v).ok())
                .unwrap_or(0);
            let off = parsed
                .get("off")
                .and_then(Value::as_u64)
                .and_then(|v| u32::try_from(v).ok());
            let ok = parsed.get("ok").and_then(Value::as_bool).unwrap_or(false);
            if id > 0
                && let Some(ref mut c) = hub.console
                && c.canvas_inflight
                    .as_ref()
                    .is_some_and(|w| w.canvas_id == id && w.expect_chunk_off == off)
            {
                c.canvas_inflight = None;
                if !ok {
                    c.handle_canvas_delivery_failure(id, Instant::now());
                }
            }
            IncomingOutcome::none()
        }
        "canvas" => {
            let id = parsed
                .get("id")
                .and_then(Value::as_u64)
                .and_then(|v| u32::try_from(v).ok())
                .unwrap_or(0);
            let ok = parsed.get("ok").and_then(Value::as_bool).unwrap_or(false);
            let confirmed_page = parsed
                .get("page")
                .and_then(Value::as_str)
                .map(|s| sanitize_ascii(s, 16))
                .filter(|s| VALID_PAGES.contains(&s.as_str()));
            if id > 0
                && let Some(ref mut c) = hub.console
            {
                if c.canvas_inflight
                    .as_ref()
                    .is_some_and(|w| w.canvas_id == id && w.expect_chunk_off.is_none())
                {
                    c.canvas_inflight = None;
                }
                if ok {
                    c.canvas_retry_count = 0;
                    c.last_canvas_ack = Some((id, true));
                    if let Some(pg) = confirmed_page {
                        c.apply_page_navigation(&pg);
                    }
                } else {
                    c.handle_canvas_delivery_failure(id, Instant::now());
                }
            }
            IncomingOutcome::none()
        }
        "diag" => {
            if let Some(ref mut c) = hub.console {
                c.last_diag = Some(parsed);
            }
            IncomingOutcome::none()
        }
        "page" => {
            let page = parsed
                .get("page")
                .and_then(Value::as_str)
                .map(|s| sanitize_ascii(s, 16))
                .unwrap_or_else(|| "face".to_owned());
            if let Some(ref mut c) = hub.console {
                c.apply_page_navigation(&page);
                let rec = c.record_event(now_ms, unix_s, device_ms, "page", json!({"page": page}));
                let ev = StreamEvent::Console {
                    mono_ms: now_ms,
                    event: rec,
                };
                hub.broadcast_event(&ev);
            }
            IncomingOutcome::none()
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
            let is_moving = !hub.motion.is_idle() || hub.active_roam.is_some();
            let tof_grounded = hub.tof_ground_status_for_lift_clear(now_ms).grounded;
            let prev_imu_mono_ms = hub
                .console
                .as_ref()
                .and_then(|c| c.last_imu.as_ref().map(|s| s.mono_ms));
            if prev_imu_mono_ms.is_some_and(|prev| now_ms.saturating_sub(prev) > IMU_FRESH_MS) {
                hub.lift.reset_ground_rest();
            }
            if let Some(ref mut c) = hub.console {
                c.imu_ok = true;
                c.surface.observe(now_ms, &sample, is_moving);
                c.last_imu = Some(sample.clone());
            }
            // For an idle lift hold (not latched during motion), require continuous unbroken
            // upright flat stationary ground placement (corroborated by post-lift ToF floor
            // support whenever ToF is configured) for >= 1.0 s past the initial 2.0 s hold.
            if !hub.lift.latched && hub.lift.hold_until_mono_ms.is_some() {
                let flat_still_ground = tof_grounded
                    && sample.surface == "still"
                    && sample.vib_rms_mg <= 35
                    && sample.pitch_deg.abs() <= 20.0
                    && sample.roll_deg.abs() <= 20.0
                    && (i32::from(sample.az_mg) + 1000).abs() <= 180;
                if flat_still_ground {
                    if hub
                        .lift
                        .advance_ground_rest(now_ms, GroundRestMode::ImuAndTof, IMU_FRESH_MS)
                    {
                        hub.lift.clear_interlock();
                        if let Some(ref mut c) = hub.console {
                            c.dirty = true;
                        }
                        hub.mark_oled_dirty();
                        log::info(
                            "console",
                            "idle lift cleared after confirmed flat stationary ground rest",
                        );
                    }
                } else {
                    hub.lift.reset_ground_rest();
                }
            }
            hub.sync_console_surface_to_motion(now_ms);
            IncomingOutcome::none()
        }
        "bump" => {
            let dir = parsed
                .get("dir")
                .and_then(Value::as_str)
                .map(|s| sanitize_ascii(s, 16).to_ascii_lowercase())
                .unwrap_or_else(|| "vert".to_owned());
            let mg = parsed
                .get("mg")
                .and_then(Value::as_u64)
                .unwrap_or(0)
                .min(u64::from(u16::MAX)) as u16;
            let (session_ready, bump_escalation, fresh_vib_rms_mg) =
                hub.console.as_ref().map_or((false, false, 0), |c| {
                    let vib = if c.session_ready && c.imu_ok {
                        c.last_imu
                            .as_ref()
                            .filter(|imu| {
                                now_ms.saturating_sub(imu.mono_ms) <= IMU_FRESH_MS
                                    && device_ms_within_window(
                                        device_ms,
                                        imu.device_ms,
                                        IMU_FRESH_MS,
                                    )
                            })
                            .map_or(0, |imu| imu.vib_rms_mg)
                    } else {
                        0
                    };
                    (c.session_ready, c.bump_escalation, vib)
                });
            // B1: Handle qualifying horizontal bumps throughout an active maneuver, including
            // StepPhase::Settling so physical contact always cancels pending_replan and records
            // the obstacle before step completion can launch a replacement step.
            let in_maneuver = !hub.motion.is_idle() || hub.active_roam.is_some();
            let is_roam = hub.active_roam.is_some();
            let threshold_mg = bump_reflex_threshold_mg(&dir, fresh_vib_rms_mg, bump_escalation);
            let mut reflex_triggered = false;
            let mut marked_obs = None;

            if session_ready && in_maneuver && threshold_mg.is_some_and(|thr| mg >= thr) {
                marked_obs = hub.world.record_tactile_bump(now_ms, &dir, mg);
                hub.sync_world_to_motion();
                if is_roam {
                    let stop_out = hub.motion.stop(now_ms, StopReason::TactileBump);
                    hub.apply_motion_outputs(now_ms, stop_out);
                    if let Some(r) = hub.active_roam.as_mut() {
                        r.controller.notify_blocked();
                        // B6/B2: Queue a straight directional retreat away from contacts before
                        // pivoting. Side contacts sit slightly forward (+0.02 m) on the flank, so
                        // reversing straight parallel to the flank clears swept-corner margin
                        // without weakening contact-local obstacle geometry.
                        r.tactile_retreat = match dir.as_str() {
                            "front" => Some((-1, now_ms.saturating_add(TACTILE_RETREAT_WINDOW_MS))),
                            "rear" => Some((1, now_ms.saturating_add(TACTILE_RETREAT_WINDOW_MS))),
                            "left" | "right" => {
                                Some((-1, now_ms.saturating_add(TACTILE_SIDE_RETREAT_WINDOW_MS)))
                            }
                            _ => None,
                        };
                    }
                } else {
                    hub.pending_replan = None;
                    let stop_out = hub.motion.stop(now_ms, StopReason::TactileBump);
                    hub.apply_motion_outputs(now_ms, stop_out);
                }
                reflex_triggered = true;
                log::warn(
                    "console",
                    &format!(
                        "console bump reflex dir={dir} mg={mg} thr={} roam_escaping={is_roam} obstacle={}",
                        threshold_mg.unwrap_or(0),
                        marked_obs
                            .as_ref()
                            .map(|o| format!("({:+.2},{:+.2})", o.x_m, o.y_m))
                            .unwrap_or_else(|| "none".to_owned())
                    ),
                );
            } else {
                log::info(
                    "console",
                    &format!(
                        "console bump dir={dir} mg={mg} thr={:?} (in_maneuver={in_maneuver})",
                        threshold_mg
                    ),
                );
            }

            if let Some(ref mut c) = hub.console {
                c.bump_count = c.bump_count.saturating_add(1);
                if reflex_triggered {
                    c.bump_reflex_count = c.bump_reflex_count.saturating_add(1);
                    c.enqueue_cmd(
                        "{\"mood\":\"surprised\",\"pill\":\"BUMP!\",\"voice\":\"uh_oh\"}\n"
                            .to_owned(),
                    );
                    c.dirty = true;
                }
                let rec = c.record_event(
                    now_ms,
                    unix_s,
                    device_ms,
                    "bump",
                    json!({
                        "dir": dir,
                        "mg": mg,
                        "threshold_mg": threshold_mg,
                        "reflex_triggered": reflex_triggered,
                        "roam_escaping": reflex_triggered && is_roam,
                        "obstacle_marked": marked_obs.is_some(),
                        "obstacle_xy_m": marked_obs.as_ref().map(|o| [o.x_m, o.y_m]),
                    }),
                );
                let ev = StreamEvent::Console {
                    mono_ms: now_ms,
                    event: rec,
                };
                hub.broadcast_event(&ev);
            }
            IncomingOutcome::none()
        }
        "lift" => {
            let session_ready = hub.console.as_ref().is_some_and(|c| c.session_ready);
            if session_ready {
                hub.trigger_lift_cutout(now_ms, unix_s, device_ms, "console_lift");
            } else {
                log::warn("console", "ignoring pre-session console lift event");
                if let Some(ref mut c) = hub.console {
                    let rec = c.record_event(
                        now_ms,
                        unix_s,
                        device_ms,
                        "lift",
                        json!({
                            "session_ready": false,
                            "cutout_triggered": false,
                            "lift_latched": false,
                        }),
                    );
                    let ev = StreamEvent::Console {
                        mono_ms: now_ms,
                        event: rec,
                    };
                    hub.broadcast_event(&ev);
                }
            }
            IncomingOutcome::none()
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
        _ => IncomingOutcome::none(),
    }
}

impl HubState {
    pub(super) fn trigger_lift_cutout(
        &mut self,
        now_ms: u64,
        unix_s: u64,
        device_ms: u64,
        source: &str,
    ) {
        let was_moving = !self.motion.is_idle() || self.active_roam.is_some();
        let already_airborne = self.lift.is_airborne();

        self.pending_replan = None;
        self.finish_roam(now_ms, source, None);
        // Invalidate cached LiDAR scans before stopping so neither pre-lift stale
        // scans nor airborne scans can satisfy movement clearance or post-step alignment.
        self.motion.invalidate_lidar();
        if was_moving || !already_airborne {
            let stop_out = self.motion.stop(now_ms, StopReason::LiftDetected);
            self.apply_motion_outputs(now_ms, stop_out);
        }

        if already_airborne {
            // Coalesce corroborating lift detections (console_lift <-> tof_dual_drop) into the
            // active episode without incrementing count/event_id/lift_relocations or invalidating
            // an operator acknowledgement prepared against the active lift_event_id.
            self.lift.detected_mono_ms = Some(self.lift.detected_mono_ms.unwrap_or(0).max(now_ms));
            self.lift.hold_until_mono_ms = Some(
                self.lift
                    .hold_until_mono_ms
                    .unwrap_or(0)
                    .max(now_ms.saturating_add(LIFT_IDLE_HOLD_MS)),
            );
            self.lift.reset_ground_rest();
            if was_moving {
                self.lift.latched = true;
            }
            if let Some(ref mut c) = self.console {
                c.dirty = true;
            }
            self.mark_oled_dirty();
            log::info(
                "console",
                &format!(
                    "corroborating lift coalesced source={source} event_id={} (was_moving={was_moving}, latched={})",
                    self.lift.event_id, self.lift.latched
                ),
            );
            return;
        }

        self.lift.count = self.lift.count.saturating_add(1);
        self.lift.event_id = self.lift.event_id.saturating_add(1);
        self.lift.detected_mono_ms = Some(now_ms);
        self.lift.hold_until_mono_ms = Some(now_ms.saturating_add(LIFT_IDLE_HOLD_MS));
        self.lift.reset_ground_rest();
        self.lift.last_source = Some(source.to_owned());
        if was_moving {
            self.lift.latched = true;
        }
        self.mark_oled_dirty();
        self.world.note_lift_relocation(now_ms, source);
        log::warn(
            "console",
            &format!(
                "lift cutout triggered source={source} event_id={} (was_moving={was_moving}, latched={}, pose_uncertain=true)",
                self.lift.event_id, self.lift.latched
            ),
        );
        if let Some(ref mut c) = self.console {
            if c.connected && c.session_ready {
                c.enqueue_cmd(
                    "{\"mood\":\"surprised\",\"pill\":\"LIFTED!\",\"voice\":\"whoa\"}\n".to_owned(),
                );
            }
            c.dirty = true;
            let rec = c.record_event(
                now_ms,
                unix_s,
                device_ms,
                "lift",
                json!({
                    "source": source,
                    "session_ready": c.session_ready,
                    "lift_event_id": self.lift.event_id,
                    "was_moving": was_moving,
                    "cutout_triggered": true,
                    "lift_latched": self.lift.latched,
                    "pose_uncertain": true,
                }),
            );
            let ev = StreamEvent::Console {
                mono_ms: now_ms,
                event: rec,
            };
            self.broadcast_event(&ev);
        }
    }

    /// Detect temporally coherent simultaneous front + rear ToF drop bursts as a clear
    /// airborne/lifted state. Single-end drops remain `FRONT DROP!` / `REAR DROP!` ledge alerts;
    /// steady upside-down IMU orientation alone is intentionally NOT treated as lifted here.
    pub(super) fn check_dual_tof_lift(&mut self, now_ms: u64) {
        if let Some((f_end, r_end)) = self.raw_dual_tof_drop_timestamps(now_ms) {
            if self.lift.dual_tof_episode_active {
                // Ongoing confirmed dual-drop episode: extend hold, clear ground rest, and stop/latch
                // if motion is somehow active, without double-counting the episode.
                self.lift.dual_tof_pending_after_mono_ms = None;
                self.trigger_lift_cutout(now_ms, now_unix_s(), 0, "tof_dual_drop");
                return;
            }
            // Require both sensors to publish a drop-confirming frame strictly newer than the
            // newer timestamp that first exhibited overlap, eliminating single-frame switches
            // between front-only and rear-only drops in either worker publication order.
            match self.lift.dual_tof_pending_after_mono_ms {
                None => {
                    self.lift.dual_tof_pending_after_mono_ms = Some(f_end.max(r_end));
                }
                Some(pending_after) => {
                    if f_end > pending_after && r_end > pending_after {
                        self.lift.dual_tof_pending_after_mono_ms = None;
                        self.lift.dual_tof_episode_active = true;
                        self.trigger_lift_cutout(now_ms, now_unix_s(), 0, "tof_dual_drop");
                    }
                }
            }
            return;
        }

        self.lift.dual_tof_pending_after_mono_ms = None;
        let tof = self.tof_ground_status_for_lift_clear(now_ms);
        if !tof.grounded {
            self.lift.reset_ground_rest();
            return;
        }

        // If console IMU is absent/stale while an idle lift hold is waiting, allow positive
        // post-lift dual-ToF floor confirmation on both ends to clear the idle hold cleanly
        // once continuously grounded for >= LIFT_GROUND_REST_MS.
        if !self.lift.latched && self.lift.hold_until_mono_ms.is_some() {
            let has_fresh_imu = self.console.as_ref().is_some_and(|c| {
                c.last_imu
                    .as_ref()
                    .is_some_and(|imu| now_ms.saturating_sub(imu.mono_ms) <= IMU_FRESH_MS)
            });
            if !has_fresh_imu {
                let both_grounded = tof.front_configured
                    && tof.rear_configured
                    && tof.front_floor_points >= MIN_CONFIRMED_FLOOR_POINTS
                    && tof.rear_floor_points >= MIN_CONFIRMED_FLOOR_POINTS;
                if both_grounded {
                    if self.lift.advance_ground_rest(
                        now_ms,
                        GroundRestMode::DualTofOnly,
                        TOF_GROUND_REST_MAX_GAP_MS,
                    ) {
                        self.lift.clear_interlock();
                        if let Some(ref mut c) = self.console {
                            c.dirty = true;
                        }
                        self.mark_oled_dirty();
                        log::info(
                            "console",
                            "idle lift cleared after confirmed dual-ToF floor rest",
                        );
                    }
                } else {
                    self.lift.reset_ground_rest();
                }
            }
        }
    }
}

fn reject_console_action(
    hub: &mut HubState,
    act: &str,
    (x, y): (i64, i64),
    now_ms: u64,
    unix_s: u64,
    device_ms: u64,
    reason: &str,
) -> IncomingOutcome {
    log::warn(
        "console",
        &format!("console action {act} rejected: {reason}"),
    );
    if let Some(ref mut c) = hub.console {
        let rec = c.record_event(
            now_ms,
            unix_s,
            device_ms,
            "action",
            json!({
                "act": act,
                "x": x,
                "y": y,
                "accepted": false,
                "reason": reason,
            }),
        );
        let ev = StreamEvent::Console {
            mono_ms: now_ms,
            event: rec,
        };
        hub.broadcast_event(&ev);
    }
    IncomingOutcome::none()
}

fn handle_console_action(
    hub: &mut HubState,
    act: &str,
    x: i64,
    y: i64,
    now_ms: u64,
    unix_s: u64,
    device_ms: u64,
) -> IncomingOutcome {
    let session_ready = hub.console.as_ref().is_some_and(|c| c.session_ready);
    match act {
        // STOP is always fail-safe: accept immediately even before session synchronization.
        "stop" => {
            hub.standby.note_activity();
            hub.pending_replan = None;
            let req_us = hub.mono_us();
            let stop_ms = req_us / 1_000;
            hub.finish_roam(stop_ms, "console_stop", None);
            let out = hub.motion.operator_stop_at_us(stop_ms, req_us);
            hub.apply_motion_outputs(stop_ms, out);
            // B2/B3: Unsynchronized pre-session STOP always zeroes wheels immediately,
            // but only a synchronized physical touchscreen STOP may acknowledge a lift latch.
            let lift_acknowledged = if session_ready {
                hub.acknowledge_lift_if_stationary(None)
            } else {
                false
            };
            log::info("console", "console action STOP -> immediate zero-stop");
            if let Some(ref mut c) = hub.console {
                c.dirty = true;
                let rec = c.record_event(
                    now_ms,
                    unix_s,
                    device_ms,
                    "action",
                    json!({
                        "act": "stop",
                        "x": x,
                        "y": y,
                        "accepted": true,
                        "lift_acknowledged": lift_acknowledged,
                    }),
                );
                let ev = StreamEvent::Console {
                    mono_ms: now_ms,
                    event: rec,
                };
                hub.broadcast_event(&ev);
            }
            IncomingOutcome::none()
        }
        "unplugged" => {
            if !session_ready {
                return reject_console_action(
                    hub,
                    "unplugged",
                    (x, y),
                    now_ms,
                    unix_s,
                    device_ms,
                    "console session not synchronized",
                );
            }
            if hub.standby.is_standby() {
                return reject_console_action(
                    hub,
                    "unplugged",
                    (x, y),
                    now_ms,
                    unix_s,
                    device_ms,
                    "low-power standby active",
                );
            }
            hub.standby.note_activity();
            let (accepted, reason, power_io) = hub.apply_operator_tether_disconnect();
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
            IncomingOutcome {
                shutdown: DeferredConsoleAction::None,
                power_io,
            }
        }
        "cruise" => {
            if !session_ready {
                return reject_console_action(
                    hub,
                    "cruise",
                    (x, y),
                    now_ms,
                    unix_s,
                    device_ms,
                    "console session not synchronized",
                );
            }
            if hub.standby.is_standby() {
                return reject_console_action(
                    hub,
                    "cruise",
                    (x, y),
                    now_ms,
                    unix_s,
                    device_ms,
                    "low-power standby active",
                );
            }
            hub.standby.note_activity();
            let (code, val) = hub.start_roam(now_ms, super::default_roam_config());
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
            IncomingOutcome::none()
        }
        "power_off" => {
            if !session_ready {
                return reject_console_action(
                    hub,
                    "power_off",
                    (x, y),
                    now_ms,
                    unix_s,
                    device_ms,
                    "console session not synchronized",
                );
            }
            hub.standby.note_activity();
            let is_simulated = hub.console.as_ref().is_some_and(|c| c.simulated_transport);
            let (deferred, power_io, accepted, reason) = if hub.operator_shutdown_initiated {
                (
                    DeferredConsoleAction::None,
                    PendingPowerIo::default(),
                    true,
                    Some("already shutting down".to_owned()),
                )
            } else if hub.on_safe_shutdown.is_none() && (hub.source != "live" || is_simulated) {
                (
                    DeferredConsoleAction::None,
                    PendingPowerIo::default(),
                    false,
                    Some(
                        "host shutdown is only available on live rover with physical console"
                            .to_owned(),
                    ),
                )
            } else {
                let (ev, power_io) = hub.begin_operator_shutdown("console_power_off");
                if let Some(hook) = hub.on_safe_shutdown.clone() {
                    (
                        DeferredConsoleAction::ShutdownHook(hook, ev.detail),
                        power_io,
                        true,
                        None,
                    )
                } else {
                    (
                        DeferredConsoleAction::ShutdownLiveSpawn,
                        power_io,
                        true,
                        None,
                    )
                }
            };
            if let Some(ref mut c) = hub.console {
                c.enqueue_cmd(if accepted {
                    "{\"mood\":\"sleepy\",\"pill\":\"POWER OFF\",\"txt\":\"Shutting down Pi...\",\"shutdown\":true,\"voice\":\"sleepy\"}\n"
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
            IncomingOutcome {
                shutdown: deferred,
                power_io,
            }
        }
        "pet" => {
            hub.standby.note_activity();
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
            IncomingOutcome::none()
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
            IncomingOutcome::none()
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
    run_session_with_handshake_timeout(port, hub, camera, stop, standby, SESSION_HANDSHAKE_TIMEOUT)
}

#[cfg(target_os = "linux")]
fn run_session_with_handshake_timeout(
    port: &mut ConsolePort,
    hub: &Arc<Mutex<HubState>>,
    camera: &Arc<CameraStream>,
    stop: &AtomicBool,
    standby: &crate::standby::StandbyCoordinator,
    handshake_timeout: Duration,
) -> io::Result<()> {
    let fd = port.file.as_raw_fd();
    let mut rx_line = Vec::<u8>::with_capacity(256);
    let mut rx_oversize = false;
    let mut rx_buf = [0u8; 1024];

    let mut tx_queue: VecDeque<Vec<u8>> = VecDeque::new();
    let mut tx_active: Vec<u8> = Vec::new();
    let mut tx_off: usize = 0;
    let mut tx_stall_since: Option<Instant> = None;

    let session_started = Instant::now();
    let mut last_ping_sent = session_started;
    let mut last_telemetry = session_started - TELEMETRY_PERIOD;
    let mut cached_cpu_temp: Option<(Instant, Option<f64>)> = None;
    tx_queue.push_back(b"{\"cmd\":\"ping\"}\n".to_vec());

    while !stop.load(Ordering::Relaxed) && !standby.is_standby() {
        // 1) Read SoC temperature directly from sysfs (lock-free, no subprocesses).
        let need_temp = cached_cpu_temp
            .as_ref()
            .is_none_or(|(t, _)| t.elapsed() >= Duration::from_secs(5));
        if need_temp {
            cached_cpu_temp = Some((Instant::now(), read_cpu_temp_c()));
        }
        let cpu_temp_c = cached_cpu_temp.as_ref().and_then(|(_, t)| *t);

        // 2) Pull queued immediate commands & periodic telemetry frame under brief lock.
        let due_telemetry = last_telemetry.elapsed() >= TELEMETRY_PERIOD;
        let mut session_ready = false;
        if let Ok(mut g) = hub.lock() {
            let mut need_push = due_telemetry;
            let shutdown_active = g.operator_shutdown_initiated;
            if let Some(ref mut c) = g.console {
                let now = Instant::now();
                c.expire_canvas(now);
                c.expire_charge_alert_banner(now);
                session_ready = c.session_ready;
                if shutdown_active {
                    c.pending_charge_chime = None;
                }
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
                if !shutdown_active
                    && session_ready
                    && let Some(chime) = c.pending_charge_chime.take()
                {
                    if tx_queue.len() >= MAX_PENDING_CMDS {
                        tx_queue.pop_front();
                    }
                    tx_queue.push_back(chime.into_bytes());
                }
                if session_ready
                    && c.canvas_capable
                    && tx_queue.is_empty()
                    && tx_active.is_empty()
                    && let Some(chunk) = c.pop_next_canvas_wire_frame(Instant::now())
                {
                    tx_queue.push_back(chunk.into_bytes());
                }
            }
            if session_ready && need_push && tx_queue.len() < MAX_PENDING_CMDS {
                let frame = build_telemetry_frame(&mut g, cpu_temp_c);
                tx_queue.push_back(frame.into_bytes());
                last_telemetry = Instant::now();
            }
        }

        if !session_ready {
            if session_started.elapsed() >= handshake_timeout {
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "console session handshake timed out (no boot/pong)",
                ));
            }
            if last_ping_sent.elapsed() >= SESSION_PING_RETRY
                && tx_queue.is_empty()
                && tx_active.is_empty()
            {
                tx_queue.push_back(b"{\"cmd\":\"ping\"}\n".to_vec());
                last_ping_sent = Instant::now();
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
        if stop.load(Ordering::Relaxed) || standby.is_standby() {
            break;
        }
        if (pfd.revents & (libc::POLLERR | libc::POLLNVAL)) != 0 {
            return Err(io::Error::other("console USB port error"));
        }

        // 3) Drain bounded incoming NDJSON lines before checking POLLHUP so sustained input
        // can never starve standby pause or SIGTERM cancellation.
        if (pfd.revents & libc::POLLIN) != 0 {
            let mut rx_bytes_this_tick: usize = 0;
            while rx_bytes_this_tick < MAX_RX_BYTES_PER_TICK
                && !stop.load(Ordering::Relaxed)
                && !standby.is_standby()
            {
                let max_read = rx_buf.len().min(MAX_RX_BYTES_PER_TICK - rx_bytes_this_tick);
                match port.file.read(&mut rx_buf[..max_read]) {
                    Ok(0) => return Err(io::Error::other("console USB port EOF")),
                    Ok(n) => {
                        rx_bytes_this_tick += n;
                        for &b in &rx_buf[..n] {
                            if stop.load(Ordering::Relaxed) || standby.is_standby() {
                                break;
                            }
                            if b == b'\n' || b == b'\r' {
                                if !rx_oversize && !rx_line.is_empty() {
                                    if let Ok(s) = std::str::from_utf8(&rx_line) {
                                        let outcome = if let Ok(mut g) = hub.lock() {
                                            handle_incoming_line(&mut g, s)
                                        } else {
                                            IncomingOutcome::none()
                                        };
                                        outcome.power_io.flush();
                                        spawn_console_shutdown(outcome.shutdown, hub, camera);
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
        if stop.load(Ordering::Relaxed) || standby.is_standby() {
            break;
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
    reserved_devs: Vec<String>,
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
            if let Ok(mut g) = hub.lock() {
                if let Some(ref mut c) = g.console {
                    c.connected = false;
                    c.session_ready = false;
                    c.bump_escalation = false;
                    c.canvas_capable = false;
                    c.reset_canvas_session_state();
                }
                g.invalidate_console_imu_session();
            }
            thread::sleep(Duration::from_millis(40));
            continue;
        }
        standby.set_console_paused(false);

        match ConsolePort::open(spec, &reserved_devs) {
            Ok(mut port) => {
                warned = false;
                let resolved_str = port.resolved.to_string_lossy().into_owned();
                if let Ok(mut g) = hub.lock() {
                    if let Some(ref mut c) = g.console {
                        if opened_once {
                            c.reconnects += 1;
                        }
                        c.connected = true;
                        c.session_ready = false;
                        c.bump_escalation = false;
                        c.canvas_capable = false;
                        c.reset_canvas_session_state();
                        c.simulated_transport = port.is_pty;
                        c.resolved_path = Some(resolved_str.clone());
                        c.dirty = true;
                    }
                    g.invalidate_console_imu_session();
                }
                opened_once = true;
                log::info("console", &format!("connected to {resolved_str}"));

                let res = run_session(&mut port, &hub, &camera, &stop, &standby);
                drop(port);

                if let Ok(mut g) = hub.lock() {
                    if let Some(ref mut c) = g.console {
                        c.connected = false;
                        c.session_ready = false;
                        c.bump_escalation = false;
                        c.canvas_capable = false;
                        c.canvas_tx_chunks.clear();
                    }
                    g.invalidate_console_imu_session();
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
        c.session_ready = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[cfg(target_os = "linux")]
    use crate::daemon::run_daemon_with_listeners;
    use crate::daemon::{
        PendingReplan, ReplanTarget, RoamHttpBody, default_roam_config, parse_roam_http_body,
    };
    #[cfg(target_os = "linux")]
    use crate::standby::{StandbyCoordinator, UsbPortPowerControl};
    #[cfg(target_os = "linux")]
    use std::net::{TcpListener, TcpStream};
    #[cfg(target_os = "linux")]
    use std::sync::mpsc;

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
        hub.world.rig = mouse_sim::rig::SensorRig::Centered;
        hub.console = Some(ConsoleState::new("auto".to_owned()));
        hub
    }

    #[cfg(target_os = "linux")]
    fn open_pty_pair() -> (File, String) {
        use std::ffi::CStr;
        use std::os::fd::FromRawFd;
        unsafe {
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
        }
    }

    #[cfg(target_os = "linux")]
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
    fn validate_config_enforces_console_identity_pty_restriction_and_collisions() {
        let mut cfg = DaemonConfig::default();
        assert!(validate_config(&cfg).is_ok());

        #[cfg(target_os = "linux")]
        {
            cfg.console_dev = Some("auto".to_owned());
            assert!(validate_config(&cfg).is_ok());

            cfg.console_dev = Some(
                "/dev/serial/by-id/usb-Mouse_Mouse_Console_1.69_E463947653292226-if00".to_owned(),
            );
            assert!(validate_config(&cfg).is_ok());

            // Reject ToF Pico path, raw ttyACM, relative path, traversal, and PTY in live mode.
            for bad in [
                "/dev/serial/by-id/usb-Raspberry_Pi_Pico_1234-if00",
                "/dev/ttyACM0",
                "usb-Mouse_Mouse_Console_1.69_ABC-if00",
                "/dev/serial/by-id/../ttyACM0",
                "/dev/pts/42",
            ] {
                cfg.console_dev = Some(bad.to_owned());
                assert!(
                    validate_config(&cfg).is_err(),
                    "expected {bad} to be rejected in live mode"
                );
            }

            // B5 regression: entirely synthetic motion-disabled live bench with PTY LiDAR +
            // separate PTY console (no replay_bytes) must be rejected so it cannot enter live mode.
            let synth_live = DaemonConfig {
                lidar_dev: "/dev/pts/10".to_owned(),
                uart_dev: None,
                console_dev: Some("/dev/pts/11".to_owned()),
                enable_motion: false,
                replay_bytes: None,
                ..DaemonConfig::default()
            };
            assert!(validate_config(&synth_live).is_err());

            // PTY is allowed only in replay mode when distinct from other ports.
            cfg.replay_bytes = Some(Vec::new());
            cfg.console_dev = Some("/dev/pts/42".to_owned());
            assert!(validate_config(&cfg).is_ok());

            // Reject collision with lidar_dev.
            cfg.lidar_dev = "/dev/pts/42".to_owned();
            assert!(validate_config(&cfg).is_err());
        }
    }

    #[test]
    fn http_request_is_atomic_and_matches_firmware_limits() {
        let mut st = ConsoleState::new("auto".to_owned());
        let no_lift = LiftInterlockState::default();

        // Install an initial override first.
        let (c, v) = st.apply_http_request(
            ConsoleHttpBody {
                mood: Some("happy".to_owned()),
                pill: Some("twenty-character-pill!".to_owned()),
                thought: Some("A".repeat(160)),
                gaze: Some([150, -200]),
                page: Some("imu".to_owned()),
                bl: Some(80),
                speak: Some("Found a cozy box!".to_owned()),
                ping: Some(true),
                diag: Some(true),
                ..Default::default()
            },
            1000,
            &no_lift,
        );
        assert_eq!(c, 200);
        assert_eq!(v["page"], "imu");
        assert_eq!(v["backlight_pct"], 80);
        assert_eq!(v["override"]["mood"], "happy");
        // N6: pill normalized to 19 uppercase ASCII chars, thought to 127 chars.
        assert_eq!(
            v["override"]["pill"].as_str().unwrap().len(),
            CONSOLE_PILL_MAX_CHARS
        );
        assert_eq!(v["override"]["pill"], "TWENTY-CHARACTER-PI");
        assert_eq!(
            v["override"]["txt"].as_str().unwrap().len(),
            CONSOLE_THOUGHT_MAX_CHARS
        );
        assert_eq!(v["override"]["gaze"], json!([100, -100]));
        assert_eq!(st.pending_cmds.len(), 3);
        let cmd0: Value = serde_json::from_str(st.pending_cmds[0].trim()).unwrap();
        assert_eq!(cmd0["page"], "imu");
        assert_eq!(cmd0["bl"], 80);
        assert_eq!(cmd0["speak"], "Found a cozy box!");
        assert_eq!(st.pending_cmds[1], "{\"cmd\":\"ping\"}\n");
        assert_eq!(st.pending_cmds[2], "{\"cmd\":\"diag\"}\n");
        st.pending_cmds.clear();

        // N4 regression: invalid payload with `clear: true` must return 400 and preserve existing override.
        let (c, _) = st.apply_http_request(
            ConsoleHttpBody {
                clear: Some(true),
                bl: Some(105),
                ..Default::default()
            },
            1050,
            &no_lift,
        );
        assert_eq!(c, 400);
        assert!(
            st.override_state.is_some(),
            "failed clear+invalid request erased existing override"
        );
        assert_eq!(
            st.override_state.as_ref().unwrap().mood.as_deref(),
            Some("happy")
        );
        assert!(st.pending_cmds.is_empty());

        // N6 regression: firmware-exact bounds reject bl < 10, out-of-range beep, out-of-range chirp.
        for bad in [
            ConsoleHttpBody {
                bl: Some(0),
                ..Default::default()
            },
            ConsoleHttpBody {
                bl: Some(9),
                ..Default::default()
            },
            ConsoleHttpBody {
                beep: Some([12_000, 2_000]),
                ..Default::default()
            },
            ConsoleHttpBody {
                beep: Some([100, 200]),
                ..Default::default()
            },
            ConsoleHttpBody {
                chirp: Some([1000, 9000, 80, 22, 0, 0]),
                ..Default::default()
            },
            ConsoleHttpBody {
                chirp: Some([1000, 1800, 80, 50, 0, 0]),
                ..Default::default()
            },
            ConsoleHttpBody {
                mood: Some("furious".to_owned()),
                page: Some("radar".to_owned()),
                ..Default::default()
            },
        ] {
            let (code, _) = st.apply_http_request(bad, 1060, &no_lift);
            assert_eq!(code, 400);
            assert!(st.pending_cmds.is_empty());
        }

        // Valid clear removes override while still executing one-shot voice command.
        let (c, v) = st.apply_http_request(
            ConsoleHttpBody {
                clear: Some(true),
                voice: Some("tick".to_owned()),
                ..Default::default()
            },
            1100,
            &no_lift,
        );
        assert_eq!(c, 200);
        assert_eq!(v["cleared"], true);
        assert!(v["override"].is_null());
        assert_eq!(st.pending_cmds.len(), 1);
        assert!(st.pending_cmds[0].contains("\"voice\":\"tick\""));
    }

    #[test]
    fn telemetry_frame_reports_honest_tether_freshness_and_resets_expired_overrides() {
        let mut hub = make_test_hub(false, "replay");

        // N2: unknown tether at startup must NOT report FREE (`tether:false`); emits `tether:true, t_ok:false`.
        // Absent LiDAR/ToF emit explicit expiry flags (`f_ok:false`, `r_ok:false`, `l_ok:false`).
        let base_line = build_telemetry_frame(&mut hub, Some(48.4));
        let base_v: Value = serde_json::from_str(base_line.trim()).unwrap();
        assert_eq!(base_v["chg"], false);
        assert_eq!(base_v["tether"], true);
        assert_eq!(base_v["t_ok"], false);
        assert_eq!(base_v["f_ok"], false);
        assert_eq!(base_v["r_ok"], false);
        assert_eq!(base_v["l_ok"], false);
        assert_eq!(base_v["oct"], json!([0, 0, 0, 0, 0, 0, 0, 0]));
        assert_eq!(base_v["temp_c"], 48);
        assert_eq!(base_v["txt"], "");
        assert_eq!(base_v["gaze"], json!([0, 0]));

        // N5: install override with txt + gaze, then expire it -> next frame explicitly sends txt:"" & gaze:[0,0].
        let no_lift = LiftInterlockState::default();
        hub.console.as_mut().unwrap().apply_http_request(
            ConsoleHttpBody {
                mood: Some("happy".to_owned()),
                pill: Some("CUSTOM".to_owned()),
                txt: Some("A".repeat(200)),
                gaze: Some([56, 78]),
                ttl_s: Some(1.0),
                ..Default::default()
            },
            500,
            &no_lift,
        );
        let line = build_telemetry_frame(&mut hub, None);
        assert!(line.ends_with('\n'));
        assert!(line.len() <= MAX_TX_LINE_BYTES + 1);
        let v: Value = serde_json::from_str(line.trim()).unwrap();
        assert_eq!(v["mood"], "happy");
        assert_eq!(v["pill"], "CUSTOM");
        assert_eq!(v["gaze"], json!([56, 78]));
        assert!(!v["txt"].as_str().unwrap().is_empty());

        // Force expiry of the console override.
        hub.console
            .as_mut()
            .unwrap()
            .override_state
            .as_mut()
            .unwrap()
            .expires_at = Some(Instant::now() - Duration::from_secs(1));
        let cleared_line = build_telemetry_frame(&mut hub, None);
        let cleared_v: Value = serde_json::from_str(cleared_line.trim()).unwrap();
        assert_eq!(cleared_v["txt"], "");
        assert_eq!(cleared_v["gaze"], json!([0, 0]));

        // Operator shutdown overrides user mood to sleepy / POWER OFF.
        hub.operator_shutdown_initiated = true;
        let line2 = build_telemetry_frame(&mut hub, None);
        let v2: Value = serde_json::from_str(line2.trim()).unwrap();
        assert_eq!(v2["mood"], "sleepy");
        assert_eq!(v2["pill"], "POWER OFF");
    }

    #[test]
    fn session_gate_blocks_stale_actions_while_preserving_immediate_stop() {
        let mut hub = make_test_hub(true, "live");
        let shutdown_called = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&shutdown_called);
        hub.on_safe_shutdown = Some(Arc::new(move |_detail| {
            flag.store(true, Ordering::SeqCst);
            Ok(())
        }));

        // B4: before `boot` or `pong`, Unplugged, Cruise, and Power Off must be rejected.
        assert!(!hub.console.as_ref().unwrap().session_ready);
        for act in ["unplugged", "cruise", "power_off"] {
            let out = handle_incoming_line(
                &mut hub,
                &format!(r#"{{"ev":"action","act":"{act}","x":120,"y":120,"ms":100}}"#),
            );
            assert!(matches!(out.shutdown, DeferredConsoleAction::None));
            let last = hub.console.as_ref().unwrap().recent_events.back().unwrap();
            assert_eq!(last.detail["act"], act);
            assert_eq!(last.detail["accepted"], false);
            assert_eq!(last.detail["reason"], "console session not synchronized");
        }
        assert_eq!(hub.power.snapshot().tether_state, TetherState::Unknown);
        assert!(hub.active_roam.is_none());
        assert!(!hub.operator_shutdown_initiated);

        // B4: STOP must STILL be accepted immediately even before handshake completes!
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"action","act":"stop","x":120,"y":70,"ms":110}"#,
        );
        let stop_ev = hub.console.as_ref().unwrap().recent_events.back().unwrap();
        assert_eq!(stop_ev.detail["act"], "stop");
        assert_eq!(stop_ev.detail["accepted"], true);

        // Receiving `boot` synchronizes the session.
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"boot","fw":"mouse-console-0.1","w":240,"h":280,"imu":true,"imu_addr":107}"#,
        );
        assert!(hub.console.as_ref().unwrap().session_ready);

        // Now UNPLUGGED succeeds.
        let out = handle_incoming_line(
            &mut hub,
            r#"{"ev":"action","act":"unplugged","x":120,"y":120,"ms":200}"#,
        );
        out.power_io.flush();
        assert_eq!(hub.power.snapshot().tether_state, TetherState::Disconnected);
    }

    #[test]
    fn power_off_clears_pending_replan_blocks_cruise_and_forbids_simulated_live_spawn() {
        let mut hub = make_test_hub(true, "live");
        let _ =
            hub.power
                .set_tether_state(TetherState::Disconnected, "operator", 100, now_unix_s());
        // Synchronize session via `pong`.
        let _ = handle_incoming_line(&mut hub, r#"{"ev":"pong","page":"controls","bl":80}"#);
        assert!(hub.console.as_ref().unwrap().session_ready);

        // B5: simulated PTY transport without test shutdown hook must NEVER return ShutdownLiveSpawn.
        hub.console.as_mut().unwrap().simulated_transport = true;
        let sim_out = handle_incoming_line(
            &mut hub,
            r#"{"ev":"action","act":"power_off","x":120,"y":225,"ms":500}"#,
        );
        assert!(matches!(sim_out.shutdown, DeferredConsoleAction::None));
        assert!(!hub.operator_shutdown_initiated);
        hub.console.as_mut().unwrap().simulated_transport = false;

        // B1: plant a pending_replan and invoke Power Off with a mock shutdown hook.
        hub.pending_replan = Some(PendingReplan {
            step_id: 1,
            target: ReplanTarget::World {
                goal_world: [1.0, 0.0],
                standoff_m: 0.25,
            },
            remaining_attempts: 1,
        });
        let shutdown_called = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&shutdown_called);
        hub.on_safe_shutdown = Some(Arc::new(move |_detail| {
            flag.store(true, Ordering::SeqCst);
            Ok(())
        }));

        let out = handle_incoming_line(
            &mut hub,
            r#"{"ev":"action","act":"power_off","x":120,"y":225,"ms":510}"#,
        );
        out.power_io.flush();
        assert!(hub.operator_shutdown_initiated);
        assert!(
            hub.pending_replan.is_none(),
            "Power Off must immediately cancel pending_replan"
        );
        match out.shutdown {
            DeferredConsoleAction::ShutdownHook(hook, detail) => {
                hook(&detail).unwrap();
                assert!(shutdown_called.load(Ordering::SeqCst));
            }
            _ => panic!("expected ShutdownHook"),
        }

        // B1: Cruise immediately after Power Off must be rejected while shutting down.
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"action","act":"cruise","x":120,"y":170,"ms":520}"#,
        );
        assert!(hub.active_roam.is_none());
        let last = hub.console.as_ref().unwrap().recent_events.back().unwrap();
        assert_eq!(last.detail["act"], "cruise");
        assert_eq!(last.detail["accepted"], false);
        assert!(
            last.detail["reason"]
                .as_str()
                .unwrap_or("")
                .contains("shutdown")
        );
    }

    #[test]
    fn console_cruise_matches_http_roam_hardware_defaults() {
        // B7: default_roam_config() must match POST /roam {} exactly.
        let http_cfg = parse_roam_http_body(&RoamHttpBody::default()).unwrap();
        let console_cfg = default_roam_config();
        assert!((http_cfg.max_speed_mps - console_cfg.max_speed_mps).abs() < 1e-9);
        assert!((http_cfg.max_omega_rps - console_cfg.max_omega_rps).abs() < 1e-9);
        assert_eq!(http_cfg.max_duration_s, console_cfg.max_duration_s);
        assert!((console_cfg.max_speed_mps - 0.16).abs() < 1e-9);
        assert!((console_cfg.max_omega_rps - 1.20).abs() < 1e-9);
        assert!((console_cfg.max_duration_s.unwrap() - 30.0).abs() < 1e-9);

        let (uart_tx, _uart_rx) = std::sync::mpsc::sync_channel::<String>(16);
        let mut hub = HubState::new(
            "replay".to_owned(),
            Instant::now(),
            None,
            None,
            0,
            None,
            false,
            None,
            true,
            Some(uart_tx),
        );
        hub.world.rig = mouse_sim::rig::SensorRig::Centered;
        hub.console = Some(ConsoleState::new("auto".to_owned()));
        let _ =
            hub.power
                .set_tether_state(TetherState::Disconnected, "operator", 100, now_unix_s());
        let _ = handle_incoming_line(&mut hub, r#"{"ev":"boot","fw":"mouse-console-0.1"}"#);

        // Identical preflight rejection (503) before LiDAR scan arrives.
        let now_ms = hub.mono_ms();
        let (http_pre_code, _) = hub.start_roam(now_ms, http_cfg);
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"action","act":"cruise","x":120,"y":170,"ms":250}"#,
        );
        let pre_ev = hub.console.as_ref().unwrap().recent_events.back().unwrap();
        assert_eq!(pre_ev.detail["accepted"], false);
        assert_eq!(pre_ev.detail["status_code"], json!(http_pre_code));

        // Seed fresh ESP32 telemetry + clear LiDAR scan and verify Cruise starts with identical defaults.
        let now_ms = hub.mono_ms();
        hub.observe_event(StreamEvent::Telemetry {
            mono_ms: now_ms,
            v_volts: 12.0,
            pan_deg: None,
            tilt_deg: None,
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            l_mps: 0.0,
            r_mps: 0.0,
            gz_raw: 0,
            raw_esp32: Some(
                "{\"T\":1001,\"L\":0.0,\"R\":0.0,\"v\":1200,\"fw\":8,\"ms\":10000,\"stall\":0,\"stalls\":0,\"rec_l\":0,\"rec_r\":0}\r\n"
                    .to_owned(),
            ),
        });
        hub.observe_scan_raw(1, now_ms, 0, &crate::motion::tests_helper_clear_scan());

        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"action","act":"cruise","x":120,"y":170,"ms":300}"#,
        );
        let last = hub.console.as_ref().unwrap().recent_events.back().unwrap();
        assert_eq!(last.detail["act"], "cruise");
        assert_eq!(last.detail["accepted"], true);
        let active = hub.active_roam.as_ref().expect("roam active");
        assert!((active.controller.config().max_speed_mps - 0.16).abs() < 1e-9);
        assert!((active.controller.config().max_omega_rps - 1.20).abs() < 1e-9);
        assert!((active.controller.config().max_duration_s.unwrap() - 30.0).abs() < 1e-9);
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn console_stop_is_not_blocked_by_host_metrics_mutex() {
        // B2 regression: even while `hub.host` mutex is held indefinitely (e.g. a stalled
        // `vcgencmd` probe on another thread), the console worker processes physical STOP promptly.
        let (mut master, slave_path) = open_pty_pair();
        let hub = Arc::new(Mutex::new(make_test_hub(true, "replay")));
        let host_arc = Arc::clone(&hub.lock().unwrap().host);
        let _held_host_guard = host_arc.lock().unwrap();

        let camera = Arc::new(CameraStream::new(None));
        let stop = Arc::new(AtomicBool::new(false));
        let standby = Arc::new(
            StandbyCoordinator::new(0, UsbPortPowerControl::disabled(), false, false, false)
                .with_console(true),
        );

        let hub_bg = Arc::clone(&hub);
        let cam_bg = Arc::clone(&camera);
        let stop_bg = Arc::clone(&stop);
        let standby_bg = Arc::clone(&standby);
        let worker = thread::spawn(move || {
            run(&slave_path, Vec::new(), hub_bg, cam_bg, stop_bg, standby_bg);
        });

        let wait_conn = Instant::now() + Duration::from_secs(2);
        while Instant::now() < wait_conn && !hub.lock().unwrap().console.as_ref().unwrap().connected
        {
            thread::sleep(Duration::from_millis(10));
        }
        assert!(hub.lock().unwrap().console.as_ref().unwrap().connected);

        let sent_at = Instant::now();
        master
            .write_all(b"{\"ev\":\"action\",\"act\":\"stop\",\"x\":120,\"y\":70,\"ms\":999}\n")
            .unwrap();
        let wait_stop = Instant::now() + Duration::from_millis(500);
        let mut saw_stop = false;
        while Instant::now() < wait_stop {
            if let Ok(g) = hub.lock()
                && g.console.as_ref().is_some_and(|c| {
                    c.recent_events
                        .iter()
                        .any(|e| e.detail["act"] == "stop" && e.detail["accepted"] == true)
                })
            {
                saw_stop = true;
                break;
            }
            thread::sleep(Duration::from_millis(10));
        }
        assert!(
            saw_stop,
            "console STOP stalled while host mutex was held ({:?})",
            sent_at.elapsed()
        );
        assert!(sent_at.elapsed() < Duration::from_millis(500));

        stop.store(true, Ordering::SeqCst);
        worker.join().unwrap();
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn alias_collision_is_rejected_on_open() {
        let (_master, slave_path) = open_pty_pair();
        let alias = std::env::temp_dir().join(format!(
            "moused-console-alias-test-{}.tty",
            std::process::id()
        ));
        let _ = fs::remove_file(&alias);
        std::os::unix::fs::symlink(&slave_path, &alias).expect("create symlink alias");

        let res = ConsolePort::open(&slave_path, &[alias.to_string_lossy().into_owned()]);
        let _ = fs::remove_file(&alias);
        assert!(
            res.is_err(),
            "ConsolePort::open must reject a port reserved via symlink alias"
        );
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn missing_handshake_times_out_session_promptly() {
        let (_master, slave_path) = open_pty_pair();
        let mut port = ConsolePort::open(&slave_path, &[]).expect("open pty");
        let hub = Arc::new(Mutex::new(make_test_hub(false, "replay")));
        let camera = Arc::new(CameraStream::new(None));
        let stop = Arc::new(AtomicBool::new(false));
        let standby =
            StandbyCoordinator::new(0, UsbPortPowerControl::disabled(), false, false, false)
                .with_console(true);

        let started = Instant::now();
        let res = run_session_with_handshake_timeout(
            &mut port,
            &hub,
            &camera,
            &stop,
            &standby,
            Duration::from_millis(200),
        );
        assert!(
            res.as_ref()
                .is_err_and(|e| e.kind() == io::ErrorKind::TimedOut),
            "expected TimedOut when console sends no boot/pong, got: {res:?}"
        );
        assert!(started.elapsed() < Duration::from_secs(2));
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn standby_fails_cleanly_when_console_worker_never_pauses() {
        let standby =
            StandbyCoordinator::new(0, UsbPortPowerControl::disabled(), false, false, false)
                .with_console(true);
        let stop = Arc::new(AtomicBool::new(false));
        // Console worker never sets `set_console_paused(true)`.
        let res = standby.enter_standby("test", || {}, || false, &stop);
        assert!(res.is_err(), "standby must fail if console does not pause");
        assert!(
            !standby.is_standby(),
            "failed standby must roll back standby_requested"
        );
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn pty_end_to_end_bridge_handles_sync_post_flood_standby_and_clean_exit() {
        let (mut master, slave_path) = open_pty_pair();

        // Bind ephemeral listeners and pass them directly to run_daemon_with_listeners().
        let tcp_listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let http_listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let tcp_addr = tcp_listener.local_addr().unwrap().to_string();
        let http_addr = http_listener.local_addr().unwrap().to_string();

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
            run_daemon_with_listeners(cfg, tcp_listener, Some(http_listener), stop_bg)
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

        // Send simulated console boot + IMU + events over PTY master into moused.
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

        // Verify GET /console and GET /status reflect session_ready + ingested IMU + events.
        let check_deadline = Instant::now() + Duration::from_secs(2);
        let mut saw_imu = false;
        while Instant::now() < check_deadline {
            let (c, b) = http_req(&http_addr, "GET", "/console", "");
            if c == 200
                && let Ok(v) = serde_json::from_str::<Value>(&b)
                && v["session_ready"] == true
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
            "GET /console did not observe session_ready + ingested IMU & events"
        );

        let (sc, sb) = http_req(&http_addr, "GET", "/status", "");
        assert_eq!(sc, 200);
        let sv: Value = serde_json::from_str(&sb).unwrap();
        assert_eq!(sv["console"]["connected"], true);
        assert_eq!(sv["console"]["session_ready"], true);
        assert_eq!(sv["console"]["fw"], "mouse-console-0.1");

        // B3 regression: flood the PTY with continuous incoming IMU frames while requesting
        // standby; standby must pause the console worker cleanly and return 200 promptly.
        let flood_stop = Arc::new(AtomicBool::new(false));
        let flood_stop_bg = Arc::clone(&flood_stop);
        let (tx_master_done, rx_master_done) = mpsc::channel();
        let flood_thread = thread::spawn(move || {
            let spam = b"{\"ev\":\"imu\",\"p\":10,\"r\":-10,\"yr\":0,\"vib\":5,\"surf\":\"still\",\"cal\":true,\"ax\":0,\"ay\":0,\"az\":-1000,\"ms\":9999}\n";
            while !flood_stop_bg.load(Ordering::Relaxed) {
                let _ = master.write_all(spam);
                thread::sleep(Duration::from_millis(2));
            }
            let _ = tx_master_done.send(master);
        });

        let standby_started = Instant::now();
        let (sbc, sbb) = http_req(&http_addr, "POST", "/standby", r#"{"enabled":true}"#);
        assert_eq!(sbc, 200, "standby under RX flood failed: {sbb}");
        assert!(
            standby_started.elapsed() < Duration::from_secs(1),
            "standby took too long under RX flood: {:?}",
            standby_started.elapsed()
        );
        let (cc, cb) = http_req(&http_addr, "GET", "/console", "");
        assert_eq!(cc, 200);
        let cv: Value = serde_json::from_str(&cb).unwrap();
        assert_eq!(cv["connected"], false);
        assert_eq!(cv["session_ready"], false);

        flood_stop.store(true, Ordering::SeqCst);
        let _ = flood_thread.join();
        let _master = rx_master_done.recv().ok();

        stop.store(true, Ordering::SeqCst);
        let daemon_res = daemon_handle.join().expect("daemon thread panicked");
        assert!(
            daemon_res.is_ok(),
            "daemon exited with error: {daemon_res:?}"
        );
    }

    fn make_driving_test_hub() -> (HubState, std::sync::mpsc::Receiver<String>) {
        let (uart_tx, uart_rx) = std::sync::mpsc::sync_channel::<String>(32);
        let mut hub = HubState::new(
            "replay".to_owned(),
            Instant::now(),
            None,
            None,
            0,
            None,
            false,
            None,
            true,
            Some(uart_tx),
        );
        hub.world.rig = mouse_sim::rig::SensorRig::Centered;
        hub.console = Some(ConsoleState::new("auto".to_owned()));
        let _ =
            hub.power
                .set_tether_state(TetherState::Disconnected, "operator", 100, now_unix_s());
        let now_ms = hub.mono_ms();
        hub.observe_event(StreamEvent::Telemetry {
            mono_ms: now_ms,
            v_volts: 12.0,
            pan_deg: None,
            tilt_deg: None,
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            l_mps: 0.0,
            r_mps: 0.0,
            gz_raw: 0,
            raw_esp32: Some(
                "{\"T\":1001,\"L\":0.0,\"R\":0.0,\"v\":1200,\"fw\":8,\"ms\":10000,\"stall\":0,\"stalls\":0,\"rec_l\":0,\"rec_r\":0}\r\n"
                    .to_owned(),
            ),
        });
        hub.observe_scan_raw(1, now_ms, 0, &crate::motion::tests_helper_clear_scan());
        (hub, uart_rx)
    }

    #[test]
    fn lift_cutout_stops_motion_latches_blocks_resume_pauses_map_and_clears_on_stop() {
        let (mut hub, _uart_rx) = make_driving_test_hub();

        // Pre-session lift must NOT latch or mark pose uncertain.
        let _ = handle_incoming_line(&mut hub, r#"{"ev":"lift","ms":50}"#);
        assert!(!hub.lift.latched);
        assert!(!hub.world.pose_uncertain());

        // Sync session, start Cruise, and advance one roam tick so wheels are actively driving.
        let _ = handle_incoming_line(&mut hub, r#"{"ev":"boot","fw":"mouse-console-0.1"}"#);
        let now_ms = hub.mono_ms();
        let (code, _) = hub.start_roam(now_ms, default_roam_config());
        assert_eq!(code, 202);
        assert!(hub.active_roam.is_some());
        let drv_out = hub
            .motion
            .set_drive(
                now_ms + 10,
                crate::motion::DriveRequest {
                    v_mps: 0.14,
                    omega_rps: 0.0,
                    lease_ms: 400,
                    allow_reverse: false,
                },
            )
            .unwrap();
        hub.apply_motion_outputs(now_ms + 10, drv_out);
        assert!(hub.motion.is_actively_driving());

        // Lift while cruising -> immediate cutout, roam abort, LiftDetected stop, lift_latched, pose_uncertain.
        let rev_before = hub.world.map_revision();
        let _ = handle_incoming_line(&mut hub, r#"{"ev":"lift","ms":200}"#);
        assert!(hub.active_roam.is_none());
        assert_eq!(
            hub.motion.status(hub.mono_ms()).last_stop_reason,
            Some(StopReason::LiftDetected)
        );
        assert!(hub.lift.latched);
        assert!(hub.world.pose_uncertain());
        assert_eq!(hub.world.pose_uncertain_reason(), Some("console_lift"));

        // Telemetry frame reports LIFTED! while airborne/latched.
        let frame = build_telemetry_frame(&mut hub, None);
        let fv: Value = serde_json::from_str(frame.trim()).unwrap();
        assert_eq!(fv["mood"], "surprised");
        assert_eq!(fv["pill"], "LIFTED!");
        assert_eq!(fv["lifted"], true);

        // Attempting to resume Cruise while latched must be rejected (409).
        let (res_code, res_val) = hub.start_roam(hub.mono_ms(), default_roam_config());
        assert_eq!(res_code, 409);
        assert!(res_val["error"].as_str().unwrap().contains("lifted"));

        // Mid-air LiDAR scans must NOT integrate into the 2D occupancy map OR refresh MotionSupervisor's
        // movement-clearance LiDAR while airborne, while still keeping scans_total alive.
        let scans_before = hub.scans_total;
        hub.observe_scan_raw(
            2,
            hub.mono_ms() + 100,
            0,
            &crate::motion::tests_helper_clear_scan(),
        );
        assert_eq!(hub.scans_total, scans_before + 1);
        assert_eq!(
            hub.world.map_revision(),
            rev_before,
            "airborne scan must not smear 2D occupancy map"
        );

        // B2: Pre-lift stationary telemetry, unsynchronized console STOP, wrong lift_event_id,
        // and moving post-lift telemetry MUST ALL fail to clear lift_latched!
        let lift_id = hub.lift.event_id;
        assert_eq!(lift_id, 1);
        // Simulate a pre-lift stationary sample delivered in the same host
        // millisecond as the cutout, independent of the test runner's speed.
        let Some(StreamEvent::Telemetry { mono_ms, .. }) = &mut hub.last_telemetry else {
            panic!("expected stationary telemetry");
        };
        *mono_ms = hub.lift.detected_mono_ms.unwrap();
        assert!(!hub.acknowledge_lift_if_stationary(Some(lift_id)));
        assert!(hub.lift.latched);

        // Fresh post-lift telemetry that is still moving -> cannot clear.
        let post_move_ms = hub.mono_ms() + 10;
        hub.observe_event(StreamEvent::Telemetry {
            mono_ms: post_move_ms,
            v_volts: 12.0,
            pan_deg: None,
            tilt_deg: None,
            odl_cm: 1.0,
            odr_cm: 1.0,
            el_ticks: Some(10),
            er_ticks: Some(10),
            l_mps: 0.12,
            r_mps: 0.12,
            gz_raw: 0,
            raw_esp32: None,
        });
        assert!(!hub.acknowledge_lift_if_stationary(Some(lift_id)));
        assert!(hub.lift.latched);

        // Fresh post-lift stationary telemetry, but wrong lift_event_id -> cannot clear.
        let post_still_ms = hub.mono_ms() + 20;
        hub.observe_event(StreamEvent::Telemetry {
            mono_ms: post_still_ms,
            v_volts: 12.0,
            pan_deg: None,
            tilt_deg: None,
            odl_cm: 1.0,
            odr_cm: 1.0,
            el_ticks: Some(10),
            er_ticks: Some(10),
            l_mps: 0.0,
            r_mps: 0.0,
            gz_raw: 0,
            raw_esp32: None,
        });
        assert!(!hub.acknowledge_lift_if_stationary(Some(lift_id + 99)));
        assert!(hub.lift.latched);

        // Unsynchronized console STOP stops wheels immediately but MUST NOT clear lift_latched.
        hub.console.as_mut().unwrap().session_ready = false;
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"action","act":"stop","x":120,"y":70,"ms":290}"#,
        );
        assert!(hub.lift.latched);
        hub.console.as_mut().unwrap().session_ready = true;

        // Synchronized console STOP with fresh post-lift stationary telemetry clears lift_latched!
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"action","act":"stop","x":120,"y":70,"ms":300}"#,
        );
        assert!(!hub.lift.latched);
        assert!(hub.world.pose_uncertain());

        // B4: Even after clearing lift_latched, movement MUST remain blocked (503) until a fresh
        // GROUNDED scan arrives (the earlier airborne scan was excluded!).
        let (no_scan_code, no_scan_val) = hub.start_roam(hub.mono_ms(), default_roam_config());
        assert_eq!(
            no_scan_code, 503,
            "expected 503 without grounded scan: {no_scan_val}"
        );

        // Once a fresh grounded scan arrives, motion resumes cleanly.
        hub.observe_scan_raw(
            3,
            hub.mono_ms() + 120,
            0,
            &crate::motion::tests_helper_clear_scan(),
        );
        let (ok_code, _) = hub.start_roam(hub.mono_ms() + 120, default_roam_config());
        assert_eq!(ok_code, 202);

        // Resetting map clears pose_uncertain cleanly.
        hub.world.reset_map_at(hub.mono_ms() + 200, true);
        assert!(!hub.world.pose_uncertain());

        // Q1: Idle lift requires positive flat still ground-rest evidence (does NOT blindly expire).
        hub.finish_roam(hub.mono_ms(), "test", Some(StopReason::OperatorStop));
        let _ = handle_incoming_line(&mut hub, r#"{"ev":"lift","ms":500}"#);
        assert!(!hub.lift.latched);
        assert!(hub.lift.is_airborne());
        // Even if hold_until elapsed, tilted IMU keeps airborne hold active.
        hub.lift.hold_until_mono_ms = Some(0);
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"imu","p":450,"r":0,"yr":0,"vib":10,"surf":"still","cal":true,"ax":700,"ay":0,"az":-700,"ms":600}"#,
        );
        assert!(hub.lift.is_airborne());
    }

    #[test]
    fn bump_reflex_stops_drive_stamps_tactile_obstacle_and_triggers_roam_escape() {
        let (mut hub, _uart_rx) = make_driving_test_hub();
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"boot","fw":"mouse-console-0.2","imu":true,"esc":true}"#,
        );

        // 1. Parked bump must NOT trigger reflex or stamp an obstacle.
        let _ = handle_incoming_line(&mut hub, r#"{"ev":"bump","dir":"front","mg":850,"ms":100}"#);
        assert!(hub.world.tactile_obstacles_at(hub.mono_ms()).is_empty());
        assert_eq!(hub.console.as_ref().unwrap().bump_reflex_count, 0);

        // 2. Active drive + vertical bump (carpet seam) or normal carpet chatter (< threshold)
        // must NOT trigger reflex or stamp an obstacle on escalation-capable 0.2 firmware.
        let now_ms = hub.mono_ms();
        let out = hub
            .motion
            .set_drive(
                now_ms,
                crate::motion::DriveRequest {
                    v_mps: 0.14,
                    omega_rps: 0.0,
                    lease_ms: 400,
                    allow_reverse: false,
                },
            )
            .unwrap();
        hub.apply_motion_outputs(now_ms, out);
        hub.pending_replan = Some(PendingReplan {
            step_id: 1,
            target: ReplanTarget::World {
                goal_world: [0.0, 1.0],
                standoff_m: 0.25,
            },
            remaining_attempts: 1,
        });
        let _ = handle_incoming_line(&mut hub, r#"{"ev":"bump","dir":"vert","mg":920,"ms":120}"#);
        let _ = handle_incoming_line(&mut hub, r#"{"ev":"bump","dir":"left","mg":454,"ms":125}"#);
        let _ = handle_incoming_line(&mut hub, r#"{"ev":"bump","dir":"front","mg":520,"ms":130}"#);
        assert!(hub.motion.is_actively_driving());
        assert!(hub.pending_replan.is_some());
        assert!(hub.world.tactile_obstacles_at(hub.mono_ms()).is_empty());
        assert_eq!(hub.console.as_ref().unwrap().bump_reflex_count, 0);

        // High ambient vibration (200 mg RMS) lifts the longitudinal SNR floor to 800 mg;
        // a 4 ms escalated peak (750 -> 1004 mg, realistic under 0.2 firmware) crosses and stops.
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"imu","p":0,"r":0,"yr":0,"vib":200,"surf":"rough","cal":true,"ax":0,"ay":0,"az":-1000,"ms":400}"#,
        );
        let _ = handle_incoming_line(&mut hub, r#"{"ev":"bump","dir":"front","mg":750,"ms":404}"#);
        assert!(
            hub.motion.is_actively_driving(),
            "750 mg spike during 200 mg RMS vibration must stay below 4x SNR floor"
        );
        assert_eq!(hub.console.as_ref().unwrap().bump_reflex_count, 0);

        // 3. Active drive + escalated horizontal front bump (1004 mg) -> immediate TactileBump stop,
        // cancels replan, stamps front tactile obstacle, vetoes forward drive (including 0.01 m/s!),
        // vetoes colliding in-place pivots (B6), and allows straight reverse escape.
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"bump","dir":"front","mg":1004,"ms":408}"#,
        );
        assert!(hub.motion.is_idle());
        assert_eq!(
            hub.motion.status(hub.mono_ms()).last_stop_reason,
            Some(StopReason::TactileBump)
        );
        assert!(hub.pending_replan.is_none());
        assert_eq!(hub.world.tactile_obstacles_at(hub.mono_ms()).len(), 1);
        assert_eq!(hub.console.as_ref().unwrap().bump_reflex_count, 1);

        let now_ms = hub.mono_ms();
        // B6: even slow 0.01 m/s hard-wall forward drive must be vetoed.
        let slow_fwd_res = hub.motion.set_drive(
            now_ms,
            crate::motion::DriveRequest {
                v_mps: 0.01,
                omega_rps: 0.0,
                lease_ms: 300,
                allow_reverse: false,
            },
        );
        assert!(
            slow_fwd_res.is_err(),
            "0.01 m/s forward drive into front tactile obstacle must be vetoed"
        );
        // B6: pure drive pivot and explicit StepMove::Pivot must be vetoed when sweeping through contact.
        let pure_pivot_res = hub.motion.set_drive(
            now_ms,
            crate::motion::DriveRequest {
                v_mps: 0.0,
                omega_rps: 1.0,
                lease_ms: 300,
                allow_reverse: false,
            },
        );
        assert!(
            pure_pivot_res.is_err(),
            "pure drive pivot sweeping through 5 mm front tactile contact must be vetoed"
        );
        let step_pivot_res = hub
            .motion
            .start_step(now_ms, crate::motion::StepMove::Pivot { angle_deg: 60.0 });
        assert!(
            step_pivot_res.is_err(),
            "explicit StepMove::Pivot sweeping through front tactile contact must be vetoed"
        );

        let rev_res = hub.motion.set_drive(
            now_ms,
            crate::motion::DriveRequest {
                v_mps: -0.08,
                omega_rps: 0.0,
                lease_ms: 300,
                allow_reverse: true,
            },
        );
        assert!(
            rev_res.is_ok(),
            "reverse escape away from front tactile obstacle must stay allowed: {rev_res:?}"
        );
        let stop_out = hub.motion.stop(now_ms, StopReason::OperatorStop);
        hub.apply_motion_outputs(now_ms, stop_out);

        // 4. B1 regression: horizontal bump during StepPhase::Settling cancels pending_replan
        // and records the tactile obstacle so settling completion cannot launch step #2.
        hub.world.reset_map_at(now_ms + 5, true);
        hub.observe_scan_raw(2, now_ms + 8, 0, &crate::motion::tests_helper_clear_scan());
        let (_step_id, step_out) = hub
            .motion
            .start_step(
                now_ms + 10,
                crate::motion::StepMove::Forward {
                    distance_m: 0.30,
                    speed_mps: Some(0.14),
                },
            )
            .unwrap();
        hub.apply_motion_outputs(now_ms + 10, step_out);
        let settle_out = hub.motion.stop(now_ms + 15, StopReason::ObstacleVeto);
        hub.apply_motion_outputs(now_ms + 15, settle_out);
        assert_eq!(hub.motion.status(now_ms + 15).mode, "settling");
        hub.pending_replan = Some(PendingReplan {
            step_id: 1,
            target: ReplanTarget::World {
                goal_world: [0.0, 1.0],
                standoff_m: 0.25,
            },
            remaining_attempts: 1,
        });
        let _ = handle_incoming_line(&mut hub, r#"{"ev":"bump","dir":"front","mg":820,"ms":450}"#);
        assert!(
            hub.pending_replan.is_none(),
            "bump during StepPhase::Settling must cancel pending_replan"
        );
        assert_eq!(hub.world.tactile_obstacles_at(hub.mono_ms()).len(), 1);
        let settle_done = hub.motion.stop(now_ms + 20, StopReason::OperatorStop);
        hub.apply_motion_outputs(now_ms + 20, settle_done);

        // 5. B1 legacy-firmware rollout safety: pre-escalation 0.1 firmware (no `esc:true`)
        // still stops on a 450 mg frontal ramp leading edge (420 mg floor) while rejecting
        // 454 mg lateral carpet chatter (950 mg floor).
        let (mut legacy_hub, _rx_leg) = make_driving_test_hub();
        let _ = handle_incoming_line(
            &mut legacy_hub,
            r#"{"ev":"boot","fw":"mouse-console-0.1","imu":true}"#,
        );
        let t_leg = legacy_hub.mono_ms();
        let out = legacy_hub
            .motion
            .set_drive(
                t_leg,
                crate::motion::DriveRequest {
                    v_mps: 0.12,
                    omega_rps: 0.0,
                    lease_ms: 400,
                    allow_reverse: false,
                },
            )
            .unwrap();
        legacy_hub.apply_motion_outputs(t_leg, out);
        let _ = handle_incoming_line(
            &mut legacy_hub,
            r#"{"ev":"bump","dir":"left","mg":454,"ms":300}"#,
        );
        assert!(
            legacy_hub.motion.is_actively_driving(),
            "legacy 0.1 lateral chatter (454 mg) must not halt drive"
        );
        let _ = handle_incoming_line(
            &mut legacy_hub,
            r#"{"ev":"bump","dir":"front","mg":450,"ms":400}"#,
        );
        assert!(
            legacy_hub.motion.is_idle(),
            "legacy 0.1 frontal leading edge (450 mg) must stop safely"
        );

        // 6. Cruise + rear bump -> queues forward tactile_retreat (+1) so Cruise retreats away
        // from the rear contact instead of pivoting through it.
        let (mut roam_hub, _rx2) = make_driving_test_hub();
        let _ = handle_incoming_line(
            &mut roam_hub,
            r#"{"ev":"boot","fw":"mouse-console-0.2","imu":true,"esc":true}"#,
        );
        let t0 = roam_hub.mono_ms();
        let (code, _) = roam_hub.start_roam(t0, default_roam_config());
        assert_eq!(code, 202);
        let _ = handle_incoming_line(
            &mut roam_hub,
            r#"{"ev":"bump","dir":"rear","mg":740,"ms":200}"#,
        );
        assert!(
            roam_hub.active_roam.is_some(),
            "Cruise should escape instead of aborting on first bump"
        );
        assert_eq!(
            roam_hub
                .active_roam
                .as_ref()
                .unwrap()
                .tactile_retreat
                .map(|(d, _)| d),
            Some(1),
            "rear bump must queue forward (+1) tactile retreat"
        );
        let last_ev = roam_hub
            .console
            .as_ref()
            .unwrap()
            .recent_events
            .back()
            .unwrap();
        assert_eq!(last_ev.detail["reflex_triggered"], true);
        assert_eq!(last_ev.detail["roam_escaping"], true);
        assert_eq!(last_ev.detail["obstacle_marked"], true);

        // 7. B2 regression: qualifying lateral side bump (>= 950 mg) keeps contact-local
        // geometry (±0.17 m) so translating turns back into either flank ARE vetoed, straight
        // parallel reverse escape IS allowed with real reverse wheel output, and Cruise queues
        // straight reverse tactile_retreat (-1) to clear the flank before pivoting.
        for (dir, turn_into_omega) in [("right", 1.0_f64), ("left", -1.0_f64)] {
            let (mut side_hub, _rx3) = make_driving_test_hub();
            let _ = handle_incoming_line(
                &mut side_hub,
                r#"{"ev":"boot","fw":"mouse-console-0.2","imu":true,"esc":true}"#,
            );
            let t_side = side_hub.mono_ms();
            let (code, _) = side_hub.start_roam(t_side, default_roam_config());
            assert_eq!(code, 202);
            let _ = handle_incoming_line(
                &mut side_hub,
                &format!(r#"{{"ev":"bump","dir":"{dir}","mg":980,"ms":220}}"#),
            );
            assert_eq!(
                side_hub
                    .world
                    .tactile_obstacles_at(side_hub.mono_ms())
                    .len(),
                1
            );
            assert_eq!(
                side_hub
                    .active_roam
                    .as_ref()
                    .unwrap()
                    .tactile_retreat
                    .map(|(d, _)| d),
                Some(-1),
                "{dir} bump during Cruise must queue straight reverse retreat"
            );
            // Translating forward turn into the contacted flank MUST be vetoed.
            let into_res = side_hub.motion.set_drive(
                side_hub.mono_ms(),
                crate::motion::DriveRequest {
                    v_mps: 0.12,
                    omega_rps: turn_into_omega,
                    lease_ms: 300,
                    allow_reverse: false,
                },
            );
            assert!(
                into_res.is_err(),
                "forward turn into {dir} flank contact must be vetoed: {into_res:?}"
            );
            // Straight reverse parallel to the flank MUST succeed AND emit non-zero reverse wheels.
            let rev_out = side_hub
                .motion
                .set_drive(
                    side_hub.mono_ms(),
                    crate::motion::DriveRequest {
                        v_mps: -0.08,
                        omega_rps: 0.0,
                        lease_ms: 300,
                        allow_reverse: true,
                    },
                )
                .expect("straight parallel reverse away from flank must be allowed");
            side_hub.apply_motion_outputs(side_hub.mono_ms(), rev_out);
            let st = side_hub.motion.status(side_hub.mono_ms());
            assert!(
                st.cmd_left_mps < -0.01 && st.cmd_right_mps < -0.01,
                "straight reverse escape must emit non-zero reverse wheel commands: {st:?}"
            );
        }

        // 8. B3 regression: stale/previous-session IMU vibration must NEVER raise the bump
        // threshold after boot/reboot, IMU unhealthy pong, or delayed device_ms gap.
        for case in ["boot_reset", "pong_unhealthy", "delayed_device_ms"] {
            let (mut b3_hub, _rx_b3) = make_driving_test_hub();
            let _ = handle_incoming_line(
                &mut b3_hub,
                r#"{"ev":"boot","fw":"mouse-console-0.2","imu":true,"esc":true}"#,
            );
            let t_b3 = b3_hub.mono_ms();
            let out = b3_hub
                .motion
                .set_drive(
                    t_b3,
                    crate::motion::DriveRequest {
                        v_mps: 0.12,
                        omega_rps: 0.0,
                        lease_ms: 400,
                        allow_reverse: false,
                    },
                )
                .unwrap();
            b3_hub.apply_motion_outputs(t_b3, out);
            // Seed 200 mg RMS vibration (would raise longitudinal floor to 800 mg if still valid).
            let _ = handle_incoming_line(
                &mut b3_hub,
                r#"{"ev":"imu","p":0,"r":0,"yr":0,"vib":200,"surf":"rough","cal":true,"ax":0,"ay":0,"az":-1000,"ms":2000}"#,
            );
            let bump_ms = match case {
                "boot_reset" => {
                    let _ = handle_incoming_line(
                        &mut b3_hub,
                        r#"{"ev":"boot","fw":"mouse-console-0.2","imu":true,"esc":true}"#,
                    );
                    30
                }
                "pong_unhealthy" => {
                    let _ = handle_incoming_line(&mut b3_hub, r#"{"ev":"pong","imu":false}"#);
                    2010
                }
                "delayed_device_ms" => 4200,
                _ => unreachable!(),
            };
            let _ = handle_incoming_line(
                &mut b3_hub,
                &format!(r#"{{"ev":"bump","dir":"front","mg":750,"ms":{bump_ms}}}"#),
            );
            assert!(
                b3_hub.motion.is_idle(),
                "B3 case {case}: 750 mg front bump must fall back to 700 mg base and stop"
            );
            let ev = b3_hub
                .console
                .as_ref()
                .unwrap()
                .recent_events
                .back()
                .unwrap();
            assert_eq!(
                ev.detail["threshold_mg"], 700,
                "B3 case {case}: threshold must fall back to 700 mg"
            );
        }
    }

    #[test]
    fn surface_vibration_tracks_rough_streak_resets_after_gap_and_persists_in_all_diagnostics() {
        let (mut hub, _uart_rx) = make_driving_test_hub();
        let _ = handle_incoming_line(&mut hub, r#"{"ev":"boot","fw":"mouse-console-0.1"}"#);
        let (code, _) = hub.start_roam(hub.mono_ms(), default_roam_config());
        assert_eq!(code, 202);

        // Normal plush-rug cruising (115 mg RMS) stays smooth even if older firmware emits "rough".
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"imu","p":0,"r":0,"yr":0,"vib":115,"surf":"rough","cal":true,"ax":0,"ay":0,"az":-1000,"ms":100}"#,
        );
        let snap0 = hub
            .console
            .as_ref()
            .unwrap()
            .surface_snapshot(hub.mono_ms())
            .expect("fresh surface");
        assert!(!snap0.rough_active);
        assert_eq!(snap0.surface, "smooth");
        assert_eq!(snap0.rough_transitions, 0);

        // Sustained rough/carpet-edge vibration samples (>= 160 mg RMS).
        for ms in [300_u64, 550, 800] {
            thread::sleep(Duration::from_millis(160));
            let _ = handle_incoming_line(
                &mut hub,
                &format!(
                    r#"{{"ev":"imu","p":12,"r":-8,"yr":4,"vib":185,"surf":"rough","cal":true,"ax":20,"ay":-10,"az":-995,"ms":{ms}}}"#
                ),
            );
        }
        let snap1 = hub
            .console
            .as_ref()
            .unwrap()
            .surface_snapshot(hub.mono_ms())
            .expect("fresh rough surface");
        assert!(
            snap1.rough_active,
            "expected rough_active after sustained rough samples: {snap1:?}"
        );
        assert_eq!(snap1.surface, "rough");
        assert_eq!(snap1.rough_transitions, 1);

        // Prometheus metrics expose console vibration, rough flag, lift latch, and tactile counts.
        let metrics = hub.metrics_text();
        assert!(metrics.contains("mouse_console_vib_rms_mg 185"));
        assert!(metrics.contains("mouse_console_surface_rough 1"));
        assert!(metrics.contains("mouse_console_lift_latched 0"));
        assert!(metrics.contains("mouse_world_pose_uncertain 0"));

        // N2 regression: stale 200 mg rough sample -> >1.5 s gap -> fresh 5 mg still sample must
        // reset transient EMA/streak so rough_active is false and vib_ema_mg == 5.0!
        let mut tracker = ConsoleSurfaceTracker::default();
        let rough_sample = ConsoleImuSample {
            mono_ms: 1_000,
            device_ms: 1_000,
            pitch_deg: 0.0,
            roll_deg: 0.0,
            yaw_dps: 0.0,
            vib_rms_mg: 200,
            surface: "rough".to_owned(),
            cal_locked: true,
            ax_mg: 0,
            ay_mg: 0,
            az_mg: -1000,
            gx_ddps: None,
            gy_ddps: None,
            gz_ddps: None,
        };
        tracker.observe(1_000, &rough_sample, true);
        let still_sample = ConsoleImuSample {
            mono_ms: 6_000,
            device_ms: 6_000,
            vib_rms_mg: 5,
            surface: "still".to_owned(),
            ..rough_sample
        };
        tracker.observe(6_000, &still_sample, false);
        let after_gap = tracker
            .snapshot(6_000, Some(&still_sample))
            .expect("fresh still sample");
        assert!(
            !after_gap.rough_active,
            "stale rough history must not reactivate rough_active after 5 s gap: {after_gap:?}"
        );
        assert!((after_gap.vib_ema_mg - 5.0).abs() < 1e-6);
        assert_eq!(after_gap.rough_transitions, 1);

        // N1 regression: deterministic streak activation while EMA < 160, hysteresis retention
        // at 120 mg, clearing at 119 mg, and non-accumulation of isolated spikes across 130 mg.
        let mk = |t_ms: u64, vib_rms_mg: u16| ConsoleImuSample {
            mono_ms: t_ms,
            device_ms: t_ms,
            pitch_deg: 0.0,
            roll_deg: 0.0,
            yaw_dps: 0.0,
            vib_rms_mg,
            surface: "rough".to_owned(),
            cal_locked: true,
            ax_mg: 0,
            ay_mg: 0,
            az_mg: -1000,
            gx_ddps: None,
            gy_ddps: None,
            gz_ddps: None,
        };
        let mut tr = ConsoleSurfaceTracker::default();
        let s0 = mk(1_000, 115);
        tr.observe(1_000, &s0, true);
        assert!(!tr.snapshot(1_000, Some(&s0)).unwrap().rough_active);
        let s1 = mk(1_200, 160);
        tr.observe(1_200, &s1, true);
        assert!(!tr.snapshot(1_200, Some(&s1)).unwrap().rough_active);
        let s2 = mk(1_400, 160);
        tr.observe(1_400, &s2, true);
        let snap_act = tr.snapshot(1_400, Some(&s2)).unwrap();
        assert!(
            snap_act.vib_ema_mg < 160.0 && snap_act.rough_active,
            "400 ms consecutive streak must activate rough_active while EMA < 160: {snap_act:?}"
        );
        let s3 = mk(1_600, 120);
        tr.observe(1_600, &s3, true);
        assert!(
            tr.snapshot(1_600, Some(&s3)).unwrap().rough_active,
            "120 mg deadband must retain active rough hysteresis"
        );
        let s4 = mk(1_800, 119);
        tr.observe(1_800, &s4, true);
        assert!(
            !tr.snapshot(1_800, Some(&s4)).unwrap().rough_active,
            "119 mg calm sample must clear rough_active"
        );

        // Separated 185 mg spikes interrupted by 130 mg deadband samples must NOT accumulate.
        let mut tr_sep = ConsoleSurfaceTracker::default();
        for (i, vib) in [115_u16, 185, 130, 130, 130, 185, 130]
            .into_iter()
            .enumerate()
        {
            let t = 1_000 + (i as u64) * 200;
            let s = mk(t, vib);
            tr_sep.observe(t, &s, true);
            let sn = tr_sep.snapshot(t, Some(&s)).unwrap();
            assert!(
                !sn.rough_active,
                "isolated spike at step {i} (vib={vib}) must not activate rough_active: {sn:?}"
            );
        }

        // N1 regression: trigger a real NoEncoderProgress fault inside MotionSupervisor while rough
        // surface context is active and verify stream output, recent_effectiveness_events,
        // motion_fault, AND last_trace ALL preserve identical surface annotations!
        hub.finish_roam(hub.mono_ms(), "test", Some(StopReason::OperatorStop));
        let t_start = hub.mono_ms() + 10;
        hub.observe_event(StreamEvent::Telemetry {
            mono_ms: t_start,
            v_volts: 12.0,
            pan_deg: None,
            tilt_deg: None,
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            l_mps: 0.0,
            r_mps: 0.0,
            gz_raw: 0,
            raw_esp32: Some(format!(
                "{{\"T\":1001,\"L\":0.0,\"R\":0.0,\"v\":1200,\"fw\":8,\"ms\":{},\"pl\":0,\"pr\":0}}\r\n",
                10_000 + t_start
            )),
        });
        hub.observe_scan_raw(2, t_start, 0, &crate::motion::tests_helper_clear_scan());
        hub.sync_console_surface_to_motion(t_start);
        let (_step_id, step_out) = hub
            .motion
            .start_step(
                t_start,
                crate::motion::StepMove::Forward {
                    distance_m: 0.40,
                    speed_mps: Some(0.14),
                },
            )
            .unwrap();
        hub.apply_motion_outputs(t_start, step_out);
        let clear_scan = crate::motion::tests_helper_clear_scan();
        let mut emitted = None;
        for step_i in 0..80_u64 {
            let t = t_start + 20 * (step_i + 1);
            if step_i % 5 == 0 {
                hub.motion.observe_lidar_on(t, &clear_scan, hub.world.rig);
            }
            let out = hub.motion.tick(t);
            hub.apply_motion_outputs(t, out);
            let tel_out = hub.motion.observe_telemetry(crate::motion::TelemetryInput {
                mono_ms: t,
                v_volts: 12.0,
                l_mps: 0.0,
                r_mps: 0.0,
                odl_cm: 0.0,
                odr_cm: 0.0,
                el_ticks: Some(0),
                er_ticks: Some(0),
                gz_raw: 0,
                raw_line: Some(format!(
                    "{{\"T\":1001,\"L\":0.0,\"R\":0.0,\"v\":1200,\"fw\":8,\"ms\":{},\"pl\":220,\"pr\":220}}\r\n",
                    10_000 + t
                )),
            });
            if let Some(ev) = tel_out.effectiveness_events.first() {
                emitted = Some(ev.clone());
                break;
            }
        }
        let stream_ev = emitted.expect("expected NoEncoderProgress fault");
        // Finish settling so CompletedStep + last_trace are finalized too.
        let settle_end = t_start + 2_000;
        for dt in (0..=400).step_by(50) {
            let t = settle_end + dt;
            let _ = hub.motion.observe_telemetry(crate::motion::TelemetryInput {
                mono_ms: t,
                v_volts: 12.0,
                l_mps: 0.0,
                r_mps: 0.0,
                odl_cm: 0.0,
                odr_cm: 0.0,
                el_ticks: Some(0),
                er_ticks: Some(0),
                gz_raw: 0,
                raw_line: Some(format!(
                    "{{\"T\":1001,\"L\":0.0,\"R\":0.0,\"v\":1200,\"fw\":8,\"ms\":{},\"pl\":0,\"pr\":0}}\r\n",
                    10_000 + t
                )),
            });
            let _ = hub.motion.tick(t);
        }
        let st = hub.motion.status(settle_end + 400);
        let recent_ev = st
            .recent_effectiveness_events
            .iter()
            .find(|e| e.id == stream_ev.id)
            .expect("stored in recent_effectiveness_events");
        let fault_ev = st.motion_fault.as_ref().expect("stored in motion_fault");
        let step_ev = st
            .last_step
            .as_ref()
            .and_then(|ls| {
                ls.effectiveness_events
                    .iter()
                    .find(|e| e.id == stream_ev.id)
            })
            .expect("stored in completed last_step.effectiveness_events");
        assert_eq!(stream_ev.surface.as_deref(), Some("rough"));
        assert_eq!(stream_ev.vib_rms_mg, Some(185));
        assert_eq!(recent_ev.surface.as_deref(), Some("rough"));
        assert_eq!(recent_ev.vib_rms_mg, Some(185));
        assert_eq!(fault_ev.surface.as_deref(), Some("rough"));
        assert_eq!(fault_ev.vib_rms_mg, Some(185));
        assert_eq!(step_ev.surface.as_deref(), Some("rough"));
        assert_eq!(step_ev.vib_rms_mg, Some(185));
        assert!(
            fault_ev
                .possible_causes
                .iter()
                .any(|c| c.contains("rough_surface_or_carpet_edge"))
        );
    }

    #[test]
    fn dual_tof_drop_triggers_lift_holds_in_midair_and_ignores_single_drop_or_upside_down() {
        let (mut hub, _uart_rx) = make_driving_test_hub();
        let front_mount = mouse_sim::tof::Mount {
            forward_mm: 97.6,
            height_mm: 118.9,
            yaw_right_deg: 5.8,
            pitch_down_deg: 7.9,
            roll_right_down_deg: 0.0,
        };
        let rear_mount = mouse_sim::tof::Mount {
            forward_mm: -95.9,
            height_mm: 126.4,
            yaw_right_deg: 180.0,
            pitch_down_deg: 16.0,
            roll_right_down_deg: 0.0,
        };
        hub.world.depth_override = Some((front_mount, "test_front".to_owned()));
        hub.world.rear_depth_override = Some((rear_mount, "test_rear".to_owned()));
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"boot","fw":"mouse-console-0.2","imu":true,"esc":true}"#,
        );
        hub.console.as_mut().unwrap().connected = true;

        let synth = |mount: mouse_sim::tof::Mount, extra_h_mm: f64| -> mouse_sim::tof::Grid {
            let mut g = [[4000u16; 8]; 8];
            for (r, row) in g.iter_mut().enumerate().skip(5) {
                for (c, cell) in row.iter_mut().enumerate() {
                    let ray = mount.ray(c, r);
                    if ray[2] < -0.05 {
                        let d = (mount.height_mm + extra_h_mm) / -ray[2];
                        if (50.0..3800.0).contains(&d) {
                            *cell = d.round() as u16;
                        }
                    }
                }
            }
            g
        };
        hub.started_at -= Duration::from_secs(10);
        let feed_pair = |hub: &mut HubState, front_extra_mm: f64, rear_extra_mm: f64| -> u64 {
            let fg = synth(front_mount, front_extra_mm);
            let rg = synth(rear_mount, rear_extra_mm);
            let mut last = hub.mono_ms();
            for _ in 0..3u64 {
                hub.started_at -= Duration::from_millis(67);
                last = hub.mono_ms();
                hub.world.depth(last, last, Some(fg)).unwrap();
                hub.world.rear_depth(last, last, Some(rg)).unwrap();
                hub.sync_world_to_motion();
                hub.check_dual_tof_lift(last);
            }
            last
        };

        // 1. Flat ground on both ends + steady upside-down IMU must NOT trigger lift by itself.
        let _ = feed_pair(&mut hub, 0.0, 0.0);
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"imu","p":0,"r":0,"yr":0,"vib":5,"surf":"still","cal":true,"ax":0,"ay":0,"az":1000,"ms":1000}"#,
        );
        assert_eq!(hub.lift.count, 0);
        assert_eq!(hub.world.lift_relocations(), 0);
        assert!(!hub.world.pose_uncertain());

        // 2. Front-only drop (ledge) must report FRONT DROP!, NOT LIFTED!
        let _ = feed_pair(&mut hub, 140.0, 0.0);
        assert_eq!(hub.lift.count, 0);
        assert!(!hub.world.pose_uncertain());
        let frame_front_only: Value =
            serde_json::from_str(&build_telemetry_frame(&mut hub, None)).unwrap();
        assert_eq!(frame_front_only["pill"], "FRONT DROP!");
        assert_eq!(frame_front_only["mood"], "drop");
        assert_eq!(frame_front_only["lifted"], false);

        // 3. Rear-only drop (rear ledge) must report REAR DROP!, NOT LIFTED!
        let _ = feed_pair(&mut hub, 0.0, 140.0);
        assert_eq!(hub.lift.count, 0);
        assert!(!hub.world.pose_uncertain());
        let frame_rear_only: Value =
            serde_json::from_str(&build_telemetry_frame(&mut hub, None)).unwrap();
        assert_eq!(frame_rear_only["pill"], "REAR DROP!");
        assert_eq!(frame_rear_only["lifted"], false);

        // 4. Simultaneous front + rear drop (14 cm pickup) -> triggers LIFTED! once,
        // sets pose_uncertain + lift_relocations=1, shows LIFTED! instead of FRONT DROP!, and does not spam lift_count.
        let _ = feed_pair(&mut hub, 140.0, 140.0);
        assert_eq!(hub.lift.count, 1);
        assert_eq!(hub.world.lift_relocations(), 1);
        assert!(hub.lift.is_airborne());
        assert!(hub.world.pose_uncertain());
        assert_eq!(hub.world.pose_uncertain_reason(), Some("tof_dual_drop"));
        let frame_lifted: Value =
            serde_json::from_str(&build_telemetry_frame(&mut hub, None)).unwrap();
        assert_eq!(frame_lifted["pill"], "LIFTED!");
        assert_eq!(frame_lifted["mood"], "surprised");
        assert_eq!(frame_lifted["lifted"], true);
        assert_eq!(frame_lifted["f_drop"], true);
        assert_eq!(frame_lifted["r_drop"], true);
        // Repeated dual-drop bursts while suspended refresh hold without incrementing lift_count.
        let _ = feed_pair(&mut hub, 140.0, 140.0);
        assert_eq!(hub.lift.count, 1);
        assert_eq!(hub.world.lift_relocations(), 1);

        // 5. Carried higher (60 cm -> drops beyond 500 mm horizon, floor_points == 0):
        // flat still upright IMU MUST NOT clear LIFTED! while in midair.
        hub.started_at -= Duration::from_millis(2_500);
        let _ = feed_pair(&mut hub, 600.0, 600.0);
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"imu","p":0,"r":0,"yr":0,"vib":6,"surf":"still","cal":true,"ax":0,"ay":0,"az":-1000,"ms":2000}"#,
        );
        assert!(
            hub.lift.is_airborne(),
            "holding steady in midair (floor_points=0) must NOT clear LIFTED!"
        );
        assert!(hub.lift.ground_rest_since_mono_ms.is_none());

        // 6. Set back down on flat floor (floor_points >= 16) + continuous 15 Hz ToF & 5 Hz flat still IMU
        // for >= 1.0 s -> clears LIFTED!.
        let _ = feed_pair(&mut hub, 0.0, 0.0);
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"imu","p":0,"r":0,"yr":0,"vib":6,"surf":"still","cal":true,"ax":0,"ay":0,"az":-1000,"ms":3000}"#,
        );
        assert!(
            hub.lift.is_airborne(),
            "first grounded IMU sample starts 1.0 s rest timer without clearing immediately"
        );
        for step in 1..=6u64 {
            let _ = feed_pair(&mut hub, 0.0, 0.0);
            let _ = handle_incoming_line(
                &mut hub,
                &format!(
                    r#"{{"ev":"imu","p":0,"r":0,"yr":0,"vib":6,"surf":"still","cal":true,"ax":0,"ay":0,"az":-1000,"ms":{}}}"#,
                    3000 + step * 201
                ),
            );
        }
        assert!(
            !hub.lift.is_airborne(),
            "confirmed flat floor + still IMU for >= 1.0 s must clear idle lift hold"
        );

        // 7. Simultaneous front + rear drop during active drive -> immediate LiftDetected stop + latch,
        // and acknowledge_lift is refused while suspended and allowed once back on solid floor.
        let (mut drv_hub, _rx2) = make_driving_test_hub();
        drv_hub.started_at -= Duration::from_secs(10);
        drv_hub.world.depth_override = Some((front_mount, "test_front".to_owned()));
        drv_hub.world.rear_depth_override = Some((rear_mount, "test_rear".to_owned()));
        let _ = handle_incoming_line(
            &mut drv_hub,
            r#"{"ev":"boot","fw":"mouse-console-0.2","imu":true,"esc":true}"#,
        );
        drv_hub.console.as_mut().unwrap().connected = true;
        // Warm rolling ToF buffers on flat floor while driving.
        let _ = feed_pair(&mut drv_hub, 0.0, 0.0);
        let td0 = drv_hub.mono_ms();
        drv_hub.observe_event(StreamEvent::Telemetry {
            mono_ms: td0,
            v_volts: 12.0,
            pan_deg: None,
            tilt_deg: None,
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            l_mps: 0.0,
            r_mps: 0.0,
            gz_raw: 0,
            raw_esp32: Some(format!(
                "{{\"T\":1001,\"L\":0.0,\"R\":0.0,\"v\":1200,\"fw\":8,\"ms\":{},\"pl\":0,\"pr\":0}}\r\n",
                10_000 + td0
            )),
        });
        drv_hub.observe_scan_raw(2, td0, 0, &crate::motion::tests_helper_clear_scan());
        let out = drv_hub
            .motion
            .set_drive(
                td0,
                crate::motion::DriveRequest {
                    v_mps: 0.12,
                    omega_rps: 0.0,
                    lease_ms: 500,
                    allow_reverse: false,
                },
            )
            .unwrap();
        drv_hub.apply_motion_outputs(td0, out);
        let td1 = feed_pair(&mut drv_hub, 140.0, 140.0);
        assert!(drv_hub.motion.is_idle());
        assert_eq!(
            drv_hub.motion.status(td1).last_stop_reason,
            Some(StopReason::LiftDetected)
        );
        assert!(drv_hub.lift.latched);
        // Fresh stationary post-lift telemetry while STILL suspended must NOT clear latch.
        let ack_id = drv_hub.lift.event_id;
        drv_hub.last_telemetry = Some(StreamEvent::Telemetry {
            mono_ms: drv_hub.mono_ms(),
            v_volts: 12.0,
            pan_deg: None,
            tilt_deg: None,
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            l_mps: 0.0,
            r_mps: 0.0,
            gz_raw: 0,
            raw_esp32: None,
        });
        assert!(
            !drv_hub.acknowledge_lift_if_stationary(Some(ack_id)),
            "acknowledge_lift must be refused while still suspended above ground"
        );
        // Once returned to flat floor, acknowledge_lift succeeds.
        drv_hub.started_at -= Duration::from_millis(100);
        let _ = feed_pair(&mut drv_hub, 0.0, 0.0);
        drv_hub.last_telemetry = Some(StreamEvent::Telemetry {
            mono_ms: drv_hub.mono_ms(),
            v_volts: 12.0,
            pan_deg: None,
            tilt_deg: None,
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            l_mps: 0.0,
            r_mps: 0.0,
            gz_raw: 0,
            raw_esp32: None,
        });
        assert!(
            drv_hub.acknowledge_lift_if_stationary(Some(ack_id)),
            "acknowledge_lift must succeed once stationary back on solid floor"
        );
        assert!(!drv_hub.lift.latched);
    }

    fn d03_tof_mounts() -> (mouse_sim::tof::Mount, mouse_sim::tof::Mount) {
        (
            mouse_sim::tof::Mount {
                forward_mm: 97.6,
                height_mm: 118.9,
                yaw_right_deg: 5.8,
                pitch_down_deg: 7.9,
                roll_right_down_deg: 0.0,
            },
            mouse_sim::tof::Mount {
                forward_mm: -95.9,
                height_mm: 126.4,
                yaw_right_deg: 180.0,
                pitch_down_deg: 16.0,
                roll_right_down_deg: 0.0,
            },
        )
    }

    fn synth_floor_grid(mount: mouse_sim::tof::Mount, extra_h_mm: f64) -> mouse_sim::tof::Grid {
        let mut g = [[4000u16; 8]; 8];
        for (r, row) in g.iter_mut().enumerate().skip(5) {
            for (c, cell) in row.iter_mut().enumerate() {
                let ray = mount.ray(c, r);
                if ray[2] < -0.05 {
                    let d = (mount.height_mm + extra_h_mm) / -ray[2];
                    if (50.0..3800.0).contains(&d) {
                        *cell = d.round() as u16;
                    }
                }
            }
        }
        g
    }

    fn synth_wall_grid(mount: mouse_sim::tof::Mount, wall_dist_mm: f64) -> mouse_sim::tof::Grid {
        let mut g = [[4000u16; 8]; 8];
        let facing = if mount.is_rear_facing() { -1.0 } else { 1.0 };
        for (r, row) in g.iter_mut().enumerate() {
            for (c, cell) in row.iter_mut().enumerate() {
                let ray = mount.ray(c, r);
                let along = ray[1] * facing;
                if along > 0.1 {
                    let d = wall_dist_mm / along;
                    if (50.0..3800.0).contains(&d) {
                        *cell = d.round() as u16;
                    }
                }
            }
        }
        g
    }

    fn inject_stationary_telemetry(hub: &mut HubState) {
        let t = hub.mono_ms();
        hub.observe_event(StreamEvent::Telemetry {
            mono_ms: t,
            v_volts: 12.0,
            pan_deg: None,
            tilt_deg: None,
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            l_mps: 0.0,
            r_mps: 0.0,
            gz_raw: 0,
            raw_esp32: Some(format!(
                "{{\"T\":1001,\"L\":0.0,\"R\":0.0,\"v\":1200,\"fw\":8,\"ms\":{},\"pl\":0,\"pr\":0}}\r\n",
                10_000 + t
            )),
        });
    }

    fn feed_tof_per_role(
        hub: &mut HubState,
        front: Option<mouse_sim::tof::Grid>,
        rear: Option<mouse_sim::tof::Grid>,
        rear_first: bool,
        frames: usize,
    ) -> u64 {
        let mut last = hub.mono_ms();
        for _ in 0..frames {
            hub.started_at -= Duration::from_millis(67);
            last = hub.mono_ms();
            if rear_first {
                hub.world.rear_depth(last, last, rear).unwrap();
                hub.sync_world_to_motion();
                hub.check_dual_tof_lift(last);
                hub.world.depth(last, last, front).unwrap();
                hub.sync_world_to_motion();
                hub.check_dual_tof_lift(last);
            } else {
                hub.world.depth(last, last, front).unwrap();
                hub.sync_world_to_motion();
                hub.check_dual_tof_lift(last);
                hub.world.rear_depth(last, last, rear).unwrap();
                hub.sync_world_to_motion();
                hub.check_dual_tof_lift(last);
            }
        }
        last
    }

    #[test]
    fn dual_tof_lift_without_console_blocks_motion_slam_and_rearms_for_rapid_second_lift() {
        // B1 + B4 regression: without --console, lift latch + hold + SLAM suppression persist
        // while suspended at 600 mm, and a second moving lift 400 ms after ack still latches.
        let (mut hub, _rx) = make_driving_test_hub();
        hub.console = None;
        hub.started_at -= Duration::from_secs(10);
        let (fm, rm) = d03_tof_mounts();
        hub.world.depth_override = Some((fm, "test_front".to_owned()));
        hub.world.rear_depth_override = Some((rm, "test_rear".to_owned()));
        hub.front_tof_configured = true;
        hub.rear_tof_configured = true;

        let fg0 = synth_floor_grid(fm, 0.0);
        let rg0 = synth_floor_grid(rm, 0.0);
        let fg140 = synth_floor_grid(fm, 140.0);
        let rg140 = synth_floor_grid(rm, 140.0);
        let fg600 = synth_floor_grid(fm, 600.0);
        let rg600 = synth_floor_grid(rm, 600.0);

        // Warm floor buffers, start driving at 0.12 m/s.
        let _ = feed_tof_per_role(&mut hub, Some(fg0), Some(rg0), false, 3);
        inject_stationary_telemetry(&mut hub);
        let t0 = hub.mono_ms();
        hub.observe_scan_raw(10, t0, 0, &crate::motion::tests_helper_clear_scan());
        let out = hub
            .motion
            .set_drive(
                t0,
                crate::motion::DriveRequest {
                    v_mps: 0.12,
                    omega_rps: 0.0,
                    lease_ms: 500,
                    allow_reverse: false,
                },
            )
            .unwrap();
        hub.apply_motion_outputs(t0, out);

        // 1. 140 mm pickup while driving -> immediate stop + persistent latch even with console=None.
        let t_lift = feed_tof_per_role(&mut hub, Some(fg140), Some(rg140), false, 3);
        assert!(hub.motion.is_idle());
        assert_eq!(
            hub.motion.status(t_lift).last_stop_reason,
            Some(StopReason::LiftDetected)
        );
        assert!(hub.lift.latched);
        assert_eq!(hub.lift.event_id, 1);
        assert_eq!(hub.lift.count, 1);
        assert_eq!(hub.world.lift_relocations(), 1);
        let mjson = hub.motion_status_json(t_lift);
        assert_eq!(mjson["lift_latched"], true);
        assert_eq!(mjson["lift_event_id"], 1);

        // 2. Raise rover to 600 mm (zero drops, zero floor points): motion & SLAM MUST stay blocked.
        let rev_before = hub.world.map_revision();
        let t_high = feed_tof_per_role(&mut hub, Some(fg600), Some(rg600), false, 3);
        inject_stationary_telemetry(&mut hub);
        hub.observe_scan_raw(11, t_high, 0, &crate::motion::tests_helper_clear_scan());
        assert_eq!(
            hub.world.map_revision(),
            rev_before,
            "airborne scan at 600 mm without console must NOT integrate into SLAM"
        );
        assert!(
            hub.motion_block_reason_at(t_high).is_some(),
            "motion must stay blocked at 600 mm without console"
        );
        let (roam_code, _) = hub.start_roam(t_high, default_roam_config());
        assert_eq!(roam_code, 409);
        // The first 600 mm frame still corroborated the previous drop via
        // the three-frame median. Wait for a burst entirely after that cutout.
        let mixed = hub.acknowledge_lift_with_diagnostics(Some(1));
        assert!(!mixed.acknowledged);
        assert_eq!(mixed.reason, "pre_lift_tof_observation");
        feed_tof_per_role(&mut hub, Some(fg600), Some(rg600), false, 1);
        let diag_high = hub.acknowledge_lift_with_diagnostics(Some(1));
        assert!(!diag_high.acknowledged);
        assert_eq!(diag_high.reason, "no_floor_support");
        assert_eq!(diag_high.tof_clearance.front_floor_points, 0);
        assert_eq!(diag_high.tof_clearance.rear_floor_points, 0);

        // 3. Return to solid floor + stationary telemetry -> acknowledge succeeds without console.
        let _ = feed_tof_per_role(&mut hub, Some(fg0), Some(rg0), false, 3);
        inject_stationary_telemetry(&mut hub);
        let diag_ok = hub.acknowledge_lift_with_diagnostics(Some(1));
        assert!(diag_ok.acknowledged, "expected ack ok: {diag_ok:?}");
        assert!(!hub.lift.latched);
        assert!(!hub.lift.is_airborne());

        // 4. B4: Resume driving 200 ms later and pick up again ~400 ms after first ack ->
        // MUST create fresh event_id=2 and set lift_latched=true (no cross-episode cooldown loss).
        hub.started_at -= Duration::from_millis(200);
        let _ = feed_tof_per_role(&mut hub, Some(fg0), Some(rg0), false, 3);
        inject_stationary_telemetry(&mut hub);
        let t_resume = hub.mono_ms();
        hub.observe_scan_raw(12, t_resume, 0, &crate::motion::tests_helper_clear_scan());
        assert!(hub.motion_block_reason_at(t_resume).is_none());
        let out2 = hub
            .motion
            .set_drive(
                t_resume,
                crate::motion::DriveRequest {
                    v_mps: 0.12,
                    omega_rps: 0.0,
                    lease_ms: 500,
                    allow_reverse: false,
                },
            )
            .unwrap();
        hub.apply_motion_outputs(t_resume, out2);

        let _ = feed_tof_per_role(&mut hub, Some(fg140), Some(rg140), false, 3);
        assert!(hub.motion.is_idle());
        assert!(
            hub.lift.latched,
            "second moving lift 400 ms after ack MUST latch"
        );
        assert_eq!(hub.lift.event_id, 2);
        assert_eq!(hub.lift.count, 2);
        assert_eq!(hub.world.lift_relocations(), 2);
    }

    #[test]
    fn lift_clearance_requires_a_full_floor_burst_after_the_cutout() {
        let (mut hub, _rx) = make_driving_test_hub();
        let (fm, rm) = d03_tof_mounts();
        hub.world.depth_override = Some((fm, "test_front".to_owned()));
        hub.world.rear_depth_override = Some((rm, "test_rear".to_owned()));
        hub.front_tof_configured = true;
        hub.rear_tof_configured = true;
        let front = Some(synth_floor_grid(fm, 0.));
        let rear = Some(synth_floor_grid(rm, 0.));

        // The first frame precedes the lift within a single millisecond.
        let lift_ms = feed_tof_per_role(&mut hub, front, rear, false, 1);
        hub.trigger_lift_cutout(lift_ms, now_unix_s(), 0, "console_lift");
        let t = feed_tof_per_role(&mut hub, front, rear, false, 2);
        let mixed = hub.tof_ground_status_for_lift_clear(t);
        assert_eq!(mixed.reason, "pre_lift_tof_observation");
        assert!(!mixed.front_post_lift && !mixed.rear_post_lift);
        let t = feed_tof_per_role(&mut hub, front, rear, false, 1);
        assert!(hub.tof_ground_status_for_lift_clear(t).grounded);
    }

    #[test]
    fn lift_clearance_rejects_stale_invalid_reset_standby_prelift_hover_and_wall() {
        // B2 + B3 + close-wall diagnostics regression suite.
        let (mut hub, _rx) = make_driving_test_hub();
        hub.started_at -= Duration::from_secs(10);
        let (fm, rm) = d03_tof_mounts();
        hub.world.depth_override = Some((fm, "test_front".to_owned()));
        hub.world.rear_depth_override = Some((rm, "test_rear".to_owned()));
        hub.front_tof_configured = true;
        hub.rear_tof_configured = true;
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"boot","fw":"mouse-console-0.2","imu":true,"esc":true}"#,
        );

        let fg0 = synth_floor_grid(fm, 0.0);
        let rg0 = synth_floor_grid(rm, 0.0);
        let fg60 = synth_floor_grid(fm, 60.0);
        let rg60 = synth_floor_grid(rm, 60.0);
        let fg140 = synth_floor_grid(fm, 140.0);
        let rg140 = synth_floor_grid(rm, 140.0);
        let rg600 = synth_floor_grid(rm, 600.0);
        let fwall180 = synth_wall_grid(fm, 180.0);
        let fwall85 = synth_wall_grid(fm, 85.0);
        let rwall85 = synth_wall_grid(rm, 85.0);

        // Warm floor frames, start driving, then fire console lift (so ToF still holds PRE-LIFT floor!).
        let _ = feed_tof_per_role(&mut hub, Some(fg0), Some(rg0), false, 3);
        inject_stationary_telemetry(&mut hub);
        let t0 = hub.mono_ms();
        hub.observe_scan_raw(20, t0, 0, &crate::motion::tests_helper_clear_scan());
        let out = hub
            .motion
            .set_drive(
                t0,
                crate::motion::DriveRequest {
                    v_mps: 0.12,
                    omega_rps: 0.0,
                    lease_ms: 500,
                    allow_reverse: false,
                },
            )
            .unwrap();
        hub.apply_motion_outputs(t0, out);

        hub.started_at -= Duration::from_millis(20);
        let _ = handle_incoming_line(&mut hub, r#"{"ev":"lift","ms":100}"#);
        assert!(hub.lift.latched);
        let id = hub.lift.event_id;
        inject_stationary_telemetry(&mut hub);

        // Pre-lift floor burst MUST be rejected.
        let d_pre = hub.acknowledge_lift_with_diagnostics(Some(id));
        assert!(!d_pre.acknowledged);
        assert_eq!(d_pre.reason, "pre_lift_tof_observation");

        // Fresh dual drop MUST be rejected.
        let _ = feed_tof_per_role(&mut hub, Some(fg140), Some(rg140), false, 3);
        inject_stationary_telemetry(&mut hub);
        let d_drop = hub.acknowledge_lift_with_diagnostics(Some(id));
        assert!(!d_drop.acknowledged);
        assert_eq!(d_drop.reason, "tof_drop_active");

        // Aged >350 ms stale ToF MUST be rejected (not treated as unconfigured).
        hub.started_at -= Duration::from_millis(360);
        inject_stationary_telemetry(&mut hub);
        let d_stale = hub.acknowledge_lift_with_diagnostics(Some(id));
        assert!(!d_stale.acknowledged);
        assert_eq!(d_stale.reason, "tof_unavailable");

        // Hovering 60 mm above floor MUST be rejected (B3).
        let _ = feed_tof_per_role(&mut hub, Some(fg60), Some(rg60), false, 3);
        inject_stationary_telemetry(&mut hub);
        let d_hover = hub.acknowledge_lift_with_diagnostics(Some(id));
        assert!(!d_hover.acknowledged);
        assert_eq!(d_hover.reason, "no_floor_support");
        assert_eq!(d_hover.tof_clearance.front_floor_points, 0);
        assert_eq!(d_hover.tof_clearance.rear_floor_points, 0);

        // 600 mm airborne facing a 180 mm vertical wall MUST be rejected (B3).
        let _ = feed_tof_per_role(&mut hub, Some(fwall180), Some(rg600), false, 3);
        inject_stationary_telemetry(&mut hub);
        let d_wall = hub.acknowledge_lift_with_diagnostics(Some(id));
        assert!(!d_wall.acknowledged);
        assert_eq!(d_wall.reason, "no_floor_support");

        // Wedged between two 85 mm walls -> refused with explicit no_floor_support diagnostic.
        let _ = feed_tof_per_role(&mut hub, Some(fwall85), Some(rwall85), false, 3);
        inject_stationary_telemetry(&mut hub);
        let d_wedge = hub.acknowledge_lift_with_diagnostics(Some(id));
        assert!(!d_wedge.acknowledged);
        assert_eq!(d_wedge.reason, "no_floor_support");

        // Explicit invalid None frame on one sensor MUST be rejected.
        let _ = feed_tof_per_role(&mut hub, None, Some(rg0), false, 1);
        inject_stationary_telemetry(&mut hub);
        let d_inv = hub.acknowledge_lift_with_diagnostics(Some(id));
        assert!(!d_inv.acknowledged);
        assert_eq!(d_inv.reason, "tof_unavailable");

        // Immediately after /map/reset MUST be rejected (has_*_tof survives reset).
        let _ = feed_tof_per_role(&mut hub, Some(fg0), Some(rg0), false, 3);
        hub.world.reset_map_at(hub.mono_ms(), true);
        inject_stationary_telemetry(&mut hub);
        let d_reset = hub.acknowledge_lift_with_diagnostics(Some(id));
        assert!(!d_reset.acknowledged);
        assert_eq!(d_reset.reason, "tof_unavailable");

        // During standby MUST be rejected.
        let _ = feed_tof_per_role(&mut hub, Some(fg0), Some(rg0), false, 3);
        let stop_flag = AtomicBool::new(false);
        let sb = Arc::new(StandbyCoordinator::new(
            60,
            UsbPortPowerControl::disabled(),
            false,
            false,
            false,
        ));
        sb.enter_standby("test", || {}, || false, &stop_flag)
            .unwrap();
        hub.standby = Arc::clone(&sb);
        inject_stationary_telemetry(&mut hub);
        let d_sb = hub.acknowledge_lift_with_diagnostics(Some(id));
        assert!(!d_sb.acknowledged);
        assert_eq!(d_sb.reason, "standby_active");
        let _ = sb.wake("test");

        // 85 mm front wall + clear post-lift rear floor -> grounded via rear floor -> ack succeeds!
        let _ = feed_tof_per_role(&mut hub, Some(fwall85), Some(rg0), false, 3);
        inject_stationary_telemetry(&mut hub);
        let d_rear_ok = hub.acknowledge_lift_with_diagnostics(Some(id));
        assert!(
            d_rear_ok.acknowledged,
            "expected rear-floor ack ok: {d_rear_ok:?}"
        );
        assert_eq!(d_rear_ok.tof_clearance.front_floor_points, 0);
        assert!(d_rear_ok.tof_clearance.rear_floor_points >= MIN_CONFIRMED_FLOOR_POINTS);
        assert!(!hub.lift.latched);

        // Idle lift hold MUST NOT auto-clear when ToF streams expire (>350 ms), even with flat still IMU.
        let _ = handle_incoming_line(&mut hub, r#"{"ev":"lift","ms":200}"#);
        assert!(hub.lift.is_airborne());
        hub.started_at -= Duration::from_millis(2_500);
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"imu","p":0,"r":0,"yr":0,"vib":5,"surf":"still","cal":true,"ax":0,"ay":0,"az":-1000,"ms":3000}"#,
        );
        hub.started_at -= Duration::from_millis(LIFT_GROUND_REST_MS + 100);
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"imu","p":0,"r":0,"yr":0,"vib":5,"surf":"still","cal":true,"ax":0,"ay":0,"az":-1000,"ms":4100}"#,
        );
        assert!(
            hub.lift.is_airborne(),
            "stale/missing configured ToF streams must NOT allow idle IMU auto-clear"
        );
    }

    #[test]
    fn dual_tof_temporal_coherence_rejects_single_end_switches_and_stalled_sensor() {
        // B5 regression: per-role publication switches in both orders and stalled/disjoint bursts
        // must produce zero false lifts; genuine simultaneous pickup confirms in both orders.
        let (fm, rm) = d03_tof_mounts();
        let fg0 = synth_floor_grid(fm, 0.0);
        let rg0 = synth_floor_grid(rm, 0.0);
        let fg140 = synth_floor_grid(fm, 140.0);
        let rg140 = synth_floor_grid(rm, 140.0);

        // 1. Front-only drop -> Rear-only drop with REAR arriving first at 67 ms cadence.
        let (mut hub, _rx) = make_driving_test_hub();
        hub.started_at -= Duration::from_secs(10);
        hub.world.depth_override = Some((fm, "test_front".to_owned()));
        hub.world.rear_depth_override = Some((rm, "test_rear".to_owned()));
        let _ = feed_tof_per_role(&mut hub, Some(fg140), Some(rg0), false, 3);
        assert_eq!(hub.lift.count, 0);
        let _ = feed_tof_per_role(&mut hub, Some(fg0), Some(rg140), true, 4);
        assert_eq!(
            hub.lift.count, 0,
            "front-only -> rear-only switch (rear first) must NOT false-trigger lift"
        );
        assert!(!hub.lift.is_airborne());

        // 2. Rear-only drop -> Front-only drop with FRONT arriving first at 67 ms cadence.
        let _ = feed_tof_per_role(&mut hub, Some(fg140), Some(rg0), false, 4);
        assert_eq!(
            hub.lift.count, 0,
            "rear-only -> front-only switch (front first) must NOT false-trigger lift"
        );
        assert!(!hub.lift.is_airborne());

        // 3. 1-frame overlap during switch (rear drops 1 frame before front returns to floor).
        let _ = feed_tof_per_role(&mut hub, Some(fg140), Some(rg140), true, 1);
        let _ = feed_tof_per_role(&mut hub, Some(fg0), Some(rg140), true, 3);
        assert_eq!(
            hub.lift.count, 0,
            "1-frame overlap switch must NOT false-trigger lift"
        );

        // 4. Stalled 304 ms front drop + fresh disjoint rear drop -> ZERO false lift.
        let _ = feed_tof_per_role(&mut hub, Some(fg140), Some(rg0), false, 3);
        // Advance 170 ms (front stays within 350 ms LIVE_MAX_AGE_MS), then feed 3 rear drop frames
        // at +170, +237, +304 ms while front never publishes again.
        hub.started_at -= Duration::from_millis(103);
        for _ in 0..3 {
            hub.started_at -= Duration::from_millis(67);
            let t = hub.mono_ms();
            hub.world.rear_depth(t, t, Some(rg140)).unwrap();
            hub.sync_world_to_motion();
            hub.check_dual_tof_lift(t);
        }
        assert_eq!(
            hub.lift.count, 0,
            "304 ms stalled front drop + fresh disjoint rear burst must NOT trigger lift"
        );

        // 5. Real simultaneous pickup confirms cleanly in BOTH per-role publication orders.
        for rear_first in [false, true] {
            let (mut h, _r) = make_driving_test_hub();
            h.started_at -= Duration::from_secs(10);
            h.world.depth_override = Some((fm, "test_front".to_owned()));
            h.world.rear_depth_override = Some((rm, "test_rear".to_owned()));
            let _ = feed_tof_per_role(&mut h, Some(fg0), Some(rg0), rear_first, 3);
            let _ = feed_tof_per_role(&mut h, Some(fg140), Some(rg140), rear_first, 3);
            assert_eq!(h.lift.count, 1, "rear_first={rear_first}");
            assert!(h.lift.is_airborne(), "rear_first={rear_first}");
        }
    }

    #[test]
    fn lift_coalescing_legacy_n1_telemetry_and_imu_outage_n3_ground_rest() {
        let (fm, rm) = d03_tof_mounts();
        let fg0 = synth_floor_grid(fm, 0.0);
        let rg0 = synth_floor_grid(rm, 0.0);
        let fg140 = synth_floor_grid(fm, 140.0);
        let rg140 = synth_floor_grid(rm, 140.0);

        // N2 + N4 (Order A): console_lift first, tof_dual_drop 20 ms later -> count=1, event_id=1, reloc=1.
        let (mut hub_a, _rxa) = make_driving_test_hub();
        hub_a.started_at -= Duration::from_secs(10);
        hub_a.world.depth_override = Some((fm, "test_front".to_owned()));
        hub_a.world.rear_depth_override = Some((rm, "test_rear".to_owned()));
        let _ = handle_incoming_line(
            &mut hub_a,
            r#"{"ev":"boot","fw":"mouse-console-0.1","imu":true}"#,
        );
        let _ = feed_tof_per_role(&mut hub_a, Some(fg0), Some(rg0), false, 3);
        let _ = handle_incoming_line(&mut hub_a, r#"{"ev":"lift","ms":100}"#);
        hub_a.started_at -= Duration::from_millis(20);
        let _ = feed_tof_per_role(&mut hub_a, Some(fg140), Some(rg140), false, 3);
        assert_eq!(hub_a.lift.count, 1);
        assert_eq!(hub_a.lift.event_id, 1);
        assert_eq!(hub_a.world.lift_relocations(), 1);

        // N1: Legacy 0.1 firmware (no `esc:true`) suppresses f_drop/r_drop while lifted so Face
        // renders LIFTED! instead of DROP ALERT.
        let frame_01: Value =
            serde_json::from_str(&build_telemetry_frame(&mut hub_a, None)).unwrap();
        assert_eq!(frame_01["mood"], "surprised");
        assert_eq!(frame_01["pill"], "LIFTED!");
        assert_eq!(frame_01["lifted"], true);
        assert_eq!(frame_01["f_drop"], false);
        assert_eq!(frame_01["r_drop"], false);

        // Upgrading to 0.2 firmware (`esc:true`) preserves raw f_drop/r_drop alongside `lifted:true`.
        hub_a.console.as_mut().unwrap().bump_escalation = true;
        let frame_02: Value =
            serde_json::from_str(&build_telemetry_frame(&mut hub_a, None)).unwrap();
        assert_eq!(frame_02["mood"], "surprised");
        assert_eq!(frame_02["pill"], "LIFTED!");
        assert_eq!(frame_02["lifted"], true);
        assert_eq!(frame_02["f_drop"], true);
        assert_eq!(frame_02["r_drop"], true);

        // N2 + N4 (Order B): tof_dual_drop first, console_lift 20 ms later -> ALSO count=1, event_id=1, reloc=1!
        let (mut hub_b, _rxb) = make_driving_test_hub();
        hub_b.started_at -= Duration::from_secs(10);
        hub_b.world.depth_override = Some((fm, "test_front".to_owned()));
        hub_b.world.rear_depth_override = Some((rm, "test_rear".to_owned()));
        let _ = handle_incoming_line(
            &mut hub_b,
            r#"{"ev":"boot","fw":"mouse-console-0.2","imu":true,"esc":true}"#,
        );
        let _ = feed_tof_per_role(&mut hub_b, Some(fg0), Some(rg0), false, 3);
        let _ = feed_tof_per_role(&mut hub_b, Some(fg140), Some(rg140), false, 3);
        assert_eq!(hub_b.lift.event_id, 1);
        hub_b.started_at -= Duration::from_millis(20);
        let _ = handle_incoming_line(&mut hub_b, r#"{"ev":"lift","ms":120}"#);
        assert_eq!(
            hub_b.lift.count, 1,
            "corroborating console_lift must coalesce into active tof_dual_drop episode"
        );
        assert_eq!(hub_b.lift.event_id, 1);
        assert_eq!(hub_b.world.lift_relocations(), 1);

        // N3: Ground-rest timer MUST reset across a 5-second IMU outage AND across session reset (`boot`),
        // never counting the outage toward LIFT_GROUND_REST_MS while preserving the active lift hold.
        hub_b.started_at -= Duration::from_millis(LIFT_IDLE_HOLD_MS + 100);
        let _ = feed_tof_per_role(&mut hub_b, Some(fg0), Some(rg0), false, 3);
        let _ = handle_incoming_line(
            &mut hub_b,
            r#"{"ev":"imu","p":0,"r":0,"yr":0,"vib":5,"surf":"still","cal":true,"ax":0,"ay":0,"az":-1000,"ms":2500}"#,
        );
        assert!(hub_b.lift.ground_rest_since_mono_ms.is_some());
        assert!(hub_b.lift.is_airborne());

        // Simulate 5-second silent IMU outage (with fresh floor ToF after outage): first post-outage
        // IMU sample must reset the rest timer rather than immediately clearing the lift hold!
        hub_b.started_at -= Duration::from_millis(5_000);
        let _ = feed_tof_per_role(&mut hub_b, Some(fg0), Some(rg0), false, 3);
        let _ = handle_incoming_line(
            &mut hub_b,
            r#"{"ev":"imu","p":0,"r":0,"yr":0,"vib":5,"surf":"still","cal":true,"ax":0,"ay":0,"az":-1000,"ms":7500}"#,
        );
        assert!(
            hub_b.lift.is_airborne(),
            "first IMU sample after a 5 s outage must NOT clear idle lift hold"
        );

        // Simulate explicit console session reset (`boot`) mid-rest: preserves hold, clears rest timer!
        let _ = handle_incoming_line(
            &mut hub_b,
            r#"{"ev":"boot","fw":"mouse-console-0.2","imu":true,"esc":true}"#,
        );
        assert!(hub_b.lift.is_airborne());
        assert!(hub_b.lift.ground_rest_since_mono_ms.is_none());

        // Now deliver continuous unbroken 15 Hz ToF + 5 Hz IMU ground rest >= LIFT_GROUND_REST_MS -> clears cleanly!
        for step in 0..7u64 {
            let _ = feed_tof_per_role(&mut hub_b, Some(fg0), Some(rg0), false, 3);
            let _ = handle_incoming_line(
                &mut hub_b,
                &format!(
                    r#"{{"ev":"imu","p":0,"r":0,"yr":0,"vib":5,"surf":"still","cal":true,"ax":0,"ay":0,"az":-1000,"ms":{}}}"#,
                    8_000 + step * 201
                ),
            );
        }
        assert!(
            !hub_b.lift.is_airborne(),
            "continuous unbroken post-reconnect flat ground rest must clear idle lift hold"
        );
    }

    #[test]
    fn console_canvas_validation_chunking_rle_roundtrip_expiry_and_reconnect_reupload() {
        let mut hub = HubState::new(
            "replay".to_owned(),
            Instant::now() - Duration::from_secs(10),
            None,
            None,
            0,
            None,
            false,
            None,
            true,
            None,
        );
        hub.console = Some(ConsoleState::new("auto".to_owned()));

        // Boot as mouse-console-0.3 with canvas capability.
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"boot","fw":"mouse-console-0.3","w":240,"h":280,"imu":true,"imu_addr":107,"esc":true,"canvas":true,"cw":104,"ch":104}"#,
        );
        assert!(hub.console.as_ref().unwrap().canvas_capable);

        // Invalid palette length (15 instead of 16) is rejected atomically with 400.
        let lift = LiftInterlockState::default();
        let bad_req = ConsoleHttpBody {
            canvas: Some(ConsoleCanvasHttpBody {
                palette_rgb565: vec![0x0000; 15],
                pixels_b64: Some(crate::oled_pixel::base64_encode(
                    &[0u8; CONSOLE_CANVAS_BYTES],
                )),
                ..Default::default()
            }),
            ..Default::default()
        };
        let (code, _) = hub
            .console
            .as_mut()
            .unwrap()
            .apply_http_request(bad_req, 1000, &lift);
        assert_eq!(code, 400);
        assert!(hub.console.as_ref().unwrap().active_canvas.is_none());

        // Valid dense non-uniform 104x104 canvas compressed via PackBits RLE.
        let mut pixels = [0u8; CONSOLE_CANVAS_BYTES];
        for (i, b) in pixels.iter_mut().enumerate() {
            *b = if i < 200 {
                0x12
            } else if i < 500 {
                ((i * 17) & 0xFF) as u8
            } else {
                0x33
            };
        }
        let rle = crate::oled_pixel::encode_packbits_rle(&pixels);
        let rle_b64 = crate::oled_pixel::base64_encode(&rle);
        let mut palette = vec![0xFFFFu16; CONSOLE_CANVAS_PALETTE_COLORS];
        palette[0] = 0x0843;
        palette[1] = 0x07FF;
        palette[2] = 0xFD20;
        palette[3] = 0x07E0;

        let ok_req = ConsoleHttpBody {
            canvas: Some(ConsoleCanvasHttpBody {
                title: Some("goto seg 1/2".to_owned()),
                subtitle: Some("0.42m left".to_owned()),
                palette_rgb565: palette,
                pixels_rle_b64: Some(rle_b64),
                show: Some(true),
                ttl_s: Some(30.0),
                source: Some("activity".to_owned()),
                ..Default::default()
            }),
            ..Default::default()
        };
        let (code, resp) = hub
            .console
            .as_mut()
            .unwrap()
            .apply_http_request(ok_req, 1000, &lift);
        assert_eq!(code, 200);
        assert_eq!(resp["page"], "canvas");
        assert_eq!(resp["canvas_capable"], true);
        assert_eq!(resp["canvas"]["title"], "GOTO SEG 1/2");

        // Verify all generated wire frames stay within MAX_TX_LINE_BYTES, respect windowed
        // flow control, and round-trip identically!
        let mut chunks: Vec<String> = Vec::new();
        let now = Instant::now();
        while let Some(line) = hub
            .console
            .as_mut()
            .unwrap()
            .pop_next_canvas_wire_frame(now)
        {
            let v: Value = serde_json::from_str(line.trim()).unwrap();
            let cmd = v["cmd"].as_str().unwrap();
            if cmd == "canvas_chunk" && v.get("ack") == Some(&json!(true)) {
                let id = v["id"].as_u64().unwrap();
                let off = v["off"].as_u64().unwrap();
                // Must pause waiting for window checkpoint ACK before yielding more frames.
                assert!(
                    hub.console
                        .as_mut()
                        .unwrap()
                        .pop_next_canvas_wire_frame(now)
                        .is_none()
                );
                let _ = handle_incoming_line(
                    &mut hub,
                    &format!(r#"{{"ev":"canvas_ack","id":{id},"off":{off},"ok":true,"ms":1100}}"#),
                );
            }
            chunks.push(line);
        }
        assert!(chunks.len() >= 3, "expected begin + >=1 chunk + commit");
        let mut reassembled = Vec::new();
        let mut seen_begin = false;
        let mut seen_commit = false;
        for line in &chunks {
            assert!(
                line.len() <= MAX_TX_LINE_BYTES + 1,
                "wire line too long ({} B): {line}",
                line.len()
            );
            let v: Value = serde_json::from_str(line.trim()).unwrap();
            match v["cmd"].as_str().unwrap() {
                "canvas_begin" => {
                    seen_begin = true;
                    assert_eq!(v["w"], 104);
                    assert_eq!(v["h"], 104);
                    assert_eq!(v["pal"].as_str().unwrap().len(), 64);
                    assert!(v["pal"].as_str().unwrap().starts_with("084307FFFD2007E0"));
                }
                "canvas_chunk" => {
                    assert_eq!(v["off"].as_u64().unwrap() as usize, reassembled.len());
                    let enc = crate::oled_pixel::base64_decode(v["rle"].as_str().unwrap()).unwrap();
                    let mut chunk_out = Vec::new();
                    let mut i = 0;
                    while i < enc.len() {
                        let ctrl = enc[i];
                        i += 1;
                        if ctrl < 128 {
                            let run = usize::from(ctrl) + 1;
                            chunk_out.extend_from_slice(&enc[i..i + run]);
                            i += run;
                        } else if ctrl > 128 {
                            let run = 257 - usize::from(ctrl);
                            chunk_out.resize(chunk_out.len() + run, enc[i]);
                            i += 1;
                        }
                    }
                    reassembled.extend_from_slice(&chunk_out);
                }
                "canvas_commit" => {
                    seen_commit = true;
                    assert_eq!(v["show"], true);
                }
                other => panic!("unexpected canvas cmd: {other}"),
            }
        }
        assert!(seen_begin && seen_commit);
        assert_eq!(reassembled.as_slice(), pixels.as_slice());

        // Ack event records ok=true on GET /console.
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"canvas","id":1,"ok":true,"page":"canvas","ms":1200}"#,
        );
        let st = hub.console.as_mut().unwrap().status_json(1200, &lift);
        assert_eq!(st["canvas"]["ack_ok"], true);

        // N2: Reconnect via fresh `boot` resets prior ack_ok to null and re-queues unexpired canvas.
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"boot","fw":"mouse-console-0.3","imu":true,"esc":true,"canvas":true,"cw":104,"ch":104}"#,
        );
        let st_re = hub.console.as_mut().unwrap().status_json(1300, &lift);
        assert!(st_re["canvas"]["ack_ok"].is_null());
        assert!(!hub.console.as_ref().unwrap().canvas_tx_chunks.is_empty());

        // Expiry clears active canvas, queues canvas_clear, and returns page to face.
        hub.console
            .as_mut()
            .unwrap()
            .active_canvas
            .as_mut()
            .unwrap()
            .expires_at = Some(Instant::now() - Duration::from_secs(1));
        let st_exp = hub.console.as_mut().unwrap().status_json(32_000, &lift);
        assert!(st_exp["canvas"].is_null());
        assert_eq!(st_exp["page"], "face");
        assert_eq!(
            hub.console
                .as_mut()
                .unwrap()
                .pop_next_canvas_wire_frame(Instant::now())
                .as_deref(),
            Some("{\"cmd\":\"canvas_clear\"}\n")
        );
    }

    #[test]
    fn console_canvas_incompressible_flow_control_retries_reconnect_clear_and_page_reconciliation()
    {
        let mut hub = HubState::new(
            "replay".to_owned(),
            Instant::now() - Duration::from_secs(10),
            None,
            None,
            0,
            None,
            false,
            None,
            true,
            None,
        );
        hub.console = Some(ConsoleState::new("auto".to_owned()));
        let lift = LiftInterlockState::default();

        // Boot as 0.2 (non-canvas) -> MUST reject page:"canvas" and never report page:"canvas".
        hub.console.as_mut().unwrap().connected = true;
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"boot","fw":"mouse-console-0.2","imu":true,"esc":true}"#,
        );
        let (code_02_page, _) = hub.console.as_mut().unwrap().apply_http_request(
            ConsoleHttpBody {
                page: Some("canvas".to_owned()),
                ..Default::default()
            },
            1000,
            &lift,
        );
        assert_eq!(code_02_page, 400);
        let (code_02_cv, resp_02) = hub.console.as_mut().unwrap().apply_http_request(
            ConsoleHttpBody {
                canvas: Some(ConsoleCanvasHttpBody {
                    palette_rgb565: vec![0x0000; CONSOLE_CANVAS_PALETTE_COLORS],
                    pixels_b64: Some(crate::oled_pixel::base64_encode(
                        &[0x12u8; CONSOLE_CANVAS_BYTES],
                    )),
                    show: Some(true),
                    ttl_s: Some(30.0),
                    ..Default::default()
                }),
                ..Default::default()
            },
            1010,
            &lift,
        );
        assert_eq!(code_02_cv, 200);
        assert_eq!(resp_02["canvas_capable"], false);
        assert_eq!(resp_02["page"], "face");

        // Upgrade/boot as 0.3 with canvas_capable=true.
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"boot","fw":"mouse-console-0.3","imu":true,"esc":true,"canvas":true,"cw":104,"ch":104}"#,
        );

        // B2 + Q1: Full 5,408-byte incompressible pseudo-random image -> verify peak bytes per
        // flow-control window stay strictly <= 2,048 B (well under 12,288 B RP2040 RX ring)!
        let mut dense = [0u8; CONSOLE_CANVAS_BYTES];
        let mut lcg = 0x1234_5678u32;
        for b in &mut dense {
            lcg = lcg.wrapping_mul(1664525).wrapping_add(1013904223);
            *b = (lcg >> 24) as u8;
        }
        let (code, _) = hub.console.as_mut().unwrap().apply_http_request(
            ConsoleHttpBody {
                canvas: Some(ConsoleCanvasHttpBody {
                    title: Some("DENSE NOISE".to_owned()),
                    palette_rgb565: (0..16u16).map(|i| i * 0x1111).collect(),
                    pixels_b64: Some(crate::oled_pixel::base64_encode(&dense)),
                    show: Some(true),
                    ttl_s: Some(30.0),
                    ..Default::default()
                }),
                ..Default::default()
            },
            2000,
            &lift,
        );
        assert_eq!(code, 200);
        let dense_id = hub
            .console
            .as_ref()
            .unwrap()
            .active_canvas
            .as_ref()
            .unwrap()
            .id;

        let now = Instant::now();
        let mut peak_window_bytes = 0usize;
        let mut cur_window_bytes = 0usize;
        let mut window_acks = 0usize;
        let mut commit_line = None;
        while let Some(line) = hub
            .console
            .as_mut()
            .unwrap()
            .pop_next_canvas_wire_frame(now)
        {
            cur_window_bytes += line.len();
            peak_window_bytes = peak_window_bytes.max(cur_window_bytes);
            let v: Value = serde_json::from_str(line.trim()).unwrap();
            match v["cmd"].as_str().unwrap() {
                "canvas_chunk" if v.get("ack") == Some(&json!(true)) => {
                    window_acks += 1;
                    // Flow-control gate must block further chunks until ACK arrives.
                    assert!(
                        hub.console
                            .as_mut()
                            .unwrap()
                            .pop_next_canvas_wire_frame(now)
                            .is_none()
                    );
                    let off = v["off"].as_u64().unwrap();
                    let _ = handle_incoming_line(
                        &mut hub,
                        &format!(
                            r#"{{"ev":"canvas_ack","id":{dense_id},"off":{off},"ok":true,"ms":2100}}"#
                        ),
                    );
                    cur_window_bytes = 0;
                    // N1: Simulate physical swipe to Controls right before the final commit!
                    if window_acks == 1 {
                        let _ = handle_incoming_line(
                            &mut hub,
                            r#"{"ev":"page","page":"controls","ms":2105}"#,
                        );
                    }
                }
                "canvas_commit" => {
                    commit_line = Some(v);
                    break;
                }
                _ => {}
            }
        }
        assert!(
            window_acks >= 4,
            "dense 5408B burst must span multiple ACK windows"
        );
        assert!(
            peak_window_bytes <= 2048,
            "peak window bytes {peak_window_bytes} must stay far below 12288B RX ring"
        );
        // N1: Deferred commit serialized from live state reflects physical swipe (show:false)!
        assert_eq!(commit_line.as_ref().unwrap()["show"], false);

        // B2: Negative commit ACK triggers bounded retries (2 retries), then reports ack_ok=false!
        for _ in 0..=CANVAS_MAX_RETRIES {
            let _ = handle_incoming_line(
                &mut hub,
                &format!(
                    r#"{{"ev":"canvas","id":{dense_id},"ok":false,"page":"controls","ms":2200}}"#
                ),
            );
        }
        let st_fail = hub.console.as_mut().unwrap().status_json(2250, &lift);
        assert_eq!(st_fail["canvas"]["ack_ok"], false);
        assert!(hub.console.as_ref().unwrap().canvas_tx_chunks.is_empty());

        // B3: Expire while disconnected (canvas_capable=false) -> reconnect boot MUST send canvas_clear!
        hub.console.as_mut().unwrap().canvas_capable = false;
        hub.console
            .as_mut()
            .unwrap()
            .active_canvas
            .as_mut()
            .unwrap()
            .expires_at = Some(Instant::now() - Duration::from_secs(1));
        hub.console.as_mut().unwrap().expire_canvas(Instant::now());
        assert!(hub.console.as_ref().unwrap().active_canvas.is_none());
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"boot","fw":"mouse-console-0.3","imu":true,"esc":true,"canvas":true,"cw":104,"ch":104}"#,
        );
        assert_eq!(
            hub.console
                .as_mut()
                .unwrap()
                .pop_next_canvas_wire_frame(Instant::now())
                .as_deref(),
            Some("{\"cmd\":\"canvas_clear\"}\n")
        );

        // B3: Explicit clear_canvas=true with empty host cache STILL emits idempotent canvas_clear!
        let (clr_code, clr_resp) = hub.console.as_mut().unwrap().apply_http_request(
            ConsoleHttpBody {
                clear_canvas: Some(true),
                ..Default::default()
            },
            2400,
            &lift,
        );
        assert_eq!(clr_code, 200);
        assert_eq!(clr_resp["canvas_cleared"], true);
        assert_eq!(
            hub.console
                .as_mut()
                .unwrap()
                .pop_next_canvas_wire_frame(Instant::now())
                .as_deref(),
            Some("{\"cmd\":\"canvas_clear\"}\n")
        );

        // B4: Telemetry explicitly emits shutdown:true when operator shutdown is initiated!
        hub.operator_shutdown_initiated = true;
        let tf: Value = serde_json::from_str(&build_telemetry_frame(&mut hub, None)).unwrap();
        assert_eq!(tf["shutdown"], true);
        assert_eq!(tf["pill"], "POWER OFF");
    }

    #[test]
    fn charge_alert_delivers_after_standby_handshake_clears_on_unplug_and_exposes_display_status() {
        let mut hub = make_test_hub(true, "live");
        let now = Instant::now();

        // 1. Trigger while console is disconnected (USB-off standby): alert stays pending, nothing queued.
        hub.console.as_mut().unwrap().connected = false;
        hub.console.as_mut().unwrap().session_ready = false;
        hub.console
            .as_mut()
            .unwrap()
            .trigger_charge_alert(91, 90, now);
        assert!(hub.console.as_ref().unwrap().pending_charge_alert.is_some());
        assert!(hub.console.as_ref().unwrap().pending_charge_chime.is_none());
        assert!(hub.console.as_ref().unwrap().pending_cmds.is_empty());

        // 2. USB wakes, port opens (`connected = true`), console sends `boot` handshake ->
        //    cancellable happy chime + separate charge_alert_banner deliver once (never duplicated on `pong`).
        hub.console.as_mut().unwrap().connected = true;
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"boot","fw":"mouse-console-0.3","imu":true,"esc":true,"canvas":true,"cw":104,"ch":104}"#,
        );
        assert!(hub.console.as_ref().unwrap().pending_charge_alert.is_none());
        assert_eq!(
            hub.console
                .as_mut()
                .unwrap()
                .pending_charge_chime
                .take()
                .as_deref(),
            Some("{\"voice\":\"happy\"}\n")
        );
        assert!(hub.console.as_ref().unwrap().charge_alert_banner.is_some());
        assert!(hub.console.as_ref().unwrap().override_state.is_none());
        let _ = handle_incoming_line(
            &mut hub,
            r#"{"ev":"pong","fw":"mouse-console-0.3","page":"face","bl":80,"imu":true,"canvas":true}"#,
        );
        assert!(
            hub.console.as_ref().unwrap().pending_charge_chime.is_none(),
            "pong must not double-chime after pending alert was consumed"
        );

        // 3. N3: Applying a partial operator override (`{"gaze":[5,1],"ttl_s":0}`) while the
        //    charge banner is active must NEVER copy CHARGED into permanent override_state.
        let (ov_code, _) = hub.console.as_mut().unwrap().apply_http_request(
            ConsoleHttpBody {
                gaze: Some([5, 1]),
                ttl_s: Some(0.0),
                ..Default::default()
            },
            1000,
            &hub.lift,
        );
        assert_eq!(ov_code, 200);
        {
            let ov = hub
                .console
                .as_ref()
                .unwrap()
                .override_state
                .as_ref()
                .unwrap();
            assert_eq!(ov.gaze, Some([5, 1]));
            assert!(ov.mood.is_none());
            assert!(ov.pill.is_none());
            assert!(ov.txt.is_none());
        }

        // 4. status_json_with_display includes live `display`, `standby_usb_off`, and canvas pixels
        //    while lean `status_json` omits them.
        let mut pixels = [0u8; CONSOLE_CANVAS_BYTES];
        pixels[0] = 0x3A;
        let (code, _) = hub.console.as_mut().unwrap().apply_http_request(
            ConsoleHttpBody {
                canvas: Some(ConsoleCanvasHttpBody {
                    title: Some("SKETCH".to_owned()),
                    subtitle: Some("ROOM".to_owned()),
                    palette_rgb565: (0..16u16).map(|i| i * 0x0841).collect(),
                    pixels_b64: Some(crate::oled_pixel::base64_encode(&pixels)),
                    show: Some(true),
                    ttl_s: Some(30.0),
                    ..Default::default()
                }),
                ..Default::default()
            },
            1000,
            &hub.lift,
        );
        assert_eq!(code, 200);
        let display = build_telemetry_value(&mut hub, Some(48.5));
        assert_eq!(display["pill"], "CHARGED");
        assert_eq!(display["mood"], "happy");
        assert_eq!(display["gaze"], json!([5, 1]));
        let full = hub.console.as_mut().unwrap().status_json_with_display(
            1000,
            &hub.lift,
            Some(display),
            true,
            Some(false),
        );
        assert_eq!(full["standby_usb_off"], false);
        assert_eq!(full["display"]["pill"], "CHARGED");
        assert!(full["canvas"]["pixels_b64"].as_str().is_some());
        assert_eq!(
            full["canvas"]["palette_rgb565"].as_array().map(Vec::len),
            Some(16)
        );
        let lean = hub.console.as_mut().unwrap().status_json(1000, &hub.lift);
        assert!(lean.get("display").is_none());
        assert!(lean["canvas"].get("pixels_b64").is_none());

        // 5. clear_charge_alert clears charge banner & queued chime while keeping operator gaze override,
        //    and N2: immediate shutdown cancels queued chime on a ready console before transmission.
        hub.console.as_mut().unwrap().clear_charge_alert();
        assert!(hub.console.as_ref().unwrap().charge_alert_banner.is_none());
        assert_eq!(
            hub.console
                .as_ref()
                .unwrap()
                .override_state
                .as_ref()
                .and_then(|o| o.gaze),
            Some([5, 1])
        );
        let after_clear = build_telemetry_value(&mut hub, Some(48.5));
        assert_ne!(after_clear["pill"], "CHARGED");

        // N2: Trigger on already-ready console, then shutdown -> queued chime must be cancelled.
        hub.console
            .as_mut()
            .unwrap()
            .trigger_charge_alert(92, 90, Instant::now());
        assert!(hub.console.as_ref().unwrap().pending_charge_chime.is_some());
        let (_ev, io) = hub.begin_operator_shutdown("test");
        drop(io);
        assert!(hub.console.as_ref().unwrap().pending_charge_chime.is_none());
        assert!(hub.console.as_ref().unwrap().charge_alert_banner.is_none());
        assert!(
            !hub.console
                .as_ref()
                .unwrap()
                .pending_cmds
                .iter()
                .any(|c| c.contains("\"voice\":\"happy\""))
        );
    }
}
