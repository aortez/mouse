//! Background client for `moused` live LiDAR + ESP32 telemetry streams
//! (supports both direct `HOST:PORT` TCP sockets and on-demand `ssh://HOST` sessions).

use std::collections::VecDeque;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpStream, ToSocketAddrs, UdpSocket};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use mouse_brain::{
    Config, LIDAR, Run, Scan, Source, Stamp, Timing,
    perception::Tracking,
    sensors::{AcousticFeatures, Imu, Wheels},
};
use mouse_sim::{
    comparison::bearing_deg,
    frontier::{CandidateView, ExplorePolicy, recommend_views},
    ld19::{self, Sample},
    occupancy::{DEFAULT_CELL_M, IntegrateStats, Mount, OccupancyGrid, Pose},
    rig::SensorRig,
    roam::RoamMode,
    scan_match::{ScanMatchResult, SearchWindow, match_scan_to_grid},
    tof,
    tracking::{ArcCommand, ArcFollower},
};
use moused::{
    ScanEstimate, StreamEvent,
    effectiveness::{EffectivenessAction, EffectivenessEvent},
    hex_decode,
    motion::{
        CompletedStep as Stage2CompletedStep, GIMBAL_PAN_MAX_DEG, GIMBAL_PAN_MIN_DEG,
        GIMBAL_TILT_MAX_DEG, GIMBAL_TILT_MIN_DEG, LidarClearance, evaluate_ld19_scan_on,
    },
    power::{BatteryLevel, PowerState, TetherState},
    session::{SESSION_VERSION, SessionEvent, SessionRecord, SessionTelemetry},
    teleop::{
        CockpitCommand, DEFAULT_TELEOP_LEASE_MS, DEFAULT_TELEOP_PORT, MAX_TELEOP_PACKET_BYTES,
        TeleopOp, TeleopPacket, TeleopReply,
    },
};

use crate::displays::{
    LiveConsoleDisplay, LiveOledDisplay, parse_console_display, parse_oled_display,
};
use crate::fpv::FpvCameraGeometry;
use crate::timeline::StepMetrics;

#[derive(Clone, Debug)]
pub struct LivePowerStatus {
    pub mono_ms: u64,
    pub state: PowerState,
    pub level: BatteryLevel,
    pub tether_state: TetherState,
    pub v_volts: f64,
    pub ema_v: f64,
    pub dv_dt_v_per_min: f64,
    pub soc_pct: f64,
    pub remaining_wh: f64,
    pub remaining_minutes: Option<f64>,
    pub remaining_to_low_minutes: Option<f64>,
    pub ema_load_w: Option<f64>,
    pub soc_calibrated: bool,
    pub charge_alert_soc_pct: Option<f64>,
    pub charge_alert_reached: bool,
    pub recent_event: Option<String>,
}

#[derive(Clone, Debug)]
pub struct LiveLandmark {
    pub id: u64,
    pub name: String,
    pub x_m: f64,
    pub y_m: f64,
    pub kind: String,
    pub note: String,
    pub radius_m: f64,
    pub low_obstacle: bool,
}

#[derive(Clone, Debug)]
pub struct LiveCameraFrame {
    pub seq: u64,
    pub width: usize,
    pub height: usize,
    pub rgba: Vec<u8>,
    pub received_at: Instant,
}

/// One point in the rolling live acoustic history (~4 s @ 47 Hz).
#[derive(Clone, Copy, Debug)]
pub struct LiveAcousticPoint {
    pub mono_ms: u64,
    pub rms_dbfs: f64,
    pub spectral_flux: f64,
    pub delta_rms_db: Option<f64>,
    pub transient: bool,
    pub valid: bool,
    pub clipped: bool,
}

/// Supplemental acoustic health & DSP timing parsed from `/status` or `/devices`.
#[derive(Clone, Debug, Default)]
pub struct LiveAcousticHealth {
    pub device: String,
    pub state: String,
    pub connected: bool,
    pub dsp_us_ema: f64,
    pub dsp_us_max: u64,
    pub xruns_total: u64,
    pub discontinuities_total: u64,
    pub baseline_ready: bool,
    pub baseline_rms_dbfs: Option<f64>,
}

/// Live acoustic stream state consumed from `StreamEvent::Acoustic` and `/status`.
#[derive(Clone, Debug, Default)]
pub struct LiveAcousticState {
    pub sensor: String,
    pub seq: u64,
    pub captured_ms: u64,
    pub mono_ms: u64,
    pub valid: bool,
    pub features: Option<AcousticFeatures>,
    pub delta_rms_db: Option<f64>,
    pub delta_low_db: Option<f64>,
    pub delta_mid_db: Option<f64>,
    pub delta_hi_db: Option<f64>,
    pub transient: bool,
    pub frames_received: u64,
    pub clipped_received: u64,
    pub invalid_received: u64,
    pub last_received_at: Option<Instant>,
    pub last_transient_at: Option<Instant>,
    pub history: VecDeque<LiveAcousticPoint>,
    pub health: Option<LiveAcousticHealth>,
}

/// Per-cell terrain classification parsed from `GET /terrain`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TerrainCellKind {
    None,
    Floor,
    Low,
    Raised,
    Drop,
}

/// Latest live front 8x8 ToF depth & terrain summary parsed from `GET /terrain`.
#[derive(Clone, Debug)]
pub struct LiveTerrainState {
    pub available: bool,
    pub seq: Option<u64>,
    pub valid: bool,
    pub state: String,
    pub finding: Option<String>,
    pub reason: Option<String>,
    pub age_ms: Option<u64>,
    pub supported: Option<usize>,
    pub low: Option<usize>,
    pub raised: Option<usize>,
    pub nearest_low_mm: Option<f64>,
    pub lidar_sweeps: Option<usize>,
    pub delta_mm: Option<f64>,
    pub pitch_deg: Option<f64>,
    pub roll_deg: Option<f64>,
    pub tilt_error: Option<String>,
    pub raw_mm: [[u16; 8]; 8],
    pub cell_kinds: [[TerrainCellKind; 8]; 8],
    pub mount: Option<tof::Mount>,
    pub received_at: Instant,
}

/// Latest live rear 8x8 ToF depth & live-hazard snapshot parsed from `GET /terrain/rear`.
#[derive(Clone, Debug)]
pub struct LiveRearTerrainState {
    pub available: bool,
    pub seq: Option<u64>,
    pub valid: bool,
    pub age_ms: Option<u64>,
    pub tilt_applied: bool,
    pub low_points: usize,
    pub drop_points: usize,
    pub nearest_low_m: Option<f64>,
    pub nearest_drop_m: Option<f64>,
    pub raw_mm: [[u16; 8]; 8],
    pub cell_kinds: [[TerrainCellKind; 8]; 8],
    pub mount: Option<tof::Mount>,
    pub reason: Option<String>,
    pub received_at: Instant,
}

impl LiveRearTerrainState {
    /// Combined source age plus local receipt elapsed time in milliseconds.
    pub fn effective_age_ms(&self) -> Option<u64> {
        let elapsed_ms = self.received_at.elapsed().as_millis().min(u64::MAX as u128) as u64;
        Some(self.age_ms.unwrap_or(0).saturating_add(elapsed_ms))
    }

    /// True while raw rear ToF readings are available, valid, and within the live cadence window
    /// (`900 ms` moving, `2000 ms` parked).
    pub fn is_fresh(&self, moving: bool) -> bool {
        if !self.available || !self.valid {
            return false;
        }
        let limit_ms = if moving { 900 } else { 2_000 };
        self.effective_age_ms().is_some_and(|ms| ms <= limit_ms)
    }
}

/// Live multi-sensor front & rear ToF hazard & fusion snapshot parsed from `GET /status` (`world.fusion`).
#[derive(Clone, Debug)]
pub struct LiveFusionState {
    pub live_tof_available: bool,
    pub age_ms: Option<u64>,
    pub live_tof_tilt_applied: bool,
    pub live_tof_low_points: usize,
    pub live_tof_drop_points: usize,
    pub nearest_tof_low_m: Option<f64>,
    pub nearest_tof_drop_m: Option<f64>,
    pub tracked_low_obstacles: usize,
    /// Pi world pose accompanying this `/status` observation, used to anchor hits in world space.
    pub obs_pi_pose: Option<Pose>,
    /// Fallback desktop pose captured when this snapshot arrived (used if `obs_pi_pose` is absent).
    pub obs_desktop_pose: Option<Pose>,
    /// Corroborated live front low-obstacle body-frame points `[right_m, forward_m, z_m]`.
    pub low_points_body_m: Vec<[f64; 3]>,
    /// Corroborated live front drop-brink body-frame points `[right_m, forward_m, z_m]`.
    pub drop_points_body_m: Vec<[f64; 3]>,
    pub rear_tof_available: bool,
    pub rear_age_ms: Option<u64>,
    pub rear_tof_tilt_applied: bool,
    pub rear_tof_low_points: usize,
    pub rear_tof_drop_points: usize,
    pub nearest_rear_tof_low_m: Option<f64>,
    pub nearest_rear_tof_drop_m: Option<f64>,
    /// Corroborated live rear low-obstacle body-frame points `[right_m, forward_m, z_m]` (`forward_m < 0`).
    pub rear_low_points_body_m: Vec<[f64; 3]>,
    /// Corroborated live rear drop-brink body-frame points `[right_m, forward_m, z_m]` (`forward_m < 0`).
    pub rear_drop_points_body_m: Vec<[f64; 3]>,
    pub received_at: Instant,
}

impl LiveFusionState {
    /// True while the live front ToF observer reported available and its combined source age plus
    /// local receipt elapsed time remains within the active cadence window (`900 ms` moving,
    /// `2000 ms` parked).
    pub fn is_fresh(&self, moving: bool) -> bool {
        if !self.live_tof_available {
            return false;
        }
        let elapsed_ms = self.received_at.elapsed().as_millis().min(u64::MAX as u128) as u64;
        let total_age_ms = self.age_ms.unwrap_or(0).saturating_add(elapsed_ms);
        let limit_ms = if moving { 900 } else { 2_000 };
        total_age_ms <= limit_ms
    }

    /// True while the live rear ToF observer reported available and fresh within the active cadence window.
    pub fn is_rear_fresh(&self, moving: bool) -> bool {
        if !self.rear_tof_available {
            return false;
        }
        let elapsed_ms = self.received_at.elapsed().as_millis().min(u64::MAX as u128) as u64;
        let total_age_ms = self.rear_age_ms.unwrap_or(0).saturating_add(elapsed_ms);
        let limit_ms = if moving { 900 } else { 2_000 };
        total_age_ms <= limit_ms
    }
}

/// Persistent world-frame low obstacle tracked by `moused`'s `terrain::tracks::Tracker`.
#[derive(Clone, Debug, PartialEq)]
pub struct LiveTrackedLowObstacle {
    pub id: u64,
    pub x_m: f64,
    pub y_m: f64,
    pub z_m: f64,
    pub radius_m: f64,
    pub state: String,
    pub hits: u32,
}

/// Short-lived world-frame obstacle stamped from a physical console IMU bump (`world.tactile_obstacles`).
#[derive(Clone, Debug, PartialEq)]
pub struct LiveTactileObstacle {
    pub id: u64,
    pub x_m: f64,
    pub y_m: f64,
    pub radius_m: f64,
    pub dir: String,
    pub peak_mg: u16,
    pub hits: u32,
    pub expires_at: Option<Instant>,
}

impl LiveTactileObstacle {
    pub fn is_expired(&self, now: Instant) -> bool {
        self.expires_at.is_some_and(|exp| now >= exp)
    }
}

/// Rolling console IMU surface/vibration summary parsed from `/status` (`console.surface` or `motion.surface`).
#[derive(Clone, Debug, PartialEq)]
pub struct LiveConsoleSurface {
    pub surface: String,
    pub vib_rms_mg: u16,
    pub vib_ema_mg: f64,
    pub rough_streak_ms: u64,
    pub rough_transitions: u64,
    pub rough_active: bool,
    pub age_ms: u64,
    pub received_at: Instant,
}

impl LiveConsoleSurface {
    /// Combined source age plus local receipt elapsed time in milliseconds.
    pub fn effective_age_ms(&self) -> u64 {
        let elapsed_ms = self.received_at.elapsed().as_millis().min(u64::MAX as u128) as u64;
        self.age_ms.saturating_add(elapsed_ms)
    }

    /// True while surface telemetry is within 3.5 s (covering the 1.5 s parked `/status` poll cadence).
    pub fn is_fresh(&self) -> bool {
        self.effective_age_ms() <= 3_500
    }
}

/// One subsystem doctor check parsed from `GET /devices`.
#[derive(Clone, Debug)]
pub struct LiveSubsystemCheck {
    pub subsystem: String,
    pub status: String,
    pub summary: String,
}

/// ESP32 v7 stall latch snapshot parsed from `/status` (`motion.motor_stall`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LiveMotorStall {
    pub stall_mask: u8,
    pub stalls_total: u32,
    pub recoveries_left: u32,
    pub recoveries_right: u32,
}

impl LiveMotorStall {
    pub fn side_label(self) -> &'static str {
        match self.stall_mask {
            1 => "left",
            2 => "right",
            3 => "both",
            _ => "unknown side",
        }
    }
}

/// Low-power standby state parsed from `GET /status`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LiveStandbyStatus {
    pub mode: String,
    pub usb_vbus_off: bool,
    pub usb_ports_controlled: usize,
    pub idle_standby_secs: u64,
    pub idle_remaining_s: Option<f64>,
    pub standby_for_s: Option<f64>,
    pub entries_total: u64,
    pub last_reason: Option<String>,
}

/// Onboard autonomous roaming (`POST /roam`) status parsed from `/status` and `/roam`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LiveRoamStatus {
    pub active: bool,
    pub id: Option<u64>,
    pub mode: String,
    pub elapsed_s: f64,
    pub duration_s: Option<f64>,
    pub distance_m: f64,
    pub max_distance_m: Option<f64>,
    pub speed_mps: f64,
    pub escaping: bool,
    pub target_xy: Option<(f64, f64)>,
    pub last_stop_reason: Option<String>,
}

impl LiveStandbyStatus {
    pub fn is_standby(&self) -> bool {
        self.mode == "standby"
    }
}

/// Live 50 Hz UDP teleop link & soft-wall Reflex feedback status.
const LIVE_TELEOP_FRESH_TTL: Duration = Duration::from_millis(600);
const LIVE_HTTP_ONLINE_TTL: Duration = Duration::from_secs(15);
const LIVE_STAGE2_REPROBE_INTERVAL: Duration = Duration::from_secs(3);

#[derive(Clone, Debug)]
pub struct LiveTeleopStatus {
    pub udp_active: bool,
    pub addr: Option<String>,
    pub rtt_ms: Option<f32>,
    pub applied_v_mps: f64,
    pub applied_omega_rps: f64,
    pub reflex_scale: f64,
    pub forward_clearance_m: Option<f64>,
    pub reflex_veto: bool,
    pub reflex_blocker: Option<String>,
    pub updated_at: Option<Instant>,
    pub waking: bool,
    pub last_error: Option<String>,
}

impl LiveTeleopStatus {
    pub fn is_fresh(&self) -> bool {
        self.udp_active
            && self
                .updated_at
                .is_some_and(|t| t.elapsed() <= LIVE_TELEOP_FRESH_TTL)
    }
}

impl Default for LiveTeleopStatus {
    fn default() -> Self {
        Self {
            udp_active: false,
            addr: None,
            rtt_ms: None,
            applied_v_mps: 0.0,
            applied_omega_rps: 0.0,
            reflex_scale: 1.0,
            forward_clearance_m: None,
            reflex_veto: false,
            reflex_blocker: None,
            updated_at: None,
            waking: false,
            last_error: None,
        }
    }
}

/// Pi 5 host power/thermal metrics and `/devices` subsystem health summary.
#[derive(Clone, Debug, Default)]
pub struct LiveHostHealth {
    pub cpu_pct: Option<f64>,
    pub cpu_freq_mhz: Option<f64>,
    pub cpu_governor: Option<String>,
    pub cpu_temp_c: Option<f64>,
    pub fan_rpm: Option<u64>,
    pub pmic_watts: Option<f64>,
    pub bus_power_w: Option<f64>,
    pub ina219_overflow: bool,
    pub esp32_fw: Option<u64>,
    pub esp32_missed_deadlines: Option<u64>,
    pub stall_mask: Option<u8>,
    pub stalls_total: Option<u32>,
    pub recoveries_left: Option<u32>,
    pub recoveries_right: Option<u32>,
    pub healthy: Option<bool>,
    pub checks: Vec<LiveSubsystemCheck>,
    pub warnings: Vec<String>,
    pub errors: Vec<String>,
}

/// Live motion fault, stall latch, lift/relocation state, console surface, and effectiveness diagnostics.
#[derive(Clone, Debug, Default)]
pub struct LiveMotionDiagnostics {
    pub effectiveness_policy: Option<String>,
    pub last_stop_reason: Option<String>,
    pub status_received_at: Option<Instant>,
    pub effective_forward_clearance_m: Option<f64>,
    pub reflex_blocker: Option<String>,
    pub motion_fault: Option<EffectivenessEvent>,
    pub motor_stall: Option<LiveMotorStall>,
    pub lift_latched: bool,
    pub lift_hold_active: bool,
    pub lift_event_id: Option<u64>,
    pub pose_uncertain: bool,
    pub pose_uncertain_reason: Option<String>,
    pub console_connected: bool,
    pub console_surface: Option<LiveConsoleSurface>,
    pub recent_effectiveness: VecDeque<EffectivenessEvent>,
}

impl LiveMotionDiagnostics {
    pub(crate) fn fresh_reflex(&self) -> Option<&Self> {
        (self.status_received_at?.elapsed() <= Duration::from_millis(1500)).then_some(self)
    }

    pub fn push_effectiveness(&mut self, ev: EffectivenessEvent) {
        if ev.action == EffectivenessAction::ProtectiveStop {
            self.motion_fault = Some(ev.clone());
        }
        if let Some(existing) = self
            .recent_effectiveness
            .iter_mut()
            .find(|old| old.id == ev.id)
        {
            *existing = ev;
            return;
        }
        self.recent_effectiveness.push_front(ev);
        while self.recent_effectiveness.len() > 8 {
            self.recent_effectiveness.pop_back();
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct LiveTelemetry {
    pub mono_ms: u64,
    pub v_volts: f64,
    pub pan_deg: Option<f64>,
    pub tilt_deg: Option<f64>,
    pub odl_cm: f64,
    pub odr_cm: f64,
    pub el_ticks: Option<i64>,
    pub er_ticks: Option<i64>,
    pub l_mps: f64,
    pub r_mps: f64,
    pub gz_raw: i64,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LiveStatus {
    Disconnected,
    Connecting,
    Streaming(String),
    Error(String),
}

enum WorkerMsg {
    Status(LiveStatus),
    Scan {
        rig: SensorRig,
        seq: u64,
        mono_ms: u64,
        crc_errors: u64,
        raw: Vec<u8>,
        samples: Vec<Sample>,
        perception: Option<ScanEstimate>,
    },
    Telemetry {
        tel: LiveTelemetry,
        raw_esp32: Option<String>,
    },
    Power(LivePowerStatus),
    Motion(Stage2CompletedStep),
    Effectiveness(EffectivenessEvent),
    ConsoleStop {
        reason: String,
        send_stop_http: bool,
        lift_latched: Option<bool>,
        lift_hold_active: Option<bool>,
        lift_event_id: Option<u64>,
        pose_uncertain: Option<bool>,
    },
    RefreshDiagnostics,
    Acoustic {
        mono_ms: u64,
        sensor: String,
        seq: u64,
        captured_ms: u64,
        valid: bool,
        features: AcousticFeatures,
        delta_rms_db: Option<f64>,
        delta_low_db: Option<f64>,
        delta_mid_db: Option<f64>,
        delta_hi_db: Option<f64>,
        transient: Option<bool>,
    },
}

enum Stage2Cmd {
    Probe,
    Step {
        move_spec: String,
        motion_gen: u64,
    },
    Goto {
        dx_m: f64,
        dy_m: f64,
        fallback_spec: String,
        motion_gen: u64,
    },
    Drive {
        v_mps: f64,
        omega_rps: f64,
        lease_ms: u64,
        allow_reverse: bool,
        soft_wall: bool,
        issued_at: Instant,
        motion_gen: u64,
    },
    StartRoam {
        mode: &'static str,
        duration_s: f64,
        speed_mps: f64,
        motion_gen: u64,
    },
    Stop,
    AcknowledgeLift {
        lift_event_id: u64,
    },
    ResetServerMap {
        keep_landmarks: bool,
        stop_first: bool,
        dispatched_frame: Option<(u64, u64)>,
    },
    Gimbal {
        pan_deg: f64,
        tilt_deg: f64,
        center: bool,
    },
    SetTether(TetherState),
    SetStandby(bool),
    Shutdown {
        reason: String,
    },
    FetchLastTrace {
        label: String,
    },
    FetchLandmarks,
}

enum Stage2Reply {
    Probed {
        http_addr: String,
        motion_enabled: bool,
        pan_deg: f32,
        tilt_deg: f32,
    },
    StepAccepted {
        step_id: u64,
        move_spec: String,
    },
    StepRejected {
        move_spec: String,
        error: String,
    },
    RoamUpdated(LiveRoamStatus),
    RoamRejected(String),
    Notice(String),
    ServerMapReset {
        ok: bool,
        keep_landmarks: bool,
        new_frame: Option<(u64, u64)>,
        dispatched_frame: Option<(u64, u64)>,
        message: String,
    },
    LastTrace {
        label: String,
        json: String,
    },
    Landmarks {
        frame: Option<(u64, u64)>,
        mono_ms: Option<u64>,
        pi_pose: Option<Pose>,
        landmarks: Vec<LiveLandmark>,
        tracked_low_obstacles: Vec<LiveTrackedLowObstacle>,
    },
    RefreshDiagnostics,
}

struct Stage2Client {
    http_addr: String,
    motion_gen: Arc<AtomicU64>,
    tx: Sender<Stage2Cmd>,
    rx: Receiver<Stage2Reply>,
    _handle: JoinHandle<()>,
}

impl Stage2Client {
    fn spawn(http_addr: String) -> Self {
        let (cmd_tx, cmd_rx) = mpsc::channel::<Stage2Cmd>();
        let (rep_tx, rep_rx) = mpsc::channel::<Stage2Reply>();
        let motion_gen = Arc::new(AtomicU64::new(0));
        let motion_gen_bg = Arc::clone(&motion_gen);
        let addr_bg = http_addr.clone();
        let handle = thread::spawn(move || {
            let mut pending = VecDeque::<Stage2Cmd>::new();
            while let Some(cmd) = pending.pop_front().or_else(|| cmd_rx.recv().ok()) {
                match cmd {
                    Stage2Cmd::Probe => {
                        if let Ok((200, body)) =
                            stage2_http_request(&addr_bg, "GET", "/motion", None)
                            && let Ok(v) = serde_json::from_str::<serde_json::Value>(&body)
                        {
                            let enabled = v
                                .get("motion_enabled")
                                .and_then(serde_json::Value::as_bool)
                                .unwrap_or(false);
                            let pan = v["gimbal"]["pan_deg"].as_f64().unwrap_or(0.0) as f32;
                            let tilt = v["gimbal"]["tilt_deg"].as_f64().unwrap_or(0.0) as f32;
                            let _ = rep_tx.send(Stage2Reply::Probed {
                                http_addr: addr_bg.clone(),
                                motion_enabled: enabled,
                                pan_deg: pan,
                                tilt_deg: tilt,
                            });
                        }
                    }
                    Stage2Cmd::Step {
                        move_spec,
                        motion_gen: cmd_gen,
                    } => {
                        if cmd_gen != motion_gen_bg.load(Ordering::Acquire) {
                            continue;
                        }
                        let body = serde_json::json!({ "move": move_spec }).to_string();
                        match stage2_http_request(&addr_bg, "POST", "/step", Some(&body)) {
                            Ok((202, resp)) => {
                                let step_id = serde_json::from_str::<serde_json::Value>(&resp)
                                    .ok()
                                    .and_then(|v| v["step_id"].as_u64())
                                    .unwrap_or(0);
                                let _ =
                                    rep_tx.send(Stage2Reply::StepAccepted { step_id, move_spec });
                            }
                            Ok((code, resp)) => {
                                let err = serde_json::from_str::<serde_json::Value>(&resp)
                                    .ok()
                                    .and_then(|v| v["error"].as_str().map(ToOwned::to_owned))
                                    .unwrap_or_else(|| format!("HTTP {code}"));
                                let _ = rep_tx.send(Stage2Reply::StepRejected {
                                    move_spec,
                                    error: err,
                                });
                            }
                            Err(err) => {
                                let _ = rep_tx.send(Stage2Reply::StepRejected {
                                    move_spec,
                                    error: err,
                                });
                            }
                        }
                    }
                    Stage2Cmd::Goto {
                        dx_m,
                        dy_m,
                        fallback_spec,
                        motion_gen: cmd_gen,
                    } => {
                        if cmd_gen != motion_gen_bg.load(Ordering::Acquire) {
                            continue;
                        }
                        let body = serde_json::json!({
                            "dx_m": dx_m,
                            "dy_m": dy_m,
                            "replan_on_veto": true,
                        })
                        .to_string();
                        let label = format!("goto:{dx_m:+.2},{dy_m:+.2}");
                        match stage2_http_request(&addr_bg, "POST", "/goto", Some(&body)) {
                            Ok((202, resp)) => {
                                let parsed = serde_json::from_str::<serde_json::Value>(&resp).ok();
                                let step_id = parsed
                                    .as_ref()
                                    .and_then(|v| v["step_id"].as_u64())
                                    .unwrap_or(0);
                                let move_spec = parsed
                                    .as_ref()
                                    .and_then(|v| v["move"].as_str())
                                    .unwrap_or(&label)
                                    .to_owned();
                                let _ =
                                    rep_tx.send(Stage2Reply::StepAccepted { step_id, move_spec });
                            }
                            Ok((404, _)) => {
                                let fb_body =
                                    serde_json::json!({ "move": fallback_spec }).to_string();
                                match stage2_http_request(&addr_bg, "POST", "/step", Some(&fb_body))
                                {
                                    Ok((202, resp)) => {
                                        let step_id =
                                            serde_json::from_str::<serde_json::Value>(&resp)
                                                .ok()
                                                .and_then(|v| v["step_id"].as_u64())
                                                .unwrap_or(0);
                                        let _ = rep_tx.send(Stage2Reply::StepAccepted {
                                            step_id,
                                            move_spec: fallback_spec,
                                        });
                                    }
                                    Ok((code, resp)) => {
                                        let err = serde_json::from_str::<serde_json::Value>(&resp)
                                            .ok()
                                            .and_then(|v| {
                                                v["error"].as_str().map(ToOwned::to_owned)
                                            })
                                            .unwrap_or_else(|| format!("HTTP {code}"));
                                        let _ = rep_tx.send(Stage2Reply::StepRejected {
                                            move_spec: fallback_spec,
                                            error: err,
                                        });
                                    }
                                    Err(err) => {
                                        let _ = rep_tx.send(Stage2Reply::StepRejected {
                                            move_spec: fallback_spec,
                                            error: err,
                                        });
                                    }
                                }
                            }
                            Ok((code, resp)) => {
                                let err = serde_json::from_str::<serde_json::Value>(&resp)
                                    .ok()
                                    .and_then(|v| v["error"].as_str().map(ToOwned::to_owned))
                                    .unwrap_or_else(|| format!("HTTP {code}"));
                                let _ = rep_tx.send(Stage2Reply::StepRejected {
                                    move_spec: label,
                                    error: err,
                                });
                            }
                            Err(err) => {
                                let _ = rep_tx.send(Stage2Reply::StepRejected {
                                    move_spec: label,
                                    error: err,
                                });
                            }
                        }
                    }
                    Stage2Cmd::Drive {
                        mut v_mps,
                        mut omega_rps,
                        mut lease_ms,
                        mut allow_reverse,
                        mut soft_wall,
                        mut issued_at,
                        mut motion_gen,
                    } => {
                        // Drain ready commands without ever discarding non-Drive controls
                        // (AcknowledgeLift, ResetServerMap, Gimbal, SetTether, Shutdown, etc.).
                        while let Ok(next_cmd) = cmd_rx.try_recv() {
                            pending.push_back(next_cmd);
                        }
                        // Preempt immediately if a Stop is queued, discarding Drive renewals ahead
                        // of it while preserving every other command in original relative order.
                        if let Some(stop_pos) =
                            pending.iter().position(|c| matches!(c, Stage2Cmd::Stop))
                        {
                            let mut kept = VecDeque::with_capacity(pending.len());
                            for (idx, c) in pending.drain(..).enumerate() {
                                if idx == stop_pos {
                                    continue;
                                }
                                if idx < stop_pos && matches!(c, Stage2Cmd::Drive { .. }) {
                                    continue;
                                }
                                kept.push_back(c);
                            }
                            pending = kept;
                            let _ = stage2_http_request(&addr_bg, "POST", "/stop", Some("{}"));
                            let _ = rep_tx.send(Stage2Reply::RefreshDiagnostics);
                            continue;
                        }
                        // Coalesce only leading consecutive Drive renewals so ordering relative
                        // to non-Drive commands stays intact.
                        while matches!(pending.front(), Some(Stage2Cmd::Drive { .. })) {
                            if let Some(Stage2Cmd::Drive {
                                v_mps: nv,
                                omega_rps: nw,
                                lease_ms: nl,
                                allow_reverse: nr,
                                soft_wall: ns,
                                issued_at: nt,
                                motion_gen: ng,
                            }) = pending.pop_front()
                            {
                                v_mps = nv;
                                omega_rps = nw;
                                lease_ms = nl;
                                allow_reverse = nr;
                                soft_wall = ns;
                                issued_at = nt;
                                motion_gen = ng;
                            }
                        }
                        // B5: Drop queued drives from before a disarm/cutout generation bump.
                        if motion_gen != motion_gen_bg.load(Ordering::Acquire) {
                            continue;
                        }
                        // Drop obsolete queued Drive renewals rather than driving on stale intent.
                        if issued_at.elapsed() > Duration::from_millis(120) {
                            continue;
                        }
                        let body = serde_json::json!({
                            "v_mps": v_mps,
                            "omega_rps": omega_rps,
                            "lease_ms": lease_ms,
                            "allow_reverse": allow_reverse,
                            "soft_wall": soft_wall,
                        })
                        .to_string();
                        if let Ok((code, resp)) =
                            stage2_http_request(&addr_bg, "POST", "/drive", Some(&body))
                            && code != 200
                        {
                            let err = serde_json::from_str::<serde_json::Value>(&resp)
                                .ok()
                                .and_then(|v| v["error"].as_str().map(ToOwned::to_owned))
                                .unwrap_or_else(|| format!("HTTP {code}"));
                            let _ = rep_tx.send(Stage2Reply::Notice(format!("Drive veto: {err}")));
                        }
                    }
                    Stage2Cmd::StartRoam {
                        mode,
                        duration_s,
                        speed_mps,
                        motion_gen: cmd_gen,
                    } => {
                        if cmd_gen != motion_gen_bg.load(Ordering::Acquire) {
                            continue;
                        }
                        let body = serde_json::json!({
                            "mode": mode,
                            "duration_s": duration_s,
                            "speed_mps": speed_mps,
                        })
                        .to_string();
                        match stage2_http_request(&addr_bg, "POST", "/roam", Some(&body)) {
                            Ok((200 | 202, resp)) => {
                                if let Ok(v) = serde_json::from_str::<serde_json::Value>(&resp)
                                    && let Some(st) = v.get("roam").and_then(parse_roam_status)
                                {
                                    let _ = rep_tx.send(Stage2Reply::RoamUpdated(st));
                                } else {
                                    let _ = rep_tx.send(Stage2Reply::Notice(format!(
                                        "Onboard roam ({mode} · {duration_s:.0}s) started"
                                    )));
                                }
                                let _ = rep_tx.send(Stage2Reply::RefreshDiagnostics);
                            }
                            Ok((code, resp)) => {
                                let err = serde_json::from_str::<serde_json::Value>(&resp)
                                    .ok()
                                    .and_then(|v| v["error"].as_str().map(ToOwned::to_owned))
                                    .unwrap_or_else(|| format!("HTTP {code}"));
                                let _ = rep_tx.send(Stage2Reply::RoamRejected(err));
                            }
                            Err(err) => {
                                let _ = rep_tx.send(Stage2Reply::RoamRejected(err));
                            }
                        }
                    }
                    Stage2Cmd::Stop => {
                        let _ = stage2_http_request(&addr_bg, "POST", "/stop", Some("{}"));
                        let _ = rep_tx.send(Stage2Reply::RefreshDiagnostics);
                    }
                    Stage2Cmd::AcknowledgeLift { lift_event_id } => {
                        let body = serde_json::json!({
                            "acknowledge_lift": true,
                            "lift_event_id": lift_event_id,
                        })
                        .to_string();
                        match stage2_http_request(&addr_bg, "POST", "/stop", Some(&body)) {
                            Ok((200, resp)) => {
                                let acked = serde_json::from_str::<serde_json::Value>(&resp)
                                    .ok()
                                    .and_then(|v| v["lift_acknowledged"].as_bool())
                                    .unwrap_or(false);
                                let msg = if acked {
                                    format!(
                                        "Lift cutout (#{lift_event_id}) acknowledged — motion unlocked"
                                    )
                                } else {
                                    format!(
                                        "Lift cutout (#{lift_event_id}) not cleared — set Mouse flat and stationary on floor, then retry"
                                    )
                                };
                                let _ = rep_tx.send(Stage2Reply::Notice(msg));
                            }
                            Ok((code, resp)) => {
                                let err = serde_json::from_str::<serde_json::Value>(&resp)
                                    .ok()
                                    .and_then(|v| v["error"].as_str().map(ToOwned::to_owned))
                                    .unwrap_or_else(|| format!("HTTP {code}"));
                                let _ = rep_tx.send(Stage2Reply::Notice(format!(
                                    "Acknowledge lift error: {err}"
                                )));
                            }
                            Err(err) => {
                                let _ = rep_tx.send(Stage2Reply::Notice(format!(
                                    "Acknowledge lift error: {err}"
                                )));
                            }
                        }
                        let _ = rep_tx.send(Stage2Reply::RefreshDiagnostics);
                    }
                    Stage2Cmd::ResetServerMap {
                        keep_landmarks,
                        stop_first,
                        dispatched_frame,
                    } => {
                        if !keep_landmarks && stop_first {
                            match stage2_http_request(&addr_bg, "POST", "/stop", Some("{}")) {
                                Ok((200, _)) => {}
                                Ok((code, resp)) => {
                                    let err = serde_json::from_str::<serde_json::Value>(&resp)
                                        .ok()
                                        .and_then(|v| v["error"].as_str().map(ToOwned::to_owned))
                                        .unwrap_or_else(|| format!("HTTP {code}"));
                                    let _ = rep_tx.send(Stage2Reply::ServerMapReset {
                                        ok: false,
                                        keep_landmarks,
                                        new_frame: None,
                                        dispatched_frame,
                                        message: format!(
                                            "Clean start aborted (stop failed): {err}"
                                        ),
                                    });
                                    let _ = rep_tx.send(Stage2Reply::RefreshDiagnostics);
                                    continue;
                                }
                                Err(err) => {
                                    let _ = rep_tx.send(Stage2Reply::ServerMapReset {
                                        ok: false,
                                        keep_landmarks,
                                        new_frame: None,
                                        dispatched_frame,
                                        message: format!(
                                            "Clean start aborted (stop failed): {err}"
                                        ),
                                    });
                                    let _ = rep_tx.send(Stage2Reply::RefreshDiagnostics);
                                    continue;
                                }
                            }
                        }
                        let path = if keep_landmarks {
                            "/map/reset?keep_landmarks=1"
                        } else {
                            "/map/reset?keep_landmarks=0"
                        };
                        match stage2_http_request(&addr_bg, "POST", path, Some("{}")) {
                            Ok((200, resp)) => {
                                let new_frame = serde_json::from_str::<serde_json::Value>(&resp)
                                    .ok()
                                    .and_then(|v| {
                                        let s = v.get("started_unix_s")?.as_u64()?;
                                        let ep = v.get("map_epoch")?.as_u64()?;
                                        Some((s, ep))
                                    });
                                let message = if keep_landmarks {
                                    "Server map reset (landmarks preserved) — pose_uncertain cleared; verify retained landmarks after relocation".to_owned()
                                } else {
                                    "Clean start — local map, Pi map, ToF/tactile tracks, and landmarks cleared".to_owned()
                                };
                                let _ = rep_tx.send(Stage2Reply::ServerMapReset {
                                    ok: true,
                                    keep_landmarks,
                                    new_frame,
                                    dispatched_frame,
                                    message,
                                });
                            }
                            Ok((code, resp)) => {
                                let err = serde_json::from_str::<serde_json::Value>(&resp)
                                    .ok()
                                    .and_then(|v| v["error"].as_str().map(ToOwned::to_owned))
                                    .unwrap_or_else(|| format!("HTTP {code}"));
                                let _ = rep_tx.send(Stage2Reply::ServerMapReset {
                                    ok: false,
                                    keep_landmarks,
                                    new_frame: None,
                                    dispatched_frame,
                                    message: format!("Server map reset error: {err}"),
                                });
                            }
                            Err(err) => {
                                let _ = rep_tx.send(Stage2Reply::ServerMapReset {
                                    ok: false,
                                    keep_landmarks,
                                    new_frame: None,
                                    dispatched_frame,
                                    message: format!("Server map reset error: {err}"),
                                });
                            }
                        }
                        let _ = rep_tx.send(Stage2Reply::RefreshDiagnostics);
                    }
                    Stage2Cmd::Gimbal {
                        pan_deg,
                        tilt_deg,
                        center,
                    } => {
                        let body = if center {
                            serde_json::json!({ "center": true }).to_string()
                        } else {
                            serde_json::json!({
                                "pan_deg": pan_deg,
                                "tilt_deg": tilt_deg,
                            })
                            .to_string()
                        };
                        match stage2_http_request(&addr_bg, "POST", "/gimbal", Some(&body)) {
                            Ok((200, _)) => {}
                            Ok((code, resp)) => {
                                let err = serde_json::from_str::<serde_json::Value>(&resp)
                                    .ok()
                                    .and_then(|v| v["error"].as_str().map(ToOwned::to_owned))
                                    .unwrap_or_else(|| format!("HTTP {code}"));
                                let _ = rep_tx
                                    .send(Stage2Reply::Notice(format!("Gimbal error: {err}")));
                            }
                            Err(err) => {
                                let _ = rep_tx
                                    .send(Stage2Reply::Notice(format!("Gimbal error: {err}")));
                            }
                        }
                    }
                    Stage2Cmd::SetTether(state) => {
                        let body = serde_json::json!({ "state": state }).to_string();
                        match stage2_http_request(&addr_bg, "POST", "/tether", Some(&body)) {
                            Ok((200, _)) => {
                                let _ = rep_tx.send(Stage2Reply::Notice(format!(
                                    "Tether set to {} (operator)",
                                    state.as_str()
                                )));
                                let _ = rep_tx.send(Stage2Reply::RefreshDiagnostics);
                            }
                            Ok((code, resp)) => {
                                let err = serde_json::from_str::<serde_json::Value>(&resp)
                                    .ok()
                                    .and_then(|v| v["error"].as_str().map(ToOwned::to_owned))
                                    .unwrap_or_else(|| format!("HTTP {code}"));
                                let _ = rep_tx
                                    .send(Stage2Reply::Notice(format!("Tether error: {err}")));
                            }
                            Err(err) => {
                                let _ = rep_tx
                                    .send(Stage2Reply::Notice(format!("Tether error: {err}")));
                            }
                        }
                    }
                    Stage2Cmd::SetStandby(enabled) => {
                        let body = serde_json::json!({ "enabled": enabled }).to_string();
                        match stage2_http_request_with_timeout(
                            &addr_bg,
                            "POST",
                            "/standby",
                            Some(&body),
                            Duration::from_millis(2_500),
                        ) {
                            Ok((200, _)) => {
                                let msg = if enabled {
                                    "Entered low-power standby"
                                } else {
                                    "Woke from low-power standby (USB sensors recovering ~3s)"
                                };
                                let _ = rep_tx.send(Stage2Reply::Notice(msg.to_owned()));
                                let _ = rep_tx.send(Stage2Reply::RefreshDiagnostics);
                            }
                            Ok((code, resp)) => {
                                let err = serde_json::from_str::<serde_json::Value>(&resp)
                                    .ok()
                                    .and_then(|v| v["error"].as_str().map(ToOwned::to_owned))
                                    .unwrap_or_else(|| format!("HTTP {code}"));
                                let _ = rep_tx
                                    .send(Stage2Reply::Notice(format!("Standby error: {err}")));
                            }
                            Err(err) => {
                                let _ = rep_tx
                                    .send(Stage2Reply::Notice(format!("Standby error: {err}")));
                            }
                        }
                    }
                    Stage2Cmd::Shutdown { reason } => {
                        let body = serde_json::json!({
                            "confirm": true,
                            "reason": reason,
                        })
                        .to_string();
                        match stage2_http_request_with_timeout(
                            &addr_bg,
                            "POST",
                            "/shutdown",
                            Some(&body),
                            Duration::from_millis(3_000),
                        ) {
                            Ok((200 | 202, resp)) => {
                                let msg = serde_json::from_str::<serde_json::Value>(&resp)
                                    .ok()
                                    .and_then(|v| v["message"].as_str().map(ToOwned::to_owned))
                                    .unwrap_or_else(|| {
                                        "Powering off Pi — wait ~10s (solid red Pi LED) before flipping the main switch."
                                            .to_owned()
                                    });
                                let _ = rep_tx.send(Stage2Reply::Notice(msg));
                            }
                            Ok((code, resp)) => {
                                let err = serde_json::from_str::<serde_json::Value>(&resp)
                                    .ok()
                                    .and_then(|v| v["error"].as_str().map(ToOwned::to_owned))
                                    .unwrap_or_else(|| format!("HTTP {code}"));
                                let _ = rep_tx
                                    .send(Stage2Reply::Notice(format!("Power off error: {err}")));
                            }
                            Err(err) => {
                                let _ = rep_tx
                                    .send(Stage2Reply::Notice(format!("Power off error: {err}")));
                            }
                        }
                    }
                    Stage2Cmd::FetchLastTrace { label } => {
                        if let Ok((200, body)) =
                            stage2_http_request(&addr_bg, "GET", "/motion/last-trace", None)
                        {
                            let _ = rep_tx.send(Stage2Reply::LastTrace { label, json: body });
                        }
                    }
                    Stage2Cmd::FetchLandmarks => {
                        if let Ok((200, body)) =
                            stage2_http_request(&addr_bg, "GET", "/landmarks", None)
                            && let Ok(v) = serde_json::from_str::<serde_json::Value>(&body)
                        {
                            let frame = parse_http_frame(&v, None);
                            let mono_ms = v.get("mono_ms").and_then(serde_json::Value::as_u64);
                            let pi_pose = v.get("pose").and_then(parse_bounded_pose);
                            let landmarks = v
                                .get("landmarks")
                                .and_then(serde_json::Value::as_array)
                                .map(|arr| {
                                    arr.iter()
                                        .filter_map(|item| {
                                            let x_m = item.get("x_m")?.as_f64()?;
                                            let y_m = item.get("y_m")?.as_f64()?;
                                            let radius_m = item
                                                .get("radius_m")
                                                .and_then(serde_json::Value::as_f64)
                                                .unwrap_or(0.08);
                                            if !x_m.is_finite()
                                                || !y_m.is_finite()
                                                || x_m.abs() > 100.0
                                                || y_m.abs() > 100.0
                                                || !radius_m.is_finite()
                                            {
                                                return None;
                                            }
                                            Some(LiveLandmark {
                                                id: item.get("id")?.as_u64()?,
                                                name: item.get("name")?.as_str()?.to_owned(),
                                                x_m,
                                                y_m,
                                                kind: item
                                                    .get("kind")
                                                    .and_then(serde_json::Value::as_str)
                                                    .unwrap_or("landmark")
                                                    .to_owned(),
                                                note: item
                                                    .get("note")
                                                    .and_then(serde_json::Value::as_str)
                                                    .unwrap_or("")
                                                    .to_owned(),
                                                radius_m: radius_m.clamp(0.02, 2.0),
                                                low_obstacle: item
                                                    .get("low_obstacle")
                                                    .and_then(serde_json::Value::as_bool)
                                                    .unwrap_or(false),
                                            })
                                        })
                                        .collect()
                                })
                                .unwrap_or_default();
                            let tracked_low_obstacles = parse_tracked_low_obstacles(&v);
                            let _ = rep_tx.send(Stage2Reply::Landmarks {
                                frame,
                                mono_ms,
                                pi_pose,
                                landmarks,
                                tracked_low_obstacles,
                            });
                        }
                    }
                }
            }
        });
        let _ = cmd_tx.send(Stage2Cmd::Probe);
        Self {
            http_addr,
            motion_gen,
            tx: cmd_tx,
            rx: rep_rx,
            _handle: handle,
        }
    }
}

/// Derive the UDP teleop control address (`HOST:7422` by default) from a Stage 2 HTTP address.
pub fn derive_teleop_udp_addr(http_addr: &str, explicit_port: Option<u16>) -> Option<String> {
    let trimmed = http_addr.trim();
    if trimmed.is_empty() {
        return None;
    }
    let host = trimmed.rsplit_once(':').map_or(trimmed, |(h, _)| h).trim();
    if host.is_empty() {
        return None;
    }
    let port = explicit_port.unwrap_or(DEFAULT_TELEOP_PORT);
    Some(format!("{host}:{port}"))
}

enum TeleopClientCmd {
    Ping,
    Drive {
        v_mps: f64,
        omega_rps: f64,
        lease_ms: u64,
        allow_reverse: bool,
        soft_wall: bool,
        issued_at: Instant,
        motion_gen: u64,
    },
    Stop,
    Gimbal {
        pan_deg: f64,
        tilt_deg: f64,
        center: bool,
    },
}

struct TeleopUdpClient {
    addr: String,
    motion_gen: Arc<AtomicU64>,
    tx: Sender<TeleopClientCmd>,
    rx: Receiver<LiveTeleopStatus>,
    _handle: JoinHandle<()>,
}

impl TeleopUdpClient {
    fn spawn(addr: String) -> Self {
        let (cmd_tx, cmd_rx) = mpsc::channel::<TeleopClientCmd>();
        let (rep_tx, rep_rx) = mpsc::channel::<LiveTeleopStatus>();
        let motion_gen = Arc::new(AtomicU64::new(0));
        let motion_gen_bg = Arc::clone(&motion_gen);
        let addr_bg = addr.clone();
        let handle = thread::spawn(move || {
            let Ok(sock) = UdpSocket::bind("0.0.0.0:0") else {
                return;
            };
            let _ = sock.set_read_timeout(Some(Duration::from_millis(60)));
            let session_id = (SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map_or(1, |d| d.subsec_nanos())
                ^ std::process::id())
            .max(1);
            let mut seq = 0u64;
            let mut target_sock: Option<std::net::SocketAddr> = None;
            let mut buf = [0u8; MAX_TELEOP_PACKET_BYTES];

            while let Ok(first_cmd) = cmd_rx.recv() {
                let mut cmd = first_cmd;
                // Coalesce queued Drive intents; Stop always preempts immediately.
                if matches!(cmd, TeleopClientCmd::Drive { .. }) {
                    while let Ok(next) = cmd_rx.try_recv() {
                        match next {
                            TeleopClientCmd::Stop => {
                                cmd = TeleopClientCmd::Stop;
                                break;
                            }
                            TeleopClientCmd::Drive { .. } => {
                                cmd = next;
                            }
                            _ => {}
                        }
                    }
                }
                if let TeleopClientCmd::Drive {
                    issued_at,
                    motion_gen: cmd_gen,
                    ..
                } = &cmd
                    && (*cmd_gen != motion_gen_bg.load(Ordering::Acquire)
                        || issued_at.elapsed() > Duration::from_millis(90))
                {
                    continue;
                }
                if target_sock.is_none() {
                    target_sock = addr_bg.to_socket_addrs().ok().and_then(|mut it| it.next());
                }
                let Some(dest) = target_sock else {
                    continue;
                };
                seq += 1;
                let op = match cmd {
                    TeleopClientCmd::Ping => TeleopOp::Ping,
                    TeleopClientCmd::Stop => TeleopOp::Stop,
                    TeleopClientCmd::Drive {
                        v_mps,
                        omega_rps,
                        lease_ms,
                        allow_reverse,
                        soft_wall,
                        ..
                    } => TeleopOp::Drive {
                        v_mps,
                        omega_rps,
                        lease_ms,
                        allow_reverse,
                        soft_wall,
                    },
                    TeleopClientCmd::Gimbal {
                        pan_deg,
                        tilt_deg,
                        center,
                    } => TeleopOp::Gimbal {
                        pan_deg,
                        tilt_deg,
                        center,
                    },
                };
                let pkt = TeleopPacket {
                    session_id,
                    seq,
                    op,
                };
                let Ok(wire) = serde_json::to_vec(&pkt) else {
                    continue;
                };
                let t0 = Instant::now();
                if sock.send_to(&wire, dest).is_err() {
                    continue;
                }
                let deadline = Instant::now() + Duration::from_millis(65);
                let mut got_reply: Option<TeleopReply> = None;
                while Instant::now() < deadline {
                    match sock.recv_from(&mut buf) {
                        Ok((n, _)) => {
                            if let Ok(rep) = serde_json::from_slice::<TeleopReply>(&buf[..n])
                                && rep.seq == seq
                            {
                                got_reply = Some(rep);
                                break;
                            }
                        }
                        Err(_) => break,
                    }
                }
                if let Some(rep) = got_reply {
                    let rtt_ms = t0.elapsed().as_secs_f32() * 1000.0;
                    let _ = rep_tx.send(LiveTeleopStatus {
                        udp_active: true,
                        addr: Some(addr_bg.clone()),
                        rtt_ms: Some(rtt_ms),
                        applied_v_mps: rep.applied_v_mps,
                        applied_omega_rps: rep.applied_omega_rps,
                        reflex_scale: rep.reflex_scale,
                        forward_clearance_m: rep.forward_clearance_m,
                        reflex_veto: rep.reflex_veto,
                        reflex_blocker: rep.reflex_blocker,
                        updated_at: Some(Instant::now()),
                        waking: rep.waking,
                        last_error: rep.error,
                    });
                }
            }
        });
        let _ = cmd_tx.send(TeleopClientCmd::Ping);
        Self {
            addr,
            motion_gen,
            tx: cmd_tx,
            rx: rep_rx,
            _handle: handle,
        }
    }
}

/// Derive the Stage 2 `moused` HTTP control address (`HOST:7421`) from a Live Rover
/// target string (`HOST:7420`, `ssh://USER@HOST`, or `HOST`).
pub fn derive_http_control_addr(target: &str) -> Option<String> {
    let trimmed = target.trim();
    if trimmed.is_empty() {
        return None;
    }
    if let Some(ssh_rest) = trimmed.strip_prefix("ssh://") {
        let host_part = ssh_rest.rsplit_once('@').map_or(ssh_rest, |(_, h)| h);
        let host = host_part.split(':').next().unwrap_or(host_part).trim();
        if host.is_empty() || host.starts_with('-') {
            return None;
        }
        return Some(format!("{host}:7421"));
    }
    if let Some((host, port_str)) = trimmed.rsplit_once(':')
        && !host.is_empty()
        && let Ok(port) = port_str.parse::<u16>()
    {
        let http_port = if port == 7420 {
            7421
        } else {
            port.saturating_add(1)
        };
        return Some(format!("{host}:{http_port}"));
    }
    Some(format!("{trimmed}:7421"))
}

fn stage2_http_request(
    addr: &str,
    method: &str,
    path: &str,
    body: Option<&str>,
) -> Result<(u16, String), String> {
    stage2_http_request_with_timeout(addr, method, path, body, Duration::from_millis(750))
}

fn stage2_http_request_with_timeout(
    addr: &str,
    method: &str,
    path: &str,
    body: Option<&str>,
    read_timeout: Duration,
) -> Result<(u16, String), String> {
    let sock = addr
        .to_socket_addrs()
        .ok()
        .and_then(|mut it| it.next())
        .ok_or_else(|| format!("cannot resolve {addr}"))?;
    let mut stream =
        TcpStream::connect_timeout(&sock, Duration::from_millis(450)).map_err(|e| e.to_string())?;
    let _ = stream.set_read_timeout(Some(read_timeout));
    let _ = stream.set_write_timeout(Some(Duration::from_millis(450)));
    let payload = body.unwrap_or("");
    let req = if body.is_some() {
        format!(
            "{method} {path} HTTP/1.1\r\nHost: {addr}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{payload}",
            payload.len()
        )
    } else {
        format!("{method} {path} HTTP/1.1\r\nHost: {addr}\r\nConnection: close\r\n\r\n")
    };
    stream
        .write_all(req.as_bytes())
        .map_err(|e| e.to_string())?;
    let _ = stream.flush();
    let mut raw = String::new();
    stream.read_to_string(&mut raw).map_err(|e| e.to_string())?;
    let status_code = raw
        .lines()
        .next()
        .and_then(|l| l.split_whitespace().nth(1))
        .and_then(|c| c.parse::<u16>().ok())
        .ok_or_else(|| "malformed HTTP response".to_owned())?;
    let resp_body = raw.split_once("\r\n\r\n").map_or("", |(_, b)| b).to_owned();
    Ok((status_code, resp_body))
}

#[derive(Default)]
struct CameraSlot {
    frame: Option<LiveCameraFrame>,
    error: Option<String>,
}

/// Single-slot latest-frame mailbox decoupling the MJPEG socket reader from
/// CPU-bound JPEG decoding so the TCP receive buffer always drains immediately
/// and older undecoded frames are dropped instead of building multi-second lag.
#[derive(Default)]
struct RawJpegSlot {
    pending: Option<(u64, Vec<u8>)>,
    recycle: Option<Vec<u8>>,
    stop: bool,
}

struct RawJpegMailbox {
    inner: Mutex<RawJpegSlot>,
    cvar: Condvar,
}

impl RawJpegMailbox {
    fn new() -> Self {
        Self {
            inner: Mutex::new(RawJpegSlot::default()),
            cvar: Condvar::new(),
        }
    }

    /// Publish the newest raw JPEG frame, overwriting any unconsumed older frame
    /// and returning a recycled byte buffer (if available) to avoid per-frame
    /// heap churn.
    fn publish(&self, seq: u64, jpeg: Vec<u8>) -> Vec<u8> {
        let mut guard = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        let replaced = guard.pending.replace((seq, jpeg)).map(|(_, old)| old);
        let recycle = replaced
            .or_else(|| guard.recycle.take())
            .unwrap_or_else(|| Vec::with_capacity(64 * 1024));
        self.cvar.notify_one();
        recycle
    }

    fn clear_pending(&self) {
        let mut guard = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        if let Some((_, old)) = guard.pending.take() {
            guard.recycle = Some(old);
        }
    }

    fn take_blocking(&self) -> Option<(u64, Vec<u8>)> {
        let mut guard = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        loop {
            if guard.stop {
                return None;
            }
            if let Some(frame) = guard.pending.take() {
                return Some(frame);
            }
            guard = self.cvar.wait(guard).unwrap_or_else(|e| e.into_inner());
        }
    }

    fn return_buffer(&self, mut buf: Vec<u8>) {
        buf.clear();
        let mut guard = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        if guard.recycle.is_none() {
            guard.recycle = Some(buf);
        }
    }

    fn stop(&self) {
        let mut guard = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        guard.stop = true;
        guard.pending = None;
        self.cvar.notify_all();
    }
}

enum MjpegStreamExit {
    Restart,
    NotSupported,
    HttpError(u16),
    IoError(String),
}

fn read_line_interruptible<R: BufRead>(
    reader: &mut R,
    buf: &mut String,
    stop: &AtomicBool,
    enabled: &AtomicBool,
    target_fps: &AtomicU32,
    active_fps: u32,
    timeout: Duration,
) -> Result<usize, MjpegStreamExit> {
    buf.clear();
    let deadline = Instant::now() + timeout;
    loop {
        if stop.load(Ordering::Relaxed)
            || !enabled.load(Ordering::Relaxed)
            || target_fps.load(Ordering::Relaxed) != active_fps
        {
            return Err(MjpegStreamExit::Restart);
        }
        match reader.read_line(buf) {
            Ok(n) => return Ok(n),
            Err(err)
                if matches!(
                    err.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) =>
            {
                if Instant::now() >= deadline {
                    return Err(MjpegStreamExit::IoError(
                        "camera stream timed out".to_owned(),
                    ));
                }
            }
            Err(err) => return Err(MjpegStreamExit::IoError(err.to_string())),
        }
    }
}

fn read_exact_interruptible<R: Read>(
    reader: &mut R,
    buf: &mut [u8],
    stop: &AtomicBool,
    enabled: &AtomicBool,
    target_fps: &AtomicU32,
    active_fps: u32,
    timeout: Duration,
) -> Result<(), MjpegStreamExit> {
    let mut offset = 0;
    let deadline = Instant::now() + timeout;
    while offset < buf.len() {
        if stop.load(Ordering::Relaxed)
            || !enabled.load(Ordering::Relaxed)
            || target_fps.load(Ordering::Relaxed) != active_fps
        {
            return Err(MjpegStreamExit::Restart);
        }
        match reader.read(&mut buf[offset..]) {
            Ok(0) => {
                return Err(MjpegStreamExit::IoError(
                    "camera stream closed mid-frame".to_owned(),
                ));
            }
            Ok(n) => offset += n,
            Err(err)
                if matches!(
                    err.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) =>
            {
                if Instant::now() >= deadline {
                    return Err(MjpegStreamExit::IoError(
                        "camera frame timed out".to_owned(),
                    ));
                }
            }
            Err(err) => return Err(MjpegStreamExit::IoError(err.to_string())),
        }
    }
    Ok(())
}

fn stream_mjpeg_once(
    http_addr: &str,
    active_fps: u32,
    stop: &AtomicBool,
    enabled: &AtomicBool,
    target_fps: &AtomicU32,
    raw_mailbox: &RawJpegMailbox,
    last_seq: &mut Option<u64>,
) -> MjpegStreamExit {
    let sock = match http_addr
        .to_socket_addrs()
        .ok()
        .and_then(|mut it| it.next())
    {
        Some(s) => s,
        None => return MjpegStreamExit::IoError(format!("cannot resolve {http_addr}")),
    };
    let mut stream = match TcpStream::connect_timeout(&sock, Duration::from_millis(500)) {
        Ok(s) => s,
        Err(err) => return MjpegStreamExit::IoError(err.to_string()),
    };
    let _ = stream.set_nodelay(true);
    let _ = stream.set_read_timeout(Some(Duration::from_millis(400)));
    let _ = stream.set_write_timeout(Some(Duration::from_millis(500)));
    let req = format!(
        "GET /stream.mjpg?fps={active_fps} HTTP/1.1\r\nHost: {http_addr}\r\nConnection: close\r\n\r\n"
    );
    if let Err(err) = stream
        .write_all(req.as_bytes())
        .and_then(|()| stream.flush())
    {
        return MjpegStreamExit::IoError(err.to_string());
    }

    let mut reader = BufReader::with_capacity(64 * 1024, stream);
    let mut line = String::new();
    match read_line_interruptible(
        &mut reader,
        &mut line,
        stop,
        enabled,
        target_fps,
        active_fps,
        Duration::from_secs(4),
    ) {
        Ok(0) => return MjpegStreamExit::IoError("empty HTTP response".to_owned()),
        Ok(_) => {}
        Err(exit) => return exit,
    }
    let Some(status_code) = line
        .split_whitespace()
        .nth(1)
        .and_then(|c| c.parse::<u16>().ok())
    else {
        return MjpegStreamExit::IoError("malformed HTTP status line".to_owned());
    };
    if status_code == 404 {
        return MjpegStreamExit::NotSupported;
    }
    if status_code != 200 {
        return MjpegStreamExit::HttpError(status_code);
    }

    // Drain HTTP response headers until blank line and confirm multipart response.
    let mut is_multipart = false;
    loop {
        match read_line_interruptible(
            &mut reader,
            &mut line,
            stop,
            enabled,
            target_fps,
            active_fps,
            Duration::from_secs(3),
        ) {
            Ok(0) => return MjpegStreamExit::IoError("EOF in HTTP headers".to_owned()),
            Ok(_) if line.trim().is_empty() => break,
            Ok(_) => {
                if let Some((k, v)) = line.split_once(':')
                    && k.trim().eq_ignore_ascii_case("content-type")
                    && v.to_ascii_lowercase().contains("multipart/")
                {
                    is_multipart = true;
                }
            }
            Err(exit) => return exit,
        }
    }
    if !is_multipart {
        return MjpegStreamExit::NotSupported;
    }

    // Read multipart JPEG frames continuously until stop, pause, FPS change, or disconnect.
    let mut jpeg_buf = Vec::with_capacity(64 * 1024);
    loop {
        // Find next `--boundary` line.
        loop {
            match read_line_interruptible(
                &mut reader,
                &mut line,
                stop,
                enabled,
                target_fps,
                active_fps,
                Duration::from_secs(4),
            ) {
                Ok(0) => return MjpegStreamExit::IoError("camera stream ended".to_owned()),
                Ok(_) if line.trim().starts_with("--") => break,
                Ok(_) => {}
                Err(exit) => return exit,
            }
        }

        // Parse part headers (`Content-Length` and optional `X-Frame-Seq`).
        let mut content_len: Option<usize> = None;
        let mut seq_opt: Option<u64> = None;
        loop {
            match read_line_interruptible(
                &mut reader,
                &mut line,
                stop,
                enabled,
                target_fps,
                active_fps,
                Duration::from_secs(3),
            ) {
                Ok(0) => return MjpegStreamExit::IoError("EOF in part headers".to_owned()),
                Ok(_) if line.trim().is_empty() => break,
                Ok(_) => {
                    if let Some((k, v)) = line.split_once(':') {
                        let key = k.trim();
                        let val = v.trim();
                        if key.eq_ignore_ascii_case("content-length") {
                            content_len = val.parse::<usize>().ok();
                        } else if key.eq_ignore_ascii_case("x-frame-seq") {
                            seq_opt = val.parse::<u64>().ok();
                        }
                    }
                }
                Err(exit) => return exit,
            }
        }

        let Some(len) = content_len.filter(|&n| (16..=4 * 1024 * 1024).contains(&n)) else {
            return MjpegStreamExit::IoError("invalid multipart Content-Length".to_owned());
        };
        jpeg_buf.resize(len, 0);
        if let Err(exit) = read_exact_interruptible(
            &mut reader,
            &mut jpeg_buf,
            stop,
            enabled,
            target_fps,
            active_fps,
            Duration::from_secs(3),
        ) {
            return exit;
        }
        let seq = seq_opt.unwrap_or_else(|| last_seq.unwrap_or(0) + 1);
        *last_seq = Some(seq);
        let next_buf = raw_mailbox.publish(seq, std::mem::take(&mut jpeg_buf));
        jpeg_buf = next_buf;
    }
}

struct CameraWorker {
    stop: Arc<AtomicBool>,
    enabled: Arc<AtomicBool>,
    target_fps: Arc<AtomicU32>,
    slot: Arc<Mutex<CameraSlot>>,
    raw_mailbox: Arc<RawJpegMailbox>,
    _reader_handle: JoinHandle<()>,
    _decoder_handle: JoinHandle<()>,
}

impl CameraWorker {
    fn spawn(http_addr: String, initial_enabled: bool, initial_fps: u32) -> Self {
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);
        let enabled = Arc::new(AtomicBool::new(initial_enabled));
        let enabled_bg = Arc::clone(&enabled);
        let target_fps = Arc::new(AtomicU32::new(initial_fps.clamp(1, 30)));
        let target_fps_bg = Arc::clone(&target_fps);
        let slot = Arc::new(Mutex::new(CameraSlot::default()));
        let slot_bg = Arc::clone(&slot);
        let slot_dec = Arc::clone(&slot);
        let raw_mailbox = Arc::new(RawJpegMailbox::new());
        let raw_reader = Arc::clone(&raw_mailbox);
        let raw_decoder = Arc::clone(&raw_mailbox);
        let decoder_handle = thread::spawn(move || {
            while let Some((seq, jpeg)) = raw_decoder.take_blocking() {
                if let Ok(img) =
                    image::load_from_memory_with_format(&jpeg, image::ImageFormat::Jpeg)
                {
                    let rgba_img = img.to_rgba8();
                    let width = rgba_img.width() as usize;
                    let height = rgba_img.height() as usize;
                    if let Ok(mut guard) = slot_dec.lock() {
                        guard.frame = Some(LiveCameraFrame {
                            seq,
                            width,
                            height,
                            rgba: rgba_img.into_raw(),
                            received_at: Instant::now(),
                        });
                        guard.error = None;
                    }
                }
                raw_decoder.return_buffer(jpeg);
            }
        });
        let reader_handle = thread::spawn(move || {
            let mut last_seq: Option<u64> = None;
            let mut had_error = false;
            let mut stream_supported = true;
            let set_err = |msg: String| {
                if let Ok(mut guard) = slot_bg.lock() {
                    guard.error = Some(msg);
                }
            };
            while !stop_bg.load(Ordering::Relaxed) {
                if !enabled_bg.load(Ordering::Relaxed) {
                    raw_reader.clear_pending();
                    thread::sleep(Duration::from_millis(80));
                    continue;
                }
                if stream_supported {
                    let fps = target_fps_bg.load(Ordering::Relaxed).clamp(1, 30);
                    match stream_mjpeg_once(
                        &http_addr,
                        fps,
                        &stop_bg,
                        &enabled_bg,
                        &target_fps_bg,
                        &raw_reader,
                        &mut last_seq,
                    ) {
                        MjpegStreamExit::Restart => {
                            had_error = false;
                            continue;
                        }
                        MjpegStreamExit::NotSupported => {
                            stream_supported = false;
                            continue;
                        }
                        MjpegStreamExit::HttpError(code) => {
                            if !had_error {
                                had_error = true;
                                let msg = if code == 503 {
                                    "camera waking / unavailable (HTTP 503)".to_owned()
                                } else {
                                    format!("camera unavailable (HTTP {code})")
                                };
                                set_err(msg);
                            }
                            thread::sleep(Duration::from_millis(900));
                            continue;
                        }
                        MjpegStreamExit::IoError(err) => {
                            if !had_error {
                                had_error = true;
                                set_err(format!("camera stream: {err}"));
                            }
                            thread::sleep(Duration::from_millis(800));
                            continue;
                        }
                    }
                }
                // Automatic fallback to 2 Hz `/snapshot.jpg` polling for older `moused` daemons.
                let t0 = Instant::now();
                match stage2_http_get_bytes(&http_addr, "/snapshot.jpg") {
                    Ok((200, seq_opt, bytes)) => {
                        had_error = false;
                        if seq_opt.is_some() && seq_opt == last_seq {
                            thread::sleep(Duration::from_millis(250));
                            continue;
                        }
                        let seq = seq_opt.unwrap_or_else(|| last_seq.unwrap_or(0) + 1);
                        last_seq = Some(seq);
                        let _ = raw_reader.publish(seq, bytes);
                    }
                    Ok((code, _, _)) => {
                        if !had_error {
                            had_error = true;
                            set_err(format!("camera unavailable (HTTP {code})"));
                        }
                        thread::sleep(Duration::from_millis(1200));
                        continue;
                    }
                    Err(err) => {
                        if !had_error {
                            had_error = true;
                            set_err(format!("camera fetch: {err}"));
                        }
                        thread::sleep(Duration::from_millis(1200));
                        continue;
                    }
                }
                let elapsed = t0.elapsed();
                if elapsed < LIVE_CAMERA_PERIOD {
                    thread::sleep(LIVE_CAMERA_PERIOD - elapsed);
                }
            }
        });
        Self {
            stop,
            enabled,
            target_fps,
            slot,
            raw_mailbox,
            _reader_handle: reader_handle,
            _decoder_handle: decoder_handle,
        }
    }
}

impl Drop for CameraWorker {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        self.raw_mailbox.stop();
    }
}

struct StatusDiag {
    host: LiveHostHealth,
    sensor_rig: Option<SensorRig>,
    camera_geom: Option<FpvCameraGeometry>,
    depth_mount: Option<tof::Mount>,
    rear_depth_mount: Option<tof::Mount>,
    standby: Option<LiveStandbyStatus>,
    roam: Option<LiveRoamStatus>,
    teleop_port: Option<u16>,
    acoustic: Option<LiveAcousticHealth>,
    motion_policy: Option<String>,
    last_stop_reason: Option<String>,
    effective_forward_clearance_m: Option<f64>,
    reflex_blocker: Option<String>,
    motion_fault: Option<EffectivenessEvent>,
    motor_stall: Option<LiveMotorStall>,
    lift_latched: bool,
    lift_hold_active: bool,
    lift_event_id: Option<u64>,
    pose_uncertain: bool,
    pose_uncertain_reason: Option<String>,
    console_connected: bool,
    console_surface: Option<LiveConsoleSurface>,
    tactile_obstacles: Vec<LiveTactileObstacle>,
    recent_effectiveness: Vec<EffectivenessEvent>,
    frame: Option<(u64, u64)>,
    mono_ms: Option<u64>,
    pi_pose: Option<Pose>,
    fusion: Option<LiveFusionState>,
}

enum DiagMsg {
    Terrain(Box<LiveTerrainState>),
    RearTerrain(Box<LiveRearTerrainState>),
    Status(Box<StatusDiag>),
    Devices {
        healthy: bool,
        checks: Vec<LiveSubsystemCheck>,
        warnings: Vec<String>,
        errors: Vec<String>,
        acoustic: Option<LiveAcousticHealth>,
    },
}

enum DisplayMsg {
    Oled(Box<LiveOledDisplay>),
    Console(Box<LiveConsoleDisplay>),
    Notice(String),
}

struct DiagnosticsWorker {
    stop: Arc<AtomicBool>,
    poll_terrain: Arc<AtomicBool>,
    fast_terrain: Arc<AtomicBool>,
    fast_status: Arc<AtomicBool>,
    refresh_now: Arc<AtomicBool>,
    rx: Receiver<DiagMsg>,
    _handle: JoinHandle<()>,
}

/// Independent background poller for `/oled` and `/console` display mirrors so slow
/// display endpoints never delay `/status`, `/terrain`, or safety-critical `Stage2Client` stops.
struct DisplaysWorker {
    stop: Arc<AtomicBool>,
    poll_displays: Arc<AtomicBool>,
    refresh_now: Arc<AtomicBool>,
    rx: Receiver<DisplayMsg>,
    _handle: JoinHandle<()>,
}

/// Dedicated bounded non-safety worker for `POST /console {"page": ...}` switches so an
/// in-flight console HTTP request can never block `Stage2Cmd::Stop` or manual drive leases.
struct ConsoleCmdWorker {
    tx: mpsc::SyncSender<String>,
    rx: Receiver<DisplayMsg>,
    _handle: JoinHandle<()>,
}

const LIVE_TERRAIN_POLL_PERIOD: Duration = Duration::from_millis(500);
const LIVE_TERRAIN_FAST_POLL_PERIOD: Duration = Duration::from_millis(150);
const LIVE_DISPLAYS_POLL_PERIOD: Duration = Duration::from_millis(500);
const LIVE_DISPLAYS_HTTP_TIMEOUT: Duration = Duration::from_millis(700);
const LIVE_DISPLAYS_ERROR_BACKOFF: Duration = Duration::from_millis(2_000);
const LIVE_STATUS_POLL_PERIOD: Duration = Duration::from_millis(1_500);
const LIVE_STATUS_FAST_POLL_PERIOD: Duration = Duration::from_millis(300);
const LIVE_ACOUSTIC_HISTORY_LEN: usize = 180;

impl DisplaysWorker {
    fn spawn(http_addr: String, initial_poll_displays: bool) -> Self {
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);
        let poll_displays = Arc::new(AtomicBool::new(initial_poll_displays));
        let poll_displays_bg = Arc::clone(&poll_displays);
        let refresh_now = Arc::new(AtomicBool::new(true));
        let refresh_now_bg = Arc::clone(&refresh_now);
        let (tx, rx) = mpsc::sync_channel::<DisplayMsg>(8);

        let handle = thread::spawn(move || {
            let mut next_oled = Instant::now();
            let mut next_console = Instant::now();

            while !stop_bg.load(Ordering::Relaxed) {
                let forced = refresh_now_bg.swap(false, Ordering::Relaxed);
                let now = Instant::now();
                if poll_displays_bg.load(Ordering::Relaxed) {
                    if forced || now >= next_oled {
                        match stage2_http_request_with_timeout(
                            &http_addr,
                            "GET",
                            "/oled",
                            None,
                            LIVE_DISPLAYS_HTTP_TIMEOUT,
                        ) {
                            Ok((200, body)) => {
                                if let Ok(v) = serde_json::from_str::<serde_json::Value>(&body) {
                                    let _ = tx.try_send(DisplayMsg::Oled(Box::new(
                                        parse_oled_display(&v),
                                    )));
                                }
                                next_oled = Instant::now() + LIVE_DISPLAYS_POLL_PERIOD;
                            }
                            _ => {
                                next_oled = Instant::now() + LIVE_DISPLAYS_ERROR_BACKOFF;
                            }
                        }
                    }
                    if stop_bg.load(Ordering::Relaxed) {
                        break;
                    }
                    let now = Instant::now();
                    if forced || now >= next_console {
                        match stage2_http_request_with_timeout(
                            &http_addr,
                            "GET",
                            "/console",
                            None,
                            LIVE_DISPLAYS_HTTP_TIMEOUT,
                        ) {
                            Ok((200, body)) => {
                                if let Ok(v) = serde_json::from_str::<serde_json::Value>(&body) {
                                    let _ = tx.try_send(DisplayMsg::Console(Box::new(
                                        parse_console_display(&v),
                                    )));
                                }
                                next_console = Instant::now() + LIVE_DISPLAYS_POLL_PERIOD;
                            }
                            _ => {
                                next_console = Instant::now() + LIVE_DISPLAYS_ERROR_BACKOFF;
                            }
                        }
                    }
                }
                for _ in 0..8 {
                    if stop_bg.load(Ordering::Relaxed) || refresh_now_bg.load(Ordering::Relaxed) {
                        break;
                    }
                    thread::sleep(Duration::from_millis(25));
                }
            }
        });

        Self {
            stop,
            poll_displays,
            refresh_now,
            rx,
            _handle: handle,
        }
    }
}

impl Drop for DisplaysWorker {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

impl ConsoleCmdWorker {
    fn spawn(http_addr: String, display_refresh: Arc<AtomicBool>) -> Self {
        let (tx, cmd_rx) = mpsc::sync_channel::<String>(4);
        let (rep_tx, rx) = mpsc::sync_channel::<DisplayMsg>(8);
        let handle = thread::spawn(move || {
            while let Ok(mut page) = cmd_rx.recv() {
                // Coalesce burst clicks so only the latest requested page is sent.
                while let Ok(newer) = cmd_rx.try_recv() {
                    page = newer;
                }
                let body = serde_json::json!({ "page": page }).to_string();
                match stage2_http_request_with_timeout(
                    &http_addr,
                    "POST",
                    "/console",
                    Some(&body),
                    Duration::from_millis(1_500),
                ) {
                    Ok((200, _)) => {
                        display_refresh.store(true, Ordering::Relaxed);
                    }
                    Ok((code, resp)) => {
                        let err = serde_json::from_str::<serde_json::Value>(&resp)
                            .ok()
                            .and_then(|v| v["error"].as_str().map(ToOwned::to_owned))
                            .unwrap_or_else(|| format!("HTTP {code}"));
                        let _ = rep_tx
                            .try_send(DisplayMsg::Notice(format!("Console page error: {err}")));
                    }
                    Err(err) => {
                        let _ = rep_tx
                            .try_send(DisplayMsg::Notice(format!("Console page error: {err}")));
                    }
                }
            }
        });
        Self {
            tx,
            rx,
            _handle: handle,
        }
    }
}

impl DiagnosticsWorker {
    fn spawn(http_addr: String, initial_poll_terrain: bool, initial_fast_terrain: bool) -> Self {
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);
        let poll_terrain = Arc::new(AtomicBool::new(initial_poll_terrain));
        let poll_terrain_bg = Arc::clone(&poll_terrain);
        let fast_terrain = Arc::new(AtomicBool::new(initial_fast_terrain));
        let fast_terrain_bg = Arc::clone(&fast_terrain);
        let fast_status = Arc::new(AtomicBool::new(false));
        let fast_status_bg = Arc::clone(&fast_status);
        let refresh_now = Arc::new(AtomicBool::new(true));
        let refresh_now_bg = Arc::clone(&refresh_now);
        let (tx, rx) = mpsc::sync_channel::<DiagMsg>(16);

        let handle = thread::spawn(move || {
            let mut last_terrain = Instant::now() - LIVE_TERRAIN_POLL_PERIOD;
            let mut last_rear_terrain = Instant::now() - LIVE_TERRAIN_POLL_PERIOD;
            let mut last_status = Instant::now() - LIVE_STATUS_POLL_PERIOD;
            let mut last_devices = Instant::now() - LIVE_STATUS_POLL_PERIOD;
            let mut terrain_404_until: Option<Instant> = None;
            let mut rear_terrain_404_until: Option<Instant> = None;

            while !stop_bg.load(Ordering::Relaxed) {
                let forced = refresh_now_bg.swap(false, Ordering::Relaxed);
                let now = Instant::now();
                let status_period = if fast_status_bg.load(Ordering::Relaxed) {
                    LIVE_STATUS_FAST_POLL_PERIOD
                } else {
                    LIVE_STATUS_POLL_PERIOD
                };

                if forced || now.saturating_duration_since(last_status) >= status_period {
                    last_status = now;
                    if let Ok((200, body)) = stage2_http_request(&http_addr, "GET", "/status", None)
                        && let Ok(v) = serde_json::from_str::<serde_json::Value>(&body)
                    {
                        let _ = tx.try_send(parse_status_diag(&v));
                    }
                    if stop_bg.load(Ordering::Relaxed) {
                        break;
                    }
                }
                if forced || now.saturating_duration_since(last_devices) >= LIVE_STATUS_POLL_PERIOD
                {
                    last_devices = now;
                    if let Ok((200, body)) =
                        stage2_http_request(&http_addr, "GET", "/devices", None)
                        && let Ok(v) = serde_json::from_str::<serde_json::Value>(&body)
                    {
                        let _ = tx.try_send(parse_devices_diag(&v));
                    }
                }

                if stop_bg.load(Ordering::Relaxed) {
                    break;
                }

                let terrain_period = if fast_terrain_bg.load(Ordering::Relaxed) {
                    LIVE_TERRAIN_FAST_POLL_PERIOD
                } else {
                    LIVE_TERRAIN_POLL_PERIOD
                };
                let terrain_cooled = terrain_404_until.is_none_or(|t| now >= t);
                if poll_terrain_bg.load(Ordering::Relaxed)
                    && terrain_cooled
                    && (forced || now.saturating_duration_since(last_terrain) >= terrain_period)
                {
                    last_terrain = now;
                    match stage2_http_request(&http_addr, "GET", "/terrain", None) {
                        Ok((200, body)) => {
                            terrain_404_until = None;
                            if let Ok(v) = serde_json::from_str::<serde_json::Value>(&body) {
                                let _ = tx.try_send(DiagMsg::Terrain(Box::new(
                                    parse_terrain_response(&v),
                                )));
                            }
                        }
                        Ok((404, _)) => {
                            // Front depth reader disabled on this daemon; back off to 10 s.
                            terrain_404_until = Some(now + Duration::from_secs(10));
                            let _ = tx.try_send(DiagMsg::Terrain(Box::new(LiveTerrainState {
                                available: false,
                                seq: None,
                                valid: false,
                                state: "disabled".to_owned(),
                                finding: None,
                                reason: Some("front depth reader not enabled on moused".to_owned()),
                                age_ms: None,
                                supported: None,
                                low: None,
                                raised: None,
                                nearest_low_mm: None,
                                lidar_sweeps: None,
                                delta_mm: None,
                                pitch_deg: None,
                                roll_deg: None,
                                tilt_error: None,
                                raw_mm: [[0; 8]; 8],
                                cell_kinds: [[TerrainCellKind::None; 8]; 8],
                                mount: None,
                                received_at: Instant::now(),
                            })));
                        }
                        _ => {}
                    }
                }
                let rear_terrain_cooled = rear_terrain_404_until.is_none_or(|t| now >= t);
                if poll_terrain_bg.load(Ordering::Relaxed)
                    && rear_terrain_cooled
                    && (forced
                        || now.saturating_duration_since(last_rear_terrain) >= terrain_period)
                {
                    last_rear_terrain = now;
                    match stage2_http_request(&http_addr, "GET", "/terrain/rear", None) {
                        Ok((200, body)) => {
                            rear_terrain_404_until = None;
                            if let Ok(v) = serde_json::from_str::<serde_json::Value>(&body) {
                                let _ = tx.try_send(DiagMsg::RearTerrain(Box::new(
                                    parse_rear_terrain_response(&v),
                                )));
                            }
                        }
                        Ok((404, _)) => {
                            // Rear depth reader disabled or unsupported on this daemon; back off to 10 s.
                            rear_terrain_404_until = Some(now + Duration::from_secs(10));
                            let _ =
                                tx.try_send(DiagMsg::RearTerrain(Box::new(LiveRearTerrainState {
                                    available: false,
                                    seq: None,
                                    valid: false,
                                    age_ms: None,
                                    tilt_applied: false,
                                    low_points: 0,
                                    drop_points: 0,
                                    nearest_low_m: None,
                                    nearest_drop_m: None,
                                    raw_mm: [[0; 8]; 8],
                                    cell_kinds: [[TerrainCellKind::None; 8]; 8],
                                    mount: None,
                                    reason: Some(
                                        "rear depth reader not enabled on moused".to_owned(),
                                    ),
                                    received_at: Instant::now(),
                                })));
                        }
                        _ => {}
                    }
                }

                // Sleep in short slices so stop, forced refresh, or fast ToF polling wakes promptly.
                let slices = if fast_terrain_bg.load(Ordering::Relaxed)
                    || fast_status_bg.load(Ordering::Relaxed)
                {
                    4
                } else {
                    10
                };
                for _ in 0..slices {
                    if stop_bg.load(Ordering::Relaxed) || refresh_now_bg.load(Ordering::Relaxed) {
                        break;
                    }
                    thread::sleep(Duration::from_millis(25));
                }
            }
        });

        Self {
            stop,
            poll_terrain,
            fast_terrain,
            fast_status,
            refresh_now,
            rx,
            _handle: handle,
        }
    }
}

impl Drop for DiagnosticsWorker {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

fn parse_acoustic_health(v: &serde_json::Value) -> Option<LiveAcousticHealth> {
    let obj = v.as_object()?;
    Some(LiveAcousticHealth {
        device: obj
            .get("device")
            .and_then(serde_json::Value::as_str)
            .unwrap_or("")
            .to_owned(),
        state: obj
            .get("state")
            .and_then(serde_json::Value::as_str)
            .unwrap_or("unknown")
            .to_owned(),
        connected: obj
            .get("connected")
            .and_then(serde_json::Value::as_bool)
            .unwrap_or(false),
        dsp_us_ema: obj
            .get("dsp_us_ema")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(0.0),
        dsp_us_max: obj
            .get("dsp_us_max")
            .and_then(serde_json::Value::as_u64)
            .unwrap_or(0),
        xruns_total: obj
            .get("xruns_total")
            .and_then(serde_json::Value::as_u64)
            .unwrap_or(0),
        discontinuities_total: obj
            .get("discontinuities_total")
            .and_then(serde_json::Value::as_u64)
            .unwrap_or(0),
        baseline_ready: obj
            .get("baseline_ready")
            .and_then(serde_json::Value::as_bool)
            .unwrap_or(false),
        baseline_rms_dbfs: obj
            .get("baseline_rms_dbfs")
            .and_then(serde_json::Value::as_f64),
    })
}

fn parse_motor_stall(v: &serde_json::Value) -> Option<LiveMotorStall> {
    let obj = v.as_object()?;
    Some(LiveMotorStall {
        stall_mask: obj.get("stall_mask")?.as_u64()? as u8,
        stalls_total: obj.get("stalls_total")?.as_u64()? as u32,
        recoveries_left: obj
            .get("recoveries_left")
            .and_then(serde_json::Value::as_u64)
            .unwrap_or(0) as u32,
        recoveries_right: obj
            .get("recoveries_right")
            .and_then(serde_json::Value::as_u64)
            .unwrap_or(0) as u32,
    })
}

fn parse_roam_status(v: &serde_json::Value) -> Option<LiveRoamStatus> {
    let obj = v.as_object()?;
    let target_xy = obj
        .get("target_xy")
        .and_then(serde_json::Value::as_array)
        .filter(|arr| arr.len() == 2)
        .and_then(|arr| Some((arr[0].as_f64()?, arr[1].as_f64()?)));
    Some(LiveRoamStatus {
        active: obj
            .get("active")
            .and_then(serde_json::Value::as_bool)
            .unwrap_or(false),
        id: obj.get("id").and_then(serde_json::Value::as_u64),
        mode: obj
            .get("mode")
            .and_then(serde_json::Value::as_str)
            .unwrap_or("cruise")
            .to_owned(),
        elapsed_s: obj
            .get("elapsed_s")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(0.0),
        duration_s: obj.get("duration_s").and_then(serde_json::Value::as_f64),
        distance_m: obj
            .get("distance_m")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(0.0),
        max_distance_m: obj
            .get("max_distance_m")
            .and_then(serde_json::Value::as_f64),
        speed_mps: obj
            .get("speed_mps")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(0.0),
        escaping: obj
            .get("escaping")
            .and_then(serde_json::Value::as_bool)
            .unwrap_or(false),
        target_xy,
        last_stop_reason: obj
            .get("last_stop_reason")
            .and_then(serde_json::Value::as_str)
            .map(ToOwned::to_owned),
    })
}

fn parse_standby_status(v: &serde_json::Value) -> Option<LiveStandbyStatus> {
    let obj = v.as_object()?;
    Some(LiveStandbyStatus {
        mode: obj
            .get("mode")
            .and_then(serde_json::Value::as_str)
            .unwrap_or("active")
            .to_owned(),
        usb_vbus_off: obj
            .get("usb_vbus_off")
            .and_then(serde_json::Value::as_bool)
            .unwrap_or(false),
        usb_ports_controlled: obj
            .get("usb_ports_controlled")
            .and_then(serde_json::Value::as_u64)
            .unwrap_or(0) as usize,
        idle_standby_secs: obj
            .get("idle_standby_secs")
            .and_then(serde_json::Value::as_u64)
            .unwrap_or(0),
        idle_remaining_s: obj
            .get("idle_remaining_s")
            .and_then(serde_json::Value::as_f64),
        standby_for_s: obj.get("standby_for_s").and_then(serde_json::Value::as_f64),
        entries_total: obj
            .get("entries_total")
            .and_then(serde_json::Value::as_u64)
            .unwrap_or(0),
        last_reason: obj
            .get("last_reason")
            .and_then(serde_json::Value::as_str)
            .map(ToOwned::to_owned),
    })
}

fn parse_status_diag(v: &serde_json::Value) -> DiagMsg {
    let host_v = &v["host"];
    let esp_v = &v["esp32"];
    let host = LiveHostHealth {
        cpu_pct: host_v
            .get("cpu_usage_ratio")
            .and_then(serde_json::Value::as_f64)
            .map(|r| r * 100.0),
        cpu_freq_mhz: host_v
            .get("cpu_freq_mhz")
            .and_then(serde_json::Value::as_f64),
        cpu_governor: host_v
            .get("cpu_governor")
            .and_then(serde_json::Value::as_str)
            .map(ToOwned::to_owned),
        cpu_temp_c: host_v.get("cpu_temp_c").and_then(serde_json::Value::as_f64),
        fan_rpm: host_v["fan"].get("rpm").and_then(serde_json::Value::as_u64),
        pmic_watts: host_v["pmic_power"]
            .get("total_watts")
            .and_then(serde_json::Value::as_f64),
        bus_power_w: esp_v.get("power_w").and_then(serde_json::Value::as_f64),
        ina219_overflow: esp_v
            .get("ina219_overflow")
            .and_then(serde_json::Value::as_bool)
            .unwrap_or(false),
        esp32_fw: esp_v.get("fw").and_then(serde_json::Value::as_u64),
        esp32_missed_deadlines: esp_v
            .get("ctrl_missed_deadlines")
            .and_then(serde_json::Value::as_u64),
        stall_mask: esp_v
            .get("stall_mask")
            .and_then(serde_json::Value::as_u64)
            .map(|x| x as u8),
        stalls_total: esp_v
            .get("stalls_total")
            .and_then(serde_json::Value::as_u64)
            .map(|x| x as u32),
        recoveries_left: esp_v
            .get("recoveries_left")
            .and_then(serde_json::Value::as_u64)
            .map(|x| x as u32),
        recoveries_right: esp_v
            .get("recoveries_right")
            .and_then(serde_json::Value::as_u64)
            .map(|x| x as u32),
        healthy: None,
        checks: Vec::new(),
        warnings: Vec::new(),
        errors: Vec::new(),
    };

    let motion_v = &v["motion"];
    let motion_policy = motion_v
        .get("effectiveness_policy")
        .and_then(serde_json::Value::as_str)
        .map(ToOwned::to_owned);
    let last_stop_reason = motion_v
        .get("last_stop_reason")
        .and_then(serde_json::Value::as_str)
        .map(ToOwned::to_owned);
    let effective_forward_clearance_m = motion_v
        .get("effective_forward_clearance_m")
        .and_then(serde_json::Value::as_f64)
        .filter(|v| v.is_finite() && *v >= 0.0);
    let reflex_blocker = motion_v
        .get("reflex_blocker")
        .and_then(serde_json::Value::as_str)
        .map(ToOwned::to_owned);
    let motion_fault = motion_v
        .get("motion_fault")
        .filter(|x| !x.is_null())
        .and_then(|x| serde_json::from_value::<EffectivenessEvent>(x.clone()).ok());
    let motor_stall = motion_v
        .get("motor_stall")
        .filter(|x| !x.is_null())
        .and_then(parse_motor_stall);
    let console_v = &v["console"];
    let lift_latched = motion_v
        .get("lift_latched")
        .or_else(|| console_v.get("lift_latched"))
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false);
    let lift_hold_active = motion_v
        .get("lift_hold_active")
        .or_else(|| console_v.get("lift_hold_active"))
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false);
    let lift_event_id = motion_v
        .get("lift_event_id")
        .or_else(|| console_v.get("lift_event_id"))
        .and_then(serde_json::Value::as_u64);
    let console_connected = console_v
        .get("connected")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false);
    let console_surface = console_v
        .get("surface")
        .filter(|x| x.is_object())
        .or_else(|| motion_v.get("surface").filter(|x| x.is_object()))
        .and_then(parse_console_surface);
    let pose_uncertain = v
        .pointer("/world/pose_uncertain")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false);
    let pose_uncertain_reason = v
        .pointer("/world/pose_uncertain_reason")
        .and_then(serde_json::Value::as_str)
        .map(ToOwned::to_owned);
    let tactile_obstacles = v
        .get("world")
        .map(parse_tactile_obstacles)
        .unwrap_or_default();
    let mut recent_effectiveness = Vec::new();
    for key in ["active_effectiveness_events", "recent_effectiveness_events"] {
        if let Some(arr) = motion_v.get(key).and_then(serde_json::Value::as_array) {
            for item in arr {
                if let Ok(ev) = serde_json::from_value::<EffectivenessEvent>(item.clone()) {
                    recent_effectiveness.push(ev);
                }
            }
        }
    }
    let roam = motion_v
        .get("roam")
        .filter(|x| x.is_object())
        .and_then(parse_roam_status);
    let acoustic = v
        .get("acoustic")
        .filter(|x| x.is_object())
        .and_then(parse_acoustic_health);
    let standby = v
        .get("standby")
        .filter(|x| x.is_object())
        .and_then(parse_standby_status);
    let sensor_rig = v
        .get("sensor_rig")
        .and_then(serde_json::Value::as_str)
        .and_then(SensorRig::named);
    let camera_geom = parse_hardware_camera_geometry(&v["hardware"]["camera"]);
    let depth_mount = v
        .pointer("/hardware/front_depth/mount")
        .and_then(|m| serde_json::from_value::<tof::Mount>(m.clone()).ok())
        .filter(|m| m.is_valid());
    let rear_depth_mount = v
        .pointer("/hardware/rear_depth/enabled")
        .and_then(serde_json::Value::as_bool)
        .filter(|&on| on)
        .and_then(|_| v.pointer("/hardware/rear_depth/mount"))
        .and_then(|m| serde_json::from_value::<tof::Mount>(m.clone()).ok())
        .filter(|m| m.is_valid_rear());
    let teleop_port = v
        .get("teleop_port")
        .and_then(serde_json::Value::as_u64)
        .and_then(|p| u16::try_from(p).ok());
    let frame = parse_http_frame(v, v.get("world"));
    let mono_ms = v
        .pointer("/world/mono_ms")
        .and_then(serde_json::Value::as_u64);
    let pi_pose = v.pointer("/world/pose").and_then(parse_bounded_pose);
    let fusion = v
        .pointer("/world/fusion")
        .filter(|x| x.is_object())
        .map(|f| parse_fusion_state(f, pi_pose));

    DiagMsg::Status(Box::new(StatusDiag {
        host,
        sensor_rig,
        camera_geom,
        depth_mount,
        rear_depth_mount,
        standby,
        roam,
        teleop_port,
        acoustic,
        motion_policy,
        last_stop_reason,
        effective_forward_clearance_m,
        reflex_blocker,
        motion_fault,
        motor_stall,
        lift_latched,
        lift_hold_active,
        lift_event_id,
        pose_uncertain,
        pose_uncertain_reason,
        console_connected,
        console_surface,
        tactile_obstacles,
        recent_effectiveness,
        frame,
        mono_ms,
        pi_pose,
        fusion,
    }))
}

fn parse_http_frame(
    root: &serde_json::Value,
    world: Option<&serde_json::Value>,
) -> Option<(u64, u64)> {
    let started = root.get("started_unix_s")?.as_u64()?;
    let epoch = world
        .and_then(|w| w.get("map_epoch"))
        .or_else(|| root.get("map_epoch"))
        .and_then(serde_json::Value::as_u64)?;
    Some((started, epoch))
}

fn parse_bounded_pose(p: &serde_json::Value) -> Option<Pose> {
    let x_m = p.get("x_m")?.as_f64()?;
    let y_m = p.get("y_m")?.as_f64()?;
    let heading_deg = p.get("heading_deg")?.as_f64()?;
    (x_m.is_finite()
        && y_m.is_finite()
        && heading_deg.is_finite()
        && x_m.abs() <= 100.0
        && y_m.abs() <= 100.0
        && heading_deg.abs() <= 10_000.0)
        .then_some(Pose {
            x_m,
            y_m,
            heading_deg,
        })
}

fn parse_body_point_triples(v: Option<&serde_json::Value>, rear: bool) -> (bool, Vec<[f64; 3]>) {
    let Some(arr) = v.and_then(serde_json::Value::as_array) else {
        return (false, Vec::new());
    };
    let pts = arr
        .iter()
        .take(64)
        .filter_map(|item| {
            let pts = item.as_array()?;
            if pts.len() < 3 {
                return None;
            }
            let x = pts[0].as_f64()?;
            let y = pts[1].as_f64()?;
            let z = pts[2].as_f64()?;
            let y_ok = if rear {
                (-2.0..0.0).contains(&y)
            } else {
                y > 0.0 && y <= 2.0
            };
            // Bound to plausible ToF body coordinates so malformed payloads cannot
            // project near-horizon artifacts or distort badge distances.
            (x.is_finite()
                && y.is_finite()
                && z.is_finite()
                && x.abs() <= 1.5
                && y_ok
                && z.abs() <= 1.5)
                .then_some([x, y, z])
        })
        .collect();
    (true, pts)
}

fn nearest_body_dist(pts: &[[f64; 3]]) -> Option<f64> {
    pts.iter().map(|p| p[0].hypot(p[1])).reduce(f64::min)
}

fn parse_fusion_state(v: &serde_json::Value, obs_pi_pose: Option<Pose>) -> LiveFusionState {
    let (has_low_arr, low_points_body_m) =
        parse_body_point_triples(v.get("low_points_body_m"), false);
    let (has_drop_arr, drop_points_body_m) =
        parse_body_point_triples(v.get("drop_points_body_m"), false);
    let (has_rear_low_arr, rear_low_points_body_m) =
        parse_body_point_triples(v.get("rear_low_points_body_m"), true);
    let (has_rear_drop_arr, rear_drop_points_body_m) =
        parse_body_point_triples(v.get("rear_drop_points_body_m"), true);
    // When detailed point arrays are present, reconcile counts & nearest distances with the
    // validated points so badges can never contradict rendered markers. Fall back to scalar
    // fields for older daemons that omit the arrays.
    let live_tof_low_points = if has_low_arr {
        low_points_body_m.len()
    } else {
        v.get("live_tof_low_points")
            .and_then(serde_json::Value::as_u64)
            .unwrap_or(0) as usize
    };
    let live_tof_drop_points = if has_drop_arr {
        drop_points_body_m.len()
    } else {
        v.get("live_tof_drop_points")
            .and_then(serde_json::Value::as_u64)
            .unwrap_or(0) as usize
    };
    let nearest_tof_low_m = if has_low_arr {
        nearest_body_dist(&low_points_body_m)
    } else {
        v.get("nearest_tof_low_m")
            .and_then(serde_json::Value::as_f64)
            .filter(|d| d.is_finite() && (0.0..=5.0).contains(d))
    };
    let nearest_tof_drop_m = if has_drop_arr {
        nearest_body_dist(&drop_points_body_m)
    } else {
        v.get("nearest_tof_drop_m")
            .and_then(serde_json::Value::as_f64)
            .filter(|d| d.is_finite() && (0.0..=5.0).contains(d))
    };
    let rear_tof_low_points = if has_rear_low_arr {
        rear_low_points_body_m.len()
    } else {
        v.get("rear_tof_low_points")
            .and_then(serde_json::Value::as_u64)
            .unwrap_or(0) as usize
    };
    let rear_tof_drop_points = if has_rear_drop_arr {
        rear_drop_points_body_m.len()
    } else {
        v.get("rear_tof_drop_points")
            .and_then(serde_json::Value::as_u64)
            .unwrap_or(0) as usize
    };
    let nearest_rear_tof_low_m = if has_rear_low_arr {
        nearest_body_dist(&rear_low_points_body_m)
    } else {
        v.get("nearest_rear_tof_low_m")
            .and_then(serde_json::Value::as_f64)
            .filter(|d| d.is_finite() && (0.0..=5.0).contains(d))
    };
    let nearest_rear_tof_drop_m = if has_rear_drop_arr {
        nearest_body_dist(&rear_drop_points_body_m)
    } else {
        v.get("nearest_rear_tof_drop_m")
            .and_then(serde_json::Value::as_f64)
            .filter(|d| d.is_finite() && (0.0..=5.0).contains(d))
    };
    LiveFusionState {
        live_tof_available: v
            .get("live_tof_available")
            .and_then(serde_json::Value::as_bool)
            .unwrap_or(false),
        age_ms: v.get("live_tof_age_ms").and_then(serde_json::Value::as_u64),
        live_tof_tilt_applied: v
            .get("live_tof_tilt_applied")
            .and_then(serde_json::Value::as_bool)
            .unwrap_or(false),
        live_tof_low_points,
        live_tof_drop_points,
        nearest_tof_low_m,
        nearest_tof_drop_m,
        tracked_low_obstacles: v
            .get("tracked_low_obstacles")
            .and_then(serde_json::Value::as_u64)
            .unwrap_or(0) as usize,
        obs_pi_pose,
        obs_desktop_pose: None,
        low_points_body_m,
        drop_points_body_m,
        rear_tof_available: v
            .get("rear_tof_available")
            .and_then(serde_json::Value::as_bool)
            .unwrap_or(false),
        rear_age_ms: v.get("rear_tof_age_ms").and_then(serde_json::Value::as_u64),
        rear_tof_tilt_applied: v
            .get("rear_tof_tilt_applied")
            .and_then(serde_json::Value::as_bool)
            .unwrap_or(false),
        rear_tof_low_points,
        rear_tof_drop_points,
        nearest_rear_tof_low_m,
        nearest_rear_tof_drop_m,
        rear_low_points_body_m,
        rear_drop_points_body_m,
        received_at: Instant::now(),
    }
}

fn parse_console_surface(v: &serde_json::Value) -> Option<LiveConsoleSurface> {
    let obj = v.as_object()?;
    let surface = obj.get("surface")?.as_str()?.trim();
    if surface.is_empty() {
        return None;
    }
    let vib_rms_mg = obj
        .get("vib_rms_mg")
        .and_then(serde_json::Value::as_u64)?
        .min(u64::from(u16::MAX)) as u16;
    let vib_ema_mg = obj
        .get("vib_ema_mg")
        .and_then(serde_json::Value::as_f64)
        .filter(|x| x.is_finite() && *x >= 0.0)
        .unwrap_or_else(|| f64::from(vib_rms_mg));
    Some(LiveConsoleSurface {
        surface: surface.to_owned(),
        vib_rms_mg,
        vib_ema_mg,
        rough_streak_ms: obj
            .get("rough_streak_ms")
            .and_then(serde_json::Value::as_u64)
            .unwrap_or(0),
        rough_transitions: obj
            .get("rough_transitions")
            .and_then(serde_json::Value::as_u64)
            .unwrap_or(0),
        rough_active: obj
            .get("rough_active")
            .and_then(serde_json::Value::as_bool)
            .unwrap_or(false),
        age_ms: obj
            .get("age_ms")
            .and_then(serde_json::Value::as_u64)
            .unwrap_or(0),
        received_at: Instant::now(),
    })
}

fn parse_tactile_obstacles(v: &serde_json::Value) -> Vec<LiveTactileObstacle> {
    const MAX_TACTILE_TTL_MS: u64 = 90_000;
    let world_mono_ms = v.get("mono_ms").and_then(serde_json::Value::as_u64);
    let now = Instant::now();
    v.get("tactile_obstacles")
        .and_then(serde_json::Value::as_array)
        .map(|arr| {
            arr.iter()
                .take(64)
                .filter_map(|item| {
                    let id = item.get("id")?.as_u64()?;
                    let x_m = item.get("x_m")?.as_f64()?;
                    let y_m = item.get("y_m")?.as_f64()?;
                    let radius_m = item
                        .get("radius_m")
                        .and_then(serde_json::Value::as_f64)
                        .unwrap_or(0.08);
                    if !x_m.is_finite()
                        || !y_m.is_finite()
                        || !radius_m.is_finite()
                        || x_m.abs() > 100.0
                        || y_m.abs() > 100.0
                    {
                        return None;
                    }
                    let expires_at = match (
                        world_mono_ms,
                        item.get("expires_mono_ms")
                            .and_then(serde_json::Value::as_u64),
                    ) {
                        (Some(now_ms), Some(exp_ms)) => {
                            if exp_ms <= now_ms {
                                return None;
                            }
                            let rem_ms = exp_ms.saturating_sub(now_ms).min(MAX_TACTILE_TTL_MS);
                            Some(now + Duration::from_millis(rem_ms))
                        }
                        _ => None,
                    };
                    let dir = item
                        .get("dir")
                        .and_then(serde_json::Value::as_str)
                        .map(str::trim)
                        .filter(|s| !s.is_empty())
                        .unwrap_or("bump")
                        .to_owned();
                    let peak_mg = item
                        .get("peak_mg")
                        .and_then(serde_json::Value::as_u64)
                        .unwrap_or(0)
                        .min(u64::from(u16::MAX)) as u16;
                    Some(LiveTactileObstacle {
                        id,
                        x_m,
                        y_m,
                        radius_m: radius_m.clamp(0.03, 1.0),
                        dir,
                        peak_mg,
                        hits: item
                            .get("hits")
                            .and_then(serde_json::Value::as_u64)
                            .unwrap_or(1)
                            .min(u64::from(u32::MAX)) as u32,
                        expires_at,
                    })
                })
                .collect()
        })
        .unwrap_or_default()
}

fn parse_tracked_low_obstacles(v: &serde_json::Value) -> Vec<LiveTrackedLowObstacle> {
    v.get("tracked_low_obstacles")
        .and_then(serde_json::Value::as_array)
        .map(|arr| {
            arr.iter()
                .take(128)
                .filter_map(|item| {
                    let id = item.get("id")?.as_u64()?;
                    let x_m = item.get("x_m")?.as_f64()?;
                    let y_m = item.get("y_m")?.as_f64()?;
                    let z_m = item
                        .get("z_m")
                        .and_then(serde_json::Value::as_f64)
                        .unwrap_or(0.05);
                    let radius_m = item
                        .get("radius_m")
                        .and_then(serde_json::Value::as_f64)
                        .unwrap_or(0.09);
                    if !x_m.is_finite()
                        || !y_m.is_finite()
                        || !z_m.is_finite()
                        || !radius_m.is_finite()
                        || x_m.abs() > 100.0
                        || y_m.abs() > 100.0
                        || z_m.abs() > 2.0
                    {
                        return None;
                    }
                    Some(LiveTrackedLowObstacle {
                        id,
                        x_m,
                        y_m,
                        z_m,
                        radius_m: radius_m.clamp(0.03, 1.0),
                        state: item
                            .get("state")
                            .and_then(serde_json::Value::as_str)
                            .unwrap_or("confirmed")
                            .to_owned(),
                        hits: item
                            .get("hits")
                            .and_then(serde_json::Value::as_u64)
                            .unwrap_or(1) as u32,
                    })
                })
                .collect()
        })
        .unwrap_or_default()
}

fn parse_hardware_camera_geometry(cam: &serde_json::Value) -> Option<FpvCameraGeometry> {
    let hfov_deg = cam.get("horizontal_fov_deg")?.as_f64()?;
    let pose = cam.get("pose")?.as_object()?;
    let height_mm = pose.get("height_mm")?.as_f64()?;
    let forward_mm = pose.get("forward_mm")?.as_f64()?;
    let right_mm = pose.get("right_mm")?.as_f64()?;
    let pitch_deg = pose
        .get("pitch_deg")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(0.0);
    if !hfov_deg.is_finite()
        || !(15.0..=175.0).contains(&hfov_deg)
        || !height_mm.is_finite()
        || !(1.0..=1000.0).contains(&height_mm)
        || !forward_mm.is_finite()
        || !right_mm.is_finite()
        || !pitch_deg.is_finite()
        || pitch_deg.abs() > 90.0
    {
        return None;
    }
    Some(FpvCameraGeometry {
        height_m: height_mm * 0.001,
        forward_offset_m: forward_mm * 0.001,
        right_offset_m: right_mm * 0.001,
        hfov_deg,
        vfov_deg: cam
            .get("vertical_fov_deg")
            .and_then(serde_json::Value::as_f64)
            .filter(|v| (1.0..=175.0).contains(v)),
        yaw_deg: pose
            .get("yaw_deg")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(0.),
        roll_deg: pose
            .get("roll_deg")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(0.),
        base_pitch_deg: pitch_deg,
    })
}

fn parse_devices_diag(v: &serde_json::Value) -> DiagMsg {
    let healthy = v
        .get("healthy")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false);
    let checks = v
        .get("checks")
        .and_then(serde_json::Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(|item| {
                    Some(LiveSubsystemCheck {
                        subsystem: item.get("subsystem")?.as_str()?.to_owned(),
                        status: item
                            .get("status")
                            .and_then(serde_json::Value::as_str)
                            .unwrap_or("unknown")
                            .to_owned(),
                        summary: item
                            .get("summary")
                            .and_then(serde_json::Value::as_str)
                            .unwrap_or("")
                            .to_owned(),
                    })
                })
                .collect()
        })
        .unwrap_or_default();
    let str_vec = |key: &str| -> Vec<String> {
        v.get(key)
            .and_then(serde_json::Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(serde_json::Value::as_str)
                    .map(ToOwned::to_owned)
                    .collect()
            })
            .unwrap_or_default()
    };
    let acoustic = v
        .get("acoustic")
        .filter(|x| x.is_object())
        .and_then(parse_acoustic_health);
    DiagMsg::Devices {
        healthy,
        checks,
        warnings: str_vec("warnings"),
        errors: str_vec("errors"),
        acoustic,
    }
}

fn parse_terrain_kind(s: &str) -> TerrainCellKind {
    match s {
        "floor" => TerrainCellKind::Floor,
        "low" => TerrainCellKind::Low,
        "raised" => TerrainCellKind::Raised,
        "drop" => TerrainCellKind::Drop,
        _ => TerrainCellKind::None,
    }
}

pub fn parse_terrain_response(v: &serde_json::Value) -> LiveTerrainState {
    let mut raw_mm = [[0u16; 8]; 8];
    if let Some(rows) = v["depth"]["raw_mm"].as_array() {
        for (r, row) in rows.iter().take(8).enumerate() {
            if let Some(cols) = row.as_array() {
                for (c, val) in cols.iter().take(8).enumerate() {
                    if let Some(mm) = val.as_u64() {
                        raw_mm[r][c] = mm.min(u64::from(u16::MAX)) as u16;
                    }
                }
            }
        }
    }
    let mut cell_kinds = [[TerrainCellKind::None; 8]; 8];
    let local_samples = v["observation"]["local_map"]["samples"]
        .as_array()
        .or_else(|| v["observation"]["estimate"]["local_map"]["samples"].as_array());
    if let Some(samples) = local_samples {
        for item in samples {
            if let (Some(r), Some(c), Some(k)) = (
                item.get("row").and_then(serde_json::Value::as_u64),
                item.get("col").and_then(serde_json::Value::as_u64),
                item.get("kind").and_then(serde_json::Value::as_str),
            ) && (r as usize) < 8
                && (c as usize) < 8
            {
                cell_kinds[r as usize][c as usize] = parse_terrain_kind(k);
            }
        }
    }
    let mount = v
        .pointer("/depth/mount")
        .and_then(|m| serde_json::from_value::<tof::Mount>(m.clone()).ok())
        .filter(|m| m.is_valid());
    if let Some(ev) = v["observation"]["estimate"]["evidence"].as_array() {
        for item in ev {
            if let (Some(r), Some(c), Some(k)) = (
                item.get("row").and_then(serde_json::Value::as_u64),
                item.get("col").and_then(serde_json::Value::as_u64),
                item.get("kind").and_then(serde_json::Value::as_str),
            ) && (r as usize) < 8
                && (c as usize) < 8
            {
                let parsed = parse_terrain_kind(k);
                if parsed != TerrainCellKind::None {
                    cell_kinds[r as usize][c as usize] = parsed;
                }
            }
        }
    }
    let summary = &v["summary"];
    let stamp = &v["stamp"];
    LiveTerrainState {
        available: true,
        seq: stamp.get("seq").and_then(serde_json::Value::as_u64),
        valid: stamp
            .get("valid")
            .and_then(serde_json::Value::as_bool)
            .unwrap_or(false),
        state: summary
            .get("state")
            .and_then(serde_json::Value::as_str)
            .unwrap_or("unavailable")
            .to_owned(),
        finding: summary
            .get("finding")
            .and_then(serde_json::Value::as_str)
            .map(ToOwned::to_owned),
        reason: summary
            .get("reason")
            .and_then(serde_json::Value::as_str)
            .map(ToOwned::to_owned),
        age_ms: summary.get("age_ms").and_then(serde_json::Value::as_u64),
        supported: summary
            .get("supported")
            .and_then(serde_json::Value::as_u64)
            .map(|n| n as usize),
        low: summary
            .get("low")
            .and_then(serde_json::Value::as_u64)
            .map(|n| n as usize),
        raised: summary
            .get("raised")
            .and_then(serde_json::Value::as_u64)
            .map(|n| n as usize),
        nearest_low_mm: summary
            .get("nearest_low_mm")
            .and_then(serde_json::Value::as_f64),
        lidar_sweeps: summary
            .get("lidar_sweeps")
            .and_then(serde_json::Value::as_u64)
            .map(|n| n as usize),
        delta_mm: summary.get("delta_mm").and_then(serde_json::Value::as_f64),
        pitch_deg: summary["tilt"]
            .get("pitch_deg")
            .and_then(serde_json::Value::as_f64),
        roll_deg: summary["tilt"]
            .get("roll_deg")
            .and_then(serde_json::Value::as_f64),
        tilt_error: summary
            .get("tilt_error")
            .and_then(serde_json::Value::as_str)
            .map(ToOwned::to_owned),
        raw_mm,
        cell_kinds,
        mount,
        received_at: Instant::now(),
    }
}

pub fn parse_rear_terrain_response(v: &serde_json::Value) -> LiveRearTerrainState {
    let available = v
        .get("available")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false);
    let mut raw_mm = [[0u16; 8]; 8];
    if let Some(rows) = v["depth"]["raw_mm"].as_array() {
        for (r, row) in rows.iter().take(8).enumerate() {
            if let Some(cols) = row.as_array() {
                for (c, val) in cols.iter().take(8).enumerate() {
                    if let Some(mm) = val.as_u64() {
                        raw_mm[r][c] = mm.min(u64::from(u16::MAX)) as u16;
                    }
                }
            }
        }
    }
    let mut cell_kinds = [[TerrainCellKind::None; 8]; 8];
    if let Some(rows) = v["cell_kinds"].as_array() {
        for (r, row) in rows.iter().take(8).enumerate() {
            if let Some(cols) = row.as_array() {
                for (c, val) in cols.iter().take(8).enumerate() {
                    if let Some(s) = val.as_str() {
                        cell_kinds[r][c] = parse_terrain_kind(s);
                    }
                }
            }
        }
    }
    let mount = v
        .pointer("/depth/mount")
        .and_then(|m| serde_json::from_value::<tof::Mount>(m.clone()).ok())
        .filter(|m| m.is_valid_rear());
    let live = &v["live_hazard"];
    let stamp = &v["stamp"];
    LiveRearTerrainState {
        available,
        seq: stamp.get("seq").and_then(serde_json::Value::as_u64),
        valid: stamp
            .get("valid")
            .and_then(serde_json::Value::as_bool)
            .unwrap_or(false),
        age_ms: v
            .get("age_ms")
            .or_else(|| live.get("age_ms"))
            .and_then(serde_json::Value::as_u64),
        tilt_applied: live
            .get("tilt_applied")
            .and_then(serde_json::Value::as_bool)
            .unwrap_or(false),
        low_points: live
            .get("low_points")
            .and_then(serde_json::Value::as_u64)
            .unwrap_or(0) as usize,
        drop_points: live
            .get("drop_points")
            .and_then(serde_json::Value::as_u64)
            .unwrap_or(0) as usize,
        nearest_low_m: live
            .get("nearest_low_m")
            .and_then(serde_json::Value::as_f64)
            .filter(|d| d.is_finite() && (0.0..=5.0).contains(d)),
        nearest_drop_m: live
            .get("nearest_drop_m")
            .and_then(serde_json::Value::as_f64)
            .filter(|d| d.is_finite() && (0.0..=5.0).contains(d)),
        raw_mm,
        cell_kinds,
        mount,
        reason: v
            .get("reason")
            .and_then(serde_json::Value::as_str)
            .map(ToOwned::to_owned),
        received_at: Instant::now(),
    }
}

fn stage2_http_get_bytes(addr: &str, path: &str) -> Result<(u16, Option<u64>, Vec<u8>), String> {
    let sock = addr
        .to_socket_addrs()
        .ok()
        .and_then(|mut it| it.next())
        .ok_or_else(|| format!("cannot resolve {addr}"))?;
    let mut stream =
        TcpStream::connect_timeout(&sock, Duration::from_millis(500)).map_err(|e| e.to_string())?;
    let _ = stream.set_read_timeout(Some(Duration::from_secs(4)));
    let _ = stream.set_write_timeout(Some(Duration::from_millis(500)));
    let req = format!("GET {path} HTTP/1.1\r\nHost: {addr}\r\nConnection: close\r\n\r\n");
    stream
        .write_all(req.as_bytes())
        .map_err(|e| e.to_string())?;
    let _ = stream.flush();
    let mut raw = Vec::with_capacity(32 * 1024);
    stream.read_to_end(&mut raw).map_err(|e| e.to_string())?;
    let hdr_end = raw
        .windows(4)
        .position(|w| w == b"\r\n\r\n")
        .ok_or_else(|| "malformed HTTP response".to_owned())?;
    let header_str = String::from_utf8_lossy(&raw[..hdr_end]);
    let status_code = header_str
        .lines()
        .next()
        .and_then(|l| l.split_whitespace().nth(1))
        .and_then(|c| c.parse::<u16>().ok())
        .ok_or_else(|| "missing HTTP status code".to_owned())?;
    let mut frame_seq = None;
    for line in header_str.lines().skip(1) {
        if let Some((k, v)) = line.split_once(':')
            && k.trim().eq_ignore_ascii_case("x-frame-seq")
            && let Ok(parsed) = v.trim().parse::<u64>()
        {
            frame_seq = Some(parsed);
        }
    }
    Ok((status_code, frame_seq, raw[hdr_end + 4..].to_vec()))
}

/// Maximum wall-clock age of incoming telemetry/LiDAR frames before Desktop refuses to renew
/// a host-side smooth glide `/drive` lease (prevents driving on a frozen incoming stream).
const GLIDE_MAX_TELEMETRY_STALE: Duration = Duration::from_millis(250);
const GLIDE_MAX_SCAN_STALE: Duration = Duration::from_millis(450);
/// Target live camera preview cadence (2 Hz keeps Rover CPU, Wi-Fi, and desktop UI calm).
const LIVE_CAMERA_PERIOD: Duration = Duration::from_millis(500);
/// Minimum interval between automatic stationary SLAM scan-match/fusion passes once seeded.
const IDLE_STATIONARY_FUSE_INTERVAL: Duration = Duration::from_secs(1);
/// Full-rate stationary scans fused after startup, motion, or pose changes before throttling.
const STATIONARY_SEED_SCANS: u32 = 5;
/// When more than this many scans queued while the window was paused, fuse only the newest scan.
const SCAN_BACKLOG_COALESCE_THRESHOLD: usize = 2;
/// Background polling cadence for Pi-side pinned landmarks and virtual low-obstacle rings.
const LIVE_LANDMARKS_POLL_INTERVAL: Duration = Duration::from_secs(2);

struct ActiveGlide {
    follower: ArcFollower,
    label: String,
    explore_remaining: usize,
    policy: ExplorePolicy,
    started_at: Instant,
    last_drive_sent: Option<Instant>,
    cooldown_until: Option<Instant>,
}

/// Gate deciding whether a supervised multi-step `Auto-Step` tour may safely queue another move.
/// Requires nominal completion (`target_reached`), verified stationary rest, a post-step scan,
/// and (whenever a prior map exists) an accepted scan-to-map pose alignment.
pub fn can_continue_auto_step(
    stop_reason: &str,
    settled_at_rest: bool,
    has_post_scan: bool,
    align_required: bool,
    align_accepted: bool,
) -> Result<(), &'static str> {
    if stop_reason != "target_reached" {
        return Err("step did not reach target");
    }
    if !settled_at_rest {
        return Err("wheels did not settle at rest");
    }
    if !has_post_scan {
        return Err("missing post-step LiDAR scan");
    }
    if align_required && !align_accepted {
        return Err("scan alignment rejected");
    }
    Ok(())
}

/// Transform a chassis body-frame `(right_m, forward_m)` point into world coordinates using `pose`.
pub(crate) fn pose_body_to_world(pose: Pose, right_m: f64, forward_m: f64) -> (f64, f64) {
    let (sin_h, cos_h) = pose.heading_deg.to_radians().sin_cos();
    (
        pose.x_m + forward_m * sin_h + right_m * cos_h,
        pose.y_m + forward_m * cos_h - right_m * sin_h,
    )
}

/// Horizontal body-frame `(right_m, forward_m)` corridor polygon for a live front or rear ToF
/// low-obstacle observer, derived from calibrated `Mount::ray()` azimuths (plus half-zone
/// outer edges) clipped to the observer's along-axis (`<= 0.55 m` from window) and lateral
/// (`|x| <= 0.35 m`) gate.
pub fn tof_corridor_body_polygon(dmount: tof::Mount, scanner_forward_m: f64) -> Vec<(f64, f64)> {
    const MAX_REACH_FROM_WIN_M: f64 = 0.55;
    const HALF_WIDTH_M: f64 = 0.35;
    let facing = if dmount.is_rear_facing() { -1.0 } else { 1.0 };
    let win_fwd = scanner_forward_m + dmount.forward_mm * 0.001;
    let mut min_az = f64::INFINITY;
    let mut max_az = f64::NEG_INFINITY;
    for row in 0..8 {
        for col in [0usize, 7usize] {
            let ray = dmount.ray(col, row);
            let along = ray[1] * facing;
            if along > 1e-6 {
                let az = ray[0].atan2(along).to_degrees();
                min_az = min_az.min(az);
                max_az = max_az.max(az);
            }
        }
    }
    if !min_az.is_finite() || !max_az.is_finite() {
        return Vec::new();
    }
    // Expand by half a sensor zone width so outer-column centers lie strictly inside.
    let half_zone = tof::ZONE_DEG * 0.5;
    let left_deg = (min_az - half_zone).max(-75.0);
    let right_deg = (max_az + half_zone).min(75.0);
    let mut poly = Vec::with_capacity(11);
    poly.push((0.0, win_fwd));
    for i in 0..=8 {
        let a_deg = left_deg + (right_deg - left_deg) * (i as f64 / 8.0);
        let (sa, ca) = a_deg.to_radians().sin_cos();
        let t_fwd = MAX_REACH_FROM_WIN_M / ca.max(1e-6);
        let t_lat = if sa.abs() > 1e-6 {
            HALF_WIDTH_M / sa.abs()
        } else {
            f64::INFINITY
        };
        let t = t_fwd.min(t_lat);
        poly.push((t * sa, win_fwd + facing * t * ca));
    }
    poly
}

/// Convert a frontier candidate viewpoint into a single bounded supervised step
/// (`pivot:±DEG` in `5..=90°` or `forward:DIST` in `0.05..=0.20 m`).
pub fn next_step_spec_for_candidate(pose: Pose, cand: &CandidateView) -> Option<String> {
    let goal_dist = (cand.pose.x_m - pose.x_m).hypot(cand.pose.y_m - pose.y_m);
    if goal_dist <= 0.10 {
        let yaw_err = bearing_deg(cand.pose.heading_deg, pose.heading_deg);
        if yaw_err.abs() < 5.0 {
            return None;
        }
        return Some(format!("pivot:{:.0}", yaw_err.clamp(-90.0, 90.0)));
    }
    let wp = cand
        .path
        .iter()
        .copied()
        .find(|&(wx, wy)| (wx - pose.x_m).hypot(wy - pose.y_m) >= 0.12)
        .unwrap_or((cand.pose.x_m, cand.pose.y_m));
    let dx = wp.0 - pose.x_m;
    let dy = wp.1 - pose.y_m;
    let dist = dx.hypot(dy);
    let target_heading = dx.atan2(dy).to_degrees();
    let yaw_err = bearing_deg(target_heading, pose.heading_deg);
    if yaw_err.abs() >= 15.0 {
        Some(format!("pivot:{:.0}", yaw_err.clamp(-90.0, 90.0)))
    } else {
        Some(format!("forward:{:.2}", dist.clamp(0.05, 0.20)))
    }
}

struct ActiveWorker {
    stop: Arc<AtomicBool>,
    rx: Receiver<WorkerMsg>,
    child_stdin_kill: Option<Arc<std::sync::Mutex<Option<Child>>>>,
    _handle: JoinHandle<()>,
}

impl Drop for ActiveWorker {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(lock) = &self.child_stdin_kill
            && let Ok(mut guard) = lock.lock()
            && let Some(mut child) = guard.take()
        {
            // Dropping stdin signals remote `moused --stdio` to resume rasprover.service cleanly.
            drop(child.stdin.take());
            thread::sleep(Duration::from_millis(40));
            let _ = child.kill();
            let _ = child.wait();
        }
    }
}

// A new stream can restart both counters (notably after a one-shot SSH step).
// Rebase once per hello. Never repair a reversal mid-connection.
#[derive(Default)]
struct StreamClock {
    ms_offset: Option<u64>,
    seq_offset: Option<u64>,
}

impl StreamClock {
    fn time(&mut self, raw: u64, previous: u64) -> u64 {
        let offset = self.ms_offset.get_or_insert_with(|| {
            if raw < previous {
                // Leave a discontinuity outside the tracker's integration window.
                previous.saturating_add(1000).saturating_sub(raw)
            } else {
                0
            }
        });
        raw.saturating_add(*offset)
    }

    fn sequence(&mut self, raw: u64, previous: u64) -> u64 {
        let offset = self.seq_offset.get_or_insert_with(|| {
            if previous == 0 {
                0
            } else {
                previous.saturating_add(1).saturating_sub(raw)
            }
        });
        raw.saturating_add(*offset)
    }
}

enum ScanMode {
    Match { integrate: bool },
    Known { pose: Pose, integrate: bool },
}

type PendingResetHazards = (
    Vec<LiveTrackedLowObstacle>,
    Vec<LiveTactileObstacle>,
    Option<LiveFusionState>,
);

pub struct LiveRoverState {
    pub target: String,
    pub status: LiveStatus,
    perception: Run,
    sensor_rig: SensorRig,
    camera_geom_override: Option<FpvCameraGeometry>,
    depth_mount_override: Option<tof::Mount>,
    rear_depth_mount_override: Option<tof::Mount>,
    pi_frame: Option<(u64, u64)>,
    stream_clock: StreamClock,
    pub integrate_map: bool,
    pub frontiers: Vec<(usize, usize)>,
    pub trail: Vec<Pose>,
    pub series: Vec<StepMetrics>,
    pub scans_received: u64,
    pub crc_errors: u64,
    pub telemetry: Option<LiveTelemetry>,
    pub power: Option<LivePowerStatus>,
    pub saved_notice: Option<String>,
    pub step_armed: bool,
    pub allow_reverse_drive: bool,
    pub live_slam_enabled: bool,
    pub click_to_go_enabled: bool,
    pub click_waypoint_world: Option<(f64, f64)>,
    pub camera_enabled: bool,
    pub camera_target_fps: u32,
    pub camera_latest: Option<LiveCameraFrame>,
    pub camera_frame_gen: u64,
    pub camera_fps: f32,
    pub camera_error: Option<String>,
    pub acoustic: LiveAcousticState,
    pub terrain: Option<LiveTerrainState>,
    pub rear_terrain: Option<LiveRearTerrainState>,
    pub oled_display: Option<LiveOledDisplay>,
    pub console_display: Option<LiveConsoleDisplay>,
    pub standby: Option<LiveStandbyStatus>,
    pub roam: Option<LiveRoamStatus>,
    pub roam_mode: RoamMode,
    pub roam_duration_s: u32,
    pub teleop_status: LiveTeleopStatus,
    pub host_health: Option<LiveHostHealth>,
    pub motion_diag: LiveMotionDiagnostics,
    pub last_lidar_clearance: Option<LidarClearance>,
    pub pi_pose: Option<Pose>,
    last_pi_pose_mono_ms: Option<u64>,
    pub landmarks: Vec<LiveLandmark>,
    pub fusion: Option<LiveFusionState>,
    pub tracked_low_obstacles: Vec<LiveTrackedLowObstacle>,
    pub tactile_obstacles: Vec<LiveTactileObstacle>,
    pub auto_step_budget: usize,
    /// True once connected `moused` responds to `GET /motion` with `motion_enabled: true`.
    pub stage2_motion_enabled: bool,
    /// Timestamp of the latest successful HTTP API reply from the current Pi connection.
    last_http_ok_at: Option<Instant>,
    /// Throttles background `/motion` re-probing when HTTP comes online after a missed initial probe.
    last_probe_retry_at: Option<Instant>,
    /// Monotonic connection generation for scoping destructive UI button identities.
    connection_seq: u64,
    /// Suspended hazard overlays during an in-flight map reset, restored on HTTP failure.
    pending_reset_backup: Option<PendingResetHazards>,
    pub gimbal_pan_deg: f32,
    pub gimbal_tilt_deg: f32,
    /// Full step JSON reports captured during live supervised steps (for Motion Lab).
    pub captured_step_reports: Vec<(String, String)>,
    active_glide: Option<ActiveGlide>,
    camera_worker: Option<CameraWorker>,
    diagnostics_worker: Option<DiagnosticsWorker>,
    displays_worker: Option<DisplaysWorker>,
    console_cmd_worker: Option<ConsoleCmdWorker>,
    terrain_poll_enabled: bool,
    terrain_fast_poll: bool,
    displays_poll_enabled: bool,
    last_cam_frame_at: Option<Instant>,
    auto_steps_remaining: usize,
    auto_step_policy: ExplorePolicy,
    auto_step_cooldown_until: Option<Instant>,
    extent_m: f64,
    cell_m: f64,
    stream_source: String,
    recording_active: bool,
    recording_started_at: Option<Instant>,
    recording_frozen_elapsed_s: f64,
    recording_scans: u64,
    recording_telemetry: u64,
    recording_banner: Option<(bool, String)>,
    session_events: Vec<SessionEvent>,
    last_stream_mono_ms: u64,
    last_tel_received_at: Option<Instant>,
    last_scan_received_at: Option<Instant>,
    last_stationary_fuse_at: Option<Instant>,
    last_stationary_pose: Pose,
    stationary_scans_fused: u32,
    last_landmarks_poll: Option<Instant>,
    last_recorded_pose: Pose,
    last_recorded_integrate: bool,
    last_recorded_mount: Option<Mount>,
    pending_pose_label: Option<String>,
    worker: Option<ActiveWorker>,
    stage2_client: Option<Stage2Client>,
    teleop_udp: Option<TeleopUdpClient>,
    stage2_http_override: Option<String>,
    stage2_active_step: Option<(u64, String)>,
    pre_step_integrate_map: Option<bool>,
    map_reset_pending: bool,
    map_reset_min_frame: Option<(u64, u64)>,
    live_drive_active: bool,
    last_drive_sent: Option<Instant>,
    last_drive_cmd: (f64, f64),
}

/// Transport-level dispatch outcome from [`LiveRoverState::emergency_stop_with_dispatch`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct EmergencyStopDispatch {
    pub stage2_http_queued: bool,
    pub teleop_udp_queued: bool,
}

impl EmergencyStopDispatch {
    pub fn any_queued(self) -> bool {
        self.stage2_http_queued || self.teleop_udp_queued
    }
}

impl LiveRoverState {
    pub fn new(extent_m: f64, cell_m: f64, initial_target: Option<String>) -> Self {
        let cell_m = cell_m.max(0.01);
        Self {
            target: initial_target.unwrap_or_else(|| "127.0.0.1:7420".to_owned()),
            status: LiveStatus::Disconnected,
            sensor_rig: SensorRig::Original,
            camera_geom_override: None,
            depth_mount_override: None,
            rear_depth_mount_override: None,
            pi_frame: None,
            stream_clock: StreamClock::default(),
            perception: Run::open(
                Source::Live,
                Config {
                    half_extent_m: extent_m,
                    cell_m,
                    ..Config::default()
                },
            )
            .expect("validated desktop map dimensions"),
            integrate_map: true,
            frontiers: Vec::new(),
            trail: vec![Pose::default()],
            series: Vec::new(),
            scans_received: 0,
            crc_errors: 0,
            telemetry: None,
            power: None,
            saved_notice: None,
            step_armed: false,
            allow_reverse_drive: false,
            live_slam_enabled: false,
            click_to_go_enabled: false,
            click_waypoint_world: None,
            camera_enabled: true,
            camera_target_fps: 5,
            camera_latest: None,
            camera_frame_gen: 0,
            camera_fps: 0.0,
            camera_error: None,
            acoustic: LiveAcousticState::default(),
            terrain: None,
            rear_terrain: None,
            standby: None,
            roam: None,
            roam_mode: RoamMode::Cruise,
            roam_duration_s: 30,
            teleop_status: LiveTeleopStatus::default(),
            host_health: None,
            motion_diag: LiveMotionDiagnostics::default(),
            last_lidar_clearance: None,
            pi_pose: None,
            last_pi_pose_mono_ms: None,
            landmarks: Vec::new(),
            fusion: None,
            tracked_low_obstacles: Vec::new(),
            tactile_obstacles: Vec::new(),
            auto_step_budget: 5,
            stage2_motion_enabled: false,
            last_http_ok_at: None,
            last_probe_retry_at: None,
            connection_seq: 0,
            pending_reset_backup: None,
            gimbal_pan_deg: 0.0,
            gimbal_tilt_deg: 0.0,
            captured_step_reports: Vec::new(),
            active_glide: None,
            camera_worker: None,
            diagnostics_worker: None,
            displays_worker: None,
            console_cmd_worker: None,
            terrain_poll_enabled: true,
            terrain_fast_poll: false,
            displays_poll_enabled: true,
            oled_display: None,
            console_display: None,
            last_cam_frame_at: None,
            auto_steps_remaining: 0,
            auto_step_policy: ExplorePolicy::Geometry,
            auto_step_cooldown_until: None,
            extent_m,
            cell_m,
            stream_source: "live".to_owned(),
            recording_active: false,
            recording_started_at: None,
            recording_frozen_elapsed_s: 0.0,
            recording_scans: 0,
            recording_telemetry: 0,
            recording_banner: None,
            session_events: Vec::new(),
            last_stream_mono_ms: 0,
            last_tel_received_at: None,
            last_scan_received_at: None,
            last_stationary_fuse_at: None,
            last_stationary_pose: Pose::default(),
            stationary_scans_fused: 0,
            last_landmarks_poll: None,
            last_recorded_pose: Pose::default(),
            last_recorded_integrate: true,
            last_recorded_mount: None,
            pending_pose_label: None,
            worker: None,
            stage2_client: None,
            teleop_udp: None,
            stage2_http_override: None,
            stage2_active_step: None,
            pre_step_integrate_map: None,
            map_reset_pending: false,
            map_reset_min_frame: None,
            live_drive_active: false,
            last_drive_sent: None,
            last_drive_cmd: (0.0, 0.0),
        }
    }

    pub fn set_http_control_addr_override(&mut self, addr: Option<String>) {
        self.stage2_http_override = addr;
    }

    pub fn stage2_http_addr(&self) -> Option<&str> {
        self.stage2_client.as_ref().map(|c| c.http_addr.as_str())
    }

    pub fn stage2_http_online(&self) -> bool {
        self.stage2_client.is_some()
            && self
                .last_http_ok_at
                .is_some_and(|t| t.elapsed() <= LIVE_HTTP_ONLINE_TTL)
    }

    pub fn connection_seq(&self) -> u64 {
        self.connection_seq
    }

    pub fn is_map_reset_pending(&self) -> bool {
        self.map_reset_pending
    }

    /// True while either a lift interlock or an in-flight server map reset forbids arming/motion.
    pub fn is_motion_locked(&self) -> bool {
        self.is_lift_locked() || self.map_reset_pending
    }

    fn note_http_ok(&mut self) {
        self.last_http_ok_at = Some(Instant::now());
        if !self.stage2_motion_enabled
            && self
                .last_probe_retry_at
                .is_none_or(|t| t.elapsed() >= LIVE_STAGE2_REPROBE_INTERVAL)
            && let Some(client) = &self.stage2_client
        {
            self.last_probe_retry_at = Some(Instant::now());
            let _ = client.tx.send(Stage2Cmd::Probe);
        }
    }

    pub fn is_ssh_target(&self) -> bool {
        self.target
            .trim()
            .strip_prefix("ssh://")
            .is_some_and(|h| !h.is_empty() && !h.starts_with('-'))
    }

    pub fn can_control_motion(&self) -> bool {
        self.stage2_motion_enabled && self.stage2_client.is_some()
    }

    /// True while either a mid-motion lift latch or an idle lift ground-rest hold blocks wheel motion.
    pub fn is_lift_locked(&self) -> bool {
        self.motion_diag.lift_latched || self.motion_diag.lift_hold_active
    }

    /// The rear endpoint also streams during motion. Check measured
    /// wheel speeds and gyro independently of who controls the rover.
    pub(crate) fn parked_for_depth(&self) -> bool {
        matches!(self.status, LiveStatus::Streaming(_))
            && !self.is_actively_moving()
            && !self.is_auto_stepping()
            && !self.is_lift_locked()
            && self
                .last_tel_received_at
                .is_some_and(|t| t.elapsed() <= GLIDE_MAX_TELEMETRY_STALE)
            && self.telemetry.as_ref().is_some_and(|t| {
                t.l_mps == 0.
                    && t.r_mps == 0.
                    && (t.gz_raw as f64 / mouse_sim::tracking::GYRO_Z_LSB_PER_CW_DPS).abs() <= 3.
            })
    }

    pub fn prune_expired_tactile_obstacles(&mut self) {
        let now = Instant::now();
        self.tactile_obstacles.retain(|o| !o.is_expired(now));
    }

    pub fn is_stepping(&self) -> bool {
        self.stage2_active_step.is_some()
    }

    pub fn is_auto_stepping(&self) -> bool {
        self.auto_steps_remaining > 0
    }

    pub fn is_live_driving(&self) -> bool {
        self.live_drive_active
    }

    pub fn is_gliding(&self) -> bool {
        self.active_glide.is_some()
    }

    pub fn is_roaming(&self) -> bool {
        self.roam.as_ref().is_some_and(|r| r.active)
    }

    pub fn active_roam_label(&self) -> Option<String> {
        let r = self.roam.as_ref().filter(|r| r.active)?;
        let esc = if r.escaping { " · esc" } else { "" };
        if let Some(dur) = r.duration_s {
            Some(format!(
                "Roam {}{esc} · {:.0}/{:.0}s · {:.2}m",
                r.mode, r.elapsed_s, dur, r.distance_m
            ))
        } else {
            Some(format!(
                "Roam {}{esc} · {:.0}s · {:.2}m",
                r.mode, r.elapsed_s, r.distance_m
            ))
        }
    }

    pub fn start_roam(&mut self, mode: RoamMode, duration_s: f64) -> Result<(), String> {
        if !self.stage2_motion_enabled {
            return Err("Drive Around requires Stage 2 moused (--enable-motion)".into());
        }
        if self.is_motion_locked() {
            self.step_armed = false;
            return Err("motion locked while lift interlock or map reset is active".into());
        }
        if !self.step_armed {
            return Err("arm motion controls before starting Drive Around".into());
        }
        if self.is_stepping() || self.is_auto_stepping() || self.is_gliding() || self.is_roaming() {
            return Err("motion is already active".into());
        }
        let client = self
            .stage2_client
            .as_ref()
            .ok_or_else(|| "motion client unavailable".to_owned())?;
        let mode_str = match mode {
            RoamMode::Cruise => "cruise",
            RoamMode::Explore => "explore",
        };
        let duration_s = duration_s.clamp(3.0, 180.0);
        let speed_mps = 0.16;
        let _ = client.tx.send(Stage2Cmd::StartRoam {
            mode: mode_str,
            duration_s,
            speed_mps,
            motion_gen: client.motion_gen.load(Ordering::Acquire),
        });
        self.stop_manual_drive();
        self.live_slam_enabled = true;
        self.integrate_map = true;
        self.roam = Some(LiveRoamStatus {
            active: true,
            id: None,
            mode: mode_str.to_owned(),
            elapsed_s: 0.0,
            duration_s: Some(duration_s),
            distance_m: 0.0,
            max_distance_m: None,
            speed_mps,
            escaping: false,
            target_xy: None,
            last_stop_reason: None,
        });
        self.saved_notice = Some(format!(
            "Starting onboard Drive Around ({mode_str} · {duration_s:.0}s)..."
        ));
        Ok(())
    }

    pub fn active_glide_label(&self) -> Option<&str> {
        self.active_glide.as_ref().map(|g| g.label.as_str())
    }

    pub fn active_glide_path(&self) -> Option<&[(f64, f64)]> {
        self.active_glide.as_ref().map(|g| g.follower.path())
    }

    pub fn yaw_rate_dps(&self) -> f64 {
        self.perception.point().yaw_rate_dps()
    }

    pub fn auto_steps_remaining(&self) -> usize {
        self.auto_steps_remaining
    }

    pub fn active_step_label(&self) -> Option<&str> {
        self.stage2_active_step.as_ref().map(|(_, s)| s.as_str())
    }

    /// Global immediate STOP: halts Stage 2 motion (`POST /stop`), cancels any Auto-Step tour,
    /// smooth glide, or live WASD driving, and disarms local motion controls.
    pub fn emergency_stop(&mut self) {
        let _ = self.emergency_stop_with_dispatch();
    }

    /// Like [`Self::emergency_stop`], returning which live rover motion transports
    /// had a STOP command queued (note: queued locally, not yet acknowledged by the Pi).
    pub fn emergency_stop_with_dispatch(&mut self) -> EmergencyStopDispatch {
        self.step_armed = false;
        self.live_drive_active = false;
        self.last_drive_cmd = (0.0, 0.0);
        self.last_drive_sent = None;
        let had_glide = self.active_glide.take().is_some();
        let had_roam = self.roam.as_ref().is_some_and(|r| r.active);
        if let Some(r) = &mut self.roam {
            r.active = false;
            r.escaping = false;
            r.target_xy = None;
        }
        let teleop_udp_queued = self
            .teleop_udp
            .as_ref()
            .is_some_and(|udp| udp.tx.send(TeleopClientCmd::Stop).is_ok());
        let stage2_http_queued = self
            .stage2_client
            .as_ref()
            .is_some_and(|client| client.tx.send(Stage2Cmd::Stop).is_ok());
        let had_stage2_step = self.stage2_active_step.is_some();
        self.cancel_auto_steps();
        if had_glide || had_roam || had_stage2_step || self.stage2_motion_enabled {
            self.saved_notice = Some("STOP sent to Mouse".into());
        }
        EmergencyStopDispatch {
            stage2_http_queued,
            teleop_udp_queued,
        }
    }

    /// Smoothly glide along a candidate's planned path using Stage 2 `POST /drive` curved arcs
    /// with continuous 20 Hz odometry + 10 Hz scan-to-map localization and Pi-local Reflex.
    pub fn start_glide_to_candidate(&mut self, cand: &CandidateView) -> Result<(), String> {
        if !self.stage2_motion_enabled {
            return Err("smooth glide requires Stage 2 moused (--enable-motion)".into());
        }
        if self.is_motion_locked() {
            self.step_armed = false;
            return Err("motion locked while lift interlock or map reset is active".into());
        }
        if !self.step_armed {
            return Err("arm motion controls before starting smooth glide".into());
        }
        if self.is_stepping() || self.is_auto_stepping() || self.is_gliding() || self.is_roaming() {
            return Err("motion is already active".into());
        }
        if cand.path.is_empty() {
            return Err("candidate has no planned path".into());
        }
        self.stop_manual_drive();
        self.live_slam_enabled = true;
        self.integrate_map = true;
        let label = format!("Glide -> {}", cand.id);
        self.saved_notice = Some(format!(
            "{label} ({:.2} m path, continuous arcs)...",
            cand.travel_m
        ));
        self.active_glide = Some(ActiveGlide {
            follower: ArcFollower::new(cand.path.clone(), Some(cand.pose.heading_deg)),
            label,
            explore_remaining: 1,
            policy: ExplorePolicy::Geometry,
            started_at: Instant::now(),
            last_drive_sent: None,
            cooldown_until: None,
        });
        Ok(())
    }

    /// Smooth continuous exploration: glides seamlessly through up to `count` consecutive
    /// frontier viewpoints using curved arcs while updating the occupancy map live.
    pub fn start_smooth_explore(
        &mut self,
        count: usize,
        policy: ExplorePolicy,
        mount: &Mount,
    ) -> Result<String, String> {
        if !self.stage2_motion_enabled {
            return Err("smooth explore requires Stage 2 moused (--enable-motion)".into());
        }
        if self.is_motion_locked() {
            self.step_armed = false;
            return Err("motion locked while lift interlock or map reset is active".into());
        }
        if !self.step_armed {
            return Err("arm motion controls before starting Smooth Explore".into());
        }
        if self.is_stepping() || self.is_auto_stepping() || self.is_gliding() || self.is_roaming() {
            return Err("motion is already active".into());
        }
        if count == 0 {
            return Err("explore budget must be at least 1".into());
        }
        let views = recommend_views(self.grid(), self.pose(), mount, policy);
        let cand = views
            .first()
            .filter(|c| !c.path.is_empty())
            .ok_or_else(|| "no reachable frontier viewpoint yet (scan first)".to_owned())?;
        self.stop_manual_drive();
        self.live_slam_enabled = true;
        self.integrate_map = true;
        let label = format!("Smooth Explore -> {} ({count} left)", cand.id);
        self.saved_notice = Some(format!("{label} ({:.2} m curved path)...", cand.travel_m));
        self.active_glide = Some(ActiveGlide {
            follower: ArcFollower::new(cand.path.clone(), Some(cand.pose.heading_deg)),
            label: label.clone(),
            explore_remaining: count,
            policy,
            started_at: Instant::now(),
            last_drive_sent: None,
            cooldown_until: None,
        });
        Ok(label)
    }

    /// Update continuous WASD / Arrow smooth arc driving over Stage 2 UDP `:7422` (or HTTP `/drive` fallback).
    pub fn update_manual_drive(&mut self, v_mps: f64, omega_rps: f64) {
        let allow_reverse = v_mps < 0.0 && self.allow_reverse_drive;
        let v_clamped = if v_mps < 0.0 && !self.allow_reverse_drive {
            0.0
        } else {
            v_mps
        };
        self.send_continuous_drive(v_clamped, omega_rps, allow_reverse, true);
    }

    /// Update continuous gamepad / cockpit driving from a normalized [`CockpitCommand`].
    /// Uses 50 Hz UDP `:7422` with soft-wall proportional Reflex when available, falling back
    /// cleanly to Stage 2 HTTP `POST /drive`.
    pub fn update_cockpit_drive(&mut self, cmd: CockpitCommand) {
        let allow_reverse = cmd.allow_reverse || (cmd.v_mps < 0.0 && self.allow_reverse_drive);
        let v_clamped = if cmd.v_mps < 0.0 && !allow_reverse {
            0.0
        } else {
            cmd.v_mps
        };
        self.send_continuous_drive(v_clamped, cmd.omega_rps, allow_reverse, true);
    }

    fn send_continuous_drive(
        &mut self,
        v_clamped: f64,
        omega_rps: f64,
        allow_reverse: bool,
        soft_wall: bool,
    ) {
        if !self.stage2_motion_enabled
            || !self.step_armed
            || self.is_motion_locked()
            || self.is_stepping()
            || self.is_auto_stepping()
            || self.is_gliding()
        {
            if self.is_motion_locked() {
                self.step_armed = false;
            }
            if self.live_drive_active {
                self.stop_manual_drive();
            }
            return;
        }
        let moving = v_clamped.abs() > 1e-4 || omega_rps.abs() > 1e-4;
        if !moving {
            if self.live_drive_active {
                self.stop_manual_drive();
            }
            return;
        }
        let use_udp = self.teleop_status.udp_active && self.teleop_udp.is_some();
        let renew_period = if use_udp {
            Duration::from_millis(20)
        } else {
            Duration::from_millis(80)
        };
        let cmd_changed = (v_clamped - self.last_drive_cmd.0).abs() > 1e-3
            || (omega_rps - self.last_drive_cmd.1).abs() > 1e-3;
        let due_renew = self
            .last_drive_sent
            .is_none_or(|prev| prev.elapsed() >= renew_period);
        if !self.live_drive_active || cmd_changed || due_renew {
            if use_udp && let Some(udp) = &self.teleop_udp {
                let _ = udp.tx.send(TeleopClientCmd::Drive {
                    v_mps: v_clamped,
                    omega_rps,
                    lease_ms: DEFAULT_TELEOP_LEASE_MS,
                    allow_reverse,
                    soft_wall,
                    issued_at: Instant::now(),
                    motion_gen: udp.motion_gen.load(Ordering::Acquire),
                });
            } else if let Some(client) = &self.stage2_client {
                let _ = client.tx.send(Stage2Cmd::Drive {
                    v_mps: v_clamped,
                    omega_rps,
                    lease_ms: 200,
                    allow_reverse,
                    soft_wall,
                    issued_at: Instant::now(),
                    motion_gen: client.motion_gen.load(Ordering::Acquire),
                });
            }
            self.live_drive_active = true;
            if let Some(r) = &mut self.roam
                && r.active
            {
                r.active = false;
                r.escaping = false;
                r.target_xy = None;
                self.request_diagnostics_refresh();
            }
            if !self.live_slam_enabled {
                self.integrate_map = false;
            }
            self.last_drive_cmd = (v_clamped, omega_rps);
            self.last_drive_sent = Some(Instant::now());
        }
    }

    pub fn stop_manual_drive(&mut self) {
        if self.live_drive_active {
            self.live_drive_active = false;
            self.last_drive_cmd = (0.0, 0.0);
            self.last_drive_sent = None;
            if let Some(udp) = &self.teleop_udp {
                let _ = udp.tx.send(TeleopClientCmd::Stop);
            }
            if let Some(client) = &self.stage2_client {
                let _ = client.tx.send(Stage2Cmd::Stop);
            }
        }
    }

    pub fn sensor_rig(&self) -> SensorRig {
        self.sensor_rig
    }

    pub fn camera_geometry(&self) -> FpvCameraGeometry {
        self.camera_geom_override
            .unwrap_or_else(|| FpvCameraGeometry::for_rig(self.sensor_rig))
    }

    pub fn depth_mount(&self) -> tof::Mount {
        self.terrain
            .as_ref()
            .and_then(|t| t.mount)
            .or(self.depth_mount_override)
            .unwrap_or_else(|| self.sensor_rig.depth())
    }

    pub fn rear_depth_mount(&self) -> Option<tof::Mount> {
        self.rear_terrain
            .as_ref()
            .and_then(|t| t.mount)
            .or(self.rear_depth_mount_override)
    }

    pub fn has_gimbal(&self) -> bool {
        self.sensor_rig.is_original()
    }

    fn apply_sensor_rig(&mut self, rig: SensorRig) {
        if self.sensor_rig != rig {
            if self.point().scan().is_some() {
                self.clear_map();
            }
            self.sensor_rig = rig;
            self.pi_frame = None;
        }
        if !rig.is_original() {
            self.gimbal_pan_deg = 0.0;
            self.gimbal_tilt_deg = 0.0;
        }
    }

    /// Command safe pan/tilt gimbal orientation over UDP teleop (when active) or Stage 2 `POST /gimbal`.
    pub fn send_gimbal(&mut self, pan_deg: f32, tilt_deg: f32) {
        if !self.has_gimbal() {
            self.gimbal_pan_deg = 0.0;
            self.gimbal_tilt_deg = 0.0;
            return;
        }
        let pan = f64::from(pan_deg).clamp(GIMBAL_PAN_MIN_DEG, GIMBAL_PAN_MAX_DEG);
        let tilt = f64::from(tilt_deg).clamp(GIMBAL_TILT_MIN_DEG, GIMBAL_TILT_MAX_DEG);
        self.gimbal_pan_deg = pan as f32;
        self.gimbal_tilt_deg = tilt as f32;
        if self.teleop_status.udp_active
            && let Some(udp) = &self.teleop_udp
        {
            let _ = udp.tx.send(TeleopClientCmd::Gimbal {
                pan_deg: pan,
                tilt_deg: tilt,
                center: false,
            });
        } else if let Some(client) = &self.stage2_client {
            let _ = client.tx.send(Stage2Cmd::Gimbal {
                pan_deg: pan,
                tilt_deg: tilt,
                center: false,
            });
        }
    }

    /// Center the gimbal (`pan=0°, tilt=0°`) over UDP teleop (when active) or Stage 2 `POST /gimbal`.
    pub fn center_gimbal(&mut self) {
        self.gimbal_pan_deg = 0.0;
        self.gimbal_tilt_deg = 0.0;
        if !self.has_gimbal() {
            return;
        }
        if self.teleop_status.udp_active
            && let Some(udp) = &self.teleop_udp
        {
            let _ = udp.tx.send(TeleopClientCmd::Gimbal {
                pan_deg: 0.0,
                tilt_deg: 0.0,
                center: true,
            });
        } else if let Some(client) = &self.stage2_client {
            let _ = client.tx.send(Stage2Cmd::Gimbal {
                pan_deg: 0.0,
                tilt_deg: 0.0,
                center: true,
            });
        }
    }

    /// Explicitly set physical charger-cord tether state over `POST /tether`.
    pub fn set_tether_state(&mut self, state: TetherState) {
        if let Some(client) = &self.stage2_client {
            let _ = client.tx.send(Stage2Cmd::SetTether(state));
        }
        self.request_diagnostics_refresh();
    }

    /// Enter or exit low-power standby over `POST /standby`.
    /// When entering standby, pauses local camera streaming immediately so the
    /// camera preview loop does not immediately wake the rover back up.
    pub fn set_standby(&mut self, enabled: bool) {
        if enabled {
            self.camera_enabled = false;
            if let Some(cam) = &self.camera_worker {
                cam.enabled.store(false, Ordering::Relaxed);
            }
        } else {
            self.camera_enabled = true;
        }
        if let Some(client) = &self.stage2_client {
            let _ = client.tx.send(Stage2Cmd::SetStandby(enabled));
        }
        self.request_diagnostics_refresh();
    }

    /// Switch the active page on Mouse's 1.69" console over `POST /console {"page": ...}`
    /// on an isolated bounded worker so page switching can never delay `Stage2Cmd::Stop`.
    pub fn set_console_page(&mut self, page: &str) -> bool {
        if let Some(worker) = &self.console_cmd_worker {
            worker.tx.try_send(page.to_owned()).is_ok()
        } else {
            false
        }
    }

    /// Request a clean Pi OS shutdown over `POST /shutdown {"confirm": true}`.
    /// Immediately pauses local camera streaming and disarms desktop driving controls.
    pub fn shutdown_pi(&mut self, reason: &str) {
        self.step_armed = false;
        self.camera_enabled = false;
        if let Some(cam) = &self.camera_worker {
            cam.enabled.store(false, Ordering::Relaxed);
        }
        if let Some(client) = &self.stage2_client {
            let _ = client.tx.send(Stage2Cmd::Shutdown {
                reason: reason.to_owned(),
            });
        }
    }

    /// Set the target live camera stream rate (`1..=30` fps): `30` in FPV/Split, `5` in Map.
    pub fn set_camera_target_fps(&mut self, fps: u32) {
        let clamped = fps.clamp(1, 30);
        self.camera_target_fps = clamped;
        if let Some(cam) = &self.camera_worker {
            cam.target_fps.store(clamped, Ordering::Relaxed);
        }
    }

    /// Control whether the background diagnostics worker polls `GET /terrain` (~2 Hz).
    pub fn set_terrain_poll_enabled(&mut self, enabled: bool) {
        self.terrain_poll_enabled = enabled;
        if let Some(diag) = &self.diagnostics_worker {
            diag.poll_terrain.store(enabled, Ordering::Relaxed);
        }
    }

    /// Control whether `/terrain` polls at the higher ~6.7 Hz cadence used by Live Sensors 3D.
    pub fn set_terrain_fast_poll(&mut self, fast: bool) {
        self.terrain_fast_poll = fast;
        if let Some(diag) = &self.diagnostics_worker {
            diag.fast_terrain.store(fast, Ordering::Relaxed);
        }
    }

    /// Control whether the background diagnostics worker polls `GET /oled` and `GET /console`.
    pub fn set_displays_poll_enabled(&mut self, enabled: bool) {
        self.displays_poll_enabled = enabled;
        if let Some(dw) = &self.displays_worker {
            dw.poll_displays.store(enabled, Ordering::Relaxed);
        }
    }

    /// Trigger an immediate out-of-band `/status`, `/devices`, and display mirror refresh.
    pub fn request_diagnostics_refresh(&self) {
        if let Some(diag) = &self.diagnostics_worker {
            diag.refresh_now.store(true, Ordering::Relaxed);
        }
        if let Some(dw) = &self.displays_worker {
            dw.refresh_now.store(true, Ordering::Relaxed);
        }
    }

    /// Issue stationary `POST /stop` to acknowledge/clear a latched `motion_fault` or
    /// `motor_stall`; `Stage2Client` triggers an immediate diagnostics refresh once `POST /stop` finishes.
    pub fn acknowledge_fault_or_stall(&mut self) {
        self.emergency_stop();
    }

    /// Explicitly acknowledge a latched console lift cutout (`POST /stop` with
    /// `{"acknowledge_lift":true,"lift_event_id":<id>}`). Requires the caller's displayed
    /// `expected_lift_event_id` to match the currently latched lift event so a newly arriving
    /// lift event can never be acknowledged inadvertently.
    pub fn acknowledge_lift(&mut self, expected_lift_event_id: u64) {
        if !self.motion_diag.lift_latched
            || self.motion_diag.lift_event_id != Some(expected_lift_event_id)
        {
            return;
        }
        match &self.stage2_client {
            Some(client) => {
                if client
                    .tx
                    .send(Stage2Cmd::AcknowledgeLift {
                        lift_event_id: expected_lift_event_id,
                    })
                    .is_err()
                {
                    self.saved_notice = Some(format!(
                        "Acknowledge lift (#{expected_lift_event_id}) failed: motion client disconnected"
                    ));
                }
            }
            None => {
                self.saved_notice = Some(format!(
                    "Acknowledge lift (#{expected_lift_event_id}) failed: motion client unavailable"
                ));
            }
        }
    }

    /// Request a Pi-side occupancy map reset while keeping saved landmarks
    /// (`POST /map/reset?keep_landmarks=1`), clearing `pose_uncertain` and transient
    /// tactile/tracked hazards after confirmation (preserving local map if HTTP fails).
    pub fn reset_server_map(&mut self) {
        self.reset_server_map_with_landmarks(true);
    }

    /// Request a full clean start on both Pi and Desktop (`POST /map/reset?keep_landmarks=0`),
    /// clearing occupancy grid, ToF/tactile tracks, `pose_uncertain`, and saved landmarks once
    /// confirmed (preserving local map if HTTP fails).
    pub fn reset_server_map_clean(&mut self) {
        self.reset_server_map_with_landmarks(false);
    }

    fn reset_server_map_with_landmarks(&mut self, keep_landmarks: bool) {
        let was_moving = self.is_actively_moving();
        let notice = if keep_landmarks {
            "Resetting server map (keeping landmarks)...".to_owned()
        } else {
            "Resetting server map and clearing landmarks...".to_owned()
        };
        let dispatched_frame = self.pi_frame;
        // For destructive clean start, Stage2Client performs an ordered, verified POST /stop
        // before POST /map/reset?keep_landmarks=0; keep_landmarks=1 keeps existing disarm stop.
        self.disarm_console_motion(notice, was_moving && keep_landmarks);
        self.map_reset_pending = true;
        if self.pending_reset_backup.is_none() {
            self.pending_reset_backup = Some((
                std::mem::take(&mut self.tracked_low_obstacles),
                std::mem::take(&mut self.tactile_obstacles),
                self.fusion.take(),
            ));
        } else {
            self.tracked_low_obstacles.clear();
            self.tactile_obstacles.clear();
            self.fusion = None;
        }
        match &self.stage2_client {
            Some(client) => {
                if client
                    .tx
                    .send(Stage2Cmd::ResetServerMap {
                        keep_landmarks,
                        stop_first: !keep_landmarks && was_moving,
                        dispatched_frame,
                    })
                    .is_err()
                {
                    self.map_reset_pending = false;
                    self.restore_pending_reset_backup();
                    self.saved_notice =
                        Some("Server map reset error: motion client disconnected".to_owned());
                }
            }
            None => {
                self.map_reset_pending = false;
                self.restore_pending_reset_backup();
                self.saved_notice =
                    Some("Server map reset error: motion client unavailable".to_owned());
            }
        }
    }

    fn restore_pending_reset_backup(&mut self) {
        if let Some((tracked, mut tactile, fusion)) = self.pending_reset_backup.take() {
            let now = Instant::now();
            tactile.retain(|o| !o.is_expired(now));
            self.tracked_low_obstacles = tracked;
            self.tactile_obstacles = tactile;
            self.fusion = fusion;
        }
    }

    /// True if an incoming Pi scan frame `(started_unix_s, map_epoch)` is not older than our
    /// currently adopted server frame or post-reset minimum frame.
    fn accepts_pi_frame(&self, incoming: (u64, u64)) -> bool {
        if let Some((min_s, min_ep)) = self.map_reset_min_frame
            && incoming.0 == min_s
            && incoming.1 < min_ep
        {
            return false;
        }
        if let Some((cur_s, cur_ep)) = self.pi_frame
            && incoming.0 == cur_s
            && incoming.1 < cur_ep
        {
            return false;
        }
        true
    }

    /// Idempotently adopt a confirmed server `(started_unix_s, map_epoch)` transition from either
    /// HTTP status, `POST /map/reset` response, or scan stream without double-advancing epochs.
    fn adopt_server_frame(&mut self, incoming: (u64, u64), clear_landmarks: bool) -> bool {
        if !self.accepts_pi_frame(incoming) {
            return false;
        }
        let changed = self.pi_frame != Some(incoming);
        let had_prior = self.pi_frame.is_some() || self.point().scan().is_some();
        self.pi_frame = Some(incoming);
        self.map_reset_min_frame = None;
        if changed && had_prior {
            self.clear_map();
            self.tracked_low_obstacles.clear();
            self.tactile_obstacles.clear();
            self.fusion = None;
            self.teleop_status = LiveTeleopStatus::default();
            self.motion_diag.effective_forward_clearance_m = None;
            self.motion_diag.reflex_blocker = None;
            if clear_landmarks {
                self.landmarks.clear();
            }
            if let Some(client) = &self.stage2_client {
                let _ = client.tx.send(Stage2Cmd::FetchLandmarks);
            }
        } else if clear_landmarks {
            self.landmarks.clear();
            self.teleop_status = LiveTeleopStatus::default();
            self.motion_diag.effective_forward_clearance_m = None;
            self.motion_diag.reflex_blocker = None;
            if let Some(client) = &self.stage2_client {
                let _ = client.tx.send(Stage2Cmd::FetchLandmarks);
            }
        }
        true
    }

    fn cancel_auto_steps(&mut self) {
        self.auto_steps_remaining = 0;
        self.auto_step_cooldown_until = None;
    }

    fn disarm_console_motion(&mut self, reason: String, send_stop_http: bool) {
        // B5: Bump motion generation BEFORE clearing UI state so any Drive, Step, Goto, or
        // StartRoam commands already queued in the HTTP/UDP worker channels are dropped before tx.
        if let Some(udp) = &self.teleop_udp {
            udp.motion_gen.fetch_add(1, Ordering::AcqRel);
        }
        if let Some(client) = &self.stage2_client {
            client.motion_gen.fetch_add(1, Ordering::AcqRel);
        }
        self.live_drive_active = false;
        self.last_drive_cmd = (0.0, 0.0);
        self.last_drive_sent = None;
        self.active_glide = None;
        self.step_armed = false;
        // N2: Clear provisional (not-yet-accepted) steps whose queued worker command was just
        // invalidated by the generation bump, and restore map integration state.
        if self
            .stage2_active_step
            .as_ref()
            .is_some_and(|(id, _)| *id == 0)
        {
            self.stage2_active_step = None;
            self.click_waypoint_world = None;
            if let Some(prev) = self.pre_step_integrate_map.take() {
                self.integrate_map = prev;
            }
        }
        if let Some(r) = &mut self.roam {
            r.active = false;
            r.escaping = false;
            r.target_xy = None;
        }
        self.cancel_auto_steps();
        if send_stop_http {
            if let Some(udp) = &self.teleop_udp {
                let _ = udp.tx.send(TeleopClientCmd::Stop);
            }
            if let Some(client) = &self.stage2_client {
                let _ = client.tx.send(Stage2Cmd::Stop);
            }
        }
        self.saved_notice = Some(reason);
    }

    pub fn stop_auto_steps(&mut self) {
        if self.is_auto_stepping() {
            self.emergency_stop();
        }
    }

    /// Start a bounded multi-step autonomous exploration tour (1..=N consecutive supervised steps),
    /// auto-aligning and re-planning from the updated occupancy grid after each step without
    /// churning the read-only `moused` stream in between.
    pub fn start_auto_steps(
        &mut self,
        count: usize,
        policy: ExplorePolicy,
        mount: &Mount,
    ) -> Result<String, String> {
        if self.is_motion_locked() {
            self.step_armed = false;
            return Err("motion locked while lift interlock or map reset is active".into());
        }
        if !self.step_armed {
            return Err("arm motion controls before starting Auto-Step".into());
        }
        if self.is_stepping() || self.auto_steps_remaining > 0 || self.is_roaming() {
            return Err("motion is already active".into());
        }
        if !self.can_control_motion() {
            return Err("Auto-Step requires a motion-enabled moused connection".into());
        }
        if count == 0 {
            return Err("auto-step budget must be at least 1".into());
        }
        let spec = self
            .plan_next_auto_step(policy, mount)
            .ok_or_else(|| "no reachable frontier viewpoint yet (scan first)".to_owned())?;
        self.auto_steps_remaining = count;
        self.auto_step_policy = policy;
        self.auto_step_cooldown_until = None;
        if let Err(err) = self.start_supervised_step(spec.clone()) {
            self.auto_steps_remaining = 0;
            return Err(err);
        }
        Ok(spec)
    }

    fn plan_next_auto_step(&self, policy: ExplorePolicy, mount: &Mount) -> Option<String> {
        let views = recommend_views(self.grid(), self.pose(), mount, policy);
        views
            .iter()
            .find_map(|cand| next_step_spec_for_candidate(self.pose(), cand))
    }

    /// Convert a clicked world map point `(wx, wy)` into a rover-local `(dx_m, dy_m)` target
    /// and dispatch it through `moused`'s Pi-side clearance-centered planner (`POST /goto`),
    /// routing cleanly around mapped walls and pinned low obstacles.
    pub fn start_click_waypoint(&mut self, wx: f64, wy: f64) -> Result<String, String> {
        if !self.stage2_motion_enabled {
            return Err("Click-to-Go requires Stage 2 moused (--enable-motion)".into());
        }
        if self.is_motion_locked() {
            self.step_armed = false;
            return Err("motion locked while lift interlock or map reset is active".into());
        }
        if !self.step_armed {
            return Err("arm motion controls before using Click-to-Go".into());
        }
        if self.is_stepping() || self.is_roaming() {
            return Err("motion is already active".into());
        }
        let dw_x = wx - self.pose().x_m;
        let dw_y = wy - self.pose().y_m;
        let raw_dist = dw_x.hypot(dw_y);
        if raw_dist < 0.06 {
            return Err("Click at least 6 cm away from Mouse".into());
        }
        let (sin_h, cos_h) = self.pose().heading_deg.to_radians().sin_cos();
        let dx_m = dw_x * sin_h + dw_y * cos_h;
        let dy_m = dw_x * cos_h - dw_y * sin_h;

        let fb_scale = if raw_dist > 0.55 {
            0.55 / raw_dist
        } else {
            1.0
        };
        let fallback_spec = format!("waypoint:{:+.3},{:+.3}", dx_m * fb_scale, dy_m * fb_scale);
        let label = format!("goto:{dx_m:+.2},{dy_m:+.2}");

        self.stop_manual_drive();
        if let Some(client) = &self.stage2_client {
            self.pre_step_integrate_map = Some(self.integrate_map);
            self.integrate_map = false;
            self.stage2_active_step = Some((0, label.clone()));
            self.saved_notice = Some(format!("Planning route `{label}` on Pi..."));
            let _ = client.tx.send(Stage2Cmd::Goto {
                dx_m,
                dy_m,
                fallback_spec,
                motion_gen: client.motion_gen.load(Ordering::Acquire),
            });
            self.click_waypoint_world = Some((wx, wy));
            return Ok(label);
        }
        Err("Stage 2 HTTP client unavailable".into())
    }

    /// SSH may relay scans, but only the persistent Pi supervisor owns motion.
    pub fn start_supervised_step(&mut self, move_spec: impl Into<String>) -> Result<(), String> {
        if self.is_motion_locked() {
            self.step_armed = false;
            return Err("motion locked while lift interlock or map reset is active".into());
        }
        if !self.step_armed {
            return Err("arm motion controls before executing a step".into());
        }
        if self.is_stepping() || self.is_roaming() {
            return Err("motion is already active".into());
        }
        if !self.can_control_motion() {
            return Err("steps require a motion-enabled moused connection".into());
        }
        self.stop_manual_drive();
        let move_spec = move_spec.into();
        let client = self
            .stage2_client
            .as_ref()
            .ok_or("motion client unavailable")?;
        client
            .tx
            .send(Stage2Cmd::Step {
                move_spec: move_spec.clone(),
                motion_gen: client.motion_gen.load(Ordering::Acquire),
            })
            .map_err(|_| "motion client disconnected")?;
        self.pre_step_integrate_map = Some(self.integrate_map);
        self.integrate_map = false;
        self.saved_notice = Some(format!("Stage 2 step `{move_spec}`..."));
        self.stage2_active_step = Some((0, move_spec));
        Ok(())
    }

    pub fn is_connected(&self) -> bool {
        self.worker.is_some()
            && matches!(
                self.status,
                LiveStatus::Connecting | LiveStatus::Streaming(_)
            )
    }

    pub fn has_session_data(&self) -> bool {
        self.session_events.len() > 1
    }

    pub fn is_recording(&self) -> bool {
        self.recording_active
    }

    pub fn recording_elapsed_s(&self) -> f64 {
        if self.recording_active {
            self.recording_started_at
                .map_or(0.0, |t| t.elapsed().as_secs_f64())
        } else {
            self.recording_frozen_elapsed_s
        }
    }

    pub fn recording_scans(&self) -> u64 {
        self.recording_scans
    }

    pub fn recording_telemetry(&self) -> u64 {
        self.recording_telemetry
    }

    pub fn recording_banner(&self) -> Option<(bool, &str)> {
        self.recording_banner
            .as_ref()
            .map(|(err, msg)| (*err, msg.as_str()))
    }

    pub fn dismiss_recording_banner(&mut self) {
        self.recording_banner = None;
    }

    /// Begin recording a fresh `.ndjson` clip of live scans, telemetry, and control events.
    pub fn start_recording(&mut self) {
        self.session_events.clear();
        self.last_recorded_mount = None;
        self.recording_active = true;
        self.recording_started_at = Some(Instant::now());
        self.recording_frozen_elapsed_s = 0.0;
        self.recording_scans = 0;
        self.recording_telemetry = 0;
        self.recording_banner = None;
    }

    /// Stop recording and discard any buffered events without writing a file.
    pub fn discard_recording(&mut self) {
        self.recording_active = false;
        self.recording_started_at = None;
        self.recording_frozen_elapsed_s = 0.0;
        self.recording_scans = 0;
        self.recording_telemetry = 0;
        self.session_events.clear();
        self.last_recorded_mount = None;
        self.recording_banner = Some((false, "Recording discarded".into()));
    }

    /// Stop recording, write the buffered clip to `dir/session-<ts>.ndjson`, and free the buffer
    /// on success (preserving the buffer on error so the user can retry).
    pub fn stop_and_save_recording(&mut self, dir: &Path) -> Result<PathBuf, String> {
        let elapsed_s = self.recording_elapsed_s();
        self.recording_active = false;
        self.recording_started_at = None;
        self.recording_frozen_elapsed_s = elapsed_s;
        if !self.has_session_data() {
            let msg = "No scans or telemetry recorded yet".to_owned();
            self.recording_banner = Some((true, msg.clone()));
            self.saved_notice = Some(msg.clone());
            return Err(msg);
        }
        let path = match self.save_session(dir) {
            Ok(p) => p,
            Err(err) => {
                self.recording_banner = Some((true, format!("Save error: {err}")));
                self.saved_notice = Some(format!("Save error: {err}"));
                return Err(err);
            }
        };
        let bytes = std::fs::metadata(&path).map_or(0, |m| m.len());
        let size_str = format_byte_size(bytes);
        let dur_str = format_recording_duration(elapsed_s);
        let banner = format!(
            "Saved {size_str} ({dur_str} · {} scans) -> {}",
            self.recording_scans,
            path.display()
        );
        self.recording_banner = Some((false, banner.clone()));
        self.saved_notice = Some(banner);
        self.session_events.clear();
        self.last_recorded_mount = None;
        self.recording_scans = 0;
        self.recording_telemetry = 0;
        self.recording_frozen_elapsed_s = 0.0;
        Ok(path)
    }

    pub fn session_event_count(&self) -> usize {
        self.session_events.len()
    }

    pub fn session_record(&self) -> SessionRecord {
        SessionRecord {
            events: self.session_events.clone(),
        }
    }

    pub fn point(&self) -> &mouse_brain::Snapshot {
        self.perception.point()
    }

    pub fn pose(&self) -> Pose {
        self.point().pose()
    }

    pub fn grid(&self) -> &OccupancyGrid {
        self.point().grid()
    }

    /// Lower bound from local receipt and progress of the Pi stream clock.
    pub(crate) fn lidar_age_ms(&self) -> Option<u64> {
        let local = self.last_scan_received_at?.elapsed().as_millis() as u64;
        let stream = self
            .last_stream_mono_ms
            .saturating_sub(self.point().scan()?.captured_ms);
        Some(local.max(stream))
    }

    pub fn last_samples(&self) -> &[Sample] {
        self.point()
            .scan()
            .map_or(&[], |scan| scan.samples.as_slice())
    }

    /// Switching Pi frames invalidates both cells and outstanding world targets.
    fn enter_pi_frame(&mut self, est: ScanEstimate) {
        let frame = (est.started_unix_s, est.map_epoch);
        if self.pi_frame != Some(frame)
            && (self.pi_frame.is_some() || self.point().scan().is_some())
        {
            if self.is_gliding()
                || self.is_stepping()
                || self.is_live_driving()
                || self.is_roaming()
                || self.auto_steps_remaining > 0
            {
                self.emergency_stop();
            }
            self.click_waypoint_world = None;
            self.landmarks.clear();
            self.tracked_low_obstacles.clear();
            self.tactile_obstacles.clear();
            self.fusion = None;
            self.teleop_status = LiveTeleopStatus::default();
            self.motion_diag.effective_forward_clearance_m = None;
            self.motion_diag.reflex_blocker = None;
            self.pending_reset_backup = None;
            self.map_reset_pending = false;
            self.map_reset_min_frame = None;
            self.last_pi_pose_mono_ms = None;
            self.clear_map();
            self.trail.clear();
            if let Some(client) = &self.stage2_client {
                let _ = client.tx.send(Stage2Cmd::FetchLandmarks);
            }
        }
        self.pi_frame = Some(frame);
        self.pi_pose = Some(est.pose);
    }

    fn receive_scan(
        &mut self,
        seq: u64,
        ms: u64,
        mount: &Mount,
        samples: Vec<Sample>,
        mode: ScanMode,
    ) -> Result<Option<IntegrateStats>, mouse_brain::Error> {
        let mut stamp = Stamp::new(LIDAR, seq, ms, "ld19", "inline");
        stamp.timing = Timing::Receipt;
        stamp.available_ms = ms.max(self.point().decision_ms());
        match mode {
            ScanMode::Match { integrate } => {
                self.perception.track_scan(
                    stamp,
                    mount.clone(),
                    samples,
                    Tracking::Session {
                        prior: self.pose(),
                        integrate,
                    },
                )?;
            }
            ScanMode::Known { pose, integrate } => {
                self.perception.publish(
                    stamp,
                    Scan {
                        seq,
                        captured_ms: ms,
                        pose,
                        mount: mount.clone(),
                        samples,
                        integrate_map: integrate,
                    },
                )?;
            }
        }
        Ok(self.point().last_event().and_then(|e| e.integrated))
    }

    /// Only an unlocalized source or custom calibration needs a session prior.
    fn session_scan_mode(&mut self) -> (ScanMode, bool) {
        let active = !self.point().stationary()
            || self.is_stepping()
            || self.is_live_driving()
            || self.is_gliding();
        if active || self.pose() != self.last_stationary_pose {
            self.stationary_scans_fused = 0;
            self.last_stationary_fuse_at = None;
            self.last_stationary_pose = self.pose();
        }
        let needs_seed = self.integrate_map && self.stationary_scans_fused < STATIONARY_SEED_SCANS;
        let due = self
            .last_stationary_fuse_at
            .is_none_or(|t| t.elapsed() >= IDLE_STATIONARY_FUSE_INTERVAL);
        let process = active || needs_seed || due;
        let integrate = process && self.integrate_map;
        let mode = if process && self.live_slam_enabled && self.stage2_active_step.is_none() {
            ScanMode::Match { integrate }
        } else {
            ScanMode::Known {
                pose: self.pose(),
                integrate,
            }
        };
        (mode, process && !active)
    }

    fn record_integration(&mut self, seq: u64, ms: u64, last_scan: IntegrateStats) {
        self.frontiers = self.grid().frontiers();
        let pose = self.pose();
        if self.trail.last().is_none_or(|p| {
            (p.x_m - pose.x_m).hypot(p.y_m - pose.y_m) > 0.02
                || bearing_deg(pose.heading_deg, p.heading_deg).abs() > 2.0
        }) {
            self.trail.push(pose);
        }
        if self.series.len() >= 600 {
            self.series.remove(0);
        }
        self.series.push(StepMetrics {
            scan_seq: seq,
            time_s: ms as f64 / 1000.0,
            counts: self.grid().counts(),
            frontiers: self.frontiers.len(),
            cleared_obstacles: self.grid().cleared_obstacle_count(),
            last_scan,
        });
    }

    pub fn set_pose_with_label(&mut self, pose: Pose, label: impl Into<String>) {
        if let Err(e) = self.perception.correct_pose(pose) {
            self.saved_notice = Some(format!("Pose rejected: {e}"));
            return;
        }
        if self.pi_frame.take().is_some() {
            self.live_slam_enabled = false;
        }
        self.pending_pose_label = Some(label.into());
        self.stationary_scans_fused = 0;
        self.last_stationary_fuse_at = None;
    }

    /// Align the latest live scan against the current occupancy map and snap `self.pose()`
    /// if the correlative scan match passes its confidence gate.
    pub fn align_pose(&mut self, mount: &Mount, window: SearchWindow) -> Option<ScanMatchResult> {
        if self.last_samples().is_empty() {
            self.saved_notice = Some("Align skipped: no live scan received yet".into());
            return None;
        }
        let res = match_scan_to_grid(self.grid(), mount, self.last_samples(), self.pose(), window);
        if res.accepted {
            self.set_pose_with_label(res.pose, "Aligned");
            self.sync_session_controls(mount);
            self.saved_notice = Some(format!(
                "Aligned pose: Δ{:.1} cm, {:+.1}° (inliers {:.0}%, score {:.2})",
                res.delta_xy_m * 100.0,
                res.delta_deg,
                res.inlier_ratio * 100.0,
                res.score
            ));
        } else {
            self.saved_notice = Some(format!(
                "Align rejected: inliers {:.0}%, score {:.2} (pose unchanged)",
                res.inlier_ratio * 100.0,
                res.score
            ));
        }
        Some(res)
    }

    /// Record any calibration change immediately so history is preserved even before the next scan.
    pub fn record_calibration(&mut self, mount: &Mount) {
        if !self.recording_active || self.session_events.is_empty() {
            return;
        }
        if self.last_recorded_mount.as_ref() != Some(mount) {
            self.session_events.push(SessionEvent::Calibration {
                mono_ms: self.last_stream_mono_ms,
                mount: mount.into(),
            });
            self.last_recorded_mount = Some(mount.clone());
        }
    }

    fn ensure_session_meta(&mut self, mount: &Mount) {
        if !self.recording_active || !self.session_events.is_empty() {
            return;
        }
        self.session_events.push(SessionEvent::Meta {
            version: SESSION_VERSION,
            source: self.stream_source.clone(),
            extent_m: self.extent_m,
            cell_m: self.cell_m,
            pose: self.pose().into(),
            integrate_map: self.integrate_map,
            mount: mount.into(),
        });
        self.last_recorded_pose = self.pose();
        self.last_recorded_integrate = self.integrate_map;
        self.last_recorded_mount = Some(mount.clone());
        self.pending_pose_label = None;
    }

    /// Flush any operator pose, integration-toggle, or calibration edits into the session log
    /// before applying subsequent sensor observations.
    fn sync_session_controls(&mut self, mount: &Mount) {
        if !self.recording_active || self.session_events.is_empty() {
            return;
        }
        if self.last_recorded_mount.as_ref() != Some(mount) {
            self.session_events.push(SessionEvent::Calibration {
                mono_ms: self.last_stream_mono_ms,
                mount: mount.into(),
            });
            self.last_recorded_mount = Some(mount.clone());
        }
        if self.pose() != self.last_recorded_pose || self.pending_pose_label.is_some() {
            self.session_events.push(SessionEvent::Pose {
                mono_ms: self.last_stream_mono_ms,
                pose: self.pose().into(),
                label: self.pending_pose_label.take(),
            });
            self.last_recorded_pose = self.pose();
        }
        if self.integrate_map != self.last_recorded_integrate {
            self.session_events.push(SessionEvent::Integration {
                mono_ms: self.last_stream_mono_ms,
                enabled: self.integrate_map,
            });
            self.last_recorded_integrate = self.integrate_map;
        }
    }

    pub fn connect(&mut self) {
        self.disconnect();
        let target = self.target.trim().to_owned();
        if target.is_empty() {
            self.status = LiveStatus::Error("target address is empty".into());
            return;
        }
        self.status = LiveStatus::Connecting;
        self.saved_notice = None;

        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);
        let (tx, rx) = mpsc::channel();
        let child_slot: Arc<std::sync::Mutex<Option<Child>>> =
            Arc::new(std::sync::Mutex::new(None));
        let child_slot_bg = Arc::clone(&child_slot);

        let http_target = self
            .stage2_http_override
            .clone()
            .or_else(|| derive_http_control_addr(&target));
        let handle = thread::spawn(move || {
            if let Some(ssh_host) = target.strip_prefix("ssh://") {
                run_ssh_worker(ssh_host, &stop_bg, &tx, &child_slot_bg);
            } else {
                run_tcp_worker(&target, &stop_bg, &tx);
            }
        });

        self.worker = Some(ActiveWorker {
            stop,
            rx,
            child_stdin_kill: Some(child_slot),
            _handle: handle,
        });

        self.step_armed = false;
        self.cancel_auto_steps();
        self.stage2_motion_enabled = false;
        self.last_http_ok_at = None;
        self.last_probe_retry_at = None;
        self.connection_seq = self.connection_seq.wrapping_add(1);
        self.pending_reset_backup = None;
        self.stage2_active_step = None;
        self.pre_step_integrate_map = None;
        self.map_reset_pending = false;
        self.map_reset_min_frame = None;
        self.click_waypoint_world = None;
        self.active_glide = None;
        self.camera_error = None;
        self.pi_pose = None;
        self.last_pi_pose_mono_ms = None;
        self.landmarks.clear();
        self.fusion = None;
        self.tracked_low_obstacles.clear();
        self.tactile_obstacles.clear();
        self.last_landmarks_poll = None;
        self.stationary_scans_fused = 0;
        self.last_stationary_fuse_at = None;
        self.acoustic = LiveAcousticState::default();
        self.power = None;
        self.telemetry = None;
        self.terrain = None;
        self.rear_terrain = None;
        self.oled_display = None;
        self.console_display = None;
        self.displays_worker = None;
        self.console_cmd_worker = None;
        self.camera_geom_override = None;
        self.depth_mount_override = None;
        self.rear_depth_mount_override = None;
        self.standby = None;
        self.roam = None;
        self.teleop_status = LiveTeleopStatus::default();
        self.host_health = None;
        self.motion_diag = LiveMotionDiagnostics::default();
        if let Some(http_addr) = http_target {
            if let Some(udp_addr) = derive_teleop_udp_addr(&http_addr, None) {
                self.teleop_udp = Some(TeleopUdpClient::spawn(udp_addr));
            }
            self.camera_worker = Some(CameraWorker::spawn(
                http_addr.clone(),
                self.camera_enabled,
                self.camera_target_fps,
            ));
            self.diagnostics_worker = Some(DiagnosticsWorker::spawn(
                http_addr.clone(),
                self.terrain_poll_enabled,
                self.terrain_fast_poll,
            ));
            let displays_worker =
                DisplaysWorker::spawn(http_addr.clone(), self.displays_poll_enabled);
            let display_refresh = Arc::clone(&displays_worker.refresh_now);
            self.displays_worker = Some(displays_worker);
            self.console_cmd_worker =
                Some(ConsoleCmdWorker::spawn(http_addr.clone(), display_refresh));
            self.stage2_client = Some(Stage2Client::spawn(http_addr));
        }
    }

    // Each connection has its own evidence window. A short reconnect must not
    // make old reports look current. Keep independent fault and lift latches.
    fn clear_reflex_evidence(&mut self) {
        self.last_scan_received_at = None;
        self.last_lidar_clearance = None;
        self.last_tel_received_at = None;
        self.motion_diag.status_received_at = None;
        self.motion_diag.reflex_blocker = None;
        self.motion_diag.effective_forward_clearance_m = None;
        self.teleop_status = LiveTeleopStatus::default();
        self.fusion = None;
    }

    pub fn disconnect(&mut self) {
        self.stop_manual_drive();
        self.active_glide = None;
        self.worker = None;
        self.camera_worker = None;
        self.diagnostics_worker = None;
        self.displays_worker = None;
        self.console_cmd_worker = None;
        self.stage2_client = None;
        self.teleop_udp = None;
        self.clear_reflex_evidence();
        self.step_armed = false;
        self.cancel_auto_steps();
        self.stage2_motion_enabled = false;
        self.last_http_ok_at = None;
        self.last_probe_retry_at = None;
        self.connection_seq = self.connection_seq.wrapping_add(1);
        self.pending_reset_backup = None;
        self.stage2_active_step = None;
        self.pre_step_integrate_map = None;
        self.map_reset_pending = false;
        self.map_reset_min_frame = None;
        self.click_waypoint_world = None;
        self.pi_pose = None;
        self.last_pi_pose_mono_ms = None;
        self.landmarks.clear();
        self.tracked_low_obstacles.clear();
        self.tactile_obstacles.clear();
        self.last_landmarks_poll = None;
        self.camera_fps = 0.0;
        self.acoustic = LiveAcousticState::default();
        self.power = None;
        self.telemetry = None;
        self.terrain = None;
        self.rear_terrain = None;
        self.oled_display = None;
        self.console_display = None;
        self.camera_geom_override = None;
        self.depth_mount_override = None;
        self.rear_depth_mount_override = None;
        self.standby = None;
        self.roam = None;
        self.host_health = None;
        self.motion_diag = LiveMotionDiagnostics::default();
        if self.recording_active {
            self.recording_frozen_elapsed_s = self.recording_elapsed_s();
            self.recording_active = false;
            self.recording_started_at = None;
        }
        if matches!(
            self.status,
            LiveStatus::Connecting | LiveStatus::Streaming(_)
        ) {
            self.status = LiveStatus::Disconnected;
        }
    }

    /// Project a Pi-side map point into desktop map coordinates by converting
    /// through Mouse's rover-local frame when desktop is running a local map frame.
    pub fn pi_world_to_desktop_xy(&self, x_m: f64, y_m: f64) -> (f64, f64) {
        if self.pi_frame.is_some() {
            return (x_m, y_m);
        }
        let Some(pi) = self.pi_pose else {
            return (x_m, y_m);
        };
        let dwx = x_m - pi.x_m;
        let dwy = y_m - pi.y_m;
        let (sin_p, cos_p) = pi.heading_deg.to_radians().sin_cos();
        let dx_fwd = dwx * sin_p + dwy * cos_p;
        let dy_right = dwx * cos_p - dwy * sin_p;

        let (sin_d, cos_d) = self.pose().heading_deg.to_radians().sin_cos();
        (
            self.pose().x_m + dx_fwd * sin_d + dy_right * cos_d,
            self.pose().y_m + dx_fwd * cos_d - dy_right * sin_d,
        )
    }

    /// Convert a desktop 2D map coordinate `(x_m, y_m)` into Pi world coordinates
    /// (the exact inverse of [`Self::pi_world_to_desktop_xy`]).
    pub fn desktop_xy_to_pi_world(&self, x_m: f64, y_m: f64) -> (f64, f64) {
        if self.pi_frame.is_some() {
            return (x_m, y_m);
        }
        let Some(pi) = self.pi_pose else {
            return (x_m, y_m);
        };
        let d = self.pose();
        let dwx = x_m - d.x_m;
        let dwy = y_m - d.y_m;
        let (sin_d, cos_d) = d.heading_deg.to_radians().sin_cos();
        let dx_fwd = dwx * sin_d + dwy * cos_d;
        let dy_right = dwx * cos_d - dwy * sin_d;

        let (sin_p, cos_p) = pi.heading_deg.to_radians().sin_cos();
        (
            pi.x_m + dx_fwd * sin_p + dy_right * cos_p,
            pi.y_m + dx_fwd * cos_p - dy_right * sin_p,
        )
    }

    /// Heading delta (degrees clockwise) to rotate a Pi-world bearing/heading into
    /// the desktop map frame.
    pub fn pi_to_desktop_heading_offset_deg(&self) -> f64 {
        if self.pi_frame.is_some() {
            return 0.0;
        }
        let Some(pi) = self.pi_pose else {
            return 0.0;
        };
        self.pose().heading_deg - pi.heading_deg
    }

    /// Project a Pi-side landmark into desktop map world coordinates by converting
    /// through Mouse's rover-local frame so landmarks align accurately even when the
    /// desktop connected mid-session or cleared its local map.
    pub fn landmark_desktop_xy(&self, lm: &LiveLandmark) -> (f64, f64) {
        self.pi_world_to_desktop_xy(lm.x_m, lm.y_m)
    }

    /// Project a persistent Pi-side tracked low obstacle into desktop map coordinates.
    pub fn tracked_low_desktop_xy(&self, tr: &LiveTrackedLowObstacle) -> (f64, f64) {
        self.pi_world_to_desktop_xy(tr.x_m, tr.y_m)
    }

    /// Project a short-lived Pi-side tactile bump obstacle into desktop map coordinates.
    pub fn tactile_obstacle_desktop_xy(&self, obs: &LiveTactileObstacle) -> (f64, f64) {
        self.pi_world_to_desktop_xy(obs.x_m, obs.y_m)
    }

    /// Transform a chassis body-frame offset `(right_m, forward_m)` into desktop world coordinates
    /// relative to the current rover pose (used for chassis-attached sensor wedges).
    pub fn body_xy_to_desktop_xy(&self, right_m: f64, forward_m: f64) -> (f64, f64) {
        pose_body_to_world(self.pose(), right_m, forward_m)
    }

    /// Transform a cached live fusion body-frame point into desktop world coordinates using the
    /// observation's original pose so stationary hits stay anchored in world space while turning.
    pub fn fusion_point_desktop_xy(
        &self,
        fusion: &LiveFusionState,
        right_m: f64,
        forward_m: f64,
    ) -> (f64, f64) {
        if self.pi_frame.is_some()
            && let Some(obs_pi) = fusion.obs_pi_pose
        {
            pose_body_to_world(obs_pi, right_m, forward_m)
        } else if let Some(obs_d) = fusion.obs_desktop_pose {
            pose_body_to_world(obs_d, right_m, forward_m)
        } else {
            self.body_xy_to_desktop_xy(right_m, forward_m)
        }
    }

    /// True if any live motion mode is active (tightens fusion freshness & status polling).
    pub fn is_actively_moving(&self) -> bool {
        self.is_roaming() || self.is_live_driving() || self.is_gliding() || self.is_stepping()
    }

    fn accepts_http_frame(&self, frame: Option<(u64, u64)>) -> bool {
        if self.map_reset_pending {
            return false;
        }
        if let Some((min_s, min_ep)) = self.map_reset_min_frame {
            return matches!(frame, Some((s, ep)) if s != min_s || ep >= min_ep);
        }
        match (self.pi_frame, frame) {
            (Some(active), Some(incoming)) => active == incoming,
            (Some(_), None) => false,
            (None, _) => true,
        }
    }

    fn accept_http_pi_pose(&mut self, pose: Pose, mono_ms: Option<u64>) {
        if self.pi_frame.is_some() {
            return;
        }
        if let Some(prev) = self.last_pi_pose_mono_ms {
            let Some(incoming) = mono_ms else {
                return;
            };
            if incoming < prev {
                return;
            }
        }
        self.pi_pose = Some(pose);
        if mono_ms.is_some() {
            self.last_pi_pose_mono_ms = mono_ms;
        }
    }

    /// Active onboard roam rolling lookahead target projected into desktop map coordinates.
    pub fn roam_target_desktop_xy(&self) -> Option<(f64, f64)> {
        let (tx, ty) = self.roam.as_ref().filter(|r| r.active)?.target_xy?;
        Some(self.pi_world_to_desktop_xy(tx, ty))
    }

    /// Relative `(bearing_deg clockwise, range_m)` from Mouse to a Pi-side landmark.
    pub fn landmark_relative_polar(&self, lm: &LiveLandmark) -> (f64, f64) {
        let (wx, wy) = self.landmark_desktop_xy(lm);
        let dwx = wx - self.pose().x_m;
        let dwy = wy - self.pose().y_m;
        let range_m = dwx.hypot(dwy);
        let world_deg = dwx.atan2(dwy).to_degrees();
        (bearing_deg(world_deg, self.pose().heading_deg), range_m)
    }

    pub fn clear_map(&mut self) {
        let pose = self.pose();
        let at = self.perception.point().decision_ms();
        self.perception
            .reset_map(at)
            .expect("current session clock");
        self.perception.correct_pose(pose).expect("known pose");
        self.last_scan_received_at = None;
        self.last_lidar_clearance = None;
        self.frontiers.clear();
        self.trail.clear();
        self.trail.push(self.pose());
        self.series.clear();
        self.stationary_scans_fused = 0;
        self.last_stationary_fuse_at = None;
        if self.recording_active && !self.session_events.is_empty() {
            self.session_events.push(SessionEvent::ClearMap {
                mono_ms: self.last_stream_mono_ms,
            });
        }
    }

    pub fn clear_recording(&mut self) {
        self.recording_active = false;
        self.recording_started_at = None;
        self.recording_frozen_elapsed_s = 0.0;
        self.recording_scans = 0;
        self.recording_telemetry = 0;
        self.recording_banner = None;
        self.session_events.clear();
        self.last_stream_mono_ms = self.point().decision_ms();
        self.last_recorded_mount = None;
        self.scans_received = 0;
        self.saved_notice = None;
    }

    pub fn save_session(&mut self, dir: &Path) -> Result<PathBuf, String> {
        if !self.has_session_data() {
            return Err("no live scans buffered yet".into());
        }
        let ts = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| d.as_secs());
        let path = dir.join(format!("session-{ts}.ndjson"));
        let record = self.session_record();
        record.save(&path)?;
        let scans = if self.recording_scans > 0 {
            self.recording_scans
        } else {
            self.scans_received
        };
        let msg = format!(
            "Saved {} events ({scans} scans) to {}",
            record.events.len(),
            path.display()
        );
        self.saved_notice = Some(msg);
        Ok(path)
    }

    /// Drain any newly arrived scans/telemetry from the background stream thread
    /// and handle completion of any in-flight supervised single-step move.
    /// Returns `true` if at least one event updated UI state.
    pub fn poll(&mut self, fallback: &Mount) -> bool {
        let centered = SensorRig::Centered.lidar();
        let mut mount = if self.sensor_rig.is_original() {
            fallback
        } else {
            &centered
        };
        self.sync_session_controls(mount);
        self.prune_expired_tactile_obstacles();
        let mut updated = false;

        // Sync live camera toggle (pausing automatically while rover is in standby) and
        // take the freshest decoded JPEG frame from the background stream worker.
        let rover_in_standby = self
            .standby
            .as_ref()
            .is_some_and(LiveStandbyStatus::is_standby);
        let cam_should_run = self.camera_enabled && !rover_in_standby;
        if let Some(cam) = &self.camera_worker {
            cam.enabled.store(cam_should_run, Ordering::Relaxed);
            cam.target_fps
                .store(self.camera_target_fps.clamp(1, 30), Ordering::Relaxed);
            let (frame_opt, err_opt) = if let Ok(mut guard) = cam.slot.lock() {
                (guard.frame.take(), guard.error.take())
            } else {
                (None, None)
            };
            if let Some(frame) = frame_opt {
                updated = true;
                if let Some(prev) = self.last_cam_frame_at {
                    let dt = frame
                        .received_at
                        .saturating_duration_since(prev)
                        .as_secs_f32();
                    if dt > 0.005 {
                        let inst = 1.0 / dt;
                        self.camera_fps = if self.camera_fps <= 0.1 {
                            inst
                        } else {
                            0.8 * self.camera_fps + 0.2 * inst
                        };
                    }
                }
                self.last_cam_frame_at = Some(frame.received_at);
                self.camera_latest = Some(frame);
                self.camera_frame_gen += 1;
                self.camera_error = None;
            } else if let Some(err) = err_opt {
                updated = true;
                self.camera_error = Some(err);
            }
        }
        if !cam_should_run {
            self.camera_fps = 0.0;
        }

        // Drain background diagnostics (/terrain, /status, /devices) without touching the UI thread.
        let mut diag_msgs = Vec::new();
        if let Some(diag) = &self.diagnostics_worker {
            diag.poll_terrain
                .store(self.terrain_poll_enabled, Ordering::Relaxed);
            diag.fast_terrain
                .store(self.terrain_fast_poll, Ordering::Relaxed);
            diag.fast_status.store(
                self.is_actively_moving()
                    || self.motion_diag.lift_latched
                    || self.motion_diag.lift_hold_active,
                Ordering::Relaxed,
            );
            while let Ok(msg) = diag.rx.try_recv() {
                diag_msgs.push(msg);
            }
        }
        if !diag_msgs.is_empty() {
            updated = true;
            for msg in diag_msgs {
                match msg {
                    DiagMsg::Terrain(t) => {
                        self.terrain = Some(*t);
                    }
                    DiagMsg::RearTerrain(t) => {
                        self.rear_terrain = Some(*t);
                    }
                    DiagMsg::Status(st) => {
                        let StatusDiag {
                            host,
                            sensor_rig,
                            camera_geom,
                            depth_mount,
                            rear_depth_mount,
                            standby,
                            roam,
                            teleop_port,
                            acoustic,
                            motion_policy,
                            last_stop_reason,
                            effective_forward_clearance_m,
                            reflex_blocker,
                            motion_fault,
                            motor_stall,
                            lift_latched,
                            lift_hold_active,
                            lift_event_id,
                            pose_uncertain,
                            pose_uncertain_reason,
                            console_connected,
                            console_surface,
                            tactile_obstacles,
                            recent_effectiveness,
                            frame,
                            mono_ms,
                            pi_pose,
                            mut fusion,
                        } = *st;
                        self.note_http_ok();
                        if let Some(rig) = sensor_rig {
                            self.apply_sensor_rig(rig);
                        }
                        // If the server's map epoch advanced (e.g. after POST /map/reset while
                        // airborne scans are suppressed), adopt the new epoch idempotently and
                        // drop stale pre-reset overlays instead of keeping old bumps on screen.
                        if !self.map_reset_pending
                            && let Some(inc) = frame
                        {
                            let should_adopt = self
                                .map_reset_min_frame
                                .is_some_and(|(min_s, min_ep)| inc.0 != min_s || inc.1 >= min_ep)
                                || self.pi_frame.is_some_and(|(cur_s, cur_ep)| {
                                    inc.0 == cur_s && inc.1 > cur_ep
                                });
                            if should_adopt {
                                self.adopt_server_frame(inc, false);
                            }
                        }
                        if self.accepts_http_frame(frame) {
                            if let Some(p) = pi_pose {
                                self.accept_http_pi_pose(p, mono_ms);
                            }
                            if let Some(f) = &mut fusion {
                                f.obs_desktop_pose = Some(self.pose());
                            }
                            // Replace unconditionally (including `None`) so missing or
                            // unavailable snapshots never leave stale hazards on screen.
                            self.fusion = fusion;
                            self.tactile_obstacles = tactile_obstacles;
                        }
                        self.camera_geom_override = camera_geom;
                        self.depth_mount_override = depth_mount;
                        self.rear_depth_mount_override = rear_depth_mount;
                        if standby.is_some() {
                            self.standby = standby;
                        }
                        if let Some(next_roam) = roam {
                            let was_active = self.roam.as_ref().is_some_and(|r| r.active);
                            if was_active
                                && !next_roam.active
                                && let Some(ref reason) = next_roam.last_stop_reason
                            {
                                self.saved_notice = Some(format!(
                                    "Roam finished ({reason} · {:.2} m in {:.1} s)",
                                    next_roam.distance_m, next_roam.elapsed_s
                                ));
                            }
                            self.roam = Some(next_roam);
                        }
                        if let Some(port) = teleop_port
                            && let Some(client) = &self.stage2_client
                            && let Some(desired) =
                                derive_teleop_udp_addr(&client.http_addr, Some(port))
                            && self.teleop_udp.as_ref().map(|u| u.addr.as_str())
                                != Some(desired.as_str())
                        {
                            self.teleop_udp = Some(TeleopUdpClient::spawn(desired));
                        }
                        if let Some(prev) = &mut self.host_health {
                            prev.cpu_pct = host.cpu_pct;
                            prev.cpu_freq_mhz = host.cpu_freq_mhz;
                            prev.cpu_governor = host.cpu_governor;
                            prev.cpu_temp_c = host.cpu_temp_c;
                            prev.fan_rpm = host.fan_rpm;
                            prev.pmic_watts = host.pmic_watts;
                            prev.bus_power_w = host.bus_power_w;
                            prev.ina219_overflow = host.ina219_overflow;
                            prev.esp32_fw = host.esp32_fw;
                            prev.esp32_missed_deadlines = host.esp32_missed_deadlines;
                            prev.stall_mask = host.stall_mask;
                            prev.stalls_total = host.stalls_total;
                            prev.recoveries_left = host.recoveries_left;
                            prev.recoveries_right = host.recoveries_right;
                        } else {
                            self.host_health = Some(host);
                        }
                        if let Some(ac) = acoustic {
                            self.acoustic.health = Some(ac);
                        }
                        if motion_policy.is_some() {
                            self.motion_diag.effectiveness_policy = motion_policy;
                        }
                        self.motion_diag.last_stop_reason = last_stop_reason;
                        self.motion_diag.status_received_at = Some(Instant::now());
                        self.motion_diag.effective_forward_clearance_m =
                            effective_forward_clearance_m;
                        self.motion_diag.reflex_blocker = reflex_blocker;
                        self.motion_diag.motion_fault = motion_fault;
                        self.motion_diag.motor_stall = motor_stall;
                        self.motion_diag.lift_latched = lift_latched;
                        self.motion_diag.lift_hold_active = lift_hold_active;
                        self.motion_diag.lift_event_id = lift_event_id;
                        self.motion_diag.pose_uncertain = pose_uncertain;
                        self.motion_diag.pose_uncertain_reason = pose_uncertain_reason;
                        self.motion_diag.console_connected = console_connected;
                        self.motion_diag.console_surface = console_surface;
                        for ev in recent_effectiveness {
                            self.motion_diag.push_effectiveness(ev);
                        }
                        // B3/B5: Consume server `lift_latched` AND `lift_hold_active` from
                        // diagnostics so a missed stream event during a network hiccup still
                        // disarms Desktop without sending /stop.
                        if (lift_latched || lift_hold_active)
                            && (self.step_armed
                                || self.active_glide.is_some()
                                || self.live_drive_active
                                || self.auto_steps_remaining > 0)
                        {
                            let msg = if lift_latched {
                                let id_suffix = lift_event_id
                                    .map(|id| format!(" (#{id})"))
                                    .unwrap_or_default();
                                format!(
                                    "Halted by latched server LIFT cutout{id_suffix} — controls disarmed"
                                )
                            } else {
                                "Halted by server LIFT hold — controls disarmed".to_owned()
                            };
                            self.disarm_console_motion(msg, false);
                        }
                    }
                    DiagMsg::Devices {
                        healthy,
                        checks,
                        warnings,
                        errors,
                        acoustic,
                    } => {
                        self.note_http_ok();
                        let h = self.host_health.get_or_insert_with(LiveHostHealth::default);
                        h.healthy = Some(healthy);
                        h.checks = checks;
                        h.warnings = warnings;
                        h.errors = errors;
                        if let Some(ac) = acoustic {
                            self.acoustic.health = Some(ac);
                        }
                    }
                }
            }
        }

        // Drain isolated display mirror snapshots (/oled, /console) and page-switch notices.
        let mut display_msgs = Vec::new();
        if let Some(dw) = &self.displays_worker {
            dw.poll_displays
                .store(self.displays_poll_enabled, Ordering::Relaxed);
            while let Ok(msg) = dw.rx.try_recv() {
                display_msgs.push(msg);
            }
        }
        if let Some(cw) = &self.console_cmd_worker {
            while let Ok(msg) = cw.rx.try_recv() {
                display_msgs.push(msg);
            }
        }
        if !display_msgs.is_empty() {
            updated = true;
            for msg in display_msgs {
                match msg {
                    DisplayMsg::Oled(o) => {
                        self.oled_display = Some(*o);
                    }
                    DisplayMsg::Console(c) => {
                        self.console_display = Some(*c);
                    }
                    DisplayMsg::Notice(msg) => {
                        self.saved_notice = Some(msg);
                    }
                }
            }
        }

        // Drain async low-latency UDP teleop feedback.
        if let Some(udp) = &self.teleop_udp {
            while let Ok(st) = udp.rx.try_recv() {
                updated = true;
                self.teleop_status = st;
            }
        }

        let mut s2_replies = Vec::new();
        if let Some(client) = &self.stage2_client {
            while let Ok(rep) = client.rx.try_recv() {
                s2_replies.push(rep);
            }
        }
        updated |= !s2_replies.is_empty();
        for rep in s2_replies {
            match rep {
                Stage2Reply::Probed {
                    http_addr,
                    motion_enabled,
                    pan_deg,
                    tilt_deg,
                } => {
                    self.stage2_motion_enabled = motion_enabled;
                    self.note_http_ok();
                    if self.has_gimbal() {
                        self.gimbal_pan_deg = pan_deg;
                        self.gimbal_tilt_deg = tilt_deg;
                    } else {
                        self.gimbal_pan_deg = 0.0;
                        self.gimbal_tilt_deg = 0.0;
                    }
                    if let Some(client) = &self.stage2_client {
                        let _ = client.tx.send(Stage2Cmd::FetchLandmarks);
                        self.last_landmarks_poll = Some(Instant::now());
                    }
                    if motion_enabled {
                        self.live_slam_enabled = true;
                        self.saved_notice =
                            Some(format!("Stage 2 motion supervisor online ({http_addr})"));
                    }
                }
                Stage2Reply::StepAccepted { step_id, move_spec } => {
                    self.stage2_active_step = Some((step_id, move_spec));
                }
                Stage2Reply::StepRejected { move_spec, error } => {
                    self.stage2_active_step = None;
                    self.click_waypoint_world = None;
                    if let Some(prev) = self.pre_step_integrate_map.take() {
                        self.integrate_map = prev;
                    }
                    if self.auto_steps_remaining > 0 {
                        self.auto_steps_remaining = 0;
                        self.auto_step_cooldown_until = None;
                    }
                    self.saved_notice = Some(format!("Step `{move_spec}` rejected: {error}"));
                }
                Stage2Reply::RoamUpdated(st) => {
                    if !st.active
                        && let Some(ref reason) = st.last_stop_reason
                    {
                        self.saved_notice = Some(format!(
                            "Roam finished ({reason} · {:.2} m in {:.1} s)",
                            st.distance_m, st.elapsed_s
                        ));
                    } else if st.active {
                        self.saved_notice = Some(format!(
                            "Onboard Drive Around active ({} · {:.0}s)",
                            st.mode,
                            st.duration_s.unwrap_or(30.0)
                        ));
                    }
                    self.roam = Some(st);
                }
                Stage2Reply::RoamRejected(error) => {
                    if let Some(r) = &mut self.roam {
                        r.active = false;
                        r.escaping = false;
                        r.target_xy = None;
                    }
                    self.saved_notice = Some(format!("Drive Around rejected: {error}"));
                }
                Stage2Reply::Notice(msg) => {
                    self.saved_notice = Some(msg);
                }
                Stage2Reply::ServerMapReset {
                    ok,
                    keep_landmarks,
                    new_frame,
                    dispatched_frame,
                    message,
                } => {
                    self.map_reset_pending = false;
                    self.saved_notice = Some(message);
                    if ok {
                        self.note_http_ok();
                        self.pending_reset_backup = None;
                        let target_frame = new_frame
                            .or_else(|| dispatched_frame.map(|(s, ep)| (s, ep.saturating_add(1))));
                        if let Some(frame) = target_frame {
                            self.adopt_server_frame(frame, !keep_landmarks);
                        } else {
                            self.clear_map();
                            self.tracked_low_obstacles.clear();
                            self.tactile_obstacles.clear();
                            self.fusion = None;
                            self.teleop_status = LiveTeleopStatus::default();
                            self.motion_diag.effective_forward_clearance_m = None;
                            self.motion_diag.reflex_blocker = None;
                            if !keep_landmarks {
                                self.landmarks.clear();
                            }
                            if let Some(client) = &self.stage2_client {
                                let _ = client.tx.send(Stage2Cmd::FetchLandmarks);
                            }
                        }
                    } else {
                        self.restore_pending_reset_backup();
                    }
                }
                Stage2Reply::LastTrace { label, json } => {
                    self.captured_step_reports.push((label, json));
                }
                Stage2Reply::Landmarks {
                    frame,
                    mono_ms,
                    pi_pose,
                    landmarks,
                    tracked_low_obstacles,
                } => {
                    self.note_http_ok();
                    if self.accepts_http_frame(frame) {
                        if let Some(p) = pi_pose {
                            self.accept_http_pi_pose(p, mono_ms);
                        }
                        self.landmarks = landmarks;
                        self.tracked_low_obstacles = tracked_low_obstacles;
                    }
                }
                Stage2Reply::RefreshDiagnostics => {
                    self.request_diagnostics_refresh();
                }
            }
        }
        if self.is_connected()
            && let Some(client) = &self.stage2_client
            && self
                .last_landmarks_poll
                .is_none_or(|t| t.elapsed() >= LIVE_LANDMARKS_POLL_INTERVAL)
        {
            self.last_landmarks_poll = Some(Instant::now());
            let _ = client.tx.send(Stage2Cmd::FetchLandmarks);
        }

        let mut pending = Vec::new();
        if let Some(worker) = &self.worker {
            while let Ok(msg) = worker.rx.try_recv() {
                pending.push(msg);
            }
        }
        updated |= !pending.is_empty();
        // If Wayland or a brief stall let multiple 10 Hz scans queue up, process all
        // telemetry/status/motion messages in order, but only run heavy SLAM scan matching
        // on the newest scan so returning to the window never locks the UI thread.
        let mut total_scans = 0usize;
        let mut last_scan_idx = None;
        for (idx, msg) in pending.iter().enumerate() {
            if matches!(msg, WorkerMsg::Scan { .. }) {
                total_scans += 1;
                last_scan_idx = Some(idx);
            }
        }
        let mut ended = false;
        let mut completed_stage2_steps = Vec::new();
        for (msg_idx, msg) in pending.into_iter().enumerate() {
            match msg {
                WorkerMsg::Status(st) => {
                    if let LiveStatus::Streaming(src) = &st {
                        let was_connecting = matches!(self.status, LiveStatus::Connecting);
                        self.stream_source = src.clone();
                        self.stream_clock = StreamClock::default();
                        self.clear_reflex_evidence();
                        if was_connecting && let Some(client) = &self.stage2_client {
                            let _ = client.tx.send(Stage2Cmd::Probe);
                        }
                    }
                    if matches!(st, LiveStatus::Disconnected | LiveStatus::Error(_)) {
                        ended = true;
                    }
                    self.status = st;
                }
                WorkerMsg::Power(p) => {
                    self.power = Some(p);
                }
                WorkerMsg::Motion(step) => {
                    completed_stage2_steps.push(step);
                    self.request_diagnostics_refresh();
                }
                WorkerMsg::Effectiveness(ev) => {
                    self.motion_diag.push_effectiveness(ev);
                    self.request_diagnostics_refresh();
                }
                WorkerMsg::ConsoleStop {
                    reason,
                    send_stop_http,
                    lift_latched,
                    lift_hold_active,
                    lift_event_id,
                    pose_uncertain,
                } => {
                    if let Some(latched) = lift_latched {
                        self.motion_diag.lift_latched = latched;
                    }
                    if let Some(hold) = lift_hold_active {
                        self.motion_diag.lift_hold_active = hold;
                    }
                    if lift_event_id.is_some() {
                        self.motion_diag.lift_event_id = lift_event_id;
                    }
                    if let Some(uncertain) = pose_uncertain {
                        self.motion_diag.pose_uncertain = uncertain;
                        if uncertain && self.motion_diag.pose_uncertain_reason.is_none() {
                            self.motion_diag.pose_uncertain_reason =
                                Some("console_lift".to_owned());
                        }
                    }
                    self.disarm_console_motion(reason, send_stop_http);
                    self.request_diagnostics_refresh();
                }
                WorkerMsg::RefreshDiagnostics => {
                    self.request_diagnostics_refresh();
                }
                WorkerMsg::Acoustic {
                    mono_ms,
                    sensor,
                    seq,
                    captured_ms,
                    valid,
                    features,
                    delta_rms_db,
                    delta_low_db,
                    delta_mid_db,
                    delta_hi_db,
                    transient,
                } => {
                    let now = Instant::now();
                    let is_transient = transient.unwrap_or(false);
                    self.acoustic.sensor = sensor;
                    self.acoustic.seq = seq;
                    self.acoustic.captured_ms = captured_ms;
                    self.acoustic.mono_ms = mono_ms;
                    self.acoustic.valid = valid;
                    self.acoustic.delta_rms_db = delta_rms_db;
                    self.acoustic.delta_low_db = delta_low_db;
                    self.acoustic.delta_mid_db = delta_mid_db;
                    self.acoustic.delta_hi_db = delta_hi_db;
                    self.acoustic.transient = is_transient;
                    self.acoustic.frames_received += 1;
                    if features.clipped {
                        self.acoustic.clipped_received += 1;
                    }
                    if !valid {
                        self.acoustic.invalid_received += 1;
                    }
                    self.acoustic.last_received_at = Some(now);
                    if is_transient {
                        self.acoustic.last_transient_at = Some(now);
                    }
                    self.acoustic.history.push_back(LiveAcousticPoint {
                        mono_ms,
                        rms_dbfs: features.rms_dbfs,
                        spectral_flux: features.spectral_flux,
                        delta_rms_db,
                        transient: is_transient,
                        valid,
                        clipped: features.clipped,
                    });
                    while self.acoustic.history.len() > LIVE_ACOUSTIC_HISTORY_LEN {
                        self.acoustic.history.pop_front();
                    }
                    self.acoustic.features = Some(features);
                }
                WorkerMsg::Telemetry { mut tel, raw_esp32 } => {
                    let last_ms = self.last_stream_mono_ms.max(self.point().decision_ms());
                    tel.mono_ms = self.stream_clock.time(tel.mono_ms, last_ms);
                    self.ensure_session_meta(mount);
                    self.sync_session_controls(mount);
                    self.last_stream_mono_ms = self.last_stream_mono_ms.max(tel.mono_ms);
                    let prior = self.pose();
                    let (imu, device_seq) = Imu::from_packet(tel.gz_raw, raw_esp32.as_deref())
                        .unwrap_or_else(|_| (Imu::gyro_only(tel.gz_raw), None));
                    let wheels = Wheels {
                        l_mps: tel.l_mps,
                        r_mps: tel.r_mps,
                        odl_cm: tel.odl_cm,
                        odr_cm: tel.odr_cm,
                        el_ticks: tel.el_ticks,
                        er_ticks: tel.er_ticks,
                        device_seq,
                    };
                    if let Err(e) = self.perception.receive_telemetry(tel.mono_ms, imu, wheels) {
                        self.saved_notice = Some(format!("Telemetry rejected: {e}"));
                        continue;
                    }
                    self.last_tel_received_at = Some(Instant::now());
                    self.telemetry = Some(tel);
                    if !self.perception.point().stationary() {
                        self.stationary_scans_fused = 0;
                        self.last_stationary_fuse_at = None;
                    }
                    if !self.live_slam_enabled && self.pose() != prior {
                        self.perception.correct_pose(prior).expect("known pose");
                    }
                    if self.recording_active {
                        self.ensure_session_meta(mount);
                        self.sync_session_controls(mount);
                        self.session_events
                            .push(SessionEvent::Telemetry(SessionTelemetry {
                                mono_ms: tel.mono_ms,
                                v_volts: tel.v_volts,
                                pan_deg: tel.pan_deg,
                                tilt_deg: tel.tilt_deg,
                                odl_cm: tel.odl_cm,
                                odr_cm: tel.odr_cm,
                                l_mps: tel.l_mps,
                                r_mps: tel.r_mps,
                                gz_raw: tel.gz_raw,
                                raw_esp32,
                            }));
                        self.recording_telemetry = self.recording_telemetry.saturating_add(1);
                    }
                }
                WorkerMsg::Scan {
                    rig,
                    seq,
                    mono_ms,
                    crc_errors,
                    raw,
                    samples,
                    perception,
                } => {
                    let last_ms = self.last_stream_mono_ms.max(self.point().decision_ms());
                    let mono_ms = self.stream_clock.time(mono_ms, last_ms);
                    let Ok(next) = self.perception.next_sequence(LIDAR) else {
                        self.saved_notice = Some("Scan sequence exhausted".into());
                        continue;
                    };
                    let first_on_connection = self.stream_clock.seq_offset.is_none();
                    let seq = self.stream_clock.sequence(seq, next - 1);
                    if seq < next || self.point().scan().is_some_and(|s| mono_ms < s.captured_ms) {
                        self.saved_notice = Some("Repeated or late scan dropped".into());
                        continue;
                    }
                    self.apply_sensor_rig(rig);
                    mount = if rig.is_original() {
                        fallback
                    } else {
                        &centered
                    };
                    self.ensure_session_meta(mount);
                    self.last_stream_mono_ms = self.last_stream_mono_ms.max(mono_ms);
                    self.scans_received = seq;
                    self.crc_errors = crc_errors;

                    // A Pi decision needs no local matching. Keep every integrated
                    // sweep, including those received while the UI was busy.
                    if first_on_connection
                        && perception.is_some()
                        && self.point().scan().is_none()
                        && *mount == rig.lidar()
                    {
                        self.live_slam_enabled = true;
                    }
                    if first_on_connection && perception.is_none() {
                        self.pi_frame = None;
                    }
                    let follow = self.live_slam_enabled && *mount == rig.lidar();
                    let estimate = perception.filter(|_| follow);
                    if follow && self.pi_frame.is_some() && estimate.is_none() {
                        // A rejected scan is still sent to Reflex, but must not seed a
                        // second estimate or refresh Desktop's motion freshness clock.
                        self.saved_notice = Some("Missing Pi estimate for scan".into());
                        continue;
                    }
                    let skip_backlog_scan = estimate.is_none()
                        && total_scans > SCAN_BACKLOG_COALESCE_THRESHOLD
                        && Some(msg_idx) != last_scan_idx;
                    if skip_backlog_scan {
                        if self.recording_active {
                            let saved_integrate = self.integrate_map;
                            self.integrate_map = false;
                            self.sync_session_controls(mount);
                            self.integrate_map = saved_integrate;
                            self.session_events
                                .push(SessionRecord::scan_event(seq, mono_ms, crc_errors, &raw));
                            self.recording_scans = self.recording_scans.saturating_add(1);
                        }
                        continue;
                    }

                    let (mode, count_idle) = if let Some(est) = estimate {
                        let scan_frame = (est.started_unix_s, est.map_epoch);
                        if !self.accepts_pi_frame(scan_frame) {
                            continue;
                        }
                        self.enter_pi_frame(est);
                        (
                            ScanMode::Known {
                                pose: est.pose,
                                integrate: est.integrated && self.integrate_map,
                            },
                            false,
                        )
                    } else {
                        self.pi_frame = None;
                        self.session_scan_mode()
                    };
                    let update = self.receive_scan(seq, mono_ms, mount, samples, mode);
                    let fused_update = match update {
                        Ok(result) => result,
                        Err(e) => {
                            self.saved_notice = Some(format!("Scan rejected: {e}"));
                            continue;
                        }
                    };
                    self.last_scan_received_at = Some(Instant::now());
                    self.last_lidar_clearance = Some(evaluate_ld19_scan_on(&raw, rig).0);
                    if count_idle {
                        self.last_stationary_fuse_at = Some(Instant::now());
                        self.last_stationary_pose = self.pose();
                        if fused_update.is_some() {
                            self.stationary_scans_fused =
                                self.stationary_scans_fused.saturating_add(1);
                        }
                    }

                    // Record exact pose, mount, and actual fusion decision BEFORE the scan event
                    // so replaying the saved `.ndjson` reproduces the live map bit-for-bit.
                    if self.recording_active {
                        let saved_integrate = self.integrate_map;
                        self.integrate_map = fused_update.is_some();
                        self.sync_session_controls(mount);
                        self.integrate_map = saved_integrate;
                        self.session_events
                            .push(SessionRecord::scan_event(seq, mono_ms, crc_errors, &raw));
                        self.recording_scans = self.recording_scans.saturating_add(1);
                    }

                    if let Some(last_scan) = fused_update {
                        self.record_integration(seq, mono_ms, last_scan);
                    }
                }
            }
        }
        if ended {
            self.worker = None;
            self.stage2_client = None;
            self.teleop_udp = None;
            self.camera_worker = None;
            self.diagnostics_worker = None;
            self.displays_worker = None;
            self.console_cmd_worker = None;
            self.power = None;
            self.telemetry = None;
            self.oled_display = None;
            self.console_display = None;
            self.stage2_motion_enabled = false;
            self.last_http_ok_at = None;
            self.last_probe_retry_at = None;
            self.connection_seq = self.connection_seq.wrapping_add(1);
            self.map_reset_pending = false;
            self.restore_pending_reset_backup();
            self.clear_reflex_evidence();
            self.step_armed = false;
        }
        for s2_step in completed_stage2_steps {
            if let Some(next_id) = s2_step.replaced_by_step_id {
                let next_move = s2_step
                    .replaced_by_move
                    .clone()
                    .unwrap_or_else(|| format!("replan #{next_id}"));
                self.stage2_active_step = Some((next_id, next_move.clone()));
                self.saved_notice = Some(format!(
                    "Step #{} {} -> replanned as #{next_id} (`{next_move}`)",
                    s2_step.step_id,
                    s2_step.stop_reason.as_str()
                ));
                continue;
            }
            self.stage2_active_step = None;
            self.pre_step_integrate_map = None;
            self.click_waypoint_world = None;
            let post_raw = s2_step.post_scan_hex.as_deref().and_then(hex_decode);
            let post_samples = post_raw
                .as_deref()
                .map(|raw| {
                    ld19::decode(raw)
                        .frames
                        .into_iter()
                        .flat_map(|f| f.samples)
                        .collect()
                })
                .unwrap_or_default();
            let label = format!(
                "live #{}: {}",
                self.captured_step_reports.len() + 1,
                s2_step.move_spec
            );
            if let Some(client) = &self.stage2_client {
                let _ = client.tx.send(Stage2Cmd::FetchLastTrace { label });
            }
            self.finish_supervised_step(s2_step, post_raw, post_samples, mount);
        }
        if !self.is_stepping()
            && self.auto_steps_remaining > 0
            && self
                .auto_step_cooldown_until
                .is_none_or(|deadline| Instant::now() >= deadline)
        {
            self.auto_step_cooldown_until = None;
            updated = true;
            if let Some(next_spec) = self.plan_next_auto_step(self.auto_step_policy, mount) {
                if let Err(err) = self.start_supervised_step(next_spec) {
                    self.auto_steps_remaining = 0;
                    self.saved_notice = Some(format!("Auto-Step stopped: {err}"));
                }
            } else {
                self.auto_steps_remaining = 0;
                self.saved_notice =
                    Some("Auto-Step tour complete: no reachable frontier viewpoints left".into());
            }
        }
        // Step active smooth pure-pursuit waypoint arc glide at ~12.5 Hz (renewing 200 ms Stage 2 lease).
        if self.active_glide.is_some() {
            updated |= self.tick_active_glide(mount);
        }
        updated
    }

    fn tick_active_glide(&mut self, mount: &Mount) -> bool {
        if !self.step_armed || !self.stage2_motion_enabled {
            self.active_glide = None;
            if let Some(client) = &self.stage2_client {
                let _ = client.tx.send(Stage2Cmd::Stop);
            }
            return true;
        }
        let now = Instant::now();
        let in_cooldown = self
            .active_glide
            .as_ref()
            .and_then(|g| g.cooldown_until)
            .is_some_and(|until| now < until);
        if in_cooldown {
            return false;
        }
        let waiting_for_next = self
            .active_glide
            .as_ref()
            .is_some_and(|g| g.cooldown_until.is_some());
        if waiting_for_next {
            let (remaining, policy) = {
                let g = self.active_glide.as_ref().unwrap();
                (g.explore_remaining, g.policy)
            };
            let views = recommend_views(self.grid(), self.pose(), mount, policy);
            if let Some(cand) = views.first().filter(|c| !c.path.is_empty()) {
                let label = format!("Smooth Explore -> {} ({remaining} left)", cand.id);
                self.saved_notice =
                    Some(format!("{label} ({:.2} m curved path)...", cand.travel_m));
                self.active_glide = Some(ActiveGlide {
                    follower: ArcFollower::new(cand.path.clone(), Some(cand.pose.heading_deg)),
                    label,
                    explore_remaining: remaining,
                    policy,
                    started_at: now,
                    last_drive_sent: None,
                    cooldown_until: None,
                });
            } else {
                self.active_glide = None;
                self.saved_notice =
                    Some("Smooth Explore complete: no reachable frontier viewpoints left".into());
            }
            return true;
        }

        // Enforce wall-clock freshness of incoming telemetry and LiDAR before renewing any
        // host-side /drive lease so a frozen incoming stream can never keep commanding motion.
        let tel_stale = self
            .last_tel_received_at
            .is_none_or(|t| now.saturating_duration_since(t) > GLIDE_MAX_TELEMETRY_STALE);
        let scan_stale = self
            .last_scan_received_at
            .is_none_or(|s| now.saturating_duration_since(s) > GLIDE_MAX_SCAN_STALE);
        if tel_stale || scan_stale {
            if let Some(client) = &self.stage2_client {
                let _ = client.tx.send(Stage2Cmd::Stop);
            }
            let label = self
                .active_glide
                .take()
                .map_or_else(|| "Glide".to_owned(), |g| g.label);
            let why = if tel_stale && scan_stale {
                "telemetry and LiDAR stream stale"
            } else if tel_stale {
                "telemetry stream stale"
            } else {
                "LiDAR stream stale"
            };
            self.saved_notice = Some(format!("{label} halted: incoming {why}"));
            return true;
        }

        let due = self
            .active_glide
            .as_ref()
            .and_then(|g| g.last_drive_sent)
            .is_none_or(|prev| prev.elapsed() >= Duration::from_millis(80));
        if !due {
            return false;
        }

        let clr = self
            .last_lidar_clearance
            .and_then(|c| c.forward_clearance_m);
        let veto = self.last_lidar_clearance.is_some_and(|c| c.reflex_veto);
        let pose = self.pose();
        // Drive ArcFollower's stall timer on host monotonic wall-clock instead of stream mono_ms
        // so a stalled remote timestamp cannot disable stall detection.
        let wall_ms = self.active_glide.as_ref().map_or(0, |g| {
            now.saturating_duration_since(g.started_at).as_millis() as u64
        });
        let cmd = self
            .active_glide
            .as_mut()
            .unwrap()
            .follower
            .step(wall_ms, pose, clr, veto);

        match cmd {
            ArcCommand::Drive { v_mps, omega_rps } => {
                if let Some(g) = &mut self.active_glide {
                    g.last_drive_sent = Some(now);
                }
                if let Some(client) = &self.stage2_client {
                    let _ = client.tx.send(Stage2Cmd::Drive {
                        v_mps,
                        omega_rps,
                        lease_ms: 200,
                        allow_reverse: false,
                        soft_wall: false,
                        issued_at: now,
                        motion_gen: client.motion_gen.load(Ordering::Acquire),
                    });
                }
                true
            }
            ArcCommand::Arrived => {
                if let Some(client) = &self.stage2_client {
                    let _ = client.tx.send(Stage2Cmd::Stop);
                }
                let mut done_notice = "Glide arrived".to_owned();
                if let Some(g) = &mut self.active_glide {
                    if g.explore_remaining > 1 {
                        g.explore_remaining -= 1;
                        g.cooldown_until = Some(now + Duration::from_millis(450));
                        done_notice = format!(
                            "Waypoint arrived · Smooth Explore ({} left)...",
                            g.explore_remaining
                        );
                    } else {
                        done_notice = format!("{} complete", g.label);
                        self.active_glide = None;
                    }
                }
                self.saved_notice = Some(done_notice);
                true
            }
            ArcCommand::Blocked(reason) => {
                if let Some(client) = &self.stage2_client {
                    let _ = client.tx.send(Stage2Cmd::Stop);
                }
                let label = self
                    .active_glide
                    .take()
                    .map_or_else(|| "Glide".to_owned(), |g| g.label);
                self.saved_notice = Some(format!("{label} halted: {reason}"));
                true
            }
        }
    }

    fn finish_supervised_step(
        &mut self,
        done: Stage2CompletedStep,
        post_raw: Option<Vec<u8>>,
        post_samples: Vec<Sample>,
        mount: &Mount,
    ) {
        let in_tour = self.auto_steps_remaining > 0;
        let mut notice = format!(
            "Step `{}` -> {} ({} drives{})",
            done.move_spec,
            done.stop_reason.as_str(),
            done.drive_writes,
            if done.settled_at_rest {
                ""
            } else {
                ", NOT settled"
            }
        );
        let has_post_scan = !post_samples.is_empty();
        let align_required = self.grid().counts().occupied >= 8;
        let mut align_accepted = false;

        if has_post_scan {
            if align_required {
                let m = match_scan_to_grid(
                    self.grid(),
                    mount,
                    &post_samples,
                    self.pose(),
                    SearchWindow::wide_turn(),
                );
                align_accepted = m.accepted;
                if m.accepted {
                    self.set_pose_with_label(m.pose, format!("After {}", done.move_spec));
                    notice.push_str(&format!(
                        " · aligned Δ{:.1} cm, {:+.1}° ({:.0}% inliers)",
                        m.delta_xy_m * 100.0,
                        m.delta_deg,
                        m.inlier_ratio * 100.0
                    ));
                } else {
                    notice.push_str(&format!(
                        " · align rejected ({:.0}% inliers; map not fused)",
                        m.inlier_ratio * 100.0
                    ));
                }
            }

            // Record stationary post-step scan & telemetry; fuse into belief grid only
            // when rest and (if prior map exists) scan alignment are verified.
            let can_fuse = done.settled_at_rest && (!align_required || align_accepted);
            self.integrate_map = can_fuse;
            if self.recording_active {
                self.ensure_session_meta(mount);
                self.sync_session_controls(mount);
            }
            self.last_stream_mono_ms += 100;
            if self.recording_active
                && let Some(tel) = self.telemetry
            {
                self.session_events
                    .push(SessionEvent::Telemetry(SessionTelemetry {
                        mono_ms: self.last_stream_mono_ms,
                        v_volts: tel.v_volts,
                        pan_deg: tel.pan_deg,
                        tilt_deg: tel.tilt_deg,
                        odl_cm: tel.odl_cm,
                        odr_cm: tel.odr_cm,
                        l_mps: tel.l_mps,
                        r_mps: tel.r_mps,
                        gz_raw: tel.gz_raw,
                        raw_esp32: None,
                    }));
                self.recording_telemetry = self.recording_telemetry.saturating_add(1);
            }
            if let Some(raw) = post_raw {
                self.scans_received += 1;
                if self.recording_active {
                    self.session_events.push(SessionRecord::scan_event(
                        self.scans_received,
                        self.last_stream_mono_ms,
                        0,
                        &raw,
                    ));
                    self.recording_scans = self.recording_scans.saturating_add(1);
                }
            }
            let post = self.perception.next_sequence(LIDAR).and_then(|seq| {
                self.receive_scan(
                    seq,
                    self.last_stream_mono_ms,
                    mount,
                    post_samples,
                    ScanMode::Known {
                        pose: self.pose(),
                        integrate: can_fuse,
                    },
                )
            });
            if let Err(e) = &post {
                notice.push_str(&format!(" · post-scan rejected: {e}"));
            }
            if let Ok(Some(last_scan)) = post {
                self.stationary_scans_fused = 0;
                self.last_stationary_fuse_at = None;
                self.record_integration(self.scans_received, self.last_stream_mono_ms, last_scan);
            }
        }

        if in_tour {
            match can_continue_auto_step(
                done.stop_reason.as_str(),
                done.settled_at_rest,
                has_post_scan,
                align_required,
                align_accepted,
            ) {
                Ok(()) => {
                    self.auto_steps_remaining = self.auto_steps_remaining.saturating_sub(1);
                    if self.auto_steps_remaining > 0 {
                        self.auto_step_cooldown_until =
                            Some(Instant::now() + Duration::from_millis(650));
                        notice.push_str(&format!(
                            " · Auto-Step ({} left)",
                            self.auto_steps_remaining
                        ));
                    } else {
                        notice.push_str(" · Auto-Step tour complete");
                    }
                }
                Err(halt_reason) => {
                    self.auto_steps_remaining = 0;
                    self.auto_step_cooldown_until = None;
                    notice.push_str(&format!(" · Auto-Step halted ({halt_reason})"));
                }
            }
        }
        self.saved_notice = Some(notice);
    }
}

impl Default for LiveRoverState {
    fn default() -> Self {
        Self::new(3.5, DEFAULT_CELL_M, None)
    }
}

fn process_ndjson_line(line: &str, tx: &Sender<WorkerMsg>) {
    let trimmed = line.trim();
    if trimmed.is_empty() {
        return;
    }
    let Ok(event) = serde_json::from_str::<StreamEvent>(trimmed) else {
        return;
    };
    match event {
        StreamEvent::Hello { source, .. } => {
            let _ = tx.send(WorkerMsg::Status(LiveStatus::Streaming(source)));
        }
        // A failed servo read supplies no fresh pose or wheel data.
        StreamEvent::ServoError { .. } => {}
        StreamEvent::Scan {
            rig,
            seq,
            mono_ms,
            crc_errors,
            raw_hex,
            perception,
            airborne,
        } => {
            // B4: Never feed airborne mid-air scans into Desktop's local SLAM map or motion
            // freshness / clearance clocks.
            if airborne {
                return;
            }
            if let Some(raw) = hex_decode(&raw_hex) {
                let rec = ld19::decode(&raw);
                let samples: Vec<Sample> = rec.frames.into_iter().flat_map(|f| f.samples).collect();
                if !samples.is_empty() {
                    let _ = tx.send(WorkerMsg::Scan {
                        rig,
                        seq,
                        mono_ms,
                        crc_errors,
                        raw,
                        samples,
                        perception,
                    });
                }
            }
        }
        StreamEvent::Power {
            mono_ms,
            state,
            level,
            tether_state,
            v_volts,
            ema_v,
            dv_dt_v_per_min,
            soc_pct,
            remaining_wh,
            remaining_minutes,
            remaining_to_low_minutes,
            ema_load_w,
            soc_calibrated,
            charge_alert_soc_pct,
            charge_alert_reached,
            recent_event,
        } => {
            let _ = tx.send(WorkerMsg::Power(LivePowerStatus {
                mono_ms,
                state,
                level,
                tether_state,
                v_volts,
                ema_v,
                dv_dt_v_per_min,
                soc_pct,
                remaining_wh,
                remaining_minutes,
                remaining_to_low_minutes,
                ema_load_w,
                soc_calibrated,
                charge_alert_soc_pct,
                charge_alert_reached,
                recent_event,
            }));
        }
        StreamEvent::Motion { step, .. } => {
            let _ = tx.send(WorkerMsg::Motion(step));
        }
        StreamEvent::Effectiveness { event, .. } => {
            let _ = tx.send(WorkerMsg::Effectiveness(event));
        }
        StreamEvent::Console { event, .. } => {
            if event.kind == "action"
                && event.detail.get("accepted").and_then(|v| v.as_bool()) == Some(true)
                && let Some(act) = event.detail.get("act").and_then(|v| v.as_str())
                && matches!(act, "stop" | "power_off")
            {
                let reason = if act == "power_off" {
                    "Halted by console POWER OFF — controls disarmed".to_owned()
                } else {
                    "Halted by console STOP — controls disarmed".to_owned()
                };
                let _ = tx.send(WorkerMsg::ConsoleStop {
                    reason,
                    send_stop_http: true,
                    lift_latched: None,
                    lift_hold_active: None,
                    lift_event_id: None,
                    pose_uncertain: None,
                });
            } else if event.kind == "lift"
                && event
                    .detail
                    .get("cutout_triggered")
                    .and_then(|v| v.as_bool())
                    == Some(true)
            {
                let lift_latched = event
                    .detail
                    .get("lift_latched")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);
                let lift_event_id = event.detail.get("lift_event_id").and_then(|v| v.as_u64());
                let pose_uncertain = event
                    .detail
                    .get("pose_uncertain")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(true);
                // Disarm client-side motion drivers without sending POST /stop so a latched
                // lift cutout in moused stays latched until explicit human acknowledgement.
                let _ = tx.send(WorkerMsg::ConsoleStop {
                    reason: "Halted by console LIFT cutout — controls disarmed".to_owned(),
                    send_stop_http: false,
                    lift_latched: Some(lift_latched),
                    lift_hold_active: Some(true),
                    lift_event_id,
                    pose_uncertain: Some(pose_uncertain),
                });
            } else if event.kind == "bump"
                && event
                    .detail
                    .get("reflex_triggered")
                    .and_then(|v| v.as_bool())
                    == Some(true)
                && event.detail.get("roam_escaping").and_then(|v| v.as_bool()) != Some(true)
            {
                // Cancel Desktop glides/manual drive on physical bump without interfering
                // with server-side Cruise escape maneuvers.
                let _ = tx.send(WorkerMsg::ConsoleStop {
                    reason: "Halted by tactile BUMP reflex — controls disarmed".to_owned(),
                    send_stop_http: false,
                    lift_latched: None,
                    lift_hold_active: None,
                    lift_event_id: None,
                    pose_uncertain: None,
                });
            } else if event.kind == "bump"
                && event
                    .detail
                    .get("obstacle_marked")
                    .and_then(|v| v.as_bool())
                    == Some(true)
            {
                let _ = tx.send(WorkerMsg::RefreshDiagnostics);
            }
        }
        StreamEvent::Acoustic {
            mono_ms,
            sensor,
            seq,
            captured_ms,
            valid,
            features,
            delta_rms_db,
            delta_low_db,
            delta_mid_db,
            delta_hi_db,
            transient,
        } => {
            let _ = tx.send(WorkerMsg::Acoustic {
                mono_ms,
                sensor,
                seq,
                captured_ms,
                valid,
                features,
                delta_rms_db,
                delta_low_db,
                delta_mid_db,
                delta_hi_db,
                transient,
            });
        }
        StreamEvent::Telemetry {
            mono_ms,
            v_volts,
            pan_deg,
            tilt_deg,
            odl_cm,
            odr_cm,
            el_ticks,
            er_ticks,
            l_mps,
            r_mps,
            gz_raw,
            raw_esp32,
        } => {
            let _ = tx.send(WorkerMsg::Telemetry {
                tel: LiveTelemetry {
                    mono_ms,
                    v_volts,
                    pan_deg,
                    tilt_deg,
                    odl_cm,
                    odr_cm,
                    el_ticks,
                    er_ticks,
                    l_mps,
                    r_mps,
                    gz_raw,
                },
                raw_esp32,
            });
        }
    }
}

fn sleep_interruptible(stop: &AtomicBool, total: Duration) {
    let mut rem = total;
    let slice = Duration::from_millis(80);
    while !rem.is_zero() && !stop.load(Ordering::Relaxed) {
        let step = rem.min(slice);
        thread::sleep(step);
        rem = rem.saturating_sub(step);
    }
}

fn run_tcp_worker(addr_str: &str, stop: &AtomicBool, tx: &Sender<WorkerMsg>) {
    let mut ever_connected = false;
    while !stop.load(Ordering::Relaxed) {
        let sock_addr = match addr_str.to_socket_addrs().ok().and_then(|mut a| a.next()) {
            Some(a) => a,
            None => {
                if !ever_connected {
                    let _ = tx.send(WorkerMsg::Status(LiveStatus::Error(format!(
                        "cannot resolve {addr_str}"
                    ))));
                    return;
                }
                let _ = tx.send(WorkerMsg::Status(LiveStatus::Connecting));
                sleep_interruptible(stop, Duration::from_millis(1200));
                continue;
            }
        };
        let stream = match TcpStream::connect_timeout(&sock_addr, Duration::from_secs(3)) {
            Ok(s) => s,
            Err(e) => {
                if !ever_connected {
                    let _ = tx.send(WorkerMsg::Status(LiveStatus::Error(format!(
                        "connect {addr_str}: {e}"
                    ))));
                    return;
                }
                let _ = tx.send(WorkerMsg::Status(LiveStatus::Connecting));
                sleep_interruptible(stop, Duration::from_millis(1200));
                continue;
            }
        };
        ever_connected = true;
        let _ = stream.set_read_timeout(Some(Duration::from_millis(200)));
        let mut reader = BufReader::new(stream);
        let mut line = String::new();
        while !stop.load(Ordering::Relaxed) {
            line.clear();
            match reader.read_line(&mut line) {
                Ok(0) => {
                    // Remote moused restarted or dropped the socket; auto-reconnect cleanly.
                    if !stop.load(Ordering::Relaxed) {
                        let _ = tx.send(WorkerMsg::Status(LiveStatus::Connecting));
                        sleep_interruptible(stop, Duration::from_millis(1000));
                    }
                    break;
                }
                Ok(_) => process_ndjson_line(&line, tx),
                Err(e)
                    if matches!(
                        e.kind(),
                        std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                    ) => {}
                Err(_) => {
                    if !stop.load(Ordering::Relaxed) {
                        let _ = tx.send(WorkerMsg::Status(LiveStatus::Connecting));
                        sleep_interruptible(stop, Duration::from_millis(1000));
                    }
                    break;
                }
            }
        }
    }
    let _ = tx.send(WorkerMsg::Status(LiveStatus::Disconnected));
}

fn run_ssh_worker(
    host: &str,
    stop: &AtomicBool,
    tx: &Sender<WorkerMsg>,
    child_slot: &Arc<std::sync::Mutex<Option<Child>>>,
) {
    if host.is_empty() || host.starts_with('-') {
        let _ = tx.send(WorkerMsg::Status(LiveStatus::Error(
            "invalid SSH host".into(),
        )));
        return;
    }
    for attempt in 0..2 {
        let mut child = match Command::new("ssh")
            .args([
                "-o",
                "BatchMode=yes",
                "-o",
                "ConnectTimeout=5",
                "-T",
                host,
                ".local/bin/moused --stdio --attach-or-run 127.0.0.1:7420 --pause-service rasprover.service",
            ])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
        {
            Ok(c) => c,
            Err(e) => {
                let _ = tx.send(WorkerMsg::Status(LiveStatus::Error(format!(
                    "cannot spawn ssh: {e}"
                ))));
                return;
            }
        };
        let Some(stdout) = child.stdout.take() else {
            let _ = tx.send(WorkerMsg::Status(LiveStatus::Error(
                "missing ssh stdout".into(),
            )));
            return;
        };
        let stderr_handle = child.stderr.take().map(|stderr| {
            thread::spawn(move || {
                let mut text = String::new();
                let mut reader = BufReader::new(stderr);
                let _ = std::io::Read::read_to_string(&mut reader, &mut text);
                text
            })
        });
        if let Ok(mut guard) = child_slot.lock() {
            *guard = Some(child);
        }

        let mut reader = BufReader::new(stdout);
        let mut line = String::new();
        let mut got_output = false;
        while !stop.load(Ordering::Relaxed) {
            line.clear();
            match reader.read_line(&mut line) {
                Ok(0) => {
                    if stop.load(Ordering::Relaxed) {
                        return;
                    }
                    let stderr_text = stderr_handle
                        .and_then(|h| h.join().ok())
                        .unwrap_or_default();
                    let detail = stderr_text
                        .lines()
                        .rev()
                        .map(str::trim)
                        .find(|l| !l.is_empty())
                        .unwrap_or(
                            "remote moused stream closed (is ~/.local/bin/moused installed?)",
                        );
                    // Retry once on transient mDNS `.local` name-resolution hiccups before failing.
                    if attempt == 0
                        && !got_output
                        && detail.contains("Temporary failure in name resolution")
                    {
                        thread::sleep(Duration::from_millis(450));
                        break;
                    }
                    let _ = tx.send(WorkerMsg::Status(LiveStatus::Error(detail.to_owned())));
                    return;
                }
                Ok(_) => {
                    got_output = true;
                    process_ndjson_line(&line, tx);
                }
                Err(e) => {
                    if !stop.load(Ordering::Relaxed) {
                        let _ = tx.send(WorkerMsg::Status(LiveStatus::Error(format!(
                            "ssh stream error: {e}"
                        ))));
                    }
                    return;
                }
            }
        }
        if stop.load(Ordering::Relaxed) {
            return;
        }
    }
}

pub fn format_recording_duration(secs: f64) -> String {
    let s = secs.max(0.0);
    if s < 60.0 {
        format!("{s:.1}s")
    } else {
        let total = s.floor() as u64;
        format!("{}m{:02}s", total / 60, total % 60)
    }
}

fn format_byte_size(bytes: u64) -> String {
    if bytes >= 1_048_576 {
        format!("{:.1} MB", bytes as f64 / 1_048_576.0)
    } else if bytes >= 1024 {
        format!("{:.1} KB", bytes as f64 / 1024.0)
    } else {
        format!("{bytes} B")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;

    #[test]
    fn derives_stage2_http_addr_from_tcp_and_ssh_targets() {
        assert_eq!(
            derive_http_control_addr("127.0.0.1:7420").as_deref(),
            Some("127.0.0.1:7421")
        );
        assert_eq!(
            derive_http_control_addr("ssh://rover@robot.example").as_deref(),
            Some("robot.example:7421")
        );
        assert_eq!(
            derive_http_control_addr("ssh://robot.example").as_deref(),
            Some("robot.example:7421")
        );
        assert_eq!(derive_http_control_addr(""), None);
    }

    #[test]
    fn auto_step_gate_rejects_encoder_limit_and_duration_limit() {
        assert!(can_continue_auto_step("target_reached", true, true, true, true).is_ok());
        assert!(can_continue_auto_step("encoder_limit", true, true, true, true).is_err());
        assert!(can_continue_auto_step("duration_limit", true, true, true, true).is_err());
        assert!(can_continue_auto_step("target_reached", false, true, true, true).is_err());
        assert!(can_continue_auto_step("target_reached", true, true, true, false).is_err());
    }

    fn ring_bytes() -> Vec<u8> {
        fn crc8(bytes: &[u8]) -> u8 {
            let mut crc = 0u8;
            for &b in bytes {
                crc ^= b;
                for _ in 0..8 {
                    crc = if crc & 0x80 != 0 {
                        (crc << 1) ^ 0x4d
                    } else {
                        crc << 1
                    };
                }
            }
            crc
        }
        let mut raw = Vec::new();
        for turn in 0..2 {
            for step in 0..36 {
                let start_deg = (step * 10) as f64;
                let end_deg = start_deg + 9.1667;
                let mut pkt = [0u8; 47];
                pkt[0] = 0x54;
                pkt[1] = 0x2c;
                pkt[2..4].copy_from_slice(&3600u16.to_le_bytes());
                pkt[4..6].copy_from_slice(&((start_deg * 100.0).round() as u16).to_le_bytes());
                for i in 0..12 {
                    let pos = 6 + i * 3;
                    pkt[pos..pos + 2].copy_from_slice(&1400u16.to_le_bytes());
                    pkt[pos + 2] = 200;
                }
                pkt[42..44].copy_from_slice(&((end_deg * 100.0).round() as u16).to_le_bytes());
                pkt[44..46].copy_from_slice(&((turn * 100 + step) as u16).to_le_bytes());
                pkt[46] = crc8(&pkt[..46]);
                raw.extend_from_slice(&pkt);
            }
        }

        raw
    }

    #[test]
    fn centered_scans_drive_display_clearance_and_saved_calibration() {
        let mut live = LiveRoverState::default();
        let tx = attach_mock_worker(&mut live);
        live.start_recording();
        let rig = SensorRig::Centered;
        let event = StreamEvent::Scan {
            rig,
            seq: 1,
            mono_ms: 100,
            crc_errors: 0,
            raw_hex: moused::hex_encode(&ring_bytes()),
            perception: Some(ScanEstimate {
                started_unix_s: 1,
                cursor: 1,
                map_epoch: 0,
                map_revision: 1,
                pose: Pose {
                    x_m: 0.25,
                    ..Pose::default()
                },
                integrated: true,
            }),
            airborne: false,
        };
        process_ndjson_line(&serde_json::to_string(&event).unwrap(), &tx);
        live.poll(&Mount::mouse());
        assert_eq!(live.point().scan().unwrap().mount, rig.lidar());
        assert_eq!(live.pose().x_m, 0.25);
        assert!(
            (live
                .last_lidar_clearance
                .as_ref()
                .unwrap()
                .forward_clearance_m
                .unwrap()
                - 1.345)
                .abs()
                < 1e-6
        );
        live.poll(&Mount::mouse());
        assert_eq!(live.last_recorded_mount, Some(rig.lidar()));
    }

    #[test]
    fn pi_sweeps_survive_backlog_pause_epoch_change_and_restart() {
        let mut live = LiveRoverState::default();
        let tx = attach_mock_worker(&mut live);
        live.start_recording();
        let mount = Mount::mouse();
        let raw_hex = moused::hex_encode(&ring_bytes());
        let send = |seq: u64, boot, epoch, x, integrated| {
            let est = ScanEstimate {
                started_unix_s: boot,
                cursor: seq * 3,
                map_epoch: epoch,
                map_revision: seq as u32,
                pose: Pose {
                    x_m: x,
                    y_m: 0.1,
                    heading_deg: 25.,
                },
                integrated,
            };
            let event = StreamEvent::Scan {
                rig: SensorRig::Original,
                seq,
                mono_ms: 100 * seq,
                crc_errors: 0,
                raw_hex: raw_hex.clone(),
                perception: Some(est),
                airborne: false,
            };
            process_ndjson_line(&serde_json::to_string(&event).unwrap(), &tx);
        };

        for i in 1..=10 {
            send(i, 5, 0, 0.3, i % 2 == 0);
        }
        live.poll(&mount);
        assert_eq!(
            live.grid().epoch(),
            5,
            "consume every Pi integration decision"
        );
        assert_eq!(live.pose().x_m, 0.3);
        assert_eq!(
            live.point().last_event().unwrap().tracking,
            None,
            "no second scan match"
        );
        live.integrate_map = false;
        send(11, 5, 0, 0.4, true);
        live.poll(&mount);
        assert_eq!(live.grid().epoch(), 5);
        assert_eq!(live.pose().x_m, 0.4);
        live.integrate_map = true;
        live.click_waypoint_world = Some((0.4, 0.5));
        send(12, 5, 1, 0., true);
        live.poll(&mount);
        assert_eq!(live.grid().epoch(), 1);
        assert_eq!(live.point().map_epoch(), 1);
        assert_eq!(live.click_waypoint_world, None);
        assert_eq!(live.pose().x_m, 0.);

        tx.send(WorkerMsg::Status(LiveStatus::Streaming("serial".into())))
            .unwrap();
        send(1, 6, 0, -0.1, true);
        live.poll(&mount);
        assert_eq!(live.grid().epoch(), 1);
        assert_eq!(live.point().map_epoch(), 2);
        assert_eq!(live.pose().x_m, -0.1);
        assert!(live.point().decision_ms() > 1200);
        let replay = live.session_record().replay_final().unwrap();
        assert_eq!(replay.pose, live.pose());
        assert_eq!(replay.grid.counts(), live.grid().counts());
        for y in 0..replay.grid.rows() {
            for x in 0..replay.grid.cols() {
                assert_eq!(replay.grid.log_odds(x, y), live.grid().log_odds(x, y));
            }
        }
    }

    #[test]
    fn live_rover_client_connects_to_stage2_moused_and_captures_motion_trace() {
        let raw = ring_bytes();
        let tcp_l = TcpListener::bind("127.0.0.1:0").unwrap();
        let tcp_addr = tcp_l.local_addr().unwrap();
        let http_l = TcpListener::bind("127.0.0.1:0").unwrap();
        let http_addr = http_l.local_addr().unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);
        let cfg = moused::daemon::DaemonConfig {
            listen_addr: tcp_addr.to_string(),
            http_addr: Some(http_addr.to_string()),
            lidar_dev: String::new(),
            uart_dev: None,
            camera_dev: None,
            replay_bytes: Some(raw),
            status_interval_secs: 0,
            enable_motion: true,
            ..moused::daemon::DaemonConfig::default()
        };
        let daemon = thread::spawn(move || {
            moused::daemon::run_daemon_with_listeners(cfg, tcp_l, Some(http_l), stop_bg).unwrap();
        });

        let mount = Mount::mouse();
        let mut live = LiveRoverState::new(3.5, DEFAULT_CELL_M, Some(tcp_addr.to_string()));
        live.set_http_control_addr_override(Some(http_addr.to_string()));
        live.connect();

        let deadline = Instant::now() + Duration::from_secs(3);
        while Instant::now() < deadline && (!live.stage2_motion_enabled || live.scans_received == 0)
        {
            live.poll(&mount);
            thread::sleep(Duration::from_millis(20));
        }
        assert!(live.stage2_motion_enabled, "Stage 2 probe should succeed");
        assert!(live.scans_received > 0);

        live.step_armed = true;
        live.send_gimbal(20.0, -5.0);

        // Before operator confirms the charger cord is unplugged, moused must reject wheel steps.
        live.start_supervised_step("pivot:45").unwrap();
        let reject_deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < reject_deadline
            && !live
                .saved_notice
                .as_deref()
                .is_some_and(|n| n.contains("wheel motion blocked"))
        {
            live.poll(&mount);
            thread::sleep(Duration::from_millis(20));
        }
        assert!(
            live.saved_notice
                .as_deref()
                .is_some_and(|n| n.contains("tether_state=unknown")),
            "expected tether gate rejection notice, got: {:?}",
            live.saved_notice
        );

        // Once the operator explicitly confirms the cord is unplugged, supervised steps run.
        live.set_tether_state(moused::power::TetherState::Disconnected);
        live.start_supervised_step("pivot:45").unwrap();
        thread::sleep(Duration::from_millis(80));
        live.emergency_stop();

        let trace_deadline = Instant::now() + Duration::from_secs(3);
        while Instant::now() < trace_deadline && live.captured_step_reports.is_empty() {
            live.poll(&mount);
            thread::sleep(Duration::from_millis(20));
        }
        assert_eq!(live.captured_step_reports.len(), 1);
        assert!(
            live.captured_step_reports[0]
                .1
                .contains("\"stop_reason\":\"operator_stop\""),
            "captured trace: {}",
            live.captured_step_reports[0].1
        );

        live.disconnect();
        stop.store(true, Ordering::Relaxed);
        daemon.join().unwrap();
    }

    #[test]
    fn camera_worker_fetches_and_decodes_mjpeg_snapshot_with_frame_seq() {
        let mut jpeg_buf = std::io::Cursor::new(Vec::new());
        let img = image::RgbImage::from_pixel(16, 12, image::Rgb([30, 180, 140]));
        img.write_to(&mut jpeg_buf, image::ImageFormat::Jpeg)
            .unwrap();
        let jpeg = jpeg_buf.into_inner();

        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);
        let server = thread::spawn(move || {
            let _ = listener.set_nonblocking(true);
            while !stop_bg.load(Ordering::Relaxed) {
                if let Ok((mut s, _)) = listener.accept() {
                    let mut req = [0u8; 512];
                    let _ = s.read(&mut req);
                    let hdr = format!(
                        "HTTP/1.1 200 OK\r\nContent-Type: image/jpeg\r\nContent-Length: {}\r\nX-Frame-Seq: 42\r\nConnection: close\r\n\r\n",
                        jpeg.len()
                    );
                    let _ = s.write_all(hdr.as_bytes());
                    let _ = s.write_all(&jpeg);
                    let _ = s.flush();
                } else {
                    thread::sleep(Duration::from_millis(10));
                }
            }
        });

        let worker = CameraWorker::spawn(addr.to_string(), true, 30);
        let mut frame = None;
        let deadline = Instant::now() + Duration::from_secs(3);
        while Instant::now() < deadline {
            if let Ok(mut g) = worker.slot.lock()
                && let Some(f) = g.frame.take()
            {
                frame = Some(f);
                break;
            }
            thread::sleep(Duration::from_millis(15));
        }
        stop.store(true, Ordering::Relaxed);
        drop(worker);
        let _ = server.join();

        let f = frame.expect("expected camera frame from snapshot fallback");
        assert_eq!(f.seq, 42);
        assert_eq!((f.width, f.height), (16, 12));
        assert_eq!(f.rgba.len(), 16 * 12 * 4);
    }

    #[test]
    fn depth_bench_requires_known_age_and_fresh_measured_rest_on_both_ends() {
        let mut rover = LiveRoverState::new(3.5, DEFAULT_CELL_M, None);
        rover.status = LiveStatus::Streaming("test".into());
        rover.telemetry = Some(LiveTelemetry::default());
        let grid = [[250u16; 8]; 8];
        rover.terrain = Some(parse_terrain_response(&serde_json::json!({
            "stamp":{"valid":true}, "summary":{"state":"observed","age_ms":12},
            "depth":{"mount":mouse_sim::depth::FRONT,"raw_mm":grid}
        })));
        rover.rear_terrain = Some(parse_rear_terrain_response(&serde_json::json!({
            "available":true,"stamp":{"valid":true},"depth":{"mount":mouse_sim::depth::REAR,"raw_mm":grid}
        })));
        let present = |r: &LiveRoverState| {
            [false, true].map(|rear| crate::depth_bench::live(r, rear).is_some())
        };
        assert_eq!(present(&rover), [false, false]);
        rover.last_tel_received_at = Some(Instant::now());
        assert_eq!(present(&rover), [true, false]);
        rover.rear_terrain.as_mut().unwrap().age_ms = Some(10);
        assert_eq!(present(&rover), [true, true]);
        rover.telemetry.as_mut().unwrap().l_mps = 0.01;
        assert_eq!(present(&rover), [false, false]);
        rover.telemetry.as_mut().unwrap().l_mps = 0.;
        rover.telemetry.as_mut().unwrap().gz_raw = 180;
        assert_eq!(present(&rover), [false, false]);
        rover.telemetry.as_mut().unwrap().gz_raw = 0;
        rover.motion_diag.lift_hold_active = true;
        assert_eq!(present(&rover), [false, false]);
        rover.motion_diag.lift_hold_active = false;
        rover.terrain.as_mut().unwrap().state = "unavailable".into();
        assert_eq!(present(&rover), [false, true]);
        rover.last_tel_received_at = Some(Instant::now() - Duration::from_secs(1));
        assert_eq!(present(&rover), [false, false]);
    }

    #[test]
    fn glide_halts_immediately_when_incoming_telemetry_freezes() {
        let mount = Mount::mouse();
        let mut live = LiveRoverState::new(3.5, DEFAULT_CELL_M, None);
        live.stage2_motion_enabled = true;
        live.step_armed = true;
        live.last_lidar_clearance = Some(LidarClearance {
            forward_clearance_m: Some(1.5),
            forward_coverage_ok: true,
            reflex_veto: false,
        });
        let now = Instant::now();
        live.last_tel_received_at = Some(now);
        live.last_scan_received_at = Some(now);
        live.active_glide = Some(ActiveGlide {
            follower: ArcFollower::new(vec![(0.0, 0.0), (0.0, 0.8)], None),
            label: "Glide -> A".to_owned(),
            explore_remaining: 1,
            policy: ExplorePolicy::Geometry,
            started_at: now,
            last_drive_sent: None,
            cooldown_until: None,
        });

        // Fresh incoming telemetry + scan allows the glide to keep running.
        assert!(live.tick_active_glide(&mount));
        assert!(live.is_gliding());

        // Simulate frozen incoming telemetry (> 250 ms old) while outgoing path stays open:
        // glide must halt immediately rather than renewing /drive on a stale pose.
        live.last_tel_received_at = Some(now - Duration::from_millis(400));
        assert!(live.tick_active_glide(&mount));
        assert!(!live.is_gliding());
        assert!(
            live.saved_notice
                .as_deref()
                .is_some_and(|s| s.contains("telemetry stream stale")),
            "unexpected notice: {:?}",
            live.saved_notice
        );
    }

    fn synthetic_ring_samples(range_mm: u16) -> Vec<Sample> {
        (0..360_u16)
            .map(|deg| Sample {
                angle_deg: f64::from(deg),
                range_mm,
                confidence: 200,
            })
            .collect()
    }

    fn attach_mock_worker(live: &mut LiveRoverState) -> Sender<WorkerMsg> {
        let (tx, rx) = mpsc::channel();
        let stop = Arc::new(AtomicBool::new(false));
        let handle = thread::spawn(|| {});
        live.worker = Some(ActiveWorker {
            stop,
            rx,
            child_stdin_kill: None,
            _handle: handle,
        });
        tx
    }

    #[test]
    fn reconnect_and_stream_end_discard_reflex_evidence() {
        use crate::inspection::Explanation;
        let mut live = LiveRoverState::new(3.5, DEFAULT_CELL_M, None);
        for stream_ends in [false, true] {
            let tx = attach_mock_worker(&mut live);
            live.status = LiveStatus::Connecting;
            live.last_scan_received_at = Some(Instant::now());
            live.last_lidar_clearance = Some(LidarClearance {
                forward_clearance_m: Some(0.12),
                forward_coverage_ok: true,
                reflex_veto: true,
            });
            live.motion_diag.status_received_at = Some(Instant::now());
            live.motion_diag.reflex_blocker = Some("lidar".into());
            live.motion_diag.effective_forward_clearance_m = Some(0.12);
            live.motion_diag.lift_latched = true;
            assert!(Explanation::live(&live, Some(0.12), (0.1, 0.)).is_some());
            if stream_ends {
                tx.send(WorkerMsg::Status(LiveStatus::Disconnected))
                    .unwrap();
                live.poll(&Mount::mouse());
                assert!(live.motion_diag.lift_latched);
            } else {
                live.disconnect();
            }
            assert!(live.last_scan_received_at.is_none() && live.last_lidar_clearance.is_none());
            assert!(live.motion_diag.fresh_reflex().is_none());
            assert!(live.motion_diag.effective_forward_clearance_m.is_none());
            assert!(live.motion_diag.reflex_blocker.is_none());
            let _next = attach_mock_worker(&mut live);
            live.status = LiveStatus::Connecting;
            assert!(Explanation::live(&live, None, (0.1, 0.)).is_none());
        }
    }

    #[test]
    fn reflex_matches_only_fresh_depth_contacts_from_the_reported_source() {
        use crate::inspection::Explanation;
        let mut live = LiveRoverState::new(3.5, DEFAULT_CELL_M, None);
        let _tx = attach_mock_worker(&mut live);
        live.status = LiveStatus::Connecting;
        let mut fusion = parse_fusion_state(
            &serde_json::json!({
                "live_tof_available": true, "live_tof_age_ms": 35,
                "low_points_body_m": [[0.0,0.21,0.06]],
                "rear_tof_available": true, "rear_tof_age_ms": 65,
                "rear_drop_points_body_m": [[0.01,-0.22,-0.07]],
            }),
            None,
        );
        fusion.obs_desktop_pose = Some(Pose {
            x_m: 0.6,
            y_m: 0.2,
            heading_deg: 90.,
        });
        live.fusion = Some(fusion);
        live.teleop_status = LiveTeleopStatus {
            udp_active: true,
            updated_at: Some(Instant::now()),
            reflex_scale: 0.,
            reflex_veto: true,
            reflex_blocker: Some("low_tof".into()),
            ..Default::default()
        };
        let front = Explanation::live(&live, Some(0.152), (0.1, 0.)).unwrap();
        assert!(front.veto && front.detail.starts_with("Possible ToF"));
        assert!((front.point.unwrap()[0] - 0.81).abs() < 1e-6);
        assert!(
            Explanation::live(&live, Some(1.4), (0.1, 0.))
                .unwrap()
                .point
                .is_none()
        );
        let fusion = live.fusion.as_mut().unwrap();
        fusion.low_points_body_m.clear();
        fusion.drop_points_body_m = vec![[0., 0.21, -0.06]];
        let drop = Explanation::live(&live, Some(0.152), (0.1, 0.)).unwrap();
        assert!(drop.point.is_some() && drop.detail.contains("brink"));
        live.teleop_status.reflex_blocker = Some("arc".into());
        live.fusion.as_mut().unwrap().drop_points_body_m = vec![[0.099, -0.035, 0.]];
        assert!(
            Explanation::live(&live, None, (0.07, 0.))
                .unwrap()
                .point
                .is_none()
        );
        live.fusion.as_mut().unwrap().drop_points_body_m = vec![[0.099, 0.035, 0.]];
        assert!(
            Explanation::live(&live, None, (0.07, 0.))
                .unwrap()
                .point
                .is_some()
        );
        live.teleop_status.reflex_blocker = Some("rear_drop".into());
        let rear = Explanation::live(&live, None, (-0.1, 0.)).unwrap();
        assert!(rear.detail.contains("brink"));
        assert!((rear.point.unwrap()[0] - 0.38).abs() < 1e-6);
        live.fusion.as_mut().unwrap().rear_age_ms = Some(2200);
        assert!(
            Explanation::live(&live, None, (-0.1, 0.))
                .unwrap()
                .point
                .is_none()
        );
        let stale = Instant::now() - Duration::from_secs(3);
        live.teleop_status.updated_at = Some(stale);
        live.motion_diag.status_received_at = Some(stale);
        live.motion_diag.reflex_blocker = Some("low_tof".into());
        assert!(Explanation::live(&live, Some(0.152), (0.1, 0.)).is_none());
    }

    #[test]
    fn fresh_forward_veto_alone_is_not_a_stop_during_reverse() {
        use crate::inspection::Explanation;
        let mut live = LiveRoverState::new(3.5, DEFAULT_CELL_M, None);
        let _tx = attach_mock_worker(&mut live);
        live.status = LiveStatus::Connecting;
        live.teleop_status = LiveTeleopStatus {
            updated_at: Some(Instant::now()),
            udp_active: true,
            applied_v_mps: -0.1,
            reflex_scale: 1.,
            reflex_veto: true,
            reflex_blocker: Some("lidar".into()),
            ..Default::default()
        };
        let report = Explanation::live(&live, Some(0.16), (-0.1, 0.)).unwrap();
        assert!(report.title.starts_with("FRONT BLOCKED"));
        assert!(!report.veto && report.point.is_none());
    }

    #[test]
    fn backlog_scans_coalesce_to_latest_without_dropping_telemetry() {
        let mount = Mount::mouse();
        let mut live = LiveRoverState::new(3.5, DEFAULT_CELL_M, None);
        live.live_slam_enabled = true;
        let tx = attach_mock_worker(&mut live);
        let samples = synthetic_ring_samples(1400);

        for i in 1..=15_u64 {
            tx.send(WorkerMsg::Telemetry {
                tel: LiveTelemetry {
                    mono_ms: i * 100,
                    v_volts: 11.8,
                    el_ticks: Some(0),
                    er_ticks: Some(0),
                    ..LiveTelemetry::default()
                },
                raw_esp32: None,
            })
            .unwrap();
            tx.send(WorkerMsg::Scan {
                rig: SensorRig::Original,
                seq: i,
                mono_ms: i * 100,
                crc_errors: 0,
                raw: Vec::new(),
                samples: samples.clone(),
                perception: None,
            })
            .unwrap();
        }

        assert!(live.poll(&mount));
        assert_eq!(live.scans_received, 15);
        assert!(live.lidar_age_ms().is_some());
        live.last_stream_mono_ms += 450;
        assert!(live.lidar_age_ms().unwrap() >= 450);
        assert_eq!(
            live.grid().epoch(),
            1,
            "15 queued backlog scans should coalesce so only the newest scan fuses"
        );
        assert_eq!(live.telemetry.unwrap().mono_ms, 1500);
    }

    #[test]
    fn stationary_live_slam_throttles_after_initial_seed() {
        let mount = Mount::mouse();
        let mut live = LiveRoverState::new(3.5, DEFAULT_CELL_M, None);
        live.live_slam_enabled = true;
        let tx = attach_mock_worker(&mut live);
        let samples = synthetic_ring_samples(1400);

        // Prime stationary telemetry so OdometryTracker knows wheels are at rest.
        tx.send(WorkerMsg::Telemetry {
            tel: LiveTelemetry {
                mono_ms: 50,
                v_volts: 11.8,
                el_ticks: Some(0),
                er_ticks: Some(0),
                ..LiveTelemetry::default()
            },
            raw_esp32: None,
        })
        .unwrap();
        assert!(live.poll(&mount));

        for i in 1..=10_u64 {
            tx.send(WorkerMsg::Scan {
                rig: SensorRig::Original,
                seq: i,
                mono_ms: i * 100,
                crc_errors: 0,
                raw: Vec::new(),
                samples: samples.clone(),
                perception: None,
            })
            .unwrap();
            assert!(live.poll(&mount));
        }

        assert_eq!(live.scans_received, 10);
        assert_eq!(
            live.grid().epoch(),
            STATIONARY_SEED_SCANS,
            "stationary SLAM should fuse initial seed scans at full rate and then throttle"
        );
        assert!(live.last_lidar_clearance.is_some());
    }

    #[test]
    fn landmark_desktop_xy_aligns_across_different_pi_and_desktop_origins() {
        let mut live = LiveRoverState::new(3.5, DEFAULT_CELL_M, None);
        // Pi map has Mouse at (-0.66, -0.06) facing 90° (east, +x), with a pylon 0.40 m directly ahead.
        live.pi_pose = Some(Pose {
            x_m: -0.66,
            y_m: -0.06,
            heading_deg: 90.0,
        });
        // Desktop connected fresh at (0, 0) facing 0° (north, +y).
        assert_eq!(live.pose(), Pose::default());
        let lm = LiveLandmark {
            id: 1,
            name: "pylon".to_owned(),
            x_m: -0.26,
            y_m: -0.06,
            kind: "pylon".to_owned(),
            note: String::new(),
            radius_m: 0.05,
            low_obstacle: false,
        };
        let (dx, dy) = live.landmark_desktop_xy(&lm);
        assert!(dx.abs() < 1e-6, "expected x ~ 0, got {dx}");
        assert!((dy - 0.40).abs() < 1e-6, "expected y ~ 0.40, got {dy}");
        let (rt_x, rt_y) = live.desktop_xy_to_pi_world(dx, dy);
        assert!(
            (rt_x - lm.x_m).abs() < 1e-6 && (rt_y - lm.y_m).abs() < 1e-6,
            "expected round-trip ({}, {}), got ({rt_x}, {rt_y})",
            lm.x_m,
            lm.y_m
        );
        let (brg, range) = live.landmark_relative_polar(&lm);
        assert!(brg.abs() < 1e-4, "expected bearing ~ 0°, got {brg}");
        assert!((range - 0.40).abs() < 1e-6);
    }

    #[test]
    fn tcp_worker_auto_reconnects_after_remote_restart() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let server = thread::spawn(move || {
            let hello1 = serde_json::to_string(&StreamEvent::Hello {
                version: 1,
                source: "live".to_owned(),
            })
            .unwrap();
            let hello2 = serde_json::to_string(&StreamEvent::Hello {
                version: 1,
                source: "live-reconnected".to_owned(),
            })
            .unwrap();
            // Connection #1: send hello, then close immediately (simulating moused restart).
            if let Ok((mut s1, _)) = listener.accept() {
                let _ = writeln!(s1, "{hello1}");
                let _ = s1.flush();
            }
            // Connection #2: worker should reconnect automatically and resume streaming!
            if let Ok((mut s2, _)) = listener.accept() {
                let _ = writeln!(s2, "{hello2}");
                let _ = s2.flush();
                thread::sleep(Duration::from_millis(250));
            }
        });

        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);
        let (tx, rx) = mpsc::channel();
        let addr_s = addr.to_string();
        let worker = thread::spawn(move || run_tcp_worker(&addr_s, &stop_bg, &tx));

        let deadline = Instant::now() + Duration::from_secs(4);
        let mut saw_initial = false;
        let mut saw_reconnecting = false;
        let mut saw_reconnected = false;
        while Instant::now() < deadline && !saw_reconnected {
            if let Ok(WorkerMsg::Status(st)) = rx.recv_timeout(Duration::from_millis(100)) {
                match st {
                    LiveStatus::Streaming(ref s) if s == "live" => saw_initial = true,
                    LiveStatus::Connecting if saw_initial => saw_reconnecting = true,
                    LiveStatus::Streaming(ref s) if s == "live-reconnected" => {
                        saw_reconnected = true;
                    }
                    _ => {}
                }
            }
        }
        stop.store(true, Ordering::Relaxed);
        worker.join().unwrap();
        server.join().unwrap();

        assert!(saw_initial, "expected initial hello");
        assert!(
            saw_reconnecting,
            "expected Connecting status while auto-reconnecting"
        );
        assert!(
            saw_reconnected,
            "expected automatic reconnect to second server instance"
        );
    }

    #[test]
    fn replanned_motion_event_keeps_desktop_stepping_until_replacement_completes() {
        let mount = Mount::mouse();
        let mut live = LiveRoverState::new(3.5, DEFAULT_CELL_M, None);
        live.stage2_motion_enabled = true;
        live.stage2_active_step = Some((1, "path:+0.30,+0.00;+0.60,+0.00".to_owned()));
        live.click_waypoint_world = Some((0.0, 0.75));
        let tx = attach_mock_worker(&mut live);

        // Step #1 vetoes and hands off directly to replanned step #2.
        tx.send(WorkerMsg::Motion(moused::motion::CompletedStep {
            sensor_rig: SensorRig::Original,
            step_id: 1,
            move_spec: "path:+0.30,+0.00;+0.60,+0.00".to_owned(),
            stop_reason: moused::motion::StopReason::ObstacleVeto,
            settled_at_rest: true,
            drive_writes: 6,
            duration_ms: 400,
            travel_cm: 12.0,
            gyro_deg: 0.0,
            final_heading_error_deg: None,
            slam_corrections: 0,
            nudge_ticks: 0,
            path_splices: 0,
            veto_detail: Some("forward obstacle veto".to_owned()),
            replaced_by_step_id: Some(2),
            replaced_by_move: Some("path:+0.12,+0.28;+0.55,+0.00".to_owned()),
            effectiveness_events: Vec::new(),
            pre_scan_hex: None,
            post_scan_hex: None,
        }))
        .unwrap();

        assert!(live.poll(&mount));
        assert!(
            live.is_stepping(),
            "desktop must remain stepping when step #1 handed off to replan step #2"
        );
        assert_eq!(
            live.stage2_active_step,
            Some((2, "path:+0.12,+0.28;+0.55,+0.00".to_owned()))
        );
        assert_eq!(
            live.click_waypoint_world,
            Some((0.0, 0.75)),
            "click waypoint marker must stay active during replan execution"
        );

        // Once replacement step #2 finishes with no successor, desktop clears active state.
        tx.send(WorkerMsg::Motion(moused::motion::CompletedStep {
            sensor_rig: SensorRig::Original,
            step_id: 2,
            move_spec: "path:+0.12,+0.28;+0.55,+0.00".to_owned(),
            stop_reason: moused::motion::StopReason::TargetReached,
            settled_at_rest: true,
            drive_writes: 18,
            duration_ms: 1200,
            travel_cm: 68.0,
            gyro_deg: 0.0,
            final_heading_error_deg: None,
            slam_corrections: 2,
            nudge_ticks: 0,
            path_splices: 0,
            veto_detail: None,
            replaced_by_step_id: None,
            replaced_by_move: None,
            effectiveness_events: Vec::new(),
            pre_scan_hex: None,
            post_scan_hex: None,
        }))
        .unwrap();

        assert!(live.poll(&mount));
        assert!(!live.is_stepping());
        assert!(live.click_waypoint_world.is_none());
    }

    #[test]
    fn diagnostics_worker_and_stream_populate_acoustic_terrain_faults_and_host_health() {
        use std::io::{Read, Write};
        use std::net::TcpListener;

        let tcp_listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let tcp_addr = tcp_listener.local_addr().unwrap();
        let http_listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let http_addr = http_listener.local_addr().unwrap();

        let latched = Arc::new(AtomicBool::new(true));
        let latched_srv = Arc::clone(&latched);
        let stop_http = Arc::new(AtomicBool::new(false));
        let stop_http_srv = Arc::clone(&stop_http);
        let _ = http_listener.set_nonblocking(true);

        let http_thread = thread::spawn(move || {
            let mut raw_grid = [[400u16; 8]; 8];
            raw_grid[7][3] = 225;
            raw_grid[3][4] = 310;
            while !stop_http_srv.load(Ordering::Relaxed) {
                let Ok((mut s, _)) = http_listener.accept() else {
                    thread::sleep(Duration::from_millis(10));
                    continue;
                };
                let _ = s.set_read_timeout(Some(Duration::from_millis(200)));
                let mut buf = [0u8; 2048];
                let n = s.read(&mut buf).unwrap_or(0);
                let req = String::from_utf8_lossy(&buf[..n]);
                let first_line = req.lines().next().unwrap_or("");
                let mut parts = first_line.split_whitespace();
                let method = parts.next().unwrap_or("");
                let path = parts.next().unwrap_or("");
                let (status, body) = match (method, path) {
                    ("GET", "/motion") => (
                        "200 OK",
                        serde_json::json!({
                            "motion_enabled": true,
                            "gimbal": {"pan_deg": 0.0, "tilt_deg": 0.0}
                        })
                        .to_string(),
                    ),
                    ("POST", "/stop") => {
                        latched_srv.store(false, Ordering::Relaxed);
                        ("200 OK", serde_json::json!({"ok": true}).to_string())
                    }
                    ("GET", "/status") => {
                        let is_latched = latched_srv.load(Ordering::Relaxed);
                        let fault = if is_latched {
                            serde_json::json!({
                                "id": 7,
                                "maneuver": "forward:0.20",
                                "kind": "no_encoder_progress",
                                "affected_side": "both",
                                "severity": "critical",
                                "action": "protective_stop",
                                "onset_ms": 100,
                                "detected_ms": 350,
                                "confirmed_ms": 600,
                                "last_seen_ms": 600,
                                "duration_ms": 500,
                                "detection_delay_ms": 500,
                                "estimated_displacement_cm": 0.0,
                                "displacement_source": "encoders",
                                "evidence": {
                                    "start_ms": 100,
                                    "span_ms": 500,
                                    "commanded_cm": [8.0, 8.0],
                                    "encoder_cm": [0.0, 0.0],
                                    "mean_abs_pwm": [180.0, 180.0],
                                    "commanded_deg": 0.0,
                                    "encoder_deg": 0.0,
                                    "gyro_deg": 0.0,
                                    "turn_fraction": null,
                                    "fix_age_ms": null,
                                    "position_span_ms": null,
                                    "displacement_cm": 0.0
                                },
                                "possible_causes": ["wheel_jam"],
                                "sensor_freshness": {
                                    "telemetry": "fresh",
                                    "encoders": "fresh",
                                    "gyro": "fresh",
                                    "pwm": "fresh",
                                    "position_fix": "unavailable"
                                },
                                "outcome": "protective_stop_triggered",
                                "detail": "zero encoder ticks under drive"
                            })
                        } else {
                            serde_json::Value::Null
                        };
                        let stall = if is_latched {
                            serde_json::json!({
                                "stall_mask": 1,
                                "stalls_total": 2,
                                "recoveries_left": 1,
                                "recoveries_right": 0
                            })
                        } else {
                            serde_json::Value::Null
                        };
                        (
                            "200 OK",
                            serde_json::json!({
                                "host": {
                                    "cpu_usage_ratio": 0.032,
                                    "cpu_freq_mhz": 1500.0,
                                    "cpu_governor": "schedutil",
                                    "cpu_temp_c": 48.5,
                                    "fan": {"rpm": 0},
                                    "pmic_power": {"total_watts": 1.92}
                                },
                                "esp32": {
                                    "fw": 7,
                                    "ctrl_missed_deadlines": 0,
                                    "power_w": 5.54,
                                    "ina219_overflow": false,
                                    "stall_mask": 0,
                                    "stalls_total": 2,
                                    "recoveries_left": 1,
                                    "recoveries_right": 0
                                },
                                "acoustic": {
                                    "device": "hw:CARD=Camera,DEV=0",
                                    "state": "running",
                                    "connected": true,
                                    "dsp_us_ema": 102.5,
                                    "dsp_us_max": 141,
                                    "xruns_total": 0,
                                    "discontinuities_total": 0,
                                    "baseline_ready": true,
                                    "baseline_rms_dbfs": -46.2
                                },
                                "motion": {
                                    "effectiveness_policy": "protect_validated",
                                    "last_stop_reason": "motion_fault",
                                    "motion_fault": fault,
                                    "motor_stall": stall,
                                    "active_effectiveness_events": [],
                                    "recent_effectiveness_events": []
                                },
                                "standby": {
                                    "mode": "active",
                                    "usb_vbus_off": false,
                                    "usb_ports_controlled": 6,
                                    "idle_standby_secs": 300,
                                    "idle_for_s": 12.0,
                                    "idle_remaining_s": 288.0,
                                    "entries_total": 1,
                                    "last_reason": "wake:tcp_client"
                                }
                            })
                            .to_string(),
                        )
                    }
                    ("GET", "/devices") => (
                        "200 OK",
                        serde_json::json!({
                            "healthy": true,
                            "warnings": [],
                            "errors": [],
                            "checks": [
                                {"subsystem": "lidar", "status": "ok", "summary": "online"},
                                {"subsystem": "acoustic", "status": "ok", "summary": "running"}
                            ]
                        })
                        .to_string(),
                    ),
                    ("GET", "/terrain") => (
                        "200 OK",
                        serde_json::json!({
                            "schema": "mouse.terrain.v1",
                            "stamp": {"seq": 42, "valid": true},
                            "depth": {"raw_mm": raw_grid},
                            "summary": {
                                "state": "observed",
                                "finding": "low",
                                "age_ms": 18,
                                "supported": 24,
                                "low": 2,
                                "raised": 0,
                                "nearest_low_mm": 310.0,
                                "lidar_sweeps": 5,
                                "tilt": {"pitch_deg": 0.4, "roll_deg": -0.8}
                            },
                            "observation": {
                                "estimate": {
                                    "local_map": {
                                        "samples": [
                                            {"row": 7, "col": 3, "kind": "floor"},
                                            {"row": 3, "col": 4, "kind": "low"}
                                        ]
                                    },
                                    "evidence": [
                                        {"row": 3, "col": 4, "kind": "low"}
                                    ]
                                }
                            }
                        })
                        .to_string(),
                    ),
                    ("GET", "/landmarks") => {
                        ("200 OK", serde_json::json!({"landmarks": []}).to_string())
                    }
                    _ => ("404 Not Found", "{}".to_owned()),
                };
                let resp = format!(
                    "HTTP/1.1 {status}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
                    body.len()
                );
                let _ = s.write_all(resp.as_bytes());
            }
        });

        let tcp_thread = thread::spawn(move || {
            let Ok((mut s, _)) = tcp_listener.accept() else {
                return;
            };
            let hello = serde_json::to_string(&StreamEvent::Hello {
                version: 1,
                source: "live".to_owned(),
            })
            .unwrap();
            let ac = serde_json::to_string(&StreamEvent::Acoustic {
                mono_ms: 120,
                sensor: "camera_mic".to_owned(),
                seq: 9,
                captured_ms: 118,
                valid: true,
                features: AcousticFeatures {
                    sample_rate_hz: 48_000,
                    window_samples: 1024,
                    hop_samples: 1024,
                    analysis_channel: "mix(auto)".to_owned(),
                    rms_dbfs: -31.5,
                    sub_db: -48.0,
                    low_db: -30.2,
                    mid_db: -41.0,
                    hi_db: -44.5,
                    ultra_db: -52.0,
                    peak_hz: 220.0,
                    low_mid_peak_hz: 220.0,
                    low_mid_tonality_db: 14.2,
                    spectral_flux: 8.4,
                    clipped: false,
                },
                delta_rms_db: Some(14.7),
                delta_low_db: Some(18.5),
                delta_mid_db: Some(6.2),
                delta_hi_db: Some(3.1),
                transient: Some(true),
            })
            .unwrap();
            let _ = writeln!(s, "{hello}");
            let _ = writeln!(s, "{ac}");
            let _ = s.flush();
            thread::sleep(Duration::from_millis(600));
        });

        let mount = Mount::mouse();
        let mut live = LiveRoverState::new(3.0, DEFAULT_CELL_M, Some(tcp_addr.to_string()));
        live.set_http_control_addr_override(Some(http_addr.to_string()));
        live.connect();

        let deadline = Instant::now() + Duration::from_secs(3);
        while Instant::now() < deadline {
            live.poll(&mount);
            if live.acoustic.frames_received >= 1
                && live.acoustic.health.is_some()
                && live.terrain.is_some()
                && live
                    .host_health
                    .as_ref()
                    .is_some_and(|h| !h.checks.is_empty())
                && live.motion_diag.motion_fault.is_some()
                && live.motion_diag.motor_stall.is_some()
            {
                break;
            }
            thread::sleep(Duration::from_millis(20));
        }

        assert_eq!(live.acoustic.frames_received, 1);
        assert!(live.acoustic.transient);
        assert_eq!(live.acoustic.delta_rms_db, Some(14.7));
        assert_eq!(
            live.acoustic.health.as_ref().unwrap().baseline_rms_dbfs,
            Some(-46.2)
        );
        let t = live.terrain.as_ref().expect("terrain polled");
        assert!(t.available);
        assert_eq!(t.finding.as_deref(), Some("low"));
        assert_eq!(t.raw_mm[7][3], 225);
        assert_eq!(t.cell_kinds[7][3], TerrainCellKind::Floor);
        assert_eq!(t.cell_kinds[3][4], TerrainCellKind::Low);
        let h = live.host_health.as_ref().expect("host health polled");
        assert_eq!(h.healthy, Some(true));
        assert_eq!(h.checks.len(), 2);
        assert_eq!(h.pmic_watts, Some(1.92));
        assert_eq!(h.bus_power_w, Some(5.54));
        let sb = live.standby.as_ref().expect("standby status polled");
        assert!(!sb.is_standby());
        assert_eq!(sb.usb_ports_controlled, 6);
        assert_eq!(sb.idle_standby_secs, 300);
        assert!(live.motion_diag.motion_fault.is_some());
        assert_eq!(live.motion_diag.motor_stall.unwrap().side_label(), "left");

        // Acknowledge latch -> POST /stop completes and refreshes diagnostics to clear both latches.
        live.acknowledge_fault_or_stall();
        let clear_deadline = Instant::now() + Duration::from_secs(3);
        while Instant::now() < clear_deadline {
            live.poll(&mount);
            if live.motion_diag.motion_fault.is_none() && live.motion_diag.motor_stall.is_none() {
                break;
            }
            thread::sleep(Duration::from_millis(20));
        }
        assert!(live.motion_diag.motion_fault.is_none());
        assert!(live.motion_diag.motor_stall.is_none());

        live.disconnect();
        stop_http.store(true, Ordering::Relaxed);
        let _ = http_thread.join();
        let _ = tcp_thread.join();
    }

    #[test]
    fn teleop_udp_client_sends_drive_and_receives_soft_wall_feedback() {
        let srv = UdpSocket::bind("127.0.0.1:0").unwrap();
        let addr = srv.local_addr().unwrap();
        srv.set_read_timeout(Some(Duration::from_millis(50)))
            .unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);

        let handle = thread::spawn(move || {
            let mut buf = [0u8; MAX_TELEOP_PACKET_BYTES];
            while !stop_bg.load(Ordering::Relaxed) {
                let Ok((n, peer)) = srv.recv_from(&mut buf) else {
                    continue;
                };
                let Ok(pkt) = serde_json::from_slice::<TeleopPacket>(&buf[..n]) else {
                    continue;
                };
                let (v, w, scale) = match pkt.op {
                    TeleopOp::Drive {
                        v_mps, omega_rps, ..
                    } => (v_mps * 0.5, omega_rps, 0.5),
                    _ => (0.0, 0.0, 1.0),
                };
                let reply = TeleopReply {
                    seq: pkt.seq,
                    ok: true,
                    code: 200,
                    applied_v_mps: v,
                    applied_omega_rps: w,
                    reflex_scale: scale,
                    forward_clearance_m: Some(0.39),
                    reflex_veto: false,
                    reflex_blocker: None,
                    mode: "drive".to_owned(),
                    waking: false,
                    error: None,
                };
                let wire = serde_json::to_vec(&reply).unwrap();
                let _ = srv.send_to(&wire, peer);
            }
        });

        let client = TeleopUdpClient::spawn(addr.to_string());
        let ping_st = client.rx.recv_timeout(Duration::from_secs(2)).unwrap();
        assert!(ping_st.udp_active);
        assert!(ping_st.rtt_ms.is_some());

        client
            .tx
            .send(TeleopClientCmd::Drive {
                v_mps: 0.14,
                omega_rps: 0.25,
                lease_ms: DEFAULT_TELEOP_LEASE_MS,
                allow_reverse: false,
                soft_wall: true,
                issued_at: Instant::now(),
                motion_gen: client.motion_gen.load(Ordering::Acquire),
            })
            .unwrap();
        let drv_st = client.rx.recv_timeout(Duration::from_secs(2)).unwrap();
        assert!((drv_st.applied_v_mps - 0.07).abs() < 1e-6);
        assert!((drv_st.reflex_scale - 0.5).abs() < 1e-6);

        stop.store(true, Ordering::Relaxed);
        let _ = handle.join();
    }

    fn tiny_test_jpeg(rgb: [u8; 3]) -> Vec<u8> {
        let mut img = image::RgbImage::new(2, 2);
        for p in img.pixels_mut() {
            *p = image::Rgb(rgb);
        }
        let mut out = Vec::new();
        let mut enc = image::codecs::jpeg::JpegEncoder::new_with_quality(&mut out, 85);
        enc.encode_image(&img).unwrap();
        out
    }

    #[test]
    fn camera_worker_streams_multipart_mjpeg_frames_from_stream_endpoint() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let f1 = tiny_test_jpeg([30, 200, 140]);
        let f2 = tiny_test_jpeg([220, 140, 40]);

        let srv = thread::spawn(move || {
            let Ok((mut s, _)) = listener.accept() else {
                return;
            };
            let mut req_buf = [0u8; 512];
            let _ = s.read(&mut req_buf);
            let hdr = "HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=mouseframe\r\nConnection: close\r\n\r\n";
            let _ = s.write_all(hdr.as_bytes());
            for (seq, jpg) in [(1u64, &f1), (2u64, &f2)] {
                let part = format!(
                    "--mouseframe\r\nContent-Type: image/jpeg\r\nContent-Length: {}\r\nX-Frame-Seq: {seq}\r\n\r\n",
                    jpg.len()
                );
                let _ = s.write_all(part.as_bytes());
                let _ = s.write_all(jpg);
                let _ = s.write_all(b"\r\n");
                let _ = s.flush();
                thread::sleep(Duration::from_millis(60));
            }
            thread::sleep(Duration::from_millis(120));
        });

        let worker = CameraWorker::spawn(addr.to_string(), true, 30);
        let mut seen = Vec::new();
        let deadline = Instant::now() + Duration::from_secs(3);
        while Instant::now() < deadline && seen.len() < 2 {
            if let Ok(mut g) = worker.slot.lock()
                && let Some(f) = g.frame.take()
            {
                assert_eq!((f.width, f.height), (2, 2));
                seen.push(f.seq);
            }
            thread::sleep(Duration::from_millis(10));
        }
        drop(worker);
        let _ = srv.join();
        assert_eq!(seen, vec![1, 2]);
    }

    #[test]
    fn raw_jpeg_mailbox_drops_superseded_frames_and_reaches_latest_on_burst() {
        let mailbox = RawJpegMailbox::new();
        let b1 = mailbox.publish(1, vec![1; 1024]);
        let b2 = mailbox.publish(2, vec![2; 2048]);
        assert_eq!(b2.len(), 1024, "superseded buffer should be recycled");
        let _ = b1;
        let _ = mailbox.publish(3, vec![3; 512]);
        let (seq, data) = mailbox.take_blocking().expect("latest frame");
        assert_eq!(seq, 3);
        assert_eq!(data.len(), 512);
        mailbox.return_buffer(data);
        mailbox.stop();
        assert!(mailbox.take_blocking().is_none());

        // End-to-end burst over loopback: verify reader drains without wedging and latest seq lands.
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let jpg = tiny_test_jpeg([120, 200, 90]);
        let srv = thread::spawn(move || {
            let (mut s, _) = listener.accept().unwrap();
            let mut req_buf = [0u8; 512];
            let _ = s.read(&mut req_buf);
            let hdr = "HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=mouseframe\r\nConnection: close\r\n\r\n";
            let _ = s.write_all(hdr.as_bytes());
            for seq in 1u64..=25u64 {
                let part = format!(
                    "--mouseframe\r\nContent-Type: image/jpeg\r\nContent-Length: {}\r\nX-Frame-Seq: {seq}\r\n\r\n",
                    jpg.len()
                );
                let _ = s.write_all(part.as_bytes());
                let _ = s.write_all(&jpg);
                let _ = s.write_all(b"\r\n");
            }
            let _ = s.flush();
            thread::sleep(Duration::from_millis(200));
        });

        let worker = CameraWorker::spawn(addr.to_string(), true, 30);
        let mut latest_seq = 0u64;
        let deadline = Instant::now() + Duration::from_secs(3);
        while Instant::now() < deadline && latest_seq < 25 {
            if let Ok(mut g) = worker.slot.lock()
                && let Some(f) = g.frame.take()
            {
                latest_seq = f.seq;
            }
            thread::sleep(Duration::from_millis(10));
        }
        drop(worker);
        let _ = srv.join();
        assert_eq!(latest_seq, 25);
    }

    #[test]
    fn camera_worker_falls_back_to_snapshot_when_stream_returns_404() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let jpg = tiny_test_jpeg([80, 160, 220]);
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);
        let _ = listener.set_nonblocking(true);

        let srv = thread::spawn(move || {
            while !stop_bg.load(Ordering::Relaxed) {
                let Ok((mut s, _)) = listener.accept() else {
                    thread::sleep(Duration::from_millis(10));
                    continue;
                };
                let _ = s.set_nonblocking(false);
                let mut req_buf = [0u8; 512];
                let n = s.read(&mut req_buf).unwrap_or(0);
                let req = String::from_utf8_lossy(&req_buf[..n]);
                if req.starts_with("GET /stream.mjpg") {
                    let _ = s.write_all(
                        b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n",
                    );
                } else {
                    let hdr = format!(
                        "HTTP/1.1 200 OK\r\nContent-Type: image/jpeg\r\nContent-Length: {}\r\nX-Frame-Seq: 7\r\nConnection: close\r\n\r\n",
                        jpg.len()
                    );
                    let _ = s.write_all(hdr.as_bytes());
                    let _ = s.write_all(&jpg);
                }
            }
        });

        let worker = CameraWorker::spawn(addr.to_string(), true, 30);
        let mut got_seq = None;
        let deadline = Instant::now() + Duration::from_secs(3);
        while Instant::now() < deadline {
            if let Ok(mut g) = worker.slot.lock()
                && let Some(f) = g.frame.take()
            {
                got_seq = Some(f.seq);
                break;
            }
            thread::sleep(Duration::from_millis(15));
        }
        drop(worker);
        stop.store(true, Ordering::Relaxed);
        let _ = srv.join();
        assert_eq!(got_seq, Some(7));
    }

    #[test]
    fn status_diag_parses_centered_rig_and_locks_fixed_camera_gimbal() {
        let centered_msg = parse_status_diag(&serde_json::json!({
            "sensor_rig": "centered",
            "host": {},
            "esp32": {},
            "motion": {}
        }));
        match centered_msg {
            DiagMsg::Status(st) => assert_eq!(st.sensor_rig, Some(SensorRig::Centered)),
            _ => panic!("expected DiagMsg::Status"),
        }

        let missing_msg = parse_status_diag(&serde_json::json!({
            "host": {},
            "esp32": {},
            "motion": {}
        }));
        match missing_msg {
            DiagMsg::Status(st) => assert_eq!(st.sensor_rig, None),
            _ => panic!("expected DiagMsg::Status"),
        }

        let mut live = LiveRoverState::new(6.0, DEFAULT_CELL_M, None);
        assert!(live.has_gimbal());
        live.send_gimbal(25.0, -10.0);
        assert_eq!(live.gimbal_pan_deg, 25.0);
        assert_eq!(live.gimbal_tilt_deg, -10.0);

        // Switching to the centered fixed-camera rig zeroes gimbal angles and suppresses writes.
        live.apply_sensor_rig(SensorRig::Centered);
        assert_eq!(live.sensor_rig(), SensorRig::Centered);
        assert!(!live.has_gimbal());
        assert_eq!(live.gimbal_pan_deg, 0.0);
        assert_eq!(live.gimbal_tilt_deg, 0.0);

        live.send_gimbal(30.0, 15.0);
        assert_eq!(live.gimbal_pan_deg, 0.0);
        assert_eq!(live.gimbal_tilt_deg, 0.0);
    }

    #[test]
    fn status_diag_and_terrain_parse_hardware_camera_and_depth_mount_overrides() {
        let msg = parse_status_diag(&serde_json::json!({
            "sensor_rig": "centered",
            "hardware": {
                "camera": {
                    "mount": "fixed",
                    "horizontal_fov_deg": 102.0,
                    "pose": {
                        "forward_mm": 98.9,
                        "right_mm": 0.0,
                        "height_mm": 124.6,
                        "yaw_deg": 0.0,
                        "pitch_deg": -25.0,
                        "roll_deg": 0.0
                    },
                    "projection_calibrated": false
                },
                "front_depth": {
                    "enabled": true,
                    "calibration": "mouse_r06_3p5_v1",
                    "mount": {
                        "forward_mm": 101.5,
                        "height_mm": 107.0,
                        "yaw_right_deg": 5.8,
                        "pitch_down_deg": 8.5,
                        "roll_right_down_deg": 0.0
                    }
                },
                "rear_depth": {
                    "enabled": true,
                    "calibration": "mouse_r02_rear_15_v1",
                    "rotate_180": true,
                    "mount": {
                        "forward_mm": -104.2,
                        "height_mm": 109.0,
                        "yaw_right_deg": 180.0,
                        "pitch_down_deg": 15.0,
                        "roll_right_down_deg": 0.0
                    }
                }
            },
            "world": {
                "fusion": {
                    "live_tof_available": true,
                    "live_tof_age_ms": 40,
                    "low_points_body_m": [[0.0, 0.32, 0.06]],
                    "drop_points_body_m": [],
                    "rear_tof_available": true,
                    "rear_tof_age_ms": 35,
                    "rear_tof_tilt_applied": true,
                    "rear_low_points_body_m": [[-0.02, -0.28, 0.05], [0.0, 0.20, 0.05]],
                    "rear_drop_points_body_m": []
                }
            },
            "host": {},
            "esp32": {},
            "motion": {}
        }));
        match msg {
            DiagMsg::Status(st) => {
                let cam = st.camera_geom.expect("expected hardware camera geometry");
                assert!((cam.hfov_deg - 102.0).abs() < 1e-6);
                assert!((cam.height_m - 0.1246).abs() < 1e-6);
                assert!((cam.forward_offset_m - 0.0989).abs() < 1e-6);
                assert!((cam.right_offset_m - 0.0).abs() < 1e-6);
                assert!((cam.base_pitch_deg - (-25.0)).abs() < 1e-6);
                let dm = st.depth_mount.expect("expected hardware depth mount");
                assert!((dm.height_mm - 107.0).abs() < 1e-6);
                assert!((dm.pitch_down_deg - 8.5).abs() < 1e-6);
                let rdm = st
                    .rear_depth_mount
                    .expect("expected hardware rear depth mount");
                assert!((rdm.forward_mm - (-104.2)).abs() < 1e-6);
                assert!((rdm.yaw_right_deg - 180.0).abs() < 1e-6);
                let fusion = st.fusion.expect("expected fusion");
                assert!(fusion.is_rear_fresh(false));
                // Out-of-bounds positive-Y point in rear array must be filtered and count reconciled!
                assert_eq!(fusion.rear_tof_low_points, 1);
                assert_eq!(fusion.rear_low_points_body_m.len(), 1);
            }
            _ => panic!("expected DiagMsg::Status"),
        }

        let rear_terrain = parse_rear_terrain_response(&serde_json::json!({
            "available": true,
            "age_ms": 42,
            "stamp": { "seq": 9, "valid": true },
            "depth": {
                "raw_mm": [[250, 250, 250, 250, 250, 250, 250, 250]],
                "mount": {
                    "forward_mm": -104.2,
                    "height_mm": 109.0,
                    "yaw_right_deg": 180.0,
                    "pitch_down_deg": 15.0,
                    "roll_right_down_deg": 0.0
                }
            },
            "cell_kinds": [["floor", "low", "none", "none", "none", "none", "none", "none"]],
            "live_hazard": {
                "available": true,
                "tilt_applied": true,
                "low_points": 1,
                "drop_points": 0,
                "nearest_low_m": 0.29
            }
        }));
        assert!(rear_terrain.available && rear_terrain.valid);
        assert!(rear_terrain.is_fresh(false));
        assert_eq!(rear_terrain.raw_mm[0][0], 250);
        assert_eq!(rear_terrain.cell_kinds[0][0], TerrainCellKind::Floor);
        assert_eq!(rear_terrain.cell_kinds[0][1], TerrainCellKind::Low);
        assert!(rear_terrain.mount.is_some_and(|m| m.is_valid_rear()));
        // Stale or invalid rear terrain snapshots must expire cleanly (N2).
        let mut stale_rear = rear_terrain.clone();
        stale_rear.age_ms = Some(5_000);
        assert!(!stale_rear.is_fresh(false));
        let mut invalid_rear = rear_terrain;
        invalid_rear.valid = false;
        assert!(!invalid_rear.is_fresh(false));

        let terrain = parse_terrain_response(&serde_json::json!({
            "stamp": { "seq": 42, "valid": true },
            "summary": { "state": "observed", "low": 0, "raised": 1 },
            "depth": {
                "raw_mm": [[200, 200, 200, 200, 200, 200, 200, 200]],
                "mount": {
                    "forward_mm": 101.5,
                    "height_mm": 107.0,
                    "yaw_right_deg": 5.8,
                    "pitch_down_deg": 8.5,
                    "roll_right_down_deg": 0.0
                }
            },
            "observation": {
                "local_map": {
                    "samples": [
                        { "row": 7, "col": 3, "kind": "floor" },
                        { "row": 2, "col": 7, "kind": "raised" }
                    ]
                }
            }
        }));
        assert_eq!(terrain.mount.unwrap().height_mm, 107.0);
        assert_eq!(terrain.cell_kinds[7][3], TerrainCellKind::Floor);
        assert_eq!(terrain.cell_kinds[2][7], TerrainCellKind::Raised);
    }

    #[test]
    fn start_roam_posts_to_moused_parses_status_and_cancels_on_emergency_stop() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);
        let seen_roam_post = Arc::new(Mutex::new(None::<String>));
        let seen_roam_post_bg = Arc::clone(&seen_roam_post);
        let seen_stop = Arc::new(AtomicBool::new(false));
        let seen_stop_bg = Arc::clone(&seen_stop);
        let _ = listener.set_nonblocking(true);

        let srv = thread::spawn(move || {
            while !stop_bg.load(Ordering::Relaxed) {
                let Ok((mut s, _)) = listener.accept() else {
                    thread::sleep(Duration::from_millis(10));
                    continue;
                };
                let _ = s.set_nonblocking(false);
                let mut req_buf = [0u8; 2048];
                let n = s.read(&mut req_buf).unwrap_or(0);
                let req = String::from_utf8_lossy(&req_buf[..n]);
                let body = req.split_once("\r\n\r\n").map_or("", |(_, b)| b);
                let (code, resp_json) = if req.starts_with("GET /motion") {
                    (
                        "200 OK",
                        serde_json::json!({
                            "motion_enabled": true,
                            "gimbal": {"pan_deg": 0.0, "tilt_deg": 0.0},
                            "roam": {"active": false, "elapsed_s": 0.0, "distance_m": 0.0, "speed_mps": 0.0, "escaping": false}
                        })
                        .to_string(),
                    )
                } else if req.starts_with("POST /roam") {
                    *seen_roam_post_bg.lock().unwrap() = Some(body.to_owned());
                    (
                        "202 Accepted",
                        serde_json::json!({
                            "ok": true,
                            "roam_id": 1,
                            "roam": {
                                "active": true,
                                "id": 1,
                                "mode": "cruise",
                                "elapsed_s": 0.5,
                                "duration_s": 30.0,
                                "distance_m": 0.12,
                                "speed_mps": 0.16,
                                "escaping": false,
                                "target_xy": [0.45, 0.80]
                            }
                        })
                        .to_string(),
                    )
                } else if req.starts_with("POST /stop") {
                    seen_stop_bg.store(true, Ordering::Relaxed);
                    ("200 OK", serde_json::json!({"ok": true}).to_string())
                } else {
                    ("200 OK", serde_json::json!({"ok": true}).to_string())
                };
                let reply = format!(
                    "HTTP/1.1 {code}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{resp_json}",
                    resp_json.len()
                );
                let _ = s.write_all(reply.as_bytes());
            }
        });

        let mount = Mount::mouse();
        let mut live = LiveRoverState::new(6.0, DEFAULT_CELL_M, None);
        live.stage2_client = Some(Stage2Client::spawn(addr.to_string()));
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline && !live.stage2_motion_enabled {
            live.poll(&mount);
            thread::sleep(Duration::from_millis(15));
        }
        assert!(live.stage2_motion_enabled);
        // Must require armed controls before starting roam.
        assert!(live.start_roam(RoamMode::Cruise, 30.0).is_err());

        live.step_armed = true;
        live.start_roam(RoamMode::Cruise, 30.0).unwrap();
        assert!(live.is_roaming());

        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline && live.roam_target_desktop_xy().is_none() {
            live.poll(&mount);
            thread::sleep(Duration::from_millis(15));
        }
        let posted = seen_roam_post
            .lock()
            .unwrap()
            .clone()
            .expect("POST /roam body");
        let posted_v: serde_json::Value = serde_json::from_str(&posted).unwrap();
        assert_eq!(posted_v["mode"], "cruise");
        assert_eq!(posted_v["duration_s"], 30.0);
        assert_eq!(live.roam_target_desktop_xy(), Some((0.45, 0.80)));

        // Status diag parser also extracts motion.roam cleanly.
        match parse_status_diag(&serde_json::json!({
            "host": {},
            "esp32": {},
            "motion": {
                "roam": {
                    "active": true,
                    "id": 1,
                    "mode": "explore",
                    "elapsed_s": 4.2,
                    "duration_s": 60.0,
                    "distance_m": 0.65,
                    "speed_mps": 0.16,
                    "escaping": true,
                    "target_xy": [-0.30, 0.90]
                }
            }
        })) {
            DiagMsg::Status(st) => {
                let r = st.roam.expect("parsed roam status");
                assert!(r.active);
                assert_eq!(r.mode, "explore");
                assert!(r.escaping);
                assert_eq!(r.target_xy, Some((-0.30, 0.90)));
            }
            _ => panic!("expected DiagMsg::Status"),
        }

        live.emergency_stop();
        assert!(!live.is_roaming());
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline && !seen_stop.load(Ordering::Relaxed) {
            thread::sleep(Duration::from_millis(15));
        }
        assert!(seen_stop.load(Ordering::Relaxed));

        drop(live);
        stop.store(true, Ordering::Relaxed);
        let _ = srv.join();
    }

    #[test]
    fn explicit_start_stop_recording_gates_buffer_writes_meta_first_and_clears_after_save() {
        let mut live = LiveRoverState::default();
        let tx = attach_mock_worker(&mut live);
        let mount = Mount::mouse();
        let raw_hex = moused::hex_encode(&ring_bytes());

        // 1. Not recording by default: incoming telemetry & scans do not accumulate events.
        assert!(!live.is_recording());
        let tel_ev = StreamEvent::Telemetry {
            mono_ms: 100,
            v_volts: 11.70,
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
        };
        let scan_ev = StreamEvent::Scan {
            rig: SensorRig::Original,
            seq: 1,
            mono_ms: 150,
            crc_errors: 0,
            raw_hex: raw_hex.clone(),
            perception: None,
            airborne: false,
        };
        process_ndjson_line(&serde_json::to_string(&tel_ev).unwrap(), &tx);
        process_ndjson_line(&serde_json::to_string(&scan_ev).unwrap(), &tx);
        live.poll(&mount);
        assert_eq!(live.session_event_count(), 0);
        assert!(!live.has_session_data());

        // 2. Start recording: telemetry arriving BEFORE scan must still emit Meta first!
        live.start_recording();
        assert!(live.is_recording());
        let tel_ev2 = StreamEvent::Telemetry {
            mono_ms: 200,
            v_volts: 11.68,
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
        };
        let scan_ev2 = StreamEvent::Scan {
            rig: SensorRig::Original,
            seq: 2,
            mono_ms: 250,
            crc_errors: 0,
            raw_hex: raw_hex.clone(),
            perception: None,
            airborne: false,
        };
        process_ndjson_line(&serde_json::to_string(&tel_ev2).unwrap(), &tx);
        process_ndjson_line(&serde_json::to_string(&scan_ev2).unwrap(), &tx);
        live.poll(&mount);
        assert_eq!(live.recording_scans(), 1);
        assert_eq!(live.recording_telemetry(), 1);
        assert!(live.session_record().meta().is_ok());

        // 3. Stop & save writes a replayable `.ndjson`, sets inline banner, and clears buffer.
        let tmp = std::env::temp_dir().join(format!("mouse-rec-ux-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        let saved = live.stop_and_save_recording(&tmp).unwrap();
        assert!(!live.is_recording());
        assert!(!live.has_session_data());
        assert_eq!(live.recording_scans(), 0);
        let (is_err, banner) = live.recording_banner().expect("inline saved banner");
        assert!(!is_err && banner.contains("Saved ") && banner.contains("1 scans"));
        let loaded = SessionRecord::load(&saved).unwrap();
        assert!(loaded.meta().is_ok());
        let _ = std::fs::remove_dir_all(&tmp);

        // 4. Disconnecting mid-recording stops recording while preserving the clip to save/discard.
        live.start_recording();
        let scan_ev3 = StreamEvent::Scan {
            rig: SensorRig::Original,
            seq: 3,
            mono_ms: 350,
            crc_errors: 0,
            raw_hex,
            perception: None,
            airborne: false,
        };
        process_ndjson_line(&serde_json::to_string(&scan_ev3).unwrap(), &tx);
        live.poll(&mount);
        assert_eq!(live.recording_scans(), 1);
        live.disconnect();
        assert!(!live.is_recording());
        assert!(live.has_session_data());
        live.discard_recording();
        assert!(!live.has_session_data());
        assert_eq!(
            live.recording_banner(),
            Some((false, "Recording discarded"))
        );
    }

    #[test]
    fn shutdown_pi_posts_confirmed_shutdown_and_surfaces_notice() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let seen_body = Arc::new(Mutex::new(None::<String>));
        let seen_bg = Arc::clone(&seen_body);
        let done = Arc::new(AtomicBool::new(false));
        let done_bg = Arc::clone(&done);
        let srv = thread::spawn(move || {
            let _ = listener.set_nonblocking(true);
            while !done_bg.load(Ordering::Relaxed) {
                let Ok((mut s, _)) = listener.accept() else {
                    thread::sleep(Duration::from_millis(10));
                    continue;
                };
                let _ = s.set_nonblocking(false);
                let mut buf = [0u8; 2048];
                let n = s.read(&mut buf).unwrap_or(0);
                let req = String::from_utf8_lossy(&buf[..n]);
                let body = req.split_once("\r\n\r\n").map_or("", |(_, b)| b);
                let (code, resp) = if req.starts_with("GET /motion") {
                    ("200 OK", r#"{"motion_enabled":true}"#)
                } else if req.starts_with("POST /shutdown") {
                    *seen_bg.lock().unwrap() = Some(body.to_owned());
                    (
                        "202 Accepted",
                        r#"{"ok":true,"shutting_down":true,"message":"Powering off Pi cleanly."}"#,
                    )
                } else {
                    ("200 OK", r#"{"ok":true}"#)
                };
                let reply = format!(
                    "HTTP/1.1 {code}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{resp}",
                    resp.len()
                );
                let _ = s.write_all(reply.as_bytes());
            }
        });

        let mount = Mount::mouse();
        let mut live = LiveRoverState::new(6.0, DEFAULT_CELL_M, None);
        live.stage2_client = Some(Stage2Client::spawn(addr.to_string()));
        live.step_armed = true;
        live.camera_enabled = true;
        live.shutdown_pi("operator_desktop");
        assert!(!live.step_armed);
        assert!(!live.camera_enabled);

        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline && seen_body.lock().unwrap().is_none() {
            live.poll(&mount);
            thread::sleep(Duration::from_millis(15));
        }
        let posted = seen_body
            .lock()
            .unwrap()
            .clone()
            .expect("POST /shutdown body");
        let parsed: serde_json::Value = serde_json::from_str(&posted).unwrap();
        assert_eq!(parsed["confirm"], true);
        assert_eq!(parsed["reason"], "operator_desktop");

        let deadline2 = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline2
            && live.saved_notice.as_deref() != Some("Powering off Pi cleanly.")
        {
            live.poll(&mount);
            thread::sleep(Duration::from_millis(15));
        }
        assert_eq!(
            live.saved_notice.as_deref(),
            Some("Powering off Pi cleanly.")
        );

        done.store(true, Ordering::Relaxed);
        let _ = srv.join();
    }

    #[test]
    fn parse_status_diag_extracts_live_fusion_points_and_filters_non_finite() {
        let v = serde_json::json!({
            "started_unix_s": 1700000000,
            "world": {
                "map_epoch": 2,
                "mono_ms": 5000,
                "pose": {"x_m": 0.25, "y_m": -0.40, "heading_deg": 90.0},
                "fusion": {
                    "live_tof_available": true,
                    "live_tof_age_ms": 80,
                    "live_tof_tilt_applied": false,
                    "live_tof_low_points": 99,
                    "live_tof_drop_points": 0,
                    "nearest_tof_low_m": 0.99,
                    "nearest_tof_drop_m": null,
                    "tracked_low_obstacles": 3,
                    "low_points_body_m": [
                        [0.04, 0.31, 0.058],
                        [-0.02, 0.34, 0.062],
                        [0.0, 1e200, 0.05],
                        ["bad", 0.2, 0.1]
                    ],
                    "drop_points_body_m": [[0.0, 0.22, -0.11]]
                }
            }
        });
        let DiagMsg::Status(st) = parse_status_diag(&v) else {
            panic!("expected Status");
        };
        assert_eq!(st.frame, Some((1700000000, 2)));
        assert_eq!(st.mono_ms, Some(5000));
        let pi = st.pi_pose.expect("world.pose");
        assert!((pi.x_m - 0.25).abs() < 1e-9);
        assert!((pi.heading_deg - 90.0).abs() < 1e-9);
        let f = st.fusion.expect("world.fusion");
        assert!(f.live_tof_available);
        assert_eq!(f.age_ms, Some(80));
        assert!(!f.live_tof_tilt_applied);
        // Counts & nearest distances reconcile against validated arrays (dropping 1e200 & bad).
        assert_eq!(f.low_points_body_m.len(), 2);
        assert_eq!(f.live_tof_low_points, 2);
        assert_eq!(f.live_tof_drop_points, 1);
        assert!((f.nearest_tof_drop_m.unwrap() - 0.22).abs() < 1e-6);
        assert_eq!(f.tracked_low_obstacles, 3);
        assert_eq!(f.drop_points_body_m, vec![[0.0, 0.22, -0.11]]);
        assert!(f.is_fresh(true));

        // Malformed out-of-range status pose must be rejected.
        let bad_pose = serde_json::json!({
            "world": {"pose": {"x_m": 1e9, "y_m": 0.0, "heading_deg": 0.0}}
        });
        let DiagMsg::Status(bad_st) = parse_status_diag(&bad_pose) else {
            panic!("expected Status");
        };
        assert!(bad_st.pi_pose.is_none());

        // Older daemon without point arrays still preserves scalar counts/distances.
        let legacy = serde_json::json!({
            "world": {
                "fusion": {
                    "live_tof_available": true,
                    "live_tof_low_points": 5,
                    "nearest_tof_low_m": 0.42
                }
            }
        });
        let DiagMsg::Status(leg_st) = parse_status_diag(&legacy) else {
            panic!("expected Status");
        };
        let lf = leg_st.fusion.unwrap();
        assert_eq!(lf.live_tof_low_points, 5);
        assert!((lf.nearest_tof_low_m.unwrap() - 0.42).abs() < 1e-9);
    }

    #[test]
    fn fusion_points_anchor_to_observation_pose_and_reject_stale_frames() {
        let mut live = LiveRoverState::new(6.0, DEFAULT_CELL_M, None);
        live.enter_pi_frame(ScanEstimate {
            started_unix_s: 100,
            map_epoch: 1,
            map_revision: 1,
            cursor: 1,
            pose: Pose {
                x_m: 0.0,
                y_m: 0.0,
                heading_deg: 0.0,
            },
            integrated: true,
        });
        // Observation captured at heading 0 deg: hit 0.30 m straight ahead -> world (0, 0.30).
        let fusion = LiveFusionState {
            live_tof_available: true,
            age_ms: Some(50),
            live_tof_tilt_applied: true,
            live_tof_low_points: 1,
            live_tof_drop_points: 0,
            nearest_tof_low_m: Some(0.30),
            nearest_tof_drop_m: None,
            tracked_low_obstacles: 0,
            obs_pi_pose: Some(Pose {
                x_m: 0.0,
                y_m: 0.0,
                heading_deg: 0.0,
            }),
            obs_desktop_pose: Some(Pose::default()),
            low_points_body_m: vec![[0.0, 0.30, 0.06]],
            drop_points_body_m: vec![],
            rear_tof_available: false,
            rear_age_ms: None,
            rear_tof_tilt_applied: false,
            rear_tof_low_points: 0,
            rear_tof_drop_points: 0,
            nearest_rear_tof_low_m: None,
            nearest_rear_tof_drop_m: None,
            rear_low_points_body_m: vec![],
            rear_drop_points_body_m: vec![],
            received_at: Instant::now(),
        };
        // Advance authoritative Pi pose to 15 deg within epoch 1: anchored world hit stays at (0, 0.30)!
        live.enter_pi_frame(ScanEstimate {
            started_unix_s: 100,
            map_epoch: 1,
            map_revision: 2,
            cursor: 2,
            pose: Pose {
                x_m: 0.0,
                y_m: 0.0,
                heading_deg: 15.0,
            },
            integrated: true,
        });
        let (wx, wy) = live.fusion_point_desktop_xy(&fusion, 0.0, 0.30);
        assert!(
            wx.abs() < 1e-6 && (wy - 0.30).abs() < 1e-6,
            "Pi-frame hit drifted: ({wx},{wy})"
        );

        // Stale epoch from epoch 0 must be rejected once desktop is in epoch 1.
        assert!(!live.accepts_http_frame(Some((100, 0))));
        assert!(live.accepts_http_frame(Some((100, 1))));

        // Local-map mode: manual desktop pose turn keeps cached hit anchored at obs_desktop_pose,
        // and delayed older mono_ms cannot overwrite newer pi_pose.
        live.set_pose_with_label(
            Pose {
                x_m: 0.0,
                y_m: 0.0,
                heading_deg: 25.0,
            },
            "turn",
        );
        let (lx, ly) = live.fusion_point_desktop_xy(&fusion, 0.0, 0.30);
        assert!(
            lx.abs() < 1e-6 && (ly - 0.30).abs() < 1e-6,
            "local-map hit drifted: ({lx},{ly})"
        );
        live.accept_http_pi_pose(
            Pose {
                x_m: 0.0,
                y_m: 0.0,
                heading_deg: 20.0,
            },
            Some(2_000),
        );
        live.accept_http_pi_pose(
            Pose {
                x_m: 0.0,
                y_m: 0.0,
                heading_deg: 0.0,
            },
            Some(1_500),
        );
        assert!((live.pi_pose.unwrap().heading_deg - 20.0).abs() < 1e-9);
    }

    #[test]
    fn tof_corridor_polygon_contains_real_r06_outer_left_hits() {
        let r06 = tof::Mount {
            forward_mm: 101.5,
            height_mm: 107.0,
            yaw_right_deg: 5.8,
            pitch_down_deg: 8.5,
            roll_right_down_deg: 0.0,
        };
        let poly = tof_corridor_body_polygon(r06, SensorRig::Centered.lidar().forward_offset_m);
        assert!(poly.len() >= 10);
        // Check left boundary azimuth is well left of -20.5 deg (real r06 left-box hits).
        let (ox, oy) = poly[0];
        let (lx, ly) = poly[1];
        let left_az = (lx - ox).atan2(ly - oy).to_degrees();
        assert!(
            left_az < -22.0,
            "r06 left corridor edge ({left_az:.2} deg) must contain -20.5 deg left-box hits"
        );

        let r02_rear = tof::Mount {
            forward_mm: -104.2,
            height_mm: 109.0,
            yaw_right_deg: 180.0,
            pitch_down_deg: 15.0,
            roll_right_down_deg: 0.0,
        };
        let rear_poly =
            tof_corridor_body_polygon(r02_rear, SensorRig::Centered.lidar().forward_offset_m);
        assert!(rear_poly.len() >= 10);
        let (rox, roy) = rear_poly[0];
        assert!(rox.abs() < 1e-6 && roy < -0.09 && roy > -0.11);
        assert!(
            rear_poly[1..].iter().all(|&(_, y)| y < roy - 0.25),
            "rear corridor polygon must extend aft of the rear ToF window: {rear_poly:?}"
        );
        let min_x = rear_poly[1..]
            .iter()
            .map(|p| p.0)
            .fold(f64::INFINITY, f64::min);
        let max_x = rear_poly[1..]
            .iter()
            .map(|p| p.0)
            .fold(f64::NEG_INFINITY, f64::max);
        assert!(min_x < -0.18 && max_x > 0.18);
    }

    #[test]
    fn parse_tracked_low_obstacles_and_body_xy_transform() {
        let v = serde_json::json!({
            "tracked_low_obstacles": [
                {"id": 1, "x_m": 0.12, "y_m": 0.42, "z_m": 0.058, "radius_m": 0.126, "state": "confirmed", "hits": 14},
                {"id": 2, "x_m": 0.50, "y_m": 0.10, "z_m": 0.045, "radius_m": 0.01, "state": "recheck", "hits": 3},
                {"id": "bad", "x_m": 0.0, "y_m": 0.0}
            ]
        });
        let tracks = parse_tracked_low_obstacles(&v);
        assert_eq!(tracks.len(), 2);
        assert_eq!(tracks[0].id, 1);
        assert!((tracks[0].radius_m - 0.126).abs() < 1e-9);
        assert_eq!(tracks[1].state, "recheck");
        assert!((tracks[1].radius_m - 0.03).abs() < 1e-9); // clamped floor

        let mut live = LiveRoverState::new(6.0, DEFAULT_CELL_M, None);
        live.set_pose_with_label(
            Pose {
                x_m: 1.0,
                y_m: 2.0,
                heading_deg: 90.0,
            },
            "test",
        );
        let (wx, wy) = live.body_xy_to_desktop_xy(0.10, 0.30);
        // At +90 deg CW (facing +X), +0.30 m forward -> +X, +0.10 m right -> -Y.
        assert!((wx - 1.30).abs() < 1e-6);
        assert!((wy - 1.90).abs() < 1e-6);
    }

    #[test]
    fn console_stop_event_cancels_active_glide_and_disarms_controls() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let _ = listener.set_nonblocking(true);
        let done = Arc::new(AtomicBool::new(false));
        let done_bg = Arc::clone(&done);
        let seen_stop = Arc::new(AtomicBool::new(false));
        let seen_stop_bg = Arc::clone(&seen_stop);
        let seen_drive = Arc::new(AtomicBool::new(false));
        let seen_drive_bg = Arc::clone(&seen_drive);
        let server = thread::spawn(move || {
            while !done_bg.load(Ordering::Relaxed) {
                let Ok((mut s, _)) = listener.accept() else {
                    thread::sleep(Duration::from_millis(10));
                    continue;
                };
                let _ = s.set_nonblocking(false);
                let mut buf = [0u8; 2048];
                let n = s.read(&mut buf).unwrap_or(0);
                let req = String::from_utf8_lossy(&buf[..n]);
                let resp = if req.starts_with("POST /stop") {
                    seen_stop_bg.store(true, Ordering::SeqCst);
                    r#"{"ok":true}"#
                } else if req.starts_with("POST /drive") {
                    seen_drive_bg.store(true, Ordering::SeqCst);
                    r#"{"ok":true}"#
                } else {
                    r#"{"ok":true,"motion_enabled":true}"#
                };
                let reply = format!(
                    "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{resp}",
                    resp.len()
                );
                let _ = s.write_all(reply.as_bytes());
            }
        });

        let mount = Mount::mouse();
        let mut live = LiveRoverState::new(6.0, DEFAULT_CELL_M, None);
        let tx = attach_mock_worker(&mut live);
        live.stage2_client = Some(Stage2Client::spawn(addr.to_string()));
        live.stage2_motion_enabled = true;
        live.step_armed = true;
        live.live_drive_active = true;
        live.last_tel_received_at = Some(Instant::now());
        live.last_scan_received_at = Some(Instant::now());
        live.active_glide = Some(ActiveGlide {
            follower: ArcFollower::new(vec![(0.0, 0.0), (0.0, 0.8)], Some(0.0)),
            label: "Test Glide".to_owned(),
            explore_remaining: 0,
            policy: ExplorePolicy::Geometry,
            started_at: Instant::now(),
            last_drive_sent: None,
            cooldown_until: None,
        });

        // Rejected stop action (or non-stop action like pet) must not disarm.
        let pet_ev = StreamEvent::Console {
            mono_ms: 100,
            event: moused::daemon::ConsoleEventRecord {
                seq: 1,
                unix_s: 1,
                mono_ms: 100,
                device_ms: 100,
                kind: "action".to_owned(),
                detail: serde_json::json!({"act": "pet", "accepted": true}),
            },
        };
        process_ndjson_line(&serde_json::to_string(&pet_ev).unwrap(), &tx);
        // Accepted touchscreen STOP must cancel active glide, disarm controls, and issue POST /stop
        // without renewing POST /drive on subsequent polls.
        let stop_ev = StreamEvent::Console {
            mono_ms: 120,
            event: moused::daemon::ConsoleEventRecord {
                seq: 2,
                unix_s: 1,
                mono_ms: 120,
                device_ms: 120,
                kind: "action".to_owned(),
                detail: serde_json::json!({"act": "stop", "accepted": true}),
            },
        };
        process_ndjson_line(&serde_json::to_string(&stop_ev).unwrap(), &tx);

        live.poll(&mount);
        assert!(
            live.active_glide.is_none(),
            "Console STOP must cancel glide"
        );
        assert!(!live.step_armed, "Console STOP must disarm controls");
        assert!(!live.live_drive_active);

        // Even if manual drive is still held on the keyboard, Desktop must NOT renew /drive.
        live.update_manual_drive(0.14, 0.0);
        live.poll(&mount);

        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline && !seen_stop.load(Ordering::SeqCst) {
            live.poll(&mount);
            thread::sleep(Duration::from_millis(15));
        }
        assert!(seen_stop.load(Ordering::SeqCst), "expected POST /stop");
        assert!(
            !seen_drive.load(Ordering::SeqCst),
            "Desktop renewed /drive after Console STOP"
        );

        done.store(true, Ordering::SeqCst);
        let _ = server.join();
    }

    #[test]
    fn console_lift_and_bump_events_disarm_desktop_without_clearing_server_latch() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let _ = listener.set_nonblocking(true);
        let done = Arc::new(AtomicBool::new(false));
        let done_bg = Arc::clone(&done);
        let seen_stop = Arc::new(AtomicBool::new(false));
        let seen_stop_bg = Arc::clone(&seen_stop);
        let server = thread::spawn(move || {
            while !done_bg.load(Ordering::Relaxed) {
                let Ok((mut s, _)) = listener.accept() else {
                    thread::sleep(Duration::from_millis(10));
                    continue;
                };
                let _ = s.set_nonblocking(false);
                let mut buf = [0u8; 2048];
                let n = s.read(&mut buf).unwrap_or(0);
                let req = String::from_utf8_lossy(&buf[..n]);
                if req.starts_with("POST /stop") {
                    seen_stop_bg.store(true, Ordering::SeqCst);
                }
                let resp = r#"{"ok":true}"#;
                let reply = format!(
                    "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{resp}",
                    resp.len()
                );
                let _ = s.write_all(reply.as_bytes());
            }
        });

        let mount = Mount::mouse();
        let mut live = LiveRoverState::new(6.0, DEFAULT_CELL_M, None);
        let tx = attach_mock_worker(&mut live);
        live.stage2_client = Some(Stage2Client::spawn(addr.to_string()));
        live.stage2_motion_enabled = true;
        live.step_armed = true;
        live.last_tel_received_at = Some(Instant::now());
        live.last_scan_received_at = Some(Instant::now());
        live.active_glide = Some(ActiveGlide {
            follower: ArcFollower::new(vec![(0.0, 0.0), (0.0, 0.8)], Some(0.0)),
            label: "Test Glide".to_owned(),
            explore_remaining: 0,
            policy: ExplorePolicy::Geometry,
            started_at: Instant::now(),
            last_drive_sent: None,
            cooldown_until: None,
        });

        // A bump during server-side Cruise escape must NOT disarm a watching Desktop.
        let roam_bump = StreamEvent::Console {
            mono_ms: 100,
            event: moused::daemon::ConsoleEventRecord {
                seq: 1,
                unix_s: 1,
                mono_ms: 100,
                device_ms: 100,
                kind: "bump".to_owned(),
                detail: serde_json::json!({"dir": "front", "mg": 500, "reflex_triggered": true, "roam_escaping": true}),
            },
        };
        process_ndjson_line(&serde_json::to_string(&roam_bump).unwrap(), &tx);
        live.poll(&mount);
        assert!(live.step_armed);

        // Lift cutout MUST cancel glide and disarm Desktop WITHOUT sending POST /stop
        // (so moused's lift_latched stays latched awaiting explicit human acknowledgement).
        let lift_ev = StreamEvent::Console {
            mono_ms: 120,
            event: moused::daemon::ConsoleEventRecord {
                seq: 2,
                unix_s: 1,
                mono_ms: 120,
                device_ms: 120,
                kind: "lift".to_owned(),
                detail: serde_json::json!({"cutout_triggered": true, "lift_latched": true}),
            },
        };
        process_ndjson_line(&serde_json::to_string(&lift_ev).unwrap(), &tx);
        live.poll(&mount);
        assert!(live.active_glide.is_none());
        assert!(!live.step_armed);

        // Non-roam tactile bump reflex also disarms Desktop without sending POST /stop.
        live.step_armed = true;
        let bump_ev = StreamEvent::Console {
            mono_ms: 140,
            event: moused::daemon::ConsoleEventRecord {
                seq: 3,
                unix_s: 1,
                mono_ms: 140,
                device_ms: 140,
                kind: "bump".to_owned(),
                detail: serde_json::json!({"dir": "front", "mg": 520, "reflex_triggered": true, "roam_escaping": false}),
            },
        };
        process_ndjson_line(&serde_json::to_string(&bump_ev).unwrap(), &tx);
        live.poll(&mount);
        assert!(!live.step_armed);

        thread::sleep(Duration::from_millis(120));
        assert!(
            !seen_stop.load(Ordering::SeqCst),
            "Desktop must not auto-POST /stop on lift/bump (would clear server lift latch)"
        );

        done.store(true, Ordering::SeqCst);
        let _ = server.join();
    }

    #[test]
    fn disarm_drops_queued_worker_drive_airborne_scan_not_mapped_and_diag_lift_disarms() {
        // B5: Hold the Stage2Client worker inside its initial GET /motion probe while a Drive is
        // queued, then disarm on a non-roam left bump before releasing the probe. The worker must
        // drop the stale queued Drive instead of transmitting POST /drive.
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let _ = listener.set_nonblocking(true);
        let done = Arc::new(AtomicBool::new(false));
        let done_bg = Arc::clone(&done);
        let release_probe = Arc::new(AtomicBool::new(false));
        let release_bg = Arc::clone(&release_probe);
        let probe_in_flight = Arc::new(AtomicBool::new(false));
        let probe_in_flight_bg = Arc::clone(&probe_in_flight);
        let seen_drive = Arc::new(AtomicBool::new(false));
        let seen_drive_bg = Arc::clone(&seen_drive);
        let server = thread::spawn(move || {
            while !done_bg.load(Ordering::Relaxed) {
                let Ok((mut s, _)) = listener.accept() else {
                    thread::sleep(Duration::from_millis(5));
                    continue;
                };
                let _ = s.set_nonblocking(false);
                let mut buf = [0u8; 2048];
                let n = s.read(&mut buf).unwrap_or(0);
                let req = String::from_utf8_lossy(&buf[..n]);
                if req.starts_with("GET /motion") {
                    probe_in_flight_bg.store(true, Ordering::SeqCst);
                    while !release_bg.load(Ordering::SeqCst) && !done_bg.load(Ordering::Relaxed) {
                        thread::sleep(Duration::from_millis(5));
                    }
                } else if req.starts_with("POST /drive") {
                    seen_drive_bg.store(true, Ordering::SeqCst);
                }
                let resp = r#"{"ok":true,"motion_enabled":true}"#;
                let reply = format!(
                    "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{resp}",
                    resp.len()
                );
                let _ = s.write_all(reply.as_bytes());
            }
        });

        let mount = Mount::mouse();
        let mut live = LiveRoverState::new(6.0, DEFAULT_CELL_M, None);
        let tx = attach_mock_worker(&mut live);
        live.stage2_client = Some(Stage2Client::spawn(addr.to_string()));
        live.stage2_motion_enabled = true;
        live.step_armed = true;

        let wait_probe = Instant::now() + Duration::from_secs(2);
        while Instant::now() < wait_probe && !probe_in_flight.load(Ordering::SeqCst) {
            thread::sleep(Duration::from_millis(5));
        }
        assert!(probe_in_flight.load(Ordering::SeqCst));

        // Queue a manual drive while worker is blocked on GET /motion.
        live.update_manual_drive(0.14, 0.0);
        // Deliver non-roam left bump to disarm Desktop BEFORE probe finishes.
        let bump_ev = StreamEvent::Console {
            mono_ms: 200,
            event: moused::daemon::ConsoleEventRecord {
                seq: 1,
                unix_s: 1,
                mono_ms: 200,
                device_ms: 200,
                kind: "bump".to_owned(),
                detail: serde_json::json!({"dir": "left", "mg": 520, "reflex_triggered": true, "roam_escaping": false}),
            },
        };
        process_ndjson_line(&serde_json::to_string(&bump_ev).unwrap(), &tx);
        live.poll(&mount);
        assert!(!live.step_armed);

        // Release GET /motion probe and verify queued POST /drive is dropped!
        release_probe.store(true, Ordering::SeqCst);
        thread::sleep(Duration::from_millis(120));
        assert!(
            !seen_drive.load(Ordering::SeqCst),
            "Stage2Client must drop queued POST /drive from pre-disarm generation"
        );

        // B4: Airborne scan must NOT integrate into Desktop's empty local map.
        let air_scan = StreamEvent::Scan {
            rig: SensorRig::Centered,
            seq: 1,
            mono_ms: 300,
            crc_errors: 0,
            raw_hex: moused::hex_encode(&ring_bytes()),
            perception: None,
            airborne: true,
        };
        process_ndjson_line(&serde_json::to_string(&air_scan).unwrap(), &tx);
        live.poll(&mount);
        assert_eq!(live.grid().counts().occupied, 0);
        assert_eq!(live.grid().counts().free, 0);
        assert!(live.last_scan_received_at.is_none());

        // B3: StatusDiag carrying lift_latched=true must disarm Desktop even if stream event missed.
        live.step_armed = true;
        let status_val = serde_json::json!({
            "motion": { "lift_latched": true, "lift_event_id": 7 },
            "power": {},
            "host": {},
            "world": { "pose": { "x_m": 0.0, "y_m": 0.0, "heading_deg": 0.0 } }
        });
        let diag_msg = parse_status_diag(&status_val);
        if let DiagMsg::Status(st) = diag_msg {
            assert!(st.lift_latched);
            assert_eq!(st.lift_event_id, Some(7));
        } else {
            panic!("expected DiagMsg::Status");
        }

        done.store(true, Ordering::SeqCst);
        let _ = server.join();
    }

    #[test]
    fn parse_status_diag_console_surface_lift_pose_uncertain_and_tactile_obstacles() {
        let status_val = serde_json::json!({
            "started_unix_s": 1000,
            "motion": {
                "lift_latched": true,
                "lift_event_id": 11,
                "surface": {
                    "surface": "rough",
                    "vib_rms_mg": 148,
                    "vib_ema_mg": 122.4,
                    "rough_streak_ms": 620,
                    "rough_transitions": 3,
                    "rough_active": true,
                    "age_ms": 180
                }
            },
            "console": {
                "enabled": true,
                "connected": true,
                "lift_latched": true,
                "lift_event_id": 11,
                "lift_hold_active": true,
                "surface": {
                    "surface": "rough",
                    "vib_rms_mg": 148,
                    "vib_ema_mg": 122.4,
                    "rough_streak_ms": 620,
                    "rough_transitions": 3,
                    "rough_active": true,
                    "age_ms": 180
                }
            },
            "world": {
                "map_epoch": 2,
                "mono_ms": 5000,
                "pose": { "x_m": 0.5, "y_m": 1.0, "heading_deg": 90.0 },
                "pose_uncertain": true,
                "pose_uncertain_reason": "console_lift",
                "tactile_obstacles": [
                    {
                        "id": 4,
                        "x_m": 0.85,
                        "y_m": 1.0,
                        "radius_m": 0.08,
                        "dir": "front",
                        "peak_mg": 540,
                        "hits": 2
                    },
                    {
                        "id": 5,
                        "x_m": 999.0,
                        "y_m": 0.0,
                        "radius_m": 0.08,
                        "dir": "left",
                        "peak_mg": 500,
                        "hits": 1
                    }
                ]
            },
            "host": {}
        });

        let DiagMsg::Status(st) = parse_status_diag(&status_val) else {
            panic!("expected DiagMsg::Status");
        };
        assert!(st.lift_latched);
        assert!(st.lift_hold_active);
        assert_eq!(st.lift_event_id, Some(11));
        assert!(st.pose_uncertain);
        assert_eq!(st.pose_uncertain_reason.as_deref(), Some("console_lift"));
        assert!(st.console_connected);
        let surf = st.console_surface.expect("parsed console surface");
        assert_eq!(surf.surface, "rough");
        assert_eq!(surf.vib_rms_mg, 148);
        assert!((surf.vib_ema_mg - 122.4).abs() < 1e-6);
        assert_eq!(surf.rough_transitions, 3);
        assert!(surf.rough_active);
        assert!(surf.is_fresh());
        // Out-of-bounds obstacle id=5 must be rejected by validator.
        assert_eq!(st.tactile_obstacles.len(), 1);
        let obs = &st.tactile_obstacles[0];
        assert_eq!(obs.id, 4);
        assert_eq!(obs.dir, "front");
        assert_eq!(obs.peak_mg, 540);
        assert_eq!(obs.hits, 2);

        // Coordinate projection through rover-local frame when Pi is at (0.5, 1.0, h=90°)
        // and Desktop is at origin (0, 0, h=0°): Pi point 0.35 m ahead of Pi (+x in Pi world)
        // maps to 0.35 m ahead of Desktop (+y in Desktop world).
        let mut live = LiveRoverState::new(6.0, DEFAULT_CELL_M, None);
        live.pi_pose = Some(Pose {
            x_m: 0.5,
            y_m: 1.0,
            heading_deg: 90.0,
        });
        let (dx, dy) = live.tactile_obstacle_desktop_xy(obs);
        assert!(dx.abs() < 1e-6, "expected dx ~ 0, got {dx}");
        assert!((dy - 0.35).abs() < 1e-6, "expected dy ~ 0.35, got {dy}");
    }

    #[test]
    fn acknowledge_lift_and_reset_server_map_send_exact_endpoints() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let _ = listener.set_nonblocking(true);
        let done = Arc::new(AtomicBool::new(false));
        let done_bg = Arc::clone(&done);
        let requests = Arc::new(Mutex::new(Vec::<(String, String)>::new()));
        let reqs_bg = Arc::clone(&requests);
        let server = thread::spawn(move || {
            while !done_bg.load(Ordering::Relaxed) {
                let Ok((mut s, _)) = listener.accept() else {
                    thread::sleep(Duration::from_millis(5));
                    continue;
                };
                let _ = s.set_nonblocking(false);
                let mut buf = [0u8; 4096];
                let n = s.read(&mut buf).unwrap_or(0);
                let raw = String::from_utf8_lossy(&buf[..n]).into_owned();
                let line0 = raw.lines().next().unwrap_or("").to_owned();
                let body = raw
                    .split_once("\r\n\r\n")
                    .map(|(_, b)| b.to_owned())
                    .unwrap_or_default();
                if let Ok(mut g) = reqs_bg.lock() {
                    g.push((line0.clone(), body));
                }
                let resp = if line0.starts_with("POST /stop") {
                    r#"{"ok":true,"lift_acknowledged":true}"#
                } else if line0.starts_with("POST /map/reset") {
                    r#"{"ok":true,"pose_uncertain":false}"#
                } else {
                    r#"{"ok":true,"motion_enabled":true}"#
                };
                let reply = format!(
                    "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{resp}",
                    resp.len()
                );
                let _ = s.write_all(reply.as_bytes());
            }
        });

        let mount = Mount::mouse();
        let mut live = LiveRoverState::new(6.0, DEFAULT_CELL_M, None);
        live.stage2_client = Some(Stage2Client::spawn(addr.to_string()));
        live.stage2_motion_enabled = true;
        live.motion_diag.lift_latched = true;
        live.motion_diag.lift_event_id = Some(9);
        live.motion_diag.pose_uncertain = true;
        live.tactile_obstacles.push(LiveTactileObstacle {
            id: 1,
            x_m: 0.2,
            y_m: 0.3,
            radius_m: 0.08,
            dir: "front".to_owned(),
            peak_mg: 510,
            hits: 1,
            expires_at: None,
        });

        // B1: Stale event ID must NOT queue an acknowledgement for lift #9.
        live.acknowledge_lift(8);
        // Ordinary emergency_stop sends POST /stop with empty `{}` (no acknowledge_lift).
        live.emergency_stop();
        // Explicit acknowledge_lift(9) sends {"acknowledge_lift":true,"lift_event_id":9}.
        live.acknowledge_lift(9);
        // Reset server map suspends local tactile obstacles and posts /map/reset?keep_landmarks=1.
        live.reset_server_map();
        assert!(live.tactile_obstacles.is_empty());

        let deadline = Instant::now() + Duration::from_secs(2);
        let mut got_plain_stop = false;
        let mut got_ack = false;
        let mut got_wrong_ack = false;
        let mut got_reset = false;
        while Instant::now() < deadline && !(got_plain_stop && got_ack && got_reset) {
            live.poll(&mount);
            if let Ok(g) = requests.lock() {
                for (line0, body) in g.iter() {
                    if line0.starts_with("POST /stop ")
                        && let Ok(v) = serde_json::from_str::<serde_json::Value>(body)
                    {
                        if v.get("acknowledge_lift").is_none() && v.get("lift_event_id").is_none() {
                            got_plain_stop = true;
                        } else if v["acknowledge_lift"] == true && v["lift_event_id"] == 9 {
                            got_ack = true;
                        } else {
                            got_wrong_ack = true;
                        }
                    }
                    if line0.starts_with("POST /map/reset?keep_landmarks=1 ") {
                        got_reset = true;
                    }
                }
            }
            thread::sleep(Duration::from_millis(10));
        }
        assert!(got_plain_stop, "expected plain POST /stop with empty body");
        assert!(got_ack, "expected explicit lift acknowledgement POST /stop");
        assert!(!got_wrong_ack, "must never acknowledge mismatched lift ID");
        assert!(got_reset, "expected POST /map/reset?keep_landmarks=1");
        assert!(
            live.saved_notice.as_deref().is_some_and(|n| {
                n.contains("Server map reset (landmarks preserved)") && !n.contains("error")
            }),
            "expected successful reset notice, got {:?}",
            live.saved_notice
        );

        // Clean start sends POST /map/reset?keep_landmarks=0 and wipes local landmarks on confirmation.
        live.landmarks.push(LiveLandmark {
            id: 1,
            name: "old_box".to_owned(),
            kind: "box".to_owned(),
            x_m: 0.2,
            y_m: 0.3,
            radius_m: 0.12,
            low_obstacle: true,
            note: String::new(),
        });
        live.reset_server_map_clean();
        let clean_deadline = Instant::now() + Duration::from_secs(2);
        let mut got_clean_reset = false;
        while Instant::now() < clean_deadline && (!got_clean_reset || live.map_reset_pending) {
            live.poll(&mount);
            if let Ok(g) = requests.lock() {
                got_clean_reset = g
                    .iter()
                    .any(|(line0, _)| line0.starts_with("POST /map/reset?keep_landmarks=0 "));
            }
            thread::sleep(Duration::from_millis(10));
        }
        assert!(got_clean_reset, "expected POST /map/reset?keep_landmarks=0");
        assert!(
            live.landmarks.is_empty(),
            "clean start reset must clear local landmarks"
        );

        done.store(true, Ordering::SeqCst);
        let _ = server.join();
    }

    #[test]
    fn queued_drive_preserves_acknowledge_and_reset_and_failed_reset_keeps_local_map() {
        // B3 + N1 + N2: Block the Stage2Client worker on initial GET /motion while queueing
        // Drive + AcknowledgeLift + ResetServerMap, verify neither control is dropped, and
        // verify a failed HTTP 500 map reset does NOT destroy the local map/trail.
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let _ = listener.set_nonblocking(true);
        let done = Arc::new(AtomicBool::new(false));
        let done_bg = Arc::clone(&done);
        let release = Arc::new(AtomicBool::new(false));
        let release_bg = Arc::clone(&release);
        let probe_in_flight = Arc::new(AtomicBool::new(false));
        let probe_bg = Arc::clone(&probe_in_flight);
        let seen_ack = Arc::new(AtomicBool::new(false));
        let seen_ack_bg = Arc::clone(&seen_ack);
        let seen_reset = Arc::new(AtomicBool::new(false));
        let seen_reset_bg = Arc::clone(&seen_reset);
        let seen_drive = Arc::new(AtomicBool::new(false));
        let seen_drive_bg = Arc::clone(&seen_drive);
        let server = thread::spawn(move || {
            while !done_bg.load(Ordering::Relaxed) {
                let Ok((mut s, _)) = listener.accept() else {
                    thread::sleep(Duration::from_millis(5));
                    continue;
                };
                let _ = s.set_nonblocking(false);
                let mut buf = [0u8; 4096];
                let n = s.read(&mut buf).unwrap_or(0);
                let raw = String::from_utf8_lossy(&buf[..n]).into_owned();
                let line0 = raw.lines().next().unwrap_or("").to_owned();
                let body = raw
                    .split_once("\r\n\r\n")
                    .map(|(_, b)| b.to_owned())
                    .unwrap_or_default();
                let (code, resp) = if line0.starts_with("GET /motion") {
                    probe_bg.store(true, Ordering::SeqCst);
                    while !release_bg.load(Ordering::SeqCst) && !done_bg.load(Ordering::Relaxed) {
                        thread::sleep(Duration::from_millis(5));
                    }
                    ("200 OK", r#"{"ok":true,"motion_enabled":true}"#)
                } else if line0.starts_with("POST /drive") {
                    seen_drive_bg.store(true, Ordering::SeqCst);
                    ("200 OK", r#"{"ok":true}"#)
                } else if line0.starts_with("POST /stop") {
                    if let Ok(v) = serde_json::from_str::<serde_json::Value>(&body)
                        && v["acknowledge_lift"] == true
                        && v["lift_event_id"] == 12
                    {
                        seen_ack_bg.store(true, Ordering::SeqCst);
                    }
                    ("200 OK", r#"{"ok":true,"lift_acknowledged":true}"#)
                } else if line0.starts_with("POST /map/reset") {
                    seen_reset_bg.store(true, Ordering::SeqCst);
                    (
                        "500 Internal Server Error",
                        r#"{"error":"simulated failure"}"#,
                    )
                } else {
                    (
                        "200 OK",
                        r#"{"ok":true,"landmarks":[],"tracked_low_obstacles":[]}"#,
                    )
                };
                let reply = format!(
                    "HTTP/1.1 {code}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{resp}",
                    resp.len()
                );
                let _ = s.write_all(reply.as_bytes());
            }
        });

        let mount = Mount::mouse();
        let mut live = LiveRoverState::new(6.0, DEFAULT_CELL_M, None);
        live.stage2_client = Some(Stage2Client::spawn(addr.to_string()));
        live.stage2_motion_enabled = true;
        live.step_armed = true;
        live.trail.push(Pose {
            x_m: 0.4,
            y_m: 0.5,
            heading_deg: 10.0,
        });

        let wait = Instant::now() + Duration::from_secs(2);
        while Instant::now() < wait && !probe_in_flight.load(Ordering::SeqCst) {
            thread::sleep(Duration::from_millis(5));
        }
        assert!(probe_in_flight.load(Ordering::SeqCst));

        // Queue a Drive renewal while worker is blocked, then simulate lift cutout + ack + reset.
        live.update_manual_drive(0.14, 0.0);
        live.motion_diag.lift_latched = true;
        live.motion_diag.lift_event_id = Some(12);
        live.disarm_console_motion("Halted by lift".to_owned(), false);
        live.acknowledge_lift(12);
        live.reset_server_map();

        release.store(true, Ordering::SeqCst);
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline
            && !(seen_ack.load(Ordering::SeqCst)
                && seen_reset.load(Ordering::SeqCst)
                && !live.map_reset_pending)
        {
            live.poll(&mount);
            thread::sleep(Duration::from_millis(10));
        }
        assert!(
            !seen_drive.load(Ordering::SeqCst),
            "stale Drive must be dropped"
        );
        assert!(
            seen_ack.load(Ordering::SeqCst),
            "AcknowledgeLift behind Drive must NOT be dropped"
        );
        assert!(
            seen_reset.load(Ordering::SeqCst),
            "ResetServerMap behind Drive must NOT be dropped"
        );
        assert_eq!(
            live.trail.len(),
            2,
            "failed HTTP 500 map reset must preserve local trail/map"
        );
        assert!(
            live.saved_notice
                .as_deref()
                .is_some_and(|n| n.contains("Server map reset error")),
            "expected reset error notice, got {:?}",
            live.saved_notice
        );

        // N2: Provisional step cancelled by disarm restores integrate_map and clears active step.
        live.motion_diag.lift_latched = false;
        live.step_armed = true;
        live.integrate_map = true;
        live.start_supervised_step("pivot:45").unwrap();
        assert!(live.is_stepping());
        assert!(!live.integrate_map);
        live.disarm_console_motion("Disarmed".to_owned(), false);
        assert!(!live.is_stepping(), "provisional step must clear on disarm");
        assert!(
            live.integrate_map,
            "integrate_map must restore after provisional cancel"
        );

        done.store(true, Ordering::SeqCst);
        let _ = server.join();
    }

    #[test]
    fn map_reset_epoch_gating_lift_hold_lockout_and_tactile_expiry() {
        let mount = Mount::mouse();
        let mut live = LiveRoverState::new(6.0, DEFAULT_CELL_M, None);
        live.pi_frame = Some((1000, 1));
        live.stage2_motion_enabled = true;
        live.step_armed = true;

        // N3: Parse bump with 25 ms remaining TTL, verify it expires locally without another status.
        let status_ep1 = serde_json::json!({
            "started_unix_s": 1000,
            "motion": { "lift_latched": false },
            "console": { "connected": true, "lift_latched": false, "lift_hold_active": true },
            "world": {
                "map_epoch": 1,
                "mono_ms": 5000,
                "pose": { "x_m": 0.0, "y_m": 0.0, "heading_deg": 0.0 },
                "pose_uncertain": true,
                "tactile_obstacles": [{
                    "id": 7, "x_m": 0.0, "y_m": 0.4, "radius_m": 0.08,
                    "dir": "front", "peak_mg": 520, "hits": 1, "expires_mono_ms": 5025
                }]
            },
            "host": {}
        });
        let (diag_tx, diag_rx) = mpsc::sync_channel::<DiagMsg>(8);
        live.diagnostics_worker = Some(DiagnosticsWorker {
            stop: Arc::new(AtomicBool::new(true)),
            poll_terrain: Arc::new(AtomicBool::new(false)),
            fast_terrain: Arc::new(AtomicBool::new(false)),
            fast_status: Arc::new(AtomicBool::new(false)),
            refresh_now: Arc::new(AtomicBool::new(false)),
            rx: diag_rx,
            _handle: thread::spawn(|| {}),
        });
        diag_tx.send(parse_status_diag(&status_ep1)).unwrap();
        live.poll(&mount);

        // B5: Idle lift_hold_active MUST disarm Desktop and block motion initiation.
        assert!(!live.step_armed, "lift_hold_active must disarm Desktop");
        assert!(live.is_lift_locked());
        live.step_armed = true;
        assert!(live.start_supervised_step("pivot:30").is_err());
        assert!(!live.step_armed);
        assert_eq!(live.tactile_obstacles.len(), 1);

        // Wait past 25 ms expiry -> poll prunes expired obstacle locally even without a new status.
        thread::sleep(Duration::from_millis(45));
        live.poll(&mount);
        assert!(
            live.tactile_obstacles.is_empty(),
            "expired tactile bump must prune locally without waiting for diagnostics"
        );

        // B4: Simulate completed epoch-1 -> epoch-2 reset: delayed epoch-1 and unidentified frames
        // must be rejected, while epoch-2 advances pi_frame and clears pose_uncertain cleanly.
        live.map_reset_min_frame = Some((1000, 2));
        let stale_ep1 = serde_json::json!({
            "started_unix_s": 1000,
            "motion": {},
            "world": {
                "map_epoch": 1,
                "mono_ms": 6000,
                "tactile_obstacles": [{
                    "id": 8, "x_m": 0.1, "y_m": 0.3, "radius_m": 0.08,
                    "dir": "front", "peak_mg": 500, "hits": 1, "expires_mono_ms": 90000
                }]
            },
            "host": {}
        });
        diag_tx.send(parse_status_diag(&stale_ep1)).unwrap();
        live.poll(&mount);
        assert!(
            live.tactile_obstacles.is_empty(),
            "delayed pre-reset epoch-1 status must not restore old bumps"
        );

        let no_frame = serde_json::json!({
            "motion": {},
            "world": {
                "mono_ms": 6100,
                "tactile_obstacles": [{
                    "id": 9, "x_m": 0.1, "y_m": 0.3, "radius_m": 0.08,
                    "dir": "left", "peak_mg": 500, "hits": 1, "expires_mono_ms": 90000
                }]
            },
            "host": {}
        });
        diag_tx.send(parse_status_diag(&no_frame)).unwrap();
        live.poll(&mount);
        assert!(
            live.tactile_obstacles.is_empty(),
            "status missing frame metadata must not populate obstacles once pi_frame is established"
        );

        let fresh_ep2 = serde_json::json!({
            "started_unix_s": 1000,
            "motion": {},
            "world": {
                "map_epoch": 2,
                "mono_ms": 6200,
                "pose_uncertain": false,
                "tactile_obstacles": []
            },
            "host": {}
        });
        diag_tx.send(parse_status_diag(&fresh_ep2)).unwrap();
        live.poll(&mount);
        assert_eq!(live.pi_frame, Some((1000, 2)));
        assert!(!live.motion_diag.pose_uncertain);
        assert!(live.tactile_obstacles.is_empty());
    }

    #[test]
    fn reset_frame_transitions_handle_scan_first_ack_first_n1_n3_and_n4() {
        let mount = Mount::mouse();
        let raw_hex = moused::hex_encode(&ring_bytes());

        // 1. B5 Scan-first ordering: epoch-2 scan advances pi_frame to (1000, 2), then HTTP ack
        // for (1000, 2) arrives -> must stay at (1000, 2), NOT lock out epoch-2 updates at epoch 3.
        let mut live_sf = LiveRoverState::new(6.0, DEFAULT_CELL_M, None);
        let (diag_tx, diag_rx) = mpsc::channel::<DiagMsg>();
        live_sf.diagnostics_worker = Some(DiagnosticsWorker {
            stop: Arc::new(AtomicBool::new(false)),
            poll_terrain: Arc::new(AtomicBool::new(false)),
            fast_terrain: Arc::new(AtomicBool::new(false)),
            fast_status: Arc::new(AtomicBool::new(false)),
            refresh_now: Arc::new(AtomicBool::new(false)),
            rx: diag_rx,
            _handle: thread::spawn(|| {}),
        });
        let w_tx = attach_mock_worker(&mut live_sf);
        live_sf.pi_frame = Some((1000, 1));
        live_sf.adopt_server_frame((1000, 2), false);
        assert_eq!(live_sf.pi_frame, Some((1000, 2)));
        // Idempotent second adoption of (1000, 2) with clear_landmarks=true does NOT bump to epoch 3.
        live_sf.landmarks.push(LiveLandmark {
            id: 1,
            name: "old".into(),
            kind: "box".into(),
            x_m: 0.2,
            y_m: 0.3,
            radius_m: 0.1,
            low_obstacle: true,
            note: String::new(),
        });
        assert!(live_sf.adopt_server_frame((1000, 2), true));
        assert_eq!(live_sf.pi_frame, Some((1000, 2)));
        assert!(live_sf.map_reset_min_frame.is_none());
        assert!(live_sf.landmarks.is_empty());
        assert!(live_sf.accepts_http_frame(Some((1000, 2))));

        // 2. B5 Ack-first ordering: HTTP reset adopts (1000, 2) first, then a queued epoch-1 scan
        // arrives -> stale epoch-1 scan MUST be dropped before integration!
        let ep1_before = live_sf.grid().counts();
        let stale_ev = StreamEvent::Scan {
            rig: SensorRig::Original,
            seq: 5,
            mono_ms: 500,
            crc_errors: 0,
            raw_hex,
            perception: Some(ScanEstimate {
                started_unix_s: 1000,
                cursor: 5,
                map_epoch: 1,
                map_revision: 5,
                pose: Pose::default(),
                integrated: true,
            }),
            airborne: false,
        };
        process_ndjson_line(&serde_json::to_string(&stale_ev).unwrap(), &w_tx);
        live_sf.poll(&mount);
        assert_eq!(
            live_sf.grid().counts(),
            ep1_before,
            "queued stale epoch-1 scan after epoch-2 reset must NOT integrate cells"
        );
        assert_eq!(live_sf.pi_frame, Some((1000, 2)));

        // 3. N1: UDP teleop feedback expires cleanly after LIVE_TELEOP_FRESH_TTL.
        let fresh_ts = LiveTeleopStatus {
            udp_active: true,
            updated_at: Some(Instant::now()),
            forward_clearance_m: Some(0.25),
            ..Default::default()
        };
        assert!(fresh_ts.is_fresh());
        let stale_ts = LiveTeleopStatus {
            udp_active: true,
            updated_at: Some(Instant::now() - LIVE_TELEOP_FRESH_TTL - Duration::from_millis(50)),
            forward_clearance_m: Some(1.345),
            ..Default::default()
        };
        assert!(!stale_ts.is_fresh());

        // 4. N4: DiagMsg::Status marks stage2_http_online=true even if initial /motion probe missed.
        let (s2_tx, _s2_rx) = mpsc::channel::<Stage2Cmd>();
        let (rep_tx, rep_rx) = mpsc::channel::<Stage2Reply>();
        live_sf.stage2_client = Some(Stage2Client {
            http_addr: "127.0.0.1:7421".into(),
            motion_gen: Arc::new(AtomicU64::new(0)),
            tx: s2_tx,
            rx: rep_rx,
            _handle: thread::spawn(|| {}),
        });
        assert!(!live_sf.stage2_http_online());
        let status_json = serde_json::json!({
            "started_unix_s": 1000,
            "motion": { "effective_forward_clearance_m": 0.42, "reflex_blocker": "low_tof" },
            "world": { "map_epoch": 2, "mono_ms": 1000 },
            "host": {}
        });
        diag_tx.send(parse_status_diag(&status_json)).unwrap();
        live_sf.poll(&mount);
        assert!(live_sf.stage2_http_online());
        assert_eq!(
            live_sf.motion_diag.effective_forward_clearance_m,
            Some(0.42)
        );
        assert_eq!(
            live_sf.motion_diag.reflex_blocker.as_deref(),
            Some("low_tof")
        );

        // 5. N3: Failed HTTP reset restores suspended tactile + tracked hazards cleanly.
        live_sf.tracked_low_obstacles.push(LiveTrackedLowObstacle {
            id: 3,
            x_m: 0.0,
            y_m: 0.35,
            z_m: 0.06,
            radius_m: 0.08,
            state: "observed".into(),
            hits: 2,
        });
        live_sf.tactile_obstacles.push(LiveTactileObstacle {
            id: 4,
            x_m: 0.1,
            y_m: 0.2,
            radius_m: 0.08,
            dir: "front".into(),
            peak_mg: 700,
            hits: 1,
            expires_at: Some(Instant::now() + Duration::from_secs(30)),
        });
        live_sf.reset_server_map_clean();
        assert!(live_sf.is_motion_locked());
        assert!(live_sf.tactile_obstacles.is_empty());
        rep_tx
            .send(Stage2Reply::ServerMapReset {
                ok: false,
                keep_landmarks: false,
                new_frame: None,
                dispatched_frame: Some((1000, 2)),
                message: "HTTP 500".into(),
            })
            .unwrap();
        live_sf.poll(&mount);
        assert!(!live_sf.is_motion_locked());
        assert_eq!(
            live_sf.tracked_low_obstacles.len(),
            1,
            "failed reset must restore suspended tracked low obstacles"
        );
        assert_eq!(
            live_sf.tactile_obstacles.len(),
            1,
            "failed reset must restore suspended tactile obstacles"
        );
    }

    #[test]
    fn console_page_stall_never_delays_emergency_stop_or_fast_terrain_and_disconnect_clears_state()
    {
        use std::io::{Read, Write};
        use std::net::TcpListener;

        let http_l = TcpListener::bind("127.0.0.1:0").unwrap();
        let http_addr = http_l.local_addr().unwrap();
        let _ = http_l.set_nonblocking(true);
        let tcp_l = TcpListener::bind("127.0.0.1:0").unwrap();
        let tcp_addr = tcp_l.local_addr().unwrap();
        let _ = tcp_l.set_nonblocking(true);

        let done = Arc::new(AtomicBool::new(false));
        let page_started = Arc::new(AtomicBool::new(false));
        let stop_seen_at = Arc::new(Mutex::new(None::<Instant>));
        let terrain_hits = Arc::new(AtomicU32::new(0));

        let done_http = Arc::clone(&done);
        let page_started_bg = Arc::clone(&page_started);
        let stop_seen_bg = Arc::clone(&stop_seen_at);
        let terrain_hits_bg = Arc::clone(&terrain_hits);

        // Concurrent loopback HTTP server: POST /console stalls 1.7s, GET /oled + /console stall
        // 900ms, while POST /stop and GET /terrain respond immediately.
        let http_srv = thread::spawn(move || {
            let mut handlers = Vec::new();
            while !done_http.load(Ordering::Relaxed) {
                let Ok((mut s, _)) = http_l.accept() else {
                    thread::sleep(Duration::from_millis(5));
                    continue;
                };
                let page_flag = Arc::clone(&page_started_bg);
                let stop_slot = Arc::clone(&stop_seen_bg);
                let terr_cnt = Arc::clone(&terrain_hits_bg);
                handlers.push(thread::spawn(move || {
                    let _ = s.set_nonblocking(false);
                    let mut buf = [0u8; 2048];
                    let n = s.read(&mut buf).unwrap_or(0);
                    let raw = String::from_utf8_lossy(&buf[..n]);
                    let line0 = raw.lines().next().unwrap_or("");
                    let body = if line0.starts_with("POST /console") {
                        page_flag.store(true, Ordering::Release);
                        thread::sleep(Duration::from_millis(1_700));
                        r#"{"ok":true}"#
                    } else if line0.starts_with("POST /stop") {
                        *stop_slot.lock().unwrap() = Some(Instant::now());
                        r#"{"ok":true}"#
                    } else if line0.starts_with("GET /oled") || line0.starts_with("GET /console") {
                        thread::sleep(Duration::from_millis(900));
                        r#"{"ok":true}"#
                    } else if line0.starts_with("GET /terrain") {
                        terr_cnt.fetch_add(1, Ordering::Relaxed);
                        r#"{"available":true,"valid":true,"state":"clear","raw_mm":[]}"#
                    } else {
                        r#"{"ok":true}"#
                    };
                    let resp = format!(
                        "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
                        body.len()
                    );
                    let _ = s.write_all(resp.as_bytes());
                }));
            }
            for h in handlers {
                let _ = h.join();
            }
        });

        let mut live = LiveRoverState::new(6.0, DEFAULT_CELL_M, Some(tcp_addr.to_string()));
        live.set_http_control_addr_override(Some(http_addr.to_string()));
        live.set_terrain_poll_enabled(true);
        live.terrain_fast_poll = true;
        live.set_displays_poll_enabled(true);
        live.connect();
        // Simulate UDP unavailable so emergency stop depends on Stage2Client HTTP POST /stop.
        live.teleop_udp = None;

        // B1: Start stalled POST /console, wait until server is inside the 1.7s stall, then E-Stop.
        assert!(live.set_console_page("canvas"));
        let wait_start = Instant::now();
        while !page_started.load(Ordering::Acquire) && wait_start.elapsed() < Duration::from_secs(2)
        {
            thread::sleep(Duration::from_millis(5));
        }
        assert!(
            page_started.load(Ordering::Acquire),
            "POST /console must be actively in flight"
        );

        let estop_t0 = Instant::now();
        let dispatch = live.emergency_stop_with_dispatch();
        assert!(dispatch.stage2_http_queued);

        let stop_deadline = Instant::now() + Duration::from_secs(2);
        while stop_seen_at.lock().unwrap().is_none() && Instant::now() < stop_deadline {
            thread::sleep(Duration::from_millis(5));
        }
        let stop_latency = stop_seen_at
            .lock()
            .unwrap()
            .expect("POST /stop must arrive")
            .saturating_duration_since(estop_t0);
        assert!(
            stop_latency < Duration::from_millis(300),
            "B1: stalled POST /console delayed emergency stop by {stop_latency:?}"
        );

        // N1: Verify fast terrain polling is not stalled by slow 900ms /oled + /console endpoints.
        let t_before = terrain_hits.load(Ordering::Relaxed);
        thread::sleep(Duration::from_millis(650));
        let t_delta = terrain_hits.load(Ordering::Relaxed) - t_before;
        assert!(
            t_delta >= 2,
            "N1: slow display endpoints must not stall fast terrain polling (got {t_delta} hits in 650ms)"
        );

        // B5: Disconnect clears cached power alert and display snapshots immediately.
        live.power = Some(LivePowerStatus {
            mono_ms: 100,
            state: PowerState::Charging,
            level: BatteryLevel::Ok,
            tether_state: TetherState::Connected,
            v_volts: 12.35,
            ema_v: 12.35,
            dv_dt_v_per_min: 0.0,
            soc_pct: 91.0,
            remaining_wh: 26.0,
            remaining_minutes: None,
            remaining_to_low_minutes: None,
            ema_load_w: Some(4.8),
            soc_calibrated: false,
            charge_alert_soc_pct: Some(90.0),
            charge_alert_reached: true,
            recent_event: None,
        });
        live.disconnect();
        assert!(live.power.is_none());
        assert!(live.oled_display.is_none());
        assert!(live.console_display.is_none());

        done.store(true, Ordering::Relaxed);
        let _ = http_srv.join();
    }
}
