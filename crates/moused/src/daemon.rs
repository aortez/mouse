//! Persistent multi-client `moused` daemon hub with continuous power monitoring,
//! opt-in Stage 2 supervised motion/gimbal control (`--enable-motion`), live Pi-side
//! 2D SLAM map / landmark / viewpoint endpoints, and built-in HTTP endpoints (`/health`,
//! `/status`, `/events`, `/logs`, `/chat`, `/metrics`, `/snapshot.jpg`, `/stream.mjpg`,
//! `/standby`, `/wake`, `/motion`, `/step`, `/waypoint`, `/path`, `/drive`, `/roam`,
//! `/stop`, `/gimbal`, `/tether`, `/lidar/sectors`, `/perception`, `/terrain`, `/map`,
//! `/map/reset`, `/viewpoints`, `/landmarks`).

mod camera_source;
mod console;
#[cfg(target_os = "linux")]
mod depth;
mod imu_flight;
pub use console::{
    CONSOLE_CANVAS_BYTES, CONSOLE_CANVAS_H, CONSOLE_CANVAS_W, ConsoleEventRecord, ConsoleImuSample,
};
pub use imu_flight::ImuFlightConfig;
use mouse_brain::terrain::{Alignment, Terrain};

use std::collections::VecDeque;
use std::fmt::Write as _;
use std::fs::File;
use std::io::{self, BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream, UdpSocket};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, SyncSender, TrySendError};
use std::sync::{Arc, Condvar, Mutex};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use mouse_sim::{
    comparison,
    frontier::ExplorePolicy,
    ld19,
    polar::{POLAR_MAX_RANGE_M, POLAR_SECTORS, PolarObservation},
    rig::CameraMount,
    roam::{RoamConfig, RoamController, RoamMode},
};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

#[cfg(unix)]
use crate::acoustic::run_live_acoustic_worker_with_standby;
use crate::acoustic::{
    AcousticConfig, AcousticFrameEvent, AcousticTracker, AcousticWorkerEvent,
    run_replay_acoustic_worker,
};
use crate::devices::{CameraHealth, DeviceEvalInput, DeviceHealthTracker, DevicesReport};
use crate::effectiveness::EffectivenessPolicy;
use crate::host::{HostMetricsTracker, HostSnapshot};
use crate::log::{self, LogLevel, RateLimitedCounter};
use crate::motion::{
    CMD_PERIOD_MS, DEFAULT_DRIVE_LEASE_MS, DriveRequest, GimbalRequest, MAX_LIDAR_AGE_MS,
    MAX_TELEMETRY_AGE_MS, MotionSupervisor, OledStatus, PathQueueEdit, PathQueueMode,
    PathWaypointFrame, StepMove, StepPose, StopReason, SupervisorOutputs, TelemetryInput,
    WorldPoseSample, encode_led_uart_line, encode_oled_uart_lines, oled_compact_header,
    oled_mood_frames, sanitize_oled_line, wrap_oled_text,
};
#[cfg(unix)]
use crate::motion::{ESP32_INIT_COMMANDS, ESP32_RESTORE_WATCHDOG_CMD, ESP32_ZERO_CMD};
use crate::oled_pixel::{
    OLED_BYTES, OLED_MOVING_MAX_WIRE_BYTES, OledMouseActor, OledScene, base64_encode,
    decode_oled_raw_bitmap_b64, decode_oled_rle_bitmap_b64,
};
use crate::power::{
    PendingPowerIo, PowerEvent, PowerEventKind, PowerSnapshot, PowerTracker, TetherState,
    append_jsonl_rotating, read_tether_gpio,
};
use crate::standby::{
    PhysicalWakeDetector, PhysicalWakeReason, PhysicalWakeSample, PhysicalWakeTrigger,
    PickupWakeHold, StandbyCoordinator, UsbPortPowerControl,
};
use crate::teleop::{MAX_TELEOP_PACKET_BYTES, TeleopOp, TeleopPacket, TeleopReply};
use crate::world::{LandmarkUpsert, MAX_TRAIL_POINTS, Navigation, PoseDto};
use crate::{PROTOCOL_VERSION, RevolutionFramer, StreamEvent, hex_decode, hex_encode};
#[cfg(unix)]
use crate::{ReadOnlySerial, ReadWriteSerial, parse_esp32_telemetry};
use mouse_brain::sensors::{Imu, Wheels};

const CLIENT_QUEUE_CAP: usize = 256;
const UART_QUEUE_CAP: usize = 64;
const CLIENT_WRITE_TIMEOUT: Duration = Duration::from_millis(500);
const POWER_HEARTBEAT_MS: u64 = 5_000;
const OLED_REFRESH_INTERVAL: Duration = Duration::from_secs(10);
const OLED_PIXEL_IDLE_INTERVAL: Duration = Duration::from_secs(1);
const OLED_PIXEL_MOVING_INTERVAL: Duration = Duration::from_millis(500);
const OLED_PIXEL_STANDBY_INTERVAL: Duration = Duration::from_secs(5);
const OLED_PIXEL_CRITICAL_INTERVAL: Duration = Duration::from_millis(500);
const OLED_STANDBY_SHIFT_INTERVAL_SECS: u64 = 60;
const OLED_MAX_ANIMATION_FRAMES: usize = 32;
const OLED_ANIM_MIN_FRAME_MS: u64 = 100;
const OLED_ANIM_MAX_FRAME_MS: u64 = 2_000;
const OLED_ANIM_DEFAULT_FRAME_MS: u64 = 200;
const OLED_HOST_CACHE_INTERVAL: Duration = Duration::from_secs(5);
const OLED_MIN_PIXEL_FW: u64 = 8;
const FAULT_LOG_COOLDOWN: Duration = Duration::from_secs(60);
const MAX_HTTP_HEADER_BYTES: usize = 4096;
const MAX_HTTP_BODY_BYTES: usize = 32 * 1024;
const MAX_RETAINED_CHAT: usize = 200;
const MAX_RETAINED_POWER_HISTORY: usize = 200;
const CHAT_LOG_MAX_BYTES: u64 = 512 * 1024;
const CHAT_LOG_BACKUPS: usize = 4;
pub const DEFAULT_STATUS_INTERVAL_SECS: u64 = 900;
const ROAM_DEFAULT_DURATION_S: f64 = 30.0;
const ROAM_MIN_DURATION_S: f64 = 3.0;
const ROAM_MAX_DURATION_S: f64 = 180.0;
const ROAM_DEFAULT_SPEED_MPS: f64 = 0.16;
const ROAM_MIN_SPEED_MPS: f64 = 0.08;
const ROAM_MAX_SPEED_MPS: f64 = 0.20;
const ROAM_DEFAULT_OMEGA_RPS: f64 = 1.20;
const ROAM_MIN_OMEGA_RPS: f64 = 0.40;
const ROAM_MAX_OMEGA_RPS: f64 = 1.60;
const ROAM_MIN_DISTANCE_M: f64 = 0.20;
const ROAM_MAX_DISTANCE_M: f64 = 25.0;
const ROAM_MIN_HOME_RADIUS_M: f64 = 0.40;
const ROAM_MAX_HOME_RADIUS_M: f64 = 8.0;
const ROAM_DEFAULT_RECENCY_S: f64 = 32.0;
const ROAM_MIN_RECENCY_S: f64 = 4.0;
const ROAM_MAX_RECENCY_S: f64 = 180.0;
const ROAM_DRIVE_LEASE_MS: u64 = 250;

/// Optional config-driven camera optics and mount pose loaded from JSON so
/// swapping lenses or mounts (e.g., a wide-angle CSI module) exposes real FOV
/// and pose in `hardware.camera` without code changes.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CameraProfile {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub horizontal_fov_deg: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vertical_fov_deg: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pose: Option<CameraMountPose>,
    #[serde(default)]
    pub projection_calibrated: bool,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CameraMountPose {
    pub forward_mm: f64,
    pub right_mm: f64,
    pub height_mm: f64,
    #[serde(default)]
    pub yaw_deg: f64,
    #[serde(default)]
    pub pitch_deg: f64,
    #[serde(default)]
    pub roll_deg: f64,
}

impl CameraProfile {
    pub fn validate(&self) -> Result<(), String> {
        if let Some(ref label) = self.label
            && (label.trim().is_empty() || label.len() > 80)
        {
            return Err("camera profile label must be 1..=80 non-empty chars".into());
        }
        if let Some(hfov) = self.horizontal_fov_deg
            && (!hfov.is_finite() || !(15.0..=175.0).contains(&hfov))
        {
            return Err("camera profile horizontal_fov_deg must be in 15..=175".into());
        }
        if let Some(vfov) = self.vertical_fov_deg
            && (!vfov.is_finite() || !(10.0..=160.0).contains(&vfov))
        {
            return Err("camera profile vertical_fov_deg must be in 10..=160".into());
        }
        if let Some(ref p) = self.pose {
            let finite = p.forward_mm.is_finite()
                && p.right_mm.is_finite()
                && p.height_mm.is_finite()
                && p.yaw_deg.is_finite()
                && p.pitch_deg.is_finite()
                && p.roll_deg.is_finite();
            if !finite
                || p.height_mm <= 0.0
                || p.height_mm > 1000.0
                || p.forward_mm.abs() > 500.0
                || p.right_mm.abs() > 500.0
                || p.yaw_deg.abs() > 180.0
                || p.pitch_deg.abs() > 90.0
                || p.roll_deg.abs() > 180.0
            {
                return Err(
                    "camera profile pose contains out-of-range or non-finite values".into(),
                );
            }
        }
        if self.projection_calibrated && (self.horizontal_fov_deg.is_none() || self.pose.is_none())
        {
            return Err(
                "camera profile with projection_calibrated=true requires horizontal_fov_deg and pose"
                    .into(),
            );
        }
        Ok(())
    }

    pub fn load(path: &Path) -> Result<Self, String> {
        let raw = std::fs::read_to_string(path)
            .map_err(|e| format!("cannot read camera profile {}: {e}", path.display()))?;
        let profile: Self = serde_json::from_str(&raw)
            .map_err(|e| format!("invalid camera profile {}: {e}", path.display()))?;
        profile.validate()?;
        Ok(profile)
    }
}

/// Optional config-driven front ToF mount and calibration label loaded from JSON
/// so swapping printed sensor mounts or refitting angles updates live `/terrain`
/// and `hardware.front_depth` while preserving built-in rig calibrations for older recordings.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DepthProfile {
    pub calibration: String,
    pub mount: mouse_sim::tof::Mount,
    /// When true, rotate incoming 8×8 frames 180° in-plane (e.g. upside-down rear PCB).
    #[serde(default)]
    pub rotate_180: bool,
}

impl DepthProfile {
    fn validate_calibration(&self) -> Result<(), String> {
        if self.calibration.trim().is_empty()
            || self.calibration.len() > 80
            || !self.calibration.bytes().all(|b| b.is_ascii_graphic())
        {
            return Err(
                "depth profile calibration must be 1..=80 printable ASCII characters without spaces"
                    .into(),
            );
        }
        Ok(())
    }

    pub fn validate(&self) -> Result<(), String> {
        self.validate_calibration()?;
        if !self.mount.is_valid() {
            return Err("depth profile mount contains out-of-range or non-finite values".into());
        }
        Ok(())
    }

    pub fn validate_rear(&self) -> Result<(), String> {
        self.validate_calibration()?;
        if !self.mount.is_valid_rear() {
            return Err(
                "rear depth profile mount must sit aft (forward_mm <= 0) and face aft (|yaw_right_deg| >= 135)"
                    .into(),
            );
        }
        Ok(())
    }

    pub fn load(path: &Path) -> Result<Self, String> {
        let raw = std::fs::read_to_string(path)
            .map_err(|e| format!("cannot read depth profile {}: {e}", path.display()))?;
        let profile: Self = serde_json::from_str(&raw)
            .map_err(|e| format!("invalid depth profile {}: {e}", path.display()))?;
        profile.validate()?;
        Ok(profile)
    }

    pub fn load_rear(path: &Path) -> Result<Self, String> {
        let raw = std::fs::read_to_string(path)
            .map_err(|e| format!("cannot read rear depth profile {}: {e}", path.display()))?;
        let profile: Self = serde_json::from_str(&raw)
            .map_err(|e| format!("invalid rear depth profile {}: {e}", path.display()))?;
        profile.validate_rear()?;
        Ok(profile)
    }
}

pub struct DaemonConfig {
    pub listen_addr: String,
    pub http_addr: Option<String>,
    pub teleop_addr: Option<String>,
    pub lidar_dev: String,
    pub rig: mouse_sim::rig::SensorRig,
    pub camera_mount: Option<CameraMount>,
    pub camera_profile: Option<CameraProfile>,
    pub depth_profile: Option<DepthProfile>,
    pub rear_depth_profile: Option<DepthProfile>,
    pub uart_dev: Option<String>,
    pub camera_dev: Option<String>,
    pub tof_dev: Option<String>,
    pub rear_tof_dev: Option<String>,
    pub console_dev: Option<String>,
    pub terrain_alignment: Option<Alignment>,
    pub imu_flight: Option<ImuFlightConfig>,
    pub power_log: Option<PathBuf>,
    pub power_state: Option<PathBuf>,
    pub chat_log: Option<PathBuf>,
    pub replay_bytes: Option<Vec<u8>>,
    pub status_interval_secs: u64,
    pub critical_shutdown_secs: u64,
    pub charge_alert_soc_pct: Option<f64>,
    pub idle_standby_secs: u64,
    pub usb_power_control: bool,
    pub usb_port_disable_paths: Option<Vec<PathBuf>>,
    pub tether_gpio_file: Option<PathBuf>,
    pub tether_gpio_active_low: bool,
    pub enable_motion: bool,
    pub effectiveness_policy: EffectivenessPolicy,
    pub acoustic: Option<AcousticConfig>,
    pub acoustic_replay_pcm: Option<Vec<u8>>,
}

impl Default for DaemonConfig {
    fn default() -> Self {
        Self {
            listen_addr: "127.0.0.1:7420".to_owned(),
            http_addr: None,
            teleop_addr: None,
            lidar_dev: "/dev/ttyUSB0".to_owned(),
            rig: Default::default(),
            camera_mount: None,
            camera_profile: None,
            depth_profile: None,
            rear_depth_profile: None,
            uart_dev: Some("/dev/ttyAMA0".to_owned()),
            camera_dev: Some("/dev/video0".to_owned()),
            tof_dev: None,
            rear_tof_dev: None,
            console_dev: None,
            terrain_alignment: None,
            imu_flight: None,
            power_log: None,
            power_state: None,
            chat_log: None,
            replay_bytes: None,
            status_interval_secs: DEFAULT_STATUS_INTERVAL_SECS,
            critical_shutdown_secs: 0,
            charge_alert_soc_pct: Some(crate::power::DEFAULT_CHARGE_ALERT_SOC_PCT),
            idle_standby_secs: 0,
            usb_power_control: true,
            usb_port_disable_paths: None,
            tether_gpio_file: None,
            tether_gpio_active_low: false,
            enable_motion: false,
            effectiveness_policy: EffectivenessPolicy::default(),
            acoustic: None,
            acoustic_replay_pcm: None,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ChatLogEntry {
    pub seq: u64,
    pub unix_s: u64,
    pub source: String,
    pub model: String,
    pub mission: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub answer: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scene_summary: Option<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub landmarks: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub suggested_bearing_deg: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub confidence: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub latency_ms: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vitals: Option<Value>,
}

#[derive(Deserialize)]
struct ChatLogPost {
    #[serde(default = "default_chat_source")]
    source: String,
    #[serde(default)]
    model: String,
    mission: String,
    #[serde(default)]
    answer: Option<String>,
    #[serde(default)]
    scene_summary: Option<String>,
    #[serde(default)]
    landmarks: Vec<String>,
    #[serde(default)]
    suggested_bearing_deg: Option<f32>,
    #[serde(default)]
    reason: Option<String>,
    #[serde(default)]
    confidence: Option<f32>,
    #[serde(default)]
    latency_ms: Option<u64>,
    #[serde(default)]
    vitals: Option<Value>,
}

fn default_chat_source() -> String {
    "client".to_owned()
}

#[derive(Clone, Debug, Serialize)]
struct PowerHistoryEntry {
    seq: u64,
    #[serde(flatten)]
    event: PowerEvent,
}

fn load_jsonl_tail<T: serde::de::DeserializeOwned>(path: &Path, max_items: usize) -> VecDeque<T> {
    let mut out = VecDeque::new();
    let Ok(file) = File::open(path) else {
        return out;
    };
    for line in BufReader::new(file).lines().map_while(Result::ok) {
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        if let Ok(item) = serde_json::from_str::<T>(trimmed) {
            if out.len() >= max_items {
                out.pop_front();
            }
            out.push_back(item);
        }
    }
    out
}

struct ClientSink {
    id: u64,
    tx: SyncSender<Arc<String>>,
}

#[derive(Clone, Debug, Default, Serialize)]
struct Esp32Diag {
    #[serde(flatten)]
    motor: Option<crate::motion::MotorProgress>,
    #[serde(skip_serializing_if = "Option::is_none")]
    fw: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    esp32_ms: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    esp32_seq: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    esp32_gyro_samples: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    current_a: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    power_w: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    ctrl_max_dt_us: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    ctrl_missed_deadlines: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    ticks_l: Option<i64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    ticks_r: Option<i64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    ina219_overflow: Option<bool>,
}

fn parse_esp32_diag(raw: &str) -> Option<Esp32Diag> {
    let v: Value = serde_json::from_str(raw.trim()).ok()?;
    let diag = Esp32Diag {
        motor: crate::motion::MotorProgress::parse(&v),
        fw: v.get("fw").and_then(Value::as_u64),
        esp32_ms: v.get("ms").and_then(Value::as_u64),
        esp32_seq: v.get("seq").and_then(Value::as_u64),
        esp32_gyro_samples: v.get("gn").and_then(Value::as_u64),
        current_a: v.get("ma").and_then(Value::as_f64).map(|ma| ma / 1000.0),
        power_w: v.get("mw").and_then(Value::as_f64).map(|mw| mw / 1000.0),
        ctrl_max_dt_us: v.get("dt").and_then(Value::as_u64),
        ctrl_missed_deadlines: v.get("miss").and_then(Value::as_u64),
        ticks_l: v.get("el").and_then(Value::as_i64),
        ticks_r: v.get("er").and_then(Value::as_i64),
        ina219_overflow: v
            .get("ovf")
            .and_then(|val| val.as_bool().or_else(|| val.as_u64().map(|n| n != 0))),
    };
    if diag.fw.is_some()
        || diag.esp32_ms.is_some()
        || diag.current_a.is_some()
        || diag.power_w.is_some()
        || diag.ctrl_max_dt_us.is_some()
    {
        Some(diag)
    } else {
        None
    }
}

type SafeShutdownHook = Arc<dyn Fn(&str) -> Result<(), String> + Send + Sync>;

enum ReplanTarget {
    World {
        goal_world: [f64; 2],
        standoff_m: f64,
    },
    Landmark {
        name: String,
        standoff_m: Option<f64>,
    },
}

struct PendingReplan {
    step_id: u64,
    target: ReplanTarget,
    remaining_attempts: u8,
}

fn roam_mode_str(mode: RoamMode) -> &'static str {
    match mode {
        RoamMode::Cruise => "cruise",
        RoamMode::Explore => "explore",
    }
}

struct ActiveRoam {
    id: u64,
    controller: RoamController,
    mode: RoamMode,
    started_ms: u64,
    last_tick_ms: u64,
    duration_s: f64,
    max_distance_m: Option<f64>,
    home_radius_m: Option<f64>,
    speed_mps: f64,
    max_omega_rps: f64,
    escaping: bool,
    target_xy: Option<[f64; 2]>,
    /// Directional straight retreat `(dir: +1 fwd / -1 rev, until_mono_ms)` queued after a
    /// front/rear tactile bump so Cruise opens swept-corner clearance before pivoting.
    tactile_retreat: Option<(i8, u64)>,
}

#[derive(Clone, Debug, Serialize)]
struct RoamSummary {
    id: u64,
    mode: &'static str,
    elapsed_s: f64,
    duration_s: f64,
    distance_m: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    max_distance_m: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    home_radius_m: Option<f64>,
    speed_mps: f64,
    stop_reason: String,
}

#[derive(Clone, Debug, Serialize)]
struct RoamStatus {
    active: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    id: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    mode: Option<&'static str>,
    elapsed_s: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    duration_s: Option<f64>,
    distance_m: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    max_distance_m: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    home_radius_m: Option<f64>,
    speed_mps: f64,
    escaping: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    target_xy: Option<[f64; 2]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    last_stop_reason: Option<String>,
}

/// Fold virtual keep-out landmarks (already in chassis body frame `+x_right, +y_fwd`)
/// into a `PolarObservation` so `RoamController` proactively curves around below-LiDAR
/// obstacles in addition to `MotionSupervisor`'s hard Reflex check.
fn fold_virtual_obstacles_into_polar(polar: &mut PolarObservation, points: &[(f32, f32)]) {
    let width_deg = 360.0 / POLAR_SECTORS as f64;
    for &(bx, by) in points {
        let sx = f64::from(bx);
        let sy = f64::from(by) - f64::from(polar.scanner_forward_m);
        let r = sx.hypot(sy) as f32;
        if !r.is_finite() || r <= 0.02 || r >= POLAR_MAX_RANGE_M {
            continue;
        }
        let b = sx.atan2(sy).to_degrees();
        let shifted = (b + 0.5 * width_deg).rem_euclid(360.0);
        let idx = ((shifted / width_deg).floor() as usize).min(POLAR_SECTORS - 1);
        let bin = &mut polar.bins[idx];
        if bin.masked {
            continue;
        }
        if bin.range_m.is_none_or(|cur| r < cur) {
            bin.range_m = Some(r);
            bin.missing = false;
            let prox = (1.0 - (r - 0.05) / (POLAR_MAX_RANGE_M - 0.05)).clamp(0.0, 1.0);
            bin.proximity = bin.proximity.max(prox);
        }
    }
}

/// The configured hardware is constant during a run. Device health, sample
/// freshness and whether gravity is trusted belong to the live observations.
impl DaemonConfig {
    pub fn depth_mount(&self) -> mouse_sim::tof::Mount {
        self.depth_profile
            .as_ref()
            .map_or_else(|| self.rig.depth(), |p| p.mount)
    }

    pub fn depth_calibration(&self) -> &str {
        self.depth_profile
            .as_ref()
            .map_or_else(|| self.rig.depth_calibration(), |p| p.calibration.as_str())
    }

    pub fn rear_depth_mount(&self) -> mouse_sim::tof::Mount {
        self.rear_depth_profile.as_ref().map_or(
            mouse_sim::tof::Mount {
                forward_mm: -104.2,
                height_mm: 109.0,
                yaw_right_deg: 180.0,
                pitch_down_deg: 15.0,
                roll_right_down_deg: 0.0,
            },
            |p| p.mount,
        )
    }

    pub fn rear_depth_calibration(&self) -> &str {
        self.rear_depth_profile
            .as_ref()
            .map_or("mouse_r02_rear_15_v1", |p| p.calibration.as_str())
    }

    /// Built-in R02 rear dock mounts the VL53L7CX upside-down (`rotate_180 = true`);
    /// an explicit `--rear-depth-profile` overrides this default.
    pub fn rear_depth_rotate_180(&self) -> bool {
        self.rear_depth_profile
            .as_ref()
            .is_none_or(|p| p.rotate_180)
    }

    fn hardware(&self) -> Value {
        let camera = match self.camera_dev.as_deref() {
            None => None,
            Some(camera_source::RPICAM) => Some("rpicam"),
            Some(_) => Some("v4l2"),
        };
        let mic = self.acoustic.as_ref().map(|a| a.sensor_id_and_frame().0);
        let mut camera_obj = serde_json::Map::new();
        camera_obj.insert(
            "mount".into(),
            json!(self.camera_mount.unwrap_or_else(|| self.rig.camera_mount())),
        );
        camera_obj.insert("source".into(), json!(camera));
        camera_obj.insert(
            "pose".into(),
            self.camera_profile
                .as_ref()
                .and_then(|p| p.pose.as_ref())
                .map_or(Value::Null, |pose| json!(pose)),
        );
        camera_obj.insert(
            "horizontal_fov_deg".into(),
            self.camera_profile
                .as_ref()
                .and_then(|p| p.horizontal_fov_deg)
                .map_or(Value::Null, |v| json!(v)),
        );
        if let Some(vfov) = self
            .camera_profile
            .as_ref()
            .and_then(|p| p.vertical_fov_deg)
        {
            camera_obj.insert("vertical_fov_deg".into(), json!(vfov));
        }
        if let Some(label) = self
            .camera_profile
            .as_ref()
            .and_then(|p| p.label.as_deref())
        {
            camera_obj.insert("profile_label".into(), json!(label));
        }
        camera_obj.insert(
            "projection_calibrated".into(),
            json!(
                self.camera_profile
                    .as_ref()
                    .is_some_and(|p| p.projection_calibrated)
            ),
        );
        json!({
            "schema": "mouse.hardware.v1",
            "sensor_rig": self.rig,
            "lidar": {
                "mount": self.rig.lidar(),
                "height_mm": self.rig.laser_height_mm(),
                "offset_inferred": !self.rig.is_original(),
            },
            "front_depth": {
                "enabled": self.tof_dev.is_some(),
                "mount": self.depth_mount(),
                "calibration": self.depth_calibration(),
                "imu_alignment_loaded": self.terrain_alignment.is_some(),
            },
            "rear_depth": {
                "enabled": self.rear_tof_dev.is_some(),
                "mount": self.rear_depth_mount(),
                "calibration": self.rear_depth_calibration(),
                "rotate_180": self.rear_depth_rotate_180(),
                "imu_alignment_loaded": self.terrain_alignment.is_some(),
            },
            "camera": Value::Object(camera_obj),
            "microphone": mic,
            "encoder_wheels": ["front_left", "front_right"],
        })
    }
}

#[derive(Clone, Debug)]
struct OledAnimation {
    frames: Vec<[u8; OLED_BYTES]>,
    durations_ms: Vec<u64>,
    loop_anim: bool,
    frame_idx: usize,
    frame_started_at: Instant,
}

impl OledAnimation {
    fn current_frame(&self) -> &[u8; OLED_BYTES] {
        &self.frames[self.frame_idx.min(self.frames.len().saturating_sub(1))]
    }

    fn current_duration(&self, driving: bool) -> Duration {
        let base_ms = self
            .durations_ms
            .get(self.frame_idx)
            .copied()
            .unwrap_or(OLED_ANIM_DEFAULT_FRAME_MS);
        let floor_ms = if driving {
            OLED_PIXEL_MOVING_INTERVAL.as_millis() as u64
        } else {
            OLED_ANIM_MIN_FRAME_MS
        };
        Duration::from_millis(base_ms.max(floor_ms))
    }

    fn is_finished_oneshot(&self) -> bool {
        !self.loop_anim && self.frame_idx + 1 >= self.frames.len()
    }

    fn is_due(&self, now: Instant, driving: bool) -> bool {
        if self.frames.len() <= 1 || self.is_finished_oneshot() {
            return false;
        }
        now.saturating_duration_since(self.frame_started_at) >= self.current_duration(driving)
    }

    /// Advance one step when the current frame duration has elapsed.
    fn advance_if_due(&mut self, now: Instant, driving: bool) -> bool {
        if !self.is_due(now, driving) {
            return false;
        }
        if self.frame_idx + 1 < self.frames.len() {
            self.frame_idx += 1;
        } else if self.loop_anim {
            self.frame_idx = 0;
        }
        self.frame_started_at = now;
        true
    }

    fn status_json(&self) -> Value {
        let avg_ms = if self.durations_ms.is_empty() {
            OLED_ANIM_DEFAULT_FRAME_MS
        } else {
            self.durations_ms.iter().sum::<u64>() / self.durations_ms.len() as u64
        };
        json!({
            "frame_count": self.frames.len(),
            "frame_index": self.frame_idx,
            "loop": self.loop_anim,
            "frame_ms": self.durations_ms.get(self.frame_idx).copied().unwrap_or(avg_ms),
            "avg_frame_ms": avg_ms,
        })
    }
}

#[derive(Clone, Debug)]
struct OledOverride {
    lines: [String; 4],
    mood: Option<String>,
    pixel_mood: Option<String>,
    text_line: Option<String>,
    speech_text: Option<String>,
    raw_bitmap: Option<[u8; OLED_BYTES]>,
    animation: Option<OledAnimation>,
    show_header: bool,
    expires_at: Option<Instant>,
    source: String,
}

#[derive(Clone, Debug)]
enum PendingOledTx {
    Pixel {
        fb: Box<[u8; OLED_BYTES]>,
        line: String,
    },
    Text {
        lines: [String; 4],
        uart_lines: Vec<String>,
    },
}

impl PendingOledTx {
    fn total_wire_bytes(&self) -> usize {
        match self {
            Self::Pixel { line, .. } => line.len(),
            Self::Text { uart_lines, .. } => uart_lines.iter().map(String::len).sum(),
        }
    }
}

#[derive(Clone, Debug)]
struct CachedOledHost {
    sampled_at: Instant,
    ipv4: Option<String>,
    wifi_rssi_dbm: Option<f64>,
    cpu_temp_c: Option<f64>,
}

impl OledOverride {
    fn is_expired(&self, now: Instant) -> bool {
        self.expires_at.is_some_and(|exp| now >= exp)
    }

    fn is_priority_override(&self) -> bool {
        self.source != "activity"
    }
}

struct HubState {
    hardware: Arc<Value>,
    source: String,
    started_at: Instant,
    started_unix_s: u64,
    power: PowerTracker,
    power_history: VecDeque<PowerHistoryEntry>,
    next_power_seq: u64,
    chat_log_path: Option<PathBuf>,
    chat_history: VecDeque<ChatLogEntry>,
    next_chat_seq: u64,
    host: Arc<Mutex<HostMetricsTracker>>,
    devices: DeviceHealthTracker,
    standby: Arc<StandbyCoordinator>,
    teleop_port: Option<u16>,
    acoustic: Option<AcousticTracker>,
    console: Option<console::ConsoleState>,
    lift: console::LiftInterlockState,
    front_tof_configured: bool,
    rear_tof_configured: bool,
    gimbal_quiet_after_ms: u64,
    last_motion_active_ms: Option<u64>,
    motion: MotionSupervisor,
    world: Navigation,
    terrain: Option<Terrain>,
    pending_replan: Option<PendingReplan>,
    active_step_start_pose: Option<(u64, StepPose)>,
    active_roam: Option<ActiveRoam>,
    last_roam: Option<RoamSummary>,
    next_roam_id: u64,
    uart_tx: Option<SyncSender<String>>,
    urgent_uart_queue: VecDeque<String>,
    #[cfg(unix)]
    uart_wake: Option<UartWakeTx>,
    tether_gpio_file: Option<PathBuf>,
    tether_gpio_active_low: bool,
    last_gpio_poll: Instant,
    on_safe_shutdown: Option<SafeShutdownHook>,
    operator_shutdown_initiated: bool,
    critical_shutdown_initiated: bool,
    standby_physical_wake: PhysicalWakeDetector,
    pending_physical_wake: Option<(u64, PhysicalWakeTrigger)>,
    pending_charger_attach_wake_epoch: Option<u64>,
    pending_charge_target_wake_attempt: Option<u64>,
    pickup_wake_hold: PickupWakeHold,
    last_oled_refresh: Instant,
    oled_dirty: bool,
    oled_override: Option<OledOverride>,
    oled_last_lines: [String; 4],
    oled_written_text: Option<[String; 4]>,
    oled_frame: u64,
    oled_actor: OledMouseActor,
    pending_oled_tx: Option<PendingOledTx>,
    cached_oled_host: Option<CachedOledHost>,
    led_io4: u8,
    led_io5: u8,
    last_power_broadcast_ms: Option<u64>,
    last_telemetry: Option<StreamEvent>,
    esp32_diag: Option<Esp32Diag>,
    last_scan_mono_ms: Option<u64>,
    scans_total: u64,
    crc_errors_total: u64,
    telemetry_total: u64,
    imu_flight: Option<imu_flight::Input>,
    servo_errors_total: u64,
    next_client_id: u64,
    clients: Vec<ClientSink>,
    esp32_seen: bool,
    crc_warn_limiter: RateLimitedCounter,
    miss_warn_limiter: RateLimitedCounter,
    prev_status_scans: u64,
    prev_status_tel: u64,
    prev_status_crc: u64,
}

impl HubState {
    #[allow(clippy::too_many_arguments)]
    fn new(
        source: String,
        started_at: Instant,
        power_log: Option<PathBuf>,
        power_state: Option<PathBuf>,
        critical_shutdown_secs: u64,
        tether_gpio_file: Option<PathBuf>,
        tether_gpio_active_low: bool,
        chat_log: Option<PathBuf>,
        enable_motion: bool,
        uart_tx: Option<SyncSender<String>>,
    ) -> Self {
        let mut power_history = VecDeque::new();
        let mut next_power_seq = 1u64;
        if let Some(ref p) = power_log {
            for ev in load_jsonl_tail::<PowerEvent>(p, MAX_RETAINED_POWER_HISTORY) {
                power_history.push_back(PowerHistoryEntry {
                    seq: next_power_seq,
                    event: ev,
                });
                next_power_seq += 1;
            }
        }
        let mut chat_history = VecDeque::new();
        let mut next_chat_seq = 1u64;
        if let Some(ref p) = chat_log {
            for mut entry in load_jsonl_tail::<ChatLogEntry>(p, MAX_RETAINED_CHAT) {
                if entry.seq == 0 {
                    entry.seq = next_chat_seq;
                }
                next_chat_seq = next_chat_seq.max(entry.seq + 1);
                chat_history.push_back(entry);
            }
        }
        let landmarks_path = chat_log
            .as_ref()
            .or(power_log.as_ref())
            .map(|p| p.with_file_name("landmarks.json"));
        let world = Navigation::with_source(
            landmarks_path,
            if source == "replay" {
                mouse_brain::Source::Replay
            } else {
                mouse_brain::Source::Live
            },
        );
        let mut motion = MotionSupervisor::new(enable_motion);
        motion.set_virtual_obstacles(world.low_obstacle_body_points());
        motion.set_rear_drop_points(world.rear_drop_body_points());
        let p = world.pose();
        motion.set_world_pose(Some(WorldPoseSample {
            x_m: p.x_m,
            y_m: p.y_m,
            heading_deg: p.heading_deg,
            map_revision: world.map_revision(),
        }));
        let mut power = PowerTracker::with_config(power_log, power_state, critical_shutdown_secs);
        if let Some(ref gpio_path) = tether_gpio_file {
            let (gpio_state, gpio_src) = match read_tether_gpio(gpio_path, tether_gpio_active_low) {
                Some(st) => (st, "gpio_switch"),
                None => (TetherState::Unknown, "gpio_switch_error"),
            };
            if let Some(ev) = power.set_tether_state(gpio_state, gpio_src, 0, now_unix_s()) {
                power_history.push_back(PowerHistoryEntry {
                    seq: next_power_seq,
                    event: ev,
                });
                next_power_seq += 1;
            }
        }
        let devices = DeviceHealthTracker::new(None, None, source == "replay");
        let standby = Arc::new(StandbyCoordinator::new(
            0,
            UsbPortPowerControl::disabled(),
            false,
            false,
            false,
        ));
        Self {
            hardware: Arc::new(Value::Null),
            source,
            started_at,
            started_unix_s: now_unix_s(),
            power,
            power_history,
            next_power_seq,
            chat_log_path: chat_log,
            chat_history,
            next_chat_seq,
            host: Arc::new(Mutex::new(HostMetricsTracker::new())),
            devices,
            standby,
            teleop_port: None,
            acoustic: None,
            console: None,
            lift: console::LiftInterlockState::default(),
            front_tof_configured: false,
            rear_tof_configured: false,
            gimbal_quiet_after_ms: 0,
            last_motion_active_ms: None,
            motion,
            world,
            terrain: None,
            pending_replan: None,
            active_step_start_pose: None,
            active_roam: None,
            last_roam: None,
            next_roam_id: 1,
            uart_tx,
            urgent_uart_queue: VecDeque::new(),
            #[cfg(unix)]
            uart_wake: None,
            tether_gpio_file,
            tether_gpio_active_low,
            last_gpio_poll: started_at,
            on_safe_shutdown: None,
            operator_shutdown_initiated: false,
            critical_shutdown_initiated: false,
            standby_physical_wake: PhysicalWakeDetector::new(),
            pending_physical_wake: None,
            pending_charger_attach_wake_epoch: None,
            pending_charge_target_wake_attempt: None,
            pickup_wake_hold: PickupWakeHold::new(),
            last_oled_refresh: started_at - OLED_REFRESH_INTERVAL,
            oled_dirty: true,
            oled_override: None,
            oled_last_lines: [String::new(), String::new(), String::new(), String::new()],
            oled_written_text: None,
            oled_frame: 0,
            oled_actor: OledMouseActor::new(),
            pending_oled_tx: None,
            cached_oled_host: None,
            led_io4: 0,
            led_io5: 0,
            last_power_broadcast_ms: None,
            last_telemetry: None,
            esp32_diag: None,
            last_scan_mono_ms: None,
            scans_total: 0,
            crc_errors_total: 0,
            telemetry_total: 0,
            imu_flight: None,
            servo_errors_total: 0,
            next_client_id: 1,
            clients: Vec::new(),
            esp32_seen: false,
            crc_warn_limiter: RateLimitedCounter::new(FAULT_LOG_COOLDOWN),
            miss_warn_limiter: RateLimitedCounter::new(FAULT_LOG_COOLDOWN),
            prev_status_scans: 0,
            prev_status_tel: 0,
            prev_status_crc: 0,
        }
    }

    fn record_power_history(&mut self, ev: PowerEvent) {
        let seq = self.next_power_seq;
        self.next_power_seq += 1;
        if self.power_history.len() >= MAX_RETAINED_POWER_HISTORY {
            self.power_history.pop_front();
        }
        self.power_history
            .push_back(PowerHistoryEntry { seq, event: ev });
    }

    fn power_history_entries(&self, since: Option<u64>, limit: usize) -> Vec<PowerHistoryEntry> {
        let cap = limit.clamp(1, MAX_RETAINED_POWER_HISTORY);
        let filtered: Vec<PowerHistoryEntry> = self
            .power_history
            .iter()
            .filter(|e| since.is_none_or(|s| e.seq > s))
            .cloned()
            .collect();
        if filtered.len() > cap {
            filtered[filtered.len() - cap..].to_vec()
        } else {
            filtered
        }
    }

    fn record_chat(&mut self, req: ChatLogPost) -> ChatLogEntry {
        let seq = self.next_chat_seq;
        self.next_chat_seq += 1;
        let entry = ChatLogEntry {
            seq,
            unix_s: now_unix_s(),
            source: req.source,
            model: req.model,
            mission: req.mission,
            answer: req.answer,
            scene_summary: req.scene_summary,
            landmarks: req.landmarks,
            suggested_bearing_deg: req.suggested_bearing_deg,
            reason: req.reason,
            confidence: req.confidence,
            latency_ms: req.latency_ms,
            vitals: req.vitals,
        };
        if self.chat_history.len() >= MAX_RETAINED_CHAT {
            self.chat_history.pop_front();
        }
        self.chat_history.push_back(entry.clone());
        if let Some(ref path) = self.chat_log_path {
            let _ = append_jsonl_rotating(path, &entry, CHAT_LOG_MAX_BYTES, CHAT_LOG_BACKUPS);
        }
        let q_preview: String = entry.mission.chars().take(60).collect();
        let a_preview: String = entry
            .answer
            .as_deref()
            .or(entry.scene_summary.as_deref())
            .unwrap_or("")
            .chars()
            .take(80)
            .collect();
        log::info(
            "chat",
            &format!(
                "#{} [{}] {} Q=\"{}\" A=\"{}\"",
                entry.seq, entry.source, entry.model, q_preview, a_preview
            ),
        );
        entry
    }

    fn chat_entries(&self, since: Option<u64>, limit: usize) -> Vec<ChatLogEntry> {
        let cap = limit.clamp(1, MAX_RETAINED_CHAT);
        let filtered: Vec<ChatLogEntry> = self
            .chat_history
            .iter()
            .filter(|e| since.is_none_or(|s| e.seq > s))
            .cloned()
            .collect();
        if filtered.len() > cap {
            filtered[filtered.len() - cap..].to_vec()
        } else {
            filtered
        }
    }

    fn mono_ms(&self) -> u64 {
        self.started_at.elapsed().as_millis() as u64
    }

    fn mono_us(&self) -> u64 {
        self.started_at.elapsed().as_micros() as u64
    }

    fn is_busy(&self, camera_active: bool) -> bool {
        !self.clients.is_empty()
            || !self.motion.is_idle()
            || self.active_roam.is_some()
            || camera_active
    }

    fn roam_status(&self, now_ms: u64) -> RoamStatus {
        if let Some(r) = &self.active_roam {
            let elapsed_s =
                ((now_ms.saturating_sub(r.started_ms) as f64 / 1000.0) * 100.0).round() / 100.0;
            let distance_m = (r.controller.distance_m() * 1000.0).round() / 1000.0;
            RoamStatus {
                active: true,
                id: Some(r.id),
                mode: Some(roam_mode_str(r.mode)),
                elapsed_s,
                duration_s: Some(r.duration_s),
                distance_m,
                max_distance_m: r.max_distance_m,
                home_radius_m: r.home_radius_m,
                speed_mps: r.speed_mps,
                escaping: r.escaping,
                target_xy: r.target_xy,
                last_stop_reason: None,
            }
        } else if let Some(last) = &self.last_roam {
            RoamStatus {
                active: false,
                id: Some(last.id),
                mode: Some(last.mode),
                elapsed_s: last.elapsed_s,
                duration_s: Some(last.duration_s),
                distance_m: last.distance_m,
                max_distance_m: last.max_distance_m,
                home_radius_m: last.home_radius_m,
                speed_mps: last.speed_mps,
                escaping: false,
                target_xy: None,
                last_stop_reason: Some(last.stop_reason.clone()),
            }
        } else {
            RoamStatus {
                active: false,
                id: None,
                mode: None,
                elapsed_s: 0.0,
                duration_s: None,
                distance_m: 0.0,
                max_distance_m: None,
                home_radius_m: None,
                speed_mps: 0.0,
                escaping: false,
                target_xy: None,
                last_stop_reason: None,
            }
        }
    }

    fn motion_status_json(&self, now_ms: u64) -> Value {
        let mut val = serde_json::to_value(self.motion.status(now_ms)).unwrap_or_default();
        if let Some(obj) = val.as_object_mut() {
            obj.insert("roam".into(), json!(self.roam_status(now_ms)));
            obj.insert(
                "effective_forward_clearance_m".into(),
                json!(self.motion.effective_forward_clearance_m()),
            );
            obj.insert(
                "virtual_forward_clearance_m".into(),
                json!(self.motion.virtual_forward_clearance_m()),
            );
            obj.insert("reflex_blocker".into(), json!(self.motion.reflex_blocker()));
            obj.insert("lift_latched".into(), json!(self.lift.latched));
            obj.insert(
                "lift_hold_active".into(),
                json!(self.lift.hold_until_mono_ms.is_some()),
            );
            obj.insert(
                "lift_event_id".into(),
                json!((self.lift.event_id > 0).then_some(self.lift.event_id)),
            );
            obj.insert("lift_count".into(), json!(self.lift.count));
            if self.lift.is_airborne() {
                obj.insert(
                    "lift_ground_clearance".into(),
                    json!(self.tof_ground_status_for_lift_clear(now_ms)),
                );
            }
            if let Some(ref c) = self.console
                && let Some(surf) = c.surface_snapshot(now_ms)
            {
                obj.insert("surface".into(), json!(surf));
            }
        }
        val
    }

    fn observe_roam_polar(&self, now_ms: u64) -> Result<PolarObservation, String> {
        let current = self.world.point();
        let snap = current
            .at(now_ms.max(current.decision_ms()))
            .map_err(|e| format!("perception clock error: {e}"))?;
        let mut polar = snap
            .observe(mouse_brain::PolarV1 {
                goal_xy_m: None,
                max_age_ms: MAX_LIDAR_AGE_MS,
            })
            .map_err(|e| format!("LiDAR scan unavailable or stale: {e}"))?;
        let virtual_pts = self.world.low_obstacle_body_points_at(now_ms);
        if !virtual_pts.is_empty() {
            fold_virtual_obstacles_into_polar(&mut polar, &virtual_pts);
        }
        Ok(polar)
    }

    fn finish_roam(
        &mut self,
        now_ms: u64,
        reason: impl Into<String>,
        stop_wheels: Option<StopReason>,
    ) {
        let Some(r) = self.active_roam.take() else {
            return;
        };
        let reason = reason.into();
        let elapsed_s =
            ((now_ms.saturating_sub(r.started_ms) as f64 / 1000.0) * 100.0).round() / 100.0;
        let distance_m = (r.controller.distance_m() * 1000.0).round() / 1000.0;
        let mode_str = roam_mode_str(r.mode);
        log::info(
            "roam",
            &format!(
                "roam #{} ({mode_str}) finished reason={reason} elapsed={elapsed_s:.1}s dist={distance_m:.2}m",
                r.id
            ),
        );
        self.last_roam = Some(RoamSummary {
            id: r.id,
            mode: mode_str,
            elapsed_s,
            duration_s: r.duration_s,
            distance_m,
            max_distance_m: r.max_distance_m,
            home_radius_m: r.home_radius_m,
            speed_mps: r.speed_mps,
            stop_reason: reason,
        });
        if let Some(sr) = stop_wheels
            && !self.motion.is_idle()
        {
            let out = self.motion.stop(now_ms, sr);
            self.apply_motion_outputs(now_ms, out);
        }
        // Clear transient activity captions when roam ends and defer OLED rendering so
        // safety/wheel-zero commands always hit UART ahead of display traffic.
        if self
            .oled_override
            .as_ref()
            .is_some_and(|ov| ov.source == "activity")
        {
            self.oled_override = None;
        }
        self.mark_oled_dirty();
    }

    pub(super) fn has_front_tof(&self) -> bool {
        self.front_tof_configured
            || self.world.depth_override.is_some()
            || self.world.front_tof_seen()
    }

    pub(super) fn has_rear_tof(&self) -> bool {
        self.rear_tof_configured
            || self.world.rear_depth_override.is_some()
            || self.world.rear_tof_seen()
    }

    /// Return `(front_latest_ms, rear_latest_ms)` when both front and rear ToF rolling windows
    /// currently observe drops within the temporal-coherence window (`<= DUAL_TOF_MAX_AGE_MS`,
    /// inter-sensor skew `<= DUAL_TOF_MAX_SKEW_MS`, and overlapping burst capture intervals).
    pub(super) fn raw_dual_tof_drop_timestamps(&self, now_ms: u64) -> Option<(u64, u64)> {
        let front = self.world.live_front_hazard(now_ms);
        let rear = self.world.live_rear_hazard(now_ms);
        if !front.available
            || front.drop_points.is_empty()
            || !rear.available
            || rear.drop_points.is_empty()
        {
            return None;
        }
        let (f_start, f_end) = (front.burst_start_ms?, front.latest_ms?);
        let (r_start, r_end) = (rear.burst_start_ms?, rear.latest_ms?);
        if now_ms.saturating_sub(f_end) > console::DUAL_TOF_MAX_AGE_MS
            || now_ms.saturating_sub(r_end) > console::DUAL_TOF_MAX_AGE_MS
        {
            return None;
        }
        if f_end.abs_diff(r_end) > console::DUAL_TOF_MAX_SKEW_MS {
            return None;
        }
        if f_start > r_end || r_start > f_end {
            return None;
        }
        Some((f_end, r_end))
    }

    /// Centralized predicate for confirmed simultaneous front+rear ToF drops across cutout,
    /// motion gating, SLAM suppression, and console telemetry.
    pub(super) fn is_dual_tof_drop_confirmed_at(&self, now_ms: u64) -> bool {
        self.lift.dual_tof_episode_active && self.raw_dual_tof_drop_timestamps(now_ms).is_some()
    }

    /// Evaluate ToF ground-contact corroboration for lift clearance, distinguishing genuinely
    /// unconfigured ToFs (e.g. IMU-only bench/replay setups) from missing, stale, invalid,
    /// pre-lift, or standby observations on configured sensors.
    pub(super) fn tof_ground_status_for_lift_clear(
        &self,
        now_ms: u64,
    ) -> console::TofGroundClearance {
        let front_configured = self.has_front_tof();
        let rear_configured = self.has_rear_tof();
        let front = self.world.live_front_hazard(now_ms);
        let rear = self.world.live_rear_hazard(now_ms);
        let cutoff_ms = self.lift.detected_mono_ms.unwrap_or(0);
        let front_post_lift =
            front.available && front.burst_start_ms.is_some_and(|t| t >= cutoff_ms);
        let rear_post_lift = rear.available && rear.burst_start_ms.is_some_and(|t| t >= cutoff_ms);

        let (grounded, reason) = if self.standby.is_standby() {
            (false, "standby_active")
        } else if !front_configured && !rear_configured {
            (true, "no_tof_configured")
        } else if (front_configured && !front.available) || (rear_configured && !rear.available) {
            (false, "tof_unavailable")
        } else if (front_configured && !front.drop_points.is_empty())
            || (rear_configured && !rear.drop_points.is_empty())
        {
            (false, "tof_drop_active")
        } else if (front_configured && !front_post_lift) || (rear_configured && !rear_post_lift) {
            (false, "pre_lift_tof_observation")
        } else if (front_configured && front.floor_points >= console::MIN_CONFIRMED_FLOOR_POINTS)
            || (rear_configured && rear.floor_points >= console::MIN_CONFIRMED_FLOOR_POINTS)
        {
            (true, "ok")
        } else {
            (false, "no_floor_support")
        };

        console::TofGroundClearance {
            grounded,
            reason,
            front_configured,
            rear_configured,
            front_available: front.available,
            rear_available: rear.available,
            front_age_ms: front.age_ms,
            rear_age_ms: rear.age_ms,
            front_floor_points: front.floor_points,
            rear_floor_points: rear.floor_points,
            front_drop_points: front.drop_points.len(),
            rear_drop_points: rear.drop_points.len(),
            front_post_lift,
            rear_post_lift,
        }
    }

    pub(super) fn invalidate_console_imu_session(&mut self) {
        if let Some(ref mut c) = self.console {
            c.invalidate_imu_session();
        }
        self.lift.reset_ground_rest();
    }

    fn motion_block_reason_at(&self, now_ms: u64) -> Option<String> {
        if self.operator_shutdown_initiated
            || self.critical_shutdown_initiated
            || self.standby.is_host_poweroff_pending()
        {
            return Some("host shutdown in progress".to_owned());
        }
        if self.standby.is_standby() {
            return Some("low-power standby active".to_owned());
        }
        if self.pickup_wake_hold.is_active() {
            return Some(
                "provisional hold after pickup wake: place rover flat on floor".to_owned(),
            );
        }
        if let Some(reason) = self.lift.block_reason() {
            return Some(reason);
        }
        if self.is_dual_tof_drop_confirmed_at(now_ms) {
            return Some("rover lifted (simultaneous front and rear ToF drop detected)".to_owned());
        }
        self.power.motion_block_reason_at(now_ms)
    }

    /// Explicitly acknowledge and clear a lift interlock ONLY when wheels are idle, ToF ground
    /// confirmation succeeds (when ToF is configured), and fresh (<= `MAX_TELEMETRY_AGE_MS`),
    /// post-lift stationary ESP32 telemetry corroborates the stop.
    pub(super) fn acknowledge_lift_with_diagnostics(
        &mut self,
        expected_event_id: Option<u64>,
    ) -> console::LiftAckDiagnostics {
        let now_ms = self.mono_ms();
        let tof_clearance = self.tof_ground_status_for_lift_clear(now_ms);
        let lift_event_id = self.lift.event_id;
        let cutoff_ms = self.lift.detected_mono_ms.unwrap_or(0);
        let active_id = (lift_event_id > 0).then_some(lift_event_id);

        if !self.lift.is_airborne() {
            return console::LiftAckDiagnostics {
                acknowledged: false,
                reason: "no_active_lift",
                lift_event_id: active_id,
                tof_clearance,
            };
        }
        if let Some(req_id) = expected_event_id
            && (req_id == 0 || req_id != lift_event_id)
        {
            return console::LiftAckDiagnostics {
                acknowledged: false,
                reason: "lift_event_id_mismatch",
                lift_event_id: active_id,
                tof_clearance,
            };
        }
        if !self.motion.is_idle() {
            return console::LiftAckDiagnostics {
                acknowledged: false,
                reason: "motion_not_idle",
                lift_event_id: active_id,
                tof_clearance,
            };
        }
        if !tof_clearance.grounded {
            return console::LiftAckDiagnostics {
                acknowledged: false,
                reason: tof_clearance.reason,
                lift_event_id: active_id,
                tof_clearance,
            };
        }
        // When motion is enabled, missing, stale (>200 ms), moving, or pre-lift telemetry
        // MUST NOT clear the lift latch.
        let stationary_post_lift = if self.motion.is_enabled() {
            self.last_telemetry.as_ref().is_some_and(|ev| match ev {
                StreamEvent::Telemetry {
                    mono_ms,
                    l_mps,
                    r_mps,
                    ..
                } => {
                    now_ms.saturating_sub(*mono_ms) <= crate::motion::MAX_TELEMETRY_AGE_MS
                        && *mono_ms >= cutoff_ms
                        && l_mps.abs() <= 0.01
                        && r_mps.abs() <= 0.01
                }
                _ => false,
            })
        } else {
            true
        };
        if !stationary_post_lift {
            return console::LiftAckDiagnostics {
                acknowledged: false,
                reason: "telemetry_not_stationary_post_lift",
                lift_event_id: active_id,
                tof_clearance,
            };
        }
        if self.lift.clear_interlock() {
            if let Some(ref mut c) = self.console {
                c.dirty = true;
            }
            self.mark_oled_dirty();
        }
        console::LiftAckDiagnostics {
            acknowledged: true,
            reason: "acknowledged",
            lift_event_id: active_id,
            tof_clearance,
        }
    }

    pub(super) fn acknowledge_lift_if_stationary(
        &mut self,
        expected_event_id: Option<u64>,
    ) -> bool {
        self.acknowledge_lift_with_diagnostics(expected_event_id)
            .acknowledged
    }

    pub(super) fn sync_console_surface_to_motion(&mut self, now_ms: u64) {
        let ctx = self
            .console
            .as_ref()
            .and_then(|c| c.surface_snapshot(now_ms))
            .map(|s| (s.surface, s.vib_rms_mg, s.rough_active));
        self.motion.set_surface_context(ctx);
    }

    /// Shared operator shutdown entry used by both `POST /shutdown` and Console `power_off`.
    /// Immediately cancels replanning/roam/motion, latches the shutdown interlock, updates
    /// OLED/Console notices, and returns deferred power disk I/O to flush outside `hub.lock()`.
    pub(super) fn begin_operator_shutdown(&mut self, reason: &str) -> (PowerEvent, PendingPowerIo) {
        let now_ms = self.mono_ms();
        let unix_s = now_unix_s();
        self.pending_replan = None;
        self.finish_roam(now_ms, reason, None);
        let stop_out = self.motion.stop(now_ms, StopReason::OperatorStop);
        self.apply_motion_outputs(now_ms, stop_out);
        self.operator_shutdown_initiated = true;
        self.standby.set_physical_wake_inhibited_flag(true);
        self.reset_standby_physical_wake();
        self.clear_charge_alert_state();
        self.oled_dirty = true;
        if let Some(ref mut c) = self.console {
            c.dirty = true;
        }
        let (ev, pending_io) = self
            .power
            .record_operator_shutdown_deferred(now_ms, unix_s, reason);
        log::info("power", &ev.detail);
        self.record_power_history(ev.clone());
        self.force_refresh_oled();
        let power_ev = build_power_stream_event(now_ms, &self.power.snapshot(), Some(&ev));
        self.broadcast_event(&power_ev);
        (ev, pending_io)
    }

    fn start_roam(&mut self, now_ms: u64, cfg: RoamConfig) -> (u16, Value) {
        if !self.motion.is_enabled() {
            return (
                403,
                json!({"error": "motion disabled (start moused with --enable-motion)"}),
            );
        }
        self.refresh_tether_gpio(true);
        self.enforce_tether_motion_veto(now_ms);
        let p = self.power.snapshot();
        if let Some(err) = self.motion_block_reason_at(now_ms) {
            return (
                409,
                json!({
                    "error": err,
                    "tether_state": p.tether_state,
                    "charging_estimate": p.state,
                }),
            );
        }
        if self.active_roam.is_some() {
            return (
                409,
                json!({
                    "error": "roam already active; call POST /stop first",
                    "roam": self.roam_status(now_ms),
                }),
            );
        }
        if !self.motion.is_idle() {
            return (
                409,
                json!({"error": "motion already active; call POST /stop first"}),
            );
        }

        let polar = match self.observe_roam_polar(now_ms) {
            Ok(p) => p,
            Err(msg) => return (503, json!({"error": msg})),
        };

        let mut controller = RoamController::new(cfg);
        let pose = self.world.pose();
        let time_s = now_ms as f64 / 1000.0;
        let out = {
            let grid = self.world.planning_grid_at(now_ms);
            controller.step(pose, &polar, &grid, time_s, CMD_PERIOD_MS as f64 / 1000.0)
        };

        let duration_s = cfg.max_duration_s.unwrap_or(ROAM_DEFAULT_DURATION_S);
        if out.done {
            let id = self.next_roam_id;
            self.next_roam_id += 1;
            let stop_reason = if cfg.mode == RoamMode::Explore {
                "frontiers_complete"
            } else {
                "budget_complete"
            };
            self.last_roam = Some(RoamSummary {
                id,
                mode: roam_mode_str(cfg.mode),
                elapsed_s: 0.0,
                duration_s,
                distance_m: 0.0,
                max_distance_m: cfg.max_distance_m,
                home_radius_m: cfg.home_radius_m,
                speed_mps: cfg.max_speed_mps,
                stop_reason: stop_reason.to_owned(),
            });
            return (
                200,
                json!({
                    "ok": true,
                    "roam_id": id,
                    "roam": self.roam_status(now_ms),
                    "status": self.motion_status_json(now_ms),
                }),
            );
        }

        let v_mps = (0.5 * (out.left_mps + out.right_mps)).clamp(0.0, cfg.max_speed_mps);
        let omega_rps = ((out.left_mps - out.right_mps) / mouse_sim::patrol::TRACK_WIDTH_M)
            .clamp(-cfg.max_omega_rps, cfg.max_omega_rps);
        let dreq = DriveRequest {
            v_mps,
            omega_rps,
            lease_ms: ROAM_DRIVE_LEASE_MS,
            allow_reverse: false,
        };
        match self.motion.set_drive_with_soft_wall(now_ms, dreq, true) {
            Ok(sup_out) => {
                let id = self.next_roam_id;
                self.next_roam_id += 1;
                self.pending_replan = None;
                self.active_roam = Some(ActiveRoam {
                    id,
                    controller,
                    mode: cfg.mode,
                    started_ms: now_ms,
                    last_tick_ms: now_ms,
                    duration_s,
                    max_distance_m: cfg.max_distance_m,
                    home_radius_m: cfg.home_radius_m,
                    speed_mps: cfg.max_speed_mps,
                    max_omega_rps: cfg.max_omega_rps,
                    escaping: out.escaping,
                    target_xy: out.target_xy.map(|(x, y)| {
                        [(x * 1000.0).round() / 1000.0, (y * 1000.0).round() / 1000.0]
                    }),
                    tactile_retreat: None,
                });
                self.apply_motion_outputs(now_ms, sup_out);
                self.mark_oled_dirty();
                log::info(
                    "roam",
                    &format!(
                        "roam #{id} ({}) started duration={duration_s:.1}s speed={:.2}m/s omega={:.2}rad/s max_dist={:?} home_r={:?}",
                        roam_mode_str(cfg.mode),
                        cfg.max_speed_mps,
                        cfg.max_omega_rps,
                        cfg.max_distance_m,
                        cfg.home_radius_m,
                    ),
                );
                (
                    202,
                    json!({
                        "ok": true,
                        "roam_id": id,
                        "roam": self.roam_status(now_ms),
                        "status": self.motion_status_json(now_ms),
                    }),
                )
            }
            Err((code, msg)) => (code, json!({"error": msg})),
        }
    }

    fn tick_roam(&mut self, now_ms: u64) {
        let Some((started_ms, last_tick_ms, duration_s)) = self
            .active_roam
            .as_ref()
            .map(|r| (r.started_ms, r.last_tick_ms, r.duration_s))
        else {
            return;
        };

        if !self.motion.is_enabled() {
            self.finish_roam(now_ms, "motion_disabled", None);
            return;
        }
        if self.operator_shutdown_initiated {
            self.finish_roam(now_ms, "operator_shutdown", Some(StopReason::OperatorStop));
            return;
        }
        if self.standby.is_standby() {
            self.finish_roam(now_ms, "standby", Some(StopReason::OperatorStop));
            return;
        }
        if self.lift.block_reason().is_some() || self.is_dual_tof_drop_confirmed_at(now_ms) {
            let reason = self
                .lift
                .last_source
                .clone()
                .unwrap_or_else(|| "lift_detected".to_owned());
            self.finish_roam(now_ms, reason, Some(StopReason::LiftDetected));
            return;
        }
        if self.motion_block_reason_at(now_ms).is_some() {
            self.finish_roam(now_ms, "tether_blocked", Some(StopReason::TetherBlocked));
            return;
        }
        let st = self.motion.status(now_ms);
        if st.motor_stall.is_some() {
            self.finish_roam(now_ms, "motor_stall", Some(StopReason::MotorStall));
            return;
        }
        if st.motion_fault.is_some() {
            self.finish_roam(now_ms, "motion_fault", Some(StopReason::MotionFault));
            return;
        }
        if matches!(st.mode, "step" | "settling") {
            self.finish_roam(now_ms, "preempted_by_step", None);
            return;
        }
        if now_ms.saturating_sub(started_ms) as f64 / 1000.0 >= duration_s {
            self.finish_roam(now_ms, "duration_complete", Some(StopReason::DurationLimit));
            return;
        }

        let dt_ms = now_ms.saturating_sub(last_tick_ms);
        if dt_ms < CMD_PERIOD_MS {
            return;
        }
        let dt_s = (dt_ms as f64 / 1000.0).clamp(0.01, 0.25);

        let polar = match self.observe_roam_polar(now_ms) {
            Ok(p) => p,
            Err(_) => {
                self.finish_roam(now_ms, "stale_lidar", Some(StopReason::StaleLidar));
                return;
            }
        };

        let pose = self.world.pose();
        let time_s = now_ms as f64 / 1000.0;
        let (out, speed_cap, omega_cap, mode, max_dist, dist_now) = {
            let grid = self.world.planning_grid_at(now_ms);
            let r = self.active_roam.as_mut().expect("checked active_roam");
            r.last_tick_ms = now_ms;
            let out = r.controller.step(pose, &polar, &grid, time_s, dt_s);
            r.escaping = out.escaping;
            r.target_xy = out
                .target_xy
                .map(|(x, y)| [(x * 1000.0).round() / 1000.0, (y * 1000.0).round() / 1000.0]);
            (
                out,
                r.speed_mps,
                r.max_omega_rps,
                r.mode,
                r.max_distance_m,
                r.controller.distance_m(),
            )
        };

        if out.done {
            let (reason, stop_sr) = if out.stuck {
                ("stuck_blocked", StopReason::ObstacleVeto)
            } else if max_dist.is_some_and(|lim| dist_now >= lim) {
                ("distance_complete", StopReason::TargetReached)
            } else if mode == RoamMode::Explore {
                ("frontiers_complete", StopReason::TargetReached)
            } else {
                ("duration_complete", StopReason::DurationLimit)
            };
            self.finish_roam(now_ms, reason, Some(stop_sr));
            return;
        }

        let tactile_retreat = self
            .active_roam
            .as_mut()
            .and_then(|r| match r.tactile_retreat {
                Some((dir, until)) if now_ms < until => Some(dir),
                Some(_) => {
                    r.tactile_retreat = None;
                    None
                }
                None => None,
            });

        let rough_surface = self
            .console
            .as_ref()
            .and_then(|c| c.surface_snapshot(now_ms))
            .is_some_and(|s| s.rough_active);
        let eff_speed_cap = if rough_surface && !out.escaping {
            // Moderate speed gently on rough/carpet surfaces without dropping below breakaway torque.
            (speed_cap * 0.80).max(0.12_f64.min(speed_cap))
        } else {
            speed_cap
        };
        let raw_v = 0.5 * (out.left_mps + out.right_mps);
        let (mut v_mps, mut allow_reverse) = if out.escaping && raw_v < -1e-4 {
            (raw_v.clamp(-0.09, 0.0), true)
        } else {
            (raw_v.clamp(0.0, eff_speed_cap), false)
        };
        let mut omega_rps = ((out.left_mps - out.right_mps) / mouse_sim::patrol::TRACK_WIDTH_M)
            .clamp(-omega_cap, omega_cap);

        // B6: After a front/rear tactile bump, retreat straight away from the contact first so
        // the rover opens swept-corner clearance before executing an in-place escape pivot.
        if let Some(retreat_dir) = tactile_retreat
            && (v_mps.abs() <= 1e-4
                || (retreat_dir > 0 && v_mps < 0.0)
                || (retreat_dir < 0 && v_mps > 0.0))
        {
            if retreat_dir > 0 {
                v_mps = 0.09_f64.min(eff_speed_cap);
                allow_reverse = false;
            } else {
                v_mps = -0.09;
                allow_reverse = true;
            }
            omega_rps = 0.0;
        }
        if v_mps.abs() < 1e-4 && omega_rps.abs() < 1e-4 {
            return;
        }
        let dreq = DriveRequest {
            v_mps,
            omega_rps,
            lease_ms: ROAM_DRIVE_LEASE_MS,
            allow_reverse,
        };
        match self.motion.set_drive_with_soft_wall(now_ms, dreq, true) {
            Ok(sup_out) => {
                self.apply_motion_outputs(now_ms, sup_out);
                // Guard against sub-breakaway wheel commands (e.g. soft-wall zeroing `v` while
                // leaving a tiny `omega` that would stall the ESP32 PID on carpet): zero wheels
                // cleanly and prompt `RoamController` to pivot decisively on the next tick.
                let (eff_v, eff_w, scale) = self.motion.drive_feedback();
                let max_wheel_mps =
                    eff_v.abs() + 0.5 * eff_w.abs() * mouse_sim::patrol::TRACK_WIDTH_M;
                if v_mps > 0.01 && scale < 1.0 && max_wheel_mps > 1e-4 && max_wheel_mps < 0.065 {
                    let stop_out = self.motion.stop(now_ms, StopReason::ObstacleVeto);
                    self.apply_motion_outputs(now_ms, stop_out);
                    if let Some(r) = self.active_roam.as_mut() {
                        r.controller.notify_blocked();
                    }
                }
            }
            Err((_, msg)) => {
                let lower = msg.to_ascii_lowercase();
                let sr = if lower.contains("battery") {
                    StopReason::LowBattery
                } else if lower.contains("telemetry") {
                    StopReason::StaleTelemetry
                } else if lower.contains("lidar") && lower.contains("stale") {
                    StopReason::StaleLidar
                } else if lower.contains("stall") {
                    StopReason::MotorStall
                } else if lower.contains("fault") {
                    StopReason::MotionFault
                } else {
                    StopReason::ObstacleVeto
                };
                self.finish_roam(now_ms, msg, Some(sr));
            }
        }
    }

    fn wake_uart_writer(&self) {
        #[cfg(unix)]
        if let Some(wake) = &self.uart_wake {
            wake.wake();
        }
    }

    fn queue_uart_line(&mut self, line: String) {
        if is_wheel_zero_cmd(&line) {
            self.urgent_uart_queue.push_back(line);
            self.wake_uart_writer();
            return;
        }
        if let Some(tx) = &self.uart_tx {
            if let Err(e) = tx.try_send(line) {
                log::warn("motion", &format!("UART write queue dropped command: {e}"));
            } else {
                self.wake_uart_writer();
            }
        }
    }

    pub(super) fn mark_oled_dirty(&mut self) {
        self.oled_dirty = true;
        self.wake_uart_writer();
    }

    fn clear_charge_alert_state(&mut self) {
        self.pending_charge_target_wake_attempt = None;
        if let Some(ref mut c) = self.console {
            c.clear_charge_alert();
        }
        self.mark_oled_dirty();
    }

    fn reset_standby_physical_wake(&mut self) {
        self.standby_physical_wake.reset();
        self.pending_physical_wake = None;
        self.pending_charger_attach_wake_epoch = None;
        if self.standby.standby_entry_attempt().is_none() {
            self.pending_charge_target_wake_attempt = None;
        }
    }

    fn on_standby_entered(&mut self, new_epoch: u64) {
        self.invalidate_console_imu_session();
        self.lift.dual_tof_pending_after_mono_ms = None;
        self.pickup_wake_hold.clear();
        // Preserve wakes or arming state already recorded for `new_epoch` after the
        // coordinator published the settled epoch before we acquired `HubState`.
        if self.standby_physical_wake.active_epoch() != Some(new_epoch) {
            self.standby_physical_wake.reset();
        }
        if self
            .pending_physical_wake
            .is_some_and(|(ep, _)| ep != new_epoch)
        {
            self.pending_physical_wake = None;
        }
        if self
            .pending_charger_attach_wake_epoch
            .is_some_and(|ep| ep != new_epoch)
        {
            self.pending_charger_attach_wake_epoch = None;
        }
        let current_attempt = self.standby.standby_entry_attempt();
        if current_attempt.is_some() && self.pending_charge_target_wake_attempt == current_attempt {
            self.pending_charge_target_wake_attempt = None;
            let now_ms = self.mono_ms();
            if self.pending_physical_wake.is_none()
                && !self.operator_shutdown_initiated
                && self.motion.is_idle()
                && self.power.snapshot().state.is_on_charger()
                && self.power.allows_physical_wake_at(now_ms, None)
            {
                self.pending_physical_wake = Some((
                    new_epoch,
                    PhysicalWakeTrigger {
                        reason: PhysicalWakeReason::ChargeTargetReached,
                        parked_gravity_unit: None,
                    },
                ));
            }
        } else if self.pending_charge_target_wake_attempt != current_attempt {
            self.pending_charge_target_wake_attempt = None;
        }
        self.force_refresh_oled();
    }

    fn take_pending_physical_wake(&mut self) -> Option<(u64, PhysicalWakeTrigger)> {
        let (epoch, trigger) = self.pending_physical_wake.take()?;
        let now_ms = self.mono_ms();
        if self.operator_shutdown_initiated
            || !self.power.allows_physical_wake_at(now_ms, None)
            || !self.motion.is_idle()
            || self.standby.settled_standby_epoch() != Some(epoch)
        {
            self.standby_physical_wake.reset();
            return None;
        }
        Some((epoch, trigger))
    }

    fn invalidate_oled_hardware_state(&mut self) {
        self.oled_actor.invalidate_written();
        self.oled_written_text = None;
        self.pending_oled_tx = None;
        self.oled_dirty = true;
        self.wake_uart_writer();
    }

    fn update_cached_oled_host(&mut self, snap: Option<HostSnapshot>) {
        let now = Instant::now();
        if let Some(h) = snap {
            self.cached_oled_host = Some(CachedOledHost {
                sampled_at: now,
                ipv4: h.ipv4,
                wifi_rssi_dbm: h.wifi.first().map(|w| w.signal_dbm),
                cpu_temp_c: h.cpu_temp_c,
            });
        }
    }

    fn record_step_start_pose(&mut self, step_id: u64) {
        let p = self.world.pose();
        self.active_step_start_pose =
            Some((step_id, StepPose::rounded(p.x_m, p.y_m, p.heading_deg)));
    }

    fn apply_motion_outputs(&mut self, mono_ms: u64, out: SupervisorOutputs) {
        for line in out.uart_lines {
            self.queue_uart_line(line);
        }
        for ev in out.effectiveness_events {
            let lvl = match ev.action {
                crate::effectiveness::EffectivenessAction::ProtectiveStop => LogLevel::Error,
                crate::effectiveness::EffectivenessAction::Observe => LogLevel::Warn,
            };
            log::log(lvl, "motion", &ev.detail);
            if ev.action == crate::effectiveness::EffectivenessAction::ProtectiveStop {
                self.pending_replan = None;
                self.finish_roam(mono_ms, "motion_fault", None);
            } else if matches!(
                ev.kind,
                crate::effectiveness::EffectivenessFaultKind::HighEffort
                    | crate::effectiveness::EffectivenessFaultKind::WeakTurn
                    | crate::effectiveness::EffectivenessFaultKind::LowTranslation
                    | crate::effectiveness::EffectivenessFaultKind::NoEncoderProgress
            ) && let Some(r) = self.active_roam.as_mut()
            {
                r.controller.notify_blocked();
            }
            let stream_ev = StreamEvent::Effectiveness { mono_ms, event: ev };
            self.broadcast_event(&stream_ev);
        }
        if let Some(mut step) = out.completed_step {
            let start_pose = self
                .active_step_start_pose
                .take()
                .and_then(|(id, pose)| (id == step.step_id).then_some(pose));
            let wp = self.world.pose();
            let end_pose = Some(StepPose::rounded(wp.x_m, wp.y_m, wp.heading_deg));
            self.motion
                .annotate_step_poses(step.step_id, start_pose, end_pose);
            let slam_suffix = if step.slam_corrections > 0 {
                format!(" slam_fixes={}", step.slam_corrections)
            } else {
                String::new()
            };
            let nudge_suffix = if step.nudge_ticks > 0 {
                format!(" nudges={}", step.nudge_ticks)
            } else {
                String::new()
            };
            let splice_suffix = if step.path_splices > 0 {
                format!(" splices={}", step.path_splices)
            } else {
                String::new()
            };
            let detail_suffix = step
                .veto_detail
                .as_deref()
                .map_or_else(String::new, |d| format!(" detail=[{d}]"));
            log::info(
                "motion",
                &format!(
                    "step #{} {} done reason={} settled={} travel={:.2}cm gyro={:+.1}deg writes={} ({}ms){}{}{}{}",
                    step.step_id,
                    step.move_spec,
                    step.stop_reason.as_str(),
                    step.settled_at_rest,
                    step.travel_cm,
                    step.gyro_deg,
                    step.drive_writes,
                    step.duration_ms,
                    slam_suffix,
                    nudge_suffix,
                    splice_suffix,
                    detail_suffix,
                ),
            );
            let completed_id = step.step_id;
            let completed_reason = step.stop_reason;
            let completed_settled = step.settled_at_rest;

            // Resolve bounded 1-shot automatic replanning BEFORE broadcasting completion so
            // `self.motion` is already active on the replacement step and subscribers (such as
            // desktop) receive `replaced_by_step_id` instead of seeing a spurious stop.
            let mut started_replan: Option<SupervisorOutputs> = None;
            if let Some(pending) = self.pending_replan.take()
                && pending.step_id == completed_id
            {
                self.refresh_tether_gpio(true);
                if completed_reason == StopReason::ObstacleVeto
                    && completed_settled
                    && pending.remaining_attempts > 0
                    && self.motion_block_reason_at(mono_ms).is_none()
                {
                    let replanned = match pending.target {
                        ReplanTarget::World {
                            goal_world,
                            standoff_m,
                        } => self
                            .world
                            .plan_goto(goal_world[0], goal_world[1], standoff_m),
                        ReplanTarget::Landmark { name, standoff_m } => {
                            self.world.plan_goto_landmark(&name, standoff_m)
                        }
                    };
                    match replanned {
                        Ok(route) => {
                            let spec = route.move_spec.clone();
                            match self.motion.start_step(mono_ms, route.step_move) {
                                Ok((next_id, next_out)) => {
                                    self.record_step_start_pose(next_id);
                                    step.replaced_by_step_id = Some(next_id);
                                    step.replaced_by_move = Some(spec.clone());
                                    self.motion.mark_last_step_replaced(next_id, &spec);
                                    log::info(
                                        "planner",
                                        &format!(
                                            "1-shot replan around newly mapped obstacle -> step #{next_id}: {spec}"
                                        ),
                                    );
                                    started_replan = Some(next_out);
                                }
                                Err((_, err)) => {
                                    log::warn(
                                        "planner",
                                        &format!("1-shot replan could not start: {err}"),
                                    );
                                }
                            }
                        }
                        Err(err) => {
                            log::info(
                                "planner",
                                &format!("1-shot replan found no alternate route: {err}"),
                            );
                        }
                    }
                }
            }

            let ev = StreamEvent::Motion { mono_ms, step };
            self.broadcast_event(&ev);

            if let Some(next_out) = started_replan {
                self.apply_motion_outputs(mono_ms, next_out);
            }
        }
    }

    fn enforce_tether_motion_veto(&mut self, now_ms: u64) {
        if !self.motion.is_enabled()
            || (!self.motion.is_actively_driving() && self.active_roam.is_none())
        {
            return;
        }
        if let Some(reason) = self.power.motion_block_reason_at(now_ms) {
            self.pending_replan = None;
            self.finish_roam(now_ms, "tether_blocked", None);
            let stop_out = self.motion.stop(now_ms, StopReason::TetherBlocked);
            self.apply_motion_outputs(now_ms, stop_out);
            log::warn("motion", &format!("halted active motion: {reason}"));
        }
    }

    /// Refresh configured barrel-jack tether GPIO switch (failing safe to `Unknown` if missing
    /// or unreadable) and immediately halt active motion if tether/power becomes unsafe.
    fn refresh_tether_gpio(&mut self, force: bool) {
        let now_ms = self.mono_ms();
        let unix_s = now_unix_s();
        if let Some(ref gpio_path) = self.tether_gpio_file {
            let should_poll = force
                || !self.motion.is_idle()
                || self.last_gpio_poll.elapsed() >= Duration::from_millis(250);
            if should_poll {
                self.last_gpio_poll = Instant::now();
                let (gpio_state, gpio_src) =
                    match read_tether_gpio(gpio_path, self.tether_gpio_active_low) {
                        Some(st) => (st, "gpio_switch"),
                        None => (TetherState::Unknown, "gpio_switch_error"),
                    };
                // Never let a periodic "disconnected" poll override an explicit operator lock
                // (`Connected`/`Unknown`), while always enforcing a hardware Connected or error state.
                let cur = self.power.snapshot();
                let keep_operator_lock = gpio_state == TetherState::Disconnected
                    && cur.tether_source == "operator"
                    && !cur.tether_state.is_safe_for_motion();
                if !keep_operator_lock {
                    if gpio_state == TetherState::Disconnected {
                        self.clear_charge_alert_state();
                    }
                    if let Some(ev) = self
                        .power
                        .set_tether_state(gpio_state, gpio_src, now_ms, unix_s)
                    {
                        log::info("power", &format!("{}: {}", ev.kind.as_str(), ev.detail));
                        self.record_power_history(ev.clone());
                        let power_ev =
                            build_power_stream_event(now_ms, &self.power.snapshot(), Some(&ev));
                        self.broadcast_event(&power_ev);
                    }
                }
            }
        }
        self.enforce_tether_motion_veto(now_ms);
    }

    fn tick_motion(&mut self) {
        self.refresh_tether_gpio(false);
        let now_ms = self.mono_ms();
        self.sync_console_surface_to_motion(now_ms);
        self.tick_roam(now_ms);
        let out = self.motion.tick(now_ms);
        self.apply_motion_outputs(now_ms, out);
    }

    fn report_safe_shutdown_failure(&mut self, err: &str) {
        self.critical_shutdown_initiated = false;
        let now_ms = self.mono_ms();
        let unix_s = now_unix_s();
        let fail_ev = self.power.report_safe_shutdown_failed(now_ms, unix_s, err);
        log::error("power", &fail_ev.detail);
        self.record_power_history(fail_ev.clone());
        self.force_refresh_oled();
        let power_ev = build_power_stream_event(now_ms, &self.power.snapshot(), Some(&fail_ev));
        self.broadcast_event(&power_ev);
    }

    fn report_operator_shutdown_failure(&mut self, err: &str) {
        self.operator_shutdown_initiated = false;
        self.oled_dirty = true;
        if let Some(ref mut c) = self.console {
            c.clear_charge_alert();
            c.dirty = true;
        }
        let now_ms = self.mono_ms();
        let unix_s = now_unix_s();
        let fail_ev = self
            .power
            .record_operator_shutdown_failed(now_ms, unix_s, err);
        log::error("power", &fail_ev.detail);
        self.record_power_history(fail_ev.clone());
        self.force_refresh_oled();
        let power_ev = build_power_stream_event(now_ms, &self.power.snapshot(), Some(&fail_ev));
        self.broadcast_event(&power_ev);
    }

    #[cfg(test)]
    fn poll_platform_safety(&mut self) {
        self.poll_platform_safety_with_hub(None);
    }

    fn poll_platform_safety_with_hub(&mut self, hub_arc: Option<&Arc<Mutex<HubState>>>) {
        self.refresh_tether_gpio(false);
        let now_ms = self.mono_ms();
        let unix_s = now_unix_s();

        // Check sustained critical-battery safe shutdown timer.
        let prev_shutdown_in_s = self.power.snapshot().critical_shutdown_in_s;
        let safe_shutdown_ev = self.power.poll_safe_shutdown(now_ms, unix_s);
        if self.power.snapshot().critical_shutdown_in_s != prev_shutdown_in_s {
            self.mark_oled_dirty();
        }
        if let Some(ev) = safe_shutdown_ev {
            self.critical_shutdown_initiated = true;
            let poweroff_gen = self.standby.begin_host_poweroff();
            self.reset_standby_physical_wake();
            log::error("power", &format!("{}: {}", ev.kind.as_str(), ev.detail));
            self.record_power_history(ev.clone());
            self.finish_roam(now_ms, "low_battery", None);
            let stop_out = self.motion.stop(now_ms, StopReason::LowBattery);
            self.apply_motion_outputs(now_ms, stop_out);
            self.force_refresh_oled();
            let power_ev = build_power_stream_event(now_ms, &self.power.snapshot(), Some(&ev));
            self.broadcast_event(&power_ev);
            if let Some(hook) = self.on_safe_shutdown.clone() {
                if let Err(err) = hook(&ev.detail) {
                    self.report_safe_shutdown_failure(&err);
                    let _ = self.standby.cancel_host_poweroff_flag(poweroff_gen);
                }
            } else if self.source == "live" {
                let weak_hub = hub_arc.map(Arc::downgrade);
                let standby_c = Arc::clone(&self.standby);
                thread::spawn(move || {
                    // Allow UART OLED alert & zero-stop packets to flush before powering off.
                    thread::sleep(Duration::from_millis(500));
                    let res = match Command::new("sudo")
                        .args(["-n", "systemctl", "poweroff"])
                        .status()
                    {
                        Ok(st) if st.success() => Ok(()),
                        Ok(st) => Err(format!("systemctl poweroff exited with status {st}")),
                        Err(err) => Err(format!("failed to invoke systemctl poweroff: {err}")),
                    };
                    if let Err(err) = res {
                        if let Some(hub) = weak_hub.and_then(|w| w.upgrade()) {
                            if let Ok(mut guard) = hub.lock() {
                                guard.report_safe_shutdown_failure(&err);
                            }
                        } else {
                            log::error("power", &err);
                        }
                        let _ = standby_c.cancel_host_poweroff(poweroff_gen);
                    }
                });
            }
        }
    }

    fn expire_oled_override(&mut self, now: Instant) {
        if self
            .oled_override
            .as_ref()
            .is_some_and(|ov| ov.is_expired(now))
        {
            self.oled_override = None;
        }
    }

    fn oled_pixel_capable(&self) -> bool {
        self.esp32_diag
            .as_ref()
            .and_then(|d| d.fw)
            .is_some_and(|fw| fw >= OLED_MIN_PIXEL_FW)
    }

    /// Return measured wheel speeds only when the latest telemetry sample is fresh
    /// (`<= MAX_TELEMETRY_AGE_MS`), preventing stale speeds from animating after stops.
    fn fresh_measured_wheel_speeds(&self, now_ms: u64) -> Option<(f64, f64)> {
        match self.last_telemetry {
            Some(StreamEvent::Telemetry {
                mono_ms,
                l_mps,
                r_mps,
                ..
            }) if now_ms.saturating_sub(mono_ms) <= MAX_TELEMETRY_AGE_MS => Some((l_mps, r_mps)),
            _ => None,
        }
    }

    /// Unified active-driving state shared across animation, refresh cadence, and text summary.
    fn active_driving_state(&self, now_ms: u64) -> Option<(String, f64, f64)> {
        let fresh = self.fresh_measured_wheel_speeds(now_ms);
        let (l_mps, r_mps) = fresh.unwrap_or((0.0, 0.0));
        if let Some(roam) = &self.active_roam {
            let mode = match roam.mode {
                RoamMode::Cruise => "Cruising!",
                RoamMode::Explore => "Exploring...",
            };
            return Some((format!("{mode} {:.0}s", roam.duration_s), l_mps, r_mps));
        }
        if self.motion.is_actively_driving() {
            let snap = self.motion.status(now_ms);
            let label = match snap.active_move.as_deref() {
                Some(mv) => format!("Step {mv}"),
                None => "Driving!".to_owned(),
            };
            return Some((label, l_mps, r_mps));
        }
        if fresh.is_some_and(|(l, r)| l.abs().max(r.abs()) > 0.025) {
            return Some(("Driving!".to_owned(), l_mps, r_mps));
        }
        None
    }

    fn refresh_oled_inner(&mut self, advance_clock: bool) {
        if !self.motion.is_enabled() {
            return;
        }
        let now = Instant::now();
        let now_ms = self.mono_ms();
        self.last_oled_refresh = now;
        self.oled_dirty = false;
        self.expire_oled_override(now);

        let standby = self.standby.is_standby();
        // Entering standby clears transient activity captions so Mouse naps cleanly.
        if standby
            && self
                .oled_override
                .as_ref()
                .is_some_and(|ov| ov.source == "activity")
        {
            self.oled_override = None;
        }

        // Consume cached host metrics (refreshed outside hub lock at <= 0.2 Hz) so
        // 200 ms OLED animation ticks do zero procfs/sysfs I/O under the hub lock.
        let need_host = self.cached_oled_host.as_ref().is_none_or(|c| {
            now.saturating_duration_since(c.sampled_at) >= OLED_HOST_CACHE_INTERVAL
        });
        let fresh_host = if need_host {
            self.host.try_lock().ok().and_then(|mut h| h.sample_fast())
        } else {
            None
        };
        if fresh_host.is_some() {
            self.update_cached_oled_host(fresh_host);
        }
        let cached_host = self.cached_oled_host.clone();

        let p = self.power.snapshot();
        let standby_shift_step = if standby {
            self.standby.standby_elapsed_secs() / OLED_STANDBY_SHIFT_INTERVAL_SECS
        } else {
            0
        };
        let status = OledStatus {
            v_volts: (p.samples > 0).then_some(p.v_volts),
            soc_pct: (p.samples > 0).then_some(p.soc_pct),
            remaining_minutes: p.remaining_minutes,
            power_state: p.state.as_str(),
            battery_level: p.level.as_str(),
            tether_state: p.tether_state.as_str(),
            power_w: self
                .esp32_diag
                .as_ref()
                .filter(|d| d.ina219_overflow != Some(true))
                .and_then(|d| d.power_w)
                .filter(|w| w.is_finite() && *w >= 0.0),
            ipv4: cached_host.as_ref().and_then(|h| h.ipv4.as_deref()),
            wifi_rssi_dbm: cached_host.as_ref().and_then(|h| h.wifi_rssi_dbm),
            cpu_temp_c: cached_host.as_ref().and_then(|h| h.cpu_temp_c),
            fw_ver: self.esp32_diag.as_ref().and_then(|d| d.fw),
            critical_shutdown_in_s: p.critical_shutdown_in_s,
            standby,
            standby_shift_step,
            charge_alert_reached: p.charge_alert_reached,
        };

        let driving = self.active_driving_state(now_ms);
        let is_critical =
            status.battery_level == "critical" || status.critical_shutdown_in_s.is_some();
        let is_lifted = self.lift.is_airborne() || self.is_dual_tof_drop_confirmed_at(now_ms);

        // Maintain human-readable 4-line summary for GET /oled, GET /status, and fw <= 7 fallback.
        let lines = if is_critical {
            MotionSupervisor::format_oled_status_array(&status)
        } else if self.operator_shutdown_initiated {
            MotionSupervisor::format_oled_poweroff_array(&status)
        } else if is_lifted {
            [
                "!! LIFTED !!".to_owned(),
                oled_compact_header(&status),
                "SET MOUSE DOWN".to_owned(),
                String::new(),
            ]
        } else if let Some(ov) = &self.oled_override {
            if let Some(anim) = &ov.animation {
                [
                    oled_compact_header(&status),
                    format!("CUSTOM ANIM ({}F)", anim.frames.len()),
                    String::new(),
                    String::new(),
                ]
            } else if ov.raw_bitmap.is_some() {
                [
                    oled_compact_header(&status),
                    "CUSTOM BITMAP".to_owned(),
                    String::new(),
                    String::new(),
                ]
            } else if let Some(mood) = ov.mood.as_deref()
                && let Some(frames) = oled_mood_frames(mood)
            {
                let art = frames[(self.oled_frame as usize) % frames.len()];
                if ov.show_header {
                    let msg = ov.text_line.as_deref().unwrap_or("");
                    [
                        oled_compact_header(&status),
                        sanitize_oled_line(msg),
                        art[0].to_owned(),
                        art[1].to_owned(),
                    ]
                } else {
                    [
                        sanitize_oled_line(&ov.lines[0]),
                        sanitize_oled_line(&ov.lines[1]),
                        art[0].to_owned(),
                        art[1].to_owned(),
                    ]
                }
            } else if ov.show_header {
                [
                    oled_compact_header(&status),
                    sanitize_oled_line(&ov.lines[1]),
                    sanitize_oled_line(&ov.lines[2]),
                    sanitize_oled_line(&ov.lines[3]),
                ]
            } else {
                [
                    sanitize_oled_line(&ov.lines[0]),
                    sanitize_oled_line(&ov.lines[1]),
                    sanitize_oled_line(&ov.lines[2]),
                    sanitize_oled_line(&ov.lines[3]),
                ]
            }
        } else if let Some((ref act, _, _)) = driving {
            MotionSupervisor::format_oled_activity(&status, act, "scurry", self.oled_frame)
        } else if status.standby {
            MotionSupervisor::format_oled_standby_mouse(&status, self.oled_frame)
        } else if self.oled_frame.is_multiple_of(4) && self.oled_frame > 0 {
            MotionSupervisor::format_oled_status_array(&status)
        } else {
            MotionSupervisor::format_oled_idle_mouse(&status, self.oled_frame)
        };
        self.oled_last_lines = lines.clone();

        if self.oled_pixel_capable() {
            if advance_clock
                && !is_critical
                && let Some(ov) = self.oled_override.as_mut()
                && let Some(anim) = ov.animation.as_mut()
            {
                anim.advance_if_due(now, driving.is_some());
            }
            let moving_label_owned: String;
            let scene = if is_critical {
                OledScene::CriticalBattery
            } else if self.operator_shutdown_initiated {
                OledScene::PoweringOff
            } else if is_lifted {
                OledScene::Lifted
            } else if let Some(ov) = &self.oled_override
                && let Some(ref anim) = ov.animation
            {
                OledScene::RawBitmap(anim.current_frame())
            } else if let Some(ov) = &self.oled_override
                && let Some(ref raw) = ov.raw_bitmap
            {
                OledScene::RawBitmap(raw)
            } else if let Some((act, l_mps, r_mps)) = driving {
                moving_label_owned = act;
                OledScene::Moving {
                    label: &moving_label_owned,
                    l_mps,
                    r_mps,
                }
            } else if status.standby {
                OledScene::Standby
            } else if let Some(ov) = &self.oled_override {
                OledScene::Speech {
                    text: ov.speech_text.as_deref().unwrap_or(""),
                    mood: ov.pixel_mood.as_deref(),
                    show_battery: ov.show_header,
                }
            } else {
                OledScene::Idle
            };

            let canvas = self.oled_actor.render_frame(&status, &scene, advance_clock);
            if let Some(line) = self.oled_actor.encode_if_dirty(&canvas) {
                self.pending_oled_tx = Some(PendingOledTx::Pixel {
                    fb: Box::new(*canvas.as_bytes()),
                    line,
                });
                self.wake_uart_writer();
            } else {
                self.pending_oled_tx = None;
            }
            return;
        }

        if self.oled_written_text.as_ref() != Some(&lines) {
            self.pending_oled_tx = Some(PendingOledTx::Text {
                uart_lines: encode_oled_uart_lines(&lines),
                lines,
            });
            self.wake_uart_writer();
        } else {
            self.pending_oled_tx = None;
        }
    }

    fn force_refresh_oled(&mut self) {
        self.refresh_oled_inner(false);
    }

    fn maybe_refresh_oled(&mut self) {
        if !self.motion.is_enabled() {
            return;
        }
        let now_ms = self.mono_ms();
        let driving = self.active_driving_state(now_ms).is_some();
        if self.oled_pixel_capable() {
            if self.oled_dirty {
                self.refresh_oled_inner(false);
                return;
            }
            let now = Instant::now();
            self.expire_oled_override(now);
            let p = self.power.snapshot();
            let is_critical = p.level.as_str() == "critical" || p.critical_shutdown_in_s.is_some();
            if let Some(ov) = &self.oled_override
                && let Some(anim) = &ov.animation
                && !is_critical
            {
                if anim.is_due(now, driving) {
                    self.oled_frame = self.oled_frame.wrapping_add(1);
                    self.refresh_oled_inner(true);
                }
                return;
            }
            let standby = self.standby.is_standby() && self.oled_override.is_none() && !driving;
            let interval = if is_critical {
                OLED_PIXEL_CRITICAL_INTERVAL
            } else if driving {
                OLED_PIXEL_MOVING_INTERVAL
            } else if standby {
                OLED_PIXEL_STANDBY_INTERVAL
            } else {
                OLED_PIXEL_IDLE_INTERVAL
            };
            if self.last_oled_refresh.elapsed() < interval {
                return;
            }
            self.oled_frame = self.oled_frame.wrapping_add(1);
            self.refresh_oled_inner(true);
            return;
        }

        if driving || !self.motion.is_idle() {
            return;
        }
        if !self.oled_dirty && self.last_oled_refresh.elapsed() < OLED_REFRESH_INTERVAL {
            return;
        }
        self.oled_frame = self.oled_frame.wrapping_add(1);
        self.refresh_oled_inner(true);
    }

    fn oled_status_json(&mut self) -> Value {
        let now = Instant::now();
        self.expire_oled_override(now);
        let pixel_capable = self.oled_pixel_capable();
        let (
            override_active,
            mood,
            source,
            show_header,
            expires_in_s,
            speech_text,
            has_bitmap,
            animation,
        ) = match &self.oled_override {
            Some(ov) => (
                true,
                if pixel_capable {
                    ov.pixel_mood.clone().or_else(|| ov.mood.clone())
                } else {
                    ov.mood.clone()
                },
                Some(ov.source.clone()),
                ov.show_header,
                ov.expires_at.map(|exp| {
                    (exp.saturating_duration_since(now).as_secs_f64() * 10.0).round() / 10.0
                }),
                ov.speech_text.clone(),
                ov.raw_bitmap.is_some() || ov.animation.is_some(),
                ov.animation.as_ref().map(OledAnimation::status_json),
            ),
            None => (false, None, None, true, None, None, false, None),
        };
        let mut resp = json!({
            "ok": true,
            "mode": if pixel_capable { "pixel" } else { "text" },
            "layout": if !pixel_capable {
                "text_4line"
            } else if has_bitmap {
                "custom_bitmap"
            } else {
                "instrument_single_row"
            },
            "pixel_capable": pixel_capable,
            "lines": self.oled_last_lines,
            "speech_text": speech_text,
            "custom_bitmap": has_bitmap,
            "bitmap_b64": self.oled_actor.last_frame().map(|fb| base64_encode(fb)),
            "override_active": override_active,
            "mood": mood,
            "source": source,
            "show_header": show_header,
            "expires_in_s": expires_in_s,
            "led_io4": self.led_io4,
            "led_io5": self.led_io5,
        });
        if let Some(anim) = animation {
            resp["animation"] = anim;
        }
        resp
    }

    fn apply_operator_tether_disconnect(&mut self) -> (bool, Option<String>, PendingPowerIo) {
        self.refresh_tether_gpio(true);
        let now_ms = self.mono_ms();
        if let Some(ref gpio_path) = self.tether_gpio_file {
            let hw = read_tether_gpio(gpio_path, self.tether_gpio_active_low);
            if hw != Some(TetherState::Disconnected) {
                let reason = match hw {
                    Some(TetherState::Connected) => "hardware tether switch reports connected",
                    None => "hardware tether switch is unreadable",
                    _ => "hardware tether switch is not disconnected",
                };
                return (
                    false,
                    Some(format!("cannot override tether switch: {reason}")),
                    PendingPowerIo::default(),
                );
            }
        }
        let src = if self.tether_gpio_file.is_some() {
            "gpio_switch"
        } else {
            "operator"
        };
        if src == "operator"
            && let Some(reason) = self.power.operator_disconnect_block_reason_at(now_ms)
        {
            return (
                false,
                Some(format!("cannot mark tether disconnected: {reason}")),
                PendingPowerIo::default(),
            );
        }
        let (ev, pending_io) = self.power.set_tether_state_deferred(
            TetherState::Disconnected,
            src,
            now_ms,
            now_unix_s(),
        );
        self.enforce_tether_motion_veto(now_ms);
        let snap = self.power.snapshot();
        if let Some(ev) = &ev {
            self.record_power_history(ev.clone());
            log::info("power", &format!("tether_changed: {}", ev.detail));
            let power_ev = build_power_stream_event(now_ms, &snap, Some(ev));
            self.broadcast_event(&power_ev);
        }
        self.clear_charge_alert_state();
        if let Some(ref mut c) = self.console {
            c.dirty = true;
        }
        (true, None, pending_io)
    }

    fn apply_oled_request(&mut self, req: OledHttpBody) -> (u16, Value) {
        if !self.motion.is_enabled() {
            return (
                403,
                json!({"error": "OLED control requires --enable-motion"}),
            );
        }
        let now = Instant::now();
        self.expire_oled_override(now);

        let clear = req.clear.unwrap_or(false)
            || req
                .mood
                .as_deref()
                .is_some_and(|m| m.eq_ignore_ascii_case("clear"));
        if clear {
            self.oled_override = None;
            self.force_refresh_oled();
            let mut resp = self.oled_status_json();
            resp["cleared"] = json!(true);
            return (200, resp);
        }

        let source = req
            .source
            .as_deref()
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .unwrap_or("operator")
            .to_owned();
        if source == "activity"
            && self
                .oled_override
                .as_ref()
                .is_some_and(OledOverride::is_priority_override)
        {
            let mut resp = self.oled_status_json();
            resp["preserved_override"] = json!(true);
            return (200, resp);
        }

        let mood = match req.mood.as_deref().map(str::trim).filter(|s| !s.is_empty()) {
            Some(m) => {
                let lower = m.to_ascii_lowercase();
                if oled_mood_frames(&lower).is_none() {
                    return (
                        400,
                        json!({"error": "mood must be one of: mouse, curious, happy, scurry, sleep, alert, clear"}),
                    );
                }
                Some(lower)
            }
            None => None,
        };

        let ttl_s = match req.ttl_s {
            None => Some(90.0_f64),
            Some(v) if !v.is_finite() || !(0.0..=3600.0).contains(&v) => {
                return (
                    400,
                    json!({"error": "ttl_s must be between 0 (persistent) and 3600 seconds"}),
                );
            }
            Some(0.0) => None,
            Some(v) => Some(v),
        };
        let expires_at = ttl_s.map(|s| now + Duration::from_secs_f64(s));
        let show_header = req.show_header.unwrap_or(true);

        let has_single_bitmap = req.bitmap_b64.is_some() || req.bitmap_rle_b64.is_some();
        let has_anim_frames = req.frames_b64.is_some() || req.frames_rle_b64.is_some();
        if req.bitmap_b64.is_some() && req.bitmap_rle_b64.is_some() {
            return (
                400,
                json!({"error": "specify either bitmap_b64 (raw 512 B) or bitmap_rle_b64 (PackBits RLE), not both"}),
            );
        }
        if req.frames_b64.is_some() && req.frames_rle_b64.is_some() {
            return (
                400,
                json!({"error": "specify either frames_b64 or frames_rle_b64, not both"}),
            );
        }
        if has_single_bitmap && has_anim_frames {
            return (
                400,
                json!({"error": "cannot combine single bitmap_b64/bitmap_rle_b64 with animation frames_b64/frames_rle_b64"}),
            );
        }
        let timing_opts = usize::from(req.frame_ms.is_some())
            + usize::from(req.fps.is_some())
            + usize::from(req.frame_delays_ms.is_some());
        if timing_opts > 1 {
            return (
                400,
                json!({"error": "specify at most one of frame_ms, fps, or frame_delays_ms"}),
            );
        }
        if !has_anim_frames && (timing_opts > 0 || req.loop_anim.is_some()) {
            return (
                400,
                json!({"error": "frame_ms, fps, frame_delays_ms, and loop require frames_b64 or frames_rle_b64"}),
            );
        }

        let raw_bitmap = if let Some(b64) = req.bitmap_b64.as_deref() {
            match decode_oled_raw_bitmap_b64(b64) {
                Ok(fb) => Some(fb),
                Err(msg) => return (400, json!({"error": msg})),
            }
        } else if let Some(b64) = req.bitmap_rle_b64.as_deref() {
            match decode_oled_rle_bitmap_b64(b64) {
                Ok(fb) => Some(fb),
                Err(msg) => return (400, json!({"error": msg})),
            }
        } else {
            None
        };

        let animation = if let Some(raw_list) = req.frames_b64.as_deref() {
            if raw_list.is_empty() || raw_list.len() > OLED_MAX_ANIMATION_FRAMES {
                return (
                    400,
                    json!({"error": format!("frames_b64 must contain 1..={OLED_MAX_ANIMATION_FRAMES} frames")}),
                );
            }
            let mut frames = Vec::with_capacity(raw_list.len());
            for (idx, b64) in raw_list.iter().enumerate() {
                match decode_oled_raw_bitmap_b64(b64) {
                    Ok(fb) => frames.push(fb),
                    Err(msg) => {
                        return (400, json!({"error": format!("frames_b64[{idx}]: {msg}")}));
                    }
                }
            }
            match build_oled_animation(
                frames,
                req.frame_ms,
                req.fps,
                req.frame_delays_ms.as_deref(),
                req.loop_anim.unwrap_or(true),
                now,
            ) {
                Ok(anim) => Some(anim),
                Err(msg) => return (400, json!({"error": msg})),
            }
        } else if let Some(rle_list) = req.frames_rle_b64.as_deref() {
            if rle_list.is_empty() || rle_list.len() > OLED_MAX_ANIMATION_FRAMES {
                return (
                    400,
                    json!({"error": format!("frames_rle_b64 must contain 1..={OLED_MAX_ANIMATION_FRAMES} frames")}),
                );
            }
            let mut frames = Vec::with_capacity(rle_list.len());
            for (idx, b64) in rle_list.iter().enumerate() {
                match decode_oled_rle_bitmap_b64(b64) {
                    Ok(fb) => frames.push(fb),
                    Err(msg) => {
                        return (
                            400,
                            json!({"error": format!("frames_rle_b64[{idx}]: {msg}")}),
                        );
                    }
                }
            }
            match build_oled_animation(
                frames,
                req.frame_ms,
                req.fps,
                req.frame_delays_ms.as_deref(),
                req.loop_anim.unwrap_or(true),
                now,
            ) {
                Ok(anim) => Some(anim),
                Err(msg) => return (400, json!({"error": msg})),
            }
        } else {
            None
        };

        if (raw_bitmap.is_some() || animation.is_some())
            && let Some(fw) = self.esp32_diag.as_ref().and_then(|d| d.fw)
            && fw < OLED_MIN_PIXEL_FW
        {
            return (
                409,
                json!({
                    "error": format!("custom OLED bitmaps/animations require ESP32 firmware v{OLED_MIN_PIXEL_FW}+ (running v{fw})"),
                    "pixel_capable": false,
                }),
            );
        }

        if animation.is_some() && (req.lines.is_some() || req.text.is_some() || mood.is_some()) {
            return (
                400,
                json!({"error": "cannot combine frames_b64/frames_rle_b64 with text, lines, or mood"}),
            );
        }

        if req.lines.is_none()
            && req.text.is_none()
            && mood.is_none()
            && raw_bitmap.is_none()
            && animation.is_none()
        {
            return (
                400,
                json!({"error": "provide at least one of lines, text, mood, bitmap_b64, bitmap_rle_b64, frames_b64, frames_rle_b64, or clear=true"}),
            );
        }

        let mut lines = [String::new(), String::new(), String::new(), String::new()];
        let mut text_line: Option<String> = None;
        let mut speech_text: Option<String> = None;
        let pixel_mood = mood.clone();
        let mut use_mood_art = mood;

        if let Some(raw_lines) = req.lines {
            if raw_lines.is_empty() || raw_lines.len() > 4 {
                return (400, json!({"error": "lines must contain 1..=4 strings"}));
            }
            let joined = raw_lines
                .iter()
                .map(|s| s.trim())
                .filter(|s| !s.is_empty())
                .collect::<Vec<_>>()
                .join("\n");
            if !joined.is_empty() {
                speech_text = Some(joined.chars().take(160).collect());
            }
            if show_header {
                for (i, line) in raw_lines.iter().take(3).enumerate() {
                    lines[i + 1] = sanitize_oled_line(line);
                }
                if raw_lines.len() == 1 && use_mood_art.is_some() {
                    text_line = Some(lines[1].clone());
                } else {
                    use_mood_art = None;
                }
            } else {
                for (i, line) in raw_lines.iter().take(4).enumerate() {
                    lines[i] = sanitize_oled_line(line);
                }
                if raw_lines.len() > 2 {
                    use_mood_art = None;
                }
            }
        } else if let Some(text) = req.text {
            let trimmed = text.trim();
            if !trimmed.is_empty() {
                speech_text = Some(trimmed.chars().take(160).collect());
            }
            if use_mood_art.is_some() {
                if show_header {
                    let wrapped = wrap_oled_text(&text, 1);
                    text_line = Some(wrapped.into_iter().next().unwrap_or_default());
                } else {
                    let wrapped = wrap_oled_text(&text, 2);
                    for (i, w) in wrapped.into_iter().enumerate() {
                        lines[i] = w;
                    }
                }
            } else if show_header {
                for (i, w) in wrap_oled_text(&text, 3).into_iter().enumerate() {
                    lines[i + 1] = w;
                }
            } else {
                for (i, w) in wrap_oled_text(&text, 4).into_iter().enumerate() {
                    lines[i] = w;
                }
            }
        }

        self.oled_override = Some(OledOverride {
            lines,
            mood: use_mood_art,
            pixel_mood,
            text_line,
            speech_text,
            raw_bitmap,
            animation,
            show_header,
            expires_at,
            source,
        });
        self.oled_actor.reset_speech_clock();
        self.force_refresh_oled();
        (200, self.oled_status_json())
    }

    fn apply_led_request(&mut self, req: LedHttpBody) -> (u16, Value) {
        if !self.motion.is_enabled() {
            return (
                403,
                json!({"error": "LED control requires --enable-motion"}),
            );
        }
        if req.io4.is_none() && req.io5.is_none() {
            return (
                400,
                json!({"error": "provide at least one of io4 (chassis 0..=255) or io5 (head 0..=255)"}),
            );
        }
        if let Some(v) = req.io4 {
            self.led_io4 = v;
        }
        if let Some(v) = req.io5 {
            self.led_io5 = v;
        }
        self.queue_uart_line(encode_led_uart_line(self.led_io4, self.led_io5));
        (
            200,
            json!({
                "ok": true,
                "io4": self.led_io4,
                "io5": self.led_io5,
            }),
        )
    }

    fn sync_world_to_motion(&mut self) {
        let now_ms = self.mono_ms();
        self.motion
            .set_virtual_obstacles(self.world.low_obstacle_body_points_at(now_ms));
        self.motion
            .set_rear_drop_points(self.world.rear_drop_body_points_at(now_ms));
        let p = self.world.pose();
        let rev = self.world.map_revision();
        self.motion.set_world_pose(Some(WorldPoseSample {
            x_m: p.x_m,
            y_m: p.y_m,
            heading_deg: p.heading_deg,
            map_revision: rev,
        }));
        self.motion.set_lidar_fix(self.world.last_lidar_fix());
    }

    fn observe_scan_raw(&mut self, seq: u64, mono_ms: u64, crc_errors: u64, raw: &[u8]) {
        // While airborne after a lift, suppress BOTH 2D SLAM map integration AND
        // MotionSupervisor clearance updates so tilted mid-air scans can never smear the map,
        // satisfy post-step alignment, or authorize motion before a fresh grounded scan arrives.
        let airborne = self.lift.is_airborne() || self.is_dual_tof_drop_confirmed_at(mono_ms);
        let perception = if airborne {
            None
        } else {
            match self.world.lidar(seq, mono_ms, raw, !self.motion.is_idle()) {
                Ok(()) => {
                    let point = self.world.point();
                    Some(crate::ScanEstimate {
                        started_unix_s: self.started_unix_s,
                        cursor: point.cursor().index(),
                        map_epoch: point.map_epoch(),
                        map_revision: point.map_revision(),
                        pose: point.pose(),
                        integrated: point.last_event().is_some_and(|e| e.integrated.is_some()),
                    })
                }
                Err(e) => {
                    log::warn("perception", &format!("scan {seq} rejected: {e}"));
                    None
                }
            }
        };
        self.sync_world_to_motion();
        if !airborne {
            let out = self.motion.observe_lidar_on(mono_ms, raw, self.world.rig);
            self.motion.refresh_idle_reflex_feedback();
            self.apply_motion_outputs(mono_ms, out);
        }
        self.scans_total += 1;
        self.crc_errors_total = crc_errors;
        self.last_scan_mono_ms = Some(mono_ms);
        if let Some(delta) = self.crc_warn_limiter.check(Instant::now(), crc_errors) {
            log::warn(
                "lidar",
                &format!("+{delta} LD19 CRC errors (total={crc_errors})"),
            );
        }
        let ev = StreamEvent::Scan {
            rig: self.world.rig,
            seq,
            mono_ms,
            crc_errors,
            raw_hex: hex_encode(raw),
            perception,
            airborne,
        };
        self.broadcast_event(&ev);
    }

    fn broadcast_event(&mut self, event: &StreamEvent) {
        let Ok(mut line) = serde_json::to_string(event) else {
            return;
        };
        line.push('\n');
        let shared = Arc::new(line);
        // Non-blocking fan-out: drop disconnected or wedged clients without ever stalling sensors.
        self.clients
            .retain(|c| match c.tx.try_send(Arc::clone(&shared)) {
                Ok(()) => true,
                Err(TrySendError::Full(_)) => false,
                Err(TrySendError::Disconnected(_)) => false,
            });
    }

    fn observe_event(&mut self, event: StreamEvent) {
        let mut motion_out: Option<(u64, SupervisorOutputs)> = None;
        match &event {
            StreamEvent::Scan {
                seq,
                mono_ms,
                crc_errors,
                raw_hex,
                ..
            } => {
                if let Some(raw) = hex_decode(raw_hex) {
                    self.observe_scan_raw(*seq, *mono_ms, *crc_errors, &raw);
                }
                return;
            }
            StreamEvent::ServoError { .. } => {
                self.servo_errors_total += 1;
            }
            StreamEvent::Telemetry {
                mono_ms,
                v_volts,
                odl_cm,
                odr_cm,
                el_ticks,
                er_ticks,
                l_mps,
                r_mps,
                gz_raw,
                raw_esp32,
                ..
            } => {
                self.telemetry_total += 1;
                if let Some(input) = &mut self.imu_flight {
                    input.offer(*mono_ms, raw_esp32.as_deref());
                }
                let mut esp32_reset = false;
                let frame_diag = raw_esp32.as_deref().and_then(parse_esp32_diag);
                if let Some(diag) = frame_diag.clone() {
                    if let Some(esp_ms) = diag.esp32_ms
                        && self.devices.observe_esp32_ms(esp_ms)
                    {
                        esp32_reset = true;
                        log::error(
                            "esp32",
                            &format!(
                                "detected ESP32 reset (reboots_total={}, esp_ms={esp_ms}) -> halting motion and reinitializing controller (300ms watchdog + PI gains)",
                                self.devices.esp32_reboots_total
                            ),
                        );
                    }
                    if let Some(miss) = diag.ctrl_missed_deadlines
                        && let Some(delta) = self.miss_warn_limiter.check(Instant::now(), miss)
                    {
                        log::warn(
                            "esp32",
                            &format!(
                                "+{delta} missed 100Hz control deadlines (total={miss}, max_dt={}us)",
                                diag.ctrl_max_dt_us.unwrap_or(0)
                            ),
                        );
                    }
                    let prev_pixel_capable = self.oled_pixel_capable();
                    self.esp32_diag = Some(diag);
                    if prev_pixel_capable != self.oled_pixel_capable() {
                        self.invalidate_oled_hardware_state();
                    }
                }

                let mut standby_accel_raw: Option<[f64; 3]> = None;
                if esp32_reset {
                    self.pending_replan = None;
                    self.finish_roam(*mono_ms, "esp32_reset", None);
                    self.invalidate_oled_hardware_state();
                    let out = self.motion.abort_for_esp32_reset(*mono_ms);
                    motion_out = Some((*mono_ms, out));
                } else {
                    let (imu, device_seq) = Imu::from_packet(*gz_raw, raw_esp32.as_deref())
                        .unwrap_or_else(|_| (Imu::gyro_only(*gz_raw), None));
                    standby_accel_raw = imu.accel_raw;
                    let wheels = Wheels {
                        l_mps: *l_mps,
                        r_mps: *r_mps,
                        odl_cm: *odl_cm,
                        odr_cm: *odr_cm,
                        el_ticks: *el_ticks,
                        er_ticks: *er_ticks,
                        device_seq,
                    };
                    if l_mps.abs() > 0.005 || r_mps.abs() > 0.005 || !self.motion.is_idle() {
                        self.last_motion_active_ms =
                            Some(self.last_motion_active_ms.unwrap_or(0).max(*mono_ms));
                    }
                    if let Err(e) = self.world.telemetry(*mono_ms, imu, wheels) {
                        log::warn("perception", &format!("telemetry rejected: {e}"));
                    }
                    self.sync_world_to_motion();
                    self.sync_console_surface_to_motion(*mono_ms);
                    let out = self.motion.observe_telemetry(TelemetryInput {
                        mono_ms: *mono_ms,
                        v_volts: *v_volts,
                        l_mps: *l_mps,
                        r_mps: *r_mps,
                        odl_cm: *odl_cm,
                        odr_cm: *odr_cm,
                        el_ticks: *el_ticks,
                        er_ticks: *er_ticks,
                        gz_raw: *gz_raw,
                        raw_line: raw_esp32.clone(),
                    });
                    motion_out = Some((*mono_ms, out));
                }
                self.last_telemetry = Some(event.clone());
                let motors_idle = *l_mps == 0.0 && *r_mps == 0.0;
                // Only use INA219 readings parsed from THIS telemetry frame, and reject
                // overflow-flagged readings so stale/invalid bus current never feeds OCV logic.
                let (bus_a, bus_w) = frame_diag
                    .as_ref()
                    .filter(|d| d.ina219_overflow != Some(true))
                    .map_or((None, None), |d| (d.current_a, d.power_w));
                let prev_power = self.power.snapshot();
                let prev_critical = prev_power.level.as_str() == "critical"
                    || prev_power.critical_shutdown_in_s.is_some();
                self.power
                    .set_low_power_standby(self.standby.is_standby(), *mono_ms);
                let emitted = self.power.observe_with_bus(
                    *mono_ms,
                    now_unix_s(),
                    *v_volts,
                    motors_idle,
                    bus_a,
                    bus_w,
                );
                let cur_power = self.power.snapshot();
                let cur_critical = cur_power.level.as_str() == "critical"
                    || cur_power.critical_shutdown_in_s.is_some();
                if prev_critical != cur_critical
                    || prev_power.critical_shutdown_in_s != cur_power.critical_shutdown_in_s
                    || prev_power.state != cur_power.state
                    || prev_power.level != cur_power.level
                    || prev_power.charge_alert_reached != cur_power.charge_alert_reached
                {
                    self.mark_oled_dirty();
                }
                let charger_attached = emitted
                    .iter()
                    .any(|ev| ev.kind == PowerEventKind::ChargerAttached);
                let charger_detached = emitted
                    .iter()
                    .any(|ev| ev.kind == PowerEventKind::ChargerDetached);
                let charge_target_reached = emitted
                    .iter()
                    .any(|ev| ev.kind == PowerEventKind::ChargeTargetReached);
                if charger_detached {
                    self.clear_charge_alert_state();
                }
                if charge_target_reached && !self.operator_shutdown_initiated {
                    if let Some(ref mut c) = self.console {
                        let soc = cur_power.soc_pct.round().clamp(0.0, 100.0) as u8;
                        let target = cur_power
                            .charge_alert_soc_pct
                            .unwrap_or(crate::power::DEFAULT_CHARGE_ALERT_SOC_PCT)
                            .round()
                            .clamp(0.0, 100.0) as u8;
                        c.trigger_charge_alert(soc, target, Instant::now());
                    }
                    if !esp32_reset
                        && self.standby.settled_standby_epoch().is_none()
                        && let Some(attempt) = self.standby.standby_entry_attempt()
                    {
                        // Standby entry is mid-transition (USB workers pausing); remember this
                        // attempt so the wake triggers as soon as its epoch settles.
                        self.pending_charge_target_wake_attempt = Some(attempt);
                    }
                }
                let active_standby_attempt = self.standby.standby_entry_attempt();
                if self.pending_charge_target_wake_attempt != active_standby_attempt
                    || !self.power.snapshot().state.is_on_charger()
                {
                    self.pending_charge_target_wake_attempt = None;
                }
                let device_seq = frame_diag.as_ref().and_then(|d| d.esp32_seq);
                let device_ms = frame_diag.as_ref().and_then(|d| d.esp32_ms);
                let imu_gyro_samples = frame_diag.as_ref().and_then(|d| d.esp32_gyro_samples);
                if self.pickup_wake_hold.is_active() {
                    let tof_drop_active = self.is_dual_tof_drop_confirmed_at(*mono_ms);
                    self.pickup_wake_hold.observe(
                        *mono_ms,
                        motors_idle,
                        tof_drop_active,
                        esp32_reset,
                        standby_accel_raw,
                        device_seq,
                        device_ms,
                        imu_gyro_samples,
                    );
                }
                if let Some(standby_epoch) = self.standby.settled_standby_epoch()
                    && !esp32_reset
                    && !self.operator_shutdown_initiated
                    && self.motion.is_idle()
                {
                    if self
                        .pending_charger_attach_wake_epoch
                        .is_some_and(|ep| ep != standby_epoch)
                        || !self.power.snapshot().state.is_on_charger()
                    {
                        self.pending_charger_attach_wake_epoch = None;
                    }
                    if self.power.allows_physical_wake_at(*mono_ms, Some(*v_volts)) {
                        let deferred_charger_wake =
                            self.pending_charger_attach_wake_epoch.take() == Some(standby_epoch);
                        let deferred_charge_target_wake = active_standby_attempt.is_some()
                            && self.pending_charge_target_wake_attempt.take()
                                == active_standby_attempt;
                        let wants_charger_wake = charger_attached || deferred_charger_wake;
                        let wants_charge_target_wake =
                            charge_target_reached || deferred_charge_target_wake;
                        if self
                            .pending_physical_wake
                            .is_none_or(|(ep, _)| ep != standby_epoch)
                        {
                            self.pending_physical_wake = None;
                            let wheel_pos_cm = match (*el_ticks, *er_ticks) {
                                (Some(el), Some(er)) => (
                                    el as f64 * crate::motion::CM_PER_TICK,
                                    er as f64 * crate::motion::CM_PER_TICK,
                                ),
                                _ => (*odl_cm, *odr_cm),
                            };
                            // Always observe physical gestures on the attach frame so a
                            // simultaneous pickup still wins priority and arms `pickup_wake_hold`.
                            let physical_trigger = self.standby_physical_wake.observe(
                                standby_epoch,
                                PhysicalWakeSample {
                                    mono_ms: *mono_ms,
                                    wheel_pos_cm,
                                    accel_raw: standby_accel_raw,
                                    device_seq,
                                    device_ms,
                                    imu_gyro_samples,
                                },
                            );
                            let chosen = match physical_trigger {
                                Some(trig) if trig.reason == PhysicalWakeReason::PickupTilt => {
                                    Some(trig)
                                }
                                _ if wants_charger_wake => {
                                    self.standby_physical_wake.reset();
                                    Some(PhysicalWakeTrigger {
                                        reason: PhysicalWakeReason::ChargerAttached,
                                        parked_gravity_unit: None,
                                    })
                                }
                                _ if wants_charge_target_wake => {
                                    self.standby_physical_wake.reset();
                                    Some(PhysicalWakeTrigger {
                                        reason: PhysicalWakeReason::ChargeTargetReached,
                                        parked_gravity_unit: None,
                                    })
                                }
                                other => other,
                            };
                            if let Some(trigger) = chosen {
                                self.pending_physical_wake = Some((standby_epoch, trigger));
                            }
                        }
                    } else {
                        // Battery is currently invalid or critical: defer a charger-attach wake
                        // within this standby epoch until safe recovery clears critical state.
                        let deferred = if charger_attached {
                            Some(standby_epoch)
                        } else {
                            self.pending_charger_attach_wake_epoch
                                .filter(|&ep| ep == standby_epoch)
                        };
                        self.reset_standby_physical_wake();
                        self.pending_charger_attach_wake_epoch = deferred;
                    }
                } else {
                    self.reset_standby_physical_wake();
                }
                if !esp32_reset {
                    self.enforce_tether_motion_veto(*mono_ms);
                }
                if !self.esp32_seen {
                    self.esp32_seen = true;
                    let fw_tag = self
                        .esp32_diag
                        .as_ref()
                        .and_then(|d| d.fw)
                        .map_or_else(|| "stock".to_owned(), |v| format!("v{v}"));
                    let snap = self.power.snapshot();
                    log::info(
                        "esp32",
                        &format!(
                            "telemetry online fw={fw_tag} v={:.2}V ({}, {})",
                            snap.v_volts,
                            snap.state.as_str(),
                            snap.level.as_str()
                        ),
                    );
                }
                for ev in &emitted {
                    self.record_power_history(ev.clone());
                    if ev.kind == PowerEventKind::Boot {
                        continue;
                    }
                    let lvl = match ev.kind {
                        PowerEventKind::BatteryLow | PowerEventKind::BatteryCritical => {
                            LogLevel::Warn
                        }
                        PowerEventKind::SafeShutdown => LogLevel::Error,
                        _ => LogLevel::Info,
                    };
                    log::log(
                        lvl,
                        "power",
                        &format!("{}: {}", ev.kind.as_str(), ev.detail),
                    );
                }
                let due_heartbeat = self
                    .last_power_broadcast_ms
                    .is_none_or(|prev| mono_ms.saturating_sub(prev) >= POWER_HEARTBEAT_MS);
                if !emitted.is_empty() || due_heartbeat {
                    self.last_power_broadcast_ms = Some(*mono_ms);
                    let power_ev = build_power_stream_event(
                        *mono_ms,
                        &self.power.snapshot(),
                        emitted.last().or_else(|| self.power.latest_event()),
                    );
                    self.broadcast_event(&power_ev);
                }
            }
            StreamEvent::Hello { .. }
            | StreamEvent::Power { .. }
            | StreamEvent::Motion { .. }
            | StreamEvent::Effectiveness { .. }
            | StreamEvent::Acoustic { .. }
            | StreamEvent::Console { .. } => {}
        }
        self.broadcast_event(&event);
        if let Some((ms, out)) = motion_out {
            self.apply_motion_outputs(ms, out);
        }
    }

    fn observe_acoustic_worker_event(&mut self, ev: AcousticWorkerEvent) {
        if let Some(ref mut ac) = self.acoustic {
            ac.observe_worker_event(&ev);
        }
    }

    fn observe_acoustic(&mut self, mut frame: AcousticFrameEvent) {
        let now_ms = self.mono_ms();
        frame.available_ms = frame
            .available_ms
            .max(now_ms)
            .max(self.world.point().decision_ms());
        frame.captured_ms = frame.captured_ms.min(frame.available_ms);
        if !self.motion.is_idle() {
            self.last_motion_active_ms = Some(
                self.last_motion_active_ms
                    .unwrap_or(0)
                    .max(frame.available_ms),
            );
        }
        let win_dur_ms = (u64::from(frame.features.window_samples) * 1_000)
            .div_ceil(u64::from(frame.features.sample_rate_hz));
        let window_start_ms = frame.captured_ms.saturating_sub(win_dur_ms);

        // Require verified stationary evidence covering the ENTIRE captured window
        // [window_start_ms, captured_ms]:
        //   1. A fresh valid zero-speed wheel reading captured at or before `window_start_ms`
        //      (<= 500 ms prior) so future stationary telemetry cannot retroactively bless an
        //      earlier window captured while moving or unverified.
        //   2. Every wheel reading captured during [window_start_ms, captured_ms] is valid,
        //      zero-speed, and shows no odometer/tick motion relative to that prior reading.
        //   3. Motion supervisor is idle and no active motion/wheel timestamp overlaps the window.
        let is_zero_wheels = |w: &Wheels| w.l_mps.abs() <= 0.005 && w.r_mps.abs() <= 0.005;
        let verified_wheels = self
            .world
            .point()
            .at(frame.available_ms)
            .ok()
            .is_some_and(|pt| {
                let Ok(wheels) = pt.between::<Wheels>(
                    mouse_brain::sensors::WHEELS,
                    window_start_ms.saturating_sub(500),
                    frame.captured_ms,
                ) else {
                    return false;
                };
                let Some(prev_idx) = wheels
                    .iter()
                    .rposition(|r| r.stamp.captured_ms <= window_start_ms)
                else {
                    return false;
                };
                let prev = &wheels[prev_idx];
                if !prev.stamp.valid || !is_zero_wheels(prev.value) {
                    return false;
                }
                let mut min_odl = prev.value.odl_cm;
                let mut max_odl = prev.value.odl_cm;
                let mut min_odr = prev.value.odr_cm;
                let mut max_odr = prev.value.odr_cm;
                let mut seen_el = prev.value.el_ticks;
                let mut seen_er = prev.value.er_ticks;
                for r in &wheels[prev_idx + 1..] {
                    if !r.stamp.valid || !is_zero_wheels(r.value) {
                        return false;
                    }
                    min_odl = min_odl.min(r.value.odl_cm);
                    max_odl = max_odl.max(r.value.odl_cm);
                    min_odr = min_odr.min(r.value.odr_cm);
                    max_odr = max_odr.max(r.value.odr_cm);
                    if (max_odl - min_odl) > 0.05 || (max_odr - min_odr) > 0.05 {
                        return false;
                    }
                    if let Some(el) = r.value.el_ticks {
                        if let Some(base) = seen_el {
                            if el != base {
                                return false;
                            }
                        } else {
                            seen_el = Some(el);
                        }
                    }
                    if let Some(er) = r.value.er_ticks {
                        if let Some(base) = seen_er {
                            if er != base {
                                return false;
                            }
                        } else {
                            seen_er = Some(er);
                        }
                    }
                }
                true
            });
        let verified_stationary = verified_wheels
            && self.world.point().stationary()
            && self.motion.is_idle()
            && self
                .last_motion_active_ms
                .is_none_or(|t| window_start_ms > t);
        let gimbal_idle = window_start_ms >= self.gimbal_quiet_after_ms;

        if let Err(e) = self.world.acoustic(&frame) {
            if e == mouse_brain::Error::PreviousEpoch {
                log::debug(
                    "perception",
                    &format!("acoustic {} predates map reset", frame.seq),
                );
            } else {
                log::warn(
                    "perception",
                    &format!("acoustic {} rejected: {e}", frame.seq),
                );
            }
            return;
        }
        let delta = self
            .acoustic
            .as_mut()
            .and_then(|ac| ac.observe_frame(&frame, verified_stationary, gimbal_idle));
        let ev = StreamEvent::Acoustic {
            mono_ms: frame.available_ms,
            sensor: frame.sensor,
            seq: frame.seq,
            captured_ms: frame.captured_ms,
            valid: frame.valid,
            features: frame.features,
            delta_rms_db: delta.map(|d| d.delta_rms_db),
            delta_low_db: delta.map(|d| d.delta_low_db),
            delta_mid_db: delta.map(|d| d.delta_mid_db),
            delta_hi_db: delta.map(|d| d.delta_hi_db),
            transient: delta.map(|d| d.transient),
        };
        self.broadcast_event(&ev);
    }

    fn add_client(&mut self) -> (u64, mpsc::Receiver<Arc<String>>, Vec<StreamEvent>) {
        let id = self.next_client_id;
        self.next_client_id += 1;
        let (tx, rx) = mpsc::sync_channel(CLIENT_QUEUE_CAP);
        self.clients.push(ClientSink { id, tx });
        let mut init = vec![StreamEvent::Hello {
            version: PROTOCOL_VERSION,
            source: self.source.clone(),
        }];
        let p = self.power.snapshot();
        if p.samples > 0 {
            init.push(build_power_stream_event(
                p.last_mono_ms,
                &p,
                self.power.latest_event(),
            ));
        }
        if let Some(tel) = &self.last_telemetry {
            init.push(tel.clone());
        }
        (id, rx, init)
    }

    fn remove_client(&mut self, id: u64) {
        self.clients.retain(|c| c.id != id);
    }

    fn format_status_line(&mut self, host: Option<HostSnapshot>) -> String {
        let up_s = self.started_at.elapsed().as_secs();
        let up_str = format_uptime_compact(up_s);
        let p = self.power.snapshot();

        let d_scans = self.scans_total.saturating_sub(self.prev_status_scans);
        let d_tel = self.telemetry_total.saturating_sub(self.prev_status_tel);
        let d_crc = self.crc_errors_total.saturating_sub(self.prev_status_crc);
        self.prev_status_scans = self.scans_total;
        self.prev_status_tel = self.telemetry_total;
        self.prev_status_crc = self.crc_errors_total;

        let mut line = String::with_capacity(256);
        let _ = write!(line, "up={up_str}");
        if p.samples > 0 {
            let _ = write!(line, " v={:.2}V ({}", p.v_volts, p.state.as_str());
            if let Some(d) = &self.esp32_diag
                && let (Some(a), Some(w)) = (d.current_a, d.power_w)
            {
                let _ = write!(line, ", {a:.2}A/{w:.1}W");
            }
            let _ = write!(line, ")");
        } else {
            let _ = write!(line, " v=n/a");
        }
        if let Some(h) = host {
            let ram_mib = h.mem_used_bytes / (1024 * 1024);
            let _ = write!(
                line,
                " cpu={:.1}% ram={}MiB({:.1}%)",
                h.cpu_usage_ratio * 100.0,
                ram_mib,
                h.mem_used_ratio * 100.0
            );
            if let Some(t) = h.cpu_temp_c {
                let _ = write!(line, " temp={t:.1}C");
            }
            if let Some(mhz) = h.cpu_freq_mhz {
                let _ = write!(line, " freq={mhz:.0}MHz");
            }
            if let Some(rpm) = h.fan.as_ref().and_then(|f| f.rpm) {
                let _ = write!(line, " fan={rpm}rpm");
            }
            if let Some(pmic) = &h.pmic_power {
                let _ = write!(line, " pmic={:.2}W", pmic.total_watts);
            }
            if let Some(w) = h.wifi.first() {
                let _ = write!(line, " {}={:.0}dBm", w.iface, w.signal_dbm);
            }
        }
        let _ = write!(
            line,
            " scans=+{d_scans}(+{d_crc}crc) tel=+{d_tel} clients={}",
            self.clients.len()
        );
        if let Some(d) = &self.esp32_diag
            && let Some(dt) = d.ctrl_max_dt_us
        {
            let _ = write!(
                line,
                " esp32_dt={dt}us(miss={})",
                d.ctrl_missed_deadlines.unwrap_or(0)
            );
        }
        if self.standby.is_standby() {
            line.push_str(" standby=1");
        }
        line
    }

    fn health_json(&self) -> serde_json::Value {
        let p = self.power.snapshot();
        let standby = self.standby.snapshot(false);
        let uptime_s = self.started_at.elapsed().as_secs_f64();
        let now_ms = self.started_at.elapsed().as_millis() as u64;
        let scan_age_ms = self.last_scan_mono_ms.map(|m| now_ms.saturating_sub(m));
        let tel_age_ms = (p.samples > 0).then(|| now_ms.saturating_sub(p.last_mono_ms));
        let motion = self.motion.status(now_ms);
        let mut out = json!({
            "ok": true,
            "version": PROTOCOL_VERSION,
            "source": self.source,
            "power_mode": standby.mode,
            "shutting_down": self.operator_shutdown_initiated,
            "uptime_s": (uptime_s * 10.0).round() / 10.0,
            "clients": self.clients.len(),
            "scans_total": self.scans_total,
            "telemetry_total": self.telemetry_total,
            "scan_age_ms": scan_age_ms,
            "telemetry_age_ms": tel_age_ms,
            "motion_enabled": motion.motion_enabled,
            "motion_mode": motion.mode,
            "roam_active": self.active_roam.is_some(),
            "battery_volts": (p.samples > 0).then_some((p.v_volts * 100.0).round() / 100.0),
            "battery_soc_pct": (p.samples > 0).then_some(p.soc_pct),
            "battery_remaining_minutes": (p.samples > 0).then_some(p.remaining_minutes).flatten(),
            "battery_remaining_to_low_minutes": (p.samples > 0)
                .then_some(p.remaining_to_low_minutes)
                .flatten(),
            "power_state": p.state,
            "charging_estimate": p.state,
            "tether_state": p.tether_state,
            "tether_source": p.tether_source,
            "battery_level": p.level,
            "charge_alert_soc_pct": p.charge_alert_soc_pct,
            "charge_alert_reached": p.charge_alert_reached,
        });
        if let Some(port) = self.teleop_port {
            out["teleop_port"] = json!(port);
        }
        out
    }

    fn devices_report(
        &mut self,
        camera_health: CameraHealth,
        host: Option<HostSnapshot>,
    ) -> DevicesReport {
        let now_ms = self.mono_ms();
        let p = self.power.snapshot();
        let motion = self.motion.status(now_ms);
        let last_tel_mono_ms = match &self.last_telemetry {
            Some(StreamEvent::Telemetry { mono_ms, .. }) => Some(*mono_ms),
            _ => None,
        };
        let diag = self.esp32_diag.as_ref();
        self.devices.evaluate(&DeviceEvalInput {
            source: &self.source,
            now_ms,
            scans_total: self.scans_total,
            crc_errors_total: self.crc_errors_total,
            last_scan_mono_ms: self.last_scan_mono_ms,
            telemetry_total: self.telemetry_total,
            last_tel_mono_ms,
            fw: diag.and_then(|d| d.fw),
            esp32_ms: diag.and_then(|d| d.esp32_ms),
            ctrl_max_dt_us: diag.and_then(|d| d.ctrl_max_dt_us),
            ctrl_missed_deadlines: diag.and_then(|d| d.ctrl_missed_deadlines),
            ina219_overflow: diag.and_then(|d| d.ina219_overflow),
            camera: camera_health,
            acoustic: self.acoustic.as_ref().map(|ac| ac.snapshot(now_ms)),
            gimbal_enabled: motion.motion_enabled && motion.gimbal.is_some(),
            pan_deg: motion.gimbal.map(|g| g.pan_deg),
            tilt_deg: motion.gimbal.map(|g| g.tilt_deg),
            servo_errors_total: self.servo_errors_total,
            power: &p,
            host: host.as_ref(),
        })
    }

    fn status_json(
        &mut self,
        camera_active: bool,
        host: Option<HostSnapshot>,
    ) -> serde_json::Value {
        let p = self.power.snapshot();
        let standby = self.standby.snapshot(self.is_busy(camera_active));
        let uptime_s = self.started_at.elapsed().as_secs_f64();
        let now_ms = self.mono_ms();
        let motion = self.motion_status_json(now_ms);
        let live_hazard = self.world.live_front_hazard(now_ms);
        let live_rear = self.world.live_rear_hazard(now_ms);
        let round3 = |v: f64| (v * 1000.0).round() / 1000.0;
        let encode_pts = |pts: &[mouse_brain::terrain::live::HazardPoint]| -> Vec<[f64; 3]> {
            pts.iter()
                .map(|pt| {
                    [
                        round3(f64::from(pt.body_xy_m[0])),
                        round3(f64::from(pt.body_xy_m[1])),
                        round3(pt.z_mm / 1000.0),
                    ]
                })
                .collect()
        };
        let low_points_body_m = encode_pts(&live_hazard.low_points);
        let drop_points_body_m = encode_pts(&live_hazard.drop_points);
        let rear_low_points_body_m = encode_pts(&live_rear.low_points);
        let rear_drop_points_body_m = encode_pts(&live_rear.drop_points);
        let recent_events: Vec<PowerEvent> =
            self.power.events().into_iter().rev().take(20).collect();
        let tactile_obstacles = self.world.tactile_obstacles_at(now_ms);
        let world_json = json!({
            "revision": self.world.map_revision(),
            "map_epoch": self.world.map_epoch(),
            "mono_ms": now_ms,
            "pose": PoseDto::from(self.world.pose()),
            "pose_uncertain": self.world.pose_uncertain(),
            "pose_uncertain_reason": self.world.pose_uncertain_reason(),
            "lift_relocations": self.world.lift_relocations(),
            "trail_points": self.world.trail_len(),
            "trail_capacity": MAX_TRAIL_POINTS,
            "trail_saved_to_disk": false,
            "tactile_obstacles": tactile_obstacles,
            "fusion": {
                "live_tof_available": live_hazard.available,
                "live_tof_age_ms": live_hazard.age_ms,
                "live_tof_tilt_applied": live_hazard.tilt_applied,
                "live_tof_low_points": live_hazard.low_points.len(),
                "live_tof_drop_points": live_hazard.drop_points.len(),
                "nearest_tof_low_m": live_hazard.nearest_low_m,
                "nearest_tof_drop_m": live_hazard.nearest_drop_m,
                "tracked_low_obstacles": self.world.tracked_low_obstacles().len(),
                "tactile_obstacles_count": tactile_obstacles.len(),
                "low_points_body_m": low_points_body_m,
                "drop_points_body_m": drop_points_body_m,
                "rear_tof_available": live_rear.available,
                "rear_tof_age_ms": live_rear.age_ms,
                "rear_tof_tilt_applied": live_rear.tilt_applied,
                "rear_tof_low_points": live_rear.low_points.len(),
                "rear_tof_drop_points": live_rear.drop_points.len(),
                "nearest_rear_tof_low_m": live_rear.nearest_low_m,
                "nearest_rear_tof_drop_m": live_rear.nearest_drop_m,
                "rear_low_points_body_m": rear_low_points_body_m,
                "rear_drop_points_body_m": rear_drop_points_body_m,
            },
        });
        let mut out = json!({
            "version": PROTOCOL_VERSION,
            "source": self.source,
            "started_unix_s": self.started_unix_s,
            "uptime_s": (uptime_s * 10.0).round() / 10.0,
            "clients": self.clients.len(),
            "scans_total": self.scans_total,
            "crc_errors_total": self.crc_errors_total,
            "telemetry_total": self.telemetry_total,
            "servo_errors_total": self.servo_errors_total,
            "standby": standby,
            "motion": motion,
            "world": world_json,
            "power": p,
            "shutting_down": self.operator_shutdown_initiated,
            "host": host,
            "esp32": self.esp32_diag,
            "recent_power_events": recent_events,
            "last_telemetry": self.last_telemetry,
            "sensor_rig": self.world.rig,
            "hardware": self.hardware.as_ref(),
            "oled": {
                "mode": if self.oled_pixel_capable() { "pixel" } else { "text" },
                "pixel_capable": self.oled_pixel_capable(),
                "lines": self.oled_last_lines,
                "custom_bitmap": self.oled_override.as_ref().is_some_and(|ov| {
                    !ov.is_expired(Instant::now())
                        && (ov.raw_bitmap.is_some() || ov.animation.is_some())
                }),
                "animation": self.oled_override.as_ref().and_then(|ov| {
                    (!ov.is_expired(Instant::now()))
                        .then_some(ov.animation.as_ref())
                        .flatten()
                        .map(OledAnimation::status_json)
                }),
                "override_active": self.oled_override.as_ref().is_some_and(|ov| !ov.is_expired(Instant::now())),
                "mood": self.oled_override.as_ref().and_then(|ov| {
                    if self.oled_pixel_capable() {
                        ov.pixel_mood.clone().or_else(|| ov.mood.clone())
                    } else {
                        ov.mood.clone()
                    }
                }),
                "source": self.oled_override.as_ref().map(|ov| ov.source.clone()),
            },
            "leds": {
                "io4": self.led_io4,
                "io5": self.led_io5,
            },
        });
        if let Some(ref ac) = self.acoustic {
            out["acoustic"] = json!(ac.snapshot(now_ms));
        }
        if let Some(ref mut c) = self.console {
            out["console"] = c.status_json(now_ms, &self.lift);
        }
        if let Some(port) = self.teleop_port {
            out["teleop_port"] = json!(port);
        }
        if let Some(input) = &self.imu_flight {
            out["imu_flight"] = input.status();
        }
        out
    }

    #[cfg(test)]
    fn metrics_text(&mut self) -> String {
        let host = self.host.lock().ok().and_then(|mut h| h.sample());
        self.metrics_text_with_host(host)
    }

    fn metrics_text_with_host(&mut self, host: Option<HostSnapshot>) -> String {
        let p = self.power.snapshot();
        let uptime_s = self.started_at.elapsed().as_secs_f64();
        let mut out = String::with_capacity(4096);
        let _ = writeln!(out, "# HELP mouse_info Static daemon metadata.");
        let _ = writeln!(out, "# TYPE mouse_info gauge");
        let _ = writeln!(
            out,
            "mouse_info{{version=\"{}\",source=\"{}\"}} 1",
            PROTOCOL_VERSION, self.source
        );
        let _ = writeln!(
            out,
            "# HELP mouse_uptime_seconds Seconds since moused started."
        );
        let _ = writeln!(out, "# TYPE mouse_uptime_seconds gauge");
        let _ = writeln!(out, "mouse_uptime_seconds {uptime_s:.2}");
        let _ = writeln!(
            out,
            "# HELP mouse_connected_clients Connected live stream TCP clients."
        );
        let _ = writeln!(out, "# TYPE mouse_connected_clients gauge");
        let _ = writeln!(out, "mouse_connected_clients {}", self.clients.len());
        let sb = self.standby.snapshot(false);
        let _ = writeln!(
            out,
            "# HELP mouse_power_standby 1 when rover is in low-power standby mode, 0 when active."
        );
        let _ = writeln!(out, "# TYPE mouse_power_standby gauge");
        let _ = writeln!(
            out,
            "mouse_power_standby {}",
            if self.standby.is_standby() { 1 } else { 0 }
        );
        let _ = writeln!(
            out,
            "# HELP mouse_power_usb_vbus_off 1 when Pi 5 root-hub USB VBUS ports are disabled for standby."
        );
        let _ = writeln!(out, "# TYPE mouse_power_usb_vbus_off gauge");
        let _ = writeln!(
            out,
            "mouse_power_usb_vbus_off {}",
            if sb.usb_vbus_off { 1 } else { 0 }
        );
        let _ = writeln!(
            out,
            "# HELP mouse_power_standby_entries_total Total low-power standby entries since daemon start."
        );
        let _ = writeln!(out, "# TYPE mouse_power_standby_entries_total counter");
        let _ = writeln!(
            out,
            "mouse_power_standby_entries_total {}",
            sb.entries_total
        );
        let _ = writeln!(
            out,
            "# HELP mouse_lidar_scans_total Total LiDAR revolutions received."
        );
        let _ = writeln!(out, "# TYPE mouse_lidar_scans_total counter");
        let _ = writeln!(out, "mouse_lidar_scans_total {}", self.scans_total);
        let _ = writeln!(
            out,
            "# HELP mouse_lidar_crc_errors_total Total LD19 CRC errors."
        );
        let _ = writeln!(out, "# TYPE mouse_lidar_crc_errors_total counter");
        let _ = writeln!(
            out,
            "mouse_lidar_crc_errors_total {}",
            self.crc_errors_total
        );
        let _ = writeln!(
            out,
            "# HELP mouse_telemetry_frames_total Total ESP32 T=1001 frames received."
        );
        let _ = writeln!(out, "# TYPE mouse_telemetry_frames_total counter");
        let _ = writeln!(out, "mouse_telemetry_frames_total {}", self.telemetry_total);
        let motion = self.motion.status(self.mono_ms());
        let _ = writeln!(
            out,
            "# HELP mouse_motion_enabled 1 when Stage 2 supervised motion is enabled, 0 when read-only."
        );
        let _ = writeln!(out, "# TYPE mouse_motion_enabled gauge");
        let _ = writeln!(
            out,
            "mouse_motion_enabled {}",
            if motion.motion_enabled { 1 } else { 0 }
        );
        let _ = writeln!(
            out,
            "# HELP mouse_motion_mode 0=idle, 1=bounded step/settling, 2=leased continuous drive."
        );
        let _ = writeln!(out, "# TYPE mouse_motion_mode gauge");
        let mode_code = match motion.mode {
            "step" | "settling" => 1,
            "drive" => 2,
            _ => 0,
        };
        let _ = writeln!(out, "mouse_motion_mode {mode_code}");
        let _ = writeln!(
            out,
            "# HELP mouse_motion_fault_latched 1 when a protective motion effectiveness fault is latched awaiting POST /stop acknowledgement."
        );
        let _ = writeln!(out, "# TYPE mouse_motion_fault_latched gauge");
        let _ = writeln!(
            out,
            "mouse_motion_fault_latched {}",
            if motion.motion_fault.is_some() { 1 } else { 0 }
        );
        let now_ms_metrics = self.mono_ms();
        let _ = writeln!(
            out,
            "# HELP mouse_world_pose_uncertain 1 when world pose is flagged uncertain after a lift/relocation awaiting map reset."
        );
        let _ = writeln!(out, "# TYPE mouse_world_pose_uncertain gauge");
        let _ = writeln!(
            out,
            "mouse_world_pose_uncertain {}",
            if self.world.pose_uncertain() { 1 } else { 0 }
        );
        let _ = writeln!(
            out,
            "# HELP mouse_world_tactile_obstacles Active non-expired tactile bump obstacles in world memory."
        );
        let _ = writeln!(out, "# TYPE mouse_world_tactile_obstacles gauge");
        let _ = writeln!(
            out,
            "mouse_world_tactile_obstacles {}",
            self.world.tactile_obstacles_at(now_ms_metrics).len()
        );
        let _ = writeln!(
            out,
            "# HELP mouse_lift_latched 1 when a motion lift cutout is latched awaiting POST /stop acknowledgement."
        );
        let _ = writeln!(out, "# TYPE mouse_lift_latched gauge");
        let _ = writeln!(
            out,
            "mouse_lift_latched {}",
            if self.lift.latched { 1 } else { 0 }
        );
        let _ = writeln!(
            out,
            "# HELP mouse_lifts_total Total lift cutouts triggered across console IMU and dual-ToF detectors."
        );
        let _ = writeln!(out, "# TYPE mouse_lifts_total counter");
        let _ = writeln!(out, "mouse_lifts_total {}", self.lift.count);
        if let Some(ref c) = self.console {
            let _ = writeln!(
                out,
                "# HELP mouse_console_connected 1 when RP2040 USB-CDC console link is open."
            );
            let _ = writeln!(out, "# TYPE mouse_console_connected gauge");
            let _ = writeln!(
                out,
                "mouse_console_connected {}",
                if c.connected { 1 } else { 0 }
            );
            let _ = writeln!(
                out,
                "# HELP mouse_console_lift_latched 1 when a motion lift cutout is latched awaiting POST /stop acknowledgement."
            );
            let _ = writeln!(out, "# TYPE mouse_console_lift_latched gauge");
            let _ = writeln!(
                out,
                "mouse_console_lift_latched {}",
                if self.lift.latched { 1 } else { 0 }
            );
            let _ = writeln!(
                out,
                "# HELP mouse_console_bumps_total Total console IMU bump events received."
            );
            let _ = writeln!(out, "# TYPE mouse_console_bumps_total counter");
            let _ = writeln!(out, "mouse_console_bumps_total {}", c.bump_count);
            let _ = writeln!(
                out,
                "# HELP mouse_console_bump_reflexes_total Total driving tactile bump reflex stops triggered."
            );
            let _ = writeln!(out, "# TYPE mouse_console_bump_reflexes_total counter");
            let _ = writeln!(
                out,
                "mouse_console_bump_reflexes_total {}",
                c.bump_reflex_count
            );
            let _ = writeln!(
                out,
                "# HELP mouse_console_lifts_total Total lift cutouts triggered."
            );
            let _ = writeln!(out, "# TYPE mouse_console_lifts_total counter");
            let _ = writeln!(out, "mouse_console_lifts_total {}", self.lift.count);
            if let Some(surf) = c.surface_snapshot(now_ms_metrics) {
                let _ = writeln!(
                    out,
                    "# HELP mouse_console_vib_rms_mg Latest fresh console IMU high-pass vibration RMS in mg."
                );
                let _ = writeln!(out, "# TYPE mouse_console_vib_rms_mg gauge");
                let _ = writeln!(out, "mouse_console_vib_rms_mg {}", surf.vib_rms_mg);
                let _ = writeln!(
                    out,
                    "# HELP mouse_console_surface_rough 1 when fresh console IMU indicates sustained rough surface / carpet vibration."
                );
                let _ = writeln!(out, "# TYPE mouse_console_surface_rough gauge");
                let _ = writeln!(
                    out,
                    "mouse_console_surface_rough {}",
                    if surf.rough_active { 1 } else { 0 }
                );
            }
        }
        let eff_counts = self.motion.effectiveness_counts();
        if !eff_counts.is_empty() {
            let _ = writeln!(
                out,
                "# HELP mouse_motion_effectiveness_events_total Total confirmed motion effectiveness events by fault kind and action."
            );
            let _ = writeln!(
                out,
                "# TYPE mouse_motion_effectiveness_events_total counter"
            );
            for ((kind, action), count) in eff_counts {
                let _ = writeln!(
                    out,
                    "mouse_motion_effectiveness_events_total{{kind=\"{}\",action=\"{}\"}} {count}",
                    kind.as_str(),
                    action.as_str()
                );
            }
        }
        if let Some(clr) = motion.lidar.and_then(|l| l.forward_clearance_m) {
            let _ = writeln!(
                out,
                "# HELP mouse_forward_clearance_meters Nearest forward LiDAR corridor return in metres."
            );
            let _ = writeln!(out, "# TYPE mouse_forward_clearance_meters gauge");
            let _ = writeln!(out, "mouse_forward_clearance_meters {clr:.3}");
        }
        if let Some(StreamEvent::Telemetry { odl_cm, odr_cm, .. }) = &self.last_telemetry {
            let _ = writeln!(
                out,
                "# HELP mouse_odometer_cm Cumulative wheel odometer in centimetres."
            );
            let _ = writeln!(out, "# TYPE mouse_odometer_cm gauge");
            let _ = writeln!(out, "mouse_odometer_cm{{wheel=\"left\"}} {odl_cm:.1}");
            let _ = writeln!(out, "mouse_odometer_cm{{wheel=\"right\"}} {odr_cm:.1}");
        }
        if p.samples > 0 {
            let _ = writeln!(
                out,
                "# HELP mouse_battery_volts Instantaneous 3S pack voltage."
            );
            let _ = writeln!(out, "# TYPE mouse_battery_volts gauge");
            let _ = writeln!(out, "mouse_battery_volts {:.3}", p.v_volts);
            let _ = writeln!(
                out,
                "# HELP mouse_battery_ema_volts Smoothed 3S pack voltage."
            );
            let _ = writeln!(out, "# TYPE mouse_battery_ema_volts gauge");
            let _ = writeln!(out, "mouse_battery_ema_volts {:.3}", p.ema_v);
            let _ = writeln!(
                out,
                "# HELP mouse_battery_min_volts Minimum 3S pack voltage since daemon start."
            );
            let _ = writeln!(out, "# TYPE mouse_battery_min_volts gauge");
            let _ = writeln!(out, "mouse_battery_min_volts {:.3}", p.min_v);
            let _ = writeln!(
                out,
                "# HELP mouse_battery_max_volts Maximum 3S pack voltage since daemon start."
            );
            let _ = writeln!(out, "# TYPE mouse_battery_max_volts gauge");
            let _ = writeln!(out, "mouse_battery_max_volts {:.3}", p.max_v);
            let _ = writeln!(
                out,
                "# HELP mouse_battery_dv_dt_volts_per_minute Rolling idle voltage slope."
            );
            let _ = writeln!(out, "# TYPE mouse_battery_dv_dt_volts_per_minute gauge");
            let _ = writeln!(
                out,
                "mouse_battery_dv_dt_volts_per_minute {:.4}",
                p.dv_dt_v_per_min
            );
            let _ = writeln!(
                out,
                "# HELP mouse_battery_charging 1 when charger detected (charging or full), 0 otherwise."
            );
            let _ = writeln!(out, "# TYPE mouse_battery_charging gauge");
            let _ = writeln!(
                out,
                "mouse_battery_charging {}",
                if p.state.is_on_charger() { 1 } else { 0 }
            );
            let _ = writeln!(out, "# HELP mouse_battery_level 0=ok, 1=low, 2=critical.");
            let _ = writeln!(out, "# TYPE mouse_battery_level gauge");
            let _ = writeln!(out, "mouse_battery_level {}", p.level.as_metric_value());
            let _ = writeln!(
                out,
                "# HELP mouse_battery_soc_pct Estimated 3S pack state of charge percentage (0-100)."
            );
            let _ = writeln!(out, "# TYPE mouse_battery_soc_pct gauge");
            let _ = writeln!(out, "mouse_battery_soc_pct {:.1}", p.soc_pct);
            let _ = writeln!(
                out,
                "# HELP mouse_battery_remaining_wh Estimated remaining usable battery energy above critical cutoff (10.30 V OCV) in watt-hours."
            );
            let _ = writeln!(out, "# TYPE mouse_battery_remaining_wh gauge");
            let _ = writeln!(out, "mouse_battery_remaining_wh {:.2}", p.remaining_wh);
            let _ = writeln!(
                out,
                "# HELP mouse_battery_remaining_to_low_wh Estimated remaining usable battery energy above low warning threshold (10.35 V under load; 10.25 V motion floor) in watt-hours."
            );
            let _ = writeln!(out, "# TYPE mouse_battery_remaining_to_low_wh gauge");
            let _ = writeln!(
                out,
                "mouse_battery_remaining_to_low_wh {:.2}",
                p.remaining_to_low_wh
            );
            let _ = writeln!(
                out,
                "# HELP mouse_battery_usable_wh Configured or calibrated usable 3S pack capacity in watt-hours."
            );
            let _ = writeln!(out, "# TYPE mouse_battery_usable_wh gauge");
            let _ = writeln!(out, "mouse_battery_usable_wh {:.2}", p.usable_wh);
            let _ = writeln!(
                out,
                "# HELP mouse_battery_soc_calibrated 1 when usable_wh has been fitted to a full-to-low discharge cycle."
            );
            let _ = writeln!(out, "# TYPE mouse_battery_soc_calibrated gauge");
            let _ = writeln!(
                out,
                "mouse_battery_soc_calibrated {}",
                if p.soc_calibrated { 1 } else { 0 }
            );
            if let Some(target_pct) = p.charge_alert_soc_pct {
                let _ = writeln!(
                    out,
                    "# HELP mouse_battery_charge_alert_soc_pct Configured one-shot charge-target alert SoC percentage."
                );
                let _ = writeln!(out, "# TYPE mouse_battery_charge_alert_soc_pct gauge");
                let _ = writeln!(out, "mouse_battery_charge_alert_soc_pct {:.1}", target_pct);
            }
            let _ = writeln!(
                out,
                "# HELP mouse_battery_charge_alert_reached 1 when the current charge cycle has reached the configured charge-target alert threshold."
            );
            let _ = writeln!(out, "# TYPE mouse_battery_charge_alert_reached gauge");
            let _ = writeln!(
                out,
                "mouse_battery_charge_alert_reached {}",
                if p.charge_alert_reached { 1 } else { 0 }
            );
            if let Some(secs) = p.critical_shutdown_in_s {
                let _ = writeln!(
                    out,
                    "# HELP mouse_battery_critical_shutdown_seconds Remaining seconds before critical-battery safe shutdown."
                );
                let _ = writeln!(out, "# TYPE mouse_battery_critical_shutdown_seconds gauge");
                let _ = writeln!(out, "mouse_battery_critical_shutdown_seconds {secs}");
            }
            if let Some(mins) = p.remaining_minutes {
                let _ = writeln!(
                    out,
                    "# HELP mouse_battery_remaining_minutes Estimated remaining runtime in minutes to critical cutoff (0% / 10.30 V OCV) at smoothed INA219 5V-branch load."
                );
                let _ = writeln!(out, "# TYPE mouse_battery_remaining_minutes gauge");
                let _ = writeln!(out, "mouse_battery_remaining_minutes {:.1}", mins);
            }
            if let Some(low_mins) = p.remaining_to_low_minutes {
                let _ = writeln!(
                    out,
                    "# HELP mouse_battery_remaining_to_low_minutes Estimated remaining runtime in minutes to low warning threshold (10.35 V under load; 10.25 V motion floor) at smoothed INA219 5V-branch load."
                );
                let _ = writeln!(out, "# TYPE mouse_battery_remaining_to_low_minutes gauge");
                let _ = writeln!(
                    out,
                    "mouse_battery_remaining_to_low_minutes {:.1}",
                    low_mins
                );
            }
            let _ = writeln!(
                out,
                "# HELP mouse_tether_state 0=disconnected, 1=unknown, 2=connected."
            );
            let _ = writeln!(out, "# TYPE mouse_tether_state gauge");
            let _ = writeln!(
                out,
                "mouse_tether_state {}",
                p.tether_state.as_metric_value()
            );
            let _ = writeln!(
                out,
                "# HELP mouse_power_cycle_seconds Elapsed seconds in the current charge or discharge cycle."
            );
            let _ = writeln!(out, "# TYPE mouse_power_cycle_seconds gauge");
            let _ = writeln!(out, "mouse_power_cycle_seconds {}", p.cycle_duration_s);
            let _ = writeln!(
                out,
                "# HELP mouse_power_cycle_amp_hours Integrated INA219 5V DC-DC branch amp-hours in the current cycle (excludes direct DC_IN motors and servos)."
            );
            let _ = writeln!(out, "# TYPE mouse_power_cycle_amp_hours gauge");
            let _ = writeln!(out, "mouse_power_cycle_amp_hours {:.4}", p.cycle_ah);
            let _ = writeln!(
                out,
                "# HELP mouse_power_cycle_watt_hours Integrated INA219 5V DC-DC branch watt-hours in the current cycle (excludes direct DC_IN motors and servos)."
            );
            let _ = writeln!(out, "# TYPE mouse_power_cycle_watt_hours gauge");
            let _ = writeln!(out, "mouse_power_cycle_watt_hours {:.3}", p.cycle_wh);
            let _ = writeln!(
                out,
                "# HELP mouse_power_events_total Total power and charger state transitions."
            );
            let _ = writeln!(out, "# TYPE mouse_power_events_total counter");
            for (kind, count) in self.power.event_counts() {
                let _ = writeln!(
                    out,
                    "mouse_power_events_total{{kind=\"{}\"}} {count}",
                    kind.as_str()
                );
            }
        }
        if let Some(diag) = &self.esp32_diag {
            if let Some(a) = diag.current_a {
                let _ = writeln!(
                    out,
                    "# HELP mouse_battery_current_amps Live INA219 5V DC-DC branch current in amperes (excludes direct DC_IN motors and gimbal servos)."
                );
                let _ = writeln!(out, "# TYPE mouse_battery_current_amps gauge");
                let _ = writeln!(out, "mouse_battery_current_amps {a:.3}");
            }
            if let Some(w) = diag.power_w {
                let _ = writeln!(
                    out,
                    "# HELP mouse_battery_power_watts Live INA219 5V DC-DC branch power in watts (excludes direct DC_IN motors and gimbal servos)."
                );
                let _ = writeln!(out, "# TYPE mouse_battery_power_watts gauge");
                let _ = writeln!(out, "mouse_battery_power_watts {w:.3}");
            }
            if let Some(fw) = diag.fw {
                let _ = writeln!(
                    out,
                    "# HELP mouse_esp32_fw_version Running ESP32 motor controller firmware revision."
                );
                let _ = writeln!(out, "# TYPE mouse_esp32_fw_version gauge");
                let _ = writeln!(out, "mouse_esp32_fw_version {fw}");
            }
            if let Some(dt) = diag.ctrl_max_dt_us {
                let _ = writeln!(
                    out,
                    "# HELP mouse_esp32_ctrl_max_dt_us Worst-case 100 Hz control loop interval in microseconds."
                );
                let _ = writeln!(out, "# TYPE mouse_esp32_ctrl_max_dt_us gauge");
                let _ = writeln!(out, "mouse_esp32_ctrl_max_dt_us {dt}");
            }
            if let Some(miss) = diag.ctrl_missed_deadlines {
                let _ = writeln!(
                    out,
                    "# HELP mouse_esp32_ctrl_missed_deadlines_total Cumulative missed 100 Hz control deadlines."
                );
                let _ = writeln!(
                    out,
                    "# TYPE mouse_esp32_ctrl_missed_deadlines_total counter"
                );
                let _ = writeln!(out, "mouse_esp32_ctrl_missed_deadlines_total {miss}");
            }
        }
        if let Some(h) = host {
            let _ = writeln!(
                out,
                "# HELP mouse_host_cpu_cores Number of logical CPU cores on the rover host."
            );
            let _ = writeln!(out, "# TYPE mouse_host_cpu_cores gauge");
            let _ = writeln!(out, "mouse_host_cpu_cores {}", h.cpu_cores);
            let _ = writeln!(
                out,
                "# HELP mouse_host_cpu_usage_ratio Rover host CPU utilization ratio (0.0 to 1.0)."
            );
            let _ = writeln!(out, "# TYPE mouse_host_cpu_usage_ratio gauge");
            let _ = writeln!(out, "mouse_host_cpu_usage_ratio {:.4}", h.cpu_usage_ratio);
            let _ = writeln!(
                out,
                "# HELP mouse_host_cpu_seconds_total Cumulative rover host CPU seconds by mode."
            );
            let _ = writeln!(out, "# TYPE mouse_host_cpu_seconds_total counter");
            let _ = writeln!(
                out,
                "mouse_host_cpu_seconds_total{{mode=\"user\"}} {:.2}",
                h.cpu_user_seconds
            );
            let _ = writeln!(
                out,
                "mouse_host_cpu_seconds_total{{mode=\"system\"}} {:.2}",
                h.cpu_system_seconds
            );
            let _ = writeln!(
                out,
                "mouse_host_cpu_seconds_total{{mode=\"idle\"}} {:.2}",
                h.cpu_idle_seconds
            );
            let _ = writeln!(
                out,
                "mouse_host_cpu_seconds_total{{mode=\"iowait\"}} {:.2}",
                h.cpu_iowait_seconds
            );
            let _ = writeln!(
                out,
                "mouse_host_cpu_seconds_total{{mode=\"other\"}} {:.2}",
                h.cpu_other_seconds
            );
            let _ = writeln!(
                out,
                "# HELP mouse_host_load1 Rover host 1-minute load average."
            );
            let _ = writeln!(out, "# TYPE mouse_host_load1 gauge");
            let _ = writeln!(out, "mouse_host_load1 {:.2}", h.load1);
            let _ = writeln!(
                out,
                "# HELP mouse_host_load5 Rover host 5-minute load average."
            );
            let _ = writeln!(out, "# TYPE mouse_host_load5 gauge");
            let _ = writeln!(out, "mouse_host_load5 {:.2}", h.load5);
            let _ = writeln!(
                out,
                "# HELP mouse_host_load15 Rover host 15-minute load average."
            );
            let _ = writeln!(out, "# TYPE mouse_host_load15 gauge");
            let _ = writeln!(out, "mouse_host_load15 {:.2}", h.load15);
            let _ = writeln!(
                out,
                "# HELP mouse_host_memory_total_bytes Total physical RAM in bytes."
            );
            let _ = writeln!(out, "# TYPE mouse_host_memory_total_bytes gauge");
            let _ = writeln!(out, "mouse_host_memory_total_bytes {}", h.mem_total_bytes);
            let _ = writeln!(
                out,
                "# HELP mouse_host_memory_available_bytes Available RAM in bytes (MemAvailable)."
            );
            let _ = writeln!(out, "# TYPE mouse_host_memory_available_bytes gauge");
            let _ = writeln!(
                out,
                "mouse_host_memory_available_bytes {}",
                h.mem_available_bytes
            );
            let _ = writeln!(
                out,
                "# HELP mouse_host_memory_used_bytes Used RAM in bytes (MemTotal - MemAvailable)."
            );
            let _ = writeln!(out, "# TYPE mouse_host_memory_used_bytes gauge");
            let _ = writeln!(out, "mouse_host_memory_used_bytes {}", h.mem_used_bytes);
            let _ = writeln!(
                out,
                "# HELP mouse_host_memory_used_ratio Used RAM fraction (0.0 to 1.0)."
            );
            let _ = writeln!(out, "# TYPE mouse_host_memory_used_ratio gauge");
            let _ = writeln!(out, "mouse_host_memory_used_ratio {:.4}", h.mem_used_ratio);
            if let Some(temp_c) = h.cpu_temp_c {
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_cpu_temp_celsius Rover host SoC temperature in degrees Celsius."
                );
                let _ = writeln!(out, "# TYPE mouse_host_cpu_temp_celsius gauge");
                let _ = writeln!(out, "mouse_host_cpu_temp_celsius {temp_c:.2}");
            }
            if let Some(mhz) = h.cpu_freq_mhz {
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_cpu_freq_mhz Current rover host CPU clock frequency in MHz."
                );
                let _ = writeln!(out, "# TYPE mouse_host_cpu_freq_mhz gauge");
                let _ = writeln!(out, "mouse_host_cpu_freq_mhz {mhz:.1}");
            }
            if let Some(ratio) = h.cpu_max_freq_ratio {
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_cpu_max_freq_ratio Fraction of CPU time spent at the highest frequency step (0..1)."
                );
                let _ = writeln!(out, "# TYPE mouse_host_cpu_max_freq_ratio gauge");
                let _ = writeln!(out, "mouse_host_cpu_max_freq_ratio {ratio:.4}");
            }
            if let Some(fan) = &h.fan {
                if let Some(rpm) = fan.rpm {
                    let _ = writeln!(
                        out,
                        "# HELP mouse_host_fan_rpm Rover host cooling fan speed in RPM."
                    );
                    let _ = writeln!(out, "# TYPE mouse_host_fan_rpm gauge");
                    let _ = writeln!(out, "mouse_host_fan_rpm {rpm}");
                }
                if let Some(ratio) = fan.pwm_ratio {
                    let _ = writeln!(
                        out,
                        "# HELP mouse_host_fan_pwm_ratio Rover host cooling fan PWM duty ratio (0..1)."
                    );
                    let _ = writeln!(out, "# TYPE mouse_host_fan_pwm_ratio gauge");
                    let _ = writeln!(out, "mouse_host_fan_pwm_ratio {ratio:.3}");
                }
            }
            if let Some(pmic) = &h.pmic_power {
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_pmic_watts Sum of regulated Pi 5 PMIC output rails in watts (excludes 5V USB and fan)."
                );
                let _ = writeln!(out, "# TYPE mouse_host_pmic_watts gauge");
                let _ = writeln!(out, "mouse_host_pmic_watts {:.3}", pmic.total_watts);
                if let Some(w) = pmic.vdd_core_watts {
                    let _ = writeln!(
                        out,
                        "# HELP mouse_host_pmic_vdd_core_watts Pi 5 BCM2712 VDD_CORE rail power in watts."
                    );
                    let _ = writeln!(out, "# TYPE mouse_host_pmic_vdd_core_watts gauge");
                    let _ = writeln!(out, "mouse_host_pmic_vdd_core_watts {w:.3}");
                }
                if let Some(w) = pmic.wifi_watts {
                    let _ = writeln!(
                        out,
                        "# HELP mouse_host_pmic_wifi_watts Pi 5 3V7_WL_SW wireless rail power in watts."
                    );
                    let _ = writeln!(out, "# TYPE mouse_host_pmic_wifi_watts gauge");
                    let _ = writeln!(out, "mouse_host_pmic_wifi_watts {w:.3}");
                }
                if let Some(v) = pmic.ext5v_volts {
                    let _ = writeln!(
                        out,
                        "# HELP mouse_host_ext5v_volts Pi 5 external 5V input rail voltage reported by PMIC ADC."
                    );
                    let _ = writeln!(out, "# TYPE mouse_host_ext5v_volts gauge");
                    let _ = writeln!(out, "mouse_host_ext5v_volts {v:.3}");
                }
            }
            if let Some(d) = &h.disk {
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_disk_total_bytes Total root filesystem capacity in bytes."
                );
                let _ = writeln!(out, "# TYPE mouse_host_disk_total_bytes gauge");
                let _ = writeln!(
                    out,
                    "mouse_host_disk_total_bytes{{mount=\"{}\"}} {}",
                    d.mount, d.total_bytes
                );
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_disk_available_bytes Available root filesystem space in bytes."
                );
                let _ = writeln!(out, "# TYPE mouse_host_disk_available_bytes gauge");
                let _ = writeln!(
                    out,
                    "mouse_host_disk_available_bytes{{mount=\"{}\"}} {}",
                    d.mount, d.available_bytes
                );
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_disk_used_ratio Fraction of root filesystem used (0..1)."
                );
                let _ = writeln!(out, "# TYPE mouse_host_disk_used_ratio gauge");
                let _ = writeln!(
                    out,
                    "mouse_host_disk_used_ratio{{mount=\"{}\"}} {:.4}",
                    d.mount, d.used_ratio
                );
            }
            if let Some(th) = &h.throttled {
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_throttled_bitmask Raw Raspberry Pi firmware get_throttled bitmask."
                );
                let _ = writeln!(out, "# TYPE mouse_host_throttled_bitmask gauge");
                let _ = writeln!(out, "mouse_host_throttled_bitmask {}", th.raw);
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_under_voltage_now 1 if Pi 5V under-voltage is currently active."
                );
                let _ = writeln!(out, "# TYPE mouse_host_under_voltage_now gauge");
                let _ = writeln!(
                    out,
                    "mouse_host_under_voltage_now {}",
                    if th.under_voltage_now { 1 } else { 0 }
                );
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_under_voltage_occurred 1 if Pi 5V under-voltage occurred since boot."
                );
                let _ = writeln!(out, "# TYPE mouse_host_under_voltage_occurred gauge");
                let _ = writeln!(
                    out,
                    "mouse_host_under_voltage_occurred {}",
                    if th.under_voltage_occurred { 1 } else { 0 }
                );
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_thermal_throttled_now 1 if Pi CPU thermal throttling is currently active."
                );
                let _ = writeln!(out, "# TYPE mouse_host_thermal_throttled_now gauge");
                let _ = writeln!(
                    out,
                    "mouse_host_thermal_throttled_now {}",
                    if th.throttled_now { 1 } else { 0 }
                );
            }
            if !h.net.is_empty() {
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_net_receive_bytes_total Total network bytes received per interface."
                );
                let _ = writeln!(out, "# TYPE mouse_host_net_receive_bytes_total counter");
                for n in &h.net {
                    let _ = writeln!(
                        out,
                        "mouse_host_net_receive_bytes_total{{iface=\"{}\"}} {}",
                        n.iface, n.rx_bytes
                    );
                }
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_net_transmit_bytes_total Total network bytes transmitted per interface."
                );
                let _ = writeln!(out, "# TYPE mouse_host_net_transmit_bytes_total counter");
                for n in &h.net {
                    let _ = writeln!(
                        out,
                        "mouse_host_net_transmit_bytes_total{{iface=\"{}\"}} {}",
                        n.iface, n.tx_bytes
                    );
                }
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_net_receive_packets_total Total network packets received per interface."
                );
                let _ = writeln!(out, "# TYPE mouse_host_net_receive_packets_total counter");
                for n in &h.net {
                    let _ = writeln!(
                        out,
                        "mouse_host_net_receive_packets_total{{iface=\"{}\"}} {}",
                        n.iface, n.rx_packets
                    );
                }
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_net_transmit_packets_total Total network packets transmitted per interface."
                );
                let _ = writeln!(out, "# TYPE mouse_host_net_transmit_packets_total counter");
                for n in &h.net {
                    let _ = writeln!(
                        out,
                        "mouse_host_net_transmit_packets_total{{iface=\"{}\"}} {}",
                        n.iface, n.tx_packets
                    );
                }
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_net_receive_errors_total Total network receive errors and drops per interface."
                );
                let _ = writeln!(out, "# TYPE mouse_host_net_receive_errors_total counter");
                for n in &h.net {
                    let _ = writeln!(
                        out,
                        "mouse_host_net_receive_errors_total{{iface=\"{}\"}} {}",
                        n.iface, n.rx_errors
                    );
                }
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_net_transmit_errors_total Total network transmit errors and drops per interface."
                );
                let _ = writeln!(out, "# TYPE mouse_host_net_transmit_errors_total counter");
                for n in &h.net {
                    let _ = writeln!(
                        out,
                        "mouse_host_net_transmit_errors_total{{iface=\"{}\"}} {}",
                        n.iface, n.tx_errors
                    );
                }
                let has_carrier = h.net.iter().any(|n| n.carrier.is_some());
                if has_carrier {
                    let _ = writeln!(
                        out,
                        "# HELP mouse_host_net_carrier 1 when link carrier is up on the interface, 0 otherwise."
                    );
                    let _ = writeln!(out, "# TYPE mouse_host_net_carrier gauge");
                    for n in &h.net {
                        if let Some(up) = n.carrier {
                            let _ = writeln!(
                                out,
                                "mouse_host_net_carrier{{iface=\"{}\"}} {}",
                                n.iface,
                                if up { 1 } else { 0 }
                            );
                        }
                    }
                }
            }
            if !h.wifi.is_empty() {
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_wifi_signal_dbm Wi-Fi receive signal level (RSSI) in dBm."
                );
                let _ = writeln!(out, "# TYPE mouse_host_wifi_signal_dbm gauge");
                for w in &h.wifi {
                    let _ = writeln!(
                        out,
                        "mouse_host_wifi_signal_dbm{{iface=\"{}\"}} {:.1}",
                        w.iface, w.signal_dbm
                    );
                }
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_wifi_link_quality Wi-Fi link quality reported by kernel wireless stats."
                );
                let _ = writeln!(out, "# TYPE mouse_host_wifi_link_quality gauge");
                for w in &h.wifi {
                    let _ = writeln!(
                        out,
                        "mouse_host_wifi_link_quality{{iface=\"{}\"}} {:.1}",
                        w.iface, w.link_quality
                    );
                }
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_wifi_retries_total Cumulative Wi-Fi excessive-retry discarded packets."
                );
                let _ = writeln!(out, "# TYPE mouse_host_wifi_retries_total counter");
                for w in &h.wifi {
                    let _ = writeln!(
                        out,
                        "mouse_host_wifi_retries_total{{iface=\"{}\"}} {}",
                        w.iface, w.retries
                    );
                }
            }
        }
        let _ = writeln!(
            out,
            "# HELP mouse_device_online 1 when a serial sensor link is currently open/online."
        );
        let _ = writeln!(out, "# TYPE mouse_device_online gauge");
        let _ = writeln!(
            out,
            "mouse_device_online{{device=\"lidar\"}} {}",
            if self.devices.lidar.connected { 1 } else { 0 }
        );
        let _ = writeln!(
            out,
            "mouse_device_online{{device=\"esp32_uart\"}} {}",
            if self.devices.uart.connected { 1 } else { 0 }
        );
        let _ = writeln!(
            out,
            "# HELP mouse_device_disconnects_total Total unexpected serial device disconnects since daemon start."
        );
        let _ = writeln!(out, "# TYPE mouse_device_disconnects_total counter");
        let _ = writeln!(
            out,
            "mouse_device_disconnects_total{{device=\"lidar\"}} {}",
            self.devices.lidar.disconnects_total
        );
        let _ = writeln!(
            out,
            "mouse_device_disconnects_total{{device=\"esp32_uart\"}} {}",
            self.devices.uart.disconnects_total
        );
        let _ = writeln!(
            out,
            "# HELP mouse_esp32_reboots_total Total unexpected ESP32 resets detected via millis() wrap/backstep."
        );
        let _ = writeln!(out, "# TYPE mouse_esp32_reboots_total counter");
        let _ = writeln!(
            out,
            "mouse_esp32_reboots_total {}",
            self.devices.esp32_reboots_total
        );
        if let Some(ovf) = self.esp32_diag.as_ref().and_then(|d| d.ina219_overflow) {
            let _ = writeln!(
                out,
                "# HELP mouse_ina219_overflow 1 when ESP32 INA219 ADC reports overflow."
            );
            let _ = writeln!(out, "# TYPE mouse_ina219_overflow gauge");
            let _ = writeln!(out, "mouse_ina219_overflow {}", if ovf { 1 } else { 0 });
        }
        if let Some(ref ac) = self.acoustic {
            ac.write_prometheus_metrics(&mut out);
        }
        out
    }
}

fn build_power_stream_event(
    mono_ms: u64,
    snap: &PowerSnapshot,
    recent: Option<&PowerEvent>,
) -> StreamEvent {
    StreamEvent::Power {
        mono_ms,
        state: snap.state,
        level: snap.level,
        tether_state: snap.tether_state,
        v_volts: snap.v_volts,
        ema_v: snap.ema_v,
        dv_dt_v_per_min: snap.dv_dt_v_per_min,
        soc_pct: snap.soc_pct,
        remaining_wh: snap.remaining_wh,
        remaining_minutes: snap.remaining_minutes,
        remaining_to_low_minutes: snap.remaining_to_low_minutes,
        ema_load_w: snap.ema_load_w,
        soc_calibrated: snap.soc_calibrated,
        charge_alert_soc_pct: snap.charge_alert_soc_pct,
        charge_alert_reached: snap.charge_alert_reached,
        recent_event: recent.map(|e| format!("{}: {}", e.kind.as_str(), e.detail)),
    }
}

fn format_uptime_compact(secs: u64) -> String {
    let days = secs / 86_400;
    let hours = (secs % 86_400) / 3_600;
    let mins = (secs % 3_600) / 60;
    if days > 0 {
        format!("{days}d{hours}h{mins}m")
    } else if hours > 0 {
        format!("{hours}h{mins}m")
    } else if mins > 0 {
        format!("{mins}m")
    } else {
        format!("{secs}s")
    }
}

fn now_unix_s() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs())
}

/// If a local persistent `moused --daemon` is already listening at `addr`, relay its
/// NDJSON stream to `stdout` until `stop` or `stdin` EOF and return `Ok(true)`.
/// Returns `Ok(false)` immediately if nothing is listening at `addr`.
#[cfg(unix)]
pub fn try_relay_tcp_to_stdio(addr: &str, stop: &AtomicBool) -> io::Result<bool> {
    use std::net::ToSocketAddrs;
    let Some(sock) = addr.to_socket_addrs().ok().and_then(|mut it| it.next()) else {
        return Ok(false);
    };
    let Ok(mut stream) = TcpStream::connect_timeout(&sock, Duration::from_millis(250)) else {
        return Ok(false);
    };
    let _ = stream.set_read_timeout(Some(Duration::from_millis(50)));
    let mut out = crate::BoundedFdWriter::new(
        libc::STDOUT_FILENO,
        stop,
        true,
        crate::DEFAULT_WRITE_TIMEOUT,
    )?;
    let mut buf = [0u8; 4096];
    while !stop.load(Ordering::Relaxed) && !crate::stdin_closed() {
        match stream.read(&mut buf) {
            Ok(0) => break,
            Ok(n) => {
                if out.write_all(&buf[..n]).is_err() {
                    break;
                }
            }
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                ) => {}
            Err(_) => break,
        }
    }
    Ok(true)
}

/// Run the persistent multi-client `moused` daemon until `stop` becomes true.
pub fn run_daemon(config: DaemonConfig, stop: Arc<AtomicBool>) -> io::Result<()> {
    let tcp_listener = TcpListener::bind(&config.listen_addr)?;
    let http_listener = match &config.http_addr {
        Some(addr) => Some(TcpListener::bind(addr)?),
        None => None,
    };
    run_daemon_with_listeners(config, tcp_listener, http_listener, stop)
}

/// Same as `run_daemon`, accepting pre-bound listeners (for ephemeral port testing).
pub fn run_daemon_with_listeners(
    config: DaemonConfig,
    tcp_listener: TcpListener,
    http_listener: Option<TcpListener>,
    stop: Arc<AtomicBool>,
) -> io::Result<()> {
    if config.imu_flight.is_some() && (config.replay_bytes.is_some() || config.uart_dev.is_none()) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "IMU flight recording requires live UART telemetry",
        ));
    }
    if (config.tof_dev.is_some() || config.rear_tof_dev.is_some()) && config.replay_bytes.is_some()
        || (config.tof_dev.is_none() && config.depth_profile.is_some())
        || (config.rear_tof_dev.is_none() && config.rear_depth_profile.is_some())
        || (config.tof_dev.is_none()
            && config.rear_tof_dev.is_none()
            && config.terrain_alignment.is_some())
    {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "ToF needs a live source and depth calibration/profile needs a matching ToF reader",
        ));
    }
    if let Some(ref prof) = config.depth_profile {
        prof.validate()
            .map_err(|e| io::Error::new(io::ErrorKind::InvalidInput, e))?;
    }
    if let Some(ref prof) = config.rear_depth_profile {
        prof.validate_rear()
            .map_err(|e| io::Error::new(io::ErrorKind::InvalidInput, e))?;
    }
    #[cfg(target_os = "linux")]
    depth::validate_config(&config)?;
    console::validate_config(&config)?;
    #[cfg(not(target_os = "linux"))]
    if config.tof_dev.is_some() || config.rear_tof_dev.is_some() {
        return Err(io::Error::new(
            io::ErrorKind::Unsupported,
            "the Pico depth reader requires Linux",
        ));
    }
    let source = if config.replay_bytes.is_some() {
        "replay".to_owned()
    } else {
        "live".to_owned()
    };
    let listen_desc = tcp_listener
        .local_addr()
        .map_or_else(|_| config.listen_addr.clone(), |a| a.to_string());
    let http_desc = http_listener
        .as_ref()
        .and_then(|l| l.local_addr().ok())
        .map_or_else(|| "off".to_owned(), |a| a.to_string());
    let teleop_socket = match &config.teleop_addr {
        Some(addr) => Some(UdpSocket::bind(addr)?),
        None => None,
    };
    let teleop_port = teleop_socket
        .as_ref()
        .and_then(|s| s.local_addr().ok())
        .map(|a| a.port());
    let teleop_desc = teleop_socket
        .as_ref()
        .and_then(|s| s.local_addr().ok())
        .map_or_else(|| "off".to_owned(), |a| a.to_string());
    let usb_control = if !config.usb_power_control {
        UsbPortPowerControl::disabled()
    } else if let Some(paths) = config.usb_port_disable_paths.clone() {
        UsbPortPowerControl::from_paths(paths)
    } else if source == "live" {
        UsbPortPowerControl::discover_linux_root_ports()
    } else {
        UsbPortPowerControl::disabled()
    };
    let usb_ports_n = usb_control.port_count();
    let has_lidar = source == "live" && !config.lidar_dev.is_empty();
    let has_depth = config.tof_dev.is_some();
    let has_rear_depth = config.rear_tof_dev.is_some();
    #[cfg(target_os = "linux")]
    let has_console = config.console_dev.is_some();
    #[cfg(not(target_os = "linux"))]
    let has_console = false;
    let has_acoustic = config.acoustic.is_some() && config.acoustic_replay_pcm.is_none();
    let standby = Arc::new(
        StandbyCoordinator::new(
            config.idle_standby_secs,
            usb_control,
            has_lidar,
            has_depth,
            has_acoustic,
        )
        .with_rear_depth(has_rear_depth)
        .with_console(has_console),
    );

    log::info(
        "boot",
        &format!(
            "moused v{PROTOCOL_VERSION} starting source={source} motion={} tcp={listen_desc} http={http_desc} teleop={teleop_desc} lidar={} uart={} idle_standby={}s usb_ports={usb_ports_n} status_every={}s log={}",
            if config.enable_motion {
                "enabled"
            } else {
                "read-only"
            },
            config.lidar_dev,
            config.uart_dev.as_deref().unwrap_or("none"),
            config.idle_standby_secs,
            config.status_interval_secs,
            log::max_level().as_str()
        ),
    );
    let started_at = Instant::now();
    let (uart_tx, uart_rx) = if config.enable_motion {
        let (tx, rx) = mpsc::sync_channel::<String>(UART_QUEUE_CAP);
        (Some(tx), Some(rx))
    } else {
        (None, None)
    };
    #[cfg(unix)]
    let (uart_wake_tx, uart_wake_rx) = if config.enable_motion {
        match create_uart_wake_pipe() {
            Some((tx, rx)) => (Some(tx), Some(rx)),
            None => (None, None),
        }
    } else {
        (None, None)
    };
    let hardware = Arc::new(config.hardware());
    let rear_depth_override = config.rear_tof_dev.as_ref().map(|_| {
        (
            config.rear_depth_mount(),
            config.rear_depth_calibration().to_owned(),
        )
    });
    #[cfg(target_os = "linux")]
    let front_rotate_180 = config.depth_profile.as_ref().is_some_and(|p| p.rotate_180);
    #[cfg(target_os = "linux")]
    let rear_rotate_180 = config.rear_depth_rotate_180();
    let mut hub_init = HubState::new(
        source.clone(),
        started_at,
        config.power_log,
        config.power_state,
        config.critical_shutdown_secs,
        config.tether_gpio_file,
        config.tether_gpio_active_low,
        config.chat_log,
        config.enable_motion,
        uart_tx,
    );
    hub_init
        .power
        .set_charge_alert_soc_pct(config.charge_alert_soc_pct);
    hub_init
        .motion
        .set_effectiveness_policy(config.effectiveness_policy);
    #[cfg(unix)]
    {
        hub_init.uart_wake = uart_wake_tx;
    }
    hub_init.devices = DeviceHealthTracker::new(
        (!config.lidar_dev.is_empty()).then(|| config.lidar_dev.clone()),
        config.uart_dev.clone(),
        source == "replay",
    );
    hub_init.standby = Arc::clone(&standby);
    hub_init.teleop_port = teleop_port;
    hub_init.world.rig = config.rig;
    hub_init.world.depth_override = config
        .depth_profile
        .as_ref()
        .map(|p| (p.mount, p.calibration.clone()));
    hub_init.world.rear_depth_override = rear_depth_override;
    hub_init.front_tof_configured = config.tof_dev.is_some();
    hub_init.rear_tof_configured = config.rear_tof_dev.is_some();
    hub_init.motion.camera_mount = config
        .camera_mount
        .unwrap_or_else(|| config.rig.camera_mount());
    hub_init.hardware = hardware;
    hub_init.world.configure_terrain(config.terrain_alignment);
    hub_init.terrain = config.tof_dev.as_ref().map(|_| Terrain {
        alignment: config.terrain_alignment,
    });
    if let Some(ref acfg) = config.acoustic {
        hub_init.acoustic = Some(AcousticTracker::new(acfg));
    }
    if let Some(ref cdev) = config.console_dev {
        hub_init.console = Some(console::ConsoleState::new(cdev.clone()));
    }
    // Complete fallible listener setup BEFORE spawning worker threads so setup errors
    // never leave detached background workers running.
    tcp_listener.set_nonblocking(true)?;
    let flight_worker = if let Some(flight) = config.imu_flight {
        let (input, worker) = flight.start(hub_init.started_unix_s)?;
        hub_init.imu_flight = Some(input);
        Some(worker)
    } else {
        None
    };
    let hub = Arc::new(Mutex::new(hub_init));
    let camera = Arc::new(CameraStream::new(config.camera_dev.clone()));

    #[cfg(target_os = "linux")]
    let mut reserved_console_devs = Vec::new();
    #[cfg(target_os = "linux")]
    {
        if !config.lidar_dev.is_empty() {
            reserved_console_devs.push(config.lidar_dev.clone());
        }
        if let Some(ref u) = config.uart_dev {
            reserved_console_devs.push(u.clone());
        }
        if let Some(ref t) = config.tof_dev {
            reserved_console_devs.push(t.clone());
        }
        if let Some(ref t) = config.rear_tof_dev {
            reserved_console_devs.push(t.clone());
        }
    }

    #[cfg(target_os = "linux")]
    let depth_handle = config.tof_dev.map(|device| {
        let hub = Arc::clone(&hub);
        let stop = Arc::clone(&stop);
        let standby = Arc::clone(&standby);
        thread::spawn(move || {
            depth::run(
                &device,
                depth::DepthRole::Front,
                front_rotate_180,
                started_at,
                hub,
                stop,
                standby,
            )
        })
    });
    #[cfg(target_os = "linux")]
    let rear_depth_handle = config.rear_tof_dev.map(|device| {
        let hub = Arc::clone(&hub);
        let stop = Arc::clone(&stop);
        let standby = Arc::clone(&standby);
        thread::spawn(move || {
            depth::run(
                &device,
                depth::DepthRole::Rear,
                rear_rotate_180,
                started_at,
                hub,
                stop,
                standby,
            )
        })
    });
    #[cfg(target_os = "linux")]
    let console_handle = config.console_dev.map(|device| {
        let hub = Arc::clone(&hub);
        let camera = Arc::clone(&camera);
        let stop = Arc::clone(&stop);
        let standby = Arc::clone(&standby);
        thread::spawn(move || {
            console::run(&device, reserved_console_devs, hub, camera, stop, standby)
        })
    });

    // 1b. Optional live (or mock replay) USB acoustic capture + STFT worker thread.
    let acoustic_handle = config.acoustic.map(|acfg| {
        let hub_ac = Arc::clone(&hub);
        let stop_ac = Arc::clone(&stop);
        let standby_ac = Arc::clone(&standby);
        let replay_pcm = config.acoustic_replay_pcm;
        thread::spawn(move || {
            let on_event = |ev: AcousticWorkerEvent| {
                if let Ok(mut g) = hub_ac.lock() {
                    g.observe_acoustic_worker_event(ev);
                }
            };
            let on_frame = |frame: AcousticFrameEvent| {
                if let Ok(mut g) = hub_ac.lock() {
                    g.observe_acoustic(frame);
                }
            };
            if let Some(pcm) = replay_pcm {
                run_replay_acoustic_worker(acfg, pcm, started_at, stop_ac, on_event, on_frame);
            } else {
                #[cfg(unix)]
                run_live_acoustic_worker_with_standby(
                    acfg, started_at, stop_ac, standby_ac, on_event, on_frame,
                );
                #[cfg(not(unix))]
                {
                    let _ = (acfg, standby_ac, on_event, on_frame);
                }
            }
        })
    });

    // 1. Sensor reader & motion writer thread (continuous even when 0 TCP clients are attached).
    let hub_sensor = Arc::clone(&hub);
    let stop_sensor = Arc::clone(&stop);
    let standby_sensor = Arc::clone(&standby);
    let lidar_dev = config.lidar_dev;
    let uart_dev = config.uart_dev;
    let replay_bytes = config.replay_bytes;
    let enable_motion = config.enable_motion;
    let sensor_handle = thread::spawn(move || {
        if let Some(bytes) = replay_bytes {
            let _ = standby_sensor;
            run_replay_feed(
                &hub_sensor,
                started_at,
                &bytes,
                uart_rx.as_ref(),
                &stop_sensor,
            );
        } else {
            #[cfg(unix)]
            run_live_serial_feed(
                &hub_sensor,
                started_at,
                &lidar_dev,
                uart_dev.as_deref(),
                enable_motion,
                uart_rx.as_ref(),
                uart_wake_rx.as_ref(),
                &standby_sensor,
                &stop_sensor,
            );
            #[cfg(not(unix))]
            {
                let _ = (lidar_dev, uart_dev, enable_motion, uart_rx, standby_sensor);
            }
        }
    });

    // 2. Maintenance thread: periodic ship's-log status heartbeat + automatic idle standby timer.
    let status_handle =
        (config.status_interval_secs > 0 || config.idle_standby_secs > 0).then(|| {
            let hub_status = Arc::clone(&hub);
            let cam_status = Arc::clone(&camera);
            let standby_status = Arc::clone(&standby);
            let stop_status = Arc::clone(&stop);
            let status_interval = (config.status_interval_secs > 0)
                .then(|| Duration::from_secs(config.status_interval_secs));
            let auto_standby_enabled = config.idle_standby_secs > 0;
            thread::spawn(move || {
                let mut last_emit = Instant::now();
                while !stop_status.load(Ordering::Relaxed) {
                    thread::sleep(Duration::from_millis(250));
                    if auto_standby_enabled {
                        let cam_active = cam_status.is_active();
                        let busy = hub_status
                            .lock()
                            .map_or(true, |guard| guard.is_busy(cam_active));
                        if standby_status.should_auto_standby(busy) {
                            let prev_epoch = standby_status.settled_standby_epoch();
                            let _ = standby_status.enter_standby(
                                "idle_timeout",
                                || cam_status.force_stop(),
                                || cam_status.is_active(),
                                &stop_status,
                            );
                            if let Some(new_epoch) = standby_status.settled_standby_epoch()
                                && Some(new_epoch) != prev_epoch
                                && let Ok(mut guard) = hub_status.lock()
                            {
                                guard.on_standby_entered(new_epoch);
                            }
                        }
                    }
                    if let Some(interval) = status_interval
                        && last_emit.elapsed() >= interval
                    {
                        last_emit = Instant::now();
                        let host = sample_host_outside_lock(&hub_status);
                        if let Ok(mut guard) = hub_status.lock() {
                            let summary = guard.format_status_line(host);
                            log::info("status", &summary);
                        }
                    }
                }
            })
        });

    // 3. Optional HTTP status/metrics/snapshot server thread.
    let http_handle = http_listener.map(|listener| {
        let hub_http = Arc::clone(&hub);
        let stop_http = Arc::clone(&stop);
        let cam_http = Arc::clone(&camera);
        let standby_http = Arc::clone(&standby);
        thread::spawn(move || {
            let _ = serve_http(listener, hub_http, cam_http, standby_http, stop_http);
        })
    });

    // 3b. Optional low-latency UDP teleop control thread (50 Hz drive/gimbal/stop + Reflex feedback).
    let teleop_handle = teleop_socket.map(|socket| {
        let hub_tel = Arc::clone(&hub);
        let standby_tel = Arc::clone(&standby);
        let stop_tel = Arc::clone(&stop);
        thread::spawn(move || {
            let _ = serve_teleop_udp(socket, hub_tel, standby_tel, stop_tel);
        })
    });

    // 4. Multi-client NDJSON TCP accept loop on the current thread.
    let mut accept_err: Option<io::Error> = None;
    while !stop.load(Ordering::Relaxed) {
        match tcp_listener.accept() {
            Ok((stream, _peer)) => {
                let _ = stream.set_nodelay(true);
                let _ = stream.set_write_timeout(Some(CLIENT_WRITE_TIMEOUT));
                let hub_c = Arc::clone(&hub);
                let standby_c = Arc::clone(&standby);
                let stop_c = Arc::clone(&stop);
                thread::spawn(move || handle_stream_client(stream, hub_c, standby_c, stop_c));
            }
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                thread::sleep(Duration::from_millis(20));
            }
            Err(e) => {
                stop.store(true, Ordering::Relaxed);
                accept_err = Some(e);
                break;
            }
        }
    }

    let _ = sensor_handle.join();
    #[cfg(target_os = "linux")]
    if let Some(h) = depth_handle {
        let _ = h.join();
    }
    #[cfg(target_os = "linux")]
    if let Some(h) = rear_depth_handle {
        let _ = h.join();
    }
    #[cfg(target_os = "linux")]
    if let Some(h) = console_handle {
        let _ = h.join();
    }
    if let Some(h) = acoustic_handle {
        let _ = h.join();
    }
    if let Some(h) = status_handle {
        let _ = h.join();
    }
    if let Some(h) = http_handle {
        let _ = h.join();
    }
    if let Some(h) = teleop_handle {
        let _ = h.join();
    }
    camera.shutdown();
    standby.finish_daemon_shutdown();
    let shutdown_host = sample_host_outside_lock(&hub);
    if let Ok(mut guard) = hub.lock() {
        guard.power.save_state();
        let summary = guard.format_status_line(shutdown_host);
        log::info("boot", &format!("moused stopping ({summary})"));
    }
    if let Some(worker) = flight_worker {
        // HTTP handlers may still own the hub. Close the sole sender explicitly,
        // then drain and finish a partial clip without holding the hub lock.
        drop(
            hub.lock()
                .unwrap_or_else(|e| e.into_inner())
                .imu_flight
                .take(),
        );
        imu_flight::finish(worker);
    }
    match accept_err {
        Some(e) => Err(e),
        None => Ok(()),
    }
}

fn handle_stream_client(
    mut stream: TcpStream,
    hub: Arc<Mutex<HubState>>,
    standby: Arc<StandbyCoordinator>,
    stop: Arc<AtomicBool>,
) {
    let peer_desc = stream
        .peer_addr()
        .map_or_else(|_| "unknown".to_owned(), |a| a.to_string());
    let (id, rx, init_events) = match hub.lock() {
        Ok(mut guard) => guard.add_client(),
        Err(_) => return,
    };
    let (woke, _) = standby.wake("tcp_client");
    if woke && let Ok(mut guard) = hub.lock() {
        guard.force_refresh_oled();
    }
    log::debug(
        "stream",
        &format!("client #{id} connected from {peer_desc}"),
    );
    for ev in init_events {
        let Ok(mut line) = serde_json::to_string(&ev) else {
            continue;
        };
        line.push('\n');
        if stream.write_all(line.as_bytes()).is_err() {
            if let Ok(mut guard) = hub.lock() {
                guard.remove_client(id);
            }
            standby.note_activity();
            log::debug("stream", &format!("client #{id} write failed during init"));
            return;
        }
    }
    let _ = stream.flush();

    while !stop.load(Ordering::Relaxed) {
        match rx.recv_timeout(Duration::from_millis(100)) {
            Ok(line) => {
                if stream.write_all(line.as_bytes()).is_err() {
                    break;
                }
            }
            Err(mpsc::RecvTimeoutError::Timeout) => {}
            Err(mpsc::RecvTimeoutError::Disconnected) => break,
        }
    }
    if let Ok(mut guard) = hub.lock() {
        guard.remove_client(id);
    }
    standby.note_activity();
    log::debug("stream", &format!("client #{id} disconnected"));
}

fn run_replay_feed(
    hub: &Arc<Mutex<HubState>>,
    started_at: Instant,
    raw_bytes: &[u8],
    uart_rx: Option<&Receiver<String>>,
    stop: &AtomicBool,
) {
    let mut framer = RevolutionFramer::default();
    let mut doubled = Vec::with_capacity(raw_bytes.len() * 2);
    doubled.extend_from_slice(raw_bytes);
    doubled.extend_from_slice(raw_bytes);
    let valid_revs: Vec<Vec<u8>> = framer
        .push_bytes(&doubled)
        .into_iter()
        .filter(|r| {
            !comparison::revolutions(&ld19::decode(r)).is_empty()
                || !ld19::decode(r).frames.is_empty()
        })
        .collect();
    if valid_revs.is_empty() {
        return;
    }

    for (idx, rev) in valid_revs.iter().cycle().enumerate() {
        if stop.load(Ordering::Relaxed) {
            break;
        }
        let seq = idx as u64 + 1;
        if let Ok(mut guard) = hub.lock() {
            let scan_ms = started_at.elapsed().as_millis() as u64;
            guard.observe_scan_raw(seq, scan_ms, 0, rev);
            // Generate this synthetic sample after scan matching. Using the scan's
            // timestamp can make a new replay sample stale in a debug build.
            guard.observe_event(StreamEvent::Telemetry {
                mono_ms: started_at.elapsed().as_millis() as u64,
                v_volts: 11.40,
                pan_deg: Some(0.0),
                tilt_deg: Some(0.0),
                odl_cm: 0.0,
                odr_cm: 0.0,
                el_ticks: Some(0),
                er_ticks: Some(0),
                l_mps: 0.0,
                r_mps: 0.0,
                gz_raw: 0,
                raw_esp32: None,
            });
            guard.tick_motion();
        }
        for slice in 0..10 {
            if stop.load(Ordering::Relaxed) {
                return;
            }
            if let Some(rx) = uart_rx {
                while rx.try_recv().is_ok() {}
            }
            thread::sleep(Duration::from_millis(10));
            if slice == 4
                && let Ok(mut guard) = hub.lock()
            {
                let mid_ms = started_at.elapsed().as_millis() as u64;
                guard.observe_event(StreamEvent::Telemetry {
                    mono_ms: mid_ms,
                    v_volts: 11.40,
                    pan_deg: Some(0.0),
                    tilt_deg: Some(0.0),
                    odl_cm: 0.0,
                    odr_cm: 0.0,
                    el_ticks: Some(0),
                    er_ticks: Some(0),
                    l_mps: 0.0,
                    r_mps: 0.0,
                    gz_raw: 0,
                    raw_esp32: None,
                });
                guard.tick_motion();
            } else if slice % 2 == 1
                && let Ok(mut guard) = hub.lock()
            {
                guard.tick_motion();
            }
        }
    }
}

#[cfg(unix)]
enum UartPort {
    ReadOnly(ReadOnlySerial),
    ReadWrite(ReadWriteSerial),
}

#[cfg(unix)]
impl UartPort {
    fn open(path: &str, enable_motion: bool) -> io::Result<Self> {
        if enable_motion {
            ReadWriteSerial::open(path, libc::B115200).map(Self::ReadWrite)
        } else {
            ReadOnlySerial::open(path, libc::B115200).map(Self::ReadOnly)
        }
    }

    fn fd(&self) -> i32 {
        match self {
            Self::ReadOnly(d) => d.fd,
            Self::ReadWrite(d) => d.fd,
        }
    }

    fn read_chunk(&self, buf: &mut [u8]) -> io::Result<usize> {
        match self {
            Self::ReadOnly(d) => d.read_chunk(buf),
            Self::ReadWrite(d) => d.read_chunk(buf),
        }
    }

    fn write_line(&self, line: &str) -> io::Result<()> {
        match self {
            Self::ReadOnly(_) => Ok(()),
            Self::ReadWrite(d) => d.write_all_bounded(line.as_bytes(), Duration::from_millis(40)),
        }
    }
}

/// Sample host metrics (including periodic `vcgencmd pmic_read_adc`) without holding `hub.lock()`.
fn sample_host_outside_lock(hub: &Arc<Mutex<HubState>>) -> Option<HostSnapshot> {
    let host_tracker = hub.lock().ok().map(|g| Arc::clone(&g.host))?;
    host_tracker.lock().ok().and_then(|mut h| h.sample())
}

/// Non-blockingly drain all queued ESP32 UART lines, stamping each read with a fresh monotonic
/// timestamp. Returns `true` if the UART descriptor returned a hard read error.
#[cfg(unix)]
fn drain_uart_rx(
    uart: &Option<UartPort>,
    scratch: &mut [u8],
    uart_buf: &mut Vec<u8>,
    uart_synced: &mut bool,
    started_at: Instant,
    hub: &Arc<Mutex<HubState>>,
) -> bool {
    let Some(dev) = uart.as_ref() else {
        return false;
    };
    for _ in 0..4 {
        match dev.read_chunk(scratch) {
            Ok(n) if n > 0 => {
                let mono_ms = started_at.elapsed().as_millis() as u64;
                uart_buf.extend_from_slice(&scratch[..n]);
                let mut events = Vec::new();
                while let Some(pos) = uart_buf.iter().position(|&b| b == b'\n') {
                    let line_bytes: Vec<u8> = uart_buf.drain(..=pos).collect();
                    if !*uart_synced {
                        *uart_synced = true;
                        continue;
                    }
                    if let Ok(line) = std::str::from_utf8(&line_bytes)
                        && let Some(ev) = parse_esp32_telemetry(line, mono_ms)
                    {
                        events.push(ev);
                    }
                }
                if uart_buf.len() > 4096 {
                    uart_buf.clear();
                    *uart_synced = false;
                }
                if !events.is_empty()
                    && let Ok(mut guard) = hub.lock()
                {
                    for ev in events {
                        guard.observe_event(ev);
                    }
                }
                if n < scratch.len() {
                    break;
                }
            }
            Ok(_) => break,
            Err(_) => return true,
        }
    }
    false
}

#[cfg(unix)]
struct UartWakeTx(std::os::fd::OwnedFd);

#[cfg(unix)]
impl UartWakeTx {
    fn wake(&self) {
        use std::os::fd::AsRawFd;
        let byte: u8 = 1;
        // SAFETY: non-blocking 1-byte write to owned pipe write-end.
        let _ = unsafe { libc::write(self.0.as_raw_fd(), (&raw const byte).cast(), 1) };
    }
}

#[cfg(unix)]
struct UartWakeRx(std::os::fd::OwnedFd);

#[cfg(unix)]
impl UartWakeRx {
    fn fd(&self) -> libc::c_int {
        use std::os::fd::AsRawFd;
        self.0.as_raw_fd()
    }

    fn drain(&self) {
        use std::os::fd::AsRawFd;
        let mut buf = [0u8; 64];
        loop {
            // SAFETY: non-blocking drain of owned pipe read-end.
            let n = unsafe { libc::read(self.0.as_raw_fd(), buf.as_mut_ptr().cast(), buf.len()) };
            if n <= 0 {
                break;
            }
        }
    }
}

#[cfg(unix)]
fn create_uart_wake_pipe() -> Option<(UartWakeTx, UartWakeRx)> {
    use std::os::fd::{FromRawFd, OwnedFd};
    let mut fds = [-1i32; 2];
    // SAFETY: valid 2-element array for pipe(2).
    if unsafe { libc::pipe(fds.as_mut_ptr()) } != 0 {
        return None;
    }
    for &fd in &fds {
        // SAFETY: setting O_NONBLOCK and FD_CLOEXEC on newly created pipe FDs.
        unsafe {
            let fl = libc::fcntl(fd, libc::F_GETFL);
            if fl >= 0 {
                let _ = libc::fcntl(fd, libc::F_SETFL, fl | libc::O_NONBLOCK);
            }
            let _ = libc::fcntl(fd, libc::F_SETFD, libc::FD_CLOEXEC);
        }
    }
    // SAFETY: both FDs were returned by pipe(2) and are uniquely owned.
    Some((
        UartWakeTx(unsafe { OwnedFd::from_raw_fd(fds[1]) }),
        UartWakeRx(unsafe { OwnedFd::from_raw_fd(fds[0]) }),
    ))
}

fn is_wheel_zero_cmd(line: &str) -> bool {
    if line == ESP32_ZERO_CMD {
        return true;
    }
    let Ok(v) = serde_json::from_str::<Value>(line.trim()) else {
        return false;
    };
    match v.get("T").and_then(Value::as_i64) {
        Some(0) => true,
        Some(1 | 11) => {
            v.get("L").and_then(Value::as_f64) == Some(0.0)
                && v.get("R").and_then(Value::as_f64) == Some(0.0)
        }
        Some(13) => {
            v.get("X").and_then(Value::as_f64) == Some(0.0)
                && v.get("Z").and_then(Value::as_f64) == Some(0.0)
        }
        _ => false,
    }
}

fn is_nonzero_drive_cmd(line: &str) -> bool {
    if is_wheel_zero_cmd(line) {
        return false;
    }
    let Ok(v) = serde_json::from_str::<Value>(line.trim()) else {
        return false;
    };
    matches!(v.get("T").and_then(Value::as_i64), Some(1 | 11 | 13))
}

/// Drain outbound UART traffic in strict safety-priority order:
///   0. Urgent wheel-stop commands (`urgent_uart_queue`), discarding superseded
///      nonzero drive commands sitting in `uart_rx`.
///   1. Normal motion, init, gimbal, and LED commands (`uart_rx`).
///   2. Single replaceable OLED slot (`pending_oled_tx`), only after Tiers 0 & 1
///      are empty and deferring oversized (> 500 B) frames while actively driving.
///
/// Commits `oled_actor.mark_written` / `oled_written_text` strictly AFTER a
/// successful serial write so dropped/failed frames automatically self-heal.
fn drain_uart_outbox_with<F>(
    hub: &Arc<Mutex<HubState>>,
    uart_rx: Option<&Receiver<String>>,
    started_at: Instant,
    mut write_fn: F,
) -> bool
where
    F: FnMut(&str) -> io::Result<()>,
{
    // Tier 0: pull all urgent stops first.
    let urgent: Vec<String> = hub
        .lock()
        .map(|mut g| g.urgent_uart_queue.drain(..).collect())
        .unwrap_or_default();
    let had_urgent_stop = !urgent.is_empty();

    let mut normal = Vec::new();
    if let Some(rx) = uart_rx {
        while let Ok(line) = rx.try_recv() {
            // If an urgent stop is active, drop obsolete pending nonzero drive commands.
            if had_urgent_stop && is_nonzero_drive_cmd(&line) {
                continue;
            }
            normal.push(line);
        }
    }

    for line in urgent.iter().chain(normal.iter()) {
        match write_fn(line) {
            Ok(()) => {
                let write_us = started_at.elapsed().as_micros() as u64;
                if let Ok(mut guard) = hub.lock() {
                    guard.motion.record_uart_write_us(write_us, line);
                }
            }
            Err(err) => {
                log::warn("serial", &format!("uart write error: {err}"));
                if let Ok(mut guard) = hub.lock() {
                    guard.invalidate_oled_hardware_state();
                }
                return true;
            }
        }
    }

    // Tier 2: single replaceable OLED frame, only when no urgent stop just ran
    // and no higher-priority commands arrived in the meantime.
    let maybe_oled = if let Ok(mut guard) = hub.lock() {
        if !guard.urgent_uart_queue.is_empty() {
            None
        } else {
            if guard.oled_dirty {
                guard.refresh_oled_inner(false);
            }
            let driving = guard.motion.is_actively_driving();
            let defer_dense = driving
                && guard
                    .pending_oled_tx
                    .as_ref()
                    .is_some_and(|tx| tx.total_wire_bytes() > OLED_MOVING_MAX_WIRE_BYTES);
            if defer_dense {
                None
            } else {
                guard.pending_oled_tx.take()
            }
        }
    } else {
        None
    };

    if let Some(oled_tx) = maybe_oled {
        match oled_tx {
            PendingOledTx::Pixel { fb, line } => match write_fn(&line) {
                Ok(()) => {
                    let write_us = started_at.elapsed().as_micros() as u64;
                    if let Ok(mut guard) = hub.lock() {
                        guard.motion.record_uart_write_us(write_us, &line);
                        guard.oled_actor.mark_written(*fb);
                    }
                }
                Err(err) => {
                    log::warn("serial", &format!("uart oled write error: {err}"));
                    if let Ok(mut guard) = hub.lock() {
                        guard.invalidate_oled_hardware_state();
                    }
                    return true;
                }
            },
            PendingOledTx::Text { lines, uart_lines } => {
                for line in &uart_lines {
                    if let Err(err) = write_fn(line) {
                        log::warn("serial", &format!("uart oled write error: {err}"));
                        if let Ok(mut guard) = hub.lock() {
                            guard.invalidate_oled_hardware_state();
                        }
                        return true;
                    }
                    let write_us = started_at.elapsed().as_micros() as u64;
                    if let Ok(mut guard) = hub.lock() {
                        guard.motion.record_uart_write_us(write_us, line);
                    }
                }
                if let Ok(mut guard) = hub.lock() {
                    guard.oled_written_text = Some(lines);
                }
            }
        }
    }

    false
}

#[cfg(unix)]
fn drain_uart_queue(
    uart: &mut Option<UartPort>,
    uart_rx: Option<&Receiver<String>>,
    hub: &Arc<Mutex<HubState>>,
    started_at: Instant,
) {
    let Some(port) = uart.as_ref() else {
        // Without an open serial port, drop stale motion traffic when urgent stops arrive
        // and leave pending OLED dirty so it renders cleanly once UART reconnects.
        return;
    };
    let dropped = drain_uart_outbox_with(hub, uart_rx, started_at, |line| port.write_line(line));
    if dropped {
        if let Ok(mut guard) = hub.lock() {
            guard.reset_standby_physical_wake();
        }
        *uart = None;
    }
}

#[cfg(unix)]
#[allow(clippy::too_many_arguments)]
fn run_live_serial_feed(
    hub: &Arc<Mutex<HubState>>,
    started_at: Instant,
    lidar_dev: &str,
    uart_dev: Option<&str>,
    enable_motion: bool,
    uart_rx: Option<&Receiver<String>>,
    uart_wake_rx: Option<&UartWakeRx>,
    standby: &StandbyCoordinator,
    stop: &AtomicBool,
) {
    let mut lidar: Option<ReadOnlySerial> = None;
    let mut uart: Option<UartPort> = None;
    let mut last_lidar_retry = Instant::now() - Duration::from_secs(10);
    let mut last_uart_retry = Instant::now() - Duration::from_secs(10);
    let mut last_oled_host_sample = Instant::now() - OLED_HOST_CACHE_INTERVAL;
    let mut lidar_standby_marked = false;
    let mut framer = RevolutionFramer::default();
    let mut uart_buf = Vec::with_capacity(1024);
    let mut uart_synced = false;
    let mut scratch = [0u8; 4096];
    let mut seq = 0u64;
    let poll_ms: libc::c_int = if enable_motion { 10 } else { 50 };

    while !stop.load(Ordering::Relaxed) {
        // Pause USB LiDAR cleanly during low-power standby while keeping GPIO UART alive.
        if standby.is_standby() {
            if lidar.is_some() {
                lidar = None;
                framer = RevolutionFramer::default();
                log::info(
                    "serial",
                    &format!("paused lidar {lidar_dev} for low-power standby"),
                );
            }
            if !lidar_standby_marked {
                lidar_standby_marked = true;
                if let Ok(mut guard) = hub.lock() {
                    guard.devices.record_lidar_standby();
                }
            }
            standby.set_lidar_paused(true);
        } else {
            if lidar_standby_marked {
                lidar_standby_marked = false;
                standby.set_lidar_paused(false);
                last_lidar_retry = Instant::now() - Duration::from_secs(10);
            }
            let retry_interval = if standby.in_wake_grace() {
                Duration::from_millis(500)
            } else {
                Duration::from_secs(2)
            };
            // LiDAR is always opened strictly O_RDONLY.
            if lidar.is_none()
                && !lidar_dev.is_empty()
                && last_lidar_retry.elapsed() >= retry_interval
            {
                last_lidar_retry = Instant::now();
                match ReadOnlySerial::open(lidar_dev, libc::B230400) {
                    Ok(dev) => {
                        log::info(
                            "serial",
                            &format!("opened lidar {lidar_dev} @ 230400 (O_RDONLY)"),
                        );
                        if let Ok(mut guard) = hub.lock() {
                            guard.devices.record_lidar_open();
                        }
                        lidar = Some(dev);
                        framer = RevolutionFramer::default();
                    }
                    Err(err) => {
                        if !standby.in_wake_grace()
                            && let Ok(mut guard) = hub.lock()
                        {
                            guard.devices.record_lidar_error(err.to_string(), false);
                        }
                    }
                }
            }
        }
        // UART is O_RDONLY by default, and O_RDWR only when --enable-motion is explicitly set.
        if uart.is_none()
            && let Some(path) = uart_dev
            && last_uart_retry.elapsed() >= Duration::from_secs(2)
        {
            last_uart_retry = Instant::now();
            match UartPort::open(path, enable_motion) {
                Ok(port) => {
                    let mode_tag = if enable_motion { "O_RDWR" } else { "O_RDONLY" };
                    log::info(
                        "serial",
                        &format!("opened uart {path} @ 115200 ({mode_tag})"),
                    );
                    if let Ok(mut guard) = hub.lock() {
                        guard.devices.record_uart_open();
                        guard.reset_standby_physical_wake();
                    }
                    if enable_motion {
                        let mut init_ok = true;
                        for cmd in ESP32_INIT_COMMANDS {
                            if let Err(err) = port.write_line(cmd) {
                                log::warn("motion", &format!("ESP32 init write failed: {err}"));
                                init_ok = false;
                                break;
                            }
                            thread::sleep(Duration::from_millis(15));
                        }
                        if init_ok {
                            log::info(
                                "motion",
                                "initialized ESP32 (module=0 watchdog=300ms pid=360/1600)",
                            );
                            if let Ok(mut guard) = hub.lock() {
                                guard.invalidate_oled_hardware_state();
                            }
                        }
                    }
                    uart = Some(port);
                    uart_buf.clear();
                    uart_synced = false;
                }
                Err(err) => {
                    if let Ok(mut guard) = hub.lock() {
                        guard.devices.record_uart_error(err.to_string(), false);
                    }
                }
            }
        }

        drain_uart_queue(&mut uart, uart_rx, hub, started_at);

        let mut pfds = [
            libc::pollfd {
                fd: lidar.as_ref().map_or(-1, |d| d.fd),
                events: libc::POLLIN,
                revents: 0,
            },
            libc::pollfd {
                fd: uart.as_ref().map_or(-1, UartPort::fd),
                events: libc::POLLIN,
                revents: 0,
            },
            libc::pollfd {
                fd: uart_wake_rx.map_or(-1, UartWakeRx::fd),
                events: libc::POLLIN,
                revents: 0,
            },
        ];
        if pfds[0].fd < 0 && pfds[1].fd < 0 {
            thread::sleep(Duration::from_millis(50));
            if enable_motion && let Ok(mut guard) = hub.lock() {
                guard.tick_motion();
            }
            continue;
        }
        // SAFETY: polling valid open FDs (or -1) with bounded timeout.
        let rc = unsafe { libc::poll(pfds.as_mut_ptr(), pfds.len() as libc::nfds_t, poll_ms) };

        if rc > 0 && (pfds[2].revents & libc::POLLIN) != 0 {
            if let Some(wake) = uart_wake_rx {
                wake.drain();
            }
            if enable_motion {
                drain_uart_queue(&mut uart, uart_rx, hub, started_at);
            }
        }

        let mut ran_scan = false;
        if rc > 0 {
            // Drain UART BEFORE LiDAR scan matching so ESP32 telemetry is stamped and delivered
            // immediately without waiting behind scan-to-map localization.
            if pfds[1].revents != 0 {
                let mut drop_uart =
                    (pfds[1].revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL)) != 0;
                if (pfds[1].revents & libc::POLLIN) != 0
                    && drain_uart_rx(
                        &uart,
                        &mut scratch,
                        &mut uart_buf,
                        &mut uart_synced,
                        started_at,
                        hub,
                    )
                {
                    drop_uart = true;
                }
                if drop_uart {
                    log::warn(
                        "serial",
                        &format!(
                            "uart {} disconnected, will retry",
                            uart_dev.unwrap_or("unknown")
                        ),
                    );
                    if let Ok(mut guard) = hub.lock() {
                        guard
                            .devices
                            .record_uart_error("disconnected".to_owned(), true);
                        guard.reset_standby_physical_wake();
                    }
                    uart = None;
                }
            }

            if pfds[0].revents != 0 {
                let mut drop_lidar =
                    (pfds[0].revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL)) != 0;
                if let Some(dev) = &lidar
                    && (pfds[0].revents & libc::POLLIN) != 0
                {
                    match dev.read_chunk(&mut scratch) {
                        Ok(n) if n > 0 => {
                            let scan_mono_ms = started_at.elapsed().as_millis() as u64;
                            for rev in framer.push_bytes(&scratch[..n]) {
                                seq += 1;
                                ran_scan = true;
                                if let Ok(mut guard) = hub.lock() {
                                    guard.observe_scan_raw(
                                        seq,
                                        scan_mono_ms,
                                        framer.crc_errors,
                                        &rev,
                                    );
                                }
                            }
                        }
                        Ok(_) => {}
                        Err(_) => drop_lidar = true,
                    }
                }
                if drop_lidar {
                    lidar = None;
                    if standby.is_standby() {
                        if !lidar_standby_marked {
                            lidar_standby_marked = true;
                            if let Ok(mut guard) = hub.lock() {
                                guard.devices.record_lidar_standby();
                            }
                        }
                        standby.set_lidar_paused(true);
                    } else {
                        log::warn(
                            "serial",
                            &format!("lidar {lidar_dev} disconnected, will retry"),
                        );
                        if let Ok(mut guard) = hub.lock() {
                            guard
                                .devices
                                .record_lidar_error("disconnected".to_owned(), true);
                        }
                    }
                }
            }
        }

        // If LiDAR localization ran on this iteration, do a quick non-blocking UART drain with a
        // fresh timestamp BEFORE `tick_motion()` so packets that arrived during scan matching are
        // visible before checking `MAX_TELEMETRY_AGE_MS`.
        if ran_scan
            && drain_uart_rx(
                &uart,
                &mut scratch,
                &mut uart_buf,
                &mut uart_synced,
                started_at,
                hub,
            )
        {
            log::warn(
                "serial",
                &format!(
                    "uart {} disconnected, will retry",
                    uart_dev.unwrap_or("unknown")
                ),
            );
            if let Ok(mut guard) = hub.lock() {
                guard
                    .devices
                    .record_uart_error("disconnected".to_owned(), true);
                guard.invalidate_oled_hardware_state();
                guard.reset_standby_physical_wake();
            }
            uart = None;
        }

        let pending_wake = hub
            .lock()
            .ok()
            .and_then(|mut guard| guard.take_pending_physical_wake());
        if let Some((wake_epoch, trigger)) = pending_wake {
            wake_from_standby_if_epoch(standby, hub, wake_epoch, trigger);
        }

        if enable_motion && last_oled_host_sample.elapsed() >= OLED_HOST_CACHE_INTERVAL {
            last_oled_host_sample = Instant::now();
            let host_tracker = hub.lock().ok().map(|g| Arc::clone(&g.host));
            if let Some(tracker) = host_tracker
                && let Ok(mut h) = tracker.lock()
            {
                let snap = h.sample_fast();
                drop(h);
                if let Ok(mut guard) = hub.lock() {
                    guard.update_cached_oled_host(snap);
                }
            }
        }

        if let Ok(mut guard) = hub.lock() {
            guard.poll_platform_safety_with_hub(Some(hub));
            if enable_motion {
                guard.tick_motion();
                guard.maybe_refresh_oled();
            }
        }
        if enable_motion {
            drain_uart_queue(&mut uart, uart_rx, hub, started_at);
        }
    }

    // Fail-safe shutdown: stop wheels cleanly and restore stock watchdog.
    if enable_motion && let Some(port) = &uart {
        let _ = port.write_line(ESP32_ZERO_CMD);
        thread::sleep(Duration::from_millis(15));
        let _ = port.write_line(ESP32_ZERO_CMD);
        let _ = port.write_line(ESP32_RESTORE_WATCHDOG_CMD);
    }
}

fn serve_teleop_udp(
    socket: UdpSocket,
    hub: Arc<Mutex<HubState>>,
    standby: Arc<StandbyCoordinator>,
    stop: Arc<AtomicBool>,
) -> io::Result<()> {
    socket.set_read_timeout(Some(Duration::from_millis(20)))?;
    let mut buf = [0u8; MAX_TELEOP_PACKET_BYTES];
    let mut last_seq_state: Option<(std::net::SocketAddr, u32, u64)> = None;

    while !stop.load(Ordering::Relaxed) {
        let (n, peer) = match socket.recv_from(&mut buf) {
            Ok(pair) => pair,
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock
                        | io::ErrorKind::TimedOut
                        | io::ErrorKind::Interrupted
                ) =>
            {
                continue;
            }
            Err(_) => continue,
        };
        let Ok(pkt) = serde_json::from_slice::<TeleopPacket>(&buf[..n]) else {
            let bad = TeleopReply {
                seq: 0,
                ok: false,
                code: 400,
                applied_v_mps: 0.0,
                applied_omega_rps: 0.0,
                reflex_scale: 1.0,
                forward_clearance_m: None,
                reflex_veto: false,
                reflex_blocker: None,
                mode: "unknown".to_owned(),
                waking: false,
                error: Some("invalid teleop JSON packet".to_owned()),
            };
            if let Ok(wire) = serde_json::to_vec(&bad) {
                let _ = socket.send_to(&wire, peer);
            }
            continue;
        };

        // Drop stale/reordered UDP packets within the same client session (except Stop/Ping).
        let is_safety_or_ping = matches!(pkt.op, TeleopOp::Stop | TeleopOp::Ping);
        if !is_safety_or_ping
            && let Some((prev_peer, prev_sess, prev_seq)) = last_seq_state
            && peer == prev_peer
            && pkt.session_id == prev_sess
            && pkt.seq <= prev_seq
        {
            continue;
        }
        if !matches!(pkt.op, TeleopOp::Ping) {
            last_seq_state = Some((peer, pkt.session_id, pkt.seq));
        }

        let reply = handle_teleop_packet(&pkt, &hub, &standby);
        if let Ok(wire) = serde_json::to_vec(&reply) {
            let _ = socket.send_to(&wire, peer);
        }
    }
    Ok(())
}

fn handle_teleop_packet(
    pkt: &TeleopPacket,
    hub: &Arc<Mutex<HubState>>,
    standby: &Arc<StandbyCoordinator>,
) -> TeleopReply {
    let make_snapshot_reply =
        |g: &HubState, ok: bool, code: u16, waking: bool, err: Option<String>| {
            let now_ms = g.mono_ms();
            let st = g.motion.status(now_ms);
            let (applied_v, applied_w, reflex_scale) = g.motion.drive_feedback();
            let reflex_veto = st.lidar.is_some_and(|l| l.reflex_veto) || reflex_scale <= 0.0;
            let reflex_blocker = g.motion.reflex_blocker().map(str::to_owned).or_else(|| {
                if st.lidar.is_some_and(|l| !l.forward_coverage_ok) {
                    Some("blind".to_owned())
                } else if st.lidar.is_some_and(|l| l.reflex_veto) {
                    Some("lidar".to_owned())
                } else {
                    None
                }
            });
            let mode = if standby.is_standby() {
                "standby".to_owned()
            } else {
                st.mode.to_owned()
            };
            TeleopReply {
                seq: pkt.seq,
                ok,
                code,
                applied_v_mps: applied_v,
                applied_omega_rps: applied_w,
                reflex_scale,
                forward_clearance_m: g.motion.effective_forward_clearance_m(),
                reflex_veto,
                reflex_blocker,
                mode,
                waking,
                error: err,
            }
        };

    match pkt.op {
        TeleopOp::Ping => match hub.lock() {
            Ok(mut g) => {
                g.motion.refresh_idle_reflex_feedback();
                make_snapshot_reply(&g, true, 200, false, None)
            }
            Err(_) => TeleopReply {
                seq: pkt.seq,
                ok: false,
                code: 500,
                applied_v_mps: 0.0,
                applied_omega_rps: 0.0,
                reflex_scale: 1.0,
                forward_clearance_m: None,
                reflex_veto: false,
                reflex_blocker: None,
                mode: "error".to_owned(),
                waking: false,
                error: Some("hub lock poisoned".to_owned()),
            },
        },
        TeleopOp::Stop => match hub.lock() {
            Ok(mut g) => {
                g.pending_replan = None;
                let req_us = g.mono_us();
                let now_ms = req_us / 1_000;
                g.finish_roam(now_ms, "operator_stop", None);
                let out = g.motion.operator_stop_at_us(now_ms, req_us);
                g.apply_motion_outputs(now_ms, out);
                // B3: UDP TeleopOp::Stop is an unconditional wheel-zeroing command (exempt from
                // sequence rejection) and must NEVER clear a human-acknowledged lift latch.
                make_snapshot_reply(&g, true, 200, false, None)
            }
            Err(_) => TeleopReply {
                seq: pkt.seq,
                ok: false,
                code: 500,
                applied_v_mps: 0.0,
                applied_omega_rps: 0.0,
                reflex_scale: 1.0,
                forward_clearance_m: None,
                reflex_veto: false,
                reflex_blocker: None,
                mode: "error".to_owned(),
                waking: false,
                error: Some("hub lock poisoned".to_owned()),
            },
        },
        TeleopOp::Drive {
            v_mps,
            omega_rps,
            lease_ms,
            allow_reverse,
            soft_wall,
        } => {
            let motion_enabled = hub.lock().is_ok_and(|g| g.motion.is_enabled());
            if motion_enabled && wake_from_standby_if_needed(standby, hub, "teleop_drive") {
                return TeleopReply {
                    seq: pkt.seq,
                    ok: false,
                    code: 503,
                    applied_v_mps: 0.0,
                    applied_omega_rps: 0.0,
                    reflex_scale: 0.0,
                    forward_clearance_m: None,
                    reflex_veto: false,
                    reflex_blocker: None,
                    mode: "standby".to_owned(),
                    waking: true,
                    error: Some("rover waking from low-power standby; retry in ~3s".to_owned()),
                };
            }
            match hub.lock() {
                Ok(mut g) => {
                    g.refresh_tether_gpio(true);
                    let now_ms = g.mono_ms();
                    if g.motion.is_enabled()
                        && let Some(err) = g.motion_block_reason_at(now_ms)
                    {
                        return make_snapshot_reply(&g, false, 409, false, Some(err));
                    }
                    let dreq = DriveRequest {
                        v_mps,
                        omega_rps,
                        lease_ms,
                        allow_reverse,
                    };
                    match g.motion.set_drive_with_soft_wall(now_ms, dreq, soft_wall) {
                        Ok(out) => {
                            g.pending_replan = None;
                            g.finish_roam(now_ms, "preempted_by_teleop", None);
                            g.apply_motion_outputs(now_ms, out);
                            make_snapshot_reply(&g, true, 200, false, None)
                        }
                        Err((code, msg)) => make_snapshot_reply(&g, false, code, false, Some(msg)),
                    }
                }
                Err(_) => TeleopReply {
                    seq: pkt.seq,
                    ok: false,
                    code: 500,
                    applied_v_mps: 0.0,
                    applied_omega_rps: 0.0,
                    reflex_scale: 1.0,
                    forward_clearance_m: None,
                    reflex_veto: false,
                    reflex_blocker: None,
                    mode: "error".to_owned(),
                    waking: false,
                    error: Some("hub lock poisoned".to_owned()),
                },
            }
        }
        TeleopOp::Gimbal {
            pan_deg,
            tilt_deg,
            center,
        } => {
            let gimbal_enabled = hub.lock().is_ok_and(|g| {
                g.motion.is_enabled() && g.motion.camera_mount == CameraMount::PanTilt
            });
            if gimbal_enabled && wake_from_standby_if_needed(standby, hub, "teleop_gimbal") {
                return TeleopReply {
                    seq: pkt.seq,
                    ok: false,
                    code: 503,
                    applied_v_mps: 0.0,
                    applied_omega_rps: 0.0,
                    reflex_scale: 0.0,
                    forward_clearance_m: None,
                    reflex_veto: false,
                    reflex_blocker: None,
                    mode: "standby".to_owned(),
                    waking: true,
                    error: Some("rover waking from low-power standby; retry in ~3s".to_owned()),
                };
            }
            match hub.lock() {
                Ok(mut g) => {
                    let greq = if center {
                        GimbalRequest {
                            pan_deg: 0.0,
                            tilt_deg: 0.0,
                            speed: default_http_gimbal_speed(),
                            acc: default_http_gimbal_acc(),
                        }
                    } else {
                        GimbalRequest {
                            pan_deg,
                            tilt_deg,
                            speed: default_http_gimbal_speed(),
                            acc: default_http_gimbal_acc(),
                        }
                    };
                    match g.motion.set_gimbal(greq) {
                        Ok((_, cmd, estimated_settle_ms)) => {
                            let now_ms = g.mono_ms();
                            g.gimbal_quiet_after_ms = g.gimbal_quiet_after_ms.max(
                                now_ms
                                    .saturating_add(estimated_settle_ms)
                                    .saturating_add(250),
                            );
                            g.queue_uart_line(cmd);
                            make_snapshot_reply(&g, true, 200, false, None)
                        }
                        Err((code, msg)) => make_snapshot_reply(&g, false, code, false, Some(msg)),
                    }
                }
                Err(_) => TeleopReply {
                    seq: pkt.seq,
                    ok: false,
                    code: 500,
                    applied_v_mps: 0.0,
                    applied_omega_rps: 0.0,
                    reflex_scale: 1.0,
                    forward_clearance_m: None,
                    reflex_veto: false,
                    reflex_blocker: None,
                    mode: "error".to_owned(),
                    waking: false,
                    error: Some("hub lock poisoned".to_owned()),
                },
            }
        }
    }
}

fn serve_http(
    listener: TcpListener,
    hub: Arc<Mutex<HubState>>,
    camera: Arc<CameraStream>,
    standby: Arc<StandbyCoordinator>,
    stop: Arc<AtomicBool>,
) -> io::Result<()> {
    listener.set_nonblocking(true)?;
    while !stop.load(Ordering::Relaxed) {
        match listener.accept() {
            Ok((stream, _peer)) => {
                let hub_h = Arc::clone(&hub);
                let cam_h = Arc::clone(&camera);
                let standby_h = Arc::clone(&standby);
                let stop_h = Arc::clone(&stop);
                thread::spawn(move || {
                    handle_http_conn(stream, &hub_h, &cam_h, &standby_h, &stop_h)
                });
            }
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                thread::sleep(Duration::from_millis(20));
            }
            Err(e) => return Err(e),
        }
    }
    Ok(())
}

#[derive(Deserialize)]
struct StepHttpBody {
    #[serde(rename = "move")]
    move_spec: String,
    #[serde(default)]
    speed_mps: Option<f64>,
}

fn parse_step_http_body(req: &StepHttpBody) -> Result<StepMove, String> {
    let mv = StepMove::parse_spec(&req.move_spec)?;
    let Some(speed) = req.speed_mps else {
        return Ok(mv);
    };
    match mv {
        StepMove::Forward {
            distance_m,
            speed_mps: None,
        } => StepMove::forward(distance_m, Some(speed)),
        StepMove::Reverse {
            distance_m,
            speed_mps: None,
        } => StepMove::reverse(distance_m, Some(speed)),
        StepMove::Forward {
            speed_mps: Some(_), ..
        }
        | StepMove::Reverse {
            speed_mps: Some(_), ..
        } => Err("specify speed via either @SPEED in move or speed_mps, not both".to_owned()),
        _ => Err("speed_mps is only supported on forward or reverse steps".to_owned()),
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct WaypointHttpBody {
    dx_m: f64,
    dy_m: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct WorldWaypointHttpBody {
    x_m: f64,
    y_m: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct PathHttpBody {
    #[serde(default)]
    waypoints: Vec<WaypointHttpBody>,
    #[serde(default)]
    world_waypoints: Vec<WorldWaypointHttpBody>,
    #[serde(default)]
    final_heading_deg: Option<f64>,
    #[serde(default)]
    mode: PathQueueMode,
    #[serde(default)]
    frame: Option<PathWaypointFrame>,
    #[serde(default)]
    lease_ms: Option<u64>,
    #[serde(default)]
    expected_step_id: Option<u64>,
}

fn default_true() -> bool {
    true
}

#[derive(Deserialize)]
struct GotoHttpBody {
    #[serde(default)]
    x_m: Option<f64>,
    #[serde(default)]
    y_m: Option<f64>,
    #[serde(default)]
    dx_m: Option<f64>,
    #[serde(default)]
    dy_m: Option<f64>,
    #[serde(default)]
    landmark: Option<String>,
    #[serde(default)]
    standoff_m: Option<f64>,
    #[serde(default = "default_true")]
    replan_on_veto: bool,
    #[serde(default)]
    dry_run: bool,
}

#[derive(Deserialize)]
struct OrbitHttpBody {
    #[serde(default)]
    landmark: Option<String>,
    #[serde(default)]
    x_m: Option<f64>,
    #[serde(default)]
    y_m: Option<f64>,
    #[serde(default)]
    radius_m: Option<f64>,
    #[serde(default = "default_true")]
    clockwise: bool,
    #[serde(default)]
    dry_run: bool,
}

#[derive(Deserialize, Default)]
#[serde(deny_unknown_fields)]
struct RoamHttpBody {
    #[serde(default)]
    mode: Option<String>,
    #[serde(default)]
    duration_s: Option<f64>,
    #[serde(default)]
    max_distance_m: Option<f64>,
    #[serde(default)]
    speed_mps: Option<f64>,
    #[serde(default)]
    max_omega_rps: Option<f64>,
    #[serde(default)]
    home_radius_m: Option<f64>,
    #[serde(default)]
    recency_horizon_s: Option<f64>,
}

pub(super) fn default_roam_config() -> RoamConfig {
    parse_roam_http_body(&RoamHttpBody::default()).expect("default RoamHttpBody is always valid")
}

fn parse_roam_http_body(req: &RoamHttpBody) -> Result<RoamConfig, String> {
    let mode = match req.mode.as_deref().map(str::trim) {
        None | Some("") | Some("cruise") | Some("Cruise") => RoamMode::Cruise,
        Some("explore") | Some("Explore") => RoamMode::Explore,
        Some(other) => {
            return Err(format!(
                "invalid roam mode '{other}' (expected 'cruise' or 'explore')"
            ));
        }
    };
    let duration_s = match req.duration_s {
        Some(v) if !v.is_finite() || v <= 0.0 => {
            return Err("duration_s must be finite and > 0".to_owned());
        }
        Some(v) => v.clamp(ROAM_MIN_DURATION_S, ROAM_MAX_DURATION_S),
        None => ROAM_DEFAULT_DURATION_S,
    };
    let max_distance_m = match req.max_distance_m {
        Some(v) if !v.is_finite() || v <= 0.0 => {
            return Err("max_distance_m must be finite and > 0".to_owned());
        }
        Some(v) => Some(v.clamp(ROAM_MIN_DISTANCE_M, ROAM_MAX_DISTANCE_M)),
        None => None,
    };
    let max_speed_mps = match req.speed_mps {
        Some(v) if !v.is_finite() || v <= 0.0 => {
            return Err("speed_mps must be finite and > 0".to_owned());
        }
        Some(v) => v.clamp(ROAM_MIN_SPEED_MPS, ROAM_MAX_SPEED_MPS),
        None => ROAM_DEFAULT_SPEED_MPS,
    };
    let max_omega_rps = match req.max_omega_rps {
        Some(v) if !v.is_finite() || v <= 0.0 => {
            return Err("max_omega_rps must be finite and > 0".to_owned());
        }
        Some(v) => v.clamp(ROAM_MIN_OMEGA_RPS, ROAM_MAX_OMEGA_RPS),
        None => ROAM_DEFAULT_OMEGA_RPS,
    };
    let home_radius_m = match req.home_radius_m {
        Some(v) if !v.is_finite() || v <= 0.0 => {
            return Err("home_radius_m must be finite and > 0".to_owned());
        }
        Some(v) => Some(v.clamp(ROAM_MIN_HOME_RADIUS_M, ROAM_MAX_HOME_RADIUS_M)),
        None => None,
    };
    let recency_horizon_s = match req.recency_horizon_s {
        Some(v) if !v.is_finite() || v <= 0.0 => {
            return Err("recency_horizon_s must be finite and > 0".to_owned());
        }
        Some(v) => v.clamp(ROAM_MIN_RECENCY_S, ROAM_MAX_RECENCY_S),
        None => ROAM_DEFAULT_RECENCY_S,
    };
    Ok(RoamConfig {
        mode,
        max_speed_mps,
        max_omega_rps,
        recency_horizon_s,
        max_duration_s: Some(duration_s),
        max_distance_m,
        home_radius_m,
    })
}

#[derive(Deserialize)]
struct DriveHttpBody {
    #[serde(default)]
    v_mps: f64,
    #[serde(default)]
    omega_rps: f64,
    #[serde(default = "default_http_lease_ms")]
    lease_ms: u64,
    #[serde(default)]
    allow_reverse: bool,
    #[serde(default)]
    soft_wall: bool,
}

fn default_http_lease_ms() -> u64 {
    DEFAULT_DRIVE_LEASE_MS
}

#[derive(Deserialize)]
struct TetherHttpBody {
    state: TetherState,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct StandbyHttpBody {
    enabled: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ShutdownHttpBody {
    confirm: bool,
    #[serde(default)]
    reason: Option<String>,
}

#[derive(Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct OledHttpBody {
    lines: Option<Vec<String>>,
    text: Option<String>,
    mood: Option<String>,
    bitmap_b64: Option<String>,
    bitmap_rle_b64: Option<String>,
    frames_b64: Option<Vec<String>>,
    frames_rle_b64: Option<Vec<String>>,
    frame_ms: Option<u64>,
    fps: Option<f64>,
    frame_delays_ms: Option<Vec<u64>>,
    #[serde(rename = "loop")]
    loop_anim: Option<bool>,
    show_header: Option<bool>,
    ttl_s: Option<f64>,
    clear: Option<bool>,
    source: Option<String>,
}

fn build_oled_animation(
    frames: Vec<[u8; OLED_BYTES]>,
    frame_ms: Option<u64>,
    fps: Option<f64>,
    frame_delays_ms: Option<&[u64]>,
    loop_anim: bool,
    now: Instant,
) -> Result<OledAnimation, String> {
    let durations_ms = if let Some(delays) = frame_delays_ms {
        if delays.len() != frames.len() {
            return Err(format!(
                "frame_delays_ms length ({}) must match frame count ({})",
                delays.len(),
                frames.len()
            ));
        }
        let mut out = Vec::with_capacity(delays.len());
        for (idx, &ms) in delays.iter().enumerate() {
            if !(OLED_ANIM_MIN_FRAME_MS..=OLED_ANIM_MAX_FRAME_MS).contains(&ms) {
                return Err(format!(
                    "frame_delays_ms[{idx}] ({ms}) must be within {OLED_ANIM_MIN_FRAME_MS}..={OLED_ANIM_MAX_FRAME_MS} ms"
                ));
            }
            out.push(ms);
        }
        out
    } else if let Some(rate) = fps {
        if !rate.is_finite() || !(0.5..=10.0).contains(&rate) {
            return Err("fps must be between 0.5 and 10.0".to_owned());
        }
        let ms = (1000.0 / rate).round() as u64;
        vec![ms.clamp(OLED_ANIM_MIN_FRAME_MS, OLED_ANIM_MAX_FRAME_MS); frames.len()]
    } else {
        let ms = frame_ms.unwrap_or(OLED_ANIM_DEFAULT_FRAME_MS);
        if !(OLED_ANIM_MIN_FRAME_MS..=OLED_ANIM_MAX_FRAME_MS).contains(&ms) {
            return Err(format!(
                "frame_ms ({ms}) must be within {OLED_ANIM_MIN_FRAME_MS}..={OLED_ANIM_MAX_FRAME_MS} ms"
            ));
        }
        vec![ms; frames.len()]
    };
    Ok(OledAnimation {
        frames,
        durations_ms,
        loop_anim,
        frame_idx: 0,
        frame_started_at: now,
    })
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct LedHttpBody {
    io4: Option<u8>,
    io5: Option<u8>,
}

#[derive(Deserialize)]
struct GimbalHttpBody {
    #[serde(default)]
    center: bool,
    #[serde(default)]
    pan_deg: f64,
    #[serde(default)]
    tilt_deg: f64,
    #[serde(default = "default_http_gimbal_speed")]
    speed: u16,
    #[serde(default = "default_http_gimbal_acc")]
    acc: u16,
}

fn default_http_gimbal_speed() -> u16 {
    300
}

fn default_http_gimbal_acc() -> u16 {
    20
}

fn http_status_text(code: u16) -> &'static str {
    match code {
        200 => "200 OK",
        202 => "202 Accepted",
        400 => "400 Bad Request",
        403 => "403 Forbidden",
        404 => "404 Not Found",
        409 => "409 Conflict",
        413 => "413 Payload Too Large",
        503 => "503 Service Unavailable",
        _ => "500 Internal Server Error",
    }
}

fn read_http_request(stream: &mut TcpStream) -> Option<(String, String, String, Vec<u8>)> {
    let mut buf = Vec::with_capacity(1024);
    let mut chunk = [0u8; 1024];
    let header_end = loop {
        if let Some(pos) = buf.windows(4).position(|w| w == b"\r\n\r\n") {
            break pos + 4;
        }
        if buf.len() >= MAX_HTTP_HEADER_BYTES {
            return None;
        }
        match stream.read(&mut chunk) {
            Ok(0) => return None,
            Ok(n) => buf.extend_from_slice(&chunk[..n]),
            Err(_) => return None,
        }
    };
    let head = String::from_utf8_lossy(&buf[..header_end]);
    let mut lines = head.lines();
    let req_line = lines.next()?;
    let mut parts = req_line.split_whitespace();
    let method = parts.next()?.to_owned();
    let raw_path = parts.next().unwrap_or("/");
    let (path_s, query_s) = raw_path.split_once('?').unwrap_or((raw_path, ""));
    let path = path_s.to_owned();
    let query = query_s.to_owned();

    let mut content_len = 0usize;
    for line in lines {
        if let Some((k, v)) = line.split_once(':')
            && k.trim().eq_ignore_ascii_case("content-length")
            && let Ok(parsed) = v.trim().parse::<usize>()
        {
            content_len = parsed;
        }
    }
    if content_len > MAX_HTTP_BODY_BYTES {
        return None;
    }

    let mut body = buf[header_end..].to_vec();
    while body.len() < content_len {
        let need = (content_len - body.len()).min(chunk.len());
        match stream.read(&mut chunk[..need]) {
            Ok(0) => break,
            Ok(n) => body.extend_from_slice(&chunk[..n]),
            Err(_) => break,
        }
    }
    body.truncate(content_len);
    Some((method, path, query, body))
}

fn query_param<'a>(query: &'a str, key: &str) -> Option<&'a str> {
    for pair in query.split('&') {
        if let Some((k, v)) = pair.split_once('=')
            && k == key
        {
            return Some(v);
        }
    }
    None
}

fn start_step_http(hub: &Arc<Mutex<HubState>>, mv: StepMove) -> (u16, Vec<u8>) {
    start_step_http_with_lease(hub, mv, None)
}

fn start_step_http_with_lease(
    hub: &Arc<Mutex<HubState>>,
    mv: StepMove,
    lease_ms: Option<u64>,
) -> (u16, Vec<u8>) {
    match hub.lock() {
        Ok(mut g) => {
            g.refresh_tether_gpio(true);
            let now_ms = g.mono_ms();
            g.enforce_tether_motion_veto(now_ms);
            let p = g.power.snapshot();
            if g.motion.status(now_ms).motion_enabled
                && let Some(err) = g.motion_block_reason_at(now_ms)
            {
                (
                    409u16,
                    json!({
                        "error": err,
                        "tether_state": p.tether_state,
                        "charging_estimate": p.state,
                    })
                    .to_string()
                    .into_bytes(),
                )
            } else if g.active_roam.is_some() {
                (
                    409u16,
                    json!({"error": "roam is active; call POST /stop first"})
                        .to_string()
                        .into_bytes(),
                )
            } else {
                let spec = mv.spec_string();
                match g.motion.start_step_with_lease(now_ms, mv, lease_ms) {
                    Ok((step_id, out)) => {
                        g.record_step_start_pose(step_id);
                        g.pending_replan = None;
                        g.apply_motion_outputs(now_ms, out);
                        let status = g.motion.status(now_ms);
                        log::info("motion", &format!("step #{step_id} started: {spec}"));
                        (
                            202u16,
                            serde_json::to_vec(&json!({
                                "ok": true,
                                "step_id": step_id,
                                "move": spec,
                                "status": status,
                            }))
                            .unwrap_or_default(),
                        )
                    }
                    Err((code, msg)) => (code, json!({"error": msg}).to_string().into_bytes()),
                }
            }
        }
        Err(_) => (500, br#"{"error":"hub lock poisoned"}"#.to_vec()),
    }
}

fn handle_http_path(hub: &Arc<Mutex<HubState>>, req: PathHttpBody) -> (u16, Vec<u8>) {
    if !req.waypoints.is_empty() && !req.world_waypoints.is_empty() {
        return (
            400u16,
            json!({"error": "provide either waypoints or world_waypoints, not both"})
                .to_string()
                .into_bytes(),
        );
    }

    let (raw_pts, frame) = if !req.world_waypoints.is_empty() {
        if let Some(explicit) = req.frame
            && explicit != PathWaypointFrame::World
        {
            return (
                400u16,
                json!({"error": "world_waypoints requires frame=world"})
                    .to_string()
                    .into_bytes(),
            );
        }
        let pts = req
            .world_waypoints
            .into_iter()
            .map(|w| (w.x_m, w.y_m))
            .collect::<Vec<_>>();
        (pts, PathWaypointFrame::World)
    } else {
        let pts = req
            .waypoints
            .into_iter()
            .map(|w| (w.dx_m, w.dy_m))
            .collect::<Vec<_>>();
        let default_frame = match req.mode {
            PathQueueMode::Append => PathWaypointFrame::Tail,
            _ => PathWaypointFrame::Rover,
        };
        (pts, req.frame.unwrap_or(default_frame))
    };

    if matches!(req.mode, PathQueueMode::Replace) {
        if req.expected_step_id.is_some() {
            return (
                400u16,
                json!({"error": "expected_step_id is only valid for append, splice, or renew mode"})
                    .to_string()
                    .into_bytes(),
            );
        }
        if frame == PathWaypointFrame::Tail {
            return (
                400u16,
                json!({"error": "tail frame requires mode=append on an active path"})
                    .to_string()
                    .into_bytes(),
            );
        }
        if frame == PathWaypointFrame::World {
            return match hub.lock() {
                Ok(mut g) => {
                    if !g.motion.is_enabled() {
                        return (
                            403u16,
                            json!({"error": "motion disabled (start moused with --enable-motion)"})
                                .to_string()
                                .into_bytes(),
                        );
                    }
                    let mut local_pts = Vec::with_capacity(raw_pts.len());
                    for (wx, wy) in raw_pts {
                        if !wx.is_finite() || !wy.is_finite() {
                            return (
                                400u16,
                                json!({"error": "world_waypoints must be finite"})
                                    .to_string()
                                    .into_bytes(),
                            );
                        }
                        let Some(lp) = g.world.world_to_local(wx, wy) else {
                            return (
                                409u16,
                                json!({"error": "world-frame path requires a seeded SLAM map pose"})
                                    .to_string()
                                    .into_bytes(),
                            );
                        };
                        local_pts.push(lp);
                    }
                    let mv = match StepMove::explicit_path_with_heading(
                        local_pts,
                        req.final_heading_deg,
                    ) {
                        Ok(mv) => mv,
                        Err(msg) => {
                            return (400u16, json!({"error": msg}).to_string().into_bytes());
                        }
                    };
                    g.refresh_tether_gpio(true);
                    let now_ms = g.mono_ms();
                    g.enforce_tether_motion_veto(now_ms);
                    let p = g.power.snapshot();
                    if g.motion.status(now_ms).motion_enabled
                        && let Some(err) = g.motion_block_reason_at(now_ms)
                    {
                        return (
                            409u16,
                            json!({
                                "error": err,
                                "tether_state": p.tether_state,
                                "charging_estimate": p.state,
                            })
                            .to_string()
                            .into_bytes(),
                        );
                    }
                    if g.active_roam.is_some() {
                        return (
                            409u16,
                            json!({"error": "roam is active; call POST /stop first"})
                                .to_string()
                                .into_bytes(),
                        );
                    }
                    let spec = mv.spec_string();
                    match g.motion.start_step_with_lease(now_ms, mv, req.lease_ms) {
                        Ok((step_id, out)) => {
                            g.record_step_start_pose(step_id);
                            g.pending_replan = None;
                            g.apply_motion_outputs(now_ms, out);
                            let status = g.motion.status(now_ms);
                            log::info("motion", &format!("step #{step_id} started: {spec}"));
                            (
                                202u16,
                                serde_json::to_vec(&json!({
                                    "ok": true,
                                    "step_id": step_id,
                                    "move": spec,
                                    "status": status,
                                }))
                                .unwrap_or_default(),
                            )
                        }
                        Err((code, msg)) => (code, json!({"error": msg}).to_string().into_bytes()),
                    }
                }
                Err(_) => (500, br#"{"error":"hub lock poisoned"}"#.to_vec()),
            };
        }
        return match StepMove::explicit_path_with_heading(raw_pts, req.final_heading_deg) {
            Err(msg) => (400u16, json!({"error": msg}).to_string().into_bytes()),
            Ok(mv) => start_step_http_with_lease(hub, mv, req.lease_ms),
        };
    }

    // In-flight `append`, `splice`, or `renew` on an active rolling `Path`.
    match hub.lock() {
        Ok(mut g) => {
            g.refresh_tether_gpio(true);
            let now_ms = g.mono_ms();
            g.enforce_tether_motion_veto(now_ms);
            let p = g.power.snapshot();
            if g.motion.status(now_ms).motion_enabled
                && let Some(err) = g.motion_block_reason_at(now_ms)
            {
                return (
                    409u16,
                    json!({
                        "error": err,
                        "tether_state": p.tether_state,
                        "charging_estimate": p.state,
                    })
                    .to_string()
                    .into_bytes(),
                );
            }
            let (res, out) = g.motion.apply_path_edit(
                now_ms,
                PathQueueEdit {
                    mode: req.mode,
                    frame,
                    raw_waypoints: &raw_pts,
                    final_heading_deg: req.final_heading_deg,
                    lease_ms: req.lease_ms,
                    expected_step_id: req.expected_step_id,
                },
            );
            g.apply_motion_outputs(now_ms, out);
            match res {
                Ok(update) => {
                    g.pending_replan = None;
                    let status = g.motion.status(now_ms);
                    log::info(
                        "motion",
                        &format!(
                            "path #{} {} -> rem={}wp ({:.2}m) splices={} lease={:?}ms",
                            update.step_id,
                            update.mode.as_str(),
                            update.waypoints_remaining,
                            update.remaining_m,
                            update.splices,
                            update.lease_remaining_ms,
                        ),
                    );
                    (
                        200u16,
                        serde_json::to_vec(&json!({
                            "ok": true,
                            "mode": update.mode,
                            "step_id": update.step_id,
                            "move": update.move_spec,
                            "queue": update,
                            "status": status,
                        }))
                        .unwrap_or_default(),
                    )
                }
                Err((code, msg)) => (code, json!({"error": msg}).to_string().into_bytes()),
            }
        }
        Err(_) => (500, br#"{"error":"hub lock poisoned"}"#.to_vec()),
    }
}

fn wake_from_standby_if_needed(
    standby: &StandbyCoordinator,
    hub: &Arc<Mutex<HubState>>,
    reason: &str,
) -> bool {
    if standby.is_standby() {
        let (woke, _) = standby.wake(reason);
        if woke && let Ok(mut g) = hub.lock() {
            g.reset_standby_physical_wake();
            g.force_refresh_oled();
        }
        true
    } else {
        standby.note_activity();
        false
    }
}

fn wake_from_standby_if_epoch(
    standby: &StandbyCoordinator,
    hub: &Arc<Mutex<HubState>>,
    expected_epoch: u64,
    trigger: PhysicalWakeTrigger,
) -> bool {
    let (woke, _) = standby.wake_if_epoch(expected_epoch, trigger.reason.as_str());
    if woke && let Ok(mut g) = hub.lock() {
        g.reset_standby_physical_wake();
        if trigger.reason == PhysicalWakeReason::PickupTilt {
            g.pickup_wake_hold.arm(trigger.parked_gravity_unit);
        }
        g.force_refresh_oled();
    }
    woke
}

fn write_waking_503(stream: &mut TcpStream, standby: &StandbyCoordinator, head_only: bool) {
    let snap = standby.snapshot(false);
    let body = serde_json::to_vec(&json!({
        "error": "rover waking from low-power standby; retry in ~3s",
        "waking": true,
        "standby": snap,
    }))
    .unwrap_or_default();
    let _ = write_http(
        stream,
        http_status_text(503),
        "application/json",
        &body,
        head_only,
    );
}

fn handle_http_conn(
    mut stream: TcpStream,
    hub: &Arc<Mutex<HubState>>,
    camera: &CameraStream,
    standby: &Arc<StandbyCoordinator>,
    stop: &Arc<AtomicBool>,
) {
    let _ = stream.set_read_timeout(Some(Duration::from_secs(2)));
    let _ = stream.set_write_timeout(Some(Duration::from_secs(4)));
    let Some((method, path, query, req_body)) = read_http_request(&mut stream) else {
        return;
    };

    if method == "POST" {
        if matches!(
            path.as_str(),
            "/step"
                | "/waypoint"
                | "/path"
                | "/path/queue"
                | "/goto"
                | "/orbit"
                | "/drive"
                | "/roam"
                | "/gimbal"
        ) {
            let motion_enabled = hub.lock().is_ok_and(|g| {
                g.motion.is_enabled()
                    && (path != "/gimbal" || g.motion.camera_mount == CameraMount::PanTilt)
            });
            if motion_enabled && wake_from_standby_if_needed(standby, hub, "motion_request") {
                write_waking_503(&mut stream, standby, false);
                return;
            }
        }
        match path.as_str() {
            "/standby" => {
                let parsed: Result<StandbyHttpBody, _> = serde_json::from_slice(&req_body);
                let (code, body) = match parsed {
                    Err(e) => (
                        400u16,
                        json!({"error": format!("invalid JSON: {e}")})
                            .to_string()
                            .into_bytes(),
                    ),
                    Ok(req) if req.enabled => {
                        let motion_busy = hub
                            .lock()
                            .is_ok_and(|g| !g.motion.is_idle() || g.active_roam.is_some());
                        if motion_busy {
                            (
                                409u16,
                                json!({"error": "cannot enter standby while motion is active; POST /stop first"})
                                    .to_string()
                                    .into_bytes(),
                            )
                        } else {
                            let prev_epoch = standby.settled_standby_epoch();
                            match standby.enter_standby(
                                "operator",
                                || camera.force_stop(),
                                || camera.is_active(),
                                stop,
                            ) {
                                Ok(_) => {
                                    let new_epoch = standby.settled_standby_epoch();
                                    let cam_active = camera.is_active();
                                    let busy = if let Ok(mut g) = hub.lock() {
                                        if let Some(ep) = new_epoch
                                            && Some(ep) != prev_epoch
                                        {
                                            g.on_standby_entered(ep);
                                        }
                                        g.is_busy(cam_active)
                                    } else {
                                        false
                                    };
                                    (
                                        200u16,
                                        serde_json::to_vec(&json!({
                                            "ok": true,
                                            "standby": standby.snapshot(busy),
                                        }))
                                        .unwrap_or_default(),
                                    )
                                }
                                Err(err) => {
                                    (500u16, json!({"error": err}).to_string().into_bytes())
                                }
                            }
                        }
                    }
                    Ok(_) => {
                        let (woke, _) = standby.wake("operator");
                        let cam_active = camera.is_active();
                        let busy = if let Ok(mut g) = hub.lock() {
                            if woke {
                                g.force_refresh_oled();
                            }
                            g.is_busy(cam_active)
                        } else {
                            false
                        };
                        (
                            200u16,
                            serde_json::to_vec(&json!({
                                "ok": true,
                                "woke": woke,
                                "standby": standby.snapshot(busy),
                            }))
                            .unwrap_or_default(),
                        )
                    }
                };
                let _ = write_http(
                    &mut stream,
                    http_status_text(code),
                    "application/json",
                    &body,
                    false,
                );
            }
            "/wake" => {
                let (woke, _) = standby.wake("operator");
                let cam_active = camera.is_active();
                let busy = if let Ok(mut g) = hub.lock() {
                    if woke {
                        g.force_refresh_oled();
                    }
                    g.is_busy(cam_active)
                } else {
                    false
                };
                let body = serde_json::to_vec(&json!({
                    "ok": true,
                    "woke": woke,
                    "standby": standby.snapshot(busy),
                }))
                .unwrap_or_default();
                let _ = write_http(
                    &mut stream,
                    http_status_text(200),
                    "application/json",
                    &body,
                    false,
                );
            }
            "/shutdown" => {
                const SHUTDOWN_DELAY_MS: u64 = 600;
                let parsed: Result<ShutdownHttpBody, _> = serde_json::from_slice(&req_body);
                let (code, body) = match parsed {
                    Err(e) => (
                        400u16,
                        json!({"ok": false, "error": format!("invalid JSON: {e}")})
                            .to_string()
                            .into_bytes(),
                    ),
                    Ok(req) if !req.confirm => (
                        400u16,
                        json!({
                            "ok": false,
                            "error": "confirm=true required to power down the rover"
                        })
                        .to_string()
                        .into_bytes(),
                    ),
                    Ok(req) => {
                        let clean_reason = req
                            .reason
                            .as_deref()
                            .map(|s| {
                                s.trim()
                                    .chars()
                                    .filter(|c| !c.is_control())
                                    .take(80)
                                    .collect::<String>()
                            })
                            .filter(|s| !s.is_empty())
                            .unwrap_or_else(|| "operator".to_owned());

                        enum ShutdownAction {
                            AlreadyShuttingDown,
                            NotLive,
                            Hook(SafeShutdownHook, String, PendingPowerIo),
                            LiveSpawn(PendingPowerIo),
                        }

                        // Synchronize shutdown cancellation under `standby.transition_lock`
                        // BEFORE locking `hub` so an in-flight physical wake cannot restore USB
                        // VBUS after shutdown has been accepted (no hub -> standby lock inversion).
                        standby.inhibit_physical_wake();
                        let action = if let Ok(mut g) = hub.lock() {
                            if g.operator_shutdown_initiated {
                                ShutdownAction::AlreadyShuttingDown
                            } else if g.on_safe_shutdown.is_none() && g.source != "live" {
                                ShutdownAction::NotLive
                            } else {
                                let (ev, pending_io) = g.begin_operator_shutdown(&clean_reason);
                                if let Some(hook) = g.on_safe_shutdown.clone() {
                                    ShutdownAction::Hook(hook, ev.detail, pending_io)
                                } else {
                                    ShutdownAction::LiveSpawn(pending_io)
                                }
                            }
                        } else {
                            ShutdownAction::NotLive
                        };

                        match action {
                            ShutdownAction::AlreadyShuttingDown => (
                                202u16,
                                serde_json::to_vec(&json!({
                                    "ok": true,
                                    "shutting_down": true,
                                    "already_shutting_down": true,
                                    "message": "Pi poweroff is already in progress (~10s; wait for the Pi LED to turn solid red before flipping the main switch).",
                                }))
                                .unwrap_or_default(),
                            ),
                            ShutdownAction::NotLive => {
                                if hub.lock().is_ok_and(|g| {
                                    !g.operator_shutdown_initiated
                                        && !g.critical_shutdown_initiated
                                        && !standby.is_host_poweroff_pending()
                                }) {
                                    standby.allow_physical_wake();
                                }
                                (
                                    409u16,
                                    json!({
                                        "ok": false,
                                        "error": "host shutdown is only available on live rover"
                                    })
                                    .to_string()
                                    .into_bytes(),
                                )
                            }
                            ShutdownAction::Hook(hook, detail, pending_io) => {
                                pending_io.flush();
                                camera.force_stop();
                                let poweroff_gen = standby.begin_host_poweroff();
                                match hook(&detail) {
                                    Ok(()) => (
                                        202u16,
                                        serde_json::to_vec(&json!({
                                            "ok": true,
                                            "shutting_down": true,
                                            "already_shutting_down": false,
                                            "delay_ms": SHUTDOWN_DELAY_MS,
                                            "reason": clean_reason,
                                            "message": "Stopping motors, flushing OLED notice, and powering off Pi (~10s; wait for the Pi LED to turn solid red before flipping the main switch).",
                                        }))
                                        .unwrap_or_default(),
                                    ),
                                    Err(err) => {
                                        if let Ok(mut g) = hub.lock() {
                                            g.report_operator_shutdown_failure(&err);
                                        }
                                        let _ = standby.cancel_host_poweroff(poweroff_gen);
                                        (
                                            500u16,
                                            json!({"ok": false, "error": err})
                                                .to_string()
                                                .into_bytes(),
                                        )
                                    }
                                }
                            }
                            ShutdownAction::LiveSpawn(pending_io) => {
                                pending_io.flush();
                                camera.force_stop();
                                let poweroff_gen = standby.begin_host_poweroff();
                                let weak_hub = Arc::downgrade(hub);
                                let standby_c = Arc::clone(standby);
                                thread::spawn(move || {
                                    // Allow HTTP 202, UART OLED notice, and zero-stop packets to flush.
                                    thread::sleep(Duration::from_millis(SHUTDOWN_DELAY_MS));
                                    let res = match Command::new("sudo")
                                        .args(["-n", "systemctl", "poweroff"])
                                        .status()
                                    {
                                        Ok(st) if st.success() => Ok(()),
                                        Ok(st) => Err(format!(
                                            "systemctl poweroff exited with status {st}"
                                        )),
                                        Err(err) => Err(format!(
                                            "failed to invoke systemctl poweroff: {err}"
                                        )),
                                    };
                                    if let Err(err) = res {
                                        if let Some(hub_arc) = weak_hub.upgrade() {
                                            if let Ok(mut g) = hub_arc.lock() {
                                                g.report_operator_shutdown_failure(&err);
                                            }
                                        } else {
                                            log::error("power", &err);
                                        }
                                        let _ = standby_c.cancel_host_poweroff(poweroff_gen);
                                    }
                                });
                                (
                                    202u16,
                                    serde_json::to_vec(&json!({
                                        "ok": true,
                                        "shutting_down": true,
                                        "already_shutting_down": false,
                                        "delay_ms": SHUTDOWN_DELAY_MS,
                                        "reason": clean_reason,
                                        "message": "Stopping motors, flushing OLED notice, and powering off Pi (~10s; wait for the Pi LED to turn solid red before flipping the main switch).",
                                    }))
                                    .unwrap_or_default(),
                                )
                            }
                        }
                    }
                };
                let _ = write_http(
                    &mut stream,
                    http_status_text(code),
                    "application/json",
                    &body,
                    false,
                );
            }
            "/oled" => {
                let parsed: Result<OledHttpBody, _> = serde_json::from_slice(&req_body);
                let (code, body) = match parsed {
                    Err(e) => (
                        400u16,
                        json!({"error": format!("invalid JSON: {e}")})
                            .to_string()
                            .into_bytes(),
                    ),
                    Ok(req) => match hub.lock() {
                        Ok(mut g) => {
                            let (c, v) = g.apply_oled_request(req);
                            (c, serde_json::to_vec(&v).unwrap_or_default())
                        }
                        Err(_) => (500, br#"{"error":"hub lock poisoned"}"#.to_vec()),
                    },
                };
                let _ = write_http(
                    &mut stream,
                    http_status_text(code),
                    "application/json",
                    &body,
                    false,
                );
            }
            "/console" => {
                let parsed: Result<console::ConsoleHttpBody, _> = serde_json::from_slice(&req_body);
                let (code, body) = match parsed {
                    Err(e) => (
                        400u16,
                        json!({"error": format!("invalid JSON: {e}")})
                            .to_string()
                            .into_bytes(),
                    ),
                    Ok(req) => match hub.lock() {
                        Ok(mut guard) => {
                            let g = &mut *guard;
                            let now_ms = g.mono_ms();
                            if let Some(ref mut c) = g.console {
                                let (code, v) = c.apply_http_request(req, now_ms, &g.lift);
                                (code, serde_json::to_vec(&v).unwrap_or_default())
                            } else {
                                (
                                    503u16,
                                    json!({"error": "console bridge not enabled; start moused with --console auto"})
                                        .to_string()
                                        .into_bytes(),
                                )
                            }
                        }
                        Err(_) => (500, br#"{"error":"hub lock poisoned"}"#.to_vec()),
                    },
                };
                let _ = write_http(
                    &mut stream,
                    http_status_text(code),
                    "application/json",
                    &body,
                    false,
                );
            }
            "/led" => {
                let parsed: Result<LedHttpBody, _> = serde_json::from_slice(&req_body);
                let (code, body) = match parsed {
                    Err(e) => (
                        400u16,
                        json!({"error": format!("invalid JSON: {e}")})
                            .to_string()
                            .into_bytes(),
                    ),
                    Ok(req) => match hub.lock() {
                        Ok(mut g) => {
                            let (c, v) = g.apply_led_request(req);
                            (c, serde_json::to_vec(&v).unwrap_or_default())
                        }
                        Err(_) => (500, br#"{"error":"hub lock poisoned"}"#.to_vec()),
                    },
                };
                let _ = write_http(
                    &mut stream,
                    http_status_text(code),
                    "application/json",
                    &body,
                    false,
                );
            }
            "/stop" => {
                #[derive(Default, Deserialize)]
                struct StopHttpBody {
                    #[serde(default)]
                    acknowledge_lift: bool,
                    #[serde(default)]
                    lift_event_id: Option<u64>,
                }
                let stop_req: StopHttpBody = serde_json::from_slice(&req_body).unwrap_or_default();
                let (code, body) = match hub.lock() {
                    Ok(mut g) => {
                        g.pending_replan = None;
                        let req_us = g.mono_us();
                        let now_ms = req_us / 1_000;
                        g.finish_roam(now_ms, "operator_stop", None);
                        let out = g.motion.operator_stop_at_us(now_ms, req_us);
                        g.apply_motion_outputs(now_ms, out);
                        // B3: Unconditional emergency wheel-zeroing ALWAYS executes above, while
                        // clearing a lift latch requires deliberate acknowledgement with the active lift_event_id.
                        let lift_clearance = if stop_req.acknowledge_lift {
                            if stop_req.lift_event_id.is_some() {
                                Some(g.acknowledge_lift_with_diagnostics(stop_req.lift_event_id))
                            } else {
                                Some(console::LiftAckDiagnostics {
                                    acknowledged: false,
                                    reason: "lift_event_id_required",
                                    lift_event_id: (g.lift.event_id > 0).then_some(g.lift.event_id),
                                    tof_clearance: g.tof_ground_status_for_lift_clear(now_ms),
                                })
                            }
                        } else {
                            None
                        };
                        let lift_acknowledged =
                            lift_clearance.as_ref().is_some_and(|d| d.acknowledged);
                        let status = g.motion_status_json(now_ms);
                        log::info("motion", "POST /stop -> immediate zero-stop");
                        let mut resp = json!({
                            "ok": true,
                            "stop_request_us": req_us,
                            "lift_acknowledged": lift_acknowledged,
                            "status": status,
                        });
                        if let Some(diag) = lift_clearance {
                            resp["lift_clearance"] = json!(diag);
                        }
                        (200u16, serde_json::to_vec(&resp).unwrap_or_default())
                    }
                    Err(_) => (500, br#"{"error":"hub lock poisoned"}"#.to_vec()),
                };
                let _ = write_http(
                    &mut stream,
                    http_status_text(code),
                    "application/json",
                    &body,
                    false,
                );
            }
            "/tether" => {
                let parsed: Result<TetherHttpBody, _> = serde_json::from_slice(&req_body);
                let (code, body, pending_io) = match parsed {
                    Err(e) => (
                        400u16,
                        json!({"error": format!("invalid JSON: {e}")})
                            .to_string()
                            .into_bytes(),
                        PendingPowerIo::default(),
                    ),
                    Ok(req) => match hub.lock() {
                        Ok(mut g) => {
                            g.refresh_tether_gpio(true);
                            let now_ms = g.mono_ms();
                            if let Some(ref gpio_path) = g.tether_gpio_file
                                && req.state == TetherState::Disconnected
                            {
                                let hw = read_tether_gpio(gpio_path, g.tether_gpio_active_low);
                                if hw != Some(TetherState::Disconnected) {
                                    let snap = g.power.snapshot();
                                    let reason = match hw {
                                        Some(TetherState::Connected) => {
                                            "hardware tether switch reports connected"
                                        }
                                        None => "hardware tether switch is unreadable",
                                        _ => "hardware tether switch is not disconnected",
                                    };
                                    return write_http(
                                        &mut stream,
                                        http_status_text(409),
                                        "application/json",
                                        &json!({
                                            "error": format!("cannot override tether switch: {reason}"),
                                            "power": snap,
                                        })
                                        .to_string()
                                        .into_bytes(),
                                        false,
                                    )
                                    .map(|_| ())
                                    .unwrap_or(());
                                }
                            }
                            let src = if g.tether_gpio_file.is_some()
                                && req.state == TetherState::Disconnected
                            {
                                "gpio_switch"
                            } else {
                                "operator"
                            };
                            if src == "operator"
                                && req.state == TetherState::Disconnected
                                && let Some(reason) =
                                    g.power.operator_disconnect_block_reason_at(now_ms)
                            {
                                let snap = g.power.snapshot();
                                return write_http(
                                    &mut stream,
                                    http_status_text(409),
                                    "application/json",
                                    &json!({
                                        "error": format!(
                                            "cannot mark tether disconnected: {reason}"
                                        ),
                                        "power": snap,
                                    })
                                    .to_string()
                                    .into_bytes(),
                                    false,
                                )
                                .map(|_| ())
                                .unwrap_or(());
                            }
                            let (ev, pending_io) = g.power.set_tether_state_deferred(
                                req.state,
                                src,
                                now_ms,
                                now_unix_s(),
                            );
                            g.enforce_tether_motion_veto(now_ms);
                            let snap = g.power.snapshot();
                            if let Some(ev) = &ev {
                                g.record_power_history(ev.clone());
                                log::info("power", &format!("tether_changed: {}", ev.detail));
                                let power_ev = build_power_stream_event(now_ms, &snap, Some(ev));
                                g.broadcast_event(&power_ev);
                            }
                            if req.state == TetherState::Disconnected {
                                g.clear_charge_alert_state();
                                if let Some(ref mut c) = g.console {
                                    c.dirty = true;
                                }
                            }
                            (
                                200u16,
                                serde_json::to_vec(&json!({ "ok": true, "power": snap }))
                                    .unwrap_or_default(),
                                pending_io,
                            )
                        }
                        Err(_) => (
                            500,
                            br#"{"error":"hub lock poisoned"}"#.to_vec(),
                            PendingPowerIo::default(),
                        ),
                    },
                };
                pending_io.flush();
                let _ = write_http(
                    &mut stream,
                    http_status_text(code),
                    "application/json",
                    &body,
                    false,
                );
            }
            "/step" => {
                let parsed: Result<StepHttpBody, _> = serde_json::from_slice(&req_body);
                let (code, body) = match parsed {
                    Err(e) => (
                        400u16,
                        json!({"error": format!("invalid JSON: {e}")})
                            .to_string()
                            .into_bytes(),
                    ),
                    Ok(req) => match parse_step_http_body(&req) {
                        Err(msg) => (400u16, json!({"error": msg}).to_string().into_bytes()),
                        Ok(mv) => start_step_http(hub, mv),
                    },
                };
                let _ = write_http(
                    &mut stream,
                    http_status_text(code),
                    "application/json",
                    &body,
                    false,
                );
            }
            "/waypoint" => {
                let parsed: Result<WaypointHttpBody, _> = serde_json::from_slice(&req_body);
                let (code, body) = match parsed {
                    Err(e) => (
                        400u16,
                        json!({"error": format!("invalid JSON: {e}")})
                            .to_string()
                            .into_bytes(),
                    ),
                    Ok(req) => match StepMove::waypoint(req.dx_m, req.dy_m) {
                        Err(msg) => (400u16, json!({"error": msg}).to_string().into_bytes()),
                        Ok(mv) => start_step_http(hub, mv),
                    },
                };
                let _ = write_http(
                    &mut stream,
                    http_status_text(code),
                    "application/json",
                    &body,
                    false,
                );
            }
            "/path" | "/path/queue" => {
                let parsed: Result<PathHttpBody, _> = serde_json::from_slice(&req_body);
                let (code, body) = match parsed {
                    Err(e) => (
                        400u16,
                        json!({"error": format!("invalid JSON: {e}")})
                            .to_string()
                            .into_bytes(),
                    ),
                    Ok(req) => handle_http_path(hub, req),
                };
                let _ = write_http(
                    &mut stream,
                    http_status_text(code),
                    "application/json",
                    &body,
                    false,
                );
            }
            "/goto" => {
                let parsed: Result<GotoHttpBody, _> = serde_json::from_slice(&req_body);
                let (code, body) = match parsed {
                    Err(e) => (
                        400u16,
                        json!({"error": format!("invalid JSON: {e}")})
                            .to_string()
                            .into_bytes(),
                    ),
                    Ok(req) => match hub.lock() {
                        Ok(mut g) => {
                            let standoff_clamped = req.standoff_m.unwrap_or(0.0).max(0.0);
                            let (planned, replan_target) = if let Some(ref lm_name) = req.landmark {
                                (
                                    g.world
                                        .plan_goto_landmark(lm_name, req.standoff_m)
                                        .map_err(|msg| (409u16, msg)),
                                    Some(ReplanTarget::Landmark {
                                        name: lm_name.clone(),
                                        standoff_m: req.standoff_m,
                                    }),
                                )
                            } else if let (Some(x), Some(y)) = (req.x_m, req.y_m) {
                                if !x.is_finite() || !y.is_finite() {
                                    (
                                        Err((
                                            400u16,
                                            "world coordinates x_m and y_m must be finite"
                                                .to_owned(),
                                        )),
                                        None,
                                    )
                                } else {
                                    (
                                        g.world
                                            .plan_goto(x, y, standoff_clamped)
                                            .map_err(|msg| (409u16, msg)),
                                        Some(ReplanTarget::World {
                                            goal_world: [x, y],
                                            standoff_m: standoff_clamped,
                                        }),
                                    )
                                }
                            } else if let (Some(dx), Some(dy)) = (req.dx_m, req.dy_m) {
                                if let Some(target_world) = g.world.local_to_world(dx, dy) {
                                    (
                                        g.world
                                            .plan_goto(
                                                target_world[0],
                                                target_world[1],
                                                standoff_clamped,
                                            )
                                            .map_err(|msg| (409u16, msg)),
                                        Some(ReplanTarget::World {
                                            goal_world: target_world,
                                            standoff_m: standoff_clamped,
                                        }),
                                    )
                                } else {
                                    (
                                        Err((
                                            400u16,
                                            "local coordinates dx_m and dy_m must be finite"
                                                .to_owned(),
                                        )),
                                        None,
                                    )
                                }
                            } else {
                                (
                                    Err((
                                        400u16,
                                        "provide (x_m, y_m), (dx_m, dy_m), or landmark".to_owned(),
                                    )),
                                    None,
                                )
                            };
                            match planned {
                                Err((code, msg)) => {
                                    (code, json!({"error": msg}).to_string().into_bytes())
                                }
                                Ok(route) if req.dry_run => (
                                    200u16,
                                    serde_json::to_vec(&json!({
                                        "ok": true,
                                        "dry_run": true,
                                        "move": route.move_spec,
                                        "plan": route,
                                    }))
                                    .unwrap_or_default(),
                                ),
                                Ok(route) => {
                                    g.refresh_tether_gpio(true);
                                    let now_ms = g.mono_ms();
                                    let p = g.power.snapshot();
                                    if g.motion.status(now_ms).motion_enabled
                                        && let Some(err) = g.motion_block_reason_at(now_ms)
                                    {
                                        (
                                            409u16,
                                            json!({
                                                "error": err,
                                                "tether_state": p.tether_state,
                                                "charging_estimate": p.state,
                                                "plan": route,
                                            })
                                            .to_string()
                                            .into_bytes(),
                                        )
                                    } else if g.active_roam.is_some() {
                                        (
                                            409u16,
                                            json!({
                                                "error": "roam is active; call POST /stop first",
                                                "plan": route,
                                            })
                                            .to_string()
                                            .into_bytes(),
                                        )
                                    } else {
                                        let spec = route.move_spec.clone();
                                        let goal_world = route.goal_world;
                                        match g.motion.start_step(now_ms, route.step_move.clone()) {
                                            Ok((step_id, out)) => {
                                                g.record_step_start_pose(step_id);
                                                g.pending_replan = if req.replan_on_veto {
                                                    replan_target.map(|target| PendingReplan {
                                                        step_id,
                                                        target,
                                                        remaining_attempts: 1,
                                                    })
                                                } else {
                                                    None
                                                };
                                                g.apply_motion_outputs(now_ms, out);
                                                let status = g.motion.status(now_ms);
                                                log::info(
                                                    "planner",
                                                    &format!(
                                                        "goto step #{step_id} -> ({:+.2},{:+.2}) len={:.2}m min_clr={:.2}m: {spec}",
                                                        goal_world[0],
                                                        goal_world[1],
                                                        route.total_length_m,
                                                        route.min_clearance_m,
                                                    ),
                                                );
                                                (
                                                    202u16,
                                                    serde_json::to_vec(&json!({
                                                        "ok": true,
                                                        "step_id": step_id,
                                                        "move": spec,
                                                        "plan": route,
                                                        "status": status,
                                                    }))
                                                    .unwrap_or_default(),
                                                )
                                            }
                                            Err((code, msg)) => (
                                                code,
                                                json!({"error": msg, "plan": route})
                                                    .to_string()
                                                    .into_bytes(),
                                            ),
                                        }
                                    }
                                }
                            }
                        }
                        Err(_) => (500, br#"{"error":"hub lock poisoned"}"#.to_vec()),
                    },
                };
                let _ = write_http(
                    &mut stream,
                    http_status_text(code),
                    "application/json",
                    &body,
                    false,
                );
            }
            "/orbit" => {
                let parsed: Result<OrbitHttpBody, _> = serde_json::from_slice(&req_body);
                let (code, body) = match parsed {
                    Err(e) => (
                        400u16,
                        json!({"error": format!("invalid JSON: {e}")})
                            .to_string()
                            .into_bytes(),
                    ),
                    Ok(req) => match hub.lock() {
                        Ok(mut g) => {
                            let center = req.x_m.zip(req.y_m);
                            let planned = g.world.plan_orbit(
                                req.landmark.as_deref(),
                                center,
                                req.radius_m,
                                req.clockwise,
                            );
                            match planned {
                                Err(msg) => {
                                    (409u16, json!({"error": msg}).to_string().into_bytes())
                                }
                                Ok(route) if req.dry_run => (
                                    200u16,
                                    serde_json::to_vec(&json!({
                                        "ok": true,
                                        "dry_run": true,
                                        "move": route.move_spec,
                                        "plan": route,
                                    }))
                                    .unwrap_or_default(),
                                ),
                                Ok(route) => {
                                    g.refresh_tether_gpio(true);
                                    let now_ms = g.mono_ms();
                                    let p = g.power.snapshot();
                                    if g.motion.status(now_ms).motion_enabled
                                        && let Some(err) = g.motion_block_reason_at(now_ms)
                                    {
                                        (
                                            409u16,
                                            json!({
                                                "error": err,
                                                "tether_state": p.tether_state,
                                                "charging_estimate": p.state,
                                                "plan": route,
                                            })
                                            .to_string()
                                            .into_bytes(),
                                        )
                                    } else if g.active_roam.is_some() {
                                        (
                                            409u16,
                                            json!({
                                                "error": "roam is active; call POST /stop first",
                                                "plan": route,
                                            })
                                            .to_string()
                                            .into_bytes(),
                                        )
                                    } else {
                                        let spec = route.move_spec.clone();
                                        match g.motion.start_step(now_ms, route.step_move.clone()) {
                                            Ok((step_id, out)) => {
                                                g.record_step_start_pose(step_id);
                                                g.pending_replan = None;
                                                g.apply_motion_outputs(now_ms, out);
                                                let status = g.motion.status(now_ms);
                                                log::info(
                                                    "planner",
                                                    &format!(
                                                        "orbit step #{step_id} cw={} len={:.2}m min_clr={:.2}m: {spec}",
                                                        req.clockwise,
                                                        route.total_length_m,
                                                        route.min_clearance_m,
                                                    ),
                                                );
                                                (
                                                    202u16,
                                                    serde_json::to_vec(&json!({
                                                        "ok": true,
                                                        "step_id": step_id,
                                                        "move": spec,
                                                        "plan": route,
                                                        "status": status,
                                                    }))
                                                    .unwrap_or_default(),
                                                )
                                            }
                                            Err((code, msg)) => (
                                                code,
                                                json!({"error": msg, "plan": route})
                                                    .to_string()
                                                    .into_bytes(),
                                            ),
                                        }
                                    }
                                }
                            }
                        }
                        Err(_) => (500, br#"{"error":"hub lock poisoned"}"#.to_vec()),
                    },
                };
                let _ = write_http(
                    &mut stream,
                    http_status_text(code),
                    "application/json",
                    &body,
                    false,
                );
            }
            "/drive" => {
                let parsed: Result<DriveHttpBody, _> = serde_json::from_slice(&req_body);
                let (code, body) = match parsed {
                    Err(e) => (
                        400u16,
                        json!({"error": format!("invalid JSON: {e}")})
                            .to_string()
                            .into_bytes(),
                    ),
                    Ok(req) => match hub.lock() {
                        Ok(mut g) => {
                            g.refresh_tether_gpio(true);
                            let now_ms = g.mono_ms();
                            let p = g.power.snapshot();
                            if g.motion.status(now_ms).motion_enabled
                                && let Some(err) = g.motion_block_reason_at(now_ms)
                            {
                                (
                                    409u16,
                                    json!({
                                        "error": err,
                                        "tether_state": p.tether_state,
                                        "charging_estimate": p.state,
                                    })
                                    .to_string()
                                    .into_bytes(),
                                )
                            } else {
                                let dreq = DriveRequest {
                                    v_mps: req.v_mps,
                                    omega_rps: req.omega_rps,
                                    lease_ms: req.lease_ms,
                                    allow_reverse: req.allow_reverse,
                                };
                                match g
                                    .motion
                                    .set_drive_with_soft_wall(now_ms, dreq, req.soft_wall)
                                {
                                    Ok(out) => {
                                        g.pending_replan = None;
                                        g.finish_roam(now_ms, "preempted_by_drive", None);
                                        g.apply_motion_outputs(now_ms, out);
                                        let status = g.motion_status_json(now_ms);
                                        let (applied_v, applied_w, reflex_scale) =
                                            g.motion.drive_feedback();
                                        (
                                            200u16,
                                            serde_json::to_vec(&json!({
                                                "ok": true,
                                                "applied_v_mps": applied_v,
                                                "applied_omega_rps": applied_w,
                                                "reflex_scale": reflex_scale,
                                                "status": status,
                                            }))
                                            .unwrap_or_default(),
                                        )
                                    }
                                    Err((code, msg)) => {
                                        (code, json!({"error": msg}).to_string().into_bytes())
                                    }
                                }
                            }
                        }
                        Err(_) => (500, br#"{"error":"hub lock poisoned"}"#.to_vec()),
                    },
                };
                let _ = write_http(
                    &mut stream,
                    http_status_text(code),
                    "application/json",
                    &body,
                    false,
                );
            }
            "/roam" => {
                let parsed: Result<RoamHttpBody, _> =
                    if req_body.is_empty() || req_body.iter().all(u8::is_ascii_whitespace) {
                        Ok(RoamHttpBody::default())
                    } else {
                        serde_json::from_slice(&req_body)
                    };
                let (code, body) = match parsed {
                    Err(e) => (
                        400u16,
                        json!({"error": format!("invalid JSON: {e}")})
                            .to_string()
                            .into_bytes(),
                    ),
                    Ok(req) => match parse_roam_http_body(&req) {
                        Err(msg) => (400u16, json!({"error": msg}).to_string().into_bytes()),
                        Ok(cfg) => match hub.lock() {
                            Ok(mut g) => {
                                let now_ms = g.mono_ms();
                                let (code, val) = g.start_roam(now_ms, cfg);
                                (code, serde_json::to_vec(&val).unwrap_or_default())
                            }
                            Err(_) => (500, br#"{"error":"hub lock poisoned"}"#.to_vec()),
                        },
                    },
                };
                let _ = write_http(
                    &mut stream,
                    http_status_text(code),
                    "application/json",
                    &body,
                    false,
                );
            }
            "/gimbal" => {
                let parsed: Result<GimbalHttpBody, _> = serde_json::from_slice(&req_body);
                let (code, body) = match parsed {
                    Err(e) => (
                        400u16,
                        json!({"error": format!("invalid JSON: {e}")})
                            .to_string()
                            .into_bytes(),
                    ),
                    Ok(req) => match hub.lock() {
                        Ok(mut g) => {
                            let greq = if req.center {
                                GimbalRequest {
                                    pan_deg: 0.0,
                                    tilt_deg: 0.0,
                                    speed: req.speed,
                                    acc: req.acc,
                                }
                            } else {
                                GimbalRequest {
                                    pan_deg: req.pan_deg,
                                    tilt_deg: req.tilt_deg,
                                    speed: req.speed,
                                    acc: req.acc,
                                }
                            };
                            match g.motion.set_gimbal(greq) {
                                Ok((state, cmd, estimated_settle_ms)) => {
                                    let now_ms = g.mono_ms();
                                    g.gimbal_quiet_after_ms = g.gimbal_quiet_after_ms.max(
                                        now_ms
                                            .saturating_add(estimated_settle_ms)
                                            .saturating_add(250),
                                    );
                                    g.queue_uart_line(cmd);
                                    log::info(
                                        "gimbal",
                                        &format!(
                                            "pan={:+.1}deg tilt={:+.1}deg (est settle {}ms)",
                                            state.pan_deg, state.tilt_deg, estimated_settle_ms
                                        ),
                                    );
                                    (
                                        200u16,
                                        serde_json::to_vec(&json!({
                                            "ok": true,
                                            "gimbal": state,
                                            "estimated_settle_ms": estimated_settle_ms,
                                        }))
                                        .unwrap_or_default(),
                                    )
                                }
                                Err((code, msg)) => {
                                    (code, json!({"error": msg}).to_string().into_bytes())
                                }
                            }
                        }
                        Err(_) => (500, br#"{"error":"hub lock poisoned"}"#.to_vec()),
                    },
                };
                let _ = write_http(
                    &mut stream,
                    http_status_text(code),
                    "application/json",
                    &body,
                    false,
                );
            }
            "/chat" => {
                let parsed: Result<ChatLogPost, _> = serde_json::from_slice(&req_body);
                let (code, body) = match parsed {
                    Err(e) => (
                        400u16,
                        json!({"error": format!("invalid JSON: {e}")})
                            .to_string()
                            .into_bytes(),
                    ),
                    Ok(req) => match hub.lock() {
                        Ok(mut g) => {
                            let entry = g.record_chat(req);
                            (
                                200u16,
                                serde_json::to_vec(&json!({ "ok": true, "entry": entry }))
                                    .unwrap_or_default(),
                            )
                        }
                        Err(_) => (500, br#"{"error":"hub lock poisoned"}"#.to_vec()),
                    },
                };
                let _ = write_http(
                    &mut stream,
                    http_status_text(code),
                    "application/json",
                    &body,
                    false,
                );
            }
            "/landmarks" => {
                let parsed: Result<LandmarkUpsert, _> = serde_json::from_slice(&req_body);
                let (code, body) = match parsed {
                    Err(e) => (
                        400u16,
                        json!({"error": format!("invalid JSON: {e}")})
                            .to_string()
                            .into_bytes(),
                    ),
                    Ok(req) => match hub.lock() {
                        Ok(mut g) => match g.world.upsert_landmark(req, now_unix_s()) {
                            Ok(lm) => {
                                let pts = g.world.low_obstacle_body_points();
                                g.motion.set_virtual_obstacles(pts);
                                log::info(
                                    "world",
                                    &format!(
                                        "landmark '{}' ({}) @ ({:+.2},{:+.2}) low_obstacle={}",
                                        lm.name, lm.kind, lm.x_m, lm.y_m, lm.low_obstacle
                                    ),
                                );
                                (
                                    200u16,
                                    serde_json::to_vec(&json!({ "ok": true, "landmark": lm }))
                                        .unwrap_or_default(),
                                )
                            }
                            Err(msg) => (400u16, json!({"error": msg}).to_string().into_bytes()),
                        },
                        Err(_) => (500, br#"{"error":"hub lock poisoned"}"#.to_vec()),
                    },
                };
                let _ = write_http(
                    &mut stream,
                    http_status_text(code),
                    "application/json",
                    &body,
                    false,
                );
            }
            "/map/reset" => {
                let keep_landmarks = query_param(&query, "keep_landmarks") != Some("0");
                let (code, body) = match hub.lock() {
                    Ok(mut g) => {
                        let reset_ms = g.mono_ms();
                        let wheels_rolling = g.motion.is_enabled()
                            && g.last_telemetry.as_ref().is_some_and(|ev| match ev {
                                StreamEvent::Telemetry {
                                    mono_ms,
                                    l_mps,
                                    r_mps,
                                    ..
                                } => {
                                    reset_ms.saturating_sub(*mono_ms)
                                        <= crate::motion::MAX_TELEMETRY_AGE_MS
                                        && (l_mps.abs() > 0.02 || r_mps.abs() > 0.02)
                                }
                                _ => false,
                            });
                        if !keep_landmarks
                            && (!g.motion.is_idle()
                                || g.active_roam.is_some()
                                || g.pending_replan.is_some()
                                || wheels_rolling)
                        {
                            // B4: Never clear virtual/landmark barriers out from under an active
                            // step, drive, roam, or rolling wheels; issue an immediate stop and
                            // return 409 so callers retry once stationary.
                            g.pending_replan = None;
                            g.finish_roam(reset_ms, "map_reset", None);
                            let out = g.motion.stop(reset_ms, StopReason::OperatorStop);
                            g.apply_motion_outputs(reset_ms, out);
                            (
                                409u16,
                                json!({
                                    "error": "cannot perform clean map reset while motion is active; wheels stopped — retry once stationary"
                                })
                                .to_string()
                                .into_bytes(),
                            )
                        } else {
                            g.finish_roam(reset_ms, "map_reset", Some(StopReason::OperatorStop));
                            g.world.reset_map_at(reset_ms, keep_landmarks);
                            g.sync_world_to_motion();
                            g.motion.refresh_idle_reflex_feedback();
                            log::info(
                                "world",
                                &format!("POST /map/reset (keep_landmarks={keep_landmarks})"),
                            );
                            let mut payload = g.world.map_json_at(reset_ms, false);
                            if let Some(obj) = payload.as_object_mut() {
                                obj.insert("started_unix_s".into(), json!(g.started_unix_s));
                            }
                            (200u16, serde_json::to_vec(&payload).unwrap_or_default())
                        }
                    }
                    Err(_) => (500, br#"{"error":"hub lock poisoned"}"#.to_vec()),
                };
                let _ = write_http(
                    &mut stream,
                    http_status_text(code),
                    "application/json",
                    &body,
                    false,
                );
            }
            _ => {
                let _ = write_http(
                    &mut stream,
                    "404 Not Found",
                    "application/json",
                    br#"{"error":"not found"}"#,
                    false,
                );
            }
        }
        return;
    }

    if method == "DELETE" {
        if path == "/landmarks" {
            let name = query_param(&query, "name");
            let all = query_param(&query, "all") == Some("1");
            let (code, body) = match hub.lock() {
                Ok(mut g) => {
                    let removed = g.world.delete_landmark(name, all);
                    let pts = g.world.low_obstacle_body_points();
                    g.motion.set_virtual_obstacles(pts);
                    (
                        200u16,
                        serde_json::to_vec(&json!({
                            "ok": true,
                            "removed": removed,
                            "landmarks": g.world.landmarks(),
                        }))
                        .unwrap_or_default(),
                    )
                }
                Err(_) => (500, br#"{"error":"hub lock poisoned"}"#.to_vec()),
            };
            let _ = write_http(
                &mut stream,
                http_status_text(code),
                "application/json",
                &body,
                false,
            );
        } else {
            let _ = write_http(
                &mut stream,
                "404 Not Found",
                "application/json",
                br#"{"error":"not found"}"#,
                false,
            );
        }
        return;
    }

    if method != "GET" && method != "HEAD" {
        let _ = write_http(
            &mut stream,
            "405 Method Not Allowed",
            "application/json",
            br#"{"error":"method not allowed"}"#,
            false,
        );
        return;
    }
    let head_only = method == "HEAD";

    match path.as_str() {
        "/health" => {
            let body = hub
                .lock()
                .map(|g| serde_json::to_vec(&g.health_json()).unwrap_or_default())
                .unwrap_or_else(|_| b"{}".to_vec());
            let _ = write_http(&mut stream, "200 OK", "application/json", &body, head_only);
        }
        "/oled" => {
            let body = hub
                .lock()
                .map(|mut g| serde_json::to_vec_pretty(&g.oled_status_json()).unwrap_or_default())
                .unwrap_or_else(|_| b"{}".to_vec());
            let _ = write_http(&mut stream, "200 OK", "application/json", &body, head_only);
        }
        "/console" => {
            let body = hub
                .lock()
                .map(|mut guard| {
                    let g = &mut *guard;
                    let now_ms = g.mono_ms();
                    let standby_usb_off = g.standby.snapshot(false).usb_vbus_off;
                    let cpu_temp_c = g.cached_oled_host.as_ref().and_then(|c| c.cpu_temp_c);
                    let display = console::build_telemetry_value(g, cpu_temp_c);
                    let val = if let Some(ref mut c) = g.console {
                        c.status_json_with_display(
                            now_ms,
                            &g.lift,
                            Some(display),
                            true,
                            Some(standby_usb_off),
                        )
                    } else {
                        json!({
                            "enabled": false,
                            "connected": false,
                            "standby_usb_off": standby_usb_off,
                            "display": display,
                        })
                    };
                    serde_json::to_vec_pretty(&val).unwrap_or_default()
                })
                .unwrap_or_else(|_| b"{}".to_vec());
            let _ = write_http(&mut stream, "200 OK", "application/json", &body, head_only);
        }
        "/status" | "/" => {
            let cam_active = camera.is_active();
            // Sample host metrics (including periodic `vcgencmd pmic_read_adc`) outside `hub.lock()`
            // so HTTP scrapes never stall UART telemetry or motion control.
            let host = sample_host_outside_lock(hub);
            let body = hub
                .lock()
                .map(|mut g| {
                    g.refresh_tether_gpio(true);
                    serde_json::to_vec_pretty(&g.status_json(cam_active, host)).unwrap_or_default()
                })
                .unwrap_or_else(|_| b"{}".to_vec());
            let _ = write_http(&mut stream, "200 OK", "application/json", &body, head_only);
        }
        "/motion" => {
            let body = hub
                .lock()
                .map(|mut g| {
                    g.refresh_tether_gpio(true);
                    let now_ms = g.mono_ms();
                    let p = g.power.snapshot();
                    let mut val = g.motion_status_json(now_ms);
                    if let Some(obj) = val.as_object_mut() {
                        obj.insert("tether_state".into(), json!(p.tether_state));
                        obj.insert("tether_source".into(), json!(p.tether_source));
                        obj.insert("charging_estimate".into(), json!(p.state));
                    }
                    serde_json::to_vec_pretty(&val).unwrap_or_default()
                })
                .unwrap_or_else(|_| b"{}".to_vec());
            let _ = write_http(&mut stream, "200 OK", "application/json", &body, head_only);
        }
        "/motion/last-trace" => {
            let trace = hub.lock().ok().and_then(|g| g.motion.last_trace().cloned());
            match trace {
                Some(v) => {
                    let body = serde_json::to_vec(&v).unwrap_or_default();
                    let _ = write_http(&mut stream, "200 OK", "application/json", &body, head_only);
                }
                None => {
                    let _ = write_http(
                        &mut stream,
                        "404 Not Found",
                        "application/json",
                        br#"{"error":"no completed step trace yet"}"#,
                        head_only,
                    );
                }
            }
        }
        "/events" => {
            let body = hub
                .lock()
                .map(|g| serde_json::to_vec_pretty(&g.power.events()).unwrap_or_default())
                .unwrap_or_else(|_| b"[]".to_vec());
            let _ = write_http(&mut stream, "200 OK", "application/json", &body, head_only);
        }
        "/chat" => {
            let limit = query_param(&query, "limit")
                .and_then(|v| v.parse::<usize>().ok())
                .unwrap_or(50);
            let since = query_param(&query, "since").and_then(|v| v.parse::<u64>().ok());
            let body = hub
                .lock()
                .map(|g| {
                    serde_json::to_vec_pretty(&json!({
                        "kind": "chat",
                        "entries": g.chat_entries(since, limit),
                    }))
                    .unwrap_or_default()
                })
                .unwrap_or_else(|_| br#"{"kind":"chat","entries":[]}"#.to_vec());
            let _ = write_http(&mut stream, "200 OK", "application/json", &body, head_only);
        }
        "/logs" => {
            let kind = query_param(&query, "kind").unwrap_or("daemon");
            let limit = query_param(&query, "limit")
                .and_then(|v| v.parse::<usize>().ok())
                .unwrap_or(50);
            let since = query_param(&query, "since").and_then(|v| v.parse::<u64>().ok());
            let body = match kind {
                "power" => hub
                    .lock()
                    .map(|g| {
                        serde_json::to_vec_pretty(&json!({
                            "kind": "power",
                            "entries": g.power_history_entries(since, limit),
                        }))
                        .unwrap_or_default()
                    })
                    .unwrap_or_else(|_| br#"{"kind":"power","entries":[]}"#.to_vec()),
                "chat" => hub
                    .lock()
                    .map(|g| {
                        serde_json::to_vec_pretty(&json!({
                            "kind": "chat",
                            "entries": g.chat_entries(since, limit),
                        }))
                        .unwrap_or_default()
                    })
                    .unwrap_or_else(|_| br#"{"kind":"chat","entries":[]}"#.to_vec()),
                _ => serde_json::to_vec_pretty(&json!({
                    "kind": "daemon",
                    "entries": log::recent_entries(since, limit),
                }))
                .unwrap_or_else(|_| br#"{"kind":"daemon","entries":[]}"#.to_vec()),
            };
            let _ = write_http(&mut stream, "200 OK", "application/json", &body, head_only);
        }
        "/devices" => {
            let cam_health = camera.health();
            let host = sample_host_outside_lock(hub);
            let body = hub
                .lock()
                .map(|mut g| {
                    serde_json::to_vec_pretty(&g.devices_report(cam_health, host))
                        .unwrap_or_default()
                })
                .unwrap_or_else(|_| br#"{"ok":false,"healthy":false}"#.to_vec());
            let _ = write_http(&mut stream, "200 OK", "application/json", &body, head_only);
        }
        "/metrics" => {
            let host = sample_host_outside_lock(hub);
            let body = hub
                .lock()
                .map(|mut g| g.metrics_text_with_host(host).into_bytes())
                .unwrap_or_default();
            let _ = write_http(
                &mut stream,
                "200 OK",
                "text/plain; version=0.0.4; charset=utf-8",
                &body,
                head_only,
            );
        }
        "/terrain/rear" => {
            // Pin snapshot inputs once; keep projection and JSON serialization off the hub lock.
            enum RearSnap {
                Disabled,
                Ready(Box<crate::world::RearTerrainSnapshot>),
            }
            let snap = hub.lock().ok().and_then(|g| {
                if g.world.rear_depth_override.is_none() {
                    Some(RearSnap::Disabled)
                } else {
                    g.world
                        .rear_terrain_snapshot(g.mono_ms())
                        .map(|s| RearSnap::Ready(Box::new(s)))
                }
            });
            match snap {
                Some(RearSnap::Disabled) => {
                    let _ = write_http(
                        &mut stream,
                        "404 Not Found",
                        "application/json",
                        br#"{"available":false,"reason":"rear depth sensor disabled"}"#,
                        head_only,
                    );
                }
                Some(RearSnap::Ready(s)) => {
                    let body = serde_json::to_vec(&s.to_json()).unwrap_or_default();
                    let _ = write_http(&mut stream, "200 OK", "application/json", &body, head_only);
                }
                None => {
                    let _ = write_http(
                        &mut stream,
                        "500 Internal Server Error",
                        "application/json",
                        br#"{"error":"rear terrain unavailable"}"#,
                        head_only,
                    );
                }
            }
        }
        "/perception" | "/terrain" => {
            // Pin once. No serialization, projection or fitting under the sensor lock.
            let point = hub.lock().ok().and_then(|g| {
                let current = g.world.point();
                let snapshot = current.at(g.mono_ms().max(current.decision_ms())).ok()?;
                Some((
                    snapshot,
                    g.terrain,
                    g.motion.is_idle(),
                    Arc::clone(&g.hardware),
                ))
            });
            match point.and_then(|(p, terrain, idle, hardware)| {
                let gate = match terrain {
                    None => Some("depth sensor disabled"),
                    Some(_) if !idle => Some("waiting for idle motion controller"),
                    _ => None,
                };
                if path == "/terrain" {
                    let detail = terrain.unwrap_or_default().inspect_parked(&p, gate);
                    serde_json::to_vec(&detail).ok()
                } else {
                    #[derive(Serialize)]
                    struct WithHardware<'a, T> {
                        #[serde(flatten)]
                        report: T,
                        hardware: &'a Value,
                    }
                    serde_json::to_vec(&WithHardware {
                        report: p.report_with_terrain(terrain, gate),
                        hardware: hardware.as_ref(),
                    })
                    .ok()
                }
            }) {
                Some(body) => {
                    let _ = write_http(&mut stream, "200 OK", "application/json", &body, head_only);
                }
                None => {
                    let _ = write_http(
                        &mut stream,
                        "500 Internal Server Error",
                        "application/json",
                        br#"{"error":"perception unavailable"}"#,
                        head_only,
                    );
                }
            }
        }
        "/lidar/sectors" => {
            let body = hub
                .lock()
                .map(|g| {
                    let now_ms = g.mono_ms();
                    let scan_age_ms = g
                        .world
                        .point()
                        .scan()
                        .map(|scan| now_ms.saturating_sub(scan.captured_ms));
                    let fwd = g
                        .motion
                        .status(now_ms)
                        .lidar
                        .and_then(|l| l.forward_clearance_m);
                    serde_json::to_vec_pretty(&json!({
                        "ok": true,
                        "scan_age_ms": scan_age_ms,
                        "forward_clearance_m": fwd,
                        "sectors": g.world.point().sectors(),
                    }))
                    .unwrap_or_default()
                })
                .unwrap_or_else(|_| br#"{"ok":false,"sectors":[]}"#.to_vec());
            let _ = write_http(&mut stream, "200 OK", "application/json", &body, head_only);
        }
        "/map" => {
            let include_cells = query_param(&query, "cells") == Some("1");
            let body = hub
                .lock()
                .map(|g| {
                    serde_json::to_vec(&g.world.map_json_at(g.mono_ms(), include_cells))
                        .unwrap_or_default()
                })
                .unwrap_or_else(|_| br#"{"ok":false}"#.to_vec());
            let _ = write_http(&mut stream, "200 OK", "application/json", &body, head_only);
        }
        "/viewpoints" => {
            let policy = match query_param(&query, "policy") {
                Some("nearest") => ExplorePolicy::Nearest,
                _ => ExplorePolicy::Geometry,
            };
            let body = hub
                .lock()
                .map(|g| {
                    serde_json::to_vec_pretty(&json!({
                        "ok": true,
                        "revision": g.world.map_revision(),
                        "policy": match policy {
                            ExplorePolicy::Geometry => "geometry",
                            ExplorePolicy::Nearest => "nearest",
                        },
                        "pose": crate::world::PoseDto::from(g.world.pose()),
                        "viewpoints": g.world.viewpoints(policy),
                    }))
                    .unwrap_or_default()
                })
                .unwrap_or_else(|_| br#"{"ok":false,"viewpoints":[]}"#.to_vec());
            let _ = write_http(&mut stream, "200 OK", "application/json", &body, head_only);
        }
        "/landmarks" => {
            let body = hub
                .lock()
                .map(|g| {
                    let now_ms = g.mono_ms();
                    serde_json::to_vec_pretty(&json!({
                        "ok": true,
                        "started_unix_s": g.started_unix_s,
                        "map_epoch": g.world.map_epoch(),
                        "mono_ms": now_ms,
                        "pose": crate::world::PoseDto::from(g.world.pose()),
                        "landmarks": g.world.landmarks(),
                        "tracked_low_obstacles": g.world.tracked_low_obstacles_at(now_ms),
                    }))
                    .unwrap_or_default()
                })
                .unwrap_or_else(|_| {
                    br#"{"ok":false,"landmarks":[],"tracked_low_obstacles":[]}"#.to_vec()
                });
            let _ = write_http(&mut stream, "200 OK", "application/json", &body, head_only);
        }
        "/snapshot.jpg" => {
            if wake_from_standby_if_needed(standby, hub, "snapshot_request") {
                write_waking_503(&mut stream, standby, head_only);
                return;
            }
            match camera.grab(stop) {
                Ok((seq, jpeg)) => {
                    let _ = write_http_with_extra(
                        &mut stream,
                        "200 OK",
                        "image/jpeg",
                        &jpeg,
                        head_only,
                        &format!("X-Frame-Seq: {seq}\r\n"),
                    );
                }
                Err(err) => {
                    let body = json!({"error": err}).to_string().into_bytes();
                    let _ = write_http(
                        &mut stream,
                        "503 Service Unavailable",
                        "application/json",
                        &body,
                        head_only,
                    );
                }
            }
        }
        "/stream.mjpg" => {
            if wake_from_standby_if_needed(standby, hub, "stream_request") {
                write_waking_503(&mut stream, standby, head_only);
                return;
            }
            let max_fps = query_param(&query, "fps")
                .and_then(|v| v.parse::<u32>().ok())
                .unwrap_or(30)
                .clamp(1, 30);
            let min_frame_gap = if max_fps < 30 {
                Some(Duration::from_secs_f64(1.0 / f64::from(max_fps)))
            } else {
                None
            };
            let first = match camera.grab(stop) {
                Ok(pair) => pair,
                Err(err) => {
                    let body = json!({"error": err}).to_string().into_bytes();
                    let _ = write_http(
                        &mut stream,
                        "503 Service Unavailable",
                        "application/json",
                        &body,
                        head_only,
                    );
                    return;
                }
            };
            let _ = stream.set_nodelay(true);
            let _ = stream.set_write_timeout(Some(Duration::from_secs(2)));
            configure_mjpeg_stream_socket(&stream);
            let hdr = "HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=mouseframe\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n";
            if stream.write_all(hdr.as_bytes()).is_err() || head_only {
                let _ = stream.flush();
                return;
            }
            let write_part = |s: &mut TcpStream, seq: u64, jpeg: &[u8]| -> io::Result<()> {
                let part_hdr = format!(
                    "--mouseframe\r\nContent-Type: image/jpeg\r\nContent-Length: {}\r\nX-Frame-Seq: {seq}\r\n\r\n",
                    jpeg.len()
                );
                s.write_all(part_hdr.as_bytes())?;
                s.write_all(jpeg)?;
                s.write_all(b"\r\n")?;
                s.flush()
            };
            let (mut last_seq, first_jpeg) = first;
            if write_part(&mut stream, last_seq, &first_jpeg).is_err() {
                return;
            }
            let mut last_sent = Instant::now();
            let mut backpressure_since: Option<Instant> = None;
            while !stop.load(Ordering::Relaxed) && !standby.is_standby() {
                let Ok((seq, jpeg)) =
                    camera.wait_next_frame(last_seq, Duration::from_millis(2_500), stop)
                else {
                    break;
                };
                last_seq = seq;
                if let Some(gap) = min_frame_gap
                    && last_sent.elapsed() < gap
                {
                    continue;
                }
                if tcp_outq_bytes(&stream).is_some_and(|q| q > STREAM_MAX_OUTQ_BYTES) {
                    let since = *backpressure_since.get_or_insert_with(Instant::now);
                    if since.elapsed() >= STREAM_STALL_TIMEOUT {
                        break;
                    }
                    continue;
                }
                backpressure_since = None;
                if write_part(&mut stream, seq, &jpeg).is_err() {
                    break;
                }
                last_sent = Instant::now();
            }
        }
        _ => {
            let _ = write_http(
                &mut stream,
                "404 Not Found",
                "application/json",
                br#"{"error":"not found"}"#,
                head_only,
            );
        }
    }
}

fn write_http(
    stream: &mut TcpStream,
    status: &str,
    content_type: &str,
    body: &[u8],
    head_only: bool,
) -> io::Result<()> {
    write_http_with_extra(stream, status, content_type, body, head_only, "")
}

fn write_http_with_extra(
    stream: &mut TcpStream,
    status: &str,
    content_type: &str,
    body: &[u8],
    head_only: bool,
    extra_headers: &str,
) -> io::Result<()> {
    let header = format!(
        "HTTP/1.1 {status}\r\nContent-Type: {content_type}\r\nContent-Length: {}\r\nCache-Control: no-store\r\n{extra_headers}Connection: close\r\n\r\n",
        body.len()
    );
    stream.write_all(header.as_bytes())?;
    if !head_only {
        stream.write_all(body)?;
    }
    stream.flush()
}

const CAMERA_IDLE_TIMEOUT: Duration = Duration::from_secs(10);
const CAMERA_FRESH_WINDOW: Duration = Duration::from_millis(1500);
const CAMERA_FIRST_FRAME_TIMEOUT: Duration = Duration::from_secs(4);
const MAX_MJPEG_BUF_BYTES: usize = 512 * 1024;
/// Cap kernel TCP send-buffer auto-tuning on `/stream.mjpg` sockets so stale
/// MJPEG frames never pile up across megabytes of `Send-Q` under slow peers.
#[cfg(unix)]
const STREAM_SO_SNDBUF_BYTES: libc::c_int = 96 * 1024;
/// Drop new MJPEG frames while more than ~1.5 frames remain unsent/unacked in
/// the kernel TCP send queue so live video stays within a couple of frames.
const STREAM_MAX_OUTQ_BYTES: usize = 48 * 1024;
/// Disconnect a `/stream.mjpg` peer whose TX queue stays backed up continuously
/// for this long so dead half-open clients still release `rpicam-vid`.
const STREAM_STALL_TIMEOUT: Duration = Duration::from_secs(3);

fn configure_mjpeg_stream_socket(stream: &TcpStream) {
    #[cfg(unix)]
    {
        use std::os::fd::AsRawFd;
        let sndbuf = STREAM_SO_SNDBUF_BYTES;
        // SAFETY: Valid open socket fd and properly aligned `c_int` buffer size.
        unsafe {
            libc::setsockopt(
                stream.as_raw_fd(),
                libc::SOL_SOCKET,
                libc::SO_SNDBUF,
                (&raw const sndbuf).cast::<libc::c_void>(),
                std::mem::size_of::<libc::c_int>() as libc::socklen_t,
            );
        }
    }
    #[cfg(not(unix))]
    let _ = stream;
}

/// Unsent + unacknowledged bytes currently queued in the socket's kernel TX
/// buffer (`TIOCOUTQ` on Linux).
fn tcp_outq_bytes(stream: &TcpStream) -> Option<usize> {
    #[cfg(target_os = "linux")]
    {
        use std::os::fd::AsRawFd;
        let mut queued: libc::c_int = 0;
        // SAFETY: Valid open TCP socket fd and writable `c_int` out-param.
        let rc = unsafe { libc::ioctl(stream.as_raw_fd(), libc::TIOCOUTQ, &mut queued) };
        (rc == 0 && queued >= 0).then_some(queued as usize)
    }
    #[cfg(not(target_os = "linux"))]
    {
        let _ = stream;
        None
    }
}

#[derive(Default)]
struct CameraState {
    latest: Option<(u64, Instant, Arc<Vec<u8>>)>,
    next_seq: u64,
    errors_total: u64,
    last_demand: Option<Instant>,
    last_error: Option<String>,
    worker_active: bool,
    force_stop: bool,
}

/// A single on-demand MJPEG producer shared by stills and FPV. Idle
/// timeout and standby apply equally to CSI and USB cameras.
struct CameraStream {
    device: Option<String>,
    inner: Arc<(Mutex<CameraState>, Condvar)>,
}

impl CameraStream {
    fn new(device: Option<String>) -> Self {
        Self {
            device,
            inner: Arc::new((Mutex::new(CameraState::default()), Condvar::new())),
        }
    }

    fn is_active(&self) -> bool {
        let (lock, _) = &*self.inner;
        lock.lock().is_ok_and(|st| st.worker_active)
    }

    fn force_stop(&self) {
        let (lock, cvar) = &*self.inner;
        if let Ok(mut st) = lock.lock() {
            st.force_stop = true;
            st.last_demand = None;
            cvar.notify_all();
        }
    }

    fn shutdown(&self) {
        self.force_stop();
        let (lock, cvar) = &*self.inner;
        if let Ok(st) = lock.lock() {
            let _ = cvar.wait_timeout_while(st, Duration::from_secs(1), |s| s.worker_active);
        }
    }

    fn health(&self) -> CameraHealth {
        let Some(ref dev) = self.device else {
            return CameraHealth {
                device: None,
                state: "disabled",
                active: false,
                frames_total: 0,
                errors_total: 0,
                last_error: None,
            };
        };
        let (lock, _) = &*self.inner;
        match lock.lock() {
            Ok(st) => {
                let state = if st.worker_active {
                    "online"
                } else if st.last_error.is_some() {
                    "error"
                } else {
                    "standby"
                };
                CameraHealth {
                    device: Some(dev.clone()),
                    state,
                    active: st.worker_active,
                    frames_total: st.next_seq,
                    errors_total: st.errors_total,
                    last_error: st.last_error.clone(),
                }
            }
            Err(_) => CameraHealth {
                device: Some(dev.clone()),
                state: "error",
                active: false,
                frames_total: 0,
                errors_total: 1,
                last_error: Some("camera state lock poisoned".to_owned()),
            },
        }
    }

    fn grab(&self, stop: &Arc<AtomicBool>) -> Result<(u64, Arc<Vec<u8>>), String> {
        let (lock, cvar) = &*self.inner;
        let mut st = lock
            .lock()
            .map_err(|_| "camera state lock poisoned".to_owned())?;
        if stop.load(Ordering::Relaxed) || (st.force_stop && st.worker_active) {
            return Err("camera stream stopping".to_owned());
        }
        st.force_stop = false;
        st.last_demand = Some(Instant::now());

        if let Some((seq, ts, ref bytes)) = st.latest
            && ts.elapsed() <= CAMERA_FRESH_WINDOW
            && st.worker_active
        {
            return Ok((seq, Arc::clone(bytes)));
        }

        let dev = self
            .device
            .as_deref()
            .ok_or_else(|| "camera disabled (--camera none)".to_owned())?;
        if dev != camera_source::RPICAM && !std::path::Path::new(dev).exists() {
            return Err(format!("camera device not found: {dev}"));
        }

        if !st.worker_active {
            st.worker_active = true;
            st.latest = None;
            st.last_error = None;
            let dev_owned = dev.to_owned();
            let inner_bg = Arc::clone(&self.inner);
            let stop_bg = Arc::clone(stop);
            thread::spawn(move || run_camera_worker(dev_owned, inner_bg, stop_bg));
        }

        let start_seq = st.next_seq;
        let deadline = Instant::now() + CAMERA_FIRST_FRAME_TIMEOUT;
        loop {
            if st.force_stop {
                return Err("camera stream stopped".to_owned());
            }
            if let Some((seq, ts, ref bytes)) = st.latest
                && (seq > start_seq || ts.elapsed() <= CAMERA_FRESH_WINDOW)
            {
                return Ok((seq, Arc::clone(bytes)));
            }
            if let Some(ref err) = st.last_error {
                return Err(err.clone());
            }
            if stop.load(Ordering::Relaxed) {
                return Err("daemon stopping".to_owned());
            }
            let now = Instant::now();
            if now >= deadline {
                return Err("timed out waiting for camera frame".to_owned());
            }
            let wait_for = (deadline - now).min(Duration::from_millis(200));
            let (guard, _) = cvar
                .wait_timeout(st, wait_for)
                .map_err(|_| "camera condvar poisoned".to_owned())?;
            st = guard;
        }
    }

    /// Block until a JPEG frame newer than `after_seq` arrives (or timeout/stop/force_stop).
    fn wait_next_frame(
        &self,
        after_seq: u64,
        timeout: Duration,
        stop: &Arc<AtomicBool>,
    ) -> Result<(u64, Arc<Vec<u8>>), String> {
        let (lock, cvar) = &*self.inner;
        let mut st = lock
            .lock()
            .map_err(|_| "camera state lock poisoned".to_owned())?;
        let deadline = Instant::now() + timeout;
        loop {
            if st.force_stop || stop.load(Ordering::Relaxed) {
                return Err("camera stream stopped".to_owned());
            }
            st.last_demand = Some(Instant::now());
            if let Some((seq, _, ref bytes)) = st.latest
                && seq > after_seq
            {
                return Ok((seq, Arc::clone(bytes)));
            }
            if !st.worker_active {
                return Err(st
                    .last_error
                    .clone()
                    .unwrap_or_else(|| "camera stream inactive".to_owned()));
            }
            let now = Instant::now();
            if now >= deadline {
                return Err("timed out waiting for next camera frame".to_owned());
            }
            let wait_for = (deadline - now).min(Duration::from_millis(100));
            let (guard, _) = cvar
                .wait_timeout(st, wait_for)
                .map_err(|_| "camera condvar poisoned".to_owned())?;
            st = guard;
        }
    }

    #[cfg(test)]
    fn push_synthetic_frame(&self, jpeg: Vec<u8>) -> u64 {
        let (lock, cvar) = &*self.inner;
        let mut st = lock.lock().unwrap();
        st.worker_active = true;
        st.force_stop = false;
        st.next_seq += 1;
        let seq = st.next_seq;
        st.latest = Some((seq, Instant::now(), Arc::new(jpeg)));
        st.last_error = None;
        cvar.notify_all();
        seq
    }
}

/// Extract complete JPEG frames (`FF D8 FF ... FF D9`) from a concatenated MJPEG pipe buffer.
fn extract_jpeg_frames(buf: &mut Vec<u8>) -> Vec<Vec<u8>> {
    let mut frames = Vec::new();
    loop {
        let Some(soi) = buf.windows(3).position(|w| w == [0xff, 0xd8, 0xff]) else {
            // Preserve at most 2 trailing bytes in case SOI straddles a read boundary.
            if buf.len() > 2 {
                let keep = buf.len() - 2;
                buf.drain(..keep);
            }
            break;
        };
        if soi > 0 {
            buf.drain(..soi);
        }
        let Some(eoi_rel) = buf[3..].windows(2).position(|w| w == [0xff, 0xd9]) else {
            if buf.len() > MAX_MJPEG_BUF_BYTES {
                buf.clear();
            }
            break;
        };
        let end = 3 + eoi_rel + 2;
        frames.push(buf[..end].to_vec());
        buf.drain(..end);
    }
    frames
}

fn run_camera_worker(
    dev: String,
    inner: Arc<(Mutex<CameraState>, Condvar)>,
    stop: Arc<AtomicBool>,
) {
    run_camera_command(camera_source::command(&dev), &dev, inner, stop)
}

fn run_camera_command(
    mut command: Command,
    dev: &str,
    inner: Arc<(Mutex<CameraState>, Condvar)>,
    stop: Arc<AtomicBool>,
) {
    let (lock, cvar) = &*inner;
    let spawn_res = command.spawn();
    let mut child = match spawn_res {
        Ok(c) => c,
        Err(e) => {
            if let Ok(mut st) = lock.lock() {
                st.errors_total += 1;
                st.last_error = Some(format!(
                    "failed to run {}: {e}",
                    command.get_program().to_string_lossy()
                ));
                st.worker_active = false;
                cvar.notify_all();
            }
            return;
        }
    };
    log::info(
        "camera",
        &format!("started on-demand MJPEG stream on {dev}"),
    );

    let Some(mut stdout) = child.stdout.take() else {
        camera_source::stop(&mut child);
        if let Ok(mut st) = lock.lock() {
            st.last_error = Some("camera stdout unavailable".to_owned());
            st.worker_active = false;
            cvar.notify_all();
        }
        return;
    };

    let mut buf = Vec::with_capacity(64 * 1024);
    let mut chunk = [0u8; 32 * 1024];
    let mut err_msg: Option<String> = None;

    let mut last_frame = Instant::now();
    while !stop.load(Ordering::Relaxed) {
        let should_stop = lock.lock().ok().is_some_and(|st| {
            st.force_stop
                || st
                    .last_demand
                    .is_some_and(|t| t.elapsed() >= CAMERA_IDLE_TIMEOUT)
        });
        if should_stop {
            break;
        }
        if last_frame.elapsed() >= CAMERA_FIRST_FRAME_TIMEOUT {
            err_msg = Some("camera stalled without a complete JPEG".to_owned());
            break;
        }
        #[cfg(unix)]
        match camera_source::readable(&stdout) {
            Ok(false) => continue,
            Err(e) => {
                err_msg = Some(format!("camera poll error: {e}"));
                break;
            }
            Ok(true) => {}
        }
        match stdout.read(&mut chunk) {
            Ok(0) => {
                err_msg = Some("camera stream ended unexpectedly".to_owned());
                break;
            }
            Ok(n) => {
                buf.extend_from_slice(&chunk[..n]);
                let frames = extract_jpeg_frames(&mut buf);
                if let Some(last) = frames.into_iter().last()
                    && let Ok(mut st) = lock.lock()
                {
                    last_frame = Instant::now();
                    st.next_seq += 1;
                    let seq = st.next_seq;
                    st.latest = Some((seq, Instant::now(), Arc::new(last)));
                    st.last_error = None;
                    cvar.notify_all();
                }
            }
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => {
                err_msg = Some(format!("camera read error: {e}"));
                break;
            }
        }
    }

    drop(stdout);
    camera_source::stop(&mut child);
    log::info("camera", &format!("stopped idle MJPEG stream on {dev}"));
    if let Ok(mut st) = lock.lock() {
        st.worker_active = false;
        st.latest = None;
        if st.force_stop {
            st.force_stop = false;
            err_msg = None;
        }
        if let Some(msg) = err_msg {
            st.errors_total += 1;
            st.last_error = Some(msg);
        }
        cvar.notify_all();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::BufRead;

    fn crc8(bytes: &[u8]) -> u8 {
        let mut crc = 0u8;
        for &byte in bytes {
            crc ^= byte;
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

    fn synthetic_ld19() -> Vec<u8> {
        let mut out = Vec::new();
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
                    pkt[pos..pos + 2].copy_from_slice(&1100u16.to_le_bytes());
                    pkt[pos + 2] = 200;
                }
                pkt[42..44].copy_from_slice(&((end_deg * 100.0).round() as u16).to_le_bytes());
                pkt[44..46].copy_from_slice(&((turn * 100 + step) as u16).to_le_bytes());
                pkt[46] = crc8(&pkt[..46]);
                out.extend_from_slice(&pkt);
            }
        }
        out
    }

    fn http_get(addr: std::net::SocketAddr, path: &str) -> String {
        let mut s = TcpStream::connect(addr).unwrap();
        let _ = s.set_read_timeout(Some(Duration::from_secs(2)));
        write!(s, "GET {path} HTTP/1.1\r\nHost: localhost\r\n\r\n").unwrap();
        let mut resp = String::new();
        s.read_to_string(&mut resp).unwrap();
        resp
    }

    fn http_post(addr: std::net::SocketAddr, path: &str, body: &str) -> String {
        let mut s = TcpStream::connect(addr).unwrap();
        let _ = s.set_read_timeout(Some(Duration::from_secs(2)));
        write!(
            s,
            "POST {path} HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",
            body.len()
        )
        .unwrap();
        let mut resp = String::new();
        s.read_to_string(&mut resp).unwrap();
        resp
    }

    #[test]
    fn v7_reports_progress_and_rejects_partial_or_invalid_telemetry() {
        let v = json!({"T":1001,"fw":7,"L":0,"R":0,"odl":0,"odr":0,"gz":-10,"v":1194,
                       "stall":2,"stalls":3,"rec_l":4,"rec_r":5});
        let line = v.to_string();
        assert!(crate::parse_esp32_telemetry(&line, 100).is_some());
        let diag = serde_json::to_value(parse_esp32_diag(&line).unwrap()).unwrap();
        assert_eq!(diag["stall_mask"], 2);
        assert_eq!(diag["stalls_total"], 3);
        assert_eq!(diag["recoveries_left"], 4);
        assert_eq!(diag["recoveries_right"], 5);
        for (key, bad) in [
            ("stall", json!(4)),
            ("stalls", json!(-1)),
            ("rec_l", Value::Null),
            ("rec_r", json!(1u64 << 32)),
        ] {
            let mut damaged = v.clone();
            damaged[key] = bad;
            assert!(crate::parse_esp32_telemetry(&damaged.to_string(), 150).is_none());
            damaged.as_object_mut().unwrap().remove(key);
            assert!(crate::parse_esp32_telemetry(&damaged.to_string(), 150).is_none());
        }
    }

    #[test]
    fn v6_module_zero_reports_wheels_gyro_and_numeric_overflow_together() {
        for ovf in [0, 1] {
            let line = json!({
                "T":1001, "fw":6, "ms":1050, "seq":20, "gn":58, "gzs":-165,
                "L":0.10, "R":0.12, "gz":-12, "el":-188, "er":123,
                "odl":-2, "odr":1, "v":1180, "ma":650, "mw":7670, "ovf":ovf,
                "dt":10124, "miss":0,
            })
            .to_string();
            let Some(StreamEvent::Telemetry {
                el_ticks,
                er_ticks,
                raw_esp32: Some(raw),
                ..
            }) = crate::parse_esp32_telemetry(&line, 3000)
            else {
                panic!("missing module-zero telemetry");
            };
            assert_eq!((el_ticks, er_ticks), (Some(-188), Some(123)));
            let diag = parse_esp32_diag(&raw).unwrap();
            assert_eq!(diag.fw, Some(6));
            assert_eq!(diag.esp32_gyro_samples, Some(58));
            assert_eq!(diag.ina219_overflow, Some(ovf == 1));
            assert_eq!(diag.ctrl_missed_deadlines, Some(0));
        }
    }

    #[test]
    fn read_only_daemon_rejects_motion_posts_with_403() {
        let tcp_l = TcpListener::bind("127.0.0.1:0").unwrap();
        let tcp_addr = tcp_l.local_addr().unwrap();
        let http_l = TcpListener::bind("127.0.0.1:0").unwrap();
        let http_addr = http_l.local_addr().unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);

        let cfg = DaemonConfig {
            listen_addr: tcp_addr.to_string(),
            http_addr: Some(http_addr.to_string()),
            lidar_dev: String::new(),
            uart_dev: None,
            camera_dev: None,
            replay_bytes: Some(synthetic_ld19()),
            status_interval_secs: 0,
            enable_motion: false,
            ..DaemonConfig::default()
        };
        let handle = thread::spawn(move || {
            run_daemon_with_listeners(cfg, tcp_l, Some(http_l), stop_bg).unwrap();
        });

        thread::sleep(Duration::from_millis(80));
        let motion = http_get(http_addr, "/motion");
        assert!(motion.starts_with("HTTP/1.1 200 OK"), "{motion}");
        assert!(motion.contains("\"motion_enabled\": false"), "{motion}");

        assert!(
            http_post(http_addr, "/step", r#"{"move":"pivot:45"}"#)
                .starts_with("HTTP/1.1 403 Forbidden")
        );
        assert!(
            http_post(http_addr, "/drive", r#"{"v_mps":0.10,"omega_rps":0.0}"#)
                .starts_with("HTTP/1.1 403 Forbidden")
        );
        assert!(
            http_post(http_addr, "/gimbal", r#"{"pan_deg":10,"tilt_deg":0}"#)
                .starts_with("HTTP/1.1 403 Forbidden")
        );
        assert!(http_post(http_addr, "/stop", "").starts_with("HTTP/1.1 200 OK"));

        stop.store(true, Ordering::Relaxed);
        handle.join().unwrap();
    }

    #[test]
    fn stage2_motion_http_exercises_gimbal_drive_lease_step_stop_and_trace() {
        let tcp_l = TcpListener::bind("127.0.0.1:0").unwrap();
        let tcp_addr = tcp_l.local_addr().unwrap();
        let http_l = TcpListener::bind("127.0.0.1:0").unwrap();
        let http_addr = http_l.local_addr().unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);

        let cfg = DaemonConfig {
            listen_addr: tcp_addr.to_string(),
            http_addr: Some(http_addr.to_string()),
            lidar_dev: String::new(),
            uart_dev: None,
            camera_dev: None,
            replay_bytes: Some(synthetic_ld19()),
            status_interval_secs: 0,
            enable_motion: true,
            ..DaemonConfig::default()
        };
        let handle = thread::spawn(move || {
            run_daemon_with_listeners(cfg, tcp_l, Some(http_l), stop_bg).unwrap();
        });

        let mut client = io::BufReader::new(TcpStream::connect(tcp_addr).unwrap());
        let _ = client
            .get_ref()
            .set_read_timeout(Some(Duration::from_secs(2)));
        // Wait for at least one scan + telemetry tick in replay mode.
        thread::sleep(Duration::from_millis(120));

        let motion = http_get(http_addr, "/motion");
        assert!(motion.starts_with("HTTP/1.1 200 OK"), "{motion}");
        assert!(motion.contains("\"motion_enabled\": true"), "{motion}");
        assert!(motion.contains("\"mode\": \"idle\""), "{motion}");
        assert!(motion.contains("\"reflex_veto\": false"), "{motion}");

        // Gimbal control + centering works even while tether_state is unknown.
        let g1 = http_post(http_addr, "/gimbal", r#"{"pan_deg":25,"tilt_deg":-10}"#);
        assert!(g1.starts_with("HTTP/1.1 200 OK"), "{g1}");
        assert!(g1.contains("\"pan_deg\":25.0"), "{g1}");
        let g2 = http_post(http_addr, "/gimbal", r#"{"center":true}"#);
        assert!(g2.starts_with("HTTP/1.1 200 OK"), "{g2}");
        assert!(g2.contains("\"pan_deg\":0.0"), "{g2}");

        // Wheel motion is blocked with 409 Conflict until tether is explicitly disconnected.
        let blocked_drive = http_post(
            http_addr,
            "/drive",
            r#"{"v_mps":0.12,"omega_rps":0.0,"lease_ms":120}"#,
        );
        assert!(
            blocked_drive.starts_with("HTTP/1.1 409 Conflict"),
            "{blocked_drive}"
        );
        let blocked_step = http_post(http_addr, "/step", r#"{"move":"pivot:45"}"#);
        assert!(
            blocked_step.starts_with("HTTP/1.1 409 Conflict"),
            "{blocked_step}"
        );

        let heading_path =
            r#"{"waypoints":[{"dx_m":0.20,"dy_m":0},{"dx_m":0.4,"dy_m":0}],"final_heading_deg":0}"#;
        let blocked_path = http_post(http_addr, "/path", heading_path);
        assert!(
            blocked_path.starts_with("HTTP/1.1 409 Conflict")
                && blocked_path.contains("tether_state"),
            "{blocked_path}"
        );

        // Operator confirms cord is disconnected -> wheel commands now succeed.
        let tether_ok = http_post(http_addr, "/tether", r#"{"state":"disconnected"}"#);
        assert!(tether_ok.starts_with("HTTP/1.1 200 OK"), "{tether_ok}");
        assert!(
            tether_ok.contains("\"tether_state\":\"disconnected\""),
            "{tether_ok}"
        );

        // Reverse rejected without allow_reverse=true.
        let bad_rev = http_post(http_addr, "/drive", r#"{"v_mps":-0.05,"omega_rps":0.0}"#);
        assert!(bad_rev.starts_with("HTTP/1.1 400 Bad Request"), "{bad_rev}");

        // Leased forward arc starts and expires cleanly after lease_ms.
        let drv = http_post(
            http_addr,
            "/drive",
            r#"{"v_mps":0.12,"omega_rps":0.4,"lease_ms":120}"#,
        );
        assert!(drv.starts_with("HTTP/1.1 200 OK"), "{drv}");
        assert!(drv.contains("\"mode\":\"drive\""), "{drv}");
        thread::sleep(Duration::from_millis(200));
        let after_lease = http_get(http_addr, "/motion");
        assert!(after_lease.contains("\"mode\": \"idle\""), "{after_lease}");
        assert!(
            after_lease.contains("\"last_stop_reason\": \"lease_expired\""),
            "{after_lease}"
        );

        // Bounded step starts (202), operator /stop halts & settles, broadcasts StreamEvent::Motion,
        // and populates GET /motion/last-trace.
        let step_resp = http_post(http_addr, "/step", r#"{"move":"pivot:45"}"#);
        assert!(
            step_resp.starts_with("HTTP/1.1 202 Accepted"),
            "{step_resp}"
        );
        thread::sleep(Duration::from_millis(70));
        let stop_resp = http_post(http_addr, "/stop", "");
        assert!(stop_resp.starts_with("HTTP/1.1 200 OK"), "{stop_resp}");

        let mut saw_motion_event = false;
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline {
            let mut line = String::new();
            if client.read_line(&mut line).unwrap_or(0) == 0 {
                break;
            }
            if let Ok(StreamEvent::Motion { step, .. }) = serde_json::from_str(line.trim()) {
                assert_eq!(step.move_spec, "pivot:45");
                assert_eq!(step.stop_reason, StopReason::OperatorStop);
                assert!(step.settled_at_rest);
                saw_motion_event = true;
                break;
            }
        }
        assert!(saw_motion_event, "expected StreamEvent::Motion broadcast");

        let trace = http_get(http_addr, "/motion/last-trace");
        assert!(trace.starts_with("HTTP/1.1 200 OK"), "{trace}");
        assert!(
            trace.contains("\"stop_reason\":\"operator_stop\""),
            "{trace}"
        );

        // Unknown / misspelled fields must be rejected with 400 rather than defaulting to replace.
        let typo_resp = http_post(
            http_addr,
            "/path/queue",
            r#"{"mod":"append","leaseMs":500,"waypoints":[{"dx_m":0.22,"dy_m":0.0}]}"#,
        );
        assert!(
            typo_resp.starts_with("HTTP/1.1 400 Bad Request"),
            "unknown JSON fields must fail with 400, got {typo_resp}"
        );

        // Single-waypoint POST /path/queue preserves Path representation, keeps lease_ms,
        // enforces expected_step_id, and supports append/splice/renew + clean /stop!
        let path_resp = http_post(
            http_addr,
            "/path/queue",
            r#"{"waypoints":[{"dx_m":0.40,"dy_m":0.0}],"lease_ms":2500}"#,
        );
        assert!(
            path_resp.starts_with("HTTP/1.1 202 Accepted"),
            "{path_resp}"
        );
        assert!(path_resp.contains("path:1("), "{path_resp}");
        assert!(
            path_resp.contains("\"path_lease_remaining_ms\":"),
            "{path_resp}"
        );

        let wrong_id_resp = http_post(
            http_addr,
            "/path/queue",
            r#"{"mode":"renew","lease_ms":2500,"expected_step_id":999}"#,
        );
        assert!(
            wrong_id_resp.starts_with("HTTP/1.1 409 Conflict"),
            "mismatched expected_step_id must fail with 409, got {wrong_id_resp}"
        );

        let append_resp = http_post(
            http_addr,
            "/path/queue",
            r#"{"mode":"append","waypoints":[{"dx_m":0.24,"dy_m":-0.08}],"lease_ms":2500,"expected_step_id":2}"#,
        );
        assert!(
            append_resp.starts_with("HTTP/1.1 200 OK"),
            "expected 200 OK for in-flight append, got {append_resp}"
        );
        assert!(append_resp.contains("\"splices\":1"), "{append_resp}");
        assert!(
            append_resp.contains("\"waypoints_remaining\":2"),
            "{append_resp}"
        );

        let splice_resp = http_post(
            http_addr,
            "/path/queue",
            r#"{"mode":"splice","world_waypoints":[{"x_m":0.0,"y_m":0.28},{"x_m":0.12,"y_m":0.52}],"final_heading_deg":20,"lease_ms":2500,"expected_step_id":2}"#,
        );
        assert!(
            splice_resp.starts_with("HTTP/1.1 200 OK"),
            "expected 200 OK for world-frame splice, got {splice_resp}"
        );
        assert!(splice_resp.contains("\"splices\":2"), "{splice_resp}");

        let renew_resp = http_post(
            http_addr,
            "/path/queue",
            r#"{"mode":"renew","lease_ms":2500,"expected_step_id":2}"#,
        );
        assert!(
            renew_resp.starts_with("HTTP/1.1 200 OK"),
            "expected 200 OK for lease renew, got {renew_resp}"
        );

        assert!(splice_resp.contains("@+20deg"), "{splice_resp}");
        assert!(renew_resp.contains("@+20deg"), "{renew_resp}");

        let motion_q = http_get(http_addr, "/motion");
        assert!(
            motion_q.contains("\"path_waypoints_remaining\": 2"),
            "{motion_q}"
        );
        assert!(motion_q.contains("\"path_splices\": 2"), "{motion_q}");
        assert!(
            motion_q.contains("\"path_lease_remaining_ms\":"),
            "{motion_q}"
        );

        thread::sleep(Duration::from_millis(60));
        let stop_path = http_post(http_addr, "/stop", "");
        assert!(stop_path.starts_with("HTTP/1.1 200 OK"), "{stop_path}");
        // /stop returns at the zero command. The next step must wait for
        // verified rest, including in replay mode.
        let wait_for_idle = || {
            let until = Instant::now() + Duration::from_secs(2);
            while !http_get(http_addr, "/motion").contains("\"mode\": \"idle\"") {
                assert!(Instant::now() < until, "path did not finish settling");
                thread::sleep(Duration::from_millis(20));
            }
        };
        wait_for_idle();
        let append_idle = http_post(
            http_addr,
            "/path/queue",
            r#"{"mode":"append","waypoints":[{"dx_m":0.20,"dy_m":0.0}]}"#,
        );
        assert!(
            append_idle.starts_with("HTTP/1.1 409 Conflict"),
            "append while idle must return 409, got {append_idle}"
        );

        let invalid_heading = http_post(
            http_addr,
            "/path",
            r#"{"waypoints":[{"dx_m":0.20,"dy_m":0},{"dx_m":0.4,"dy_m":0}],"final_heading_deg":181}"#,
        );
        assert!(
            invalid_heading.starts_with("HTTP/1.1 400"),
            "{invalid_heading}"
        );
        let with_heading = http_post(http_addr, "/path", heading_path);
        assert!(
            with_heading.starts_with("HTTP/1.1 202") && with_heading.contains("@+0deg"),
            "{with_heading}"
        );
        assert!(http_post(http_addr, "/stop", "").starts_with("HTTP/1.1 200"));

        wait_for_idle();

        // Spatial world endpoints (/lidar/sectors, /map, /viewpoints, /landmarks) work live,
        // and pinning a below-LiDAR `low_obstacle` landmark blocks forward /drive with 409!
        let sectors = http_get(http_addr, "/lidar/sectors");
        assert!(sectors.starts_with("HTTP/1.1 200 OK"), "{sectors}");
        assert!(sectors.contains("\"bearing_deg\": 0"), "{sectors}");

        let map_json = http_get(http_addr, "/map");
        assert!(map_json.starts_with("HTTP/1.1 200 OK"), "{map_json}");
        assert!(map_json.contains("\"known_free_m2\""), "{map_json}");

        let vps = http_get(http_addr, "/viewpoints");
        assert!(vps.starts_with("HTTP/1.1 200 OK"), "{vps}");
        assert!(vps.contains("\"viewpoints\""), "{vps}");

        let pin = http_post(
            http_addr,
            "/landmarks",
            r#"{"name":"ldrobot_box","dx_m":0.28,"dy_m":0.0,"kind":"low_obstacle","radius_m":0.08,"low_obstacle":true}"#,
        );
        assert!(pin.starts_with("HTTP/1.1 200 OK"), "{pin}");
        let vetoed = http_post(
            http_addr,
            "/drive",
            r#"{"v_mps":0.14,"omega_rps":0.0,"lease_ms":150}"#,
        );
        assert!(
            vetoed.starts_with("HTTP/1.1 409 Conflict") && vetoed.contains("virtual margin="),
            "expected visual low-obstacle veto mentioning virtual margin, got {vetoed}"
        );

        // Pi-side clearance-centered planner: POST /goto routes around `ldrobot_box`,
        // rejects unreachable goals with 409, and POST /orbit plans a continuous 360° ring.
        let goto_dry = http_post(
            http_addr,
            "/goto",
            r#"{"x_m":0.0,"y_m":0.75,"dry_run":true}"#,
        );
        assert!(
            goto_dry.starts_with("HTTP/1.1 200 OK"),
            "expected dry-run goto route around box, got {goto_dry}"
        );
        assert!(goto_dry.contains("\"dry_run\":true"), "{goto_dry}");
        assert!(goto_dry.contains("\"min_clearance_m\":"), "{goto_dry}");

        let goto_unreachable = http_post(
            http_addr,
            "/goto",
            r#"{"x_m":0.0,"y_m":3.6,"dry_run":true}"#,
        );
        assert!(
            goto_unreachable.starts_with("HTTP/1.1 409 Conflict"),
            "unreachable goal must return 409, got {goto_unreachable}"
        );

        let goto_live = http_post(http_addr, "/goto", r#"{"x_m":0.0,"y_m":0.75}"#);
        assert!(
            goto_live.starts_with("HTTP/1.1 202 Accepted"),
            "expected live POST /goto to launch step, got {goto_live}"
        );
        thread::sleep(Duration::from_millis(60));
        let stop_goto = http_post(http_addr, "/stop", "");
        assert!(stop_goto.starts_with("HTTP/1.1 200 OK"), "{stop_goto}");

        let pin_pylon = http_post(
            http_addr,
            "/landmarks",
            r#"{"name":"bottle_pylon","x_m":0.42,"y_m":0.0,"kind":"pylon","radius_m":0.032,"low_obstacle":true}"#,
        );
        assert!(pin_pylon.starts_with("HTTP/1.1 200 OK"), "{pin_pylon}");
        let orbit_dry = http_post(
            http_addr,
            "/orbit",
            r#"{"landmark":"bottle_pylon","radius_m":0.30,"clockwise":true,"dry_run":true}"#,
        );
        assert!(
            orbit_dry.starts_with("HTTP/1.1 200 OK"),
            "expected dry-run orbit around bottle_pylon, got {orbit_dry}"
        );
        assert!(orbit_dry.contains("\"move\":\"path:"), "{orbit_dry}");

        assert!(g1.contains("\"estimated_settle_ms\":"), "{g1}");
        assert!(trace.contains("\"settled_at_rest\":true"), "{trace}");

        let metrics = http_get(http_addr, "/metrics");
        assert!(metrics.contains("mouse_motion_enabled 1"), "{metrics}");
        assert!(
            metrics.contains("mouse_forward_clearance_meters 1.100"),
            "{metrics}"
        );

        let lm_list = http_get(http_addr, "/landmarks");
        assert!(lm_list.starts_with("HTTP/1.1 200 OK"), "{lm_list}");
        assert!(lm_list.contains("\"tracked_low_obstacles\""), "{lm_list}");

        let status_body = http_get(http_addr, "/status");
        assert!(status_body.starts_with("HTTP/1.1 200 OK"), "{status_body}");
        assert!(
            status_body.contains("\"low_points_body_m\"")
                && status_body.contains("\"drop_points_body_m\""),
            "{status_body}"
        );

        stop.store(true, Ordering::Relaxed);
        drop(client);
        handle.join().unwrap();
    }

    #[test]
    fn extracts_mjpeg_frames_across_arbitrary_chunk_boundaries() {
        let f1 = vec![0xff, 0xd8, 0xff, 0xe0, 0x01, 0x02, 0xff, 0xd9];
        let f2 = vec![0xff, 0xd8, 0xff, 0xdb, 0xaa, 0xbb, 0xcc, 0xff, 0xd9];
        let mut wire = vec![0x00, 0x11, 0xff]; // leading junk ending in 0xff
        wire.extend_from_slice(&f1);
        wire.extend_from_slice(&f2);

        let mut buf = Vec::new();
        let mut got = Vec::new();
        for ch in wire.chunks(3) {
            buf.extend_from_slice(ch);
            got.extend(extract_jpeg_frames(&mut buf));
        }
        assert_eq!(got, vec![f1, f2]);
        assert!(buf.is_empty());
    }

    #[test]
    fn persistent_daemon_fans_out_to_multiple_clients_and_serves_http_status_and_metrics() {
        let tcp_l = TcpListener::bind("127.0.0.1:0").unwrap();
        let tcp_addr = tcp_l.local_addr().unwrap();
        let http_l = TcpListener::bind("127.0.0.1:0").unwrap();
        let http_addr = http_l.local_addr().unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);

        let cfg = DaemonConfig {
            listen_addr: tcp_addr.to_string(),
            http_addr: Some(http_addr.to_string()),
            lidar_dev: String::new(),
            uart_dev: None,
            camera_dev: None,
            replay_bytes: Some(synthetic_ld19()),
            status_interval_secs: 0,
            enable_motion: false,
            ..DaemonConfig::default()
        };
        let handle = thread::spawn(move || {
            run_daemon_with_listeners(cfg, tcp_l, Some(http_l), stop_bg).unwrap();
        });

        // Connect two concurrent TCP stream clients and verify both receive Hello + Scan + Telemetry.
        let mut c1 = io::BufReader::new(TcpStream::connect(tcp_addr).unwrap());
        let mut c2 = io::BufReader::new(TcpStream::connect(tcp_addr).unwrap());
        for client in [&mut c1, &mut c2] {
            let mut saw_hello = false;
            let mut saw_scan = false;
            let mut saw_power = false;
            for _ in 0..8 {
                let mut line = String::new();
                client.read_line(&mut line).unwrap();
                let ev: StreamEvent = serde_json::from_str(line.trim()).unwrap();
                match ev {
                    StreamEvent::Hello { .. } => saw_hello = true,
                    StreamEvent::Scan { perception, .. } => {
                        let est = perception.expect("daemon sends authoritative scan decision");
                        assert!(est.cursor > 0);
                        assert_eq!(est.map_epoch, 0);
                        assert!(est.map_revision > 0);
                        saw_scan = true;
                    }
                    StreamEvent::Power { .. } => saw_power = true,
                    _ => {}
                }
                if saw_hello && saw_scan && saw_power {
                    break;
                }
            }
            assert!(saw_hello && saw_scan && saw_power);
        }

        // Verify HTTP /health, /status, /events, /metrics, and /snapshot.jpg (503 when camera=None).
        let health = http_get(http_addr, "/health");
        assert!(health.starts_with("HTTP/1.1 200 OK"), "{health}");
        assert!(health.contains("\"ok\":true"), "{health}");
        assert!(
            health.contains("\"battery_remaining_to_low_minutes\":"),
            "{health}"
        );

        let status = http_get(http_addr, "/status");
        assert!(status.contains("\"scans_total\""), "{status}");
        assert!(status.contains("\"power\""), "{status}");

        let response = http_get(http_addr, "/perception");
        assert!(response.starts_with("HTTP/1.1 200 OK"));
        let report: Value =
            serde_json::from_str(response.split_once("\r\n\r\n").unwrap().1).unwrap();
        assert_eq!(report["schema"], "mouse.perception.v1");
        assert_eq!(report["source"], "replay");
        assert!(report.get("terrain").is_none());
        let depth = http_get(http_addr, "/terrain");
        let depth: Value = serde_json::from_str(depth.split_once("\r\n\r\n").unwrap().1).unwrap();
        assert_eq!(depth["schema"], "mouse.terrain.v1");
        assert_eq!(depth["summary"]["reason"], "depth sensor disabled");
        assert!(depth["observation"].is_null());
        assert!(report["map_revision"].as_u64().unwrap() > 0);
        assert_eq!(report["sectors"].as_array().unwrap().len(), 24);
        assert_eq!(report["wheels"]["el_ticks"], 0);
        assert_eq!(report["imu"]["gyro_z_raw"], 0);
        let sensors = report["sensors"].as_array().unwrap();
        assert_eq!(sensors.len(), 3);
        for sensor in sensors {
            assert!(sensor["cursor"].as_u64().unwrap() <= report["cursor"].as_u64().unwrap());
            assert_eq!(
                sensor["age_ms"].as_u64().unwrap()
                    + sensor["stamp"]["captured_ms"].as_u64().unwrap(),
                report["decision_ms"].as_u64().unwrap()
            );
        }

        let events = http_get(http_addr, "/events");
        assert!(events.contains("\"boot\""), "{events}");

        let metrics = http_get(http_addr, "/metrics");
        assert!(metrics.contains("mouse_battery_volts 11.400"), "{metrics}");
        assert!(
            metrics.contains("mouse_battery_remaining_to_low_wh "),
            "{metrics}"
        );
        assert!(
            metrics.contains("mouse_battery_remaining_to_low_minutes "),
            "{metrics}"
        );
        assert!(metrics.contains("mouse_connected_clients 2"), "{metrics}");
        assert!(
            metrics.contains("mouse_power_events_total{kind=\"boot\"} 1"),
            "{metrics}"
        );
        assert!(
            metrics.contains("mouse_odometer_cm{wheel=\"left\"} 0.0"),
            "{metrics}"
        );
        assert!(metrics.contains("mouse_host_cpu_usage_ratio "), "{metrics}");
        assert!(
            metrics.contains("mouse_host_memory_used_bytes "),
            "{metrics}"
        );

        let snap = http_get(http_addr, "/snapshot.jpg");
        assert!(snap.starts_with("HTTP/1.1 503"), "{snap}");

        // Verify /chat POST + GET, /logs?kind=daemon|power|chat, and ?since= filtering.
        let chat_post = http_post(
            http_addr,
            "/chat",
            r#"{"source":"desktop","model":"test-vlm","mission":"Are you charging?","answer":"I cannot directly tell.","scene_summary":"hallway","latency_ms":420}"#,
        );
        assert!(chat_post.starts_with("HTTP/1.1 200 OK"), "{chat_post}");
        assert!(chat_post.contains("\"seq\":1"), "{chat_post}");

        let chat_get = http_get(http_addr, "/chat?limit=10");
        assert!(chat_get.starts_with("HTTP/1.1 200 OK"), "{chat_get}");
        assert!(chat_get.contains("Are you charging?"), "{chat_get}");
        assert!(chat_get.contains("I cannot directly tell."), "{chat_get}");

        let chat_since = http_get(http_addr, "/chat?since=1");
        assert!(chat_since.contains("\"entries\": []"), "{chat_since}");

        let logs_daemon = http_get(http_addr, "/logs?kind=daemon&limit=100");
        assert!(logs_daemon.starts_with("HTTP/1.1 200 OK"), "{logs_daemon}");
        assert!(
            logs_daemon.contains("\"subsystem\": \"chat\""),
            "{logs_daemon}"
        );

        let logs_power = http_get(http_addr, "/logs?kind=power&limit=20");
        assert!(logs_power.starts_with("HTTP/1.1 200 OK"), "{logs_power}");
        assert!(logs_power.contains("\"kind\": \"boot\""), "{logs_power}");

        let devices = http_get(http_addr, "/devices");
        assert!(devices.starts_with("HTTP/1.1 200 OK"), "{devices}");
        assert!(devices.contains("\"healthy\": true"), "{devices}");
        assert!(devices.contains("\"subsystem\": \"lidar\""), "{devices}");
        assert!(devices.contains("\"subsystem\": \"camera\""), "{devices}");

        stop.store(true, Ordering::Relaxed);
        drop(c1);
        drop(c2);
        handle.join().unwrap();
    }

    #[test]
    fn oled_formatting_and_safe_shutdown_hook_stop_motion_and_alert_oled() {
        let normal = MotionSupervisor::format_oled_lines(&OledStatus {
            v_volts: Some(11.62),
            soc_pct: Some(58.0),
            remaining_minutes: Some(85.0),
            power_state: "discharging",
            battery_level: "ok",
            tether_state: "disconnected",
            power_w: Some(6.4),
            ipv4: Some("10.0.0.42"),
            wifi_rssi_dbm: Some(-48.0),
            cpu_temp_c: Some(46.2),
            fw_ver: Some(5),
            critical_shutdown_in_s: None,
            standby: false,
            standby_shift_step: 0,
            charge_alert_reached: false,
        });
        assert_eq!(normal.len(), 4);
        assert!(normal[0].contains("58% 11.62V 1h25m"), "{}", normal[0]);
        assert!(normal[1].contains("6.4W ARMED"), "{}", normal[1]);
        assert!(normal[2].contains("10.0.0.42 -48"), "{}", normal[2]);
        assert!(normal[3].contains("fw:v5 46C READY"), "{}", normal[3]);

        let nap = MotionSupervisor::format_oled_lines(&OledStatus {
            v_volts: Some(11.62),
            soc_pct: Some(58.0),
            remaining_minutes: Some(85.0),
            power_state: "discharging",
            battery_level: "ok",
            tether_state: "disconnected",
            power_w: Some(4.1),
            ipv4: Some("10.0.0.42"),
            wifi_rssi_dbm: Some(-48.0),
            cpu_temp_c: Some(42.0),
            fw_ver: Some(5),
            critical_shutdown_in_s: None,
            standby: true,
            standby_shift_step: 0,
            charge_alert_reached: false,
        });
        assert_eq!(nap.len(), 4);
        assert!(nap[0].contains("MOUSE STANDBY"), "{}", nap[0]);
        assert!(nap[1].contains("58% 11.62V NAP"), "{}", nap[1]);
        assert!(nap[2].contains("\"Text\":\"\""), "{}", nap[2]);
        assert!(nap[3].contains("\"Text\":\"\""), "{}", nap[3]);

        let crit = MotionSupervisor::format_oled_lines(&OledStatus {
            v_volts: Some(9.95),
            soc_pct: Some(1.0),
            remaining_minutes: Some(0.0),
            power_state: "discharging",
            battery_level: "critical",
            tether_state: "disconnected",
            power_w: Some(6.0),
            ipv4: Some("10.0.0.42"),
            wifi_rssi_dbm: Some(-48.0),
            cpu_temp_c: Some(46.0),
            fw_ver: Some(5),
            critical_shutdown_in_s: Some(12),
            standby: false,
            standby_shift_step: 0,
            charge_alert_reached: false,
        });
        assert!(crit[0].contains("CRITICAL BATT"), "{}", crit[0]);
        assert!(crit[2].contains("POWEROFF IN 12s"), "{}", crit[2]);

        // Exercise HubState GPIO tether polling + critical-battery safe shutdown callback.
        let dir = std::env::temp_dir().join(format!("mouse-daemon-safety-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let gpio_file = dir.join("tether_pin");
        std::fs::write(&gpio_file, "0\n").unwrap(); // disconnected (active-high)

        let (uart_tx, uart_rx) = mpsc::sync_channel::<String>(32);
        let started_at = Instant::now() - Duration::from_secs(120);
        let mut hub = HubState::new(
            "replay".to_owned(),
            started_at,
            None,
            Some(dir.join("power_state.json")),
            5, // 5 s sustained critical threshold
            Some(gpio_file.clone()),
            false,
            None,
            true,
            Some(uart_tx.clone()),
        );
        assert_eq!(hub.power.snapshot().tether_state, TetherState::Disconnected);
        assert_eq!(hub.power.snapshot().tether_source, "gpio_switch");

        let fired = Arc::new(Mutex::new(Vec::<String>::new()));
        let fired_cb = Arc::clone(&fired);
        let attempts = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let attempts_cb = Arc::clone(&attempts);
        hub.on_safe_shutdown = Some(Arc::new(move |detail: &str| {
            let n = attempts_cb.fetch_add(1, Ordering::Relaxed) + 1;
            fired_cb.lock().unwrap().push(detail.to_owned());
            if n == 1 {
                Err("simulated poweroff exit 1".to_owned())
            } else {
                Ok(())
            }
        }));

        // Start a step while GPIO reports disconnected, then unlink the GPIO file -> must fail safe
        // to Unknown (gpio_switch_error) and immediately halt the active step with TetherBlocked.
        let base_ms = hub.mono_ms();
        hub.observe_event(StreamEvent::Telemetry {
            mono_ms: base_ms,
            v_volts: 11.80,
            pan_deg: Some(0.0),
            tilt_deg: Some(0.0),
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            l_mps: 0.0,
            r_mps: 0.0,
            gz_raw: 0,
            raw_esp32: Some(
                "{\"T\":1001,\"L\":0,\"R\":0,\"v\":1180,\"fw\":5,\"ms\":30000}\r\n".to_owned(),
            ),
        });
        let (_sid, start_out) = hub
            .motion
            .start_step(base_ms, StepMove::parse_spec("pivot:45").unwrap())
            .unwrap();
        hub.apply_motion_outputs(base_ms, start_out);
        assert!(!hub.motion.is_idle());

        let _ = std::fs::remove_file(&gpio_file);
        hub.poll_platform_safety();
        assert_eq!(hub.power.snapshot().tether_state, TetherState::Unknown);
        assert_eq!(hub.power.snapshot().tether_source, "gpio_switch_error");
        assert_eq!(
            hub.motion.status(hub.mono_ms()).last_stop_reason,
            Some(StopReason::TetherBlocked)
        );
        // Complete settle with 5 quiet samples, then restore GPIO = "0" (disconnected).
        for i in 1..=6u64 {
            let t = hub.mono_ms() + i * 50;
            hub.observe_event(StreamEvent::Telemetry {
                mono_ms: t,
                v_volts: 11.80,
                pan_deg: Some(0.0),
                tilt_deg: Some(0.0),
                odl_cm: 0.0,
                odr_cm: 0.0,
                el_ticks: Some(0),
                er_ticks: Some(0),
                l_mps: 0.0,
                r_mps: 0.0,
                gz_raw: 0,
                raw_esp32: Some(format!(
                    "{{\"T\":1001,\"L\":0,\"R\":0,\"v\":1180,\"fw\":5,\"ms\":{}}}\r\n",
                    30_000 + i * 50
                )),
            });
        }
        assert!(hub.motion.is_idle());

        // Start another step, then inject an ESP32 millis() backstep -> must immediately abort to
        // idle (Esp32Reset), re-queue ESP32_INIT_COMMANDS (including T=136), and block new steps
        // until 2 fresh telemetry frames arrive.
        std::fs::write(&gpio_file, "0\n").unwrap();
        hub.refresh_tether_gpio(true);
        let t_step2 = hub.mono_ms();
        let (_sid2, out2) = hub
            .motion
            .start_step(t_step2, StepMove::parse_spec("pivot:45").unwrap())
            .unwrap();
        hub.apply_motion_outputs(t_step2, out2);
        while uart_rx.try_recv().is_ok() {}
        hub.observe_event(StreamEvent::Telemetry {
            mono_ms: t_step2 + 50,
            v_volts: 11.80,
            pan_deg: Some(0.0),
            tilt_deg: Some(0.0),
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            l_mps: 0.0,
            r_mps: 0.0,
            gz_raw: 0,
            raw_esp32: Some(
                "{\"T\":1001,\"L\":0,\"R\":0,\"v\":1180,\"fw\":5,\"ms\":200}\r\n".to_owned(),
            ),
        });
        assert!(hub.motion.is_idle());
        assert_eq!(
            hub.motion.status(t_step2 + 50).last_stop_reason,
            Some(StopReason::Esp32Reset)
        );
        assert_eq!(hub.devices.esp32_reboots_total, 1);
        let mut reset_writes = Vec::new();
        while let Ok(l) = uart_rx.try_recv() {
            reset_writes.push(l);
        }
        assert!(
            reset_writes
                .iter()
                .any(|l| l.contains("\"T\":136,\"cmd\":300")),
            "ESP32 reset must re-send 300ms watchdog init: {reset_writes:?}"
        );
        assert!(
            hub.motion
                .start_step(t_step2 + 60, StepMove::parse_spec("pivot:45").unwrap())
                .is_err(),
            "motion must reject commands until fresh post-reset telemetry arrives"
        );

        // Feed fresh critical battery telemetry spanning > 5 s right up to `hub.mono_ms()` so
        // safe shutdown fires attempt #1 (which returns Err -> arms retry), then verify retry #2!
        let mut crit_hub = HubState::new(
            "replay".to_owned(),
            Instant::now() - Duration::from_secs(120),
            None,
            Some(dir.join("power_state.json")),
            5, // 5 s sustained critical threshold
            Some(gpio_file.clone()),
            false,
            None,
            true,
            Some(uart_tx),
        );
        crit_hub.on_safe_shutdown = hub.on_safe_shutdown.clone();
        let now_crit = crit_hub.mono_ms();
        for step in 0..=16u64 {
            let t = now_crit.saturating_sub(8_000) + step * 500;
            crit_hub.observe_event(StreamEvent::Telemetry {
                mono_ms: t,
                v_volts: 9.92,
                pan_deg: Some(0.0),
                tilt_deg: Some(0.0),
                odl_cm: 0.0,
                odr_cm: 0.0,
                el_ticks: Some(0),
                er_ticks: Some(0),
                l_mps: 0.0,
                r_mps: 0.0,
                gz_raw: 0,
                raw_esp32: None,
            });
        }
        crit_hub.poll_platform_safety();
        assert_eq!(
            fired.lock().unwrap().len(),
            1,
            "first safe shutdown attempt must fire"
        );
        assert!(
            crit_hub.power.snapshot().critical_shutdown_in_s.is_some(),
            "failed poweroff must arm a bounded retry countdown instead of latching at 0"
        );
        // Advance hub clock across the 15 s retry backoff with periodic fresh critical telemetry
        // (1 s cadence) so stale-telemetry guards remain satisfied -> attempt #2 succeeds!
        for _ in 0..=(crate::power::SAFE_SHUTDOWN_RETRY_SECS + 1) {
            crit_hub.started_at -= Duration::from_secs(1);
            let t_tick = crit_hub.mono_ms();
            crit_hub.observe_event(StreamEvent::Telemetry {
                mono_ms: t_tick,
                v_volts: 9.92,
                pan_deg: Some(0.0),
                tilt_deg: Some(0.0),
                odl_cm: 0.0,
                odr_cm: 0.0,
                el_ticks: Some(0),
                er_ticks: Some(0),
                l_mps: 0.0,
                r_mps: 0.0,
                gz_raw: 0,
                raw_esp32: None,
            });
            crit_hub.poll_platform_safety();
        }
        assert_eq!(
            fired.lock().unwrap().len(),
            2,
            "safe shutdown must retry after backoff while critical conditions persist"
        );
        // B2: Once critical shutdown fires, motion MUST remain blocked even if pack voltage
        // rebounds above the 10.25 V start floor during the 500 ms poweroff delay!
        let t_rebound = crit_hub.mono_ms() + 50;
        crit_hub.observe_event(StreamEvent::Telemetry {
            mono_ms: t_rebound,
            v_volts: 10.35,
            pan_deg: Some(0.0),
            tilt_deg: Some(0.0),
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            l_mps: 0.0,
            r_mps: 0.0,
            gz_raw: 0,
            raw_esp32: None,
        });
        assert_eq!(
            crit_hub.motion_block_reason_at(t_rebound).as_deref(),
            Some("host shutdown in progress"),
            "B2: critical shutdown must block motion even across post-stop voltage rebound"
        );
        let crit_hub = Arc::new(Mutex::new(crit_hub));
        let mut uart_lines = Vec::new();
        let dropped = drain_uart_outbox_with(&crit_hub, Some(&uart_rx), Instant::now(), |line| {
            uart_lines.push(line.to_owned());
            Ok(())
        });
        assert!(!dropped);
        let zero_pos = uart_lines
            .iter()
            .position(|l| l == ESP32_ZERO_CMD)
            .expect("safe shutdown must send ESP32 zero-stop");
        let oled_pos = uart_lines
            .iter()
            .position(|l| l.contains("CRITICAL BATT"))
            .expect("safe shutdown must write urgent OLED alert");
        assert!(
            zero_pos < oled_pos,
            "safe shutdown wheel zero must precede OLED alert: {uart_lines:?}"
        );
        assert!(dir.join("power_state.json").exists());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn one_shot_replan_starts_replacement_step_before_broadcasting_completion() {
        check_replan_handoff(false);
    }

    #[test]
    fn late_motor_stall_cancels_pending_replan_during_veto_settling() {
        check_replan_handoff(true);
    }

    fn check_replan_handoff(inject_stall: bool) {
        let (uart_tx, _uart_rx) = mpsc::sync_channel::<String>(64);
        let started_at = Instant::now() - Duration::from_secs(30);
        let mut hub = HubState::new(
            "replay".to_owned(),
            started_at,
            None,
            None,
            0,
            None,
            false,
            None,
            true,
            Some(uart_tx),
        );
        let base_ms = hub.mono_ms();
        let _ = hub.power.set_tether_state(
            TetherState::Disconnected,
            "operator",
            base_ms,
            now_unix_s(),
        );

        // Seed open 1.1 m room in Navigation + healthy stationary telemetry.
        let clear_scan = synthetic_ld19();
        for i in 0..3u64 {
            let t = base_ms + i * 20;
            hub.observe_event(StreamEvent::Telemetry {
                mono_ms: t,
                v_volts: 11.80,
                pan_deg: Some(0.0),
                tilt_deg: Some(0.0),
                odl_cm: 0.0,
                odr_cm: 0.0,
                el_ticks: Some(0),
                er_ticks: Some(0),
                l_mps: 0.0,
                r_mps: 0.0,
                gz_raw: 0,
                raw_esp32: None,
            });
            hub.observe_scan_raw(i + 1, t, 0, &clear_scan);
        }

        // Subscribe a stream client to inspect the exact broadcast event ordering.
        let (_cid, client_rx, _initial) = hub.add_client();

        // Start a forward step toward (0.0, 0.75) with 1-shot replan armed.
        let t_start = base_ms + 80;
        let (step1_id, start_out) = hub
            .motion
            .start_step(t_start, StepMove::parse_spec("forward:0.20").unwrap())
            .unwrap();
        assert_eq!(step1_id, 1);
        hub.pending_replan = Some(PendingReplan {
            step_id: step1_id,
            target: ReplanTarget::World {
                goal_world: [0.0, 0.75],
                standoff_m: 0.0,
            },
            remaining_attempts: 1,
        });
        hub.apply_motion_outputs(t_start, start_out);

        // Suddenly pin a low_obstacle directly ahead at (0.0, 0.28) so step #1 vetoes and settles,
        // while plenty of open room remains to route around it!
        hub.world
            .upsert_landmark(
                crate::world::LandmarkUpsert {
                    name: "box".to_owned(),
                    x_m: Some(0.0),
                    y_m: Some(0.28),
                    dx_m: None,
                    dy_m: None,
                    bearing_deg: None,
                    range_m: None,
                    kind: "low_obstacle".to_owned(),
                    note: String::new(),
                    radius_m: 0.08,
                    low_obstacle: true,
                },
                now_unix_s(),
            )
            .unwrap();
        hub.motion
            .set_virtual_obstacles(hub.world.low_obstacle_body_points());

        // Advance ticks + fresh clear LiDAR + 6 quiet telemetry samples to trigger veto & settle.
        for i in 1..=8u64 {
            let t = t_start + i * 50;
            hub.observe_scan_raw(10 + i, t, 0, &clear_scan);
            hub.observe_event(StreamEvent::Telemetry {
                mono_ms: t,
                v_volts: 11.80,
                pan_deg: Some(0.0),
                tilt_deg: Some(0.0),
                odl_cm: 0.0,
                odr_cm: 0.0,
                el_ticks: Some(0),
                er_ticks: Some(0),
                l_mps: 0.0,
                r_mps: 0.0,
                gz_raw: 0,
                raw_esp32: inject_stall.then(|| {
                    // A late stop count edge after the ESP32 has cleared its mask.
                    json!({"fw":7,"stall":0,"stalls":u32::from(i >= 2),"rec_l":0,"rec_r":0})
                        .to_string()
                }),
            });
            let tick_out = hub.motion.tick(t);
            hub.apply_motion_outputs(t, tick_out);
        }

        // Replacement step #2 must ALREADY be active, and the broadcast StreamEvent::Motion for
        // step #1 must explicitly carry `replaced_by_step_id == Some(2)` (never a spurious idle stop).
        let status = hub.motion.status(t_start + 450);
        if inject_stall {
            assert_eq!(status.mode, "idle");
            assert!(status.motor_stall.is_some());
            let step = status.last_step.unwrap();
            assert_eq!(step.stop_reason, StopReason::MotorStall);
            assert_eq!(step.replaced_by_step_id, None);
            assert!(hub.pending_replan.is_none());
            return;
        }
        assert_eq!(
            status.mode, "step",
            "replan step #2 must be actively running"
        );
        assert_eq!(status.active_step_id, Some(2));
        assert_eq!(
            status
                .last_step
                .as_ref()
                .and_then(|s| s.replaced_by_step_id),
            Some(2),
            "status.last_step must record replacement handoff"
        );

        let mut saw_handoff = false;
        while let Ok(line) = client_rx.try_recv() {
            if let Ok(StreamEvent::Motion { step, .. }) = serde_json::from_str(line.trim())
                && step.step_id == 1
            {
                assert_eq!(step.stop_reason, StopReason::ObstacleVeto);
                assert_eq!(
                    step.replaced_by_step_id,
                    Some(2),
                    "broadcast completion must identify replacement step #2"
                );
                assert!(step.replaced_by_move.is_some());
                saw_handoff = true;
            }
        }
        assert!(
            saw_handoff,
            "expected StreamEvent::Motion handoff for step #1 -> step #2"
        );
    }

    #[test]
    fn map_reset_keeps_side_low_obstacle_vetoing_rearward_splice_on_active_path() {
        let (uart_tx, _uart_rx) = mpsc::sync_channel::<String>(64);
        let started_at = Instant::now() - Duration::from_secs(30);
        let mut hub = HubState::new(
            "replay".to_owned(),
            started_at,
            None,
            None,
            0,
            None,
            false,
            None,
            true,
            Some(uart_tx),
        );
        let base_ms = hub.mono_ms();
        let _ = hub.power.set_tether_state(
            TetherState::Disconnected,
            "operator",
            base_ms,
            now_unix_s(),
        );
        let clear = synthetic_ld19();
        hub.observe_event(StreamEvent::Telemetry {
            mono_ms: base_ms,
            v_volts: 11.80,
            pan_deg: Some(0.0),
            tilt_deg: Some(0.0),
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            l_mps: 0.0,
            r_mps: 0.0,
            gz_raw: 0,
            raw_esp32: None,
        });
        hub.observe_scan_raw(1, base_ms, 0, &clear);

        // Place rover at translated + rotated world pose (0.30, 0.40, 35°) and pin a 4 cm radius
        // low-obstacle 18.2 cm directly to Mouse's right in body frame!
        hub.world.set_pose_for_test(mouse_sim::occupancy::Pose {
            x_m: 0.30,
            y_m: 0.40,
            heading_deg: 35.0,
        });
        hub.world
            .upsert_landmark(
                crate::world::LandmarkUpsert {
                    name: "side_box".to_owned(),
                    x_m: None,
                    y_m: None,
                    dx_m: Some(0.0),
                    dy_m: Some(0.182),
                    bearing_deg: None,
                    range_m: None,
                    kind: "low_obstacle".to_owned(),
                    note: "Right-side box".to_owned(),
                    radius_m: 0.04,
                    low_obstacle: true,
                },
                now_unix_s(),
            )
            .unwrap();
        hub.sync_world_to_motion();

        let (sid, start_out) = hub
            .motion
            .start_step_with_lease(
                base_ms + 20,
                StepMove::explicit_path(vec![(0.40, 0.0), (0.80, 0.0)]).unwrap(),
                Some(3_000),
            )
            .unwrap();
        hub.apply_motion_outputs(base_ms + 20, start_out);

        // Before reset: rearward splice (-0.40, 0) must be vetoed with 409 due to rotational corner sweep.
        let (before_res, _) = hub.motion.modify_active_path(
            base_ms + 40,
            crate::motion::PathQueueMode::Splice,
            crate::motion::PathWaypointFrame::Rover,
            &[(-0.40, 0.0)],
            Some(3_000),
            Some(sid),
        );
        assert_eq!(before_res.unwrap_err().0, 409);

        // Simulate map reset with keep_landmarks=true after pose moved away from origin ->
        // transformed landmark keeps exact body-frame offset, so identical splice is STILL 409!
        hub.world.reset_map(true);
        hub.sync_world_to_motion();

        let (after_res, _) = hub.motion.modify_active_path(
            base_ms + 60,
            crate::motion::PathQueueMode::Splice,
            crate::motion::PathWaypointFrame::Rover,
            &[(-0.40, 0.0)],
            Some(3_000),
            Some(sid),
        );
        assert_eq!(
            after_res.unwrap_err().0,
            409,
            "map reset must preserve body-frame keep-out and keep vetoing unsafe rearward splice"
        );

        // Moving map-reset check (B6 / Q2): verify signed yaw delta matches an identical no-reset
        // control across BOTH CW (+60 deg/s) and CCW (-60 deg/s) turns with a nonzero gyro bias
        // and already-moving telemetry prior to `reset_map(true)` (catching direction inversions
        // or dropped first-interval integration).
        const NONZERO_GZ_BIAS: i64 = 120;
        for turn_dps in [60.0_f64, -60.0_f64] {
            let make_hub = || {
                let (tx, _rx) = mpsc::sync_channel::<String>(32);
                HubState::new(
                    "replay".to_owned(),
                    Instant::now() - Duration::from_secs(30),
                    None,
                    None,
                    0,
                    None,
                    false,
                    None,
                    true,
                    Some(tx),
                )
            };
            let mut reset_hub = make_hub();
            let mut ctrl_hub = make_hub();
            let t0 = reset_hub.mono_ms();
            // Calibrate nonzero gyro bias with stationary frames, then start moving before reset.
            for k in 0..3u64 {
                let t = t0 + k * 50;
                for h in [&mut reset_hub, &mut ctrl_hub] {
                    h.observe_event(StreamEvent::Telemetry {
                        mono_ms: t,
                        v_volts: 11.80,
                        pan_deg: Some(0.0),
                        tilt_deg: Some(0.0),
                        odl_cm: 0.0,
                        odr_cm: 0.0,
                        el_ticks: Some(0),
                        er_ticks: Some(0),
                        l_mps: 0.0,
                        r_mps: 0.0,
                        gz_raw: NONZERO_GZ_BIAS,
                        raw_esp32: None,
                    });
                }
            }
            let gz_turn =
                NONZERO_GZ_BIAS + (turn_dps * crate::motion::GYRO_Z_LSB_PER_CW_DPS).round() as i64;
            let sign = turn_dps.signum();
            // Two already-moving telemetry packets before map reset.
            for step in 1..=2u64 {
                let t = t0 + 150 + step * 50;
                for h in [&mut reset_hub, &mut ctrl_hub] {
                    h.observe_event(StreamEvent::Telemetry {
                        mono_ms: t,
                        v_volts: 11.80,
                        pan_deg: Some(0.0),
                        tilt_deg: Some(0.0),
                        odl_cm: sign * step as f64 * 0.7,
                        odr_cm: -sign * step as f64 * 0.7,
                        el_ticks: Some((sign * (step * 60) as f64) as i64),
                        er_ticks: Some((-sign * (step * 60) as f64) as i64),
                        l_mps: sign * 0.14,
                        r_mps: -sign * 0.14,
                        gz_raw: gz_turn,
                        raw_esp32: None,
                    });
                }
            }
            reset_hub.world.reset_map(true);
            reset_hub.sync_world_to_motion();
            let ctrl_before = ctrl_hub.world.pose().heading_deg;
            let reset_before = reset_hub.world.pose().heading_deg;

            for step in 3..=8u64 {
                let t = t0 + 150 + step * 50;
                for h in [&mut reset_hub, &mut ctrl_hub] {
                    h.observe_event(StreamEvent::Telemetry {
                        mono_ms: t,
                        v_volts: 11.80,
                        pan_deg: Some(0.0),
                        tilt_deg: Some(0.0),
                        odl_cm: sign * step as f64 * 0.7,
                        odr_cm: -sign * step as f64 * 0.7,
                        el_ticks: Some((sign * (step * 60) as f64) as i64),
                        er_ticks: Some((-sign * (step * 60) as f64) as i64),
                        l_mps: sign * 0.14,
                        r_mps: -sign * 0.14,
                        gz_raw: gz_turn,
                        raw_esp32: None,
                    });
                }
            }
            let wrap = |d: f64| (d + 180.0).rem_euclid(360.0) - 180.0;
            let ctrl_delta = wrap(ctrl_hub.world.pose().heading_deg - ctrl_before);
            let reset_delta = wrap(reset_hub.world.pose().heading_deg - reset_before);
            assert!(
                (reset_delta - ctrl_delta).abs() < 0.15 && reset_delta * turn_dps > 0.0,
                "moving map reset signed yaw diverged for {turn_dps:+.0} dps: reset={reset_delta:+.2}° vs ctrl={ctrl_delta:+.2}°"
            );
        }
    }

    #[test]
    fn protective_motion_fault_cancels_replan_broadcasts_stream_event_and_exports_metrics() {
        let (tx, _rx) = mpsc::sync_channel::<String>(64);
        let mut hub = HubState::new(
            "replay".to_owned(),
            Instant::now() - Duration::from_secs(30),
            None,
            None,
            0,
            None,
            false,
            None,
            true,
            Some(tx),
        );
        let (_cid, client_rx, _init) = hub.add_client();
        let clear = crate::motion::tests_helper_clear_scan();
        let t0 = hub.mono_ms();
        hub.power
            .set_tether_state(TetherState::Disconnected, "operator", t0, now_unix_s());
        hub.observe_scan_raw(1, t0, 0, &clear);
        hub.observe_event(StreamEvent::Telemetry {
            mono_ms: t0,
            v_volts: 11.80,
            pan_deg: Some(0.0),
            tilt_deg: Some(0.0),
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            l_mps: 0.0,
            r_mps: 0.0,
            gz_raw: 0,
            raw_esp32: Some(format!(
                "{{\"T\":1001,\"L\":0,\"R\":0,\"odl\":0,\"odr\":0,\"el\":0,\"er\":0,\"pl\":0,\"pr\":0,\"gz\":0,\"v\":1180,\"fw\":7,\"ms\":{t0},\"stall\":0,\"stalls\":0,\"rec_l\":0,\"rec_r\":0}}\r\n"
            )),
        });
        let (sid, start_out) = hub
            .motion
            .start_step(
                t0,
                StepMove::Forward {
                    distance_m: 0.40,
                    speed_mps: Some(0.12),
                },
            )
            .unwrap();
        hub.apply_motion_outputs(t0, start_out);
        hub.pending_replan = Some(PendingReplan {
            step_id: sid,
            target: ReplanTarget::World {
                goal_world: [0.0, 0.8],
                standoff_m: 0.0,
            },
            remaining_attempts: 1,
        });

        let mut er = 0.0_f64;
        for step in 1..=24_u64 {
            let t = t0 + step * 50;
            if step % 2 == 0 {
                hub.observe_scan_raw(1 + step, t, 0, &clear);
            }
            let r = hub.motion.status(t).cmd_right_mps;
            er += (r * 0.05 * 100.0) / crate::motion::CM_PER_TICK;
            hub.observe_event(StreamEvent::Telemetry {
                mono_ms: t,
                v_volts: 11.80,
                pan_deg: Some(0.0),
                tilt_deg: Some(0.0),
                odl_cm: 0.0,
                odr_cm: er * crate::motion::CM_PER_TICK,
                el_ticks: Some(0),
                er_ticks: Some(er.round() as i64),
                l_mps: 0.0,
                r_mps: r,
                gz_raw: 0,
                raw_esp32: Some(format!(
                    "{{\"T\":1001,\"L\":0,\"R\":{r:.3},\"odl\":0,\"odr\":{:.1},\"el\":0,\"er\":{},\"pl\":0,\"pr\":130,\"gz\":0,\"v\":1180,\"fw\":7,\"ms\":{t},\"stall\":0,\"stalls\":0,\"rec_l\":0,\"rec_r\":0}}\r\n",
                    er * crate::motion::CM_PER_TICK,
                    er.round() as i64,
                )),
            });
            let tick_out = hub.motion.tick(t);
            hub.apply_motion_outputs(t, tick_out);
            if hub.motion.status(t).motion_fault.is_some() {
                break;
            }
        }

        assert!(
            hub.pending_replan.is_none(),
            "protective fault must cancel pending replan"
        );
        let metrics = hub.metrics_text();
        assert!(metrics.contains("mouse_motion_fault_latched 1"));
        assert!(metrics.contains(
            "mouse_motion_effectiveness_events_total{kind=\"no_encoder_progress\",action=\"protective_stop\"} 1"
        ));

        let mut saw_eff_stream = false;
        while let Ok(line) = client_rx.try_recv() {
            if let Ok(StreamEvent::Effectiveness { event, .. }) =
                serde_json::from_str::<StreamEvent>(line.trim())
                && event.kind == crate::effectiveness::EffectivenessFaultKind::NoEncoderProgress
            {
                saw_eff_stream = true;
            }
        }
        assert!(
            saw_eff_stream,
            "expected StreamEvent::Effectiveness broadcast"
        );
    }

    #[test]
    fn suspended_wheel_spin_emits_observational_low_translation_from_accepted_lidar_fixes() {
        let (tx, _rx) = mpsc::sync_channel::<String>(64);
        let mut hub = HubState::new(
            "replay".to_owned(),
            Instant::now() - Duration::from_secs(30),
            None,
            None,
            0,
            None,
            false,
            None,
            true,
            Some(tx),
        );
        let clear = crate::motion::tests_helper_clear_scan();
        let t0 = hub.mono_ms();
        hub.power
            .set_tether_state(TetherState::Disconnected, "operator", t0, now_unix_s());
        // Seed the map and lock an initial accepted LiDAR scan match before driving.
        hub.observe_scan_raw(1, t0, 0, &clear);
        hub.observe_scan_raw(2, t0 + 100, 0, &clear);
        hub.observe_event(StreamEvent::Telemetry {
            mono_ms: t0 + 100,
            v_volts: 11.80,
            pan_deg: Some(0.0),
            tilt_deg: Some(0.0),
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            l_mps: 0.0,
            r_mps: 0.0,
            gz_raw: 0,
            raw_esp32: Some(format!(
                "{{\"T\":1001,\"L\":0,\"R\":0,\"odl\":0,\"odr\":0,\"el\":0,\"er\":0,\"pl\":0,\"pr\":0,\"gz\":0,\"v\":1180,\"fw\":7,\"ms\":{},\"stall\":0,\"stalls\":0,\"rec_l\":0,\"rec_r\":0}}\r\n",
                t0 + 100
            )),
        });

        let (_sid, start_out) = hub
            .motion
            .start_step(
                t0 + 100,
                StepMove::Forward {
                    distance_m: 0.25,
                    speed_mps: Some(0.10),
                },
            )
            .unwrap();
        hub.apply_motion_outputs(t0 + 100, start_out);

        // Simulate Mouse suspended in air: wheels spin cleanly at commanded speed while LiDAR
        // continues seeing the exact same stationary room walls at 10 Hz.
        let mut el = 0.0_f64;
        let mut er = 0.0_f64;
        for step in 1..=35_u64 {
            let t = t0 + 100 + step * 50;
            if step % 2 == 0 {
                hub.observe_scan_raw(2 + step, t, 0, &clear);
            }
            let st = hub.motion.status(t);
            el += (st.cmd_left_mps * 0.05 * 100.0) / crate::motion::CM_PER_TICK;
            er += (st.cmd_right_mps * 0.05 * 100.0) / crate::motion::CM_PER_TICK;
            hub.observe_event(StreamEvent::Telemetry {
                mono_ms: t,
                v_volts: 11.80,
                pan_deg: Some(0.0),
                tilt_deg: Some(0.0),
                odl_cm: el * crate::motion::CM_PER_TICK,
                odr_cm: er * crate::motion::CM_PER_TICK,
                el_ticks: Some(el.round() as i64),
                er_ticks: Some(er.round() as i64),
                l_mps: st.cmd_left_mps,
                r_mps: st.cmd_right_mps,
                gz_raw: 0,
                raw_esp32: Some(format!(
                    "{{\"T\":1001,\"L\":{:.3},\"R\":{:.3},\"odl\":{:.1},\"odr\":{:.1},\"el\":{},\"er\":{},\"pl\":38,\"pr\":38,\"gz\":0,\"v\":1180,\"fw\":7,\"ms\":{t},\"stall\":0,\"stalls\":0,\"rec_l\":0,\"rec_r\":0}}\r\n",
                    st.cmd_left_mps,
                    st.cmd_right_mps,
                    el * crate::motion::CM_PER_TICK,
                    er * crate::motion::CM_PER_TICK,
                    el.round() as i64,
                    er.round() as i64,
                )),
            });
            let tick_out = hub.motion.tick(t);
            hub.apply_motion_outputs(t, tick_out);
        }

        let st = hub.motion.status(t0 + 2000);
        assert!(
            st.motion_fault.is_none(),
            "low_translation must stay observational under protect_validated"
        );
        let ev = st
            .recent_effectiveness_events
            .iter()
            .find(|e| e.kind == crate::effectiveness::EffectivenessFaultKind::LowTranslation)
            .expect("expected live low_translation observational event");
        assert_eq!(
            ev.action,
            crate::effectiveness::EffectivenessAction::Observe
        );
        assert!(
            ev.evidence.displacement_cm.is_some_and(|d| d < 0.3),
            "accepted LiDAR fix displacement on stationary rig must stay near zero, got {:?}",
            ev.evidence.displacement_cm
        );
        let metrics = hub.metrics_text();
        assert!(metrics.contains("mouse_motion_fault_latched 0"));
        assert!(metrics.contains(
            "mouse_motion_effectiveness_events_total{kind=\"low_translation\",action=\"observe\"} 1"
        ));
    }

    #[test]
    fn http_tether_and_drive_enforce_active_charging_guard_without_contradiction() {
        let post_to_hub = |hub: &Arc<Mutex<HubState>>, path: &str, body: &str| -> String {
            let listener = TcpListener::bind("127.0.0.1:0").unwrap();
            let addr = listener.local_addr().unwrap();
            let hub_bg = Arc::clone(hub);
            let srv = thread::spawn(move || {
                let (stream, _) = listener.accept().unwrap();
                let camera = CameraStream::new(None);
                let standby = hub_bg.lock().unwrap().standby.clone();
                let stop = Arc::new(AtomicBool::new(false));
                handle_http_conn(stream, &hub_bg, &camera, &standby, &stop);
            });
            let resp = http_post(addr, path, body);
            srv.join().unwrap();
            resp
        };

        let make_hub = || {
            let (tx, rx) = mpsc::sync_channel::<String>(64);
            let hub = Arc::new(Mutex::new(HubState::new(
                "replay".to_owned(),
                Instant::now() - Duration::from_secs(120),
                None,
                None,
                0,
                None,
                false,
                None,
                true,
                Some(tx),
            )));
            let clear = crate::motion::tests_helper_clear_scan();
            let now = hub.lock().unwrap().mono_ms();
            hub.lock().unwrap().observe_scan_raw(1, now, 0, &clear);
            (hub, rx)
        };

        let feed_tel = |hub: &Arc<Mutex<HubState>>, t_start: u64, t_end: u64, v: f64, a: f64| {
            let mut g = hub.lock().unwrap();
            let mut t = t_start;
            let unix0 = now_unix_s().saturating_sub(200);
            while t <= t_end {
                let raw = format!(
                    "{{\"T\":1001,\"L\":0,\"R\":0,\"odl\":0,\"odr\":0,\"el\":0,\"er\":0,\"pl\":0,\"pr\":0,\"gz\":0,\"v\":{},\"ma\":{},\"mw\":{},\"fw\":7,\"ms\":{t}}}\r\n",
                    (v * 100.0).round() as i64,
                    (a * 1000.0).round() as i64,
                    (v * a * 1000.0).round() as i64,
                );
                g.power
                    .observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
                let _ = g.motion.observe_telemetry(TelemetryInput {
                    mono_ms: t,
                    v_volts: v,
                    l_mps: 0.0,
                    r_mps: 0.0,
                    odl_cm: 0.0,
                    odr_cm: 0.0,
                    el_ticks: Some(0),
                    er_ticks: Some(0),
                    gz_raw: 0,
                    raw_line: Some(raw),
                });
                t += 50;
            }
            g.started_at = Instant::now() - Duration::from_millis(t_end);
            g.observe_scan_raw(1, t_end, 0, &crate::motion::tests_helper_clear_scan());
        };

        // Case 1 (N2 + B1): Confirmed 12.42 V charging -> /drive 409 must NOT recommend
        // POST /tether, /tether disconnected returns 409 and leaves state unchanged, and 0 UART
        // drive commands are emitted.
        let (hub_chg, rx_chg) = make_hub();
        let now = hub_chg.lock().unwrap().mono_ms();
        feed_tel(&hub_chg, now.saturating_sub(500), now, 12.42, 0.45);
        let drv = post_to_hub(
            &hub_chg,
            "/drive",
            r#"{"v_mps":0.12,"omega_rps":0.0,"lease_ms":120}"#,
        );
        assert!(drv.starts_with("HTTP/1.1 409 Conflict"), "{drv}");
        assert!(
            !drv.contains("POST /tether") && drv.contains("unplug AC cord first"),
            "active charging /drive 409 must not recommend POST /tether: {drv}"
        );
        let teth = post_to_hub(&hub_chg, "/tether", r#"{"state":"disconnected"}"#);
        assert!(teth.starts_with("HTTP/1.1 409 Conflict"), "{teth}");
        let snap = hub_chg.lock().unwrap().power.snapshot();
        assert_eq!(snap.tether_state, TetherState::Connected);
        assert_eq!(snap.state, crate::power::PowerState::Charging);
        assert!(rx_chg.try_recv().is_err(), "no wheel command may be sent");

        // Case 2 (B1): Freshly attached charger at 11.78 V (dv/dt=0) -> BOTH /tether and /drive
        // return 409 and emit 0 wheel commands.
        let (hub_fresh, rx_fresh) = make_hub();
        let now = hub_fresh.lock().unwrap().mono_ms();
        let t0 = now.saturating_sub(16_000);
        feed_tel(&hub_fresh, t0, t0 + 10_000, 11.40, 0.50);
        feed_tel(&hub_fresh, t0 + 10_050, now, 11.78, 0.50);
        let teth = post_to_hub(&hub_fresh, "/tether", r#"{"state":"disconnected"}"#);
        assert!(teth.starts_with("HTTP/1.1 409 Conflict"), "{teth}");
        let drv = post_to_hub(
            &hub_fresh,
            "/drive",
            r#"{"v_mps":0.12,"omega_rps":0.0,"lease_ms":120}"#,
        );
        assert!(drv.starts_with("HTTP/1.1 409 Conflict"), "{drv}");
        assert!(rx_fresh.try_recv().is_err());

        // Case 3 (B1): 12.42 V during 3 s attach debounce while state=Unknown -> BOTH /tether
        // and /drive return 409.
        let (hub_deb, rx_deb) = make_hub();
        let now = hub_deb.lock().unwrap().mono_ms();
        let t0 = now.saturating_sub(11_500);
        feed_tel(&hub_deb, t0, t0 + 10_000, 11.40, 0.50);
        feed_tel(&hub_deb, t0 + 10_050, now, 12.42, 0.45);
        assert_eq!(
            hub_deb.lock().unwrap().power.snapshot().state,
            crate::power::PowerState::Unknown
        );
        let teth = post_to_hub(&hub_deb, "/tether", r#"{"state":"disconnected"}"#);
        assert!(teth.starts_with("HTTP/1.1 409 Conflict"), "{teth}");
        let drv = post_to_hub(
            &hub_deb,
            "/drive",
            r#"{"v_mps":0.12,"omega_rps":0.0,"lease_ms":120}"#,
        );
        assert!(drv.starts_with("HTTP/1.1 409 Conflict"), "{drv}");
        assert!(rx_deb.try_recv().is_err());

        // Case 4: Mild real unplug below float (11.80 -> 11.68 V) -> /drive prompts POST /tether,
        // POST /tether returns 200 and resets cycle, and subsequent /drive returns 200.
        let (hub_mild, _rx_mild) = make_hub();
        let now = hub_mild.lock().unwrap().mono_ms();
        let t0 = now.saturating_sub(101_000);
        feed_tel(&hub_mild, t0, t0 + 10_000, 11.40, 0.50);
        feed_tel(&hub_mild, t0 + 10_050, t0 + 95_000, 11.80, 0.50);
        feed_tel(&hub_mild, t0 + 95_050, now, 11.68, 0.50);
        let drv_pre = post_to_hub(
            &hub_mild,
            "/drive",
            r#"{"v_mps":0.12,"omega_rps":0.0,"lease_ms":120}"#,
        );
        assert!(drv_pre.starts_with("HTTP/1.1 409 Conflict"), "{drv_pre}");
        assert!(
            drv_pre.contains("POST /tether"),
            "clearable stale charging should guide operator to POST /tether: {drv_pre}"
        );
        let teth_ok = post_to_hub(&hub_mild, "/tether", r#"{"state":"disconnected"}"#);
        assert!(teth_ok.starts_with("HTTP/1.1 200 OK"), "{teth_ok}");
        let drv_ok = post_to_hub(
            &hub_mild,
            "/drive",
            r#"{"v_mps":0.12,"omega_rps":0.0,"lease_ms":120}"#,
        );
        assert!(drv_ok.starts_with("HTTP/1.1 200 OK"), "{drv_ok}");

        // Case 5 (B2/B4): INA219 overflow (ovf=1) or missing diagnostic fields must NOT reuse
        // cached esp32_diag current/power or falsely trigger DetachFastOcv on a pure-IR load step.
        let (hub_ovf, _rx_ovf) = make_hub();
        let now = hub_ovf.lock().unwrap().mono_ms();
        let t0 = now.saturating_sub(40_000);
        feed_tel(&hub_ovf, t0, t0 + 10_000, 11.40, 0.45);
        feed_tel(&hub_ovf, t0 + 10_050, t0 + 30_000, 11.80, 0.45);
        assert_eq!(
            hub_ovf.lock().unwrap().power.snapshot().state,
            crate::power::PowerState::Charging
        );
        {
            let mut g = hub_ovf.lock().unwrap();
            let mut t = t0 + 30_050;
            while t <= now {
                g.observe_event(StreamEvent::Telemetry {
                    mono_ms: t,
                    v_volts: 11.57,
                    pan_deg: Some(0.0),
                    tilt_deg: Some(0.0),
                    odl_cm: 0.0,
                    odr_cm: 0.0,
                    el_ticks: Some(0),
                    er_ticks: Some(0),
                    l_mps: 0.0,
                    r_mps: 0.0,
                    gz_raw: 0,
                    raw_esp32: Some(format!(
                        "{{\"T\":1001,\"L\":0,\"R\":0,\"v\":1157,\"ma\":1370,\"mw\":15850,\"ovf\":1,\"fw\":7,\"ms\":{t}}}\r\n"
                    )),
                });
                t += 50;
            }
            g.started_at = Instant::now() - Duration::from_millis(now);
            g.observe_scan_raw(1, now, 0, &crate::motion::tests_helper_clear_scan());
        }
        assert_eq!(
            hub_ovf.lock().unwrap().power.snapshot().state,
            crate::power::PowerState::Charging,
            "INA219 overflow frame must not trigger false DetachFastOcv"
        );

        // Case 6 (B1): Charger attachment (11.80 -> 12.18 V) with missing or overflowed INA219
        // current must still cancel 1-shot automatic replanning with zero replacement step.
        for (raw_attach, label) in [
            (None, "bare_frame"),
            (Some(r#"{"fw":6}"#.to_owned()), "missing_ma"),
            (
                Some(r#"{"fw":6,"ma":500,"mw":6090,"ovf":true}"#.to_owned()),
                "overflow_ma",
            ),
        ] {
            let (uart_tx, _uart_rx) = mpsc::sync_channel::<String>(64);
            let started_at = Instant::now() - Duration::from_secs(30);
            let mut hub = HubState::new(
                "replay".to_owned(),
                started_at,
                None,
                None,
                0,
                None,
                false,
                None,
                true,
                Some(uart_tx),
            );
            let base_ms = hub.mono_ms();
            let unix0 = now_unix_s().saturating_sub(30);
            let mut t = 0u64;
            while t < base_ms {
                hub.power.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    11.80,
                    true,
                    Some(0.50),
                    Some(5.90),
                );
                t += 50;
            }
            let _ = hub.power.set_tether_state(
                TetherState::Disconnected,
                "operator",
                base_ms,
                now_unix_s(),
            );
            let clear_scan = synthetic_ld19();
            for i in 0..3u64 {
                let ts = base_ms + i * 20;
                hub.observe_event(StreamEvent::Telemetry {
                    mono_ms: ts,
                    v_volts: 11.80,
                    pan_deg: Some(0.0),
                    tilt_deg: Some(0.0),
                    odl_cm: 0.0,
                    odr_cm: 0.0,
                    el_ticks: Some(0),
                    er_ticks: Some(0),
                    l_mps: 0.0,
                    r_mps: 0.0,
                    gz_raw: 0,
                    raw_esp32: Some(r#"{"fw":6,"ma":500,"mw":5900,"ovf":false}"#.to_owned()),
                });
                hub.observe_scan_raw(i + 1, ts, 0, &clear_scan);
            }
            let t_start = base_ms + 80;
            let (step1_id, start_out) = hub
                .motion
                .start_step(t_start, StepMove::parse_spec("forward:0.20").unwrap())
                .unwrap();
            hub.pending_replan = Some(PendingReplan {
                step_id: step1_id,
                target: ReplanTarget::World {
                    goal_world: [0.0, 0.75],
                    standoff_m: 0.0,
                },
                remaining_attempts: 1,
            });
            hub.apply_motion_outputs(t_start, start_out);
            hub.world
                .upsert_landmark(
                    crate::world::LandmarkUpsert {
                        name: "box".to_owned(),
                        x_m: Some(0.0),
                        y_m: Some(0.28),
                        dx_m: None,
                        dy_m: None,
                        bearing_deg: None,
                        range_m: None,
                        kind: "low_obstacle".to_owned(),
                        note: String::new(),
                        radius_m: 0.08,
                        low_obstacle: true,
                    },
                    now_unix_s(),
                )
                .unwrap();
            hub.motion
                .set_virtual_obstacles(hub.world.low_obstacle_body_points());
            for i in 1..=8u64 {
                let ts = t_start + i * 50;
                hub.observe_scan_raw(10 + i, ts, 0, &clear_scan);
                hub.observe_event(StreamEvent::Telemetry {
                    mono_ms: ts,
                    v_volts: 12.18,
                    pan_deg: Some(0.0),
                    tilt_deg: Some(0.0),
                    odl_cm: 0.0,
                    odr_cm: 0.0,
                    el_ticks: Some(0),
                    er_ticks: Some(0),
                    l_mps: 0.0,
                    r_mps: 0.0,
                    gz_raw: 0,
                    raw_esp32: raw_attach.clone(),
                });
                let tick_out = hub.motion.tick(ts);
                hub.apply_motion_outputs(ts, tick_out);
            }
            let status = hub.motion.status(t_start + 450);
            assert_eq!(status.mode, "idle", "{label}: replan must stay idle");
            assert_eq!(
                status.last_step.unwrap().replaced_by_step_id,
                None,
                "{label}: replacement step must not launch on charger attach"
            );
            assert!(hub.pending_replan.is_none(), "{label}");
        }

        // Case 7 (B4): Stale HTTP POST /tether disconnected after automatic detach during a 36 s
        // outage returns 409 and prevents /drive after telemetry resumes at 11.80 V.
        let (hub_stale, rx_stale) = make_hub();
        {
            let mut g = hub_stale.lock().unwrap();
            g.started_at = Instant::now() - Duration::from_millis(72_000);
            let unix0 = now_unix_s().saturating_sub(72);
            for t in (0..10_000u64).step_by(50) {
                g.power
                    .observe_with_bus(t, unix0 + t / 1000, 11.40, true, Some(0.50), Some(5.70));
            }
            for t in (10_000..30_000u64).step_by(50) {
                g.power
                    .observe_with_bus(t, unix0 + t / 1000, 11.80, true, Some(0.50), Some(5.90));
            }
            for t in (30_000..=36_000u64).step_by(50) {
                g.power
                    .observe_with_bus(t, unix0 + t / 1000, 11.40, true, Some(0.50), Some(5.70));
            }
            assert_eq!(
                g.power.snapshot().state,
                crate::power::PowerState::Discharging
            );
        }
        let stale_teth = post_to_hub(&hub_stale, "/tether", r#"{"state":"disconnected"}"#);
        assert!(
            stale_teth.starts_with("HTTP/1.1 409 Conflict"),
            "stale post after auto-detach must return 409: {stale_teth}"
        );
        {
            let mut g = hub_stale.lock().unwrap();
            let unix0 = now_unix_s().saturating_sub(74);
            for t in (72_100..=74_000u64).step_by(50) {
                g.power
                    .observe_with_bus(t, unix0 + t / 1000, 11.80, true, Some(0.50), Some(5.90));
            }
            g.started_at = Instant::now() - Duration::from_millis(74_000);
        }
        let stale_drv = post_to_hub(
            &hub_stale,
            "/drive",
            r#"{"v_mps":0.0,"omega_rps":0.8,"lease_ms":150}"#,
        );
        assert!(
            stale_drv.starts_with("HTTP/1.1 409 Conflict"),
            "drive after stale outage + 11.80 V resume must return 409: {stale_drv}"
        );
        assert!(rx_stale.try_recv().is_err());

        // Case 8 (B1/B2/B4 HTTP + zero-UART check): Single overflow during camera-loaded attach,
        // short float dwell + frame-1 overflow camera step, and multi-frame outage recovery ramp
        // must all return HTTP 409 and emit zero wheel commands.
        let make_tel_event = |t: u64, v_cv: i32, ma: i32, ovf: bool| -> StreamEvent {
            let line = format!(
                "{{\"T\":1001,\"L\":0,\"R\":0,\"odl\":0,\"odr\":0,\"el\":0,\"er\":0,\"gz\":0,\"v\":{v_cv},\"ma\":{ma},\"mw\":{},\"ovf\":{ovf},\"fw\":6,\"ms\":{t}}}\r\n",
                ma * v_cv / 100
            );
            crate::parse_esp32_telemetry(&line, t).unwrap()
        };

        // 8a: Camera load + single overflow frame during 11.40 -> 11.67 V attach.
        let (hub_covf, rx_covf) = make_hub();
        {
            let mut g = hub_covf.lock().unwrap();
            for t in (0..7_000u64).step_by(50) {
                g.observe_event(make_tel_event(t, 1140, 500, false));
            }
            g.started_at = Instant::now() - Duration::from_millis(6_950);
        }
        assert!(
            post_to_hub(&hub_covf, "/tether", r#"{"state":"disconnected"}"#)
                .starts_with("HTTP/1.1 200 OK")
        );
        {
            let mut g = hub_covf.lock().unwrap();
            for t in (7_000..15_000u64).step_by(50) {
                let (v, a, ovf) = if t < 10_000 {
                    (1140, 500, false)
                } else if t < 11_500 {
                    (1167, 500, false)
                } else {
                    (1162, 700, t == 12_300)
                };
                g.observe_event(make_tel_event(t, v, a, ovf));
            }
            g.started_at = Instant::now() - Duration::from_millis(14_950);
        }
        let covf_drv = post_to_hub(
            &hub_covf,
            "/drive",
            r#"{"v_mps":0.0,"omega_rps":0.8,"lease_ms":150}"#,
        );
        assert!(covf_drv.starts_with("HTTP/1.1 409 Conflict"), "{covf_drv}");
        assert!(rx_covf.try_recv().is_err());

        // 8b: Multi-frame voltage ramp (11.60 -> 11.78 V) after 36 s outage from 11.40 V.
        let (hub_ramp, rx_ramp) = make_hub();
        {
            let mut g = hub_ramp.lock().unwrap();
            for t in (0..5_000u64).step_by(50) {
                g.observe_event(make_tel_event(t, 1140, 500, false));
            }
            g.started_at = Instant::now() - Duration::from_millis(4_950);
        }
        assert!(
            post_to_hub(&hub_ramp, "/tether", r#"{"state":"disconnected"}"#)
                .starts_with("HTTP/1.1 200 OK")
        );
        {
            let mut g = hub_ramp.lock().unwrap();
            for t in (5_000..7_000u64).step_by(50) {
                g.observe_event(make_tel_event(t, 1140, 500, false));
            }
            for t in (43_000..44_000u64).step_by(50) {
                let v = if t == 43_000 { 1160 } else { 1178 };
                g.observe_event(make_tel_event(t, v, 500, false));
            }
            g.started_at = Instant::now() - Duration::from_millis(43_950);
        }
        let ramp_drv = post_to_hub(
            &hub_ramp,
            "/drive",
            r#"{"v_mps":0.0,"omega_rps":0.8,"lease_ms":150}"#,
        );
        assert!(ramp_drv.starts_with("HTTP/1.1 409 Conflict"), "{ramp_drv}");
        assert!(rx_ramp.try_recv().is_err());

        // Case 9 (followup-5 B1/B3/B4/B5 HTTP + zero-UART check): Camera load after replug and
        // loaded unplug followed by a 36 s outage must keep /drive at 409 with zero UART writes.
        let (hub_replug_cam, rx_replug_cam) = make_hub();
        {
            let mut g = hub_replug_cam.lock().unwrap();
            for t in (0..22_000u64).step_by(50) {
                let v = if t < 7_000 {
                    1140
                } else if t < 17_000 {
                    1190
                } else {
                    1167
                };
                g.observe_event(make_tel_event(t, v, 450, false));
            }
            g.started_at = Instant::now() - Duration::from_millis(21_950);
        }
        assert!(
            post_to_hub(&hub_replug_cam, "/tether", r#"{"state":"disconnected"}"#)
                .starts_with("HTTP/1.1 200 OK")
        );
        {
            let mut g = hub_replug_cam.lock().unwrap();
            for t in (22_000..28_000u64).step_by(50) {
                let v = if t < 27_000 { 1167 } else { 1190 };
                g.observe_event(make_tel_event(t, v, 450, false));
            }
            g.started_at = Instant::now() - Duration::from_millis(27_950);
        }
        assert!(
            post_to_hub(
                &hub_replug_cam,
                "/drive",
                r#"{"v_mps":0.0,"omega_rps":0.8,"lease_ms":150}"#
            )
            .starts_with("HTTP/1.1 409 Conflict")
        );
        {
            let mut g = hub_replug_cam.lock().unwrap();
            for t in (28_000..35_000u64).step_by(50) {
                let (v, a) = if t < 28_500 { (1190, 450) } else { (1185, 650) };
                g.observe_event(make_tel_event(t, v, a, false));
            }
            g.started_at = Instant::now() - Duration::from_millis(34_950);
        }
        assert!(
            post_to_hub(
                &hub_replug_cam,
                "/drive",
                r#"{"v_mps":0.0,"omega_rps":0.8,"lease_ms":150}"#
            )
            .starts_with("HTTP/1.1 409 Conflict")
        );
        assert!(rx_replug_cam.try_recv().is_err());

        // Loaded unplug followed by 36 s outage and +0.40 V recovery.
        let (hub_lgap, rx_lgap) = make_hub();
        {
            let mut g = hub_lgap.lock().unwrap();
            for t in (0..23_000u64).step_by(50) {
                let (v, a) = if t < 7_000 {
                    (1140, 450)
                } else if t < 17_000 {
                    (1190, 450)
                } else {
                    (1145, 650)
                };
                g.observe_event(make_tel_event(t, v, a, false));
            }
            g.started_at = Instant::now() - Duration::from_millis(22_950);
        }
        assert!(
            post_to_hub(&hub_lgap, "/tether", r#"{"state":"disconnected"}"#)
                .starts_with("HTTP/1.1 200 OK")
        );
        {
            let mut g = hub_lgap.lock().unwrap();
            for t in (59_000..61_000u64).step_by(50) {
                g.observe_event(make_tel_event(t, 1185, 650, false));
            }
            g.started_at = Instant::now() - Duration::from_millis(60_950);
        }
        assert!(
            post_to_hub(
                &hub_lgap,
                "/drive",
                r#"{"v_mps":0.0,"omega_rps":0.8,"lease_ms":150}"#
            )
            .starts_with("HTTP/1.1 409 Conflict")
        );
        assert!(rx_lgap.try_recv().is_err());

        // Case 10 (followup-6 B2/B4 HTTP + zero-UART check): First replug frame must reject
        // POST /tether disconnected with 409, and single overflow during mild loaded replug must
        // keep /drive at 409 with zero UART writes.
        let (hub_first_fr, rx_first_fr) = make_hub();
        {
            let mut g = hub_first_fr.lock().unwrap();
            for t in (0..24_000u64).step_by(50) {
                let v = if t < 7_000 {
                    1140
                } else if t < 17_000 {
                    1190
                } else {
                    1175
                };
                g.observe_event(make_tel_event(t, v, 450, false));
            }
            g.observe_event(make_tel_event(24_000, 1190, 450, false));
            g.started_at = Instant::now() - Duration::from_millis(24_000);
        }
        assert!(
            post_to_hub(&hub_first_fr, "/tether", r#"{"state":"disconnected"}"#)
                .starts_with("HTTP/1.1 409 Conflict")
        );
        {
            let mut g = hub_first_fr.lock().unwrap();
            for t in (24_050..32_000u64).step_by(50) {
                g.observe_event(make_tel_event(t, 1190, 450, false));
            }
            g.started_at = Instant::now() - Duration::from_millis(31_950);
        }
        assert!(
            post_to_hub(
                &hub_first_fr,
                "/drive",
                r#"{"v_mps":0.0,"omega_rps":0.8,"lease_ms":150}"#
            )
            .starts_with("HTTP/1.1 409 Conflict")
        );
        assert!(rx_first_fr.try_recv().is_err());

        // Case 11 (followup-7 B1/B2 HTTP + zero-UART check): First-frame direct attachment and
        // same-frame loaded replug must return 409 with zero UART writes, while a pure IR sag on
        // an unplugged battery still allows operator confirmation.
        let (hub_dir1, rx_dir1) = make_hub();
        {
            let mut g = hub_dir1.lock().unwrap();
            for t in (0..7_000u64).step_by(50) {
                g.observe_event(make_tel_event(t, 1140, 500, false));
            }
            g.started_at = Instant::now() - Duration::from_millis(6_950);
        }
        assert!(
            post_to_hub(&hub_dir1, "/tether", r#"{"state":"disconnected"}"#)
                .starts_with("HTTP/1.1 200 OK")
        );
        {
            let mut g = hub_dir1.lock().unwrap();
            for t in (7_000..10_000u64).step_by(50) {
                g.observe_event(make_tel_event(t, 1140, 500, false));
            }
            g.observe_event(make_tel_event(10_000, 1190, 500, false));
            g.started_at = Instant::now() - Duration::from_millis(10_000);
        }
        assert!(
            post_to_hub(
                &hub_dir1,
                "/drive",
                r#"{"v_mps":0.0,"omega_rps":0.8,"lease_ms":150}"#
            )
            .starts_with("HTTP/1.1 409 Conflict")
        );
        assert!(rx_dir1.try_recv().is_err());

        let (hub_op_load, rx_op_load) = make_hub();
        {
            let mut g = hub_op_load.lock().unwrap();
            for t in (0..24_500u64).step_by(50) {
                let v = if t < 7_000 {
                    1140
                } else if t < 17_000 {
                    1190
                } else {
                    1178
                };
                g.observe_event(make_tel_event(t, v, 450, false));
            }
            g.observe_event(make_tel_event(24_500, 1176, 1010, false));
            g.started_at = Instant::now() - Duration::from_millis(24_500);
        }
        assert!(
            post_to_hub(&hub_op_load, "/tether", r#"{"state":"disconnected"}"#)
                .starts_with("HTTP/1.1 409 Conflict")
        );
        assert!(
            post_to_hub(
                &hub_op_load,
                "/drive",
                r#"{"v_mps":0.0,"omega_rps":0.8,"lease_ms":150}"#
            )
            .starts_with("HTTP/1.1 409 Conflict")
        );
        assert!(rx_op_load.try_recv().is_err());

        // Case 12 (followup-8 B1/B2 HTTP + zero-UART check): Operator confirmation after an
        // IR-only load step keeps rapid replug blocked, and an overflow on frame 2 of a loaded
        // replug preserves the 409 motion veto with zero UART writes.
        let (hub_sag_post, rx_sag_post) = make_hub();
        {
            let mut g = hub_sag_post.lock().unwrap();
            for i in 0..510u64 {
                let (v, ma) = if i < 140 {
                    (1140, 450)
                } else if i < 340 {
                    (1190, 450)
                } else if i < 490 {
                    (1178, 450)
                } else {
                    (1164, 1010)
                };
                g.observe_event(make_tel_event(i * 50, v, ma, false));
            }
            let last_t = 509 * 50;
            g.started_at = Instant::now() - Duration::from_millis(last_t);
            g.observe_scan_raw(1, last_t, 0, &crate::motion::tests_helper_clear_scan());
        }
        assert!(
            post_to_hub(&hub_sag_post, "/tether", r#"{"state":"disconnected"}"#)
                .starts_with("HTTP/1.1 200 OK")
        );
        {
            let mut g = hub_sag_post.lock().unwrap();
            for i in 510..660u64 {
                g.observe_event(make_tel_event(i * 50, 1176, 1010, false));
            }
            let last_t = 659 * 50;
            g.started_at = Instant::now() - Duration::from_millis(last_t);
            g.observe_scan_raw(1, last_t, 0, &crate::motion::tests_helper_clear_scan());
        }
        assert!(
            post_to_hub(
                &hub_sag_post,
                "/drive",
                r#"{"v_mps":0.0,"omega_rps":0.8,"lease_ms":150}"#
            )
            .starts_with("HTTP/1.1 409 Conflict")
        );
        assert!(rx_sag_post.try_recv().is_err());

        let (hub_ret_ovf, rx_ret_ovf) = make_hub();
        {
            let mut g = hub_ret_ovf.lock().unwrap();
            for i in 0..480u64 {
                let v = if i < 140 {
                    1140
                } else if i < 340 {
                    1190
                } else {
                    1178
                };
                g.observe_event(make_tel_event(i * 50, v, 450, false));
            }
            let last_t = 479 * 50;
            g.started_at = Instant::now() - Duration::from_millis(last_t);
            g.observe_scan_raw(1, last_t, 0, &crate::motion::tests_helper_clear_scan());
        }
        assert!(
            post_to_hub(&hub_ret_ovf, "/tether", r#"{"state":"disconnected"}"#)
                .starts_with("HTTP/1.1 200 OK")
        );
        {
            let mut g = hub_ret_ovf.lock().unwrap();
            for i in 480..540u64 {
                g.observe_event(make_tel_event(i * 50, 1178, 450, false));
            }
            g.observe_event(make_tel_event(540 * 50, 1185, 650, false));
            g.started_at = Instant::now() - Duration::from_millis(540 * 50);
            g.observe_scan_raw(1, 540 * 50, 0, &crate::motion::tests_helper_clear_scan());
        }
        assert!(
            post_to_hub(
                &hub_ret_ovf,
                "/drive",
                r#"{"v_mps":0.0,"omega_rps":0.8,"lease_ms":150}"#
            )
            .starts_with("HTTP/1.1 409 Conflict")
        );
        {
            let mut g = hub_ret_ovf.lock().unwrap();
            g.observe_event(make_tel_event(541 * 50, 1185, 650, true));
            g.started_at = Instant::now() - Duration::from_millis(541 * 50);
            g.observe_scan_raw(1, 541 * 50, 0, &crate::motion::tests_helper_clear_scan());
        }
        assert!(
            post_to_hub(
                &hub_ret_ovf,
                "/drive",
                r#"{"v_mps":0.0,"omega_rps":0.8,"lease_ms":150}"#
            )
            .starts_with("HTTP/1.1 409 Conflict")
        );
        assert!(rx_ret_ovf.try_recv().is_err());
    }

    #[test]
    fn live_acoustic_daemon_streams_perception_status_metrics_devices_and_handles_resets() {
        let rate = 48_000u32;
        let n = 1024usize;
        // 3 windows: two clean 1078 Hz tone windows followed by one clipped window.
        let mut pcm = Vec::with_capacity(n * 3 * 4);
        for w in 0..3 {
            let amp = if w == 2 { 32_767.0 } else { 4_000.0 };
            for i in 0..n {
                let t = (w * n + i) as f64 / f64::from(rate);
                let s = (amp * (2.0 * std::f64::consts::PI * 1078.125 * t).sin()).round() as i16;
                pcm.extend_from_slice(&s.to_le_bytes());
                pcm.extend_from_slice(&s.to_le_bytes());
            }
        }

        let tcp_listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let tcp_addr = tcp_listener.local_addr().unwrap();
        let http_listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let http_addr = http_listener.local_addr().unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);

        let mut acfg = AcousticConfig::new("hw:CARD=Camera,DEV=0");
        acfg.discard_initial_ms = 0;

        let handle = thread::spawn(move || {
            let cfg = DaemonConfig {
                listen_addr: tcp_addr.to_string(),
                http_addr: Some(http_addr.to_string()),
                replay_bytes: Some(crate::motion::tests_helper_clear_scan()),
                status_interval_secs: 0,
                acoustic: Some(acfg),
                acoustic_replay_pcm: Some(pcm),
                ..DaemonConfig::default()
            };
            run_daemon_with_listeners(cfg, tcp_listener, Some(http_listener), stop_bg).unwrap();
        });

        let client = TcpStream::connect(tcp_addr).unwrap();
        client
            .set_read_timeout(Some(Duration::from_secs(3)))
            .unwrap();
        let mut reader = BufReader::new(client.try_clone().unwrap());

        let mut valid_seen = 0usize;
        let mut clipped_seen = 0usize;
        let mut prev_seq = 0u64;
        let deadline = Instant::now() + Duration::from_secs(4);
        while Instant::now() < deadline && (valid_seen < 3 || clipped_seen < 1) {
            let mut line = String::new();
            if reader.read_line(&mut line).unwrap_or(0) == 0 {
                break;
            }
            if let Ok(StreamEvent::Acoustic {
                mono_ms,
                sensor,
                seq,
                captured_ms,
                valid,
                features,
                ..
            }) = serde_json::from_str::<StreamEvent>(line.trim())
            {
                assert_eq!(sensor, "camera_mic");
                assert!(seq > prev_seq);
                assert!(captured_ms <= mono_ms);
                assert_eq!(features.sample_rate_hz, 48_000);
                assert_eq!(features.window_samples, 1024);
                assert_eq!(features.hop_samples, 1024);
                prev_seq = seq;
                if features.clipped {
                    assert!(!valid);
                    clipped_seen += 1;
                } else {
                    assert!(valid);
                    assert!((features.low_mid_peak_hz - 1078.1).abs() <= 1.0);
                    valid_seen += 1;
                }
            }
        }
        assert!(
            valid_seen >= 3,
            "expected valid StreamEvent::Acoustic frames"
        );
        assert!(
            clipped_seen >= 1,
            "expected clipped StreamEvent::Acoustic frame"
        );

        // HTTP /perception exposes camera_mic in sensors[].
        let perc_resp = http_get(http_addr, "/perception");
        assert!(perc_resp.starts_with("HTTP/1.1 200 OK"), "{perc_resp}");
        let perc_body = perc_resp.split("\r\n\r\n").nth(1).unwrap();
        let perc: Value = serde_json::from_str(perc_body).unwrap();
        assert_eq!(perc["schema"], "mouse.perception.v1");
        assert!(
            perc["sensors"]
                .as_array()
                .unwrap()
                .iter()
                .any(|s| s["stamp"]["sensor"] == "camera_mic"
                    && s["schema"] == "mouse.acoustic.features.v1"),
            "expected camera_mic in /perception sensors: {perc}"
        );

        // HTTP /status exposes acoustic tracker diagnostics.
        let status_resp = http_get(http_addr, "/status");
        assert!(status_resp.starts_with("HTTP/1.1 200 OK"), "{status_resp}");
        let status_body = status_resp.split("\r\n\r\n").nth(1).unwrap();
        let status: Value = serde_json::from_str(status_body).unwrap();
        assert_eq!(status["acoustic"]["sensor"], "camera_mic");
        assert!(status["acoustic"]["frames_total"].as_u64().unwrap() >= 4);
        assert!(status["acoustic"]["clipped_frames_total"].as_u64().unwrap() >= 1);
        assert_eq!(status["acoustic"]["xruns_total"], 0);

        // HTTP /metrics exposes mouse_acoustic_* series.
        let metrics = http_get(http_addr, "/metrics");
        assert!(metrics.contains("mouse_acoustic_connected 1"), "{metrics}");
        assert!(
            metrics.contains("mouse_acoustic_frames_total "),
            "{metrics}"
        );
        assert!(
            metrics.contains("mouse_acoustic_dsp_microseconds "),
            "{metrics}"
        );
        assert!(metrics.contains("mouse_acoustic_rms_dbfs "), "{metrics}");

        // HTTP /devices exposes acoustic health check.
        let dev_resp = http_get(http_addr, "/devices");
        assert!(dev_resp.starts_with("HTTP/1.1 200 OK"), "{dev_resp}");
        let dev_body = dev_resp.split("\r\n\r\n").nth(1).unwrap();
        let dev: Value = serde_json::from_str(dev_body).unwrap();
        assert_eq!(dev["acoustic"]["sensor"], "camera_mic");
        assert!(
            dev["checks"]
                .as_array()
                .unwrap()
                .iter()
                .any(|c| c["subsystem"] == "acoustic" && c["status"] == "ok"),
            "expected ok acoustic doctor check: {dev}"
        );

        stop.store(true, Ordering::Relaxed);
        drop(client);
        handle.join().unwrap();

        // Direct HubState verification: AcousticWithImu joins on world.point(), and a
        // pre-reset acoustic frame straddling map reset is rejected cleanly with missing_before=1.
        let started = Instant::now() - Duration::from_millis(2_000);
        let mut hub = HubState::new(
            "live".to_owned(),
            started,
            None,
            None,
            0,
            None,
            false,
            None,
            false,
            None,
        );
        let mut acfg_direct = AcousticConfig::new("hw:CARD=Camera,DEV=0");
        acfg_direct.discard_initial_ms = 0;
        hub.acoustic = Some(AcousticTracker::new(&acfg_direct));
        let mut pump = crate::acoustic::AcousticPcmPump::new(acfg_direct).unwrap();
        let mut tone_w = Vec::with_capacity(n * 4);
        for i in 0..n {
            let t = i as f64 / f64::from(rate);
            let s = (3_000.0 * (2.0 * std::f64::consts::PI * 1078.125 * t).sin()).round() as i16;
            tone_w.extend_from_slice(&s.to_le_bytes());
            tone_w.extend_from_slice(&s.to_le_bytes());
        }
        // Publish stationary IMU + wheels, then two acoustic frames -> AcousticWithImu succeeds.
        hub.world
            .telemetry(
                1000,
                Imu::gyro_only(12),
                Wheels {
                    l_mps: 0.0,
                    r_mps: 0.0,
                    ..Wheels::default()
                },
            )
            .unwrap();
        hub.started_at = Instant::now() - Duration::from_millis(1022);
        let f1 = pump.push_bytes(&tone_w, 1022, 1_022_000_000).pop().unwrap();
        hub.observe_acoustic(f1);
        let joined = mouse_brain::processing::AcousticWithImu {
            acoustic: mouse_brain::processing::AcousticWindow {
                sensor: mouse_brain::sensors::CAMERA_MIC,
                length_ms: 250,
                max_age_ms: 100,
            },
            imu: mouse_brain::processing::ImuWindow {
                sensor: mouse_brain::sensors::IMU,
                length_ms: 250,
                max_age_ms: 100,
            },
        };
        let (ac_sum, imu_sum) = hub
            .world
            .point()
            .process(&joined)
            .expect("live AcousticWithImu join on daemon world.point()");
        assert_eq!(ac_sum.samples, 1);
        assert_eq!(imu_sum.samples, 1);
        assert!(hub.world.point().report().acoustic.is_some());

        // Map reset at decision_ms >= 1022: a frame captured at 1010 ms (pre-reset) is
        // cleanly rejected without panicking; next frame at 1044 ms succeeds with missing_before=1.
        hub.world.reset_map(true);
        let mut pre_reset = pump.push_bytes(&tone_w, 1044, 1_044_000_000).pop().unwrap();
        pre_reset.captured_ms = 1010;
        hub.observe_acoustic(pre_reset);
        assert!(hub.world.point().report().acoustic.is_none());

        hub.started_at = Instant::now() - Duration::from_millis(1066);
        let post_reset = pump.push_bytes(&tone_w, 1066, 1_066_000_000).pop().unwrap();
        hub.observe_acoustic(post_reset);
        let report_after = hub.world.point().report();
        assert!(report_after.acoustic.is_some());
        let cam_status = report_after
            .sensors
            .iter()
            .find(|s| s.stamp.sensor == "camera_mic")
            .unwrap();
        assert_eq!(cam_status.missing_before, 1);
    }

    #[test]
    fn hub_acoustic_enforces_causal_imu_join_gimbal_wheel_gating_and_reset_epoch() {
        let rate = 48_000u32;
        let mk_pcm = |frames: usize, hz: f64, amp: f64| {
            let mut out = Vec::with_capacity(frames * 4);
            for i in 0..frames {
                let t = i as f64 / f64::from(rate);
                let s = (amp * (2.0 * std::f64::consts::PI * hz * t).sin()).round() as i16;
                out.extend_from_slice(&s.to_le_bytes());
                out.extend_from_slice(&s.to_le_bytes());
            }
            out
        };

        // 1. B2: Window 1 ends at 21 ms (delivered at 40 ms); IMU at 30 ms must NOT join!
        let mut hub = HubState::new(
            "live".to_owned(),
            Instant::now() - Duration::from_millis(40),
            None,
            None,
            0,
            None,
            false,
            None,
            false,
            None,
        );
        let mut acfg = AcousticConfig::new("hw:CARD=Camera,DEV=0");
        acfg.discard_initial_ms = 0;
        hub.acoustic = Some(AcousticTracker::new(&acfg));
        let mut pump = crate::acoustic::AcousticPcmPump::new(acfg.clone()).unwrap();
        let period = mk_pcm(960, 400.0, 200.0);
        assert!(pump.push_bytes(&period, 20, 20_000_000).is_empty());
        hub.world
            .telemetry(30, Imu::gyro_only(50), Wheels::default())
            .unwrap();
        let w1 = pump.push_bytes(&period, 40, 40_000_000).pop().unwrap();
        assert_eq!(w1.captured_ms, 21);
        hub.observe_acoustic(w1);
        let joined = mouse_brain::processing::AcousticWithImu {
            acoustic: mouse_brain::processing::AcousticWindow {
                sensor: mouse_brain::sensors::CAMERA_MIC,
                length_ms: 250,
                max_age_ms: 100,
            },
            imu: mouse_brain::processing::ImuWindow {
                sensor: mouse_brain::sensors::IMU,
                length_ms: 250,
                max_age_ms: 100,
            },
        };
        assert_eq!(
            hub.world.point().process(&joined).unwrap_err(),
            mouse_brain::Error::Unavailable,
            "IMU at 30 ms must not join window captured at 21 ms"
        );

        // 2. B4: Without wheel telemetry, 20 quiet frames must NOT build a baseline.
        let mut hub_b4 = HubState::new(
            "live".to_owned(),
            Instant::now() - Duration::from_millis(5_000),
            None,
            None,
            0,
            None,
            false,
            None,
            false,
            None,
        );
        hub_b4.acoustic = Some(AcousticTracker::new(&acfg));
        let mut pump_b4 = crate::acoustic::AcousticPcmPump::new(acfg).unwrap();
        let quiet_w = mk_pcm(1024, 300.0, 200.0);
        let loud_w = mk_pcm(1024, 220.0, 20_000.0);
        for i in 1..=20u64 {
            let ms = i * 22;
            hub_b4.started_at = Instant::now() - Duration::from_millis(ms);
            let f = pump_b4
                .push_bytes(&quiet_w, ms, ms * 1_000_000)
                .pop()
                .unwrap();
            hub_b4.observe_acoustic(f);
        }
        assert!(
            !hub_b4
                .acoustic
                .as_ref()
                .unwrap()
                .snapshot(450)
                .baseline_ready,
            "baseline must not warm up without fresh stationary wheel telemetry"
        );

        // Even after a LATER stationary sample at 450 ms, delivering 20 delayed windows
        // captured earlier (1..=440 ms) must NOT retroactively warm up the baseline!
        let mut pump_retro = crate::acoustic::AcousticPcmPump::new(AcousticConfig {
            discard_initial_ms: 0,
            ..AcousticConfig::new("hw:CARD=Camera,DEV=0")
        })
        .unwrap();
        let mut hub_retro = HubState::new(
            "live".to_owned(),
            Instant::now() - Duration::from_millis(500),
            None,
            None,
            0,
            None,
            false,
            None,
            false,
            None,
        );
        hub_retro.acoustic = Some(AcousticTracker::new(&AcousticConfig::new(
            "hw:CARD=Camera,DEV=0",
        )));
        hub_retro
            .world
            .telemetry(450, Imu::gyro_only(0), Wheels::default())
            .unwrap();
        for i in 1..=20u64 {
            let cap = i * 22;
            let mut f = pump_retro
                .push_bytes(&quiet_w, cap, cap * 1_000_000)
                .pop()
                .unwrap();
            f.captured_ms = cap;
            f.available_ms = 460 + i;
            hub_retro.started_at = Instant::now() - Duration::from_millis(460 + i);
            hub_retro.observe_acoustic(f);
        }
        assert!(
            !hub_retro
                .acoustic
                .as_ref()
                .unwrap()
                .snapshot(500)
                .baseline_ready,
            "future stationary sample at 450 ms must not retroactively warm baseline from earlier windows"
        );

        // Now provide fresh stationary wheel telemetry BEFORE window 21's start (426 ms)
        // and across 20 frames -> baseline warms up.
        hub_b4
            .world
            .telemetry(420, Imu::gyro_only(0), Wheels::default())
            .unwrap();
        for i in 21..=40u64 {
            let ms = i * 22;
            hub_b4.started_at = Instant::now() - Duration::from_millis(ms);
            hub_b4
                .world
                .telemetry(ms, Imu::gyro_only(0), Wheels::default())
                .unwrap();
            let f = pump_b4
                .push_bytes(&quiet_w, ms, ms * 1_000_000)
                .pop()
                .unwrap();
            hub_b4.observe_acoustic(f);
        }
        let base_before = hub_b4
            .acoustic
            .as_ref()
            .unwrap()
            .snapshot(900)
            .baseline_rms_dbfs
            .expect("baseline ready after 20 verified stationary frames");

        // B4 delayed wheel telemetry: moving at 900 ms, loud window captured 913..935 ms,
        // first stationary telemetry arrives LATER at 950 ms, then acoustic arrives at 955 ms.
        // Future stationary telemetry at 950 ms MUST NOT authorize updating the baseline!
        hub_b4
            .world
            .telemetry(
                900,
                Imu::gyro_only(0),
                Wheels {
                    l_mps: 0.2,
                    r_mps: 0.2,
                    ..Wheels::default()
                },
            )
            .unwrap();
        hub_b4
            .world
            .telemetry(950, Imu::gyro_only(0), Wheels::default())
            .unwrap();
        hub_b4.started_at = Instant::now() - Duration::from_millis(955);
        let mut moved_then_stopped = pump_b4.push_bytes(&loud_w, 902, 902_000_000).pop().unwrap();
        moved_then_stopped.captured_ms = 935;
        moved_then_stopped.available_ms = 955;
        hub_b4.observe_acoustic(moved_then_stopped);
        assert_eq!(
            hub_b4
                .acoustic
                .as_ref()
                .unwrap()
                .snapshot(955)
                .baseline_rms_dbfs,
            Some(base_before),
            "future stationary telemetry at 950 ms must not bless 913..935 ms window after 900 ms motion"
        );

        // Gimbal settle deadline at 1010 ms: a delayed loud frame captured at 985 ms
        // (window_start=963 < 1010) delivered at 1020 ms must NOT alter baseline or flag transient.
        hub_b4.gimbal_quiet_after_ms = 1010;
        hub_b4.started_at = Instant::now() - Duration::from_millis(1020);
        hub_b4
            .world
            .telemetry(1020, Imu::gyro_only(0), Wheels::default())
            .unwrap();
        let mut delayed_gimbal = pump_b4.push_bytes(&loud_w, 924, 924_000_000).pop().unwrap();
        delayed_gimbal.captured_ms = 985;
        delayed_gimbal.available_ms = 1020;
        hub_b4.observe_acoustic(delayed_gimbal);
        let snap_after_gimbal = hub_b4.acoustic.as_ref().unwrap().snapshot(1020);
        assert_eq!(snap_after_gimbal.baseline_rms_dbfs, Some(base_before));
        assert!(
            !snap_after_gimbal.delta.unwrap().transient,
            "gimbal-settling frame must suppress transient cue"
        );

        // 3. N1: Map reset at daemon time 1060 ms (after last decision 1020 ms) rejects a
        // delayed frame captured at 1040 ms and counts missing_before=1 on the next frame.
        hub_b4.started_at = Instant::now() - Duration::from_millis(1060);
        hub_b4.world.reset_map_at(1060, true);
        let mut pre_reset = pump_b4
            .push_bytes(&quiet_w, 946, 946_000_000)
            .pop()
            .unwrap();
        pre_reset.captured_ms = 1040;
        pre_reset.available_ms = 1070;
        hub_b4.started_at = Instant::now() - Duration::from_millis(1070);
        hub_b4.observe_acoustic(pre_reset);
        assert!(hub_b4.world.point().report().acoustic.is_none());

        let mut post_reset = pump_b4
            .push_bytes(&quiet_w, 968, 968_000_000)
            .pop()
            .unwrap();
        post_reset.captured_ms = 1085;
        post_reset.available_ms = 1090;
        hub_b4.started_at = Instant::now() - Duration::from_millis(1090);
        hub_b4.observe_acoustic(post_reset);
        let report_after = hub_b4.world.point().report();
        assert!(report_after.acoustic.is_some());
        let cam = report_after
            .sensors
            .iter()
            .find(|s| s.stamp.sensor == "camera_mic")
            .unwrap();
        assert_eq!(cam.missing_before, 1);

        // 4. Pass 3 N2: Missing encoder ticks on the pre-window reading must NOT mask
        // subsequent encoder tick movement across the window (e.g. None -> 24 -> 25).
        let mut cfg_8k = AcousticConfig::new("hw:CARD=Camera,DEV=0");
        cfg_8k.sample_rate_hz = 8_000;
        cfg_8k.discard_initial_ms = 0;
        let mut hub_n2 = HubState::new(
            "live".to_owned(),
            Instant::now() - Duration::from_millis(5_000),
            None,
            None,
            0,
            None,
            false,
            None,
            false,
            None,
        );
        hub_n2.acoustic = Some(AcousticTracker::new(&cfg_8k));
        let mut pump_8k = crate::acoustic::AcousticPcmPump::new(cfg_8k).unwrap();
        let quiet_8k = vec![0u8; 4096];
        let mut loud_8k = Vec::with_capacity(4096);
        for i in 0..1024 {
            let t = i as f64 / 8_000.0;
            let s = (14_000.0 * (2.0 * std::f64::consts::PI * 1_000.0 * t).sin()).round() as i16;
            loud_8k.extend_from_slice(&s.to_le_bytes());
            loud_8k.extend_from_slice(&s.to_le_bytes());
        }
        hub_n2
            .world
            .telemetry(100, Imu::gyro_only(0), Wheels::default())
            .unwrap();
        for i in 1..=20u64 {
            let ms = 100 + i * 128;
            hub_n2.started_at = Instant::now() - Duration::from_millis(ms);
            hub_n2
                .world
                .telemetry(ms, Imu::gyro_only(0), Wheels::default())
                .unwrap();
            let f = pump_8k
                .push_bytes(&quiet_8k, ms, ms * 1_000_000)
                .pop()
                .unwrap();
            hub_n2.observe_acoustic(f);
        }
        let n2_base = hub_n2
            .acoustic
            .as_ref()
            .unwrap()
            .snapshot(2_700)
            .baseline_rms_dbfs
            .expect("8 kHz baseline ready");

        // Pre-window sample at 2700 ms lacks encoder ticks; in-window samples at 2750 ms
        // and 2800 ms move from 24 to 25 ticks with 0.0 m/s speed and unchanged odl_cm.
        hub_n2
            .world
            .telemetry(2_700, Imu::gyro_only(0), Wheels::default())
            .unwrap();
        hub_n2
            .world
            .telemetry(
                2_750,
                Imu::gyro_only(0),
                Wheels {
                    el_ticks: Some(24),
                    ..Wheels::default()
                },
            )
            .unwrap();
        hub_n2
            .world
            .telemetry(
                2_800,
                Imu::gyro_only(0),
                Wheels {
                    el_ticks: Some(25),
                    ..Wheels::default()
                },
            )
            .unwrap();
        hub_n2.started_at = Instant::now() - Duration::from_millis(2_840);
        let mut moved_ticks = pump_8k
            .push_bytes(&loud_8k, 2_840, 2_840_000_000)
            .pop()
            .unwrap();
        moved_ticks.captured_ms = 2_835;
        moved_ticks.available_ms = 2_840;
        hub_n2.observe_acoustic(moved_ticks);
        assert_eq!(
            hub_n2
                .acoustic
                .as_ref()
                .unwrap()
                .snapshot(2_840)
                .baseline_rms_dbfs,
            Some(n2_base),
            "subsequent encoder tick movement (None -> 24 -> 25) must reject stationary baseline update"
        );
    }

    #[test]
    fn standby_http_and_tcp_wake_gates_mock_usb_ports_and_protects_motion() {
        let dir = std::env::temp_dir().join(format!(
            "mouse-daemon-standby-http-{}-{}",
            std::process::id(),
            Instant::now().elapsed().as_nanos()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let p1 = dir.join("usb1_port1_disable");
        let p2 = dir.join("usb3_port1_disable");
        std::fs::write(&p1, "0\n").unwrap();
        std::fs::write(&p2, "0\n").unwrap();

        let tcp_l = TcpListener::bind("127.0.0.1:0").unwrap();
        let tcp_addr = tcp_l.local_addr().unwrap();
        let http_l = TcpListener::bind("127.0.0.1:0").unwrap();
        let http_addr = http_l.local_addr().unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);

        let cfg = DaemonConfig {
            listen_addr: tcp_addr.to_string(),
            http_addr: Some(http_addr.to_string()),
            lidar_dev: String::new(),
            uart_dev: None,
            camera_dev: None,
            replay_bytes: Some(synthetic_ld19()),
            status_interval_secs: 0,
            idle_standby_secs: 0,
            usb_power_control: true,
            usb_port_disable_paths: Some(vec![p1.clone(), p2.clone()]),
            enable_motion: true,
            ..DaemonConfig::default()
        };
        let handle = thread::spawn(move || {
            run_daemon_with_listeners(cfg, tcp_l, Some(http_l), stop_bg).unwrap();
        });

        thread::sleep(Duration::from_millis(120));

        // Initial active state.
        let health0 = http_get(http_addr, "/health");
        assert!(health0.contains("\"power_mode\":\"active\""), "{health0}");
        let status0 = http_get(http_addr, "/status");
        assert!(status0.contains("\"usb_ports_controlled\": 2"), "{status0}");
        assert!(status0.contains("\"usb_vbus_off\": false"), "{status0}");

        // Enter standby via POST /standby.
        let enter = http_post(http_addr, "/standby", r#"{"enabled":true}"#);
        assert!(enter.starts_with("HTTP/1.1 200 OK"), "{enter}");
        assert!(enter.contains("\"mode\":\"standby\""), "{enter}");
        assert!(enter.contains("\"usb_vbus_off\":true"), "{enter}");
        assert_eq!(std::fs::read_to_string(&p1).unwrap(), "1\n");
        assert_eq!(std::fs::read_to_string(&p2).unwrap(), "1\n");

        // Passive monitoring endpoints + POST /stop must NOT wake standby.
        let health1 = http_get(http_addr, "/health");
        assert!(health1.contains("\"power_mode\":\"standby\""), "{health1}");
        let devices = http_get(http_addr, "/devices");
        assert!(devices.contains("\"healthy\": true"), "{devices}");
        let metrics = http_get(http_addr, "/metrics");
        assert!(metrics.contains("mouse_power_standby 1"), "{metrics}");
        assert!(metrics.contains("mouse_power_usb_vbus_off 1"), "{metrics}");
        assert!(
            metrics.contains("mouse_power_standby_entries_total 1"),
            "{metrics}"
        );
        let stop_passive = http_post(http_addr, "/stop", "");
        assert!(
            stop_passive.starts_with("HTTP/1.1 200 OK"),
            "{stop_passive}"
        );
        assert_eq!(std::fs::read_to_string(&p1).unwrap(), "1\n");

        // Motion request wakes rover AND returns 503 so it never moves without fresh LiDAR.
        let step_wake = http_post(http_addr, "/step", r#"{"move":"pivot:45"}"#);
        assert!(
            step_wake.starts_with("HTTP/1.1 503 Service Unavailable"),
            "{step_wake}"
        );
        assert!(step_wake.contains("\"waking\":true"), "{step_wake}");
        assert_eq!(std::fs::read_to_string(&p1).unwrap(), "0\n");
        assert_eq!(std::fs::read_to_string(&p2).unwrap(), "0\n");

        // Snapshot request while in standby wakes rover and returns 503.
        assert!(
            http_post(http_addr, "/standby", r#"{"enabled":true}"#).starts_with("HTTP/1.1 200 OK")
        );
        assert_eq!(std::fs::read_to_string(&p1).unwrap(), "1\n");
        let snap_wake = http_get(http_addr, "/snapshot.jpg");
        assert!(
            snap_wake.starts_with("HTTP/1.1 503 Service Unavailable"),
            "{snap_wake}"
        );
        assert!(snap_wake.contains("\"waking\":true"), "{snap_wake}");
        assert_eq!(std::fs::read_to_string(&p1).unwrap(), "0\n");

        // New TCP stream client auto-wakes standby.
        assert!(
            http_post(http_addr, "/standby", r#"{"enabled":true}"#).starts_with("HTTP/1.1 200 OK")
        );
        assert_eq!(std::fs::read_to_string(&p1).unwrap(), "1\n");
        let mut client = io::BufReader::new(TcpStream::connect(tcp_addr).unwrap());
        let _ = client
            .get_ref()
            .set_read_timeout(Some(Duration::from_secs(2)));
        let mut hello_line = String::new();
        client.read_line(&mut hello_line).unwrap();
        let wake_deadline = Instant::now() + Duration::from_secs(2);
        while std::fs::read_to_string(&p1).unwrap() != "0\n" {
            assert!(
                Instant::now() < wake_deadline,
                "TCP client did not auto-wake standby"
            );
            thread::sleep(Duration::from_millis(20));
        }
        drop(client);

        // Explicit POST /wake wakes standby cleanly.
        assert!(
            http_post(http_addr, "/standby", r#"{"enabled":true}"#).starts_with("HTTP/1.1 200 OK")
        );
        assert_eq!(std::fs::read_to_string(&p1).unwrap(), "1\n");
        let wake_resp = http_post(http_addr, "/wake", "");
        assert!(wake_resp.starts_with("HTTP/1.1 200 OK"), "{wake_resp}");
        assert!(wake_resp.contains("\"woke\":true"), "{wake_resp}");
        assert_eq!(std::fs::read_to_string(&p1).unwrap(), "0\n");

        // Daemon shutdown while in standby must restore USB VBUS ports to "0\n".
        assert!(
            http_post(http_addr, "/standby", r#"{"enabled":true}"#).starts_with("HTTP/1.1 200 OK")
        );
        assert_eq!(std::fs::read_to_string(&p1).unwrap(), "1\n");
        stop.store(true, Ordering::Relaxed);
        handle.join().unwrap();
        assert_eq!(std::fs::read_to_string(&p1).unwrap(), "0\n");
        assert_eq!(std::fs::read_to_string(&p2).unwrap(), "0\n");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn auto_standby_triggers_after_idle_timeout_and_holds_off_while_client_connected() {
        let dir = std::env::temp_dir().join(format!(
            "mouse-daemon-auto-standby-{}-{}",
            std::process::id(),
            Instant::now().elapsed().as_nanos()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let p1 = dir.join("usb1_port1_disable");
        std::fs::write(&p1, "0\n").unwrap();

        let tcp_l = TcpListener::bind("127.0.0.1:0").unwrap();
        let tcp_addr = tcp_l.local_addr().unwrap();
        let http_l = TcpListener::bind("127.0.0.1:0").unwrap();
        let http_addr = http_l.local_addr().unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);

        let cfg = DaemonConfig {
            listen_addr: tcp_addr.to_string(),
            http_addr: Some(http_addr.to_string()),
            lidar_dev: String::new(),
            uart_dev: None,
            camera_dev: None,
            replay_bytes: Some(synthetic_ld19()),
            status_interval_secs: 0,
            idle_standby_secs: 1,
            usb_power_control: true,
            usb_port_disable_paths: Some(vec![p1.clone()]),
            enable_motion: false,
            ..DaemonConfig::default()
        };
        let handle = thread::spawn(move || {
            run_daemon_with_listeners(cfg, tcp_l, Some(http_l), stop_bg).unwrap();
        });

        // Hold an active TCP client longer than idle_standby_secs (1s) -> must stay active.
        let client = TcpStream::connect(tcp_addr).unwrap();
        thread::sleep(Duration::from_millis(1_300));
        let health_busy = http_get(http_addr, "/health");
        assert!(
            health_busy.contains("\"power_mode\":\"active\""),
            "active TCP client should prevent auto-standby: {health_busy}"
        );
        assert_eq!(std::fs::read_to_string(&p1).unwrap(), "0\n");

        // Disconnect client -> auto-standby should fire after ~1s idle.
        drop(client);
        let deadline = Instant::now() + Duration::from_secs(3);
        while std::fs::read_to_string(&p1).unwrap() != "1\n" {
            assert!(
                Instant::now() < deadline,
                "expected auto-standby to engage after idle timeout"
            );
            thread::sleep(Duration::from_millis(50));
        }
        let status_sb = http_get(http_addr, "/status");
        assert!(status_sb.contains("\"mode\": \"standby\""), "{status_sb}");
        assert!(
            status_sb.contains("\"last_reason\": \"idle_timeout\""),
            "{status_sb}"
        );

        stop.store(true, Ordering::Relaxed);
        handle.join().unwrap();
        assert_eq!(std::fs::read_to_string(&p1).unwrap(), "0\n");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn fixed_camera_declines_http_and_udp_aim_without_waking_or_changing_state() {
        let tcp = TcpListener::bind("127.0.0.1:0").unwrap();
        let http = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = http.local_addr().unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let done = stop.clone();
        let cfg = DaemonConfig {
            rig: mouse_sim::rig::SensorRig::Centered,
            camera_dev: Some("rpicam".to_owned()),
            uart_dev: None,
            replay_bytes: Some(synthetic_ld19()),
            teleop_addr: Some("127.0.0.1:0".into()),
            enable_motion: true,
            usb_power_control: false,
            ..DaemonConfig::default()
        };
        let handle =
            thread::spawn(move || run_daemon_with_listeners(cfg, tcp, Some(http), done).unwrap());
        let get = |route| -> Value {
            let reply = http_get(addr, route);
            assert!(reply.starts_with("HTTP/1.1 200"), "{reply}");
            serde_json::from_str(reply.split_once("\r\n\r\n").unwrap().1).unwrap()
        };
        let status = get("/status");
        let hw = &status["hardware"];
        assert_eq!(hw, &get("/perception")["hardware"]);
        assert_eq!(hw["camera"]["mount"], "fixed");
        assert_eq!(hw["camera"]["source"], "rpicam");
        assert_eq!(hw["camera"]["projection_calibrated"], false);
        assert!(hw["camera"]["horizontal_fov_deg"].is_null());
        assert!(hw["camera"]["pose"].is_null());

        // Optional config-driven camera profile populates hardware.camera cleanly when present.
        let prof = CameraProfile {
            label: Some("wide-120".into()),
            horizontal_fov_deg: Some(120.0),
            vertical_fov_deg: Some(74.0),
            pose: Some(CameraMountPose {
                forward_mm: 95.0,
                right_mm: 0.0,
                height_mm: 132.0,
                yaw_deg: 0.0,
                pitch_deg: -6.0,
                roll_deg: 0.0,
            }),
            projection_calibrated: true,
        };
        assert!(prof.validate().is_ok());
        let cfg_with_prof = DaemonConfig {
            camera_mount: Some(CameraMount::Fixed),
            camera_dev: Some(camera_source::RPICAM.to_owned()),
            camera_profile: Some(prof),
            ..DaemonConfig::default()
        };
        let hw_prof = cfg_with_prof.hardware();
        assert_eq!(hw_prof["camera"]["horizontal_fov_deg"], 120.0);
        assert_eq!(hw_prof["camera"]["vertical_fov_deg"], 74.0);
        assert_eq!(hw_prof["camera"]["profile_label"], "wide-120");
        assert_eq!(hw_prof["camera"]["projection_calibrated"], true);
        assert_eq!(hw_prof["camera"]["pose"]["pitch_deg"], -6.0);
        let bad_prof = CameraProfile {
            projection_calibrated: true,
            ..Default::default()
        };
        assert!(bad_prof.validate().is_err());

        // Optional config-driven depth profile overrides hardware.front_depth cleanly.
        let depth_prof = DepthProfile {
            calibration: "mouse_r06_3p5_v1".into(),
            mount: mouse_sim::tof::Mount {
                forward_mm: 101.5,
                height_mm: 107.0,
                yaw_right_deg: 5.8,
                pitch_down_deg: 8.5,
                roll_right_down_deg: 0.0,
            },
            rotate_180: false,
        };
        assert!(depth_prof.validate().is_ok());
        assert!(depth_prof.validate_rear().is_err());
        let rear_prof = DepthProfile {
            calibration: "mouse_r02_rear_15_v1".into(),
            mount: mouse_sim::tof::Mount {
                forward_mm: -104.2,
                height_mm: 109.0,
                yaw_right_deg: 180.0,
                pitch_down_deg: 15.0,
                roll_right_down_deg: 0.0,
            },
            rotate_180: true,
        };
        assert!(rear_prof.validate_rear().is_ok());
        assert!(rear_prof.validate().is_err());
        let cfg_with_depth = DaemonConfig {
            rig: mouse_sim::rig::SensorRig::Centered,
            tof_dev: Some("/dev/serial/by-id/front".into()),
            depth_profile: Some(depth_prof),
            rear_tof_dev: Some("/dev/serial/by-id/rear".into()),
            rear_depth_profile: Some(rear_prof),
            ..DaemonConfig::default()
        };
        let hw_depth = cfg_with_depth.hardware();
        assert_eq!(hw_depth["front_depth"]["calibration"], "mouse_r06_3p5_v1");
        assert_eq!(hw_depth["front_depth"]["mount"]["height_mm"], 107.0);
        assert_eq!(hw_depth["front_depth"]["mount"]["pitch_down_deg"], 8.5);
        assert_eq!(hw_depth["front_depth"]["mount"]["forward_mm"], 101.5);
        assert_eq!(hw_depth["rear_depth"]["enabled"], true);
        assert_eq!(
            hw_depth["rear_depth"]["calibration"],
            "mouse_r02_rear_15_v1"
        );
        assert_eq!(hw_depth["rear_depth"]["mount"]["forward_mm"], -104.2);
        assert_eq!(hw_depth["rear_depth"]["mount"]["yaw_right_deg"], 180.0);
        assert_eq!(hw_depth["rear_depth"]["rotate_180"], true);
        // Default built-in R02 rear config without explicit profile defaults rotate_180=true;
        // an explicit profile with rotate_180=false overrides it cleanly.
        let cfg_default_rear = DaemonConfig {
            rig: mouse_sim::rig::SensorRig::Centered,
            rear_tof_dev: Some("/dev/serial/by-id/rear".into()),
            ..DaemonConfig::default()
        };
        assert!(cfg_default_rear.rear_depth_rotate_180());
        assert_eq!(
            cfg_default_rear.hardware()["rear_depth"]["rotate_180"],
            true
        );
        let cfg_upright_rear = DaemonConfig {
            rear_depth_profile: Some(DepthProfile {
                calibration: "upright_rear_v1".into(),
                mount: cfg_default_rear.rear_depth_mount(),
                rotate_180: false,
            }),
            ..cfg_default_rear
        };
        assert!(!cfg_upright_rear.rear_depth_rotate_180());
        assert_eq!(
            cfg_upright_rear.hardware()["rear_depth"]["rotate_180"],
            false
        );
        let bad_depth = DepthProfile {
            calibration: "has spaces".into(),
            mount: mouse_sim::tof::Mount::MOUSE,
            rotate_180: false,
        };
        assert!(bad_depth.validate().is_err());
        let bad_depth_mount = DepthProfile {
            calibration: "bad_height".into(),
            mount: mouse_sim::tof::Mount {
                height_mm: 0.0,
                ..mouse_sim::tof::Mount::MOUSE
            },
            rotate_180: false,
        };
        assert!(bad_depth_mount.validate().is_err());
        assert_eq!(hw["lidar"]["mount"]["forward_deg"], 90.);
        assert_eq!(hw["front_depth"]["mount"]["forward_mm"], 95.);
        assert_eq!(hw["rear_depth"]["enabled"], false);
        assert_eq!(status["world"]["fusion"]["rear_tof_available"], false);
        assert!(http_get(addr, "/terrain/rear").starts_with("HTTP/1.1 404"));
        assert_eq!(hw["encoder_wheels"], json!(["front_left", "front_right"]));
        let devices = get("/devices");
        assert_eq!(devices["gimbal"]["enabled"], false);
        assert!(devices["gimbal"]["pan_deg"].is_null());
        assert!(devices["gimbal"]["tilt_deg"].is_null());
        assert_eq!(get("/motion")["camera_mount"], "fixed");
        assert!(http_post(addr, "/standby", r#"{"enabled":true}"#).starts_with("HTTP/1.1 200"));
        for body in [r#"{"pan_deg":20,"tilt_deg":0}"#, r#"{"center":true}"#] {
            let reply = http_post(addr, "/gimbal", body);
            assert!(reply.starts_with("HTTP/1.1 409"), "{reply}");
        }
        let port = status["teleop_port"].as_u64().unwrap() as u16;
        let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
        socket
            .set_read_timeout(Some(Duration::from_secs(1)))
            .unwrap();
        let packet = TeleopPacket {
            session_id: 17,
            seq: 1,
            op: TeleopOp::Gimbal {
                pan_deg: -50.,
                tilt_deg: 0.,
                center: false,
            },
        };
        socket
            .send_to(&serde_json::to_vec(&packet).unwrap(), ("127.0.0.1", port))
            .unwrap();
        let mut buf = [0; 1024];
        let n = socket.recv(&mut buf).unwrap();
        let reply: TeleopReply = serde_json::from_slice(&buf[..n]).unwrap();
        assert_eq!(reply.code, 409);
        assert!(!reply.ok && !reply.waking);
        assert_eq!(get("/status")["standby"]["mode"], "standby");
        assert!(get("/motion")["gimbal"].is_null());
        stop.store(true, Ordering::Relaxed);
        handle.join().unwrap();
    }

    #[test]
    fn custom_camera_mount_is_independent_of_scanner_and_video_transport() {
        let hw = DaemonConfig {
            camera_mount: Some(CameraMount::Fixed),
            camera_dev: Some("/dev/video0".into()),
            acoustic: Some(AcousticConfig::new("hw:CARD=Device,DEV=0")),
            ..DaemonConfig::default()
        }
        .hardware();
        assert_eq!(hw["sensor_rig"], "original");
        assert_eq!(hw["camera"]["source"], "v4l2");
        assert_eq!(hw["camera"]["mount"], "fixed");
        assert_eq!(hw["microphone"], "chassis_mic");
    }

    #[test]
    fn udp_teleop_drives_with_soft_wall_drops_stale_seq_and_wakes_standby() {
        let tcp_l = TcpListener::bind("127.0.0.1:0").unwrap();
        let tcp_addr = tcp_l.local_addr().unwrap();
        let http_l = TcpListener::bind("127.0.0.1:0").unwrap();
        let http_addr = http_l.local_addr().unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);

        let cfg = DaemonConfig {
            listen_addr: tcp_addr.to_string(),
            http_addr: Some(http_addr.to_string()),
            teleop_addr: Some("127.0.0.1:0".to_owned()),
            lidar_dev: String::new(),
            uart_dev: None,
            camera_dev: None,
            replay_bytes: Some(synthetic_ld19()),
            status_interval_secs: 0,
            enable_motion: true,
            ..DaemonConfig::default()
        };
        let handle = thread::spawn(move || {
            run_daemon_with_listeners(cfg, tcp_l, Some(http_l), stop_bg).unwrap();
        });

        thread::sleep(Duration::from_millis(140));
        let health_raw = http_get(http_addr, "/health");
        let health: Value =
            serde_json::from_str(health_raw.split_once("\r\n\r\n").unwrap().1).unwrap();
        let teleop_port = health["teleop_port"].as_u64().unwrap() as u16;
        let teleop_addr = format!("127.0.0.1:{teleop_port}");

        let cli = UdpSocket::bind("127.0.0.1:0").unwrap();
        cli.set_read_timeout(Some(Duration::from_millis(500)))
            .unwrap();
        let send_recv = |pkt: &TeleopPacket| -> Option<TeleopReply> {
            let wire = serde_json::to_vec(pkt).unwrap();
            cli.send_to(&wire, &teleop_addr).unwrap();
            let mut rbuf = [0u8; 1024];
            let (n, _) = cli.recv_from(&mut rbuf).ok()?;
            serde_json::from_slice(&rbuf[..n]).ok()
        };

        // 1. Ping succeeds passively and reports clearance.
        let ping = send_recv(&TeleopPacket {
            session_id: 77,
            seq: 1,
            op: TeleopOp::Ping,
        })
        .expect("UDP ping reply");
        assert!(ping.ok);
        assert_eq!(ping.code, 200);
        assert!(ping.forward_clearance_m.is_some());

        // 2. Drive while tether unknown is blocked with 409.
        let blocked = send_recv(&TeleopPacket {
            session_id: 77,
            seq: 2,
            op: TeleopOp::Drive {
                v_mps: 0.14,
                omega_rps: 0.0,
                lease_ms: 180,
                allow_reverse: false,
                soft_wall: true,
            },
        })
        .expect("UDP tether-blocked reply");
        assert!(!blocked.ok);
        assert_eq!(blocked.code, 409);

        // 3. Unplug tether -> Drive succeeds over UDP with reflex_scale == 1.0!
        assert!(
            http_post(http_addr, "/tether", r#"{"state":"disconnected"}"#)
                .starts_with("HTTP/1.1 200 OK")
        );
        let drv = send_recv(&TeleopPacket {
            session_id: 77,
            seq: 3,
            op: TeleopOp::Drive {
                v_mps: 0.14,
                omega_rps: 0.35,
                lease_ms: 180,
                allow_reverse: false,
                soft_wall: true,
            },
        })
        .expect("UDP drive reply");
        assert!(drv.ok);
        assert_eq!(drv.code, 200);
        assert_eq!(drv.mode, "drive");
        assert!((drv.applied_v_mps - 0.14).abs() < 1e-6);
        assert!((drv.reflex_scale - 1.0).abs() < 1e-6);

        // 4. Stale / out-of-order seq (<= 3) is silently dropped.
        cli.set_read_timeout(Some(Duration::from_millis(80)))
            .unwrap();
        let stale = send_recv(&TeleopPacket {
            session_id: 77,
            seq: 2,
            op: TeleopOp::Drive {
                v_mps: 0.05,
                omega_rps: 0.0,
                lease_ms: 180,
                allow_reverse: false,
                soft_wall: true,
            },
        });
        assert!(stale.is_none(), "stale seq should be ignored");
        cli.set_read_timeout(Some(Duration::from_millis(500)))
            .unwrap();

        // 5. Gimbal + Stop work over UDP.
        let gim = send_recv(&TeleopPacket {
            session_id: 77,
            seq: 4,
            op: TeleopOp::Gimbal {
                pan_deg: 20.0,
                tilt_deg: 5.0,
                center: false,
            },
        })
        .expect("UDP gimbal reply");
        assert!(gim.ok);

        let stp = send_recv(&TeleopPacket {
            session_id: 77,
            seq: 5,
            op: TeleopOp::Stop,
        })
        .expect("UDP stop reply");
        assert!(stp.ok);
        assert_eq!(stp.mode, "idle");

        // 6. Standby -> UDP Drive auto-wakes and returns 503 waking=true.
        assert!(
            http_post(http_addr, "/standby", r#"{"enabled":true}"#).starts_with("HTTP/1.1 200 OK")
        );
        let wake = send_recv(&TeleopPacket {
            session_id: 77,
            seq: 6,
            op: TeleopOp::Drive {
                v_mps: 0.10,
                omega_rps: 0.0,
                lease_ms: 180,
                allow_reverse: false,
                soft_wall: true,
            },
        })
        .expect("UDP wake reply");
        assert!(!wake.ok);
        assert_eq!(wake.code, 503);
        assert!(wake.waking);

        stop.store(true, Ordering::Relaxed);
        handle.join().unwrap();
    }

    #[test]
    fn mjpeg_stream_endpoint_pushes_multipart_frames_and_stops_on_force_stop() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let hub = Arc::new(Mutex::new(HubState::new(
            "replay".to_owned(),
            Instant::now(),
            None,
            None,
            0,
            None,
            false,
            None,
            false,
            None,
        )));
        let standby = hub.lock().unwrap().standby.clone();
        let camera = Arc::new(CameraStream::new(None));
        let stop = Arc::new(AtomicBool::new(false));
        let f1 = vec![0xff, 0xd8, 0xff, 0xe0, 0x01, 0x02, 0xff, 0xd9];
        let f2 = vec![0xff, 0xd8, 0xff, 0xe0, 0x03, 0x04, 0x05, 0xff, 0xd9];
        camera.push_synthetic_frame(f1.clone());

        let hub_srv = Arc::clone(&hub);
        let cam_srv = Arc::clone(&camera);
        let sb_srv = Arc::clone(&standby);
        let stop_srv = Arc::clone(&stop);
        let srv = thread::spawn(move || {
            let (stream, _) = listener.accept().unwrap();
            handle_http_conn(stream, &hub_srv, &cam_srv, &sb_srv, &stop_srv);
        });

        let cam_push = Arc::clone(&camera);
        let f2_push = f2.clone();
        let pusher = thread::spawn(move || {
            thread::sleep(Duration::from_millis(60));
            cam_push.push_synthetic_frame(f2_push);
            thread::sleep(Duration::from_millis(60));
            cam_push.force_stop();
        });

        let mut client = TcpStream::connect(addr).unwrap();
        let _ = client.set_read_timeout(Some(Duration::from_secs(2)));
        write!(
            client,
            "GET /stream.mjpg HTTP/1.1\r\nHost: localhost\r\n\r\n"
        )
        .unwrap();
        let mut raw = Vec::new();
        let _ = client.read_to_end(&mut raw);

        pusher.join().unwrap();
        srv.join().unwrap();

        let text = String::from_utf8_lossy(&raw);
        assert!(
            text.starts_with("HTTP/1.1 200 OK")
                && text.contains("multipart/x-mixed-replace; boundary=mouseframe"),
            "{text}"
        );
        assert!(text.contains("X-Frame-Seq: 1"), "{text}");
        assert!(text.contains("X-Frame-Seq: 2"), "{text}");
        let mut extract_buf = raw.clone();
        let frames = extract_jpeg_frames(&mut extract_buf);
        assert_eq!(frames, vec![f1, f2]);
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn http_stream_mjpg_drops_intermediate_frames_under_backpressure() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let hub = Arc::new(Mutex::new(HubState::new(
            "replay".to_owned(),
            Instant::now(),
            None,
            None,
            0,
            None,
            false,
            None,
            false,
            None,
        )));
        let standby = hub.lock().unwrap().standby.clone();
        let camera = Arc::new(CameraStream::new(Some("synthetic".to_owned())));
        let stop = Arc::new(AtomicBool::new(false));

        let make_frame = |tag: u8| {
            let mut f = vec![tag; 32 * 1024];
            f[0] = 0xff;
            f[1] = 0xd8;
            f[2] = 0xff;
            f[3] = 0xe0;
            let len = f.len();
            f[len - 2] = 0xff;
            f[len - 1] = 0xd9;
            f
        };
        camera.push_synthetic_frame(make_frame(1));

        let hub_srv = Arc::clone(&hub);
        let cam_srv = Arc::clone(&camera);
        let sb_srv = Arc::clone(&standby);
        let stop_srv = Arc::clone(&stop);
        let srv = thread::spawn(move || {
            let (stream, _) = listener.accept().unwrap();
            handle_http_conn(stream, &hub_srv, &cam_srv, &sb_srv, &stop_srv);
        });

        let mut client = TcpStream::connect(addr).unwrap();
        // Keep the peer receive window small so pausing reads backs up the server TX queue,
        // while staying large enough to reopen promptly once reading resumes.
        {
            use std::os::fd::AsRawFd;
            let rcvbuf: libc::c_int = 32 * 1024;
            // SAFETY: Valid open socket fd and properly aligned `c_int` buffer size.
            unsafe {
                libc::setsockopt(
                    client.as_raw_fd(),
                    libc::SOL_SOCKET,
                    libc::SO_RCVBUF,
                    (&raw const rcvbuf).cast::<libc::c_void>(),
                    std::mem::size_of::<libc::c_int>() as libc::socklen_t,
                );
            }
        }
        let _ = client.set_read_timeout(Some(Duration::from_secs(3)));
        write!(
            client,
            "GET /stream.mjpg HTTP/1.1\r\nHost: localhost\r\n\r\n"
        )
        .unwrap();
        // Wait for the HTTP response to start, then hold off reading while 24 frames arrive.
        let mut first_byte = [0u8; 1];
        client.read_exact(&mut first_byte).unwrap();

        let cam_push = Arc::clone(&camera);
        let resume_read = Arc::new(AtomicBool::new(false));
        let resume_read_bg = Arc::clone(&resume_read);
        let got_fresh = Arc::new(AtomicBool::new(false));
        let got_fresh_bg = Arc::clone(&got_fresh);
        let pusher = thread::spawn(move || {
            for idx in 2u8..=25u8 {
                thread::sleep(Duration::from_millis(12));
                cam_push.push_synthetic_frame(make_frame(idx));
            }
            // Let the client resume draining, then keep publishing fresh frames until
            // one post-drain sequence arrives (loopback tiny-RCVBUF persist probes can
            // take ~200 ms before the sender resumes flushing).
            resume_read_bg.store(true, Ordering::Release);
            let deadline = Instant::now() + Duration::from_secs(5);
            let mut next_tag = 26u8;
            while !got_fresh_bg.load(Ordering::Acquire) && Instant::now() < deadline {
                thread::sleep(Duration::from_millis(30));
                cam_push.push_synthetic_frame(make_frame(next_tag));
                next_tag = next_tag.wrapping_add(1);
            }
            cam_push.force_stop();
        });

        while !resume_read.load(Ordering::Acquire) {
            thread::sleep(Duration::from_millis(10));
        }
        let mut raw = Vec::from(first_byte);
        let mut buf = [0u8; 8192];
        let mut seqs = Vec::new();
        let mut scan_pos = 0usize;
        while let Ok(n) = client.read(&mut buf) {
            if n == 0 {
                break;
            }
            raw.extend_from_slice(&buf[..n]);
            let text = String::from_utf8_lossy(&raw[scan_pos..]);
            for line in text.lines() {
                if let Some(val) = line.strip_prefix("X-Frame-Seq: ")
                    && let Ok(seq) = val.trim().parse::<u64>()
                {
                    seqs.push(seq);
                    if seq >= 26 {
                        got_fresh.store(true, Ordering::Release);
                    }
                }
            }
            if let Some(last_nl) = raw.iter().rposition(|&b| b == b'\n') {
                scan_pos = last_nl + 1;
            }
        }

        pusher.join().unwrap();
        srv.join().unwrap();

        assert!(
            seqs.len() < 12,
            "expected backpressure to drop intermediate frames, got {} frames: {seqs:?}",
            seqs.len()
        );
        assert_eq!(
            seqs.first().copied(),
            Some(1),
            "expected initial frame 1, got {seqs:?}"
        );
        assert!(
            seqs.last().copied().unwrap_or(0) >= 26,
            "expected a fresh post-drain frame (>= 26), got {seqs:?}"
        );
    }

    #[test]
    fn post_roam_enforces_preflight_cruises_through_reflex_and_cancels_cleanly() {
        let make_hub = |enable_motion: bool| {
            let (tx, rx) = mpsc::sync_channel::<String>(64);
            let hub = Arc::new(Mutex::new(HubState::new(
                "replay".to_owned(),
                Instant::now(),
                None,
                None,
                0,
                None,
                false,
                None,
                enable_motion,
                Some(tx),
            )));
            (hub, rx)
        };
        let call_http = |hub: &Arc<Mutex<HubState>>, method: &str, path: &str, body: &str| {
            let listener = TcpListener::bind("127.0.0.1:0").unwrap();
            let addr = listener.local_addr().unwrap();
            let hub_bg = Arc::clone(hub);
            let standby = hub.lock().unwrap().standby.clone();
            let camera = Arc::new(CameraStream::new(None));
            let stop = Arc::new(AtomicBool::new(false));
            let srv = thread::spawn(move || {
                let (stream, _) = listener.accept().unwrap();
                handle_http_conn(stream, &hub_bg, &camera, &standby, &stop);
            });
            let resp = if method == "POST" {
                http_post(addr, path, body)
            } else {
                http_get(addr, path)
            };
            srv.join().unwrap();
            resp
        };
        let feed_clear_sensors = |hub: &Arc<Mutex<HubState>>, seq: u64, mono_ms: u64| {
            let mut g = hub.lock().unwrap();
            g.started_at = Instant::now() - Duration::from_millis(mono_ms);
            g.observe_event(StreamEvent::Telemetry {
                mono_ms,
                v_volts: 11.40,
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
                    "{\"T\":1001,\"L\":0.000,\"R\":0.000,\"odl\":0,\"odr\":0,\"el\":0,\"er\":0,\"gz\":0,\"v\":1140,\"ma\":450,\"fw\":7}\r\n"
                        .to_owned(),
                ),
            });
            g.observe_scan_raw(seq, mono_ms, 0, &crate::motion::tests_helper_clear_scan());
        };

        // 1. Disabled motion -> 403 Forbidden, zero UART writes.
        let (hub_off, rx_off) = make_hub(false);
        assert!(call_http(&hub_off, "POST", "/roam", "{}").starts_with("HTTP/1.1 403 Forbidden"));
        assert!(rx_off.try_recv().is_err());

        // 2. Enabled motion: invalid inputs -> 400; tethered -> 409; missing LiDAR -> 503.
        let (hub, rx) = make_hub(true);
        assert!(
            call_http(&hub, "POST", "/roam", r#"{"mode":"turbo"}"#)
                .starts_with("HTTP/1.1 400 Bad Request")
        );
        assert!(
            call_http(&hub, "POST", "/roam", r#"{"duration_s":-5}"#)
                .starts_with("HTTP/1.1 400 Bad Request")
        );
        assert!(call_http(&hub, "POST", "/roam", "{}").starts_with("HTTP/1.1 409 Conflict"));
        assert!(rx.try_recv().is_err());

        // Mark tether disconnected (operator) without LiDAR -> 503 Service Unavailable.
        assert!(
            call_http(&hub, "POST", "/tether", r#"{"state":"disconnected"}"#)
                .starts_with("HTTP/1.1 200 OK")
        );
        assert!(
            call_http(&hub, "POST", "/roam", "{}").starts_with("HTTP/1.1 503 Service Unavailable")
        );

        // 3. Seed fresh clear telemetry + LiDAR -> POST /roam starts and drives wheels via Reflex.
        feed_clear_sensors(&hub, 1, 1_000);
        let start_resp = call_http(
            &hub,
            "POST",
            "/roam",
            r#"{"mode":"cruise","duration_s":3.0,"speed_mps":0.16}"#,
        );
        assert!(
            start_resp.starts_with("HTTP/1.1 202 Accepted"),
            "{start_resp}"
        );
        let start_json: Value =
            serde_json::from_str(start_resp.split_once("\r\n\r\n").unwrap().1).unwrap();
        assert_eq!(start_json["roam"]["active"], true);
        assert_eq!(start_json["roam"]["mode"], "cruise");
        assert_eq!(start_json["roam"]["duration_s"], 3.0);

        let mut uart_cmds = Vec::new();
        while let Ok(line) = rx.try_recv() {
            uart_cmds.push(line);
        }
        assert!(
            uart_cmds.iter().any(|l| l.contains("\"T\":1")),
            "roam must emit T=1 wheel command through MotionSupervisor, got {uart_cmds:?}"
        );

        // Status, motion, and health report active roam; standby and competing step are blocked.
        let health_raw = call_http(&hub, "GET", "/health", "");
        let health: Value =
            serde_json::from_str(health_raw.split_once("\r\n\r\n").unwrap().1).unwrap();
        assert_eq!(health["roam_active"], true);

        let status_raw = call_http(&hub, "GET", "/status", "");
        let status: Value =
            serde_json::from_str(status_raw.split_once("\r\n\r\n").unwrap().1).unwrap();
        assert_eq!(status["motion"]["roam"]["active"], true);

        assert!(
            call_http(&hub, "POST", "/standby", r#"{"enabled":true}"#)
                .starts_with("HTTP/1.1 409 Conflict")
        );
        assert!(
            call_http(&hub, "POST", "/step", r#"{"move":"forward:0.15"}"#)
                .starts_with("HTTP/1.1 409 Conflict")
        );
        assert!(call_http(&hub, "POST", "/roam", "{}").starts_with("HTTP/1.1 409 Conflict"));

        // 4. Tick past the 3.0 s duration budget -> completes cleanly and stops wheels.
        feed_clear_sensors(&hub, 2, 2_000);
        hub.lock().unwrap().tick_motion();
        assert!(hub.lock().unwrap().active_roam.is_some());
        feed_clear_sensors(&hub, 3, 4_100);
        hub.lock().unwrap().tick_motion();
        assert!(hub.lock().unwrap().active_roam.is_none());
        let motion_raw = call_http(&hub, "GET", "/motion", "");
        let motion_val: Value =
            serde_json::from_str(motion_raw.split_once("\r\n\r\n").unwrap().1).unwrap();
        assert_eq!(motion_val["roam"]["active"], false);
        assert_eq!(motion_val["roam"]["last_stop_reason"], "duration_complete");
        let mut stop_lines = Vec::new();
        while let Ok(line) = rx.try_recv() {
            stop_lines.push(line);
        }
        assert!(
            stop_lines
                .iter()
                .any(|l| l.contains("\"L\":0") && l.contains("\"R\":0")),
            "duration completion must zero wheels, got {stop_lines:?}"
        );

        // 5. POST /stop cancels roam immediately.
        feed_clear_sensors(&hub, 4, 4_200);
        assert!(call_http(&hub, "POST", "/roam", "{}").starts_with("HTTP/1.1 202 Accepted"));
        let stop_resp = call_http(&hub, "POST", "/stop", "{}");
        assert!(stop_resp.starts_with("HTTP/1.1 200 OK"), "{stop_resp}");
        let stop_val: Value =
            serde_json::from_str(stop_resp.split_once("\r\n\r\n").unwrap().1).unwrap();
        assert_eq!(stop_val["status"]["roam"]["active"], false);
        assert_eq!(
            stop_val["status"]["roam"]["last_stop_reason"],
            "operator_stop"
        );

        // 6. Manual POST /drive and UDP TeleopOp::Drive immediately preempt roam.
        feed_clear_sensors(&hub, 5, 4_300);
        assert!(call_http(&hub, "POST", "/roam", "{}").starts_with("HTTP/1.1 202 Accepted"));
        let drive_resp = call_http(
            &hub,
            "POST",
            "/drive",
            r#"{"v_mps":0.10,"omega_rps":0.0,"lease_ms":200,"soft_wall":true}"#,
        );
        assert!(drive_resp.starts_with("HTTP/1.1 200 OK"), "{drive_resp}");
        let drive_val: Value =
            serde_json::from_str(drive_resp.split_once("\r\n\r\n").unwrap().1).unwrap();
        assert_eq!(drive_val["status"]["roam"]["active"], false);
        assert_eq!(
            drive_val["status"]["roam"]["last_stop_reason"],
            "preempted_by_drive"
        );
        assert!(call_http(&hub, "POST", "/stop", "{}").starts_with("HTTP/1.1 200 OK"));

        feed_clear_sensors(&hub, 6, 4_400);
        assert!(call_http(&hub, "POST", "/roam", "{}").starts_with("HTTP/1.1 202 Accepted"));
        let sb = hub.lock().unwrap().standby.clone();
        let udp_rep = handle_teleop_packet(
            &TeleopPacket {
                session_id: 9,
                seq: 1,
                op: TeleopOp::Drive {
                    v_mps: 0.10,
                    omega_rps: 0.2,
                    lease_ms: 180,
                    allow_reverse: false,
                    soft_wall: true,
                },
            },
            &hub,
            &sb,
        );
        assert!(udp_rep.ok);
        assert_eq!(
            hub.lock()
                .unwrap()
                .roam_status(4_400)
                .last_stop_reason
                .as_deref(),
            Some("preempted_by_teleop")
        );
        assert!(call_http(&hub, "POST", "/stop", "{}").starts_with("HTTP/1.1 200 OK"));

        // 7. POST /map/reset and tether attachment both cancel roam cleanly.
        feed_clear_sensors(&hub, 7, 4_500);
        assert!(call_http(&hub, "POST", "/roam", "{}").starts_with("HTTP/1.1 202 Accepted"));
        assert!(call_http(&hub, "POST", "/map/reset", "{}").starts_with("HTTP/1.1 200 OK"));
        assert_eq!(
            hub.lock()
                .unwrap()
                .roam_status(4_500)
                .last_stop_reason
                .as_deref(),
            Some("map_reset")
        );

        feed_clear_sensors(&hub, 8, 4_600);
        assert!(call_http(&hub, "POST", "/roam", "{}").starts_with("HTTP/1.1 202 Accepted"));
        assert!(
            call_http(&hub, "POST", "/tether", r#"{"state":"connected"}"#)
                .starts_with("HTTP/1.1 200 OK")
        );
        assert_eq!(
            hub.lock()
                .unwrap()
                .roam_status(4_600)
                .last_stop_reason
                .as_deref(),
            Some("tether_blocked")
        );

        // 8. Pinned roam with slipping wheels (SLAM pose stuck while encoders move so
        //    effectiveness emits Observe rather than ProtectiveStop) self-aborts cleanly
        //    with `stuck_blocked`.
        assert!(
            call_http(&hub, "POST", "/tether", r#"{"state":"disconnected"}"#)
                .starts_with("HTTP/1.1 200 OK")
        );
        let mut t_ms = 5_000u64;
        let mut seq = 9u64;
        feed_clear_sensors(&hub, seq, t_ms);
        assert!(
            call_http(
                &hub,
                "POST",
                "/roam",
                r#"{"mode":"cruise","duration_s":30.0,"speed_mps":0.16}"#
            )
            .starts_with("HTTP/1.1 202 Accepted")
        );
        let mut el = 0i64;
        let mut er = 0i64;
        let mut odl = 0.0_f64;
        let mut odr = 0.0_f64;
        for _ in 0..80 {
            t_ms += 100;
            seq += 1;
            let (cmd_l, cmd_r) = {
                let g = hub.lock().unwrap();
                let st = g.motion.status(t_ms);
                (st.cmd_left_mps, st.cmd_right_mps)
            };
            let dl_m = cmd_l * 0.1;
            let dr_m = cmd_r * 0.1;
            odl += dl_m * 100.0;
            odr += dr_m * 100.0;
            el += (dl_m / 0.00012).round() as i64;
            er += (dr_m / 0.00012).round() as i64;
            let raw = format!(
                "{{\"T\":1001,\"L\":{cmd_l:.3},\"R\":{cmd_r:.3},\"odl\":{odl:.1},\"odr\":{odr:.1},\"el\":{el},\"er\":{er},\"gz\":0,\"v\":1140,\"ma\":450,\"fw\":7}}\r\n"
            );
            {
                let mut g = hub.lock().unwrap();
                g.started_at = Instant::now() - Duration::from_millis(t_ms);
                g.observe_event(StreamEvent::Telemetry {
                    mono_ms: t_ms,
                    v_volts: 11.40,
                    pan_deg: None,
                    tilt_deg: None,
                    odl_cm: odl,
                    odr_cm: odr,
                    el_ticks: Some(el),
                    er_ticks: Some(er),
                    l_mps: cmd_l,
                    r_mps: cmd_r,
                    gz_raw: 0,
                    raw_esp32: Some(raw),
                });
                g.observe_scan_raw(seq, t_ms, 0, &crate::motion::tests_helper_clear_scan());
                g.tick_roam(t_ms);
                if g.active_roam.is_none() {
                    break;
                }
            }
        }
        let end_roam = hub.lock().unwrap().roam_status(t_ms);
        assert!(!end_roam.active, "pinned roam must self-abort");
        assert_eq!(
            end_roam.last_stop_reason.as_deref(),
            Some("stuck_blocked"),
            "expected stuck_blocked, got {:?}",
            end_roam.last_stop_reason
        );
    }

    #[test]
    fn oled_override_activity_priority_critical_safety_and_led_http() {
        let call_http = |hub: &Arc<Mutex<HubState>>, method: &str, path: &str, body: &str| {
            let listener = TcpListener::bind("127.0.0.1:0").unwrap();
            let addr = listener.local_addr().unwrap();
            let hub_bg = Arc::clone(hub);
            let standby = hub.lock().unwrap().standby.clone();
            let camera = Arc::new(CameraStream::new(None));
            let stop = Arc::new(AtomicBool::new(false));
            let srv = thread::spawn(move || {
                let (stream, _) = listener.accept().unwrap();
                handle_http_conn(stream, &hub_bg, &camera, &standby, &stop);
            });
            let resp = if method == "POST" {
                http_post(addr, path, body)
            } else {
                http_get(addr, path)
            };
            srv.join().unwrap();
            resp
        };
        let (uart_tx, uart_rx) = mpsc::sync_channel::<String>(64);
        let hub = Arc::new(Mutex::new(HubState::new(
            "test".into(),
            Instant::now(),
            None,
            None,
            60,
            None,
            false,
            None,
            true,
            Some(uart_tx),
        )));

        let drain_outbox = |hub: &Arc<Mutex<HubState>>, rx: &Receiver<String>| -> Vec<String> {
            let mut out = Vec::new();
            let dropped = drain_uart_outbox_with(hub, Some(rx), Instant::now(), |line| {
                out.push(line.to_owned());
                Ok(())
            });
            assert!(!dropped);
            out
        };

        // 1. POST /oled with text + mood writes 4 T=3 UART lines (via Priority-2 OLED slot) and updates GET /oled.
        let r1 = call_http(
            &hub,
            "POST",
            "/oled",
            r#"{"text":"Found Totoro!","mood":"happy","source":"llm","ttl_s":60}"#,
        );
        assert!(r1.starts_with("HTTP/1.1 200 OK"), "{r1}");
        let v1: Value = serde_json::from_str(r1.split_once("\r\n\r\n").unwrap().1).unwrap();
        assert_eq!(v1["override_active"], true);
        assert_eq!(v1["mood"], "happy");
        assert_eq!(v1["lines"][1], "Found Totoro!");
        assert!(v1["lines"][2].as_str().unwrap().contains("(\\__/)"));
        // OLED must NOT occupy the motion uart_tx FIFO.
        assert!(uart_rx.try_recv().is_err());
        let uart1 = drain_outbox(&hub, &uart_rx);
        assert_eq!(uart1.len(), 4);
        assert!(uart1[1].contains("Found Totoro!"));

        // 2. Lower-priority activity push does NOT clobber an active LLM override.
        let r2 = call_http(
            &hub,
            "POST",
            "/oled",
            r#"{"text":"Looking...","mood":"curious","source":"activity","ttl_s":20}"#,
        );
        assert!(r2.starts_with("HTTP/1.1 200 OK"), "{r2}");
        let v2: Value = serde_json::from_str(r2.split_once("\r\n\r\n").unwrap().1).unwrap();
        assert_eq!(v2["preserved_override"], true);
        assert_eq!(v2["lines"][1], "Found Totoro!");

        // 3. Critical battery ALWAYS overrides custom OLED screens.
        {
            let mut g = hub.lock().unwrap();
            for i in 0..8u64 {
                g.power.observe(i * 1000, 1_700_000_000 + i, 9.75, false);
            }
            g.force_refresh_oled();
            assert!(
                g.oled_last_lines[0].contains("CRITICAL BATT"),
                "{:?}",
                g.oled_last_lines
            );
        }
        let _ = drain_outbox(&hub, &uart_rx);

        // 4. Clear override + POST /led updates IO4/IO5 and queues T=132 UART command.
        let r3 = call_http(&hub, "POST", "/oled", r#"{"clear":true}"#);
        assert!(r3.starts_with("HTTP/1.1 200 OK"), "{r3}");
        let v3: Value = serde_json::from_str(r3.split_once("\r\n\r\n").unwrap().1).unwrap();
        assert_eq!(v3["override_active"], false);
        let _ = drain_outbox(&hub, &uart_rx);

        let r4 = call_http(&hub, "POST", "/led", r#"{"io4":120,"io5":200}"#);
        assert!(r4.starts_with("HTTP/1.1 200 OK"), "{r4}");
        let led_pkt = uart_rx.try_recv().expect("expected T=132 LED packet");
        assert!(
            led_pkt.contains("\"T\":132")
                && led_pkt.contains("\"IO4\":120")
                && led_pkt.contains("\"IO5\":200"),
            "{led_pkt}"
        );

        // Partial LED update preserves the other channel.
        let r5 = call_http(&hub, "POST", "/led", r#"{"io5":0}"#);
        assert!(r5.starts_with("HTTP/1.1 200 OK"), "{r5}");
        let led_pkt2 = uart_rx.try_recv().expect("expected second T=132 packet");
        assert!(
            led_pkt2.contains("\"IO4\":120") && led_pkt2.contains("\"IO5\":0"),
            "{led_pkt2}"
        );

        // Bitmaps on known fw < 8 return 409 Conflict instead of silently showing text.
        {
            let mut g = hub.lock().unwrap();
            g.esp32_diag = Some(Esp32Diag {
                fw: Some(7),
                ..Default::default()
            });
        }
        let raw_b64 = base64_encode(&[0u8; OLED_BYTES]);
        let r_v7 = call_http(
            &hub,
            "POST",
            "/oled",
            &format!(r#"{{"bitmap_b64":"{raw_b64}","source":"llm","ttl_s":15}}"#),
        );
        assert!(r_v7.starts_with("HTTP/1.1 409"), "{r_v7}");

        // 5. Once ESP32 reports fw >= 8, moused switches to compact T=31 RLE pixel mode
        //    for speech bubbles, multi-line mood preservation, raw + RLE bitmaps, and self-healing.
        {
            let mut g = hub.lock().unwrap();
            g.esp32_diag = Some(Esp32Diag {
                fw: Some(8),
                ..Default::default()
            });
            g.invalidate_oled_hardware_state();
            // Recover power back to normal so speech + custom bitmap render.
            g.power = PowerTracker::new(None);
            g.power.observe(10_000, 1_700_000_010, 12.0, false);
        }
        let r6 = call_http(
            &hub,
            "POST",
            "/oled",
            r#"{"lines":["Hi","there"],"mood":"happy","source":"llm","ttl_s":30}"#,
        );
        assert!(r6.starts_with("HTTP/1.1 200 OK"), "{r6}");
        let v6: Value = serde_json::from_str(r6.split_once("\r\n\r\n").unwrap().1).unwrap();
        assert_eq!(v6["mode"], "pixel");
        assert_eq!(v6["pixel_capable"], true);
        assert_eq!(v6["mood"], "happy");
        assert_eq!(v6["speech_text"], "Hi\nthere");
        assert!(v6["bitmap_b64"].as_str().is_some());
        let px_out = drain_outbox(&hub, &uart_rx);
        assert_eq!(px_out.len(), 1);
        assert!(px_out[0].starts_with("{\"T\":31,\"r\":\""), "{px_out:?}");

        // Custom raw 128x32 bitmap override + unambiguous 512-byte PackBits RLE via bitmap_rle_b64.
        let mut collision: [u8; OLED_BYTES] = std::array::from_fn(|i| i as u8);
        collision[..6].fill(255);
        let packed = crate::oled_pixel::encode_packbits_rle(&collision);
        assert_eq!(packed.len(), OLED_BYTES);
        let rle_b64 = base64_encode(&packed);
        let expected_raw_b64 = base64_encode(&collision);
        let r7 = call_http(
            &hub,
            "POST",
            "/oled",
            &format!(r#"{{"bitmap_rle_b64":"{rle_b64}","source":"llm","ttl_s":0}}"#),
        );
        assert!(r7.starts_with("HTTP/1.1 200 OK"), "{r7}");
        let v7: Value = serde_json::from_str(r7.split_once("\r\n\r\n").unwrap().1).unwrap();
        assert_eq!(v7["custom_bitmap"], true);
        assert_eq!(v7["bitmap_b64"].as_str(), Some(expected_raw_b64.as_str()));

        // Simulate a failed UART write: written_frame must NOT commit and next drain must retry.
        let dropped = drain_uart_outbox_with(&hub, Some(&uart_rx), Instant::now(), |_| {
            Err(io::Error::new(io::ErrorKind::BrokenPipe, "simulated fault"))
        });
        assert!(dropped);
        assert!(hub.lock().unwrap().oled_actor.written_frame().is_none());
        let retry_out = drain_outbox(&hub, &uart_rx);
        assert_eq!(retry_out.len(), 1);
        assert!(retry_out[0].starts_with("{\"T\":31,"), "{retry_out:?}");
        assert_eq!(
            hub.lock().unwrap().oled_actor.written_frame(),
            Some(&collision)
        );
    }

    #[test]
    fn oled_animation_advances_loops_holds_oneshot_and_validates_bounds() {
        let call_http = |hub: &Arc<Mutex<HubState>>, method: &str, path: &str, body: &str| {
            let listener = TcpListener::bind("127.0.0.1:0").unwrap();
            let addr = listener.local_addr().unwrap();
            let hub_bg = Arc::clone(hub);
            let standby = hub.lock().unwrap().standby.clone();
            let camera = Arc::new(CameraStream::new(None));
            let stop = Arc::new(AtomicBool::new(false));
            let srv = thread::spawn(move || {
                let (stream, _) = listener.accept().unwrap();
                handle_http_conn(stream, &hub_bg, &camera, &standby, &stop);
            });
            let resp = if method == "POST" {
                http_post(addr, path, body)
            } else {
                http_get(addr, path)
            };
            srv.join().unwrap();
            resp
        };
        let drain_outbox = |hub: &Arc<Mutex<HubState>>, rx: &Receiver<String>| -> Vec<String> {
            let mut out = Vec::new();
            let dropped = drain_uart_outbox_with(hub, Some(rx), Instant::now(), |line| {
                out.push(line.to_owned());
                Ok(())
            });
            assert!(!dropped);
            out
        };
        let (uart_tx, uart_rx) = mpsc::sync_channel::<String>(UART_QUEUE_CAP);
        let started_at = Instant::now() - Duration::from_secs(10);
        let hub = Arc::new(Mutex::new(HubState::new(
            "test".into(),
            started_at,
            None,
            None,
            60,
            None,
            false,
            None,
            true,
            Some(uart_tx),
        )));

        let mut f0 = [0u8; OLED_BYTES];
        f0[0] = 0x0f;
        let mut f1 = [0u8; OLED_BYTES];
        f1[10] = 0xf0;
        let mut f2 = [0u8; OLED_BYTES];
        f2[20] = 0xaa;
        let rle0 = base64_encode(&crate::oled_pixel::encode_packbits_rle(&f0));
        let rle1 = base64_encode(&crate::oled_pixel::encode_packbits_rle(&f1));
        let rle2 = base64_encode(&crate::oled_pixel::encode_packbits_rle(&f2));

        // Firmware < 8 returns 409 Conflict for custom animations.
        {
            let mut g = hub.lock().unwrap();
            g.esp32_diag = Some(Esp32Diag {
                fw: Some(7),
                ..Default::default()
            });
        }
        let r_old = call_http(
            &hub,
            "POST",
            "/oled",
            &format!(r#"{{"frames_rle_b64":["{rle0}","{rle1}"],"fps":5,"source":"llm"}}"#),
        );
        assert!(r_old.starts_with("HTTP/1.1 409 Conflict"), "{r_old}");

        // Upgrade to fw v8 and test validation errors.
        {
            let mut g = hub.lock().unwrap();
            g.esp32_diag = Some(Esp32Diag {
                fw: Some(8),
                ..Default::default()
            });
            g.power.observe(10_000, 1_700_000_010, 12.0, false);
        }
        let r_bad_fps = call_http(
            &hub,
            "POST",
            "/oled",
            &format!(r#"{{"frames_rle_b64":["{rle0}","{rle1}"],"fps":30}}"#),
        );
        assert!(
            r_bad_fps.starts_with("HTTP/1.1 400 Bad Request"),
            "{r_bad_fps}"
        );
        let r_bad_mix = call_http(
            &hub,
            "POST",
            "/oled",
            &format!(r#"{{"frames_rle_b64":["{rle0}"],"bitmap_rle_b64":"{rle1}"}}"#),
        );
        assert!(
            r_bad_mix.starts_with("HTTP/1.1 400 Bad Request"),
            "{r_bad_mix}"
        );

        // Looping 3-frame RLE animation advances 0 -> 1 -> 2 -> 0 across ticks.
        let r_anim = call_http(
            &hub,
            "POST",
            "/oled",
            &format!(
                r#"{{"frames_rle_b64":["{rle0}","{rle1}","{rle2}"],"frame_delays_ms":[100,150,120],"loop":true,"source":"llm","ttl_s":60}}"#
            ),
        );
        assert!(r_anim.starts_with("HTTP/1.1 200 OK"), "{r_anim}");
        let v_anim: Value = serde_json::from_str(r_anim.split_once("\r\n\r\n").unwrap().1).unwrap();
        assert_eq!(v_anim["custom_bitmap"], true);
        assert_eq!(v_anim["animation"]["frame_count"], 3);
        assert_eq!(v_anim["animation"]["frame_index"], 0);
        assert_eq!(v_anim["animation"]["loop"], true);
        assert_eq!(drain_outbox(&hub, &uart_rx).len(), 1);
        assert_eq!(hub.lock().unwrap().oled_actor.written_frame(), Some(&f0));

        for (expected_idx, expected_fb) in [(1usize, &f1), (2usize, &f2), (0usize, &f0)] {
            {
                let mut g = hub.lock().unwrap();
                let anim = g
                    .oled_override
                    .as_mut()
                    .unwrap()
                    .animation
                    .as_mut()
                    .unwrap();
                anim.frame_started_at = Instant::now() - Duration::from_millis(500);
                g.maybe_refresh_oled();
                assert_eq!(
                    g.oled_override
                        .as_ref()
                        .unwrap()
                        .animation
                        .as_ref()
                        .unwrap()
                        .frame_idx,
                    expected_idx
                );
            }
            assert_eq!(drain_outbox(&hub, &uart_rx).len(), 1);
            assert_eq!(
                hub.lock().unwrap().oled_actor.written_frame(),
                Some(expected_fb)
            );
        }

        // One-shot animation (loop=false) advances to last frame and then emits zero further UART writes.
        let r_once = call_http(
            &hub,
            "POST",
            "/oled",
            &format!(
                r#"{{"frames_rle_b64":["{rle0}","{rle1}"],"frame_ms":100,"loop":false,"source":"llm","ttl_s":60}}"#
            ),
        );
        assert!(r_once.starts_with("HTTP/1.1 200 OK"), "{r_once}");
        let _ = drain_outbox(&hub, &uart_rx);
        {
            let mut g = hub.lock().unwrap();
            let anim = g
                .oled_override
                .as_mut()
                .unwrap()
                .animation
                .as_mut()
                .unwrap();
            anim.frame_started_at = Instant::now() - Duration::from_millis(200);
            g.maybe_refresh_oled();
        }
        assert_eq!(drain_outbox(&hub, &uart_rx).len(), 1);
        assert_eq!(hub.lock().unwrap().oled_actor.written_frame(), Some(&f1));
        {
            let mut g = hub.lock().unwrap();
            let anim = g
                .oled_override
                .as_mut()
                .unwrap()
                .animation
                .as_mut()
                .unwrap();
            anim.frame_started_at = Instant::now() - Duration::from_millis(500);
            g.maybe_refresh_oled();
            assert_eq!(
                g.oled_override
                    .as_ref()
                    .unwrap()
                    .animation
                    .as_ref()
                    .unwrap()
                    .frame_idx,
                1
            );
        }
        assert!(
            drain_outbox(&hub, &uart_rx).is_empty(),
            "finished one-shot animation should not keep sending duplicate UART frames"
        );
    }

    #[test]
    fn oled_stop_priority_preempts_oled_and_survives_full_motion_queue() {
        let (uart_tx, uart_rx) = mpsc::sync_channel::<String>(UART_QUEUE_CAP);
        let started_at = Instant::now() - Duration::from_secs(10);
        let hub = Arc::new(Mutex::new(HubState::new(
            "test".into(),
            started_at,
            None,
            None,
            60,
            None,
            false,
            None,
            true,
            Some(uart_tx.clone()),
        )));

        // Enable v8 pixel mode, park a dense 700-byte persistent bitmap, and start a roam + drive.
        let dense: [u8; OLED_BYTES] = std::array::from_fn(|i| i as u8);
        let dense_b64 = base64_encode(&dense);
        let now_ms = {
            let mut g = hub.lock().unwrap();
            g.esp32_diag = Some(Esp32Diag {
                fw: Some(8),
                ..Default::default()
            });
            g.power.observe(1_000, 1_700_000_001, 12.0, false);
            g.power
                .set_tether_state(TetherState::Disconnected, "operator", 1_000, 1_700_000_001);
            let now_ms = g.mono_ms();
            g.observe_event(StreamEvent::Telemetry {
                mono_ms: now_ms,
                v_volts: 12.0,
                pan_deg: None,
                tilt_deg: None,
                odl_cm: 0.0,
                odr_cm: 0.0,
                el_ticks: Some(0),
                er_ticks: Some(0),
                l_mps: 0.14,
                r_mps: 0.14,
                gz_raw: 0,
                raw_esp32: Some(
                    "{\"T\":1001,\"L\":0.14,\"R\":0.14,\"v\":1200,\"fw\":8,\"ms\":10000,\"stall\":0,\"stalls\":0,\"rec_l\":0,\"rec_r\":0}\r\n"
                        .to_owned(),
                ),
            });
            g.observe_scan_raw(1, now_ms, 0, &crate::motion::tests_helper_clear_scan());
            let (code, _) = g.start_roam(
                now_ms,
                RoamConfig {
                    mode: RoamMode::Cruise,
                    max_speed_mps: 0.14,
                    max_omega_rps: 0.9,
                    max_duration_s: Some(30.0),
                    home_radius_m: Some(1.5),
                    max_distance_m: Some(6.0),
                    ..RoamConfig::default()
                },
            );
            assert_eq!(code, 202);
            let (code_bm, _) = g.apply_oled_request(OledHttpBody {
                bitmap_b64: Some(dense_b64),
                ttl_s: Some(0.0),
                source: Some("llm".to_owned()),
                ..Default::default()
            });
            assert_eq!(code_bm, 200);
            now_ms
        };

        // 1. While actively driving, dense >500 B bitmap must be deferred (not written on wire).
        let mut during_drive = Vec::new();
        drain_uart_outbox_with(&hub, Some(&uart_rx), started_at, |line| {
            during_drive.push(line.to_owned());
            Ok(())
        });
        assert!(
            !during_drive.iter().any(|l| l.contains("\"T\":31")),
            "dense bitmap must be deferred during active driving: {during_drive:?}"
        );

        // 2. Saturate the 64-slot motion queue completely (64/64 nonzero T=1 drive commands),
        //    then trigger an operator stop with active roam + pending dense bitmap.
        for _ in 0..UART_QUEUE_CAP {
            let _ = uart_tx.try_send("{\"T\":1,\"L\":0.150,\"R\":0.150}\n".to_owned());
        }
        {
            let mut g = hub.lock().unwrap();
            let req_us = g.mono_us();
            let stop_ms = req_us / 1_000;
            g.finish_roam(stop_ms, "operator_stop", None);
            let out = g.motion.operator_stop_at_us(stop_ms, req_us);
            g.apply_motion_outputs(stop_ms, out);
        }

        let mut after_stop = Vec::new();
        drain_uart_outbox_with(&hub, Some(&uart_rx), started_at, |line| {
            after_stop.push(line.to_owned());
            Ok(())
        });
        assert!(
            !after_stop.is_empty(),
            "stop must emit wheel zero even when motion FIFO was 64/64 full"
        );
        assert!(
            is_wheel_zero_cmd(&after_stop[0]),
            "FIRST UART command after stop MUST be wheel zero (never OLED or stale drive): {:?}",
            after_stop.first()
        );
        assert!(
            !after_stop.iter().any(|l| is_nonzero_drive_cmd(l)),
            "obsolete nonzero drive commands must be discarded on urgent stop: {after_stop:?}"
        );
        assert!(
            after_stop.iter().any(|l| l.starts_with("{\"T\":31,")),
            "deferred dense bitmap should flush cleanly once stopped: {after_stop:?}"
        );

        // 3. Stale wheel telemetry (> MAX_TELEMETRY_AGE_MS) must NOT select driving animation.
        {
            let g = hub.lock().unwrap();
            let stale_now = now_ms + MAX_TELEMETRY_AGE_MS + 5_000;
            assert!(g.fresh_measured_wheel_speeds(stale_now).is_none());
            assert!(g.active_driving_state(stale_now).is_none());
        }
    }

    #[test]
    fn post_shutdown_validates_confirm_stops_motion_renders_oled_and_invokes_hook_once() {
        let hub = Arc::new(Mutex::new(HubState::new(
            "replay".to_owned(),
            Instant::now(),
            None,
            None,
            0,
            None,
            false,
            None,
            true,
            None,
        )));
        let standby = hub.lock().unwrap().standby.clone();
        let camera = Arc::new(CameraStream::new(None));
        let stop = Arc::new(AtomicBool::new(false));

        let send_http = |method: &str, path: &str, body: &str| -> String {
            let listener = TcpListener::bind("127.0.0.1:0").unwrap();
            let addr = listener.local_addr().unwrap();
            let hub_bg = Arc::clone(&hub);
            let standby_bg = Arc::clone(&standby);
            let camera_bg = Arc::clone(&camera);
            let stop_bg = Arc::clone(&stop);
            let srv = thread::spawn(move || {
                if let Ok((stream, _)) = listener.accept() {
                    handle_http_conn(stream, &hub_bg, &camera_bg, &standby_bg, &stop_bg);
                }
            });
            let mut client = TcpStream::connect(addr).unwrap();
            let _ = client.set_read_timeout(Some(Duration::from_secs(2)));
            let req = format!(
                "{method} {path} HTTP/1.1\r\nHost: localhost\r\nContent-Length: {}\r\n\r\n{body}",
                body.len()
            );
            client.write_all(req.as_bytes()).unwrap();
            let mut resp = String::new();
            let _ = client.read_to_string(&mut resp);
            let _ = srv.join();
            resp
        };

        // 1. Missing/false confirm must return 400.
        let r_bad = send_http("POST", "/shutdown", r#"{"confirm":false}"#);
        assert!(r_bad.starts_with("HTTP/1.1 400"), "{r_bad}");

        // 2. Non-live replay instance without a hook must refuse with 409.
        let r_non_live = send_http("POST", "/shutdown", r#"{"confirm":true}"#);
        assert!(r_non_live.starts_with("HTTP/1.1 409"), "{r_non_live}");

        // 3. Hook failure returns 500 and clears the shutdown latch so retry works.
        hub.lock().unwrap().on_safe_shutdown = Some(Arc::new(|_| Err("sudo exit 1".to_owned())));
        let r_fail = send_http(
            "POST",
            "/shutdown",
            r#"{"confirm":true,"reason":"test_fail"}"#,
        );
        assert!(r_fail.starts_with("HTTP/1.1 500"), "{r_fail}");
        assert!(!hub.lock().unwrap().operator_shutdown_initiated);

        // 4. Hook success returns 202, renders PoweringOff OLED, updates /health, and stays idempotent.
        let calls = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let seen_detail = Arc::new(Mutex::new(String::new()));
        let calls_bg = Arc::clone(&calls);
        let seen_bg = Arc::clone(&seen_detail);
        hub.lock().unwrap().on_safe_shutdown = Some(Arc::new(move |detail| {
            calls_bg.fetch_add(1, Ordering::SeqCst);
            *seen_bg.lock().unwrap() = detail.to_owned();
            Ok(())
        }));

        let r_ok = send_http(
            "POST",
            "/shutdown",
            r#"{"confirm":true,"reason":"operator_desktop"}"#,
        );
        assert!(r_ok.starts_with("HTTP/1.1 202"), "{r_ok}");
        let ok_json: Value = serde_json::from_str(r_ok.split_once("\r\n\r\n").unwrap().1).unwrap();
        assert_eq!(ok_json["ok"], true);
        assert_eq!(ok_json["shutting_down"], true);
        assert_eq!(ok_json["already_shutting_down"], false);
        assert_eq!(calls.load(Ordering::SeqCst), 1);
        assert!(
            seen_detail.lock().unwrap().contains("operator_desktop"),
            "detail={}",
            seen_detail.lock().unwrap()
        );
        assert_eq!(hub.lock().unwrap().oled_last_lines[0], "POWERING OFF PI...");

        let health_raw = send_http("GET", "/health", "");
        let health: Value =
            serde_json::from_str(health_raw.split_once("\r\n\r\n").unwrap().1).unwrap();
        assert_eq!(health["shutting_down"], true);

        // Second call is idempotent and does NOT invoke the hook a second time.
        let r_dup = send_http("POST", "/shutdown", r#"{"confirm":true}"#);
        assert!(r_dup.starts_with("HTTP/1.1 202"), "{r_dup}");
        let dup_json: Value =
            serde_json::from_str(r_dup.split_once("\r\n\r\n").unwrap().1).unwrap();
        assert_eq!(dup_json["already_shutting_down"], true);
        assert_eq!(calls.load(Ordering::SeqCst), 1);
    }

    #[test]
    fn clean_map_reset_rejects_active_motion_stops_wheels_and_includes_frame_metadata() {
        // B4 + B5 regression: POST /map/reset?keep_landmarks=0 during an active drive/step must
        // stop motion and return 409 without stripping barriers, then return 200 with
        // started_unix_s + map_epoch once stationary.
        let hub = Arc::new(Mutex::new(HubState::new(
            "replay".to_owned(),
            Instant::now() - Duration::from_secs(5),
            None,
            None,
            0,
            None,
            false,
            None,
            true,
            None,
        )));
        let standby = hub.lock().unwrap().standby.clone();
        let camera = Arc::new(CameraStream::new(None));
        let stop = Arc::new(AtomicBool::new(false));

        let send_http = |method: &str, path: &str, body: &str| -> String {
            let listener = TcpListener::bind("127.0.0.1:0").unwrap();
            let addr = listener.local_addr().unwrap();
            let hub_bg = Arc::clone(&hub);
            let standby_bg = Arc::clone(&standby);
            let camera_bg = Arc::clone(&camera);
            let stop_bg = Arc::clone(&stop);
            let srv = thread::spawn(move || {
                if let Ok((stream, _)) = listener.accept() {
                    handle_http_conn(stream, &hub_bg, &camera_bg, &standby_bg, &stop_bg);
                }
            });
            let mut client = TcpStream::connect(addr).unwrap();
            let _ = client.set_read_timeout(Some(Duration::from_secs(2)));
            let req = format!(
                "{method} {path} HTTP/1.1\r\nHost: localhost\r\nContent-Length: {}\r\n\r\n{body}",
                body.len()
            );
            client.write_all(req.as_bytes()).unwrap();
            let mut resp = String::new();
            let _ = client.read_to_string(&mut resp);
            let _ = srv.join();
            resp
        };

        {
            let mut g = hub.lock().unwrap();
            let t0 = g.mono_ms();
            g.world
                .upsert_landmark(
                    crate::world::LandmarkUpsert {
                        name: "floor_box".into(),
                        kind: "box".into(),
                        x_m: Some(0.0),
                        y_m: Some(0.7),
                        dx_m: None,
                        dy_m: None,
                        range_m: None,
                        bearing_deg: None,
                        radius_m: 0.12,
                        low_obstacle: true,
                        note: String::new(),
                    },
                    1_700_000_000,
                )
                .unwrap();
            g.sync_world_to_motion();
            g.observe_event(StreamEvent::Telemetry {
                mono_ms: t0,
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
                    "{\"T\":1001,\"L\":0.0,\"R\":0.0,\"v\":1200,\"fw\":8,\"ms\":10000}\r\n"
                        .to_owned(),
                ),
            });
            g.observe_scan_raw(1, t0, 0, &crate::motion::tests_helper_clear_scan());
            let out = g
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
            g.apply_motion_outputs(t0, out);
            assert!(!g.motion.is_idle());
        }

        // 1. Clean reset while driving -> 409 Conflict, stops wheels, keeps landmark barrier intact.
        let r_busy = send_http("POST", "/map/reset?keep_landmarks=0", "{}");
        assert!(r_busy.starts_with("HTTP/1.1 409"), "{r_busy}");
        {
            let g = hub.lock().unwrap();
            assert!(g.motion.is_idle(), "409 clean reset must stop active drive");
            assert_eq!(
                g.world.landmarks().len(),
                1,
                "409 clean reset must NOT strip barriers while motion was active"
            );
        }

        let epoch_before = hub.lock().unwrap().world.map_epoch();

        // 2. Now stationary -> clean reset succeeds with 200 OK, clears landmarks, includes frame metadata.
        let r_ok = send_http("POST", "/map/reset?keep_landmarks=0", "{}");
        assert!(r_ok.starts_with("HTTP/1.1 200"), "{r_ok}");
        let ok_json: Value = serde_json::from_str(r_ok.split_once("\r\n\r\n").unwrap().1).unwrap();
        assert_eq!(ok_json["map_epoch"], epoch_before + 1);
        assert!(ok_json["started_unix_s"].as_u64().is_some());
        assert!(hub.lock().unwrap().world.landmarks().is_empty());
    }

    #[test]
    fn standby_physical_wake_triggers_on_wheel_nudge_and_pickup_tilt_and_respects_safety_guards() {
        let dir = std::env::temp_dir().join(format!(
            "moused-phys-wake-{}-{}",
            std::process::id(),
            Instant::now().elapsed().as_nanos()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let port_disable = dir.join("usb3_port2_disable");
        std::fs::write(&port_disable, "0\n").unwrap();

        let standby = Arc::new(StandbyCoordinator::new(
            300,
            UsbPortPowerControl::from_paths(vec![port_disable.clone()]),
            false,
            false,
            false,
        ));
        let stop = AtomicBool::new(false);
        let hub = Arc::new(Mutex::new(HubState::new(
            "live".to_owned(),
            Instant::now() - Duration::from_secs(10),
            None,
            None,
            60,
            None,
            false,
            None,
            true,
            None,
        )));
        hub.lock().unwrap().standby = Arc::clone(&standby);

        let feed_tel = |mono_ms: u64,
                        seq: u64,
                        esp_ms: u64,
                        gn: u64,
                        v_volts: f64,
                        el: i64,
                        er: i64,
                        ax: i64,
                        ay: i64,
                        az: i64| {
            let v_cv = (v_volts * 100.0).round() as i64;
            let odl = el as f64 * crate::motion::CM_PER_TICK;
            let odr = er as f64 * crate::motion::CM_PER_TICK;
            let raw = format!(
                "{{\"T\":1001,\"seq\":{seq},\"ms\":{esp_ms},\"fw\":8,\"pl\":0,\"pr\":0,\"stall\":0,\"stalls\":0,\"rec_l\":0,\"rec_r\":0,\"L\":0,\"R\":0,\"ax\":{ax},\"ay\":{ay},\"az\":{az},\"gx\":0,\"gy\":0,\"gz\":0,\"gn\":{gn},\"odl\":{odl:.2},\"odr\":{odr:.2},\"el\":{el},\"er\":{er},\"v\":{v_cv},\"ma\":360,\"mw\":4320}}\r\n"
            );
            let ev = crate::parse_esp32_telemetry(&raw, mono_ms)
                .expect("production parser must accept firmware-v8 fixture");
            hub.lock().unwrap().observe_event(ev);
        };

        let drain_wake = || -> bool {
            let pending = hub
                .lock()
                .ok()
                .and_then(|mut g| g.take_pending_physical_wake());
            if let Some((ep, trigger)) = pending {
                wake_from_standby_if_epoch(&standby, &hub, ep, trigger)
            } else {
                false
            }
        };

        // N1: All-zero invalid voltage (`v=0`) must NOT permit physical wake.
        standby
            .enter_standby("idle_timeout", || {}, || false, &stop)
            .unwrap();
        assert_eq!(std::fs::read_to_string(&port_disable).unwrap(), "1\n");
        let mut t = hub.lock().unwrap().mono_ms();
        let mut seq = 1u64;
        let mut gn = 10u64;
        for _ in 0..16 {
            feed_tel(t, seq, 50_000 + t, gn, 0.0, 500, 500, 0, 0, 8_800);
            assert!(!drain_wake());
            t += 50;
            seq += 1;
            gn += 3;
        }
        for el in [660, 680] {
            feed_tel(t, seq, 50_000 + t, gn, 0.0, el, 500, 0, 0, 8_800);
            assert!(!drain_wake(), "invalid v=0 telemetry must block wake");
            t += 50;
            seq += 1;
            gn += 3;
        }

        // Valid 12.0 V frames arm cleanly -> spin front left wheel >= 1.5 cm (~160 ticks) wakes.
        for _ in 0..16 {
            feed_tel(t, seq, 50_000 + t, gn, 12.0, 500, 500, 0, 0, 8_800);
            assert!(!drain_wake());
            t += 50;
            seq += 1;
            gn += 3;
        }
        // Single frame >= 1.5 cm does not wake yet; second distinct frame confirms and wakes.
        feed_tel(t, seq, 50_000 + t, gn, 12.0, 660, 500, 0, 0, 8_800);
        assert!(!drain_wake());
        t += 50;
        seq += 1;
        gn += 3;
        feed_tel(t, seq, 50_000 + t, gn, 12.0, 680, 500, 0, 0, 8_800);
        assert!(drain_wake());
        assert!(!standby.is_standby());
        assert_eq!(std::fs::read_to_string(&port_disable).unwrap(), "0\n");
        assert_eq!(
            standby.snapshot(false).last_reason.as_deref(),
            Some("wake:wheel_nudge")
        );

        // Epoch 2: ESP32 reset zeroes encoders -> must NOT wake; sustained 30 deg tilt wakes
        // AND arms Q1 provisional pickup hold until placed flat & stationary.
        standby
            .enter_standby("operator", || {}, || false, &stop)
            .unwrap();
        for _ in 0..20 {
            t += 50;
            seq += 1;
            gn += 3;
            feed_tel(t, seq, 50_000 + t, gn, 12.0, 680, 500, 0, 0, 8_800);
            assert!(!drain_wake());
        }
        // Simulate ESP32 reboot: esp_ms resets to 100 and encoders jump back to 0.
        t += 50;
        seq = 1;
        gn = 3;
        feed_tel(t, seq, 100, gn, 12.0, 0, 0, 0, 0, 8_800);
        assert!(!drain_wake());
        assert!(standby.is_standby());
        // Re-arm after ESP32 reset.
        for i in 1..=20u64 {
            t += 50;
            seq += 1;
            gn += 3;
            feed_tel(t, seq, 100 + i * 50, gn, 12.0, 0, 0, 0, 0, 8_800);
            assert!(!drain_wake());
        }
        // Tilt 30 deg and hold for >= 400 ms -> wakes with pickup_tilt and arms provisional hold.
        let mut tilt_woke = false;
        for i in 21..=34u64 {
            t += 50;
            seq += 1;
            gn += 3;
            feed_tel(t, seq, 100 + i * 50, gn, 12.0, 0, 0, 4_400, 0, 7_620);
            if drain_wake() {
                tilt_woke = true;
                break;
            }
        }
        assert!(tilt_woke);
        assert_eq!(
            standby.snapshot(false).last_reason.as_deref(),
            Some("wake:pickup_tilt")
        );
        // Q1: While still tilted, motion is blocked by the provisional pickup hold (distinct from lift).
        {
            let g = hub.lock().unwrap();
            assert!(g.pickup_wake_hold.is_active());
            assert_eq!(g.lift.event_id, 0);
            let reason = g
                .motion_block_reason_at(t)
                .expect("tilted rover after pickup_tilt must block motion");
            assert!(reason.contains("provisional hold"), "{reason}");
        }
        // Place flat & stationary for >= 400 ms with fresh `gn` -> provisional hold clears automatically.
        for i in 35..=48u64 {
            t += 50;
            seq += 1;
            gn += 3;
            feed_tel(t, seq, 100 + i * 50, gn, 12.0, 0, 0, 0, 0, 8_800);
        }
        assert!(
            !hub.lock().unwrap().pickup_wake_hold.is_active(),
            "flat stationary placement must clear provisional pickup hold"
        );

        // Epoch 3: B3 deterministic race (gesture extracted -> operator shutdown -> wake_if_epoch
        // must fail and keep USB VBUS off) + N1 immediate raw critical voltage drop (12.0 -> 9.2 V).
        standby
            .enter_standby("operator", || {}, || false, &stop)
            .unwrap();
        for i in 1..=20u64 {
            t += 50;
            seq += 1;
            gn += 3;
            feed_tel(t, seq, 5_000 + i * 50, gn, 12.0, 0, 0, 0, 0, 8_800);
            assert!(!drain_wake());
        }
        // N1: Immediate raw drop to 9.2 V (before 1 s classification debounce) must block wake.
        for (k, el) in [(21u64, 200i64), (22, 240)] {
            t += 50;
            seq += 1;
            gn += 3;
            feed_tel(t, seq, 5_000 + k * 50, gn, 9.2, el, 0, 0, 0, 8_800);
            assert!(
                !drain_wake(),
                "raw critical voltage must immediately block physical wake during debounce"
            );
        }
        // Recover to 12.0 V, re-arm, trigger wheel nudge, extract pending wake, THEN initiate shutdown!
        for i in 23..=45u64 {
            t += 50;
            seq += 1;
            gn += 3;
            feed_tel(t, seq, 5_000 + i * 50, gn, 12.0, 240, 0, 0, 0, 8_800);
            assert!(!drain_wake());
        }
        for (k, el) in [(46u64, 420i64), (47, 450)] {
            t += 50;
            seq += 1;
            gn += 3;
            feed_tel(t, seq, 5_000 + k * 50, gn, 12.0, el, 0, 0, 0, 8_800);
        }
        // Step 1 of B3 race: UART thread takes the pending gesture and releases `hub`.
        let extracted = hub
            .lock()
            .unwrap()
            .take_pending_physical_wake()
            .expect("wheel nudge must have queued pending wake");
        // Step 2 of B3 race: operator shutdown fires before `wake_if_epoch` runs.
        standby.inhibit_physical_wake();
        let _ = hub.lock().unwrap().begin_operator_shutdown("race_test");
        // Step 3 of B3 race: UART thread now tries to execute `wake_from_standby_if_epoch`.
        assert!(
            !wake_from_standby_if_epoch(&standby, &hub, extracted.0, extracted.1),
            "operator shutdown must defeat an already-extracted physical wake"
        );
        assert!(standby.is_standby());
        assert_eq!(std::fs::read_to_string(&port_disable).unwrap(), "1\n");

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn oled_lifted_alert_takes_over_and_restores_variant_a_instrument_bar() {
        let (uart_tx, _uart_rx) = mpsc::sync_channel::<String>(UART_QUEUE_CAP);
        let started_at = Instant::now() - Duration::from_secs(10);
        let mut hub = HubState::new(
            "test".into(),
            started_at,
            None,
            None,
            60,
            None,
            false,
            None,
            true,
            Some(uart_tx),
        );
        // Simulate ESP32 fw v8 telemetry with live battery and power draw.
        let now_ms = hub.mono_ms();
        hub.esp32_diag = Some(Esp32Diag {
            fw: Some(8),
            power_w: Some(4.2),
            ..Default::default()
        });
        hub.power.observe(now_ms, now_unix_s(), 11.84, false);
        hub.refresh_oled_inner(false);
        let idle_fb = *hub
            .oled_actor
            .last_frame()
            .expect("idle Variant A frame rendered");
        let idle_lit: u32 = idle_fb.iter().map(|b| b.count_ones()).sum();
        assert!(
            (200..2000).contains(&idle_lit),
            "expected normal dark-background Variant A frame, got {idle_lit} lit pixels"
        );

        // Trigger a lift cutout while a dense custom bitmap is still pending in the outbox (B2):
        // the lift alert MUST replace the stale custom bitmap and be the very first T=31 frame!
        let mut dense = [0u8; OLED_BYTES];
        for (i, b) in dense.iter_mut().enumerate() {
            *b = ((i * 73 + 19) & 0xFF) as u8;
        }
        let dense_b64 = base64_encode(&dense);
        let (code_bm, _) = hub.apply_oled_request(OledHttpBody {
            bitmap_b64: Some(dense_b64),
            ttl_s: Some(0.0),
            source: Some("llm".to_owned()),
            ..Default::default()
        });
        assert_eq!(code_bm, 200);
        assert!(hub.pending_oled_tx.is_some());

        let lift_ms = hub.mono_ms();
        let unix_s = now_unix_s();
        hub.trigger_lift_cutout(lift_ms, unix_s, 1000, "console_imu");
        assert!(
            hub.oled_dirty,
            "lift cutout must mark OLED dirty immediately"
        );

        let hub_arc = Arc::new(Mutex::new(hub));
        let mut out_lines = Vec::new();
        drain_uart_outbox_with(&hub_arc, None, started_at, |line| {
            out_lines.push(line.to_owned());
            Ok(())
        });
        let first_t31 = out_lines
            .iter()
            .find(|l| l.starts_with("{\"T\":31,"))
            .expect("expected T=31 lift alert frame on first drain");
        assert!(
            first_t31.len() < 400,
            "first OLED frame on lift must be compact ! LIFTED ! alert, not stale 700 B bitmap ({} B)",
            first_t31.len()
        );
        {
            let g = hub_arc.lock().unwrap();
            let lifted_fb = *g.oled_actor.last_frame().unwrap();
            let lifted_lit: u32 = lifted_fb.iter().map(|b| b.count_ones()).sum();
            assert!(
                lifted_lit > 2500,
                "expected full-width inverted ! LIFTED ! alert, got {lifted_lit} lit pixels"
            );
            assert_eq!(g.oled_last_lines[0], "!! LIFTED !!");
        }

        // Clearing via production stationary acknowledgement path restores the OLED cleanly.
        {
            let mut g = hub_arc.lock().unwrap();
            let ack_ms = g.mono_ms() + 300;
            g.observe_event(StreamEvent::Telemetry {
                mono_ms: ack_ms,
                l_mps: 0.0,
                r_mps: 0.0,
                odl_cm: 0.0,
                odr_cm: 0.0,
                v_volts: 11.84,
                pan_deg: Some(0.0),
                tilt_deg: Some(0.0),
                el_ticks: Some(0),
                er_ticks: Some(0),
                gz_raw: 0,
                raw_esp32: Some(r#"{"T":1001,"v":1184,"mw":4200,"fw":8,"ms":1300}"#.to_owned()),
            });
            g.oled_override = None;
            assert!(g.acknowledge_lift_if_stationary(None));
            assert!(g.oled_dirty, "lift acknowledgement must mark OLED dirty");
            g.refresh_oled_inner(false);
            let restored_fb = *g.oled_actor.last_frame().unwrap();
            assert_eq!(restored_fb, idle_fb);
        }
    }

    #[test]
    fn critical_battery_countdown_marks_oled_dirty_even_in_standby() {
        // B3: Entering critical battery during standby must immediately mark OLED dirty and
        // refresh on every countdown second without being suppressed by the 5s standby interval.
        let (uart_tx, _uart_rx) = mpsc::sync_channel::<String>(UART_QUEUE_CAP);
        let started_at = Instant::now() - Duration::from_secs(10);
        let mut hub = HubState::new(
            "test".into(),
            started_at,
            None,
            None,
            10,
            None,
            false,
            None,
            true,
            Some(uart_tx),
        );
        hub.on_safe_shutdown = Some(Arc::new(|_| Ok(())));
        hub.esp32_diag = Some(Esp32Diag {
            fw: Some(8),
            power_w: Some(4.0),
            ..Default::default()
        });
        let stop = AtomicBool::new(false);
        let standby = hub.standby.clone();
        standby
            .enter_standby("operator", || {}, || false, &stop)
            .unwrap();
        hub.refresh_oled_inner(false);
        assert!(!hub.oled_dirty);

        // Drive critical voltage past the debounce threshold so countdown starts.
        let mut t = 20_000u64;
        for _ in 0..8 {
            t += 500;
            hub.observe_event(StreamEvent::Telemetry {
                mono_ms: t,
                l_mps: 0.0,
                r_mps: 0.0,
                odl_cm: 0.0,
                odr_cm: 0.0,
                v_volts: 9.4,
                pan_deg: Some(0.0),
                tilt_deg: Some(0.0),
                el_ticks: Some(0),
                er_ticks: Some(0),
                gz_raw: 0,
                raw_esp32: Some(r#"{"T":1001,"v":940,"mw":4000,"fw":8}"#.to_owned()),
            });
        }
        assert!(
            hub.oled_dirty,
            "entering critical battery state during standby must immediately mark OLED dirty"
        );
        hub.refresh_oled_inner(false);
        assert!(!hub.oled_dirty);
        let first_rem = hub.power.snapshot().critical_shutdown_in_s;
        assert!(
            first_rem.is_some_and(|r| r >= 2),
            "expected active countdown > 1s, got {first_rem:?}"
        );

        // Advancing 1.1 s must tick the countdown down and mark OLED dirty again during standby.
        t += 1_100;
        hub.observe_event(StreamEvent::Telemetry {
            mono_ms: t,
            l_mps: 0.0,
            r_mps: 0.0,
            odl_cm: 0.0,
            odr_cm: 0.0,
            v_volts: 9.4,
            pan_deg: Some(0.0),
            tilt_deg: Some(0.0),
            el_ticks: Some(0),
            er_ticks: Some(0),
            gz_raw: 0,
            raw_esp32: Some(r#"{"T":1001,"v":940,"mw":4000,"fw":8}"#.to_owned()),
        });
        let _ = hub.power.poll_safe_shutdown(t, now_unix_s());
        assert!(
            hub.power.snapshot().critical_shutdown_in_s < first_rem,
            "countdown should decrement from {first_rem:?} to {:?}",
            hub.power.snapshot().critical_shutdown_in_s
        );
        assert!(
            hub.oled_dirty,
            "countdown decrement during standby must mark OLED dirty immediately"
        );
        hub.refresh_oled_inner(false);
        let crit_fb = *hub.oled_actor.last_frame().unwrap();
        let lit: u32 = crit_fb.iter().map(|b| b.count_ones()).sum();
        assert!(lit > 2500, "critical countdown must render inverted alert");
    }

    #[test]
    fn charger_attach_wakes_standby_without_pickup_hold_and_respects_guards() {
        let dir = std::env::temp_dir().join(format!(
            "moused-charger-wake-{}-{}",
            std::process::id(),
            Instant::now().elapsed().as_nanos()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let port_disable = dir.join("usb1-port1-disable");
        std::fs::write(&port_disable, "0\n").unwrap();
        let usb = UsbPortPowerControl::from_paths(vec![port_disable.clone()]);
        let standby = Arc::new(StandbyCoordinator::new(300, usb, false, false, false));
        let stop = AtomicBool::new(false);
        let started_at = Instant::now() - Duration::from_secs(60);
        let hub = Arc::new(Mutex::new(HubState::new(
            "test".into(),
            started_at,
            None,
            None,
            0,
            None,
            false,
            None,
            true,
            None,
        )));
        hub.lock().unwrap().standby = Arc::clone(&standby);

        let make_fw8_tel = |mono_ms: u64, seq: u64, v_volts: f64, ma: i64| -> StreamEvent {
            let v_cv = (v_volts * 100.0).round() as i64;
            let mw = ((v_volts * ma as f64).round()) as i64;
            let raw = format!(
                "{{\"T\":1001,\"seq\":{seq},\"ms\":{},\"fw\":8,\"pl\":0,\"pr\":0,\"stall\":0,\"stalls\":0,\"rec_l\":0,\"rec_r\":0,\"L\":0,\"R\":0,\"ax\":0,\"ay\":0,\"az\":8800,\"gx\":0,\"gy\":0,\"gz\":0,\"gn\":{},\"odl\":0.00,\"odr\":0.00,\"el\":0,\"er\":0,\"v\":{v_cv},\"ma\":{ma},\"mw\":{mw}}}\r\n",
                50_000 + mono_ms,
                seq * 3
            );
            crate::parse_esp32_telemetry(&raw, mono_ms)
                .expect("production parser must accept firmware-v8 fixture")
        };

        let feed_tel = |mono_ms: u64, seq: u64, v_volts: f64, ma: i64| {
            let ev = make_fw8_tel(mono_ms, seq, v_volts, ma);
            hub.lock().unwrap().observe_event(ev);
        };

        let drain_wake = || -> bool {
            let pending = hub
                .lock()
                .ok()
                .and_then(|mut g| g.take_pending_physical_wake());
            if let Some((ep, trigger)) = pending {
                wake_from_standby_if_epoch(&standby, &hub, ep, trigger)
            } else {
                false
            }
        };

        // 1. Settled in low-power standby at 11.39 V (~57% SoC on empirical Molicel P28A curve),
        //    then plug in charger (+0.37 V).
        standby
            .enter_standby("idle_timeout", || {}, || false, &stop)
            .unwrap();
        assert_eq!(std::fs::read_to_string(&port_disable).unwrap(), "1\n");
        let mut t = hub.lock().unwrap().mono_ms();
        let mut seq = 1u64;
        for _ in 0..160 {
            feed_tel(t, seq, 11.39, 380);
            assert!(!drain_wake());
            t += 50;
            seq += 1;
        }
        let pre_soc = hub.lock().unwrap().power.snapshot().soc_pct;
        assert!((55.0..=59.0).contains(&pre_soc), "got {pre_soc}");

        let mut woke = false;
        for _ in 0..140 {
            feed_tel(t, seq, 11.76, 380);
            if drain_wake() {
                woke = true;
                break;
            }
            t += 50;
            seq += 1;
        }
        assert!(woke, "ChargerAttached in standby must wake the rover");
        assert!(!standby.is_standby());
        assert_eq!(std::fs::read_to_string(&port_disable).unwrap(), "0\n");
        assert_eq!(
            standby.snapshot(false).last_reason.as_deref(),
            Some("wake:charger_attached")
        );
        {
            let g = hub.lock().unwrap();
            assert!(
                !g.pickup_wake_hold.is_active(),
                "charger wake must not arm provisional pickup hold"
            );
            assert!(
                (g.power.snapshot().soc_pct - pre_soc).abs() <= 0.5,
                "SoC must remain anchored across charger wake: pre={pre_soc}, cur={}",
                g.power.snapshot().soc_pct
            );
        }

        // 2. Option 1 behavior: returning to standby after idle while still plugged in must stay
        //    asleep (no repeated wake while already charging).
        standby
            .enter_standby("idle_timeout", || {}, || false, &stop)
            .unwrap();
        assert_eq!(std::fs::read_to_string(&port_disable).unwrap(), "1\n");
        for _ in 0..60 {
            t += 50;
            seq += 1;
            feed_tel(t, seq, 11.82, 380);
            assert!(
                !drain_wake(),
                "must stay in standby while already charging after idle return"
            );
        }
        assert!(standby.is_standby());

        // 3. Guard: operator shutdown blocks charger wake even if ChargerAttached fires.
        //    Detach first, re-enter standby with operator_shutdown_initiated, then attach.
        standby.wake("test_reset");
        for _ in 0..200 {
            t += 50;
            seq += 1;
            feed_tel(t, seq, 11.35, 450);
        }
        assert_eq!(
            hub.lock().unwrap().power.snapshot().state,
            crate::power::PowerState::Discharging
        );
        standby
            .enter_standby("idle_timeout", || {}, || false, &stop)
            .unwrap();
        hub.lock().unwrap().operator_shutdown_initiated = true;
        for _ in 0..140 {
            t += 50;
            seq += 1;
            feed_tel(t, seq, 11.78, 380);
            assert!(
                !drain_wake(),
                "operator shutdown must inhibit charger standby wake"
            );
        }
        assert!(standby.is_standby());

        // 4. Guard: charger attach while pack is still critical (<= 10.10 V) must not energize USB.
        hub.lock().unwrap().operator_shutdown_initiated = false;
        let crit_hub = Arc::new(Mutex::new(HubState::new(
            "test".into(),
            started_at,
            None,
            None,
            30,
            None,
            false,
            None,
            true,
            None,
        )));
        let crit_standby = Arc::new(StandbyCoordinator::new(
            300,
            UsbPortPowerControl::disabled(),
            false,
            false,
            false,
        ));
        crit_hub.lock().unwrap().standby = Arc::clone(&crit_standby);
        crit_standby
            .enter_standby("idle_timeout", || {}, || false, &stop)
            .unwrap();
        let mut ct = crit_hub.lock().unwrap().mono_ms();
        let mut cseq = 1u64;
        for _ in 0..160 {
            crit_hub
                .lock()
                .unwrap()
                .observe_event(make_fw8_tel(ct, cseq, 9.70, 380));
            ct += 50;
            cseq += 1;
        }
        for _ in 0..140 {
            crit_hub
                .lock()
                .unwrap()
                .observe_event(make_fw8_tel(ct, cseq, 10.08, 380));
            let pending = crit_hub.lock().unwrap().take_pending_physical_wake();
            assert!(
                pending.is_none(),
                "still-critical voltage (10.08V <= 10.10V) must not wake USB VBUS on attach"
            );
            ct += 50;
            cseq += 1;
        }
        assert_eq!(
            crit_hub.lock().unwrap().power.snapshot().state,
            crate::power::PowerState::Charging,
            "charger attach itself should still commit at 9.70->10.08V"
        );
        assert!(crit_standby.is_standby());

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn charger_attach_preserves_simultaneous_pickup_hold_standby_entry_race_and_critical_recovery()
    {
        let stop = AtomicBool::new(false);
        let started_at = Instant::now() - Duration::from_secs(60);

        let make_fw8_imu_tel = |mono_ms: u64,
                                seq: u64,
                                v_volts: f64,
                                ma: i64,
                                ax: i64,
                                az: i64|
         -> StreamEvent {
            let v_cv = (v_volts * 100.0).round() as i64;
            let mw = ((v_volts * ma as f64).round()) as i64;
            let raw = format!(
                "{{\"T\":1001,\"seq\":{seq},\"ms\":{},\"fw\":8,\"pl\":0,\"pr\":0,\"stall\":0,\"stalls\":0,\"rec_l\":0,\"rec_r\":0,\"L\":0,\"R\":0,\"ax\":{ax},\"ay\":0,\"az\":{az},\"gx\":0,\"gy\":0,\"gz\":0,\"gn\":{},\"odl\":0.00,\"odr\":0.00,\"el\":0,\"er\":0,\"v\":{v_cv},\"ma\":{ma},\"mw\":{mw}}}\r\n",
                50_000 + mono_ms,
                seq * 3
            );
            crate::parse_esp32_telemetry(&raw, mono_ms).unwrap()
        };

        // 1. B1: Simultaneous PickupTilt (30 deg for 400 ms) and ChargerAttached on the same frame
        //    must wake via `pickup_tilt`, arm `pickup_wake_hold`, and keep blocking motion after
        //    unplug + operator disconnect confirmation while still tilted.
        let b1_standby = Arc::new(StandbyCoordinator::new(
            300,
            UsbPortPowerControl::disabled(),
            false,
            false,
            false,
        ));
        let b1_hub = Arc::new(Mutex::new(HubState::new(
            "test".into(),
            started_at,
            None,
            None,
            0,
            None,
            false,
            None,
            true,
            None,
        )));
        b1_hub.lock().unwrap().standby = Arc::clone(&b1_standby);
        b1_standby
            .enter_standby("idle_timeout", || {}, || false, &stop)
            .unwrap();
        let t0 = b1_hub.lock().unwrap().mono_ms();
        let mut seq = 1u64;
        // 8 s flat standby baseline at 11.39 V (locks parked gravity baseline).
        for step in 0..160u64 {
            let ms = t0 + step * 50;
            b1_hub
                .lock()
                .unwrap()
                .observe_event(make_fw8_imu_tel(ms, seq, 11.39, 380, 0, 8_800));
            assert!(
                b1_hub
                    .lock()
                    .unwrap()
                    .take_pending_physical_wake()
                    .is_none()
            );
            seq += 1;
        }
        // Step charger voltage at +8,000 ms (confirms at +11,100 ms) and begin 30 deg tilt at
        // +10,700 ms (also confirms at +11,100 ms on the exact same frame).
        let mut woke_reason = None;
        for step in 160..=240u64 {
            let ms = t0 + step * 50;
            let (ax, az) = if ms >= t0 + 10_700 {
                (4_400, 7_621) // ~30 deg tilt
            } else {
                (0, 8_800)
            };
            b1_hub
                .lock()
                .unwrap()
                .observe_event(make_fw8_imu_tel(ms, seq, 11.76, 380, ax, az));
            let pending = b1_hub.lock().unwrap().take_pending_physical_wake();
            if let Some((ep, trig)) = pending {
                assert!(wake_from_standby_if_epoch(&b1_standby, &b1_hub, ep, trig));
                woke_reason = Some(trig.reason);
                break;
            }
            seq += 1;
        }
        assert_eq!(
            woke_reason,
            Some(PhysicalWakeReason::PickupTilt),
            "simultaneous pickup must take priority over ChargerAttached"
        );
        assert!(
            b1_hub.lock().unwrap().pickup_wake_hold.is_active(),
            "pickup_wake_hold must be armed on simultaneous pickup + attach"
        );
        // Simulate unplug + operator confirm while still tilted: pickup hold must still block motion!
        let mut ms = t0 + 12_000;
        for _ in 0..160u64 {
            b1_hub
                .lock()
                .unwrap()
                .observe_event(make_fw8_imu_tel(ms, seq, 11.35, 450, 4_400, 7_621));
            ms += 50;
            seq += 1;
        }
        {
            let mut g = b1_hub.lock().unwrap();
            let _ = g.power.set_tether_state(
                crate::power::TetherState::Disconnected,
                "operator",
                ms,
                now_unix_s(),
            );
            let block = g.motion_block_reason_at(ms);
            assert!(
                block.as_deref().is_some_and(|r| r.contains("pickup wake")),
                "pickup hold must still block motion after unplug while tilted, got {block:?}"
            );
        }

        // 2. N1: Standby-entry cleanup (`on_standby_entered`) must preserve a wake already queued
        //    for the newly settled epoch between epoch publication and acquiring `HubState`.
        let n1_standby = Arc::new(StandbyCoordinator::new(
            300,
            UsbPortPowerControl::disabled(),
            false,
            false,
            false,
        ));
        let n1_hub = Arc::new(Mutex::new(HubState::new(
            "test".into(),
            started_at,
            None,
            None,
            0,
            None,
            false,
            None,
            true,
            None,
        )));
        n1_hub.lock().unwrap().standby = Arc::clone(&n1_standby);
        n1_standby
            .enter_standby("operator", || {}, || false, &stop)
            .unwrap();
        let new_epoch = n1_standby.settled_standby_epoch().unwrap();
        let mut nt = n1_hub.lock().unwrap().mono_ms();
        let mut nseq = 1u64;
        for _ in 0..160 {
            n1_hub
                .lock()
                .unwrap()
                .observe_event(make_fw8_imu_tel(nt, nseq, 11.39, 380, 0, 8_800));
            nt += 50;
            nseq += 1;
        }
        for _ in 0..140 {
            n1_hub
                .lock()
                .unwrap()
                .observe_event(make_fw8_imu_tel(nt, nseq, 11.76, 380, 0, 8_800));
            if n1_hub.lock().unwrap().pending_physical_wake.is_some() {
                break;
            }
            nt += 50;
            nseq += 1;
        }
        assert!(n1_hub.lock().unwrap().pending_physical_wake.is_some());
        // Now the standby-entry caller runs `on_standby_entered(new_epoch)` AFTER the wake queued.
        n1_hub.lock().unwrap().on_standby_entered(new_epoch);
        let pending = n1_hub.lock().unwrap().take_pending_physical_wake();
        assert!(
            pending.is_some(),
            "on_standby_entered must preserve pending wake belonging to the newly settled epoch"
        );
        let (ep, trig) = pending.unwrap();
        assert!(wake_from_standby_if_epoch(&n1_standby, &n1_hub, ep, trig));
        assert!(!n1_standby.is_standby());

        // 3. N2: ChargerAttached while level == Critical (9.95 -> 10.45 V) followed shortly by
        //    BatteryRecovered wakes cleanly once voltage clears critical; detaching before
        //    recovery cancels the deferred wake.
        let n2_standby = Arc::new(StandbyCoordinator::new(
            300,
            UsbPortPowerControl::disabled(),
            false,
            false,
            false,
        ));
        let n2_hub = Arc::new(Mutex::new(HubState::new(
            "test".into(),
            started_at,
            None,
            None,
            30,
            None,
            false,
            None,
            true,
            None,
        )));
        n2_hub.lock().unwrap().standby = Arc::clone(&n2_standby);
        n2_standby
            .enter_standby("idle_timeout", || {}, || false, &stop)
            .unwrap();
        let mut t2 = n2_hub.lock().unwrap().mono_ms();
        let mut s2 = 1u64;
        // 8 s critical standby at 9.95 V.
        for _ in 0..160 {
            n2_hub
                .lock()
                .unwrap()
                .observe_event(make_fw8_imu_tel(t2, s2, 9.95, 380, 0, 8_800));
            assert!(
                n2_hub
                    .lock()
                    .unwrap()
                    .take_pending_physical_wake()
                    .is_none()
            );
            t2 += 50;
            s2 += 1;
        }
        assert_eq!(
            n2_hub.lock().unwrap().power.snapshot().level,
            crate::power::BatteryLevel::Critical
        );
        // Step up to 10.18 V (still below CRIT_EXIT_V=10.25 -> ChargerAttached fires while still
        // Critical, so wake must stay deferred), then climb to 10.45 V -> BatteryRecovered wakes!
        let mut attached_while_crit = false;
        for _ in 0..140 {
            n2_hub
                .lock()
                .unwrap()
                .observe_event(make_fw8_imu_tel(t2, s2, 10.18, 380, 0, 8_800));
            assert!(
                n2_hub
                    .lock()
                    .unwrap()
                    .take_pending_physical_wake()
                    .is_none(),
                "must stay asleep while level is still Critical"
            );
            if n2_hub.lock().unwrap().power.snapshot().state == crate::power::PowerState::Charging {
                attached_while_crit = true;
            }
            t2 += 50;
            s2 += 1;
        }
        assert!(attached_while_crit);
        assert!(n2_standby.is_standby());

        let mut woke_on_recovery = false;
        for _ in 0..80 {
            n2_hub
                .lock()
                .unwrap()
                .observe_event(make_fw8_imu_tel(t2, s2, 10.45, 380, 0, 8_800));
            let pending = n2_hub.lock().unwrap().take_pending_physical_wake();
            if let Some((ep, trig)) = pending {
                assert!(wake_from_standby_if_epoch(&n2_standby, &n2_hub, ep, trig));
                assert_eq!(trig.reason, PhysicalWakeReason::ChargerAttached);
                woke_on_recovery = true;
                break;
            }
            t2 += 50;
            s2 += 1;
        }
        assert!(
            woke_on_recovery,
            "deferred ChargerAttached wake must fire once BatteryRecovered clears Critical"
        );
        assert!(!n2_standby.is_standby());
    }

    #[test]
    fn standby_charge_target_alert_wakes_queues_console_chime_and_serves_console_display() {
        let stop = AtomicBool::new(false);
        let started_at = Instant::now() - Duration::from_secs(60);
        let standby = Arc::new(StandbyCoordinator::new(
            300,
            UsbPortPowerControl::disabled(),
            false,
            false,
            false,
        ));
        let hub = Arc::new(Mutex::new(HubState::new(
            "live".into(),
            started_at,
            None,
            None,
            0,
            None,
            false,
            None,
            true,
            None,
        )));
        {
            let mut g = hub.lock().unwrap();
            g.standby = Arc::clone(&standby);
            g.power.set_charge_alert_soc_pct(Some(90.0));
            g.console = Some(console::ConsoleState::new("auto".to_owned()));
        }

        let make_fw8_tel = |mono_ms: u64, seq: u64, v_volts: f64, ma: i64| -> StreamEvent {
            let v_cv = (v_volts * 100.0).round() as i64;
            let mw = ((v_volts * ma as f64).round()) as i64;
            let raw = format!(
                "{{\"T\":1001,\"seq\":{seq},\"ms\":{},\"fw\":8,\"pl\":0,\"pr\":0,\"stall\":0,\"stalls\":0,\"rec_l\":0,\"rec_r\":0,\"L\":0,\"R\":0,\"ax\":0,\"ay\":0,\"az\":8800,\"gx\":0,\"gy\":0,\"gz\":0,\"gn\":{},\"odl\":0.00,\"odr\":0.00,\"el\":0,\"er\":0,\"v\":{v_cv},\"ma\":{ma},\"mw\":{mw}}}\r\n",
                50_000 + mono_ms,
                seq * 3
            );
            crate::parse_esp32_telemetry(&raw, mono_ms).unwrap()
        };

        // 1. Discharge baseline at 11.39 V, attach charger at 11.76 V while awake, then enter standby.
        let mut t = 60_000u64;
        let mut seq = 1u64;
        for _ in 0..160u64 {
            hub.lock()
                .unwrap()
                .observe_event(make_fw8_tel(t, seq, 11.39, 380));
            t += 50;
            seq += 1;
        }
        for _ in 0..160u64 {
            hub.lock()
                .unwrap()
                .observe_event(make_fw8_tel(t, seq, 11.76, 380));
            t += 50;
            seq += 1;
        }
        assert_eq!(
            hub.lock().unwrap().power.snapshot().state,
            crate::power::PowerState::Charging
        );
        standby
            .enter_standby("idle_timeout", || {}, || false, &stop)
            .unwrap();
        let ep = standby.settled_standby_epoch().unwrap();
        hub.lock().unwrap().on_standby_entered(ep);
        hub.lock().unwrap().console.as_mut().unwrap().connected = false;

        // 2. Climb past 90% SoC while in standby -> wakes with ChargeTargetReached & queues chime.
        let mut wake_trig = None;
        for i in 1..=2400u64 {
            t += 1_000;
            seq += 1;
            let v = (11.76 + (12.52 - 11.76) * (i as f64 / 2400.0)).min(12.52);
            hub.lock()
                .unwrap()
                .observe_event(make_fw8_tel(t, seq, v, 380));
            let pending = hub.lock().unwrap().take_pending_physical_wake();
            if let Some((wake_ep, trig)) = pending {
                assert!(wake_from_standby_if_epoch(&standby, &hub, wake_ep, trig));
                wake_trig = Some(trig);
                break;
            }
        }
        assert_eq!(
            wake_trig.map(|tr| tr.reason),
            Some(PhysicalWakeReason::ChargeTargetReached),
            "crossing 90% charge target during standby must wake once with ChargeTargetReached"
        );
        assert!(!standby.is_standby());
        {
            let g = hub.lock().unwrap();
            assert!(g.power.snapshot().charge_alert_reached);
            assert!(
                g.console.as_ref().unwrap().pending_charge_alert.is_some(),
                "console must retain pending charge alert for post-wake handshake delivery"
            );
        }

        // 3. Verify HTTP /health, /metrics, and /console expose charge alert & live display payload.
        let call_http = |method: &str, path: &str, body: &str| -> String {
            let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
            let addr = listener.local_addr().unwrap();
            let hub_bg = Arc::clone(&hub);
            let standby_bg = Arc::clone(&standby);
            let camera = Arc::new(CameraStream::new(None));
            let stop_http = Arc::new(AtomicBool::new(false));
            let srv = thread::spawn(move || {
                let (stream, _) = listener.accept().unwrap();
                handle_http_conn(stream, &hub_bg, &camera, &standby_bg, &stop_http);
            });
            let resp = if method == "POST" {
                http_post(addr, path, body)
            } else {
                http_get(addr, path)
            };
            srv.join().unwrap();
            resp
        };

        let health_raw = call_http("GET", "/health", "");
        let health: Value =
            serde_json::from_str(health_raw.split_once("\r\n\r\n").unwrap().1).unwrap();
        assert_eq!(health["charge_alert_soc_pct"], 90.0);
        assert_eq!(health["charge_alert_reached"], true);

        let metrics_raw = call_http("GET", "/metrics", "");
        assert!(
            metrics_raw.contains("mouse_battery_charge_alert_soc_pct 90.0"),
            "{metrics_raw}"
        );
        assert!(
            metrics_raw.contains("mouse_battery_charge_alert_reached 1"),
            "{metrics_raw}"
        );

        let console_raw = call_http("GET", "/console", "");
        let console_json: Value =
            serde_json::from_str(console_raw.split_once("\r\n\r\n").unwrap().1).unwrap();
        assert_eq!(console_json["standby_usb_off"], false);
        assert_eq!(console_json["display"]["mood"], "happy");
        assert_eq!(console_json["display"]["pill"], "CHARGED");

        // 4. Unplug + POST /tether disconnected clears charge_alert_reached and console alert.
        for _ in 0..200u64 {
            t += 50;
            seq += 1;
            hub.lock()
                .unwrap()
                .observe_event(make_fw8_tel(t, seq, 11.40, 380));
        }
        hub.lock().unwrap().started_at = Instant::now() - Duration::from_millis(t);
        let tether_resp = call_http("POST", "/tether", r#"{"state":"disconnected"}"#);
        assert!(
            tether_resp.starts_with("HTTP/1.1 200 OK"),
            "unexpected tether resp: {tether_resp}"
        );
        {
            let g = hub.lock().unwrap();
            assert!(!g.power.snapshot().charge_alert_reached);
            assert!(g.console.as_ref().unwrap().pending_charge_alert.is_none());
        }

        // 5. Operator shutdown clears any queued console charge alert and chime immediately.
        hub.lock()
            .unwrap()
            .console
            .as_mut()
            .unwrap()
            .trigger_charge_alert(95, 90, Instant::now());
        let (_ev, io) = hub.lock().unwrap().begin_operator_shutdown("test");
        drop(io);
        assert!(
            hub.lock()
                .unwrap()
                .console
                .as_ref()
                .unwrap()
                .pending_charge_alert
                .is_none()
        );
        assert!(
            hub.lock()
                .unwrap()
                .console
                .as_ref()
                .unwrap()
                .pending_charge_chime
                .is_none()
        );

        // 6. B3: GPIO switch unplug at lower voltage clears console banner & charge alert
        //    immediately even when no inferred ChargerDetached event is emitted.
        let gpio_dir =
            std::env::temp_dir().join(format!("mouse-gpio-charge-alert-{}", std::process::id()));
        let _ = std::fs::create_dir_all(&gpio_dir);
        let gpio_file = gpio_dir.join("tether_gpio");
        std::fs::write(&gpio_file, "1\n").unwrap();
        let gpio_hub = Arc::new(Mutex::new(HubState::new(
            "live".into(),
            started_at,
            None,
            None,
            0,
            Some(gpio_file.clone()),
            false,
            None,
            true,
            None,
        )));
        {
            let mut g = gpio_hub.lock().unwrap();
            g.power.set_charge_alert_soc_pct(Some(90.0));
            let mut c = console::ConsoleState::new("auto".to_owned());
            c.connected = true;
            c.session_ready = true;
            g.console = Some(c);
            g.observe_event(make_fw8_tel(60_000, 1, 12.23, 450));
            // Trigger banner explicitly at lower charging plateau.
            g.console
                .as_mut()
                .unwrap()
                .trigger_charge_alert(90, 90, Instant::now());
            assert!(g.console.as_ref().unwrap().charge_alert_banner.is_some());
        }
        std::fs::write(&gpio_file, "0\n").unwrap();
        {
            let mut g = gpio_hub.lock().unwrap();
            g.refresh_tether_gpio(true);
            assert!(g.console.as_ref().unwrap().charge_alert_banner.is_none());
            assert!(g.console.as_ref().unwrap().pending_charge_chime.is_none());
            assert!(!g.power.snapshot().charge_alert_reached);
            let disp = console::build_telemetry_value(&mut g, None);
            assert_ne!(disp["pill"], "CHARGED");
        }
        let _ = std::fs::remove_dir_all(&gpio_dir);

        // 7. B4: Target crossing occurring mid-`enter_standby()` (while USB workers are still
        //    pausing and `settled_standby_epoch()` is None) must still wake once entry settles!
        let mid_standby = Arc::new(StandbyCoordinator::new(
            300,
            UsbPortPowerControl::disabled(),
            true, // has_lidar: holds enter_standby() until set_lidar_paused(true)
            false,
            false,
        ));
        let mid_hub = Arc::new(Mutex::new(HubState::new(
            "live".into(),
            started_at,
            None,
            None,
            0,
            None,
            false,
            None,
            true,
            None,
        )));
        {
            let mut g = mid_hub.lock().unwrap();
            g.standby = Arc::clone(&mid_standby);
            g.power.set_charge_alert_soc_pct(Some(90.0));
            g.console = Some(console::ConsoleState::new("auto".to_owned()));
        }
        let mut mt = 60_000u64;
        let mut mseq = 1u64;
        for _ in 0..160u64 {
            mid_hub
                .lock()
                .unwrap()
                .observe_event(make_fw8_tel(mt, mseq, 11.39, 380));
            mt += 50;
            mseq += 1;
        }
        // Climb right below 90% (~89.2%) while awake on charger.
        for i in 1..=3000u64 {
            mt += 1_000;
            mseq += 1;
            let v = (11.76 + (12.52 - 11.76) * (i as f64 / 2400.0)).min(12.52);
            mid_hub
                .lock()
                .unwrap()
                .observe_event(make_fw8_tel(mt, mseq, v, 380));
            if mid_hub.lock().unwrap().power.snapshot().soc_pct >= 89.2 {
                break;
            }
        }
        assert!(
            mid_hub.lock().unwrap().power.snapshot().soc_pct >= 89.0,
            "pre-standby ramp should be right below 90%, got {}",
            mid_hub.lock().unwrap().power.snapshot().soc_pct
        );
        assert!(
            !mid_hub
                .lock()
                .unwrap()
                .power
                .snapshot()
                .charge_alert_reached
        );

        // Start enter_standby() in background; it blocks waiting for lidar_paused=true.
        let sb_bg = Arc::clone(&mid_standby);
        let enter_thr = thread::spawn(move || {
            let s = AtomicBool::new(false);
            sb_bg.enter_standby("idle_timeout", || {}, || false, &s)
        });
        let wait_deadline = Instant::now() + Duration::from_secs(1);
        while mid_standby.standby_entry_attempt().is_none() && Instant::now() < wait_deadline {
            thread::sleep(Duration::from_millis(5));
        }
        assert!(mid_standby.standby_entry_attempt().is_some());
        assert!(mid_standby.settled_standby_epoch().is_none());

        // Cross 90% target while standby entry is in progress!
        let mut crossed = false;
        for _ in 0..400u64 {
            mt += 1_000;
            mseq += 1;
            mid_hub
                .lock()
                .unwrap()
                .observe_event(make_fw8_tel(mt, mseq, 12.52, 380));
            if mid_hub
                .lock()
                .unwrap()
                .power
                .snapshot()
                .charge_alert_reached
            {
                crossed = true;
                break;
            }
        }
        assert!(crossed, "expected target crossing during standby entry");

        // Now release lidar pause so enter_standby() completes and publishes settled_standby_epoch.
        mid_standby.set_lidar_paused(true);
        enter_thr.join().unwrap().unwrap();
        let settled_ep = mid_standby.settled_standby_epoch().unwrap();
        mid_hub.lock().unwrap().on_standby_entered(settled_ep);
        let pending = mid_hub.lock().unwrap().take_pending_physical_wake();
        assert_eq!(
            pending.map(|(ep, tr)| (ep, tr.reason)),
            Some((settled_ep, PhysicalWakeReason::ChargeTargetReached)),
            "target crossing during enter_standby() must wake as soon as the epoch settles"
        );
    }
}
