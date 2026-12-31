//! Stage 2 persistent Pi-local Motion & Gimbal Supervisor for `moused`.
//!
//! Pure, hardware-independent state machine (zero sockets, devices, or sleeps) that owns:
//! - 10 Hz LD19 swept-shoulder forward obstacle Reflex (`mouse_sim::ld19`).
//! - Bounded single-step moves (`forward:M`, `pivot:DEG`) closed on `0.12 mm` raw encoder
//!   ticks (`el`/`er`) and calibrated ICM-20948 gyro Z, with S-curve starts, 5-sample
//!   verified-rest settling, and Motion Lab-compatible trace recording.
//! - Leased continuous velocity/arc driving (`v_mps`, `omega_rps`) with acceleration &
//!   steering rate limits and instant unsmoothed safety stops on lease expiry, `POST /stop`,
//!   obstacle veto, stale sensors, or low battery.
//! - Safe pan/tilt gimbal command bounds (`T=133`).

use std::collections::{BTreeMap, VecDeque};
use std::fmt::Write as _;

use mouse_sim::{
    effectiveness::Fix,
    ld19,
    rig::{CameraMount, SensorRig},
};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

use crate::effectiveness::{
    EffectivenessAction, EffectivenessEvent, EffectivenessFaultKind, EffectivenessPolicy,
    EffectivenessSample, EffectivenessTracker,
};
use crate::hex_encode;

/// Hard per-wheel speed ceiling emitted by `moused` (matches `step_guard.py`).
pub const MAX_WHEEL_MPS: f64 = 0.215;
/// Battery voltage floor below which new motion commands are refused, and below which
/// active motion halts once sustained past `LOW_BATTERY_SAG_HOLD_MS`.
pub const MIN_BATTERY_V: f64 = 10.25;
/// Instantaneous hard battery sag floor while actively driving/stepping (halts on frame 1).
pub const MIN_ACTIVE_BATTERY_V: f64 = 9.90;
/// Sustained duration below `MIN_BATTERY_V` (while staying >= `MIN_ACTIVE_BATTERY_V`) before
/// halting active motion, preventing brief carpet motor-startup dips from cutting drives short.
const LOW_BATTERY_SAG_HOLD_MS: u64 = 1_500;
/// Maximum allowed LiDAR scan age before vetoing forward motion (milliseconds).
pub const MAX_LIDAR_AGE_MS: u64 = 300;
/// Maximum allowed ESP32 telemetry gap before halting all motion (milliseconds).
pub const MAX_TELEMETRY_AGE_MS: u64 = 200;
/// Maximum allowed continuous-drive lease duration (milliseconds).
pub const MAX_DRIVE_LEASE_MS: u64 = 250;
pub const MIN_DRIVE_LEASE_MS: u64 = 50;
pub const DEFAULT_DRIVE_LEASE_MS: u64 = 200;
/// Minimum interval between consecutive `T=1` drive writes during active motion (`20 Hz`).
pub const CMD_PERIOD_MS: u64 = 50;

/// Bounded step limits (matching `mouse_motion::step` for pivots, up to `0.60 m` straight).
pub const MIN_FORWARD_M: f64 = 0.02;
pub const MAX_FORWARD_M: f64 = 0.60;
/// Bounded straight reverse step limits (guarded by 360° LiDAR rear sector clearance).
pub const MIN_REVERSE_M: f64 = 0.02;
pub const MAX_REVERSE_M: f64 = 0.25;
/// Supported straight-step cruise speed range (`m/s`).
pub const MIN_FORWARD_SPEED_MPS: f64 = STEP_LINEAR_MIN_MPS;
pub const MAX_FORWARD_SPEED_MPS: f64 = MAX_DRIVE_LINEAR_MPS;
pub const MIN_REVERSE_SPEED_MPS: f64 = 0.06;
pub const MAX_REVERSE_SPEED_MPS: f64 = 0.16;
pub const MIN_PIVOT_DEG: f64 = 3.0;
pub const MAX_PIVOT_DEG: f64 = 90.0;
/// Bounded local-frame curved waypoint limits (`POST /waypoint` or `waypoint:DX,DY`).
pub const MIN_WAYPOINT_M: f64 = 0.05;
pub const MAX_WAYPOINT_M: f64 = 0.60;
/// Bounded local-frame blended multi-waypoint path limits (`POST /path`).
pub const MAX_PATH_WAYPOINTS: usize = 12;
pub const MAX_PATH_TOTAL_M: f64 = 2.40;
pub const MAX_PATH_RADIUS_M: f64 = 1.20;
/// Rolling / spliceable path queue safety caps (`POST /path` with `mode=append|splice|renew`).
pub const MAX_QUEUED_WAYPOINTS: usize = 24;
pub const MAX_QUEUED_REMAINING_M: f64 = 3.60;
pub const MAX_ROLLING_PATH_DURATION_MS: u64 = 90_000;
pub const MIN_PATH_LEASE_MS: u64 = 500;
pub const DEFAULT_PATH_LEASE_MS: u64 = 4_000;
pub const MAX_PATH_LEASE_MS: u64 = 10_000;
pub const MAX_STEP_DURATION_MS: u64 = 3_500;
pub const MAX_FORWARD_DURATION_MS: u64 = 12_000;
pub const MAX_REVERSE_DURATION_MS: u64 = 8_000;
pub const MAX_WAYPOINT_DURATION_MS: u64 = 6_500;
pub const MAX_PATH_DURATION_MS: u64 = 26_000;
const STEP_DURATION_MARGIN_MS: u64 = 950;

/// Smooth step speeds and S-curve ramp limits.
const STEP_LINEAR_CRUISE_MPS: f64 = 0.16;
const STEP_REVERSE_CRUISE_MPS: f64 = 0.12;
const STEP_LINEAR_MIN_MPS: f64 = 0.08;
/// Calm terminal approach speed (`m/s`) used at the tail of constant-deceleration forward stops.
const STEP_LINEAR_APPROACH_MIN_MPS: f64 = 0.06;
const STEP_LINEAR_LAUNCH_MPS: f64 = 0.07;
const STEP_PIVOT_CRUISE_MPS: f64 = 0.15;
const STEP_PIVOT_MIN_MPS: f64 = 0.08;
const STEP_PIVOT_LAUNCH_MPS: f64 = 0.08;
const MAX_LINEAR_ACCEL_MPS2: f64 = 0.45;
/// Constant-deceleration kinematic braking envelope (`v = sqrt(v_min^2 + 2 a (d - d_lag))`).
const FORWARD_DECEL_MPS2: f64 = 0.28;
const FORWARD_BRAKE_LAG_M: f64 = 0.015;
const MAX_PIVOT_ACCEL_MPS2: f64 = 0.35;
const MAX_TRIM_SLEW_MPS2: f64 = 0.25;
const MAX_DRIVE_ACCEL_MPS2: f64 = 0.45;
const MAX_DRIVE_OMEGA_ACCEL_RPS2: f64 = 2.6;
const MAX_DRIVE_LINEAR_MPS: f64 = 0.20;
const MAX_DRIVE_REVERSE_MPS: f64 = 0.08;
const MAX_DRIVE_OMEGA_RPS: f64 = 2.0;

/// Calmed, rate-limited heading-hold PD gains during forward steps.
const FORWARD_YAW_KP: f64 = 0.014;
const FORWARD_YAW_KD: f64 = 0.0015;
const FORWARD_YAW_TRIM_MAX_MPS: f64 = 0.06;

/// Curved waypoint pure-pursuit controller constants.
const WAYPOINT_CRUISE_MPS: f64 = 0.16;
const WAYPOINT_MIN_MPS: f64 = 0.08;
const WAYPOINT_ARRIVE_RADIUS_M: f64 = 0.030;
const WAYPOINT_PASS_RADIUS_M: f64 = 0.085;
const WAYPOINT_DECEL_DIST_M: f64 = 0.14;
const WAYPOINT_PIVOT_ENTER_DEG: f64 = 78.0;
const WAYPOINT_PIVOT_EXIT_DEG: f64 = 48.0;
/// When an obstacle directly ahead vetoes immediate forward rolling but the first waypoint
/// departs off-axis (`>= 20°`), align in place first to within `8°` before rolling forward.
const OBSTACLE_ALIGN_ENTER_DEG: f64 = 20.0;
const OBSTACLE_ALIGN_EXIT_DEG: f64 = 8.0;
const WAYPOINT_MAX_OMEGA_RPS: f64 = 1.35;
const WAYPOINT_OMEGA_ACCEL_RPS2: f64 = 3.6;
/// Blended multi-waypoint transition & adaptive polyline lookahead radii.
const PATH_BLEND_RADIUS_M: f64 = 0.055;
const PATH_LOOKAHEAD_MIN_M: f64 = 0.135;
const PATH_LOOKAHEAD_MAX_M: f64 = 0.21;
/// Look far enough along the polyline (`0.50 m`) to see upcoming lobe curvature across
/// `~0.26 m` inflection/crossover segments so Mouse doesn't accelerate to 0.16 m/s right before Lobe 2.
const PATH_CURVATURE_PREVIEW_M: f64 = 0.50;
/// Sustainable rolling yaw-rate budget (`rad/s`) used to size corner speed from curvature preview.
const PATH_CURVE_OMEGA_BUDGET_RPS: f64 = 0.62;
/// Higher pivot-entry threshold for continuous multi-waypoint paths so brief carpet perturbations
/// stay rolling rather than stalling into an in-place reverse pivot.
const PATH_PIVOT_ENTER_DEG: f64 = 105.0;
/// Effective track width during rolling curved arcs (feedforward prior for yaw-rate PI loop).
const EFFECTIVE_ARC_TRACK_WIDTH_M: f64 = 0.28;
/// Pi-local closed-loop yaw-rate PI controller gains (corrects carpet scrub & inner-wheel drag).
/// Calmed for 20 Hz command cadence + ~100 ms motor/chassis lag with differential slew limiting.
const YAW_RATE_KP_MPS_PER_RPS: f64 = 0.055;
const YAW_RATE_KI_MPS_PER_RAD: f64 = 0.22;
const YAW_RATE_INT_CLAMP_MPS: f64 = 0.12;
/// Maximum slew rate of the differential steering component `(L - R)/2` (`0.050 m/s` per 50 ms tick).
const YAW_RATE_DIFF_SLEW_MPS2: f64 = 1.00;
/// Minimum inner-wheel velocity during forward rolling arcs so the ESP32 TB6612 driver stays
/// out of active short-brake (`target == 0.0`) and never anchors one side on carpet.
const INNER_WHEEL_ROLL_MIN_MPS: f64 = 0.025;

/// RaspRover kinematics & calibrated sensor scales.
pub const TRACK_WIDTH_M: f64 = 0.125;
const EFFECTIVE_PIVOT_TRACK_WIDTH_M: f64 = 0.31;
/// `pi * 8.0 cm / 2100 ticks` = `0.011968 cm/tick` (`0.12 mm/tick`).
pub const CM_PER_TICK: f64 = std::f64::consts::PI * 8.0 / 2100.0;
/// ICM-20948 `±2000 °/s` full scale (`-16.384 LSB` per clockwise `°/s`).
pub const GYRO_Z_LSB_PER_CW_DPS: f64 = -16.384;

/// Velocity-adaptive stop leads tuned for ESP32 v7 active TB6612 short-brake.
/// Floor E-stop & precision-stop trials measured linear coast ≈ `0.072 s * v_meas` on carpet.
const FORWARD_STOP_LEAD_BASE_CM: f64 = 0.15;
const FORWARD_COAST_TIME_S: f64 = 0.072;
const FORWARD_STOP_LEAD_MIN_CM: f64 = 0.45;
const FORWARD_STOP_LEAD_MAX_CM: f64 = 2.20;
const PIVOT_STOP_LEAD_BASE_DEG: f64 = 1.0;
const PIVOT_COAST_TIME_S: f64 = 0.045;
const PIVOT_ENCODER_LIMIT_FACTOR: f64 = 1.35;

/// Swept-shoulder forward & curved-arc LiDAR Reflex geometry.
/// Padded half-extents for oriented curved-arc checks, independent of the CAD model.
pub const ROVER_HALF_WIDTH_M: f64 = 0.105;
pub const ROVER_HALF_LENGTH_M: f64 = 0.125;
// Straight-ahead speed and braking limits were calibrated at this reference plane.
pub const SCANNER_FORWARD_OFFSET_M: f64 = 0.058;
/// Straight swept-shoulder corridor (`3.5 cm` past actual `9.5 cm` outer wheels, `5.5 cm` past `11.5 cm` nose).
pub const SWEPT_SHOULDER_HALF_WIDTH_M: f64 = ROVER_HALF_WIDTH_M + 0.025;
const SWEPT_FORWARD_MARGIN_M: f64 = 0.045;
pub const SWEPT_SHOULDER_FRONT_M: f64 = ROVER_HALF_LENGTH_M + SWEPT_FORWARD_MARGIN_M;
const CURVED_ARC_LOOKAHEAD_S: f64 = 0.50;
/// Minimum outer body clearance along a curved swept arc (covers rectangular corners + braking).
const CURVED_ARC_MIN_MARGIN_M: f64 = 0.035;
/// Proactive arc-length horizon (`m`) used by the arc-fan nudger so Mouse starts bending
/// smoothly around protruding obstacles ~30 cm ahead instead of waiting for emergency Reflex.
const ARC_NUDGE_HORIZON_M: f64 = 0.32;
/// Swept-OBB margin below which reactive arc-fan curvature nudging engages proactively so Mouse
/// bends smoothly around protruding corners/pylons instead of halting on a 2-3 cm squeeze.
const ARC_NUDGE_COMFORT_MARGIN_M: f64 = 0.085;
/// Saturating clearance cap rewarded in arc-fan scoring (centers Mouse in tight corridors).
const ARC_NUDGE_REWARD_CAP_M: f64 = 0.11;
/// Slew-rate limit for smooth curvature nudge changes (`rad/s^2`) when current arc stays feasible.
const ARC_NUDGE_SLEW_RPS2: f64 = 4.5;
/// Decay rate back toward zero nudge (`rad/s^2`) once the nominal arc is comfortably clear.
const ARC_NUDGE_DECAY_RPS2: f64 = 3.5;
/// Candidate angular-velocity offsets (`rad/s`) evaluated around nominal pure-pursuit omega,
/// supplemented by a full absolute steering fan so opposite-sign escape arcs are always tested.
const ARC_NUDGE_OFFSETS_RPS: [f64; 11] = [
    0.0, 0.20, -0.20, 0.40, -0.40, 0.65, -0.65, 0.95, -0.95, 1.25, -1.25,
];
const ARC_NUDGE_ABS_OMEGAS_RPS: [f64; 11] = [
    -1.35, -1.05, -0.75, -0.50, -0.30, 0.0, 0.30, 0.50, 0.75, 1.05, 1.35,
];
/// Angular-rate threshold above which curved-arc OBB clearance supersedes the straight corridor box.
const CURVED_ARC_OMEGA_THRESHOLD_RPS: f64 = 0.25;
/// Emergency front-bumper LiDAR floor enforced even while actively curving away from an outer wall.
const CURVED_EMERGENCY_FRONT_M: f64 = 0.165;
const MIN_FORWARD_CLEARANCE_M: f64 = 0.26;
const STOP_CLEARANCE_M: f64 = 0.21;
pub const MIN_REVERSE_CLEARANCE_M: f64 = 0.24;
const REVERSE_STOP_CLEARANCE_M: f64 = 0.20;
const BRAKING_MARGIN_M: f64 = 0.035;
/// Teleop soft-wall straight-ahead hard-stop floor (metres from LiDAR; ~14 cm clear of front bumper).
const SOFT_WALL_HARD_STOP_M: f64 = 0.200;
/// Soft-wall proportional Reflex starts tapering straight-ahead speed below this corridor clearance.
pub const SOFT_WALL_START_M: f64 = 0.36;
/// Soft-wall front bumper taper start while actively steering/curving (`|omega| >= 0.25 rad/s`).
const SOFT_WALL_CURVED_FRONT_START_M: f64 = 0.24;
/// Soft-wall curved-arc margin taper begins below this clearance margin.
pub const SOFT_WALL_ARC_START_M: f64 = 0.085;
/// Minimum LD19 return confidence accepted for obstacle Reflex (rejects weak glass/multipath glints).
pub const MIN_LIDAR_CONFIDENCE: u8 = 15;
pub const MIN_ARC_LIDAR_RETURNS: usize = 2;
#[cfg(test)]
const FORWARD_DEG: f64 = 270.0;

/// Verified rest settle parameters after zero-stop.
const SETTLE_QUIET_SAMPLES: usize = 5;
const SETTLE_MAX_MS: u64 = 1_400;
/// Maximum single-scan SLAM correction accepted during `Waypoint`/`Path` steps (rejects scan-match outliers).
const SLAM_MAX_CORRECTION_M: f64 = 0.30;
const SLAM_MAX_YAW_CORRECTION_DEG: f64 = 25.0;
const SLAM_MAX_YAW_STEP_DEG: f64 = 12.0;

/// Safe pan/tilt gimbal angle & speed bounds (degrees / servo units).
/// Pan is capped to `±90°` to stay gentle on the camera cable harness.
pub const GIMBAL_PAN_MIN_DEG: f64 = -90.0;
pub const GIMBAL_PAN_MAX_DEG: f64 = 90.0;
pub const GIMBAL_TILT_MIN_DEG: f64 = -25.0;
pub const GIMBAL_TILT_MAX_DEG: f64 = 80.0;
pub const GIMBAL_MAX_SPEED: u16 = 1200;
pub const GIMBAL_MAX_ACC: u16 = 100;

/// Startup ESP32 configuration commands sent once when `--enable-motion` opens UART.
pub const ESP32_INIT_COMMANDS: [&str; 4] = [
    "{\"T\":1,\"L\":0.000,\"R\":0.000}\n",
    "{\"T\":4,\"cmd\":0}\n",
    "{\"T\":136,\"cmd\":300}\n",
    "{\"T\":2,\"P\":360,\"I\":1600,\"D\":0,\"L\":255}\n",
];

pub const ESP32_ZERO_CMD: &str = "{\"T\":1,\"L\":0.000,\"R\":0.000}\n";
pub const ESP32_RESTORE_WATCHDOG_CMD: &str = "{\"T\":136,\"cmd\":3000}\n";

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum StepMove {
    Forward {
        distance_m: f64,
        /// Optional requested straight cruise speed (`[0.08, 0.20] m/s`, default `0.16 m/s`).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        speed_mps: Option<f64>,
    },
    /// Bounded straight reverse step guarded by unmasked rear LiDAR clearance.
    Reverse {
        distance_m: f64,
        /// Optional requested straight reverse speed (`[0.06, 0.16] m/s`, default `0.12 m/s`).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        speed_mps: Option<f64>,
    },
    Pivot {
        angle_deg: f64,
    },
    /// Smooth curved local-frame waypoint: `+dx_m` forward, `+dy_m` right (clockwise +90°).
    Waypoint {
        dx_m: f64,
        dy_m: f64,
    },
    /// Blended multi-waypoint local-frame path: each `(dx_m, dy_m)` is `(+forward, +right)`
    /// relative to the starting pose. Intermediate waypoints blend smoothly without stopping.
    Path {
        waypoints: Vec<(f64, f64)>,
        /// Optional approach heading relative to launch, positive clockwise.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        final_heading_deg: Option<f64>,
    },
}

impl StepMove {
    pub fn forward(distance_m: f64, speed_mps: Option<f64>) -> Result<Self, String> {
        if !distance_m.is_finite() {
            return Err("forward distance must be finite".to_owned());
        }
        if !(MIN_FORWARD_M..=MAX_FORWARD_M).contains(&distance_m) {
            return Err(format!(
                "forward distance {distance_m} m outside [{MIN_FORWARD_M}, {MAX_FORWARD_M}]"
            ));
        }
        if let Some(speed) = speed_mps {
            if !speed.is_finite() {
                return Err("forward speed_mps must be finite".to_owned());
            }
            if !(MIN_FORWARD_SPEED_MPS..=MAX_FORWARD_SPEED_MPS).contains(&speed) {
                return Err(format!(
                    "forward speed {speed:.3} m/s outside supported [{MIN_FORWARD_SPEED_MPS:.2}, {MAX_FORWARD_SPEED_MPS:.2}] m/s"
                ));
            }
        }
        Ok(Self::Forward {
            distance_m,
            speed_mps,
        })
    }

    pub fn forward_cruise_mps(&self) -> f64 {
        match self {
            Self::Forward { speed_mps, .. } => speed_mps.unwrap_or(STEP_LINEAR_CRUISE_MPS),
            Self::Reverse { speed_mps, .. } => speed_mps.unwrap_or(STEP_REVERSE_CRUISE_MPS),
            _ => STEP_LINEAR_CRUISE_MPS,
        }
    }

    pub fn reverse(distance_m: f64, speed_mps: Option<f64>) -> Result<Self, String> {
        if !distance_m.is_finite() {
            return Err("reverse distance must be finite".to_owned());
        }
        if !(MIN_REVERSE_M..=MAX_REVERSE_M).contains(&distance_m) {
            return Err(format!(
                "reverse distance {distance_m} m outside [{MIN_REVERSE_M}, {MAX_REVERSE_M}]"
            ));
        }
        if let Some(speed) = speed_mps {
            if !speed.is_finite() {
                return Err("reverse speed_mps must be finite".to_owned());
            }
            if !(MIN_REVERSE_SPEED_MPS..=MAX_REVERSE_SPEED_MPS).contains(&speed) {
                return Err(format!(
                    "reverse speed {speed:.3} m/s outside supported [{MIN_REVERSE_SPEED_MPS:.2}, {MAX_REVERSE_SPEED_MPS:.2}] m/s"
                ));
            }
        }
        Ok(Self::Reverse {
            distance_m,
            speed_mps,
        })
    }

    pub fn waypoint(dx_m: f64, dy_m: f64) -> Result<Self, String> {
        if !dx_m.is_finite() || !dy_m.is_finite() {
            return Err("waypoint dx_m and dy_m must be finite".to_owned());
        }
        let dist = dx_m.hypot(dy_m);
        if !(MIN_WAYPOINT_M..=MAX_WAYPOINT_M).contains(&dist) {
            return Err(format!(
                "waypoint distance {dist:.3} m outside [{MIN_WAYPOINT_M}, {MAX_WAYPOINT_M}]"
            ));
        }
        Ok(Self::Waypoint { dx_m, dy_m })
    }

    pub fn explicit_path(waypoints: Vec<(f64, f64)>) -> Result<Self, String> {
        Self::explicit_path_with_heading(waypoints, None)
    }

    /// Keep a single waypoint as a Path so that it can carry a rolling lease.
    pub fn explicit_path_with_heading(
        waypoints: Vec<(f64, f64)>,
        final_heading_deg: Option<f64>,
    ) -> Result<Self, String> {
        if waypoints.is_empty() || waypoints.len() > MAX_PATH_WAYPOINTS {
            return Err(format!(
                "path requires 1..={MAX_PATH_WAYPOINTS} waypoints, got {}",
                waypoints.len()
            ));
        }
        let mut prev = (0.0_f64, 0.0_f64);
        let mut total = 0.0_f64;
        for (idx, &(dx_m, dy_m)) in waypoints.iter().enumerate() {
            if !dx_m.is_finite() || !dy_m.is_finite() {
                return Err(format!("path waypoint #{idx} must be finite"));
            }
            let rad = dx_m.hypot(dy_m);
            if rad > MAX_PATH_RADIUS_M {
                return Err(format!(
                    "path waypoint #{idx} radius {rad:.3} m exceeds {MAX_PATH_RADIUS_M:.2} m limit"
                ));
            }
            let seg = (dx_m - prev.0).hypot(dy_m - prev.1);
            if seg < MIN_WAYPOINT_M {
                return Err(format!(
                    "path segment #{idx} length {seg:.3} m below {MIN_WAYPOINT_M:.2} m minimum"
                ));
            }
            total += seg;
            prev = (dx_m, dy_m);
        }
        if total > MAX_PATH_TOTAL_M {
            return Err(format!(
                "path total length {total:.3} m exceeds {MAX_PATH_TOTAL_M:.2} m limit"
            ));
        }
        Self::validate_final_heading(&waypoints, final_heading_deg)?;
        Ok(Self::Path {
            waypoints,
            final_heading_deg,
        })
    }

    fn validate_final_heading(
        waypoints: &[(f64, f64)],
        final_heading_deg: Option<f64>,
    ) -> Result<(), String> {
        if let Some(heading) = final_heading_deg {
            if !(-180.0..=180.0).contains(&heading) {
                return Err("final_heading_deg must be finite and in [-180, 180]".to_owned());
            }
            // A forward-only final approach needs the endpoint ahead in the goal frame.
            let [.., (px, py), (x, y)] = waypoints else {
                return Err("final_heading_deg requires a multi-waypoint path".to_owned());
            };
            let tangent = (y - py).atan2(x - px).to_degrees();
            if wrap_deg(heading - tangent).abs() >= 90.0 {
                return Err(
                    "final_heading_deg must point along the final approach (within 90 degrees)"
                        .to_owned(),
                );
            }
        }
        Ok(())
    }

    pub fn path(waypoints: Vec<(f64, f64)>) -> Result<Self, String> {
        Self::path_with_heading(waypoints, None)
    }

    /// Bias the last rolling segment toward an arrival heading. Arrival and all
    /// safety limits are unchanged. No pivot is added after arrival.
    pub fn path_with_heading(
        waypoints: Vec<(f64, f64)>,
        final_heading_deg: Option<f64>,
    ) -> Result<Self, String> {
        let path = Self::explicit_path_with_heading(waypoints, final_heading_deg)?;
        if let Self::Path { waypoints, .. } = &path
            && waypoints.len() == 1
        {
            let (dx_m, dy_m) = waypoints[0];
            if dx_m.hypot(dy_m) <= MAX_WAYPOINT_M {
                return Ok(Self::Waypoint { dx_m, dy_m });
            }
        }
        Ok(path)
    }

    pub fn parse_spec(spec: &str) -> Result<Self, String> {
        let (kind, val_str) = spec.trim().split_once(':').ok_or_else(|| {
            format!(
                "expected 'forward:M', 'pivot:DEG', 'waypoint:DX,DY', or 'path:DX,DY;...', got '{spec}'"
            )
        })?;
        match kind.trim().to_ascii_lowercase().as_str() {
            "path" => {
                let mut wps = Vec::new();
                for seg in val_str.split(';') {
                    let s = seg.trim();
                    if s.is_empty() {
                        continue;
                    }
                    let (dx_s, dy_s) = s
                        .split_once(',')
                        .ok_or_else(|| format!("expected 'DX,DY' pair in '{spec}'"))?;
                    let dx_m: f64 = dx_s
                        .trim()
                        .parse()
                        .map_err(|_| format!("invalid dx_m in '{spec}'"))?;
                    let dy_m: f64 = dy_s
                        .trim()
                        .parse()
                        .map_err(|_| format!("invalid dy_m in '{spec}'"))?;
                    wps.push((dx_m, dy_m));
                }
                Self::path(wps)
            }
            "waypoint" | "wp" => {
                let (dx_s, dy_s) = val_str
                    .trim()
                    .split_once(',')
                    .ok_or_else(|| format!("expected 'waypoint:DX,DY', got '{spec}'"))?;
                let dx_m: f64 = dx_s
                    .trim()
                    .parse()
                    .map_err(|_| format!("invalid dx_m in '{spec}'"))?;
                let dy_m: f64 = dy_s
                    .trim()
                    .parse()
                    .map_err(|_| format!("invalid dy_m in '{spec}'"))?;
                Self::waypoint(dx_m, dy_m)
            }
            "forward" | "fwd" => {
                let (dist_s, speed_mps) = match val_str.split_once('@') {
                    Some((d, s)) => {
                        let spd: f64 = s
                            .trim()
                            .parse()
                            .map_err(|_| format!("invalid forward speed in '{spec}'"))?;
                        (d.trim(), Some(spd))
                    }
                    None => (val_str.trim(), None),
                };
                let val: f64 = dist_s
                    .parse()
                    .map_err(|_| format!("invalid numeric value in '{spec}'"))?;
                Self::forward(val, speed_mps)
            }
            "reverse" | "rev" | "back" => {
                let (dist_s, speed_mps) = match val_str.split_once('@') {
                    Some((d, s)) => {
                        let spd: f64 = s
                            .trim()
                            .parse()
                            .map_err(|_| format!("invalid reverse speed in '{spec}'"))?;
                        (d.trim(), Some(spd))
                    }
                    None => (val_str.trim(), None),
                };
                let val: f64 = dist_s
                    .parse()
                    .map_err(|_| format!("invalid numeric value in '{spec}'"))?;
                Self::reverse(val, speed_mps)
            }
            "pivot" | "turn" => {
                let val: f64 = val_str
                    .trim()
                    .parse()
                    .map_err(|_| format!("invalid numeric value in '{spec}'"))?;
                if !val.is_finite() {
                    return Err(format!("non-finite value in '{spec}'"));
                }
                if !(MIN_PIVOT_DEG..=MAX_PIVOT_DEG).contains(&val.abs()) {
                    return Err(format!(
                        "pivot angle {val}° outside ±[{MIN_PIVOT_DEG}, {MAX_PIVOT_DEG}]"
                    ));
                }
                Ok(Self::Pivot { angle_deg: val })
            }
            _ => Err(format!("unknown move kind '{kind}'")),
        }
    }

    pub fn spec_string(&self) -> String {
        match self {
            Self::Forward {
                distance_m,
                speed_mps: Some(speed),
            } => format!("forward:{distance_m:.2}@{speed:.2}"),
            Self::Forward {
                distance_m,
                speed_mps: None,
            } => format!("forward:{distance_m:.2}"),
            Self::Reverse {
                distance_m,
                speed_mps: Some(speed),
            } => format!("reverse:{distance_m:.2}@{speed:.2}"),
            Self::Reverse {
                distance_m,
                speed_mps: None,
            } => format!("reverse:{distance_m:.2}"),
            Self::Pivot { angle_deg } => format!("pivot:{angle_deg:.0}"),
            Self::Waypoint { dx_m, dy_m } => format!("waypoint:{dx_m:+.2},{dy_m:+.2}"),
            Self::Path {
                waypoints,
                final_heading_deg,
            } => {
                let mut s = format!("path:{}(", waypoints.len());
                for (i, (dx, dy)) in waypoints.iter().take(12).enumerate() {
                    if i > 0 {
                        s.push(';');
                    }
                    let _ = write!(s, "{dx:+.2},{dy:+.2}");
                }
                if waypoints.len() > 12 {
                    s.push_str(";...");
                }
                s.push(')');
                if let Some(heading) = final_heading_deg {
                    let _ = write!(s, "@{heading:+}deg");
                }
                s
            }
        }
    }

    pub fn requires_forward_clearance(&self) -> bool {
        match self {
            Self::Forward { .. } => true,
            Self::Reverse { .. } | Self::Pivot { .. } => false,
            Self::Waypoint { dx_m, dy_m } => {
                dy_m.atan2(*dx_m).to_degrees().abs() <= WAYPOINT_PIVOT_ENTER_DEG
            }
            Self::Path { waypoints, .. } => waypoints.first().is_some_and(|&(dx_m, dy_m)| {
                dy_m.atan2(dx_m).to_degrees().abs() <= WAYPOINT_PIVOT_ENTER_DEG
            }),
        }
    }

    pub fn requires_rear_clearance(&self) -> bool {
        matches!(self, Self::Reverse { .. })
    }

    fn initial_arc_command(&self) -> Option<(f64, f64)> {
        match self {
            Self::Forward { speed_mps, .. } => {
                Some((speed_mps.unwrap_or(STEP_LINEAR_CRUISE_MPS), 0.0))
            }
            Self::Reverse { .. } | Self::Pivot { .. } => None,
            Self::Waypoint { dx_m, dy_m } => {
                let bearing = dy_m.atan2(*dx_m);
                if bearing.to_degrees().abs() > WAYPOINT_PIVOT_ENTER_DEG {
                    return None;
                }
                let look = dx_m.hypot(*dy_m).max(0.18);
                let kappa = 2.0 * bearing.sin() / look;
                let omega = (WAYPOINT_CRUISE_MPS * kappa)
                    .clamp(-WAYPOINT_MAX_OMEGA_RPS, WAYPOINT_MAX_OMEGA_RPS);
                Some((WAYPOINT_CRUISE_MPS, omega))
            }
            Self::Path { waypoints, .. } => {
                let &(dx_m, dy_m) = waypoints.first()?;
                let bearing = dy_m.atan2(dx_m);
                if bearing.to_degrees().abs() > WAYPOINT_PIVOT_ENTER_DEG {
                    return None;
                }
                let look = dx_m.hypot(dy_m).max(0.18);
                let kappa = 2.0 * bearing.sin() / look;
                let omega = (WAYPOINT_CRUISE_MPS * kappa)
                    .clamp(-WAYPOINT_MAX_OMEGA_RPS, WAYPOINT_MAX_OMEGA_RPS);
                Some((WAYPOINT_CRUISE_MPS, omega))
            }
        }
    }

    fn target_arc_cm(&self) -> f64 {
        match self {
            Self::Forward { distance_m, .. } | Self::Reverse { distance_m, .. } => {
                distance_m * 100.0
            }
            Self::Pivot { angle_deg } => {
                angle_deg.abs().to_radians() * (EFFECTIVE_PIVOT_TRACK_WIDTH_M * 0.5) * 100.0
            }
            Self::Waypoint { dx_m, dy_m } => dx_m.hypot(*dy_m) * 100.0,
            Self::Path { waypoints, .. } => {
                let mut prev = (0.0_f64, 0.0_f64);
                let mut total = 0.0_f64;
                for &(x, y) in waypoints {
                    total += (x - prev.0).hypot(y - prev.1);
                    prev = (x, y);
                }
                total * 100.0
            }
        }
    }

    fn duration_cap_ms(&self) -> u64 {
        match self {
            Self::Forward {
                distance_m,
                speed_mps,
            } => {
                let speed = speed_mps.unwrap_or(STEP_LINEAR_CRUISE_MPS);
                (((distance_m / speed) * 1_650.0).ceil() as u64)
                    .saturating_add(STEP_DURATION_MARGIN_MS + 600)
                    .min(MAX_FORWARD_DURATION_MS)
            }
            Self::Reverse {
                distance_m,
                speed_mps,
            } => {
                let speed = speed_mps.unwrap_or(STEP_REVERSE_CRUISE_MPS);
                (((distance_m / speed) * 1_650.0).ceil() as u64)
                    .saturating_add(STEP_DURATION_MARGIN_MS + 600)
                    .min(MAX_REVERSE_DURATION_MS)
            }
            Self::Pivot { angle_deg } => {
                let arc_m = angle_deg.abs().to_radians() * (EFFECTIVE_PIVOT_TRACK_WIDTH_M * 0.5);
                (((arc_m / STEP_PIVOT_CRUISE_MPS) * 1000.0).ceil() as u64)
                    .saturating_add(STEP_DURATION_MARGIN_MS + 450)
                    .min(MAX_STEP_DURATION_MS)
            }
            Self::Waypoint { dx_m, dy_m } => {
                let dist = dx_m.hypot(*dy_m);
                let bearing_rad = dy_m.atan2(*dx_m).abs();
                let turn_ms = ((bearing_rad * (EFFECTIVE_PIVOT_TRACK_WIDTH_M * 0.5)
                    / STEP_PIVOT_CRUISE_MPS)
                    * 1000.0)
                    .ceil() as u64;
                let roll_ms = ((dist / WAYPOINT_MIN_MPS) * 1000.0).ceil() as u64;
                roll_ms
                    .saturating_add(turn_ms)
                    .saturating_add(1_400)
                    .min(MAX_WAYPOINT_DURATION_MS)
            }
            Self::Path { waypoints, .. } => {
                let total_m = self.target_arc_cm() / 100.0;
                let init_bearing = waypoints
                    .first()
                    .map_or(0.0, |&(dx_m, dy_m)| dy_m.atan2(dx_m).abs());
                let turn_ms = ((init_bearing * (EFFECTIVE_PIVOT_TRACK_WIDTH_M * 0.5)
                    / STEP_PIVOT_CRUISE_MPS)
                    * 1000.0)
                    .ceil() as u64;
                let roll_ms = ((total_m / WAYPOINT_MIN_MPS) * 1000.0).ceil() as u64;
                roll_ms
                    .saturating_add(turn_ms)
                    .saturating_add(2_200)
                    .min(MAX_PATH_DURATION_MS)
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StopReason {
    TargetReached,
    EncoderLimit,
    DurationLimit,
    ObstacleVeto,
    StaleLidar,
    StaleTelemetry,
    LowBattery,
    TetherBlocked,
    Esp32Reset,
    MotorStall,
    MotionFault,
    LiftDetected,
    TactileBump,
    LeaseExpired,
    OperatorStop,
    InvalidCommand,
}

impl StopReason {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::TargetReached => "target_reached",
            Self::EncoderLimit => "encoder_limit",
            Self::DurationLimit => "duration_limit",
            Self::ObstacleVeto => "obstacle_veto",
            Self::StaleLidar => "stale_lidar",
            Self::StaleTelemetry => "stale_telemetry",
            Self::LowBattery => "low_battery",
            Self::TetherBlocked => "tether_blocked",
            Self::Esp32Reset => "esp32_reset",
            Self::MotorStall => "motor_stall",
            Self::MotionFault => "motion_fault",
            Self::LiftDetected => "lift_detected",
            Self::TactileBump => "tactile_bump",
            Self::LeaseExpired => "lease_expired",
            Self::OperatorStop => "operator_stop",
            Self::InvalidCommand => "invalid_command",
        }
    }

    pub fn is_clean_step_completion(self) -> bool {
        matches!(self, Self::TargetReached)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct LidarClearance {
    pub forward_clearance_m: Option<f64>,
    pub forward_coverage_ok: bool,
    pub reflex_veto: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct RearLidarClearance {
    rear_clearance_m: Option<f64>,
    rear_coverage_ok: bool,
    rear_reflex_veto: bool,
}

/// Evaluate raw LD19 revolution bytes with the swept-shoulder clearance corridor AND extract
/// nearby chassis-frame `(x_right, y_fwd)` hit points for curved-arc swept collision checking.
pub fn evaluate_ld19_scan(rev_bytes: &[u8]) -> (LidarClearance, Vec<(f32, f32)>) {
    evaluate_ld19_scan_on(rev_bytes, SensorRig::Original)
}

/// Use the same angle, occlusion mask and origin as mapping. Only the straight-line
/// braking budget is translated back to the plane at which its thresholds were set.
pub fn evaluate_ld19_scan_on(
    rev_bytes: &[u8],
    rig: SensorRig,
) -> (LidarClearance, Vec<(f32, f32)>) {
    let (fwd, _rear, near) = evaluate_ld19_scan_full_on(rev_bytes, rig);
    (fwd, near)
}

fn evaluate_ld19_scan_full_on(
    rev_bytes: &[u8],
    rig: SensorRig,
) -> (LidarClearance, RearLidarClearance, Vec<(f32, f32)>) {
    let mount = rig.lidar();
    let setback_m = (SCANNER_FORWARD_OFFSET_M - mount.forward_offset_m).max(0.0);
    let decoded = ld19::decode(rev_bytes);
    let mut bin_min: [Option<f64>; 36] = [None; 36];
    let mut bin_masked = [false; 36];
    let mut bin_seen = [false; 36];
    let mut near_points = Vec::with_capacity(192);

    for frame in &decoded.frames {
        for sample in &frame.samples {
            let ang = sample.angle_deg.rem_euclid(360.0);
            let bearing = (ang - mount.forward_deg + 180.0).rem_euclid(360.0) - 180.0;
            let idx = (bearing / 10.0).round().rem_euclid(36.0) as usize % 36;
            bin_seen[idx] = true;
            if mount.is_masked(ang) {
                bin_masked[idx] = true;
                continue;
            }
            if sample.range_mm < 80
                || sample.range_mm > 12_000
                || sample.confidence < MIN_LIDAR_CONFIDENCE
            {
                continue;
            }
            let r_m = f64::from(sample.range_mm) / 1000.0;
            bin_min[idx] = Some(match bin_min[idx] {
                Some(cur) => cur.min(r_m),
                None => r_m,
            });
            if r_m <= 1.25 {
                let rad = bearing.to_radians();
                let ox = r_m * rad.sin();
                let oy = r_m * rad.cos() + mount.forward_offset_m;
                near_points.push((ox as f32, oy as f32));
            }
        }
    }

    let mut forward_coverage_ok = true;
    let mut forward_clearance_m: Option<f64> = None;
    let mut reflex_veto = false;
    let mut rear_coverage_ok = true;
    let mut rear_clearance_m: Option<f64> = None;
    let mut rear_reflex_veto = false;

    for idx in 0..36 {
        let b_deg = if idx <= 18 {
            idx as f64 * 10.0
        } else {
            (idx as f64 - 36.0) * 10.0
        };
        let r = bin_min[idx];
        if (-25.0..=25.0).contains(&b_deg) && (bin_masked[idx] || !bin_seen[idx] || r.is_none()) {
            forward_coverage_ok = false;
        }
        if b_deg.abs() >= 155.0 && (bin_masked[idx] || !bin_seen[idx] || r.is_none()) {
            rear_coverage_ok = false;
        }
        let Some(r_m) = r else { continue };
        if (-35.0..=35.0).contains(&b_deg) {
            let r_m = (r_m - setback_m).max(0.0);
            forward_clearance_m = Some(match forward_clearance_m {
                Some(cur) => cur.min(r_m),
                None => r_m,
            });
            if r_m < STOP_CLEARANCE_M {
                reflex_veto = true;
            }
        }
        if b_deg.abs() >= 145.0 {
            let r_rear = (r_m - mount.forward_offset_m).max(0.0);
            rear_clearance_m = Some(match rear_clearance_m {
                Some(cur) => cur.min(r_rear),
                None => r_rear,
            });
            if r_rear < REVERSE_STOP_CLEARANCE_M {
                rear_reflex_veto = true;
            }
        }
        if b_deg.abs() <= 95.0 {
            let rad = b_deg.to_radians();
            let ox = r_m * rad.sin();
            let oy = r_m * rad.cos() + mount.forward_offset_m;
            if oy > -0.02 && ox.abs() < SWEPT_SHOULDER_HALF_WIDTH_M && oy < SWEPT_SHOULDER_FRONT_M {
                reflex_veto = true;
            }
        }
        if b_deg.abs() >= 85.0 {
            let rad = b_deg.to_radians();
            let ox = r_m * rad.sin();
            let oy = r_m * rad.cos() + mount.forward_offset_m;
            // Only veto obstacles behind the rear bumper (not walls sliding parallel alongside flanks).
            if oy < -ROVER_HALF_LENGTH_M + 0.01
                && ox.abs() < SWEPT_SHOULDER_HALF_WIDTH_M
                && oy > -SWEPT_SHOULDER_FRONT_M
            {
                rear_reflex_veto = true;
            }
        }
    }

    if !forward_coverage_ok {
        reflex_veto = true;
    }
    if !rear_coverage_ok {
        rear_reflex_veto = true;
    }

    (
        LidarClearance {
            forward_clearance_m,
            forward_coverage_ok,
            reflex_veto,
        },
        RearLidarClearance {
            rear_clearance_m,
            rear_coverage_ok,
            rear_reflex_veto,
        },
        near_points,
    )
}

/// Evaluate raw LD19 revolution bytes with the exact swept-shoulder clearance corridor
/// used by `step_guard.py` and `mouse_sim::reflex`.
pub fn evaluate_ld19_clearance(rev_bytes: &[u8]) -> LidarClearance {
    evaluate_ld19_scan(rev_bytes).0
}

/// Signed distance from a chassis-body-frame point `(local_x right, local_y fwd)` to
/// Mouse's oriented rectangular chassis footprint (`[-half_w, +half_w] × [-half_l, +half_l]`).
fn point_to_chassis_box_dist(local_x: f64, local_y: f64) -> f64 {
    let ex = local_x.abs() - ROVER_HALF_WIDTH_M;
    let ey = local_y.abs() - ROVER_HALF_LENGTH_M;
    if ex > 0.0 || ey > 0.0 {
        ex.max(0.0).hypot(ey.max(0.0))
    } else {
        ex.max(ey)
    }
}

/// Compute the minimum approaching oriented chassis-box margin along the
/// commanded circular `(v_mps, omega_rps)` arc over the lookahead + scan-age + braking horizon.
///
/// Only counts obstacles the rover is actively approaching (`d < d0 - 2 mm` or intersecting
/// the chassis box) so passing cleanly alongside a narrow pylon/doorframe or curving *away*
/// from a parked box never false-vetoes.
pub fn curved_arc_min_margin_m(
    near_points: &[(f32, f32)],
    v_mps: f64,
    omega_rps: f64,
    scan_age_s: f64,
) -> Option<f64> {
    curved_arc_margin_detail(near_points, v_mps, omega_rps, scan_age_s, 1, false).map(|(m, _, _)| m)
}

/// Margin for depth-derived keep-outs, including the supervisor's exception
/// for a rover already inside a keep-out and moving strictly away from it.
pub fn virtual_arc_min_margin_m(
    points: &[(f32, f32)],
    v_mps: f64,
    omega_rps: f64,
    age_s: f64,
) -> Option<f64> {
    curved_arc_margin_detail(points, v_mps, omega_rps, age_s, 1, true).map(|(m, _, _)| m)
}

/// Signed motion is applied separately to this braking-inclusive horizon.
pub fn curved_arc_length_m(v_mps: f64, scan_age_s: f64) -> f64 {
    let lookahead_s = (scan_age_s.max(0.0) + CURVED_ARC_LOOKAHEAD_S).clamp(0.25, 0.70);
    (v_mps.abs() * lookahead_s + BRAKING_MARGIN_M).clamp(0.08, 0.22)
}

/// Reflex body poses (right, forward, cos, sin) along a nonzero translation.
pub fn curved_arc_stations(
    v_mps: f64,
    omega_rps: f64,
    arc_len_m: f64,
) -> [(f64, f64, f64, f64); 8] {
    let dir = if v_mps >= 0.0 { 1.0 } else { -1.0 };
    const SAMPLES: usize = 8;
    let mut stations = [(0.0_f64, 0.0_f64, 1.0_f64, 0.0_f64); SAMPLES];
    for (idx, slot) in stations.iter_mut().enumerate() {
        let s = dir * arc_len_m * ((idx + 1) as f64 / SAMPLES as f64);
        *slot = if omega_rps.abs() < 0.02 {
            (0.0, s, 1.0, 0.0)
        } else {
            let r_turn = v_mps / omega_rps;
            let th = s / r_turn;
            let (sin_th, cos_th) = th.sin_cos();
            (r_turn * (1.0 - cos_th), r_turn * sin_th, cos_th, sin_th)
        };
    }

    stations
}

fn curved_arc_margin_detail(
    near_points: &[(f32, f32)],
    v_mps: f64,
    omega_rps: f64,
    scan_age_s: f64,
    min_corroborating: usize,
    allow_escape_penetration: bool,
) -> Option<(f64, f32, f32)> {
    let arc_len_m = curved_arc_length_m(v_mps, scan_age_s);
    curved_arc_margin_horizon(
        near_points,
        v_mps,
        omega_rps,
        arc_len_m,
        min_corroborating,
        allow_escape_penetration,
    )
}

fn curved_arc_margin_horizon(
    near_points: &[(f32, f32)],
    v_mps: f64,
    omega_rps: f64,
    arc_len_m: f64,
    min_corroborating: usize,
    allow_escape_penetration: bool,
) -> Option<(f64, f32, f32)> {
    if v_mps.abs() <= 1e-4 || near_points.is_empty() {
        return None;
    }
    let stations = curved_arc_stations(v_mps, omega_rps, arc_len_m);

    let mut min1: Option<(f64, f32, f32)> = None;
    let mut min2: Option<(f64, f32, f32)> = None;
    for &(ox_f, oy_f) in near_points {
        let ox = f64::from(ox_f);
        let oy = f64::from(oy_f);
        let d0 = point_to_chassis_box_dist(ox, oy);
        let r0 = ox.hypot(oy);
        let mut pt_min = f64::INFINITY;
        let mut all_min = f64::INFINITY;
        let mut last_d = d0;
        let mut r_min = f64::INFINITY;
        let mut last_r = r0;
        for &(px, py, cos_th, sin_th) in &stations {
            let dx = ox - px;
            let dy = oy - py;
            // Transform obstacle into chassis body frame at clockwise yaw `th`:
            // +right = (cos_th, -sin_th), +fwd = (sin_th, cos_th).
            let lx = dx * cos_th - dy * sin_th;
            let ly = dx * sin_th + dy * cos_th;
            let d = point_to_chassis_box_dist(lx, ly);
            let r = lx.hypot(ly);
            if d < all_min {
                all_min = d;
            }
            if r < r_min {
                r_min = r;
            }
            last_d = d;
            last_r = r;
            if (d < d0 - 0.002 || d < 0.0) && d < pt_min {
                pt_min = d;
            }
        }
        // When the rover is already inside a virtual keep-out's margin (`d0 < 0`),
        // allow moves that strictly exit outward without ever penetrating deeper—including
        // slow launch ticks whose short lookahead hasn't crossed the rear bumper yet,
        // as long as distance from chassis center increases monotonically (`r_min >= r0`).
        let strictly_exiting = all_min >= d0 - 0.001
            && (last_d > d0 + 0.005 || (r_min >= r0 - 0.001 && last_r > r0 + 0.005));
        if allow_escape_penetration && d0 < 0.0 && strictly_exiting {
            continue;
        }
        if pt_min.is_finite() {
            let entry = (pt_min, ox_f, oy_f);
            if min1.is_none_or(|cur| pt_min < cur.0) {
                min2 = min1;
                min1 = Some(entry);
            } else if min2.is_none_or(|cur| pt_min < cur.0) {
                min2 = Some(entry);
            }
        }
    }
    if min_corroborating >= 2 { min2 } else { min1 }
}

/// Minimum approaching or penetrating chassis-corner margin across an in-place rotational sweep
/// of `sweep_deg` (clockwise positive) around Mouse's turning center.
fn pivot_sweep_margin_detail(
    near_points: &[(f32, f32)],
    sweep_deg: f64,
    min_corroborating: usize,
    allow_escape_penetration: bool,
) -> Option<(f64, f32, f32)> {
    if sweep_deg.abs() < 1.0 || near_points.is_empty() {
        return None;
    }
    let steps = ((sweep_deg.abs() / 5.0).ceil() as usize).clamp(2, 36);
    let mut stations = Vec::with_capacity(steps);
    for idx in 1..=steps {
        let th = (sweep_deg * (idx as f64 / steps as f64)).to_radians();
        let (sin_th, cos_th) = th.sin_cos();
        stations.push((cos_th, sin_th));
    }

    let mut min1: Option<(f64, f32, f32)> = None;
    let mut min2: Option<(f64, f32, f32)> = None;
    for &(ox_f, oy_f) in near_points {
        let ox = f64::from(ox_f);
        let oy = f64::from(oy_f);
        let d0 = point_to_chassis_box_dist(ox, oy);
        let mut pt_min = f64::INFINITY;
        let mut all_min = f64::INFINITY;
        let mut last_d = d0;
        for &(cos_th, sin_th) in &stations {
            let lx = ox * cos_th - oy * sin_th;
            let ly = ox * sin_th + oy * cos_th;
            let d = point_to_chassis_box_dist(lx, ly);
            if d < all_min {
                all_min = d;
            }
            last_d = d;
            if (d < d0 - 0.002 || d < 0.0) && d < pt_min {
                pt_min = d;
            }
        }
        if allow_escape_penetration && d0 < 0.0 && all_min >= d0 - 0.001 && last_d > d0 + 0.005 {
            continue;
        }
        if pt_min.is_finite() {
            let entry = (pt_min, ox_f, oy_f);
            if min1.is_none_or(|cur| pt_min < cur.0) {
                min2 = min1;
                min1 = Some(entry);
            } else if min2.is_none_or(|cur| pt_min < cur.0) {
                min2 = Some(entry);
            }
        }
    }
    if min_corroborating >= 2 { min2 } else { min1 }
}

fn alignment_pivot_sweep_deg(err_deg: f64, align_exit_deg: f64) -> f64 {
    let sign = if err_deg >= 0.0 { 1.0 } else { -1.0 };
    let mag = (err_deg.abs() - align_exit_deg)
        .max(15.0)
        .min(err_deg.abs());
    sign * mag
}

pub fn drive_pivot_sweep_deg(omega_rps: f64) -> f64 {
    if omega_rps.abs() <= 1e-4 {
        return 0.0;
    }
    let sign = omega_rps.signum();
    let mag = (omega_rps.abs().to_degrees() * 0.45).clamp(15.0, 60.0);
    sign * mag
}

/// Swept-body rotational clearance check against recorded virtual/tactile obstacles.
fn check_virtual_pivot_clearance(
    virtual_obstacles: &[(f32, f32)],
    sweep_deg: f64,
) -> Result<(), (StopReason, String)> {
    if let Some((margin, ox, oy)) = pivot_sweep_margin_detail(virtual_obstacles, sweep_deg, 1, true)
        && margin < CURVED_ARC_MIN_MARGIN_M
    {
        return Err((
            StopReason::ObstacleVeto,
            format!(
                "pivot rotational clearance veto (virtual margin={margin:.3} m < {CURVED_ARC_MIN_MARGIN_M:.3} m at R={ox:+.3},F={oy:+.3} sweep={sweep_deg:+.1}deg)"
            ),
        ));
    }
    Ok(())
}

fn check_pivot_clearance_for(
    scan: &LastLidarScan,
    virtual_obstacles: &[(f32, f32)],
    sweep_deg: f64,
) -> Result<(), (StopReason, String)> {
    if !scan.clearance.forward_coverage_ok {
        return Err((
            StopReason::ObstacleVeto,
            "forward LiDAR coverage incomplete".to_owned(),
        ));
    }
    let a = pivot_sweep_margin_detail(&scan.near_points, sweep_deg, 2, false)
        .map(|(m, x, y)| (m, "lidar", x, y));
    let b = pivot_sweep_margin_detail(virtual_obstacles, sweep_deg, 1, true)
        .map(|(m, x, y)| (m, "virtual", x, y));
    let worst = match (a, b) {
        (Some(x), Some(y)) => Some(if x.0 <= y.0 { x } else { y }),
        (Some(x), None) => Some(x),
        (None, Some(y)) => Some(y),
        (None, None) => None,
    };
    if let Some((margin, source, ox, oy)) = worst
        && margin < CURVED_ARC_MIN_MARGIN_M
    {
        return Err((
            StopReason::ObstacleVeto,
            format!(
                "pivot rotational clearance veto ({source} margin={margin:.3} m < {CURVED_ARC_MIN_MARGIN_M:.3} m at R={ox:+.3},F={oy:+.3} sweep={sweep_deg:+.1}deg)"
            ),
        ));
    }
    Ok(())
}

fn check_final_pivot_cmd_clearance(
    last_lidar: Option<&LastLidarScan>,
    virtual_obstacles: &[(f32, f32)],
    now_ms: u64,
    sweep_deg: f64,
) -> Result<(), (StopReason, String)> {
    let Some(scan) = last_lidar else {
        return Err((StopReason::StaleLidar, "no LiDAR scan yet".to_owned()));
    };
    let age_ms = now_ms.saturating_sub(scan.mono_ms);
    if age_ms > MAX_LIDAR_AGE_MS {
        return Err((
            StopReason::StaleLidar,
            format!("LiDAR scan stale ({age_ms} ms > {MAX_LIDAR_AGE_MS} ms)"),
        ));
    }
    check_pivot_clearance_for(scan, virtual_obstacles, sweep_deg)
}

#[derive(Clone, Debug)]
pub struct TelemetryInput {
    pub mono_ms: u64,
    pub v_volts: f64,
    pub l_mps: f64,
    pub r_mps: f64,
    pub odl_cm: f64,
    pub odr_cm: f64,
    pub el_ticks: Option<i64>,
    pub er_ticks: Option<i64>,
    pub gz_raw: i64,
    pub raw_line: Option<String>,
}

impl TelemetryInput {
    /// Wheel displacement in cm, preferring `0.12 mm` raw encoder ticks when available.
    pub fn wheel_pos_cm(&self) -> (f64, f64) {
        match (self.el_ticks, self.er_ticks) {
            (Some(el), Some(er)) => (el as f64 * CM_PER_TICK, er as f64 * CM_PER_TICK),
            _ => (self.odl_cm, self.odr_cm),
        }
    }

    /// Exact rest signature: unchanged raw ticks (if present) else unchanged cm odometers.
    fn rest_pos_key(&self) -> (i64, i64) {
        match (self.el_ticks, self.er_ticks) {
            (Some(el), Some(er)) => (el, er),
            _ => (
                (self.odl_cm * 10.0).round() as i64,
                (self.odr_cm * 10.0).round() as i64,
            ),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DriveRequest {
    pub v_mps: f64,
    pub omega_rps: f64,
    pub lease_ms: u64,
    #[serde(default)]
    pub allow_reverse: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct GimbalRequest {
    pub pan_deg: f64,
    pub tilt_deg: f64,
    #[serde(default = "default_gimbal_speed")]
    pub speed: u16,
    #[serde(default = "default_gimbal_acc")]
    pub acc: u16,
}

fn default_gimbal_speed() -> u16 {
    300
}

fn default_gimbal_acc() -> u16 {
    20
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct GimbalState {
    pub pan_deg: f64,
    pub tilt_deg: f64,
}

impl Default for GimbalState {
    fn default() -> Self {
        Self {
            pan_deg: 0.0,
            tilt_deg: 0.0,
        }
    }
}

/// Snapshot of `mouse_brain::Snapshot`'s LiDAR-corrected 2D SLAM pose used to close
/// `Waypoint` and `Path` tracking on real ground position instead of wheel dead-reckoning.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WorldPoseSample {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_deg: f64,
    pub map_revision: u64,
}

fn is_zero_usize(v: &usize) -> bool {
    *v == 0
}

/// Queue mutation mode for `POST /path`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PathQueueMode {
    /// Start a new path from rest (default one-shot behavior).
    #[default]
    Replace,
    /// Append waypoints onto the tail of an actively driving `Path` without stopping.
    Append,
    /// Replace remaining unvisited waypoints ahead of Mouse smoothly from its live pose.
    Splice,
    /// Refresh the active rolling path's safety lease without altering queued waypoints.
    Renew,
}

impl PathQueueMode {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Replace => "replace",
            Self::Append => "append",
            Self::Splice => "splice",
            Self::Renew => "renew",
        }
    }
}

/// Coordinate frame of waypoints submitted to `POST /path`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PathWaypointFrame {
    /// Relative to Mouse's current live pose `(dx_m forward, dy_m right)`.
    Rover,
    /// Relative to the end and exit tangent of the currently queued path `(dx_m forward, dy_m right)`.
    Tail,
    /// Absolute SLAM map world coordinates `(x_m east/right, y_m north/fwd@0°)`.
    World,
    /// Already expressed in the active path's step-start local anchor frame.
    Anchor,
}

/// A queue edit in the submitted waypoint frame. Heading is always relative
/// to the original step launch, even when the points are in another frame.
pub(crate) struct PathQueueEdit<'a> {
    pub mode: PathQueueMode,
    pub frame: PathWaypointFrame,
    pub raw_waypoints: &'a [(f64, f64)],
    pub final_heading_deg: Option<f64>,
    pub lease_ms: Option<u64>,
    pub expected_step_id: Option<u64>,
}

/// Summary returned after an in-flight `append`, `splice`, or `renew` mutation on an active path.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct PathQueueUpdate {
    pub step_id: u64,
    pub mode: PathQueueMode,
    pub move_spec: String,
    pub waypoints_remaining: usize,
    pub waypoints_total: usize,
    pub active_segment: usize,
    pub remaining_m: f64,
    pub splices: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lease_remaining_ms: Option<u64>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CompletedStep {
    #[serde(default, skip_serializing_if = "SensorRig::is_original")]
    pub sensor_rig: SensorRig,
    pub step_id: u64,
    pub move_spec: String,
    pub stop_reason: StopReason,
    pub settled_at_rest: bool,
    pub drive_writes: usize,
    pub duration_ms: u64,
    pub travel_cm: f64,
    pub gyro_deg: f64,
    /// Signed final yaw minus requested yaw. Includes live SLAM corrections when available.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub final_heading_error_deg: Option<f64>,
    #[serde(default, skip_serializing_if = "is_zero_usize")]
    pub slam_corrections: usize,
    #[serde(default, skip_serializing_if = "is_zero_usize")]
    pub nudge_ticks: usize,
    #[serde(default, skip_serializing_if = "is_zero_usize")]
    pub path_splices: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub veto_detail: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub replaced_by_step_id: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub replaced_by_move: Option<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub effectiveness_events: Vec<EffectivenessEvent>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pre_scan_hex: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub post_scan_hex: Option<String>,
}

pub const MAX_RECENT_STEPS: usize = 32;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct StepPose {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_deg: f64,
}

impl StepPose {
    pub fn rounded(x_m: f64, y_m: f64, heading_deg: f64) -> Self {
        Self {
            x_m: (x_m * 1000.0).round() / 1000.0,
            y_m: (y_m * 1000.0).round() / 1000.0,
            heading_deg: (heading_deg * 10.0).round() / 10.0,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct StepHistoryEntry {
    pub step_id: u64,
    pub move_spec: String,
    pub stop_reason: StopReason,
    pub settled_at_rest: bool,
    pub duration_ms: u64,
    pub travel_cm: f64,
    pub gyro_deg: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub final_heading_error_deg: Option<f64>,
    #[serde(default, skip_serializing_if = "is_zero_usize")]
    pub nudge_ticks: usize,
    #[serde(default, skip_serializing_if = "is_zero_usize")]
    pub path_splices: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub veto_detail: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub replaced_by_step_id: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start_pose: Option<StepPose>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub end_pose: Option<StepPose>,
}

impl StepHistoryEntry {
    pub fn from_completed(step: &CompletedStep) -> Self {
        Self {
            step_id: step.step_id,
            move_spec: step.move_spec.clone(),
            stop_reason: step.stop_reason,
            settled_at_rest: step.settled_at_rest,
            duration_ms: step.duration_ms,
            travel_cm: step.travel_cm,
            gyro_deg: step.gyro_deg,
            final_heading_error_deg: step.final_heading_error_deg,
            nudge_ticks: step.nudge_ticks,
            path_splices: step.path_splices,
            veto_detail: step.veto_detail.clone(),
            replaced_by_step_id: step.replaced_by_step_id,
            start_pose: None,
            end_pose: None,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct MotionStatus {
    pub motion_enabled: bool,
    pub mode: &'static str,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub active_step_id: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub active_move: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub path_waypoints_remaining: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub path_waypoints_total: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub path_active_segment: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub path_remaining_m: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub path_splices: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub path_lease_remaining_ms: Option<u64>,
    pub cmd_left_mps: f64,
    pub cmd_right_mps: f64,
    pub lidar_age_ms: Option<u64>,
    pub telemetry_age_ms: Option<u64>,
    pub lidar: Option<LidarClearance>,
    pub camera_mount: CameraMount,
    pub gimbal: Option<GimbalState>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub last_stop_reason: Option<StopReason>,
    /// First report of a stall, retained through the firmware's zero acknowledgement.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub motor_stall: Option<MotorProgress>,
    pub effectiveness_policy: EffectivenessPolicy,
    /// Latched protective motion effectiveness fault (cleared only via stationary `POST /stop`).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub motion_fault: Option<EffectivenessEvent>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub active_effectiveness_events: Vec<EffectivenessEvent>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub recent_effectiveness_events: Vec<EffectivenessEvent>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub last_step: Option<CompletedStep>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub recent_steps: Vec<StepHistoryEntry>,
}

/// Output actions emitted by `MotionSupervisor` for the single UART writer thread.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SupervisorOutputs {
    /// Raw JSON command lines to write to `/dev/ttyAMA0` in order.
    pub uart_lines: Vec<String>,
    /// Set when a bounded step finishes settling and is ready to broadcast to clients.
    pub completed_step: Option<CompletedStep>,
    /// Newly confirmed motion effectiveness events emitted on this tick/telemetry frame.
    pub effectiveness_events: Vec<EffectivenessEvent>,
}

/// ESP32 v7 progress diagnostics. A zero mask can accompany a new stop count
/// if a zero command cleared the firmware latch between two telemetry reports.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub struct MotorProgress {
    pub stall_mask: u8,
    pub stalls_total: u32,
    pub recoveries_left: u32,
    pub recoveries_right: u32,
}

impl MotorProgress {
    pub(crate) fn parse(v: &Value) -> Option<Self> {
        let mask = v.get("stall")?.as_u64()?;
        if mask > 3 {
            return None;
        }
        Some(Self {
            stall_mask: mask as u8,
            stalls_total: v.get("stalls")?.as_u64()?.try_into().ok()?,
            recoveries_left: v.get("rec_l")?.as_u64()?.try_into().ok()?,
            recoveries_right: v.get("rec_r")?.as_u64()?.try_into().ok()?,
        })
    }

    fn detail(self) -> String {
        let side = match self.stall_mask {
            1 => "left",
            2 => "right",
            3 => "both",
            _ => "unknown (mask already cleared)",
        };
        format!(
            "ESP32 motor stall, side={side}, total={}",
            self.stalls_total
        )
    }
}

/// Optional timing, IMU and wheel progress fields from `T=1001`.
#[derive(Clone, Copy, Debug, Default)]
struct TelemetryMeta {
    motor: Option<MotorProgress>,
    esp32_fw: Option<u32>,
    esp32_ms: Option<u64>,
    gyro_samples: Option<u64>,
    gz_sum: Option<i64>,
    pwm: Option<[i16; 2]>,
}

fn parse_telemetry_meta(raw: Option<&str>) -> TelemetryMeta {
    let Some(s) = raw else {
        return TelemetryMeta::default();
    };
    let Ok(v) = serde_json::from_str::<Value>(s.trim()) else {
        return TelemetryMeta::default();
    };
    TelemetryMeta {
        motor: MotorProgress::parse(&v),
        esp32_fw: v
            .get("fw")
            .and_then(Value::as_u64)
            .and_then(|n| u32::try_from(n).ok()),
        esp32_ms: v.get("ms").and_then(Value::as_u64),
        gyro_samples: v.get("gn").and_then(Value::as_u64),
        gz_sum: v.get("gzs").and_then(Value::as_i64),
        pwm: v
            .get("pl")
            .and_then(Value::as_i64)
            .zip(v.get("pr").and_then(Value::as_i64))
            .and_then(|(l, r)| Some([i16::try_from(l).ok()?, i16::try_from(r).ok()?])),
    }
}

/// Pi-local closed-loop yaw-rate PI controller that maps `(v_mps, omega_target_rps)` plus
/// live gyro `omega_meas_rps` into differential wheel targets `(left, right)`.
/// Automatically compensates for carpet vs. hardwood scrub and inner-wheel freewheeling drag,
/// while preventing inner-wheel reverse-PWM lockups during forward rolling arcs.
#[derive(Clone, Copy, Debug, Default)]
struct YawRateController {
    integral_mps: f64,
    prev_omega_sign: f64,
    prev_diff_mps: f64,
}

impl YawRateController {
    fn reset(&mut self) {
        self.integral_mps = 0.0;
        self.prev_omega_sign = 0.0;
        self.prev_diff_mps = 0.0;
    }

    fn compute(
        &mut self,
        v_mps: f64,
        omega_target_rps: f64,
        omega_meas_rps: f64,
        dt_s: f64,
    ) -> (f64, f64) {
        let sign = if omega_target_rps.abs() < 0.02 {
            0.0
        } else {
            omega_target_rps.signum()
        };
        // Clear stale integral immediately when turning direction reverses or straightens out.
        if (sign != 0.0 && self.prev_omega_sign != 0.0 && sign != self.prev_omega_sign)
            || (omega_target_rps.abs() < 0.02 && v_mps.abs() < 0.02)
        {
            self.integral_mps = 0.0;
        }
        if sign != 0.0 {
            self.prev_omega_sign = sign;
        }

        let ff_diff = omega_target_rps * (EFFECTIVE_ARC_TRACK_WIDTH_M * 0.5);
        // During forward rolling arcs (including tight R=0.18 m figure-eight lobes at v=0.08 m/s),
        // keep the inner wheel >= INNER_WHEEL_ROLL_MIN_MPS so the ESP32 motor driver neither flips
        // direction pins into reverse PWM nor engages TB6612 active short-brake (`0.000 m/s`),
        // which otherwise anchors one side on carpet and cuts turning rate in half.
        // True in-place pivots (`v <= 0.04`) or extreme spot-spins retain counter-rotation.
        let forward_rolling_arc = v_mps > 0.04 && ff_diff.abs() <= v_mps * 2.50;
        let inner_floor = if forward_rolling_arc {
            INNER_WHEEL_ROLL_MIN_MPS.min(v_mps * 0.5)
        } else {
            0.0
        };
        let max_diff = if forward_rolling_arc {
            (MAX_WHEEL_MPS - inner_floor) * 0.5
        } else {
            MAX_WHEEL_MPS
        };

        let err_rps = omega_target_rps - omega_meas_rps;
        // Clamp integral against windup when differential is already saturated against `max_diff`.
        let proposed_int = (self.integral_mps + YAW_RATE_KI_MPS_PER_RAD * err_rps * dt_s)
            .clamp(-YAW_RATE_INT_CLAMP_MPS, YAW_RATE_INT_CLAMP_MPS);
        let raw_diff = ff_diff + YAW_RATE_KP_MPS_PER_RPS * err_rps + proposed_int;
        if raw_diff.abs() < max_diff || err_rps * self.integral_mps < 0.0 {
            self.integral_mps = proposed_int;
        }
        let target_diff = (ff_diff + YAW_RATE_KP_MPS_PER_RPS * err_rps + self.integral_mps)
            .clamp(-max_diff, max_diff);
        let diff = ramp_toward(
            self.prev_diff_mps,
            target_diff,
            YAW_RATE_DIFF_SLEW_MPS2 * dt_s.max(0.01),
        )
        .clamp(-max_diff, max_diff);
        self.prev_diff_mps = diff;

        if forward_rolling_arc {
            // Keep the inner wheel rolling >= `inner_floor` (unbraked) while lifting the outer
            // wheel up to `MAX_WHEEL_MPS` when a tight carpet turn needs full `2 * |diff|` span.
            let half_span = diff.abs();
            let lo = inner_floor + half_span;
            let hi = (MAX_WHEEL_MPS - half_span).max(lo);
            let v_eff = v_mps.clamp(lo, hi);
            let left = (v_eff + diff).clamp(inner_floor, MAX_WHEEL_MPS);
            let right = (v_eff - diff).clamp(inner_floor, MAX_WHEEL_MPS);
            (left, right)
        } else {
            // Preserve requested steering curvature if `|v| + |diff|` would saturate a wheel.
            let max_v_for_diff = (MAX_WHEEL_MPS - diff.abs()).max(0.0);
            let v_eff = v_mps.clamp(-max_v_for_diff, max_v_for_diff);
            let left = (v_eff + diff).clamp(-MAX_WHEEL_MPS, MAX_WHEEL_MPS);
            let right = (v_eff - diff).clamp(-MAX_WHEEL_MPS, MAX_WHEEL_MPS);
            (left, right)
        }
    }

    /// Exact unslewed wheel speeds for a verified safety-avoidance arc `(v_mps, omega_target_rps)`,
    /// bypassing differential slew and inner-wheel rolling floor when safety requires an immediate
    /// steering jump.
    fn compute_immediate(&mut self, v_mps: f64, omega_target_rps: f64) -> (f64, f64) {
        let diff = (omega_target_rps * (EFFECTIVE_ARC_TRACK_WIDTH_M * 0.5))
            .clamp(-MAX_WHEEL_MPS, MAX_WHEEL_MPS);
        self.integral_mps = 0.0;
        self.prev_diff_mps = diff;
        self.prev_omega_sign = if omega_target_rps.abs() < 0.02 {
            0.0
        } else {
            omega_target_rps.signum()
        };
        let max_v = (MAX_WHEEL_MPS - diff.abs()).max(0.0);
        let v_eff = v_mps.clamp(-max_v, max_v);
        (
            round_5mmps((v_eff + diff).clamp(-MAX_WHEEL_MPS, MAX_WHEEL_MPS)),
            round_5mmps((v_eff - diff).clamp(-MAX_WHEEL_MPS, MAX_WHEEL_MPS)),
        )
    }
}

/// Realizable `(v_mps, omega_rps)` produced after clamping `(v_mps, omega_rps)` to `±MAX_WHEEL_MPS`
/// and rounding each wheel speed to `5 mm/s`.
fn realizable_arc_for_wheels(v_mps: f64, omega_rps: f64) -> (f64, f64) {
    let diff =
        (omega_rps * (EFFECTIVE_ARC_TRACK_WIDTH_M * 0.5)).clamp(-MAX_WHEEL_MPS, MAX_WHEEL_MPS);
    let max_v = (MAX_WHEEL_MPS - diff.abs()).max(0.0);
    let v_eff = v_mps.clamp(-max_v, max_v);
    let left = round_5mmps((v_eff + diff).clamp(-MAX_WHEEL_MPS, MAX_WHEEL_MPS));
    let right = round_5mmps((v_eff - diff).clamp(-MAX_WHEEL_MPS, MAX_WHEEL_MPS));
    (
        0.5 * (left + right),
        (left - right) / EFFECTIVE_ARC_TRACK_WIDTH_M,
    )
}

struct ActiveStep {
    step_id: u64,
    mv: StepMove,
    started_ms: u64,
    duration_cap_ms: u64,
    queue_lease_expires_ms: Option<u64>,
    path_splices: usize,
    last_cmd_ms: Option<u64>,
    start_pos_cm: (f64, f64),
    prev_pos_cm: (f64, f64),
    last_tel_ms: Option<u64>,
    last_esp32_ms: Option<u64>,
    last_gyro_samples: Option<u64>,
    last_gz_sum: Option<i64>,
    last_gz_raw: Option<i64>,
    gz_bias: f64,
    integrated_yaw_deg: f64,
    last_yaw_rate_dps: f64,
    local_x_m: f64,
    local_y_m: f64,
    start_world_pose: Option<WorldPoseSample>,
    last_slam_revision: u64,
    slam_corrections: usize,
    progress_cm: f64,
    cur_linear_mps: f64,
    cur_pivot_mps: f64,
    cur_trim_mps: f64,
    cur_omega_rps: f64,
    nudge_omega_rps: f64,
    nudge_speed_cap_mps: Option<f64>,
    nudge_ticks: usize,
    last_nudge_trace_ms: Option<u64>,
    yaw_ctrl: YawRateController,
    waypoint_aligning: bool,
    align_exit_deg: f64,
    final_goal_approached: bool,
    path_idx: usize,
    drive_writes: usize,
    esp32_fw: Option<u32>,
    stop_request_us: Option<u64>,
    pre_scan_hex: Option<String>,
    veto_detail: Option<String>,
    trace_events: Vec<Value>,
    phase: StepPhase,
}

struct LastLidarScan {
    rig: SensorRig,
    mono_ms: u64,
    clearance: LidarClearance,
    rear_clearance: RearLidarClearance,
    raw: Vec<u8>,
    near_points: Vec<(f32, f32)>,
}

struct ArcAvoidanceDecision {
    nudge_omega_rps: f64,
    speed_cap_mps: Option<f64>,
    safe_target: Option<(f64, f64)>,
    active_trace: Option<(f64, f64, f64)>,
}

enum StepPhase {
    Driving,
    Settling {
        reason: StopReason,
        stopped_ms: u64,
        quiet_run: usize,
        quiet_ref_pos: Option<(i64, i64)>,
        last_zero_ms: u64,
    },
}

struct ActiveDrive {
    target_v_mps: f64,
    target_omega_rps: f64,
    cur_v_mps: f64,
    cur_omega_rps: f64,
    yaw_ctrl: YawRateController,
    lease_expires_ms: u64,
    last_cmd_ms: Option<u64>,
    soft_wall: bool,
}

impl ActiveDrive {
    fn min_fwd_m(&self) -> f64 {
        if self.soft_wall {
            SOFT_WALL_HARD_STOP_M
        } else {
            STOP_CLEARANCE_M + BRAKING_MARGIN_M
        }
    }
}

enum Mode {
    Idle,
    Step(Box<ActiveStep>),
    Drive(ActiveDrive),
}

pub struct MotionSupervisor {
    enabled: bool,
    mode: Mode,
    next_step_id: u64,
    cmd_left_mps: f64,
    cmd_right_mps: f64,
    last_lidar: Option<LastLidarScan>,
    /// Set on lift cutout so no movement (including pivots) can resume until a fresh grounded scan arrives.
    requires_grounded_lidar: bool,
    /// Fresh console IMU surface context `(surface, vib_rms_mg, rough_active)` attached to
    /// emitted effectiveness events before they are stored in status/history/traces.
    surface_context: Option<(String, u16, bool)>,
    /// Synthetic body-frame keep-out points projected from visual-only `low_obstacle` landmarks.
    virtual_obstacles: Vec<(f32, f32)>,
    /// Confirmed live rear drop-brink body-frame points `(right_m, forward_m)` from rear ToF.
    rear_drop_points: Vec<(f32, f32)>,
    /// Latest 2D SLAM world pose from `mouse_brain::Snapshot` (`map_revision > 0` once seeded).
    last_world_pose: Option<WorldPoseSample>,
    /// Independent external position fix from the latest accepted LiDAR scan-to-map match
    /// (never overwritten by wheel-encoder dead-reckoning).
    last_lidar_fix: Option<Fix>,
    last_telemetry: Option<TelemetryInput>,
    /// Monotonic timestamp when continuous telemetry first dipped below `MIN_BATTERY_V`.
    low_battery_since_ms: Option<u64>,
    /// Fresh telemetry packets required after an ESP32 reset & reinit before motion resumes.
    reinit_samples_required: u8,
    idle_gz_ema: f64,
    idle_gz_initialized: bool,
    last_telemetry_meta: TelemetryMeta,
    last_yaw_rate_rps: f64,
    last_reflex_scale: f64,
    last_reflex_blocker: Option<&'static str>,
    pub(crate) camera_mount: CameraMount,
    gimbal: GimbalState,
    last_stop_reason: Option<StopReason>,
    motor_stall: Option<MotorProgress>,
    effectiveness: EffectivenessTracker,
    motion_fault: Option<EffectivenessEvent>,
    recent_effectiveness_events: VecDeque<EffectivenessEvent>,
    effectiveness_counts: BTreeMap<(EffectivenessFaultKind, EffectivenessAction), u64>,
    last_step: Option<CompletedStep>,
    recent_steps: VecDeque<StepHistoryEntry>,
    last_trace: Option<Value>,
}

impl MotionSupervisor {
    pub fn new(enabled: bool) -> Self {
        Self::with_effectiveness_policy(enabled, EffectivenessPolicy::default())
    }

    pub fn with_effectiveness_policy(enabled: bool, policy: EffectivenessPolicy) -> Self {
        Self {
            enabled,
            mode: Mode::Idle,
            next_step_id: 1,
            cmd_left_mps: 0.0,
            cmd_right_mps: 0.0,
            last_lidar: None,
            requires_grounded_lidar: false,
            surface_context: None,
            virtual_obstacles: Vec::new(),
            rear_drop_points: Vec::new(),
            last_world_pose: None,
            last_lidar_fix: None,
            last_telemetry: None,
            low_battery_since_ms: None,
            reinit_samples_required: 0,
            idle_gz_ema: 0.0,
            idle_gz_initialized: false,
            last_telemetry_meta: TelemetryMeta::default(),
            last_yaw_rate_rps: 0.0,
            last_reflex_scale: 1.0,
            last_reflex_blocker: None,
            camera_mount: CameraMount::PanTilt,
            gimbal: GimbalState::default(),
            last_stop_reason: None,
            motor_stall: None,
            effectiveness: EffectivenessTracker::new(policy),
            motion_fault: None,
            recent_effectiveness_events: VecDeque::new(),
            effectiveness_counts: BTreeMap::new(),
            last_step: None,
            recent_steps: VecDeque::new(),
            last_trace: None,
        }
    }

    pub fn effectiveness_policy(&self) -> EffectivenessPolicy {
        self.effectiveness.policy()
    }

    pub fn set_effectiveness_policy(&mut self, policy: EffectivenessPolicy) {
        self.effectiveness.set_policy(policy);
    }

    pub fn effectiveness_counts(
        &self,
    ) -> &BTreeMap<(EffectivenessFaultKind, EffectivenessAction), u64> {
        &self.effectiveness_counts
    }

    pub fn set_lidar_fix(&mut self, fix: Option<Fix>) {
        self.last_lidar_fix = fix;
    }

    /// Invalidate cached LiDAR clearance scans (e.g. upon lift cutout) so stale or airborne
    /// scans cannot authorize movement or post-step alignment until a fresh grounded scan arrives.
    pub fn invalidate_lidar(&mut self) {
        self.last_lidar = None;
        self.requires_grounded_lidar = true;
    }

    /// Attach or clear the current fresh console IMU surface/vibration snapshot so newly emitted
    /// effectiveness events carry consistent surface context across stream, status, and traces.
    pub fn set_surface_context(&mut self, ctx: Option<(String, u16, bool)>) {
        self.surface_context = ctx;
    }

    /// Current applied drive velocity `(v_mps, omega_rps)` and soft-wall `reflex_scale` (`0..=1`).
    pub fn drive_feedback(&self) -> (f64, f64, f64) {
        let (v, w) = match &self.mode {
            Mode::Drive(drv) => (drv.target_v_mps, drv.target_omega_rps),
            _ => (0.0, 0.0),
        };
        (v, w, self.last_reflex_scale)
    }

    /// Exact limiting Reflex gate from the most recent active check (`"lidar"`, `"low_tof"`,
    /// `"arc"`, `"rear"`, `"rear_drop"`, `"blind"`), or `None` when unrestricted.
    pub fn reflex_blocker(&self) -> Option<&'static str> {
        self.last_reflex_blocker
    }

    /// Nearest forward virtual/below-LiDAR obstacle inside the front chassis corridor (metres).
    pub fn virtual_forward_clearance_m(&self) -> Option<f64> {
        virtual_front_clearance_m(&self.virtual_obstacles)
    }

    /// Effective forward clearance (metres) fused across latest LiDAR and active virtual
    /// obstacles — matches the exact distance evaluated by Reflex soft-wall and hard-stop checks.
    pub fn effective_forward_clearance_m(&self) -> Option<f64> {
        let lidar_fwd = self
            .last_lidar
            .as_ref()
            .and_then(|s| s.clearance.forward_clearance_m);
        fused_front_clearance_m(lidar_fwd, &self.virtual_obstacles)
    }

    /// Clear stale idle Reflex latches once live clearances show the path is unobstructed again
    /// (e.g. after removing a blocking landmark or obstacle while parked).
    pub fn refresh_idle_reflex_feedback(&mut self) {
        if !matches!(self.mode, Mode::Idle) {
            return;
        }
        let lidar_veto = self
            .last_lidar
            .as_ref()
            .is_some_and(|s| s.clearance.reflex_veto || !s.clearance.forward_coverage_ok);
        let eff_clear = self
            .effective_forward_clearance_m()
            .is_some_and(|c| c >= SOFT_WALL_START_M);
        if !lidar_veto && eff_clear {
            self.last_reflex_scale = 1.0;
            self.last_reflex_blocker = None;
        }
    }

    pub fn is_enabled(&self) -> bool {
        self.enabled
    }

    pub fn is_idle(&self) -> bool {
        matches!(self.mode, Mode::Idle)
    }

    /// Annotate the most recently completed step as handed off to an automatic 1-shot replan step.
    pub fn mark_last_step_replaced(&mut self, next_step_id: u64, next_move: &str) {
        if let Some(step) = self.last_step.as_mut() {
            step.replaced_by_step_id = Some(next_step_id);
            step.replaced_by_move = Some(next_move.to_owned());
            let completed_id = step.step_id;
            if let Some(entry) = self
                .recent_steps
                .iter_mut()
                .rev()
                .find(|e| e.step_id == completed_id)
            {
                entry.replaced_by_step_id = Some(next_step_id);
            }
        }
    }

    /// Attach world-frame start/end poses from `Navigation` onto a completed step's history entry.
    pub fn annotate_step_poses(
        &mut self,
        step_id: u64,
        start_pose: Option<StepPose>,
        end_pose: Option<StepPose>,
    ) {
        if let Some(entry) = self
            .recent_steps
            .iter_mut()
            .rev()
            .find(|e| e.step_id == step_id)
        {
            entry.start_pose = start_pose;
            entry.end_pose = end_pose;
        }
    }

    /// True while a wheel drive lease or driving step phase is actively issuing wheel commands
    /// (false when idle or already settling at zero speed).
    pub fn is_actively_driving(&self) -> bool {
        match &self.mode {
            Mode::Drive(_) => true,
            Mode::Step(st) => matches!(st.phase, StepPhase::Driving),
            Mode::Idle => false,
        }
    }

    /// Update synthetic body-frame keep-out obstacle points (e.g. below-LiDAR floor boxes
    /// pinned via `POST /landmarks` with `low_obstacle: true`).
    pub fn set_virtual_obstacles(&mut self, pts: Vec<(f32, f32)>) {
        self.virtual_obstacles = pts;
        self.refresh_idle_reflex_feedback();
    }

    /// Update confirmed live rear drop-brink points `(right_m, forward_m)` from the rear ToF
    /// observer so reverse moves always halt before a rear drop regardless of pitch shift.
    pub fn set_rear_drop_points(&mut self, pts: Vec<(f32, f32)>) {
        self.rear_drop_points = pts;
    }

    /// Supply the latest LiDAR-corrected 2D SLAM pose from `mouse_brain::Snapshot`.
    /// Whenever a fresh 5 Hz scan-match advances `map_revision` during a `Waypoint` or `Path`
    /// step, projects the world pose back into the step-start local `(fwd, right, unwrapped yaw)`
    /// frame so carpet wheel scrub never accumulates across curved orbits.
    pub fn set_world_pose(&mut self, pose: Option<WorldPoseSample>) {
        self.last_world_pose = pose;
        let Some(cur) = pose else {
            return;
        };
        let Mode::Step(st) = &mut self.mode else {
            return;
        };
        if !matches!(st.phase, StepPhase::Driving)
            || !matches!(st.mv, StepMove::Waypoint { .. } | StepMove::Path { .. })
        {
            return;
        }
        let Some(start) = st.start_world_pose else {
            return;
        };
        if cur.map_revision < st.last_slam_revision {
            // Map was reset mid-step; detach cleanly and continue on encoder + gyro.
            st.start_world_pose = None;
            return;
        }
        if cur.map_revision <= st.last_slam_revision {
            return;
        }
        st.last_slam_revision = cur.map_revision;
        let (sin_s, cos_s) = start.heading_deg.to_radians().sin_cos();
        let wx = cur.x_m - start.x_m;
        let wy = cur.y_m - start.y_m;
        // World (+x right, +y north/fwd@0°) -> step-start local (+x fwd, +y right).
        let slam_x = wx * sin_s + wy * cos_s;
        let slam_y = wx * cos_s - wy * sin_s;
        let pos_err = (slam_x - st.local_x_m).hypot(slam_y - st.local_y_m);
        let rel_yaw = wrap_deg(cur.heading_deg - start.heading_deg);
        let yaw_err = wrap_deg(rel_yaw - st.integrated_yaw_deg);
        if pos_err <= SLAM_MAX_CORRECTION_M && yaw_err.abs() <= SLAM_MAX_YAW_CORRECTION_DEG {
            st.local_x_m = slam_x;
            st.local_y_m = slam_y;
            st.integrated_yaw_deg += yaw_err.clamp(-SLAM_MAX_YAW_STEP_DEG, SLAM_MAX_YAW_STEP_DEG);
            st.slam_corrections += 1;
        }
    }

    fn combined_arc_margin_horizon(
        &self,
        near_points: &[(f32, f32)],
        v_mps: f64,
        omega_rps: f64,
        arc_len_m: f64,
    ) -> Option<(f64, &'static str, f32, f32)> {
        let a = curved_arc_margin_horizon(
            near_points,
            v_mps,
            omega_rps,
            arc_len_m,
            MIN_ARC_LIDAR_RETURNS,
            false,
        )
        .map(|(m, x, y)| (m, "lidar", x, y));
        let b = curved_arc_margin_horizon(
            &self.virtual_obstacles,
            v_mps,
            omega_rps,
            arc_len_m,
            1,
            true,
        )
        .map(|(m, x, y)| (m, "virtual", x, y));
        match (a, b) {
            (Some(x), Some(y)) => Some(if x.0 <= y.0 { x } else { y }),
            (Some(x), None) => Some(x),
            (None, Some(y)) => Some(y),
            (None, None) => None,
        }
    }

    fn combined_arc_margin_detail(
        &self,
        near_points: &[(f32, f32)],
        v_mps: f64,
        omega_rps: f64,
        scan_age_s: f64,
    ) -> Option<(f64, &'static str, f32, f32)> {
        // Require 2 corroborating LiDAR rays so a single glass-refraction multipath glint never
        // false-vetoes, while keeping strict single-point protection on synthetic virtual keep-outs.
        let a = curved_arc_margin_detail(
            near_points,
            v_mps,
            omega_rps,
            scan_age_s,
            MIN_ARC_LIDAR_RETURNS,
            false,
        )
        .map(|(m, x, y)| (m, "lidar", x, y));
        let b = curved_arc_margin_detail(
            &self.virtual_obstacles,
            v_mps,
            omega_rps,
            scan_age_s,
            1,
            true,
        )
        .map(|(m, x, y)| (m, "virtual", x, y));
        match (a, b) {
            (Some(x), Some(y)) => Some(if x.0 <= y.0 { x } else { y }),
            (Some(x), None) => Some(x),
            (None, Some(y)) => Some(y),
            (None, None) => None,
        }
    }

    pub fn last_trace(&self) -> Option<&Value> {
        self.last_trace.as_ref()
    }

    pub fn status(&self, now_ms: u64) -> MotionStatus {
        let mut path_waypoints_remaining = None;
        let mut path_waypoints_total = None;
        let mut path_active_segment = None;
        let mut path_remaining_m = None;
        let mut path_splices = None;
        let mut path_lease_remaining_ms = None;

        let (mode_str, active_step_id, active_move) = match &self.mode {
            Mode::Idle => ("idle", None, None),
            Mode::Step(st) => {
                if let StepMove::Path { waypoints, .. } = &st.mv {
                    let rem_wps = waypoints.len().saturating_sub(st.path_idx);
                    let rem_m = path_remaining_distance_m(
                        waypoints,
                        st.path_idx,
                        st.local_x_m,
                        st.local_y_m,
                    );
                    path_waypoints_remaining = Some(rem_wps);
                    path_waypoints_total = Some(waypoints.len());
                    path_active_segment = Some(st.path_idx);
                    path_remaining_m = Some((rem_m * 1000.0).round() / 1000.0);
                    path_splices = Some(st.path_splices);
                    path_lease_remaining_ms = st
                        .queue_lease_expires_ms
                        .map(|exp| exp.saturating_sub(now_ms));
                }
                (
                    match st.phase {
                        StepPhase::Driving => "step",
                        StepPhase::Settling { .. } => "settling",
                    },
                    Some(st.step_id),
                    Some(st.mv.spec_string()),
                )
            }
            Mode::Drive(_) => ("drive", None, None),
        };
        MotionStatus {
            motion_enabled: self.enabled,
            mode: mode_str,
            active_step_id,
            active_move,
            path_waypoints_remaining,
            path_waypoints_total,
            path_active_segment,
            path_remaining_m,
            path_splices,
            path_lease_remaining_ms,
            cmd_left_mps: self.cmd_left_mps,
            cmd_right_mps: self.cmd_right_mps,
            lidar_age_ms: self
                .last_lidar
                .as_ref()
                .map(|scan| now_ms.saturating_sub(scan.mono_ms)),
            telemetry_age_ms: self
                .last_telemetry
                .as_ref()
                .map(|t| now_ms.saturating_sub(t.mono_ms)),
            lidar: self.last_lidar.as_ref().map(|scan| scan.clearance),
            camera_mount: self.camera_mount,
            gimbal: (self.camera_mount == CameraMount::PanTilt).then_some(self.gimbal),
            last_stop_reason: self.last_stop_reason,
            motor_stall: self.motor_stall,
            effectiveness_policy: self.effectiveness.policy(),
            motion_fault: self.motion_fault.clone(),
            active_effectiveness_events: self.effectiveness.active_events(),
            recent_effectiveness_events: self.recent_effectiveness_events.iter().cloned().collect(),
            last_step: self.last_step.clone(),
            recent_steps: self.recent_steps.iter().cloned().collect(),
        }
    }

    pub fn observe_lidar(&mut self, now_ms: u64, rev_bytes: &[u8]) -> SupervisorOutputs {
        self.observe_lidar_on(now_ms, rev_bytes, SensorRig::Original)
    }

    pub(crate) fn observe_lidar_on(
        &mut self,
        now_ms: u64,
        rev_bytes: &[u8],
        rig: SensorRig,
    ) -> SupervisorOutputs {
        let (clearance, rear_clearance, near_points) = evaluate_ld19_scan_full_on(rev_bytes, rig);
        let mut veto_step_detail: Option<String> = None;
        let mut veto_drive = false;
        let step_arc_check = match &self.mode {
            Mode::Step(st)
                if matches!(st.phase, StepPhase::Driving)
                    && matches!(st.mv, StepMove::Forward { .. }) =>
            {
                Some((st.cur_linear_mps, st.cur_omega_rps, false, 0.0, 0.0))
            }
            Mode::Step(st)
                if matches!(st.phase, StepPhase::Driving)
                    && matches!(st.mv, StepMove::Waypoint { .. } | StepMove::Path { .. })
                    && !st.waypoint_aligning =>
            {
                let (nom_v, nom_w) = nominal_curved_targets(st);
                Some((st.cur_linear_mps, st.cur_omega_rps, true, nom_v, nom_w))
            }
            _ => None,
        };
        let step_reverse_check = match &self.mode {
            Mode::Step(st)
                if matches!(st.phase, StepPhase::Driving)
                    && matches!(st.mv, StepMove::Reverse { .. }) =>
            {
                Some(st.cur_linear_mps.max(MIN_REVERSE_SPEED_MPS))
            }
            _ => None,
        };
        let step_pivot_check = match &self.mode {
            Mode::Step(st)
                if matches!(st.phase, StepPhase::Driving)
                    && matches!(st.mv, StepMove::Waypoint { .. } | StepMove::Path { .. })
                    && st.waypoint_aligning =>
            {
                curved_step_align_err_deg(st)
                    .filter(|err| err.abs() > st.align_exit_deg)
                    .map(|err| alignment_pivot_sweep_deg(err, st.align_exit_deg))
            }
            _ => None,
        };
        let drive_arc_check = match &self.mode {
            Mode::Drive(drv) if drv.target_v_mps > 0.0 => Some((
                drv.cur_v_mps.max(drv.target_v_mps * 0.5),
                drv.cur_omega_rps,
                drv.target_v_mps,
                drv.target_omega_rps,
                drv.min_fwd_m(),
                !drv.soft_wall,
            )),
            _ => None,
        };
        let drive_reverse_check = match &self.mode {
            Mode::Drive(drv) if drv.target_v_mps < 0.0 || drv.cur_v_mps < 0.0 => Some((
                drv.cur_v_mps.min(-MIN_REVERSE_SPEED_MPS),
                drv.cur_omega_rps,
                drv.target_v_mps.min(-MIN_REVERSE_SPEED_MPS),
                drv.target_omega_rps,
            )),
            _ => None,
        };
        let scan_snapshot = LastLidarScan {
            rig,
            mono_ms: now_ms,
            clearance,
            rear_clearance,
            raw: rev_bytes.to_vec(),
            near_points,
        };
        let mut pending_nudge: Option<(f64, Option<f64>)> = None;
        if let Some((v, w, can_nudge, nom_v, nom_w)) = step_arc_check
            && let Err((_, msg)) = self.check_arc_clearance(
                &scan_snapshot,
                0.0,
                v,
                w,
                STOP_CLEARANCE_M + BRAKING_MARGIN_M,
            )
        {
            if can_nudge
                && let Some((best_v, best_w, _margin)) = self.find_best_arc_nudge(
                    &scan_snapshot,
                    0.0,
                    nom_v,
                    nom_w,
                    w,
                    STOP_CLEARANCE_M + BRAKING_MARGIN_M,
                )
            {
                pending_nudge = Some((best_w - nom_w, (best_v < nom_v - 1e-3).then_some(best_v)));
            } else {
                veto_step_detail = Some(msg);
            }
        } else if let Some(rev_speed) = step_reverse_check
            && let Err((_, msg)) = check_reverse_clearance_for(
                &scan_snapshot,
                &self.virtual_obstacles,
                &self.rear_drop_points,
                0.0,
                -rev_speed.abs(),
                0.0,
                REVERSE_STOP_CLEARANCE_M + BRAKING_MARGIN_M,
                false,
            )
        {
            veto_step_detail = Some(msg);
        } else if let Some(sweep_deg) = step_pivot_check
            && let Err((_, msg)) =
                check_pivot_clearance_for(&scan_snapshot, &self.virtual_obstacles, sweep_deg)
        {
            veto_step_detail = Some(msg);
        }
        if let Some((cv, cw, tv, tw, min_fwd, enforce_default_veto)) = drive_arc_check {
            let cur_err = check_arc_clearance_with_floor(
                &scan_snapshot,
                &self.virtual_obstacles,
                0.0,
                cv,
                cw,
                min_fwd,
                enforce_default_veto,
            )
            .is_err();
            let target_err = check_arc_clearance_with_floor(
                &scan_snapshot,
                &self.virtual_obstacles,
                0.0,
                tv,
                tw,
                min_fwd,
                enforce_default_veto,
            )
            .is_err();
            if cur_err || target_err {
                veto_drive = true;
            }
        }
        if let Some((cv, cw, tv, tw)) = drive_reverse_check {
            let min_rear = REVERSE_STOP_CLEARANCE_M + BRAKING_MARGIN_M;
            let cur_err = check_reverse_clearance_for(
                &scan_snapshot,
                &self.virtual_obstacles,
                &self.rear_drop_points,
                0.0,
                cv,
                cw,
                min_rear,
                true,
            )
            .is_err();
            let target_err = check_reverse_clearance_for(
                &scan_snapshot,
                &self.virtual_obstacles,
                &self.rear_drop_points,
                0.0,
                tv,
                tw,
                min_rear,
                true,
            )
            .is_err();
            if cur_err || target_err {
                veto_drive = true;
            }
        }
        if let Mode::Step(st) = &mut self.mode {
            if let Some((nudge_w, speed_cap)) = pending_nudge {
                st.nudge_omega_rps = nudge_w;
                st.nudge_speed_cap_mps = speed_cap;
            }
            st.trace_events.push(json!({
                "us": now_ms * 1000,
                "kind": "lidar",
                "raw": clearance,
            }));
        }
        self.last_lidar = Some(scan_snapshot);
        self.requires_grounded_lidar = false;

        let mut out = SupervisorOutputs::default();
        if let Some(detail) = veto_step_detail {
            self.begin_step_settle_with_detail(
                now_ms,
                StopReason::ObstacleVeto,
                Some(detail),
                &mut out,
            );
        } else if veto_drive {
            self.halt_drive(StopReason::ObstacleVeto, &mut out);
        }
        out
    }

    fn active_low_battery_triggered(&self, now_ms: u64) -> bool {
        let Some(tel) = self.last_telemetry.as_ref() else {
            return false;
        };
        if tel.v_volts < MIN_ACTIVE_BATTERY_V {
            return true;
        }
        tel.v_volts < MIN_BATTERY_V
            && self
                .low_battery_since_ms
                .is_some_and(|since| now_ms.saturating_sub(since) >= LOW_BATTERY_SAG_HOLD_MS)
    }

    pub fn observe_telemetry(&mut self, tel: TelemetryInput) -> SupervisorOutputs {
        let now_ms = tel.mono_ms;
        let tel_gap = self
            .last_telemetry
            .as_ref()
            .is_some_and(|prev| now_ms.saturating_sub(prev.mono_ms) > MAX_TELEMETRY_AGE_MS);
        let moving = !matches!(self.mode, Mode::Idle);
        // Never silently clear an active low-battery sag timer across telemetry gaps while moving.
        if tel.v_volts >= MIN_BATTERY_V || (!moving && tel_gap) {
            self.low_battery_since_ms = None;
        }
        if tel.v_volts < MIN_BATTERY_V {
            self.low_battery_since_ms.get_or_insert(now_ms);
        }
        let telemetry_meta = parse_telemetry_meta(tel.raw_line.as_deref());
        // Compute exact boxcar-averaged gz across all fresh ~55 Hz DMP samples when `gn`/`gzs`
        // are available (`fw >= 4`), falling back cleanly to instantaneous `gz_raw`.
        let boxcar_gz = match (
            telemetry_meta.gyro_samples,
            telemetry_meta.gz_sum,
            self.last_telemetry_meta.gyro_samples,
            self.last_telemetry_meta.gz_sum,
        ) {
            (Some(gn), Some(gzs), Some(prev_gn), Some(prev_gzs)) if gn > prev_gn => {
                Some((gzs - prev_gzs) as f64 / (gn - prev_gn) as f64)
            }
            _ => None,
        };
        if matches!(self.mode, Mode::Idle) && tel.l_mps == 0.0 && tel.r_mps == 0.0 {
            let gz = boxcar_gz.unwrap_or(tel.gz_raw as f64);
            if !self.idle_gz_initialized {
                self.idle_gz_ema = gz;
                self.idle_gz_initialized = true;
            } else {
                self.idle_gz_ema = 0.92 * self.idle_gz_ema + 0.08 * gz;
            }
        }
        let gz_bias_now = if self.idle_gz_initialized {
            self.idle_gz_ema
        } else {
            tel.gz_raw as f64
        };
        let gz_for_rate = boxcar_gz.unwrap_or(tel.gz_raw as f64);
        self.last_yaw_rate_rps = ((gz_for_rate - gz_bias_now) / GYRO_Z_LSB_PER_CW_DPS).to_radians();
        let stall = telemetry_meta.motor.filter(|current| {
            // A reset clears the previous packet, so the first report establishes
            // a baseline even if this daemon attached partway through a boot.
            (current.stall_mask != 0 && self.motor_stall.is_none())
                || self
                    .last_telemetry_meta
                    .motor
                    .is_some_and(|previous| current.stalls_total != previous.stalls_total)
        });
        self.last_telemetry_meta = telemetry_meta;
        self.last_telemetry = Some(tel.clone());
        self.reinit_samples_required = self.reinit_samples_required.saturating_sub(1);

        enum TelAction {
            None,
            HaltDrive(StopReason),
            BeginSettle(StopReason),
            FinishStep(bool),
        }

        let active_low_batt = self.active_low_battery_triggered(now_ms);
        let mut action = TelAction::None;
        match &mut self.mode {
            Mode::Idle => {}
            Mode::Drive(_) => {
                if tel_gap {
                    action = TelAction::HaltDrive(StopReason::StaleTelemetry);
                } else if active_low_batt {
                    action = TelAction::HaltDrive(StopReason::LowBattery);
                }
            }
            Mode::Step(st) => {
                // Record exact arriving telemetry frame into Motion Lab trace.
                let kind = match st.phase {
                    StepPhase::Driving => "rx",
                    StepPhase::Settling { .. } => "post_rx",
                };
                let raw_line = tel.raw_line.clone().unwrap_or_else(|| {
                    format!(
                        "{{\"T\":1001,\"L\":{:.3},\"R\":{:.3},\"odl\":{:.0},\"odr\":{:.0},\"gz\":{},\"v\":{}}}\r\n",
                        tel.l_mps,
                        tel.r_mps,
                        tel.odl_cm,
                        tel.odr_cm,
                        tel.gz_raw,
                        (tel.v_volts * 100.0).round() as i64
                    )
                });
                st.trace_events.push(json!({
                    "us": now_ms * 1000,
                    "kind": kind,
                    "raw": raw_line,
                }));

                // Integrate calibrated gyro Z using ESP32 `ms` + exact 55 Hz `gn`/`gzs` boxcar
                // averaging when available (`fw >= 4`), falling back to arrival-time trapezoid.
                let prev_yaw_deg = st.integrated_yaw_deg;
                let dt_s = match (telemetry_meta.esp32_ms, st.last_esp32_ms) {
                    (Some(cur), Some(prev)) if cur > prev && cur - prev < 250 => {
                        Some((cur - prev) as f64 / 1000.0)
                    }
                    _ => st.last_tel_ms.and_then(|prev_ms| {
                        let dt = now_ms.saturating_sub(prev_ms) as f64 / 1000.0;
                        (dt > 0.0 && dt < 0.25).then_some(dt)
                    }),
                };
                if let Some(dt_s) = dt_s {
                    match (
                        telemetry_meta.gyro_samples,
                        telemetry_meta.gz_sum,
                        st.last_gyro_samples,
                        st.last_gz_sum,
                    ) {
                        (Some(gn), Some(gzs), Some(prev_gn), Some(prev_gzs)) if gn > prev_gn => {
                            let mean_gz = (gzs - prev_gzs) as f64 / (gn - prev_gn) as f64;
                            let rate_dps = (mean_gz - st.gz_bias) / GYRO_Z_LSB_PER_CW_DPS;
                            st.integrated_yaw_deg += rate_dps * dt_s;
                            st.last_yaw_rate_dps = rate_dps;
                        }
                        _ if st.last_gz_raw.is_some() => {
                            let prev_gz = st.last_gz_raw.unwrap();
                            let r0 = (prev_gz as f64 - st.gz_bias) / GYRO_Z_LSB_PER_CW_DPS;
                            let r1 = (tel.gz_raw as f64 - st.gz_bias) / GYRO_Z_LSB_PER_CW_DPS;
                            st.integrated_yaw_deg += 0.5 * (r0 + r1) * dt_s;
                            st.last_yaw_rate_dps = r1;
                        }
                        _ => {}
                    }
                }
                st.last_tel_ms = Some(now_ms);
                st.last_esp32_ms = telemetry_meta.esp32_ms;
                st.last_gyro_samples = telemetry_meta.gyro_samples;
                st.last_gz_sum = telemetry_meta.gz_sum;
                st.last_gz_raw = Some(tel.gz_raw);

                let (pos_l, pos_r) = tel.wheel_pos_cm();
                let dl = pos_l - st.start_pos_cm.0;
                let dr = pos_r - st.start_pos_cm.1;
                let step_ds_m =
                    0.5 * ((pos_l - st.prev_pos_cm.0) + (pos_r - st.prev_pos_cm.1)) / 100.0;
                st.prev_pos_cm = (pos_l, pos_r);
                let mid_rad = (0.5 * (prev_yaw_deg + st.integrated_yaw_deg)).to_radians();
                st.local_x_m += step_ds_m * mid_rad.cos();
                st.local_y_m += step_ds_m * mid_rad.sin();

                match &mut st.phase {
                    StepPhase::Driving => {
                        if tel_gap {
                            action = TelAction::BeginSettle(StopReason::StaleTelemetry);
                        } else if active_low_batt {
                            action = TelAction::BeginSettle(StopReason::LowBattery);
                        } else {
                            match &st.mv {
                                StepMove::Forward { .. } => {
                                    st.progress_cm = 0.5 * (dl + dr);
                                    let active_speed_mps = (0.5 * (tel.l_mps + tel.r_mps)).max(0.0);
                                    let lead_cm = (FORWARD_STOP_LEAD_BASE_CM
                                        + FORWARD_COAST_TIME_S * active_speed_mps * 100.0)
                                        .clamp(FORWARD_STOP_LEAD_MIN_CM, FORWARD_STOP_LEAD_MAX_CM);
                                    let stop_cm = (st.mv.target_arc_cm() - lead_cm).max(0.8);
                                    if st.progress_cm >= stop_cm {
                                        action = TelAction::BeginSettle(StopReason::TargetReached);
                                    }
                                }
                                StepMove::Reverse { .. } => {
                                    st.progress_cm = -0.5 * (dl + dr);
                                    let active_speed_mps =
                                        (-0.5 * (tel.l_mps + tel.r_mps)).max(0.0);
                                    let lead_cm = (FORWARD_STOP_LEAD_BASE_CM
                                        + FORWARD_COAST_TIME_S * active_speed_mps * 100.0)
                                        .clamp(FORWARD_STOP_LEAD_MIN_CM, FORWARD_STOP_LEAD_MAX_CM);
                                    let stop_cm = (st.mv.target_arc_cm() - lead_cm).max(0.8);
                                    if st.progress_cm >= stop_cm {
                                        action = TelAction::BeginSettle(StopReason::TargetReached);
                                    }
                                }
                                StepMove::Pivot { angle_deg } => {
                                    let angle_deg = *angle_deg;
                                    let sign = if angle_deg >= 0.0 { 1.0 } else { -1.0 };
                                    st.progress_cm = 0.5 * (sign * dl - sign * dr);
                                    let turned_deg = sign * st.integrated_yaw_deg;
                                    let active_rate = (sign * st.last_yaw_rate_dps).max(0.0);
                                    let lead_deg = (PIVOT_STOP_LEAD_BASE_DEG
                                        + PIVOT_COAST_TIME_S * active_rate)
                                        .clamp(PIVOT_STOP_LEAD_BASE_DEG, 6.0);
                                    let stop_deg = (angle_deg.abs() - lead_deg).max(1.5);
                                    if turned_deg >= stop_deg {
                                        action = TelAction::BeginSettle(StopReason::TargetReached);
                                    } else if st.progress_cm
                                        >= st.mv.target_arc_cm() * PIVOT_ENCODER_LIMIT_FACTOR
                                    {
                                        action = TelAction::BeginSettle(StopReason::EncoderLimit);
                                    }
                                }
                                StepMove::Waypoint { dx_m, dy_m } => {
                                    st.progress_cm = st.local_x_m.hypot(st.local_y_m) * 100.0;
                                    let gx = *dx_m - st.local_x_m;
                                    let gy = *dy_m - st.local_y_m;
                                    let rem_m = gx.hypot(gy);
                                    let err_deg =
                                        wrap_deg(gy.atan2(gx).to_degrees() - st.integrated_yaw_deg);
                                    if err_deg.to_radians().cos() > 0.15 {
                                        st.final_goal_approached = true;
                                    }
                                    let passed_goal = st.final_goal_approached
                                        && rem_m <= WAYPOINT_PASS_RADIUS_M
                                        && err_deg.to_radians().cos() < 0.0;
                                    if rem_m <= WAYPOINT_ARRIVE_RADIUS_M || passed_goal {
                                        action = TelAction::BeginSettle(StopReason::TargetReached);
                                    }
                                }
                                StepMove::Path { waypoints, .. } => {
                                    st.progress_cm += step_ds_m.abs() * 100.0;
                                    advance_blended_path_index(
                                        waypoints,
                                        st.local_x_m,
                                        st.local_y_m,
                                        st.nudge_ticks > 0,
                                        &mut st.path_idx,
                                    );
                                    if st.path_idx + 1 >= waypoints.len()
                                        && let Some(&(fx, fy)) = waypoints.last()
                                    {
                                        let gx = fx - st.local_x_m;
                                        let gy = fy - st.local_y_m;
                                        let rem_m = gx.hypot(gy);
                                        let err_deg = wrap_deg(
                                            gy.atan2(gx).to_degrees() - st.integrated_yaw_deg,
                                        );
                                        if err_deg.to_radians().cos() > 0.15 {
                                            st.final_goal_approached = true;
                                        }
                                        let passed_goal = st.final_goal_approached
                                            && rem_m <= WAYPOINT_PASS_RADIUS_M
                                            && err_deg.to_radians().cos() < 0.0;
                                        if rem_m <= WAYPOINT_ARRIVE_RADIUS_M || passed_goal {
                                            action =
                                                TelAction::BeginSettle(StopReason::TargetReached);
                                        }
                                    }
                                }
                            }
                        }
                    }
                    StepPhase::Settling {
                        quiet_run,
                        quiet_ref_pos,
                        ..
                    } => {
                        let key = tel.rest_pos_key();
                        if tel.l_mps == 0.0 && tel.r_mps == 0.0 {
                            if *quiet_ref_pos == Some(key) {
                                *quiet_run += 1;
                            } else {
                                *quiet_ref_pos = Some(key);
                                *quiet_run = 1;
                            }
                        } else {
                            *quiet_ref_pos = None;
                            *quiet_run = 0;
                        }
                        if *quiet_run >= SETTLE_QUIET_SAMPLES {
                            action = TelAction::FinishStep(true);
                        }
                    }
                }
            }
        }

        let mut out = SupervisorOutputs::default();
        // Keep the triggering packet and its pose integration in the trace.
        // A late counter edge also invalidates a provisional success during settling.
        if let Some(progress) = stall {
            self.motor_stall = Some(progress);
            self.last_stop_reason = Some(StopReason::MotorStall);
            if matches!(self.mode, Mode::Step(_)) {
                self.begin_step_settle_with_detail(
                    now_ms,
                    StopReason::MotorStall,
                    Some(progress.detail()),
                    &mut out,
                );
            } else {
                out = self.stop(now_ms, StopReason::MotorStall);
            }
            return out;
        }

        // Run continuous motion effectiveness monitoring alongside active driving.
        let active_cmd_ms = match &self.mode {
            Mode::Step(st) if matches!(st.phase, StepPhase::Driving) => st.last_cmd_ms,
            Mode::Drive(drv) => drv.last_cmd_ms,
            _ => None,
        };
        if let Some(cmd_ms) = active_cmd_ms
            && (self.cmd_left_mps != 0.0 || self.cmd_right_mps != 0.0)
        {
            let gyro_dps = match &self.mode {
                Mode::Step(st) => Some(st.last_yaw_rate_dps),
                _ => Some(self.last_yaw_rate_rps.to_degrees()),
            };
            let eff_update = self.effectiveness.observe(EffectivenessSample {
                at_ms: now_ms,
                sample_ms: telemetry_meta.esp32_ms.unwrap_or(now_ms),
                command_ms: cmd_ms,
                command_mps: [self.cmd_left_mps, self.cmd_right_mps],
                ticks: tel.el_ticks.zip(tel.er_ticks).map(|(l, r)| [l, r]),
                gyro_dps,
                pwm: telemetry_meta.pwm,
                fix: self.last_lidar_fix,
            });
            if let Some(mut ev) = eff_update.emitted_event {
                if let Some((ref surface, vib_rms_mg, rough_active)) = self.surface_context {
                    ev.annotate_surface(surface, vib_rms_mg, rough_active);
                    self.effectiveness.annotate_event_surface(
                        ev.id,
                        surface,
                        vib_rms_mg,
                        rough_active,
                    );
                }
                if let Mode::Step(st) = &mut self.mode {
                    st.trace_events.push(json!({
                        "us": now_ms * 1000,
                        "kind": "effectiveness",
                        "raw": &ev,
                    }));
                }
                if self.recent_effectiveness_events.len() >= 20 {
                    self.recent_effectiveness_events.pop_front();
                }
                self.recent_effectiveness_events.push_back(ev.clone());
                *self
                    .effectiveness_counts
                    .entry((ev.kind, ev.action))
                    .or_default() += 1;
                out.effectiveness_events.push(ev.clone());
                if eff_update.trigger_protective_stop {
                    let detail = ev.detail.clone();
                    self.motion_fault = Some(ev);
                    self.last_stop_reason = Some(StopReason::MotionFault);
                    if matches!(self.mode, Mode::Step(_)) {
                        self.begin_step_settle_with_detail(
                            now_ms,
                            StopReason::MotionFault,
                            Some(detail),
                            &mut out,
                        );
                    } else {
                        self.halt_drive(StopReason::MotionFault, &mut out);
                    }
                    return out;
                }
            }
        }

        match action {
            TelAction::None => {}
            TelAction::HaltDrive(reason) => self.halt_drive(reason, &mut out),
            TelAction::BeginSettle(reason) => self.begin_step_settle(now_ms, reason, &mut out),
            TelAction::FinishStep(settled) => self.finish_step(now_ms, settled, &mut out),
        }
        out
    }

    /// Start one bounded step (`forward:M`, `pivot:DEG`, `waypoint:DX,DY`, or `path:...`).
    pub fn start_step(
        &mut self,
        now_ms: u64,
        mv: StepMove,
    ) -> Result<(u64, SupervisorOutputs), (u16, String)> {
        self.start_step_with_lease(now_ms, mv, None)
    }

    /// Start one bounded step, optionally arming a rolling safety lease (in ms) on `StepMove::Path`
    /// so multi-maneuver hosts can extend/splice the active queue while retaining automatic timeout
    /// stops if the host disconnects.
    pub fn start_step_with_lease(
        &mut self,
        now_ms: u64,
        mv: StepMove,
        lease_ms: Option<u64>,
    ) -> Result<(u64, SupervisorOutputs), (u16, String)> {
        if !self.enabled {
            return Err((
                403,
                "motion disabled (start moused with --enable-motion)".to_owned(),
            ));
        }
        if !matches!(self.mode, Mode::Idle) {
            return Err((409, "motion already active".to_owned()));
        }
        self.check_motor_stall()?;
        self.check_motion_fault()?;
        if self.reinit_samples_required > 0 {
            return Err((
                503,
                "ESP32 reinitializing after reset; waiting for fresh telemetry".to_owned(),
            ));
        }
        let tel = self
            .last_telemetry
            .as_ref()
            .ok_or_else(|| (503, "ESP32 telemetry not yet received".to_owned()))?;
        if now_ms.saturating_sub(tel.mono_ms) > MAX_TELEMETRY_AGE_MS {
            return Err((503, "ESP32 telemetry is stale".to_owned()));
        }
        let active_unexpired_drive =
            matches!(&self.mode, Mode::Drive(drv) if now_ms < drv.lease_expires_ms);
        if active_unexpired_drive {
            if self.active_low_battery_triggered(now_ms) {
                let msg = if tel.v_volts < MIN_ACTIVE_BATTERY_V {
                    format!(
                        "battery {:.2} V below {MIN_ACTIVE_BATTERY_V:.2} V active sag floor",
                        tel.v_volts
                    )
                } else {
                    format!(
                        "battery {:.2} V sustained below {MIN_BATTERY_V:.2} V floor",
                        tel.v_volts
                    )
                };
                return Err((503, msg));
            }
        } else if tel.v_volts < MIN_BATTERY_V {
            return Err((
                503,
                format!(
                    "battery {:.2} V below {MIN_BATTERY_V:.2} V floor",
                    tel.v_volts
                ),
            ));
        }
        if lease_ms.is_some() && !matches!(mv, StepMove::Path { .. }) {
            return Err((
                400,
                "rolling lease_ms is only supported for Path steps".to_owned(),
            ));
        }
        if tel.l_mps != 0.0 || tel.r_mps != 0.0 {
            return Err((409, "rover is not stationary".to_owned()));
        }

        let signed_init_bearing_deg = match &mv {
            StepMove::Waypoint { dx_m, dy_m } => dy_m.atan2(*dx_m).to_degrees(),
            StepMove::Path { waypoints, .. } => waypoints
                .first()
                .map_or(0.0, |&(dx_m, dy_m)| dy_m.atan2(dx_m).to_degrees()),
            _ => 0.0,
        };
        let init_bearing_deg = signed_init_bearing_deg.abs();
        let is_curved = matches!(mv, StepMove::Waypoint { .. } | StepMove::Path { .. });
        let is_pivot = matches!(mv, StepMove::Pivot { .. });
        let mut waypoint_aligning = init_bearing_deg > WAYPOINT_PIVOT_ENTER_DEG;
        let mut align_exit_deg = WAYPOINT_PIVOT_EXIT_DEG;
        let mut init_nudge_omega = 0.0;
        let mut init_speed_cap: Option<f64> = None;
        let needs_lidar = self.requires_grounded_lidar
            || mv.requires_forward_clearance()
            || mv.requires_rear_clearance()
            || is_curved;
        let pre_scan_hex = match &self.last_lidar {
            Some(scan) => {
                if needs_lidar {
                    let age_ms = now_ms.saturating_sub(scan.mono_ms);
                    if age_ms > MAX_LIDAR_AGE_MS {
                        self.last_stop_reason = Some(StopReason::StaleLidar);
                        return Err((503, "LiDAR scan is stale".to_owned()));
                    }
                    if mv.requires_rear_clearance() {
                        let age_s = age_ms as f64 / 1000.0;
                        if let Err((reason, msg)) = check_reverse_clearance_for(
                            scan,
                            &self.virtual_obstacles,
                            &self.rear_drop_points,
                            age_s,
                            -mv.forward_cruise_mps().abs(),
                            0.0,
                            MIN_REVERSE_CLEARANCE_M,
                            false,
                        ) {
                            self.last_stop_reason = Some(reason);
                            return Err((409, msg));
                        }
                    } else if !is_pivot && !scan.clearance.forward_coverage_ok {
                        self.last_stop_reason = Some(StopReason::ObstacleVeto);
                        return Err((409, "forward LiDAR coverage incomplete".to_owned()));
                    }
                    if mv.requires_forward_clearance() {
                        let age_s = age_ms as f64 / 1000.0;
                        let (init_v, init_omega) = mv
                            .initial_arc_command()
                            .unwrap_or((STEP_LINEAR_CRUISE_MPS, 0.0));
                        if let Err((reason, msg)) = self.check_arc_clearance(
                            scan,
                            age_s,
                            init_v,
                            init_omega,
                            MIN_FORWARD_CLEARANCE_M,
                        ) {
                            if is_curved
                                && let Some((cand_v, cand_omega, _margin)) = self
                                    .find_best_arc_nudge(
                                        scan,
                                        age_s,
                                        init_v,
                                        init_omega,
                                        init_omega,
                                        MIN_FORWARD_CLEARANCE_M,
                                    )
                            {
                                init_nudge_omega = cand_omega - init_omega;
                                init_speed_cap = (cand_v < init_v - 1e-3).then_some(cand_v);
                            } else if is_curved
                                && scan.clearance.forward_coverage_ok
                                && init_bearing_deg >= OBSTACLE_ALIGN_ENTER_DEG
                            {
                                // A confirmed geometric obstruction right ahead blocks rolling out
                                // immediately; pivot in place toward the planned off-axis departure
                                // bearing first, then re-verify full Reflex clearance before rolling.
                                waypoint_aligning = true;
                                align_exit_deg = OBSTACLE_ALIGN_EXIT_DEG;
                            } else {
                                self.last_stop_reason = Some(reason);
                                return Err((409, msg));
                            }
                        }
                    }
                    if waypoint_aligning {
                        let sweep_deg =
                            alignment_pivot_sweep_deg(signed_init_bearing_deg, align_exit_deg);
                        if let Err((reason, msg)) =
                            check_pivot_clearance_for(scan, &self.virtual_obstacles, sweep_deg)
                        {
                            self.last_stop_reason = Some(reason);
                            return Err((409, msg));
                        }
                    }
                }
                if let StepMove::Pivot { angle_deg } = mv
                    && let Err((reason, msg)) =
                        check_virtual_pivot_clearance(&self.virtual_obstacles, angle_deg)
                {
                    self.last_stop_reason = Some(reason);
                    return Err((409, msg));
                }
                Some(hex_encode(&scan.raw))
            }
            None if needs_lidar => {
                self.last_stop_reason = Some(StopReason::StaleLidar);
                return Err((
                    503,
                    if self.requires_grounded_lidar {
                        "no grounded LiDAR scan received since lift".to_owned()
                    } else {
                        "LiDAR scan not yet received".to_owned()
                    },
                ));
            }
            None => {
                if let StepMove::Pivot { angle_deg } = mv
                    && let Err((reason, msg)) =
                        check_virtual_pivot_clearance(&self.virtual_obstacles, angle_deg)
                {
                    self.last_stop_reason = Some(reason);
                    return Err((409, msg));
                }
                None
            }
        };

        let step_id = self.next_step_id;
        self.next_step_id += 1;

        let mut trace_events = Vec::with_capacity(128);
        let init_raw = tel.raw_line.clone().unwrap_or_else(|| {
            format!(
                "{{\"T\":1001,\"L\":{:.3},\"R\":{:.3},\"odl\":{:.0},\"odr\":{:.0},\"gz\":{},\"v\":{}}}\r\n",
                tel.l_mps,
                tel.r_mps,
                tel.odl_cm,
                tel.odr_cm,
                tel.gz_raw,
                (tel.v_volts * 100.0).round() as i64
            )
        });
        trace_events.push(json!({
            "us": tel.mono_ms * 1000,
            "kind": "rx",
            "raw": init_raw,
        }));
        let gz_bias = if self.idle_gz_initialized {
            self.idle_gz_ema
        } else {
            tel.gz_raw as f64
        };
        let start_pos = tel.wheel_pos_cm();
        let init_imu = parse_telemetry_meta(tel.raw_line.as_deref());
        let start_world_pose = if matches!(mv, StepMove::Waypoint { .. } | StepMove::Path { .. }) {
            self.last_world_pose.filter(|p| p.map_revision > 0)
        } else {
            None
        };
        let last_slam_revision = start_world_pose.map_or(0, |p| p.map_revision);
        let duration_cap_ms = mv.duration_cap_ms();
        let queue_lease_expires_ms = if matches!(mv, StepMove::Path { .. }) {
            lease_ms.map(|ms| now_ms.saturating_add(ms.clamp(MIN_PATH_LEASE_MS, MAX_PATH_LEASE_MS)))
        } else {
            None
        };
        let init_linear_mps = if waypoint_aligning {
            0.0
        } else {
            STEP_LINEAR_LAUNCH_MPS.min(mv.forward_cruise_mps())
        };
        let active = ActiveStep {
            step_id,
            mv,
            started_ms: now_ms,
            duration_cap_ms,
            queue_lease_expires_ms,
            path_splices: 0,
            last_cmd_ms: None,
            start_pos_cm: start_pos,
            prev_pos_cm: start_pos,
            last_tel_ms: Some(tel.mono_ms),
            last_esp32_ms: init_imu.esp32_ms,
            last_gyro_samples: init_imu.gyro_samples,
            last_gz_sum: init_imu.gz_sum,
            last_gz_raw: Some(tel.gz_raw),
            gz_bias,
            integrated_yaw_deg: 0.0,
            last_yaw_rate_dps: 0.0,
            local_x_m: 0.0,
            local_y_m: 0.0,
            start_world_pose,
            last_slam_revision,
            slam_corrections: 0,
            progress_cm: 0.0,
            cur_linear_mps: init_linear_mps,
            cur_pivot_mps: STEP_PIVOT_LAUNCH_MPS,
            cur_trim_mps: 0.0,
            cur_omega_rps: init_nudge_omega,
            nudge_omega_rps: init_nudge_omega,
            nudge_speed_cap_mps: init_speed_cap,
            nudge_ticks: usize::from(init_nudge_omega.abs() >= 0.03),
            last_nudge_trace_ms: None,
            yaw_ctrl: YawRateController::default(),
            waypoint_aligning,
            align_exit_deg,
            final_goal_approached: false,
            path_idx: 0,
            drive_writes: 0,
            esp32_fw: init_imu.esp32_fw,
            stop_request_us: None,
            pre_scan_hex,
            veto_detail: None,
            trace_events,
            phase: StepPhase::Driving,
        };
        let move_spec = active.mv.spec_string();
        self.mode = Mode::Step(Box::new(active));
        self.effectiveness.begin_maneuver(Some(step_id), move_spec);
        let out = self.tick(now_ms);
        Ok((step_id, out))
    }

    /// Append to, splice, or renew the lease of an actively driving `StepMove::Path` without
    /// decelerating to rest. All safety guards (existing lease/duration expiry, fresh telemetry/LiDAR,
    /// battery, forward coverage, splice nominal + pivot clearance, queue horizon caps, optional
    /// `expected_step_id` precondition, and independent rolling lease) remain enforced.
    ///
    /// Always returns any emitted `SupervisorOutputs` alongside the result so callers deliver
    /// immediate zero-stops if an already-expired step is caught during a late mutation.
    pub fn modify_active_path(
        &mut self,
        now_ms: u64,
        mode: PathQueueMode,
        frame: PathWaypointFrame,
        raw_waypoints: &[(f64, f64)],
        lease_ms: Option<u64>,
        expected_step_id: Option<u64>,
    ) -> (Result<PathQueueUpdate, (u16, String)>, SupervisorOutputs) {
        self.apply_path_edit(
            now_ms,
            PathQueueEdit {
                mode,
                frame,
                raw_waypoints,
                final_heading_deg: None,
                lease_ms,
                expected_step_id,
            },
        )
    }

    pub(crate) fn apply_path_edit(
        &mut self,
        now_ms: u64,
        edit: PathQueueEdit<'_>,
    ) -> (Result<PathQueueUpdate, (u16, String)>, SupervisorOutputs) {
        let PathQueueEdit {
            mode,
            frame,
            raw_waypoints,
            final_heading_deg,
            lease_ms,
            expected_step_id,
        } = edit;
        let mut out = SupervisorOutputs::default();
        if !self.enabled {
            return (
                Err((
                    403,
                    "motion disabled (start moused with --enable-motion)".to_owned(),
                )),
                out,
            );
        }
        if let Err(err) = self.check_motor_stall() {
            return (Err(err), out);
        }
        if let Err(err) = self.check_motion_fault() {
            return (Err(err), out);
        }
        if matches!(mode, PathQueueMode::Replace) {
            return (
                Err((
                    400,
                    "modify_active_path requires append, splice, or renew mode".to_owned(),
                )),
                out,
            );
        }

        // Atomically enforce existing lease and duration deadlines BEFORE accepting any mutation so
        // a delayed append/splice/renew can never revive an expired step.
        let expired_stop = match &self.mode {
            Mode::Step(st) if matches!(st.phase, StepPhase::Driving) => {
                if st.queue_lease_expires_ms.is_some_and(|exp| now_ms >= exp) {
                    Some((
                        StopReason::LeaseExpired,
                        Some("path queue lease expired".to_owned()),
                        "active path queue lease already expired; rover stopped",
                    ))
                } else if now_ms.saturating_sub(st.started_ms) >= st.duration_cap_ms {
                    Some((
                        StopReason::DurationLimit,
                        None,
                        "active path duration limit already reached; rover stopped",
                    ))
                } else {
                    None
                }
            }
            _ => None,
        };
        if let Some((reason, detail, err_msg)) = expired_stop {
            self.begin_step_settle_with_detail(now_ms, reason, detail, &mut out);
            return (Err((409, err_msg.to_owned())), out);
        }

        if self.reinit_samples_required > 0 {
            return (
                Err((
                    503,
                    "ESP32 reinitializing after reset; waiting for fresh telemetry".to_owned(),
                )),
                out,
            );
        }
        let Some(tel) = self.last_telemetry.as_ref() else {
            return (
                Err((503, "ESP32 telemetry not yet received".to_owned())),
                out,
            );
        };
        if now_ms.saturating_sub(tel.mono_ms) > MAX_TELEMETRY_AGE_MS {
            return (Err((503, "ESP32 telemetry is stale".to_owned())), out);
        }
        let active_unexpired_renew = matches!(mode, PathQueueMode::Renew)
            && matches!(
                &self.mode,
                Mode::Step(st)
                    if matches!(st.phase, StepPhase::Driving)
                        && st.queue_lease_expires_ms.is_none_or(|exp| now_ms < exp)
            );
        if active_unexpired_renew {
            if self.active_low_battery_triggered(now_ms) {
                let msg = if tel.v_volts < MIN_ACTIVE_BATTERY_V {
                    format!(
                        "battery {:.2} V below {MIN_ACTIVE_BATTERY_V:.2} V active sag floor",
                        tel.v_volts
                    )
                } else {
                    format!(
                        "battery {:.2} V sustained below {MIN_BATTERY_V:.2} V floor",
                        tel.v_volts
                    )
                };
                return (Err((503, msg)), out);
            }
        } else if tel.v_volts < MIN_BATTERY_V {
            return (
                Err((
                    503,
                    format!(
                        "battery {:.2} V below {MIN_BATTERY_V:.2} V floor",
                        tel.v_volts
                    ),
                )),
                out,
            );
        }
        let Some(scan) = self.last_lidar.as_ref() else {
            return (Err((503, "LiDAR scan not yet received".to_owned())), out);
        };
        let scan_age_ms = now_ms.saturating_sub(scan.mono_ms);
        if scan_age_ms > MAX_LIDAR_AGE_MS {
            return (Err((503, "LiDAR scan is stale".to_owned())), out);
        }
        if !scan.clearance.forward_coverage_ok {
            return (
                Err((409, "forward LiDAR coverage incomplete".to_owned())),
                out,
            );
        }
        let scan_age_s = scan_age_ms as f64 / 1000.0;

        let lease_eff = lease_ms
            .unwrap_or(DEFAULT_PATH_LEASE_MS)
            .clamp(MIN_PATH_LEASE_MS, MAX_PATH_LEASE_MS);

        // Snapshot active path state for validation before mutating.
        let (
            step_id,
            existing_wps,
            cur_idx,
            local_x,
            local_y,
            yaw_deg,
            start_world_pose,
            started_ms,
            cur_splices,
            cur_linear_mps,
            cur_nudge_ticks,
            cur_waypoint_aligning,
            cur_align_exit_deg,
        ) = match &self.mode {
            Mode::Step(st) if matches!(st.phase, StepPhase::Driving) => match &st.mv {
                StepMove::Path { waypoints, .. } => (
                    st.step_id,
                    waypoints.clone(),
                    st.path_idx,
                    st.local_x_m,
                    st.local_y_m,
                    st.integrated_yaw_deg,
                    st.start_world_pose,
                    st.started_ms,
                    st.path_splices,
                    st.cur_linear_mps,
                    st.nudge_ticks,
                    st.waypoint_aligning,
                    st.align_exit_deg,
                ),
                _ => {
                    return (
                        Err((
                            409,
                            "active step is not a curved path; cannot append/splice/renew"
                                .to_owned(),
                        )),
                        out,
                    );
                }
            },
            _ => {
                return (
                    Err((
                        409,
                        "no actively driving path to modify (start a path first)".to_owned(),
                    )),
                    out,
                );
            }
        };

        if let Some(expected) = expected_step_id
            && step_id != expected
        {
            return (
                Err((
                    409,
                    format!("active path step is #{step_id}, expected #{expected}"),
                )),
                out,
            );
        }

        if matches!(mode, PathQueueMode::Renew) {
            if final_heading_deg.is_some() {
                return (
                    Err((400, "renew mode cannot change final_heading_deg".to_owned())),
                    out,
                );
            }
            if !raw_waypoints.is_empty() {
                return (
                    Err((
                        400,
                        "renew mode does not accept waypoints (use append or splice)".to_owned(),
                    )),
                    out,
                );
            }
            let new_exp = now_ms.saturating_add(lease_eff);
            let mut move_spec = String::new();
            if let Mode::Step(st) = &mut self.mode {
                st.queue_lease_expires_ms = Some(new_exp);
                let (rem_wps, rem_m) = if let StepMove::Path { waypoints, .. } = &st.mv {
                    (
                        waypoints.len().saturating_sub(st.path_idx),
                        path_remaining_distance_m(
                            waypoints,
                            st.path_idx,
                            st.local_x_m,
                            st.local_y_m,
                        ),
                    )
                } else {
                    (0, 0.0)
                };
                move_spec = st.mv.spec_string();
                st.trace_events.push(json!({
                    "us": now_ms * 1000,
                    "kind": "path_renew",
                    "raw": format!("lease_ms={lease_eff} rem_wp={rem_wps} rem_m={rem_m:.2}"),
                }));
            }
            let tick_out = self.tick(now_ms);
            let update =
                self.build_path_queue_update(now_ms, step_id, mode, move_spec, cur_splices);
            return (Ok(update), tick_out);
        }

        if raw_waypoints.is_empty() {
            return (
                Err((400, "path mutation requires at least 1 waypoint".to_owned())),
                out,
            );
        }
        for &(a, b) in raw_waypoints {
            if !a.is_finite() || !b.is_finite() {
                return (
                    Err((400, "path waypoint coordinates must be finite".to_owned())),
                    out,
                );
            }
        }

        // Project submitted waypoints into the active step's anchor frame.
        let mut projected: Vec<(f64, f64)> = Vec::with_capacity(raw_waypoints.len());
        match frame {
            PathWaypointFrame::Rover => {
                let (s, c) = yaw_deg.to_radians().sin_cos();
                for &(dx_fwd, dy_right) in raw_waypoints {
                    projected.push((
                        local_x + dx_fwd * c - dy_right * s,
                        local_y + dx_fwd * s + dy_right * c,
                    ));
                }
            }
            PathWaypointFrame::Tail => {
                let tail = *existing_wps.last().unwrap_or(&(local_x, local_y));
                let prev = if existing_wps.len() >= 2 {
                    existing_wps[existing_wps.len() - 2]
                } else {
                    // Single-segment paths start at the anchor origin (0, 0); using the origin
                    // keeps the exit tangent invariant to mid-segment SLAM tracking corrections.
                    (0.0, 0.0)
                };
                let (tdx, tdy) = (tail.0 - prev.0, tail.1 - prev.1);
                let tail_yaw = if tdx.hypot(tdy) > 1e-4 {
                    tdy.atan2(tdx)
                } else {
                    yaw_deg.to_radians()
                };
                let (s, c) = tail_yaw.sin_cos();
                for &(dx_fwd, dy_right) in raw_waypoints {
                    projected.push((
                        tail.0 + dx_fwd * c - dy_right * s,
                        tail.1 + dx_fwd * s + dy_right * c,
                    ));
                }
            }
            PathWaypointFrame::World => {
                let Some(start) = start_world_pose else {
                    return (
                        Err((
                            409,
                            "world-frame path append/splice requires an active SLAM world pose"
                                .to_owned(),
                        )),
                        out,
                    );
                };
                let (sin_s, cos_s) = start.heading_deg.to_radians().sin_cos();
                for &(wx_abs, wy_abs) in raw_waypoints {
                    let wx = wx_abs - start.x_m;
                    let wy = wy_abs - start.y_m;
                    projected.push((wx * sin_s + wy * cos_s, wx * cos_s - wy * sin_s));
                }
            }
            PathWaypointFrame::Anchor => {
                projected.extend_from_slice(raw_waypoints);
            }
        }

        // Build candidate updated polyline and deduplicate coincident points (< 3 cm).
        let (mut next_wps, next_idx, seed_pt) = match mode {
            PathQueueMode::Append => {
                let trim = cur_idx.saturating_sub(1);
                let kept = existing_wps[trim..].to_vec();
                let seed = *kept.last().unwrap_or(&(local_x, local_y));
                (kept, cur_idx - trim, seed)
            }
            PathQueueMode::Splice => (vec![(local_x, local_y)], 1usize, (local_x, local_y)),
            PathQueueMode::Replace | PathQueueMode::Renew => unreachable!(),
        };

        let mut prev_pt = seed_pt;
        let mut added = 0usize;
        for pt in projected {
            let seg = (pt.0 - prev_pt.0).hypot(pt.1 - prev_pt.1);
            if seg < 0.03 {
                continue;
            }
            if seg > MAX_PATH_RADIUS_M {
                return (
                    Err((
                        400,
                        format!(
                            "path segment length {seg:.2} m exceeds {MAX_PATH_RADIUS_M:.2} m cap"
                        ),
                    )),
                    out,
                );
            }
            next_wps.push(pt);
            prev_pt = pt;
            added += 1;
        }
        if added == 0 {
            return (
                Err((
                    400,
                    "submitted waypoints are all within 3 cm of the anchor/tail".to_owned(),
                )),
                out,
            );
        }

        // Validate the projected, deduplicated final segment before changing the
        // route or extending its lease. A new endpoint replaces the old heading.
        if let Err(msg) = StepMove::validate_final_heading(&next_wps, final_heading_deg) {
            return (Err((400, msg)), out);
        }
        let rem_wps = next_wps.len().saturating_sub(next_idx);
        if rem_wps == 0 || rem_wps > MAX_QUEUED_WAYPOINTS {
            return (
                Err((
                    400,
                    format!(
                        "queued path requires 1..={MAX_QUEUED_WAYPOINTS} remaining waypoints (got {rem_wps})"
                    ),
                )),
                out,
            );
        }
        let rem_m = path_remaining_distance_m(&next_wps, next_idx, local_x, local_y);
        if rem_m > MAX_QUEUED_REMAINING_M {
            return (
                Err((
                    400,
                    format!(
                        "queued remaining path length {rem_m:.2} m exceeds {MAX_QUEUED_REMAINING_M:.2} m cap"
                    ),
                )),
                out,
            );
        }

        // For in-flight `splice`, reject already-arrived effective goals atomically, then evaluate
        // the candidate polyline with the exact blend advancement, adaptive lookahead, alignment
        // pivot decision, and nominal velocity used by the controller.
        let post_nom = compute_path_nominal_state(
            &next_wps,
            final_heading_deg,
            next_idx,
            local_x,
            local_y,
            yaw_deg,
            cur_nudge_ticks > 0,
        );
        if matches!(mode, PathQueueMode::Splice) {
            if post_nom.idx + 1 >= next_wps.len()
                && let Some(&(fx, fy)) = next_wps.last()
                && (fx - local_x).hypot(fy - local_y) <= WAYPOINT_ARRIVE_RADIUS_M + 1e-6
            {
                return (
                    Err((
                        400,
                        "spliced final waypoint is already within 3 cm arrival radius".to_owned(),
                    )),
                    out,
                );
            }
            let nom = &post_nom;
            let will_align = if cur_waypoint_aligning {
                nom.err_deg.abs() > cur_align_exit_deg
            } else {
                // Freshly spliced routes have not yet approached their new goal, so any rearward
                // target outside arrival radius (> 3 cm) enters alignment pivot rather than rolling
                // away from the goal.
                nom.err_deg.abs() > PATH_PIVOT_ENTER_DEG
                    && nom.look_dist_m > WAYPOINT_ARRIVE_RADIUS_M
            };
            if will_align {
                let sweep_deg = alignment_pivot_sweep_deg(nom.err_deg, cur_align_exit_deg);
                if let Err((_, msg)) =
                    check_pivot_clearance_for(scan, &self.virtual_obstacles, sweep_deg)
                {
                    return (Err((409, format!("spliced path obstructed: {msg}"))), out);
                }
            } else {
                let min_fwd = STOP_CLEARANCE_M + BRAKING_MARGIN_M;
                if let Err((_, msg)) = self.check_arc_clearance(
                    scan,
                    scan_age_s,
                    nom.nom_v_mps,
                    nom.nom_omega_rps,
                    min_fwd,
                ) {
                    return (Err((409, format!("spliced path obstructed: {msg}"))), out);
                }
                let (v_real, w_real) = realizable_arc_for_wheels(nom.nom_v_mps, nom.nom_omega_rps);
                if v_real > 1e-4
                    && let Err((_, msg)) =
                        self.check_arc_clearance(scan, scan_age_s, v_real, w_real, min_fwd)
                {
                    return (Err((409, format!("spliced path obstructed: {msg}"))), out);
                }
                if cur_linear_mps > WAYPOINT_MIN_MPS
                    && cur_linear_mps < nom.nom_v_mps - 1e-3
                    && let Err((_, msg)) = self.check_arc_clearance(
                        scan,
                        scan_age_s,
                        cur_linear_mps,
                        nom.nom_omega_rps,
                        min_fwd,
                    )
                {
                    return (Err((409, format!("spliced path obstructed: {msg}"))), out);
                }
            }
        }

        // Commit updated rolling path atomically without resetting SLAM pose, velocity, or yaw PI.
        let elapsed_ms = now_ms.saturating_sub(started_ms);
        let pivot_speed = 0.5 * (STEP_PIVOT_MIN_MPS + STEP_PIVOT_CRUISE_MPS);
        let turn_ms = ((post_nom.err_deg.abs().to_radians()
            * (EFFECTIVE_PIVOT_TRACK_WIDTH_M * 0.5)
            / pivot_speed)
            * 1000.0)
            .ceil() as u64;
        let rem_cap_ms = ((rem_m / WAYPOINT_MIN_MPS) * 1000.0).ceil() as u64 + turn_ms + 2_200;
        let new_duration_cap = elapsed_ms
            .saturating_add(rem_cap_ms)
            .min(MAX_ROLLING_PATH_DURATION_MS);
        let new_lease_exp = now_ms.saturating_add(lease_eff);
        let new_splices = cur_splices + 1;

        let mut move_spec = String::new();
        if let Mode::Step(st) = &mut self.mode {
            st.mv = StepMove::Path {
                waypoints: next_wps,
                final_heading_deg,
            };
            st.path_idx = next_idx;
            st.path_splices = new_splices;
            st.final_goal_approached = false;
            st.duration_cap_ms = new_duration_cap;
            st.queue_lease_expires_ms = Some(new_lease_exp);
            move_spec = st.mv.spec_string();
            let kind = match mode {
                PathQueueMode::Append => "path_append",
                PathQueueMode::Splice => "path_splice",
                _ => "path_update",
            };
            st.trace_events.push(json!({
                "us": now_ms * 1000,
                "kind": kind,
                "raw": format!(
                    "added={added} rem_wp={rem_wps} rem_m={rem_m:.2} lease_ms={lease_eff} splices={new_splices}"
                ),
            }));
        }

        let tick_out = self.tick(now_ms);
        let update = self.build_path_queue_update(now_ms, step_id, mode, move_spec, new_splices);
        (Ok(update), tick_out)
    }

    fn build_path_queue_update(
        &self,
        now_ms: u64,
        step_id: u64,
        mode: PathQueueMode,
        fallback_move_spec: String,
        fallback_splices: usize,
    ) -> PathQueueUpdate {
        let st = self.status(now_ms);
        PathQueueUpdate {
            step_id,
            mode,
            move_spec: st.active_move.unwrap_or(fallback_move_spec),
            waypoints_remaining: st.path_waypoints_remaining.unwrap_or(0),
            waypoints_total: st.path_waypoints_total.unwrap_or(0),
            active_segment: st.path_active_segment.unwrap_or(0),
            remaining_m: st.path_remaining_m.unwrap_or(0.0),
            splices: st.path_splices.unwrap_or(fallback_splices),
            lease_remaining_ms: st.path_lease_remaining_ms,
        }
    }

    /// Start or renew a leased continuous smooth velocity/arc drive.
    pub fn set_drive(
        &mut self,
        now_ms: u64,
        req: DriveRequest,
    ) -> Result<SupervisorOutputs, (u16, String)> {
        self.set_drive_with_soft_wall(now_ms, req, false)
    }

    /// Start or renew a leased continuous smooth velocity/arc drive, optionally enabling
    /// proportional "soft-wall" Reflex speed tapering before reaching the hard stop floor.
    ///
    /// Soft-wall mode ONLY reduces forward speed (`reflex_scale <= 1.0`) and never weakens
    /// hard clearance, tether, battery, stall, or effectiveness safety gates. At the hard
    /// stop floor, straight forward motion halts cleanly while in-place escape pivoting
    /// remains allowed.
    pub fn set_drive_with_soft_wall(
        &mut self,
        now_ms: u64,
        req: DriveRequest,
        soft_wall: bool,
    ) -> Result<SupervisorOutputs, (u16, String)> {
        if !self.enabled {
            return Err((
                403,
                "motion disabled (start moused with --enable-motion)".to_owned(),
            ));
        }
        if !req.v_mps.is_finite() || !req.omega_rps.is_finite() {
            return Err((400, "v_mps and omega_rps must be finite".to_owned()));
        }
        if matches!(self.mode, Mode::Step(_)) {
            return Err((
                409,
                "bounded step is active; call POST /stop first".to_owned(),
            ));
        }

        // Zero drive request acts as an immediate stop.
        if req.v_mps.abs() < 1e-4 && req.omega_rps.abs() < 1e-4 {
            self.last_reflex_scale = 1.0;
            return Ok(self.stop(now_ms, StopReason::OperatorStop));
        }

        if req.v_mps < 0.0 && !req.allow_reverse {
            return Err((
                400,
                "reverse driving requires explicit allow_reverse=true (rear blind sector)"
                    .to_owned(),
            ));
        }
        self.check_motor_stall()?;
        self.check_motion_fault()?;
        if self.reinit_samples_required > 0 {
            return Err((
                503,
                "ESP32 reinitializing after reset; waiting for fresh telemetry".to_owned(),
            ));
        }

        let tel = self
            .last_telemetry
            .as_ref()
            .ok_or_else(|| (503, "ESP32 telemetry not yet received".to_owned()))?;
        if now_ms.saturating_sub(tel.mono_ms) > MAX_TELEMETRY_AGE_MS {
            return Err((503, "ESP32 telemetry is stale".to_owned()));
        }
        let active_unexpired_drive =
            matches!(&self.mode, Mode::Drive(drv) if now_ms < drv.lease_expires_ms);
        if active_unexpired_drive {
            if self.active_low_battery_triggered(now_ms) {
                let msg = if tel.v_volts < MIN_ACTIVE_BATTERY_V {
                    format!(
                        "battery {:.2} V below {MIN_ACTIVE_BATTERY_V:.2} V active sag floor",
                        tel.v_volts
                    )
                } else {
                    format!(
                        "battery {:.2} V sustained below {MIN_BATTERY_V:.2} V floor",
                        tel.v_volts
                    )
                };
                return Err((503, msg));
            }
        } else if tel.v_volts < MIN_BATTERY_V {
            return Err((
                503,
                format!(
                    "battery {:.2} V below {MIN_BATTERY_V:.2} V floor",
                    tel.v_volts
                ),
            ));
        }

        let mut v_clamped = req
            .v_mps
            .clamp(-MAX_DRIVE_REVERSE_MPS, MAX_DRIVE_LINEAR_MPS);
        let omega_clamped = req
            .omega_rps
            .clamp(-MAX_DRIVE_OMEGA_RPS, MAX_DRIVE_OMEGA_RPS);
        let lease_ms = req.lease_ms.clamp(MIN_DRIVE_LEASE_MS, MAX_DRIVE_LEASE_MS);
        let mut reflex_scale = 1.0;

        if self.requires_grounded_lidar && (v_clamped.abs() > 1e-4 || omega_clamped.abs() > 1e-4) {
            self.last_reflex_scale = 0.0;
            self.last_reflex_blocker = Some("blind");
            self.last_stop_reason = Some(StopReason::StaleLidar);
            return Err((503, "no grounded LiDAR scan received since lift".to_owned()));
        }

        let mut reflex_blocker: Option<&'static str> = None;
        if v_clamped > 0.0 {
            let Some(scan) = &self.last_lidar else {
                self.last_stop_reason = Some(StopReason::StaleLidar);
                return Err((503, "LiDAR scan not yet received".to_owned()));
            };
            let age_ms = now_ms.saturating_sub(scan.mono_ms);
            if age_ms > MAX_LIDAR_AGE_MS {
                self.last_stop_reason = Some(StopReason::StaleLidar);
                return Err((503, "LiDAR scan is stale".to_owned()));
            }
            let age_s = age_ms as f64 / 1000.0;
            if soft_wall {
                if !scan.clearance.forward_coverage_ok {
                    self.last_reflex_scale = 0.0;
                    self.last_reflex_blocker = Some("blind");
                    self.last_stop_reason = Some(StopReason::ObstacleVeto);
                    return Err((409, "forward LiDAR coverage incomplete".to_owned()));
                }
                let (scale, sw_blocker) = soft_wall_scale_and_blocker_for(
                    scan,
                    &self.virtual_obstacles,
                    age_s,
                    v_clamped,
                    omega_clamped,
                );
                reflex_scale = scale;
                reflex_blocker = sw_blocker;
                let mut v_scaled = v_clamped * reflex_scale;
                let arc_res = check_arc_clearance_with_floor(
                    scan,
                    &self.virtual_obstacles,
                    age_s,
                    v_scaled,
                    omega_clamped,
                    SOFT_WALL_HARD_STOP_M,
                    false,
                );
                if v_scaled < 0.050 || arc_res.is_err() {
                    if let Err((_, ref msg)) = arc_res {
                        reflex_blocker = Some(classify_forward_veto_blocker(
                            msg,
                            scan.clearance.forward_clearance_m,
                            &self.virtual_obstacles,
                        ));
                    }
                    v_scaled = 0.0;
                    reflex_scale = 0.0;
                }
                v_clamped = v_scaled;
                if v_clamped <= 1e-4 && omega_clamped.abs() <= 1e-4 {
                    self.last_reflex_scale = 0.0;
                    self.last_reflex_blocker = reflex_blocker.or(Some("lidar"));
                    return Ok(self.stop(now_ms, StopReason::ObstacleVeto));
                }
            } else if let Err((reason, msg)) = self.check_arc_clearance(
                scan,
                age_s,
                v_clamped,
                omega_clamped,
                STOP_CLEARANCE_M + BRAKING_MARGIN_M,
            ) {
                self.last_reflex_scale = 0.0;
                self.last_reflex_blocker = Some(classify_forward_veto_blocker(
                    &msg,
                    scan.clearance.forward_clearance_m,
                    &self.virtual_obstacles,
                ));
                self.last_stop_reason = Some(reason);
                return Err((409, msg));
            }
        } else if v_clamped < 0.0
            && let Err((reason, msg)) = check_drive_reverse_clearance(
                self.last_lidar.as_ref(),
                &self.virtual_obstacles,
                &self.rear_drop_points,
                now_ms,
                v_clamped,
                omega_clamped,
            )
        {
            self.last_reflex_scale = 0.0;
            self.last_reflex_blocker = Some(if reason == StopReason::StaleLidar {
                "blind"
            } else if msg.contains("drop") {
                "rear_drop"
            } else {
                "rear"
            });
            self.last_stop_reason = Some(reason);
            let code = if reason == StopReason::StaleLidar {
                503
            } else {
                409
            };
            return Err((code, msg));
        }

        // B6: Apply swept-body rotational clearance against virtual/tactile obstacles on pure
        // in-place pivots — including explicit zero-v turns, Cruise recovery pivots, and
        // soft-wall commands where forward translation was clamped to zero while omega stayed nonzero.
        if v_clamped.abs() <= 1e-4 && omega_clamped.abs() > 1e-4 {
            let sweep_deg = drive_pivot_sweep_deg(omega_clamped);
            if let Err((reason, msg)) =
                check_virtual_pivot_clearance(&self.virtual_obstacles, sweep_deg)
            {
                self.last_reflex_scale = 0.0;
                self.last_reflex_blocker = Some("low_tof");
                self.last_stop_reason = Some(reason);
                return Err((409, msg));
            }
        }
        self.last_reflex_scale = reflex_scale;
        self.last_reflex_blocker = if reflex_scale < 0.999 {
            reflex_blocker
        } else {
            None
        };

        let expires = now_ms.saturating_add(lease_ms);
        match &mut self.mode {
            Mode::Drive(drv) => {
                drv.target_v_mps = v_clamped;
                drv.target_omega_rps = omega_clamped;
                if soft_wall && v_clamped >= 0.0 && drv.cur_v_mps > v_clamped {
                    // Never lag above the soft-wall speed cap while decelerating toward an obstacle.
                    drv.cur_v_mps = v_clamped;
                }
                drv.lease_expires_ms = expires;
                drv.soft_wall = soft_wall;
            }
            _ => {
                // Launch forward arcs above static friction on both wheels together so the inner
                // wheel doesn't stay short-braked at 0.0 while the outer side spins on carpet.
                let launch_v = if v_clamped > 0.0 {
                    v_clamped.min(STEP_LINEAR_LAUNCH_MPS)
                } else {
                    0.0
                };
                self.mode = Mode::Drive(ActiveDrive {
                    target_v_mps: v_clamped,
                    target_omega_rps: omega_clamped,
                    cur_v_mps: launch_v,
                    cur_omega_rps: 0.0,
                    yaw_ctrl: YawRateController::default(),
                    lease_expires_ms: expires,
                    last_cmd_ms: None,
                    soft_wall,
                });
                self.effectiveness.begin_maneuver(None, "drive");
            }
        }
        Ok(self.tick(now_ms))
    }

    /// Immediately abort any active motion when an unexpected ESP32 reset is detected,
    /// re-queue the full ESP32 controller init sequence (including the 300 ms watchdog and PI
    /// gains), and clear cached telemetry so subsequent commands require fresh post-init readings.
    pub fn abort_for_esp32_reset(&mut self, now_ms: u64) -> SupervisorOutputs {
        let mut out = SupervisorOutputs::default();
        match &self.mode {
            Mode::Idle => {
                self.cmd_left_mps = 0.0;
                self.cmd_right_mps = 0.0;
                self.last_stop_reason = Some(StopReason::Esp32Reset);
                if self.enabled {
                    out.uart_lines.push(ESP32_ZERO_CMD.to_owned());
                }
            }
            Mode::Drive(_) => {
                self.halt_drive(StopReason::Esp32Reset, &mut out);
            }
            Mode::Step(_) => {
                self.begin_step_settle_with_detail(
                    now_ms,
                    StopReason::Esp32Reset,
                    Some(
                        "ESP32 reset detected; motion halted and controller reinitialized"
                            .to_owned(),
                    ),
                    &mut out,
                );
                self.finish_step(now_ms, false, &mut out);
            }
        }
        if self.enabled {
            for cmd in ESP32_INIT_COMMANDS {
                out.uart_lines.push(cmd.to_owned());
            }
        }
        self.last_telemetry = None;
        self.idle_gz_initialized = false;
        self.last_telemetry_meta = TelemetryMeta::default();
        self.last_yaw_rate_rps = 0.0;
        self.reinit_samples_required = 2;
        out
    }

    fn check_motor_stall(&self) -> Result<(), (u16, String)> {
        if let Some(progress) = self.motor_stall {
            return Err((
                409,
                format!(
                    "{}. Inspect the wheels and POST /stop once idle to acknowledge.",
                    progress.detail()
                ),
            ));
        }
        Ok(())
    }

    fn check_motion_fault(&self) -> Result<(), (u16, String)> {
        if let Some(fault) = &self.motion_fault {
            return Err((
                409,
                format!(
                    "{}. Inspect the rover and POST /stop once idle to acknowledge.",
                    fault.detail
                ),
            ));
        }
        Ok(())
    }

    /// Only the explicit stop endpoint can acknowledge a recorded stall. A
    /// joystick's zero lease or a controller-generated zero must leave it latched.
    pub fn operator_stop(&mut self, now_ms: u64) -> SupervisorOutputs {
        self.operator_stop_at_us(now_ms, now_ms.saturating_mul(1_000))
    }

    /// Explicit operator stop with exact monotonic microsecond request timestamp so
    /// traces distinguish HTTP stop receipt (`stop_request`), supervisor zero emission (`tx`),
    /// hardware UART write (`uart_tx`), and physical rest (`post_rx`).
    pub fn operator_stop_at_us(&mut self, now_ms: u64, req_us: u64) -> SupervisorOutputs {
        if let Mode::Step(st) = &mut self.mode
            && matches!(st.phase, StepPhase::Driving)
            && st.stop_request_us.is_none()
        {
            st.stop_request_us = Some(req_us);
            st.trace_events.push(json!({
                "us": req_us,
                "kind": "stop_request",
                "raw": StopReason::OperatorStop.as_str(),
            }));
        }
        if self.is_idle()
            && self.last_telemetry.as_ref().is_some_and(|t| {
                now_ms.saturating_sub(t.mono_ms) <= MAX_TELEMETRY_AGE_MS
                    && t.l_mps == 0.0
                    && t.r_mps == 0.0
            })
        {
            if self
                .last_telemetry_meta
                .motor
                .is_some_and(|m| m.stall_mask == 0)
            {
                self.motor_stall = None;
            }
            self.motion_fault = None;
        }
        self.stop(now_ms, StopReason::OperatorStop)
    }

    /// Record the actual monotonic microsecond timestamp when a queued UART drive/stop command
    /// completed writing to the serial port.
    pub fn record_uart_write_us(&mut self, write_us: u64, line: &str) {
        if !line.contains("\"T\":1") {
            return;
        }
        let ev = json!({
            "us": write_us,
            "kind": "uart_tx",
            "raw": line,
        });
        if let Mode::Step(st) = &mut self.mode {
            st.trace_events.push(ev);
        } else if line == ESP32_ZERO_CMD
            && let Some(trace) = self.last_trace.as_mut()
            && let Some(events) = trace.get_mut("events").and_then(Value::as_array_mut)
        {
            let has_zero_uart = events.iter().any(|e| {
                e.get("kind").and_then(Value::as_str) == Some("uart_tx")
                    && e.get("raw").and_then(Value::as_str) == Some(ESP32_ZERO_CMD)
            });
            if !has_zero_uart {
                events.push(ev);
            }
        }
    }

    /// Global immediate STOP (cancels any active step or drive lease without smoothing).
    pub fn stop(&mut self, now_ms: u64, reason: StopReason) -> SupervisorOutputs {
        let mut out = SupervisorOutputs::default();
        enum StopAction {
            Idle,
            HaltDrive,
            BeginStepSettle,
            RepeatZero,
        }
        let action = match &self.mode {
            Mode::Idle => StopAction::Idle,
            Mode::Drive(_) => StopAction::HaltDrive,
            Mode::Step(st) => match st.phase {
                StepPhase::Driving => StopAction::BeginStepSettle,
                StepPhase::Settling { .. } => StopAction::RepeatZero,
            },
        };
        match action {
            StopAction::Idle => {
                self.cmd_left_mps = 0.0;
                self.cmd_right_mps = 0.0;
                if self.enabled {
                    out.uart_lines.push(ESP32_ZERO_CMD.to_owned());
                }
            }
            StopAction::HaltDrive => self.halt_drive(reason, &mut out),
            StopAction::BeginStepSettle => self.begin_step_settle(now_ms, reason, &mut out),
            StopAction::RepeatZero => {
                self.cmd_left_mps = 0.0;
                self.cmd_right_mps = 0.0;
                out.uart_lines.push(ESP32_ZERO_CMD.to_owned());
            }
        }
        out
    }

    /// Command safe pan/tilt gimbal orientation (`T=133`, works cleanly in `module 0`).
    /// Returns `(clamped_state, uart_cmd, estimated_settle_ms)` calibrated against physical
    /// servo slew + camera mast damping measurements on Mouse (`~1.05 s` for 60°, `~1.42 s` for 120°).
    pub fn set_gimbal(
        &mut self,
        req: GimbalRequest,
    ) -> Result<(GimbalState, String, u64), (u16, String)> {
        if !self.enabled {
            return Err((
                403,
                "motion disabled (start moused with --enable-motion)".to_owned(),
            ));
        }
        if self.camera_mount == CameraMount::Fixed {
            return Err((409, "camera is fixed, use a forward snapshot".to_owned()));
        }
        if !req.pan_deg.is_finite() || !req.tilt_deg.is_finite() {
            return Err((400, "pan_deg and tilt_deg must be finite".to_owned()));
        }
        let pan = req.pan_deg.clamp(GIMBAL_PAN_MIN_DEG, GIMBAL_PAN_MAX_DEG);
        let tilt = req.tilt_deg.clamp(GIMBAL_TILT_MIN_DEG, GIMBAL_TILT_MAX_DEG);
        let delta_deg = (pan - self.gimbal.pan_deg)
            .abs()
            .max((tilt - self.gimbal.tilt_deg).abs());
        let estimated_settle_ms = if delta_deg < 1.0 {
            150
        } else {
            (720.0 + 6.5 * delta_deg).round().clamp(450.0, 1900.0) as u64
        };
        let spd = req.speed.min(GIMBAL_MAX_SPEED);
        let acc = req.acc.min(GIMBAL_MAX_ACC);
        self.gimbal = GimbalState {
            pan_deg: pan,
            tilt_deg: tilt,
        };
        let cmd =
            format!("{{\"T\":133,\"X\":{pan:.1},\"Y\":{tilt:.1},\"SPD\":{spd},\"ACC\":{acc}}}\n");
        Ok((self.gimbal, cmd, estimated_settle_ms))
    }
}

/// Compact telemetry snapshot rendered onto the onboard 128x32 (4x20-char) SSD1306 OLED.
#[derive(Clone, Copy, Debug, Default)]
pub struct OledStatus<'a> {
    pub v_volts: Option<f64>,
    pub soc_pct: Option<f64>,
    pub remaining_minutes: Option<f64>,
    pub power_state: &'a str,
    pub battery_level: &'a str,
    pub tether_state: &'a str,
    pub power_w: Option<f64>,
    pub ipv4: Option<&'a str>,
    pub wifi_rssi_dbm: Option<f64>,
    pub cpu_temp_c: Option<f64>,
    pub fw_ver: Option<u64>,
    pub critical_shutdown_in_s: Option<u64>,
    pub standby: bool,
    /// Monotonic step index driving gentle `±2 px` burn-in pixel shifting during standby.
    pub standby_shift_step: u64,
    /// True once the active charge cycle reached its target SoC ("ready to unplug").
    pub charge_alert_reached: bool,
}

pub const OLED_LINE_CHARS: usize = 20;

/// Sanitize text for the 0.91" SSD1306 4x20 ASCII OLED (printable ASCII, <= 20 chars).
pub fn sanitize_oled_line(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len().min(OLED_LINE_CHARS));
    for ch in raw.chars() {
        let mapped = match ch {
            '\t' | '\r' | '\n' => ' ',
            c if c.is_ascii_graphic() || c == ' ' => c,
            _ => continue,
        };
        if out.len() >= OLED_LINE_CHARS {
            break;
        }
        out.push(mapped);
    }
    out.trim_end().to_owned()
}

/// Word-wrap arbitrary text into up to `max_lines` sanitized 20-char OLED lines.
pub fn wrap_oled_text(text: &str, max_lines: usize) -> Vec<String> {
    if max_lines == 0 {
        return Vec::new();
    }
    let mut out = Vec::new();
    for raw_para in text.split('\n') {
        if out.len() >= max_lines {
            break;
        }
        let cleaned: String = raw_para
            .chars()
            .map(|c| if c == '\t' { ' ' } else { c })
            .filter(|c| c.is_ascii_graphic() || *c == ' ')
            .collect();
        let trimmed = cleaned.trim();
        if trimmed.is_empty() {
            if !out.is_empty() {
                out.push(String::new());
            }
            continue;
        }
        let mut cur = String::new();
        for word in trimmed.split_whitespace() {
            if cur.is_empty() {
                if word.len() <= OLED_LINE_CHARS {
                    cur.push_str(word);
                } else {
                    let mut rest = word;
                    while !rest.is_empty() && out.len() < max_lines {
                        let take = rest.len().min(OLED_LINE_CHARS);
                        out.push(rest[..take].to_owned());
                        rest = &rest[take..];
                    }
                }
            } else if cur.len() + 1 + word.len() <= OLED_LINE_CHARS {
                cur.push(' ');
                cur.push_str(word);
            } else {
                out.push(std::mem::take(&mut cur));
                if out.len() >= max_lines {
                    break;
                }
                if word.len() <= OLED_LINE_CHARS {
                    cur.push_str(word);
                } else {
                    let take = word.len().min(OLED_LINE_CHARS);
                    cur.push_str(&word[..take]);
                }
            }
        }
        if !cur.is_empty() && out.len() < max_lines {
            out.push(cur);
        }
    }
    out.truncate(max_lines);
    out
}

/// Two-line tiny pixel-style ASCII mouse frames for built-in OLED moods.
pub fn oled_mood_frames(mood: &str) -> Option<&'static [[&'static str; 2]]> {
    const IDLE: &[[&str; 2]] = &[
        ["   (\\__/)  ~<", "   (o.o )"],
        ["   (\\__/)  ~>", "   (-.- )"],
        ["   (\\__/)  ~~", "   (o.o ) ?"],
    ];
    const CURIOUS: &[[&str; 2]] = &[
        ["   (\\__/)  ?", "   (O.O ) ~<"],
        ["   (\\__/)  ?", "   (o.O ) ~>"],
    ];
    const HAPPY: &[[&str; 2]] = &[
        ["   (\\__/)  !", "   (^.^ ) ~<"],
        ["   (\\__/)  *", "   (^v^ ) ~>"],
    ];
    const SCURRY: &[[&str; 2]] = &[
        ["  ~(\\__/)>>", "   (>.< )"],
        [" ~~(\\__/)>>>", "   (o.o )"],
    ];
    const SLEEP: &[[&str; 2]] = &[
        ["   (\\__/) zZ", "   (-.- )"],
        ["   (\\__/) Zz", "   (-.- )"],
    ];
    const ALERT: &[[&str; 2]] = &[
        ["   (\\__/) !!", "   (o_o )"],
        ["   (\\__/) !!", "   (O_O )"],
    ];
    match mood {
        "mouse" | "idle" => Some(IDLE),
        "curious" | "look" => Some(CURIOUS),
        "happy" => Some(HAPPY),
        "scurry" | "drive" => Some(SCURRY),
        "sleep" | "nap" => Some(SLEEP),
        "alert" | "hazard" => Some(ALERT),
        _ => None,
    }
}

/// Compact 1-line battery + tether/charge header (<= 20 chars) kept at Line 0 when
/// `show_header` is enabled so battery & safety state remain visible at a glance.
pub fn oled_compact_header(status: &OledStatus<'_>) -> String {
    let tag = if status.power_state == "full" {
        "FULL"
    } else if status.power_state == "charging" {
        "CHG"
    } else {
        match status.tether_state {
            "disconnected" => "ARMED",
            "connected" => "CORD-IN",
            _ => "TETHER?",
        }
    };
    let raw = match (status.v_volts, status.soc_pct) {
        (Some(v), Some(soc)) => format!("{soc:>3.0}% {v:.1}V {tag}"),
        (Some(v), None) => format!("{v:.2}V {tag}"),
        _ => format!("MOUSE {tag}"),
    };
    sanitize_oled_line(&raw)
}

/// Encode 4 OLED text lines into ESP32 `T=3` UART JSON commands.
pub fn encode_oled_uart_lines(lines: &[String; 4]) -> Vec<String> {
    lines
        .iter()
        .enumerate()
        .map(|(idx, text)| {
            let clipped = sanitize_oled_line(text);
            json!({"T": 3, "lineNum": idx, "Text": clipped}).to_string() + "\n"
        })
        .collect()
}

/// Encode an ESP32 `T=132` 12V PWM LED control command (`IO4` chassis, `IO5` head).
pub fn encode_led_uart_line(io4: u8, io5: u8) -> String {
    json!({"T": 132, "IO4": io4, "IO5": io5}).to_string() + "\n"
}

impl MotionSupervisor {
    /// Format the 4-line text-mode OLED shutdown screen shown while the Pi halts cleanly.
    pub fn format_oled_poweroff_array(status: &OledStatus<'_>) -> [String; 4] {
        let l3 = match (status.v_volts, status.soc_pct) {
            (Some(v), Some(soc)) => format!("{v:.2}V ({soc:.0}%)"),
            (Some(v), None) => format!("{v:.2}V"),
            _ => "SAFE TO CUT PWR SOON".to_owned(),
        };
        [
            "POWERING OFF PI...".to_owned(),
            "WAIT ~10s (RED LED)".to_owned(),
            "THEN SWITCH OFF".to_owned(),
            l3,
        ]
    }

    /// Format the classic 4-line status/safety screen as plain strings.
    pub fn format_oled_status_array(status: &OledStatus<'_>) -> [String; 4] {
        if status.battery_level == "critical" || status.critical_shutdown_in_s.is_some() {
            let l0 = "!! CRITICAL BATT !!".to_owned();
            let l1 = match (status.v_volts, status.soc_pct) {
                (Some(v), Some(soc)) => format!("{v:.2}V ({soc:.0}%)"),
                (Some(v), None) => format!("{v:.2}V CRITICAL"),
                _ => "LOW VOLTAGE".to_owned(),
            };
            let l2 = match status.critical_shutdown_in_s {
                Some(0) => "SHUTTING DOWN PI...".to_owned(),
                Some(rem) => format!("POWEROFF IN {rem}s"),
                None => "PLUG IN CHARGER!".to_owned(),
            };
            let l3 = status.ipv4.unwrap_or("SAFE STOP ACTIVE").to_owned();
            [l0, l1, l2, l3]
        } else if status.standby {
            let l0 = "MOUSE STANDBY".to_owned();
            let l1 = match (status.v_volts, status.soc_pct) {
                (Some(v), Some(soc)) => {
                    let tail = if status.power_state == "full" {
                        "FULL"
                    } else if status.power_state == "charging" {
                        "CHG"
                    } else {
                        "NAP"
                    };
                    format!("{soc:>3.0}% {v:.2}V {tail}")
                }
                (Some(v), None) => format!("{v:.2}V NAP"),
                _ => "LOW POWER".to_owned(),
            };
            [l0, l1, String::new(), String::new()]
        } else {
            let l0 = match (status.v_volts, status.soc_pct) {
                (Some(v), Some(soc)) => {
                    let tail = if status.power_state == "full" {
                        "FULL".to_owned()
                    } else if status.power_state == "charging" {
                        "CHG".to_owned()
                    } else if let Some(mins) = status.remaining_minutes {
                        let m = mins.round().max(0.0) as u64;
                        if m >= 60 {
                            format!("{}h{:02}m", m / 60, m % 60)
                        } else {
                            format!("~{m}m")
                        }
                    } else {
                        status.power_state.to_owned()
                    };
                    format!("{soc:>3.0}% {v:.2}V {tail}")
                }
                (Some(v), None) => format!("{v:.2}V {}", status.power_state),
                _ => "Waiting ESP32...".to_owned(),
            };
            let tether_tag = match status.tether_state {
                "disconnected" => "ARMED",
                "connected" => "CORD-IN",
                _ => "TETHER?",
            };
            let l1 = match status.power_w {
                Some(w) => format!("{w:.1}W {tether_tag}"),
                None => tether_tag.to_owned(),
            };
            let l2 = match (status.ipv4, status.wifi_rssi_dbm) {
                (Some(ip), Some(rssi)) => format!("{ip} {rssi:.0}"),
                (Some(ip), None) => ip.to_owned(),
                (None, Some(rssi)) => format!("wifi {rssi:.0}dBm"),
                (None, None) => "net: offline".to_owned(),
            };
            let fw_tag = match status.fw_ver {
                Some(fw) => format!("fw:v{fw}"),
                None => "fw:stk".to_owned(),
            };
            let l3 = if status.battery_level == "low" {
                format!("{fw_tag} LOW BATT!")
            } else if let Some(tc) = status.cpu_temp_c {
                format!("{fw_tag} {tc:.0}C READY")
            } else {
                format!("{fw_tag} READY")
            };
            [l0, l1, l2, l3]
        }
    }

    /// Format compact 4-line OLED status (`T=3`) — only intended when `is_idle()` or during
    /// urgent critical-battery shutdown warnings.
    pub fn format_oled_lines(status: &OledStatus<'_>) -> Vec<String> {
        encode_oled_uart_lines(&Self::format_oled_status_array(status))
    }

    /// Format a 4-line live activity screen with a compact battery header and animated mouse mood.
    pub fn format_oled_activity(
        status: &OledStatus<'_>,
        activity: &str,
        mood: &str,
        frame: u64,
    ) -> [String; 4] {
        let frames = oled_mood_frames(mood).unwrap_or_else(|| oled_mood_frames("mouse").unwrap());
        let art = frames[(frame as usize) % frames.len()];
        [
            oled_compact_header(status),
            sanitize_oled_line(activity),
            art[0].to_owned(),
            art[1].to_owned(),
        ]
    }

    /// Format the playful awake-idle screen with occasional blinking / tail-twitch mouse animation.
    pub fn format_oled_idle_mouse(status: &OledStatus<'_>, frame: u64) -> [String; 4] {
        let label = if status.battery_level == "low" {
            "LOW BATTERY!"
        } else {
            "MOUSE READY"
        };
        Self::format_oled_activity(status, label, "mouse", frame)
    }

    /// Format the low-power standby screen with a sleeping pixel-mouse face.
    pub fn format_oled_standby_mouse(status: &OledStatus<'_>, frame: u64) -> [String; 4] {
        let frames = oled_mood_frames("sleep").unwrap();
        let art = frames[(frame as usize) % frames.len()];
        [
            "MOUSE STANDBY".to_owned(),
            oled_compact_header(status),
            art[0].to_owned(),
            art[1].to_owned(),
        ]
    }
}

impl MotionSupervisor {
    /// Periodic 20 ms supervisor tick (enforces leases, timeouts, stale sensors, and 20 Hz drive cadence).
    pub fn tick(&mut self, now_ms: u64) -> SupervisorOutputs {
        let mut out = SupervisorOutputs::default();
        if !self.enabled {
            return out;
        }

        let tel_stale = self
            .last_telemetry
            .as_ref()
            .is_none_or(|t| now_ms.saturating_sub(t.mono_ms) > MAX_TELEMETRY_AGE_MS);
        let low_batt = self.active_low_battery_triggered(now_ms);

        enum TickPreAction {
            Return,
            Continue,
            ContinueWithNudge {
                nudge_omega_rps: f64,
                speed_cap_mps: Option<f64>,
                safe_target: Option<(f64, f64)>,
                active_trace: Option<(f64, f64, f64)>,
            },
            HaltDrive(StopReason),
            BeginSettle(StopReason, Option<String>),
            FinishStep(bool),
            BackupZero,
        }

        let pre = match &self.mode {
            Mode::Idle => TickPreAction::Return,
            Mode::Drive(drv) => {
                if low_batt {
                    TickPreAction::HaltDrive(StopReason::LowBattery)
                } else if tel_stale {
                    TickPreAction::HaltDrive(StopReason::StaleTelemetry)
                } else if now_ms >= drv.lease_expires_ms {
                    TickPreAction::HaltDrive(StopReason::LeaseExpired)
                } else if drv.target_v_mps > 0.0
                    && let Some((reason, _)) = self
                        .check_lidar_for_arc_detail_with_floor(
                            now_ms,
                            drv.cur_v_mps,
                            drv.cur_omega_rps,
                            drv.min_fwd_m(),
                            !drv.soft_wall,
                        )
                        .or_else(|| {
                            self.check_lidar_for_arc_detail_with_floor(
                                now_ms,
                                drv.target_v_mps,
                                drv.target_omega_rps,
                                drv.min_fwd_m(),
                                !drv.soft_wall,
                            )
                        })
                {
                    TickPreAction::HaltDrive(reason)
                } else if (drv.target_v_mps < 0.0 || drv.cur_v_mps < 0.0)
                    && let Some((reason, _)) = check_drive_reverse_clearance(
                        self.last_lidar.as_ref(),
                        &self.virtual_obstacles,
                        &self.rear_drop_points,
                        now_ms,
                        drv.cur_v_mps.min(-MIN_REVERSE_SPEED_MPS),
                        drv.cur_omega_rps,
                    )
                    .err()
                    .or_else(|| {
                        check_drive_reverse_clearance(
                            self.last_lidar.as_ref(),
                            &self.virtual_obstacles,
                            &self.rear_drop_points,
                            now_ms,
                            drv.target_v_mps.min(-MIN_REVERSE_SPEED_MPS),
                            drv.target_omega_rps,
                        )
                        .err()
                    })
                {
                    TickPreAction::HaltDrive(reason)
                } else {
                    TickPreAction::Continue
                }
            }
            Mode::Step(st) => match st.phase {
                StepPhase::Driving => {
                    if low_batt {
                        TickPreAction::BeginSettle(StopReason::LowBattery, None)
                    } else if tel_stale {
                        TickPreAction::BeginSettle(StopReason::StaleTelemetry, None)
                    } else if st.queue_lease_expires_ms.is_some_and(|exp| now_ms >= exp) {
                        TickPreAction::BeginSettle(
                            StopReason::LeaseExpired,
                            Some("path queue lease expired".to_owned()),
                        )
                    } else if now_ms.saturating_sub(st.started_ms) >= st.duration_cap_ms {
                        TickPreAction::BeginSettle(StopReason::DurationLimit, None)
                    } else if matches!(st.mv, StepMove::Forward { .. }) {
                        if let Some((reason, msg)) = self.check_lidar_for_arc_detail(
                            now_ms,
                            st.cur_linear_mps,
                            st.cur_omega_rps,
                        ) {
                            TickPreAction::BeginSettle(reason, Some(msg))
                        } else {
                            TickPreAction::Continue
                        }
                    } else if matches!(st.mv, StepMove::Reverse { .. }) {
                        if let Some((reason, msg)) = self.check_lidar_for_reverse_detail(
                            now_ms,
                            st.cur_linear_mps.max(MIN_REVERSE_SPEED_MPS),
                        ) {
                            TickPreAction::BeginSettle(reason, Some(msg))
                        } else {
                            TickPreAction::Continue
                        }
                    } else if matches!(st.mv, StepMove::Waypoint { .. } | StepMove::Path { .. })
                        && (!st.waypoint_aligning
                            || curved_step_align_err_deg(st)
                                .is_some_and(|err| err.abs() <= st.align_exit_deg))
                    {
                        let dt_s = st
                            .last_cmd_ms
                            .map_or(CMD_PERIOD_MS as f64 / 1000.0, |prev| {
                                (now_ms.saturating_sub(prev) as f64 / 1000.0).clamp(0.01, 0.15)
                            });
                        let (nom_v, nom_omega) = nominal_curved_targets(st);
                        match self.evaluate_curved_step_avoidance(
                            now_ms,
                            nom_v,
                            nom_omega,
                            st.cur_omega_rps,
                            st.nudge_omega_rps,
                            dt_s,
                        ) {
                            Ok(decision) => TickPreAction::ContinueWithNudge {
                                nudge_omega_rps: decision.nudge_omega_rps,
                                speed_cap_mps: decision.speed_cap_mps,
                                safe_target: decision.safe_target,
                                active_trace: decision.active_trace,
                            },
                            Err((reason, msg)) => TickPreAction::BeginSettle(reason, Some(msg)),
                        }
                    } else if matches!(st.mv, StepMove::Waypoint { .. } | StepMove::Path { .. })
                        && st.waypoint_aligning
                    {
                        let sweep_deg = curved_step_align_err_deg(st)
                            .map_or(0.0, |err| alignment_pivot_sweep_deg(err, st.align_exit_deg));
                        if let Err((reason, msg)) = check_final_pivot_cmd_clearance(
                            self.last_lidar.as_ref(),
                            &self.virtual_obstacles,
                            now_ms,
                            sweep_deg,
                        ) {
                            TickPreAction::BeginSettle(reason, Some(msg))
                        } else {
                            TickPreAction::Continue
                        }
                    } else {
                        TickPreAction::Continue
                    }
                }
                StepPhase::Settling {
                    stopped_ms,
                    last_zero_ms,
                    ..
                } => {
                    if now_ms.saturating_sub(stopped_ms) >= SETTLE_MAX_MS {
                        TickPreAction::FinishStep(false)
                    } else if now_ms.saturating_sub(last_zero_ms) >= 120
                        && now_ms.saturating_sub(stopped_ms) < 260
                    {
                        TickPreAction::BackupZero
                    } else {
                        TickPreAction::Return
                    }
                }
            },
        };

        let mut verified_safe_target: Option<(f64, f64)> = None;
        match pre {
            TickPreAction::Return => return out,
            TickPreAction::HaltDrive(reason) => {
                self.halt_drive(reason, &mut out);
                return out;
            }
            TickPreAction::BeginSettle(reason, detail) => {
                self.begin_step_settle_with_detail(now_ms, reason, detail, &mut out);
                return out;
            }
            TickPreAction::FinishStep(settled) => {
                self.finish_step(now_ms, settled, &mut out);
                return out;
            }
            TickPreAction::BackupZero => {
                if let Mode::Step(st_mut) = &mut self.mode
                    && let StepPhase::Settling {
                        last_zero_ms: lz, ..
                    } = &mut st_mut.phase
                {
                    *lz = now_ms;
                    st_mut.trace_events.push(json!({
                        "us": now_ms * 1000,
                        "kind": "tx",
                        "raw": ESP32_ZERO_CMD,
                    }));
                }
                out.uart_lines.push(ESP32_ZERO_CMD.to_owned());
                return out;
            }
            TickPreAction::Continue => {}
            TickPreAction::ContinueWithNudge {
                nudge_omega_rps,
                speed_cap_mps,
                safe_target,
                active_trace,
            } => {
                verified_safe_target = safe_target;
                if let Mode::Step(st_mut) = &mut self.mode {
                    st_mut.nudge_omega_rps = nudge_omega_rps;
                    st_mut.nudge_speed_cap_mps = speed_cap_mps;
                    if let Some((nom_w, applied_v, margin_m)) = active_trace
                        && (nudge_omega_rps.abs() >= 0.03 || speed_cap_mps.is_some())
                    {
                        let due_cmd = st_mut
                            .last_cmd_ms
                            .is_none_or(|prev| now_ms.saturating_sub(prev) >= CMD_PERIOD_MS);
                        if due_cmd {
                            st_mut.nudge_ticks += 1;
                        }
                        let should_trace = st_mut
                            .last_nudge_trace_ms
                            .is_none_or(|prev| now_ms.saturating_sub(prev) >= 200);
                        if should_trace {
                            st_mut.last_nudge_trace_ms = Some(now_ms);
                            st_mut.trace_events.push(json!({
                                "us": now_ms * 1000,
                                "kind": "nudge",
                                "raw": format!(
                                    "nom_w={nom_w:+.2} nudge_w={nudge_omega_rps:+.2} v={applied_v:.2} margin={margin_m:.3}"
                                ),
                            }));
                        }
                    }
                }
            }
        }

        // Emit next 20 Hz wheel velocity command with smooth S-curve acceleration limiting,
        // then re-verify the ACTUAL final wheel command against Reflex clearance before TX.
        enum PostCmdVeto {
            None,
            HaltDrive(StopReason),
            BeginSettle(StopReason, String),
        }
        let mut post_veto = PostCmdVeto::None;

        match &mut self.mode {
            Mode::Drive(drv) => {
                let due = drv
                    .last_cmd_ms
                    .is_none_or(|prev| now_ms.saturating_sub(prev) >= CMD_PERIOD_MS);
                if !due {
                    return out;
                }
                let dt_s = drv
                    .last_cmd_ms
                    .map_or(CMD_PERIOD_MS as f64 / 1000.0, |prev| {
                        (now_ms.saturating_sub(prev) as f64 / 1000.0).clamp(0.01, 0.15)
                    });
                drv.cur_v_mps =
                    ramp_toward(drv.cur_v_mps, drv.target_v_mps, MAX_DRIVE_ACCEL_MPS2 * dt_s);
                let omega_goal = if drv.target_v_mps > 0.05 {
                    let frac = (drv.cur_v_mps / drv.target_v_mps).clamp(0.0, 1.0);
                    drv.target_omega_rps * frac
                } else {
                    drv.target_omega_rps
                };
                drv.cur_omega_rps = ramp_toward(
                    drv.cur_omega_rps,
                    omega_goal,
                    MAX_DRIVE_OMEGA_ACCEL_RPS2 * dt_s,
                );
                let (left, right) = drv.yaw_ctrl.compute(
                    drv.cur_v_mps,
                    drv.cur_omega_rps,
                    self.last_yaw_rate_rps,
                    dt_s,
                );
                let left = round_5mmps(left);
                let right = round_5mmps(right);
                let cur_v = drv.cur_v_mps;
                let cur_w = drv.cur_omega_rps;
                let min_fwd = drv.min_fwd_m();
                let enforce_default_veto = !drv.soft_wall;
                let check_res = if cur_v > 0.0 || 0.5 * (left + right) > 1e-4 {
                    check_final_wheel_cmd_clearance_with_floor(
                        self.last_lidar.as_ref(),
                        &self.virtual_obstacles,
                        now_ms,
                        cur_v.max(0.0),
                        cur_w,
                        left,
                        right,
                        min_fwd,
                        enforce_default_veto,
                    )
                } else if cur_v < 0.0 || 0.5 * (left + right) < -1e-4 {
                    let rev_v = cur_v.min(0.5 * (left + right)).min(-MIN_REVERSE_SPEED_MPS);
                    check_final_reverse_wheel_cmd_clearance(
                        self.last_lidar.as_ref(),
                        &self.virtual_obstacles,
                        &self.rear_drop_points,
                        now_ms,
                        rev_v,
                        cur_w,
                        left,
                        right,
                        true,
                    )
                } else if cur_w.abs() > 1e-4 || (left - right).abs() > 1e-4 {
                    let eff_w = if cur_w.abs() > 1e-4 {
                        cur_w
                    } else {
                        (left - right) / mouse_sim::patrol::TRACK_WIDTH_M
                    };
                    let sweep_deg = drive_pivot_sweep_deg(eff_w);
                    check_virtual_pivot_clearance(&self.virtual_obstacles, sweep_deg)
                } else {
                    Ok(())
                };
                if let Err((reason, _)) = check_res {
                    post_veto = PostCmdVeto::HaltDrive(reason);
                } else {
                    drv.last_cmd_ms = Some(now_ms);
                    self.cmd_left_mps = left;
                    self.cmd_right_mps = right;
                    out.uart_lines
                        .push(format_drive_cmd(self.cmd_left_mps, self.cmd_right_mps));
                }
            }
            Mode::Step(st) => {
                let due = st
                    .last_cmd_ms
                    .is_none_or(|prev| now_ms.saturating_sub(prev) >= CMD_PERIOD_MS);
                if !due {
                    return out;
                }
                let dt_s = st
                    .last_cmd_ms
                    .map_or(CMD_PERIOD_MS as f64 / 1000.0, |prev| {
                        (now_ms.saturating_sub(prev) as f64 / 1000.0).clamp(0.01, 0.15)
                    });
                let (mut left, mut right) = compute_step_speeds(st, dt_s);
                let is_curved = matches!(st.mv, StepMove::Waypoint { .. } | StepMove::Path { .. });
                let is_reverse = matches!(st.mv, StepMove::Reverse { .. });
                let needs_final_check = match &st.mv {
                    StepMove::Forward { .. } => true,
                    StepMove::Waypoint { .. } | StepMove::Path { .. } => !st.waypoint_aligning,
                    StepMove::Reverse { .. } | StepMove::Pivot { .. } => false,
                };
                if is_reverse {
                    let rev_speed = st
                        .cur_linear_mps
                        .max((-0.5 * (left + right)).max(0.0))
                        .max(MIN_REVERSE_SPEED_MPS);
                    if let Err((reason, msg)) = check_final_reverse_wheel_cmd_clearance(
                        self.last_lidar.as_ref(),
                        &self.virtual_obstacles,
                        &self.rear_drop_points,
                        now_ms,
                        -rev_speed,
                        0.0,
                        left,
                        right,
                        false,
                    ) {
                        post_veto = PostCmdVeto::BeginSettle(reason, msg);
                    }
                } else if is_curved && st.waypoint_aligning {
                    let sweep_deg = curved_step_align_err_deg(st)
                        .map_or(0.0, |err| alignment_pivot_sweep_deg(err, st.align_exit_deg));
                    if let Err((reason, msg)) = check_final_pivot_cmd_clearance(
                        self.last_lidar.as_ref(),
                        &self.virtual_obstacles,
                        now_ms,
                        sweep_deg,
                    ) {
                        post_veto = PostCmdVeto::BeginSettle(reason, msg);
                    }
                } else if let StepMove::Pivot { angle_deg } = st.mv {
                    let rem = angle_deg - st.integrated_yaw_deg;
                    if rem.abs() > 1.0 {
                        let sweep_deg = rem.signum() * rem.abs().max(15.0);
                        if let Err((reason, msg)) =
                            check_virtual_pivot_clearance(&self.virtual_obstacles, sweep_deg)
                        {
                            post_veto = PostCmdVeto::BeginSettle(reason, msg);
                        }
                    }
                } else if needs_final_check {
                    let check_v = st.cur_linear_mps.max(0.0);
                    let check_w = if matches!(st.mv, StepMove::Forward { .. }) {
                        0.0
                    } else {
                        st.cur_omega_rps
                    };
                    if let Err((reason, msg)) = check_final_wheel_cmd_clearance(
                        self.last_lidar.as_ref(),
                        &self.virtual_obstacles,
                        now_ms,
                        check_v,
                        check_w,
                        left,
                        right,
                    ) {
                        // Safety overrides steering/acceleration slew: if we have a verified safe
                        // avoidance arc, snap directly to its exact realizable wheel speeds and
                        // recheck before deciding whether to transmit or veto.
                        let mut rescued = false;
                        if matches!(st.mv, StepMove::Waypoint { .. } | StepMove::Path { .. })
                            && let Some((safe_v, safe_w)) = verified_safe_target
                        {
                            let (imm_l, imm_r) = st.yaw_ctrl.compute_immediate(safe_v, safe_w);
                            let (imm_v, imm_w) = (
                                0.5 * (imm_l + imm_r),
                                (imm_l - imm_r) / EFFECTIVE_ARC_TRACK_WIDTH_M,
                            );
                            if check_final_wheel_cmd_clearance(
                                self.last_lidar.as_ref(),
                                &self.virtual_obstacles,
                                now_ms,
                                imm_v.max(0.0),
                                imm_w,
                                imm_l,
                                imm_r,
                            )
                            .is_ok()
                            {
                                st.cur_linear_mps = imm_v.max(0.0);
                                st.cur_omega_rps = imm_w;
                                left = imm_l;
                                right = imm_r;
                                rescued = true;
                            }
                        }
                        if !rescued {
                            post_veto = PostCmdVeto::BeginSettle(reason, msg);
                        }
                    }
                }
                if matches!(post_veto, PostCmdVeto::None) {
                    st.last_cmd_ms = Some(now_ms);
                    st.drive_writes += 1;
                    self.cmd_left_mps = left;
                    self.cmd_right_mps = right;
                    let cmd = format_drive_cmd(left, right);
                    st.trace_events.push(json!({
                        "us": now_ms * 1000,
                        "kind": "tx",
                        "raw": cmd,
                    }));
                    out.uart_lines.push(cmd);
                }
            }
            Mode::Idle => {}
        }

        match post_veto {
            PostCmdVeto::None => {}
            PostCmdVeto::HaltDrive(reason) => self.halt_drive(reason, &mut out),
            PostCmdVeto::BeginSettle(reason, msg) => {
                self.begin_step_settle_with_detail(now_ms, reason, Some(msg), &mut out);
            }
        }

        out
    }

    /// Search a compact arc-fan around `(nom_v, nom_omega)` for a collision-free steering curve
    /// that maintains >= `CURVED_ARC_MIN_MARGIN_M` clearance against both real LiDAR hits and
    /// pinned virtual `low_obstacle` keep-out points.
    fn find_best_arc_nudge(
        &self,
        scan: &LastLidarScan,
        age_s: f64,
        nom_v: f64,
        nom_omega: f64,
        prev_applied_omega: f64,
        min_fwd_m: f64,
    ) -> Option<(f64, f64, f64)> {
        if !scan.clearance.forward_coverage_ok {
            return None;
        }
        let speed_levels: [f64; 2] = [nom_v, WAYPOINT_MIN_MPS];
        let mut best: Option<(f64, f64, f64, f64)> = None; // (score, v, omega, margin)

        for (si, &cand_v) in speed_levels.iter().enumerate() {
            if si == 1 && (cand_v - nom_v).abs() < 0.01 {
                continue;
            }
            let candidates = ARC_NUDGE_OFFSETS_RPS
                .iter()
                .map(|&off| {
                    (nom_omega + off).clamp(-WAYPOINT_MAX_OMEGA_RPS, WAYPOINT_MAX_OMEGA_RPS)
                })
                .chain(ARC_NUDGE_ABS_OMEGAS_RPS.iter().copied());
            for cand_omega in candidates {
                let (v_real, omega_real) = realizable_arc_for_wheels(cand_v, cand_omega);
                if v_real <= 1e-4
                    || self
                        .check_arc_clearance(scan, age_s, cand_v, cand_omega, min_fwd_m)
                        .is_err()
                    || self
                        .check_arc_clearance(scan, age_s, v_real, omega_real, min_fwd_m)
                        .is_err()
                {
                    continue;
                }
                let look_margin = self
                    .combined_arc_margin_horizon(
                        &scan.near_points,
                        v_real,
                        omega_real,
                        ARC_NUDGE_HORIZON_M,
                    )
                    .map_or(ARC_NUDGE_REWARD_CAP_M, |(m, ..)| m);
                let reflex_margin = self
                    .combined_arc_margin_detail(&scan.near_points, v_real, omega_real, age_s)
                    .map_or(ARC_NUDGE_REWARD_CAP_M, |(m, ..)| m);
                let effective_margin = look_margin.min(reflex_margin);
                let clearance_score = effective_margin.min(ARC_NUDGE_REWARD_CAP_M) * 35.0;
                let horizon_penalty = if look_margin < CURVED_ARC_MIN_MARGIN_M {
                    12.0
                } else {
                    0.0
                };
                let dev_penalty = 0.8 * (omega_real - nom_omega).abs();
                let smooth_penalty = 0.4 * (omega_real - prev_applied_omega).abs();
                let slow_penalty = 0.5 * (nom_v - v_real).max(0.0);
                let score =
                    clearance_score - horizon_penalty - dev_penalty - smooth_penalty - slow_penalty;
                if best.is_none_or(|(bs, ..)| score > bs) {
                    best = Some((score, v_real, omega_real, effective_margin));
                }
            }
        }
        best.map(|(_, v, omega, margin)| (v, omega, margin))
    }

    /// Evaluate reactive curvature nudging for an active `Waypoint` / `Path` step.
    ///
    /// On open floor (`margin >= ARC_NUDGE_COMFORT_MARGIN_M` across the proactive horizon),
    /// returns zero nudge with zero deviation from pure-pursuit tracking. When an obstacle
    /// encroaches, smoothly steers onto the best feasible arc in the fan; if no feasible arc
    /// exists, returns `ObstacleVeto`.
    fn evaluate_curved_step_avoidance(
        &self,
        now_ms: u64,
        nom_v: f64,
        nom_omega: f64,
        cur_omega_rps: f64,
        prev_nudge_rps: f64,
        dt_s: f64,
    ) -> Result<ArcAvoidanceDecision, (StopReason, String)> {
        let Some(scan) = &self.last_lidar else {
            return Err((StopReason::StaleLidar, "no LiDAR scan yet".to_owned()));
        };
        let age_ms = now_ms.saturating_sub(scan.mono_ms);
        if age_ms > MAX_LIDAR_AGE_MS {
            return Err((
                StopReason::StaleLidar,
                format!("LiDAR scan stale ({age_ms} ms > {MAX_LIDAR_AGE_MS} ms)"),
            ));
        }
        let age_s = age_ms as f64 / 1000.0;
        let min_fwd = STOP_CLEARANCE_M + BRAKING_MARGIN_M;

        let nom_check = self.check_arc_clearance(scan, age_s, nom_v, nom_omega, min_fwd);
        let nom_margin = self.combined_arc_margin_horizon(
            &scan.near_points,
            nom_v,
            nom_omega,
            ARC_NUDGE_HORIZON_M,
        );
        let nom_comfortable =
            nom_check.is_ok() && nom_margin.is_none_or(|(m, ..)| m >= ARC_NUDGE_COMFORT_MARGIN_M);

        if nom_comfortable {
            if prev_nudge_rps.abs() < 1e-4 {
                return Ok(ArcAvoidanceDecision {
                    nudge_omega_rps: 0.0,
                    speed_cap_mps: None,
                    safe_target: Some((nom_v, nom_omega)),
                    active_trace: None,
                });
            }
            let decayed = ramp_toward(prev_nudge_rps, 0.0, ARC_NUDGE_DECAY_RPS2 * dt_s);
            let decayed_omega =
                (nom_omega + decayed).clamp(-WAYPOINT_MAX_OMEGA_RPS, WAYPOINT_MAX_OMEGA_RPS);
            if self
                .check_arc_clearance(scan, age_s, nom_v, decayed_omega, min_fwd)
                .is_ok()
            {
                return Ok(ArcAvoidanceDecision {
                    nudge_omega_rps: decayed,
                    speed_cap_mps: None,
                    safe_target: Some((nom_v, decayed_omega)),
                    active_trace: None,
                });
            }
        }

        if let Some((best_v, best_omega, best_margin)) =
            self.find_best_arc_nudge(scan, age_s, nom_v, nom_omega, cur_omega_rps, min_fwd)
        {
            let desired_nudge = best_omega - nom_omega;
            let slewed_nudge =
                ramp_toward(prev_nudge_rps, desired_nudge, ARC_NUDGE_SLEW_RPS2 * dt_s);
            let slewed_omega =
                (nom_omega + slewed_nudge).clamp(-WAYPOINT_MAX_OMEGA_RPS, WAYPOINT_MAX_OMEGA_RPS);
            let (slewed_v_real, slewed_w_real) = realizable_arc_for_wheels(best_v, slewed_omega);
            let (applied_nudge, safe_omega) = if slewed_v_real > 1e-4
                && self
                    .check_arc_clearance(scan, age_s, best_v, slewed_omega, min_fwd)
                    .is_ok()
                && self
                    .check_arc_clearance(scan, age_s, slewed_v_real, slewed_w_real, min_fwd)
                    .is_ok()
            {
                (slewed_nudge, slewed_omega)
            } else {
                // Safety overrides slew: jump directly to the feasible avoidance arc.
                (desired_nudge, best_omega)
            };
            let speed_cap = (best_v < nom_v - 1e-3).then_some(best_v);
            let trace = (applied_nudge.abs() >= 0.03 || speed_cap.is_some()).then_some((
                nom_omega,
                best_v,
                best_margin,
            ));
            return Ok(ArcAvoidanceDecision {
                nudge_omega_rps: applied_nudge,
                speed_cap_mps: speed_cap,
                safe_target: Some((best_v, safe_omega)),
                active_trace: trace,
            });
        }

        // No feasible arc in the fan: fail safe immediately with exact nominal obstacle detail.
        match nom_check {
            Err(err) => Err(err),
            Ok(()) => Err((
                StopReason::ObstacleVeto,
                "no feasible avoidance arc in fan".to_owned(),
            )),
        }
    }

    fn check_arc_clearance(
        &self,
        scan: &LastLidarScan,
        age_s: f64,
        speed_mps: f64,
        omega_rps: f64,
        min_fwd_m: f64,
    ) -> Result<(), (StopReason, String)> {
        check_arc_clearance_for(
            scan,
            &self.virtual_obstacles,
            age_s,
            speed_mps,
            omega_rps,
            min_fwd_m,
        )
    }

    fn check_lidar_for_arc_detail(
        &self,
        now_ms: u64,
        speed_mps: f64,
        omega_rps: f64,
    ) -> Option<(StopReason, String)> {
        self.check_lidar_for_arc_detail_with_floor(
            now_ms,
            speed_mps,
            omega_rps,
            STOP_CLEARANCE_M + BRAKING_MARGIN_M,
            true,
        )
    }

    fn check_lidar_for_arc_detail_with_floor(
        &self,
        now_ms: u64,
        speed_mps: f64,
        omega_rps: f64,
        min_fwd_m: f64,
        enforce_default_veto: bool,
    ) -> Option<(StopReason, String)> {
        let Some(scan) = &self.last_lidar else {
            return Some((StopReason::StaleLidar, "no LiDAR scan yet".to_owned()));
        };
        let age_ms = now_ms.saturating_sub(scan.mono_ms);
        if age_ms > MAX_LIDAR_AGE_MS {
            return Some((
                StopReason::StaleLidar,
                format!("LiDAR scan stale ({age_ms} ms > {MAX_LIDAR_AGE_MS} ms)"),
            ));
        }
        let age_s = age_ms as f64 / 1000.0;
        check_arc_clearance_with_floor(
            scan,
            &self.virtual_obstacles,
            age_s,
            speed_mps,
            omega_rps,
            min_fwd_m,
            enforce_default_veto,
        )
        .err()
    }

    fn check_lidar_for_reverse_detail(
        &self,
        now_ms: u64,
        speed_mag_mps: f64,
    ) -> Option<(StopReason, String)> {
        check_final_reverse_cmd_clearance(
            self.last_lidar.as_ref(),
            &self.virtual_obstacles,
            &self.rear_drop_points,
            now_ms,
            speed_mag_mps,
        )
        .err()
    }

    fn halt_drive(&mut self, reason: StopReason, out: &mut SupervisorOutputs) {
        self.mode = Mode::Idle;
        self.cmd_left_mps = 0.0;
        self.cmd_right_mps = 0.0;
        self.last_stop_reason = Some(reason);
        let _ = self.effectiveness.finish_maneuver();
        out.uart_lines.push(ESP32_ZERO_CMD.to_owned());
    }

    fn begin_step_settle(&mut self, now_ms: u64, reason: StopReason, out: &mut SupervisorOutputs) {
        self.begin_step_settle_with_detail(now_ms, reason, None, out);
    }

    fn begin_step_settle_with_detail(
        &mut self,
        now_ms: u64,
        reason: StopReason,
        detail: Option<String>,
        out: &mut SupervisorOutputs,
    ) {
        self.cmd_left_mps = 0.0;
        self.cmd_right_mps = 0.0;
        self.last_stop_reason = Some(reason);
        if let Mode::Step(st) = &mut self.mode {
            // A settling step is no longer renewable, including after a stall.
            st.queue_lease_expires_ms = None;
            st.phase = StepPhase::Settling {
                reason,
                stopped_ms: now_ms,
                quiet_run: 0,
                quiet_ref_pos: None,
                last_zero_ms: now_ms,
            };
            let stop_tx_us = (now_ms * 1000).max(st.stop_request_us.unwrap_or(0));
            st.trace_events.push(json!({
                "us": stop_tx_us,
                "kind": "tx",
                "raw": ESP32_ZERO_CMD,
            }));
            st.trace_events.push(json!({
                "us": stop_tx_us,
                "kind": "stop",
                "raw": reason.as_str(),
            }));
            if let Some(msg) = detail {
                st.trace_events.push(json!({
                    "us": stop_tx_us,
                    "kind": "veto_detail",
                    "raw": msg,
                }));
                st.veto_detail = Some(msg);
            }
        }
        out.uart_lines.push(ESP32_ZERO_CMD.to_owned());
    }

    fn finish_step(&mut self, now_ms: u64, settled_at_rest: bool, out: &mut SupervisorOutputs) {
        let prev = std::mem::replace(&mut self.mode, Mode::Idle);
        let Mode::Step(st) = prev else { return };
        let reason = match st.phase {
            StepPhase::Settling { reason, .. } => reason,
            StepPhase::Driving => StopReason::OperatorStop,
        };
        let post_scan_hex = self.last_lidar.as_ref().map(|scan| hex_encode(&scan.raw));
        let effectiveness_events = self.effectiveness.finish_maneuver();
        let completed = CompletedStep {
            sensor_rig: self
                .last_lidar
                .as_ref()
                .map(|scan| scan.rig)
                .unwrap_or_default(),
            step_id: st.step_id,
            move_spec: st.mv.spec_string(),
            stop_reason: reason,
            settled_at_rest,
            drive_writes: st.drive_writes,
            duration_ms: now_ms.saturating_sub(st.started_ms),
            travel_cm: (st.progress_cm * 100.0).round() / 100.0,
            gyro_deg: (st.integrated_yaw_deg * 100.0).round() / 100.0,
            final_heading_error_deg: match &st.mv {
                StepMove::Path {
                    final_heading_deg: Some(target),
                    ..
                } => Some((wrap_deg(st.integrated_yaw_deg - target) * 100.0).round() / 100.0),
                _ => None,
            },
            slam_corrections: st.slam_corrections,
            nudge_ticks: st.nudge_ticks,
            path_splices: st.path_splices,
            veto_detail: st.veto_detail.clone(),
            replaced_by_step_id: None,
            replaced_by_move: None,
            effectiveness_events: effectiveness_events.clone(),
            pre_scan_hex: st.pre_scan_hex.clone(),
            post_scan_hex: post_scan_hex.clone(),
        };
        let (requested_distance_m, requested_speed_mps) = match &st.mv {
            StepMove::Forward {
                distance_m,
                speed_mps,
            } => (
                Some(*distance_m),
                Some(speed_mps.unwrap_or(STEP_LINEAR_CRUISE_MPS)),
            ),
            StepMove::Reverse {
                distance_m,
                speed_mps,
            } => (
                Some(*distance_m),
                Some(speed_mps.unwrap_or(STEP_REVERSE_CRUISE_MPS)),
            ),
            _ => (None, None),
        };
        self.last_trace = Some(json!({
            "move": completed.move_spec,
            "sensor_rig": completed.sensor_rig,
            "moused_version": env!("CARGO_PKG_VERSION"),
            "esp32_fw": st.esp32_fw,
            "requested_distance_m": requested_distance_m,
            "requested_speed_mps": requested_speed_mps,
            "final_heading_error_deg": completed.final_heading_error_deg,
            "enabled": true,
            "stop_reason": reason.as_str(),
            "slam_corrections": completed.slam_corrections,
            "nudge_ticks": completed.nudge_ticks,
            "path_splices": completed.path_splices,
            "veto_detail": completed.veto_detail,
            "effectiveness_policy": self.effectiveness.policy(),
            "effectiveness_events": effectiveness_events,
            "settled_at_rest": settled_at_rest,
            "paused_service": "none",
            "drive_writes": st.drive_writes,
            "pre_scan_hex": st.pre_scan_hex,
            "post_scan_hex": post_scan_hex,
            "events": st.trace_events,
        }));
        if self.recent_steps.len() >= MAX_RECENT_STEPS {
            self.recent_steps.pop_front();
        }
        self.recent_steps
            .push_back(StepHistoryEntry::from_completed(&completed));
        self.last_step = Some(completed.clone());
        out.completed_step = Some(completed);
    }
}

fn combined_arc_margin_detail_for(
    near_points: &[(f32, f32)],
    virtual_obstacles: &[(f32, f32)],
    v_mps: f64,
    omega_rps: f64,
    age_s: f64,
) -> Option<(f64, &'static str, f32, f32)> {
    let a = curved_arc_margin_detail(
        near_points,
        v_mps,
        omega_rps,
        age_s,
        MIN_ARC_LIDAR_RETURNS,
        false,
    )
    .map(|(m, x, y)| (m, "lidar", x, y));
    let b = curved_arc_margin_detail(virtual_obstacles, v_mps, omega_rps, age_s, 1, true)
        .map(|(m, x, y)| (m, "virtual", x, y));
    match (a, b) {
        (Some(x), Some(y)) => Some(if x.0 <= y.0 { x } else { y }),
        (Some(x), None) => Some(x),
        (None, Some(y)) => Some(y),
        (None, None) => None,
    }
}

const REAR_DROP_CORRIDOR_HALF_W_M: f64 = 0.16;
const REAR_DROP_ARC_MIN_MARGIN_M: f64 = 0.16;

fn check_rear_drop_veto(
    rear_drop_points: &[(f32, f32)],
    v_mps: f64,
    omega_rps: f64,
    age_s: f64,
) -> Result<(), (StopReason, String)> {
    // Confirmed 3-frame rear drop brinks inside Mouse's rear track corridor
    // immediately veto reverse motion even when chassis pitch shifts the floor
    // intersection brink slightly beyond the solid-obstacle reverse stop distance.
    for &(bx, by) in rear_drop_points {
        let x = f64::from(bx);
        let y = f64::from(by);
        if x.is_finite() && y.is_finite() && y < -0.05 && x.abs() <= REAR_DROP_CORRIDOR_HALF_W_M {
            return Err((
                StopReason::ObstacleVeto,
                format!("rear drop veto (confirmed drop brink at R={bx:+.3},F={by:+.3})"),
            ));
        }
    }
    if let Some((margin, ox, oy)) =
        curved_arc_margin_detail(rear_drop_points, v_mps, omega_rps, age_s, 1, true)
        && margin < REAR_DROP_ARC_MIN_MARGIN_M
    {
        return Err((
            StopReason::ObstacleVeto,
            format!(
                "rear drop arc veto (margin={margin:.3} m < {REAR_DROP_ARC_MIN_MARGIN_M:.3} m at R={ox:+.3},F={oy:+.3} v={v_mps:.2} w={omega_rps:+.2})"
            ),
        ));
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn check_reverse_clearance_for(
    scan: &LastLidarScan,
    virtual_obstacles: &[(f32, f32)],
    rear_drop_points: &[(f32, f32)],
    age_s: f64,
    v_mps: f64,
    omega_rps: f64,
    min_rear_m: f64,
    allow_original_blind_reverse: bool,
) -> Result<(), (StopReason, String)> {
    let speed_mag = v_mps.abs();
    let traveled = speed_mag * age_s;

    // 1. Confirmed rear drop brinks always veto reverse motion.
    check_rear_drop_veto(rear_drop_points, v_mps, omega_rps, age_s)?;

    // 2. Centered rig always requires complete rear LiDAR coverage; only explicit
    //    manual/roam reverse on the Original rig (masked gimbal mast) may waive
    //    rear sector completeness, while still enforcing all known hits below.
    let blind_original_exception = allow_original_blind_reverse && scan.rig.is_original();
    if !blind_original_exception && !scan.rear_clearance.rear_coverage_ok {
        return Err((
            StopReason::ObstacleVeto,
            "rear LiDAR coverage incomplete (masked or missing rear sector)".to_owned(),
        ));
    }

    // 3. Enforce known rear LiDAR hits independently of coverage completeness.
    if scan.rear_clearance.rear_reflex_veto
        || (!blind_original_exception && scan.rear_clearance.rear_clearance_m.is_none())
        || scan
            .rear_clearance
            .rear_clearance_m
            .is_some_and(|c| c - traveled < min_rear_m)
    {
        return Err((
            StopReason::ObstacleVeto,
            format!(
                "rear obstacle veto (rear_clearance={:?} m)",
                scan.rear_clearance.rear_clearance_m
            ),
        ));
    }

    // 4. Straight-back fused below-LiDAR rear obstacle clearance.
    if let Some(vr) = virtual_rear_clearance_m(virtual_obstacles)
        && vr - traveled < min_rear_m
    {
        return Err((
            StopReason::ObstacleVeto,
            format!("rear obstacle veto (virtual rear_clearance={vr:.3} m < {min_rear_m:.3} m)"),
        ));
    }

    // 5. Swept-chassis curved arc margin against both LiDAR and virtual obstacles
    //    (falling back to rotational pivot sweep when rounded wheels are nearly an in-place turn).
    if let Some((margin, source, ox, oy)) = combined_arc_margin_detail_for(
        &scan.near_points,
        virtual_obstacles,
        v_mps,
        omega_rps,
        age_s,
    ) && margin < CURVED_ARC_MIN_MARGIN_M
    {
        return Err((
            StopReason::ObstacleVeto,
            format!(
                "reverse obstacle veto ({source} margin={margin:.3} m < {CURVED_ARC_MIN_MARGIN_M:.3} m at R={ox:+.3},F={oy:+.3} v={v_mps:.2} w={omega_rps:+.2})"
            ),
        ));
    }
    if v_mps.abs() <= 0.01 && omega_rps.abs() > 0.02 {
        let sweep_deg = (omega_rps * (age_s.max(0.0) + CURVED_ARC_LOOKAHEAD_S)).to_degrees();
        check_pivot_clearance_for(scan, virtual_obstacles, sweep_deg)?;
    }
    Ok(())
}

fn check_drive_reverse_clearance(
    last_lidar: Option<&LastLidarScan>,
    virtual_obstacles: &[(f32, f32)],
    rear_drop_points: &[(f32, f32)],
    now_ms: u64,
    v_mps: f64,
    omega_rps: f64,
) -> Result<(), (StopReason, String)> {
    let Some(scan) = last_lidar else {
        return Err((StopReason::StaleLidar, "no LiDAR scan yet".to_owned()));
    };
    let age_ms = now_ms.saturating_sub(scan.mono_ms);
    if age_ms > MAX_LIDAR_AGE_MS {
        return Err((
            StopReason::StaleLidar,
            format!("LiDAR scan stale ({age_ms} ms > {MAX_LIDAR_AGE_MS} ms)"),
        ));
    }
    check_reverse_clearance_for(
        scan,
        virtual_obstacles,
        rear_drop_points,
        age_ms as f64 / 1000.0,
        v_mps,
        omega_rps,
        REVERSE_STOP_CLEARANCE_M + BRAKING_MARGIN_M,
        true,
    )
}

#[allow(clippy::too_many_arguments)]
fn check_final_reverse_wheel_cmd_clearance(
    last_lidar: Option<&LastLidarScan>,
    virtual_obstacles: &[(f32, f32)],
    rear_drop_points: &[(f32, f32)],
    now_ms: u64,
    v_cmd: f64,
    omega_cmd: f64,
    left: f64,
    right: f64,
    allow_original_blind_reverse: bool,
) -> Result<(), (StopReason, String)> {
    let Some(scan) = last_lidar else {
        return Err((StopReason::StaleLidar, "no LiDAR scan yet".to_owned()));
    };
    let age_ms = now_ms.saturating_sub(scan.mono_ms);
    if age_ms > MAX_LIDAR_AGE_MS {
        return Err((
            StopReason::StaleLidar,
            format!("LiDAR scan stale ({age_ms} ms > {MAX_LIDAR_AGE_MS} ms)"),
        ));
    }
    let age_s = age_ms as f64 / 1000.0;
    let min_rear_m = REVERSE_STOP_CLEARANCE_M + BRAKING_MARGIN_M;
    if v_cmd < 0.0 || omega_cmd.abs() > 1e-4 {
        check_reverse_clearance_for(
            scan,
            virtual_obstacles,
            rear_drop_points,
            age_s,
            v_cmd,
            omega_cmd,
            min_rear_m,
            allow_original_blind_reverse,
        )?;
    }
    let v_kin = 0.5 * (left + right);
    let omega_kin = (left - right) / EFFECTIVE_ARC_TRACK_WIDTH_M;
    if v_kin < -1e-4 || omega_kin.abs() > 1e-4 {
        check_reverse_clearance_for(
            scan,
            virtual_obstacles,
            rear_drop_points,
            age_s,
            v_kin,
            omega_kin,
            min_rear_m,
            allow_original_blind_reverse,
        )?;
    }
    Ok(())
}

fn check_final_reverse_cmd_clearance(
    last_lidar: Option<&LastLidarScan>,
    virtual_obstacles: &[(f32, f32)],
    rear_drop_points: &[(f32, f32)],
    now_ms: u64,
    speed_mag_mps: f64,
) -> Result<(), (StopReason, String)> {
    let Some(scan) = last_lidar else {
        return Err((StopReason::StaleLidar, "no LiDAR scan yet".to_owned()));
    };
    let age_ms = now_ms.saturating_sub(scan.mono_ms);
    if age_ms > MAX_LIDAR_AGE_MS {
        return Err((
            StopReason::StaleLidar,
            format!("LiDAR scan stale ({age_ms} ms > {MAX_LIDAR_AGE_MS} ms)"),
        ));
    }
    check_reverse_clearance_for(
        scan,
        virtual_obstacles,
        rear_drop_points,
        age_ms as f64 / 1000.0,
        -speed_mag_mps.abs(),
        0.0,
        REVERSE_STOP_CLEARANCE_M + BRAKING_MARGIN_M,
        false,
    )
}

/// Forward swept-bumper clearance (metres from the nominal `y = +0.058 m` front
/// reference) to any fused below-LiDAR obstacle (`virtual_obstacles`) strictly
/// ahead of the front bumper (`y > 0.11 m`) inside Mouse's straight-ahead
/// chassis corridor (`|x| <= 0.125 m`).
fn virtual_front_clearance_m(virtual_obstacles: &[(f32, f32)]) -> Option<f64> {
    const FRONT_REF_Y_M: f64 = 0.058;
    const FRONT_BUMPER_Y_M: f64 = 0.11;
    const FRONT_CORRIDOR_HALF_W_M: f64 = 0.125;
    let mut min_r: Option<f64> = None;
    for &(bx, by) in virtual_obstacles {
        let x = f64::from(bx);
        let y = f64::from(by);
        if !x.is_finite()
            || !y.is_finite()
            || y <= FRONT_BUMPER_Y_M
            || x.abs() > FRONT_CORRIDOR_HALF_W_M
        {
            continue;
        }
        let sy = (y - FRONT_REF_Y_M).max(0.0);
        let r = x.hypot(sy);
        min_r = Some(match min_r {
            Some(cur) => cur.min(r),
            None => r,
        });
    }
    min_r
}

/// Rear swept-bumper clearance (metres from the chassis center `y = 0`) to any
/// fused below-LiDAR obstacle (`virtual_obstacles`) strictly behind the rear
/// bumper (`y < -0.10 m`) inside Mouse's straight-back chassis corridor
/// (`|x| <= 0.125 m`).
fn virtual_rear_clearance_m(virtual_obstacles: &[(f32, f32)]) -> Option<f64> {
    const REAR_BUMPER_Y_M: f64 = 0.10;
    const REAR_CORRIDOR_HALF_W_M: f64 = 0.125;
    let mut min_r: Option<f64> = None;
    for &(bx, by) in virtual_obstacles {
        let x = f64::from(bx);
        let y = f64::from(by);
        if !x.is_finite()
            || !y.is_finite()
            || y >= -REAR_BUMPER_Y_M
            || x.abs() > REAR_CORRIDOR_HALF_W_M
        {
            continue;
        }
        let r = x.hypot(-y);
        min_r = Some(match min_r {
            Some(cur) => cur.min(r),
            None => r,
        });
    }
    min_r
}

fn fused_front_clearance_m(
    lidar_clearance_m: Option<f64>,
    virtual_obstacles: &[(f32, f32)],
) -> Option<f64> {
    match (
        lidar_clearance_m,
        virtual_front_clearance_m(virtual_obstacles),
    ) {
        (Some(a), Some(b)) => Some(a.min(b)),
        (Some(a), None) => Some(a),
        (None, Some(b)) => Some(b),
        (None, None) => None,
    }
}

fn classify_forward_veto_blocker(
    msg: &str,
    lidar_clearance_m: Option<f64>,
    virtual_obstacles: &[(f32, f32)],
) -> &'static str {
    if msg.contains("coverage") || msg.contains("blind") {
        "blind"
    } else if msg.contains("virtual") {
        "low_tof"
    } else if msg.contains("arc") || msg.contains("margin") {
        "arc"
    } else if let Some(virt) = virtual_front_clearance_m(virtual_obstacles)
        && lidar_clearance_m.is_none_or(|lidar| virt + 1e-3 < lidar)
    {
        "low_tof"
    } else {
        "lidar"
    }
}

fn soft_wall_scale_and_blocker_for(
    scan: &LastLidarScan,
    virtual_obstacles: &[(f32, f32)],
    age_s: f64,
    speed_mps: f64,
    omega_rps: f64,
) -> (f64, Option<&'static str>) {
    let traveled = speed_mps.max(0.0) * age_s;
    let turning = omega_rps.abs() >= CURVED_ARC_OMEGA_THRESHOLD_RPS;
    let hard_floor = if !turning {
        SOFT_WALL_HARD_STOP_M
    } else {
        CURVED_EMERGENCY_FRONT_M
    };
    let soft_start = if !turning {
        SOFT_WALL_START_M
    } else {
        SOFT_WALL_CURVED_FRONT_START_M
    };
    let lidar_fwd = scan.clearance.forward_clearance_m;
    let virt_fwd = virtual_front_clearance_m(virtual_obstacles);
    let front_scale = if !scan.clearance.forward_coverage_ok {
        0.0
    } else if let Some(clr) = fused_front_clearance_m(lidar_fwd, virtual_obstacles) {
        let eff = clr - traveled;
        if eff <= hard_floor {
            0.0
        } else if eff >= soft_start {
            1.0
        } else {
            ((eff - hard_floor) / (soft_start - hard_floor))
                .clamp(0.0, 1.0)
                .sqrt()
        }
    } else {
        0.0
    };
    let v_arc = speed_mps * front_scale;
    let arc_scale = if v_arc <= 1e-4 {
        0.0
    } else if let Some((margin, _, _, _)) = combined_arc_margin_detail_for(
        &scan.near_points,
        virtual_obstacles,
        v_arc,
        omega_rps,
        age_s,
    ) {
        if margin <= CURVED_ARC_MIN_MARGIN_M {
            0.0
        } else if margin >= SOFT_WALL_ARC_START_M {
            1.0
        } else {
            ((margin - CURVED_ARC_MIN_MARGIN_M) / (SOFT_WALL_ARC_START_M - CURVED_ARC_MIN_MARGIN_M))
                .clamp(0.0, 1.0)
                .sqrt()
        }
    } else {
        1.0
    };
    let scale = front_scale.min(arc_scale);
    let blocker = if !scan.clearance.forward_coverage_ok {
        Some("blind")
    } else if scale >= 0.999 {
        None
    } else if front_scale <= arc_scale {
        if let Some(virt) = virt_fwd
            && lidar_fwd.is_none_or(|lidar| virt + 1e-3 < lidar)
        {
            Some("low_tof")
        } else {
            Some("lidar")
        }
    } else {
        Some("arc")
    };
    (scale, blocker)
}

fn check_arc_clearance_for(
    scan: &LastLidarScan,
    virtual_obstacles: &[(f32, f32)],
    age_s: f64,
    speed_mps: f64,
    omega_rps: f64,
    min_fwd_m: f64,
) -> Result<(), (StopReason, String)> {
    check_arc_clearance_with_floor(
        scan,
        virtual_obstacles,
        age_s,
        speed_mps,
        omega_rps,
        min_fwd_m,
        true,
    )
}

fn check_arc_clearance_with_floor(
    scan: &LastLidarScan,
    virtual_obstacles: &[(f32, f32)],
    age_s: f64,
    speed_mps: f64,
    omega_rps: f64,
    min_fwd_m: f64,
    enforce_default_veto: bool,
) -> Result<(), (StopReason, String)> {
    if !scan.clearance.forward_coverage_ok {
        return Err((
            StopReason::ObstacleVeto,
            "forward LiDAR coverage incomplete".to_owned(),
        ));
    }
    let traveled = speed_mps.max(0.0) * age_s;
    if omega_rps.abs() < CURVED_ARC_OMEGA_THRESHOLD_RPS {
        if (enforce_default_veto && scan.clearance.reflex_veto)
            || scan
                .clearance
                .forward_clearance_m
                .is_none_or(|c| c - traveled < min_fwd_m)
        {
            return Err((
                StopReason::ObstacleVeto,
                format!(
                    "forward obstacle veto (clearance={:?} m)",
                    scan.clearance.forward_clearance_m
                ),
            ));
        }
    } else if scan
        .clearance
        .forward_clearance_m
        .is_none_or(|c| c - traveled < CURVED_EMERGENCY_FRONT_M)
    {
        return Err((
            StopReason::ObstacleVeto,
            format!(
                "emergency front obstacle veto while curving (clearance={:?} m)",
                scan.clearance.forward_clearance_m
            ),
        ));
    }
    if let Some((margin, source, ox, oy)) = combined_arc_margin_detail_for(
        &scan.near_points,
        virtual_obstacles,
        speed_mps,
        omega_rps,
        age_s,
    ) && margin < CURVED_ARC_MIN_MARGIN_M
    {
        return Err((
            StopReason::ObstacleVeto,
            format!(
                "curved arc obstacle veto ({source} margin={margin:.3} m < {CURVED_ARC_MIN_MARGIN_M:.3} m at R={ox:+.3},F={oy:+.3} v={speed_mps:.2} w={omega_rps:+.2})"
            ),
        ));
    }
    Ok(())
}

/// Final pre-transmission safety gate: verifies BOTH the post-slew `(v_cmd, omega_cmd)` AND the
/// exact kinematic `(v_kin, omega_kin)` implied by the final rounded wheel speeds `(left, right)`.
fn check_final_wheel_cmd_clearance(
    last_lidar: Option<&LastLidarScan>,
    virtual_obstacles: &[(f32, f32)],
    now_ms: u64,
    v_cmd: f64,
    omega_cmd: f64,
    left: f64,
    right: f64,
) -> Result<(), (StopReason, String)> {
    check_final_wheel_cmd_clearance_with_floor(
        last_lidar,
        virtual_obstacles,
        now_ms,
        v_cmd,
        omega_cmd,
        left,
        right,
        STOP_CLEARANCE_M + BRAKING_MARGIN_M,
        true,
    )
}

#[allow(clippy::too_many_arguments)]
fn check_final_wheel_cmd_clearance_with_floor(
    last_lidar: Option<&LastLidarScan>,
    virtual_obstacles: &[(f32, f32)],
    now_ms: u64,
    v_cmd: f64,
    omega_cmd: f64,
    left: f64,
    right: f64,
    min_fwd: f64,
    enforce_default_veto: bool,
) -> Result<(), (StopReason, String)> {
    let Some(scan) = last_lidar else {
        return Err((StopReason::StaleLidar, "no LiDAR scan yet".to_owned()));
    };
    let age_ms = now_ms.saturating_sub(scan.mono_ms);
    if age_ms > MAX_LIDAR_AGE_MS {
        return Err((
            StopReason::StaleLidar,
            format!("LiDAR scan stale ({age_ms} ms > {MAX_LIDAR_AGE_MS} ms)"),
        ));
    }
    let age_s = age_ms as f64 / 1000.0;
    if v_cmd > 0.0 {
        check_arc_clearance_with_floor(
            scan,
            virtual_obstacles,
            age_s,
            v_cmd,
            omega_cmd,
            min_fwd,
            enforce_default_veto,
        )?;
    }
    let v_kin = 0.5 * (left + right);
    let omega_kin = (left - right) / EFFECTIVE_ARC_TRACK_WIDTH_M;
    if v_kin > 1e-4 {
        check_arc_clearance_with_floor(
            scan,
            virtual_obstacles,
            age_s,
            v_kin,
            omega_kin,
            min_fwd,
            enforce_default_veto,
        )?;
    }
    Ok(())
}

fn wrap_deg(mut deg: f64) -> f64 {
    while deg > 180.0 {
        deg -= 360.0;
    }
    while deg < -180.0 {
        deg += 360.0;
    }
    deg
}

fn path_remaining_distance_m(
    waypoints: &[(f64, f64)],
    path_idx: usize,
    local_x_m: f64,
    local_y_m: f64,
) -> f64 {
    if path_idx >= waypoints.len() {
        return 0.0;
    }
    let mut prev = (local_x_m, local_y_m);
    let mut total = 0.0;
    for &wp in &waypoints[path_idx..] {
        total += (wp.0 - prev.0).hypot(wp.1 - prev.1);
        prev = wp;
    }
    total
}

fn advance_blended_path_index(
    waypoints: &[(f64, f64)],
    local_x_m: f64,
    local_y_m: f64,
    allow_nudge_bypass: bool,
    path_idx: &mut usize,
) {
    let max_pass_lat_m = if allow_nudge_bypass { 0.28 } else { 0.12 };
    while *path_idx + 1 < waypoints.len() {
        let wp = waypoints[*path_idx];
        let prev = if *path_idx == 0 {
            (0.0, 0.0)
        } else {
            waypoints[*path_idx - 1]
        };
        let dist_wp = (wp.0 - local_x_m).hypot(wp.1 - local_y_m);
        let seg_x = wp.0 - prev.0;
        let seg_y = wp.1 - prev.1;
        let seg_len = seg_x.hypot(seg_y).max(1e-4);
        let along = ((local_x_m - wp.0) * seg_x + (local_y_m - wp.1) * seg_y) / seg_len;
        let passed = along >= -0.01 && dist_wp <= max_pass_lat_m;
        if dist_wp <= PATH_BLEND_RADIUS_M || passed {
            *path_idx += 1;
        } else {
            break;
        }
    }
}

/// Peak discrete Menger curvature (`rad/m`) over the next `PATH_CURVATURE_PREVIEW_M` of polyline,
/// used to shorten lookahead on tight lobes and preview upcoming corners before reaching them.
fn path_upcoming_curvature(
    waypoints: &[(f64, f64)],
    path_idx: usize,
    local_x_m: f64,
    local_y_m: f64,
) -> f64 {
    if waypoints.len() < 2 {
        return 0.0;
    }
    let start_idx = path_idx.min(waypoints.len() - 1);
    let mut prev = if start_idx == 0 {
        (0.0, 0.0)
    } else {
        waypoints[start_idx - 1]
    };
    let mut cur = waypoints[start_idx];
    let mut dist_ahead = (cur.0 - local_x_m).hypot(cur.1 - local_y_m);
    let mut max_kappa = 0.0_f64;

    for next in &waypoints[start_idx + 1..] {
        let ux = cur.0 - prev.0;
        let uy = cur.1 - prev.1;
        let vx = next.0 - cur.0;
        let vy = next.1 - cur.1;
        let wx = next.0 - prev.0;
        let wy = next.1 - prev.1;
        let lu = ux.hypot(uy);
        let lv = vx.hypot(vy);
        let lw = wx.hypot(wy);
        if lu > 1e-3 && lv > 1e-3 && lw > 1e-3 {
            let cross = (ux * vy - uy * vx).abs();
            let kappa = (2.0 * cross) / (lu * lv * lw);
            max_kappa = max_kappa.max(kappa);
        }
        if dist_ahead >= PATH_CURVATURE_PREVIEW_M {
            break;
        }
        dist_ahead += lv;
        prev = cur;
        cur = *next;
    }
    max_kappa.min(12.0)
}

/// Multi-segment polyline lookahead point `lookahead_m` ahead along `waypoints[path_idx..]`.
fn path_lookahead_point(
    waypoints: &[(f64, f64)],
    path_idx: usize,
    local_x_m: f64,
    local_y_m: f64,
    lookahead_m: f64,
) -> (f64, f64) {
    let mut idx = path_idx.min(waypoints.len() - 1);
    let active_wp = waypoints[idx];
    let mut cur = active_wp;
    let rem_cur = (cur.0 - local_x_m).hypot(cur.1 - local_y_m);
    if rem_cur >= lookahead_m || idx + 1 >= waypoints.len() {
        return cur;
    }
    let mut extra = lookahead_m - rem_cur;
    let mut candidate = cur;
    while idx + 1 < waypoints.len() {
        let next = waypoints[idx + 1];
        let seg_x = next.0 - cur.0;
        let seg_y = next.1 - cur.1;
        let seg_len = seg_x.hypot(seg_y).max(1e-4);
        if extra <= seg_len {
            let t = (extra / seg_len).clamp(0.0, 1.0);
            candidate = (cur.0 + t * seg_x, cur.1 + t * seg_y);
            break;
        }
        extra -= seg_len;
        cur = next;
        candidate = cur;
        idx += 1;
    }
    // If a non-final reversing polyline folds its lookahead back within arrival radius of the
    // rover, fall back to the active unvisited waypoint so alignment pivots and clearance checks
    // engage immediately instead of emitting forward commands.
    if (candidate.0 - local_x_m).hypot(candidate.1 - local_y_m) <= WAYPOINT_ARRIVE_RADIUS_M {
        active_wp
    } else {
        candidate
    }
}

/// Blend out the bearing to the point as the final approach gets short.
/// In the goal frame, a positive lateral error needs a clockwise turn.
/// All output still passes through the normal speed, yaw slew and wheel limits.
fn finish_curvature(
    goal_dx: f64,
    goal_dy: f64,
    yaw_deg: f64,
    target_deg: f64,
    pursuit: f64,
) -> f64 {
    let (s, c) = target_deg.to_radians().sin_cos();
    let along = goal_dx * c + goal_dy * s;
    let right = goal_dy * c - goal_dx * s;
    if along <= 0.0 || along >= 0.30 {
        return pursuit;
    }
    // On the last 30 cm, blend over 8 cm. From 18 cm to the arrival
    // radius, smoothly remove lateral correction to leave the desired yaw.
    let blend = ((0.30 - along) / 0.08).clamp(0.0, 1.0);
    let fade =
        ((along - WAYPOINT_ARRIVE_RADIUS_M) / (0.18 - WAYPOINT_ARRIVE_RADIUS_M)).clamp(0.0, 1.0);
    let offset = (right.atan2(along.max(0.18)) * fade).clamp(-0.8, 0.8);
    let error = (target_deg - yaw_deg).to_radians() + offset;
    let desired = (28.0 * error.sin()).clamp(-8.0, 8.0);
    pursuit + blend * (desired - pursuit)
}

fn compute_step_speeds(st: &mut ActiveStep, dt_s: f64) -> (f64, f64) {
    let (left, right) = match &st.mv {
        StepMove::Forward { speed_mps, .. } => {
            let cruise = speed_mps.unwrap_or(STEP_LINEAR_CRUISE_MPS);
            let floor = STEP_LINEAR_APPROACH_MIN_MPS.min(cruise);
            let rem_m = (st.mv.target_arc_cm() - st.progress_cm).max(0.0) / 100.0;
            let brake_dist_m = (rem_m - FORWARD_BRAKE_LAG_M).max(0.0);
            let decel_cap = (floor * floor + 2.0 * FORWARD_DECEL_MPS2 * brake_dist_m).sqrt();
            let target_base = cruise.min(decel_cap).max(floor);
            // Smooth acceleration ramp up on launch, immediate kinematic deceleration taper near target.
            st.cur_linear_mps = if target_base > st.cur_linear_mps {
                ramp_toward(st.cur_linear_mps, target_base, MAX_LINEAR_ACCEL_MPS2 * dt_s)
            } else {
                target_base
            };
            let raw_trim = (-FORWARD_YAW_KP * st.integrated_yaw_deg
                - FORWARD_YAW_KD * st.last_yaw_rate_dps)
                .clamp(-FORWARD_YAW_TRIM_MAX_MPS, FORWARD_YAW_TRIM_MAX_MPS);
            st.cur_trim_mps = ramp_toward(st.cur_trim_mps, raw_trim, MAX_TRIM_SLEW_MPS2 * dt_s);
            (
                (st.cur_linear_mps + st.cur_trim_mps).clamp(0.01, MAX_WHEEL_MPS),
                (st.cur_linear_mps - st.cur_trim_mps).clamp(0.01, MAX_WHEEL_MPS),
            )
        }
        StepMove::Reverse { speed_mps, .. } => {
            let cruise = speed_mps.unwrap_or(STEP_REVERSE_CRUISE_MPS);
            let floor = MIN_REVERSE_SPEED_MPS.min(cruise);
            let rem_m = (st.mv.target_arc_cm() - st.progress_cm).max(0.0) / 100.0;
            let brake_dist_m = (rem_m - FORWARD_BRAKE_LAG_M).max(0.0);
            let decel_cap = (floor * floor + 2.0 * FORWARD_DECEL_MPS2 * brake_dist_m).sqrt();
            let target_base = cruise.min(decel_cap).max(floor);
            st.cur_linear_mps = if target_base > st.cur_linear_mps {
                ramp_toward(st.cur_linear_mps, target_base, MAX_LINEAR_ACCEL_MPS2 * dt_s)
            } else {
                target_base
            };
            let raw_trim = (-FORWARD_YAW_KP * st.integrated_yaw_deg
                - FORWARD_YAW_KD * st.last_yaw_rate_dps)
                .clamp(-FORWARD_YAW_TRIM_MAX_MPS, FORWARD_YAW_TRIM_MAX_MPS);
            st.cur_trim_mps = ramp_toward(st.cur_trim_mps, raw_trim, MAX_TRIM_SLEW_MPS2 * dt_s);
            (
                (-st.cur_linear_mps + st.cur_trim_mps).clamp(-MAX_WHEEL_MPS, -0.01),
                (-st.cur_linear_mps - st.cur_trim_mps).clamp(-MAX_WHEEL_MPS, -0.01),
            )
        }
        StepMove::Pivot { angle_deg } => {
            let angle_deg = *angle_deg;
            let sign = if angle_deg >= 0.0 { 1.0 } else { -1.0 };
            let turned_deg = sign * st.integrated_yaw_deg;
            let rem_deg = (angle_deg.abs() - turned_deg).max(0.0);
            let target_mag = if turned_deg < 2.0 {
                STEP_PIVOT_CRUISE_MPS
            } else {
                let decel = (rem_deg / 24.0).clamp(0.0, 1.0);
                STEP_PIVOT_MIN_MPS + (STEP_PIVOT_CRUISE_MPS - STEP_PIVOT_MIN_MPS) * decel
            };
            st.cur_pivot_mps = if target_mag > st.cur_pivot_mps {
                ramp_toward(st.cur_pivot_mps, target_mag, MAX_PIVOT_ACCEL_MPS2 * dt_s)
            } else {
                target_mag
            };
            (sign * st.cur_pivot_mps, -sign * st.cur_pivot_mps)
        }
        StepMove::Waypoint { dx_m, dy_m } => {
            let gx = *dx_m - st.local_x_m;
            let gy = *dy_m - st.local_y_m;
            let rem_m = gx.hypot(gy);
            let err_deg = wrap_deg(gy.atan2(gx).to_degrees() - st.integrated_yaw_deg);

            // Hysteresis between in-place alignment (for targets behind Mouse) and rolling arc.
            let min_align_dist = if st.final_goal_approached {
                WAYPOINT_PASS_RADIUS_M
            } else {
                WAYPOINT_ARRIVE_RADIUS_M
            };
            if st.waypoint_aligning {
                if err_deg.abs() <= st.align_exit_deg {
                    st.waypoint_aligning = false;
                    st.align_exit_deg = WAYPOINT_PIVOT_EXIT_DEG;
                }
            } else if err_deg.abs() > WAYPOINT_PIVOT_ENTER_DEG && rem_m > min_align_dist {
                st.waypoint_aligning = true;
            }

            if st.waypoint_aligning {
                st.yaw_ctrl.reset();
                st.cur_linear_mps =
                    ramp_toward(st.cur_linear_mps, 0.0, MAX_LINEAR_ACCEL_MPS2 * 1.5 * dt_s);
                let sign = if err_deg >= 0.0 { 1.0 } else { -1.0 };
                let decel = (err_deg.abs() / 35.0).clamp(0.0, 1.0);
                let target_mag =
                    STEP_PIVOT_MIN_MPS + (STEP_PIVOT_CRUISE_MPS - STEP_PIVOT_MIN_MPS) * decel;
                st.cur_pivot_mps =
                    ramp_toward(st.cur_pivot_mps, target_mag, MAX_PIVOT_ACCEL_MPS2 * dt_s);
                (sign * st.cur_pivot_mps, -sign * st.cur_pivot_mps)
            } else {
                // Smooth pure-pursuit rolling arc closed on live gyro yaw rate via YawRateController.
                let decel = (rem_m / WAYPOINT_DECEL_DIST_M).clamp(0.0, 1.0);
                let align = err_deg.to_radians().cos().clamp(0.30, 1.0);
                let target_v =
                    (WAYPOINT_MIN_MPS + (WAYPOINT_CRUISE_MPS - WAYPOINT_MIN_MPS) * decel) * align;
                let target_v = st
                    .nudge_speed_cap_mps
                    .map_or(target_v, |cap| target_v.min(cap))
                    .clamp(WAYPOINT_MIN_MPS, WAYPOINT_CRUISE_MPS);
                st.cur_linear_mps = if target_v > st.cur_linear_mps {
                    ramp_toward(st.cur_linear_mps, target_v, MAX_LINEAR_ACCEL_MPS2 * dt_s)
                } else {
                    target_v
                };
                let lookahead = rem_m.max(0.18);
                let curvature = 2.0 * err_deg.to_radians().sin() / lookahead;
                let nom_omega = (st.cur_linear_mps * curvature)
                    .clamp(-WAYPOINT_MAX_OMEGA_RPS, WAYPOINT_MAX_OMEGA_RPS);
                let target_omega = (nom_omega + st.nudge_omega_rps)
                    .clamp(-WAYPOINT_MAX_OMEGA_RPS, WAYPOINT_MAX_OMEGA_RPS);
                let omega_slew = if st.nudge_omega_rps.abs() >= 0.03 {
                    WAYPOINT_OMEGA_ACCEL_RPS2.max(6.0)
                } else {
                    WAYPOINT_OMEGA_ACCEL_RPS2
                };
                st.cur_omega_rps = ramp_toward(st.cur_omega_rps, target_omega, omega_slew * dt_s);
                let meas_omega_rps = st.last_yaw_rate_dps.to_radians();
                st.yaw_ctrl
                    .compute(st.cur_linear_mps, st.cur_omega_rps, meas_omega_rps, dt_s)
            }
        }
        StepMove::Path {
            waypoints,
            final_heading_deg,
        } => {
            let nom = compute_path_nominal_state(
                waypoints,
                *final_heading_deg,
                st.path_idx,
                st.local_x_m,
                st.local_y_m,
                st.integrated_yaw_deg,
                st.nudge_ticks > 0,
            );
            st.path_idx = nom.idx;
            let err_deg = nom.err_deg;
            let look_dist = nom.look_dist_m;
            let min_align_dist = if st.final_goal_approached {
                WAYPOINT_PASS_RADIUS_M
            } else {
                WAYPOINT_ARRIVE_RADIUS_M
            };
            if st.waypoint_aligning {
                if err_deg.abs() <= st.align_exit_deg {
                    st.waypoint_aligning = false;
                    st.align_exit_deg = WAYPOINT_PIVOT_EXIT_DEG;
                }
            } else if err_deg.abs() > PATH_PIVOT_ENTER_DEG && look_dist > min_align_dist {
                st.waypoint_aligning = true;
            }

            if st.waypoint_aligning {
                st.yaw_ctrl.reset();
                st.cur_linear_mps =
                    ramp_toward(st.cur_linear_mps, 0.0, MAX_LINEAR_ACCEL_MPS2 * 1.5 * dt_s);
                let sign = if err_deg >= 0.0 { 1.0 } else { -1.0 };
                let decel = (err_deg.abs() / 35.0).clamp(0.0, 1.0);
                let target_mag =
                    STEP_PIVOT_MIN_MPS + (STEP_PIVOT_CRUISE_MPS - STEP_PIVOT_MIN_MPS) * decel;
                st.cur_pivot_mps =
                    ramp_toward(st.cur_pivot_mps, target_mag, MAX_PIVOT_ACCEL_MPS2 * dt_s);
                (sign * st.cur_pivot_mps, -sign * st.cur_pivot_mps)
            } else {
                let curvature = nom.curvature;
                let target_v = nom.nom_v_mps;
                let target_v = st
                    .nudge_speed_cap_mps
                    .map_or(target_v, |cap| target_v.min(cap))
                    .clamp(WAYPOINT_MIN_MPS, WAYPOINT_CRUISE_MPS);
                st.cur_linear_mps = if target_v > st.cur_linear_mps {
                    ramp_toward(st.cur_linear_mps, target_v, MAX_LINEAR_ACCEL_MPS2 * dt_s)
                } else {
                    target_v
                };
                let nom_omega = (st.cur_linear_mps * curvature)
                    .clamp(-WAYPOINT_MAX_OMEGA_RPS, WAYPOINT_MAX_OMEGA_RPS);
                let target_omega = (nom_omega + st.nudge_omega_rps)
                    .clamp(-WAYPOINT_MAX_OMEGA_RPS, WAYPOINT_MAX_OMEGA_RPS);
                let omega_slew = if st.nudge_omega_rps.abs() >= 0.03 {
                    WAYPOINT_OMEGA_ACCEL_RPS2.max(6.0)
                } else {
                    WAYPOINT_OMEGA_ACCEL_RPS2
                };
                st.cur_omega_rps = ramp_toward(st.cur_omega_rps, target_omega, omega_slew * dt_s);
                let meas_omega_rps = st.last_yaw_rate_dps.to_radians();
                st.yaw_ctrl
                    .compute(st.cur_linear_mps, st.cur_omega_rps, meas_omega_rps, dt_s)
            }
        }
    };
    (round_5mmps(left), round_5mmps(right))
}

struct PathNominalState {
    idx: usize,
    curvature: f64,
    err_deg: f64,
    look_dist_m: f64,
    nom_v_mps: f64,
    nom_omega_rps: f64,
}

/// Shared pure evaluation of blended polyline progress, adaptive lookahead, heading error,
/// and nominal pure-pursuit velocity `(v, omega)` used by both live execution and splice admission.
fn compute_path_nominal_state(
    waypoints: &[(f64, f64)],
    final_heading_deg: Option<f64>,
    path_idx: usize,
    local_x_m: f64,
    local_y_m: f64,
    yaw_deg: f64,
    allow_nudge_bypass: bool,
) -> PathNominalState {
    let mut idx = path_idx.min(waypoints.len().saturating_sub(1));
    advance_blended_path_index(
        waypoints,
        local_x_m,
        local_y_m,
        allow_nudge_bypass,
        &mut idx,
    );
    let final_leg = idx + 1 >= waypoints.len();
    let kappa_preview = path_upcoming_curvature(waypoints, idx, local_x_m, local_y_m);
    let lookahead_m = (PATH_LOOKAHEAD_MAX_M / (1.0 + 0.09 * kappa_preview))
        .clamp(PATH_LOOKAHEAD_MIN_M, PATH_LOOKAHEAD_MAX_M);
    let (tx, ty) = path_lookahead_point(waypoints, idx, local_x_m, local_y_m, lookahead_m);
    let gx = tx - local_x_m;
    let gy = ty - local_y_m;
    let look_dist_m = gx.hypot(gy);
    let err_deg = wrap_deg(gy.atan2(gx).to_degrees() - yaw_deg);
    let lookahead = look_dist_m.max(0.11);
    let pursuit = 2.0 * err_deg.to_radians().sin() / lookahead;
    let curvature = match final_heading_deg {
        Some(target) if final_leg => finish_curvature(gx, gy, yaw_deg, target, pursuit),
        _ => pursuit,
    };
    let kappa_eff = curvature.abs().max(kappa_preview);
    let curve_v = if kappa_eff > 0.25 {
        (PATH_CURVE_OMEGA_BUDGET_RPS / kappa_eff).clamp(WAYPOINT_MIN_MPS, WAYPOINT_CRUISE_MPS)
    } else {
        WAYPOINT_CRUISE_MPS
    };
    let excess_err_rad = (err_deg.abs() - 25.0).max(0.0).to_radians();
    let align = excess_err_rad.cos().clamp(0.45, 1.0);
    let v = if final_leg {
        let &(fx, fy) = waypoints.last().unwrap();
        let rem_final = (fx - local_x_m).hypot(fy - local_y_m);
        let decel = (rem_final / WAYPOINT_DECEL_DIST_M).clamp(0.0, 1.0);
        let goal_cap = WAYPOINT_MIN_MPS + (WAYPOINT_CRUISE_MPS - WAYPOINT_MIN_MPS) * decel;
        curve_v.min(goal_cap) * align
    } else {
        curve_v * align
    };
    let nom_v_mps = v.clamp(WAYPOINT_MIN_MPS, WAYPOINT_CRUISE_MPS);
    let nom_omega_rps =
        (nom_v_mps * curvature).clamp(-WAYPOINT_MAX_OMEGA_RPS, WAYPOINT_MAX_OMEGA_RPS);
    PathNominalState {
        idx,
        curvature,
        err_deg,
        look_dist_m,
        nom_v_mps,
        nom_omega_rps,
    }
}

/// Heading error (`deg`) toward the active target/lookahead point for `Waypoint`/`Path` steps.
fn curved_step_align_err_deg(st: &ActiveStep) -> Option<f64> {
    match &st.mv {
        StepMove::Waypoint { dx_m, dy_m } => {
            let gx = dx_m - st.local_x_m;
            let gy = dy_m - st.local_y_m;
            Some(wrap_deg(gy.atan2(gx).to_degrees() - st.integrated_yaw_deg))
        }
        StepMove::Path {
            waypoints,
            final_heading_deg,
        } => Some(
            compute_path_nominal_state(
                waypoints,
                *final_heading_deg,
                st.path_idx,
                st.local_x_m,
                st.local_y_m,
                st.integrated_yaw_deg,
                st.nudge_ticks > 0,
            )
            .err_deg,
        ),
        _ => None,
    }
}

/// Pure read-only nominal `(v_mps, omega_rps)` target for an active `Waypoint` or `Path` step,
/// used by the arc-fan obstacle nudger before emitting each 20 Hz command.
fn nominal_curved_targets(st: &ActiveStep) -> (f64, f64) {
    match &st.mv {
        StepMove::Waypoint { dx_m, dy_m } => {
            let gx = dx_m - st.local_x_m;
            let gy = dy_m - st.local_y_m;
            let rem_m = gx.hypot(gy);
            let err_deg = wrap_deg(gy.atan2(gx).to_degrees() - st.integrated_yaw_deg);
            let decel = (rem_m / WAYPOINT_DECEL_DIST_M).clamp(0.0, 1.0);
            let align = err_deg.to_radians().cos().clamp(0.30, 1.0);
            let v = ((WAYPOINT_MIN_MPS + (WAYPOINT_CRUISE_MPS - WAYPOINT_MIN_MPS) * decel) * align)
                .clamp(WAYPOINT_MIN_MPS, WAYPOINT_CRUISE_MPS);
            let lookahead = rem_m.max(0.18);
            let curvature = 2.0 * err_deg.to_radians().sin() / lookahead;
            let omega = (v * curvature).clamp(-WAYPOINT_MAX_OMEGA_RPS, WAYPOINT_MAX_OMEGA_RPS);
            (v, omega)
        }
        StepMove::Path {
            waypoints,
            final_heading_deg,
        } => {
            let nom = compute_path_nominal_state(
                waypoints,
                *final_heading_deg,
                st.path_idx,
                st.local_x_m,
                st.local_y_m,
                st.integrated_yaw_deg,
                st.nudge_ticks > 0,
            );
            (nom.nom_v_mps, nom.nom_omega_rps)
        }
        _ => (st.cur_linear_mps, st.cur_omega_rps),
    }
}

fn ramp_toward(cur: f64, target: f64, max_step: f64) -> f64 {
    let diff = target - cur;
    if diff.abs() <= max_step {
        target
    } else {
        cur + diff.signum() * max_step
    }
}

fn round_5mmps(v: f64) -> f64 {
    (v * 200.0).round() / 200.0
}

fn format_drive_cmd(left_mps: f64, right_mps: f64) -> String {
    let mut s = String::with_capacity(40);
    let _ = writeln!(s, "{{\"T\":1,\"L\":{left_mps:.3},\"R\":{right_mps:.3}}}");
    s
}

#[cfg(test)]
pub(crate) fn tests_helper_clear_scan() -> Vec<u8> {
    tests::synth_ld19_rev(2_000)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn crc8(data: &[u8]) -> u8 {
        let mut crc = 0u8;
        for &b in data {
            crc ^= b;
            for _ in 0..8 {
                crc = if (crc & 0x80) != 0 {
                    (crc << 1) ^ 0x4d
                } else {
                    crc << 1
                };
            }
        }
        crc
    }

    pub(super) fn synth_ld19_rev(dist_mm: u16) -> Vec<u8> {
        let mut out = Vec::new();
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
                pkt[pos..pos + 2].copy_from_slice(&dist_mm.to_le_bytes());
                pkt[pos + 2] = 200;
            }
            pkt[42..44].copy_from_slice(&((end_deg * 100.0).round() as u16).to_le_bytes());
            pkt[44..46].copy_from_slice(&(step as u16).to_le_bytes());
            pkt[46] = crc8(&pkt[..46]);
            out.extend_from_slice(&pkt);
        }
        out
    }

    #[test]
    fn centered_scanner_distinguishes_forward_from_rear_and_preserves_braking_margin() {
        let rig = SensorRig::Centered;
        let mut raw = synth_ld19_rev(1500);
        let close = synth_ld19_rev(240);
        // Replace the two packets straddling raw 90 degrees. Old geometry masked both.
        let front = 8 * 47..10 * 47;
        raw[front.clone()].copy_from_slice(&close[front.clone()]);
        assert!(!evaluate_ld19_clearance(&raw).reflex_veto);
        let (stop, hits) = evaluate_ld19_scan_on(&raw, rig);
        assert!(stop.forward_coverage_ok && stop.reflex_veto);
        assert!((stop.forward_clearance_m.unwrap() - 0.185).abs() < 1e-6);
        assert!(
            hits.iter()
                .any(|&(x, y)| x.abs() < 0.001 && (y - 0.243).abs() < 0.001)
        );
        assert!(hits.iter().any(|&(x, y)| x > 0.025 && y > 0.23));
        raw[front.clone()].copy_from_slice(&synth_ld19_rev(0)[front]);
        let (blind, _) = evaluate_ld19_scan_on(&raw, rig);
        assert!(!blind.forward_coverage_ok && blind.reflex_veto);
        let mut rear = synth_ld19_rev(1500);
        rear[26 * 47..28 * 47].copy_from_slice(&close[26 * 47..28 * 47]);
        let (clear, hits) = evaluate_ld19_scan_on(&rear, rig);
        assert!(clear.forward_coverage_ok && !clear.reflex_veto);
        assert!(hits.iter().any(|&(_, y)| y < -0.23));
    }

    fn tel(ms: u64, v: f64, l: f64, r: f64, el: i64, er: i64, gz: i64) -> TelemetryInput {
        let odl = (el as f64 * CM_PER_TICK).trunc();
        let odr = (er as f64 * CM_PER_TICK).trunc();
        let raw = format!(
            "{{\"T\":1001,\"L\":{l:.3},\"R\":{r:.3},\"ax\":0,\"ay\":0,\"az\":8700,\"gx\":0,\"gy\":0,\"gz\":{gz},\"mx\":0,\"my\":0,\"mz\":0,\"odl\":{odl:.0},\"odr\":{odr:.0},\"el\":{el},\"er\":{er},\"v\":{},\"fw\":3}}\r\n",
            (v * 100.0).round() as i64
        );
        TelemetryInput {
            mono_ms: ms,
            v_volts: v,
            l_mps: l,
            r_mps: r,
            odl_cm: odl,
            odr_cm: odr,
            el_ticks: Some(el),
            er_ticks: Some(er),
            gz_raw: gz,
            raw_line: Some(raw),
        }
    }

    fn v7(ms: u64, mask: u8, count: u32, ticks: i64) -> TelemetryInput {
        let mut t = tel(ms, 11.9, 0.0, 0.0, ticks, ticks, 0);
        let mut v: Value = serde_json::from_str(t.raw_line.as_ref().unwrap()).unwrap();
        v["fw"] = json!(7);
        v["stall"] = json!(mask);
        v["stalls"] = json!(count);
        v["rec_l"] = json!(1);
        v["rec_r"] = json!(0);
        t.raw_line = Some(v.to_string());
        t
    }

    #[test]
    fn motor_stall_cancels_lease_and_blocks_renewal_until_explicit_stationary_stop() {
        let mut s = MotionSupervisor::new(true);
        let scan = synth_ld19_rev(1500);
        s.observe_lidar(100, &scan);
        // Joining mid-boot with nonzero historical counters is normal.
        s.observe_telemetry(v7(100, 0, 5, 0));
        let req = DriveRequest {
            v_mps: 0.05,
            omega_rps: 0.0,
            lease_ms: 250,
            allow_reverse: false,
        };
        s.set_drive(105, req).unwrap();
        assert_eq!(
            s.observe_telemetry(v7(150, 2, 6, 0)).uart_lines,
            [ESP32_ZERO_CMD]
        );
        assert!(s.is_idle());
        assert_eq!(s.status(150).last_stop_reason, Some(StopReason::MotorStall));
        assert!(s.tick(180).uart_lines.is_empty());
        assert_eq!(s.set_drive(181, req).unwrap_err().0, 409);
        s.operator_stop(190);
        assert!(s.motor_stall.is_some()); // ESP32 still reports a latched side
        let mut rolling = v7(200, 0, 6, 4);
        rolling.l_mps = 0.04;
        s.observe_telemetry(rolling);
        s.operator_stop(201);
        assert!(s.motor_stall.is_some());
        s.observe_telemetry(v7(250, 0, 6, 4));
        s.set_drive(251, DriveRequest { v_mps: 0., ..req }).unwrap();
        assert_eq!(s.status(252).motor_stall.unwrap().stall_mask, 2);
        s.operator_stop(500); // stale sample
        assert!(s.motor_stall.is_some());
        s.observe_lidar(510, &scan);
        s.observe_telemetry(v7(510, 0, 6, 4));
        s.operator_stop(511);
        assert!(s.motor_stall.is_none());
        assert!(s.is_idle());
        assert!(s.tick(512).uart_lines.is_empty());
        s.set_drive(513, req).unwrap();
        assert!(s.is_actively_driving());
    }

    #[test]
    fn motor_stall_overrides_path_success_even_if_mask_already_cleared() {
        for (mask, late, side) in [(1, false, "left"), (3, false, "both"), (0, true, "unknown")] {
            let mut s = MotionSupervisor::new(true);
            s.observe_lidar(100, &synth_ld19_rev(1500));
            s.observe_telemetry(v7(100, 0, 0, 0));
            let path = StepMove::path(vec![(0.1, 0.), (0.2, 0.)]).unwrap();
            s.start_step(101, path.clone()).unwrap();
            if late {
                s.observe_telemetry(v7(150, 0, 0, 1660));
                assert_eq!(s.last_stop_reason, Some(StopReason::TargetReached));
            }
            let out = s.observe_telemetry(v7(200, mask, 1, 1660));
            assert_eq!(out.uart_lines, [ESP32_ZERO_CMD]);
            assert_eq!(s.status(200).mode, "settling");
            assert_eq!(s.last_stop_reason, Some(StopReason::MotorStall));
            s.operator_stop(201);
            assert!(s.motor_stall.is_some());
            let mut completed = None;
            for i in 1..=SETTLE_QUIET_SAMPLES {
                // A repeated report must not restart settling.
                let v = v7(200 + i as u64 * 50, if i == 1 { mask } else { 0 }, 1, 1660);
                completed = s.observe_telemetry(v).completed_step;
            }
            let step = completed.unwrap();
            assert!(step.settled_at_rest);
            assert_eq!(step.stop_reason, StopReason::MotorStall);
            assert!(step.veto_detail.unwrap().contains(side));
            assert_eq!(s.last_trace().unwrap()["stop_reason"], "motor_stall");
            assert_eq!(s.start_step(460, path).unwrap_err().0, 409);
        }
    }

    #[test]
    fn motor_stall_revokes_rolling_lease_and_cannot_resume_an_old_queue() {
        let mut s = MotionSupervisor::new(true);
        let scan = synth_ld19_rev(1500);
        s.observe_lidar(100, &scan);
        s.observe_telemetry(v7(100, 0, 2, 0));
        let mv = StepMove::explicit_path(vec![(0.3, 0.)]).unwrap();
        let (id, _) = s
            .start_step_with_lease(105, mv.clone(), Some(2000))
            .unwrap();
        let edit = |mode| PathQueueEdit {
            mode,
            frame: PathWaypointFrame::Tail,
            raw_waypoints: if mode == PathQueueMode::Renew {
                &[]
            } else {
                &[(0.20, 0.)]
            },
            final_heading_deg: (mode != PathQueueMode::Renew).then_some(15.),
            lease_ms: Some(2000),
            expected_step_id: Some(id),
        };
        s.apply_path_edit(120, edit(PathQueueMode::Append))
            .0
            .unwrap();
        // A PI release alone is not a stop.
        let mut recovery = v7(150, 0, 2, 6);
        let mut raw: Value = serde_json::from_str(recovery.raw_line.as_ref().unwrap()).unwrap();
        raw["rec_l"] = json!(2);
        recovery.raw_line = Some(raw.to_string());
        s.observe_telemetry(recovery);
        assert!(s.is_actively_driving());
        assert_eq!(
            s.observe_telemetry(v7(200, 1, 3, 6)).uart_lines,
            [ESP32_ZERO_CMD]
        );
        assert_eq!(s.status(200).path_lease_remaining_ms, None);
        for mode in [
            PathQueueMode::Append,
            PathQueueMode::Splice,
            PathQueueMode::Renew,
        ] {
            let (res, out) = s.apply_path_edit(205, edit(mode));
            let (code, reason) = res.unwrap_err();
            assert_eq!(code, 409);
            assert!(reason.contains("motor stall"));
            assert!(out.uart_lines.is_empty());
        }
        for i in 1..=SETTLE_QUIET_SAMPLES {
            let now = 200 + 50 * i as u64;
            s.observe_telemetry(v7(now, 0, 3, 6));
            assert!(
                s.tick(now)
                    .uart_lines
                    .iter()
                    .all(|cmd| cmd == ESP32_ZERO_CMD)
            );
        }
        let status = s.status(450);
        assert!(s.is_idle());
        let done = status.last_step.unwrap();
        assert_eq!(done.stop_reason, StopReason::MotorStall);
        assert_eq!(done.path_splices, 1);
        assert_eq!(done.final_heading_error_deg, Some(-15.));
        assert!(
            s.apply_path_edit(451, edit(PathQueueMode::Renew))
                .0
                .is_err()
        );
        s.observe_lidar(460, &scan);
        s.operator_stop(461);
        assert!(s.motor_stall.is_none());
        assert!(
            s.apply_path_edit(462, edit(PathQueueMode::Renew))
                .0
                .is_err()
        );
        assert_ne!(s.start_step_with_lease(465, mv, Some(2000)).unwrap().0, id);
    }

    #[test]
    fn rolling_heading_belongs_to_projected_endpoint_and_matches_avoidance_preview() {
        let mut s = MotionSupervisor::new(true);
        s.set_world_pose(Some(WorldPoseSample {
            x_m: 0.,
            y_m: 0.,
            heading_deg: 90.,
            map_revision: 1,
        }));
        s.observe_lidar(100, &synth_ld19_rev(1500));
        s.observe_telemetry(v7(100, 0, 0, 0));
        let mv = StepMove::path_with_heading(vec![(0.20, 0.), (0.40, 0.)], Some(10.)).unwrap();
        let (id, _) = s.start_step_with_lease(110, mv, Some(2000)).unwrap();
        let splice = |heading| PathQueueEdit {
            mode: PathQueueMode::Splice,
            frame: PathWaypointFrame::World,
            raw_waypoints: &[(0.04, 0.), (0.16, 0.)],
            final_heading_deg: heading,
            lease_ms: Some(4000),
            expected_step_id: Some(id),
        };
        // East in the map is forward at launch. Reject an opposing heading
        // without mutating the previous endpoint, segment count, or lease.
        let before = s.status(120);
        assert_eq!(
            s.apply_path_edit(120, splice(Some(160.))).0.unwrap_err().0,
            400
        );
        let after = s.status(120);
        assert_eq!(before.active_move, after.active_move);
        assert_eq!(before.path_splices, after.path_splices);
        assert_eq!(
            before.path_lease_remaining_ms,
            after.path_lease_remaining_ms
        );
        let (res, _) = s.apply_path_edit(165, splice(Some(25.)));
        assert!(res.unwrap().move_spec.ends_with("@+25deg"));
        let Mode::Step(st) = &s.mode else { panic!() };
        let (v, w) = nominal_curved_targets(st);
        assert!(w > 0.1);
        assert!((w / v - finish_curvature(0.16, 0., 0., 25., 0.)).abs() < 1e-8);
        assert!(st.cur_omega_rps > 0.);
        let invalid_renew = PathQueueEdit {
            mode: PathQueueMode::Renew,
            raw_waypoints: &[],
            ..splice(Some(5.))
        };
        assert_eq!(s.apply_path_edit(170, invalid_renew).0.unwrap_err().0, 400);
        let (res, _) = s.modify_active_path(
            175,
            PathQueueMode::Renew,
            PathWaypointFrame::Rover,
            &[],
            Some(3000),
            Some(id),
        );
        assert!(res.unwrap().move_spec.ends_with("@+25deg"));
        let (res, _) = s.modify_active_path(
            180,
            PathQueueMode::Append,
            PathWaypointFrame::Tail,
            &[(0.25, 0.)],
            Some(3000),
            Some(id),
        );
        assert!(!res.unwrap().move_spec.contains('@'));
    }

    #[test]
    fn motor_stall_counts_wrap_and_reset_without_repeating_history() {
        let mut s = MotionSupervisor::new(true);
        s.observe_telemetry(v7(100, 0, 77, 0));
        s.abort_for_esp32_reset(110);
        s.observe_telemetry(v7(150, 0, u32::MAX, 0));
        assert!(s.motor_stall.is_none());
        let out = s.observe_telemetry(v7(200, 0, 0, 0));
        assert_eq!(out.uart_lines, [ESP32_ZERO_CMD]);
        assert_eq!(s.last_stop_reason, Some(StopReason::MotorStall));
        let mut read_only = MotionSupervisor::new(false);
        assert!(
            read_only
                .observe_telemetry(v7(100, 1, 1, 0))
                .uart_lines
                .is_empty()
        );
        assert_eq!(read_only.status(100).motor_stall.unwrap().stall_mask, 1);
    }

    #[test]
    fn disabled_supervisor_refuses_all_motion_and_gimbal_commands() {
        let mut sup = MotionSupervisor::new(false);
        assert!(
            sup.start_step(100, StepMove::Pivot { angle_deg: 45.0 })
                .is_err()
        );
        assert!(
            sup.set_drive(
                100,
                DriveRequest {
                    v_mps: 0.1,
                    omega_rps: 0.0,
                    lease_ms: 200,
                    allow_reverse: false,
                }
            )
            .is_err()
        );
        assert!(
            sup.set_gimbal(GimbalRequest {
                pan_deg: 10.0,
                tilt_deg: 5.0,
                speed: 300,
                acc: 20,
            })
            .is_err()
        );
    }

    #[test]
    fn forward_step_uses_sub_mm_ticks_scurve_ramp_and_verified_rest() {
        let mut sup = MotionSupervisor::new(true);
        let clear = synth_ld19_rev(1500);
        let _ = sup.observe_lidar(100, &clear);
        let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, -10));

        let (id, start_out) = sup
            .start_step(
                110,
                StepMove::Forward {
                    distance_m: 0.15,
                    speed_mps: None,
                },
            )
            .expect("clear forward step starts");
        assert_eq!(id, 1);
        assert_eq!(start_out.uart_lines.len(), 1);
        // S-curve launch starts gently below cruise speed (0.16 m/s).
        assert!(sup.cmd_left_mps < STEP_LINEAR_CRUISE_MPS);
        assert!(sup.cmd_left_mps >= STEP_LINEAR_LAUNCH_MPS);

        // Drive smoothly across ~14.1 cm (1180 ticks -> exceeds 15.0 - 1.0 = 14.0 cm stop lead).
        let mut ms = 110u64;
        let mut ticks = 0i64;
        let mut stopped = false;
        for _ in 0..30 {
            ms += 50;
            if ms % 100 == 10 {
                let _ = sup.observe_lidar(ms, &clear);
            }
            ticks += 65; // ~0.78 cm per 50 ms (~0.156 m/s)
            let out = sup.observe_telemetry(tel(ms, 11.75, 0.15, 0.15, ticks, ticks, -10));
            if out.uart_lines.iter().any(|l| l == ESP32_ZERO_CMD) {
                stopped = true;
                break;
            }
            let _ = sup.tick(ms);
        }
        assert!(
            stopped,
            "forward step should hit TargetReached via raw ticks"
        );

        // Feed 5 quiet frames with unchanged raw ticks -> completes settled_at_rest=true.
        let mut done = None;
        for _ in 0..5 {
            ms += 50;
            let out = sup.observe_telemetry(tel(ms, 11.78, 0.0, 0.0, ticks, ticks, -10));
            if out.completed_step.is_some() {
                done = out.completed_step;
            }
        }
        let step = done.expect("step finishes cleanly after 5 quiet samples");
        assert_eq!(step.stop_reason, StopReason::TargetReached);
        assert!(step.settled_at_rest);
        assert!(step.travel_cm >= 14.0);
        assert!(sup.last_trace().is_some());
    }

    #[test]
    fn pivot_distinguishes_gyro_target_reached_from_encoder_limit() {
        let mut sup = MotionSupervisor::new(true);
        let clear = synth_ld19_rev(1500);
        let _ = sup.observe_lidar(100, &clear);
        let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));

        // 1. Frozen gyro (gz=0) while wheels spin far past arc limit -> EncoderLimit, NOT TargetReached!
        let _ = sup
            .start_step(110, StepMove::Pivot { angle_deg: 45.0 })
            .expect("pivot starts");
        let mut ms = 110u64;
        let mut stopped_reason = None;
        for i in 1..=25 {
            ms += 50;
            let t = i * 80;
            let _ = sup.observe_telemetry(tel(ms, 11.75, 0.15, -0.15, t, -t, 0));
            if let Some(r) = sup.last_stop_reason {
                stopped_reason = Some(r);
                break;
            }
            let _ = sup.tick(ms);
        }
        assert_eq!(stopped_reason, Some(StopReason::EncoderLimit));
        assert!(!StopReason::EncoderLimit.is_clean_step_completion());
    }

    #[test]
    fn continuous_drive_enforces_lease_expiry_obstacle_veto_and_reverse_guard() {
        let mut sup = MotionSupervisor::new(true);
        let clear = synth_ld19_rev(1500);
        let wall = synth_ld19_rev(180);
        let _ = sup.observe_lidar(100, &clear);
        let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));

        // Blind reverse is rejected without allow_reverse=true.
        assert!(
            sup.set_drive(
                110,
                DriveRequest {
                    v_mps: -0.05,
                    omega_rps: 0.0,
                    lease_ms: 200,
                    allow_reverse: false,
                }
            )
            .is_err()
        );

        // Smooth curved arc drive starts cleanly.
        let out = sup
            .set_drive(
                110,
                DriveRequest {
                    v_mps: 0.14,
                    omega_rps: 0.6,
                    lease_ms: 200,
                    allow_reverse: false,
                },
            )
            .expect("curved arc starts");
        assert_eq!(out.uart_lines.len(), 1);
        assert!(sup.cmd_left_mps > sup.cmd_right_mps);

        // Obstacle appears at 18 cm -> instant unsmoothed stop!
        let veto = sup.observe_lidar(160, &wall);
        assert_eq!(veto.uart_lines, vec![ESP32_ZERO_CMD]);
        assert!(sup.is_idle());
        assert_eq!(sup.last_stop_reason, Some(StopReason::ObstacleVeto));

        // Re-clear, start in-place pivot drive, then let 200 ms lease expire -> halts cleanly.
        let _ = sup.observe_lidar(200, &clear);
        let _ = sup.observe_telemetry(tel(200, 11.80, 0.0, 0.0, 0, 0, 0));
        let _ = sup
            .set_drive(
                210,
                DriveRequest {
                    v_mps: 0.0,
                    omega_rps: 1.0,
                    lease_ms: 200,
                    allow_reverse: false,
                },
            )
            .unwrap();
        let _ = sup.observe_telemetry(tel(350, 11.80, 0.05, -0.05, 10, -10, -500));
        let exp = sup.tick(420);
        assert_eq!(exp.uart_lines, vec![ESP32_ZERO_CMD]);
        assert!(sup.is_idle());
        assert_eq!(sup.last_stop_reason, Some(StopReason::LeaseExpired));
    }

    #[test]
    fn gimbal_clamps_to_safe_bounds() {
        let mut sup = MotionSupervisor::new(true);
        let (st, cmd, settle_ms) = sup
            .set_gimbal(GimbalRequest {
                pan_deg: 250.0,
                tilt_deg: -60.0,
                speed: 5000,
                acc: 999,
            })
            .expect("gimbal clamps cleanly");
        assert_eq!(st.pan_deg, GIMBAL_PAN_MAX_DEG);
        assert_eq!(st.pan_deg, 90.0);
        assert_eq!(st.tilt_deg, GIMBAL_TILT_MIN_DEG);
        assert!((1200..=1450).contains(&settle_ms));
        assert!(cmd.contains("\"T\":133"));
        assert!(cmd.contains("\"SPD\":1200"));
        assert!(cmd.contains("\"ACC\":100"));
    }

    #[test]
    fn curved_waypoint_rolls_smooth_arc_and_settles_at_goal() {
        let mut sup = MotionSupervisor::new(true);
        let clear = synth_ld19_rev(1500);
        let _ = sup.observe_lidar(100, &clear);
        let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));

        // Target 25 cm forward, 10 cm right: bearing ~+21.8° -> starts rolling smoothly right away.
        let mv = StepMove::parse_spec("waypoint:0.25,0.10").unwrap();
        let (_id, out) = sup.start_step(110, mv).expect("curved waypoint starts");
        assert_eq!(out.uart_lines.len(), 1);
        assert!(
            sup.cmd_left_mps > sup.cmd_right_mps && sup.cmd_right_mps > 0.0,
            "expected smooth rolling right arc, got L={} R={}",
            sup.cmd_left_mps,
            sup.cmd_right_mps
        );

        // Simulate closed-loop curved motion along the commanded wheel velocities until arrival.
        let mut t = 110u64;
        let mut el = 0.0f64;
        let mut er = 0.0f64;
        let mut finished = None;
        for _ in 0..80 {
            t += 50;
            let _ = sup.observe_lidar(t, &clear);
            let l_mps = sup.cmd_left_mps;
            let r_mps = sup.cmd_right_mps;
            el += (l_mps * 0.05 * 100.0) / CM_PER_TICK;
            er += (r_mps * 0.05 * 100.0) / CM_PER_TICK;
            let omega_dps = ((l_mps - r_mps) / EFFECTIVE_ARC_TRACK_WIDTH_M).to_degrees();
            let gz = (omega_dps * GYRO_Z_LSB_PER_CW_DPS).round() as i64;
            let out_tel = sup.observe_telemetry(tel(
                t,
                11.80,
                l_mps,
                r_mps,
                el.round() as i64,
                er.round() as i64,
                gz,
            ));
            if let Some(done) = out_tel.completed_step {
                finished = Some(done);
                break;
            }
            let out_tick = sup.tick(t);
            if let Some(done) = out_tick.completed_step {
                finished = Some(done);
                break;
            }
        }
        let done = finished.expect("curved waypoint should reach target and settle");
        assert_eq!(done.stop_reason, StopReason::TargetReached);
        assert!(done.settled_at_rest);
        assert!(
            (done.travel_cm - 26.9).abs() < 4.5,
            "expected ~26.9 cm curved displacement, got {} cm",
            done.travel_cm
        );
        assert!(
            done.gyro_deg > 10.0,
            "expected positive clockwise arc yaw, got {} deg",
            done.gyro_deg
        );
    }

    #[test]
    fn yaw_rate_controller_compensates_for_carpet_scrub_and_inner_wheel_drag() {
        let mut ctrl = YawRateController::default();
        // Simulate heavy rug scrub where actual yaw rate is only 25% of target (+0.60 rad/s).
        let (l0, r0) = ctrl.compute(0.14, 0.60, 0.15, 0.05);
        let diff0 = l0 - r0;
        let mut last = (l0, r0);
        for _ in 0..10 {
            last = ctrl.compute(0.14, 0.60, 0.15, 0.05);
        }
        let diff_later = last.0 - last.1;
        assert!(
            diff_later > diff0 + 0.08,
            "PI yaw-rate loop should ramp differential effort under rug scrub: {diff0:.3} -> {diff_later:.3}"
        );
        // Steering curvature is prioritized cleanly without exceeding MAX_WHEEL_MPS.
        assert!(last.0.abs() <= MAX_WHEEL_MPS + 1e-6);
        assert!(last.1.abs() <= MAX_WHEEL_MPS + 1e-6);

        // Reversing turn direction resets stale integral cleanly and slews smoothly to left turn.
        let mut rev = (0.0, 0.0);
        for _ in 0..4 {
            rev = ctrl.compute(0.14, -0.60, 0.0, 0.05);
            // Forward rolling arc never commands reverse PWM on the inner wheel (no stick-slip lockup).
            assert!(
                rev.0 >= 0.0 && rev.1 >= 0.0,
                "forward rolling arc must not command reverse inner wheel: {:?}",
                rev
            );
        }
        assert!(rev.0 < rev.1, "reversed omega must turn left smoothly");

        // Even under sustained stall/drag on a left rolling curve, inner wheel stays >= roll floor
        // (out of TB6612 active short-brake 0.0 and reverse PWM).
        let mut left_ctrl = YawRateController::default();
        for _ in 0..20 {
            let (l, r) = left_ctrl.compute(0.16, -0.80, -0.05, 0.05);
            assert!(
                l >= INNER_WHEEL_ROLL_MIN_MPS - 1e-6 && r > l && r <= MAX_WHEEL_MPS + 1e-6,
                "left rolling arc should keep inner wheel above short-brake floor: L={l:.3} R={r:.3}"
            );
        }

        // Tight R=0.18 m rolling lobe at low forward speed (`v=0.08`, `omega=±0.95`) must ALSO
        // stay on the rolling inner-wheel floor instead of snapping into reverse PWM.
        let mut tight_ctrl = YawRateController::default();
        for _ in 0..20 {
            let (l, r) = tight_ctrl.compute(0.08, 0.95, 0.35, 0.05);
            assert!(
                r >= INNER_WHEEL_ROLL_MIN_MPS - 1e-6 && l > r && l <= MAX_WHEEL_MPS + 1e-6,
                "tight forward lobe must keep inner wheel rolling: L={l:.3} R={r:.3}"
            );
        }

        // True in-place pivot (v=0) still gets full counter-rotating wheel commands.
        let mut piv_ctrl = YawRateController::default();
        let mut piv = (0.0, 0.0);
        for _ in 0..10 {
            piv = piv_ctrl.compute(0.0, -1.0, 0.0, 0.05);
        }
        assert!(
            piv.0 < -0.05 && piv.1 > 0.05,
            "in-place pivot must counter-rotate: {piv:?}"
        );
    }

    #[test]
    fn boxcar_55hz_gn_gzs_integrates_inter_packet_gyro_without_aliasing() {
        let mut sup = MotionSupervisor::new(true);
        let clear = synth_ld19_rev(1500);
        let _ = sup.observe_lidar(100, &clear);

        let tel_v4 = |mono_ms: u64, esp_ms: u64, gz: i64, gn: u64, gzs: i64| TelemetryInput {
            mono_ms,
            v_volts: 11.80,
            l_mps: 0.0,
            r_mps: 0.0,
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            gz_raw: gz,
            raw_line: Some(format!(
                "{{\"T\":1001,\"L\":0,\"R\":0,\"odl\":0,\"odr\":0,\"el\":0,\"er\":0,\"gz\":{gz},\"v\":1180,\"fw\":4,\"ms\":{esp_ms},\"seq\":1,\"gn\":{gn},\"gzs\":{gzs}}}\r\n"
            )),
        };

        // Idle bias = 0. Start pivot:45.
        let _ = sup.observe_telemetry(tel_v4(100, 1000, 0, 100, 0));
        let _ = sup
            .start_step(110, StepMove::Pivot { angle_deg: 45.0 })
            .unwrap();
        // Next 50 ms packet carries 3 fresh ~55 Hz gyro samples summing to -1475 (~30 deg/s avg),
        // even though the last instantaneous sample gz dropped back to 0!
        // Exact integral over 0.050 s = (-1475 / 3) / -16.384 * 0.050 = +1.50 deg.
        let _ = sup.observe_telemetry(tel_v4(160, 1050, 0, 103, -1475));
        let Mode::Step(st) = &sup.mode else {
            panic!("expected active step");
        };
        assert!(
            (st.integrated_yaw_deg - 1.50).abs() < 0.02,
            "expected exact boxcar yaw +1.50 deg, got {}",
            st.integrated_yaw_deg
        );
    }

    fn synth_ld19_with_corner(default_mm: u16, corner_x_right: f64, corner_y_fwd: f64) -> Vec<u8> {
        let rx = corner_x_right;
        let ry = corner_y_fwd - SCANNER_FORWARD_OFFSET_M;
        let corner_r_mm = (rx.hypot(ry) * 1000.0).round() as u16;
        let corner_bearing_deg = rx.atan2(ry).to_degrees();
        let corner_raw_deg = (FORWARD_DEG + corner_bearing_deg).rem_euclid(360.0);

        let mut out = Vec::new();
        for step in 0..36 {
            let start_deg = (step * 10) as f64;
            let end_deg = start_deg + 9.1667;
            let mut pkt = [0u8; 47];
            pkt[0] = 0x54;
            pkt[1] = 0x2c;
            pkt[2..4].copy_from_slice(&3600u16.to_le_bytes());
            pkt[4..6].copy_from_slice(&((start_deg * 100.0).round() as u16).to_le_bytes());
            for i in 0..12 {
                let ang = (start_deg + (end_deg - start_deg) * (i as f64 / 11.0)).rem_euclid(360.0);
                let diff = ((ang - corner_raw_deg + 180.0).rem_euclid(360.0) - 180.0).abs();
                let d_mm = if diff <= 3.0 { corner_r_mm } else { default_mm };
                let pos = 6 + i * 3;
                pkt[pos..pos + 2].copy_from_slice(&d_mm.to_le_bytes());
                pkt[pos + 2] = 200;
            }
            pkt[42..44].copy_from_slice(&((end_deg * 100.0).round() as u16).to_le_bytes());
            pkt[44..46].copy_from_slice(&(step as u16).to_le_bytes());
            pkt[46] = crc8(&pkt[..46]);
            out.extend_from_slice(&pkt);
        }
        out
    }

    #[test]
    fn curved_arc_reflex_vetoes_side_corner_on_tight_curve_but_allows_straight_and_escape() {
        let mut sup = MotionSupervisor::new(true);
        // Box corner sits at (+0.185 m right, +0.16 m fwd): outside the straight swept shoulder
        // (|x| < 0.167 m), so straight-ahead clearance is clear, yet curving right sweeps into it!
        let corner_scan = synth_ld19_with_corner(1500, 0.185, 0.160);
        let _ = sup.observe_lidar(100, &corner_scan);
        let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));

        // 1. Curving RIGHT directly toward the side corner is vetoed immediately with 409!
        let right_err = sup.set_drive(
            110,
            DriveRequest {
                v_mps: 0.14,
                omega_rps: 0.70,
                lease_ms: 200,
                allow_reverse: false,
            },
        );
        assert!(
            matches!(right_err, Err((409, ref msg)) if msg.contains("curved arc")),
            "expected curved arc obstacle veto on right curve, got {right_err:?}"
        );

        // 2. Driving STRAIGHT past the corner is allowed (no false positive!).
        let straight_ok = sup.set_drive(
            120,
            DriveRequest {
                v_mps: 0.14,
                omega_rps: 0.0,
                lease_ms: 200,
                allow_reverse: false,
            },
        );
        assert!(
            straight_ok.is_ok(),
            "straight drive past side corner should pass: {straight_ok:?}"
        );
        let _ = sup.stop(130, StopReason::OperatorStop);

        // 3. Curving LEFT away from the corner is allowed!
        let left_ok = sup.set_drive(
            140,
            DriveRequest {
                v_mps: 0.14,
                omega_rps: -0.70,
                lease_ms: 200,
                allow_reverse: false,
            },
        );
        assert!(
            left_ok.is_ok(),
            "curving away from corner should pass: {left_ok:?}"
        );
        let _ = sup.stop(150, StopReason::OperatorStop);

        // 4. Starting near a parallel left wall (6 cm margin at x=-0.205, y=0) does NOT block
        //    driving straight or curving right away from it.
        let side_wall = synth_ld19_with_corner(1500, -0.205, 0.0);
        let _ = sup.observe_lidar(200, &side_wall);
        let _ = sup.observe_telemetry(tel(200, 11.80, 0.0, 0.0, 0, 0, 0));

        // 5. Passing parallel alongside a narrow pylon at (-0.16, +0.08) (5.5 cm side clearance
        //    outside Mouse's 10.5 cm half-width) is allowed straight ahead, while curving left
        //    into it is still vetoed.
        let side_pylon = [(-0.16_f32, 0.08_f32)];
        let straight_margin = curved_arc_min_margin_m(&side_pylon, 0.14, 0.0, 0.02);
        assert!(
            straight_margin.is_none_or(|m| m >= CURVED_ARC_MIN_MARGIN_M),
            "parallel pylon 5.5 cm beside wheel should pass straight: {straight_margin:?}"
        );
        let into_pylon_margin = curved_arc_min_margin_m(&side_pylon, 0.14, -0.70, 0.02);
        assert!(
            into_pylon_margin.is_some_and(|m| m < CURVED_ARC_MIN_MARGIN_M),
            "curving left into nearby pylon must veto: {into_pylon_margin:?}"
        );
        let escape_ok = sup.set_drive(
            210,
            DriveRequest {
                v_mps: 0.14,
                omega_rps: 0.50,
                lease_ms: 200,
                allow_reverse: false,
            },
        );
        assert!(
            escape_ok.is_ok(),
            "curving away from side wall must not false-veto: {escape_ok:?}"
        );
    }

    #[test]
    fn blended_multi_waypoint_path_executes_continuous_s_curve_without_mid_stop() {
        let mut sup = MotionSupervisor::new(true);
        let clear = synth_ld19_rev(1500);
        let _ = sup.observe_lidar(100, &clear);
        let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));

        // Smooth S-curve: right bend to (0.28, +0.12), then blend directly into left bend to (0.56, 0.00).
        let mv = StepMove::path(vec![(0.28, 0.12), (0.56, 0.00)]).expect("valid S-curve path");
        let (_id, _out) = sup.start_step(110, mv).expect("blended path starts");

        let mut t = 110u64;
        let mut el = 0.0f64;
        let mut er = 0.0f64;
        let mut min_mid_linear = f64::INFINITY;
        let mut saw_blend_advance = false;
        let mut saw_positive_omega = false;
        let mut saw_negative_omega = false;
        let mut finished = None;

        for _ in 0..160 {
            t += 50;
            let _ = sup.observe_lidar(t, &clear);
            let l_mps = sup.cmd_left_mps;
            let r_mps = sup.cmd_right_mps;
            let v_avg = 0.5 * (l_mps + r_mps);
            if let Mode::Step(st) = &sup.mode
                && matches!(st.phase, StepPhase::Driving)
            {
                if st.path_idx == 1 {
                    saw_blend_advance = true;
                }
                if st.cur_omega_rps > 0.15 {
                    saw_positive_omega = true;
                }
                if st.cur_omega_rps < -0.15 {
                    saw_negative_omega = true;
                }
                if st.progress_cm > 10.0 && st.progress_cm < 45.0 {
                    min_mid_linear = min_mid_linear.min(v_avg);
                }
            }
            el += (l_mps * 0.05 * 100.0) / CM_PER_TICK;
            er += (r_mps * 0.05 * 100.0) / CM_PER_TICK;
            let omega_dps = ((l_mps - r_mps) / EFFECTIVE_ARC_TRACK_WIDTH_M).to_degrees();
            let gz = (omega_dps * GYRO_Z_LSB_PER_CW_DPS).round() as i64;
            let out_tel = sup.observe_telemetry(tel(
                t,
                11.80,
                l_mps,
                r_mps,
                el.round() as i64,
                er.round() as i64,
                gz,
            ));
            if let Some(done) = out_tel.completed_step {
                finished = Some(done);
                break;
            }
            let out_tick = sup.tick(t);
            if let Some(done) = out_tick.completed_step {
                finished = Some(done);
                break;
            }
        }
        let done = finished.expect("blended S-curve path should complete and settle");
        assert_eq!(done.stop_reason, StopReason::TargetReached);
        assert!(done.settled_at_rest);
        assert!(
            saw_blend_advance,
            "path should smoothly advance through wp 0 -> wp 1"
        );
        assert!(
            saw_positive_omega && saw_negative_omega,
            "S-curve must steer right then left"
        );
        assert!(
            min_mid_linear >= 0.06,
            "blended transition must keep rolling without stopping (min_mid_v={min_mid_linear:.3})"
        );
        assert!(
            done.travel_cm >= 50.0,
            "expected ~60 cm total S-curve arc travel, got {} cm",
            done.travel_cm
        );
    }

    #[test]
    fn closed_360_orbit_path_completes_continuously_and_outer_wall_escape_passes() {
        let mut sup = MotionSupervisor::new(true);
        // Outer wall at (+0.11 m right, +0.23 m fwd): straight clearance is 0.23 m (< 0.245 m),
        // so driving straight vetoes, yet curving LEFT away from it is allowed!
        let outer_wall = synth_ld19_with_corner(1500, 0.11, 0.23);
        let _ = sup.observe_lidar(100, &outer_wall);
        let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));

        assert!(
            sup.set_drive(
                110,
                DriveRequest {
                    v_mps: 0.12,
                    omega_rps: 0.0,
                    lease_ms: 200,
                    allow_reverse: false,
                }
            )
            .is_err(),
            "straight drive into 0.23 m front-right wall must still veto"
        );
        assert!(
            sup.set_drive(
                115,
                DriveRequest {
                    v_mps: 0.12,
                    omega_rps: -0.60,
                    lease_ms: 200,
                    allow_reverse: false,
                }
            )
            .is_ok(),
            "curving LEFT cleanly away from outer front-right wall should be allowed"
        );
        let _ = sup.stop(120, StopReason::OperatorStop);

        // Emergency front bumper floor (< 0.165 m) still vetoes even while curving sharply.
        let very_close = synth_ld19_with_corner(1500, 0.0, 0.15);
        let _ = sup.observe_lidar(130, &very_close);
        assert!(
            sup.set_drive(
                135,
                DriveRequest {
                    v_mps: 0.12,
                    omega_rps: -0.80,
                    lease_ms: 200,
                    allow_reverse: false,
                }
            )
            .is_err(),
            "emergency 0.15 m front bumper obstacle must veto even while curving"
        );

        // Full 8-waypoint closed 360° CCW circular loop (center at dx=0, dy=-0.27 m, R=0.27 m).
        let clear = synth_ld19_rev(1500);
        let _ = sup.observe_lidar(200, &clear);
        let _ = sup.observe_telemetry(tel(200, 11.80, 0.0, 0.0, 0, 0, 0));
        let r = 0.27_f64;
        let wps: Vec<(f64, f64)> = (1..=8)
            .map(|k| {
                let ang = (k as f64 / 8.0) * std::f64::consts::TAU;
                // Center is at (0, -r) in local (+fwd, +right): starts at (0,0) heading +fwd, curves left.
                (r * ang.sin(), -r + r * ang.cos())
            })
            .collect();
        let mv = StepMove::path(wps).expect("8-point 360° orbit fits Path limits");
        let _ = sup.start_step(210, mv).expect("360° orbit starts");

        let mut el = 0.0_f64;
        let mut er = 0.0_f64;
        let mut min_mid_linear = f64::INFINITY;
        let mut finished = None;
        for step_i in 1..=500_u64 {
            let t = 210 + step_i * 50;
            if step_i.is_multiple_of(2) {
                let _ = sup.observe_lidar(t, &clear);
            }
            let l_mps = sup.cmd_left_mps;
            let r_mps = sup.cmd_right_mps;
            if let Mode::Step(st) = &sup.mode
                && matches!(st.phase, StepPhase::Driving)
                && st.progress_cm > 15.0
                && st.progress_cm < 140.0
            {
                min_mid_linear = min_mid_linear.min(0.5 * (l_mps + r_mps));
            }
            el += (l_mps * 0.05 * 100.0) / CM_PER_TICK;
            er += (r_mps * 0.05 * 100.0) / CM_PER_TICK;
            let omega_dps = ((l_mps - r_mps) / EFFECTIVE_ARC_TRACK_WIDTH_M).to_degrees();
            let gz = (omega_dps * GYRO_Z_LSB_PER_CW_DPS).round() as i64;
            if let Some(done) = sup
                .observe_telemetry(tel(
                    t,
                    11.80,
                    l_mps,
                    r_mps,
                    el.round() as i64,
                    er.round() as i64,
                    gz,
                ))
                .completed_step
            {
                finished = Some(done);
                break;
            }
            if let Some(done) = sup.tick(t).completed_step {
                finished = Some(done);
                break;
            }
        }
        let done = finished.expect("full 360° closed orbit should complete and settle");
        assert_eq!(done.stop_reason, StopReason::TargetReached);
        assert!(done.settled_at_rest);
        assert!(
            min_mid_linear >= 0.07,
            "360° loop should roll continuously without stopping (min_mid_v={min_mid_linear:.3})"
        );
        assert!(
            done.gyro_deg < -310.0,
            "expected ~-360° full CCW orbit, got {:.1}°",
            done.gyro_deg
        );
    }

    #[test]
    fn glass_glint_is_filtered_while_corroborated_lidar_and_virtual_veto_report_detail() {
        let mut sup = MotionSupervisor::new(true);
        // 1. Single isolated stray ray inside the swept arc is ignored (2-ray corroboration).
        let single_glint = [(0.08_f32, 0.16_f32)];
        assert!(
            sup.combined_arc_margin_detail(&single_glint, 0.12, 0.4, 0.0)
                .is_none(),
            "single isolated LiDAR glint must not false-veto"
        );
        // 2. Two corroborating rays (a real >= 1.5 cm object) DO trigger with source=lidar.
        let real_object = [(0.08_f32, 0.16_f32), (0.09_f32, 0.165_f32)];
        let (m, src, _, _) = sup
            .combined_arc_margin_detail(&real_object, 0.12, 0.4, 0.0)
            .expect("corroborated LiDAR obstacle must report margin");
        assert_eq!(src, "lidar");
        assert!(m < CURVED_ARC_MIN_MARGIN_M);

        // 3. Even a single synthetic virtual low-obstacle point triggers with source=virtual.
        sup.set_virtual_obstacles(vec![(0.08_f32, 0.16_f32)]);
        let (vm, vsrc, _, _) = sup
            .combined_arc_margin_detail(&[], 0.12, 0.4, 0.0)
            .expect("virtual keep-out must trigger on single point");
        assert_eq!(vsrc, "virtual");
        assert!(vm < CURVED_ARC_MIN_MARGIN_M);

        // 4. Low-confidence (< 15) glass refraction packets are stripped in evaluate_ld19_scan.
        let mut noisy = synth_ld19_rev(1500);
        // Corrupt the first sample in packet 27 (bearing ~0°) to range 120mm, confidence 5.
        let pkt_off = 27 * 47;
        noisy[pkt_off + 6..pkt_off + 8].copy_from_slice(&120u16.to_le_bytes());
        noisy[pkt_off + 8] = 5;
        noisy[pkt_off + 46] = crc8(&noisy[pkt_off..pkt_off + 46]);
        let (clr, near) = evaluate_ld19_scan(&noisy);
        assert!(!clr.reflex_veto, "conf=5 glint must not trip reflex_veto");
        assert!(
            near.is_empty(),
            "conf=5 glint must be stripped from near_points: {near:?}"
        );
    }

    #[test]
    fn slam_closed_360_orbit_eliminates_carpet_slip_and_unwraps_full_rotation() {
        let mut sup = MotionSupervisor::new(true);
        let clear = synth_ld19_rev(1500);
        let _ = sup.observe_lidar(100, &clear);
        let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));

        // Seed an arbitrary non-zero SLAM pose (heading 135° tests world->local rotation + 360° wrap).
        let start_x = 0.45_f64;
        let start_y = -0.25_f64;
        let start_h = 135.0_f64;
        let mut slam_rev = 10_u64;
        sup.set_world_pose(Some(WorldPoseSample {
            x_m: start_x,
            y_m: start_y,
            heading_deg: start_h,
            map_revision: slam_rev,
        }));

        // 10-waypoint CW closed circle of ground radius R = 0.23 m centered at local (0, +0.23).
        let r = 0.23_f64;
        let mut wps = Vec::new();
        for k in 1..=10 {
            if k < 10 {
                let th = (k as f64 / 10.0) * std::f64::consts::TAU;
                wps.push((r * th.sin(), r * (1.0 - th.cos())));
            } else {
                wps.push((0.0, 0.0));
            }
        }
        let _ = sup
            .start_step(110, StepMove::path(wps).unwrap())
            .expect("SLAM-closed 360° CW orbit starts");

        // Simulate 20% carpet wheel scrub: real ground displacement is 0.80 * wheel displacement,
        // while 5 Hz LiDAR SLAM provides true ground pose corrections every 200 ms.
        const CARPET_SLIP: f64 = 0.80;
        let mut el = 0.0_f64;
        let mut er = 0.0_f64;
        let mut true_x = start_x;
        let mut true_y = start_y;
        let mut true_h = start_h;
        let mut finished = None;
        for step_i in 1..=520_u64 {
            let t = 110 + step_i * 50;
            let l_mps = sup.cmd_left_mps;
            let r_mps = sup.cmd_right_mps;
            let ds_enc = 0.5 * (l_mps + r_mps) * 0.05;
            let omega_dps = ((l_mps - r_mps) / EFFECTIVE_ARC_TRACK_WIDTH_M).to_degrees();
            let mid_h = (true_h + 0.5 * omega_dps * 0.05).to_radians();
            true_x += (ds_enc * CARPET_SLIP) * mid_h.sin();
            true_y += (ds_enc * CARPET_SLIP) * mid_h.cos();
            true_h = (true_h + omega_dps * 0.05).rem_euclid(360.0);

            // Inject a 5 Hz SLAM update (every 4 ticks = 200 ms); once inject a bogus 0.90 m outlier
            // to verify the sanity gate ignores wild scan-match spikes.
            if step_i.is_multiple_of(4) {
                slam_rev += 1;
                if step_i == 40 {
                    sup.set_world_pose(Some(WorldPoseSample {
                        x_m: true_x + 0.90,
                        y_m: true_y,
                        heading_deg: true_h,
                        map_revision: slam_rev,
                    }));
                } else {
                    sup.set_world_pose(Some(WorldPoseSample {
                        x_m: true_x,
                        y_m: true_y,
                        heading_deg: true_h,
                        map_revision: slam_rev,
                    }));
                }
            }
            if step_i.is_multiple_of(2) {
                let _ = sup.observe_lidar(t, &clear);
            }
            el += (l_mps * 0.05 * 100.0) / CM_PER_TICK;
            er += (r_mps * 0.05 * 100.0) / CM_PER_TICK;
            let gz = (omega_dps * GYRO_Z_LSB_PER_CW_DPS).round() as i64;
            if let Some(done) = sup
                .observe_telemetry(tel(
                    t,
                    11.80,
                    l_mps,
                    r_mps,
                    el.round() as i64,
                    er.round() as i64,
                    gz,
                ))
                .completed_step
            {
                finished = Some(done);
                break;
            }
            if let Some(done) = sup.tick(t).completed_step {
                finished = Some(done);
                break;
            }
        }

        let done = finished.expect("SLAM-closed 360° orbit should complete");
        assert_eq!(done.stop_reason, StopReason::TargetReached);
        assert!(done.settled_at_rest);
        assert!(
            done.slam_corrections >= 20,
            "expected >= 20 5 Hz SLAM fixes across full loop, got {}",
            done.slam_corrections
        );
        assert!(
            done.gyro_deg > 315.0,
            "expected unwrapped full CW loop yaw > +315°, got {:.1}°",
            done.gyro_deg
        );
        let closure_err_m = (true_x - start_x).hypot(true_y - start_y);
        assert!(
            closure_err_m <= 0.045,
            "real ground pose should return within 4.5 cm of start despite 20% carpet scrub (err={closure_err_m:.3} m)"
        );
    }

    #[test]
    fn finish_heading_is_optional_relative_and_forward_facing() {
        let pts = vec![(0.15, 0.), (0.15, 0.2)];
        let plain = StepMove::path(pts.clone()).unwrap();
        assert_eq!(
            plain,
            StepMove::path_with_heading(pts.clone(), None).unwrap()
        );
        assert!(!plain.spec_string().contains('@'));
        assert!(
            StepMove::path_with_heading(pts.clone(), Some(90.))
                .unwrap()
                .spec_string()
                .ends_with("@+90deg")
        );
        for h in [f64::NAN, f64::INFINITY, 181., -181., 0., -90.] {
            assert!(StepMove::path_with_heading(pts.clone(), Some(h)).is_err());
        }
        assert!(StepMove::path_with_heading(vec![(0.1, 0.)], Some(0.)).is_err());
        let k = finish_curvature(0.14, 0.02, 1., 0., -1.);
        assert!(k > 0.);
        assert!((finish_curvature(-0.02, 0.14, 91., 90., -1.) - k).abs() < 1e-8);
        assert!((finish_curvature(0.14, -0.02, -1., 0., 1.) + k).abs() < 1e-8);
        assert_eq!(finish_curvature(0.35, 0., 0., 0., 1.2), 1.2);
        assert_eq!(finish_curvature(-0.05, 0., 0., 0., 1.2), 1.2);
    }

    #[test]
    fn figure_eight_inset_completes_both_lobes_and_settles_on_completion_or_abort() {
        // Exact 12-waypoint B (`inset-nominal`) figure-eight course (two 18 cm lobes: CW front-right,
        // crossing through origin (0, 0) at waypoint 6, then CCW rear-left finishing at (0, 0)).
        let inset_nominal: Vec<(f64, f64)> = vec![
            (0.262, 0.020),
            (0.358, 0.152),
            (0.307, 0.307),
            (0.152, 0.358),
            (0.020, 0.262),
            (0.000, 0.000),
            (-0.020, -0.262),
            (-0.152, -0.358),
            (-0.307, -0.307),
            (-0.358, -0.152),
            (-0.262, -0.020),
            (0.000, 0.000),
        ];
        let inset_mirror: Vec<(f64, f64)> = inset_nominal.iter().map(|&(x, y)| (x, -y)).collect();

        // Verify curvature preview sees Lobe 2's curvature across the 0.262 m collinear crossover leg.
        let cross_preview_kappa = path_upcoming_curvature(&inset_nominal, 5, 0.01, 0.12);
        assert!(
            cross_preview_kappa > 3.5,
            "curvature preview must see upcoming Lobe 2 curve across the crossover (got {cross_preview_kappa:.2} rad/m)"
        );

        for (label, wps, heading) in [
            ("inset-nominal", inset_nominal.clone(), None),
            ("inset-mirror", inset_mirror.clone(), None),
            ("heading-nominal", inset_nominal.clone(), Some(0.0)),
            ("heading-mirror", inset_mirror, Some(0.0)),
        ] {
            let mv = StepMove::path_with_heading(wps, heading)
                .expect("12-waypoint figure eight must parse cleanly");
            let mut sup = MotionSupervisor::new(true);
            let clear = synth_ld19_rev(1500);
            let _ = sup.observe_lidar(200, &clear);
            let _ = sup.observe_telemetry(tel(200, 11.80, 0.0, 0.0, 0, 0, 0));
            let _ = sup.start_step(210, mv).expect("figure eight starts");

            let (mut el, mut er) = (0.0_f64, 0.0_f64);
            let mut max_path_idx = 0usize;
            let mut saw_cw_turn = false;
            let mut saw_ccw_turn = false;
            let mut pivot_ticks = 0usize;
            let mut min_wheel_cmd = f64::INFINITY;
            let mut min_crossing_m = f64::INFINITY;
            let mut saw_zero_cmd_on_finish = false;
            let mut finished = None;

            for step_i in 1..=560_u64 {
                let t = 210 + step_i * 50;
                if step_i.is_multiple_of(2) {
                    let _ = sup.observe_lidar(t, &clear);
                }
                let (l_mps, r_mps) = (sup.cmd_left_mps, sup.cmd_right_mps);
                if let Mode::Step(st) = &sup.mode
                    && matches!(st.phase, StepPhase::Driving)
                {
                    max_path_idx = max_path_idx.max(st.path_idx);
                    if st.waypoint_aligning {
                        pivot_ticks += 1;
                    }
                    if step_i > 1 {
                        min_wheel_cmd = min_wheel_cmd.min(l_mps.min(r_mps));
                    }
                    if st.path_idx == 5 || st.path_idx == 6 {
                        min_crossing_m = min_crossing_m.min(st.local_x_m.hypot(st.local_y_m));
                    }
                }
                el += (l_mps * 0.05 * 100.0) / CM_PER_TICK;
                er += (r_mps * 0.05 * 100.0) / CM_PER_TICK;
                let omega_dps = ((l_mps - r_mps) / EFFECTIVE_ARC_TRACK_WIDTH_M).to_degrees();
                if omega_dps > 15.0 {
                    saw_cw_turn = true;
                }
                if omega_dps < -15.0 {
                    saw_ccw_turn = true;
                }
                let gz = (omega_dps * GYRO_Z_LSB_PER_CW_DPS).round() as i64;
                let tel_out = sup.observe_telemetry(tel(
                    t,
                    11.80,
                    l_mps,
                    r_mps,
                    el.round() as i64,
                    er.round() as i64,
                    gz,
                ));
                if tel_out.uart_lines.iter().any(|l| l == ESP32_ZERO_CMD) {
                    saw_zero_cmd_on_finish = true;
                }
                let done = tel_out.completed_step.or_else(|| {
                    let tick_out = sup.tick(t);
                    if tick_out.uart_lines.iter().any(|l| l == ESP32_ZERO_CMD) {
                        saw_zero_cmd_on_finish = true;
                    }
                    tick_out.completed_step
                });
                if let Some(done) = done {
                    finished = Some(done);
                    break;
                }
            }

            let done = finished.unwrap_or_else(|| panic!("{label} should complete and settle"));
            assert_eq!(done.stop_reason, StopReason::TargetReached, "{label}");
            assert!(done.settled_at_rest, "{label} must settle at rest");
            if heading.is_some() {
                assert!(
                    done.final_heading_error_deg.unwrap().abs() < 3.0,
                    "{label}: {}°",
                    done.gyro_deg
                );
            } else {
                assert_eq!(done.final_heading_error_deg, None);
            }
            assert!(
                done.duration_ms <= 23_000,
                "{label} should finish with >= 3 s margin inside 26 s budget (got {} ms)",
                done.duration_ms
            );
            assert_eq!(
                max_path_idx, 11,
                "{label} must advance through waypoint 6 and finish on waypoint 12 (max_idx={max_path_idx})"
            );
            assert!(
                saw_cw_turn && saw_ccw_turn,
                "{label} must exercise both CW and CCW lobes"
            );
            assert_eq!(pivot_ticks, 0, "{label} must not enter in-place pivot");
            assert!(
                min_wheel_cmd >= INNER_WHEEL_ROLL_MIN_MPS - 1e-6,
                "{label} must maintain rolling inner wheel >= {INNER_WHEEL_ROLL_MIN_MPS} m/s (got {min_wheel_cmd:.3})"
            );
            assert!(
                min_crossing_m <= 0.030,
                "{label} middle pass should cross within 3.0 cm of origin (got {:.2} cm)",
                min_crossing_m * 100.0
            );
            assert!(
                saw_zero_cmd_on_finish,
                "{label} must emit ESP32_ZERO_CMD on stop"
            );
            assert_eq!((sup.cmd_left_mps, sup.cmd_right_mps), (0.0, 0.0));
        }

        // Verify mid-figure-eight operator abort immediately zeroes commands and achieves verified rest.
        let mv = StepMove::path_with_heading(inset_nominal, Some(0.0)).unwrap();
        let mut sup = MotionSupervisor::new(true);
        let clear = synth_ld19_rev(1500);
        let _ = sup.observe_lidar(200, &clear);
        let _ = sup.observe_telemetry(tel(200, 11.80, 0.0, 0.0, 0, 0, 0));
        let _ = sup.start_step(210, mv).unwrap();
        let (mut el, mut er) = (0.0_f64, 0.0_f64);
        for step_i in 1..=20_u64 {
            let t = 210 + step_i * 50;
            if step_i % 2 == 0 {
                let _ = sup.observe_lidar(t, &clear);
            }
            let (l, r) = (sup.cmd_left_mps, sup.cmd_right_mps);
            el += (l * 0.05 * 100.0) / CM_PER_TICK;
            er += (r * 0.05 * 100.0) / CM_PER_TICK;
            let _ =
                sup.observe_telemetry(tel(t, 11.80, l, r, el.round() as i64, er.round() as i64, 0));
            let _ = sup.tick(t);
        }
        assert!(
            matches!(sup.mode, Mode::Step(_)),
            "path must still be actively driving before operator abort"
        );
        let abort_t = 210 + 21 * 50;
        let stop_out = sup.stop(abort_t, StopReason::OperatorStop);
        assert!(stop_out.uart_lines.iter().any(|l| l == ESP32_ZERO_CMD));
        assert_eq!((sup.cmd_left_mps, sup.cmd_right_mps), (0.0, 0.0));
        let mut aborted = None;
        for settle_i in 1..=10_u64 {
            let t = abort_t + settle_i * 50;
            if let Some(done) = sup
                .observe_telemetry(tel(
                    t,
                    11.80,
                    0.0,
                    0.0,
                    el.round() as i64,
                    er.round() as i64,
                    0,
                ))
                .completed_step
                .or_else(|| sup.tick(t).completed_step)
            {
                aborted = Some(done);
                break;
            }
        }
        let aborted = aborted.expect("mid-path abort must settle at verified rest");
        assert_eq!(aborted.stop_reason, StopReason::OperatorStop);
        assert!(aborted.settled_at_rest);
    }

    /// Synthesize a 360° LD19 revolution as observed from `(rx_fwd, ry_right, yaw_deg)` against
    /// a set of world-frame circular obstacles `(ox_fwd, oy_right, radius_m)` inside an open room.
    fn synth_ld19_world_obstacles(
        rx_fwd: f64,
        ry_right: f64,
        yaw_deg: f64,
        obstacles: &[(f64, f64, f64)],
        room_r_m: f64,
    ) -> Vec<u8> {
        let yaw_rad = yaw_deg.to_radians();
        let (sin_y, cos_y) = yaw_rad.sin_cos();
        // Scanner sits SCANNER_FORWARD_OFFSET_M ahead of chassis center.
        let sx = rx_fwd + SCANNER_FORWARD_OFFSET_M * cos_y;
        let sy = ry_right + SCANNER_FORWARD_OFFSET_M * sin_y;

        let mut out = Vec::new();
        for step in 0..36usize {
            let start_deg = (step * 10) as f64;
            let end_deg = start_deg + 9.1667;
            let mut pkt = [0u8; 47];
            pkt[0] = 0x54;
            pkt[1] = 0x2c;
            pkt[2..4].copy_from_slice(&3600u16.to_le_bytes());
            pkt[4..6].copy_from_slice(&((start_deg * 100.0).round() as u16).to_le_bytes());
            for i in 0..12usize {
                let raw_deg = (start_deg + (i as f64 / 11.0) * (end_deg - start_deg)) % 360.0;
                // Bearing clockwise from rover forward (FORWARD_DEG = 270°).
                let brg_rad = (raw_deg - FORWARD_DEG).to_radians();
                let world_ang = yaw_rad + brg_rad;
                let dir_x = world_ang.cos();
                let dir_y = world_ang.sin();
                let mut best_d = room_r_m;
                for &(ox, oy, r) in obstacles {
                    let vx = ox - sx;
                    let vy = oy - sy;
                    let proj = vx * dir_x + vy * dir_y;
                    if proj <= 0.0 {
                        continue;
                    }
                    let perp2 = vx * vx + vy * vy - proj * proj;
                    if perp2 < r * r {
                        let hit = proj - (r * r - perp2).sqrt();
                        if hit > 0.05 && hit < best_d {
                            best_d = hit;
                        }
                    }
                }
                let mm = (best_d * 1000.0).round().clamp(50.0, 12_000.0) as u16;
                let pos = 6 + i * 3;
                pkt[pos..pos + 2].copy_from_slice(&mm.to_le_bytes());
                pkt[pos + 2] = 210;
            }
            pkt[42..44].copy_from_slice(&((end_deg * 100.0).round() as u16).to_le_bytes());
            pkt[44..46].copy_from_slice(&(step as u16).to_le_bytes());
            pkt[46] = crc8(&pkt[..46]);
            out.extend_from_slice(&pkt);
        }
        out
    }

    #[test]
    fn arc_fan_nudge_bends_around_protruding_lidar_pylon_and_reaches_goal() {
        // Protruding 4 cm pylon sitting 8 cm right of centerline at x_fwd = 0.34 m: a straight
        // line to (0.72, 0.0) would collide, while reactive arc-fan nudging bends left around it.
        let pylon = (0.34_f64, 0.08_f64, 0.04_f64);
        let mut sup = MotionSupervisor::new(true);
        let init_scan = synth_ld19_world_obstacles(0.0, 0.0, 0.0, &[pylon], 2.0);
        let _ = sup.observe_lidar(100, &init_scan);
        let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));

        let mv = StepMove::path(vec![(0.36, 0.0), (0.72, 0.0)]).unwrap();
        let _ = sup.start_step(110, mv).unwrap();

        let (mut rx, mut ry, mut yaw_deg) = (0.0_f64, 0.0_f64, 0.0_f64);
        let (mut el, mut er) = (0.0_f64, 0.0_f64);
        let mut min_center_dist = f64::INFINITY;
        let mut finished = None;

        for tick_i in 1..=260_u64 {
            let t = 110 + tick_i * 50;
            let (l, r) = (sup.cmd_left_mps, sup.cmd_right_mps);
            let v = 0.5 * (l + r);
            let omega_rps = (l - r) / EFFECTIVE_ARC_TRACK_WIDTH_M;
            let mid_yaw = (yaw_deg + 0.5 * omega_rps.to_degrees() * 0.05).to_radians();
            rx += v * 0.05 * mid_yaw.cos();
            ry += v * 0.05 * mid_yaw.sin();
            yaw_deg += omega_rps.to_degrees() * 0.05;
            el += (l * 0.05 * 100.0) / CM_PER_TICK;
            er += (r * 0.05 * 100.0) / CM_PER_TICK;
            min_center_dist = min_center_dist.min((rx - pylon.0).hypot(ry - pylon.1));

            if tick_i % 2 == 0 {
                let scan = synth_ld19_world_obstacles(rx, ry, yaw_deg, &[pylon], 2.0);
                let _ = sup.observe_lidar(t, &scan);
            }
            let gz_raw = (omega_rps.to_degrees() * GYRO_Z_LSB_PER_CW_DPS).round() as i64;
            let out_tel = sup.observe_telemetry(tel(
                t,
                11.80,
                l,
                r,
                el.round() as i64,
                er.round() as i64,
                gz_raw,
            ));
            let out_tick = sup.tick(t);
            if let Some(done) = out_tel.completed_step.or(out_tick.completed_step) {
                finished = Some(done);
                break;
            }
        }

        let done = finished.expect("nudged waypoint should complete and settle");
        assert_eq!(
            done.stop_reason,
            StopReason::TargetReached,
            "protruding pylon should be smoothly avoided, not vetoed: {:?}",
            done.veto_detail
        );
        assert!(done.settled_at_rest);
        assert!(
            done.nudge_ticks > 0,
            "expected reactive arc-fan nudge ticks > 0"
        );
        assert!(
            min_center_dist >= ROVER_HALF_WIDTH_M + pylon.2 - 0.005,
            "rover clipped pylon: min center dist = {min_center_dist:.3} m"
        );
        let trace = sup.last_trace().expect("trace recorded");
        assert!(
            trace["events"]
                .as_array()
                .unwrap()
                .iter()
                .any(|e| e["kind"] == "nudge"),
            "trace should record nudge avoidance events for Motion Lab"
        );
    }

    #[test]
    fn arc_fan_nudge_avoids_virtual_low_obstacle_identically_to_lidar() {
        // Completely open LiDAR room (2.0 m), with an invisible below-LiDAR floor box at
        // (x_fwd = 0.34, y_right = -0.07) radius 0.04 m -> must nudge right and reach goal.
        let box_world = (0.34_f64, -0.07_f64, 0.04_f64);
        let mut sup = MotionSupervisor::new(true);
        let clear = synth_ld19_rev(2000);
        let project_box = |rx: f64, ry: f64, yaw_deg: f64| -> Vec<(f32, f32)> {
            let (sin_y, cos_y) = yaw_deg.to_radians().sin_cos();
            let mut pts = Vec::new();
            for i in 0..12 {
                let ang = (i as f64 / 12.0) * std::f64::consts::TAU;
                let wx = box_world.0 + box_world.2 * ang.cos();
                let wy = box_world.1 + box_world.2 * ang.sin();
                let df = wx - rx;
                let dr = wy - ry;
                // Body frame: (x_right, y_fwd).
                let b_fwd = df * cos_y + dr * sin_y;
                let b_right = -df * sin_y + dr * cos_y;
                pts.push((b_right as f32, b_fwd as f32));
            }
            pts
        };
        sup.set_virtual_obstacles(project_box(0.0, 0.0, 0.0));
        let _ = sup.observe_lidar(100, &clear);
        let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));

        let _ = sup
            .start_step(110, StepMove::path(vec![(0.36, 0.0), (0.72, 0.0)]).unwrap())
            .unwrap();

        let (mut rx, mut ry, mut yaw_deg) = (0.0_f64, 0.0_f64, 0.0_f64);
        let (mut el, mut er) = (0.0_f64, 0.0_f64);
        let mut min_center_dist = f64::INFINITY;
        let mut finished = None;

        for tick_i in 1..=260_u64 {
            let t = 110 + tick_i * 50;
            let (l, r) = (sup.cmd_left_mps, sup.cmd_right_mps);
            let v = 0.5 * (l + r);
            let omega_rps = (l - r) / EFFECTIVE_ARC_TRACK_WIDTH_M;
            let mid_yaw = (yaw_deg + 0.5 * omega_rps.to_degrees() * 0.05).to_radians();
            rx += v * 0.05 * mid_yaw.cos();
            ry += v * 0.05 * mid_yaw.sin();
            yaw_deg += omega_rps.to_degrees() * 0.05;
            el += (l * 0.05 * 100.0) / CM_PER_TICK;
            er += (r * 0.05 * 100.0) / CM_PER_TICK;
            min_center_dist = min_center_dist.min((rx - box_world.0).hypot(ry - box_world.1));

            sup.set_virtual_obstacles(project_box(rx, ry, yaw_deg));
            if tick_i % 2 == 0 {
                let _ = sup.observe_lidar(t, &clear);
            }
            let gz_raw = (omega_rps.to_degrees() * GYRO_Z_LSB_PER_CW_DPS).round() as i64;
            let out_tel = sup.observe_telemetry(tel(
                t,
                11.80,
                l,
                r,
                el.round() as i64,
                er.round() as i64,
                gz_raw,
            ));
            let out_tick = sup.tick(t);
            if let Some(done) = out_tel.completed_step.or(out_tick.completed_step) {
                finished = Some(done);
                break;
            }
        }

        let done = finished.expect("virtual-obstacle nudged waypoint should complete");
        assert_eq!(done.stop_reason, StopReason::TargetReached);
        assert!(done.nudge_ticks > 0);
        assert!(
            min_center_dist >= ROVER_HALF_WIDTH_M + box_world.2 - 0.005,
            "rover clipped virtual low obstacle: min dist = {min_center_dist:.3} m"
        );
    }

    #[test]
    fn arc_fan_immediately_vetoes_genuinely_blocked_corridor() {
        let mut sup = MotionSupervisor::new(true);
        let clear = synth_ld19_rev(1500);
        let _ = sup.observe_lidar(100, &clear);
        let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));
        let _ = sup
            .start_step(110, StepMove::waypoint(0.55, 0.0).unwrap())
            .unwrap();

        // Suddenly drop a continuous wall right across the corridor 19 cm ahead (no feasible arc).
        let wall = synth_ld19_rev(190);
        let out_lidar = sup.observe_lidar(160, &wall);
        let out_tick = sup.tick(160);
        assert!(
            out_lidar
                .uart_lines
                .iter()
                .chain(out_tick.uart_lines.iter())
                .any(|l| l == ESP32_ZERO_CMD),
            "blocked corridor must immediately emit ESP32_ZERO_CMD"
        );
        assert_eq!(
            sup.status(160).last_stop_reason,
            Some(StopReason::ObstacleVeto)
        );
    }

    #[test]
    fn nose_blocked_off_axis_path_pivots_clear_before_rolling_around_box() {
        let mut sup = MotionSupervisor::new(true);
        let clear = synth_ld19_rev(1500);
        // Box directly in front of Mouse's nose (28 cm ahead, 8 cm radius -> 20 cm surface).
        let box_world = (0.28_f64, 0.0_f64, 0.08_f64);
        let project_box = |rx: f64, ry: f64, yaw_deg: f64| -> Vec<(f32, f32)> {
            let (s, c) = yaw_deg.to_radians().sin_cos();
            let dx = box_world.0 - rx;
            let dy = box_world.1 - ry;
            let fwd = dx * c + dy * s;
            let right = -dx * s + dy * c;
            let mut pts = vec![(right as f32, fwd as f32)];
            for i in 0..8 {
                let ang = (i as f64 / 8.0) * std::f64::consts::TAU;
                pts.push((
                    (right + box_world.2 * ang.cos()) as f32,
                    (fwd + box_world.2 * ang.sin()) as f32,
                ));
            }
            pts
        };
        sup.set_virtual_obstacles(project_box(0.0, 0.0, 0.0));
        let _ = sup.observe_lidar(100, &clear);
        let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));

        // Straight ahead into the box must still be rejected immediately with 409.
        let straight_err = sup
            .start_step(105, StepMove::waypoint(0.55, 0.0).unwrap())
            .expect_err("straight waypoint into nose obstacle must be rejected");
        assert_eq!(straight_err.0, 409);

        // An off-axis planned bypass route (~61 deg right around the box, matching the
        // chamfer-distance clearance planner) pivots in place first until clear, then rolls
        // cleanly around the box to the destination.
        let _ = sup
            .start_step(
                110,
                StepMove::path(vec![
                    (0.12, 0.22),
                    (0.30, 0.36),
                    (0.50, 0.34),
                    (0.68, 0.18),
                    (0.78, 0.02),
                ])
                .unwrap(),
            )
            .expect("off-axis bypass path should align in place and launch");

        let (mut rx, mut ry, mut yaw_deg) = (0.0_f64, 0.0_f64, 0.0_f64);
        let (mut el, mut er) = (0.0_f64, 0.0_f64);
        let mut saw_in_place_pivot = false;
        let mut min_center_dist = f64::INFINITY;
        let mut finished = None;

        for tick_i in 1..=360_u64 {
            let t = 110 + tick_i * 50;
            let (l, r) = (sup.cmd_left_mps, sup.cmd_right_mps);
            if l > 0.02 && r < -0.02 {
                saw_in_place_pivot = true;
            }
            let v = 0.5 * (l + r);
            let track = if l * r < 0.0 {
                EFFECTIVE_PIVOT_TRACK_WIDTH_M
            } else {
                EFFECTIVE_ARC_TRACK_WIDTH_M
            };
            let omega_rps = (l - r) / track;
            let mid_yaw = (yaw_deg + 0.5 * omega_rps.to_degrees() * 0.05).to_radians();
            rx += v * 0.05 * mid_yaw.cos();
            ry += v * 0.05 * mid_yaw.sin();
            yaw_deg += omega_rps.to_degrees() * 0.05;
            el += (l * 0.05 * 100.0) / CM_PER_TICK;
            er += (r * 0.05 * 100.0) / CM_PER_TICK;
            min_center_dist = min_center_dist.min((rx - box_world.0).hypot(ry - box_world.1));

            sup.set_virtual_obstacles(project_box(rx, ry, yaw_deg));
            if tick_i % 2 == 0 {
                let _ = sup.observe_lidar(t, &clear);
            }
            let gz_raw = (omega_rps.to_degrees() * GYRO_Z_LSB_PER_CW_DPS).round() as i64;
            let out_tel = sup.observe_telemetry(tel(
                t,
                11.80,
                l,
                r,
                el.round() as i64,
                er.round() as i64,
                gz_raw,
            ));
            let out_tick = sup.tick(t);
            if let Some(done) = out_tel.completed_step.or(out_tick.completed_step) {
                finished = Some(done);
                break;
            }
        }

        let done = finished.expect("nose-blocked off-axis bypass path should complete");
        assert!(
            saw_in_place_pivot,
            "expected initial in-place alignment pivot away from nose obstacle"
        );
        assert_eq!(done.stop_reason, StopReason::TargetReached);
        assert!(
            min_center_dist >= ROVER_HALF_WIDTH_M + box_world.2,
            "rover clipped nose box during bypass: min dist = {min_center_dist:.3} m"
        );
    }

    #[test]
    fn final_transmitted_wheel_cmd_never_violates_min_clearance_under_slew() {
        let mut sup = MotionSupervisor::new(true);
        let clear = synth_ld19_rev(1500);
        let _ = sup.observe_lidar(100, &clear);
        let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));

        // Cruise straight ahead so cur_omega_rps = 0.0 and prev_diff_mps = 0.0.
        let _ = sup
            .start_step(110, StepMove::waypoint(0.55, 0.0).unwrap())
            .unwrap();
        for tick_i in 1..=6_u64 {
            let t = 110 + tick_i * 50;
            let _ = sup.observe_lidar(t, &clear);
            let _ = sup.observe_telemetry(tel(
                t,
                11.80,
                sup.cmd_left_mps,
                sup.cmd_right_mps,
                (tick_i as i64) * 60,
                (tick_i as i64) * 60,
                0,
            ));
            let _ = sup.tick(t);
        }

        // Suddenly place a tight protruding obstacle along the straight centerline that requires
        // an immediate steering jump (intermediate slewed omega values fall below 3.5 cm margin).
        let obs_pts: Vec<(f32, f32)> = vec![
            (0.06, 0.22),
            (0.08, 0.22),
            (0.06, 0.26),
            (0.08, 0.26),
            (0.03, 0.24),
        ];
        sup.set_virtual_obstacles(obs_pts.clone());
        let t_obs = 460;
        let _ = sup.observe_lidar(t_obs, &clear);
        let out_tel = sup.observe_telemetry(tel(t_obs, 11.80, 0.16, 0.16, 400, 400, 0));
        let out_tick = sup.tick(t_obs);

        // Parse EVERY emitted T=1 wheel command and verify its actual kinematic (v, omega)
        // satisfies CURVED_ARC_MIN_MARGIN_M (3.5 cm) whenever moving forward.
        let mut checked_nonzero = false;
        for line in out_tel.uart_lines.iter().chain(out_tick.uart_lines.iter()) {
            let v: Value = serde_json::from_str(line.trim()).unwrap();
            if v["T"].as_i64() == Some(1) {
                let l = v["L"].as_f64().unwrap();
                let r = v["R"].as_f64().unwrap();
                let v_kin = 0.5 * (l + r);
                let omega_kin = (l - r) / EFFECTIVE_ARC_TRACK_WIDTH_M;
                if v_kin > 1e-4 {
                    checked_nonzero = true;
                    let margin = curved_arc_min_margin_m(&obs_pts, v_kin, omega_kin, 0.0)
                        .unwrap_or(f64::INFINITY);
                    assert!(
                        margin >= CURVED_ARC_MIN_MARGIN_M - 1e-6,
                        "slewed wheel command L={l:.3} R={r:.3} (v={v_kin:.3}, w={omega_kin:+.3}) violated 3.5 cm clearance: margin={margin:.4} m"
                    );
                }
            }
        }
        assert!(
            checked_nonzero || sup.status(t_obs).last_stop_reason == Some(StopReason::ObstacleVeto),
            "expected either a verified safe avoidance command or immediate ObstacleVeto"
        );
    }

    #[test]
    fn missing_lidar_coverage_rejects_off_axis_waypoint_without_pivoting() {
        let mut sup = MotionSupervisor::new(true);
        // Empty / all-zero LD19 scan -> zero valid laser returns (forward_coverage_ok == false).
        let empty_scan: Vec<u8> = Vec::new();
        let _ = sup.observe_lidar(100, &empty_scan);
        let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));

        // 45-deg off-axis waypoint must be rejected with 409 and MUST NOT trigger blind pivot.
        let err = sup
            .start_step(110, StepMove::waypoint(0.30, 0.30).unwrap())
            .expect_err("missing LiDAR coverage must refuse 45-deg waypoint");
        assert_eq!(err.0, 409);
        assert!(
            err.1.contains("coverage"),
            "expected coverage error, got: {}",
            err.1
        );
        assert!(
            sup.is_idle(),
            "supervisor must stay idle, not start pivoting"
        );
        assert_eq!(sup.cmd_left_mps, 0.0);
        assert_eq!(sup.cmd_right_mps, 0.0);
    }

    #[test]
    fn rolling_path_append_and_splice_transition_smoothly_without_stopping_or_slam_jump() {
        let mut sup = MotionSupervisor::new(true);
        let clear = synth_ld19_rev(1800);
        let start_world = WorldPoseSample {
            x_m: 1.0,
            y_m: -0.5,
            heading_deg: 25.0,
            map_revision: 10,
        };
        sup.set_world_pose(Some(start_world));
        let _ = sup.observe_lidar(100, &clear);
        let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));

        // Start a curving half-orbit arc with an active 4 s rolling lease.
        let initial_wps = vec![(0.20, 0.06), (0.36, 0.22), (0.42, 0.44)];
        let (step_id, _) = sup
            .start_step_with_lease(110, StepMove::path(initial_wps).unwrap(), Some(4_000))
            .unwrap();
        assert_eq!(step_id, 1);

        let (sin_s, cos_s) = start_world.heading_deg.to_radians().sin_cos();
        let local_to_world = |lx: f64, ly: f64| -> (f64, f64) {
            (
                start_world.x_m + lx * sin_s + ly * cos_s,
                start_world.y_m + lx * cos_s - ly * sin_s,
            )
        };

        let (mut rx, mut ry, mut yaw_deg) = (0.0_f64, 0.0_f64, 0.0_f64);
        let (mut el, mut er) = (0.0_f64, 0.0_f64);
        let mut appended = false;
        let mut spliced = false;
        let mut min_v_after_launch = f64::INFINITY;
        let mut slam_rev = start_world.map_revision;
        let mut finished = None;
        let mut splice_goal_local = (0.0_f64, 0.0_f64);

        for tick_i in 1..=360_u64 {
            let t = 110 + tick_i * 50;
            let (l, r) = (sup.cmd_left_mps, sup.cmd_right_mps);
            let v = 0.5 * (l + r);
            if tick_i >= 8 && finished.is_none() {
                // Only inspect cruise/boundary velocity prior to the final arrival taper.
                let st_now = sup.status(t);
                if st_now.path_remaining_m.unwrap_or(0.0) > 0.18 {
                    min_v_after_launch = min_v_after_launch.min(v);
                }
            }
            // Simulate mild 12% carpet yaw scrub corrected continuously by 5 Hz SLAM updates.
            let omega_rps = 0.88 * (l - r) / EFFECTIVE_ARC_TRACK_WIDTH_M;
            let mid_yaw = (yaw_deg + 0.5 * omega_rps.to_degrees() * 0.05).to_radians();
            rx += v * 0.05 * mid_yaw.cos();
            ry += v * 0.05 * mid_yaw.sin();
            yaw_deg += omega_rps.to_degrees() * 0.05;
            el += (l * 0.05 * 100.0) / CM_PER_TICK;
            er += (r * 0.05 * 100.0) / CM_PER_TICK;

            if tick_i % 2 == 0 {
                let _ = sup.observe_lidar(t, &clear);
            }
            if tick_i % 4 == 0 {
                slam_rev += 1;
                let (wx, wy) = local_to_world(rx, ry);
                sup.set_world_pose(Some(WorldPoseSample {
                    x_m: wx,
                    y_m: wy,
                    heading_deg: start_world.heading_deg + yaw_deg,
                    map_revision: slam_rev,
                }));
            }
            let gz_raw = (omega_rps.to_degrees() * GYRO_Z_LSB_PER_CW_DPS).round() as i64;
            let out_tel = sup.observe_telemetry(tel(
                t,
                11.80,
                l,
                r,
                el.round() as i64,
                er.round() as i64,
                gz_raw,
            ));
            let out_tick = sup.tick(t);
            if let Some(done) = out_tel.completed_step.or(out_tick.completed_step) {
                finished = Some(done);
                break;
            }

            // Mid-orbit: append a smooth tangent exit + corner in tail frame without stopping.
            if !appended && tick_i == 30 {
                let (res, _) = sup.modify_active_path(
                    t,
                    PathQueueMode::Append,
                    PathWaypointFrame::Tail,
                    &[(0.26, 0.0), (0.48, -0.18)],
                    Some(4_000),
                    Some(step_id),
                );
                let upd = res.expect("append tangent exit onto active orbit");
                assert_eq!(upd.splices, 1);
                assert!(upd.waypoints_remaining >= 3);
                appended = true;
            }

            // During the exit leg: splice a world-frame corner turn seamlessly via SLAM anchor!
            if appended && !spliced && tick_i == 75 {
                let (s_y, c_y) = yaw_deg.to_radians().sin_cos();
                let wp1_local = (rx + 0.24 * c_y - 0.06 * s_y, ry + 0.24 * s_y + 0.06 * c_y);
                let wp2_local = (rx + 0.44 * c_y + 0.16 * s_y, ry + 0.44 * s_y - 0.16 * c_y);
                splice_goal_local = wp2_local;
                let w1 = local_to_world(wp1_local.0, wp1_local.1);
                let w2 = local_to_world(wp2_local.0, wp2_local.1);
                let (res, _) = sup.modify_active_path(
                    t,
                    PathQueueMode::Splice,
                    PathWaypointFrame::World,
                    &[w1, w2],
                    Some(5_000),
                    Some(step_id),
                );
                let upd = res.expect("world-frame splice mid-motion");
                assert_eq!(upd.splices, 2);
                assert_eq!(upd.waypoints_remaining, 2);
                spliced = true;
            }
        }

        assert!(appended && spliced, "both append and splice must run");
        let done = finished.expect("chained orbit + append + world splice should complete");
        assert_eq!(done.stop_reason, StopReason::TargetReached);
        assert!(done.settled_at_rest);
        assert_eq!(done.path_splices, 2);
        assert!(
            done.slam_corrections >= 5,
            "SLAM updates must stay continuous across spliced segments, got {}",
            done.slam_corrections
        );
        assert!(
            min_v_after_launch > 0.06,
            "rover must glide continuously across append/splice boundaries without stopping (min_v={min_v_after_launch:.3} m/s)"
        );
        let final_err = (rx - splice_goal_local.0).hypot(ry - splice_goal_local.1);
        assert!(
            final_err <= 0.07,
            "rover missed spliced world goal by {final_err:.3} m"
        );
    }

    #[test]
    fn rolling_path_lease_expiry_and_obstructed_splice_fail_safe() {
        let mut sup = MotionSupervisor::new(true);
        let clear = synth_ld19_rev(1800);
        let _ = sup.observe_lidar(100, &clear);
        let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));

        let _ = sup
            .start_step_with_lease(
                110,
                StepMove::path(vec![(0.40, 0.0), (0.80, 0.0)]).unwrap(),
                Some(1_000),
            )
            .unwrap();

        // Obstructed splice directly into a virtual obstacle must be rejected with 409 without
        // disturbing the active path.
        let _ = sup.observe_lidar(250, &clear);
        let _ = sup.observe_telemetry(tel(250, 11.80, 0.12, 0.12, 40, 40, 0));
        sup.set_virtual_obstacles(vec![(0.20, 0.14), (0.22, 0.16), (0.18, 0.16)]);
        let (bad_splice, _) = sup.modify_active_path(
            300,
            PathQueueMode::Splice,
            PathWaypointFrame::Rover,
            &[(0.18, 0.22), (0.35, 0.35)],
            Some(1_000),
            None,
        );
        assert_eq!(
            bad_splice.unwrap_err().0,
            409,
            "obstructed splice must fail with 409"
        );
        // Prepending a short waypoint inside the 5.5 cm blend radius must NOT bypass validation!
        for lead in [(0.04, 0.0), (-0.04, 0.0)] {
            let (bypass_splice, _) = sup.modify_active_path(
                305,
                PathQueueMode::Splice,
                PathWaypointFrame::Rover,
                &[lead, (0.18, 0.22), (0.35, 0.35)],
                Some(1_000),
                None,
            );
            assert_eq!(
                bypass_splice.unwrap_err().0,
                409,
                "short leading waypoint {lead:?} must not bypass obstructed splice clearance"
            );
        }
        sup.set_virtual_obstacles(Vec::new());

        // Renew the lease at t=800 ms for +1000 ms (to t=1800 ms) with healthy sensors.
        for t_f in [300u64, 450, 600, 750] {
            let _ = sup.observe_lidar(t_f, &clear);
            let _ = sup.observe_telemetry(tel(t_f, 11.80, 0.12, 0.12, 100, 100, 0));
        }
        let (renewed_res, _) = sup.modify_active_path(
            800,
            PathQueueMode::Renew,
            PathWaypointFrame::Rover,
            &[],
            Some(1_000),
            None,
        );
        let renewed = renewed_res.expect("lease renewal with healthy sensors should succeed");
        assert_eq!(renewed.lease_remaining_ms, Some(1_000));

        // At t=1200 ms (past original 1110 ms lease, before renewed 1800 ms expiry), still driving!
        for t_f in [900u64, 1050, 1150] {
            let _ = sup.observe_lidar(t_f, &clear);
            let _ = sup.observe_telemetry(tel(t_f, 11.80, 0.12, 0.12, 180, 180, 0));
        }
        let _ = sup.tick(1200);
        assert_eq!(sup.status(1200).mode, "step");

        // Advance past t=1800 ms without further renewal -> lease expires and halts cleanly!
        for t_f in [1300u64, 1450, 1600, 1750] {
            let _ = sup.observe_lidar(t_f, &clear);
            let _ = sup.observe_telemetry(tel(t_f, 11.80, 0.12, 0.12, 260, 260, 0));
        }
        let exp_out = sup.tick(1850);
        assert!(
            exp_out.uart_lines.iter().any(|l| l == ESP32_ZERO_CMD),
            "expired rolling path lease must emit ESP32_ZERO_CMD"
        );
        assert_eq!(
            sup.status(1850).last_stop_reason,
            Some(StopReason::LeaseExpired)
        );

        // Settle at rest (5 quiet telemetry packets), then confirm append while idle is rejected.
        let mut finished = None;
        for i in 1..=7_u64 {
            let t = 1850 + i * 50;
            let _ = sup.observe_lidar(t, &clear);
            let out = sup.observe_telemetry(tel(t, 11.80, 0.0, 0.0, 260, 260, 0));
            if let Some(done) = out.completed_step {
                finished = Some(done);
                break;
            }
        }
        let done = finished.expect("expired path must settle cleanly to rest");
        assert_eq!(done.stop_reason, StopReason::LeaseExpired);
        assert!(done.settled_at_rest);

        let _ = sup.observe_lidar(2280, &clear);
        let _ = sup.observe_telemetry(tel(2280, 11.80, 0.0, 0.0, 260, 260, 0));
        let (late_append, _) = sup.modify_active_path(
            2300,
            PathQueueMode::Append,
            PathWaypointFrame::Tail,
            &[(0.20, 0.0)],
            Some(1_000),
            None,
        );
        assert_eq!(
            late_append.unwrap_err().0,
            409,
            "append after lease-expired stop must return 409 rather than restarting motion"
        );

        // Missing forward LiDAR coverage must also reject renew/append/splice with 409.
        let _ = sup
            .start_step_with_lease(
                2320,
                StepMove::path(vec![(0.40, 0.0), (0.80, 0.0)]).unwrap(),
                Some(2_000),
            )
            .unwrap();
        let _ = sup.observe_telemetry(tel(2350, 11.80, 0.10, 0.10, 280, 280, 0));
        let _ = sup.observe_lidar(2350, &[]);
        let (blind_renew, _) = sup.modify_active_path(
            2360,
            PathQueueMode::Renew,
            PathWaypointFrame::Rover,
            &[],
            Some(1_000),
            None,
        );
        assert_eq!(
            blind_renew.unwrap_err().0,
            409,
            "missing forward LiDAR coverage must refuse lease renewal with 409"
        );
    }

    #[test]
    fn expired_lease_or_duration_cannot_be_revived_by_late_mutation() {
        let clear = synth_ld19_rev(1800);
        for (mode, pts) in [
            (PathQueueMode::Renew, vec![]),
            (PathQueueMode::Append, vec![(0.25, 0.0)]),
            (PathQueueMode::Splice, vec![(0.30, 0.0)]),
        ] {
            // Test exact expiry boundary (dt == 0 ms) and 1 ms past expiry (dt == 1 ms).
            for past_ms in [0_u64, 1_u64] {
                let mut sup = MotionSupervisor::new(true);
                let _ = sup.observe_lidar(100, &clear);
                let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));
                let _ = sup
                    .start_step_with_lease(
                        110,
                        StepMove::explicit_path(vec![(0.40, 0.0)]).unwrap(),
                        Some(500),
                    )
                    .unwrap();
                // Lease expires at 110 + 500 = 610 ms. Keep sensors fresh up to t_late without
                // calling tick() at 610 ms first.
                let t_late = 610 + past_ms;
                let mut t_f = 250u64;
                while t_f < t_late - 20 {
                    let _ = sup.observe_lidar(t_f, &clear);
                    let _ = sup.observe_telemetry(tel(t_f, 11.80, 0.14, 0.14, 50, 50, 0));
                    t_f += 150;
                }
                let _ = sup.observe_lidar(t_late - 20, &clear);
                let _ = sup.observe_telemetry(tel(t_late - 20, 11.80, 0.14, 0.14, 100, 100, 0));
                let (res, out) = sup.modify_active_path(
                    t_late,
                    mode,
                    PathWaypointFrame::Rover,
                    &pts,
                    Some(2_000),
                    None,
                );
                assert_eq!(
                    res.unwrap_err().0,
                    409,
                    "{mode:?} at +{past_ms}ms past lease expiry must fail with 409"
                );
                assert!(
                    out.uart_lines.iter().any(|l| l == ESP32_ZERO_CMD),
                    "{mode:?} at +{past_ms}ms past lease expiry must emit ESP32_ZERO_CMD"
                );
                assert_eq!(sup.cmd_left_mps, 0.0);
                assert_eq!(sup.cmd_right_mps, 0.0);
                assert_eq!(
                    sup.status(t_late).last_stop_reason,
                    Some(StopReason::LeaseExpired)
                );
            }
        }

        // Also verify original duration limit cannot be revived by append/splice/renew at +0/+1 ms.
        for (mode, pts) in [
            (PathQueueMode::Append, vec![(0.25, 0.0)]),
            (PathQueueMode::Splice, vec![(0.30, 0.0)]),
            (PathQueueMode::Renew, vec![]),
        ] {
            let mut sup = MotionSupervisor::new(true);
            let _ = sup.observe_lidar(100, &clear);
            let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));
            let mv = StepMove::explicit_path(vec![(0.20, 0.0)]).unwrap();
            let cap_ms = mv.duration_cap_ms();
            let _ = sup.start_step_with_lease(110, mv, Some(10_000)).unwrap();
            let t_late = 110 + cap_ms + 1;
            let mut t_f = 250u64;
            while t_f < t_late - 20 {
                let _ = sup.observe_lidar(t_f, &clear);
                let _ = sup.observe_telemetry(tel(t_f, 11.80, 0.14, 0.14, 50, 50, 0));
                t_f += 150;
            }
            let _ = sup.observe_lidar(t_late - 20, &clear);
            let _ = sup.observe_telemetry(tel(t_late - 20, 11.80, 0.14, 0.14, 50, 50, 0));
            let (res, out) = sup.modify_active_path(
                t_late,
                mode,
                PathWaypointFrame::Rover,
                &pts,
                Some(5_000),
                None,
            );
            assert_eq!(
                res.unwrap_err().0,
                409,
                "{mode:?} past original duration_cap_ms must fail with 409"
            );
            assert!(out.uart_lines.iter().any(|l| l == ESP32_ZERO_CMD));
            assert_eq!(
                sup.status(t_late).last_stop_reason,
                Some(StopReason::DurationLimit)
            );
        }
    }

    #[test]
    fn explicit_single_waypoint_path_retains_lease_and_rejects_non_path_lease() {
        let mut sup = MotionSupervisor::new(true);
        let clear = synth_ld19_rev(1800);
        let _ = sup.observe_lidar(100, &clear);
        let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));

        // Non-Path steps with a lease must fail closed with 400.
        let non_path =
            sup.start_step_with_lease(110, StepMove::waypoint(0.40, 0.0).unwrap(), Some(500));
        assert_eq!(non_path.unwrap_err().0, 400);

        // Explicit single-waypoint Path retains StepMove::Path, enforces 500 ms lease, and supports renew.
        let (sid, _) = sup
            .start_step_with_lease(
                110,
                StepMove::explicit_path(vec![(0.40, 0.0)]).unwrap(),
                Some(500),
            )
            .unwrap();
        let st = sup.status(110);
        assert!(
            st.active_move
                .as_deref()
                .unwrap_or("")
                .starts_with("path:1("),
            "expected Path move spec, got {:?}",
            st.active_move
        );
        assert_eq!(st.path_lease_remaining_ms, Some(500));

        // Wrong expected_step_id returns 409 without disturbing active step.
        let _ = sup.observe_lidar(300, &clear);
        let _ = sup.observe_telemetry(tel(300, 11.80, 0.12, 0.12, 40, 40, 0));
        let (wrong_id, _) = sup.modify_active_path(
            310,
            PathQueueMode::Renew,
            PathWaypointFrame::Rover,
            &[],
            Some(500),
            Some(sid + 99),
        );
        assert_eq!(wrong_id.unwrap_err().0, 409);

        // Matching expected_step_id renews cleanly, then letting 500 ms lapse stops the rover.
        let (ok_renew, _) = sup.modify_active_path(
            320,
            PathQueueMode::Renew,
            PathWaypointFrame::Rover,
            &[],
            Some(500),
            Some(sid),
        );
        assert_eq!(ok_renew.unwrap().lease_remaining_ms, Some(500));

        for t_f in [450u64, 600, 750, 810] {
            let _ = sup.observe_lidar(t_f, &clear);
            let _ = sup.observe_telemetry(tel(t_f, 11.80, 0.12, 0.12, 120, 120, 0));
        }
        let exp_out = sup.tick(830);
        assert!(exp_out.uart_lines.iter().any(|l| l == ESP32_ZERO_CMD));
        assert_eq!(
            sup.status(830).last_stop_reason,
            Some(StopReason::LeaseExpired)
        );
    }

    #[test]
    fn rearward_splice_vetoes_when_pivot_corners_sweep_into_nearby_obstacle() {
        let mut sup = MotionSupervisor::new(true);
        let clear = synth_ld19_rev(1800);
        let _ = sup.observe_lidar(100, &clear);
        let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));

        let _ = sup
            .start_step_with_lease(
                110,
                StepMove::explicit_path(vec![(0.40, 0.0), (0.80, 0.0)]).unwrap(),
                Some(2_000),
            )
            .unwrap();
        let _ = sup.observe_lidar(200, &clear);
        let _ = sup.observe_telemetry(tel(200, 11.80, 0.14, 0.14, 30, 30, 0));

        // 4 cm radius low-obstacle centered 18.2 cm to Mouse's right (perimeter at 14.2 cm right).
        // Rotating in place sweeps the chassis corner (16.3 cm diagonal) straight through it!
        let mut right_box = vec![(0.182_f32, 0.0_f32)];
        for i in 0..8 {
            let ang = (i as f64 / 8.0) * std::f64::consts::TAU;
            right_box.push(((0.182 + 0.04 * ang.cos()) as f32, (0.04 * ang.sin()) as f32));
        }
        sup.set_virtual_obstacles(right_box.clone());

        let (rear_splice, _) = sup.modify_active_path(
            220,
            PathQueueMode::Splice,
            PathWaypointFrame::Rover,
            &[(-0.40, 0.0)],
            Some(2_000),
            None,
        );
        assert_eq!(
            rear_splice.unwrap_err().0,
            409,
            "rearward splice whose alignment pivot sweeps through side obstacle must return 409"
        );

        // Also confirm an already-clear rearward splice that later discovers a side obstacle during
        // alignment immediately vetoes and emits zero-stop instead of commanding opposing wheels!
        sup.set_virtual_obstacles(Vec::new());
        let (ok_rear, _) = sup.modify_active_path(
            230,
            PathQueueMode::Splice,
            PathWaypointFrame::Rover,
            &[(-0.40, 0.0)],
            Some(2_000),
            None,
        );
        assert!(ok_rear.is_ok(), "clear open-floor rearward splice succeeds");

        sup.set_virtual_obstacles(right_box);
        let _ = sup.observe_lidar(280, &clear);
        let _ = sup.observe_telemetry(tel(280, 11.80, 0.0, 0.0, 30, 30, 0));
        let stop_out = sup.tick(290);
        assert!(
            stop_out.uart_lines.iter().any(|l| l == ESP32_ZERO_CMD)
                || sup.status(290).last_stop_reason == Some(StopReason::ObstacleVeto),
            "side obstacle appearing during alignment pivot must veto immediately"
        );
        assert_eq!(sup.cmd_left_mps, 0.0);
        assert_eq!(sup.cmd_right_mps, 0.0);
    }

    #[test]
    fn single_segment_tail_append_uses_original_segment_tangent() {
        let mut sup = MotionSupervisor::new(true);
        let clear = synth_ld19_rev(1800);
        let start_world = WorldPoseSample {
            x_m: 0.0,
            y_m: 0.0,
            heading_deg: 0.0,
            map_revision: 1,
        };
        sup.set_world_pose(Some(start_world));
        let _ = sup.observe_lidar(100, &clear);
        let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));

        // Start a single-waypoint path straight ahead to (0.80, 0.0).
        let _ = sup
            .start_step_with_lease(
                110,
                StepMove::explicit_path(vec![(0.80, 0.0)]).unwrap(),
                Some(4_000),
            )
            .unwrap();

        // Inject a SLAM lateral offset to local (0.20, +0.10): world (x=+0.10, y=+0.20) at heading 0.
        sup.set_world_pose(Some(WorldPoseSample {
            x_m: 0.10,
            y_m: 0.20,
            heading_deg: 0.0,
            map_revision: 2,
        }));
        let _ = sup.observe_lidar(160, &clear);
        let _ = sup.observe_telemetry(tel(160, 11.80, 0.14, 0.14, 20, 20, 0));

        // Append (0.60, 0.0) in Tail frame -> must extend along original +X tangent to (1.40, 0.00)!
        let (res, _) = sup.modify_active_path(
            180,
            PathQueueMode::Append,
            PathWaypointFrame::Tail,
            &[(0.60, 0.0)],
            Some(4_000),
            None,
        );
        let upd = res.expect("tail append on single-segment path");
        assert!(
            upd.move_spec.contains("+1.40,+0.00"),
            "single-segment tail append should extend to (+1.40,+0.00), got {}",
            upd.move_spec
        );
    }

    #[test]
    fn short_rearward_splice_pivots_toward_goal_and_queue_update_matches_post_tick_status() {
        let mut sup = MotionSupervisor::new(true);
        let clear = synth_ld19_rev(1800);
        let _ = sup.observe_lidar(100, &clear);
        let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));

        let (sid, _) = sup
            .start_step_with_lease(
                110,
                StepMove::explicit_path(vec![(0.40, 0.0), (0.80, 0.0)]).unwrap(),
                Some(4_000),
            )
            .unwrap();
        let _ = sup.observe_lidar(160, &clear);
        let _ = sup.observe_telemetry(tel(160, 11.80, 0.14, 0.14, 25, 25, 0));

        // N5: Splice with a short leading waypoint (-0.04, 0.0) that tick() immediately blends past
        // onto (0.40, 0.0). `PathQueueUpdate` must match post-tick `status(now_ms)` exactly!
        let (res_blend, _) = sup.modify_active_path(
            180,
            PathQueueMode::Splice,
            PathWaypointFrame::Rover,
            &[(-0.04, 0.0), (0.40, 0.0)],
            Some(4_000),
            Some(sid),
        );
        let upd_blend = res_blend.expect("blend splice succeeds");
        let st_blend = sup.status(180);
        assert_eq!(
            Some(upd_blend.active_segment),
            st_blend.path_active_segment,
            "queue.active_segment must match post-tick status"
        );
        assert_eq!(
            Some(upd_blend.waypoints_remaining),
            st_blend.path_waypoints_remaining,
            "queue.waypoints_remaining must match post-tick status"
        );
        assert_eq!(
            Some(upd_blend.remaining_m),
            st_blend.path_remaining_m,
            "queue.remaining_m must match post-tick status"
        );

        // N4: Short rearward splice (-0.08, 0.0) within 8.5 cm pass radius must pivot in place
        // toward the target rather than commanding forward motion or falsely reporting TargetReached!
        let _ = sup.observe_lidar(220, &clear);
        let _ = sup.observe_telemetry(tel(220, 11.80, 0.10, 0.10, 40, 40, 0));
        let (res_rear, out_rear) = sup.modify_active_path(
            240,
            PathQueueMode::Splice,
            PathWaypointFrame::Rover,
            &[(-0.08, 0.0)],
            Some(4_000),
            Some(sid),
        );
        assert!(
            res_rear.is_ok(),
            "open-floor short rearward splice succeeds"
        );
        // Verify emitted command is an in-place pivot (opposing wheel signs), never forward +v.
        let mut saw_pivot_cmd = false;
        for line in &out_rear.uart_lines {
            let v: Value = serde_json::from_str(line.trim()).unwrap();
            if v["T"].as_i64() == Some(1) {
                let l = v["L"].as_f64().unwrap();
                let r = v["R"].as_f64().unwrap();
                assert!(
                    l * r <= 0.0,
                    "short rearward splice must not drive forward away from goal: L={l}, R={r}"
                );
                if l.abs() > 0.01 && r.abs() > 0.01 {
                    saw_pivot_cmd = true;
                }
            }
        }
        assert!(saw_pivot_cmd, "expected opposing-wheel alignment command");

        // Moving 4 mm farther forward (away from newly spliced rearward goal) must NOT trigger
        // TargetReached!
        let out_tel = sup.observe_telemetry(tel(260, 11.80, 0.0, 0.0, 74, 74, 0));
        assert!(
            out_tel.uart_lines.is_empty(),
            "moving away from freshly spliced rearward goal must not falsely settle as TargetReached"
        );
        assert_eq!(sup.status(260).mode, "step");
        assert_ne!(
            sup.status(260).last_stop_reason,
            Some(StopReason::TargetReached)
        );

        // N4a: Already-arrived splice goals (both direct (-0.03,0) and blended (0.04,0),(-0.02,0))
        // must be rejected atomically with 400 without emitting any forward wheel command.
        let (arrived_direct, out_d) = sup.modify_active_path(
            270,
            PathQueueMode::Splice,
            PathWaypointFrame::Rover,
            &[(-0.03, 0.0)],
            Some(4_000),
            Some(sid),
        );
        assert_eq!(arrived_direct.unwrap_err().0, 400);
        assert!(out_d.uart_lines.is_empty());

        let (arrived_blended, out_b) = sup.modify_active_path(
            275,
            PathQueueMode::Splice,
            PathWaypointFrame::Rover,
            &[(0.04, 0.0), (-0.02, 0.0)],
            Some(4_000),
            Some(sid),
        );
        assert_eq!(arrived_blended.unwrap_err().0, 400);
        assert!(out_b.uart_lines.is_empty());

        // N4b: A short 5 cm directly rearward splice budgets alignment-pivot time and completes
        // TargetReached cleanly in closed-loop simulation rather than hitting DurationLimit!
        let mut sup2 = MotionSupervisor::new(true);
        let _ = sup2.observe_lidar(100, &clear);
        let _ = sup2.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));
        let (sid2, _) = sup2
            .start_step_with_lease(
                110,
                StepMove::explicit_path(vec![(0.40, 0.0), (0.80, 0.0)]).unwrap(),
                Some(9_000),
            )
            .unwrap();
        let _ = sup2.observe_lidar(160, &clear);
        let _ = sup2.observe_telemetry(tel(160, 11.80, 0.14, 0.14, 25, 25, 0));
        let (ok_short, _) = sup2.modify_active_path(
            180,
            PathQueueMode::Splice,
            PathWaypointFrame::Rover,
            &[(-0.05, 0.0)],
            Some(9_000),
            Some(sid2),
        );
        assert!(ok_short.is_ok(), "5 cm rearward splice should succeed");
        let (mut rx, mut ry, mut yaw_deg) = (0.0_f64, 0.0_f64, 0.0_f64);
        let (mut el, mut er) = (25.0_f64, 25.0_f64);
        let mut done_short = None;
        for step_i in 1..=200_u64 {
            let t = 180 + step_i * 50;
            let (l, r) = (sup2.cmd_left_mps, sup2.cmd_right_mps);
            let v = 0.5 * (l + r);
            let track = if l * r < 0.0 {
                EFFECTIVE_PIVOT_TRACK_WIDTH_M
            } else {
                EFFECTIVE_ARC_TRACK_WIDTH_M
            };
            let omega_rps = (l - r) / track;
            let mid_yaw = (yaw_deg + 0.5 * omega_rps.to_degrees() * 0.05).to_radians();
            rx += v * 0.05 * mid_yaw.cos();
            ry += v * 0.05 * mid_yaw.sin();
            yaw_deg += omega_rps.to_degrees() * 0.05;
            el += (l * 0.05 * 100.0) / CM_PER_TICK;
            er += (r * 0.05 * 100.0) / CM_PER_TICK;
            if step_i % 2 == 0 {
                let _ = sup2.observe_lidar(t, &clear);
            }
            let gz_raw = (omega_rps.to_degrees() * GYRO_Z_LSB_PER_CW_DPS).round() as i64;
            let out_t = sup2.observe_telemetry(tel(
                t,
                11.80,
                l,
                r,
                el.round() as i64,
                er.round() as i64,
                gz_raw,
            ));
            let out_k = sup2.tick(t);
            if let Some(d) = out_t.completed_step.or(out_k.completed_step) {
                done_short = Some(d);
                break;
            }
        }
        let d = done_short.expect("5 cm rearward splice must complete");
        assert_eq!(
            d.stop_reason,
            StopReason::TargetReached,
            "5 cm rearward splice should reach target rather than hitting DurationLimit (rx={rx:.3}, ry={ry:.3}, yaw={yaw_deg:.1})"
        );

        // N4c: Short reversing polyline (-0.06, 0), (-0.02, 0) where lookahead folds back within
        // 3 cm must pivot immediately on clear floor and fail closed with 409 when side-obstructed!
        let mut sup3 = MotionSupervisor::new(true);
        let _ = sup3.observe_lidar(100, &clear);
        let _ = sup3.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));
        let (sid3, _) = sup3
            .start_step_with_lease(
                110,
                StepMove::explicit_path(vec![(0.40, 0.0), (0.80, 0.0)]).unwrap(),
                Some(4_000),
            )
            .unwrap();
        let _ = sup3.observe_lidar(160, &clear);
        let _ = sup3.observe_telemetry(tel(160, 11.80, 0.14, 0.14, 25, 25, 0));

        // With side obstacle at 14.2 cm right, splice must reject atomically with 409 (zero TX).
        sup3.set_virtual_obstacles(vec![(0.142_f32, 0.0_f32)]);
        let (obs_rev, obs_out) = sup3.modify_active_path(
            180,
            PathQueueMode::Splice,
            PathWaypointFrame::Rover,
            &[(-0.06, 0.0), (-0.02, 0.0)],
            Some(800),
            Some(sid3),
        );
        assert_eq!(obs_rev.unwrap_err().0, 409);
        assert!(obs_out.uart_lines.is_empty());

        // On clear floor, splice must emit an opposing-wheel pivot immediately (never forward +v).
        sup3.set_virtual_obstacles(Vec::new());
        let (clr_rev, clr_out) = sup3.modify_active_path(
            200,
            PathQueueMode::Splice,
            PathWaypointFrame::Rover,
            &[(-0.06, 0.0), (-0.02, 0.0)],
            Some(800),
            Some(sid3),
        );
        assert!(clr_rev.is_ok());
        let mut saw_pivot = false;
        for line in &clr_out.uart_lines {
            let v: Value = serde_json::from_str(line.trim()).unwrap();
            if v["T"].as_i64() == Some(1) {
                let l = v["L"].as_f64().unwrap();
                let r = v["R"].as_f64().unwrap();
                assert!(
                    l * r <= 0.0,
                    "reversing splice must pivot immediately rather than driving forward: L={l}, R={r}"
                );
                if l.abs() > 0.01 && r.abs() > 0.01 {
                    saw_pivot = true;
                }
            }
        }
        assert!(saw_pivot, "expected immediate opposing-wheel pivot command");
    }

    #[test]
    fn forward_speed_spec_and_bounds_are_validated() {
        let def = StepMove::parse_spec("forward:0.20").expect("default forward parses");
        assert_eq!(def.spec_string(), "forward:0.20");
        assert!((def.forward_cruise_mps() - STEP_LINEAR_CRUISE_MPS).abs() < 1e-9);

        let timed = StepMove::parse_spec("forward:0.45@0.12").expect("custom speed parses");
        assert_eq!(timed.spec_string(), "forward:0.45@0.12");
        assert!((timed.forward_cruise_mps() - 0.12).abs() < 1e-9);

        assert!(StepMove::parse_spec("forward:0.25@0.04").is_err());
        assert!(StepMove::parse_spec("forward:0.25@0.25").is_err());
        assert!(StepMove::parse_spec("forward:0.65@0.16").is_err());
    }

    #[test]
    fn emergency_stop_bypasses_smoothing_and_records_monotonic_timestamps() {
        let mut sup = MotionSupervisor::new(true);
        let clear = synth_ld19_rev(1800);
        let _ = sup.observe_lidar(100, &clear);
        let _ = sup.observe_telemetry(tel(100, 11.85, 0.0, 0.0, 0, 0, -10));

        let (_id, start_out) = sup
            .start_step(110, StepMove::forward(0.50, Some(0.18)).unwrap())
            .expect("0.50 m forward step starts");
        assert_eq!(start_out.uart_lines.len(), 1);

        // Ramp up into steady cruise (still far from normal deceleration).
        let mut ms = 110u64;
        let mut ticks = 0i64;
        for _ in 0..8 {
            ms += 50;
            if ms % 100 == 10 {
                let _ = sup.observe_lidar(ms, &clear);
            }
            ticks += 72; // ~0.86 cm per 50 ms (~0.17 m/s)
            let _ = sup.observe_telemetry(tel(ms, 11.82, 0.17, 0.17, ticks, ticks, -10));
            let _ = sup.tick(ms);
        }
        assert!(sup.cmd_left_mps >= 0.15, "should be cruising before E-stop");

        // Trigger explicit operator emergency stop at exact microsecond timestamp.
        let req_us = ms * 1000 + 250;
        let stop_out = sup.operator_stop_at_us(ms, req_us);
        assert_eq!(
            stop_out.uart_lines,
            vec![ESP32_ZERO_CMD.to_owned()],
            "operator_stop must emit immediate zero command without smoothing"
        );
        assert_eq!(sup.cmd_left_mps, 0.0);
        assert_eq!(sup.cmd_right_mps, 0.0);
        sup.record_uart_write_us(req_us + 400, ESP32_ZERO_CMD);

        // Settle to verified rest.
        for _ in 0..8 {
            ms += 50;
            let _ = sup.observe_telemetry(tel(ms, 11.85, 0.0, 0.0, ticks, ticks, -10));
            let _ = sup.tick(ms);
        }
        assert!(sup.is_idle());
        let trace = sup.last_trace().expect("trace recorded");
        assert_eq!(trace["stop_reason"], "operator_stop");
        assert_eq!(trace["requested_speed_mps"], 0.18);
        assert_eq!(trace["requested_distance_m"], 0.5);

        let events = trace["events"].as_array().expect("events array");
        let req_ev = events
            .iter()
            .find(|e| e["kind"] == "stop_request")
            .expect("stop_request recorded");
        let zero_tx = events
            .iter()
            .find(|e| e["kind"] == "tx" && e["raw"] == ESP32_ZERO_CMD)
            .expect("zero tx recorded");
        let uart_tx = events
            .iter()
            .find(|e| e["kind"] == "uart_tx" && e["raw"] == ESP32_ZERO_CMD)
            .expect("zero uart_tx recorded");
        let req_t = req_ev["us"].as_u64().unwrap();
        let tx_t = zero_tx["us"].as_u64().unwrap();
        let uart_t = uart_tx["us"].as_u64().unwrap();
        assert!(req_t <= tx_t && tx_t <= uart_t);
        // Zero non-zero T=1 writes may appear after stop_request.
        assert!(
            !events.iter().any(|e| {
                e["kind"] == "tx"
                    && e["us"].as_u64().unwrap_or(0) > req_t
                    && e["raw"].as_str() != Some(ESP32_ZERO_CMD)
            }),
            "no non-zero drive write may occur after stop_request"
        );
    }

    #[test]
    fn observe_only_monitor_leaves_command_stream_unchanged_and_matches_replay() {
        let clear = synth_ld19_rev(2_000);
        // Run the exact same frozen-left-encoder forward step under ObserveOnly (recording events)
        // and verify two things:
        // 1. ObserveOnly never stops or alters any emitted wheel command compared to a clean
        //    encoder progression of the right wheel alone (no early MotionFault stop).
        // 2. Offline replay of the captured `last_trace` produces the exact same event!
        let mut sup = MotionSupervisor::with_effectiveness_policy(
            true,
            crate::effectiveness::EffectivenessPolicy::ObserveOnly,
        );
        let _ = sup.observe_lidar(100, &clear);
        let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));
        let (_, init_out) = sup
            .start_step(
                100,
                StepMove::Forward {
                    distance_m: 0.40,
                    speed_mps: Some(0.12),
                },
            )
            .unwrap();
        let mut uart_log = init_out.uart_lines;
        let mut live_events = init_out.effectiveness_events;
        let mut er = 0.0_f64;
        for step in 1..=22_u64 {
            let t = 100 + step * 50;
            if step % 2 == 0 {
                let _ = sup.observe_lidar(t, &clear);
            }
            let r = sup.cmd_right_mps;
            er += (r * 0.05 * 100.0) / CM_PER_TICK;
            let raw = format!(
                "{{\"T\":1001,\"L\":0.000,\"R\":{r:.3},\"odl\":0,\"odr\":{:.1},\"el\":0,\"er\":{},\"pl\":240,\"pr\":105,\"gz\":0,\"v\":1180,\"fw\":7,\"ms\":{t},\"stall\":0,\"stalls\":0,\"rec_l\":0,\"rec_r\":0}}\r\n",
                er * CM_PER_TICK,
                er.round() as i64,
            );
            let mut t_in = tel(t, 11.80, 0.0, r, 0, er.round() as i64, 0);
            t_in.raw_line = Some(raw);
            let out_t = sup.observe_telemetry(t_in);
            uart_log.extend(out_t.uart_lines);
            live_events.extend(out_t.effectiveness_events);
            let out_k = sup.tick(t);
            uart_log.extend(out_k.uart_lines);
            live_events.extend(out_k.effectiveness_events);
        }
        // Step must STILL be actively driving (ObserveOnly never injected a stop!).
        assert_eq!(sup.status(1_200).mode, "step");
        assert!(sup.status(1_200).motion_fault.is_none());
        assert!(
            !uart_log.iter().any(|l| l == ESP32_ZERO_CMD),
            "ObserveOnly must not emit any protective zero-stop command"
        );
        assert_eq!(live_events.len(), 1);
        assert_eq!(
            live_events[0].kind,
            crate::effectiveness::EffectivenessFaultKind::NoEncoderProgress
        );
        assert_eq!(
            live_events[0].affected_side,
            Some(mouse_sim::effectiveness::Side::Left)
        );
        assert_eq!(
            live_events[0].action,
            crate::effectiveness::EffectivenessAction::Observe
        );

        // Now explicitly stop and verify offline replay agrees identically with the live event.
        let _ = sup.operator_stop(1_250);
        for k in 1..=6_u64 {
            let t = 1_250 + k * 50;
            let _ = sup.observe_telemetry(tel(t, 11.80, 0.0, 0.0, 0, er.round() as i64, 0));
        }
        let trace = sup.last_trace().expect("last_trace recorded").clone();
        let replay = crate::effectiveness::replay_trace_json(
            &trace,
            None,
            crate::effectiveness::DEFAULT_EFFECTIVE_TRACK_M,
            crate::effectiveness::EffectivenessPolicy::ObserveOnly,
        )
        .expect("replay trace");
        assert_eq!(replay.events.len(), 1);
        let r_ev = &replay.events[0];
        let l_ev = &live_events[0];
        assert_eq!(r_ev.kind, l_ev.kind);
        assert_eq!(r_ev.affected_side, l_ev.affected_side);
        assert_eq!(r_ev.action, l_ev.action);
        assert_eq!(r_ev.detection_delay_ms, l_ev.detection_delay_ms);
        assert_eq!(r_ev.possible_causes, l_ev.possible_causes);
    }

    #[test]
    fn protective_motion_fault_stops_latches_and_blocks_resume_until_stationary_stop() {
        let clear = synth_ld19_rev(2_000);
        let mut sup = MotionSupervisor::with_effectiveness_policy(
            true,
            crate::effectiveness::EffectivenessPolicy::ProtectValidated,
        );
        let _ = sup.observe_lidar(100, &clear);
        let _ = sup.observe_telemetry(tel(100, 11.80, 0.0, 0.0, 0, 0, 0));
        let (sid, _) = sup
            .start_step_with_lease(
                100,
                StepMove::explicit_path(vec![(0.40, 0.0), (0.80, 0.0)]).unwrap(),
                Some(5_000),
            )
            .unwrap();
        let mut er = 0.0_f64;
        let mut triggered_ms = None;
        for step in 1..=25_u64 {
            let t = 100 + step * 50;
            if step % 2 == 0 {
                let _ = sup.observe_lidar(t, &clear);
            }
            let r = sup.cmd_right_mps;
            er += (r * 0.05 * 100.0) / CM_PER_TICK;
            let raw = format!(
                "{{\"T\":1001,\"L\":0.000,\"R\":{r:.3},\"odl\":0,\"odr\":{:.1},\"el\":0,\"er\":{},\"pl\":0,\"pr\":135,\"gz\":0,\"v\":1180,\"fw\":7,\"ms\":{t},\"stall\":0,\"stalls\":0,\"rec_l\":0,\"rec_r\":0}}\r\n",
                er * CM_PER_TICK,
                er.round() as i64,
            );
            let mut t_in = tel(t, 11.80, 0.0, r, 0, er.round() as i64, 0);
            t_in.raw_line = Some(raw);
            let out_t = sup.observe_telemetry(t_in);
            if out_t
                .effectiveness_events
                .iter()
                .any(|e| e.action == crate::effectiveness::EffectivenessAction::ProtectiveStop)
            {
                assert!(out_t.uart_lines.iter().any(|l| l == ESP32_ZERO_CMD));
                triggered_ms = Some(t);
                break;
            }
            let _ = sup.tick(t);
        }
        let stop_t =
            triggered_ms.expect("protective stop must trigger on persistent frozen left encoder");
        assert!(stop_t <= 1_000, "detected promptly at {stop_t}ms");
        let st_settling = sup.status(stop_t);
        assert_eq!(st_settling.mode, "settling");
        assert_eq!(st_settling.last_stop_reason, Some(StopReason::MotionFault));
        assert!(st_settling.motion_fault.is_some());
        assert_eq!(st_settling.path_lease_remaining_ms, None);

        // Settle at rest (5 quiet frames).
        let mut finished = None;
        for k in 1..=6_u64 {
            let t = stop_t + k * 50;
            let raw = format!(
                "{{\"T\":1001,\"L\":0.000,\"R\":0.000,\"odl\":0,\"odr\":{:.1},\"el\":0,\"er\":{},\"pl\":0,\"pr\":0,\"gz\":0,\"v\":1180,\"fw\":7,\"ms\":{t},\"stall\":0,\"stalls\":0,\"rec_l\":0,\"rec_r\":0}}\r\n",
                er * CM_PER_TICK,
                er.round() as i64,
            );
            let mut t_in = tel(t, 11.80, 0.0, 0.0, 0, er.round() as i64, 0);
            t_in.raw_line = Some(raw);
            let out = sup.observe_telemetry(t_in);
            if let Some(done) = out.completed_step {
                finished = Some(done);
                break;
            }
        }
        let done = finished.expect("step settles to rest");
        assert_eq!(done.stop_reason, StopReason::MotionFault);
        assert!(done.settled_at_rest);
        assert_eq!(done.effectiveness_events.len(), 1);
        let after_ms = stop_t + 350;

        // While latched, no step, queue renewal, or drive lease can auto-resume.
        let _ = sup.observe_lidar(after_ms, &clear);
        assert_eq!(
            sup.start_step(
                after_ms,
                StepMove::Forward {
                    distance_m: 0.15,
                    speed_mps: None
                }
            )
            .unwrap_err()
            .0,
            409
        );
        let (renew_res, _) = sup.modify_active_path(
            after_ms,
            PathQueueMode::Renew,
            PathWaypointFrame::Rover,
            &[],
            Some(3_000),
            Some(sid),
        );
        assert_eq!(renew_res.unwrap_err().0, 409);
        assert_eq!(
            sup.set_drive(
                after_ms,
                DriveRequest {
                    v_mps: 0.10,
                    omega_rps: 0.0,
                    lease_ms: 200,
                    allow_reverse: false,
                }
            )
            .unwrap_err()
            .0,
            409
        );

        // Explicit stationary operator_stop acknowledges the fault and allows a fresh move.
        let _ = sup.operator_stop(after_ms);
        assert!(sup.status(after_ms).motion_fault.is_none());
        assert!(
            sup.start_step(
                after_ms,
                StepMove::Forward {
                    distance_m: 0.15,
                    speed_mps: None
                }
            )
            .is_ok()
        );
    }

    #[test]
    fn soft_wall_reflex_tapers_forward_speed_and_allows_escape_pivot_at_hard_floor() {
        let mut sup = MotionSupervisor::new(true);
        sup.observe_telemetry(TelemetryInput {
            mono_ms: 100,
            v_volts: 11.8,
            l_mps: 0.0,
            r_mps: 0.0,
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            gz_raw: 0,
            raw_line: None,
        });

        // 1. Indoor cruising clearance (0.42 m) -> unrestricted (reflex_scale == 1.0).
        sup.observe_lidar(100, &synth_ld19_rev(420));
        let _ = sup
            .set_drive_with_soft_wall(
                100,
                DriveRequest {
                    v_mps: 0.20,
                    omega_rps: 0.0,
                    lease_ms: 200,
                    allow_reverse: false,
                },
                true,
            )
            .unwrap();
        let (v_open, _, scale_open) = sup.drive_feedback();
        assert!((scale_open - 1.0).abs() < 1e-6);
        assert!((v_open - 0.20).abs() < 1e-6);

        // 2. Close soft-wall zone (0.28 m front wall) -> gentle sqrt taper (~0.71).
        sup.observe_lidar(150, &synth_ld19_rev(280));
        let _ = sup
            .set_drive_with_soft_wall(
                150,
                DriveRequest {
                    v_mps: 0.20,
                    omega_rps: 0.0,
                    lease_ms: 200,
                    allow_reverse: false,
                },
                true,
            )
            .unwrap();
        let (v_mid, _, scale_mid) = sup.drive_feedback();
        assert!(
            scale_mid > 0.55 && scale_mid < 0.85,
            "expected gentle sqrt taper at 0.28m, got scale={scale_mid}"
        );
        assert!(v_mid > 0.11 && v_mid < 0.17, "v_mid={v_mid}");

        // 2b. Just above the 0.200 m hard stop (0.22 m) -> still allows slow creeping toward obstacle.
        sup.observe_lidar(175, &synth_ld19_rev(220));
        let _ = sup
            .set_drive_with_soft_wall(
                175,
                DriveRequest {
                    v_mps: 0.20,
                    omega_rps: 0.0,
                    lease_ms: 200,
                    allow_reverse: false,
                },
                true,
            )
            .unwrap();
        let (v_near, _, scale_near) = sup.drive_feedback();
        assert!(
            scale_near > 0.25 && scale_near < 0.50,
            "expected gentle creep at 0.22m above 0.200m floor, got scale={scale_near}"
        );
        assert!(v_near > 0.05 && v_near < 0.10, "v_near={v_near}");

        // 3. Hard stop floor (0.19 m wall): pushing straight forward halts cleanly (v == 0).
        sup.observe_lidar(200, &synth_ld19_rev(190));
        let _ = sup
            .set_drive_with_soft_wall(
                200,
                DriveRequest {
                    v_mps: 0.20,
                    omega_rps: 0.0,
                    lease_ms: 200,
                    allow_reverse: false,
                },
                true,
            )
            .unwrap();
        let (v_stop, w_stop, scale_stop) = sup.drive_feedback();
        assert_eq!(v_stop, 0.0);
        assert_eq!(w_stop, 0.0);
        assert_eq!(scale_stop, 0.0);

        // 4. Still at 0.19 m wall, steering left/right unlocks pure in-place escape pivot (v == 0, omega != 0).
        let _ = sup
            .set_drive_with_soft_wall(
                220,
                DriveRequest {
                    v_mps: 0.20,
                    omega_rps: 1.0,
                    lease_ms: 200,
                    allow_reverse: false,
                },
                true,
            )
            .unwrap();
        let (v_esc, w_esc, scale_esc) = sup.drive_feedback();
        assert_eq!(v_esc, 0.0);
        assert!((w_esc - 1.0).abs() < 1e-6);
        assert_eq!(scale_esc, 0.0);
    }

    #[test]
    fn recent_steps_ring_buffer_tracks_ordered_history_poses_and_replan_links() {
        let mut sup = MotionSupervisor::new(true);
        let clear = synth_ld19_rev(2000);
        let mut t = 0u64;
        for i in 1..=(MAX_RECENT_STEPS + 4) {
            t += 20;
            sup.observe_lidar(t, &clear);
            sup.observe_telemetry(TelemetryInput {
                mono_ms: t,
                v_volts: 11.8,
                l_mps: 0.0,
                r_mps: 0.0,
                odl_cm: 0.0,
                odr_cm: 0.0,
                el_ticks: Some(0),
                er_ticks: Some(0),
                gz_raw: 0,
                raw_line: None,
            });
            let (id, _) = sup
                .start_step(t, StepMove::Pivot { angle_deg: 30.0 })
                .expect("step should start");
            assert_eq!(id, i as u64);
            t += 40;
            let mut completed = sup.operator_stop(t).completed_step;
            while completed.is_none() {
                t += 50;
                let out_t = sup.observe_telemetry(TelemetryInput {
                    mono_ms: t,
                    v_volts: 11.8,
                    l_mps: 0.0,
                    r_mps: 0.0,
                    odl_cm: 0.0,
                    odr_cm: 0.0,
                    el_ticks: Some(0),
                    er_ticks: Some(0),
                    gz_raw: 0,
                    raw_line: None,
                });
                let out_k = sup.tick(t);
                completed = out_t.completed_step.or(out_k.completed_step);
            }
            sup.annotate_step_poses(
                id,
                Some(StepPose::rounded(0.0, 0.0, ((i - 1) as f64) * 10.0)),
                Some(StepPose::rounded(0.0, 0.0, (i as f64) * 10.0)),
            );
        }
        sup.mark_last_step_replaced(999, "path:replan");

        let status = sup.status(t + 10);
        assert_eq!(status.recent_steps.len(), MAX_RECENT_STEPS);
        assert_eq!(status.recent_steps.first().unwrap().step_id, 5);
        let last = status.recent_steps.last().unwrap();
        assert_eq!(last.step_id, (MAX_RECENT_STEPS + 4) as u64);
        assert_eq!(last.move_spec, "pivot:30");
        assert_eq!(last.replaced_by_step_id, Some(999));
        assert_eq!(
            last.end_pose.unwrap().heading_deg,
            ((MAX_RECENT_STEPS + 4) as f64) * 10.0
        );
        let serialized = serde_json::to_string(&status.recent_steps).unwrap();
        assert!(
            !serialized.contains("pre_scan_hex"),
            "step history must stay compact without raw scan dumps"
        );
    }

    #[test]
    fn reverse_step_parse_rig_gating_execution_and_rear_obstacle_veto() {
        assert_eq!(
            StepMove::parse_spec("reverse:0.15").unwrap(),
            StepMove::Reverse {
                distance_m: 0.15,
                speed_mps: None,
            }
        );
        assert_eq!(
            StepMove::parse_spec("rev:0.12@0.10").unwrap().spec_string(),
            "reverse:0.12@0.10"
        );
        assert!(StepMove::parse_spec("reverse:0.30").is_err());
        assert!(StepMove::parse_spec("reverse:-0.10").is_err());

        // Original rig masks the rear mast cone -> reverse step must be refused.
        let clear = synth_ld19_rev(1500);
        let mut orig_sup = MotionSupervisor::new(true);
        orig_sup.observe_lidar_on(100, &clear, SensorRig::Original);
        orig_sup.observe_telemetry(TelemetryInput {
            mono_ms: 100,
            v_volts: 11.8,
            l_mps: 0.0,
            r_mps: 0.0,
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            gz_raw: 0,
            raw_line: None,
        });
        let (status, msg) = orig_sup
            .start_step(100, StepMove::reverse(0.12, None).unwrap())
            .unwrap_err();
        assert_eq!(status, 409);
        assert!(msg.contains("rear LiDAR coverage"), "got: {msg}");

        // Centered rig has unmasked 360° LiDAR: rear wall at 0.21 m vetoes launch.
        let mut rear_blocked = synth_ld19_rev(1500);
        let close_rear = synth_ld19_rev(210);
        rear_blocked[26 * 47..28 * 47].copy_from_slice(&close_rear[26 * 47..28 * 47]);
        let mut sup = MotionSupervisor::new(true);
        sup.observe_lidar_on(100, &rear_blocked, SensorRig::Centered);
        sup.observe_telemetry(TelemetryInput {
            mono_ms: 100,
            v_volts: 11.8,
            l_mps: 0.0,
            r_mps: 0.0,
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            gz_raw: 0,
            raw_line: None,
        });
        let (status, msg) = sup
            .start_step(100, StepMove::reverse(0.12, None).unwrap())
            .unwrap_err();
        assert_eq!(status, 409);
        assert!(msg.contains("rear obstacle veto"), "got: {msg}");

        // Parallel side walls at 0.13 m alongside left/right flanks with clear rear must NOT veto.
        let mut corridor = synth_ld19_rev(1500);
        let side_wall = synth_ld19_rev(130);
        // Raw 0° (left -90°) and raw 180° (right +90°) on Centered rig (forward_deg = 90°).
        corridor[0..47].copy_from_slice(&side_wall[0..47]);
        corridor[18 * 47..19 * 47].copy_from_slice(&side_wall[18 * 47..19 * 47]);
        sup.observe_lidar_on(120, &corridor, SensorRig::Centered);
        sup.observe_telemetry(TelemetryInput {
            mono_ms: 120,
            v_volts: 11.8,
            l_mps: 0.0,
            r_mps: 0.0,
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            gz_raw: 0,
            raw_line: None,
        });
        let (_id, _) = sup
            .start_step(120, StepMove::reverse(0.12, None).unwrap())
            .expect("reverse in clear-rear corridor must start");

        // Drive backward to completion, verifying negative wheel speeds and TargetReached.
        let mut t = 120u64;
        let mut pos_cm = 0.0_f64;
        let mut saw_negative_cmd = false;
        let mut completed = None;
        for _ in 0..80 {
            t += 50;
            sup.observe_lidar_on(t, &corridor, SensorRig::Centered);
            let out_k = sup.tick(t);
            if sup.cmd_left_mps < -0.01 && sup.cmd_right_mps < -0.01 {
                saw_negative_cmd = true;
            }
            if let Some(done) = out_k.completed_step {
                completed = Some(done);
                break;
            }
            let v_avg = 0.5 * (sup.cmd_left_mps + sup.cmd_right_mps);
            pos_cm += v_avg * 5.0; // 50 ms * 100 cm/m
            let ticks = (pos_cm / CM_PER_TICK).round() as i64;
            let out_t = sup.observe_telemetry(TelemetryInput {
                mono_ms: t,
                v_volts: 11.8,
                l_mps: sup.cmd_left_mps,
                r_mps: sup.cmd_right_mps,
                odl_cm: pos_cm,
                odr_cm: pos_cm,
                el_ticks: Some(ticks),
                er_ticks: Some(ticks),
                gz_raw: 0,
                raw_line: None,
            });
            if let Some(done) = out_t.completed_step {
                completed = Some(done);
                break;
            }
        }
        assert!(
            saw_negative_cmd,
            "reverse step must command negative wheel velocities"
        );
        let done = completed.expect("reverse step should complete");
        assert_eq!(done.stop_reason, StopReason::TargetReached);
        assert_eq!(done.move_spec, "reverse:0.12");
        assert!(done.travel_cm >= 10.0, "travel_cm={}", done.travel_cm);
    }

    #[test]
    fn virtual_keep_out_allows_strictly_exiting_escape_while_vetoing_deeper_entry() {
        let clear = synth_ld19_rev(1500);
        let mut sup = MotionSupervisor::new(true);
        sup.observe_lidar_on(100, &clear, SensorRig::Centered);
        sup.observe_telemetry(TelemetryInput {
            mono_ms: 100,
            v_volts: 11.8,
            l_mps: 0.0,
            r_mps: 0.0,
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            gz_raw: 0,
            raw_line: None,
        });

        // Virtual keep-out point inside Mouse's rear chassis (R=0, F=-0.08):
        // driving forward strictly escapes outward -> ALLOWED; reversing drives deeper -> VETOED.
        sup.set_virtual_obstacles(vec![(0.0, -0.08)]);
        let (status, msg) = sup
            .start_step(100, StepMove::reverse(0.10, None).unwrap())
            .unwrap_err();
        assert_eq!(status, 409);
        assert!(msg.contains("virtual margin"), "got: {msg}");
        sup.start_step(100, StepMove::forward(0.15, None).unwrap())
            .expect("forward escape away from rear virtual keep-out must be allowed");
        let _ = sup.operator_stop(150);

        // Reset to idle and place a virtual keep-out point inside Mouse's front chassis (R=+0.04, F=+0.09):
        // driving forward goes deeper -> VETOED; reversing strictly exits -> ALLOWED.
        let mut sup2 = MotionSupervisor::new(true);
        sup2.observe_lidar_on(100, &clear, SensorRig::Centered);
        sup2.observe_telemetry(TelemetryInput {
            mono_ms: 100,
            v_volts: 11.8,
            l_mps: 0.0,
            r_mps: 0.0,
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            gz_raw: 0,
            raw_line: None,
        });
        sup2.set_virtual_obstacles(vec![(0.04, 0.09)]);
        let (status, msg) = sup2
            .start_step(100, StepMove::forward(0.15, None).unwrap())
            .unwrap_err();
        assert_eq!(status, 409);
        assert!(msg.contains("virtual margin"), "got: {msg}");
        sup2.start_step(100, StepMove::reverse(0.10, None).unwrap())
            .expect("reverse escape away from front virtual keep-out must be allowed");

        // Launch-speed (v=0.07, 8 cm lookahead) consistency: a rear-side virtual point
        // (R=+0.099, F=-0.035) slides monotonically farther from center when moving forward,
        // so tick #1 at launch speed must NOT halt an already-accepted forward escape;
        // whereas a front-side virtual point (R=+0.099, F=+0.035) approaches center first -> VETOED.
        assert!(
            curved_arc_margin_detail(&[(0.099, -0.035)], 0.07, 0.0, 0.0, 1, true).is_none(),
            "launch-speed forward escape past rear-side virtual point must stay allowed"
        );
        assert!(
            curved_arc_margin_detail(&[(0.099, 0.035)], 0.07, 0.0, 0.0, 1, true).is_some(),
            "forward move across front-side virtual point must remain vetoed"
        );
    }

    #[test]
    fn reverse_drive_enforces_fresh_lidar_coverage_wheel_derived_arc_and_immediate_feedback() {
        let synth_ld19_rev_with_ranges = |f: fn(f64) -> u16| -> Vec<u8> {
            let mut out = Vec::new();
            for step in 0..36usize {
                let start_deg = (step * 10) as f64;
                let end_deg = start_deg + 9.1667;
                let mut pkt = [0u8; 47];
                pkt[0] = 0x54;
                pkt[1] = 0x2c;
                pkt[2..4].copy_from_slice(&3600u16.to_le_bytes());
                pkt[4..6].copy_from_slice(&((start_deg * 100.0).round() as u16).to_le_bytes());
                for i in 0..12usize {
                    let ang =
                        (start_deg + (end_deg - start_deg) * (i as f64 / 11.0)).rem_euclid(360.0);
                    let d_mm = f(ang);
                    let pos = 6 + i * 3;
                    pkt[pos..pos + 2].copy_from_slice(&d_mm.to_le_bytes());
                    pkt[pos + 2] = if d_mm == 0 { 0 } else { 200 };
                }
                pkt[42..44].copy_from_slice(&((end_deg * 100.0).round() as u16).to_le_bytes());
                pkt[44..46].copy_from_slice(&(step as u16).to_le_bytes());
                pkt[46] = crc8(&pkt[..46]);
                out.extend_from_slice(&pkt);
            }
            out
        };
        let clear = synth_ld19_rev_with_ranges(|_| 2000);
        let tel_at = |ms: u64| TelemetryInput {
            mono_ms: ms,
            v_volts: 11.8,
            l_mps: 0.0,
            r_mps: 0.0,
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            gz_raw: 0,
            raw_line: None,
        };

        // 1. Centered rig: stale LiDAR (> MAX_LIDAR_AGE_MS) must reject reverse Drive (503).
        let mut sup = MotionSupervisor::new(true);
        sup.observe_lidar_on(100, &clear, SensorRig::Centered);
        sup.observe_telemetry(tel_at(450));
        let (code, msg) = sup
            .set_drive(
                450,
                DriveRequest {
                    v_mps: -0.08,
                    omega_rps: 0.0,
                    lease_ms: 200,
                    allow_reverse: true,
                },
            )
            .expect_err("stale LiDAR must reject reverse drive");
        assert_eq!(code, 503, "{msg}");

        // 2. Centered rig: missing rear sector with a close 172 mm wall must reject reverse Drive (409).
        let partial_wall = synth_ld19_rev_with_ranges(|raw_deg| {
            // Centered rig: forward = 90 deg, rear = 270 deg.
            let rear_off = ((raw_deg - 270.0 + 540.0) % 360.0) - 180.0;
            if (-15.0..=5.0).contains(&rear_off) {
                0 // missing adjacent rear sector
            } else if (5.0..=25.0).contains(&rear_off) {
                172
            } else {
                2000
            }
        });
        sup.observe_lidar_on(500, &partial_wall, SensorRig::Centered);
        sup.observe_telemetry(tel_at(500));
        let (code, msg) = sup
            .set_drive(
                500,
                DriveRequest {
                    v_mps: -0.08,
                    omega_rps: 0.0,
                    lease_ms: 200,
                    allow_reverse: true,
                },
            )
            .expect_err(
                "incomplete rear coverage or close rear wall must reject centered reverse drive",
            );
        assert_eq!(code, 409, "{msg}");

        // 3. Original rig blind-reverse exception still enforces known close LiDAR hits.
        let mut sup_orig = MotionSupervisor::new(true);
        let orig_wall = synth_ld19_rev_with_ranges(|raw_deg| {
            // Original rig: forward = 270 deg, rear-left flank near raw 170 deg is unmasked.
            if (155.0..=185.0).contains(&raw_deg) {
                140
            } else {
                2000
            }
        });
        sup_orig.observe_lidar_on(100, &orig_wall, SensorRig::Original);
        sup_orig.observe_telemetry(tel_at(100));
        let (code, msg) = sup_orig
            .set_drive(
                100,
                DriveRequest {
                    v_mps: -0.08,
                    omega_rps: 0.0,
                    lease_ms: 200,
                    allow_reverse: true,
                },
            )
            .expect_err(
                "Original rig blind reverse must still enforce known close rear/flank hits",
            );
        assert_eq!(code, 409, "{msg}");

        // 4. Wheel-derived reverse arc check (B4): with +omega (CW), the tail swings LEFT (-X).
        // Place an obstacle outside the straight-back corridor (`|x| > 0.125`) where requested
        // straight reverse (-0.08, 0.0) keeps 50 mm margin (>= 35 mm), while rounded/trimmed
        // wheels (+0.020, -0.100) imply a CW tail swing that violates the 35 mm margin -> VETO!
        let mut sup_arc = MotionSupervisor::new(true);
        sup_arc.observe_lidar_on(100, &clear, SensorRig::Centered);
        let obs = vec![(-0.155_f32, -0.115_f32)];
        assert!(
            check_drive_reverse_clearance(sup_arc.last_lidar.as_ref(), &obs, &[], 100, -0.08, 0.0,)
                .is_ok(),
            "sanity check: requested straight reverse (-0.08, 0.0) clears (-0.155, -0.115)"
        );
        let res = check_final_reverse_wheel_cmd_clearance(
            sup_arc.last_lidar.as_ref(),
            &obs,
            &[],
            100,
            -0.08,
            0.0,
            0.020,
            -0.100,
            true,
        );
        assert!(
            res.is_err(),
            "rounded wheel-derived reverse arc violating margin must be vetoed: {res:?}"
        );

        // 5. Immediate feedback on newly arrived rear wall halts active reverse Drive right away
        // (without waiting for the next 50 ms command timer).
        let mut sup_live = MotionSupervisor::new(true);
        sup_live.observe_lidar_on(100, &clear, SensorRig::Centered);
        sup_live.observe_telemetry(tel_at(100));
        sup_live
            .set_drive(
                100,
                DriveRequest {
                    v_mps: -0.08,
                    omega_rps: 0.0,
                    lease_ms: 250,
                    allow_reverse: true,
                },
            )
            .expect("open rear allows reverse drive");
        let close_rear = synth_ld19_rev_with_ranges(|raw_deg| {
            let rear_off = ((raw_deg - 270.0 + 540.0) % 360.0) - 180.0;
            if rear_off.abs() <= 25.0 { 170 } else { 2000 }
        });
        let out = sup_live.observe_lidar_on(120, &close_rear, SensorRig::Centered);
        assert!(
            sup_live.is_idle() && out.uart_lines.iter().any(|l| l == ESP32_ZERO_CMD),
            "newly observed rear obstacle must halt active reverse drive immediately at 20 ms: {out:?}"
        );
    }

    #[test]
    fn effective_forward_clearance_fuses_virtual_obstacles_closer_than_lidar() {
        let mut sup = MotionSupervisor::new(true);
        let clear = synth_ld19_rev(610);
        sup.observe_lidar_on(100, &clear, SensorRig::Centered);
        let lidar_only = sup.effective_forward_clearance_m().unwrap();
        assert!((lidar_only - 0.555).abs() < 0.02, "got {lidar_only}");
        assert!(sup.virtual_forward_clearance_m().is_none());

        // Inject a low/ToF virtual obstacle 0.20 m ahead of turn center (0.145 m ahead of front ref).
        sup.set_virtual_obstacles(vec![(0.0, 0.20)]);
        let virt = sup.virtual_forward_clearance_m().unwrap();
        let eff = sup.effective_forward_clearance_m().unwrap();
        assert!((virt - 0.145).abs() < 0.01, "got {virt}");
        assert!((eff - virt).abs() < 1e-6, "effective={eff} virtual={virt}");

        // N2: Forward veto by virtual obstacle sets blocker="low_tof"; removing obstacle while idle
        // clears stale zero scale & blocker cleanly.
        sup.observe_telemetry(TelemetryInput {
            mono_ms: 100,
            v_volts: 12.0,
            l_mps: 0.0,
            r_mps: 0.0,
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            gz_raw: 0,
            raw_line: None,
        });
        let _ = sup.set_drive_with_soft_wall(
            100,
            DriveRequest {
                v_mps: 0.12,
                omega_rps: 0.0,
                lease_ms: 300,
                allow_reverse: false,
            },
            true,
        );
        assert_eq!(sup.drive_feedback().2, 0.0);
        assert_eq!(sup.reflex_blocker(), Some("low_tof"));

        // Removing the virtual obstacle while idle refreshes feedback back to clear.
        sup.set_virtual_obstacles(Vec::new());
        assert_eq!(sup.drive_feedback().2, 1.0);
        assert_eq!(sup.reflex_blocker(), None);

        // N2: Reverse command blocked by a rear obstacle MUST report blocker="rear" even when a
        // forward virtual obstacle sits at ~0.34 m.
        sup.set_virtual_obstacles(vec![(0.0, 0.395), (0.0, -0.15)]);
        let rev_res = sup.set_drive_with_soft_wall(
            110,
            DriveRequest {
                v_mps: -0.08,
                omega_rps: 0.0,
                lease_ms: 300,
                allow_reverse: true,
            },
            true,
        );
        assert!(rev_res.is_err());
        assert_eq!(sup.reflex_blocker(), Some("rear"));
    }

    #[test]
    fn active_motion_tolerates_brief_motor_sag_above_hard_floor_and_halts_sustained_or_deep_sag() {
        let mut sup = MotionSupervisor::new(true);
        let clear = synth_ld19_rev(1500);
        let tel = |ms: u64, v: f64, spd: f64, dist_cm: f64| TelemetryInput {
            mono_ms: ms,
            v_volts: v,
            l_mps: spd,
            r_mps: spd,
            odl_cm: dist_cm,
            odr_cm: dist_cm,
            el_ticks: Some((dist_cm * 83.33).round() as i64),
            er_ticks: Some((dist_cm * 83.33).round() as i64),
            gz_raw: 0,
            raw_line: None,
        };
        let drive_req = DriveRequest {
            v_mps: 0.12,
            omega_rps: 0.0,
            lease_ms: 200,
            allow_reverse: false,
        };

        // 1. Starting below MIN_BATTERY_V (10.25 V) is rejected.
        sup.observe_lidar_on(100, &clear, SensorRig::Centered);
        sup.observe_telemetry(tel(100, 10.20, 0.0, 0.0));
        assert!(sup.set_drive(100, drive_req).is_err());

        // 2. Starting at 10.45 V succeeds; brief 800 ms sag to 10.10 V (>= 9.90 V) keeps driving.
        let mut dist = 0.0f64;
        sup.observe_telemetry(tel(200, 10.45, 0.0, dist));
        assert!(sup.set_drive(200, drive_req).is_ok());
        for step in 1..=8u64 {
            let t = 200 + step * 100;
            dist += 1.2;
            sup.observe_lidar_on(t, &clear, SensorRig::Centered);
            sup.observe_telemetry(tel(t, 10.10, 0.12, dist));
            assert!(
                sup.set_drive(t, drive_req).is_ok(),
                "brief sag at t={t}ms should stay active"
            );
            let _ = sup.tick(t);
            assert!(
                sup.is_actively_driving(),
                "brief sag must not halt drive at t={t}ms"
            );
        }

        // Rebounding above 10.25 V resets the sag timer cleanly.
        dist += 1.2;
        sup.observe_lidar_on(1100, &clear, SensorRig::Centered);
        sup.observe_telemetry(tel(1100, 10.35, 0.12, dist));
        assert!(sup.set_drive(1100, drive_req).is_ok());

        // 3. Sustained < 10.25 V for >= 1500 ms halts with LowBattery.
        for step in 1..=16u64 {
            let t = 1100 + step * 100;
            dist += 1.2;
            sup.observe_lidar_on(t, &clear, SensorRig::Centered);
            sup.observe_telemetry(tel(t, 10.15, 0.12, dist));
            let _ = sup.tick(t);
            if step < 15 {
                assert!(sup.set_drive(t, drive_req).is_ok());
            }
        }
        assert!(
            !sup.is_actively_driving(),
            "sustained < 10.25 V past 1.5s must halt drive"
        );
        assert_eq!(sup.last_stop_reason, Some(StopReason::LowBattery));

        // 4. Deep instantaneous sag < 9.90 V halts immediately on frame 1.
        sup.observe_lidar_on(3000, &clear, SensorRig::Centered);
        sup.observe_telemetry(tel(3000, 10.45, 0.0, dist));
        assert!(sup.set_drive(3000, drive_req).is_ok());
        sup.observe_telemetry(tel(3050, 9.85, 0.12, dist + 0.6));
        assert!(
            !sup.is_actively_driving(),
            "deep sag < 9.90 V must halt immediately"
        );
        assert_eq!(sup.last_stop_reason, Some(StopReason::LowBattery));

        // 5. B4: A >200 ms telemetry gap while moving must immediately halt with StaleTelemetry
        //    (never silently resetting low_battery_since_ms to postpone the 1.5 s sag floor).
        sup.observe_lidar_on(4000, &clear, SensorRig::Centered);
        sup.observe_telemetry(tel(4000, 10.45, 0.0, dist));
        assert!(sup.set_drive(4000, drive_req).is_ok());
        sup.observe_telemetry(tel(4050, 10.15, 0.12, dist + 0.6));
        assert!(sup.is_actively_driving());
        sup.observe_telemetry(tel(4255, 10.15, 0.12, dist + 3.0));
        assert!(
            !sup.is_actively_driving(),
            "B4: >200 ms telemetry gap during active drive must halt immediately"
        );
        assert_eq!(sup.last_stop_reason, Some(StopReason::StaleTelemetry));

        // 6. B6: An expired Mode::Drive lease must NOT get the active-motion sag allowance.
        sup.observe_lidar_on(5000, &clear, SensorRig::Centered);
        sup.observe_telemetry(tel(5000, 10.45, 0.0, dist));
        let short_req = DriveRequest {
            v_mps: 0.12,
            omega_rps: 0.0,
            lease_ms: 50,
            allow_reverse: false,
        };
        assert!(sup.set_drive(5000, short_req).is_ok());
        sup.observe_telemetry(tel(5045, 10.15, 0.12, dist + 0.5));
        let expired_res = sup.set_drive(5055, short_req);
        assert!(
            expired_res.is_err(),
            "B6: expired drive lease at 10.15 V (< 10.25 V start floor) must be rejected"
        );
        let _ = sup.tick(5055);
        assert!(!sup.is_actively_driving());

        // 7. N1: Active unexpired PathQueueMode::Renew receives active sag allowance, while
        //    starting a new path below 10.25 V is still rejected.
        sup.observe_lidar_on(6000, &clear, SensorRig::Centered);
        sup.observe_telemetry(tel(6000, 10.45, 0.0, dist));
        let path_res = sup.start_step_with_lease(
            6000,
            StepMove::Path {
                waypoints: vec![(0.40, 0.0)],
                final_heading_deg: None,
            },
            Some(1000),
        );
        assert!(path_res.is_ok(), "starting path at 10.45 V should succeed");
        sup.observe_lidar_on(6450, &clear, SensorRig::Centered);
        sup.observe_telemetry(tel(6150, 10.15, 0.12, dist + 1.8));
        sup.observe_telemetry(tel(6300, 10.15, 0.12, dist + 3.6));
        sup.observe_telemetry(tel(6450, 10.15, 0.12, dist + 5.4));
        let (renew_res, _) = sup.modify_active_path(
            6450,
            PathQueueMode::Renew,
            PathWaypointFrame::Rover,
            &[],
            Some(1000),
            None,
        );
        assert!(
            renew_res.is_ok(),
            "N1: active unexpired path renew during brief 450 ms sag should succeed: {renew_res:?}"
        );
    }
}
