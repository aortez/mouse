//! `mouse gym longitudinal` — Issue #11 longitudinal control experiment, simulator & CLI replay.
//!
//! Measures and catalogs three distinct straight-line control primitives:
//! - `gentle-start`: time to sustained motion, L/R breakaway delay & asymmetry, initial heading
//!   change, and peak longitudinal acceleration.
//! - `precision-stop`: signed endpoint error (encoder, independent LiDAR scan-match, optional
//!   marked distance), overshoot, coast after zero command, and time to verified rest.
//! - `emergency-stop`: immediate `POST /stop` exercised independently of normal deceleration,
//!   distinguishing stop-request, zero-command, UART write, and physical-rest timestamps plus
//!   additional stopping travel, verifying smoothing never delays the emergency zero command.

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use mouse_motion::trace::StepTrace;
use mouse_sim::{
    ld19,
    occupancy::{Mount, OccupancyGrid, Pose},
    scan_match::{SearchWindow, match_scan_to_grid},
};
use moused::motion::{
    CM_PER_TICK, ESP32_ZERO_CMD, GYRO_Z_LSB_PER_CW_DPS, MAX_FORWARD_SPEED_MPS,
    MIN_FORWARD_SPEED_MPS, MotionSupervisor, StepMove, TelemetryInput,
};
use serde::Serialize;
use serde_json::Value;

const SUPPORTED_CATALOG_SPEEDS: [f64; 4] = [0.08, 0.12, 0.16, 0.20];
const UNSUPPORTED_CATALOG_SPEEDS: [f64; 2] = [0.04, 0.25];
const STANDARD_SURFACES: [&str; 2] = ["carpet", "hard-floor"];
const START_WINDOW_MS: f64 = 300.0;
const START_WINDOW_CM: f64 = 5.0;
const SUSTAINED_MOTION_MPS: f64 = 0.02;
const TICK_BREAKAWAY_CM: f64 = 0.20;
const NORMAL_DECEL_MARGIN_CM: f64 = 10.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "kebab-case")]
pub enum CaseKind {
    GentleStart,
    PrecisionStop,
    EmergencyStop,
}

impl CaseKind {
    fn as_str(self) -> &'static str {
        match self {
            Self::GentleStart => "gentle-start",
            Self::PrecisionStop => "precision-stop",
            Self::EmergencyStop => "emergency-stop",
        }
    }

    fn parse(s: &str) -> Result<Self, String> {
        match s {
            "gentle-start" | "start" => Ok(Self::GentleStart),
            "precision-stop" | "stop" => Ok(Self::PrecisionStop),
            "emergency-stop" | "estop" | "e-stop" => Ok(Self::EmergencyStop),
            _ => Err(format!(
                "unknown longitudinal case '{s}' (expected gentle-start, precision-stop, emergency-stop, or all)"
            )),
        }
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct GentleStartMetrics {
    pub time_to_sustained_motion_ms: Option<f64>,
    pub breakaway_speed_l_ms: Option<f64>,
    pub breakaway_speed_r_ms: Option<f64>,
    pub breakaway_odo_l_ms: Option<f64>,
    pub breakaway_odo_r_ms: Option<f64>,
    pub breakaway_asymmetry_ms: Option<f64>,
    pub breakaway_r_minus_l_ms: Option<f64>,
    pub initial_heading_change_deg: f64,
    pub initial_peak_abs_heading_deg: f64,
    pub peak_accel_mps2: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct PrecisionStopMetrics {
    pub encoder_travel_cm: f64,
    pub signed_endpoint_error_cm: Option<f64>,
    pub overshoot_cm: Option<f64>,
    pub coast_after_zero_cm: f64,
    pub settle_to_rest_ms: Option<f64>,
    pub lidar_travel_cm: Option<f64>,
    pub lidar_delta_deg: Option<f64>,
    pub lidar_signed_error_cm: Option<f64>,
    pub lidar_inlier_ratio: Option<f64>,
    pub marked_distance_cm: Option<f64>,
    pub marked_signed_error_cm: Option<f64>,
}

#[derive(Debug, Clone, Serialize)]
pub struct EmergencyStopMetrics {
    pub stop_request_ms: Option<f64>,
    pub stop_cmd_ms: Option<f64>,
    pub stop_uart_tx_ms: Option<f64>,
    pub physical_rest_ms: Option<f64>,
    pub request_to_cmd_ms: Option<f64>,
    pub request_to_uart_ms: Option<f64>,
    pub cmd_to_rest_ms: Option<f64>,
    pub request_to_rest_ms: Option<f64>,
    pub additional_travel_after_request_cm: Option<f64>,
    pub additional_travel_after_cmd_cm: f64,
    pub nonzero_cmds_after_request: usize,
    pub smoothing_delayed_estop: bool,
    pub triggered_before_normal_decel: Option<bool>,
}

#[derive(Debug, Clone, Serialize)]
pub struct LongitudinalTrial {
    pub label: String,
    pub case: CaseKind,
    pub surface: String,
    pub move_spec: String,
    pub requested_distance_m: Option<f64>,
    pub requested_speed_mps: Option<f64>,
    pub measured_entry_speed_mps: Option<f64>,
    pub start_v_volts: Option<f64>,
    pub min_v_volts: Option<f64>,
    pub moused_version: Option<String>,
    pub esp32_fw: Option<u32>,
    pub original_stop_reason: String,
    pub settled_at_rest: bool,
    pub aborted: bool,
    pub gentle_start: GentleStartMetrics,
    pub precision_stop: PrecisionStopMetrics,
    pub emergency_stop: EmergencyStopMetrics,
}

#[derive(Debug, Clone, Serialize)]
pub struct SpreadStats {
    pub min: f64,
    pub median: f64,
    pub max: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct CatalogEntry {
    pub case: String,
    pub surface: String,
    pub distance_cm: Option<i64>,
    pub speed_mps: f64,
    pub status: &'static str,
    pub samples: usize,
    pub completed: usize,
    pub aborted: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub entry_speed_mps: Option<SpreadStats>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sustained_motion_ms: Option<SpreadStats>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub breakaway_asym_ms: Option<SpreadStats>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub initial_heading_deg: Option<SpreadStats>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub peak_accel_mps2: Option<SpreadStats>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub signed_error_cm: Option<SpreadStats>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lidar_error_cm: Option<SpreadStats>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub overshoot_cm: Option<SpreadStats>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub coast_cm: Option<SpreadStats>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub settle_ms: Option<SpreadStats>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub request_to_cmd_ms: Option<SpreadStats>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub request_to_uart_ms: Option<SpreadStats>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub estop_travel_cm: Option<SpreadStats>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub worst_run: Option<String>,
}

#[derive(Debug, Serialize)]
struct LongitudinalReport {
    trials: Vec<LongitudinalTrial>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    catalog: Vec<CatalogEntry>,
}

fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn round2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

fn round1(v: f64) -> f64 {
    (v * 10.0).round() / 10.0
}

fn hex_decode(hex: &str) -> Option<Vec<u8>> {
    let bytes = hex.as_bytes();
    let (pairs, rem) = bytes.as_chunks::<2>();
    if !rem.is_empty() {
        return None;
    }
    let mut out = Vec::with_capacity(pairs.len());
    for &[hi_b, lo_b] in pairs {
        let hi = (hi_b as char).to_digit(16)?;
        let lo = (lo_b as char).to_digit(16)?;
        out.push(((hi << 4) | lo) as u8);
    }
    Some(out)
}

fn measure_lidar_forward_cm(trace: &StepTrace) -> Option<(f64, f64, f64)> {
    let pre_raw = hex_decode(trace.pre_scan_hex.as_deref()?)?;
    let post_raw = hex_decode(trace.post_scan_hex.as_deref()?)?;
    let pre_samples: Vec<_> = ld19::decode(&pre_raw)
        .frames
        .into_iter()
        .flat_map(|f| f.samples)
        .collect();
    let post_samples: Vec<_> = ld19::decode(&post_raw)
        .frames
        .into_iter()
        .flat_map(|f| f.samples)
        .collect();
    if pre_samples.len() < 100 || post_samples.len() < 100 {
        return None;
    }
    let mount = Mount::mouse();
    // Use 2 cm cells and an unbiased ±0.72 m window from origin so LiDAR displacement is
    // strictly independent of encoder odometry across small (10 cm) and large (60 cm) steps.
    let mut grid = OccupancyGrid::centered(4.0, 0.02);
    grid.integrate_scan(Pose::default(), &mount, &pre_samples);
    let window = SearchWindow {
        xy_radius_m: 0.72,
        yaw_radius_deg: 25.0,
        prior_weight: 0.0,
    };
    let res = match_scan_to_grid(&grid, &mount, &post_samples, Pose::default(), window);
    if !res.accepted {
        return None;
    }
    let fwd_cm = res.pose.y_m * 100.0;
    Some((fwd_cm, res.delta_deg, res.inlier_ratio))
}

fn parse_forward_spec(move_spec: &str) -> (Option<f64>, Option<f64>) {
    let Some(rest) = move_spec
        .strip_prefix("forward:")
        .or_else(|| move_spec.strip_prefix("fwd:"))
    else {
        return (None, None);
    };
    match rest.split_once('@') {
        Some((d, s)) => (d.trim().parse::<f64>().ok(), s.trim().parse::<f64>().ok()),
        None => (rest.trim().parse::<f64>().ok(), None),
    }
}

fn is_zero_t1_raw(raw: &str) -> bool {
    let Ok(v) = serde_json::from_str::<Value>(raw.trim()) else {
        return false;
    };
    v.get("T").and_then(Value::as_i64) == Some(1)
        && v.get("L")
            .and_then(Value::as_f64)
            .is_some_and(|l| l.abs() <= 1e-6)
        && v.get("R")
            .and_then(Value::as_f64)
            .is_some_and(|r| r.abs() <= 1e-6)
}

fn is_nonzero_t1_raw(raw: &str) -> bool {
    let Ok(v) = serde_json::from_str::<Value>(raw.trim()) else {
        return false;
    };
    v.get("T").and_then(Value::as_i64) == Some(1)
        && (v
            .get("L")
            .and_then(Value::as_f64)
            .is_some_and(|l| l.abs() > 1e-6)
            || v.get("R")
                .and_then(Value::as_f64)
                .is_some_and(|r| r.abs() > 1e-6))
}

fn interpolate_travel_cm(trace: &StepTrace, target_ms: f64) -> Option<f64> {
    if trace.telemetry.is_empty() {
        return None;
    }
    let avg = |i: usize| 0.5 * (trace.telemetry[i].delta_odl_cm + trace.telemetry[i].delta_odr_cm);
    if target_ms <= trace.telemetry[0].t_ms {
        return Some(avg(0));
    }
    let last = trace.telemetry.len() - 1;
    if target_ms >= trace.telemetry[last].t_ms {
        return Some(avg(last));
    }
    for i in 1..trace.telemetry.len() {
        let t0 = trace.telemetry[i - 1].t_ms;
        let t1 = trace.telemetry[i].t_ms;
        if target_ms <= t1 {
            if (t1 - t0).abs() < 1e-6 {
                return Some(avg(i));
            }
            let frac = ((target_ms - t0) / (t1 - t0)).clamp(0.0, 1.0);
            return Some(avg(i - 1) + frac * (avg(i) - avg(i - 1)));
        }
    }
    Some(avg(last))
}

fn speed_near_ms(trace: &StepTrace, target_ms: f64) -> Option<f64> {
    trace
        .telemetry
        .iter()
        .rev()
        .find(|s| s.t_ms <= target_ms + 10.0 && s.t_ms >= 0.0)
        .map(|s| 0.5 * (s.left_mps + s.right_mps))
}

pub fn analyze_trace_json(
    label: impl Into<String>,
    text: &str,
    case_override: Option<CaseKind>,
    surface_override: Option<&str>,
    marked_cm_override: Option<f64>,
) -> Result<LongitudinalTrial, String> {
    let label = label.into();
    let root: Value =
        serde_json::from_str(text).map_err(|e| format!("invalid trace JSON ({label}): {e}"))?;
    let trace = StepTrace::parse_json(label.clone(), text)?;

    let (spec_dist_m, spec_speed_mps) = parse_forward_spec(&trace.metrics.move_spec);
    let requested_distance_m = root
        .get("requested_distance_m")
        .and_then(Value::as_f64)
        .or(spec_dist_m);
    let requested_speed_mps = root
        .get("requested_speed_mps")
        .and_then(Value::as_f64)
        .or(spec_speed_mps)
        .or_else(|| {
            trace
                .metrics
                .move_spec
                .starts_with("forward:")
                .then_some(0.16)
        });
    let moused_version = root
        .get("moused_version")
        .and_then(Value::as_str)
        .map(ToOwned::to_owned);
    let esp32_fw = root
        .get("esp32_fw")
        .and_then(Value::as_u64)
        .and_then(|n| u32::try_from(n).ok())
        .or_else(|| {
            root.get("events")
                .and_then(Value::as_array)
                .and_then(|evs| {
                    evs.iter().find_map(|ev| {
                        let raw = ev.get("raw").and_then(Value::as_str)?;
                        let v: Value = serde_json::from_str(raw.trim()).ok()?;
                        v.get("fw")
                            .and_then(Value::as_u64)
                            .and_then(|n| u32::try_from(n).ok())
                    })
                })
        });
    let surface = surface_override
        .map(ToOwned::to_owned)
        .or_else(|| {
            root.get("surface")
                .and_then(Value::as_str)
                .map(ToOwned::to_owned)
        })
        .unwrap_or_else(|| "unknown".to_owned());
    let marked_distance_cm =
        marked_cm_override.or_else(|| root.get("marked_distance_cm").and_then(Value::as_f64));

    let case = match case_override {
        Some(c) => c,
        None => match root.get("case").and_then(Value::as_str) {
            Some(s) => CaseKind::parse(s)?,
            None if trace.metrics.stop_reason == "operator_stop" => CaseKind::EmergencyStop,
            None => CaseKind::PrecisionStop,
        },
    };

    // Extract raw microsecond timeline for stop_request / tx / uart_tx ordering.
    let events = root
        .get("events")
        .and_then(Value::as_array)
        .ok_or_else(|| format!("missing `events` array in {label}"))?;
    let mut first_drive_us: Option<u64> = None;
    let mut stop_request_us: Option<u64> = None;
    let mut stop_event_us: Option<u64> = None;
    let mut tx_events: Vec<(u64, String)> = Vec::new();
    let mut uart_tx_events: Vec<(u64, String)> = Vec::new();
    for ev in events {
        let Some(us) = ev.get("us").and_then(Value::as_u64) else {
            continue;
        };
        let Some(kind) = ev.get("kind").and_then(Value::as_str) else {
            continue;
        };
        let raw = ev.get("raw").and_then(Value::as_str).unwrap_or("");
        match kind {
            "tx" => {
                if first_drive_us.is_none() && is_nonzero_t1_raw(raw) {
                    first_drive_us = Some(us);
                }
                tx_events.push((us, raw.to_owned()));
            }
            "uart_tx" => uart_tx_events.push((us, raw.to_owned())),
            "stop_request" => {
                if stop_request_us.is_none() {
                    stop_request_us = Some(us);
                }
            }
            "stop" => {
                if stop_event_us.is_none() {
                    stop_event_us = Some(us);
                }
            }
            _ => {}
        }
    }
    let first_drive_us = first_drive_us.unwrap_or(0);
    let rel_ms = |us: u64| (us as f64 - first_drive_us as f64) / 1000.0;

    // Gentle start metrics.
    let active_tel: Vec<_> = trace.telemetry.iter().filter(|s| s.t_ms >= 0.0).collect();
    let time_to_sustained_motion_ms = active_tel.windows(2).find_map(|w| {
        let v0 = 0.5 * (w[0].left_mps + w[0].right_mps);
        let v1 = 0.5 * (w[1].left_mps + w[1].right_mps);
        (v0 >= SUSTAINED_MOTION_MPS && v1 >= SUSTAINED_MOTION_MPS).then_some(round1(w[0].t_ms))
    });
    let breakaway_odo_l_ms = active_tel
        .iter()
        .find(|s| s.delta_odl_cm.abs() >= TICK_BREAKAWAY_CM)
        .map(|s| round1(s.t_ms));
    let breakaway_odo_r_ms = active_tel
        .iter()
        .find(|s| s.delta_odr_cm.abs() >= TICK_BREAKAWAY_CM)
        .map(|s| round1(s.t_ms));
    let breakaway_r_minus_l_ms = match (breakaway_odo_l_ms, breakaway_odo_r_ms) {
        (Some(l), Some(r)) => Some(round1(r - l)),
        _ => None,
    };
    let breakaway_asymmetry_ms = breakaway_r_minus_l_ms.map(f64::abs).map(round1);

    // Initial heading change over start window (first 300 ms or 5 cm travel, whichever is later).
    let start_window_end_ms = active_tel
        .iter()
        .find(|s| 0.5 * (s.delta_odl_cm + s.delta_odr_cm) >= START_WINDOW_CM)
        .map(|s| s.t_ms.max(START_WINDOW_MS))
        .unwrap_or(START_WINDOW_MS);
    let mut initial_heading_change_deg = 0.0_f64;
    let mut initial_peak_abs_heading_deg = 0.0_f64;
    for s in &active_tel {
        if s.t_ms <= start_window_end_ms + 1.0 {
            initial_heading_change_deg = s.integrated_yaw_deg;
            initial_peak_abs_heading_deg =
                initial_peak_abs_heading_deg.max(s.integrated_yaw_deg.abs());
        }
    }

    // Peak longitudinal acceleration during launch phase (prior to zero stop).
    let zero_stop_ms = trace.metrics.zero_stop_ms;
    let mut peak_accel_mps2 = 0.0_f64;
    for w in active_tel.windows(2) {
        if zero_stop_ms.is_some_and(|z| w[1].t_ms > z) {
            break;
        }
        let dt_s = (w[1].t_ms - w[0].t_ms) / 1000.0;
        if (0.03..=0.25).contains(&dt_s) {
            let v0 = 0.5 * (w[0].left_mps + w[0].right_mps);
            let v1 = 0.5 * (w[1].left_mps + w[1].right_mps);
            let a = (v1 - v0) / dt_s;
            if a > peak_accel_mps2 {
                peak_accel_mps2 = a;
            }
        }
    }

    // Precision stop metrics.
    let encoder_travel_cm = round2(trace.metrics.avg_arc_cm);
    let max_travel_cm = active_tel
        .iter()
        .map(|s| 0.5 * (s.delta_odl_cm + s.delta_odr_cm))
        .fold(0.0_f64, f64::max);
    let req_cm = requested_distance_m.map(|m| m * 100.0);
    let signed_endpoint_error_cm = req_cm.map(|r| round2(encoder_travel_cm - r));
    let overshoot_cm = req_cm.map(|r| round2((max_travel_cm - r).max(0.0)));
    let lidar_truth = measure_lidar_forward_cm(&trace);
    let (lidar_travel_cm, lidar_delta_deg, lidar_inlier_ratio, lidar_signed_error_cm) =
        match lidar_truth {
            Some((fwd_cm, deg, inliers)) => (
                Some(round2(fwd_cm)),
                Some(round2(deg)),
                Some(round3(inliers)),
                req_cm.map(|r| round2(fwd_cm - r)),
            ),
            None => (None, None, None, None),
        };
    let marked_signed_error_cm = match (marked_distance_cm, req_cm) {
        (Some(m), Some(r)) => Some(round2(m - r)),
        _ => None,
    };

    // Emergency stop timestamps & smoothing audit.
    let effective_req_us = stop_request_us.or(stop_event_us);
    let stop_request_ms = effective_req_us.map(|u| round2(rel_ms(u)));
    let stop_cmd_us = effective_req_us
        .and_then(|req| {
            tx_events
                .iter()
                .find(|(us, raw)| *us >= req && is_zero_t1_raw(raw))
                .map(|(us, _)| *us)
        })
        .or_else(|| {
            tx_events
                .iter()
                .find(|(us, raw)| *us > first_drive_us && is_zero_t1_raw(raw))
                .map(|(us, _)| *us)
        });
    let stop_cmd_ms = stop_cmd_us.map(|u| round2(rel_ms(u)));
    let stop_uart_tx_us = effective_req_us
        .and_then(|req| {
            uart_tx_events
                .iter()
                .find(|(us, raw)| *us >= req && is_zero_t1_raw(raw))
                .map(|(us, _)| *us)
        })
        .or_else(|| {
            uart_tx_events
                .iter()
                .find(|(us, raw)| *us > first_drive_us && is_zero_t1_raw(raw))
                .map(|(us, _)| *us)
        });
    let stop_uart_tx_ms = stop_uart_tx_us.map(|u| round2(rel_ms(u)));
    let physical_rest_ms = match (trace.metrics.zero_stop_ms, trace.metrics.settle_to_rest_ms) {
        (Some(z), Some(settle)) => Some(round2(z + settle)),
        _ => None,
    };
    let request_to_cmd_ms = match (effective_req_us, stop_cmd_us) {
        (Some(r), Some(c)) if c >= r => Some(round3((c - r) as f64 / 1000.0)),
        _ => None,
    };
    let request_to_uart_ms = match (effective_req_us, stop_uart_tx_us) {
        (Some(r), Some(u)) if u >= r => Some(round3((u - r) as f64 / 1000.0)),
        _ => None,
    };
    let cmd_to_rest_ms = match (stop_cmd_ms, physical_rest_ms) {
        (Some(c), Some(r)) => Some(round1((r - c).max(0.0))),
        _ => trace.metrics.settle_to_rest_ms.map(round1),
    };
    let request_to_rest_ms = match (stop_request_ms, physical_rest_ms) {
        (Some(req), Some(r)) => Some(round1((r - req).max(0.0))),
        _ => None,
    };
    let nonzero_cmds_after_request = effective_req_us.map_or(0, |req| {
        tx_events
            .iter()
            .filter(|(us, raw)| *us > req && is_nonzero_t1_raw(raw))
            .count()
    });
    let smoothing_delayed_estop =
        nonzero_cmds_after_request > 0 || request_to_cmd_ms.is_some_and(|dt| dt > 5.0);

    let travel_at_request_cm = stop_request_ms.and_then(|ms| interpolate_travel_cm(&trace, ms));
    let additional_travel_after_request_cm =
        travel_at_request_cm.map(|at_req| round2((encoder_travel_cm - at_req).max(0.0)));
    let triggered_before_normal_decel = match (req_cm, travel_at_request_cm) {
        (Some(total), Some(at_req)) => Some(total - at_req >= NORMAL_DECEL_MARGIN_CM),
        _ => None,
    };

    // Measured entry speed: right at stop_request for E-stop, or peak steady speed before decel.
    let measured_entry_speed_mps = match case {
        CaseKind::EmergencyStop => stop_request_ms
            .and_then(|ms| speed_near_ms(&trace, ms))
            .map(round3),
        CaseKind::GentleStart | CaseKind::PrecisionStop => {
            let max_v = active_tel
                .iter()
                .filter(|s| zero_stop_ms.is_none_or(|z| s.t_ms <= z))
                .map(|s| 0.5 * (s.left_mps + s.right_mps))
                .fold(0.0_f64, f64::max);
            (max_v > 1e-4).then_some(round3(max_v))
        }
    };

    let expected_reason = match case {
        CaseKind::EmergencyStop => "operator_stop",
        CaseKind::GentleStart | CaseKind::PrecisionStop => "target_reached",
    };
    let aborted = trace.metrics.stop_reason != expected_reason || !trace.metrics.settled_at_rest;

    Ok(LongitudinalTrial {
        label,
        case,
        surface,
        move_spec: trace.metrics.move_spec,
        requested_distance_m,
        requested_speed_mps,
        measured_entry_speed_mps,
        start_v_volts: trace.metrics.start_v_volts.map(round2),
        min_v_volts: trace.metrics.min_v_volts.map(round2),
        moused_version,
        esp32_fw,
        original_stop_reason: trace.metrics.stop_reason,
        settled_at_rest: trace.metrics.settled_at_rest,
        aborted,
        gentle_start: GentleStartMetrics {
            time_to_sustained_motion_ms,
            breakaway_speed_l_ms: trace.metrics.breakaway_speed_l_ms.map(round1),
            breakaway_speed_r_ms: trace.metrics.breakaway_speed_r_ms.map(round1),
            breakaway_odo_l_ms,
            breakaway_odo_r_ms,
            breakaway_asymmetry_ms,
            breakaway_r_minus_l_ms,
            initial_heading_change_deg: round2(initial_heading_change_deg),
            initial_peak_abs_heading_deg: round2(initial_peak_abs_heading_deg),
            peak_accel_mps2: round2(peak_accel_mps2),
        },
        precision_stop: PrecisionStopMetrics {
            encoder_travel_cm,
            signed_endpoint_error_cm,
            overshoot_cm,
            coast_after_zero_cm: round2(trace.metrics.coast_after_zero_cm),
            settle_to_rest_ms: trace.metrics.settle_to_rest_ms.map(round1),
            lidar_travel_cm,
            lidar_delta_deg,
            lidar_signed_error_cm,
            lidar_inlier_ratio,
            marked_distance_cm: marked_distance_cm.map(round2),
            marked_signed_error_cm,
        },
        emergency_stop: EmergencyStopMetrics {
            stop_request_ms,
            stop_cmd_ms,
            stop_uart_tx_ms,
            physical_rest_ms,
            request_to_cmd_ms,
            request_to_uart_ms,
            cmd_to_rest_ms,
            request_to_rest_ms,
            additional_travel_after_request_cm,
            additional_travel_after_cmd_cm: round2(trace.metrics.coast_after_zero_cm),
            nonzero_cmds_after_request,
            smoothing_delayed_estop,
            triggered_before_normal_decel,
        },
    })
}

fn spread(values: &[f64]) -> Option<SpreadStats> {
    if values.is_empty() {
        return None;
    }
    let mut v = values.to_vec();
    v.sort_by(|a, b| a.total_cmp(b));
    let n = v.len();
    let median = if n % 2 == 1 {
        v[n / 2]
    } else {
        0.5 * (v[n / 2 - 1] + v[n / 2])
    };
    Some(SpreadStats {
        min: round2(v[0]),
        median: round2(median),
        max: round2(v[n - 1]),
    })
}

pub fn build_catalog(
    trials: &[LongitudinalTrial],
    include_standard_gaps: bool,
) -> Vec<CatalogEntry> {
    type Key = (CaseKind, String, Option<i64>, i64);
    let mut grouped: BTreeMap<Key, Vec<&LongitudinalTrial>> = BTreeMap::new();
    for t in trials {
        let dist_cm = t.requested_distance_m.map(|m| (m * 100.0).round() as i64);
        let speed_mm = (t.requested_speed_mps.unwrap_or(0.16) * 1000.0).round() as i64;
        grouped
            .entry((t.case, t.surface.clone(), dist_cm, speed_mm))
            .or_default()
            .push(t);
        // Every completed straight precision-stop step also executes a full launch from rest,
        // so include it in gentle-start statistics when no separate gentle-start trials exist.
        if t.case == CaseKind::PrecisionStop {
            let has_explicit_start = trials.iter().any(|other| {
                other.case == CaseKind::GentleStart
                    && other.surface == t.surface
                    && other
                        .requested_distance_m
                        .map(|m| (m * 100.0).round() as i64)
                        == dist_cm
                    && (other.requested_speed_mps.unwrap_or(0.16) * 1000.0).round() as i64
                        == speed_mm
            });
            if !has_explicit_start {
                grouped
                    .entry((CaseKind::GentleStart, t.surface.clone(), dist_cm, speed_mm))
                    .or_default()
                    .push(t);
            }
        }
    }

    let mut entries = Vec::new();
    for ((case, surface, dist_cm, speed_mm), group) in &grouped {
        let speed_mps = *speed_mm as f64 / 1000.0;
        let completed = group.iter().filter(|t| !t.aborted).count();
        let aborted = group.len() - completed;
        let valid: Vec<&LongitudinalTrial> = group.iter().copied().filter(|t| !t.aborted).collect();
        let src = if valid.is_empty() { group } else { &valid };

        let collect = |f: fn(&LongitudinalTrial) -> Option<f64>| -> Vec<f64> {
            src.iter().filter_map(|t| f(t)).collect()
        };
        let worst_run = match case {
            CaseKind::GentleStart => src
                .iter()
                .max_by(|a, b| {
                    a.gentle_start
                        .time_to_sustained_motion_ms
                        .unwrap_or(0.0)
                        .total_cmp(&b.gentle_start.time_to_sustained_motion_ms.unwrap_or(0.0))
                })
                .map(|t| {
                    format!(
                        "{} (start={:.0}ms, asym={:.0}ms, yaw={:+.1}°)",
                        t.label,
                        t.gentle_start.time_to_sustained_motion_ms.unwrap_or(0.0),
                        t.gentle_start.breakaway_asymmetry_ms.unwrap_or(0.0),
                        t.gentle_start.initial_heading_change_deg
                    )
                }),
            CaseKind::PrecisionStop => src
                .iter()
                .max_by(|a, b| {
                    a.precision_stop
                        .signed_endpoint_error_cm
                        .unwrap_or(0.0)
                        .abs()
                        .total_cmp(
                            &b.precision_stop
                                .signed_endpoint_error_cm
                                .unwrap_or(0.0)
                                .abs(),
                        )
                })
                .map(|t| {
                    format!(
                        "{} (err={:+.2}cm, coast={:.2}cm)",
                        t.label,
                        t.precision_stop.signed_endpoint_error_cm.unwrap_or(0.0),
                        t.precision_stop.coast_after_zero_cm
                    )
                }),
            CaseKind::EmergencyStop => src
                .iter()
                .max_by(|a, b| {
                    a.emergency_stop
                        .additional_travel_after_request_cm
                        .unwrap_or(a.emergency_stop.additional_travel_after_cmd_cm)
                        .total_cmp(
                            &b.emergency_stop
                                .additional_travel_after_request_cm
                                .unwrap_or(b.emergency_stop.additional_travel_after_cmd_cm),
                        )
                })
                .map(|t| {
                    format!(
                        "{} (stop_dist={:.2}cm, req->cmd={:.2}ms)",
                        t.label,
                        t.emergency_stop
                            .additional_travel_after_request_cm
                            .unwrap_or(t.emergency_stop.additional_travel_after_cmd_cm),
                        t.emergency_stop.request_to_cmd_ms.unwrap_or(0.0)
                    )
                }),
        };

        entries.push(CatalogEntry {
            case: case.as_str().to_owned(),
            surface: surface.clone(),
            distance_cm: *dist_cm,
            speed_mps,
            status: "measured",
            samples: group.len(),
            completed,
            aborted,
            entry_speed_mps: spread(&collect(|t| t.measured_entry_speed_mps)),
            sustained_motion_ms: spread(&collect(|t| t.gentle_start.time_to_sustained_motion_ms)),
            breakaway_asym_ms: spread(&collect(|t| t.gentle_start.breakaway_asymmetry_ms)),
            initial_heading_deg: spread(
                &src.iter()
                    .map(|t| t.gentle_start.initial_heading_change_deg)
                    .collect::<Vec<_>>(),
            ),
            peak_accel_mps2: spread(
                &src.iter()
                    .map(|t| t.gentle_start.peak_accel_mps2)
                    .collect::<Vec<_>>(),
            ),
            signed_error_cm: spread(&collect(|t| t.precision_stop.signed_endpoint_error_cm)),
            lidar_error_cm: spread(&collect(|t| t.precision_stop.lidar_signed_error_cm)),
            overshoot_cm: spread(&collect(|t| t.precision_stop.overshoot_cm)),
            coast_cm: spread(
                &src.iter()
                    .map(|t| t.precision_stop.coast_after_zero_cm)
                    .collect::<Vec<_>>(),
            ),
            settle_ms: spread(&collect(|t| t.precision_stop.settle_to_rest_ms)),
            request_to_cmd_ms: spread(&collect(|t| t.emergency_stop.request_to_cmd_ms)),
            request_to_uart_ms: spread(&collect(|t| t.emergency_stop.request_to_uart_ms)),
            estop_travel_cm: spread(&collect(|t| {
                t.emergency_stop
                    .additional_travel_after_request_cm
                    .or(Some(t.emergency_stop.additional_travel_after_cmd_cm))
            })),
            worst_run,
        });
    }

    if include_standard_gaps {
        for surface in STANDARD_SURFACES {
            for &spd in &SUPPORTED_CATALOG_SPEEDS {
                let speed_mm = (spd * 1000.0).round() as i64;
                for case in [
                    CaseKind::GentleStart,
                    CaseKind::PrecisionStop,
                    CaseKind::EmergencyStop,
                ] {
                    let has_any = grouped
                        .keys()
                        .any(|(c, s, _, sm)| *c == case && s == surface && *sm == speed_mm);
                    if !has_any {
                        entries.push(CatalogEntry {
                            case: case.as_str().to_owned(),
                            surface: surface.to_owned(),
                            distance_cm: None,
                            speed_mps: spd,
                            status: "unknown",
                            samples: 0,
                            completed: 0,
                            aborted: 0,
                            entry_speed_mps: None,
                            sustained_motion_ms: None,
                            breakaway_asym_ms: None,
                            initial_heading_deg: None,
                            peak_accel_mps2: None,
                            signed_error_cm: None,
                            lidar_error_cm: None,
                            overshoot_cm: None,
                            coast_cm: None,
                            settle_ms: None,
                            request_to_cmd_ms: None,
                            request_to_uart_ms: None,
                            estop_travel_cm: None,
                            worst_run: None,
                        });
                    }
                }
            }
            for &spd in &UNSUPPORTED_CATALOG_SPEEDS {
                entries.push(CatalogEntry {
                    case: "all".to_owned(),
                    surface: surface.to_owned(),
                    distance_cm: None,
                    speed_mps: spd,
                    status: "unsupported",
                    samples: 0,
                    completed: 0,
                    aborted: 0,
                    entry_speed_mps: None,
                    sustained_motion_ms: None,
                    breakaway_asym_ms: None,
                    initial_heading_deg: None,
                    peak_accel_mps2: None,
                    signed_error_cm: None,
                    lidar_error_cm: None,
                    overshoot_cm: None,
                    coast_cm: None,
                    settle_ms: None,
                    request_to_cmd_ms: None,
                    request_to_uart_ms: None,
                    estop_travel_cm: None,
                    worst_run: None,
                });
            }
        }
    }

    entries
}

/// Deterministic surface plant parameters for the offline longitudinal simulator.
#[derive(Clone, Copy)]
struct SimSurfacePlant {
    name: &'static str,
    breakaway_l_ms: u64,
    breakaway_r_ms: u64,
    motor_tau_s: f64,
    active_brake_decel_mps2: f64,
    yaw_kick_dps_per_mps_diff: f64,
}

const SIM_CARPET_PLANT: SimSurfacePlant = SimSurfacePlant {
    name: "sim-carpet",
    // Calibrated against 25 live carpet trials: right wheel breaks away ~35 ms earlier than left,
    // sustained motion near ~95 ms, active-brake coast ≈ 0.072 s * v.
    breakaway_l_ms: 120,
    breakaway_r_ms: 85,
    motor_tau_s: 0.075,
    active_brake_decel_mps2: 1.05,
    yaw_kick_dps_per_mps_diff: 80.0,
};

const SIM_HARD_FLOOR_PLANT: SimSurfacePlant = SimSurfacePlant {
    name: "sim-hard-floor",
    // Calibrated against 23 live oak hardwood trials: symmetric breakaway (0 ms median R-L
    // asymmetry), sustained motion near ~105 ms, longer active-brake E-stop coast (~1.76 cm
    // median / 2.33 cm max at 0.20 m/s).
    breakaway_l_ms: 85,
    breakaway_r_ms: 85,
    motor_tau_s: 0.060,
    active_brake_decel_mps2: 0.85,
    yaw_kick_dps_per_mps_diff: 90.0,
};

/// Build a synthetic 360° LD19 revolution inside a rectangular 2.4 m × 2.0 m room so
/// independent 2D LiDAR scan-matching recovers ground-truth longitudinal travel in simulation.
fn synth_room_ld19_rev(chassis_y_m: f64, chassis_heading_deg: f64) -> Vec<u8> {
    let mount = Mount::mouse();
    let rad = chassis_heading_deg.to_radians();
    let sx = mount.forward_offset_m * rad.sin();
    let sy = chassis_y_m + mount.forward_offset_m * rad.cos();
    let half_w = 1.20_f64;
    let y_front = 1.80_f64;
    let y_back = -0.80_f64;

    let mut out = Vec::with_capacity(32 * 47);
    let total = 384usize;
    let per_frame = 12usize;
    let step_deg = 360.0 / total as f64;
    for chunk in 0..(total / per_frame) {
        let start_deg = (chunk * per_frame) as f64 * step_deg;
        let end_deg = ((chunk + 1) * per_frame - 1) as f64 * step_deg;
        let mut frame = [0u8; 47];
        frame[0] = 0x54;
        frame[1] = 0x2c;
        frame[2..4].copy_from_slice(&3600u16.to_le_bytes());
        frame[4..6].copy_from_slice(&((start_deg * 100.0).round() as u16).to_le_bytes());
        for j in 0..per_frame {
            let raw_deg = start_deg + j as f64 * step_deg;
            let rel_deg = (raw_deg - mount.forward_deg).rem_euclid(360.0);
            let world_rad = (chassis_heading_deg + rel_deg).to_radians();
            let dx = world_rad.sin();
            let dy = world_rad.cos();
            let mut best = 4.0_f64;
            if dx > 1e-6 {
                best = best.min((half_w - sx) / dx);
            } else if dx < -1e-6 {
                best = best.min((-half_w - sx) / dx);
            }
            if dy > 1e-6 {
                best = best.min((y_front - sy) / dy);
            } else if dy < -1e-6 {
                best = best.min((y_back - sy) / dy);
            }
            let dist_mm = (best.clamp(0.10, 4.0) * 1000.0).round() as u16;
            let off = 6 + j * 3;
            frame[off..off + 2].copy_from_slice(&dist_mm.to_le_bytes());
            frame[off + 2] = 220;
        }
        frame[42..44].copy_from_slice(&((end_deg * 100.0).round() as u16).to_le_bytes());
        frame[44..46].copy_from_slice(&((chunk as u16) * 3).to_le_bytes());
        frame[46] = ld19::crc8(&frame[..46]);
        out.extend_from_slice(&frame);
    }
    out
}

fn apply_sim_uart_cmds(
    lines: &[String],
    at_ms: u64,
    sup: &mut MotionSupervisor,
    cmd_l: &mut f64,
    cmd_r: &mut f64,
    first_cmd_ms: &mut Option<u64>,
) {
    for line in lines {
        if let Ok(v) = serde_json::from_str::<Value>(line.trim())
            && v.get("T").and_then(Value::as_i64) == Some(1)
            && let (Some(l), Some(r)) = (
                v.get("L").and_then(Value::as_f64),
                v.get("R").and_then(Value::as_f64),
            )
        {
            *cmd_l = l;
            *cmd_r = r;
            if first_cmd_ms.is_none() && (l.abs() > 1e-6 || r.abs() > 1e-6) {
                *first_cmd_ms = Some(at_ms);
            }
            sup.record_uart_write_us(at_ms * 1000 + 350, line);
        }
    }
}

fn run_single_sim_case(
    case: CaseKind,
    plant: SimSurfacePlant,
    distance_m: f64,
    speed_mps: f64,
    estop_at_cm: Option<f64>,
) -> Result<LongitudinalTrial, String> {
    let mut sup = MotionSupervisor::new(true);
    let mut now_ms: u64 = 100;
    let mut pos_l_cm: f64 = 0.0;
    let mut pos_r_cm: f64 = 0.0;
    let mut vel_l: f64 = 0.0;
    let mut vel_r: f64 = 0.0;
    let mut cmd_l: f64 = 0.0;
    let mut cmd_r: f64 = 0.0;
    let mut heading_deg: f64 = 0.0;
    let mut gz_samples: u64 = 1000;
    let mut gz_sum: i64 = -12_000;
    let mut first_cmd_ms: Option<u64> = None;
    let mut estop_fired = false;

    let make_tel = |ms: u64,
                    vl: f64,
                    vr: f64,
                    pl_cm: f64,
                    pr_cm: f64,
                    gz_raw: i64,
                    gn: u64,
                    gzs: i64|
     -> TelemetryInput {
        let el = (pl_cm / CM_PER_TICK).round() as i64;
        let er = (pr_cm / CM_PER_TICK).round() as i64;
        let raw = format!(
            "{{\"T\":1001,\"L\":{vl:.3},\"R\":{vr:.3},\"odl\":{:.0},\"odr\":{:.0},\"el\":{el},\"er\":{er},\"gz\":{gz_raw},\"v\":1185,\"fw\":7,\"stall\":0,\"stalls\":0,\"rec_l\":0,\"rec_r\":0,\"ms\":{ms},\"gn\":{gn},\"gzs\":{gzs}}}\r\n",
            pl_cm, pr_cm
        );
        TelemetryInput {
            mono_ms: ms,
            v_volts: 11.85,
            odl_cm: pl_cm.round(),
            odr_cm: pr_cm.round(),
            el_ticks: Some(el),
            er_ticks: Some(er),
            l_mps: vl,
            r_mps: vr,
            gz_raw,
            raw_line: Some(raw),
        }
    };

    let init_scan = synth_room_ld19_rev(0.0, 0.0);
    let _ = sup.observe_lidar(now_ms, &init_scan);
    let _ = sup.observe_telemetry(make_tel(
        now_ms, 0.0, 0.0, 0.0, 0.0, -12, gz_samples, gz_sum,
    ));

    now_ms += 10;
    let mv = StepMove::forward(distance_m, Some(speed_mps))?;
    let (_id, start_out) = sup
        .start_step(now_ms, mv)
        .map_err(|(_, msg)| format!("sim start_step failed: {msg}"))?;
    apply_sim_uart_cmds(
        &start_out.uart_lines,
        now_ms,
        &mut sup,
        &mut cmd_l,
        &mut cmd_r,
        &mut first_cmd_ms,
    );

    for _ in 0..450 {
        if sup.is_idle() {
            break;
        }
        now_ms += 50;
        let dt_s = 0.05;
        let elapsed_since_cmd = first_cmd_ms.map_or(0, |t0| now_ms.saturating_sub(t0));

        // Integrate L/R wheel plant with breakaway delay and active short-brake coast.
        let step_wheel = |v: f64, cmd: f64, breakaway_ms: u64| -> f64 {
            if cmd.abs() <= 1e-5 {
                let decel = plant.active_brake_decel_mps2 * dt_s;
                if v.abs() <= decel {
                    0.0
                } else {
                    v - v.signum() * decel
                }
            } else if v.abs() < 1e-4 && elapsed_since_cmd < breakaway_ms {
                0.0
            } else {
                let alpha = (dt_s / (plant.motor_tau_s + dt_s)).clamp(0.0, 1.0);
                v + alpha * (cmd - v)
            }
        };
        vel_l = step_wheel(vel_l, cmd_l, plant.breakaway_l_ms);
        vel_r = step_wheel(vel_r, cmd_r, plant.breakaway_r_ms);
        pos_l_cm += vel_l * dt_s * 100.0;
        pos_r_cm += vel_r * dt_s * 100.0;

        let yaw_rate_dps = (vel_l - vel_r) * plant.yaw_kick_dps_per_mps_diff;
        heading_deg += yaw_rate_dps * dt_s;
        let gz_raw = (-12.0 + yaw_rate_dps * GYRO_Z_LSB_PER_CW_DPS).round() as i64;
        gz_samples += 3;
        gz_sum += gz_raw * 3;

        if now_ms % 100 == 10 {
            let avg_m = 0.5 * (pos_l_cm + pos_r_cm) / 100.0;
            let scan = synth_room_ld19_rev(avg_m, heading_deg);
            let out_l = sup.observe_lidar(now_ms, &scan);
            apply_sim_uart_cmds(
                &out_l.uart_lines,
                now_ms,
                &mut sup,
                &mut cmd_l,
                &mut cmd_r,
                &mut first_cmd_ms,
            );
        }

        let out_t = sup.observe_telemetry(make_tel(
            now_ms, vel_l, vel_r, pos_l_cm, pos_r_cm, gz_raw, gz_samples, gz_sum,
        ));
        apply_sim_uart_cmds(
            &out_t.uart_lines,
            now_ms,
            &mut sup,
            &mut cmd_l,
            &mut cmd_r,
            &mut first_cmd_ms,
        );

        if let Some(trig_cm) = estop_at_cm
            && !estop_fired
            && 0.5 * (pos_l_cm + pos_r_cm) >= trig_cm
            && !sup.is_idle()
        {
            estop_fired = true;
            let req_us = now_ms * 1000 + 120;
            let out_stop = sup.operator_stop_at_us(now_ms, req_us);
            for line in &out_stop.uart_lines {
                if line == ESP32_ZERO_CMD {
                    cmd_l = 0.0;
                    cmd_r = 0.0;
                    sup.record_uart_write_us(req_us + 320, line);
                }
            }
        }

        if !sup.is_idle() {
            let out_tick = sup.tick(now_ms);
            apply_sim_uart_cmds(
                &out_tick.uart_lines,
                now_ms,
                &mut sup,
                &mut cmd_l,
                &mut cmd_r,
                &mut first_cmd_ms,
            );
        }
    }

    let mut trace = sup
        .last_trace()
        .cloned()
        .ok_or_else(|| "sim supervisor produced no trace".to_owned())?;
    if let Some(obj) = trace.as_object_mut() {
        obj.insert("surface".to_owned(), Value::String(plant.name.to_owned()));
        obj.insert("case".to_owned(), Value::String(case.as_str().to_owned()));
    }
    let text = serde_json::to_string(&trace).map_err(|e| e.to_string())?;
    let label = format!(
        "{}-{}-{:.0}cm-{:.2}mps",
        case.as_str(),
        plant.name,
        distance_m * 100.0,
        speed_mps
    );
    analyze_trace_json(label, &text, Some(case), Some(plant.name), None)
}

pub fn run_sim_suite(
    case_filter: Option<CaseKind>,
    surface_filter: Option<&str>,
) -> Result<Vec<LongitudinalTrial>, String> {
    let mut plants = Vec::new();
    match surface_filter {
        None | Some("all") => {
            plants.push(SIM_CARPET_PLANT);
            plants.push(SIM_HARD_FLOOR_PLANT);
        }
        Some("carpet" | "sim-carpet") => plants.push(SIM_CARPET_PLANT),
        Some("hard-floor" | "sim-hard-floor") => plants.push(SIM_HARD_FLOOR_PLANT),
        Some(other) => {
            return Err(format!(
                "unknown --surface '{other}' (expected carpet, hard-floor, or all)"
            ));
        }
    }

    let mut trials = Vec::new();
    for plant in plants {
        if matches!(case_filter, None | Some(CaseKind::GentleStart)) {
            for &(dist, spd) in &[(0.10, 0.08), (0.25, 0.12), (0.25, 0.16), (0.45, 0.20)] {
                trials.push(run_single_sim_case(
                    CaseKind::GentleStart,
                    plant,
                    dist,
                    spd,
                    None,
                )?);
            }
        }
        if matches!(case_filter, None | Some(CaseKind::PrecisionStop)) {
            for &(dist, spd) in &[
                (0.10, 0.08),
                (0.10, 0.16),
                (0.25, 0.12),
                (0.25, 0.16),
                (0.45, 0.16),
                (0.45, 0.20),
            ] {
                trials.push(run_single_sim_case(
                    CaseKind::PrecisionStop,
                    plant,
                    dist,
                    spd,
                    None,
                )?);
            }
        }
        if matches!(case_filter, None | Some(CaseKind::EmergencyStop)) {
            for &spd in &[0.12, 0.16, 0.20] {
                trials.push(run_single_sim_case(
                    CaseKind::EmergencyStop,
                    plant,
                    0.55,
                    spd,
                    Some(22.0),
                )?);
            }
        }
    }
    Ok(trials)
}

fn load_trace_file(
    path: &Path,
    case_override: Option<CaseKind>,
    surface_override: Option<&str>,
    marked_cm_override: Option<f64>,
) -> Result<LongitudinalTrial, String> {
    let text = fs::read_to_string(path)
        .map_err(|e| format!("cannot read trace {}: {e}", path.display()))?;
    let label = path
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("trace")
        .to_owned();
    analyze_trace_json(
        label,
        &text,
        case_override,
        surface_override,
        marked_cm_override,
    )
}

pub fn run(args: &[String]) -> Result<(), String> {
    let mut sim_mode = false;
    let mut sim_case: Option<CaseKind> = None;
    let mut case_override: Option<CaseKind> = None;
    let mut surface_override: Option<String> = None;
    let mut marked_cm: Option<f64> = None;
    let mut show_catalog = false;
    let mut json_out = false;
    let mut trace_paths: Vec<PathBuf> = Vec::new();

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--sim" => {
                sim_mode = true;
                if let Some(next) = args.get(i + 1)
                    && !next.starts_with("--")
                {
                    i += 1;
                    if next != "all" {
                        sim_case = Some(CaseKind::parse(next)?);
                    }
                }
            }
            "--trace" => {
                i += 1;
                let p = args.get(i).ok_or("--trace requires FILE.json")?;
                trace_paths.push(PathBuf::from(p));
            }
            "--case" => {
                i += 1;
                let s = args
                    .get(i)
                    .ok_or("--case requires gentle-start|precision-stop|emergency-stop|auto")?;
                if s != "auto" {
                    case_override = Some(CaseKind::parse(s)?);
                }
            }
            "--surface" => {
                i += 1;
                surface_override = Some(
                    args.get(i)
                        .ok_or("--surface requires carpet|hard-floor|all")?
                        .clone(),
                );
            }
            "--marked-cm" => {
                i += 1;
                let raw = args.get(i).ok_or("--marked-cm requires a number")?;
                let val: f64 = raw
                    .parse()
                    .map_err(|_| format!("invalid --marked-cm '{raw}'"))?;
                if !val.is_finite() || val < 0.0 {
                    return Err("--marked-cm must be a non-negative finite number".to_owned());
                }
                marked_cm = Some(val);
            }
            "--catalog" => show_catalog = true,
            "--json" => json_out = true,
            "-h" | "--help" => {
                println!(
                    "Usage:\n  mouse gym longitudinal --sim [gentle-start|precision-stop|emergency-stop|all] [--surface carpet|hard-floor|all] [--catalog] [--json]\n  mouse gym longitudinal --trace FILE.json [...] [--case auto|gentle-start|precision-stop|emergency-stop] [--surface carpet|hard-floor] [--marked-cm N] [--catalog] [--json]\n\nSupported forward speed range: {:.2}..={:.2} m/s.",
                    MIN_FORWARD_SPEED_MPS, MAX_FORWARD_SPEED_MPS
                );
                return Ok(());
            }
            flag if flag.starts_with("--") => {
                return Err(format!("unknown gym longitudinal option: {flag}"));
            }
            path => trace_paths.push(PathBuf::from(path)),
        }
        i += 1;
    }

    if !sim_mode && trace_paths.is_empty() {
        sim_mode = true;
    }

    let mut trials = Vec::new();
    if sim_mode {
        trials.extend(run_sim_suite(
            sim_case.or(case_override),
            surface_override.as_deref(),
        )?);
    }
    for path in &trace_paths {
        trials.push(load_trace_file(
            path,
            case_override,
            surface_override.as_deref(),
            marked_cm,
        )?);
    }

    let catalog = if show_catalog {
        build_catalog(&trials, !sim_mode)
    } else {
        Vec::new()
    };

    if json_out {
        let report = LongitudinalReport { trials, catalog };
        let text = serde_json::to_string_pretty(&report)
            .map_err(|e| format!("failed to serialize longitudinal report: {e}"))?;
        println!("{text}");
        return Ok(());
    }

    println!("Longitudinal Control Benchmark (#11)");
    println!(
        "{:<34} {:<14} {:<10} {:>6} {:>6} {:>7} {:>7} {:>6} {:>7} {:>8} {:>6}",
        "Trial",
        "Case",
        "Surface",
        "ReqV",
        "EntV",
        "Start",
        "Err/Stp",
        "Coast",
        "LiDAR",
        "Req->Cmd",
        "Status"
    );
    for t in &trials {
        let req_v = t
            .requested_speed_mps
            .map_or_else(|| "-".into(), |v| format!("{v:.2}"));
        let ent_v = t
            .measured_entry_speed_mps
            .map_or_else(|| "-".into(), |v| format!("{v:.2}"));
        let start = t
            .gentle_start
            .time_to_sustained_motion_ms
            .map_or_else(|| "-".into(), |ms| format!("{ms:.0}ms"));
        let err_or_stp = match t.case {
            CaseKind::EmergencyStop => t
                .emergency_stop
                .additional_travel_after_request_cm
                .map_or_else(
                    || format!("{:.2}cm", t.emergency_stop.additional_travel_after_cmd_cm),
                    |c| format!("{c:.2}cm"),
                ),
            _ => t
                .precision_stop
                .signed_endpoint_error_cm
                .map_or_else(|| "-".into(), |e| format!("{e:+.2}cm")),
        };
        let coast = format!("{:.2}cm", t.precision_stop.coast_after_zero_cm);
        let lidar = t
            .precision_stop
            .lidar_travel_cm
            .map_or_else(|| "-".into(), |c| format!("{c:.1}cm"));
        let req_cmd = match t.case {
            CaseKind::EmergencyStop => t
                .emergency_stop
                .request_to_cmd_ms
                .map_or_else(|| "-".into(), |ms| format!("{ms:.2}ms")),
            _ => format!("{:+.1}°", t.gentle_start.initial_heading_change_deg),
        };
        let status = if t.aborted {
            "ABORT"
        } else if t.case == CaseKind::EmergencyStop && t.emergency_stop.smoothing_delayed_estop {
            "DELAY!"
        } else {
            "OK"
        };
        println!(
            "{:<34} {:<14} {:<10} {:>6} {:>6} {:>7} {:>7} {:>6} {:>7} {:>8} {:>6}",
            t.label,
            t.case.as_str(),
            t.surface,
            req_v,
            ent_v,
            start,
            err_or_stp,
            coast,
            lidar,
            req_cmd,
            status
        );
    }

    if !catalog.is_empty() {
        println!("\nCatalog Summary:");
        println!(
            "{:<14} {:<11} {:>5} {:>5} {:<11} {:>4} {:>5} {:>18}",
            "Case", "Surface", "Dist", "Speed", "Status", "N", "Abort", "Spread (min/med/max)"
        );
        for c in &catalog {
            let dist = c
                .distance_cm
                .map_or_else(|| "-".into(), |d| format!("{d}cm"));
            let sp = match c.case.as_str() {
                "gentle-start" => c
                    .sustained_motion_ms
                    .as_ref()
                    .map(|s| format!("{:.0}/{:.0}/{:.0}ms", s.min, s.median, s.max)),
                "emergency-stop" => c
                    .estop_travel_cm
                    .as_ref()
                    .map(|s| format!("{:.2}/{:.2}/{:.2}cm", s.min, s.median, s.max)),
                _ => c
                    .signed_error_cm
                    .as_ref()
                    .map(|s| format!("{:+.2}/{:+.2}/{:+.2}cm", s.min, s.median, s.max)),
            }
            .unwrap_or_else(|| "-".into());
            println!(
                "{:<14} {:<11} {:>5} {:>5.2} {:<11} {:>4} {:>5} {:>18}",
                c.case, c.surface, dist, c.speed_mps, c.status, c.samples, c.aborted, sp
            );
        }
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sim_suite_passes_all_three_longitudinal_cases_without_estop_delay() {
        let trials = run_sim_suite(None, None).expect("sim suite runs cleanly");
        assert_eq!(trials.len(), 26); // (4 start + 6 stop + 3 estop) * 2 surfaces

        for t in &trials {
            assert!(
                !t.aborted,
                "trial {} aborted with stop_reason={} settled={}",
                t.label, t.original_stop_reason, t.settled_at_rest
            );
            assert!(t.settled_at_rest, "trial {} did not settle", t.label);
            assert!(
                t.precision_stop.lidar_travel_cm.is_some(),
                "trial {} missing independent LiDAR scan-match travel",
                t.label
            );
            if t.case == CaseKind::EmergencyStop {
                assert_eq!(t.original_stop_reason, "operator_stop");
                assert!(
                    !t.emergency_stop.smoothing_delayed_estop,
                    "smoothing delayed emergency stop on {}",
                    t.label
                );
                assert_eq!(t.emergency_stop.nonzero_cmds_after_request, 0);
                assert_eq!(t.emergency_stop.triggered_before_normal_decel, Some(true));
                let req = t.emergency_stop.stop_request_ms.unwrap();
                let cmd = t.emergency_stop.stop_cmd_ms.unwrap();
                let uart = t.emergency_stop.stop_uart_tx_ms.unwrap();
                let rest = t.emergency_stop.physical_rest_ms.unwrap();
                assert!(req <= cmd && cmd <= uart && uart <= rest);
            }
        }
    }

    #[test]
    fn catalog_marks_untested_surface_and_unsupported_speeds() {
        let trials = run_sim_suite(Some(CaseKind::PrecisionStop), Some("carpet"))
            .expect("sim carpet precision stops");
        let cat = build_catalog(&trials, true);
        assert!(cat.iter().any(|c| c.status == "measured"));
        assert!(
            cat.iter()
                .any(|c| c.surface == "hard-floor" && c.status == "unknown")
        );
        assert!(
            cat.iter()
                .any(|c| (c.speed_mps - 0.04).abs() < 1e-6 && c.status == "unsupported")
        );
        assert!(
            cat.iter()
                .any(|c| (c.speed_mps - 0.25).abs() < 1e-6 && c.status == "unsupported")
        );
    }
}
