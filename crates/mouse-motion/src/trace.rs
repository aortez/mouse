//! Timestamped step-trace parser and drivetrain metrics analyzer ("Motion Lab").
//!
//! Parses JSON recordings emitted by `scripts/step_guard.py` (including both during-drive
//! `rx` events and post-stop `post_rx` coast/settle events) into synchronized velocity,
//! odometer, gyro, and LiDAR time series plus quantitative breakaway, coast, and rest metrics.

use std::fs;
use std::path::Path;

use serde::Serialize;
use serde_json::Value;

use crate::step::GYRO_Z_LSB_PER_CW_DPS;

/// One `T=1` wheel speed command transmitted to the ESP32.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct CommandSample {
    /// Milliseconds relative to the first non-zero drive command (`0.0` at drive start).
    pub t_ms: f64,
    pub left_mps: f64,
    pub right_mps: f64,
}

/// One `T=1001` ESP32 telemetry report (from preflight, driving, or post-stop settling).
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct TelemetrySample {
    /// Milliseconds relative to the first non-zero drive command (negative during preflight).
    pub t_ms: f64,
    /// True if captured during the post-stop settling window (`post_rx`).
    pub post_stop: bool,
    pub left_mps: f64,
    pub right_mps: f64,
    pub odl_cm: f64,
    pub odr_cm: f64,
    pub delta_odl_cm: f64,
    pub delta_odr_cm: f64,
    pub gz_raw: i64,
    /// Calibrated clockwise yaw rate in `°/s` after removing stationary preflight bias.
    pub yaw_rate_dps: f64,
    /// Trapezoidally integrated clockwise yaw change (`°`) starting from `t_ms = 0`.
    pub integrated_yaw_deg: f64,
    pub v_volts: f64,
}

/// One LiDAR clearance summary event during the step.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct LidarSample {
    pub t_ms: f64,
    pub forward_clearance_m: Option<f64>,
    pub reflex_veto: bool,
}

/// Quantitative drivetrain response metrics derived from one recorded step trace.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct TraceMetrics {
    pub move_spec: String,
    pub stop_reason: String,
    pub enabled: bool,
    pub drive_writes: usize,
    /// Time of the first explicit zero-stop write relative to first drive (`ms`).
    pub zero_stop_ms: Option<f64>,
    /// Elapsed `ms` from first drive write until left/right wheel speed first becomes non-zero.
    pub breakaway_speed_l_ms: Option<f64>,
    pub breakaway_speed_r_ms: Option<f64>,
    /// Elapsed `ms` from first drive write until left/right odometer first moves `>= 1 cm`.
    pub breakaway_odo_l_ms: Option<f64>,
    pub breakaway_odo_r_ms: Option<f64>,
    /// Absolute difference between left and right odometer breakaway times (`ms`).
    pub breakaway_asymmetry_ms: Option<f64>,
    pub final_delta_odl_cm: f64,
    pub final_delta_odr_cm: f64,
    /// Mean signed travel (`forward`) or mean differential arc (`pivot`) in `cm`.
    pub avg_arc_cm: f64,
    /// Mean wheel arc (`cm`) accumulated after the first explicit zero-stop write.
    pub coast_after_zero_cm: f64,
    /// Elapsed `ms` after `zero_stop_ms` until the sustained 5-sample quiet rest window begins.
    pub settle_to_rest_ms: Option<f64>,
    /// True iff the final 5 telemetry reports all show `L == 0, R == 0` and unchanged `(odl, odr)`.
    pub settled_at_rest: bool,
    pub gyro_bias_lsb: f64,
    pub peak_abs_yaw_deg: f64,
    pub final_gyro_yaw_deg: f64,
    /// Additional gyro yaw (`°`) accumulated after `zero_stop_ms` (spin-down coast).
    pub coast_gyro_yaw_deg: f64,
    pub cmd_rate_hz: Option<f64>,
    pub telemetry_rate_hz: Option<f64>,
    pub max_telemetry_gap_ms: f64,
    pub start_v_volts: Option<f64>,
    pub min_v_volts: Option<f64>,
}

/// One motion-effectiveness event embedded in a `moused` step trace, aligned to `t_ms`.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct TraceEffectivenessEvent {
    pub kind: String,
    pub severity: String,
    pub action: String,
    pub affected_side: Option<String>,
    /// Onset of qualifying window relative to first drive (`ms`).
    pub onset_t_ms: f64,
    /// Confirmation timestamp relative to first drive (`ms`).
    pub confirmed_t_ms: f64,
    /// Last matching sample timestamp relative to first drive (`ms`).
    pub last_seen_t_ms: f64,
    pub duration_ms: u64,
    pub detection_delay_ms: u64,
    pub estimated_displacement_cm: Option<f64>,
    pub displacement_source: Option<String>,
    pub detail: String,
    pub possible_causes: Vec<String>,
}

/// Parsed, synchronized motion trace from a `step_guard.py` recording.
#[derive(Debug, Clone, Serialize)]
pub struct StepTrace {
    /// Mount identifier for raw scan pairs. Old files predate the scanner relocation.
    pub sensor_rig: String,
    pub label: String,
    pub commands: Vec<CommandSample>,
    pub telemetry: Vec<TelemetrySample>,
    pub lidar: Vec<LidarSample>,
    pub pre_scan_hex: Option<String>,
    pub post_scan_hex: Option<String>,
    pub veto_detail: Option<String>,
    pub effectiveness_policy: Option<String>,
    pub effectiveness_events: Vec<TraceEffectivenessEvent>,
    pub metrics: TraceMetrics,
}

struct RawRx {
    us: u64,
    post_stop: bool,
    left_mps: f64,
    right_mps: f64,
    odl_cm: f64,
    odr_cm: f64,
    gz_raw: i64,
    esp32_ms: Option<u64>,
    gyro_samples: Option<u64>,
    gz_sum: Option<i64>,
    v_volts: f64,
}

struct RawTx {
    us: u64,
    left_mps: f64,
    right_mps: f64,
}

impl StepTrace {
    pub fn load_file(path: &Path) -> Result<Self, String> {
        let text = fs::read_to_string(path)
            .map_err(|e| format!("cannot read trace {}: {e}", path.display()))?;
        let label = path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("trace")
            .to_owned();
        Self::parse_json(label, &text)
    }

    pub fn parse_json(label: impl Into<String>, text: &str) -> Result<Self, String> {
        let root: Value =
            serde_json::from_str(text).map_err(|e| format!("invalid trace JSON: {e}"))?;
        let move_spec = root
            .get("move")
            .and_then(Value::as_str)
            .ok_or_else(|| "missing top-level `move` field".to_owned())?
            .to_owned();
        let stop_reason = root
            .get("stop_reason")
            .and_then(Value::as_str)
            .ok_or_else(|| "missing top-level `stop_reason` field".to_owned())?
            .to_owned();
        let enabled = root
            .get("enabled")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let sensor_rig = match root.get("sensor_rig") {
            None => "original",
            Some(v) => v.as_str().ok_or("invalid sensor_rig")?,
        }
        .to_owned();
        let pre_scan_hex = root
            .get("pre_scan_hex")
            .and_then(Value::as_str)
            .map(ToOwned::to_owned);
        let post_scan_hex = root
            .get("post_scan_hex")
            .and_then(Value::as_str)
            .map(ToOwned::to_owned);
        let veto_detail = root
            .get("veto_detail")
            .and_then(Value::as_str)
            .map(ToOwned::to_owned);
        let effectiveness_policy = root
            .get("effectiveness_policy")
            .and_then(Value::as_str)
            .map(ToOwned::to_owned);

        let events = root
            .get("events")
            .and_then(Value::as_array)
            .ok_or_else(|| "missing `events` array".to_owned())?;

        let mut raw_tx = Vec::new();
        let mut raw_rx = Vec::new();
        let mut raw_lidar = Vec::new();

        for ev in events {
            let Some(us) = ev.get("us").and_then(Value::as_u64) else {
                continue;
            };
            let Some(kind) = ev.get("kind").and_then(Value::as_str) else {
                continue;
            };
            match kind {
                "tx" => {
                    if let Some(raw_str) = ev.get("raw").and_then(Value::as_str)
                        && let Ok(v) = serde_json::from_str::<Value>(raw_str.trim())
                        && v.get("T").and_then(Value::as_i64) == Some(1)
                        && let (Some(l), Some(r)) = (
                            v.get("L").and_then(Value::as_f64),
                            v.get("R").and_then(Value::as_f64),
                        )
                    {
                        raw_tx.push(RawTx {
                            us,
                            left_mps: l,
                            right_mps: r,
                        });
                    }
                }
                "rx" | "post_rx" => {
                    if let Some(raw_str) = ev.get("raw").and_then(Value::as_str)
                        && let Ok(v) = serde_json::from_str::<Value>(raw_str.trim())
                        && v.get("T").and_then(Value::as_i64) == Some(1001)
                        && let (Some(l), Some(r), Some(odl), Some(odr), Some(gz), Some(raw_v)) = (
                            v.get("L").and_then(Value::as_f64),
                            v.get("R").and_then(Value::as_f64),
                            v.get("odl").and_then(Value::as_f64),
                            v.get("odr").and_then(Value::as_f64),
                            v.get("gz").and_then(Value::as_i64),
                            v.get("v").and_then(Value::as_f64),
                        )
                    {
                        // Prefer 0.12 mm/tick raw encoder counts (`el`/`er`) when present.
                        const CM_PER_TICK: f64 = std::f64::consts::PI * 8.0 / 2100.0;
                        let (odl_cm, odr_cm) = match (
                            v.get("el").and_then(Value::as_i64),
                            v.get("er").and_then(Value::as_i64),
                        ) {
                            (Some(el), Some(er)) => {
                                (el as f64 * CM_PER_TICK, er as f64 * CM_PER_TICK)
                            }
                            _ => (odl, odr),
                        };
                        raw_rx.push(RawRx {
                            us,
                            post_stop: kind == "post_rx",
                            left_mps: l,
                            right_mps: r,
                            odl_cm,
                            odr_cm,
                            gz_raw: gz,
                            esp32_ms: v.get("ms").and_then(Value::as_u64),
                            gyro_samples: v.get("gn").and_then(Value::as_u64),
                            gz_sum: v.get("gzs").and_then(Value::as_i64),
                            v_volts: if raw_v > 40.0 { raw_v / 100.0 } else { raw_v },
                        });
                    }
                }
                "lidar" => {
                    if let Some(obj) = ev.get("raw").and_then(Value::as_object) {
                        let clearance = obj.get("forward_clearance_m").and_then(Value::as_f64);
                        let veto = obj
                            .get("reflex_veto")
                            .and_then(Value::as_bool)
                            .unwrap_or(false);
                        raw_lidar.push((us, clearance, veto));
                    }
                }
                _ => {}
            }
        }

        raw_tx.sort_by_key(|t| t.us);
        raw_rx.sort_by_key(|r| r.us);
        raw_lidar.sort_by_key(|l| l.0);

        let first_drive_us = raw_tx
            .iter()
            .find(|t| t.left_mps.abs() > 1e-6 || t.right_mps.abs() > 1e-6)
            .map(|t| t.us)
            .or_else(|| raw_rx.first().map(|r| r.us))
            .unwrap_or(0);

        let rel_ms = |us: u64| (us as f64 - first_drive_us as f64) / 1000.0;

        let commands: Vec<CommandSample> = raw_tx
            .iter()
            .map(|t| CommandSample {
                t_ms: rel_ms(t.us),
                left_mps: t.left_mps,
                right_mps: t.right_mps,
            })
            .collect();

        let drive_writes = commands
            .iter()
            .filter(|c| c.left_mps.abs() > 1e-6 || c.right_mps.abs() > 1e-6)
            .count();

        let zero_stop_ms = commands
            .iter()
            .find(|c| c.t_ms > 0.0 && c.left_mps.abs() <= 1e-6 && c.right_mps.abs() <= 1e-6)
            .map(|c| c.t_ms);

        // Compute stationary preflight gyro Z bias from samples before first drive write.
        let preflight_gz: Vec<f64> = raw_rx
            .iter()
            .filter(|r| r.us <= first_drive_us)
            .map(|r| r.gz_raw as f64)
            .collect();
        let gyro_bias_lsb = if !preflight_gz.is_empty() {
            preflight_gz.iter().sum::<f64>() / preflight_gz.len() as f64
        } else if !raw_rx.is_empty() {
            raw_rx.iter().take(5).map(|r| r.gz_raw as f64).sum::<f64>() / raw_rx.len().min(5) as f64
        } else {
            0.0
        };

        let base_odo = raw_rx
            .iter()
            .rev()
            .find(|r| r.us <= first_drive_us)
            .or_else(|| raw_rx.first())
            .map(|r| (r.odl_cm, r.odr_cm))
            .unwrap_or((0.0, 0.0));

        struct PrevGyro {
            t_ms: f64,
            rate_dps: f64,
            esp32_ms: Option<u64>,
            gyro_samples: Option<u64>,
            gz_sum: Option<i64>,
        }
        let mut telemetry = Vec::with_capacity(raw_rx.len());
        let mut integrated_yaw_deg = 0.0;
        let mut prev_active: Option<PrevGyro> = None;
        for r in &raw_rx {
            let t_ms = rel_ms(r.us);
            let mut yaw_rate_dps = (r.gz_raw as f64 - gyro_bias_lsb) / GYRO_Z_LSB_PER_CW_DPS;
            if t_ms >= 0.0 {
                if let Some(prev) = &prev_active {
                    let dt_s = match (prev.esp32_ms, r.esp32_ms) {
                        (Some(e0), Some(e1)) if e1 > e0 => (e1 - e0) as f64 / 1000.0,
                        _ => (t_ms - prev.t_ms) / 1000.0,
                    };
                    if dt_s > 0.0 && dt_s < 0.35 {
                        // Prefer ESP32 v4 exact boxcar mean across all ~55 Hz DMP samples.
                        if let (Some(g0), Some(g1), Some(s0), Some(s1)) =
                            (prev.gyro_samples, r.gyro_samples, prev.gz_sum, r.gz_sum)
                            && g1 > g0
                        {
                            let mean_gz = (s1.wrapping_sub(s0)) as f64 / (g1 - g0) as f64;
                            yaw_rate_dps = (mean_gz - gyro_bias_lsb) / GYRO_Z_LSB_PER_CW_DPS;
                            integrated_yaw_deg += yaw_rate_dps * dt_s;
                        } else {
                            integrated_yaw_deg += 0.5 * (prev.rate_dps + yaw_rate_dps) * dt_s;
                        }
                    }
                }
                prev_active = Some(PrevGyro {
                    t_ms,
                    rate_dps: yaw_rate_dps,
                    esp32_ms: r.esp32_ms,
                    gyro_samples: r.gyro_samples,
                    gz_sum: r.gz_sum,
                });
            }
            telemetry.push(TelemetrySample {
                t_ms,
                post_stop: r.post_stop,
                left_mps: r.left_mps,
                right_mps: r.right_mps,
                odl_cm: r.odl_cm,
                odr_cm: r.odr_cm,
                delta_odl_cm: r.odl_cm - base_odo.0,
                delta_odr_cm: r.odr_cm - base_odo.1,
                gz_raw: r.gz_raw,
                yaw_rate_dps,
                integrated_yaw_deg,
                v_volts: r.v_volts,
            });
        }

        let lidar: Vec<LidarSample> = raw_lidar
            .into_iter()
            .map(|(us, forward_clearance_m, reflex_veto)| LidarSample {
                t_ms: rel_ms(us),
                forward_clearance_m,
                reflex_veto,
            })
            .collect();

        let breakaway_speed_l_ms = telemetry
            .iter()
            .find(|s| s.t_ms >= 0.0 && s.left_mps.abs() > 1e-4)
            .map(|s| s.t_ms);
        let breakaway_speed_r_ms = telemetry
            .iter()
            .find(|s| s.t_ms >= 0.0 && s.right_mps.abs() > 1e-4)
            .map(|s| s.t_ms);
        let breakaway_odo_l_ms = telemetry
            .iter()
            .find(|s| s.t_ms >= 0.0 && s.delta_odl_cm.abs() >= 0.5)
            .map(|s| s.t_ms);
        let breakaway_odo_r_ms = telemetry
            .iter()
            .find(|s| s.t_ms >= 0.0 && s.delta_odr_cm.abs() >= 0.5)
            .map(|s| s.t_ms);
        let breakaway_asymmetry_ms = match (breakaway_odo_l_ms, breakaway_odo_r_ms) {
            (Some(l), Some(r)) => Some((l - r).abs()),
            _ => None,
        };

        let (final_delta_odl_cm, final_delta_odr_cm, final_gyro_yaw_deg) = telemetry
            .last()
            .map(|s| (s.delta_odl_cm, s.delta_odr_cm, s.integrated_yaw_deg))
            .unwrap_or((0.0, 0.0, 0.0));

        let avg_arc_cm = if move_spec.starts_with("pivot:") {
            0.5 * (final_delta_odl_cm.abs() + final_delta_odr_cm.abs())
        } else {
            0.5 * (final_delta_odl_cm + final_delta_odr_cm)
        };

        let peak_abs_yaw_deg = telemetry
            .iter()
            .map(|s| s.integrated_yaw_deg.abs())
            .fold(0.0_f64, f64::max);

        let (coast_after_zero_cm, coast_gyro_yaw_deg) = if let Some(z_ms) = zero_stop_ms {
            if let Some(at_zero) = telemetry.iter().rev().find(|s| s.t_ms <= z_ms + 5.0) {
                let coast_l = (final_delta_odl_cm - at_zero.delta_odl_cm).abs();
                let coast_r = (final_delta_odr_cm - at_zero.delta_odr_cm).abs();
                (
                    0.5 * (coast_l + coast_r),
                    final_gyro_yaw_deg - at_zero.integrated_yaw_deg,
                )
            } else {
                (0.0, 0.0)
            }
        } else {
            (0.0, 0.0)
        };

        // Independently verify whether the final 5 telemetry samples are strictly quiet at rest.
        let settled_at_rest = is_tail_quiet(&telemetry, 5);
        let settle_to_rest_ms = zero_stop_ms.and_then(|z_ms| {
            if !settled_at_rest {
                return None;
            }
            let final_odo = telemetry.last().map(|s| (s.odl_cm, s.odr_cm))?;
            // Walk backward from the end to find where the final unbroken quiet run started.
            let mut first_quiet_idx = telemetry.len();
            for (idx, s) in telemetry.iter().enumerate().rev() {
                if s.t_ms < z_ms {
                    break;
                }
                if s.left_mps == 0.0 && s.right_mps == 0.0 && (s.odl_cm, s.odr_cm) == final_odo {
                    first_quiet_idx = idx;
                } else {
                    break;
                }
            }
            telemetry
                .get(first_quiet_idx)
                .map(|s| (s.t_ms - z_ms).max(0.0))
        });

        // Compute command rate during active drive and telemetry rate / max gap across active rx.
        let active_cmds: Vec<f64> = commands
            .iter()
            .filter(|c| c.left_mps.abs() > 1e-6 || c.right_mps.abs() > 1e-6)
            .map(|c| c.t_ms)
            .collect();
        let cmd_rate_hz = if active_cmds.len() >= 2 {
            let span_s = (active_cmds.last().unwrap() - active_cmds.first().unwrap()) / 1000.0;
            (span_s > 0.01).then(|| (active_cmds.len() - 1) as f64 / span_s)
        } else {
            None
        };

        // Measure telemetry cadence & worst gap during the active preflight+drive window
        // (up to zero-stop) so the post-stop sleep before `post_rx` isn't miscounted as a gap.
        let active_end_ms = zero_stop_ms.unwrap_or(f64::INFINITY);
        let drive_rx: Vec<&TelemetrySample> = telemetry
            .iter()
            .filter(|s| !s.post_stop && s.t_ms <= active_end_ms + 5.0)
            .collect();
        let mut max_telemetry_gap_ms = 0.0_f64;
        for pair in drive_rx.windows(2) {
            let gap = pair[1].t_ms - pair[0].t_ms;
            if gap > max_telemetry_gap_ms {
                max_telemetry_gap_ms = gap;
            }
        }
        let telemetry_rate_hz = if drive_rx.len() >= 2 {
            let span_s = (drive_rx.last().unwrap().t_ms - drive_rx.first().unwrap().t_ms) / 1000.0;
            (span_s > 0.05).then(|| (drive_rx.len() - 1) as f64 / span_s)
        } else {
            None
        };

        let start_v_volts = telemetry.first().map(|s| s.v_volts);
        let min_v_volts = telemetry.iter().map(|s| s.v_volts).reduce(f64::min);

        let effectiveness_events: Vec<TraceEffectivenessEvent> = root
            .get("effectiveness_events")
            .and_then(Value::as_array)
            .map(|items| {
                items
                    .iter()
                    .filter_map(|item| {
                        let kind = item.get("kind")?.as_str()?.to_owned();
                        let onset_ms = item.get("onset_ms")?.as_u64()?;
                        let confirmed_ms = item
                            .get("confirmed_ms")
                            .and_then(Value::as_u64)
                            .unwrap_or(onset_ms);
                        let last_seen_ms = item
                            .get("last_seen_ms")
                            .and_then(Value::as_u64)
                            .unwrap_or(confirmed_ms);
                        Some(TraceEffectivenessEvent {
                            kind,
                            severity: item
                                .get("severity")
                                .and_then(Value::as_str)
                                .unwrap_or("info")
                                .to_owned(),
                            action: item
                                .get("action")
                                .and_then(Value::as_str)
                                .unwrap_or("observe")
                                .to_owned(),
                            affected_side: item
                                .get("affected_side")
                                .and_then(Value::as_str)
                                .map(ToOwned::to_owned),
                            onset_t_ms: rel_ms(onset_ms.saturating_mul(1_000)),
                            confirmed_t_ms: rel_ms(confirmed_ms.saturating_mul(1_000)),
                            last_seen_t_ms: rel_ms(last_seen_ms.saturating_mul(1_000)),
                            duration_ms: item
                                .get("duration_ms")
                                .and_then(Value::as_u64)
                                .unwrap_or(last_seen_ms.saturating_sub(onset_ms)),
                            detection_delay_ms: item
                                .get("detection_delay_ms")
                                .and_then(Value::as_u64)
                                .unwrap_or(confirmed_ms.saturating_sub(onset_ms)),
                            estimated_displacement_cm: item
                                .get("estimated_displacement_cm")
                                .and_then(Value::as_f64),
                            displacement_source: item
                                .get("displacement_source")
                                .and_then(Value::as_str)
                                .map(ToOwned::to_owned),
                            detail: item
                                .get("detail")
                                .and_then(Value::as_str)
                                .unwrap_or("")
                                .to_owned(),
                            possible_causes: item
                                .get("possible_causes")
                                .and_then(Value::as_array)
                                .map(|arr| {
                                    arr.iter()
                                        .filter_map(Value::as_str)
                                        .map(ToOwned::to_owned)
                                        .collect()
                                })
                                .unwrap_or_default(),
                        })
                    })
                    .collect()
            })
            .unwrap_or_default();

        Ok(Self {
            label: label.into(),
            sensor_rig,
            commands,
            telemetry,
            lidar,
            pre_scan_hex,
            post_scan_hex,
            veto_detail,
            effectiveness_policy,
            effectiveness_events,
            metrics: TraceMetrics {
                move_spec,
                stop_reason,
                enabled,
                drive_writes,
                zero_stop_ms,
                breakaway_speed_l_ms,
                breakaway_speed_r_ms,
                breakaway_odo_l_ms,
                breakaway_odo_r_ms,
                breakaway_asymmetry_ms,
                final_delta_odl_cm,
                final_delta_odr_cm,
                avg_arc_cm,
                coast_after_zero_cm,
                settle_to_rest_ms,
                settled_at_rest,
                gyro_bias_lsb,
                peak_abs_yaw_deg,
                final_gyro_yaw_deg,
                coast_gyro_yaw_deg,
                cmd_rate_hz,
                telemetry_rate_hz,
                max_telemetry_gap_ms,
                start_v_volts,
                min_v_volts,
            },
        })
    }
}

fn is_tail_quiet(samples: &[TelemetrySample], min_consecutive: usize) -> bool {
    if samples.len() < min_consecutive {
        return false;
    }
    let tail = &samples[samples.len() - min_consecutive..];
    let first_odo = (tail[0].odl_cm, tail[0].odr_cm);
    tail.iter()
        .all(|s| s.left_mps == 0.0 && s.right_mps == 0.0 && (s.odl_cm, s.odr_cm) == first_odo)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn rx_event(us: u64, kind: &str, l: f64, r: f64, odl: i64, odr: i64, gz: i64) -> Value {
        let raw = format!(
            "{{\"T\":1001,\"L\":{l},\"R\":{r},\"ax\":0,\"ay\":0,\"az\":8700,\"gx\":0,\"gy\":0,\"gz\":{gz},\"mx\":0,\"my\":0,\"mz\":0,\"odl\":{odl},\"odr\":{odr},\"v\":1130}}\r\n"
        );
        json!({"us": us, "kind": kind, "raw": raw})
    }

    fn tx_event(us: u64, l: f64, r: f64) -> Value {
        let raw = format!("{{\"T\":1,\"L\":{l:.3},\"R\":{r:.3}}}\n");
        json!({"us": us, "kind": "tx", "raw": raw})
    }

    #[test]
    fn parses_step_trace_computes_breakaway_asymmetry_coast_and_rest() {
        let base = 10_000_000u64;
        let events = vec![
            // Stationary preflight with gz bias = -10.
            rx_event(base, "rx", 0.0, 0.0, 10, 20, -10),
            rx_event(base + 50_000, "rx", 0.0, 0.0, 10, 20, -10),
            // First drive command at t=0 (base + 100_000).
            tx_event(base + 100_000, 0.16, 0.16),
            // Left breaks free at +50 ms; right stays stuck until +200 ms -> 150 ms asymmetry.
            rx_event(base + 150_000, "rx", 0.12, 0.0, 11, 20, -338),
            tx_event(base + 155_000, 0.10, 0.21),
            rx_event(base + 250_000, "rx", 0.12, 0.06, 12, 20, -174),
            rx_event(base + 300_000, "rx", 0.14, 0.14, 13, 21, -10),
            // Zero stop at +310 ms, then 1 cm coast and 5 quiet post_rx samples.
            tx_event(base + 410_000, 0.0, 0.0),
            rx_event(base + 460_000, "post_rx", 0.06, 0.06, 14, 22, -10),
            rx_event(base + 510_000, "post_rx", 0.0, 0.0, 14, 22, -10),
            rx_event(base + 560_000, "post_rx", 0.0, 0.0, 14, 22, -10),
            rx_event(base + 610_000, "post_rx", 0.0, 0.0, 14, 22, -10),
            rx_event(base + 660_000, "post_rx", 0.0, 0.0, 14, 22, -10),
            rx_event(base + 710_000, "post_rx", 0.0, 0.0, 14, 22, -10),
        ];
        let payload = json!({
            "move": "forward:0.15",
            "enabled": true,
            "stop_reason": "target_reached",
            "events": events,
        })
        .to_string();

        let trace = StepTrace::parse_json("synth-fwd", &payload).unwrap();
        assert_eq!(trace.sensor_rig, "original");
        let mut centered: Value = serde_json::from_str(&payload).unwrap();
        centered["sensor_rig"] = json!("centered");
        assert_eq!(
            StepTrace::parse_json("centered", &centered.to_string())
                .unwrap()
                .sensor_rig,
            "centered"
        );
        let m = &trace.metrics;
        assert_eq!(m.drive_writes, 2);
        assert_eq!(m.breakaway_odo_l_ms, Some(50.0));
        assert_eq!(m.breakaway_odo_r_ms, Some(200.0));
        assert_eq!(m.breakaway_asymmetry_ms, Some(150.0));
        assert!((m.coast_after_zero_cm - 1.0).abs() < 1e-6);
        assert!(m.settled_at_rest);
        assert_eq!(m.settle_to_rest_ms, Some(100.0));
        assert!(m.final_gyro_yaw_deg > 1.0);
    }

    #[test]
    fn flags_chattering_tail_as_not_settled_at_rest() {
        let base = 20_000_000u64;
        let events = vec![
            rx_event(base, "rx", 0.0, 0.0, 0, 0, -10),
            tx_event(base + 50_000, -0.15, 0.15),
            rx_event(base + 100_000, "rx", -0.15, 0.15, -1, 1, 800),
            tx_event(base + 150_000, 0.0, 0.0),
            rx_event(base + 200_000, "post_rx", 0.0, 0.0, -2, 2, -10),
            rx_event(base + 250_000, "post_rx", 0.0, 0.0, -2, 2, -10),
            rx_event(base + 300_000, "post_rx", -0.0299, 0.0, -2, 2, -10),
            rx_event(base + 350_000, "post_rx", 0.0, 0.0, -2, 2, -10),
            rx_event(base + 400_000, "post_rx", 0.0, 0.0, -2, 2, -10),
        ];
        let payload = json!({
            "move": "pivot:-45",
            "enabled": true,
            "stop_reason": "target_reached",
            "events": events,
        })
        .to_string();

        let trace = StepTrace::parse_json("chatter", &payload).unwrap();
        assert!(!trace.metrics.settled_at_rest);
        assert_eq!(trace.metrics.settle_to_rest_ms, None);
    }

    #[test]
    fn uses_v4_boxcar_gn_gzs_when_present() {
        let base = 30_000_000u64;
        let rx_v4 = |us: u64, esp_ms: u64, gz: i64, gn: u64, gzs: i64| {
            let raw = format!(
                "{{\"T\":1001,\"L\":0.0,\"R\":0.0,\"odl\":0,\"odr\":0,\"gz\":{gz},\"v\":1180,\"fw\":4,\"ms\":{esp_ms},\"gn\":{gn},\"gzs\":{gzs}}}\r\n"
            );
            json!({"us": us, "kind": "rx", "raw": raw})
        };
        let events = vec![
            rx_v4(base, 1000, 0, 100, 0),
            tx_event(base + 10_000, 0.15, -0.15),
            rx_v4(base + 10_000, 1010, 0, 100, 0),
            // 3 fresh DMP samples summing to -1475 over 50 ms even though instantaneous gz=0!
            // Exact boxcar yaw = (-1475 / 3) / -16.384 * 0.050 = +1.50 deg.
            rx_v4(base + 60_000, 1060, 0, 103, -1475),
        ];
        let payload = json!({
            "move": "pivot:45",
            "enabled": true,
            "stop_reason": "target_reached",
            "events": events,
        })
        .to_string();
        let trace = StepTrace::parse_json("v4-boxcar", &payload).unwrap();
        assert!(
            (trace.metrics.final_gyro_yaw_deg - 1.50).abs() < 0.02,
            "expected +1.50 deg from gn/gzs boxcar, got {}",
            trace.metrics.final_gyro_yaw_deg
        );
    }

    #[test]
    fn parses_effectiveness_events_aligned_to_first_drive() {
        let base_ms = 10_000u64;
        let events = vec![
            rx_event(base_ms * 1_000, "rx", 0.0, 0.0, 0, 0, 0),
            tx_event((base_ms + 100) * 1_000, 0.16, 0.16),
            rx_event((base_ms + 900) * 1_000, "rx", 0.0, 0.0, 0, 0, 0),
        ];
        let payload = json!({
            "move": "forward:0.20",
            "enabled": true,
            "stop_reason": "motion_fault",
            "veto_detail": "no_encoder_progress (both)",
            "effectiveness_policy": "protect_validated",
            "effectiveness_events": [{
                "id": 1,
                "kind": "no_encoder_progress",
                "severity": "critical",
                "action": "protective_stop",
                "affected_side": "both",
                "onset_ms": base_ms + 150,
                "confirmed_ms": base_ms + 900,
                "last_seen_ms": base_ms + 900,
                "duration_ms": 750,
                "detection_delay_ms": 750,
                "estimated_displacement_cm": 0.1,
                "displacement_source": "encoders",
                "detail": "zero encoder ticks under 0.16 m/s drive",
                "possible_causes": ["wheel_jam", "high_carpet_friction"]
            }],
            "events": events,
        })
        .to_string();

        let trace = StepTrace::parse_json("fault", &payload).unwrap();
        assert_eq!(
            trace.effectiveness_policy.as_deref(),
            Some("protect_validated")
        );
        assert_eq!(
            trace.veto_detail.as_deref(),
            Some("no_encoder_progress (both)")
        );
        assert_eq!(trace.effectiveness_events.len(), 1);
        let ev = &trace.effectiveness_events[0];
        assert_eq!(ev.kind, "no_encoder_progress");
        assert_eq!(ev.severity, "critical");
        assert_eq!(ev.action, "protective_stop");
        assert_eq!(ev.affected_side.as_deref(), Some("both"));
        assert!((ev.onset_t_ms - 50.0).abs() < 1e-6);
        assert!((ev.confirmed_t_ms - 800.0).abs() < 1e-6);
        assert_eq!(
            ev.possible_causes,
            vec!["wheel_jam", "high_carpet_friction"]
        );
    }
}
