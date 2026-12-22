//! Continuous 3S Li-ion battery and charger-event state machine for `moused`.
//!
//! Tracks voltage telemetry from ESP32 `T=1001` packets (`v_volts`), suppresses false
//! charger transitions caused by wheel-load voltage sag/rebound, detects AC charger
//! attach/detach and low/critical thresholds with hysteresis, and persists structured
//! JSONL power events.

use std::collections::VecDeque;
use std::fs::{self, OpenOptions};
use std::io::Write;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

/// 3S Li-ion low/critical warning thresholds (volts) with hysteresis & hold debounce.
const LOW_ENTER_V: f64 = 10.60;
const LOW_EXIT_V: f64 = 10.75;
const CRIT_ENTER_V: f64 = 10.10;
const CRIT_EXIT_V: f64 = 10.25;
/// Require sustained voltage across Low/Recovered boundaries to ignore brief motor-load sag.
const LOW_LEVEL_HOLD_MS: u64 = 3_000;
const CRIT_LEVEL_HOLD_MS: u64 = 1_000;

/// 1 Hz rolling `(mono_ms, ema_v)` history over the last 120 seconds (idle samples only).
const IDLE_SETTLE_MS: u64 = 3_000;
const CHARGER_JUMP_V: f64 = 0.25;
const CHARGER_HIGH_V: f64 = 12.35;
const CHARGER_RISE_V_PER_MIN: f64 = 0.045;
const DETACH_DROP_V: f64 = -0.25;
const DETACH_FALL_V_PER_MIN: f64 = -0.05;
/// Require a real sustained drop below recent peak before slope-based detach fires, so a
/// transient 0.04-0.05 V camera/CPU load ripple never flips charging -> discharging.
const DETACH_MIN_DROP_FROM_PEAK_V: f64 = 0.08;
const FAST_TRANSITION_HOLD_MS: u64 = 3_000;
const SLOPE_ATTACH_HOLD_MS: u64 = 10_000;
const SLOPE_DETACH_HOLD_MS: u64 = 15_000;
/// Suppress slope-based charger inference briefly whenever electrical bus load steps abruptly
/// (e.g., starting live camera MJPEG or a Pi CPU burst).
const LOAD_STEP_W: f64 = 0.75;
const LOAD_STEP_SETTLE_MS: u64 = 15_000;
const FULL_V: f64 = 12.50;
const FULL_FLAT_SLOPE_V_PER_MIN: f64 = 0.015;
const FULL_HOLD_MS: u64 = 120_000;
const SLOPE_MIN_SPAN_MS: u64 = 45_000;

/// Initial load-compensated 3S Li-ion (18650) battery life estimator parameters.
/// Calibrated roughly from observed idle/driving runs (`12.24 V` full float down to `10.95 V`
/// under ~5.8-6.8 W bus load); explicitly flagged `soc_calibrated = false` until fitted to a
/// complete 100%-to-cutoff discharge curve.
pub const USABLE_PACK_WH: f64 = 16.0;
const PACK_R_INT_OHM: f64 = 0.25;
const DEFAULT_LOAD_W: f64 = 6.0;
const MIN_RUNTIME_LOAD_W: f64 = 1.5;

/// Piecewise-linear 3S Li-ion open-circuit voltage (load-compensated `V_bus + I * R_int`) to SoC %.
const OCV_3S_CURVE: &[(f64, f64)] = &[
    (10.05, 0.0),   // ~3.35 V/cell cutoff knee
    (10.50, 5.0),   // ~3.50 V/cell
    (10.85, 12.0),  // ~3.62 V/cell
    (11.15, 25.0),  // ~3.72 V/cell
    (11.50, 48.0),  // ~3.83 V/cell
    (11.85, 68.0),  // ~3.95 V/cell
    (12.10, 85.0),  // ~4.03 V/cell
    (12.35, 100.0), // ~4.12 V/cell (matches 12.24 V full float at 0.45 A load)
];

/// Map a load-compensated 3S open-circuit voltage to an estimated state-of-charge percentage `[0, 100]`.
pub fn estimate_soc_from_ocv(ocv_v: f64) -> f64 {
    if !ocv_v.is_finite() {
        return 0.0;
    }
    if ocv_v <= OCV_3S_CURVE[0].0 {
        return OCV_3S_CURVE[0].1;
    }
    let last = OCV_3S_CURVE[OCV_3S_CURVE.len() - 1];
    if ocv_v >= last.0 {
        return last.1;
    }
    for win in OCV_3S_CURVE.windows(2) {
        let (v0, s0) = win[0];
        let (v1, s1) = win[1];
        if ocv_v <= v1 {
            let frac = ((ocv_v - v0) / (v1 - v0)).clamp(0.0, 1.0);
            return s0 + frac * (s1 - s0);
        }
    }
    last.1
}

const MAX_EVENTS: usize = 200;
const HISTORY_WINDOW_MS: u64 = 120_000;
const HISTORY_SAMPLE_MS: u64 = 1_000;
/// Cap `power.jsonl` at 1 MiB per file with 3 rotated backups (<= 4 MiB total).
const POWER_LOG_MAX_BYTES: u64 = 1024 * 1024;
const POWER_LOG_BACKUPS: usize = 3;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PowerState {
    #[default]
    Unknown,
    Discharging,
    Charging,
    Full,
}

impl PowerState {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Unknown => "unknown",
            Self::Discharging => "discharging",
            Self::Charging => "charging",
            Self::Full => "full",
        }
    }

    pub fn is_on_charger(self) -> bool {
        matches!(self, Self::Charging | Self::Full)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BatteryLevel {
    #[default]
    Ok,
    Low,
    Critical,
}

impl BatteryLevel {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Ok => "ok",
            Self::Low => "low",
            Self::Critical => "critical",
        }
    }

    pub fn as_metric_value(self) -> i32 {
        match self {
            Self::Ok => 0,
            Self::Low => 1,
            Self::Critical => 2,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TetherState {
    #[default]
    Unknown,
    Connected,
    Disconnected,
}

impl TetherState {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Unknown => "unknown",
            Self::Connected => "connected",
            Self::Disconnected => "disconnected",
        }
    }

    pub fn as_metric_value(self) -> i32 {
        match self {
            Self::Disconnected => 0,
            Self::Unknown => 1,
            Self::Connected => 2,
        }
    }

    pub fn is_safe_for_motion(self) -> bool {
        self == Self::Disconnected
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PowerEventKind {
    Boot,
    ChargerAttached,
    ChargerDetached,
    ChargeFull,
    BatteryLow,
    BatteryCritical,
    BatteryRecovered,
    TetherChanged,
}

impl PowerEventKind {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Boot => "boot",
            Self::ChargerAttached => "charger_attached",
            Self::ChargerDetached => "charger_detached",
            Self::ChargeFull => "charge_full",
            Self::BatteryLow => "battery_low",
            Self::BatteryCritical => "battery_critical",
            Self::BatteryRecovered => "battery_recovered",
            Self::TetherChanged => "tether_changed",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PowerEvent {
    pub unix_s: u64,
    pub mono_ms: u64,
    pub kind: PowerEventKind,
    pub v_volts: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub prev_v_volts: Option<f64>,
    pub detail: String,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PowerSnapshot {
    pub state: PowerState,
    pub level: BatteryLevel,
    pub v_volts: f64,
    pub ema_v: f64,
    pub min_v: f64,
    pub max_v: f64,
    pub dv_dt_v_per_min: f64,
    pub samples: u64,
    pub last_mono_ms: u64,
    pub last_unix_s: u64,
    /// Duration of the current charging or discharging cycle in seconds.
    #[serde(default)]
    pub cycle_duration_s: u64,
    /// Voltage at the start of the current charging/discharging cycle.
    #[serde(default)]
    pub cycle_start_v: f64,
    /// Integrated DC bus amp-hours (`Ah`) during the current cycle (when INA219 is present).
    #[serde(default)]
    pub cycle_ah: f64,
    /// Integrated DC bus watt-hours (`Wh`) of electrical load during the current cycle.
    #[serde(default)]
    pub cycle_wh: f64,
    /// Separate physical charging-cord tether state (`connected`, `disconnected`, `unknown`).
    /// Wheel motion requires explicit `disconnected` confirmation because INA219 measures load
    /// rather than charger input current and cannot detect an unpowered cable.
    #[serde(default)]
    pub tether_state: TetherState,
    /// Provenance of `tether_state` (e.g. `boot_unknown`, `inferred_charging`, `operator`).
    #[serde(default)]
    pub tether_source: String,
    /// Estimated state-of-charge percentage `[0, 100]` from load-compensated 3S OCV curve.
    #[serde(default)]
    pub soc_pct: f64,
    /// Estimated remaining usable energy (`Wh`) above cutoff.
    #[serde(default)]
    pub remaining_wh: f64,
    /// Estimated remaining runtime in minutes at smoothed bus load (`None` while charging/full).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub remaining_minutes: Option<f64>,
    /// Smoothed INA219 electrical load in watts used for runtime estimation.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ema_load_w: Option<f64>,
    /// False while using the initial uncalibrated 3S 18650 curve; flips true after full-pack calibration.
    #[serde(default)]
    pub soc_calibrated: bool,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum PendingStateKind {
    AttachFast,
    AttachSlope,
    DetachFast,
    DetachSlope,
    DischargeFromUnknown,
}

pub struct PowerTracker {
    snapshot: PowerSnapshot,
    /// Smoothed voltage updated strictly during settled idle periods (immune to motor load sag).
    idle_ema_v: f64,
    /// Peak settled idle voltage observed during the current cycle (used to reject tiny ripples).
    cycle_peak_v: f64,
    /// Slow rolling baseline of INA219 electrical bus load (watts) to spot step load changes.
    load_baseline_w: Option<f64>,
    /// Smoothed INA219 bus load (watts) for steady runtime estimation (~30 s time constant).
    ema_load_w: Option<f64>,
    /// Smoothed INA219 bus current (amps) for IR-drop OCV compensation.
    ema_current_a: Option<f64>,
    /// Monotonic timestamp until which slope-based charger inference is paused after a load step.
    load_transient_until_ms: u64,
    /// Sustained transition debounce `(kind, first_seen_mono_ms)`.
    pending_transition: Option<(PendingStateKind, u64)>,
    /// 1 Hz rolling `(mono_ms, idle_ema_v)` history over the last 120 seconds (idle samples only).
    idle_history: VecDeque<(u64, f64)>,
    last_history_ms: Option<u64>,
    idle_since_ms: Option<u64>,
    full_since_ms: Option<u64>,
    pending_level: Option<(BatteryLevel, u64)>,
    cycle_started_ms: u64,
    prev_sample_ms: Option<u64>,
    events: VecDeque<PowerEvent>,
    event_counts: [u64; 8],
    log_path: Option<PathBuf>,
}

impl Default for PowerTracker {
    fn default() -> Self {
        Self::new(None)
    }
}

impl PowerTracker {
    pub fn new(log_path: Option<PathBuf>) -> Self {
        Self {
            snapshot: PowerSnapshot {
                tether_state: TetherState::Unknown,
                tether_source: "boot_unknown".to_owned(),
                ..PowerSnapshot::default()
            },
            idle_ema_v: 0.0,
            cycle_peak_v: 0.0,
            load_baseline_w: None,
            ema_load_w: None,
            ema_current_a: None,
            load_transient_until_ms: 0,
            pending_transition: None,
            idle_history: VecDeque::with_capacity(128),
            last_history_ms: None,
            idle_since_ms: None,
            full_since_ms: None,
            pending_level: None,
            cycle_started_ms: 0,
            prev_sample_ms: None,
            events: VecDeque::with_capacity(MAX_EVENTS),
            event_counts: [0; 8],
            log_path,
        }
    }

    pub fn snapshot(&self) -> PowerSnapshot {
        self.snapshot.clone()
    }

    pub fn events(&self) -> Vec<PowerEvent> {
        self.events.iter().cloned().collect()
    }

    pub fn event_counts(&self) -> [(PowerEventKind, u64); 8] {
        [
            (PowerEventKind::Boot, self.event_counts[0]),
            (PowerEventKind::ChargerAttached, self.event_counts[1]),
            (PowerEventKind::ChargerDetached, self.event_counts[2]),
            (PowerEventKind::ChargeFull, self.event_counts[3]),
            (PowerEventKind::BatteryLow, self.event_counts[4]),
            (PowerEventKind::BatteryCritical, self.event_counts[5]),
            (PowerEventKind::BatteryRecovered, self.event_counts[6]),
            (PowerEventKind::TetherChanged, self.event_counts[7]),
        ]
    }

    pub fn latest_event(&self) -> Option<&PowerEvent> {
        self.events.back()
    }

    /// Explicitly update physical tether status (e.g., operator confirmation via `POST /tether`
    /// or a future barrel-jack detection switch).
    pub fn set_tether_state(
        &mut self,
        state: TetherState,
        source: &str,
        mono_ms: u64,
        unix_s: u64,
    ) -> Option<PowerEvent> {
        let prev = self.snapshot.tether_state;
        let prev_src = self.snapshot.tether_source.clone();
        self.snapshot.tether_state = state;
        self.snapshot.tether_source = source.to_owned();
        if prev == state && prev_src == source {
            return None;
        }
        let mut emitted = Vec::new();
        self.push_event(
            &mut emitted,
            PowerEvent {
                unix_s,
                mono_ms,
                kind: PowerEventKind::TetherChanged,
                v_volts: self.snapshot.v_volts,
                prev_v_volts: None,
                detail: format!("{} -> {} (source={source})", prev.as_str(), state.as_str()),
            },
        );
        emitted.into_iter().next()
    }

    /// Observe one voltage reading from `T=1001` telemetry (without INA219 current/power).
    pub fn observe(
        &mut self,
        mono_ms: u64,
        unix_s: u64,
        v_volts: f64,
        motors_idle: bool,
    ) -> Vec<PowerEvent> {
        self.observe_with_bus(mono_ms, unix_s, v_volts, motors_idle, None, None)
    }

    /// Observe one voltage + optional INA219 DC bus current/power reading from `T=1001` telemetry.
    /// Returns any newly triggered power events (empty on steady-state ticks).
    pub fn observe_with_bus(
        &mut self,
        mono_ms: u64,
        unix_s: u64,
        v_volts: f64,
        motors_idle: bool,
        current_a: Option<f64>,
        power_w: Option<f64>,
    ) -> Vec<PowerEvent> {
        if !v_volts.is_finite() || !(5.0..=20.0).contains(&v_volts) {
            return Vec::new();
        }
        let mut emitted = Vec::new();

        if self.snapshot.samples == 0 {
            self.cycle_started_ms = mono_ms;
            self.prev_sample_ms = Some(mono_ms);
            let high_v_boot = v_volts >= CHARGER_HIGH_V;
            let (tether_state, tether_source) = if high_v_boot {
                (TetherState::Connected, "inferred_charging".to_owned())
            } else {
                (
                    self.snapshot.tether_state,
                    self.snapshot.tether_source.clone(),
                )
            };
            self.snapshot = PowerSnapshot {
                state: if high_v_boot {
                    PowerState::Charging
                } else {
                    PowerState::Unknown
                },
                level: initial_level(v_volts),
                v_volts,
                ema_v: v_volts,
                min_v: v_volts,
                max_v: v_volts,
                dv_dt_v_per_min: 0.0,
                samples: 1,
                last_mono_ms: mono_ms,
                last_unix_s: unix_s,
                cycle_duration_s: 0,
                cycle_start_v: v_volts,
                cycle_ah: 0.0,
                cycle_wh: 0.0,
                tether_state,
                tether_source,
                soc_pct: 0.0,
                remaining_wh: 0.0,
                remaining_minutes: None,
                ema_load_w: None,
                soc_calibrated: false,
            };
            self.idle_ema_v = v_volts;
            self.cycle_peak_v = v_volts;
            if let Some(w) = power_w
                && w.is_finite()
                && w > 0.0
            {
                self.load_baseline_w = Some(w);
                self.ema_load_w = Some(w);
            }
            if let Some(a) = current_a
                && a.is_finite()
                && a >= 0.0
            {
                self.ema_current_a = Some(a);
            }
            self.update_soc_estimate(true, current_a, power_w, true);
            if motors_idle {
                self.idle_since_ms = Some(mono_ms);
                self.idle_history.push_back((mono_ms, v_volts));
                self.last_history_ms = Some(mono_ms);
            }
            self.push_event(
                &mut emitted,
                PowerEvent {
                    unix_s,
                    mono_ms,
                    kind: PowerEventKind::Boot,
                    v_volts,
                    prev_v_volts: None,
                    detail: format!(
                        "initial {:.2} V (charging_estimate={}, level={}, tether={})",
                        v_volts,
                        self.snapshot.state.as_str(),
                        self.snapshot.level.as_str(),
                        self.snapshot.tether_state.as_str()
                    ),
                },
            );
            return emitted;
        }

        // Integrate DC bus Ah / Wh over clean sample intervals (<= 5 s gap).
        if let Some(prev_ms) = self.prev_sample_ms {
            let dt_ms = mono_ms.saturating_sub(prev_ms);
            if dt_ms > 0 && dt_ms <= 5_000 {
                let dt_h = dt_ms as f64 / 3_600_000.0;
                if let Some(a) = current_a
                    && a.is_finite()
                    && a > 0.0
                {
                    self.snapshot.cycle_ah += a * dt_h;
                }
                if let Some(w) = power_w
                    && w.is_finite()
                    && w > 0.0
                {
                    self.snapshot.cycle_wh += w * dt_h;
                }
            }
        }
        self.prev_sample_ms = Some(mono_ms);

        // Smooth instantaneous ADC noise (EMA alpha=0.18 at ~20 Hz ≈ 0.25 s time constant).
        self.snapshot.samples += 1;
        self.snapshot.v_volts = v_volts;
        self.snapshot.ema_v = 0.82 * self.snapshot.ema_v + 0.18 * v_volts;
        self.snapshot.min_v = self.snapshot.min_v.min(v_volts);
        self.snapshot.max_v = self.snapshot.max_v.max(v_volts);
        self.snapshot.last_mono_ms = mono_ms;
        self.snapshot.last_unix_s = unix_s;
        self.snapshot.cycle_duration_s = mono_ms.saturating_sub(self.cycle_started_ms) / 1000;

        if !motors_idle {
            // Motors drawing load sag the battery pack; pause charger attach/detach detection
            // until the bus settles back to rest.
            self.idle_since_ms = None;
            self.full_since_ms = None;
            self.pending_transition = None;
        } else {
            let idle_start = *self.idle_since_ms.get_or_insert(mono_ms);
            let idle_for_ms = mono_ms.saturating_sub(idle_start);
            if idle_for_ms >= IDLE_SETTLE_MS {
                // Track electrical bus load steps (e.g., turning on the camera stream or a CPU
                // burst) so IR voltage sag under a step change in load is not misread as an unplug.
                if let Some(w) = power_w
                    && w.is_finite()
                    && w > 0.0
                {
                    if let Some(base) = self.load_baseline_w {
                        if (w - base).abs() >= LOAD_STEP_W {
                            self.load_transient_until_ms =
                                mono_ms.saturating_add(LOAD_STEP_SETTLE_MS);
                            self.pending_transition = None;
                        }
                        self.load_baseline_w = Some(0.95 * base + 0.05 * w);
                    } else {
                        self.load_baseline_w = Some(w);
                    }
                }
                self.idle_ema_v = 0.70 * self.idle_ema_v + 0.30 * v_volts;
                self.cycle_peak_v = self.cycle_peak_v.max(self.idle_ema_v);
                let should_record = self
                    .last_history_ms
                    .is_none_or(|prev| mono_ms.saturating_sub(prev) >= HISTORY_SAMPLE_MS);
                if should_record {
                    self.idle_history.push_back((mono_ms, self.idle_ema_v));
                    self.last_history_ms = Some(mono_ms);
                    while self
                        .idle_history
                        .front()
                        .is_some_and(|&(t, _)| mono_ms.saturating_sub(t) > HISTORY_WINDOW_MS)
                    {
                        self.idle_history.pop_front();
                    }
                }
                self.update_slope_and_charger_state(mono_ms, unix_s, &mut emitted);
            }
        }

        self.update_battery_level(mono_ms, unix_s, &mut emitted);
        self.update_soc_estimate(motors_idle, current_a, power_w, false);
        emitted
    }

    fn update_soc_estimate(
        &mut self,
        motors_idle: bool,
        current_a: Option<f64>,
        power_w: Option<f64>,
        initial: bool,
    ) {
        if let Some(w) = power_w
            && w.is_finite()
            && w > 0.0
        {
            self.ema_load_w = Some(match self.ema_load_w {
                Some(prev) if !initial => 0.992 * prev + 0.008 * w,
                _ => w,
            });
        }
        if let Some(a) = current_a
            && a.is_finite()
            && a >= 0.0
        {
            self.ema_current_a = Some(match self.ema_current_a {
                Some(prev) if !initial => 0.95 * prev + 0.05 * a,
                _ => a,
            });
        }

        // Compensate terminal voltage for IR drop (`V_ocv ≈ V_bus + I * R_int`) when idle
        // so opening the camera or a short motor pulse does not cause the SoC bar to twitch.
        let i_comp = self.ema_current_a.unwrap_or_else(|| {
            self.ema_load_w.unwrap_or(DEFAULT_LOAD_W) / self.snapshot.ema_v.max(9.0)
        });
        let v_ref = if motors_idle {
            self.idle_ema_v
        } else {
            self.snapshot.ema_v
        };
        let raw_soc = estimate_soc_from_ocv(v_ref + i_comp * PACK_R_INT_OHM);
        let smoothed_soc = if initial {
            raw_soc
        } else if motors_idle {
            0.985 * self.snapshot.soc_pct + 0.015 * raw_soc
        } else {
            // Hold very gently during brief motor current spikes.
            0.997 * self.snapshot.soc_pct + 0.003 * raw_soc
        }
        .clamp(0.0, 100.0);

        let remaining_wh = (smoothed_soc / 100.0) * USABLE_PACK_WH;
        let load_w = self
            .ema_load_w
            .unwrap_or(DEFAULT_LOAD_W)
            .max(MIN_RUNTIME_LOAD_W);
        let remaining_minutes = if self.snapshot.state.is_on_charger() {
            None
        } else {
            Some((remaining_wh / load_w) * 60.0)
        };

        self.snapshot.soc_pct = (smoothed_soc * 10.0).round() / 10.0;
        self.snapshot.remaining_wh = (remaining_wh * 100.0).round() / 100.0;
        self.snapshot.remaining_minutes = remaining_minutes.map(|m| (m * 10.0).round() / 10.0);
        self.snapshot.ema_load_w = self.ema_load_w.map(|w| (w * 100.0).round() / 100.0);
        self.snapshot.soc_calibrated = false;
    }

    fn update_slope_and_charger_state(
        &mut self,
        mono_ms: u64,
        unix_s: u64,
        emitted: &mut Vec<PowerEvent>,
    ) {
        let ema = self.idle_ema_v;

        // Compute ~60 s idle slope (requiring >= 45 s of settled idle span so short bumps don't trigger).
        let slope_ref = self
            .idle_history
            .iter()
            .rev()
            .find(|&&(t, _)| mono_ms.saturating_sub(t) >= 55_000)
            .or_else(|| {
                self.idle_history
                    .front()
                    .filter(|&&(t, _)| mono_ms.saturating_sub(t) >= SLOPE_MIN_SPAN_MS)
            })
            .copied();

        let slope_v_per_min = if let Some((t_ref, v_ref)) = slope_ref {
            let dt_min = mono_ms.saturating_sub(t_ref) as f64 / 60_000.0;
            if dt_min > 0.05 {
                (ema - v_ref) / dt_min
            } else {
                0.0
            }
        } else {
            0.0
        };
        self.snapshot.dv_dt_v_per_min = slope_v_per_min;

        // Compute short-window step jump (comparing against idle reading 4..20 s ago).
        let jump_ref = self
            .idle_history
            .iter()
            .rev()
            .find(|&&(t, _)| {
                let age = mono_ms.saturating_sub(t);
                (4_000..=20_000).contains(&age)
            })
            .copied();
        let short_jump_v = jump_ref.map(|(_, v_prev)| (ema - v_prev, v_prev));

        // During an electrical load transient (e.g., live camera start), hold off on inferring a
        // charger state flip until voltage stabilizes under the new load.
        if mono_ms < self.load_transient_until_ms {
            self.pending_transition = None;
            return;
        }

        let confirm_hold = |pending: &mut Option<(PendingStateKind, u64)>,
                            kind: PendingStateKind,
                            hold_ms: u64|
         -> bool {
            match *pending {
                Some((prev_kind, since)) if prev_kind == kind => {
                    mono_ms.saturating_sub(since) >= hold_ms
                }
                _ => {
                    *pending = Some((kind, mono_ms));
                    false
                }
            }
        };

        match self.snapshot.state {
            PowerState::Unknown | PowerState::Discharging => {
                let jump_trigger = short_jump_v
                    .filter(|&(dv, _)| dv >= CHARGER_JUMP_V)
                    .map(|(dv, vp)| (PendingStateKind::AttachFast, vp, format!("+{dv:.2} V jump")));
                let high_trigger = (ema >= CHARGER_HIGH_V && slope_v_per_min >= -0.02).then(|| {
                    (
                        PendingStateKind::AttachFast,
                        ema,
                        format!("bus {:.2} V >= {:.2} V", ema, CHARGER_HIGH_V),
                    )
                });
                let slope_trigger = (slope_v_per_min >= CHARGER_RISE_V_PER_MIN).then(|| {
                    (
                        PendingStateKind::AttachSlope,
                        ema,
                        format!("rising {:+.2} V/min", slope_v_per_min),
                    )
                });

                if let Some((kind, prev_v, reason)) =
                    jump_trigger.or(high_trigger).or(slope_trigger)
                {
                    let hold_ms = if kind == PendingStateKind::AttachFast {
                        FAST_TRANSITION_HOLD_MS
                    } else {
                        SLOPE_ATTACH_HOLD_MS
                    };
                    if confirm_hold(&mut self.pending_transition, kind, hold_ms) {
                        self.pending_transition = None;
                        let verb = if self.snapshot.state == PowerState::Discharging {
                            "discharged"
                        } else {
                            "monitored"
                        };
                        let summary = self.format_cycle_summary(verb, prev_v);
                        self.snapshot.state = PowerState::Charging;
                        self.snapshot.tether_state = TetherState::Connected;
                        self.snapshot.tether_source = "inferred_charging".to_owned();
                        self.reset_cycle(mono_ms, ema);
                        self.full_since_ms = None;
                        self.idle_history.clear();
                        self.idle_history.push_back((mono_ms, ema));
                        self.last_history_ms = Some(mono_ms);
                        self.push_event(
                            emitted,
                            PowerEvent {
                                unix_s,
                                mono_ms,
                                kind: PowerEventKind::ChargerAttached,
                                v_volts: ema,
                                prev_v_volts: Some(prev_v),
                                detail: format!("{reason}{summary}"),
                            },
                        );
                    }
                } else if self.snapshot.state == PowerState::Unknown {
                    let drop_below_peak = self.cycle_peak_v - ema;
                    let fast_drop = short_jump_v.is_some_and(|(dv, _)| dv <= DETACH_DROP_V);
                    let sustained_fall = slope_v_per_min <= -CHARGER_RISE_V_PER_MIN
                        && drop_below_peak >= DETACH_MIN_DROP_FROM_PEAK_V;
                    if fast_drop || sustained_fall {
                        let hold_ms = if fast_drop {
                            FAST_TRANSITION_HOLD_MS
                        } else {
                            SLOPE_DETACH_HOLD_MS
                        };
                        if confirm_hold(
                            &mut self.pending_transition,
                            PendingStateKind::DischargeFromUnknown,
                            hold_ms,
                        ) {
                            self.pending_transition = None;
                            self.snapshot.state = PowerState::Discharging;
                        }
                    } else {
                        self.pending_transition = None;
                    }
                } else {
                    self.pending_transition = None;
                }
            }
            PowerState::Charging | PowerState::Full => {
                let drop_below_peak = self.cycle_peak_v - ema;
                let drop_trigger = short_jump_v
                    .filter(|&(dv, _)| dv <= DETACH_DROP_V)
                    .map(|(dv, vp)| (PendingStateKind::DetachFast, vp, format!("{dv:.2} V drop")));
                let fall_trigger = (ema < 12.20
                    && slope_v_per_min <= DETACH_FALL_V_PER_MIN
                    && drop_below_peak >= DETACH_MIN_DROP_FROM_PEAK_V)
                    .then(|| {
                        (
                            PendingStateKind::DetachSlope,
                            ema,
                            format!(
                                "falling {:+.2} V/min (-{drop_below_peak:.2} V from peak)",
                                slope_v_per_min
                            ),
                        )
                    });

                if let Some((kind, prev_v, reason)) = drop_trigger.or(fall_trigger) {
                    let hold_ms = if kind == PendingStateKind::DetachFast {
                        FAST_TRANSITION_HOLD_MS
                    } else {
                        SLOPE_DETACH_HOLD_MS
                    };
                    if confirm_hold(&mut self.pending_transition, kind, hold_ms) {
                        self.pending_transition = None;
                        let summary = self.format_cycle_summary("on charger", prev_v);
                        self.snapshot.state = PowerState::Discharging;
                        // Voltage dropping never proves the cable is physically unplugged (an
                        // unpowered cord can remain attached), so downgrade an inferred tether to
                        // Unknown rather than claiming Disconnected.
                        if self.snapshot.tether_source == "inferred_charging" {
                            self.snapshot.tether_state = TetherState::Unknown;
                            self.snapshot.tether_source = "detach_unverified".to_owned();
                        }
                        self.reset_cycle(mono_ms, ema);
                        self.full_since_ms = None;
                        self.idle_history.clear();
                        self.idle_history.push_back((mono_ms, ema));
                        self.last_history_ms = Some(mono_ms);
                        self.push_event(
                            emitted,
                            PowerEvent {
                                unix_s,
                                mono_ms,
                                kind: PowerEventKind::ChargerDetached,
                                v_volts: ema,
                                prev_v_volts: Some(prev_v),
                                detail: format!("{reason}{summary}"),
                            },
                        );
                    }
                } else {
                    self.pending_transition = None;
                    if self.snapshot.state == PowerState::Charging {
                        if ema >= FULL_V && slope_v_per_min.abs() <= FULL_FLAT_SLOPE_V_PER_MIN {
                            let since = *self.full_since_ms.get_or_insert(mono_ms);
                            if mono_ms.saturating_sub(since) >= FULL_HOLD_MS {
                                let summary = self.format_cycle_summary("charged", ema);
                                self.snapshot.state = PowerState::Full;
                                self.push_event(
                                    emitted,
                                    PowerEvent {
                                        unix_s,
                                        mono_ms,
                                        kind: PowerEventKind::ChargeFull,
                                        v_volts: ema,
                                        prev_v_volts: None,
                                        detail: format!("steady at {:.2} V{summary}", ema),
                                    },
                                );
                            }
                        } else {
                            self.full_since_ms = None;
                        }
                    }
                }
            }
        }
    }

    fn reset_cycle(&mut self, mono_ms: u64, start_v: f64) {
        self.cycle_started_ms = mono_ms;
        self.cycle_peak_v = start_v;
        self.snapshot.cycle_duration_s = 0;
        self.snapshot.cycle_start_v = start_v;
        self.snapshot.cycle_ah = 0.0;
        self.snapshot.cycle_wh = 0.0;
    }

    fn format_cycle_summary(&self, verb: &str, end_v: f64) -> String {
        let secs = self.snapshot.cycle_duration_s;
        if secs < 5 {
            return String::new();
        }
        let dur = format_duration_compact(secs);
        if self.snapshot.cycle_wh >= 0.01 {
            format!(
                " ({verb} {dur}, {:.2}V -> {end_v:.2}V, {:.2}Ah / {:.2}Wh)",
                self.snapshot.cycle_start_v, self.snapshot.cycle_ah, self.snapshot.cycle_wh
            )
        } else {
            format!(
                " ({verb} {dur}, {:.2}V -> {end_v:.2}V)",
                self.snapshot.cycle_start_v
            )
        }
    }

    fn update_battery_level(&mut self, mono_ms: u64, unix_s: u64, emitted: &mut Vec<PowerEvent>) {
        let ema = self.snapshot.ema_v;
        let prev = self.snapshot.level;
        let candidate = match prev {
            BatteryLevel::Ok => {
                if ema < CRIT_ENTER_V {
                    BatteryLevel::Critical
                } else if ema < LOW_ENTER_V {
                    BatteryLevel::Low
                } else {
                    BatteryLevel::Ok
                }
            }
            BatteryLevel::Low => {
                if ema < CRIT_ENTER_V {
                    BatteryLevel::Critical
                } else if ema >= LOW_EXIT_V {
                    BatteryLevel::Ok
                } else {
                    BatteryLevel::Low
                }
            }
            BatteryLevel::Critical => {
                if ema >= LOW_EXIT_V {
                    BatteryLevel::Ok
                } else if ema >= CRIT_EXIT_V {
                    BatteryLevel::Low
                } else {
                    BatteryLevel::Critical
                }
            }
        };

        if candidate == prev {
            self.pending_level = None;
            return;
        }

        let hold_ms = if candidate == BatteryLevel::Critical {
            CRIT_LEVEL_HOLD_MS
        } else {
            LOW_LEVEL_HOLD_MS
        };
        let since = match self.pending_level {
            Some((lvl, t0)) if lvl == candidate => t0,
            _ => {
                self.pending_level = Some((candidate, mono_ms));
                return;
            }
        };
        if mono_ms.saturating_sub(since) < hold_ms {
            return;
        }

        self.pending_level = None;
        self.snapshot.level = candidate;
        let (kind, detail) = match candidate {
            BatteryLevel::Critical => {
                let summary = self.format_cycle_summary("after", ema);
                (
                    PowerEventKind::BatteryCritical,
                    format!("{:.2} V (< {:.2} V critical){summary}", ema, CRIT_ENTER_V),
                )
            }
            BatteryLevel::Low if prev == BatteryLevel::Ok => {
                let summary = self.format_cycle_summary("after", ema);
                (
                    PowerEventKind::BatteryLow,
                    format!("{:.2} V (< {:.2} V low){summary}", ema, LOW_ENTER_V),
                )
            }
            BatteryLevel::Low => (
                PowerEventKind::BatteryRecovered,
                format!("{:.2} V (recovered from critical to low)", ema),
            ),
            BatteryLevel::Ok => (
                PowerEventKind::BatteryRecovered,
                format!("{:.2} V (recovered above {:.2} V)", ema, LOW_EXIT_V),
            ),
        };
        self.push_event(
            emitted,
            PowerEvent {
                unix_s,
                mono_ms,
                kind,
                v_volts: ema,
                prev_v_volts: None,
                detail,
            },
        );
    }

    fn push_event(&mut self, emitted: &mut Vec<PowerEvent>, ev: PowerEvent) {
        let idx = match ev.kind {
            PowerEventKind::Boot => 0,
            PowerEventKind::ChargerAttached => 1,
            PowerEventKind::ChargerDetached => 2,
            PowerEventKind::ChargeFull => 3,
            PowerEventKind::BatteryLow => 4,
            PowerEventKind::BatteryCritical => 5,
            PowerEventKind::BatteryRecovered => 6,
            PowerEventKind::TetherChanged => 7,
        };
        self.event_counts[idx] += 1;
        if self.events.len() >= MAX_EVENTS {
            self.events.pop_front();
        }
        self.events.push_back(ev.clone());
        if let Some(path) = &self.log_path {
            let _ = append_jsonl(path, &ev);
        }
        emitted.push(ev);
    }
}

fn initial_level(v: f64) -> BatteryLevel {
    if v < CRIT_ENTER_V {
        BatteryLevel::Critical
    } else if v < LOW_ENTER_V {
        BatteryLevel::Low
    } else {
        BatteryLevel::Ok
    }
}

fn format_duration_compact(secs: u64) -> String {
    let hours = secs / 3_600;
    let mins = (secs % 3_600) / 60;
    let rem = secs % 60;
    if hours > 0 {
        format!("{hours}h{mins:02}m")
    } else if mins > 0 {
        format!("{mins}m{rem:02}s")
    } else {
        format!("{rem}s")
    }
}

fn append_jsonl(path: &Path, ev: &PowerEvent) -> std::io::Result<()> {
    append_jsonl_rotating(path, ev, POWER_LOG_MAX_BYTES, POWER_LOG_BACKUPS)
}

fn rotated_path(base: &Path, idx: usize) -> PathBuf {
    let mut name = base.as_os_str().to_os_string();
    name.push(format!(".{idx}"));
    PathBuf::from(name)
}

fn rotate_if_needed(path: &Path, max_bytes: u64, max_backups: usize) -> std::io::Result<()> {
    if max_bytes == 0 || max_backups == 0 {
        return Ok(());
    }
    let Ok(meta) = fs::metadata(path) else {
        return Ok(());
    };
    if meta.len() < max_bytes {
        return Ok(());
    }
    for idx in (1..max_backups).rev() {
        let src = rotated_path(path, idx);
        let dst = rotated_path(path, idx + 1);
        if src.exists() {
            let _ = fs::rename(&src, &dst);
        }
    }
    let first = rotated_path(path, 1);
    let _ = fs::rename(path, first);
    Ok(())
}

pub(crate) fn append_jsonl_rotating<T: Serialize>(
    path: &Path,
    ev: &T,
    max_bytes: u64,
    max_backups: usize,
) -> std::io::Result<()> {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)?;
    }
    rotate_if_needed(path, max_bytes, max_backups)?;
    let mut f = OpenOptions::new().create(true).append(true).open(path)?;
    let line = serde_json::to_string(ev).map_err(std::io::Error::other)?;
    writeln!(f, "{line}")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn detects_charger_attach_detach_and_ignores_motor_sag_rebound() {
        let mut tracker = PowerTracker::new(None);
        let mut t = 0u64;
        // Boot at 11.20 V idle: charging estimate and tether must start Unknown, not Discharging.
        let boot = tracker.observe(t, 1_700_000_000, 11.20, true);
        assert_eq!(boot.len(), 1);
        assert_eq!(boot[0].kind, PowerEventKind::Boot);
        assert_eq!(tracker.snapshot().state, PowerState::Unknown);
        assert_eq!(tracker.snapshot().tether_state, TetherState::Unknown);

        // Stay idle for 10 s at 11.20 V.
        for _ in 0..20 {
            t += 500;
            assert!(
                tracker
                    .observe(t, 1_700_000_000 + t / 1000, 11.20, true)
                    .is_empty()
            );
        }

        // Simulate a 2 s motor burst sagging 11.20 -> 10.75 V, then rebounding back to 11.20 V
        // followed by slow +0.025 V/min post-drive chemical relaxation over 60 s.
        for _ in 0..10 {
            t += 200;
            let _ = tracker.observe(t, 1_700_000_000 + t / 1000, 10.75, false);
        }
        for step in 0..120 {
            t += 500;
            let relaxed_v = 11.20 + 0.025 * (step as f64 / 120.0);
            let evs = tracker.observe(t, 1_700_000_000 + t / 1000, relaxed_v, true);
            assert!(
                !evs.iter()
                    .any(|e| e.kind == PowerEventKind::ChargerAttached),
                "motor sag rebound / slow relaxation must never trigger false ChargerAttached: {evs:?}"
            );
        }
        assert_eq!(tracker.snapshot().state, PowerState::Unknown);

        // Plug in AC charger while idle: sustained +0.55 V jump (11.20 -> 11.75 V for > 3 s).
        let mut attached = false;
        for _ in 0..24 {
            t += 500;
            let evs = tracker.observe(t, 1_700_000_000 + t / 1000, 11.75, true);
            if evs
                .iter()
                .any(|e| e.kind == PowerEventKind::ChargerAttached)
            {
                attached = true;
            }
        }
        assert!(
            attached,
            "expected ChargerAttached on sustained +0.55 V idle jump"
        );
        assert_eq!(tracker.snapshot().state, PowerState::Charging);
        assert_eq!(tracker.snapshot().tether_state, TetherState::Connected);

        // Wait 10 s at 11.80 V, then unplug AC charger: sustained -0.45 V drop (11.80 -> 11.35 V).
        for _ in 0..20 {
            t += 500;
            let _ = tracker.observe(t, 1_700_000_000 + t / 1000, 11.80, true);
        }
        let mut detached = false;
        for _ in 0..24 {
            t += 500;
            let evs = tracker.observe(t, 1_700_000_000 + t / 1000, 11.35, true);
            if evs
                .iter()
                .any(|e| e.kind == PowerEventKind::ChargerDetached)
            {
                detached = true;
            }
        }
        assert!(
            detached,
            "expected ChargerDetached on sustained -0.45 V idle drop"
        );
        assert_eq!(tracker.snapshot().state, PowerState::Discharging);
        // Voltage drop alone never proves the physical cord is disconnected.
        assert_eq!(tracker.snapshot().tether_state, TetherState::Unknown);
    }

    #[test]
    fn ignores_brief_voltage_dip_and_camera_load_step_while_charging() {
        let mut tracker = PowerTracker::new(None);
        let mut t = 0u64;
        // Start charging at 12.22 V @ 5.5 W idle (simulate steady charging plateau).
        let _ = tracker.observe_with_bus(t, 1_700_000_000, 12.40, true, Some(0.45), Some(5.5));
        assert_eq!(tracker.snapshot().state, PowerState::Charging);
        assert_eq!(tracker.snapshot().tether_state, TetherState::Connected);

        // Settle at 12.22 V @ 5.54 W for 70 s (reproducing the 23:21:33 pre-incident plateau).
        for _ in 0..140 {
            t += 500;
            let evs = tracker.observe_with_bus(
                t,
                1_700_000_000 + t / 1000,
                12.22,
                true,
                Some(0.45),
                Some(5.54),
            );
            assert!(
                !evs.iter()
                    .any(|e| e.kind == PowerEventKind::ChargerDetached),
                "steady plateau should stay charging: {evs:?}"
            );
        }

        // Reproduce the exact 23:21:37 incident: camera load jumps 5.54 W -> 7.50 W and bus sags
        // 0.05 V (12.22 -> 12.17 V) for 10 s, then settles at 12.19 V @ 6.94 W for 30 s.
        for i in 0..80 {
            t += 500;
            let (v, w) = if i < 20 { (12.17, 7.50) } else { (12.19, 6.94) };
            let evs = tracker.observe_with_bus(
                t,
                1_700_000_000 + t / 1000,
                v,
                true,
                Some(w / v),
                Some(w),
            );
            assert!(
                !evs.iter()
                    .any(|e| e.kind == PowerEventKind::ChargerDetached),
                "camera load step / 0.05 V dip must not emit false ChargerDetached: {evs:?}"
            );
        }
        assert_eq!(tracker.snapshot().state, PowerState::Charging);
        assert_eq!(tracker.snapshot().tether_state, TetherState::Connected);

        // Also verify a 0.5 s dip without any power_w telemetry does not falsely detach.
        for _ in 0..2 {
            t += 250;
            let evs = tracker.observe(t, 1_700_000_000 + t / 1000, 12.15, true);
            assert!(
                !evs.iter()
                    .any(|e| e.kind == PowerEventKind::ChargerDetached),
                "0.5 s dip must not falsely detach: {evs:?}"
            );
        }
        assert_eq!(tracker.snapshot().state, PowerState::Charging);
    }

    #[test]
    fn operator_tether_confirmation_is_overridden_if_charging_is_later_inferred() {
        let mut tracker = PowerTracker::new(None);
        let mut t = 0u64;
        let _ = tracker.observe(t, 1_700_000_000, 11.40, true);
        assert_eq!(tracker.snapshot().tether_state, TetherState::Unknown);
        assert!(!tracker.snapshot().tether_state.is_safe_for_motion());

        let ev = tracker
            .set_tether_state(
                TetherState::Disconnected,
                "operator",
                t + 500,
                1_700_000_001,
            )
            .expect("expected TetherChanged event");
        assert_eq!(ev.kind, PowerEventKind::TetherChanged);
        assert_eq!(tracker.snapshot().tether_state, TetherState::Disconnected);
        assert!(tracker.snapshot().tether_state.is_safe_for_motion());

        // Settle idle, then plug charger in (+0.45 V sustained) -> auto-latches TetherState::Connected.
        for _ in 0..20 {
            t += 500;
            let _ = tracker.observe(t, 1_700_000_000 + t / 1000, 11.40, true);
        }
        for _ in 0..24 {
            t += 500;
            let _ = tracker.observe(t, 1_700_000_000 + t / 1000, 11.85, true);
        }
        assert_eq!(tracker.snapshot().state, PowerState::Charging);
        assert_eq!(tracker.snapshot().tether_state, TetherState::Connected);
        assert!(!tracker.snapshot().tether_state.is_safe_for_motion());
    }

    #[test]
    fn enforces_low_and_critical_hysteresis_and_writes_jsonl_log() {
        let log_path =
            std::env::temp_dir().join(format!("mouse-power-log-{}.jsonl", std::process::id()));
        let _ = fs::remove_file(&log_path);
        let mut tracker = PowerTracker::new(Some(log_path.clone()));
        let mut t = 0u64;
        let _ = tracker.observe(t, 1_700_000_000, 11.00, true);

        // Verify brief 1.5 s motor-sag dips below 10.60 V do NOT bounce BatteryLow.
        for _ in 0..3 {
            t += 500;
            let evs = tracker.observe_with_bus(
                t,
                1_700_000_000 + t / 1000,
                10.52,
                false,
                Some(1.8),
                Some(19.0),
            );
            assert!(
                !evs.iter().any(|e| e.kind == PowerEventKind::BatteryLow),
                "brief motor sag must not emit BatteryLow: {evs:?}"
            );
        }
        assert_eq!(tracker.snapshot().level, BatteryLevel::Ok);
        // Rebound back above 10.60 V clears debounce timer cleanly.
        for _ in 0..4 {
            t += 500;
            let _ = tracker.observe_with_bus(
                t,
                1_700_000_000 + t / 1000,
                10.80,
                true,
                Some(0.5),
                Some(5.4),
            );
        }

        // Sustained discharge below 10.60 V (> 3 s hold) -> Low with cycle runtime & Ah/Wh summary.
        let mut low_detail = None;
        for _ in 0..24 {
            t += 500;
            let evs = tracker.observe_with_bus(
                t,
                1_700_000_000 + t / 1000,
                10.45,
                true,
                Some(0.6),
                Some(6.3),
            );
            if let Some(ev) = evs.iter().find(|e| e.kind == PowerEventKind::BatteryLow) {
                low_detail = Some(ev.detail.clone());
            }
        }
        let low_detail = low_detail.expect("expected sustained BatteryLow");
        assert!(
            low_detail.contains("Wh)"),
            "expected cycle Wh summary: {low_detail}"
        );
        assert_eq!(tracker.snapshot().level, BatteryLevel::Low);

        // Slight bounce to 10.68 V must stay Low due to +0.15 V hysteresis.
        for _ in 0..12 {
            t += 500;
            let _ = tracker.observe(t, 1_700_000_000 + t / 1000, 10.68, true);
        }
        assert_eq!(tracker.snapshot().level, BatteryLevel::Low);

        // Discharge below 10.10 V (> 1 s hold) -> Critical.
        let mut saw_crit = false;
        for _ in 0..20 {
            t += 500;
            let evs = tracker.observe(t, 1_700_000_000 + t / 1000, 9.95, true);
            saw_crit |= evs
                .iter()
                .any(|e| e.kind == PowerEventKind::BatteryCritical);
        }
        assert!(saw_crit);
        assert_eq!(tracker.snapshot().level, BatteryLevel::Critical);

        // Charge back up to 11.20 V (> 3 s hold) -> Recovered to Ok.
        let mut saw_rec = false;
        for _ in 0..30 {
            t += 500;
            let evs = tracker.observe(t, 1_700_000_000 + t / 1000, 11.20, true);
            saw_rec |= evs
                .iter()
                .any(|e| e.kind == PowerEventKind::BatteryRecovered);
        }
        assert!(saw_rec);
        assert_eq!(tracker.snapshot().level, BatteryLevel::Ok);

        let lines = fs::read_to_string(&log_path).unwrap();
        let _ = fs::remove_file(&log_path);
        assert!(lines.contains("\"battery_low\""));
        assert!(lines.contains("\"battery_critical\""));
        assert!(lines.contains("\"battery_recovered\""));
    }

    #[test]
    fn rotates_power_jsonl_and_caps_backup_count() {
        let dir = std::env::temp_dir().join(format!("mouse-power-rotate-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        let base = dir.join("power.jsonl");

        for i in 0..12u64 {
            let ev = PowerEvent {
                unix_s: 1_700_000_000 + i,
                mono_ms: i * 1000,
                kind: PowerEventKind::ChargerAttached,
                v_volts: 11.80,
                prev_v_volts: Some(11.40),
                detail: format!("rotation test event #{i:02}"),
            };
            append_jsonl_rotating(&base, &ev, 160, 3).unwrap();
        }

        assert!(base.exists());
        assert!(rotated_path(&base, 1).exists());
        assert!(rotated_path(&base, 2).exists());
        assert!(rotated_path(&base, 3).exists());
        assert!(!rotated_path(&base, 4).exists());

        let active = fs::read_to_string(&base).unwrap();
        assert!(active.contains("rotation test event #11"));
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn estimates_load_compensated_soc_and_runtime_on_battery_vs_charger() {
        assert_eq!(estimate_soc_from_ocv(9.80), 0.0);
        assert_eq!(estimate_soc_from_ocv(10.05), 0.0);
        assert!((estimate_soc_from_ocv(11.50) - 48.0).abs() < 0.01);
        assert_eq!(estimate_soc_from_ocv(12.35), 100.0);
        assert_eq!(estimate_soc_from_ocv(12.60), 100.0);

        let mut tracker = PowerTracker::new(None);
        // Unplugged at 11.82 V under 6.8 W (~0.575 A -> OCV ~11.96 V -> ~75% SoC).
        tracker.observe_with_bus(0, 1_700_000_000, 11.82, true, Some(0.575), Some(6.8));
        let snap = tracker.snapshot();
        assert!(
            (70.0..=82.0).contains(&snap.soc_pct),
            "expected ~75% SoC at 11.82V/6.8W, got {}",
            snap.soc_pct
        );
        let mins = snap
            .remaining_minutes
            .expect("runtime estimate should be present off-charger");
        assert!(
            (90.0..=130.0).contains(&mins),
            "expected ~100-115 min remaining at 6.8W, got {mins}"
        );
        assert!(!snap.soc_calibrated);

        // Opening camera jumps load by +2 W and sags bus voltage by 0.04 V: load-compensated
        // SoC should stay steady within ~1% instead of dropping sharply.
        let soc_before = snap.soc_pct;
        for step in 1..=40 {
            tracker.observe_with_bus(
                step * 50,
                1_700_000_000 + step / 20,
                11.78,
                true,
                Some(0.745),
                Some(8.8),
            );
        }
        let soc_after = tracker.snapshot().soc_pct;
        assert!(
            (soc_after - soc_before).abs() < 1.5,
            "load-compensated SoC drifted too much on camera load step: {soc_before} -> {soc_after}"
        );

        // When charging, runtime countdown is suppressed (None).
        let mut chg = PowerTracker::new(None);
        chg.observe_with_bus(0, 1_700_000_000, 12.40, true, Some(0.45), Some(5.5));
        assert_eq!(chg.snapshot().state, PowerState::Charging);
        assert!(chg.snapshot().remaining_minutes.is_none());
    }
}
