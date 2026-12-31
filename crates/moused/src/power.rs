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
/// Empirically fitted to Mouse's 3S Molicel INR-18650-P28A pack (`10.35 V` ≈ 10% true SoC /
/// ~15 min remaining before the `10.10 V` safe poweroff cutoff; `ext5v` verified >= 5.29 V
/// all the way down to `10.08 V`).
const LOW_ENTER_V: f64 = 10.35;
const LOW_EXIT_V: f64 = 10.50;
const CRIT_ENTER_V: f64 = 10.10;
const CRIT_EXIT_V: f64 = 10.25;
/// Require sustained voltage across Low/Recovered boundaries to ignore brief motor-load sag.
const LOW_LEVEL_HOLD_MS: u64 = 3_000;
const CRIT_LEVEL_HOLD_MS: u64 = 1_000;

/// 1 Hz rolling `(mono_ms, ema_v)` history over the last 120 seconds (idle samples only).
const IDLE_SETTLE_MS: u64 = 3_000;
const CHARGER_JUMP_V: f64 = 0.25;
/// IR-compensated OCV + raw jump threshold for fast plug-in detection at high SoC (~85-95%,
/// where real 3S charger attachment jumps +0.20 to +0.24 V) when synchronized INA219 current
/// proves the rise is not a load decrease; symmetric with `DETACH_DROP_OCV_V`.
const CHARGER_JUMP_OCV_V: f64 = 0.20;
const CHARGER_HIGH_V: f64 = 12.35;
const CHARGER_RISE_V_PER_MIN: f64 = 0.045;
const DETACH_DROP_V: f64 = -0.25;
/// IR-compensated OCV + raw drop threshold for fast unplug detection below the float band
/// even across a concurrent fan/CPU load transient or a quieter unplug at high SoC.
const DETACH_DROP_OCV_V: f64 = -0.20;
/// Minimum corroborating IR-compensated OCV shift required on the same baseline sample when
/// measured INA219 current is available, so pure-IR load steps never replay as attach/detach.
const CORROBORATE_OCV_V: f64 = 0.15;
const SHORT_JUMP_MIN_AGE_MS: u64 = 4_000;
/// Span past `LOAD_STEP_SETTLE_MS` (15 s) so a real unplug step cannot roll out of the window
/// before transient suppression expires.
const SHORT_JUMP_MAX_AGE_MS: u64 = 30_000;
/// Require 3 contiguous 1 Hz samples (~2-3 s) to form a pre-step baseline so isolated <1 s
/// excursions cannot poison short-window attach/detach detection.
const SUSTAINED_BASELINE_SAMPLES: usize = 3;
const SUSTAINED_BASELINE_MAX_SPAN_MS: u64 = 5_000;
/// Tolerance (0.1 mV, 100x finer than the 10 mV ADC) so IEEE-754 EMA rounding at exact
/// boundaries (e.g. 12.349999999999987 vs 12.35 V, or 12.119999999999997 vs 12.12 V) never
/// flips charger/float safety decisions.
const V_EPS: f64 = 1e-4;
/// Small numerical tolerance (amps) for filtered `idle_current_a` EMA comparisons against the
/// standby active-load threshold (`0.44 A`), preventing asymptotic EMA convergence at exact
/// `0.440 A` from trapping genuine unplugs while preserving the exact instantaneous check.
const CURRENT_EMA_EPS: f64 = 1e-4;
/// Minimum consecutive synchronized voltage+current frames required to trust fast OCV tracking.
const SYNCED_CURRENT_MIN_STREAK: u32 = 3;
/// Telemetry gap beyond which in-flight transition debounce is invalidated and fast EMAs reseed.
const TELEMETRY_GAP_RESET_MS: u64 = 2_000;
/// Minimum consecutive supporting samples required before any debounced transition confirms.
const MIN_CONFIRM_SAMPLES: u32 = 3;
/// Current step threshold (amps) that marks a detected load step even without a power_w field.
const LOAD_STEP_A: f64 = 0.10;
/// Minimum voltage / OCV rise when returning toward a recently left charging plateau
/// (covers the reverse of any `DETACH_MIN_DROP_FROM_PEAK_V = 0.08 V` operator-clear drop).
const REPLUG_RETURN_RISE_V: f64 = 0.075;
const REPLUG_RETURN_RISE_OCV_V: f64 = 0.075;
const REPLUG_PLATEAU_TOL_V: f64 = 0.03;
const PRIOR_PLATEAU_WINDOW_MS: u64 = 600_000;
/// Nominal idle bus current fallback (amps) when computing a load-compensated float floor or
/// conservative currentless-plateau return before synchronized charging current is observed.
const DEFAULT_FLOAT_IDLE_A: f64 = 0.45;
/// Minimum active bus current (amps) distinguishing an awake robot from low-power standby.
const STANDBY_ACTIVE_LOAD_MIN_A: f64 = DEFAULT_FLOAT_IDLE_A - 0.01;
/// Active-load 3S float floor in OCV space (`12.2325 V`), matching `FLOAT_CHARGE_MIN_V` at
/// `DEFAULT_FLOAT_IDLE_A`.
const ACTIVE_FLOAT_MIN_OCV_V: f64 = FLOAT_CHARGE_MIN_V + DEFAULT_FLOAT_IDLE_A * PACK_R_INT_OHM;
/// Maximum pre-wake standby float voltage eligible for the standby-wake OCV relaxation
/// (strictly below `CHARGER_HIGH_V = 12.35 V` so active CV charging never qualifies while
/// accommodating real 3S standby float plateaus up to `12.33 V`).
const STANDBY_FLOAT_MAX_V: f64 = 12.33;
/// Minimum raw-voltage and OCV margin below `latest_float_plateau` required before a sustained
/// active-awake discharge (`>= 180 s`, `>= 0.06 V` OCV drop) may bypass a quantized `12.12 V`
/// float-band dwell (3x the 10 mV ADC step — blocks pure-IR camera sag and ±10 mV float ripple).
const SUSTAINED_AWAKE_FLOAT_MARGIN_V: f64 = 0.03;
/// Pre-wake lookback window (ms) over which standby idle history must stay flat and non-CV
/// before capturing a standby-wake candidate (rejects waking midway through a 10–60 s CV taper).
const STANDBY_PREWAKE_FLAT_WINDOW_MS: u64 = 10_000;
/// Qualification window (ms) after waking from low-power standby for the active load transition
/// and synchronized unplug drop to corroborate a `Pending` standby-wake candidate.
const STANDBY_WAKE_QUALIFY_MS: u64 = 4_000;
/// Continuous duration (ms) under active post-wake load (`>= 0.44 A`) without an unplug drop
/// after which a `Pending` standby-wake candidate is invalidated as a pure-IR still-plugged wake.
const STANDBY_WAKE_IR_INVALIDATE_MS: u64 = 400;
/// Grace window (ms) to retain an already-`Corroborated` standby-wake unplug candidate (covers
/// 15 s `DetachSlope` and operator confirmation without staying armed indefinitely).
const STANDBY_WAKE_GRACE_MS: u64 = 60_000;
/// Bounded window (ms) over which an already-corroborated suspected attachment survives sudden
/// INA219 overflow coinciding with a concurrent load step until fresh current returns.
const CORROBORATED_OVERFLOW_HOLD_MS: u64 = 300;
/// Minimum crisp raw-voltage flatness duration (<= 0.005 V span) inside the 3S float band before
/// lowering `latest_float_plateau` (rejects 5–20 s quantized unplug ramps even under wall-clock
/// scheduling jitter while capturing short settled float dwells such as 950 ms).
const FLOAT_FLAT_MIN_MS: u64 = 700;
/// Minimum filtered-EMA flatness duration (<= 0.014 V span, <= 0.010 V net decline) inside the 3S
/// float band to capture ADC-rippled float plateaus (e.g. 12.12 <-> 12.14 V) while rejecting
/// 5–20 s continuous unplug ramps.
const FLOAT_EMA_FLAT_MIN_MS: u64 = 800;
const DETACH_FALL_V_PER_MIN: f64 = -0.05;
/// Require a real sustained drop below recent peak before slope-based detach fires, so a
/// transient 0.04-0.05 V camera/CPU load ripple never flips charging -> discharging.
const DETACH_MIN_DROP_FROM_PEAK_V: f64 = 0.08;
const FAST_TRANSITION_HOLD_MS: u64 = 3_000;
const SLOPE_ATTACH_HOLD_MS: u64 = 10_000;
const SLOPE_DETACH_HOLD_MS: u64 = 15_000;
/// Suppress slope-based raw-voltage charger inference briefly whenever electrical bus load steps
/// abruptly (e.g., starting live camera MJPEG at +1.5..2.0 W or a Pi CPU burst). Set to 1.20 W
/// (matching `LOAD_STEP_A = 0.10 A` at 12 V) so routine ~0.8-0.9 W idle Pi 5 jitter does not
/// continuously re-arm the 15 s transient timer.
const LOAD_STEP_W: f64 = 1.20;
const LOAD_STEP_SETTLE_MS: u64 = 15_000;
const FULL_V: f64 = 12.50;
/// Realistic 3S charger float plateau under Pi + peripheral load (~12.18-12.23 V bus /
/// >= 12.30 V OCV) when the charger finishes CV float below 12.50 V terminal voltage.
const FULL_FLOAT_V: f64 = 12.18;
const FULL_FLOAT_OCV_V: f64 = 12.30;
const FULL_FLAT_SLOPE_V_PER_MIN: f64 = 0.015;
const FULL_HOLD_MS: u64 = 120_000;
const FULL_FLOAT_HOLD_MS: u64 = 300_000;
const FULL_MEDIUM_DRIFT_V: f64 = 0.015;
const SLOPE_MIN_SPAN_MS: u64 = 45_000;

/// Medium-term settled-idle OCV history (1 sample / 10 s over 15 min) for distinguishing
/// slow CV charging or sustained charger float from gradual battery discharge without being
/// fooled by 0.01 V ADC quantization or brief CPU/camera load ripples.
const MEDIUM_HISTORY_WINDOW_MS: u64 = 900_000;
const MEDIUM_HISTORY_SAMPLE_MS: u64 = 10_000;
const SLOW_CHARGE_MIN_SPAN_MS: u64 = 300_000;
const SLOW_CHARGE_MIN_WH: f64 = 0.35;
const SLOW_CHARGE_RISE_OCV_V: f64 = 0.04;
const FLOAT_CHARGE_MIN_SPAN_MS: u64 = 600_000;
const FLOAT_CHARGE_MIN_WH: f64 = 0.70;
const FLOAT_CHARGE_MIN_V: f64 = 12.12;
const FLOAT_CHARGE_MAX_DROP_OCV_V: f64 = 0.02;
const FLOAT_CHARGE_MAX_DIP_OCV_V: f64 = 0.04;
const MEDIUM_DETACH_MIN_SPAN_MS: u64 = 180_000;
const MEDIUM_DETACH_DROP_OCV_V: f64 = 0.06;
const MEDIUM_DETACH_DROP_FROM_PEAK_OCV_V: f64 = 0.12;

/// Load-compensated 3S Li-ion (Molicel INR-18650-P28A) battery life estimator parameters.
/// Fitted to a complete 100%-to-cutoff (`12.23 V` -> `10.10 V`, 159.8 min @ 8.13 W mean 5V bus,
/// `21.65 Wh` integrated, median `R_int = 0.21-0.25 Ω`) active + camera discharge run on Mouse.
pub const USABLE_PACK_WH: f64 = 21.6;
const PACK_R_INT_OHM: f64 = 0.25;
const DEFAULT_LOAD_W: f64 = 6.0;
const MIN_RUNTIME_LOAD_W: f64 = 1.5;
/// Charging overpotential and real-time SoC slew parameters. Because RaspRover's INA219 is
/// on the 5V DC-DC load branch rather than inline with the battery pack, terminal voltage rises
/// above true OCV during CC/CV charging; subtract the anchored overpotential (tapering to 0 V
/// at the CV full ceiling) and cap upward SoC slew to a physical charging rate.
const DEFAULT_CHARGE_OVERPOTENTIAL_V: f64 = 0.30;
const MAX_CHARGE_OVERPOTENTIAL_V: f64 = 0.70;
const CHARGE_CV_TAPER_TOP_V: f64 = FULL_V;
const CHARGE_TAPER_MIN_SPAN_V: f64 = 0.25;
/// Caps upward charging progress before `PowerState::Full` confirms without pulling down a
/// pack whose SoC estimate was already above 99%.
const MAX_CHARGING_SOC_BEFORE_FULL: f64 = 99.0;
const CHARGE_SOC_TAU_S: f64 = 60.0;
const MAX_CHARGE_SOC_PCT_PER_MIN: f64 = 1.2;
const FULL_SOC_TAU_S: f64 = 30.0;
const FULL_CONVERGE_SOC_PCT_PER_MIN: f64 = 6.0;
/// Maximum duration to hold SoC steady during short-window charger-attach debounce so missing
/// current can never freeze the fuel gauge indefinitely.
const SOC_ATTACH_FREEZE_MAX_MS: u64 = 15_000;
/// Symmetric real-time OCV anchor time constants when off-charger (cadence-independent across
/// 1 Hz–20 Hz telemetry).
const OFF_CHARGER_IDLE_OCV_TAU_S: f64 = 30.0;
const OFF_CHARGER_MOVING_OCV_TAU_S: f64 = 120.0;
/// Downward OCV recovery when sustained sub-float voltage contradicts a latched charging state
/// (e.g. prolonged INA219 current loss during actual discharge).
const CHARGING_CONTRADICTION_DOWN_TAU_S: f64 = 30.0;
const CHARGING_CONTRADICTION_DROP_PCT: f64 = 2.0;
/// Maximum allowable voltage drop across a warm restart to retain an estimator-only charging
/// anchor below `CHARGER_HIGH_V` (larger drops indicate unplugging while down).
const RESTORED_CHARGE_MAX_DROP_V: f64 = 0.12;
const MAX_SOC_SLEW_DT_S: f64 = 600.0;
/// Default target SoC percentage for the one-shot per-cycle "I'm charged" unplug reminder.
pub const DEFAULT_CHARGE_ALERT_SOC_PCT: f64 = 90.0;
const MIN_CHARGE_ALERT_SOC_PCT: f64 = 50.0;
const MAX_CHARGE_ALERT_SOC_PCT: f64 = 100.0;

/// Piecewise-linear 3S Li-ion open-circuit voltage (load-compensated `V_bus + I * R_int`) to SoC %.
/// Fitted directly to a full 159.8-min Molicel INR-18650-P28A discharge (`12.23 V` -> `10.10 V`,
/// `21.65 Wh`, MAE `0.77%` across 4,787 samples at `PACK_R_INT_OHM = 0.25`).
const OCV_3S_CURVE: &[(f64, f64)] = &[
    (10.30, 0.0),   // ~3.43 V/cell (10.10 V bus @ 0.80 A safe shutdown)
    (10.41, 5.0),   // ~3.47 V/cell
    (10.53, 10.0),  // ~3.51 V/cell (10.35 V bus @ 0.72 A LOW warning)
    (10.73, 20.0),  // ~3.58 V/cell
    (10.93, 30.0),  // ~3.64 V/cell
    (11.11, 40.0),  // ~3.70 V/cell
    (11.35, 50.0),  // ~3.78 V/cell
    (11.54, 60.0),  // ~3.85 V/cell
    (11.75, 70.0),  // ~3.92 V/cell
    (11.99, 80.0),  // ~4.00 V/cell
    (12.14, 90.0),  // ~4.05 V/cell
    (12.31, 100.0), // ~4.10 V/cell (12.23 V standby @ 0.36 A / 12.16 V active @ 0.60 A)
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

/// Inverse of [`estimate_soc_from_ocv`]: map an estimated state-of-charge percentage `[0, 100]`
/// back to its resting 3S open-circuit voltage on `OCV_3S_CURVE`.
pub fn estimate_ocv_from_soc(soc_pct: f64) -> f64 {
    if !soc_pct.is_finite() {
        return OCV_3S_CURVE[0].0;
    }
    let clamped = soc_pct.clamp(0.0, 100.0);
    if clamped <= OCV_3S_CURVE[0].1 {
        return OCV_3S_CURVE[0].0;
    }
    let last = OCV_3S_CURVE[OCV_3S_CURVE.len() - 1];
    if clamped >= last.1 {
        return last.0;
    }
    for win in OCV_3S_CURVE.windows(2) {
        let (v0, s0) = win[0];
        let (v1, s1) = win[1];
        if clamped <= s1 {
            let frac = ((clamped - s0) / (s1 - s0)).clamp(0.0, 1.0);
            return v0 + frac * (v1 - v0);
        }
    }
    last.0
}

const MAX_EVENTS: usize = 200;
const HISTORY_WINDOW_MS: u64 = 120_000;
const HISTORY_SAMPLE_MS: u64 = 1_000;
/// Cap `power.jsonl` at 1 MiB per file with 3 rotated backups (<= 4 MiB total).
const POWER_LOG_MAX_BYTES: u64 = 1024 * 1024;
const POWER_LOG_BACKUPS: usize = 3;
/// Persist hybrid fuel-gauge state at most once per minute (plus on transitions & shutdown).
const STATE_SAVE_INTERVAL_MS: u64 = 60_000;
/// Restore persisted SoC across restarts up to 6 h if terminal voltage still matches within 0.35 V.
const PERSIST_SOC_MAX_AGE_S: u64 = 6 * 3_600;
const PERSIST_SOC_MAX_V_DIFF: f64 = 0.35;
/// Restore active cycle Ah/Wh/duration across quick daemon deploys/restarts (<= 10 min).
const PERSIST_CYCLE_MAX_AGE_S: u64 = 600;
/// Minimum full-start voltage and discharged Wh required before auto-calibrating usable pack Wh.
const CALIBRATION_START_MIN_V: f64 = 12.15;
const CALIBRATION_MIN_DISCHARGE_WH: f64 = 6.0;
const CALIBRATION_LOW_DOD_FRAC: f64 = 0.90;
/// Maximum uncertain (Unknown power + Unknown tether) span before invalidating a resumed calibration window.
const CALIBRATION_MAX_UNCERTAIN_MS: u64 = 60_000;
const MIN_USABLE_PACK_WH: f64 = 8.0;
const MAX_USABLE_PACK_WH: f64 = 40.0;

/// Fresh-telemetry confirmation and grace-period guards for automatic critical safe shutdown.
const CRITICAL_CONFIRM_SAMPLES: u64 = 3;
const CRITICAL_TELEMETRY_STALE_MS: u64 = 5_000;
/// Maximum bounded pause granted to an inferred voltage rise while voltage remains below `CRIT_EXIT_V`.
const CRITICAL_INFERRED_CHARGE_GRACE_MS: u64 = 30_000;
/// Bounded retry delay when host poweroff fails while battery remains critical.
pub const SAFE_SHUTDOWN_RETRY_SECS: u64 = 15;

fn default_usable_pack_wh() -> f64 {
    USABLE_PACK_WH
}

/// Persisted battery fuel-gauge snapshot saved atomically across `moused` restarts.
/// Deliberately excludes `tether_state` so wheel arming always stays safe-by-default on boot.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PersistedPowerState {
    pub version: u32,
    pub saved_unix_s: u64,
    pub soc_pct: f64,
    pub usable_wh: f64,
    pub soc_calibrated: bool,
    pub last_v_volts: f64,
    pub last_state: PowerState,
    pub cycle_wh: f64,
    pub cycle_ah: f64,
    pub cycle_duration_s: u64,
    pub cycle_start_v: f64,
    #[serde(default)]
    pub full_start_anchor: bool,
    #[serde(default)]
    pub calib_eligible: bool,
    #[serde(default)]
    pub calib_discharge_wh: f64,
    #[serde(default)]
    pub calib_start_v: f64,
    #[serde(default)]
    pub charging_estimator_active: bool,
    #[serde(default)]
    pub charge_overpotential_v: f64,
    #[serde(default)]
    pub charge_anchor_v: f64,
    #[serde(default)]
    pub charge_alert_latched: bool,
    #[serde(default)]
    pub charge_alert_latched_soc_pct: Option<f64>,
}

/// Read an optional physical barrel-jack / GPIO tether detection switch value (`"0"` or `"1"`).
/// By default active-high means `"1" => Connected, "0" => Disconnected`; set `active_low = true`
/// when a closed switch pulls the GPIO pin to ground.
pub fn read_tether_gpio(path: &Path, active_low: bool) -> Option<TetherState> {
    let raw = fs::read_to_string(path).ok()?;
    let active = match raw.trim() {
        "1" => true,
        "0" => false,
        _ => return None,
    };
    let connected = if active_low { !active } else { active };
    Some(if connected {
        TetherState::Connected
    } else {
        TetherState::Disconnected
    })
}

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
    PackCalibrated,
    SafeShutdown,
    ChargeTargetReached,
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
            Self::PackCalibrated => "pack_calibrated",
            Self::SafeShutdown => "safe_shutdown",
            Self::ChargeTargetReached => "charge_target_reached",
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
    /// Estimated remaining usable energy (`Wh`) above critical cutoff (`10.30 V` OCV / `10.10 V` bus).
    #[serde(default)]
    pub remaining_wh: f64,
    /// Estimated remaining runtime in minutes to critical cutoff (`0%` / `10.30 V` OCV) at
    /// smoothed INA219 5V-branch load (`None` while charging/full).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub remaining_minutes: Option<f64>,
    /// Estimated remaining usable energy (`Wh`) above `BatteryLevel::Low` (`10.35 V` under load).
    #[serde(default)]
    pub remaining_to_low_wh: f64,
    /// Estimated remaining runtime in minutes until `BatteryLevel::Low` (`10.35 V`, just above
    /// the `10.25 V` motion floor) at smoothed INA219 5V-branch load (`None` while charging/full).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub remaining_to_low_minutes: Option<f64>,
    /// Smoothed INA219 5V DC-DC branch electrical load in watts used for runtime estimation
    /// (excludes direct `DC_IN` wheel motors and gimbal servos).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ema_load_w: Option<f64>,
    /// False while using the initial uncalibrated 3S 18650 curve; flips true after full-pack calibration.
    #[serde(default)]
    pub soc_calibrated: bool,
    /// Usable pack energy capacity in watt-hours (defaults to `USABLE_PACK_WH`, refined on calibration).
    #[serde(default = "default_usable_pack_wh")]
    pub usable_wh: f64,
    /// Countdown in seconds until automatic safe shutdown while sustained at `BatteryLevel::Critical`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub critical_shutdown_in_s: Option<u64>,
    /// Optional target SoC percentage (`50..=100`, default `90`) that triggers the one-shot
    /// per-cycle "ready to unplug" alert while charging.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub charge_alert_soc_pct: Option<f64>,
    /// True once the active charge cycle has crossed `charge_alert_soc_pct` (or reached `Full`).
    #[serde(default)]
    pub charge_alert_reached: bool,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum PendingStateKind {
    AttachFast,
    AttachFastOcv,
    AttachSlope,
    AttachMedium,
    DetachFast,
    DetachFastOcv,
    DetachSlope,
    DetachMedium,
    DischargeFromUnknown,
    DischargeMediumFromUnknown,
}

#[derive(Clone, Copy, Debug)]
struct IdleHistoryPoint {
    mono_ms: u64,
    ema_v: f64,
    ocv_v: f64,
    has_bus_current: bool,
    in_load_transient: bool,
    in_load_decrease_transient: bool,
}

#[derive(Clone, Copy, Debug)]
struct ChargePlateau {
    ema_v: f64,
    ocv_v: f64,
    has_bus_current: bool,
    mono_ms: u64,
    /// When `true`, the detach/operator-clear left this float plateau with only
    /// `SUSTAINED_AWAKE_FLOAT_MARGIN_V` (30 mV) clearance rather than the standard 80 mV drop,
    /// so returning onto the departed plateau itself re-triggers replug protection at >= 30 mV.
    allow_exact_float_return: bool,
}

#[derive(Clone, Copy, Debug)]
struct StandbyWakeRef {
    ema_v: f64,
    ocv_v: f64,
}

#[derive(Clone, Copy, Debug)]
enum StandbyWakeState {
    /// Captured on a settled `standby: true -> false` wake; cannot relax the float OCV floor
    /// until synchronized post-wake telemetry corroborates an actual unplug drop across wake.
    Pending {
        ema_v: f64,
        ocv_v: f64,
        min_inst_ocv_v: Option<f64>,
        wake_mono_ms: u64,
        active_no_drop_since_ms: Option<u64>,
    },
    /// Post-wake active load and synchronized voltage/OCV drop corroborated an unplug from the
    /// pre-wake standby float plateau; remains active until expiry, rebound (against either the
    /// pre-wake reference or the observed filtered/instantaneous post-wake low plateau), gap, or
    /// cycle reset.
    Corroborated {
        ema_v: f64,
        ocv_v: f64,
        min_ocv_v: f64,
        min_inst_ocv_v: f64,
        wake_mono_ms: u64,
    },
}

#[derive(Clone, Copy, Debug)]
struct SettledBaseline {
    ema_v: f64,
    ocv_v: f64,
    has_bus_current: bool,
    p2_mono_ms: u64,
}

#[derive(Clone, Copy, Debug)]
struct SuspectedAttach {
    base_v: f64,
    base_ocv: f64,
    /// Lowest qualifying synchronized 3-sample baseline `(base_v, base_ocv, p2_mono_ms)` from the
    /// onset scan when strictly lower than `(base_v, base_ocv)`, providing both an unbiased OCV
    /// floor for motion retention and a secondary confirmation baseline with its own age.
    settled_base: Option<(f64, f64, u64)>,
    base_has_cur: bool,
    p2_mono_ms: u64,
    from_plateau: bool,
    /// Most recently corroborated elevated `(ema_v, ocv_v)` while synchronized current was valid,
    /// preserving the veto across subsequent IR-only camera steps or brief overflow frames.
    corroborated: Option<(f64, f64)>,
    /// Lowest synchronized OCV that independently satisfied an attachment predicate against the
    /// primary baseline `(base_v, base_ocv)` (never populated or lowered solely by `settled_base`),
    /// preventing secondary-only corroboration from borrowing the primary baseline's older age.
    primary_corroborated_ocv: Option<f64>,
}

impl SuspectedAttach {
    fn settle_base_ocv(self) -> f64 {
        self.settled_base.map_or(self.base_ocv, |(_, ocv, _)| ocv)
    }
}

pub struct PowerTracker {
    snapshot: PowerSnapshot,
    /// Unrounded hybrid coulomb + OCV state-of-charge percentage `[0, 100]`.
    soc_exact_pct: f64,
    /// Estimated charging overpotential (`V_bus - V_ocv >= 0`) anchored on charger attach or
    /// high-voltage boot, tapering smoothly toward `0 V` as terminal voltage reaches CV full.
    charge_overpotential_v: f64,
    /// Terminal voltage anchor recorded alongside `charge_overpotential_v`.
    charge_anchor_v: f64,
    /// Estimator-only carry-over when a warm restart resumes a recent charging session below
    /// `CHARGER_HIGH_V` while keeping `snapshot.state == Unknown` and `tether == boot_unknown`
    /// for motion safety. Cleared immediately on discharge, unplug, or contradictory drop.
    restored_charging_estimator: bool,
    /// Monotonic timestamp when the pre-commit charger-attach SoC freeze began (bounded by
    /// `SOC_ATTACH_FREEZE_MAX_MS`).
    soc_attach_freeze_since_ms: Option<u64>,
    /// Learned or default usable battery energy (`Wh`) from full float to cutoff.
    usable_wh: f64,
    /// True once `usable_wh` has been fitted to a full-to-low discharge cycle.
    soc_calibrated: bool,
    /// True when a clean, uncontaminated full-to-low battery discharge calibration window is open.
    calib_eligible: bool,
    /// Eligible battery-only discharge energy (`Wh`) accumulated during the current calibration window.
    /// Separate from `snapshot.cycle_wh` (which tracks total DC bus electrical load).
    calib_discharge_wh: f64,
    /// Voltage at the start of the active calibration discharge window.
    calib_start_v: f64,
    /// Timestamp when an active calibration window entered an uncertain (`Unknown`+`Unknown`) interval.
    calib_uncertain_since_ms: Option<u64>,
    /// Carried-over cycle duration across a quick daemon restart (`<= 10 min`).
    cycle_duration_offset_s: u64,
    /// Fast voltage EMA (alpha=0.30, matching `idle_current_a`) updated on every frame (moving or
    /// idle) so IR-compensated OCV has zero phase lag during motor sag and post-motion settling.
    fast_ema_v: f64,
    /// Smoothed voltage updated strictly during settled idle periods (immune to motor load sag).
    idle_ema_v: f64,
    /// Load-compensated settled idle OCV (`idle_ema_v + I * R_int`).
    idle_ocv_v: f64,
    /// Peak settled idle voltage observed during the current cycle (used to reject tiny ripples).
    cycle_peak_v: f64,
    /// Peak load-compensated settled idle OCV observed during the current cycle.
    cycle_peak_ocv_v: f64,
    /// Sustained 3-sample paired `(ema_v, ocv_v, mono_ms)` peak for the current cycle, immune to
    /// brief <1 s spikes and split-timestamp raw/OCV combinations.
    sustained_peak: Option<(f64, f64, u64)>,
    /// Most recent settled paired `(ema_v, ocv_v, has_bus_current, mono_ms)` plateau in the 3S
    /// float/CV band (`>= FLOAT_CHARGE_MIN_V`). Preserves current validity so an overflowed float
    /// plateau prevents fallback to an older CV reference without manufacturing fake OCV decline.
    latest_float_plateau: Option<ChargePlateau>,
    /// True while `moused` has explicitly entered low-power standby (USB VBUS gated off).
    low_power_standby: bool,
    /// Monotonic timestamp when `moused` entered the current low-power standby period, so a
    /// brief standby blip cannot borrow prior active-mode history to arm standby-wake relaxation.
    low_power_standby_since_ms: Option<u64>,
    /// Monotonic timestamp since which the rover has been continuously awake under active bus
    /// load (`>= STANDBY_ACTIVE_LOAD_MIN_A`) with unbroken fresh current telemetry.
    active_awake_since_ms: Option<u64>,
    /// Two-phase standby-wake unplug tracker (`Pending` -> `Corroborated`) captured strictly on a
    /// settled `true -> false` standby wake transition with fresh synchronized current.
    standby_wake: Option<StandbyWakeState>,
    /// Most recent settled charging plateau (tracks float plateaus `>= 12.12 V`, small sub-float
    /// dips, and IR-compensated load dips) used to record `prior_charge_plateau` on detach/clear.
    latest_charging_plateau: Option<ChargePlateau>,
    /// Most recent 3-sample settled idle baseline for the current cycle, retained across
    /// multi-second telemetry outages so a jump across a >30 s outage vetoes on recovery.
    last_settled_baseline: Option<SettledBaseline>,
    /// Pre-outage settled baseline carried across recovery `(baseline, recovery_mono_ms)` until
    /// fresh post-recovery telemetry settles near baseline or attachment resolves.
    post_gap_baseline: Option<(SettledBaseline, u64)>,
    /// Pre-motion settled baseline preserved across sustained driving and post-motion settling
    /// until three fresh post-motion settled idle samples exist (prevents post-drive blind spots).
    pre_motion_baseline: Option<SettledBaseline>,
    /// Monotonic timestamp of the most recent non-idle wheel telemetry frame.
    last_motion_ms: Option<u64>,
    /// Minimum synchronized idle current (amps) observed during the active charging cycle so
    /// load-compensated 3S float protection (`FLOAT_CHARGE_MIN_V + I_idle * R_int`) adapts to
    /// the rover's actual idle draw without trapping genuine unplugs below 12.12 V.
    cycle_min_idle_current_a: Option<f64>,
    /// Flatness tracker `(min_v, max_v, since_mono_ms)` on raw `v_volts` inside the 3S float band
    /// (`>= FLOAT_CHARGE_MIN_V`) to distinguish crisp settled float plateaus from unplug ramps.
    float_flat: Option<(f64, f64, u64)>,
    /// Sliding 800 ms `(mono_ms, idle_ema_v)` window inside the 3S float band to recognize
    /// ADC-rippled float plateaus while rejecting continuous gradual unplug ramps.
    float_ema_window: VecDeque<(u64, f64)>,
    /// Recently departed charging plateau so returning to the same charger OCV/voltage plateau
    /// after a quiet or mild unplug (even under camera load) re-latches cleanly.
    prior_charge_plateau: Option<ChargePlateau>,
    /// Active suspected charger attachment baseline; immediately vetoes motion across brief
    /// INA219 dropouts or camera load steps while enforcing `SHORT_JUMP_MIN_AGE_MS` for commit.
    attach_suspected_baseline: Option<SuspectedAttach>,
    /// Monotonic integrated INA219 5V-branch watt-hours since boot (used for medium-term float proof).
    cumulative_bus_wh: f64,
    /// Slow rolling baseline of INA219 electrical bus load (watts) to spot step load changes.
    load_baseline_w: Option<f64>,
    /// Previous measured INA219 bus current (amps) to detect load steps even without `power_w`.
    prev_current_a: Option<f64>,
    /// Validated INA219 current from the most recent telemetry frame (for zero-lag same-frame OCV).
    last_frame_current_a: Option<f64>,
    /// Monotonic timestamp of the most recent valid finite INA219 current sample.
    last_valid_current_ms: Option<u64>,
    /// Start timestamp of the current continuous streak of valid INA219 current frames (cleared on
    /// missing/overflowed current or telemetry gap).
    valid_current_since_ms: Option<u64>,
    /// True once any valid measured INA219 current sample has been observed.
    ever_saw_bus_current: bool,
    /// Smoothed INA219 bus load (watts) for steady runtime estimation (~30 s time constant).
    ema_load_w: Option<f64>,
    /// Smoothed INA219 bus current (amps) for steady SoC / runtime compensation.
    ema_current_a: Option<f64>,
    /// Fast-matched INA219 bus current EMA (alpha=0.30, matching `idle_ema_v`) so IR-compensated
    /// `idle_ocv_v` has zero phase lag across sudden electrical load steps.
    idle_current_a: Option<f64>,
    /// Consecutive telemetry ticks containing a valid finite INA219 current measurement.
    synced_current_streak: u32,
    /// Monotonic timestamp of the most recent measured electrical load step (increase or decrease).
    last_load_step_ms: Option<u64>,
    /// Monotonic timestamp of the most recent measured load decrease (the only step direction that
    /// can mimic an upward charger attachment via IR voltage rebound).
    last_load_decrease_ms: Option<u64>,
    /// Monotonic timestamp of the most recent unexpected INA219 loss/overflow (blocks raw detach
    /// fallback and operator clear without suppressing conservative upward attachment vetoes).
    last_current_loss_ms: Option<u64>,
    /// Monotonic timestamp of the most recent unexpected INA219 loss/overflow while on charger;
    /// forces conservative replug fallback on any older `latest_charging_plateau` until fresh
    /// synchronized current recovers for >= 300 ms.
    last_charging_current_loss_ms: Option<u64>,
    /// Lowest synchronized charging OCV observed while invalidating a higher `latest_charging_plateau`
    /// so conservative stale-replug fallback stays bounded even when the prior plateau's raw
    /// voltage exceeded the newly observed loaded charging OCV.
    stale_replug_ocv_cap_v: Option<f64>,
    /// Monotonic timestamp until which downward raw-voltage detach inference is paused after a load step.
    load_transient_until_ms: u64,
    /// Monotonic timestamp until which upward raw-voltage attach inference is paused after a load decrease.
    load_decrease_transient_until_ms: u64,
    /// True once non-idle wheel motion has been observed (arms 3 s post-motor settle blanking).
    ever_moved: bool,
    /// Sustained transition debounce `(kind, first_seen_mono_ms, consecutive_samples)`.
    pending_transition: Option<(PendingStateKind, u64, u32)>,
    /// 1 Hz rolling idle voltage/OCV history over the last 120 seconds (idle samples only).
    idle_history: VecDeque<IdleHistoryPoint>,
    last_history_ms: Option<u64>,
    /// Two most recent distinct settled idle observations (updated at the end of each settled-idle
    /// tick), so a rapid replug arriving before the next 1 Hz `idle_history` sample—or on the very
    /// next frame after a 1 Hz sample—still forms a 3-sample settled trailing window.
    last_idle_point: Option<IdleHistoryPoint>,
    prev_idle_point: Option<IdleHistoryPoint>,
    /// 0.1 Hz rolling `(mono_ms, idle_ocv_v, cumulative_bus_wh)` history over the last 15 minutes.
    medium_history: VecDeque<(u64, f64, f64)>,
    last_medium_history_ms: Option<u64>,
    idle_since_ms: Option<u64>,
    full_since_ms: Option<u64>,
    pending_level: Option<(BatteryLevel, u64)>,
    cycle_started_ms: u64,
    prev_sample_ms: Option<u64>,
    events: VecDeque<PowerEvent>,
    event_counts: [u64; 11],
    charge_alert_soc_pct: Option<f64>,
    charge_alert_latched: bool,
    charge_alert_latched_soc_pct: Option<f64>,
    log_path: Option<PathBuf>,
    state_path: Option<PathBuf>,
    last_state_save_ms: Option<u64>,
    critical_shutdown_secs: u64,
    critical_since_ms: Option<u64>,
    critical_samples: u64,
    critical_grace_started_ms: Option<u64>,
    critical_grace_used_ms: u64,
    shutdown_triggered: bool,
    shutdown_retry_after_ms: Option<u64>,
}

impl Default for PowerTracker {
    fn default() -> Self {
        Self::new(None)
    }
}

impl PowerTracker {
    pub fn new(log_path: Option<PathBuf>) -> Self {
        Self::with_config(log_path, None, 0)
    }

    pub fn with_config(
        log_path: Option<PathBuf>,
        state_path: Option<PathBuf>,
        critical_shutdown_secs: u64,
    ) -> Self {
        Self {
            snapshot: PowerSnapshot {
                tether_state: TetherState::Unknown,
                tether_source: "boot_unknown".to_owned(),
                usable_wh: USABLE_PACK_WH,
                charge_alert_soc_pct: Some(DEFAULT_CHARGE_ALERT_SOC_PCT),
                charge_alert_reached: false,
                ..PowerSnapshot::default()
            },
            soc_exact_pct: 0.0,
            charge_overpotential_v: 0.0,
            charge_anchor_v: 0.0,
            restored_charging_estimator: false,
            soc_attach_freeze_since_ms: None,
            usable_wh: USABLE_PACK_WH,
            soc_calibrated: false,
            calib_eligible: false,
            calib_discharge_wh: 0.0,
            calib_start_v: 0.0,
            calib_uncertain_since_ms: None,
            cycle_duration_offset_s: 0,
            fast_ema_v: 0.0,
            idle_ema_v: 0.0,
            idle_ocv_v: 0.0,
            cycle_peak_v: 0.0,
            cycle_peak_ocv_v: 0.0,
            sustained_peak: None,
            latest_float_plateau: None,
            low_power_standby: false,
            low_power_standby_since_ms: None,
            active_awake_since_ms: None,
            standby_wake: None,
            latest_charging_plateau: None,
            last_settled_baseline: None,
            post_gap_baseline: None,
            pre_motion_baseline: None,
            last_motion_ms: None,
            cycle_min_idle_current_a: None,
            float_flat: None,
            float_ema_window: VecDeque::with_capacity(32),
            prior_charge_plateau: None,
            attach_suspected_baseline: None,
            cumulative_bus_wh: 0.0,
            load_baseline_w: None,
            prev_current_a: None,
            last_frame_current_a: None,
            last_valid_current_ms: None,
            valid_current_since_ms: None,
            ever_saw_bus_current: false,
            ema_load_w: None,
            ema_current_a: None,
            idle_current_a: None,
            synced_current_streak: 0,
            last_load_step_ms: None,
            last_load_decrease_ms: None,
            last_current_loss_ms: None,
            last_charging_current_loss_ms: None,
            stale_replug_ocv_cap_v: None,
            load_transient_until_ms: 0,
            load_decrease_transient_until_ms: 0,
            ever_moved: false,
            pending_transition: None,
            idle_history: VecDeque::with_capacity(128),
            last_history_ms: None,
            last_idle_point: None,
            prev_idle_point: None,
            medium_history: VecDeque::with_capacity(96),
            last_medium_history_ms: None,
            idle_since_ms: None,
            full_since_ms: None,
            pending_level: None,
            cycle_started_ms: 0,
            prev_sample_ms: None,
            events: VecDeque::with_capacity(MAX_EVENTS),
            event_counts: [0; 11],
            charge_alert_soc_pct: Some(DEFAULT_CHARGE_ALERT_SOC_PCT),
            charge_alert_latched: false,
            charge_alert_latched_soc_pct: None,
            log_path,
            state_path,
            last_state_save_ms: None,
            critical_shutdown_secs,
            critical_since_ms: None,
            critical_samples: 0,
            critical_grace_started_ms: None,
            critical_grace_used_ms: 0,
            shutdown_triggered: false,
            shutdown_retry_after_ms: None,
        }
    }

    pub fn snapshot(&self) -> PowerSnapshot {
        self.snapshot.clone()
    }

    pub fn is_safe_shutdown_triggered(&self) -> bool {
        self.shutdown_triggered
    }

    pub fn events(&self) -> Vec<PowerEvent> {
        self.events.iter().cloned().collect()
    }

    pub fn set_charge_alert_soc_pct(&mut self, pct: Option<f64>) {
        let validated = pct
            .filter(|v| v.is_finite())
            .map(|v| v.clamp(MIN_CHARGE_ALERT_SOC_PCT, MAX_CHARGE_ALERT_SOC_PCT));
        self.charge_alert_soc_pct = validated;
        self.snapshot.charge_alert_soc_pct = validated;
        if validated.is_none_or(|target| {
            self.snapshot.state != PowerState::Full
                && self.snapshot.soc_pct < target
                && self
                    .charge_alert_latched_soc_pct
                    .is_none_or(|saved| saved + 1e-6 < target)
        }) {
            self.charge_alert_latched = false;
            self.charge_alert_latched_soc_pct = None;
        }
        self.snapshot.charge_alert_reached = self.charge_alert_latched
            && (self.snapshot.state.is_on_charger() || self.restored_charging_estimator);
    }

    pub fn event_counts(&self) -> [(PowerEventKind, u64); 11] {
        [
            (PowerEventKind::Boot, self.event_counts[0]),
            (PowerEventKind::ChargerAttached, self.event_counts[1]),
            (PowerEventKind::ChargerDetached, self.event_counts[2]),
            (PowerEventKind::ChargeFull, self.event_counts[3]),
            (PowerEventKind::BatteryLow, self.event_counts[4]),
            (PowerEventKind::BatteryCritical, self.event_counts[5]),
            (PowerEventKind::BatteryRecovered, self.event_counts[6]),
            (PowerEventKind::TetherChanged, self.event_counts[7]),
            (PowerEventKind::PackCalibrated, self.event_counts[8]),
            (PowerEventKind::SafeShutdown, self.event_counts[9]),
            (PowerEventKind::ChargeTargetReached, self.event_counts[10]),
        ]
    }

    /// Persist the current hybrid fuel-gauge state atomically to `state_path` (if configured).
    pub fn save_state(&mut self) {
        if let Some((path, state)) = self.prepare_state_save()
            && write_json_atomic(&path, &state).is_ok()
        {
            self.last_state_save_ms = Some(self.snapshot.last_mono_ms);
        }
    }

    fn prepare_state_save(&self) -> Option<(PathBuf, PersistedPowerState)> {
        let path = self.state_path.clone()?;
        if self.snapshot.samples == 0 {
            return None;
        }
        let charging_estimator_active =
            self.snapshot.state.is_on_charger() || self.restored_charging_estimator;
        Some((
            path,
            PersistedPowerState {
                version: 3,
                saved_unix_s: self.snapshot.last_unix_s,
                soc_pct: (self.soc_exact_pct * 100.0).round() / 100.0,
                usable_wh: (self.usable_wh * 100.0).round() / 100.0,
                soc_calibrated: self.soc_calibrated,
                last_v_volts: self.snapshot.ema_v,
                last_state: self.snapshot.state,
                cycle_wh: self.snapshot.cycle_wh,
                cycle_ah: self.snapshot.cycle_ah,
                cycle_duration_s: self.snapshot.cycle_duration_s,
                cycle_start_v: self.snapshot.cycle_start_v,
                full_start_anchor: self.calib_eligible,
                calib_eligible: self.calib_eligible,
                calib_discharge_wh: self.calib_discharge_wh,
                calib_start_v: self.calib_start_v,
                charging_estimator_active,
                charge_overpotential_v: if charging_estimator_active {
                    (self.charge_overpotential_v * 1000.0).round() / 1000.0
                } else {
                    0.0
                },
                charge_anchor_v: if charging_estimator_active {
                    (self.charge_anchor_v * 1000.0).round() / 1000.0
                } else {
                    0.0
                },
                charge_alert_latched: charging_estimator_active && self.charge_alert_latched,
                charge_alert_latched_soc_pct: if charging_estimator_active
                    && self.charge_alert_latched
                {
                    self.charge_alert_latched_soc_pct
                } else {
                    None
                },
            },
        ))
    }

    fn has_gpio_disconnected(&self) -> bool {
        self.snapshot.tether_source == "gpio_switch"
            && self.snapshot.tether_state == TetherState::Disconnected
    }

    fn invalidate_calibration(&mut self) {
        self.calib_eligible = false;
        self.calib_discharge_wh = 0.0;
        self.calib_start_v = 0.0;
        self.calib_uncertain_since_ms = None;
    }

    fn start_calibration_window(&mut self, start_v: f64) {
        self.calib_eligible = true;
        self.calib_discharge_wh = 0.0;
        self.calib_start_v = start_v;
        self.calib_uncertain_since_ms = None;
    }

    /// Record an operator-initiated clean host poweroff and flush persisted battery state.
    pub fn record_operator_shutdown(
        &mut self,
        mono_ms: u64,
        unix_s: u64,
        reason: &str,
    ) -> PowerEvent {
        let (ev, pending) = self.record_operator_shutdown_deferred(mono_ms, unix_s, reason);
        pending.flush();
        ev
    }

    /// Record an operator-initiated clean host poweroff in memory and return disk writes
    /// so latency-sensitive callers can flush them outside the hub mutex.
    pub fn record_operator_shutdown_deferred(
        &mut self,
        mono_ms: u64,
        unix_s: u64,
        reason: &str,
    ) -> (PowerEvent, PendingPowerIo) {
        let mut pending = PendingPowerIo::default();
        if let Some(save) = self.prepare_state_save() {
            self.last_state_save_ms = Some(self.snapshot.last_mono_ms);
            pending.state_write = Some(save);
        }
        let mut emitted = Vec::new();
        self.push_event_inner(
            &mut emitted,
            PowerEvent {
                unix_s,
                mono_ms,
                kind: PowerEventKind::SafeShutdown,
                v_volts: self.snapshot.ema_v,
                prev_v_volts: None,
                detail: format!(
                    "operator shutdown requested ({reason}) at {:.2} V ({:.0}%)",
                    self.snapshot.ema_v, self.snapshot.soc_pct
                ),
            },
            Some(&mut pending),
        );
        (emitted.into_iter().next().expect("event pushed"), pending)
    }

    /// Record a failed operator-initiated host poweroff attempt.
    pub fn record_operator_shutdown_failed(
        &mut self,
        mono_ms: u64,
        unix_s: u64,
        err: &str,
    ) -> PowerEvent {
        let mut emitted = Vec::new();
        self.push_event(
            &mut emitted,
            PowerEvent {
                unix_s,
                mono_ms,
                kind: PowerEventKind::SafeShutdown,
                v_volts: self.snapshot.ema_v,
                prev_v_volts: None,
                detail: format!("operator shutdown failed ({err})"),
            },
        );
        emitted.into_iter().next().expect("event pushed")
    }

    /// Record a failed host poweroff attempt so safe shutdown retries after a bounded delay
    /// while critical battery conditions remain active (instead of latching permanently at 0 s).
    pub fn report_safe_shutdown_failed(
        &mut self,
        mono_ms: u64,
        unix_s: u64,
        err: &str,
    ) -> PowerEvent {
        self.shutdown_triggered = false;
        self.shutdown_retry_after_ms =
            Some(mono_ms.saturating_add(SAFE_SHUTDOWN_RETRY_SECS * 1000));
        self.snapshot.critical_shutdown_in_s = Some(SAFE_SHUTDOWN_RETRY_SECS);
        let mut emitted = Vec::new();
        self.push_event(
            &mut emitted,
            PowerEvent {
                unix_s,
                mono_ms,
                kind: PowerEventKind::SafeShutdown,
                v_volts: self.snapshot.ema_v,
                prev_v_volts: None,
                detail: format!(
                    "safe poweroff failed ({err}); retrying in {SAFE_SHUTDOWN_RETRY_SECS}s while critical"
                ),
            },
        );
        emitted.into_iter().next().expect("event pushed")
    }

    /// Check whether sustained, freshly confirmed `BatteryLevel::Critical` has reached
    /// `critical_shutdown_secs`. Telemetry silence alone never triggers shutdown.
    pub fn poll_safe_shutdown(&mut self, mono_ms: u64, unix_s: u64) -> Option<PowerEvent> {
        if self.critical_shutdown_secs == 0 || self.shutdown_triggered {
            return None;
        }
        if self.snapshot.level != BatteryLevel::Critical
            || self.critical_samples < CRITICAL_CONFIRM_SAMPLES
        {
            self.snapshot.critical_shutdown_in_s = None;
            return None;
        }
        // Separate loss of telemetry from confirmed sustained critical voltage.
        if mono_ms.saturating_sub(self.snapshot.last_mono_ms) > CRITICAL_TELEMETRY_STALE_MS {
            self.snapshot.critical_shutdown_in_s = None;
            return None;
        }
        // Respect bounded retry delay after a failed host poweroff attempt.
        if let Some(retry_at) = self.shutdown_retry_after_ms {
            if mono_ms < retry_at {
                let rem_s = retry_at.saturating_sub(mono_ms).div_ceil(1000);
                self.snapshot.critical_shutdown_in_s = Some(rem_s);
                return None;
            }
            self.shutdown_retry_after_ms = None;
            self.shutdown_triggered = true;
            self.snapshot.critical_shutdown_in_s = Some(0);
            self.save_state();
            let mut emitted = Vec::new();
            self.push_event(
                &mut emitted,
                PowerEvent {
                    unix_s,
                    mono_ms,
                    kind: PowerEventKind::SafeShutdown,
                    v_volts: self.snapshot.ema_v,
                    prev_v_volts: None,
                    detail: format!(
                        "retrying safe shutdown at sustained critical {:.2} V ({:.0}%)",
                        self.snapshot.ema_v, self.snapshot.soc_pct
                    ),
                },
            );
            return emitted.into_iter().next();
        }
        let since = self.critical_since_ms?;
        let grace_ms = self.active_critical_grace_ms(mono_ms);
        let in_grace = self.is_in_critical_grace(mono_ms);
        let effective_ms = mono_ms.saturating_sub(since).saturating_sub(grace_ms);
        let elapsed_s = effective_ms / 1000;
        let rem_s = self.critical_shutdown_secs.saturating_sub(elapsed_s);
        self.snapshot.critical_shutdown_in_s = Some(rem_s);
        if in_grace || elapsed_s < self.critical_shutdown_secs {
            return None;
        }
        self.shutdown_triggered = true;
        self.snapshot.critical_shutdown_in_s = Some(0);
        self.save_state();
        let mut emitted = Vec::new();
        self.push_event(
            &mut emitted,
            PowerEvent {
                unix_s,
                mono_ms,
                kind: PowerEventKind::SafeShutdown,
                v_volts: self.snapshot.ema_v,
                prev_v_volts: None,
                detail: format!(
                    "sustained critical {:.2} V ({:.0}%) for {}s -> initiating safe shutdown",
                    self.snapshot.ema_v, self.snapshot.soc_pct, elapsed_s
                ),
            },
        );
        emitted.into_iter().next()
    }

    fn active_critical_grace_ms(&self, mono_ms: u64) -> u64 {
        let current = self
            .critical_grace_started_ms
            .map_or(0, |t0| mono_ms.saturating_sub(t0));
        self.critical_grace_used_ms
            .saturating_add(current)
            .min(CRITICAL_INFERRED_CHARGE_GRACE_MS)
    }

    fn is_in_critical_grace(&self, mono_ms: u64) -> bool {
        self.critical_grace_started_ms.is_some()
            && self.active_critical_grace_ms(mono_ms) < CRITICAL_INFERRED_CHARGE_GRACE_MS
    }

    pub fn latest_event(&self) -> Option<&PowerEvent> {
        self.events.back()
    }

    fn has_fresh_bus_current(&self) -> bool {
        self.idle_current_a.is_some() && self.synced_current_streak >= SYNCED_CURRENT_MIN_STREAK
    }

    fn current_for_ocv(&self) -> f64 {
        if self.has_fresh_bus_current() {
            self.idle_current_a.unwrap_or(0.0)
        } else {
            self.effective_current_a()
        }
    }

    /// Notify the tracker when `moused` enters or exits low-power standby (USB VBUS gated off).
    /// Must be called on the daemon's monotonic clock right before ingesting the next telemetry
    /// frame so a `true -> false` wake captures the exact final pre-wake standby state.
    pub fn set_low_power_standby(&mut self, active: bool, mono_ms: u64) {
        if active == self.low_power_standby {
            return;
        }
        self.low_power_standby = active;
        self.standby_wake = None;
        self.active_awake_since_ms = None;
        if active {
            self.low_power_standby_since_ms = Some(mono_ms);
            return;
        }
        let Some(standby_since_ms) = self.low_power_standby_since_ms.take() else {
            return;
        };
        // Only capture a `Pending` standby-wake candidate when waking from a genuinely settled,
        // non-tapering, fresh-current, non-CV float plateau at low standby current (< 0.44 A).
        if self.snapshot.samples == 0
            || !self.snapshot.state.is_on_charger()
            || mono_ms.saturating_sub(self.snapshot.last_mono_ms) > TELEMETRY_GAP_RESET_MS
            || !self.has_fresh_bus_current()
            || self.snapshot.dv_dt_v_per_min < -0.02 - V_EPS
            || self.snapshot.dv_dt_v_per_min > 0.04 + V_EPS
        {
            return;
        }
        let Some(inst_cur) = self.last_frame_current_a else {
            return;
        };
        let Some(idle_cur) = self.idle_current_a else {
            return;
        };
        let max_standby_i = STANDBY_ACTIVE_LOAD_MIN_A;
        if inst_cur >= max_standby_i || idle_cur >= max_standby_i {
            return;
        }
        if self.snapshot.v_volts > STANDBY_FLOAT_MAX_V + V_EPS
            || self.idle_ema_v > STANDBY_FLOAT_MAX_V + V_EPS
            || self.snapshot.v_volts < FLOAT_CHARGE_MIN_V - V_EPS
            || self.idle_ema_v < FLOAT_CHARGE_MIN_V - V_EPS
        {
            return;
        }
        if self
            .latest_float_plateau
            .is_some_and(|p| !p.has_bus_current)
        {
            return;
        }
        let hlen = self.idle_history.len();
        if hlen < SUSTAINED_BASELINE_SAMPLES {
            return;
        }
        let tail = [
            self.idle_history[hlen - 3],
            self.idle_history[hlen - 2],
            self.idle_history[hlen - 1],
        ];
        if tail[0].mono_ms < standby_since_ms
            || mono_ms.saturating_sub(tail[2].mono_ms) > TELEMETRY_GAP_RESET_MS
            || tail[2].mono_ms.saturating_sub(tail[0].mono_ms) > SUSTAINED_BASELINE_MAX_SPAN_MS
        {
            return;
        }
        let max_tail_ir = max_standby_i * PACK_R_INT_OHM + V_EPS;
        let tail_clean = tail.iter().all(|p| {
            p.has_bus_current
                && !p.in_load_transient
                && p.ema_v >= FLOAT_CHARGE_MIN_V - V_EPS
                && p.ema_v <= STANDBY_FLOAT_MAX_V + V_EPS
                && (p.ocv_v - p.ema_v) <= max_tail_ir
        });
        if !tail_clean {
            return;
        }
        let inst_ocv = self.snapshot.v_volts + inst_cur * PACK_R_INT_OHM;
        let mut tail_min_v = self.idle_ema_v.min(self.snapshot.v_volts);
        let mut tail_max_v = self.idle_ema_v.max(self.snapshot.v_volts);
        let mut tail_min_ocv = self.idle_ocv_v.min(inst_ocv);
        let mut tail_max_ocv = self.idle_ocv_v.max(inst_ocv);
        for p in &tail {
            tail_min_v = tail_min_v.min(p.ema_v);
            tail_max_v = tail_max_v.max(p.ema_v);
            tail_min_ocv = tail_min_ocv.min(p.ocv_v);
            tail_max_ocv = tail_max_ocv.max(p.ocv_v);
        }
        // Require the final 2–3 s tail plus live frame to be tightly flat (rejects a charger
        // stepping down right before wake or waking mid-taper).
        if tail_max_v - tail_min_v > 0.015 + V_EPS || tail_max_ocv - tail_min_ocv > 0.015 + V_EPS {
            return;
        }
        // Also verify the last 10 s of pre-wake idle history stayed inside the non-CV float band
        // without tapering downward (rejects waking midway through a 10–60 s CV-to-float ramp).
        let mut win_min_v = tail_min_v;
        let mut win_max_v = tail_max_v;
        let mut win_min_ocv = tail_min_ocv;
        let mut win_max_ocv = tail_max_ocv;
        for p in self.idle_history.iter().rev() {
            if mono_ms.saturating_sub(p.mono_ms) > STANDBY_PREWAKE_FLAT_WINDOW_MS {
                break;
            }
            if p.in_load_transient
                || p.ema_v < FLOAT_CHARGE_MIN_V - V_EPS
                || p.ema_v > STANDBY_FLOAT_MAX_V + V_EPS
            {
                return;
            }
            win_min_v = win_min_v.min(p.ema_v);
            win_max_v = win_max_v.max(p.ema_v);
            if p.has_bus_current {
                win_min_ocv = win_min_ocv.min(p.ocv_v);
                win_max_ocv = win_max_ocv.max(p.ocv_v);
            }
        }
        if win_max_v - win_min_v > 0.020 + V_EPS || win_max_ocv - win_min_ocv > 0.020 + V_EPS {
            return;
        }
        let mut ref_v = tail_min_v;
        let mut ref_ocv = tail_min_ocv;
        if let Some(plat) = self.latest_float_plateau {
            ref_v = ref_v.min(plat.ema_v);
            ref_ocv = ref_ocv.min(plat.ocv_v);
        }
        self.standby_wake = Some(StandbyWakeState::Pending {
            ema_v: ref_v,
            ocv_v: ref_ocv,
            min_inst_ocv_v: None,
            wake_mono_ms: mono_ms,
            active_no_drop_since_ms: None,
        });
    }

    /// Advance or invalidate the two-phase standby-wake state on each settled idle telemetry tick.
    /// A `Pending` candidate must corroborate an active-load unplug drop within
    /// `STANDBY_WAKE_QUALIFY_MS` and is invalidated immediately if active wake completes with only
    /// IR sag, if synchronized current is lost, if instantaneous OCV rebounds >= 40 mV from an
    /// already-observed qualifying low, or if voltage enters CV. A `Corroborated` candidate stays
    /// active up to `STANDBY_WAKE_GRACE_MS` unless voltage/OCV rebound (against the pre-wake ref
    /// or the observed filtered/instantaneous low), telemetry continuity breaks, or valid current
    /// is absent for longer than `TELEMETRY_GAP_RESET_MS`.
    fn update_standby_wake_state(
        &mut self,
        mono_ms: u64,
        v_volts: f64,
        has_cur_now: bool,
        prev_valid_current_ms: Option<u64>,
    ) {
        let Some(state) = self.standby_wake else {
            return;
        };
        if !self.snapshot.state.is_on_charger()
            || self.low_power_standby
            || v_volts >= CHARGER_HIGH_V - V_EPS
            || self.idle_ema_v >= CHARGER_HIGH_V - V_EPS
            || self
                .latest_float_plateau
                .is_some_and(|p| !p.has_bus_current)
        {
            self.standby_wake = None;
            return;
        }
        let active_min_i = STANDBY_ACTIVE_LOAD_MIN_A;
        let active_floor = ACTIVE_FLOAT_MIN_OCV_V;
        match state {
            StandbyWakeState::Pending {
                mut ema_v,
                mut ocv_v,
                mut min_inst_ocv_v,
                wake_mono_ms,
                mut active_no_drop_since_ms,
            } => {
                if mono_ms.saturating_sub(wake_mono_ms) > STANDBY_WAKE_QUALIFY_MS || !has_cur_now {
                    self.standby_wake = None;
                    return;
                }
                let (Some(inst_cur), Some(idle_cur)) =
                    (self.last_frame_current_a, self.idle_current_a)
                else {
                    self.standby_wake = None;
                    return;
                };
                let inst_ocv = v_volts + inst_cur * PACK_R_INT_OHM;
                // Once `Pending` has observed a qualifying instantaneous low, reject any >= 40 mV
                // synchronized compensated rebound or any raw return into the float band
                // (>= 12.12 V) BEFORE promotion or pre-load updates.
                if let Some(min_inst) = min_inst_ocv_v
                    && (inst_ocv - min_inst >= 0.04 - V_EPS
                        || v_volts >= FLOAT_CHARGE_MIN_V - V_EPS)
                {
                    self.standby_wake = None;
                    return;
                }
                // Evaluate any previously latched active-load pure-IR timer BEFORE allowing
                // promotion or pre-load updates so EMA lag cannot extend the qualification limit
                // past `STANDBY_WAKE_IR_INVALIDATE_MS`.
                if let Some(since) = active_no_drop_since_ms
                    && mono_ms.saturating_sub(since) >= STANDBY_WAKE_IR_INVALIDATE_MS
                {
                    self.standby_wake = None;
                    return;
                }
                // Track downward synchronized pre-load voltage and OCV whenever instantaneous
                // current is still below the active load threshold — even if partial wake load
                // (e.g. 0.39–0.43 A) pulls terminal voltage below 12.12 V — so a pre-load charger
                // step-down followed by pure-IR FPV load cannot borrow the pre-wake reference.
                if inst_cur < active_min_i {
                    ema_v = ema_v.min(self.idle_ema_v.min(v_volts));
                    ocv_v = ocv_v.min(self.idle_ocv_v.min(inst_ocv));
                    self.standby_wake = Some(StandbyWakeState::Pending {
                        ema_v,
                        ocv_v,
                        min_inst_ocv_v,
                        wake_mono_ms,
                        active_no_drop_since_ms,
                    });
                    return;
                }
                // Latch the sticky invalidation timer from the first synchronized instantaneous
                // active-current frame lacking complete instantaneous unplug evidence (no dead
                // zone between partial compensated drops and full 80 mV / active-floor drops),
                // while keeping filtered current required for promotion.
                let inst_qualifies = v_volts < FLOAT_CHARGE_MIN_V - V_EPS
                    && inst_ocv < active_floor - V_EPS
                    && ema_v - v_volts >= DETACH_MIN_DROP_FROM_PEAK_V - V_EPS
                    && ocv_v - inst_ocv >= DETACH_MIN_DROP_FROM_PEAK_V - V_EPS;
                if inst_cur >= active_min_i && !inst_qualifies {
                    let since = *active_no_drop_since_ms.get_or_insert(mono_ms);
                    if mono_ms.saturating_sub(since) >= STANDBY_WAKE_IR_INVALIDATE_MS {
                        self.standby_wake = None;
                        return;
                    }
                } else if inst_qualifies {
                    min_inst_ocv_v = Some(min_inst_ocv_v.map_or(inst_ocv, |m| m.min(inst_ocv)));
                }
                let active_load =
                    idle_cur >= active_min_i - CURRENT_EMA_EPS && inst_cur >= active_min_i;
                let corroborated_drop = active_load
                    && inst_qualifies
                    && self.idle_ema_v < FLOAT_CHARGE_MIN_V - V_EPS
                    && self.idle_ocv_v < active_floor - V_EPS
                    && ema_v - self.idle_ema_v >= DETACH_MIN_DROP_FROM_PEAK_V - V_EPS
                    && ocv_v - self.idle_ocv_v >= DETACH_MIN_DROP_FROM_PEAK_V - V_EPS;
                if corroborated_drop {
                    self.standby_wake = Some(StandbyWakeState::Corroborated {
                        ema_v,
                        ocv_v,
                        min_ocv_v: self.idle_ocv_v,
                        min_inst_ocv_v: min_inst_ocv_v.unwrap_or(inst_ocv),
                        wake_mono_ms,
                    });
                    return;
                }
                self.standby_wake = Some(StandbyWakeState::Pending {
                    ema_v,
                    ocv_v,
                    min_inst_ocv_v,
                    wake_mono_ms,
                    active_no_drop_since_ms,
                });
            }
            StandbyWakeState::Corroborated {
                ema_v,
                ocv_v,
                mut min_ocv_v,
                mut min_inst_ocv_v,
                wake_mono_ms,
            } => {
                let current_stale = prev_valid_current_ms
                    .is_none_or(|ts| mono_ms.saturating_sub(ts) > TELEMETRY_GAP_RESET_MS);
                let ref_rebounded = v_volts >= FLOAT_CHARGE_MIN_V - V_EPS
                    || self.idle_ema_v >= FLOAT_CHARGE_MIN_V - V_EPS
                    || (has_cur_now && ocv_v - self.idle_ocv_v < 0.04 - V_EPS)
                    || self
                        .last_frame_current_a
                        .is_some_and(|ic| ocv_v - (v_volts + ic * PACK_R_INT_OHM) < 0.04 - V_EPS);
                let low_rebounded = (has_cur_now && self.idle_ocv_v - min_ocv_v >= 0.04 - V_EPS)
                    || self.last_frame_current_a.is_some_and(|ic| {
                        (v_volts + ic * PACK_R_INT_OHM) - min_inst_ocv_v >= 0.04 - V_EPS
                    });
                if mono_ms.saturating_sub(wake_mono_ms) > STANDBY_WAKE_GRACE_MS
                    || current_stale
                    || ref_rebounded
                    || low_rebounded
                {
                    self.standby_wake = None;
                } else {
                    if has_cur_now {
                        min_ocv_v = min_ocv_v.min(self.idle_ocv_v);
                    }
                    if let Some(ic) = self.last_frame_current_a {
                        min_inst_ocv_v = min_inst_ocv_v.min(v_volts + ic * PACK_R_INT_OHM);
                    }
                    self.standby_wake = Some(StandbyWakeState::Corroborated {
                        ema_v,
                        ocv_v,
                        min_ocv_v,
                        min_inst_ocv_v,
                        wake_mono_ms,
                    });
                }
            }
        }
    }

    /// Load-compensated 3S float floor matching `FLOAT_CHARGE_MIN_V` (`12.12 V`) at the minimum
    /// synchronized idle current observed in the current charging cycle, making float protection
    /// invariant to camera/load ordering while preserving unplugs strictly below `12.12 V`.
    fn float_charge_min_ocv_v(&self) -> f64 {
        let base_i = self
            .cycle_min_idle_current_a
            .unwrap_or(DEFAULT_FLOAT_IDLE_A);
        FLOAT_CHARGE_MIN_V + base_i * PACK_R_INT_OHM
    }

    /// Conservative lower-bound OCV for a settled float plateau: uses measured OCV when valid
    /// current was present, and raw bus voltage (`0.0 A` IR lift) when overflowed so cached
    /// elevated current can never manufacture fake OCV decline.
    fn effective_float_plateau_ocv(plat: ChargePlateau) -> f64 {
        if plat.has_bus_current {
            plat.ocv_v
        } else {
            plat.ema_v
        }
    }

    /// Returns `Some(wref)` when an already-`Corroborated` standby-to-active unplug drop permits
    /// relaxing the float OCV ceiling from the low-power standby floor up to active idle
    /// (`12.2325 V`). Shared symmetrically by both automatic detach and operator `Confirm Unplugged`.
    fn standby_wake_relaxation_ref(
        &self,
        now_ms: u64,
        ema_v: f64,
        ocv_v: f64,
        inst: Option<(f64, f64, f64)>,
    ) -> Option<StandbyWakeRef> {
        if self.low_power_standby || !self.has_fresh_bus_current() {
            return None;
        }
        let Some(StandbyWakeState::Corroborated {
            ema_v: ref_v,
            ocv_v: ref_ocv,
            wake_mono_ms,
            ..
        }) = self.standby_wake
        else {
            return None;
        };
        if now_ms.saturating_sub(wake_mono_ms) > STANDBY_WAKE_GRACE_MS {
            return None;
        }
        if self
            .latest_float_plateau
            .is_some_and(|p| !p.has_bus_current)
        {
            return None;
        }
        if self
            .idle_current_a
            .is_none_or(|i| i < STANDBY_ACTIVE_LOAD_MIN_A - CURRENT_EMA_EPS)
        {
            return None;
        }
        if ema_v >= FLOAT_CHARGE_MIN_V - V_EPS
            || ocv_v >= ACTIVE_FLOAT_MIN_OCV_V - V_EPS
            || ref_v - ema_v < DETACH_MIN_DROP_FROM_PEAK_V - V_EPS
            || ref_ocv - ocv_v < DETACH_MIN_DROP_FROM_PEAK_V - V_EPS
        {
            return None;
        }
        if let Some((inst_v, inst_ocv, inst_cur)) = inst
            && (inst_cur < STANDBY_ACTIVE_LOAD_MIN_A
                || inst_v >= FLOAT_CHARGE_MIN_V - V_EPS
                || inst_ocv >= ACTIVE_FLOAT_MIN_OCV_V - V_EPS
                || ref_v - inst_v < DETACH_MIN_DROP_FROM_PEAK_V - V_EPS
                || ref_ocv - inst_ocv < DETACH_MIN_DROP_FROM_PEAK_V - V_EPS)
        {
            return None;
        }
        Some(StandbyWakeRef {
            ema_v: ref_v,
            ocv_v: ref_ocv,
        })
    }

    /// Returns `Some((t_ref, ocv_ref))` when the rover has been continuously awake under active
    /// load (`>= 0.44 A`) and below `CHARGER_HIGH_V` (`12.35 V`) with unbroken fresh bus current
    /// for at least `MEDIUM_DETACH_MIN_SPAN_MS` (`180 s`), has lost at least
    /// `MEDIUM_DETACH_DROP_OCV_V` (`0.06 V`) of load-compensated OCV strictly within that awake
    /// window, sits below `FLOAT_CHARGE_MIN_V` (`12.12 V`) and `ACTIVE_FLOAT_MIN_OCV_V`
    /// (`12.2325 V`), and has cleared any settled `latest_float_plateau` by at least
    /// `SUSTAINED_AWAKE_FLOAT_MARGIN_V` (`0.03 V`) in both raw voltage and OCV. Prevents a prior
    /// standby current or a quantized `12.12 V` ramp step from trapping an unplugged awake rover
    /// while still blocking pure-IR camera sags and settled float ripples.
    fn sustained_active_awake_discharge(
        &self,
        now_ms: u64,
        ema_v: f64,
        ocv_v: f64,
        inst: Option<(f64, f64, f64)>,
    ) -> Option<(u64, f64)> {
        if self.low_power_standby
            || !self.has_fresh_bus_current()
            || self.has_high_charger_voltage()
        {
            return None;
        }
        let awake_since = self.active_awake_since_ms?;
        if now_ms.saturating_sub(awake_since) < MEDIUM_DETACH_MIN_SPAN_MS {
            return None;
        }
        if self
            .idle_current_a
            .is_none_or(|i| i < STANDBY_ACTIVE_LOAD_MIN_A - CURRENT_EMA_EPS)
        {
            return None;
        }
        if ema_v >= FLOAT_CHARGE_MIN_V - V_EPS || ocv_v >= ACTIVE_FLOAT_MIN_OCV_V - V_EPS {
            return None;
        }
        if let Some((inst_v, inst_ocv, inst_cur)) = inst
            && (inst_cur < STANDBY_ACTIVE_LOAD_MIN_A
                || inst_v >= FLOAT_CHARGE_MIN_V - V_EPS
                || inst_ocv >= ACTIVE_FLOAT_MIN_OCV_V - V_EPS)
        {
            return None;
        }
        if let Some(plat) = self.latest_float_plateau {
            if !plat.has_bus_current {
                return None;
            }
            let plat_ocv = Self::effective_float_plateau_ocv(plat);
            if plat.ema_v - ema_v < SUSTAINED_AWAKE_FLOAT_MARGIN_V - V_EPS
                || plat_ocv - ocv_v < SUSTAINED_AWAKE_FLOAT_MARGIN_V - V_EPS
            {
                return None;
            }
            if let Some((inst_v, inst_ocv, _)) = inst
                && (plat.ema_v - inst_v < SUSTAINED_AWAKE_FLOAT_MARGIN_V - V_EPS
                    || plat_ocv - inst_ocv < SUSTAINED_AWAKE_FLOAT_MARGIN_V - V_EPS)
            {
                return None;
            }
        }
        // Require a corroborated 3-sample contiguous settled reference (~20-30 s sustained,
        // taking each trio's minimum OCV so isolated spikes cannot spoof a drop) AND continuing
        // compensated decline over the second half of the window (rejecting flat delayed tapers).
        const CONTINUING_DECLINE_MIN_SPAN_MS: u64 = 60_000;
        const CONTINUING_DECLINE_MAX_SPAN_MS: u64 = 120_000;
        const CONTINUING_DECLINE_MIN_OCV_V: f64 = 0.020;
        const TRIO_MAX_SPAN_MS: u64 = 35_000;

        let hist: Vec<(u64, f64)> = self
            .medium_history
            .iter()
            .filter(|&&(t, _, _)| {
                t >= awake_since && self.last_current_loss_ms.is_none_or(|ts| ts < t)
            })
            .map(|&(t, ocv, _)| (t, ocv))
            .collect();
        if hist.len() < 3 {
            return None;
        }

        let mut best_ref: Option<(u64, f64)> = None;
        let mut best_mid: Option<f64> = None;
        for w in hist.windows(3) {
            let t0 = w[0].0;
            let t2 = w[2].0;
            if t2.saturating_sub(t0) > TRIO_MAX_SPAN_MS {
                continue;
            }
            let floor_ocv = w[0].1.min(w[1].1).min(w[2].1);
            let age_oldest = now_ms.saturating_sub(t0);
            let age_newest = now_ms.saturating_sub(t2);
            if age_newest >= MEDIUM_DETACH_MIN_SPAN_MS
                && best_ref.is_none_or(|(_, prev_ocv)| floor_ocv > prev_ocv)
            {
                best_ref = Some((t2, floor_ocv));
            }
            if age_newest >= CONTINUING_DECLINE_MIN_SPAN_MS
                && age_oldest <= CONTINUING_DECLINE_MAX_SPAN_MS
                && best_mid.is_none_or(|prev_ocv| floor_ocv > prev_ocv)
            {
                best_mid = Some(floor_ocv);
            }
        }
        let (t_ref, ocv_ref) = best_ref?;
        let mid_ocv = best_mid?;
        let ocv_dropped = ocv_ref - ocv_v >= MEDIUM_DETACH_DROP_OCV_V - V_EPS;
        let inst_dropped = inst
            .is_none_or(|(_, inst_ocv, _)| ocv_ref - inst_ocv >= MEDIUM_DETACH_DROP_OCV_V - V_EPS);
        let continuing_drop = mid_ocv - ocv_v >= CONTINUING_DECLINE_MIN_OCV_V - V_EPS
            && inst.is_none_or(|(_, inst_ocv, _)| {
                mid_ocv - inst_ocv >= CONTINUING_DECLINE_MIN_OCV_V - V_EPS
            });
        (ocv_dropped && inst_dropped && continuing_drop).then_some((t_ref, ocv_ref))
    }

    fn has_high_charger_voltage(&self) -> bool {
        self.snapshot.samples > 0
            && (self.snapshot.ema_v >= CHARGER_HIGH_V - V_EPS
                || self.snapshot.v_volts >= CHARGER_HIGH_V - V_EPS)
    }

    fn has_pending_attach(&self) -> bool {
        self.pending_transition.is_some_and(|(k, _, _)| {
            matches!(
                k,
                PendingStateKind::AttachFast
                    | PendingStateKind::AttachFastOcv
                    | PendingStateKind::AttachSlope
                    | PendingStateKind::AttachMedium
            )
        })
    }

    fn has_short_pending_attach(&self) -> bool {
        self.pending_transition.is_some_and(|(k, _, _)| {
            matches!(
                k,
                PendingStateKind::AttachFast
                    | PendingStateKind::AttachFastOcv
                    | PendingStateKind::AttachSlope
            )
        })
    }

    /// True when either a real load step OR unexpected INA219 loss/overflow occurred at or after
    /// `since_ms` — used strictly for detach / operator-clear conservatism (never to disable
    /// conservative upward attachment vetoes).
    fn spans_detach_uncertainty(&self, since_ms: u64) -> bool {
        self.last_load_step_ms.is_some_and(|ts| ts >= since_ms)
            || self.last_current_loss_ms.is_some_and(|ts| ts >= since_ms)
    }

    /// Shared OCV-first predicate for full charger attachment jumps (+0.25 V).
    ///
    /// Because load current is non-negative (`I >= 0`), `cur_v` is always a strict lower bound on
    /// true OCV (`true_ocv = cur_v + I * R_int >= cur_v`). Therefore, even across a measured load
    /// decrease when current telemetry is unavailable/overflowed, `cur_v - base_ocv >= +0.15 V`
    /// mathematically proves external power rather than an IR load rebound.
    #[allow(clippy::too_many_arguments)]
    fn matches_full_attach_jump(
        cur_v: f64,
        cur_ocv: f64,
        has_cur: bool,
        bv: f64,
        bocv: f64,
        base_has_cur: bool,
        spans_load_decrease: bool,
        already_suspected: bool,
    ) -> bool {
        if has_cur && base_has_cur {
            (cur_v - bv >= CHARGER_JUMP_OCV_V - V_EPS
                && cur_ocv - bocv >= CHARGER_JUMP_OCV_V - V_EPS)
                || (cur_v - bv >= CHARGER_JUMP_V - V_EPS
                    && cur_ocv - bocv >= CORROBORATE_OCV_V - V_EPS)
                || (cur_ocv - bocv >= CHARGER_JUMP_V - V_EPS
                    && cur_v - bv >= CORROBORATE_OCV_V - V_EPS)
        } else if !has_cur && already_suspected {
            cur_v - bv >= CORROBORATE_OCV_V - V_EPS
        } else if spans_load_decrease {
            base_has_cur
                && cur_v - bv >= CHARGER_JUMP_V - V_EPS
                && cur_v - bocv >= CORROBORATE_OCV_V - V_EPS
        } else {
            cur_v - bv >= CHARGER_JUMP_V - V_EPS
        }
    }

    /// Shared OCV-first predicate for return toward a recently departed charging plateau.
    /// When synchronized current exists for both plateaus, compares in OCV space (equivalently
    /// comparing terminal voltage against the load-adjusted departed plateau) so camera load
    /// before, during, or after replug never defeats the replug veto.
    #[allow(clippy::too_many_arguments)]
    fn matches_plateau_return(
        &self,
        cur_v: f64,
        cur_ocv: f64,
        has_cur: bool,
        bv: f64,
        bocv: f64,
        base_has_cur: bool,
        spans_load_decrease: bool,
        already_from_plateau: bool,
        now_ms: u64,
    ) -> bool {
        let Some(plat) = self.prior_charge_plateau else {
            return false;
        };
        if now_ms.saturating_sub(plat.mono_ms) > PRIOR_PLATEAU_WINDOW_MS {
            return false;
        }
        if !has_cur && already_from_plateau {
            return cur_v - bv >= REPLUG_RETURN_RISE_V - V_EPS;
        }
        let reached_plateau = if has_cur && plat.has_bus_current {
            cur_ocv >= plat.ocv_v - REPLUG_PLATEAU_TOL_V - V_EPS
        } else if has_cur && base_has_cur {
            // When `plat` was recorded under current loss (or recovery < 300 ms), `plat.ema_v`
            // is a conservative fallback rather than a measured charging OCV. Pairing that
            // fallback (or a substantial >= +150 mV dual raw+OCV rise when the departed plateau
            // was wholly unmeasured) with the >= +75 mV OCV rise requirement below prevents rapid
            // replug from slipping past during unresolved overflow recovery.
            let extra_load_ir = ((cur_ocv - cur_v) - (bocv - bv)).max(0.0);
            cur_v + extra_load_ir >= plat.ema_v - REPLUG_PLATEAU_TOL_V - V_EPS
                || cur_ocv >= plat.ema_v - V_EPS
                || (cur_v - bv >= CORROBORATE_OCV_V - V_EPS
                    && cur_ocv - bocv >= CORROBORATE_OCV_V - V_EPS)
        } else {
            cur_v >= plat.ema_v - REPLUG_PLATEAU_TOL_V - V_EPS
        };
        if !reached_plateau {
            return false;
        }
        let standard_rise = if has_cur && base_has_cur {
            cur_ocv - bocv >= REPLUG_RETURN_RISE_OCV_V - V_EPS
        } else if spans_load_decrease {
            base_has_cur
                && cur_v - bv >= REPLUG_RETURN_RISE_V - V_EPS
                && cur_v - bocv >= REPLUG_RETURN_RISE_OCV_V - V_EPS
        } else {
            cur_v - bv >= REPLUG_RETURN_RISE_V - V_EPS
        };
        if standard_rise {
            return true;
        }
        // Symmetric reverse guard for active-awake float-band clearances (which permit clearing
        // after >= 30 mV below the departed float plateau): returning directly onto that departed
        // float plateau itself re-triggers replug protection immediately at >= 30 mV rise.
        if plat.allow_exact_float_return {
            const EXACT_PLATEAU_TOL_V: f64 = 0.005;
            if has_cur && plat.has_bus_current && base_has_cur {
                return cur_ocv >= plat.ocv_v - EXACT_PLATEAU_TOL_V - V_EPS
                    && cur_ocv - bocv >= SUSTAINED_AWAKE_FLOAT_MARGIN_V - V_EPS;
            }
            if !spans_load_decrease {
                return cur_v >= plat.ema_v - EXACT_PLATEAU_TOL_V - V_EPS
                    && cur_v - bv >= SUSTAINED_AWAKE_FLOAT_MARGIN_V - V_EPS;
            }
        }
        false
    }

    /// Provisional rapid-replug suspicion when INA219 current is missing (e.g. overflow) on a
    /// returning charger frame within `PRIOR_PLATEAU_WINDOW_MS`. Because current loss hides the
    /// returning bus load (which may be higher than the unplugged baseline), any >= +75 mV raw
    /// rise above a synchronized unplugged baseline immediately seeds uncorroborated suspicion
    /// (vetoing motion/confirm on frame 1) while `ChargerAttached` confirmation remains gated on
    /// fresh synchronized corroboration and releases immediately if recovered current disproves
    /// attachment.
    fn matches_provisional_overflow_replug(
        &self,
        cur_v: f64,
        bv: f64,
        base_has_cur: bool,
        now_ms: u64,
    ) -> bool {
        if !base_has_cur || cur_v - bv < REPLUG_RETURN_RISE_V - V_EPS {
            return false;
        }
        self.prior_charge_plateau
            .is_some_and(|plat| now_ms.saturating_sub(plat.mono_ms) <= PRIOR_PLATEAU_WINDOW_MS)
    }

    /// Conservative real-time veto and provisional suspicion finder for credible upward attachment
    /// jumps (including return toward a recently left charging plateau). Evaluates both filtered
    /// voltage/OCV and zero-lag same-frame instantaneous voltage/OCV through the same baseline
    /// search so frame-1 attachment evidence immediately inhibits motion and persists across brief
    /// current loss or early load steps, while filtered debounce still governs `ChargerAttached`.
    fn find_credible_attach_baseline(&self, now_ms: u64) -> Option<SuspectedAttach> {
        if self.snapshot.samples == 0
            || self.snapshot.state.is_on_charger()
            || self.has_gpio_disconnected()
        {
            return None;
        }
        // Use phase-locked `fast_ema_v` (alpha=0.30, updated on every frame including motor
        // motion) paired with `idle_current_a` (alpha=0.30) so wheel-drive sag never combines
        // frozen idle voltage with rising motor current into a phantom OCV rise.
        let cur_v = self.fast_ema_v;
        let cur_ocv = cur_v + self.current_for_ocv() * PACK_R_INT_OHM;
        let has_cur = self.has_fresh_bus_current();
        let inst_v = self.snapshot.v_volts;
        let inst_has_cur = self.last_frame_current_a.is_some();
        let inst_ocv = inst_v
            + self
                .last_frame_current_a
                .unwrap_or_else(|| self.current_for_ocv())
                * PACK_R_INT_OHM;

        // During current recovery (`!has_cur && inst_has_cur`), rely on same-frame synchronized
        // instantaneous V+I rather than filtered OCV/raw fallback (which still uses stale slow
        // `ema_current_a` until the 3-frame streak resyncs) so partial recovery downgrades
        // immediately and pure-IR recovery releases on frame 1.
        let use_filt = has_cur || !inst_has_cur;

        // Keep an already-detected suspected attachment alive across intermittent INA219 loss or
        // camera load steps while filtered or same-frame instantaneous voltage/OCV still satisfies
        // the jump, departed plateau, or previously corroborated elevated OCV/loaded plateau.
        if let Some(s) = self.attach_suspected_baseline {
            let eval_live = |bv: f64, bocv: f64, p2_ms: u64| {
                let spans_ld = self.last_load_decrease_ms.is_some_and(|ts| ts >= p2_ms);
                let f_full = use_filt
                    && Self::matches_full_attach_jump(
                        cur_v,
                        cur_ocv,
                        has_cur,
                        bv,
                        bocv,
                        s.base_has_cur,
                        spans_ld,
                        true,
                    );
                let i_full = Self::matches_full_attach_jump(
                    inst_v,
                    inst_ocv,
                    inst_has_cur,
                    bv,
                    bocv,
                    s.base_has_cur,
                    spans_ld,
                    true,
                );
                let f_ret = use_filt
                    && self.matches_plateau_return(
                        cur_v,
                        cur_ocv,
                        has_cur,
                        bv,
                        bocv,
                        s.base_has_cur,
                        spans_ld,
                        s.from_plateau,
                        now_ms,
                    );
                let i_ret = self.matches_plateau_return(
                    inst_v,
                    inst_ocv,
                    inst_has_cur,
                    bv,
                    bocv,
                    s.base_has_cur,
                    spans_ld,
                    s.from_plateau,
                    now_ms,
                );
                (f_full, i_full, f_ret, i_ret)
            };
            let (prim_filt_full, prim_inst_full, prim_filt_plateau, prim_inst_plateau) =
                eval_live(s.base_v, s.base_ocv, s.p2_mono_ms);
            let (alt_filt_full, alt_inst_full, alt_filt_plateau, alt_inst_plateau) = s
                .settled_base
                .map_or((false, false, false, false), |(sv, socv, sp2)| {
                    eval_live(sv, socv, sp2)
                });
            let inst_full_jump = prim_inst_full || alt_inst_full;
            let full_jump = prim_filt_full || alt_filt_full || inst_full_jump;
            let inst_plateau_return = prim_inst_plateau || alt_inst_plateau;
            let plateau_return = prim_filt_plateau || alt_filt_plateau || inst_plateau_return;
            let live_v = cur_v.max(inst_v);
            let brief_current_loss = self
                .last_valid_current_ms
                .is_some_and(|ts| now_ms.saturating_sub(ts) <= CORROBORATED_OVERFLOW_HOLD_MS);
            let held_by_corroborated = s.corroborated.is_some_and(|(corr_v, corr_ocv)| {
                if has_cur {
                    let live_ocv = if inst_has_cur {
                        cur_ocv.max(inst_ocv)
                    } else {
                        cur_ocv
                    };
                    let above_base = if s.base_has_cur {
                        live_ocv > s.settle_base_ocv() + V_EPS
                    } else {
                        live_v > s.base_v + V_EPS
                    };
                    above_base && live_ocv >= corr_ocv - REPLUG_PLATEAU_TOL_V - V_EPS
                } else if inst_has_cur {
                    let above_base = if s.base_has_cur {
                        inst_ocv > s.settle_base_ocv() + V_EPS
                    } else {
                        live_v > s.base_v + V_EPS
                    };
                    above_base && inst_ocv >= corr_ocv - REPLUG_PLATEAU_TOL_V - V_EPS
                } else {
                    // During brief current loss (<= 300 ms, e.g. overflow coinciding with a load
                    // step), retain established corroborated suspicion until fresh current
                    // returns; beyond that bound, require staying near `corr_v`.
                    brief_current_loss || live_v >= corr_v - REPLUG_PLATEAU_TOL_V - V_EPS
                }
            });
            let prior_recent = self
                .prior_charge_plateau
                .is_some_and(|p| now_ms.saturating_sub(p.mono_ms) <= PRIOR_PLATEAU_WINDOW_MS);
            // Preserve recent plateau-based suspicion backed by a synchronized battery baseline
            // across unresolved current loss (both uncorroborated and previously corroborated),
            // so a load step pulling raw voltage down during INA219 saturation cannot drop the
            // motion veto until recovered current corroborates or disproves attachment.
            if !inst_has_cur && s.base_has_cur && s.from_plateau && prior_recent {
                return Some(s);
            }
            // Uncorroborated provisional suspicion must not promote to corroborated on a fresh
            // synchronized frame unless that frame itself satisfies an attachment predicate.
            let provisional_disproved = s.corroborated.is_none()
                && inst_has_cur
                && !(inst_full_jump || inst_plateau_return);
            if !provisional_disproved && (full_jump || plateau_return || held_by_corroborated) {
                let next_corr = if inst_has_cur {
                    // Lower from a transient initial overshoot when the live frame still
                    // independently satisfies `inst_full_jump || inst_plateau_return`, while
                    // never ratcheting upward on a later spike or downward during spike release.
                    // `!provisional_disproved` guarantees `None` only promotes when the live
                    // synchronized frame independently satisfied an attachment predicate.
                    match s.corroborated {
                        Some((_, prev_ocv)) if inst_full_jump || inst_plateau_return => {
                            Some((inst_v, prev_ocv.min(inst_ocv)))
                        }
                        Some((_, prev_ocv)) => Some((inst_v, prev_ocv)),
                        None => Some((inst_v, inst_ocv)),
                    }
                } else {
                    s.corroborated
                };
                let next_primary_corr_ocv = if inst_has_cur && (prim_inst_full || prim_inst_plateau)
                {
                    Some(
                        s.primary_corroborated_ocv
                            .map_or(inst_ocv, |prev| prev.min(inst_ocv)),
                    )
                } else {
                    s.primary_corroborated_ocv
                };
                return Some(SuspectedAttach {
                    from_plateau: s.from_plateau || plateau_return,
                    corroborated: next_corr,
                    primary_corroborated_ocv: next_primary_corr_ocv,
                    ..s
                });
            }
            // When plateau-backed suspicion (provisional or previously corroborated) falls below
            // the stronger holding predicates on synchronized current recovery, retain it
            // non-promotingly while OCV still sits >= +40 mV above the settled battery baseline
            // within `PRIOR_PLATEAU_WINDOW_MS`; release immediately on a pure-IR return (< +40 mV).
            if inst_has_cur
                && s.base_has_cur
                && s.from_plateau
                && prior_recent
                && inst_ocv - s.settle_base_ocv() >= 0.04 - V_EPS
            {
                return Some(SuspectedAttach {
                    corroborated: None,
                    primary_corroborated_ocv: None,
                    ..s
                });
            }
            // Retain previously corroborated non-plateau fast-attachment suspicion while
            // synchronized OCV remains elevated by >= CORROBORATE_OCV_V (150 mV) above the
            // settled battery baseline (across both resynchronization and sustained intermediate
            // sags), releasing immediately on a genuine return to battery voltage.
            if inst_has_cur
                && s.corroborated.is_some()
                && s.base_has_cur
                && !s.from_plateau
                && inst_ocv - s.settle_base_ocv() >= CORROBORATE_OCV_V - V_EPS
            {
                return Some(s);
            }
        }

        // Prefer qualifying fully-synchronized baselines over older mixed/unmeasured windows so
        // an isolated earlier overflow does not hide a subsequent synchronized battery baseline.
        let mut fallback_unmeasured: Option<SuspectedAttach> = None;

        // Check retained pre-outage and pre-motion settled baselines so charger attachment across
        // chained outages or right after sustained driving/settling still vetoes on frame 1.
        for base in [
            self.post_gap_baseline.map(|(b, _)| b),
            self.pre_motion_baseline,
        ]
        .into_iter()
        .flatten()
        {
            let spans_ld = self
                .last_load_decrease_ms
                .is_some_and(|ts| ts >= base.p2_mono_ms);
            let filt_full = use_filt
                && Self::matches_full_attach_jump(
                    cur_v,
                    cur_ocv,
                    has_cur,
                    base.ema_v,
                    base.ocv_v,
                    base.has_bus_current,
                    spans_ld,
                    false,
                );
            let inst_full = Self::matches_full_attach_jump(
                inst_v,
                inst_ocv,
                inst_has_cur,
                base.ema_v,
                base.ocv_v,
                base.has_bus_current,
                spans_ld,
                false,
            );
            let filt_return = use_filt
                && self.matches_plateau_return(
                    cur_v,
                    cur_ocv,
                    has_cur,
                    base.ema_v,
                    base.ocv_v,
                    base.has_bus_current,
                    spans_ld,
                    false,
                    now_ms,
                );
            let inst_return = self.matches_plateau_return(
                inst_v,
                inst_ocv,
                inst_has_cur,
                base.ema_v,
                base.ocv_v,
                base.has_bus_current,
                spans_ld,
                false,
                now_ms,
            ) || (!inst_has_cur
                && self.matches_provisional_overflow_replug(
                    inst_v,
                    base.ema_v,
                    base.has_bus_current,
                    now_ms,
                ));
            let full_jump = filt_full || inst_full;
            let plateau_return = filt_return || inst_return;
            if full_jump || plateau_return {
                let corroborated = if (inst_full || inst_return) && inst_has_cur {
                    Some((inst_v, inst_ocv))
                } else {
                    has_cur.then_some((cur_v, cur_ocv))
                };
                let candidate = SuspectedAttach {
                    base_v: base.ema_v,
                    base_ocv: base.ocv_v,
                    settled_base: None,
                    base_has_cur: base.has_bus_current,
                    p2_mono_ms: base.p2_mono_ms,
                    from_plateau: plateau_return,
                    corroborated,
                    primary_corroborated_ocv: corroborated.map(|(_, ocv)| ocv),
                };
                if candidate.base_has_cur {
                    return Some(candidate);
                }
                fallback_unmeasured.get_or_insert(candidate);
            }
        }

        let hist_len = self.idle_history.len();
        if hist_len < SUSTAINED_BASELINE_SAMPLES {
            return fallback_unmeasured;
        }
        // Prefer the oldest qualifying synchronized baseline inside [0, 30 s] so its p2_ms ages
        // past 4 s promptly for confirmation without resetting on every new tick, while tracking
        // a paired secondary settled baseline (`settled_base`) from the lowest qualifying
        // synchronized 3-sample window (including a trailing window ending at the most recent
        // distinct settled idle observation before replug) so a post-unplug settling sample
        // neither weakens motion retention nor blocks legitimate plateau-return confirmation.
        // Fall back to a mixed/unmeasured window only if no synchronized window qualifies.
        let eval_win = |win: [IdleHistoryPoint; 3]| -> Option<SuspectedAttach> {
            let [p0, _, p2] = win;
            if now_ms.saturating_sub(p0.mono_ms) > SHORT_JUMP_MAX_AGE_MS
                || p2.mono_ms.saturating_sub(p0.mono_ms) > SUSTAINED_BASELINE_MAX_SPAN_MS
            {
                return None;
            }
            let spans_ld = self
                .last_load_decrease_ms
                .is_some_and(|ts| ts >= p0.mono_ms);
            let filt_full_ok = use_filt
                && win.iter().all(|p| {
                    let p_ld = spans_ld || p.in_load_decrease_transient;
                    Self::matches_full_attach_jump(
                        cur_v,
                        cur_ocv,
                        has_cur,
                        p.ema_v,
                        p.ocv_v,
                        p.has_bus_current,
                        p_ld,
                        false,
                    )
                });
            let inst_full_ok = win.iter().all(|p| {
                let p_ld = spans_ld || p.in_load_decrease_transient;
                Self::matches_full_attach_jump(
                    inst_v,
                    inst_ocv,
                    inst_has_cur,
                    p.ema_v,
                    p.ocv_v,
                    p.has_bus_current,
                    p_ld,
                    false,
                )
            });
            let filt_return_ok = use_filt
                && win.iter().all(|p| {
                    let p_ld = spans_ld || p.in_load_decrease_transient;
                    self.matches_plateau_return(
                        cur_v,
                        cur_ocv,
                        has_cur,
                        p.ema_v,
                        p.ocv_v,
                        p.has_bus_current,
                        p_ld,
                        false,
                        now_ms,
                    )
                });
            let inst_return_ok = win.iter().all(|p| {
                let p_ld = spans_ld || p.in_load_decrease_transient;
                self.matches_plateau_return(
                    inst_v,
                    inst_ocv,
                    inst_has_cur,
                    p.ema_v,
                    p.ocv_v,
                    p.has_bus_current,
                    p_ld,
                    false,
                    now_ms,
                ) || (!inst_has_cur
                    && self.matches_provisional_overflow_replug(
                        inst_v,
                        p.ema_v,
                        p.has_bus_current,
                        now_ms,
                    ))
            });
            let full_ok = filt_full_ok || inst_full_ok;
            let return_ok = filt_return_ok || inst_return_ok;
            if !(full_ok || return_ok) {
                return None;
            }
            let bv = win
                .iter()
                .map(|p| p.ema_v)
                .fold(f64::NEG_INFINITY, f64::max);
            let bocv = win
                .iter()
                .map(|p| p.ocv_v)
                .fold(f64::NEG_INFINITY, f64::max);
            let all_cur = win.iter().all(|p| p.has_bus_current);
            let corroborated = if (inst_full_ok || inst_return_ok) && inst_has_cur {
                Some((inst_v, inst_ocv))
            } else {
                has_cur.then_some((cur_v, cur_ocv))
            };
            Some(SuspectedAttach {
                base_v: bv,
                base_ocv: bocv,
                settled_base: None,
                base_has_cur: all_cur,
                p2_mono_ms: p2.mono_ms,
                from_plateau: return_ok,
                corroborated,
                primary_corroborated_ocv: corroborated.map(|(_, ocv)| ocv),
            })
        };
        let mut best_synced: Option<SuspectedAttach> = None;
        for i in 0..=hist_len - SUSTAINED_BASELINE_SAMPLES {
            let win = [
                self.idle_history[i],
                self.idle_history[i + 1],
                self.idle_history[i + 2],
            ];
            if let Some(candidate) = eval_win(win) {
                if candidate.base_has_cur {
                    match &mut best_synced {
                        None => best_synced = Some(candidate),
                        Some(best) => {
                            if candidate.base_ocv < best.settle_base_ocv() - 0.5 * V_EPS {
                                best.settled_base = Some((
                                    candidate.base_v,
                                    candidate.base_ocv,
                                    candidate.p2_mono_ms,
                                ));
                            }
                            best.from_plateau |= candidate.from_plateau;
                        }
                    }
                } else {
                    fallback_unmeasured.get_or_insert(candidate);
                }
            }
        }
        let prev_end = if self.idle_history[hist_len - 1].mono_ms == now_ms {
            hist_len - 1
        } else {
            hist_len
        };
        let trailing_win = if prev_end >= 2 {
            let h0 = self.idle_history[prev_end - 2];
            let h1 = self.idle_history[prev_end - 1];
            match self.last_idle_point {
                Some(tail) if tail.mono_ms > h1.mono_ms && tail.mono_ms < now_ms => {
                    Some([h0, h1, tail])
                }
                Some(tail) if tail.mono_ms == h1.mono_ms && h1.mono_ms < now_ms => self
                    .prev_idle_point
                    .filter(|mid| mid.mono_ms > h0.mono_ms && mid.mono_ms < h1.mono_ms)
                    .map(|mid| [h0, mid, h1]),
                _ => None,
            }
        } else {
            None
        };
        if let Some(win) = trailing_win
            && let Some(candidate) = eval_win(win)
            && candidate.base_has_cur
        {
            match &mut best_synced {
                Some(best) => {
                    if candidate.base_ocv < best.settle_base_ocv() - 0.5 * V_EPS {
                        best.settled_base =
                            Some((candidate.base_v, candidate.base_ocv, candidate.p2_mono_ms));
                    }
                    best.from_plateau |= candidate.from_plateau;
                }
                None if candidate.from_plateau
                    || win[2].mono_ms.saturating_sub(win[0].mono_ms) >= 1_500 =>
                {
                    best_synced = Some(candidate);
                }
                None => {}
            }
        }
        best_synced.or(fallback_unmeasured)
    }

    fn has_credible_attach_jump_at(&self, now_ms: u64) -> bool {
        self.find_credible_attach_baseline(now_ms).is_some()
    }

    /// True when an inferred on-charger (`Charging` or `Full`) estimate has affirmative sustained
    /// evidence of becoming stale at `now_ms`: fresh telemetry (not an outage), a 3-sample
    /// sustained post-drop plateau strictly below the float band (in both raw and OCV when current
    /// is measured) and >= 0.08 V below the recent settled charging plateau in both raw voltage
    /// and OCV, with non-positive slope and no short-term rebound.
    pub fn can_operator_clear_inferred_charging_at(&self, now_ms: u64) -> bool {
        if self.snapshot.samples == 0
            || now_ms.saturating_sub(self.snapshot.last_mono_ms) > TELEMETRY_GAP_RESET_MS
            || !self.snapshot.state.is_on_charger()
            || self.snapshot.tether_source == "gpio_switch"
            || self.has_high_charger_voltage()
            || self.snapshot.ema_v >= FLOAT_CHARGE_MIN_V - V_EPS
            || self.idle_ema_v >= FLOAT_CHARGE_MIN_V - V_EPS
            || self.snapshot.v_volts >= FLOAT_CHARGE_MIN_V - V_EPS
            || self.snapshot.dv_dt_v_per_min > 0.02 + V_EPS
        {
            return false;
        }
        // Require a 3-sample `sustained_peak`, then take the lower of `sustained_peak` and
        // `latest_float_plateau` so a settled CV-to-float taper prevents a later pure-IR camera
        // sag from borrowing old CV decline while a brief spike can NEVER raise the reference.
        let Some((sp_v, sp_ocv, sp_ms)) = self.sustained_peak else {
            return false;
        };
        let has_cur = self.has_fresh_bus_current();
        // Never allow cached/stale ema_current_a fallback to impersonate OCV corroboration when
        // this rover has an INA219 whose measurements are currently missing or overflowed.
        if self.ever_saw_bus_current && !has_cur {
            return false;
        }
        let cur_ocv = self.idle_ocv_v;
        let inst_has_cur = self.last_frame_current_a.is_some();
        let inst_ocv = self.snapshot.v_volts
            + self
                .last_frame_current_a
                .unwrap_or_else(|| self.current_for_ocv())
                * PACK_R_INT_OHM;
        let strict_float_min_ocv = self.float_charge_min_ocv_v();
        let strict_below = (!has_cur || cur_ocv < strict_float_min_ocv - V_EPS)
            && (!inst_has_cur || inst_ocv < strict_float_min_ocv - V_EPS);
        let wake_relax = if strict_below {
            None
        } else {
            self.last_frame_current_a.and_then(|inst_cur| {
                self.standby_wake_relaxation_ref(
                    now_ms,
                    self.idle_ema_v,
                    cur_ocv,
                    Some((self.snapshot.v_volts, inst_ocv, inst_cur)),
                )
            })
        };
        let active_awake_relax = wake_relax.is_none()
            && self.last_frame_current_a.is_some_and(|inst_cur| {
                self.sustained_active_awake_discharge(
                    now_ms,
                    self.idle_ema_v.max(self.snapshot.ema_v),
                    cur_ocv,
                    Some((self.snapshot.v_volts, inst_ocv, inst_cur)),
                )
                .is_some()
            });
        if !strict_below && wake_relax.is_none() && !active_awake_relax {
            return false;
        }
        let float_min_ocv = if wake_relax.is_some() || active_awake_relax {
            ACTIVE_FLOAT_MIN_OCV_V
        } else {
            strict_float_min_ocv
        };
        let (peak_v, peak_ocv, peak_ms) = if active_awake_relax {
            // `sustained_active_awake_discharge` already verified >= 0.03 V raw & OCV drop below
            // `latest_float_plateau` plus >= 0.06 V awake OCV decline over >= 180 s; retain
            // `sustained_peak` for the full >= 0.08 V cycle drop guard so a quantized 12.12 V
            // ramp dwell does not force voltage all the way to 12.04 V.
            (sp_v, sp_ocv, sp_ms)
        } else {
            match self.latest_float_plateau {
                Some(fp) => {
                    let fp_ocv = Self::effective_float_plateau_ocv(fp);
                    if fp.ema_v <= sp_v + V_EPS && fp_ocv <= sp_ocv + V_EPS {
                        (fp.ema_v, fp_ocv, fp.mono_ms)
                    } else {
                        (sp_v, sp_ocv, sp_ms)
                    }
                }
                None => (sp_v, sp_ocv, sp_ms),
            }
        };
        let spans_uncertainty = self.spans_detach_uncertainty(peak_ms);
        if spans_uncertainty && !has_cur {
            return false;
        }
        let drop_v = peak_v - self.snapshot.ema_v;
        let inst_drop_v = peak_v - self.snapshot.v_volts;
        let drop_ocv = peak_ocv - cur_ocv;
        let inst_drop_ocv = peak_ocv - inst_ocv;
        if drop_v < DETACH_MIN_DROP_FROM_PEAK_V - V_EPS
            || inst_drop_v < DETACH_MIN_DROP_FROM_PEAK_V - V_EPS
            || drop_ocv < DETACH_MIN_DROP_FROM_PEAK_V - V_EPS
            || (inst_has_cur && inst_drop_ocv < DETACH_MIN_DROP_FROM_PEAK_V - V_EPS)
        {
            return false;
        }

        // Require a stable 3-sample post-drop observation window right before `now_ms`.
        let hist_len = self.idle_history.len();
        if hist_len < SUSTAINED_BASELINE_SAMPLES {
            return false;
        }
        let tail = [
            self.idle_history[hist_len - 3],
            self.idle_history[hist_len - 2],
            self.idle_history[hist_len - 1],
        ];
        if now_ms.saturating_sub(tail[2].mono_ms) > TELEMETRY_GAP_RESET_MS
            || tail[2].mono_ms.saturating_sub(tail[0].mono_ms) > SUSTAINED_BASELINE_MAX_SPAN_MS
        {
            return false;
        }
        let tail_dropped = tail.iter().all(|p| {
            p.ema_v < FLOAT_CHARGE_MIN_V - V_EPS
                && (!has_cur || p.ocv_v < float_min_ocv - V_EPS)
                && peak_v - p.ema_v >= DETACH_MIN_DROP_FROM_PEAK_V - V_EPS
                && peak_ocv - p.ocv_v >= DETACH_MIN_DROP_FROM_PEAK_V - V_EPS
                && (!self.ever_saw_bus_current || p.has_bus_current)
                && (!spans_uncertainty || p.has_bus_current)
                && wake_relax.is_none_or(|wref| {
                    p.has_bus_current
                        && wref.ema_v - p.ema_v >= DETACH_MIN_DROP_FROM_PEAK_V - V_EPS
                        && wref.ocv_v - p.ocv_v >= DETACH_MIN_DROP_FROM_PEAK_V - V_EPS
                })
                && (!active_awake_relax
                    || self.latest_float_plateau.is_none_or(|fp| {
                        let fp_ocv = Self::effective_float_plateau_ocv(fp);
                        p.has_bus_current
                            && fp.ema_v - p.ema_v >= SUSTAINED_AWAKE_FLOAT_MARGIN_V - V_EPS
                            && fp_ocv - p.ocv_v >= SUSTAINED_AWAKE_FLOAT_MARGIN_V - V_EPS
                    }))
        });
        if !tail_dropped {
            return false;
        }

        // Reject if instantaneous voltage/OCV (paired from the same frame), fast idle EMA, or slow
        // EMA is rebounding above the settled post-drop tail. When synchronized bus current exists,
        // evaluate rebound in OCV space (>= 0.04 V) so normal Pi 5 raw voltage ripple (~0.03 V
        // under ~0.09 A idle current jitter, <0.02 V OCV span) does not falsely block unplug clear
        // while still catching any real replug frame 1 (>= 0.075 V OCV).
        let live_hi_v = self
            .snapshot
            .ema_v
            .max(self.idle_ema_v)
            .max(self.snapshot.v_volts);
        let live_hi_ocv = cur_ocv.max(inst_ocv);
        let rebounding_from_tail = if inst_has_cur && tail[2].has_bus_current {
            live_hi_ocv - tail[2].ocv_v >= 0.04
        } else {
            live_hi_v - tail[2].ema_v >= 0.04
        };
        let climbing_short = rebounding_from_tail
            || self.idle_history.iter().any(|p| {
                let age = now_ms.saturating_sub(p.mono_ms);
                if !(SHORT_JUMP_MIN_AGE_MS..=SHORT_JUMP_MAX_AGE_MS).contains(&age) {
                    return false;
                }
                if inst_has_cur && p.has_bus_current {
                    live_hi_ocv - p.ocv_v >= 0.04
                } else {
                    live_hi_v - p.ema_v >= 0.04
                }
            });
        !climbing_short
    }

    pub fn can_operator_clear_inferred_charging(&self) -> bool {
        self.can_operator_clear_inferred_charging_at(self.snapshot.last_mono_ms)
    }

    /// Shared charger-evidence guard used by both `POST /tether {"state":"disconnected"}` and
    /// wheel-motion authorization. Uses the actual request-time `now_ms` so stale telemetry
    /// during an outage cannot confirm unplug or authorize motion even after automatic detach.
    pub fn operator_disconnect_block_reason_at(&self, now_ms: u64) -> Option<String> {
        if self.snapshot.samples > 0
            && !self.has_gpio_disconnected()
            && now_ms.saturating_sub(self.snapshot.last_mono_ms) > TELEMETRY_GAP_RESET_MS
        {
            return Some(
                "telemetry is stale; wait for fresh voltage before confirming unplug".to_owned(),
            );
        }
        if self.has_high_charger_voltage() {
            return Some(format!(
                "bus voltage indicates active charging ({:.2} V, {:+.3} V/min); unplug AC cord first",
                self.snapshot.ema_v.max(self.snapshot.v_volts),
                self.snapshot.dv_dt_v_per_min
            ));
        }
        if self.has_pending_attach() || self.has_credible_attach_jump_at(now_ms) {
            return Some(format!(
                "bus voltage is climbing onto charger ({:.2} V, {:+.3} V/min); unplug AC cord first",
                self.snapshot.ema_v, self.snapshot.dv_dt_v_per_min
            ));
        }
        if self.snapshot.state.is_on_charger()
            && !self.can_operator_clear_inferred_charging_at(now_ms)
        {
            return Some(format!(
                "charging_estimate={} ({:.2} V, {:+.3} V/min, peak {:.2} V) indicates AC charger may still be connected; unplug AC cord first",
                self.snapshot.state.as_str(),
                self.snapshot.ema_v,
                self.snapshot.dv_dt_v_per_min,
                self.cycle_peak_v
            ));
        }
        None
    }

    pub fn operator_disconnect_block_reason(&self) -> Option<String> {
        self.operator_disconnect_block_reason_at(self.snapshot.last_mono_ms)
    }

    /// Returns true only when we have a fresh, valid, non-critical battery reading so
    /// physical standby wake never energizes USB VBUS on missing (`v=0`) or critically
    /// low voltage (including during the 1 s critical-level classification debounce).
    pub fn allows_physical_wake_at(&self, mono_ms: u64, raw_v_volts: Option<f64>) -> bool {
        const FRESH_BATTERY_MAX_AGE_MS: u64 = 2_000;
        let p = &self.snapshot;
        if p.samples == 0
            || mono_ms.saturating_sub(p.last_mono_ms) > FRESH_BATTERY_MAX_AGE_MS
            || p.level == BatteryLevel::Critical
            || p.critical_shutdown_in_s.is_some()
            || !p.v_volts.is_finite()
            || p.v_volts <= CRIT_ENTER_V + V_EPS
        {
            return false;
        }
        if let Some(v) = raw_v_volts
            && (!v.is_finite() || !(5.0..=20.0).contains(&v) || v <= CRIT_ENTER_V + V_EPS)
        {
            return false;
        }
        true
    }

    /// Single source of truth for wheel-motion tether/charger authorization across HTTP endpoints,
    /// active motion vetoes, and automatic replanning. Only recommends `POST /tether disconnected`
    /// when that request will actually be accepted.
    pub fn motion_block_reason_at(&self, now_ms: u64) -> Option<String> {
        let p = &self.snapshot;
        if p.tether_source == "gpio_switch" && !p.tether_state.is_safe_for_motion() {
            return Some(format!(
                "wheel motion blocked: tether_state={} charging_estimate={} (hardware tether switch reports connected; unplug AC cord)",
                p.tether_state.as_str(),
                p.state.as_str()
            ));
        }
        if p.tether_source == "gpio_switch_error" && !p.tether_state.is_safe_for_motion() {
            return Some(format!(
                "wheel motion blocked: tether_state={} charging_estimate={} (hardware tether switch is unreadable; inspect switch/wiring)",
                p.tether_state.as_str(),
                p.state.as_str()
            ));
        }
        if let Some(reason) = self.operator_disconnect_block_reason_at(now_ms) {
            return Some(format!(
                "wheel motion blocked: tether_state={} charging_estimate={} ({reason})",
                p.tether_state.as_str(),
                p.state.as_str()
            ));
        }
        if !p.tether_state.is_safe_for_motion() || p.state.is_on_charger() {
            return Some(format!(
                "wheel motion blocked: tether_state={} charging_estimate={} (confirm cord unplugged via POST /tether {{\"state\":\"disconnected\"}})",
                p.tether_state.as_str(),
                p.state.as_str()
            ));
        }
        None
    }

    pub fn motion_block_reason(&self) -> Option<String> {
        self.motion_block_reason_at(self.snapshot.last_mono_ms)
    }

    /// Explicitly update physical tether status (e.g., operator confirmation via `POST /tether`
    /// or a barrel-jack detection switch).
    pub fn set_tether_state_deferred(
        &mut self,
        state: TetherState,
        source: &str,
        mono_ms: u64,
        unix_s: u64,
    ) -> (Option<PowerEvent>, PendingPowerIo) {
        let mut pending = PendingPowerIo::default();
        let ev = self.set_tether_state_inner(state, source, mono_ms, unix_s, Some(&mut pending));
        (ev, pending)
    }

    pub fn set_tether_state(
        &mut self,
        state: TetherState,
        source: &str,
        mono_ms: u64,
        unix_s: u64,
    ) -> Option<PowerEvent> {
        self.set_tether_state_inner(state, source, mono_ms, unix_s, None)
    }

    fn set_tether_state_inner(
        &mut self,
        state: TetherState,
        source: &str,
        mono_ms: u64,
        unix_s: u64,
        pending: Option<&mut PendingPowerIo>,
    ) -> Option<PowerEvent> {
        let prev = self.snapshot.tether_state;
        let prev_src = self.snapshot.tether_source.clone();
        self.snapshot.tether_state = state;
        self.snapshot.tether_source = source.to_owned();
        let mut cleared_stale_charger = false;

        // Maintain strict separation between external-power/uncertain periods and eligible
        // battery-discharge calibration windows.
        match state {
            TetherState::Connected => {
                self.invalidate_calibration();
            }
            TetherState::Unknown => {
                if prev == TetherState::Connected {
                    self.invalidate_calibration();
                } else if self.calib_eligible
                    && self.snapshot.state == PowerState::Unknown
                    && self.calib_uncertain_since_ms.is_none()
                {
                    self.calib_uncertain_since_ms = Some(mono_ms);
                }
            }
            TetherState::Disconnected => {
                let mut cycle_reset_done = false;
                if self.restored_charging_estimator {
                    self.restored_charging_estimator = false;
                    if !self.snapshot.state.is_on_charger() {
                        self.charge_overpotential_v = 0.0;
                        self.charge_anchor_v = 0.0;
                        self.charge_alert_latched = false;
                        self.charge_alert_latched_soc_pct = None;
                        self.snapshot.charge_alert_reached = false;
                    }
                }
                if source == "gpio_switch" {
                    // Physical barrel-jack switch proves cord is removed: clear any latched charge
                    // alert immediately (even at high pack voltage where conservative charging
                    // tracking remains active for motion/discharge protection).
                    self.charge_alert_latched = false;
                    self.charge_alert_latched_soc_pct = None;
                    self.snapshot.charge_alert_reached = false;
                }
                // If a physical switch proves the cord is unplugged, cancel any inferred-charging
                // false positive below CHARGER_HIGH_V (using the exact same V_EPS predicate as
                // high-voltage attach) so critical shutdown and discharge tracking stay accurate.
                if source == "gpio_switch"
                    && self.snapshot.state.is_on_charger()
                    && !self.has_high_charger_voltage()
                {
                    self.snapshot.state = PowerState::Discharging;
                    self.charge_overpotential_v = 0.0;
                    self.charge_anchor_v = 0.0;
                    self.restored_charging_estimator = false;
                    self.charge_alert_latched = false;
                    self.charge_alert_latched_soc_pct = None;
                    self.snapshot.charge_alert_reached = false;
                    self.full_since_ms = None;
                    self.prior_charge_plateau = None;
                    self.attach_suspected_baseline = None;
                    cleared_stale_charger = true;
                } else if source == "operator"
                    && self.can_operator_clear_inferred_charging_at(mono_ms)
                {
                    // Explicit operator unplug confirmation may clear a stale inferred Charging/
                    // Full state only after affirmative voltage/OCV drop below float and cycle
                    // peak. Remember the departed charging plateau and retain settled post-drop
                    // points in `idle_history` so rapid replug or return-to-plateau re-latches
                    // cleanly.
                    let was_full = self.snapshot.state == PowerState::Full;
                    let departed_plateau = self.departed_charging_plateau(mono_ms);
                    self.snapshot.state = PowerState::Unknown;
                    self.full_since_ms = None;
                    self.pending_transition = None;
                    self.attach_suspected_baseline = None;
                    cleared_stale_charger = true;
                    if self.snapshot.samples > 0 {
                        self.reset_cycle(mono_ms, self.snapshot.ema_v);
                        self.prior_charge_plateau = Some(departed_plateau);
                        cycle_reset_done = true;
                        let anchor_has_cur = self.has_fresh_bus_current();
                        let (tail_v, tail_ocv) = self
                            .idle_history
                            .back()
                            .map_or((self.idle_ema_v, self.idle_ocv_v), |p| (p.ema_v, p.ocv_v));
                        let anchor_ocv = if anchor_has_cur {
                            self.idle_ocv_v
                        } else {
                            tail_ocv
                        };
                        self.retain_post_detach_history(
                            mono_ms,
                            tail_v,
                            anchor_ocv,
                            anchor_has_cur,
                            departed_plateau,
                        );
                        if self.idle_history.is_empty() {
                            self.idle_history.push_back(IdleHistoryPoint {
                                mono_ms,
                                ema_v: self.idle_ema_v,
                                ocv_v: self.idle_ocv_v,
                                has_bus_current: self.has_fresh_bus_current(),
                                in_load_transient: mono_ms < self.load_transient_until_ms,
                                in_load_decrease_transient: mono_ms
                                    < self.load_decrease_transient_until_ms,
                            });
                            self.last_history_ms = Some(mono_ms);
                        }
                        self.refresh_last_settled_baseline_from_history();
                    }
                    if prev != TetherState::Disconnected
                        && self.snapshot.samples > 0
                        && (was_full || self.snapshot.ema_v >= CALIBRATION_START_MIN_V)
                    {
                        self.start_calibration_window(self.snapshot.ema_v);
                    }
                }
                if prev != TetherState::Disconnected {
                    if !cycle_reset_done
                        && (prev == TetherState::Connected || cleared_stale_charger)
                        && self.snapshot.samples > 0
                    {
                        // Reset cycle counters when leaving external power so wall-powered load
                        // never contaminates the unplugged cycle or calibration.
                        self.reset_cycle(mono_ms, self.snapshot.ema_v);
                        cycle_reset_done = true;
                    }
                    if self.snapshot.samples > 0
                        && !self.snapshot.state.is_on_charger()
                        && self.snapshot.ema_v >= CALIBRATION_START_MIN_V
                        && !self.calib_eligible
                    {
                        if !cycle_reset_done
                            && prev == TetherState::Unknown
                            && self.snapshot.state == PowerState::Unknown
                        {
                            self.reset_cycle(mono_ms, self.snapshot.ema_v);
                        }
                        self.start_calibration_window(self.snapshot.ema_v);
                    } else if self.calib_eligible {
                        self.calib_uncertain_since_ms = None;
                    }
                }
            }
        }

        if prev == state && prev_src == source && !cleared_stale_charger {
            return None;
        }
        let mut emitted = Vec::new();
        self.push_event_inner(
            &mut emitted,
            PowerEvent {
                unix_s,
                mono_ms,
                kind: PowerEventKind::TetherChanged,
                v_volts: self.snapshot.v_volts,
                prev_v_volts: None,
                detail: format!("{} -> {} (source={source})", prev.as_str(), state.as_str()),
            },
            pending,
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
            let persisted = self.state_path.as_deref().and_then(load_persisted_state);
            if let Some(ref ps) = persisted
                && ps.version >= 3
                && ps.usable_wh.is_finite()
                && (MIN_USABLE_PACK_WH..=MAX_USABLE_PACK_WH).contains(&ps.usable_wh)
            {
                self.usable_wh = ps.usable_wh;
                self.soc_calibrated = ps.soc_calibrated;
            }
            let high_v_boot = v_volts >= CHARGER_HIGH_V - V_EPS;
            let (tether_state, tether_source) =
                if high_v_boot && self.snapshot.tether_source != "gpio_switch" {
                    (TetherState::Connected, "inferred_charging".to_owned())
                } else {
                    (
                        self.snapshot.tether_state,
                        self.snapshot.tether_source.clone(),
                    )
                };
            let mut cycle_ah = 0.0;
            let mut cycle_wh = 0.0;
            let mut cycle_start_v = v_volts;
            let mut cycle_duration_s = 0u64;
            let mut restored_soc: Option<f64> = None;
            let mut restored_charge_anchor: Option<(f64, f64)> = None;
            self.invalidate_calibration();
            if !high_v_boot
                && tether_state == TetherState::Disconnected
                && v_volts >= CALIBRATION_START_MIN_V
            {
                self.start_calibration_window(v_volts);
            }
            self.cycle_duration_offset_s = 0;
            if let Some(ref ps) = persisted {
                let age_s = unix_s.saturating_sub(ps.saved_unix_s);
                let v_close = (v_volts - ps.last_v_volts).abs() <= PERSIST_SOC_MAX_V_DIFF;
                if age_s <= PERSIST_SOC_MAX_AGE_S && v_close && ps.soc_pct.is_finite() {
                    restored_soc = Some(ps.soc_pct.clamp(0.0, 100.0));
                }
                let persisted_was_charging =
                    ps.last_state.is_on_charger() || ps.charging_estimator_active;
                if age_s <= PERSIST_CYCLE_MAX_AGE_S
                    && v_close
                    && persisted_was_charging
                    && tether_state != TetherState::Disconnected
                    && v_volts >= ps.last_v_volts - RESTORED_CHARGE_MAX_DROP_V - V_EPS
                {
                    let anchor_pair = if ps.charge_overpotential_v.is_finite()
                        && ps.charge_overpotential_v > 0.0
                        && ps.charge_anchor_v.is_finite()
                        && ps.charge_anchor_v > 5.0
                    {
                        Some((
                            ps.charge_overpotential_v
                                .clamp(0.0, MAX_CHARGE_OVERPOTENTIAL_V),
                            ps.charge_anchor_v,
                        ))
                    } else {
                        restored_soc.map(|prev| {
                            (
                                (v_volts - estimate_ocv_from_soc(prev))
                                    .clamp(0.0, MAX_CHARGE_OVERPOTENTIAL_V),
                                v_volts,
                            )
                        })
                    };
                    restored_charge_anchor = anchor_pair;
                }
                if age_s <= PERSIST_CYCLE_MAX_AGE_S
                    && v_close
                    && (high_v_boot == ps.last_state.is_on_charger())
                {
                    cycle_ah = ps.cycle_ah.max(0.0);
                    cycle_wh = ps.cycle_wh.max(0.0);
                    cycle_start_v = if ps.cycle_start_v > 5.0 {
                        ps.cycle_start_v
                    } else {
                        v_volts
                    };
                    cycle_duration_s = ps.cycle_duration_s;
                    self.cycle_duration_offset_s = ps.cycle_duration_s;
                    let persisted_calib_ok =
                        ps.calib_eligible || (ps.version == 1 && ps.full_start_anchor);
                    if !high_v_boot
                        && !persisted_was_charging
                        && tether_state != TetherState::Connected
                        && persisted_calib_ok
                    {
                        self.calib_eligible = true;
                        self.calib_discharge_wh = if ps.version >= 2 {
                            ps.calib_discharge_wh.max(0.0)
                        } else {
                            cycle_wh
                        };
                        self.calib_start_v = if ps.calib_start_v > 5.0 {
                            ps.calib_start_v
                        } else {
                            cycle_start_v
                        };
                        if tether_state == TetherState::Unknown {
                            self.calib_uncertain_since_ms = Some(mono_ms);
                        }
                    }
                }
            }
            let level = initial_level(v_volts);
            let boot_state = if high_v_boot {
                PowerState::Charging
            } else {
                PowerState::Unknown
            };
            if level == BatteryLevel::Critical && !boot_state.is_on_charger() {
                self.critical_since_ms = Some(mono_ms);
                self.critical_samples = 1;
            }
            self.snapshot = PowerSnapshot {
                state: boot_state,
                level,
                v_volts,
                ema_v: v_volts,
                min_v: v_volts,
                max_v: v_volts,
                dv_dt_v_per_min: 0.0,
                samples: 1,
                last_mono_ms: mono_ms,
                last_unix_s: unix_s,
                cycle_duration_s,
                cycle_start_v,
                cycle_ah,
                cycle_wh,
                tether_state,
                tether_source,
                soc_pct: 0.0,
                remaining_wh: 0.0,
                remaining_minutes: None,
                remaining_to_low_wh: 0.0,
                remaining_to_low_minutes: None,
                ema_load_w: None,
                soc_calibrated: self.soc_calibrated,
                usable_wh: self.usable_wh,
                // Wait for fresh confirmation samples before arming the shutdown countdown.
                critical_shutdown_in_s: None,
                charge_alert_soc_pct: self.charge_alert_soc_pct,
                charge_alert_reached: false,
            };
            self.fast_ema_v = v_volts;
            self.idle_ema_v = v_volts;
            self.cycle_peak_v = v_volts;
            self.cumulative_bus_wh = 0.0;
            self.last_frame_current_a = current_a.filter(|a| a.is_finite() && *a >= 0.0);
            if self.last_frame_current_a.is_some() {
                self.last_valid_current_ms = Some(mono_ms);
                self.valid_current_since_ms = Some(mono_ms);
            } else {
                self.valid_current_since_ms = None;
            }
            self.update_bus_load_ema(current_a, power_w, true);
            if let Some(w) = power_w
                && w.is_finite()
                && w > 0.0
            {
                self.load_baseline_w = Some(w);
            }
            let init_ocv = v_volts + self.current_for_ocv() * PACK_R_INT_OHM;
            self.idle_ocv_v = init_ocv;
            self.cycle_peak_ocv_v = init_ocv;
            self.sustained_peak = None;
            self.ever_moved = !motors_idle;
            if boot_state.is_on_charger() {
                self.restored_charging_estimator = false;
                if let Some((op, anchor)) = restored_charge_anchor {
                    self.charge_overpotential_v = op;
                    self.charge_anchor_v = anchor;
                } else if let Some(prev) = restored_soc {
                    self.charge_overpotential_v = (v_volts - estimate_ocv_from_soc(prev))
                        .clamp(0.0, MAX_CHARGE_OVERPOTENTIAL_V);
                    self.charge_anchor_v = v_volts;
                } else {
                    self.charge_overpotential_v = DEFAULT_CHARGE_OVERPOTENTIAL_V;
                    self.charge_anchor_v =
                        v_volts.min(CHARGE_CV_TAPER_TOP_V - CHARGE_TAPER_MIN_SPAN_V);
                }
            } else if let Some((op, anchor)) = restored_charge_anchor
                && restored_soc.is_some()
            {
                self.restored_charging_estimator = true;
                self.charge_overpotential_v = op;
                self.charge_anchor_v = anchor;
            } else {
                self.restored_charging_estimator = false;
                self.charge_overpotential_v = 0.0;
                self.charge_anchor_v = 0.0;
            }
            self.soc_attach_freeze_since_ms = None;
            self.update_soc_estimate(true, 0.0, 0.0, mono_ms, boot_state, true, restored_soc);
            let persisted_alert_latched = self.charge_alert_soc_pct.is_some_and(|cur_target| {
                restored_charge_anchor.is_some()
                    && persisted.as_ref().is_some_and(|ps| {
                        ps.charge_alert_latched
                            && (ps
                                .charge_alert_latched_soc_pct
                                .is_some_and(|saved| saved >= cur_target - 1e-6)
                                || self.snapshot.soc_pct >= cur_target
                                || boot_state == PowerState::Full)
                    })
            });
            let boot_already_charged = boot_state.is_on_charger()
                && self.charge_alert_soc_pct.is_some_and(|target| {
                    self.snapshot.soc_pct >= target || boot_state == PowerState::Full
                });
            self.charge_alert_latched = persisted_alert_latched || boot_already_charged;
            self.charge_alert_latched_soc_pct = if self.charge_alert_latched {
                if boot_state == PowerState::Full {
                    Some(100.0)
                } else {
                    persisted
                        .as_ref()
                        .and_then(|ps| ps.charge_alert_latched_soc_pct)
                        .or(self.charge_alert_soc_pct)
                }
            } else {
                None
            };
            self.snapshot.charge_alert_reached = self.charge_alert_latched
                && (self.snapshot.state.is_on_charger() || self.restored_charging_estimator);
            if motors_idle {
                self.idle_since_ms = Some(mono_ms);
                self.idle_history.push_back(IdleHistoryPoint {
                    mono_ms,
                    ema_v: v_volts,
                    ocv_v: init_ocv,
                    has_bus_current: self.has_fresh_bus_current(),
                    in_load_transient: false,
                    in_load_decrease_transient: false,
                });
                self.last_history_ms = Some(mono_ms);
                self.medium_history.push_back((mono_ms, init_ocv, 0.0));
                self.last_medium_history_ms = Some(mono_ms);
            }
            let persist_note = if restored_soc.is_some() {
                format!(", restored soc={:.1}%", self.snapshot.soc_pct)
            } else {
                String::new()
            };
            self.push_event(
                &mut emitted,
                PowerEvent {
                    unix_s,
                    mono_ms,
                    kind: PowerEventKind::Boot,
                    v_volts,
                    prev_v_volts: None,
                    detail: format!(
                        "initial {:.2} V (charging_estimate={}, level={}, tether={}{})",
                        v_volts,
                        self.snapshot.state.as_str(),
                        self.snapshot.level.as_str(),
                        self.snapshot.tether_state.as_str(),
                        persist_note
                    ),
                },
            );
            self.save_state();
            return emitted;
        }

        // Integrate DC bus Ah / Wh over clean sample intervals (<= 5 s gap).
        let mut delta_wh = 0.0;
        let prev_gap_ms = self.prev_sample_ms.map(|p| mono_ms.saturating_sub(p));
        if let Some(dt_ms) = prev_gap_ms {
            if dt_ms > CRITICAL_TELEMETRY_STALE_MS && self.snapshot.level == BatteryLevel::Critical
            {
                // A telemetry outage must not retroactively advance the critical shutdown timer.
                self.critical_since_ms = Some(mono_ms);
                self.critical_samples = 0;
                self.critical_grace_started_ms = None;
                self.critical_grace_used_ms = 0;
            }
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
                    delta_wh = w * dt_h;
                    self.snapshot.cycle_wh += delta_wh;
                    self.cumulative_bus_wh += delta_wh;
                }
            }
        }
        self.prev_sample_ms = Some(mono_ms);

        // Accumulate eligible battery-discharge calibration energy separately from bus load so
        // wall-powered/docked or uncertain intervals never inflate learned pack capacity.
        if self.snapshot.state.is_on_charger()
            || self.snapshot.tether_state == TetherState::Connected
        {
            self.invalidate_calibration();
        } else if self.calib_eligible {
            if self.snapshot.tether_state == TetherState::Disconnected
                || self.snapshot.state == PowerState::Discharging
            {
                self.calib_uncertain_since_ms = None;
                if delta_wh > 0.0 {
                    self.calib_discharge_wh += delta_wh;
                }
            } else {
                let u0 = *self.calib_uncertain_since_ms.get_or_insert(mono_ms);
                if mono_ms.saturating_sub(u0) > CALIBRATION_MAX_UNCERTAIN_MS {
                    self.invalidate_calibration();
                }
            }
        }

        let prev_power_state = self.snapshot.state;
        let telemetry_gap = prev_gap_ms.is_some_and(|dt| dt > TELEMETRY_GAP_RESET_MS);
        if telemetry_gap {
            // A multi-second telemetry outage must never advance or confirm an in-flight transition
            // debounce, nor carry stale pre-outage dip values into the first recovered sample.
            self.pending_transition = None;
            self.full_since_ms = None;
            self.synced_current_streak = 0;
            self.valid_current_since_ms = None;
            self.idle_current_a = None;
            self.float_flat = None;
            self.float_ema_window.clear();
            self.standby_wake = None;
            self.active_awake_since_ms = None;
            self.last_idle_point = None;
            self.prev_idle_point = None;
            if !self.snapshot.state.is_on_charger() && !self.has_gpio_disconnected() {
                // Keep an unresolved `post_gap_baseline` across chained outages so an intermediate
                // elevated recovery plateau (e.g. 11.40 -> gap -> 11.60 -> gap -> 11.78) can never
                // overwrite the original lower baseline. Only lower it if a genuinely lower
                // settled baseline was observed before this gap.
                if let Some((prev_base, _)) = self.post_gap_baseline {
                    let chosen = match self.last_settled_baseline.take() {
                        Some(new_base)
                            if new_base.ema_v < prev_base.ema_v - V_EPS
                                && (!(new_base.has_bus_current && prev_base.has_bus_current)
                                    || new_base.ocv_v < prev_base.ocv_v - V_EPS) =>
                        {
                            new_base
                        }
                        _ => prev_base,
                    };
                    self.post_gap_baseline = Some((chosen, mono_ms));
                } else if let Some(base) = self.last_settled_baseline.take() {
                    self.post_gap_baseline = Some((base, mono_ms));
                }
            }
        }

        // Smooth instantaneous ADC noise (EMA alpha=0.18 at ~20 Hz ≈ 0.25 s time constant), plus
        // fast phase-matched voltage EMA (alpha=0.30, matching `idle_current_a`) on every frame.
        self.snapshot.samples += 1;
        self.snapshot.v_volts = v_volts;
        self.snapshot.ema_v = if telemetry_gap {
            v_volts
        } else {
            0.82 * self.snapshot.ema_v + 0.18 * v_volts
        };
        self.fast_ema_v = if telemetry_gap {
            v_volts
        } else {
            0.70 * self.fast_ema_v + 0.30 * v_volts
        };
        self.snapshot.min_v = self.snapshot.min_v.min(v_volts);
        self.snapshot.max_v = self.snapshot.max_v.max(v_volts);
        self.snapshot.last_mono_ms = mono_ms;
        self.snapshot.last_unix_s = unix_s;
        self.snapshot.cycle_duration_s =
            self.cycle_duration_offset_s + mono_ms.saturating_sub(self.cycle_started_ms) / 1000;
        let valid_current_in_frame = current_a.is_some_and(|a| a.is_finite() && a >= 0.0);
        let prev_valid_current_ms = self.last_valid_current_ms;
        self.last_frame_current_a = current_a.filter(|a| a.is_finite() && *a >= 0.0);
        if valid_current_in_frame {
            self.last_valid_current_ms = Some(mono_ms);
            self.valid_current_since_ms.get_or_insert(mono_ms);
        } else {
            self.valid_current_since_ms = None;
        }
        let unexpected_current_loss = self.ever_saw_bus_current && !valid_current_in_frame;
        if unexpected_current_loss && self.snapshot.state.is_on_charger() {
            self.last_charging_current_loss_ms = Some(mono_ms);
        }
        let (current_step_inc, current_step_dec) = current_a
            .filter(|a| a.is_finite() && *a >= 0.0)
            .map_or((false, false), |a| {
                let inc = self.prev_current_a.is_some_and(|pa| a - pa >= LOAD_STEP_A);
                let dec = self.prev_current_a.is_some_and(|pa| pa - a >= LOAD_STEP_A);
                self.prev_current_a = Some(a);
                (inc, dec)
            });
        self.update_bus_load_ema(current_a, power_w, telemetry_gap);

        let mut ran_idle_state_update = false;
        if !motors_idle {
            // Motors drawing load sag the battery pack; pause charger attach/detach confirmation
            // until the bus settles back to rest, while preserving a pre-motion settled baseline
            // so post-drive charger attachment still vetoes immediately on frame 1.
            self.ever_moved = true;
            self.last_motion_ms = Some(mono_ms);
            if self.pre_motion_baseline.is_none()
                && !self.snapshot.state.is_on_charger()
                && !self.has_gpio_disconnected()
            {
                self.pre_motion_baseline = self.last_settled_baseline;
            }
            self.idle_since_ms = None;
            self.full_since_ms = None;
            self.pending_transition = None;
            self.float_flat = None;
            self.float_ema_window.clear();
            self.standby_wake = None;
            self.active_awake_since_ms = None;
            self.last_idle_point = None;
            self.prev_idle_point = None;
        } else {
            let idle_start = *self.idle_since_ms.get_or_insert(mono_ms);
            let idle_for_ms = mono_ms.saturating_sub(idle_start);
            let settle_ms = if self.ever_moved { IDLE_SETTLE_MS } else { 0 };
            if idle_for_ms >= settle_ms {
                // Track measured electrical load steps separately from unexpected INA219 loss/
                // overflow, and distinguish load decreases (which can mimic upward attach via IR
                // rebound) from load increases (which can only sag voltage downward).
                if unexpected_current_loss {
                    self.last_current_loss_ms = Some(mono_ms);
                }
                let mut load_increased = current_step_inc;
                let mut load_decreased = current_step_dec;
                if let Some(w) = power_w
                    && w.is_finite()
                    && w > 0.0
                {
                    if let Some(base) = self.load_baseline_w {
                        if w - base >= LOAD_STEP_W {
                            load_increased = true;
                        } else if base - w >= LOAD_STEP_W {
                            load_decreased = true;
                        }
                        self.load_baseline_w = Some(0.95 * base + 0.05 * w);
                    } else {
                        self.load_baseline_w = Some(w);
                    }
                }
                let load_stepped = load_increased || load_decreased;
                if load_decreased {
                    self.last_load_decrease_ms = Some(mono_ms);
                    self.load_decrease_transient_until_ms =
                        mono_ms.saturating_add(LOAD_STEP_SETTLE_MS);
                }
                if load_stepped {
                    self.last_load_step_ms = Some(mono_ms);
                    self.load_transient_until_ms = mono_ms.saturating_add(LOAD_STEP_SETTLE_MS);
                    // Only clear pending raw-voltage transitions vulnerable to the step direction;
                    // IR-compensated OCV transitions and already-suspected fast attachments
                    // tolerate camera load steps and brief INA219 dropouts.
                    if self.pending_transition.is_some_and(|(k, _, _)| {
                        let keep = matches!(
                            k,
                            PendingStateKind::AttachFastOcv
                                | PendingStateKind::AttachMedium
                                | PendingStateKind::DetachFastOcv
                                | PendingStateKind::DetachMedium
                                | PendingStateKind::DischargeMediumFromUnknown
                        ) || (!load_decreased
                            && matches!(
                                k,
                                PendingStateKind::AttachFast | PendingStateKind::AttachSlope
                            ))
                            || (matches!(
                                k,
                                PendingStateKind::AttachSlope | PendingStateKind::DetachSlope
                            ) && self.has_fresh_bus_current())
                            || (k == PendingStateKind::AttachFast
                                && self.attach_suspected_baseline.is_some());
                        !keep
                    }) {
                        self.pending_transition = None;
                    }
                } else if unexpected_current_loss
                    && self.pending_transition.is_some_and(|(k, _, _)| {
                        matches!(
                            k,
                            PendingStateKind::DetachFast
                                | PendingStateKind::DetachSlope
                                | PendingStateKind::DischargeFromUnknown
                        )
                    })
                {
                    self.pending_transition = None;
                }
                self.idle_ema_v = if telemetry_gap {
                    v_volts
                } else {
                    0.70 * self.idle_ema_v + 0.30 * v_volts
                };
                self.cycle_peak_v = self.cycle_peak_v.max(self.idle_ema_v);
                self.idle_ocv_v = self.idle_ema_v + self.current_for_ocv() * PACK_R_INT_OHM;
                self.cycle_peak_ocv_v = self.cycle_peak_ocv_v.max(self.idle_ocv_v);

                let in_load_now = mono_ms < self.load_transient_until_ms;
                let has_cur_now = self.has_fresh_bus_current();
                if self.snapshot.state.is_on_charger()
                    && has_cur_now
                    && let Some(i) = self.idle_current_a
                {
                    self.cycle_min_idle_current_a =
                        Some(self.cycle_min_idle_current_a.map_or(i, |prev| prev.min(i)));
                }
                let in_cv_now = self.has_high_charger_voltage()
                    || v_volts >= CHARGER_HIGH_V - V_EPS
                    || self.idle_ema_v >= CHARGER_HIGH_V - V_EPS;
                if !self.low_power_standby
                    && !telemetry_gap
                    && !in_cv_now
                    && has_cur_now
                    && self
                        .idle_current_a
                        .is_some_and(|i| i >= STANDBY_ACTIVE_LOAD_MIN_A - CURRENT_EMA_EPS)
                    && self
                        .last_frame_current_a
                        .is_some_and(|ic| ic >= STANDBY_ACTIVE_LOAD_MIN_A)
                {
                    self.active_awake_since_ms.get_or_insert(mono_ms);
                } else if self.low_power_standby
                    || telemetry_gap
                    || in_cv_now
                    || !has_cur_now
                    || self
                        .idle_current_a
                        .is_some_and(|i| i < STANDBY_ACTIVE_LOAD_MIN_A - CURRENT_EMA_EPS)
                {
                    self.active_awake_since_ms = None;
                }

                self.update_standby_wake_state(
                    mono_ms,
                    v_volts,
                    has_cur_now,
                    prev_valid_current_ms,
                );

                // Conservatively track downward float plateaus (>= 12.12 V) once either:
                //  1. raw `v_volts` stays flat within 0.005 V for >= 700 ms (crisp float dwells
                //     while rejecting 5–20 s quantized unplug ramps even under jitter), OR
                //  2. `idle_ema_v` stays within 0.014 V span and <= 0.010 V net decline across a
                //     sliding 800 ms window (captures realistic ±0.01 V ADC ripple while rejecting
                //     5–20 s continuous unplug ramps).
                let in_float_band = self.snapshot.state.is_on_charger()
                    && self.pending_transition.is_none()
                    && v_volts >= FLOAT_CHARGE_MIN_V - V_EPS;
                let mut flat = false;
                if in_float_band {
                    let (fmin, fmax, fsince) = match self.float_flat {
                        Some((lo, hi, since))
                            if hi.max(v_volts) - lo.min(v_volts) <= 0.005 + V_EPS =>
                        {
                            (lo.min(v_volts), hi.max(v_volts), since)
                        }
                        _ => (v_volts, v_volts, mono_ms),
                    };
                    self.float_flat = Some((fmin, fmax, fsince));
                    let raw_flat = mono_ms.saturating_sub(fsince) >= FLOAT_FLAT_MIN_MS;

                    self.float_ema_window.push_back((mono_ms, self.idle_ema_v));
                    while self.float_ema_window.len() >= 2
                        && mono_ms.saturating_sub(self.float_ema_window[1].0)
                            >= FLOAT_EMA_FLAT_MIN_MS
                    {
                        self.float_ema_window.pop_front();
                    }
                    let ema_flat = self.float_ema_window.front().is_some_and(|&(t0, first_v)| {
                        if mono_ms.saturating_sub(t0) < FLOAT_EMA_FLAT_MIN_MS
                            || self.float_ema_window.len() < MIN_CONFIRM_SAMPLES as usize
                        {
                            return false;
                        }
                        let mut lo = f64::INFINITY;
                        let mut hi = f64::NEG_INFINITY;
                        for &(_, ev) in &self.float_ema_window {
                            lo = lo.min(ev);
                            hi = hi.max(ev);
                        }
                        let net_drop = first_v - self.idle_ema_v;
                        hi - lo <= 0.014 + V_EPS && net_drop <= 0.010 + V_EPS
                    });

                    flat = (raw_flat || ema_flat)
                        && self.idle_ema_v >= FLOAT_CHARGE_MIN_V - V_EPS
                        && (self.idle_ema_v - v_volts).abs() <= 0.02;

                    if flat {
                        let est_ocv = if has_cur_now {
                            self.idle_ocv_v
                        } else {
                            self.idle_ema_v
                        };
                        self.lower_float_plateau(
                            self.idle_ema_v,
                            est_ocv,
                            has_cur_now,
                            mono_ms,
                            false,
                        );
                    }
                } else {
                    self.float_flat = None;
                    self.float_ema_window.clear();
                }

                // Independently manage `latest_charging_plateau` (used strictly for rapid-replug
                // veto, never to loosen detach):
                //  - On flat, converged frames inside the raw float band (>= 300 ms continuous
                //    valid current), recover an overflowed plateau or track equal-or-lower
                //    synchronized OCV without ever raising an established measured plateau.
                //  - Otherwise, if fresh synchronized V+I on the charger establishes a materially
                //    lower instantaneous OCV than an existing measured plateau — either inside the
                //    raw float band (e.g. non-flat ripple or unconverged EMA) or under a loaded
                //    float below 12.12 V whose compensated OCV still meets the measured float
                //    floor (outside an active standby-wake unplug candidate) — mark that elevated
                //    replug reference stale so rapid replug falls back conservatively without
                //    altering `latest_float_plateau`.
                if self.snapshot.state.is_on_charger()
                    && self.pending_transition.is_none()
                    && let Some(inst_cur) = self.last_frame_current_a
                    && let Some(prev_plat) = self.latest_charging_plateau
                {
                    let inst_ocv = v_volts + inst_cur * PACK_R_INT_OHM;
                    let converged = (self.idle_ocv_v - inst_ocv).abs() <= 0.015 + V_EPS;
                    let stale_after_loss = self
                        .last_charging_current_loss_ms
                        .is_some_and(|loss_ms| loss_ms >= prev_plat.mono_ms);
                    let needs_update = !prev_plat.has_bus_current
                        || self.idle_ocv_v < prev_plat.ocv_v - V_EPS
                        || (stale_after_loss && self.idle_ocv_v <= prev_plat.ocv_v + V_EPS);
                    let lower_than_prev = if prev_plat.has_bus_current {
                        inst_ocv < prev_plat.ocv_v - 0.015 - V_EPS
                    } else {
                        inst_ocv - REPLUG_PLATEAU_TOL_V < prev_plat.ema_v - V_EPS
                    };
                    if has_cur_now
                        && flat
                        && needs_update
                        && converged
                        && self
                            .valid_current_since_ms
                            .is_some_and(|since| mono_ms.saturating_sub(since) >= 300)
                    {
                        let peak_ocv = self
                            .sustained_peak
                            .map_or(self.cycle_peak_ocv_v, |(_, so, _)| {
                                so.max(self.cycle_peak_ocv_v)
                            });
                        if self.idle_ocv_v <= peak_ocv + V_EPS {
                            self.record_charging_plateau(ChargePlateau {
                                ema_v: self.idle_ema_v,
                                ocv_v: self.idle_ocv_v,
                                has_bus_current: true,
                                mono_ms,
                                allow_exact_float_return: false,
                            });
                        }
                    } else if lower_than_prev
                        && (in_float_band
                            || (self.standby_wake.is_none()
                                && inst_ocv >= self.float_charge_min_ocv_v() - V_EPS))
                    {
                        self.last_charging_current_loss_ms = Some(
                            self.last_charging_current_loss_ms
                                .map_or(mono_ms, |prev| prev.max(mono_ms)),
                        );
                        self.stale_replug_ocv_cap_v = Some(
                            self.stale_replug_ocv_cap_v
                                .map_or(inst_ocv, |prev| prev.min(inst_ocv)),
                        );
                    }
                }

                let should_record = self
                    .last_history_ms
                    .is_none_or(|prev| mono_ms.saturating_sub(prev) >= HISTORY_SAMPLE_MS);
                if should_record {
                    self.idle_history.push_back(IdleHistoryPoint {
                        mono_ms,
                        ema_v: self.idle_ema_v,
                        ocv_v: self.idle_ocv_v,
                        has_bus_current: has_cur_now,
                        in_load_transient: in_load_now,
                        in_load_decrease_transient: mono_ms < self.load_decrease_transient_until_ms,
                    });
                    self.last_history_ms = Some(mono_ms);
                    while self
                        .idle_history
                        .front()
                        .is_some_and(|p| mono_ms.saturating_sub(p.mono_ms) > HISTORY_WINDOW_MS)
                    {
                        self.idle_history.pop_front();
                    }
                    // Update paired 3-sample sustained peak, settled baseline, and charging plateau.
                    let hlen = self.idle_history.len();
                    if hlen >= SUSTAINED_BASELINE_SAMPLES {
                        let w = [
                            self.idle_history[hlen - 3],
                            self.idle_history[hlen - 2],
                            self.idle_history[hlen - 1],
                        ];
                        if w[2].mono_ms.saturating_sub(w[0].mono_ms)
                            <= SUSTAINED_BASELINE_MAX_SPAN_MS
                        {
                            let min_pt = w
                                .iter()
                                .copied()
                                .min_by(|a, b| a.ema_v.total_cmp(&b.ema_v))
                                .unwrap();
                            let max_v = w.iter().map(|p| p.ema_v).fold(f64::NEG_INFINITY, f64::max);
                            let min_ocv = w.iter().map(|p| p.ocv_v).fold(f64::INFINITY, f64::min);
                            let max_ocv =
                                w.iter().map(|p| p.ocv_v).fold(f64::NEG_INFINITY, f64::max);
                            let paired_ocv = min_ocv.min(min_pt.ocv_v);
                            let no_transient = w.iter().all(|p| !p.in_load_transient);
                            let steady =
                                (max_v - min_pt.ema_v) <= 0.02 && (max_ocv - min_ocv) <= 0.02;
                            let all_cur = w.iter().all(|p| p.has_bus_current);
                            let raised_peak = no_transient
                                && self
                                    .sustained_peak
                                    .is_none_or(|(pv, _, _)| min_pt.ema_v > pv);
                            if raised_peak {
                                self.sustained_peak =
                                    Some((min_pt.ema_v, paired_ocv, w[2].mono_ms));
                                // Only raise `latest_float_plateau` when the cycle itself reaches
                                // a genuinely new 3-sample sustained peak inside the float/CV band
                                // (never letting a short mid-cycle spike aligned with the 1 Hz
                                // sampler overwrite an already-lowered float plateau).
                                if self.snapshot.state.is_on_charger()
                                    && self.pending_transition.is_none()
                                    && min_pt.ema_v >= FLOAT_CHARGE_MIN_V - V_EPS
                                {
                                    self.latest_float_plateau = Some(ChargePlateau {
                                        ema_v: min_pt.ema_v,
                                        ocv_v: if all_cur { paired_ocv } else { min_pt.ema_v },
                                        has_bus_current: all_cur,
                                        mono_ms: w[2].mono_ms,
                                        allow_exact_float_return: false,
                                    });
                                }
                            }
                            // Retain a steady baseline corroborated by either no load transient OR
                            // synchronized voltage+current so a loaded unplug followed by a >30 s
                            // telemetry outage still preserves a trustworthy recovery baseline.
                            if steady && (no_transient || all_cur) {
                                self.last_settled_baseline = Some(SettledBaseline {
                                    ema_v: min_pt.ema_v,
                                    ocv_v: paired_ocv,
                                    has_bus_current: all_cur,
                                    p2_mono_ms: w[2].mono_ms,
                                });
                                if let Some((base, rec_ms)) = self.post_gap_baseline {
                                    let post_gap_window = w[0].mono_ms >= rec_ms;
                                    let settled_near_baseline = post_gap_window
                                        && min_pt.ema_v < base.ema_v + REPLUG_RETURN_RISE_V - V_EPS
                                        && (!(all_cur && base.has_bus_current)
                                            || paired_ocv
                                                < base.ocv_v + REPLUG_RETURN_RISE_OCV_V - V_EPS);
                                    let expired =
                                        mono_ms.saturating_sub(rec_ms) > SHORT_JUMP_MAX_AGE_MS;
                                    if (settled_near_baseline || expired)
                                        && self.attach_suspected_baseline.is_none()
                                    {
                                        self.post_gap_baseline = None;
                                    }
                                }
                                if self.pre_motion_baseline.is_some()
                                    && self.last_motion_ms.is_none_or(|m| w[0].mono_ms > m)
                                    && self.attach_suspected_baseline.is_none()
                                {
                                    self.pre_motion_baseline = None;
                                }
                            }
                            // Track settled float/CV plateaus (>= 12.12 V) monotonically, allow
                            // genuinely settled synchronized 3-sample windows to restore validity
                            // to an overflowed plateau, and keep departed charging plateaus backed
                            // by measured OCV whenever valid current recovers.
                            if steady
                                && self.snapshot.state.is_on_charger()
                                && self.pending_transition.is_none()
                            {
                                let recovering_invalid_float = all_cur
                                    && min_pt.ema_v >= FLOAT_CHARGE_MIN_V - V_EPS
                                    && self
                                        .latest_float_plateau
                                        .is_some_and(|p| !p.has_bus_current);
                                if (no_transient || recovering_invalid_float)
                                    && min_pt.ema_v >= FLOAT_CHARGE_MIN_V - V_EPS
                                {
                                    self.lower_float_plateau(
                                        min_pt.ema_v,
                                        paired_ocv,
                                        all_cur,
                                        w[2].mono_ms,
                                        true,
                                    );
                                    if raised_peak
                                        || (all_cur
                                            && self
                                                .latest_charging_plateau
                                                .is_some_and(|p| !p.has_bus_current))
                                    {
                                        self.record_charging_plateau(ChargePlateau {
                                            ema_v: min_pt.ema_v,
                                            ocv_v: paired_ocv,
                                            has_bus_current: all_cur,
                                            mono_ms: w[2].mono_ms,
                                            allow_exact_float_return: false,
                                        });
                                    }
                                } else if self.latest_charging_plateau.is_none()
                                    || (all_cur
                                        && self
                                            .latest_charging_plateau
                                            .is_some_and(|p| !p.has_bus_current))
                                    || (all_cur
                                        && self.standby_wake.is_none()
                                        && paired_ocv >= self.float_charge_min_ocv_v() - V_EPS
                                        && self.latest_charging_plateau.is_some_and(|p| {
                                            paired_ocv < p.ocv_v - V_EPS
                                                || (self
                                                    .last_charging_current_loss_ms
                                                    .is_some_and(|loss_ms| loss_ms >= p.mono_ms)
                                                    && paired_ocv <= p.ocv_v + V_EPS)
                                        }))
                                    || self.sustained_peak.is_none_or(|(pk_v, pk_ocv, _)| {
                                        (no_transient && min_pt.ema_v >= pk_v - 0.06 - V_EPS)
                                            || (all_cur && paired_ocv >= pk_ocv - 0.06 - V_EPS)
                                    })
                                {
                                    self.record_charging_plateau(ChargePlateau {
                                        ema_v: min_pt.ema_v,
                                        ocv_v: paired_ocv,
                                        has_bus_current: all_cur,
                                        mono_ms: w[2].mono_ms,
                                        allow_exact_float_return: false,
                                    });
                                }
                            }
                        }
                    }
                }
                let should_record_medium = self
                    .last_medium_history_ms
                    .is_none_or(|prev| mono_ms.saturating_sub(prev) >= MEDIUM_HISTORY_SAMPLE_MS);
                if should_record_medium {
                    if !self.ever_saw_bus_current || has_cur_now {
                        self.medium_history.push_back((
                            mono_ms,
                            self.idle_ocv_v,
                            self.cumulative_bus_wh,
                        ));
                        self.last_medium_history_ms = Some(mono_ms);
                    }
                    while self.medium_history.front().is_some_and(|&(t, _, _)| {
                        mono_ms.saturating_sub(t) > MEDIUM_HISTORY_WINDOW_MS
                    }) {
                        self.medium_history.pop_front();
                    }
                }
                self.update_slope_and_charger_state(
                    mono_ms,
                    unix_s,
                    idle_for_ms,
                    prev_gap_ms,
                    &mut emitted,
                );
                let idle_pt = IdleHistoryPoint {
                    mono_ms,
                    ema_v: self.idle_ema_v,
                    ocv_v: self.idle_ocv_v,
                    has_bus_current: has_cur_now,
                    in_load_transient: in_load_now,
                    in_load_decrease_transient: mono_ms < self.load_decrease_transient_until_ms,
                };
                if self
                    .last_idle_point
                    .is_some_and(|prev| prev.mono_ms < mono_ms)
                {
                    self.prev_idle_point = self.last_idle_point;
                }
                self.last_idle_point = Some(idle_pt);
                ran_idle_state_update = true;
            }
        }

        // Maintain conservative suspected-attachment persistence even while wheels are moving or
        // during the 3 s post-motion settling window (without committing ChargerAttached early).
        if !ran_idle_state_update {
            if self.snapshot.state.is_on_charger() || self.has_gpio_disconnected() {
                self.attach_suspected_baseline = None;
                self.post_gap_baseline = None;
                self.pre_motion_baseline = None;
            } else {
                self.attach_suspected_baseline = self.find_credible_attach_baseline(mono_ms);
            }
        }

        self.update_battery_level(mono_ms, unix_s, &mut emitted);
        if self.snapshot.level == BatteryLevel::Critical {
            self.critical_samples = self.critical_samples.saturating_add(1);
        } else {
            self.critical_samples = 0;
        }
        self.update_critical_countdown(mono_ms);
        let soc_dt_s = prev_gap_ms.map_or(0.0, |ms| (ms as f64 / 1000.0).min(MAX_SOC_SLEW_DT_S));
        self.update_soc_estimate(
            motors_idle,
            delta_wh,
            soc_dt_s,
            mono_ms,
            prev_power_state,
            false,
            None,
        );
        self.update_charge_target_alert(mono_ms, unix_s, &mut emitted);
        if !emitted.is_empty()
            || self
                .last_state_save_ms
                .is_none_or(|prev| mono_ms.saturating_sub(prev) >= STATE_SAVE_INTERVAL_MS)
        {
            self.save_state();
        }
        emitted
    }

    fn update_critical_countdown(&mut self, mono_ms: u64) {
        let credibly_recovered = self.snapshot.level != BatteryLevel::Critical
            || self.snapshot.state == PowerState::Full
            || self.snapshot.ema_v >= CHARGER_HIGH_V;

        if credibly_recovered {
            self.critical_since_ms = None;
            self.critical_grace_started_ms = None;
            self.critical_grace_used_ms = 0;
            self.shutdown_triggered = false;
            self.shutdown_retry_after_ms = None;
            self.snapshot.critical_shutdown_in_s = None;
            return;
        }

        let since = *self.critical_since_ms.get_or_insert(mono_ms);
        // Allow at most one bounded grace window for an inferred voltage rise while still
        // below `CRIT_EXIT_V`, and zero grace when a physical GPIO switch confirms unplugged.
        let inferred_rise_grace_eligible =
            !self.has_gpio_disconnected() && self.snapshot.state.is_on_charger();
        if inferred_rise_grace_eligible {
            if self.critical_grace_used_ms < CRITICAL_INFERRED_CHARGE_GRACE_MS {
                self.critical_grace_started_ms.get_or_insert(mono_ms);
                if self.active_critical_grace_ms(mono_ms) >= CRITICAL_INFERRED_CHARGE_GRACE_MS {
                    self.critical_grace_used_ms = CRITICAL_INFERRED_CHARGE_GRACE_MS;
                    self.critical_grace_started_ms = None;
                }
            }
        } else if let Some(g0) = self.critical_grace_started_ms.take() {
            self.critical_grace_used_ms = self
                .critical_grace_used_ms
                .saturating_add(mono_ms.saturating_sub(g0))
                .min(CRITICAL_INFERRED_CHARGE_GRACE_MS);
        }

        if self.critical_shutdown_secs == 0 || self.critical_samples < CRITICAL_CONFIRM_SAMPLES {
            self.snapshot.critical_shutdown_in_s = None;
        } else if let Some(retry_at) = self.shutdown_retry_after_ms {
            self.snapshot.critical_shutdown_in_s =
                Some(retry_at.saturating_sub(mono_ms).div_ceil(1000));
        } else {
            let effective_ms = mono_ms
                .saturating_sub(since)
                .saturating_sub(self.active_critical_grace_ms(mono_ms));
            let elapsed_s = effective_ms / 1000;
            self.snapshot.critical_shutdown_in_s =
                Some(self.critical_shutdown_secs.saturating_sub(elapsed_s));
        }
    }

    fn update_bus_load_ema(&mut self, current_a: Option<f64>, power_w: Option<f64>, initial: bool) {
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
            if !self.ever_saw_bus_current {
                self.ever_saw_bus_current = true;
                // Discard any estimated-load medium history recorded before the first measured
                // current so switching to measured OCV never fabricates a slow-CV rise against
                // the boot estimate.
                self.medium_history.clear();
                self.last_medium_history_ms = None;
            }
            self.ema_current_a = Some(match self.ema_current_a {
                Some(prev) if !initial => 0.95 * prev + 0.05 * a,
                _ => a,
            });
            self.idle_current_a = Some(match self.idle_current_a {
                Some(prev) if !initial => 0.70 * prev + 0.30 * a,
                _ => a,
            });
            self.synced_current_streak = if initial {
                1
            } else {
                self.synced_current_streak.saturating_add(1)
            };
        } else {
            // Missing or invalid (e.g. overflow) current breaks synchronized V+I OCV tracking.
            self.idle_current_a = None;
            self.synced_current_streak = 0;
        }
    }

    fn effective_current_a(&self) -> f64 {
        self.ema_current_a.unwrap_or_else(|| {
            self.ema_load_w.unwrap_or(DEFAULT_LOAD_W) / self.snapshot.ema_v.max(9.0)
        })
    }

    fn charging_target_soc(&self, v_ref: f64) -> f64 {
        let top_v = CHARGE_CV_TAPER_TOP_V.max(self.charge_anchor_v + CHARGE_TAPER_MIN_SPAN_V);
        let taper = ((top_v - v_ref) / (top_v - self.charge_anchor_v)).clamp(0.0, 1.0);
        let charging_ocv = v_ref - self.charge_overpotential_v * taper;
        estimate_soc_from_ocv(charging_ocv).min(MAX_CHARGING_SOC_BEFORE_FULL)
    }

    #[allow(clippy::too_many_arguments)]
    fn update_soc_estimate(
        &mut self,
        motors_idle: bool,
        delta_wh: f64,
        dt_s: f64,
        mono_ms: u64,
        prev_state: PowerState,
        initial: bool,
        restored_soc: Option<f64>,
    ) {
        // Compensate terminal voltage for IR drop (`V_ocv ≈ V_bus + I * R_int`) using matched
        // alpha=0.30 voltage/current filters so repeated load steps introduce zero phase-lag bias.
        // While charging (or carrying a recent warm-restarted charging anchor), subtract the
        // anchored charging overpotential instead and rate-limit upward progress by real dt.
        let i_ocv = self.current_for_ocv();
        let i_runtime = self.effective_current_a();
        let v_ref = if motors_idle {
            self.idle_ema_v
        } else {
            self.fast_ema_v
        };
        let raw_soc = estimate_soc_from_ocv(v_ref + i_ocv * PACK_R_INT_OHM);

        if self.restored_charging_estimator
            && (self.snapshot.state == PowerState::Discharging
                || self.snapshot.tether_state == TetherState::Disconnected
                || v_ref < self.charge_anchor_v - RESTORED_CHARGE_MAX_DROP_V - V_EPS)
        {
            self.restored_charging_estimator = false;
            if !self.snapshot.state.is_on_charger() {
                self.charge_overpotential_v = 0.0;
                self.charge_anchor_v = 0.0;
            }
        }

        let using_charging_model =
            self.snapshot.state.is_on_charger() || self.restored_charging_estimator;
        let short_attach_signal = !using_charging_model
            && (self.attach_suspected_baseline.is_some() || self.has_short_pending_attach());
        if !short_attach_signal {
            self.soc_attach_freeze_since_ms = None;
        }

        let smoothed_soc = if initial {
            if using_charging_model {
                match restored_soc {
                    Some(prev) => prev.clamp(0.0, 100.0),
                    None => self.charging_target_soc(v_ref),
                }
            } else {
                match restored_soc {
                    Some(prev) => 0.75 * prev + 0.25 * raw_soc,
                    None => raw_soc,
                }
            }
        } else if using_charging_model {
            if dt_s <= 0.0 {
                self.soc_exact_pct
            } else {
                // Separate conservative tether latching from fuel-gauge sanity: if sustained
                // sub-float voltage puts even discharge-compensated OCV below the gauge, follow
                // voltage downward so prolonged current loss cannot freeze the gauge at high SoC.
                let contradicts_charging = raw_soc
                    < self.soc_exact_pct - CHARGING_CONTRADICTION_DROP_PCT
                    && (v_ref < FLOAT_CHARGE_MIN_V - V_EPS
                        || self.snapshot.level != BatteryLevel::Ok);
                if contradicts_charging {
                    if self.restored_charging_estimator && !self.snapshot.state.is_on_charger() {
                        self.restored_charging_estimator = false;
                        self.charge_overpotential_v = 0.0;
                        self.charge_anchor_v = 0.0;
                    }
                    let alpha = 1.0 - (-dt_s / CHARGING_CONTRADICTION_DOWN_TAU_S).exp();
                    self.soc_exact_pct + (raw_soc - self.soc_exact_pct) * alpha
                } else if self.snapshot.state == PowerState::Full && prev_state == PowerState::Full
                {
                    let alpha = 1.0 - (-dt_s / FULL_SOC_TAU_S).exp();
                    let max_step = FULL_CONVERGE_SOC_PCT_PER_MIN * (dt_s / 60.0);
                    let step = ((100.0 - self.soc_exact_pct).max(0.0) * alpha).min(max_step);
                    (self.soc_exact_pct + step).min(100.0)
                } else {
                    let target_soc = self.charging_target_soc(v_ref);
                    if target_soc > self.soc_exact_pct {
                        let alpha = 1.0 - (-dt_s / CHARGE_SOC_TAU_S).exp();
                        let max_step = MAX_CHARGE_SOC_PCT_PER_MIN * (dt_s / 60.0);
                        let step = ((target_soc - self.soc_exact_pct) * alpha).min(max_step);
                        (self.soc_exact_pct + step).min(MAX_CHARGING_SOC_BEFORE_FULL)
                    } else {
                        self.soc_exact_pct
                    }
                }
            }
        } else {
            // Hybrid coulomb-counting + symmetric dt-based OCV anchor while discharging.
            let coulomb_soc = if delta_wh > 0.0 && self.usable_wh > 1.0 {
                (self.soc_exact_pct - (delta_wh / self.usable_wh) * 100.0).clamp(0.0, 100.0)
            } else {
                self.soc_exact_pct
            };
            let freeze_for_attach = if short_attach_signal && raw_soc > self.soc_exact_pct {
                let since = *self.soc_attach_freeze_since_ms.get_or_insert(mono_ms);
                mono_ms.saturating_sub(since) <= SOC_ATTACH_FREEZE_MAX_MS
            } else {
                false
            };
            if freeze_for_attach {
                // Hold SoC steady during bounded short-window charger-attach debounce so the
                // terminal voltage step cannot pull SoC upward before `ChargerAttached` commits.
                self.soc_exact_pct
            } else if dt_s <= 0.0 {
                coulomb_soc
            } else {
                let tau_s = if motors_idle {
                    OFF_CHARGER_IDLE_OCV_TAU_S
                } else {
                    OFF_CHARGER_MOVING_OCV_TAU_S
                };
                let alpha = 1.0 - (-dt_s / tau_s).exp();
                coulomb_soc + (raw_soc - coulomb_soc) * alpha
            }
        }
        .clamp(0.0, 100.0);

        self.soc_exact_pct = smoothed_soc;
        let remaining_wh = (smoothed_soc / 100.0) * self.usable_wh;
        let low_soc_pct = estimate_soc_from_ocv(LOW_ENTER_V + i_runtime * PACK_R_INT_OHM);
        let remaining_to_low_wh = ((smoothed_soc - low_soc_pct).max(0.0) / 100.0) * self.usable_wh;
        let load_w = self
            .ema_load_w
            .unwrap_or(DEFAULT_LOAD_W)
            .max(MIN_RUNTIME_LOAD_W);
        let (remaining_minutes, remaining_to_low_minutes) = if self.snapshot.state.is_on_charger() {
            (None, None)
        } else {
            (
                Some((remaining_wh / load_w) * 60.0),
                Some((remaining_to_low_wh / load_w) * 60.0),
            )
        };

        self.snapshot.soc_pct = (smoothed_soc * 10.0).round() / 10.0;
        self.snapshot.remaining_wh = (remaining_wh * 100.0).round() / 100.0;
        self.snapshot.remaining_minutes = remaining_minutes.map(|m| (m * 10.0).round() / 10.0);
        self.snapshot.remaining_to_low_wh = (remaining_to_low_wh * 100.0).round() / 100.0;
        self.snapshot.remaining_to_low_minutes =
            remaining_to_low_minutes.map(|m| (m * 10.0).round() / 10.0);
        self.snapshot.ema_load_w = self.ema_load_w.map(|w| (w * 100.0).round() / 100.0);
        self.snapshot.soc_calibrated = self.soc_calibrated;
        self.snapshot.usable_wh = (self.usable_wh * 100.0).round() / 100.0;
        self.snapshot.charge_alert_soc_pct = self.charge_alert_soc_pct;
        if !(self.snapshot.state.is_on_charger() || self.restored_charging_estimator) {
            self.charge_alert_latched = false;
        }
        self.snapshot.charge_alert_reached = self.charge_alert_latched
            && (self.snapshot.state.is_on_charger() || self.restored_charging_estimator);
    }

    fn update_charge_target_alert(
        &mut self,
        mono_ms: u64,
        unix_s: u64,
        emitted: &mut Vec<PowerEvent>,
    ) {
        let Some(target) = self.charge_alert_soc_pct else {
            self.charge_alert_latched = false;
            self.charge_alert_latched_soc_pct = None;
            self.snapshot.charge_alert_reached = false;
            return;
        };
        if self.snapshot.tether_source == "gpio_switch"
            && self.snapshot.tether_state == TetherState::Disconnected
        {
            self.charge_alert_latched = false;
            self.charge_alert_latched_soc_pct = None;
            self.snapshot.charge_alert_reached = false;
            return;
        }
        if !self.snapshot.state.is_on_charger() {
            if !self.restored_charging_estimator {
                self.charge_alert_latched = false;
                self.charge_alert_latched_soc_pct = None;
            }
            self.snapshot.charge_alert_reached =
                self.charge_alert_latched && self.restored_charging_estimator;
            return;
        }
        if !self.charge_alert_latched
            && (self.snapshot.soc_pct >= target || self.snapshot.state == PowerState::Full)
        {
            let reached_target = self.snapshot.soc_pct >= target;
            self.charge_alert_latched = true;
            self.charge_alert_latched_soc_pct = Some(if self.snapshot.state == PowerState::Full {
                100.0
            } else {
                target
            });
            self.snapshot.charge_alert_reached = true;
            let detail = if reached_target {
                format!(
                    "charged to {:.0}% (target {:.0}%, {:.2} V) — ready to unplug",
                    self.snapshot.soc_pct, target, self.snapshot.ema_v
                )
            } else {
                format!(
                    "pack full at {:.0}% ({:.2} V) — ready to unplug",
                    self.snapshot.soc_pct, self.snapshot.ema_v
                )
            };
            self.push_event(
                emitted,
                PowerEvent {
                    unix_s,
                    mono_ms,
                    kind: PowerEventKind::ChargeTargetReached,
                    v_volts: self.snapshot.ema_v,
                    prev_v_volts: None,
                    detail,
                },
            );
        } else {
            self.snapshot.charge_alert_reached = self.charge_alert_latched;
        }
    }

    /// Return the oldest settled-idle medium-term sample in our 15-minute window once at least
    /// `min_span_ms` has elapsed, along with the minimum OCV seen across that span.
    fn medium_ref(&self, mono_ms: u64, min_span_ms: u64) -> Option<(u64, f64, f64, f64)> {
        let &(t_ref, ocv_ref, wh_ref) = self.medium_history.front()?;
        if mono_ms.saturating_sub(t_ref) < min_span_ms {
            return None;
        }
        let min_ocv = self
            .medium_history
            .iter()
            .map(|&(_, ocv, _)| ocv)
            .fold(self.idle_ocv_v, f64::min);
        Some((t_ref, ocv_ref, wh_ref, min_ocv))
    }

    fn update_slope_and_charger_state(
        &mut self,
        mono_ms: u64,
        unix_s: u64,
        idle_for_ms: u64,
        prev_gap_ms: Option<u64>,
        emitted: &mut Vec<PowerEvent>,
    ) {
        let ema = self.idle_ema_v;
        let idle_ocv = self.idle_ocv_v;
        let cur_wh = self.cumulative_bus_wh;

        // Compute ~60 s idle slope (requiring >= 45 s of settled idle span so short bumps don't trigger).
        let slope_ref = self
            .idle_history
            .iter()
            .rev()
            .find(|p| mono_ms.saturating_sub(p.mono_ms) >= 55_000)
            .or_else(|| {
                self.idle_history
                    .front()
                    .filter(|p| mono_ms.saturating_sub(p.mono_ms) >= SLOPE_MIN_SPAN_MS)
            })
            .copied();

        let has_fresh_current = self.has_fresh_bus_current();

        let slope_spans_load_decrease = slope_ref.is_some_and(|p_ref| {
            self.last_load_decrease_ms
                .is_some_and(|ts| ts >= p_ref.mono_ms)
        });
        let slope_spans_detach_uncertainty =
            slope_ref.is_some_and(|p_ref| self.spans_detach_uncertainty(p_ref.mono_ms));
        let (slope_v_per_min, slope_ocv_per_min) = if let Some(p_ref) = slope_ref {
            let dt_min = mono_ms.saturating_sub(p_ref.mono_ms) as f64 / 60_000.0;
            if dt_min > 0.05 {
                let sv = (ema - p_ref.ema_v) / dt_min;
                let socv = (has_fresh_current && p_ref.has_bus_current)
                    .then(|| (idle_ocv - p_ref.ocv_v) / dt_min);
                (sv, socv)
            } else {
                (0.0, None)
            }
        } else {
            (0.0, None)
        };
        self.snapshot.dv_dt_v_per_min = slope_v_per_min;

        // Evaluate sustained 3-sample (~2-3 s) contiguous pre-step baselines with EVERY sample
        // strictly aged 4..=30 s ago. Every sample in a qualifying baseline must individually
        // satisfy both raw and (when synchronized INA219 current is present) OCV criteria on the
        // SAME historical tuple, and baselines spanning a detected load step require OCV
        // corroboration so dropped current telemetry can never replay a load step via raw fallback.
        let mut short_rise_raw: Option<(f64, f64)> = None;
        let mut short_rise_ocv: Option<(f64, f64, f64)> = None;
        let mut short_drop_raw: Option<(f64, f64)> = None;
        let mut short_drop_ocv: Option<(f64, f64, f64)> = None;
        let hist_len = self.idle_history.len();
        if hist_len >= SUSTAINED_BASELINE_SAMPLES {
            for i in 0..=hist_len - SUSTAINED_BASELINE_SAMPLES {
                let p0 = self.idle_history[i];
                let p1 = self.idle_history[i + 1];
                let p2 = self.idle_history[i + 2];
                let min_age = mono_ms.saturating_sub(p2.mono_ms);
                let max_age = mono_ms.saturating_sub(p0.mono_ms);
                if min_age < SHORT_JUMP_MIN_AGE_MS || max_age > SHORT_JUMP_MAX_AGE_MS {
                    continue;
                }
                if p2.mono_ms.saturating_sub(p0.mono_ms) > SUSTAINED_BASELINE_MAX_SPAN_MS {
                    continue;
                }
                let win = [p0, p1, p2];
                let spans_load_decrease = self
                    .last_load_decrease_ms
                    .is_some_and(|ts| ts >= p0.mono_ms);
                let spans_detach_uncert = self.spans_detach_uncertainty(p0.mono_ms);

                // IR-compensated fast attach (+0.20 V raw AND +0.20 V OCV, or +0.25 V raw AND
                // +0.15 V OCV on every point, immune to concurrent camera/CPU load steps during
                // attach debounce; catches high-SoC charger plug-ins like 11.84 -> 12.08 V).
                if has_fresh_current
                    && win.iter().all(|p| {
                        p.has_bus_current
                            && ((ema - p.ema_v >= CHARGER_JUMP_OCV_V - V_EPS
                                && idle_ocv - p.ocv_v >= CHARGER_JUMP_OCV_V - V_EPS)
                                || (ema - p.ema_v >= CHARGER_JUMP_V - V_EPS
                                    && idle_ocv - p.ocv_v >= CORROBORATE_OCV_V - V_EPS))
                    })
                {
                    let base_v = win
                        .iter()
                        .map(|p| p.ema_v)
                        .fold(f64::NEG_INFINITY, f64::max);
                    let base_ocv = win
                        .iter()
                        .map(|p| p.ocv_v)
                        .fold(f64::NEG_INFINITY, f64::max);
                    let dv = ema - base_v;
                    let docv = idle_ocv - base_ocv;
                    if short_rise_ocv.is_none_or(|(best, _, _)| dv > best) {
                        short_rise_ocv = Some((dv, base_v, docv));
                    }
                }

                // Sustained low baseline for raw/lower-bound-OCV charger attach (+0.25 V raw;
                // across a load decrease without fresh current, requires cur_v - p.ocv_v >= 0.15 V).
                if win.iter().all(|p| {
                    let p_ld = spans_load_decrease || p.in_load_decrease_transient;
                    Self::matches_full_attach_jump(
                        ema,
                        idle_ocv,
                        has_fresh_current,
                        p.ema_v,
                        p.ocv_v,
                        p.has_bus_current,
                        p_ld,
                        false,
                    )
                }) {
                    let base_v = win
                        .iter()
                        .map(|p| p.ema_v)
                        .fold(f64::NEG_INFINITY, f64::max);
                    let dv = ema - base_v;
                    if short_rise_raw.is_none_or(|(best, _)| dv > best) {
                        short_rise_raw = Some((dv, base_v));
                    }
                }

                // Sustained high baseline for raw charger detach (-0.25 V raw, -0.15 V OCV when
                // bus current is measured, disallowing raw fallback across load steps or INA219 loss).
                if (!spans_detach_uncert || has_fresh_current)
                    && win.iter().all(|p| {
                        !p.in_load_transient
                            && (!spans_detach_uncert || p.has_bus_current)
                            && ema - p.ema_v <= DETACH_DROP_V + V_EPS
                            && (!(has_fresh_current && p.has_bus_current)
                                || idle_ocv - p.ocv_v <= -CORROBORATE_OCV_V + V_EPS)
                    })
                {
                    let base_v = win.iter().map(|p| p.ema_v).fold(f64::INFINITY, f64::min);
                    let dv = ema - base_v;
                    if short_drop_raw.is_none_or(|(best, _)| dv < best) {
                        short_drop_raw = Some((dv, base_v));
                    }
                }

                // Sustained high baseline for IR-compensated fast unplug (-0.20 V raw AND
                // -0.20 V OCV on every point in the window, requiring synchronized INA219 current
                // at both endpoints so it safely bypasses fan/CPU load-transient blanking).
                if has_fresh_current
                    && win.iter().all(|p| {
                        p.has_bus_current
                            && ema - p.ema_v <= DETACH_DROP_OCV_V + V_EPS
                            && idle_ocv - p.ocv_v <= DETACH_DROP_OCV_V + V_EPS
                    })
                {
                    let base_v = win.iter().map(|p| p.ema_v).fold(f64::INFINITY, f64::min);
                    let base_ocv = win.iter().map(|p| p.ocv_v).fold(f64::INFINITY, f64::min);
                    let dv = ema - base_v;
                    let docv = idle_ocv - base_ocv;
                    if short_drop_ocv.is_none_or(|(best, _, _)| dv < best) {
                        short_drop_ocv = Some((dv, base_v, docv));
                    }
                }
            }
        }

        // During an electrical load transient (e.g., live camera start or CPU burst), suppress
        // short-window raw-voltage transitions vulnerable to the step direction while letting
        // IR-compensated OCV checks keep tracking genuine charger attach/detach transitions.
        let in_load_transient = mono_ms < self.load_transient_until_ms;
        let in_load_decrease_transient = mono_ms < self.load_decrease_transient_until_ms;

        // Refresh sticky suspected-attachment baseline so intermittent current dropouts or a
        // camera load step during attach debounce cannot drop the motion veto or reset hold.
        if self.snapshot.state.is_on_charger() || self.has_gpio_disconnected() {
            self.attach_suspected_baseline = None;
            self.post_gap_baseline = None;
            self.pre_motion_baseline = None;
        } else {
            self.attach_suspected_baseline = self.find_credible_attach_baseline(mono_ms);
        }

        let confirm_hold = |pending: &mut Option<(PendingStateKind, u64, u32)>,
                            kind: PendingStateKind,
                            hold_ms: u64|
         -> bool {
            let compatible = |prev: PendingStateKind, cur: PendingStateKind| {
                prev == cur
                    || matches!(
                        (prev, cur),
                        (
                            PendingStateKind::AttachFast | PendingStateKind::AttachFastOcv,
                            PendingStateKind::AttachFast | PendingStateKind::AttachFastOcv
                        )
                    )
            };
            match *pending {
                Some((prev_kind, since, count)) if compatible(prev_kind, kind) => {
                    let next_count = count.saturating_add(1);
                    *pending = Some((kind, since, next_count));
                    mono_ms.saturating_sub(since) >= hold_ms && next_count >= MIN_CONFIRM_SAMPLES
                }
                _ => {
                    *pending = Some((kind, mono_ms, 1));
                    false
                }
            }
        };

        let slow_charge_ref = self.medium_ref(mono_ms, SLOW_CHARGE_MIN_SPAN_MS);
        let float_charge_ref = self.medium_ref(mono_ms, FLOAT_CHARGE_MIN_SPAN_MS);
        let medium_detach_ref = self.medium_ref(mono_ms, MEDIUM_DETACH_MIN_SPAN_MS);

        match self.snapshot.state {
            PowerState::Unknown | PowerState::Discharging => {
                // When a physical barrel-jack GPIO switch confirms the cord is unplugged, do not
                // let voltage rebound or slope alone infer charger attachment.
                let allow_inferred_attach = !self.has_gpio_disconnected();
                let jump_ocv_trigger = allow_inferred_attach
                    .then(|| {
                        short_rise_ocv.map(|(dv, vp, docv)| {
                            (
                                PendingStateKind::AttachFastOcv,
                                vp,
                                format!("+{dv:.2} V jump (+{docv:.2} V OCV)"),
                            )
                        })
                    })
                    .flatten();
                // On current-equipped trackers recovering from missing current (`!has_fresh_current`
                // with a same-frame measured current), do not let a lagging raw EMA jump commit
                // when same-frame synchronized evidence has already cleared `attach_suspected_baseline`.
                let recovery_disproved_raw = self.ever_saw_bus_current
                    && !has_fresh_current
                    && self.last_frame_current_a.is_some()
                    && self.attach_suspected_baseline.is_none();
                let jump_trigger = (!in_load_decrease_transient
                    && allow_inferred_attach
                    && !recovery_disproved_raw)
                    .then(|| {
                        short_rise_raw.map(|(dv, vp)| {
                            (PendingStateKind::AttachFast, vp, format!("+{dv:.2} V jump"))
                        })
                    })
                    .flatten();
                // On current-equipped trackers, uncorroborated provisional suspicion seeded during
                // missing current vetoes motion immediately but must not commit `ChargerAttached`
                // (via raw plateau-return or raw slope) until synchronized current corroborates it.
                let uncorroborated_provisional = self.ever_saw_bus_current
                    && !has_fresh_current
                    && self
                        .attach_suspected_baseline
                        .is_some_and(|s| s.corroborated.is_none());
                // Also detect a corroborated return toward a recently left charging plateau (or
                // hold an already-suspected attachment across intermittent INA219 dropouts), while
                // still enforcing the 4 s minimum baseline age before committing ChargerAttached.
                // When an older settling sample masks a genuine return against the primary
                // baseline, evaluate the paired secondary settled baseline with its own age.
                let suspected_or_replug_trigger = allow_inferred_attach
                    .then(|| {
                        self.attach_suspected_baseline.and_then(|s| {
                            let eval_base =
                                |base_v: f64,
                                 base_ocv: f64,
                                 p2_mono_ms: u64,
                                 corr_ocv_opt: Option<f64>| {
                                    if mono_ms.saturating_sub(p2_mono_ms) < SHORT_JUMP_MIN_AGE_MS {
                                        return None;
                                    }
                                    let spans_ld = self
                                        .last_load_decrease_ms
                                        .is_some_and(|ts| ts >= p2_mono_ms);
                                    let dv = ema - base_v;
                                    let full_jump = Self::matches_full_attach_jump(
                                        ema,
                                        idle_ocv,
                                        has_fresh_current,
                                        base_v,
                                        base_ocv,
                                        s.base_has_cur,
                                        spans_ld,
                                        false,
                                    );
                                    let plateau_return = self.matches_plateau_return(
                                        ema,
                                        idle_ocv,
                                        has_fresh_current,
                                        base_v,
                                        base_ocv,
                                        s.base_has_cur,
                                        spans_ld,
                                        false,
                                        mono_ms,
                                    );
                                    let held_by_ocv = has_fresh_current
                                        && (if s.base_has_cur {
                                            idle_ocv > base_ocv + V_EPS
                                        } else {
                                            ema > base_v + V_EPS
                                        })
                                        && corr_ocv_opt.is_some_and(|corr_ocv| {
                                            idle_ocv >= corr_ocv - REPLUG_PLATEAU_TOL_V - V_EPS
                                        });
                                    if full_jump {
                                        Some((
                                            PendingStateKind::AttachFastOcv,
                                            base_v,
                                            format!("{dv:+.2} V jump"),
                                        ))
                                    } else if plateau_return && !uncorroborated_provisional {
                                        Some((
                                            PendingStateKind::AttachFastOcv,
                                            base_v,
                                            format!("{dv:+.2} V return to charger plateau"),
                                        ))
                                    } else if held_by_ocv {
                                        Some((
                                            PendingStateKind::AttachFastOcv,
                                            base_v,
                                            format!("{dv:+.2} V jump (OCV held)"),
                                        ))
                                    } else {
                                        None
                                    }
                                };
                            eval_base(
                                s.base_v,
                                s.base_ocv,
                                s.p2_mono_ms,
                                s.primary_corroborated_ocv,
                            )
                            .or_else(|| {
                                s.settled_base.and_then(|(sv, socv, sp2)| {
                                    eval_base(sv, socv, sp2, s.corroborated.map(|(_, ocv)| ocv))
                                })
                            })
                        })
                    })
                    .flatten();
                let high_trigger = ((!in_load_decrease_transient || has_fresh_current)
                    && ema >= CHARGER_HIGH_V - V_EPS
                    && slope_v_per_min >= -0.02)
                    .then(|| {
                        (
                            PendingStateKind::AttachFast,
                            ema,
                            format!("bus {:.2} V >= {:.2} V", ema, CHARGER_HIGH_V),
                        )
                    });
                let slope_trigger = (allow_inferred_attach
                    && !uncorroborated_provisional
                    && (!in_load_decrease_transient || slope_ocv_per_min.is_some())
                    && (!slope_spans_load_decrease || slope_ocv_per_min.is_some())
                    && slope_v_per_min >= CHARGER_RISE_V_PER_MIN - V_EPS
                    && slope_ocv_per_min.is_none_or(|s| s >= CHARGER_RISE_V_PER_MIN - V_EPS))
                .then(|| {
                    (
                        PendingStateKind::AttachSlope,
                        ema,
                        format!("rising {:+.2} V/min", slope_v_per_min),
                    )
                });
                let slow_cv_trigger = (allow_inferred_attach
                    && (!self.ever_saw_bus_current || has_fresh_current)
                    && idle_for_ms >= SLOW_CHARGE_MIN_SPAN_MS)
                    .then(|| {
                        slow_charge_ref.and_then(|(t_ref, ocv_ref, wh_ref, _)| {
                            let wh_delta = cur_wh - wh_ref;
                            let ocv_delta = idle_ocv - ocv_ref;
                            (wh_delta >= SLOW_CHARGE_MIN_WH && ocv_delta >= SLOW_CHARGE_RISE_OCV_V)
                                .then(|| {
                                    let mins = mono_ms.saturating_sub(t_ref) as f64 / 60_000.0;
                                    (
                                        PendingStateKind::AttachMedium,
                                        ema,
                                        format!(
                                            "slow CV rise +{ocv_delta:.2} V OCV over {mins:.0}m under {wh_delta:.2} Wh load"
                                        ),
                                    )
                                })
                        })
                    })
                    .flatten();
                let float_plateau_trigger = (allow_inferred_attach
                    && (!self.ever_saw_bus_current || has_fresh_current)
                    && idle_for_ms >= FLOAT_CHARGE_MIN_SPAN_MS
                    && ema >= FLOAT_CHARGE_MIN_V - V_EPS)
                    .then(|| {
                        float_charge_ref.and_then(|(t_ref, ocv_ref, wh_ref, min_ocv)| {
                            let wh_delta = cur_wh - wh_ref;
                            let ocv_delta = idle_ocv - ocv_ref;
                            let dipped = ocv_ref - min_ocv > FLOAT_CHARGE_MAX_DIP_OCV_V;
                            (wh_delta >= FLOAT_CHARGE_MIN_WH
                                && ocv_delta >= -FLOAT_CHARGE_MAX_DROP_OCV_V
                                && !dipped)
                                .then(|| {
                                    let mins = mono_ms.saturating_sub(t_ref) as f64 / 60_000.0;
                                    (
                                        PendingStateKind::AttachMedium,
                                        ema,
                                        format!(
                                            "float plateau {ema:.2} V ({ocv_delta:+.2} V OCV over {mins:.0}m under {wh_delta:.2} Wh load)"
                                        ),
                                    )
                                })
                        })
                    })
                    .flatten();

                let pending_medium = matches!(
                    self.pending_transition,
                    Some((PendingStateKind::AttachMedium, _, _))
                );
                let medium_trigger = slow_cv_trigger.or(float_plateau_trigger);
                let paused_medium_attach = allow_inferred_attach
                    && self.ever_saw_bus_current
                    && !has_fresh_current
                    && pending_medium;
                let inst_medium_holds = allow_inferred_attach
                    && has_fresh_current
                    && pending_medium
                    && medium_trigger.is_none()
                    && self.last_frame_current_a.is_some_and(|inst_cur| {
                        let inst_v = self.snapshot.v_volts;
                        let inst_ocv = inst_v + inst_cur * PACK_R_INT_OHM;
                        let slow_ok = idle_for_ms >= SLOW_CHARGE_MIN_SPAN_MS
                            && slow_charge_ref.is_some_and(|(_, ocv_ref, wh_ref, _)| {
                                cur_wh - wh_ref >= SLOW_CHARGE_MIN_WH
                                    && inst_ocv - ocv_ref >= SLOW_CHARGE_RISE_OCV_V
                            });
                        let float_ok = idle_for_ms >= FLOAT_CHARGE_MIN_SPAN_MS
                            && inst_v >= FLOAT_CHARGE_MIN_V - V_EPS
                            && float_charge_ref.is_some_and(|(_, ocv_ref, wh_ref, _)| {
                                let hist_min_ocv = self
                                    .medium_history
                                    .iter()
                                    .map(|&(_, ocv, _)| ocv)
                                    .fold(inst_ocv, f64::min);
                                cur_wh - wh_ref >= FLOAT_CHARGE_MIN_WH
                                    && inst_ocv - ocv_ref >= -FLOAT_CHARGE_MAX_DROP_OCV_V
                                    && ocv_ref - hist_min_ocv <= FLOAT_CHARGE_MAX_DIP_OCV_V
                            });
                        slow_ok || float_ok
                    });
                // Preserve an already-pending, still-supported `AttachMedium` transition ahead of
                // competing triggers (such as a transient slope or high-voltage pulse) so a
                // subsequent current dropout cannot discard the medium-term motion veto.
                let active_trigger = if pending_medium && medium_trigger.is_some() {
                    medium_trigger
                } else if inst_medium_holds {
                    None
                } else {
                    jump_ocv_trigger
                        .or(jump_trigger)
                        .or(suspected_or_replug_trigger)
                        .or(high_trigger)
                        .or(slope_trigger)
                        .or(medium_trigger)
                };

                if paused_medium_attach || inst_medium_holds {
                    // Preserve an already-pending medium-term attachment veto across temporary
                    // current loss (ahead of competing unsynchronized triggers) or during
                    // post-loss filter resynchronization while same-frame OCV still supports the
                    // medium predicate, pausing its confirmation timer until filtered EMAs resume.
                    if let Some((_, since, _)) = &mut self.pending_transition {
                        *since = since
                            .saturating_add(prev_gap_ms.unwrap_or_default())
                            .min(mono_ms);
                    }
                } else if let Some((kind, prev_v, reason)) = active_trigger {
                    let hold_ms = if matches!(
                        kind,
                        PendingStateKind::AttachFast | PendingStateKind::AttachFastOcv
                    ) {
                        FAST_TRANSITION_HOLD_MS
                    } else {
                        SLOPE_ATTACH_HOLD_MS
                    };
                    if confirm_hold(&mut self.pending_transition, kind, hold_ms) {
                        self.pending_transition = None;
                        self.attach_suspected_baseline = None;
                        self.prior_charge_plateau = None;
                        let verb = if self.snapshot.state == PowerState::Discharging {
                            "discharged"
                        } else {
                            "monitored"
                        };
                        let summary = self.format_cycle_summary(verb, prev_v);
                        self.snapshot.state = PowerState::Charging;
                        if self.snapshot.tether_source != "gpio_switch" {
                            self.snapshot.tether_state = TetherState::Connected;
                            self.snapshot.tether_source = "inferred_charging".to_owned();
                        }
                        let preserve_restored_alert =
                            self.restored_charging_estimator && self.charge_alert_latched;
                        let saved_alert_target = self.charge_alert_latched_soc_pct;
                        self.reset_cycle(mono_ms, ema);
                        if preserve_restored_alert {
                            self.charge_alert_latched = true;
                            self.charge_alert_latched_soc_pct = saved_alert_target;
                            self.snapshot.charge_alert_reached = true;
                        }
                        let anchor_ocv = estimate_ocv_from_soc(self.soc_exact_pct);
                        self.charge_overpotential_v =
                            (ema - anchor_ocv).clamp(0.0, MAX_CHARGE_OVERPOTENTIAL_V);
                        self.charge_anchor_v = ema;
                        self.full_since_ms = None;
                        self.idle_history.clear();
                        self.last_idle_point = None;
                        self.prev_idle_point = None;
                        self.idle_history.push_back(IdleHistoryPoint {
                            mono_ms,
                            ema_v: ema,
                            ocv_v: idle_ocv,
                            has_bus_current: has_fresh_current,
                            in_load_transient,
                            in_load_decrease_transient,
                        });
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
                } else if self.attach_suspected_baseline.is_some()
                    && !has_fresh_current
                    && self.pending_transition.is_some_and(|(k, _, _)| {
                        matches!(
                            k,
                            PendingStateKind::AttachFast | PendingStateKind::AttachFastOcv
                        )
                    })
                {
                    // Preserve in-flight attachment debounce across brief INA219 dropout/overflow
                    // frames while voltage stays elevated; do not advance or commit until valid
                    // current returns or raw jump exceeds CHARGER_JUMP_V.
                } else if self.snapshot.state == PowerState::Unknown {
                    let drop_below_peak = self.cycle_peak_v - ema;
                    let ocv_drop_from_peak = self.cycle_peak_ocv_v - idle_ocv;
                    let fast_drop_ocv =
                        ema < FLOAT_CHARGE_MIN_V - V_EPS && short_drop_ocv.is_some();
                    let fast_drop_raw = !in_load_transient
                        && ema < FLOAT_CHARGE_MIN_V - V_EPS
                        && short_drop_raw.is_some();
                    let fast_drop = fast_drop_raw || fast_drop_ocv;
                    let sustained_fall = !in_load_transient
                        && (!slope_spans_detach_uncertainty || slope_ocv_per_min.is_some())
                        && (!has_fresh_current
                            || ocv_drop_from_peak >= DETACH_MIN_DROP_FROM_PEAK_V - V_EPS)
                        && slope_ocv_per_min.is_none_or(|s| s <= -0.005)
                        && ((slope_v_per_min <= -CHARGER_RISE_V_PER_MIN
                            && drop_below_peak >= DETACH_MIN_DROP_FROM_PEAK_V)
                            || (slope_v_per_min <= -0.005 && drop_below_peak >= 0.25));
                    let medium_fall = medium_detach_ref.is_some_and(|(_, ocv_ref, _, _)| {
                        ocv_drop_from_peak >= MEDIUM_DETACH_DROP_FROM_PEAK_OCV_V
                            && (idle_ocv - ocv_ref) <= -MEDIUM_DETACH_DROP_OCV_V
                    });
                    if fast_drop || sustained_fall || medium_fall {
                        let (kind, hold_ms) = if fast_drop_ocv {
                            (PendingStateKind::DetachFastOcv, FAST_TRANSITION_HOLD_MS)
                        } else if fast_drop_raw {
                            (
                                PendingStateKind::DischargeFromUnknown,
                                FAST_TRANSITION_HOLD_MS,
                            )
                        } else if sustained_fall {
                            (PendingStateKind::DischargeFromUnknown, SLOPE_DETACH_HOLD_MS)
                        } else {
                            (
                                PendingStateKind::DischargeMediumFromUnknown,
                                SLOPE_DETACH_HOLD_MS,
                            )
                        };
                        if confirm_hold(&mut self.pending_transition, kind, hold_ms) {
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
                let ocv_drop_from_peak = self.cycle_peak_ocv_v - idle_ocv;
                // Protect plausible 3S float plateaus (>= FLOAT_CHARGE_MIN_V = 12.12 V) AND
                // require genuine decline relative to the recent settled float plateau when one
                // exists so an IR-only camera sag (e.g. 12.15 @ 0.45 A -> 12.10 @ 0.65 A, ΔOCV=0)
                // never borrows earlier CV-to-float decline.
                let float_min_ocv = self.float_charge_min_ocv_v();
                let strict_below_float = ema < FLOAT_CHARGE_MIN_V - V_EPS
                    && (!has_fresh_current || idle_ocv < float_min_ocv - V_EPS);
                let standby_wake_below_float = !strict_below_float
                    && self
                        .standby_wake_relaxation_ref(mono_ms, ema, idle_ocv, None)
                        .is_some();
                let below_float = strict_below_float || standby_wake_below_float;
                let recent_float_dropped = self.latest_float_plateau.is_none_or(|plat| {
                    let plat_ocv = Self::effective_float_plateau_ocv(plat);
                    (plat.ema_v - ema) >= DETACH_MIN_DROP_FROM_PEAK_V - V_EPS
                        && (!has_fresh_current
                            || (plat_ocv - idle_ocv) >= DETACH_MIN_DROP_FROM_PEAK_V - V_EPS)
                });
                let drop_ocv_trigger = (below_float && recent_float_dropped)
                    .then(|| {
                        short_drop_ocv.map(|(dv, vp, docv)| {
                            (
                                PendingStateKind::DetachFastOcv,
                                vp,
                                format!("{dv:.2} V drop ({docv:.2} V OCV)"),
                            )
                        })
                    })
                    .flatten();
                let drop_trigger = (!in_load_transient && below_float && recent_float_dropped)
                    .then(|| {
                        short_drop_raw.map(|(dv, vp)| {
                            (PendingStateKind::DetachFast, vp, format!("{dv:.2} V drop"))
                        })
                    })
                    .flatten();
                let fall_trigger = ((!in_load_transient || slope_ocv_per_min.is_some())
                    && below_float
                    && recent_float_dropped
                    && (!slope_spans_detach_uncertainty || slope_ocv_per_min.is_some())
                    && slope_v_per_min <= DETACH_FALL_V_PER_MIN + V_EPS
                    && slope_ocv_per_min.is_none_or(|s| s <= DETACH_FALL_V_PER_MIN + V_EPS)
                    && drop_below_peak >= DETACH_MIN_DROP_FROM_PEAK_V - V_EPS
                    && (!has_fresh_current
                        || ocv_drop_from_peak >= DETACH_MIN_DROP_FROM_PEAK_V - V_EPS))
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
                let active_awake_ref =
                    self.sustained_active_awake_discharge(mono_ms, ema, idle_ocv, None);
                // Protect plausible 3S float plateaus on medium-term detach as well and require
                // real compensated OCV decline relative to the recent settled float plateau so
                // a camera load step after a CV-to-float taper never borrows old CV decline.
                let medium_detach_trigger = (ocv_drop_from_peak >= MEDIUM_DETACH_DROP_FROM_PEAK_OCV_V)
                    .then(|| {
                        let primary = if below_float && recent_float_dropped {
                            medium_detach_ref.and_then(|(t_ref, ocv_ref, _, _)| {
                                let med_spans_uncert = self.spans_detach_uncertainty(t_ref);
                                let ocv_delta = idle_ocv - ocv_ref;
                                ((!med_spans_uncert || has_fresh_current)
                                    && ocv_delta <= -MEDIUM_DETACH_DROP_OCV_V)
                                    .then_some((t_ref, ocv_delta))
                            })
                        } else {
                            None
                        };
                        primary.or_else(|| {
                            active_awake_ref.map(|(t_ref, ocv_ref)| (t_ref, idle_ocv - ocv_ref))
                        })
                    })
                    .flatten()
                    .map(|(t_ref, ocv_delta)| {
                        let mins = mono_ms.saturating_sub(t_ref) as f64 / 60_000.0;
                        (
                            PendingStateKind::DetachMedium,
                            ema,
                            format!(
                                "falling {ocv_delta:+.2} V OCV over {mins:.0}m (-{ocv_drop_from_peak:.2} V from peak)"
                            ),
                        )
                    });

                if let Some((kind, prev_v, reason)) = drop_ocv_trigger
                    .or(drop_trigger)
                    .or(fall_trigger)
                    .or(medium_detach_trigger)
                {
                    let hold_ms = if matches!(
                        kind,
                        PendingStateKind::DetachFast | PendingStateKind::DetachFastOcv
                    ) {
                        FAST_TRANSITION_HOLD_MS
                    } else {
                        SLOPE_DETACH_HOLD_MS
                    };
                    if confirm_hold(&mut self.pending_transition, kind, hold_ms) {
                        self.pending_transition = None;
                        let summary = self.format_cycle_summary("on charger", prev_v);
                        let was_full = self.snapshot.state == PowerState::Full;
                        let departed_plateau = self.departed_charging_plateau(mono_ms);
                        self.snapshot.state = PowerState::Discharging;
                        // Voltage dropping never proves the cable is physically unplugged (an
                        // unpowered cord can remain attached), so downgrade an inferred tether to
                        // Unknown rather than claiming Disconnected.
                        if self.snapshot.tether_source == "inferred_charging" {
                            self.snapshot.tether_state = TetherState::Unknown;
                            self.snapshot.tether_source = "detach_unverified".to_owned();
                        }
                        self.reset_cycle(mono_ms, ema);
                        self.prior_charge_plateau = Some(departed_plateau);
                        if (was_full || ema >= CALIBRATION_START_MIN_V)
                            && self.snapshot.tether_state != TetherState::Connected
                        {
                            self.start_calibration_window(ema);
                        }
                        self.full_since_ms = None;
                        // Retain settled post-drop points in `idle_history` (in OCV space when
                        // synchronized current exists) so a load step before unplug confirmation
                        // or detach never discards the 3-point rapid-replug baseline.
                        self.retain_post_detach_history(
                            mono_ms,
                            ema,
                            idle_ocv,
                            has_fresh_current,
                            departed_plateau,
                        );
                        self.refresh_last_settled_baseline_from_history();
                        if self
                            .idle_history
                            .back()
                            .is_none_or(|p| mono_ms.saturating_sub(p.mono_ms) >= HISTORY_SAMPLE_MS)
                        {
                            self.idle_history.push_back(IdleHistoryPoint {
                                mono_ms,
                                ema_v: ema,
                                ocv_v: idle_ocv,
                                has_bus_current: has_fresh_current,
                                in_load_transient,
                                in_load_decrease_transient,
                            });
                            self.last_history_ms = Some(mono_ms);
                        }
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
                        let medium_steady = medium_detach_ref.is_none_or(|(_, ocv_ref, _, _)| {
                            (idle_ocv - ocv_ref).abs() <= FULL_MEDIUM_DRIFT_V
                        });
                        let full_hold_ms = if ema >= FULL_V
                            && slope_v_per_min.abs() <= FULL_FLAT_SLOPE_V_PER_MIN
                        {
                            Some(FULL_HOLD_MS)
                        } else if ema >= FULL_FLOAT_V
                            && idle_ocv >= FULL_FLOAT_OCV_V
                            && slope_v_per_min.abs() <= FULL_FLAT_SLOPE_V_PER_MIN
                            && medium_steady
                        {
                            Some(FULL_FLOAT_HOLD_MS)
                        } else {
                            None
                        };
                        if let Some(required_hold_ms) = full_hold_ms {
                            let since = *self.full_since_ms.get_or_insert(mono_ms);
                            if mono_ms.saturating_sub(since) >= required_hold_ms {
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

    fn retain_post_detach_history(
        &mut self,
        mono_ms: u64,
        anchor_v: f64,
        anchor_ocv: f64,
        anchor_has_cur: bool,
        departed_plateau: ChargePlateau,
    ) {
        let orig = self.idle_history.clone();
        self.idle_history.retain(|p| {
            if mono_ms.saturating_sub(p.mono_ms) > SHORT_JUMP_MAX_AGE_MS {
                return false;
            }
            if anchor_has_cur && p.has_bus_current {
                (p.ocv_v - anchor_ocv).abs() <= 0.04 + V_EPS
            } else {
                (p.ema_v - anchor_v).abs() <= 0.04 + V_EPS
            }
        });
        // If a recent extra voltage dip before confirmation left fewer than 3 anchor-matched
        // points (e.g. 11.90 -> 11.78 -> 11.73 V), preserve all recent post-drop unplugged points
        // strictly below the departed charging plateau so rapid replug never loses its baseline.
        if self.idle_history.len() < SUSTAINED_BASELINE_SAMPLES {
            self.idle_history = orig
                .into_iter()
                .filter(|p| {
                    mono_ms.saturating_sub(p.mono_ms) <= SHORT_JUMP_MAX_AGE_MS
                        && p.ema_v < FLOAT_CHARGE_MIN_V - V_EPS
                        && departed_plateau.ema_v - p.ema_v >= DETACH_MIN_DROP_FROM_PEAK_V - V_EPS
                        && (!(departed_plateau.has_bus_current && p.has_bus_current)
                            || departed_plateau.ocv_v - p.ocv_v
                                >= DETACH_MIN_DROP_FROM_PEAK_V - V_EPS)
                })
                .collect();
        }
    }

    fn record_charging_plateau(&mut self, mut plat: ChargePlateau) {
        // Never let a charging plateau recorded < 300 ms after an on-charger current loss
        // clear the conservative post-loss replug fallback before synchronized current settles.
        if plat.has_bus_current
            && let Some(loss_ms) = self.last_charging_current_loss_ms
            && plat.mono_ms >= loss_ms
            && self
                .valid_current_since_ms
                .is_none_or(|since| plat.mono_ms.saturating_sub(since) < 300)
        {
            plat.mono_ms = loss_ms;
        }
        if let Some(prev) = self.latest_charging_plateau
            && prev.has_bus_current
            && !plat.has_bus_current
            && (plat.ema_v - prev.ema_v).abs() <= REPLUG_PLATEAU_TOL_V + V_EPS
        {
            // Never downgrade a valid OCV-corroborated charging plateau at the same voltage
            // level on an isolated missing-current frame, while still allowing a genuinely
            // different sustained voltage plateau (e.g. 12.42 -> 12.15 V under extended
            // overflow) to update the departed plateau.
            return;
        }
        if let Some(prev) = self.latest_charging_plateau
            && prev.has_bus_current
            && plat.has_bus_current
            && plat.ocv_v > prev.ocv_v + V_EPS
            && plat.ema_v <= prev.ema_v + REPLUG_PLATEAU_TOL_V + V_EPS
        {
            // Never raise an established measured charging plateau's OCV within
            // `REPLUG_PLATEAU_TOL_V` of its voltage level (e.g. from a load increase,
            // ADC wiggle, or post-loss voltage recovery).
            return;
        }
        if plat.has_bus_current
            && self
                .last_charging_current_loss_ms
                .is_none_or(|loss_ms| loss_ms < plat.mono_ms)
        {
            self.stale_replug_ocv_cap_v = None;
        }
        self.latest_charging_plateau = Some(plat);
    }

    fn lower_float_plateau(
        &mut self,
        ema_v: f64,
        ocv_v: f64,
        has_bus_current: bool,
        mono_ms: u64,
        allow_validity_upgrade: bool,
    ) {
        let upgrade_prev_v = if allow_validity_upgrade && has_bus_current {
            self.latest_float_plateau
                .filter(|prev| {
                    !prev.has_bus_current && ema_v <= prev.ema_v + REPLUG_PLATEAU_TOL_V + V_EPS
                })
                .map(|prev| prev.ema_v)
        } else {
            None
        };
        let stored_ema_v = upgrade_prev_v.map_or(ema_v, |prev_v| ema_v.min(prev_v));
        let stored_ocv = if has_bus_current {
            if upgrade_prev_v.is_some() {
                // Retain the conservative monotonic voltage cap while applying the recovered
                // measured IR correction so a 10–30 mV upward float recovery after overflow
                // restores OCV tracking without manufacturing fake OCV decline.
                let ir_lift = (ocv_v - ema_v).max(0.0);
                (stored_ema_v + ir_lift).min(ocv_v)
            } else {
                ocv_v
            }
        } else {
            ema_v
        };
        let (cap_v, cap_ocv) = if let Some(prev_v) = upgrade_prev_v {
            // When upgrading an invalid-current plateau from a genuinely settled 3-sample
            // synchronized window within `REPLUG_PLATEAU_TOL_V`, cap OCV against the cycle's
            // peak OCV rather than the zero-current lower bound so recovered current restores
            // valid OCV tracking for both unplug detection and rapid-replug protection.
            let peak_ocv = self
                .sustained_peak
                .map_or(self.cycle_peak_ocv_v, |(_, so, _)| {
                    so.max(self.cycle_peak_ocv_v)
                });
            (prev_v + REPLUG_PLATEAU_TOL_V, peak_ocv)
        } else {
            self.latest_float_plateau
                .map(|p| (p.ema_v, Self::effective_float_plateau_ocv(p)))
                .or_else(|| self.sustained_peak.map(|(sv, so, _)| (sv, so)))
                .unwrap_or((self.cycle_peak_v, self.cycle_peak_ocv_v))
        };
        // Never overwrite an existing valid OCV float plateau at the same voltage level with an
        // isolated overflowed frame, while always allowing a genuinely lower overflowed float
        // plateau to block fallback to an older, higher CV reference.
        let same_valid_level = self.latest_float_plateau.is_some_and(|prev| {
            prev.has_bus_current && !has_bus_current && (prev.ema_v - ema_v).abs() <= 0.01 + V_EPS
        });
        if !same_valid_level && ema_v <= cap_v + V_EPS && stored_ocv <= cap_ocv + V_EPS {
            let plat = ChargePlateau {
                ema_v: stored_ema_v,
                ocv_v: stored_ocv,
                has_bus_current,
                mono_ms,
                allow_exact_float_return: false,
            };
            self.latest_float_plateau = Some(plat);
            if !has_bus_current {
                self.standby_wake = None;
            } else if let Some(
                StandbyWakeState::Pending {
                    ema_v: ref mut wv,
                    ocv_v: ref mut wocv,
                    ..
                }
                | StandbyWakeState::Corroborated {
                    ema_v: ref mut wv,
                    ocv_v: ref mut wocv,
                    ..
                },
            ) = self.standby_wake
            {
                *wv = wv.min(stored_ema_v);
                *wocv = wocv.min(stored_ocv);
            }
            // Record the actual settled charging plateau (with measured OCV when valid) for
            // rapid-replug protection so conservative voltage clamping on `latest_float_plateau`
            // never weakens replug detection.
            self.record_charging_plateau(ChargePlateau {
                ema_v,
                ocv_v: if has_bus_current { ocv_v } else { ema_v },
                has_bus_current,
                mono_ms,
                allow_exact_float_return: false,
            });
        }
    }

    fn departed_charging_plateau(&self, mono_ms: u64) -> ChargePlateau {
        let apply_loss_fallback = |plat: ChargePlateau, allow_exact: bool| {
            let stale_after_loss = self
                .last_charging_current_loss_ms
                .is_some_and(|loss_ms| loss_ms >= plat.mono_ms);
            if stale_after_loss {
                let cap_v = self.stale_replug_ocv_cap_v.map_or(plat.ema_v, |cap_ocv| {
                    plat.ema_v.min(cap_ocv - REPLUG_PLATEAU_TOL_V)
                });
                ChargePlateau {
                    ema_v: cap_v,
                    ocv_v: cap_v,
                    has_bus_current: false,
                    mono_ms,
                    allow_exact_float_return: allow_exact,
                }
            } else {
                ChargePlateau {
                    mono_ms,
                    allow_exact_float_return: allow_exact,
                    ..plat
                }
            }
        };
        // Preserve the actual departed float plateau when neither plateau is guarding an
        // overflow/current-loss fallback and the float plateau sits at or below the earlier
        // charging plateau, so a reverse jump straight back to that float plateau re-latches
        // replug protection immediately (including after a 30 mV active-awake float clearance).
        if let (Some(cp), Some(fp)) = (self.latest_charging_plateau, self.latest_float_plateau) {
            let no_recent_loss = self
                .last_charging_current_loss_ms
                .is_none_or(|loss| loss < cp.mono_ms && loss < fp.mono_ms);
            let fp_eff = ChargePlateau {
                ocv_v: Self::effective_float_plateau_ocv(fp),
                ..fp
            };
            if no_recent_loss
                && cp.has_bus_current
                && fp.has_bus_current
                && fp_eff.ema_v <= cp.ema_v + V_EPS
                && fp_eff.ocv_v <= cp.ocv_v + V_EPS
            {
                return apply_loss_fallback(fp_eff, true);
            }
            return apply_loss_fallback(cp, false);
        }
        if let Some(plat) = self.latest_float_plateau {
            let fp_eff = ChargePlateau {
                ocv_v: Self::effective_float_plateau_ocv(plat),
                ..plat
            };
            return apply_loss_fallback(fp_eff, true);
        }
        if let Some(plat) = self.latest_charging_plateau {
            return apply_loss_fallback(plat, false);
        }
        if let Some((pv, pocv, _)) = self.sustained_peak {
            return ChargePlateau {
                ema_v: pv,
                ocv_v: pocv,
                has_bus_current: self.ever_saw_bus_current && self.has_fresh_bus_current(),
                mono_ms,
                allow_exact_float_return: false,
            };
        }
        ChargePlateau {
            ema_v: self.cycle_peak_v,
            ocv_v: self.cycle_peak_ocv_v,
            has_bus_current: self.ever_saw_bus_current && self.has_fresh_bus_current(),
            mono_ms,
            allow_exact_float_return: false,
        }
    }

    fn refresh_last_settled_baseline_from_history(&mut self) {
        let hlen = self.idle_history.len();
        if hlen < SUSTAINED_BASELINE_SAMPLES {
            return;
        }
        let w = [
            self.idle_history[hlen - 3],
            self.idle_history[hlen - 2],
            self.idle_history[hlen - 1],
        ];
        let no_transient = w.iter().all(|p| !p.in_load_transient);
        let all_cur = w.iter().all(|p| p.has_bus_current);
        if w[2].mono_ms.saturating_sub(w[0].mono_ms) <= SUSTAINED_BASELINE_MAX_SPAN_MS
            && (no_transient || all_cur)
        {
            let min_pt = w
                .iter()
                .copied()
                .min_by(|a, b| a.ema_v.total_cmp(&b.ema_v))
                .unwrap();
            let max_v = w.iter().map(|p| p.ema_v).fold(f64::NEG_INFINITY, f64::max);
            let min_ocv = w.iter().map(|p| p.ocv_v).fold(f64::INFINITY, f64::min);
            let max_ocv = w.iter().map(|p| p.ocv_v).fold(f64::NEG_INFINITY, f64::max);
            if (max_v - min_pt.ema_v) <= 0.02 && (max_ocv - min_ocv) <= 0.02 {
                self.last_settled_baseline = Some(SettledBaseline {
                    ema_v: min_pt.ema_v,
                    ocv_v: min_ocv.min(min_pt.ocv_v),
                    has_bus_current: all_cur,
                    p2_mono_ms: w[2].mono_ms,
                });
            }
        }
    }

    fn reset_cycle(&mut self, mono_ms: u64, start_v: f64) {
        self.cycle_started_ms = mono_ms;
        self.cycle_duration_offset_s = 0;
        self.charge_overpotential_v = 0.0;
        self.charge_anchor_v = 0.0;
        self.restored_charging_estimator = false;
        self.soc_attach_freeze_since_ms = None;
        self.charge_alert_latched = false;
        self.charge_alert_latched_soc_pct = None;
        self.snapshot.charge_alert_reached = false;
        self.cycle_peak_v = start_v;
        let start_ocv = start_v + self.current_for_ocv() * PACK_R_INT_OHM;
        self.cycle_peak_ocv_v = start_ocv;
        self.sustained_peak = None;
        self.latest_float_plateau = None;
        self.standby_wake = None;
        self.active_awake_since_ms = None;
        self.latest_charging_plateau = None;
        self.last_settled_baseline = None;
        self.post_gap_baseline = None;
        self.pre_motion_baseline = None;
        self.last_charging_current_loss_ms = None;
        self.stale_replug_ocv_cap_v = None;
        self.cycle_min_idle_current_a =
            if self.snapshot.state.is_on_charger() && self.has_fresh_bus_current() {
                self.idle_current_a
            } else {
                None
            };
        self.float_flat = None;
        self.float_ema_window.clear();
        self.medium_history.clear();
        if !self.ever_saw_bus_current || self.has_fresh_bus_current() {
            self.medium_history
                .push_back((mono_ms, start_ocv, self.cumulative_bus_wh));
            self.last_medium_history_ms = Some(mono_ms);
        } else {
            self.last_medium_history_ms = None;
        }
        self.invalidate_calibration();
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
                // Auto-calibrate usable pack capacity when completing a clean, uncontaminated
                // full-to-low battery discharge run.
                if self.calib_eligible
                    && !self.snapshot.state.is_on_charger()
                    && self.snapshot.tether_state != TetherState::Connected
                    && self.calib_discharge_wh >= CALIBRATION_MIN_DISCHARGE_WH
                {
                    let discharge_wh = self.calib_discharge_wh;
                    let start_v = self.calib_start_v;
                    let measured = (discharge_wh / CALIBRATION_LOW_DOD_FRAC)
                        .clamp(MIN_USABLE_PACK_WH, MAX_USABLE_PACK_WH);
                    let prev_wh = self.usable_wh;
                    self.usable_wh = if self.soc_calibrated {
                        0.5 * prev_wh + 0.5 * measured
                    } else {
                        measured
                    };
                    self.soc_calibrated = true;
                    self.invalidate_calibration();
                    self.snapshot.soc_calibrated = true;
                    self.snapshot.usable_wh = (self.usable_wh * 100.0).round() / 100.0;
                    self.push_event(
                        emitted,
                        PowerEvent {
                            unix_s,
                            mono_ms,
                            kind: PowerEventKind::PackCalibrated,
                            v_volts: ema,
                            prev_v_volts: Some(start_v),
                            detail: format!(
                                "usable_wh {:.2} -> {:.2} Wh from {:.2} Wh discharge ({:.2}V -> {:.2}V)",
                                prev_wh,
                                self.usable_wh,
                                discharge_wh,
                                start_v,
                                ema
                            ),
                        },
                    );
                }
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
        self.push_event_inner(emitted, ev, None);
    }

    fn push_event_inner(
        &mut self,
        emitted: &mut Vec<PowerEvent>,
        ev: PowerEvent,
        pending: Option<&mut PendingPowerIo>,
    ) {
        let idx = match ev.kind {
            PowerEventKind::Boot => 0,
            PowerEventKind::ChargerAttached => 1,
            PowerEventKind::ChargerDetached => 2,
            PowerEventKind::ChargeFull => 3,
            PowerEventKind::BatteryLow => 4,
            PowerEventKind::BatteryCritical => 5,
            PowerEventKind::BatteryRecovered => 6,
            PowerEventKind::TetherChanged => 7,
            PowerEventKind::PackCalibrated => 8,
            PowerEventKind::SafeShutdown => 9,
            PowerEventKind::ChargeTargetReached => 10,
        };
        self.event_counts[idx] += 1;
        if self.events.len() >= MAX_EVENTS {
            self.events.pop_front();
        }
        self.events.push_back(ev.clone());
        if let Some(path) = &self.log_path {
            if let Some(p) = pending {
                p.log_events.push((path.clone(), ev.clone()));
            } else {
                let _ = append_jsonl(path, &ev);
            }
        }
        emitted.push(ev);
    }
}

/// Deferred power-log and fuel-gauge state disk writes to flush outside `HubState` locks.
#[derive(Default)]
pub struct PendingPowerIo {
    state_write: Option<(PathBuf, PersistedPowerState)>,
    log_events: Vec<(PathBuf, PowerEvent)>,
}

impl PendingPowerIo {
    pub fn flush(self) {
        if let Some((path, state)) = self.state_write {
            let _ = write_json_atomic(&path, &state);
        }
        for (path, ev) in self.log_events {
            let _ = append_jsonl(&path, &ev);
        }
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

fn load_persisted_state(path: &Path) -> Option<PersistedPowerState> {
    let raw = fs::read_to_string(path).ok()?;
    serde_json::from_str(&raw).ok()
}

fn write_json_atomic<T: Serialize>(path: &Path, value: &T) -> std::io::Result<()> {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)?;
    }
    let tmp = path.with_extension("json.tmp");
    let body = serde_json::to_string_pretty(value).map_err(std::io::Error::other)?;
    fs::write(&tmp, body)?;
    fs::rename(&tmp, path)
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
#[path = "power_tests.rs"]
mod tests;
