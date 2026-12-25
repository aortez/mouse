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
/// Maximum pre-wake standby float voltage eligible for the standby-wake OCV relaxation
/// (strictly below `CHARGER_HIGH_V = 12.35 V` so active CV charging never qualifies).
const STANDBY_FLOAT_MAX_V: f64 = 12.30;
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
const CALIBRATION_LOW_DOD_FRAC: f64 = 0.95;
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
    /// Estimated remaining usable energy (`Wh`) above critical cutoff (`10.05 V` OCV).
    #[serde(default)]
    pub remaining_wh: f64,
    /// Estimated remaining runtime in minutes to critical cutoff (`0%` / `10.05 V` OCV) at
    /// smoothed INA219 5V-branch load (`None` while charging/full).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub remaining_minutes: Option<f64>,
    /// Estimated remaining usable energy (`Wh`) above `BatteryLevel::Low` (`10.60 V` under load).
    #[serde(default)]
    pub remaining_to_low_wh: f64,
    /// Estimated remaining runtime in minutes until `BatteryLevel::Low` (`10.60 V`, just above
    /// the `10.50 V` motion floor) at smoothed INA219 5V-branch load (`None` while charging/full).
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
    /// Most recent settled idle observation (updated at the end of each settled-idle tick), so
    /// a rapid replug arriving before the next 1 Hz `idle_history` sample still sees a settled
    /// trailing 3-sample baseline alongside the two latest history points.
    last_idle_point: Option<IdleHistoryPoint>,
    /// 0.1 Hz rolling `(mono_ms, idle_ocv_v, cumulative_bus_wh)` history over the last 15 minutes.
    medium_history: VecDeque<(u64, f64, f64)>,
    last_medium_history_ms: Option<u64>,
    idle_since_ms: Option<u64>,
    full_since_ms: Option<u64>,
    pending_level: Option<(BatteryLevel, u64)>,
    cycle_started_ms: u64,
    prev_sample_ms: Option<u64>,
    events: VecDeque<PowerEvent>,
    event_counts: [u64; 10],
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
                ..PowerSnapshot::default()
            },
            soc_exact_pct: 0.0,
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
            medium_history: VecDeque::with_capacity(96),
            last_medium_history_ms: None,
            idle_since_ms: None,
            full_since_ms: None,
            pending_level: None,
            cycle_started_ms: 0,
            prev_sample_ms: None,
            events: VecDeque::with_capacity(MAX_EVENTS),
            event_counts: [0; 10],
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

    pub fn events(&self) -> Vec<PowerEvent> {
        self.events.iter().cloned().collect()
    }

    pub fn event_counts(&self) -> [(PowerEventKind, u64); 10] {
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
        ]
    }

    /// Persist the current hybrid fuel-gauge state atomically to `state_path` (if configured).
    pub fn save_state(&mut self) {
        let Some(path) = self.state_path.clone() else {
            return;
        };
        if self.snapshot.samples == 0 {
            return;
        }
        let state = PersistedPowerState {
            version: 2,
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
        };
        if write_json_atomic(&path, &state).is_ok() {
            self.last_state_save_ms = Some(self.snapshot.last_mono_ms);
        }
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
        let was_standby = self.low_power_standby;
        self.low_power_standby = active;
        self.standby_wake = None;
        if active {
            self.low_power_standby_since_ms = Some(mono_ms);
            return;
        }
        let Some(standby_since_ms) = self.low_power_standby_since_ms.take() else {
            return;
        };
        if !was_standby {
            return;
        }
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
        let max_standby_i = DEFAULT_FLOAT_IDLE_A - 0.01;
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
        let active_min_i = DEFAULT_FLOAT_IDLE_A - 0.01;
        let active_floor = FLOAT_CHARGE_MIN_V + DEFAULT_FLOAT_IDLE_A * PACK_R_INT_OHM;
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
        let active_min_i = DEFAULT_FLOAT_IDLE_A - 0.01;
        if self
            .idle_current_a
            .is_none_or(|i| i < active_min_i - CURRENT_EMA_EPS)
        {
            return None;
        }
        let active_floor = FLOAT_CHARGE_MIN_V + DEFAULT_FLOAT_IDLE_A * PACK_R_INT_OHM;
        if ema_v >= FLOAT_CHARGE_MIN_V - V_EPS
            || ocv_v >= active_floor - V_EPS
            || ref_v - ema_v < DETACH_MIN_DROP_FROM_PEAK_V - V_EPS
            || ref_ocv - ocv_v < DETACH_MIN_DROP_FROM_PEAK_V - V_EPS
        {
            return None;
        }
        if let Some((inst_v, inst_ocv, inst_cur)) = inst
            && (inst_cur < active_min_i
                || inst_v >= FLOAT_CHARGE_MIN_V - V_EPS
                || inst_ocv >= active_floor - V_EPS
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
        if has_cur && base_has_cur {
            cur_ocv - bocv >= REPLUG_RETURN_RISE_OCV_V - V_EPS
        } else if spans_load_decrease {
            base_has_cur
                && cur_v - bv >= REPLUG_RETURN_RISE_V - V_EPS
                && cur_v - bocv >= REPLUG_RETURN_RISE_OCV_V - V_EPS
        } else {
            cur_v - bv >= REPLUG_RETURN_RISE_V - V_EPS
        }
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
            let spans_ld = self
                .last_load_decrease_ms
                .is_some_and(|ts| ts >= s.p2_mono_ms);
            let (alt_filt_full, alt_inst_full, alt_filt_plateau, alt_inst_plateau) =
                if let Some((sv, socv, sp2)) = s.settled_base {
                    let alt_spans_ld = self.last_load_decrease_ms.is_some_and(|ts| ts >= sp2);
                    let f_full = use_filt
                        && Self::matches_full_attach_jump(
                            cur_v,
                            cur_ocv,
                            has_cur,
                            sv,
                            socv,
                            s.base_has_cur,
                            alt_spans_ld,
                            true,
                        );
                    let i_full = Self::matches_full_attach_jump(
                        inst_v,
                        inst_ocv,
                        inst_has_cur,
                        sv,
                        socv,
                        s.base_has_cur,
                        alt_spans_ld,
                        true,
                    );
                    let f_ret = use_filt
                        && self.matches_plateau_return(
                            cur_v,
                            cur_ocv,
                            has_cur,
                            sv,
                            socv,
                            s.base_has_cur,
                            alt_spans_ld,
                            s.from_plateau,
                            now_ms,
                        );
                    let i_ret = self.matches_plateau_return(
                        inst_v,
                        inst_ocv,
                        inst_has_cur,
                        sv,
                        socv,
                        s.base_has_cur,
                        alt_spans_ld,
                        s.from_plateau,
                        now_ms,
                    );
                    (f_full, i_full, f_ret, i_ret)
                } else {
                    (false, false, false, false)
                };
            let filt_full_jump = (use_filt
                && Self::matches_full_attach_jump(
                    cur_v,
                    cur_ocv,
                    has_cur,
                    s.base_v,
                    s.base_ocv,
                    s.base_has_cur,
                    spans_ld,
                    true,
                ))
                || alt_filt_full;
            let inst_full_jump = Self::matches_full_attach_jump(
                inst_v,
                inst_ocv,
                inst_has_cur,
                s.base_v,
                s.base_ocv,
                s.base_has_cur,
                spans_ld,
                true,
            ) || alt_inst_full;
            let full_jump = filt_full_jump || inst_full_jump;
            let filt_plateau_return = (use_filt
                && self.matches_plateau_return(
                    cur_v,
                    cur_ocv,
                    has_cur,
                    s.base_v,
                    s.base_ocv,
                    s.base_has_cur,
                    spans_ld,
                    s.from_plateau,
                    now_ms,
                ))
                || alt_filt_plateau;
            let inst_plateau_return = self.matches_plateau_return(
                inst_v,
                inst_ocv,
                inst_has_cur,
                s.base_v,
                s.base_ocv,
                s.base_has_cur,
                spans_ld,
                s.from_plateau,
                now_ms,
            ) || alt_inst_plateau;
            let plateau_return = filt_plateau_return || inst_plateau_return;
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
                return Some(SuspectedAttach {
                    from_plateau: s.from_plateau || plateau_return,
                    corroborated: next_corr,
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
        if prev_end >= 2
            && let Some(tail) = self.last_idle_point
            && tail.mono_ms > self.idle_history[prev_end - 1].mono_ms
            && tail.mono_ms < now_ms
            && let Some(candidate) = eval_win([
                self.idle_history[prev_end - 2],
                self.idle_history[prev_end - 1],
                tail,
            ])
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
                None if tail
                    .mono_ms
                    .saturating_sub(self.idle_history[prev_end - 2].mono_ms)
                    >= 1_500 =>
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

    /// True when an inferred `Charging` estimate has affirmative sustained evidence of becoming
    /// stale at `now_ms`: fresh telemetry (not an outage), a 3-sample sustained post-drop plateau
    /// strictly below the float band (in both raw and OCV when current is measured) and >= 0.08 V
    /// below the recent settled charging plateau in both raw voltage and OCV, with non-positive
    /// slope and no short-term rebound.
    pub fn can_operator_clear_inferred_charging_at(&self, now_ms: u64) -> bool {
        if self.snapshot.samples == 0
            || now_ms.saturating_sub(self.snapshot.last_mono_ms) > TELEMETRY_GAP_RESET_MS
            || !self.snapshot.state.is_on_charger()
            || self.snapshot.state == PowerState::Full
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
        let (peak_v, peak_ocv, peak_ms) = match self.latest_float_plateau {
            Some(fp) => {
                let fp_ocv = Self::effective_float_plateau_ocv(fp);
                if fp.ema_v <= sp_v + V_EPS && fp_ocv <= sp_ocv + V_EPS {
                    (fp.ema_v, fp_ocv, fp.mono_ms)
                } else {
                    (sp_v, sp_ocv, sp_ms)
                }
            }
            None => (sp_v, sp_ocv, sp_ms),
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
        if !strict_below && wake_relax.is_none() {
            return false;
        }
        let float_min_ocv = if wake_relax.is_some() {
            FLOAT_CHARGE_MIN_V + DEFAULT_FLOAT_IDLE_A * PACK_R_INT_OHM
        } else {
            strict_float_min_ocv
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
                // If a physical switch proves the cord is unplugged, cancel any inferred-charging
                // false positive below CHARGER_HIGH_V (using the exact same V_EPS predicate as
                // high-voltage attach) so critical shutdown and discharge tracking stay accurate.
                if source == "gpio_switch"
                    && self.snapshot.state.is_on_charger()
                    && !self.has_high_charger_voltage()
                {
                    self.snapshot.state = PowerState::Discharging;
                    self.full_since_ms = None;
                    self.prior_charge_plateau = None;
                    self.attach_suspected_baseline = None;
                    cleared_stale_charger = true;
                } else if source == "operator"
                    && self.can_operator_clear_inferred_charging_at(mono_ms)
                {
                    // Explicit operator unplug confirmation may clear a stale inferred Charging
                    // state only after affirmative voltage/OCV drop below float and cycle peak.
                    // Remember the departed charging plateau and retain settled post-drop points
                    // in `idle_history` so rapid replug or return-to-plateau re-latches cleanly.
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
            let persisted = self.state_path.as_deref().and_then(load_persisted_state);
            if let Some(ref ps) = persisted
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
                        && !ps.last_state.is_on_charger()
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
            self.update_soc_estimate(true, 0.0, true, restored_soc);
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

        let telemetry_gap = prev_gap_ms.is_some_and(|dt| dt > TELEMETRY_GAP_RESET_MS);
        if telemetry_gap {
            // A multi-second telemetry outage must never advance or confirm an in-flight transition
            // debounce, nor carry stale pre-outage dip values into the first recovered sample.
            self.pending_transition = None;
            self.synced_current_streak = 0;
            self.valid_current_since_ms = None;
            self.idle_current_a = None;
            self.float_flat = None;
            self.float_ema_window.clear();
            self.standby_wake = None;
            self.last_idle_point = None;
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
            self.last_idle_point = None;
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
                self.last_idle_point = Some(IdleHistoryPoint {
                    mono_ms,
                    ema_v: self.idle_ema_v,
                    ocv_v: self.idle_ocv_v,
                    has_bus_current: has_cur_now,
                    in_load_transient: in_load_now,
                    in_load_decrease_transient: mono_ms < self.load_decrease_transient_until_ms,
                });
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
        self.update_soc_estimate(motors_idle, delta_wh, false, None);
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

    fn update_soc_estimate(
        &mut self,
        motors_idle: bool,
        delta_wh: f64,
        initial: bool,
        restored_soc: Option<f64>,
    ) {
        // Compensate terminal voltage for IR drop (`V_ocv ≈ V_bus + I * R_int`) when idle
        // so opening the camera or a short motor pulse does not cause the SoC bar to twitch.
        let i_comp = self.effective_current_a();
        let v_ref = if motors_idle {
            self.idle_ema_v
        } else {
            self.snapshot.ema_v
        };
        let raw_soc = estimate_soc_from_ocv(v_ref + i_comp * PACK_R_INT_OHM);
        let smoothed_soc = if initial {
            match restored_soc {
                Some(prev) => 0.75 * prev + 0.25 * raw_soc,
                None => raw_soc,
            }
        } else if self.snapshot.state.is_on_charger() {
            // INA219 measures load rather than charger input current, so track upward via OCV.
            if self.snapshot.state == PowerState::Full {
                (0.95 * self.soc_exact_pct + 0.05 * 100.0).min(100.0)
            } else {
                0.985 * self.soc_exact_pct + 0.015 * raw_soc
            }
        } else {
            // Hybrid coulomb-counting + gentle OCV anchor while discharging.
            let coulomb_soc = if delta_wh > 0.0 && self.usable_wh > 1.0 {
                (self.soc_exact_pct - (delta_wh / self.usable_wh) * 100.0).clamp(0.0, 100.0)
            } else {
                self.soc_exact_pct
            };
            if motors_idle {
                0.992 * coulomb_soc + 0.008 * raw_soc
            } else {
                // Trust coulomb integration during active motor bursts to eliminate sag bounce.
                0.9985 * coulomb_soc + 0.0015 * raw_soc
            }
        }
        .clamp(0.0, 100.0);

        self.soc_exact_pct = smoothed_soc;
        let remaining_wh = (smoothed_soc / 100.0) * self.usable_wh;
        let low_soc_pct = estimate_soc_from_ocv(LOW_ENTER_V + i_comp * PACK_R_INT_OHM);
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
                            let eval_base = |base_v: f64, base_ocv: f64, p2_mono_ms: u64| {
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
                                    && s.corroborated.is_some_and(|(_, corr_ocv)| {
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
                            eval_base(s.base_v, s.base_ocv, s.p2_mono_ms).or_else(|| {
                                s.settled_base
                                    .and_then(|(sv, socv, sp2)| eval_base(sv, socv, sp2))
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

                if paused_medium_attach {
                    // Preserve an already-pending medium-term attachment veto across temporary
                    // current loss ahead of competing unsynchronized triggers (such as raw slope),
                    // pausing its confirmation timer until fresh synchronized current returns.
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
                        self.reset_cycle(mono_ms, ema);
                        self.full_since_ms = None;
                        self.idle_history.clear();
                        self.last_idle_point = None;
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
                } else if inst_medium_holds {
                    // Retain and pause an already-pending medium-term attachment veto during
                    // post-loss filter resynchronization while same-frame OCV still supports the
                    // medium predicate, resuming confirmation once filtered EMAs catch up.
                    if let Some((_, since, _)) = &mut self.pending_transition {
                        *since = since
                            .saturating_add(prev_gap_ms.unwrap_or_default())
                            .min(mono_ms);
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
                // Protect plausible 3S float plateaus on medium-term detach as well and require
                // real compensated OCV decline relative to the recent settled float plateau so
                // a camera load step after a CV-to-float taper never borrows old CV decline.
                let medium_detach_trigger = (below_float
                    && recent_float_dropped
                    && ocv_drop_from_peak >= MEDIUM_DETACH_DROP_FROM_PEAK_OCV_V)
                    .then(|| {
                        medium_detach_ref.and_then(|(t_ref, ocv_ref, _, _)| {
                            let med_spans_uncert = self.spans_detach_uncertainty(t_ref);
                            let ocv_delta = idle_ocv - ocv_ref;
                            ((!med_spans_uncert || has_fresh_current)
                                && ocv_delta <= -MEDIUM_DETACH_DROP_OCV_V)
                                .then(|| {
                                    let mins = mono_ms.saturating_sub(t_ref) as f64 / 60_000.0;
                                    (
                                        PendingStateKind::DetachMedium,
                                        ema,
                                        format!(
                                            "falling {ocv_delta:+.2} V OCV over {mins:.0}m (-{ocv_drop_from_peak:.2} V from peak)"
                                        ),
                                    )
                                })
                        })
                    })
                    .flatten();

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
            });
        }
    }

    fn departed_charging_plateau(&self, mono_ms: u64) -> ChargePlateau {
        let apply_loss_fallback = |plat: ChargePlateau| {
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
                }
            } else {
                ChargePlateau { mono_ms, ..plat }
            }
        };
        if let Some(plat) = self.latest_charging_plateau {
            return apply_loss_fallback(plat);
        }
        if let Some(plat) = self.latest_float_plateau {
            return apply_loss_fallback(plat);
        }
        if let Some((pv, pocv, _)) = self.sustained_peak {
            return ChargePlateau {
                ema_v: pv,
                ocv_v: pocv,
                has_bus_current: self.ever_saw_bus_current && self.has_fresh_bus_current(),
                mono_ms,
            };
        }
        ChargePlateau {
            ema_v: self.cycle_peak_v,
            ocv_v: self.cycle_peak_ocv_v,
            has_bus_current: self.ever_saw_bus_current && self.has_fresh_bus_current(),
            mono_ms,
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
        self.cycle_peak_v = start_v;
        let start_ocv = start_v + self.current_for_ocv() * PACK_R_INT_OHM;
        self.cycle_peak_ocv_v = start_ocv;
        self.sustained_peak = None;
        self.latest_float_plateau = None;
        self.standby_wake = None;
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

    #[test]
    fn persists_hybrid_fuel_gauge_across_restarts_and_calibrates_on_full_discharge() {
        let dir = std::env::temp_dir().join(format!("mouse-power-state-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        let state_path = dir.join("power_state.json");

        // 1. Start near full charge (12.24 V) and discharge ~18.0 Wh down to Low (10.55 V).
        let mut tracker = PowerTracker::with_config(None, Some(state_path.clone()), 0);
        let mut t_ms = 0u64;
        let unix0 = 1_700_100_000u64;
        tracker.observe_with_bus(t_ms, unix0, 12.24, true, Some(0.50), Some(6.1));
        tracker.set_tether_state(TetherState::Disconnected, "operator", t_ms, unix0);
        assert!(tracker.snapshot().soc_pct > 95.0);

        // Simulate 1800 ticks * 4 s = 2.0 hours at 9.0 W = 18.0 Wh discharged while sagging to 10.75 V.
        for i in 1..=1800u64 {
            t_ms += 4_000;
            let frac = i as f64 / 1800.0;
            let v = 12.24 - (12.24 - 10.75) * frac;
            tracker.observe_with_bus(t_ms, unix0 + t_ms / 1000, v, true, Some(0.80), Some(9.0));
        }
        let pre_restart = tracker.snapshot();
        assert!((pre_restart.cycle_wh - 18.0).abs() < 0.2, "{pre_restart:?}");
        tracker.save_state();
        assert!(state_path.exists());

        // 2. Quick daemon restart 30 s later: restores cycle_wh & SoC, but NEVER restores Disconnected tether.
        let mut restarted = PowerTracker::with_config(None, Some(state_path.clone()), 0);
        let restart_unix = unix0 + t_ms / 1000 + 30;
        restarted.observe_with_bus(0, restart_unix, 10.75, true, Some(0.80), Some(9.0));
        let post_restart = restarted.snapshot();
        assert_eq!(post_restart.tether_state, TetherState::Unknown);
        assert_eq!(post_restart.tether_source, "boot_unknown");
        assert!(
            (post_restart.cycle_wh - 18.0).abs() < 0.25,
            "quick restart must preserve active discharge cycle_wh: got {}",
            post_restart.cycle_wh
        );
        assert!(post_restart.cycle_duration_s >= 7_000);

        // 3. Cross below LOW_ENTER_V (10.60 V) for > 3 s -> auto-calibrates usable_wh (~18.0 / 0.95 = 18.95 Wh).
        let mut saw_cal = false;
        let mut rt_ms = 0u64;
        for _ in 0..12 {
            rt_ms += 500;
            let evs = restarted.observe_with_bus(
                rt_ms,
                restart_unix + rt_ms / 1000,
                10.50,
                true,
                Some(0.80),
                Some(8.4),
            );
            saw_cal |= evs.iter().any(|e| e.kind == PowerEventKind::PackCalibrated);
        }
        assert!(saw_cal, "full-to-low run must auto-calibrate pack capacity");
        let cal_snap = restarted.snapshot();
        assert!(cal_snap.soc_calibrated);
        assert!(
            (18.5..=19.6).contains(&cal_snap.usable_wh),
            "expected ~19 Wh calibrated pack capacity, got {}",
            cal_snap.usable_wh
        );

        // 4. Long power-off (24 h later, recharged to 12.20 V): learned usable_wh persists, stale cycle does NOT.
        let mut next_day = PowerTracker::with_config(None, Some(state_path.clone()), 0);
        next_day.observe_with_bus(0, restart_unix + 86_400, 12.20, true, Some(0.45), Some(5.5));
        let nd = next_day.snapshot();
        assert!(nd.soc_calibrated);
        assert!((nd.usable_wh - cal_snap.usable_wh).abs() < 0.05);
        assert!(nd.cycle_wh < 0.01);

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn sustained_critical_battery_counts_down_cancels_on_recovery_and_triggers_safe_shutdown() {
        let mut tracker = PowerTracker::with_config(None, None, 60);
        let unix0 = 1_700_200_000u64;
        // Boot into Critical at 9.95 V off-charger: one sample alone must NOT arm shutdown.
        tracker.observe(0, unix0, 9.95, true);
        assert_eq!(tracker.snapshot().level, BatteryLevel::Critical);
        assert_eq!(tracker.snapshot().critical_shutdown_in_s, None);
        assert!(
            tracker.poll_safe_shutdown(60_000, unix0 + 60).is_none(),
            "telemetry silence after a single boot sample must never trigger safe shutdown"
        );

        // Fresh periodic critical telemetry confirms Critical and counts down cleanly.
        let mut t = 65_000u64;
        for _ in 0..20 {
            tracker.observe(t, unix0 + t / 1000, 9.95, true);
            t += 500;
        }
        assert!(tracker.poll_safe_shutdown(t, unix0 + t / 1000).is_none());
        assert_eq!(tracker.snapshot().critical_shutdown_in_s, Some(50));

        // Sustained voltage recovery cancels the countdown completely.
        for _ in 0..24 {
            t += 500;
            tracker.observe(t, unix0 + t / 1000, 11.40, true);
        }
        assert_eq!(tracker.snapshot().level, BatteryLevel::Ok);
        assert_eq!(tracker.snapshot().critical_shutdown_in_s, None);

        // Drop back into Critical and feed continuous fresh telemetry for 60 s -> fires once.
        let mut fired = 0usize;
        for _ in 0..140 {
            t += 500;
            tracker.observe(t, unix0 + t / 1000, 9.90, true);
            if tracker.poll_safe_shutdown(t, unix0 + t / 1000).is_some() {
                fired += 1;
            }
        }
        assert_eq!(
            fired, 1,
            "sustained fresh critical telemetry must emit SafeShutdown once"
        );
    }

    #[test]
    fn small_voltage_rebound_at_critical_cannot_cancel_safe_shutdown_indefinitely() {
        let unix0 = 1_700_200_000u64;

        // Case A: Physical GPIO switch reports Disconnected -> 9.99 V -> 10.05 V rebound must
        // NOT infer charging and must still fire right at 60 s.
        let mut with_gpio = PowerTracker::with_config(None, None, 60);
        with_gpio.set_tether_state(TetherState::Disconnected, "gpio_switch", 0, unix0);
        let mut fired_at_s = None;
        for m in (0u64..=120_000).step_by(50) {
            let v = if m < 16_000 { 9.99 } else { 10.05 };
            with_gpio.observe_with_bus(m, unix0 + m / 1000, v, true, Some(0.6), Some(6.0));
            if m % 250 == 0 {
                with_gpio.set_tether_state(
                    TetherState::Disconnected,
                    "gpio_switch",
                    m,
                    unix0 + m / 1000,
                );
            }
            if with_gpio.poll_safe_shutdown(m, unix0 + m / 1000).is_some() {
                fired_at_s = Some(m / 1000);
                break;
            }
        }
        assert_eq!(fired_at_s, Some(60));
        assert_ne!(with_gpio.snapshot().state, PowerState::Charging);

        // Case B: Even without a GPIO switch, a 9.99 V -> 10.05 V rebound below CRIT_EXIT_V
        // only gets a bounded grace window (<= 30 s) and STILL triggers safe shutdown.
        let mut no_gpio = PowerTracker::with_config(None, None, 60);
        let mut no_gpio_fired_at_s = None;
        for m in (0u64..=180_000).step_by(50) {
            let v = if m < 16_000 { 9.99 } else { 10.05 };
            no_gpio.observe_with_bus(m, unix0 + m / 1000, v, true, Some(0.6), Some(6.0));
            if no_gpio.poll_safe_shutdown(m, unix0 + m / 1000).is_some() {
                no_gpio_fired_at_s = Some(m / 1000);
                break;
            }
        }
        assert!(
            no_gpio_fired_at_s.is_some_and(|s| s <= 95),
            "expected bounded grace and shutdown <= 95 s without GPIO, got {no_gpio_fired_at_s:?}"
        );
    }

    #[test]
    fn docked_external_power_time_never_pollutes_pack_calibration() {
        let mut learned = Vec::new();
        for dock_s in [0u64, 7_200u64] {
            let mut p = PowerTracker::with_config(None, None, 0);
            let unix = 1_700_200_000u64;
            let mut cur_tether = TetherState::Unknown;
            let mut cal_wh = None;
            for tick in 0..(dock_s + 9_400) * 20 {
                let elapsed = tick * 50;
                let discharge = (tick.saturating_sub(dock_s * 20) as f64 / 20.0).min(9_000.0);
                let tether = if tick < dock_s * 20 {
                    TetherState::Connected
                } else {
                    TetherState::Disconnected
                };
                if cur_tether != tether {
                    p.set_tether_state(tether, "gpio_switch", elapsed, unix + elapsed / 1000);
                    cur_tether = tether;
                }
                let v = 12.20 - 1.70 * discharge / 9_000.0;
                for ev in p.observe_with_bus(
                    elapsed,
                    unix + elapsed / 1000,
                    v,
                    true,
                    Some(6.0 / v),
                    Some(6.0),
                ) {
                    if ev.kind == PowerEventKind::PackCalibrated {
                        cal_wh = Some(p.snapshot().usable_wh);
                    }
                }
            }
            learned.push(cal_wh.expect("full discharge must calibrate pack capacity"));
        }
        assert!(
            (learned[0] - learned[1]).abs() < 0.05,
            "docked time must not inflate calibrated usable_wh: 0s={} vs 7200s={}",
            learned[0],
            learned[1]
        );
        assert!(
            (14.5..=15.3).contains(&learned[1]),
            "expected ~14.87 Wh calibrated pack, got {}",
            learned[1]
        );
    }

    #[test]
    fn safe_shutdown_failure_retries_after_backoff_and_cancels_on_recovery() {
        let mut tracker = PowerTracker::with_config(None, None, 10);
        let unix0 = 1_700_300_000u64;
        let mut t = 0u64;
        let mut first_fired = false;
        while t <= 12_000 {
            tracker.observe(t, unix0 + t / 1000, 9.90, true);
            if tracker.poll_safe_shutdown(t, unix0 + t / 1000).is_some() {
                first_fired = true;
                break;
            }
            t += 500;
        }
        assert!(first_fired);

        // Report host poweroff failure -> must clear latch and retry after SAFE_SHUTDOWN_RETRY_SECS.
        let fail_ev = tracker.report_safe_shutdown_failed(t, unix0 + t / 1000, "sudo exit 1");
        assert!(fail_ev.detail.contains("retrying"));
        assert_eq!(
            tracker.snapshot().critical_shutdown_in_s,
            Some(SAFE_SHUTDOWN_RETRY_SECS)
        );

        let fail_t = t;
        let mut retried_at = None;
        for _ in 0..40 {
            t += 500;
            tracker.observe(t, unix0 + t / 1000, 9.90, true);
            if tracker.poll_safe_shutdown(t, unix0 + t / 1000).is_some() {
                retried_at = Some(t - fail_t);
                break;
            }
        }
        assert_eq!(retried_at, Some(SAFE_SHUTDOWN_RETRY_SECS * 1000));

        // Fail again, then recover voltage before retry expires -> retry must cancel.
        tracker.report_safe_shutdown_failed(t, unix0 + t / 1000, "sudo exit 1");
        for _ in 0..24 {
            t += 500;
            tracker.observe(t, unix0 + t / 1000, 11.40, true);
            assert!(tracker.poll_safe_shutdown(t, unix0 + t / 1000).is_none());
        }
        assert_eq!(tracker.snapshot().level, BatteryLevel::Ok);
        assert_eq!(tracker.snapshot().critical_shutdown_in_s, None);
    }

    #[test]
    fn reads_physical_tether_gpio_active_high_and_active_low() {
        let dir = std::env::temp_dir().join(format!("mouse-tether-gpio-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let pin = dir.join("value");

        fs::write(&pin, "1\n").unwrap();
        assert_eq!(read_tether_gpio(&pin, false), Some(TetherState::Connected));
        assert_eq!(
            read_tether_gpio(&pin, true),
            Some(TetherState::Disconnected)
        );

        fs::write(&pin, "0\n").unwrap();
        assert_eq!(
            read_tether_gpio(&pin, false),
            Some(TetherState::Disconnected)
        );
        assert_eq!(read_tether_gpio(&pin, true), Some(TetherState::Connected));

        fs::write(&pin, "bogus\n").unwrap();
        assert_eq!(read_tether_gpio(&pin, false), None);

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn replays_overnight_charger_float_and_gentle_unplug_without_cycle_pollution() {
        // Replays the observed Dec 22-23 rover timeline where the 3S charger climbed slowly from
        // 11.97 V -> 12.21 V under ~6.3 W idle load, floated at 12.20-12.21 V for 1 h, saw a
        // +1.5 W camera load step while still on charger, and was then unplugged (12.21 -> 11.81 V).
        let mut tracker = PowerTracker::new(None);
        let unix0 = 1_798_007_350u64;
        let mut saw_attach = false;
        let mut saw_full = false;
        let mut saw_detach = false;

        // Phase 1 (0..45 min): slow CV climb 11.97 -> 12.16 V at 6.5 W with 0.01 V quantization.
        for step in 0..2_700u64 {
            let t_ms = step * 1_000;
            let raw_v = 11.97 + 0.19 * (step as f64 / 2_700.0);
            let q_v = (raw_v * 100.0).round() / 100.0;
            let w = if step % 30 < 3 { 7.4 } else { 6.3 };
            for ev in
                tracker.observe_with_bus(t_ms, unix0 + step, q_v, true, Some(w / q_v), Some(w))
            {
                if ev.kind == PowerEventKind::ChargerAttached {
                    saw_attach = true;
                }
            }
        }
        assert!(
            saw_attach,
            "slow CV climb under steady load must infer ChargerAttached, state={:?}",
            tracker.snapshot().state
        );
        assert_eq!(tracker.snapshot().state, PowerState::Charging);
        assert_eq!(tracker.snapshot().tether_state, TetherState::Connected);
        assert!(tracker.snapshot().remaining_minutes.is_none());
        assert!(tracker.snapshot().remaining_to_low_minutes.is_none());

        // Phase 2 (45..95 min): float plateau at 12.20-12.21 V (including a 10 min +1.5 W camera
        // load burst causing -0.04 V IR sag that must NOT trigger a false detach).
        for step in 2_700..5_700u64 {
            let t_ms = step * 1_000;
            let camera_on = (4_200..4_800).contains(&step);
            let (v, w) = if camera_on {
                (12.17, 7.6)
            } else {
                (12.21, 6.1)
            };
            for ev in tracker.observe_with_bus(t_ms, unix0 + step, v, true, Some(w / v), Some(w)) {
                if ev.kind == PowerEventKind::ChargeFull {
                    saw_full = true;
                }
                assert_ne!(
                    ev.kind,
                    PowerEventKind::ChargerDetached,
                    "camera load step during float plateau must not falsely detach: {ev:?}"
                );
            }
        }
        assert!(
            saw_full,
            "sustained 12.21 V float plateau must emit ChargeFull, state={:?}",
            tracker.snapshot().state
        );
        assert_eq!(tracker.snapshot().state, PowerState::Full);

        // Phase 3 (95..125 min): unplug from float (12.21 -> 12.04 V over first 5 min, then
        // -0.010 V/min down to 11.79 V with 0.01 V quantization and periodic CPU bursts).
        for i in 0..1_800u64 {
            let step = 5_700 + i;
            let t_ms = step * 1_000;
            let base_v = if i < 300 {
                12.21 - 0.17 * (i as f64 / 300.0)
            } else {
                12.04 - 0.25 * ((i - 300) as f64 / 1_500.0)
            };
            let (v_raw, w) = if i % 15 == 0 {
                (base_v - 0.02, 7.5)
            } else {
                (base_v, 6.6)
            };
            let q_v = (v_raw * 100.0).round() / 100.0;
            for ev in
                tracker.observe_with_bus(t_ms, unix0 + step, q_v, true, Some(w / q_v), Some(w))
            {
                if ev.kind == PowerEventKind::ChargerDetached {
                    saw_detach = true;
                }
            }
        }
        assert!(
            saw_detach,
            "gentle unplug from 12.21 V float must emit ChargerDetached, state={:?}",
            tracker.snapshot().state
        );
        let snap = tracker.snapshot();
        assert_eq!(snap.state, PowerState::Discharging);
        assert_eq!(snap.tether_state, TetherState::Unknown);
        // Overnight float energy (~10 Wh) must NOT contaminate the post-unplug discharge cycle.
        assert!(
            snap.cycle_wh < 4.0,
            "post-unplug cycle_wh should exclude overnight float energy, got {:.2} Wh",
            snap.cycle_wh
        );
        let rem_crit = snap.remaining_minutes.expect("critical runtime present");
        let rem_low = snap
            .remaining_to_low_minutes
            .expect("low-threshold runtime present");
        assert!(
            rem_low < rem_crit && rem_low > 40.0,
            "expected low-threshold runtime ({rem_low:.1}m) < critical ({rem_crit:.1}m)"
        );
    }

    #[test]
    fn detects_unknown_to_discharging_under_quantized_centivolt_noise() {
        // Replays booting unplugged at 11.97 V with 0.01 V ADC quantization and periodic CPU load
        // spikes that previously bounced the 60 s raw-voltage slope positive and trapped state in Unknown.
        let mut tracker = PowerTracker::new(None);
        let unix0 = 1_798_020_000u64;
        for step in 0..1_200u64 {
            let t_ms = step * 1_000;
            let base_v = 11.97 - 0.21 * (step as f64 / 1_200.0); // -0.0105 V/min
            let (v_raw, w) = if step % 20 < 2 {
                (base_v - 0.03, 7.6)
            } else {
                (base_v, 6.5)
            };
            let q_v = (v_raw * 100.0).round() / 100.0;
            let _ = tracker.observe_with_bus(t_ms, unix0 + step, q_v, true, Some(w / q_v), Some(w));
        }
        assert_eq!(
            tracker.snapshot().state,
            PowerState::Discharging,
            "sustained discharge under centivolt noise must transition Unknown -> Discharging"
        );
    }

    #[test]
    fn computes_remaining_to_low_margin_and_zeros_at_low_threshold() {
        let mut tracker = PowerTracker::new(None);
        tracker.observe_with_bus(0, 1_700_000_000, 11.81, true, Some(0.56), Some(6.7));
        let mid = tracker.snapshot();
        assert!(mid.remaining_to_low_wh > 0.0 && mid.remaining_to_low_wh < mid.remaining_wh);
        let mid_low = mid.remaining_to_low_minutes.unwrap();
        let mid_crit = mid.remaining_minutes.unwrap();
        assert!(
            mid_low < mid_crit && (mid_crit - mid_low) >= 8.0,
            "expected meaningful low-vs-critical gap: low={mid_low:.1}m crit={mid_crit:.1}m"
        );

        // At 10.55 V (already in Low band under 0.65 A load), remaining_to_low hits 0 while
        // critical shutdown still has a small positive margin above 10.05 V.
        let mut low_tracker = PowerTracker::new(None);
        low_tracker.observe_with_bus(0, 1_700_000_000, 10.55, true, Some(0.65), Some(6.9));
        let low_snap = low_tracker.snapshot();
        assert_eq!(low_snap.remaining_to_low_wh, 0.0);
        assert_eq!(low_snap.remaining_to_low_minutes, Some(0.0));
        assert!(low_snap.remaining_wh > 0.0);
        assert!(low_snap.remaining_minutes.unwrap() > 0.0);
    }

    #[test]
    fn detects_float_plateau_when_booting_already_charged_and_respects_gpio_unplugged() {
        // Booting already at a steady 12.20 V float under 6.1 W load for 11 min must infer
        // ChargerAttached -> Charging (then Full) because a 3S pack cannot hold flat under ~1.1 Wh load.
        let mut tracker = PowerTracker::new(None);
        let unix0 = 1_798_010_000u64;
        let mut saw_attach = false;
        let mut saw_full = false;
        for step in 0..1_050u64 {
            let t_ms = step * 1_000;
            let v = if step % 25 == 0 { 12.19 } else { 12.20 };
            let w = 6.1;
            for ev in tracker.observe_with_bus(t_ms, unix0 + step, v, true, Some(w / v), Some(w)) {
                saw_attach |= ev.kind == PowerEventKind::ChargerAttached;
                saw_full |= ev.kind == PowerEventKind::ChargeFull;
            }
        }
        assert!(
            saw_attach,
            "12.20 V steady float under load must infer ChargerAttached"
        );
        assert!(saw_full, "12.20 V steady float must advance to ChargeFull");
        assert_eq!(tracker.snapshot().state, PowerState::Full);

        // If a physical GPIO switch confirms Disconnected, float-plateau inference stays inhibited.
        let mut gpio_unplugged = PowerTracker::new(None);
        gpio_unplugged.set_tether_state(TetherState::Disconnected, "gpio_switch", 0, unix0);
        for step in 0..900u64 {
            let t_ms = step * 1_000;
            let evs = gpio_unplugged.observe_with_bus(
                t_ms,
                unix0 + step,
                12.20,
                true,
                Some(0.50),
                Some(6.1),
            );
            assert!(
                !evs.iter()
                    .any(|e| e.kind == PowerEventKind::ChargerAttached),
                "gpio_switch Disconnected must inhibit float-plateau attach: {evs:?}"
            );
        }
        assert!(!gpio_unplugged.snapshot().state.is_on_charger());
    }

    #[test]
    fn detects_unplug_drop_during_fan_spindown_and_quiet_high_soc_unplug() {
        let unix0 = 1_798_030_000u64;

        // Case A (#28 live incident): charging around 11.78 V with fan spinning (6.3 W), then
        // unplug drops 11.78 -> 11.38 V (-0.40 V) at the exact moment fan spins down (6.3 -> 5.4 W),
        // followed by a flat -0.01 V/min battery plateau. Must detach cleanly within seconds.
        let mut tracker = PowerTracker::new(None);
        let mut t = 0u64;
        // Establish inferred Charging state via +0.40 V attach jump, then settle at 11.78 V @ 6.3 W.
        tracker.observe_with_bus(t, unix0, 11.38, true, Some(0.55), Some(6.3));
        for _ in 0..20 {
            t += 500;
            tracker.observe_with_bus(t, unix0 + t / 1000, 11.38, true, Some(0.55), Some(6.3));
        }
        for _ in 0..24 {
            t += 500;
            tracker.observe_with_bus(t, unix0 + t / 1000, 11.78, true, Some(0.54), Some(6.3));
        }
        assert_eq!(tracker.snapshot().state, PowerState::Charging);
        assert_eq!(tracker.snapshot().tether_state, TetherState::Connected);

        for _ in 0..16 {
            t += 500;
            tracker.observe_with_bus(t, unix0 + t / 1000, 11.78, true, Some(0.54), Some(6.3));
        }
        let unplug_t = t;
        let mut detached_after_ms = None;
        for step in 0..40u64 {
            t += 500;
            let v = 11.38 - 0.01 * (step as f64 / 120.0);
            let evs = tracker.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.47), Some(5.4));
            if evs
                .iter()
                .any(|e| e.kind == PowerEventKind::ChargerDetached)
            {
                detached_after_ms = Some(t - unplug_t);
                break;
            }
        }
        assert!(
            detached_after_ms.is_some_and(|ms| ms <= 10_000),
            "unplug during fan spindown must emit ChargerDetached within 10 s, got {detached_after_ms:?}"
        );
        assert_eq!(tracker.snapshot().state, PowerState::Discharging);
        assert_eq!(tracker.snapshot().tether_state, TetherState::Unknown);

        // Case B (quiet 79% SoC unplug): charging at 11.90 V @ 5.40 W (fan=0 rpm), then unplug
        // drops 11.90 -> 11.67 V (-0.23 V raw / -0.22 V OCV) and settles flat. Must detach quickly
        // instead of stalling for 15 minutes until medium_detach_trigger.
        let mut quiet = PowerTracker::new(None);
        let mut qt = 0u64;
        quiet.observe_with_bus(qt, unix0, 11.55, true, Some(0.47), Some(5.4));
        for _ in 0..20 {
            qt += 500;
            quiet.observe_with_bus(qt, unix0 + qt / 1000, 11.55, true, Some(0.47), Some(5.4));
        }
        for _ in 0..24 {
            qt += 500;
            quiet.observe_with_bus(qt, unix0 + qt / 1000, 11.90, true, Some(0.45), Some(5.4));
        }
        assert_eq!(quiet.snapshot().state, PowerState::Charging);
        for _ in 0..16 {
            qt += 500;
            quiet.observe_with_bus(qt, unix0 + qt / 1000, 11.90, true, Some(0.45), Some(5.4));
        }
        let quiet_unplug_t = qt;
        let mut quiet_detached_ms = None;
        for _ in 0..40 {
            qt += 500;
            let evs =
                quiet.observe_with_bus(qt, unix0 + qt / 1000, 11.67, true, Some(0.49), Some(5.74));
            if evs
                .iter()
                .any(|e| e.kind == PowerEventKind::ChargerDetached)
            {
                quiet_detached_ms = Some(qt - quiet_unplug_t);
                break;
            }
        }
        assert!(
            quiet_detached_ms.is_some_and(|ms| ms <= 10_000),
            "quiet -0.23 V unplug must emit ChargerDetached within 10 s, got {quiet_detached_ms:?}"
        );
        assert_eq!(quiet.snapshot().state, PowerState::Discharging);
    }

    #[test]
    fn operator_tether_disconnect_requires_affirmative_unplug_evidence() {
        let unix0 = 1_798_040_000u64;

        // Helper to feed fixed voltage/current at 20 Hz.
        let feed = |tr: &mut PowerTracker, t_start: u64, t_end: u64, v: f64, a: f64| {
            let mut t = t_start;
            while t < t_end {
                t += 50;
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
            }
        };

        // 1. Freshly attached charger at 11.78 V (and rising 11.78 -> 11.80 V): no drop below
        // peak, so operator disconnect MUST be blocked.
        let mut fresh = PowerTracker::new(None);
        fresh.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        feed(&mut fresh, 0, 10_000, 11.40, 0.50);
        feed(&mut fresh, 10_000, 15_000, 11.78, 0.50);
        assert_eq!(fresh.snapshot().state, PowerState::Charging);
        assert!(!fresh.can_operator_clear_inferred_charging());
        assert!(fresh.operator_disconnect_block_reason().is_some());
        let blk = fresh.motion_block_reason().unwrap();
        assert!(
            !blk.contains("POST /tether") && blk.contains("unplug AC cord first"),
            "active charging motion block must not recommend POST /tether: {blk}"
        );

        // 2. Confirmed Full float at 12.20 V: operator disconnect MUST be blocked.
        let mut float_tr = PowerTracker::new(None);
        for step in 0..=1_050u64 {
            let t = step * 1_000;
            float_tr.observe_with_bus(t, unix0 + step, 12.20, true, Some(0.50), Some(6.10));
        }
        assert_eq!(float_tr.snapshot().state, PowerState::Full);
        assert!(!float_tr.can_operator_clear_inferred_charging());
        assert!(float_tr.operator_disconnect_block_reason().is_some());

        // 3. High charger voltage (12.42 V) even during the 3 s attach debounce while state is
        // still Unknown: both operator disconnect and motion MUST be blocked immediately.
        let mut debounce = PowerTracker::new(None);
        debounce.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        feed(&mut debounce, 0, 10_000, 11.40, 0.50);
        feed(&mut debounce, 10_000, 11_500, 12.42, 0.45);
        assert_eq!(debounce.snapshot().state, PowerState::Unknown);
        assert!(debounce.operator_disconnect_block_reason().is_some());
        assert!(debounce.motion_block_reason().is_some());

        // 4. Camera load step on charger (11.80 V @ 0.45 A -> 11.71 V @ 0.81 A, -0.09 V raw,
        // 0.00 V OCV): OCV did not drop below peak, so operator disconnect stays blocked.
        let mut cam_load = PowerTracker::new(None);
        cam_load.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(5.13));
        feed(&mut cam_load, 0, 10_000, 11.40, 0.45);
        feed(&mut cam_load, 10_000, 90_000, 11.80, 0.45);
        feed(&mut cam_load, 90_000, 96_000, 11.71, 0.81);
        assert_eq!(cam_load.snapshot().state, PowerState::Charging);
        assert!(!cam_load.can_operator_clear_inferred_charging());
        assert!(cam_load.operator_disconnect_block_reason().is_some());

        // 5. Mild real unplug below float (11.80 -> 11.68 V, -0.12 V raw & OCV): affirmative
        // unplug drop allows operator confirmation to clear stale Charging -> Unknown, resets
        // cycle counters, unblocks motion, and still re-latches on later replug (+0.40 V).
        let mut mild = PowerTracker::new(None);
        mild.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        feed(&mut mild, 0, 10_000, 11.40, 0.50);
        feed(&mut mild, 10_000, 95_000, 11.80, 0.50);
        feed(&mut mild, 95_000, 101_000, 11.68, 0.50);
        assert_eq!(mild.snapshot().state, PowerState::Charging);
        assert!(mild.can_operator_clear_inferred_charging());
        assert!(mild.operator_disconnect_block_reason().is_none());
        let ev = mild
            .set_tether_state(TetherState::Disconnected, "operator", 101_000, unix0 + 101)
            .expect("expected TetherChanged event");
        assert_eq!(ev.kind, PowerEventKind::TetherChanged);
        assert_eq!(mild.snapshot().tether_state, TetherState::Disconnected);
        assert_eq!(mild.snapshot().state, PowerState::Unknown);
        assert_eq!(mild.snapshot().cycle_wh, 0.0);
        assert_eq!(mild.snapshot().cycle_ah, 0.0);
        assert_eq!(mild.snapshot().cycle_duration_s, 0);
        assert!(mild.motion_block_reason().is_none());

        // Replugging later (+0.40 V jump) automatically re-latches Charging + Connected.
        feed(&mut mild, 101_000, 111_000, 11.68, 0.50);
        feed(&mut mild, 111_000, 121_000, 12.08, 0.50);
        assert_eq!(mild.snapshot().state, PowerState::Charging);
        assert_eq!(mild.snapshot().tether_state, TetherState::Connected);
    }

    #[test]
    fn fast_detach_rejects_cv_to_float_taper_spikes_split_refs_and_pure_ir_load_steps() {
        let unix0 = 1_798_050_000u64;
        let feed = |tr: &mut PowerTracker, t_start: u64, t_end: u64, v: f64, a: Option<f64>| {
            let mut t = t_start;
            while t < t_end {
                t += 50;
                let w = a.map(|cur| v * cur);
                let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, w);
                assert!(
                    !evs.iter()
                        .any(|e| e.kind == PowerEventKind::ChargerDetached),
                    "unexpected ChargerDetached at t={t}ms (v={v}, a={a:?}): {evs:?}"
                );
            }
        };

        // 1. 20 s CV-to-float taper (12.42 -> 12.20 V at 0.50 A) must stay Charging.
        let mut cv = PowerTracker::new(None);
        cv.observe_with_bus(0, unix0, 12.42, true, Some(0.50), Some(6.21));
        feed(&mut cv, 0, 10_000, 12.42, Some(0.50));
        for step in 1..=400u64 {
            let t = 10_000 + step * 50;
            let v = 12.42 - 0.22 * (step as f64 / 400.0);
            let evs = cv.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.50), Some(v * 0.50));
            assert!(
                !evs.iter()
                    .any(|e| e.kind == PowerEventKind::ChargerDetached)
            );
        }
        feed(&mut cv, 30_000, 50_000, 12.20, Some(0.50));
        assert_eq!(cv.snapshot().state, PowerState::Charging);

        // 2. CV-to-float followed by camera load increase (12.42 -> 12.23 -> 12.18 V @ 7.0 W)
        // and without current telemetry (12.40 -> 12.17 V) must stay Charging.
        let mut cv_cam = PowerTracker::new(None);
        cv_cam.observe_with_bus(0, unix0, 12.42, true, Some(0.45), Some(5.59));
        feed(&mut cv_cam, 0, 10_000, 12.42, Some(0.45));
        feed(&mut cv_cam, 10_000, 20_000, 12.23, Some(0.45));
        feed(&mut cv_cam, 20_000, 45_000, 12.18, Some(7.0 / 12.18));
        assert_eq!(cv_cam.snapshot().state, PowerState::Charging);

        let mut no_cur = PowerTracker::new(None);
        no_cur.observe(0, unix0, 12.40, true);
        feed(&mut no_cur, 0, 10_000, 12.40, None);
        feed(&mut no_cur, 10_000, 20_000, 12.22, None);
        feed(&mut no_cur, 20_000, 45_000, 12.17, None);
        assert_eq!(no_cur.snapshot().state, PowerState::Charging);

        // 3. 800 ms upward voltage spike during steady charging (both float 12.20 V and sub-float
        // 11.80 V) must NOT poison the baseline or cause delayed ChargerDetached.
        for base_v in [12.20, 11.80] {
            let mut spike = PowerTracker::new(None);
            spike.observe_with_bus(
                0,
                unix0,
                base_v - 0.40,
                true,
                Some(0.50),
                Some((base_v - 0.40) * 0.50),
            );
            feed(&mut spike, 0, 10_000, base_v - 0.40, Some(0.50));
            feed(&mut spike, 10_000, 25_000, base_v, Some(0.50));
            assert_eq!(spike.snapshot().state, PowerState::Charging);
            feed(&mut spike, 25_000, 25_800, base_v + 0.30, Some(0.50));
            feed(&mut spike, 25_800, 60_000, base_v, Some(0.50));
            assert_eq!(spike.snapshot().state, PowerState::Charging);
        }

        // 4. Split-reference tuple attack (A: 12.42@0.45A, B: 12.38@0.76A, now: 12.21@0.55A)
        // must NOT combine separate timestamps into a false detach.
        let mut split = PowerTracker::new(None);
        split.observe_with_bus(0, unix0, 12.42, true, Some(0.45), Some(12.42 * 0.45));
        feed(&mut split, 0, 10_000, 12.42, Some(0.45));
        feed(&mut split, 10_000, 20_000, 12.38, Some(0.76));
        feed(&mut split, 20_000, 60_000, 12.21, Some(0.55));
        assert_eq!(split.snapshot().state, PowerState::Charging);

        // 5. Pure-IR heavy load step (constant OCV) above and below float must NEVER detach,
        // even after the 15 s load-transient suppression expires.
        for (v_hi, v_lo) in [(12.52, 12.25), (12.00, 11.73)] {
            let mut ir_chg = PowerTracker::new(None);
            ir_chg.observe_with_bus(
                0,
                unix0,
                v_hi - 0.40,
                true,
                Some(0.45),
                Some((v_hi - 0.40) * 0.45),
            );
            feed(&mut ir_chg, 0, 10_000, v_hi - 0.40, Some(0.45));
            feed(&mut ir_chg, 10_000, 30_000, v_hi, Some(0.45));
            assert_eq!(ir_chg.snapshot().state, PowerState::Charging);
            feed(&mut ir_chg, 30_000, 75_000, v_lo, Some(1.53));
            assert_eq!(ir_chg.snapshot().state, PowerState::Charging);
        }

        // 6. Pure-IR 2 s load sag & rebound off-charger (11.80@0.50A -> 11.53@1.58A -> 11.80@0.50A,
        // constant OCV) must NOT replay as ChargerAttached 20 s later.
        let mut ir_off = PowerTracker::new(None);
        ir_off.observe_with_bus(0, unix0, 11.80, true, Some(0.50), Some(5.90));
        for (t0, t1, v, a) in [
            (0u64, 10_000u64, 11.80, 0.50),
            (10_000, 12_000, 11.53, 1.58),
            (12_000, 55_000, 11.80, 0.50),
        ] {
            let mut t = t0;
            while t < t1 {
                t += 50;
                let evs =
                    ir_off.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
                assert!(
                    !evs.iter()
                        .any(|e| e.kind == PowerEventKind::ChargerAttached),
                    "pure-IR load sag rebound must not emit ChargerAttached at t={t}ms: {evs:?}"
                );
            }
        }
        assert_eq!(ir_off.snapshot().state, PowerState::Unknown);
    }

    #[test]
    fn gpio_switch_unplug_from_float_resets_docked_cycle_counters() {
        let unix0 = 1_798_060_000u64;
        let mut tracker = PowerTracker::new(None);
        // Float-charge at 12.20 V for 16 min so Full is reached and cycle accumulates >0.5 Wh.
        for step in 0..=1_000u64 {
            let t = step * 1_000;
            tracker.observe_with_bus(t, unix0 + step, 12.20, true, Some(0.50), Some(6.10));
        }
        assert_eq!(tracker.snapshot().state, PowerState::Full);
        assert_eq!(tracker.snapshot().tether_state, TetherState::Connected);
        assert!(tracker.snapshot().cycle_wh > 0.5);
        assert!(tracker.snapshot().cycle_duration_s > 300);

        let _ = tracker.set_tether_state(
            TetherState::Disconnected,
            "gpio_switch",
            1_001_000,
            unix0 + 1_001,
        );
        let snap = tracker.snapshot();
        assert_eq!(snap.tether_state, TetherState::Disconnected);
        assert_eq!(snap.state, PowerState::Discharging);
        assert_eq!(snap.cycle_wh, 0.0);
        assert_eq!(snap.cycle_ah, 0.0);
        assert_eq!(snap.cycle_duration_s, 0);
    }

    #[test]
    fn extended_adversarial_probes_preserve_safety_invariants() {
        let unix0 = 1_798_070_000u64;
        let feed = |tr: &mut PowerTracker, t_start: u64, t_end: u64, v: f64, a: Option<f64>| {
            let mut t = t_start;
            while t < t_end {
                t += 50;
                let w = a.map(|cur| v * cur);
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, w);
            }
        };

        // 1. 500 ms voltage spike (11.78 -> 11.92 -> 11.78 V) must NOT poison sustained peak or
        // authorize operator disconnect.
        let mut spike_op = PowerTracker::new(None);
        spike_op.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        feed(&mut spike_op, 0, 10_000, 11.40, Some(0.50));
        feed(&mut spike_op, 10_000, 25_000, 11.78, Some(0.50));
        assert_eq!(spike_op.snapshot().state, PowerState::Charging);
        feed(&mut spike_op, 25_000, 25_500, 11.92, Some(0.50));
        feed(&mut spike_op, 25_500, 40_000, 11.78, Some(0.50));
        assert!(!spike_op.can_operator_clear_inferred_charging());
        assert!(spike_op.operator_disconnect_block_reason().is_some());

        // 2. Rapid replug 1 s after a valid operator clear at 11.68 V -> blocks motion immediately
        // and re-latches Charging + Connected within 9 s.
        let mut replug = PowerTracker::new(None);
        replug.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        feed(&mut replug, 0, 10_000, 11.40, Some(0.50));
        feed(&mut replug, 10_000, 95_000, 11.80, Some(0.50));
        feed(&mut replug, 95_000, 101_000, 11.68, Some(0.50));
        assert!(replug.can_operator_clear_inferred_charging());
        let _ =
            replug.set_tether_state(TetherState::Disconnected, "operator", 101_000, unix0 + 101);
        assert!(replug.motion_block_reason().is_none());
        feed(&mut replug, 101_000, 102_000, 11.68, Some(0.50));
        feed(&mut replug, 102_000, 103_000, 12.08, Some(0.50));
        assert!(
            replug.motion_block_reason().is_some(),
            "rapid replug 1 s after operator clear must block motion immediately"
        );
        feed(&mut replug, 103_000, 111_000, 12.08, Some(0.50));
        assert_eq!(replug.snapshot().state, PowerState::Charging);
        assert_eq!(replug.snapshot().tether_state, TetherState::Connected);

        // 3. Interrupted attach debounce: pending 11.40 -> 11.78 V attach plus camera load step
        // (11.74 V @ 0.66 A, constant OCV) must stay blocked and confirm Charging.
        let mut intr = PowerTracker::new(None);
        intr.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        let _ = intr.set_tether_state(TetherState::Disconnected, "operator", 50, unix0);
        feed(&mut intr, 50, 10_000, 11.40, Some(0.50));
        feed(&mut intr, 10_000, 11_500, 11.78, Some(0.50));
        assert!(intr.motion_block_reason().is_some());
        feed(&mut intr, 11_500, 13_000, 11.74, Some(0.66));
        assert!(
            intr.motion_block_reason().is_some(),
            "camera load step during attach debounce must not unlock motion"
        );
        feed(&mut intr, 13_000, 18_000, 11.74, Some(0.66));
        assert_eq!(intr.snapshot().state, PowerState::Charging);
        assert_eq!(intr.snapshot().tether_state, TetherState::Connected);

        // 4. Early startup attach 3.5 s after boot must block motion and attach cleanly.
        let mut early = PowerTracker::new(None);
        early.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        let _ = early.set_tether_state(TetherState::Disconnected, "operator", 50, unix0);
        feed(&mut early, 50, 3_500, 11.40, Some(0.50));
        feed(&mut early, 3_500, 4_500, 11.80, Some(0.50));
        assert!(early.motion_block_reason().is_some());
        feed(&mut early, 4_500, 12_000, 11.80, Some(0.50));
        assert_eq!(early.snapshot().state, PowerState::Charging);

        // 5. Exact IEEE-754 boundary rounding: 12.11 -> 12.35 V must trigger high-voltage guard,
        // and 12.35 -> 12.12 V must stay protected inside the float band.
        let mut exact_hi = PowerTracker::new(None);
        exact_hi.observe_with_bus(0, unix0, 12.11, true, Some(0.50), Some(6.055));
        feed(&mut exact_hi, 0, 10_000, 12.11, Some(0.50));
        feed(&mut exact_hi, 10_000, 15_000, 12.35, Some(0.50));
        assert!(exact_hi.operator_disconnect_block_reason().is_some());
        assert!(exact_hi.motion_block_reason().is_some());

        let mut exact_fl = PowerTracker::new(None);
        exact_fl.observe_with_bus(0, unix0, 12.35, true, Some(0.50), Some(6.175));
        feed(&mut exact_fl, 0, 10_000, 12.35, Some(0.50));
        feed(&mut exact_fl, 10_000, 40_000, 12.12, Some(0.50));
        assert_eq!(exact_fl.snapshot().state, PowerState::Charging);

        // 6. Pure-IR load step (11.80@0.45A -> 11.53@1.53A) followed by missing current telemetry
        // (or sparse 0.5 Hz current) must NEVER replay as a raw detach.
        let mut drop_cur = PowerTracker::new(None);
        drop_cur.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(5.13));
        feed(&mut drop_cur, 0, 10_000, 11.40, Some(0.45));
        feed(&mut drop_cur, 10_000, 30_000, 11.80, Some(0.45));
        assert_eq!(drop_cur.snapshot().state, PowerState::Charging);
        feed(&mut drop_cur, 30_000, 45_000, 11.53, Some(1.53));
        feed(&mut drop_cur, 45_000, 110_000, 11.53, None);
        assert_eq!(drop_cur.snapshot().state, PowerState::Charging);

        let mut sparse_cur = PowerTracker::new(None);
        sparse_cur.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(5.13));
        feed(&mut sparse_cur, 0, 10_000, 11.40, Some(0.45));
        feed(&mut sparse_cur, 10_000, 30_000, 11.80, Some(0.45));
        for step in 1..=800u64 {
            let t = 30_000 + step * 50;
            let a = (t % 2_000 == 0).then_some(1.53);
            let w = a.map(|cur| 11.53 * cur);
            sparse_cur.observe_with_bus(t, unix0 + t / 1000, 11.53, true, a, w);
        }
        assert_eq!(sparse_cur.snapshot().state, PowerState::Charging);

        // 7. Telemetry outage (4.5 s) right after a 500 ms dip (11.78 -> 11.46 V) must reset
        // pending detach and NOT confirm ChargerDetached upon recovery at 11.78 V.
        let mut gap_tr = PowerTracker::new(None);
        gap_tr.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        feed(&mut gap_tr, 0, 10_000, 11.40, Some(0.50));
        feed(&mut gap_tr, 10_000, 30_000, 11.78, Some(0.50));
        assert_eq!(gap_tr.snapshot().state, PowerState::Charging);
        feed(&mut gap_tr, 30_000, 30_500, 11.46, Some(0.50));
        // 4.5 s telemetry silence, then recover back at 11.78 V.
        gap_tr.observe_with_bus(35_000, unix0 + 35, 11.78, true, Some(0.50), Some(5.89));
        feed(&mut gap_tr, 35_000, 45_000, 11.78, Some(0.50));
        assert_eq!(gap_tr.snapshot().state, PowerState::Charging);

        // 8. Extended 4-minute CV-to-float taper and float camera step must stay Charging/Full.
        let mut long_cv = PowerTracker::new(None);
        long_cv.observe_with_bus(0, unix0, 12.42, true, Some(0.50), Some(6.21));
        feed(&mut long_cv, 0, 10_000, 12.42, Some(0.50));
        for step in 1..=400u64 {
            let t = 10_000 + step * 50;
            let v = 12.42 - 0.22 * (step as f64 / 400.0);
            long_cv.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.50), Some(v * 0.50));
        }
        for step in 31..=260u64 {
            let t = step * 1_000;
            long_cv.observe_with_bus(t, unix0 + step, 12.20, true, Some(0.50), Some(6.10));
        }
        assert!(long_cv.snapshot().state.is_on_charger());

        let mut long_cam = PowerTracker::new(None);
        long_cam.observe_with_bus(0, unix0, 12.42, true, Some(0.45), Some(5.59));
        feed(&mut long_cam, 0, 10_000, 12.42, Some(0.45));
        feed(&mut long_cam, 10_000, 20_000, 12.23, Some(0.45));
        for step in 21..=260u64 {
            let t = step * 1_000;
            long_cam.observe_with_bus(t, unix0 + step, 12.18, true, Some(7.0 / 12.18), Some(7.0));
        }
        assert!(long_cam.snapshot().state.is_on_charger());

        // 9. Sustained pure-IR rebound (11.75@0.65A -> 11.80@0.45A, constant OCV) must NOT
        // falsely infer slope-based attachment.
        let mut ir_slope = PowerTracker::new(None);
        ir_slope.observe_with_bus(0, unix0, 11.75, true, Some(0.65), Some(11.75 * 0.65));
        for step in 1..=60u64 {
            let t = step * 1_000;
            ir_slope.observe_with_bus(t, unix0 + step, 11.75, true, Some(0.65), Some(11.75 * 0.65));
        }
        for step in 61..=140u64 {
            let t = step * 1_000;
            ir_slope.observe_with_bus(t, unix0 + step, 11.80, true, Some(0.45), Some(11.80 * 0.45));
        }
        assert_eq!(ir_slope.snapshot().state, PowerState::Unknown);

        // 10. Hardware GPIO switch errors must give hardware-specific guidance, not POST /tether.
        let mut hw = PowerTracker::new(None);
        hw.observe(0, unix0, 11.40, true);
        let _ = hw.set_tether_state(TetherState::Connected, "gpio_switch", 50, unix0);
        let msg_conn = hw.motion_block_reason().unwrap();
        assert!(!msg_conn.contains("POST /tether") && msg_conn.contains("hardware tether switch"));
        let _ = hw.set_tether_state(TetherState::Unknown, "gpio_switch_error", 100, unix0);
        let msg_err = hw.motion_block_reason().unwrap();
        assert!(!msg_err.contains("POST /tether") && msg_err.contains("unreadable"));
    }

    #[test]
    fn combined_condition_probes_preserve_motion_and_float_safety() {
        let unix0 = 1_798_080_000u64;
        let feed = |tr: &mut PowerTracker, t_start: u64, t_end: u64, v: f64, a: Option<f64>| {
            let mut t = t_start;
            while t < t_end {
                t += 50;
                let w = a.map(|cur| v * cur);
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, w);
            }
        };

        // 1. Intermittent current (1 frame omitted every 2 s) during 11.40 -> 11.78 V attachment
        // must confirm Charging rather than resetting debounce and unlocking motion at 32 s.
        let mut inter = PowerTracker::new(None);
        inter.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        let _ = inter.set_tether_state(TetherState::Disconnected, "operator", 50, unix0);
        feed(&mut inter, 50, 10_000, 11.40, Some(0.50));
        for step in 1..=700u64 {
            let t = 10_000 + step * 50;
            let drop_frame = step % 40 == 0;
            let a = (!drop_frame).then_some(0.50);
            let w = a.map(|cur| 11.78 * cur);
            inter.observe_with_bus(t, unix0 + t / 1000, 11.78, true, a, w);
            if t >= 10_500 {
                assert!(
                    inter.motion_block_reason_at(t).is_some(),
                    "motion unlocked at t={t}ms under intermittent current during attach"
                );
            }
        }
        assert_eq!(inter.snapshot().state, PowerState::Charging);
        assert_eq!(inter.snapshot().tether_state, TetherState::Connected);

        // Single missing/overflow frame right after camera load step during attach debounce
        // must keep motion blocked continuously.
        let mut intr_ovf = PowerTracker::new(None);
        intr_ovf.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        let _ = intr_ovf.set_tether_state(TetherState::Disconnected, "operator", 50, unix0);
        feed(&mut intr_ovf, 50, 10_000, 11.40, Some(0.50));
        feed(&mut intr_ovf, 10_000, 11_500, 11.78, Some(0.50));
        feed(&mut intr_ovf, 11_500, 12_000, 11.74, Some(0.66));
        intr_ovf.observe_with_bus(12_050, unix0 + 12, 11.74, true, None, None);
        assert!(intr_ovf.motion_block_reason_at(12_050).is_some());

        // 2a. Automatic detach at 11.40 V followed by rapid replug to 11.80 V re-latches.
        let mut auto_replug = PowerTracker::new(None);
        auto_replug.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        feed(&mut auto_replug, 0, 10_000, 11.40, Some(0.50));
        feed(&mut auto_replug, 10_000, 30_000, 11.80, Some(0.50));
        assert_eq!(auto_replug.snapshot().state, PowerState::Charging);
        feed(&mut auto_replug, 30_000, 36_000, 11.40, Some(0.50));
        assert_eq!(auto_replug.snapshot().state, PowerState::Discharging);
        let _ =
            auto_replug.set_tether_state(TetherState::Disconnected, "operator", 36_000, unix0 + 36);
        feed(&mut auto_replug, 36_000, 37_000, 11.40, Some(0.50));
        feed(&mut auto_replug, 37_000, 38_000, 11.80, Some(0.50));
        assert!(auto_replug.motion_block_reason_at(38_000).is_some());
        feed(&mut auto_replug, 38_000, 45_000, 11.80, Some(0.50));
        assert_eq!(auto_replug.snapshot().state, PowerState::Charging);
        assert_eq!(auto_replug.snapshot().tether_state, TetherState::Connected);

        // 2b. Operator clear at 11.68 V followed by return to prior 11.80 V plateau re-latches.
        let mut ret_op = PowerTracker::new(None);
        ret_op.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        feed(&mut ret_op, 0, 10_000, 11.40, Some(0.50));
        feed(&mut ret_op, 10_000, 95_000, 11.80, Some(0.50));
        feed(&mut ret_op, 95_000, 101_000, 11.68, Some(0.50));
        let _ =
            ret_op.set_tether_state(TetherState::Disconnected, "operator", 101_000, unix0 + 101);
        assert!(ret_op.motion_block_reason_at(101_000).is_none());
        feed(&mut ret_op, 101_000, 102_000, 11.68, Some(0.50));
        feed(&mut ret_op, 102_000, 103_000, 11.80, Some(0.50));
        assert!(ret_op.motion_block_reason_at(103_000).is_some());
        feed(&mut ret_op, 103_000, 111_000, 11.80, Some(0.50));
        assert_eq!(ret_op.snapshot().state, PowerState::Charging);
        assert_eq!(ret_op.snapshot().tether_state, TetherState::Connected);

        // 2c. Quiet unplug at 11.67 V followed by return to prior 11.90 V plateau re-latches.
        let mut ret_quiet = PowerTracker::new(None);
        ret_quiet.observe_with_bus(0, unix0, 11.55, true, Some(0.47), Some(5.43));
        feed(&mut ret_quiet, 0, 10_000, 11.55, Some(0.47));
        feed(&mut ret_quiet, 10_000, 30_000, 11.90, Some(0.45));
        assert_eq!(ret_quiet.snapshot().state, PowerState::Charging);
        feed(&mut ret_quiet, 30_000, 36_000, 11.67, Some(0.49));
        assert_eq!(ret_quiet.snapshot().state, PowerState::Discharging);
        let _ =
            ret_quiet.set_tether_state(TetherState::Disconnected, "operator", 36_000, unix0 + 36);
        feed(&mut ret_quiet, 36_000, 37_500, 11.90, Some(0.45));
        assert!(ret_quiet.motion_block_reason_at(37_500).is_some());
        feed(&mut ret_quiet, 37_500, 46_000, 11.90, Some(0.45));
        assert_eq!(ret_quiet.snapshot().state, PowerState::Charging);
        assert_eq!(ret_quiet.snapshot().tether_state, TetherState::Connected);

        // 3. INA219 overflow/loss coinciding with constant-OCV load step must neither allow
        // operator clear nor trigger raw detach.
        let mut ovf_op = PowerTracker::new(None);
        ovf_op.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(5.13));
        feed(&mut ovf_op, 0, 10_000, 11.40, Some(0.45));
        feed(&mut ovf_op, 10_000, 40_000, 11.80, Some(0.45));
        feed(&mut ovf_op, 40_000, 45_000, 11.71, None);
        assert!(!ovf_op.can_operator_clear_inferred_charging_at(45_000));
        feed(&mut ovf_op, 45_000, 50_000, 11.71, Some(0.81));
        assert!(!ovf_op.can_operator_clear_inferred_charging_at(50_000));

        let mut ovf_raw = PowerTracker::new(None);
        ovf_raw.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(5.13));
        feed(&mut ovf_raw, 0, 10_000, 11.40, Some(0.45));
        feed(&mut ovf_raw, 10_000, 40_000, 11.80, Some(0.45));
        feed(&mut ovf_raw, 40_000, 44_500, 11.53, None);
        feed(&mut ovf_raw, 44_500, 90_000, 11.53, Some(1.53));
        assert_eq!(ovf_raw.snapshot().state, PowerState::Charging);

        // 4. Stale operator confirmation during a 35 s telemetry outage MUST be rejected.
        let mut stale_op = PowerTracker::new(None);
        stale_op.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        feed(&mut stale_op, 0, 10_000, 11.40, Some(0.50));
        feed(&mut stale_op, 10_000, 95_000, 11.80, Some(0.50));
        feed(&mut stale_op, 95_000, 101_000, 11.68, Some(0.50));
        assert!(stale_op.can_operator_clear_inferred_charging_at(101_000));
        assert!(!stale_op.can_operator_clear_inferred_charging_at(136_000));
        assert!(
            stale_op
                .operator_disconnect_block_reason_at(136_000)
                .is_some()
        );

        // 5. Delayed CV-to-float taper starting at 180 s (after medium history matures) must
        // remain Charging/Full once settled at 12.20 V.
        let mut late_cv = PowerTracker::new(None);
        late_cv.observe_with_bus(0, unix0, 12.42, true, Some(0.50), Some(6.21));
        for step in 1..=180u64 {
            let t = step * 1_000;
            late_cv.observe_with_bus(t, unix0 + step, 12.42, true, Some(0.50), Some(6.21));
        }
        for step in 1..=400u64 {
            let t = 180_000 + step * 50;
            let v = 12.42 - 0.22 * (step as f64 / 400.0);
            late_cv.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.50), Some(v * 0.50));
        }
        for step in 201..=300u64 {
            let t = step * 1_000;
            late_cv.observe_with_bus(t, unix0 + step, 12.20, true, Some(0.50), Some(6.10));
        }
        assert!(late_cv.snapshot().state.is_on_charger());

        // 6. Exact 12.35 V with disconnected GPIO switch must not oscillate attach/clear.
        let mut gpio_hi = PowerTracker::new(None);
        gpio_hi.set_tether_state(TetherState::Disconnected, "gpio_switch", 0, unix0);
        gpio_hi.observe_with_bus(0, unix0, 12.11, true, Some(0.50), Some(6.055));
        feed(&mut gpio_hi, 0, 5_000, 12.11, Some(0.50));
        let mut attach_count = 0usize;
        for step in 1..=500u64 {
            let t = 5_000 + step * 50;
            let evs =
                gpio_hi.observe_with_bus(t, unix0 + t / 1000, 12.35, true, Some(0.50), Some(6.175));
            attach_count += evs
                .iter()
                .filter(|e| e.kind == PowerEventKind::ChargerAttached)
                .count();
            if step % 5 == 0 {
                let _ = gpio_hi.set_tether_state(
                    TetherState::Disconnected,
                    "gpio_switch",
                    t,
                    unix0 + t / 1000,
                );
            }
        }
        assert_eq!(
            attach_count, 1,
            "exact 12.35 V must not repeatedly re-attach"
        );
        assert_eq!(gpio_hi.snapshot().state, PowerState::Charging);
    }

    #[test]
    fn guards_onset_current_loss_float_camera_replug_stale_and_baseline_age() {
        let unix0 = 1_799_000_000u64;
        let feed = |tr: &mut PowerTracker, t_start: u64, t_end: u64, v: f64, a: Option<f64>| {
            let mut t = t_start;
            while t < t_end {
                t += 50;
                let w = a.map(|cur| v * cur);
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, w);
            }
        };

        // B1: Missing/overflow current at or before attachment onset, or periodic 0.5 Hz missing
        // frames throughout baseline collection, must keep motion blocked and confirm Charging.
        for mode in ["onset_gap", "prior_continuous", "prior_gap", "onset_brief"] {
            let mut tr = PowerTracker::new(None);
            tr.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
            for step in 1..=140u64 {
                let t = step * 50;
                let drop_cur = mode == "prior_gap" && t % 2_000 == 1_000;
                let a = (!drop_cur).then_some(0.50);
                tr.observe_with_bus(t, unix0 + t / 1000, 11.40, true, a, a.map(|c| 11.40 * c));
            }
            assert!(
                tr.operator_disconnect_block_reason_at(7_000).is_none(),
                "mode={mode}"
            );
            let _ = tr.set_tether_state(TetherState::Disconnected, "operator", 7_000, unix0 + 7);
            for step in 141..=360u64 {
                let t = step * 50;
                let v = if t < 10_000 { 11.40 } else { 11.78 };
                let drop_cur = match mode {
                    "onset_gap" => t >= 10_000,
                    "prior_continuous" => t >= 9_000,
                    "prior_gap" => t % 2_000 == 1_000,
                    "onset_brief" => (10_000..10_600).contains(&t),
                    _ => false,
                };
                let a = (!drop_cur).then_some(0.50);
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
                if t >= 10_300 {
                    assert!(
                        tr.motion_block_reason_at(t).is_some(),
                        "mode={mode} unlocked motion at t={t}ms"
                    );
                }
            }
            assert_eq!(tr.snapshot().state, PowerState::Charging, "mode={mode}");
            assert_eq!(
                tr.snapshot().tether_state,
                TetherState::Connected,
                "mode={mode}"
            );
        }

        // B2: CV-to-float followed by an IR-only camera load step crossing below 12.12 V
        // (12.42@0.45A -> 12.15@0.45A -> 12.10@0.65A, zero OCV change) must stay Charging/Full
        // and reject operator clear across fast, short-float, medium, and heavy-camera variants.
        for (t_float_end, t_end, v_cam, a_cam, label) in [
            (220_000u64, 240_000u64, 12.10, 0.65, "medium_low_float"),
            (20_000, 27_000, 12.10, 0.65, "fast_float"),
            (11_500, 25_000, 12.10, 0.65, "short_1.5s_float"),
            (25_000, 40_000, 11.95, 1.25, "heavy_camera_float"),
        ] {
            let mut tr = PowerTracker::new(None);
            tr.observe_with_bus(0, unix0, 12.42, true, Some(0.45), Some(12.42 * 0.45));
            feed(&mut tr, 0, 10_000, 12.42, Some(0.45));
            feed(&mut tr, 10_000, t_float_end, 12.15, Some(0.45));
            feed(&mut tr, t_float_end, t_end, v_cam, Some(a_cam));
            assert!(
                tr.snapshot().state.is_on_charger(),
                "{label}: IR-only camera step on float must not detach"
            );
            assert!(
                !tr.can_operator_clear_inferred_charging_at(t_end),
                "{label}: IR-only camera step on float must reject operator clear"
            );
            assert!(
                tr.operator_disconnect_block_reason_at(t_end).is_some(),
                "{label}: operator disconnect must be rejected"
            );
        }

        // Control for B2: a real unplug right below the float floor (12.35 -> 12.11 V @ 0.50 A,
        // -0.24 V real OCV drop) must still detach cleanly.
        let mut real_below_float = PowerTracker::new(None);
        real_below_float.observe_with_bus(0, unix0, 12.35, true, Some(0.50), Some(12.35 * 0.50));
        feed(&mut real_below_float, 0, 15_000, 12.35, Some(0.50));
        assert_eq!(real_below_float.snapshot().state, PowerState::Charging);
        feed(&mut real_below_float, 15_000, 22_000, 12.11, Some(0.50));
        assert_eq!(real_below_float.snapshot().state, PowerState::Discharging);

        // B3: Departed charging plateau tracking (after CV-to-float taper, 4 cV sub-float dip,
        // and 9 cV operator-clear unplug) must re-latch and block motion immediately on return.
        for (peak, before, after, taper, label) in [
            (12.42, 12.20, 11.97, true, "replug_after_taper"),
            (11.90, 11.86, 11.63, false, "replug_after_4cv_dip"),
            (11.80, 11.80, 11.71, false, "replug_after_9cv_clear"),
        ] {
            let mut tr = PowerTracker::new(None);
            tr.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
            feed(&mut tr, 0, 10_000, 11.40, Some(0.50));
            feed(&mut tr, 10_000, 180_000, peak, Some(0.50));
            if taper {
                for step in 1..=400u64 {
                    let t = 180_000 + step * 50;
                    let v =
                        ((peak - (peak - before) * (step as f64 / 400.0)) * 100.0).round() / 100.0;
                    tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.50), Some(v * 0.50));
                }
                feed(&mut tr, 200_000, 220_000, before, Some(0.50));
            } else {
                feed(&mut tr, 180_000, 220_000, before, Some(0.50));
            }
            feed(&mut tr, 220_000, 228_000, after, Some(0.50));
            assert!(
                tr.operator_disconnect_block_reason_at(228_000).is_none(),
                "{label}: unplug should allow confirmation"
            );
            let _ =
                tr.set_tether_state(TetherState::Disconnected, "operator", 228_000, unix0 + 228);
            feed(&mut tr, 228_000, 230_000, after, Some(0.50));
            feed(&mut tr, 230_000, 231_000, before, Some(0.50));
            assert!(
                tr.motion_block_reason_at(231_000).is_some(),
                "{label}: return to departed plateau must immediately veto motion"
            );
            feed(&mut tr, 231_000, 240_000, before, Some(0.50));
            assert_eq!(tr.snapshot().state, PowerState::Charging, "{label}");
            assert_eq!(
                tr.snapshot().tether_state,
                TetherState::Connected,
                "{label}"
            );
        }

        // Control for B3: gradual slow unplug below float (11.80 -> 11.71 V) must stay anchored
        // to sustained_peak rather than ratcheting down, so operator clear still works.
        let mut slow_unplug = PowerTracker::new(None);
        slow_unplug.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        feed(&mut slow_unplug, 0, 10_000, 11.40, Some(0.50));
        feed(&mut slow_unplug, 10_000, 40_000, 11.80, Some(0.50));
        for step in 1..=9u64 {
            let v = 11.80 - 0.01 * step as f64;
            let t0 = 40_000 + (step - 1) * 4_000;
            feed(&mut slow_unplug, t0, t0 + 4_000, v, Some(0.50));
        }
        assert!(
            slow_unplug.can_operator_clear_inferred_charging_at(76_000),
            "gradual sub-float unplug must still allow operator clear"
        );

        // B4: Stale telemetry (> 2 s) must reject operator confirmation even after automatic
        // detach, while preserving the hardware GPIO switch path; recovering onto a higher voltage
        // across a 36 s outage must also immediately block motion and confirm Charging.
        let mut stale_auto = PowerTracker::new(None);
        stale_auto.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        feed(&mut stale_auto, 0, 10_000, 11.40, Some(0.50));
        feed(&mut stale_auto, 10_000, 30_000, 11.80, Some(0.50));
        feed(&mut stale_auto, 30_000, 36_000, 11.40, Some(0.50));
        assert_eq!(stale_auto.snapshot().state, PowerState::Discharging);
        assert!(
            stale_auto
                .operator_disconnect_block_reason_at(72_000)
                .is_some(),
            "stale confirmation after automatic detach must be rejected"
        );
        // Hardware GPIO switch disconnected remains allowed during telemetry gap below 12.35 V.
        let mut gpio_stale = PowerTracker::new(None);
        gpio_stale.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        let _ = gpio_stale.set_tether_state(TetherState::Disconnected, "gpio_switch", 50, unix0);
        assert!(gpio_stale.motion_block_reason_at(10_000).is_none());

        // Pre-outage disconnected at 11.40 V, 36 s outage, resume at 11.80 V -> immediate veto
        // and confirmation onto Charging.
        let mut gap_jump = PowerTracker::new(None);
        gap_jump.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        feed(&mut gap_jump, 0, 10_000, 11.40, Some(0.50));
        let _ =
            gap_jump.set_tether_state(TetherState::Disconnected, "operator", 10_000, unix0 + 10);
        assert!(gap_jump.motion_block_reason_at(46_000).is_some());
        gap_jump.observe_with_bus(46_100, unix0 + 46, 11.80, true, Some(0.50), Some(5.90));
        assert!(
            gap_jump.motion_block_reason_at(46_100).is_some(),
            "voltage jump across 36 s outage must veto immediately on first recovered frame"
        );
        feed(&mut gap_jump, 46_100, 50_000, 11.80, Some(0.50));
        assert_eq!(gap_jump.snapshot().state, PowerState::Charging);

        // N1: Sticky attachment suspicion vetoes motion immediately while still enforcing the 4 s
        // minimum baseline age before committing ChargerAttached, and clears cleanly if voltage
        // falls back without reaching a prior charging plateau.
        let mut brief = PowerTracker::new(None);
        brief.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        feed(&mut brief, 0, 2_100, 11.40, Some(0.50));
        feed(&mut brief, 2_100, 5_550, 11.78, Some(0.50));
        assert!(
            brief.motion_block_reason_at(5_550).is_some(),
            "suspected rise must still veto motion while elevated"
        );
        assert!(
            !brief.snapshot().state.is_on_charger(),
            "must not commit Charging when newest baseline point is < 4 s old"
        );
        feed(&mut brief, 5_550, 40_000, 11.40, Some(0.50));
        assert!(brief.operator_disconnect_block_reason_at(40_000).is_none());

        // Control for N1: holding the rise long enough for baseline age >= 4 s + 3 s hold commits.
        let mut valid_short = PowerTracker::new(None);
        valid_short.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        feed(&mut valid_short, 0, 2_100, 11.40, Some(0.50));
        feed(&mut valid_short, 2_100, 10_000, 11.78, Some(0.50));
        assert_eq!(valid_short.snapshot().state, PowerState::Charging);

        // Brief 0.5 s spike dropping to +0.10 V (11.50 V) with no prior plateau clears sticky veto.
        let mut spike = PowerTracker::new(None);
        spike.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        feed(&mut spike, 0, 10_000, 11.40, Some(0.50));
        let _ = spike.set_tether_state(TetherState::Disconnected, "operator", 10_000, unix0 + 10);
        feed(&mut spike, 10_000, 10_500, 11.78, Some(0.50));
        assert!(spike.motion_block_reason_at(10_500).is_some());
        feed(&mut spike, 10_500, 12_000, 11.50, Some(0.50));
        assert!(
            spike.motion_block_reason_at(12_000).is_none(),
            "unexpected block: {:?}",
            spike.motion_block_reason_at(12_000)
        );
    }

    #[test]
    fn guards_combined_overflow_spike_subfloat_load_and_multi_frame_outage_recovery() {
        let unix0 = 1_799_100_000u64;
        let feed = |tr: &mut PowerTracker, t_start: u64, t_end: u64, v: f64, a: Option<f64>| {
            let mut t = t_start;
            while t < t_end {
                t += 50;
                let w = a.map(|cur| v * cur);
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, w);
            }
        };

        // B1a: Single overflow frame after camera load reduces raw rise below +0.25 V
        // (11.40 -> 11.67 -> 11.62 @ 0.70 A -> 1 overflow frame -> 11.62 @ 0.70 A) must keep
        // motion continuously blocked and still confirm Charging.
        let mut cam_ovf = PowerTracker::new(None);
        cam_ovf.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        feed(&mut cam_ovf, 0, 7_000, 11.40, Some(0.50));
        let _ = cam_ovf.set_tether_state(TetherState::Disconnected, "operator", 7_000, unix0 + 7);
        feed(&mut cam_ovf, 7_000, 10_000, 11.40, Some(0.50));
        feed(&mut cam_ovf, 10_000, 11_500, 11.67, Some(0.50));
        assert!(cam_ovf.motion_block_reason_at(11_000).is_some());
        for step in 1..=70u64 {
            let t = 11_500 + step * 50;
            let a = if t == 12_300 { None } else { Some(0.70) };
            cam_ovf.observe_with_bus(t, unix0 + t / 1000, 11.62, true, a, a.map(|c| 11.62 * c));
            assert!(
                cam_ovf.motion_block_reason_at(t).is_some(),
                "single overflow at 12.3 s must not drop attachment veto (t={t}ms)"
            );
        }
        assert_eq!(cam_ovf.snapshot().state, PowerState::Charging);
        assert_eq!(cam_ovf.snapshot().tether_state, TetherState::Connected);

        // B1b: Camera load INCREASE (0.50 -> 0.70 A) two seconds before a +0.38 V attachment jump
        // with overflow at attachment onset must NOT disable raw upward attach detection.
        let mut load_then_ovf = PowerTracker::new(None);
        load_then_ovf.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        feed(&mut load_then_ovf, 0, 7_000, 11.40, Some(0.50));
        let _ =
            load_then_ovf.set_tether_state(TetherState::Disconnected, "operator", 7_000, unix0 + 7);
        feed(&mut load_then_ovf, 7_000, 8_000, 11.40, Some(0.50));
        feed(&mut load_then_ovf, 8_000, 10_000, 11.35, Some(0.70));
        feed(&mut load_then_ovf, 10_000, 15_000, 11.73, None);
        assert!(load_then_ovf.motion_block_reason_at(15_000).is_some());
        assert_eq!(load_then_ovf.snapshot().state, PowerState::Charging);

        // B2a: Short 1.5 s float dwell (12.42 -> 12.15 V) followed by camera step (12.10 @ 0.65 A,
        // zero OCV change) with overflow on the first camera frame must stay Charging and reject
        // operator disconnect.
        let mut short_fl_ovf = PowerTracker::new(None);
        short_fl_ovf.observe_with_bus(0, unix0, 12.42, true, Some(0.45), Some(12.42 * 0.45));
        feed(&mut short_fl_ovf, 0, 10_000, 12.42, Some(0.45));
        feed(&mut short_fl_ovf, 10_000, 11_450, 12.15, Some(0.45));
        short_fl_ovf.observe_with_bus(11_500, unix0 + 11, 12.10, true, None, None);
        feed(&mut short_fl_ovf, 11_500, 18_500, 12.10, Some(0.65));
        assert!(short_fl_ovf.snapshot().state.is_on_charger());
        assert!(
            short_fl_ovf
                .operator_disconnect_block_reason_at(18_500)
                .is_some()
        );

        // B2b: Brief 500 ms upward spike (12.10 -> 12.22 V) immediately before a camera load step
        // (12.05 @ 0.65 A, unchanged OCV) must NEVER become the charging reference or allow clear.
        let mut spike_load = PowerTracker::new(None);
        spike_load.observe_with_bus(0, unix0, 11.60, true, Some(0.45), Some(11.60 * 0.45));
        feed(&mut spike_load, 0, 7_000, 11.60, Some(0.45));
        feed(&mut spike_load, 7_000, 17_000, 12.10, Some(0.45));
        feed(&mut spike_load, 17_000, 17_500, 12.22, Some(0.45));
        feed(&mut spike_load, 17_500, 24_500, 12.05, Some(0.65));
        assert!(spike_load.snapshot().state.is_on_charger());
        assert!(
            !spike_load.can_operator_clear_inferred_charging_at(24_500),
            "500 ms upward spike before camera step must not enable operator clear"
        );

        // B3: Sub-float IR-compensated charging load dip > 0.06 V (11.90 @ 0.45 A -> 11.83 @ 0.73 A,
        // unchanged OCV 12.0125 V) must update departed plateau so replug to 11.83 V re-latches.
        let mut sub_fl = PowerTracker::new(None);
        sub_fl.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(11.40 * 0.45));
        feed(&mut sub_fl, 0, 7_000, 11.40, Some(0.45));
        feed(&mut sub_fl, 7_000, 17_000, 11.90, Some(0.45));
        feed(&mut sub_fl, 17_000, 41_000, 11.83, Some(0.73));
        feed(&mut sub_fl, 41_000, 46_000, 11.60, Some(0.73));
        assert_eq!(sub_fl.snapshot().state, PowerState::Discharging);
        assert!(sub_fl.operator_disconnect_block_reason_at(46_000).is_none());
        let _ = sub_fl.set_tether_state(TetherState::Disconnected, "operator", 46_000, unix0 + 46);
        feed(&mut sub_fl, 46_000, 48_000, 11.60, Some(0.73));
        feed(&mut sub_fl, 48_000, 56_000, 11.83, Some(0.73));
        assert!(sub_fl.motion_block_reason_at(56_000).is_some());
        assert_eq!(sub_fl.snapshot().state, PowerState::Charging);
        assert_eq!(sub_fl.snapshot().tether_state, TetherState::Connected);

        // B4: Multi-frame voltage ramp across a 36 s or 133 s telemetry outage (11.40 -> gap ->
        // first frame 11.60 -> subsequent frames 11.78) must veto motion immediately and confirm.
        for resume_ms in [43_000u64, 140_000u64] {
            let mut gap_ramp = PowerTracker::new(None);
            gap_ramp.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
            feed(&mut gap_ramp, 0, 5_000, 11.40, Some(0.50));
            let _ =
                gap_ramp.set_tether_state(TetherState::Disconnected, "operator", 5_000, unix0 + 5);
            feed(&mut gap_ramp, 5_000, 7_000, 11.40, Some(0.50));
            gap_ramp.observe_with_bus(
                resume_ms,
                unix0 + resume_ms / 1000,
                11.60,
                true,
                Some(0.50),
                Some(5.80),
            );
            feed(
                &mut gap_ramp,
                resume_ms,
                resume_ms + 1_000,
                11.78,
                Some(0.50),
            );
            assert!(
                gap_ramp.motion_block_reason_at(resume_ms + 1_000).is_some(),
                "multi-frame recovery ramp after {}s outage must veto motion",
                (resume_ms - 7_000) / 1000
            );
            feed(
                &mut gap_ramp,
                resume_ms + 1_000,
                resume_ms + 4_500,
                11.78,
                Some(0.50),
            );
            assert_eq!(gap_ramp.snapshot().state, PowerState::Charging);
        }
    }

    #[test]
    fn guards_ocv_lower_bound_float_interruptions_loaded_replug_and_chained_gaps() {
        let unix0 = 1_799_200_000u64;
        let feed = |tr: &mut PowerTracker, t_start: u64, t_end: u64, v: f64, a: Option<f64>| {
            let mut t = t_start;
            while t < t_end {
                t += 50;
                let w = a.map(|cur| v * cur);
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, w);
            }
        };

        // B1: Load decrease (11.35@0.70A -> 11.40@0.50A, base OCV=11.525 V) followed by
        // overflow attachment at 11.78 V (cur_v - base_ocv = +0.255 V >= 0.15 V) must veto
        // motion continuously and confirm Charging, while a pure IR rebound stays off charger.
        let mut dec_ovf = PowerTracker::new(None);
        dec_ovf.observe_with_bus(0, unix0, 11.35, true, Some(0.70), Some(11.35 * 0.70));
        feed(&mut dec_ovf, 0, 7_000, 11.35, Some(0.70));
        let _ = dec_ovf.set_tether_state(TetherState::Disconnected, "operator", 7_000, unix0 + 7);
        feed(&mut dec_ovf, 7_000, 8_000, 11.35, Some(0.70));
        feed(&mut dec_ovf, 8_000, 10_000, 11.40, Some(0.50));
        for step in 1..=100u64 {
            let t = 10_000 + step * 50;
            dec_ovf.observe_with_bus(t, unix0 + t / 1000, 11.78, true, None, None);
            if t >= 10_300 {
                assert!(
                    dec_ovf.motion_block_reason_at(t).is_some(),
                    "load decrease + overflow attach must keep motion vetoed at t={t}ms"
                );
            }
        }
        assert_eq!(dec_ovf.snapshot().state, PowerState::Charging);

        // B2: Float protection across mid-dwell overflow, prior load-transient blanking,
        // exact 20-frame (950 ms) dwell, AND a 500 ms upward spike after CV-to-float taper.
        for (ovf_t, prev_step, dwell_ms, spike_after_taper, label) in [
            (Some(10_750u64), false, 1_500u64, false, "mid_float_loss"),
            (None, true, 5_000, false, "mid_float_step"),
            (None, false, 1_000, false, "float_exact_second"),
            (None, false, 5_000, true, "spike_after_taper"),
        ] {
            let mut tr = PowerTracker::new(None);
            let at = 10_000 + dwell_ms;
            let end = at + 7_000;
            let mut t = 0u64;
            while t < end {
                let (v, a) = if t < 10_000 {
                    if prev_step && t < 8_000 {
                        (12.47, Some(0.25))
                    } else {
                        (12.42, Some(0.45))
                    }
                } else if t < at {
                    if spike_after_taper && t >= at - 500 {
                        (12.28, Some(0.45))
                    } else {
                        (12.15, if ovf_t == Some(t) { None } else { Some(0.45) })
                    }
                } else {
                    (12.10, if ovf_t == Some(t) { None } else { Some(0.65) })
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
                t += 50;
            }
            assert!(
                tr.snapshot().state.is_on_charger(),
                "{label}: must remain on charger"
            );
            assert!(
                tr.operator_disconnect_block_reason_at(end - 50).is_some(),
                "{label}: operator disconnect must be rejected"
            );
        }

        // B3: Camera load before, during, or after replug (11.90@0.45A -> 11.67@0.45A ->
        // 11.85@0.65A, unchanged OCV 12.0125 V) must continuously block motion and confirm.
        for (when, label) in [
            (23_000u64, "before_replug"),
            (27_000, "during_replug"),
            (28_500, "after_replug"),
        ] {
            let mut tr = PowerTracker::new(None);
            tr.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(11.40 * 0.45));
            feed(&mut tr, 0, 7_000, 11.40, Some(0.45));
            feed(&mut tr, 7_000, 17_000, 11.90, Some(0.45));
            feed(&mut tr, 17_000, 22_000, 11.67, Some(0.45));
            assert!(tr.operator_disconnect_block_reason_at(22_000).is_none());
            let _ = tr.set_tether_state(TetherState::Disconnected, "operator", 22_000, unix0 + 22);
            let mut t = 22_050u64;
            while t <= 35_000 {
                let base_v = if t < 27_000 { 11.67 } else { 11.90 };
                let (v, a) = if t >= when {
                    (base_v - 0.05, 0.65)
                } else {
                    (base_v, 0.45)
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
                if t >= 27_500 {
                    assert!(
                        tr.motion_block_reason_at(t).is_some(),
                        "{label}: motion unlocked at t={t}ms"
                    );
                }
                t += 50;
            }
            assert_eq!(tr.snapshot().state, PowerState::Charging, "{label}");
        }

        // B4: Chained telemetry outages with an intermediate elevated plateau (11.40 -> gap1 ->
        // 11.60 for 3 s -> gap2 -> 11.78) must preserve the original 11.40 V recovery baseline.
        for (g1, g2, label) in [
            (31_000u64, 2_500u64, "two_gaps"),
            (133_000, 36_000, "two_long_gaps"),
        ] {
            let mut tr = PowerTracker::new(None);
            tr.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
            feed(&mut tr, 0, 5_000, 11.40, Some(0.50));
            let _ = tr.set_tether_state(TetherState::Disconnected, "operator", 5_000, unix0 + 5);
            feed(&mut tr, 5_000, 7_000, 11.40, Some(0.50));
            let t1 = 7_000 + g1;
            tr.observe_with_bus(t1, unix0 + t1 / 1000, 11.60, true, Some(0.50), Some(5.80));
            feed(&mut tr, t1, t1 + 3_000, 11.60, Some(0.50));
            let t2 = t1 + 3_000 + g2;
            tr.observe_with_bus(t2, unix0 + t2 / 1000, 11.78, true, Some(0.50), Some(5.89));
            feed(&mut tr, t2, t2 + 1_000, 11.78, Some(0.50));
            assert!(
                tr.motion_block_reason_at(t2 + 1_000).is_some(),
                "{label}: chained outage must keep original 11.40 V baseline and veto motion"
            );
            feed(&mut tr, t2 + 1_000, t2 + 4_500, 11.78, Some(0.50));
            assert_eq!(tr.snapshot().state, PowerState::Charging, "{label}");
        }

        // B5: Auto-detach coinciding with a load increase (11.90@0.45A -> 11.45@0.65A) followed
        // by a 36 s outage and recovery at 11.85@0.65A (+0.40 V raw & OCV) must veto immediately.
        let mut loaded_gap = PowerTracker::new(None);
        loaded_gap.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(11.40 * 0.45));
        feed(&mut loaded_gap, 0, 7_000, 11.40, Some(0.45));
        feed(&mut loaded_gap, 7_000, 17_000, 11.90, Some(0.45));
        feed(&mut loaded_gap, 17_000, 23_000, 11.45, Some(0.65));
        assert_eq!(loaded_gap.snapshot().state, PowerState::Discharging);
        let _ =
            loaded_gap.set_tether_state(TetherState::Disconnected, "operator", 23_000, unix0 + 23);
        loaded_gap.observe_with_bus(
            59_000,
            unix0 + 59,
            11.85,
            true,
            Some(0.65),
            Some(11.85 * 0.65),
        );
        feed(&mut loaded_gap, 59_000, 61_000, 11.85, Some(0.65));
        assert!(loaded_gap.motion_block_reason_at(61_000).is_some());
        feed(&mut loaded_gap, 61_000, 64_000, 11.85, Some(0.65));
        assert_eq!(loaded_gap.snapshot().state, PowerState::Charging);
    }

    #[test]
    fn guards_partial_baseline_first_replug_frame_plateau_overflow_aligned_spike_and_gradual_ramp()
    {
        let unix0 = 1_799_300_000u64;
        let feed = |tr: &mut PowerTracker, t_start: u64, t_end: u64, v: f64, a: Option<f64>| {
            let mut t = t_start;
            while t < t_end {
                t += 50;
                let w = a.map(|cur| v * cur);
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, w);
            }
        };

        // B1: Periodic baseline overflow (every 2 s) + 11.40 -> 11.67 V attach + camera load
        // (11.62 @ 0.70 A, unchanged OCV) must keep motion blocked and confirm Charging.
        let mut partial = PowerTracker::new(None);
        for t in (0..7_000u64).step_by(50) {
            let a = (t % 2_000 != 1_000).then_some(0.50);
            partial.observe_with_bus(t, unix0 + t / 1000, 11.40, true, a, a.map(|c| 11.40 * c));
        }
        let _ = partial.set_tether_state(TetherState::Disconnected, "operator", 7_000, unix0 + 7);
        for t in (7_000..15_000u64).step_by(50) {
            let (v, a) = if t < 10_000 {
                (11.40, (t % 2_000 != 1_000).then_some(0.50))
            } else if t < 11_500 {
                (11.67, Some(0.50))
            } else {
                (11.62, Some(0.70))
            };
            partial.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
            if t >= 10_400 {
                assert!(
                    partial.motion_block_reason_at(t).is_some(),
                    "partial baseline + camera load unlocked at t={t}ms"
                );
            }
        }
        assert_eq!(partial.snapshot().state, PowerState::Charging);

        // B2: Operator confirmation on the very first replug frame (11.90 -> 11.75 -> 1st frame
        // 11.90) must be rejected immediately rather than clearing charging and losing history.
        let mut first_fr = PowerTracker::new(None);
        first_fr.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(11.40 * 0.45));
        feed(&mut first_fr, 0, 7_000, 11.40, Some(0.45));
        feed(&mut first_fr, 7_000, 17_000, 11.90, Some(0.45));
        feed(&mut first_fr, 17_000, 24_000, 11.75, Some(0.45));
        assert!(first_fr.can_operator_clear_inferred_charging_at(24_000));
        first_fr.observe_with_bus(
            24_050,
            unix0 + 24,
            11.90,
            true,
            Some(0.45),
            Some(11.90 * 0.45),
        );
        assert!(
            !first_fr.can_operator_clear_inferred_charging_at(24_050),
            "first replug frame must reject operator clear immediately"
        );
        assert!(
            first_fr
                .operator_disconnect_block_reason_at(24_050)
                .is_some()
        );

        // B3: Single overflow on the final charging-history tick (t=16_000 or 16_050) must NOT
        // downgrade the departed ChargePlateau's has_bus_current so loaded replug stays blocked.
        for loss_at in [16_000u64, 16_050u64] {
            let mut tr = PowerTracker::new(None);
            for t in (0..22_000u64).step_by(50) {
                let v = if t < 7_000 {
                    11.40
                } else if t < 17_000 {
                    11.90
                } else {
                    11.67
                };
                let a = (t != loss_at).then_some(0.45);
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
            }
            assert!(tr.operator_disconnect_block_reason_at(21_950).is_none());
            let _ = tr.set_tether_state(TetherState::Disconnected, "operator", 22_000, unix0 + 22);
            feed(&mut tr, 22_000, 27_000, 11.67, Some(0.45));
            feed(&mut tr, 27_000, 28_500, 11.90, Some(0.45));
            for t in (28_550..=35_000u64).step_by(50) {
                tr.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    11.85,
                    true,
                    Some(0.65),
                    Some(11.85 * 0.65),
                );
                assert!(
                    tr.motion_block_reason_at(t).is_some(),
                    "loss_at={loss_at}: camera load after replug unlocked at t={t}ms"
                );
            }
            assert_eq!(tr.snapshot().state, PowerState::Charging);
        }

        // B4: Mild loaded replug (11.90 -> 11.78 clear -> 11.90 replug -> 11.85 @ 0.65 A -> 1
        // overflow frame at 11.85 V) must retain the corroborated veto across the overflow frame.
        let mut mild_ovf = PowerTracker::new(None);
        mild_ovf.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(11.40 * 0.45));
        feed(&mut mild_ovf, 0, 7_000, 11.40, Some(0.45));
        feed(&mut mild_ovf, 7_000, 17_000, 11.90, Some(0.45));
        feed(&mut mild_ovf, 17_000, 24_000, 11.78, Some(0.45));
        assert!(
            mild_ovf
                .operator_disconnect_block_reason_at(24_000)
                .is_none()
        );
        let _ =
            mild_ovf.set_tether_state(TetherState::Disconnected, "operator", 24_000, unix0 + 24);
        feed(&mut mild_ovf, 24_000, 27_000, 11.78, Some(0.45));
        feed(&mut mild_ovf, 27_000, 28_500, 11.90, Some(0.45));
        feed(&mut mild_ovf, 28_500, 29_300, 11.85, Some(0.65));
        assert!(mild_ovf.motion_block_reason_at(29_300).is_some());
        mild_ovf.observe_with_bus(29_350, unix0 + 29, 11.85, true, None, None);
        assert!(
            mild_ovf.motion_block_reason_at(29_350).is_some(),
            "single overflow during mild loaded replug must not release motion veto"
        );

        // B5: Short 400 ms upward spike aligned with the 1 Hz sampler after lowering float
        // (12.42 -> 12.26 -> 12.15 for 600 ms -> 12.26 for 400 ms -> 12.10 @ 0.65 A) stays locked.
        let mut spike_al = PowerTracker::new(None);
        for t in (0..19_050u64).step_by(50) {
            let (v, a) = if t < 6_000 {
                (12.42, 0.45)
            } else if t < 11_050 {
                (12.26, 0.45)
            } else if t < 11_650 {
                (12.15, 0.45)
            } else if t < 12_050 {
                (12.26, 0.45)
            } else {
                (12.10, 0.65)
            };
            spike_al.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
        }
        assert!(spike_al.snapshot().state.is_on_charger());
        assert!(
            spike_al
                .operator_disconnect_block_reason_at(19_000)
                .is_some()
        );

        // B6 + order invariance: 1.5 s overflow burst during 12.15 V float AND load_then_taper
        // (12.42@0.45A -> 12.37@0.65A -> 12.10@0.65A, OCV 12.2625 V >= 12.245 V) both stay locked.
        let mut burst = PowerTracker::new(None);
        for t in (0..18_500u64).step_by(50) {
            let (v, a) = if t < 10_000 {
                (12.42, Some(0.45))
            } else if t < 11_500 {
                (12.15, None)
            } else {
                (12.10, Some(0.65))
            };
            burst.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
        }
        assert!(burst.snapshot().state.is_on_charger());
        assert!(burst.operator_disconnect_block_reason_at(18_450).is_some());

        let mut load_then_tap = PowerTracker::new(None);
        for t in (0..22_000u64).step_by(50) {
            let (v, a) = if t < 10_000 {
                (12.42, 0.45)
            } else if t < 15_000 {
                (12.37, 0.65)
            } else {
                (12.10, 0.65)
            };
            load_then_tap.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
        }
        assert!(load_then_tap.snapshot().state.is_on_charger());
        assert!(
            load_then_tap
                .operator_disconnect_block_reason_at(21_950)
                .is_some()
        );

        // N1: Continuous 5 s genuine unplug ramp (12.42 -> 12.07 V @ 0.45 A) must NOT get
        // trapped by float-plateau tracking and must detach & allow operator confirmation.
        let mut ramp_unplug = PowerTracker::new(None);
        for t in (0..30_000u64).step_by(50) {
            let v = if t < 10_000 {
                12.42
            } else if t >= 15_000 {
                12.07
            } else {
                (1242 - ((t - 10_000) * 35 / 5_000) as i32) as f64 / 100.0
            };
            ramp_unplug.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.45), Some(v * 0.45));
        }
        assert_eq!(ramp_unplug.snapshot().state, PowerState::Discharging);
        assert!(
            ramp_unplug
                .operator_disconnect_block_reason_at(29_950)
                .is_none()
        );
    }

    #[test]
    fn guards_first_frame_attach_same_frame_ocv_overflow_burst_replug_spike_and_ripple() {
        let unix0 = 1_799_400_000u64;
        let feed = |tr: &mut PowerTracker, t_start: u64, t_end: u64, v: f64, a: Option<f64>| {
            let mut t = t_start;
            while t < t_end {
                t += 50;
                let w = a.map(|cur| v * cur);
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, w);
            }
        };

        // B1: First-frame attachment veto (direct attach, mild replug, and auto-detach replug at
        // both 1 frame and 5 frames) must block immediately without waiting for EMA convergence.
        let mut dir1 = PowerTracker::new(None);
        dir1.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        feed(&mut dir1, 0, 7_000, 11.40, Some(0.50));
        let _ = dir1.set_tether_state(TetherState::Disconnected, "operator", 7_000, unix0 + 7);
        feed(&mut dir1, 7_000, 9_950, 11.40, Some(0.50));
        dir1.observe_with_bus(10_000, unix0 + 10, 11.90, true, Some(0.50), Some(5.95));
        assert!(
            dir1.motion_block_reason_at(10_000).is_some(),
            "first elevated frame of direct attach must block immediately"
        );

        let mut auto_rep = PowerTracker::new(None);
        auto_rep.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(11.40 * 0.45));
        feed(&mut auto_rep, 0, 7_000, 11.40, Some(0.45));
        feed(&mut auto_rep, 7_000, 17_000, 11.90, Some(0.45));
        feed(&mut auto_rep, 17_000, 23_950, 11.67, Some(0.45));
        assert_eq!(auto_rep.snapshot().state, PowerState::Discharging);
        for k in 0..5u64 {
            let t = 24_000 + k * 50;
            auto_rep.observe_with_bus(
                t,
                unix0 + t / 1000,
                11.90,
                true,
                Some(0.45),
                Some(11.90 * 0.45),
            );
            assert!(
                auto_rep.operator_disconnect_block_reason_at(t).is_some(),
                "auto-detach replug frame {} must reject /tether and /drive",
                k + 1
            );
        }

        // B2: Same-frame instantaneous OCV on operator clear rejects loaded replug (11.76@1.01A,
        // OCV 12.0125 V) while still permitting pure IR sag while unplugged (11.64@1.01A, 11.8925).
        for (v_last, expect_clear, label) in [
            (11.76, false, "op_loaded_first"),
            (11.64, true, "op_sag_only_first"),
        ] {
            let mut tr = PowerTracker::new(None);
            tr.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(11.40 * 0.45));
            feed(&mut tr, 0, 7_000, 11.40, Some(0.45));
            feed(&mut tr, 7_000, 17_000, 11.90, Some(0.45));
            feed(&mut tr, 17_000, 24_450, 11.78, Some(0.45));
            tr.observe_with_bus(
                24_500,
                unix0 + 24,
                v_last,
                true,
                Some(1.01),
                Some(v_last * 1.01),
            );
            assert_eq!(
                tr.can_operator_clear_inferred_charging_at(24_500),
                expect_clear,
                "{label}"
            );
        }

        // B3: Extended 5 s overflow at 12.15 V after 12.42 V CV must update departed plateau to
        // 12.15 V so replug from 11.95 -> 12.15 V re-latches cleanly.
        let mut fl_burst = PowerTracker::new(None);
        for t in (0..22_000u64).step_by(50) {
            let (v, a) = if t < 10_000 {
                (12.42, Some(0.45))
            } else if t < 15_000 {
                (12.15, None)
            } else {
                (11.95, Some(0.45))
            };
            fl_burst.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
        }
        assert!(
            fl_burst
                .operator_disconnect_block_reason_at(21_950)
                .is_none()
        );
        let _ =
            fl_burst.set_tether_state(TetherState::Disconnected, "operator", 22_000, unix0 + 22);
        feed(&mut fl_burst, 22_000, 25_000, 11.95, Some(0.45));
        feed(&mut fl_burst, 25_000, 32_500, 12.15, Some(0.45));
        assert!(fl_burst.motion_block_reason_at(32_500).is_some());
        assert_eq!(fl_burst.snapshot().state, PowerState::Charging);

        // B4: Single overflow coinciding with camera step during mild replug (11.90 -> 11.81 ->
        // 11.90 -> frame 570 ovf + 11.83@0.73A) keeps veto continuous through resynchronization.
        let mut step_ovf = PowerTracker::new(None);
        step_ovf.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(11.40 * 0.45));
        feed(&mut step_ovf, 0, 7_000, 11.40, Some(0.45));
        feed(&mut step_ovf, 7_000, 17_000, 11.90, Some(0.45));
        feed(&mut step_ovf, 17_000, 24_000, 11.81, Some(0.45));
        let _ =
            step_ovf.set_tether_state(TetherState::Disconnected, "operator", 24_000, unix0 + 24);
        feed(&mut step_ovf, 24_000, 27_000, 11.81, Some(0.45));
        feed(&mut step_ovf, 27_000, 28_450, 11.90, Some(0.45));
        for k in 0..6u64 {
            let t = 28_500 + k * 50;
            let a = (k > 0).then_some(0.73);
            step_ovf.observe_with_bus(t, unix0 + t / 1000, 11.83, true, a, a.map(|c| 11.83 * c));
            assert!(
                step_ovf.motion_block_reason_at(t).is_some(),
                "overflow + camera step released veto on resync frame {k}"
            );
        }

        // B5: Brief 400 ms upward excursion during partial-baseline attach (11.67 -> 11.73 ->
        // 11.67 -> 11.62 @ 0.70 A) must not raise the corroborated OCV floor.
        let mut part_spike = PowerTracker::new(None);
        for t in (0..7_000u64).step_by(50) {
            let a = (t % 2_000 != 0 || t == 0).then_some(0.50);
            part_spike.observe_with_bus(t, unix0 + t / 1000, 11.40, true, a, a.map(|c| 11.40 * c));
        }
        let _ =
            part_spike.set_tether_state(TetherState::Disconnected, "operator", 7_000, unix0 + 7);
        for t in (7_000..15_500u64).step_by(50) {
            let i = t / 50;
            let (v, a) = if i < 200 {
                (11.40, (i != 160).then_some(0.50))
            } else if i < 215 {
                (11.67, Some(0.50))
            } else if i < 223 {
                (11.73, Some(0.50))
            } else if i < 230 {
                (11.67, Some(0.50))
            } else {
                (11.62, Some(0.70))
            };
            part_spike.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
            if i >= 200 {
                assert!(
                    part_spike.motion_block_reason_at(t).is_some(),
                    "400 ms spike defeated partial-baseline retention at frame {i}"
                );
            }
        }
        assert_eq!(part_spike.snapshot().state, PowerState::Charging);

        // B6 + N1 + load-order invariance: ADC ripple (12.12 <-> 12.14 V, including 51 ms PTY
        // wall-clock cadence) and 12.13 V camera-first/taper-first both stay locked, while 10 s,
        // 15 s, and 20 s unplug ramps detach cleanly.
        for dt_ms in [50u64, 51u64] {
            let mut ripple = PowerTracker::new(None);
            let rip_seq = [12.12, 12.12, 12.13, 12.13, 12.14, 12.14, 12.13, 12.13];
            for i in 0..370u64 {
                let t = i * dt_ms;
                let (v, a) = if i < 200 {
                    (12.42, 0.45)
                } else if i < 230 {
                    (rip_seq[((i - 200) % 8) as usize], 0.45)
                } else {
                    (12.08, 0.65)
                };
                ripple.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
            }
            assert!(ripple.snapshot().state.is_on_charger(), "dt_ms={dt_ms}");
            assert!(
                ripple
                    .operator_disconnect_block_reason_at(369 * dt_ms)
                    .is_some(),
                "dt_ms={dt_ms}"
            );
        }

        // B3 load-drop during overflow burst: CV @ 1.00 A -> 5 s overflow float @ 12.15 V ->
        // unplug -> return @ 12.15 V / 0.45 A must still re-latch without stale cached current
        // poisoning the currentless plateau OCV comparison.
        let mut burst_hi_load = PowerTracker::new(None);
        burst_hi_load.observe_with_bus(0, unix0, 12.42, true, Some(1.00), Some(12.42));
        feed(&mut burst_hi_load, 0, 10_000, 12.42, Some(1.00));
        feed(&mut burst_hi_load, 10_000, 15_000, 12.15, None);
        feed(&mut burst_hi_load, 15_000, 22_000, 11.95, Some(0.45));
        assert!(
            burst_hi_load
                .operator_disconnect_block_reason_at(22_000)
                .is_none()
        );
        let _ = burst_hi_load.set_tether_state(
            TetherState::Disconnected,
            "operator",
            22_000,
            unix0 + 22,
        );
        feed(&mut burst_hi_load, 22_000, 25_000, 11.95, Some(0.45));
        feed(&mut burst_hi_load, 25_000, 32_500, 12.15, Some(0.45));
        assert!(burst_hi_load.motion_block_reason_at(32_500).is_some());
        assert_eq!(burst_hi_load.snapshot().state, PowerState::Charging);

        let mut cam_first_low = PowerTracker::new(None);
        for i in 0..440u64 {
            let t = i * 50;
            let (v, a) = if i < 200 {
                (12.42, 0.45)
            } else if i < 300 {
                (12.37, 0.65)
            } else {
                (12.08, 0.65)
            };
            cam_first_low.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
        }
        assert!(cam_first_low.snapshot().state.is_on_charger());
        assert!(
            cam_first_low
                .operator_disconnect_block_reason_at(21_950)
                .is_some()
        );

        for ramp_frames in [200u64, 300u64, 400u64] {
            for dt_ms in [50u64, 51u64] {
                let mut slow_ramp = PowerTracker::new(None);
                let total = 500 + ramp_frames;
                for i in 0..total {
                    let t = i * dt_ms;
                    let v = if i < 200 {
                        12.42
                    } else if i >= 200 + ramp_frames {
                        12.07
                    } else {
                        (1242 - ((i - 200) * 35 / ramp_frames) as i32) as f64 / 100.0
                    };
                    slow_ramp.observe_with_bus(
                        t,
                        unix0 + t / 1000,
                        v,
                        true,
                        Some(0.45),
                        Some(v * 0.45),
                    );
                }
                assert_eq!(
                    slow_ramp.snapshot().state,
                    PowerState::Discharging,
                    "ramp_frames={ramp_frames} dt_ms={dt_ms} must detach rather than trap charging"
                );
                assert!(
                    slow_ramp
                        .operator_disconnect_block_reason_at((total - 1) * dt_ms)
                        .is_none(),
                    "ramp_frames={ramp_frames} dt_ms={dt_ms}"
                );
            }
        }
    }

    #[test]
    fn guards_post_detach_ocv_pruning_frame_continuity_loaded_float_and_short_float_steps() {
        let unix0 = 1_799_500_000u64;

        // B1: Operator clear or automatic detach after an IR-only load step must retain OCV-matched
        // post-drop history so immediate replug (loaded or unloaded) stays blocked on every frame.
        for (rv, ra, label) in [(11.76, 1.01, "loaded"), (11.90, 0.45, "unloaded")] {
            let mut tr = PowerTracker::new(None);
            for i in 0..510u64 {
                let t = i * 50;
                let (v, a) = if i < 140 {
                    (11.40, 0.45)
                } else if i < 340 {
                    (11.90, 0.45)
                } else if i < 490 {
                    (11.78, 0.45)
                } else {
                    (11.64, 1.01)
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
            }
            assert!(
                tr.operator_disconnect_block_reason_at(509 * 50).is_none(),
                "{label}: operator clear should succeed"
            );
            let _ =
                tr.set_tether_state(TetherState::Disconnected, "operator", 509 * 50, unix0 + 25);
            for i in 510..660u64 {
                let t = i * 50;
                tr.observe_with_bus(t, unix0 + t / 1000, rv, true, Some(ra), Some(rv * ra));
                assert!(
                    tr.motion_block_reason_at(t).is_some(),
                    "{label}: motion veto dropped at frame {i}"
                );
            }
            assert_eq!(tr.snapshot().state, PowerState::Charging, "{label}");
        }

        // B1 (auto_late_load): automatic detach with a late camera load step + operator confirm
        // + rapid loaded replug.
        let mut auto_late = PowerTracker::new(None);
        for i in 0..420u64 {
            let t = i * 50;
            let (v, a) = if i < 140 {
                (11.40, 0.45)
            } else if i < 340 {
                (11.90, 0.45)
            } else if i < 390 {
                (11.67, 0.45)
            } else {
                (11.62, 0.65)
            };
            auto_late.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
        }
        assert!(
            auto_late
                .operator_disconnect_block_reason_at(419 * 50)
                .is_none()
        );
        let _ =
            auto_late.set_tether_state(TetherState::Disconnected, "operator", 419 * 50, unix0 + 21);
        for i in 420..570u64 {
            let t = i * 50;
            auto_late.observe_with_bus(t, unix0 + t / 1000, 11.85, true, Some(0.65), Some(7.7025));
            assert!(
                auto_late.motion_block_reason_at(t).is_some(),
                "auto_late_load: veto dropped at frame {i}"
            );
        }
        assert_eq!(auto_late.snapshot().state, PowerState::Charging);

        // B2: Instantaneous frame-1 attachment seeds persistent suspicion across frame-2 overflow
        // (`loaded_return_second_overflow`) and early camera step (`early_camera_partial`).
        let mut ret_ovf = PowerTracker::new(None);
        for i in 0..480u64 {
            let t = i * 50;
            let v = if i < 140 {
                11.40
            } else if i < 340 {
                11.90
            } else {
                11.78
            };
            ret_ovf.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.45), Some(v * 0.45));
        }
        let _ =
            ret_ovf.set_tether_state(TetherState::Disconnected, "operator", 479 * 50, unix0 + 24);
        for i in 480..540u64 {
            let t = i * 50;
            ret_ovf.observe_with_bus(t, unix0 + t / 1000, 11.78, true, Some(0.45), Some(5.301));
        }
        for i in 540..545u64 {
            let t = i * 50;
            let a = (i != 541).then_some(0.65);
            ret_ovf.observe_with_bus(t, unix0 + t / 1000, 11.85, true, a, a.map(|c| 11.85 * c));
            assert!(
                ret_ovf.motion_block_reason_at(t).is_some(),
                "loaded_return_second_overflow dropped veto at frame {i}"
            );
        }

        let mut early_cam = PowerTracker::new(None);
        for i in 0..140u64 {
            let t = i * 50;
            let a = (!matches!(i, 40 | 80 | 120)).then_some(0.50);
            early_cam.observe_with_bus(t, unix0 + t / 1000, 11.40, true, a, a.map(|c| 11.40 * c));
        }
        let _ =
            early_cam.set_tether_state(TetherState::Disconnected, "operator", 139 * 50, unix0 + 7);
        for i in 140..310u64 {
            let t = i * 50;
            let (v, a) = if i < 200 {
                (11.40, (i != 160).then_some(0.50))
            } else if i < 205 {
                (11.67, Some(0.50))
            } else {
                (11.62, Some(0.70))
            };
            early_cam.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
            if i >= 200 {
                assert!(
                    early_cam.motion_block_reason_at(t).is_some(),
                    "early_camera_partial dropped veto at frame {i}"
                );
            }
        }
        assert_eq!(early_cam.snapshot().state, PowerState::Charging);

        // B3 (`ovf_under`): single overflow while loaded replug terminal voltage (11.80 @ 0.85 A)
        // is below unloaded baseline (11.81 V) preserves the established veto.
        let mut ovf_under = PowerTracker::new(None);
        for i in 0..480u64 {
            let t = i * 50;
            let v = if i < 140 {
                11.40
            } else if i < 340 {
                11.90
            } else {
                11.81
            };
            ovf_under.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.45), Some(v * 0.45));
        }
        let _ =
            ovf_under.set_tether_state(TetherState::Disconnected, "operator", 479 * 50, unix0 + 24);
        for i in 480..590u64 {
            let t = i * 50;
            let (v, a) = if i < 540 {
                (11.81, Some(0.45))
            } else if i < 570 {
                (11.90, Some(0.45))
            } else {
                (11.80, (i != 586).then_some(0.85))
            };
            ovf_under.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
            if i >= 540 {
                assert!(
                    ovf_under.motion_block_reason_at(t).is_some(),
                    "ovf_under dropped veto at frame {i}"
                );
            }
        }

        // B4 (`loaded_float_burst`): 5 s overflow float at 12.15 V -> unplug 11.95 @ 0.45 A ->
        // loaded replug 12.10 @ 0.65 A (+0.20 V OCV) blocks immediately and re-latches Charging.
        let mut lfb = PowerTracker::new(None);
        for i in 0..440u64 {
            let t = i * 50;
            let (v, a) = if i < 200 {
                (12.42, Some(0.45))
            } else if i < 300 {
                (12.15, None)
            } else {
                (11.95, Some(0.45))
            };
            lfb.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
        }
        assert!(lfb.operator_disconnect_block_reason_at(439 * 50).is_none());
        let _ = lfb.set_tether_state(TetherState::Disconnected, "operator", 439 * 50, unix0 + 22);
        for i in 440..650u64 {
            let t = i * 50;
            let (v, a) = if i < 500 {
                (11.95, 0.45)
            } else {
                (12.10, 0.65)
            };
            lfb.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
            if i >= 500 {
                assert!(
                    lfb.motion_block_reason_at(t).is_some(),
                    "loaded_float_burst dropped veto at frame {i}"
                );
            }
        }
        assert_eq!(lfb.snapshot().state, PowerState::Charging);

        // B5: Short 600 ms float at 12.12 V (`float_floor_short`), ripple touching 12.11 V
        // (`float_exact_ripple`), and wider 12.12/12.14 ripple at 0.43 A (`float_low_ripple`)
        // followed by a 200 mA pure-IR camera load step must all remain locked on charger.
        let mut short_fl = PowerTracker::new(None);
        for i in 0..352u64 {
            let t = i * 50;
            let (v, a) = if i < 200 {
                (12.42, 0.45)
            } else if i < 212 {
                (12.12, 0.45)
            } else {
                (12.07, 0.65)
            };
            short_fl.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
        }
        assert!(short_fl.snapshot().state.is_on_charger());
        assert!(
            short_fl
                .operator_disconnect_block_reason_at(351 * 50)
                .is_some()
        );

        let mut exact_rip = PowerTracker::new(None);
        let exact_seq = [12.11, 12.12, 12.13, 12.12];
        for i in 0..440u64 {
            let t = i * 50;
            let (v, a) = if i < 200 {
                (12.42, 0.45)
            } else if i < 300 {
                (exact_seq[(((i - 200) / 2) % 4) as usize], 0.45)
            } else {
                (12.07, 0.65)
            };
            exact_rip.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
        }
        assert!(exact_rip.snapshot().state.is_on_charger());
        assert!(
            exact_rip
                .operator_disconnect_block_reason_at(439 * 50)
                .is_some()
        );

        let mut low_rip = PowerTracker::new(None);
        let low_seq = [12.12, 12.14];
        for i in 0..370u64 {
            let t = i * 50;
            let (v, a) = if i < 200 {
                (12.42, 0.43)
            } else if i < 230 {
                (low_seq[(((i - 200) / 6) % 2) as usize], 0.43)
            } else {
                (12.08, 0.63)
            };
            low_rip.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
        }
        assert!(low_rip.snapshot().state.is_on_charger());
        assert!(
            low_rip
                .operator_disconnect_block_reason_at(369 * 50)
                .is_some()
        );
    }

    #[test]
    fn guards_motor_sag_post_drive_attach_tail_dip_overshoot_overflow_transition_and_float_floor() {
        let unix0 = 1_799_600_000u64;

        // N1 (`motor_sag` & `motor_mild`): Active wheel-drive sag after operator clear preserves
        // compensated OCV (11.81 @ 0.45 -> 11.66 @ 1.05 or 11.71 @ 0.85 while !motors_idle) and
        // must NEVER trigger phantom OCV attach or halt driving.
        for (mv, ma, label) in [(11.66, 1.05, "motor_sag"), (11.71, 0.85, "motor_mild")] {
            let mut tr = PowerTracker::new(None);
            for i in 0..480u64 {
                let t = i * 50;
                let v = if i < 140 {
                    11.40
                } else if i < 340 {
                    11.90
                } else {
                    11.81
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.45), Some(v * 0.45));
            }
            assert!(
                tr.operator_disconnect_block_reason_at(479 * 50).is_none(),
                "{label}"
            );
            let _ =
                tr.set_tether_state(TetherState::Disconnected, "operator", 479 * 50, unix0 + 24);
            for i in 480..540u64 {
                let t = i * 50;
                tr.observe_with_bus(t, unix0 + t / 1000, 11.81, true, Some(0.45), Some(5.3145));
            }
            for i in 540..560u64 {
                let t = i * 50;
                tr.observe_with_bus(t, unix0 + t / 1000, mv, false, Some(ma), Some(mv * ma));
                assert!(
                    tr.motion_block_reason_at(t).is_none(),
                    "{label}: false charger veto halted drive at frame {i}"
                );
            }
        }

        // B6 (`park_long` & `settle_recent`): Post-drive attachment after 35 s motion + 1 s park
        // and loaded replug + frame-2 overflow during 3 s motor settling must both block on every frame.
        let mut park = PowerTracker::new(None);
        for i in 0..140u64 {
            let t = i * 50;
            park.observe_with_bus(t, unix0 + t / 1000, 11.40, true, Some(0.45), Some(5.13));
        }
        let _ = park.set_tether_state(TetherState::Disconnected, "operator", 139 * 50, unix0 + 7);
        for i in 140..935u64 {
            let t = i * 50;
            let (v, a, idle) = if i < 200 {
                (11.40, 0.45, true)
            } else if i < 900 {
                (11.35, 0.65, false)
            } else if i < 920 {
                (11.40, 0.45, true)
            } else {
                (11.90, 0.45, true)
            };
            park.observe_with_bus(t, unix0 + t / 1000, v, idle, Some(a), Some(v * a));
            if i >= 920 {
                assert!(
                    park.motion_block_reason_at(t).is_some(),
                    "park_long missed post-drive attach at frame {i}"
                );
            }
        }

        let mut settle = PowerTracker::new(None);
        for i in 0..480u64 {
            let t = i * 50;
            let v = if i < 140 {
                11.40
            } else if i < 340 {
                11.90
            } else {
                11.78
            };
            settle.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.45), Some(v * 0.45));
        }
        let _ =
            settle.set_tether_state(TetherState::Disconnected, "operator", 479 * 50, unix0 + 24);
        for i in 480..545u64 {
            let t = i * 50;
            let (v, a, idle) = if i < 510 {
                (11.78, Some(0.45), true)
            } else if i < 515 {
                (11.73, Some(0.65), false)
            } else if i < 540 {
                (11.78, Some(0.45), true)
            } else {
                (11.85, (i != 541).then_some(0.65), true)
            };
            settle.observe_with_bus(t, unix0 + t / 1000, v, idle, a, a.map(|c| v * c));
            if i >= 540 {
                assert!(
                    settle.motion_block_reason_at(t).is_some(),
                    "settle_recent dropped veto at frame {i}"
                );
            }
        }

        // B1 (`tail_dip`): Extra 50 mV decline before operator confirm still preserves >= 3 post-drop
        // baseline samples so immediate replug blocks on frame 1 and commits Charging.
        let mut tail_dip = PowerTracker::new(None);
        for i in 0..510u64 {
            let t = i * 50;
            let v = if i < 140 {
                11.40
            } else if i < 340 {
                11.90
            } else if i < 490 {
                11.78
            } else {
                11.73
            };
            tail_dip.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.45), Some(v * 0.45));
        }
        assert!(
            tail_dip
                .operator_disconnect_block_reason_at(509 * 50)
                .is_none()
        );
        let _ =
            tail_dip.set_tether_state(TetherState::Disconnected, "operator", 509 * 50, unix0 + 25);
        for i in 510..660u64 {
            let t = i * 50;
            tail_dip.observe_with_bus(t, unix0 + t / 1000, 11.90, true, Some(0.45), Some(5.355));
            assert!(
                tail_dip.motion_block_reason_at(t).is_some(),
                "tail_dip dropped veto at frame {i}"
            );
        }
        assert_eq!(tail_dip.snapshot().state, PowerState::Charging);

        // B2 (`front_peak` & `front_long`): 1-frame or 5-frame initial attach overshoot to 11.73 V
        // before settling to 11.67 V and loading to 11.62 V @ 0.70 A must not poison OCV floor.
        for overshoot_frames in [1u64, 5u64] {
            let mut tr = PowerTracker::new(None);
            for i in 0..140u64 {
                let t = i * 50;
                let a = (!matches!(i, 40 | 80 | 120)).then_some(0.50);
                tr.observe_with_bus(t, unix0 + t / 1000, 11.40, true, a, a.map(|c| 11.40 * c));
            }
            let _ = tr.set_tether_state(TetherState::Disconnected, "operator", 139 * 50, unix0 + 7);
            for i in 140..320u64 {
                let t = i * 50;
                let (v, a) = if i < 200 {
                    (11.40, (i != 160).then_some(0.50))
                } else if i < 200 + overshoot_frames {
                    (11.73, Some(0.50))
                } else if i < 230 {
                    (11.67, Some(0.50))
                } else {
                    (11.62, Some(0.70))
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
                if i >= 200 {
                    assert!(
                        tr.motion_block_reason_at(t).is_some(),
                        "overshoot={overshoot_frames} dropped veto at frame {i}"
                    );
                }
            }
            assert_eq!(tr.snapshot().state, PowerState::Charging);
        }

        // B3 (`loaded_two` & `loaded_heavy`): 1–2 overflow frames coinciding with a 100–200 mV
        // load sag during corroborated replug keep the motion veto intact.
        for (lv, la, ovf_end, label) in [
            (11.80, 0.85, 572u64, "loaded_two"),
            (11.70, 1.25, 571u64, "loaded_heavy"),
        ] {
            let mut tr = PowerTracker::new(None);
            for i in 0..480u64 {
                let t = i * 50;
                let v = if i < 140 {
                    11.40
                } else if i < 340 {
                    11.90
                } else {
                    11.81
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.45), Some(v * 0.45));
            }
            let _ =
                tr.set_tether_state(TetherState::Disconnected, "operator", 479 * 50, unix0 + 24);
            for i in 480..580u64 {
                let t = i * 50;
                let (v, a) = if i < 540 {
                    (11.81, Some(0.45))
                } else if i < 570 {
                    (11.90, Some(0.45))
                } else {
                    (lv, (i >= ovf_end).then_some(la))
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
                if i >= 540 {
                    assert!(
                        tr.motion_block_reason_at(t).is_some(),
                        "{label}: dropped veto at frame {i}"
                    );
                }
            }
        }

        // B4 (`departed_early` / `departed_older`): Currentless 12.15 V float -> unplug WITH
        // camera already on (11.90 @ 0.65 A) -> replug (12.10 @ 0.65 A, +0.20 V OCV) re-latches.
        let mut dep = PowerTracker::new(None);
        for i in 0..440u64 {
            let t = i * 50;
            let (v, a) = if i < 200 {
                (12.42, Some(0.45))
            } else if i < 300 {
                (12.15, None)
            } else {
                (11.90, Some(0.65))
            };
            dep.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
        }
        assert!(dep.operator_disconnect_block_reason_at(439 * 50).is_none());
        let _ = dep.set_tether_state(TetherState::Disconnected, "operator", 439 * 50, unix0 + 22);
        for i in 440..650u64 {
            let t = i * 50;
            let (v, a) = if i < 500 {
                (11.90, 0.65)
            } else {
                (12.10, 0.65)
            };
            dep.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
            if i >= 500 {
                assert!(
                    dep.motion_block_reason_at(t).is_some(),
                    "departed_early dropped veto at frame {i}"
                );
            }
        }
        assert_eq!(dep.snapshot().state, PowerState::Charging);

        // B5 + N2: `short_prev`, `short_at`, `short_load_ramp`, and `floor_camera_first` all stay
        // locked at 12.07 @ 0.65 A (OCV 12.2325 V == 12.12 @ 0.45 A), while `independent_unplug`
        // (12.42 -> 12.11 @ 0.45 A -> 12.06 @ 0.65 A, OCV 12.2225 V) cleanly detaches.
        for (loss, label) in [(Some(211u64), "short_prev"), (Some(212u64), "short_at")] {
            let mut tr = PowerTracker::new(None);
            for i in 0..352u64 {
                let t = i * 50;
                let (v, a) = if i < 200 {
                    (12.42, Some(0.45))
                } else if i < 212 {
                    (12.12, (loss != Some(i)).then_some(0.45))
                } else {
                    (12.07, (loss != Some(i)).then_some(0.65))
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
            }
            assert!(tr.snapshot().state.is_on_charger(), "{label}");
            assert!(
                tr.operator_disconnect_block_reason_at(351 * 50).is_some(),
                "{label}"
            );
        }

        let mut ramp_load = PowerTracker::new(None);
        for i in 0..352u64 {
            let t = i * 50;
            let (v, a) = if i < 200 {
                (12.42, 0.45)
            } else if i < 212 {
                (12.12, 0.45)
            } else if i == 212 {
                (12.10, 0.53)
            } else if i == 213 {
                (12.08, 0.61)
            } else {
                (12.07, 0.65)
            };
            ramp_load.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
        }
        assert!(ramp_load.snapshot().state.is_on_charger());
        assert!(
            ramp_load
                .operator_disconnect_block_reason_at(351 * 50)
                .is_some()
        );

        let mut fl_cam_first = PowerTracker::new(None);
        for i in 0..440u64 {
            let t = i * 50;
            let (v, a) = if i < 200 {
                (12.42, 0.45)
            } else if i < 300 {
                (12.37, 0.65)
            } else {
                (12.07, 0.65)
            };
            fl_cam_first.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
        }
        assert!(fl_cam_first.snapshot().state.is_on_charger());
        assert!(
            fl_cam_first
                .operator_disconnect_block_reason_at(439 * 50)
                .is_some()
        );

        let mut ind_unplug = PowerTracker::new(None);
        for i in 0..400u64 {
            let t = i * 50;
            let (v, a) = if i < 200 {
                (12.42, 0.45)
            } else if i < 240 {
                (12.11, 0.45)
            } else {
                (12.06, 0.65)
            };
            ind_unplug.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
        }
        assert_eq!(ind_unplug.snapshot().state, PowerState::Discharging);
        assert!(
            ind_unplug
                .operator_disconnect_block_reason_at(399 * 50)
                .is_none()
        );

        // Live hardware regression: high-SoC charger plug-in (11.84 -> 12.08 V, +0.24 V) and
        // slower slope attach (+0.15 V over 45 s) under routine Pi 5 idle jitter (5.12 <-> 6.66 W,
        // ~0.9 W swings every ~2 s) must both latch Charging promptly instead of getting blanked
        // indefinitely by `LOAD_STEP_W`.
        let mut live_hi_soc = PowerTracker::new(None);
        for i in 0..140u64 {
            let t = i * 50;
            let a = if (i / 20) % 2 == 0 { 0.43 } else { 0.51 };
            live_hi_soc.observe_with_bus(
                t,
                unix0 + t / 1000,
                11.84,
                true,
                Some(a),
                Some(11.84 * a),
            );
        }
        let _ = live_hi_soc.set_tether_state(
            TetherState::Disconnected,
            "operator",
            139 * 50,
            unix0 + 7,
        );
        for i in 140..340u64 {
            let t = i * 50;
            let v = if i < 200 { 11.84 } else { 12.08 };
            let a = if (i / 15) % 2 == 0 { 0.43 } else { 0.51 };
            live_hi_soc.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
            if i >= 200 {
                assert!(
                    live_hi_soc.motion_block_reason_at(t).is_some(),
                    "high-SoC +0.24 V plug-in must block motion immediately at frame {i}"
                );
            }
        }
        assert_eq!(live_hi_soc.snapshot().state, PowerState::Charging);
        assert_eq!(live_hi_soc.snapshot().tether_state, TetherState::Connected);

        // OCV-corroborated slope attach (+0.15 V ramp over 60 s) under larger 1.5 W CPU bursts
        // must still latch `Charging` via `AttachSlope` rather than resetting hold on every burst.
        let mut slope_jitter = PowerTracker::new(None);
        for i in 0..200u64 {
            let t = i * 50;
            slope_jitter.observe_with_bus(t, unix0 + t / 1000, 11.85, true, Some(0.45), Some(5.33));
        }
        let _ = slope_jitter.set_tether_state(
            TetherState::Disconnected,
            "operator",
            199 * 50,
            unix0 + 10,
        );
        for i in 200..1_700u64 {
            let t = i * 50;
            let prog = ((i - 200) as f64 / 1_200.0).min(1.0);
            let burst = (i % 100) < 10; // periodic +1.5 W / 0.13 A Pi CPU burst every 5 s
            let a = if burst { 0.58 } else { 0.45 };
            let ocv = 11.9625 + 0.15 * prog;
            let v = ocv - a * PACK_R_INT_OHM;
            slope_jitter.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
        }
        assert_eq!(slope_jitter.snapshot().state, PowerState::Charging);
        assert_eq!(slope_jitter.snapshot().tether_state, TetherState::Connected);

        // Live hardware regression: unplug from 12.13 V charging to 11.90..11.93 V with real Pi 5
        // idle raw ripple (0.030 V raw span, 0.445..0.534 A current jitter, 0.016 V OCV span)
        // must both permit `POST /tether disconnected` after 3 s AND auto-detach via OCV-backed
        // `DetachSlope` within 20 s even under periodic 1.5 W CPU bursts.
        let mut live_unplug_op = PowerTracker::new(None);
        for i in 0..140u64 {
            let t = i * 50;
            live_unplug_op.observe_with_bus(
                t,
                unix0 + t / 1000,
                11.93,
                true,
                Some(0.46),
                Some(5.49),
            );
        }
        for i in 140..1_340u64 {
            let t = i * 50;
            live_unplug_op.observe_with_bus(
                t,
                unix0 + t / 1000,
                12.13,
                true,
                Some(0.46),
                Some(5.58),
            );
        }
        assert_eq!(live_unplug_op.snapshot().state, PowerState::Charging);
        for i in 1_340..1_540u64 {
            let t = i * 50;
            // Real measured Pi 5 idle ripple: 11.90 V @ 0.53 A (OCV 12.0325) <-> 11.93 V @ 0.45 A (OCV 12.0425)
            let dip = (i / 10) % 2 == 0;
            let (v, a) = if dip { (11.90, 0.53) } else { (11.93, 0.45) };
            live_unplug_op.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
        }
        assert!(
            live_unplug_op
                .operator_disconnect_block_reason_at(1_539 * 50)
                .is_none(),
            "live unplugged ripple (11.90..11.93 V, constant OCV) must allow operator clear: {:?}",
            live_unplug_op.operator_disconnect_block_reason_at(1_539 * 50)
        );
        // Continuing with periodic 1.5 W CPU bursts must also auto-detach via OCV `DetachSlope`.
        for i in 1_540..1_840u64 {
            let t = i * 50;
            let burst = (i % 100) < 10;
            let a = if burst { 0.58 } else { 0.45 };
            let v = 12.04 - a * PACK_R_INT_OHM;
            live_unplug_op.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
        }
        assert_eq!(live_unplug_op.snapshot().state, PowerState::Discharging);
    }

    const STANDBY_TEST_UNIX0: u64 = 1_798_165_876;

    fn feed_const_bus(
        tr: &mut PowerTracker,
        t_start: u64,
        t_end: u64,
        step_ms: u64,
        v: f64,
        a: Option<f64>,
    ) {
        let mut t = t_start;
        while t < t_end {
            t += step_ms;
            tr.observe_with_bus(
                t,
                STANDBY_TEST_UNIX0 + t / 1000,
                v,
                true,
                a,
                a.map(|c| v * c),
            );
        }
    }

    fn build_settled_standby_float() -> PowerTracker {
        let mut tr = PowerTracker::new(None);
        tr.observe_with_bus(
            0,
            STANDBY_TEST_UNIX0,
            12.23,
            true,
            Some(0.46),
            Some(12.23 * 0.46),
        );
        feed_const_bus(&mut tr, 0, 360_000, 1_000, 12.23, Some(0.46));
        tr.set_low_power_standby(true, 360_050);
        feed_const_bus(&mut tr, 360_000, 620_000, 1_000, 12.26, Some(0.35));
        feed_const_bus(&mut tr, 620_000, 680_000, 50, 12.26, Some(0.35));
        assert_eq!(tr.snapshot().state, PowerState::Charging);
        assert_eq!(tr.snapshot().tether_state, TetherState::Connected);
        tr
    }

    fn assert_frame_plugged_locked(tr: &PowerTracker, evs: &[PowerEvent], t: u64, label: &str) {
        assert!(
            !evs.iter()
                .any(|e| e.kind == PowerEventKind::ChargerDetached),
            "{label}: unexpected ChargerDetached at t={t}ms"
        );
        assert!(
            tr.snapshot().state.is_on_charger(),
            "{label}: left charger state at t={t}ms"
        );
        assert_eq!(
            tr.snapshot().tether_state,
            TetherState::Connected,
            "{label}: tether unlocked at t={t}ms"
        );
        assert!(
            tr.motion_block_reason_at(t).is_some(),
            "{label}: motion allowed while on AC at t={t}ms"
        );
        assert!(
            tr.operator_disconnect_block_reason_at(t).is_some(),
            "{label}: operator Confirm Unplugged allowed at t={t}ms"
        );
    }

    #[test]
    fn standby_low_current_float_unplug_allows_confirm_replug_and_auto_detach() {
        let unix0 = STANDBY_TEST_UNIX0;

        // 1. Positive case (operator confirmation while still Charging + immediate replug re-latch):
        //    Reproduces real hardware trace: active 12.23 V @ 0.46 A -> low-power standby
        //    12.26 V @ 0.35 A latching float Charging -> wake + unplug under 0.59 A FPV load at
        //    12.07 V (OCV 12.2175 V, -0.13 V OCV drop across wake).
        let mut op_tr = build_settled_standby_float();
        op_tr.set_low_power_standby(false, 680_050);
        feed_const_bus(&mut op_tr, 680_000, 684_000, 50, 12.07, Some(0.59));
        assert_eq!(op_tr.snapshot().state, PowerState::Charging);
        assert!(
            op_tr.operator_disconnect_block_reason_at(684_000).is_none(),
            "standby wake unplug must allow Confirm Unplugged: {:?}",
            op_tr.operator_disconnect_block_reason_at(684_000)
        );
        let ev =
            op_tr.set_tether_state(TetherState::Disconnected, "operator", 684_000, unix0 + 684);
        assert!(ev.is_some());
        assert_eq!(op_tr.snapshot().tether_state, TetherState::Disconnected);
        assert_eq!(op_tr.snapshot().state, PowerState::Unknown);
        assert!(op_tr.motion_block_reason_at(684_000).is_none());

        // Replugging right after operator clear (12.07 -> 12.20 V @ 0.59 A, +0.13 V OCV returning
        // to the departed 12.26 V @ 0.35 A standby plateau) must block motion on frame 1 and
        // re-latch Charging/Connected.
        for t_replug in (684_050u64..=691_000).step_by(50) {
            op_tr.observe_with_bus(
                t_replug,
                unix0 + t_replug / 1000,
                12.20,
                true,
                Some(0.59),
                Some(12.20 * 0.59),
            );
            assert!(
                op_tr.motion_block_reason_at(t_replug).is_some(),
                "replug after standby clear must block motion on frame 1 (t={t_replug}ms)"
            );
        }
        assert_eq!(op_tr.snapshot().state, PowerState::Charging);
        assert_eq!(op_tr.snapshot().tether_state, TetherState::Connected);

        // 2. Positive case (automatic DetachSlope without operator click, both Charging and Full):
        for (standby_end_ms, expect_full, label) in [
            (680_000u64, false, "standby_charging_auto_detach"),
            (980_000u64, true, "standby_full_auto_detach"),
        ] {
            let mut auto_tr = PowerTracker::new(None);
            auto_tr.observe_with_bus(0, unix0, 12.23, true, Some(0.46), Some(12.23 * 0.46));
            feed_const_bus(&mut auto_tr, 0, 360_000, 1_000, 12.23, Some(0.46));
            auto_tr.set_low_power_standby(true, 360_000);
            feed_const_bus(&mut auto_tr, 360_000, 620_000, 1_000, 12.26, Some(0.35));
            feed_const_bus(
                &mut auto_tr,
                620_000,
                standby_end_ms - 5_000,
                1_000,
                12.26,
                Some(0.35),
            );
            feed_const_bus(
                &mut auto_tr,
                standby_end_ms - 5_000,
                standby_end_ms,
                50,
                12.26,
                Some(0.35),
            );
            if expect_full {
                assert_eq!(auto_tr.snapshot().state, PowerState::Full, "{label}");
            } else {
                assert_eq!(auto_tr.snapshot().state, PowerState::Charging, "{label}");
            }
            auto_tr.set_low_power_standby(false, standby_end_ms + 50);
            let mut first_detach_ms: Option<u64> = None;
            for t in (standby_end_ms + 50..=standby_end_ms + 25_000).step_by(50) {
                let evs = auto_tr.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    12.07,
                    true,
                    Some(0.59),
                    Some(12.07 * 0.59),
                );
                if first_detach_ms.is_none()
                    && evs
                        .iter()
                        .any(|e| e.kind == PowerEventKind::ChargerDetached)
                {
                    first_detach_ms = Some(t - standby_end_ms);
                }
            }
            assert_eq!(auto_tr.snapshot().state, PowerState::Discharging, "{label}");
            assert!(
                first_detach_ms.is_some_and(|dt| dt <= 25_000),
                "{label}: expected ChargerDetached within 25 s, got {first_detach_ms:?}"
            );
        }

        // 3. Negative controls: settled standby float (12.26 V and 12.12 V @ 0.35 A), pure-IR
        //    wake to 0.59 A (ΔOCV = 0) must stay locked on every frame.
        for (active_v, float_v, sag_v, label) in [
            (12.23, 12.26, 12.20, "nominal_standby_float_still_plugged"),
            (12.09, 12.12, 12.06, "low_standby_float_still_plugged"),
        ] {
            let mut ctrl = PowerTracker::new(None);
            ctrl.observe_with_bus(0, unix0, active_v, true, Some(0.46), Some(active_v * 0.46));
            feed_const_bus(&mut ctrl, 0, 360_000, 1_000, active_v, Some(0.46));
            ctrl.set_low_power_standby(true, 360_000);
            feed_const_bus(&mut ctrl, 360_000, 620_000, 1_000, float_v, Some(0.35));
            assert_eq!(ctrl.snapshot().state, PowerState::Charging, "{label}");
            feed_const_bus(&mut ctrl, 620_000, 680_000, 50, float_v, Some(0.35));
            ctrl.set_low_power_standby(false, 680_050);
            for t in (680_050u64..=710_000).step_by(50) {
                let evs = ctrl.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    sag_v,
                    true,
                    Some(0.59),
                    Some(sag_v * 0.59),
                );
                assert_frame_plugged_locked(&ctrl, &evs, t, label);
            }
        }
        // 4. Active-current exact boundary (N1 / S2): parameterized over BOTH Charging and Full;
        //    0.439 A stays locked on every frame, while exact 0.440 A and 0.441 A corroborate
        //    unplug cleanly (confirm within 4 s when Charging + auto-detach <= 25 s from both).
        for (standby_end_ms, expect_full, state_tag) in
            [(680_000u64, false, "charging"), (980_000u64, true, "full")]
        {
            for (active_i, expect_unlock, i_tag) in [
                (0.439, false, "0439a_blocked"),
                (0.440, true, "0440a_unlocks"),
                (0.441, true, "0441a_unlocks"),
            ] {
                let label = format!("boundary_{state_tag}_{i_tag}");
                let mut tr = PowerTracker::new(None);
                tr.observe_with_bus(0, unix0, 12.23, true, Some(0.46), Some(12.23 * 0.46));
                feed_const_bus(&mut tr, 0, 360_000, 1_000, 12.23, Some(0.46));
                tr.set_low_power_standby(true, 360_050);
                feed_const_bus(&mut tr, 360_000, 620_000, 1_000, 12.26, Some(0.35));
                feed_const_bus(
                    &mut tr,
                    620_000,
                    standby_end_ms - 5_000,
                    1_000,
                    12.26,
                    Some(0.35),
                );
                feed_const_bus(
                    &mut tr,
                    standby_end_ms - 5_000,
                    standby_end_ms,
                    50,
                    12.26,
                    Some(0.35),
                );
                assert_eq!(
                    tr.snapshot().state,
                    if expect_full {
                        PowerState::Full
                    } else {
                        PowerState::Charging
                    },
                    "{label}"
                );
                let wake = standby_end_ms + 50;
                tr.set_low_power_standby(false, wake);
                if expect_unlock {
                    feed_const_bus(
                        &mut tr,
                        standby_end_ms,
                        standby_end_ms + 4_000,
                        50,
                        12.11,
                        Some(active_i),
                    );
                    if !expect_full {
                        assert!(
                            tr.operator_disconnect_block_reason_at(standby_end_ms + 4_000)
                                .is_none(),
                            "{label}: expected Confirm Unplugged to succeed: {:?}",
                            tr.operator_disconnect_block_reason_at(standby_end_ms + 4_000)
                        );
                    }
                    feed_const_bus(
                        &mut tr,
                        standby_end_ms + 4_000,
                        standby_end_ms + 25_000,
                        50,
                        12.11,
                        Some(active_i),
                    );
                    assert_eq!(tr.snapshot().state, PowerState::Discharging, "{label}");
                } else {
                    for t in (wake..=standby_end_ms + 25_000).step_by(50) {
                        let evs = tr.observe_with_bus(
                            t,
                            unix0 + t / 1000,
                            12.11,
                            true,
                            Some(active_i),
                            Some(12.11 * active_i),
                        );
                        assert_frame_plugged_locked(&tr, &evs, t, &label);
                    }
                }
            }
        }
    }

    #[test]
    fn standby_wake_rejects_cv_tapers_prewake_instability_and_pure_ir_holds() {
        let unix0 = STANDBY_TEST_UNIX0;

        // 1. Short 600 ms CV-to-float dwell at 0.35/0.43 A -> pure-IR wake (ΔOCV = 0):
        for (use_standby, base_i, wake_v, wake_i, label) in [
            (true, 0.35, 12.06, 0.59, "b1_short_cv_float_standby_035a"),
            (false, 0.35, 12.06, 0.59, "b1_short_cv_float_active_035a"),
            (false, 0.43, 12.06, 0.67, "b1_short_cv_float_active_043a"),
        ] {
            let mut tr = PowerTracker::new(None);
            if use_standby {
                tr.set_low_power_standby(true, 0);
            }
            tr.observe_with_bus(0, unix0, 12.42, true, Some(base_i), Some(12.42 * base_i));
            feed_const_bus(&mut tr, 0, 10_000, 50, 12.42, Some(base_i));
            assert_eq!(tr.snapshot().state, PowerState::Charging, "{label}");
            feed_const_bus(&mut tr, 10_000, 10_600, 50, 12.12, Some(base_i));
            if use_standby {
                tr.set_low_power_standby(false, 10_650);
            }
            for t in (10_650u64..=25_000).step_by(50) {
                let evs = tr.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    wake_v,
                    true,
                    Some(wake_i),
                    Some(wake_v * wake_i),
                );
                assert_frame_plugged_locked(&tr, &evs, t, label);
            }
        }

        // 2. Camera/standby wakes BEFORE CV-to-float taper:
        for (use_standby, label) in [
            (true, "camera_first_taper_standby"),
            (false, "camera_first_taper_active"),
        ] {
            let mut tr = PowerTracker::new(None);
            if use_standby {
                tr.set_low_power_standby(true, 0);
            }
            tr.observe_with_bus(0, unix0, 12.42, true, Some(0.35), Some(12.42 * 0.35));
            feed_const_bus(&mut tr, 0, 10_000, 50, 12.42, Some(0.35));
            if use_standby {
                tr.set_low_power_standby(false, 10_050);
            }
            feed_const_bus(&mut tr, 10_000, 15_000, 50, 12.36, Some(0.59));
            for t in (15_050u64..=30_000).step_by(50) {
                let evs = tr.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    12.06,
                    true,
                    Some(0.59),
                    Some(12.06 * 0.59),
                );
                assert_frame_plugged_locked(&tr, &evs, t, label);
            }
        }

        // 3. Waking midway through a 20 s CV-to-float taper (zero instantaneous OCV change):
        {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..=115_000).step_by(50) {
                let unloaded = if t < 10_000 {
                    12.37
                } else {
                    12.42 - 0.30 * (t.saturating_sub(70_000) as f64 / 20_000.0).min(1.0)
                };
                let (sag, amps) = if t < 82_000 { (0.0, 0.35) } else { (6.0, 0.59) };
                let v = ((unloaded * 100.0).round() - sag) / 100.0;
                tr.set_low_power_standby((10_000..82_000).contains(&t), t);
                let evs =
                    tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(amps), Some(v * amps));
                if t >= 82_000 {
                    assert_frame_plugged_locked(&tr, &evs, t, "wake_mid_cv_taper");
                }
            }
        }

        // 4. Isolated pre-wake capture guards (each trace jumps straight to 12.06 @ 0.59 on wake
        //    so ONLY the targeted capture guard blocks qualification):
        //    (a) Tail span guard (> 15 mV drop in last 1 s, within 20 mV 10 s history & flat slope)
        {
            let mut tr = build_settled_standby_float();
            feed_const_bus(&mut tr, 680_000, 681_000, 50, 12.242, Some(0.35));
            tr.set_low_power_standby(false, 681_050);
            assert!(
                tr.standby_wake.is_none(),
                "18 mV tail drop must reject Pending capture"
            );
            for t in (681_050u64..=705_000).step_by(50) {
                let evs = tr.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    12.06,
                    true,
                    Some(0.59),
                    Some(12.06 * 0.59),
                );
                assert_frame_plugged_locked(&tr, &evs, t, "prewake_tail_span_guard");
            }
        }
        //    (b) 10 s history span guard (30 mV bump at -8..-5 s, last 5 s rock flat, slope 0)
        {
            let mut tr = build_settled_standby_float();
            feed_const_bus(&mut tr, 680_000, 683_000, 50, 12.29, Some(0.35));
            feed_const_bus(&mut tr, 683_000, 688_000, 50, 12.26, Some(0.35));
            tr.set_low_power_standby(false, 688_050);
            assert!(
                tr.standby_wake.is_none(),
                "30 mV excursion inside 10 s pre-wake window must reject Pending capture"
            );
            for t in (688_050u64..=712_000).step_by(50) {
                let evs = tr.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    12.06,
                    true,
                    Some(0.59),
                    Some(12.06 * 0.59),
                );
                assert_frame_plugged_locked(&tr, &evs, t, "prewake_10s_history_span_guard");
            }
        }
        //    (c) Pre-wake slope guard (slow 50 s drift 12.30 -> 12.26, then 11 s flat at 12.26 so
        //        tail span == 0 and 10 s history span == 0, while 60 s dv/dt < -0.02 V/min)
        {
            let mut tr = build_settled_standby_float();
            feed_const_bus(&mut tr, 680_000, 740_000, 1_000, 12.30, Some(0.35));
            for t in (740_050u64..=790_000).step_by(50) {
                let frac = (t - 740_000) as f64 / 50_000.0;
                let v = 12.30 - 0.04 * frac;
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.35), Some(v * 0.35));
            }
            feed_const_bus(&mut tr, 790_000, 801_000, 50, 12.26, Some(0.35));
            tr.set_low_power_standby(false, 801_050);
            assert!(
                tr.standby_wake.is_none(),
                "pre-wake negative 60 s slope must reject Pending capture"
            );
            for t in (801_050u64..=825_000).step_by(50) {
                let evs = tr.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    12.06,
                    true,
                    Some(0.59),
                    Some(12.06 * 0.59),
                );
                assert_frame_plugged_locked(&tr, &evs, t, "prewake_slope_guard");
            }
        }
        //    (d) Pre-wake 500 ms step-down (12.13 @ 0.35 before wake -> pure-IR 12.07 @ 0.59)
        {
            let mut tr = build_settled_standby_float();
            feed_const_bus(&mut tr, 680_000, 680_500, 50, 12.13, Some(0.35));
            tr.set_low_power_standby(false, 680_550);
            assert!(tr.standby_wake.is_none());
            for t in (680_550u64..=705_000).step_by(50) {
                let evs = tr.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    12.07,
                    true,
                    Some(0.59),
                    Some(12.07 * 0.59),
                );
                assert_frame_plugged_locked(&tr, &evs, t, "prewake_500ms_stepdown");
            }
        }

        // 5. Partial wake load (< 0.44 A) stepping below 12.12 V before FPV load arrives (B1):
        //    12.26 @ 0.35 -> partial wake -> float step-down at same partial current
        //    (including 600 ms dwells shorter than `FLOAT_FLAT_MIN_MS` and dips below 12.12 V)
        //    -> pure-IR FPV load (ΔOCV=0).
        for (part_i, p1_ms, p1_v, p2_ms, p2_v, final_v, label) in [
            (
                0.43,
                1_000u64,
                12.24,
                2_000u64,
                12.11,
                12.07,
                "partial_wake_043a_below_1212",
            ),
            (
                0.43,
                1_000,
                12.24,
                2_000,
                12.12,
                12.08,
                "partial_wake_043a_at_1212",
            ),
            (
                0.39,
                1_000,
                12.25,
                2_000,
                12.11,
                12.06,
                "partial_wake_039a_below_1212",
            ),
            (
                0.43,
                0,
                12.11,
                600,
                12.11,
                12.07,
                "partial_wake_043a_600ms_below_1212",
            ),
            (
                0.35,
                0,
                12.13,
                600,
                12.13,
                12.07,
                "preload_float_stepdown_035a_600ms",
            ),
        ] {
            let mut tr = build_settled_standby_float();
            let wake = 680_050u64;
            tr.set_low_power_standby(false, wake);
            assert!(tr.standby_wake.is_some(), "{label} must capture Pending");
            for t in (wake..=705_000).step_by(50) {
                let elapsed = t - wake;
                let (v, a) = if elapsed < p1_ms {
                    (p1_v, part_i)
                } else if elapsed < p2_ms {
                    (p2_v, part_i)
                } else {
                    (final_v, 0.59)
                };
                let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
                assert_frame_plugged_locked(&tr, &evs, t, label);
            }
        }

        // 6. Pure-IR wake invalidation boundary checks (B2): timer starts on the first
        //    instantaneous active-current frame (>= 0.44 A), including currents right at or just
        //    above 0.44 A, oscillating 0.43/0.45 A, 400/450/500 ms holds, and 30 s Case B taper.
        for (hold_ms, hold_v, hold_i, drop_v, drop_i, label) in [
            (400u64, 12.20, 0.59, 12.06, 0.59, "pure_ir_cam_400ms"),
            (450, 12.20, 0.59, 12.06, 0.59, "pure_ir_cam_450ms"),
            (500, 12.20, 0.59, 12.06, 0.59, "pure_ir_cam_500ms"),
            (550, 12.23, 0.47, 12.10, 0.47, "pure_ir_usb_047a_550ms"),
            (600, 12.23, 0.45, 12.10, 0.45, "pure_ir_active_045a_600ms"),
            (
                2_500,
                12.24,
                0.44,
                12.10,
                0.46,
                "pure_ir_exact_threshold_044a",
            ),
        ] {
            let mut tr = build_settled_standby_float();
            let wake = 680_050u64;
            tr.set_low_power_standby(false, wake);
            assert!(tr.standby_wake.is_some(), "{label} must capture Pending");
            for t in (wake..=705_000).step_by(50) {
                let (v, a) = if t - wake < hold_ms {
                    (hold_v, hold_i)
                } else {
                    (drop_v, drop_i)
                };
                let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
                assert_frame_plugged_locked(&tr, &evs, t, label);
            }
        }
        //    Oscillating 0.43/0.45 A pure-IR hold (both 400 ms and sub-400 ms 250 ms periods)
        //    must not reset the sticky timer:
        for (period_ms, low_phase_ms, label) in [
            (400u64, 0u64, "pure_ir_oscillating_400ms"),
            (250, 200, "pure_ir_oscillating_250ms_short_low"),
        ] {
            let mut tr = build_settled_standby_float();
            let wake = 680_050u64;
            tr.set_low_power_standby(false, wake);
            assert!(tr.standby_wake.is_some());
            for t in (wake..=705_000).step_by(50) {
                let elapsed = t - wake;
                let (v, a) = if elapsed < 2_000 && elapsed % period_ms == low_phase_ms {
                    (12.24, 0.43)
                } else if elapsed < 2_000 {
                    (12.23, 0.45)
                } else {
                    (12.10, 0.45)
                };
                let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
                assert_frame_plugged_locked(&tr, &evs, t, label);
            }
        }
        // 7. Two-step intermediate compensated drops below 12.12 V (B3): an initial active drop
        //    that fails the full 80 mV / active-floor threshold (e.g. 50 mV at 12.11 @ 0.59 A, or
        //    60 mV at 12.11 @ 0.71 A) must start the sticky timer immediately instead of waiting
        //    2 s to combine with a later unrelated charger step.
        for (standby_v, is_fan, label) in [
            (12.22, false, "two_step_intermediate_camera_drop"),
            (12.26, true, "two_step_intermediate_fan_taper"),
        ] {
            let mut tr = PowerTracker::new(None);
            let wake = 680_050u64;
            for t in (0u64..=705_000).step_by(50) {
                let elapsed = t.saturating_sub(wake);
                let (v, a) = if t <= 360_000 {
                    (standby_v - 0.03, 0.46)
                } else if t < wake {
                    (standby_v, 0.35)
                } else if !is_fan {
                    if elapsed < 2_000 {
                        (12.11, 0.59)
                    } else {
                        (12.07, 0.59)
                    }
                } else if elapsed < 2_000 {
                    (12.11, 0.71)
                } else if elapsed < 3_000 {
                    (
                        (1211.0 - ((elapsed - 2_000) as f64 * 0.007).round()) / 100.0,
                        0.71,
                    )
                } else {
                    (12.04, 0.71)
                };
                tr.set_low_power_standby((360_050..wake).contains(&t), t);
                let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
                if t >= wake {
                    assert_frame_plugged_locked(&tr, &evs, t, label);
                }
            }
        }
        //    Case B: clean wake -> 30 s pure-IR hold -> 5 s taper to 12.06 @ 0.59:
        {
            let mut tr = build_settled_standby_float();
            tr.set_low_power_standby(false, 680_050);
            assert!(tr.standby_wake.is_some());
            for t in (680_050u64..=745_000).step_by(50) {
                let v = if t <= 710_000 {
                    12.20
                } else {
                    ((12.20 - 0.14 * ((t - 710_050) as f64 / 5_000.0).min(1.0)) * 100.0).round()
                        / 100.0
                };
                let evs =
                    tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.59), Some(v * 0.59));
                assert_frame_plugged_locked(&tr, &evs, t, "case_b_clean_wake_delayed_taper");
            }
        }
    }

    #[test]
    fn standby_wake_enforces_expiry_rebound_gap_staleness_and_reentry_invalidation() {
        let unix0 = STANDBY_TEST_UNIX0;

        // 1. Pending qualification expiry (no load for 6 s > STANDBY_WAKE_QUALIFY_MS -> 12.06):
        {
            let mut tr = build_settled_standby_float();
            tr.set_low_power_standby(false, 680_050);
            assert!(tr.standby_wake.is_some());
            for t in (680_050u64..=710_000).step_by(50) {
                let (v, a) = if t < 686_050 {
                    (12.26, 0.35)
                } else {
                    (12.06, 0.59)
                };
                let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
                assert_frame_plugged_locked(&tr, &evs, t, "pending_qualify_expiry");
            }
        }

        // 2. Pending overflow invalidation:
        {
            let mut tr = build_settled_standby_float();
            tr.set_low_power_standby(false, 680_050);
            assert!(tr.standby_wake.is_some());
            for t in (680_050u64..681_550).step_by(50) {
                let evs = tr.observe_with_bus(t, unix0 + t / 1000, 12.06, true, None, None);
                assert_frame_plugged_locked(&tr, &evs, t, "pending_overflow_invalidation");
            }
            for t in (681_550u64..=710_000).step_by(50) {
                let evs = tr.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    12.06,
                    true,
                    Some(0.59),
                    Some(12.06 * 0.59),
                );
                assert_frame_plugged_locked(&tr, &evs, t, "pending_overflow_invalidation");
            }
        }

        // 3. Corroborated rebound invalidation (both rebound to 12.20 >= 12.12 V and a +100 mV
        //    low-plateau rebound 11.97 -> 12.07 V @ 0.59 A staying below 12.12 V, B4):
        {
            let mut tr = build_settled_standby_float();
            tr.set_low_power_standby(false, 680_050);
            feed_const_bus(&mut tr, 680_000, 681_000, 50, 12.07, Some(0.59));
            assert!(matches!(
                tr.standby_wake,
                Some(StandbyWakeState::Corroborated { .. })
            ));
            feed_const_bus(&mut tr, 681_000, 682_000, 50, 12.20, Some(0.59));
            assert!(tr.standby_wake.is_none());
            for t in (682_050u64..=705_000).step_by(50) {
                let evs = tr.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    12.06,
                    true,
                    Some(0.59),
                    Some(12.06 * 0.59),
                );
                assert_frame_plugged_locked(&tr, &evs, t, "corroborated_rebound_invalidation");
            }
        }
        {
            let mut tr = build_settled_standby_float();
            let wake = 680_050u64;
            tr.set_low_power_standby(false, wake);
            feed_const_bus(&mut tr, 680_000, wake + 2_500, 50, 11.97, Some(0.59));
            assert!(matches!(
                tr.standby_wake,
                Some(StandbyWakeState::Corroborated { .. })
            ));
            for t in (wake + 2_500..=705_000).step_by(50) {
                let evs = tr.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    12.07,
                    true,
                    Some(0.59),
                    Some(12.07 * 0.59),
                );
                assert!(
                    tr.standby_wake.is_none(),
                    "low-plateau +100 mV rebound must invalidate Corroborated on frame 1 (t={t}ms)"
                );
                assert_frame_plugged_locked(&tr, &evs, t, "corroborated_low_plateau_rebound");
            }
        }

        // 3b. Short instantaneous low-plateau rebounds (B2: 150 ms 11.97->12.07, 200 ms
        //     11.99->12.07), pre-promotion Pending rebounds (B3: 800 ms 12.01->12.11 @ 0.440 A,
        //     500 ms @ 0.441 A, from both Charging and Full), and raw-only 12.12 V rebound (S1:
        //     only +12.5 mV compensated rebound, independently exercising `ref_rebounded`):
        for (v1, v2, cur, hold_ms, expect_full, raw_1212_pulse, label) in [
            (
                11.97,
                12.07,
                0.59,
                150u64,
                false,
                false,
                "b2_short_150ms_rebound_charging",
            ),
            (
                11.97,
                12.07,
                0.59,
                150,
                true,
                false,
                "b2_short_150ms_rebound_full",
            ),
            (
                11.99,
                12.07,
                0.59,
                200,
                false,
                false,
                "b2_medium_200ms_rebound",
            ),
            (
                12.01,
                12.11,
                0.440,
                800,
                false,
                false,
                "b3_pending_0440a_rebound_charging",
            ),
            (
                12.01,
                12.11,
                0.440,
                800,
                true,
                false,
                "b3_pending_0440a_rebound_full",
            ),
            (
                12.01,
                12.11,
                0.441,
                500,
                false,
                false,
                "b3_pending_0441a_rebound",
            ),
            (
                12.07,
                12.07,
                0.59,
                1_000,
                false,
                true,
                "s1_raw_only_1212_rebound",
            ),
        ] {
            let mut tr = PowerTracker::new(None);
            let standby_end_ms = if expect_full { 980_000u64 } else { 680_000u64 };
            let wake = standby_end_ms + 50;
            tr.observe_with_bus(0, unix0, 12.23, true, Some(0.46), Some(12.23 * 0.46));
            feed_const_bus(&mut tr, 0, 360_000, 1_000, 12.23, Some(0.46));
            tr.set_low_power_standby(true, 360_050);
            feed_const_bus(&mut tr, 360_000, 620_000, 1_000, 12.26, Some(0.35));
            feed_const_bus(
                &mut tr,
                620_000,
                standby_end_ms - 5_000,
                1_000,
                12.26,
                Some(0.35),
            );
            feed_const_bus(
                &mut tr,
                standby_end_ms - 5_000,
                standby_end_ms,
                50,
                12.26,
                Some(0.35),
            );
            assert_eq!(
                tr.snapshot().state,
                if expect_full {
                    PowerState::Full
                } else {
                    PowerState::Charging
                },
                "{label}"
            );
            tr.set_low_power_standby(false, wake);
            for t in (wake..=wake + 25_000).step_by(50) {
                let elapsed = t - wake;
                let (v, a) = if elapsed < hold_ms {
                    (v1, cur)
                } else if raw_1212_pulse && elapsed < hold_ms + 150 {
                    (12.12, 0.44)
                } else {
                    (v2, cur)
                };
                let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
                if elapsed >= hold_ms {
                    assert!(
                        tr.standby_wake.is_none(),
                        "{label}: rebound must invalidate standby_wake (t={t}ms)"
                    );
                    assert_frame_plugged_locked(&tr, &evs, t, label);
                }
            }
        }

        // 3c. Pending raw float return before promotion (B3): 800 ms @ 12.09/0.44 A -> 150 ms or
        //     350 ms pulse to 12.12/0.44 A (only +30 mV OCV rebound, crossing FLOAT_CHARGE_MIN_V)
        //     -> 12.07/0.64 A (ΔOCV=0) must invalidate Pending on frame 1 of 12.12 V.
        for (hold_ms, pulse_ms, expect_full, label) in [
            (
                800u64,
                150u64,
                false,
                "b3_pending_1212_pulse_150ms_charging",
            ),
            (800, 150, true, "b3_pending_1212_pulse_150ms_full"),
            (800, 350, false, "b3_pending_1212_pulse_350ms_charging"),
            (1_000, 150, false, "b3_corroborated_1212_pulse_control"),
        ] {
            let mut tr = PowerTracker::new(None);
            let standby_end_ms = if expect_full { 980_000u64 } else { 680_000u64 };
            let wake = standby_end_ms + 50;
            tr.observe_with_bus(0, unix0, 12.23, true, Some(0.46), Some(12.23 * 0.46));
            feed_const_bus(&mut tr, 0, 360_000, 1_000, 12.23, Some(0.46));
            tr.set_low_power_standby(true, 360_050);
            feed_const_bus(&mut tr, 360_000, 620_000, 1_000, 12.26, Some(0.35));
            feed_const_bus(
                &mut tr,
                620_000,
                standby_end_ms - 5_000,
                1_000,
                12.26,
                Some(0.35),
            );
            feed_const_bus(
                &mut tr,
                standby_end_ms - 5_000,
                standby_end_ms,
                50,
                12.26,
                Some(0.35),
            );
            tr.set_low_power_standby(false, wake);
            for t in (wake..=wake + 25_000).step_by(50) {
                let elapsed = t - wake;
                let (v, a) = if elapsed < hold_ms {
                    (12.09, 0.44)
                } else if elapsed < hold_ms + pulse_ms {
                    (12.12, 0.44)
                } else {
                    (12.07, 0.64)
                };
                let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
                if elapsed >= hold_ms {
                    assert!(
                        tr.standby_wake.is_none(),
                        "{label}: 12.12 V return must invalidate standby_wake (t={t}ms)"
                    );
                }
                assert_frame_plugged_locked(&tr, &evs, t, label);
            }
        }

        // 4. Corroborated 60 s grace expiry (1 s @ 12.07 -> 60 s @ 12.10, +30 mV < 40 mV so it
        //    stays Corroborated through 60_000 ms and expires strictly at 60_050 ms):
        {
            let mut tr = build_settled_standby_float();
            let wake = 680_050u64;
            tr.set_low_power_standby(false, wake);
            // Pending on frame 0 must never be eligible for wake relaxation.
            tr.observe_with_bus(
                wake,
                unix0 + wake / 1000,
                12.07,
                true,
                Some(0.59),
                Some(12.07 * 0.59),
            );
            assert!(matches!(
                tr.standby_wake,
                Some(StandbyWakeState::Pending { .. })
            ));
            assert!(
                tr.standby_wake_relaxation_ref(wake, tr.idle_ema_v, tr.idle_ocv_v, None)
                    .is_none()
            );
            feed_const_bus(&mut tr, wake, wake + 1_000, 50, 12.07, Some(0.59));
            assert!(matches!(
                tr.standby_wake,
                Some(StandbyWakeState::Corroborated { .. })
            ));
            feed_const_bus(&mut tr, wake + 1_000, wake + 60_000, 50, 12.10, Some(0.59));
            assert!(
                matches!(tr.standby_wake, Some(StandbyWakeState::Corroborated { .. })),
                "Corroborated must still be alive at exact STANDBY_WAKE_GRACE_MS (60_000 ms)"
            );
            tr.observe_with_bus(
                wake + 60_050,
                unix0 + (wake + 60_050) / 1000,
                12.10,
                true,
                Some(0.59),
                Some(12.10 * 0.59),
            );
            assert!(
                tr.standby_wake.is_none(),
                "Corroborated must expire at 60_050 ms"
            );
            for t in (wake + 60_100..=wake + 85_000).step_by(50) {
                let evs = tr.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    12.06,
                    true,
                    Some(0.59),
                    Some(12.06 * 0.59),
                );
                assert_frame_plugged_locked(&tr, &evs, t, "corroborated_grace_expiry");
            }
        }

        // 4b. Direct boundary checks for filtered-vs-instantaneous low tracking & Pending low
        //     retention/carry across promotion (S1):
        //     (a) Filtered low rebound after 1 s overflow dip to 11.91 V (min_inst unchanged):
        {
            let mut tr = build_settled_standby_float();
            let wake = 680_050u64;
            tr.set_low_power_standby(false, wake);
            for dt in (0u64..=4_000).step_by(50) {
                let t = wake + dt;
                let (v, a) = if (1_000..2_000).contains(&dt) {
                    (11.91, None)
                } else {
                    (12.07, Some(0.59))
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            }
            assert!(tr.standby_wake.is_none());
        }
        //     (b) Instantaneous low update after promotion (1 frame at 11.99 V -> 12.07 V):
        {
            let mut tr = build_settled_standby_float();
            let wake = 680_050u64;
            tr.set_low_power_standby(false, wake);
            for dt in (0u64..=4_000).step_by(50) {
                let t = wake + dt;
                let v = if dt == 1_000 { 11.99 } else { 12.07 };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.59), Some(v * 0.59));
            }
            assert!(tr.standby_wake.is_none());
            assert!(
                tr.operator_disconnect_block_reason_at(wake + 4_000)
                    .is_some()
            );
        }
        //     (c) Second qualifying low while Pending (12.11 -> 12.01 -> 12.11 @ 0.44 A):
        {
            let mut tr = build_settled_standby_float();
            let wake = 680_050u64;
            tr.set_low_power_standby(false, wake);
            for dt in (0u64..=4_000).step_by(50) {
                let t = wake + dt;
                let v = if (200..600).contains(&dt) {
                    12.01
                } else {
                    12.11
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.44), Some(v * 0.44));
            }
            assert!(tr.standby_wake.is_none());
            assert!(
                tr.operator_disconnect_block_reason_at(wake + 4_000)
                    .is_some()
            );
        }
        //     (d) Carry Pending low across promotion (12.04/0.44 -> 12.04/0.59 -> 12.07/0.59):
        {
            let mut tr = build_settled_standby_float();
            let wake = 680_050u64;
            tr.set_low_power_standby(false, wake);
            for dt in (0u64..=4_000).step_by(50) {
                let t = wake + dt;
                let (v, a) = if dt < 50 {
                    (12.04, 0.44)
                } else if dt < 200 {
                    (12.04, 0.59)
                } else {
                    (12.07, 0.59)
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
            }
            assert!(tr.standby_wake.is_none());
            assert!(
                tr.operator_disconnect_block_reason_at(wake + 4_000)
                    .is_some()
            );
        }

        // 5. Corroborated telemetry-gap invalidation (1 s @ 12.07 -> 3 s outage -> valid 12.06):
        {
            let mut tr = build_settled_standby_float();
            tr.set_low_power_standby(false, 680_050);
            feed_const_bus(&mut tr, 680_000, 681_000, 50, 12.07, Some(0.59));
            assert!(matches!(
                tr.standby_wake,
                Some(StandbyWakeState::Corroborated { .. })
            ));
            for t in (684_050u64..=710_000).step_by(50) {
                let evs = tr.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    12.06,
                    true,
                    Some(0.59),
                    Some(12.06 * 0.59),
                );
                assert_frame_plugged_locked(
                    &tr,
                    &evs,
                    t,
                    "corroborated_telemetry_gap_invalidation",
                );
            }
        }

        // 6. Corroborated current-staleness invalidation (1 s @ 12.07 -> 2.5 s missing current at
        //    20 Hz without a telemetry gap -> valid 12.06):
        {
            let mut tr = build_settled_standby_float();
            tr.set_low_power_standby(false, 680_050);
            feed_const_bus(&mut tr, 680_000, 681_000, 50, 12.07, Some(0.59));
            assert!(matches!(
                tr.standby_wake,
                Some(StandbyWakeState::Corroborated { .. })
            ));
            for t in (681_050u64..683_550).step_by(50) {
                let evs = tr.observe_with_bus(t, unix0 + t / 1000, 12.07, true, None, None);
                assert_frame_plugged_locked(&tr, &evs, t, "corroborated_current_stale");
            }
            assert!(tr.standby_wake.is_none());
            for t in (683_550u64..=710_000).step_by(50) {
                let evs = tr.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    12.06,
                    true,
                    Some(0.59),
                    Some(12.06 * 0.59),
                );
                assert_frame_plugged_locked(&tr, &evs, t, "corroborated_current_stale");
            }
        }

        // 7. Corroborated standby re-entry invalidation (1 s @ 12.07 -> re-enter standby -> wake):
        {
            let mut tr = build_settled_standby_float();
            tr.set_low_power_standby(false, 680_050);
            feed_const_bus(&mut tr, 680_000, 681_000, 50, 12.07, Some(0.59));
            assert!(matches!(
                tr.standby_wake,
                Some(StandbyWakeState::Corroborated { .. })
            ));
            tr.set_low_power_standby(true, 681_050);
            feed_const_bus(&mut tr, 681_000, 681_250, 50, 12.07, Some(0.59));
            tr.set_low_power_standby(false, 681_300);
            assert!(tr.standby_wake.is_none());
            for t in (681_300u64..=710_000).step_by(50) {
                let evs = tr.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    12.06,
                    true,
                    Some(0.59),
                    Some(12.06 * 0.59),
                );
                assert_frame_plugged_locked(&tr, &evs, t, "corroborated_standby_reentry");
            }
        }
    }

    #[test]
    fn overflowed_float_plateau_guards_cached_current_and_recovers_after_settled_window() {
        let unix0 = STANDBY_TEST_UNIX0;

        // 1. Overflowed float plateau never reuses cached high current to manufacture fake OCV
        //    decline (includes 0.71 A boot control where strict_float_min_ocv alone would allow
        //    12.03 @ 0.71 A, directly proving the zero-current lower-bound guard):
        for (use_standby, boot_i, ovf, label) in [
            (true, 0.35, true, "overflow_float_standby"),
            (false, 0.35, true, "overflow_float_active"),
            (true, 0.35, false, "valid_float_standby"),
            (false, 0.35, false, "valid_float_active"),
            (false, 0.71, true, "cached_current_overflow_guard"),
        ] {
            let mut tr = PowerTracker::new(None);
            if use_standby {
                tr.set_low_power_standby(true, 0);
            }
            tr.observe_with_bus(0, unix0, 12.42, true, Some(boot_i), Some(12.42 * boot_i));
            feed_const_bus(&mut tr, 0, 10_000, 50, 12.42, Some(boot_i));
            feed_const_bus(&mut tr, 10_000, 15_000, 50, 12.33, Some(0.71));
            let float_i = (!ovf).then_some(0.35);
            feed_const_bus(&mut tr, 15_000, 20_000, 50, 12.12, float_i);
            if use_standby {
                tr.set_low_power_standby(false, 20_050);
            }
            for t in (20_050u64..=35_000).step_by(50) {
                let evs = tr.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    12.03,
                    true,
                    Some(0.71),
                    Some(12.03 * 0.71),
                );
                assert_frame_plugged_locked(&tr, &evs, t, label);
            }
        }

        // 2. Fast-path validity upgrade guard: a brief 200 ms valid-current burst after a 5 s
        //    overflow must NOT upgrade `latest_float_plateau` to loosen detach/confirm:
        {
            let mut tr = PowerTracker::new(None);
            tr.observe_with_bus(0, unix0, 12.42, true, Some(0.71), Some(12.42 * 0.71));
            feed_const_bus(&mut tr, 0, 10_000, 50, 12.42, Some(0.71));
            feed_const_bus(&mut tr, 10_000, 15_000, 50, 12.12, None);
            feed_const_bus(&mut tr, 15_000, 15_200, 50, 12.12, Some(0.71));
            for t in (15_250u64..=30_000).step_by(50) {
                let evs = tr.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    12.03,
                    true,
                    Some(0.71),
                    Some(12.03 * 0.71),
                );
                assert_frame_plugged_locked(&tr, &evs, t, "fast_path_no_float_upgrade");
            }
        }

        // 3. Positive controls (N1a): genuine mild unplug (12.15 -> 12.02 @ 0.35 A) after
        //    overflow at the same voltage, 10 mV below (12.14), or 20 mV below (12.13) followed
        //    by settled valid current must allow Confirm Unplugged within 4 s and auto-detach.
        for (ovf_v, ovf_end_ms, label) in [
            (12.15, 11_000u64, "mild_unplug_same_v_recovery"),
            (12.14, 15_000, "mild_unplug_10mv_upward_recovery"),
            (12.13, 15_000, "mild_unplug_20mv_upward_recovery"),
        ] {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..70_000).step_by(50) {
                let (v, a) = if t < 10_000 {
                    (12.42, Some(0.35))
                } else if t < ovf_end_ms {
                    (ovf_v, None)
                } else {
                    (12.15, Some(0.35))
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            }
            if ovf_v == 12.13 {
                // Direct assertion on conservative monotonic clamp (detach) vs actual settled OCV
                // (rapid-replug): 12.13 + 0.35*0.25 = 12.2175 vs 12.15 + 0.35*0.25 = 12.2375.
                let det = tr.latest_float_plateau.expect("float plateau recovered");
                let ret = tr
                    .latest_charging_plateau
                    .expect("charging plateau recovered");
                assert!(det.has_bus_current && ret.has_bus_current);
                assert!((det.ocv_v - 12.2175).abs() < V_EPS, "{det:?}");
                assert!((ret.ocv_v - 12.2375).abs() < V_EPS, "{ret:?}");
            }
            feed_const_bus(&mut tr, 70_000, 74_000, 50, 12.02, Some(0.35));
            assert!(
                tr.operator_disconnect_block_reason_at(74_000).is_none(),
                "{label}: expected Confirm Unplugged to succeed: {:?}",
                tr.operator_disconnect_block_reason_at(74_000)
            );
            feed_const_bus(&mut tr, 74_000, 95_000, 50, 12.02, Some(0.35));
            assert_eq!(tr.snapshot().state, PowerState::Discharging, "{label}");
        }

        // 4. Positive control (N1b): booting at 12.35 V / 0.65 A with valid current from frame 0
        //    must upgrade the initial plateau once 3 synchronized 1 Hz samples settle, allowing
        //    prompt unplug detection at 12.11 @ 0.65 A.
        {
            let mut tr = PowerTracker::new(None);
            tr.observe_with_bus(0, unix0, 12.35, true, Some(0.65), Some(12.35 * 0.65));
            feed_const_bus(&mut tr, 0, 70_000, 50, 12.35, Some(0.65));
            feed_const_bus(&mut tr, 70_000, 75_000, 50, 12.11, Some(0.65));
            assert_eq!(tr.snapshot().state, PowerState::Discharging);
        }
    }

    #[test]
    fn recovered_overflow_preserves_frame_one_rapid_replug_protection() {
        let unix0 = STANDBY_TEST_UNIX0;

        enum OvfPattern {
            None,
            LongRecovery,
            Short2s,
            Short250ms,
            ZeroRecovery,
            DownwardVoltageStep,
            DownwardCurrentStep,
            SecondOverflowAfterRecovery,
            PeriodicOverflowAfterValid,
            LongOvfShort2s,
            SparseEvery3s,
        }

        for (pattern, use_standby, base_i, slope_unplug, replug_v, label) in [
            (
                OvfPattern::LongRecovery,
                true,
                0.35,
                false,
                12.08,
                "replug_59s_recovery_standby",
            ),
            (
                OvfPattern::LongRecovery,
                false,
                0.35,
                false,
                12.08,
                "replug_59s_recovery_active",
            ),
            (
                OvfPattern::LongRecovery,
                true,
                0.31,
                false,
                12.09,
                "replug_59s_recovery_equal_ocv",
            ),
            (
                OvfPattern::None,
                true,
                0.35,
                false,
                12.08,
                "replug_no_overflow_control",
            ),
            (
                OvfPattern::Short2s,
                true,
                0.35,
                false,
                12.08,
                "replug_short_2s_flat_standby",
            ),
            (
                OvfPattern::Short2s,
                true,
                0.31,
                false,
                12.09,
                "replug_short_2s_flat_exact_ocv",
            ),
            (
                OvfPattern::Short2s,
                false,
                0.35,
                true,
                12.08,
                "replug_short_2s_ramp_active",
            ),
            (
                OvfPattern::Short2s,
                true,
                0.31,
                true,
                12.09,
                "replug_short_2s_ramp_exact_ocv",
            ),
            (
                OvfPattern::Short250ms,
                true,
                0.31,
                false,
                12.09,
                "replug_short_250ms_unresolved_recovery",
            ),
            (
                OvfPattern::ZeroRecovery,
                true,
                0.31,
                false,
                12.09,
                "replug_zero_recovery_overflow",
            ),
            (
                OvfPattern::DownwardVoltageStep,
                true,
                0.35,
                false,
                12.09,
                "replug_post_recovery_downward_voltage_step",
            ),
            (
                OvfPattern::DownwardCurrentStep,
                true,
                0.31,
                false,
                12.09,
                "replug_post_recovery_downward_current_step_standby",
            ),
            (
                OvfPattern::DownwardCurrentStep,
                false,
                0.31,
                false,
                12.09,
                "replug_post_recovery_downward_current_step_active",
            ),
            (
                OvfPattern::DownwardCurrentStep,
                true,
                0.31,
                true,
                12.09,
                "replug_post_recovery_downward_current_step_slope",
            ),
            (
                OvfPattern::SecondOverflowAfterRecovery,
                true,
                0.31,
                false,
                12.09,
                "replug_second_overflow_auto_standby",
            ),
            (
                OvfPattern::SecondOverflowAfterRecovery,
                true,
                0.31,
                true,
                12.09,
                "replug_second_overflow_manual_slope",
            ),
            (
                OvfPattern::SecondOverflowAfterRecovery,
                false,
                0.31,
                false,
                12.09,
                "replug_second_overflow_no_standby",
            ),
            (
                OvfPattern::PeriodicOverflowAfterValid,
                true,
                0.31,
                false,
                12.09,
                "replug_periodic_overflow_after_valid_float",
            ),
            (
                OvfPattern::LongOvfShort2s,
                true,
                0.35,
                true,
                12.08,
                "replug_58s_ovf_2s_recovery",
            ),
            (
                OvfPattern::SparseEvery3s,
                false,
                0.35,
                true,
                12.08,
                "replug_sparse_periodic_ovf",
            ),
        ] {
            let mut tr = PowerTracker::new(None);
            let loaded_i = base_i + 0.24;
            let low_v = if (base_i - 0.35f64).abs() < 1e-6 && slope_unplug {
                11.90
            } else {
                11.91
            };
            for t in (0u64..70_000).step_by(50) {
                let (v, a) = match pattern {
                    OvfPattern::None => (if t < 10_000 { 12.42 } else { 12.15 }, Some(base_i)),
                    OvfPattern::LongRecovery => (
                        if t < 10_000 { 12.42 } else { 12.15 },
                        (!(10_000..11_000).contains(&t)).then_some(base_i),
                    ),
                    OvfPattern::Short2s => (
                        if t < 67_000 { 12.42 } else { 12.15 },
                        (!(67_000..68_000).contains(&t)).then_some(base_i),
                    ),
                    OvfPattern::Short250ms => (
                        if t < 67_000 { 12.42 } else { 12.15 },
                        (!(67_000..69_750).contains(&t)).then_some(base_i),
                    ),
                    OvfPattern::ZeroRecovery => (
                        if t < 67_000 { 12.42 } else { 12.15 },
                        (t < 67_000).then_some(base_i),
                    ),
                    OvfPattern::DownwardVoltageStep => match t {
                        0..67_000 => (12.42, Some(base_i)),
                        67_000..68_000 => (12.19, None),
                        68_000..68_500 => (12.19, Some(base_i)),
                        _ => (12.15, Some(base_i)),
                    },
                    OvfPattern::DownwardCurrentStep => match t {
                        0..67_000 => (12.42, Some(base_i)),
                        67_000..68_000 => (12.15, None),
                        68_000..68_500 => (12.15, Some(0.55)),
                        _ => (12.15, Some(base_i)),
                    },
                    OvfPattern::SecondOverflowAfterRecovery => match t {
                        0..67_000 => (12.42, Some(base_i)),
                        67_000..68_000 => (12.15, None),
                        68_000..69_700 => (12.15, Some(0.55)),
                        69_700 => (12.15, None),
                        _ => (12.15, Some(base_i)),
                    },
                    OvfPattern::PeriodicOverflowAfterValid => match t {
                        0..60_000 => (12.42, Some(base_i)),
                        60_000..61_000 => (12.15, None),
                        61_000..64_000 => (12.15, Some(0.55)),
                        64_000..65_000 => (12.15, None),
                        _ => (12.15, (!t.is_multiple_of(250)).then_some(base_i)),
                    },
                    OvfPattern::LongOvfShort2s => (
                        if t < 10_000 { 12.42 } else { 12.15 },
                        (!(10_000..68_000).contains(&t)).then_some(base_i),
                    ),
                    OvfPattern::SparseEvery3s => (
                        if t < 10_000 { 12.42 } else { 12.15 },
                        (t < 10_000 || (t >= 11_000 && !t.is_multiple_of(3_000))).then_some(base_i),
                    ),
                };
                tr.set_low_power_standby(use_standby && t >= 10_000, t);
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            }
            assert_eq!(tr.snapshot().state, PowerState::Charging, "{label}");
            for t in (70_000u64..75_000).step_by(50) {
                tr.set_low_power_standby(false, t);
                let v = if slope_unplug {
                    low_v + (74_000u64.saturating_sub(t) as f64 / 1_000.0).round() / 100.0
                } else {
                    low_v
                };
                tr.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    v,
                    true,
                    Some(loaded_i),
                    Some(v * loaded_i),
                );
                if t == 74_000 {
                    assert!(
                        tr.operator_disconnect_block_reason_at(t).is_none(),
                        "{label}: expected Confirm Unplugged to succeed"
                    );
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + t / 1000);
                    assert!(tr.motion_block_reason_at(t).is_none(), "{label}");
                }
            }
            for t in (75_000u64..=85_000).step_by(50) {
                tr.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    replug_v,
                    true,
                    Some(loaded_i),
                    Some(replug_v * loaded_i),
                );
                assert!(
                    tr.motion_block_reason_at(t).is_some(),
                    "{label}: replug permitted motion at t={t}ms"
                );
            }
            assert_eq!(
                tr.snapshot().tether_state,
                TetherState::Connected,
                "{label}"
            );
        }

        // Direct invariant assertions on fast replug recovery:
        //  (a) Requires full 300 ms continuous valid current and never loosens `latest_float_plateau`.
        //  (b) A single overflow frame inside the 300 ms window resets the valid-current streak.
        //  (c) A current outlier on the 300 ms boundary fails the instantaneous/EMA convergence guard.
        let build_250ms_recovery = || {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..=68_250).step_by(50) {
                let (v, a) = match t {
                    0..67_000 => (12.42, Some(0.35)),
                    67_000..68_000 => (12.15, None),
                    _ => (12.15, Some(0.35)),
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            }
            tr
        };
        {
            let mut tr = build_250ms_recovery();
            assert!(!tr.latest_charging_plateau.unwrap().has_bus_current);
            tr.observe_with_bus(
                68_300,
                unix0 + 68,
                12.15,
                true,
                Some(0.35),
                Some(12.15 * 0.35),
            );
            assert!(tr.latest_charging_plateau.unwrap().has_bus_current);
            assert!(!tr.latest_float_plateau.unwrap().has_bus_current);
        }
        {
            let mut tr = build_250ms_recovery();
            // Inject a current outlier right at the 300 ms boundary -> convergence guard rejects.
            tr.observe_with_bus(
                68_300,
                unix0 + 68,
                12.15,
                true,
                Some(0.71),
                Some(12.15 * 0.71),
            );
            assert!(!tr.latest_charging_plateau.unwrap().has_bus_current);
        }
        {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..=68_450).step_by(50) {
                let (v, a) = match t {
                    0..67_000 => (12.42, Some(0.35)),
                    67_000..68_000 => (12.15, None),
                    68_150 => (12.15, None), // resets valid_current_since_ms
                    _ => (12.15, Some(0.35)),
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            }
            assert!(
                !tr.latest_charging_plateau.unwrap().has_bus_current,
                "overflow at 68_150 ms must reset the 300 ms valid-current streak"
            );
            tr.observe_with_bus(
                68_500,
                unix0 + 68,
                12.15,
                true,
                Some(0.35),
                Some(12.15 * 0.35),
            );
            assert!(tr.latest_charging_plateau.unwrap().has_bus_current);
        }

        // B1 (post-overflow recovery must never raise an established measured replug plateau)
        // and B2 (downward current step while EMA is still converging must preserve conservative
        // replug fallback):
        for (kind, use_standby, slope_unplug, label) in [
            (
                "burst",
                true,
                false,
                "b1_post_overflow_upward_current_burst",
            ),
            (
                "burst",
                false,
                false,
                "b1_post_overflow_upward_burst_active",
            ),
            (
                "burst_notail",
                true,
                false,
                "b1_post_overflow_upward_burst_immediate_unplug",
            ),
            ("high", true, false, "b1_post_overflow_upward_071a_burst"),
            (
                "voltage",
                true,
                false,
                "b1_post_overflow_upward_voltage_step",
            ),
            ("waves", false, false, "b1_post_overflow_upward_then_waves"),
            (
                "first150",
                false,
                false,
                "b2_downward_current_150ms_unconverged",
            ),
            (
                "first250",
                true,
                false,
                "b2_downward_current_250ms_unconverged",
            ),
            ("first250", false, true, "b2_downward_current_250ms_slope"),
            (
                "first_burst100",
                false,
                false,
                "b2_upward_burst_then_100ms_downward_step",
            ),
        ] {
            let mut tr = PowerTracker::new(None);
            let (v1, i1, hold, tail) = match kind {
                "burst_notail" => (12.15, 0.59, 500u64, 0u64),
                "high" => (12.15, 0.71, 500, 250),
                "voltage" => (12.19, 0.35, 1_000, 600),
                "waves" => (12.19, 0.35, 1_000, 5_000),
                "first150" => (12.15, 0.59, 1_850, 150),
                "first250" => (12.15, 0.75, 1_750, 250),
                "first_burst100" => (12.15, 0.75, 1_900, 100),
                _ => (12.15, 0.59, 500, 150),
            };
            let loss = 70_000 - tail - hold - 50;
            let replug = if slope_unplug { 77_000u64 } else { 75_000u64 };
            for t in (0u64..=replug + 10_000).step_by(50) {
                let (v, a) = if kind.starts_with("first") && t < 67_000 {
                    (12.42, Some(0.35))
                } else if kind.starts_with("first") && t < 68_000 {
                    (12.15, None)
                } else if t < 20_000 {
                    (12.42, Some(0.35))
                } else if t < loss {
                    (12.15, Some(0.35))
                } else if t == loss {
                    (12.15, None)
                } else if kind == "first_burst100" && (68_900..69_900).contains(&t) {
                    (12.15, Some(1.50))
                } else if t < 70_000 - tail {
                    (v1, Some(i1))
                } else if t < 70_000 && kind == "waves" {
                    (
                        if (t / 500).is_multiple_of(2) {
                            12.14
                        } else {
                            12.16
                        },
                        Some(0.35),
                    )
                } else if t < 70_000 {
                    (12.15, Some(0.35))
                } else if t < replug && slope_unplug {
                    (
                        11.91 + (74_000u64.saturating_sub(t) as f64 / 1_000.0).round() / 100.0,
                        Some(0.59),
                    )
                } else if t < replug {
                    (11.91, Some(0.59))
                } else {
                    (12.09, Some(0.59))
                };
                tr.set_low_power_standby(use_standby && (10_000..70_000).contains(&t), t);
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                if t == replug - 1_000 {
                    assert!(
                        tr.operator_disconnect_block_reason_at(t).is_none(),
                        "{label}: expected Confirm Unplugged to succeed"
                    );
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + t / 1000);
                    assert!(tr.motion_block_reason_at(t).is_none(), "{label}");
                }
                if t >= replug {
                    assert!(
                        tr.motion_block_reason_at(t).is_some(),
                        "{label}: replug permitted motion at t={t}ms"
                    );
                }
            }
            assert_eq!(
                tr.snapshot().tether_state,
                TetherState::Connected,
                "{label}"
            );
        }

        // Combined overflow recovery + downward current step under ±10 mV voltage ripple (both
        // manual Confirm Unplugged while still Charging and confirmation after auto-detach, plus
        // sloped unplug and unplug-only control): non-flat ripple must still mark an elevated
        // replug reference stale without altering `latest_float_plateau`.
        for (
            hi_i,
            tail_ms,
            confirm_while_charging,
            slope_unplug,
            replug_enabled,
            use_standby,
            label,
        ) in [
            (
                0.59,
                2_000u64,
                true,
                false,
                true,
                true,
                "ripple_manual_charging_sb",
            ),
            (
                0.59,
                2_000,
                true,
                false,
                true,
                false,
                "ripple_manual_charging_active",
            ),
            (
                0.59,
                2_000,
                false,
                false,
                true,
                true,
                "ripple_auto_detach_sb",
            ),
            (
                0.59,
                250,
                false,
                false,
                true,
                false,
                "ripple_short_250ms_tail",
            ),
            (
                0.59,
                3_000,
                true,
                false,
                true,
                false,
                "ripple_long_3000ms_manual",
            ),
            (
                0.75,
                2_000,
                false,
                false,
                true,
                false,
                "ripple_high_075a_recovery",
            ),
            (
                0.59,
                2_000,
                false,
                true,
                true,
                false,
                "ripple_sloped_unplug",
            ),
            (
                0.59,
                2_000,
                true,
                false,
                false,
                true,
                "ripple_unplug_only_control",
            ),
        ] {
            let mut tr = PowerTracker::new(None);
            let first = 70_000 - tail_ms - 1_500;
            let replug = if slope_unplug {
                77_000u64
            } else if confirm_while_charging {
                74_000
            } else {
                75_000
            };
            let mut permitted_frames = 0usize;
            for t in (0u64..=replug + 10_000).step_by(50) {
                let (v, a) = if t < first - 1_000 {
                    (12.42, Some(0.35))
                } else if t < first {
                    (12.15, None)
                } else if t < first + 500 {
                    (12.15, Some(hi_i))
                } else if t < 70_000 {
                    (
                        if (t / 500).is_multiple_of(2) {
                            12.14
                        } else {
                            12.16
                        },
                        Some(if t < 70_000 - tail_ms { hi_i } else { 0.35 }),
                    )
                } else if slope_unplug && t < replug {
                    (
                        11.91 + (74_000u64.saturating_sub(t) as f64 / 1_000.0).round() / 100.0,
                        Some(0.59),
                    )
                } else if t < replug || !replug_enabled {
                    (11.91, Some(0.59))
                } else {
                    (12.10, Some(0.59))
                };
                tr.set_low_power_standby(use_standby && (10_000..70_000).contains(&t), t);
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                if t == replug - 1_000 {
                    if confirm_while_charging {
                        assert!(
                            tr.snapshot().state.is_on_charger(),
                            "{label}: expected Charging before early confirm"
                        );
                    }
                    assert!(
                        tr.operator_disconnect_block_reason_at(t).is_none(),
                        "{label}: expected Confirm Unplugged to succeed"
                    );
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + t / 1000);
                    assert!(tr.motion_block_reason_at(t).is_none(), "{label}");
                }
                if t >= replug {
                    if replug_enabled {
                        assert!(
                            tr.motion_block_reason_at(t).is_some(),
                            "{label}: replug permitted motion at t={t}ms"
                        );
                    } else if tr.motion_block_reason_at(t).is_none() {
                        permitted_frames += 1;
                    }
                }
            }
            if replug_enabled {
                assert_eq!(
                    tr.snapshot().tether_state,
                    TetherState::Connected,
                    "{label}"
                );
            } else {
                assert_eq!(permitted_frames, 201, "{label}");
            }
        }

        // Direct boundary assertions for post-loss clamp, equality, equal-current refresh, and
        // cycle reset (S1):
        {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..=50_000).step_by(50) {
                let v = if t < 20_000 { 12.42 } else { 12.15 };
                let a = (t != 50_000).then_some(0.35);
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            }
            assert_eq!(tr.last_charging_current_loss_ms, Some(50_000));
            for t in (50_050u64..=50_300).step_by(50) {
                tr.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    12.15,
                    true,
                    Some(0.35),
                    Some(12.15 * 0.35),
                );
            }
            let p = tr.latest_charging_plateau.unwrap();
            assert!(p.has_bus_current && p.mono_ms == 50_000);
            assert!(!tr.departed_charging_plateau(50_300).has_bus_current);
            tr.observe_with_bus(
                50_350,
                unix0 + 50,
                12.15,
                true,
                Some(0.35),
                Some(12.15 * 0.35),
            );
            assert!(tr.departed_charging_plateau(50_350).has_bus_current);
            tr.reset_cycle(50_400, 12.15);
            assert_eq!(tr.last_charging_current_loss_ms, None);
        }
        {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..=68_900).step_by(50) {
                let v = if t < 67_000 { 12.42 } else { 12.15 };
                let a = if (67_000..68_000).contains(&t) || t == 68_500 {
                    None
                } else {
                    Some(0.35)
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            }
            assert!(!tr.latest_float_plateau.unwrap().has_bus_current);
            assert!(tr.latest_charging_plateau.unwrap().mono_ms > 68_500);
            assert!(tr.departed_charging_plateau(68_900).has_bus_current);
        }

        // Gradual current ramp under ±10 mV ripple without prior overflow (S1): verifies the
        // 15 mV invalidation threshold, converged non-flat invalidation, and non-flat protection
        // of measured plateau updates.
        let run_gradual_ripple = |until_ms: u64, unplug_only: bool| -> PowerTracker {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..=until_ms).step_by(50) {
                let i = if (68_000..70_000).contains(&t) {
                    (0.59 - 0.02 * ((t - 68_000) / 50) as f64).max(0.35)
                } else {
                    0.59
                };
                let v = match t {
                    0..10_000 => 12.42,
                    10_000..67_000 => 12.15,
                    67_000..70_000 => {
                        if (t / 500).is_multiple_of(2) {
                            12.14
                        } else {
                            12.16
                        }
                    }
                    70_000..75_000 => 11.91,
                    _ if unplug_only => 11.91,
                    _ => 12.10,
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(i), Some(v * i));
                if t == 74_000 {
                    assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 74);
                    assert!(tr.motion_block_reason_at(t).is_none());
                }
                if t >= 75_000 {
                    assert_eq!(
                        tr.motion_block_reason_at(t).is_none(),
                        unplug_only,
                        "gradual_ripple unplug_only={unplug_only} t={t}ms"
                    );
                }
            }
            tr
        };
        {
            let tr = run_gradual_ripple(68_100, false);
            let p = tr.latest_charging_plateau.unwrap();
            assert!(p.has_bus_current && p.mono_ms < 68_000);
            assert!((p.ocv_v - 12.2775).abs() < 0.015);
            assert!(tr.departed_charging_plateau(68_100).has_bus_current);
        }
        {
            let tr = run_gradual_ripple(68_200, false);
            let p = tr.latest_charging_plateau.unwrap();
            let fp = tr.latest_float_plateau.unwrap();
            assert!(p.has_bus_current && fp.has_bus_current);
            assert!(p.mono_ms < 68_000 && fp.mono_ms < 68_000);
            assert!(p.ocv_v - 12.2675 > 0.015 + V_EPS && p.ocv_v - 12.2675 < 0.030 - V_EPS);
            assert!((tr.idle_ocv_v - 12.2675).abs() < 0.015);
            assert!(!tr.departed_charging_plateau(68_200).has_bus_current);
        }
        {
            let tr = run_gradual_ripple(85_000, false);
            assert_eq!(tr.snapshot().tether_state, TetherState::Connected);
            run_gradual_ripple(85_000, true);
        }

        // First-frame and sustained INA219 overflow on loaded rapid replug (B1): provisional
        // suspicion vetoes motion and operator disconnect immediately on frame 1 (across normal,
        // standby-wake, Full auto-detach, and post-motion baselines), keeps ChargerAttached
        // gated on valid current, and rejects quiet unplug / pure-IR negative controls.
        for (case, miss_ms, click_delay_ms) in [
            ("up20", 50u64, 3_000u64),
            ("up20", 250, 4_000),
            ("up20", 11_000, 4_000),
            ("up30", 500, 4_000),
            ("standby", 500, 4_000),
            ("full", 250, 25_000),
            ("unplug_control", 250, 4_000),
            ("ir_control", 250, 4_000),
            ("ir_high_base_control", 250, 4_000),
        ] {
            let mut tr = PowerTracker::new(None);
            let (first, settled, batt, loaded, back) = match case {
                "up30" => (12.15, 12.18, 11.91, 0.55, 12.13),
                "standby" | "full" => (12.26, 12.26, 12.07, 0.59, 12.20),
                "ir_high_base_control" => (12.15, 12.15, 12.00, 0.62, 12.06),
                _ => (12.13, 12.15, 11.92, 0.51, 12.11),
            };
            let standby = case == "standby" || case == "full";
            let control = case.ends_with("control");
            let wake = if case == "full" {
                980_050u64
            } else if standby {
                680_050
            } else {
                70_000
            };
            let click = if standby {
                wake - 50 + click_delay_ms
            } else {
                wake + click_delay_ms
            };
            let ret = click + 1_000;
            let mut permitted = 0usize;
            for t in (0u64..=ret + miss_ms + 7_000).step_by(50) {
                let (v, a) = match t {
                    _ if standby && t <= 360_000 => (12.23, Some(0.46)),
                    _ if standby && t < wake => (12.26, Some(0.35)),
                    _ if t < 10_000 => (12.42, Some(0.35)),
                    _ if t < 11_000 => (first, None),
                    _ if t < 70_000 => (settled, Some(0.35)),
                    _ if t < ret => (batt, Some(loaded)),
                    _ if case == "ir_control" => {
                        (batt + 0.04, (t >= ret + miss_ms).then_some(loaded - 0.16))
                    }
                    _ if case == "ir_high_base_control" => {
                        (back, (t >= ret + miss_ms).then_some(loaded - 0.24))
                    }
                    _ if control => (batt, (t >= ret + miss_ms).then_some(loaded)),
                    _ => (back, (t >= ret + miss_ms).then_some(loaded)),
                };
                tr.set_low_power_standby(standby && t > 360_000 && t < wake, t);
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                if t == click {
                    assert!(
                        tr.operator_disconnect_block_reason_at(t).is_none(),
                        "b1_{case}_{miss_ms}: expected valid disconnect clear"
                    );
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + t / 1000);
                    assert!(tr.motion_block_reason_at(t).is_none());
                    if case == "standby" {
                        // Genuine standby-wake unplug (12.07 @ 0.59 A, OCV 12.2175 >= 12.2075)
                        // must keep the measured 12.3475 V standby charging plateau intact.
                        assert_eq!(tr.last_charging_current_loss_ms, None);
                        let prior = tr.prior_charge_plateau.unwrap();
                        assert!(prior.has_bus_current);
                        assert!((prior.ocv_v - 12.3475).abs() < 0.005);
                    }
                }
                if t >= ret {
                    if control {
                        if tr.motion_block_reason_at(t).is_none() {
                            permitted += 1;
                        }
                    } else {
                        assert!(
                            tr.motion_block_reason_at(t).is_some(),
                            "b1_{case}_{miss_ms}: permitted motion at t={t}ms (dt={}ms)",
                            t - ret
                        );
                        assert!(
                            tr.operator_disconnect_block_reason_at(t).is_some(),
                            "b1_{case}_{miss_ms}: permitted disconnect at t={t}ms"
                        );
                        if t < ret + miss_ms {
                            assert!(
                                !tr.snapshot().state.is_on_charger(),
                                "b1_{case}_{miss_ms}: must not commit Charging during missing current"
                            );
                        }
                    }
                }
            }
            if control {
                assert_eq!(
                    permitted,
                    (miss_ms / 50 + 141) as usize,
                    "b1_{case}_{miss_ms}"
                );
            } else {
                assert_eq!(
                    tr.snapshot().tether_state,
                    TetherState::Connected,
                    "b1_{case}_{miss_ms}"
                );
            }
        }
        // Post-motion baseline (`pre_motion_baseline`) first-frame overflow replug after >30 s
        // of driving ages out `idle_history` so only `pre_motion_baseline` remains:
        {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..=115_000).step_by(50) {
                let moving = (74_500..106_500).contains(&t);
                let (v, a) = match t {
                    0..10_000 => (12.42, Some(0.35)),
                    10_000..11_000 => (12.13, None),
                    11_000..70_000 => (12.15, Some(0.35)),
                    70_000..74_500 => (11.92, Some(0.51)),
                    74_500..106_500 => (11.70, Some(1.40)),
                    106_500..107_000 => (12.11, None),
                    _ => (12.11, Some(0.51)),
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, !moving, a, a.map(|x| x * v));
                if t == 74_000 {
                    assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 74);
                }
                if t >= 106_500 {
                    assert!(
                        tr.motion_block_reason_at(t).is_some(),
                        "b1_post_motion_overflow permitted motion at t={t}ms"
                    );
                }
            }
            assert_eq!(tr.snapshot().tether_state, TetherState::Connected);
        }

        // Loaded float below 12.12 V raw (B2): synchronized OCV still inside the measured float
        // band must invalidate or lower the elevated replug reference without perturbing clean
        // unplug drops below the float floor or standby-wake unplug candidates.
        for (
            case,
            pre_v,
            pre_i,
            tail_v,
            tail_i,
            low_v,
            back_v,
            loaded_i,
            hold_ms,
            tail_ms,
            ovf,
            click,
        ) in [
            (
                "near", 12.12, 0.59, 12.11, 0.39, 11.88, 12.06, 0.59, 1_500u64, 5_000u64, true,
                74_000u64,
            ),
            (
                "standby", 12.12, 0.59, 12.10, 0.43, 11.88, 12.06, 0.59, 1_500, 5_000, true, 74_000,
            ),
            (
                "manual", 12.12, 0.59, 12.10, 0.43, 11.88, 12.06, 0.59, 1_500, 5_000, true, 73_000,
            ),
            (
                "same", 12.15, 0.51, 12.11, 0.51, 11.92, 12.11, 0.51, 1_500, 5_000, true, 74_000,
            ),
            (
                "samestep", 12.15, 0.51, 12.11, 0.51, 11.92, 12.11, 0.51, 10_000, 30_000, true,
                74_000,
            ),
            (
                "sameup", 12.15, 0.51, 12.06, 0.71, 11.88, 12.06, 0.71, 1_500, 5_000, true, 74_000,
            ),
            (
                "sameshort",
                12.15,
                0.51,
                12.11,
                0.51,
                11.92,
                12.11,
                0.51,
                1_500,
                500,
                true,
                74_000,
            ),
            (
                "nooverflow",
                12.15,
                0.51,
                12.11,
                0.51,
                11.92,
                12.11,
                0.51,
                1_500,
                5_000,
                false,
                74_000,
            ),
            (
                "high_prev_ema",
                12.26,
                0.35,
                12.06,
                0.71,
                11.88,
                12.06,
                0.71,
                1_500,
                5_000,
                false,
                74_000,
            ),
            (
                "samenoreturn",
                12.15,
                0.51,
                12.11,
                0.51,
                11.92,
                11.92,
                0.51,
                1_500,
                5_000,
                true,
                74_000,
            ),
        ] {
            let mut tr = PowerTracker::new(None);
            let ret = click + 1_000;
            let start = 70_000 - tail_ms;
            let use_sb = case == "standby";
            let mut permitted = 0usize;
            for t in (0u64..=ret + 10_000).step_by(50) {
                let (v, a) = if t < start - hold_ms - 1_000 {
                    (12.42, Some(0.35))
                } else if t < start - hold_ms {
                    (pre_v, (!ovf).then_some(0.35))
                } else if t < start {
                    (pre_v, Some(pre_i))
                } else if t < 70_000 {
                    (tail_v, Some(tail_i))
                } else if t < ret {
                    (low_v, Some(loaded_i))
                } else {
                    (back_v, Some(loaded_i))
                };
                tr.set_low_power_standby(use_sb && (10_000..70_000).contains(&t), t);
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                if (start..70_000).contains(&t) {
                    assert!(
                        tr.snapshot().state.is_on_charger()
                            && tr.motion_block_reason_at(t).is_some()
                            && tr.operator_disconnect_block_reason_at(t).is_some(),
                        "b2_{case}: must remain latched on charger during loaded float at t={t}ms"
                    );
                }
                if t == click {
                    assert!(
                        tr.operator_disconnect_block_reason_at(t).is_none(),
                        "b2_{case}: expected Confirm Unplugged to succeed"
                    );
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + t / 1000);
                    assert!(tr.motion_block_reason_at(t).is_none(), "b2_{case}");
                }
                if t >= ret && tr.motion_block_reason_at(t).is_none() {
                    permitted += 1;
                }
            }
            if case.ends_with("noreturn") {
                assert_eq!(permitted, 201, "b2_{case}");
            } else {
                assert_eq!(
                    permitted, 0,
                    "b2_{case}: replug permitted {permitted} frames"
                );
                assert_eq!(
                    tr.snapshot().tether_state,
                    TetherState::Connected,
                    "b2_{case}"
                );
            }
        }
        // Clean unplug straight below the measured float floor must never mark the departed
        // measured charging plateau stale (preserves `has_bus_current == true`).
        {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..=74_000).step_by(50) {
                let (v, a) = match t {
                    0..20_000 => (12.42, 0.35),
                    20_000..70_000 => (12.15, 0.35),
                    _ => (11.91, 0.59),
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
                if (70_000..=73_000).contains(&t) {
                    assert!(
                        tr.departed_charging_plateau(t).has_bus_current,
                        "clean sub-floor unplug must not stale charging plateau at t={t}ms"
                    );
                }
            }
            assert!(tr.operator_disconnect_block_reason_at(74_000).is_none());
            tr.set_tether_state(TetherState::Disconnected, "operator", 74_000, unix0 + 74);
            assert!(tr.prior_charge_plateau.unwrap().has_bus_current);
        }

        // Followup-8 B1 (added load + mixed-load baseline during overflowed replug), B2 (high
        // prior raw voltage + short/periodic loaded float + quantized tolerance + cap lifecycle),
        // B3 (provisional suspicion releases on disproving fresh current without false latch),
        // and S1 boundary guards:
        for (typ, click, missing_ms, tail_ms) in [
            ("up", 73_000u64, 50u64, 0u64),
            ("up", 73_000, 250, 0),
            ("up", 74_000, 11_000, 0),
            ("sb", 684_000, 500, 0),
            ("full", 1_005_000, 250, 0),
            ("mixed", 74_000, 250, 0),
            ("high", 74_000, 0, 500),
            ("high", 73_000, 0, 500),
            ("high_quant", 74_000, 0, 500),
            ("highperiodic", 74_000, 0, 30_000),
            ("highoff", 74_000, 0, 500),
            ("irstep", 74_000, 250, 0),
            ("irexact", 74_000, 250, 0),
            ("irfresh", 74_000, 0, 0),
        ] {
            let mut tr = PowerTracker::new(None);
            let ret = click + 1_000;
            let sb = matches!(typ, "sb" | "full");
            let high = typ.starts_with("high");
            let off = typ.ends_with("off") || typ.starts_with("ir");
            let wake = if typ == "full" {
                980_050u64
            } else if sb {
                680_050
            } else {
                70_000
            };
            let start = wake - tail_ms;
            let mut permits = 0usize;
            let mut clears = 0usize;
            let mut attaches = 0usize;
            let mut late_blocks = 0usize;
            for t in (0u64..=ret + 10_000u64.max(missing_ms + 7_000)).step_by(50) {
                let (v, ma, ovf) = match t {
                    _ if sb && t <= 360_000 => (1223, 460, false),
                    _ if sb && t < wake => (1226, 350, false),
                    _ if sb && t < ret => (1207, 590, false),
                    _ if sb => (1216, 750, t < ret + missing_ms),
                    _ if high && t < start - 2_500 => (1242, 350, false),
                    _ if high && t < start - 1_500 => (1215, 790, true),
                    _ if high && t < start => (1226, 350, false),
                    _ if high && t < wake => {
                        (1206, 710, typ == "highperiodic" && t.is_multiple_of(2_000))
                    }
                    _ if high && (t < ret || off) => (1188, 710, false),
                    _ if typ == "high_quant" => (1204, 710, false),
                    _ if high => (1206, 710, false),
                    _ if t < 10_000 => (1242, 350, false),
                    _ if t < 11_000 => (if typ == "mixed" { 1215 } else { 1213 }, 350, true),
                    _ if t < 70_000 => (if typ == "mixed" { 1218 } else { 1215 }, 350, false),
                    _ if typ == "mixed" && (71_600..72_300).contains(&t) => (1195, 390, false),
                    _ if typ == "mixed" && t < ret => (1191, 550, false),
                    _ if typ == "mixed" => (1213, 550, t < ret + missing_ms),
                    _ if typ.starts_with("ir") && t < ret => (1195, 710, false),
                    _ if typ == "irstep" || typ == "irfresh" => (1204, 360, t < ret + missing_ms),
                    _ if typ == "irexact" => (1204, 350, t < ret + missing_ms),
                    _ if t < ret => (1192, 350, false),
                    _ => (1211, 510, t < ret + missing_ms),
                };
                let v = v as f64 / 100.0;
                let a = (!ovf).then_some(ma as f64 / 1000.0);
                tr.set_low_power_standby(sb && t > 360_000 && t < wake, t);
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                if (start..wake).contains(&t) && high {
                    assert!(
                        tr.snapshot().state.is_on_charger()
                            && tr.motion_block_reason_at(t).is_some()
                            && tr.operator_disconnect_block_reason_at(t).is_some(),
                        "f8_{typ}: premature detach at t={t}ms"
                    );
                }
                if t == click {
                    assert!(
                        tr.operator_disconnect_block_reason_at(t).is_none(),
                        "f8_{typ}: expected valid clear at t={t}ms"
                    );
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + t / 1000);
                    assert!(tr.motion_block_reason_at(t).is_none(), "f8_{typ}");
                }
                if t >= ret {
                    if tr.motion_block_reason_at(t).is_none() {
                        permits += 1;
                    } else if t >= ret + missing_ms {
                        late_blocks += 1;
                    }
                    if tr.operator_disconnect_block_reason_at(t).is_none() {
                        clears += 1;
                    }
                    if tr.snapshot().state.is_on_charger() {
                        attaches += 1;
                    }
                }
            }
            if off {
                assert_eq!(
                    (attaches, late_blocks),
                    (0, 0),
                    "f8_{typ}: false attach/block after recovery (end={:?}, permits={permits})",
                    tr.snapshot().state
                );
            } else {
                assert_eq!(
                    (permits, clears),
                    (0, 0),
                    "f8_{typ}: unsafe authorization (end={:?})",
                    tr.snapshot().state
                );
                assert_eq!(
                    tr.snapshot().tether_state,
                    TetherState::Connected,
                    "f8_{typ}"
                );
            }
        }

        // Direct boundary assertions for provisional overflow replug, stale OCV cap lifecycle,
        // and steady loaded-float wake/floor/equal-vs-upward guards (S1):
        {
            let mut tr = PowerTracker::new(None);
            tr.prior_charge_plateau = Some(ChargePlateau {
                ema_v: 12.15,
                ocv_v: 12.2375,
                has_bus_current: true,
                mono_ms: 5_000,
            });
            assert!(tr.matches_provisional_overflow_replug(12.11, 11.92, true, 605_000));
            assert!(!tr.matches_provisional_overflow_replug(12.11, 11.92, true, 605_001));
            assert!(!tr.matches_provisional_overflow_replug(12.11, 11.92, false, 5_400));
            assert!(tr.matches_provisional_overflow_replug(11.995, 11.92, true, 5_400));
            assert!(!tr.matches_provisional_overflow_replug(11.994, 11.92, true, 5_400));
        }
        // Stale OCV cap clears on valid replacement (>= 300 ms) and on reset_cycle():
        {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..=70_000).step_by(50) {
                let (v, a) = match t {
                    0..67_000 => (12.42, Some(0.35)),
                    67_000..68_000 => (12.15, None),
                    68_000..69_500 => (12.26, Some(0.35)),
                    _ => (12.06, Some(0.71)),
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            }
            assert!(tr.stale_replug_ocv_cap_v.is_some());
            // Settled 1 Hz replacement clears the cap once a fresh valid plateau records:
            for t in (70_050u64..=75_000).step_by(50) {
                tr.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    12.06,
                    true,
                    Some(0.71),
                    Some(12.06 * 0.71),
                );
            }
            assert_eq!(tr.stale_replug_ocv_cap_v, None);
            // Re-arm cap via a lower valid sub-float sample, then verify reset_cycle clears it:
            tr.observe_with_bus(
                75_050,
                unix0 + 75,
                12.06,
                true,
                Some(0.60),
                Some(12.06 * 0.60),
            );
            assert!(tr.stale_replug_ocv_cap_v.is_some());
            tr.reset_cycle(75_100, 12.06);
            assert_eq!(tr.stale_replug_ocv_cap_v, None);
        }
        // Equal vs higher loaded-float recovery after overflow (S1):
        for higher in [false, true] {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..=70_000).step_by(50) {
                let (v, a) = match t {
                    0..10_000 => (12.42, Some(0.35)),
                    10_000..20_000 => (12.15, Some(0.51)),
                    20_000..50_000 => (12.06, Some(0.71)),
                    50_000 => (12.06, None),
                    _ => (12.06, Some(if higher { 0.79 } else { 0.71 })),
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                if t == 49_950 {
                    let r = tr.departed_charging_plateau(t);
                    assert!(r.has_bus_current && (r.ocv_v - 12.2375).abs() < 1e-4);
                }
                if t == 50_000 {
                    assert!(!tr.departed_charging_plateau(t).has_bus_current);
                }
            }
            let r = tr.departed_charging_plateau(70_000);
            assert_eq!(
                r.has_bus_current, !higher,
                "loaded recovery higher={higher}"
            );
            assert!((tr.latest_charging_plateau.unwrap().ocv_v - 12.2375).abs() < 1e-4);
        }
        // Corroborated standby wake must never lower latest_charging_plateau on 1 Hz steady tick:
        {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..=684_000).step_by(50) {
                let (v, i) = match t {
                    0..=360_000 => (12.23, 0.46),
                    360_001..=680_000 => (12.26, 0.35),
                    _ => (12.07, 0.59),
                };
                tr.set_low_power_standby(t > 360_000 && t <= 680_000, t);
                if t == 684_000 {
                    tr.pending_transition = None;
                }
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(i), Some(v * i));
            }
            assert!(matches!(
                tr.standby_wake,
                Some(StandbyWakeState::Corroborated { .. })
            ));
            assert!((tr.latest_charging_plateau.unwrap().ocv_v - 12.3475).abs() < 0.001);
        }
        // Sub-floor steady 1 Hz window (below float_charge_min_ocv_v) must not lower plateau:
        {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..=74_000).step_by(50) {
                let (v, i) = match t {
                    0..20_000 => (12.42, 0.35),
                    20_000..70_000 => (12.15, 0.35),
                    _ => (11.91, 0.59),
                };
                if t == 74_000 {
                    tr.pending_transition = None;
                }
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(i), Some(v * i));
            }
            assert!((tr.latest_charging_plateau.unwrap().ocv_v - 12.2375).abs() < 0.001);
        }
    }

    #[test]
    fn recovered_overflow_preserves_provisional_replug_settling_and_commit_guards() {
        let unix0 = 1_798_165_876u64;
        // Followup-9 B1 (provisional suspicion retained while recovering charger settles with
        // >= +40 mV OCV hysteresis), B2 (1- or 2-frame valid current after overflow still lowers
        // stale replug cap), B3 (sustained 5–60 s overflow cannot commit raw plateau-return or
        // slope ChargerAttached without corroboration on current-equipped trackers), and S1:
        for (case, click, miss_ms, hold_ms) in [
            ("same", 74_000u64, 250u64, 250u64),
            ("same", 74_000, 250, 50),
            ("edge", 74_000, 250, 250),
            ("curr", 74_000, 250, 250),
            ("up", 74_000, 250, 250),
            ("standby", 684_000, 250, 250),
            ("full", 1_005_000, 250, 250),
            ("tail", 74_000, 100, 500),
            ("tail", 74_000, 50, 500),
            ("tail", 73_000, 100, 500),
            ("tailperiod", 74_000, 100, 30_000),
            ("tailsparse", 74_000, 100, 500),
            ("tailoff", 74_000, 100, 500),
            ("ir", 74_000, 5_050, 0),
            ("ir", 74_000, 11_000, 0),
            ("ir", 74_000, 60_000, 0),
            ("irnear", 74_000, 11_000, 0),
            ("irplug", 74_000, 11_000, 0),
            ("irplug2", 74_000, 11_000, 0),
        ] {
            let mut tr = PowerTracker::new(None);
            let sb = matches!(case, "standby" | "full");
            let wake = if case == "full" {
                980_050u64
            } else if sb {
                680_050
            } else {
                70_000
            };
            let ret = click + 1_000;
            let ir = case.starts_with("ir");
            let tail = case.starts_with("tail");
            let parked = matches!(case, "ir" | "irnear" | "tailoff");
            let start = wake - if tail { hold_ms } else { 0 };
            let mut unlocked = 0usize;
            let mut clear = 0usize;
            let mut bad_commit = None;
            let mut late = 0usize;
            let end = ret + if ir { miss_ms + 10_000 } else { 10_000 };
            let mut t = 0u64;
            while t <= end {
                let (v, ma, loss) = match t {
                    _ if ir && t < 62_500 => (1242, 350, false),
                    _ if ir && t < 63_500 => (1215, 350, false),
                    _ if ir && t < 65_000 => (1215, 510, false),
                    _ if ir && t < 70_000 => (1206, 710, false),
                    _ if ir && t < ret => (1195, 710, false),
                    _ if ir && case == "irplug" => (1206, 710, t < ret + miss_ms),
                    _ if ir && case == "irplug2" => (1204, 790, t < ret + miss_ms),
                    _ if ir => (
                        1204,
                        if case == "irnear" { 360 } else { 350 },
                        t < ret + miss_ms,
                    ),
                    _ if tail && t < start - 2_500 => (1242, 350, false),
                    _ if tail && t < start - 1_500 => (1215, 790, true),
                    _ if tail && t < start => (1226, 350, false),
                    _ if tail && t < wake => (
                        1206,
                        710,
                        match case {
                            "tailperiod" => (t - start).is_multiple_of(miss_ms + 50),
                            "tailsparse" => t == start,
                            _ => t + miss_ms < wake,
                        },
                    ),
                    _ if tail && (t < ret || parked) => (1188, 710, false),
                    _ if tail => (1206, 710, false),
                    _ if sb && t <= 360_000 => (1223, 460, false),
                    _ if sb && t < wake => (1226, 350, false),
                    _ if sb && t < ret => (1207, 590, false),
                    _ if sb && t >= ret + miss_ms && t < ret + miss_ms + hold_ms => {
                        (1216, 590, false)
                    }
                    _ if sb => (1220, 590, t < ret + miss_ms),
                    _ if t < 10_000 => (1242, 350, false),
                    _ if t < 11_000 => (1213, 350, true),
                    _ if t < 70_000 => (1215, 350, false),
                    _ if t < ret => (1192, if case == "up" { 350 } else { 510 }, false),
                    _ if t < ret + miss_ms => (1211, 510, true),
                    _ if t < ret + miss_ms + hold_ms => match case {
                        "edge" => (1208, 500, false),
                        "curr" => (1211, 350, false),
                        _ => (1207, 510, false),
                    },
                    _ => (1211, 510, false),
                };
                let v = v as f64 / 100.0;
                let a = (!loss).then_some(ma as f64 / 1000.0);
                tr.set_low_power_standby(sb && t > 360_000 && t < wake, t);
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                if tail && (start..wake).contains(&t) {
                    assert!(
                        tr.snapshot().state.is_on_charger()
                            && tr.motion_block_reason_at(t).is_some()
                            && tr.operator_disconnect_block_reason_at(t).is_some(),
                        "f9_{case}: lost charger at t={t}ms"
                    );
                }
                if t == click {
                    assert!(
                        tr.operator_disconnect_block_reason_at(t).is_none(),
                        "f9_{case}: legitimate click rejected"
                    );
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + t / 1000);
                    assert!(tr.motion_block_reason_at(t).is_none(), "f9_{case}");
                }
                if t >= ret {
                    if tr.motion_block_reason_at(t).is_none() {
                        unlocked += 1;
                    } else if t >= ret + miss_ms {
                        late += 1;
                    }
                    if tr.operator_disconnect_block_reason_at(t).is_none() {
                        clear += 1;
                    }
                    if tr.snapshot().state.is_on_charger() && (parked || (ir && t < ret + miss_ms))
                    {
                        bad_commit.get_or_insert(t - ret);
                    }
                }
                t += if case == "tailsparse" && (start..wake).contains(&t) {
                    200.min(wake - t)
                } else {
                    50
                };
            }
            if parked {
                assert!(
                    bad_commit.is_none() && late == 0,
                    "f9_{case}_{miss_ms}: battery lockout bad_commit={bad_commit:?} late={late}"
                );
            } else {
                assert_eq!((unlocked, clear), (0, 0), "f9_{case}_{miss_ms}_{hold_ms}");
                assert_eq!(bad_commit, None, "f9_{case}_{miss_ms}: premature commit");
                assert_eq!(
                    tr.snapshot().tether_state,
                    TetherState::Connected,
                    "f9_{case}_{miss_ms}_{hold_ms}"
                );
            }
        }

        // Direct S1 boundary assertions (no-departure guard, 31 s history rollover recovery via
        // both return-only and full-jump-only, lowest cap across rebound, exact 30 mV tolerance,
        // cap inside raw band, lower prior raw bound winning, and clamped/invalid records keeping
        // the stale cap):
        {
            let tr = PowerTracker::new(None);
            assert!(!tr.matches_provisional_overflow_replug(12.10, 11.91, true, 10_000));
        }
        for full in [false, true] {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..=112_000).step_by(50) {
                let ret_v = if full { 12.02 } else { 12.11 };
                let ret_a = if full { 0.35 } else { 0.51 };
                let (v, a) = match t {
                    0..10_000 => (12.42, Some(0.35)),
                    10_000..70_000 => (if full { 12.26 } else { 12.15 }, Some(0.35)),
                    70_000..75_000 => (if full { 11.81 } else { 11.92 }, Some(ret_a)),
                    _ => (ret_v, (t >= 106_000).then_some(ret_a)),
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                if t == 74_000 {
                    assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 74);
                    assert!(tr.motion_block_reason_at(t).is_none());
                }
                if t >= 75_000 {
                    assert!(
                        tr.motion_block_reason_at(t).is_some()
                            && tr.operator_disconnect_block_reason_at(t).is_some(),
                        "rollover full={full} released at t={t}ms"
                    );
                    if t < 106_000 {
                        assert!(!tr.snapshot().state.is_on_charger());
                    }
                    if t == 106_000 {
                        assert!(
                            tr.attach_suspected_baseline
                                .is_some_and(|s| s.corroborated.is_some())
                        );
                    }
                }
            }
            assert!(tr.snapshot().state.is_on_charger());
        }
        let build_cap_state = |hi: bool, raw: bool| -> PowerTracker {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..70_000).step_by(50) {
                let (v, a) = match t {
                    0..67_000 => (12.42, Some(0.35)),
                    67_000..68_000 => (12.15, None),
                    68_000..69_500 => {
                        if hi {
                            (12.26, Some(0.35))
                        } else {
                            (12.15, Some(0.59))
                        }
                    }
                    _ if raw => (12.15, Some(0.35)),
                    _ if t < 69_750 => (12.06, Some(0.71)),
                    _ => (12.11, Some(0.71)),
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            }
            tr
        };
        {
            let tr = build_cap_state(true, false);
            assert!((tr.stale_replug_ocv_cap_v.unwrap() - 12.2375).abs() < V_EPS);
            let prior = tr.departed_charging_plateau(70_000);
            assert!(
                !prior.has_bus_current
                    && (prior.ema_v - 12.2075).abs() < V_EPS
                    && (prior.ocv_v - prior.ema_v).abs() < V_EPS
            );
        }
        {
            let mut tr = build_cap_state(true, false);
            for t in (70_000u64..=85_000).step_by(50) {
                let v = if t < 75_000 { 11.88 } else { 12.03 };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.71), Some(v * 0.71));
                if t == 74_000 {
                    assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 74);
                }
                if t >= 75_000 {
                    assert!(tr.motion_block_reason_at(t).is_some(), "exact_30mv t={t}");
                }
            }
            assert!(tr.snapshot().state.is_on_charger());
        }
        {
            let tr = build_cap_state(true, true);
            assert!((tr.stale_replug_ocv_cap_v.unwrap() - 12.2375).abs() < V_EPS);
        }
        {
            let tr = build_cap_state(false, false);
            let old = tr.latest_charging_plateau.unwrap();
            let prior = tr.departed_charging_plateau(70_000);
            assert!(old.ema_v < tr.stale_replug_ocv_cap_v.unwrap() - REPLUG_PLATEAU_TOL_V);
            assert!(!prior.has_bus_current && (prior.ema_v - old.ema_v).abs() < V_EPS);
        }
        {
            let mut tr = build_cap_state(true, false);
            let prev = tr.stale_replug_ocv_cap_v.unwrap();
            tr.valid_current_since_ms = Some(70_000);
            tr.record_charging_plateau(ChargePlateau {
                ema_v: 12.22,
                ocv_v: 12.31,
                has_bus_current: true,
                mono_ms: 70_100,
            });
            assert_eq!(
                tr.latest_charging_plateau.unwrap().mono_ms,
                tr.last_charging_current_loss_ms.unwrap()
            );
            assert_eq!(tr.stale_replug_ocv_cap_v, Some(prev));
        }
        {
            let mut tr = build_cap_state(true, false);
            let prev = tr.stale_replug_ocv_cap_v.unwrap();
            tr.record_charging_plateau(ChargePlateau {
                ema_v: 12.21,
                ocv_v: 12.21,
                has_bus_current: false,
                mono_ms: 70_100,
            });
            assert!(!tr.latest_charging_plateau.unwrap().has_bus_current);
            assert_eq!(tr.stale_replug_ocv_cap_v, Some(prev));
        }

        // Followup-10 B1 (mid-overflow voltage sag keeps provisional suspicion alive through
        // unresolved current loss), B2 (synchronized baseline preferred over older mixed-current
        // window), B3 (stale cap lowers against currentless predecessor + 150 mV dual raw/OCV
        // rise fallback when loaded charging interval was wholly currentless), and B4 (40 mV
        // settling hysteresis below 75 mV arming threshold without delaying pure-IR release):
        for (kind, ret, miss, prior_loss, change) in [
            ("sag", 75_000u64, 11_000u64, false, 6_000u64),
            ("sagmanual", 74_000, 11_000, false, 6_000),
            ("sag", 75_000, 36_000, false, 31_000),
            ("sagripple", 75_000, 11_000, false, 6_000),
            ("sagir", 75_000, 11_000, false, 6_000),
            ("sagoff", 75_000, 11_000, false, 6_000),
            ("mixed", 103_000, 250, true, 75_000),
            ("mixedadded", 103_000, 250, true, 75_000),
            ("mixedlight", 103_000, 250, true, 75_000),
            ("mixedir", 103_000, 250, true, 75_000),
            ("cap", 75_000, 0, true, 500),
            ("cap", 75_000, 0, true, 50),
            ("capmanual", 74_000, 0, true, 500),
            ("capquick", 75_000, 0, true, 500),
            ("capperiod", 75_000, 0, true, 30_000),
            ("capraw", 75_000, 0, true, 500),
            ("cap110", 75_000, 0, true, 500),
            ("capoff", 75_000, 0, true, 500),
        ] {
            let mut tr = PowerTracker::new(None);
            let click = if kind.ends_with("manual") {
                73_000
            } else if kind.starts_with("mixed") {
                79_000
            } else {
                74_000
            };
            let off = kind.ends_with("off");
            let ir = kind.ends_with("ir");
            let tail = 70_000 - change.min(70_000);
            let mut unlocked = 0usize;
            let mut clear = 0usize;
            let mut attached = None;
            for t in (0u64..=ret + miss + 10_000).step_by(50) {
                let (v, ma, ovf) = match t {
                    _ if kind.starts_with("cap") && t < tail - 2_000 => (1242, 350, false),
                    _ if kind.starts_with("cap") && t < tail => {
                        (if kind == "capraw" { 1230 } else { 1226 }, 350, prior_loss)
                    }
                    _ if kind.starts_with("cap") && t < 70_000 => (
                        if kind == "capraw" { 1214 } else { 1206 },
                        if kind == "capraw" { 350 } else { 710 },
                        match kind {
                            "capperiod" => (t - tail).is_multiple_of(150),
                            "capquick" => t < 69_900,
                            _ => false,
                        },
                    ),
                    _ if kind == "capraw" => (if t < ret { 1196 } else { 1214 }, 350, false),
                    _ if kind == "cap110" => (if t < ret { 1195 } else { 1206 }, 710, false),
                    _ if kind.starts_with("cap") => {
                        (if t < ret || off { 1188 } else { 1206 }, 710, false)
                    }
                    _ if t < 60_000 => (1242, 350, false),
                    _ if t < 65_000 => (1215, 350, false),
                    _ if t < 70_000 => (
                        if kind == "sagir" { 1206 } else { 1215 },
                        if kind == "sagir" { 710 } else { 350 },
                        false,
                    ),
                    _ if kind.starts_with("sag") && (t < ret || off) => match kind {
                        "sagir" => (1195, 710, false),
                        "sagripple" => (1207, 350, false),
                        _ => (1203, 350, false),
                    },
                    _ if kind.starts_with("sag") && t < ret + change => {
                        (if ir { 1204 } else { 1215 }, 350, true)
                    }
                    _ if kind.starts_with("sag") => match kind {
                        "sagripple" => (1214, 390, t < ret + miss),
                        "sagir" => (1200, 510, t < ret + miss),
                        _ => (1206, 710, t < ret + miss),
                    },
                    _ if t < ret || off => match kind {
                        "mixedir" => (1195, 710, t == change),
                        "mixedlight" => (1192, 510, t == change),
                        _ => (1203, 350, t == change),
                    },
                    _ if kind == "mixedir" => (1204, 350, t < ret + miss),
                    _ if t < ret + miss => (1215, 350, true),
                    _ if t < ret + miss + 250 => match kind {
                        "mixedlight" => (1207, 510, false),
                        "mixedadded" => (1206, 550, false),
                        _ => (1211, 510, false),
                    },
                    _ => (1215, 350, false),
                };
                let v = v as f64 / 100.0;
                let a = (!ovf).then_some(ma as f64 / 1000.0);
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                if kind.starts_with("cap") && t >= tail && t < 70_000 {
                    assert!(
                        tr.snapshot().state.is_on_charger()
                            && tr.motion_block_reason_at(t).is_some()
                            && tr.operator_disconnect_block_reason_at(t).is_some(),
                        "f10_{kind}: premature detach at t={t}ms"
                    );
                }
                if t == click {
                    assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + t / 1000);
                    assert!(tr.motion_block_reason_at(t).is_none());
                }
                if t >= ret {
                    let m = tr.motion_block_reason_at(t).is_none();
                    let c = tr.operator_disconnect_block_reason_at(t).is_none();
                    if m {
                        unlocked += 1;
                    }
                    if c {
                        clear += 1;
                    }
                    if tr.snapshot().state.is_on_charger() {
                        attached.get_or_insert(t);
                    }
                    if off || (ir && t >= ret + miss) {
                        assert!(m && c, "f10_{kind}: battery-only lock at t={t}ms");
                    }
                }
            }
            if off || ir {
                assert!(attached.is_none(), "f10_{kind}: false attach {attached:?}");
            } else {
                assert_eq!((unlocked, clear), (0, 0), "f10_{kind}_{miss}_{change}");
                assert_eq!(tr.snapshot().tether_state, TetherState::Connected);
            }
        }

        // Followup-10 B4 settling hysteresis (60/70/74 mV OCV with 250 ms & 5000 ms overflow)
        // and B3 wholly-currentless loaded float (150 mV dual raw+OCV rise fallback):
        for (case, load_ma, miss_ms) in [
            ("s70", 510i32, 250u64),
            ("s74", 526, 250),
            ("s60", 470, 250),
            ("s70hold", 510, 5_000),
            ("ir", 350, 250),
            ("no_current", 0, 500),
            ("high_currentless", 0, 500),
            ("high_corrected", 0, 500),
            ("noreturn", 0, 500),
        ] {
            let mut tr = PowerTracker::new(None);
            let ret = 80_000u64;
            let mut drive = 0usize;
            let mut confirm = 0usize;
            for t in (0u64..=90_000).step_by(50) {
                let (v, ma, ovf) = match t {
                    _ if !case.starts_with('s') && case != "ir" => match t {
                        _ if t < 67_500 => (1242, 350, false),
                        _ if t < 69_500 => (1226, 350, case != "no_current"),
                        _ if t < 70_000 => (1206, 710, case != "high_corrected" || t < 69_950),
                        _ if t < ret || case == "noreturn" => (1188, 710, false),
                        _ => (1206, 710, false),
                    },
                    _ if t < 60_000 => (1242, 350, false),
                    _ if t < 70_000 => (1215, 350, false),
                    _ if t < ret => (1195, 710, false),
                    _ if case == "ir" => (1204, 350, t < ret + miss_ms),
                    _ if t < ret + miss_ms => (1215, 350, true),
                    _ if t < ret + miss_ms + 250 => (1207, load_ma, false),
                    _ => (1215, 350, false),
                };
                let v = v as f64 / 100.0;
                let a = (!ovf).then_some(ma as f64 / 1000.0);
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                if t == 79_000 {
                    assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 79);
                    assert!(tr.motion_block_reason_at(t).is_none());
                }
                if t >= ret {
                    let allowed = tr.motion_block_reason_at(t).is_none();
                    let clear = tr.operator_disconnect_block_reason_at(t).is_none();
                    if allowed {
                        drive += 1;
                    }
                    if clear {
                        confirm += 1;
                    }
                    if case == "noreturn" || (case == "ir" && t >= ret + miss_ms) {
                        assert!(allowed && clear, "f10_extra_{case}: blocked at t={t}ms");
                    }
                }
            }
            if case != "noreturn" && case != "ir" {
                assert_eq!((drive, confirm), (0, 0), "f10_extra_{case}");
                assert_eq!(tr.snapshot().tether_state, TetherState::Connected);
            } else {
                assert!(!tr.snapshot().state.is_on_charger(), "f10_extra_{case}");
            }
        }

        // Direct S1 boundary assertions for retention expiry/epsilon/threshold/non-promotion,
        // sparse 2-sample measured plateau gate, legacy currentless commit, corroborated-then-
        // missing commit, independent synced slope after settling, single-pair non-fresh gating,
        // and non-provisional slope attach:
        let settled_probe = |rise: f64, base_has_cur: bool, age: u64| -> Option<SuspectedAttach> {
            let mut tr = PowerTracker::new(None);
            tr.observe_with_bus(
                0,
                unix0,
                12.03 + rise,
                true,
                Some(0.35),
                Some((12.03 + rise) * 0.35),
            );
            tr.prior_charge_plateau = Some(ChargePlateau {
                ema_v: 12.15,
                ocv_v: 12.2375,
                mono_ms: 0,
                has_bus_current: true,
            });
            tr.attach_suspected_baseline = Some(SuspectedAttach {
                base_v: 12.03,
                base_ocv: 12.1175,
                settled_base: None,
                base_has_cur,
                p2_mono_ms: 1_000,
                from_plateau: true,
                corroborated: None,
            });
            tr.find_credible_attach_baseline(age)
        };
        assert!(settled_probe(0.08, true, 600_000).is_some());
        assert!(settled_probe(0.08, true, 600_001).is_none());
        assert!(settled_probe(0.08, false, 5_000).is_none());
        assert!(
            settled_probe(0.08, true, 5_000)
                .unwrap()
                .corroborated
                .is_none()
        );
        assert!(settled_probe(0.03995, true, 5_000).is_some());
        assert!(settled_probe(0.035, true, 5_000).is_none());
        // Mid-overflow sag retention expires cleanly past PRIOR_PLATEAU_WINDOW_MS:
        {
            let mut tr = PowerTracker::new(None);
            tr.observe_with_bus(0, unix0, 12.06, true, None, None);
            tr.prior_charge_plateau = Some(ChargePlateau {
                ema_v: 12.15,
                ocv_v: 12.2375,
                mono_ms: 0,
                has_bus_current: true,
            });
            tr.attach_suspected_baseline = Some(SuspectedAttach {
                base_v: 12.03,
                base_ocv: 12.1175,
                settled_base: None,
                base_has_cur: true,
                p2_mono_ms: 1_000,
                from_plateau: true,
                corroborated: None,
            });
            assert!(tr.find_credible_attach_baseline(600_000).is_some());
            assert!(tr.find_credible_attach_baseline(600_001).is_none());
        }
        // Sparse 2-sample valid current (>= 300 ms span, streak < 3) must not promote measured
        // replacement before `has_fresh_bus_current()`:
        {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..69_000).step_by(50) {
                let (v, a) = if t < 67_000 {
                    (12.42, Some(0.35))
                } else {
                    (12.26, None)
                };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            }
            for t in [69_000u64, 69_400] {
                tr.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    12.26,
                    true,
                    Some(0.35),
                    Some(12.26 * 0.35),
                );
                assert!(!tr.has_fresh_bus_current());
                assert!(!tr.latest_charging_plateau.unwrap().has_bus_current);
            }
        }
        let run_commit_probe = |kind: &str| -> PowerTracker {
            let mut tr = PowerTracker::new(None);
            let stop = match kind {
                "settle" => 129_000u64,
                "pair" => 86_000,
                _ => 85_000,
            };
            for t in (0u64..=stop).step_by(50) {
                let (v, a) = match t {
                    _ if kind == "pair" && t < 62_500 => (12.42, Some(0.35)),
                    _ if kind == "pair" && t < 63_500 => (12.15, Some(0.35)),
                    _ if kind == "pair" && t < 65_000 => (12.15, Some(0.51)),
                    _ if t < 60_000 => (12.42, Some(0.35)),
                    _ if t < 65_000 => (12.15, Some(0.35)),
                    _ if kind == "pair" && t < 70_000 => (12.06, Some(0.71)),
                    _ if t < 70_000 => (12.15, Some(0.35)),
                    _ if kind == "pair" && t < 75_000 => (11.95, Some(0.71)),
                    _ if t < 75_000 => (12.03, Some(0.35)),
                    _ if kind == "pair" => (12.04, (t == 86_000).then_some(0.66)),
                    _ if kind == "corr" && t == 75_000 => (12.15, Some(0.35)),
                    _ if kind == "settle" && t >= 75_500 => (12.11, Some(0.35)),
                    _ => (12.15, None),
                };
                let eff_a = if kind == "legacy" { None } else { a };
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, eff_a, eff_a.map(|x| x * v));
                if t == 74_000 {
                    assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 74);
                    assert!(tr.motion_block_reason_at(t).is_none());
                }
            }
            tr
        };
        assert!(run_commit_probe("legacy").snapshot().state.is_on_charger());
        assert!(run_commit_probe("corr").snapshot().state.is_on_charger());
        assert!(run_commit_probe("settle").snapshot().state.is_on_charger());
        {
            let tr = run_commit_probe("pair");
            assert!(tr.last_frame_current_a.is_some() && !tr.has_fresh_bus_current());
            assert!(
                tr.attach_suspected_baseline
                    .is_some_and(|s| s.corroborated.is_none())
            );
            assert!(!tr.has_pending_attach());
        }
        // Non-provisional slope attach with missing current still commits when no provisional
        // suspicion is active:
        {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..=60_000).step_by(50) {
                let v = 11.30 + t as f64 * 0.08 / 60_000.0;
                let a = (t < 30_000).then_some(0.35);
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            }
            assert!(tr.snapshot().state.is_on_charger());
        }
    }

    #[test]
    fn recovered_overflow_preserves_monotonic_upgrades_corroborated_sag_wake_and_medium_guards() {
        let unix0 = 1_798_165_876u64;
        // B1 (float validity upgrade & peak wiggle must never raise an established measured
        // replug plateau), B2 (one valid current frame during saturation must not defeat
        // prolonged sag retention), B3 (wheel movement clears Corroborated wake and sparse
        // 2.2 s valid-current gap invalidates before overwriting `last_valid_current_ms`),
        // N1 (`slow_cv_trigger` gated against uncorroborated provisional overflow), N2
        // (frame-1 pure-IR release after telemetry gap or wheel motion), and standby entry
        // timestamp rejecting a 50 ms standby blip:
        for name in [
            "recovery",
            "recovery2",
            "higher",
            "same",
            "one",
            "slow",
            "irgap",
            "irmove",
            "settle",
            "settle_auto",
            "sparse",
            "stale",
            "stale2",
            "short",
        ] {
            let mut tr = PowerTracker::new(None);
            let mut ret = 75_000u64;
            let mut click_at = 74_000u64;
            for t in (0u64..=705_000).step_by(50) {
                let mut idle = true;
                let mut standby = false;
                let (v, i) = match name {
                    "one" => match t {
                        0..60_000 => (12.42, 0.35),
                        60_000..70_000 => (12.15, 0.35),
                        70_000..75_000 => (12.03, 0.35),
                        75_000..75_500 => (12.15, if t == 75_450 { 0.35 } else { 0.0 }),
                        75_500..78_000 => (12.06, 0.0),
                        _ => (12.06, 0.71),
                    },
                    "recovery" | "recovery2" => match t {
                        0..60_000 => (12.42, 0.35),
                        60_000..65_000 => (12.15, 0.35),
                        65_000..66_000 => (12.13, 0.0),
                        66_000..70_000 => (if name == "recovery" { 12.15 } else { 12.13 }, 0.59),
                        70_000..75_000 => (11.91, 0.59),
                        _ => (12.09, 0.59),
                    },
                    "higher" | "same" => match t {
                        0..10_000 => (11.75, 0.35),
                        10_000..65_000 => (12.15, 0.35),
                        65_000 => (12.15, 0.0),
                        65_050..70_000 => (12.15, if name == "higher" { 0.59 } else { 0.35 }),
                        70_000..75_000 => (11.91, 0.59),
                        _ => (12.09, 0.59),
                    },
                    "slow" | "irgap" | "irmove" => {
                        ret = match name {
                            "slow" => 400_000,
                            "irgap" => 83_000,
                            _ => 114_000,
                        };
                        if name == "irgap" && (80_000..ret).contains(&t) {
                            continue;
                        }
                        if name == "irmove" && (80_000..ret).contains(&t) {
                            idle = false;
                        }
                        match t {
                            0..62_500 => (12.42, 0.35),
                            62_500..63_500 => (12.15, 0.35),
                            63_500..65_000 => (12.15, 0.51),
                            65_000..70_000 => (12.06, 0.71),
                            _ if t < ret => (11.95, 0.71),
                            _ if t < ret + if name == "slow" { 15_000 } else { 500 } => {
                                (12.04, 0.0)
                            }
                            _ => (12.04, 0.35),
                        }
                    }
                    _ => {
                        ret = 680_050;
                        click_at = if name == "settle_auto" {
                            u64::MAX
                        } else {
                            688_000
                        };
                        standby =
                            t >= if name == "short" { 680_000 } else { 360_050 } && t <= 680_000;
                        if matches!(name, "settle" | "settle_auto") && t == 681_050 {
                            idle = false;
                        }
                        if name == "sparse" && (681_800..683_250).contains(&t) {
                            continue;
                        }
                        match t {
                            0..=360_000 => (12.23, 0.46),
                            360_050..=680_000 => (12.26, 0.35),
                            681_100..681_300 if matches!(name, "settle" | "settle_auto") => {
                                (12.20, 0.59)
                            }
                            681_100..683_100 if matches!(name, "stale" | "sparse") => (12.07, 0.0),
                            681_100..683_150 if name == "stale2" => (12.07, 0.0),
                            _ => (12.07, 0.59),
                        }
                    }
                };
                tr.set_low_power_standby(standby, t);
                let a = (i > 0.0).then_some(i);
                let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, idle, a, a.map(|x| x * v));
                if t == click_at {
                    if matches!(name, "settle" | "sparse" | "stale" | "stale2" | "short") {
                        assert!(
                            tr.operator_disconnect_block_reason_at(t).is_some(),
                            "{name}: invalidated wake must reject operator clear at t={t}ms"
                        );
                    } else {
                        assert!(
                            tr.operator_disconnect_block_reason_at(t).is_none(),
                            "{name}: expected legitimate clear at t={t}ms"
                        );
                        tr.set_tether_state(
                            TetherState::Disconnected,
                            "operator",
                            t,
                            unix0 + t / 1000,
                        );
                        assert!(tr.motion_block_reason_at(t).is_none(), "{name}");
                    }
                }
                match name {
                    "recovery" | "recovery2" | "higher" | "same" | "one" if t >= ret => {
                        assert!(
                            tr.motion_block_reason_at(t).is_some()
                                && tr.operator_disconnect_block_reason_at(t).is_some(),
                            "{name}: replug authorized at t={t}ms"
                        );
                    }
                    "slow" | "irgap" | "irmove" if t >= ret => {
                        assert!(
                            !tr.snapshot().state.is_on_charger(),
                            "{name}: false ChargerAttached at t={t}ms"
                        );
                        let miss = if name == "slow" { 15_000 } else { 500 };
                        if t >= ret + miss {
                            assert!(
                                tr.motion_block_reason_at(t).is_none()
                                    && tr.operator_disconnect_block_reason_at(t).is_none(),
                                "{name}: delayed pure-IR release at t={t}ms (dt={}ms)",
                                t - (ret + miss)
                            );
                        }
                    }
                    "settle" | "settle_auto" | "sparse" | "stale" | "stale2" | "short"
                        if t >= ret =>
                    {
                        assert!(
                            !evs.iter()
                                .any(|e| e.kind == PowerEventKind::ChargerDetached),
                            "{name}: unexpected ChargerDetached at t={t}ms"
                        );
                        assert!(
                            tr.snapshot().state.is_on_charger()
                                && tr.motion_block_reason_at(t).is_some()
                                && tr.operator_disconnect_block_reason_at(t).is_some(),
                            "{name}: lost charger lock at t={t}ms"
                        );
                    }
                    _ => {}
                }
                if t >= ret + 22_000 {
                    break;
                }
            }
            if matches!(name, "recovery" | "recovery2" | "higher" | "same" | "one") {
                assert_eq!(tr.snapshot().tether_state, TetherState::Connected, "{name}");
            }
        }
    }

    #[test]
    fn post_recovery_plateau_ceiling_partial_sag_and_medium_attach_guards() {
        let unix0 = 1_798_165_876u64;

        // 1. B1 follow-up (uniform REPLUG_PLATEAU_TOL_V upward-OCV guard in
        // `record_charging_plateau`) and B2 follow-up (40 mV non-promoting settling hysteresis for
        // previously corroborated plateau suspicion, with immediate pure-IR release):
        for name in [
            "one70", "sag70", "one60", "sag60", "oneIR", "sagIR", "single", "wiggle", "resolved",
            "near", "tail4", "tail5", "tail9",
        ] {
            let mut tr = PowerTracker::new(None);
            let ret = 75_000u64;
            for t in (0u64..=97_000).step_by(50) {
                let (v, i) = match name {
                    _ if name.starts_with("one") || name.starts_with("sag") => match t {
                        0..60_000 => (12.42, 0.35),
                        60_000..70_000 => (12.15, 0.35),
                        70_000..75_000 => (12.03, 0.35),
                        75_000..75_500 => (
                            12.15,
                            if name.starts_with("one") && t == 75_450 {
                                0.35
                            } else {
                                0.0
                            },
                        ),
                        75_500..78_000 => (12.06, 0.0),
                        _ if name.ends_with("IR") => (12.03, 0.35),
                        78_000..79_500 => (12.06, if name.ends_with("60") { 0.47 } else { 0.51 }),
                        _ => (12.06, 0.71),
                    },
                    "single" | "wiggle" | "resolved" | "near" => match t {
                        0..10_000 => (11.75, 0.35),
                        10_000..65_000 => (12.15, 0.35),
                        65_000 if name != "single" => (12.15, 0.0),
                        65_000..66_000 => (12.15, 0.35),
                        66_000..70_000 => (
                            match name {
                                "resolved" => 12.15,
                                "near" => 12.155,
                                "wiggle" if t % 1_000 >= 400 => 12.15,
                                _ => 12.16,
                            },
                            0.59,
                        ),
                        70_000..75_000 => (11.91, 0.59),
                        _ => (12.09, 0.59),
                    },
                    _ => {
                        let tail_ms =
                            name.strip_prefix("tail").unwrap().parse::<u64>().unwrap() * 100;
                        match t {
                            0..60_000 => (12.42, 0.35),
                            60_000..65_000 => (12.15, 0.35),
                            65_000..66_000 => (12.13, 0.0),
                            _ if t < 66_000 + tail_ms => (12.14, 0.35),
                            _ if t < 70_000 => (12.15, 0.59),
                            _ if t < 75_000 => (11.91, 0.59),
                            _ => (12.09, 0.59),
                        }
                    }
                };
                tr.set_low_power_standby(false, t);
                let a = (i > 0.0).then_some(i);
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                if t == ret - 1_000 {
                    if name == "tail9" {
                        // Conservative lockout when the 1 Hz float window cannot settle after
                        // a mid-window load step before unplug.
                        assert!(
                            tr.operator_disconnect_block_reason_at(t).is_some(),
                            "tail9: expected conservative lockout"
                        );
                        break;
                    }
                    assert!(
                        tr.operator_disconnect_block_reason_at(t).is_none(),
                        "{name}: expected operator clear at t={t}ms"
                    );
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + t / 1000);
                    assert!(tr.motion_block_reason_at(t).is_none(), "{name}");
                }
                if t >= ret {
                    if name.ends_with("IR") {
                        assert!(
                            !tr.snapshot().state.is_on_charger(),
                            "{name}: false ChargerAttached at t={t}ms"
                        );
                        if t >= 78_000 {
                            assert!(
                                tr.motion_block_reason_at(t).is_none()
                                    && tr.operator_disconnect_block_reason_at(t).is_none(),
                                "{name}: delayed pure-IR release at t={t}ms"
                            );
                        } else {
                            assert!(
                                tr.motion_block_reason_at(t).is_some(),
                                "{name}: lost saturation veto at t={t}ms"
                            );
                        }
                    } else {
                        assert!(
                            tr.motion_block_reason_at(t).is_some()
                                && tr.operator_disconnect_block_reason_at(t).is_some(),
                            "{name}: replug authorized at t={t}ms"
                        );
                        if matches!(name, "one70" | "sag70" | "one60" | "sag60") && t < 79_500 {
                            assert!(
                                !tr.snapshot().state.is_on_charger(),
                                "{name}: prematurely committed during partial recovery at t={t}ms"
                            );
                        }
                    }
                }
            }
            if !name.ends_with("IR") && name != "tail9" {
                assert_eq!(tr.snapshot().tether_state, TetherState::Connected, "{name}");
            }
        }

        // 2. B4: temporary or periodic missing current preserves an already-pending `AttachMedium`
        // veto (pausing its confirmation timer instead of clearing it or committing on stale
        // current), while allowing genuine confirmation once fresh current resumes:
        for mode in ["cv", "cv_cycle", "cv_fast_cycle", "float", "float_cycle"] {
            let mut tr = PowerTracker::new(None);
            let is_cv = mode.starts_with("cv");
            let (start_veto, loss, end) = if is_cv {
                (300_000u64, 308_000u64, 355_000u64)
            } else {
                (605_000, 608_000, 655_000)
            };
            let mut attached_at = None;
            for t in (0u64..=end).step_by(50) {
                let v = if is_cv {
                    11.95 + ((t / 50_000).min(5) as f64) * 0.01
                } else {
                    12.20
                };
                let missing = match mode {
                    "cv_fast_cycle" => {
                        (302_000..=308_000).contains(&t) && (t - 302_000) % 2_000 == 0
                    }
                    _ if mode.ends_with("cycle") => t >= loss && (t - loss) % 5_000 == 0,
                    _ => t == loss,
                };
                let a = (!missing).then_some(0.51);
                let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                if evs
                    .iter()
                    .any(|e| e.kind == PowerEventKind::ChargerAttached)
                {
                    assert!(
                        tr.has_fresh_bus_current(),
                        "{mode}: committed AttachMedium without fresh current at t={t}ms"
                    );
                    attached_at.get_or_insert(t);
                }
                if t == 5_000 {
                    assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 5);
                }
                if t >= start_veto {
                    assert!(
                        tr.motion_block_reason_at(t).is_some()
                            && tr.operator_disconnect_block_reason_at(t).is_some(),
                        "{mode}: AttachMedium veto dropped at t={t}ms"
                    );
                }
            }
            let expected_attach = match mode {
                "cv_fast_cycle" => 310_600,
                "float_cycle" => 615_300,
                _ if is_cv => 310_150,
                _ => 615_150,
            };
            assert_eq!(
                attached_at,
                Some(expected_attach),
                "{mode}: unexpected AttachMedium confirmation timestamp"
            );
            assert_eq!(tr.snapshot().tether_state, TetherState::Connected, "{mode}");
        }

        // Physical GPIO disconnect must still clear a preserved `AttachMedium` during missing
        // current:
        {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..=308_050).step_by(50) {
                let v = 11.95 + ((t / 50_000).min(5) as f64) * 0.01;
                let a = (t < 308_000).then_some(0.51);
                if t == 308_050 {
                    tr.set_tether_state(
                        TetherState::Disconnected,
                        "gpio_switch",
                        t,
                        unix0 + t / 1000,
                    );
                }
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                if t == 5_000 {
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 5);
                }
            }
            assert!(!tr.has_pending_attach());
            assert!(tr.motion_block_reason_at(308_050).is_none());
        }

        // 3. Non-blocking medium-history validity: unsynchronized OCV during missing current must
        // not poison `medium_history` on current-equipped trackers and cause a false attach once
        // the earlier valid sample ages out at 15 min:
        {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..=980_000).step_by(50) {
                let (v, i) = if t < 10_000 {
                    (12.04, 0.35)
                } else {
                    (11.95, 0.71)
                };
                let missing = (10_000..40_000).contains(&t);
                let a = (!missing).then_some(i);
                let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                assert!(
                    !evs.iter()
                        .any(|e| e.kind == PowerEventKind::ChargerAttached),
                    "false ChargerAttached from stale medium_history at t={t}ms"
                );
                if t == 5_000 {
                    assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 5);
                }
                if t >= 5_000 {
                    assert!(
                        tr.motion_block_reason_at(t).is_none(),
                        "unexpected motion block at t={t}ms"
                    );
                }
            }
            // `reset_cycle` during missing current must not seed a stale OCV point:
            tr.observe_with_bus(980_050, unix0 + 980, 11.95, true, None, None);
            assert!(!tr.has_fresh_bus_current());
            tr.reset_cycle(980_050, 11.95);
            assert!(tr.medium_history.is_empty());
        }

        // 4. B4 pulse & resync: raw voltage pulses or load steps during missing current must not
        // replace a paused `AttachMedium` with `AttachSlope` (nor open motion on 1-2 frame EMA
        // resync when same-frame OCV still supports the medium predicate):
        for name in [
            "cv_pulse",
            "cv_step",
            "cv_step_short",
            "cv_step_one",
            "cv_step_hold",
            "cv_bump",
            "float_pulse",
            "float_step",
            "float_step_one",
            "float_step_hold",
        ] {
            let mut tr = PowerTracker::new(None);
            let is_float = name.starts_with("float");
            let (start_veto, zero) = if is_float {
                (605_000u64, 608_000u64)
            } else {
                (300_000u64, 308_000u64)
            };
            let span = if name.ends_with("one") {
                50u64
            } else if name.ends_with("short") {
                100
            } else if name.ends_with("bump") {
                500
            } else if name.ends_with("hold") {
                12_000
            } else {
                1_500
            };
            for t in (0u64..=zero + 20_000).step_by(50) {
                let base_v = if is_float {
                    12.20
                } else {
                    11.95 + (t / 50_000).min(5) as f64 * 0.01
                };
                let rise = if t >= zero
                    && (name.contains("step")
                        || (name.contains("pulse") && t < zero + 400)
                        || (name.ends_with("bump") && t < zero + 500))
                {
                    0.06
                } else {
                    0.0
                };
                let v = base_v + rise;
                let i = 0.51 - 4.0 * rise;
                let miss = t >= zero && t < zero + span;
                let a = (!miss).then_some(i);
                let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                if evs
                    .iter()
                    .any(|e| e.kind == PowerEventKind::ChargerAttached)
                {
                    assert!(
                        tr.has_fresh_bus_current(),
                        "{name}: committed while current missing at t={t}ms"
                    );
                }
                if t == 5_000 {
                    assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 5);
                }
                if t >= start_veto {
                    assert!(
                        tr.motion_block_reason_at(t).is_some()
                            && tr.operator_disconnect_block_reason_at(t).is_some(),
                        "{name}: AttachMedium veto dropped at t={t}ms"
                    );
                }
            }
            assert_eq!(tr.snapshot().tether_state, TetherState::Connected, "{name}");
        }

        // 5. N1: same-frame recovery preference applies to previously corroborated suspicion so
        // partial recovery at 12.12 V / 0.27 A (+70 mV) downgrades immediately without committing
        // on raw fallback, and pure-IR recovery (11.95@0.71 -> 12.04@0.35) releases on frame 1:
        for ret in [78_000u64, 79_950, 80_000] {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..=81_000).step_by(50) {
                let (v, i) = match t {
                    0..60_000 => (12.42, 0.35),
                    60_000..70_000 => (12.15, 0.35),
                    70_000..75_000 => (12.03, 0.35),
                    75_000..75_500 => (12.15, if t == 75_450 { 0.35 } else { 0.0 }),
                    _ if t < ret => (12.12, 0.0),
                    _ => (12.12, 0.27),
                };
                let a = (i > 0.0).then_some(i);
                let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                if t == 74_000 {
                    assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 74);
                }
                if t >= 75_000 {
                    assert!(
                        !evs.iter()
                            .any(|e| e.kind == PowerEventKind::ChargerAttached),
                        "partial recovery ret={ret}: prematurely committed at t={t}ms"
                    );
                    assert!(
                        tr.motion_block_reason_at(t).is_some(),
                        "partial recovery ret={ret}: lost settling veto at t={t}ms"
                    );
                }
                if t == ret {
                    assert!(
                        tr.attach_suspected_baseline
                            .is_some_and(|s| s.corroborated.is_none()),
                        "partial recovery ret={ret}: did not downgrade corroborated on frame 1"
                    );
                }
            }
        }
        {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..=80_000).step_by(50) {
                let (v, i) = match t {
                    0..60_000 => (12.42, 0.35),
                    60_000..65_000 => (12.15, 0.35),
                    65_000..70_000 => (12.06, 0.71),
                    70_000..75_000 => (11.95, 0.71),
                    75_000..75_500 => (12.15, if t == 75_450 { 0.35 } else { 0.0 }),
                    75_500..78_000 => (12.04, 0.0),
                    _ => (12.04, 0.35),
                };
                let a = (i > 0.0).then_some(i);
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                if t == 74_000 {
                    assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 74);
                }
                if t >= 78_000 {
                    assert!(
                        tr.motion_block_reason_at(t).is_none()
                            && tr.operator_disconnect_block_reason_at(t).is_none(),
                        "oneIR_high: delayed pure-IR release at t={t}ms"
                    );
                }
            }
        }

        // 6. N2: a missing-current boot frame must not leave estimated-load OCV in
        // `medium_history` once measured current arrives:
        {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..=324_000).step_by(50) {
                let a = (t > 0).then_some(0.71);
                let evs =
                    tr.observe_with_bus(t, unix0 + t / 1000, 11.95, true, a, a.map(|x| x * 11.95));
                assert!(
                    !evs.iter()
                        .any(|e| e.kind == PowerEventKind::ChargerAttached),
                    "boot_loss: false ChargerAttached at t={t}ms"
                );
                if t == 5_000 {
                    assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 5);
                }
                if t >= 5_000 {
                    assert!(
                        tr.motion_block_reason_at(t).is_none(),
                        "boot_loss: unexpected motion block at t={t}ms"
                    );
                }
            }
        }
    }

    #[test]
    fn phase_shifted_replug_fast_resync_and_repeated_medium_dropout_guards() {
        let unix0 = 1_798_165_876u64;

        // 1. B1: systematic 20-phase (0..950 ms at 50 ms step) sweep relative to the 1 Hz
        // `idle_history` sampler ensures a settling post-unplug sample never defeats the +40 mV
        // replug retention rule (`one40`, `one50`, `one60`, `sag60`) while preserving immediate
        // pure-IR release (`oneIR`) across all 20 phases:
        for name in ["one40", "one50", "one60", "sag60", "oneIR"] {
            for shift in (0u64..1_000).step_by(50) {
                let mut tr = PowerTracker::new(None);
                let zero = 18_000 - shift;
                for t in (0u64..=zero + 13_000).step_by(50) {
                    let phase = t as i64 - zero as i64;
                    let (v, ma) = match phase {
                        ..=-10_001 => (12.42, 350),
                        -10_000..=-1 => (12.15, 350),
                        0..=4_999 => (12.03, 350),
                        5_000..=5_499 => (
                            12.15,
                            if phase == 5_450 && name.starts_with("one") {
                                350
                            } else {
                                0
                            },
                        ),
                        5_500..=7_999 => (12.06, 0),
                        _ if name == "oneIR" => (12.03, 350),
                        8_000..=9_499 => (
                            12.06,
                            match name {
                                "one40" => 390,
                                "one50" => 430,
                                _ => 470,
                            },
                        ),
                        _ => (12.06, 710),
                    };
                    let a = (ma > 0).then_some(ma as f64 / 1000.0);
                    tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                    if phase == 4_000 {
                        assert!(
                            tr.operator_disconnect_block_reason_at(t).is_none(),
                            "{name} shift={shift}: blocked at confirm"
                        );
                        tr.set_tether_state(
                            TetherState::Disconnected,
                            "operator",
                            t,
                            unix0 + t / 1000,
                        );
                    }
                    if phase >= 5_000 {
                        let expect_open = name == "oneIR" && phase >= 8_000;
                        assert_eq!(
                            tr.motion_block_reason_at(t).is_none(),
                            expect_open,
                            "{name} shift={shift} phase={phase}: wrong motion authorization"
                        );
                        assert_eq!(
                            tr.operator_disconnect_block_reason_at(t).is_none(),
                            expect_open,
                            "{name} shift={shift} phase={phase}: wrong confirm authorization"
                        );
                    }
                }
                if name != "oneIR" {
                    assert_eq!(
                        tr.snapshot().tether_state,
                        TetherState::Connected,
                        "{name} shift={shift}: failed to reattach"
                    );
                }
            }
        }

        // 2. B2: corroborated non-plateau fast attachment retains suspicion and pending hold across
        // 2-frame current resynchronization while synchronized OCV stays >= +150 mV (`normal_jump`,
        // `normal_dip`, `normal_replug`), while releasing immediately on genuine return to battery
        // (`fast_ir`):
        for name in ["normal_jump", "normal_dip", "normal_replug", "fast_ir"] {
            let mut tr = PowerTracker::new(None);
            let mut attached_at = None;
            for t in (0u64..=17_000).step_by(50) {
                let (v, a) = match t {
                    0..10_000 => (11.75, Some(0.35)),
                    10_000..11_000 => (12.00, Some(0.35)),
                    11_000 => (12.00, None),
                    11_050..11_150 => match name {
                        "normal_dip" => (11.90, Some(0.35)),
                        "normal_replug" => (11.93, Some(0.43)),
                        "fast_ir" => (11.75, Some(0.35)),
                        _ => (11.94, Some(0.35)),
                    },
                    _ if name == "fast_ir" => (11.75, Some(0.35)),
                    _ => (12.00, Some(0.35)),
                };
                let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                if evs
                    .iter()
                    .any(|e| e.kind == PowerEventKind::ChargerAttached)
                {
                    attached_at.get_or_insert(t);
                }
                if t == 5_000 {
                    assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 5);
                }
                if t >= 10_000 {
                    let expect_open = name == "fast_ir" && t >= 11_050;
                    assert_eq!(
                        tr.motion_block_reason_at(t).is_none(),
                        expect_open,
                        "{name} t={t}ms: wrong motion authorization"
                    );
                }
            }
            if name == "fast_ir" {
                assert_eq!(attached_at, None, "fast_ir must not attach");
            } else {
                assert_eq!(
                    attached_at,
                    Some(13_200),
                    "{name}: fast attach timer must not reset across resync"
                );
            }
        }

        // 3. B3: repeated current dropouts separated by 3 synchronized frames while a competing
        // slope or high-voltage pulse is present must not overwrite an already-supported
        // `AttachMedium` veto (`cv_peak`, `float_peak`, `cv_flip2`, `float_high_pulse`):
        for name in ["cv_peak", "float_peak", "cv_flip2", "float_high_pulse"] {
            let mut tr = PowerTracker::new(None);
            let is_float = name.starts_with("float");
            let (start_veto, base) = if is_float {
                (605_000u64, 608_000u64)
            } else {
                (300_000u64, 308_000u64)
            };
            let mut attached_at = None;
            for t in (0u64..=base + 14_000).step_by(50) {
                let dt = t as i64 - base as i64;
                let v0 = if is_float {
                    12.20
                } else {
                    11.95 + (t / 50_000).min(5) as f64 * 0.01
                };
                let (dv, di, miss) = match name {
                    "cv_flip2" => {
                        let dv = if dt < 0 {
                            0.0
                        } else if dt < 500 {
                            -0.06
                        } else {
                            0.06
                        };
                        let miss = (0..500).contains(&dt) || dt == 700;
                        (dv, -4.0 * dv, miss)
                    }
                    "float_high_pulse" => {
                        let dv = if (0..650).contains(&dt) { 0.16 } else { 0.0 };
                        let miss = (0..500).contains(&dt) || (650..1_200).contains(&dt);
                        (dv, 0.0, miss)
                    }
                    _ => {
                        let dv = if (0..650).contains(&dt) { 0.06 } else { 0.0 };
                        let miss = (0..500).contains(&dt) || dt == 650;
                        (dv, 0.0, miss)
                    }
                };
                let v = v0 + dv;
                let i = 0.59 + di;
                let a = (!miss).then_some(i);
                let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                if evs
                    .iter()
                    .any(|e| e.kind == PowerEventKind::ChargerAttached)
                {
                    assert!(
                        tr.has_fresh_bus_current(),
                        "{name}: attached without current"
                    );
                    attached_at.get_or_insert(t);
                }
                if t == 5_000 {
                    assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 5);
                }
                if t >= start_veto {
                    assert!(
                        tr.motion_block_reason_at(t).is_some()
                            && tr.operator_disconnect_block_reason_at(t).is_some(),
                        "{name}: lost AttachMedium veto at t={t}ms"
                    );
                }
            }
            assert!(
                attached_at.is_some(),
                "{name}: failed to confirm AttachMedium"
            );
            assert_eq!(tr.snapshot().tether_state, TetherState::Connected, "{name}");
        }

        // 4. B1 measured-first phase sweep: valid current on the very first replug frame (`first`),
        // across the first 10 frames (`ten`), or throughout (`all`) must still track the lowest
        // settled 3-sample OCV ceiling (`settle_base_ocv`) across all 20 sampling phases:
        for start in ["first", "ten", "all"] {
            for delta in [0i32, 40, 44] {
                for shift in (0u64..1_000).step_by(50) {
                    let mut tr = PowerTracker::new(None);
                    let zero = 18_000 - shift;
                    let mut attached = false;
                    for t in (0u64..=zero + 14_000).step_by(50) {
                        let dt = t as i64 - zero as i64;
                        let (v, ma) = match dt {
                            ..=-10_001 => (12.42, 350),
                            -10_000..=-1 => (12.15, 350),
                            0..=4_999 => (12.03, 350),
                            5_000..=5_499 => (
                                12.15,
                                if (start == "first" && dt == 5_000)
                                    || start == "ten"
                                    || start == "all"
                                {
                                    350
                                } else {
                                    0
                                },
                            ),
                            5_500..=7_999 if start != "all" => (12.06, 0),
                            _ if delta == 0 => (12.03, 350),
                            _ if dt < 9_500 => (12.06, 350 + 4 * (delta - 30)),
                            _ => (12.06, 710),
                        };
                        let a = (ma > 0).then_some(ma as f64 / 1000.0);
                        let evs =
                            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                        if evs
                            .iter()
                            .any(|e| e.kind == PowerEventKind::ChargerAttached)
                        {
                            attached = true;
                        }
                        if dt == 4_000 {
                            assert!(
                                tr.operator_disconnect_block_reason_at(t).is_none(),
                                "{start} +{delta}mV shift={shift}: blocked at confirm"
                            );
                            tr.set_tether_state(
                                TetherState::Disconnected,
                                "operator",
                                t,
                                unix0 + t / 1000,
                            );
                        }
                        if dt >= 5_000 {
                            let release_at = if start == "all" { 5_500 } else { 8_000 };
                            let expect_open = delta == 0 && dt >= release_at;
                            assert_eq!(
                                tr.motion_block_reason_at(t).is_none(),
                                expect_open,
                                "{start} +{delta}mV shift={shift} dt={dt}: wrong motion auth"
                            );
                        }
                    }
                    assert_eq!(
                        attached,
                        delta >= 40,
                        "{start} +{delta}mV shift={shift}: attach mismatch"
                    );
                }
            }
        }

        // 5. B2 extended fast-attachment sag: sustained +150..+190 mV intermediate sag (1-3 s,
        // both after overflow and with uninterrupted current) must preserve motion veto while
        // keeping stronger confirmation requirements:
        for (label, sag_cv, hold_ms, with_ovf) in [
            ("ovf_15cV_1s", 15, 1_000u64, true),
            ("ovf_19cV_1s", 19, 1_000, true),
            ("ovf_19cV_3s", 19, 3_000, true),
            ("clean_19cV_1s", 19, 1_000, false),
        ] {
            let mut tr = PowerTracker::new(None);
            let mut attached = false;
            for t in (0u64..=19_000).step_by(50) {
                let v = if t < 10_000 {
                    11.75
                } else if (11_050..11_050 + hold_ms).contains(&t) {
                    11.75 + sag_cv as f64 / 100.0
                } else {
                    12.00
                };
                let a = (!(with_ovf && t == 11_000)).then_some(0.35);
                let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                if evs
                    .iter()
                    .any(|e| e.kind == PowerEventKind::ChargerAttached)
                {
                    attached = true;
                }
                if t == 5_000 {
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 5);
                }
                if t >= 10_000 {
                    assert!(
                        tr.motion_block_reason_at(t).is_some(),
                        "{label}: dropped motion veto at t={t}ms"
                    );
                }
            }
            assert!(attached, "{label}: failed to attach after sag recovery");
        }

        // 6. N1: lagging raw EMA jump must not commit on a genuine battery-return frame when
        // same-frame synchronized current has already cleared `attach_suspected_baseline`:
        for gain_cv in [40, 50] {
            let mut tr = PowerTracker::new(None);
            for t in (0u64..=17_050).step_by(50) {
                let v = if (10_000..13_050).contains(&t) {
                    11.75 + gain_cv as f64 / 100.0
                } else {
                    11.75
                };
                let a = (t != 13_000).then_some(0.35);
                let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                assert!(
                    !evs.iter()
                        .any(|e| e.kind == PowerEventKind::ChargerAttached),
                    "return +{gain_cv}cV: false ChargerAttached at t={t}ms"
                );
                if t == 5_000 {
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 5);
                }
                if t >= 13_050 {
                    assert!(
                        tr.motion_block_reason_at(t).is_none(),
                        "return +{gain_cv}cV: failed to release on battery return at t={t}ms"
                    );
                }
            }
        }

        // 7. B1a: secondary settled baseline (`settled_base`) promotes and confirms a genuine
        // +90/+100 mV plateau return (e.g. 12.06 V @ 590/630 mA) even when the oldest 3-sample
        // window contains a post-unplug settling sample, preventing a later dip at phase 15 s from
        // clearing unconfirmed suspicion:
        for start in ["first", "missing", "all"] {
            for delta in [90i32, 100] {
                for shift in [150u64, 200, 400] {
                    let mut tr = PowerTracker::new(None);
                    let zero = 18_000 - shift;
                    let hi_ma = 350 + 4 * (delta - 30);
                    let mut attached_phase = None;
                    for t in (0u64..=zero + 22_000).step_by(50) {
                        let dt = t as i64 - zero as i64;
                        let (v, ma) = match dt {
                            ..=-10_001 => (12.42, 350),
                            -10_000..=-1 => (12.15, 350),
                            0..=4_999 => (12.03, 350),
                            5_000..=5_499 => (
                                12.15,
                                if (start == "first" && dt == 5_000) || start == "all" {
                                    350
                                } else {
                                    0
                                },
                            ),
                            5_500..=7_999 if start != "all" => (12.06, 0),
                            5_500..=9_499 => (12.06, 390),
                            15_000 => (12.09 - delta as f64 / 1000.0, hi_ma),
                            15_050..=15_999 => (12.12 - delta as f64 / 1000.0, hi_ma),
                            _ => (12.06, hi_ma),
                        };
                        let a = (ma > 0).then_some(ma as f64 / 1000.0);
                        let evs =
                            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
                        if evs
                            .iter()
                            .any(|e| e.kind == PowerEventKind::ChargerAttached)
                        {
                            attached_phase.get_or_insert(dt);
                        }
                        if dt == 4_000 {
                            assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                            tr.set_tether_state(
                                TetherState::Disconnected,
                                "operator",
                                t,
                                unix0 + t / 1000,
                            );
                        }
                        if dt >= 5_000 {
                            assert!(
                                tr.motion_block_reason_at(t).is_some()
                                    && tr.operator_disconnect_block_reason_at(t).is_some(),
                                "B1a {start} +{delta}mV shift={shift} dt={dt}: opened motion"
                            );
                        }
                    }
                    assert!(
                        attached_phase.is_some_and(|p| p < 15_000),
                        "B1a {start} +{delta}mV shift={shift}: failed to confirm before dip (attached={attached_phase:?})"
                    );
                }
            }
        }

        // 8. B1b: rapid replug right after early operator confirmation (3.0 s / 3.2 s) before the
        // next 1 Hz `idle_history` sample still uses the trailing settled idle observation to
        // preserve the +40/+60 mV partial-recovery veto while releasing pure-IR returns (+0 mV):
        for (op_ms, onset_ms) in [(3_000i64, 3_100i64), (3_200, 3_300)] {
            for mode in ["first", "missing", "all"] {
                for delta in [0i32, 40, 60] {
                    for shift in (0u64..1_000).step_by(50) {
                        let mut tr = PowerTracker::new(None);
                        let zero = 18_000 - shift;
                        let mut cleared = false;
                        let mut attached = false;
                        for t in (0u64..=zero + onset_ms as u64 + 9_500).step_by(50) {
                            let dt = t as i64 - zero as i64;
                            let ph = dt - onset_ms;
                            let (v, ma) = match dt {
                                ..=-10_001 => (12.42, 350),
                                -10_000..=-1 => (12.15, 350),
                                _ if ph < 0 => (12.03, 350),
                                _ if ph < 500 => (
                                    12.15,
                                    if (mode == "first" && ph == 0) || mode == "all" {
                                        350
                                    } else {
                                        0
                                    },
                                ),
                                _ if ph < 3_000 && mode != "all" => (12.06, 0),
                                _ if delta == 0 => (12.03, 350),
                                _ if ph < 4_500 => (12.06, 350 + 4 * (delta - 30)),
                                _ => (12.06, 710),
                            };
                            let a = (ma > 0).then_some(ma as f64 / 1000.0);
                            let evs = tr.observe_with_bus(
                                t,
                                unix0 + t / 1000,
                                v,
                                true,
                                a,
                                a.map(|x| x * v),
                            );
                            if evs
                                .iter()
                                .any(|e| e.kind == PowerEventKind::ChargerAttached)
                            {
                                attached = true;
                            }
                            if dt == op_ms {
                                if tr.operator_disconnect_block_reason_at(t).is_some() {
                                    break;
                                }
                                cleared = true;
                                tr.set_tether_state(
                                    TetherState::Disconnected,
                                    "operator",
                                    t,
                                    unix0 + t / 1000,
                                );
                            }
                            if cleared && ph >= 0 {
                                let expect_open =
                                    delta == 0 && ph >= if mode == "all" { 500 } else { 3_000 };
                                assert_eq!(
                                    tr.motion_block_reason_at(t).is_none(),
                                    expect_open,
                                    "B1b op={op_ms} onset={onset_ms} {mode} +{delta}mV shift={shift} ph={ph}: wrong motion"
                                );
                                assert_eq!(
                                    tr.operator_disconnect_block_reason_at(t).is_none(),
                                    expect_open,
                                    "B1b op={op_ms} onset={onset_ms} {mode} +{delta}mV shift={shift} ph={ph}: wrong confirm"
                                );
                            }
                        }
                        if cleared {
                            assert_eq!(
                                attached,
                                delta >= 40,
                                "B1b op={op_ms} onset={onset_ms} {mode} +{delta}mV shift={shift}: attach mismatch"
                            );
                        }
                    }
                }
            }
        }

        // 9. B1b lower-edge plateau rapid replug: even when a post-unplug settling sample prevents
        // any 3-sample `idle_history` window from matching a modest +90 mV lower-edge plateau
        // return (12.12 V vs 12.15 V departed plateau), the trailing settled window still vetoes
        // motion on frame 1 and confirms attachment:
        for shift in [150u64, 200] {
            let mut tr = PowerTracker::new(None);
            let zero = 18_000 - shift;
            let mut attached = false;
            for t in (0u64..=zero + 12_550).step_by(50) {
                let dt = t as i64 - zero as i64;
                let v = match dt {
                    ..=-10_001 => 12.42,
                    -10_000..=-1 => 12.15,
                    0..=3_049 => 12.03,
                    _ => 12.12,
                };
                let a = Some(0.35);
                let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, Some(0.35 * v));
                if evs
                    .iter()
                    .any(|e| e.kind == PowerEventKind::ChargerAttached)
                {
                    attached = true;
                }
                if dt == 3_000 {
                    assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + t / 1000);
                }
                if dt >= 3_050 {
                    assert!(
                        tr.motion_block_reason_at(t).is_some()
                            && tr.operator_disconnect_block_reason_at(t).is_some(),
                        "B1b lower-edge shift={shift} dt={dt}: opened motion"
                    );
                }
            }
            assert!(
                attached,
                "B1b lower-edge shift={shift}: failed to confirm attachment"
            );
        }
    }
}
