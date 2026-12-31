//! Low-power standby coordinator and Raspberry Pi 5 USB root-hub VBUS power gating.
//!
//! When Mouse sits idle (no active TCP clients, motion supervisor idle, camera inactive,
//! and inactivity timer expired — or on explicit `POST /standby`), `moused` pauses its
//! USB-backed sensor workers (`lidar`, `front_depth`, `acoustic`, `camera`) cleanly so
//! zero xruns or disconnect errors are recorded, and optionally disables all Pi 5 root-hub
//! USB-A ports via Linux sysfs (`usb*-port*/disable`) to cut USB VBUS power (~1.5-2.0 W)
//! while keeping the Pi 5, Wi-Fi, HTTP/TCP wake listeners, and GPIO UART ESP32 battery
//! monitor 100% live.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

/// Grace period after waking from standby during which USB re-enumeration errors
/// are treated as normal startup settling rather than hardware faults.
pub const WAKE_GRACE_DURATION: Duration = Duration::from_secs(6);
/// Maximum time `enter_standby` waits for USB workers to close file descriptors
/// before cutting USB VBUS power.
const WORKER_PAUSE_WAIT_TIMEOUT: Duration = Duration::from_millis(1_500);

/// Post-standby settle window before locking wheel/gravity baselines so stopping
/// vibrations or operator taps cannot immediately re-wake the rover.
const PHYSICAL_WAKE_ARM_DELAY_MS: u64 = 600;
/// Maximum telemetry gap allowed before invalidating established baselines and
/// restarting arming (protects against silent ESP32 resets during UART dropouts).
const PHYSICAL_WAKE_MAX_GAP_MS: u64 = 500;
/// Minimum host inter-frame spacing when legacy firmware lacks `seq` and `ms`.
const LEGACY_MIN_FRAME_INTERVAL_MS: u64 = 15;
/// Maximum single-frame wheel travel considered stationary when locking the baseline.
const WHEEL_QUIET_MAX_STEP_CM: f64 = 0.15;
/// Wheel roll displacement (~125 raw ticks on 8 cm tires) required to wake by hand.
const WHEEL_NUDGE_WAKE_CM: f64 = 1.5;
/// Consecutive distinct frames above `WHEEL_NUDGE_WAKE_CM` required to filter corruption.
const WHEEL_NUDGE_CONFIRM_FRAMES: u8 = 2;
/// Plausible raw ICM-20948 1 g vector norm bounds (parked Mouse reads ~8,800 counts).
const ACCEL_NORM_MIN: f64 = 2_000.0;
const ACCEL_NORM_MAX: f64 = 40_000.0;
/// Consistent fresh frames (~250 ms at 20 Hz) averaged to lock the parked gravity direction.
const ACCEL_BASELINE_SAMPLES: u8 = 5;
const ACCEL_BASELINE_MAX_SPREAD_DEG: f64 = 5.0;
const ACCEL_BASELINE_NORM_TOL: f64 = 0.15;
/// Sustained gravity rotation relative to the parked standby pose required to wake.
const PICKUP_TILT_WAKE_DEG: f64 = 20.0;
const PICKUP_TILT_SUSTAIN_MS: u64 = 400;
const PICKUP_TILT_MIN_FRAMES: u8 = 5;
/// Minimum cosine alignment between lateral tilt directions during a sustained tilt streak
/// (`0.5` = within +-60 deg azimuth), rejecting back-and-forth horizontal shaking.
const PICKUP_TILT_MIN_DIR_DOT: f64 = 0.5;
/// Plausible `|a| / |a_base|` band while evaluating tilt so sharp bumps cannot fake tilt.
const PICKUP_TILT_NORM_MIN_RATIO: f64 = 0.55;
const PICKUP_TILT_NORM_MAX_RATIO: f64 = 1.60;
/// Provisional hold clear band after a `pickup_tilt` wake: upright stationary placement.
const PICKUP_HOLD_CLEAR_MAX_TILT_DEG: f64 = 12.0;
const PICKUP_HOLD_CLEAR_SUSTAIN_MS: u64 = 400;
const PICKUP_HOLD_CLEAR_MIN_FRAMES: u8 = 5;
const PICKUP_HOLD_UPRIGHT_GRAVITY: [f64; 3] = [0.0, 0.0, 1.0];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PhysicalWakeReason {
    WheelNudge,
    PickupTilt,
    ChargerAttached,
    ChargeTargetReached,
}

impl PhysicalWakeReason {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::WheelNudge => "wheel_nudge",
            Self::PickupTilt => "pickup_tilt",
            Self::ChargerAttached => "charger_attached",
            Self::ChargeTargetReached => "charge_target_reached",
        }
    }
}

/// Triggered physical wake gesture paired with the parked gravity vector (when known).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PhysicalWakeTrigger {
    pub reason: PhysicalWakeReason,
    pub parked_gravity_unit: Option<[f64; 3]>,
}

/// One ESP32 telemetry observation fed to [`PhysicalWakeDetector`] while in settled standby.
#[derive(Clone, Copy, Debug)]
pub struct PhysicalWakeSample {
    pub mono_ms: u64,
    pub wheel_pos_cm: (f64, f64),
    pub accel_raw: Option<[f64; 3]>,
    pub device_seq: Option<u64>,
    pub device_ms: Option<u64>,
    pub imu_gyro_samples: Option<u64>,
}

#[derive(Clone, Copy, Debug)]
struct AccelBaselineAccum {
    seed_unit: [f64; 3],
    seed_norm: f64,
    sum: [f64; 3],
    count: u8,
}

impl AccelBaselineAccum {
    fn new(unit: [f64; 3], norm: f64, raw: [f64; 3]) -> Self {
        Self {
            seed_unit: unit,
            seed_norm: norm,
            sum: raw,
            count: 1,
        }
    }
}

fn unit_and_norm(raw: [f64; 3]) -> Option<([f64; 3], f64)> {
    if !raw.iter().all(|v| v.is_finite()) {
        return None;
    }
    let norm = (raw[0] * raw[0] + raw[1] * raw[1] + raw[2] * raw[2]).sqrt();
    if !norm.is_finite() || !(ACCEL_NORM_MIN..=ACCEL_NORM_MAX).contains(&norm) {
        return None;
    }
    Some(([raw[0] / norm, raw[1] / norm, raw[2] / norm], norm))
}

fn angle_deg(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dot = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]).clamp(-1.0, 1.0);
    dot.acos().to_degrees()
}

fn lateral_tilt_dir(unit: [f64; 3], base_unit: [f64; 3]) -> Option<[f64; 3]> {
    let dot =
        (unit[0] * base_unit[0] + unit[1] * base_unit[1] + unit[2] * base_unit[2]).clamp(-1.0, 1.0);
    let px = unit[0] - dot * base_unit[0];
    let py = unit[1] - dot * base_unit[1];
    let pz = unit[2] - dot * base_unit[2];
    let norm = (px * px + py * py + pz * pz).sqrt();
    if !norm.is_finite() || norm < 1e-6 {
        return None;
    }
    Some([px / norm, py / norm, pz / norm])
}

/// Detects deliberate physical wake gestures from always-on ESP32 telemetry during
/// USB-off standby: rolling a front wheel (`>= 1.5 cm` for 2 distinct frames) or picking
/// up / tilting the chassis (`>= 20 deg` in a consistent direction from the parked gravity
/// vector for `>= 400 ms` of host and device time with fresh IMU samples).
#[derive(Clone, Debug, Default)]
pub struct PhysicalWakeDetector {
    active_epoch: Option<u64>,
    standby_seen_ms: Option<u64>,
    last_mono_ms: Option<u64>,
    last_device_seq: Option<u64>,
    last_device_ms: Option<u64>,
    last_imu_gyro_samples: Option<u64>,
    wheel_quiet_prev: Option<(f64, f64)>,
    wheel_baseline: Option<(f64, f64)>,
    wheel_confirm_frames: u8,
    accel_accum: Option<AccelBaselineAccum>,
    accel_baseline: Option<([f64; 3], f64)>,
    tilt_since_mono_ms: Option<u64>,
    tilt_since_dev_ms: Option<u64>,
    tilt_ref_perp: Option<[f64; 3]>,
    tilt_frames: u8,
}

impl PhysicalWakeDetector {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn active_epoch(&self) -> Option<u64> {
        self.active_epoch
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }

    fn restart_epoch(&mut self, standby_epoch: u64, sample: PhysicalWakeSample) {
        self.reset();
        self.active_epoch = Some(standby_epoch);
        self.standby_seen_ms = Some(sample.mono_ms);
        self.last_mono_ms = Some(sample.mono_ms);
        self.last_device_seq = sample.device_seq;
        self.last_device_ms = sample.device_ms;
        self.last_imu_gyro_samples = sample.imu_gyro_samples;
    }

    fn reset_tilt_streak(&mut self) {
        self.tilt_since_mono_ms = None;
        self.tilt_since_dev_ms = None;
        self.tilt_ref_perp = None;
        self.tilt_frames = 0;
    }

    pub fn observe(
        &mut self,
        standby_epoch: u64,
        sample: PhysicalWakeSample,
    ) -> Option<PhysicalWakeTrigger> {
        if standby_epoch == 0 {
            self.reset();
            return None;
        }
        if self.active_epoch != Some(standby_epoch) {
            self.restart_epoch(standby_epoch, sample);
            return None;
        }

        // Continuity checks against host receipt time and device counters.
        if let Some(prev_ms) = self.last_mono_ms {
            if sample.mono_ms < prev_ms {
                return None;
            }
            if sample.mono_ms.saturating_sub(prev_ms) > PHYSICAL_WAKE_MAX_GAP_MS {
                self.restart_epoch(standby_epoch, sample);
                return None;
            }
        }
        if sample
            .device_seq
            .zip(self.last_device_seq)
            .is_some_and(|(cur, prev)| cur < prev)
            || sample
                .device_ms
                .zip(self.last_device_ms)
                .is_some_and(|(cur, prev)| {
                    cur < prev || cur.saturating_sub(prev) > PHYSICAL_WAKE_MAX_GAP_MS
                })
            || sample
                .imu_gyro_samples
                .zip(self.last_imu_gyro_samples)
                .is_some_and(|(cur, prev)| cur < prev)
        {
            self.restart_epoch(standby_epoch, sample);
            return None;
        }

        // Reject duplicated reports or zero-spacing legacy bursts so one reading cannot satisfy
        // multi-frame confirmation.
        let dup_seq = sample
            .device_seq
            .zip(self.last_device_seq)
            .is_some_and(|(cur, prev)| cur == prev);
        let dup_dev_ms = sample.device_seq.is_none()
            && sample
                .device_ms
                .zip(self.last_device_ms)
                .is_some_and(|(cur, prev)| cur == prev);
        let legacy_burst = sample.device_seq.is_none()
            && sample.device_ms.is_none()
            && self.last_mono_ms.is_some_and(|prev| {
                sample.mono_ms.saturating_sub(prev) < LEGACY_MIN_FRAME_INTERVAL_MS
            });
        if dup_seq || dup_dev_ms || legacy_burst {
            return None;
        }

        // Firmware v4+ exports cumulative DMP FIFO sample count (`gn`); require it to advance so
        // frozen accelerometer values cannot accumulate tilt duration while telemetry keeps ticking.
        let imu_fresh = match (sample.imu_gyro_samples, self.last_imu_gyro_samples) {
            (Some(cur), Some(prev)) => cur > prev,
            (Some(_), None) => false,
            (None, _) => true,
        };

        self.last_mono_ms = Some(sample.mono_ms);
        if sample.device_seq.is_some() {
            self.last_device_seq = sample.device_seq;
        }
        if sample.device_ms.is_some() {
            self.last_device_ms = sample.device_ms;
        }
        if sample.imu_gyro_samples.is_some() {
            self.last_imu_gyro_samples = sample.imu_gyro_samples;
        }

        let seen_ms = self.standby_seen_ms.unwrap_or(sample.mono_ms);
        if sample.mono_ms.saturating_sub(seen_ms) < PHYSICAL_WAKE_ARM_DELAY_MS {
            return None;
        }

        // 1. Front-wheel nudge / spin detection (works with raw ticks or cm odometers).
        let (wl, wr) = sample.wheel_pos_cm;
        if wl.is_finite() && wr.is_finite() {
            if let Some((bl, br)) = self.wheel_baseline {
                let delta_cm = (wl - bl).abs().max((wr - br).abs());
                if delta_cm >= WHEEL_NUDGE_WAKE_CM {
                    self.wheel_confirm_frames = self.wheel_confirm_frames.saturating_add(1);
                    if self.wheel_confirm_frames >= WHEEL_NUDGE_CONFIRM_FRAMES {
                        let parked_gravity_unit = self.accel_baseline.map(|(u, _)| u);
                        self.reset();
                        return Some(PhysicalWakeTrigger {
                            reason: PhysicalWakeReason::WheelNudge,
                            parked_gravity_unit,
                        });
                    }
                } else {
                    self.wheel_confirm_frames = 0;
                }
            } else if let Some((pl, pr)) = self.wheel_quiet_prev {
                let step_cm = (wl - pl).abs().max((wr - pr).abs());
                if step_cm <= WHEEL_QUIET_MAX_STEP_CM {
                    self.wheel_baseline = Some((wl, wr));
                    self.wheel_quiet_prev = None;
                } else {
                    self.wheel_quiet_prev = Some((wl, wr));
                }
            } else {
                self.wheel_quiet_prev = Some((wl, wr));
            }
        } else {
            self.wheel_quiet_prev = None;
            self.wheel_confirm_frames = 0;
        }

        // 2. Sustained pickup / chassis tilt relative to the settled standby gravity vector.
        if imu_fresh
            && let Some(raw) = sample.accel_raw
            && let Some((unit, norm)) = unit_and_norm(raw)
        {
            if let Some((base_unit, base_norm)) = self.accel_baseline {
                let norm_ratio = norm / base_norm;
                if (PICKUP_TILT_NORM_MIN_RATIO..=PICKUP_TILT_NORM_MAX_RATIO).contains(&norm_ratio)
                    && angle_deg(unit, base_unit) >= PICKUP_TILT_WAKE_DEG
                    && let Some(perp) = lateral_tilt_dir(unit, base_unit)
                {
                    let dev_presence_matches = self.tilt_since_mono_ms.is_none()
                        || (self.tilt_since_dev_ms.is_some() == sample.device_ms.is_some());
                    let dir_matches = self.tilt_ref_perp.is_none_or(|r| {
                        (perp[0] * r[0] + perp[1] * r[1] + perp[2] * r[2])
                            >= PICKUP_TILT_MIN_DIR_DOT
                    });
                    if !dev_presence_matches || !dir_matches {
                        self.tilt_since_mono_ms = Some(sample.mono_ms);
                        self.tilt_since_dev_ms = sample.device_ms;
                        self.tilt_ref_perp = Some(perp);
                        self.tilt_frames = 1;
                    } else {
                        if self.tilt_since_mono_ms.is_none() {
                            self.tilt_since_mono_ms = Some(sample.mono_ms);
                            self.tilt_since_dev_ms = sample.device_ms;
                            self.tilt_ref_perp = Some(perp);
                        }
                        self.tilt_frames = self.tilt_frames.saturating_add(1);
                    }

                    let host_ok = self.tilt_since_mono_ms.is_some_and(|since| {
                        sample.mono_ms.saturating_sub(since) >= PICKUP_TILT_SUSTAIN_MS
                    });
                    let dev_ok = match (sample.device_ms, self.tilt_since_dev_ms) {
                        (Some(cur_d), Some(since_d)) => {
                            cur_d.saturating_sub(since_d) >= PICKUP_TILT_SUSTAIN_MS
                        }
                        (None, None) => true,
                        _ => false,
                    };
                    if self.tilt_frames >= PICKUP_TILT_MIN_FRAMES && host_ok && dev_ok {
                        self.reset();
                        return Some(PhysicalWakeTrigger {
                            reason: PhysicalWakeReason::PickupTilt,
                            parked_gravity_unit: Some(base_unit),
                        });
                    }
                } else {
                    self.reset_tilt_streak();
                }
            } else if let Some(acc) = &mut self.accel_accum {
                let spread_ok = angle_deg(unit, acc.seed_unit) <= ACCEL_BASELINE_MAX_SPREAD_DEG;
                let norm_ok =
                    ((norm - acc.seed_norm).abs() / acc.seed_norm) <= ACCEL_BASELINE_NORM_TOL;
                if spread_ok && norm_ok {
                    acc.sum[0] += raw[0];
                    acc.sum[1] += raw[1];
                    acc.sum[2] += raw[2];
                    acc.count = acc.count.saturating_add(1);
                    if acc.count >= ACCEL_BASELINE_SAMPLES {
                        let denom = f64::from(acc.count);
                        let avg = [acc.sum[0] / denom, acc.sum[1] / denom, acc.sum[2] / denom];
                        if let Some(base) = unit_and_norm(avg) {
                            self.accel_baseline = Some(base);
                        }
                        self.accel_accum = None;
                    }
                } else {
                    self.accel_accum = Some(AccelBaselineAccum::new(unit, norm, raw));
                }
            } else {
                self.accel_accum = Some(AccelBaselineAccum::new(unit, norm, raw));
            }
        } else {
            self.accel_accum = None;
            self.reset_tilt_streak();
        }

        None
    }
}

/// Provisional motion hold armed after a `pickup_tilt` standby wake while USB lift sensors
/// are still reconnecting. Kept distinct from `LiftInterlockState` (does not claim a confirmed
/// lift/relocation) and clears automatically once fresh stationary ESP32 IMU telemetry confirms
/// the rover is back upright on a surface without dual-ToF drop.
#[derive(Clone, Debug, Default)]
pub struct PickupWakeHold {
    active: bool,
    parked_gravity_unit: [f64; 3],
    last_mono_ms: Option<u64>,
    last_device_seq: Option<u64>,
    last_device_ms: Option<u64>,
    last_imu_gyro_samples: Option<u64>,
    flat_since_mono_ms: Option<u64>,
    flat_since_dev_ms: Option<u64>,
    flat_frames: u8,
}

impl PickupWakeHold {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn is_active(&self) -> bool {
        self.active
    }

    pub fn arm(&mut self, parked_gravity_unit: Option<[f64; 3]>) {
        *self = Self {
            active: true,
            parked_gravity_unit: parked_gravity_unit.unwrap_or(PICKUP_HOLD_UPRIGHT_GRAVITY),
            ..Self::default()
        };
    }

    pub fn clear(&mut self) {
        *self = Self::default();
    }

    fn reset_flat_streak(&mut self) {
        self.flat_since_mono_ms = None;
        self.flat_since_dev_ms = None;
        self.flat_frames = 0;
    }

    #[allow(clippy::too_many_arguments)]
    pub fn observe(
        &mut self,
        mono_ms: u64,
        motors_idle: bool,
        tof_drop_active: bool,
        esp32_reset: bool,
        accel_raw: Option<[f64; 3]>,
        device_seq: Option<u64>,
        device_ms: Option<u64>,
        imu_gyro_samples: Option<u64>,
    ) {
        if !self.active {
            return;
        }
        if esp32_reset {
            self.last_mono_ms = Some(mono_ms);
            self.last_device_seq = device_seq;
            self.last_device_ms = device_ms;
            self.last_imu_gyro_samples = imu_gyro_samples;
            self.reset_flat_streak();
            return;
        }
        if let Some(prev_ms) = self.last_mono_ms {
            if mono_ms < prev_ms {
                return;
            }
            if mono_ms.saturating_sub(prev_ms) > PHYSICAL_WAKE_MAX_GAP_MS {
                self.reset_flat_streak();
            }
        }
        if device_seq
            .zip(self.last_device_seq)
            .is_some_and(|(cur, prev)| cur < prev)
            || device_ms
                .zip(self.last_device_ms)
                .is_some_and(|(cur, prev)| {
                    cur < prev || cur.saturating_sub(prev) > PHYSICAL_WAKE_MAX_GAP_MS
                })
            || imu_gyro_samples
                .zip(self.last_imu_gyro_samples)
                .is_some_and(|(cur, prev)| cur < prev)
        {
            self.last_mono_ms = Some(mono_ms);
            self.last_device_seq = device_seq;
            self.last_device_ms = device_ms;
            self.last_imu_gyro_samples = imu_gyro_samples;
            self.reset_flat_streak();
            return;
        }

        let dup_seq = device_seq
            .zip(self.last_device_seq)
            .is_some_and(|(cur, prev)| cur == prev);
        let dup_dev_ms = device_seq.is_none()
            && device_ms
                .zip(self.last_device_ms)
                .is_some_and(|(cur, prev)| cur == prev);
        let legacy_burst = device_seq.is_none()
            && device_ms.is_none()
            && self
                .last_mono_ms
                .is_some_and(|prev| mono_ms.saturating_sub(prev) < LEGACY_MIN_FRAME_INTERVAL_MS);
        if dup_seq || dup_dev_ms || legacy_burst {
            return;
        }

        let imu_fresh = match (imu_gyro_samples, self.last_imu_gyro_samples) {
            (Some(cur), Some(prev)) => cur > prev,
            (Some(_), None) => false,
            (None, _) => true,
        };
        self.last_mono_ms = Some(mono_ms);
        if device_seq.is_some() {
            self.last_device_seq = device_seq;
        }
        if device_ms.is_some() {
            self.last_device_ms = device_ms;
        }
        if imu_gyro_samples.is_some() {
            self.last_imu_gyro_samples = imu_gyro_samples;
        }

        if !motors_idle || tof_drop_active || !imu_fresh {
            self.reset_flat_streak();
            return;
        }
        let Some((unit, _norm)) = accel_raw.and_then(unit_and_norm) else {
            self.reset_flat_streak();
            return;
        };
        let near_upright =
            angle_deg(unit, PICKUP_HOLD_UPRIGHT_GRAVITY) <= PICKUP_HOLD_CLEAR_MAX_TILT_DEG;
        let near_parked_upright = self.parked_gravity_unit[2] > 0.7
            && angle_deg(unit, self.parked_gravity_unit) <= PICKUP_HOLD_CLEAR_MAX_TILT_DEG;
        if !(near_upright || near_parked_upright) {
            self.reset_flat_streak();
            return;
        }

        let dev_presence_matches = self.flat_since_mono_ms.is_none()
            || (self.flat_since_dev_ms.is_some() == device_ms.is_some());
        if !dev_presence_matches {
            self.flat_since_mono_ms = Some(mono_ms);
            self.flat_since_dev_ms = device_ms;
            self.flat_frames = 1;
        } else {
            if self.flat_since_mono_ms.is_none() {
                self.flat_since_mono_ms = Some(mono_ms);
                self.flat_since_dev_ms = device_ms;
            }
            self.flat_frames = self.flat_frames.saturating_add(1);
        }

        let host_ok = self
            .flat_since_mono_ms
            .is_some_and(|since| mono_ms.saturating_sub(since) >= PICKUP_HOLD_CLEAR_SUSTAIN_MS);
        let dev_ok = match (device_ms, self.flat_since_dev_ms) {
            (Some(cur_d), Some(since_d)) => {
                cur_d.saturating_sub(since_d) >= PICKUP_HOLD_CLEAR_SUSTAIN_MS
            }
            (None, None) => true,
            _ => false,
        };
        if self.flat_frames >= PICKUP_HOLD_CLEAR_MIN_FRAMES && host_ok && dev_ok {
            self.clear();
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PowerMode {
    #[default]
    Active,
    Standby,
}

impl PowerMode {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Active => "active",
            Self::Standby => "standby",
        }
    }
}

/// JSON status snapshot exposed in `/status`, `/standby`, and `/wake`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct StandbySnapshot {
    pub mode: PowerMode,
    pub usb_vbus_off: bool,
    pub usb_ports_controlled: usize,
    pub idle_standby_secs: u64,
    pub idle_for_s: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub idle_remaining_s: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub standby_for_s: Option<f64>,
    pub entries_total: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub last_reason: Option<String>,
}

/// Controls Pi 5 root-hub USB port `disable` sysfs files to gate ganged USB-A VBUS power.
///
/// RAII `Drop` always re-enables (`0`) every port if the controller is dropped while
/// VBUS is off, complementing systemd's `ExecStopPost=+` safety hook.
#[derive(Debug)]
pub struct UsbPortPowerControl {
    paths: Vec<PathBuf>,
    vbus_off: bool,
    keep_off_on_drop: bool,
}

impl UsbPortPowerControl {
    pub fn disabled() -> Self {
        Self {
            paths: Vec::new(),
            vbus_off: false,
            keep_off_on_drop: false,
        }
    }

    pub fn from_paths(mut paths: Vec<PathBuf>) -> Self {
        paths.sort();
        paths.dedup();
        Self {
            paths,
            vbus_off: false,
            keep_off_on_drop: false,
        }
    }

    /// Discover Linux root-hub USB port `disable` attributes under `/sys/bus/usb/devices`.
    pub fn discover_linux_root_ports() -> Self {
        Self::discover_in(Path::new("/sys/bus/usb/devices"))
    }

    pub fn discover_in(usb_devices_dir: &Path) -> Self {
        let mut paths = Vec::new();
        let Ok(entries) = fs::read_dir(usb_devices_dir) else {
            return Self::disabled();
        };
        for entry in entries.flatten() {
            let hub_name = entry.file_name();
            let Some(hub_str) = hub_name.to_str() else {
                continue;
            };
            // Match root-hub interface dirs like `1-0:1.0`, `2-0:1.0`, `3-0:1.0`, `4-0:1.0`.
            if !is_root_hub_iface(hub_str) {
                continue;
            }
            let Ok(ports) = fs::read_dir(entry.path()) else {
                continue;
            };
            for port in ports.flatten() {
                let pname = port.file_name();
                let Some(pstr) = pname.to_str() else {
                    continue;
                };
                if !is_root_hub_port_name(pstr) {
                    continue;
                }
                let disable_path = port.path().join("disable");
                if disable_path.is_file() && is_writable_path(&disable_path) {
                    paths.push(disable_path);
                }
            }
        }
        Self::from_paths(paths)
    }

    pub fn port_count(&self) -> usize {
        self.paths.len()
    }

    pub fn is_vbus_off(&self) -> bool {
        self.vbus_off
    }

    /// Set every managed root-hub port's `disable` attribute (`true` -> `"1\n"`, `false` -> `"0\n"`).
    ///
    /// When turning VBUS off (`disable == true`), if any port fails to write (e.g., missing
    /// permissions), any ports already written are rolled back to `"0\n"` immediately so we
    /// never leave USB in a half-disabled state.
    pub fn set_disabled(&mut self, disable: bool) -> Result<usize, String> {
        if self.paths.is_empty() {
            self.vbus_off = false;
            return Ok(0);
        }
        let payload = if disable { b"1\n" } else { b"0\n" };
        let mut written = 0usize;
        for (idx, path) in self.paths.iter().enumerate() {
            if let Err(err) = fs::write(path, payload) {
                if disable {
                    for rollback in &self.paths[..idx] {
                        let _ = fs::write(rollback, b"0\n");
                    }
                    self.vbus_off = false;
                }
                return Err(format!("failed writing {}: {err}", path.display()));
            }
            written += 1;
        }
        self.vbus_off = disable;
        Ok(written)
    }

    pub fn set_keep_off_on_drop(&mut self, keep_off: bool) {
        self.keep_off_on_drop = keep_off;
    }

    /// Best-effort unconditional restore of all managed USB ports to enabled (`0`).
    pub fn restore_all(&mut self) {
        if self.paths.is_empty() {
            self.vbus_off = false;
            return;
        }
        for path in &self.paths {
            let _ = fs::write(path, b"0\n");
        }
        self.vbus_off = false;
    }
}

impl Drop for UsbPortPowerControl {
    fn drop(&mut self) {
        if self.vbus_off && !self.keep_off_on_drop {
            self.restore_all();
        }
    }
}

fn is_root_hub_iface(name: &str) -> bool {
    let Some((bus, rest)) = name.split_once("-0:") else {
        return false;
    };
    !bus.is_empty() && bus.bytes().all(|b| b.is_ascii_digit()) && rest == "1.0"
}

fn is_root_hub_port_name(name: &str) -> bool {
    let Some(after_usb) = name.strip_prefix("usb") else {
        return false;
    };
    let Some((bus, port)) = after_usb.split_once("-port") else {
        return false;
    };
    !bus.is_empty()
        && bus.bytes().all(|b| b.is_ascii_digit())
        && !port.is_empty()
        && port.bytes().all(|b| b.is_ascii_digit())
}

#[cfg(unix)]
fn is_writable_path(path: &Path) -> bool {
    use std::ffi::CString;
    use std::os::unix::ffi::OsStrExt;
    let Ok(c_path) = CString::new(path.as_os_str().as_bytes()) else {
        return false;
    };
    // SAFETY: NUL-terminated C string passed to access(2) for DAC write-permission check only.
    unsafe { libc::access(c_path.as_ptr(), libc::W_OK) == 0 }
}

#[cfg(not(unix))]
fn is_writable_path(path: &Path) -> bool {
    fs::metadata(path).is_ok_and(|m| !m.permissions().readonly())
}

struct StandbyInner {
    mode: PowerMode,
    usb_control: UsbPortPowerControl,
    idle_standby_secs: u64,
    last_activity: Instant,
    entered_at: Option<Instant>,
    wake_grace_until: Option<Instant>,
    entries_total: u64,
    last_reason: Option<String>,
    usb_warned_once: bool,
    host_poweroff_finalized: bool,
}

/// Thread-safe low-power standby coordinator shared by `HubState`, sensor workers,
/// HTTP endpoints, and the TCP accept loop.
pub struct StandbyCoordinator {
    standby_requested: Arc<AtomicBool>,
    standby_entry_seq: AtomicU64,
    active_entry_attempt: AtomicU64,
    settled_standby_epoch: AtomicU64,
    physical_wake_inhibited: AtomicBool,
    poweroff_attempt_seq: AtomicU64,
    active_poweroff_gen: AtomicU64,
    lidar_paused: Arc<AtomicBool>,
    depth_paused: Arc<AtomicBool>,
    rear_depth_paused: Arc<AtomicBool>,
    console_paused: Arc<AtomicBool>,
    acoustic_paused: Arc<AtomicBool>,
    has_lidar: bool,
    has_depth: bool,
    has_rear_depth: bool,
    has_console: bool,
    has_acoustic: bool,
    transition_lock: Mutex<()>,
    inner: Mutex<StandbyInner>,
}

impl StandbyCoordinator {
    pub fn new(
        idle_standby_secs: u64,
        usb_control: UsbPortPowerControl,
        has_lidar: bool,
        has_depth: bool,
        has_acoustic: bool,
    ) -> Self {
        Self {
            standby_requested: Arc::new(AtomicBool::new(false)),
            standby_entry_seq: AtomicU64::new(0),
            active_entry_attempt: AtomicU64::new(0),
            settled_standby_epoch: AtomicU64::new(0),
            physical_wake_inhibited: AtomicBool::new(false),
            poweroff_attempt_seq: AtomicU64::new(0),
            active_poweroff_gen: AtomicU64::new(0),
            lidar_paused: Arc::new(AtomicBool::new(!has_lidar)),
            depth_paused: Arc::new(AtomicBool::new(!has_depth)),
            rear_depth_paused: Arc::new(AtomicBool::new(true)),
            console_paused: Arc::new(AtomicBool::new(true)),
            acoustic_paused: Arc::new(AtomicBool::new(!has_acoustic)),
            has_lidar,
            has_depth,
            has_rear_depth: false,
            has_console: false,
            has_acoustic,
            transition_lock: Mutex::new(()),
            inner: Mutex::new(StandbyInner {
                mode: PowerMode::Active,
                usb_control,
                idle_standby_secs,
                last_activity: Instant::now(),
                entered_at: None,
                wake_grace_until: None,
                entries_total: 0,
                last_reason: None,
                usb_warned_once: false,
                host_poweroff_finalized: false,
            }),
        }
    }

    pub fn is_standby(&self) -> bool {
        self.standby_requested.load(Ordering::Acquire)
    }

    /// Whole seconds elapsed since entering the current standby period (`0` when active).
    pub fn standby_elapsed_secs(&self) -> u64 {
        if !self.is_standby() {
            return 0;
        }
        self.inner
            .lock()
            .ok()
            .and_then(|g| g.entered_at.map(|t| t.elapsed().as_secs()))
            .unwrap_or(0)
    }

    /// Returns the monotonic standby entry epoch (`>= 1`) once `enter_standby` has
    /// finished pausing workers and entering `PowerMode::Standby`, or `None` while
    /// active or mid-transition.
    pub fn settled_standby_epoch(&self) -> Option<u64> {
        let epoch = self.settled_standby_epoch.load(Ordering::Acquire);
        (epoch > 0).then_some(epoch)
    }

    /// Monotonic token for the active standby entry/settled cycle (`Some(attempt)` from the
    /// start of `enter_standby()` through wake or abort; `None` while active).
    pub fn standby_entry_attempt(&self) -> Option<u64> {
        let attempt = self.active_entry_attempt.load(Ordering::Acquire);
        (attempt > 0).then_some(attempt)
    }

    pub fn standby_flag(&self) -> Arc<AtomicBool> {
        Arc::clone(&self.standby_requested)
    }

    pub fn set_lidar_paused(&self, paused: bool) {
        self.lidar_paused.store(paused, Ordering::Release);
    }

    pub fn with_rear_depth(mut self, has_rear_depth: bool) -> Self {
        self.has_rear_depth = has_rear_depth;
        self.rear_depth_paused = Arc::new(AtomicBool::new(!has_rear_depth));
        self
    }

    pub fn with_console(mut self, has_console: bool) -> Self {
        self.has_console = has_console;
        self.console_paused = Arc::new(AtomicBool::new(!has_console));
        self
    }

    pub fn set_depth_paused(&self, paused: bool) {
        self.depth_paused.store(paused, Ordering::Release);
    }

    pub fn set_rear_depth_paused(&self, paused: bool) {
        self.rear_depth_paused.store(paused, Ordering::Release);
    }

    pub fn set_console_paused(&self, paused: bool) {
        self.console_paused.store(paused, Ordering::Release);
    }

    pub fn set_acoustic_paused(&self, paused: bool) {
        self.acoustic_paused.store(paused, Ordering::Release);
    }

    pub fn acoustic_paused_flag(&self) -> Arc<AtomicBool> {
        Arc::clone(&self.acoustic_paused)
    }

    pub fn in_wake_grace(&self) -> bool {
        self.inner
            .lock()
            .ok()
            .and_then(|g| g.wake_grace_until)
            .is_some_and(|until| Instant::now() < until)
    }

    pub fn note_activity(&self) {
        if let Ok(mut g) = self.inner.lock() {
            g.last_activity = Instant::now();
        }
    }

    pub fn idle_standby_secs(&self) -> u64 {
        self.inner.lock().map(|g| g.idle_standby_secs).unwrap_or(0)
    }

    /// Evaluate whether the automatic inactivity timer has expired.
    /// When `busy` is true (active clients, motion, or camera), resets the inactivity timer.
    pub fn should_auto_standby(&self, busy: bool) -> bool {
        let Ok(mut g) = self.inner.lock() else {
            return false;
        };
        if busy {
            g.last_activity = Instant::now();
            return false;
        }
        g.idle_standby_secs > 0
            && g.mode == PowerMode::Active
            && g.last_activity.elapsed() >= Duration::from_secs(g.idle_standby_secs)
    }

    /// Cleanly enter low-power standby:
    /// 1. Signals all USB workers to close handles & stop capture (`standby_requested = true`)
    ///    and invokes `stop_camera()`.
    /// 2. Waits up to 1.5 s for active USB workers and camera to acknowledge pause.
    /// 3. Disables Pi 5 root-hub USB ports via sysfs (if available & writable).
    pub fn enter_standby(
        &self,
        reason: &str,
        stop_camera: impl Fn(),
        is_camera_active: impl Fn() -> bool,
        stop: &AtomicBool,
    ) -> Result<StandbySnapshot, String> {
        let _tx = self
            .transition_lock
            .lock()
            .map_err(|_| "standby lock poisoned".to_owned())?;
        if self.is_standby() {
            return Ok(self.snapshot(false));
        }

        // 1. Signal all USB workers + camera to pause cleanly BEFORE cutting USB power.
        let attempt = self
            .standby_entry_seq
            .fetch_add(1, Ordering::AcqRel)
            .saturating_add(1);
        self.active_entry_attempt.store(attempt, Ordering::Release);
        self.standby_requested.store(true, Ordering::Release);
        stop_camera();

        // 2. Wait for enabled USB workers to release FDs / reap subprocesses cleanly.
        let deadline = Instant::now() + WORKER_PAUSE_WAIT_TIMEOUT;
        let mut all_paused = false;
        while Instant::now() < deadline {
            if stop.load(Ordering::Relaxed) || !self.standby_requested.load(Ordering::Acquire) {
                let _ = self.active_entry_attempt.compare_exchange(
                    attempt,
                    0,
                    Ordering::AcqRel,
                    Ordering::Acquire,
                );
                return Ok(self.snapshot(false));
            }
            let lidar_ok = !self.has_lidar || self.lidar_paused.load(Ordering::Acquire);
            let depth_ok = !self.has_depth || self.depth_paused.load(Ordering::Acquire);
            let rear_depth_ok =
                !self.has_rear_depth || self.rear_depth_paused.load(Ordering::Acquire);
            let console_ok = !self.has_console || self.console_paused.load(Ordering::Acquire);
            let acoustic_ok = !self.has_acoustic || self.acoustic_paused.load(Ordering::Acquire);
            let cam_ok = !is_camera_active();
            if lidar_ok && depth_ok && rear_depth_ok && console_ok && acoustic_ok && cam_ok {
                all_paused = true;
                break;
            }
            thread::sleep(Duration::from_millis(15));
        }

        if stop.load(Ordering::Relaxed) || !self.standby_requested.load(Ordering::Acquire) {
            let _ = self.active_entry_attempt.compare_exchange(
                attempt,
                0,
                Ordering::AcqRel,
                Ordering::Acquire,
            );
            return Ok(self.snapshot(false));
        }

        if !all_paused {
            // Never cut USB VBUS out from under a live worker FD.
            self.active_entry_attempt.store(0, Ordering::Release);
            self.standby_requested.store(false, Ordering::Release);
            crate::log::warn(
                "power",
                "aborted standby entry: timed out waiting for USB workers to pause",
            );
            return Err("timed out waiting for USB workers to pause before standby".to_owned());
        }

        // 3. Cut USB VBUS via Pi 5 root-hub sysfs (best-effort; degrades gracefully to software standby).
        let (usb_off, ports_n) = if let Ok(mut g) = self.inner.lock() {
            let ports_n = g.usb_control.port_count();
            let usb_off = if ports_n > 0 {
                match g.usb_control.set_disabled(true) {
                    Ok(n) => n > 0,
                    Err(err) => {
                        if !g.usb_warned_once {
                            g.usb_warned_once = true;
                            crate::log::info(
                                "power",
                                &format!(
                                    "USB VBUS power gating unavailable ({err}); using software sensor standby"
                                ),
                            );
                        }
                        false
                    }
                }
            } else {
                false
            };
            g.mode = PowerMode::Standby;
            g.entered_at = Some(Instant::now());
            g.entries_total += 1;
            g.last_reason = Some(reason.to_owned());
            self.settled_standby_epoch
                .store(g.entries_total, Ordering::Release);
            (usb_off, ports_n)
        } else {
            return Err("standby state lock poisoned".to_owned());
        };

        crate::log::info(
            "power",
            &format!(
                "entered low-power standby (reason={reason}, usb_vbus={}, ports={ports_n})",
                if usb_off { "off" } else { "unchanged" }
            ),
        );
        Ok(self.snapshot(false))
    }

    /// Wake immediately from low-power standby (idempotent; also resets inactivity timer when active).
    /// Returns `(woke_from_standby, snapshot)`.
    pub fn wake(&self, reason: &str) -> (bool, StandbySnapshot) {
        let Ok(_tx) = self.transition_lock.lock() else {
            return (false, self.snapshot(false));
        };
        self.wake_locked(reason)
    }

    /// Synchronize with `transition_lock` and inhibit physical wake (used before shutdown).
    /// Must never be called while holding `HubState` lock.
    pub fn inhibit_physical_wake(&self) {
        let _tx = self.transition_lock.lock();
        self.physical_wake_inhibited.store(true, Ordering::Release);
    }

    /// Synchronize with `transition_lock` and re-allow physical wake (after a rejected/failed
    /// shutdown attempt). Must never be called while holding `HubState` lock.
    pub fn allow_physical_wake(&self) {
        let _tx = self.transition_lock.lock();
        self.physical_wake_inhibited.store(false, Ordering::Release);
    }

    /// Lock-free flag toggle safe to call under `HubState` lock alongside `operator_shutdown_initiated`.
    pub fn set_physical_wake_inhibited_flag(&self, inhibit: bool) {
        self.physical_wake_inhibited
            .store(inhibit, Ordering::Release);
    }

    /// Wake from low-power standby only if the rover is still in the exact
    /// settled standby `expected_epoch` that triggered the wake and physical wake
    /// has not been inhibited (e.g. by host shutdown).
    pub fn wake_if_epoch(&self, expected_epoch: u64, reason: &str) -> (bool, StandbySnapshot) {
        let Ok(_tx) = self.transition_lock.lock() else {
            return (false, self.snapshot(false));
        };
        if self.physical_wake_inhibited.load(Ordering::Acquire)
            || expected_epoch == 0
            || self.settled_standby_epoch.load(Ordering::Acquire) != expected_epoch
        {
            return (false, self.snapshot(false));
        }
        self.wake_locked(reason)
    }

    fn wake_locked(&self, reason: &str) -> (bool, StandbySnapshot) {
        if self.inner.lock().is_ok_and(|g| g.host_poweroff_finalized) {
            return (false, self.snapshot(false));
        }
        let was_standby = self.standby_requested.load(Ordering::Acquire);
        if !was_standby {
            self.note_activity();
            return (false, self.snapshot(false));
        }

        let (standby_s, usb_was_off) = if let Ok(mut g) = self.inner.lock() {
            let usb_was_off = g.usb_control.is_vbus_off();
            if usb_was_off {
                g.usb_control.restore_all();
            }
            let standby_s = g
                .entered_at
                .take()
                .map_or(0.0, |t| t.elapsed().as_secs_f64());
            g.mode = PowerMode::Active;
            g.last_activity = Instant::now();
            g.wake_grace_until = Some(Instant::now() + WAKE_GRACE_DURATION);
            g.last_reason = Some(format!("wake:{reason}"));
            (standby_s, usb_was_off)
        } else {
            (0.0, false)
        };

        self.settled_standby_epoch.store(0, Ordering::Release);
        self.active_entry_attempt.store(0, Ordering::Release);
        // Release USB workers AFTER VBUS has been restored.
        self.standby_requested.store(false, Ordering::Release);

        crate::log::info(
            "power",
            &format!(
                "woke from low-power standby (reason={reason}, standby={standby_s:.1}s, usb_vbus={})",
                if usb_was_off { "restored" } else { "unchanged" }
            ),
        );
        (true, self.snapshot(false))
    }

    /// Claim a unique generation token for an initiated host `systemctl poweroff` attempt.
    ///
    /// Lock-free so callers may invoke it while holding `HubState::lock()`. Inhibits physical
    /// wakes and marks host poweroff pending until either `finish_daemon_shutdown()` finalizes
    /// terminal USB VBUS shutoff or `cancel_host_poweroff(gen)` rolls back this exact attempt.
    pub fn begin_host_poweroff(&self) -> u64 {
        let attempt_gen = self
            .poweroff_attempt_seq
            .fetch_add(1, Ordering::AcqRel)
            .saturating_add(1);
        self.active_poweroff_gen
            .store(attempt_gen, Ordering::Release);
        self.physical_wake_inhibited.store(true, Ordering::Release);
        attempt_gen
    }

    /// Roll back a failed host poweroff attempt ONLY if `attempt_gen` is still the active attempt
    /// and terminal shutdown has not already finalized. Safe to call outside `HubState::lock()`.
    pub fn cancel_host_poweroff(&self, attempt_gen: u64) -> bool {
        let Ok(_tx) = self.transition_lock.lock() else {
            return false;
        };
        if self.inner.lock().is_ok_and(|g| g.host_poweroff_finalized) {
            return false;
        }
        if self
            .active_poweroff_gen
            .compare_exchange(attempt_gen, 0, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
        {
            self.physical_wake_inhibited.store(false, Ordering::Release);
            true
        } else {
            false
        }
    }

    /// Lock-free rollback for synchronous mock-hook failures under `HubState::lock()`.
    pub fn cancel_host_poweroff_flag(&self, attempt_gen: u64) -> bool {
        if self
            .active_poweroff_gen
            .compare_exchange(attempt_gen, 0, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
        {
            self.physical_wake_inhibited.store(false, Ordering::Release);
            true
        } else {
            false
        }
    }

    pub fn is_host_poweroff_pending(&self) -> bool {
        self.active_poweroff_gen.load(Ordering::Acquire) != 0
    }

    /// Unconditionally restore USB VBUS on daemon shutdown.
    pub fn restore_on_shutdown(&self) {
        self.settled_standby_epoch.store(0, Ordering::Release);
        if let Ok(mut g) = self.inner.lock()
            && g.usb_control.is_vbus_off()
        {
            g.usb_control.restore_all();
        }
    }

    /// Finalize Pi 5 USB VBUS state once all USB sensor workers have exited during daemon shutdown.
    ///
    /// During normal daemon restarts (`systemctl restart moused`), restores USB VBUS if standby had
    /// disabled it. During an initiated host poweroff (`systemctl poweroff`), enters a terminal
    /// poweroff state that cuts Pi 5 root-hub USB VBUS, suppresses destructor restoration, and
    /// rejects late wakes so the LD19 LiDAR and touch console stay powered down with the Pi.
    pub fn finish_daemon_shutdown(&self) {
        let _tx = self.transition_lock.lock();
        if !self.is_host_poweroff_pending() {
            self.restore_on_shutdown();
            return;
        }
        self.settled_standby_epoch.store(0, Ordering::Release);
        self.physical_wake_inhibited.store(true, Ordering::Release);
        if let Ok(mut g) = self.inner.lock() {
            g.host_poweroff_finalized = true;
            g.usb_control.set_keep_off_on_drop(true);
            let ports_n = g.usb_control.port_count();
            if ports_n > 0 && !g.usb_control.is_vbus_off() {
                match g.usb_control.set_disabled(true) {
                    Ok(n) => crate::log::info(
                        "power",
                        &format!("cut USB VBUS on {n}/{ports_n} ports for host poweroff"),
                    ),
                    Err(err) => crate::log::warn(
                        "power",
                        &format!("could not cut USB VBUS for host poweroff: {err}"),
                    ),
                }
            }
        }
    }

    pub fn snapshot(&self, busy: bool) -> StandbySnapshot {
        let Ok(g) = self.inner.lock() else {
            return StandbySnapshot {
                mode: PowerMode::Active,
                usb_vbus_off: false,
                usb_ports_controlled: 0,
                idle_standby_secs: 0,
                idle_for_s: 0.0,
                idle_remaining_s: None,
                standby_for_s: None,
                entries_total: 0,
                last_reason: None,
            };
        };
        let idle_for_s = if busy || g.mode == PowerMode::Standby {
            0.0
        } else {
            (g.last_activity.elapsed().as_secs_f64() * 10.0).round() / 10.0
        };
        let idle_remaining_s = if g.mode == PowerMode::Active && g.idle_standby_secs > 0 && !busy {
            let rem =
                (g.idle_standby_secs as f64 - g.last_activity.elapsed().as_secs_f64()).max(0.0);
            Some((rem * 10.0).round() / 10.0)
        } else {
            None
        };
        let standby_for_s = g
            .entered_at
            .map(|t| (t.elapsed().as_secs_f64() * 10.0).round() / 10.0);
        StandbySnapshot {
            mode: g.mode,
            usb_vbus_off: g.usb_control.is_vbus_off(),
            usb_ports_controlled: g.usb_control.port_count(),
            idle_standby_secs: g.idle_standby_secs,
            idle_for_s,
            idle_remaining_s,
            standby_for_s,
            entries_total: g.entries_total,
            last_reason: g.last_reason.clone(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn discovers_only_root_hub_port_disable_files_not_external_hubs() {
        let dir = std::env::temp_dir().join(format!(
            "moused-usb-disc-{}-{}",
            std::process::id(),
            Instant::now().elapsed().as_nanos()
        ));
        let root1 = dir.join("1-0:1.0").join("usb1-port1");
        let root3 = dir.join("3-0:1.0").join("usb3-port2");
        let ext_hub = dir.join("3-1:1.0").join("3-1-port1");
        fs::create_dir_all(&root1).unwrap();
        fs::create_dir_all(&root3).unwrap();
        fs::create_dir_all(&ext_hub).unwrap();
        fs::write(root1.join("disable"), "0\n").unwrap();
        fs::write(root3.join("disable"), "0\n").unwrap();
        fs::write(ext_hub.join("disable"), "0\n").unwrap();

        let ctrl = UsbPortPowerControl::discover_in(&dir);
        assert_eq!(ctrl.port_count(), 2);
        assert!(ctrl.paths.contains(&root1.join("disable")));
        assert!(ctrl.paths.contains(&root3.join("disable")));
        assert!(!ctrl.paths.contains(&ext_hub.join("disable")));

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn usb_power_control_rolls_back_on_error_and_restores_on_drop() {
        let dir = std::env::temp_dir().join(format!(
            "moused-usb-ctrl-{}-{}",
            std::process::id(),
            Instant::now().elapsed().as_nanos()
        ));
        fs::create_dir_all(&dir).unwrap();
        let p1 = dir.join("port1_disable");
        let p2 = dir.join("port2_disable");
        let missing = dir.join("missing_dir").join("disable");
        fs::write(&p1, "0\n").unwrap();
        fs::write(&p2, "0\n").unwrap();

        // Failing on a later port must roll p1 back to "0\n".
        let mut failing = UsbPortPowerControl::from_paths(vec![p1.clone(), missing]);
        assert!(failing.set_disabled(true).is_err());
        assert!(!failing.is_vbus_off());
        assert_eq!(fs::read_to_string(&p1).unwrap(), "0\n");

        // Dropping a controller while VBUS is off must automatically write "0\n" to every port.
        {
            let mut ctrl = UsbPortPowerControl::from_paths(vec![p1.clone(), p2.clone()]);
            assert_eq!(ctrl.set_disabled(true).unwrap(), 2);
            assert!(ctrl.is_vbus_off());
            assert_eq!(fs::read_to_string(&p1).unwrap(), "1\n");
            assert_eq!(fs::read_to_string(&p2).unwrap(), "1\n");
        }
        assert_eq!(fs::read_to_string(&p1).unwrap(), "0\n");
        assert_eq!(fs::read_to_string(&p2).unwrap(), "0\n");

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn standby_coordinator_waits_for_worker_pause_toggles_usb_and_wakes_cleanly() {
        let dir = std::env::temp_dir().join(format!(
            "moused-standby-coord-{}-{}",
            std::process::id(),
            Instant::now().elapsed().as_nanos()
        ));
        fs::create_dir_all(&dir).unwrap();
        let p1 = dir.join("usb1_disable");
        fs::write(&p1, "0\n").unwrap();

        let ctrl = UsbPortPowerControl::from_paths(vec![p1.clone()]);
        let coord = Arc::new(StandbyCoordinator::new(1, ctrl, true, false, true));
        let stop = Arc::new(AtomicBool::new(false));

        // Busy activity resets idle timer.
        assert!(!coord.should_auto_standby(true));
        let snap0 = coord.snapshot(false);
        assert_eq!(snap0.mode, PowerMode::Active);
        assert!(!snap0.usb_vbus_off);
        assert_eq!(snap0.usb_ports_controlled, 1);

        // Simulate workers acknowledging standby 40 ms after standby_requested flips true.
        let c_bg = Arc::clone(&coord);
        let worker_sim = thread::spawn(move || {
            while !c_bg.is_standby() {
                thread::sleep(Duration::from_millis(5));
            }
            // Before workers ack, USB port must still be powered on ("0\n").
            thread::sleep(Duration::from_millis(40));
            c_bg.set_lidar_paused(true);
            c_bg.set_acoustic_paused(true);
        });

        let cam_stopped = Arc::new(AtomicBool::new(false));
        let cam_stopped_c = Arc::clone(&cam_stopped);
        let snap1 = coord
            .enter_standby(
                "operator",
                move || cam_stopped_c.store(true, Ordering::Relaxed),
                || false,
                &stop,
            )
            .unwrap();
        worker_sim.join().unwrap();

        assert!(cam_stopped.load(Ordering::Relaxed));
        assert_eq!(snap1.mode, PowerMode::Standby);
        assert!(snap1.usb_vbus_off);
        assert_eq!(snap1.entries_total, 1);
        assert_eq!(fs::read_to_string(&p1).unwrap(), "1\n");

        // Wake restores USB VBUS to "0\n" BEFORE clearing standby_requested and enters grace window.
        let (woke, snap2) = coord.wake("tcp_client");
        assert!(woke);
        assert_eq!(snap2.mode, PowerMode::Active);
        assert!(!snap2.usb_vbus_off);
        assert!(!coord.is_standby());
        assert!(coord.in_wake_grace());
        assert_eq!(fs::read_to_string(&p1).unwrap(), "0\n");

        // Second wake while already active is a clean no-op.
        let (woke2, _) = coord.wake("operator");
        assert!(!woke2);

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn standby_coordinator_settled_epoch_and_wake_if_epoch_reject_stale_epochs() {
        let dir = std::env::temp_dir().join(format!(
            "moused-standby-epoch-{}-{}",
            std::process::id(),
            Instant::now().elapsed().as_nanos()
        ));
        fs::create_dir_all(&dir).unwrap();
        let p1 = dir.join("usb1_disable");
        fs::write(&p1, "0\n").unwrap();

        let coord = StandbyCoordinator::new(
            1,
            UsbPortPowerControl::from_paths(vec![p1.clone()]),
            false,
            false,
            false,
        );
        let stop = AtomicBool::new(false);
        assert_eq!(coord.settled_standby_epoch(), None);

        coord
            .enter_standby("operator", || {}, || false, &stop)
            .unwrap();
        assert_eq!(coord.settled_standby_epoch(), Some(1));
        assert!(!coord.wake_if_epoch(0, "wheel_nudge").0);
        assert!(!coord.wake_if_epoch(2, "wheel_nudge").0);
        assert_eq!(coord.settled_standby_epoch(), Some(1));

        let (woke1, snap1) = coord.wake_if_epoch(1, "wheel_nudge");
        assert!(woke1);
        assert_eq!(snap1.last_reason.as_deref(), Some("wake:wheel_nudge"));
        assert_eq!(coord.settled_standby_epoch(), None);

        coord
            .enter_standby("idle_timeout", || {}, || false, &stop)
            .unwrap();
        assert_eq!(coord.settled_standby_epoch(), Some(2));
        // A stale trigger from epoch 1 must NEVER wake epoch 2.
        assert!(!coord.wake_if_epoch(1, "wheel_nudge").0);
        assert_eq!(coord.settled_standby_epoch(), Some(2));
        assert_eq!(fs::read_to_string(&p1).unwrap(), "1\n");

        let (woke2, snap2) = coord.wake_if_epoch(2, "pickup_tilt");
        assert!(woke2);
        assert_eq!(snap2.last_reason.as_deref(), Some("wake:pickup_tilt"));
        assert_eq!(fs::read_to_string(&p1).unwrap(), "0\n");

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn physical_wake_wheel_nudge_requires_arm_delay_and_two_confirmed_frames() {
        let mut det = PhysicalWakeDetector::new();
        let flat = Some([0.0, 0.0, 8_800.0]);
        let mut seq = 1u64;
        let mut dev_ms = 10_000u64;
        let mut gn = 100u64;
        let mut mk = |mono_ms: u64, pos: (f64, f64), accel: Option<[f64; 3]>| {
            seq += 1;
            dev_ms += 50;
            gn += 3;
            PhysicalWakeSample {
                mono_ms,
                wheel_pos_cm: pos,
                accel_raw: accel,
                device_seq: Some(seq),
                device_ms: Some(dev_ms),
                imu_gyro_samples: Some(gn),
            }
        };

        // Frames inside the 600 ms post-standby arming window never trigger even if coasting.
        for (i, pos) in [0.0, 0.5, 1.8, 2.5].into_iter().enumerate() {
            assert_eq!(
                det.observe(1, mk(1_000 + i as u64 * 150, (pos, 0.0), flat)),
                None
            );
        }

        // Still coasting at t=1650..1750 -> baseline waits until 2 quiet frames (<= 0.15 cm).
        assert_eq!(det.observe(1, mk(1_650, (3.0, 0.0), flat)), None);
        assert_eq!(det.observe(1, mk(1_700, (3.4, 0.0), flat)), None);
        // Two stationary frames lock baseline at (3.45, 0.0).
        assert_eq!(det.observe(1, mk(1_750, (3.45, 0.0), flat)), None);

        // Small tooth jitter (+0.08 cm) and single-frame corrupted spike (+5.0 cm) do NOT wake.
        assert_eq!(det.observe(1, mk(1_800, (3.53, 0.0), flat)), None);
        assert_eq!(det.observe(1, mk(1_850, (8.5, 0.0), flat)), None);
        assert_eq!(det.observe(1, mk(1_900, (3.45, 0.0), flat)), None);

        // B2: Duplicated report with identical seq & ms must NOT satisfy both confirmation frames.
        let first_nudge = mk(1_950, (3.45, 1.6), None);
        assert_eq!(det.observe(1, first_nudge), None);
        assert_eq!(
            det.observe(
                1,
                PhysicalWakeSample {
                    mono_ms: 2_000,
                    ..first_nudge
                }
            ),
            None,
            "duplicate seq/ms report must not confirm wheel nudge"
        );

        // Second distinct frame confirms and triggers WheelNudge.
        assert_eq!(
            det.observe(1, mk(2_050, (3.45, 1.9), None))
                .map(|t| t.reason),
            Some(PhysicalWakeReason::WheelNudge)
        );
    }

    #[test]
    fn physical_wake_rejects_gap_reset_frozen_imu_short_dev_time_shaking_and_mid_confirm_epoch_switch()
     {
        let mut det = PhysicalWakeDetector::new();
        let flat = Some([0.0, 0.0, 8_800.0]);
        let tilted = Some([4_400.0, 0.0, 7_620.0]); // 30 deg

        // Arm baseline at wheel=6.0 cm, flat gravity, seq=10, dev_ms=4000, gn=100.
        for i in 0..20u64 {
            assert_eq!(
                det.observe(
                    1,
                    PhysicalWakeSample {
                        mono_ms: 1_000 + i * 50,
                        wheel_pos_cm: (6.0, 6.0),
                        accel_raw: flat,
                        device_seq: Some(10 + i),
                        device_ms: Some(4_000 + i * 50),
                        imu_gyro_samples: Some(100 + i * 3),
                    }
                ),
                None
            );
        }

        // B1: Gap > 500 ms + silent ESP32 reset (encoders 6.0 -> 0.0, small ms regression 4950 -> 4000)
        // must invalidate baselines and restart arming instead of firing wheel_nudge.
        for i in 0..4u64 {
            assert_eq!(
                det.observe(
                    1,
                    PhysicalWakeSample {
                        mono_ms: 6_100 + i * 50,
                        wheel_pos_cm: (0.0, 0.0),
                        accel_raw: flat,
                        device_seq: Some(i),
                        device_ms: Some(4_000 + i * 50),
                        imu_gyro_samples: Some(10 + i * 3),
                    }
                ),
                None,
                "post-gap silent ESP32 reset must not trigger wheel_nudge"
            );
        }

        // Re-arm cleanly at (0.0, 0.0) and flat gravity.
        for i in 4..24u64 {
            assert_eq!(
                det.observe(
                    1,
                    PhysicalWakeSample {
                        mono_ms: 6_100 + i * 50,
                        wheel_pos_cm: (0.0, 0.0),
                        accel_raw: flat,
                        device_seq: Some(i),
                        device_ms: Some(4_000 + i * 50),
                        imu_gyro_samples: Some(10 + i * 3),
                    }
                ),
                None
            );
        }

        // B2: Frozen `gn` (same imu_gyro_samples) with repeated tilted accel must NEVER wake.
        for i in 24..40u64 {
            assert_eq!(
                det.observe(
                    1,
                    PhysicalWakeSample {
                        mono_ms: 6_100 + i * 50,
                        wheel_pos_cm: (0.0, 0.0),
                        accel_raw: tilted,
                        device_seq: Some(i),
                        device_ms: Some(4_000 + i * 50),
                        imu_gyro_samples: Some(10 + 23 * 3),
                    }
                ),
                None,
                "frozen DMP gn must not satisfy pickup_tilt"
            );
        }

        // B2: 5 tilted samples spanning >= 400 ms host time but only 200 ms device time must NOT wake.
        for (idx, (host_off, dev_off)) in
            [(0u64, 0u64), (100, 50), (200, 100), (300, 150), (450, 200)]
                .into_iter()
                .enumerate()
        {
            assert_eq!(
                det.observe(
                    1,
                    PhysicalWakeSample {
                        mono_ms: 8_150 + host_off,
                        wheel_pos_cm: (0.0, 0.0),
                        accel_raw: tilted,
                        device_seq: Some(40 + idx as u64),
                        device_ms: Some(6_050 + dev_off),
                        imu_gyro_samples: Some(100 + idx as u64 * 3),
                    }
                ),
                None,
                "short device elapsed time must not satisfy pickup_tilt"
            );
        }

        // Q2: Alternating +-4000 horizontal shaking at az=8800 must NOT satisfy pickup_tilt.
        for i in 0..16u64 {
            let ax = if i % 2 == 0 { 4_000.0 } else { -4_000.0 };
            assert_eq!(
                det.observe(
                    1,
                    PhysicalWakeSample {
                        mono_ms: 8_650 + i * 50,
                        wheel_pos_cm: (0.0, 0.0),
                        accel_raw: Some([ax, 0.0, 8_800.0]),
                        device_seq: Some(50 + i),
                        device_ms: Some(6_300 + i * 50),
                        imu_gyro_samples: Some(120 + i * 3),
                    }
                ),
                None,
                "alternating horizontal vibration must not trigger pickup_tilt"
            );
        }

        // Q2: Mid-confirmation epoch switch resets partial wheel confirmation cleanly.
        assert_eq!(
            det.observe(
                1,
                PhysicalWakeSample {
                    mono_ms: 9_450,
                    wheel_pos_cm: (2.0, 0.0),
                    accel_raw: flat,
                    device_seq: Some(70),
                    device_ms: Some(7_100),
                    imu_gyro_samples: Some(200),
                }
            ),
            None
        );
        assert_eq!(
            det.observe(
                2,
                PhysicalWakeSample {
                    mono_ms: 9_500,
                    wheel_pos_cm: (2.2, 0.0),
                    accel_raw: flat,
                    device_seq: Some(71),
                    device_ms: Some(7_150),
                    imu_gyro_samples: Some(203),
                }
            ),
            None,
            "switching standby epoch mid-confirmation must reset detector"
        );
    }

    #[test]
    fn physical_wake_pickup_tilt_uses_relative_baseline_rejects_impacts_and_arms_hold() {
        let mut det = PhysicalWakeDetector::new();
        // Parked on a steady 30 deg slope: gravity vector rotated 30 deg from Z.
        let rad30 = 30.0_f64.to_radians();
        let parked_slope = [8_800.0 * rad30.sin(), 0.0, 8_800.0 * rad30.cos()];
        let mut seq = 1u64;
        let mut dev_ms = 1_000u64;
        let mut gn = 10u64;
        let mut mk = |mono_ms: u64, accel: [f64; 3]| {
            seq += 1;
            dev_ms += 50;
            gn += 3;
            PhysicalWakeSample {
                mono_ms,
                wheel_pos_cm: (0.0, 0.0),
                accel_raw: Some(accel),
                device_seq: Some(seq),
                device_ms: Some(dev_ms),
                imu_gyro_samples: Some(gn),
            }
        };

        // Arm after 600 ms and lock 5-frame accel baseline at 30 deg slope.
        for i in 0..20u64 {
            assert_eq!(
                det.observe(1, mk(1_000 + i * 50, parked_slope)),
                None,
                "steady parked slope must never wake"
            );
        }

        // Brief 250 ms wobble (+30 deg further tilt) does NOT meet 400 ms sustain.
        let rad60 = 60.0_f64.to_radians();
        let tilted_further = [8_800.0 * rad60.sin(), 0.0, 8_800.0 * rad60.cos()];
        for i in 0..5u64 {
            assert_eq!(det.observe(1, mk(2_000 + i * 50, tilted_further)), None);
        }
        assert_eq!(det.observe(1, mk(2_250, parked_slope)), None);

        // Impact spike (2.5 g norm) rotated 60 deg is rejected by norm plausibility band.
        let impact_spike = [22_000.0 * rad60.sin(), 0.0, 22_000.0 * rad60.cos()];
        for i in 0..10u64 {
            assert_eq!(det.observe(1, mk(2_300 + i * 50, impact_spike)), None);
        }

        // Sustained 30 deg tilt relative to parked baseline triggers at >= 400 ms.
        let mut trigger = None;
        for i in 0..12u64 {
            if let Some(t) = det.observe(1, mk(2_850 + i * 50, tilted_further)) {
                trigger = Some(t);
                assert!(i * 50 >= PICKUP_TILT_SUSTAIN_MS);
                break;
            }
        }
        let trigger = trigger.expect("sustained pickup tilt must wake");
        assert_eq!(trigger.reason, PhysicalWakeReason::PickupTilt);

        // Q1: Provisional pickup hold stays armed while tilted or under ToF drop, and clears once
        // placed flat & stationary with fresh advancing IMU samples for >= 400 ms.
        let mut hold = PickupWakeHold::new();
        hold.arm(trigger.parked_gravity_unit);
        assert!(hold.is_active());
        let flat = [0.0, 0.0, 8_800.0];
        // Still tilted -> stays active.
        for i in 0..10u64 {
            hold.observe(
                4_000 + i * 50,
                true,
                false,
                false,
                Some(tilted_further),
                Some(200 + i),
                Some(10_000 + i * 50),
                Some(500 + i * 3),
            );
            assert!(hold.is_active());
        }
        // Level in midair (ToF drop active) -> stays active.
        for i in 10..20u64 {
            hold.observe(
                4_000 + i * 50,
                true,
                true,
                false,
                Some(flat),
                Some(200 + i),
                Some(10_000 + i * 50),
                Some(500 + i * 3),
            );
            assert!(hold.is_active());
        }
        // Placed flat & stationary with no ToF drop -> clears after >= 400 ms.
        for i in 20..32u64 {
            hold.observe(
                4_000 + i * 50,
                true,
                false,
                false,
                Some(flat),
                Some(200 + i),
                Some(10_000 + i * 50),
                Some(500 + i * 3),
            );
        }
        assert!(!hold.is_active());
    }

    #[test]
    fn standby_elapsed_secs_tracks_minutes_and_resets_on_wake() {
        let stop = AtomicBool::new(false);
        let coord =
            StandbyCoordinator::new(0, UsbPortPowerControl::disabled(), false, false, false);
        assert_eq!(coord.standby_elapsed_secs(), 0);
        coord
            .enter_standby("operator", || {}, || false, &stop)
            .unwrap();
        assert!(coord.is_standby());
        // Backdate entered_at to simulate 14 minutes + 5 seconds in standby.
        {
            let mut g = coord.inner.lock().unwrap();
            g.entered_at = Instant::now().checked_sub(Duration::from_secs(14 * 60 + 5));
        }
        assert!(coord.standby_elapsed_secs() >= 14 * 60);
        assert_eq!(coord.standby_elapsed_secs() / 60, 14);
        let (woke, _) = coord.wake("operator");
        assert!(woke);
        assert_eq!(coord.standby_elapsed_secs(), 0);
        coord
            .enter_standby("operator", || {}, || false, &stop)
            .unwrap();
        assert!(coord.standby_elapsed_secs() < 5);
    }

    #[test]
    fn finish_daemon_shutdown_restores_on_restart_and_cuts_usb_on_host_poweroff() {
        let dir = std::env::temp_dir().join(format!(
            "mouse-standby-poweroff-test-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        fs::create_dir_all(&dir).unwrap();
        let port_file = dir.join("disable");
        fs::write(&port_file, "0\n").unwrap();

        // 1. Normal daemon exit restores USB VBUS if standby had disabled it.
        let stop = AtomicBool::new(false);
        let coord = StandbyCoordinator::new(
            0,
            UsbPortPowerControl::from_paths(vec![port_file.clone()]),
            false,
            false,
            false,
        );
        coord
            .enter_standby("operator", || {}, || false, &stop)
            .unwrap();
        assert_eq!(fs::read_to_string(&port_file).unwrap().trim(), "1");
        coord.finish_daemon_shutdown();
        assert_eq!(
            fs::read_to_string(&port_file).unwrap().trim(),
            "0",
            "normal daemon restart must restore USB VBUS"
        );

        // 2. Host poweroff exit cuts USB VBUS when active, rejects late wakes, and keeps VBUS
        //    off even after dropping the final coordinator / UsbPortPowerControl owner (B5).
        let coord_off = StandbyCoordinator::new(
            0,
            UsbPortPowerControl::from_paths(vec![port_file.clone()]),
            false,
            false,
            false,
        );
        let gen1 = coord_off.begin_host_poweroff();
        let gen2 = coord_off.begin_host_poweroff();
        assert!(
            !coord_off.cancel_host_poweroff(gen1),
            "N3: stale failed shutdown gen must not cancel newer poweroff attempt"
        );
        assert!(coord_off.is_host_poweroff_pending());
        coord_off.finish_daemon_shutdown();
        assert_eq!(
            fs::read_to_string(&port_file).unwrap().trim(),
            "1",
            "host poweroff must cut USB VBUS so LD19/console turn off"
        );
        let (late_woke, _) = coord_off.wake("late_client");
        assert!(
            !late_woke,
            "B5: late wake must be rejected after terminal poweroff"
        );
        assert!(!coord_off.cancel_host_poweroff(gen2));
        drop(coord_off);
        assert_eq!(
            fs::read_to_string(&port_file).unwrap().trim(),
            "1",
            "B5: dropping UsbPortPowerControl after host poweroff must NOT restore VBUS"
        );

        let _ = fs::remove_dir_all(&dir);
    }
}
