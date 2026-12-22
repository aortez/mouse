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
const FULL_V: f64 = 12.50;
const FULL_FLAT_SLOPE_V_PER_MIN: f64 = 0.015;
const FULL_HOLD_MS: u64 = 120_000;
const SLOPE_MIN_SPAN_MS: u64 = 45_000;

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
    /// Integrated DC bus watt-hours (`Wh`) during the current cycle (when INA219 is present).
    #[serde(default)]
    pub cycle_wh: f64,
}

pub struct PowerTracker {
    snapshot: PowerSnapshot,
    /// Smoothed voltage updated strictly during settled idle periods (immune to motor load sag).
    idle_ema_v: f64,
    /// 1 Hz rolling `(mono_ms, idle_ema_v)` history over the last 120 seconds (idle samples only).
    idle_history: VecDeque<(u64, f64)>,
    last_history_ms: Option<u64>,
    idle_since_ms: Option<u64>,
    full_since_ms: Option<u64>,
    pending_level: Option<(BatteryLevel, u64)>,
    cycle_started_ms: u64,
    prev_sample_ms: Option<u64>,
    events: VecDeque<PowerEvent>,
    event_counts: [u64; 7],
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
            snapshot: PowerSnapshot::default(),
            idle_ema_v: 0.0,
            idle_history: VecDeque::with_capacity(128),
            last_history_ms: None,
            idle_since_ms: None,
            full_since_ms: None,
            pending_level: None,
            cycle_started_ms: 0,
            prev_sample_ms: None,
            events: VecDeque::with_capacity(MAX_EVENTS),
            event_counts: [0; 7],
            log_path,
        }
    }

    pub fn snapshot(&self) -> PowerSnapshot {
        self.snapshot.clone()
    }

    pub fn events(&self) -> Vec<PowerEvent> {
        self.events.iter().cloned().collect()
    }

    pub fn event_counts(&self) -> [(PowerEventKind, u64); 7] {
        [
            (PowerEventKind::Boot, self.event_counts[0]),
            (PowerEventKind::ChargerAttached, self.event_counts[1]),
            (PowerEventKind::ChargerDetached, self.event_counts[2]),
            (PowerEventKind::ChargeFull, self.event_counts[3]),
            (PowerEventKind::BatteryLow, self.event_counts[4]),
            (PowerEventKind::BatteryCritical, self.event_counts[5]),
            (PowerEventKind::BatteryRecovered, self.event_counts[6]),
        ]
    }

    pub fn latest_event(&self) -> Option<&PowerEvent> {
        self.events.back()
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
            self.snapshot = PowerSnapshot {
                state: if v_volts >= CHARGER_HIGH_V {
                    PowerState::Charging
                } else {
                    PowerState::Discharging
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
            };
            self.idle_ema_v = v_volts;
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
                        "initial {:.2} V ({}, {})",
                        v_volts,
                        self.snapshot.state.as_str(),
                        self.snapshot.level.as_str()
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
        } else {
            let idle_start = *self.idle_since_ms.get_or_insert(mono_ms);
            let idle_for_ms = mono_ms.saturating_sub(idle_start);
            if idle_for_ms >= IDLE_SETTLE_MS {
                self.idle_ema_v = 0.70 * self.idle_ema_v + 0.30 * v_volts;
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
        emitted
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

        match self.snapshot.state {
            PowerState::Unknown | PowerState::Discharging => {
                let jump_trigger = short_jump_v
                    .filter(|&(dv, _)| dv >= CHARGER_JUMP_V)
                    .map(|(dv, vp)| (vp, format!("+{dv:.2} V jump")));
                let high_trigger = (ema >= CHARGER_HIGH_V && slope_v_per_min >= -0.02)
                    .then(|| (ema, format!("bus {:.2} V >= {:.2} V", ema, CHARGER_HIGH_V)));
                let slope_trigger = (slope_v_per_min >= CHARGER_RISE_V_PER_MIN)
                    .then(|| (ema, format!("rising {:+.2} V/min", slope_v_per_min)));

                if let Some((prev_v, reason)) = jump_trigger.or(high_trigger).or(slope_trigger) {
                    let summary = self.format_cycle_summary("discharged", prev_v);
                    self.snapshot.state = PowerState::Charging;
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
            }
            PowerState::Charging | PowerState::Full => {
                let drop_trigger = short_jump_v
                    .filter(|&(dv, _)| dv <= DETACH_DROP_V)
                    .map(|(dv, vp)| (vp, format!("{dv:.2} V drop")));
                let fall_trigger = (ema < 12.20 && slope_v_per_min <= DETACH_FALL_V_PER_MIN)
                    .then(|| (ema, format!("falling {:+.2} V/min", slope_v_per_min)));

                if let Some((prev_v, reason)) = drop_trigger.or(fall_trigger) {
                    let summary = self.format_cycle_summary("on charger", prev_v);
                    self.snapshot.state = PowerState::Discharging;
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
                } else if self.snapshot.state == PowerState::Charging {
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

    fn reset_cycle(&mut self, mono_ms: u64, start_v: f64) {
        self.cycle_started_ms = mono_ms;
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

fn append_jsonl_rotating(
    path: &Path,
    ev: &PowerEvent,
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
        // Boot at 11.20 V idle.
        let boot = tracker.observe(t, 1_700_000_000, 11.20, true);
        assert_eq!(boot.len(), 1);
        assert_eq!(boot[0].kind, PowerEventKind::Boot);
        assert_eq!(tracker.snapshot().state, PowerState::Discharging);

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
        assert_eq!(tracker.snapshot().state, PowerState::Discharging);

        // Plug in AC charger while idle: voltage jumps 11.20 -> 11.75 V (+0.55 V).
        let mut attached = false;
        for _ in 0..16 {
            t += 500;
            let evs = tracker.observe(t, 1_700_000_000 + t / 1000, 11.75, true);
            if evs
                .iter()
                .any(|e| e.kind == PowerEventKind::ChargerAttached)
            {
                attached = true;
            }
        }
        assert!(attached, "expected ChargerAttached on +0.55 V idle jump");
        assert_eq!(tracker.snapshot().state, PowerState::Charging);

        // Wait 10 s at 11.80 V, then unplug AC charger: voltage drops 11.80 -> 11.35 V (-0.45 V).
        for _ in 0..20 {
            t += 500;
            let _ = tracker.observe(t, 1_700_000_000 + t / 1000, 11.80, true);
        }
        let mut detached = false;
        for _ in 0..16 {
            t += 500;
            let evs = tracker.observe(t, 1_700_000_000 + t / 1000, 11.35, true);
            if evs
                .iter()
                .any(|e| e.kind == PowerEventKind::ChargerDetached)
            {
                detached = true;
            }
        }
        assert!(detached, "expected ChargerDetached on -0.45 V idle drop");
        assert_eq!(tracker.snapshot().state, PowerState::Discharging);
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
}
