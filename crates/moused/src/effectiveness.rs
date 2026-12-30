//! Continuous Pi-local motion effectiveness monitor for `moused` (#19).
//!
//! Wraps the deterministic trailing-window observer in `mouse_sim::effectiveness`
//! with:
//! - Persistence gating (`PERSIST_MS = 250 ms` on top of the `500 ms` trailing window)
//!   so brief carpet/turn disturbances do not false-alarm on healthy completions.
//! - Explicit stage separation between observation (`ObserveOnly`) and validated
//!   protective stopping (`ProtectValidated`, which currently only triggers stops
//!   on sustained `NoEncoderProgress` and keeps all other findings observational).
//! - Rich structured events (`EffectivenessEvent`) recording maneuver, side, onset,
//!   detection delay, estimated displacement, measured vs. expected values, ambiguous
//!   causes, sensor freshness, and outcome.
//! - Deterministic trace replay (`replay_trace_json`) sharing the exact same monitor
//!   logic used live in `MotionSupervisor`.

use std::collections::VecDeque;

use mouse_sim::{
    effectiveness::{Evidence, Fix, Monitor, Observation, Side, State, WINDOW_MS},
    tracking::{GYRO_Z_LSB_PER_CW_DPS, METERS_PER_TICK},
};
use serde::{Deserialize, Serialize};
use serde_json::Value;

/// Effective rolling track width used by `MotionSupervisor` (`m`).
pub const DEFAULT_EFFECTIVE_TRACK_M: f64 = 0.28;
/// Required consecutive finding persistence after the initial `500 ms` trailing window.
/// Validated across 29 recorded floor trials: eliminates transient single-packet and
/// sub-200 ms blips on completed laps while catching persistent timeouts >1.6 s early.
pub const DEFAULT_PERSIST_MS: u64 = 250;
/// Sliding window for commanded differential steering reversal chatter (`ms`).
const STEERING_OSC_WINDOW_MS: u64 = 1_500;
/// Minimum differential wheel command (`|L - R|`, m/s) counted as a steering reversal.
const STEERING_OSC_MIN_DIFF_MPS: f64 = 0.06;
/// Minimum sign reversals within `STEERING_OSC_WINDOW_MS` to flag oscillatory steering.
const STEERING_OSC_MIN_REVERSALS: usize = 4;
/// Maximum endpoint gap when matching a SLAM fix to event onset/confirmation (`ms`).
const DISPLACEMENT_FIX_TOLERANCE_MS: u64 = 250;
/// History retention for onset-to-detection displacement lookups (`ms`).
const HISTORY_HORIZON_MS: u64 = 4_000;

/// Runtime protection policy for motion effectiveness monitoring.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EffectivenessPolicy {
    /// Record and emit structured events without ever altering motor commands.
    ObserveOnly,
    /// Route only empirically validated, high-confidence persistent faults
    /// (`NoEncoderProgress` >= 500 ms window + 250 ms persistence) into stop/settle.
    /// All unvalidated detections remain strictly observational.
    #[default]
    ProtectValidated,
}

impl EffectivenessPolicy {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::ObserveOnly => "observe_only",
            Self::ProtectValidated => "protect_validated",
        }
    }

    pub fn parse(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "observe" | "observe_only" | "observe-only" => Some(Self::ObserveOnly),
            "protect" | "protect_validated" | "protect-validated" => Some(Self::ProtectValidated),
            _ => None,
        }
    }
}

/// Fault classification exposed by `moused` APIs, traces, and replays.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EffectivenessFaultKind {
    NoEncoderProgress,
    WeakTurn,
    LowTranslation,
    UnexpectedYaw,
    OscillatingYaw,
    OscillatorySteering,
    HighEffort,
}

impl EffectivenessFaultKind {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::NoEncoderProgress => "no_encoder_progress",
            Self::WeakTurn => "weak_turn",
            Self::LowTranslation => "low_translation",
            Self::UnexpectedYaw => "unexpected_yaw",
            Self::OscillatingYaw => "oscillating_yaw",
            Self::OscillatorySteering => "oscillatory_steering",
            Self::HighEffort => "high_effort",
        }
    }

    pub fn from_state(state: State) -> Option<Self> {
        match state {
            State::NoEncoderProgress => Some(Self::NoEncoderProgress),
            State::WeakTurn => Some(Self::WeakTurn),
            State::LowTranslation => Some(Self::LowTranslation),
            State::UnexpectedYaw => Some(Self::UnexpectedYaw),
            State::OscillatingYaw => Some(Self::OscillatingYaw),
            State::HighEffort => Some(Self::HighEffort),
            State::Waiting | State::Idle | State::Unknown | State::Consistent => None,
        }
    }

    /// Only empirically validated, high-confidence persistent faults may trigger
    /// a protective stop under `EffectivenessPolicy::ProtectValidated`.
    pub fn is_validated_protective(self) -> bool {
        matches!(self, Self::NoEncoderProgress)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EffectivenessSeverity {
    Warn,
    Critical,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EffectivenessAction {
    Observe,
    ProtectiveStop,
}

impl EffectivenessAction {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Observe => "observe",
            Self::ProtectiveStop => "protective_stop",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EffectivenessOutcome {
    Observing,
    ProtectiveStopTriggered,
    Cleared,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FreshnessState {
    Fresh,
    Stale,
    Unavailable,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct SensorFreshness {
    pub telemetry: FreshnessState,
    pub encoders: FreshnessState,
    pub gyro: FreshnessState,
    pub pwm: FreshnessState,
    pub position_fix: FreshnessState,
}

/// Structured Stage 3 motion effectiveness event exposed in `/motion`, `/status`,
/// `/motion/last-trace`, `StreamEvent::Effectiveness`, and offline replay reports.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct EffectivenessEvent {
    pub id: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step_id: Option<u64>,
    pub maneuver: String,
    pub kind: EffectivenessFaultKind,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub affected_side: Option<Side>,
    pub severity: EffectivenessSeverity,
    pub action: EffectivenessAction,
    /// Host monotonic ms of the first packet in the qualifying trailing window.
    pub onset_ms: u64,
    /// Host monotonic ms of the first packet that satisfied the trailing window.
    pub detected_ms: u64,
    /// Host monotonic ms when the persistence gate cleared (`>= detected_ms + persist_ms`).
    pub confirmed_ms: u64,
    /// Most recent host monotonic ms still matching this fault.
    pub last_seen_ms: u64,
    /// Elapsed ms from `onset_ms` through `last_seen_ms`.
    pub duration_ms: u64,
    /// Latency from `onset_ms` to `confirmed_ms`.
    pub detection_delay_ms: u64,
    /// Estimated chassis displacement (`cm`) from `onset_ms` to `confirmed_ms`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub estimated_displacement_cm: Option<f64>,
    /// `"lidar_slam"`, `"encoders"`, or `"unavailable"`.
    pub displacement_source: String,
    pub evidence: Evidence,
    /// Ambiguous physical causes consistent with the observed sensor discrepancy.
    pub possible_causes: Vec<String>,
    pub sensor_freshness: SensorFreshness,
    pub outcome: EffectivenessOutcome,
    /// Optional live console IMU surface classification when fresh (`<= 1.5 s`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub surface: Option<String>,
    /// Optional live console IMU high-pass vibration RMS (`mg`) when fresh (`<= 1.5 s`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vib_rms_mg: Option<u16>,
    pub detail: String,
}

impl EffectivenessEvent {
    /// Attach fresh console IMU surface/vibration telemetry to an emitted fault event and
    /// highlight rough-surface / carpet-edge resistance as a possible cause when applicable.
    pub fn annotate_surface(&mut self, surface: &str, vib_rms_mg: u16, rough_active: bool) {
        self.surface = Some(surface.to_owned());
        self.vib_rms_mg = Some(vib_rms_mg);
        let rough_hint = rough_active || matches!(surface, "rough" | "bump");
        if rough_hint
            && matches!(
                self.kind,
                EffectivenessFaultKind::LowTranslation
                    | EffectivenessFaultKind::HighEffort
                    | EffectivenessFaultKind::WeakTurn
                    | EffectivenessFaultKind::NoEncoderProgress
                    | EffectivenessFaultKind::UnexpectedYaw
            )
        {
            let cause = format!("rough_surface_or_carpet_edge(surf={surface},vib={vib_rms_mg}mg)");
            if !self.possible_causes.contains(&cause) {
                self.possible_causes.push(cause);
            }
            self.detail = format!("{} [surface={surface} vib={vib_rms_mg}mg]", self.detail);
        }
    }
}

/// Input frame for `EffectivenessTracker::observe`.
#[derive(Clone, Copy, Debug)]
pub struct EffectivenessSample {
    pub at_ms: u64,
    pub sample_ms: u64,
    pub command_ms: u64,
    pub command_mps: [f64; 2],
    pub ticks: Option<[i64; 2]>,
    pub gyro_dps: Option<f64>,
    pub pwm: Option<[i16; 2]>,
    pub fix: Option<Fix>,
}

/// Output returned on each telemetry packet during an active maneuver.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct EffectivenessUpdate {
    /// Raw trailing-window state from `mouse_sim::effectiveness::Monitor`.
    pub raw_state: Option<State>,
    /// Newly confirmed event emitted on this sample (if persistence just cleared).
    pub emitted_event: Option<EffectivenessEvent>,
    /// True only when `policy == ProtectValidated` and a validated fault cleared persistence.
    pub trigger_protective_stop: bool,
}

#[derive(Clone, Debug)]
struct PendingCandidate {
    kind: EffectivenessFaultKind,
    side: Option<Side>,
    onset_ms: u64,
    first_detected_ms: u64,
}

#[derive(Clone, Copy, Debug)]
struct PoseHistoryEntry {
    at_ms: u64,
    fix: Option<Fix>,
    ticks: Option<[i64; 2]>,
}

/// Stateful per-maneuver effectiveness tracker shared by live `MotionSupervisor`
/// and offline replay / simulation benchmarks.
pub struct EffectivenessTracker {
    policy: EffectivenessPolicy,
    track_m: f64,
    persist_ms: u64,
    next_event_id: u64,
    step_id: Option<u64>,
    maneuver: String,
    monitor: Monitor,
    pending: Option<PendingCandidate>,
    active_event_idx: Option<usize>,
    events: Vec<EffectivenessEvent>,
    history: VecDeque<PoseHistoryEntry>,
    /// Timestamps of commanded differential sign reversals (`|L - R| >= STEERING_OSC_MIN_DIFF_MPS`).
    steering_reversals_ms: VecDeque<u64>,
    last_steering_sign: i8,
    osc_event_active: bool,
    last_observation: Option<Observation>,
    unknown_reports: usize,
}

impl EffectivenessTracker {
    pub fn new(policy: EffectivenessPolicy) -> Self {
        Self::with_params(policy, DEFAULT_EFFECTIVE_TRACK_M, DEFAULT_PERSIST_MS)
    }

    pub fn with_params(policy: EffectivenessPolicy, track_m: f64, persist_ms: u64) -> Self {
        let track_m = track_m.clamp(0.10, 0.80);
        Self {
            policy,
            track_m,
            persist_ms,
            next_event_id: 1,
            step_id: None,
            maneuver: String::new(),
            monitor: Monitor::new(track_m).expect("clamped effective track is valid"),
            pending: None,
            active_event_idx: None,
            events: Vec::new(),
            history: VecDeque::new(),
            steering_reversals_ms: VecDeque::new(),
            last_steering_sign: 0,
            osc_event_active: false,
            last_observation: None,
            unknown_reports: 0,
        }
    }

    pub fn policy(&self) -> EffectivenessPolicy {
        self.policy
    }

    pub fn set_policy(&mut self, policy: EffectivenessPolicy) {
        self.policy = policy;
    }

    pub fn begin_maneuver(&mut self, step_id: Option<u64>, maneuver: impl Into<String>) {
        self.step_id = step_id;
        self.maneuver = maneuver.into();
        self.monitor = Monitor::new(self.track_m).expect("clamped effective track is valid");
        self.pending = None;
        self.active_event_idx = None;
        self.events.clear();
        self.history.clear();
        self.steering_reversals_ms.clear();
        self.last_steering_sign = 0;
        self.osc_event_active = false;
        self.last_observation = None;
        self.unknown_reports = 0;
    }

    pub fn finish_maneuver(&mut self) -> Vec<EffectivenessEvent> {
        for ev in &mut self.events {
            if ev.outcome == EffectivenessOutcome::Observing {
                ev.outcome = EffectivenessOutcome::Cleared;
            }
        }
        self.pending = None;
        self.active_event_idx = None;
        self.osc_event_active = false;
        self.events.clone()
    }

    pub fn events(&self) -> &[EffectivenessEvent] {
        &self.events
    }

    /// Annotate a stored event by ID so completed-step summaries and traces match
    /// the exact surface/vibration metadata emitted on live streams and `/motion`.
    pub fn annotate_event_surface(
        &mut self,
        event_id: u64,
        surface: &str,
        vib_rms_mg: u16,
        rough_active: bool,
    ) {
        if let Some(ev) = self.events.iter_mut().rev().find(|e| e.id == event_id) {
            ev.annotate_surface(surface, vib_rms_mg, rough_active);
        }
    }

    pub fn active_events(&self) -> Vec<EffectivenessEvent> {
        self.events
            .iter()
            .filter(|ev| ev.outcome != EffectivenessOutcome::Cleared)
            .cloned()
            .collect()
    }

    pub fn last_observation(&self) -> Option<Observation> {
        self.last_observation
    }

    pub fn unknown_reports(&self) -> usize {
        self.unknown_reports
    }

    pub fn observe(&mut self, sample: EffectivenessSample) -> EffectivenessUpdate {
        let mut update = EffectivenessUpdate::default();
        self.record_history(sample);

        let sim_sample = mouse_sim::effectiveness::Sample {
            at_ms: sample.at_ms,
            sample_ms: sample.sample_ms,
            command_ms: sample.command_ms,
            command_mps: sample.command_mps,
            ticks: sample.ticks,
            gyro_dps: sample.gyro_dps,
            pwm: sample.pwm,
            fix: sample.fix,
        };
        let obs = self.monitor.observe(sim_sample);
        self.last_observation = Some(obs);
        update.raw_state = Some(obs.state);

        if obs.state == State::Unknown {
            self.unknown_reports += 1;
        }

        let freshness = build_freshness(sample, obs.evidence);

        // Track commanded steering oscillation separately because alternating L/R commands
        // intentionally break the `straight` predicate used by `Monitor`'s `OscillatingYaw`.
        let cmd_osc_triggered = self.update_steering_oscillation(sample);

        let finding = EffectivenessFaultKind::from_state(obs.state)
            .map(|kind| (kind, obs.side))
            .or_else(|| {
                (cmd_osc_triggered && !self.osc_event_active)
                    .then_some((EffectivenessFaultKind::OscillatorySteering, None))
            });

        if !cmd_osc_triggered && self.osc_event_active {
            self.osc_event_active = false;
            if let Some(ev) = self
                .events
                .iter_mut()
                .rev()
                .find(|e| e.kind == EffectivenessFaultKind::OscillatorySteering)
                && ev.outcome == EffectivenessOutcome::Observing
            {
                ev.outcome = EffectivenessOutcome::Cleared;
            }
        }

        let Some((kind, side)) = finding else {
            // Finding cleared: close out any active observing event and clear pending candidate.
            self.pending = None;
            if let Some(idx) = self.active_event_idx.take()
                && let Some(ev) = self.events.get_mut(idx)
                && ev.outcome == EffectivenessOutcome::Observing
            {
                ev.outcome = EffectivenessOutcome::Cleared;
            }
            return update;
        };

        let evidence = obs.evidence.unwrap_or_else(|| Evidence {
            start_ms: sample.at_ms.saturating_sub(WINDOW_MS),
            span_ms: WINDOW_MS,
            commanded_cm: [0.0; 2],
            encoder_cm: [0.0; 2],
            mean_abs_pwm: sample
                .pwm
                .map(|p| [f64::from(p[0]).abs(), f64::from(p[1]).abs()]),
            commanded_deg: 0.0,
            encoder_deg: 0.0,
            gyro_deg: None,
            turn_fraction: None,
            fix_age_ms: sample.fix.and_then(|f| sample.at_ms.checked_sub(f.at_ms)),
            position_span_ms: None,
            displacement_cm: None,
        });

        // Commanded oscillatory steering already requires 4 reversals across a 1.5 s window,
        // so emit it immediately as an observational event rather than waiting another 250 ms.
        if kind == EffectivenessFaultKind::OscillatorySteering {
            let onset_ms = self
                .steering_reversals_ms
                .front()
                .copied()
                .unwrap_or(evidence.start_ms);
            let ev = self.build_event(
                kind,
                None,
                onset_ms,
                sample.at_ms,
                sample.at_ms,
                evidence,
                freshness,
                false,
            );
            self.osc_event_active = true;
            self.events.push(ev.clone());
            update.emitted_event = Some(ev);
            return update;
        }

        // If the same (kind, side) is already active, extend its duration without re-emitting.
        if let Some(idx) = self.active_event_idx
            && let Some(active) = self.events.get_mut(idx)
            && active.kind == kind
            && active.affected_side == side
        {
            active.last_seen_ms = sample.at_ms;
            active.duration_ms = sample.at_ms.saturating_sub(active.onset_ms);
            return update;
        }

        // If a different fault appeared, mark the old active one cleared first.
        if let Some(idx) = self.active_event_idx.take()
            && let Some(prev) = self.events.get_mut(idx)
            && prev.outcome == EffectivenessOutcome::Observing
        {
            prev.outcome = EffectivenessOutcome::Cleared;
        }

        let same_pending = self
            .pending
            .as_ref()
            .is_some_and(|p| p.kind == kind && p.side == side);
        if !same_pending {
            self.pending = Some(PendingCandidate {
                kind,
                side,
                onset_ms: evidence.start_ms,
                first_detected_ms: sample.at_ms,
            });
        }

        let Some(cand) = self.pending.as_ref() else {
            return update;
        };
        if sample.at_ms.saturating_sub(cand.first_detected_ms) < self.persist_ms {
            return update;
        }

        let cand = self.pending.take().unwrap();
        let trigger_stop = self.policy == EffectivenessPolicy::ProtectValidated
            && cand.kind.is_validated_protective();
        let ev = self.build_event(
            cand.kind,
            cand.side,
            cand.onset_ms,
            cand.first_detected_ms,
            sample.at_ms,
            evidence,
            freshness,
            trigger_stop,
        );
        self.events.push(ev.clone());
        self.active_event_idx = Some(self.events.len() - 1);
        update.emitted_event = Some(ev);
        update.trigger_protective_stop = trigger_stop;
        update
    }

    fn record_history(&mut self, sample: EffectivenessSample) {
        self.history.push_back(PoseHistoryEntry {
            at_ms: sample.at_ms,
            fix: sample.fix,
            ticks: sample.ticks,
        });
        while self
            .history
            .front()
            .is_some_and(|e| sample.at_ms.saturating_sub(e.at_ms) > HISTORY_HORIZON_MS)
        {
            self.history.pop_front();
        }
    }

    fn update_steering_oscillation(&mut self, sample: EffectivenessSample) -> bool {
        let [l, r] = sample.command_mps;
        if l == 0.0 && r == 0.0 {
            self.steering_reversals_ms.clear();
            self.last_steering_sign = 0;
            return false;
        }
        while self
            .steering_reversals_ms
            .front()
            .is_some_and(|&t| sample.at_ms.saturating_sub(t) > STEERING_OSC_WINDOW_MS)
        {
            self.steering_reversals_ms.pop_front();
        }
        let diff = l - r;
        if diff.abs() >= STEERING_OSC_MIN_DIFF_MPS {
            let sign = if diff > 0.0 { 1 } else { -1 };
            if self.last_steering_sign != 0 && sign != self.last_steering_sign {
                self.steering_reversals_ms.push_back(sample.at_ms);
            }
            self.last_steering_sign = sign;
        }
        self.steering_reversals_ms.len() >= STEERING_OSC_MIN_REVERSALS
    }

    fn estimate_displacement(&self, onset_ms: u64, confirmed_ms: u64) -> (Option<f64>, String) {
        let closest_fix = |target_ms: u64| -> Option<Fix> {
            self.history
                .iter()
                .filter_map(|e| e.fix)
                .filter(|f| f.xy_m.iter().all(|v| v.is_finite()))
                .min_by_key(|f| f.at_ms.abs_diff(target_ms))
                .filter(|f| f.at_ms.abs_diff(target_ms) <= DISPLACEMENT_FIX_TOLERANCE_MS)
        };
        if let (Some(a), Some(b)) = (closest_fix(onset_ms), closest_fix(confirmed_ms))
            && b.at_ms > a.at_ms
        {
            let cm = (b.xy_m[0] - a.xy_m[0]).hypot(b.xy_m[1] - a.xy_m[1]) * 100.0;
            return (Some((cm * 100.0).round() / 100.0), "lidar_slam".to_owned());
        }
        let closest_ticks = |target_ms: u64| -> Option<[i64; 2]> {
            self.history
                .iter()
                .filter(|e| e.ticks.is_some())
                .min_by_key(|e| e.at_ms.abs_diff(target_ms))
                .filter(|e| e.at_ms.abs_diff(target_ms) <= DISPLACEMENT_FIX_TOLERANCE_MS)
                .and_then(|e| e.ticks)
        };
        if let (Some(a), Some(b)) = (closest_ticks(onset_ms), closest_ticks(confirmed_ms)) {
            let dl_m = (i128::from(b[0]) - i128::from(a[0])) as f64 * METERS_PER_TICK;
            let dr_m = (i128::from(b[1]) - i128::from(a[1])) as f64 * METERS_PER_TICK;
            let cm = 0.5 * (dl_m + dr_m).abs() * 100.0;
            return (Some((cm * 100.0).round() / 100.0), "encoders".to_owned());
        }
        (None, "unavailable".to_owned())
    }

    #[allow(clippy::too_many_arguments)]
    fn build_event(
        &mut self,
        kind: EffectivenessFaultKind,
        side: Option<Side>,
        onset_ms: u64,
        detected_ms: u64,
        confirmed_ms: u64,
        evidence: Evidence,
        sensor_freshness: SensorFreshness,
        trigger_stop: bool,
    ) -> EffectivenessEvent {
        let id = self.next_event_id;
        self.next_event_id += 1;
        let (estimated_displacement_cm, displacement_source) =
            self.estimate_displacement(onset_ms, confirmed_ms);
        let possible_causes = possible_causes_for(kind, side, &evidence);
        let severity = if trigger_stop || kind.is_validated_protective() {
            EffectivenessSeverity::Critical
        } else {
            EffectivenessSeverity::Warn
        };
        let action = if trigger_stop {
            EffectivenessAction::ProtectiveStop
        } else {
            EffectivenessAction::Observe
        };
        let outcome = if trigger_stop {
            EffectivenessOutcome::ProtectiveStopTriggered
        } else {
            EffectivenessOutcome::Observing
        };
        let side_label = side.map_or("chassis", Side::as_str);
        let disp_str = estimated_displacement_cm.map_or_else(
            || "n/a".to_owned(),
            |d| format!("{d:.1}cm({displacement_source})"),
        );
        let detail = format!(
            "motion effectiveness {}: side={side_label} delay={}ms disp={disp_str} causes=[{}]",
            kind.as_str(),
            confirmed_ms.saturating_sub(onset_ms),
            possible_causes.join(","),
        );
        EffectivenessEvent {
            id,
            step_id: self.step_id,
            maneuver: if self.maneuver.is_empty() {
                "active".to_owned()
            } else {
                self.maneuver.clone()
            },
            kind,
            affected_side: side,
            severity,
            action,
            onset_ms,
            detected_ms,
            confirmed_ms,
            last_seen_ms: confirmed_ms,
            duration_ms: confirmed_ms.saturating_sub(onset_ms),
            detection_delay_ms: confirmed_ms.saturating_sub(onset_ms),
            estimated_displacement_cm,
            displacement_source,
            evidence,
            possible_causes,
            sensor_freshness,
            outcome,
            surface: None,
            vib_rms_mg: None,
            detail,
        }
    }
}

fn build_freshness(sample: EffectivenessSample, evidence: Option<Evidence>) -> SensorFreshness {
    let telemetry = if sample
        .at_ms
        .checked_sub(sample.command_ms)
        .is_some_and(|age| age <= 200)
    {
        FreshnessState::Fresh
    } else {
        FreshnessState::Stale
    };
    let encoders = if sample.ticks.is_some() {
        FreshnessState::Fresh
    } else {
        FreshnessState::Unavailable
    };
    let gyro = if sample
        .gyro_dps
        .is_some_and(|g| g.is_finite() && g.abs() <= 2000.0)
    {
        FreshnessState::Fresh
    } else {
        FreshnessState::Unavailable
    };
    let pwm = if sample
        .pwm
        .is_some_and(|p| p.iter().all(|v| (-255..=255).contains(v)))
    {
        FreshnessState::Fresh
    } else {
        FreshnessState::Unavailable
    };
    let position_fix = match sample.fix {
        None => FreshnessState::Unavailable,
        Some(_) => {
            if evidence.and_then(|e| e.fix_age_ms).is_some() {
                FreshnessState::Fresh
            } else {
                FreshnessState::Stale
            }
        }
    };
    SensorFreshness {
        telemetry,
        encoders,
        gyro,
        pwm,
        position_fix,
    }
}

/// Enumerate plausible physical causes consistent with the observed sensor evidence,
/// keeping ambiguous causes explicit rather than over-claiming a single diagnosis.
pub fn possible_causes_for(
    kind: EffectivenessFaultKind,
    side: Option<Side>,
    evidence: &Evidence,
) -> Vec<String> {
    match kind {
        EffectivenessFaultKind::NoEncoderProgress => {
            let mut causes = vec!["stalled_drive_side".to_owned(), "frozen_encoder".to_owned()];
            if let Some(pwm) = evidence.mean_abs_pwm {
                let side_pwm = match side {
                    Some(Side::Left) => pwm[0],
                    Some(Side::Right) => pwm[1],
                    Some(Side::Both) | None => pwm[0].max(pwm[1]),
                };
                if side_pwm < 10.0 {
                    causes.push("zero_bridge_effort".to_owned());
                } else if side_pwm >= 220.0 {
                    causes.push("saturated_bridge_effort".to_owned());
                }
            }
            causes
        }
        EffectivenessFaultKind::WeakTurn => vec![
            "low_turn_grip_slip".to_owned(),
            "high_surface_scrub".to_owned(),
            "outer_wheel_spin".to_owned(),
            "inner_wheel_bind".to_owned(),
        ],
        EffectivenessFaultKind::LowTranslation => vec![
            "wheel_spin_slip".to_owned(),
            "chassis_hung_up".to_owned(),
            "slam_pose_mismatch".to_owned(),
        ],
        EffectivenessFaultKind::UnexpectedYaw => vec![
            "asymmetric_traction_surface_crossing".to_owned(),
            "one_sided_drag_or_slip".to_owned(),
            "external_bump_or_snag".to_owned(),
        ],
        EffectivenessFaultKind::OscillatingYaw => vec![
            "steering_controller_oscillation".to_owned(),
            "surface_seam_hunting".to_owned(),
            "chassis_wobble".to_owned(),
        ],
        EffectivenessFaultKind::OscillatorySteering => vec![
            "steering_controller_oscillation".to_owned(),
            "slam_pose_jitter".to_owned(),
            "obstacle_nudge_chatter".to_owned(),
        ],
        EffectivenessFaultKind::HighEffort => vec![
            "high_rolling_resistance_or_carpet_lip".to_owned(),
            "partial_drivetrain_bind".to_owned(),
            "encoder_underreporting".to_owned(),
        ],
    }
}

/// Summary produced by deterministic offline replay of a `last_trace.json` capture.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TraceReplayReport {
    pub maneuver: String,
    pub stop_reason: Option<String>,
    pub policy: EffectivenessPolicy,
    pub active_samples: usize,
    pub unknown_reports: usize,
    /// First opposing-wheel corrective pivot command (`ms` after first nonzero command), if any.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub first_pivot_cmd_ms: Option<u64>,
    /// Whether `ProtectValidated` would have issued a protective stop during this replay.
    pub protective_stop_triggered: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub protective_stop_at_ms: Option<u64>,
    /// Positive lead time before the first corrective pivot command (when both exist).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lead_before_pivot_ms: Option<i64>,
    pub events: Vec<EffectivenessEvent>,
}

/// Parse `slam_poses.jsonl` (one JSON object per line with `t_ms`/`mono_ms` and `x_m`/`y_m`)
/// into sorted `Fix` points aligned to the trace's first nonzero command.
pub fn parse_slam_poses_jsonl(content: &str) -> Vec<Fix> {
    let mut fixes = Vec::new();
    for line in content.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let Ok(v) = serde_json::from_str::<Value>(trimmed) else {
            continue;
        };
        let t_ms = v
            .get("t_ms")
            .and_then(Value::as_u64)
            .or_else(|| v.get("mono_ms").and_then(Value::as_u64))
            .or_else(|| {
                v.get("t_s")
                    .and_then(Value::as_f64)
                    .filter(|s| s.is_finite() && *s >= 0.0)
                    .map(|s| (s * 1000.0).round() as u64)
            });
        let x_m = v
            .get("x_m")
            .and_then(Value::as_f64)
            .or_else(|| v.get("x").and_then(Value::as_f64));
        let y_m = v
            .get("y_m")
            .and_then(Value::as_f64)
            .or_else(|| v.get("y").and_then(Value::as_f64));
        if let (Some(at_ms), Some(x), Some(y)) = (t_ms, x_m, y_m)
            && x.is_finite()
            && y.is_finite()
        {
            fixes.push(Fix {
                at_ms,
                xy_m: [x, y],
            });
        }
    }
    fixes.sort_by_key(|f| f.at_ms);
    fixes
}

/// Deterministically replay a recorded `/motion/last-trace` JSON payload through the
/// exact same `EffectivenessTracker` used live by `MotionSupervisor`.
pub fn replay_trace_json(
    trace: &Value,
    slam_fixes: Option<&[Fix]>,
    track_m: f64,
    policy: EffectivenessPolicy,
) -> Result<TraceReplayReport, String> {
    replay_trace_json_with_persist(trace, slam_fixes, track_m, DEFAULT_PERSIST_MS, policy)
}

pub fn replay_trace_json_with_persist(
    trace: &Value,
    slam_fixes: Option<&[Fix]>,
    track_m: f64,
    persist_ms: u64,
    policy: EffectivenessPolicy,
) -> Result<TraceReplayReport, String> {
    let maneuver = trace
        .get("move")
        .and_then(Value::as_str)
        .unwrap_or("unknown")
        .to_owned();
    let stop_reason = trace
        .get("stop_reason")
        .and_then(Value::as_str)
        .map(str::to_owned);
    let events = trace
        .get("events")
        .and_then(Value::as_array)
        .ok_or("trace missing events array")?;

    // Estimate stationary gyro Z bias from pre-launch zero-speed rx frames (matching live idle EMA).
    let mut idle_gz_sum = 0.0;
    let mut idle_gz_n = 0usize;
    for ev in events {
        let kind = ev.get("kind").and_then(Value::as_str).unwrap_or("");
        if kind == "tx"
            && let Some(raw) = ev.get("raw").and_then(Value::as_str)
            && let Ok(msg) = serde_json::from_str::<Value>(raw)
            && msg.get("T").and_then(Value::as_i64) == Some(1)
        {
            let l = msg.get("L").and_then(Value::as_f64).unwrap_or(0.0);
            let r = msg.get("R").and_then(Value::as_f64).unwrap_or(0.0);
            if l != 0.0 || r != 0.0 {
                break;
            }
        }
        if kind == "rx"
            && let Some(raw) = ev.get("raw").and_then(Value::as_str)
            && let Ok(msg) = serde_json::from_str::<Value>(raw)
            && let Some(gz) = msg.get("gz").and_then(Value::as_i64)
        {
            idle_gz_sum += gz as f64;
            idle_gz_n += 1;
        }
    }
    let gyro_bias = if idle_gz_n > 0 {
        idle_gz_sum / idle_gz_n as f64
    } else {
        0.0
    };

    let mut tracker = EffectivenessTracker::with_params(policy, track_m, persist_ms);
    tracker.begin_maneuver(None, maneuver.clone());

    let mut launch_us: Option<u64> = None;
    let mut command_ms: u64 = 0;
    let mut command = [0.0_f64; 2];
    let mut first_pivot_cmd_ms: Option<u64> = None;
    let mut prev_gyro: Option<(u64, i64)> = None;
    let mut active_samples = 0usize;
    let mut protective_stop_at_ms: Option<u64> = None;

    for ev in events {
        let Some(kind @ ("rx" | "tx")) = ev.get("kind").and_then(Value::as_str) else {
            continue;
        };
        let us = ev
            .get("us")
            .and_then(Value::as_u64)
            .ok_or("trace event missing us")?;
        let raw = ev
            .get("raw")
            .and_then(Value::as_str)
            .ok_or("trace event missing raw")?;
        let Ok(msg) = serde_json::from_str::<Value>(raw) else {
            continue;
        };

        if kind == "tx" {
            if msg.get("T").and_then(Value::as_i64) != Some(1) {
                continue;
            }
            let Some(l) = msg.get("L").and_then(Value::as_f64) else {
                continue;
            };
            let Some(r) = msg.get("R").and_then(Value::as_f64) else {
                continue;
            };
            command = [l, r];
            if command == [0.0, 0.0] {
                if launch_us.is_some() {
                    break;
                }
                continue;
            }
            let t0 = *launch_us.get_or_insert(us);
            command_ms = us.saturating_sub(t0) / 1000;
            if command[0] * command[1] < 0.0 {
                first_pivot_cmd_ms.get_or_insert(command_ms);
            }
            continue;
        }

        let current_gyro = msg
            .get("gn")
            .and_then(Value::as_u64)
            .zip(msg.get("gzs").and_then(Value::as_i64));
        let boxcar_rate = current_gyro
            .zip(prev_gyro)
            .and_then(|((n, sum), (pn, psum))| {
                let count = n.checked_sub(pn).filter(|c| *c > 0)?;
                let mean = sum.wrapping_sub(psum) as f64 / count as f64;
                Some((mean - gyro_bias) / GYRO_Z_LSB_PER_CW_DPS)
            })
            .or_else(|| {
                msg.get("gz")
                    .and_then(Value::as_i64)
                    .map(|gz| (gz as f64 - gyro_bias) / GYRO_Z_LSB_PER_CW_DPS)
            });
        prev_gyro = current_gyro;

        let Some(t0) = launch_us else {
            continue;
        };
        let at_ms = us.saturating_sub(t0) / 1000;
        let sample_ms = msg.get("ms").and_then(Value::as_u64).unwrap_or(at_ms);
        let ticks = msg
            .get("el")
            .and_then(Value::as_i64)
            .zip(msg.get("er").and_then(Value::as_i64))
            .map(|(l, r)| [l, r]);
        let pwm = msg
            .get("pl")
            .and_then(Value::as_i64)
            .zip(msg.get("pr").and_then(Value::as_i64))
            .and_then(|(l, r)| Some([i16::try_from(l).ok()?, i16::try_from(r).ok()?]));
        let fix = slam_fixes.and_then(|fixes| latest_fix_at(fixes, at_ms));

        let upd = tracker.observe(EffectivenessSample {
            at_ms,
            sample_ms,
            command_ms,
            command_mps: command,
            ticks,
            gyro_dps: boxcar_rate,
            pwm,
            fix,
        });
        active_samples += 1;
        if upd.trigger_protective_stop && protective_stop_at_ms.is_none() {
            protective_stop_at_ms = Some(at_ms);
        }
    }

    let events_out = tracker.finish_maneuver();
    let lead_before_pivot_ms = first_pivot_cmd_ms.and_then(|pivot| {
        let detect =
            protective_stop_at_ms.or_else(|| events_out.first().map(|e| e.confirmed_ms))?;
        Some(pivot as i64 - detect as i64)
    });

    Ok(TraceReplayReport {
        maneuver,
        stop_reason,
        policy,
        active_samples,
        unknown_reports: tracker.unknown_reports(),
        first_pivot_cmd_ms,
        protective_stop_triggered: protective_stop_at_ms.is_some(),
        protective_stop_at_ms,
        lead_before_pivot_ms,
        events: events_out,
    })
}

fn latest_fix_at(fixes: &[Fix], at_ms: u64) -> Option<Fix> {
    let idx = fixes.partition_point(|f| f.at_ms <= at_ms);
    idx.checked_sub(1).map(|i| fixes[i])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mk_sample(
        ms: u64,
        cmd: [f64; 2],
        ticks: [i64; 2],
        gyro_dps: f64,
        pwm: [i16; 2],
    ) -> EffectivenessSample {
        EffectivenessSample {
            at_ms: ms,
            sample_ms: ms + 1000,
            command_ms: ms,
            command_mps: cmd,
            ticks: Some(ticks),
            gyro_dps: Some(gyro_dps),
            pwm: Some(pwm),
            fix: Some(Fix {
                at_ms: ms,
                xy_m: [0.00012 * ms as f64, 0.0],
            }),
        }
    }

    #[test]
    fn persistence_gate_ignores_transient_blip_and_triggers_protective_stop_on_sustained_loss() {
        let mut tracker = EffectivenessTracker::new(EffectivenessPolicy::ProtectValidated);
        tracker.begin_maneuver(Some(1), "path:test");
        // Frozen left wheel for 650 ms (< 500 + 250 = 750 ms) then resumes -> 0 events.
        let mut l_ticks = 0;
        let mut r_ticks = 0;
        for ms in (0..=900).step_by(50) {
            r_ticks += (0.15 * 0.05 / METERS_PER_TICK).round() as i64;
            if ms >= 650 {
                l_ticks += (0.025 * 0.05 / METERS_PER_TICK).round() as i64;
            }
            let upd = tracker.observe(mk_sample(
                ms,
                [0.025, 0.15],
                [l_ticks, r_ticks],
                -20.0,
                [0, 140],
            ));
            assert!(upd.emitted_event.is_none());
            assert!(!upd.trigger_protective_stop);
        }

        // Now freeze left wheel continuously for 900 ms -> triggers protective stop at 750 ms.
        tracker.begin_maneuver(Some(2), "path:trial14");
        let mut triggered = None;
        for ms in (0..=900).step_by(50) {
            r_ticks += (0.15 * 0.05 / METERS_PER_TICK).round() as i64;
            let upd = tracker.observe(mk_sample(
                ms,
                [0.025, 0.15],
                [l_ticks, r_ticks],
                -18.0,
                [0, 140],
            ));
            if let Some(ev) = upd.emitted_event {
                triggered = Some((ev, upd.trigger_protective_stop));
            }
        }
        let (ev, stopped) = triggered.expect("expected persistent no_encoder_progress event");
        assert!(stopped);
        assert_eq!(ev.kind, EffectivenessFaultKind::NoEncoderProgress);
        assert_eq!(ev.affected_side, Some(Side::Left));
        assert_eq!(ev.onset_ms, 0);
        assert_eq!(ev.detected_ms, 500);
        assert_eq!(ev.confirmed_ms, 750);
        assert_eq!(ev.detection_delay_ms, 750);
        assert!(
            ev.possible_causes
                .contains(&"stalled_drive_side".to_owned())
        );
        assert!(ev.possible_causes.contains(&"frozen_encoder".to_owned()));
        assert!(
            ev.possible_causes
                .contains(&"zero_bridge_effort".to_owned())
        );
        assert_eq!(ev.action, EffectivenessAction::ProtectiveStop);
        assert_eq!(ev.outcome, EffectivenessOutcome::ProtectiveStopTriggered);
    }

    #[test]
    fn observe_only_policy_emits_same_event_without_triggering_stop() {
        let mut tracker = EffectivenessTracker::new(EffectivenessPolicy::ObserveOnly);
        tracker.begin_maneuver(Some(3), "forward:0.40");
        let mut emitted = None;
        for ms in (0..=850).step_by(50) {
            let r_ticks = (0.12 * ms as f64 / 1000.0 / METERS_PER_TICK).round() as i64;
            let upd = tracker.observe(mk_sample(ms, [0.12, 0.12], [0, r_ticks], 0.0, [240, 120]));
            assert!(!upd.trigger_protective_stop);
            if upd.emitted_event.is_some() {
                emitted = upd.emitted_event;
            }
        }
        let ev = emitted.expect("observe_only still emits structured event");
        assert_eq!(ev.kind, EffectivenessFaultKind::NoEncoderProgress);
        assert_eq!(ev.action, EffectivenessAction::Observe);
        assert_eq!(ev.outcome, EffectivenessOutcome::Observing);
        assert!(
            ev.possible_causes
                .contains(&"saturated_bridge_effort".to_owned())
        );
    }

    #[test]
    fn unvalidated_faults_stay_observational_even_under_protect_validated() {
        let mut tracker = EffectivenessTracker::new(EffectivenessPolicy::ProtectValidated);
        tracker.begin_maneuver(Some(4), "forward:0.40");
        let mut saw_high_effort = false;
        for ms in (0..=900).step_by(50) {
            let ticks = (0.12 * ms as f64 / 1000.0 / METERS_PER_TICK).round() as i64;
            let upd = tracker.observe(mk_sample(ms, [0.12, 0.12], [ticks, ticks], 0.0, [245, 90]));
            assert!(
                !upd.trigger_protective_stop,
                "high effort must stay observational"
            );
            if let Some(ev) = upd.emitted_event {
                assert_eq!(ev.kind, EffectivenessFaultKind::HighEffort);
                assert_eq!(ev.affected_side, Some(Side::Left));
                assert_eq!(ev.action, EffectivenessAction::Observe);
                saw_high_effort = true;
            }
        }
        assert!(saw_high_effort);
    }

    #[test]
    fn commanded_oscillatory_steering_is_detected_without_false_alarm_on_single_s_bend() {
        // Healthy S-bend: one steering reversal over 2 s -> no finding.
        let mut tracker = EffectivenessTracker::new(EffectivenessPolicy::ProtectValidated);
        tracker.begin_maneuver(Some(5), "path:sbend");
        let mut l = 0_i64;
        let mut r = 0_i64;
        for ms in (0..=2000).step_by(50) {
            let cmd = if ms < 1000 {
                [0.18, 0.08]
            } else {
                [0.08, 0.18]
            };
            l += (cmd[0] * 0.05 / METERS_PER_TICK).round() as i64;
            r += (cmd[1] * 0.05 / METERS_PER_TICK).round() as i64;
            let gyro = ((cmd[0] - cmd[1]) / 0.28).to_degrees();
            let upd = tracker.observe(mk_sample(ms, cmd, [l, r], gyro, [110, 110]));
            assert!(upd.emitted_event.is_none());
        }

        // Rapid alternating steering commands (4 reversals within 1 s) -> oscillatory_steering.
        tracker.begin_maneuver(Some(6), "path:chatter");
        let mut saw_osc = false;
        for ms in (0..=1200).step_by(50) {
            let cmd = if (ms / 150) % 2 == 0 {
                [0.18, 0.08]
            } else {
                [0.08, 0.18]
            };
            l += (cmd[0] * 0.05 / METERS_PER_TICK).round() as i64;
            r += (cmd[1] * 0.05 / METERS_PER_TICK).round() as i64;
            let gyro = ((cmd[0] - cmd[1]) / 0.28).to_degrees();
            let upd = tracker.observe(mk_sample(ms, cmd, [l, r], gyro, [110, 110]));
            assert!(!upd.trigger_protective_stop);
            if let Some(ev) = upd.emitted_event
                && ev.kind == EffectivenessFaultKind::OscillatorySteering
            {
                saw_osc = true;
            }
        }
        assert!(saw_osc);
    }
}
