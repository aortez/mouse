//! Bounded, supervised single-step move primitives (`Forward <= 0.25 m`, `Pivot ±5°..±90°`).
//!
//! Extends the Pi-local deadman-lease safety model with:
//! - Hard per-step speed, distance/angle, and duration caps (no arbitrary velocity streaming,
//!   no blind reverse into the rear gimbal occlusion zone).
//! - Mandatory fresh LiDAR swept-corridor clearance gating before and throughout `Forward` steps.
//! - Closed-loop early termination (`TargetReached`) from wheel odometer arc progress, always
//!   bounded by a hard wall-clock duration cap and `125 ms` deadman hold lease.
//!
//! Pure deterministic state machine: zero sockets, devices, threads, or sleeping.

use serde::{Deserialize, Serialize};

use crate::{FEEDBACK_MS, Feedback, LEASE_MS, MIN_INTERVAL_MS, Prompt, REPLY_MS, Request, Ticket};

/// Fixed creep speed for supervised forward steps (`0.10 m/s`).
pub const STEP_LINEAR_MPS: f64 = 0.10;
/// Fixed per-wheel speed for supervised in-place pivots (`±0.10 m/s`, ~`65°/s`).
pub const STEP_PIVOT_WHEEL_MPS: f64 = 0.10;
/// Hard per-step forward distance bounds (metres).
pub const MIN_FORWARD_M: f64 = 0.02;
pub const MAX_FORWARD_M: f64 = 0.25;
/// Hard per-step pivot angle bounds (degrees).
pub const MIN_PIVOT_DEG: f64 = 5.0;
pub const MAX_PIVOT_DEG: f64 = 90.0;
/// Effective differential-drive track width on Mouse (metres).
pub const STEP_TRACK_WIDTH_M: f64 = 0.175;
/// Hard maximum duration for any single supervised step (milliseconds).
pub const MAX_STEP_DURATION_MS: u64 = 3_200;
/// Extra time allowance above nominal kinematic duration for motor ramp-up (milliseconds).
const DURATION_MARGIN_MS: u64 = 350;
/// Maximum allowed LiDAR scan age before vetoing a `Forward` step (milliseconds).
pub const MAX_LIDAR_AGE_MS: u64 = 300;
/// Minimum required forward corridor clearance before and during a `Forward` step (metres).
pub const MIN_FORWARD_CLEARANCE_M: f64 = 0.26;
/// Conservative motion allowance added to clearance when scan is ageing during motion.
const BRAKING_MARGIN_M: f64 = 0.03;

const PREFLIGHT_MS: u64 = 1_500;
const QUIET_MS: u64 = 350;
const IMU_MS: u64 = 300;
const MAX_WHEEL_SPEED_MPS: f64 = 0.25;
const PREFLIGHT_MAX_GYRO_Z: u16 = 250;
const ACTIVE_MAX_GYRO_Z: u16 = 12_000;

/// Bounded, operator-authorized single-step move primitive.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum StepMove {
    /// Creep straight forward by `distance_m` in `[0.02, 0.25]` m (requires fresh clear LiDAR).
    Forward { distance_m: f64 },
    /// Pivot in place by `angle_deg` (`|angle_deg|` in `[5.0, 90.0]`, positive = clockwise right).
    Pivot { angle_deg: f64 },
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StepPlan {
    pub mv: StepMove,
    pub left_mps: f64,
    pub right_mps: f64,
    pub target_arc_cm: f64,
    pub duration_cap_ms: u64,
    pub requires_lidar: bool,
}

impl StepMove {
    pub fn validate(self) -> Result<StepPlan, StepStop> {
        match self {
            Self::Forward { distance_m } => {
                if !distance_m.is_finite() || !(MIN_FORWARD_M..=MAX_FORWARD_M).contains(&distance_m)
                {
                    return Err(StepStop::InvalidMove);
                }
                let nominal_ms = ((distance_m / STEP_LINEAR_MPS) * 1000.0).ceil() as u64;
                Ok(StepPlan {
                    mv: self,
                    left_mps: STEP_LINEAR_MPS,
                    right_mps: STEP_LINEAR_MPS,
                    target_arc_cm: distance_m * 100.0,
                    duration_cap_ms: nominal_ms
                        .saturating_add(DURATION_MARGIN_MS)
                        .min(MAX_STEP_DURATION_MS),
                    requires_lidar: true,
                })
            }
            Self::Pivot { angle_deg } => {
                if !angle_deg.is_finite()
                    || !(MIN_PIVOT_DEG..=MAX_PIVOT_DEG).contains(&angle_deg.abs())
                {
                    return Err(StepStop::InvalidMove);
                }
                let sign = if angle_deg >= 0.0 { 1.0 } else { -1.0 };
                let arc_m = angle_deg.abs().to_radians() * (STEP_TRACK_WIDTH_M * 0.5);
                let nominal_ms = ((arc_m / STEP_PIVOT_WHEEL_MPS) * 1000.0).ceil() as u64;
                Ok(StepPlan {
                    mv: self,
                    left_mps: sign * STEP_PIVOT_WHEEL_MPS,
                    right_mps: -sign * STEP_PIVOT_WHEEL_MPS,
                    target_arc_cm: arc_m * 100.0,
                    duration_cap_ms: nominal_ms
                        .saturating_add(DURATION_MARGIN_MS)
                        .min(MAX_STEP_DURATION_MS),
                    requires_lidar: false,
                })
            }
        }
    }

    pub fn label(self) -> String {
        match self {
            Self::Forward { distance_m } => format!("forward {:.2} m", distance_m),
            Self::Pivot { angle_deg } => format!("pivot {:+.1}°", angle_deg),
        }
    }
}

/// Summary of the latest LiDAR sweep evaluated by the Pi-local Reflex layer.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LidarClearance {
    /// Minimum swept-corridor forward obstacle range in metres (`None` if no valid forward returns).
    pub forward_clearance_m: Option<f64>,
    /// True when the forward sector has sufficient non-missing, non-masked returns.
    pub forward_coverage_ok: bool,
    /// True if the Reflex supervisor already flagged an obstacle or coverage veto.
    pub reflex_veto: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StepStop {
    TargetReached,
    DurationLimit,
    ObstacleVeto,
    StaleLidar,
    InvalidMove,
    Released,
    Disconnected,
    LinkDown,
    InvalidInput,
    UnexpectedReply,
    ExpiredReply,
    LeaseExpired,
    ClockReversed,
    PreflightTimeout,
    NotStationary,
    InvalidFeedback,
    StaleFeedback,
    FrozenImu,
    OutputFailed,
}

impl StepStop {
    pub fn is_nominal_completion(self) -> bool {
        matches!(self, Self::TargetReached | Self::DurationLimit)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum StepInput {
    Tick,
    Feedback(Feedback),
    Lidar(LidarClearance),
    Request(Request),
    Fault(StepStop),
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "action", rename_all = "snake_case")]
pub enum StepDecision {
    Prompt {
        prompt: Prompt,
    },
    /// One bounded wheel-speed grant with hard expiry. Never enqueue or repeat.
    Drive {
        left_mps: f64,
        right_mps: f64,
        issued_ms: u64,
        expires_ms: u64,
    },
    /// Terminal. Only a new session with fresh preflight may move again.
    Stop {
        reason: StepStop,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum StepState {
    Preflight,
    Ready,
    Armed,
    Driving {
        first_ms: u64,
        last_ms: u64,
        expires_ms: u64,
    },
    Ended(StepStop),
}

pub struct StepSupervisor {
    session: u64,
    plan: Option<StepPlan>,
    opened_ms: u64,
    now_ms: u64,
    state: StepState,
    pending: Option<Ticket>,
    turn: u32,
    last_feedback: Option<(u64, Feedback)>,
    first_sample_ms: Option<u64>,
    samples: usize,
    changed_ms: u64,
    changes: usize,
    start_odo_cm: Option<[f64; 2]>,
    last_lidar: Option<(u64, LidarClearance)>,
}

impl StepSupervisor {
    pub fn new(session: u64, now_ms: u64, mv: StepMove) -> Self {
        let (plan, state) = match mv.validate() {
            Ok(plan) => (Some(plan), StepState::Preflight),
            Err(reason) => (None, StepState::Ended(reason)),
        };
        Self {
            session,
            plan,
            opened_ms: now_ms,
            now_ms,
            state,
            pending: None,
            turn: 0,
            last_feedback: None,
            first_sample_ms: None,
            samples: 0,
            changed_ms: now_ms,
            changes: 0,
            start_odo_cm: None,
            last_lidar: None,
        }
    }

    pub fn plan(&self) -> Option<StepPlan> {
        self.plan
    }

    pub fn stopped(&self) -> Option<StepStop> {
        match self.state {
            StepState::Ended(reason) => Some(reason),
            _ => None,
        }
    }

    /// Evaluate deadlines first, then process input. Once stopped, never restarts.
    pub fn step(&mut self, now_ms: u64, input: StepInput) -> Option<StepDecision> {
        if self.stopped().is_some() {
            return None;
        }
        let result = self.check_time(now_ms).and_then(|()| {
            self.now_ms = now_ms;
            match input {
                StepInput::Fault(reason) => Err(reason),
                StepInput::Feedback(f) => self.observe_feedback(f).map(|()| None),
                StepInput::Lidar(c) => self.observe_lidar(c).map(|()| None),
                StepInput::Request(r) => self.handle_request(r),
                StepInput::Tick => self.handle_tick(),
            }
        });
        match result {
            Ok(decision) => decision,
            Err(reason) => {
                self.state = StepState::Ended(reason);
                self.pending = None;
                Some(StepDecision::Stop { reason })
            }
        }
    }

    fn plan_or_err(&self) -> Result<StepPlan, StepStop> {
        self.plan.ok_or(StepStop::InvalidMove)
    }

    fn check_lidar_clear(&self, now_ms: u64) -> Result<(), StepStop> {
        let plan = self.plan_or_err()?;
        if !plan.requires_lidar {
            return Ok(());
        }
        let Some((lidar_ms, clearance)) = self.last_lidar else {
            return Err(StepStop::StaleLidar);
        };
        let age_ms = now_ms.saturating_sub(lidar_ms);
        if age_ms >= MAX_LIDAR_AGE_MS {
            return Err(StepStop::StaleLidar);
        }
        if !clearance.forward_coverage_ok || clearance.reflex_veto {
            return Err(StepStop::ObstacleVeto);
        }
        let Some(range_m) = clearance.forward_clearance_m else {
            return Err(StepStop::ObstacleVeto);
        };
        let travel_est_m = if matches!(self.state, StepState::Driving { .. }) {
            STEP_LINEAR_MPS * (age_ms as f64 / 1000.0) + BRAKING_MARGIN_M
        } else {
            0.0
        };
        if !range_m.is_finite() || range_m - travel_est_m < MIN_FORWARD_CLEARANCE_M {
            return Err(StepStop::ObstacleVeto);
        }
        Ok(())
    }

    fn check_time(&self, now: u64) -> Result<(), StepStop> {
        if now < self.now_ms {
            return Err(StepStop::ClockReversed);
        }
        let plan = self.plan_or_err()?;
        if let StepState::Driving {
            first_ms,
            expires_ms,
            ..
        } = self.state
        {
            if now - first_ms >= plan.duration_cap_ms {
                return Err(StepStop::DurationLimit);
            }
            if now >= expires_ms {
                return Err(StepStop::LeaseExpired);
            }
            self.check_lidar_clear(now)?;
        }
        if self
            .last_feedback
            .is_some_and(|(ms, _)| now - ms >= FEEDBACK_MS)
        {
            return Err(StepStop::StaleFeedback);
        }
        if self.last_feedback.is_some() && now - self.changed_ms >= IMU_MS {
            return Err(StepStop::FrozenImu);
        }
        if self.pending.is_some_and(|p| now - p.issued_ms >= REPLY_MS) {
            return Err(StepStop::ExpiredReply);
        }
        if matches!(self.state, StepState::Preflight) && now - self.opened_ms >= PREFLIGHT_MS {
            return Err(StepStop::PreflightTimeout);
        }
        Ok(())
    }

    fn observe_lidar(&mut self, clearance: LidarClearance) -> Result<(), StepStop> {
        self.last_lidar = Some((self.now_ms, clearance));
        if matches!(self.state, StepState::Armed | StepState::Driving { .. }) {
            self.check_lidar_clear(self.now_ms)?;
        }
        self.try_complete_preflight()?;
        Ok(())
    }

    fn observe_feedback(&mut self, f: Feedback) -> Result<(), StepStop> {
        let max_gyro = if matches!(self.state, StepState::Driving { .. }) {
            ACTIVE_MAX_GYRO_Z
        } else {
            PREFLIGHT_MAX_GYRO_Z
        };
        if !(1050..=1280).contains(&f.centivolts)
            || f.axes[5].unsigned_abs() >= max_gyro
            || f.speeds_mps
                .iter()
                .any(|v| !v.is_finite() || v.abs() > MAX_WHEEL_SPEED_MPS)
            || !f.odometers_cm.iter().all(|v| v.is_finite())
        {
            return Err(StepStop::InvalidFeedback);
        }
        if !matches!(self.state, StepState::Driving { .. })
            && (f.speeds_mps != [0.0; 2]
                || self
                    .last_feedback
                    .is_some_and(|(_, old)| old.odometers_cm != f.odometers_cm))
        {
            return Err(StepStop::NotStationary);
        }
        if let Some((_, old)) = self.last_feedback {
            if f.axes != old.axes {
                self.changed_ms = self.now_ms;
                self.changes += 1;
            }
        } else {
            self.changed_ms = self.now_ms;
        }
        self.samples += 1;
        self.last_feedback = Some((self.now_ms, f));
        let _ = self.first_sample_ms.get_or_insert(self.now_ms);

        // Check closed-loop encoder target completion while driving.
        if matches!(self.state, StepState::Driving { .. })
            && let Some(start_odo) = self.start_odo_cm
        {
            let plan = self.plan_or_err()?;
            let dl = f.odometers_cm[0] - start_odo[0];
            let dr = f.odometers_cm[1] - start_odo[1];
            let progress_cm = match plan.mv {
                StepMove::Forward { .. } => 0.5 * (dl + dr),
                StepMove::Pivot { angle_deg } => {
                    let sign = if angle_deg >= 0.0 { 1.0 } else { -1.0 };
                    0.5 * (sign * dl - sign * dr)
                }
            };
            if progress_cm >= plan.target_arc_cm - 1e-6 {
                return Err(StepStop::TargetReached);
            }
        }

        self.try_complete_preflight()?;
        Ok(())
    }

    fn try_complete_preflight(&mut self) -> Result<(), StepStop> {
        if self.state != StepState::Preflight {
            return Ok(());
        }
        let Some(first) = self.first_sample_ms else {
            return Ok(());
        };
        if self.samples < 7 || self.changes < 3 || self.now_ms - first < QUIET_MS {
            return Ok(());
        }
        let plan = self.plan_or_err()?;
        if plan.requires_lidar {
            // Do not arm a forward step without a fresh clear LiDAR reading.
            match self.check_lidar_clear(self.now_ms) {
                Ok(()) => {}
                Err(StepStop::StaleLidar) => return Ok(()),
                Err(veto) => return Err(veto),
            }
        }
        self.state = StepState::Ready;
        Ok(())
    }

    fn handle_tick(&mut self) -> Result<Option<StepDecision>, StepStop> {
        if self.pending.is_some() {
            return Ok(None);
        }
        let ticket = Ticket {
            session: self.session,
            turn: self.turn,
            issued_ms: self.now_ms,
        };
        let prompt = match self.state {
            StepState::Ready => Prompt::Arm { ticket },
            StepState::Armed => Prompt::Hold { ticket },
            StepState::Driving { last_ms, .. } if self.now_ms - last_ms >= MIN_INTERVAL_MS => {
                Prompt::Hold { ticket }
            }
            _ => return Ok(None),
        };
        self.turn += 1;
        self.pending = Some(ticket);
        Ok(Some(StepDecision::Prompt { prompt }))
    }

    fn handle_request(&mut self, request: Request) -> Result<Option<StepDecision>, StepStop> {
        if request == Request::Release {
            return Err(StepStop::Released);
        }
        let expected = self.pending.take().ok_or(StepStop::UnexpectedReply)?;
        let plan = self.plan_or_err()?;
        match (self.state, request) {
            (StepState::Ready, Request::Arm { ticket }) if ticket == expected => {
                self.check_lidar_clear(self.now_ms)?;
                self.state = StepState::Armed;
                Ok(None)
            }
            (StepState::Armed | StepState::Driving { .. }, Request::Hold { ticket })
                if ticket == expected =>
            {
                self.check_lidar_clear(self.now_ms)?;
                let first_ms = match self.state {
                    StepState::Driving { first_ms, .. } => first_ms,
                    _ => {
                        if let Some((_, fb)) = self.last_feedback {
                            self.start_odo_cm = Some(fb.odometers_cm);
                        }
                        self.now_ms
                    }
                };
                let expires_ms = ticket
                    .issued_ms
                    .saturating_add(LEASE_MS)
                    .min(first_ms.saturating_add(plan.duration_cap_ms));
                if self.now_ms >= expires_ms {
                    return Err(StepStop::LeaseExpired);
                }
                self.state = StepState::Driving {
                    first_ms,
                    last_ms: self.now_ms,
                    expires_ms,
                };
                Ok(Some(StepDecision::Drive {
                    left_mps: plan.left_mps,
                    right_mps: plan.right_mps,
                    issued_ms: self.now_ms,
                    expires_ms,
                }))
            }
            _ => Err(StepStop::UnexpectedReply),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fb(v: [f64; 2], odo: [f64; 2], gz: i16, tick: i16) -> Feedback {
        Feedback {
            speeds_mps: v,
            odometers_cm: odo,
            centivolts: 1210,
            axes: [tick, 0, 8700, 0, 0, gz, 100, 200, 300],
        }
    }

    fn clear_lidar(range_m: f64) -> LidarClearance {
        LidarClearance {
            forward_clearance_m: Some(range_m),
            forward_coverage_ok: true,
            reflex_veto: false,
        }
    }

    fn run_preflight(sup: &mut StepSupervisor, send_lidar: bool) -> (u64, Ticket) {
        let mut t = 0u64;
        let mut arm_ticket = None;
        for i in 0..10 {
            t = i * 50;
            if send_lidar && i % 2 == 0 {
                assert!(
                    sup.step(t, StepInput::Lidar(clear_lidar(1.20))).is_none(),
                    "unexpected stop during clear preflight"
                );
            }
            assert!(
                sup.step(
                    t,
                    StepInput::Feedback(fb([0.0, 0.0], [0.0, 0.0], -8, i as i16))
                )
                .is_none()
            );
            if let Some(StepDecision::Prompt {
                prompt: Prompt::Arm { ticket },
            }) = sup.step(t, StepInput::Tick)
            {
                arm_ticket = Some(ticket);
                break;
            }
        }
        (t, arm_ticket.expect("expected Arm prompt after preflight"))
    }

    #[test]
    fn rejects_out_of_bounds_moves_immediately() {
        for bad in [
            StepMove::Forward { distance_m: 0.0 },
            StepMove::Forward { distance_m: -0.10 },
            StepMove::Forward { distance_m: 0.30 },
            StepMove::Pivot { angle_deg: 2.0 },
            StepMove::Pivot { angle_deg: 120.0 },
            StepMove::Pivot {
                angle_deg: f64::NAN,
            },
        ] {
            let sup = StepSupervisor::new(1, 0, bad);
            assert_eq!(sup.stopped(), Some(StepStop::InvalidMove));
        }
    }

    #[test]
    fn forward_step_completes_on_odometer_target_and_stops_cleanly() {
        let mut sup = StepSupervisor::new(7, 0, StepMove::Forward { distance_m: 0.10 });
        let (mut t, arm) = run_preflight(&mut sup, true);
        assert!(
            sup.step(t + 5, StepInput::Request(Request::Arm { ticket: arm }))
                .is_none()
        );

        let mut grants = 0;
        let mut odo_cm = 0.0;
        let mut stop_reason = None;
        for step in 1..=60 {
            t += 20;
            if step % 5 == 0
                && let Some(StepDecision::Stop { reason }) =
                    sup.step(t, StepInput::Lidar(clear_lidar(1.10)))
            {
                stop_reason = Some(reason);
                break;
            }
            if step % 2 == 0 {
                if grants > 0 {
                    odo_cm += 0.4; // 0.10 m/s over 40 ms = 0.4 cm
                }
                let spd = if grants > 0 { [0.10, 0.10] } else { [0.0, 0.0] };
                if let Some(StepDecision::Stop { reason }) =
                    sup.step(t, StepInput::Feedback(fb(spd, [odo_cm, odo_cm], -6, step)))
                {
                    stop_reason = Some(reason);
                    break;
                }
            }
            match sup.step(t, StepInput::Tick) {
                Some(StepDecision::Prompt {
                    prompt: Prompt::Hold { ticket },
                }) => match sup.step(t + 5, StepInput::Request(Request::Hold { ticket })) {
                    Some(StepDecision::Drive {
                        left_mps,
                        right_mps,
                        ..
                    }) => {
                        assert_eq!((left_mps, right_mps), (STEP_LINEAR_MPS, STEP_LINEAR_MPS));
                        grants += 1;
                    }
                    Some(StepDecision::Stop { reason }) => {
                        stop_reason = Some(reason);
                        break;
                    }
                    _ => {}
                },
                Some(StepDecision::Stop { reason }) => {
                    stop_reason = Some(reason);
                    break;
                }
                _ => {}
            }
        }
        assert!(grants >= 10);
        assert_eq!(stop_reason, Some(StepStop::TargetReached));
    }

    #[test]
    fn forward_step_vetoes_immediately_on_obstacle_or_stale_lidar() {
        // Case 1: obstacle appears during preflight -> ObstacleVeto before any arm prompt.
        let mut blocked = StepSupervisor::new(9, 0, StepMove::Forward { distance_m: 0.15 });
        let mut stop = None;
        for i in 0..10 {
            let t = i * 50;
            if let Some(StepDecision::Stop { reason }) =
                blocked.step(t, StepInput::Lidar(clear_lidar(0.20)))
            {
                stop = Some(reason);
                break;
            }
            if let Some(StepDecision::Stop { reason }) = blocked.step(
                t,
                StepInput::Feedback(fb([0.0, 0.0], [0.0, 0.0], -5, i as i16)),
            ) {
                stop = Some(reason);
                break;
            }
        }
        assert_eq!(stop, Some(StepStop::ObstacleVeto));

        // Case 2: LiDAR stops arriving mid-step -> StaleLidar terminates before duration cap.
        let mut stale = StepSupervisor::new(10, 0, StepMove::Forward { distance_m: 0.20 });
        let (mut t, arm) = run_preflight(&mut stale, true);
        assert!(
            stale
                .step(t + 5, StepInput::Request(Request::Arm { ticket: arm }))
                .is_none()
        );
        let Some(StepDecision::Prompt {
            prompt: Prompt::Hold { ticket },
        }) = stale.step(t + 10, StepInput::Tick)
        else {
            panic!("expected first hold prompt");
        };
        assert!(matches!(
            stale.step(t + 15, StepInput::Request(Request::Hold { ticket })),
            Some(StepDecision::Drive { .. })
        ));
        let mut stop_reason = None;
        for i in 1..=20 {
            t += 25;
            if let Some(StepDecision::Stop { reason }) =
                stale.step(t, StepInput::Feedback(fb([0.10, 0.10], [0.0, 0.0], -4, i)))
            {
                stop_reason = Some(reason);
                break;
            }
            if let Some(StepDecision::Prompt {
                prompt: Prompt::Hold { ticket },
            }) = stale.step(t, StepInput::Tick)
                && let Some(StepDecision::Stop { reason }) =
                    stale.step(t + 5, StepInput::Request(Request::Hold { ticket }))
            {
                stop_reason = Some(reason);
                break;
            }
        }
        assert_eq!(stop_reason, Some(StepStop::StaleLidar));
    }

    #[test]
    fn pivot_step_commands_opposite_wheels_and_terminates_on_release_or_target() {
        let mut sup = StepSupervisor::new(11, 0, StepMove::Pivot { angle_deg: -45.0 });
        let (t, arm) = run_preflight(&mut sup, false);
        assert!(
            sup.step(t + 5, StepInput::Request(Request::Arm { ticket: arm }))
                .is_none()
        );
        let Some(StepDecision::Prompt {
            prompt: Prompt::Hold { ticket },
        }) = sup.step(t + 10, StepInput::Tick)
        else {
            panic!("expected Hold prompt");
        };
        let grant = sup.step(t + 15, StepInput::Request(Request::Hold { ticket }));
        assert!(matches!(
            grant,
            Some(StepDecision::Drive {
                left_mps,
                right_mps,
                ..
            }) if left_mps == -STEP_PIVOT_WHEEL_MPS && right_mps == STEP_PIVOT_WHEEL_MPS
        ));
        // Operator release terminates immediately.
        assert_eq!(
            sup.step(t + 30, StepInput::Request(Request::Release)),
            Some(StepDecision::Stop {
                reason: StepStop::Released
            })
        );
    }
}
