//! Sim-to-real robustness stress suite comparing `Scripted` vs `Learned` navigation
//! across realistic sensing noise, dropouts, observation/motor latency, wheel asymmetry,
//! and mount calibration errors.

use crate::frontier::ExplorePolicy;
use crate::occupancy::Mount;
use crate::patrol::RoomLayout;
use crate::runtime::{
    ExperimentRuntime, FIXED_STEP_S, GoalOutcome, NavControllerKind, PerturbationModel,
    RuntimeCommand, RuntimeConfig,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum StressScenario {
    /// Clean baseline with exact sensing, calibration, and wheel actuation.
    Nominal,
    /// LD19 Gaussian range noise (±20 mm) with 8% ray dropouts and 5% full scan drops.
    SensorNoise,
    /// 100 ms scan pipeline latency (5 ticks) plus 60 ms first-order motor inertia.
    Latency100ms,
    /// Heavy 200 ms scan pipeline latency (10 ticks) plus 100 ms motor inertia.
    Latency200ms,
    /// Unequal wheel gains (L 0.88x / R 1.10x), ±0.03 m/s wheel slip, and 60 ms motor lag.
    DriveBias,
    /// Estimated mount off by +4.0° yaw and +2.5 cm forward offset relative to physical truth.
    Miscalibrated,
    /// Combined realistic RaspRover profile (noise + dropouts + 80 ms lag + wheel bias + calibration error).
    SimToReal,
}

impl StressScenario {
    pub const ALL: [Self; 7] = [
        Self::Nominal,
        Self::SensorNoise,
        Self::Latency100ms,
        Self::Latency200ms,
        Self::DriveBias,
        Self::Miscalibrated,
        Self::SimToReal,
    ];

    pub fn slug(self) -> &'static str {
        match self {
            Self::Nominal => "nominal",
            Self::SensorNoise => "sensor-noise",
            Self::Latency100ms => "latency-100ms",
            Self::Latency200ms => "latency-200ms",
            Self::DriveBias => "drive-bias",
            Self::Miscalibrated => "miscalibrated",
            Self::SimToReal => "sim-to-real",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Nominal => "Nominal (clean)",
            Self::SensorNoise => "Sensor noise & drops",
            Self::Latency100ms => "100 ms latency + lag",
            Self::Latency200ms => "200 ms latency + lag",
            Self::DriveBias => "Drive bias & slip",
            Self::Miscalibrated => "Mount miscalibration",
            Self::SimToReal => "Combined sim-to-real",
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        match s {
            "nominal" => Some(Self::Nominal),
            "sensor-noise" => Some(Self::SensorNoise),
            "latency-100ms" => Some(Self::Latency100ms),
            "latency-200ms" => Some(Self::Latency200ms),
            "drive-bias" => Some(Self::DriveBias),
            "miscalibrated" => Some(Self::Miscalibrated),
            "sim-to-real" => Some(Self::SimToReal),
            _ => None,
        }
    }

    pub fn perturbation(self, seed: u64) -> PerturbationModel {
        match self {
            Self::Nominal | Self::Miscalibrated => PerturbationModel::ideal().with_seed(seed),
            Self::SensorNoise => PerturbationModel {
                seed,
                range_noise_std_m: 0.020,
                ray_dropout_prob: 0.08,
                scan_drop_prob: 0.05,
                ..PerturbationModel::ideal()
            },
            Self::Latency100ms => PerturbationModel {
                seed,
                scan_delay_ticks: 5, // 100 ms
                motor_lag_s: 0.06,
                ..PerturbationModel::ideal()
            },
            Self::Latency200ms => PerturbationModel {
                seed,
                scan_delay_ticks: 10, // 200 ms
                motor_lag_s: 0.10,
                ..PerturbationModel::ideal()
            },
            Self::DriveBias => PerturbationModel {
                seed,
                left_wheel_scale: 0.88,
                right_wheel_scale: 1.10,
                wheel_slip_std_mps: 0.03,
                motor_lag_s: 0.06,
                ..PerturbationModel::ideal()
            },
            Self::SimToReal => PerturbationModel {
                seed,
                range_noise_std_m: 0.015,
                ray_dropout_prob: 0.06,
                scan_drop_prob: 0.05,
                scan_delay_ticks: 4, // 80 ms
                left_wheel_scale: 0.93,
                right_wheel_scale: 1.05,
                wheel_slip_std_mps: 0.02,
                motor_lag_s: 0.06,
            },
        }
    }

    pub fn estimated_mount(self) -> Mount {
        let mut m = Mount::mouse();
        match self {
            Self::Miscalibrated => {
                m.forward_deg = (m.forward_deg + 4.0).rem_euclid(360.0);
                m.forward_offset_m += 0.025;
            }
            Self::SimToReal => {
                m.forward_deg = (m.forward_deg + 2.5).rem_euclid(360.0);
                m.forward_offset_m += 0.015;
            }
            _ => {}
        }
        m
    }

    pub fn is_stochastic(self) -> bool {
        self.perturbation(1).is_stochastic()
    }
}

#[derive(Clone, Copy, Debug)]
pub struct StressTrialConfig {
    pub scenario: StressScenario,
    pub layout: RoomLayout,
    pub controller: NavControllerKind,
    pub policy: ExplorePolicy,
    pub seed: u64,
    pub max_ticks: u64,
}

impl StressTrialConfig {
    pub const DEFAULT_MAX_TICKS: u64 = 1750; // 35.0 s at 50 Hz
}

#[derive(Clone, Copy, Debug)]
pub struct StressTrialResult {
    pub scenario: StressScenario,
    pub layout: RoomLayout,
    pub controller: NavControllerKind,
    pub seed: u64,
    pub true_floor_pct: f64,
    pub wall_recall_pct: f64,
    pub false_free_obstacles: usize,
    pub wall_contacts: u64,
    pub reflex_veto_ticks: u64,
    pub completed_goals: usize,
    pub blocked_goals: usize,
    pub stalled_goals: usize,
    pub timed_out_goals: usize,
    pub sim_time_s: f64,
    pub actual_travel_m: f64,
    pub actual_turn_deg: f64,
    pub finished_cleanly: bool,
}

/// Run a single deterministic autonomous exploration trial under `cfg`.
pub fn run_stress_trial(cfg: &StressTrialConfig) -> StressTrialResult {
    let mut rt = ExperimentRuntime::new(RuntimeConfig {
        policy: cfg.policy,
        controller: cfg.controller,
        physical_mount: Mount::mouse(),
        estimated_mount: cfg.scenario.estimated_mount(),
        perturbation: cfg.scenario.perturbation(cfg.seed),
        ..RuntimeConfig::for_layout(cfg.layout)
    });
    rt.execute(RuntimeCommand::SetAutoExplore(true));

    let mut blocked_goals = 0usize;
    let mut stalled_goals = 0usize;
    let mut timed_out_goals = 0usize;
    let mut was_active = false;
    let mut finished_cleanly = false;

    for _ in 0..cfg.max_ticks {
        rt.step_ticks(1);
        let snap = rt.snapshot();
        if was_active && !snap.has_active_goal {
            match snap.last_goal_outcome {
                Some(GoalOutcome::Blocked) => blocked_goals += 1,
                Some(GoalOutcome::Stalled) => stalled_goals += 1,
                Some(GoalOutcome::TimedOut) => timed_out_goals += 1,
                _ => {}
            }
        }
        was_active = snap.has_active_goal;
        if !snap.auto_explore && !snap.has_active_goal {
            finished_cleanly = true;
            break;
        }
    }

    let snap = rt.snapshot();
    let score = rt.score();
    StressTrialResult {
        scenario: cfg.scenario,
        layout: cfg.layout,
        controller: cfg.controller,
        seed: cfg.seed,
        true_floor_pct: score.free_coverage_ratio * 100.0,
        wall_recall_pct: score.wall_recall_ratio * 100.0,
        false_free_obstacles: score.false_free_obstacles,
        wall_contacts: snap.wall_contacts,
        reflex_veto_ticks: snap.reflex_veto_ticks,
        completed_goals: snap.completed_goals,
        blocked_goals,
        stalled_goals,
        timed_out_goals,
        sim_time_s: snap.sim_time_s,
        actual_travel_m: snap.actual_travel_m,
        actual_turn_deg: snap.actual_turn_deg,
        finished_cleanly,
    }
}

#[derive(Clone, Copy, Debug)]
pub struct StressAggregate {
    pub trials: usize,
    pub mean_floor_pct: f64,
    pub min_floor_pct: f64,
    pub mean_wall_recall_pct: f64,
    pub total_contacts: u64,
    pub max_contacts: u64,
    pub total_false_free: usize,
    pub total_arrived: usize,
    pub total_failed: usize,
    pub mean_veto_s: f64,
    pub mean_travel_m: f64,
    pub finished_cleanly: usize,
}

pub fn aggregate_results(results: &[StressTrialResult]) -> StressAggregate {
    if results.is_empty() {
        return StressAggregate {
            trials: 0,
            mean_floor_pct: 0.0,
            min_floor_pct: 0.0,
            mean_wall_recall_pct: 0.0,
            total_contacts: 0,
            max_contacts: 0,
            total_false_free: 0,
            total_arrived: 0,
            total_failed: 0,
            mean_veto_s: 0.0,
            mean_travel_m: 0.0,
            finished_cleanly: 0,
        };
    }
    let n = results.len() as f64;
    StressAggregate {
        trials: results.len(),
        mean_floor_pct: results.iter().map(|r| r.true_floor_pct).sum::<f64>() / n,
        min_floor_pct: results
            .iter()
            .map(|r| r.true_floor_pct)
            .fold(f64::INFINITY, f64::min),
        mean_wall_recall_pct: results.iter().map(|r| r.wall_recall_pct).sum::<f64>() / n,
        total_contacts: results.iter().map(|r| r.wall_contacts).sum(),
        max_contacts: results.iter().map(|r| r.wall_contacts).max().unwrap_or(0),
        total_false_free: results.iter().map(|r| r.false_free_obstacles).sum(),
        total_arrived: results.iter().map(|r| r.completed_goals).sum(),
        total_failed: results
            .iter()
            .map(|r| r.blocked_goals + r.stalled_goals + r.timed_out_goals)
            .sum(),
        mean_veto_s: results
            .iter()
            .map(|r| r.reflex_veto_ticks as f64 * FIXED_STEP_S)
            .sum::<f64>()
            / n,
        mean_travel_m: results.iter().map(|r| r.actual_travel_m).sum::<f64>() / n,
        finished_cleanly: results.iter().filter(|r| r.finished_cleanly).count(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stress_trial_is_bit_deterministic_for_same_seed() {
        let cfg = StressTrialConfig {
            scenario: StressScenario::SimToReal,
            layout: RoomLayout::TwoBoxes,
            controller: NavControllerKind::Learned,
            policy: ExplorePolicy::Geometry,
            seed: 7,
            max_ticks: 600,
        };
        let a = run_stress_trial(&cfg);
        let b = run_stress_trial(&cfg);
        assert_eq!(a.true_floor_pct.to_bits(), b.true_floor_pct.to_bits());
        assert_eq!(a.actual_travel_m.to_bits(), b.actual_travel_m.to_bits());
        assert_eq!(a.wall_contacts, b.wall_contacts);
        assert_eq!(a.reflex_veto_ticks, b.reflex_veto_ticks);
        assert_eq!(a.completed_goals, b.completed_goals);
    }

    #[test]
    fn nominal_stress_baseline_matches_zero_contacts_and_zero_false_free() {
        for controller in [NavControllerKind::Scripted, NavControllerKind::Learned] {
            let res = run_stress_trial(&StressTrialConfig {
                scenario: StressScenario::Nominal,
                layout: RoomLayout::Crossroads,
                controller,
                policy: ExplorePolicy::Geometry,
                seed: 1,
                max_ticks: 1200,
            });
            assert_eq!(res.wall_contacts, 0);
            assert_eq!(res.false_free_obstacles, 0);
            assert!(res.true_floor_pct >= 85.0);
        }
    }
}
