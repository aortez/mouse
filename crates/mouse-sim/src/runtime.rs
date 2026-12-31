//! Deterministic headless experiment runtime separating simulated world truth,
//! runtime sensor overrides, Mouse's occupancy belief, navigation controller,
//! and the controller-independent Reflex motion supervisor.

use std::collections::VecDeque;

use rapier2d::prelude::{PointQuery, Segment, Vector};

use crate::comparison::bearing_deg;
use crate::destination::{Drive, DriveFrame, Status};
use crate::frontier::{CandidateView, ExplorePolicy, recommend_views};
use crate::ld19::Sample;
use crate::learned_nav::NavNet;
use crate::localization::{Exposure, Localizer, Reading, Settings};
use crate::mission::{Action as MissionAction, Mission, MissionFrame, Phase};
use crate::occupancy::{
    CellCounts, CellState, DEFAULT_CELL_M, IntegrateStats, Mount, OccupancyGrid, Pose,
};
use crate::patrol::{DynamicRoom, RoomLayout, SCAN_DT_S};
use crate::polar::{PolarObservation, drive_toward_view_raw};
use crate::reflex::{
    ForwardClearance, MAX_SCAN_AGE_S, Passage, ReflexVeto, supervise_with_passage,
};
use crate::roam::{RoamConfig, RoamController};

/// Fixed 50 Hz physics & control quantum (`5 * 0.02 s = 0.10 s = SCAN_DT_S`).
pub const FIXED_STEP_S: f64 = 0.02;
const SCAN_TICKS: u64 = 5;
const MAX_SERIES_LEN: usize = 600;
const BLOCKED_GOAL_TICKS: u32 = 35; // 0.70 s continuously vetoed with fresh scans
const NO_PROGRESS_STALL_TICKS: u32 = 140; // 2.80 s without spatial or angular progress
const MAX_GOAL_TICKS: u32 = 750; // 15.0 s hard per-goal timeout

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GoalOutcome {
    InProgress,
    Arrived,
    Blocked,
    Stalled,
    TimedOut,
    Cancelled,
}

impl GoalOutcome {
    pub fn label(self) -> &'static str {
        match self {
            Self::InProgress => "InProgress",
            Self::Arrived => "Arrived",
            Self::Blocked => "Blocked",
            Self::Stalled => "Stalled",
            Self::TimedOut => "TimedOut",
            Self::Cancelled => "Cancelled",
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum NavControllerKind {
    /// Deterministic polar potential-field / pure-pursuit controller.
    #[default]
    Scripted,
    /// Compact `111 -> 32 -> 16 -> 2` ego-centric polar MLP neural controller.
    Learned,
}

impl NavControllerKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::Scripted => "Scripted",
            Self::Learned => "Learned (MLP)",
        }
    }

    pub fn slug(self) -> &'static str {
        match self {
            Self::Scripted => "scripted",
            Self::Learned => "learned",
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StepMetrics {
    pub scan_seq: u64,
    pub time_s: f64,
    pub counts: CellCounts,
    pub frontiers: usize,
    pub cleared_obstacles: usize,
    pub last_scan: IntegrateStats,
}

/// Deterministic hardware-imperfection model for sim-to-real robustness experiments.
///
/// World truth stays physically exact while sensor observations and wheel actuation
/// experience repeatable seeded perturbations.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PerturbationModel {
    /// Seed for deterministic per-scan and per-tick perturbations.
    pub seed: u64,
    /// Additive Gaussian range noise std in metres applied to non-masked hits.
    pub range_noise_std_m: f64,
    /// Fraction `[0.0, 1.0)` of non-masked LiDAR rays randomly dropped (`range_mm = 0`).
    pub ray_dropout_prob: f64,
    /// Fraction `[0.0, 1.0)` of full 10 Hz scans randomly dropped after the initial scan.
    pub scan_drop_prob: f64,
    /// Observation pipeline delay in fixed `20 ms` ticks (e.g. `5` = `100 ms`).
    pub scan_delay_ticks: u64,
    /// Multiplicative left wheel gain (`1.0` = nominal).
    pub left_wheel_scale: f64,
    /// Multiplicative right wheel gain (`1.0` = nominal).
    pub right_wheel_scale: f64,
    /// Additive Gaussian wheel-speed slip std in `m/s` while wheels are moving.
    pub wheel_slip_std_mps: f64,
    /// First-order actuator lag time constant in seconds (`0.0` = instantaneous).
    pub motor_lag_s: f64,
}

impl Default for PerturbationModel {
    fn default() -> Self {
        Self::ideal()
    }
}

impl PerturbationModel {
    pub const fn ideal() -> Self {
        Self {
            seed: 1,
            range_noise_std_m: 0.0,
            ray_dropout_prob: 0.0,
            scan_drop_prob: 0.0,
            scan_delay_ticks: 0,
            left_wheel_scale: 1.0,
            right_wheel_scale: 1.0,
            wheel_slip_std_mps: 0.0,
            motor_lag_s: 0.0,
        }
    }

    pub fn with_seed(mut self, seed: u64) -> Self {
        self.seed = seed;
        self
    }

    pub fn is_stochastic(&self) -> bool {
        self.range_noise_std_m > 0.0
            || self.ray_dropout_prob > 0.0
            || self.scan_drop_prob > 0.0
            || self.wheel_slip_std_mps > 0.0
    }
}

/// Small reproducible random stream for offline sensor and drive simulations.
#[derive(Clone, Copy, Debug)]
pub struct SimRng {
    state: u64,
}

impl SimRng {
    pub fn new(seed: u64) -> Self {
        let mixed = seed ^ 0x9e37_79b9_7f4a_7c15;
        Self {
            state: if mixed == 0 {
                0xdead_beef_cafe_babe
            } else {
                mixed
            },
        }
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.state = x;
        x.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }

    /// Uniform in `[0.0, 1.0)`.
    pub fn next_f64(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64) * (1.0 / ((1_u64 << 53) as f64))
    }

    /// Standard normal `N(0, 1)` via Box-Muller transform.
    pub fn next_normal(&mut self) -> f64 {
        let u1 = self.next_f64().max(1e-12);
        let u2 = self.next_f64();
        (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()
    }
}

#[derive(Clone, Debug)]
enum ScanOrigin {
    Reference(Pose),
    Measured(Exposure),
}

#[derive(Clone, Debug)]
struct DelayedScan {
    deliver_tick: u64,
    seq: u64,
    captured_at_s: f64,
    origin: ScanOrigin,
    captured_travel_m: f64,
    samples: Vec<Sample>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum SensorOverride {
    /// Drop the entire scan at 1-based `scan_seq` (clock advances, no scan arrives).
    DropScan { scan_seq: u64 },
    /// Replace all sample ranges with `0 mm` at 1-based `scan_seq`.
    ForceZeroRanges { scan_seq: u64 },
    /// Zero out ranges in raw degree interval `[start_raw_deg, end_raw_deg)` at `scan_seq`.
    BlindRawSector {
        scan_seq: u64,
        start_raw_deg: f64,
        end_raw_deg: f64,
    },
}

#[derive(Clone, Debug)]
pub enum RuntimeCommand {
    /// Apply manual wheel speeds `(left_mps, right_mps)`. Non-zero input cancels auto-explore.
    SetManualWheels { left_mps: f64, right_mps: f64 },
    /// Trigger an immediate LiDAR sweep (optionally advancing virtual time by `advance_time_s`).
    TriggerSingleScan { advance_time_s: f64 },
    /// Enable or disable continuous 10 Hz LiDAR scanning while stepping.
    SetLiveScanning(bool),
    /// Enable or disable continuous autonomous frontier exploration.
    SetAutoExplore(bool),
    /// Enable or disable continuous fluid cruising ("drive around") across open space.
    SetCruise(bool),
    /// Switch the frontier ranking policy (`Geometry` vs `Nearest`).
    SetPolicy(ExplorePolicy),
    /// Switch the local navigation controller (`Scripted` vs `Learned`).
    SetController(NavControllerKind),
    /// Dispatch closed-loop navigation toward `CandidateView`.
    DispatchGoal(CandidateView),
    /// Navigate to a point on the simulated D03 belief map.
    DriveTo([f64; 2]),
    /// Edit or control an ordered D03 mission.
    Mission(MissionAction),
    /// Restart a D03 experiment with a new pose source and sensor preset.
    SetLocalization(Settings),
    /// Cancel any active navigation goal.
    CancelGoal,
    /// Toggle or set presence of the movable west box in the underlying world truth.
    SetMovableBoxPresent(bool),
    /// Reposition the movable west box center in the underlying world truth.
    SetMovableBoxCenter { x_m: f32, y_m: f32 },
    /// Update Mouse's estimated sensor mount calibration without altering world truth.
    SetEstimatedMount(Mount),
    /// Register a deterministic sensor override for fault-injection testing.
    AddSensorOverride(SensorOverride),
    /// Remove all registered sensor overrides.
    ClearSensorOverrides,
    /// Switch to a preset room layout and reset pose, world truth, and belief map.
    SetLayout(RoomLayout),
    /// Replace both test pieces and the opening, restarting at the parked pose.
    SetTestLane(crate::depth::Lane),
    /// Reset the runtime back to its initial world, starting pose, and empty belief map.
    Reset,
}

/// Evidence from the gate that evaluated the last tick. A newer scan can
/// arrive before the desktop renders that tick.
#[derive(Clone, Copy, Debug)]
pub struct ReflexStop {
    pub reason: ReflexVeto,
    pub bin: Option<crate::polar::PolarBin>,
    pub scanner: Pose,
    pub scan_age_s: f64,
    pub requested_wheels: (f64, f64),
}

#[derive(Clone, Copy, Debug)]
pub struct RuntimeSnapshot {
    pub layout: RoomLayout,
    pub tick_count: u64,
    pub sim_time_s: f64,
    pub scan_seq: u64,
    pub scan_age_s: f64,
    pub pose: Pose,
    pub live_scanning: bool,
    pub auto_explore: bool,
    pub cruise: bool,
    pub cruise_target_xy: Option<(f64, f64)>,
    pub policy: ExplorePolicy,
    pub controller: NavControllerKind,
    pub has_active_goal: bool,
    pub last_goal_outcome: Option<GoalOutcome>,
    pub completed_goals: usize,
    pub actual_travel_m: f64,
    pub actual_turn_deg: f64,
    pub travel_since_scan_m: f64,
    pub wall_contacts: u64,
    pub reflex_veto_ticks: u64,
    pub last_commanded_wheels: (f64, f64),
    pub last_veto: Option<ReflexVeto>,
    pub reflex_stop: Option<ReflexStop>,
    pub movable_box_present: bool,
}

#[derive(Clone, Debug)]
pub struct RuntimeConfig {
    pub room: DynamicRoom,
    /// Sample fixed depth cameras at each scan opportunity, even if LiDAR drops.
    pub simulate_depth: bool,
    pub start_pose: Pose,
    pub physical_mount: Mount,
    pub estimated_mount: Mount,
    pub extent_m: f64,
    pub cell_m: f64,
    pub live_scanning: bool,
    pub policy: ExplorePolicy,
    pub controller: NavControllerKind,
    pub perturbation: PerturbationModel,
}

impl RuntimeConfig {
    pub fn for_layout(layout: RoomLayout) -> Self {
        Self {
            room: DynamicRoom::from_layout(layout),
            start_pose: layout.default_start_pose(),
            ..Self::default()
        }
    }
}

impl Default for RuntimeConfig {
    fn default() -> Self {
        Self {
            room: DynamicRoom::default(),
            simulate_depth: false,
            start_pose: RoomLayout::TwoBoxes.default_start_pose(),
            physical_mount: Mount::mouse(),
            estimated_mount: Mount::mouse(),
            extent_m: 2.0,
            cell_m: DEFAULT_CELL_M,
            live_scanning: true,
            policy: ExplorePolicy::Geometry,
            controller: NavControllerKind::Scripted,
            perturbation: PerturbationModel::ideal(),
        }
    }
}

#[derive(Clone, Debug)]
pub struct RuntimeCheckpoint {
    state: RuntimeState,
    nav_net: NavNet,
    recorded_commands: Vec<(u64, RuntimeCommand)>,
}

#[derive(Clone, Debug)]
struct RuntimeState {
    initial_room: DynamicRoom,
    localizer: Option<Localizer>,
    estimate_trail: VecDeque<Pose>,
    initial_pose: Pose,
    room: DynamicRoom,
    physical_mount: Mount,
    estimated_mount: Mount,
    pose: Pose,
    grid: OccupancyGrid,
    frontiers: Vec<(usize, usize)>,
    last_samples: Vec<Sample>,
    last_scan_time_s: Option<f64>,
    scan_seq: u64,
    tick_count: u64,
    sim_time_s: f64,
    step_accum_s: f64,
    scan_tick_accum: u64,
    depth: Option<Vec<crate::depth::Capture>>,
    trail: Vec<Pose>,
    series: Vec<StepMetrics>,
    live_scanning: bool,
    auto_explore: bool,
    cruise: bool,
    cruise_target_xy: Option<(f64, f64)>,
    roam: RoamController,
    policy: ExplorePolicy,
    controller: NavControllerKind,
    manual_wheels: (f64, f64),
    active_goal: Option<CandidateView>,
    drive: Option<Drive>,
    mission: Option<Mission>,
    waypoint_idx: usize,
    goal_elapsed_ticks: u32,
    goal_blocked_ticks: u32,
    goal_no_progress_ticks: u32,
    goal_best_dist_m: f64,
    goal_best_yaw_err_deg: f64,
    last_goal_outcome: Option<GoalOutcome>,
    failed_goals: Vec<(f64, f64)>,
    completed_goals: usize,
    actual_travel_m: f64,
    actual_turn_deg: f64,
    travel_since_scan_m: f64,
    wall_contacts: u64,
    reflex_veto_ticks: u64,
    last_commanded_wheels: (f64, f64),
    actual_wheels: (f64, f64),
    yaw_dps: f64,
    reflex_stop: Option<ReflexStop>,
    last_scan_pose: Pose,
    overrides: Vec<SensorOverride>,
    perturbation: PerturbationModel,
    rng: SimRng,
    pending_scans: VecDeque<DelayedScan>,
}

#[derive(Clone, Debug)]
pub struct TransitContext {
    pub polar: PolarObservation,
    pub next_wp: (f64, f64),
    pub goal_xy: (f64, f64),
    pub goal_heading_deg: f64,
}

pub struct ExperimentRuntime {
    state: RuntimeState,
    nav_net: NavNet,
    recorded_commands: Vec<(u64, RuntimeCommand)>,
}

impl ExperimentRuntime {
    pub fn new(config: RuntimeConfig) -> Self {
        let d03 = config.simulate_depth
            && config.physical_mount == crate::rig::SensorRig::Centered.lidar();
        Self::create(config, d03)
    }

    /// Isolated controller comparisons keep their original reference map
    /// for scoring. DriveTo requires a sensor-derived pose.
    pub fn sensor_trial(config: RuntimeConfig) -> Self {
        Self::create(config, false)
    }

    fn create(config: RuntimeConfig, localized: bool) -> Self {
        let mut rt = Self {
            state: RuntimeState {
                initial_room: config.room.clone(),
                localizer: localized
                    .then(|| Localizer::new(config.start_pose, Settings::default())),
                estimate_trail: VecDeque::new(),
                initial_pose: config.start_pose,
                room: config.room,
                physical_mount: config.physical_mount,
                estimated_mount: config.estimated_mount,
                pose: config.start_pose,
                grid: OccupancyGrid::centered(config.extent_m, config.cell_m),
                frontiers: Vec::new(),
                last_samples: Vec::new(),
                last_scan_time_s: None,
                scan_seq: 0,
                tick_count: 0,
                sim_time_s: 0.0,
                step_accum_s: 0.0,
                scan_tick_accum: 0,
                depth: config.simulate_depth.then(|| Vec::with_capacity(3)),
                trail: vec![config.start_pose],
                series: Vec::new(),
                live_scanning: config.live_scanning,
                auto_explore: false,
                cruise: false,
                cruise_target_xy: None,
                roam: RoamController::new(RoamConfig::default()),
                policy: config.policy,
                controller: config.controller,
                manual_wheels: (0.0, 0.0),
                active_goal: None,
                drive: None,
                mission: None,
                waypoint_idx: 0,
                goal_elapsed_ticks: 0,
                goal_blocked_ticks: 0,
                goal_no_progress_ticks: 0,
                goal_best_dist_m: 0.0,
                goal_best_yaw_err_deg: 0.0,
                last_goal_outcome: None,
                failed_goals: Vec::new(),
                completed_goals: 0,
                actual_travel_m: 0.0,
                actual_turn_deg: 0.0,
                travel_since_scan_m: 0.0,
                wall_contacts: 0,
                reflex_veto_ticks: 0,
                last_commanded_wheels: (0.0, 0.0),
                actual_wheels: (0.0, 0.0),
                yaw_dps: 0.,
                reflex_stop: None,
                last_scan_pose: config.start_pose,
                overrides: Vec::new(),
                perturbation: config.perturbation,
                rng: SimRng::new(config.perturbation.seed),
                pending_scans: VecDeque::new(),
            },
            nav_net: NavNet::pretrained(),
            recorded_commands: Vec::new(),
        };
        rt.capture_scan_inner(true);
        rt
    }

    /// Replace the neural navigation network used when `NavControllerKind::Learned` is selected.
    pub fn set_nav_net(&mut self, net: NavNet) {
        self.nav_net = net;
    }

    pub fn nav_net(&self) -> &NavNet {
        &self.nav_net
    }

    /// Return the current transit observation and active waypoint/goal if Mouse is navigating
    /// toward a viewpoint position (`dist_final > 0.055 m`), used by DAgger data collection.
    pub fn active_transit_context(&self) -> Option<TransitContext> {
        let goal = self.state.active_goal.as_ref()?;
        let goal_xy = (goal.pose.x_m, goal.pose.y_m);
        let pose = self.navigation_pose();
        if (goal_xy.0 - pose.x_m).hypot(goal_xy.1 - pose.y_m) <= 0.055 {
            return None;
        }
        let next_wp = goal
            .path
            .get(self.state.waypoint_idx)
            .copied()
            .unwrap_or(goal_xy);
        let polar = self.polar_observation(Some(next_wp));
        Some(TransitContext {
            polar,
            next_wp,
            goal_xy,
            goal_heading_deg: goal.pose.heading_deg,
        })
    }

    pub fn snapshot(&self) -> RuntimeSnapshot {
        RuntimeSnapshot {
            layout: self.state.room.layout,
            tick_count: self.state.tick_count,
            sim_time_s: self.state.sim_time_s,
            scan_seq: self.state.scan_seq,
            scan_age_s: self.scan_age_s(),
            pose: self.state.pose,
            live_scanning: self.state.live_scanning,
            auto_explore: self.state.auto_explore,
            cruise: self.state.cruise,
            cruise_target_xy: self.state.cruise_target_xy,
            policy: self.state.policy,
            controller: self.state.controller,
            has_active_goal: self.state.active_goal.is_some() || self.driving(),
            last_goal_outcome: self.state.last_goal_outcome,
            completed_goals: self.state.completed_goals,
            actual_travel_m: self.state.actual_travel_m,
            actual_turn_deg: self.state.actual_turn_deg,
            travel_since_scan_m: self.state.travel_since_scan_m,
            wall_contacts: self.state.wall_contacts,
            reflex_veto_ticks: self.state.reflex_veto_ticks,
            last_commanded_wheels: self.state.last_commanded_wheels,
            last_veto: self.state.reflex_stop.map(|s| s.reason),
            reflex_stop: self.state.reflex_stop,
            movable_box_present: self.state.room.movable_box_present,
        }
    }

    pub fn checkpoint(&self) -> RuntimeCheckpoint {
        RuntimeCheckpoint {
            state: self.state.clone(),
            nav_net: self.nav_net.clone(),
            recorded_commands: self.recorded_commands.clone(),
        }
    }

    pub fn restore(&mut self, checkpoint: RuntimeCheckpoint) {
        self.state = checkpoint.state;
        self.nav_net = checkpoint.nav_net;
        self.recorded_commands = checkpoint.recorded_commands;
    }

    /// At most the last three consecutive depth frames. Part of a checkpoint.
    pub fn depth_window(&self) -> &[crate::depth::Capture] {
        self.state.depth.as_deref().unwrap_or_default()
    }

    pub fn room(&self) -> &DynamicRoom {
        &self.state.room
    }

    pub fn physical_mount(&self) -> &Mount {
        &self.state.physical_mount
    }

    pub fn estimated_mount(&self) -> &Mount {
        &self.state.estimated_mount
    }

    /// Ground truth for rendering, generating observations and scoring.
    pub fn pose(&self) -> Pose {
        self.state.pose
    }

    pub fn localization(&self) -> Option<Reading> {
        self.state.localizer.as_ref().map(|l| l.reading)
    }

    pub fn navigation_pose(&self) -> Pose {
        self.state
            .localizer
            .as_ref()
            .map_or_else(|| self.pose(), |l| l.reading.selected().pose)
    }

    pub fn estimate_trail(&self) -> &VecDeque<Pose> {
        &self.state.estimate_trail
    }

    fn odometer_m(&self) -> f64 {
        self.state
            .localizer
            .as_ref()
            .map_or(self.state.actual_travel_m, |l| l.travel_m)
    }

    fn measured_motion(&self) -> ((f64, f64), f64) {
        self.state
            .localizer
            .as_ref()
            .map_or((self.state.actual_wheels, self.state.yaw_dps), |l| {
                (l.encoders, l.yaw_dps)
            })
    }

    pub fn grid(&self) -> &OccupancyGrid {
        &self.state.grid
    }

    pub fn frontiers(&self) -> &[(usize, usize)] {
        &self.state.frontiers
    }

    pub fn last_scan_pose(&self) -> Pose {
        self.state.last_scan_pose
    }

    pub fn last_samples(&self) -> &[Sample] {
        &self.state.last_samples
    }

    pub fn trail(&self) -> &[Pose] {
        &self.state.trail
    }

    pub fn series(&self) -> &[StepMetrics] {
        &self.state.series
    }

    pub fn active_goal(&self) -> Option<&CandidateView> {
        self.state.active_goal.as_ref()
    }

    pub fn drive_frame(&self) -> Option<&std::sync::Arc<DriveFrame>> {
        self.state
            .mission
            .as_ref()
            .and_then(Mission::drive_frame)
            .or_else(|| self.state.drive.as_ref().map(|d| &d.frame))
    }

    pub fn mission(&self) -> Option<&std::sync::Arc<MissionFrame>> {
        self.state.mission.as_ref().map(|m| &m.frame)
    }

    pub fn driving(&self) -> bool {
        if let Some(m) = self.mission() {
            return m.phase.active();
        }
        self.drive_frame().is_some_and(|f| f.status.active())
    }

    pub fn has_destination(&self) -> bool {
        self.state.drive.is_some() || self.state.mission.is_some()
    }

    /// Checked counterpart to execute for interactive and socket clients.
    pub fn mission_action(&mut self, action: MissionAction) -> Result<(), &'static str> {
        self.apply_mission(action)?;
        self.recorded_commands
            .push((self.state.tick_count, RuntimeCommand::Mission(action)));
        Ok(())
    }

    fn apply_mission(&mut self, action: MissionAction) -> Result<(), &'static str> {
        if !self.supports_drive_to() || !self.state.live_scanning {
            return Err("Use D03 with physical calibration and live scanning");
        }
        match action {
            MissionAction::New => {
                if self.mission().is_some_and(|f| f.phase.active()) {
                    return Err("Cancel the running mission first");
                }
                self.take_drive_control();
                self.state.mission = Some(Mission::default());
            }
            MissionAction::Cancel => {
                if self.state.mission.is_none() {
                    return Err("No mission to cancel");
                }
                self.clear_drive();
                return Ok(());
            }
            _ => {
                let estimate = self.localization().expect("D03 mission").selected();
                self.state
                    .mission
                    .as_mut()
                    .ok_or("Create a mission first")?
                    .command(
                        action,
                        estimate.pose,
                        estimate.radius_m,
                        self.state.tick_count,
                        &self.state.grid,
                    )?;
            }
        }
        self.state.last_commanded_wheels = (0., 0.);
        self.update_mission_outcome();
        Ok(())
    }

    fn update_mission_outcome(&mut self) {
        let m = self.mission().expect("mission in progress");
        self.state.last_goal_outcome = match m.phase {
            Phase::Draft => None,
            Phase::Held => Some(GoalOutcome::Blocked),
            // A timed exploration can retire a viewpoint and still reach home.
            // Explicit queues require every requested stop for full completion.
            Phase::Finished if m.exploration.is_none() && m.skipped() != 0 => {
                Some(GoalOutcome::Cancelled)
            }
            Phase::Finished => Some(GoalOutcome::Arrived),
            _ => Some(GoalOutcome::InProgress),
        };
    }

    pub fn supports_drive_to(&self) -> bool {
        let d03 = crate::rig::SensorRig::Centered.lidar();
        self.state.localizer.is_some()
            && self.state.depth.is_some()
            && self.physical_mount() == &d03
            && self.estimated_mount() == &d03
    }

    fn clear_drive(&mut self) {
        if self.driving() || self.mission().is_some_and(|m| m.phase == Phase::Paused) {
            self.state.last_goal_outcome = Some(GoalOutcome::Cancelled);
            self.state.last_commanded_wheels = (0., 0.);
        }
        self.state.drive = None;
        self.state.mission = None;
    }

    fn take_drive_control(&mut self) {
        self.clear_drive();
        self.state.auto_explore = false;
        self.state.cruise = false;
        self.state.cruise_target_xy = None;
        self.state.manual_wheels = (0., 0.);
        self.state.last_commanded_wheels = (0., 0.);
        self.state.active_goal = None;
        self.state.reflex_stop = None;
    }

    pub fn recorded_commands(&self) -> &[(u64, RuntimeCommand)] {
        &self.recorded_commands
    }

    pub fn scan_age_s(&self) -> f64 {
        self.state
            .last_scan_time_s
            .map_or(f64::INFINITY, |t| (self.state.sim_time_s - t).max(0.0))
    }

    pub fn candidates(&self) -> Vec<CandidateView> {
        recommend_views(
            &self.state.grid,
            self.navigation_pose(),
            &self.state.estimated_mount,
            self.state.policy,
        )
    }

    pub fn polar_observation(&self, goal_xy: Option<(f64, f64)>) -> PolarObservation {
        PolarObservation::from_scan(
            self.navigation_pose(),
            &self.state.estimated_mount,
            &self.state.last_samples,
            goal_xy,
        )
    }

    pub fn score(&self) -> RoomScore {
        score_against_room(&self.state.room, &self.state.grid)
    }

    pub fn execute(&mut self, command: RuntimeCommand) {
        let should_record = !matches!(
            &command,
            RuntimeCommand::SetManualWheels {
                left_mps,
                right_mps
            } if (*left_mps - self.state.manual_wheels.0).abs() <= 1e-9
                && (*right_mps - self.state.manual_wheels.1).abs() <= 1e-9
        );
        if should_record {
            self.recorded_commands
                .push((self.state.tick_count, command.clone()));
        }
        match command {
            RuntimeCommand::SetManualWheels {
                left_mps,
                right_mps,
            } => {
                let moving = left_mps.abs() > 1e-4 || right_mps.abs() > 1e-4;
                self.state.manual_wheels = (left_mps, right_mps);
                if moving {
                    self.clear_drive();
                    self.state.auto_explore = false;
                    self.state.cruise = false;
                    self.state.cruise_target_xy = None;
                    if self.state.active_goal.is_some() {
                        self.finish_goal(GoalOutcome::Cancelled, false);
                    }
                }
            }
            RuntimeCommand::TriggerSingleScan { advance_time_s } => {
                if advance_time_s > 0.0 && advance_time_s.is_finite() {
                    self.state.sim_time_s += advance_time_s;
                }
                self.capture_scan();
            }
            RuntimeCommand::SetLiveScanning(enabled) => {
                if !enabled {
                    self.clear_drive();
                }
                self.state.live_scanning = enabled;
            }
            RuntimeCommand::SetAutoExplore(enabled) => {
                self.clear_drive();
                self.state.auto_explore = enabled;
                if enabled {
                    self.state.cruise = false;
                    self.state.cruise_target_xy = None;
                    self.state.failed_goals.clear();
                } else if self.state.active_goal.is_some() {
                    self.finish_goal(GoalOutcome::Cancelled, false);
                }
            }
            RuntimeCommand::SetCruise(enabled) => {
                if enabled {
                    self.clear_drive();
                }
                self.state.cruise = enabled;
                if enabled {
                    self.state.auto_explore = false;
                    if self.state.active_goal.is_some() {
                        self.finish_goal(GoalOutcome::Cancelled, false);
                    }
                    self.state.roam.reset();
                } else {
                    self.state.cruise_target_xy = None;
                }
            }
            RuntimeCommand::SetPolicy(policy) => {
                self.state.policy = policy;
            }
            RuntimeCommand::SetController(controller) => {
                self.state.controller = controller;
            }
            RuntimeCommand::DispatchGoal(goal) => {
                self.clear_drive();
                self.state.cruise = false;
                self.state.cruise_target_xy = None;
                self.start_goal(goal);
            }
            RuntimeCommand::SetLocalization(settings) => {
                if let Some(l) = &mut self.state.localizer {
                    self.state.perturbation = settings.profile.perturbation();
                    l.reading.settings = settings;
                    self.reset_state();
                }
            }
            RuntimeCommand::Mission(action) => {
                let _ = self.apply_mission(action);
            }
            RuntimeCommand::DriveTo(goal) => {
                self.take_drive_control();
                if self.supports_drive_to()
                    && self.state.live_scanning
                    && goal.iter().all(|x| x.is_finite())
                {
                    self.state.drive = Some(Drive::new(self.navigation_pose(), goal));
                    self.state.last_goal_outcome = Some(GoalOutcome::InProgress);
                } else {
                    self.state.last_goal_outcome = Some(GoalOutcome::Blocked);
                }
            }
            RuntimeCommand::CancelGoal => {
                self.clear_drive();
                if self.state.active_goal.is_some() {
                    self.finish_goal(GoalOutcome::Cancelled, false);
                }
            }
            RuntimeCommand::SetMovableBoxPresent(present) => {
                self.state.room.movable_box_present = present;
                self.state.failed_goals.clear();
            }
            RuntimeCommand::SetMovableBoxCenter { x_m, y_m } => {
                self.state.room.set_movable_box_center(x_m, y_m);
                self.state.failed_goals.clear();
            }
            RuntimeCommand::SetEstimatedMount(mount) => {
                self.clear_drive();
                if mount != self.state.estimated_mount
                    && let Some(l) = &mut self.state.localizer
                {
                    l.reset_reference();
                }
                self.state.estimated_mount = mount;
            }
            RuntimeCommand::AddSensorOverride(ov) => {
                self.state.overrides.push(ov);
            }
            RuntimeCommand::ClearSensorOverrides => {
                self.state.overrides.clear();
            }
            RuntimeCommand::SetTestLane(lane) => {
                self.state.initial_room = DynamicRoom::test_lane(lane);
                self.state.initial_pose = RoomLayout::TestLane.default_start_pose();
                self.reset_state();
            }
            RuntimeCommand::SetLayout(layout) => {
                self.state.initial_room = DynamicRoom::from_layout(layout);
                self.state.initial_pose = layout.default_start_pose();
                self.reset_state();
            }
            RuntimeCommand::Reset => {
                self.reset_state();
            }
        }
    }

    fn reset_state(&mut self) {
        let overrides = self.state.overrides.clone();
        let estimated_mount = self.state.estimated_mount.clone();
        let physical_mount = self.state.physical_mount.clone();
        let live_scanning = self.state.live_scanning;
        let policy = self.state.policy;
        self.state.room = self.state.initial_room.clone();
        self.state.pose = self.state.initial_pose;
        self.state.estimate_trail.clear();
        if let Some(l) = &mut self.state.localizer {
            *l = Localizer::new(self.state.initial_pose, l.reading.settings);
        }
        self.state.physical_mount = physical_mount;
        self.state.estimated_mount = estimated_mount;
        self.state.grid.reset();
        self.state.frontiers.clear();
        self.state.last_samples.clear();
        if let Some(depth) = &mut self.state.depth {
            depth.clear();
        }
        self.state.last_scan_time_s = None;
        self.state.scan_seq = 0;
        self.state.tick_count = 0;
        self.state.sim_time_s = 0.0;
        self.state.step_accum_s = 0.0;
        self.state.scan_tick_accum = 0;
        self.state.trail.clear();
        self.state.trail.push(self.state.pose);
        self.state.series.clear();
        self.state.live_scanning = live_scanning;
        self.state.auto_explore = false;
        self.state.cruise = false;
        self.state.cruise_target_xy = None;
        self.state.roam.reset();
        self.state.policy = policy;
        self.state.manual_wheels = (0.0, 0.0);
        self.state.active_goal = None;
        self.state.drive = None;
        self.state.mission = None;
        self.state.waypoint_idx = 0;
        self.state.goal_elapsed_ticks = 0;
        self.state.goal_blocked_ticks = 0;
        self.state.goal_no_progress_ticks = 0;
        self.state.goal_best_dist_m = 0.0;
        self.state.goal_best_yaw_err_deg = 0.0;
        self.state.last_goal_outcome = None;
        self.state.failed_goals.clear();
        self.state.completed_goals = 0;
        self.state.actual_travel_m = 0.0;
        self.state.actual_turn_deg = 0.0;
        self.state.travel_since_scan_m = 0.0;
        self.state.wall_contacts = 0;
        self.state.reflex_veto_ticks = 0;
        self.state.last_commanded_wheels = (0.0, 0.0);
        self.state.actual_wheels = (0.0, 0.0);
        self.state.yaw_dps = 0.;
        self.state.reflex_stop = None;
        self.state.overrides = overrides;
        self.state.rng = SimRng::new(self.state.perturbation.seed);
        self.state.pending_scans.clear();
        self.state.last_scan_pose = self.state.initial_pose;
        self.capture_scan_inner(true);
    }

    fn start_goal(&mut self, goal: CandidateView) {
        let pose = self.navigation_pose();
        self.state.goal_best_dist_m = (goal.pose.x_m - pose.x_m).hypot(goal.pose.y_m - pose.y_m);
        self.state.goal_best_yaw_err_deg =
            bearing_deg(goal.pose.heading_deg, pose.heading_deg).abs();
        self.state.goal_elapsed_ticks = 0;
        self.state.goal_blocked_ticks = 0;
        self.state.goal_no_progress_ticks = 0;
        self.state.waypoint_idx = 0;
        self.state.active_goal = Some(goal);
        self.state.last_goal_outcome = Some(GoalOutcome::InProgress);
    }

    fn finish_goal(&mut self, outcome: GoalOutcome, record_failure: bool) {
        if let Some(goal) = self.state.active_goal.take()
            && record_failure
        {
            self.state.failed_goals.push((goal.pose.x_m, goal.pose.y_m));
        }
        self.state.waypoint_idx = 0;
        self.state.goal_elapsed_ticks = 0;
        self.state.goal_blocked_ticks = 0;
        self.state.goal_no_progress_ticks = 0;
        self.state.last_goal_outcome = Some(outcome);
    }

    /// True if the runtime has continuous scanning, manual input, or autonomous goals active.
    pub fn is_active(&self) -> bool {
        let (ml, mr) = self.state.manual_wheels;
        self.state.live_scanning
            || self.driving()
            || self.state.auto_explore
            || self.state.cruise
            || self.state.active_goal.is_some()
            || ml.abs() > 1e-4
            || mr.abs() > 1e-4
    }

    /// Advance the runtime by `dt_s` using fixed `0.02 s` deterministic ticks.
    /// Returns the number of fixed ticks executed.
    pub fn step(&mut self, dt_s: f64) -> u64 {
        self.step_observed(dt_s, |_, _| {})
    }

    /// Observe each fixed tick immediately after Reflex or Mouse C's swept
    /// clearance check, before actuator lag, motion or a new scan. Even on a slow display
    /// the observer sees exactly the inputs and output of every decision.
    pub fn step_observed(&mut self, dt_s: f64, mut observe: impl FnMut(&Self, (f64, f64))) -> u64 {
        if !dt_s.is_finite() || dt_s <= 0.0 || !self.is_active() {
            self.state.last_commanded_wheels = (0.0, 0.0);
            return 0;
        }
        self.state.step_accum_s += dt_s.min(1.0);
        let ticks = ((self.state.step_accum_s + 1e-12) / FIXED_STEP_S).floor() as u64;
        if ticks > 0 {
            self.state.step_accum_s =
                (self.state.step_accum_s - ticks as f64 * FIXED_STEP_S).max(0.0);
            for _ in 0..ticks {
                self.step_with_veto(ForwardClearance::Polar, |rt, request, _| {
                    observe(rt, request);
                    false
                });
            }
        }
        ticks
    }

    /// Advance the runtime by an exact number of fixed `0.02 s` ticks.
    pub fn step_ticks(&mut self, ticks: u64) {
        for _ in 0..ticks {
            self.step_with_veto(ForwardClearance::Polar, |_, _, _| false);
        }
    }

    /// Advance one fixed tick with an optional additional simulated brake.
    /// Select the LiDAR geometry before Reflex. The callback then sees
    /// the post-Reflex snapshot, request and passage evidence. Returning
    /// true zeros the motor targets before lag. It cannot undo a veto.
    /// During DriveTo, C checks the full swept hull instead of the polar
    /// gate. The callback receives its checked wheels and no passage.
    pub fn step_with_veto(
        &mut self,
        clearance: ForwardClearance,
        veto: impl FnOnce(&Self, (f64, f64), Option<Passage>) -> bool,
    ) {
        self.deliver_due_scans();
        let pose = self.navigation_pose();
        if let Some(mut mission) = self.state.mission.take() {
            let arrivals = mission.frame.arrivals();
            let wheels = mission.step(
                self.state.tick_count,
                self.grid(),
                self.localization().expect("D03 mission"),
                self.steering_input(0.36),
            );
            self.state.completed_goals += mission.frame.arrivals() - arrivals;
            self.state.mission = Some(mission);
            self.update_mission_outcome();
            self.apply_checked_drive(wheels, veto);
            return;
        }
        if self.driving() {
            let mut drive = self.state.drive.take().unwrap();
            let wheels = drive.step(
                self.grid(),
                self.localization().expect("D03 drive"),
                self.steering_input(0.36),
            );
            self.state.last_goal_outcome = Some(match drive.frame.status {
                Status::Arrived => {
                    self.state.completed_goals += 1;
                    GoalOutcome::Arrived
                }
                Status::TimedOut => GoalOutcome::TimedOut,
                Status::Stalled => GoalOutcome::Stalled,
                Status::Unreachable | Status::GoalBlocked | Status::SensorStop => {
                    GoalOutcome::Blocked
                }
                _ => GoalOutcome::InProgress,
            });
            self.state.drive = Some(drive);
            self.apply_checked_drive(wheels, veto);
            return;
        }
        let (manual_l, manual_r) = self.state.manual_wheels;
        let manual_moving = manual_l.abs() > 1e-4 || manual_r.abs() > 1e-4;

        if !manual_moving && self.state.auto_explore && self.state.active_goal.is_none() {
            let views = self.candidates();
            let next = views.into_iter().find(|cand| {
                !self
                    .state
                    .failed_goals
                    .iter()
                    .any(|&(fx, fy)| (cand.pose.x_m - fx).hypot(cand.pose.y_m - fy) < 0.35)
            });
            if let Some(first) = next {
                self.start_goal(first);
            } else {
                self.state.auto_explore = false;
            }
        }

        let mut auto_cmd = None;
        if !manual_moving && self.state.cruise {
            let polar = self.polar_observation(None);
            let out = self.state.roam.step(
                pose,
                &polar,
                &self.state.grid,
                self.state.sim_time_s,
                FIXED_STEP_S,
            );
            self.state.cruise_target_xy = out.target_xy;
            if out.done {
                self.state.cruise = false;
                self.state.cruise_target_xy = None;
            } else {
                auto_cmd = Some((out.left_mps, out.right_mps));
            }
        } else if !manual_moving && let Some(goal) = self.state.active_goal.clone() {
            while self.state.waypoint_idx + 1 < goal.path.len() {
                let wp = goal.path[self.state.waypoint_idx];
                if (wp.0 - pose.x_m).hypot(wp.1 - pose.y_m) <= 0.075 {
                    self.state.waypoint_idx += 1;
                } else {
                    break;
                }
            }
            let next_wp = goal
                .path
                .get(self.state.waypoint_idx)
                .copied()
                .unwrap_or((goal.pose.x_m, goal.pose.y_m));
            let polar = self.polar_observation(Some(next_wp));
            // Request unsupervised wheel speeds so `ExperimentRuntime` is the single Reflex choke
            // point and never loses the obstacle veto behind a double supervision pass.
            let nav_cmd = match self.state.controller {
                NavControllerKind::Scripted => drive_toward_view_raw(
                    pose,
                    &polar,
                    next_wp,
                    (goal.pose.x_m, goal.pose.y_m),
                    goal.pose.heading_deg,
                ),
                NavControllerKind::Learned => self.nav_net.drive_toward_view_raw(
                    pose,
                    &polar,
                    (goal.pose.x_m, goal.pose.y_m),
                    goal.pose.heading_deg,
                ),
            };
            match nav_cmd {
                Some(cmd) => auto_cmd = Some(cmd),
                None => {
                    // Arrived at goal viewpoint: settle-scan. Keep prior failed goals blacklisted
                    // until the environment clears an obstacle or exploration is restarted.
                    self.state.sim_time_s += SCAN_DT_S;
                    self.capture_scan();
                    self.state.completed_goals += 1;
                    self.finish_goal(GoalOutcome::Arrived, false);
                }
            }
        }

        let (desired_l, desired_r) = if manual_moving {
            (manual_l, manual_r)
        } else {
            auto_cmd.unwrap_or((0.0, 0.0))
        };

        let scan_age_s = self.scan_age_s();
        let reflex_polar = self.polar_observation(None);
        let passage = match clearance {
            ForwardClearance::Polar => None,
            ForwardClearance::D03 => Passage::measure(
                (desired_l, desired_r),
                self.estimated_mount(),
                self.last_samples(),
                scan_age_s,
                self.state.travel_since_scan_m,
            ),
        };
        let supervised = supervise_with_passage(
            desired_l,
            desired_r,
            (!self.state.last_samples.is_empty()).then_some(&reflex_polar),
            scan_age_s,
            self.state.travel_since_scan_m,
            passage,
        );
        self.state.reflex_stop = supervised.veto.map(|reason| ReflexStop {
            reason,
            bin: supervised.blocking_bin,
            scanner: self
                .state
                .estimated_mount
                .scanner_pose(self.state.last_scan_pose),
            scan_age_s,
            requested_wheels: (desired_l, desired_r),
        });
        self.state.last_commanded_wheels = (supervised.left_mps, supervised.right_mps);
        let desired_moving = desired_l.abs() > 1e-4 || desired_r.abs() > 1e-4;
        if desired_moving && supervised.veto.is_some() {
            self.state.reflex_veto_ticks += 1;
        }

        if veto(self, (desired_l, desired_r), passage) {
            self.state.last_commanded_wheels = (0.0, 0.0);
        }

        self.advance_motors();
    }

    fn apply_checked_drive(
        &mut self,
        wheels: (f64, f64),
        veto: impl FnOnce(&Self, (f64, f64), Option<Passage>) -> bool,
    ) {
        self.state.reflex_stop = None;
        self.state.last_commanded_wheels = wheels;
        if veto(self, wheels, None) {
            self.state.last_commanded_wheels = (0., 0.);
        }
        self.advance_motors();
    }

    /// One isolated navigation trial tick. Only the trial controller sees
    /// sensor data. The same motor lag, slip, contact and sensor clocks as
    /// step_with_veto run after the decision has been recorded.
    pub fn step_steered(
        &mut self,
        steering: &mut crate::steering::Steering,
        limit: f64,
        observe: impl FnOnce(&Self, std::sync::Arc<crate::steering::Plan>),
    ) {
        self.deliver_due_scans();
        let plan = steering.update(self.steering_input(limit));
        self.state.reflex_stop = None;
        self.state.last_commanded_wheels = plan.wheels;
        observe(self, plan);
        self.advance_motors();
    }

    fn steering_input(&self, limit: f64) -> crate::steering::Input<'_> {
        let depth = self.depth_window().last();
        let now = (self.state.sim_time_s * 1000.).round() as u64;
        let scan_time = now.checked_sub((self.scan_age_s() * 1000.).round() as u64);
        let scan_up = self
            .depth_window()
            .iter()
            .find(|d| Some(d.ms) == scan_time)
            .map(|d| d.attitude.up_body);
        let (encoders, yaw_dps) = self.measured_motion();
        crate::steering::Input {
            limit,
            mount: self.estimated_mount(),
            samples: self.last_samples(),
            age_s: self.scan_age_s(),
            front: depth.map(|f| &f.front),
            rear: depth.and_then(|f| f.rear.as_ref()),
            up: depth.map_or([0.; 3], |f| f.attitude.up_body),
            scan_up,
            depth_age_ms: depth.map_or(u64::MAX, |f| now.saturating_sub(f.ms)),
            encoders,
            yaw_dps,
        }
    }

    fn advance_motors(&mut self) {
        // Apply simulated actuator asymmetry, first-order motor lag, and wheel slip.
        let pert = self.state.perturbation;
        let target_l = self.state.last_commanded_wheels.0 * pert.left_wheel_scale;
        let target_r = self.state.last_commanded_wheels.1 * pert.right_wheel_scale;
        let (mut actual_l, mut actual_r) = if pert.motor_lag_s > 1e-6 {
            let alpha = (FIXED_STEP_S / (pert.motor_lag_s + FIXED_STEP_S)).clamp(0.0, 1.0);
            let nl = self.state.actual_wheels.0 + alpha * (target_l - self.state.actual_wheels.0);
            let nr = self.state.actual_wheels.1 + alpha * (target_r - self.state.actual_wheels.1);
            (
                if target_l == 0.0 && nl.abs() < 1e-4 {
                    0.0
                } else {
                    nl
                },
                if target_r == 0.0 && nr.abs() < 1e-4 {
                    0.0
                } else {
                    nr
                },
            )
        } else {
            (target_l, target_r)
        };
        self.state.actual_wheels = (actual_l, actual_r);

        if pert.wheel_slip_std_mps > 0.0 && (actual_l.abs() > 1e-4 || actual_r.abs() > 1e-4) {
            actual_l += self.state.rng.next_normal() * pert.wheel_slip_std_mps;
            actual_r += self.state.rng.next_normal() * pert.wheel_slip_std_mps;
        }

        self.state.yaw_dps = 0.;
        let moving = actual_l.abs() > 1e-4 || actual_r.abs() > 1e-4;
        if moving {
            let prev = self.state.pose;
            let (next_pose, contact) = self.state.room.step_drive_with_mount(
                prev,
                actual_l,
                actual_r,
                FIXED_STEP_S,
                Some(&self.state.physical_mount),
            );
            let step_dist = (next_pose.x_m - prev.x_m).hypot(next_pose.y_m - prev.y_m);
            self.state.actual_travel_m += step_dist;
            if self.state.localizer.is_none() {
                self.state.travel_since_scan_m += step_dist;
            }
            let turn_deg = bearing_deg(next_pose.heading_deg, prev.heading_deg);
            self.state.actual_turn_deg += turn_deg.abs();
            self.state.yaw_dps = turn_deg / FIXED_STEP_S;
            if contact {
                self.state.wall_contacts += 1;
            }
            self.state.pose = next_pose;
        }

        if let Some(l) = &mut self.state.localizer {
            let prev = l.travel_m;
            l.predict(self.state.actual_wheels, self.state.yaw_dps);
            self.state.travel_since_scan_m += l.travel_m - prev;
        }
        // Monitor progress in the controller's own coordinate frame.
        let pose = self.navigation_pose();
        if let Some(goal) = self.state.active_goal.clone() {
            self.state.goal_elapsed_ticks += 1;

            let dist = (goal.pose.x_m - pose.x_m).hypot(goal.pose.y_m - pose.y_m);
            let yaw_err = bearing_deg(goal.pose.heading_deg, pose.heading_deg).abs();

            let made_progress = if dist > 0.055 {
                if dist + 0.02 < self.state.goal_best_dist_m {
                    self.state.goal_best_dist_m = dist;
                    true
                } else {
                    false
                }
            } else if yaw_err + 2.0 < self.state.goal_best_yaw_err_deg {
                self.state.goal_best_yaw_err_deg = yaw_err;
                true
            } else {
                false
            };

            if made_progress {
                self.state.goal_no_progress_ticks = 0;
            } else {
                self.state.goal_no_progress_ticks += 1;
            }

            let obstacle_veto = matches!(
                self.state.reflex_stop.map(|stop| stop.reason),
                Some(
                    ReflexVeto::ForwardObstacle
                        | ReflexVeto::ReverseObstacle
                        | ReflexVeto::InsufficientForwardCoverage
                        | ReflexVeto::InsufficientReverseCoverage
                )
            );
            if obstacle_veto && self.scan_age_s() <= MAX_SCAN_AGE_S {
                self.state.goal_blocked_ticks += 1;
            } else {
                self.state.goal_blocked_ticks = 0;
            }

            if self.state.goal_blocked_ticks >= BLOCKED_GOAL_TICKS {
                self.finish_goal(GoalOutcome::Blocked, true);
            } else if self.state.goal_no_progress_ticks >= NO_PROGRESS_STALL_TICKS {
                self.finish_goal(GoalOutcome::Stalled, true);
            } else if self.state.goal_elapsed_ticks >= MAX_GOAL_TICKS {
                self.finish_goal(GoalOutcome::TimedOut, true);
            }
        }

        self.state.tick_count += 1;
        self.state.sim_time_s += FIXED_STEP_S;
        self.deliver_due_scans();

        if self.state.live_scanning || moving || self.state.auto_explore {
            self.state.scan_tick_accum += 1;
            if self.state.scan_tick_accum >= SCAN_TICKS {
                self.state.scan_tick_accum -= SCAN_TICKS;
                self.capture_scan();
            }
        }
    }

    fn capture_scan(&mut self) {
        self.capture_scan_inner(false);
    }

    fn capture_scan_inner(&mut self, immediate: bool) {
        let (encoders, yaw_dps) = self.measured_motion();
        if let Some(depth) = &mut self.state.depth {
            let ms = (self.state.sim_time_s * 1000.).round() as u64;
            if depth.last().is_some_and(|d| d.ms == ms) {
                depth.pop();
            }
            if depth.len() == 3 {
                depth.remove(0);
            }
            let mut capture = crate::depth::Capture::new(
                &self.state.room,
                self.state.pose,
                &self.state.physical_mount,
                ms,
            );
            capture.wheel_mps = encoders;
            capture.yaw_dps = yaw_dps;
            depth.push(capture);
        }
        self.state.scan_seq += 1;
        let seq = self.state.scan_seq;

        // Check for a DropScan override or stochastic scan drop (never drop initial startup scan).
        let dropped = self
            .state
            .overrides
            .iter()
            .any(|ov| matches!(ov, SensorOverride::DropScan { scan_seq } if *scan_seq == seq))
            || (!immediate
                && self.state.perturbation.scan_drop_prob > 0.0
                && self.state.rng.next_f64() < self.state.perturbation.scan_drop_prob);
        if dropped {
            return;
        }

        let mut samples = self
            .state
            .room
            .simulate_scan(self.state.pose, &self.state.physical_mount);

        let pert = self.state.perturbation;
        if pert.ray_dropout_prob > 0.0 || pert.range_noise_std_m > 0.0 {
            let max_mm = (self.state.physical_mount.max_range_m * 1000.0).round();
            for s in &mut samples {
                if s.range_mm == 0 || self.state.physical_mount.is_masked(s.angle_deg) {
                    continue;
                }
                if pert.ray_dropout_prob > 0.0 && self.state.rng.next_f64() < pert.ray_dropout_prob
                {
                    s.range_mm = 0;
                    s.confidence = 0;
                    continue;
                }
                if pert.range_noise_std_m > 0.0 {
                    let noisy = f64::from(s.range_mm)
                        + self.state.rng.next_normal() * (pert.range_noise_std_m * 1000.0);
                    s.range_mm = noisy.clamp(20.0, max_mm).round() as u16;
                }
            }
        }

        for ov in &self.state.overrides {
            match *ov {
                SensorOverride::DropScan { .. } => {}
                SensorOverride::ForceZeroRanges { scan_seq } if scan_seq == seq => {
                    for s in &mut samples {
                        s.range_mm = 0;
                        s.confidence = 0;
                    }
                }
                SensorOverride::BlindRawSector {
                    scan_seq,
                    start_raw_deg,
                    end_raw_deg,
                } if scan_seq == seq => {
                    for s in &mut samples {
                        let a = s.angle_deg.rem_euclid(360.0);
                        let inside = if start_raw_deg <= end_raw_deg {
                            a >= start_raw_deg && a < end_raw_deg
                        } else {
                            a >= start_raw_deg || a < end_raw_deg
                        };
                        if inside {
                            s.range_mm = 0;
                            s.confidence = 0;
                        }
                    }
                }
                _ => {}
            }
        }

        let delay_ticks = if immediate { 0 } else { pert.scan_delay_ticks };
        let scan = DelayedScan {
            deliver_tick: self.state.tick_count + delay_ticks,
            seq,
            captured_at_s: self.state.sim_time_s,
            origin: match &self.state.localizer {
                Some(l) => ScanOrigin::Measured(l.exposure()),
                None => ScanOrigin::Reference(self.state.pose),
            },
            captured_travel_m: self.odometer_m(),
            samples,
        };
        if delay_ticks == 0 {
            self.apply_delivered_scan(scan);
        } else {
            self.state.pending_scans.push_back(scan);
        }
    }

    fn deliver_due_scans(&mut self) {
        while self
            .state
            .pending_scans
            .front()
            .is_some_and(|s| s.deliver_tick <= self.state.tick_count)
        {
            if let Some(scan) = self.state.pending_scans.pop_front() {
                self.apply_delivered_scan(scan);
            }
        }
    }

    fn apply_delivered_scan(&mut self, scan: DelayedScan) {
        let mut map_scan = true;
        let pose = match scan.origin {
            ScanOrigin::Reference(p) => p,
            ScanOrigin::Measured(exposure) => {
                let l = self
                    .state
                    .localizer
                    .as_mut()
                    .expect("localizer owns pending scans");
                let reacquire = l.reading.settings.mode == crate::localization::Mode::Fused
                    && self
                        .state
                        .mission
                        .as_ref()
                        .is_some_and(|m| m.relocalizing(self.state.tick_count))
                    && l.encoders.0.abs().max(l.encoders.1.abs()) < 0.001;
                let p = l.register(
                    exposure,
                    scan.captured_at_s,
                    &self.state.estimated_mount,
                    &scan.samples,
                    reacquire,
                );
                // A rejected match must not rewrite the reference map or
                // feed new obstacles into the route at an untrusted pose.
                map_scan = l.reading.can_map();
                let trail = &mut self.state.estimate_trail;
                if trail
                    .back()
                    .is_none_or(|q| (p.x_m - q.x_m).hypot(p.y_m - q.y_m) >= 0.005)
                {
                    if trail.len() == MAX_SERIES_LEN {
                        trail.pop_front();
                    }
                    trail.push_back(p);
                }
                p
            }
        };
        let last_scan = self.state.grid.integrate_scan(
            pose,
            &self.state.estimated_mount,
            if map_scan { &scan.samples } else { &[] },
        );
        self.state.frontiers = self.state.grid.frontiers();
        self.state.last_samples = scan.samples;
        self.state.last_scan_time_s = Some(scan.captured_at_s);
        self.state.last_scan_pose = pose;
        self.state.travel_since_scan_m = (self.odometer_m() - scan.captured_travel_m).max(0.0);

        if self.state.trail.last().is_none_or(|p| {
            (p.x_m - self.state.pose.x_m).hypot(p.y_m - self.state.pose.y_m) > 0.02
                || bearing_deg(self.state.pose.heading_deg, p.heading_deg).abs() > 15.0
        }) {
            self.state.trail.push(self.state.pose);
        }
        if self.state.series.len() >= MAX_SERIES_LEN {
            self.state.series.remove(0);
        }
        self.state.series.push(StepMetrics {
            scan_seq: scan.seq,
            time_s: self.state.sim_time_s,
            counts: self.state.grid.counts(),
            frontiers: self.state.frontiers.len(),
            cleared_obstacles: self.state.grid.cleared_obstacle_count(),
            last_scan,
        });
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RoomScore {
    /// Total unambiguous ground-truth interior floor cells.
    pub true_free_total: usize,
    /// Ground-truth interior floor cells correctly mapped as `CellState::Free`.
    pub true_free_correct: usize,
    /// Fraction (`0.0..=1.0`) of true interior floor cells correctly mapped `Free`.
    pub free_coverage_ratio: f64,
    /// Area (`m²`) of true interior floor cells correctly mapped `Free`.
    pub true_free_m2: f64,
    /// Total `cell_m`-spaced ground-truth wall and obstacle perimeter patches.
    pub true_wall_total: usize,
    /// Ground-truth wall/obstacle perimeter patches matched by an `Occupied` cell within `<= 0.76 * cell_m`.
    pub true_wall_correct: usize,
    /// Fraction (`0.0..=1.0`) of true wall/obstacle perimeter patches mapped `Occupied`.
    pub wall_recall_ratio: f64,
    /// Cells strictly outside the room or inside impassable features mistakenly marked `Free`.
    pub false_free_obstacles: usize,
    /// Unambiguous interior floor cells mistakenly marked `Occupied`.
    pub false_occupied_floor: usize,
}

/// Independently score an `OccupancyGrid` belief map against `DynamicRoom` ground truth.
pub fn score_against_room(room: &DynamicRoom, grid: &OccupancyGrid) -> RoomScore {
    let boundaries = room.scoring_segments();
    let segs: Vec<Segment> = boundaries
        .iter()
        .copied()
        .map(|[x1, y1, x2, y2]| Segment::new(Vector::new(x1, y1), Vector::new(x2, y2)))
        .collect();
    let cell_m = grid.cell_m();
    let wall_band_m = (0.55 * cell_m) as f32;

    let mut score = RoomScore::default();
    let mut occupied_centers = Vec::new();

    for r in 0..grid.rows() {
        for c in 0..grid.cols() {
            let state = grid.state(c, r);
            let (cx, cy) = grid.cell_center(c, r);
            let px = cx as f32;
            let py = cy as f32;

            if state == CellState::Occupied {
                occupied_centers.push((cx, cy));
            }

            if room.point_is_solid(px, py) {
                let half_c = 0.49 * cell_m;
                let strictly_solid = [
                    (cx - half_c, cy - half_c),
                    (cx + half_c, cy - half_c),
                    (cx - half_c, cy + half_c),
                    (cx + half_c, cy + half_c),
                ]
                .into_iter()
                .all(|(x, y)| room.point_is_solid(x as f32, y as f32));
                if strictly_solid && state == CellState::Free {
                    score.false_free_obstacles += 1;
                }
                continue;
            }

            let pt = Vector::new(px, py);
            let min_wall_dist = segs
                .iter()
                .map(|s| (pt - s.project_local_point(pt, true).point).length())
                .fold(f32::INFINITY, f32::min);
            if min_wall_dist <= wall_band_m {
                continue;
            }

            score.true_free_total += 1;
            match state {
                CellState::Free => score.true_free_correct += 1,
                CellState::Occupied => score.false_occupied_floor += 1,
                CellState::Unknown => {}
            }
        }
    }

    let match_tol_m = 0.76 * cell_m;
    let probe_eps = (0.45 * cell_m) as f32;
    for [x1, y1, x2, y2] in boundaries {
        let dx = f64::from(x2 - x1);
        let dy = f64::from(y2 - y1);
        let len = dx.hypot(dy);
        if len < 1e-6 {
            continue;
        }
        let nx = (-dy / len) as f32;
        let ny = (dx / len) as f32;
        let patches = ((len / cell_m).round() as usize).max(1);
        for i in 0..patches {
            let t = (i as f64 + 0.5) / patches as f64;
            let wx = f64::from(x1) + dx * t;
            let wy = f64::from(y1) + dy * t;
            // Only count wall patches facing open navigable interior floor (skip sealed faces
            // buried behind structural cutouts such as L-corridor's solid NW corner).
            let side_a_open =
                !room.point_is_solid(wx as f32 + nx * probe_eps, wy as f32 + ny * probe_eps);
            let side_b_open =
                !room.point_is_solid(wx as f32 - nx * probe_eps, wy as f32 - ny * probe_eps);
            if !side_a_open && !side_b_open {
                continue;
            }
            score.true_wall_total += 1;
            if occupied_centers
                .iter()
                .any(|&(ox, oy)| (ox - wx).hypot(oy - wy) <= match_tol_m)
            {
                score.true_wall_correct += 1;
            }
        }
    }

    score.true_free_m2 = score.true_free_correct as f64 * cell_m * cell_m;
    score.free_coverage_ratio = if score.true_free_total > 0 {
        score.true_free_correct as f64 / score.true_free_total as f64
    } else {
        0.0
    };
    score.wall_recall_ratio = if score.true_wall_total > 0 {
        score.true_wall_correct as f64 / score.true_wall_total as f64
    } else {
        0.0
    };
    score
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tracking_loss_wins_over_a_simultaneous_return_budget_check() {
        use crate::{exploration::Strategy, mission::Issue, rig::SensorRig};
        let mut rt = ExperimentRuntime::new(RuntimeConfig {
            physical_mount: SensorRig::Centered.lidar(),
            estimated_mount: SensorRig::Centered.lidar(),
            simulate_depth: true,
            ..RuntimeConfig::for_layout(RoomLayout::TwoBoxes)
        });
        rt.mission_action(MissionAction::New).unwrap();
        rt.mission_action(MissionAction::Explore {
            seconds: 60,
            strategy: Strategy::Lookahead,
        })
        .unwrap();
        let reading = &mut rt.state.localizer.as_mut().unwrap().reading;
        reading.rejected_scans = 3;
        reading.fused.pose.x_m = 10.;
        rt.step_ticks(1);
        let m = rt.mission().unwrap();
        assert_eq!(m.issue, Some(Issue::Lost));
        let e = m.exploration.as_ref().unwrap();
        assert_eq!(e.elapsed_s, FIXED_STEP_S);
        assert!(e.home_s.is_none() && e.ending.is_none());
        assert!(m.visits.is_empty());
        assert_eq!(rt.snapshot().last_commanded_wheels, (0., 0.));
    }

    #[test]
    fn one_missing_route_home_stops_for_new_evidence_and_keeps_the_viewpoint() {
        use crate::{exploration::Strategy, rig::SensorRig};
        let mut rt = ExperimentRuntime::new(RuntimeConfig {
            physical_mount: SensorRig::Centered.lidar(),
            estimated_mount: SensorRig::Centered.lidar(),
            simulate_depth: true,
            ..RuntimeConfig::for_layout(RoomLayout::TwoBoxes)
        });
        rt.mission_action(MissionAction::New).unwrap();
        rt.mission_action(MissionAction::Explore {
            seconds: 60,
            strategy: Strategy::Lookahead,
        })
        .unwrap();
        let target = rt.mission().unwrap().target().unwrap();
        let map = std::mem::replace(
            &mut rt.state.grid,
            OccupancyGrid::centered(2., DEFAULT_CELL_M),
        );
        rt.step_ticks(1);
        assert_eq!(rt.mission().unwrap().phase, Phase::Recovering);
        assert_eq!(rt.snapshot().last_commanded_wheels, (0., 0.));
        rt.state.grid = map;
        rt.step_ticks(50);
        let m = rt.mission().unwrap();
        assert_eq!(m.phase, Phase::Running);
        assert_eq!(m.recoveries, 1);
        assert!(m.visits.is_empty());
        assert_eq!(m.target(), Some(target));
        assert!(m.exploration.as_ref().unwrap().home_s.is_some());
    }

    #[test]
    fn rejected_fused_pose_keeps_depth_local_and_leaves_the_world_map_untouched() {
        use crate::{
            depth::{Fixture, Lane},
            rig::SensorRig,
        };
        for mission in [false, true] {
            let mut rt = ExperimentRuntime::new(RuntimeConfig {
                room: DynamicRoom::test_lane(Lane {
                    front: Fixture::LowBox,
                    rear: Fixture::Clear,
                    opening_mm: 650,
                }),
                physical_mount: SensorRig::Centered.lidar(),
                estimated_mount: SensorRig::Centered.lidar(),
                simulate_depth: true,
                ..RuntimeConfig::for_layout(RoomLayout::TestLane)
            });
            let target = [0., 1.25];
            if mission {
                rt.mission_action(MissionAction::New).unwrap();
                rt.mission_action(MissionAction::Add(target)).unwrap();
                rt.mission_action(MissionAction::Start).unwrap();
            } else {
                rt.execute(RuntimeCommand::DriveTo(target));
            }
            let before = rt.grid().clone();
            // A full ring passes coverage checks but cannot align to the
            // room. Empty sweeps would never reach the depth-guidance path.
            let mut samples = rt.last_samples().to_vec();
            for sample in &mut samples {
                sample.range_mm = 550;
            }
            rt.apply_delivered_scan(DelayedScan {
                deliver_tick: 0,
                seq: 2,
                captured_at_s: 0.,
                origin: ScanOrigin::Measured(rt.state.localizer.as_ref().unwrap().exposure()),
                captured_travel_m: 0.,
                samples,
            });
            assert_eq!(rt.localization().unwrap().rejected_scans, 1);
            for r in 0..before.rows() {
                for c in 0..before.cols() {
                    assert_eq!(before.log_odds(c, r), rt.grid().log_odds(c, r));
                }
            }
            rt.step_ticks(1);
            let f = rt.drive_frame().unwrap();
            assert!(!f.steering.depth_points.is_empty());
            assert!(f.remembered.is_empty());
            rt.step_ticks(5);
            assert_eq!(rt.localization().unwrap().rejected_scans, 0);
            assert!(!rt.drive_frame().unwrap().remembered.is_empty());
        }
    }

    #[test]
    fn lane_scores_blocked_areas_independently_of_what_the_laser_can_see() {
        use crate::{
            depth::{Fixture, Lane},
            rig::SensorRig,
        };
        let score = |front| {
            let mut rt = ExperimentRuntime::new(RuntimeConfig {
                room: DynamicRoom::test_lane(Lane {
                    front,
                    rear: Fixture::Clear,
                    ..Default::default()
                }),
                physical_mount: SensorRig::Centered.lidar(),
                estimated_mount: SensorRig::Centered.lidar(),
                ..RuntimeConfig::for_layout(RoomLayout::TestLane)
            });
            rt.step_ticks(10);
            rt.score()
        };
        let clear = score(Fixture::Clear);
        for f in [Fixture::Rug, Fixture::Ramp, Fixture::Threshold] {
            assert_eq!(score(f), clear);
        }
        let leg = score(Fixture::TableLeg);
        assert_eq!(leg.false_occupied_floor, 0);
        assert!(leg.true_wall_total > clear.true_wall_total);
        for f in [Fixture::LowBox, Fixture::Overhang, Fixture::StepDown] {
            let s = score(f);
            assert!(s.true_free_total < clear.true_free_total);
            assert!(s.false_free_obstacles > 0, "{f:?} {s:?}");
        }
    }

    #[test]
    fn checkpoint_and_restore_reproduce_bit_identical_closed_loop_state() {
        let mut rt = ExperimentRuntime::new(RuntimeConfig::default());
        rt.execute(RuntimeCommand::SetAutoExplore(true));
        rt.step_ticks(120); // 2.40 s of closed-loop driving

        let ckpt = rt.checkpoint();

        // Branch A: advance 150 ticks normally.
        rt.step_ticks(150);
        let snap_a = rt.snapshot();
        let score_a = rt.score();
        let log_odds_a: Vec<f32> = (0..rt.grid().rows())
            .flat_map(|r| (0..rt.grid().cols()).map(move |c| (c, r)))
            .map(|(c, r)| rt.grid().log_odds(c, r))
            .collect();

        // Mutate world truth and drive differently, then restore checkpoint and replay Branch A.
        rt.execute(RuntimeCommand::SetMovableBoxPresent(false));
        rt.step_ticks(80);
        assert_ne!(rt.snapshot().pose, snap_a.pose);

        rt.restore(ckpt);
        // Step via variable-size `step(dt_s)` chunks summing to `150 * 0.02 = 3.00 s`
        // to prove fixed-quantum determinism across arbitrary GUI frame rates.
        for _ in 0..30 {
            rt.step(0.10);
        }
        let snap_b = rt.snapshot();
        let score_b = rt.score();
        let log_odds_b: Vec<f32> = (0..rt.grid().rows())
            .flat_map(|r| (0..rt.grid().cols()).map(move |c| (c, r)))
            .map(|(c, r)| rt.grid().log_odds(c, r))
            .collect();

        assert_eq!(snap_a.tick_count, snap_b.tick_count);
        assert_eq!(snap_a.pose, snap_b.pose);
        assert_eq!(snap_a.actual_travel_m, snap_b.actual_travel_m);
        assert_eq!(snap_a.actual_turn_deg, snap_b.actual_turn_deg);
        assert_eq!(snap_a.wall_contacts, 0);
        assert_eq!(score_a, score_b);
        assert_eq!(log_odds_a, log_odds_b);
    }

    #[test]
    fn dropped_or_zeroed_scan_overrides_trigger_reflex_veto_and_halt_translation() {
        let mut rt = ExperimentRuntime::new(RuntimeConfig::default());
        // Scan #1 was captured on startup; zero out scan #2 and drop scans #3..=#8.
        rt.execute(RuntimeCommand::AddSensorOverride(
            SensorOverride::ForceZeroRanges { scan_seq: 2 },
        ));
        for seq in 3..=8 {
            rt.execute(RuntimeCommand::AddSensorOverride(
                SensorOverride::DropScan { scan_seq: seq },
            ));
        }

        rt.execute(RuntimeCommand::SetManualWheels {
            left_mps: 0.35,
            right_mps: 0.35,
        });
        // Step to scan #2 (5 ticks = 0.10 s) + 1 tick so controller runs on zero-range scan #2.
        rt.step_ticks(6);
        assert_eq!(
            rt.snapshot().last_veto,
            Some(ReflexVeto::InsufficientForwardCoverage),
            "zero-range scan must veto forward translation"
        );
        assert_eq!(rt.snapshot().last_commanded_wheels, (0.0, 0.0));

        // Step another 20 ticks (0.40 s) through dropped scans so scan #2 ages past MAX_SCAN_AGE_S (0.35 s).
        let y_after_zero = rt.pose().y_m;
        rt.step_ticks(20);
        assert_eq!(
            rt.snapshot().last_veto,
            Some(ReflexVeto::MissingOrStaleScan),
            "dropped scans exceeding MAX_SCAN_AGE_S must trigger stale-scan halt"
        );
        assert!((rt.pose().y_m - y_after_zero).abs() < 1e-9);
    }

    #[test]
    fn ground_truth_room_scorer_reports_zero_false_free_on_clean_drive_and_catches_wall_breach() {
        let mut rt = ExperimentRuntime::new(RuntimeConfig::default());
        let initial_score = rt.score();
        assert_eq!(initial_score.false_free_obstacles, 0);
        assert!(initial_score.free_coverage_ratio > 0.45);

        rt.execute(RuntimeCommand::SetAutoExplore(true));
        rt.step_ticks(350); // 7.0 s closed-loop autonomous exploration
        let final_score = rt.score();
        assert_eq!(
            final_score.false_free_obstacles, 0,
            "clean closed-loop exploration must never mark walls or box interiors Free"
        );
        assert_eq!(rt.snapshot().wall_contacts, 0);
        assert!(final_score.free_coverage_ratio > initial_score.free_coverage_ratio + 0.20);
        assert!(final_score.wall_recall_ratio > initial_score.wall_recall_ratio + 0.15);

        // Construct a corrupted belief grid that punches a false opening outside the north wall.
        let mut bad_grid = rt.grid().clone();
        let fake_mount = Mount {
            forward_offset_m: 0.0,
            masked_raw_deg: Vec::new(),
            ..Mount::mouse()
        };
        let punch_ray = [Sample {
            angle_deg: 270.0,
            range_mm: 2400, // shoots from y=0.0 straight out to y=2.40 (beyond north wall y=1.60)
            confidence: 220,
        }];
        for _ in 0..4 {
            bad_grid.integrate_scan(Pose::default(), &fake_mount, &punch_ray);
        }
        let bad_score = score_against_room(rt.room(), &bad_grid);
        assert!(
            bad_score.false_free_obstacles > 0,
            "scorer must flag false Free cells outside true room walls"
        );
    }

    #[test]
    fn all_room_layouts_explore_collision_free_and_separate_policies() {
        for layout in RoomLayout::ALL {
            for policy in [ExplorePolicy::Geometry, ExplorePolicy::Nearest] {
                let mut rt = ExperimentRuntime::new(RuntimeConfig {
                    policy,
                    ..RuntimeConfig::for_layout(layout)
                });
                rt.execute(RuntimeCommand::SetAutoExplore(true));
                // Run up to 24 s (1200 ticks) or until exploration finishes.
                for _ in 0..1200 {
                    rt.step_ticks(1);
                    if !rt.snapshot().auto_explore && !rt.snapshot().has_active_goal {
                        break;
                    }
                }
                let snap = rt.snapshot();
                let score = rt.score();
                eprintln!(
                    "{:<11} {:<8} floor={:5.1}% ({:.2}m²) wall={:5.1}% travel={:.2}m turn={:.0}° goals={} contacts={} ff={}",
                    layout.slug(),
                    format!("{policy:?}"),
                    score.free_coverage_ratio * 100.0,
                    score.true_free_m2,
                    score.wall_recall_ratio * 100.0,
                    snap.actual_travel_m,
                    snap.actual_turn_deg,
                    snap.completed_goals,
                    snap.wall_contacts,
                    score.false_free_obstacles,
                );
                assert_eq!(
                    snap.wall_contacts,
                    0,
                    "expected 0 wall contacts on {} ({policy:?})",
                    layout.slug()
                );
                assert_eq!(
                    score.false_free_obstacles,
                    0,
                    "expected 0 false-free cells on {} ({policy:?})",
                    layout.slug()
                );
                assert!(
                    score.free_coverage_ratio >= 0.85,
                    "expected >= 85% true floor coverage on {} ({policy:?}), got {:.1}%",
                    layout.slug(),
                    score.free_coverage_ratio * 100.0
                );
            }
        }
    }

    #[test]
    fn reflex_stops_before_wall_when_three_scans_drop_from_211mm_at_038_mps() {
        // Place Mouse facing the north wall (y = 1.60) with scanner at y = 1.60 - 0.211 = 1.389 m
        // (chassis y = 1.389 - 0.058 = 1.331 m, 124 mm chassis-nose clearance).
        let mut cfg = RuntimeConfig::for_layout(RoomLayout::TwoBoxes);
        cfg.start_pose = Pose {
            x_m: -0.90,
            y_m: 1.331,
            heading_deg: 0.0,
        };
        let mut rt = ExperimentRuntime::new(cfg);
        let ahead_m = rt.polar_observation(None).bins[0]
            .range_m
            .expect("valid initial wall return");
        assert!(
            (ahead_m - 0.211).abs() < 0.005,
            "expected ~211 mm initial forward clearance, got {:.1} mm",
            ahead_m * 1000.0
        );

        // Drop the next 3 scans (scan_seq 2, 3, 4) while commanding 0.38 m/s forward.
        for seq in 2..=4 {
            rt.execute(RuntimeCommand::AddSensorOverride(
                SensorOverride::DropScan { scan_seq: seq },
            ));
        }
        rt.execute(RuntimeCommand::SetManualWheels {
            left_mps: 0.38,
            right_mps: 0.38,
        });
        let mut saw_forward_obstacle = false;
        for _ in 0..20 {
            rt.step_ticks(1);
            if rt.snapshot().last_veto == Some(ReflexVeto::ForwardObstacle) {
                saw_forward_obstacle = true;
            }
        }
        let snap = rt.snapshot();
        assert_eq!(
            snap.wall_contacts, 0,
            "motion-aware Reflex must stop before contacting the wall during 3 dropped scans"
        );
        assert!(
            saw_forward_obstacle,
            "expected ForwardObstacle veto before stale timeout, last_veto={:?}",
            snap.last_veto
        );
    }

    #[test]
    fn learned_controller_on_two_rooms_terminates_cleanly_without_oscillating_indefinitely() {
        let mut rt = ExperimentRuntime::new(RuntimeConfig {
            controller: NavControllerKind::Learned,
            policy: ExplorePolicy::Geometry,
            ..RuntimeConfig::for_layout(RoomLayout::TwoRooms)
        });
        rt.execute(RuntimeCommand::SetAutoExplore(true));
        // Simulate up to 60 s (3000 ticks); auto-explore must finish cleanly rather than spinning forever.
        let mut finished_at_s = None;
        for _ in 0..3000 {
            rt.step_ticks(1);
            let snap = rt.snapshot();
            if !snap.auto_explore && !snap.has_active_goal {
                finished_at_s = Some(snap.sim_time_s);
                break;
            }
        }
        let snap = rt.snapshot();
        let score = rt.score();
        assert!(
            finished_at_s.is_some(),
            "Learned controller on Two Rooms stayed active at 60 s (travel={:.2}m turn={:.0}° outcome={:?})",
            snap.actual_travel_m,
            snap.actual_turn_deg,
            snap.last_goal_outcome
        );
        assert_eq!(snap.wall_contacts, 0);
        assert_eq!(score.false_free_obstacles, 0);
        assert!(
            score.free_coverage_ratio >= 0.93,
            "expected >= 93% coverage on Two Rooms, got {:.1}%",
            score.free_coverage_ratio * 100.0
        );
        assert!(
            snap.actual_turn_deg < 1100.0,
            "excessive oscillation turning {:.0}° on Two Rooms",
            snap.actual_turn_deg
        );
    }

    #[test]
    fn checkpoint_restores_nav_net_weights_and_discards_abandoned_branch_commands() {
        let mut rt = ExperimentRuntime::new(RuntimeConfig {
            controller: NavControllerKind::Learned,
            ..RuntimeConfig::for_layout(RoomLayout::TwoBoxes)
        });
        rt.execute(RuntimeCommand::SetAutoExplore(true));
        rt.step_ticks(30);

        let ckpt = rt.checkpoint();
        let saved_cmd_len = rt.recorded_commands().len();
        let saved_weights = rt.nav_net().to_flat_params();

        // Advance along Branch A with the pretrained weights.
        rt.step_ticks(60);
        let branch_a_pose = rt.pose();
        let branch_a_wheels = rt.snapshot().last_commanded_wheels;

        // Restore checkpoint, mutate neural weights + issue abandoned-branch commands.
        rt.restore(ckpt.clone());
        let alt_net = NavNet::new_seeded(999);
        assert_ne!(alt_net.to_flat_params(), saved_weights);
        rt.set_nav_net(alt_net);
        rt.execute(RuntimeCommand::SetPolicy(ExplorePolicy::Nearest));
        rt.execute(RuntimeCommand::SetMovableBoxPresent(false));
        rt.execute(RuntimeCommand::TriggerSingleScan {
            advance_time_s: 0.1,
        });
        rt.step_ticks(40);
        assert_eq!(rt.recorded_commands().len(), saved_cmd_len + 3);
        assert_ne!(rt.pose(), branch_a_pose);

        // Restoring the checkpoint must restore pretrained weights AND drop abandoned commands.
        rt.restore(ckpt);
        assert_eq!(rt.recorded_commands().len(), saved_cmd_len);
        assert_eq!(rt.nav_net().to_flat_params(), saved_weights);

        rt.step_ticks(60);
        assert_eq!(rt.pose(), branch_a_pose);
        assert_eq!(rt.snapshot().last_commanded_wheels, branch_a_wheels);
    }

    #[test]
    fn perturbed_runtime_checkpoint_and_delayed_scan_age_are_deterministic() {
        let pert = PerturbationModel {
            seed: 42,
            range_noise_std_m: 0.015,
            ray_dropout_prob: 0.06,
            scan_drop_prob: 0.05,
            scan_delay_ticks: 4, // 80 ms scan pipeline latency
            left_wheel_scale: 0.94,
            right_wheel_scale: 1.05,
            wheel_slip_std_mps: 0.02,
            motor_lag_s: 0.06,
        };
        let mut rt = ExperimentRuntime::new(RuntimeConfig {
            controller: NavControllerKind::Learned,
            perturbation: pert,
            ..RuntimeConfig::for_layout(RoomLayout::TwoBoxes)
        });
        rt.execute(RuntimeCommand::SetAutoExplore(true));
        rt.step_ticks(30);

        // Delayed scans preserve real capture age (`>= 0.08 s` right after delivery).
        let snap_mid = rt.snapshot();
        assert!(
            snap_mid.scan_age_s >= 0.079,
            "expected >= 80 ms scan age under 4-tick delay, got {:.3} s",
            snap_mid.scan_age_s
        );

        let ckpt = rt.checkpoint();
        rt.step_ticks(80);
        let pose_a = rt.pose();
        let travel_a = rt.snapshot().actual_travel_m;

        rt.restore(ckpt);
        rt.step_ticks(80);
        assert_eq!(rt.pose(), pose_a);
        assert_eq!(rt.snapshot().actual_travel_m.to_bits(), travel_a.to_bits());
    }

    #[test]
    fn runtime_cruise_roams_deterministically_through_two_rooms_and_yields_to_manual_input() {
        let mut rt = ExperimentRuntime::new(RuntimeConfig::for_layout(RoomLayout::TwoRooms));
        rt.execute(RuntimeCommand::SetCruise(true));
        rt.step_ticks(150);

        // Checkpoint determinism preserves roam visit memory & target seamlessly.
        let ckpt = rt.checkpoint();
        rt.step_ticks(450);
        let snap_a = rt.snapshot();
        assert!(snap_a.cruise);
        assert_eq!(snap_a.wall_contacts, 0);
        assert!(
            snap_a.actual_travel_m >= 1.2,
            "expected smooth cruising travel >= 1.2 m, got {:.2} m",
            snap_a.actual_travel_m
        );
        assert!(snap_a.cruise_target_xy.is_some());

        rt.restore(ckpt);
        rt.step_ticks(450);
        assert_eq!(rt.pose(), snap_a.pose);
        assert_eq!(
            rt.snapshot().actual_travel_m.to_bits(),
            snap_a.actual_travel_m.to_bits()
        );

        // Non-zero manual input overrides and disengages Cruise cleanly.
        rt.execute(RuntimeCommand::SetManualWheels {
            left_mps: 0.10,
            right_mps: 0.10,
        });
        assert!(!rt.snapshot().cruise);
        assert!(rt.snapshot().cruise_target_xy.is_none());
    }
}
