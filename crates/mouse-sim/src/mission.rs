//! Ordered stops on the D03 belief map. Only the current leg is routed.
//! All motion, including the trip home and retries, goes through Drive.
use crate::{
    destination::{Drive, DriveFrame, Status},
    exploration::{self, Decision, Reason, Search, Strategy},
    localization::{Mode, Reading},
    navigation::{Navigator, Policy},
    occupancy::{CellState, OccupancyGrid, Pose},
    runtime::FIXED_STEP_S,
    steering::Input,
};
use std::sync::Arc;

type Point = [f64; 2];
pub const MAX_STOPS: usize = 32;
pub const MAX_UNCERTAINTY_M: f64 = 0.12;
const MAX_RETRIES: u8 = 2;
const SETTLE_TICKS: u64 = 25;
const RESCAN_TICKS: u64 = 40;
const RECOVERY_LIMIT: u64 = 150;

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Action {
    New,
    Add(Point),
    Undo,
    Return(bool),
    Start,
    Explore { seconds: u16, strategy: Strategy },
    Pause,
    Resume,
    Skip,
    Home,
    Cancel,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Phase {
    Draft,
    Running,
    Settling,
    Recovering,
    Paused,
    Held,
    Finished,
}

impl Phase {
    pub fn active(self) -> bool {
        matches!(self, Self::Running | Self::Settling | Self::Recovering)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Issue {
    Blocked,
    NoRoute,
    Stalled,
    Timeout,
    Sensors,
    Lost,
    Uncertain,
}

impl Issue {
    pub fn label(self) -> &'static str {
        match self {
            Self::Blocked => "Stop blocked",
            Self::NoRoute => "No clear route",
            Self::Stalled => "No progress",
            Self::Timeout => "Leg timed out",
            Self::Sensors => "Sensor coverage lost",
            Self::Lost => "LiDAR tracking lost",
            Self::Uncertain => "Pose uncertainty above 120 mm",
        }
    }
}

/// The controller records its own estimated arrival. Truth is available
/// separately to the scorer and renderer.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub struct Visit {
    pub skipped: bool,
    /// Route or progress problem that led to skipping this stop.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub issue: Option<Issue>,
    pub estimate: Pose,
    pub tick: u64,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct Exploration {
    pub strategy: Strategy,
    pub seconds: u16,
    pub elapsed_s: f64,
    pub home_s: Option<f64>,
    pub decision: Decision,
    pub ending: Option<Reason>,
    pub forecast_m2: f64,
    pub observed_m2: f64,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct MissionFrame {
    pub phase: Phase,
    pub stops: Vec<Point>,
    pub return_home: bool,
    pub home: Option<Point>,
    /// One entry for each resolved stop, followed by home if reached.
    pub visits: Vec<Visit>,
    pub issue: Option<Issue>,
    pub retries: u8,
    pub recoveries: u32,
    pub reroutes: u32,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub exploration: Option<Exploration>,
}

impl Default for MissionFrame {
    fn default() -> Self {
        Self {
            phase: Phase::Draft,
            stops: vec![],
            return_home: true,
            home: None,
            visits: vec![],
            issue: None,
            retries: 0,
            recoveries: 0,
            reroutes: 0,
            exploration: None,
        }
    }
}

impl MissionFrame {
    pub fn returning(&self) -> bool {
        self.return_home && self.home.is_some() && self.visits.len() == self.stops.len()
    }

    pub fn target(&self) -> Option<Point> {
        if self.phase == Phase::Draft {
            None
        } else if self.returning() {
            self.home
        } else {
            self.stops.get(self.visits.len()).copied()
        }
    }

    pub fn can_skip(&self) -> bool {
        self.phase == Phase::Held
            && !self.returning()
            && matches!(
                self.issue,
                Some(Issue::Blocked | Issue::NoRoute | Issue::Stalled | Issue::Timeout)
            )
    }

    pub fn skipped(&self) -> usize {
        self.visits.iter().filter(|v| v.skipped).count()
    }

    pub fn reached(&self) -> usize {
        self.visits.len().min(self.stops.len()) - self.skipped()
    }

    /// Confirmed destinations including home, excluding skipped stops.
    pub fn arrivals(&self) -> usize {
        self.visits.len() - self.skipped()
    }
}

#[derive(Clone, Debug, Default)]
pub(crate) struct Mission {
    pub frame: Arc<MissionFrame>,
    drive: Option<Drive>,
    memory: Vec<Point>,
    since: u64,
    recovery_epoch: u32,
    confirming: bool,
    attempt_ticks: u32,
    explore_ticks: u64,
    recheck_home: bool,
}

impl Mission {
    pub fn drive_frame(&self) -> Option<&Arc<DriveFrame>> {
        self.drive.as_ref().map(|d| &d.frame)
    }

    pub fn relocalizing(&self, tick: u64) -> bool {
        matches!(self.frame.phase, Phase::Recovering | Phase::Held)
            && self.frame.issue == Some(Issue::Lost)
            && tick - self.since >= SETTLE_TICKS
    }

    fn stop(&mut self, phase: Phase, issue: Option<Issue>, tick: u64) {
        if let Some(d) = self.drive.take() {
            self.memory = Arc::unwrap_or_clone(d.frame).remembered;
        }
        self.since = tick;
        self.confirming = false;
        if phase != Phase::Settling {
            self.attempt_ticks = 0;
        }
        let f = Arc::make_mut(&mut self.frame);
        f.phase = phase;
        f.issue = issue;
    }

    fn advance(
        &mut self,
        pose: Pose,
        tick: u64,
        skipped: bool,
        grid: &OccupancyGrid,
        uncertainty_m: f64,
    ) {
        let f = Arc::make_mut(&mut self.frame);
        if f.visits.len() < f.stops.len()
            && !skipped
            && let Some(e) = &mut f.exploration
        {
            let cells = &e.decision.forecast;
            let seen = cells
                .iter()
                .filter(|&&[x, y]| {
                    matches!(
                        grid.state_at(x, y),
                        Some(CellState::Free | CellState::Occupied)
                    )
                })
                .count();
            e.observed_m2 += seen as f64 * grid.cell_m().powi(2);
            e.forecast_m2 += cells.len() as f64 * grid.cell_m().powi(2);
        }
        f.visits.push(Visit {
            skipped,
            issue: f.issue.filter(|_| skipped),
            estimate: pose,
            tick,
        });
        f.retries = 0;
        let phase = if f.target().is_some() {
            Phase::Running
        } else {
            Phase::Finished
        };
        self.stop(phase, None, tick);
        if phase == Phase::Finished
            && let Some(e) = &mut Arc::make_mut(&mut self.frame).exploration
        {
            e.elapsed_s = self.explore_ticks as f64 * FIXED_STEP_S;
            e.home_s = Some(0.);
        }
        if phase == Phase::Running && self.frame.exploration.is_some() {
            self.choose(pose, grid, uncertainty_m);
        }
    }

    fn choose(&mut self, pose: Pose, grid: &OccupancyGrid, uncertainty_m: f64) {
        self.recheck_home = false;
        let f = Arc::make_mut(&mut self.frame);
        let e = f.exploration.as_mut().expect("explore mission");
        if f.stops.len() >= MAX_STOPS {
            e.ending = Some(Reason::StopLimit);
            return;
        }
        e.elapsed_s = self.explore_ticks as f64 * FIXED_STEP_S;
        e.decision = exploration::decide(
            grid,
            &self.memory,
            Search {
                pose,
                home: f.home.expect("launch point"),
                visited: &f.stops,
                remaining_s: f64::from(e.seconds) - e.elapsed_s,
                strategy: e.strategy,
                uncertainty_m,
            },
        );
        e.ending = e.decision.reason;
        if let Some(v) = e.decision.chosen() {
            f.stops.push(v.target);
        }
    }

    fn turn_home(&mut self, pose: Pose, tick: u64, reason: Reason) {
        self.recheck_home = false;
        let f = Arc::make_mut(&mut self.frame);
        if let Some(e) = &mut f.exploration {
            e.ending = Some(reason);
        }
        f.return_home = true;
        f.visits.resize(
            f.stops.len(),
            Visit {
                skipped: true,
                issue: (reason == Reason::NoRoute).then_some(Issue::NoRoute),
                estimate: pose,
                tick,
            },
        );
        f.retries = 0;
        self.stop(Phase::Running, None, tick);
    }

    /// Charge active simulation time including rescans. Reprice the route
    /// home from the current estimate twice per second. The budget never
    /// forces a motion command or interrupts the trip back.
    fn check_budget(&mut self, reading: Reading, tick: u64, grid: &OccupancyGrid) -> bool {
        if self.frame.exploration.is_none() {
            return false;
        }
        self.explore_ticks += 1;
        let after_rescan = self.recheck_home && self.frame.phase == Phase::Running;
        if !after_rescan && self.explore_ticks % 25 != 1 {
            return false;
        }
        let returning = self.frame.returning();
        let f = Arc::make_mut(&mut self.frame);
        let e = f.exploration.as_mut().unwrap();
        e.elapsed_s = self.explore_ticks as f64 * FIXED_STEP_S;
        // Charge active time, but never abandon a viewpoint or infer a
        // blocked route home from a rejected localization fix.
        if !reading.can_map() {
            e.home_s = None;
            return false;
        }
        let pose = reading.selected().pose;
        let hazards = self
            .drive
            .as_ref()
            .map_or(&self.memory, |d| &d.frame.remembered);
        e.home_s = Navigator::new(grid, hazards, Policy::Observed)
            .plan([pose.x_m, pose.y_m], f.home.unwrap())
            .ok()
            .map(|r| r.estimate(pose.heading_deg).seconds);
        if returning || f.phase != Phase::Running {
            return false;
        }
        self.recheck_home = false;
        let reason = match e.home_s {
            // A single map update can temporarily close the route behind
            // us. Stop and use the existing bounded stationary rescan before
            // abandoning a view. Recheck before sending any more motion.
            None if !after_rescan && f.retries < MAX_RETRIES => {
                self.recheck_home = true;
                self.recover(Issue::NoRoute, tick, grid.epoch());
                return true;
            }
            None => Reason::NoRoute,
            Some(s) if e.elapsed_s + exploration::reserve(s) >= f64::from(e.seconds) => {
                Reason::Budget
            }
            _ => return false,
        };
        self.turn_home(pose, tick, reason);
        true
    }

    pub fn command(
        &mut self,
        action: Action,
        pose: Pose,
        uncertainty_m: f64,
        tick: u64,
        grid: &OccupancyGrid,
    ) -> Result<(), &'static str> {
        let f = Arc::make_mut(&mut self.frame);
        let draft = f.phase == Phase::Draft;
        match action {
            Action::Add([x, y]) if draft => {
                if !x.is_finite() || !y.is_finite() || grid.cell_of(x, y).is_none() {
                    return Err("Stop outside the Playground map");
                }
                if f.stops.len() >= MAX_STOPS {
                    return Err("Mission already has 32 stops");
                }
                f.stops.push([x, y]);
            }
            Action::Undo if draft => {
                f.stops.pop().ok_or("No stops to remove")?;
            }
            Action::Return(on) if draft => f.return_home = on,
            Action::Explore { seconds, strategy } if draft && f.stops.is_empty() => {
                if !(10..=180).contains(&seconds) {
                    return Err("Exploration requires 10 to 180 seconds");
                }
                if grid.cell_of(pose.x_m, pose.y_m).is_none() {
                    return Err("Home outside the Playground map");
                }
                f.home = Some([pose.x_m, pose.y_m]);
                f.return_home = true;
                f.exploration = Some(Exploration {
                    seconds,
                    strategy,
                    elapsed_s: 0.,
                    home_s: None,
                    decision: Decision::default(),
                    ending: None,
                    forecast_m2: 0.,
                    observed_m2: 0.,
                });
                self.stop(Phase::Running, None, tick);
                self.choose(pose, grid, uncertainty_m);
            }
            Action::Start if draft => {
                if f.stops.is_empty() {
                    return Err("Add a stop before starting");
                }
                if grid.cell_of(pose.x_m, pose.y_m).is_none() {
                    return Err("Home outside the Playground map");
                }
                f.home = Some([pose.x_m, pose.y_m]);
                self.stop(Phase::Running, None, tick);
            }
            Action::Pause if f.phase.active() => self.stop(Phase::Paused, None, tick),
            Action::Resume if matches!(f.phase, Phase::Paused | Phase::Held) => {
                if f.phase == Phase::Held {
                    f.retries = 0;
                }
                self.stop(Phase::Running, None, tick);
            }
            Action::Skip if f.can_skip() => self.advance(pose, tick, true, grid, uncertainty_m),
            Action::Home if f.home.is_some() && f.visits.len() < f.stops.len() => {
                self.turn_home(pose, tick, Reason::Requested);
            }
            _ => return Err("Action unavailable in this mission phase"),
        }
        Ok(())
    }

    fn recover(&mut self, reason: Issue, tick: u64, epoch: u32) {
        let phase = if reason == Issue::Uncertain || self.frame.retries >= MAX_RETRIES {
            Phase::Held
        } else {
            self.recovery_epoch = epoch;
            Phase::Recovering
        };
        self.stop(phase, Some(reason), tick);
    }

    /// Give actuator coast and delayed sweeps time to settle. Resume only
    /// after two new sweeps and an intact sensor frame. A new Drive then
    /// rebuilds its own motion history before authorizing any wheel output.
    fn rescan(&mut self, tick: u64, grid: &OccupancyGrid, reading: Reading, input: &Input<'_>) {
        let elapsed = tick - self.since;
        if elapsed >= RECOVERY_LIMIT {
            let reason = if reading.settings.mode == Mode::Fused && reading.rejected_scans != 0 {
                Issue::Lost
            } else {
                Issue::Sensors
            };
            self.stop(Phase::Held, Some(reason), tick);
        } else if (reading.settings.mode == Mode::Fused && reading.rejected_scans != 0)
            || input.encoders.0.abs().max(input.encoders.1.abs()) >= 0.001
            || !input.has_coverage(false)
        {
            // Grid epochs advance even for rejected sweeps. Count only
            // consecutive usable observations while stationary.
            self.recovery_epoch = grid.epoch();
        } else if elapsed >= RESCAN_TICKS
            && input.depth_age_ms == 0
            && grid.epoch().saturating_sub(self.recovery_epoch) >= 2
        {
            let f = Arc::make_mut(&mut self.frame);
            f.retries += 1;
            f.recoveries += 1;
            self.stop(Phase::Running, None, tick);
        }
    }

    pub fn step(
        &mut self,
        tick: u64,
        grid: &OccupancyGrid,
        reading: Reading,
        input: Input<'_>,
    ) -> (f64, f64) {
        const STOP: (f64, f64) = (0., 0.);
        if !self.frame.phase.active() {
            return STOP;
        }
        let pose = reading.selected().pose;
        if reading.selected().radius_m > MAX_UNCERTAINTY_M {
            self.recover(Issue::Uncertain, tick, grid.epoch());
            return STOP;
        }
        if self.check_budget(reading, tick, grid) {
            return STOP;
        }
        if self.frame.phase == Phase::Recovering {
            if reading.settings.mode == Mode::Fused && reading.rejected_scans >= 3 {
                Arc::make_mut(&mut self.frame).issue = Some(Issue::Lost);
            }
            self.rescan(tick, grid, reading, &input);
            return STOP;
        }
        if reading.settings.mode == Mode::Fused && reading.rejected_scans >= 3 {
            self.recover(Issue::Lost, tick, grid.epoch());
            return STOP;
        }
        if self.recheck_home {
            // Wait for a trusted pose before resuming from the rescan.
            return STOP;
        }
        if self.frame.phase == Phase::Settling {
            if tick - self.since < SETTLE_TICKS {
                return STOP;
            }
            // Recheck the target, map and coverage after the stop. Motion
            // during lag or a late pose fix can take us outside tolerance.
            self.confirming = true;
            Arc::make_mut(&mut self.frame).phase = Phase::Running;
        }
        // Keep the original 45 s attempt limit across arrival rechecks.
        self.attempt_ticks += 1;
        if self.attempt_ticks > 2250 {
            self.recover(Issue::Timeout, tick, grid.epoch());
            return STOP;
        }
        let goal = self.frame.target().expect("active leg");
        let observed = self.frame.exploration.is_some();
        let drive = self.drive.get_or_insert_with(|| {
            let mut d = Drive::new(pose, goal);
            let f = Arc::make_mut(&mut d.frame);
            f.remembered = std::mem::take(&mut self.memory);
            if observed {
                f.policy = Policy::Observed;
            }
            d
        });
        let stopped = input.encoders.0.abs().max(input.encoders.1.abs()) < 0.001;
        let reroutes = drive.frame.reroutes;
        let wheels = drive.step(grid, reading, input);
        if drive.frame.reroutes > reroutes {
            Arc::make_mut(&mut self.frame).reroutes += drive.frame.reroutes - reroutes;
        }
        let issue = match drive.frame.status {
            Status::Arrived => {
                if self.confirming && stopped {
                    self.advance(pose, tick, false, grid, reading.selected().radius_m);
                } else {
                    self.stop(Phase::Settling, None, tick);
                }
                return STOP;
            }
            Status::GoalBlocked => Issue::Blocked,
            Status::Unreachable => Issue::NoRoute,
            Status::SensorStop => Issue::Sensors,
            Status::Stalled => Issue::Stalled,
            Status::TimedOut => Issue::Timeout,
            Status::Driving => {
                self.confirming = false;
                return wheels;
            }
            Status::Planning | Status::Waiting => return STOP,
        };
        self.recover(issue, tick, grid.epoch());
        if observed && self.frame.can_skip() {
            self.advance(pose, tick, true, grid, reading.selected().radius_m);
        }
        STOP
    }
}

#[cfg(test)]
mod tests;
