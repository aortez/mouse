//! Point-to-point driving in the simulated Playground. The same localized
//! pose that registers LiDAR on the occupancy grid registers low objects.
//! No room geometry, obstacle identities, or collision feedback are inputs.

use crate::{
    depth::world_xy,
    localization::Reading,
    navigation::{Failure, Navigator, Point, Policy, distance},
    occupancy::{OccupancyGrid, Pose},
    steering::{Action, Guidance, Input, Plan, Steering},
};
use std::sync::Arc;

// Reserve 10 mm of the 40 mm scoring tolerance for odometry error
// and residual motion after the stop command.
const ARRIVAL_M: f64 = 0.03;
const LOOKAHEAD_M: f64 = 0.34;

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Status {
    Planning,
    Driving,
    Waiting,
    Arrived,
    GoalBlocked,
    Unreachable,
    Stalled,
    SensorStop,
    TimedOut,
}

impl Status {
    pub fn label(self) -> &'static str {
        match self {
            Self::Planning => "Planning",
            Self::Driving => "Driving",
            Self::Waiting => "Waiting for sensors",
            Self::Arrived => "Arrived",
            Self::GoalBlocked => "Unreachable · too close to an obstacle",
            Self::Unreachable => "Unreachable · no clear route",
            Self::Stalled => "Stopped · no progress",
            Self::SensorStop => "Stopped · missing sensor coverage",
            Self::TimedOut => "Stopped · time limit",
        }
    }

    pub fn active(self) -> bool {
        matches!(self, Self::Planning | Self::Driving | Self::Waiting)
    }
}

/// Immutable state at the decision instant. The live map and replay share
/// this snapshot between exposures, including the coordinate frame of C's arcs.
#[derive(Clone, Debug)]
pub struct DriveFrame {
    pub origin: Pose,
    pub goal: Point,
    pub status: Status,
    pub route: Vec<Point>,
    refined: bool,
    /// Points from here onward rely on crossing unobserved cells.
    pub first_unknown: usize,
    pub estimated_s: f64,
    pub clearance_m: f64,
    pub policy: Policy,
    pub aim: Option<Point>,
    pub remembered: Vec<Point>,
    pub reroutes: u32,
    pub steering: Arc<Plan>,
}

impl DriveFrame {
    pub fn remaining_m(&self) -> f64 {
        self.route.windows(2).map(|w| distance(w[0], w[1])).sum()
    }

    fn guide(
        &mut self,
        grid: &OccupancyGrid,
        reading: Reading,
        hits: &[Point],
    ) -> Option<Guidance> {
        let pose = reading.selected().pose;
        self.origin = pose;
        let start = [pose.x_m, pose.y_m];
        // Depth hazards can slide out of both cameras during a turn.
        // Bound memory by the mapped area and 25 mm spacing. A flat laser
        // sweep cannot clear a low obstacle that passed out of camera view.
        if reading.can_map() {
            for &hit in hits {
                let p = world_xy(pose, hit);
                if grid.cell_of(p[0], p[1]).is_some()
                    && !self.remembered.iter().any(|&q| distance(p, q) < 0.025)
                {
                    self.remembered.push(p);
                }
            }
        }
        let planner = Navigator::new(grid, &self.remembered, self.policy);
        let blocked = planner.blocked(&self.route, self.refined);
        self.route.clear();
        self.aim = None;
        self.first_unknown = 0;
        self.estimated_s = 0.;
        self.clearance_m = 0.;
        match planner.plan(start, self.goal) {
            Err(reason) => {
                self.status = match reason {
                    Failure::Blocked => Status::GoalBlocked,
                    Failure::Unreachable | Failure::OutsideMap => Status::Unreachable,
                };
                return None;
            }
            Ok(route) => {
                self.estimated_s = route.estimate(pose.heading_deg).seconds;
                self.clearance_m = route.clearance_m;
                self.first_unknown = route.first_unknown;
                self.refined = route.refined;
                self.aim = planner.steering_target(&route, LOOKAHEAD_M);
                self.route = route.points;
            }
        }
        if distance(start, self.goal) <= ARRIVAL_M && self.first_unknown == self.route.len() {
            self.aim = None;
            self.status = if reading.can_map() {
                Status::Arrived
            } else {
                Status::Waiting
            };
            return None;
        }
        self.reroutes += u32::from(blocked);
        self.status = Status::Driving;
        let aim = self.aim.unwrap_or(self.goal);
        self.aim = Some(aim);
        let (s, c) = pose.heading_deg.to_radians().sin_cos();
        let relative = |[x, y]: Point| {
            let (x, y) = (x - pose.x_m, y - pose.y_m);
            [c * x - s * y, s * x + c * y]
        };
        Some(Guidance {
            target: relative(aim),
            remaining_m: self.remaining_m(),
            memory: self.remembered.iter().copied().map(relative).collect(),
        })
    }
}

#[derive(Debug, Clone)]
pub(crate) struct Drive {
    pub frame: Arc<DriveFrame>,
    steering: Steering,
    ticks: u32,
    last_progress: u32,
    progress_point: Point,
    missed: u32,
}

impl Drive {
    pub fn new(pose: Pose, goal: Point) -> Self {
        Self {
            frame: Arc::new(DriveFrame {
                origin: pose,
                goal,
                status: Status::Planning,
                route: vec![],
                refined: false,
                first_unknown: 0,
                estimated_s: 0.,
                clearance_m: 0.,
                policy: Policy::Tentative,
                aim: None,
                remembered: vec![],
                reroutes: 0,
                steering: Arc::default(),
            }),
            steering: Steering::default(),
            ticks: 0,
            last_progress: 0,
            progress_point: [pose.x_m, pose.y_m],
            missed: 0,
        }
    }

    pub fn step(&mut self, grid: &OccupancyGrid, reading: Reading, input: Input<'_>) -> (f64, f64) {
        let pose = reading.selected().pose;
        self.ticks += 1;
        let plan = self.steering.follow(input, |hits| {
            Arc::make_mut(&mut self.frame).guide(grid, reading, hits)
        });
        if !Arc::ptr_eq(&plan, &self.frame.steering) {
            let frame = Arc::make_mut(&mut self.frame);
            frame.steering = plan.clone();
            if plan.action == Action::NoCoverage {
                frame.status = Status::Waiting;
            }
        }
        if !self.frame.status.active() {
            return (0., 0.);
        }
        let p = [pose.x_m, pose.y_m];
        if distance(p, self.progress_point) >= 0.04 {
            self.progress_point = p;
            self.last_progress = self.ticks;
        }
        self.missed = if plan.action == Action::NoCoverage {
            self.missed + 1
        } else {
            0
        };
        // 50 Hz clock. A U-turn can take just over two seconds.
        let reason = if self.missed >= 75 {
            Status::SensorStop
        } else if self.ticks - self.last_progress >= 200 {
            Status::Stalled
        } else if self.ticks >= 2250 {
            Status::TimedOut
        } else {
            return plan.wheels;
        };
        let frame = Arc::make_mut(&mut self.frame);
        frame.steering = Arc::default();
        frame.status = reason;
        (0., 0.)
    }
}

#[cfg(test)]
mod tests;
