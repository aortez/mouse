//! Route planning over a snapshot of Mouse's belief map. This module has
//! no access to world truth, motor commands, or the motion supervisor.
//! Keep a Navigator for several queries on the same map (e.g. alternatives
//! and the trip home). Rebuild it when the map or depth memory changes.
use crate::{
    comparison::bearing_deg,
    occupancy::{CellState, OccupancyGrid},
};
use std::{cmp::Ordering, collections::BinaryHeap};

pub type Point = [f64; 2];

/// Onboard planner distances are in tenths of a 50 mm map cell.
pub const HARD_CLEARANCE_TENTHS: u16 = 34;
pub const COMFORT_CLEARANCE_TENTHS: u16 = 80;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Policy {
    /// The rover's known-free route, after goal selection and before smoothing.
    Onboard,
    /// D03 body, grid edge protection and depth memory. Stay on known floor.
    Observed,
    /// Simulated click or explicit mission only. Unseen portions cost extra.
    Tentative,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Failure {
    OutsideMap,
    Blocked,
    Unreachable,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct Route {
    pub points: Vec<Point>,
    /// Index of the first unknown cell, or points.len() for observed paths.
    pub first_unknown: usize,
    pub length_m: f64,
    /// Minimum centre-to-obstacle distance in the planning field. Includes
    /// the virtual map edge for D03. This is not measured body clearance.
    pub clearance_m: f64,
}

pub fn distance(a: Point, b: Point) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

impl Route {
    /// Rough travel time including the initial turn, cornering and settling.
    /// Sample the polyline at steering lookahead distances so the raster's
    /// alternating diagonal and cardinal steps don't count as real pivots.
    pub fn estimate(&self, heading_deg: f64) -> Travel {
        let mut heading = heading_deg;
        let mut turns = 0.;
        let mut previous = self.points.first().copied().unwrap_or_default();
        for (i, &p) in self.points.iter().enumerate().skip(1) {
            let len = distance(previous, p);
            if len < 0.001 || (len < 0.34 && i + 1 < self.points.len()) {
                continue;
            }
            let next = (p[0] - previous[0]).atan2(p[1] - previous[1]).to_degrees();
            turns += bearing_deg(next, heading).abs();
            heading = next;
            previous = p;
        }
        Travel {
            seconds: self.length_m / 0.28 + turns / 85. + 1.3,
            end_heading_deg: heading,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Travel {
    pub seconds: f64,
    pub end_heading_deg: f64,
}

/// A quote from a fixed map. A caller may compare several destinations
/// before committing to a single leg. Recheck after new observations.
#[derive(Clone, Debug)]
pub struct Trip {
    pub outbound: Route,
    pub outbound_travel: Travel,
    pub back: Route,
    pub return_s: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TripFailure {
    Outbound(Failure),
    Return(Failure),
}

#[derive(Clone, Copy, PartialEq)]
struct Node {
    estimate: f64,
    cost: f64,
    tie: usize,
    cell: usize,
}

impl Eq for Node {}
impl Ord for Node {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .estimate
            .total_cmp(&self.estimate)
            .then_with(|| other.cost.total_cmp(&self.cost))
            .then_with(|| self.tie.cmp(&other.tie))
            .then_with(|| self.cell.cmp(&other.cell))
    }
}
impl PartialOrd for Node {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

pub struct Navigator<'a> {
    grid: &'a OccupancyGrid,
    policy: Policy,
    memory: &'a [Point],
    scale: usize,
    pitch: f64,
    clearance: Vec<u16>,
    hard: u16,
}

impl<'a> Navigator<'a> {
    pub fn new(grid: &'a OccupancyGrid, memory: &'a [Point], policy: Policy) -> Self {
        Self::build(grid, memory, policy, 1)
    }

    /// Native grid distances used by the rover's standoff and smoothing passes.
    pub fn clearance_tenths(&self) -> &[u16] {
        &self.clearance
    }

    /// Price the return leg independently. The way out can start on
    /// the inflation fringe, where the reverse route might be infeasible.
    pub fn round_trip(
        &self,
        start: Point,
        heading_deg: f64,
        stop: Point,
        home: Point,
    ) -> Result<Trip, TripFailure> {
        let outbound = self.plan(start, stop).map_err(TripFailure::Outbound)?;
        let outbound_travel = outbound.estimate(heading_deg);
        let back = self.plan(stop, home).map_err(TripFailure::Return)?;
        let return_s = back.estimate(outbound_travel.end_heading_deg).seconds;
        Ok(Trip {
            outbound,
            outbound_travel,
            back,
            return_s,
        })
    }

    fn build(grid: &'a OccupancyGrid, memory: &'a [Point], policy: Policy, scale: usize) -> Self {
        let (w, h) = (grid.cols() * scale, grid.rows() * scale);
        let pitch = grid.cell_m() / scale as f64;
        let onboard = policy == Policy::Onboard;
        let hard = if onboard {
            HARD_CLEARANCE_TENTHS
        } else {
            ((crate::chassis::MAX_RADIUS
                + crate::reflex::Passage::SIDE_PAD_M
                + grid.cell_m() * 0.5)
                * 10.
                / pitch)
                .ceil() as u16
        };
        let mut field = Self {
            grid,
            policy,
            memory,
            scale,
            pitch,
            hard,
            clearance: vec![30_000; w * h],
        };
        // Occupied cells reserve half a map cell. Raw depth coordinates
        // need only half a search cell when the search is refined.
        let mut occupied = false;
        for &p in memory {
            if let Some(i) = field.index(p) {
                field.clearance[i] = (scale - 1) as u16 * 5;
                occupied = true;
            }
        }
        let clearance = &mut field.clearance;
        for r in 0..grid.rows() {
            for c in 0..grid.cols() {
                if grid.state(c, r) == CellState::Occupied {
                    clearance[(r * scale + scale / 2) * w + c * scale + scale / 2] = 0;
                    occupied = true;
                }
            }
        }
        if onboard && !occupied {
            clearance.fill(COMFORT_CLEARANCE_TENTHS + 20);
            return field;
        }
        // Two chamfer passes in tenths of a cell (orthogonal 10, diagonal 14).
        for backwards in [false, true] {
            for k in 0..w * h {
                let i = if backwards { w * h - 1 - k } else { k };
                let (c, r) = (i % w, i / w);
                let mut d = clearance[i];
                if !onboard {
                    let edge = c.min(w - 1 - c).min(r).min(h - 1 - r);
                    d = d.min((edge.min(3000) * 10 + 5) as u16);
                }
                if if backwards { c + 1 < w } else { c > 0 } {
                    d = d.min(clearance[if backwards { i + 1 } else { i - 1 }] + 10);
                }
                if if backwards { r + 1 < h } else { r > 0 } {
                    let j = if backwards { i + w } else { i - w };
                    d = d.min(clearance[j] + 10);
                    if c > 0 {
                        d = d.min(clearance[j - 1] + 14);
                    }
                    if c + 1 < w {
                        d = d.min(clearance[j + 1] + 14);
                    }
                }
                clearance[i] = d;
            }
        }
        field
    }

    fn index(&self, [x, y]: Point) -> Option<usize> {
        if !x.is_finite() || !y.is_finite() {
            return None;
        }
        let (c, r) = self.grid.cell_of(x, y)?;
        if self.scale == 1 {
            return Some(r * self.grid.cols() + c);
        }
        let c = ((x - self.grid.min_x_m()) / self.pitch).floor() as usize;
        let r = ((y - self.grid.min_y_m()) / self.pitch).floor() as usize;
        let w = self.grid.cols() * self.scale;
        (c < w && r < self.grid.rows() * self.scale).then_some(r * w + c)
    }

    fn center(&self, i: usize) -> Point {
        let w = self.grid.cols() * self.scale;
        [
            self.grid.min_x_m() + ((i % w) as f64 + 0.5) * self.pitch,
            self.grid.min_y_m() + ((i / w) as f64 + 0.5) * self.pitch,
        ]
    }

    fn state(&self, i: usize) -> CellState {
        let w = self.grid.cols() * self.scale;
        self.grid.state((i % w) / self.scale, (i / w) / self.scale)
    }

    fn allowed(&self, i: usize) -> bool {
        match self.state(i) {
            CellState::Free => true,
            CellState::Unknown => self.policy == Policy::Tentative,
            CellState::Occupied => false,
        }
    }

    pub fn open(&self, point: Point) -> bool {
        self.index(point)
            .is_some_and(|i| self.clearance[i] >= self.hard && self.allowed(i))
    }

    /// Look ahead along the path without aiming across the inside of a
    /// corner. The arc controller still checks the actual swept body.
    pub fn steering_target(&self, points: &[Point], ahead_m: f64) -> Option<Point> {
        let start = *points.first()?;
        let mut aim = *points.get(1)?;
        for &p in points.iter().skip(1) {
            let d = distance(start, p);
            if self.policy == Policy::Observed {
                let steps = (d / (self.pitch * 0.45)).ceil() as usize;
                if (1..steps).any(|i| {
                    let t = i as f64 / steps as f64;
                    !self.open([
                        start[0] + t * (p[0] - start[0]),
                        start[1] + t * (p[1] - start[1]),
                    ])
                }) {
                    break;
                }
            }
            aim = p;
            if d >= ahead_m {
                break;
            }
        }
        Some(aim)
    }

    pub fn plan(&self, start: Point, goal: Point) -> Result<Route, Failure> {
        let result = self.search(start, goal);
        // A 50 mm cell can close a diagonal passage beside a depth return.
        // Refine only on small maps and only accept a successful alternative.
        if matches!(result, Err(Failure::Unreachable))
            && self.policy != Policy::Onboard
            && !self.memory.is_empty()
            && self.grid.cols() * self.grid.rows() <= 65_536
            && let Ok(route) =
                Self::build(self.grid, self.memory, self.policy, 3).search(start, goal)
        {
            return Ok(route);
        }
        result
    }

    fn node(&self, i: usize, goal: usize, cost: f64) -> Node {
        let w = self.grid.cols() * self.scale;
        let (dx, dy) = ((i % w).abs_diff(goal % w), (i / w).abs_diff(goal / w));
        // Match both existing tie breaks to keep replay deterministic.
        let (h, tie) = if self.policy == Policy::Onboard {
            ((dx as f64).hypot(dy as f64), i)
        } else {
            ((10 * dx.max(dy) + 4 * dx.min(dy)) as f64, usize::MAX - i)
        };
        Node {
            estimate: cost + h,
            cost,
            cell: i,
            tie,
        }
    }

    fn cost(&self, cost: f64, next: usize, diagonal: bool) -> f64 {
        let gap = self.clearance[next];
        if self.policy == Policy::Onboard {
            let shortfall = f64::from(COMFORT_CLEARANCE_TENTHS.saturating_sub(gap)) * 0.1;
            let step = if diagonal {
                std::f64::consts::SQRT_2
            } else {
                1.
            };
            cost + step + 0.45 * shortfall * shortfall
        } else {
            let metres = f64::from(gap) * self.pitch * 0.1;
            let penalty = (28. * (1. - metres / 0.34).max(0.).powi(2)).floor();
            cost + if diagonal { 14. } else { 10. }
                + penalty
                + if self.state(next) == CellState::Unknown {
                    12.
                } else {
                    0.
                }
        }
    }

    fn search(&self, start: Point, goal: Point) -> Result<Route, Failure> {
        let (w, h) = (self.grid.cols() * self.scale, self.grid.rows() * self.scale);
        let from = self.index(start).ok_or(Failure::OutsideMap)?;
        let to = self.index(goal).ok_or(Failure::OutsideMap)?;
        if !self.open(goal) {
            return Err(Failure::Blocked);
        }
        if self.policy == Policy::Observed && !self.allowed(from) {
            return Err(Failure::Unreachable);
        }
        let mut best = vec![f64::INFINITY; w * h];
        let mut parent = vec![usize::MAX; w * h];
        let mut heap = BinaryHeap::new();
        best[from] = 0.;
        heap.push(self.node(from, to, 0.));
        while let Some(Node { cost, cell: i, .. }) = heap.pop() {
            if cost > best[i] + 1e-9 {
                continue;
            }
            if i == to {
                let mut points = vec![goal];
                let mut j = i;
                let mut clearance = self.clearance[i];
                while j != from {
                    j = parent[j];
                    clearance = clearance.min(self.clearance[j]);
                    if j != from {
                        points.push(self.center(j));
                    }
                }
                points.push(start);
                points.reverse();
                let first_unknown = points
                    .iter()
                    .position(|&[x, y]| self.grid.state_at(x, y) != Some(CellState::Free))
                    .unwrap_or(points.len());
                return Ok(Route {
                    first_unknown,
                    length_m: points.windows(2).map(|p| distance(p[0], p[1])).sum(),
                    clearance_m: f64::from(clearance) * self.pitch * 0.1,
                    points,
                });
            }
            let (x, y) = (i % w, i / w);
            for r in y.saturating_sub(1)..=(y + 1).min(h - 1) {
                for c in x.saturating_sub(1)..=(x + 1).min(w - 1) {
                    let j = r * w + c;
                    if i == j || !self.allowed(j) {
                        continue;
                    }
                    // Can escape the inflation fringe only toward more space.
                    if self.clearance[j] < self.hard && self.clearance[j] <= self.clearance[i] {
                        continue;
                    }
                    let diagonal = c != x && r != y;
                    if diagonal {
                        let (a, b) = (r * w + x, y * w + c);
                        if !self.allowed(a) || !self.allowed(b) {
                            continue;
                        }
                        let (tight_a, tight_b) =
                            (self.clearance[a] < self.hard, self.clearance[b] < self.hard);
                        if if self.policy == Policy::Onboard {
                            tight_a && tight_b
                        } else {
                            tight_a || tight_b
                        } {
                            continue;
                        }
                    }
                    let next = self.cost(cost, j, diagonal);
                    if next + 1e-9 < best[j] {
                        best[j] = next;
                        parent[j] = i;
                        heap.push(self.node(j, to, next));
                    }
                }
            }
        }
        Err(Failure::Unreachable)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        patrol::RoomLayout,
        rig::SensorRig,
        runtime::{ExperimentRuntime, RuntimeConfig},
    };

    #[test]
    fn only_explicit_tentative_plans_cross_unseen_cells() {
        let grid = OccupancyGrid::centered(1., 0.05);
        let start = [0., 0.];
        let goal = [0.45, 0.];
        for policy in [Policy::Onboard, Policy::Observed] {
            let nav = Navigator::new(&grid, &[], policy);
            assert_eq!(nav.plan(start, goal), Err(Failure::Blocked));
            assert_eq!(nav.plan(start, [f64::NAN, 0.]), Err(Failure::OutsideMap));
        }
        let nav = Navigator::new(&grid, &[], Policy::Tentative);
        let plan = nav.plan(start, goal).unwrap();
        assert_eq!(plan.first_unknown, 0);
        assert_eq!(plan.points[0], start);
        assert_eq!(plan.points.last(), Some(&goal));
        assert!(plan.estimate(-90.).seconds > plan.estimate(90.).seconds);
    }

    #[test]
    fn independently_checks_the_route_back_and_carries_depth_obstacles() {
        let rt = ExperimentRuntime::new(RuntimeConfig {
            physical_mount: SensorRig::Centered.lidar(),
            estimated_mount: SensorRig::Centered.lidar(),
            ..RuntimeConfig::for_layout(RoomLayout::TwoBoxes)
        });
        let start = [rt.pose().x_m, rt.pose().y_m];
        let goal = [1., -0.4];
        for policy in [Policy::Observed, Policy::Onboard] {
            let nav = Navigator::new(rt.grid(), &[], policy);
            let trip = nav.round_trip(start, 0., goal, start).unwrap();
            for route in [&trip.outbound, &trip.back] {
                assert_eq!(route.first_unknown, route.points.len());
                assert!(route.clearance_m > 0.);
                assert!(route.length_m >= distance(start, goal));
            }
            assert!(matches!(
                nav.round_trip(start, 0., goal, [0.35, 0.70]),
                Err(TripFailure::Return(_))
            ));
            let hazards = [goal];
            let nav = Navigator::new(rt.grid(), &hazards, policy);
            assert_eq!(nav.plan(start, goal), Err(Failure::Blocked));
        }
    }
}
