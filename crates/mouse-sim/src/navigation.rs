//! Route planning over a snapshot of Mouse's belief map. This module has
//! no access to world truth, motor commands, or the motion supervisor.
//! Keep a Navigator for several queries on the same map (e.g. alternatives
//! and the trip home). Rebuild it when the map or depth memory changes.
use crate::{
    comparison::bearing_deg,
    occupancy::{CellState, OccupancyGrid},
};
use std::{cell::OnceCell, cmp::Ordering, collections::BinaryHeap};

pub type Point = [f64; 2];

/// Onboard planner distances are in tenths of a 50 mm map cell.
pub const HARD_CLEARANCE_TENTHS: u16 = 34;
pub const COMFORT_CLEARANCE_TENTHS: u16 = 80;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Policy {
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
    #[serde(skip)]
    pub(crate) refined: bool,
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

/// Only the checked rover constructor can select the fixed-cell cost model.
#[derive(Clone, Copy)]
struct Rules {
    onboard: bool,
    unknown: bool,
    require_observed_start: bool,
    require_both_corners_clear: bool,
}

impl Rules {
    const ROVER: Self = Self {
        onboard: true,
        unknown: false,
        require_observed_start: false,
        require_both_corners_clear: false,
    };

    fn playground(policy: Policy) -> Self {
        Self {
            onboard: false,
            unknown: policy == Policy::Tentative,
            require_observed_start: policy == Policy::Observed,
            require_both_corners_clear: true,
        }
    }
}

pub struct Navigator<'a> {
    native: Field<'a>,
    refined: OnceCell<Field<'a>>,
    memory: &'a [Point],
}

struct Field<'a> {
    grid: &'a OccupancyGrid,
    rules: Rules,
    scale: usize,
    pitch: f64,
    clearance: Vec<u16>,
    hard: u16,
}

impl<'a> Navigator<'a> {
    /// D03 planning over observed floor or a tentative route to a clicked goal.
    pub fn new(grid: &'a OccupancyGrid, memory: &'a [Point], policy: Policy) -> Self {
        Self::build(grid, memory, Rules::playground(policy))
    }

    /// Rover standoff, search and smoothing thresholds are in 50 mm cells.
    pub fn onboard(grid: &'a OccupancyGrid, memory: &'a [Point]) -> Result<Self, &'static str> {
        if (grid.cell_m() - crate::occupancy::DEFAULT_CELL_M).abs() > 1e-9 {
            return Err("Go To requires a 50 mm grid");
        }
        Ok(Self::build(grid, memory, Rules::ROVER))
    }

    fn build(grid: &'a OccupancyGrid, memory: &'a [Point], rules: Rules) -> Self {
        Self {
            native: Field::build(grid, memory, rules, 1),
            refined: OnceCell::new(),
            memory,
        }
    }

    /// Reuse one refined field across alternative routes on this snapshot.
    fn field(&self, refined: bool) -> &Field<'a> {
        if refined {
            self.refined
                .get_or_init(|| Field::build(self.native.grid, self.memory, self.native.rules, 3))
        } else {
            &self.native
        }
    }

    /// Native grid distances used by the rover's standoff and smoothing passes.
    pub fn clearance_tenths(&self) -> &[u16] {
        &self.native.clearance
    }

    pub fn steering_target(&self, route: &Route, ahead_m: f64) -> Option<Point> {
        if !ahead_m.is_finite() || ahead_m <= 0. {
            return None;
        }
        self.field(route.refined)
            .steering_target(&route.points, ahead_m)
    }

    /// Check the original route on the new map at the resolution it used.
    pub(crate) fn blocked(&self, points: &[Point], refined: bool) -> bool {
        let field = self.field(refined);
        points.windows(2).any(|pair| {
            let Some((i, j)) = field.index(pair[0]).zip(field.index(pair[1])) else {
                return true;
            };
            !field.can_step(i, j)
        })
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

    pub fn plan(&self, start: Point, goal: Point) -> Result<Route, Failure> {
        let result = self.native.search(start, goal);
        // A 50 mm cell can close a diagonal passage beside a depth return.
        let grid = self.native.grid;
        if matches!(result, Err(Failure::Unreachable))
            && !self.native.rules.onboard
            && !self.memory.is_empty()
            && grid.cols() * grid.rows() <= 65_536
            && let Ok(route) = self.field(true).search(start, goal)
        {
            return Ok(route);
        }
        result
    }
}

impl<'a> Field<'a> {
    fn build(grid: &'a OccupancyGrid, memory: &[Point], rules: Rules, scale: usize) -> Self {
        let (w, h) = (grid.cols() * scale, grid.rows() * scale);
        let pitch = grid.cell_m() / scale as f64;
        let onboard = rules.onboard;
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
            rules,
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
            CellState::Unknown => self.rules.unknown,
            CellState::Occupied => false,
        }
    }

    pub fn open(&self, point: Point) -> bool {
        self.index(point)
            .is_some_and(|i| self.clearance[i] >= self.hard && self.allowed(i))
    }

    /// Both endpoints are already on the route. Check the interior of
    /// the shortcut against the inflated field. If the start is inside
    /// the fringe, steering can still follow the first A* escape step.
    fn visible(&self, start: Point, end: Point) -> bool {
        let steps = (distance(start, end) / (self.pitch * 0.45)).ceil() as usize;
        (1..steps).all(|i| {
            let t = i as f64 / steps as f64;
            self.open([
                start[0] + t * (end[0] - start[0]),
                start[1] + t * (end[1] - start[1]),
            ])
        })
    }

    fn steering_target(&self, points: &[Point], ahead_m: f64) -> Option<Point> {
        let start = *points.first()?;
        let mut aim = *points.get(1)?;
        // Measure along the route. A straight-line radius can reach too
        // far around a bend and make successive sweeps reverse the pivot.
        let mut remaining = ahead_m;
        for segment in points.windows(2) {
            let [a, b] = [segment[0], segment[1]];
            let length = distance(a, b);
            let p = if remaining < length {
                let t = remaining / length;
                [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]
            } else {
                b
            };
            if !self.visible(start, p) {
                break;
            }
            aim = p;
            remaining -= length;
            if remaining <= 0. {
                break;
            }
        }
        Some(aim)
    }

    fn can_enter(&self, i: usize, j: usize) -> bool {
        self.allowed(j) && (self.clearance[j] >= self.hard || self.clearance[j] > self.clearance[i])
    }

    fn can_step(&self, i: usize, j: usize) -> bool {
        if !self.can_enter(i, j) {
            return false;
        }
        let w = self.grid.cols() * self.scale;
        if i % w == j % w || i / w == j / w {
            return true;
        }
        let (a, b) = (j / w * w + i % w, i / w * w + j % w);
        if !self.allowed(a) || !self.allowed(b) {
            return false;
        }
        let (clear_a, clear_b) = (
            self.clearance[a] >= self.hard,
            self.clearance[b] >= self.hard,
        );
        if self.rules.require_both_corners_clear {
            clear_a && clear_b
        } else {
            clear_a || clear_b
        }
    }

    fn node(&self, i: usize, goal: usize, cost: f64) -> Node {
        let w = self.grid.cols() * self.scale;
        let (dx, dy) = ((i % w).abs_diff(goal % w), (i / w).abs_diff(goal / w));
        // Match both existing tie breaks to keep replay deterministic.
        let (h, tie) = if self.rules.onboard {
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
        if self.rules.onboard {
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
        if self.rules.require_observed_start && !self.allowed(from) {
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
                    refined: self.scale != 1,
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
                    if i == j || !self.can_step(i, j) {
                        continue;
                    }
                    let diagonal = c != x && r != y;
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
    fn a_tentative_shortcut_can_cross_unknown_floor_but_not_a_depth_obstacle() {
        let grid = OccupancyGrid::centered(1., 0.05);
        let nav = Navigator::new(&grid, &[[0., 0.]], Policy::Tentative);
        let route = nav.plan([-0.30, 0.], [0.30, 0.]).unwrap();
        for ahead in [0., -0.1, f64::NAN, f64::INFINITY] {
            assert!(nav.steering_target(&route, ahead).is_none());
        }
        let target = nav.steering_target(&route, 0.70).unwrap();
        assert!(nav.native.visible(route.points[0], target));
        assert_ne!(Some(&target), route.points.last());
        assert!(target[1].abs() > 0.1);
    }

    #[test]
    fn only_explicit_tentative_plans_cross_unseen_cells() {
        let grid = OccupancyGrid::centered(1., 0.05);
        let start = [0., 0.];
        let goal = [0.45, 0.];
        for nav in [
            Navigator::onboard(&grid, &[]).unwrap(),
            Navigator::new(&grid, &[], Policy::Observed),
        ] {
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
        let hazards = [goal];
        for nav in [
            Navigator::onboard(rt.grid(), &[]).unwrap(),
            Navigator::new(rt.grid(), &[], Policy::Observed),
        ] {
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
        }
        for nav in [
            Navigator::onboard(rt.grid(), &hazards).unwrap(),
            Navigator::new(rt.grid(), &hazards, Policy::Observed),
        ] {
            assert_eq!(nav.plan(start, goal), Err(Failure::Blocked));
        }
    }
}
