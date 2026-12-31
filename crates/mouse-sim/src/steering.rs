//! Local D03 steering. All distances in metres, +x right, +y forward.
//! Only the Playground supplies a body-relative route target. Neither mode
//! has access to the simulator's room, contact solver or scoring.
use crate::{
    chassis,
    depth::Camera,
    ld19::Sample,
    occupancy::{Mount, RayKind},
    patrol::TRACK_WIDTH_M,
    reflex::{MAX_SCAN_AGE_S, Passage},
    runtime::FIXED_STEP_S,
};
use std::{
    collections::VecDeque,
    sync::{Arc, OnceLock},
};

const LOOKAHEAD: f64 = 0.62;
const STEP: f64 = 0.008;
const PAD: f64 = Passage::SIDE_PAD_M;
const MAX_GAP: f64 = 0.13;
// Sample small steering corrections densely for aligning with narrow
// openings. The outer bends allow a 200 mm radius corner.
const BENDS: [f64; 37] = [
    0., -0.1, 0.1, -0.2, 0.2, -0.3, 0.3, -0.4, 0.4, -0.5, 0.5, -0.6, 0.6, -0.7, 0.7, -0.8, 0.8,
    -0.9, 0.9, -1., 1., -1.15, 1.15, -1.3, 1.3, -1.5, 1.5, -1.8, 1.8, -2.2, 2.2, -2.8, 2.8, -3.7,
    3.7, -5., 5.,
];

type Point = [f64; 2];

/// Encoders and gyro since the preceding tick, in body axes.
#[derive(Default, Clone, Copy, Debug)]
struct Motion {
    x: f64,
    y: f64,
    yaw: f64,
}

impl Motion {
    fn then(self, other: Self) -> Self {
        let (s, c) = self.yaw.sin_cos();
        Self {
            x: self.x + c * other.x + s * other.y,
            y: self.y + c * other.y - s * other.x,
            yaw: self.yaw + other.yaw,
        }
    }

    fn relative(self, [x, y]: Point) -> Point {
        let (s, c) = self.yaw.sin_cos();
        let (x, y) = (x - self.x, y - self.y);
        [c * x - s * y, c * y + s * x]
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Action {
    #[default]
    Idle,
    NoCoverage,
    Brake,
    Forward,
    Follow,
    Pivot,
    BackOut,
    Recovered,
    ReverseLimit,
}

impl Action {
    pub fn label(self) -> &'static str {
        match self {
            Self::Idle => "Idle",
            Self::NoCoverage => "Waiting for fresh sensor coverage",
            Self::Brake => "No arc has enough clearance",
            Self::Forward => "Track the clearest forward arc",
            Self::Follow => "Follow the route on a clear arc",
            Self::Pivot => "Turn to face the next waypoint",
            Self::BackOut => "Back out along a clear rear arc",
            Self::Recovered => "Backed clear · hold",
            Self::ReverseLimit => "Reverse distance limit · hold",
        }
    }
}

/// Bend is signed heading change per metre of travel. Positive turns right
/// when going forward. Reverse trajectories use negative travel.
#[derive(Debug, Clone, Copy)]
pub struct Candidate {
    pub bend: f64,
    pub reverse: bool,
    /// Last distance with a clear swept outline, up to the horizon.
    pub distance_m: f64,
    pub gap_m: f64,
    pub blocked: bool,
}

impl Candidate {
    /// Predicted axle centre in the sensor frame, and clockwise yaw in radians.
    pub fn at(&self, distance_m: f64) -> (Point, f64) {
        let d = if self.reverse {
            -distance_m
        } else {
            distance_m
        };
        // Check the turn and its straight exit. Commit only the first
        // 100 ms so the next exposure can correct heading and wheel slip.
        let turn = d.clamp(-0.255, 0.255);
        let yaw = self.bend * turn;
        if self.bend == 0. {
            ([0., d], 0.)
        } else {
            let (s, c) = yaw.sin_cos();
            (
                [
                    (1. - c) / self.bend + (d - turn) * s,
                    s / self.bend + (d - turn) * c,
                ],
                yaw,
            )
        }
    }
}

#[derive(Debug, Default)]
pub struct Plan {
    pub action: Action,
    pub arcs: Vec<Candidate>,
    pub chosen: Option<usize>,
    pub wheels: (f64, f64),
    pub depth_points: Vec<Point>,
}

impl Plan {
    pub fn selected(&self) -> Option<&Candidate> {
        self.chosen.and_then(|i| self.arcs.get(i))
    }
}

/// Tick input. The fixed calibration, unmodified ranges and per-exposure
/// gravity are sufficient to register points in the local body frame.
pub(crate) struct Input<'a> {
    pub limit: f64,
    pub mount: &'a Mount,
    pub samples: &'a [Sample],
    pub age_s: f64,
    pub front: Option<&'a Camera>,
    pub rear: Option<&'a Camera>,
    pub up: [f64; 3],
    pub scan_up: Option<[f64; 3]>,
    pub depth_age_ms: u64,
    pub encoders: (f64, f64),
    pub yaw_dps: f64,
}

impl Input<'_> {
    pub(crate) fn has_coverage(&self, reversing: bool) -> bool {
        (0.0..=MAX_SCAN_AGE_S).contains(&self.age_s)
            && self.depth_age_ms < 100
            && self.front.is_some()
            && self.rear.is_some()
            && (0.95..=1.05).contains(&self.up.iter().map(|x| x * x).sum::<f64>())
            && complete_scan(self, reversing)
    }
}

pub(crate) struct Guidance {
    pub target: Point,
    pub remaining_m: f64,
    pub memory: Vec<Point>,
}

#[derive(Default, Debug, Clone)]
pub struct Steering {
    following: bool,
    motion: VecDeque<Motion>,
    // Keep recent low obstacles after they leave the narrow depth frustum.
    depth: VecDeque<Vec<Point>>,
    plan: Arc<Plan>,
    reverse_m: Option<f64>,
    cleared: bool,
    stopped: usize,
}

impl Steering {
    /// Update odometry at 50 Hz. Replan on depth exposures (10 Hz).
    pub(crate) fn update(&mut self, input: Input<'_>) -> Arc<Plan> {
        self.set_following(false);
        let (limit, up) = (input.limit, input.up);
        self.step(input, |this, points| this.cruise(points, limit, up))
    }

    /// Register each new exposure once. Guidance can add remembered hazards
    /// and rank safe arcs, but cannot bypass coverage or clearance tests.
    pub(crate) fn follow(
        &mut self,
        input: Input<'_>,
        guide: impl FnOnce(&[Point]) -> Option<Guidance>,
    ) -> Arc<Plan> {
        self.set_following(true);
        let limit = input.limit;
        self.step(input, |this, points| {
            let Some(g) = guide(&this.depth[0]) else {
                return Plan::default();
            };
            let prev = this.plan.selected().map_or(0., |a| a.bend);
            let mut combined = points.to_vec();
            combined.extend(g.memory);
            track(&combined, prev, limit, g.target, g.remaining_m)
        })
    }

    // Preserve sensor history across a controller change, but never replay
    // the previous mode's wheel command between exposures.
    fn set_following(&mut self, following: bool) {
        if self.following != following {
            self.following = following;
            self.plan = Arc::default();
            self.reverse_m = None;
            self.stopped = 0;
            self.cleared = false;
        }
    }

    fn step(
        &mut self,
        input: Input<'_>,
        decide: impl FnOnce(&mut Self, &[Point]) -> Plan,
    ) -> Arc<Plan> {
        let v = (input.encoders.0 + input.encoders.1) * 0.5;
        let yaw = input.yaw_dps.to_radians() * FIXED_STEP_S;
        if !v.is_finite() || !yaw.is_finite() {
            *self = Self::default();
            self.plan = Arc::new(Plan {
                action: Action::NoCoverage,
                ..Default::default()
            });
            return self.plan.clone();
        }
        let (s, c) = (yaw * 0.5).sin_cos();
        let delta = Motion {
            x: s * v * FIXED_STEP_S,
            y: c * v * FIXED_STEP_S,
            yaw,
        };
        self.motion.push_front(delta);
        self.motion.truncate(20);
        if let Some(back) = &mut self.reverse_m {
            *back -= v * FIXED_STEP_S;
        }
        for p in self.depth.iter_mut().flatten() {
            *p = delta.relative(*p);
        }
        let stop = |action| {
            Arc::new(Plan {
                action,
                ..Plan::default()
            })
        };
        if input.limit <= 0. || !input.limit.is_finite() {
            self.plan = stop(Action::Idle);
        } else if !input.has_coverage(self.reverse_m.is_some()) {
            self.plan = stop(Action::NoCoverage);
        } else if input.depth_age_ms == 0 {
            self.plan = self
                .plan(&input, decide)
                .map(Arc::new)
                .unwrap_or_else(|| stop(Action::NoCoverage));
        }
        // A reduced speed limit also takes effect between exposures.
        let (l, r) = self.plan.wheels;
        let speed = if self.plan.action == Action::Pivot {
            l.abs().max(r.abs())
        } else {
            ((l + r) * 0.5).abs()
        };
        if speed > input.limit + 1e-9 {
            self.plan = stop(Action::Idle);
        }
        self.plan.clone()
    }

    fn plan(
        &mut self,
        input: &Input<'_>,
        decide: impl FnOnce(&mut Self, &[Point]) -> Plan,
    ) -> Option<Plan> {
        let ticks = (input.age_s / FIXED_STEP_S).round() as usize;
        if ticks > self.motion.len() {
            return None;
        }
        let delta = self
            .motion
            .iter()
            .take(ticks)
            .rev()
            .copied()
            .fold(Motion::default(), Motion::then);
        let mut points = scan_points(input, delta);
        let mut extra = vec![];
        for camera in [input.front?, input.rear?] {
            depth_points(camera, input, &points, &mut extra)?;
        }
        self.depth.push_front(extra);
        self.depth.truncate(22);
        let laser_count = points.len();
        points.extend(self.depth.iter().flatten().copied());
        let mut plan = decide(self, &points);
        plan.depth_points = points.split_off(laser_count);
        Some(plan)
    }

    fn cruise(&mut self, points: &[Point], limit: f64, up: [f64; 3]) -> Plan {
        let reverse = self.reverse_m.is_some();
        if let Some(back) = self.reverse_m {
            // Wait until both walls have passed the nose. The independent
            // limit bounds reverse travel even in a long blind alley.
            self.cleared |= back >= 0.20
                && !points
                    .iter()
                    .any(|&[x, y]| x.abs() < 0.24 && (-0.10..=0.17).contains(&y));
            if self.cleared || back >= 1.20 {
                return Plan {
                    action: if self.cleared {
                        Action::Recovered
                    } else {
                        Action::ReverseLimit
                    },
                    ..Plan::default()
                };
            }
        }
        let prev = self.plan.selected().map_or(0., |a| a.bend);
        let plan = choose(points, reverse, prev, limit);
        if plan.chosen.is_some() {
            self.stopped = 0;
        } else if !reverse {
            self.stopped += 1;
            // Only retreat from a sustained three-sided blockage. Require
            // both side walls, then test the rear arc independently.
            let wall = |side: f64| {
                points
                    .iter()
                    .any(|&[x, y]| y.abs() < 0.085 && (0.08..0.24).contains(&(x * side)))
            };
            if self.stopped >= 4
                && wall(-1.)
                && wall(1.)
                && points
                    .iter()
                    .any(|&[x, y]| x.abs() < 0.05 && (0.0..0.30).contains(&y))
                && up[1].abs() < 0.05
            {
                self.reverse_m = Some(0.);
            }
        }
        plan
    }
}

// Fail closed immediately, including delayed sweeps delivered between
// depth exposures while the preceding steering command is still active.
fn complete_scan(input: &Input<'_>, reversing: bool) -> bool {
    let mut seen = [false; 360];
    for &sample in input.samples {
        let bearing_deg = match input.mount.classify(sample) {
            RayKind::Hit { bearing_deg, .. } if sample.confidence > 0 => bearing_deg,
            // When descending a crest the rear laser can point over a
            // wall. Allow only explicitly sampled upward misses directly
            // behind forward travel, within the rear depth field of view.
            // Both shoulders and every forward degree still need hits.
            RayKind::Missing if sample.range_mm == 0 && !reversing => {
                let bearing =
                    crate::comparison::bearing_deg(sample.angle_deg, input.mount.forward_deg);
                let (s, c) = bearing.to_radians().sin_cos();
                let Some([a, b, _]) = input.scan_up else {
                    return false;
                };
                let vertical = a * s + b * c;
                if bearing.abs() < 155. || !(0.1..=1.).contains(&vertical) {
                    return false;
                }
                bearing
            }
            _ => return false,
        };
        seen[bearing_deg.rem_euclid(360.) as usize % 360] = true;
    }
    seen.into_iter().all(|hit| hit)
}

fn scan_points(input: &Input<'_>, delta: Motion) -> Vec<Point> {
    let mut points = Vec::new();
    for &sample in input.samples {
        let RayKind::Hit {
            range_m,
            bearing_deg,
        } = input.mount.classify(sample)
        else {
            continue;
        };
        let (s, c) = bearing_deg.to_radians().sin_cos();
        let [x, y] = delta.relative([
            range_m * s + input.mount.right_offset_m,
            range_m * c + input.mount.forward_offset_m,
        ]);
        if x.abs() < 0.88 && y.abs() < 0.88 {
            points.push([x, y]);
        }
    }
    points
}

fn depth_points(
    camera: &Camera,
    input: &Input<'_>,
    laser: &[Point],
    extra: &mut Vec<Point>,
) -> Option<()> {
    let [a, b, c] = input.up;
    for (r, row) in camera.raw_mm.iter().enumerate() {
        for (col, &mm) in row.iter().enumerate() {
            let Some([x, y, z]) = camera.mount.point(col, r, mm) else {
                if r >= 6 {
                    return None;
                }
                continue;
            };
            let x = x * 0.001 + input.mount.right_offset_m;
            let y = y * 0.001 + input.mount.forward_offset_m;
            let height = a * x + b * y + c * z * 0.001;
            // A 40 mm change of support can be a traversable ramp. Keep
            // taller protrusions and significant negative returns. The
            // dense laser already models full-height walls more precisely.
            if y.abs() < 0.76
                && !(-0.060..=0.042).contains(&height)
                && !laser
                    .iter()
                    .any(|&[u, v]| (u - x).abs() < 0.025 && (v - y).abs() < 0.025)
            {
                extra.push([x, y]);
            }
        }
    }
    Some(())
}

// Cache conservative distances to the convex CAD outline on a 2 mm grid.
// A supporting edge gives a lower bound on separation, even at a corner.
// Subtract 1.5 mm for rounding to a grid cell. Beyond 260 mm from the
// axle even the farthest plug clears the scoring cap.
fn distance_table() -> &'static [f32] {
    static TABLE: OnceLock<Vec<f32>> = OnceLock::new();
    TABLE.get_or_init(|| {
        let edges: Vec<_> = chassis::footprint()
            .windows(2)
            .map(|p| {
                let [x, y] = p[0];
                let a = p[1][1] - y;
                let b = x - p[1][0];
                let n = a.hypot(b);
                (a / n, b / n, (a * x + b * y) / n)
            })
            .collect();
        (0..261 * 261)
            .map(|i| {
                let x = ((i % 261) as f64 - 130.) * 0.002;
                let y = ((i / 261) as f64 - 130.) * 0.002;
                (edges
                    .iter()
                    .map(|&(a, b, d)| a * x + b * y - d)
                    .fold(0., f64::max)
                    - 0.0015) as f32
            })
            .collect()
    })
}

fn gap(points: &[Point], [x, y]: Point, yaw: f64) -> f64 {
    let (s, c) = yaw.sin_cos();
    let table = distance_table();
    let mut min = MAX_GAP as f32;
    for &[u, v] in points {
        let (u, v) = (u - x, v - y);
        if u * u + v * v >= 0.26 * 0.26 {
            continue;
        }
        let i = ((u * c - v * s) * 500. + 130.5) as usize;
        let j = ((u * s + v * c) * 500. + 130.5) as usize;
        min = min.min(table[j * 261 + i]);
        if min < PAD as f32 {
            break;
        }
    }
    min.into()
}

fn choose(points: &[Point], reverse: bool, previous: f64, limit: f64) -> Plan {
    select(points, reverse, previous, limit, None)
}

fn track(points: &[Point], previous: f64, limit: f64, [x, y]: Point, remaining: f64) -> Plan {
    let angle = x.atan2(y);
    // Pure pursuit gives the bend of the circle through the lookahead.
    // For sharper turns, check the entire pivot (including lag allowance).
    let bend = 2. * x / (x * x + y * y).max(0.001);
    let forward_limit = limit.min(remaining * 2.1);
    let mut plan = select(
        points,
        false,
        previous,
        forward_limit,
        Some(bend.clamp(-5., 5.)),
    );
    let pivot =
        angle.abs() > 0.73 || (angle.abs() > 0.10 && (bend.abs() > 5. || plan.chosen.is_none()));
    if pivot {
        plan.chosen = None;
        let max_omega = (2. * limit / TRACK_WIDTH_M).min(1.5);
        let omega = (angle * 4.).clamp(-max_omega, max_omega);
        // At most 0.12 m from axle to hull. Adjacent samples are under
        // 2.5 mm apart even at the farthest corner.
        if (0..=12).all(|i| gap(points, [0., 0.], omega * f64::from(i) * 0.013) >= PAD + 0.004) {
            let wheel = omega * TRACK_WIDTH_M * 0.5;
            plan.wheels = (wheel, -wheel);
            plan.action = Action::Pivot;
        } else {
            plan.wheels = (0., 0.);
            plan.action = Action::Brake;
        }
    } else if plan.chosen.is_some() {
        plan.action = Action::Follow;
    }
    plan
}

fn select(points: &[Point], reverse: bool, previous: f64, limit: f64, target: Option<f64>) -> Plan {
    let mut arcs = Vec::with_capacity(BENDS.len());
    let mut best = f64::NEG_INFINITY;
    let mut chosen = None;
    let start = gap(points, [0., 0.], 0.);
    for bend in BENDS {
        let mut arc = Candidate {
            bend,
            reverse,
            distance_m: 0.,
            gap_m: start,
            blocked: false,
        };
        // Distance-weighted clearance saturates in open space so steering
        // into a wide side room cannot outweigh a usable forward opening.
        let mut room = 0.;
        // The furthest hull point moves at most this far from its nearest
        // sample. Include this between-sample allowance in the 25 mm gate.
        let required = PAD + STEP * 0.5 * (1. + 0.121 * bend.abs());
        for i in 1..=(LOOKAHEAD / STEP) as usize {
            let d = i as f64 * STEP;
            let (xy, yaw) = arc.at(d);
            let clearance = gap(points, xy, yaw);
            // Add up to 10 mm of heading uncertainty farther out.
            if clearance < required + (d * 0.048).min(0.010) || start < required {
                arc.blocked = true;
                break;
            }
            room += clearance.clamp(0.032, 0.058);
            arc.distance_m = d;
            arc.gap_m = arc.gap_m.min(clearance);
        }
        let d = arc.distance_m;
        if d >= 0.080 {
            // Reward clear travel, forward progress and bottleneck width.
            // Break near ties toward straighter, smoother commands.
            let merit = if let Some(want) = target {
                // Match the desired turn on the safe prefix. Don't turn away
                // from a near goal just because there is a wall *beyond* it.
                -(bend - want).abs() * 0.18 - (bend - previous).abs() * 0.008
                    + d.min(0.30)
                    + arc.gap_m.min(0.070)
            } else {
                0.57 * d + 0.43 * arc.at(d).0[1].abs() + 0.012 * room + 3.0 * arc.gap_m.min(0.052)
                    - 0.005 * bend.abs()
                    - 0.006 * (previous - bend).abs()
            };
            if merit > best {
                best = merit;
                chosen = Some(arcs.len());
            }
        }
        arcs.push(arc);
    }
    let mut plan = Plan {
        arcs,
        chosen,
        action: Action::Brake,
        ..Plan::default()
    };
    if let Some(path) = plan.selected() {
        // Allow time to replan and brake, reduce speed near walls and
        // bound both yaw rate and the faster outside wheel.
        let speed = limit
            .min(0.162 + 2.2 * (path.gap_m - PAD))
            .min((path.distance_m - 0.065) * 1.4)
            .min(1.35 / path.bend.abs())
            .min(0.48 / (1. + path.bend.abs() * TRACK_WIDTH_M / 2.));
        let speed = if reverse { -speed.min(0.18) } else { speed };
        let diff = speed * path.bend * TRACK_WIDTH_M / 2.;
        plan.wheels = (speed + diff, speed - diff);
        plan.action = if reverse {
            Action::BackOut
        } else {
            Action::Forward
        };
    }
    plan
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        depth::{Capture, Fixture, Lane},
        occupancy::Pose,
        patrol::DynamicRoom,
        rig::SensorRig,
    };

    #[test]
    fn steering_checks_the_rotated_tyres_and_preserves_braking_space() {
        // A corner sweeps through a point that clears the straight outline.
        let post = [[0.125, 0.]];
        assert!(gap(&post, [0.; 2], 0.) > PAD);
        assert!(gap(&post, [0.; 2], std::f64::consts::FRAC_PI_4) < PAD);
        let open = choose(&[], false, 0., 0.48);
        let offset = choose(&[[0.15, 0.245]], false, 0., 0.48);
        assert!(!offset.arcs[0].blocked);
        assert!(offset.arcs.iter().any(|p| p.bend > 2. && p.blocked));
        assert!(offset.selected().unwrap().gap_m >= PAD);
        assert!(offset.wheels.0 + offset.wheels.1 < open.wheels.0 + open.wheels.1);
        for reverse in [false, true] {
            let y = if reverse { -0.16 } else { 0.16 };
            let blocked = choose(&[[0., y]], reverse, 0., 0.48);
            assert!(blocked.chosen.is_none());
            assert_eq!(blocked.wheels, (0., 0.));
        }
    }

    #[test]
    fn steering_fails_closed_on_partial_stale_or_absent_sensors() {
        let room = DynamicRoom::test_lane(Lane {
            front: Fixture::Clear,
            rear: Fixture::Clear,
            opening_mm: 800,
        });
        let mount = SensorRig::Centered.lidar();
        let pose = Pose::default();
        let scans = room.simulate_scan(pose, &mount);
        let capture = Capture::new(&room, pose, &mount, 0);
        let input = || Input {
            limit: 0.3,
            mount: &mount,
            samples: &scans,
            age_s: 0.,
            front: Some(&capture.front),
            rear: capture.rear.as_ref(),
            up: capture.attitude.up_body,
            scan_up: Some(capture.attitude.up_body),
            depth_age_ms: 0,
            encoders: (0., 0.),
            yaw_dps: 0.,
        };
        let mut steering = Steering {
            reverse_m: Some(0.15),
            stopped: 4,
            ..Default::default()
        };
        let behind = |_: &[Point]| {
            Some(Guidance {
                target: [0., -1.],
                remaining_m: 1.,
                memory: vec![],
            })
        };
        let pivot = steering.follow(
            Input {
                limit: 0.06,
                ..input()
            },
            behind,
        );
        assert_eq!(pivot.action, Action::Pivot);
        assert!(pivot.wheels.0.abs() <= 0.06 + 1e-9);
        assert!(steering.reverse_m.is_none());
        assert_eq!(steering.stopped, 0);
        let limited = steering.follow(
            Input {
                limit: 0.02,
                depth_age_ms: 20,
                ..input()
            },
            behind,
        );
        assert_eq!(limited.wheels, (0., 0.));
        let mut bad = capture.front;
        bad.raw_mm[7][0] = 4000;
        // A rear ray pointed into the sky is irrelevant for a forward
        // descent only when its *own* exposure confirms that orientation.
        let mut sky = scans.clone();
        let back = sky
            .iter_mut()
            .find(|s| (s.angle_deg - 270.).abs() < 1.)
            .unwrap();
        back.range_mm = 0;
        back.confidence = 0;
        let tilted = Input {
            samples: &sky,
            scan_up: Some([0., -0.342, 0.940]),
            ..input()
        };
        assert!(complete_scan(&tilted, false));
        assert!(!complete_scan(&tilted, true));
        assert!(!complete_scan(
            &Input {
                scan_up: None,
                ..tilted
            },
            false
        ));
        let mut weak = scans.clone();
        weak[50].confidence = 0;
        for fault in [
            Input {
                samples: &sky,
                ..input()
            },
            Input {
                samples: &scans[4..],
                depth_age_ms: 20,
                ..input()
            },
            Input {
                samples: &weak,
                ..input()
            },
            Input {
                age_s: 0.36,
                ..input()
            },
            Input {
                rear: None,
                ..input()
            },
            Input {
                front: Some(&bad),
                ..input()
            },
            Input {
                depth_age_ms: 100,
                ..input()
            },
            Input {
                up: [0.; 3],
                ..input()
            },
        ] {
            assert_eq!(steering.update(input()).action, Action::Forward);
            let stopped = steering.update(fault);
            assert_eq!(stopped.action, Action::NoCoverage);
            assert_eq!(stopped.wheels, (0., 0.));
        }
    }

    #[test]
    fn low_box_changes_the_plan_without_changing_lidar() {
        let mount = SensorRig::Centered.lidar();
        let pose = Pose {
            x_m: -0.10,
            y_m: -0.12,
            heading_deg: 0.,
        };
        let run = |front| {
            let room = DynamicRoom::test_lane(Lane {
                front,
                rear: Fixture::Clear,
                opening_mm: 800,
            });
            let scan = room.simulate_scan(pose, &mount);
            let f = Capture::new(&room, pose, &mount, 0);
            let result = Steering::default().update(Input {
                limit: 0.3,
                mount: &mount,
                samples: &scan,
                age_s: 0.,
                front: Some(&f.front),
                rear: f.rear.as_ref(),
                up: f.attitude.up_body,
                scan_up: Some(f.attitude.up_body),
                depth_age_ms: 0,
                encoders: (0., 0.),
                yaw_dps: 0.,
            });
            (scan, result)
        };
        let (a, clear) = run(Fixture::Clear);
        let (b, obstacle) = run(Fixture::LowBox);
        assert_eq!(a, b);
        assert_eq!(clear.selected().unwrap().bend, 0.);
        assert!(obstacle.arcs[0].blocked);
        assert!(!obstacle.depth_points.is_empty());
        assert!(obstacle.selected().unwrap().bend < 0.);
    }
}
