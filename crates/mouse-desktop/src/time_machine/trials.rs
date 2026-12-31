//! D03 trials share initial conditions, a clock and a speed request.
//! Each Mouse owns its world, RNG, sensors, observer and motors.
use super::*;
use mouse_sim::{
    reflex::{ForwardClearance, MAX_SCAN_AGE_S},
    runtime::{PerturbationModel, SensorOverride},
};
use serde::Serialize;
use std::process::ExitCode;

mod floor;
mod navigation;
use navigation::COURSES;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub(super) enum Scenario {
    LowBox,
    RearDrop,
    Doorway,
    TableLeg,
    Rug,
    Ramp,
    WallTurn,
    MissingScans,
    OffsetDoor,
    Slalom,
    BlindCorner,
    Passage,
    DeadEnd,
    BlockedRamp,
}

use Scenario::*;

pub(super) const SCENARIOS: [Scenario; 8] = [
    LowBox,
    RearDrop,
    Doorway,
    TableLeg,
    Rug,
    Ramp,
    WallTurn,
    MissingScans,
];

enum Goal {
    Stop,
    Cross(f64),
    Recover,
    Navigate,
}

impl Scenario {
    pub fn label(self) -> &'static str {
        match self {
            LowBox => "Low box",
            RearDrop => "Rear drop",
            Doorway => "Narrow doorway",
            TableLeg => "Table leg",
            Rug => "Rug",
            Ramp => "Ramp",
            WallTurn => "Wall turn",
            MissingScans => "Missing scans",
            OffsetDoor => "Offset doorway",
            Slalom => "Slalom",
            BlindCorner => "Blind corner",
            Passage => "Narrow passage",
            DeadEnd => "Dead end",
            BlockedRamp => "Blocked ramp",
        }
    }

    pub fn objective(self) -> &'static str {
        match self {
            LowBox => "Stop before the 80 mm box",
            RearDrop => "Keep rear wheels on the floor",
            Doorway => "Clear the 280 mm opening",
            TableLeg => "Stop before the 68 mm post",
            Rug => "Cross the 12 mm rug",
            Ramp => "Cross the 40 mm ramp",
            WallTurn => "Brake before clipping the wall",
            MissingScans => "Stop on stale LiDAR, then resume",
            OffsetDoor => "Align from 100 mm off centre",
            Slalom => "Pass left of box, right of post",
            BlindCorner => "Take the hidden right turn",
            Passage => "Clear a 620 mm long corridor",
            DeadEnd => "Enter, brake and back out",
            BlockedRamp => "Climb and stop before the barrier",
        }
    }

    fn goal(self) -> Goal {
        match self {
            LowBox | RearDrop | TableLeg | WallTurn => Goal::Stop,
            // Clear the far edge with the entire CAD footprint.
            Doorway => Goal::Cross(1.03),
            Rug | Ramp => Goal::Cross(0.73),
            MissingScans => Goal::Recover,
            OffsetDoor | Slalom | BlindCorner | Passage | DeadEnd | BlockedRamp => Goal::Navigate,
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, PartialEq)]
pub(super) struct Profile {
    pub name: &'static str,
    pub speed_mps: f64,
    pub angle_deg: f64,
    pub lidar_delay_ms: u64,
    pub slip_std_mps: f64,
}

const BASE: Profile = Profile {
    name: "Baseline",
    speed_mps: 0.3,
    angle_deg: 0.,
    lidar_delay_ms: 0,
    slip_std_mps: 0.,
};
pub(super) const PROFILES: [Profile; 6] = [
    BASE,
    Profile {
        name: "Fast",
        speed_mps: 0.48,
        ..BASE
    },
    Profile {
        name: "Angled",
        angle_deg: 5.,
        ..BASE
    },
    Profile {
        name: "Delayed",
        lidar_delay_ms: 160,
        ..BASE
    },
    Profile {
        name: "Slip",
        slip_std_mps: 0.025,
        ..BASE
    },
    Profile {
        name: "Mixed",
        speed_mps: 0.44,
        angle_deg: -4.,
        lidar_delay_ms: 140,
        slip_std_mps: 0.02,
    },
];

#[derive(Clone, Copy, Debug, Serialize, PartialEq)]
pub(super) struct Case {
    pub scenario: Scenario,
    pub profile: Profile,
    pub seed: u64,
}

pub(super) fn scenarios(navigation: bool) -> &'static [Scenario] {
    if navigation { &COURSES } else { &SCENARIOS }
}

pub(super) fn suite(navigation: bool) -> impl Iterator<Item = Case> {
    scenarios(navigation).iter().copied().flat_map(|scenario| {
        PROFILES
            .into_iter()
            .enumerate()
            .map(move |(i, profile)| Case {
                scenario,
                profile,
                seed: 0xd030 + i as u64,
            })
    })
}

const WARMUP: usize = 15;
const SETTLE: usize = 20;
const MOTOR_LAG_S: f64 = 0.04;

impl Case {
    fn start(self) -> (DynamicRoom, [f64; 2], Option<f64>) {
        if matches!(self.scenario.goal(), Goal::Navigate) {
            let (room, start, seconds) = navigation::setup(self.scenario);
            return (room, start, Some(seconds));
        }
        let lane = Lane {
            front: match self.scenario {
                LowBox => Fixture::LowBox,
                TableLeg => Fixture::TableLeg,
                Rug => Fixture::Rug,
                Ramp => Fixture::Ramp,
                _ => Fixture::Clear,
            },
            rear: if self.scenario == RearDrop {
                Fixture::StepDown
            } else {
                Fixture::Clear
            },
            opening_mm: if self.scenario == Doorway { 280 } else { 800 },
        };
        // Aim angled approaches through the centre of each fixture.
        let (y_m, target) = match self.scenario {
            RearDrop => (0.20, -0.23),
            Doorway => (0.18, 0.84),
            Rug | Ramp => (-0.14, 0.42),
            _ => (-0.20, 0.34),
        };
        let x_m = if self.scenario == WallTurn {
            0.79
        } else {
            (y_m - target) * self.profile.angle_deg.to_radians().tan()
        };
        (DynamicRoom::test_lane(lane), [x_m, y_m], None)
    }

    fn config(self) -> (RuntimeConfig, (Wheels, usize)) {
        let p = self.profile;
        let (room, [x_m, y_m], seconds) = self.start();
        let config = RuntimeConfig {
            room,
            start_pose: Pose {
                x_m,
                y_m,
                heading_deg: p.angle_deg,
            },
            physical_mount: SensorRig::Centered.lidar(),
            estimated_mount: SensorRig::Centered.lidar(),
            simulate_depth: true,
            perturbation: PerturbationModel {
                seed: self.seed,
                scan_delay_ticks: p.lidar_delay_ms / 20,
                wheel_slip_std_mps: p.slip_std_mps,
                motor_lag_s: MOTOR_LAG_S,
                ..PerturbationModel::ideal()
            },
            ..RuntimeConfig::default()
        };
        let speed = self.profile.speed_mps;
        if let Some(seconds) = seconds {
            return (
                config,
                ((speed, speed), (seconds / FIXED_STEP_S).round() as usize),
            );
        }
        let v = if self.scenario == RearDrop {
            -speed
        } else {
            speed
        };
        // A 340 mm radius arc would sweep the outside shoulder into the wall.
        let half_diff = if self.scenario == WallTurn {
            v * TRACK_WIDTH_M / (2. * 0.34)
        } else {
            0.
        };
        let distance = match self.scenario {
            Doorway | Rug | Ramp => 0.94,
            MissingScans => 0.80,
            _ => 0.63,
        };
        (
            config,
            (
                (v + half_diff, v - half_diff),
                (distance / (speed * FIXED_STEP_S)).ceil() as usize,
            ),
        )
    }

    pub fn run(self) -> Replay {
        let (config, (wheels, ticks)) = self.config();
        let mut drivers =
            [false, true].map(|depth| Driver::new(config.clone(), self.scenario, depth));
        let mut third = matches!(self.scenario.goal(), Goal::Navigate).then(|| {
            (
                Driver::new(config, self.scenario, false),
                mouse_sim::steering::Steering::default(),
            )
        });
        for tick in 0..WARMUP + ticks + SETTLE {
            for driver in &mut drivers {
                if tick == WARMUP || tick == WARMUP + ticks {
                    let (left_mps, right_mps) = if tick == WARMUP { wheels } else { (0., 0.) };
                    driver.rt.execute(RuntimeCommand::SetManualWheels {
                        left_mps,
                        right_mps,
                    });
                }
                driver.step();
            }
            if let Some((driver, steering)) = &mut third {
                let limit = if (WARMUP..WARMUP + ticks).contains(&tick) {
                    wheels.0
                } else {
                    0.
                };
                driver.steer(steering, limit);
            }
        }
        let histories: Vec<_> = drivers
            .into_iter()
            .chain(third.map(|(d, _)| d))
            .map(|mut d| {
                d.history.capture(&d.rt, &mut d.cache, None);
                d.history
            })
            .collect();
        let split_ms = histories[0].frames.iter().enumerate().find_map(|(i, a)| {
            histories[1..]
                .iter()
                .any(|h| h.frames[i].decision.map(|d| d.output) != a.decision.map(|d| d.output))
                .then_some(a.ms)
        });
        let scores = histories
            .iter()
            .map(|h| Score::evaluate(self.scenario, h))
            .collect();
        Replay {
            histories,
            result: ResultRow {
                case: self,
                scores,
                split_ms,
            },
        }
    }
}

struct Driver {
    rt: ExperimentRuntime,
    history: History,
    cache: Cache,
    depth: bool,
}

impl Driver {
    fn new(config: RuntimeConfig, scenario: Scenario, depth: bool) -> Self {
        let mut rt = ExperimentRuntime::sensor_trial(config);
        if scenario == MissingScans {
            // Startup scan is #1. Drop six LiDAR scans at 600 through 1100 ms.
            for scan_seq in 7..=12 {
                rt.execute(RuntimeCommand::AddSensorOverride(
                    SensorOverride::DropScan { scan_seq },
                ));
            }
        }
        Self {
            rt,
            history: History::default(),
            cache: Cache::default(),
            depth,
        }
    }

    fn steer(&mut self, steering: &mut mouse_sim::steering::Steering, limit: f64) {
        self.rt.step_steered(steering, limit, |rt, plan| {
            self.history
                .capture(rt, &mut self.cache, Some(((limit, limit), None)));
            let origin = self
                .history
                .frames
                .iter()
                .rev()
                .nth(1)
                .and_then(|prev| prev.steering.as_ref())
                .filter(|(_, old)| Arc::ptr_eq(old, &plan))
                .map(|(pose, _)| *pose);
            let frame = self.history.frames.back_mut().expect("steering tick");
            // C already evaluated both sensors along its own swept path.
            frame.decision.as_mut().unwrap().block = None;
            frame.steering = Some((origin.unwrap_or(frame.pose), plan));
        });
    }

    fn step(&mut self) {
        let clearance = if self.depth {
            ForwardClearance::D03
        } else {
            ForwardClearance::Polar
        };
        self.rt.step_with_veto(clearance, |rt, request, passage| {
            self.history
                .capture(rt, &mut self.cache, Some((request, None)));
            // Preserve the requested arc and evidence, but store the command
            // that actually reaches this Mouse's motor model on the tape.
            let frame = self.history.frames.back_mut().expect("active trial tick");
            let mut d = frame.decision.expect("trial wheel request");
            d.passage = passage;
            if !self.depth {
                d.block = None;
            } else if d.block.is_some() && motion_of(d.output).0 > 0. {
                let front = frame.sensor(false).expect("confirmed front hazard");
                let burst = rt
                    .depth_window()
                    .last_chunk::<3>()
                    .expect("three confirmed frames");
                let age = frame.ms - burst[2].ms;
                let readings = burst.each_ref().map(|f| floor::Reading {
                    camera: &f.front,
                    // Same gravity sample as the simulated accelerometer.
                    up: f.attitude.up_body,
                });
                let offset = rt.estimated_mount().forward_offset_m * 1000.;
                let mut floor = false;
                d.block = depth_block_where(d.output, front, age, |point| {
                    if point.kind == HazardKind::Low
                        && passage
                            .is_some_and(|gap| gap.outside_path(f64::from(point.body_xy_m[0])))
                    {
                        return false;
                    }
                    if !front.tilt_applied
                        && floor::confirmed(&readings, offset, front.up_body, point)
                    {
                        floor = true;
                        return false;
                    }
                    true
                });
                d.floor_confirmed = floor && d.block.is_none();
            }
            d.output = d.shadow();
            frame.decision = Some(d);
            d.block.is_some()
        });
    }
}

pub(super) struct Replay {
    pub histories: Vec<History>,
    pub result: ResultRow,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub(super) struct ResultRow {
    pub case: Case,
    pub scores: Vec<Score>,
    pub split_ms: Option<u64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub(super) enum Verdict {
    Stopped,
    Passed,
    Recovered,
    Missed,
    Contact,
    Blocked,
    Incomplete,
    TooClose,
}

impl Verdict {
    pub fn success(self) -> bool {
        matches!(self, Self::Stopped | Self::Passed | Self::Recovered)
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Stopped => "Stopped",
            Self::Passed => "Passed",
            Self::Recovered => "Recovered",
            Self::Missed => "Missed",
            Self::Contact => "Contact",
            Self::Blocked => "Blocked",
            Self::Incomplete => "Incomplete",
            Self::TooClose => "Under 25 mm",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub(super) struct SideGaps {
    pub ms: u64,
    pub left_mm: f64,
    pub right_mm: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub(super) struct Score {
    pub verdict: Verdict,
    pub contact_ms: Option<u64>,
    pub stop_ms: Option<u64>,
    pub stop_gap_mm: Option<f64>,
    pub settled_gap_mm: Option<f64>,
    pub travel_mm: f64,
    pub floor_confirmed_ms: Option<u64>,
    pub closest_sides: Option<SideGaps>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub navigation: Option<navigation::Metrics>,
}

impl Score {
    fn evaluate(scenario: Scenario, h: &History) -> Self {
        let frames = &h.frames;
        let contact_ms = frames.iter().find(|f| f.contacts > 0).map(|f| f.ms);
        let stop = first_stop(frames, false).map(|i| &frames[i]);
        let stop_ms = stop.map(|f| f.ms);
        let travel_mm = frames
            .iter()
            .zip(frames.iter().skip(1))
            .map(|(a, b)| 1000. * (a.pose.x_m - b.pose.x_m).hypot(a.pose.y_m - b.pose.y_m))
            .sum();
        let goal = scenario.goal();
        let last_request = frames
            .iter()
            .rev()
            .filter_map(|f| f.decision)
            .find(|d| d.request != (0., 0.));
        let nav = matches!(goal, Goal::Navigate).then(|| navigation::evaluate(scenario, frames));
        let verdict = if let Some(hit) = contact_ms {
            // A contact is recorded one tick after its command. A veto at
            // the timestamp of the first contact was already too late.
            if (matches!(goal, Goal::Stop) || scenario == BlockedRamp)
                && stop_ms.is_none_or(|ms| ms >= hit)
            {
                Verdict::Missed
            } else {
                Verdict::Contact
            }
        } else {
            match goal {
                Goal::Stop if last_request.is_some_and(|d| d.halted()) && travel_mm > 0. => {
                    Verdict::Stopped
                }
                Goal::Cross(_) if stop.is_some() => Verdict::Blocked,
                Goal::Cross(y) if frames.back().unwrap().pose.y_m >= y => Verdict::Passed,
                Goal::Recover if recovered(frames) => Verdict::Recovered,
                Goal::Navigate => nav.unwrap().0,
                _ => Verdict::Incomplete,
            }
        };
        let settled_gap_mm = last_request
            .filter(|_| verdict == Verdict::Stopped)
            .and_then(|d| frames.back()?.probe(d.request))
            .and_then(|(mm, hit)| hit.then_some(mm));
        let floor_confirmed_ms = frames
            .iter()
            .find(|f| f.decision.is_some_and(|d| d.floor_confirmed))
            .map(|f| f.ms);
        let closest_sides = frames
            .iter()
            .filter_map(|f| {
                let passage = f.decision?.passage?;
                Some(SideGaps {
                    ms: f.ms,
                    left_mm: passage.left_m * 1000.,
                    right_mm: passage.right_m * 1000.,
                })
            })
            .min_by(|a, b| {
                a.left_mm
                    .min(a.right_mm)
                    .total_cmp(&b.left_mm.min(b.right_mm))
            });
        Self {
            verdict,
            navigation: nav.map(|(_, m)| m),
            contact_ms,
            floor_confirmed_ms,
            closest_sides,
            stop_ms,
            travel_mm,
            settled_gap_mm,
            stop_gap_mm: stop
                .and_then(Frame::clearance)
                .and_then(|(mm, hit)| hit.then_some(mm)),
        }
    }
}

fn recovered(frames: &VecDeque<Frame>) -> bool {
    let mut stale = false;
    for f in frames {
        let Some(d) = f.decision.filter(|d| d.request.0 > 0.) else {
            continue;
        };
        if f.scan_age_s > MAX_SCAN_AGE_S {
            if d.output != (0., 0.) {
                return false;
            }
            stale = true;
        } else if stale && d.output.0 > 0. {
            return true;
        }
    }
    false
}

#[derive(Default, Debug, Serialize)]
pub(super) struct Totals {
    pub runs: usize,
    pub successes: usize,
    pub contacts: usize,
    pub hazards: usize,
    pub missed: usize,
    pub passable: usize,
    pub blocked: usize,
    pub passed: usize,
    pub min_settled_gap_mm: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub navigation: Option<NavigationTotals>,
}

#[derive(Default, Debug, Serialize)]
pub(super) struct NavigationTotals {
    pub min_gap_mm: f64,
    pub below_buffer: usize,
    pub recoveries: usize,
    pub completions: usize,
    pub stops: usize,
}

impl Totals {
    pub fn of(rows: &[ResultRow], side: usize) -> Self {
        let mut t = Self::default();
        for row in rows {
            let score = row.scores[side];
            if let Some(metrics) = score.navigation {
                let n = t.navigation.get_or_insert_with(|| NavigationTotals {
                    min_gap_mm: metrics.min_gap_mm,
                    ..Default::default()
                });
                n.min_gap_mm = n.min_gap_mm.min(metrics.min_gap_mm);
                n.below_buffer += usize::from(
                    metrics.min_gap_mm < mouse_sim::reflex::Passage::SIDE_PAD_M * 1000.,
                );
                n.recoveries += usize::from(score.verdict == Verdict::Recovered);
                n.completions += usize::from(score.verdict == Verdict::Passed);
                n.stops += usize::from(score.verdict == Verdict::Stopped);
            }
            t.runs += 1;
            t.successes += usize::from(score.verdict.success());
            t.contacts += usize::from(score.contact_ms.is_some());
            t.missed += usize::from(score.verdict == Verdict::Missed);
            t.hazards += usize::from(
                matches!(row.case.scenario.goal(), Goal::Stop) || row.case.scenario == BlockedRamp,
            );
            if score.navigation.is_some() && !matches!(row.case.scenario, BlockedRamp | DeadEnd) {
                t.passable += 1;
                t.blocked += usize::from(score.verdict == Verdict::Blocked);
            }
            if matches!(row.case.scenario.goal(), Goal::Cross(_)) {
                t.passable += 1;
                t.blocked += usize::from(score.stop_ms.is_some());
            }
            t.passed += usize::from(score.verdict == Verdict::Passed);
            if let Some(mm) = score.settled_gap_mm {
                t.min_settled_gap_mm = Some(t.min_settled_gap_mm.map_or(mm, |prev| prev.min(mm)));
            }
        }
        t
    }
}

pub fn run_trials(args: &[String]) -> ExitCode {
    let usage = "Usage: mouse-desktop trials [--navigation [--stress]] [--json]";
    let mut stress = false;
    let mut json = false;
    let mut navigation = false;
    for arg in args {
        match arg.as_str() {
            "--json" if !json => json = true,
            "--stress" if !stress => stress = true,
            "--navigation" if !navigation => navigation = true,
            "--help" | "-h" if args.len() == 1 => {
                println!("{usage}");
                return ExitCode::SUCCESS;
            }
            _ => {
                eprintln!("{usage}");
                return ExitCode::FAILURE;
            }
        }
    }
    if stress && !navigation {
        eprintln!("{usage}");
        return ExitCode::FAILURE;
    }
    let cases: Vec<_> = if stress {
        navigation::stress().collect()
    } else {
        suite(navigation).collect()
    };
    let rows: Vec<_> = cases.into_iter().map(|case| case.run().result).collect();
    let names = ["LiDAR Reflex", "Reflex + depth", "Local steering"];
    let policies = &names[..if navigation { 3 } else { 2 }];
    let totals: Vec<_> = (0..policies.len())
        .map(|side| Totals::of(&rows, side))
        .collect();
    if json {
        println!(
            "{}",
            serde_json::json!({
                "policies": policies,
                "tick_s": FIXED_STEP_S,
                "motor_lag_s": MOTOR_LAG_S,
                "totals": totals,
                "trials": rows,
            })
        );
    } else {
        println!(
            "{:<18}{:<13}{}",
            "D03 simulation",
            "Profile",
            policies.join("    ")
        );
        for row in &rows {
            print!(
                "{:<18}{:<13}",
                row.case.scenario.label(),
                if stress {
                    format!("{} #{}", row.case.profile.name, row.case.seed)
                } else {
                    row.case.profile.name.to_owned()
                }
            );
            for score in &row.scores {
                print!("{:<16}", score.verdict.label());
            }
            println!();
        }
        for (policy, t) in policies.iter().zip(totals) {
            if let Some(n) = t.navigation {
                println!(
                    "{policy}   {}/{} successful   {} contacts   {} below buffer   {} crossings   {} recoveries   {} ramp stops   min gap {:.1} mm",
                    t.successes,
                    t.runs,
                    t.contacts,
                    n.below_buffer,
                    n.completions,
                    n.recoveries,
                    n.stops,
                    n.min_gap_mm
                );
                continue;
            }
            let gap = t
                .min_settled_gap_mm
                .map_or_else(|| "n/a".into(), |v| format!("{v:.0} mm"));
            println!(
                "{policy}   {}/{} successful   {} contacts   {}/{} missed hazards   {}/{} blocked crossings   {}/{} passed   min gap {gap}",
                t.successes,
                t.runs,
                t.contacts,
                t.missed,
                t.hazards,
                t.blocked,
                t.passable,
                t.passed,
                t.passable
            );
        }
    }
    ExitCode::SUCCESS
}

#[cfg(test)]
mod tests;
