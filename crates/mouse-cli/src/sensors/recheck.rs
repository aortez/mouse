//! A controlled comparison of fixed and observation-driven parked poses.
//! All branches replay the same ambiguous history. No robot connection.
use super::simulation;
use mouse_brain::{
    Config, Pose, Run, Source,
    terrain::{
        BURST,
        tracks::{Report, Tracker},
    },
};
use mouse_sim::{
    landmarks::{MapPose, Point},
    runtime::SimRng,
    spatial_memory::{
        Evidence, RETIRE_WINDOWS, State,
        recheck::{Search, projected_zones},
        sensor_origin,
    },
    terrain::{Course, Scene, Surface, render},
    tof::{Grid, Mount},
};
use serde::Serialize;
use serde_json::json;

fn initial() -> (Grid, Grid) {
    // Five-zone patch followed by floor below and ambiguous upper returns.
    // A repeatable fixture, independent of the hidden test worlds.
    let mut ambiguous = [[4000; 8]; 8];
    ambiguous[4][3] = 1200;
    ambiguous[5].fill(405);
    ambiguous[6].fill(295);
    ambiguous[7].fill(225);
    let mut face = ambiguous;
    face[4][2..=3].fill(320);
    face[5][2..=4].fill(305);
    (face, ambiguous)
}

struct Observer {
    run: Run,
    tracker: Tracker,
    seq: u64,
}
impl Observer {
    fn new() -> Result<Self, String> {
        let run = Run::open(Source::Simulation, Config::default()).map_err(|e| e.to_string())?;
        let tracker = Tracker::new(run.point(), simulation::alignment()?);
        let mut observer = Self {
            run,
            tracker,
            seq: 0,
        };
        let (face, ambiguous) = initial();
        observer.read(0, MapPose::default(), [face; BURST])?;
        observer.read(12000, MapPose::default(), [ambiguous; BURST])?;
        Ok(observer)
    }
    fn read(&mut self, at: u64, pose: MapPose, frames: [Grid; BURST]) -> Result<Report, String> {
        let pose = Pose {
            x_m: pose.position.x_m,
            y_m: pose.position.y_m,
            heading_deg: pose.heading_deg,
        };
        simulation::station(&mut self.run, &mut self.seq, at, pose, frames, |run| {
            self.tracker
                .advance(run.point())
                .map(|_| ())
                .map_err(|e| e.to_string())
        })?;
        self.tracker
            .report(self.run.point())
            .map_err(|e| e.to_string())
    }
    fn advise(&self, poses: &[MapPose]) -> Result<Search, String> {
        self.tracker
            .recheck_views(self.run.point(), 1, poses)
            .map_err(|e| e.to_string())
    }
}

#[derive(Clone, Copy, Serialize)]
#[serde(rename_all = "snake_case")]
enum World {
    RemovedCarpet,
    RemovedWood,
    Present,
    Blackout,
}

fn samples(
    world: World,
    pose: MapPose,
    rng: &mut SimRng,
) -> Result<[[Grid; BURST]; RETIRE_WINDOWS], String> {
    let course = match world {
        World::RemovedCarpet => Course::Carpet,
        World::RemovedWood => Course::Hardwood,
        World::Present => Course::Box,
        World::Blackout => return Ok([[[[4000; 8]; 8]; BURST]; RETIRE_WINDOWS]),
    };
    let scene = Scene::new(course, 1, 0)?;
    let m = Mount::MOUSE;
    let origin = sensor_origin(pose, m);
    let from = [origin.x_m * 1000., origin.y_m * 1000., m.height_mm];
    let (s, c) = pose.heading_deg.to_radians().sin_cos();
    let truth = std::array::from_fn(|row| {
        std::array::from_fn(|col| {
            let [x, y, z] = m.ray(col, row);
            scene.trace(from, [c * x + s * y, c * y - s * x, z])
        })
    });
    Ok(std::array::from_fn(|_| {
        std::array::from_fn(|_| {
            let mut frame = render(&truth, rng);
            // Unreliable grazing floor returns: no range or a long mixed return.
            // True box hits survive. This corruption applies equally at every pose.
            for (col, cell) in frame[4].iter_mut().enumerate() {
                if truth[4][col].is_some_and(|h| h.surface != Surface::Box) {
                    *cell = if col % 2 == 0 { 4000 } else { 1200 };
                }
            }
            frame
        })
    }))
}

#[derive(Serialize)]
struct Look {
    pose: MapPose,
    windows: Vec<Report>,
    first_grid: Grid,
}

impl Look {
    fn last(&self) -> &mouse_brain::terrain::tracks::Obstacle {
        &self.windows[RETIRE_WINDOWS - 1].tracks[0]
    }
    fn unresolved(&self) -> bool {
        self.last().state != State::Retired && self.last().hits == 1
    }
}

fn look(
    observer: &mut Observer,
    world: World,
    pose: MapPose,
    at: u64,
    rng: &mut SimRng,
) -> Result<Look, String> {
    let bursts = samples(world, pose, rng)?;
    let mut windows = vec![];
    for (i, frames) in bursts.into_iter().enumerate() {
        let report = observer.read(at + 600 * i as u64, pose, frames)?;
        if report.window.is_none_or(|w| w.cursor != report.cursor)
            || report.tracks.first().is_none_or(|t| t.id != 1)
        {
            return Err(format!(
                "missing simulated decision at window {i}: {:?}",
                report.unavailable
            ));
        }
        windows.push(report);
    }
    Ok(Look {
        pose,
        windows,
        first_grid: bursts[0][0],
    })
}

#[derive(Serialize)]
struct Trial {
    seed: u64,
    first: Look,
    retry_deg: Option<f64>,
    second: Option<Look>,
}

#[derive(Clone, Copy, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
enum Action {
    Wait,
    Turn,
    Straight,
    Selected,
}

fn trial(
    world: World,
    action: Action,
    target: MapPose,
    seed: u64,
    nominal: bool,
) -> Result<Trial, String> {
    // Draw identical noise streams for all policies. We know the realized
    // stationary pose. This tests placement error, not registration drift.
    let mut rng = SimRng::new(seed);
    let mut offset = || rng.next_f64() - 0.5;
    let actual = MapPose {
        position: target.world(offset() * 0.01, offset() * 0.01),
        heading_deg: target.heading_deg + offset() * 2.,
    };
    let pose = if nominal || action == Action::Wait {
        target
    } else {
        actual
    };
    let mut observer = Observer::new()?;
    let first = look(&mut observer, world, pose, 14000, &mut rng)?;
    let mut retry_deg = None;
    // Each policy gets three more windows if unresolved. Keep the pose
    // when removal votes are in flight or depth has dropped out.
    let second = if first.unresolved() {
        if action == Action::Selected && first.last().evidence == Evidence::Inconclusive {
            let yaw: Vec<_> = (-12..=12)
                .map(|h| MapPose {
                    heading_deg: pose.heading_deg + f64::from(h) * 0.5,
                    ..pose
                })
                .collect();
            retry_deg = observer.advise(&yaw)?.selected.map(|v| v.turn_deg);
        }
        let scatter = if nominal {
            0.
        } else {
            (rng.next_f64() - 0.5) * 2.
        };
        let follow = match retry_deg {
            Some(turn) => MapPose {
                heading_deg: pose.heading_deg + turn + scatter,
                ..pose
            },
            None => pose,
        };
        let at = if retry_deg.is_some() { 18000 } else { 15800 };
        Some(look(&mut observer, world, follow, at, &mut rng)?)
    } else {
        None
    };
    Ok(Trial {
        seed,
        first,
        retry_deg,
        second,
    })
}

#[derive(Default, Serialize)]
struct Counts {
    hits: usize,
    retired: usize,
    held: usize,
}

impl Counts {
    fn add(&mut self, look: &Look) {
        if look.last().state == State::Retired {
            self.retired += 1
        } else if look.last().hits > 1 {
            self.hits += 1
        } else {
            self.held += 1
        }
    }
}

fn compare(seed: u64, trials: usize) -> Result<serde_json::Value, String> {
    // Choose once before generating any of the hidden worlds. Forward
    // displacement and then a pivot, never a lateral translation.
    let observer = Observer::new()?;
    let mut candidates = Vec::new();
    for step in 0..=28 {
        for yaw in -32..=32 {
            candidates.push(MapPose {
                position: Point::new(0., f64::from(step) * 0.005),
                heading_deg: f64::from(yaw) * 0.5,
            });
        }
    }
    let search = observer.advise(&candidates)?;
    let mut actions = vec![(Action::Wait, MapPose::default())];
    if let Some(v) = &search.selected {
        actions.extend([
            (
                Action::Turn,
                MapPose {
                    heading_deg: v.turn_deg,
                    ..MapPose::default()
                },
            ),
            (
                Action::Straight,
                MapPose {
                    position: v.pose.position,
                    heading_deg: 0.,
                },
            ),
            (Action::Selected, v.pose),
        ]);
    }
    let mut rows = vec![];
    for world in [
        World::RemovedCarpet,
        World::RemovedWood,
        World::Present,
        World::Blackout,
    ] {
        for &(action, target) in &actions {
            let mut first = Counts::default();
            let mut total = Counts::default();
            let mut turned = 0;
            let mut example = None;
            let mut retry_example = None;
            for i in 0..trials {
                let r = trial(world, action, target, seed.wrapping_add(i as u64), i == 0)?;
                first.add(&r.first);
                total.add(r.second.as_ref().unwrap_or(&r.first));
                turned += usize::from(r.retry_deg.is_some());
                if i == 0 {
                    example = Some(r)
                } else if r.retry_deg.is_some() && retry_example.is_none() {
                    retry_example = Some(r)
                }
            }
            let retry_zones = retry_example.as_ref().and_then(|trial| {
                let second = trial.second.as_ref()?;
                Some(
                    [&trial.first, second]
                        .map(|look| projected_zones(&search.support_mm, look.pose)),
                )
            });
            rows.push(json!({
                "retry_zones":retry_zones,
                "zones":projected_zones(&search.support_mm,target),
                "world":world,"action":action,"target":target,"first":first,"total":total,
                "turned_again":turned,"example":example,"retry_example":retry_example
            }));
        }
    }
    let (face, ambiguous) = initial();
    Ok(json!({
        "schema":"mouse.recheck.v1","simulation_only":true,"seed":seed,"trials":trials,
        "face":face,"ambiguous":ambiguous,"search":search,"results":rows
    }))
}

pub(super) fn run(args: &[String]) -> Result<(), String> {
    let mut seed = None;
    let mut trials = None;
    let mut html = false;
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--seed" if seed.is_none() => {
                seed = Some(
                    it.next()
                        .ok_or("missing seed")?
                        .parse::<u64>()
                        .map_err(|_| "invalid seed")?,
                )
            }
            "--trials" if trials.is_none() => {
                trials = Some(
                    it.next()
                        .ok_or("missing trials")?
                        .parse::<usize>()
                        .ok()
                        .filter(|n| (1..=128).contains(n))
                        .ok_or("expected 1..128 trials")?,
                )
            }
            "--html" if !html => html = true,
            _ => return Err("expected --recheck [--seed N] [--trials N] [--html]".into()),
        }
    }
    let report = compare(seed.unwrap_or(0), trials.unwrap_or(16))?;
    if html {
        println!(
            "{}",
            include_str!("recheck.html").replace("__REPORT__", &report.to_string())
        );
    } else {
        println!("{report}");
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scoring_is_bound_to_one_fresh_decision() {
        let mut sim = Observer::new().unwrap();
        let before = sim.run.snapshot();
        let tracks = &sim.tracker;
        assert!(tracks.recheck_views(&before, 1, &[]).is_ok());
        let aged = before.at(before.decision_ms() + 151).unwrap();
        assert!(tracks.recheck_views(&aged, 1, &[]).is_err());
        let other = Observer::new().unwrap();
        assert!(tracks.recheck_views(other.run.point(), 1, &[]).is_err());
        sim.run.reset_map(13000).unwrap();
        assert!(sim.advise(&[]).is_err());
        sim.tracker.advance(sim.run.point()).unwrap();
        assert!(sim.advise(&[]).is_err());
        assert!(sim.tracker.recheck_views(&before, 1, &[]).is_err());
    }

    #[test]
    fn a_retry_only_turns_after_inconclusive_coverage() {
        let target = MapPose {
            position: Point::new(0., 0.10),
            heading_deg: 10.,
        };
        let retry = (1..32)
            .find_map(|seed| {
                let t = trial(World::RemovedCarpet, Action::Selected, target, seed, false).unwrap();
                t.retry_deg.map(|_| t)
            })
            .unwrap();
        assert_eq!(retry.first.last().evidence, Evidence::Inconclusive);
        assert!(retry.retry_deg.unwrap().abs() <= 6.);
        let next = retry.second.unwrap();
        assert_eq!(retry.first.pose.position, next.pose.position);
        assert!(
            next.windows[0].window.unwrap().first_ms
                > retry.first.windows.last().unwrap().decision_ms
        );
        let dropout = trial(World::Blackout, Action::Selected, target, 0, true).unwrap();
        assert!(dropout.retry_deg.is_none());
        assert!(dropout.second.unwrap().unresolved());
    }
}
