//! A rolling, read-only record of Playground decisions. No checkpoint replay:
//! inspecting a frame never rewinds the controller, RNG, world or observer.
use crate::depth_view::{Cache, DROP, FLOOR, LOW, Observation};
use eframe::egui::{self, Color32, RichText};
use mouse_brain::terrain::live::{HazardKind, LIVE_MAX_AGE_MS, LiveFrontHazard};
use mouse_sim::{
    depth::{Capture, Fixture, Lane},
    ld19::Sample,
    occupancy::{CellState, Mount, Pose},
    patrol::{DynamicRoom, RoomLayout, TRACK_WIDTH_M},
    rig::SensorRig,
    runtime::{ExperimentRuntime, FIXED_STEP_S, ReflexStop, RuntimeCommand, RuntimeConfig},
};
use moused::motion;
use std::{cell::OnceCell, collections::VecDeque, sync::Arc};

mod readings;
mod scene;
mod view;

const BLUE: Color32 = Color32::from_rgb(125, 196, 255);
const DIM: Color32 = Color32::from_rgb(155, 177, 197);
const INK: Color32 = Color32::from_rgb(9, 17, 25);

fn mono(label: impl Into<String>, color: Color32) -> RichText {
    RichText::new(label).monospace().size(12.).color(color)
}

fn seconds(ms: u64) -> String {
    format!("{:.2} s", ms as f64 / 1000.)
}

const HISTORY_MS: u64 = 30_000;
const MAP_BUDGET: usize = 48 * 1024 * 1024;
const STOP_MARGIN_M: f64 = 0.035;

type Wheels = (f64, f64);

fn motion_of((l, r): Wheels) -> (f64, f64) {
    (0.5 * (l + r), (l - r) / TRACK_WIDTH_M)
}

struct Sweep {
    epoch: u32,
    pose: Pose,
    samples: Vec<Sample>,
    // Store only the actual classification at this epoch. Large custom grids
    // shorten the history instead of copying the entire mapper at 50 Hz.
    cols: usize,
    origin: [f64; 2],
    cell: f64,
    cells: Vec<CellState>,
}

impl Sweep {
    fn new(rt: &ExperimentRuntime) -> Self {
        let grid = rt.grid();
        let cells = (0..grid.rows())
            .flat_map(|row| (0..grid.cols()).map(move |col| grid.state(col, row)))
            .collect();
        Self {
            epoch: grid.epoch(),
            samples: rt.last_samples().to_vec(),
            pose: rt.last_scan_pose(),
            cols: grid.cols(),
            origin: [grid.min_x_m(), grid.min_y_m()],
            cell: grid.cell_m(),
            cells,
        }
    }

    fn center(&self, i: usize) -> [f64; 2] {
        [
            self.origin[0] + (0.5 + (i % self.cols) as f64) * self.cell,
            self.origin[1] + (0.5 + (i / self.cols) as f64) * self.cell,
        ]
    }

    fn inside(&self, i: usize, surface: &mouse_sim::depth::Surface) -> bool {
        // Match score_against_room's inset corners. A cell straddling
        // the brink is ambiguous and doesn't count as false free.
        let [x, y] = self.center(i);
        let h = 0.49 * self.cell;
        surface.contains([x - h, y - h]) && surface.contains([x + h, y + h])
    }

    fn free_over_drops(&self, room: &DynamicRoom) -> usize {
        room.fixtures()
            .filter(|s| s.kind == Fixture::StepDown)
            .map(|s| {
                self.cells
                    .iter()
                    .enumerate()
                    .filter(|&(i, state)| *state == CellState::Free && self.inside(i, &s))
                    .count()
            })
            .sum()
    }
}

struct Depth {
    raw: Capture,
    observation: Option<Arc<Observation>>,
}

impl Depth {
    fn fresh(&self, now: u64) -> Option<&Arc<Observation>> {
        (now.checked_sub(self.raw.ms)? <= LIVE_MAX_AGE_MS).then_some(self.observation.as_ref())?
    }
}

#[derive(Clone, Copy, Debug)]
struct Block {
    kind: HazardKind,
    margin_m: f64,
    row: usize,
    col: usize,
}

// A counterfactual extra gate. Its only inputs are the existing output, a
// three-frame sensor classification and its age. The simulator's geometry,
// pose, contact flags and occupancy labels are deliberately out of scope.
fn depth_block(wheels: Wheels, sensor: &LiveFrontHazard, age_ms: u64) -> Option<Block> {
    let (v, w) = motion_of(wheels);
    if !sensor.available || age_ms > LIVE_MAX_AGE_MS || v.abs() <= 1e-4 {
        return None;
    }
    sensor
        .low_points
        .iter()
        .chain(&sensor.drop_points)
        .filter_map(|p| {
            let [x, y] = p.body_xy_m;
            let margin_m =
                motion::virtual_arc_min_margin_m(&[(x, y)], v, w, age_ms as f64 * 0.001)?;
            (margin_m < STOP_MARGIN_M).then_some(Block {
                kind: p.kind,
                margin_m,
                row: p.row,
                col: p.col,
            })
        })
        .min_by(|a, b| a.margin_m.total_cmp(&b.margin_m))
}

struct Decision {
    request: Wheels,
    output: Wheels,
    reflex: Option<ReflexStop>,
    soft_scale: f64,
    block: Option<Block>,
}

impl Decision {
    fn stopped(&self) -> bool {
        motion_of(self.request).0.abs() > 1e-4 && motion_of(self.output).0.abs() <= 1e-4
    }
    fn shadow(&self) -> Wheels {
        if self.block.is_some() {
            (0., 0.)
        } else {
            self.output
        }
    }
}

struct Frame {
    ms: u64,
    pose: Pose,
    room: DynamicRoom,
    physical: Mount,
    estimated: Mount,
    sweep: Arc<Sweep>,
    scan_age_s: f64,
    depth: Option<Arc<Depth>>,
    contacts: u64,
    clearance: OnceCell<Option<(f64, bool)>>,
    decision: Option<Decision>,
}

impl Frame {
    fn observation(&self) -> Option<&Arc<Observation>> {
        self.depth.as_ref()?.fresh(self.ms)
    }

    fn sensor(&self, rear: bool) -> Option<&LiveFrontHazard> {
        let obs = self.observation()?;
        if rear {
            obs.rear.as_ref()
        } else {
            Some(&obs.front)
        }
    }

    fn clearance(&self) -> Option<(f64, bool)> {
        *self.clearance.get_or_init(|| self.measure_clearance())
    }

    /// Independent truth ruler. Advance a copy of the pose on the requested
    /// arc through the real contact solver, refining the first touching tick.
    /// Returns (millimetres of centre travel, contact within the horizon).
    fn measure_clearance(&self) -> Option<(f64, bool)> {
        let request = self.decision.as_ref()?.request;
        let speed = motion_of(request).0.abs();
        if speed <= 1e-4 {
            return None;
        }
        let mut pose = self.pose;
        let step = |pose, dt| {
            self.room
                .step_drive_with_mount(pose, request.0, request.1, dt, Some(&self.physical))
        };
        let mut t = 0.;
        let horizon = (0.5 / speed).min(2.);
        while t < horizon {
            let dt = FIXED_STEP_S.min(horizon - t);
            let (next, contact) = step(pose, dt);
            if contact {
                let (mut lo, mut hi) = (0., dt);
                for _ in 0..8 {
                    let mid = (lo + hi) * 0.5;
                    if step(pose, mid).1 {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                return Some(((t + lo) * speed * 1000., true));
            }
            pose = next;
            t += dt;
        }
        Some((horizon * speed * 1000., false))
    }
}

#[derive(Default)]
struct History {
    frames: VecDeque<Frame>,
}

impl History {
    fn capture(&mut self, rt: &ExperimentRuntime, cache: &mut Cache, input: Option<(Wheels, f64)>) {
        let snap = rt.snapshot();
        let ms = (snap.sim_time_s * 1000.).round() as u64;
        // A paused head or manual snapshot may later acquire a real decision
        // at the same instant. Never attach the preceding tick's command to it.
        if self.frames.back().is_some_and(|f| f.ms == ms) {
            self.frames.pop_back();
        }
        let last = self.frames.back();
        let sweep = last
            .filter(|f| f.sweep.epoch == rt.grid().epoch())
            .map_or_else(|| Arc::new(Sweep::new(rt)), |f| f.sweep.clone());
        let depth = rt.depth_window().last().map(|raw| {
            last.and_then(|f| f.depth.as_ref())
                .filter(|d| d.raw == *raw)
                .cloned()
                .unwrap_or_else(|| {
                    Arc::new(Depth {
                        raw: *raw,
                        observation: cache.current(rt),
                    })
                })
        });
        let mut frame = Frame {
            ms,
            pose: snap.pose,
            room: rt.room().clone(),
            physical: rt.physical_mount().clone(),
            estimated: rt.estimated_mount().clone(),
            sweep,
            scan_age_s: snap.scan_age_s,
            depth,
            contacts: snap.wall_contacts,
            clearance: OnceCell::new(),
            decision: None,
        };
        if let Some((request, soft_scale)) = input {
            let output = snap.last_commanded_wheels;
            let block = frame.sensor(motion_of(output).0 < 0.).and_then(|sensor| {
                let age = ms.checked_sub(frame.depth.as_ref()?.raw.ms)?;
                depth_block(output, sensor, age)
            });
            frame.decision = Some(Decision {
                request,
                output,
                reflex: snap.reflex_stop,
                soft_scale,
                block,
            });
        }
        let max_sweeps = (MAP_BUDGET / frame.sweep.cells.len().max(1)).max(1);
        let epoch = frame.sweep.epoch;
        self.frames.push_back(frame);
        while self.frames.front().is_some_and(|f| {
            ms.saturating_sub(f.ms) > HISTORY_MS
                || epoch.saturating_sub(f.sweep.epoch) as usize >= max_sweeps
        }) {
            self.frames.pop_front();
        }
    }

    fn step(
        &mut self,
        rt: &mut ExperimentRuntime,
        cache: &mut Cache,
        dt: f64,
        manual: Option<(Wheels, f64)>,
    ) -> u64 {
        rt.step_observed(dt, |rt, requested| {
            self.capture(rt, cache, Some(manual.unwrap_or((requested, 1.))));
        })
    }

    fn example(example: Example) -> Self {
        let mut lane = Lane::default();
        if example == Example::Post {
            lane.front = Fixture::TableLeg;
        }
        let mut rt = ExperimentRuntime::new(RuntimeConfig {
            simulate_depth: true,
            room: DynamicRoom::test_lane(lane),
            physical_mount: SensorRig::Centered.lidar(),
            estimated_mount: SensorRig::Centered.lidar(),
            ..RuntimeConfig::for_layout(RoomLayout::TestLane)
        });
        let mut history = Self::default();
        let mut cache = Cache::default();
        history.step(&mut rt, &mut cache, 0.3, None);
        let speed = if example == Example::Drop {
            -0.28
        } else {
            0.38
        };
        rt.execute(RuntimeCommand::SetManualWheels {
            left_mps: speed,
            right_mps: speed,
        });
        history.step(&mut rt, &mut cache, 1., None);
        rt.execute(RuntimeCommand::SetManualWheels {
            left_mps: 0.,
            right_mps: 0.,
        });
        history.step(&mut rt, &mut cache, 0.2, None);
        history.capture(&rt, &mut cache, None);
        history
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Example {
    Box,
    Drop,
    Post,
}

#[derive(Default)]
pub(crate) struct TimeMachine {
    drive: History,
    viewer: Option<view::Viewer>,
}

impl TimeMachine {
    /// Most recently evaluated command, for the running Playground HUD.
    pub fn shadow_stop(&self) -> Option<&'static str> {
        let d = self.drive.frames.back()?.decision.as_ref()?;
        Some(match (motion_of(d.output).0 < 0., d.block?.kind) {
            (false, HazardKind::Low) => "FRONT LOW",
            (false, HazardKind::Drop) => "FRONT DROP",
            (true, HazardKind::Low) => "REAR LOW",
            (true, HazardKind::Drop) => "REAR DROP",
        })
    }

    pub fn is_open(&self) -> bool {
        self.viewer.is_some()
    }

    pub fn close(&mut self) {
        self.viewer = None;
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn open(&mut self, rt: &ExperimentRuntime, cache: &mut Cache) {
        self.snapshot(rt, cache);
        self.viewer = Some(view::Viewer::new(&self.drive));
    }

    pub fn snapshot(&mut self, rt: &ExperimentRuntime, cache: &mut Cache) {
        self.drive.capture(rt, cache, None);
    }

    pub fn step(
        &mut self,
        rt: &mut ExperimentRuntime,
        cache: &mut Cache,
        dt: f64,
        manual: Option<(Wheels, f64)>,
    ) -> u64 {
        self.drive.step(rt, cache, dt, manual)
    }

    pub fn show(&mut self, ui: &mut eframe::egui::Ui) {
        if let Some(viewer) = &mut self.viewer
            && viewer.show(ui, &self.drive)
        {
            self.viewer = None;
            ui.ctx().request_repaint();
        }
    }
}

#[cfg(test)]
mod tests;
