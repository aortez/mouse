//! Dynamic 2D room with differential-drive physics, movable obstacles, and
//! a time-varying 10 Hz exploration patrol.

use rapier2d::prelude::{Ray, RayCast, Segment, Vector};

use crate::depth::{Fixture, Lane, Scene, Surface};
use crate::ld19::Sample;
use crate::occupancy::{Mount, Pose};
use crate::rig::SensorRig;

pub const SCAN_DT_S: f64 = 0.10;
/// Legacy planning and Reflex margin. Physical contact uses the CAD hull.
pub const ROVER_RADIUS_M: f32 = 0.145;
pub const TRACK_WIDTH_M: f64 = 0.175;

const RAY_COUNT: usize = 501;
const MASKED_SELF_HIT_MM: u16 = 30;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum RoomLayout {
    /// Original 3.2 m × 2.8 m room with fixed east box and movable west box.
    #[default]
    TwoBoxes,
    /// Two rooms split by a partition wall with an 0.80 m doorway plus a close decoy alcove.
    TwoRooms,
    /// L-shaped corridor with a 90° bend and mid-corridor chicane obstacles.
    LCorridor,
    /// Staggered four-pillar obstacle field testing tight local steering.
    Slalom,
    /// Held-out four-quadrant island layout with offset side baffles for generalization tests.
    Crossroads,
    /// Editable parked sensor targets and a full-width partition with a central gap.
    TestLane,
}

impl RoomLayout {
    /// Exploration and training layouts exclude the configurable test fixture.
    pub const ALL: [Self; 5] = [
        Self::TwoBoxes,
        Self::TwoRooms,
        Self::LCorridor,
        Self::Slalom,
        Self::Crossroads,
    ];

    pub const BENCHMARK_LAYOUTS: [Self; 4] = [
        Self::TwoBoxes,
        Self::TwoRooms,
        Self::LCorridor,
        Self::Slalom,
    ];

    pub fn slug(self) -> &'static str {
        match self {
            Self::TwoBoxes => "two-boxes",
            Self::TwoRooms => "two-rooms",
            Self::LCorridor => "l-corridor",
            Self::Slalom => "slalom",
            Self::Crossroads => "crossroads",
            Self::TestLane => "test-lane",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::TwoBoxes => "Two Boxes",
            Self::TwoRooms => "Two Rooms",
            Self::LCorridor => "L-Corridor",
            Self::Slalom => "Slalom",
            Self::Crossroads => "Crossroads",
            Self::TestLane => "Test lane",
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        match s {
            "two-boxes" => Some(Self::TwoBoxes),
            "two-rooms" => Some(Self::TwoRooms),
            "l-corridor" => Some(Self::LCorridor),
            "slalom" => Some(Self::Slalom),
            "crossroads" => Some(Self::Crossroads),
            "test-lane" => Some(Self::TestLane),
            _ => None,
        }
    }

    pub fn default_start_pose(self) -> Pose {
        match self {
            Self::TwoBoxes => Pose {
                x_m: 0.0,
                y_m: -0.35,
                heading_deg: 0.0,
            },
            Self::TwoRooms => Pose {
                x_m: -0.15,
                y_m: -0.85,
                heading_deg: 0.0,
            },
            Self::LCorridor => Pose {
                x_m: -1.05,
                y_m: -0.95,
                heading_deg: 90.0,
            },
            Self::Slalom => Pose {
                x_m: 0.0,
                y_m: -1.10,
                heading_deg: 0.0,
            },
            Self::TestLane => Pose::default(),
            Self::Crossroads => Pose {
                x_m: -0.95,
                y_m: -1.05,
                heading_deg: 45.0,
            },
        }
    }
}

#[derive(Clone, Debug)]
pub struct DynamicRoom {
    pub layout: RoomLayout,
    pub lane: Option<Lane>,
    pub outer_min: [f32; 2],
    pub outer_max: [f32; 2],
    pub fixed_box_center: [f32; 2],
    pub fixed_box_half: [f32; 2],
    /// Additional static interior partitions, pillars, or solid L-corridor cutouts `(center, half)`.
    pub extra_boxes: Vec<([f32; 2], [f32; 2])>,
    pub movable_box_center: [f32; 2],
    pub movable_box_half: [f32; 2],
    pub movable_box_present: bool,
}

impl Default for DynamicRoom {
    fn default() -> Self {
        Self::from_layout(RoomLayout::TwoBoxes)
    }
}

fn push_rect(out: &mut Vec<[f32; 4]>, cx: f32, cy: f32, hx: f32, hy: f32) {
    let (x0, x1) = (cx - hx, cx + hx);
    let (y0, y1) = (cy - hy, cy + hy);
    out.push([x0, y0, x1, y0]);
    out.push([x1, y0, x1, y1]);
    out.push([x1, y1, x0, y1]);
    out.push([x0, y1, x0, y0]);
}

impl DynamicRoom {
    pub fn from_layout(layout: RoomLayout) -> Self {
        match layout {
            RoomLayout::TestLane => Self::test_lane(Lane::default()),
            RoomLayout::TwoBoxes => Self {
                layout,
                lane: None,
                outer_min: [-1.60, -1.20],
                outer_max: [1.60, 1.60],
                fixed_box_center: [0.35, 0.70],
                fixed_box_half: [0.30, 0.15],
                extra_boxes: Vec::new(),
                movable_box_center: [-0.60, 0.35],
                movable_box_half: [0.22, 0.14],
                movable_box_present: true,
            },
            RoomLayout::TwoRooms => Self {
                layout,
                lane: None,
                outer_min: [-1.70, -1.60],
                outer_max: [1.70, 1.60],
                // Inner obstacle inside the north-east half of the upper room.
                fixed_box_center: [0.75, 0.90],
                fixed_box_half: [0.22, 0.15],
                extra_boxes: vec![
                    // Horizontal partition splitting south and north rooms with an 0.80 m doorway [-0.35, +0.45].
                    ([-1.025, 0.05], [0.675, 0.05]),
                    ([1.075, 0.05], [0.625, 0.05]),
                    // Short west decoy baffle near the south start creating a close small alcove.
                    ([-0.80, -0.70], [0.05, 0.35]),
                ],
                movable_box_center: [-0.95, 0.85],
                movable_box_half: [0.20, 0.14],
                movable_box_present: true,
            },
            RoomLayout::LCorridor => Self {
                layout,
                lane: None,
                outer_min: [-1.60, -1.60],
                outer_max: [1.60, 1.60],
                // East-wing baffle forcing a path west around it to see the north-east corner.
                fixed_box_center: [1.15, 0.55],
                fixed_box_half: [0.25, 0.14],
                extra_boxes: vec![
                    // Solid NW structural cutout forming the L-shaped corridor (1.45 m wide legs).
                    ([-0.725, 0.725], [0.875, 0.875]),
                ],
                movable_box_center: [-0.15, -0.58],
                movable_box_half: [0.18, 0.14],
                movable_box_present: true,
            },
            RoomLayout::Slalom => Self {
                layout,
                lane: None,
                outer_min: [-1.65, -1.55],
                outer_max: [1.65, 1.55],
                fixed_box_center: [0.55, -0.35],
                fixed_box_half: [0.22, 0.15],
                extra_boxes: vec![([-0.05, 0.35], [0.24, 0.15]), ([0.95, 0.85], [0.20, 0.16])],
                movable_box_center: [-0.65, -0.45],
                movable_box_half: [0.20, 0.16],
                movable_box_present: true,
            },
            RoomLayout::Crossroads => Self {
                layout,
                lane: None,
                outer_min: [-1.65, -1.65],
                outer_max: [1.65, 1.65],
                // Central island creating four connected avenues around the room.
                fixed_box_center: [0.0, 0.0],
                fixed_box_half: [0.35, 0.35],
                extra_boxes: vec![
                    // Asymmetric side baffles leaving 0.75 m portals on opposite sides.
                    ([-1.375, 0.35], [0.275, 0.06]),
                    ([1.375, -0.35], [0.275, 0.06]),
                ],
                movable_box_center: [0.85, 0.85],
                movable_box_half: [0.18, 0.14],
                movable_box_present: true,
            },
        }
    }

    pub fn test_lane(mut lane: Lane) -> Self {
        lane.opening_mm = lane.opening_mm.clamp(120, 800);
        let inner = f32::from(lane.opening_mm) * 0.0005;
        let outer = 1.1;
        let x = (outer + inner) * 0.5;
        let half = [(outer - inner) * 0.5, 0.055];
        Self {
            layout: RoomLayout::TestLane,
            lane: Some(lane),
            outer_min: [-outer, -1.3],
            outer_max: [outer, 1.65],
            fixed_box_center: [-x, 0.84],
            fixed_box_half: half,
            extra_boxes: vec![([x, 0.84], half)],
            movable_box_center: [-0.72, 0.15],
            movable_box_half: [0.12, 0.1],
            movable_box_present: false,
        }
    }

    pub(crate) fn boxes(&self) -> impl Iterator<Item = ([f32; 2], [f32; 2])> + '_ {
        std::iter::once((self.fixed_box_center, self.fixed_box_half))
            .chain(self.extra_boxes.iter().copied())
            .chain(
                self.movable_box_present
                    .then_some((self.movable_box_center, self.movable_box_half)),
            )
    }

    /// Active room rectangles. The lane has additional finite-height surfaces.
    pub fn active_boxes(&self) -> Vec<([f32; 2], [f32; 2])> {
        self.boxes().collect()
    }

    /// Ground truth includes openings in the floor and objects the laser
    /// can pass above or below. Keep these separate from the laser scene.
    fn blocking_fixtures(&self) -> impl Iterator<Item = Surface> {
        self.fixtures().filter(|f| {
            matches!(
                f.kind,
                Fixture::LowBox | Fixture::TableLeg | Fixture::Overhang | Fixture::StepDown
            )
        })
    }

    /// True outside the enclosure or inside an impassable feature.
    pub fn point_is_solid(&self, x_m: f32, y_m: f32) -> bool {
        if x_m < self.outer_min[0]
            || x_m > self.outer_max[0]
            || y_m < self.outer_min[1]
            || y_m > self.outer_max[1]
        {
            return true;
        }
        self.boxes()
            .any(|(c, h)| (x_m - c[0]).abs() <= h[0] && (y_m - c[1]).abs() <= h[1])
            || self
                .blocking_fixtures()
                .any(|f| f.contains([x_m.into(), y_m.into()]))
    }

    /// Active wall and obstacle line segments `[x1, y1, x2, y2]` in metres.
    pub fn segments(&self) -> Vec<[f32; 4]> {
        let mut out = Vec::with_capacity(4 + 4 * (self.extra_boxes.len() + 2));
        let [min_x, min_y] = self.outer_min;
        let [max_x, max_y] = self.outer_max;
        out.push([min_x, min_y, max_x, min_y]);
        out.push([max_x, min_y, max_x, max_y]);
        out.push([max_x, max_y, min_x, max_y]);
        out.push([min_x, max_y, min_x, min_y]);
        for (center, half) in self.boxes() {
            push_rect(&mut out, center[0], center[1], half[0], half[1]);
        }
        out
    }

    pub(crate) fn scoring_segments(&self) -> Vec<[f32; 4]> {
        let mut out = self.segments();
        for f in self.blocking_fixtures() {
            let [x0, y0] = f.min;
            let [x1, y1] = f.max;
            push_rect(
                &mut out,
                ((x0 + x1) * 0.5) as f32,
                ((y0 + y1) * 0.5) as f32,
                ((x1 - x0) * 0.5) as f32,
                ((y1 - y0) * 0.5) as f32,
            );
        }
        out
    }

    pub fn contains_movable_box(&self, x_m: f32, y_m: f32, margin_m: f32) -> bool {
        self.movable_box_present
            && (x_m - self.movable_box_center[0]).abs() <= self.movable_box_half[0] + margin_m
            && (y_m - self.movable_box_center[1]).abs() <= self.movable_box_half[1] + margin_m
    }

    pub fn set_movable_box_center(&mut self, x_m: f32, y_m: f32) {
        let pad_x = self.movable_box_half[0] + 0.05;
        let pad_y = self.movable_box_half[1] + 0.05;
        self.movable_box_center = [
            x_m.clamp(self.outer_min[0] + pad_x, self.outer_max[0] - pad_x),
            y_m.clamp(self.outer_min[1] + pad_y, self.outer_max[1] - pad_y),
        ];
    }

    /// Cast one 501-ray LD19 sweep from `chassis_pose` using `physical_mount`
    /// (the true hardware placement and rear gimbal obstruction, independent of the
    /// robot's estimated calibration).
    pub fn simulate_scan(&self, chassis_pose: Pose, physical_mount: &Mount) -> Vec<Sample> {
        self.simulate_scan_at(
            chassis_pose,
            physical_mount,
            (0..RAY_COUNT).map(|i| 360.0 * i as f64 / RAY_COUNT as f64),
        )
    }

    /// Cast the same rays at caller-supplied raw LiDAR angles, e.g. the exact
    /// sampling grid of a packet recording used for a replay comparison.
    pub fn simulate_scan_at(
        &self,
        chassis_pose: Pose,
        physical_mount: &Mount,
        angles_deg: impl IntoIterator<Item = f64>,
    ) -> Vec<Sample> {
        let scanner = physical_mount.scanner_pose(chassis_pose);
        let origin = Vector::new(scanner.x_m as f32, scanner.y_m as f32);
        if self.lane.is_some() {
            let scene = Scene::new(self, chassis_pose);
            let rig = if *physical_mount == SensorRig::Centered.lidar() {
                SensorRig::Centered
            } else {
                SensorRig::Original
            };
            let laser = [
                physical_mount.right_offset_m,
                physical_mount.forward_offset_m,
                rig.laser_height_mm() * 0.001,
            ];
            return angles_deg
                .into_iter()
                .map(|angle_deg| {
                    let (s, c) = (angle_deg - physical_mount.forward_deg)
                        .to_radians()
                        .sin_cos();
                    let range = scene.cast(laser, [s, c, 0.]);
                    let range_mm = if physical_mount.is_masked(angle_deg) {
                        MASKED_SELF_HIT_MM
                    } else if range > physical_mount.max_range_m {
                        0
                    } else {
                        (range * 1000.).round() as u16
                    };
                    Sample {
                        angle_deg,
                        range_mm,
                        confidence: if range_mm == 0 { 0 } else { 220 },
                    }
                })
                .collect();
        }
        let walls: Vec<Segment> = self
            .segments()
            .into_iter()
            .map(|[x1, y1, x2, y2]| Segment::new(Vector::new(x1, y1), Vector::new(x2, y2)))
            .collect();

        angles_deg
            .into_iter()
            .map(|angle_deg| {
                if physical_mount.is_masked(angle_deg) {
                    return Sample {
                        angle_deg,
                        range_mm: MASKED_SELF_HIT_MM,
                        confidence: 220,
                    };
                }
                let bearing = angle_deg - physical_mount.forward_deg;
                let world_deg = scanner.heading_deg + bearing;
                let (sin, cos) = world_deg.to_radians().sin_cos();
                let ray = Ray::new(origin, Vector::new(sin as f32, cos as f32));
                let range_mm = walls
                    .iter()
                    .filter_map(|seg| {
                        seg.cast_local_ray(&ray, physical_mount.max_range_m as f32, true)
                    })
                    .min_by(f32::total_cmp)
                    .or_else(|| {
                        // A ray exactly through a shared corner can miss
                        // both f32 segments. Retry in the same solid scene
                        // as depth before declaring an absent return.
                        let (s, c) = bearing.to_radians().sin_cos();
                        let range = Scene::new(self, chassis_pose).cast(
                            [
                                physical_mount.right_offset_m,
                                physical_mount.forward_offset_m,
                                0.15,
                            ],
                            [s, c, 0.],
                        );
                        (range <= physical_mount.max_range_m).then_some(range as f32)
                    })
                    .map_or(0, |r| (r * 1000.0).round() as u16);
                Sample {
                    angle_deg,
                    range_mm,
                    confidence: if range_mm == 0 { 0 } else { 220 },
                }
            })
            .collect()
    }

    /// Differential drive with sliding contact against the oriented CAD hull.
    pub fn step_drive(&self, pose: Pose, left_mps: f64, right_mps: f64, dt_s: f64) -> Pose {
        self.step_drive_checked(pose, left_mps, right_mps, dt_s).0
    }

    pub fn step_drive_checked(
        &self,
        pose: Pose,
        left_mps: f64,
        right_mps: f64,
        dt_s: f64,
    ) -> (Pose, bool) {
        self.step_drive_with_mount(pose, left_mps, right_mps, dt_s, None)
    }

    /// As with step_drive_checked, including clearance of the physical scanner.
    pub fn step_drive_with_mount(
        &self,
        pose: Pose,
        left_mps: f64,
        right_mps: f64,
        dt_s: f64,
        laser: Option<&Mount>,
    ) -> (Pose, bool) {
        let linear = 0.5 * (left_mps + right_mps);
        let omega = (left_mps - right_mps) / TRACK_WIDTH_M;
        // Original moves the scanner forward and into the shelf's height band.
        let extra_lid = laser
            .filter(|m| self.lane.is_some() && **m == SensorRig::Original.lidar())
            .map(|m| [m.right_offset_m, m.forward_offset_m]);
        crate::chassis::advance(self, pose, linear, omega, dt_s, extra_lid)
    }
}

#[derive(Clone, Debug)]
pub struct ScanFrame {
    pub time_s: f64,
    pub phase: String,
    pub pose: Pose,
    pub samples: Vec<Sample>,
    pub world_segments: Vec<[f32; 4]>,
}

/// Generate a 16-second (160-scan at 10 Hz) room exploration patrol where:
/// 1. Mouse starts parked (`0.0–1.5 s`), leaving a rear blind wedge and two box shadows.
/// 2. Pivots 90° right (`1.5–4.5 s`), clearing the rear blind wedge.
/// 3. Drives an arc around the northeast box (`4.5–10.5 s`), revealing the corner behind it.
/// 4. The west movable box is removed at `10.5 s` while Mouse turns back to re-observe it,
///    eroding the old occupied box cells to free floor (`10.5–16.0 s`).
pub fn simulated_patrol(physical_mount: &Mount) -> Vec<ScanFrame> {
    let mut room = DynamicRoom::default();
    let mut pose = Pose {
        x_m: 0.0,
        y_m: -0.35,
        heading_deg: 0.0,
    };
    let total_scans = 160;
    let mut frames = Vec::with_capacity(total_scans);

    for step in 0..total_scans {
        let time_s = step as f64 * SCAN_DT_S;
        if step == 105 {
            room.movable_box_present = false;
        }
        let (phase, left_mps, right_mps) = if step < 15 {
            ("1 · Parked start", 0.0, 0.0)
        } else if step < 45 {
            // 90° clockwise pivot over 3.0 s (30°/s), ending facing east (+90°).
            let w = (30.0_f64.to_radians() * TRACK_WIDTH_M) * 0.5;
            ("2 · Pivot 90° right", w, -w)
        } else if step < 80 {
            // Gentle left-curving arc east and north around the fixed box (to x ≈ +1.1, y ≈ +0.9).
            ("3 · Arc around east box", 0.35, 0.42)
        } else if step < 105 {
            // Curve west along the upper room (y ≈ +1.25) to sweep behind the fixed box.
            ("3 · Reveal north pocket", 0.25, 0.37)
        } else if step < 125 {
            // Drive west past the fixed box along the upper room while the west box is removed.
            ("4 · West box removed", 0.38, 0.38)
        } else if step < 145 {
            // Curve south to sweep unobstructed rays across the removed west box's footprint.
            ("4 · Sweep cleared west side", 0.16, 0.34)
        } else {
            // Glide south across the newly cleared west floor.
            ("4 · Confirm cleared floor", 0.26, 0.26)
        };

        let samples = room.simulate_scan(pose, physical_mount);
        frames.push(ScanFrame {
            time_s,
            phase: phase.to_owned(),
            pose,
            samples,
            world_segments: room.segments(),
        });
        pose = room.step_drive(pose, left_mps, right_mps, SCAN_DT_S);
    }
    frames
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::occupancy::{CellState, DEFAULT_CELL_M, OccupancyGrid};

    #[test]
    fn a_slalom_corner_has_no_crack_between_segments_and_respects_range() {
        let room = DynamicRoom::from_layout(RoomLayout::Slalom);
        let pose = Pose {
            x_m: 0.12520246535093316,
            y_m: 1.1792633982298055,
            heading_deg: -55.067424782415486,
        };
        let mut laser = SensorRig::Centered.lidar();
        let angle = [360. * 93. / RAY_COUNT as f64];
        let hit = room.simulate_scan_at(pose, &laser, angle)[0];
        assert!((1790..=1820).contains(&hit.range_mm), "{hit:?}");
        laser.max_range_m = 1.;
        assert_eq!(room.simulate_scan_at(pose, &laser, angle)[0].range_mm, 0);
    }

    #[test]
    fn patrol_discovers_room_and_clears_removed_movable_box() {
        let mount = Mount::mouse();
        let frames = simulated_patrol(&mount);
        assert_eq!(frames.len(), 160);

        let mut grid = OccupancyGrid::centered(2.0, DEFAULT_CELL_M);
        // Integrate up to before box removal (scan 105).
        for f in &frames[..105] {
            grid.integrate_scan(f.pose, &mount, &f.samples);
        }
        let mid_counts = grid.counts();
        // Front/east face of the movable box at (-0.38, 0.35) was observed as Occupied.
        assert_eq!(grid.state_at(-0.39, 0.35), Some(CellState::Occupied));

        // Integrate remaining frames after the movable box was removed.
        for f in &frames[105..] {
            grid.integrate_scan(f.pose, &mount, &f.samples);
        }
        let end_counts = grid.counts();
        assert!(end_counts.free > mid_counts.free);
        // Behind the fixed east box (0.35, 1.25) is now mapped free, and the removed west box is cleared.
        assert_eq!(grid.state_at(0.35, 1.25), Some(CellState::Free));
        assert_eq!(grid.state_at(-0.39, 0.35), Some(CellState::Free));
        assert!(grid.cleared_obstacle_count() >= 4);
    }

    #[test]
    fn step_drive_stops_against_outer_wall_instead_of_crossing_it() {
        let room = DynamicRoom::default();
        let mut pose = Pose {
            x_m: 0.0,
            y_m: 1.35,
            heading_deg: 0.0,
        };
        for _ in 0..30 {
            pose = room.step_drive(pose, 0.5, 0.5, 0.1);
        }
        assert!(
            (pose.y_m + 0.10127 - f64::from(room.outer_max[1])).abs() < 1e-4,
            "rover crossed north wall: y = {}",
            pose.y_m
        );
    }

    #[test]
    fn disabling_estimated_mask_on_simulated_scan_does_not_invent_room_hits() {
        let physical_mount = Mount::mouse();
        let mut estimated_unmasked = Mount::mouse();
        estimated_unmasked.masked_raw_deg.clear();

        let room = DynamicRoom::default();
        let pose = Pose {
            x_m: 0.0,
            y_m: -0.35,
            heading_deg: 0.0,
        };
        // Hardware truth always uses `physical_mount`, producing 30 mm rear gimbal self-hits.
        let samples = room.simulate_scan(pose, &physical_mount);

        let mut grid_masked = OccupancyGrid::centered(2.0, DEFAULT_CELL_M);
        let stats_masked = grid_masked.integrate_scan(pose, &physical_mount, &samples);

        let mut grid_unmasked = OccupancyGrid::centered(2.0, DEFAULT_CELL_M);
        let stats_unmasked = grid_unmasked.integrate_scan(pose, &estimated_unmasked, &samples);

        assert_eq!(
            stats_unmasked.hits, stats_masked.hits,
            "disabling belief mask must not invent valid room returns through the physical gimbal"
        );
        assert_eq!(stats_unmasked.masked, 0);
        assert_eq!(stats_unmasked.missing, stats_masked.masked);
    }
}
