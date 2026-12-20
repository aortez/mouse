//! Dynamic 2D room with differential-drive physics, movable obstacles, and
//! a time-varying 10 Hz exploration patrol.

use rapier2d::prelude::{PointQuery, Ray, RayCast, Segment, Vector};

use crate::ld19::Sample;
use crate::occupancy::{Mount, Pose};

pub const SCAN_DT_S: f64 = 0.10;
pub const ROVER_RADIUS_M: f32 = 0.145;
pub const TRACK_WIDTH_M: f64 = 0.175;

const RAY_COUNT: usize = 501;
const MASKED_SELF_HIT_MM: u16 = 30;

#[derive(Clone, Debug)]
pub struct DynamicRoom {
    pub outer_min: [f32; 2],
    pub outer_max: [f32; 2],
    pub fixed_box_center: [f32; 2],
    pub fixed_box_half: [f32; 2],
    pub movable_box_center: [f32; 2],
    pub movable_box_half: [f32; 2],
    pub movable_box_present: bool,
}

impl Default for DynamicRoom {
    fn default() -> Self {
        Self {
            outer_min: [-1.60, -1.20],
            outer_max: [1.60, 1.60],
            fixed_box_center: [0.35, 0.70],
            fixed_box_half: [0.30, 0.15],
            movable_box_center: [-0.60, 0.35],
            movable_box_half: [0.22, 0.14],
            movable_box_present: true,
        }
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
    /// Active wall and obstacle line segments `[x1, y1, x2, y2]` in metres.
    pub fn segments(&self) -> Vec<[f32; 4]> {
        let mut out = Vec::with_capacity(12);
        let [min_x, min_y] = self.outer_min;
        let [max_x, max_y] = self.outer_max;
        out.push([min_x, min_y, max_x, min_y]);
        out.push([max_x, min_y, max_x, max_y]);
        out.push([max_x, max_y, min_x, max_y]);
        out.push([min_x, max_y, min_x, min_y]);
        push_rect(
            &mut out,
            self.fixed_box_center[0],
            self.fixed_box_center[1],
            self.fixed_box_half[0],
            self.fixed_box_half[1],
        );
        if self.movable_box_present {
            push_rect(
                &mut out,
                self.movable_box_center[0],
                self.movable_box_center[1],
                self.movable_box_half[0],
                self.movable_box_half[1],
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
        let scanner = physical_mount.scanner_pose(chassis_pose);
        let origin = Vector::new(scanner.x_m as f32, scanner.y_m as f32);
        let walls: Vec<Segment> = self
            .segments()
            .into_iter()
            .map(|[x1, y1, x2, y2]| Segment::new(Vector::new(x1, y1), Vector::new(x2, y2)))
            .collect();

        (0..RAY_COUNT)
            .map(|i| {
                let angle_deg = 360.0 * i as f64 / RAY_COUNT as f64;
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
                    .map_or(0, |r| (r * 1000.0).round() as u16);
                Sample {
                    angle_deg,
                    range_mm,
                    confidence: if range_mm == 0 { 0 } else { 220 },
                }
            })
            .collect()
    }

    /// Advance differential-drive chassis kinematics over `dt_s` with Rapier 2D
    /// circle-vs-segment collision sliding against room walls and boxes.
    pub fn step_drive(&self, pose: Pose, left_mps: f64, right_mps: f64, dt_s: f64) -> Pose {
        self.step_drive_checked(pose, left_mps, right_mps, dt_s).0
    }

    /// Advance differential-drive chassis kinematics over `dt_s`, returning `(new_pose, had_contact)`
    /// where `had_contact` is true if the rover's circular bumper touched any wall or box segment.
    pub fn step_drive_checked(
        &self,
        mut pose: Pose,
        left_mps: f64,
        right_mps: f64,
        dt_s: f64,
    ) -> (Pose, bool) {
        let steps = ((dt_s / 0.02).ceil() as usize).max(1);
        let h = dt_s / steps as f64;
        let linear = 0.5 * (left_mps + right_mps);
        // Left wheel faster than right turns clockwise (+heading_deg).
        let omega_deg_s = ((left_mps - right_mps) / TRACK_WIDTH_M).to_degrees();
        let colliders: Vec<Segment> = self
            .segments()
            .into_iter()
            .map(|[x1, y1, x2, y2]| Segment::new(Vector::new(x1, y1), Vector::new(x2, y2)))
            .collect();
        let mut had_contact = false;

        for _ in 0..steps {
            let mid_heading = pose.heading_deg + 0.5 * omega_deg_s * h;
            let (sin, cos) = mid_heading.to_radians().sin_cos();
            let mut pos = Vector::new(
                (pose.x_m + linear * sin * h) as f32,
                (pose.y_m + linear * cos * h) as f32,
            );
            for _pass in 0..3 {
                for seg in &colliders {
                    let proj = seg.project_local_point(pos, true);
                    let delta = pos - proj.point;
                    let dist = delta.length();
                    if dist < ROVER_RADIUS_M {
                        if dist < ROVER_RADIUS_M - 1e-4 {
                            had_contact = true;
                        }
                        let normal = if dist > 1e-5 {
                            delta / dist
                        } else {
                            let dir = seg.b - seg.a;
                            Vector::new(-dir.y, dir.x).normalize_or_zero()
                        };
                        pos += normal * (ROVER_RADIUS_M - dist);
                    }
                }
            }
            pose.x_m = f64::from(pos.x);
            pose.y_m = f64::from(pos.y);
            pose.heading_deg =
                (pose.heading_deg + omega_deg_s * h + 180.0).rem_euclid(360.0) - 180.0;
        }
        (pose, had_contact)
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
            pose.y_m <= f64::from(room.outer_max[1] - ROVER_RADIUS_M) + 1e-3,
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
