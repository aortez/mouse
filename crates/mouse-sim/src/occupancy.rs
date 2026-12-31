//! 2D log-odds occupancy grid mapper with sensor offset and occlusion masking.
//! World coordinates are in metres with +x right and +y forward at heading 0°.
//! Headings and bearings increase clockwise in degrees.

use crate::comparison::{FORWARD_DEG, bearing_deg};
use crate::ld19::Sample;

pub const DEFAULT_CELL_M: f64 = 0.05;

const FREE_LOG_ODDS: f32 = -0.40;
const HIT_LOG_ODDS: f32 = 0.85;
const MIN_LOG_ODDS: f32 = -4.0;
const MAX_LOG_ODDS: f32 = 4.0;
const FREE_THRESHOLD: f32 = -0.35;
const OCCUPIED_THRESHOLD: f32 = 0.60;

/// Chassis or sensor pose in world coordinates.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Pose {
    pub x_m: f64,
    pub y_m: f64,
    /// Clockwise from +y, in degrees.
    pub heading_deg: f64,
}

/// LiDAR mounting geometry and static self-occlusion mask on the rover.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Mount {
    /// Raw sensor angle pointing along rover forward (+y at heading 0°).
    pub forward_deg: f64,
    /// Scanner offset relative to the chassis turning centre (+x right, +y forward).
    pub right_offset_m: f64,
    pub forward_offset_m: f64,
    /// Half-open raw sensor angle intervals `[start, end)` occluded by the rover.
    /// Intervals with `start > end` wrap across 360°.
    pub masked_raw_deg: Vec<(f64, f64)>,
    pub min_range_m: f64,
    pub max_range_m: f64,
}

impl Default for Mount {
    fn default() -> Self {
        Self::mouse()
    }
}

impl Mount {
    /// Verified front-mounted LD19 geometry on Mouse: raw 270° forward, ~5.8 cm
    /// ahead of the turning centre, and rear pan-tilt occlusion at raw [66°, 148°).
    pub fn mouse() -> Self {
        Self {
            forward_deg: FORWARD_DEG,
            right_offset_m: 0.0,
            forward_offset_m: 0.058,
            masked_raw_deg: vec![(66.0, 148.0)],
            min_range_m: 0.08,
            max_range_m: 12.0,
        }
    }

    /// World pose of the LiDAR centre for a given chassis pose.
    pub fn scanner_pose(&self, chassis: Pose) -> Pose {
        let (sin, cos) = chassis.heading_deg.to_radians().sin_cos();
        Pose {
            x_m: chassis.x_m + self.right_offset_m * cos + self.forward_offset_m * sin,
            y_m: chassis.y_m - self.right_offset_m * sin + self.forward_offset_m * cos,
            heading_deg: chassis.heading_deg,
        }
    }

    /// Whether a raw sensor angle falls inside a masked chassis/gimbal sector.
    pub fn is_masked(&self, raw_deg: f64) -> bool {
        let a = raw_deg.rem_euclid(360.0);
        self.masked_raw_deg.iter().any(|&(start, end)| {
            if (end - start).abs() >= 360.0 {
                return true;
            }
            let s = start.rem_euclid(360.0);
            let e = end.rem_euclid(360.0);
            if s < e {
                (s..e).contains(&a)
            } else if s > e {
                a >= s || a < e
            } else {
                false
            }
        })
    }

    /// Classify a raw LD19 sample before updating occupancy.
    pub fn classify(&self, sample: Sample) -> RayKind {
        if !sample.angle_deg.is_finite() || self.is_masked(sample.angle_deg) {
            return RayKind::Masked;
        }
        if sample.range_mm == 0 {
            return RayKind::Missing;
        }
        let range_m = f64::from(sample.range_mm) / 1000.0;
        if !(self.min_range_m..=self.max_range_m).contains(&range_m) {
            return RayKind::Missing;
        }
        RayKind::Hit {
            bearing_deg: bearing_deg(sample.angle_deg, self.forward_deg),
            range_m,
        }
    }
}

/// Preserves the distinction between a measured hit, a masked direction and a missing return.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RayKind {
    Hit { bearing_deg: f64, range_m: f64 },
    Masked,
    Missing,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CellState {
    Unknown,
    Free,
    Occupied,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct IntegrateStats {
    pub hits: usize,
    pub masked: usize,
    pub missing: usize,
    pub clipped_endpoints: usize,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CellCounts {
    pub unknown: usize,
    pub free: usize,
    pub occupied: usize,
}

#[derive(Clone, Debug)]
pub struct OccupancyGrid {
    min_x_m: f64,
    min_y_m: f64,
    cell_m: f64,
    cols: usize,
    rows: usize,
    epoch: u32,
    log_odds: Vec<f32>,
    last_changed: Vec<u32>,
    was_occupied: Vec<bool>,
}

impl OccupancyGrid {
    /// Create a square grid centred at the world origin covering `[-half_extent_m, +half_extent_m]`.
    pub fn centered(half_extent_m: f64, cell_m: f64) -> Self {
        Self::from_bounds(
            -half_extent_m,
            half_extent_m,
            -half_extent_m,
            half_extent_m,
            cell_m,
        )
    }

    pub fn from_bounds(
        min_x_m: f64,
        max_x_m: f64,
        min_y_m: f64,
        max_y_m: f64,
        cell_m: f64,
    ) -> Self {
        assert!(cell_m.is_finite() && cell_m > 0.0, "cell_m must be > 0");
        assert!(
            max_x_m > min_x_m && max_y_m > min_y_m,
            "bounds must be non-empty"
        );
        let cols = ((max_x_m - min_x_m) / cell_m).ceil() as usize;
        let rows = ((max_y_m - min_y_m) / cell_m).ceil() as usize;
        let len = cols * rows;
        Self {
            min_x_m,
            min_y_m,
            cell_m,
            cols,
            rows,
            epoch: 0,
            log_odds: vec![0.0; len],
            last_changed: vec![0; len],
            was_occupied: vec![false; len],
        }
    }

    pub fn reset(&mut self) {
        self.epoch = 0;
        self.log_odds.fill(0.0);
        self.last_changed.fill(0);
        self.was_occupied.fill(false);
    }

    pub fn epoch(&self) -> u32 {
        self.epoch
    }

    pub fn min_x_m(&self) -> f64 {
        self.min_x_m
    }

    pub fn min_y_m(&self) -> f64 {
        self.min_y_m
    }

    pub fn cell_m(&self) -> f64 {
        self.cell_m
    }

    pub fn cols(&self) -> usize {
        self.cols
    }

    pub fn rows(&self) -> usize {
        self.rows
    }

    pub fn cell_of(&self, x_m: f64, y_m: f64) -> Option<(usize, usize)> {
        if !x_m.is_finite() || !y_m.is_finite() {
            return None;
        }
        let col = ((x_m - self.min_x_m) / self.cell_m).floor() as isize;
        let row = ((y_m - self.min_y_m) / self.cell_m).floor() as isize;
        if col >= 0 && (col as usize) < self.cols && row >= 0 && (row as usize) < self.rows {
            Some((col as usize, row as usize))
        } else {
            None
        }
    }

    pub fn cell_center(&self, col: usize, row: usize) -> (f64, f64) {
        (
            self.min_x_m + (col as f64 + 0.5) * self.cell_m,
            self.min_y_m + (row as f64 + 0.5) * self.cell_m,
        )
    }

    fn classify_log_odds(value: f32) -> CellState {
        if value >= OCCUPIED_THRESHOLD {
            CellState::Occupied
        } else if value <= FREE_THRESHOLD {
            CellState::Free
        } else {
            CellState::Unknown
        }
    }

    pub fn log_odds(&self, col: usize, row: usize) -> f32 {
        self.log_odds[row * self.cols + col]
    }

    /// Normalized belief in `[-1.0, 1.0]` (`-1` saturated free, `0` unknown, `+1` saturated occupied).
    pub fn confidence(&self, col: usize, row: usize) -> f32 {
        (self.log_odds(col, row) / MAX_LOG_ODDS).clamp(-1.0, 1.0)
    }

    /// Number of scans elapsed since `(col, row)` last changed discrete `CellState`.
    pub fn change_age(&self, col: usize, row: usize) -> Option<u32> {
        let changed = self.last_changed[row * self.cols + col];
        (changed > 0).then(|| self.epoch.saturating_sub(changed))
    }

    /// True when `(col, row)` was previously `Occupied` and has since been cleared to `Free`.
    pub fn cleared_obstacle(&self, col: usize, row: usize) -> bool {
        let idx = row * self.cols + col;
        self.was_occupied[idx] && Self::classify_log_odds(self.log_odds[idx]) == CellState::Free
    }

    pub fn cleared_obstacle_count(&self) -> usize {
        (0..self.log_odds.len())
            .filter(|&idx| {
                self.was_occupied[idx]
                    && Self::classify_log_odds(self.log_odds[idx]) == CellState::Free
            })
            .count()
    }

    pub fn state(&self, col: usize, row: usize) -> CellState {
        Self::classify_log_odds(self.log_odds[row * self.cols + col])
    }

    pub fn state_at(&self, x_m: f64, y_m: f64) -> Option<CellState> {
        let (col, row) = self.cell_of(x_m, y_m)?;
        Some(self.state(col, row))
    }

    pub fn counts(&self) -> CellCounts {
        let mut counts = CellCounts::default();
        for row in 0..self.rows {
            for col in 0..self.cols {
                match self.state(col, row) {
                    CellState::Unknown => counts.unknown += 1,
                    CellState::Free => counts.free += 1,
                    CellState::Occupied => counts.occupied += 1,
                }
            }
        }
        counts
    }

    /// Free cells 4-connected to at least one unknown cell inside the grid.
    pub fn frontiers(&self) -> Vec<(usize, usize)> {
        let mut out = Vec::new();
        for row in 0..self.rows {
            for col in 0..self.cols {
                if self.state(col, row) != CellState::Free {
                    continue;
                }
                let touches_unknown = [
                    col.checked_sub(1).map(|c| (c, row)),
                    (col + 1 < self.cols).then_some((col + 1, row)),
                    row.checked_sub(1).map(|r| (col, r)),
                    (row + 1 < self.rows).then_some((col, row + 1)),
                ]
                .into_iter()
                .flatten()
                .any(|(nc, nr)| self.state(nc, nr) == CellState::Unknown);
                if touches_unknown {
                    out.push((col, row));
                }
            }
        }
        out
    }

    /// Integrate a batch of LiDAR samples recorded at `chassis_pose`.
    /// Masked and missing returns never clear space or erase prior evidence.
    pub fn integrate_scan(
        &mut self,
        chassis_pose: Pose,
        mount: &Mount,
        samples: &[Sample],
    ) -> IntegrateStats {
        self.epoch = self.epoch.saturating_add(1);
        let scanner = mount.scanner_pose(chassis_pose);
        let mut stats = IntegrateStats::default();
        for &sample in samples {
            match mount.classify(sample) {
                RayKind::Masked => stats.masked += 1,
                RayKind::Missing => stats.missing += 1,
                RayKind::Hit {
                    bearing_deg,
                    range_m,
                } => {
                    stats.hits += 1;
                    let world_deg = scanner.heading_deg + bearing_deg;
                    let (sin, cos) = world_deg.to_radians().sin_cos();
                    let hit_x = scanner.x_m + range_m * sin;
                    let hit_y = scanner.y_m + range_m * cos;
                    let free_m = (range_m - 0.5 * self.cell_m).max(0.0);
                    let free_x = scanner.x_m + free_m * sin;
                    let free_y = scanner.y_m + free_m * cos;
                    if !self.trace_ray(scanner.x_m, scanner.y_m, free_x, free_y, hit_x, hit_y) {
                        stats.clipped_endpoints += 1;
                    }
                }
            }
        }
        stats
    }

    /// Traverse grid cells along `(x0, y0) -> (fx, fy)` using Amanatides-Woo 2D DDA,
    /// stopping half a cell short of the hit `(hx, hy)` so noise across a cell boundary
    /// does not erase the wall cell immediately in front of it.
    fn trace_ray(&mut self, x0: f64, y0: f64, fx: f64, fy: f64, hx: f64, hy: f64) -> bool {
        let u0 = (x0 - self.min_x_m) / self.cell_m;
        let v0 = (y0 - self.min_y_m) / self.cell_m;
        let uf = (fx - self.min_x_m) / self.cell_m;
        let vf = (fy - self.min_y_m) / self.cell_m;
        let uh = (hx - self.min_x_m) / self.cell_m;
        let vh = (hy - self.min_y_m) / self.cell_m;

        let mut c = u0.floor() as isize;
        let mut r = v0.floor() as isize;
        let free_end_c = uf.floor() as isize;
        let free_end_r = vf.floor() as isize;
        let hit_c = uh.floor() as isize;
        let hit_r = vh.floor() as isize;

        let du = uf - u0;
        let dv = vf - v0;
        let step_c = if du > 0.0 {
            1
        } else if du < 0.0 {
            -1
        } else {
            0
        };
        let step_r = if dv > 0.0 {
            1
        } else if dv < 0.0 {
            -1
        } else {
            0
        };

        let mut t_max_u = if du > 0.0 {
            ((c + 1) as f64 - u0) / du
        } else if du < 0.0 {
            (u0 - c as f64) / (-du)
        } else {
            f64::INFINITY
        };
        let mut t_max_v = if dv > 0.0 {
            ((r + 1) as f64 - v0) / dv
        } else if dv < 0.0 {
            (v0 - r as f64) / (-dv)
        } else {
            f64::INFINITY
        };

        let t_delta_u = if du != 0.0 {
            1.0 / du.abs()
        } else {
            f64::INFINITY
        };
        let t_delta_v = if dv != 0.0 {
            1.0 / dv.abs()
        } else {
            f64::INFINITY
        };

        let max_steps = (c - free_end_c).unsigned_abs() + (r - free_end_r).unsigned_abs() + 2;
        let mut prev_t = 0.0_f64;
        for _ in 0..max_steps {
            if (c, r) == (free_end_c, free_end_r) || (c, r) == (hit_c, hit_r) {
                break;
            }
            let next_t = t_max_u.min(t_max_v);
            // Only clear cells where the continuous ray spends strictly positive length,
            // preventing exact corner or boundary grazing from clearing point-touched cells.
            if next_t.min(1.0) - prev_t > 1e-12 {
                self.add_log_odds(c, r, FREE_LOG_ODDS);
            }
            if next_t >= 1.0 - 1e-12 {
                break;
            }
            prev_t = next_t;
            if (t_max_u - t_max_v).abs() <= 1e-12 {
                c += step_c;
                r += step_r;
                t_max_u += t_delta_u;
                t_max_v += t_delta_v;
            } else if t_max_u < t_max_v {
                c += step_c;
                t_max_u += t_delta_u;
            } else {
                r += step_r;
                t_max_v += t_delta_v;
            }
        }

        self.add_log_odds(hit_c, hit_r, HIT_LOG_ODDS)
    }

    fn add_log_odds(&mut self, col: isize, row: isize, delta: f32) -> bool {
        if col >= 0 && (col as usize) < self.cols && row >= 0 && (row as usize) < self.rows {
            let idx = row as usize * self.cols + col as usize;
            let before = Self::classify_log_odds(self.log_odds[idx]);
            let updated = (self.log_odds[idx] + delta).clamp(MIN_LOG_ODDS, MAX_LOG_ODDS);
            self.log_odds[idx] = updated;
            let after = Self::classify_log_odds(updated);
            if after == CellState::Occupied {
                self.was_occupied[idx] = true;
            }
            if after != before {
                self.last_changed[idx] = self.epoch;
            }
            true
        } else {
            false
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(angle_deg: f64, range_mm: u16) -> Sample {
        Sample {
            angle_deg,
            range_mm,
            confidence: 200,
        }
    }

    #[test]
    fn masked_and_missing_returns_leave_space_unknown_and_preserve_prior_walls() {
        let mount = Mount::mouse();
        let mut grid = OccupancyGrid::centered(1.5, DEFAULT_CELL_M);

        // Station 1 (heading 0°): north wall 942 mm ahead of the front-mounted scanner (+58 mm),
        // so the wall sits at world y = 1.000 m. Also include a rear masked self-hit (raw 90°, 30 mm)
        // and a missing return straight right (raw 0°, 0 mm).
        let stats1 = grid.integrate_scan(
            Pose::default(),
            &mount,
            &[sample(270.0, 942), sample(90.0, 30), sample(0.0, 0)],
        );
        assert_eq!(
            stats1,
            IntegrateStats {
                hits: 1,
                masked: 1,
                missing: 1,
                clipped_endpoints: 0,
            }
        );
        assert_eq!(grid.state_at(0.0, 1.00), Some(CellState::Occupied));
        assert_eq!(grid.state_at(0.0, 0.50), Some(CellState::Free));
        // Rear masked ray must not mark a false obstacle behind the rover or clear behind it.
        assert_eq!(grid.state_at(0.0, 0.02), Some(CellState::Unknown));
        assert_eq!(grid.state_at(0.0, -0.40), Some(CellState::Unknown));
        // Missing return to the right leaves +x unknown.
        assert_eq!(grid.state_at(0.40, 0.06), Some(CellState::Unknown));

        // Turn 180° so the rear gimbal mask (raw 90°, rover rear) now points straight at
        // the previously mapped north wall at (0, 1.00). It must NOT erase or overwrite the wall.
        grid.integrate_scan(
            Pose {
                x_m: 0.0,
                y_m: 0.0,
                heading_deg: 180.0,
            },
            &mount,
            &[sample(90.0, 30)],
        );
        assert_eq!(grid.state_at(0.0, 1.00), Some(CellState::Occupied));
        assert_eq!(grid.state_at(0.0, 0.50), Some(CellState::Free));
    }

    #[test]
    fn front_scanner_offset_aligns_wall_across_a_right_turn() {
        let mount = Mount::mouse();
        let mut grid_pose1 = OccupancyGrid::centered(1.5, DEFAULT_CELL_M);
        let mut grid_pose2 = OccupancyGrid::centered(1.5, DEFAULT_CELL_M);

        // Pose 1 (heading 0°): scanner is at (0.000, +0.058). Hit 942 mm ahead -> (0.000, +1.000).
        grid_pose1.integrate_scan(Pose::default(), &mount, &[sample(270.0, 942)]);
        let wall_cell_1 = grid_pose1.cell_of(0.0, 1.00).unwrap();
        assert_eq!(
            grid_pose1.state(wall_cell_1.0, wall_cell_1.1),
            CellState::Occupied
        );

        // Pose 2 (heading +90°, 90° right turn in place): scanner swings to (+0.058, 0.000).
        // The same north wall at y = +1.000 is now 1000 mm to Mouse's left (raw 180°),
        // hitting (+0.058, +1.000) — the exact same row (y = 1.00 m) instead of shifting 6 cm!
        grid_pose2.integrate_scan(
            Pose {
                x_m: 0.0,
                y_m: 0.0,
                heading_deg: 90.0,
            },
            &mount,
            &[sample(180.0, 1000)],
        );
        let wall_cell_2 = grid_pose2.cell_of(0.058, 1.00).unwrap();
        assert_eq!(wall_cell_1.1, wall_cell_2.1);
        assert_eq!(
            grid_pose2.state(wall_cell_2.0, wall_cell_2.1),
            CellState::Occupied
        );
    }

    #[test]
    fn diagonal_ray_clears_interior_cells_and_finds_frontiers() {
        let mut mount = Mount::mouse();
        mount.forward_offset_m = 0.0;
        mount.masked_raw_deg.clear();
        let mut grid = OccupancyGrid::centered(0.5, 0.10);

        // 45° northeast ray (raw 315° when forward is 270°) hitting at 0.35 m -> (~0.247, ~0.247).
        grid.integrate_scan(Pose::default(), &mount, &[sample(315.0, 350)]);
        assert_eq!(grid.state_at(0.05, 0.05), Some(CellState::Free));
        assert_eq!(grid.state_at(0.15, 0.15), Some(CellState::Free));
        assert_eq!(grid.state_at(0.25, 0.25), Some(CellState::Occupied));
        assert!(!grid.frontiers().is_empty());
    }

    #[test]
    fn removing_an_obstacle_erodes_prior_occupied_cell_to_cleared_free() {
        let mut mount = Mount::mouse();
        mount.forward_offset_m = 0.0;
        mount.masked_raw_deg.clear();
        let mut grid = OccupancyGrid::centered(1.5, DEFAULT_CELL_M);

        // Five scans with a box face 0.40 m ahead saturate (0.0, 0.40) as Occupied.
        for _ in 0..5 {
            grid.integrate_scan(Pose::default(), &mount, &[sample(270.0, 400)]);
        }
        let (col, row) = grid.cell_of(0.0, 0.40).unwrap();
        assert_eq!(grid.state(col, row), CellState::Occupied);
        assert!(!grid.cleared_obstacle(col, row));

        // Remove the box so rays now pass through 0.40 m out to a wall at 1.10 m.
        for _ in 0..12 {
            grid.integrate_scan(Pose::default(), &mount, &[sample(270.0, 1100)]);
        }
        assert_eq!(grid.state(col, row), CellState::Free);
        assert!(grid.cleared_obstacle(col, row));
        assert_eq!(grid.cleared_obstacle_count(), 1);
        assert!(grid.change_age(col, row).unwrap() <= 4);
    }

    #[test]
    fn diagonal_ray_through_grid_corners_does_not_clear_point_touched_neighbors() {
        let mut mount = Mount::mouse();
        mount.forward_offset_m = 0.0;
        mount.masked_raw_deg.clear();
        let mut grid = OccupancyGrid::from_bounds(0.0, 0.50, 0.0, 0.50, 0.10);

        // Start at cell (0, 0) centre (0.05, 0.05) and shoot at +45° (raw 315°) for 424 mm,
        // passing straight through exact grid corners (0.10, 0.10), (0.20, 0.20), (0.30, 0.30)
        // to hit cell (3, 3) at (~0.35, ~0.35).
        let start = Pose {
            x_m: 0.05,
            y_m: 0.05,
            heading_deg: 0.0,
        };
        grid.integrate_scan(start, &mount, &[sample(315.0, 424)]);

        for i in 0..3 {
            assert_eq!(grid.state(i, i), CellState::Free, "diagonal ({i}, {i})");
        }
        assert_eq!(grid.state(3, 3), CellState::Occupied);

        // Off-diagonal cells touched only at a single 0D corner vertex must stay Unknown.
        for (c, r) in [(0, 1), (1, 0), (1, 2), (2, 1), (2, 3), (3, 2)] {
            assert_eq!(
                grid.state(c, r),
                CellState::Unknown,
                "point-grazed neighbor ({c}, {r}) should remain Unknown"
            );
        }
    }
}
