//! Coarse-to-fine 2D correlative scan-to-map matcher for aligning LD19 sweeps
//! against an existing `OccupancyGrid` without requiring ground-truth pose.
//!
//! Works directly on Mouse's 5 cm log-odds map, preserves the front scanner offset
//! (`Mount`), ignores rear-masked/missing rays, and reports an explicit acceptance
//! gate (`inlier_ratio`, `score`, `valid_hits`) so featureless scans never cause
//! wild pose jumps.

use std::collections::VecDeque;

use crate::comparison::bearing_deg;
use crate::ld19::Sample;
use crate::occupancy::{CellState, Mount, OccupancyGrid, Pose, RayKind};

const MAX_DIST_FIELD_M: f64 = 0.40;
const MIN_VALID_HITS: usize = 24;
const MIN_INLIER_RATIO: f64 = 0.45;
const MIN_MATCH_SCORE: f64 = 0.35;
const INLIER_DIST_M: f64 = 0.085;
const FREE_PENALTY: f64 = -0.18;
const COARSE_TOP_K: usize = 8;
const EXP_LUT_LEN: usize = 512;
const EXP_LUT_SCALE_F32: f32 = ((EXP_LUT_LEN - 1) as f64 / MAX_DIST_FIELD_M) as f32;
const MAX_DIST_EPS_F32: f32 = (MAX_DIST_FIELD_M - 1e-4) as f32;
const INLIER_DIST_F32: f32 = INLIER_DIST_M as f32;

/// Compact L1-resident lookup table for `exp(-d^2 * inv_two_sigma2)` over `[0, MAX_DIST_FIELD_M]`.
struct ExpLut([f32; EXP_LUT_LEN]);

impl ExpLut {
    fn new(inv_two_sigma2: f64) -> Self {
        let mut table = [0.0_f32; EXP_LUT_LEN];
        let step = MAX_DIST_FIELD_M / (EXP_LUT_LEN - 1) as f64;
        for (i, slot) in table.iter_mut().enumerate() {
            let d = i as f64 * step;
            *slot = (-d * d * inv_two_sigma2).exp() as f32;
        }
        Self(table)
    }
}

/// Bounded search window around an initial chassis pose prior.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SearchWindow {
    /// Half-width of translation search in `x` and `y` around the prior (metres).
    pub xy_radius_m: f64,
    /// Half-width of heading search around the prior (degrees, up to `180.0`).
    pub yaw_radius_deg: f64,
    /// Mild quadratic regularization pulling ties toward the prior (0.0 disables).
    pub prior_weight: f64,
}

impl SearchWindow {
    /// Ultra-tight window for 10 Hz continuous scan-to-map tracking while driving (`±0.14 m`, `±12°`).
    pub const fn continuous_track() -> Self {
        Self {
            xy_radius_m: 0.14,
            yaw_radius_deg: 12.0,
            prior_weight: 0.025,
        }
    }

    /// Tight window for continuous motion or single supervised steps (`±0.28 m`, `±25°`).
    pub const fn local_step() -> Self {
        Self {
            xy_radius_m: 0.28,
            yaw_radius_deg: 25.0,
            prior_weight: 0.015,
        }
    }

    /// Medium window for nominal 90° turns or hand-carried station moves (`±0.45 m`, `±105°`).
    pub const fn wide_turn() -> Self {
        Self {
            xy_radius_m: 0.45,
            yaw_radius_deg: 105.0,
            prior_weight: 0.008,
        }
    }

    /// Full 360° heading search when Mouse was rotated without an angle estimate.
    pub const fn full_yaw(xy_radius_m: f64) -> Self {
        Self {
            xy_radius_m,
            yaw_radius_deg: 180.0,
            prior_weight: 0.004,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScanMatchResult {
    pub prior: Pose,
    pub pose: Pose,
    pub delta_xy_m: f64,
    pub delta_deg: f64,
    /// Mean Gaussian wall-likelihood score across valid hits (`<= 1.0`).
    pub score: f64,
    /// Fraction of valid hits landing within `8.5 cm` of an occupied map cell.
    pub inlier_ratio: f64,
    pub valid_hits: usize,
    pub accepted: bool,
}

/// Precomputed Euclidean-approximated distance field to occupied cells on `grid`.
struct LikelihoodField {
    min_x_m: f64,
    min_y_m: f64,
    inv_cell_m: f64,
    cols: usize,
    rows: usize,
    /// Distance (metres) from each cell centre to nearest `CellState::Occupied` cell.
    dist_m: Vec<f32>,
    /// True where the cell is confirmed `CellState::Free` (used for subtle mismatch penalty).
    is_free: Vec<bool>,
    occupied_count: usize,
}

impl LikelihoodField {
    fn from_grid(grid: &OccupancyGrid) -> Self {
        let cols = grid.cols();
        let rows = grid.rows();
        let len = cols * rows;
        let cell_m = grid.cell_m();
        let mut dist_m = vec![MAX_DIST_FIELD_M as f32; len];
        let mut is_free = vec![false; len];
        let mut queue = VecDeque::new();
        let mut occupied_count = 0usize;

        for r in 0..rows {
            for c in 0..cols {
                let idx = r * cols + c;
                match grid.state(c, r) {
                    CellState::Occupied => {
                        dist_m[idx] = 0.0;
                        queue.push_back((c, r));
                        occupied_count += 1;
                    }
                    CellState::Free => {
                        is_free[idx] = true;
                    }
                    CellState::Unknown => {}
                }
            }
        }

        // Fast 8-connected Dijkstra-like distance propagation capped at `MAX_DIST_FIELD_M`.
        let step_card = cell_m as f32;
        let step_diag = (cell_m * std::f64::consts::SQRT_2) as f32;
        let max_d = MAX_DIST_FIELD_M as f32;

        while let Some((c, r)) = queue.pop_front() {
            let base = dist_m[r * cols + c];
            if base >= max_d {
                continue;
            }
            for dr in -1_isize..=1 {
                for dc in -1_isize..=1 {
                    if dc == 0 && dr == 0 {
                        continue;
                    }
                    let nc = c as isize + dc;
                    let nr = r as isize + dr;
                    if nc < 0 || nr < 0 || nc as usize >= cols || nr as usize >= rows {
                        continue;
                    }
                    let step = if dc != 0 && dr != 0 {
                        step_diag
                    } else {
                        step_card
                    };
                    let nd = base + step;
                    if nd >= max_d {
                        continue;
                    }
                    let nidx = nr as usize * cols + nc as usize;
                    if nd + 1e-5 < dist_m[nidx] {
                        dist_m[nidx] = nd;
                        queue.push_back((nc as usize, nr as usize));
                    }
                }
            }
        }

        Self {
            min_x_m: grid.min_x_m(),
            min_y_m: grid.min_y_m(),
            inv_cell_m: 1.0 / cell_m,
            cols,
            rows,
            dist_m,
            is_free,
            occupied_count,
        }
    }

    /// Evaluate rotated points already scaled into grid-cell offsets `(rx * inv_cell_m, ry * inv_cell_m)`.
    fn eval_rotated_grid(
        &self,
        rotated_grid: &[(f32, f32)],
        cx: f64,
        cy: f64,
        lut: &ExpLut,
    ) -> (f64, usize) {
        let cgx = ((cx - self.min_x_m) * self.inv_cell_m - 0.5) as f32;
        let cgy = ((cy - self.min_y_m) * self.inv_cell_m - 0.5) as f32;
        let max_gx = (self.cols.saturating_sub(1)) as f32;
        let max_gy = (self.rows.saturating_sub(1)) as f32;
        let cols = self.cols;
        let rows = self.rows;
        let dist_m = self.dist_m.as_slice();
        let is_free = self.is_free.as_slice();
        let free_pen = FREE_PENALTY as f32;

        let mut sum = 0.0_f32;
        let mut inliers = 0usize;
        for &(rx, ry) in rotated_grid {
            let gx = cgx + rx;
            let gy = cgy + ry;
            if gx >= 0.0 && gy >= 0.0 && gx < max_gx && gy < max_gy {
                let c0 = gx as usize;
                let r0 = gy as usize;
                let tx = gx - c0 as f32;
                let ty = gy - r0 as f32;
                let i00 = r0 * cols + c0;
                let i01 = i00 + cols;
                let d00 = dist_m[i00];
                let d10 = dist_m[i00 + 1];
                let d01 = dist_m[i01];
                let d11 = dist_m[i01 + 1];
                let d0 = d00 + (d10 - d00) * tx;
                let d1 = d01 + (d11 - d01) * tx;
                let d = d0 + (d1 - d0) * ty;
                if d < MAX_DIST_EPS_F32 {
                    if d <= INLIER_DIST_F32 {
                        inliers += 1;
                    }
                    let idx = ((d * EXP_LUT_SCALE_F32) as usize).min(EXP_LUT_LEN - 1);
                    sum += lut.0[idx];
                } else {
                    let nc = (gx + 0.5) as usize;
                    let nr = (gy + 0.5) as usize;
                    if nc < cols && nr < rows && is_free[nr * cols + nc] {
                        sum += free_pen;
                    }
                }
            }
        }
        (f64::from(sum) / rotated_grid.len().max(1) as f64, inliers)
    }
}

fn chassis_local_hits(mount: &Mount, samples: &[Sample]) -> Vec<(f64, f64)> {
    let mut hits = Vec::with_capacity(samples.len());
    for &s in samples {
        if let RayKind::Hit {
            bearing_deg: b,
            range_m,
        } = mount.classify(s)
        {
            let (sb, cb) = b.to_radians().sin_cos();
            let lx = mount.right_offset_m + range_m * sb;
            let ly = mount.forward_offset_m + range_m * cb;
            hits.push((lx, ly));
        }
    }
    hits
}

fn rotate_hits_grid(
    local_hits: &[(f64, f64)],
    heading_deg: f64,
    inv_cell_m: f64,
    out: &mut Vec<(f32, f32)>,
) {
    out.clear();
    let (sh, ch) = heading_deg.to_radians().sin_cos();
    let sh_s = sh * inv_cell_m;
    let ch_s = ch * inv_cell_m;
    for &(lx, ly) in local_hits {
        out.push((
            (lx * ch_s + ly * sh_s) as f32,
            (-lx * sh_s + ly * ch_s) as f32,
        ));
    }
}

fn normalize_deg(deg: f64) -> f64 {
    let d = (deg + 180.0).rem_euclid(360.0) - 180.0;
    if d == -180.0 { 180.0 } else { d }
}

fn prior_penalty(pose: Pose, prior: Pose, window: SearchWindow) -> f64 {
    if window.prior_weight <= 0.0 {
        return 0.0;
    }
    let dx = pose.x_m - prior.x_m;
    let dy = pose.y_m - prior.y_m;
    let dtheta = bearing_deg(pose.heading_deg, prior.heading_deg);
    let xy_norm = if window.xy_radius_m > 1e-6 {
        (dx * dx + dy * dy) / (window.xy_radius_m * window.xy_radius_m)
    } else {
        0.0
    };
    let yaw_norm = if window.yaw_radius_deg > 1e-6 {
        (dtheta * dtheta) / (window.yaw_radius_deg * window.yaw_radius_deg)
    } else {
        0.0
    };
    window.prior_weight * (xy_norm + 0.5 * yaw_norm)
}

/// Align `samples` against `grid` starting from `prior` within `window`.
pub fn match_scan_to_grid(
    grid: &OccupancyGrid,
    mount: &Mount,
    samples: &[Sample],
    prior: Pose,
    window: SearchWindow,
) -> ScanMatchResult {
    let local_hits = chassis_local_hits(mount, samples);
    let valid_hits = local_hits.len();
    if valid_hits < MIN_VALID_HITS {
        return ScanMatchResult {
            prior,
            pose: prior,
            delta_xy_m: 0.0,
            delta_deg: 0.0,
            score: 0.0,
            inlier_ratio: 0.0,
            valid_hits,
            accepted: false,
        };
    }

    let field = LikelihoodField::from_grid(grid);
    if field.occupied_count < 8 {
        return ScanMatchResult {
            prior,
            pose: prior,
            delta_xy_m: 0.0,
            delta_deg: 0.0,
            score: 0.0,
            inlier_ratio: 0.0,
            valid_hits,
            accepted: false,
        };
    }

    // Subsample evenly during coarse (~120 rays) and medium (~160 rays) stages for real-time
    // Pi 5 latency, then use 100% of valid rays during Stage 3 fine refinement.
    let stride = (valid_hits / 120).max(1);
    let coarse_hits: Vec<(f64, f64)> = local_hits.iter().step_by(stride).copied().collect();
    let med_stride = (valid_hits / 160).max(1);
    let med_hits: Vec<(f64, f64)> = local_hits.iter().step_by(med_stride).copied().collect();

    let xy_r = window.xy_radius_m.max(0.0);
    let yaw_r = window.yaw_radius_deg.clamp(0.0, 180.0);

    // Stage 1: Coarse search across the full window (3° yaw steps, 4 cm xy steps, sigma = 8 cm).
    let coarse_xy_step = 0.04;
    let coarse_yaw_step = 3.0;
    let n_xy = (xy_r / coarse_xy_step).ceil() as isize;
    let n_yaw = (yaw_r / coarse_yaw_step).ceil() as isize;
    let lut_coarse = ExpLut::new(1.0 / (2.0 * 0.08 * 0.08));
    let mut rotated: Vec<(f32, f32)> = Vec::with_capacity(valid_hits);

    let mut top_peaks: Vec<(f64, Pose)> = Vec::with_capacity(COARSE_TOP_K + 1);
    for iy in -n_yaw..=n_yaw {
        let d_yaw = (iy as f64 * coarse_yaw_step).clamp(-yaw_r, yaw_r);
        if yaw_r >= 179.9 && iy == n_yaw {
            continue; // Avoid double-visiting ±180°.
        }
        let heading = normalize_deg(prior.heading_deg + d_yaw);
        rotate_hits_grid(&coarse_hits, heading, field.inv_cell_m, &mut rotated);

        for ix in -n_xy..=n_xy {
            let dx = (ix as f64 * coarse_xy_step).clamp(-xy_r, xy_r);
            for iz in -n_xy..=n_xy {
                let dy = (iz as f64 * coarse_xy_step).clamp(-xy_r, xy_r);
                if dx * dx + dy * dy > (xy_r + coarse_xy_step) * (xy_r + coarse_xy_step) {
                    continue;
                }
                let cand = Pose {
                    x_m: prior.x_m + dx,
                    y_m: prior.y_m + dy,
                    heading_deg: heading,
                };
                let (raw_score, _) =
                    field.eval_rotated_grid(&rotated, cand.x_m, cand.y_m, &lut_coarse);
                let obj = raw_score - prior_penalty(cand, prior, window);

                if top_peaks.len() < COARSE_TOP_K || obj > top_peaks.last().unwrap().0 {
                    // Replace nearby peak if within 6 cm & 6°, otherwise insert and trim.
                    if let Some(existing) = top_peaks.iter_mut().find(|(_, p)| {
                        (p.x_m - cand.x_m).hypot(p.y_m - cand.y_m) < 0.06
                            && bearing_deg(p.heading_deg, cand.heading_deg).abs() < 6.0
                    }) {
                        if obj > existing.0 {
                            *existing = (obj, cand);
                        }
                    } else {
                        top_peaks.push((obj, cand));
                    }
                    top_peaks.sort_by(|a, b| b.0.total_cmp(&a.0));
                    top_peaks.truncate(COARSE_TOP_K);
                }
            }
        }
    }
    if top_peaks.is_empty() {
        top_peaks.push((f64::NEG_INFINITY, prior));
    }

    // Stage 2: Medium refinement around each top coarse peak (0.5° yaw, 1.5 cm xy, ~160 rays).
    let lut_med = ExpLut::new(1.0 / (2.0 * 0.045 * 0.045));
    let mut best_med_obj = f64::NEG_INFINITY;
    let mut best_med = top_peaks[0].1;

    for &(_, seed_pose) in &top_peaks {
        for iy in -6_isize..=6 {
            let heading = normalize_deg(seed_pose.heading_deg + iy as f64 * 0.5);
            if bearing_deg(heading, prior.heading_deg).abs() > yaw_r + 1.0 {
                continue;
            }
            rotate_hits_grid(&med_hits, heading, field.inv_cell_m, &mut rotated);
            for ix in -3_isize..=3 {
                let x = seed_pose.x_m + ix as f64 * 0.015;
                for iz in -3_isize..=3 {
                    let y = seed_pose.y_m + iz as f64 * 0.015;
                    if (x - prior.x_m).hypot(y - prior.y_m) > xy_r + 0.02 {
                        continue;
                    }
                    let cand = Pose {
                        x_m: x,
                        y_m: y,
                        heading_deg: heading,
                    };
                    let (raw, _) = field.eval_rotated_grid(&rotated, x, y, &lut_med);
                    let obj = raw - prior_penalty(cand, prior, window);
                    if obj > best_med_obj {
                        best_med_obj = obj;
                        best_med = cand;
                    }
                }
            }
        }
    }

    // Stage 3: Fine refinement (0.15° yaw, 5 mm xy, sigma = 4.2 cm, all valid rays).
    let lut_fine = ExpLut::new(1.0 / (2.0 * 0.042 * 0.042));
    let mut best_obj = f64::NEG_INFINITY;
    let mut best_pose = best_med;
    let mut best_score = 0.0;
    let mut best_inliers = 0usize;

    for iy in -5_isize..=5 {
        let heading = normalize_deg(best_med.heading_deg + iy as f64 * 0.15);
        if bearing_deg(heading, prior.heading_deg).abs() > yaw_r + 0.5 {
            continue;
        }
        rotate_hits_grid(&local_hits, heading, field.inv_cell_m, &mut rotated);
        for ix in -3_isize..=3 {
            let x = best_med.x_m + ix as f64 * 0.005;
            for iz in -3_isize..=3 {
                let y = best_med.y_m + iz as f64 * 0.005;
                if (x - prior.x_m).hypot(y - prior.y_m) > xy_r + 0.01 {
                    continue;
                }
                let cand = Pose {
                    x_m: x,
                    y_m: y,
                    heading_deg: heading,
                };
                let (raw, inliers) = field.eval_rotated_grid(&rotated, x, y, &lut_fine);
                let obj = raw - prior_penalty(cand, prior, window);
                if obj > best_obj {
                    best_obj = obj;
                    best_pose = cand;
                    best_score = raw;
                    best_inliers = inliers;
                }
            }
        }
    }

    let inlier_ratio = best_inliers as f64 / valid_hits as f64;
    let accepted = inlier_ratio >= MIN_INLIER_RATIO && best_score >= MIN_MATCH_SCORE;
    let final_pose = if accepted { best_pose } else { prior };
    let delta_xy_m = (final_pose.x_m - prior.x_m).hypot(final_pose.y_m - prior.y_m);
    let delta_deg = bearing_deg(final_pose.heading_deg, prior.heading_deg);

    ScanMatchResult {
        prior,
        pose: final_pose,
        delta_xy_m,
        delta_deg,
        score: best_score,
        inlier_ratio,
        valid_hits,
        accepted,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::occupancy::DEFAULT_CELL_M;
    use crate::patrol::{DynamicRoom, RoomLayout};

    #[test]
    fn recovers_translation_and_rotation_error_in_simulated_room() {
        let mount = Mount::mouse();
        let room = DynamicRoom::from_layout(RoomLayout::TwoBoxes);
        let mut grid = OccupancyGrid::centered(2.5, DEFAULT_CELL_M);

        // Build initial map from 2 starting orientations so walls and boxes are solid.
        let p0 = Pose {
            x_m: 0.0,
            y_m: -0.35,
            heading_deg: 0.0,
        };
        let p1 = Pose {
            x_m: 0.0,
            y_m: -0.35,
            heading_deg: 90.0,
        };
        for p in [p0, p1] {
            let scan = room.simulate_scan(p, &mount);
            for _ in 0..3 {
                grid.integrate_scan(p, &mount, &scan);
            }
        }

        // True moved pose after a step + turn, given a deliberately corrupted odometry prior
        // (+12 cm x, -9 cm y, -14° heading error).
        let true_pose = Pose {
            x_m: -0.25,
            y_m: -0.10,
            heading_deg: 42.0,
        };
        let noisy_prior = Pose {
            x_m: true_pose.x_m + 0.12,
            y_m: true_pose.y_m - 0.09,
            heading_deg: true_pose.heading_deg - 14.0,
        };
        let live_scan = room.simulate_scan(true_pose, &mount);

        let m = match_scan_to_grid(
            &grid,
            &mount,
            &live_scan,
            noisy_prior,
            SearchWindow::local_step(),
        );
        assert!(m.accepted, "expected accepted match, got {m:?}");
        let pos_err_m = (m.pose.x_m - true_pose.x_m).hypot(m.pose.y_m - true_pose.y_m);
        let yaw_err_deg = bearing_deg(m.pose.heading_deg, true_pose.heading_deg).abs();
        assert!(
            pos_err_m < 0.025,
            "position error {:.1} mm too large (got {:?}, true {:?})",
            pos_err_m * 1000.0,
            m.pose,
            true_pose
        );
        assert!(
            yaw_err_deg < 1.5,
            "heading error {:.2}° too large (got {:?}, true {:?})",
            yaw_err_deg,
            m.pose,
            true_pose
        );
    }

    #[test]
    fn recovers_large_right_turn_from_zero_heading_prior() {
        let mount = Mount::mouse();
        let room = DynamicRoom::from_layout(RoomLayout::TwoBoxes);
        let mut grid = OccupancyGrid::centered(2.5, DEFAULT_CELL_M);

        let p0 = Pose {
            x_m: 0.0,
            y_m: -0.35,
            heading_deg: 0.0,
        };
        let s0 = room.simulate_scan(p0, &mount);
        for _ in 0..3 {
            grid.integrate_scan(p0, &mount, &s0);
        }

        let turned = Pose {
            x_m: 0.03,
            y_m: -0.33,
            heading_deg: 86.7,
        };
        let s1 = room.simulate_scan(turned, &mount);
        let m = match_scan_to_grid(&grid, &mount, &s1, p0, SearchWindow::wide_turn());
        assert!(m.accepted, "expected accepted turn match, got {m:?}");
        let pos_err_m = (m.pose.x_m - turned.x_m).hypot(m.pose.y_m - turned.y_m);
        let yaw_err_deg = bearing_deg(m.pose.heading_deg, turned.heading_deg).abs();
        assert!(pos_err_m < 0.025, "pos_err={:.1} mm", pos_err_m * 1000.0);
        assert!(yaw_err_deg < 1.0, "yaw_err={yaw_err_deg:.2}°");
    }

    #[test]
    fn rejects_empty_scan_or_empty_map_without_moving_prior() {
        let mount = Mount::mouse();
        let empty_grid = OccupancyGrid::centered(2.0, DEFAULT_CELL_M);
        let prior = Pose {
            x_m: 0.1,
            y_m: 0.2,
            heading_deg: 15.0,
        };
        let m = match_scan_to_grid(&empty_grid, &mount, &[], prior, SearchWindow::local_step());
        assert!(!m.accepted);
        assert_eq!(m.pose, prior);
    }
}
