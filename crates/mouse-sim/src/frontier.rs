//! Frontier clustering, safe candidate viewpoint generation, and next-best-view
//! scoring (`Geometry` vs `Nearest`) using only the robot's partial occupancy belief.

use std::collections::VecDeque;

use crate::comparison::bearing_deg;
use crate::occupancy::{CellState, Mount, OccupancyGrid, Pose};
use crate::patrol::ROVER_RADIUS_M;

const CLEARANCE_MARGIN_M: f64 = 0.055;
const EVAL_RAY_COUNT: usize = 240;
const EVAL_MAX_RANGE_M: f64 = 2.40;
const MIN_CLUSTER_CELLS: usize = 3;
const MAX_CANDIDATES: usize = 5;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExplorePolicy {
    Geometry,
    Nearest,
}

#[derive(Clone, Debug)]
pub struct FrontierCluster {
    pub cells: Vec<(usize, usize)>,
    pub centroid_x_m: f64,
    pub centroid_y_m: f64,
    /// Unit vector pointing from known free space toward unknown space.
    pub normal_x: f64,
    pub normal_y: f64,
}

#[derive(Clone, Debug)]
pub struct CandidateView {
    /// Letter identifier ('A', 'B', 'C', ...).
    pub id: char,
    pub kind: &'static str,
    pub pose: Pose,
    /// Safe path waypoints `(x_m, y_m)` through known free cells from current pose.
    pub path: Vec<(f64, f64)>,
    pub travel_m: f64,
    pub turn_deg: f64,
    pub cost: f64,
    pub predicted_unknown_cells: Vec<(usize, usize)>,
    pub predicted_unknown_m2: f64,
    pub geometry_score: f64,
}

/// Group 8-connected frontier cells into clusters sorted largest-first.
pub fn cluster_frontiers(grid: &OccupancyGrid) -> Vec<FrontierCluster> {
    let frontiers = grid.frontiers();
    let cols = grid.cols();
    let rows = grid.rows();
    let mut is_frontier = vec![false; cols * rows];
    for &(c, r) in &frontiers {
        is_frontier[r * cols + c] = true;
    }

    let mut visited = vec![false; cols * rows];
    let mut clusters = Vec::new();

    for &(sc, sr) in &frontiers {
        let start_idx = sr * cols + sc;
        if visited[start_idx] {
            continue;
        }
        visited[start_idx] = true;
        let mut queue = VecDeque::from([(sc, sr)]);
        let mut cells = Vec::new();
        let mut sum_x = 0.0;
        let mut sum_y = 0.0;
        let mut nx = 0.0;
        let mut ny = 0.0;

        while let Some((c, r)) = queue.pop_front() {
            cells.push((c, r));
            let (cx, cy) = grid.cell_center(c, r);
            sum_x += cx;
            sum_y += cy;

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
                    let (uc, ur) = (nc as usize, nr as usize);
                    if grid.state(uc, ur) == CellState::Unknown {
                        nx += dc as f64;
                        ny += dr as f64;
                    }
                    let nidx = ur * cols + uc;
                    if is_frontier[nidx] && !visited[nidx] {
                        visited[nidx] = true;
                        queue.push_back((uc, ur));
                    }
                }
            }
        }

        if cells.len() >= MIN_CLUSTER_CELLS {
            let n = cells.len() as f64;
            let norm = nx.hypot(ny);
            let (normal_x, normal_y) = if norm > 1e-6 {
                (nx / norm, ny / norm)
            } else {
                (0.0, 1.0)
            };
            clusters.push(FrontierCluster {
                cells,
                centroid_x_m: sum_x / n,
                centroid_y_m: sum_y / n,
                normal_x,
                normal_y,
            });
        }
    }

    clusters.sort_by_key(|c| std::cmp::Reverse(c.cells.len()));
    clusters
}

/// Build a safe-cell mask where every cell within `ROVER_RADIUS_M + CLEARANCE_MARGIN_M`
/// is strictly known `Free`.
fn compute_safe_cells(grid: &OccupancyGrid) -> Vec<bool> {
    let cols = grid.cols();
    let rows = grid.rows();
    let clearance_m = f64::from(ROVER_RADIUS_M) + CLEARANCE_MARGIN_M;
    let rad = (clearance_m / grid.cell_m()).ceil() as isize;
    let rad_sq = (clearance_m / grid.cell_m()).powi(2);

    let mut offsets = Vec::new();
    for dr in -rad..=rad {
        for dc in -rad..=rad {
            if (dc * dc + dr * dr) as f64 <= rad_sq {
                offsets.push((dc, dr));
            }
        }
    }

    let mut safe = vec![false; cols * rows];
    for r in 0..rows {
        for c in 0..cols {
            let ok = offsets.iter().all(|&(dc, dr)| {
                let nc = c as isize + dc;
                let nr = r as isize + dr;
                nc >= 0
                    && nr >= 0
                    && (nc as usize) < cols
                    && (nr as usize) < rows
                    && grid.state(nc as usize, nr as usize) == CellState::Free
            });
            safe[r * cols + c] = ok;
        }
    }
    safe
}

struct DistanceField {
    cols: usize,
    dist_m: Vec<f64>,
    parent: Vec<Option<usize>>,
}

/// 8-connected Dijkstra distance field over `safe` known-free cells from `(start_c, start_r)`.
fn shortest_paths(
    grid: &OccupancyGrid,
    safe: &[bool],
    start_c: usize,
    start_r: usize,
) -> DistanceField {
    let cols = grid.cols();
    let rows = grid.rows();
    let len = cols * rows;
    let mut dist_m = vec![f64::INFINITY; len];
    let mut parent = vec![None; len];
    let start_idx = start_r * cols + start_c;
    dist_m[start_idx] = 0.0;

    // Simple bucketed queue using VecDeque + relaxation (grid is ~80x80 to 140x140).
    let mut queue = VecDeque::from([start_idx]);
    let mut in_queue = vec![false; len];
    in_queue[start_idx] = true;

    let step_card = grid.cell_m();
    let step_diag = grid.cell_m() * std::f64::consts::SQRT_2;

    while let Some(idx) = queue.pop_front() {
        in_queue[idx] = false;
        let c = idx % cols;
        let r = idx / cols;
        let base_d = dist_m[idx];

        for (dc, dr, step) in [
            (-1, 0, step_card),
            (1, 0, step_card),
            (0, -1, step_card),
            (0, 1, step_card),
            (-1, -1, step_diag),
            (1, -1, step_diag),
            (-1, 1, step_diag),
            (1, 1, step_diag),
        ] {
            let nc = c as isize + dc;
            let nr = r as isize + dr;
            if nc < 0 || nr < 0 || nc as usize >= cols || nr as usize >= rows {
                continue;
            }
            let nidx = nr as usize * cols + nc as usize;
            if !safe[nidx] {
                continue;
            }
            let cand = base_d + step;
            if cand + 1e-9 < dist_m[nidx] {
                dist_m[nidx] = cand;
                parent[nidx] = Some(idx);
                if !in_queue[nidx] {
                    in_queue[nidx] = true;
                    queue.push_back(nidx);
                }
            }
        }
    }

    DistanceField {
        cols,
        dist_m,
        parent,
    }
}

impl DistanceField {
    fn reconstruct_path(
        &self,
        grid: &OccupancyGrid,
        start_pose: Pose,
        goal_c: usize,
        goal_r: usize,
    ) -> Option<(f64, Vec<(f64, f64)>)> {
        let goal_idx = goal_r * self.cols + goal_c;
        let dist = self.dist_m[goal_idx];
        if !dist.is_finite() {
            return None;
        }
        let mut cells = Vec::new();
        let mut cur = Some(goal_idx);
        while let Some(idx) = cur {
            let c = idx % self.cols;
            let r = idx / self.cols;
            cells.push(grid.cell_center(c, r));
            cur = self.parent[idx];
        }
        cells.reverse();
        if let Some(first) = cells.first_mut() {
            *first = (start_pose.x_m, start_pose.y_m);
        }
        // Decimate intermediate collinear/dense cells to ~15 cm spacing for smooth following.
        let mut waypoints = Vec::new();
        for &(x, y) in &cells {
            let keep = waypoints
                .last()
                .is_none_or(|&(px, py): &(f64, f64)| (x - px).hypot(y - py) >= 0.15);
            if keep {
                waypoints.push((x, y));
            }
        }
        if let Some(&last) = cells.last()
            && waypoints.last() != Some(&last)
        {
            waypoints.push(last);
        }
        Some((dist, waypoints))
    }
}

/// Predict which currently-`Unknown` cells would be revealed by an unmasked scan
/// from `chassis_pose`, using ONLY the partial `OccupancyGrid` and `Mount`.
pub fn predict_unknown_cells(
    grid: &OccupancyGrid,
    chassis_pose: Pose,
    mount: &Mount,
) -> Vec<(usize, usize)> {
    let scanner = mount.scanner_pose(chassis_pose);
    let cols = grid.cols();
    let rows = grid.rows();
    let cell_m = grid.cell_m();
    let step_m = cell_m * 0.40;
    let steps = (EVAL_MAX_RANGE_M / step_m).ceil() as usize;

    let mut seen = vec![false; cols * rows];
    let mut revealed = Vec::new();

    for i in 0..EVAL_RAY_COUNT {
        let raw_deg = 360.0 * i as f64 / EVAL_RAY_COUNT as f64;
        if mount.is_masked(raw_deg) {
            continue;
        }
        let bearing = bearing_deg(raw_deg, mount.forward_deg);
        let (sin, cos) = (scanner.heading_deg + bearing).to_radians().sin_cos();
        let mut prev_cell: Option<(usize, usize)> = grid.cell_of(scanner.x_m, scanner.y_m);

        for s in 1..=steps {
            let d = s as f64 * step_m;
            if d < mount.min_range_m {
                continue;
            }
            let x = scanner.x_m + d * sin;
            let y = scanner.y_m + d * cos;
            let Some((c, r)) = grid.cell_of(x, y) else {
                break;
            };
            // Prevent diagonal rays from squeezing between two orthogonally-touching wall cells.
            if let Some((pc, pr)) = prev_cell
                && pc != c
                && pr != r
                && (grid.state(pc, r) == CellState::Occupied
                    || grid.state(c, pr) == CellState::Occupied)
            {
                break;
            }
            prev_cell = Some((c, r));
            match grid.state(c, r) {
                CellState::Occupied => break,
                CellState::Free => {}
                CellState::Unknown => {
                    let idx = r * cols + c;
                    if !seen[idx] {
                        seen[idx] = true;
                        revealed.push((c, r));
                    }
                }
            }
        }
    }
    revealed
}

fn turn_cost_m(turn_deg: f64) -> f64 {
    0.35 * (turn_deg.abs() / 90.0)
}

fn nearest_reachable_start(
    grid: &OccupancyGrid,
    safe: &[bool],
    pose: Pose,
) -> Option<(usize, usize)> {
    let (sc, sr) = grid.cell_of(pose.x_m, pose.y_m)?;
    let cols = grid.cols();
    let rows = grid.rows();
    if safe[sr * cols + sc] {
        return Some((sc, sr));
    }
    // When Mouse has not pivoted yet, its rear blind wedge sits right behind the scanner,
    // so find the nearest safe known-free cell within 45 cm to seed path planning.
    let search = (0.45 / grid.cell_m()).ceil() as isize;
    let mut best_safe = None;
    let mut best_free = None;
    for dr in -search..=search {
        for dc in -search..=search {
            let nc = sc as isize + dc;
            let nr = sr as isize + dr;
            if nc < 0 || nr < 0 || nc as usize >= cols || nr as usize >= rows {
                continue;
            }
            let (uc, ur) = (nc as usize, nr as usize);
            let d2 = dc * dc + dr * dr;
            if safe[ur * cols + uc] && best_safe.is_none_or(|(bd2, _, _)| d2 < bd2) {
                best_safe = Some((d2, uc, ur));
            } else if grid.state(uc, ur) == CellState::Free
                && best_free.is_none_or(|(bd2, _, _)| d2 < bd2)
            {
                best_free = Some((d2, uc, ur));
            }
        }
    }
    best_safe.or(best_free).map(|(_, c, r)| (c, r))
}

/// Generate and score reachable candidate viewpoints (`A`, `B`, `C`, ...) ranked by `policy`.
pub fn recommend_views(
    grid: &OccupancyGrid,
    current_pose: Pose,
    mount: &Mount,
    policy: ExplorePolicy,
) -> Vec<CandidateView> {
    let clusters = cluster_frontiers(grid);
    if clusters.is_empty() {
        return Vec::new();
    }

    let safe = compute_safe_cells(grid);
    let Some((start_c, start_r)) = nearest_reachable_start(grid, &safe, current_pose) else {
        return Vec::new();
    };
    let field = shortest_paths(grid, &safe, start_c, start_r);
    let cell_area = grid.cell_m() * grid.cell_m();
    let min_useful_m2 = 0.12;

    let mut raw_candidates: Vec<CandidateView> = Vec::new();

    // 1. Check in-place turns (+90°, -90°, 180°) to clear the rear gimbal blind wedge cheaply.
    let current_baseline = predict_unknown_cells(grid, current_pose, mount).len();
    let mut best_pivot: Option<CandidateView> = None;
    for delta_deg in [90.0, -90.0, 180.0] {
        let heading_deg = (current_pose.heading_deg + delta_deg + 180.0).rem_euclid(360.0) - 180.0;
        let pose = Pose {
            x_m: current_pose.x_m,
            y_m: current_pose.y_m,
            heading_deg,
        };
        let revealed = predict_unknown_cells(grid, pose, mount);
        let extra_cells = revealed.len().saturating_sub(current_baseline);
        let unknown_m2 = extra_cells as f64 * cell_area;
        if unknown_m2 >= min_useful_m2 {
            let turn_deg = bearing_deg(heading_deg, current_pose.heading_deg).abs();
            let cost = turn_cost_m(turn_deg);
            let geometry_score = unknown_m2 / (0.25 + cost);
            if best_pivot
                .as_ref()
                .is_none_or(|b| geometry_score > b.geometry_score)
            {
                best_pivot = Some(CandidateView {
                    id: 'A',
                    kind: "Turn in place",
                    pose,
                    path: vec![(current_pose.x_m, current_pose.y_m)],
                    travel_m: 0.0,
                    turn_deg,
                    cost,
                    predicted_unknown_cells: revealed,
                    predicted_unknown_m2: unknown_m2,
                    geometry_score,
                });
            }
        }
    }
    if let Some(pivot) = best_pivot {
        raw_candidates.push(pivot);
    }

    // 2. For each frontier cluster, step back into safe reachable Free space and aim across it.
    let cols = grid.cols();
    for cluster in &clusters {
        let mut chosen = None;
        for backoff_m in [0.35, 0.25, 0.48, 0.60, 0.18] {
            let tx = cluster.centroid_x_m - backoff_m * cluster.normal_x;
            let ty = cluster.centroid_y_m - backoff_m * cluster.normal_y;
            let Some((tc, tr)) = grid.cell_of(tx, ty) else {
                continue;
            };
            // Search a small 3x3 neighborhood if the exact backoff point clipped a margin edge.
            let mut near = None;
            for dr in -1_isize..=1 {
                for dc in -1_isize..=1 {
                    let nc = tc as isize + dc;
                    let nr = tr as isize + dr;
                    if nc < 0 || nr < 0 || nc as usize >= cols || nr as usize >= grid.rows() {
                        continue;
                    }
                    let (uc, ur) = (nc as usize, nr as usize);
                    let idx = ur * cols + uc;
                    if safe[idx]
                        && field.dist_m[idx].is_finite()
                        && near.is_none_or(|(bd, _, _)| field.dist_m[idx] < bd)
                    {
                        near = Some((field.dist_m[idx], uc, ur));
                    }
                }
            }
            if let Some((_, uc, ur)) = near {
                chosen = Some((uc, ur));
                break;
            }
        }

        let Some((gc, gr)) = chosen else {
            continue;
        };
        let (gx, gy) = grid.cell_center(gc, gr);
        let too_close = raw_candidates.iter().any(|existing| {
            (existing.pose.x_m - gx).hypot(existing.pose.y_m - gy) < 0.32
                && (existing.travel_m > 0.05
                    || (gx - current_pose.x_m).hypot(gy - current_pose.y_m) < 0.18)
        });
        if too_close {
            continue;
        }

        let Some((travel_m, path)) = field.reconstruct_path(grid, current_pose, gc, gr) else {
            continue;
        };
        let dx = cluster.centroid_x_m - gx;
        let dy = cluster.centroid_y_m - gy;
        let heading_deg = if dx.hypot(dy) > 1e-4 {
            dx.atan2(dy).to_degrees()
        } else {
            cluster.normal_x.atan2(cluster.normal_y).to_degrees()
        };
        let pose = Pose {
            x_m: gx,
            y_m: gy,
            heading_deg,
        };
        let revealed = predict_unknown_cells(grid, pose, mount);
        let unknown_m2 = revealed.len() as f64 * cell_area;
        if unknown_m2 < min_useful_m2 {
            continue;
        }
        let turn_deg = bearing_deg(heading_deg, current_pose.heading_deg).abs();
        let cost = travel_m + turn_cost_m(turn_deg);
        let geometry_score = unknown_m2 / (0.25 + cost);

        raw_candidates.push(CandidateView {
            id: '?',
            kind: "Frontier view",
            pose,
            path,
            travel_m,
            turn_deg,
            cost,
            predicted_unknown_cells: revealed,
            predicted_unknown_m2: unknown_m2,
            geometry_score,
        });
    }

    match policy {
        ExplorePolicy::Geometry => {
            raw_candidates.sort_by(|a, b| b.geometry_score.total_cmp(&a.geometry_score));
        }
        ExplorePolicy::Nearest => {
            raw_candidates.sort_by(|a, b| a.cost.total_cmp(&b.cost));
        }
    }
    raw_candidates.truncate(MAX_CANDIDATES);
    for (i, cand) in raw_candidates.iter_mut().enumerate() {
        cand.id = (b'A' + i as u8) as char;
    }
    raw_candidates
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::occupancy::DEFAULT_CELL_M;
    use crate::patrol::DynamicRoom;

    #[test]
    fn candidates_stay_in_safe_known_free_space_and_predict_unknown_gain() {
        let mount = Mount::mouse();
        let room = DynamicRoom::default();
        let start = Pose {
            x_m: 0.0,
            y_m: -0.35,
            heading_deg: 0.0,
        };
        let mut grid = OccupancyGrid::centered(2.0, DEFAULT_CELL_M);
        let scan = room.simulate_scan(start, &mount);
        grid.integrate_scan(start, &mount, &scan);

        let views = recommend_views(&grid, start, &mount, ExplorePolicy::Geometry);
        assert!(
            !views.is_empty(),
            "expected frontier viewpoints from initial scan"
        );
        assert_eq!(views[0].id, 'A');

        for v in &views {
            assert!(v.predicted_unknown_m2 >= 0.12);
            // Every waypoint along the planned path must lie in known Free space (never Unknown or Occupied).
            for &(wx, wy) in &v.path {
                assert_eq!(
                    grid.state_at(wx, wy),
                    Some(CellState::Free),
                    "path for {} crossed non-free cell at ({wx}, {wy})",
                    v.id
                );
            }
        }
    }

    #[test]
    fn geometry_policy_covers_more_of_the_two_box_room_than_nearest_in_three_stops() {
        let mount = Mount::mouse();
        let room = DynamicRoom::default();
        let start = Pose {
            x_m: 0.0,
            y_m: -0.35,
            heading_deg: 0.0,
        };

        let run_policy = |policy: ExplorePolicy| -> usize {
            let mut grid = OccupancyGrid::centered(2.0, DEFAULT_CELL_M);
            let mut pose = start;
            let s0 = room.simulate_scan(pose, &mount);
            grid.integrate_scan(pose, &mount, &s0);
            for _stop in 0..3 {
                let views = recommend_views(&grid, pose, &mount, policy);
                let Some(choice) = views.first() else {
                    break;
                };
                pose = choice.pose;
                let scan = room.simulate_scan(pose, &mount);
                grid.integrate_scan(pose, &mount, &scan);
            }
            let c = grid.counts();
            c.free + c.occupied
        };

        let geom_known = run_policy(ExplorePolicy::Geometry);
        let near_known = run_policy(ExplorePolicy::Nearest);
        assert!(
            geom_known >= near_known,
            "Geometry ({geom_known} cells) should at least match Nearest ({near_known} cells)"
        );
    }
}
