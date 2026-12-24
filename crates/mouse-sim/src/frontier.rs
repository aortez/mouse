//! Frontier clustering, safe candidate viewpoint generation, and next-best-view
//! scoring (`Geometry` vs `Nearest`) using only the robot's partial occupancy belief.

use std::collections::{HashSet, VecDeque};

use crate::comparison::bearing_deg;
use crate::occupancy::{CellState, Mount, OccupancyGrid, Pose};
use crate::patrol::ROVER_RADIUS_M;

const OCCUPIED_CLEARANCE_M: f64 = ROVER_RADIUS_M as f64 + 0.020;
const UNKNOWN_CLEARANCE_M: f64 = ROVER_RADIUS_M as f64 + 0.005;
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

#[derive(Clone, Debug, PartialEq)]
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

fn point_to_cell_aabb_dist(grid: &OccupancyGrid, px: f64, py: f64, col: usize, row: usize) -> f64 {
    let cell_m = grid.cell_m();
    let min_x = grid.min_x_m() + col as f64 * cell_m;
    let min_y = grid.min_y_m() + row as f64 * cell_m;
    let max_x = min_x + cell_m;
    let max_y = min_y + cell_m;
    let dx = (min_x - px).max(0.0).max(px - max_x);
    let dy = (min_y - py).max(0.0).max(py - max_y);
    dx.hypot(dy)
}

/// True if a continuous chassis position `(px, py)` lies in a `Free` cell and keeps the
/// full rover footprint clear of every `Occupied` cell (`>= ROVER_RADIUS_M + 20 mm`) and
/// every unverified `Unknown` cell (`>= ROVER_RADIUS_M + 5 mm`). Cells already inside that
/// clearance envelope at `start_pose` (such as the un-scanned rear blind wedge right behind
/// the rover's tail) are tolerated only while moving monotonically away from them.
pub fn point_is_swept_safe(grid: &OccupancyGrid, start_pose: Pose, px: f64, py: f64) -> bool {
    let Some((cc, cr)) = grid.cell_of(px, py) else {
        return false;
    };
    if grid.state(cc, cr) != CellState::Free {
        return false;
    }
    let cols = grid.cols();
    let rows = grid.rows();
    let cell_m = grid.cell_m();
    let rad = (OCCUPIED_CLEARANCE_M / cell_m).ceil() as isize + 1;
    let hard_radius_m = f64::from(ROVER_RADIUS_M);

    for dr in -rad..=rad {
        for dc in -rad..=rad {
            let nc = cc as isize + dc;
            let nr = cr as isize + dr;
            if nc < 0 || nr < 0 || nc as usize >= cols || nr as usize >= rows {
                // Keep full rover radius inside the grid bounds as well.
                let min_x = grid.min_x_m() + nc as f64 * cell_m;
                let min_y = grid.min_y_m() + nr as f64 * cell_m;
                let dx = (min_x - px).max(0.0).max(px - (min_x + cell_m));
                let dy = (min_y - py).max(0.0).max(py - (min_y + cell_m));
                if dx.hypot(dy) < UNKNOWN_CLEARANCE_M {
                    return false;
                }
                continue;
            }
            let (uc, ur) = (nc as usize, nr as usize);
            match grid.state(uc, ur) {
                CellState::Free => {}
                CellState::Occupied => {
                    let d_p = point_to_cell_aabb_dist(grid, px, py, uc, ur);
                    if d_p < hard_radius_m {
                        return false;
                    }
                    if d_p < OCCUPIED_CLEARANCE_M {
                        let d_start =
                            point_to_cell_aabb_dist(grid, start_pose.x_m, start_pose.y_m, uc, ur);
                        if d_start >= OCCUPIED_CLEARANCE_M || d_p + 1e-9 < d_start {
                            return false;
                        }
                    }
                }
                CellState::Unknown => {
                    let d_p = point_to_cell_aabb_dist(grid, px, py, uc, ur);
                    if d_p < UNKNOWN_CLEARANCE_M {
                        let d_start =
                            point_to_cell_aabb_dist(grid, start_pose.x_m, start_pose.y_m, uc, ur);
                        if d_start >= UNKNOWN_CLEARANCE_M || d_p + 1e-9 < d_start {
                            return false;
                        }
                    }
                }
            }
        }
    }
    true
}

/// Verify that the entire swept disk along `p0 -> p1` stays clear of `Occupied` and
/// unverified `Unknown` cells (1 cm sample spacing guarantees continuous clearance `> ROVER_RADIUS_M`).
pub fn segment_is_swept_safe(
    grid: &OccupancyGrid,
    start_pose: Pose,
    p0: (f64, f64),
    p1: (f64, f64),
) -> bool {
    let dist = (p1.0 - p0.0).hypot(p1.1 - p0.1);
    let steps = ((dist / 0.01).ceil() as usize).max(1);
    for i in 0..=steps {
        let t = i as f64 / steps as f64;
        let x = p0.0 + (p1.0 - p0.0) * t;
        let y = p0.1 + (p1.1 - p0.1) * t;
        if !point_is_swept_safe(grid, start_pose, x, y) {
            return false;
        }
    }
    true
}

fn compute_safe_cells(grid: &OccupancyGrid, start_pose: Pose) -> Vec<bool> {
    let cols = grid.cols();
    let rows = grid.rows();
    let mut safe = vec![false; cols * rows];
    for r in 0..rows {
        for c in 0..cols {
            let (cx, cy) = grid.cell_center(c, r);
            safe[r * cols + c] = point_is_swept_safe(grid, start_pose, cx, cy);
        }
    }
    safe
}

struct DistanceField {
    cols: usize,
    dist_m: Vec<f64>,
    parent: Vec<Option<usize>>,
}

/// 8-connected Dijkstra distance field over `safe` cells seeded directly from every
/// neighbor cell around `start_pose` whose connecting segment from `(start_pose.x_m, start_pose.y_m)`
/// passes continuous swept-footprint validation.
fn shortest_paths(grid: &OccupancyGrid, safe: &[bool], start_pose: Pose) -> Option<DistanceField> {
    if !point_is_swept_safe(grid, start_pose, start_pose.x_m, start_pose.y_m) {
        return None;
    }
    let (start_c, start_r) = grid.cell_of(start_pose.x_m, start_pose.y_m)?;
    let cols = grid.cols();
    let rows = grid.rows();
    let len = cols * rows;
    let mut dist_m = vec![f64::INFINITY; len];
    let mut parent = vec![None; len];
    let mut queue = VecDeque::new();
    let mut in_queue = vec![false; len];
    let start_xy = (start_pose.x_m, start_pose.y_m);

    for dr in -1_isize..=1 {
        for dc in -1_isize..=1 {
            let nc = start_c as isize + dc;
            let nr = start_r as isize + dr;
            if nc < 0 || nr < 0 || nc as usize >= cols || nr as usize >= rows {
                continue;
            }
            let (uc, ur) = (nc as usize, nr as usize);
            let idx = ur * cols + uc;
            if !safe[idx] {
                continue;
            }
            let center = grid.cell_center(uc, ur);
            if segment_is_swept_safe(grid, start_pose, start_xy, center) {
                dist_m[idx] = (center.0 - start_xy.0).hypot(center.1 - start_xy.1);
                queue.push_back(idx);
                in_queue[idx] = true;
            }
        }
    }

    if queue.is_empty() {
        return None;
    }

    let step_card = grid.cell_m();
    let step_diag = grid.cell_m() * std::f64::consts::SQRT_2;

    while let Some(idx) = queue.pop_front() {
        in_queue[idx] = false;
        let c = idx % cols;
        let r = idx / cols;
        let base_d = dist_m[idx];

        for (dc, dr, step) in [
            (-1_isize, 0_isize, step_card),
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
            // Prevent diagonal corner cutting around unsafe cells.
            if dc != 0
                && dr != 0
                && (!safe[r * cols + nc as usize] || !safe[nr as usize * cols + c])
            {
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

    Some(DistanceField {
        cols,
        dist_m,
        parent,
    })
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
        if !self.dist_m[goal_idx].is_finite() {
            return None;
        }
        let mut raw_pts = Vec::new();
        let mut cur = Some(goal_idx);
        while let Some(idx) = cur {
            let c = idx % self.cols;
            let r = idx / self.cols;
            raw_pts.push(grid.cell_center(c, r));
            cur = self.parent[idx];
        }
        raw_pts.reverse();

        // Prepend exact continuous starting pose and validate the initial connection to raw_pts[0].
        let start_xy = (start_pose.x_m, start_pose.y_m);
        if raw_pts.first().copied() != Some(start_xy) {
            raw_pts.insert(0, start_xy);
        }
        if raw_pts.len() == 1 {
            let goal_xy = grid.cell_center(goal_c, goal_r);
            if (goal_xy.0 - start_xy.0).hypot(goal_xy.1 - start_xy.1) > 1e-6 {
                raw_pts.push(goal_xy);
            }
        }
        // Validate every raw elementary segment before shortcutting.
        if !raw_pts
            .windows(2)
            .all(|w| segment_is_swept_safe(grid, start_pose, w[0], w[1]))
        {
            return None;
        }

        // Greedy swept-footprint string pulling: only shortcut `anchor -> target` when the
        // entire swept rover disk along that chord stays clear of obstacles and unknown space.
        let mut waypoints = vec![raw_pts[0]];
        let mut anchor = 0usize;
        while anchor + 1 < raw_pts.len() {
            let mut farthest = anchor + 1;
            for cand in ((anchor + 2)..raw_pts.len()).rev() {
                if segment_is_swept_safe(grid, start_pose, raw_pts[anchor], raw_pts[cand]) {
                    farthest = cand;
                    break;
                }
            }
            waypoints.push(raw_pts[farthest]);
            anchor = farthest;
        }

        let travel_m: f64 = waypoints
            .windows(2)
            .map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1))
            .sum();
        Some((travel_m, waypoints))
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

    let safe = compute_safe_cells(grid, current_pose);
    let field = shortest_paths(grid, &safe, current_pose);
    let cell_area = grid.cell_m() * grid.cell_m();
    let min_useful_m2 = 0.12;

    let mut raw_candidates: Vec<CandidateView> = Vec::new();

    // 1. Check in-place turns (+90°, -90°, 180°) to clear the rear gimbal blind wedge cheaply.
    // Compute exact set difference against unknown cells already visible from `current_pose`
    // so highlighted cells, cell count, and predicted area always match exactly.
    let current_visible: HashSet<(usize, usize)> = predict_unknown_cells(grid, current_pose, mount)
        .into_iter()
        .collect();
    let mut best_pivot: Option<CandidateView> = None;
    for delta_deg in [90.0, -90.0, 180.0] {
        let heading_deg = (current_pose.heading_deg + delta_deg + 180.0).rem_euclid(360.0) - 180.0;
        let pose = Pose {
            x_m: current_pose.x_m,
            y_m: current_pose.y_m,
            heading_deg,
        };
        let revealed: Vec<(usize, usize)> = predict_unknown_cells(grid, pose, mount)
            .into_iter()
            .filter(|cell| !current_visible.contains(cell))
            .collect();
        let unknown_m2 = revealed.len() as f64 * cell_area;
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
    if let Some(field) = &field {
        let cols = grid.cols();
        for cluster in &clusters {
            let mut chosen = None;
            for backoff_m in [0.35, 0.25, 0.48, 0.60, 0.18] {
                let tx = cluster.centroid_x_m - backoff_m * cluster.normal_x;
                let ty = cluster.centroid_y_m - backoff_m * cluster.normal_y;
                let Some((tc, tr)) = grid.cell_of(tx, ty) else {
                    continue;
                };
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
            // Skip zero-displacement frontier targets (in-place pivots are handled above).
            if (gx - current_pose.x_m).hypot(gy - current_pose.y_m) < 0.05 {
                continue;
            }
            let too_close = raw_candidates.iter().any(|existing| {
                existing.travel_m > 0.01
                    && (existing.pose.x_m - gx).hypot(existing.pose.y_m - gy) < 0.30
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
            let revealed: Vec<(usize, usize)> = predict_unknown_cells(grid, pose, mount)
                .into_iter()
                .filter(|cell| !current_visible.contains(cell))
                .collect();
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

    #[test]
    fn planned_routes_keep_full_swept_rover_radius_clear_of_occupied_box_corners() {
        let mount = Mount::mouse();
        let room = DynamicRoom::default();
        let mut grid = OccupancyGrid::centered(2.0, DEFAULT_CELL_M);
        let mut pose = Pose {
            x_m: 0.0,
            y_m: -0.35,
            heading_deg: 0.0,
        };

        for _stop in 0..4 {
            let scan = room.simulate_scan(pose, &mount);
            grid.integrate_scan(pose, &mount, &scan);

            let mut occupied_cells = Vec::new();
            for r in 0..grid.rows() {
                for c in 0..grid.cols() {
                    if grid.state(c, r) == CellState::Occupied {
                        occupied_cells.push((c, r));
                    }
                }
            }

            for policy in [ExplorePolicy::Geometry, ExplorePolicy::Nearest] {
                let views = recommend_views(&grid, pose, &mount, policy);
                for v in &views {
                    assert_eq!(v.path.first().copied(), Some((pose.x_m, pose.y_m)));
                    assert_eq!(v.path.last().copied(), Some((v.pose.x_m, v.pose.y_m)));
                    for seg in v.path.windows(2) {
                        let len = (seg[1].0 - seg[0].0).hypot(seg[1].1 - seg[0].1);
                        let samples = ((len / 0.002).ceil() as usize).max(1);
                        for i in 0..=samples {
                            let t = i as f64 / samples as f64;
                            let px = seg[0].0 + (seg[1].0 - seg[0].0) * t;
                            let py = seg[0].1 + (seg[1].1 - seg[0].1) * t;
                            for &(oc, or) in &occupied_cells {
                                let d = point_to_cell_aabb_dist(&grid, px, py, oc, or);
                                assert!(
                                    d > f64::from(ROVER_RADIUS_M) + 0.015,
                                    "route {} passed {:.1} mm from occupied cell ({oc},{or}), below {:.1} mm rover radius",
                                    v.id,
                                    d * 1000.0,
                                    f64::from(ROVER_RADIUS_M) * 1000.0,
                                );
                            }
                        }
                    }
                }
            }

            let next = recommend_views(&grid, pose, &mount, ExplorePolicy::Geometry);
            let Some(choice) = next.first() else {
                break;
            };
            pose = choice.pose;
        }
    }

    #[test]
    fn nearby_and_wall_routes_include_both_endpoints_and_obey_triangle_inequality() {
        let mount = Mount::mouse();
        // Build a partial wall-scan scenario closely matching a single stationary front-wall capture
        // where the rover sits near the rear blind wedge boundary (`Unknown` directly behind it).
        let mut room = DynamicRoom {
            outer_min: [-1.40, -1.50],
            outer_max: [1.40, 0.91],
            movable_box_present: false,
            ..DynamicRoom::default()
        };
        room.fixed_box_center = [2.50, 2.50]; // move boxes outside so it's a clean wall enclosure
        let start = Pose {
            x_m: 0.0,
            y_m: 0.0,
            heading_deg: 0.0,
        };
        let mut grid = OccupancyGrid::centered(2.0, DEFAULT_CELL_M);
        let scan = room.simulate_scan(start, &mount);
        grid.integrate_scan(start, &mount, &scan);

        // 1. Explicitly check a nearby destination (~190 mm away) via shortest_paths + reconstruct_path.
        let safe = compute_safe_cells(&grid, start);
        let field = shortest_paths(&grid, &safe, start).expect("start pose should be routable");
        let (near_c, near_r) = grid.cell_of(0.0, 0.19).unwrap();
        assert!(
            safe[near_r * grid.cols() + near_c],
            "destination 190 mm ahead should be swept-safe"
        );
        let (near_travel, near_path) = field
            .reconstruct_path(&grid, start, near_c, near_r)
            .expect("190 mm ahead destination should reconstruct cleanly");
        let near_goal = grid.cell_center(near_c, near_r);
        let near_euclid = (near_goal.0 - start.x_m).hypot(near_goal.1 - start.y_m);
        assert!(near_path.len() >= 2);
        assert_eq!(near_path.first().copied(), Some((start.x_m, start.y_m)));
        assert_eq!(near_path.last().copied(), Some(near_goal));
        assert!(
            near_travel + 1e-9 >= near_euclid && near_travel > 0.15,
            "expected positive travel >= {near_euclid:.3} m, got {near_travel:.3} m"
        );

        // 2. Check every recommendation on the wall grid for valid endpoints and triangle inequality.
        for policy in [ExplorePolicy::Geometry, ExplorePolicy::Nearest] {
            for v in recommend_views(&grid, start, &mount, policy) {
                let euclid = (v.pose.x_m - start.x_m).hypot(v.pose.y_m - start.y_m);
                assert_eq!(v.path.first().copied(), Some((start.x_m, start.y_m)));
                assert_eq!(v.path.last().copied(), Some((v.pose.x_m, v.pose.y_m)));
                if v.kind != "Turn in place" {
                    assert!(
                        v.path.len() >= 2 && v.travel_m > 0.0,
                        "frontier view {} had degenerate path {:?}",
                        v.id,
                        v.path
                    );
                }
                assert!(
                    v.travel_m + 1e-9 >= euclid,
                    "view {} reported travel {:.3} m < straight-line distance {:.3} m",
                    v.id,
                    v.travel_m,
                    euclid
                );
            }
        }
    }

    #[test]
    fn pivot_and_frontier_predictions_match_exact_set_difference_and_area() {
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

        let current_visible: HashSet<(usize, usize)> = predict_unknown_cells(&grid, start, &mount)
            .into_iter()
            .collect();
        let cell_area = grid.cell_m() * grid.cell_m();
        let views = recommend_views(&grid, start, &mount, ExplorePolicy::Geometry);
        let pivot = views
            .iter()
            .find(|v| v.kind == "Turn in place")
            .expect("expected initial pivot candidate");

        let expected_diff: HashSet<(usize, usize)> =
            predict_unknown_cells(&grid, pivot.pose, &mount)
                .into_iter()
                .filter(|cell| !current_visible.contains(cell))
                .collect();
        let actual_set: HashSet<(usize, usize)> =
            pivot.predicted_unknown_cells.iter().copied().collect();

        assert_eq!(actual_set, expected_diff);
        assert_eq!(pivot.predicted_unknown_cells.len(), expected_diff.len());
        assert!(
            (pivot.predicted_unknown_m2 - expected_diff.len() as f64 * cell_area).abs() < 1e-12
        );
        for v in &views {
            assert!(
                (v.predicted_unknown_m2 - v.predicted_unknown_cells.len() as f64 * cell_area).abs()
                    < 1e-12,
                "predicted area must match highlighted cell count for {}",
                v.id
            );
            assert!(
                v.predicted_unknown_cells
                    .iter()
                    .all(|c| !current_visible.contains(c)),
                "candidate {} included cells already visible from start",
                v.id
            );
        }
    }
}
