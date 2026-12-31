//! Pi-side clearance-centered local path planner and landmark orbit generator.
//!
//! Runs directly on `moused`'s live 2D occupancy grid (with pinned `low_obstacle`
//! landmarks stamped as occupied rings):
//! - Builds the shared two-pass distance-to-obstacle field across the 5 cm grid.
//! - Runs 8-connected A* with a quadratic clearance penalty so routes naturally
//!   stay centered down corridors and doorways rather than hugging sharp corners.
//! - Applies clearance-preserving line-of-sight shortcutting and smooth corner
//!   rounding respecting Mouse's physical minimum turning radius (`R_min ≈ 16–20 cm`).
//! - Emits validated `StepMove::Waypoint` / `StepMove::Path` routes ready for `MotionSupervisor`.

use mouse_sim::navigation::{COMFORT_CLEARANCE_TENTHS, HARD_CLEARANCE_TENTHS, Navigator};
use mouse_sim::occupancy::{CellState, OccupancyGrid, Pose};
use serde::Serialize;

use crate::motion::{
    MAX_PATH_RADIUS_M, MAX_PATH_TOTAL_M, MAX_PATH_WAYPOINTS, MAX_WAYPOINT_M, MIN_WAYPOINT_M,
    StepMove,
};
use crate::world::LocalWaypointDto;

/// Shortcut preservation cap (`26 cm`): shortcuts never pinch back inside this clearance when
/// both endpoints are generously clear.
const SHORTCUT_KEEP_CLEARANCE_TENTHS: u16 = 52;
/// Maximum world-frame segment length before resampling an intermediate waypoint (`m`).
const MAX_SEGMENT_LEN_M: f64 = 0.42;
/// Corner bevel setback distance (`m`) used to round sharp turns toward `R_min ≈ 18 cm`.
const CORNER_ROUND_SETBACK_M: f64 = 0.12;
/// Minimum interior bend angle (degrees) before rounding a polyline corner.
const CORNER_ROUND_MIN_ANGLE_DEG: f64 = 32.0;

#[derive(Clone, Debug, Serialize)]
pub struct PlannedRoute {
    pub goal_world: [f64; 2],
    pub world_waypoints: Vec<[f64; 2]>,
    pub local_waypoints: Vec<LocalWaypointDto>,
    pub move_spec: String,
    pub total_length_m: f64,
    pub min_clearance_m: f64,
    pub truncated: bool,
    #[serde(skip_serializing)]
    pub step_move: StepMove,
}

fn validate_pose(pose: Pose) -> Result<(), String> {
    if !pose.x_m.is_finite() || !pose.y_m.is_finite() || !pose.heading_deg.is_finite() {
        return Err("rover pose must be finite".to_owned());
    }
    Ok(())
}

/// Find the closest reachable `Free` cell with `dist >= HARD_CLEARANCE_TENTHS` near `(gx, gy)`.
/// When `standoff_m > 0.0` (e.g. approaching a landmark), searches a ring at `standoff_m`
/// preferring cells facing Mouse with maximum clearance.
fn select_goal_cell(
    grid: &OccupancyGrid,
    dist: &[u16],
    pose: Pose,
    gx: f64,
    gy: f64,
    standoff_m: f64,
) -> Option<(usize, usize)> {
    let cols = grid.cols();
    let rows = grid.rows();

    if standoff_m > 0.02 {
        let mut best: Option<(f64, usize, usize)> = None;
        for step in 0..24 {
            let ang = (step as f64 / 24.0) * std::f64::consts::TAU;
            for &r_off in &[0.0, 0.06, -0.04, 0.12] {
                let rad = (standoff_m + r_off).max(0.18);
                let wx = gx + rad * ang.cos();
                let wy = gy + rad * ang.sin();
                let Some((c, r)) = grid.cell_of(wx, wy) else {
                    continue;
                };
                if grid.state(c, r) != CellState::Free {
                    continue;
                }
                let d = dist[r * cols + c];
                if d < HARD_CLEARANCE_TENTHS {
                    continue;
                }
                let to_rover = (wx - pose.x_m).hypot(wy - pose.y_m);
                let score = f64::from(d.min(COMFORT_CLEARANCE_TENTHS)) * 0.018
                    - to_rover
                    - r_off.abs() * 1.5;
                if best.is_none_or(|(bs, _, _)| score > bs) {
                    best = Some((score, c, r));
                }
            }
        }
        return best.map(|(_, c, r)| (c, r));
    }

    let (gc, gr) = grid.cell_of(gx, gy)?;
    if grid.state(gc, gr) == CellState::Free && dist[gr * cols + gc] >= HARD_CLEARANCE_TENTHS {
        return Some((gc, gr));
    }

    // If the clicked point sits right next to a wall, snap up to 2 cells (10 cm) into clear space
    // while still refusing genuinely unreachable/walled-off points.
    let mut best: Option<(f64, usize, usize)> = None;
    for dr in -2isize..=2 {
        for dc in -2isize..=2 {
            let nc = gc as isize + dc;
            let nr = gr as isize + dr;
            if nc < 0 || nr < 0 || nc >= cols as isize || nr >= rows as isize {
                continue;
            }
            let (nc, nr) = (nc as usize, nr as usize);
            if grid.state(nc, nr) != CellState::Free {
                continue;
            }
            let d = dist[nr * cols + nc];
            if d < HARD_CLEARANCE_TENTHS {
                continue;
            }
            let shift = ((dc * dc + dr * dr) as f64).sqrt();
            if shift > 2.25 {
                continue;
            }
            let score = f64::from(d.min(COMFORT_CLEARANCE_TENTHS)) * 0.025 - shift;
            if best.is_none_or(|(bs, _, _)| score > bs) {
                best = Some((score, nc, nr));
            }
        }
    }
    best.map(|(_, c, r)| (c, r))
}

fn segment_min_clearance_cells(
    grid: &OccupancyGrid,
    dist: &[u16],
    a: [f64; 2],
    b: [f64; 2],
) -> Option<u16> {
    let cols = grid.cols();
    let len = (b[0] - a[0]).hypot(b[1] - a[1]);
    let steps = ((len / (grid.cell_m() * 0.5)).ceil() as usize).max(2);
    let mut min_d = u16::MAX;
    for i in 0..=steps {
        let t = i as f64 / steps as f64;
        let wx = a[0] + (b[0] - a[0]) * t;
        let wy = a[1] + (b[1] - a[1]) * t;
        let (c, r) = grid.cell_of(wx, wy)?;
        if grid.state(c, r) != CellState::Free {
            return None;
        }
        min_d = min_d.min(dist[r * cols + c]);
    }
    Some(min_d)
}

fn simplify_and_smooth_polyline(
    grid: &OccupancyGrid,
    dist: &[u16],
    raw: &[[f64; 2]],
) -> Vec<[f64; 2]> {
    if raw.len() <= 2 {
        return raw.to_vec();
    }

    // 1. Clearance-preserving greedy line-of-sight shortcutting.
    // Never shortcut across cells tighter than `min(endpoint_clearances, HARD+1)` so corridor
    // centering is preserved instead of pulling the path back onto wall corners.
    let cols = grid.cols();
    let cell_d = |p: [f64; 2]| -> u16 {
        grid.cell_of(p[0], p[1])
            .map_or(0, |(c, r)| dist[r * cols + c])
    };
    let mut simplified = vec![raw[0]];
    let mut i = 0usize;
    while i + 1 < raw.len() {
        let mut best_next = i + 1;
        let d_start = cell_d(raw[i]);
        for j in ((i + 2)..raw.len()).rev() {
            let d_end = cell_d(raw[j]);
            let req_d = d_start
                .min(d_end)
                .clamp(HARD_CLEARANCE_TENTHS, SHORTCUT_KEEP_CLEARANCE_TENTHS);
            if let Some(seg_d) = segment_min_clearance_cells(grid, dist, raw[i], raw[j])
                && seg_d >= req_d
            {
                best_next = j;
                break;
            }
        }
        simplified.push(raw[best_next]);
        i = best_next;
    }

    // 2. Round sharp interior corners with tangent bevel pairs so Mouse's rolling-arc controller
    // glides smoothly around turns instead of pivoting sharply at grid vertices.
    let mut rounded = Vec::with_capacity(simplified.len() * 2);
    rounded.push(simplified[0]);
    for idx in 1..simplified.len().saturating_sub(1) {
        let prev = simplified[idx - 1];
        let cur = simplified[idx];
        let next = simplified[idx + 1];
        let v1 = [cur[0] - prev[0], cur[1] - prev[1]];
        let v2 = [next[0] - cur[0], next[1] - cur[1]];
        let len1 = v1[0].hypot(v1[1]);
        let len2 = v2[0].hypot(v2[1]);
        if len1 >= 0.14 && len2 >= 0.14 {
            let cos_ang = ((v1[0] * v2[0] + v1[1] * v2[1]) / (len1 * len2)).clamp(-1.0, 1.0);
            let bend_deg = cos_ang.acos().to_degrees();
            if bend_deg >= CORNER_ROUND_MIN_ANGLE_DEG {
                let setback = CORNER_ROUND_SETBACK_M.min(len1 * 0.40).min(len2 * 0.40);
                let p_in = [
                    cur[0] - (v1[0] / len1) * setback,
                    cur[1] - (v1[1] / len1) * setback,
                ];
                let p_out = [
                    cur[0] + (v2[0] / len2) * setback,
                    cur[1] + (v2[1] / len2) * setback,
                ];
                if segment_min_clearance_cells(grid, dist, p_in, p_out)
                    .is_some_and(|d| d >= HARD_CLEARANCE_TENTHS)
                {
                    rounded.push(p_in);
                    rounded.push(p_out);
                    continue;
                }
            }
        }
        rounded.push(cur);
    }
    rounded.push(*simplified.last().unwrap());

    // 3. Resample long straight legs to <= MAX_SEGMENT_LEN_M for tight lookahead tracking.
    let mut resampled = vec![rounded[0]];
    for pair in rounded.windows(2) {
        let a = pair[0];
        let b = pair[1];
        let seg = (b[0] - a[0]).hypot(b[1] - a[1]);
        if seg < 0.03 {
            continue;
        }
        let n_sub = (seg / MAX_SEGMENT_LEN_M).ceil().max(1.0) as usize;
        for k in 1..=n_sub {
            let t = k as f64 / n_sub as f64;
            resampled.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]);
        }
    }
    resampled
}

fn world_to_local_wp(pose: Pose, wx: f64, wy: f64) -> (f64, f64) {
    let (sin_h, cos_h) = pose.heading_deg.to_radians().sin_cos();
    let dwx = wx - pose.x_m;
    let dwy = wy - pose.y_m;
    // World (+x right, +y north/fwd@0°) -> rover local (+dx forward, +dy right).
    let dx_m = dwx * sin_h + dwy * cos_h;
    let dy_m = dwx * cos_h - dwy * sin_h;
    (
        (dx_m * 1000.0).round() / 1000.0,
        (dy_m * 1000.0).round() / 1000.0,
    )
}

fn package_planned_route(
    pose: Pose,
    grid: &OccupancyGrid,
    dist: &[u16],
    world_pts: &[[f64; 2]],
    goal_world: [f64; 2],
) -> Result<PlannedRoute, String> {
    if world_pts.len() < 2 {
        return Err("already at destination".to_owned());
    }

    let safe_radius = MAX_PATH_RADIUS_M - 0.03;
    let safe_total = MAX_PATH_TOTAL_M - 0.08;
    let mut kept_world = vec![world_pts[0]];
    let mut kept_local: Vec<(f64, f64)> = Vec::new();
    let mut prev_local = (0.0_f64, 0.0_f64);
    let mut total_m = 0.0_f64;
    let mut truncated = false;

    for &pt in world_pts.iter().skip(1) {
        if kept_local.len() >= MAX_PATH_WAYPOINTS {
            truncated = true;
            break;
        }
        let (dx, dy) = world_to_local_wp(pose, pt[0], pt[1]);
        let rad = dx.hypot(dy);
        let seg = (dx - prev_local.0).hypot(dy - prev_local.1);
        if seg < MIN_WAYPOINT_M + 0.008 {
            continue;
        }
        if rad > safe_radius || total_m + seg > safe_total {
            // Clip final segment cleanly onto the bounded horizon if we haven't kept a leg yet.
            if kept_local.is_empty() && seg > 1e-6 {
                let cap = (MAX_WAYPOINT_M - 0.02).min(safe_radius);
                let scale = (cap / rad.max(1e-6)).min(1.0);
                let cx = ((dx * scale) * 1000.0).round() / 1000.0;
                let cy = ((dy * scale) * 1000.0).round() / 1000.0;
                if cx.hypot(cy) >= MIN_WAYPOINT_M + 0.005 {
                    kept_local.push((cx, cy));
                    let (sin_h, cos_h) = pose.heading_deg.to_radians().sin_cos();
                    let wx = pose.x_m + cx * sin_h + cy * cos_h;
                    let wy = pose.y_m + cx * cos_h - cy * sin_h;
                    kept_world.push([
                        (wx * 1000.0).round() / 1000.0,
                        (wy * 1000.0).round() / 1000.0,
                    ]);
                    total_m = cx.hypot(cy);
                }
            }
            truncated = true;
            break;
        }
        kept_local.push((dx, dy));
        kept_world.push([
            (pt[0] * 1000.0).round() / 1000.0,
            (pt[1] * 1000.0).round() / 1000.0,
        ]);
        total_m += seg;
        prev_local = (dx, dy);
    }

    if kept_local.is_empty() {
        return Err("destination is too close to plan a valid move (< 5 cm)".to_owned());
    }

    // Compute minimum obstacle clearance along the packaged route.
    let mut min_clear_tenths = u16::MAX;
    for pair in kept_world.windows(2) {
        if let Some(d) = segment_min_clearance_cells(grid, dist, pair[0], pair[1]) {
            min_clear_tenths = min_clear_tenths.min(d);
        }
    }
    let min_clearance_m = if min_clear_tenths == u16::MAX {
        0.0
    } else {
        (f64::from(min_clear_tenths) * 0.1 * grid.cell_m() * 1000.0).round() / 1000.0
    };

    let (step_move, move_spec) = if kept_local.len() == 1 {
        let (dx, dy) = kept_local[0];
        let dist_m = dx.hypot(dy);
        if dist_m <= MAX_WAYPOINT_M {
            let mv = StepMove::waypoint(dx, dy)?;
            let spec = format!("waypoint:{dx:+.2},{dy:+.2}");
            (mv, spec)
        } else {
            // Split single long leg > 0.60 m into a 2-point path so it stays within MAX_PATH_RADIUS_M.
            let mid = (
                ((dx * 0.5) * 1000.0).round() / 1000.0,
                ((dy * 0.5) * 1000.0).round() / 1000.0,
            );
            let pts = vec![mid, (dx, dy)];
            let mv = StepMove::path(pts.clone())?;
            let spec = format!("path:{:+.2},{:+.2};{dx:+.2},{dy:+.2}", mid.0, mid.1);
            kept_local = pts;
            (mv, spec)
        }
    } else {
        let mv = StepMove::path(kept_local.clone())?;
        let segs: Vec<String> = kept_local
            .iter()
            .map(|(dx, dy)| format!("{dx:+.2},{dy:+.2}"))
            .collect();
        (mv, format!("path:{}", segs.join(";")))
    };

    let local_waypoints = kept_local
        .into_iter()
        .map(|(dx_m, dy_m)| LocalWaypointDto { dx_m, dy_m })
        .collect();

    Ok(PlannedRoute {
        goal_world: [
            (goal_world[0] * 1000.0).round() / 1000.0,
            (goal_world[1] * 1000.0).round() / 1000.0,
        ],
        world_waypoints: kept_world,
        local_waypoints,
        move_spec,
        total_length_m: (total_m * 1000.0).round() / 1000.0,
        min_clearance_m,
        truncated,
        step_move,
    })
}

/// Plan a clearance-centered, obstacle-free route from `pose` to `(goal_x_m, goal_y_m)` on `grid`.
///
/// When `standoff_m > 0.0`, plans to the best free standoff position at `standoff_m` around
/// `(goal_x_m, goal_y_m)` (ideal for approaching pinned landmarks/obstacles).
pub fn plan_clearance_path(
    grid: &OccupancyGrid,
    pose: Pose,
    goal_x_m: f64,
    goal_y_m: f64,
    standoff_m: f64,
) -> Result<PlannedRoute, String> {
    validate_pose(pose)?;
    if !standoff_m.is_finite() || standoff_m < 0. {
        return Err("standoff_m must be nonnegative and finite".to_owned());
    }
    if !goal_x_m.is_finite() || !goal_y_m.is_finite() {
        return Err("goal coordinates must be finite".to_owned());
    }
    let cols = grid.cols();
    let Some((sc, sr)) = grid.cell_of(pose.x_m, pose.y_m) else {
        return Err("rover pose is outside the occupancy grid".to_owned());
    };
    let nav = Navigator::onboard(grid, &[])?;
    let dist = nav.clearance_tenths();
    let Some((gc, gr)) = select_goal_cell(grid, dist, pose, goal_x_m, goal_y_m, standoff_m) else {
        return Err(format!(
            "goal ({goal_x_m:+.2}, {goal_y_m:+.2}) is unreachable or inside an obstacle"
        ));
    };

    let start_idx = sr * cols + sc;
    let goal_idx = gr * cols + gc;
    if start_idx == goal_idx {
        return Err("already at destination".to_owned());
    }

    let (final_gx, final_gy) = grid.cell_center(gc, gr);
    let raw_world = nav
        .plan([pose.x_m, pose.y_m], [final_gx, final_gy])
        .map_err(|_| format!("no collision-free path to ({goal_x_m:+.2}, {goal_y_m:+.2})"))?
        .points;
    let smoothed = simplify_and_smooth_polyline(grid, dist, &raw_world);
    package_planned_route(pose, grid, dist, &smoothed, [final_gx, final_gy])
}

/// Plan a clearance-balanced continuous 360° orbit around `(center_x_m, center_y_m)` on `grid`.
///
/// Selects a free tangent entry point nearest Mouse, gently shifts ring waypoints away from nearby
/// walls when needed, prepends a short clearance-centered approach if Mouse is away from the ring,
/// and validates the full continuous `StepMove::Path`.
pub fn plan_landmark_orbit(
    grid: &OccupancyGrid,
    pose: Pose,
    center_x_m: f64,
    center_y_m: f64,
    object_radius_m: f64,
    requested_radius_m: Option<f64>,
    clockwise: bool,
) -> Result<PlannedRoute, String> {
    validate_pose(pose)?;
    if !object_radius_m.is_finite() || object_radius_m < 0. {
        return Err("object radius must be nonnegative and finite".to_owned());
    }
    if !center_x_m.is_finite() || !center_y_m.is_finite() {
        return Err("orbit center coordinates must be finite".to_owned());
    }
    let nav = Navigator::onboard(grid, &[])?;
    let dist = nav.clearance_tenths();
    let cols = grid.cols();

    let min_safe_r = (object_radius_m + 0.22).clamp(0.24, 0.70);
    let pref_r = match requested_radius_m {
        Some(r) => {
            if !r.is_finite() || r <= 0.0 {
                return Err("orbit radius_m must be positive and finite".to_owned());
            }
            if r < min_safe_r {
                return Err(format!(
                    "requested orbit radius {r:.2} m is below minimum safe clearance ({min_safe_r:.2} m for object radius {object_radius_m:.2} m)"
                ));
            }
            r
        }
        None => {
            if min_safe_r > 0.36 {
                return Err(format!(
                    "landmark radius {object_radius_m:.2} m requires minimum orbit radius {min_safe_r:.2} m, which exceeds single-step 360-deg path limits"
                ));
            }
            (object_radius_m + 0.30).clamp(min_safe_r, 0.36)
        }
    };

    // Entry angle around the center starting from the direction of Mouse.
    let entry_ang = (pose.y_m - center_y_m).atan2(pose.x_m - center_x_m);
    const RING_SAMPLES: usize = 8;
    // In world frame (+x right, +y north/up), standard atan2 angle increases CCW.
    let dir_sign = if clockwise { -1.0 } else { 1.0 };

    let mut ring_pts: Vec<[f64; 2]> = Vec::with_capacity(RING_SAMPLES + 1);
    for step in 0..=RING_SAMPLES {
        let ang =
            entry_ang + dir_sign * (step as f64 / RING_SAMPLES as f64) * std::f64::consts::TAU;
        // Stay on the requested `pref_r` whenever clearance is comfortable (>= 24 cm); only nudge
        // radially by `dr` when a nearby wall or obstacle pinches that sector of the ring.
        const ORBIT_COMFORT_TENTHS: u16 = 48;
        let mut best_pt: Option<(f64, [f64; 2])> = None;
        for &dr in &[0.0, 0.04, -0.04, 0.08, -0.06, 0.12] {
            let r = (pref_r + dr).clamp(min_safe_r, 0.75);
            let wx = center_x_m + r * ang.cos();
            let wy = center_y_m + r * ang.sin();
            let Some((c, row)) = grid.cell_of(wx, wy) else {
                continue;
            };
            if grid.state(c, row) != CellState::Free {
                continue;
            }
            let d = dist[row * cols + c];
            if d < HARD_CLEARANCE_TENTHS {
                continue;
            }
            let score = f64::from(d.min(ORBIT_COMFORT_TENTHS)) * 0.025 - dr.abs() * 6.0;
            if best_pt.is_none_or(|(bs, _)| score > bs) {
                best_pt = Some((score, [wx, wy]));
            }
        }
        let Some((_, pt)) = best_pt else {
            return Err(format!(
                "orbit around ({center_x_m:+.2}, {center_y_m:+.2}) blocked at step {step}/{RING_SAMPLES} (insufficient clearance)"
            ));
        };
        if let Some(&prev) = ring_pts.last()
            && segment_min_clearance_cells(grid, dist, prev, pt)
                .is_none_or(|d| d < HARD_CLEARANCE_TENTHS)
        {
            return Err(format!(
                "orbit arc around ({center_x_m:+.2}, {center_y_m:+.2}) obstructed along segment {step}"
            ));
        }
        ring_pts.push(pt);
    }

    // Build complete world polyline: current pose -> optional approach -> full 360° ring.
    let entry = ring_pts[0];
    let mut full_world = Vec::with_capacity(ring_pts.len() + 4);
    let dist_to_entry = (entry[0] - pose.x_m).hypot(entry[1] - pose.y_m);
    if dist_to_entry > 0.22 {
        let approach = plan_clearance_path(grid, pose, entry[0], entry[1], 0.0)?;
        full_world.extend_from_slice(&approach.world_waypoints);
        full_world.extend(ring_pts.into_iter().skip(1));
    } else {
        full_world.push([pose.x_m, pose.y_m]);
        full_world.extend(ring_pts.into_iter().skip(1));
    }

    let route = package_planned_route(pose, grid, dist, &full_world, entry)?;
    let closed_gap_m = route.world_waypoints.last().map_or(f64::INFINITY, |last| {
        (last[0] - entry[0]).hypot(last[1] - entry[1])
    });
    if route.truncated || closed_gap_m > 0.14 {
        return Err(format!(
            "full 360-deg orbit at radius {pref_r:.2} m exceeds single-step path limits (max {MAX_PATH_TOTAL_M:.2} m length / {MAX_PATH_RADIUS_M:.2} m radius); use a smaller --radius (<= 0.35 m) or move closer to the landmark first"
        ));
    }
    Ok(route)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn onboard_planning_rejects_wrong_cell_size_and_nonfinite_inputs() {
        let small = OccupancyGrid::centered(1., 0.025);
        let grid = OccupancyGrid::centered(1., 0.05);
        let pose = Pose::default();
        let go = |g, p, s| plan_clearance_path(g, p, 0.2, 0.2, s).unwrap_err();
        let orbit = |g, p, r| plan_landmark_orbit(g, p, 0.2, 0.2, r, None, true).unwrap_err();
        assert!(go(&small, pose, 0.).contains("50 mm"));
        assert!(orbit(&small, pose, 0.).contains("50 mm"));
        for p in [
            Pose {
                x_m: f64::NAN,
                ..pose
            },
            Pose {
                y_m: f64::NEG_INFINITY,
                ..pose
            },
            Pose {
                heading_deg: f64::NAN,
                ..pose
            },
        ] {
            assert!(go(&grid, p, 0.).contains("pose"));
            assert!(orbit(&grid, p, 0.).contains("pose"));
        }
        assert_eq!(grid.cell_of(0., f64::NAN), None);
        assert_eq!(grid.cell_of(f64::NAN, 0.), None);
        assert!(go(&grid, pose, f64::NAN).contains("standoff"));
        assert!(orbit(&grid, pose, f64::NAN).contains("radius"));
    }
}
