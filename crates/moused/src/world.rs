//! Pi-side live 2D SLAM map, 360° LiDAR sector profile, frontier viewpoint planner,
//! and persistent semantic landmark / visual low-obstacle keep-out store for `moused`.
//!
//! Runs lightweight continuous odometry + throttled scan-to-map localization directly on
//! the rover so agents (Playtime, CLI, or desktop clients) can inspect Mouse's spatial
//! model and pin below-LiDAR visual obstacles even without `mouse-desktop` attached.

use std::collections::VecDeque;
use std::fs;
use std::path::PathBuf;

use crate::motion::{
    MAX_PATH_RADIUS_M, MAX_PATH_TOTAL_M, MAX_PATH_WAYPOINTS, MAX_PIVOT_DEG, MAX_WAYPOINT_M,
    MIN_PIVOT_DEG, MIN_WAYPOINT_M,
};
use crate::planner::{PlannedRoute, plan_clearance_path, plan_landmark_orbit};
use mouse_sim::{
    comparison::bearing_deg,
    effectiveness::Fix,
    frontier::{ExplorePolicy, recommend_views},
    ld19,
    occupancy::{CellState, DEFAULT_CELL_M, Mount, OccupancyGrid, Pose},
    tracking::OdometryTracker,
};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

const WORLD_HALF_EXTENT_M: f64 = 4.0;
const MAX_TRAIL_POINTS: usize = 200;
const MAX_LANDMARKS: usize = 128;
const SECTOR_WIDTH_DEG: f64 = 15.0;
const SECTOR_COUNT: usize = 24;
const VIRTUAL_RING_POINTS: usize = 12;
pub const MIN_LANDMARK_RADIUS_M: f64 = 0.025;
pub const MAX_LANDMARK_RADIUS_M: f64 = 0.50;

fn default_landmark_kind() -> String {
    "landmark".to_owned()
}

fn default_landmark_radius_m() -> f64 {
    0.08
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct PoseDto {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_deg: f64,
}

impl From<Pose> for PoseDto {
    fn from(p: Pose) -> Self {
        Self {
            x_m: (p.x_m * 1000.0).round() / 1000.0,
            y_m: (p.y_m * 1000.0).round() / 1000.0,
            heading_deg: (p.heading_deg * 10.0).round() / 10.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct LidarSector {
    /// Center bearing in rover frame (`0` = forward, `+90` = right, `-90` = left, `180` = rear).
    pub bearing_deg: i32,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub min_m: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub p10_m: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub median_m: Option<f64>,
    pub hits: usize,
    pub masked: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Landmark {
    pub id: u64,
    pub name: String,
    /// World coordinates (`+x_m` right, `+y_m` forward at heading `0°`).
    pub x_m: f64,
    pub y_m: f64,
    #[serde(default = "default_landmark_kind")]
    pub kind: String,
    #[serde(default)]
    pub note: String,
    #[serde(default = "default_landmark_radius_m")]
    pub radius_m: f64,
    /// Marks objects sitting below the 2D LiDAR plane (e.g. short floor boxes) so `moused`
    /// enforces them in curved-arc Reflex and viewpoint path planning.
    #[serde(default)]
    pub low_obstacle: bool,
    pub updated_unix_s: u64,
}

/// Request payload for `POST /landmarks`.
/// Accepts either world `(x_m, y_m)`, rover-local `(dx_m forward, dy_m right)`, or
/// rover-polar `(bearing_deg clockwise, range_m)`.
#[derive(Clone, Debug, Deserialize)]
pub struct LandmarkUpsert {
    pub name: String,
    #[serde(default)]
    pub x_m: Option<f64>,
    #[serde(default)]
    pub y_m: Option<f64>,
    #[serde(default)]
    pub dx_m: Option<f64>,
    #[serde(default)]
    pub dy_m: Option<f64>,
    #[serde(default)]
    pub bearing_deg: Option<f64>,
    #[serde(default)]
    pub range_m: Option<f64>,
    #[serde(default = "default_landmark_kind")]
    pub kind: String,
    #[serde(default)]
    pub note: String,
    #[serde(default = "default_landmark_radius_m")]
    pub radius_m: f64,
    #[serde(default)]
    pub low_obstacle: bool,
}

#[derive(Clone, Debug, Serialize)]
pub struct LocalWaypointDto {
    pub dx_m: f64,
    pub dy_m: f64,
}

#[derive(Clone, Debug, Serialize)]
pub struct ViewpointDto {
    pub id: String,
    pub kind: String,
    pub pose: PoseDto,
    pub bearing_deg: f64,
    pub travel_m: f64,
    pub turn_deg: f64,
    pub predicted_unknown_m2: f64,
    pub score: f64,
    pub path_world: Vec<[f64; 2]>,
    pub path_local: Vec<LocalWaypointDto>,
    /// Safe, directly executable `POST /step` / `mouse go` move spec (`pivot:`, `waypoint:`, or `path:`).
    /// Never recommends driving backward into the rear LiDAR blind wedge.
    pub recommended_move: String,
}

/// Bearing beyond which a viewpoint's first leg should pivot in place before driving forward.
const VIEWPOINT_REAR_PIVOT_DEG: f64 = 75.0;

/// Convert a candidate viewpoint's local path and turn angle into a safe, bounded,
/// directly executable `StepMove` spec.
pub fn recommended_move_for_viewpoint(path_local: &[LocalWaypointDto], turn_deg: f64) -> String {
    if path_local.is_empty() {
        let mut deg = turn_deg.clamp(-MAX_PIVOT_DEG, MAX_PIVOT_DEG);
        if deg.abs() < MIN_PIVOT_DEG {
            deg = if deg >= 0.0 {
                MIN_PIVOT_DEG
            } else {
                -MIN_PIVOT_DEG
            };
        }
        return format!("pivot:{deg:+.0}");
    }

    let first = &path_local[0];
    let first_brg_deg = first.dy_m.atan2(first.dx_m).to_degrees();
    if first_brg_deg.abs() > VIEWPOINT_REAR_PIVOT_DEG {
        let deg = first_brg_deg.clamp(-MAX_PIVOT_DEG, MAX_PIVOT_DEG);
        return format!("pivot:{deg:+.0}");
    }

    // Leave a small margin below hard StepMove limits so `{:+.2}` rounding never overflows.
    let safe_wp_max = MAX_WAYPOINT_M - 0.015;
    let safe_radius_max = MAX_PATH_RADIUS_M - 0.015;
    let safe_total_max = MAX_PATH_TOTAL_M - 0.05;

    let mut valid: Vec<(f64, f64)> = Vec::new();
    let mut prev = (0.0_f64, 0.0_f64);
    let mut total = 0.0_f64;
    for wp in path_local {
        if valid.len() >= MAX_PATH_WAYPOINTS {
            break;
        }
        let rad = wp.dx_m.hypot(wp.dy_m);
        let seg = (wp.dx_m - prev.0).hypot(wp.dy_m - prev.1);
        if seg < MIN_WAYPOINT_M + 0.01 {
            continue;
        }
        if rad > safe_radius_max || total + seg > safe_total_max {
            if valid.is_empty() && rad > 1e-6 {
                let scale = safe_wp_max / rad;
                valid.push((wp.dx_m * scale, wp.dy_m * scale));
            }
            break;
        }
        valid.push((wp.dx_m, wp.dy_m));
        total += seg;
        prev = (wp.dx_m, wp.dy_m);
    }

    if valid.is_empty() {
        let deg = first_brg_deg.clamp(-MAX_PIVOT_DEG, MAX_PIVOT_DEG);
        let deg = if deg.abs() < MIN_PIVOT_DEG {
            if turn_deg >= 0.0 {
                MIN_PIVOT_DEG
            } else {
                -MIN_PIVOT_DEG
            }
        } else {
            deg
        };
        return format!("pivot:{deg:+.0}");
    }

    if valid.len() == 1 {
        let (dx, dy) = valid[0];
        let dist = dx.hypot(dy);
        if dist > safe_wp_max {
            let scale = safe_wp_max / dist;
            return format!("waypoint:{:+.2},{:+.2}", dx * scale, dy * scale);
        }
        return format!("waypoint:{dx:+.2},{dy:+.2}");
    }

    let segs: Vec<String> = valid
        .into_iter()
        .map(|(dx, dy)| format!("{dx:+.2},{dy:+.2}"))
        .collect();
    format!("path:{}", segs.join(";"))
}

/// Compute 24 rover-centric 15° clearance sectors from one raw LD19 revolution.
pub fn compute_lidar_sectors(rev_bytes: &[u8], mount: &Mount) -> Vec<LidarSector> {
    let decoded = ld19::decode(rev_bytes);
    let mut buckets: [Vec<f64>; SECTOR_COUNT] = std::array::from_fn(|_| Vec::new());
    let mut masked_hits = [0usize; SECTOR_COUNT];
    let mut total_hits = [0usize; SECTOR_COUNT];

    for frame in &decoded.frames {
        for sample in &frame.samples {
            if !sample.angle_deg.is_finite() {
                continue;
            }
            let b = bearing_deg(sample.angle_deg, mount.forward_deg);
            let idx = (((b + 180.0 + SECTOR_WIDTH_DEG * 0.5) / SECTOR_WIDTH_DEG).floor() as isize)
                .rem_euclid(SECTOR_COUNT as isize) as usize;
            total_hits[idx] += 1;
            if mount.is_masked(sample.angle_deg) {
                masked_hits[idx] += 1;
                continue;
            }
            if sample.range_mm < 80 || sample.range_mm > 12_000 {
                continue;
            }
            buckets[idx].push(f64::from(sample.range_mm) / 1000.0);
        }
    }

    let mut out = Vec::with_capacity(SECTOR_COUNT);
    for idx in 0..SECTOR_COUNT {
        let mut center = -180 + (idx as i32) * (SECTOR_WIDTH_DEG as i32);
        if center == -180 {
            center = 180;
        }
        let vals = &mut buckets[idx];
        vals.sort_by(f64::total_cmp);
        let hits = vals.len();
        let masked = hits == 0 && masked_hits[idx] > 0 && masked_hits[idx] * 2 >= total_hits[idx];
        let round3 = |v: f64| (v * 1000.0).round() / 1000.0;
        let min_m = vals.first().copied().map(round3);
        let p10_m = (!vals.is_empty()).then(|| round3(vals[(vals.len() - 1) / 10]));
        let median_m = (!vals.is_empty()).then(|| round3(vals[vals.len() / 2]));
        out.push(LidarSector {
            bearing_deg: center,
            min_m,
            p10_m,
            median_m,
            hits,
            masked,
        });
    }
    out.sort_by_key(|s| s.bearing_deg);
    out
}

pub struct LiveWorldState {
    mount: Mount,
    grid: OccupancyGrid,
    tracker: OdometryTracker,
    map_revision: u64,
    scans_seen: u64,
    last_scan_mono_ms: Option<u64>,
    /// Latest pose produced strictly by an accepted LiDAR scan-to-map match (never updated by
    /// wheel-encoder dead-reckoning), used as the independent external fix for motion effectiveness.
    last_lidar_fix: Option<Fix>,
    latest_sectors: Vec<LidarSector>,
    trail: VecDeque<PoseDto>,
    landmarks_path: Option<PathBuf>,
    landmarks: Vec<Landmark>,
    next_landmark_id: u64,
}

impl LiveWorldState {
    pub fn new(landmarks_path: Option<PathBuf>) -> Self {
        let mut landmarks = Vec::new();
        let mut next_landmark_id = 1u64;
        if let Some(ref path) = landmarks_path
            && let Ok(text) = fs::read_to_string(path)
            && let Ok(loaded) = serde_json::from_str::<Vec<Landmark>>(&text)
        {
            for lm in loaded.into_iter().take(MAX_LANDMARKS) {
                next_landmark_id = next_landmark_id.max(lm.id + 1);
                landmarks.push(lm);
            }
        }
        let mut trail = VecDeque::with_capacity(MAX_TRAIL_POINTS);
        trail.push_back(PoseDto::from(Pose::default()));
        Self {
            mount: Mount::mouse(),
            grid: OccupancyGrid::centered(WORLD_HALF_EXTENT_M, DEFAULT_CELL_M),
            tracker: OdometryTracker::new(Pose::default()),
            map_revision: 0,
            scans_seen: 0,
            last_scan_mono_ms: None,
            last_lidar_fix: None,
            latest_sectors: Vec::new(),
            trail,
            landmarks_path,
            landmarks,
            next_landmark_id,
        }
    }

    pub fn pose(&self) -> Pose {
        self.tracker.pose()
    }

    #[cfg(test)]
    pub fn set_pose_for_test(&mut self, pose: Pose) {
        self.tracker.set_pose(pose);
    }

    pub fn map_revision(&self) -> u64 {
        self.map_revision
    }

    pub fn landmarks(&self) -> &[Landmark] {
        &self.landmarks
    }

    pub fn latest_sectors(&self) -> &[LidarSector] {
        &self.latest_sectors
    }

    pub fn last_scan_mono_ms(&self) -> Option<u64> {
        self.last_scan_mono_ms
    }

    /// Independent position fix from the most recent accepted LiDAR scan-to-map match.
    pub fn last_lidar_fix(&self) -> Option<Fix> {
        self.last_lidar_fix
    }

    #[allow(clippy::too_many_arguments)]
    pub fn observe_telemetry(
        &mut self,
        mono_ms: u64,
        l_mps: f64,
        r_mps: f64,
        odl_cm: f64,
        odr_cm: f64,
        el_ticks: Option<i64>,
        er_ticks: Option<i64>,
        gz_raw: i64,
    ) {
        self.tracker.observe_telemetry(
            mono_ms, l_mps, r_mps, odl_cm, odr_cm, el_ticks, er_ticks, gz_raw,
        );
        self.maybe_record_trail();
    }

    pub fn observe_lidar(&mut self, mono_ms: u64, rev_bytes: &[u8]) {
        self.observe_lidar_with_activity(mono_ms, rev_bytes, false);
    }

    pub fn observe_lidar_with_activity(
        &mut self,
        mono_ms: u64,
        rev_bytes: &[u8],
        actively_driving: bool,
    ) {
        self.scans_seen += 1;
        self.last_scan_mono_ms = Some(mono_ms);
        self.latest_sectors = compute_lidar_sectors(rev_bytes, &self.mount);

        // Run scan-to-map localization at 10 Hz while moving or actively driving so accepted
        // LiDAR fixes stay fresher than the effectiveness monitor's 175 ms staleness budget,
        // while staying at 1 Hz when idle to preserve idle power headroom.
        let need_seed = self.map_revision == 0;
        let moving = !self.tracker.is_stationary();
        let should_localize =
            need_seed || moving || actively_driving || self.scans_seen.is_multiple_of(10);
        if !should_localize {
            return;
        }

        let samples: Vec<_> = ld19::decode(rev_bytes)
            .frames
            .into_iter()
            .flat_map(|f| f.samples)
            .collect();
        if samples.len() < 40 {
            return;
        }
        let allow_map_update = need_seed || moving || self.scans_seen.is_multiple_of(10);
        let res = self.tracker.localize_and_fuse_scan(
            &mut self.grid,
            &self.mount,
            &samples,
            allow_map_update,
        );
        if let Some(m) = res.scan_match.as_ref().filter(|m| m.accepted) {
            self.last_lidar_fix = Some(Fix {
                at_ms: mono_ms,
                xy_m: [m.pose.x_m, m.pose.y_m],
            });
        }
        if res.fused.is_some() {
            self.map_revision += 1;
        }
        self.maybe_record_trail();
    }

    fn maybe_record_trail(&mut self) {
        let p = self.tracker.pose();
        let append = match self.trail.back() {
            None => true,
            Some(last) => {
                (p.x_m - last.x_m).hypot(p.y_m - last.y_m) >= 0.04
                    || bearing_deg(p.heading_deg, last.heading_deg).abs() >= 15.0
            }
        };
        if append {
            if self.trail.len() >= MAX_TRAIL_POINTS {
                self.trail.pop_front();
            }
            self.trail.push_back(PoseDto::from(p));
        }
    }

    pub fn reset_map(&mut self, keep_landmarks: bool) {
        let prev_pose = self.tracker.pose();
        self.grid.reset();
        self.tracker.rebase_pose(Pose::default());
        self.map_revision = 0;
        self.last_lidar_fix = None;
        self.trail.clear();
        self.trail.push_back(PoseDto::from(Pose::default()));
        if keep_landmarks {
            // Re-express retained landmarks in the new origin frame (where the rover now sits
            // at (0, 0, 0°)) so physical obstacle offsets relative to Mouse stay invariant across
            // map resets.
            if !self.landmarks.is_empty() {
                let (sin_h, cos_h) = prev_pose.heading_deg.to_radians().sin_cos();
                for lm in &mut self.landmarks {
                    let wx = lm.x_m - prev_pose.x_m;
                    let wy = lm.y_m - prev_pose.y_m;
                    lm.x_m = wx * cos_h - wy * sin_h;
                    lm.y_m = wx * sin_h + wy * cos_h;
                }
                self.persist_landmarks();
            }
        } else {
            self.landmarks.clear();
            self.persist_landmarks();
        }
    }

    /// Project all `low_obstacle == true` landmarks from world frame into Mouse's current
    /// chassis body frame (`+x_right, +y_fwd`) as synthetic keep-out perimeter points for
    /// `moused`'s real-time curved-arc Reflex.
    pub fn low_obstacle_body_points(&self) -> Vec<(f32, f32)> {
        let pose = self.tracker.pose();
        let (sin_h, cos_h) = pose.heading_deg.to_radians().sin_cos();
        let mut pts = Vec::new();
        for lm in &self.landmarks {
            if !lm.low_obstacle {
                continue;
            }
            let wx = lm.x_m - pose.x_m;
            let wy = lm.y_m - pose.y_m;
            // World (+x right, +y north/fwd@0°) -> chassis body (+x right, +y fwd).
            let bx = wx * cos_h - wy * sin_h;
            let by = wx * sin_h + wy * cos_h;
            if bx.hypot(by) > 1.8 {
                continue;
            }
            let r = lm
                .radius_m
                .clamp(MIN_LANDMARK_RADIUS_M, MAX_LANDMARK_RADIUS_M);
            pts.push((bx as f32, by as f32));
            for i in 0..VIRTUAL_RING_POINTS {
                let ang = (i as f64 / VIRTUAL_RING_POINTS as f64) * std::f64::consts::TAU;
                pts.push(((bx + r * ang.cos()) as f32, (by + r * ang.sin()) as f32));
            }
        }
        pts
    }

    /// Build a planning grid with all `low_obstacle == true` landmarks stamped as occupied
    /// rings so frontier path planning routes around below-LiDAR objects.
    fn grid_with_low_obstacles(&self) -> OccupancyGrid {
        let mut g = self.grid.clone();
        let has_low = self.landmarks.iter().any(|lm| lm.low_obstacle);
        if !has_low {
            return g;
        }
        let synth_mount = Mount {
            forward_deg: 0.0,
            right_offset_m: 0.0,
            forward_offset_m: 0.0,
            masked_raw_deg: Vec::new(),
            min_range_m: 0.04,
            max_range_m: 2.0,
        };
        for lm in &self.landmarks {
            if !lm.low_obstacle {
                continue;
            }
            let r_mm = (lm.radius_m.clamp(0.05, 0.50) * 1000.0).round() as u16;
            let samples: Vec<ld19::Sample> = (0..24)
                .map(|i| ld19::Sample {
                    angle_deg: i as f64 * 15.0,
                    range_mm: r_mm,
                    confidence: 200,
                })
                .collect();
            let center = Pose {
                x_m: lm.x_m,
                y_m: lm.y_m,
                heading_deg: 0.0,
            };
            // Two passes exceed OCCUPIED_THRESHOLD (2 * 0.85 = 1.70 > 0.60).
            g.integrate_scan(center, &synth_mount, &samples);
            g.integrate_scan(center, &synth_mount, &samples);
        }
        g
    }

    pub fn upsert_landmark(
        &mut self,
        req: LandmarkUpsert,
        unix_s: u64,
    ) -> Result<Landmark, String> {
        let name = req.name.trim().to_owned();
        if name.is_empty() || name.len() > 80 {
            return Err("landmark name must be 1..=80 characters".to_owned());
        }
        let radius_m = req
            .radius_m
            .clamp(MIN_LANDMARK_RADIUS_M, MAX_LANDMARK_RADIUS_M);
        if !radius_m.is_finite() {
            return Err("landmark radius_m must be finite".to_owned());
        }

        let pose = self.tracker.pose();
        let (sin_h, cos_h) = pose.heading_deg.to_radians().sin_cos();
        let (x_m, y_m) = match (
            req.x_m,
            req.y_m,
            req.dx_m,
            req.dy_m,
            req.bearing_deg,
            req.range_m,
        ) {
            (Some(x), Some(y), _, _, _, _) => {
                if !x.is_finite() || !y.is_finite() {
                    return Err("landmark x_m and y_m must be finite".to_owned());
                }
                (x, y)
            }
            (_, _, Some(dx_fwd), Some(dy_right), _, _) => {
                if !dx_fwd.is_finite() || !dy_right.is_finite() {
                    return Err("landmark dx_m and dy_m must be finite".to_owned());
                }
                // Local (+dx_fwd, +dy_right) -> world (+x right, +y fwd@0°).
                (
                    pose.x_m + dx_fwd * sin_h + dy_right * cos_h,
                    pose.y_m + dx_fwd * cos_h - dy_right * sin_h,
                )
            }
            (_, _, _, _, Some(b_deg), Some(r_m)) => {
                if !b_deg.is_finite() || !r_m.is_finite() || !(0.05..=8.0).contains(&r_m) {
                    return Err("landmark bearing_deg/range_m invalid (range 0.05..=8.0 m)".into());
                }
                let world_ang = (pose.heading_deg + b_deg).to_radians();
                (
                    pose.x_m + r_m * world_ang.sin(),
                    pose.y_m + r_m * world_ang.cos(),
                )
            }
            _ => {
                return Err(
                    "provide world (x_m, y_m), local (dx_m, dy_m), or polar (bearing_deg, range_m)"
                        .to_owned(),
                );
            }
        };

        let x_m = (x_m * 1000.0).round() / 1000.0;
        let y_m = (y_m * 1000.0).round() / 1000.0;
        let kind = if req.kind.trim().is_empty() {
            default_landmark_kind()
        } else {
            req.kind.trim().chars().take(32).collect()
        };
        let note: String = req.note.trim().chars().take(240).collect();

        let saved = if let Some(existing) = self
            .landmarks
            .iter_mut()
            .find(|l| l.name.eq_ignore_ascii_case(&name))
        {
            existing.name = name;
            existing.x_m = x_m;
            existing.y_m = y_m;
            existing.kind = kind;
            existing.note = note;
            existing.radius_m = radius_m;
            existing.low_obstacle = req.low_obstacle;
            existing.updated_unix_s = unix_s;
            existing.clone()
        } else {
            if self.landmarks.len() >= MAX_LANDMARKS {
                self.landmarks.remove(0);
            }
            let lm = Landmark {
                id: self.next_landmark_id,
                name,
                x_m,
                y_m,
                kind,
                note,
                radius_m,
                low_obstacle: req.low_obstacle,
                updated_unix_s: unix_s,
            };
            self.next_landmark_id += 1;
            self.landmarks.push(lm.clone());
            lm
        };
        self.persist_landmarks();
        Ok(saved)
    }

    pub fn delete_landmark(&mut self, name: Option<&str>, all: bool) -> usize {
        let before = self.landmarks.len();
        if all {
            self.landmarks.clear();
        } else if let Some(target) = name {
            self.landmarks
                .retain(|l| !l.name.eq_ignore_ascii_case(target.trim()));
        }
        let removed = before - self.landmarks.len();
        if removed > 0 {
            self.persist_landmarks();
        }
        removed
    }

    fn persist_landmarks(&self) {
        let Some(ref path) = self.landmarks_path else {
            return;
        };
        if let Some(parent) = path.parent() {
            let _ = fs::create_dir_all(parent);
        }
        if let Ok(text) = serde_json::to_string_pretty(&self.landmarks) {
            let tmp = path.with_extension("json.tmp");
            if fs::write(&tmp, text).is_ok() {
                let _ = fs::rename(tmp, path);
            }
        }
    }

    pub fn find_landmark(&self, name: &str) -> Option<&Landmark> {
        let needle = name.trim();
        self.landmarks
            .iter()
            .find(|l| l.name.eq_ignore_ascii_case(needle))
    }

    /// Plan a clearance-centered route to a world-frame `(goal_x_m, goal_y_m)` destination
    /// using the live occupancy grid plus pinned `low_obstacle` landmarks.
    pub fn plan_goto(
        &self,
        goal_x_m: f64,
        goal_y_m: f64,
        standoff_m: f64,
    ) -> Result<PlannedRoute, String> {
        let grid = self.grid_with_low_obstacles();
        plan_clearance_path(&grid, self.tracker.pose(), goal_x_m, goal_y_m, standoff_m)
    }

    /// Convert a rover-local `(dx_fwd_m, dy_right_m)` offset into world coordinates.
    pub fn local_to_world(&self, dx_fwd_m: f64, dy_right_m: f64) -> Option<[f64; 2]> {
        if !dx_fwd_m.is_finite() || !dy_right_m.is_finite() {
            return None;
        }
        let pose = self.tracker.pose();
        let (sin_h, cos_h) = pose.heading_deg.to_radians().sin_cos();
        Some([
            pose.x_m + dx_fwd_m * sin_h + dy_right_m * cos_h,
            pose.y_m + dx_fwd_m * cos_h - dy_right_m * sin_h,
        ])
    }

    /// Convert an absolute world `(x_m, y_m)` position into rover-local `(dx_fwd_m, dy_right_m)`
    /// relative to the live SLAM pose. Returns `None` if coordinates are non-finite or map isn't seeded.
    pub fn world_to_local(&self, wx_m: f64, wy_m: f64) -> Option<(f64, f64)> {
        if !wx_m.is_finite() || !wy_m.is_finite() || self.map_revision == 0 {
            return None;
        }
        let pose = self.tracker.pose();
        let (sin_h, cos_h) = pose.heading_deg.to_radians().sin_cos();
        let dwx = wx_m - pose.x_m;
        let dwy = wy_m - pose.y_m;
        Some((dwx * sin_h + dwy * cos_h, dwx * cos_h - dwy * sin_h))
    }

    /// Plan a clearance-centered route to a rover-local `(dx_m forward, dy_m right)` offset.
    pub fn plan_goto_local(
        &self,
        dx_fwd_m: f64,
        dy_right_m: f64,
        standoff_m: f64,
    ) -> Result<PlannedRoute, String> {
        let [gx, gy] = self
            .local_to_world(dx_fwd_m, dy_right_m)
            .ok_or_else(|| "local coordinates dx_m and dy_m must be finite".to_owned())?;
        self.plan_goto(gx, gy, standoff_m)
    }

    /// Plan a clearance-centered route to a pinned landmark by name (using `standoff_m` or
    /// `lm.radius_m + 0.25 m` by default so Mouse parks cleanly facing it without colliding).
    pub fn plan_goto_landmark(
        &self,
        landmark_name: &str,
        standoff_m: Option<f64>,
    ) -> Result<PlannedRoute, String> {
        let lm = self
            .find_landmark(landmark_name)
            .ok_or_else(|| format!("unknown landmark '{landmark_name}'"))?;
        let standoff = standoff_m
            .filter(|s| s.is_finite() && *s >= 0.0)
            .unwrap_or((lm.radius_m + 0.25).clamp(0.22, 0.70));
        self.plan_goto(lm.x_m, lm.y_m, standoff)
    }

    /// Plan a continuous clearance-balanced 360° orbit around a pinned landmark or world center.
    pub fn plan_orbit(
        &self,
        landmark_name: Option<&str>,
        center_world: Option<(f64, f64)>,
        requested_radius_m: Option<f64>,
        clockwise: bool,
    ) -> Result<PlannedRoute, String> {
        let (cx, cy, obj_r) = if let Some(name) = landmark_name {
            let lm = self
                .find_landmark(name)
                .ok_or_else(|| format!("unknown landmark '{name}'"))?;
            (lm.x_m, lm.y_m, lm.radius_m)
        } else if let Some((x, y)) = center_world {
            (x, y, 0.04)
        } else {
            return Err("provide landmark name or (x_m, y_m) orbit center".to_owned());
        };
        let grid = self.grid_with_low_obstacles();
        plan_landmark_orbit(
            &grid,
            self.tracker.pose(),
            cx,
            cy,
            obj_r,
            requested_radius_m,
            clockwise,
        )
    }

    pub fn viewpoints(&self, policy: ExplorePolicy) -> Vec<ViewpointDto> {
        let pose = self.tracker.pose();
        let grid = self.grid_with_low_obstacles();
        let cands = recommend_views(&grid, pose, &self.mount, policy);
        let (sin_h, cos_h) = pose.heading_deg.to_radians().sin_cos();

        cands
            .into_iter()
            .map(|c| {
                let target_bearing = bearing_deg(
                    (c.pose.x_m - pose.x_m)
                        .atan2(c.pose.y_m - pose.y_m)
                        .to_degrees(),
                    pose.heading_deg,
                );
                let path_world: Vec<[f64; 2]> = c
                    .path
                    .iter()
                    .map(|&(wx, wy)| {
                        [
                            (wx * 1000.0).round() / 1000.0,
                            (wy * 1000.0).round() / 1000.0,
                        ]
                    })
                    .collect();
                // Skip starting point (0,0) when building local waypoints for POST /path.
                let path_local: Vec<LocalWaypointDto> = c
                    .path
                    .iter()
                    .skip(1)
                    .map(|&(wx, wy)| {
                        let dwx = wx - pose.x_m;
                        let dwy = wy - pose.y_m;
                        let dx_m = dwx * sin_h + dwy * cos_h;
                        let dy_m = dwx * cos_h - dwy * sin_h;
                        LocalWaypointDto {
                            dx_m: (dx_m * 1000.0).round() / 1000.0,
                            dy_m: (dy_m * 1000.0).round() / 1000.0,
                        }
                    })
                    .collect();
                let recommended_move = recommended_move_for_viewpoint(&path_local, c.turn_deg);
                ViewpointDto {
                    id: c.id.to_string(),
                    kind: c.kind.to_owned(),
                    pose: PoseDto::from(c.pose),
                    bearing_deg: (target_bearing * 10.0).round() / 10.0,
                    travel_m: (c.travel_m * 1000.0).round() / 1000.0,
                    turn_deg: (c.turn_deg * 10.0).round() / 10.0,
                    predicted_unknown_m2: (c.predicted_unknown_m2 * 1000.0).round() / 1000.0,
                    score: (c.geometry_score * 1000.0).round() / 1000.0,
                    path_world,
                    path_local,
                    recommended_move,
                }
            })
            .collect()
    }

    pub fn map_json(&self, include_cells: bool) -> Value {
        let counts = self.grid.counts();
        let cell_area = self.grid.cell_m() * self.grid.cell_m();
        let frontier_cells = self.grid.frontiers().len();
        let mut grid_obj = json!({
            "cols": self.grid.cols(),
            "rows": self.grid.rows(),
            "cell_m": self.grid.cell_m(),
            "min_x_m": self.grid.min_x_m(),
            "min_y_m": self.grid.min_y_m(),
        });
        if include_cells {
            // Compact ASCII row-major string ('?' unknown, '.' free, '#' occupied) for fast
            // HTTP transfer to external map renderers (e.g. Playtime / desktop clients).
            let mut cells = String::with_capacity(self.grid.cols() * self.grid.rows());
            for r in 0..self.grid.rows() {
                for c in 0..self.grid.cols() {
                    let ch = match self.grid.state(c, r) {
                        CellState::Unknown => '?',
                        CellState::Free => '.',
                        CellState::Occupied => '#',
                    };
                    cells.push(ch);
                }
            }
            if let Some(map) = grid_obj.as_object_mut() {
                map.insert("cells_encoding".into(), json!("ascii_row_major_?_.#"));
                map.insert("cells".into(), json!(cells));
            }
        }
        json!({
            "ok": true,
            "revision": self.map_revision,
            "pose": PoseDto::from(self.tracker.pose()),
            "stationary": self.tracker.is_stationary(),
            "known_free_m2": ((counts.free as f64 * cell_area) * 1000.0).round() / 1000.0,
            "known_occupied_m2": ((counts.occupied as f64 * cell_area) * 1000.0).round() / 1000.0,
            "frontier_cells": frontier_cells,
            "trail": self.trail,
            "landmarks": self.landmarks,
            "grid": grid_obj,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion::{DriveRequest, MotionSupervisor, TelemetryInput};

    fn crc8(data: &[u8]) -> u8 {
        let mut crc = 0u8;
        for &b in data {
            crc ^= b;
            for _ in 0..8 {
                crc = if (crc & 0x80) != 0 {
                    (crc << 1) ^ 0x4d
                } else {
                    crc << 1
                };
            }
        }
        crc
    }

    fn synth_ld19_rev(dist_mm: u16) -> Vec<u8> {
        let mut out = Vec::new();
        for step in 0..36 {
            let start_deg = (step * 10) as f64;
            let end_deg = start_deg + 9.1667;
            let mut pkt = [0u8; 47];
            pkt[0] = 0x54;
            pkt[1] = 0x2c;
            pkt[2..4].copy_from_slice(&3600u16.to_le_bytes());
            pkt[4..6].copy_from_slice(&((start_deg * 100.0).round() as u16).to_le_bytes());
            for i in 0..12 {
                let pos = 6 + i * 3;
                pkt[pos..pos + 2].copy_from_slice(&dist_mm.to_le_bytes());
                pkt[pos + 2] = 200;
            }
            pkt[42..44].copy_from_slice(&((end_deg * 100.0).round() as u16).to_le_bytes());
            pkt[44..46].copy_from_slice(&(step as u16).to_le_bytes());
            pkt[46] = crc8(&pkt[..46]);
            out.extend_from_slice(&pkt);
        }
        out
    }

    #[test]
    fn lidar_sectors_report_24_bins_with_rear_mask() {
        let rev = synth_ld19_rev(1200);
        let sectors = compute_lidar_sectors(&rev, &Mount::mouse());
        assert_eq!(sectors.len(), 24);
        let fwd = sectors.iter().find(|s| s.bearing_deg == 0).unwrap();
        assert!(!fwd.masked);
        assert_eq!(fwd.min_m, Some(1.2));
        let rear = sectors.iter().find(|s| s.bearing_deg == 180).unwrap();
        assert!(rear.masked);
        assert_eq!(rear.hits, 0);
    }

    #[test]
    fn visual_low_obstacle_landmark_vetoes_straight_drive_while_allowing_bypass_curve() {
        let mut world = LiveWorldState::new(None);
        let rev = synth_ld19_rev(1500);
        world.observe_lidar(100, &rev);

        // Pin a below-LiDAR box (like the LDROBOT flame-person box) 30 cm directly ahead!
        let lm = world
            .upsert_landmark(
                LandmarkUpsert {
                    name: "ldrobot_box".to_owned(),
                    x_m: None,
                    y_m: None,
                    dx_m: Some(0.30),
                    dy_m: Some(0.0),
                    bearing_deg: None,
                    range_m: None,
                    kind: "low_obstacle".to_owned(),
                    note: "Short box below 2D LiDAR plane".to_owned(),
                    radius_m: 0.08,
                    low_obstacle: true,
                },
                1_700_000_000,
            )
            .expect("upsert landmark");
        assert!((lm.y_m - 0.30).abs() < 0.002);
        assert!(lm.low_obstacle);

        let mut sup = MotionSupervisor::new(true);
        sup.set_virtual_obstacles(world.low_obstacle_body_points());
        let _ = sup.observe_lidar(100, &rev);
        let _ = sup.observe_telemetry(TelemetryInput {
            mono_ms: 100,
            v_volts: 11.8,
            l_mps: 0.0,
            r_mps: 0.0,
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            gz_raw: 0,
            raw_line: None,
        });

        // Driving straight into the invisible-to-LiDAR box is VETOED by curved-arc Reflex!
        let straight = sup.set_drive(
            110,
            DriveRequest {
                v_mps: 0.14,
                omega_rps: 0.0,
                lease_ms: 200,
                allow_reverse: false,
            },
        );
        assert!(
            matches!(straight, Err((409, ref m)) if m.contains("curved arc")),
            "expected low-obstacle curved-arc veto, got {straight:?}"
        );

        // Removing the landmark clears the virtual keep-out cleanly.
        assert_eq!(world.delete_landmark(Some("ldrobot_box"), false), 1);
        sup.set_virtual_obstacles(world.low_obstacle_body_points());
        assert!(
            sup.set_drive(
                120,
                DriveRequest {
                    v_mps: 0.14,
                    omega_rps: 0.0,
                    lease_ms: 200,
                    allow_reverse: false,
                }
            )
            .is_ok()
        );
    }

    #[test]
    fn polar_landmark_transforms_into_world_frame_and_map_json_includes_cells() {
        let mut world = LiveWorldState::new(None);
        world.observe_lidar(100, &synth_ld19_rev(1400));
        let lm = world
            .upsert_landmark(
                LandmarkUpsert {
                    name: "pancham".to_owned(),
                    x_m: None,
                    y_m: None,
                    dx_m: None,
                    dy_m: None,
                    bearing_deg: Some(90.0),
                    range_m: Some(0.80),
                    kind: "pokemon".to_owned(),
                    note: "In the white laundry basket".to_owned(),
                    radius_m: 0.08,
                    low_obstacle: false,
                },
                1_700_000_001,
            )
            .unwrap();
        assert!((lm.x_m - 0.80).abs() < 0.005);
        assert!(lm.y_m.abs() < 0.005);

        let snap = world.map_json(true);
        assert_eq!(snap["ok"], true);
        assert!(snap["known_free_m2"].as_f64().unwrap() > 1.0);
        let cells = snap["grid"]["cells"].as_str().unwrap();
        assert_eq!(cells.len(), 160 * 160);
        assert!(cells.contains('.'));
        assert!(cells.contains('#'));
    }

    #[test]
    fn recommended_move_for_viewpoint_avoids_blind_reverse_and_parses() {
        use crate::motion::StepMove;

        // Directly behind Mouse (brg = +180°, dx = -0.39): must emit a bounded pivot first!
        let rear = recommended_move_for_viewpoint(
            &[LocalWaypointDto {
                dx_m: -0.39,
                dy_m: 0.0,
            }],
            55.6,
        );
        assert!(rear.starts_with("pivot:"), "expected pivot, got {rear}");
        assert!(StepMove::parse_spec(&rear).is_ok(), "unparseable: {rear}");

        // Rear-left (brg = -120°): must pivot left (negative), not drive backward.
        let rear_left = recommended_move_for_viewpoint(
            &[LocalWaypointDto {
                dx_m: -0.20,
                dy_m: -0.35,
            }],
            -120.0,
        );
        assert_eq!(rear_left, "pivot:-90");
        assert!(StepMove::parse_spec(&rear_left).is_ok());

        // Forward single waypoint beyond 0.60 m gets clamped cleanly to <= MAX_WAYPOINT_M.
        let long_fwd = recommended_move_for_viewpoint(
            &[LocalWaypointDto {
                dx_m: 0.90,
                dy_m: 0.20,
            }],
            12.0,
        );
        assert!(long_fwd.starts_with("waypoint:"), "got {long_fwd}");
        assert!(
            StepMove::parse_spec(&long_fwd).is_ok(),
            "unparseable: {long_fwd}"
        );

        // Multi-waypoint forward curve emits a valid `path:` spec.
        let curve = recommended_move_for_viewpoint(
            &[
                LocalWaypointDto {
                    dx_m: 0.25,
                    dy_m: 0.10,
                },
                LocalWaypointDto {
                    dx_m: 0.50,
                    dy_m: 0.02,
                },
            ],
            5.0,
        );
        assert!(curve.starts_with("path:"), "got {curve}");
        assert!(StepMove::parse_spec(&curve).is_ok(), "unparseable: {curve}");

        // Turn-in-place viewpoint emits bounded pivot.
        let turn_only = recommended_move_for_viewpoint(&[], 135.0);
        assert_eq!(turn_only, "pivot:+90");
        assert!(StepMove::parse_spec(&turn_only).is_ok());
    }

    #[test]
    fn narrow_pylon_virtual_radius_preserves_32mm_bottle_and_clamps_at_25mm_floor() {
        let mut world = LiveWorldState::new(None);
        let bottle = world
            .upsert_landmark(
                LandmarkUpsert {
                    name: "bottle_pylon".to_owned(),
                    x_m: Some(0.20),
                    y_m: Some(0.0),
                    dx_m: None,
                    dy_m: None,
                    bearing_deg: None,
                    range_m: None,
                    kind: "pylon".to_owned(),
                    note: "6.2 cm glass bottle".to_owned(),
                    radius_m: 0.032,
                    low_obstacle: true,
                },
                1_700_000_000,
            )
            .expect("upsert narrow pylon");
        assert!((bottle.radius_m - 0.032).abs() < 1e-6);

        let pts = world.low_obstacle_body_points();
        let max_offset = pts
            .iter()
            .map(|&(bx, by)| (f64::from(bx) - 0.20).hypot(f64::from(by)))
            .fold(0.0_f64, f64::max);
        assert!(
            (max_offset - 0.032).abs() < 0.001,
            "virtual ring should preserve 0.032 m radius, got {max_offset:.4} m"
        );

        let tiny = world
            .upsert_landmark(
                LandmarkUpsert {
                    name: "tiny_pin".to_owned(),
                    x_m: Some(0.40),
                    y_m: Some(0.0),
                    dx_m: None,
                    dy_m: None,
                    bearing_deg: None,
                    range_m: None,
                    kind: "pylon".to_owned(),
                    note: "tiny".to_owned(),
                    radius_m: 0.01,
                    low_obstacle: true,
                },
                1_700_000_001,
            )
            .expect("upsert tiny pin");
        assert!((tiny.radius_m - MIN_LANDMARK_RADIUS_M).abs() < 1e-6);
    }

    #[test]
    fn clearance_planner_routes_around_low_obstacle_rejects_unreachable_and_plans_orbit() {
        let mut world = LiveWorldState::new(None);
        // Seed a wide open 2.0 m radius free room around origin.
        let open = synth_ld19_rev(2000);
        world.observe_lidar(100, &open);
        world.observe_lidar(200, &open);

        // Pin a below-LiDAR low_obstacle box dead ahead at (0.0, 0.55) with 12 cm radius.
        world
            .upsert_landmark(
                LandmarkUpsert {
                    name: "ldrobot_box".to_owned(),
                    x_m: Some(0.0),
                    y_m: Some(0.55),
                    dx_m: None,
                    dy_m: None,
                    bearing_deg: None,
                    range_m: None,
                    kind: "low_obstacle".to_owned(),
                    note: "Below LiDAR box".to_owned(),
                    radius_m: 0.12,
                    low_obstacle: true,
                },
                1_700_000_000,
            )
            .unwrap();

        // 1. Plan to (0.0, 1.15) directly behind the box -> must curve cleanly around it!
        let route = world.plan_goto(0.0, 1.15, 0.0).expect("route around box");
        assert!(
            route.local_waypoints.len() >= 2,
            "route around obstacle should bend via intermediate waypoints: {:?}",
            route.local_waypoints
        );
        assert!(
            route.min_clearance_m >= 0.149,
            "route must keep >= 15 cm clearance, got {}",
            route.min_clearance_m
        );
        // Verify at least one waypoint steps laterally around the box (|x| >= 0.20 m).
        assert!(
            route.world_waypoints.iter().any(|p| p[0].abs() >= 0.20),
            "expected lateral bypass around box at (0, 0.55): {:?}",
            route.world_waypoints
        );
        assert!(
            crate::motion::StepMove::parse_spec(&route.move_spec).is_ok(),
            "move_spec must parse cleanly: {}",
            route.move_spec
        );

        // 2. Goal outside mapped free space (walled off at 3.5 m) must be safely rejected.
        assert!(
            world.plan_goto(0.0, 3.5, 0.0).is_err(),
            "unreachable goal behind mapped room wall must be rejected"
        );

        // 3. Plan a continuous 360° orbit around a pinned glass bottle pylon at (0.45, 0.0)!
        world
            .upsert_landmark(
                LandmarkUpsert {
                    name: "nuka_cola".to_owned(),
                    x_m: Some(0.45),
                    y_m: Some(0.0),
                    dx_m: None,
                    dy_m: None,
                    bearing_deg: None,
                    range_m: None,
                    kind: "pylon".to_owned(),
                    note: "Orbit pylon".to_owned(),
                    radius_m: 0.032,
                    low_obstacle: true,
                },
                1_700_000_001,
            )
            .unwrap();
        let orbit = world
            .plan_orbit(Some("nuka_cola"), None, Some(0.32), true)
            .expect("360 deg orbit around nuka_cola");
        assert!(
            !orbit.truncated,
            "completed 360 deg orbit must never be truncated"
        );
        assert!(
            orbit.local_waypoints.len() >= 6,
            "orbit should contain a smooth closed ring of waypoints: {:?}",
            orbit.local_waypoints
        );
        assert!(orbit.total_length_m >= 1.5);
        // Confirm full 360-deg coverage across all 4 quadrants around (0.45, 0.0).
        assert!(orbit.world_waypoints.iter().any(|p| p[0] < 0.25));
        assert!(orbit.world_waypoints.iter().any(|p| p[0] > 0.65));
        assert!(orbit.world_waypoints.iter().any(|p| p[1] > 0.20));
        assert!(orbit.world_waypoints.iter().any(|p| p[1] < -0.20));
        assert!(
            crate::motion::StepMove::parse_spec(&orbit.move_spec).is_ok(),
            "orbit move_spec must parse cleanly: {}",
            orbit.move_spec
        );

        // 4. Oversized 45 cm radius orbit exceeds single-step 2.40 m limit -> must be rejected
        // explicitly rather than silently returning a truncated ~270 deg partial orbit.
        let oversized = world.plan_orbit(Some("nuka_cola"), None, Some(0.45), true);
        assert!(
            oversized.is_err(),
            "45 cm radius orbit exceeding single-step path length must be rejected, got: {:?}",
            oversized
        );

        // 5. Large landmark (radius_m > 0.14 m => min_safe_r > 0.36 m) with default radius=None
        // must return a clean Err rather than panicking inside f64::clamp.
        world
            .upsert_landmark(
                LandmarkUpsert {
                    name: "big_table".to_owned(),
                    x_m: Some(-0.55),
                    y_m: Some(0.0),
                    dx_m: None,
                    dy_m: None,
                    bearing_deg: None,
                    range_m: None,
                    kind: "furniture".to_owned(),
                    note: "Large obstacle".to_owned(),
                    radius_m: 0.20,
                    low_obstacle: false,
                },
                1_700_000_002,
            )
            .unwrap();
        let big_default = world.plan_orbit(Some("big_table"), None, None, true);
        assert!(
            big_default.is_err(),
            "default orbit on large landmark must return clean Err, got: {:?}",
            big_default
        );
    }

    #[test]
    fn reset_map_transforms_retained_landmarks_across_translation_and_heading() {
        // Verify both pure translation (0, 0.40, 0°) and combined translation + rotation (90°).
        for (pose_x, pose_y, pose_heading, body_right, body_fwd) in [
            (0.0_f64, 0.40_f64, 0.0_f64, 0.182_f64, 0.0_f64),
            (1.20_f64, -0.50_f64, 90.0_f64, 0.182_f64, 0.10_f64),
            (-0.35_f64, 0.65_f64, -135.0_f64, -0.22_f64, 0.30_f64),
        ] {
            let mut world = LiveWorldState::new(None);
            world.tracker.reset(Pose {
                x_m: pose_x,
                y_m: pose_y,
                heading_deg: pose_heading,
            });
            world
                .upsert_landmark(
                    LandmarkUpsert {
                        name: "side_box".to_owned(),
                        x_m: None,
                        y_m: None,
                        dx_m: Some(body_fwd),
                        dy_m: Some(body_right),
                        bearing_deg: None,
                        range_m: None,
                        kind: "low_obstacle".to_owned(),
                        note: "Side keep-out".to_owned(),
                        radius_m: 0.04,
                        low_obstacle: true,
                    },
                    1_700_000_010,
                )
                .unwrap();

            let before = world.low_obstacle_body_points();
            assert!(!before.is_empty());

            world.reset_map(true);
            let after = world.low_obstacle_body_points();
            assert_eq!(before.len(), after.len());
            for (b, a) in before.iter().zip(after.iter()) {
                assert!(
                    (b.0 - a.0).abs() < 1e-3 && (b.1 - a.1).abs() < 1e-3,
                    "body-frame virtual obstacle drifted across map reset at pose ({pose_x},{pose_y},{pose_heading}°): before={b:?} after={a:?}"
                );
            }
        }
    }

    #[test]
    fn last_lidar_fix_tracks_accepted_scan_matches_without_wheel_odometry_leakage() {
        let mut world = LiveWorldState::new(None);
        let rev = synth_ld19_rev(1200);

        // Initial seed scan builds the map without a prior match -> no accepted fix yet.
        world.observe_lidar_with_activity(100, &rev, true);
        assert_eq!(world.map_revision(), 1);
        assert!(world.last_lidar_fix().is_none());

        // Second scan matches against the seeded grid -> genuine accepted LiDAR fix near origin.
        world.observe_lidar_with_activity(200, &rev, true);
        let fix = world
            .last_lidar_fix()
            .expect("accepted scan match should publish a LiDAR fix");
        assert_eq!(fix.at_ms, 200);
        assert!(fix.xy_m[0].hypot(fix.xy_m[1]) < 0.03);

        // Spinning wheel encoders advances fused world.pose(), but MUST NOT mutate last_lidar_fix.
        world.observe_telemetry(220, 0.0, 0.0, 0.0, 0.0, Some(0), Some(0), 0);
        world.observe_telemetry(270, 0.12, 0.12, 0.6, 0.6, Some(50), Some(50), 0);
        world.observe_telemetry(320, 0.12, 0.12, 1.2, 1.2, Some(100), Some(100), 0);
        assert!(
            world.pose().y_m > 0.008,
            "fused pose should track wheel odometry between scans"
        );
        assert_eq!(
            world.last_lidar_fix(),
            Some(fix),
            "wheel-encoder dead-reckoning must never overwrite the independent LiDAR fix"
        );

        // Map reset invalidates the fix until the new map frame produces an accepted match.
        world.reset_map(true);
        assert!(world.last_lidar_fix().is_none());
    }
}
