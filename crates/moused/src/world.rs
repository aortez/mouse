//! Navigation, landmark persistence and wire views over the Pi's mouse-brain run.
//! The run owns all pose estimation, sensor windows, map updates and scan fixes.

use std::collections::VecDeque;
use std::fs;
use std::path::PathBuf;

use crate::motion::{
    MAX_PATH_RADIUS_M, MAX_PATH_TOTAL_M, MAX_PATH_WAYPOINTS, MAX_PIVOT_DEG, MAX_WAYPOINT_M,
    MIN_PIVOT_DEG, MIN_WAYPOINT_M,
};
use crate::planner::{PlannedRoute, plan_clearance_path, plan_landmark_orbit};
use mouse_brain::{
    Config, LIDAR, Run, Snapshot, Source, Stamp, Timing,
    perception::Tracking,
    sensors::{Imu, Wheels},
    terrain::{Alignment, live::LiveFrontHazard, tracks::Tracker as TerrainTracker},
};
use mouse_sim::{
    comparison::bearing_deg,
    effectiveness::Fix,
    frontier::{ExplorePolicy, recommend_views},
    ld19,
    occupancy::{CellState, DEFAULT_CELL_M, Mount, OccupancyGrid, Pose},
    spatial_memory::State as TrackState,
};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

const WORLD_HALF_EXTENT_M: f64 = 4.0;
const WORLD_HISTORY_LEN: usize = 256;
pub const MAX_TRAIL_POINTS: usize = 500;
const MAX_LANDMARKS: usize = 128;
const MAX_TACTILE_OBSTACLES: usize = 16;
const TACTILE_OBSTACLE_TTL_MS: u64 = 90_000;
const TACTILE_OBSTACLE_RADIUS_M: f64 = 0.06;
/// Only merge two tactile impacts when strictly inside the disk radius (40 mm < 60 mm)
/// so merging never loses coverage of a distinct nearby contact point.
const TACTILE_OBSTACLE_MERGE_DIST_M: f64 = 0.04;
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

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TrackedLowObstacle {
    pub id: usize,
    pub x_m: f64,
    pub y_m: f64,
    pub z_m: f64,
    pub radius_m: f64,
    pub state: String,
    pub hits: usize,
    pub last_seen_ms: u64,
}

/// Short-lived world-frame obstacle stamped from a physical console IMU bump during active motion.
/// Expires automatically after `TACTILE_OBSTACLE_TTL_MS` or on `/map/reset` so unseen low/glass
/// obstacles route Cruise & A* safely without permanently blocking cleared paths.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TactileObstacle {
    pub id: u64,
    pub x_m: f64,
    pub y_m: f64,
    pub radius_m: f64,
    pub dir: String,
    pub peak_mg: u16,
    pub created_mono_ms: u64,
    pub expires_mono_ms: u64,
    pub hits: u32,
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

/// Pinned inputs for rendering `GET /terrain/rear` off the daemon hub lock.
pub struct RearTerrainSnapshot {
    point: mouse_brain::Snapshot,
    rig: mouse_sim::rig::SensorRig,
    alignment: Option<mouse_brain::terrain::Alignment>,
    last_steady_up_body: Option<[f64; 3]>,
    now_ms: u64,
}

impl RearTerrainSnapshot {
    pub fn to_json(&self) -> serde_json::Value {
        Navigation::rear_terrain_json_from_snapshot(
            &self.point,
            self.rig,
            self.alignment,
            self.last_steady_up_body,
            self.now_ms,
        )
    }
}

pub struct Navigation {
    pub(crate) rig: mouse_sim::rig::SensorRig,
    pub(crate) depth_override: Option<(mouse_sim::tof::Mount, String)>,
    pub(crate) rear_depth_override: Option<(mouse_sim::tof::Mount, String)>,
    front_tof_seen: bool,
    rear_tof_seen: bool,
    run: Run,
    terrain_alignment: Option<Alignment>,
    terrain_tracker: Option<TerrainTracker>,
    last_steady_up_body: Option<[f64; 3]>,
    tracked_low_obstacles: Vec<TrackedLowObstacle>,
    /// Track IDs actively contradicted by confirmed clear live front ToF floor (`id -> pruned_ms`),
    /// preventing stale tracker reports from resurrecting cleared tracks unless freshly re-observed.
    pruned_track_ids: std::collections::HashMap<usize, u64>,
    tactile_obstacles: Vec<TactileObstacle>,
    next_tactile_id: u64,
    pose_uncertain: bool,
    pose_uncertain_reason: Option<String>,
    pose_uncertain_mono_ms: Option<u64>,
    lift_relocations: u64,
    trail: VecDeque<PoseDto>,
    landmarks_path: Option<PathBuf>,
    landmarks: Vec<Landmark>,
    next_landmark_id: u64,
}

impl Navigation {
    pub fn new(landmarks_path: Option<PathBuf>) -> Self {
        Self::with_source(landmarks_path, Source::Live)
    }

    pub fn with_source(landmarks_path: Option<PathBuf>, source: Source) -> Self {
        // Start every daemon boot on a clean map frame at (0, 0, 0°) instead of projecting
        // persisted landmarks from an earlier session/location onto the new origin.
        let mut trail = VecDeque::with_capacity(MAX_TRAIL_POINTS);
        trail.push_back(PoseDto::from(Pose::default()));
        Self {
            rig: Default::default(),
            depth_override: None,
            rear_depth_override: None,
            front_tof_seen: false,
            rear_tof_seen: false,
            run: Run::open(
                source,
                Config {
                    half_extent_m: WORLD_HALF_EXTENT_M,
                    cell_m: DEFAULT_CELL_M,
                    history_len: WORLD_HISTORY_LEN,
                },
            )
            .expect("built-in rover map dimensions"),
            terrain_alignment: None,
            terrain_tracker: None,
            last_steady_up_body: None,
            tracked_low_obstacles: Vec::new(),
            pruned_track_ids: std::collections::HashMap::new(),
            tactile_obstacles: Vec::new(),
            next_tactile_id: 1,
            pose_uncertain: false,
            pose_uncertain_reason: None,
            pose_uncertain_mono_ms: None,
            lift_relocations: 0,
            trail,
            landmarks_path,
            landmarks: Vec::new(),
            next_landmark_id: 1,
        }
    }

    /// Enable IMU-aligned live ToF tilt compensation and persistent parked
    /// low-obstacle tracking inside the shared world belief.
    pub fn configure_terrain(&mut self, alignment: Option<Alignment>) {
        self.terrain_alignment = alignment;
        self.terrain_tracker = alignment.map(|a| TerrainTracker::new(self.run.point(), a));
        self.last_steady_up_body = None;
        self.tracked_low_obstacles.clear();
        self.pruned_track_ids.clear();
    }

    fn sync_terrain_tracker(&mut self) {
        let Some(tracker) = self.terrain_tracker.as_mut() else {
            return;
        };
        if let Ok(true) = tracker.advance(self.run.point())
            && let Ok(report) = tracker.report(self.run.point())
        {
            let mut next = Vec::new();
            for t in report.tracks {
                if t.state == TrackState::Retired {
                    continue;
                }
                if let Some(&pruned_ms) = self.pruned_track_ids.get(&t.id) {
                    if t.state == TrackState::Observed && t.last_seen_ms > pruned_ms {
                        self.pruned_track_ids.remove(&t.id);
                    } else {
                        continue;
                    }
                }
                next.push(TrackedLowObstacle {
                    id: t.id,
                    x_m: (t.center_mm[0]).round() / 1000.0,
                    y_m: (t.center_mm[1]).round() / 1000.0,
                    z_m: (t.center_mm[2]).round() / 1000.0,
                    radius_m: (t.radius_mm / 1000.0).clamp(0.06, 0.25),
                    state: match t.state {
                        TrackState::Observed => "observed".into(),
                        TrackState::Remembered => "remembered".into(),
                        TrackState::Recheck => "recheck".into(),
                        TrackState::Retired => "retired".into(),
                    },
                    hits: t.hits,
                    last_seen_ms: t.last_seen_ms,
                });
            }
            self.tracked_low_obstacles = next;
        }
    }

    /// Prune remembered parked ToF tracks ONLY when confirmed horizontal floor cells
    /// (`|z| <= 25 mm`) actually cover that specific track's footprint center, and never
    /// prune freshly observed hits (`age < MAX_AGE_MS`), protecting 25–34 mm obstacles
    /// and central `NoDepth` holes.
    fn prune_tracked_low_obstacles_in_clear_front_floor(
        &mut self,
        now_ms: u64,
        live: &LiveFrontHazard,
    ) {
        if self.tracked_low_obstacles.is_empty() || live.floor_cell_body_xy_m.is_empty() {
            return;
        }
        let pose = self.pose();
        let (sin_h, cos_h) = pose.heading_deg.to_radians().sin_cos();
        let pruned = &mut self.pruned_track_ids;
        self.tracked_low_obstacles.retain(|tr| {
            // Never prune freshly observed parked hits (protects 25–34 mm obstacles below
            // the 35 mm live low-obstacle threshold).
            if now_ms.saturating_sub(tr.last_seen_ms) < mouse_brain::terrain::MAX_AGE_MS {
                return true;
            }
            let wx = tr.x_m - pose.x_m;
            let wy = tr.y_m - pose.y_m;
            let bx = wx * cos_h - wy * sin_h;
            let by = wx * sin_h + wy * cos_h;
            let footprint_r = tr.radius_m.clamp(0.06, 0.10);
            let mut center_hit = false;
            let mut footprint_hits = 0usize;
            for &[fx, fy] in &live.floor_cell_body_xy_m {
                let d = (f64::from(fx) - bx).hypot(f64::from(fy) - by);
                if d <= 0.055 {
                    center_hit = true;
                }
                if d <= footprint_r {
                    footprint_hits += 1;
                }
            }
            if center_hit && footprint_hits >= 2 {
                pruned.insert(tr.id, now_ms);
                false
            } else {
                true
            }
        });
    }

    pub fn live_front_hazard(&self, now_ms: u64) -> LiveFrontHazard {
        LiveFrontHazard::observe_with_fallback(
            self.point(),
            self.terrain_alignment,
            self.rig.lidar().forward_offset_m,
            now_ms,
            self.last_steady_up_body,
        )
    }

    pub fn live_rear_hazard(&self, now_ms: u64) -> LiveFrontHazard {
        LiveFrontHazard::observe_rear_with_fallback(
            self.point(),
            self.terrain_alignment,
            self.rig.lidar().forward_offset_m,
            now_ms,
            self.last_steady_up_body,
        )
    }

    pub fn tracked_low_obstacles(&self) -> &[TrackedLowObstacle] {
        &self.tracked_low_obstacles
    }

    /// Persistent low-obstacle tracks with freshness states aged against `now_ms`
    /// (`observed` -> `remembered` after `MAX_AGE_MS`, -> `recheck` after `REVISIT_MS`).
    pub fn tracked_low_obstacles_at(&self, now_ms: u64) -> Vec<TrackedLowObstacle> {
        let ref_ms = now_ms.max(self.point().decision_ms());
        self.tracked_low_obstacles
            .iter()
            .cloned()
            .map(|mut tr| {
                let age_ms = ref_ms.saturating_sub(tr.last_seen_ms);
                if tr.state != "retired" {
                    if age_ms >= mouse_sim::spatial_memory::REVISIT_MS {
                        tr.state = "recheck".into();
                    } else if tr.state == "observed" && age_ms > mouse_brain::terrain::MAX_AGE_MS {
                        tr.state = "remembered".into();
                    }
                }
                tr
            })
            .collect()
    }

    /// Active non-stale tracked low obstacles eligible to act as Reflex and planning barriers.
    /// Excludes tracks whose actual age has reached `REVISIT_MS` (10 s) or `retired` tracks,
    /// while preserving recent ambiguous `recheck` tracks (`age < REVISIT_MS`, e.g. `Isolated`).
    pub fn active_tracked_low_obstacles_at(&self, now_ms: u64) -> Vec<TrackedLowObstacle> {
        let ref_ms = now_ms.max(self.point().decision_ms());
        self.tracked_low_obstacles_at(ref_ms)
            .into_iter()
            .filter(|tr| {
                tr.state != "retired"
                    && ref_ms.saturating_sub(tr.last_seen_ms)
                        < mouse_sim::spatial_memory::REVISIT_MS
            })
            .collect()
    }

    /// Record a directional chassis bumper impact in world coordinates with a 90 s TTL.
    /// Vertical bumps (e.g. carpet seams) return `None` and do not stamp impassable walls.
    pub fn record_tactile_bump(
        &mut self,
        now_ms: u64,
        dir: &str,
        peak_mg: u16,
    ) -> Option<TactileObstacle> {
        // Place tactile disk center just outside Mouse's ±0.105 m × ±0.125 m chassis box so
        // driving or turning further into the collision is vetoed while straight retreat stays clear.
        let (bx_right_m, by_fwd_m) = match dir {
            "front" => (0.0_f64, 0.19_f64),
            "rear" => (0.0_f64, -0.19_f64),
            "left" => (-0.17_f64, 0.02_f64),
            "right" => (0.17_f64, 0.02_f64),
            _ => return None,
        };
        self.tactile_obstacles
            .retain(|o| o.expires_mono_ms > now_ms);
        let pose = self.pose();
        let (sin_h, cos_h) = pose.heading_deg.to_radians().sin_cos();
        let wx = ((pose.x_m + by_fwd_m * sin_h + bx_right_m * cos_h) * 1000.0).round() / 1000.0;
        let wy = ((pose.y_m + by_fwd_m * cos_h - bx_right_m * sin_h) * 1000.0).round() / 1000.0;
        let expires = now_ms.saturating_add(TACTILE_OBSTACLE_TTL_MS);

        if let Some(existing) = self
            .tactile_obstacles
            .iter_mut()
            .find(|o| (o.x_m - wx).hypot(o.y_m - wy) <= TACTILE_OBSTACLE_MERGE_DIST_M)
        {
            // Center on the newest physical contact (distance <= 40 mm keeps both old & new
            // points covered inside the 60 mm disk while guaranteeing exact newest-hit coverage).
            existing.x_m = wx;
            existing.y_m = wy;
            existing.expires_mono_ms = expires;
            existing.peak_mg = existing.peak_mg.max(peak_mg);
            existing.hits = existing.hits.saturating_add(1);
            existing.dir = dir.to_owned();
            return Some(existing.clone());
        }

        if self.tactile_obstacles.len() >= MAX_TACTILE_OBSTACLES {
            self.tactile_obstacles.remove(0);
        }
        let obs = TactileObstacle {
            id: self.next_tactile_id,
            x_m: wx,
            y_m: wy,
            radius_m: TACTILE_OBSTACLE_RADIUS_M,
            dir: dir.to_owned(),
            peak_mg,
            created_mono_ms: now_ms,
            expires_mono_ms: expires,
            hits: 1,
        };
        self.next_tactile_id = self.next_tactile_id.saturating_add(1);
        self.tactile_obstacles.push(obs.clone());
        Some(obs)
    }

    pub fn tactile_obstacles_at(&self, now_ms: u64) -> Vec<TactileObstacle> {
        self.tactile_obstacles
            .iter()
            .filter(|o| o.expires_mono_ms > now_ms)
            .cloned()
            .collect()
    }

    /// Flag that the rover's physical world pose is uncertain (e.g. after being lifted off the
    /// floor) until the map epoch is reset.
    pub fn note_pose_uncertain(&mut self, now_ms: u64, reason: &str) {
        self.pose_uncertain = true;
        self.pose_uncertain_reason = Some(reason.to_owned());
        self.pose_uncertain_mono_ms = Some(now_ms);
        if reason.contains("lift") {
            self.lift_relocations = self.lift_relocations.saturating_add(1);
        }
    }

    /// Explicitly record a lift relocation (sets `pose_uncertain` and increments
    /// `lift_relocations` independently of the human-readable source string).
    pub fn note_lift_relocation(&mut self, now_ms: u64, reason: &str) {
        self.pose_uncertain = true;
        self.pose_uncertain_reason = Some(reason.to_owned());
        self.pose_uncertain_mono_ms = Some(now_ms);
        self.lift_relocations = self.lift_relocations.saturating_add(1);
    }

    pub fn pose_uncertain(&self) -> bool {
        self.pose_uncertain
    }

    pub fn pose_uncertain_reason(&self) -> Option<&str> {
        self.pose_uncertain_reason.as_deref()
    }

    pub fn pose_uncertain_mono_ms(&self) -> Option<u64> {
        self.pose_uncertain_mono_ms
    }

    pub fn lift_relocations(&self) -> u64 {
        self.lift_relocations
    }

    pub fn map_epoch(&self) -> u64 {
        self.point().map_epoch()
    }

    pub fn point(&self) -> &Snapshot {
        self.run.point()
    }

    pub fn pose(&self) -> Pose {
        self.point().pose()
    }

    #[cfg(test)]
    pub fn set_pose_for_test(&mut self, pose: Pose) {
        self.run.correct_pose(pose).unwrap();
    }

    pub fn map_revision(&self) -> u64 {
        u64::from(self.point().map_revision())
    }

    pub fn trail_len(&self) -> usize {
        self.trail.len()
    }

    pub fn landmarks(&self) -> &[Landmark] {
        &self.landmarks
    }

    pub fn last_lidar_fix(&self) -> Option<Fix> {
        self.point().last_lidar_fix()
    }

    pub fn front_tof_seen(&self) -> bool {
        self.front_tof_seen
    }

    pub fn rear_tof_seen(&self) -> bool {
        self.rear_tof_seen
    }

    pub fn depth(
        &mut self,
        receipt_ms: u64,
        available_ms: u64,
        frame: Option<mouse_sim::tof::Grid>,
    ) -> Result<(), mouse_brain::Error> {
        self.front_tof_seen = true;
        self.run.advance_to(available_ms)?;
        if let Some((mount, ref calibration)) = self.depth_override {
            self.run
                .receive_depth_with_mount(receipt_ms, frame, mount, calibration)?;
        } else {
            self.run.receive_depth_on(receipt_ms, frame, self.rig)?;
        }
        self.sync_terrain_tracker();
        let live = self.live_front_hazard(available_ms);
        if live.available && live.tilt_applied {
            self.last_steady_up_body = Some(live.up_body);
        }
        if live.available
            && live.floor_points >= 12
            && live.low_points.is_empty()
            && live.drop_points.is_empty()
        {
            self.prune_tracked_low_obstacles_in_clear_front_floor(available_ms, &live);
        }
        Ok(())
    }

    pub fn rear_depth(
        &mut self,
        receipt_ms: u64,
        available_ms: u64,
        frame: Option<mouse_sim::tof::Grid>,
    ) -> Result<(), mouse_brain::Error> {
        self.rear_tof_seen = true;
        self.run.advance_to(available_ms)?;
        let (mount, calibration) = self.rear_depth_override.as_ref().map_or_else(
            || {
                (
                    mouse_sim::tof::Mount {
                        forward_mm: -104.2,
                        height_mm: 109.0,
                        yaw_right_deg: 180.0,
                        pitch_down_deg: 15.0,
                        roll_right_down_deg: 0.0,
                    },
                    "mouse_r02_rear_15_v1",
                )
            },
            |(m, c)| (*m, c.as_str()),
        );
        self.run
            .receive_rear_depth_with_mount(receipt_ms, frame, mount, calibration)?;
        let live = self.live_rear_hazard(available_ms);
        if live.available && live.tilt_applied {
            self.last_steady_up_body = Some(live.up_body);
        }
        Ok(())
    }

    /// JSON snapshot for `GET /terrain/rear`: latest upright 8×8 rear ToF frame,
    /// mount metadata, per-cell hazard classes, and live 3-frame rear hazard summary.
    pub fn rear_terrain_json(&self, now_ms: u64) -> serde_json::Value {
        Self::rear_terrain_json_from_snapshot(
            self.point(),
            self.rig,
            self.terrain_alignment,
            self.last_steady_up_body,
            now_ms,
        )
    }

    /// Snapshot parameters needed to compute `GET /terrain/rear` off the hub lock.
    pub fn rear_terrain_snapshot(&self, now_ms: u64) -> Option<RearTerrainSnapshot> {
        let current = self.point();
        let point = current.at(now_ms.max(current.decision_ms())).ok()?;
        Some(RearTerrainSnapshot {
            point,
            rig: self.rig,
            alignment: self.terrain_alignment,
            last_steady_up_body: self.last_steady_up_body,
            now_ms,
        })
    }

    pub fn rear_terrain_json_from_snapshot(
        point: &mouse_brain::Snapshot,
        rig: mouse_sim::rig::SensorRig,
        alignment: Option<mouse_brain::terrain::Alignment>,
        last_steady_up_body: Option<[f64; 3]>,
        now_ms: u64,
    ) -> serde_json::Value {
        use mouse_brain::sensors::{DepthFrame, REAR_DEPTH};
        let live = LiveFrontHazard::observe_rear_with_fallback(
            point,
            alignment,
            rig.lidar().forward_offset_m,
            now_ms,
            last_steady_up_body,
        );
        let Ok(latest) = point.latest::<DepthFrame>(REAR_DEPTH) else {
            return json!({
                "available": false,
                "reason": "no rear ToF frames received yet",
            });
        };
        let age_ms = now_ms.saturating_sub(latest.stamp.captured_ms);
        let mount = latest.value.mount;
        let mut cell_kinds = [["none"; 8]; 8];
        let origin_z = mount.height_mm;
        for (r, row_cells) in cell_kinds.iter_mut().enumerate() {
            for (c, slot) in row_cells.iter_mut().enumerate() {
                let d = latest.value.raw_mm[r][c];
                if (1..4000).contains(&d) {
                    let z = origin_z + mount.ray(c, r)[2] * f64::from(d);
                    if z.abs() <= 35.0 {
                        *slot = "floor";
                    } else if z > 145.0 {
                        *slot = "raised";
                    }
                }
            }
        }
        for pt in &live.low_points {
            if pt.row < 8 && pt.col < 8 {
                cell_kinds[pt.row][pt.col] = "low";
            }
        }
        for pt in &live.drop_points {
            if pt.row < 8 && pt.col < 8 {
                cell_kinds[pt.row][pt.col] = "drop";
            }
        }
        json!({
            "available": true,
            "stamp": {
                "seq": latest.stamp.seq,
                "captured_ms": latest.stamp.captured_ms,
                "valid": latest.stamp.valid,
                "calibration": latest.stamp.calibration,
            },
            "age_ms": age_ms,
            "depth": {
                "raw_mm": latest.value.raw_mm,
                "mount": mount,
            },
            "cell_kinds": cell_kinds,
            "live_hazard": {
                "available": live.available,
                "age_ms": live.age_ms,
                "tilt_applied": live.tilt_applied,
                "low_points": live.low_points.len(),
                "drop_points": live.drop_points.len(),
                "nearest_low_m": live.nearest_low_m,
                "nearest_drop_m": live.nearest_drop_m,
            },
        })
    }

    pub fn telemetry(
        &mut self,
        ms: u64,
        imu: Imu,
        wheels: Wheels,
    ) -> Result<(), mouse_brain::Error> {
        self.run.receive_telemetry(ms, imu, wheels)?;
        self.maybe_record_trail();
        Ok(())
    }

    pub fn acoustic(
        &mut self,
        frame: &crate::acoustic::AcousticFrameEvent,
    ) -> Result<mouse_brain::Cursor, mouse_brain::Error> {
        let avail_ms = frame.available_ms.max(self.point().decision_ms());
        let captured_ms = frame.captured_ms.min(avail_ms);
        let mut stamp = Stamp::new(
            &frame.sensor,
            frame.seq,
            captured_ms,
            &frame.physical_frame,
            &frame.calibration,
        );
        stamp.available_ms = avail_ms;
        stamp.timing = Timing::EstimatedReceipt;
        stamp.uncertainty_ms = frame.uncertainty_ms;
        stamp.valid = frame.valid;
        self.run.publish(stamp, frame.features.clone())
    }

    pub fn lidar(
        &mut self,
        seq: u64,
        ms: u64,
        raw: &[u8],
        driving: bool,
    ) -> Result<(), mouse_brain::Error> {
        let samples = ld19::decode(raw)
            .frames
            .into_iter()
            .flat_map(|f| f.samples)
            .collect();
        let mut stamp = Stamp::new(LIDAR, seq, ms, "ld19", "inline");
        stamp.timing = Timing::Receipt;
        stamp.available_ms = ms.max(self.point().decision_ms());
        self.run.track_scan(
            stamp,
            self.rig.lidar(),
            samples,
            Tracking::Rover { driving },
        )?;
        self.maybe_record_trail();
        Ok(())
    }

    fn maybe_record_trail(&mut self) {
        let p = self.pose();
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
        self.reset_map_at(self.point().decision_ms(), keep_landmarks);
    }

    /// Reset the map epoch at the caller's monotonic time `now_ms` (bounded below by
    /// the current run clock) so delayed pre-reset observations cannot enter the new epoch.
    pub fn reset_map_at(&mut self, now_ms: u64, keep_landmarks: bool) {
        let prev_pose = self.pose();
        let reset_ms = now_ms.max(self.point().decision_ms());
        self.run.reset_map(reset_ms).expect("monotonic reset clock");
        self.tracked_low_obstacles.clear();
        self.pruned_track_ids.clear();
        self.tactile_obstacles.clear();
        self.pose_uncertain = false;
        self.pose_uncertain_reason = None;
        self.pose_uncertain_mono_ms = None;
        self.sync_terrain_tracker();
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

    /// Project all below-LiDAR obstacles (manual `low_obstacle` landmarks,
    /// persistent parked ToF tracks, and fresh live moving/parked ToF hazards)
    /// into Mouse's current chassis body frame (`+x_right, +y_fwd`) for Reflex
    /// and `RoamController` polar fusion.
    pub fn low_obstacle_body_points(&self) -> Vec<(f32, f32)> {
        self.low_obstacle_body_points_at(self.point().decision_ms())
    }

    pub fn low_obstacle_body_points_at(&self, now_ms: u64) -> Vec<(f32, f32)> {
        let pose = self.pose();
        let (sin_h, cos_h) = pose.heading_deg.to_radians().sin_cos();
        let mut pts = Vec::new();
        let mut push_world_disk = |wx_m: f64, wy_m: f64, radius_m: f64| {
            let wx = wx_m - pose.x_m;
            let wy = wy_m - pose.y_m;
            // World (+x right, +y north/fwd@0°) -> chassis body (+x right, +y fwd).
            let bx = wx * cos_h - wy * sin_h;
            let by = wx * sin_h + wy * cos_h;
            if bx.hypot(by) > 1.8 {
                return;
            }
            let r = radius_m.clamp(MIN_LANDMARK_RADIUS_M, MAX_LANDMARK_RADIUS_M);
            pts.push((bx as f32, by as f32));
            for i in 0..VIRTUAL_RING_POINTS {
                let ang = (i as f64 / VIRTUAL_RING_POINTS as f64) * std::f64::consts::TAU;
                pts.push(((bx + r * ang.cos()) as f32, (by + r * ang.sin()) as f32));
            }
        };
        for lm in &self.landmarks {
            if lm.low_obstacle {
                push_world_disk(lm.x_m, lm.y_m, lm.radius_m);
            }
        }
        for track in self.active_tracked_low_obstacles_at(now_ms) {
            push_world_disk(track.x_m, track.y_m, track.radius_m);
        }
        for obs in &self.tactile_obstacles {
            if obs.expires_mono_ms > now_ms {
                push_world_disk(obs.x_m, obs.y_m, obs.radius_m);
            }
        }
        let live = self.live_front_hazard(now_ms);
        pts.extend(live.body_points());
        let live_rear = self.live_rear_hazard(now_ms);
        pts.extend(live_rear.body_points());
        pts
    }

    /// Confirmed live rear drop-brink body-frame points `(right_m, forward_m)`
    /// kept distinct from solid low obstacles so `MotionSupervisor` can apply
    /// a dedicated reverse drop veto across positive and negative pitch.
    pub fn rear_drop_body_points(&self) -> Vec<(f32, f32)> {
        self.rear_drop_body_points_at(self.point().decision_ms())
    }

    pub fn rear_drop_body_points_at(&self, now_ms: u64) -> Vec<(f32, f32)> {
        self.live_rear_hazard(now_ms)
            .drop_points
            .iter()
            .map(|p| (p.body_xy_m[0], p.body_xy_m[1]))
            .collect()
    }

    /// True when any fused below-LiDAR obstacle (landmark, persistent ToF track,
    /// or fresh live front/rear ToF hazard) needs to be stamped onto the planning grid.
    pub fn has_low_obstacles(&self) -> bool {
        self.has_low_obstacles_at(self.point().decision_ms())
    }

    pub fn has_low_obstacles_at(&self, now_ms: u64) -> bool {
        self.landmarks.iter().any(|lm| lm.low_obstacle)
            || !self.active_tracked_low_obstacles_at(now_ms).is_empty()
            || self
                .tactile_obstacles
                .iter()
                .any(|o| o.expires_mono_ms > now_ms)
            || !self.live_front_hazard(now_ms).body_points().is_empty()
            || !self.live_rear_hazard(now_ms).body_points().is_empty()
    }

    pub fn planning_grid(&self) -> std::borrow::Cow<'_, OccupancyGrid> {
        self.planning_grid_at(self.point().decision_ms())
    }

    pub fn planning_grid_at(&self, now_ms: u64) -> std::borrow::Cow<'_, OccupancyGrid> {
        if self.has_low_obstacles_at(now_ms) {
            std::borrow::Cow::Owned(self.grid_with_low_obstacles_at(now_ms))
        } else {
            std::borrow::Cow::Borrowed(self.point().grid())
        }
    }

    fn grid_with_low_obstacles(&self) -> OccupancyGrid {
        self.grid_with_low_obstacles_at(self.point().decision_ms())
    }

    fn grid_with_low_obstacles_at(&self, now_ms: u64) -> OccupancyGrid {
        let mut g = self.point().grid().clone();
        let active_tracks = self.active_tracked_low_obstacles_at(now_ms);
        let mut live_pts = self.live_front_hazard(now_ms).body_points();
        live_pts.extend(self.live_rear_hazard(now_ms).body_points());
        let has_any = self.landmarks.iter().any(|lm| lm.low_obstacle)
            || !active_tracks.is_empty()
            || self
                .tactile_obstacles
                .iter()
                .any(|o| o.expires_mono_ms > now_ms)
            || !live_pts.is_empty();
        if !has_any {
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
        let mut stamp_disk = |x_m: f64, y_m: f64, radius_m: f64| {
            let r_mm = (radius_m.clamp(0.05, 0.50) * 1000.0).round() as u16;
            let samples: Vec<ld19::Sample> = (0..24)
                .map(|i| ld19::Sample {
                    angle_deg: i as f64 * 15.0,
                    range_mm: r_mm,
                    confidence: 200,
                })
                .collect();
            let center = Pose {
                x_m,
                y_m,
                heading_deg: 0.0,
            };
            // Two passes exceed OCCUPIED_THRESHOLD (2 * 0.85 = 1.70 > 0.60).
            g.integrate_scan(center, &synth_mount, &samples);
            g.integrate_scan(center, &synth_mount, &samples);
        };
        for lm in &self.landmarks {
            if lm.low_obstacle {
                stamp_disk(lm.x_m, lm.y_m, lm.radius_m);
            }
        }
        for track in &active_tracks {
            stamp_disk(track.x_m, track.y_m, track.radius_m);
        }
        for obs in &self.tactile_obstacles {
            if obs.expires_mono_ms > now_ms {
                stamp_disk(obs.x_m, obs.y_m, obs.radius_m);
            }
        }
        if !live_pts.is_empty() {
            let pose = self.pose();
            let (sin_h, cos_h) = pose.heading_deg.to_radians().sin_cos();
            for (bx_f, by_f) in live_pts {
                let bx = f64::from(bx_f);
                let by = f64::from(by_f);
                let wx = pose.x_m + by * sin_h + bx * cos_h;
                let wy = pose.y_m + by * cos_h - bx * sin_h;
                stamp_disk(wx, wy, 0.06);
            }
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

        let pose = self.pose();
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
        plan_clearance_path(&grid, self.pose(), goal_x_m, goal_y_m, standoff_m)
    }

    /// Convert a rover-local `(dx_fwd_m, dy_right_m)` offset into world coordinates.
    pub fn local_to_world(&self, dx_fwd_m: f64, dy_right_m: f64) -> Option<[f64; 2]> {
        if !dx_fwd_m.is_finite() || !dy_right_m.is_finite() {
            return None;
        }
        let pose = self.pose();
        let (sin_h, cos_h) = pose.heading_deg.to_radians().sin_cos();
        Some([
            pose.x_m + dx_fwd_m * sin_h + dy_right_m * cos_h,
            pose.y_m + dx_fwd_m * cos_h - dy_right_m * sin_h,
        ])
    }

    /// Convert an absolute world `(x_m, y_m)` position into rover-local `(dx_fwd_m, dy_right_m)`
    /// relative to the live SLAM pose. Returns `None` if coordinates are non-finite or map isn't seeded.
    pub fn world_to_local(&self, wx_m: f64, wy_m: f64) -> Option<(f64, f64)> {
        if !wx_m.is_finite() || !wy_m.is_finite() || self.map_revision() == 0 {
            return None;
        }
        let pose = self.pose();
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
            self.pose(),
            cx,
            cy,
            obj_r,
            requested_radius_m,
            clockwise,
        )
    }

    pub fn viewpoints(&self, policy: ExplorePolicy) -> Vec<ViewpointDto> {
        let pose = self.pose();
        let grid = self.grid_with_low_obstacles();
        let cands = recommend_views(&grid, pose, &self.rig.lidar(), policy);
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
        self.map_json_at(self.point().decision_ms(), include_cells)
    }

    pub fn map_json_at(&self, now_ms: u64, include_cells: bool) -> Value {
        let ref_ms = now_ms.max(self.point().decision_ms());
        let grid = self.point().grid();
        let counts = grid.counts();
        let cell_area = grid.cell_m() * grid.cell_m();
        let frontier_cells = grid.frontiers().len();
        let mut grid_obj = json!({
            "cols": grid.cols(),
            "rows": grid.rows(),
            "cell_m": grid.cell_m(),
            "min_x_m": grid.min_x_m(),
            "min_y_m": grid.min_y_m(),
        });
        if include_cells {
            // Compact ASCII row-major string ('?' unknown, '.' free, '#' occupied) for fast
            // HTTP transfer to external map renderers (e.g. Playtime / desktop clients).
            let mut cells = String::with_capacity(grid.cols() * grid.rows());
            for r in 0..grid.rows() {
                for c in 0..grid.cols() {
                    let ch = match grid.state(c, r) {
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
            "revision": self.map_revision(),
            "map_epoch": self.map_epoch(),
            "pose": PoseDto::from(self.pose()),
            "stationary": self.point().stationary(),
            "known_free_m2": ((counts.free as f64 * cell_area) * 1000.0).round() / 1000.0,
            "known_occupied_m2": ((counts.occupied as f64 * cell_area) * 1000.0).round() / 1000.0,
            "frontier_cells": frontier_cells,
            "trail_points": self.trail.len(),
            "trail_capacity": MAX_TRAIL_POINTS,
            "trail_saved_to_disk": false,
            "trail": self.trail,
            "landmarks": self.landmarks,
            "tracked_low_obstacles": self.tracked_low_obstacles_at(ref_ms),
            "tactile_obstacles": self.tactile_obstacles_at(ref_ms),
            "pose_uncertain": self.pose_uncertain,
            "pose_uncertain_reason": self.pose_uncertain_reason,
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
        let mut world = Navigation::new(None);
        world.lidar(1, 100, &rev, false).unwrap();
        let sectors = world.point().sectors();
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
        let mut world = Navigation::new(None);
        let rev = synth_ld19_rev(1500);
        world.lidar(1, 100, &rev, false).unwrap();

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
        let mut world = Navigation::new(None);
        world.lidar(1, 100, &synth_ld19_rev(1400), false).unwrap();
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
        let mut world = Navigation::new(None);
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
        let mut world = Navigation::new(None);
        // Seed a wide open 2.0 m radius free room around origin.
        let open = synth_ld19_rev(2000);
        world.lidar(1, 100, &open, false).unwrap();
        world.lidar(2, 200, &open, false).unwrap();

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
            let mut world = Navigation::new(None);
            world.set_pose_for_test(Pose {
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
        let mut world = Navigation::new(None);
        let rev = synth_ld19_rev(1200);

        // Initial seed scan builds the map without a prior match -> no accepted fix yet.
        world.lidar(1, 100, &rev, true).unwrap();
        assert_eq!(world.map_revision(), 1);
        assert!(world.last_lidar_fix().is_none());

        // Second scan matches against the seeded grid -> genuine accepted LiDAR fix near origin.
        world.lidar(2, 200, &rev, true).unwrap();
        let fix = world
            .last_lidar_fix()
            .expect("accepted scan match should publish a LiDAR fix");
        assert_eq!(fix.at_ms, 200);
        assert!(fix.xy_m[0].hypot(fix.xy_m[1]) < 0.03);

        // Spinning wheel encoders advances fused world.pose(), but MUST NOT mutate last_lidar_fix.
        for (ms, speed, cm, ticks) in [
            (220, 0., 0., 0),
            (270, 0.12, 0.6, 50),
            (320, 0.12, 1.2, 100),
        ] {
            world
                .telemetry(
                    ms,
                    Imu::gyro_only(0),
                    Wheels {
                        l_mps: speed,
                        r_mps: speed,
                        odl_cm: cm,
                        odr_cm: cm,
                        el_ticks: Some(ticks),
                        er_ticks: Some(ticks),
                        device_seq: None,
                    },
                )
                .unwrap();
        }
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

        let map = world.map_json(false);
        assert_eq!(map["trail_points"], 1);
        assert_eq!(map["trail_capacity"], MAX_TRAIL_POINTS);
        assert_eq!(map["trail_saved_to_disk"], false);
        assert_eq!(world.trail_len(), 1);
    }

    fn r06_test_mount() -> mouse_sim::tof::Mount {
        mouse_sim::tof::Mount {
            forward_mm: 101.5,
            height_mm: 107.0,
            yaw_right_deg: 5.8,
            pitch_down_deg: 8.5,
            roll_right_down_deg: 0.0,
        }
    }

    fn synth_floor_grid(mount: mouse_sim::tof::Mount) -> mouse_sim::tof::Grid {
        let mut grid = [[4000u16; 8]; 8];
        for (row, row_cells) in grid.iter_mut().enumerate() {
            for (col, cell) in row_cells.iter_mut().enumerate() {
                let ray = mount.ray(col, row);
                if ray[2] < -0.05 {
                    let d = mount.height_mm / -ray[2];
                    if (50.0..3800.0).contains(&d) {
                        *cell = d.round() as u16;
                    }
                }
            }
        }
        grid
    }

    #[test]
    fn live_tof_low_obstacle_fuses_into_planning_grid_and_reflex_soft_wall() {
        let mount = r06_test_mount();
        let mut world = Navigation::new(None);
        world.rig = mouse_sim::rig::SensorRig::Centered;
        world.depth_override = Some((mount, "mouse_r06_3p5_v1".into()));

        // Wide open 2.0 m LiDAR room: LiDAR alone sees no obstacle ahead.
        let rev = synth_ld19_rev(2000);
        world.lidar(1, 1_000, &rev, false).unwrap();

        // Feed 3 ToF frames with a low (~65 mm tall) obstacle dead ahead ~24 cm from ToF (~34 cm from pivot).
        let mut grid = synth_floor_grid(mount);
        grid[4][3] = 240;
        grid[4][4] = 240;
        for i in 0..3u64 {
            let t = 1_000 + i * 67;
            world.depth(t, t, Some(grid)).unwrap();
        }
        let now_ms = 1_150;

        // 1. Live fused body points report the low obstacle ahead.
        let body_pts = world.low_obstacle_body_points_at(now_ms);
        assert_eq!(
            body_pts.len(),
            2,
            "expected 2 live ToF low points: {body_pts:?}"
        );
        assert!(body_pts.iter().all(|&(_, by)| (0.30..=0.40).contains(&by)));

        // 2. Planning grid stamps the low obstacle while keeping the base SLAM grid untouched.
        let base_occ = world.point().grid().counts().occupied;
        let fused_occ = world.planning_grid_at(now_ms).counts().occupied;
        assert!(
            fused_occ > base_occ,
            "fused planning grid should mark live ToF obstacle occupied (base={base_occ}, fused={fused_occ})"
        );

        // 3. MotionSupervisor soft-wall Reflex decelerates forward motion due to fused ToF points.
        let mut sup = MotionSupervisor::new(true);
        sup.observe_lidar_on(now_ms, &rev, world.rig);
        sup.observe_telemetry(TelemetryInput {
            mono_ms: now_ms,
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

        // Baseline without virtual obstacles: full speed (scale == 1.0).
        sup.set_virtual_obstacles(Vec::new());
        sup.set_drive_with_soft_wall(
            now_ms,
            DriveRequest {
                v_mps: 0.16,
                omega_rps: 0.0,
                lease_ms: 200,
                allow_reverse: false,
            },
            true,
        )
        .unwrap();
        let (_, _, scale_open) = sup.drive_feedback();
        assert!((scale_open - 1.0).abs() < 1e-6);

        // With fused live ToF points: soft-wall slows or halts forward motion cleanly.
        sup.set_virtual_obstacles(body_pts);
        sup.set_drive_with_soft_wall(
            now_ms + 20,
            DriveRequest {
                v_mps: 0.16,
                omega_rps: 0.0,
                lease_ms: 200,
                allow_reverse: false,
            },
            true,
        )
        .unwrap();
        let (eff_v, _, scale_fused) = sup.drive_feedback();
        assert!(
            scale_fused < 0.75 && eff_v < 0.12,
            "expected fused ToF low obstacle at ~0.34 m to trigger soft-wall taper/stop (scale={scale_fused}, v={eff_v})"
        );
    }

    #[test]
    fn parked_r06_tof_burst_persists_tracked_low_obstacle_after_turning_away() {
        use mouse_brain::terrain::Gravity;
        let mount = r06_test_mount();
        let g = |v: [f64; 3]| Gravity {
            mean_counts: v,
            samples: 30,
            rms_fraction: 0.002,
        };
        let a = 10_f64.to_radians();
        let alignment = Alignment::fit([
            g([0.0, 0.0, 1000.0]),
            g([0.0, -1000.0 * a.sin(), 1000.0 * a.cos()]),
            g([1000.0 * a.sin(), 0.0, 1000.0 * a.cos()]),
        ])
        .unwrap();

        let mut world = Navigation::new(None);
        world.rig = mouse_sim::rig::SensorRig::Centered;
        world.depth_override = Some((mount, "mouse_r06_3p5_v1".into()));
        world.configure_terrain(Some(alignment));

        // Seed map with open LiDAR room at origin (0, 0, 0 deg).
        let rev = synth_ld19_rev(2000);
        world.lidar(1, 1_000, &rev, false).unwrap();

        // Build a parked 9-frame burst with a ~70 mm tall low object at ~300 mm from ToF
        // (~405 mm ahead of centered pivot).
        let mut grid = synth_floor_grid(mount);
        grid[4][3] = 280;
        grid[4][4] = 280;
        grid[5][3] = 280;
        grid[5][4] = 280;

        for i in 0..12u64 {
            let t = 1_020 + i * 50;
            // Alternate slightly so IMU vectors are not bit-identical (gravity.rs checks).
            let jitter = if i % 2 == 0 { 1.0 } else { -1.0 };
            world
                .telemetry(
                    t,
                    Imu {
                        device_ms: Some(t as u32),
                        gyro_z_raw: 0,
                        gyro_xy_raw: None,
                        accel_raw: Some([jitter, 0.0, 1000.0]),
                    },
                    Wheels {
                        l_mps: 0.0,
                        r_mps: 0.0,
                        odl_cm: 0.0,
                        odr_cm: 0.0,
                        el_ticks: Some(10),
                        er_ticks: Some(10),
                        device_seq: Some(i + 1),
                    },
                )
                .unwrap();
            if i == 4 {
                world.lidar(2, t, &rev, false).unwrap();
            }
            if i < 9 {
                world.depth(t, t, Some(grid)).unwrap();
            }
        }

        // Track should be created and positioned using the centered scanner offset (+0.003 m),
        // NOT shifted forward 5.5 cm by the Original rig offset.
        let tracks = world.tracked_low_obstacles();
        assert_eq!(
            tracks.len(),
            1,
            "expected 1 persistent ToF track: {tracks:?}"
        );
        assert!(
            (0.35..=0.45).contains(&tracks[0].y_m),
            "expected world y_m ~0.39 m for r06 centered rig, got {:?}",
            tracks[0]
        );
        assert_eq!(
            world.map_json(false)["tracked_low_obstacles"]
                .as_array()
                .unwrap()
                .len(),
            1
        );

        // Persistent track state ages cleanly from `observed` -> `remembered` -> `recheck`
        // when queried after `MAX_AGE_MS` / `REVISIT_MS` without a new parked burst.
        let aged_remembered = world.tracked_low_obstacles_at(
            tracks[0].last_seen_ms + mouse_brain::terrain::MAX_AGE_MS + 100,
        );
        assert_eq!(aged_remembered[0].state, "remembered");
        let recheck_ms = tracks[0].last_seen_ms + mouse_sim::spatial_memory::REVISIT_MS + 100;
        let aged_recheck = world.tracked_low_obstacles_at(recheck_ms);
        assert_eq!(aged_recheck[0].state, "recheck");
        // Aged `recheck` tracks MUST NOT act as hard Reflex or planning barriers.
        assert!(
            world.low_obstacle_body_points_at(recheck_ms).is_empty(),
            "stale recheck track must not inject hard Reflex virtual obstacles"
        );
        assert!(!world.has_low_obstacles_at(recheck_ms));

        // Turn 90 deg right and let live ToF frames expire (> 350 ms later):
        // persistent world track must STILL appear on the rover's left in body points & planning grid.
        world.set_pose_for_test(Pose {
            x_m: 0.0,
            y_m: 0.0,
            heading_deg: 90.0,
        });
        let later_ms = 5_000;
        assert!(!world.live_front_hazard(later_ms).available);
        let remembered = world.low_obstacle_body_points_at(later_ms);
        assert!(
            !remembered.is_empty(),
            "persistent track should still be projected into body frame after turning away"
        );
        // Originally at world (0, +0.39); facing +90 deg (East), it is now on our LEFT (bx < -0.25).
        assert!(
            remembered
                .iter()
                .any(|&(bx, by)| bx < -0.25 && by.abs() < 0.25),
            "expected remembered track on left side after +90 deg pivot, got: {remembered:?}"
        );

        // Turn back to face the original spot.
        // B1 regression: central 4 columns returning NoDepth (0) with 12+ outer floor cells
        // MUST NOT prune the remembered center obstacle!
        world.set_pose_for_test(Pose {
            x_m: 0.0,
            y_m: 0.0,
            heading_deg: 0.0,
        });
        let mut nodepth_center = synth_floor_grid(mount);
        for row in &mut nodepth_center {
            for cell in row.iter_mut().take(6).skip(2) {
                *cell = 0;
            }
        }
        for k in 0..3u64 {
            let t = later_ms + 50 + k * 67;
            world.depth(t, t, Some(nodepth_center)).unwrap();
        }
        assert_eq!(
            world.tracked_low_obstacles().len(),
            1,
            "NoDepth hole over central columns must NOT prune remembered center track"
        );
        assert!(!world.low_obstacle_body_points_at(later_ms + 250).is_empty());

        // B2 regression: a recent track (< REVISIT_MS) whose state is `recheck` (e.g. Isolated)
        // MUST keep Reflex protection until actual age >= REVISIT_MS or positive clear floor!
        world.tracked_low_obstacles[0].state = "recheck".into();
        let recent_recheck_ms = world.tracked_low_obstacles[0].last_seen_ms + 600;
        assert!(
            !world
                .low_obstacle_body_points_at(recent_recheck_ms)
                .is_empty(),
            "recent 600 ms ambiguous recheck track must retain Reflex protection"
        );

        // Now observe genuine clean flat floor directly through the obstacle footprint:
        // confirmed horizontal floor cells covering the center immediately prune the track!
        let flat_grid = synth_floor_grid(mount);
        for k in 0..3u64 {
            let t = later_ms + 400 + k * 67;
            world.depth(t, t, Some(flat_grid)).unwrap();
        }
        assert!(
            world.tracked_low_obstacles().is_empty(),
            "confirmed clear flat floor on front ToF must immediately prune contradicted track"
        );

        // B1 regression: a freshly observed ~28 mm low obstacle (below live 35 mm low threshold,
        // above parked tracker threshold) MUST NOT be pruned by surrounding floor cells!
        world.reset_map_at(later_ms + 700, true);
        let mut low_28mm = synth_floor_grid(mount);
        for (row_idx, row) in low_28mm.iter_mut().enumerate().take(7).skip(5) {
            for (col_idx, cell) in row.iter_mut().enumerate().take(5).skip(3) {
                let ray = mount.ray(col_idx, row_idx);
                let d = (mount.height_mm - 28.0) / -ray[2];
                *cell = d.round() as u16;
            }
        }
        let base_t = later_ms + 800;
        for i in 0..12u64 {
            let t = base_t + i * 50;
            let jitter = if i % 2 == 0 { 1.0 } else { -1.0 };
            world
                .telemetry(
                    t,
                    Imu {
                        device_ms: Some(t as u32),
                        gyro_z_raw: 0,
                        gyro_xy_raw: None,
                        accel_raw: Some([jitter, 0.0, 1000.0]),
                    },
                    Wheels {
                        l_mps: 0.0,
                        r_mps: 0.0,
                        odl_cm: 0.0,
                        odr_cm: 0.0,
                        el_ticks: Some(10),
                        er_ticks: Some(10),
                        device_seq: Some(100 + i),
                    },
                )
                .unwrap();
            if i == 4 {
                world.lidar(3, t, &rev, false).unwrap();
            }
            if i < 9 {
                world.depth(t, t, Some(low_28mm)).unwrap();
            }
        }
        assert!(
            !world.tracked_low_obstacles().is_empty(),
            "fresh 28 mm obstacle below live 35 mm cutoff must NOT be pruned by outer floor cells"
        );
        assert!(
            !world.low_obstacle_body_points_at(base_t + 700).is_empty(),
            "fresh 28 mm obstacle must retain Reflex virtual points"
        );

        // Map reset clears tracked low obstacles cleanly.
        world.reset_map_at(base_t + 900, true);
        assert!(world.tracked_low_obstacles().is_empty());
    }

    #[test]
    fn navigation_boot_prefers_clean_start_over_stale_landmarks_on_disk() {
        let dir = std::env::temp_dir().join(format!(
            "mouse-clean-boot-{}",
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let _ = fs::create_dir_all(&dir);
        let lm_path = dir.join("landmarks.json");

        // Persist a genuine Landmark fixture through the real serializer (valid updated_unix_s).
        {
            let mut prev_boot = Navigation::new(Some(lm_path.clone()));
            prev_boot
                .upsert_landmark(
                    LandmarkUpsert {
                        name: "stale_box".into(),
                        kind: "box".into(),
                        x_m: Some(0.15),
                        y_m: Some(0.25),
                        dx_m: None,
                        dy_m: None,
                        range_m: None,
                        bearing_deg: None,
                        radius_m: 0.12,
                        low_obstacle: true,
                        note: String::new(),
                    },
                    1_700_000_000,
                )
                .unwrap();
        }
        let persisted: Vec<Landmark> =
            serde_json::from_str(&fs::read_to_string(&lm_path).unwrap()).unwrap();
        assert_eq!(persisted.len(), 1);

        let mut world = Navigation::new(Some(lm_path.clone()));
        assert!(
            world.landmarks().is_empty(),
            "fresh daemon boot must start clean instead of projecting old landmarks.json onto (0,0,0)"
        );
        assert!(world.low_obstacle_body_points().is_empty());

        // Session landmarks still work normally and persist/clear on reset_map(false).
        world
            .upsert_landmark(
                LandmarkUpsert {
                    name: "fresh_box".into(),
                    kind: "box".into(),
                    x_m: Some(0.0),
                    y_m: Some(0.4),
                    dx_m: None,
                    dy_m: None,
                    range_m: None,
                    bearing_deg: None,
                    radius_m: 0.10,
                    low_obstacle: true,
                    note: String::new(),
                },
                1_700_000_000,
            )
            .unwrap();
        assert_eq!(world.landmarks().len(), 1);
        world.reset_map(false);
        assert!(world.landmarks().is_empty());
        let saved = fs::read_to_string(&lm_path).unwrap();
        assert_eq!(saved.trim(), "[]");
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn rear_tof_low_obstacle_fuses_into_body_points_and_vetoes_reverse_drive() {
        let mut world = Navigation::new(None);
        world.rig = mouse_sim::rig::SensorRig::Centered;
        let rear_mount = mouse_sim::tof::Mount {
            forward_mm: -104.2,
            height_mm: 109.0,
            yaw_right_deg: 180.0,
            pitch_down_deg: 15.0,
            roll_right_down_deg: 0.0,
        };
        world.rear_depth_override = Some((rear_mount, "mouse_r02_rear_15_v1".into()));

        // Build a flat floor frame behind Mouse, then place a low box 140 mm behind rear window
        // (~24 cm aft of pivot, inside the 25 cm reverse stop clearance).
        let mut frame = [[4000u16; 8]; 8];
        for (r, row) in frame.iter_mut().enumerate() {
            for (c, cell) in row.iter_mut().enumerate() {
                let ray = rear_mount.ray(c, r);
                if ray[2] < -0.05 {
                    let d = rear_mount.height_mm / -ray[2];
                    if (50.0..3800.0).contains(&d) {
                        *cell = d.round() as u16;
                    }
                }
            }
        }
        frame[4][3] = 140;
        frame[4][4] = 140;
        for i in 0..3u64 {
            let t = 1_000 + i * 67;
            world.rear_depth(t, t, Some(frame)).unwrap();
        }
        let now_ms = 1_180;
        let pts = world.low_obstacle_body_points_at(now_ms);
        assert!(
            pts.iter().any(|&(bx, by)| bx.abs() < 0.15 && by < -0.20),
            "rear ToF low obstacle should appear aft in body points: {pts:?}"
        );
        let rear_json = world.rear_terrain_json(now_ms);
        assert_eq!(rear_json["available"], true);
        assert_eq!(rear_json["live_hazard"]["low_points"], 2);
        assert_eq!(rear_json["cell_kinds"][4][3], "low");

        // Feed clear rear LiDAR (2.0 m) + rear ToF virtual obstacles into MotionSupervisor:
        // reverse drive must be vetoed by the below-LiDAR rear obstacle, while forward escape works!
        let mut sup = MotionSupervisor::new(true);
        let rev = synth_ld19_rev(2000);
        sup.observe_lidar_on(now_ms, &rev, world.rig);
        sup.observe_telemetry(TelemetryInput {
            mono_ms: now_ms,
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
        sup.set_virtual_obstacles(pts);
        let err = sup
            .set_drive(
                now_ms,
                DriveRequest {
                    v_mps: -0.14,
                    omega_rps: 0.0,
                    lease_ms: 200,
                    allow_reverse: true,
                },
            )
            .expect_err("rear low ToF obstacle must veto reverse drive");
        assert!(
            err.1.contains("virtual rear_clearance="),
            "expected virtual rear clearance veto, got: {err:?}"
        );
        sup.set_drive(
            now_ms + 20,
            DriveRequest {
                v_mps: 0.12,
                omega_rps: 0.0,
                lease_ms: 200,
                allow_reverse: false,
            },
        )
        .expect("forward escape away from rear ToF obstacle must stay allowed");
    }

    #[test]
    fn rear_drop_at_negative_pitch_vetoes_reverse_step_and_drive_while_allowing_forward_escape() {
        let mut world = Navigation::new(None);
        world.rig = mouse_sim::rig::SensorRig::Centered;
        let rear_mount = mouse_sim::tof::Mount {
            forward_mm: -104.2,
            height_mm: 109.0,
            yaw_right_deg: 180.0,
            pitch_down_deg: 15.0,
            roll_right_down_deg: 0.0,
        };
        world.rear_depth_override = Some((rear_mount, "mouse_r02_rear_15_v1".into()));

        // Synthesize a 140 mm drop across row 6..7 at -5 deg chassis pitch (nose down, rear up),
        // which shifts the floor-intersection brink just past 250 mm (> solid reverse stop floor).
        let pitch_rad = (-5.0_f64).to_radians();
        let up = [0.0, -pitch_rad.sin(), pitch_rad.cos()];
        world.last_steady_up_body = Some(up);
        let fwd_m = world.rig.lidar().forward_offset_m;
        let origin = [
            0.0,
            fwd_m * 1000.0 + rear_mount.forward_mm,
            rear_mount.height_mm,
        ];
        let origin_z = origin[0] * up[0] + origin[1] * up[1] + origin[2] * up[2];
        let mut drop_frame = [[4000u16; 8]; 8];
        for (r, row) in drop_frame.iter_mut().enumerate() {
            for (c, cell) in row.iter_mut().enumerate() {
                let ray = rear_mount.ray(c, r);
                let ray_z = ray[0] * up[0] + ray[1] * up[1] + ray[2] * up[2];
                if ray_z < -0.05 {
                    let target_z = if r >= 6 { -140.0 } else { 0.0 };
                    let d = (origin_z - target_z) / -ray_z;
                    if (50.0..3800.0).contains(&d) {
                        *cell = d.round() as u16;
                    }
                }
            }
        }
        // Raw inverted PCB frame rotated 180 deg must match upright drop_frame exactly (B1 check).
        let raw_inverted = mouse_sim::tof::Mount::rotate_grid_180(drop_frame);
        let unrotated = mouse_sim::tof::Mount::rotate_grid_180(raw_inverted);
        assert_eq!(unrotated, drop_frame);

        for i in 0..3u64 {
            let t = 1_000 + i * 67;
            world.rear_depth(t, t, Some(unrotated)).unwrap();
        }
        let now_ms = 1_180;
        let drop_pts = world.rear_drop_body_points_at(now_ms);
        assert!(
            !drop_pts.is_empty(),
            "expected confirmed rear drops at -5 deg pitch"
        );
        let all_pts = world.low_obstacle_body_points_at(now_ms);

        let mut sup = MotionSupervisor::new(true);
        let rev = synth_ld19_rev(2000);
        sup.observe_lidar_on(now_ms, &rev, world.rig);
        sup.observe_telemetry(TelemetryInput {
            mono_ms: now_ms,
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
        sup.set_virtual_obstacles(all_pts);
        sup.set_rear_drop_points(drop_pts);

        // 1. Reverse Drive must be immediately vetoed by confirmed rear drop.
        let drv_err = sup
            .set_drive(
                now_ms,
                DriveRequest {
                    v_mps: -0.08,
                    omega_rps: 0.0,
                    lease_ms: 200,
                    allow_reverse: true,
                },
            )
            .expect_err("confirmed rear drop at -5 deg pitch must veto reverse drive");
        assert!(
            drv_err.1.contains("rear drop veto"),
            "expected rear drop veto, got: {drv_err:?}"
        );

        // 2. Bounded StepMove::reverse must also be immediately vetoed.
        let step_err = sup
            .start_step(
                now_ms,
                crate::motion::StepMove::reverse(0.10, None).unwrap(),
            )
            .expect_err("confirmed rear drop at -5 deg pitch must veto reverse step");
        assert!(
            step_err.1.contains("rear drop veto"),
            "expected rear drop veto on step, got: {step_err:?}"
        );

        // 3. Forward escape away from the rear drop remains allowed.
        sup.set_drive(
            now_ms + 20,
            DriveRequest {
                v_mps: 0.12,
                omega_rps: 0.0,
                lease_ms: 200,
                allow_reverse: false,
            },
        )
        .expect("forward escape away from rear drop must stay allowed");
    }

    #[test]
    fn tactile_bump_stamps_world_obstacle_merges_expires_and_clears_on_reset() {
        let mut world = Navigation::with_source(None, Source::Replay);
        // Pose facing +90° CW (+X is forward, -Y is right).
        world.set_pose_for_test(Pose {
            x_m: 1.0,
            y_m: 2.0,
            heading_deg: 90.0,
        });

        // Vertical bumps (carpet lip) never stamp impassable wall obstacles.
        assert!(world.record_tactile_bump(1_000, "vert", 600).is_none());
        assert!(world.tactile_obstacles_at(1_000).is_empty());

        // Front bump stamps a tactile disk 0.19 m ahead (+X in world frame at 90°).
        let front = world
            .record_tactile_bump(1_000, "front", 520)
            .expect("front bump stamps obstacle");
        assert!((front.x_m - 1.19).abs() < 1e-3, "got {}", front.x_m);
        assert!((front.y_m - 2.0).abs() < 1e-3, "got {}", front.y_m);
        assert_eq!(front.hits, 1);

        // Nearby repeated bump (<= 40 mm) merges, centers on newest hit, refreshes TTL, keeps max peak_mg.
        let merged = world
            .record_tactile_bump(5_000, "front", 710)
            .expect("merged obstacle");
        assert_eq!(merged.id, front.id);
        assert_eq!(merged.hits, 2);
        assert_eq!(merged.peak_mg, 710);
        assert_eq!(world.tactile_obstacles_at(5_000).len(), 1);

        // B7 regression: a distinct contact 145 mm away must NOT merge into the older disk.
        world.set_pose_for_test(Pose {
            x_m: 1.145,
            y_m: 2.0,
            heading_deg: 90.0,
        });
        let second = world
            .record_tactile_bump(6_000, "front", 540)
            .expect("second distinct front bump");
        assert_ne!(second.id, front.id);
        assert!((second.x_m - 1.335).abs() < 1e-3);
        assert_eq!(world.tactile_obstacles_at(6_000).len(), 2);

        // Tactile obstacle appears in low_obstacle_body_points_at AND stamps occupied cells on planning_grid_at.
        assert!(world.has_low_obstacles_at(6_000));
        let body_pts = world.low_obstacle_body_points_at(6_000);
        assert!(!body_pts.is_empty());
        assert!(
            body_pts.iter().any(|&(_, by)| by > 0.12 && by < 0.26),
            "expected front tactile ring outside chassis bumper: {body_pts:?}"
        );
        let grid = world.planning_grid_at(6_000);
        assert!(
            grid.counts().occupied > 0,
            "tactile obstacle must stamp occupied cells into planning grid"
        );

        // Obstacles expire cleanly after 90 s TTL.
        assert!(
            world
                .tactile_obstacles_at(6_000 + TACTILE_OBSTACLE_TTL_MS)
                .is_empty()
        );
        assert!(!world.has_low_obstacles_at(6_000 + TACTILE_OBSTACLE_TTL_MS));

        // Lift pose uncertainty flags map_json and clears along with tactile obstacles on reset_map_at.
        let _ = world.record_tactile_bump(100_000, "left", 480);
        world.note_pose_uncertain(100_000, "console_lift");
        assert!(world.pose_uncertain());
        assert_eq!(world.pose_uncertain_reason(), Some("console_lift"));
        assert_eq!(world.lift_relocations(), 1);
        let mj = world.map_json_at(100_000, false);
        assert_eq!(mj["pose_uncertain"], true);
        assert_eq!(mj["tactile_obstacles"].as_array().unwrap().len(), 1);

        world.reset_map_at(101_000, true);
        assert!(!world.pose_uncertain());
        assert!(world.pose_uncertain_reason().is_none());
        assert!(world.tactile_obstacles_at(101_000).is_empty());
    }
}
