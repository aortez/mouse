//! Shared sensor-only continuous roaming & exploration controller (`Cruise` / `Explore`).
//!
//! Designed to run identically inside `ExperimentRuntime` (offline Playground simulation)
//! and onboard `moused` on the Raspberry Pi: depends strictly on `Pose`, `PolarObservation`,
//! and `OccupancyGrid` (zero simulator truth, zero hardware handles), and returns
//! unsupervised differential wheel commands meant to pass through the Reflex safety choke point.

use std::collections::{BTreeMap, VecDeque};

use crate::comparison::bearing_deg;
use crate::occupancy::{CellState, OccupancyGrid, Pose};
use crate::patrol::{ROVER_RADIUS_M, TRACK_WIDTH_M};
use crate::polar::PolarObservation;

/// Spatial visit-recency bin size (metres).
const RECENCY_CELL_M: f64 = 0.25;
/// Minimum wall clearance required for BFS-routed corridor targets (metres).
const SAFE_CELL_CLEARANCE_M: f64 = ROVER_RADIUS_M as f64 + 0.055;
/// Minimum swept clearance along candidate dynamic-window arcs (metres).
const ARC_MIN_CLEARANCE_M: f64 = ROVER_RADIUS_M as f64 + 0.050;
/// Reflex scanner setback reference (matches `reflex.rs`).
const SCANNER_FORWARD_OFFSET_M: f64 = 0.058;
/// Replan rolling BFS target cadence (seconds).
const TARGET_REFRESH_S: f64 = 0.45;
/// Rolling lookahead distance along the safe BFS path (metres).
const LOOKAHEAD_M: f64 = 0.58;
/// Minimum translational displacement (metres) that counts as forward progress.
const PROGRESS_DIST_M: f64 = 0.08;
/// Minimum heading change (degrees) that counts as active turning progress.
const ESCAPE_PROGRESS_DEG: f64 = 15.0;
/// Seconds without angular or translational progress during escape before escalating recovery.
const ESCAPE_STALL_S: f64 = 2.0;
/// Seconds without translational or angular progress during forward driving before entering escape.
const DRIVE_STALL_S: f64 = 2.5;
/// Hard cap (seconds) on continuous escape/recovery time without `PROGRESS_DIST_M` translation.
const ESCAPE_MAX_TOTAL_S: f64 = 10.0;
/// Minimum forward cruising speed (m/s) for candidate arcs so Mouse stays above carpet
/// static-friction breakaway rather than crawling into ESP32 PID stall thresholds.
const MIN_CRUISE_SPEED_MPS: f64 = 0.09;
/// Bounded cautious straight back-off duration (s) and speed (m/s) when rear LiDAR is clear.
const BACKOFF_DURATION_S: f64 = 0.65;
const BACKOFF_SPEED_MPS: f64 = 0.09;
/// Rear LiDAR clearance thresholds (m) required to start and continue cautious back-off.
const BACKOFF_START_REAR_CLR_M: f64 = 0.32;
const BACKOFF_KEEP_REAR_CLR_M: f64 = 0.26;
/// Minimum turn away (degrees) required after a snag-triggered recovery before resuming forward.
const RECOVERY_MIN_TURN_DEG: f64 = 40.0;
/// Grace period (s) after starting recovery before a repeat external block escalates immediately.
const EXTERNAL_BLOCK_GRACE_S: f64 = 1.0;
/// Maximum stuck-escape recovery attempts before self-aborting cleanly (`stuck = true`).
const MAX_ESCAPE_RECOVERIES: u8 = 1;

/// High-level autonomous roaming intent sharing one continuous steering core.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum RoamMode {
    /// Continuous fluid roaming ("drive around"): keeps flowing smoothly across open
    /// space using visit-recency decay even after 100% of the room is mapped.
    #[default]
    Cruise,
    /// Information-seeking exploration: prioritizes unknown frontiers and finishes
    /// cleanly once no reachable frontiers remain.
    Explore,
}

impl RoamMode {
    pub const fn label(self) -> &'static str {
        match self {
            Self::Cruise => "Cruise",
            Self::Explore => "Explore",
        }
    }
}

/// Tuning & safety bounds for [`RoamController`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RoamConfig {
    pub mode: RoamMode,
    /// Maximum linear cruising speed (`m/s`).
    pub max_speed_mps: f64,
    /// Maximum angular turn rate (`rad/s`).
    pub max_omega_rps: f64,
    /// Seconds before a visited `0.25 m` cell returns to full novelty (`1.0`).
    pub recency_horizon_s: f64,
    /// Optional wall/sim time limit (`seconds`) after which roaming finishes cleanly.
    pub max_duration_s: Option<f64>,
    /// Optional cumulative travel limit (`metres`).
    pub max_distance_m: Option<f64>,
    /// Optional geofence radius (`metres`) around the pose where roaming started.
    pub home_radius_m: Option<f64>,
}

impl Default for RoamConfig {
    fn default() -> Self {
        Self {
            mode: RoamMode::Cruise,
            max_speed_mps: 0.30,
            max_omega_rps: 1.35,
            recency_horizon_s: 32.0,
            max_duration_s: None,
            max_distance_m: None,
            home_radius_m: None,
        }
    }
}

/// Output produced by one control tick of [`RoamController`].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RoamOutput {
    pub left_mps: f64,
    pub right_mps: f64,
    /// Current rolling world-frame lookahead target `(x_m, y_m)` along the safe corridor path.
    pub target_xy: Option<(f64, f64)>,
    /// True while performing a committed escape turn or cautious back-off out of a dead-end/snag.
    pub escaping: bool,
    /// True when the mission budget is met, no reachable frontiers remain (`Explore`), or stuck.
    pub done: bool,
    /// True when roaming self-aborted because recovery could not free the rover from a snag/block.
    pub stuck: bool,
}

/// Stateful, deterministic continuous roaming controller.
#[derive(Clone, Debug)]
pub struct RoamController {
    config: RoamConfig,
    /// Last visit timestamp (`s`) per coarse `0.25 m` world bin (`BTreeMap` for determinism).
    visited_at_s: BTreeMap<(i32, i32), f64>,
    start_time_s: Option<f64>,
    start_pose: Option<Pose>,
    prev_pose: Option<Pose>,
    distance_m: f64,
    last_plan_time_s: f64,
    cached_path: Vec<(f64, f64)>,
    prev_v_mps: f64,
    prev_omega_rps: f64,
    escape_dir: Option<f64>,
    escape_progress_pose: Option<Pose>,
    escape_no_progress_s: f64,
    escape_total_s: f64,
    escape_recoveries: u8,
    recovery_anchor_heading_deg: Option<f64>,
    backoff_remaining_s: f64,
    external_block_grace_s: f64,
    external_blocked: bool,
    drive_progress_pose: Option<Pose>,
    drive_no_progress_s: f64,
    stuck_time_s: f64,
    last_progress_pose: Option<Pose>,
}

impl Default for RoamController {
    fn default() -> Self {
        Self::new(RoamConfig::default())
    }
}

impl RoamController {
    pub fn new(config: RoamConfig) -> Self {
        Self {
            config,
            visited_at_s: BTreeMap::new(),
            start_time_s: None,
            start_pose: None,
            prev_pose: None,
            distance_m: 0.0,
            last_plan_time_s: f64::NEG_INFINITY,
            cached_path: Vec::new(),
            prev_v_mps: 0.0,
            prev_omega_rps: 0.0,
            escape_dir: None,
            escape_progress_pose: None,
            escape_no_progress_s: 0.0,
            escape_total_s: 0.0,
            escape_recoveries: 0,
            recovery_anchor_heading_deg: None,
            backoff_remaining_s: 0.0,
            external_block_grace_s: 0.0,
            external_blocked: false,
            drive_progress_pose: None,
            drive_no_progress_s: 0.0,
            stuck_time_s: 0.0,
            last_progress_pose: None,
        }
    }

    /// Notify the controller that an external motion-effectiveness check observed physical
    /// resistance (e.g. high PWM with low wheel travel) so recovery or self-abort engages
    /// promptly instead of grinding against an unseen obstacle.
    pub fn notify_blocked(&mut self) {
        self.external_blocked = true;
    }

    pub fn config(&self) -> RoamConfig {
        self.config
    }

    pub fn set_config(&mut self, config: RoamConfig) {
        self.config = config;
        self.last_plan_time_s = f64::NEG_INFINITY;
    }

    pub fn reset(&mut self) {
        *self = Self::new(self.config);
    }

    pub fn visited_cells_count(&self) -> usize {
        self.visited_at_s.len()
    }

    pub fn distance_m(&self) -> f64 {
        self.distance_m
    }

    pub fn current_target(&self) -> Option<(f64, f64)> {
        self.cached_path.last().copied()
    }

    /// Compute unsupervised differential wheel speeds for one control tick.
    pub fn step(
        &mut self,
        pose: Pose,
        polar: &PolarObservation,
        grid: &OccupancyGrid,
        time_s: f64,
        dt_s: f64,
    ) -> RoamOutput {
        let dt = dt_s.clamp(0.005, 0.25);
        let start_t = *self.start_time_s.get_or_insert(time_s);
        let start_pose = *self.start_pose.get_or_insert(pose);
        if let Some(prev) = self.prev_pose {
            self.distance_m += (pose.x_m - prev.x_m).hypot(pose.y_m - prev.y_m);
        }
        self.prev_pose = Some(pose);

        // Enforce optional duration / distance budgets cleanly.
        if self
            .config
            .max_duration_s
            .is_some_and(|lim| time_s - start_t >= lim)
            || self
                .config
                .max_distance_m
                .is_some_and(|lim| self.distance_m >= lim)
        {
            self.prev_v_mps = 0.0;
            self.prev_omega_rps = 0.0;
            return RoamOutput {
                done: true,
                ..RoamOutput::default()
            };
        }

        // Stamp visit-recency memory around Mouse's current bin.
        self.mark_visited(pose.x_m, pose.y_m, time_s);

        // Track spatial translation progress to break out of local deadlocks and reset escape
        // recovery counters once the rover has genuinely freed itself (>= PROGRESS_DIST_M).
        let lp = *self.last_progress_pose.get_or_insert(pose);
        if (pose.x_m - lp.x_m).hypot(pose.y_m - lp.y_m) >= PROGRESS_DIST_M {
            self.last_progress_pose = Some(pose);
            self.stuck_time_s = 0.0;
            self.escape_total_s = 0.0;
            self.escape_recoveries = 0;
        } else {
            self.stuck_time_s += dt;
        }

        self.external_block_grace_s = (self.external_block_grace_s - dt).max(0.0);
        let ext_blocked =
            std::mem::take(&mut self.external_blocked) && self.external_block_grace_s <= 0.0;

        // Refresh global safe corridor target periodically, when close to current goal, or when stuck.
        let need_replan = self.cached_path.is_empty()
            || (time_s - self.last_plan_time_s) >= TARGET_REFRESH_S
            || self.stuck_time_s >= 1.8
            || self
                .cached_path
                .last()
                .is_some_and(|&(tx, ty)| (tx - pose.x_m).hypot(ty - pose.y_m) < 0.28);

        if need_replan {
            self.cached_path = self.plan_corridor_path(pose, grid, start_pose, time_s);
            self.last_plan_time_s = time_s;
            if self.stuck_time_s >= 1.8 {
                self.stuck_time_s = 0.0;
            }
            if self.config.mode == RoamMode::Explore && self.cached_path.is_empty() {
                self.prev_v_mps = 0.0;
                self.prev_omega_rps = 0.0;
                return RoamOutput {
                    done: true,
                    ..RoamOutput::default()
                };
            }
        }

        let target_xy = self.rolling_lookahead(pose);
        let target_err_deg = target_xy.map(|(tx, ty)| {
            let world_deg = (tx - pose.x_m).atan2(ty - pose.y_m).to_degrees();
            bearing_deg(world_deg, pose.heading_deg)
        });

        let (front_clr, left_clr, right_clr, forward_blind) = sector_clearances(polar);

        // Helper closure to abort cleanly when recovery attempts are exhausted.
        let abort_stuck = |this: &mut Self| -> RoamOutput {
            this.prev_v_mps = 0.0;
            this.prev_omega_rps = 0.0;
            this.escape_dir = None;
            this.backoff_remaining_s = 0.0;
            RoamOutput {
                done: true,
                stuck: true,
                ..RoamOutput::default()
            }
        };

        // Escalate into a bounded recovery (optional cautious straight back-off when rear LiDAR
        // is unmasked & clear, followed by turning away from the snag in `next_dir`).
        let begin_recovery = |this: &mut Self, next_dir: f64| -> bool {
            if this.escape_recoveries >= MAX_ESCAPE_RECOVERIES {
                return false;
            }
            this.escape_recoveries += 1;
            this.escape_dir = Some(next_dir);
            this.escape_progress_pose = Some(pose);
            this.escape_no_progress_s = 0.0;
            this.recovery_anchor_heading_deg = Some(pose.heading_deg);
            this.drive_progress_pose = Some(pose);
            this.drive_no_progress_s = 0.0;
            this.external_block_grace_s = EXTERNAL_BLOCK_GRACE_S;
            this.last_plan_time_s = f64::NEG_INFINITY;
            if rear_clear_for_backoff(polar, BACKOFF_START_REAR_CLR_M) {
                this.backoff_remaining_s = BACKOFF_DURATION_S;
            } else {
                this.backoff_remaining_s = 0.0;
            }
            true
        };

        // 1. Continue an active cautious straight back-off if rear LiDAR stays unmasked & clear.
        if self.backoff_remaining_s > 0.0 {
            self.escape_total_s += dt;
            if self.escape_total_s >= ESCAPE_MAX_TOTAL_S {
                return abort_stuck(self);
            }
            if ext_blocked {
                // Backing up also met physical resistance; stop reversing and try the flipped pivot.
                self.backoff_remaining_s = 0.0;
                self.escape_progress_pose = Some(pose);
                self.escape_no_progress_s = 0.0;
                self.external_block_grace_s = EXTERNAL_BLOCK_GRACE_S;
            } else if !rear_clear_for_backoff(polar, BACKOFF_KEEP_REAR_CLR_M) {
                self.backoff_remaining_s = 0.0;
                self.escape_progress_pose = Some(pose);
                self.escape_no_progress_s = 0.0;
            } else {
                self.escape_progress_pose = Some(pose);
                self.escape_no_progress_s = 0.0;
                return self.step_backoff(dt, target_xy);
            }
        }

        // 2. Dead-end / tight-corner escape hysteresis + stuck-pivot recovery & self-abort.
        let should_enter_escape = forward_blind
            || front_clr < 0.255
            || (front_clr < 0.34 && target_err_deg.is_some_and(|e| e.abs() > 105.0));
        let recovery_turn_done = self
            .recovery_anchor_heading_deg
            .is_none_or(|h0| bearing_deg(pose.heading_deg, h0).abs() >= RECOVERY_MIN_TURN_DEG);
        let can_exit_escape = !forward_blind
            && front_clr >= 0.37
            && target_err_deg.is_none_or(|e| e.abs() < 72.0)
            && recovery_turn_done;

        if let Some(cur_dir) = self.escape_dir {
            self.escape_total_s += dt;
            if self.escape_total_s >= ESCAPE_MAX_TOTAL_S {
                return abort_stuck(self);
            }
            let ep = *self.escape_progress_pose.get_or_insert(pose);
            let turned_deg = bearing_deg(pose.heading_deg, ep.heading_deg).abs();
            let moved_m = (pose.x_m - ep.x_m).hypot(pose.y_m - ep.y_m);
            if turned_deg >= ESCAPE_PROGRESS_DEG || moved_m >= PROGRESS_DIST_M {
                self.escape_progress_pose = Some(pose);
                self.escape_no_progress_s = 0.0;
            } else {
                self.escape_no_progress_s += dt;
            }

            if can_exit_escape && !ext_blocked {
                self.escape_dir = None;
                self.escape_progress_pose = None;
                self.escape_no_progress_s = 0.0;
                self.recovery_anchor_heading_deg = None;
                self.drive_progress_pose = Some(pose);
                self.drive_no_progress_s = 0.0;
            } else if self.escape_no_progress_s >= ESCAPE_STALL_S || ext_blocked {
                if !begin_recovery(self, -cur_dir) {
                    return abort_stuck(self);
                }
                if self.backoff_remaining_s > 0.0 {
                    return self.step_backoff(dt, target_xy);
                }
            }
        } else {
            let dp = *self.drive_progress_pose.get_or_insert(pose);
            let turned_deg = bearing_deg(pose.heading_deg, dp.heading_deg).abs();
            let moved_m = (pose.x_m - dp.x_m).hypot(pose.y_m - dp.y_m);
            if turned_deg >= ESCAPE_PROGRESS_DEG || moved_m >= PROGRESS_DIST_M {
                self.drive_progress_pose = Some(pose);
                self.drive_no_progress_s = 0.0;
            } else {
                self.drive_no_progress_s += dt;
            }

            if self.drive_no_progress_s >= DRIVE_STALL_S || ext_blocked {
                let dir = if right_clr >= left_clr { 1.0 } else { -1.0 };
                if !begin_recovery(self, dir) {
                    return abort_stuck(self);
                }
                if self.backoff_remaining_s > 0.0 {
                    return self.step_backoff(dt, target_xy);
                }
            } else if should_enter_escape {
                let preferred = match target_err_deg {
                    Some(e) if e.abs() > 12.0 => {
                        let sign = e.signum();
                        let side_clr = if sign > 0.0 { right_clr } else { left_clr };
                        if side_clr >= 0.26 {
                            sign
                        } else if right_clr >= left_clr {
                            1.0
                        } else {
                            -1.0
                        }
                    }
                    _ => {
                        if right_clr >= left_clr {
                            1.0
                        } else {
                            -1.0
                        }
                    }
                };
                self.escape_dir = Some(preferred);
                self.escape_progress_pose = Some(pose);
                self.escape_no_progress_s = 0.0;
            }
        }

        let (raw_v, raw_omega, escaping) = if let Some(dir) = self.escape_dir {
            (0.0, dir * (self.config.max_omega_rps * 0.85), true)
        } else if let Some((v, omega)) =
            self.evaluate_best_arc(pose, polar, grid, time_s, target_err_deg, front_clr)
        {
            (v, omega, false)
        } else {
            let dir = if right_clr >= left_clr { 1.0 } else { -1.0 };
            self.escape_dir = Some(dir);
            self.escape_progress_pose = Some(pose);
            self.escape_no_progress_s = 0.0;
            (0.0, dir * (self.config.max_omega_rps * 0.85), true)
        };

        // Smooth acceleration limiting for fluid, natural driving feel.
        let max_dv = 0.85 * dt;
        let max_dw = 4.2 * dt;
        let v = if raw_v.abs() <= 1e-4 {
            // Decelerate crisply to zero into escape pivots from either forward or back-off.
            let step = 2.2 * dt;
            if self.prev_v_mps > 0.0 {
                (self.prev_v_mps - step).max(0.0)
            } else {
                (self.prev_v_mps + step).min(0.0)
            }
        } else {
            self.prev_v_mps + (raw_v - self.prev_v_mps).clamp(-max_dv, max_dv)
        };
        let omega = self.prev_omega_rps + (raw_omega - self.prev_omega_rps).clamp(-max_dw, max_dw);
        self.prev_v_mps = v;
        self.prev_omega_rps = omega;

        let half_diff = 0.5 * omega * TRACK_WIDTH_M;
        RoamOutput {
            left_mps: v + half_diff,
            right_mps: v - half_diff,
            target_xy,
            escaping,
            done: false,
            stuck: false,
        }
    }

    fn step_backoff(&mut self, dt: f64, target_xy: Option<(f64, f64)>) -> RoamOutput {
        self.backoff_remaining_s = (self.backoff_remaining_s - dt).max(0.0);
        let max_dv = if self.prev_v_mps > 0.0 {
            2.2 * dt
        } else {
            0.85 * dt
        };
        let max_dw = 4.2 * dt;
        let v = self.prev_v_mps + (-BACKOFF_SPEED_MPS - self.prev_v_mps).clamp(-max_dv, max_dv);
        let omega = self.prev_omega_rps + (0.0 - self.prev_omega_rps).clamp(-max_dw, max_dw);
        self.prev_v_mps = v;
        self.prev_omega_rps = omega;
        let half_diff = 0.5 * omega * TRACK_WIDTH_M;
        RoamOutput {
            left_mps: v + half_diff,
            right_mps: v - half_diff,
            target_xy,
            escaping: true,
            done: false,
            stuck: false,
        }
    }

    fn bin_key(x_m: f64, y_m: f64) -> (i32, i32) {
        (
            (x_m / RECENCY_CELL_M).round() as i32,
            (y_m / RECENCY_CELL_M).round() as i32,
        )
    }

    fn mark_visited(&mut self, x_m: f64, y_m: f64, time_s: f64) {
        let key = Self::bin_key(x_m, y_m);
        self.visited_at_s.insert(key, time_s);
    }

    fn novelty(&self, x_m: f64, y_m: f64, time_s: f64) -> f64 {
        let key = Self::bin_key(x_m, y_m);
        match self.visited_at_s.get(&key) {
            None => 1.0,
            Some(&last_t) => {
                let horizon = self.config.recency_horizon_s.max(2.0);
                ((time_s - last_t).max(0.0) / horizon).clamp(0.0, 1.0)
            }
        }
    }

    fn rolling_lookahead(&self, pose: Pose) -> Option<(f64, f64)> {
        if self.cached_path.is_empty() {
            return None;
        }
        // Find nearest point on cached path, then walk forward by LOOKAHEAD_M.
        let mut best_i = 0usize;
        let mut best_d = f64::INFINITY;
        for (i, &(px, py)) in self.cached_path.iter().enumerate() {
            let d = (px - pose.x_m).hypot(py - pose.y_m);
            if d < best_d {
                best_d = d;
                best_i = i;
            }
        }
        let mut accum = 0.0_f64;
        let mut prev = self.cached_path[best_i];
        for &(px, py) in &self.cached_path[(best_i + 1)..] {
            accum += (px - prev.0).hypot(py - prev.1);
            if accum >= LOOKAHEAD_M {
                return Some((px, py));
            }
            prev = (px, py);
        }
        self.cached_path.last().copied()
    }

    fn evaluate_best_arc(
        &self,
        pose: Pose,
        polar: &PolarObservation,
        grid: &OccupancyGrid,
        time_s: f64,
        target_err_deg: Option<f64>,
        front_clr: f64,
    ) -> Option<(f64, f64)> {
        // Extract obstacle hit points in body frame (+x right, +y forward) once per tick.
        let mut hits_body = [(0.0_f64, 0.0_f64); 36];
        let mut hit_count = 0usize;
        for bin in &polar.bins {
            if bin.masked {
                continue;
            }
            if let Some(r) = bin.range_m {
                let (sb, cb) = f64::from(bin.bearing_deg).to_radians().sin_cos();
                let bx = f64::from(r) * sb;
                let by = f64::from(r) * cb + f64::from(polar.scanner_forward_m);
                hits_body[hit_count] = (bx, by);
                hit_count += 1;
            }
        }
        let hits = &hits_body[..hit_count];

        let max_w = self.config.max_omega_rps;
        let max_v = self.config.max_speed_mps;
        let (sin_h, cos_h) = pose.heading_deg.to_radians().sin_cos();

        // Candidate angular rates: 21 uniform samples + pure-pursuit rate toward rolling target.
        let mut candidates = [0.0_f64; 22];
        for (i, slot) in candidates[..21].iter_mut().enumerate() {
            let frac = (i as f64 / 20.0) * 2.0 - 1.0;
            *slot = frac * max_w;
        }
        candidates[21] = target_err_deg
            .map(|e| (e.to_radians() * 1.8).clamp(-max_w, max_w))
            .unwrap_or(0.0);

        let clr_speed_scale = ((front_clr - 0.22) / 0.30).clamp(0.45, 1.0);
        let min_v = MIN_CRUISE_SPEED_MPS.min(max_v);
        let sample_times = [0.22_f64, 0.45, 0.72, 1.00];

        let mut best: Option<(f64, f64, f64)> = None;
        for &omega in &candidates {
            let turn_frac = (omega.abs() / max_w.max(1e-3)).min(1.0);
            let v =
                (max_v * (1.0 - 0.45 * turn_frac).clamp(0.45, 1.0) * clr_speed_scale).max(min_v);

            let mut min_clr = f64::INFINITY;
            let mut novelty_sum = 0.0_f64;
            let mut valid = true;
            let mut end_bx = 0.0_f64;
            let mut end_by = 0.0_f64;

            for &t in &sample_times {
                let (bx, by) = integrate_body_arc(v, omega, t);
                end_bx = bx;
                end_by = by;
                // Check world belief grid occupancy.
                let wx = pose.x_m + by * sin_h + bx * cos_h;
                let wy = pose.y_m + by * cos_h - bx * sin_h;
                if matches!(grid.state_at(wx, wy), Some(CellState::Occupied)) {
                    valid = false;
                    break;
                }
                novelty_sum += self.novelty(wx, wy, time_s);

                for &(hx, hy) in hits {
                    let d = (hx - bx).hypot(hy - by);
                    if d < min_clr {
                        min_clr = d;
                    }
                }
                if min_clr < ARC_MIN_CLEARANCE_M {
                    valid = false;
                    break;
                }
            }
            if !valid {
                continue;
            }

            let avg_novelty = novelty_sum / sample_times.len() as f64;
            let arc_bearing_deg = end_bx.atan2(end_by).to_degrees();
            let align_score = match target_err_deg {
                Some(tgt) => {
                    let diff = bearing_deg(tgt, arc_bearing_deg).to_radians();
                    2.6 * diff.cos()
                }
                None => 0.4 * (1.0 - turn_frac),
            };
            let clearance_score = 1.7 * ((min_clr - ARC_MIN_CLEARANCE_M) / 0.35).clamp(0.0, 1.0);
            let novelty_score = 0.75 * avg_novelty;
            let speed_score = 0.35 * (v / max_v.max(1e-3));
            let smooth_penalty = 0.45 * ((omega - self.prev_omega_rps) / max_w.max(1e-3)).abs();
            let score =
                align_score + clearance_score + novelty_score + speed_score - smooth_penalty;

            if best.is_none_or(|(bs, _, _)| score > bs) {
                best = Some((score, v, omega));
            }
        }

        best.map(|(_, v, omega)| (v, omega))
    }

    /// Run a fast clearance-aware BFS over known `Free` cells to pick the best reachable
    /// cruise/explore destination and return the safe waypoint path to it.
    fn plan_corridor_path(
        &self,
        pose: Pose,
        grid: &OccupancyGrid,
        start_pose: Pose,
        time_s: f64,
    ) -> Vec<(f64, f64)> {
        let cols = grid.cols();
        let rows = grid.rows();
        let n = cols * rows;
        if n == 0 {
            return Vec::new();
        }
        let cell_m = grid.cell_m();
        let Some((sc, sr)) = grid.cell_of(pose.x_m, pose.y_m) else {
            return Vec::new();
        };

        // 1. Multi-source BFS clearance map (in grid steps) from all Occupied cells.
        let mut obs_dist = vec![u16::MAX; n];
        let mut q = VecDeque::new();
        for r in 0..rows {
            for c in 0..cols {
                if grid.state(c, r) == CellState::Occupied {
                    let idx = r * cols + c;
                    obs_dist[idx] = 0;
                    q.push_back((c, r));
                }
            }
        }
        let dirs4: [(isize, isize); 4] = [(1, 0), (-1, 0), (0, 1), (0, -1)];
        while let Some((c, r)) = q.pop_front() {
            let next_d = obs_dist[r * cols + c].saturating_add(1);
            if next_d > 14 {
                continue;
            }
            for (dc, dr) in dirs4 {
                let nc = c as isize + dc;
                let nr = r as isize + dr;
                if nc < 0 || nr < 0 || nc as usize >= cols || nr as usize >= rows {
                    continue;
                }
                let nidx = nr as usize * cols + nc as usize;
                if next_d < obs_dist[nidx] {
                    obs_dist[nidx] = next_d;
                    q.push_back((nc as usize, nr as usize));
                }
            }
        }

        // Precompute cells within 4 Free-space hops of a real frontier (never jumping through walls).
        let near_frontier = build_near_frontier_mask(grid);

        let min_clear_cells = (SAFE_CELL_CLEARANCE_M / cell_m).ceil() as u16;
        let is_safe = |c: usize, r: usize| -> bool {
            grid.state(c, r) == CellState::Free && obs_dist[r * cols + c] >= min_clear_cells
        };

        // If Mouse starts slightly tighter than `min_clear_cells`, allow stepping out of its local cell.
        let mut dist = vec![u32::MAX; n];
        let mut parent = vec![usize::MAX; n];
        let start_idx = sr * cols + sc;
        dist[start_idx] = 0;
        q.clear();
        q.push_back((sc, sr));

        let mut best_idx: Option<usize> = None;
        let mut best_score = f64::NEG_INFINITY;

        while let Some((c, r)) = q.pop_front() {
            let idx = r * cols + c;
            let d_steps = dist[idx];
            let path_m = f64::from(d_steps) * cell_m;

            if path_m >= 0.35 && is_safe(c, r) {
                let (wx, wy) = grid.cell_center(c, r);
                let in_geofence = self
                    .config
                    .home_radius_m
                    .is_none_or(|rad| (wx - start_pose.x_m).hypot(wy - start_pose.y_m) <= rad);
                if in_geofence {
                    let near_unknown = near_frontier[idx];
                    let include = match self.config.mode {
                        RoamMode::Cruise => true,
                        RoamMode::Explore => near_unknown,
                    };
                    if include {
                        let nov = self.novelty(wx, wy, time_s);
                        let wall_m = (f64::from(obs_dist[idx]) * cell_m).min(0.60);
                        let clr_bonus = (wall_m / 0.38).clamp(0.45, 1.25);
                        let world_deg = (wx - pose.x_m).atan2(wy - pose.y_m).to_degrees();
                        let rel_rad = bearing_deg(world_deg, pose.heading_deg).to_radians();
                        let momentum = 0.78 + 0.22 * rel_rad.cos();
                        let frontier_mult = match self.config.mode {
                            RoamMode::Cruise => {
                                if near_unknown {
                                    1.45
                                } else {
                                    1.0
                                }
                            }
                            RoamMode::Explore => 1.0,
                        };
                        let score = (0.08 + nov) * frontier_mult * clr_bonus * momentum
                            / (0.60 + 0.42 * path_m);
                        if score > best_score {
                            best_score = score;
                            best_idx = Some(idx);
                        }
                    }
                }
            }

            for (dc, dr) in dirs4 {
                let nc = c as isize + dc;
                let nr = r as isize + dr;
                if nc < 0 || nr < 0 || nc as usize >= cols || nr as usize >= rows {
                    continue;
                }
                let (uc, ur) = (nc as usize, nr as usize);
                let nidx = ur * cols + uc;
                if dist[nidx] != u32::MAX {
                    continue;
                }
                // Allow stepping from tight starting cells as long as clearance is non-decreasing.
                let traversable = is_safe(uc, ur)
                    || (d_steps < 4
                        && grid.state(uc, ur) == CellState::Free
                        && obs_dist[nidx] >= obs_dist[idx]);
                if traversable {
                    dist[nidx] = d_steps + 1;
                    parent[nidx] = idx;
                    q.push_back((uc, ur));
                }
            }
        }

        let Some(mut cur) = best_idx else {
            return Vec::new();
        };
        let mut rev = Vec::new();
        while cur != usize::MAX && cur != start_idx {
            let c = cur % cols;
            let r = cur / cols;
            rev.push(grid.cell_center(c, r));
            cur = parent[cur];
        }
        rev.reverse();
        rev
    }
}

/// Mark `Free` cells within 4 Free-space hops of any genuine clustered frontier
/// (`>= 3` connected frontier cells, never bleeding through `Occupied` walls).
fn build_near_frontier_mask(grid: &OccupancyGrid) -> Vec<bool> {
    let cols = grid.cols();
    let rows = grid.rows();
    let mut dist = vec![u8::MAX; cols * rows];
    let mut q = VecDeque::new();
    for cluster in crate::frontier::cluster_frontiers(grid) {
        for (c, r) in cluster.cells {
            let idx = r * cols + c;
            if dist[idx] == u8::MAX {
                dist[idx] = 0;
                q.push_back((c, r));
            }
        }
    }
    let dirs4: [(isize, isize); 4] = [(1, 0), (-1, 0), (0, 1), (0, -1)];
    while let Some((c, r)) = q.pop_front() {
        let next_d = dist[r * cols + c] + 1;
        if next_d > 4 {
            continue;
        }
        for (dc, dr) in dirs4 {
            let nc = c as isize + dc;
            let nr = r as isize + dr;
            if nc < 0 || nr < 0 || nc as usize >= cols || nr as usize >= rows {
                continue;
            }
            let (uc, ur) = (nc as usize, nr as usize);
            let nidx = ur * cols + uc;
            if dist[nidx] == u8::MAX && grid.state(uc, ur) == CellState::Free {
                dist[nidx] = next_d;
                q.push_back((uc, ur));
            }
        }
    }
    dist.into_iter().map(|d| d <= 4).collect()
}

/// Integrate constant `(v_mps, omega_rps)` for `t` seconds in body frame (`+x` right, `+y` forward).
fn integrate_body_arc(v_mps: f64, omega_rps: f64, t: f64) -> (f64, f64) {
    if omega_rps.abs() < 1e-4 {
        (0.0, v_mps * t)
    } else {
        let r = v_mps / omega_rps;
        let th = omega_rps * t;
        (r * (1.0 - th.cos()), r * th.sin())
    }
}

/// Compute setback-adjusted forward, left, and right polar clearances + forward blind check.
fn sector_clearances(polar: &PolarObservation) -> (f64, f64, f64, bool) {
    let setback = (SCANNER_FORWARD_OFFSET_M - f64::from(polar.scanner_forward_m)).max(0.0);
    let mut front = f64::INFINITY;
    let mut left = f64::INFINITY;
    let mut right = f64::INFINITY;
    let mut forward_blind = false;

    for bin in &polar.bins {
        if (-25.0..=25.0).contains(&bin.bearing_deg)
            && (bin.masked || bin.missing || bin.range_m.is_none())
        {
            forward_blind = true;
        }
        let Some(r) = bin.range_m else {
            continue;
        };
        let r = f64::from(r);
        if (-35.0..=35.0).contains(&bin.bearing_deg) {
            front = front.min((r - setback).max(0.0));
        } else if (35.0..=115.0).contains(&bin.bearing_deg) {
            right = right.min(r);
        } else if (-115.0..=-35.0).contains(&bin.bearing_deg) {
            left = left.min(r);
        }
    }
    (front, left, right, forward_blind)
}

/// True only when every rear polar sector (`|bearing_deg| >= 145°`) is unmasked, non-missing,
/// and has at least `min_clr_m` measured clearance (prevents blind backing on masked-rear rigs).
fn rear_clear_for_backoff(polar: &PolarObservation, min_clr_m: f64) -> bool {
    let mut saw_rear = false;
    for bin in &polar.bins {
        if bin.bearing_deg.abs() >= 145.0 {
            saw_rear = true;
            if bin.masked || bin.missing {
                return false;
            }
            if !bin.range_m.is_some_and(|r| f64::from(r) >= min_clr_m) {
                return false;
            }
        }
    }
    saw_rear
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::occupancy::Mount;
    use crate::patrol::{DynamicRoom, RoomLayout};
    use crate::reflex::supervise_with_motion;

    /// Drive `RoamController` closed-loop inside a `DynamicRoom` through the real Reflex gate
    /// and verify zero wall contacts, broad spatial coverage, and smooth continuous roaming.
    fn simulate_roam(
        layout: RoomLayout,
        mode: RoamMode,
        duration_s: f64,
    ) -> (u64, f64, usize, usize) {
        let room = DynamicRoom::from_layout(layout);
        let mount = Mount::mouse();
        let mut pose = layout.default_start_pose();
        let mut grid = OccupancyGrid::centered(2.0, 0.05);
        let mut roam = RoamController::new(RoamConfig {
            mode,
            ..RoamConfig::default()
        });

        let dt = 0.02;
        let ticks = (duration_s / dt).round() as usize;
        let mut contacts = 0u64;
        let mut samples = room.simulate_scan(pose, &mount);
        grid.integrate_scan(pose, &mount, &samples);
        let mut last_scan_t = 0.0_f64;
        let mut travel_since_scan = 0.0_f64;

        for tick in 0..ticks {
            let t = tick as f64 * dt;
            if tick > 0 && tick.is_multiple_of(5) {
                samples = room.simulate_scan(pose, &mount);
                grid.integrate_scan(pose, &mount, &samples);
                last_scan_t = t;
                travel_since_scan = 0.0;
            }
            let polar = PolarObservation::from_scan(pose, &mount, &samples, None);
            let out = roam.step(pose, &polar, &grid, t, dt);
            if out.done {
                break;
            }
            let sup = supervise_with_motion(
                out.left_mps,
                out.right_mps,
                Some(&polar),
                (t - last_scan_t).max(0.0),
                travel_since_scan,
            );
            let prev = pose;
            let (next, hit) = room.step_drive_checked(pose, sup.left_mps, sup.right_mps, dt);
            if hit {
                contacts += 1;
            }
            travel_since_scan += (next.x_m - prev.x_m).hypot(next.y_m - prev.y_m);
            pose = next;
        }
        (
            contacts,
            roam.distance_m(),
            roam.visited_cells_count(),
            grid.counts().free,
        )
    }

    #[test]
    fn cruise_roams_all_five_layouts_with_zero_wall_contacts_and_multi_room_coverage() {
        for layout in RoomLayout::ALL {
            let (contacts, dist_m, visited_bins, free_cells) =
                simulate_roam(layout, RoamMode::Cruise, 40.0);
            assert_eq!(
                contacts, 0,
                "layout {layout:?} must cruise with zero wall contacts"
            );
            assert!(
                dist_m >= 5.0,
                "layout {layout:?} should cruise smoothly over >= 5 m in 40 s, got {dist_m:.2} m"
            );
            assert!(
                visited_bins >= 18,
                "layout {layout:?} should visit broad open space (>= 18 bins), got {visited_bins}"
            );
            assert!(
                free_cells >= 2200,
                "layout {layout:?} should reveal substantial room area, got {free_cells} free cells"
            );
        }
    }

    #[test]
    fn cruise_continues_roaming_in_already_mapped_room_while_explore_finishes() {
        let mut room = DynamicRoom::from_layout(RoomLayout::TwoBoxes);
        room.outer_min = [-1.025, -1.025];
        room.outer_max = [1.025, 1.025];
        room.movable_box_present = false;
        room.fixed_box_center = [5.0, 5.0];
        room.extra_boxes.clear();

        let centered = crate::rig::SensorRig::Centered.lidar();
        let mut grid = OccupancyGrid::centered(1.6, 0.05);
        for &(x, y) in &[(0.0, 0.0), (0.35, 0.35), (-0.35, -0.35)] {
            let p = Pose {
                x_m: x,
                y_m: y,
                heading_deg: 0.0,
            };
            let s = room.simulate_scan(p, &centered);
            grid.integrate_scan(p, &centered, &s);
        }
        let pose = Pose::default();
        let scan = room.simulate_scan(pose, &centered);
        assert!(
            crate::frontier::cluster_frontiers(&grid).is_empty(),
            "test fixture should have zero remaining frontier clusters"
        );
        let polar = PolarObservation::from_scan(pose, &centered, &scan, None);

        let mut explore = RoamController::new(RoamConfig {
            mode: RoamMode::Explore,
            ..RoamConfig::default()
        });
        let exp_out = explore.step(pose, &polar, &grid, 0.0, 0.02);
        assert!(
            exp_out.done,
            "Explore mode should finish cleanly when room is already mapped"
        );

        let mut cruise = RoamController::new(RoamConfig {
            mode: RoamMode::Cruise,
            ..RoamConfig::default()
        });
        let cr_out = cruise.step(pose, &polar, &grid, 0.0, 0.02);
        assert!(
            !cr_out.done && cr_out.target_xy.is_some(),
            "Cruise mode should keep driving smoothly even in an already-mapped room"
        );
    }

    #[test]
    fn roam_respects_duration_and_distance_budgets() {
        let room = DynamicRoom::from_layout(RoomLayout::TwoBoxes);
        let mount = Mount::mouse();
        let mut pose = RoomLayout::TwoBoxes.default_start_pose();
        let mut grid = OccupancyGrid::centered(2.0, 0.05);
        let scan = room.simulate_scan(pose, &mount);
        grid.integrate_scan(pose, &mount, &scan);

        let mut roam = RoamController::new(RoamConfig {
            mode: RoamMode::Cruise,
            max_duration_s: Some(3.0),
            ..RoamConfig::default()
        });
        let mut finished_at = None;
        for tick in 0..300 {
            let t = tick as f64 * 0.02;
            let s = room.simulate_scan(pose, &mount);
            let polar = PolarObservation::from_scan(pose, &mount, &s, None);
            let out = roam.step(pose, &polar, &grid, t, 0.02);
            if out.done {
                finished_at = Some(t);
                break;
            }
            let (next, _) = room.step_drive_checked(pose, out.left_mps, out.right_mps, 0.02);
            pose = next;
        }
        let ft = finished_at.expect("duration budget should terminate roaming");
        assert!((ft - 3.0).abs() <= 0.05, "finished_at={ft}");
    }

    #[test]
    fn stuck_escape_flips_direction_backs_off_only_when_rear_clear_and_aborts_when_pinned() {
        let room = DynamicRoom::from_layout(RoomLayout::TwoBoxes);
        let centered = crate::rig::SensorRig::Centered.lidar();
        let masked_mount = Mount::mouse();
        let pose = Pose {
            x_m: 0.0,
            y_m: 0.0,
            heading_deg: 0.0,
        };

        // 1. Centered rig (unmasked clear rear): pinned pose while blocked in front enters
        //    escape, attempts cautious straight back-off + flipped turn, and self-aborts
        //    `stuck=true` within ~6 s instead of spinning forever.
        let mut grid = OccupancyGrid::centered(2.0, 0.05);
        let scan = room.simulate_scan(pose, &centered);
        grid.integrate_scan(pose, &centered, &scan);
        let mut polar = PolarObservation::from_scan(pose, &centered, &scan, None);
        for bin in &mut polar.bins {
            if bin.bearing_deg.abs() <= 35.0 {
                bin.range_m = Some(0.18);
            }
        }

        let mut roam = RoamController::new(RoamConfig::default());
        let mut saw_backoff = false;
        let mut first_omega_sign = 0.0_f64;
        let mut saw_flipped_omega = false;
        let mut stuck_at = None;
        for tick in 0..400 {
            let t = tick as f64 * 0.05;
            let out = roam.step(pose, &polar, &grid, t, 0.05);
            if out.done {
                assert!(out.stuck, "pinned escape must report stuck=true");
                assert_eq!(out.left_mps, 0.0);
                assert_eq!(out.right_mps, 0.0);
                stuck_at = Some(t);
                break;
            }
            let v = 0.5 * (out.left_mps + out.right_mps);
            let w = out.left_mps - out.right_mps;
            if v < -0.02 {
                saw_backoff = true;
            } else if w.abs() > 0.05 {
                if first_omega_sign == 0.0 {
                    first_omega_sign = w.signum();
                } else if w.signum() != first_omega_sign {
                    saw_flipped_omega = true;
                }
            }
        }
        assert!(
            saw_backoff,
            "clear unmasked rear should attempt bounded back-off"
        );
        assert!(
            saw_flipped_omega,
            "pinned escape should flip turn direction"
        );
        let st = stuck_at.expect("pinned rover must self-abort instead of grinding indefinitely");
        assert!(st <= 6.0, "expected self-abort within 6 s, took {st:.2} s");

        // 2. Masked-rear rig: NEVER commands negative linear speed, still flips & self-aborts.
        let masked_scan = room.simulate_scan(pose, &masked_mount);
        let mut masked_polar = PolarObservation::from_scan(pose, &masked_mount, &masked_scan, None);
        for bin in &mut masked_polar.bins {
            if bin.bearing_deg.abs() <= 35.0 {
                bin.range_m = Some(0.18);
            }
        }
        let mut masked_roam = RoamController::new(RoamConfig::default());
        let mut masked_stuck = false;
        for tick in 0..400 {
            let t = tick as f64 * 0.05;
            let out = masked_roam.step(pose, &masked_polar, &grid, t, 0.05);
            let v = 0.5 * (out.left_mps + out.right_mps);
            assert!(
                v >= -1e-6,
                "masked rear rig must never reverse during escape recovery (v={v})"
            );
            if out.done {
                assert!(out.stuck);
                masked_stuck = true;
                break;
            }
        }
        assert!(
            masked_stuck,
            "masked-rear pinned rover must still self-abort"
        );

        // 3. External high-effort block while LiDAR ahead is clear (low chair-leg snag):
        //    first notify_blocked triggers recovery immediately (back-off + away pivot);
        //    second notify_blocked after grace self-aborts cleanly.
        let clear_polar = PolarObservation::from_scan(pose, &centered, &scan, None);
        let mut snag_roam = RoamController::new(RoamConfig::default());
        let out0 = snag_roam.step(pose, &clear_polar, &grid, 0.0, 0.05);
        assert!(!out0.escaping && !out0.done);
        snag_roam.notify_blocked();
        let out1 = snag_roam.step(pose, &clear_polar, &grid, 0.05, 0.05);
        assert!(
            out1.escaping && !out1.done,
            "first high-effort block should initiate escape recovery"
        );
        assert!(
            0.5 * (out1.left_mps + out1.right_mps) < -0.02,
            "clear unmasked rear should start cautious back-off on high-effort snag"
        );
        // Advance past grace window without freeing the rover, then notify_blocked again -> abort.
        let mut aborted = false;
        for tick in 2..80 {
            let t = tick as f64 * 0.05;
            if tick == 45 {
                snag_roam.notify_blocked();
            }
            let out = snag_roam.step(pose, &clear_polar, &grid, t, 0.05);
            if out.done {
                assert!(out.stuck);
                aborted = true;
                break;
            }
        }
        assert!(aborted, "repeated high-effort block must self-abort");
    }
}
