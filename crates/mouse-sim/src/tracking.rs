//! Continuous dead-reckoning odometry, 10 Hz rolling-shutter-safe scan-to-map
//! localization, and smooth pure-pursuit waypoint arc following for Mouse.

use crate::comparison::bearing_deg;
use crate::ld19::Sample;
use crate::occupancy::{IntegrateStats, Mount, OccupancyGrid, Pose};
use crate::scan_match::{ScanMatchResult, SearchWindow, match_scan_to_grid};

/// `pi * 0.08 m / 2100 ticks` = `0.00011968 m/tick` (`0.12 mm/tick` on Mouse v2/v3 firmware).
pub const METERS_PER_TICK: f64 = std::f64::consts::PI * 0.08 / 2100.0;
/// ICM-20948 `±2000 °/s` full scale (`-16.384 LSB` per clockwise `°/s`).
pub const GYRO_Z_LSB_PER_CW_DPS: f64 = -16.384;

/// Maximum yaw rate (`°/s`) during which a 10 Hz LD19 sweep may be fused into the map
/// without introducing noticeable rolling-shutter wall smear (`30 °/s * 0.1 s = 3°`).
pub const MAX_FUSE_YAW_RATE_DPS: f64 = 30.0;

/// Smooth pure-pursuit arc controller bounds (aligned with `moused` Stage 2 `POST /drive`).
const ARC_LOOKAHEAD_M: f64 = 0.28;
const ARC_MAX_LINEAR_MPS: f64 = 0.15;
const ARC_MIN_LINEAR_MPS: f64 = 0.075;
const ARC_MAX_OMEGA_RPS: f64 = 0.95;
const ARC_PIVOT_MIN_OMEGA_RPS: f64 = 0.55;
const ARC_PIVOT_ENTER_DEG: f64 = 52.0;
const ARC_PIVOT_EXIT_DEG: f64 = 32.0;
const ARC_GOAL_TOLERANCE_M: f64 = 0.085;
const ARC_HEADING_TOLERANCE_DEG: f64 = 7.0;
const ARC_MIN_CLEARANCE_M: f64 = 0.25;
const ARC_SLOWDOWN_CLEARANCE_M: f64 = 0.45;
const ARC_STALL_TIMEOUT_MS: u64 = 3_500;
const ARC_STALL_MIN_DIST_M: f64 = 0.025;
const ARC_STALL_MIN_YAW_DEG: f64 = 3.0;

/// 20 Hz wheel-encoder + calibrated gyro-Z dead-reckoning predictor.
///
/// Prefers `0.12 mm` cumulative encoder ticks (`el`/`er`) when present and falls back
/// to centimetre odometers (`odl`/`odr`). Heading change comes from the calibrated
/// ICM-20948 Z gyro because 4WD skid-steer wheels scrub during turns.
#[derive(Clone, Debug)]
pub struct OdometryTracker {
    pose: Pose,
    prev_mono_ms: Option<u64>,
    prev_wheel_m: Option<(f64, f64)>,
    prev_gz_raw: Option<i64>,
    gz_bias_lsb: f64,
    gz_bias_ready: bool,
    yaw_rate_dps: f64,
    linear_speed_mps: f64,
    stationary: bool,
    last_fused_pose: Option<Pose>,
}

impl Default for OdometryTracker {
    fn default() -> Self {
        Self::new(Pose::default())
    }
}

impl OdometryTracker {
    pub fn new(initial_pose: Pose) -> Self {
        Self {
            pose: initial_pose,
            prev_mono_ms: None,
            prev_wheel_m: None,
            prev_gz_raw: None,
            gz_bias_lsb: 0.0,
            gz_bias_ready: false,
            yaw_rate_dps: 0.0,
            linear_speed_mps: 0.0,
            stationary: true,
            last_fused_pose: None,
        }
    }

    pub fn pose(&self) -> Pose {
        self.pose
    }

    pub fn yaw_rate_dps(&self) -> f64 {
        self.yaw_rate_dps
    }

    pub fn linear_speed_mps(&self) -> f64 {
        self.linear_speed_mps
    }

    pub fn is_stationary(&self) -> bool {
        self.stationary
    }

    /// Snap the tracked pose (e.g. after scan-to-map localization or manual pose reset)
    /// without disturbing encoder/gyro baselines.
    pub fn set_pose(&mut self, pose: Pose) {
        self.pose = Pose {
            x_m: pose.x_m,
            y_m: pose.y_m,
            heading_deg: pose.heading_deg.rem_euclid(360.0),
        };
    }

    /// Rebase the coordinate origin (e.g. on `POST /map/reset`) without discarding live
    /// gyro calibration or encoder baselines, while clearing map-specific localization history.
    pub fn rebase_pose(&mut self, pose: Pose) {
        self.set_pose(pose);
        self.last_fused_pose = None;
    }

    pub fn reset(&mut self, pose: Pose) {
        *self = Self::new(pose);
    }

    /// Advance the pose estimate from one arriving ESP32 `T=1001` telemetry sample.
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
    ) -> Pose {
        let wheel_m = match (el_ticks, er_ticks) {
            (Some(el), Some(er)) => (el as f64 * METERS_PER_TICK, er as f64 * METERS_PER_TICK),
            _ => (odl_cm * 0.01, odr_cm * 0.01),
        };
        let wheels_quiet = l_mps.abs() <= 1e-4 && r_mps.abs() <= 1e-4;

        // Continuously adapt stationary gyro bias while wheels are stopped.
        if wheels_quiet {
            let gz = gz_raw as f64;
            if !self.gz_bias_ready {
                self.gz_bias_lsb = gz;
                self.gz_bias_ready = true;
            } else {
                self.gz_bias_lsb = 0.92 * self.gz_bias_lsb + 0.08 * gz;
            }
        }

        let cur_yaw_rate = if self.gz_bias_ready {
            (gz_raw as f64 - self.gz_bias_lsb) / GYRO_Z_LSB_PER_CW_DPS
        } else {
            0.0
        };
        self.yaw_rate_dps = cur_yaw_rate;
        self.linear_speed_mps = 0.5 * (l_mps + r_mps);
        self.stationary = wheels_quiet && cur_yaw_rate.abs() < 2.5;

        if let (Some(prev_ms), Some(prev_w), Some(prev_gz)) =
            (self.prev_mono_ms, self.prev_wheel_m, self.prev_gz_raw)
        {
            let dt_s = mono_ms.saturating_sub(prev_ms) as f64 / 1000.0;
            if dt_s > 0.0 && dt_s < 0.35 {
                let dl = wheel_m.0 - prev_w.0;
                let dr = wheel_m.1 - prev_w.1;
                // Ignore implausible counter jumps (> 0.25 m in a single tick).
                let ds_m = if dl.abs() < 0.25 && dr.abs() < 0.25 {
                    0.5 * (dl + dr)
                } else {
                    0.0
                };
                let d_yaw_deg = if self.gz_bias_ready {
                    let r0 = (prev_gz as f64 - self.gz_bias_lsb) / GYRO_Z_LSB_PER_CW_DPS;
                    let r1 = cur_yaw_rate;
                    let step = 0.5 * (r0 + r1) * dt_s;
                    // Suppress tiny gyro noise integration when wheels are stationary.
                    if wheels_quiet && r0.abs() < 1.8 && r1.abs() < 1.8 {
                        0.0
                    } else {
                        step
                    }
                } else {
                    0.0
                };

                let mid_rad = (self.pose.heading_deg + 0.5 * d_yaw_deg).to_radians();
                self.pose.x_m += ds_m * mid_rad.sin();
                self.pose.y_m += ds_m * mid_rad.cos();
                self.pose.heading_deg = (self.pose.heading_deg + d_yaw_deg).rem_euclid(360.0);
            }
        }

        self.prev_mono_ms = Some(mono_ms);
        self.prev_wheel_m = Some(wheel_m);
        self.prev_gz_raw = Some(gz_raw);
        self.pose
    }

    /// Correct pose with 10 Hz scan-to-map localization and fuse the scan into `grid`
    /// only when rolling-shutter distortion is low and alignment is trusted.
    pub fn localize_and_fuse_scan(
        &mut self,
        grid: &mut OccupancyGrid,
        mount: &Mount,
        samples: &[Sample],
        allow_map_update: bool,
    ) -> ContinuousScanResult {
        if samples.is_empty() {
            return ContinuousScanResult {
                pose: self.pose,
                scan_match: None,
                fused: None,
                skipped_high_spin: false,
            };
        }

        // Seed the initial map directly until enough occupied walls exist to match against.
        if grid.counts().occupied < 8 {
            let fused = allow_map_update.then(|| {
                self.last_fused_pose = Some(self.pose);
                grid.integrate_scan(self.pose, mount, samples)
            });
            return ContinuousScanResult {
                pose: self.pose,
                scan_match: None,
                fused,
                skipped_high_spin: false,
            };
        }

        // Fast pivots skew a 100 ms rolling-shutter LD19 sweep; rely on gyro until spin slows.
        if self.yaw_rate_dps.abs() > MAX_FUSE_YAW_RATE_DPS {
            return ContinuousScanResult {
                pose: self.pose,
                scan_match: None,
                fused: None,
                skipped_high_spin: true,
            };
        }

        let match_res = match_scan_to_grid(
            grid,
            mount,
            samples,
            self.pose,
            SearchWindow::continuous_track(),
        );
        if match_res.accepted {
            self.set_pose(match_res.pose);
        }

        let moved_enough = self.last_fused_pose.is_none_or(|prev| {
            (self.pose.x_m - prev.x_m).hypot(self.pose.y_m - prev.y_m) >= 0.02
                || bearing_deg(self.pose.heading_deg, prev.heading_deg).abs() >= 2.0
        });
        let should_fuse =
            allow_map_update && match_res.accepted && (self.stationary || moved_enough);
        let fused = should_fuse.then(|| {
            self.last_fused_pose = Some(self.pose);
            grid.integrate_scan(self.pose, mount, samples)
        });

        ContinuousScanResult {
            pose: self.pose,
            scan_match: Some(match_res),
            fused,
            skipped_high_spin: false,
        }
    }
}

#[derive(Clone, Debug)]
pub struct ContinuousScanResult {
    pub pose: Pose,
    pub scan_match: Option<ScanMatchResult>,
    pub fused: Option<IntegrateStats>,
    pub skipped_high_spin: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub enum ArcCommand {
    /// Smooth continuous velocity command (`v_mps` forward, `omega_rps` CW right).
    Drive { v_mps: f64, omega_rps: f64 },
    /// Reached target position (and target heading if requested).
    Arrived,
    /// Cannot continue safely; caller must halt immediately.
    Blocked(String),
}

/// Smooth pure-pursuit waypoint arc controller for gliding along planned paths.
#[derive(Clone, Debug)]
pub struct ArcFollower {
    path: Vec<(f64, f64)>,
    goal_heading_deg: Option<f64>,
    pivoting: bool,
    aligning_goal_heading: bool,
    progress_ref_pose: Option<Pose>,
    progress_ref_ms: Option<u64>,
}

impl ArcFollower {
    pub fn new(path: Vec<(f64, f64)>, goal_heading_deg: Option<f64>) -> Self {
        Self {
            path,
            goal_heading_deg,
            pivoting: false,
            aligning_goal_heading: false,
            progress_ref_pose: None,
            progress_ref_ms: None,
        }
    }

    pub fn path(&self) -> &[(f64, f64)] {
        &self.path
    }

    pub fn goal_xy(&self) -> Option<(f64, f64)> {
        self.path.last().copied()
    }

    /// Compute the next smooth `(v_mps, omega_rps)` arc command at `now_ms`.
    pub fn step(
        &mut self,
        now_ms: u64,
        pose: Pose,
        forward_clearance_m: Option<f64>,
        reflex_veto: bool,
    ) -> ArcCommand {
        let Some(&(gx, gy)) = self.path.last() else {
            return ArcCommand::Arrived;
        };

        // Stall monitor: require >= 2.5 cm translation OR >= 3° yaw progress every 3.5 s.
        match (self.progress_ref_pose, self.progress_ref_ms) {
            (Some(ref_p), Some(ref_ms)) => {
                let moved = (pose.x_m - ref_p.x_m).hypot(pose.y_m - ref_p.y_m);
                let turned = bearing_deg(pose.heading_deg, ref_p.heading_deg).abs();
                if moved >= ARC_STALL_MIN_DIST_M || turned >= ARC_STALL_MIN_YAW_DEG {
                    self.progress_ref_pose = Some(pose);
                    self.progress_ref_ms = Some(now_ms);
                } else if now_ms.saturating_sub(ref_ms) >= ARC_STALL_TIMEOUT_MS {
                    return ArcCommand::Blocked("stalled without progress".to_owned());
                }
            }
            _ => {
                self.progress_ref_pose = Some(pose);
                self.progress_ref_ms = Some(now_ms);
            }
        }

        let dist_to_goal = (gx - pose.x_m).hypot(gy - pose.y_m);
        if dist_to_goal <= ARC_GOAL_TOLERANCE_M {
            self.aligning_goal_heading = true;
        }

        // Final heading alignment in place once inside goal radius.
        if self.aligning_goal_heading {
            if let Some(target_hdg) = self.goal_heading_deg {
                let err_deg = bearing_deg(target_hdg, pose.heading_deg);
                if err_deg.abs() <= ARC_HEADING_TOLERANCE_DEG {
                    return ArcCommand::Arrived;
                }
                let omega = (err_deg.to_radians() * 1.45)
                    .abs()
                    .clamp(ARC_PIVOT_MIN_OMEGA_RPS, ARC_MAX_OMEGA_RPS)
                    * err_deg.signum();
                return ArcCommand::Drive {
                    v_mps: 0.0,
                    omega_rps: omega,
                };
            }
            return ArcCommand::Arrived;
        }

        // Select lookahead target along the planned polyline.
        let lookahead = self.lookahead_point(pose);
        let dx = lookahead.0 - pose.x_m;
        let dy = lookahead.1 - pose.y_m;
        let look_dist = dx.hypot(dy).max(1e-4);

        // Transform lookahead into Mouse's body frame (+y forward, +x right).
        let hdg = pose.heading_deg.to_radians();
        let bx_right = dx * hdg.cos() - dy * hdg.sin();
        let by_fwd = dx * hdg.sin() + dy * hdg.cos();
        let alpha_rad = bx_right.atan2(by_fwd);
        let alpha_deg = alpha_rad.to_degrees();

        // Hysteresis between in-place pivot (tight turn) and smooth forward arc glide.
        if self.pivoting {
            if alpha_deg.abs() <= ARC_PIVOT_EXIT_DEG {
                self.pivoting = false;
            }
        } else if alpha_deg.abs() >= ARC_PIVOT_ENTER_DEG {
            self.pivoting = true;
        }

        if self.pivoting {
            let omega = (alpha_rad.abs() * 1.4).clamp(ARC_PIVOT_MIN_OMEGA_RPS, ARC_MAX_OMEGA_RPS)
                * alpha_rad.signum();
            return ArcCommand::Drive {
                v_mps: 0.0,
                omega_rps: omega,
            };
        }

        // Forward arc requires clear forward corridor.
        if reflex_veto || forward_clearance_m.is_some_and(|c| c < ARC_MIN_CLEARANCE_M) {
            return ArcCommand::Blocked("forward obstacle veto".to_owned());
        }

        // Pure-pursuit curvature kappa = 2 * bx / L^2.
        let kappa = (2.0 * bx_right) / (look_dist * look_dist).max(0.04);
        let curve_scale = 1.0 / (1.0 + 0.85 * kappa.abs());
        let goal_scale = (dist_to_goal / 0.25).clamp(0.45, 1.0);
        let clear_scale = forward_clearance_m.map_or(1.0, |c| {
            ((c - ARC_MIN_CLEARANCE_M) / (ARC_SLOWDOWN_CLEARANCE_M - ARC_MIN_CLEARANCE_M))
                .clamp(0.45, 1.0)
        });
        let v_mps = (ARC_MAX_LINEAR_MPS * curve_scale * goal_scale * clear_scale)
            .clamp(ARC_MIN_LINEAR_MPS, ARC_MAX_LINEAR_MPS);
        let omega_rps = (v_mps * kappa).clamp(-ARC_MAX_OMEGA_RPS, ARC_MAX_OMEGA_RPS);

        ArcCommand::Drive { v_mps, omega_rps }
    }

    fn lookahead_point(&self, pose: Pose) -> (f64, f64) {
        // Find the nearest vertex on the path, then advance forward until >= ARC_LOOKAHEAD_M away.
        let nearest_idx = self
            .path
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| {
                let da = (a.0 - pose.x_m).hypot(a.1 - pose.y_m);
                let db = (b.0 - pose.x_m).hypot(b.1 - pose.y_m);
                da.total_cmp(&db)
            })
            .map_or(0, |(idx, _)| idx);

        for &(wx, wy) in &self.path[nearest_idx..] {
            if (wx - pose.x_m).hypot(wy - pose.y_m) >= ARC_LOOKAHEAD_M {
                return (wx, wy);
            }
        }
        *self.path.last().unwrap()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::occupancy::DEFAULT_CELL_M;
    use crate::patrol::{DynamicRoom, RoomLayout};

    #[test]
    fn odometry_integrates_sub_mm_ticks_and_biased_gyro_accurately() {
        let mut odo = OdometryTracker::new(Pose::default());
        // Establish stationary gyro bias of -160 LSB.
        for i in 0..10 {
            odo.observe_telemetry(i * 50, 0.0, 0.0, 0.0, 0.0, Some(0), Some(0), -160);
        }
        assert!(odo.is_stationary());

        // Drive forward 0.25 m (2089 ticks) at zero real yaw rate (gz stays at bias -160).
        let mut ms = 500;
        for step in 1..=20 {
            ms += 50;
            let ticks = (step * 2089) / 20;
            odo.observe_telemetry(ms, 0.15, 0.15, 0.0, 0.0, Some(ticks), Some(ticks), -160);
        }
        assert!((odo.pose().y_m - 0.25).abs() < 0.003, "{:?}", odo.pose());
        assert!(odo.pose().x_m.abs() < 0.002);
        assert!(odo.pose().heading_deg.abs() < 0.5);

        // Pivot clockwise +90° over 2.0 s (45 °/s -> gz = bias - 45 * 16.384 = -897).
        let gz_45cw = (-160.0 + 45.0 * GYRO_Z_LSB_PER_CW_DPS).round() as i64;
        for _ in 0..40 {
            ms += 50;
            odo.observe_telemetry(ms, 0.15, -0.15, 0.0, 0.0, Some(2089), Some(2089), gz_45cw);
        }
        assert!(
            bearing_deg(odo.pose().heading_deg, 90.0).abs() < 2.0,
            "expected ~90°, got {:.1}°",
            odo.pose().heading_deg
        );
    }

    #[test]
    fn continuous_slam_tracks_curved_arc_without_drift_or_smear() {
        let room = DynamicRoom::from_layout(RoomLayout::TwoBoxes);
        let mount = Mount::mouse();
        let mut grid = OccupancyGrid::centered(3.5, DEFAULT_CELL_M);
        let start = Pose {
            x_m: 0.0,
            y_m: -0.60,
            heading_deg: 0.0,
        };
        let mut odo = OdometryTracker::new(start);

        // Seed initial map from stationary scan.
        let init_scan = room.simulate_scan(start, &mount);
        let r0 = odo.localize_and_fuse_scan(&mut grid, &mount, &init_scan, true);
        assert!(r0.fused.is_some());

        // Glide along a gentle 10-step curved arc while injecting mild odometry drift.
        let mut truth = start;
        for step in 1..=10 {
            let d_s = 0.04;
            let d_yaw = 2.0; // 20 °/s (< 30 °/s fuse limit)
            let mid = (truth.heading_deg + 0.5 * d_yaw).to_radians();
            truth.x_m += d_s * mid.sin();
            truth.y_m += d_s * mid.cos();
            truth.heading_deg = (truth.heading_deg + d_yaw).rem_euclid(360.0);

            // Inject +15% linear bias into odometry prior; scan matching should keep it locked!
            let drifted = Pose {
                x_m: odo.pose().x_m + d_s * 1.15 * mid.sin(),
                y_m: odo.pose().y_m + d_s * 1.15 * mid.cos(),
                heading_deg: (odo.pose().heading_deg + d_yaw * 1.15).rem_euclid(360.0),
            };
            odo.set_pose(drifted);
            odo.yaw_rate_dps = 20.0;
            odo.stationary = false;

            let scan = room.simulate_scan(truth, &mount);
            let res = odo.localize_and_fuse_scan(&mut grid, &mount, &scan, true);
            assert!(
                res.scan_match.is_some_and(|m| m.accepted),
                "step {step} scan match should succeed"
            );
            assert!(res.fused.is_some());
        }

        let pos_err = (odo.pose().x_m - truth.x_m).hypot(odo.pose().y_m - truth.y_m);
        let yaw_err = bearing_deg(odo.pose().heading_deg, truth.heading_deg).abs();
        assert!(
            pos_err < 0.05 && yaw_err < 3.0,
            "expected tight continuous lock, got err {pos_err:.3} m / {yaw_err:.2}°"
        );
    }

    #[test]
    fn arc_follower_glides_smoothly_along_curved_path_and_respects_veto_and_stall() {
        let path = vec![(0.0, 0.0), (0.0, 0.30), (0.15, 0.55), (0.40, 0.65)];
        let mut follower = ArcFollower::new(path, Some(90.0));
        let mut pose = Pose::default();
        let mut saw_curved_arc = false;
        let mut arrived = false;

        for tick in 0..250 {
            let now_ms = tick * 50;
            match follower.step(now_ms, pose, Some(1.2), false) {
                ArcCommand::Drive { v_mps, omega_rps } => {
                    if v_mps > 0.05 && omega_rps.abs() > 0.10 {
                        saw_curved_arc = true;
                    }
                    let dt = 0.05;
                    let d_yaw = omega_rps.to_degrees() * dt;
                    let mid = (pose.heading_deg + 0.5 * d_yaw).to_radians();
                    pose.x_m += v_mps * dt * mid.sin();
                    pose.y_m += v_mps * dt * mid.cos();
                    pose.heading_deg = (pose.heading_deg + d_yaw).rem_euclid(360.0);
                }
                ArcCommand::Arrived => {
                    arrived = true;
                    break;
                }
                ArcCommand::Blocked(reason) => panic!("unexpected block: {reason}"),
            }
        }
        assert!(saw_curved_arc, "expected simultaneous forward + turn glide");
        assert!(arrived, "follower should arrive smoothly at final pose");
        assert!((pose.x_m - 0.40).hypot(pose.y_m - 0.65) <= 0.09);
        assert!(bearing_deg(pose.heading_deg, 90.0).abs() <= 8.0);

        // Verify obstacle veto and stall detection.
        let mut veto_test = ArcFollower::new(vec![(0.0, 0.0), (0.0, 0.50)], None);
        assert!(matches!(
            veto_test.step(0, Pose::default(), Some(0.20), false),
            ArcCommand::Blocked(_)
        ));
        let mut stall_test = ArcFollower::new(vec![(0.0, 0.0), (0.0, 0.50)], None);
        assert!(matches!(
            stall_test.step(0, Pose::default(), Some(1.0), false),
            ArcCommand::Drive { .. }
        ));
        assert!(matches!(
            stall_test.step(4000, Pose::default(), Some(1.0), false),
            ArcCommand::Blocked(_)
        ));
    }
}
