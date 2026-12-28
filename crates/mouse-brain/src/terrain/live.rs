//! Live rolling-window front ToF hazard observer for real-time sensor fusion.
//!
//! Unlike the parked 9-frame terrain estimator (`Terrain::inspect_parked`), this
//! module runs while Mouse is moving or cruising at up to 15 Hz using a short
//! 3-frame rolling median (~200 ms), wider floor/drop margins to absorb dynamic
//! chassis pitch and rug seams, and 8-neighbor spatial corroboration to reject
//! single-pixel multipath noise.
//!
//! Output coordinates are chassis body-frame metres (`+x_right`, `+y_forward`)
//! relative to the turning centre so `PolarObservation`, `MotionSupervisor`
//! Reflex, and `WorldState::planning_grid` can consume them uniformly alongside
//! LiDAR and persistent tracks.

use super::{Alignment, same_setup};
use crate::{
    Snapshot,
    sensors::{DepthFrame, FRONT_DEPTH, IMU, Imu, WHEELS, Wheels},
};
use mouse_sim::tracking::GYRO_Z_LSB_PER_CW_DPS;
use serde::Serialize;

/// Number of recent consecutive valid ToF frames used for live median filtering.
pub const LIVE_BURST: usize = 3;
/// Maximum wall-clock age of the newest ToF frame before live hazards expire.
pub const LIVE_MAX_AGE_MS: u64 = 350;
/// Maximum yaw rate (deg/s) during which raw IMU accelerometer counts may
/// update live tilt; above this, centrifugal acceleration rotates the apparent
/// gravity vector without changing `|accel|` noticeably.
const LIVE_MAX_GYRO_DPS: f64 = 10.0;
/// Maximum wheel-speed swing (m/s) across the rolling window during which raw
/// IMU accelerometer counts may update live tilt; rejects launch/braking pitch.
const LIVE_MAX_WHEEL_DELTA_MPS: f64 = 0.03;
/// Maximum span covered by the rolling 3-frame median window.
const LIVE_WINDOW_MS: u64 = 450;
/// Maximum allowed spread around the per-cell 3-frame median (mm), allowing
/// ~3-4 cm of chassis motion across 200 ms without discarding true obstacles.
const LIVE_DEPTH_SPREAD_MM: u16 = 45;
/// Lateral half-width of the forward ToF fusion corridor (mm).
const LIVE_HALF_WIDTH_MM: f64 = 350.0;
/// Forward reach from the ToF window for below-LiDAR obstacle hazards (mm).
const LIVE_LOW_MAX_Y_MM: f64 = 550.0;
/// Forward reach from the ToF window for floor-drop hazards (mm).
const LIVE_DROP_MAX_Y_MM: f64 = 500.0;
/// Minimum height above nominal floor (mm) classified as a live low obstacle.
/// Stays well above carpet/hardwood seams (~10-15 mm) and +-2 deg moving wobble.
const LIVE_LOW_MIN_Z_MM: f64 = 35.0;
/// Maximum height (mm) for live ToF obstacle fusion (just under the 150 mm
/// centered LiDAR plane so tall walls remain governed by 1-degree LiDAR).
const LIVE_LOW_MAX_Z_MM: f64 = 145.0;
/// Maximum height (mm, negative = below floor) classified as a live drop hazard.
/// Set below thick-rug + glossy-hardwood grazing multipath (~50-65 mm) while
/// still catching real steps, stairs, and table edges (>= 85 mm).
const LIVE_DROP_MAX_Z_MM: f64 = -85.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum HazardKind {
    Low,
    Drop,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct HazardPoint {
    /// Body-frame `[right_m, forward_m]` relative to the chassis turning centre.
    pub body_xy_m: [f32; 2],
    /// Projected height above nominal floor (mm): positive = obstacle, negative = drop.
    pub z_mm: f64,
    pub row: usize,
    pub col: usize,
    pub kind: HazardKind,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize)]
pub struct LiveFrontHazard {
    pub available: bool,
    pub age_ms: Option<u64>,
    pub tilt_applied: bool,
    #[serde(skip)]
    pub up_body: [f64; 3],
    pub low_points: Vec<HazardPoint>,
    pub drop_points: Vec<HazardPoint>,
    pub nearest_low_m: Option<f32>,
    pub nearest_drop_m: Option<f32>,
}

impl LiveFrontHazard {
    /// Evaluate the latest 3-frame ToF window in `point` at `now_ms`.
    pub fn observe(
        point: &Snapshot,
        alignment: Option<Alignment>,
        scanner_forward_m: f64,
        now_ms: u64,
    ) -> Self {
        Self::observe_with_fallback(point, alignment, scanner_forward_m, now_ms, None)
    }

    /// Evaluate the latest 3-frame ToF window, falling back to `fallback_up_body`
    /// (typically the last steady/parked tilt) whenever rapid yaw or linear
    /// acceleration pollutes the live accelerometer vector.
    pub fn observe_with_fallback(
        point: &Snapshot,
        alignment: Option<Alignment>,
        scanner_forward_m: f64,
        now_ms: u64,
        fallback_up_body: Option<[f64; 3]>,
    ) -> Self {
        let Ok(latest) = point.latest::<DepthFrame>(FRONT_DEPTH) else {
            return Self::default();
        };
        if !latest.stamp.valid || !latest.value.mount.is_valid() {
            return Self::default();
        }
        let end = latest.stamp.captured_ms;
        let age_ms = now_ms.saturating_sub(end);
        if age_ms > LIVE_MAX_AGE_MS {
            return Self {
                available: false,
                age_ms: Some(age_ms),
                ..Self::default()
            };
        }

        let Ok(all_rows) =
            point.between::<DepthFrame>(FRONT_DEPTH, end.saturating_sub(LIVE_WINDOW_MS), end)
        else {
            return Self {
                available: false,
                age_ms: Some(age_ms),
                ..Self::default()
            };
        };

        let mount = latest.value.mount;
        let mut rows: Vec<_> = all_rows
            .into_iter()
            .filter(|r| {
                r.stamp.valid && r.value.mount == mount && same_setup(latest.stamp, r.stamp)
            })
            .collect();
        if rows.len() < LIVE_BURST {
            return Self {
                available: false,
                age_ms: Some(age_ms),
                ..Self::default()
            };
        }
        rows.drain(..rows.len() - LIVE_BURST);
        let start = rows[0].stamp.captured_ms;

        let (up_body, tilt_applied) = alignment
            .and_then(|align| {
                let win_start = start.saturating_sub(100);
                let imu_rows = point.between::<Imu>(IMU, win_start, end).ok()?;
                let mut accels: Vec<[f64; 3]> = Vec::new();
                for r in imu_rows {
                    if !r.stamp.valid {
                        continue;
                    }
                    let yaw_dps = (r.value.gyro_z_raw as f64 / GYRO_Z_LSB_PER_CW_DPS).abs();
                    if yaw_dps > LIVE_MAX_GYRO_DPS {
                        return None;
                    }
                    if let Some(a) = r.value.accel_raw {
                        accels.push(a);
                    }
                }
                if accels.len() < 3 {
                    return None;
                }
                if let Ok(wheel_rows) = point.between::<Wheels>(WHEELS, win_start, end) {
                    let mut min_l = f64::INFINITY;
                    let mut max_l = f64::NEG_INFINITY;
                    let mut min_r = f64::INFINITY;
                    let mut max_r = f64::NEG_INFINITY;
                    for r in wheel_rows {
                        if !r.stamp.valid {
                            continue;
                        }
                        min_l = min_l.min(r.value.l_mps);
                        max_l = max_l.max(r.value.l_mps);
                        min_r = min_r.min(r.value.r_mps);
                        max_r = max_r.max(r.value.r_mps);
                    }
                    if min_l.is_finite()
                        && ((max_l - min_l) > LIVE_MAX_WHEEL_DELTA_MPS
                            || (max_r - min_r) > LIVE_MAX_WHEEL_DELTA_MPS)
                    {
                        return None;
                    }
                }
                align.project_steady_samples(&accels)
            })
            .map_or_else(
                || (fallback_up_body.unwrap_or([0.0, 0.0, 1.0]), false),
                |t| (t.up_body, true),
            );

        let origin = [
            0.0,
            scanner_forward_m * 1000.0 + mount.forward_mm,
            mount.height_mm,
        ];

        let mut candidates: [[Option<HazardPoint>; 8]; 8] = [[None; 8]; 8];
        for (row, cand_row) in candidates.iter_mut().enumerate() {
            for (col, slot) in cand_row.iter_mut().enumerate() {
                let Some(depth_mm) = median_depth(&rows, row, col) else {
                    continue;
                };
                let d = f64::from(depth_mm);
                let ray = mount.ray(col, row);
                let p = [
                    origin[0] + ray[0] * d,
                    origin[1] + ray[1] * d,
                    origin[2] + ray[2] * d,
                ];
                let [bx_mm, by_mm, bz_mm] = project_body_level(p, up_body);
                let y_from_window = by_mm - origin[1];
                if !bx_mm.is_finite()
                    || !by_mm.is_finite()
                    || !bz_mm.is_finite()
                    || y_from_window <= 0.0
                    || bx_mm.abs() > LIVE_HALF_WIDTH_MM
                {
                    continue;
                }

                if y_from_window <= LIVE_LOW_MAX_Y_MM
                    && (LIVE_LOW_MIN_Z_MM..=LIVE_LOW_MAX_Z_MM).contains(&bz_mm)
                {
                    *slot = Some(HazardPoint {
                        body_xy_m: [(bx_mm / 1000.0) as f32, (by_mm / 1000.0) as f32],
                        z_mm: bz_mm,
                        row,
                        col,
                        kind: HazardKind::Low,
                    });
                } else if row >= 6
                    && y_from_window <= LIVE_DROP_MAX_Y_MM
                    && bz_mm <= LIVE_DROP_MAX_Z_MM
                {
                    // Place the drop hazard at the floor-plane brink (`z = 0`)
                    // along the ray so Reflex halts before the front wheels
                    // reach the drop edge rather than at the recessed tread.
                    let ray_z = dot(ray, up_body);
                    let origin_z = dot(origin, up_body);
                    let brink = if ray_z < -0.05 && origin_z > 10.0 {
                        let t_floor = (origin_z / -ray_z).min(d);
                        let p_edge = [
                            origin[0] + ray[0] * t_floor,
                            origin[1] + ray[1] * t_floor,
                            origin[2] + ray[2] * t_floor,
                        ];
                        let [ex_mm, ey_mm, _] = project_body_level(p_edge, up_body);
                        [(ex_mm / 1000.0) as f32, (ey_mm / 1000.0) as f32]
                    } else {
                        [(bx_mm / 1000.0) as f32, (by_mm / 1000.0) as f32]
                    };
                    *slot = Some(HazardPoint {
                        body_xy_m: brink,
                        z_mm: bz_mm,
                        row,
                        col,
                        kind: HazardKind::Drop,
                    });
                }
            }
        }

        // Spatial corroboration: require at least one 8-adjacent cell of the
        // same hazard kind to reject isolated single-pixel multipath noise.
        let mut low_points = Vec::new();
        let mut drop_points = Vec::new();
        for row in 0..8 {
            for col in 0..8 {
                let Some(pt) = candidates[row][col] else {
                    continue;
                };
                if !has_adjacent_match(&candidates, row, col, pt.kind) {
                    continue;
                }
                match pt.kind {
                    HazardKind::Low => low_points.push(pt),
                    HazardKind::Drop => drop_points.push(pt),
                }
            }
        }

        let nearest_low_m = low_points
            .iter()
            .map(|p| p.body_xy_m[0].hypot(p.body_xy_m[1]))
            .reduce(f32::min);
        let nearest_drop_m = drop_points
            .iter()
            .map(|p| p.body_xy_m[0].hypot(p.body_xy_m[1]))
            .reduce(f32::min);

        Self {
            available: true,
            age_ms: Some(age_ms),
            tilt_applied,
            up_body,
            low_points,
            drop_points,
            nearest_low_m,
            nearest_drop_m,
        }
    }

    /// Body-frame `(right_m, forward_m)` points for all confirmed live hazards
    /// (`Low` and `Drop`), ready to feed into Reflex and `PolarObservation`.
    pub fn body_points(&self) -> Vec<(f32, f32)> {
        self.low_points
            .iter()
            .chain(&self.drop_points)
            .map(|p| (p.body_xy_m[0], p.body_xy_m[1]))
            .collect()
    }
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn project_body_level(p: [f64; 3], up: [f64; 3]) -> [f64; 3] {
    let [ux, uy, uz] = up;
    let h = uy.hypot(uz);
    if h < 1e-6 {
        return p;
    }
    [
        dot(p, [h, -ux * uy / h, -ux * uz / h]),
        dot(p, [0.0, uz / h, -uy / h]),
        dot(p, up),
    ]
}

fn median_depth(rows: &[crate::Reading<'_, DepthFrame>], row: usize, col: usize) -> Option<u16> {
    let mut vals = [0u16; LIVE_BURST];
    let mut n = 0usize;
    for r in rows {
        let d = r.value.raw_mm[row][col];
        if (1..4000).contains(&d) {
            vals[n] = d;
            n += 1;
        }
    }
    if n < 2 {
        return None;
    }
    vals[..n].sort_unstable();
    let mid = vals[n / 2];
    let consistent = vals[..n]
        .iter()
        .filter(|&&v| v.abs_diff(mid) <= LIVE_DEPTH_SPREAD_MM)
        .count();
    (consistent >= 2).then_some(mid)
}

fn has_adjacent_match(
    grid: &[[Option<HazardPoint>; 8]; 8],
    row: usize,
    col: usize,
    kind: HazardKind,
) -> bool {
    let r0 = row.saturating_sub(1);
    let r1 = (row + 1).min(7);
    let c0 = col.saturating_sub(1);
    let c1 = (col + 1).min(7);
    for (r, cand_row) in grid.iter().enumerate().take(r1 + 1).skip(r0) {
        for (c, cell) in cand_row.iter().enumerate().take(c1 + 1).skip(c0) {
            if (r, c) == (row, col) {
                continue;
            }
            if cell.is_some_and(|p| p.kind == kind) {
                return true;
            }
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Config, Run, Source, sensors::Wheels};
    use mouse_sim::{rig::SensorRig, tof::Mount};

    fn r06_mount() -> Mount {
        Mount {
            forward_mm: 101.5,
            height_mm: 107.0,
            yaw_right_deg: 5.8,
            pitch_down_deg: 8.5,
            roll_right_down_deg: 0.0,
        }
    }

    fn flat_floor_frame(mount: Mount, z_offset_mm: f64) -> mouse_sim::tof::Grid {
        let mut grid = [[4000u16; 8]; 8];
        for (row, row_cells) in grid.iter_mut().enumerate() {
            for (col, cell) in row_cells.iter_mut().enumerate() {
                let ray = mount.ray(col, row);
                if ray[2] < -0.05 {
                    let d = (mount.height_mm - z_offset_mm) / -ray[2];
                    if (50.0..3800.0).contains(&d) {
                        *cell = d.round() as u16;
                    }
                }
            }
        }
        grid
    }

    fn push_three(run: &mut Run, mount: Mount, frame: mouse_sim::tof::Grid, t0: u64) {
        for i in 0..3u64 {
            run.receive_depth_with_mount(t0 + i * 67, Some(frame), mount, "mouse_r06_3p5_v1")
                .unwrap();
        }
    }

    #[test]
    fn real_r06_flat_floor_with_left_box_has_zero_floor_false_positives() {
        let mount = r06_mount();
        // Captured r06 3.5 deg ToF frame parked on rug facing open center + left box.
        let real_frame: mouse_sim::tof::Grid = [
            [4000, 4000, 4000, 896, 4000, 4000, 4000, 4000],
            [388, 4000, 1179, 1140, 1117, 860, 4000, 4000],
            [411, 1097, 940, 928, 947, 900, 4000, 903],
            [409, 1132, 926, 933, 944, 893, 4000, 924],
            [412, 432, 961, 924, 973, 935, 4000, 908],
            [344, 342, 329, 326, 329, 329, 309, 305],
            [236, 246, 247, 251, 244, 230, 228, 231],
            [172, 176, 183, 180, 180, 175, 175, 201],
        ];
        let mut run = Run::open(Source::Live, Config::default()).unwrap();
        push_three(&mut run, mount, real_frame, 1_000);
        let haz = LiveFrontHazard::observe(
            run.point(),
            None,
            SensorRig::Centered.lidar().forward_offset_m,
            1_200,
        );
        assert!(haz.available);
        assert!(
            haz.drop_points.is_empty(),
            "unexpected drops: {:?}",
            haz.drop_points
        );
        // Only the two adjacent cells on the left box (r2,c0 and r3,c0) should fire.
        assert_eq!(haz.low_points.len(), 2, "got: {:?}", haz.low_points);
        assert!(haz.low_points.iter().all(|p| p.col == 0));
    }

    #[test]
    fn rug_seam_and_isolated_pixel_do_not_trigger_false_hazards() {
        let mount = r06_mount();
        // 12 mm rug lip across the whole floor + 1 isolated noisy obstacle pixel.
        let mut frame = flat_floor_frame(mount, 12.0);
        frame[5][3] = 200; // isolated single-cell spike
        let mut run = Run::open(Source::Live, Config::default()).unwrap();
        push_three(&mut run, mount, frame, 1_000);
        let haz = LiveFrontHazard::observe(
            run.point(),
            None,
            SensorRig::Centered.lidar().forward_offset_m,
            1_200,
        );
        assert!(haz.available);
        assert!(haz.low_points.is_empty());
        assert!(haz.drop_points.is_empty());
    }

    #[test]
    fn two_adjacent_low_obstacle_cells_fire_and_stale_frames_expire() {
        let mount = r06_mount();
        let mut frame = flat_floor_frame(mount, 0.0);
        // Place a 70 mm tall object ~260 mm ahead of ToF in center columns (r4,c3..4).
        frame[4][3] = 240;
        frame[4][4] = 240;
        let mut run = Run::open(Source::Live, Config::default()).unwrap();
        push_three(&mut run, mount, frame, 1_000);

        let fresh = LiveFrontHazard::observe(
            run.point(),
            None,
            SensorRig::Centered.lidar().forward_offset_m,
            1_200,
        );
        assert!(fresh.available);
        assert_eq!(fresh.low_points.len(), 2);
        let dist = fresh.nearest_low_m.expect("expected nearest low");
        assert!(
            (0.30..=0.40).contains(&dist),
            "expected ~0.34 m from pivot, got {dist}"
        );

        // Once older than LIVE_MAX_AGE_MS, live hazards must expire cleanly.
        let stale = LiveFrontHazard::observe(
            run.point(),
            None,
            SensorRig::Centered.lidar().forward_offset_m,
            1_000 + 2 * 67 + LIVE_MAX_AGE_MS + 10,
        );
        assert!(!stale.available);
        assert!(stale.body_points().is_empty());
    }

    #[test]
    fn drop_hazard_places_brink_closer_than_recessed_tread() {
        let mount = r06_mount();
        let mut frame = flat_floor_frame(mount, 0.0);
        // Simulate a 140 mm drop across row 7 center columns (c3, c4), plus a
        // grazing -60 mm specular hardwood dip on row 5 (c1, c2) which must NOT trigger a drop.
        let ray5 = mount.ray(1, 5);
        let d_spec = ((mount.height_mm + 60.0) / -ray5[2]).round() as u16;
        frame[5][1] = d_spec;
        frame[5][2] = d_spec;
        let ray = mount.ray(3, 7);
        let d_drop = ((mount.height_mm + 140.0) / -ray[2]).round() as u16;
        frame[7][3] = d_drop;
        frame[7][4] = d_drop;
        let mut run = Run::open(Source::Live, Config::default()).unwrap();
        push_three(&mut run, mount, frame, 1_000);

        let haz = LiveFrontHazard::observe(
            run.point(),
            None,
            SensorRig::Centered.lidar().forward_offset_m,
            1_200,
        );
        assert!(haz.available);
        assert_eq!(haz.drop_points.len(), 2);
        assert!(haz.drop_points.iter().all(|p| p.row == 7));
        let brink_y = haz.drop_points[0].body_xy_m[1];
        let tread_y = ((SensorRig::Centered.lidar().forward_offset_m * 1000.0
            + mount.forward_mm
            + ray[1] * f64::from(d_drop))
            / 1000.0) as f32;
        assert!(
            brink_y < tread_y - 0.10,
            "drop brink ({brink_y:.3} m) should sit well ahead of recessed tread ({tread_y:.3} m)"
        );
    }

    #[test]
    fn imu_bump_spike_is_rejected_without_corrupting_floor_projection() {
        use crate::terrain::{Alignment, Gravity};
        let g = |v: [f64; 3]| Gravity {
            mean_counts: v,
            samples: 30,
            rms_fraction: 0.002,
        };
        // Synthetic orthogonal gravity calibration (1g = 1000 counts on +Z).
        let a = 10_f64.to_radians();
        let alignment = Alignment::fit([
            g([0.0, 0.0, 1000.0]),
            g([0.0, -1000.0 * a.sin(), 1000.0 * a.cos()]),
            g([1000.0 * a.sin(), 0.0, 1000.0 * a.cos()]),
        ])
        .unwrap();
        // A 1.35g acceleration spike must be rejected by project_steady_samples.
        assert!(
            alignment
                .project_steady_samples(&[[0.0, 0.0, 1350.0]])
                .is_none()
        );
        // Steady flat floor reading is accepted.
        let tilt = alignment
            .project_steady_samples(&[[0.0, 0.0, 1005.0]])
            .expect("steady sample should project");
        assert!(tilt.pitch_deg.abs() < 0.2);

        // Full snapshot check with a bump spike on IMU -> falls back cleanly to level.
        let mount = r06_mount();
        let frame = flat_floor_frame(mount, 0.0);
        let mut run = Run::open(Source::Live, Config::default()).unwrap();
        for i in 0..3u64 {
            let t = 1_000 + i * 67;
            run.receive_telemetry(
                t,
                Imu {
                    device_ms: Some(t as u32),
                    gyro_z_raw: 0,
                    gyro_xy_raw: None,
                    accel_raw: Some([0.0, 900.0, 1000.0]), // ~1.35g brake spike
                },
                Wheels::default(),
            )
            .unwrap();
            run.receive_depth_with_mount(t, Some(frame), mount, "mouse_r06_3p5_v1")
                .unwrap();
        }
        let haz = LiveFrontHazard::observe(
            run.point(),
            Some(alignment),
            SensorRig::Centered.lidar().forward_offset_m,
            1_200,
        );
        assert!(haz.available);
        assert!(!haz.tilt_applied);
        assert!(haz.low_points.is_empty());
        assert!(haz.drop_points.is_empty());
    }

    #[test]
    fn fast_pivot_centrifugal_and_braking_accel_are_rejected_despite_near_1g_norm() {
        use crate::terrain::{Alignment, Gravity};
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
        let mount = r06_mount();
        let frame = flat_floor_frame(mount, 0.0);

        // Case 1: Fast in-place pivot (~65 dps) with 0.15g horizontal centrifugal accel:
        // |accel| = 1.011g (within 3%!), which would tilt up_body by 8.5 deg if not gated on gyro.
        let mut pivot_run = Run::open(Source::Live, Config::default()).unwrap();
        for i in 0..3u64 {
            let t = 1_000 + i * 67;
            pivot_run
                .receive_telemetry(
                    t,
                    Imu {
                        device_ms: Some(t as u32),
                        gyro_z_raw: (65.0 * GYRO_Z_LSB_PER_CW_DPS).round() as i64,
                        gyro_xy_raw: None,
                        accel_raw: Some([0.0, 150.0, 1000.0]),
                    },
                    Wheels::default(),
                )
                .unwrap();
            pivot_run
                .receive_depth_with_mount(t, Some(frame), mount, "mouse_r06_3p5_v1")
                .unwrap();
        }
        let haz = LiveFrontHazard::observe(
            pivot_run.point(),
            Some(alignment),
            SensorRig::Centered.lidar().forward_offset_m,
            1_200,
        );
        assert!(haz.available);
        assert!(
            !haz.tilt_applied,
            "pivot yaw should suppress live accel tilt"
        );
        assert!(
            haz.low_points.is_empty(),
            "flat floor must not produce phantom low points during fast pivot: {:?}",
            haz.low_points
        );

        // Case 2: Straight-line hard braking (0.14 -> 0.0 m/s) with 0.15g horizontal accel:
        // wheel speed swing exceeds LIVE_MAX_WHEEL_DELTA_MPS, suppressing transient pitch.
        let mut brake_run = Run::open(Source::Live, Config::default()).unwrap();
        for (i, v) in [0.14, 0.06, 0.0].into_iter().enumerate() {
            let t = 1_000 + i as u64 * 67;
            brake_run
                .receive_telemetry(
                    t,
                    Imu {
                        device_ms: Some(t as u32),
                        gyro_z_raw: 0,
                        gyro_xy_raw: None,
                        accel_raw: Some([0.0, 150.0, 1000.0]),
                    },
                    Wheels {
                        l_mps: v,
                        r_mps: v,
                        ..Wheels::default()
                    },
                )
                .unwrap();
            brake_run
                .receive_depth_with_mount(t, Some(frame), mount, "mouse_r06_3p5_v1")
                .unwrap();
        }
        let haz_brake = LiveFrontHazard::observe(
            brake_run.point(),
            Some(alignment),
            SensorRig::Centered.lidar().forward_offset_m,
            1_200,
        );
        assert!(haz_brake.available);
        assert!(
            !haz_brake.tilt_applied,
            "braking delta-v should suppress live accel tilt"
        );
        assert!(haz_brake.low_points.is_empty());
    }
}
