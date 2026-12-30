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
    sensors::{DepthFrame, FRONT_DEPTH, IMU, Imu, REAR_DEPTH, WHEELS, Wheels},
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
/// Maximum allowed inter-frame gap inside a consecutive 3-frame live ToF burst
/// (15 Hz nominal = 66.7 ms; rejects dropped frames and acquisition pauses).
const LIVE_MAX_FRAME_GAP_MS: u64 = 120;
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
/// Maximum height (mm, negative = below floor) classified as a live drop hazard
/// when steady live IMU tilt is available.
/// Set below thick-rug + glossy-hardwood grazing multipath (~50-65 mm) while
/// catching in-range recessed floor returns (>= 85 mm below nominal floor within
/// `LIVE_DROP_MAX_Y_MM` on the steepest downward rows). Deep/out-of-range cliffs
/// and missing returns (`4000 mm`) are not classified by this height gate.
const LIVE_DROP_MAX_Z_MM: f64 = -85.0;
/// Conservative drop threshold (mm) used when live IMU tilt is suppressed
/// (e.g., braking/acceleration or uncalibrated tilt) so a 2-3 deg unmeasured
/// nose-down pitch does not hide a 95-100 mm recessed floor drop while still
/// rejecting carpet-edge seam tilt on rows 6-7.
const LIVE_DROP_FALLBACK_MAX_Z_MM: f64 = -70.0;

/// Tight calibrated nominal-floor band (`|z| <= 25 mm`) for positive ground-support confirmation
/// when clearing a lift interlock (preserves an unknown band between 25 mm and the 70-85 mm drop
/// threshold so hovering 60 mm above the floor cannot confirm ground contact).
const LIVE_FLOOR_MAX_ABS_Z_MM: f64 = 25.0;
/// Minimum horizontal reach decrease per downward ToF row step (`mm/row`) required to confirm a
/// horizontal supporting floor rather than a vertical wall cutting through `|z| <= 25 mm`.
const LIVE_FLOOR_MIN_ROW_REACH_STEP_MM: f64 = 28.0;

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
    #[serde(skip)]
    pub burst_start_ms: Option<u64>,
    #[serde(skip)]
    pub latest_ms: Option<u64>,
    #[serde(skip)]
    pub floor_points: usize,
    #[serde(skip)]
    pub floor_cell_body_xy_m: Vec<[f32; 2]>,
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

    /// Evaluate the latest 3-frame front ToF window, falling back to `fallback_up_body`
    /// (typically the last steady/parked tilt) whenever rapid yaw or linear
    /// acceleration pollutes the live accelerometer vector.
    pub fn observe_with_fallback(
        point: &Snapshot,
        alignment: Option<Alignment>,
        scanner_forward_m: f64,
        now_ms: u64,
        fallback_up_body: Option<[f64; 3]>,
    ) -> Self {
        Self::observe_channel_with_fallback(
            point,
            FRONT_DEPTH,
            alignment,
            scanner_forward_m,
            now_ms,
            fallback_up_body,
        )
    }

    /// Evaluate the latest 3-frame rear ToF window with the same rolling median,
    /// IMU tilt gating, spatial corroboration, and floor-brink projection.
    pub fn observe_rear_with_fallback(
        point: &Snapshot,
        alignment: Option<Alignment>,
        scanner_forward_m: f64,
        now_ms: u64,
        fallback_up_body: Option<[f64; 3]>,
    ) -> Self {
        Self::observe_channel_with_fallback(
            point,
            REAR_DEPTH,
            alignment,
            scanner_forward_m,
            now_ms,
            fallback_up_body,
        )
    }

    /// Evaluate the latest 3-frame ToF window on `channel` (`FRONT_DEPTH` or `REAR_DEPTH`).
    pub fn observe_channel_with_fallback(
        point: &Snapshot,
        channel: &str,
        alignment: Option<Alignment>,
        scanner_forward_m: f64,
        now_ms: u64,
        fallback_up_body: Option<[f64; 3]>,
    ) -> Self {
        let Ok(latest) = point.latest::<DepthFrame>(channel) else {
            return Self::default();
        };
        if !latest.stamp.valid || !latest.value.mount.is_valid_any_direction() {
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
            point.between::<DepthFrame>(channel, end.saturating_sub(LIVE_WINDOW_MS), end)
        else {
            return Self {
                available: false,
                age_ms: Some(age_ms),
                ..Self::default()
            };
        };

        let mount = latest.value.mount;
        if all_rows.len() < LIVE_BURST {
            return Self {
                available: false,
                age_ms: Some(age_ms),
                ..Self::default()
            };
        }
        // Require LIVE_BURST strictly consecutive, valid, compatible frames so
        // damaged frames or acquisition gaps reset the rolling window instead of
        // bridging old hazards across discontinuities.
        let rows = &all_rows[all_rows.len() - LIVE_BURST..];
        let valid_burst = rows
            .iter()
            .all(|r| r.stamp.valid && r.value.mount == mount && same_setup(latest.stamp, r.stamp))
            && rows.windows(2).all(|w| {
                w[1].missing_before == 0
                    && w[1].stamp.captured_ms > w[0].stamp.captured_ms
                    && (w[1].stamp.captured_ms - w[0].stamp.captured_ms) <= LIVE_MAX_FRAME_GAP_MS
            });
        if !valid_burst {
            return Self {
                available: false,
                age_ms: Some(age_ms),
                ..Self::default()
            };
        }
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
        // Project the sensor origin into the same level frame as hit points so
        // outward reach along the facing axis is unaffected by chassis pitch.
        let level_origin = project_body_level(origin, up_body);
        // Measure outward reach along the sensor's facing axis (+Y for front, -Y for rear).
        let facing_sign = if mount.is_rear_facing() { -1.0 } else { 1.0 };

        type FloorCandidate = (f64, [f32; 2]);
        let mut candidates: [[Option<HazardPoint>; 8]; 8] = [[None; 8]; 8];
        let mut floor_candidates: [[Option<FloorCandidate>; 8]; 8] = [[None; 8]; 8];
        for (row, cand_row) in candidates.iter_mut().enumerate() {
            for (col, slot) in cand_row.iter_mut().enumerate() {
                let Some(depth_mm) = median_depth(rows, row, col) else {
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
                let reach_from_window = (by_mm - level_origin[1]) * facing_sign;
                if !bx_mm.is_finite()
                    || !by_mm.is_finite()
                    || !bz_mm.is_finite()
                    || reach_from_window <= 0.0
                    || bx_mm.abs() > LIVE_HALF_WIDTH_MM
                {
                    continue;
                }

                let ray_z = dot(ray, up_body);
                let drop_max_z_mm = if tilt_applied {
                    LIVE_DROP_MAX_Z_MM
                } else {
                    LIVE_DROP_FALLBACK_MAX_Z_MM
                };
                // Account for +/-0.5 mm integer axial depth quantization along the ray.
                let drop_quant_mm = 0.5 * ray_z.abs();

                if reach_from_window <= LIVE_LOW_MAX_Y_MM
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
                    && reach_from_window <= LIVE_DROP_MAX_Y_MM
                    && bz_mm <= drop_max_z_mm + drop_quant_mm
                {
                    // Place the drop hazard at the floor-plane brink (`z = 0`)
                    // along the ray so Reflex halts before the front wheels
                    // reach the drop edge rather than at the recessed tread.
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
                } else if row >= 5
                    && reach_from_window <= LIVE_DROP_MAX_Y_MM
                    && bz_mm.abs() <= LIVE_FLOOR_MAX_ABS_Z_MM + drop_quant_mm
                {
                    floor_candidates[row][col] = Some((
                        reach_from_window,
                        [(bx_mm / 1000.0) as f32, (by_mm / 1000.0) as f32],
                    ));
                }
            }
        }

        // Spatial corroboration: require at least one 8-adjacent cell of the
        // same hazard kind to reject isolated single-pixel multipath noise.
        // For nominal floor support, additionally verify horizontal surface
        // geometry (reach strictly decreasing across downward rows) so vertical
        // walls crossing `|z| <= 25 mm` cannot masquerade as a supporting floor.
        let mut low_points = Vec::new();
        let mut drop_points = Vec::new();
        let mut row_reaches: [Vec<f64>; 3] = [Vec::new(), Vec::new(), Vec::new()];
        let mut floor_cells_xy: Vec<[f32; 2]> = Vec::new();
        for row in 0..8 {
            for col in 0..8 {
                if row >= 5
                    && let Some((reach, xy_m)) = floor_candidates[row][col]
                    && has_adjacent_some(&floor_candidates, row, col)
                {
                    row_reaches[row - 5].push(reach);
                    floor_cells_xy.push(xy_m);
                }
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
        let mut row_med = [None; 3];
        for (i, reaches) in row_reaches.iter_mut().enumerate() {
            if reaches.len() >= 2 {
                reaches.sort_unstable_by(f64::total_cmp);
                let n = reaches.len();
                row_med[i] = Some((reaches[n / 2] + reaches[(n - 1) / 2]) * 0.5);
            }
        }
        let horizontal_floor_confirmed =
            [(0usize, 1usize), (1, 2), (0, 2)]
                .into_iter()
                .any(|(hi, lo)| {
                    matches!((row_med[hi], row_med[lo]), (Some(r_hi), Some(r_lo))
                    if (r_hi - r_lo) >= LIVE_FLOOR_MIN_ROW_REACH_STEP_MM * (lo - hi) as f64)
                });
        let (floor_points, floor_cell_body_xy_m) = if horizontal_floor_confirmed {
            (row_reaches.iter().map(Vec::len).sum(), floor_cells_xy)
        } else {
            (0, Vec::new())
        };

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
            burst_start_ms: Some(start),
            latest_ms: Some(end),
            floor_points,
            floor_cell_body_xy_m,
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

fn has_adjacent_some<T>(grid: &[[Option<T>; 8]; 8], row: usize, col: usize) -> bool {
    let r0 = row.saturating_sub(1);
    let r1 = (row + 1).min(7);
    let c0 = col.saturating_sub(1);
    let c1 = (col + 1).min(7);
    for (r, cand_row) in grid.iter().enumerate().take(r1 + 1).skip(r0) {
        for (c, cell) in cand_row.iter().enumerate().take(c1 + 1).skip(c0) {
            if (r, c) != (row, col) && cell.is_some() {
                return true;
            }
        }
    }
    false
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

    fn unit_alignment() -> Alignment {
        use crate::terrain::{Alignment, Gravity};
        let g = |v: [f64; 3]| Gravity {
            mean_counts: v,
            samples: 30,
            rms_fraction: 0.002,
        };
        let a = 10_f64.to_radians();
        Alignment::fit([
            g([0.0, 0.0, 1000.0]),
            g([0.0, -1000.0 * a.sin(), 1000.0 * a.cos()]),
            g([1000.0 * a.sin(), 0.0, 1000.0 * a.cos()]),
        ])
        .unwrap()
    }

    /// Synthesize integer-mm ToF depths for a horizontal world plane at `z_offset_mm`
    /// (negative = below nominal floor) when the chassis is pitched by `pitch_up_deg`
    /// (positive = nose up, negative = nose down).
    fn tilted_floor_frame(
        mount: Mount,
        scanner_forward_m: f64,
        z_offset_mm: f64,
        pitch_up_deg: f64,
    ) -> mouse_sim::tof::Grid {
        let (s, c) = pitch_up_deg.to_radians().sin_cos();
        let up_true = [0.0, s, c];
        let origin = [
            0.0,
            scanner_forward_m * 1000.0 + mount.forward_mm,
            mount.height_mm,
        ];
        let origin_z = dot(origin, up_true);
        let mut grid = [[4000u16; 8]; 8];
        for (row, row_cells) in grid.iter_mut().enumerate() {
            for (col, cell) in row_cells.iter_mut().enumerate() {
                let ray = mount.ray(col, row);
                let rz = dot(ray, up_true);
                if rz < -0.05 {
                    let d = (z_offset_mm - origin_z) / rz;
                    if (50.0..3800.0).contains(&d) {
                        *cell = d.round() as u16;
                    }
                }
            }
        }
        grid
    }

    fn push_steady_level_and_depth(
        run: &mut Run,
        mount: Mount,
        frame: mouse_sim::tof::Grid,
        t0: u64,
    ) {
        for i in 0..3u64 {
            let t = t0 + i * 67;
            run.receive_telemetry(
                t,
                Imu {
                    device_ms: Some(t as u32),
                    gyro_z_raw: 0,
                    gyro_xy_raw: None,
                    accel_raw: Some([0.0, 0.0, 1000.0]),
                },
                Wheels::default(),
            )
            .unwrap();
            run.receive_depth_with_mount(t, Some(frame), mount, "test_mount")
                .unwrap();
        }
    }

    #[test]
    fn drop_threshold_and_row_guards_are_independently_enforced() {
        let alignment = unit_alignment();
        let mounts = [
            (
                "r06",
                r06_mount(),
                SensorRig::Centered.lidar().forward_offset_m,
            ),
            (
                "original",
                SensorRig::Original.depth(),
                SensorRig::Original.lidar().forward_offset_m,
            ),
            (
                "centered",
                SensorRig::Centered.depth(),
                SensorRig::Centered.lidar().forward_offset_m,
            ),
        ];

        // 1. Exact 85 mm vs 84 mm quantization boundary across all three mounts (row 6 + row 7).
        for (label, mount, fwd_m) in mounts {
            let mut run85 = Run::open(Source::Live, Config::default()).unwrap();
            let frame85 = tilted_floor_frame(mount, fwd_m, -85.0, 0.0);
            push_steady_level_and_depth(&mut run85, mount, frame85, 1_000);
            let haz85 = LiveFrontHazard::observe(run85.point(), Some(alignment), fwd_m, 1_200);
            assert!(haz85.tilt_applied, "{label}: expected live steady tilt");
            let r6 = haz85.drop_points.iter().filter(|p| p.row == 6).count();
            let r7 = haz85.drop_points.iter().filter(|p| p.row == 7).count();
            assert_eq!(
                (r6, r7),
                (8, 8),
                "{label}: exact 85 mm drop must fire across rows 6 and 7"
            );

            let mut run84 = Run::open(Source::Live, Config::default()).unwrap();
            let frame84 = tilted_floor_frame(mount, fwd_m, -84.0, 0.0);
            push_steady_level_and_depth(&mut run84, mount, frame84, 1_000);
            let haz84 = LiveFrontHazard::observe(run84.point(), Some(alignment), fwd_m, 1_200);
            assert!(
                haz84.drop_points.is_empty(),
                "{label}: 84 mm drop must remain below threshold, got {:?}",
                haz84.drop_points
            );
        }

        // 2. Independently guard the height cutoff: -60 mm on row 6 must NOT fire.
        let mount = r06_mount();
        let fwd_m = SensorRig::Centered.lidar().forward_offset_m;
        let mut frame_r6_60 = flat_floor_frame(mount, 0.0);
        for col in [3, 4] {
            let ray = mount.ray(col, 6);
            frame_r6_60[6][col] = ((mount.height_mm + 60.0) / -ray[2]).round() as u16;
        }
        let mut run_r6_60 = Run::open(Source::Live, Config::default()).unwrap();
        push_steady_level_and_depth(&mut run_r6_60, mount, frame_r6_60, 1_000);
        let haz_r6_60 = LiveFrontHazard::observe(run_r6_60.point(), Some(alignment), fwd_m, 1_200);
        assert!(
            haz_r6_60.drop_points.is_empty(),
            "-60 mm dip on row 6 must not fire: {:?}",
            haz_r6_60.drop_points
        );

        // 3. Independently guard the row >= 6 cutoff: even a -110 mm pair on row 5 must NOT fire.
        let mut frame_r5_110 = flat_floor_frame(mount, 0.0);
        for col in [3, 4] {
            let ray = mount.ray(col, 5);
            frame_r5_110[5][col] = ((mount.height_mm + 110.0) / -ray[2]).round() as u16;
        }
        let mut run_r5_110 = Run::open(Source::Live, Config::default()).unwrap();
        push_steady_level_and_depth(&mut run_r5_110, mount, frame_r5_110, 1_000);
        let haz_r5_110 =
            LiveFrontHazard::observe(run_r5_110.point(), Some(alignment), fwd_m, 1_200);
        assert!(
            haz_r5_110.drop_points.is_empty(),
            "row 5 must be excluded from live drops: {:?}",
            haz_r5_110.drop_points
        );
    }

    #[test]
    fn fallback_tilt_catches_recessed_drop_during_braking_without_rug_edge_false_positives() {
        let alignment = unit_alignment();
        let mounts = [
            (
                "r06",
                r06_mount(),
                SensorRig::Centered.lidar().forward_offset_m,
            ),
            (
                "original",
                SensorRig::Original.depth(),
                SensorRig::Original.lidar().forward_offset_m,
            ),
            (
                "centered",
                SensorRig::Centered.depth(),
                SensorRig::Centered.lidar().forward_offset_m,
            ),
        ];

        for (label, mount, fwd_m) in mounts {
            // Braking suppresses live IMU tilt (delta_v = 0.14 m/s), falling back to
            // a steady level reference while the chassis pitches 3 deg nose-down over
            // a 100 mm drop.
            let drop_frame = tilted_floor_frame(mount, fwd_m, -100.0, -3.0);
            let mut run = Run::open(Source::Live, Config::default()).unwrap();
            for (i, v) in [0.14, 0.06, 0.0].into_iter().enumerate() {
                let t = 1_000 + i as u64 * 67;
                run.receive_telemetry(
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
                run.receive_depth_with_mount(t, Some(drop_frame), mount, "test_mount")
                    .unwrap();
            }
            let haz = LiveFrontHazard::observe_with_fallback(
                run.point(),
                Some(alignment),
                fwd_m,
                1_200,
                Some([0.0, 0.0, 1.0]),
            );
            assert!(haz.available);
            assert!(
                !haz.tilt_applied,
                "{label}: braking should use fallback tilt"
            );
            assert!(
                haz.drop_points.len() >= 8,
                "{label}: 100 mm drop at -3 deg pitch under fallback tilt must fire, got {:?}",
                haz.drop_points
            );

            // Negative control: braking with +3 deg nose-up pitch over a -15 mm rug edge
            // must NOT trigger false drops under the fallback threshold.
            let rug_frame = tilted_floor_frame(mount, fwd_m, -15.0, 3.0);
            let mut rug_run = Run::open(Source::Live, Config::default()).unwrap();
            for (i, v) in [0.14, 0.06, 0.0].into_iter().enumerate() {
                let t = 1_000 + i as u64 * 67;
                rug_run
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
                rug_run
                    .receive_depth_with_mount(t, Some(rug_frame), mount, "test_mount")
                    .unwrap();
            }
            let haz_rug = LiveFrontHazard::observe_with_fallback(
                rug_run.point(),
                Some(alignment),
                fwd_m,
                1_200,
                Some([0.0, 0.0, 1.0]),
            );
            assert!(
                haz_rug.drop_points.is_empty(),
                "{label}: rug edge (+3 deg nose-up, -15 mm) under fallback must not fire: {:?}",
                haz_rug.drop_points
            );
        }
    }

    #[test]
    fn rear_r02_mount_detects_aft_low_obstacle_and_drop_brink_without_flat_floor_fp() {
        let rear = Mount {
            forward_mm: -104.2,
            height_mm: 109.0,
            yaw_right_deg: 180.0,
            pitch_down_deg: 15.0,
            roll_right_down_deg: 0.0,
        };
        let fwd_m = SensorRig::Centered.lidar().forward_offset_m;

        // 1. Flat open floor behind Mouse -> 0 false low, 0 false drop.
        let flat = flat_floor_frame(rear, 0.0);
        let mut run_flat = Run::open(Source::Live, Config::default()).unwrap();
        for i in 0..3u64 {
            run_flat
                .receive_rear_depth_with_mount(
                    1_000 + i * 67,
                    Some(flat),
                    rear,
                    "mouse_r02_rear_15_v1",
                )
                .unwrap();
        }
        let haz_flat =
            LiveFrontHazard::observe_rear_with_fallback(run_flat.point(), None, fwd_m, 1_200, None);
        assert!(haz_flat.available);
        assert!(haz_flat.low_points.is_empty(), "{:?}", haz_flat.low_points);
        assert!(
            haz_flat.drop_points.is_empty(),
            "{:?}",
            haz_flat.drop_points
        );

        // 2. Low box ~220 mm behind the rear ToF window on row 4 (c3, c4) -> fires at y < -0.28 m.
        let mut box_frame = flat;
        box_frame[4][3] = 220;
        box_frame[4][4] = 220;
        let mut run_box = Run::open(Source::Live, Config::default()).unwrap();
        for i in 0..3u64 {
            run_box
                .receive_rear_depth_with_mount(
                    1_000 + i * 67,
                    Some(box_frame),
                    rear,
                    "mouse_r02_rear_15_v1",
                )
                .unwrap();
        }
        let haz_box =
            LiveFrontHazard::observe_rear_with_fallback(run_box.point(), None, fwd_m, 1_200, None);
        assert_eq!(haz_box.low_points.len(), 2, "{:?}", haz_box.low_points);
        assert!(
            haz_box.low_points.iter().all(|p| p.body_xy_m[1] < -0.28),
            "rear low obstacle must project strictly aft (-Y): {:?}",
            haz_box.low_points
        );

        // 3. 140 mm drop on row 7 (c3, c4) -> brink sits closer to rear bumper than recessed tread.
        let mut drop_frame = flat;
        let ray = rear.ray(3, 7);
        let d_drop = ((rear.height_mm + 140.0) / -ray[2]).round() as u16;
        drop_frame[7][3] = d_drop;
        drop_frame[7][4] = d_drop;
        let mut run_drop = Run::open(Source::Live, Config::default()).unwrap();
        for i in 0..3u64 {
            run_drop
                .receive_rear_depth_with_mount(
                    1_000 + i * 67,
                    Some(drop_frame),
                    rear,
                    "mouse_r02_rear_15_v1",
                )
                .unwrap();
        }
        let haz_drop =
            LiveFrontHazard::observe_rear_with_fallback(run_drop.point(), None, fwd_m, 1_200, None);
        assert_eq!(haz_drop.drop_points.len(), 2, "{:?}", haz_drop.drop_points);
        let brink_y = haz_drop.drop_points[0].body_xy_m[1];
        let tread_y =
            ((fwd_m * 1000.0 + rear.forward_mm + ray[1] * f64::from(d_drop)) / 1000.0) as f32;
        assert!(
            brink_y < -0.15 && brink_y > tread_y + 0.08,
            "rear brink ({brink_y:.3} m) must sit closer to rear bumper than recessed tread ({tread_y:.3} m)"
        );
    }

    #[test]
    fn tilted_reach_gate_projects_origin_into_level_frame_for_front_and_rear() {
        let fwd_m = SensorRig::Centered.lidar().forward_offset_m;
        let front = Mount {
            forward_mm: 101.5,
            height_mm: 107.0,
            yaw_right_deg: 0.0,
            pitch_down_deg: 8.5,
            roll_right_down_deg: 0.0,
        };
        let rear = Mount {
            forward_mm: -104.2,
            height_mm: 109.0,
            yaw_right_deg: 180.0,
            pitch_down_deg: 15.0,
            roll_right_down_deg: 0.0,
        };
        for &(label, mount, is_rear, pitch_deg) in &[
            ("front +8deg", front, false, 8.0_f64),
            ("front -8deg", front, false, -8.0_f64),
            ("rear +8deg", rear, true, 8.0_f64),
            ("rear -8deg", rear, true, -8.0_f64),
        ] {
            let p_rad = pitch_deg.to_radians();
            // Positive pitch_deg = nose up => gravity in body has -Y component, up_body has -Y.
            let up = [0.0, -p_rad.sin(), p_rad.cos()];
            let facing = if is_rear { -1.0 } else { 1.0 };
            let origin = [0.0, fwd_m * 1000.0 + mount.forward_mm, mount.height_mm];
            let level_origin = project_body_level(origin, up);

            // Pick a ray whose level-frame outward reach at ~540 mm puts z inside [40, 120] mm.
            let mut frame = [[4000u16; 8]; 8];
            let mut placed = false;
            for (r, row) in frame.iter_mut().enumerate() {
                let ray = mount.ray(3, r);
                let lray = project_body_level(ray, up);
                let along = lray[1] * facing;
                if along > 0.2 {
                    let d = 540.0 / along;
                    let z = level_origin[2] + lray[2] * d;
                    if (40.0..=120.0).contains(&z) {
                        row[3] = d.round() as u16;
                        row[4] = d.round() as u16;
                        placed = true;
                        break;
                    }
                }
            }
            assert!(placed, "{label}: could not synthesize 540 mm obstacle");

            let mut run = Run::open(Source::Live, Config::default()).unwrap();
            for i in 0..3u64 {
                if is_rear {
                    run.receive_rear_depth_with_mount(1_000 + i * 67, Some(frame), mount, "test")
                        .unwrap();
                } else {
                    run.receive_depth_with_mount(1_000 + i * 67, Some(frame), mount, "test")
                        .unwrap();
                }
            }
            let haz = if is_rear {
                LiveFrontHazard::observe_rear_with_fallback(
                    run.point(),
                    None,
                    fwd_m,
                    1_200,
                    Some(up),
                )
            } else {
                LiveFrontHazard::observe_with_fallback(run.point(), None, fwd_m, 1_200, Some(up))
            };
            assert_eq!(
                haz.low_points.len(),
                2,
                "{label}: 540 mm level-frame low obstacle must not be discarded by chassis-origin mismatch: {haz:?}"
            );
        }
    }

    #[test]
    fn invalid_frame_or_acquisition_gap_resets_three_frame_window() {
        let fwd_m = SensorRig::Centered.lidar().forward_offset_m;
        let rear = Mount {
            forward_mm: -104.2,
            height_mm: 109.0,
            yaw_right_deg: 180.0,
            pitch_down_deg: 15.0,
            roll_right_down_deg: 0.0,
        };
        let mut flat = [[4000u16; 8]; 8];
        for (r, row) in flat.iter_mut().enumerate() {
            for (c, cell) in row.iter_mut().enumerate() {
                let ray = rear.ray(c, r);
                if ray[2] < -0.05 {
                    let d = rear.height_mm / -ray[2];
                    if (50.0..3800.0).contains(&d) {
                        *cell = d.round() as u16;
                    }
                }
            }
        }
        let mut drop_frame = flat;
        let ray = rear.ray(3, 7);
        let d_drop = ((rear.height_mm + 140.0) / -ray[2]).round() as u16;
        drop_frame[7][3] = d_drop;
        drop_frame[7][4] = d_drop;

        // 1. After 3 drop frames + 1 damaged invalid frame, the first clean flat frame must NOT
        // bridge the prior drops (availability must remain false until 3 consecutive valid frames).
        let mut run = Run::open(Source::Live, Config::default()).unwrap();
        for i in 0..3u64 {
            run.receive_rear_depth_with_mount(1_000 + i * 67, Some(drop_frame), rear, "test")
                .unwrap();
        }
        run.receive_rear_depth_with_mount(1_201, None, rear, "test")
            .unwrap();
        run.receive_rear_depth_with_mount(1_268, Some(flat), rear, "test")
            .unwrap();
        let after_bad =
            LiveFrontHazard::observe_rear_with_fallback(run.point(), None, fwd_m, 1_280, None);
        assert!(
            !after_bad.available && after_bad.drop_points.is_empty(),
            "damaged frame must reset rolling window instead of bridging prior drops: {after_bad:?}"
        );

        // 2. An acquisition gap (> LIVE_MAX_FRAME_GAP_MS) between flat frames and a new drop frame
        // must also keep availability false until 3 consecutive bounded-gap frames accumulate.
        let mut run_gap = Run::open(Source::Live, Config::default()).unwrap();
        run_gap
            .receive_rear_depth_with_mount(1_000, Some(flat), rear, "test")
            .unwrap();
        run_gap
            .receive_rear_depth_with_mount(1_067, Some(flat), rear, "test")
            .unwrap();
        run_gap
            .receive_rear_depth_with_mount(1_300, Some(drop_frame), rear, "test")
            .unwrap();
        let after_gap =
            LiveFrontHazard::observe_rear_with_fallback(run_gap.point(), None, fwd_m, 1_320, None);
        assert!(
            !after_gap.available,
            "acquisition gap must invalidate rolling window until 3 fresh consecutive frames arrive: {after_gap:?}"
        );
    }

    #[test]
    fn floor_points_confirm_ground_contact_and_drop_to_zero_when_elevated() {
        let mount = Mount {
            forward_mm: 97.6,
            height_mm: 118.9,
            yaw_right_deg: 5.8,
            pitch_down_deg: 7.9,
            roll_right_down_deg: 0.0,
        };
        let fwd_m = 0.003;
        let synth = |extra_height_mm: f64| -> mouse_sim::tof::Grid {
            let mut g = [[4000u16; 8]; 8];
            for (r, row) in g.iter_mut().enumerate().skip(5) {
                for (c, cell) in row.iter_mut().enumerate() {
                    let ray = mount.ray(c, r);
                    if ray[2] < -0.05 {
                        let d = (mount.height_mm + extra_height_mm) / -ray[2];
                        if (50.0..3800.0).contains(&d) {
                            *cell = d.round() as u16;
                        }
                    }
                }
            }
            g
        };

        let eval = |grid: mouse_sim::tof::Grid| {
            let mut run = Run::open(Source::Live, Config::default()).unwrap();
            for i in 0..3u64 {
                run.receive_depth_with_mount(1_000 + i * 67, Some(grid), mount, "test")
                    .unwrap();
            }
            LiveFrontHazard::observe_with_fallback(run.point(), None, fwd_m, 1_150, None)
        };

        let on_floor = eval(synth(0.0));
        assert!(on_floor.available);
        assert!(
            on_floor.floor_points >= 16 && on_floor.drop_points.is_empty(),
            "flat floor must report corroborated floor_points and zero drops: {on_floor:?}"
        );

        let mid_lift = eval(synth(140.0));
        assert!(mid_lift.available);
        assert!(
            mid_lift.floor_points == 0 && !mid_lift.drop_points.is_empty(),
            "14 cm elevation must report drops and zero floor_points: {mid_lift:?}"
        );

        let high_lift = eval(synth(600.0));
        assert!(high_lift.available);
        assert!(
            high_lift.floor_points == 0 && high_lift.drop_points.is_empty(),
            "60 cm elevation exceeds 500 mm drop horizon and must still report zero floor_points: {high_lift:?}"
        );

        // B3 regression 1: hovering 60 mm above floor lies in the unknown region (not nominal
        // floor and not deep drop) and MUST report zero floor_points.
        let hover_60 = eval(synth(60.0));
        assert!(hover_60.available);
        assert_eq!(
            hover_60.floor_points, 0,
            "60 mm hover must NOT confirm nominal floor support: {hover_60:?}"
        );

        // B3 regression 2: vertical wall 180 mm ahead while suspended 600 mm high crosses
        // |z| <= 25 mm on downward rows at constant reach (~180 mm) and MUST NOT confirm floor.
        let mut wall_grid = [[4000u16; 8]; 8];
        for (r, row) in wall_grid.iter_mut().enumerate() {
            for (c, cell) in row.iter_mut().enumerate() {
                let ray = mount.ray(c, r);
                if ray[1] > 0.1 {
                    let d = 180.0 / ray[1];
                    if (50.0..3800.0).contains(&d) {
                        *cell = d.round() as u16;
                    }
                }
            }
        }
        let wall_obs = eval(wall_grid);
        assert!(wall_obs.available);
        assert_eq!(
            wall_obs.floor_points, 0,
            "vertical wall 180 mm ahead must NOT masquerade as horizontal floor support: {wall_obs:?}"
        );
    }
}
