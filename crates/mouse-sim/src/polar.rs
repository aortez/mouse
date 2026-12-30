//! Ego-centric polar sensor observation ring and body-frame path follower.
//! Derived strictly from rover-available LiDAR observations and calibration,
//! matching the polar neural-network input contract (proximity, masked, missing,
//! and seam-free `(heading_sin, heading_cos)` goal direction).

use crate::comparison::bearing_deg;
use crate::ld19::Sample;
use crate::occupancy::{Mount, Pose, RayKind};
use crate::patrol::TRACK_WIDTH_M;
use crate::reflex;

pub const POLAR_SECTORS: usize = 36;
pub const POLAR_MAX_RANGE_M: f32 = 2.50;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PolarBin {
    /// Centre bearing of this sector in `[-180°, 180°)`, clockwise from rover forward (`0°`).
    pub bearing_deg: f32,
    /// Minimum valid hit range in metres inside this sector, if any.
    pub range_m: Option<f32>,
    /// Bearing of the actual minimum return, before rounding to the sector centre.
    pub hit_bearing_deg: Option<f64>,
    /// Normalized proximity in `[0.0, 1.0]` (`1.0` at `min_range_m`, `0.0` at `>= POLAR_MAX_RANGE_M`).
    pub proximity: f32,
    /// True if all rays in this sector were blocked by the rover's own chassis/gimbal mask.
    pub masked: bool,
    /// True if unmasked and no valid range observation arrived in this sector
    /// (zero-range return or dropped/empty scan packets).
    pub missing: bool,
}

#[derive(Clone, Debug)]
pub struct PolarObservation {
    pub bins: [PolarBin; POLAR_SECTORS],
    /// Longitudinal position for chassis clearance checks. Ranges remain sensor-relative.
    pub scanner_forward_m: f32,
    /// Seam-free body-relative direction `(sin, cos)` toward the active target, if any.
    pub goal_sin: f32,
    pub goal_cos: f32,
    pub goal_dist_m: f32,
}

impl PolarObservation {
    /// Encode a single 360° scan into `POLAR_SECTORS` body-relative bins (`10°` each,
    /// bin 0 centred at `0°` straight ahead, increasing clockwise).
    pub fn from_scan(
        pose: Pose,
        mount: &Mount,
        samples: &[Sample],
        goal_xy: Option<(f64, f64)>,
    ) -> Self {
        let width_deg = 360.0 / POLAR_SECTORS as f64;
        let mut min_range = [f32::INFINITY; POLAR_SECTORS];
        let mut nearest = [None; POLAR_SECTORS];
        let mut hits = [0usize; POLAR_SECTORS];
        let mut masked_count = [0usize; POLAR_SECTORS];

        for &s in samples {
            let b = bearing_deg(s.angle_deg, mount.forward_deg);
            let shifted = (b + 0.5 * width_deg).rem_euclid(360.0);
            let idx = ((shifted / width_deg).floor() as usize).min(POLAR_SECTORS - 1);
            match mount.classify(s) {
                RayKind::Masked => masked_count[idx] += 1,
                RayKind::Missing => {}
                RayKind::Hit { range_m, .. } => {
                    hits[idx] += 1;
                    if (range_m as f32) < min_range[idx] {
                        min_range[idx] = range_m as f32;
                        nearest[idx] = Some(b);
                    }
                }
            }
        }

        let min_m = mount.min_range_m as f32;
        let span = (POLAR_MAX_RANGE_M - min_m).max(0.01);

        let bins = std::array::from_fn(|idx| {
            let raw_center = idx as f64 * width_deg;
            let center_deg = ((raw_center + 180.0).rem_euclid(360.0) - 180.0) as f32;
            // Also check sector center against static mask in case a bin had no samples.
            let sample_raw = (mount.forward_deg + f64::from(center_deg)).rem_euclid(360.0);
            let is_masked =
                hits[idx] == 0 && (masked_count[idx] > 0 || mount.is_masked(sample_raw));
            // Any unmasked sector without a positive range measurement is unobserved/missing,
            // never indistinguishable from a verified distant open-space reading.
            let is_missing = hits[idx] == 0 && !is_masked;
            let range_m = (hits[idx] > 0).then_some(min_range[idx]);
            let proximity = range_m.map_or(0.0, |r| (1.0 - (r - min_m) / span).clamp(0.0, 1.0));
            PolarBin {
                bearing_deg: center_deg,
                range_m,
                hit_bearing_deg: nearest[idx],
                proximity,
                masked: is_masked,
                missing: is_missing,
            }
        });

        let (goal_sin, goal_cos, goal_dist_m) = if let Some((gx, gy)) = goal_xy {
            let dx = gx - pose.x_m;
            let dy = gy - pose.y_m;
            let dist = dx.hypot(dy);
            if dist > 1e-4 {
                let world_deg = dx.atan2(dy).to_degrees();
                let body_deg = bearing_deg(world_deg, pose.heading_deg);
                let (s, c) = body_deg.to_radians().sin_cos();
                (s as f32, c as f32, dist as f32)
            } else {
                (0.0, 1.0, 0.0)
            }
        } else {
            (0.0, 0.0, 0.0)
        };

        Self {
            bins,
            scanner_forward_m: mount.forward_offset_m as f32,
            goal_sin,
            goal_cos,
            goal_dist_m,
        }
    }

    /// Flatten into a fixed `[f32; POLAR_SECTORS * 3 + 3]` feature vector suitable for a
    /// polar MLP / 1D circular conv policy (`[proximity, masked, missing]` × 36 + `[goal_sin, goal_cos, tanh_dist]`).
    pub fn to_features(&self) -> [f32; POLAR_SECTORS * 3 + 3] {
        let mut out = [0.0_f32; POLAR_SECTORS * 3 + 3];
        for (i, bin) in self.bins.iter().enumerate() {
            out[i * 3] = bin.proximity;
            out[i * 3 + 1] = if bin.masked { 1.0 } else { 0.0 };
            out[i * 3 + 2] = if bin.missing { 1.0 } else { 0.0 };
        }
        let base = POLAR_SECTORS * 3;
        out[base] = self.goal_sin;
        out[base + 1] = self.goal_cos;
        out[base + 2] = (self.goal_dist_m / POLAR_MAX_RANGE_M).tanh();
        out
    }
}

/// Compute unsupervised differential-drive wheel commands `(left_mps, right_mps)` to follow
/// a safe waypoint path and settle onto `final_heading_deg`. Callers that route through an
/// external `reflex::supervise` choke point (such as `ExperimentRuntime`) should use this so
/// Reflex vetoes are never masked by double supervision.
/// Returns `None` once position (`<= 0.055 m`) and heading (`<= 3.0°`) have settled.
pub fn drive_toward_view_raw(
    pose: Pose,
    polar: &PolarObservation,
    next_waypoint: (f64, f64),
    final_goal: (f64, f64),
    final_heading_deg: f64,
) -> Option<(f64, f64)> {
    let dist_final = (final_goal.0 - pose.x_m).hypot(final_goal.1 - pose.y_m);
    if dist_final <= 0.055 {
        let yaw_err = bearing_deg(final_heading_deg, pose.heading_deg);
        if yaw_err.abs() <= 3.0 {
            return None;
        }
        let omega = (yaw_err.to_radians() * 2.4).clamp(-1.55, 1.55);
        let w = 0.5 * omega * TRACK_WIDTH_M;
        return Some((w, -w));
    }

    let dx = next_waypoint.0 - pose.x_m;
    let dy = next_waypoint.1 - pose.y_m;
    let world_target_deg = dx.atan2(dy).to_degrees();
    let mut body_err_deg = bearing_deg(world_target_deg, pose.heading_deg);

    // Local polar repulsion from unmasked forward obstacles within 0.32 m.
    let mut push_deg = 0.0_f64;
    let mut min_front_m = f32::INFINITY;
    for bin in &polar.bins {
        if bin.masked {
            continue;
        }
        if let Some(r) = bin.range_m
            && (-75.0..=75.0).contains(&bin.bearing_deg)
        {
            if (-35.0..=35.0).contains(&bin.bearing_deg) {
                min_front_m = min_front_m.min(r);
            }
            if r < 0.32 {
                let weight = f64::from((0.32 - r) / 0.24);
                push_deg += if bin.bearing_deg >= 0.0 {
                    -28.0 * weight
                } else {
                    28.0 * weight
                };
            }
        }
    }
    body_err_deg += push_deg;

    let omega = (body_err_deg.to_radians() * 2.5).clamp(-1.6, 1.6);
    // Pivot in place first if pointing > 48° away from the next waypoint or blocked straight ahead.
    let speed = if body_err_deg.abs() > 48.0 || min_front_m < 0.20 {
        0.0
    } else {
        let align = (1.0 - body_err_deg.abs() / 65.0).clamp(0.25, 1.0);
        let approach = (dist_final / 0.30).clamp(0.28, 1.0);
        0.38 * align * approach
    };

    let half_diff = 0.5 * omega * TRACK_WIDTH_M;
    Some((speed + half_diff, speed - half_diff))
}

/// Compute Reflex-supervised differential-drive wheel commands `(left_mps, right_mps)` to
/// follow a safe waypoint path and settle onto `final_heading_deg`.
pub fn drive_toward_view(
    pose: Pose,
    polar: &PolarObservation,
    next_waypoint: (f64, f64),
    final_goal: (f64, f64),
    final_heading_deg: f64,
) -> Option<(f64, f64)> {
    let (l, r) = drive_toward_view_raw(pose, polar, next_waypoint, final_goal, final_heading_deg)?;
    let supervised = reflex::supervise(l, r, Some(polar), 0.0);
    Some((supervised.left_mps, supervised.right_mps))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::patrol::DynamicRoom;

    #[test]
    fn polar_ring_separates_front_hits_from_rear_masked_sectors() {
        let mount = Mount::mouse();
        let room = DynamicRoom::default();
        let pose = Pose::default();
        let scan = room.simulate_scan(pose, &mount);
        let obs = PolarObservation::from_scan(pose, &mount, &scan, Some((1.0, 0.0)));

        // Bin 0 (0° straight ahead) sees the interior box/wall, unmasked.
        assert!(!obs.bins[0].masked);
        assert!(obs.bins[0].range_m.unwrap() > 0.40);
        assert!(obs.bins[0].proximity > 0.0);

        // Bin 18 (-180° directly behind Mouse, raw 90°) is inside raw [66°, 148°), so masked = true
        // and proximity stays 0.0 rather than reporting a fake 3 cm obstacle!
        assert!(obs.bins[18].masked);
        assert_eq!(obs.bins[18].range_m, None);
        assert_eq!(obs.bins[18].proximity, 0.0);

        // Goal at (+1.0, 0.0) from origin facing 0° (+y) is 90° clockwise (right): sin = 1, cos = 0.
        assert!((obs.goal_sin - 1.0).abs() < 1e-4);
        assert!(obs.goal_cos.abs() < 1e-4);
        assert_eq!(obs.to_features().len(), POLAR_SECTORS * 3 + 3);
    }

    #[test]
    fn empty_or_zero_range_scans_encode_missing_flag_and_refuse_forward_driving() {
        let mount = Mount::mouse();
        let pose = Pose::default();
        let goal = (0.0, 1.0);

        let distant_clear: Vec<Sample> = (0..360)
            .map(|deg| Sample {
                angle_deg: f64::from(deg),
                range_mm: 3000,
                confidence: 220,
            })
            .collect();
        let zero_scan: Vec<Sample> = (0..360)
            .map(|deg| Sample {
                angle_deg: f64::from(deg),
                range_mm: 0,
                confidence: 0,
            })
            .collect();

        let obs_clear = PolarObservation::from_scan(pose, &mount, &distant_clear, Some(goal));
        let obs_zero = PolarObservation::from_scan(pose, &mount, &zero_scan, Some(goal));
        let obs_empty = PolarObservation::from_scan(pose, &mount, &[], Some(goal));

        // NN features for an empty or zero-range forward bin must differ from distant clear space.
        assert_eq!(
            &obs_clear.to_features()[0..3],
            &[0.0, 0.0, 0.0],
            "distant hit has 0 proximity, not masked, not missing"
        );
        assert_eq!(
            &obs_zero.to_features()[0..3],
            &[0.0, 0.0, 1.0],
            "zero-range sector must set missing = 1.0"
        );
        assert_eq!(
            &obs_empty.to_features()[0..3],
            &[0.0, 0.0, 1.0],
            "empty scan sector must set missing = 1.0"
        );

        assert_eq!(
            drive_toward_view(pose, &obs_clear, goal, goal, 0.0),
            Some((0.38, 0.38))
        );
        assert_eq!(
            drive_toward_view(pose, &obs_zero, goal, goal, 0.0),
            Some((0.0, 0.0))
        );
        assert_eq!(
            drive_toward_view(pose, &obs_empty, goal, goal, 0.0),
            Some((0.0, 0.0))
        );
    }
}
