//! Deterministic Reflex layer: enforces sensor freshness, positive directional
//! LiDAR coverage, and minimum obstacle stopping clearance independently of
//! whichever navigation or learned controller produced the desired wheel speeds.

use crate::ld19::Sample;
use crate::occupancy::{Mount, RayKind};
use crate::patrol::{ROVER_RADIUS_M, TRACK_WIDTH_M};
use crate::polar::{PolarBin, PolarObservation};
use crate::{chassis, rig::SensorRig};

pub const MAX_SCAN_AGE_S: f64 = 0.35;
pub const STOP_CLEARANCE_M: f32 = 0.21;
const SCANNER_FORWARD_OFFSET_M: f32 = 0.058;
const SWEPT_SHOULDER_RADIUS_M: f32 = ROVER_RADIUS_M + 0.022;
const SWEPT_FORWARD_MARGIN_M: f32 = 0.045;
const MIN_EFFECTIVE_RANGE_M: f32 = 0.154;
const CONTROL_HORIZON_S: f64 = 0.04;
const MAX_BRAKE_DECEL_MPS2: f64 = 3.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReflexVeto {
    MissingOrStaleScan,
    InsufficientForwardCoverage,
    InsufficientReverseCoverage,
    ForwardObstacle,
    ReverseObstacle,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SupervisedCommand {
    pub left_mps: f64,
    pub right_mps: f64,
    pub veto: Option<ReflexVeto>,
    /// Nearest blocking return or first blind sector, absent for a stale scan.
    pub blocking_bin: Option<PolarBin>,
}

/// Gate `(desired_left_mps, desired_right_mps)` against current ego-centric polar coverage.
/// Pure in-place rotation (`linear == 0`) remains allowed when translation is vetoed by
/// missing directional coverage or a close obstacle, so the rover can pivot to look or clear;
/// stale or absent sensor frames halt both wheels unconditionally.
pub fn supervise(
    desired_left_mps: f64,
    desired_right_mps: f64,
    polar: Option<&PolarObservation>,
    scan_age_s: f64,
) -> SupervisedCommand {
    supervise_with_motion(desired_left_mps, desired_right_mps, polar, scan_age_s, 0.0)
}

/// Motion-aware Reflex gate that shrinks observed obstacle clearance by both the measured
/// distance traveled since the last scan (`travel_since_scan_m`) and the worst-case
/// displacement over `scan_age_s` plus control latency and braking distance.
pub fn supervise_with_motion(
    desired_left_mps: f64,
    desired_right_mps: f64,
    polar: Option<&PolarObservation>,
    scan_age_s: f64,
    travel_since_scan_m: f64,
) -> SupervisedCommand {
    supervise_with_passage(
        desired_left_mps,
        desired_right_mps,
        polar,
        scan_age_s,
        travel_since_scan_m,
        None,
    )
}

/// Only simulated trials can opt into the raw-scan check. Ordinary Reflex
/// keeps its sector-based shoulder and braking rules.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ForwardClearance {
    Polar,
    D03,
}

/// Measured lateral gaps between the D03 outline and the nearest returns
/// on either side of a straight path. No room geometry enters this check.
#[derive(Clone, Copy, Debug)]
pub struct Passage {
    pub left_m: f64,
    pub right_m: f64,
}

impl Passage {
    // Include lateral drift and angular sampling between rays. Longitudinal
    // stopping distance is accounted for separately along the corridor.
    pub const SIDE_PAD_M: f64 = 0.025;

    fn lateral_gap(x: f64) -> f64 {
        static SIDES: std::sync::OnceLock<[f64; 2]> = std::sync::OnceLock::new();
        let &[left, right] = SIDES.get_or_init(|| {
            chassis::footprint()
                .iter()
                .fold([0_f64; 2], |[l, r], p| [l.min(p[0]), r.max(p[0])])
        });
        (left - x).max(x - right)
    }

    pub fn fits(self) -> bool {
        self.left_m.min(self.right_m) >= Self::SIDE_PAD_M
    }

    /// Test a low depth return against the same lateral envelope.
    pub fn outside_path(self, x: f64) -> bool {
        self.fits() && Self::lateral_gap(x) >= Self::SIDE_PAD_M
    }

    pub(crate) fn measure(
        wheels: (f64, f64),
        mount: &Mount,
        samples: &[Sample],
        age_s: f64,
        travel_m: f64,
    ) -> Option<Self> {
        let (l, r) = wheels;
        if !l.is_finite()
            || l <= 1e-4
            || l != r
            || *mount != SensorRig::Centered.lidar()
            || !(0.0..=MAX_SCAN_AGE_S).contains(&age_s)
            || !travel_m.is_finite()
        {
            return None;
        }
        let reach = (f64::from(STOP_CLEARANCE_M + SCANNER_FORWARD_OFFSET_M)
            + clearance_loss(l, age_s, travel_m))
        .max(0.55);
        // Requiring a hit in every degree guards against sparse or missing
        // evidence, including missing beams between 10-degree sector minima.
        // Include both rear corners. When crossing at an angle one
        // jamb passes the scanner before the other.
        let mut seen = [false; 270];
        let mut sides = [f64::INFINITY; 2];
        for &sample in samples {
            let bearing = crate::comparison::bearing_deg(sample.angle_deg, mount.forward_deg);
            if !bearing.is_finite() {
                return None;
            }
            if !(-135.0..135.0).contains(&bearing) {
                continue;
            }
            let RayKind::Hit { range_m, .. } = mount.classify(sample) else {
                return None;
            };
            if sample.confidence == 0 {
                return None;
            }
            seen[(bearing.floor() as i32 + 135) as usize] = true;
            let (s, c) = bearing.to_radians().sin_cos();
            let y = range_m * c + mount.forward_offset_m;
            if !(-0.12..=reach).contains(&y) {
                continue;
            }
            let x = range_m * s + mount.right_offset_m;
            let gap = Self::lateral_gap(x);
            if gap < 0. {
                return None;
            }
            let side = &mut sides[usize::from(x > 0.)];
            *side = side.min(gap);
        }
        // Require two observed shoulders. A lone post or an open side is
        // insufficient evidence to replace the normal polar check.
        if !seen.into_iter().all(|hit| hit) || sides.iter().any(|&gap| gap > 0.15) {
            return None;
        }
        Some(Self {
            left_m: sides[0],
            right_m: sides[1],
        })
    }
}

fn clearance_loss(speed_abs: f64, scan_age_s: f64, travel_since_scan_m: f64) -> f64 {
    let motion_since_scan_m = travel_since_scan_m.max(0.0).max(speed_abs * scan_age_s);
    let braking_dist_m =
        speed_abs * CONTROL_HORIZON_S + (speed_abs * speed_abs) / (2.0 * MAX_BRAKE_DECEL_MPS2);
    motion_since_scan_m + braking_dist_m
}

pub(crate) fn supervise_with_passage(
    desired_left_mps: f64,
    desired_right_mps: f64,
    polar: Option<&PolarObservation>,
    scan_age_s: f64,
    travel_since_scan_m: f64,
    passage: Option<Passage>,
) -> SupervisedCommand {
    if !desired_left_mps.is_finite()
        || !desired_right_mps.is_finite()
        || !travel_since_scan_m.is_finite()
    {
        return SupervisedCommand {
            left_mps: 0.0,
            right_mps: 0.0,
            veto: Some(ReflexVeto::MissingOrStaleScan),
            blocking_bin: None,
        };
    }
    let Some(obs) =
        polar.filter(|_| scan_age_s.is_finite() && (0.0..=MAX_SCAN_AGE_S).contains(&scan_age_s))
    else {
        return SupervisedCommand {
            left_mps: 0.0,
            right_mps: 0.0,
            veto: Some(ReflexVeto::MissingOrStaleScan),
            blocking_bin: None,
        };
    };

    let linear = 0.5 * (desired_left_mps + desired_right_mps);
    let omega = (desired_left_mps - desired_right_mps) / TRACK_WIDTH_M;
    let pivot_only = |veto: ReflexVeto, bin: &PolarBin| {
        let half_diff = 0.5 * omega * TRACK_WIDTH_M;
        SupervisedCommand {
            left_mps: half_diff,
            right_mps: -half_diff,
            veto: Some(veto),
            blocking_bin: Some(*bin),
        }
    };

    let clearance_loss_m = clearance_loss(linear.abs(), scan_age_s, travel_since_scan_m) as f32;

    if linear > 1e-4 {
        // Require positive range evidence across the central forward [-25°, +25°] swept arc.
        let forward_blind = obs
            .bins
            .iter()
            .filter(|b| (-25.0..=25.0).contains(&b.bearing_deg))
            .find(|b| b.masked || b.missing || b.range_m.is_none());
        if let Some(bin) = forward_blind {
            return pivot_only(ReflexVeto::InsufficientForwardCoverage, bin);
        }

        // Preserve the original braking envelope when the laser moves aft.
        let setback_m = (SCANNER_FORWARD_OFFSET_M - obs.scanner_forward_m).max(0.0);
        let forward_blocked = obs
            .bins
            .iter()
            .filter(|b| {
                let Some(r) = b.range_m else {
                    return false;
                };
                let front_range = (r - setback_m).max(0.0);
                let eff_r = (front_range - clearance_loss_m).max(0.0);
                if (-35.0..=35.0).contains(&b.bearing_deg)
                    && (front_range < STOP_CLEARANCE_M || eff_r < MIN_EFFECTIVE_RANGE_M)
                {
                    return true;
                }
                if b.bearing_deg.abs() <= 95.0 {
                    let (sin, cos) = b.bearing_deg.to_radians().sin_cos();
                    let ox = r * sin;
                    let oy_eff = r * cos + obs.scanner_forward_m - clearance_loss_m;
                    if oy_eff > -0.02 && ox.abs() < SWEPT_SHOULDER_RADIUS_M {
                        let chord = (SWEPT_SHOULDER_RADIUS_M * SWEPT_SHOULDER_RADIUS_M - ox * ox)
                            .max(0.0)
                            .sqrt();
                        if oy_eff - chord < SWEPT_FORWARD_MARGIN_M {
                            return true;
                        }
                    }
                }
                false
            })
            .min_by(|a, b| a.range_m.unwrap().total_cmp(&b.range_m.unwrap()));
        if let Some(bin) = forward_blocked
            && !passage.is_some_and(Passage::fits)
        {
            return pivot_only(ReflexVeto::ForwardObstacle, bin);
        }
    } else if linear < -1e-4 {
        let rear_blind = obs
            .bins
            .iter()
            .filter(|b| b.bearing_deg.abs() >= 155.0)
            .find(|b| b.masked || b.missing || b.range_m.is_none());
        if let Some(bin) = rear_blind {
            return pivot_only(ReflexVeto::InsufficientReverseCoverage, bin);
        }

        let rear_blocked = obs
            .bins
            .iter()
            .filter(|b| b.bearing_deg.abs() >= 145.0)
            .filter(|b| {
                b.range_m.is_some_and(|r| {
                    let eff_r = (r - clearance_loss_m).max(0.0);
                    r < STOP_CLEARANCE_M || eff_r < MIN_EFFECTIVE_RANGE_M
                })
            })
            .min_by(|a, b| a.range_m.unwrap().total_cmp(&b.range_m.unwrap()));
        if let Some(bin) = rear_blocked {
            return pivot_only(ReflexVeto::ReverseObstacle, bin);
        }
    }

    SupervisedCommand {
        left_mps: desired_left_mps,
        right_mps: desired_right_mps,
        veto: None,
        blocking_bin: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ld19::Sample;
    use crate::occupancy::{Mount, Pose};

    fn uniform_scan(range_mm: u16) -> Vec<Sample> {
        (0..360)
            .map(|deg| Sample {
                angle_deg: f64::from(deg),
                range_mm,
                confidence: 220,
            })
            .collect()
    }

    #[test]
    fn passage_needs_a_dense_clear_straight_scan_on_the_centered_rig() {
        use crate::{
            depth::{Fixture, Lane},
            patrol::DynamicRoom,
        };
        let mount = SensorRig::Centered.lidar();
        let pose = Pose {
            y_m: 0.58,
            ..Default::default()
        };
        let scan = |mm| {
            DynamicRoom::test_lane(Lane {
                front: Fixture::Clear,
                rear: Fixture::Clear,
                opening_mm: mm,
            })
            .simulate_scan(pose, &mount)
        };
        let samples = scan(280);
        let check = |samples: &[Sample]| Passage::measure((0.3, 0.3), &mount, samples, 0.1, 0.03);
        let pass = check(&samples).unwrap();
        assert!(pass.fits() && pass.outside_path(0.14));
        assert!(!pass.outside_path(-0.09));
        assert!((pass.left_m - 0.054).abs() < 0.005 && (pass.right_m - 0.054).abs() < 0.005);
        assert!(!check(&scan(200)).unwrap().fits());
        assert!(check(&scan(160)).is_none());
        assert!(Passage::measure((0.3, 0.3), &Mount::mouse(), &samples, 0., 0.).is_none());
        assert!(Passage::measure((0.3, 0.3), &mount, &samples, 0.36, 0.).is_none());
        for wheels in [(0.31, 0.29), (-0.2, -0.2), (0.2, -0.2), (0., 0.)] {
            assert!(Passage::measure(wheels, &mount, &samples, 0., 0.).is_none());
        }
        let mut partial = samples.clone();
        partial.retain(|s| (s.angle_deg - mount.forward_deg).abs() > 1.);
        assert!(check(&partial).is_none());
        let mut partial = samples.clone();
        let near = partial
            .iter_mut()
            .find(|s| (s.angle_deg - mount.forward_deg).abs() < 1.)
            .unwrap();
        near.range_mm = 0;
        assert!(check(&partial).is_none());
        // One positive return in the middle still blocks, even between
        // the bearings of two otherwise clear jambs.
        partial.push(Sample {
            angle_deg: mount.forward_deg,
            range_mm: 170,
            confidence: 220,
        });
        partial.retain(|s| s.range_mm != 0);
        assert!(check(&partial).is_none());
    }

    #[test]
    fn stop_evidence_selects_the_closest_violating_sector_in_each_direction() {
        let mount = crate::rig::SensorRig::Centered.lidar();
        let mut obs =
            PolarObservation::from_scan(Pose::default(), &mount, &uniform_scan(1800), None);
        for (i, range) in [(3, 0.205), (35, 0.15), (15, 0.205), (18, 0.15)] {
            obs.bins[i].range_m = Some(range);
        }
        for (v, idx) in [(0.1, 35), (-0.1, 18)] {
            assert_eq!(
                supervise(v, v, Some(&obs), 0.05).blocking_bin,
                Some(obs.bins[idx])
            );
        }
    }

    #[test]
    fn centered_scanner_preserves_forward_stop_distance_and_sees_the_rear() {
        let mount = crate::rig::SensorRig::Centered.lidar();
        let mut scan = uniform_scan(1800);
        scan[90].range_mm = 240;
        let obs = PolarObservation::from_scan(Pose::default(), &mount, &scan, None);
        assert_eq!(obs.bins[0].range_m, Some(0.24));
        assert_eq!(
            supervise(0.1, 0.1, Some(&obs), 0.05).veto,
            Some(ReflexVeto::ForwardObstacle)
        );
        scan[90].range_mm = 1800;
        scan[270].range_mm = 150;
        let obs = PolarObservation::from_scan(Pose::default(), &mount, &scan, None);
        assert_eq!(supervise(0.1, 0.1, Some(&obs), 0.05).veto, None);
        assert_eq!(
            supervise(-0.1, -0.1, Some(&obs), 0.05).veto,
            Some(ReflexVeto::ReverseObstacle)
        );
    }

    #[test]
    fn blocks_forward_motion_on_zero_range_empty_or_stale_scans() {
        let mount = Mount::mouse();
        let pose = Pose::default();

        // 1. Valid 3.0 m scan permits forward driving.
        let valid_obs = PolarObservation::from_scan(pose, &mount, &uniform_scan(3000), None);
        let ok = supervise(0.38, 0.38, Some(&valid_obs), 0.05);
        assert_eq!(ok.veto, None);
        assert!((ok.left_mps - 0.38).abs() < 1e-9 && (ok.right_mps - 0.38).abs() < 1e-9);

        // 2. Zero-range returns across forward arc block translation.
        let zero_obs = PolarObservation::from_scan(pose, &mount, &uniform_scan(0), None);
        let zero_cmd = supervise(0.38, 0.38, Some(&zero_obs), 0.05);
        assert_eq!(zero_cmd.veto, Some(ReflexVeto::InsufficientForwardCoverage));
        assert_eq!((zero_cmd.left_mps, zero_cmd.right_mps), (0.0, 0.0));

        // 3. Completely empty scan blocks translation.
        let empty_obs = PolarObservation::from_scan(pose, &mount, &[], None);
        let empty_cmd = supervise(0.38, 0.38, Some(&empty_obs), 0.05);
        assert_eq!(
            empty_cmd.veto,
            Some(ReflexVeto::InsufficientForwardCoverage)
        );
        assert_eq!((empty_cmd.left_mps, empty_cmd.right_mps), (0.0, 0.0));

        // 4. Stale scan halts both translation and rotation.
        let stale_cmd = supervise(0.20, -0.20, Some(&valid_obs), 0.50);
        assert_eq!(stale_cmd.veto, Some(ReflexVeto::MissingOrStaleScan));
        assert_eq!((stale_cmd.left_mps, stale_cmd.right_mps), (0.0, 0.0));
    }

    #[test]
    fn blocks_blind_reverse_into_rear_gimbal_mask() {
        let mount = Mount::mouse();
        let obs = PolarObservation::from_scan(Pose::default(), &mount, &uniform_scan(2000), None);
        let rev = supervise(-0.25, -0.25, Some(&obs), 0.02);
        assert_eq!(rev.veto, Some(ReflexVeto::InsufficientReverseCoverage));
        assert_eq!((rev.left_mps, rev.right_mps), (0.0, 0.0));
    }

    #[test]
    fn stops_before_wall_when_scans_drop_starting_at_211mm_and_038_mps() {
        let mount = Mount::mouse();
        let obs = PolarObservation::from_scan(Pose::default(), &mount, &uniform_scan(211), None);

        // Immediately at t=0, 211 mm with 0.38 m/s has enough braking margin to start moving.
        let t0 = supervise_with_motion(0.38, 0.38, Some(&obs), 0.0, 0.0);
        assert_eq!(t0.veto, None);

        // After advancing 60 mm during dropped scans (well under 350 ms freshness limit),
        // remaining clearance must trigger ForwardObstacle before the 124 mm nose gap closes.
        let t160 = supervise_with_motion(0.38, 0.38, Some(&obs), 0.16, 0.06);
        assert_eq!(t160.veto, Some(ReflexVeto::ForwardObstacle));
        assert_eq!((t160.left_mps, t160.right_mps), (0.0, 0.0));
    }
}
