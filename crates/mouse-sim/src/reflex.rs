//! Deterministic Reflex layer: enforces sensor freshness, positive directional
//! LiDAR coverage, and minimum obstacle stopping clearance independently of
//! whichever navigation or learned controller produced the desired wheel speeds.

use crate::patrol::{ROVER_RADIUS_M, TRACK_WIDTH_M};
use crate::polar::PolarObservation;

pub const MAX_SCAN_AGE_S: f64 = 0.35;
pub const STOP_CLEARANCE_M: f32 = 0.21;
const SCANNER_FORWARD_OFFSET_M: f32 = 0.058;
const SWEPT_SHOULDER_RADIUS_M: f32 = ROVER_RADIUS_M + 0.022;
const SWEPT_FORWARD_MARGIN_M: f32 = 0.075;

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
    if !desired_left_mps.is_finite() || !desired_right_mps.is_finite() {
        return SupervisedCommand {
            left_mps: 0.0,
            right_mps: 0.0,
            veto: Some(ReflexVeto::MissingOrStaleScan),
        };
    }
    let Some(obs) =
        polar.filter(|_| scan_age_s.is_finite() && (0.0..=MAX_SCAN_AGE_S).contains(&scan_age_s))
    else {
        return SupervisedCommand {
            left_mps: 0.0,
            right_mps: 0.0,
            veto: Some(ReflexVeto::MissingOrStaleScan),
        };
    };

    let linear = 0.5 * (desired_left_mps + desired_right_mps);
    let omega = (desired_left_mps - desired_right_mps) / TRACK_WIDTH_M;
    let pivot_only = |veto: ReflexVeto| {
        let half_diff = 0.5 * omega * TRACK_WIDTH_M;
        SupervisedCommand {
            left_mps: half_diff,
            right_mps: -half_diff,
            veto: Some(veto),
        }
    };

    if linear > 1e-4 {
        // Require positive range evidence across the central forward [-25°, +25°] swept arc.
        let forward_blind = obs
            .bins
            .iter()
            .filter(|b| (-25.0..=25.0).contains(&b.bearing_deg))
            .any(|b| b.masked || b.missing || b.range_m.is_none());
        if forward_blind {
            return pivot_only(ReflexVeto::InsufficientForwardCoverage);
        }

        let forward_blocked = obs.bins.iter().any(|b| {
            let Some(r) = b.range_m else {
                return false;
            };
            if (-35.0..=35.0).contains(&b.bearing_deg) && r < STOP_CLEARANCE_M {
                return true;
            }
            if b.bearing_deg.abs() <= 95.0 {
                let (sin, cos) = b.bearing_deg.to_radians().sin_cos();
                let ox = r * sin;
                let oy = r * cos + SCANNER_FORWARD_OFFSET_M;
                if oy > 0.0 && ox.abs() < SWEPT_SHOULDER_RADIUS_M {
                    let chord = (SWEPT_SHOULDER_RADIUS_M * SWEPT_SHOULDER_RADIUS_M - ox * ox)
                        .max(0.0)
                        .sqrt();
                    if oy - chord < SWEPT_FORWARD_MARGIN_M {
                        return true;
                    }
                }
            }
            false
        });
        if forward_blocked {
            return pivot_only(ReflexVeto::ForwardObstacle);
        }
    } else if linear < -1e-4 {
        let rear_blind = obs
            .bins
            .iter()
            .filter(|b| b.bearing_deg.abs() >= 155.0)
            .any(|b| b.masked || b.missing || b.range_m.is_none());
        if rear_blind {
            return pivot_only(ReflexVeto::InsufficientReverseCoverage);
        }

        let rear_blocked = obs
            .bins
            .iter()
            .filter(|b| b.bearing_deg.abs() >= 145.0)
            .any(|b| b.range_m.is_some_and(|r| r < STOP_CLEARANCE_M));
        if rear_blocked {
            return pivot_only(ReflexVeto::ReverseObstacle);
        }
    }

    SupervisedCommand {
        left_mps: desired_left_mps,
        right_mps: desired_right_mps,
        veto: None,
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
}
