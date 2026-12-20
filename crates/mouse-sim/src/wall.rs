//! Fit a wall in the forward LiDAR sector with x right and y forward.

use crate::comparison::bearing_deg;
use crate::ld19::Sample;

/// Minimum range accepted as an external surface rather than a chassis self-hit.
pub const MIN_WALL_RANGE_MM: u16 = 80;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WallFit {
    pub count: usize,
    /// Forward distance to the fitted wall at x = 0.
    pub depth_mm: f64,
    /// Positive when the right side is farther away.
    pub angle_deg: f64,
    /// Nearest-rank 95th percentile of absolute errors along y.
    pub residual_p95_mm: f64,
    /// Median forward distance of the observed points.
    pub median_mm: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurnEstimate {
    /// Clockwise change of heading in [-180°, 180°).
    pub yaw_deg: f64,
    /// Perpendicular scanner-to-wall distances before and after the turn.
    pub before_mm: f64,
    pub after_mm: f64,
    /// Positive when the scanner moved away from the wall.
    pub away_mm: f64,
}

/// Match the same wall before and after a nominal clockwise turn. Centre
/// the second fit at the first bearing minus the nominal turn. A single
/// wall cannot resolve movement parallel to its surface.
pub fn compare_turn(before: WallFit, after: WallFit, nominal_deg: f64) -> TurnEstimate {
    let perpendicular = |fit: WallFit| (fit.depth_mm * fit.angle_deg.to_radians().cos()).abs();
    let before_mm = perpendicular(before);
    let after_mm = perpendicular(after);
    TurnEstimate {
        yaw_deg: bearing_deg(nominal_deg + after.angle_deg, before.angle_deg),
        before_mm,
        after_mm,
        away_mm: after_mm - before_mm,
    }
}

/// Fit y = depth + slope * x by least squares. Use all returns at least
/// `MIN_WALL_RANGE_MM` within 10° of forward and require observations on both sides of centre.
pub fn measure(samples: &[Sample], forward_deg: f64) -> Option<WallFit> {
    let mut points = Vec::new();
    for sample in samples {
        let angle = bearing_deg(sample.angle_deg, forward_deg);
        if sample.range_mm >= MIN_WALL_RANGE_MM && (-10.0..=10.0).contains(&angle) {
            let range = f64::from(sample.range_mm);
            let (sin, cos) = angle.to_radians().sin_cos();
            points.push((range * sin, range * cos));
        }
    }
    let count = points.len();
    if count < 3 || !points.iter().any(|p| p.0 < 0.0) || !points.iter().any(|p| p.0 > 0.0) {
        return None;
    }

    let mean_x = points.iter().map(|p| p.0).sum::<f64>() / count as f64;
    let mean_y = points.iter().map(|p| p.1).sum::<f64>() / count as f64;
    let mut xx = 0.0;
    let mut xy = 0.0;
    for &(x, y) in &points {
        xx += (x - mean_x).powi(2);
        xy += (x - mean_x) * (y - mean_y);
    }
    if xx <= f64::EPSILON {
        return None;
    }
    let slope = xy / xx;
    let depth_mm = mean_y - slope * mean_x;
    points.sort_unstable_by(|a, b| a.1.total_cmp(&b.1));
    let median_mm = (points[(count - 1) / 2].1 + points[count / 2].1) / 2.0;
    let mut errors: Vec<_> = points
        .iter()
        .map(|&(x, y)| (y - (depth_mm + slope * x)).abs())
        .collect();
    errors.sort_unstable_by(f64::total_cmp);
    Some(WallFit {
        count,
        depth_mm,
        angle_deg: slope.atan().to_degrees(),
        residual_p95_mm: errors[(95 * count).div_ceil(100) - 1],
        median_mm,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(angle_deg: f64, range_mm: u16) -> Sample {
        Sample {
            angle_deg,
            range_mm,
            confidence: 0,
        }
    }

    fn fit(depth_mm: f64, angle_deg: f64) -> WallFit {
        WallFit {
            count: 3,
            depth_mm,
            angle_deg,
            residual_p95_mm: 0.0,
            median_mm: depth_mm,
        }
    }

    #[test]
    fn corrects_nominal_right_turn_by_the_change_in_wall_angle() {
        let turn = compare_turn(fit(850.0, 1.325), fit(900.0, -1.978), 90.0);
        assert!((turn.yaw_deg - 86.697).abs() < 1e-9);
        assert!((turn.away_mm - 49.69).abs() < 0.01);
    }

    #[test]
    fn left_turn_uses_perpendicular_distances_and_signed_yaw() {
        let before = fit(1000.0, 0.0);
        let after = fit(1000.0, 30.0);
        let turn = compare_turn(before, after, -90.0);
        assert_eq!(turn.yaw_deg, -60.0);
        assert_eq!(turn, compare_turn(before, after, 270.0));
        assert_eq!(turn.before_mm, 1000.0);
        assert!((turn.after_mm - 866.025).abs() < 0.001);
        assert!((turn.away_mm + 133.975).abs() < 0.001);
    }

    #[test]
    fn fits_a_tilted_wall_across_zero_with_gaps_and_outside_returns() {
        let mut samples = vec![sample(349.9, 50), sample(10.1, 5000), sample(0.0, 0)];
        for deg in [-10.0_f64, -5.0, 3.0, 8.0, 10.0] {
            let (sin, cos) = deg.to_radians().sin_cos();
            let range = 1500.0 / (cos - 0.25 * sin);
            samples.push(sample(deg.rem_euclid(360.0), range.round() as u16));
        }
        let fit = measure(&samples, 0.0).unwrap();
        assert_eq!(fit.count, 5);
        assert!((fit.depth_mm - 1500.0).abs() < 0.5);
        assert!((fit.angle_deg - 0.25_f64.atan().to_degrees()).abs() < 0.1);
        assert!(fit.residual_p95_mm < 1.0);
    }

    #[test]
    fn keeps_interior_outliers_in_the_fit_and_reports_their_effect() {
        let mut samples = [sample(270.0, 1000); 20];
        samples[0] = sample(260.0, 1015);
        samples[1] = sample(280.0, 1015);
        samples[2] = sample(270.0, 1100);
        let fit = measure(&samples, 270.0).unwrap();
        assert_eq!(fit.median_mm, 1000.0);
        assert!((fit.depth_mm - 1005.0).abs() < 0.1);
        assert!((fit.residual_p95_mm - 5.4).abs() < 0.1);
    }

    #[test]
    fn rejects_insufficient_or_one_sided_returns() {
        let samples = [sample(265.0, 800), sample(275.0, 800), sample(270.0, 0)];
        assert_eq!(measure(&samples, 270.0), None);
        assert_eq!(measure(&samples[..2], 270.0), None);
        assert_eq!(measure(&[sample(270.0, 800); 3], 270.0), None);
        let one_sided = [270.0, 274.0, 278.0].map(|angle| sample(angle, 800));
        assert_eq!(measure(&one_sided, 270.0), None);
    }

    #[test]
    fn rejects_near_field_chassis_reflections_such_as_rear_gimbal_pedestal() {
        let pedestal: Vec<_> = (-10..=10)
            .map(|offset| sample(90.0 + f64::from(offset), 30))
            .collect();
        assert_eq!(measure(&pedestal, 90.0), None);
    }
}
