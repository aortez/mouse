//! Compare the two-box fixture with decoded LiDAR samples in the same units.

use crate::ld19::{Recording, Sample};
use crate::two_boxes;

/// Approximate mounting orientation for this fixture, in sensor coordinates.
pub const FORWARD_DEG: f64 = 270.0;

/// Diagnostic only. Even a solid object in the room can produce a stable return.
/// Require a nonempty bin in every scan, with all samples in 1..=60 mm.
/// The result is a set of half-open raw angle intervals, never a free-space ray.
pub fn persistent_near<'a>(
    scans: impl IntoIterator<Item = &'a Vec<Sample>>,
) -> Vec<std::ops::Range<usize>> {
    let mut count = 0;
    let mut stable = [true; 360];
    for scan in scans {
        count += 1;
        let mut seen = [false; 360];
        for sample in scan {
            let bin = sample.angle_deg.rem_euclid(360.0) as usize;
            seen[bin] = true;
            stable[bin] &= (1..=60).contains(&sample.range_mm);
        }
        for (keep, present) in stable.iter_mut().zip(seen) {
            *keep &= present;
        }
    }
    if count < 10 {
        return Vec::new();
    }
    let mut intervals = Vec::new();
    let mut start = None;
    for (i, keep) in stable.into_iter().chain([false]).enumerate() {
        if keep {
            start.get_or_insert(i);
        } else if let Some(lo) = start.take() {
            intervals.push(lo..i);
        }
    }
    intervals
}

/// Keep turns bounded by raw-angle wraps, including a recording starting
/// exactly at zero. Missing packets leave gaps in the returned samples.
pub fn revolutions(recording: &Recording) -> Vec<Vec<Sample>> {
    let mut turns = Vec::new();
    let mut current = None;
    let mut previous = None;
    for sample in recording.frames.iter().flat_map(|frame| &frame.samples) {
        let start = match previous {
            None => sample.angle_deg == 0.0,
            Some(angle) => angle - sample.angle_deg > 180.0,
        };
        if start && let Some(turn) = current.replace(Vec::new()) {
            turns.push(turn);
        }
        if let Some(turn) = &mut current {
            turn.push(*sample);
        }
        previous = Some(sample.angle_deg);
    }
    turns
}

/// Clockwise from forward, in [-180°, 180°).
pub fn bearing_deg(raw_deg: f64, forward_deg: f64) -> f64 {
    (raw_deg - forward_deg + 180.0).rem_euclid(360.0) - 180.0
}

/// One ideal turn with forward at raw 270°. A miss has zero range.
pub fn simulate() -> Vec<Sample> {
    const COUNT: usize = 501;
    (0..COUNT)
        .map(|i| {
            let angle_deg = 360.0 * i as f64 / COUNT as f64;
            let range_mm = two_boxes::cast(bearing_deg(angle_deg, FORWARD_DEG) as f32)
                .map_or(0, |hit| (hit.range_m * 1000.0).round() as u16);
            Sample {
                angle_deg,
                range_mm,
                confidence: 0,
            }
        })
        .collect()
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FaceStats {
    pub total: usize,
    pub valid: usize,
    pub median_mm: Option<f64>,
    pub within_20mm: usize,
}

/// Summarise the left and right faces in that order, using their interior
/// bearings. Project each nonzero slant range onto the forward axis.
pub fn compare(samples: &[Sample], forward_deg: f64) -> [FaceStats; 2] {
    [
        (-40.0..=-5.0, two_boxes::LEFT_FRONT_M),
        (5.0..=20.0, two_boxes::RIGHT_FRONT_M),
    ]
    .map(|(sector, front_m)| {
        let expected_mm = f64::from(front_m * 1000.0);
        let mut stats = FaceStats::default();
        let mut depths = Vec::new();
        for sample in samples {
            let bearing = bearing_deg(sample.angle_deg, forward_deg);
            if sector.contains(&bearing) {
                stats.total += 1;
                if sample.range_mm != 0 {
                    let depth = f64::from(sample.range_mm) * bearing.to_radians().cos();
                    depths.push(depth);
                    if (depth - expected_mm).abs() <= 20.0 {
                        stats.within_20mm += 1;
                    }
                }
            }
        }
        stats.valid = depths.len();
        if stats.valid > 0 {
            depths.sort_unstable_by(f64::total_cmp);
            let lo = depths[(stats.valid - 1) / 2];
            let hi = depths[stats.valid / 2];
            stats.median_mm = Some((lo + hi) / 2.0);
        }
        stats
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ld19::Frame;

    fn sample(angle_deg: f64, range_mm: u16) -> Sample {
        Sample {
            angle_deg,
            range_mm,
            confidence: 0,
        }
    }

    #[test]
    fn near_preview_excludes_intermittent_missing_and_far_returns() {
        let mut scans = vec![
            vec![
                sample(80.0, 30),
                sample(81.8, 35),
                sample(82.2, 40),
                sample(83.5, 60),
                sample(84.0, 10),
                sample(359.8, 45)
            ];
            10
        ];
        assert!(persistent_near(&scans[..9]).is_empty());
        scans[3].push(sample(82.5, 300));
        scans[4].push(sample(83.6, 0));
        scans[5].remove(4);
        assert_eq!(persistent_near(&scans), [80..82, 359..360]);
    }

    #[test]
    fn wraps_can_fall_inside_packets_and_gaps_stay_empty() {
        let angles = [35., 358., 2., 5., 201., 200., 359., 0., 350., 1., 2., 3.];
        let frame = Frame {
            samples: angles.map(|angle| sample(angle, 300)),
            offset: 0,
            speed_dps: 3600,
            timestamp_ms: 0,
        };
        let mut run = Recording {
            frames: vec![frame],
            ..Recording::default()
        };
        let turns = revolutions(&run);
        assert_eq!(turns.len(), 2);
        assert_eq!(turns[0], run.frames[0].samples[2..7]);
        assert_eq!(turns[1], run.frames[0].samples[7..9]);
        run.frames[0].samples[0].angle_deg = 0.0;
        assert_eq!(revolutions(&run)[0], run.frames[0].samples[..2]);
    }

    #[test]
    fn synthetic_turn_sees_both_faces_only_at_the_expected_heading() {
        let scan = simulate();
        assert_eq!(scan.len(), 501);
        assert_eq!(scan[0].angle_deg, 0.0);
        assert!(scan[500].angle_deg < 360.0);
        for (stats, depth) in compare(&scan, 270.0).into_iter().zip([300.0, 600.0]) {
            assert!((stats.median_mm.unwrap() - depth).abs() < 0.5);
            assert_eq!(stats.within_20mm, stats.total);
        }
        for stats in compare(&scan, 90.0) {
            assert!(stats.total > 0);
            assert_eq!(stats.valid, 0);
            assert_eq!(stats.median_mm, None);
        }
    }

    #[test]
    fn sectors_wrap_and_include_endpoints_without_trimming_outliers() {
        assert_eq!(bearing_deg(180.0, 0.0), -180.0);
        let samples = [
            sample(320.0, 0),
            sample(330.0, 1000),
            sample(330.0, 346),
            sample(355.0, 301),
            sample(0.0, 300),
            sample(5.0, 600),
            sample(20.0, 900),
        ];
        let [left, right] = compare(&samples, 0.0);
        assert_eq!((left.total, left.valid, left.within_20mm), (4, 3, 2));
        assert!((left.median_mm.unwrap() - 301.0 * 5_f64.to_radians().cos()).abs() < 1e-6);
        assert_eq!((right.total, right.valid, right.within_20mm), (2, 2, 1));
        let mean = (600.0 * 5_f64.to_radians().cos() + 900.0 * 20_f64.to_radians().cos()) / 2.0;
        assert!((right.median_mm.unwrap() - mean).abs() < 1e-6);
    }
}
