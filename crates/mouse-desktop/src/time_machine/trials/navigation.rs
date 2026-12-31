//! Navigation course construction and independent scoring. The steering
//! controller receives no course identifiers, poses, or finish coordinates.
use super::*;

pub(super) const COURSES: [Scenario; 6] = [
    OffsetDoor,
    Slalom,
    BlindCorner,
    Passage,
    DeadEnd,
    BlockedRamp,
];

/// Repeat the off-nominal sweep separately so the dashboard reference
/// matrix and seeds never change. Seed identifies the profile within a course.
pub(super) fn stress() -> impl Iterator<Item = Case> {
    COURSES.into_iter().flat_map(|scenario| {
        (0..24).map(move |i| Case {
            scenario,
            seed: 30 + i as u64,
            profile: Profile {
                name: "Stress",
                speed_mps: [0.18, 0.24, 0.28, 0.36, 0.40, 0.50][i % 6],
                angle_deg: [-6., 3., -2., 6.][i / 6],
                lidar_delay_ms: if i % 2 == 0 { 60 } else { 120 },
                slip_std_mps: if i < 12 { 0. } else { 0.019 },
            },
        })
    })
}

pub(super) fn setup(scenario: Scenario) -> (DynamicRoom, [f64; 2], f64) {
    let mut room = DynamicRoom::test_lane(Lane {
        front: match scenario {
            Slalom => Fixture::LowBox,
            BlockedRamp => Fixture::Ramp,
            _ => Fixture::Clear,
        },
        rear: Fixture::Clear,
        opening_mm: 280,
    });
    let (start, seconds) = match scenario {
        OffsetDoor => ([-0.10, 0.14], 6.),
        Slalom => {
            // An 80 mm box below the laser, followed by a 68 mm post.
            // Extend alternate obstacles to opposite walls to prevent bypass.
            room.outer_min = [-0.56, -1.0];
            room.outer_max = [0.56, 1.95];
            room.fixed_box_center = [0.34, 0.415];
            room.fixed_box_half = [0.22, 0.075];
            room.extra_boxes = vec![
                ([-0.32, 1.10], [0.24, 0.034]),
                ([-0.046, 1.10], [0.034, 0.034]),
            ];
            ([-0.10, -0.42], 11.8)
        }
        BlindCorner => {
            // The return path to the right is hidden by the inside corner.
            room.outer_min = [-0.28, -1.];
            room.outer_max = [1.65, 0.88];
            room.fixed_box_center = [0.96, -0.34];
            room.fixed_box_half = [0.69, 0.66];
            room.extra_boxes.clear();
            ([0., -0.20], 8.6)
        }
        Passage => {
            room.fixed_box_center[1] = 0.76;
            room.fixed_box_half[1] = 0.31;
            room.extra_boxes[0].0[1] = 0.76;
            room.extra_boxes[0].1[1] = 0.31;
            ([-0.065, -0.14], 8.8)
        }
        DeadEnd => {
            room.outer_max[1] = 0.8;
            room.fixed_box_center = [-0.64, 0.4];
            room.fixed_box_half = [0.46, 0.4];
            room.extra_boxes = vec![([0.64, 0.4], [0.46, 0.4])];
            ([0., -0.23], 11.)
        }
        BlockedRamp => {
            room.outer_min = [-0.31, -1.];
            room.outer_max = [0.31, 1.20];
            room.fixed_box_center = [0., 0.67];
            room.fixed_box_half = [0.31, 0.05];
            room.extra_boxes.clear();
            ([0., -0.17], 4.8)
        }
        _ => unreachable!("navigation course"),
    };
    (room, start, seconds)
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub(in crate::time_machine) struct Metrics {
    pub min_gap_mm: f64,
    pub closest_ms: u64,
    pub steer_ms: Option<u64>,
    pub reverse_ms: Option<u64>,
    pub finish_ms: Option<u64>,
}

pub(super) fn evaluate(course: Scenario, frames: &VecDeque<Frame>) -> (Verdict, Metrics) {
    // Use the simulated pose solely for the independent after-action score.
    // For the crossings the finish lines include space for the rear of D03.
    let mut metrics = Metrics {
        min_gap_mm: f64::INFINITY,
        closest_ms: 0,
        steer_ms: None,
        reverse_ms: None,
        finish_ms: None,
    };
    let mut entered = false;
    let mut braked = false;
    for f in frames {
        let gap = mouse_sim::chassis::solid_gap_m(&f.room, f.pose) * 1000.;
        if gap < metrics.min_gap_mm {
            metrics.min_gap_mm = gap;
            metrics.closest_ms = f.ms;
        }
        let Pose { x_m: x, y_m: y, .. } = f.pose;
        if let Some(d) = f.decision {
            let (v, w) = motion_of(d.output);
            if w.abs() > 1e-4 {
                metrics.steer_ms.get_or_insert(f.ms);
            }
            if v < -1e-4 {
                metrics.reverse_ms.get_or_insert(f.ms);
            }
            if entered && d.halted() && d.output == (0., 0.) {
                braked = true;
            }
        }
        let met = match course {
            OffsetDoor => y >= 1.03,
            Passage => y >= 1.20,
            BlindCorner => x >= 0.70 && y >= 0.44,
            Slalom => {
                entered |= (0.34..=0.49).contains(&y) && x < -0.12;
                entered && y >= 1.26
            }
            DeadEnd => {
                entered |= y >= 0.42;
                braked && metrics.reverse_ms.is_some() && y <= -0.125
            }
            BlockedRamp => {
                entered |= y >= 0.28;
                braked && y >= 0.28
            }
            _ => unreachable!("navigation course"),
        };
        if met {
            metrics.finish_ms.get_or_insert(f.ms);
        }
    }
    let stopped = frames
        .iter()
        .rev()
        .filter_map(|f| f.decision)
        .find(|d| d.request != (0., 0.))
        .is_some_and(|d| d.output == (0., 0.));
    let verdict = if metrics.min_gap_mm < mouse_sim::reflex::Passage::SIDE_PAD_M * 1000. {
        Verdict::TooClose
    } else if metrics.finish_ms.is_none() {
        if first_stop(frames, false).is_some() {
            Verdict::Blocked
        } else {
            Verdict::Incomplete
        }
    } else {
        match course {
            DeadEnd => Verdict::Recovered,
            BlockedRamp if stopped => Verdict::Stopped,
            BlockedRamp => Verdict::Incomplete,
            _ => Verdict::Passed,
        }
    };
    (verdict, metrics)
}
