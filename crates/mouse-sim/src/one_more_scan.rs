//! One More Scan, a stationary gym with one ideal LiDAR ray per viewpoint.
//! The origin is the starting LiDAR position. Positive x points right and
//! positive y points toward the back wall. All distances are in metres.

use rapier2d::prelude::{Ray, RayCast, Segment, Vector};

const SCREEN_Y: f32 = 0.60;
const TARGET_Y: f32 = 1.20;
const WALL_Y: f32 = 1.80;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Station {
    Left,
    Start,
    Right,
}

impl Station {
    fn x(self) -> f32 {
        match self {
            Self::Left => -0.80,
            Self::Start => 0.0,
            Self::Right => 0.80,
        }
    }
}

/// The side of the centre line toward which the screen is offset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ScreenSide {
    Left,
    Right,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TargetState {
    Unknown,
    Occupied,
    Clear,
}

/// The only evidence available to the observer is its position and a range.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Observation {
    pub station: Station,
    pub range_m: f32,
}

impl Observation {
    /// A nearer return hides the target. Only a ray passing through it
    /// provides evidence that the target point is clear.
    pub fn target_state(self) -> TargetState {
        let delta = self.range_m - self.station.x().hypot(TARGET_Y);
        if !delta.is_finite() || delta < -1e-6 {
            TargetState::Unknown
        } else if delta > 1e-6 {
            TargetState::Clear
        } else {
            TargetState::Occupied
        }
    }
}

/// Cast a ray toward the centre of the removable panel, even when absent.
/// The screen is 80 cm wide. The back wall spans every possible ray.
pub fn scan(station: Station, screen: ScreenSide, panel_present: bool) -> Observation {
    let screen_x = match screen {
        ScreenSide::Left => -0.20,
        ScreenSide::Right => 0.20,
    };
    let origin = Vector::new(station.x(), 0.0);
    let target = Vector::new(0.0, TARGET_Y);
    let ray = Ray::new(origin, (target - origin).normalize());
    let horizontal = |x: f32, y: f32, width: f32| {
        Segment::new(
            Vector::new(x - width / 2.0, y),
            Vector::new(x + width / 2.0, y),
        )
    };
    let walls = [
        horizontal(screen_x, SCREEN_Y, 0.80),
        horizontal(0.0, WALL_Y, 2.00),
    ];
    let panel = panel_present.then(|| horizontal(0.0, TARGET_Y, 0.20));
    let range_m = walls
        .into_iter()
        .chain(panel)
        .filter_map(|surface| surface.cast_local_ray(&ray, f32::MAX, true))
        .min_by(f32::total_cmp)
        .expect("every ray aimed at the target intersects the back wall");
    Observation { station, range_m }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_missing_return_does_not_clear_the_target() {
        let missing = Observation {
            station: Station::Start,
            range_m: f32::INFINITY,
        };
        assert_eq!(missing.target_state(), TargetState::Unknown);
    }

    #[test]
    fn mirrored_layouts_reveal_the_target_from_opposite_sides() {
        for (screen, blocked, visible) in [
            (ScreenSide::Left, Station::Left, Station::Right),
            (ScreenSide::Right, Station::Right, Station::Left),
        ] {
            for (station, range) in [(Station::Start, 0.60), (blocked, 0.40_f32.hypot(0.60))] {
                let hidden = scan(station, screen, true);
                assert_eq!(hidden, scan(station, screen, false));
                assert_eq!(hidden.target_state(), TargetState::Unknown);
                assert!((hidden.range_m - range).abs() < 1e-6);
            }
            let panel = scan(visible, screen, true);
            assert_eq!(panel.target_state(), TargetState::Occupied);
            assert!((panel.range_m - 0.80_f32.hypot(1.20)).abs() < 1e-6);

            let wall = scan(visible, screen, false);
            assert_eq!(wall.target_state(), TargetState::Clear);
            assert!((wall.range_m - 1.20_f32.hypot(1.80)).abs() < 1e-6);
        }
    }
}
