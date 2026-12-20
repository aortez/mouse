//! Two staggered cardboard boxes in the horizontal LiDAR scan plane.
//! The scanner is at the origin with +x right and +y forward.

use rapier2d::prelude::{Aabb, Ray, RayCast, Vector};

pub const WIDTH_M: f32 = 0.30;
pub const DEPTH_M: f32 = 0.13;
pub const HEIGHT_M: f32 = 0.60;
pub const LEFT_FRONT_M: f32 = 0.30;
pub const RIGHT_FRONT_M: f32 = 0.60;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    Left,
    Right,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hit {
    pub side: Side,
    pub range_m: f32,
}

/// Return the nearest box surface, before applying any sensor mask.
/// Bearings increase clockwise from forward. The centre ray meets both
/// closed edges, so the nearer left box wins.
pub fn cast(bearing_deg: f32) -> Option<Hit> {
    if !bearing_deg.is_finite() {
        return None;
    }
    let (x, y) = f64::from(bearing_deg % 360.0).to_radians().sin_cos();
    let ray = Ray::new(Vector::ZERO, Vector::new(x as f32, y as f32));
    // Round the outer edges outward by one float step so a corner bearing
    // rounded to f32 still hits. Keep the shared centre line exactly at zero.
    let width = WIDTH_M.next_up();
    let boxes = [
        (Side::Left, -width, LEFT_FRONT_M),
        (Side::Right, 0.0, RIGHT_FRONT_M),
    ];
    boxes
        .into_iter()
        .filter_map(|(side, left, front)| {
            let bounds = Aabb::new(
                Vector::new(left, front),
                Vector::new(left + width, front + DEPTH_M),
            );
            let range_m = bounds.cast_local_ray(&ray, f32::MAX, true)?;
            Some(Hit { side, range_m })
        })
        .min_by(|a, b| a.range_m.total_cmp(&b.range_m))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn check_hit(bearing: f32, side: Side, range: f32) {
        let hit = cast(bearing).unwrap_or_else(|| panic!("miss at {bearing}°"));
        assert_eq!(hit.side, side);
        assert!((hit.range_m - range).abs() < 1e-6);
    }

    #[test]
    fn bearings_select_the_expected_face_and_slant_range() {
        check_hit(-30.0, Side::Left, 0.30 / 30_f32.to_radians().cos());
        check_hit(20.0, Side::Right, 0.60 / 20_f32.to_radians().cos());
        check_hit(315.0, Side::Left, 0.30_f32.hypot(0.30));
        check_hit(
            0.5_f32.atan().to_degrees(),
            Side::Right,
            0.30_f32.hypot(0.60),
        );
    }

    #[test]
    fn centre_ray_hits_the_nearer_edge() {
        for bearing in [-360.0, 0.0, 360.0] {
            check_hit(bearing, Side::Left, 0.30);
        }
        check_hit(0.01, Side::Right, 0.60);
    }

    #[test]
    fn rays_outside_the_boxes_miss() {
        for bearing in [-45.01, 26.57, 90.0, 180.0, 270.0, f32::NAN] {
            assert_eq!(cast(bearing), None);
        }
    }
}
