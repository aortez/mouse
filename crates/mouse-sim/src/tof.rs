//! Fixed forward 8×8 depth sensor. Distances are millimetres, with +x right,
//! +y forward and +z up. Depth is axial, not the length of the slanted ray.

use serde::Serialize;

pub mod returns;

pub type Grid = [[u16; 8]; 8];
pub const ZONE_DEG: f64 = 7.5;

#[derive(Debug, Copy, Clone, PartialEq, Serialize, serde::Deserialize)]
pub struct Mount {
    /// On the scanner centreline, relative to the LD19 axis.
    pub forward_mm: f64,
    pub height_mm: f64,
    pub yaw_right_deg: f64,
    pub pitch_down_deg: f64,
    pub roll_right_down_deg: f64,
}

impl Mount {
    /// Measured position and provisional angles from the parked box and floor.
    pub const MOUSE: Self = Self {
        forward_mm: 40.,
        height_mm: 130.,
        yaw_right_deg: 5.2,
        pitch_down_deg: 5.9,
        roll_right_down_deg: -0.59,
    };

    /// Sanity bounds for a physical forward ToF mount relative to the LD19 axis.
    pub fn is_valid(self) -> bool {
        self.forward_mm.is_finite()
            && self.height_mm.is_finite()
            && self.yaw_right_deg.is_finite()
            && self.pitch_down_deg.is_finite()
            && self.roll_right_down_deg.is_finite()
            && (-200.0..=500.0).contains(&self.forward_mm)
            && (10.0..=500.0).contains(&self.height_mm)
            && (-45.0..=45.0).contains(&self.yaw_right_deg)
            && (-45.0..=60.0).contains(&self.pitch_down_deg)
            && (-45.0..=45.0).contains(&self.roll_right_down_deg)
    }

    /// Direction per mm of axial depth. Rows increase downward.
    pub fn ray(self, col: usize, row: usize) -> [f64; 3] {
        self.ray_at(col as f64, row as f64)
    }

    /// Fractional coordinates also cover the nominal zone edges at ±0.5.
    pub(crate) fn ray_at(self, col: f64, row: f64) -> [f64; 3] {
        let slope = |i: f64| ((i - 3.5) * ZONE_DEG).to_radians().tan();
        let (u, v) = (slope(col), slope(row));
        let (sr, cr) = self.roll_right_down_deg.to_radians().sin_cos();
        let (sp, cp) = self.pitch_down_deg.to_radians().sin_cos();
        let (sy, cy) = self.yaw_right_deg.to_radians().sin_cos();
        let (right, down) = (cr * u - sr * v, sr * u + cr * v);
        let forward = cp - sp * down;
        [
            cy * right + sy * forward,
            cy * forward - sy * right,
            -sp - cp * down,
        ]
    }

    /// Horizontal origin is the scanner axis, vertical origin is the floor.
    pub fn point(self, col: usize, row: usize, depth_mm: u16) -> Option<[f64; 3]> {
        if !(1..4000).contains(&depth_mm) {
            return None;
        }
        let [x, y, z] = self.ray(col, row).map(|v| v * f64::from(depth_mm));
        Some([x, self.forward_mm + y, self.height_mm + z])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parked_projection_has_the_measured_offset_and_grid_orientation() {
        let m = Mount::MOUSE;
        assert_eq!(m.point(0, 0, 4000), None);
        assert_eq!(m.point(0, 0, 0), None);
        let [x, y, z] = m.point(3, 5, 305).unwrap();
        assert!((x - 7.6).abs() < 0.2);
        assert!((y - 337.7).abs() < 0.2);
        assert!((z - 38.1).abs() < 0.2);
        assert!(m.ray(4, 5)[0] > m.ray(3, 5)[0]);
        assert!(m.ray(3, 6)[2] < m.ray(3, 5)[2]);
    }
}
