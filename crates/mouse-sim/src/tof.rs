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

    /// Sanity bounds for either a forward-facing or rear-facing ToF mount.
    pub fn is_valid_any_direction(self) -> bool {
        self.forward_mm.is_finite()
            && self.height_mm.is_finite()
            && self.yaw_right_deg.is_finite()
            && self.pitch_down_deg.is_finite()
            && self.roll_right_down_deg.is_finite()
            && (-300.0..=500.0).contains(&self.forward_mm)
            && (10.0..=500.0).contains(&self.height_mm)
            && (-180.0..=180.0).contains(&self.yaw_right_deg)
            && (-45.0..=60.0).contains(&self.pitch_down_deg)
            && (-45.0..=45.0).contains(&self.roll_right_down_deg)
    }

    /// Sanity bounds for a rear-facing ToF mount (aft of the scanner, aimed within ±45° of straight aft).
    pub fn is_valid_rear(self) -> bool {
        self.is_valid_any_direction() && self.forward_mm <= 0.0 && self.yaw_right_deg.abs() >= 135.0
    }

    /// True when this mount faces aft (`|yaw_right_deg| > 90°`).
    pub fn is_rear_facing(self) -> bool {
        self.yaw_right_deg.abs() > 90.0
    }

    /// Rotate an 8×8 grid 180° in-plane so upside-down sensors (USB-C up) obey the
    /// canonical `DepthFrame` convention (row 0 = top, row 7 = bottom, col 0 = sensor-left).
    pub fn rotate_grid_180(grid: Grid) -> Grid {
        std::array::from_fn(|r| std::array::from_fn(|c| grid[7 - r][7 - c]))
    }

    /// Direction per mm of axial depth. Rows increase downward.
    pub fn ray(self, col: usize, row: usize) -> [f64; 3] {
        self.ray_at(col as f64, row as f64)
    }

    /// Fractional coordinates also cover the nominal zone edges at ±0.5.
    pub fn ray_at(self, col: f64, row: f64) -> [f64; 3] {
        ray_direction(
            (col - 3.5) * ZONE_DEG,
            (row - 3.5) * ZONE_DEG,
            self.yaw_right_deg,
            self.pitch_down_deg,
            self.roll_right_down_deg,
        )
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

/// Body direction per unit of axial depth for a ray through a tilted
/// optical plane. The horizontal and vertical angles are measured from the lens axis.
pub fn ray_direction(
    right_deg: f64,
    down_deg: f64,
    yaw_right_deg: f64,
    pitch_down_deg: f64,
    roll_right_down_deg: f64,
) -> [f64; 3] {
    let (u, v) = (right_deg.to_radians().tan(), down_deg.to_radians().tan());
    let (sr, cr) = roll_right_down_deg.to_radians().sin_cos();
    let (sp, cp) = pitch_down_deg.to_radians().sin_cos();
    let (sy, cy) = yaw_right_deg.to_radians().sin_cos();
    let (right, down) = (cr * u - sr * v, sr * u + cr * v);
    let forward = cp - sp * down;
    [
        cy * right + sy * forward,
        cy * forward - sy * right,
        -sp - cp * down,
    ]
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

    #[test]
    fn rear_mount_projects_aft_and_rotates_grid_180() {
        let rear = Mount {
            forward_mm: -104.2,
            height_mm: 109.0,
            yaw_right_deg: 180.0,
            pitch_down_deg: 15.0,
            roll_right_down_deg: 0.0,
        };
        assert!(!rear.is_valid(), "forward-only validator rejects rear yaw");
        assert!(rear.is_valid_any_direction());
        assert!(rear.is_valid_rear());
        assert!(rear.is_rear_facing());

        // Facing aft: y points negative, row 7 points steeper down than row 0,
        // col 0 is sensor-left (chassis +X right), col 7 is sensor-right (chassis -X left).
        let r_bot_left = rear.ray(0, 7);
        let r_bot_right = rear.ray(7, 7);
        assert!(r_bot_left[1] < -0.5 && r_bot_right[1] < -0.5);
        assert!(r_bot_left[0] > 0.2 && r_bot_right[0] < -0.2);
        assert!(r_bot_left[2] < rear.ray(0, 0)[2]);

        // Measured flat-floor return (~153 mm on upright row 7) lands near z = 0 behind Mouse.
        let [_, y, z] = rear.point(3, 7, 150).unwrap();
        assert!(y < -200.0, "expected point behind rear window, got y={y}");
        assert!(z.abs() < 6.0, "expected floor near z=0, got z={z}");

        let mut raw = [[0u16; 8]; 8];
        raw[0][0] = 48;
        raw[7][5] = 777;
        let rot = Mount::rotate_grid_180(raw);
        assert_eq!(rot[7][7], 48);
        assert_eq!(rot[0][2], 777);
    }
}
