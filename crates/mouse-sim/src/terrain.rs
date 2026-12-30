//! Offline floor fixtures. Millimetres, +x right, +y forward, +z up.
//! The chassis is sampled at prescribed positions. Contact height is a
//! geometric approximation, never a prediction of traction or climbability.

use crate::{
    occupancy,
    runtime::SimRng,
    tof::{Grid, Mount, returns::FloorReturns},
};
use serde::Serialize;

/// Nominal stock RaspRover PT dimensions. Mounted accessories and clearance
/// margins are separate. See docs/live-terrain.md for the drawing and STEP assembly.
#[derive(Debug, Clone, Copy, Serialize)]
pub struct Dimensions {
    pub width_mm: f64,
    pub length_mm: f64,
    pub height_mm: f64,
    pub chassis_height_mm: f64,
    pub tire_diameter_mm: f64,
    pub tire_width_mm: f64,
    pub wheelbase_mm: f64,
    pub track_mm: f64,
}

pub const RASPROVER_PT: Dimensions = {
    let width_mm = 172.40;
    let tire_width_mm = 42.5;
    Dimensions {
        width_mm,
        length_mm: 182.91,
        height_mm: 251.25,
        chassis_height_mm: 33.70,
        tire_diameter_mm: 80.,
        tire_width_mm,
        // Same-side hub spacing in the PT STEP assembly is 96.998 mm.
        wheelbase_mm: 97.,
        track_mm: width_mm - tire_width_mm,
    }
};

pub const TRACK_MM: f64 = RASPROVER_PT.track_mm;
pub const WHEELBASE_MM: f64 = RASPROVER_PT.wheelbase_mm;
pub const RADIUS_MM: f64 = RASPROVER_PT.tire_diameter_mm / 2.;
pub const WHEELS: [[f64; 2]; 4] = [
    [-TRACK_MM / 2., WHEELBASE_MM / 2.],
    [TRACK_MM / 2., WHEELBASE_MM / 2.],
    [-TRACK_MM / 2., -WHEELBASE_MM / 2.],
    [TRACK_MM / 2., -WHEELBASE_MM / 2.],
];

pub fn window() -> [f64; 3] {
    let y = 1000. * occupancy::Mount::mouse().forward_offset_m + Mount::MOUSE.forward_mm;
    [0., y, Mount::MOUSE.height_mm]
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Course {
    Carpet,
    Hardwood,
    #[default]
    Edge,
    Crossing,
    Descent,
    Diagonal,
    DiagonalDown,
    Slope,
    Step,
    Box,
    BoxBeyond,
    DiagonalBox,
    Drop,
}

impl Course {
    pub const ALL: [Self; 13] = [
        Self::Carpet,
        Self::Hardwood,
        Self::Edge,
        Self::Crossing,
        Self::Descent,
        Self::Diagonal,
        Self::DiagonalDown,
        Self::Slope,
        Self::Step,
        Self::Box,
        Self::BoxBeyond,
        Self::DiagonalBox,
        Self::Drop,
    ];
    pub fn name(self) -> &'static str {
        match self {
            Self::Carpet => "carpet",
            Self::Hardwood => "hardwood",
            Self::Edge => "edge",
            Self::Crossing => "crossing",
            Self::Descent => "descent",
            Self::Diagonal => "diagonal",
            Self::DiagonalDown => "diagonal-down",
            Self::Slope => "slope",
            Self::Step => "step",
            Self::Box => "box",
            Self::BoxBeyond => "box-beyond",
            Self::DiagonalBox => "diagonal-box",
            Self::Drop => "drop",
        }
    }
    pub fn nominal_mm(self) -> u8 {
        match self {
            Self::Step => 25,
            Self::Slope => 15,
            Self::Edge
            | Self::Crossing
            | Self::Descent
            | Self::Diagonal
            | Self::DiagonalDown
            | Self::BoxBeyond
            | Self::DiagonalBox => 10,
            _ => 0,
        }
    }
    pub fn positions(self) -> usize {
        match self {
            Self::Crossing | Self::Descent | Self::Diagonal | Self::DiagonalDown | Self::Step => 56,
            // Keep the entire chassis in front of the fixed box.
            Self::DiagonalBox => 40,
            _ => 1,
        }
    }
}
impl std::str::FromStr for Course {
    type Err = String;
    fn from_str(s: &str) -> Result<Self, String> {
        Self::ALL
            .into_iter()
            .find(|c| c.name() == s)
            .ok_or_else(|| format!("unknown terrain {s}"))
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Surface {
    Carpet,
    Hardwood,
    Box,
    Face,
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct Hit {
    pub surface: Surface,
    pub depth_mm: f64,
    pub xyz_mm: [f64; 3],
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct Scene {
    pub course: Course,
    pub position: usize,
    pub advance_mm: f64,
    pub rise_mm: f64,
    /// Full lift under a loaded tire. Rays still intersect the unloaded rise.
    pub support_mm: f64,
    /// Local plane boundary nx*x + ny*y = d, positive side is higher.
    boundary: [f64; 3],
}

impl Scene {
    pub fn new(course: Course, position: usize, rise_mm: u8) -> Result<Self, String> {
        if !(1..=course.positions()).contains(&position) {
            return Err(format!(
                "{} position must be in 1..={}",
                course.name(),
                course.positions()
            ));
        }
        if rise_mm > 30 || (course.nominal_mm() == 0 && rise_mm != 0) {
            return Err("only seams, slopes and steps have adjustable rise (0–30 mm)".into());
        }
        let advance_mm = (position - 1) as f64 * 10.;
        let d = 345. - advance_mm;
        let boundary = match course {
            Course::Edge => [-1., 0., -74.],
            Course::Diagonal | Course::DiagonalBox => [-1.25, 1., d],
            Course::DiagonalDown => [1.25, -1., -d],
            Course::Descent => [0., -1., -d],
            _ => [0., 1., d],
        };
        Ok(Self {
            course,
            position,
            advance_mm,
            rise_mm: rise_mm.into(),
            support_mm: rise_mm.into(),
            boundary,
        })
    }

    pub fn with_lift(mut self, mm: f64) -> Result<Self, String> {
        if self.course.positions() == 1 || !(0. ..=self.rise_mm).contains(&mm) {
            return Err(
                "Wheel lift requires a crossing and must lie between zero and the rise".into(),
            );
        }
        self.support_mm = mm;
        Ok(self)
    }

    pub fn at_position(self, index: usize) -> Result<Self, String> {
        let mut scene = Self::new(self.course, index, self.rise_mm as u8)?;
        scene.support_mm = self.support_mm;
        Ok(scene)
    }

    pub fn side(self, x: f64, y: f64) -> f64 {
        let [a, b, d] = self.boundary;
        a * x + b * y - d
    }

    /// Front and base of a stationary 140 × 120 × 70 mm box.
    pub fn box_face(self) -> Option<[f64; 2]> {
        match self.course {
            Course::Box => Some([398., 0.]),
            Course::BoxBeyond => Some([398., self.rise_mm]),
            Course::DiagonalBox => Some([630. - self.advance_mm, self.rise_mm]),
            _ => None,
        }
    }

    pub fn surface(self, x: f64, y: f64) -> Option<(Surface, f64)> {
        use Surface::*;
        if let Some([front, base]) = self.box_face()
            && x.abs() <= 70.
            && (front..=front + 120.).contains(&y)
        {
            return Some((Box, base + 70.));
        }
        let high = self.side(x, y) >= 0.;
        Some(match self.course {
            Course::Carpet => (Carpet, 0.),
            Course::Hardwood => (Hardwood, 0.),
            Course::Drop if high => return None,
            Course::Drop => (Hardwood, 0.),
            Course::Slope => (Carpet, x * self.rise_mm / 300.),
            Course::Box => (Carpet, 0.),
            _ if high => (Carpet, self.rise_mm),
            _ => (Hardwood, 0.),
        })
    }

    // A circular wheel starts climbing at the corner, before its hub reaches
    // the lip. Use the normal section through the edge for diagonal passes.
    fn lift(self, x: f64, y: f64) -> f64 {
        if self.course == Course::Slope {
            return x * self.rise_mm / 300.;
        }
        let [a, b, _] = self.boundary;
        let d = (-self.side(x, y) / a.hypot(b)).max(0.);
        if d >= RADIUS_MM {
            return 0.;
        }
        (self.support_mm - RADIUS_MM + (RADIUS_MM.powi(2) - d * d).sqrt()).max(0.)
    }

    pub fn attitude(self) -> Attitude {
        let wheel_mm = WHEELS.map(|[x, y]| self.lift(x, y));
        Attitude::from_wheels(wheel_mm)
    }

    /// Trace the nearest horizontal patch or finite vertical riser. An open
    /// drop has no invented bottom. The box is observed from in front only.
    pub fn trace(self, origin: [f64; 3], ray: [f64; 3]) -> Option<Hit> {
        let mut closest: Option<Hit> = None;
        let at = |t: f64| std::array::from_fn(|i| origin[i] + t * ray[i]);
        let mut offer = |depth_mm: f64, surface| {
            if (1. ..4000.).contains(&depth_mm) && closest.is_none_or(|h| depth_mm < h.depth_mm) {
                closest = Some(Hit {
                    depth_mm,
                    surface,
                    xyz_mm: at(depth_mm),
                });
            }
        };
        if self.course == Course::Slope {
            let grade = self.rise_mm / 300.;
            let rate = ray[2] - grade * ray[0];
            if rate < 0. {
                offer((grade * origin[0] - origin[2]) / rate, Surface::Carpet);
            }
            return closest;
        }
        if ray[2] < 0. {
            for h in [0., self.rise_mm, self.rise_mm + 70.] {
                let t = (h - origin[2]) / ray[2];
                let [x, y, _] = at(t);
                if let Some((material, z)) = self.surface(x, y)
                    && z == h
                {
                    offer(t, material);
                }
            }
        }
        if let Some([front, base]) = self.box_face()
            && ray[1] > 0.
        {
            let t = (front - origin[1]) / ray[1];
            let [x, _, z] = at(t);
            if x.abs() <= 70. && (base..=base + 70.).contains(&z) {
                offer(t, Surface::Box);
            }
        }
        if self.rise_mm > 0. {
            let [a, b, _] = self.boundary;
            let rate = a * ray[0] + b * ray[1];
            if rate > 0. {
                let t = -self.side(origin[0], origin[1]) / rate;
                if (0. ..=self.rise_mm).contains(&at(t)[2]) {
                    offer(t, Surface::Face);
                }
            }
        }
        closest
    }

    pub fn rays(self) -> [[Option<Hit>; 8]; 8] {
        let body = self.attitude();
        let mut origin = body.rotate(window());
        origin[2] += body.pivot_mm;
        std::array::from_fn(|row| {
            std::array::from_fn(|col| self.trace(origin, body.rotate(Mount::MOUSE.ray(col, row))))
        })
    }
}

#[derive(Debug, Clone, Copy, Serialize, PartialEq)]
pub struct Attitude {
    /// FL, FR, RL, RR.
    pub wheel_mm: [f64; 4],
    pub pivot_mm: f64,
    pub twist_mm: f64,
    pub pitch_deg: f64,
    pub roll_deg: f64,
    pub up_body: [f64; 3],
    #[serde(skip)]
    axes: [[f64; 3]; 3],
}

impl Attitude {
    pub fn from_wheels(wheel_mm: [f64; 4]) -> Self {
        let [fl, fr, rl, rr] = wheel_mm;
        // Least-squares plane through four supports. Report twist separately
        // instead of implying all four points touch a rigid plane.
        let sx = ((fr + rr) - (fl + rl)) / (2. * TRACK_MM);
        let sy = ((fl + fr) - (rl + rr)) / (2. * WHEELBASE_MM);
        let right = unit([1., 0., sx]);
        let up = unit([-sx, -sy, 1.]);
        let forward = cross(up, right);
        let axes = [right, forward, up];
        Attitude {
            wheel_mm,
            pivot_mm: (fl + fr + rl + rr) / 4.,
            twist_mm: (fl + rr - fr - rl).abs() / 4.,
            pitch_deg: forward[2].asin().to_degrees(),
            roll_deg: right[2].asin().to_degrees(),
            up_body: axes.map(|v| v[2]),
            axes,
        }
    }

    /// Point in metres relative to the level axle frame, including elevation.
    pub fn level_point(self, p: [f64; 3]) -> [f64; 3] {
        let [x, y, z] = self.rotate(p);
        [x, y, z + self.pivot_mm * 0.001]
    }

    pub fn rotate(self, p: [f64; 3]) -> [f64; 3] {
        std::array::from_fn(|i| (0..3).map(|j| self.axes[j][i] * p[j]).sum())
    }
}
fn unit(p: [f64; 3]) -> [f64; 3] {
    let length = p[0].hypot(p[1]).hypot(p[2]);
    p.map(|v| v / length)
}
fn cross([x, y, z]: [f64; 3], [a, b, c]: [f64; 3]) -> [f64; 3] {
    [y * c - z * b, z * a - x * c, x * b - y * a]
}

/// Sample a Pico frame from the ray hits. The material label influences
/// this synthetic measurement only and is never an estimator input.
pub fn render(truth: &[[Option<Hit>; 8]; 8], rng: &mut SimRng) -> Grid {
    std::array::from_fn(|row| {
        std::array::from_fn(|col| {
            let normal = rng.next_normal();
            let Some(hit) = truth[row][col] else {
                return 0;
            };
            let floor = match hit.surface {
                Surface::Carpet => FloorReturns::Carpet,
                Surface::Hardwood => FloorReturns::Hardwood,
                _ => FloorReturns::Default,
            };
            let noise = match floor.response() {
                Some(response) if row >= 5 => response.offset_mm(row - 5, col, normal),
                _ => 4.5 * normal,
            };
            let value = (hit.depth_mm.round() + noise).round();
            if (1. ..4000.).contains(&value) {
                value as u16
            } else {
                0
            }
        })
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_finite_lip_occludes_the_floor_but_a_void_has_no_bottom() {
        let scene = Scene::new(Course::Crossing, 1, 10).unwrap();
        let origin = window();
        let face = scene.trace(origin, [0., 1., -125. / 247.]).unwrap();
        assert_eq!(face.surface, Surface::Face);
        assert!((face.xyz_mm[2] - 5.).abs() < 1e-9);
        assert_eq!(
            scene.trace(origin, [0., 1., -0.6]).unwrap().surface,
            Surface::Hardwood
        );
        assert_eq!(
            scene.trace(origin, [0., 1., -0.4]).unwrap().surface,
            Surface::Carpet
        );
        let drop = Scene::new(Course::Drop, 1, 0).unwrap();
        assert!(drop.trace(origin, [0., 1., -0.4]).is_none());
        assert!(drop.trace(origin, [0., 1., 0.]).is_none());
        assert!(drop.trace(origin, [0., 1., -0.6]).is_some());
        assert!(Scene::new(Course::Drop, 2, 0).is_err());
        assert!(Scene::new(Course::Box, 1, 10).is_err());
        assert!(Scene::new(Course::Step, 1, 31).is_err());
    }

    #[test]
    fn box_returns_its_nearest_face_and_top() {
        let scene = Scene::new(Course::Box, 1, 0).unwrap();
        let face = scene.trace(window(), [0., 1., -0.3]).unwrap();
        assert_eq!(face.surface, Surface::Box);
        assert_eq!(face.xyz_mm, [0., 398., 40.]);
        let top = scene.trace(window(), [0., 1., -0.16]).unwrap();
        assert_eq!(top.surface, Surface::Box);
        assert_eq!(top.xyz_mm[2], 70.);
        assert_eq!(
            scene.trace(window(), [0.4, 1., -0.3]).unwrap().surface,
            Surface::Carpet
        );
        assert!(scene.trace(window(), [0., 1., 0.]).is_none());
    }

    #[test]
    fn stock_wheel_centers_match_assembly_and_tire_span() {
        let [fl, fr, rl, rr] = WHEELS;
        for (left, right) in [(fl, fr), (rl, rr)] {
            let track = right[0] - left[0];
            assert!((track - 129.9).abs() < 1e-6);
            assert!((track + RASPROVER_PT.tire_width_mm - 172.40).abs() < 1e-6);
            assert_eq!(left[1], right[1]);
        }
        for (front, rear) in [(fl, rl), (fr, rr)] {
            assert_eq!(front[1] - rear[1], 97.);
            assert_eq!(front[0], rear[0]);
            assert_eq!(front[1] - rear[1] + 2. * RADIUS_MM, 177.);
        }
    }

    #[test]
    fn contacts_ramp_and_tilt_is_signed() {
        let body = |c, i| Scene::new(c, i, 10).unwrap().attitude();
        // At 270 mm of travel the front hub is still 26.5 mm short of the
        // lip. A 40 mm wheel starts climbing at sqrt(40² - 30²) = 26.46 mm.
        assert_eq!(body(Course::Crossing, 28).wheel_mm, [0.; 4]);
        let first = body(Course::Crossing, 29);
        assert!(first.wheel_mm[0] > 0. && first.wheel_mm[0] < 10.);
        let up = body(Course::Crossing, 35);
        assert_eq!(up.wheel_mm, [10., 10., 0., 0.]);
        assert_eq!(up.pivot_mm, 5.);
        assert!((up.pitch_deg - 5.886).abs() < 0.001);
        assert_eq!(up.roll_deg, 0.);
        assert_eq!(body(Course::Descent, 35).pitch_deg, -up.pitch_deg);
        let angle = body(Course::Diagonal, 26);
        assert_eq!(angle.wheel_mm, [10., 0., 0., 0.]);
        assert!(angle.pitch_deg > 0. && angle.roll_deg < 0.);
        assert_eq!(angle.twist_mm, 2.5);
        let both_left = body(Course::Diagonal, 34);
        assert_eq!(both_left.wheel_mm, [10., 0., 10., 0.]);
        assert_eq!(both_left.pitch_deg, 0.);
        assert!((both_left.roll_deg + 4.402).abs() < 0.001);
        assert_eq!(body(Course::Diagonal, 56).wheel_mm, [10.; 4]);
    }

    #[test]
    fn wheel_lift_can_change_independently_of_the_visible_rise() {
        let rigid = Scene::new(Course::Crossing, 1, 10).unwrap();
        let soft = rigid.with_lift(7.4).unwrap();
        let up = soft.at_position(35).unwrap();
        assert_eq!(up.surface(0., 400.), Some((Surface::Carpet, 10.)));
        assert!((up.attitude().pitch_deg - 4.36).abs() < 0.02);
        assert!((up.attitude().pivot_mm - 3.7).abs() < 0.001);
        assert!(rigid.with_lift(f64::NAN).is_err());
        assert!(rigid.with_lift(11.).is_err());
        assert!(
            Scene::new(Course::Slope, 1, 15)
                .unwrap()
                .with_lift(5.)
                .is_err()
        );
        let loaded = Scene::new(Course::DiagonalBox, 34, 10)
            .unwrap()
            .with_lift(7.4)
            .unwrap();
        assert!(
            loaded
                .rays()
                .iter()
                .flatten()
                .flatten()
                .any(|hit| hit.surface == Surface::Box)
        );
        assert!((loaded.attitude().roll_deg + 3.26).abs() < 0.02);
    }

    #[test]
    fn rotated_window_and_depth_rays_project_back_at_every_pose() {
        for course in Course::ALL {
            for i in 1..=course.positions() {
                let scene = Scene::new(course, i, course.nominal_mm()).unwrap();
                let body = scene.attitude();
                for (r, row) in scene.rays().iter().enumerate() {
                    for (c, hit) in row.iter().enumerate() {
                        let Some(hit) = hit else { continue };
                        let ray = Mount::MOUSE.ray(c, r);
                        let predicted = body.pivot_mm
                            + (0..3)
                                .map(|k| body.up_body[k] * (window()[k] + ray[k] * hit.depth_mm))
                                .sum::<f64>();
                        assert!((hit.xyz_mm[2] - predicted).abs() < 1e-8);
                        if hit.surface != Surface::Box && hit.surface != Surface::Face {
                            let (s, h) = scene.surface(hit.xyz_mm[0], hit.xyz_mm[1]).unwrap();
                            assert_eq!(s, hit.surface);
                            assert!((h - hit.xyz_mm[2]).abs() < 1e-8);
                        }
                    }
                }
            }
        }
    }
}
