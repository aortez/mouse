//! Rectified pinhole camera on a level rover. Angles in degrees, distances in metres.
//! A pixel identifies a ray. Only an observed floor contact supplies the depth.
use super::{MapPose, Point};
use serde::Serialize;

#[derive(Clone, Copy, Debug)]
pub struct CameraFrame {
    pub width: u32,
    pub height: u32,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub height_m: f64,
    pub rover: MapPose,
    /// Optical centre on the floor, with the panned heading at exposure.
    pub camera: MapPose,
    /// Positive up. No roll, lens distortion or floor slope.
    pub tilt_deg: f64,
}

#[derive(Debug, Serialize)]
pub struct GroundHit {
    #[serde(flatten)]
    pub position: Point,
    pub dx_m: f64,
    pub dy_m: f64,
    pub range_m: f64,
    pub bearing_deg: f64,
    /// Maximum displacement at the four corners of a +/-4 px picking window.
    /// Does not include calibration, pose, floor or object model errors.
    pub sensitivity_4px_m: f64,
}

#[derive(Debug, Serialize)]
pub struct SquareEstimate {
    pub center: Point,
    pub side_m: f64,
    pub radius_m: f64,
}

impl CameraFrame {
    fn valid(self) -> bool {
        self.width > 0
            && self.height > 0
            && self.rover.position.finite()
            && self.camera.position.finite()
            && [self.fx, self.fy, self.height_m]
                .iter()
                .all(|n| n.is_finite() && *n > 0.)
            && [
                self.cx,
                self.cy,
                self.tilt_deg,
                self.rover.heading_deg,
                self.camera.heading_deg,
            ]
            .iter()
            .all(|n| n.is_finite())
            && self.tilt_deg.abs() < 90.
    }

    fn optical(self, point: Point, elevation_m: f64) -> (f64, f64, f64) {
        let (forward, right) = self.camera.local(point);
        let down = self.height_m - elevation_m;
        let (s, c) = self.tilt_deg.to_radians().sin_cos();
        (right, forward * s + down * c, forward * c - down * s)
    }

    fn pixel(self, (r, v, d): (f64, f64, f64)) -> (f64, f64) {
        (self.cx + self.fx * r / d, self.cy + self.fy * v / d)
    }

    /// Return unclipped pixels and depth. The image origin is the top left.
    pub fn project(self, point: Point, elevation_m: f64) -> Option<(f64, f64, f64)> {
        let p = self.optical(point, elevation_m);
        if !self.valid() || p.2 <= 1e-6 {
            return None;
        }
        let (x, y) = self.pixel(p);
        (x.is_finite() && y.is_finite() && p.2.is_finite()).then_some((x, y, p.2))
    }

    /// Clip a face against the near plane before perspective division. Walls
    /// often extend behind the camera even when their centre is visible.
    pub fn project_face(self, vertices: &[(Point, f64)]) -> Vec<(f32, f32)> {
        const NEAR: f64 = 0.02;
        if vertices.len() < 3 || !self.valid() {
            return vec![];
        }
        let mut out = Vec::with_capacity(vertices.len() + 1);
        let (p, z) = vertices[vertices.len() - 1];
        let mut a = self.optical(p, z);
        for &(p, z) in vertices {
            let b = self.optical(p, z);
            if (a.2 >= NEAR) != (b.2 >= NEAR) {
                let t = (NEAR - a.2) / (b.2 - a.2);
                let (x, y) = self.pixel((a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1), NEAR));
                out.push((x as f32, y as f32));
            }
            if b.2 >= NEAR {
                let (x, y) = self.pixel(b);
                out.push((x as f32, y as f32));
            }
            a = b;
        }
        out
    }

    fn intersect(self, x: f64, y: f64) -> Result<Point, &'static str> {
        let (s, c) = self.tilt_deg.to_radians().sin_cos();
        let u = (x - self.cx) / self.fx;
        let v = (y - self.cy) / self.fy;
        let down = v * c - s;
        if down <= 0. {
            return Err("at_or_above_horizon");
        }
        let d = self.height_m / down;
        let p = self.camera.world(d * (c + v * s), d * u);
        if !p.finite() || p.distance(self.camera.position) > 4. {
            return Err("floor_too_distant");
        }
        Ok(p)
    }

    pub fn floor_hit(self, x: f64, y: f64) -> Result<GroundHit, &'static str> {
        if !self.valid() {
            return Err("invalid_calibration");
        }
        if !(0.0..self.width as f64).contains(&x) || !(0.0..self.height as f64).contains(&y) {
            return Err("pixel_out_of_bounds");
        }
        let position = self.intersect(x, y)?;
        let mut sensitivity: f64 = 0.;
        for u in [x - 4., x + 4.] {
            for v in [y - 4., y + 4.] {
                sensitivity = sensitivity.max(position.distance(self.intersect(u, v)?));
            }
        }
        if sensitivity > 0.25 {
            return Err("unstable_floor_intersection");
        }
        let (dx_m, dy_m) = self.rover.local(position);
        Ok(GroundHit {
            position,
            dx_m,
            dy_m,
            range_m: dx_m.hypot(dy_m),
            bearing_deg: dy_m.atan2(dx_m).to_degrees(),
            sensitivity_4px_m: sensitivity,
        })
    }

    /// Two ends of ONE complete visible bottom edge, assuming a square
    /// extending away from the camera. Reversing the clicks has no effect.
    pub fn square(self, a: &GroundHit, b: &GroundHit) -> Result<SquareEstimate, &'static str> {
        let (p, q) = (a.position, b.position);
        let side_m = p.distance(q);
        let margin = a.sensitivity_4px_m + b.sensitivity_4px_m;
        if !self.valid()
            || !margin.is_finite()
            || !(0.04..=0.65).contains(&side_m)
            || margin >= side_m / 2.
        {
            return Err("unreliable_edge_length");
        }
        let mid = Point::new((p.x_m + q.x_m) / 2., (p.y_m + q.y_m) / 2.);
        let cam = self.camera.position;
        let (nx, ny) = (p.y_m - q.y_m, q.x_m - p.x_m);
        let dot = nx * (mid.x_m - cam.x_m) + ny * (mid.y_m - cam.y_m);
        if dot.abs() <= 0.25 * side_m * mid.distance(cam) {
            return Err("edge_seen_end_on");
        }
        let center = Point::new(
            mid.x_m + dot.signum() * nx / 2.,
            mid.y_m + dot.signum() * ny / 2.,
        );
        // Nominal circumscribed circle, padded for corner picking only.
        let radius_m = (side_m / 2f64.sqrt() + 2. * margin).max(0.04);
        if radius_m > 0.50 {
            return Err("uncertain_footprint");
        }
        Ok(SquareEstimate {
            center,
            side_m,
            radius_m,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn level() -> CameraFrame {
        CameraFrame {
            width: 480,
            height: 320,
            fx: 360.,
            fy: 350.,
            cx: 240.,
            cy: 145.,
            height_m: 0.2,
            rover: MapPose::default(),
            camera: MapPose::default(),
            tilt_deg: 0.,
        }
    }

    #[test]
    fn known_contact_and_square() {
        let frame = level();
        // At 0.5 m forward a 0.2 m wide edge spans 144 px. Its image
        // is 140 px below the horizon. The centre is another 0.1 m away.
        let a = frame.floor_hit(168., 285.).unwrap();
        let b = frame.floor_hit(312., 285.).unwrap();
        assert!(a.position.distance(Point::new(-0.1, 0.5)) < 1e-9);
        assert!(b.bearing_deg > 0.);
        for s in [frame.square(&a, &b), frame.square(&b, &a)] {
            let square = s.unwrap();
            assert!(square.center.distance(Point::new(0., 0.6)) < 1e-9);
            assert!((square.side_m - 0.2).abs() < 1e-9);
            assert!(square.radius_m > 0.2 / 2f64.sqrt());
        }
        assert!(frame.square(&a, &a).is_err());
    }

    #[test]
    fn panned_down_with_offset_and_rotated_rover() {
        let mut frame = level();
        frame.rover = MapPose {
            position: Point::new(1., 2.),
            heading_deg: 90.,
        };
        frame.camera = MapPose {
            position: Point::new(1.05, 2.),
            heading_deg: 180.,
        };
        frame.tilt_deg = -15.;
        let hit = frame.floor_hit(240., 145.).unwrap();
        let d = 0.2 / 15f64.to_radians().tan();
        assert!((hit.dx_m - 0.05).abs() < 1e-9 && (hit.dy_m - d).abs() < 1e-9);
        assert!(hit.position.distance(Point::new(1.05, 2. - d)) < 1e-9);
        for tilt in [-20., 0., 9.] {
            frame.tilt_deg = tilt;
            let p = Point::new(1.22, 1.);
            let (x, y, _) = frame.project(p, 0.).unwrap();
            assert!(frame.floor_hit(x, y).unwrap().position.distance(p) < 1e-9);
        }
    }

    #[test]
    fn faces_crossing_the_camera_plane_are_clipped() {
        let frame = level();
        let a = Point::new(0.15, -0.5);
        let b = Point::new(0.15, 0.5);
        let poly = frame.project_face(&[(a, 0.), (a, 0.2), (b, 0.2), (b, 0.)]);
        assert_eq!(poly.len(), 4);
        assert!(
            poly.iter()
                .all(|&(x, y)| x.is_finite() && x > frame.cx as f32 && y.is_finite())
        );
        assert!(
            frame
                .project_face(&[(a, 0.), (a, 0.2), (a, 0.4)])
                .is_empty()
        );
    }

    #[test]
    fn square_recovers_a_rotated_edge_off_axis() {
        let mut frame = level();
        frame.tilt_deg = -12.;
        frame.camera.heading_deg = 12.;
        let side = 0.19;
        let axis = MapPose {
            position: Point::new(0.08, 0.51),
            heading_deg: 28.,
        };
        let corner = |r| {
            let (x, y, _) = frame.project(axis.world(-side / 2., r), 0.).unwrap();
            frame.floor_hit(x, y).unwrap()
        };
        let a = corner(-side / 2.);
        let b = corner(side / 2.);
        let square = frame.square(&a, &b).unwrap();
        assert!(square.center.distance(axis.position) < 1e-8);
        assert!((square.side_m - side).abs() < 1e-8);
    }

    #[test]
    fn refuses_invalid_or_ill_conditioned_queries() {
        let mut frame = level();
        for (x, y) in [
            (240., 145.),
            (240., 146.),
            (240., 175.),
            (480., 290.),
            (2., 320.),
            (f64::NAN, 200.),
        ] {
            assert!(frame.floor_hit(x, y).is_err());
        }
        let near = frame.floor_hit(240., 285.).unwrap();
        let far = frame.floor_hit(240., 215.).unwrap();
        assert!(far.sensitivity_4px_m > near.sensitivity_4px_m * 3.);
        assert!(frame.square(&near, &far).is_err());
        assert!(frame.project(Point::new(0., -1.), 0.).is_none());
        frame.fy = 0.;
        assert!(frame.floor_hit(240., 285.).is_err());
    }
}
