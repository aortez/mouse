//! Read-only inspection geometry. Body coordinates are metres right, forward
//! and up. The map and cylindrical cameras project the same world segments.
use crate::fpv::FpvCameraGeometry;
use crate::live::pose_body_to_world;
use eframe::egui::{Color32, Mesh, Painter, Pos2, Shape, Stroke, Ui};
use mouse_sim::{
    occupancy::{Mount, Pose},
    rig::SensorRig,
    tof,
};
use moused::motion;

mod stops;
pub(crate) use stops::Explanation;

type Point = [f64; 3];
type Surface<'a> = dyn FnMut(&[Point], Color32) + 'a;
type Line<'a> = dyn FnMut(Point, Point, Stroke) + 'a;

const LASER: Color32 = Color32::from_rgb(83, 232, 220);
const DEPTH: Color32 = Color32::from_rgb(255, 168, 78);
const LENS: Color32 = Color32::from_rgb(165, 157, 255);
const BLIND: Color32 = Color32::from_rgb(247, 111, 127);
const MARGIN: Color32 = Color32::from_rgb(255, 219, 112);
const PATH: Color32 = Color32::from_rgb(122, 245, 168);

#[derive(Clone, Copy, Debug)]
pub(crate) struct Layers {
    pub lidar: bool,
    pub depth: bool,
    pub camera: bool,
    pub clearance: bool,
    pub reflex: bool,
}

impl Default for Layers {
    fn default() -> Self {
        Self {
            lidar: false,
            depth: false,
            camera: false,
            clearance: false,
            reflex: true,
        }
    }
}

impl Layers {
    pub fn controls(&mut self, ui: &mut Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing.x = 7.;
            for (enabled, label, color, hint) in [
                (&mut self.lidar, "LiDAR", LASER, "Scan plane and minimum range. Red marks masked bearings."),
                (&mut self.depth, "ToF", DEPTH, "Depth fields and measured returns. Amber diamonds mark confirmed low objects and red crosses mark drop edges."),
                (&mut self.camera, "Camera FOV", LENS, "Nominal view of the physical lens. Coverage guides do not imply a return or clear space."),
                (&mut self.clearance, "Clearance", MARGIN, "White CAD outline, yellow 210 × 250 mm Reflex box and green swept path for the current command."),
                (&mut self.reflex, "Reflex", BLIND, "Highlight stop evidence. A possible match comes from a separate live observation."),
            ] {
                ui.checkbox(enabled, eframe::egui::RichText::new(label).color(color).size(11.5)).on_hover_text(hint);
            }
        });
    }
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Orbit {
    pub azimuth_deg: f32,
    pub elevation_deg: f32,
    pub distance_m: f64,
}

impl Default for Orbit {
    fn default() -> Self {
        Self {
            azimuth_deg: 36.,
            elevation_deg: 23.,
            distance_m: 0.67,
        }
    }
}

impl Orbit {
    pub fn lane() -> Self {
        Self {
            azimuth_deg: 66.,
            elevation_deg: 38.,
            distance_m: 1.12,
        }
    }
    pub fn adjust(&mut self, pan: f32, rise: f32, scroll: f32) {
        self.azimuth_deg = (self.azimuth_deg + pan + 180.).rem_euclid(360.) - 180.;
        self.distance_m = (self.distance_m * (-f64::from(scroll) * 0.0025).exp()).clamp(0.29, 1.8);
        // The target is 85 mm high. Keep the lens at least 35 mm off the floor.
        let floor = (-0.05 / self.distance_m).asin().to_degrees() as f32;
        self.elevation_deg = (self.elevation_deg + rise).clamp(floor, 90.);
    }
}

#[derive(Clone, Debug)]
pub(crate) struct Optics {
    pub laser: Mount,
    pub height_m: f64,
    pub front: Option<tof::Mount>,
    pub rear: Option<tof::Mount>,
    pub camera: FpvCameraGeometry,
}

impl Optics {
    pub fn for_rig(rig: SensorRig) -> Self {
        Self {
            laser: rig.lidar(),
            height_m: rig.laser_height_mm() * 0.001,
            front: Some(rig.depth()),
            rear: None,
            camera: FpvCameraGeometry::for_rig(rig),
        }
    }

    /// Installed D03 CAD. Depth offsets are relative to the calibrated laser
    /// axis (+3 mm). The front carrier was raised 12 mm, rear USB faces down.
    pub fn d03() -> Self {
        let mut optics = Self::for_rig(SensorRig::Centered);
        optics.front = Some(mouse_sim::depth::FRONT);
        optics.rear = Some(mouse_sim::depth::REAR);
        optics.camera = FpvCameraGeometry {
            height_m: 0.12684,
            forward_offset_m: 0.09233,
            right_offset_m: 0.,
            hfov_deg: 102.,
            vfov_deg: Some(67.),
            base_pitch_deg: -12.,
            yaw_deg: 0.,
            roll_deg: 0.,
        };
        optics
    }
}

#[derive(Clone, Debug, Default)]
pub struct Inspection {
    pub(crate) destination: Option<(std::sync::Arc<mouse_sim::destination::DriveFrame>, bool)>,
    pub(crate) layers: Layers,
    pub(crate) optics: Option<Optics>,
    pub(crate) orbit: Orbit,
    pub(crate) motion: (f64, f64),
    /// Pose at capture can lag the current chassis during a turn or a delayed scan.
    pub(crate) scan_pose: Option<Pose>,
    pub(crate) scan_support: Option<mouse_sim::terrain::Attitude>,
    pub(crate) depth: Option<std::sync::Arc<crate::depth_view::Observation>>,
    pub(crate) support: Option<mouse_sim::terrain::Attitude>,
    pub(crate) scan_age_s: f64,
    pub(crate) explanation: Option<Explanation>,
}

fn world(pose: Pose, [x, y, z]: Point) -> Point {
    let (x, y) = pose_body_to_world(pose, x, y);
    [x, y, z]
}

impl Inspection {
    pub(crate) fn level(&self, p: Point) -> Point {
        self.support.map_or(p, |a| a.level_point(p))
    }

    /// Reproject using the pose and support plane at capture, including
    /// the physical displacement of the scanner when the chassis pitches.
    pub(crate) fn scan_point(
        &self,
        mount: &Mount,
        current: Pose,
        height_m: f64,
        bearing_deg: f64,
        range_m: f64,
    ) -> Point {
        let (s, c) = bearing_deg.to_radians().sin_cos();
        let local = [
            mount.right_offset_m + range_m * s,
            mount.forward_offset_m + range_m * c,
            height_m,
        ];
        world(
            self.scan_pose.unwrap_or(current),
            self.scan_support.map_or(local, |a| a.level_point(local)),
        )
    }

    pub(crate) fn paint(
        &self,
        painter: &Painter,
        pose: Pose,
        overhead: bool,
        project: impl Fn(&[Point]) -> Vec<Pos2>,
        mut line: impl FnMut(Point, Point, Stroke),
    ) {
        let Some(optics) = &self.optics else { return };
        let at = |point| world(pose, point);
        let level_line = &mut |a, b, stroke| line(at(a), at(b), stroke);
        let local = &mut |a, b, stroke| level_line(self.level(a), self.level(b), stroke);
        let background = painter.add(Shape::Noop);
        let mut mesh = Mesh::default();
        let fill = &mut |polygon: &[Point], color| {
            let points: Vec<_> = polygon.iter().map(|&q| at(q)).collect();
            let screen = project(&points);
            if screen.len() < 3 {
                return;
            }
            let i = mesh.vertices.len() as u32;
            for &v in &screen {
                mesh.colored_vertex(v, color);
            }
            for n in 2..screen.len() as u32 {
                mesh.add_triangle(i, i + n - 1, i + n);
            }
        };
        if self.layers.clearance {
            envelope(self.motion, self.scan_age_s, local);
        }
        let mount = &optics.laser;
        let laser = [
            mount.right_offset_m,
            mount.forward_offset_m,
            optics.height_m,
        ];
        if self.layers.lidar {
            for i in 0..120 {
                let deg = f64::from(i) * 3.;
                let masked = mount.is_masked(deg + 1.5 + mount.forward_deg);
                let pt = |a: f64, r| {
                    let (sin, cos) = a.to_radians().sin_cos();
                    [laser[0] + r * sin, laser[1] + r * cos, laser[2]]
                };
                let color = if masked { BLIND } else { LASER };
                fill(
                    &[
                        pt(deg, mount.min_range_m),
                        pt(deg, 0.40),
                        pt(deg + 3., 0.40),
                        pt(deg + 3., mount.min_range_m),
                    ]
                    .map(|p| self.level(p)),
                    color.gamma_multiply(if masked { 0.16 } else { 0.065 }),
                );
                local(
                    pt(deg, 0.40),
                    pt(deg + 3., 0.40),
                    Stroke::new(1.3_f32, color.gamma_multiply(0.8)),
                );
                if i % 2 == 0 {
                    local(
                        pt(deg, mount.min_range_m),
                        pt(deg + 3., mount.min_range_m),
                        Stroke::new(1.0_f32, color),
                    );
                }
                if i % 10 == 0 || (masked && i % 2 == 0) {
                    local(
                        pt(deg, mount.min_range_m),
                        pt(deg, 0.40),
                        Stroke::new(1.0_f32, color.gamma_multiply(0.36)),
                    );
                }
            }
        }
        // Clip the lens rays to the level floor after moving the lens
        // and rotating its directions with the chassis.
        let direction = |ray| self.support.map_or(ray, |a| a.rotate(ray));
        if self.layers.depth {
            for depth in [optics.front, optics.rear].into_iter().flatten() {
                let origin = [
                    laser[0],
                    laser[1] + depth.forward_mm * 0.001,
                    depth.height_mm * 0.001,
                ];
                frustum(
                    self.level(origin),
                    |x, y| direction(depth.ray_at(3.5 + x * 4., 3.5 + y * 4.)),
                    0.36,
                    DEPTH,
                    overhead,
                    level_line,
                    fill,
                );
            }
        }
        if self.layers.camera {
            let cam = optics.camera;
            let origin = [cam.right_offset_m, cam.forward_offset_m, cam.height_m];
            let half_h = 0.5 * cam.hfov_deg;
            let half_v = cam.vfov_deg.map_or_else(
                || (half_h.to_radians().tan() * 0.75).atan().to_degrees(),
                |v| v * 0.5,
            );
            frustum(
                self.level(origin),
                |x, y| {
                    direction(tof::ray_direction(
                        x * half_h,
                        y * half_v,
                        cam.yaw_deg,
                        -cam.base_pitch_deg,
                        cam.roll_deg,
                    ))
                },
                0.48,
                LENS,
                overhead,
                level_line,
                fill,
            );
        }
        if !mesh.is_empty() {
            painter.set(background, Shape::mesh(mesh));
        }
    }
}

fn intersect_z(a: Point, b: Point, z: f64) -> Point {
    let t = (z - a[2]) / (b[2] - a[2]);
    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, z]
}

/// Clip a convex polygon to z >= plane in either body or camera coordinates.
pub(crate) fn clip_z(points: &[Point], plane: f64) -> Vec<Point> {
    let mut out = Vec::with_capacity(points.len() + 1);
    let Some(mut a) = points.last().copied() else {
        return out;
    };
    for &b in points {
        if (a[2] < plane && b[2] > plane) || (a[2] > plane && b[2] < plane) {
            out.push(intersect_z(a, b, plane));
        }
        if b[2] >= plane {
            out.push(b);
        }
        a = b;
    }
    out
}

// Nominal angular coverage. The floor cuts both the four rays and the far
// rectangle, including when the lens is rolled or all four rays hit ground.
fn frustum(
    origin: Point,
    ray: impl Fn(f64, f64) -> Point,
    range: f64,
    color: Color32,
    overhead: bool,
    line: &mut Line<'_>,
    fill: &mut Surface<'_>,
) {
    let edge = Stroke::new(1.35_f32, color.gamma_multiply(0.92));
    let far = Stroke::new(1.0_f32, color.gamma_multiply(0.55));
    let corners = [(-1., -1.), (1., -1.), (1., 1.), (-1., 1.)].map(|(x, y)| {
        let d = ray(x, y);
        std::array::from_fn(|i| origin[i] + d[i] * range)
    });
    let mut ground = Vec::with_capacity(5);
    for (idx, corner) in corners.into_iter().enumerate() {
        let end = if corner[2] < 0. {
            let hit = intersect_z(origin, corner, 0.);
            ground.push(hit);
            hit
        } else {
            corner
        };
        line(origin, end, if overhead && idx >= 2 { far } else { edge });
    }
    let face = clip_z(&corners, 0.);
    for (&a, &b) in face.iter().zip(face.iter().cycle().skip(1)) {
        line(a, b, far);
        if a[2] == 0. {
            ground.push(a);
        }
    }
    if !overhead && face.len() >= 3 {
        fill(&face, color.gamma_multiply(0.055));
    }
    if ground.len() >= 3 {
        let mean = |i: usize| ground.iter().map(|p| p[i]).sum::<f64>() / ground.len() as f64;
        let (x, y) = (mean(0), mean(1));
        let angle = |p: &Point| (p[1] - y).atan2(p[0] - x);
        ground.sort_by(|a, b| angle(a).total_cmp(&angle(b)));
        for (&a, &b) in ground.iter().zip(ground.iter().cycle().skip(1)) {
            line(a, b, edge);
        }
        fill(&ground, color.gamma_multiply(0.16));
    }
}

fn envelope((v, w): (f64, f64), age: f64, line: &mut Line<'_>) {
    let hull = mouse_sim::chassis::footprint();
    for pair in hull.windows(2) {
        let [x, y] = pair[0];
        let [u, t] = pair[1];
        line(
            [x, y, 0.002],
            [u, t, 0.002],
            Stroke::new(1.4_f32, Color32::WHITE),
        );
    }
    let corners = |(x, y, c, s): (f64, f64, f64, f64)| {
        let r = motion::ROVER_HALF_WIDTH_M;
        let f = motion::ROVER_HALF_LENGTH_M;
        [(-r, f), (r, f), (r, -f), (-r, -f)]
            .map(|(a, b)| [x + c * a + s * b, y + c * b - s * a, 0.004])
    };
    let mut prev = corners((0., 0., 1., 0.));
    for i in 0..4 {
        line(prev[i], prev[(i + 1) % 4], Stroke::new(1.6_f32, MARGIN));
    }
    if !v.is_finite() || !w.is_finite() || (v.abs() <= 1e-4 && w.abs() <= 1e-4) {
        return;
    }
    let stations = if v.abs() > 1e-4 {
        motion::curved_arc_stations(v, w, motion::curved_arc_length_m(v, age))
    } else {
        let angle = motion::drive_pivot_sweep_deg(w).to_radians();
        std::array::from_fn(|i| {
            let (s, c) = (angle * (i + 1) as f64 / 8.).sin_cos();
            (0., 0., c, s)
        })
    };
    for station in stations {
        let next = corners(station);
        for i in 0..4 {
            line(
                prev[i],
                next[i],
                Stroke::new(1.2_f32, PATH.gamma_multiply(0.8)),
            );
        }
        prev = next;
    }
    for i in 0..4 {
        line(prev[i], prev[(i + 1) % 4], Stroke::new(1.4_f32, PATH));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn installed_optics_cover_both_ends_and_intersect_the_floor() {
        let optics = Optics::d03();
        assert_eq!(optics.laser, SensorRig::Centered.lidar());
        assert_eq!(optics.height_m, 0.15);
        assert_eq!(optics.camera.vfov_deg, Some(67.));
        for (sensor, y, z, sign) in [
            (optics.front.unwrap(), 0.1006, 0.1189, 1.),
            (optics.rear.unwrap(), -0.09588, 0.12636, -1.),
        ] {
            let origin = [
                0.,
                optics.laser.forward_offset_m + sensor.forward_mm * 0.001,
                sensor.height_mm * 0.001,
            ];
            assert!((origin[1] - y).abs() < 1e-8 && (origin[2] - z).abs() < 1e-8);
            let mut points = Vec::new();
            let mut ground = Vec::new();
            frustum(
                origin,
                |x, y| sensor.ray_at(3.5 + x * 4., 3.5 + y * 4.),
                0.36,
                DEPTH,
                true,
                &mut |a, b, _| points.extend([a, b]),
                &mut |quad, _| ground.extend_from_slice(quad),
            );
            assert_eq!(ground.len(), 4);
            assert!(
                ground
                    .iter()
                    .all(|p| p[2].abs() < 1e-8 && (p[1] - y) * sign > 0.1)
            );
            assert!(points.iter().all(|p| p[2] >= -1e-8 && p[1] * sign > 0.));
        }
    }

    #[test]
    fn pitched_and_rolled_lenses_clip_all_or_one_corner_to_the_floor() {
        for (pitch, roll, count) in [(80., 0., 4), (0., 45., 3)] {
            let mut ground = vec![];
            frustum(
                [0., 0., 0.12],
                |x, y| tof::ray_direction(x * 22., y * 22., 0., pitch, roll),
                0.48,
                LENS,
                true,
                &mut |a, b, _| assert!(a[2] >= 0. && b[2] >= 0.),
                &mut |v, _| ground.extend_from_slice(v),
            );
            assert_eq!(ground.len(), count);
            assert!(ground.iter().all(|p| p[2] == 0.));
        }
    }

    #[test]
    fn tilted_lens_guides_land_on_the_level_floor() {
        let ctx = eframe::egui::Context::default();
        let view = Inspection {
            optics: Some(Optics::d03()),
            layers: Layers {
                depth: true,
                camera: true,
                ..Default::default()
            },
            support: Some(mouse_sim::terrain::Attitude::from_wheels([
                22., 22., 0., 0.,
            ])),
            ..Default::default()
        };
        let mut floor_hits = 0;
        let _ = ctx.run_ui(Default::default(), |ui| {
            view.paint(
                ui.painter(),
                Pose::default(),
                true,
                |_| Vec::new(),
                |a, b, _| {
                    assert!(a[2] >= -1e-9 && b[2] >= -1e-9);
                    if b[2].abs() < 1e-9 {
                        floor_hits += 1;
                    }
                },
            );
        });
        assert!(floor_hits >= 4);
    }

    #[test]
    fn swept_box_uses_reflex_dimensions_and_signed_motion() {
        let path = |v, w| {
            let mut edges = vec![];
            envelope((v, w), 0., &mut |a, b, s| {
                if s.color == MARGIN || s.color == PATH {
                    edges.push((a, b))
                }
            });
            edges
        };
        let parked = path(0., 0.);
        assert_eq!(parked.len(), 4);
        assert_eq!(parked[0].0, [-0.105, 0.125, 0.004]);
        assert_eq!(parked[2].0, [0.105, -0.125, 0.004]);
        let center = |v, w| {
            let e = path(v, w);
            let n = e.len();
            let a = e[n - 4].0;
            let b = e[n - 2].0;
            ((a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5)
        };
        assert!(center(0.3, 1.2).0 > 0. && center(0.3, -1.2).0 < 0.);
        assert!(center(-0.3, 1.2).1 < 0.);
        assert_eq!(center(0., 1.2), (0., 0.));
        assert_ne!(path(0., 1.2).last(), parked.last());
    }

    #[test]
    fn orbit_wraps_and_limits_height_and_zoom() {
        let mut o = Orbit::default();
        o.adjust(395., -200., 10000.);
        assert_eq!((o.azimuth_deg, o.distance_m), (71., 0.29));
        assert!((o.distance_m * f64::from(o.elevation_deg).to_radians().sin() + 0.05).abs() < 1e-6);
        o.adjust(-800., 200., -10000.);
        assert_eq!(
            (o.azimuth_deg, o.elevation_deg, o.distance_m),
            (-9., 90., 1.8)
        );
    }
}
