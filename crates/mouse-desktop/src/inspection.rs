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
type Surface<'a> = dyn FnMut([Point; 4], Color32) + 'a;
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
                (&mut self.depth, "ToF", DEPTH, "Front and rear depth fields, clipped at the floor. Only configured sensors are shown."),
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
        let front = tof::Mount {
            forward_mm: 100.6 - 3.,
            height_mm: 118.9,
            pitch_down_deg: 3.5,
            yaw_right_deg: 0.,
            roll_right_down_deg: 0.,
        };
        optics.front = Some(front);
        optics.rear = Some(tof::Mount {
            forward_mm: -95.88 - 3.,
            height_mm: 126.36,
            pitch_down_deg: 15.,
            yaw_right_deg: 180.,
            ..front
        });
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
    pub(crate) layers: Layers,
    pub(crate) optics: Option<Optics>,
    pub(crate) orbit: Orbit,
    pub(crate) motion: (f64, f64),
    pub(crate) scan_age_s: f64,
    pub(crate) explanation: Option<Explanation>,
}

fn world(pose: Pose, [x, y, z]: Point) -> Point {
    let (x, y) = pose_body_to_world(pose, x, y);
    [x, y, z]
}

impl Inspection {
    pub(crate) fn paint(
        &self,
        painter: &Painter,
        pose: Pose,
        overhead: bool,
        project: impl Fn(Point) -> Option<Pos2>,
        mut line: impl FnMut(Point, Point, Stroke),
    ) {
        let Some(optics) = &self.optics else { return };
        let local = &mut |a, b, stroke| line(world(pose, a), world(pose, b), stroke);
        let background = painter.add(Shape::Noop);
        let mut mesh = Mesh::default();
        let fill = &mut |quad: [Point; 4], color| {
            let [Some(a), Some(b), Some(c), Some(d)] = quad.map(|q| project(world(pose, q))) else {
                return;
            };
            let i = mesh.vertices.len() as u32;
            for v in [a, b, c, d] {
                mesh.colored_vertex(v, color);
            }
            mesh.add_triangle(i, i + 1, i + 2);
            mesh.add_triangle(i, i + 2, i + 3);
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
                    [
                        pt(deg, mount.min_range_m),
                        pt(deg, 0.40),
                        pt(deg + 3., 0.40),
                        pt(deg + 3., mount.min_range_m),
                    ],
                    color.gamma_multiply(if masked { 0.16 } else { 0.065 }),
                );
                local(
                    pt(deg, 0.40),
                    pt(deg + 3., 0.40),
                    Stroke::new(1.3, color.gamma_multiply(0.8)),
                );
                if i % 2 == 0 {
                    local(
                        pt(deg, mount.min_range_m),
                        pt(deg + 3., mount.min_range_m),
                        Stroke::new(1., color),
                    );
                }
                if i % 10 == 0 || (masked && i % 2 == 0) {
                    local(
                        pt(deg, mount.min_range_m),
                        pt(deg, 0.40),
                        Stroke::new(1., color.gamma_multiply(0.36)),
                    );
                }
            }
        }
        if self.layers.depth {
            for depth in [optics.front, optics.rear].into_iter().flatten() {
                let origin = [
                    laser[0],
                    laser[1] + depth.forward_mm * 0.001,
                    depth.height_mm * 0.001,
                ];
                frustum(
                    origin,
                    |x, y| depth.ray_at(3.5 + x * 4., 3.5 + y * 4.),
                    0.36,
                    DEPTH,
                    overhead,
                    local,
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
                origin,
                |x, y| {
                    tof::ray_direction(
                        x * half_h,
                        y * half_v,
                        cam.yaw_deg,
                        -cam.base_pitch_deg,
                        cam.roll_deg,
                    )
                },
                0.48,
                LENS,
                overhead,
                local,
                fill,
            );
        }
        if !mesh.is_empty() {
            painter.set(background, Shape::mesh(mesh));
        }
    }
}

// Draw nominal angular coverage, not a range measurement. Intersect the lower
// rays with z=0 and continue along the floor to the far plane.
fn frustum(
    origin: Point,
    ray: impl Fn(f64, f64) -> Point,
    range: f64,
    color: Color32,
    overhead: bool,
    line: &mut Line<'_>,
    fill: &mut Surface<'_>,
) {
    let edge = Stroke::new(1.35, color.gamma_multiply(0.92));
    let far = Stroke::new(1., color.gamma_multiply(0.55));
    let at = |d: Point, t: f64| std::array::from_fn(|i| origin[i] + d[i] * t);
    let mut last = None;
    for side in [-1., 1.] {
        let top = ray(side, -1.);
        let bottom = ray(side, 1.);
        let clip = |d: Point| {
            if d[2] < 0. {
                range.min(-origin[2] / d[2])
            } else {
                range
            }
        };
        let upper = at(top, clip(top));
        let lower = at(bottom, clip(bottom));
        let end = if clip(bottom) < range && clip(top) == range {
            let frac = (-origin[2] / range - top[2]) / (bottom[2] - top[2]);
            at(
                std::array::from_fn(|i| top[i] + frac * (bottom[i] - top[i])),
                range,
            )
        } else {
            lower
        };
        line(origin, upper, edge);
        line(origin, lower, if overhead { far } else { edge });
        line(lower, end, far);
        line(end, upper, far);
        if let Some((a, b, c)) = last {
            line(a, upper, far);
            line(b, lower, edge);
            if lower != end {
                line(c, end, far);
                fill([b, lower, end, c], color.gamma_multiply(0.16));
            }
            if !overhead {
                fill([a, upper, end, c], color.gamma_multiply(0.055));
            }
        }
        last = Some((upper, lower, end));
    }
}

fn envelope((v, w): (f64, f64), age: f64, line: &mut Line<'_>) {
    let hull = crate::rover::footprint();
    for pair in hull.windows(2) {
        let [x, y] = pair[0];
        let [u, t] = pair[1];
        line(
            [x, y, 0.002],
            [u, t, 0.002],
            Stroke::new(1.4, Color32::WHITE),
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
        line(prev[i], prev[(i + 1) % 4], Stroke::new(1.6, MARGIN));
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
            line(prev[i], next[i], Stroke::new(1.2, PATH.gamma_multiply(0.8)));
        }
        prev = next;
    }
    for i in 0..4 {
        line(prev[i], prev[(i + 1) % 4], Stroke::new(1.4, PATH));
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
                &mut |quad, _| ground.extend(quad),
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
