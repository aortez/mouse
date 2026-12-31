//! 60 FPS perspective 3D forward-facing simulation renderer and shared AR
//! driving windshield overlay for both **Live Playground** and **Live Rover**.
//!
//! Renders straight onto `egui::Painter` with zero extra GPU dependencies:
//! - Analytic 2.5D column raycaster with back-to-front per-column sorting so short
//!   obstacles (movable amber box, fixed crates) occlude cleanly in front of taller
//!   room walls and doorways with zero Z-fighting.
//! - Perspective 0.25 m floor grid with smooth horizon fog.
//! - Depth-buffered live 3D LiDAR laser hits (at 0.15 m mount height) and floating
//!   frontier viewpoint pins (`A`, `B`, `C`).
//! - Shared AR windshield overlay (compass heading tape, gimbal offset tick,
//!   dynamic curved steering trajectory ribbon with Soft-Wall Reflex
//!   coloring, clearance callout, and FPS/mode pill) rendered on top of both the
//!   simulated 3D world and the live 30 fps rover MJPEG feed.

mod fixtures;
mod orbit;

use crate::inspection::{Inspection, Orbit};
use crate::live::TerrainCellKind;
use crate::rover;
use eframe::egui::{
    Align2, Color32, FontId, Painter, Pos2, Rect, Shape, Stroke, StrokeKind, TextureId, pos2,
};
use mouse_sim::depth;
use mouse_sim::{
    frontier::CandidateView,
    ld19::Sample,
    occupancy::{CellState, Mount, OccupancyGrid, Pose, RayKind},
    patrol::DynamicRoom,
    rig::SensorRig,
    tof,
};

/// Real LD19 LiDAR plane height above floor (metres).
const LIDAR_HEIGHT_M: f64 = 0.15;
/// Half the padded driving corridor (metres), independent of the physical tread.
const GUIDE_HALF_WIDTH_M: f64 = moused::motion::ROVER_HALF_WIDTH_M;
/// Near clipping plane depth in camera space (metres).
const NEAR_PLANE_M: f64 = 0.07;
/// Nominal distance (metres) the 3rd-person Chase Cam trails behind Mouse's turning center.
const CHASE_CAM_BACK_M: f64 = 0.56;
/// Nominal Chase Cam height above floor (metres).
const CHASE_CAM_HEIGHT_M: f64 = 0.38;
/// Nominal Chase Cam downward pitch (degrees).
const CHASE_CAM_PITCH_DEG: f64 = -18.0;
/// Cylindrical Hor+ target vertical FOV (degrees) for synthetic 1st-Person 3D views.
const SYNTH_1P_VFOV_DEG: f64 = 64.0;
/// Minimum horizontal FOV (degrees) for synthetic 1st-Person 3D views on narrower panes.
const SYNTH_1P_MIN_HFOV_DEG: f64 = 96.0;
/// Cylindrical Hor+ target vertical FOV (degrees) for 3rd-Person Chase Cam views.
const SYNTH_CHASE_VFOV_DEG: f64 = 66.0;
/// Minimum horizontal FOV (degrees) for 3rd-Person Chase Cam views.
const SYNTH_CHASE_MIN_HFOV_DEG: f64 = 100.0;
/// Maximum cylindrical wrap-around horizontal FOV (degrees) on 32:9 ultrawide screens.
const SYNTH_MAX_HFOV_DEG: f64 = 210.0;
/// Uniform wall extrusion height (metres) for live/recorded SLAM occupancy cells.
const SENSOR_WALL_HEIGHT_M: f64 = 0.40;

/// What fills the FPV viewport in Live mode (rover camera pixels vs 3D sensor world).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum LiveFpvSource {
    #[default]
    Camera,
    Sensors3d,
    Arena,
}

impl LiveFpvSource {
    pub const ALL: [Self; 3] = [Self::Camera, Self::Sensors3d, Self::Arena];

    pub const fn label(self) -> &'static str {
        match self {
            Self::Camera => "Camera",
            Self::Sensors3d => "Sensors 3D",
            Self::Arena => "Arena",
        }
    }

    pub const fn toggle(self) -> Self {
        match self {
            Self::Camera => Self::Sensors3d,
            Self::Sensors3d => Self::Arena,
            Self::Arena => Self::Camera,
        }
    }
}

/// Perspective camera placement for 3D Sensor World and 3D Playground views.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SensorCameraView {
    #[default]
    FirstPerson,
    Chase,
    Orbit,
}

impl SensorCameraView {
    pub const ALL: [Self; 3] = [Self::FirstPerson, Self::Chase, Self::Orbit];

    pub const fn label(self) -> &'static str {
        match self {
            Self::FirstPerson => "1st-Person",
            Self::Chase => "Chase",
            Self::Orbit => "Orbit",
        }
    }

    pub const fn toggle(self) -> Self {
        match self {
            Self::FirstPerson => Self::Chase,
            Self::Chase | Self::Orbit => Self::FirstPerson,
        }
    }
}

/// Optional live 8×8 VL53L7CX front depth frame projected into the 3D Sensor World.
#[derive(Clone, Copy, Debug)]
pub struct SensorTofView {
    pub mount: tof::Mount,
    pub raw_mm: [[u16; 8]; 8],
    pub cell_kinds: [[TerrainCellKind; 8]; 8],
}

/// Lightweight world-space landmark beacon rendered inside the 3D Sensor World.
#[derive(Clone, Debug)]
pub struct SensorLandmark {
    pub name: String,
    pub x_m: f64,
    pub y_m: f64,
    pub radius_m: f64,
    pub low_obstacle: bool,
}

/// Live corroborated front ToF hazard point rendered inside the 3D Sensor World.
#[derive(Clone, Copy, Debug)]
pub struct SensorFusionPoint {
    pub x_m: f64,
    pub y_m: f64,
    pub z_m: f64,
    pub is_drop: bool,
}

/// Sensor belief snapshot rendered by `render_sensor_fpv_3d` (Live or Recorded).
pub struct SensorWorldScene<'a> {
    pub grid: &'a OccupancyGrid,
    pub mount: &'a Mount,
    pub samples: &'a [Sample],
    pub laser_height_m: f64,
    pub tof: Option<SensorTofView>,
    pub rear_tof: Option<SensorTofView>,
    pub landmarks: &'a [SensorLandmark],
    pub fusion_points: &'a [SensorFusionPoint],
    pub candidates: &'a [CandidateView],
}

/// Physical camera lens placement and field-of-view used for FPV AR projection.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FpvCameraGeometry {
    /// Lens height above floor (metres).
    pub height_m: f64,
    /// Lens forward offset ahead of chassis turning center (metres).
    pub forward_offset_m: f64,
    /// Lens lateral offset right of chassis centerline (metres; negative = left).
    pub right_offset_m: f64,
    /// Horizontal field of view of the streamed frame (degrees).
    pub hfov_deg: f64,
    pub vfov_deg: Option<f64>,
    pub yaw_deg: f64,
    pub roll_deg: f64,
    /// Fixed lens pitch downward/upward from horizontal (degrees; negative = downward).
    pub base_pitch_deg: f64,
}

impl FpvCameraGeometry {
    /// Original top pan-tilt USB camera mount.
    pub const ORIGINAL: Self = Self {
        height_m: 0.20,
        forward_offset_m: 0.03,
        right_offset_m: 0.0,
        hfov_deg: 74.0,
        base_pitch_deg: -5.0,
        vfov_deg: None,
        yaw_deg: 0.,
        roll_deg: 0.,
    };

    /// Provisional fixed front CSI IMX708 (standard FOV) mount on the centered-LiDAR rig:
    /// positioned roughly 3 cm left of the fixed front ToF window (98 mm forward, 130 mm high).
    /// Streaming 640×480 (4:3) from the 16:9 IMX708 sensor (66°×41°) crops horizontally to ~53°.
    pub const CENTERED_CSI: Self = Self {
        height_m: 0.13,
        forward_offset_m: 0.098,
        right_offset_m: -0.03,
        hfov_deg: 53.0,
        base_pitch_deg: -5.0,
        vfov_deg: None,
        yaw_deg: 0.,
        roll_deg: 0.,
    };

    pub const fn for_rig(rig: SensorRig) -> Self {
        match rig {
            SensorRig::Original => Self::ORIGINAL,
            SensorRig::Centered => Self::CENTERED_CSI,
        }
    }

    /// Adjust horizontal FOV when a 4:3 camera frame is rotated 90° or 270° into portrait.
    pub fn rotated_deg(self, deg: u16) -> Self {
        self.rotated_deg_with_aspect(deg, 4.0 / 3.0)
    }

    /// Adjust horizontal FOV when a camera frame with width/height `aspect_wh`
    /// is rotated 90° or 270° into portrait.
    pub fn rotated_deg_with_aspect(self, deg: u16, aspect_wh: f64) -> Self {
        if matches!(deg % 360, 90 | 270) {
            let inv_aspect = if aspect_wh.is_finite() && aspect_wh > 0.1 {
                1.0 / aspect_wh
            } else {
                3.0 / 4.0
            };
            let vfov_deg = 2.0
                * ((self.hfov_deg.to_radians() * 0.5).tan() * inv_aspect)
                    .atan()
                    .to_degrees();
            Self {
                hfov_deg: vfov_deg,
                ..self
            }
        } else {
            self
        }
    }
}

/// Rotate an RGBA8 image buffer clockwise by `0`, `90`, `180`, or `270` degrees.
/// Returns `([new_width, new_height], rotated_rgba)`.
pub fn rotate_rgba_cw(rgba: &[u8], w: usize, h: usize, deg: u16) -> ([usize; 2], Vec<u8>) {
    if w == 0 || h == 0 || rgba.len() < w * h * 4 {
        return ([w, h], rgba.to_vec());
    }
    match deg % 360 {
        90 => {
            let mut out = vec![0u8; w * h * 4];
            for y in 0..h {
                let nx = h - 1 - y;
                for x in 0..w {
                    let src = (y * w + x) * 4;
                    let dst = (x * h + nx) * 4;
                    out[dst..dst + 4].copy_from_slice(&rgba[src..src + 4]);
                }
            }
            ([h, w], out)
        }
        180 => {
            let mut out = vec![0u8; w * h * 4];
            let total = w * h;
            for i in 0..total {
                let src = i * 4;
                let dst = (total - 1 - i) * 4;
                out[dst..dst + 4].copy_from_slice(&rgba[src..src + 4]);
            }
            ([w, h], out)
        }
        270 => {
            let mut out = vec![0u8; w * h * 4];
            for y in 0..h {
                for x in 0..w {
                    let ny = w - 1 - x;
                    let src = (y * w + x) * 4;
                    let dst = (ny * h + y) * 4;
                    out[dst..dst + 4].copy_from_slice(&rgba[src..src + 4]);
                }
            }
            ([h, w], out)
        }
        _ => ([w, h], rgba.to_vec()),
    }
}

/// Shared cockpit telemetry rendered over both 3D Simulation FPV and Live Camera FPV.
#[derive(Clone, Debug)]
pub struct FpvOverlayState {
    pub inspection: Inspection,
    pub pose: Pose,
    pub v_mps: f64,
    pub omega_rps: f64,
    pub forward_clearance_m: Option<f64>,
    pub reflex_scale: f64,
    pub reflex_veto: bool,
    pub reflex_blocker_label: Option<&'static str>,
    pub gimbal_pan_deg: f32,
    pub gimbal_tilt_deg: f32,
    pub camera_geom: FpvCameraGeometry,
    pub camera_view: SensorCameraView,
    pub gear_label: &'static str,
    pub clutch_label: &'static str,
    pub mode_badge: String,
    pub fps: Option<f32>,
    pub drive_lockout: Option<String>,
}

#[derive(Clone, Copy, Debug)]
struct FpvCamera {
    pos_x: f64,
    pos_y: f64,
    pos_z: f64,
    yaw_rad: f64,
    pitch_rad: f64,
    hfov_rad: f64,
    rect: Rect,
    focal_px: f64,
    /// First person and Chase use cylindrical curved-windshield projection so
    /// 16:9 through 32:9 ultrawides span up to 210° HFOV with zero edge magnification
    /// and exact wall/overlay alignment. Video AR and Orbit use perspective.
    cylindrical: bool,
    roll_rad: f64,
}

/// Compute cylindrical Hor+ focal length (px/rad) and horizontal FOV for synthetic 3D views.
///
/// Pins vertical FOV across landscape & ultrawide viewports while scaling horizontal yaw
/// linearly across the width (no planar edge magnification), clamping cleanly between
/// `min_hfov_deg` on narrow panes and `max_hfov_deg` on 32:9 fullscreen monitors.
fn synthetic_cylindrical_focal_and_hfov(
    rect: Rect,
    target_vfov_deg: f64,
    min_hfov_deg: f64,
    max_hfov_deg: f64,
) -> (f64, f64) {
    let w = f64::from(rect.width()).max(1.0);
    let half_h = (f64::from(rect.height()) * 0.5).max(1.0);
    let focal_v = half_h / (target_vfov_deg.to_radians() * 0.5).tan();
    let focal_min = w / max_hfov_deg.to_radians();
    let focal_max = w / min_hfov_deg.to_radians();
    let focal_px = focal_v.clamp(focal_min, focal_max);
    let hfov_rad = w / focal_px;
    (focal_px, hfov_rad)
}

impl FpvCamera {
    fn from_pose(
        pose: Pose,
        gimbal_pan_deg: f32,
        gimbal_tilt_deg: f32,
        geom: FpvCameraGeometry,
        rect: Rect,
    ) -> Self {
        let body_rad = pose.heading_deg.to_radians();
        let (sin_b, cos_b) = body_rad.sin_cos();
        let yaw_rad = (pose.heading_deg + geom.yaw_deg + f64::from(gimbal_pan_deg)).to_radians();
        let pitch_rad = (f64::from(gimbal_tilt_deg) + geom.base_pitch_deg).to_radians();
        let hfov_rad = geom.hfov_deg.to_radians();
        let focal_px = (f64::from(rect.width()).max(1.0) * 0.5) / (hfov_rad * 0.5).tan();
        Self {
            pos_x: pose.x_m + sin_b * geom.forward_offset_m + cos_b * geom.right_offset_m,
            pos_y: pose.y_m + cos_b * geom.forward_offset_m - sin_b * geom.right_offset_m,
            pos_z: geom.height_m,
            yaw_rad,
            pitch_rad,
            hfov_rad,
            rect,
            focal_px,
            cylindrical: false,
            roll_rad: geom.roll_deg.to_radians(),
        }
    }

    /// Construct a cylindrical Hor+ synthetic 3D camera (either centered 1st-Person
    /// driver's-eye or a spring-arm 3rd-person Chase Cam clamped in front of rear walls).
    fn for_view(
        pose: Pose,
        gimbal_pan_deg: f32,
        gimbal_tilt_deg: f32,
        view: SensorCameraView,
        rear_clearance_m: Option<f64>,
        rect: Rect,
    ) -> Self {
        let yaw_rad = (pose.heading_deg + f64::from(gimbal_pan_deg)).to_radians();
        let (sin_y, cos_y) = yaw_rad.sin_cos();
        match view {
            SensorCameraView::FirstPerson => {
                let body_rad = pose.heading_deg.to_radians();
                let (sin_b, cos_b) = body_rad.sin_cos();
                let pitch_rad = (f64::from(gimbal_tilt_deg) - 6.0)
                    .clamp(-55.0, 45.0)
                    .to_radians();
                let (focal_px, hfov_rad) = synthetic_cylindrical_focal_and_hfov(
                    rect,
                    SYNTH_1P_VFOV_DEG,
                    SYNTH_1P_MIN_HFOV_DEG,
                    SYNTH_MAX_HFOV_DEG,
                );
                Self {
                    pos_x: pose.x_m + sin_b * 0.03,
                    pos_y: pose.y_m + cos_b * 0.03,
                    pos_z: 0.20,
                    yaw_rad,
                    pitch_rad,
                    hfov_rad,
                    rect,
                    focal_px,
                    cylindrical: true,
                    roll_rad: 0.,
                }
            }
            SensorCameraView::Orbit => Self::for_orbit(pose, Orbit::default(), rect),
            SensorCameraView::Chase => {
                let back_m = rear_clearance_m.map_or(CHASE_CAM_BACK_M, |clr| {
                    (clr - 0.08).clamp(0.06, CHASE_CAM_BACK_M)
                });
                let height_m = 0.24 + (CHASE_CAM_HEIGHT_M - 0.24) * (back_m / CHASE_CAM_BACK_M);
                let pitch_rad = (f64::from(gimbal_tilt_deg) + CHASE_CAM_PITCH_DEG)
                    .clamp(-55.0, 20.0)
                    .to_radians();
                let (focal_px, hfov_rad) = synthetic_cylindrical_focal_and_hfov(
                    rect,
                    SYNTH_CHASE_VFOV_DEG,
                    SYNTH_CHASE_MIN_HFOV_DEG,
                    SYNTH_MAX_HFOV_DEG,
                );
                Self {
                    pos_x: pose.x_m - sin_y * back_m,
                    pos_y: pose.y_m - cos_y * back_m,
                    pos_z: height_m,
                    yaw_rad,
                    pitch_rad,
                    hfov_rad,
                    rect,
                    focal_px,
                    cylindrical: true,
                    roll_rad: 0.,
                }
            }
        }
    }

    // Perspective keeps a constant scale at the orbit target, even directly overhead.
    fn for_orbit(pose: Pose, orbit: Orbit, rect: Rect) -> Self {
        let yaw_rad = (pose.heading_deg + f64::from(orbit.azimuth_deg)).to_radians();
        let (sin, cos) = yaw_rad.sin_cos();
        let elevation = f64::from(orbit.elevation_deg).to_radians();
        let (rise, run) = elevation.sin_cos();
        let focal_px = f64::from(rect.height().min(rect.width()).max(1.)) * 0.91;
        Self {
            pos_x: pose.x_m - sin * orbit.distance_m * run,
            pos_y: pose.y_m - cos * orbit.distance_m * run,
            pos_z: 0.085 + orbit.distance_m * rise,
            yaw_rad,
            pitch_rad: -elevation,
            cylindrical: false,
            roll_rad: 0.,
            focal_px,
            hfov_rad: 2. * (f64::from(rect.width()) * 0.5 / focal_px).atan(),
            rect,
        }
    }

    fn for_overlay(overlay: &FpvOverlayState, rear_clearance: Option<f64>, rect: Rect) -> Self {
        if overlay.camera_view == SensorCameraView::Orbit {
            return Self::for_orbit(overlay.pose, overlay.inspection.orbit, rect);
        }
        Self::for_view(
            overlay.pose,
            overlay.gimbal_pan_deg,
            overlay.gimbal_tilt_deg,
            overlay.camera_view,
            rear_clearance,
            rect,
        )
    }

    /// Transform a world point `(wx, wy, wz)` into planar camera space `(right, up, depth)`.
    fn world_to_cam(&self, wx: f64, wy: f64, wz: f64) -> (f64, f64, f64) {
        let dx = wx - self.pos_x;
        let dy = wy - self.pos_y;
        let dz = wz - self.pos_z;
        let (sin_y, cos_y) = self.yaw_rad.sin_cos();
        let depth_h = dx * sin_y + dy * cos_y;
        let right = dx * cos_y - dy * sin_y;
        let (sin_p, cos_p) = self.pitch_rad.sin_cos();
        let depth = depth_h * cos_p + dz * sin_p;
        let up = -depth_h * sin_p + dz * cos_p;
        let (sin_r, cos_r) = self.roll_rad.sin_cos();
        (
            right * cos_r - up * sin_r,
            right * sin_r + up * cos_r,
            depth,
        )
    }

    /// Project a planar camera-space point `(right, up, depth)` onto screen coordinates.
    fn project_cam(&self, right: f64, up: f64, depth: f64) -> Option<Pos2> {
        if depth <= NEAR_PLANE_M {
            return None;
        }
        let sx = f64::from(self.rect.center().x) + (right / depth) * self.focal_px;
        let sy = f64::from(self.rect.center().y) - (up / depth) * self.focal_px;
        Some(pos2(sx as f32, sy as f32))
    }

    /// Project a world point in cylindrical mode, returning `(screen_pos, radial_m, theta_rad)`.
    fn project_world_cylindrical(
        &self,
        wx: f64,
        wy: f64,
        wz: f64,
        max_theta: f64,
    ) -> Option<(Pos2, f64, f64)> {
        let dx = wx - self.pos_x;
        let dy = wy - self.pos_y;
        let dz = wz - self.pos_z;
        let (sin_y, cos_y) = self.yaw_rad.sin_cos();
        let depth_h = dx * sin_y + dy * cos_y;
        let right = dx * cos_y - dy * sin_y;
        let radial = depth_h.hypot(right);
        if radial <= NEAR_PLANE_M {
            return None;
        }
        let theta = right.atan2(depth_h);
        if theta.abs() > max_theta {
            return None;
        }
        let sx = f64::from(self.rect.center().x) + theta * self.focal_px;
        let sy = f64::from(self.rect.center().y) + self.pitch_rad.tan() * self.focal_px
            - (dz / radial) * self.focal_px;
        Some((pos2(sx as f32, sy as f32), radial, theta))
    }

    /// Project a world point `(wx, wy, wz)` onto screen coordinates, returning `(pos, depth_m)`.
    fn project_world(&self, wx: f64, wy: f64, wz: f64) -> Option<(Pos2, f64)> {
        if self.cylindrical {
            let max_theta = (self.hfov_rad * 0.5 + 0.15).min(std::f64::consts::PI - 0.05);
            let (pt, radial, _) = self.project_world_cylindrical(wx, wy, wz, max_theta)?;
            Some((pt, radial))
        } else {
            let (r, u, d) = self.world_to_cam(wx, wy, wz);
            let p = self.project_cam(r, u, d)?;
            Some((p, d))
        }
    }

    /// Project a vertical point at column ray distance `depth_m` and world height `wz` to screen Y.
    fn project_column_y(&self, depth_m: f64, wz: f64) -> Option<f32> {
        let dz = wz - self.pos_z;
        if self.cylindrical {
            if depth_m <= NEAR_PLANE_M {
                return None;
            }
            let sy = f64::from(self.rect.center().y) + self.pitch_rad.tan() * self.focal_px
                - (dz / depth_m) * self.focal_px;
            Some(sy as f32)
        } else {
            let (sin_p, cos_p) = self.pitch_rad.sin_cos();
            let depth = depth_m * cos_p + dz * sin_p;
            if depth <= NEAR_PLANE_M {
                return None;
            }
            let up = -depth_m * sin_p + dz * cos_p;
            Some((f64::from(self.rect.center().y) - (up / depth) * self.focal_px) as f32)
        }
    }

    /// Horizon screen Y coordinate where horizontal rays (`dz = 0`, `depth -> inf`) converge.
    fn horizon_y(&self) -> f32 {
        let (sin_p, cos_p) = self.pitch_rad.sin_cos();
        let tan_p = sin_p / cos_p.max(1e-4);
        (f64::from(self.rect.center().y) + tan_p * self.focal_px) as f32
    }

    /// Clip a 3D world line segment against the planar near plane and project both endpoints.
    fn project_segment(&self, a: (f64, f64, f64), b: (f64, f64, f64)) -> Option<(Pos2, Pos2)> {
        let (mut r0, mut u0, mut d0) = self.world_to_cam(a.0, a.1, a.2);
        let (mut r1, mut u1, mut d1) = self.world_to_cam(b.0, b.1, b.2);
        if d0 <= NEAR_PLANE_M && d1 <= NEAR_PLANE_M {
            return None;
        }
        if d0 <= NEAR_PLANE_M {
            let t = (NEAR_PLANE_M - d0) / (d1 - d0);
            r0 += t * (r1 - r0);
            u0 += t * (u1 - u0);
            d0 = NEAR_PLANE_M + 1e-4;
        } else if d1 <= NEAR_PLANE_M {
            let t = (NEAR_PLANE_M - d1) / (d0 - d1);
            r1 += t * (r0 - r1);
            u1 += t * (u0 - u1);
            d1 = NEAR_PLANE_M + 1e-4;
        }
        let p0 = self.project_cam(r0, u0, d0)?;
        let p1 = self.project_cam(r1, u1, d1)?;
        Some((p0, p1))
    }

    /// Draw a 3D world line segment, subdividing into smooth curved chords in cylindrical mode
    /// while preventing wrap-around streaks across the rear `±π` seam.
    fn draw_segment(&self, p: &Painter, a: (f64, f64, f64), b: (f64, f64, f64), stroke: Stroke) {
        if !self.cylindrical {
            if let Some((sa, sb)) = self.project_segment(a, b) {
                p.line_segment([sa, sb], stroke);
            }
            return;
        }
        let seg_len = (b.0 - a.0).hypot(b.1 - a.1).hypot(b.2 - a.2);
        let mid_d = (0.5 * (a.0 + b.0) - self.pos_x)
            .hypot(0.5 * (a.1 + b.1) - self.pos_y)
            .max(0.15);
        let steps = (((seg_len / mid_d) / 0.08).ceil() as usize).clamp(1, 24);
        let max_theta = (self.hfov_rad * 0.5 + 0.25).min(std::f64::consts::PI - 0.05);
        let mut prev: Option<(Pos2, f64)> = None;
        for i in 0..=steps {
            let t = i as f64 / steps as f64;
            let wx = a.0 + (b.0 - a.0) * t;
            let wy = a.1 + (b.1 - a.1) * t;
            let wz = a.2 + (b.2 - a.2) * t;
            let cur = self
                .project_world_cylindrical(wx, wy, wz, max_theta)
                .map(|(pt, _, th)| (pt, th));
            if let (Some((p0, th0)), Some((p1, th1))) = (prev, cur)
                && (th1 - th0).abs() < 1.2
            {
                p.line_segment([p0, p1], stroke);
            }
            prev = cur;
        }
    }
}

#[derive(Clone, Copy, Debug)]
enum WallKind {
    OuterWall,
    Partition,
    FixedBox,
    MovableBox,
}

impl WallKind {
    const fn height_m(self) -> f64 {
        match self {
            Self::OuterWall => depth::WALL_HEIGHT_M,
            Self::Partition => depth::PARTITION_HEIGHT_M,
            Self::FixedBox => depth::BOX_HEIGHT_M,
            Self::MovableBox => depth::MOVABLE_HEIGHT_M,
        }
    }

    const fn base_rgb(self) -> (f32, f32, f32) {
        match self {
            Self::OuterWall => (56.0, 82.0, 108.0),
            Self::Partition => (68.0, 104.0, 128.0),
            Self::FixedBox => (78.0, 152.0, 162.0),
            Self::MovableBox => (224.0, 154.0, 74.0),
        }
    }

    const fn edge_rgb(self) -> Color32 {
        match self {
            Self::OuterWall => Color32::from_rgb(104, 146, 178),
            Self::Partition => Color32::from_rgb(122, 180, 206),
            Self::FixedBox => Color32::from_rgb(142, 232, 234),
            Self::MovableBox => Color32::from_rgb(255, 214, 132),
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct WallSeg {
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    height_m: f64,
    kind: WallKind,
    /// Directional face brightness factor (distinguishes N/S from E/W faces cleanly).
    shade: f32,
}

fn push_box_segments(out: &mut Vec<WallSeg>, center: [f32; 2], half: [f32; 2], kind: WallKind) {
    let x0 = f64::from(center[0] - half[0]);
    let x1 = f64::from(center[0] + half[0]);
    let y0 = f64::from(center[1] - half[1]);
    let y1 = f64::from(center[1] + half[1]);
    let h = kind.height_m();
    out.push(WallSeg {
        x0,
        y0,
        x1,
        y1: y0,
        height_m: h,
        kind,
        shade: 1.0,
    });
    out.push(WallSeg {
        x0: x1,
        y0,
        x1,
        y1,
        height_m: h,
        kind,
        shade: 0.78,
    });
    out.push(WallSeg {
        x0: x1,
        y0: y1,
        x1: x0,
        y1,
        height_m: h,
        kind,
        shade: 0.92,
    });
    out.push(WallSeg {
        x0,
        y0: y1,
        x1: x0,
        y1: y0,
        height_m: h,
        kind,
        shade: 0.72,
    });
}

fn collect_room_segments(room: &DynamicRoom) -> Vec<WallSeg> {
    let mut segs = Vec::with_capacity(28);
    let x0 = f64::from(room.outer_min[0]);
    let y0 = f64::from(room.outer_min[1]);
    let x1 = f64::from(room.outer_max[0]);
    let y1 = f64::from(room.outer_max[1]);
    let oh = WallKind::OuterWall.height_m();
    segs.push(WallSeg {
        x0,
        y0,
        x1,
        y1: y0,
        height_m: oh,
        kind: WallKind::OuterWall,
        shade: 0.96,
    });
    segs.push(WallSeg {
        x0: x1,
        y0,
        x1,
        y1,
        height_m: oh,
        kind: WallKind::OuterWall,
        shade: 0.76,
    });
    segs.push(WallSeg {
        x0: x1,
        y0: y1,
        x1: x0,
        y1,
        height_m: oh,
        kind: WallKind::OuterWall,
        shade: 1.0,
    });
    segs.push(WallSeg {
        x0,
        y0: y1,
        x1: x0,
        y1: y0,
        height_m: oh,
        kind: WallKind::OuterWall,
        shade: 0.80,
    });

    push_box_segments(
        &mut segs,
        room.fixed_box_center,
        room.fixed_box_half,
        if room.lane.is_some() {
            WallKind::Partition
        } else {
            WallKind::FixedBox
        },
    );
    for &(center, half) in &room.extra_boxes {
        let kind = if half[0].max(half[1]) >= 0.30 {
            WallKind::Partition
        } else {
            WallKind::FixedBox
        };
        push_box_segments(&mut segs, center, half, kind);
    }
    if room.movable_box_present {
        push_box_segments(
            &mut segs,
            room.movable_box_center,
            room.movable_box_half,
            WallKind::MovableBox,
        );
    }
    segs
}

/// Ray `(ox, oy) + t * (dx, dy)` vs segment `(x0, y0) -> (x1, y1)`.
/// Returns `Some(t)` with `t > 0.04` when the ray intersects the segment.
fn intersect_ray_segment(ox: f64, oy: f64, dx: f64, dy: f64, seg: &WallSeg) -> Option<f64> {
    let sx = seg.x1 - seg.x0;
    let sy = seg.y1 - seg.y0;
    let denom = dx * sy - dy * sx;
    if denom.abs() < 1e-9 {
        return None;
    }
    let rx = seg.x0 - ox;
    let ry = seg.y0 - oy;
    let t = (rx * sy - ry * sx) / denom;
    let u = (rx * dy - ry * dx) / denom;
    if t > 0.04 && (0.0..=1.0).contains(&u) {
        Some(t)
    } else {
        None
    }
}

fn shade_wall_color(kind: WallKind, face_shade: f32, depth_m: f64) -> Color32 {
    let (r, g, b) = kind.base_rgb();
    let fog = (-0.26 * depth_m).exp().clamp(0.24, 1.0) as f32;
    let factor = face_shade * (0.35 + 0.65 * fog);
    let bg = (12.0_f32, 22.0_f32, 32.0_f32);
    Color32::from_rgb(
        (bg.0 + (r * factor - bg.0).max(0.0)).clamp(0.0, 255.0) as u8,
        (bg.1 + (g * factor - bg.1).max(0.0)).clamp(0.0, 255.0) as u8,
        (bg.2 + (b * factor - bg.2).max(0.0)).clamp(0.0, 255.0) as u8,
    )
}

#[derive(Clone, Copy, Debug)]
struct GridRayHit {
    t: f64,
    hit_x_face: bool,
    confidence: f32,
    is_fresh: bool,
}

/// 2D Amanatides & Woo DDA raycast over `OccupancyGrid`.
/// Returns `t` in the caller's ray-parameter units (exact perpendicular camera depth when
/// `(dx, dy) = (sin_y + u * cos_y, cos_y - u * sin_y)`).
fn cast_grid_ray(
    grid: &OccupancyGrid,
    ox: f64,
    oy: f64,
    dx: f64,
    dy: f64,
    min_t: f64,
    max_t: f64,
) -> Option<GridRayHit> {
    let cell = grid.cell_m();
    let gcols = grid.cols() as isize;
    let grows = grid.rows() as isize;
    if cell <= 0.0 || gcols == 0 || grows == 0 {
        return None;
    }
    let min_x = grid.min_x_m();
    let min_y = grid.min_y_m();
    let max_x = min_x + gcols as f64 * cell;
    let max_y = min_y + grows as f64 * cell;

    // Intersect ray with grid AABB so cameras starting outside the map still enter cleanly.
    let mut t_enter = 0.0_f64;
    let mut t_exit = max_t;
    for (o, d, lo, hi) in [(ox, dx, min_x, max_x), (oy, dy, min_y, max_y)] {
        if d.abs() < 1e-9 {
            if o < lo || o >= hi {
                return None;
            }
        } else {
            let t0 = (lo - o) / d;
            let t1 = (hi - o) / d;
            t_enter = t_enter.max(t0.min(t1));
            t_exit = t_exit.min(t0.max(t1));
            if t_enter > t_exit {
                return None;
            }
        }
    }
    if t_exit < min_t {
        return None;
    }

    let start_t = if t_enter > 0.0 { t_enter + 1e-6 } else { 0.0 };
    let sx = ox + start_t * dx;
    let sy = oy + start_t * dy;
    let gx = (sx - min_x) / cell;
    let gy = (sy - min_y) / cell;
    let mut cx = (gx.floor() as isize).clamp(0, gcols - 1);
    let mut cy = (gy.floor() as isize).clamp(0, grows - 1);

    let (step_x, t_delta_x, mut t_max_x) = if dx > 1e-9 {
        let dt = cell / dx;
        (1isize, dt, start_t + ((cx as f64 + 1.0) - gx) * dt)
    } else if dx < -1e-9 {
        let dt = -cell / dx;
        (-1isize, dt, start_t + (gx - cx as f64) * dt)
    } else {
        (0, f64::INFINITY, f64::INFINITY)
    };
    let (step_y, t_delta_y, mut t_max_y) = if dy > 1e-9 {
        let dt = cell / dy;
        (1isize, dt, start_t + ((cy as f64 + 1.0) - gy) * dt)
    } else if dy < -1e-9 {
        let dt = -cell / dy;
        (-1isize, dt, start_t + (gy - cy as f64) * dt)
    } else {
        (0, f64::INFINITY, f64::INFINITY)
    };

    if start_t >= min_t && grid.state(cx as usize, cy as usize) == CellState::Occupied {
        let col = cx as usize;
        let row = cy as usize;
        return Some(GridRayHit {
            t: start_t,
            hit_x_face: (sx - min_x).abs() < 1e-3 || (sx - max_x).abs() < 1e-3,
            confidence: grid.confidence(col, row).max(0.0),
            is_fresh: grid.change_age(col, row).is_some_and(|a| a <= 2),
        });
    }

    for _ in 0..512 {
        let (t, hit_x_face) = if t_max_x < t_max_y {
            let t = t_max_x;
            t_max_x += t_delta_x;
            cx += step_x;
            (t, true)
        } else {
            let t = t_max_y;
            t_max_y += t_delta_y;
            cy += step_y;
            (t, false)
        };
        if t > t_exit {
            break;
        }
        if cx < 0 || cx >= gcols || cy < 0 || cy >= grows {
            break;
        }
        let col = cx as usize;
        let row = cy as usize;
        if t >= min_t && grid.state(col, row) == CellState::Occupied {
            return Some(GridRayHit {
                t,
                hit_x_face,
                confidence: grid.confidence(col, row).max(0.0),
                is_fresh: grid.change_age(col, row).is_some_and(|a| a <= 2),
            });
        }
    }
    None
}

fn project_tof_cell_world(
    scanner: Pose,
    tof_mount: tof::Mount,
    col: usize,
    row: usize,
    depth_mm: u16,
) -> Option<(f64, f64, f64)> {
    let [x_mm, y_mm, z_mm] = tof_mount.point(col, row, depth_mm)?;
    let (sin_b, cos_b) = scanner.heading_deg.to_radians().sin_cos();
    let wx = scanner.x_m + (y_mm / 1000.0) * sin_b + (x_mm / 1000.0) * cos_b;
    let wy = scanner.y_m + (y_mm / 1000.0) * cos_b - (x_mm / 1000.0) * sin_b;
    let wz = (z_mm / 1000.0).max(0.0);
    Some((wx, wy, wz))
}

struct LidarHits3d<'a> {
    mount: &'a Mount,
    overlay: &'a FpvOverlayState,
    samples: &'a [Sample],
    laser_height_m: f64,
    draw_drop_stems: bool,
}

/// The cylindrical raycasters use a single row. In Orbit the same horizontal
/// bearing can see over a box, so retain depth in both screen dimensions.
struct DepthBuffer {
    rect: Rect,
    cols: usize,
    rows: usize,
    values: Vec<f64>,
}

impl DepthBuffer {
    fn new(cam: &FpvCamera) -> Self {
        let rect = cam.rect;
        let cols = ((rect.width() / 3.).round() as usize).clamp(240, 1400);
        let rows = if cam.cylindrical {
            1
        } else {
            ((rect.height() / 3.).ceil() as usize).clamp(1, 900)
        };
        Self {
            rect,
            cols,
            rows,
            values: vec![f64::INFINITY; cols * rows],
        }
    }

    fn col_width(&self) -> f32 {
        self.rect.width() / self.cols as f32
    }

    fn cell(&self, p: Pos2) -> Pos2 {
        pos2(
            (p.x - self.rect.left()) / self.col_width(),
            (p.y - self.rect.top()) * self.rows as f32 / self.rect.height(),
        )
    }

    fn at(&self, p: Pos2) -> f64 {
        let c = self.cell(p);
        self.values
            [(c.y as usize).min(self.rows - 1) * self.cols + (c.x as usize).min(self.cols - 1)]
    }
}

fn draw_lidar_hits_3d(
    p: &Painter,
    cam: &FpvCamera,
    hits: LidarHits3d<'_>,
    depth_buf: &DepthBuffer,
) {
    let rect = cam.rect;
    for &sample in hits.samples {
        let RayKind::Hit {
            bearing_deg,
            range_m,
        } = hits.mount.classify(sample)
        else {
            continue;
        };
        if range_m <= 0.05 {
            continue;
        }
        let [hx, hy, hz] = hits.overlay.inspection.scan_point(
            hits.mount,
            hits.overlay.pose,
            hits.laser_height_m,
            bearing_deg,
            range_m,
        );
        if let Some((pt, depth)) = cam.project_world(hx, hy, hz)
            && rect.contains(pt)
            && depth <= depth_buf.at(pt) + 0.09
        {
            let rad = (3.4 / depth.clamp(0.45, 3.0)) as f32;
            let col_dot = if range_m < 0.35 {
                Color32::from_rgb(255, 118, 118)
            } else if range_m < 0.65 {
                Color32::from_rgb(255, 210, 112)
            } else {
                Color32::from_rgb(122, 248, 232)
            };
            if hits.draw_drop_stems
                && range_m < 1.25
                && let Some((floor_pt, _)) = cam.project_world(hx, hy, 0.0)
            {
                p.line_segment(
                    [pt, floor_pt],
                    Stroke::new(
                        1.0_f32,
                        Color32::from_rgba_unmultiplied(col_dot.r(), col_dot.g(), col_dot.b(), 58),
                    ),
                );
            }
            p.circle_filled(pt, rad.clamp(1.3, 4.2), col_dot);
        }
    }
}

fn draw_frontier_beacons_3d(
    p: &Painter,
    rect: Rect,
    cam: &FpvCamera,
    pose: Pose,
    candidates: &[CandidateView],
    depth_buf: &DepthBuffer,
) {
    for cand in candidates.iter().take(3) {
        let wx = cand.pose.x_m;
        let wy = cand.pose.y_m;
        if let Some((top_pt, depth)) = cam.project_world(wx, wy, 0.25)
            && rect.contains(top_pt)
            && depth <= depth_buf.at(top_pt) + 0.06
        {
            if let Some((base_pt, _)) = cam.project_world(wx, wy, 0.0) {
                p.line_segment(
                    [base_pt, top_pt],
                    Stroke::new(1.5_f32, Color32::from_rgba_unmultiplied(245, 198, 92, 180)),
                );
            }
            p.circle_filled(
                top_pt,
                10.0_f32,
                Color32::from_rgba_unmultiplied(245, 184, 72, 220),
            );
            p.circle_stroke(
                top_pt,
                10.0_f32,
                Stroke::new(1.2_f32, Color32::from_rgb(20, 28, 36)),
            );
            p.text(
                top_pt,
                Align2::CENTER_CENTER,
                cand.id.to_string(),
                FontId::monospace(10.5),
                Color32::from_rgb(16, 24, 32),
            );
            let dist_m = (wx - pose.x_m).hypot(wy - pose.y_m);
            p.text(
                pos2(top_pt.x, top_pt.y - 14.0),
                Align2::CENTER_BOTTOM,
                format!("{dist_m:.1}m"),
                FontId::monospace(9.5),
                Color32::from_rgb(255, 224, 152),
            );
        }
    }
}

fn draw_tof_cloud_3d(
    p: &Painter,
    rect: Rect,
    cam: &FpvCamera,
    scanner: Pose,
    tof: SensorTofView,
    depth_buf: &DepthBuffer,
) {
    let points = (0..8).flat_map(|row| {
        (0..8).filter_map(move |col| {
            let point = project_tof_cell_world(scanner, tof.mount, col, row, tof.raw_mm[row][col])?;
            Some((point.into(), tof.cell_kinds[row][col]))
        })
    });
    draw_depth_points(p, rect, cam, points, depth_buf);
}

fn draw_depth_points(
    p: &Painter,
    rect: Rect,
    cam: &FpvCamera,
    points: impl Iterator<Item = ([f64; 3], TerrainCellKind)>,
    depth_buf: &DepthBuffer,
) {
    let mut pts = Vec::with_capacity(128);
    for ([wx, wy, wz], kind) in points {
        if let Some((pt, depth)) = cam.project_world(wx, wy, wz)
            && rect.contains(pt)
            && depth <= depth_buf.at(pt) + 0.14
        {
            let floor_pt = cam.project_world(wx, wy, 0.).map(|(fp, _)| fp);
            pts.push((depth, wz, pt, floor_pt, kind));
        }
    }
    // Paint far -> near so nearer low/drop obstacles stay crisp over floor points.
    pts.sort_by(|a, b| b.0.total_cmp(&a.0));
    for (depth, wz, pt, floor_pt, kind) in pts {
        let r = (3.8 / depth.clamp(0.28, 2.2)) as f32;
        match kind {
            TerrainCellKind::Floor => {
                p.circle_filled(
                    pt,
                    r.clamp(2.0, 5.5),
                    Color32::from_rgba_unmultiplied(64, 212, 192, 145),
                );
            }
            TerrainCellKind::Low => {
                let col = Color32::from_rgb(255, 190, 76);
                if let Some(fp) = floor_pt {
                    p.line_segment(
                        [pt, fp],
                        Stroke::new(1.5_f32, Color32::from_rgba_unmultiplied(255, 190, 76, 175)),
                    );
                }
                let d = r.clamp(3.0, 6.8);
                p.add(eframe::egui::Shape::convex_polygon(
                    vec![
                        pos2(pt.x, pt.y - d),
                        pos2(pt.x + d, pt.y),
                        pos2(pt.x, pt.y + d),
                        pos2(pt.x - d, pt.y),
                    ],
                    col,
                    Stroke::new(1.0_f32, Color32::from_rgb(24, 20, 12)),
                ));
            }
            TerrainCellKind::Raised => {
                let col = Color32::from_rgb(138, 214, 255);
                if let Some(fp) = floor_pt {
                    p.line_segment(
                        [pt, fp],
                        Stroke::new(1.2_f32, Color32::from_rgba_unmultiplied(138, 214, 255, 130)),
                    );
                }
                p.circle_filled(pt, r.clamp(2.4, 5.5), col);
            }
            TerrainCellKind::Drop => {
                let col = Color32::from_rgb(255, 86, 86);
                let d = r.clamp(3.5, 7.2);
                p.line_segment(
                    [pos2(pt.x - d, pt.y - d), pos2(pt.x + d, pt.y + d)],
                    Stroke::new(2.0_f32, col),
                );
                p.line_segment(
                    [pos2(pt.x - d, pt.y + d), pos2(pt.x + d, pt.y - d)],
                    Stroke::new(2.0_f32, col),
                );
                p.circle_stroke(pt, d * 1.15, Stroke::new(1.2_f32, col));
            }
            TerrainCellKind::None => {
                // Raw depth fallback when tilt-based terrain classification is unavailable:
                // still highlight elevated points above the nominal floor plane.
                if wz > 0.035 {
                    let col = Color32::from_rgba_unmultiplied(166, 224, 246, 185);
                    if let Some(fp) = floor_pt {
                        p.line_segment(
                            [pt, fp],
                            Stroke::new(
                                1.0_f32,
                                Color32::from_rgba_unmultiplied(166, 224, 246, 95),
                            ),
                        );
                    }
                    p.circle_filled(pt, r.clamp(2.3, 5.0), col);
                } else {
                    p.circle_filled(
                        pt,
                        r.clamp(2.0, 4.4),
                        Color32::from_rgba_unmultiplied(84, 198, 202, 145),
                    );
                }
            }
        }
    }
}

fn draw_landmarks_3d(
    p: &Painter,
    rect: Rect,
    cam: &FpvCamera,
    landmarks: &[SensorLandmark],
    depth_buf: &DepthBuffer,
) {
    for lm in landmarks {
        let base_col = if lm.low_obstacle {
            Color32::from_rgb(255, 180, 78)
        } else {
            Color32::from_rgb(206, 152, 245)
        };
        if let Some((top_pt, depth)) = cam.project_world(lm.x_m, lm.y_m, 0.22)
            && rect.contains(top_pt)
            && depth <= depth_buf.at(top_pt) + 0.14
        {
            // Draw ground footprint ring around the landmark radius.
            let r = lm.radius_m.clamp(0.05, 0.45);
            let segs = 12usize;
            for i in 0..segs {
                let a0 = (i as f64 / segs as f64) * std::f64::consts::TAU;
                let a1 = ((i + 1) as f64 / segs as f64) * std::f64::consts::TAU;
                let p0 = (lm.x_m + r * a0.cos(), lm.y_m + r * a0.sin(), 0.01);
                let p1 = (lm.x_m + r * a1.cos(), lm.y_m + r * a1.sin(), 0.01);
                cam.draw_segment(
                    p,
                    p0,
                    p1,
                    Stroke::new(
                        1.4_f32,
                        Color32::from_rgba_unmultiplied(
                            base_col.r(),
                            base_col.g(),
                            base_col.b(),
                            185,
                        ),
                    ),
                );
            }
            if let Some((floor_pt, _)) = cam.project_world(lm.x_m, lm.y_m, 0.01) {
                p.line_segment(
                    [floor_pt, top_pt],
                    Stroke::new(
                        1.4_f32,
                        Color32::from_rgba_unmultiplied(
                            base_col.r(),
                            base_col.g(),
                            base_col.b(),
                            170,
                        ),
                    ),
                );
            }
            p.circle_filled(top_pt, 4.0_f32, base_col);
            p.text(
                pos2(top_pt.x, top_pt.y - 7.0),
                Align2::CENTER_BOTTOM,
                &lm.name,
                FontId::monospace(9.5),
                base_col,
            );
        }
    }
}

fn draw_fusion_points_3d(
    p: &Painter,
    rect: Rect,
    cam: &FpvCamera,
    points: &[SensorFusionPoint],
    depth_buf: &DepthBuffer,
) {
    // Allow 10 cm behind the quantized occupancy wall column so floor-hugging low
    // obstacles sitting flush against a wall cell are not hidden by cell quantization.
    const WALL_OCCLUSION_MARGIN_M: f64 = 0.10;
    for pt in points {
        let z = if pt.is_drop {
            0.015
        } else {
            pt.z_m.clamp(0.03, 0.25)
        };
        let Some((scr, depth)) = cam.project_world(pt.x_m, pt.y_m, z) else {
            continue;
        };
        if !(rect.left()..=rect.right()).contains(&scr.x) {
            continue;
        }
        if depth > depth_buf.at(scr) + WALL_OCCLUSION_MARGIN_M {
            continue;
        }
        if pt.is_drop {
            let below_viewport = scr.y > rect.bottom();
            if scr.y < rect.top() {
                continue;
            }
            let draw_pt = if below_viewport {
                pos2(scr.x, rect.bottom() - 14.0)
            } else {
                scr
            };
            let r = 6.0_f32;
            let tri = vec![
                pos2(draw_pt.x, draw_pt.y - r),
                pos2(draw_pt.x - r * 0.9, draw_pt.y + r * 0.75),
                pos2(draw_pt.x + r * 0.9, draw_pt.y + r * 0.75),
            ];
            p.add(Shape::convex_polygon(
                tri,
                Color32::from_rgba_unmultiplied(245, 72, 72, 235),
                Stroke::new(1.2_f32, Color32::from_rgb(255, 224, 224)),
            ));
            if below_viewport {
                p.text(
                    pos2(draw_pt.x, draw_pt.y - r - 2.0),
                    Align2::CENTER_BOTTOM,
                    "DROP",
                    FontId::monospace(8.5),
                    Color32::from_rgb(255, 168, 168),
                );
            }
        } else {
            if !rect.contains(scr) {
                continue;
            }
            if let Some((floor_pt, _)) = cam.project_world(pt.x_m, pt.y_m, 0.005) {
                p.line_segment(
                    [floor_pt, scr],
                    Stroke::new(1.4_f32, Color32::from_rgba_unmultiplied(255, 168, 56, 170)),
                );
            }
            let r = 5.0_f32;
            let diamond = vec![
                pos2(scr.x, scr.y - r),
                pos2(scr.x + r, scr.y),
                pos2(scr.x, scr.y + r),
                pos2(scr.x - r, scr.y),
            ];
            p.add(Shape::convex_polygon(
                diamond,
                Color32::from_rgba_unmultiplied(255, 168, 48, 230),
                Stroke::new(1.2_f32, Color32::from_rgb(255, 240, 200)),
            ));
        }
    }
}

/// Express the virtual camera in rover coordinates at unit focal length.
/// Cylindrical tilt translates the horizon. Orbit needs the full rotation.
fn chase_body_camera(
    cam: &FpvCamera,
    pose: Pose,
    support: Option<mouse_sim::terrain::Attitude>,
) -> (FpvCamera, rover::View) {
    let yaw_rad = cam.yaw_rad - pose.heading_deg.to_radians();
    let back_m = (cam.pos_x - pose.x_m).hypot(cam.pos_y - pose.y_m);
    let (sin, cos) = yaw_rad.sin_cos();
    let local = FpvCamera {
        pos_x: -sin * back_m,
        pos_y: -cos * back_m,
        yaw_rad,
        pitch_rad: if cam.cylindrical { 0. } else { cam.pitch_rad },
        focal_px: 1.0,
        rect: Rect::ZERO,
        hfov_rad: SYNTH_MAX_HFOV_DEG.to_radians(),
        ..*cam
    };
    let view = rover::View::Chase {
        yaw_rad: yaw_rad as f32,
        back_m: back_m as f32,
        height_m: cam.pos_z as f32,
        perspective_pitch: (!cam.cylindrical).then_some(cam.pitch_rad as f32),
        support,
    };
    (local, view)
}

fn draw_vehicle_layer(
    p: &Painter,
    cam: &FpvCamera,
    overlay: &FpvOverlayState,
    mount: &Mount,
    height: f64,
) {
    if overlay.camera_view == SensorCameraView::FirstPerson {
        draw_steering_guides(p, cam, overlay);
        return;
    }
    if !overlay.inspection.layers.clearance && overlay.camera_view != SensorCameraView::Orbit {
        draw_steering_guides(p, cam, overlay);
    }
    overlay.inspection.paint(
        p,
        overlay.pose,
        false,
        |points| {
            if cam.cylindrical {
                points
                    .iter()
                    .map(|&[x, y, z]| cam.project_world(x, y, z).map(|(pt, _)| pt))
                    .collect::<Option<Vec<_>>>()
                    .unwrap_or_default()
            } else {
                cam.project_polygon(points)
                    .into_iter()
                    .map(|(pt, _)| pt)
                    .collect()
            }
        },
        |[x, y, z], [a, b, c], stroke| cam.draw_segment(p, (x, y, z), (a, b, c), stroke),
    );
    draw_chase_rover_chassis(p, cam, overlay, mount, height);
}

fn draw_chase_rover_chassis(
    p: &Painter,
    cam: &FpvCamera,
    overlay: &FpvOverlayState,
    mount: &Mount,
    laser_height_m: f64,
) {
    let pose = overlay.pose;
    let (local, view) = chase_body_camera(cam, pose, overlay.inspection.support);
    rover::draw(
        p,
        view,
        if cam.cylindrical {
            pos2(cam.rect.center().x, cam.horizon_y())
        } else {
            cam.rect.center()
        },
        cam.focal_px as f32,
        0.0,
        |point| {
            let [x, y, z] = overlay.inspection.level(point);
            local.project_world(x, y, z)
        },
    );

    // The ring marks the active scan plane, including older recorded mounts.
    let point = |i: i32| {
        let angle = f64::from(i) * std::f64::consts::TAU / 24.0;
        let [x, y, z] = overlay.inspection.level([
            mount.right_offset_m + rover::LASER_RADIUS_M * angle.cos(),
            mount.forward_offset_m + rover::LASER_RADIUS_M * angle.sin(),
            laser_height_m,
        ]);
        let [x, y] = depth::world_xy(pose, [x, y]);
        (x, y, z)
    };
    let stroke = Stroke::new(1.3_f32, Color32::from_rgb(122, 248, 232));
    for i in 0..24 {
        cam.draw_segment(p, point(i), point(i + 1), stroke);
    }
}

fn draw_grid_columns(
    p: &Painter,
    cam: &FpvCamera,
    grid: &OccupancyGrid,
    col_w: f32,
    depth_buf: &mut [f64],
) {
    let rect = cam.rect;
    let cols = depth_buf.len();
    for (col, depth_slot) in depth_buf.iter_mut().enumerate() {
        let theta = (((col as f64 + 0.5) / cols as f64) - 0.5) * cam.hfov_rad;
        let (ray_dx, ray_dy) = (cam.yaw_rad + theta).sin_cos();
        let Some(hit) = cast_grid_ray(grid, cam.pos_x, cam.pos_y, ray_dx, ray_dy, 0.04, 5.5) else {
            continue;
        };
        *depth_slot = hit.t;

        let Some(y_bot) = cam.project_column_y(hit.t, 0.0) else {
            continue;
        };
        let Some(y_top) = cam.project_column_y(hit.t, SENSOR_WALL_HEIGHT_M) else {
            continue;
        };
        let top = y_top.min(y_bot).max(rect.top());
        let bot = y_bot.max(y_top).min(rect.bottom());
        if bot <= top {
            continue;
        }

        let face_shade = if hit.hit_x_face { 0.96_f32 } else { 0.78_f32 };
        let fog = (-0.28 * hit.t).exp().clamp(0.22, 1.0) as f32;
        let factor = face_shade * (0.32 + 0.68 * fog) * (0.68 + 0.32 * hit.confidence);
        let (br, bg, bb) = if hit.is_fresh {
            (72.0_f32, 178.0_f32, 192.0_f32)
        } else {
            (66.0_f32, 128.0_f32, 158.0_f32)
        };
        let fill = Color32::from_rgb(
            (12.0 + (br * factor - 12.0).max(0.0)).clamp(0.0, 255.0) as u8,
            (22.0 + (bg * factor - 22.0).max(0.0)).clamp(0.0, 255.0) as u8,
            (32.0 + (bb * factor - 32.0).max(0.0)).clamp(0.0, 255.0) as u8,
        );
        let x0 = rect.left() + col as f32 * col_w;
        let x1 = (x0 + col_w + 0.4).min(rect.right());
        p.rect_filled(
            Rect::from_min_max(pos2(x0, top), pos2(x1, bot)),
            0.0_f32,
            fill,
        );

        if y_top >= rect.top() && y_top <= rect.bottom() {
            let trim = if hit.is_fresh {
                Color32::from_rgb(132, 248, 238)
            } else {
                Color32::from_rgb(112, 196, 218)
            };
            p.rect_filled(
                Rect::from_min_max(
                    pos2(x0, (y_top - 0.8).max(rect.top())),
                    pos2(x1, (y_top + 0.9).min(rect.bottom())),
                ),
                0.0_f32,
                trim,
            );
        }
        if y_bot >= rect.top() && y_bot <= rect.bottom() {
            p.rect_filled(
                Rect::from_min_max(
                    pos2(x0, (y_bot - 0.8).max(rect.top())),
                    pos2(x1, (y_bot + 0.4).min(rect.bottom())),
                ),
                0.0_f32,
                Color32::from_rgba_unmultiplied(8, 14, 22, 195),
            );
        }
    }
}

fn draw_room_columns(
    p: &Painter,
    cam: &FpvCamera,
    segs: &[WallSeg],
    col_w: f32,
    any_depth_buf: &mut [f64],
    tall_depth_buf: &mut [f64],
) {
    let rect = cam.rect;
    let cols = any_depth_buf.len();
    let mut hits: Vec<(f64, WallSeg)> = Vec::with_capacity(12);
    let mut visible: Vec<(f64, WallSeg, f32, f32, f32, f32)> = Vec::with_capacity(6);

    for col in 0..cols {
        let theta = (((col as f64 + 0.5) / cols as f64) - 0.5) * cam.hfov_rad;
        let (ray_dx, ray_dy) = (cam.yaw_rad + theta).sin_cos();
        hits.clear();
        for seg in segs {
            if let Some(t) = intersect_ray_segment(cam.pos_x, cam.pos_y, ray_dx, ray_dy, seg) {
                hits.push((t, *seg));
            }
        }
        // Sort near -> far first to cull completely occluded back faces and walls behind taller walls.
        hits.sort_by(|a, b| a.0.total_cmp(&b.0));
        if let Some(&(near_t, _)) = hits.first() {
            any_depth_buf[col] = near_t;
        }

        visible.clear();
        let mut cov_top = f32::INFINITY;
        let mut cov_bot = f32::NEG_INFINITY;
        for &(t, seg) in &hits {
            if seg.height_m >= 0.45 && t < tall_depth_buf[col] {
                tall_depth_buf[col] = t;
            }
            let Some(y_bot) = cam.project_column_y(t, 0.0) else {
                continue;
            };
            let Some(y_top) = cam.project_column_y(t, seg.height_m) else {
                continue;
            };
            let top = y_top.min(y_bot).max(rect.top());
            let bot = y_bot.max(y_top).min(rect.bottom());
            if bot <= top {
                continue;
            }
            if top >= cov_top - 0.5 && bot <= cov_bot + 0.5 {
                continue;
            }
            visible.push((t, seg, top, bot, y_top, y_bot));
            if top < cov_top {
                cov_top = top;
            }
            if bot > cov_bot {
                cov_bot = bot;
            }
            if cov_top <= rect.top() && cov_bot >= rect.bottom() {
                break;
            }
        }

        let x0 = rect.left() + col as f32 * col_w;
        let x1 = (x0 + col_w + 0.4).min(rect.right());
        // Draw surviving visible spans far -> near using exact-column rects (zero cap bleed).
        for &(t, seg, top, bot, y_top, y_bot) in visible.iter().rev() {
            let fill = shade_wall_color(seg.kind, seg.shade, t);
            p.rect_filled(
                Rect::from_min_max(pos2(x0, top), pos2(x1, bot)),
                0.0_f32,
                fill,
            );

            // Crisp top trim highlight & floor baseboard strip for clear 3D readability.
            if y_top >= rect.top() && y_top <= rect.bottom() {
                p.rect_filled(
                    Rect::from_min_max(
                        pos2(x0, (y_top - 0.8).max(rect.top())),
                        pos2(x1, (y_top + 0.9).min(rect.bottom())),
                    ),
                    0.0_f32,
                    seg.kind.edge_rgb(),
                );
            }
            if y_bot >= rect.top() && y_bot <= rect.bottom() {
                p.rect_filled(
                    Rect::from_min_max(
                        pos2(x0, (y_bot - 0.8).max(rect.top())),
                        pos2(x1, (y_bot + 0.4).min(rect.bottom())),
                    ),
                    0.0_f32,
                    Color32::from_rgba_unmultiplied(10, 16, 24, 185),
                );
            }
        }
    }
}

/// Render a 60 FPS perspective 3D view of Mouse's live or recorded sensor belief world:
/// extruded SLAM occupancy walls, explored vs unknown floor grid, live LiDAR laser hits,
/// 3D 8×8 front ToF depth cloud, landmarks, frontier beacons, optional 3rd-person chassis,
/// and the shared AR driving windshield overlay.
pub fn render_sensor_fpv_3d(
    painter: &Painter,
    rect: Rect,
    scene: &SensorWorldScene<'_>,
    overlay: &FpvOverlayState,
) {
    let p = painter.with_clip_rect(rect);
    let rear_clearance = if overlay.camera_view == SensorCameraView::Chase {
        let yaw_rad = (overlay.pose.heading_deg + f64::from(overlay.gimbal_pan_deg)).to_radians();
        let (sin_y, cos_y) = yaw_rad.sin_cos();
        cast_grid_ray(
            scene.grid,
            overlay.pose.x_m,
            overlay.pose.y_m,
            -sin_y,
            -cos_y,
            0.05,
            CHASE_CAM_BACK_M + 0.12,
        )
        .map(|h| h.t)
    } else {
        None
    };
    let cam = FpvCamera::for_overlay(overlay, rear_clearance, rect);

    // 1. Background sky + dark floor split at the perspective horizon.
    let horizon_y = cam.horizon_y().clamp(rect.top(), rect.bottom());
    p.rect_filled(
        Rect::from_min_max(rect.min, pos2(rect.right(), horizon_y)),
        0.0_f32,
        Color32::from_rgb(7, 13, 21),
    );
    p.rect_filled(
        Rect::from_min_max(pos2(rect.left(), horizon_y), rect.max),
        0.0_f32,
        Color32::from_rgb(13, 22, 32),
    );
    p.rect_filled(
        Rect::from_min_max(
            pos2(rect.left(), (horizon_y - 16.0).max(rect.top())),
            pos2(rect.right(), (horizon_y + 20.0).min(rect.bottom())),
        ),
        0.0_f32,
        Color32::from_rgba_unmultiplied(28, 62, 82, 38),
    );

    // 2. Perspective 0.25 m floor grid highlighting explored Free space vs Unknown darkness.
    let step_m = 0.25_f64;
    let span_cells = 14i32; // ±3.5 m around rover
    let base_gx = (overlay.pose.x_m / step_m).round() as i32;
    let base_gy = (overlay.pose.y_m / step_m).round() as i32;
    let free_minor = Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(56, 156, 160, 88));
    let free_major = Stroke::new(1.1_f32, Color32::from_rgba_unmultiplied(84, 206, 198, 128));
    let unk_stroke = Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(44, 66, 84, 34));

    for gx in (base_gx - span_cells)..=(base_gx + span_cells) {
        let wx = f64::from(gx) * step_m;
        let is_major = gx % 4 == 0;
        for gy in (base_gy - span_cells)..(base_gy + span_cells) {
            let y0 = f64::from(gy) * step_m;
            let y1 = y0 + step_m;
            let st = match scene.grid.state_at(wx, 0.5 * (y0 + y1)) {
                Some(CellState::Free) => {
                    if is_major {
                        free_major
                    } else {
                        free_minor
                    }
                }
                _ => unk_stroke,
            };
            cam.draw_segment(&p, (wx, y0, 0.0), (wx, y1, 0.0), st);
        }
    }
    for gy in (base_gy - span_cells)..=(base_gy + span_cells) {
        let wy = f64::from(gy) * step_m;
        let is_major = gy % 4 == 0;
        for gx in (base_gx - span_cells)..(base_gx + span_cells) {
            let x0 = f64::from(gx) * step_m;
            let x1 = x0 + step_m;
            let st = match scene.grid.state_at(0.5 * (x0 + x1), wy) {
                Some(CellState::Free) => {
                    if is_major {
                        free_major
                    } else {
                        free_minor
                    }
                }
                _ => unk_stroke,
            };
            cam.draw_segment(&p, (x0, wy, 0.0), (x1, wy, 0.0), st);
        }
    }

    // 3. Draw the grid and retain wall depths for the marker pass.
    let mut depth_buf = DepthBuffer::new(&cam);
    if cam.cylindrical {
        draw_grid_columns(
            &p,
            &cam,
            scene.grid,
            depth_buf.col_width(),
            &mut depth_buf.values,
        );
    } else {
        orbit::draw_grid(&p, &cam, scene.grid, &mut depth_buf);
    }

    // 4. Keep the steering guides on the floor and hazard markers above the body.
    draw_vehicle_layer(&p, &cam, overlay, scene.mount, scene.laser_height_m);

    // 5. 3D 8×8 front & rear ToF depth clouds (floor / low obstacle / raised / drop).
    let scanner = overlay
        .inspection
        .optics
        .as_ref()
        .map_or(scene.mount, |o| &o.laser)
        .scanner_pose(overlay.pose);
    if let Some(tof_view) = scene.tof {
        draw_tof_cloud_3d(&p, rect, &cam, scanner, tof_view, &depth_buf);
    }
    if let Some(rear_view) = scene.rear_tof {
        draw_tof_cloud_3d(&p, rect, &cam, scanner, rear_view, &depth_buf);
    }

    // 6. Depth-buffered live 360° LiDAR scan hits at true laser mount height.
    draw_lidar_hits_3d(
        &p,
        &cam,
        LidarHits3d {
            mount: scene.mount,
            overlay,
            samples: scene.samples,
            laser_height_m: scene.laser_height_m,
            draw_drop_stems: true,
        },
        &depth_buf,
    );

    // 7. Named landmarks, tracked low obstacles & live fused ToF hazard markers.
    draw_landmarks_3d(&p, rect, &cam, scene.landmarks, &depth_buf);
    draw_fusion_points_3d(&p, rect, &cam, scene.fusion_points, &depth_buf);

    // 8. Frontier viewpoint beacons (`A`, `B`, `C`).
    draw_frontier_beacons_3d(&p, rect, &cam, overlay.pose, scene.candidates, &depth_buf);

    // 9. Compass and clearance HUD.
    draw_reflex_evidence(&p, rect, &cam, overlay);
    draw_fpv_hud(&p, rect, overlay);
}

/// Compute the bottom-left corner Picture-in-Picture rect for live camera video inside
/// `Sensors 3D`, preserving the rotated texture's aspect ratio. Returns `None` if the
/// parent viewport is too small to host a legible inset.
pub fn camera_pip_rect(parent: Rect, texture_size: Option<[usize; 2]>) -> Option<Rect> {
    if parent.width() < 260.0 || parent.height() < 200.0 {
        return None;
    }
    let aspect = texture_size.map_or(4.0_f32 / 3.0_f32, |[w, h]| {
        (w.max(1) as f32) / (h.max(1) as f32)
    });
    let max_w = (parent.width() * 0.24).clamp(132.0, 340.0);
    let max_h = (parent.height() * 0.36).clamp(108.0, 290.0);
    let (draw_w, draw_h) = if max_w / max_h > aspect {
        (max_h * aspect, max_h)
    } else {
        (max_w, max_w / aspect)
    };
    let pad = 12.0_f32;
    let header_h = 18.0_f32;
    let total_w = draw_w + 4.0;
    let total_h = draw_h + header_h + 4.0;
    Some(Rect::from_min_size(
        pos2(parent.left() + pad, parent.bottom() - pad - total_h),
        eframe::egui::vec2(total_w, total_h),
    ))
}

/// Paint a crisp corner live-camera Picture-in-Picture inset inside `Sensors 3D`.
pub fn draw_camera_pip(
    painter: &Painter,
    pip_rect: Rect,
    texture: Option<(TextureId, [usize; 2])>,
    status_text: Option<&str>,
    fps: Option<f32>,
) {
    let p = painter.with_clip_rect(pip_rect);
    p.rect_filled(
        pip_rect,
        6.0_f32,
        Color32::from_rgba_unmultiplied(10, 18, 28, 224),
    );

    let header_h = 18.0_f32;
    let header_label = match fps {
        Some(f) if f > 0.1 => format!("CAM PiP · {f:.0} FPS"),
        _ => "CAM PiP".to_owned(),
    };
    p.text(
        pos2(pip_rect.left() + 7.0, pip_rect.top() + 3.0),
        Align2::LEFT_TOP,
        header_label,
        FontId::monospace(9.5),
        Color32::from_rgb(105, 227, 206),
    );
    p.text(
        pos2(pip_rect.right() - 7.0, pip_rect.top() + 3.0),
        Align2::RIGHT_TOP,
        "F / P",
        FontId::monospace(9.0),
        Color32::from_rgb(132, 152, 170),
    );

    let img_rect = Rect::from_min_max(
        pos2(pip_rect.left() + 2.0, pip_rect.top() + header_h + 2.0),
        pos2(pip_rect.right() - 2.0, pip_rect.bottom() - 2.0),
    );
    if let Some((tex_id, _)) = texture {
        p.image(
            tex_id,
            img_rect,
            Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)),
            Color32::WHITE,
        );
    } else {
        p.rect_filled(img_rect, 3.0_f32, Color32::from_rgb(8, 14, 21));
        p.text(
            img_rect.center(),
            Align2::CENTER_CENTER,
            status_text.unwrap_or("Waiting for camera..."),
            FontId::monospace(9.5),
            Color32::from_rgb(142, 162, 180),
        );
    }

    p.rect_stroke(
        pip_rect,
        6.0_f32,
        Stroke::new(1.2_f32, Color32::from_rgba_unmultiplied(78, 134, 156, 205)),
        StrokeKind::Inside,
    );
}

/// Render a 60 FPS perspective 3D forward-facing driver's-eye view of the simulated
/// `DynamicRoom`, live LiDAR hit ring, frontier viewpoint beacons, and AR steering HUD.
pub fn render_sim_fpv_3d(
    painter: &Painter,
    rect: Rect,
    room: &DynamicRoom,
    mount: &Mount,
    samples: &[Sample],
    candidates: &[CandidateView],
    overlay: &FpvOverlayState,
) {
    render_sim_scene(painter, rect, room, mount, samples, candidates, overlay);
    draw_fpv_hud(&painter.with_clip_rect(rect), rect, overlay);
}

/// Project recorded trial annotations with the same lens as the orbit scene.
pub(crate) fn orbit_projector(
    pose: Pose,
    orbit: Orbit,
    rect: Rect,
) -> impl Fn([f64; 3]) -> Option<Pos2> {
    let cam = FpvCamera::for_orbit(pose, orbit, rect);
    move |[x, y, z]| cam.project_world(x, y, z).map(|(p, _)| p)
}

/// Scene without live driving instruments for the paused inspector.
pub(crate) fn render_sim_scene(
    painter: &Painter,
    rect: Rect,
    room: &DynamicRoom,
    mount: &Mount,
    samples: &[Sample],
    candidates: &[CandidateView],
    overlay: &FpvOverlayState,
) {
    let p = painter.with_clip_rect(rect);
    let segs = collect_room_segments(room);
    let laser_height_m = overlay
        .inspection
        .optics
        .as_ref()
        .map_or(LIDAR_HEIGHT_M, |o| o.height_m);
    let rear_clearance = if overlay.camera_view == SensorCameraView::Chase {
        let yaw_rad = (overlay.pose.heading_deg + f64::from(overlay.gimbal_pan_deg)).to_radians();
        let (sin_y, cos_y) = yaw_rad.sin_cos();
        segs.iter()
            .filter_map(|seg| {
                intersect_ray_segment(overlay.pose.x_m, overlay.pose.y_m, -sin_y, -cos_y, seg)
            })
            .fold(None, |acc: Option<f64>, t| {
                Some(acc.map_or(t, |cur| cur.min(t)))
            })
    } else {
        None
    };
    let cam = FpvCamera::for_overlay(overlay, rear_clearance, rect);

    // 1. Background ceiling / sky + floor split at the perspective horizon.
    let horizon_y = cam.horizon_y().clamp(rect.top(), rect.bottom());
    p.rect_filled(
        Rect::from_min_max(rect.min, pos2(rect.right(), horizon_y)),
        0.0_f32,
        Color32::from_rgb(9, 16, 25),
    );
    p.rect_filled(
        Rect::from_min_max(pos2(rect.left(), horizon_y), rect.max),
        0.0_f32,
        Color32::from_rgb(16, 28, 39),
    );
    // Subtle horizon glow band.
    p.rect_filled(
        Rect::from_min_max(
            pos2(rect.left(), (horizon_y - 18.0).max(rect.top())),
            pos2(rect.right(), (horizon_y + 22.0).min(rect.bottom())),
        ),
        0.0_f32,
        Color32::from_rgba_unmultiplied(32, 64, 86, 42),
    );

    // 2. Perspective 0.25 m floor grid clipped to room bounds.
    let min_x = (f64::from(room.outer_min[0]) * 4.0).floor() as i32;
    let max_x = (f64::from(room.outer_max[0]) * 4.0).ceil() as i32;
    let min_y = (f64::from(room.outer_min[1]) * 4.0).floor() as i32;
    let max_y = (f64::from(room.outer_max[1]) * 4.0).ceil() as i32;
    let grid_stroke = Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(64, 118, 138, 65));
    let major_stroke = Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(92, 162, 182, 95));
    for gx in min_x..=max_x {
        let wx = f64::from(gx) * 0.25;
        let st = if gx % 4 == 0 {
            major_stroke
        } else {
            grid_stroke
        };
        cam.draw_segment(
            &p,
            (wx, f64::from(room.outer_min[1]), 0.0),
            (wx, f64::from(room.outer_max[1]), 0.0),
            st,
        );
    }
    for gy in min_y..=max_y {
        let wy = f64::from(gy) * 0.25;
        let st = if gy % 4 == 0 {
            major_stroke
        } else {
            grid_stroke
        };
        cam.draw_segment(
            &p,
            (f64::from(room.outer_min[0]), wy, 0.0),
            (f64::from(room.outer_max[0]), wy, 0.0),
            st,
        );
    }

    // 3. Only the cylindrical approximation needs separate tall-wall depths
    // for raised beacons. Perspective checks each beacon at its actual height.
    let mut any_depth_buf = DepthBuffer::new(&cam);
    let mut tall_depth_buf = cam.cylindrical.then(|| DepthBuffer::new(&cam));
    if let Some(tall) = &mut tall_depth_buf {
        draw_room_columns(
            &p,
            &cam,
            &segs,
            any_depth_buf.col_width(),
            &mut any_depth_buf.values,
            &mut tall.values,
        );
        fixtures::draw_columns(&p, &cam, room, &mut any_depth_buf);
    } else {
        orbit::draw_room(&p, &cam, &segs, &mut any_depth_buf, room.fixtures());
    }

    if let Some((drive, arcs)) = &overlay.inspection.destination {
        crate::drive::paint(&p, drive, false, *arcs, |[x, y]| {
            let z = room
                .fixtures()
                .filter(|s| s.kind == mouse_sim::depth::Fixture::Ramp && s.contains([x, y]))
                .map(|s| s.height(y))
                .next()
                .unwrap_or(0.);
            let (pt, depth) = cam.project_world(x, y, z + 0.008)?;
            (rect.contains(pt) && depth <= any_depth_buf.at(pt) + 0.015).then_some(pt)
        });
    }
    // 4. Keep the steering guides on the floor and sensor markers above the body.
    draw_vehicle_layer(&p, &cam, overlay, mount, laser_height_m);

    // 5. Depth-buffered LiDAR hits at the simulated rig height.
    draw_lidar_hits_3d(
        &p,
        &cam,
        LidarHits3d {
            mount,
            overlay,
            samples,
            laser_height_m,
            draw_drop_stems: false,
        },
        &any_depth_buf,
    );

    if let Some(obs) = &overlay.inspection.depth {
        draw_depth_points(&p, rect, &cam, obs.points.iter().copied(), &any_depth_buf);
    }
    if overlay.inspection.layers.clearance && overlay.camera_view != SensorCameraView::FirstPerson {
        fixtures::contacts(&p, &cam, room, overlay.pose);
    }
    // 6. Floating frontier viewpoint beacons (`A`, `B`, `C`) clipped behind walls.
    draw_frontier_beacons_3d(
        &p,
        rect,
        &cam,
        overlay.pose,
        candidates,
        tall_depth_buf.as_ref().unwrap_or(&any_depth_buf),
    );

    draw_reflex_evidence(&p, rect, &cam, overlay);
}

/// Render the live 30 fps rover MJPEG video frame letterboxed cleanly into `rect`,
/// topped with the shared AR steering trajectory, compass tape, and Soft-Wall HUD.
pub fn render_live_camera_fpv(
    painter: &Painter,
    rect: Rect,
    texture: Option<(TextureId, [usize; 2])>,
    error: Option<&str>,
    overlay: &FpvOverlayState,
) {
    let p = painter.with_clip_rect(rect);
    p.rect_filled(rect, 0.0_f32, Color32::from_rgb(9, 15, 22));

    let img_rect = if let Some((tex_id, [w, h])) = texture {
        let aspect = (w.max(1) as f32) / (h.max(1) as f32);
        let box_aspect = (rect.width() / rect.height().max(1.0)).max(0.01);
        let (draw_w, draw_h) = if box_aspect > aspect {
            (rect.height() * aspect, rect.height())
        } else {
            (rect.width(), rect.width() / aspect)
        };
        let target = Rect::from_center_size(rect.center(), eframe::egui::vec2(draw_w, draw_h));
        p.image(
            tex_id,
            target,
            Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)),
            Color32::WHITE,
        );
        target
    } else {
        let msg = error.unwrap_or("Waiting for live FPV camera stream (/stream.mjpg)...");
        p.text(
            rect.center(),
            Align2::CENTER_CENTER,
            msg,
            FontId::monospace(13.0),
            Color32::from_rgb(162, 182, 199),
        );
        rect
    };

    let cam = FpvCamera::from_pose(
        overlay.pose,
        overlay.gimbal_pan_deg,
        overlay.gimbal_tilt_deg,
        overlay.camera_geom,
        img_rect,
    );
    draw_steering_guides(&p, &cam, overlay);
    draw_reflex_evidence(&p, img_rect, &cam, overlay);
    draw_fpv_hud(&p, img_rect, overlay);
}

/// Render the external overhead arena camera frame letterboxed cleanly into `rect`,
/// topped with a compact non-clipping status pill and optional driving/reflex safety HUD.
pub fn render_arena_camera_fpv(
    painter: &Painter,
    rect: Rect,
    texture: Option<(TextureId, [usize; 2])>,
    status_pill: &str,
    error: Option<&str>,
    overlay: Option<&FpvOverlayState>,
) {
    let p = painter.with_clip_rect(rect);
    p.rect_filled(rect, 0.0_f32, Color32::from_rgb(9, 15, 22));

    let frame_rect = if let Some((tex_id, [w, h])) = texture {
        let aspect = (w.max(1) as f32) / (h.max(1) as f32);
        let box_aspect = (rect.width() / rect.height().max(1.0)).max(0.01);
        let (draw_w, draw_h) = if box_aspect > aspect {
            (rect.height() * aspect, rect.height())
        } else {
            (rect.width(), rect.width() / aspect)
        };
        let target = Rect::from_center_size(rect.center(), eframe::egui::vec2(draw_w, draw_h));
        p.image(
            tex_id,
            target,
            Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)),
            Color32::WHITE,
        );
        target
    } else {
        let msg = error.unwrap_or("Waiting for overhead arena camera (mouse-arena --frames)...");
        let wrap_w = (rect.width() - 32.0).max(120.0);
        let galley = p.layout(
            msg.to_owned(),
            FontId::monospace(12.5),
            Color32::from_rgb(162, 182, 199),
            wrap_w,
        );
        p.galley(
            pos2(
                rect.center().x - galley.size().x * 0.5,
                rect.center().y - galley.size().y * 0.5,
            ),
            galley,
            Color32::WHITE,
        );
        rect
    };

    // Compact top-left status pill clamped cleanly inside `frame_rect`.
    let max_pill_w = (frame_rect.width() - 20.0).max(60.0);
    let galley = p.layout(
        status_pill.to_owned(),
        FontId::monospace(10.5),
        Color32::from_rgb(206, 238, 232),
        (max_pill_w - 14.0).max(40.0),
    );
    let pill_w = (galley.size().x + 14.0).min(max_pill_w);
    let pill_h = galley.size().y + 8.0;
    let pill_rect = Rect::from_min_size(
        pos2(frame_rect.left() + 10.0, frame_rect.top() + 10.0),
        eframe::egui::vec2(pill_w, pill_h),
    );
    p.rect_filled(
        pill_rect,
        4.0_f32,
        Color32::from_rgba_unmultiplied(10, 17, 24, 210),
    );
    p.rect_stroke(
        pill_rect,
        4.0_f32,
        Stroke::new(1.0_f32, Color32::from_rgb(56, 80, 100)),
        StrokeKind::Inside,
    );
    p.with_clip_rect(pill_rect).galley(
        pos2(pill_rect.left() + 7.0, pill_rect.top() + 4.0),
        galley,
        Color32::WHITE,
    );

    // Always surface active errors visibly even when a texture is present (e.g. bridge error).
    if texture.is_some()
        && let Some(err_msg) = error
    {
        let err_galley = p.layout(
            err_msg.to_owned(),
            FontId::monospace(10.5),
            Color32::from_rgb(255, 192, 112),
            (max_pill_w - 14.0).max(40.0),
        );
        let err_rect = Rect::from_min_size(
            pos2(frame_rect.left() + 10.0, pill_rect.bottom() + 6.0),
            eframe::egui::vec2(
                (err_galley.size().x + 14.0).min(max_pill_w),
                err_galley.size().y + 8.0,
            ),
        );
        p.rect_filled(
            err_rect,
            4.0_f32,
            Color32::from_rgba_unmultiplied(36, 18, 12, 215),
        );
        p.rect_stroke(
            err_rect,
            4.0_f32,
            Stroke::new(1.0_f32, Color32::from_rgb(218, 128, 68)),
            StrokeKind::Inside,
        );
        p.with_clip_rect(err_rect).galley(
            pos2(err_rect.left() + 7.0, err_rect.top() + 4.0),
            err_galley,
            Color32::WHITE,
        );
    }

    // Retain compact gear, motion-lockout, and obstacle-warning overlays while driving in Arena view.
    if let Some(overlay) = overlay {
        let right_text = format!(
            "G{} · {:+.2}m/s · {}",
            overlay.gear_label, overlay.v_mps, overlay.clutch_label
        );
        let r_w = right_text.len() as f32 * 6.5 + 14.0;
        let r_rect = Rect::from_min_size(
            pos2(rect.right() - r_w - 10.0, rect.bottom() - 30.0),
            eframe::egui::vec2(r_w, 20.0),
        );
        p.rect_filled(
            r_rect,
            4.0_f32,
            Color32::from_rgba_unmultiplied(10, 18, 28, 200),
        );
        p.text(
            r_rect.center(),
            Align2::CENTER_CENTER,
            right_text,
            FontId::monospace(10.0),
            Color32::from_rgb(212, 227, 240),
        );

        let callout = if let Some(lockout) = overlay.drive_lockout.as_deref() {
            let col = if lockout.starts_with("LIFT LATCHED") {
                Color32::from_rgb(255, 118, 118)
            } else {
                Color32::from_rgb(255, 192, 96)
            };
            Some((lockout.to_owned(), col))
        } else {
            reflex_callout_badge(overlay)
        };
        if let Some((msg, col)) = callout {
            let box_w = (msg.len() as f32 * 6.8 + 18.0).min((rect.width() - 20.0).max(80.0));
            let center_y = if rect.center().x + box_w * 0.5 + 8.0 > r_rect.left() {
                r_rect.top() - 16.0
            } else {
                rect.bottom() - 22.0
            };
            let box_rect = Rect::from_center_size(
                pos2(rect.center().x, center_y),
                eframe::egui::vec2(box_w, 22.0),
            );
            p.rect_filled(
                box_rect,
                4.0_f32,
                Color32::from_rgba_unmultiplied(14, 20, 28, 215),
            );
            p.rect_stroke(
                box_rect,
                4.0_f32,
                Stroke::new(1.2_f32, col),
                StrokeKind::Inside,
            );
            p.with_clip_rect(box_rect).text(
                box_rect.center(),
                Align2::CENTER_CENTER,
                msg,
                FontId::monospace(10.5),
                col,
            );
        }
    }
}

fn reflex_callout_badge(overlay: &FpvOverlayState) -> Option<(String, Color32)> {
    if !(overlay.reflex_veto
        || overlay.reflex_scale < 0.98
        || overlay.forward_clearance_m.is_some_and(|clr| clr < 0.65))
    {
        return None;
    }
    if overlay.reflex_veto || overlay.reflex_scale <= 0.01 {
        let label = match (overlay.reflex_blocker_label, overlay.forward_clearance_m) {
            (Some(tag), Some(clr)) if clr <= 0.40 && tag == "low/ToF" => {
                format!("REFLEX STOP · {clr:.2}m ({tag})")
            }
            (Some(tag), _) => format!("REFLEX STOP · {tag}"),
            (None, Some(clr)) if clr > 0.35 => "REFLEX STOP".to_owned(),
            (None, Some(clr)) => format!("REFLEX STOP · {clr:.2}m"),
            (None, None) => "REFLEX STOP · blind".to_owned(),
        };
        Some((label, Color32::from_rgb(245, 102, 102)))
    } else if overlay.reflex_scale < 0.98 {
        let label = match (overlay.reflex_blocker_label, overlay.forward_clearance_m) {
            (Some(tag), Some(clr)) if tag == "low/ToF" => format!(
                "SOFT WALL {:.0}% · {clr:.2}m ({tag})",
                overlay.reflex_scale * 100.0
            ),
            (Some(tag), _) => format!("SOFT WALL {:.0}% ({tag})", overlay.reflex_scale * 100.0),
            (None, Some(clr)) => {
                format!("SOFT WALL {:.0}% · {clr:.2}m", overlay.reflex_scale * 100.0)
            }
            (None, None) => format!("SOFT WALL {:.0}%", overlay.reflex_scale * 100.0),
        };
        Some((label, Color32::from_rgb(255, 192, 96)))
    } else {
        let clr = overlay.forward_clearance_m.unwrap_or(0.0);
        Some((format!("CLR {clr:.2}m"), Color32::from_rgb(142, 226, 208)))
    }
}

fn draw_steering_guides(p: &Painter, cam: &FpvCamera, overlay: &FpvOverlayState) {
    if overlay.inspection.destination.is_some() {
        return;
    }
    // Project the padded driving corridor in the body frame, independent of pan.
    let ribbon_col = if overlay.reflex_veto || overlay.reflex_scale <= 0.01 {
        Color32::from_rgba_unmultiplied(240, 88, 88, 220)
    } else if overlay.reflex_scale < 0.98 {
        Color32::from_rgba_unmultiplied(255, 187, 92, 220)
    } else {
        Color32::from_rgba_unmultiplied(71, 240, 166, 200)
    };
    let body_rad = overlay.pose.heading_deg.to_radians();
    let (sin_b, cos_b) = body_rad.sin_cos();
    let body_to_world = |fwd: f64, right: f64| -> (f64, f64, f64) {
        (
            overlay.pose.x_m + fwd * sin_b + right * cos_b,
            overlay.pose.y_m + fwd * cos_b - right * sin_b,
            0.005,
        )
    };

    let max_dist = overlay
        .forward_clearance_m
        .map_or(1.10, |c| c.clamp(0.18, 1.15));
    let is_pivot = overlay.v_mps.abs() < 0.012 && overlay.omega_rps.abs() > 0.05;

    if is_pivot {
        // Draw an intuitive circular rotation indicator around the front bumper during in-place pivot.
        let r = 0.24;
        let dir = overlay.omega_rps.signum();
        let steps = 16;
        let mut prev: Option<(f64, f64, f64)> = None;
        for i in 0..=steps {
            let frac = i as f64 / steps as f64;
            let ang = (-40.0 + 80.0 * frac).to_radians() * dir;
            let pt = body_to_world(r * ang.cos(), r * ang.sin());
            if let Some(a) = prev {
                cam.draw_segment(
                    p,
                    a,
                    pt,
                    Stroke::new(2.5_f32, Color32::from_rgb(255, 198, 92)),
                );
            }
            prev = Some(pt);
        }
    } else {
        // Curvature kappa = omega / v (or gentle preview curvature when steering while parked).
        let kappa = if overlay.v_mps.abs() >= 0.015 {
            (overlay.omega_rps / overlay.v_mps).clamp(-2.8, 2.8)
        } else {
            (overlay.omega_rps * 1.4).clamp(-2.2, 2.2)
        };
        let eval_arc = |s: f64, lat_off: f64| -> (f64, f64, f64) {
            if kappa.abs() < 1e-3 {
                body_to_world(s, lat_off)
            } else {
                let r = 1.0 / kappa;
                let theta = s * kappa;
                let r_eff = r - lat_off;
                let fwd = r_eff * theta.sin();
                let right = r - r_eff * theta.cos();
                body_to_world(fwd, right)
            }
        };

        let samples_n = 18usize;
        let s_start = 0.105;
        if max_dist > s_start + 0.04 {
            for &side in &[-GUIDE_HALF_WIDTH_M, GUIDE_HALF_WIDTH_M] {
                let mut prev = eval_arc(s_start, side);
                for i in 1..=samples_n {
                    let s = s_start + (max_dist - s_start) * (i as f64 / samples_n as f64);
                    let cur = eval_arc(s, side);
                    cam.draw_segment(p, prev, cur, Stroke::new(2.4_f32, ribbon_col));
                    prev = cur;
                }
            }
            // Distance cross-rungs at 0.30 m, 0.60 m, 1.00 m (plus tip bar).
            for &rung_s in &[0.30, 0.60, 1.00, max_dist] {
                if rung_s > s_start && rung_s <= max_dist + 1e-4 {
                    let l_pt = eval_arc(rung_s, -GUIDE_HALF_WIDTH_M);
                    let r_pt = eval_arc(rung_s, GUIDE_HALF_WIDTH_M);
                    let w = if (rung_s - max_dist).abs() < 1e-3 {
                        2.2_f32
                    } else {
                        1.2_f32
                    };
                    cam.draw_segment(p, l_pt, r_pt, Stroke::new(w, ribbon_col));
                }
            }
        }
    }
}

fn draw_reflex_evidence(p: &Painter, rect: Rect, cam: &FpvCamera, overlay: &FpvOverlayState) {
    if let Some(ref report) = overlay.inspection.explanation {
        let pin = report
            .point
            .and_then(|[x, y, z]| cam.project_world(x, y, z).map(|(pt, _)| pt));
        report.paint(p, rect, pin, true);
    }
}

fn draw_fpv_hud(p: &Painter, rect: Rect, overlay: &FpvOverlayState) {
    // Top compass heading tape + gimbal offset tick.
    let tape_w = (rect.width() * 0.46).clamp(180.0, 440.0);
    let tape_rect = Rect::from_center_size(
        pos2(rect.center().x, rect.top() + 20.0),
        eframe::egui::vec2(tape_w, 22.0),
    );
    p.rect_filled(
        tape_rect,
        5.0_f32,
        Color32::from_rgba_unmultiplied(10, 18, 28, 185),
    );
    p.rect_stroke(
        tape_rect,
        5.0_f32,
        Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(64, 96, 118, 160)),
        StrokeKind::Inside,
    );
    let view_hdg = (overlay.pose.heading_deg + f64::from(overlay.gimbal_pan_deg)).rem_euclid(360.0);
    let px_per_deg = tape_w / 90.0;
    let center_x = tape_rect.center().x;
    for deg_step in (-45..=45).step_by(15) {
        let mark_deg = ((view_hdg / 15.0).round() as i32 * 15 + deg_step).rem_euclid(360);
        let mut diff = mark_deg as f64 - view_hdg;
        while diff > 180.0 {
            diff -= 360.0;
        }
        while diff < -180.0 {
            diff += 360.0;
        }
        let x = center_x + diff as f32 * px_per_deg;
        if x < tape_rect.left() + 8.0 || x > tape_rect.right() - 8.0 {
            continue;
        }
        let lbl = match mark_deg {
            0 => "N".to_owned(),
            90 => "E".to_owned(),
            180 => "S".to_owned(),
            270 => "W".to_owned(),
            other => format!("{other:03}"),
        };
        p.text(
            pos2(x, tape_rect.center().y),
            Align2::CENTER_CENTER,
            lbl,
            FontId::monospace(9.5),
            Color32::from_rgb(176, 204, 220),
        );
    }
    p.line_segment(
        [
            pos2(center_x, tape_rect.bottom() - 4.0),
            pos2(center_x, tape_rect.bottom() + 2.0),
        ],
        Stroke::new(2.0_f32, Color32::from_rgb(105, 227, 206)),
    );
    if overlay.camera_view == SensorCameraView::Orbit {
        let orbit = overlay.inspection.orbit;
        p.text(
            pos2(rect.center().x, tape_rect.bottom() + 11.),
            Align2::CENTER_CENTER,
            format!(
                "ORBIT  {:+.0}°  /  {:+.0}°  /  {:.2} m",
                orbit.azimuth_deg, orbit.elevation_deg, orbit.distance_m
            ),
            FontId::monospace(10.),
            Color32::from_rgb(168, 222, 242),
        );
    } else if overlay.gimbal_pan_deg.abs() > 1.0 || overlay.gimbal_tilt_deg.abs() > 1.0 {
        p.text(
            pos2(rect.center().x, tape_rect.bottom() + 10.0),
            Align2::CENTER_CENTER,
            format!(
                "GIMBAL pan {:+.0}°  tilt {:+.0}°",
                overlay.gimbal_pan_deg, overlay.gimbal_tilt_deg
            ),
            FontId::monospace(9.5),
            Color32::from_rgb(255, 198, 105),
        );
    }

    // Top-left mode / FPS pill (drops neatly below compass tape on narrow panes to avoid overlap).
    let badge_text = match overlay.fps {
        Some(fps) if fps > 0.1 => format!("{} · {:.0} FPS", overlay.mode_badge, fps),
        _ => overlay.mode_badge.clone(),
    };
    let badge_w = badge_text.len() as f32 * 6.5 + 14.0;
    let badge_overlaps_tape = rect.left() + 12.0 + badge_w + 8.0 > tape_rect.left();
    let badge_pos = if badge_overlaps_tape {
        pos2(rect.left() + 12.0, tape_rect.bottom() + 8.0)
    } else {
        pos2(rect.left() + 12.0, rect.top() + 14.0)
    };
    p.rect_filled(
        Rect::from_min_size(
            pos2(badge_pos.x - 6.0, badge_pos.y - 4.0),
            eframe::egui::vec2(badge_w, 20.0),
        ),
        4.0_f32,
        Color32::from_rgba_unmultiplied(10, 18, 28, 190),
    );
    p.text(
        badge_pos,
        Align2::LEFT_TOP,
        badge_text,
        FontId::monospace(10.5),
        Color32::from_rgb(105, 227, 206),
    );

    // Bottom-right compact telemetry pill (gear, speed, clutch role).
    let right_text = format!(
        "G{} · {:+.2}m/s · {}",
        overlay.gear_label, overlay.v_mps, overlay.clutch_label
    );
    let r_w = right_text.len() as f32 * 6.5 + 14.0;
    let r_rect = Rect::from_min_size(
        pos2(rect.right() - r_w - 10.0, rect.bottom() - 30.0),
        eframe::egui::vec2(r_w, 20.0),
    );
    p.rect_filled(
        r_rect,
        4.0_f32,
        Color32::from_rgba_unmultiplied(10, 18, 28, 190),
    );
    p.text(
        r_rect.center(),
        Align2::CENTER_CENTER,
        right_text,
        FontId::monospace(10.0),
        Color32::from_rgb(212, 227, 240),
    );

    // Drive lockout or obstacle clearance / Soft-Wall Reflex callout
    //    (lifts above the bottom-right telemetry pill on narrow panes so they never collide).
    let callout_center_y = |box_w: f32| -> f32 {
        if rect.center().x + box_w * 0.5 + 8.0 > r_rect.left() {
            r_rect.top() - 16.0
        } else {
            rect.bottom() - 22.0
        }
    };
    if let Some(lockout) = overlay.drive_lockout.as_deref() {
        let col = if lockout.starts_with("LIFT LATCHED") {
            Color32::from_rgb(255, 118, 118)
        } else {
            Color32::from_rgb(255, 192, 96)
        };
        let box_w = lockout.len() as f32 * 6.8 + 18.0;
        let box_rect = Rect::from_center_size(
            pos2(rect.center().x, callout_center_y(box_w)),
            eframe::egui::vec2(box_w, 22.0),
        );
        p.rect_filled(
            box_rect,
            4.0_f32,
            Color32::from_rgba_unmultiplied(18, 22, 28, 215),
        );
        p.rect_stroke(
            box_rect,
            4.0_f32,
            Stroke::new(1.2_f32, col),
            StrokeKind::Inside,
        );
        p.text(
            box_rect.center(),
            Align2::CENTER_CENTER,
            lockout,
            FontId::monospace(10.5),
            col,
        );
    } else if overlay.inspection.explanation.is_none()
        && let Some((msg, col)) = reflex_callout_badge(overlay)
    {
        let box_w = msg.len() as f32 * 7.0 + 18.0;
        let box_rect = Rect::from_center_size(
            pos2(rect.center().x, callout_center_y(box_w)),
            eframe::egui::vec2(box_w, 22.0),
        );
        p.rect_filled(
            box_rect,
            4.0_f32,
            Color32::from_rgba_unmultiplied(12, 20, 30, 205),
        );
        p.rect_stroke(
            box_rect,
            4.0_f32,
            Stroke::new(1.2_f32, col),
            StrokeKind::Inside,
        );
        p.text(
            box_rect.center(),
            Align2::CENTER_CENTER,
            msg,
            FontId::monospace(11.0),
            col,
        );
    }

    p.rect_stroke(
        rect,
        0.0_f32,
        Stroke::new(1.0_f32, Color32::from_rgb(38, 56, 72)),
        StrokeKind::Inside,
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use mouse_sim::patrol::RoomLayout;

    #[test]
    fn chase_model_stays_registered_with_the_sensor_world() {
        let rect = Rect::from_min_max(pos2(12., 130.), pos2(760., 910.));
        let pose = Pose {
            x_m: -0.8,
            y_m: 1.1,
            heading_deg: 117.,
        };
        let (sin, cos) = pose.heading_deg.to_radians().sin_cos();
        for (pan, tilt, clearance) in [(0., 0., None), (54., -5., None), (-30., -20., Some(0.26))] {
            let cam =
                FpvCamera::for_view(pose, pan, tilt, SensorCameraView::Chase, clearance, rect);
            let (local, _) = chase_body_camera(&cam, pose, None);
            let origin = pos2(rect.center().x, cam.horizon_y());
            for (x, y, z) in [
                (0., 0., 0.16652),
                (0.065, -0.0485, 0.),
                (-0.065, 0.0485, 0.),
            ] {
                let world = cam
                    .project_world(
                        pose.x_m + x * cos + y * sin,
                        pose.y_m + y * cos - x * sin,
                        z,
                    )
                    .unwrap()
                    .0;
                let (pt, _) = local.project_world(x, y, z).unwrap();
                let body = origin + pt.to_vec2() * cam.focal_px as f32;
                assert!(world.distance(body) < 0.001, "{world:?} vs {body:?}");
            }
        }
    }

    #[test]
    fn orbit_centers_the_body_at_constant_scale_through_overhead() {
        let rect = Rect::from_min_max(pos2(12., 130.), pos2(760., 910.));
        let pose = Pose {
            x_m: -0.8,
            y_m: 1.1,
            heading_deg: 117.,
        };
        for elevation_deg in [0., 23., 66., 90.] {
            let orbit = Orbit {
                elevation_deg,
                ..Default::default()
            };
            let cam = FpvCamera::for_orbit(pose, orbit, rect);
            let (center, depth) = cam.project_world(pose.x_m, pose.y_m, 0.085).unwrap();
            assert!(center.distance(rect.center()) < 0.001);
            assert!((depth - orbit.distance_m).abs() < 1e-6);
            let (sin, cos) = cam.yaw_rad.sin_cos();
            let (marker, _) = cam
                .project_world(pose.x_m + 0.1 * cos, pose.y_m - 0.1 * sin, 0.085)
                .unwrap();
            assert!((f64::from(marker.x - center.x) - 0.1 * cam.focal_px / depth).abs() < 0.001);

            let (local, _) = chase_body_camera(&cam, pose, None);
            let (sin, cos) = pose.heading_deg.to_radians().sin_cos();
            for [x, y, z] in [[0., 0., 0.16652], [0.086, 0.1, 0.], [-0.086, -0.1, 0.]] {
                let (world, _) = cam
                    .project_world(
                        pose.x_m + x * cos + y * sin,
                        pose.y_m + y * cos - x * sin,
                        z,
                    )
                    .unwrap();
                let (pt, _) = local.project_world(x, y, z).unwrap();
                let body = rect.center() + pt.to_vec2() * cam.focal_px as f32;
                assert!(rect.contains(body) && world.distance(body) < 0.001);
            }
        }
    }

    #[test]
    fn orbit_depth_covers_only_the_clipped_face_at_each_screen_height() {
        let rect = Rect::from_min_max(pos2(0., 0.), pos2(640., 480.));
        let cam = FpvCamera::for_orbit(
            Pose::default(),
            Orbit {
                azimuth_deg: 180.,
                elevation_deg: 35.,
                distance_m: 1.5,
            },
            rect,
        );
        let mut buf = DepthBuffer::new(&cam);
        let face = cam.project_polygon(&[
            [-0.30, 0.55, 0.],
            [0.30, 0.55, 0.],
            [0.30, 0.55, 0.25],
            [-0.30, 0.55, 0.25],
        ]);
        buf.rasterize(&face);
        assert!(buf.at(rect.center()).is_infinite());
        let (wall, d) = cam.project_world(0., 0.55, 0.10).unwrap();
        assert!(rect.contains(wall) && (buf.at(wall) - d).abs() < 0.01);

        let cam = FpvCamera::from_pose(Pose::default(), 0., 5., FpvCameraGeometry::ORIGINAL, rect);
        let mut buf = DepthBuffer::new(&cam);
        // The left edge lies behind the eye. The visible middle still occludes.
        let face = cam.project_polygon(&[
            [-0.2, -0.1, 0.],
            [0.2, 0.6, 0.],
            [0.2, 0.6, 0.4],
            [-0.2, -0.1, 0.4],
        ]);
        assert_eq!(face.len(), 4);
        buf.rasterize(&face);
        assert!((buf.at(rect.center()) - 0.22).abs() < 0.01);
    }

    #[test]
    fn rolled_camera_projection_inverts_the_coverage_ray() {
        let rect = Rect::from_min_max(pos2(0., 0.), pos2(640., 480.));
        let geom = FpvCameraGeometry {
            yaw_deg: 13.,
            roll_deg: 24.,
            ..FpvCameraGeometry::ORIGINAL
        };
        let cam = FpvCamera::from_pose(Pose::default(), 10., -7., geom, rect);
        let [x, y, z] = mouse_sim::tof::ray_direction(15., 0., 23., 12., 24.);
        let (pt, d) = cam
            .project_world(
                x + geom.right_offset_m,
                y + geom.forward_offset_m,
                z + geom.height_m,
            )
            .unwrap();
        assert!((d - 1.).abs() < 1e-6);
        assert!((pt.y - rect.center().y).abs() < 0.001);
        assert!(
            (f64::from(pt.x - rect.center().x) - 15_f64.to_radians().tan() * cam.focal_px).abs()
                < 0.001
        );
    }

    #[test]
    fn fpv_camera_projects_forward_center_and_clips_behind_near_plane() {
        let rect = Rect::from_min_max(pos2(0.0, 0.0), pos2(640.0, 480.0));
        let geom = FpvCameraGeometry::ORIGINAL;
        let cam = FpvCamera::from_pose(Pose::default(), 0.0, 5.0, geom, rect);
        // Point directly ahead at camera eye height projects cleanly to viewport center.
        let (pt, depth) = cam.project_world(0.0, 1.03, geom.height_m).unwrap();
        assert!((pt.x - 320.0).abs() < 1.0, "pt={pt:?}");
        assert!((pt.y - 240.0).abs() < 1.0, "pt={pt:?}");
        assert!((depth - 1.0).abs() < 1e-3);

        // Point behind camera returns None; segment straddling near plane clips cleanly.
        assert!(cam.project_world(0.0, -0.5, geom.height_m).is_none());
        let clipped = cam.project_segment((0.0, -0.5, 0.0), (0.0, 1.5, 0.0));
        assert!(clipped.is_some());
    }

    #[test]
    fn centered_csi_geometry_shifts_chassis_centerline_right_for_left_offset_lens() {
        let rect = Rect::from_min_max(pos2(0.0, 0.0), pos2(640.0, 480.0));
        let geom = FpvCameraGeometry::for_rig(SensorRig::Centered);
        assert_eq!(geom, FpvCameraGeometry::CENTERED_CSI);
        // Level pitch (cancel -5° base pitch) to inspect lateral offset cleanly.
        let cam = FpvCamera::from_pose(Pose::default(), 0.0, 5.0, geom, rect);
        // A point on the chassis centerline 0.50 m ahead of the lens sits 3 cm right of camera axis.
        let (pt, depth) = cam
            .project_world(0.0, geom.forward_offset_m + 0.50, geom.height_m)
            .unwrap();
        assert!((depth - 0.50).abs() < 1e-3);
        assert!(
            pt.x > 340.0 && pt.x < 375.0,
            "left-offset lens should project chassis centerline right of center, got pt={pt:?}"
        );
        assert!((pt.y - 240.0).abs() < 1.0, "pt={pt:?}");
    }

    #[test]
    fn ray_segment_intersection_orders_short_box_in_front_of_outer_wall() {
        let room = DynamicRoom::from_layout(RoomLayout::TwoBoxes);
        let segs = collect_room_segments(&room);
        // From origin facing straight toward the movable amber box at (-0.60, 0.35).
        let dx = -0.60_f64;
        let dy = 0.35_f64;
        let len = dx.hypot(dy);
        let mut hits: Vec<(f64, WallKind)> = segs
            .iter()
            .filter_map(|s| {
                intersect_ray_segment(0.0, 0.0, dx / len, dy / len, s).map(|t| (t, s.kind))
            })
            .collect();
        hits.sort_by(|a, b| a.0.total_cmp(&b.0));
        assert!(
            hits.len() >= 2,
            "expected box + outer wall behind it: {hits:?}"
        );
        assert!(matches!(hits[0].1, WallKind::MovableBox));
        assert!(matches!(hits.last().unwrap().1, WallKind::OuterWall));
        assert!(hits[0].0 < hits.last().unwrap().0);
    }

    #[test]
    fn occupancy_dda_hits_occupied_wall_and_chase_spring_arm_clamps_in_front_of_rear_wall() {
        let mut grid = OccupancyGrid::centered(2.0, 0.05);
        let mount = SensorRig::Centered.lidar();
        // Integrate several straight-ahead LiDAR hits at 1.00 m (+Y) to mark occupied cells.
        let samples = vec![Sample {
            angle_deg: 90.0,
            range_mm: 1000,
            confidence: 200,
        }];
        for _ in 0..4 {
            grid.integrate_scan(Pose::default(), &mount, &samples);
        }

        let hit = cast_grid_ray(&grid, 0.0, 0.0, 0.0, 1.0, 0.04, 3.0)
            .expect("expected DDA ray to hit occupied wall at ~1.0 m");
        assert!(
            (hit.t - 1.0).abs() <= 0.06,
            "unexpected wall hit depth: {}",
            hit.t
        );
        assert!(!hit.hit_x_face, "north-facing wall should report Y face");
        assert!(cast_grid_ray(&grid, 0.0, 0.0, 0.0, -1.0, 0.04, 3.0).is_none());

        // Chase camera pulls back behind rover and clamps when rear clearance is tight.
        let rect = Rect::from_min_max(pos2(0.0, 0.0), pos2(640.0, 480.0));
        let open_cam = FpvCamera::for_view(
            Pose::default(),
            0.0,
            0.0,
            SensorCameraView::Chase,
            None,
            rect,
        );
        assert!((open_cam.pos_y - (-CHASE_CAM_BACK_M)).abs() < 1e-6);

        let tight_cam = FpvCamera::for_view(
            Pose::default(),
            0.0,
            0.0,
            SensorCameraView::Chase,
            Some(0.22),
            rect,
        );
        assert!(
            tight_cam.pos_y > open_cam.pos_y && (tight_cam.pos_y - (-0.14)).abs() < 1e-6,
            "spring-arm should keep camera in front of rear wall, got pos_y={}",
            tight_cam.pos_y
        );

        // Cylindrical Hor+ projection scales smoothly to 32:9 ultrawide (5120x1440) without
        // crushing vertical FOV, and matches wall columns & 3D overlays even past ±90° yaw.
        let uw_rect = Rect::from_min_max(pos2(0.0, 0.0), pos2(5120.0, 1440.0));
        let uw_cam = FpvCamera::for_view(
            Pose::default(),
            0.0,
            0.0,
            SensorCameraView::FirstPerson,
            None,
            uw_rect,
        );
        let uw_vfov_deg = 2.0
            * ((uw_rect.height() as f64 * 0.5) / uw_cam.focal_px)
                .atan()
                .to_degrees();
        let uw_hfov_deg = uw_cam.hfov_rad.to_degrees();
        assert!(
            (52.0..=SYNTH_1P_VFOV_DEG + 1.0).contains(&uw_vfov_deg),
            "32:9 ultrawide must keep comfortable vertical FOV, got {uw_vfov_deg:.1}°"
        );
        assert!(
            (uw_hfov_deg - SYNTH_MAX_HFOV_DEG).abs() < 0.5,
            "32:9 ultrawide should wrap to ~{SYNTH_MAX_HFOV_DEG}° HFOV, got {uw_hfov_deg:.1}°"
        );
        // Side-by-side Split on 32:9 (~2750x1260) keeps exact target VFOV with wide wrap-around.
        let split_rect = Rect::from_min_max(pos2(0.0, 0.0), pos2(2750.0, 1260.0));
        let split_cam = FpvCamera::for_view(
            Pose::default(),
            0.0,
            0.0,
            SensorCameraView::FirstPerson,
            None,
            split_rect,
        );
        let split_vfov_deg = 2.0
            * ((split_rect.height() as f64 * 0.5) / split_cam.focal_px)
                .atan()
                .to_degrees();
        assert!(
            (split_vfov_deg - SYNTH_1P_VFOV_DEG).abs() < 1.0,
            "side-by-side Split must preserve target vertical FOV, got {split_vfov_deg:.1}°"
        );
        // A point at +95° right of forward (slightly behind right wheel) projects inside the
        // 210° ultrawide viewport and agrees with column projection Y to sub-pixel accuracy.
        let (pt, radial) = uw_cam
            .project_world(1.0, 0.03 - 0.09, 0.15)
            .expect("+95° point should be visible inside 210° cylindrical ultrawide FOV");
        assert!(uw_rect.contains(pt), "expected {pt:?} inside {uw_rect:?}");
        let col_y = uw_cam.project_column_y(radial, 0.15).unwrap();
        assert!(
            (pt.y - col_y).abs() < 1e-3,
            "cylindrical wall column Y ({col_y}) must match project_world Y ({})",
            pt.y
        );
        // A point straight behind (180°) must be rejected cleanly.
        assert!(uw_cam.project_world(0.0, -1.0, 0.15).is_none());
    }

    #[test]
    fn tof_world_projection_preserves_centered_and_original_nose_geometry() {
        for rig in [SensorRig::Original, SensorRig::Centered] {
            let scanner = rig.lidar().scanner_pose(Pose::default());
            let (wx, wy, wz) = project_tof_cell_world(scanner, rig.depth(), 3, 5, 305).unwrap();
            assert!((wx - 0.0076).abs() < 0.001, "rig={rig:?} wx={wx}");
            assert!((wy - 0.3957).abs() < 0.002, "rig={rig:?} wy={wy}");
            assert!((wz - 0.0381).abs() < 0.001, "rig={rig:?} wz={wz}");
        }
    }

    #[test]
    fn rotate_rgba_cw_maps_corners_accurately_and_adjusts_portrait_hfov() {
        // 2×3 image with distinct pixel tags in red channel:
        // row 0: [1, 2], row 1: [3, 4], row 2: [5, 6]
        let src: Vec<u8> = [1u8, 2, 3, 4, 5, 6]
            .into_iter()
            .flat_map(|v| [v, 0, 0, 255])
            .collect();
        let ([w90, h90], r90) = rotate_rgba_cw(&src, 2, 3, 90);
        assert_eq!((w90, h90), (3, 2));
        // 90° CW: row 0 = [5, 3, 1], row 1 = [6, 4, 2]
        let tags90: Vec<u8> = r90.as_chunks::<4>().0.iter().map(|px| px[0]).collect();
        assert_eq!(tags90, vec![5, 3, 1, 6, 4, 2]);

        let ([w180, h180], r180) = rotate_rgba_cw(&src, 2, 3, 180);
        assert_eq!((w180, h180), (2, 3));
        let tags180: Vec<u8> = r180.as_chunks::<4>().0.iter().map(|px| px[0]).collect();
        assert_eq!(tags180, vec![6, 5, 4, 3, 2, 1]);

        let ([w270, h270], r270) = rotate_rgba_cw(&src, 2, 3, 270);
        assert_eq!((w270, h270), (3, 2));
        let tags270: Vec<u8> = r270.as_chunks::<4>().0.iter().map(|px| px[0]).collect();
        assert_eq!(tags270, vec![2, 4, 6, 1, 3, 5]);

        let csi_90 = FpvCameraGeometry::CENTERED_CSI.rotated_deg(90);
        assert!(
            (csi_90.hfov_deg - 41.0).abs() < 0.6,
            "hfov={}",
            csi_90.hfov_deg
        );
        let wide_16x9_90 = FpvCameraGeometry {
            hfov_deg: 102.0,
            ..FpvCameraGeometry::CENTERED_CSI
        }
        .rotated_deg_with_aspect(90, 16.0 / 9.0);
        assert!(
            (wide_16x9_90.hfov_deg - 69.5).abs() < 1.0,
            "16:9 102° H rotated 90° should yield ~69.5° VFOV, got {}",
            wide_16x9_90.hfov_deg
        );

        // Camera PiP fits inside ultrawide & split viewports preserving portrait aspect ratio.
        let uw = Rect::from_min_max(pos2(0.0, 0.0), pos2(5120.0, 1440.0));
        let pip_portrait = camera_pip_rect(uw, Some([480, 640])).expect("PiP should fit");
        assert!(uw.contains_rect(pip_portrait));
        let img_w = pip_portrait.width() - 4.0;
        let img_h = pip_portrait.height() - 22.0;
        assert!(
            ((img_w / img_h) - 0.75).abs() < 0.02,
            "portrait PiP aspect should stay 3:4, got {:.3}",
            img_w / img_h
        );
        // Tiny viewports hide PiP rather than crowding the 3D scene.
        let tiny = Rect::from_min_max(pos2(0.0, 0.0), pos2(200.0, 150.0));
        assert!(camera_pip_rect(tiny, Some([640, 480])).is_none());
    }

    #[test]
    fn first_person_sensors_3d_clamps_near_drop_warning_to_bottom_edge_and_respects_walls() {
        let ctx = eframe::egui::Context::default();
        let rect = Rect::from_min_max(pos2(0.0, 0.0), pos2(1280.0, 720.0));
        let mount = Mount::mouse();
        let pose = Pose::default();
        let overlay = FpvOverlayState {
            inspection: Inspection::default(),
            pose,
            v_mps: 0.0,
            omega_rps: 0.0,
            forward_clearance_m: Some(1.0),
            reflex_scale: 1.0,
            reflex_veto: false,
            reflex_blocker_label: None,
            gimbal_pan_deg: 0.0,
            gimbal_tilt_deg: 0.0,
            camera_geom: FpvCameraGeometry::CENTERED_CSI,
            camera_view: SensorCameraView::FirstPerson,
            gear_label: "G2",
            clutch_label: "DRIVE",
            mode_badge: "TEST".into(),
            fps: None,
            drive_lockout: None,
        };
        // Drop brink 0.28 m straight ahead projects below y=720 in 1280x720 first-person.
        let near_drop = [SensorFusionPoint {
            x_m: 0.0,
            y_m: 0.28,
            z_m: -0.14,
            is_drop: true,
        }];
        let mut grid = OccupancyGrid::centered(3.0, 0.05);
        let has_red_triangle = |shapes: &[eframe::egui::epaint::ClippedShape]| -> bool {
            fn check(s: &Shape) -> bool {
                match s {
                    Shape::Path(poly) => poly.fill.r() > 220 && poly.fill.g() < 100,
                    Shape::Vec(v) => v.iter().any(check),
                    _ => false,
                }
            }
            shapes.iter().any(|cs| check(&cs.shape))
        };

        let out_clear = ctx.run_ui(
            eframe::egui::RawInput {
                screen_rect: Some(rect),
                ..Default::default()
            },
            |ui| {
                eframe::egui::CentralPanel::default()
                    .frame(eframe::egui::Frame::NONE)
                    .show_inside(ui, |ui| {
                        let scene = SensorWorldScene {
                            grid: &grid,
                            mount: &mount,
                            samples: &[],
                            laser_height_m: 0.15,
                            tof: None,
                            rear_tof: None,
                            landmarks: &[],
                            fusion_points: &near_drop,
                            candidates: &[],
                        };
                        render_sensor_fpv_3d(ui.painter(), rect, &scene, &overlay);
                    });
            },
        );
        assert!(
            has_red_triangle(&out_clear.shapes),
            "first-person 1280x720 Sensors 3D must show bottom-edge drop warning"
        );

        // Place an occupied wall at y=0.60 m and a drop behind it at y=1.10 m -> occluded!
        let wall_mount = SensorRig::Centered.lidar();
        let wall_samples: Vec<Sample> = (-15..=15)
            .map(|deg| Sample {
                angle_deg: 90.0 + deg as f64,
                range_mm: 600,
                confidence: 200,
            })
            .collect();
        for _ in 0..4 {
            grid.integrate_scan(Pose::default(), &wall_mount, &wall_samples);
        }
        let occluded_drop = [SensorFusionPoint {
            x_m: 0.0,
            y_m: 1.10,
            z_m: -0.14,
            is_drop: true,
        }];
        let out_wall = ctx.run_ui(
            eframe::egui::RawInput {
                screen_rect: Some(rect),
                ..Default::default()
            },
            |ui| {
                eframe::egui::CentralPanel::default()
                    .frame(eframe::egui::Frame::NONE)
                    .show_inside(ui, |ui| {
                        let scene = SensorWorldScene {
                            grid: &grid,
                            mount: &mount,
                            samples: &[],
                            laser_height_m: 0.15,
                            tof: None,
                            rear_tof: None,
                            landmarks: &[],
                            fusion_points: &occluded_drop,
                            candidates: &[],
                        };
                        render_sensor_fpv_3d(ui.painter(), rect, &scene, &overlay);
                    });
            },
        );
        assert!(
            !has_red_triangle(&out_wall.shapes),
            "drop behind an occupied wall must stay occluded"
        );
    }

    #[test]
    fn reflex_callout_reports_low_tof_and_arc_rear_honestly_instead_of_distant_lidar() {
        let base = FpvOverlayState {
            inspection: Inspection::default(),
            pose: Pose::default(),
            v_mps: 0.0,
            omega_rps: 0.0,
            forward_clearance_m: Some(0.14),
            reflex_scale: 0.0,
            reflex_veto: true,
            reflex_blocker_label: Some("low/ToF"),
            gimbal_pan_deg: 0.0,
            gimbal_tilt_deg: 0.0,
            camera_geom: FpvCameraGeometry::CENTERED_CSI,
            camera_view: SensorCameraView::Chase,
            gear_label: "G1",
            clutch_label: "DRIVE",
            mode_badge: "TEST".into(),
            fps: None,
            drive_lockout: None,
        };
        assert_eq!(
            reflex_callout_badge(&base).unwrap().0,
            "REFLEX STOP · 0.14m (low/ToF)"
        );

        let distant_unknown = FpvOverlayState {
            forward_clearance_m: Some(0.61),
            reflex_blocker_label: None,
            ..base.clone()
        };
        assert_eq!(
            reflex_callout_badge(&distant_unknown).unwrap().0,
            "REFLEX STOP"
        );

        let rear_stop = FpvOverlayState {
            forward_clearance_m: Some(0.34),
            reflex_blocker_label: Some("rear"),
            ..base.clone()
        };
        assert_eq!(
            reflex_callout_badge(&rear_stop).unwrap().0,
            "REFLEX STOP · rear"
        );

        let close_lidar = FpvOverlayState {
            forward_clearance_m: Some(0.18),
            reflex_blocker_label: None,
            ..base.clone()
        };
        assert_eq!(
            reflex_callout_badge(&close_lidar).unwrap().0,
            "REFLEX STOP · 0.18m"
        );

        let blind = FpvOverlayState {
            forward_clearance_m: None,
            reflex_blocker_label: None,
            ..base.clone()
        };
        assert_eq!(
            reflex_callout_badge(&blind).unwrap().0,
            "REFLEX STOP · blind"
        );

        let soft_low = FpvOverlayState {
            forward_clearance_m: Some(0.26),
            reflex_scale: 0.5,
            reflex_veto: false,
            reflex_blocker_label: Some("low/ToF"),
            ..base
        };
        assert_eq!(
            reflex_callout_badge(&soft_low).unwrap().0,
            "SOFT WALL 50% · 0.26m (low/ToF)"
        );
    }
}
