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
//!   dynamic curved chassis-width steering trajectory ribbon with Soft-Wall Reflex
//!   coloring, clearance callout, and FPS/mode pill) rendered on top of both the
//!   simulated 3D world and the live 30 fps rover MJPEG feed.

use eframe::egui::{
    Align2, Color32, FontId, Painter, Pos2, Rect, Stroke, StrokeKind, TextureId, pos2,
};
use mouse_sim::{
    frontier::CandidateView,
    ld19::Sample,
    occupancy::{Mount, Pose, RayKind},
    patrol::DynamicRoom,
    rig::SensorRig,
};

/// Real LD19 LiDAR plane height above floor (metres).
const LIDAR_HEIGHT_M: f64 = 0.15;
/// Half chassis width for front-wheel trajectory guide rails (metres).
const CHASSIS_HALF_WIDTH_M: f64 = 0.105;
/// Near clipping plane depth in camera space (metres).
const NEAR_PLANE_M: f64 = 0.07;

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
    };

    pub const fn for_rig(rig: SensorRig) -> Self {
        match rig {
            SensorRig::Original => Self::ORIGINAL,
            SensorRig::Centered => Self::CENTERED_CSI,
        }
    }
}

/// Shared cockpit telemetry rendered over both 3D Simulation FPV and Live Camera FPV.
#[derive(Clone, Debug)]
pub struct FpvOverlayState {
    pub pose: Pose,
    pub v_mps: f64,
    pub omega_rps: f64,
    pub forward_clearance_m: Option<f64>,
    pub reflex_scale: f64,
    pub reflex_veto: bool,
    pub gimbal_pan_deg: f32,
    pub gimbal_tilt_deg: f32,
    pub camera_geom: FpvCameraGeometry,
    pub gear_label: &'static str,
    pub clutch_label: &'static str,
    pub mode_badge: String,
    pub fps: Option<f32>,
    pub drive_lockout: Option<&'static str>,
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
        let yaw_rad = (pose.heading_deg + f64::from(gimbal_pan_deg)).to_radians();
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
        }
    }

    /// Transform a world point `(wx, wy, wz)` into camera space `(right, up, depth)`.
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
        (right, up, depth)
    }

    /// Project a camera-space point `(right, up, depth)` onto screen coordinates.
    fn project_cam(&self, right: f64, up: f64, depth: f64) -> Option<Pos2> {
        if depth <= NEAR_PLANE_M {
            return None;
        }
        let sx = f64::from(self.rect.center().x) + (right / depth) * self.focal_px;
        let sy = f64::from(self.rect.center().y) - (up / depth) * self.focal_px;
        Some(pos2(sx as f32, sy as f32))
    }

    /// Project a world point `(wx, wy, wz)` onto screen coordinates, returning `(pos, depth_m)`.
    fn project_world(&self, wx: f64, wy: f64, wz: f64) -> Option<(Pos2, f64)> {
        let (r, u, d) = self.world_to_cam(wx, wy, wz);
        let p = self.project_cam(r, u, d)?;
        Some((p, d))
    }

    /// Project a vertical point at horizontal ray depth `depth_h` and world height `wz` to screen Y.
    fn project_column_y(&self, depth_h: f64, wz: f64) -> Option<f32> {
        let dz = wz - self.pos_z;
        let (sin_p, cos_p) = self.pitch_rad.sin_cos();
        let depth = depth_h * cos_p + dz * sin_p;
        if depth <= NEAR_PLANE_M {
            return None;
        }
        let up = -depth_h * sin_p + dz * cos_p;
        Some((f64::from(self.rect.center().y) - (up / depth) * self.focal_px) as f32)
    }

    /// Horizon screen Y coordinate where horizontal rays (`dz = 0`, `depth_h -> inf`) converge.
    fn horizon_y(&self) -> f32 {
        let (sin_p, cos_p) = self.pitch_rad.sin_cos();
        let tan_p = sin_p / cos_p.max(1e-4);
        (f64::from(self.rect.center().y) + tan_p * self.focal_px) as f32
    }

    /// Clip a 3D world line segment against the camera near plane and project both endpoints.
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
            Self::OuterWall => 0.78,
            Self::Partition => 0.64,
            Self::FixedBox => 0.36,
            Self::MovableBox => 0.26,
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
        WallKind::FixedBox,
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
    let p = painter.with_clip_rect(rect);
    let cam = FpvCamera::from_pose(
        overlay.pose,
        overlay.gimbal_pan_deg,
        overlay.gimbal_tilt_deg,
        overlay.camera_geom,
        rect,
    );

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
        if let Some((a, b)) = cam.project_segment(
            (wx, f64::from(room.outer_min[1]), 0.0),
            (wx, f64::from(room.outer_max[1]), 0.0),
        ) {
            p.line_segment([a, b], st);
        }
    }
    for gy in min_y..=max_y {
        let wy = f64::from(gy) * 0.25;
        let st = if gy % 4 == 0 {
            major_stroke
        } else {
            grid_stroke
        };
        if let Some((a, b)) = cam.project_segment(
            (f64::from(room.outer_min[0]), wy, 0.0),
            (f64::from(room.outer_max[0]), wy, 0.0),
        ) {
            p.line_segment([a, b], st);
        }
    }

    // 3. Analytic 2.5D column raycaster with near-to-far occlusion culling and
    //    far-to-near Painter's draw so short boxes occlude cleanly in front of taller
    //    room walls with zero back-face bleed.
    let segs = collect_room_segments(room);
    let cols = ((rect.width() / 2.0).round() as usize).clamp(180, 480);
    let col_w = rect.width() / cols as f32;
    let half_tan = (cam.hfov_rad * 0.5).tan();
    let (sin_y, cos_y) = cam.yaw_rad.sin_cos();

    let mut any_depth_buf = vec![f64::INFINITY; cols];
    let mut tall_depth_buf = vec![f64::INFINITY; cols];
    let mut hits: Vec<(f64, WallSeg)> = Vec::with_capacity(12);
    let mut visible: Vec<(f64, WallSeg, f32, f32, f32, f32)> = Vec::with_capacity(6);

    for col in 0..cols {
        let u = (((col as f64 + 0.5) / cols as f64) - 0.5) * 2.0 * half_tan;
        let ray_dx = sin_y + u * cos_y;
        let ray_dy = cos_y - u * sin_y;
        hits.clear();
        for seg in &segs {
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

    // 4. Depth-buffered 3D LiDAR laser scan ring hits at 0.15 m mount height.
    let scanner = mount.scanner_pose(overlay.pose);
    for &sample in samples {
        let RayKind::Hit {
            bearing_deg,
            range_m,
        } = mount.classify(sample)
        else {
            continue;
        };
        if range_m <= 0.05 {
            continue;
        }
        let world_deg = scanner.heading_deg + bearing_deg;
        let (sr, cr) = world_deg.to_radians().sin_cos();
        let hx = scanner.x_m + range_m * sr;
        let hy = scanner.y_m + range_m * cr;
        if let Some((pt, depth)) = cam.project_world(hx, hy, LIDAR_HEIGHT_M)
            && rect.contains(pt)
        {
            let col = (((pt.x - rect.left()) / col_w) as usize).min(cols.saturating_sub(1));
            if depth <= any_depth_buf[col] + 0.08 {
                let rad = (3.4 / depth.clamp(0.45, 3.0)) as f32;
                let col_dot = if depth < 0.35 {
                    Color32::from_rgb(255, 118, 118)
                } else if depth < 0.65 {
                    Color32::from_rgb(255, 210, 112)
                } else {
                    Color32::from_rgb(122, 248, 232)
                };
                p.circle_filled(pt, rad.clamp(1.3, 4.0), col_dot);
            }
        }
    }

    // 5. Floating frontier viewpoint beacons (`A`, `B`, `C`) clipped behind walls.
    for cand in candidates.iter().take(3) {
        let wx = cand.pose.x_m;
        let wy = cand.pose.y_m;
        if let Some((top_pt, depth)) = cam.project_world(wx, wy, 0.25)
            && rect.contains(top_pt)
        {
            let col = (((top_pt.x - rect.left()) / col_w) as usize).min(cols.saturating_sub(1));
            if depth <= tall_depth_buf[col] + 0.06 {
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
                let dist_m = (wx - overlay.pose.x_m).hypot(wy - overlay.pose.y_m);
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

    // 6. Shared AR driving trajectory ribbon + compass + clearance HUD.
    draw_fpv_ar_overlay(&p, rect, &cam, overlay);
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
    draw_fpv_ar_overlay(&p, img_rect, &cam, overlay);
}

fn draw_fpv_ar_overlay(p: &Painter, rect: Rect, cam: &FpvCamera, overlay: &FpvOverlayState) {
    // 1. Dynamic curved chassis-width trajectory ribbon on floor plane (z = 0.005 m).
    // Note: projected in the rover's body frame (independent of gimbal pan, so panning
    // the gimbal lets you look away from your wheels and see where the chassis is going!).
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
            if let Some(a) = prev
                && let Some((sa, sb)) = cam.project_segment(a, pt)
            {
                p.line_segment(
                    [sa, sb],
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
        let s_start = 0.14;
        if max_dist > s_start + 0.04 {
            for &side in &[-CHASSIS_HALF_WIDTH_M, CHASSIS_HALF_WIDTH_M] {
                let mut prev = eval_arc(s_start, side);
                for i in 1..=samples_n {
                    let s = s_start + (max_dist - s_start) * (i as f64 / samples_n as f64);
                    let cur = eval_arc(s, side);
                    if let Some((sa, sb)) = cam.project_segment(prev, cur) {
                        p.line_segment([sa, sb], Stroke::new(2.4_f32, ribbon_col));
                    }
                    prev = cur;
                }
            }
            // Distance cross-rungs at 0.30 m, 0.60 m, 1.00 m (plus tip bar).
            for &rung_s in &[0.30, 0.60, 1.00, max_dist] {
                if rung_s > s_start && rung_s <= max_dist + 1e-4 {
                    let l_pt = eval_arc(rung_s, -CHASSIS_HALF_WIDTH_M);
                    let r_pt = eval_arc(rung_s, CHASSIS_HALF_WIDTH_M);
                    if let Some((sa, sb)) = cam.project_segment(l_pt, r_pt) {
                        let w = if (rung_s - max_dist).abs() < 1e-3 {
                            2.2_f32
                        } else {
                            1.2_f32
                        };
                        p.line_segment([sa, sb], Stroke::new(w, ribbon_col));
                    }
                }
            }
        }
    }

    // 2. Top compass heading tape + gimbal offset tick.
    let tape_w = (rect.width() * 0.46).clamp(180.0, 380.0);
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
    if overlay.gimbal_pan_deg.abs() > 1.0 || overlay.gimbal_tilt_deg.abs() > 1.0 {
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

    // 3. Top-left mode / FPS pill.
    let badge_text = match overlay.fps {
        Some(fps) if fps > 0.1 => format!("{} · {:.0} FPS", overlay.mode_badge, fps),
        _ => overlay.mode_badge.clone(),
    };
    let badge_pos = pos2(rect.left() + 12.0, rect.top() + 14.0);
    p.rect_filled(
        Rect::from_min_size(
            pos2(badge_pos.x - 6.0, badge_pos.y - 4.0),
            eframe::egui::vec2(badge_text.len() as f32 * 6.5 + 14.0, 20.0),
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

    // 4. Drive lockout or obstacle clearance / Soft-Wall Reflex callout.
    if let Some(lockout) = overlay.drive_lockout {
        let col = Color32::from_rgb(255, 192, 96);
        let box_rect = Rect::from_center_size(
            pos2(rect.center().x, rect.bottom() - 22.0),
            eframe::egui::vec2(lockout.len() as f32 * 6.8 + 18.0, 22.0),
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
    } else if let Some(clr) = overlay.forward_clearance_m
        && (clr < 0.65 || overlay.reflex_scale < 0.98 || overlay.reflex_veto)
    {
        let (msg, col) = if overlay.reflex_veto || overlay.reflex_scale <= 0.01 {
            (
                format!("REFLEX STOP · {clr:.2}m"),
                Color32::from_rgb(245, 102, 102),
            )
        } else if overlay.reflex_scale < 0.98 {
            (
                format!("SOFT WALL {:.0}% · {clr:.2}m", overlay.reflex_scale * 100.0),
                Color32::from_rgb(255, 192, 96),
            )
        } else {
            (format!("CLR {clr:.2}m"), Color32::from_rgb(142, 226, 208))
        };
        let box_rect = Rect::from_center_size(
            pos2(rect.center().x, rect.bottom() - 22.0),
            eframe::egui::vec2(msg.len() as f32 * 7.0 + 18.0, 22.0),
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

    // 5. Bottom-right compact telemetry pill (gear, speed, clutch role).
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
}
