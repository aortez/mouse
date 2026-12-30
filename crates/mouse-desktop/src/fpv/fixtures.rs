//! Test pieces have finite undersides, sloping tops and openings below floor.
use super::{DepthBuffer, FpvCamera, NEAR_PLANE_M, orbit};
use crate::depth_view::{surface_color, wheel_color};
use eframe::egui::{Color32, Painter, Rect, Stroke, pos2};
use mouse_sim::{
    chassis,
    depth::{Fixture, Surface},
    occupancy::Pose,
    patrol::DynamicRoom,
};

pub(super) fn draw_columns(
    p: &Painter,
    cam: &FpvCamera,
    room: &DynamicRoom,
    depth: &mut DepthBuffer,
) {
    if room.lane.is_none() {
        return;
    }
    let mut fixtures: Vec<_> = room.fixtures().collect();
    let distance = |f: &Surface| (cam.pos_y - (f.min[1] + f.max[1]) * 0.5).abs();
    fixtures.sort_by(|a, b| distance(b).total_cmp(&distance(a)));
    for f in fixtures {
        columns(p, cam, f, depth);
    }
}

pub(super) fn draw_orbit(p: &Painter, cam: &FpvCamera, f: Surface, depth: &mut DepthBuffer) {
    let [x0, y0] = f.min;
    let [x1, y1] = f.max;
    let top = [
        (x0, y0, f.z0),
        (x1, y0, f.z0),
        (x1, y1, f.z1),
        (x0, y1, f.z1),
    ];
    let color = surface_color(f.kind);
    let hole = f.kind == Fixture::StepDown;
    let base = if hole { 0. } else { f.base };
    let bottom = top.map(|(x, y, _)| (x, y, base));
    if cam.pos_z > f.height(cam.pos_y) {
        orbit::face(
            p,
            cam,
            depth,
            top,
            shade(color, if hole { 0.24 } else { 0.78 }),
        );
    } else if cam.pos_z < base {
        orbit::face(p, cam, depth, bottom, shade(color, 0.34));
    }
    for (i, facing) in [
        cam.pos_y < y0,
        cam.pos_x > x1,
        cam.pos_y > y1,
        cam.pos_x < x0,
    ]
    .into_iter()
    .enumerate()
    {
        let j = (i + 1) % 4;
        if facing != hole {
            orbit::face(
                p,
                cam,
                depth,
                [top[i], top[j], bottom[j], bottom[i]],
                shade(color, if i % 2 == 0 { 0.56 } else { 0.40 }),
            );
        }
        let rim = if hole { bottom } else { top };
        cam.draw_segment(p, rim[i], rim[j], Stroke::new(1.6_f32, color));
    }
}

fn shade(color: Color32, f: f32) -> Color32 {
    let [r, g, b, _] = color.gamma_multiply(f).to_array();
    Color32::from_rgb(r, g, b)
}

fn columns(p: &Painter, cam: &FpvCamera, f: Surface, depth: &mut DepthBuffer) {
    let color = surface_color(f.kind);
    for i in 0..depth.cols {
        let angle = cam.yaw_rad + ((i as f64 + 0.5) / depth.cols as f64 - 0.5) * cam.hfov_rad;
        let (sin, cos) = angle.sin_cos();
        let Some((t, far)) = f.span([cam.pos_x, cam.pos_y], [sin, cos]) else {
            continue;
        };
        let near = t.max(NEAR_PLANE_M + 1e-5);
        let far = far.min(depth.values[i]);
        if near >= far {
            continue;
        }
        let x = cam.rect.left() + i as f32 * depth.col_width();
        let strip = |t0, h0, t1, h1, shade_factor| {
            let (Some(a), Some(b)) = (cam.project_column_y(t0, h0), cam.project_column_y(t1, h1))
            else {
                return;
            };
            p.rect_filled(
                Rect::from_two_pos(pos2(x, a), pos2(x + depth.col_width() + 0.4, b)),
                0_f32,
                shade(color, shade_factor),
            );
        };
        let h = f.height(cam.pos_y + near * cos);
        let back = f.height(cam.pos_y + far * cos);
        if f.kind == Fixture::StepDown {
            strip(far, 0., near, 0., 0.4);
        } else {
            if cam.pos_z < f.base {
                strip(near, f.base, far, f.base, 0.32);
            }
            if cam.pos_z > f.height(cam.pos_y) {
                strip(near, h, far, back, 0.78);
            }
            // The near clipping plane is not a vertical side of the
            // target when the camera is inside its horizontal footprint.
            if t > NEAR_PLANE_M {
                strip(near, f.base, near, h, 0.55);
                if f.kind == Fixture::TableLeg {
                    depth.values[i] = near;
                }
            }
        }
    }
}

pub(super) fn contacts(p: &Painter, cam: &FpvCamera, room: &DynamicRoom, pose: Pose) {
    for wheel in chassis::wheels(room, pose) {
        let [x, y] = wheel.xy;
        if let Some((pt, d)) = cam.project_world(x, y, wheel.height_mm * 0.001)
            && cam.rect.contains(pt)
        {
            let r = (2.6 / d.clamp(0.38, 1.2)) as f32;
            p.circle(
                pt,
                r,
                wheel_color(&wheel),
                Stroke::new(1.35_f32, Color32::from_rgb(12, 29, 40)),
            );
        }
    }
}
