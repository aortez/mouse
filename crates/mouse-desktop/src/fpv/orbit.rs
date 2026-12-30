//! Perspective inspection view. A pitched lens sees the tops of boxes and
//! projects vertical edges at different angles across the screen, so the
//! cylindrical windshield's vertical wall columns don't apply here.
use super::{FpvCamera, NEAR_PLANE_M, SENSOR_WALL_HEIGHT_M, WallKind, WallSeg, shade_wall_color};
use eframe::egui::{Color32, Painter, Shape, Stroke};
use mouse_sim::occupancy::{CellState, OccupancyGrid};

type Point = (f64, f64, f64);

/// Clip the face against the lens near plane before the perspective divide.
fn face(p: &Painter, cam: &FpvCamera, corners: [Point; 4], color: Color32) {
    let view = corners.map(|(x, y, z)| cam.world_to_cam(x, y, z));
    let near = NEAR_PLANE_M + 1e-5;
    let mut polygon = Vec::with_capacity(5);
    let mut a = view[3];
    for b in view {
        if (a.2 < near) != (b.2 < near) {
            let t = (near - a.2) / (b.2 - a.2);
            polygon.extend(cam.project_cam(a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t, near));
        }
        if b.2 >= near {
            polygon.extend(cam.project_cam(b.0, b.1, b.2));
        }
        a = b;
    }
    if polygon.len() >= 3 {
        p.add(Shape::convex_polygon(polygon, color, Stroke::NONE));
    }
}

/// Keep the existing marker occlusion test in camera depth at scan height.
/// Reciprocal depth varies linearly along a projected edge.
fn record_depth(cam: &FpvCamera, a: Point, b: Point, buf: &mut [f64]) {
    let project = |(x, y, z)| {
        cam.project_world(x, y, z).map(|(pt, d)| {
            (
                f64::from((pt.x - cam.rect.left()) / cam.rect.width()) * buf.len() as f64,
                d.recip(),
            )
        })
    };
    let (Some(mut left), Some(mut right)) = (project(a), project(b)) else {
        return;
    };
    if left.0 > right.0 {
        std::mem::swap(&mut left, &mut right);
    }
    let start = left.0.floor() as usize;
    let end = (right.0.ceil() as usize).min(buf.len());
    if start >= end {
        return;
    }
    for (i, slot) in buf[start..end].iter_mut().enumerate() {
        let t = (((i + start) as f64 + 0.5 - left.0) / (right.0 - left.0).max(1e-8)).clamp(0., 1.);
        *slot = slot.min((left.1 + (right.1 - left.1) * t).recip());
    }
}

fn shade(color: Color32, strength: f32) -> Color32 {
    let [r, g, b, _] = color.gamma_multiply(strength).to_array();
    Color32::from_rgb(r, g, b)
}

struct Block {
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    height: f64,
    color: Color32,
    edge: Color32,
    inside: bool,
}

impl Block {
    fn distance(&self, cam: &FpvCamera) -> f64 {
        if self.inside {
            return f64::INFINITY;
        }
        (cam.pos_x - cam.pos_x.clamp(self.x0, self.x1))
            .hypot(cam.pos_y - cam.pos_y.clamp(self.y0, self.y1))
    }
}

fn draw(
    p: &Painter,
    cam: &FpvCamera,
    mut blocks: Vec<Block>,
    laser_height: f64,
    depth: &mut [f64],
    mut tall: Option<&mut [f64]>,
) {
    blocks.sort_by(|a, b| b.distance(cam).total_cmp(&a.distance(cam)));
    for block in blocks {
        let Block {
            x0,
            y0,
            x1,
            y1,
            height: h,
            color,
            edge,
            inside,
        } = block;
        let top = [(x0, y0, h), (x1, y0, h), (x1, y1, h), (x0, y1, h)];
        if !inside && cam.pos_z > h {
            face(p, cam, top, color);
        }
        for (i, visible) in [
            cam.pos_y < y0,
            cam.pos_x > x1,
            cam.pos_y > y1,
            cam.pos_x < x0,
        ]
        .into_iter()
        .enumerate()
        {
            if visible == inside {
                continue;
            }
            let a = top[i];
            let b = top[(i + 1) % 4];
            let strength = if i % 2 == 0 { 0.92 } else { 0.74 };
            face(
                p,
                cam,
                [a, b, (b.0, b.1, 0.), (a.0, a.1, 0.)],
                shade(color, strength),
            );
            cam.draw_segment(p, a, b, Stroke::new(1.35, edge));
            let (l, r) = ((a.0, a.1, laser_height), (b.0, b.1, laser_height));
            record_depth(cam, l, r, depth);
            if h >= 0.45
                && let Some(buf) = tall.as_deref_mut()
            {
                record_depth(cam, l, r, buf);
            }
        }
    }
}

pub(super) fn draw_room(
    p: &Painter,
    cam: &FpvCamera,
    segments: &[WallSeg],
    laser_height: f64,
    depth: &mut [f64],
    tall: &mut [f64],
) {
    // collect_room_segments emits the four sides of each rectangle in order.
    let blocks = segments
        .chunks_exact(4)
        .map(|s| {
            let (a, c) = (s[0], s[2]);
            let range = ((a.x0 + c.x0) * 0.5 - cam.pos_x).hypot((a.y0 + c.y0) * 0.5 - cam.pos_y);
            Block {
                x0: a.x0,
                y0: a.y0,
                x1: c.x0,
                y1: c.y0,
                height: a.height_m,
                color: shade_wall_color(a.kind, 1., range),
                edge: a.kind.edge_rgb(),
                inside: matches!(a.kind, WallKind::OuterWall),
            }
        })
        .collect();
    draw(p, cam, blocks, laser_height, depth, Some(tall));
}

pub(super) fn draw_grid(
    p: &Painter,
    cam: &FpvCamera,
    grid: &OccupancyGrid,
    laser_height: f64,
    depth: &mut [f64],
) {
    let mut blocks = vec![];
    let cell = grid.cell_m();
    let span = |pos: f64, min: f64, count: usize| {
        let lo = ((pos - 5.5 - min) / cell).floor() as usize;
        let hi = ((pos + 5.5 - min) / cell).ceil() as usize;
        lo..hi.min(count)
    };
    let cols = span(cam.pos_x, grid.min_x_m(), grid.cols());
    for row in span(cam.pos_y, grid.min_y_m(), grid.rows()) {
        for col in cols.clone() {
            if grid.state(col, row) != CellState::Occupied {
                continue;
            }
            let (x, y) = grid.cell_center(col, row);
            let range = (x - cam.pos_x).hypot(y - cam.pos_y);
            if range > 5.5 {
                continue;
            }
            let fresh = grid.change_age(col, row).is_some_and(|a| a <= 2);
            let color = if fresh {
                Color32::from_rgb(72, 178, 192)
            } else {
                Color32::from_rgb(66, 128, 158)
            };
            let strength = (0.32 + 0.68 * (-0.28 * range).exp() as f32)
                * (0.68 + 0.32 * grid.confidence(col, row).max(0.));
            blocks.push(Block {
                x0: x - cell * 0.5,
                y0: y - cell * 0.5,
                x1: x + cell * 0.5,
                y1: y + cell * 0.5,
                height: SENSOR_WALL_HEIGHT_M,
                color: shade(color, strength),
                edge: if fresh {
                    Color32::from_rgb(132, 248, 238)
                } else {
                    Color32::from_rgb(112, 196, 218)
                },
                inside: false,
            });
        }
    }
    draw(p, cam, blocks, laser_height, depth, None);
}
