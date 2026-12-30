//! Perspective inspection view. A pitched lens sees the tops of boxes and
//! projects vertical edges at different angles across the screen, so the
//! cylindrical windshield's vertical wall columns don't apply here.
use super::{
    DepthBuffer, FpvCamera, NEAR_PLANE_M, SENSOR_WALL_HEIGHT_M, WallKind, WallSeg, shade_wall_color,
};
use eframe::egui::{Color32, Painter, Pos2, Shape, Stroke};
use mouse_sim::occupancy::{CellState, OccupancyGrid};

type Point = (f64, f64, f64);

impl FpvCamera {
    /// Perspective wall and guide fills share one clip before perspective divide.
    pub(super) fn project_polygon(&self, points: &[[f64; 3]]) -> Vec<(Pos2, f64)> {
        let view: Vec<_> = points
            .iter()
            .map(|&[x, y, z]| self.world_to_cam(x, y, z).into())
            .collect();
        crate::inspection::clip_z(&view, NEAR_PLANE_M + 1e-5)
            .into_iter()
            .filter_map(|[r, u, d]| self.project_cam(r, u, d).map(|pt| (pt, d)))
            .collect()
    }
}

pub(super) fn face(
    p: &Painter,
    cam: &FpvCamera,
    depth: &mut DepthBuffer,
    corners: [Point; 4],
    color: Color32,
) {
    let polygon = cam.project_polygon(&corners.map(Into::into));
    if polygon.len() >= 3 {
        depth.rasterize(&polygon);
        p.add(Shape::convex_polygon(
            polygon.into_iter().map(|(pt, _)| pt).collect(),
            color,
            Stroke::NONE,
        ));
    }
}

impl DepthBuffer {
    /// Scan-convert each convex face at cell centers. Interpolate reciprocal
    /// depth on both edges and spans, which is linear after perspective divide.
    pub(super) fn rasterize(&mut self, face: &[(Pos2, f64)]) {
        let pts: Vec<_> = face
            .iter()
            .map(|&(p, d)| (self.cell(p), d.recip()))
            .collect();
        let mut top = self.rows;
        let mut bottom = 0;
        for (p, _) in &pts {
            top = top.min(p.y as usize);
            bottom = bottom.max(p.y.ceil() as usize);
        }
        for row in top..bottom.min(self.rows) {
            let y = row as f32 + 0.5;
            let mut left = (f32::INFINITY, 0.);
            let mut right = (f32::NEG_INFINITY, 0.);
            let (mut a, mut za) = pts[pts.len() - 1];
            for &(b, zb) in &pts {
                if (a.y > y) != (b.y > y) {
                    let t = (y - a.y) / (b.y - a.y);
                    let hit = (a.x + (b.x - a.x) * t, za + (zb - za) * f64::from(t));
                    if hit.0 < left.0 {
                        left = hit;
                    }
                    if hit.0 > right.0 {
                        right = hit;
                    }
                }
                (a, za) = (b, zb);
            }
            let start = (left.0 - 0.5).ceil() as usize;
            let end = (right.0 - 0.5).ceil() as usize;
            for col in start..end.min(self.cols) {
                let t = f64::from((col as f32 + 0.5 - left.0) / (right.0 - left.0));
                let slot = &mut self.values[row * self.cols + col];
                *slot = slot.min((left.1 + (right.1 - left.1) * t).recip());
            }
        }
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

fn draw(p: &Painter, cam: &FpvCamera, mut blocks: Vec<Block>, depth: &mut DepthBuffer) {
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
            face(p, cam, depth, top, color);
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
                depth,
                [a, b, (b.0, b.1, 0.), (a.0, a.1, 0.)],
                shade(color, strength),
            );
            cam.draw_segment(p, a, b, Stroke::new(1.35_f32, edge));
        }
    }
}

pub(super) fn draw_room(
    p: &Painter,
    cam: &FpvCamera,
    segments: &[WallSeg],
    depth: &mut DepthBuffer,
) {
    // collect_room_segments emits the four sides of each rectangle in order.
    let blocks = segments
        .as_chunks::<4>()
        .0
        .iter()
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
    draw(p, cam, blocks, depth);
}

pub(super) fn draw_grid(
    p: &Painter,
    cam: &FpvCamera,
    grid: &OccupancyGrid,
    depth: &mut DepthBuffer,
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
    draw(p, cam, blocks, depth);
}
