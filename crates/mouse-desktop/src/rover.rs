//! D03 assembly shared by the map, Chase and Orbit. Local metres are right, forward,
//! up, with the origin on the floor halfway between the axles.

use eframe::egui::{
    Color32, ColorImage, Id, Mesh, Painter, Pos2, Rect, TextureFilter, TextureHandle,
    TextureOptions, emath::Rot2, pos2,
};

use mouse_sim::chassis::{DATA, FACES_START, vertices};

/// Radius of the laser band in the D03 assembly.
pub(crate) const LASER_RADIUS_M: f64 = 0.01805;

fn faces() -> impl Iterator<Item = ([usize; 3], Color32)> {
    DATA[FACES_START..].as_chunks::<9>().0.iter().map(|f| {
        let indices = [0, 2, 4].map(|i| u16::from_le_bytes([f[i], f[i + 1]]) as usize);
        (indices, Color32::from_rgb(f[6], f[7], f[8]))
    })
}

#[derive(Clone, Copy, PartialEq)]
pub(crate) enum View {
    Map,
    Chase {
        yaw_rad: f32,
        back_m: f32,
        height_m: f32,
        perspective_pitch: Option<f32>,
        support: Option<mouse_sim::terrain::Attitude>,
    },
}

#[derive(Clone)]
struct Render {
    view: View,
    bounds: Rect,
    texture: TextureHandle,
}

pub(crate) fn project_map([x, y, z]: [f64; 3]) -> Option<(Pos2, f64)> {
    // In the overhead view, forward is up and taller surfaces are nearer.
    Some((pos2(x as f32, -y as f32), -z))
}

/// Cache just the last body-relative projection of each view. Driving, map
/// rotation and resizing only transform the textured quad.
pub(crate) fn draw(
    painter: &Painter,
    view: View,
    origin: Pos2,
    scale: f32,
    rotation: f32,
    project: impl Fn([f64; 3]) -> Option<(Pos2, f64)>,
) {
    let ctx = painter.ctx();
    let id = Id::new(("mouse-d03", view == View::Map));
    let cached = ctx.data(|d| d.get_temp::<Render>(id));
    let render = if let Some(render) = cached.filter(|r| r.view == view) {
        render
    } else {
        let Some((bounds, image)) = rasterize(view, project) else {
            return;
        };
        let options = TextureOptions::LINEAR.with_mipmap_mode(Some(TextureFilter::Linear));
        let texture = ctx.load_texture("mouse-d03", image, options);
        let render = Render {
            view,
            bounds,
            texture,
        };
        ctx.data_mut(|d| d.insert_temp(id, render.clone()));
        render
    };

    let rect = Rect::from_min_max(
        origin + render.bounds.min.to_vec2() * scale,
        origin + render.bounds.max.to_vec2() * scale,
    );
    let mut mesh = Mesh::with_texture(render.texture.id());
    mesh.add_rect_with_uv(
        rect,
        Rect::from_min_max(Pos2::ZERO, pos2(1., 1.)),
        Color32::WHITE,
    );
    mesh.rotate(Rot2::from_angle(rotation), origin);
    painter.add(mesh);
}

/// egui draws in submission order. Resolve the solid parts against a small
/// local depth buffer first so the deck, sensors and far wheels occlude correctly.
fn rasterize(
    view: View,
    project: impl Fn([f64; 3]) -> Option<(Pos2, f64)>,
) -> Option<(Rect, ColorImage)> {
    let mut points: Vec<_> = vertices().map(project).collect();
    let mut bounds = Rect::NOTHING;
    for &(pt, _) in points.iter().flatten() {
        bounds.extend_with(pt);
    }
    if !bounds.is_positive() {
        return None;
    }
    let (resolution, border) = match view {
        View::Map => (192., 6.),
        View::Chase {
            perspective_pitch: Some(_),
            ..
        } => (640., 1.),
        _ => (384., 1.),
    };
    let scale = resolution / bounds.size().max_elem();
    bounds = bounds.expand(border / scale);
    let size = (bounds.size() * scale).ceil();
    bounds.max = bounds.min + size / scale;
    let [width, height] = [size.x as usize, size.y as usize];
    let mut image = ColorImage::filled([width, height], Color32::TRANSPARENT);
    let mut depth = vec![f32::INFINITY; width * height];
    for (pt, _) in points.iter_mut().flatten() {
        *pt = ((*pt - bounds.min) * scale).to_pos2();
    }
    for ([a, b, c], color) in faces() {
        let (Some((a, za)), Some((b, zb)), Some((c, zc))) = (points[a], points[b], points[c])
        else {
            continue;
        };
        draw_face(&mut image, &mut depth, [a, b, c], [za, zb, zc], color);
    }
    // Draw the map rim inside the silhouette so it doesn't enlarge the tread.
    if view == View::Map {
        for y in 4..height - 4 {
            for x in 4..width - 4 {
                let i = y * width + x;
                if depth[i].is_finite()
                    && [i - 4, i + 4, i - 4 * width, i + 4 * width]
                        .iter()
                        .any(|&j| depth[j].is_infinite())
                {
                    image.pixels[i] = Color32::from_rgb(105, 227, 206);
                }
            }
        }
    }
    Some((bounds, image))
}

fn draw_face(
    image: &mut ColorImage,
    depth: &mut [f32],
    [a, b, c]: [Pos2; 3],
    distances: [f64; 3],
    color: Color32,
) {
    let ab = b - a;
    let ac = c - a;
    let area = ab.x * ac.y - ab.y * ac.x;
    // Front faces have negative signed area after the screen Y flip.
    if area >= 0.0 {
        return;
    }
    let min = a.min(b).min(c);
    let max = a.max(b).max(c);
    let [za, zb, zc] = distances.map(|z| z as f32);
    // Barycentric coordinates at pixel centres, with constant gradients per face.
    let ab = ab / area;
    let ac = ac / area;
    for y in min.y as usize..max.y.ceil() as usize {
        let dy = y as f32 + 0.5 - a.y;
        for x in min.x as usize..max.x.ceil() as usize {
            let dx = x as f32 + 0.5 - a.x;
            let u = dx * ac.y - dy * ac.x;
            let v = ab.x * dy - ab.y * dx;
            if u >= 0.0 && v >= 0.0 && u + v <= 1.0 {
                let z = za + u * (zb - za) + v * (zc - za);
                let i = y * image.width() + x;
                if z < depth[i] {
                    depth[i] = z;
                    image.pixels[i] = color;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn overhead_silhouette_includes_wheels_and_leaves_nose_corners_clear() {
        let (bounds, image) = rasterize(View::Map, project_map).unwrap();
        let covered = |right_mm: f32, forward_mm: f32| {
            let pt = pos2(right_mm / 1000., -forward_mm / 1000.);
            let uv = (pt - bounds.min) / bounds.size();
            let x = (uv.x * image.width() as f32) as usize;
            let y = (uv.y * image.height() as f32) as usize;
            image[(x, y)] != Color32::TRANSPARENT
        };
        for x in [-65., 65.] {
            assert!(covered(x, 48.5) && covered(x, -48.5));
            assert!(!covered(x, 96.) && !covered(x, -96.));
        }
        assert!(covered(0., 99.));
        assert!(!covered(0., -99.));
    }

    #[test]
    fn installed_d03_matches_cad_about_the_axle_midpoint() {
        assert_eq!((DATA.len() - FACES_START) % 9, 0);
        let vertices: Vec<_> = vertices().collect();
        let mut min = [f64::INFINITY; 3];
        let mut max = [f64::NEG_INFINITY; 3];
        let mut radius = 0.0_f64;
        for (indices, _) in faces() {
            for i in indices {
                let mm = vertices[i].map(|m| m * 1000.0);
                for axis in 0..3 {
                    min[axis] = min[axis].min(mm[axis]);
                    max[axis] = max[axis].max(mm[axis]);
                }
                radius = radius.max(mm[0].hypot(mm[1]));
            }
        }
        // Tire edges, rear antenna, front USB elbow, floor and scanner lid.
        for (actual, expected) in min
            .into_iter()
            .chain(max)
            .zip([-86.243, -102.48, 0.003, 86.143, 101.27, 166.522])
        {
            assert!(
                (actual - expected).abs() < 0.01,
                "{actual} vs {expected} mm"
            );
        }
        // Tread simplification may move the farthest lug slightly.
        assert!((radius - 119.749).abs() < 0.5);
    }
}
