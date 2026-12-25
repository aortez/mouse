//! CPU-only rasterizer. Also used by Playtime's standalone Mouse adapter.
use super::landmarks::{FREE, OCCUPIED, Point, SpatialMap};
use ab_glyph::{Font, FontRef, PxScale, ScaleFont, point};
use tiny_skia::{FillRule, Paint, PathBuilder, Pixmap, Rect, Stroke, Transform};

pub const WIDTH: u32 = 1024;
pub const HEIGHT: u32 = 800;
type Color = [u8; 4];
type XY = (f32, f32);
const INK: Color = [19, 33, 49, 255];
const DIM: Color = [81, 102, 121, 255];
const PAPER: Color = [249, 250, 246, 255];
const FLOOR: Color = [255, 255, 255, 255];
const HAZE: Color = [213, 223, 231, 255];
const TEAL: Color = [0, 115, 112, 255];
const BLUE: Color = [25, 84, 192, 255];
const RED: Color = [198, 49, 34, 255];
const AMBER: Color = [233, 157, 21, 255];
const ROUTES: [Color; 5] = [
    BLUE,
    [117, 65, 181, 255],
    [0, 120, 81, 255],
    [135, 76, 21, 255],
    [194, 43, 116, 255],
];

fn paint(c: Color) -> Paint<'static> {
    let mut p = Paint::default();
    p.set_color_rgba8(c[0], c[1], c[2], c[3]);
    p
}

pub(super) struct Canvas {
    pix: Pixmap,
    font: FontRef<'static>,
}
impl Canvas {
    pub(super) fn new(w: u32, h: u32) -> Self {
        Self {
            pix: Pixmap::new(w, h).expect("fixed image size"),
            font: FontRef::try_from_slice(epaint_default_fonts::HACK_REGULAR)
                .expect("embedded font"),
        }
    }
    pub(super) fn rect(&mut self, x: f32, y: f32, w: f32, h: f32, c: Color) {
        if let Some(r) = Rect::from_xywh(x, y, w, h) {
            self.pix
                .fill_rect(r, &paint(c), Transform::identity(), None);
        }
    }
    pub(super) fn disk(&mut self, (x, y): XY, r: f32, c: Color) {
        if let Some(path) = PathBuilder::from_circle(x, y, r) {
            self.pix.fill_path(
                &path,
                &paint(c),
                FillRule::Winding,
                Transform::identity(),
                None,
            );
        }
    }
    pub(super) fn polygon(&mut self, pts: &[XY], c: Color) {
        let mut b = PathBuilder::new();
        for (i, &(x, y)) in pts.iter().enumerate() {
            if i == 0 {
                b.move_to(x, y)
            } else {
                b.line_to(x, y)
            }
        }
        b.close();
        if let Some(path) = b.finish() {
            self.pix.fill_path(
                &path,
                &paint(c),
                FillRule::Winding,
                Transform::identity(),
                None,
            );
        }
    }
    pub(super) fn line(&mut self, a: XY, b: XY, width: f32, c: Color) {
        let mut p = PathBuilder::new();
        p.move_to(a.0, a.1);
        p.line_to(b.0, b.1);
        if let Some(path) = p.finish() {
            let stroke = Stroke {
                width,
                line_cap: tiny_skia::LineCap::Round,
                ..Default::default()
            };
            self.pix
                .stroke_path(&path, &paint(c), &stroke, Transform::identity(), None);
        }
    }
    pub(super) fn text(&mut self, mut x: f32, y: f32, size: f32, label: &str, c: Color) {
        let scale = PxScale::from(size);
        let font = self.font.as_scaled(scale);
        let w = self.pix.width() as i32;
        let h = self.pix.height() as i32;
        for ch in label.chars() {
            let id = font.glyph_id(ch);
            if let Some(g) = self
                .font
                .outline_glyph(id.with_scale_and_position(scale, point(x, y)))
            {
                let bounds = g.px_bounds();
                let buf = self.pix.data_mut();
                g.draw(|xx, yy, alpha| {
                    let px = bounds.min.x as i32 + xx as i32;
                    let py = bounds.min.y as i32 + yy as i32;
                    if (0..w).contains(&px) && (0..h).contains(&py) {
                        let i = ((py * w + px) * 4) as usize;
                        for k in 0..3 {
                            buf[i + k] =
                                ((1. - alpha) * buf[i + k] as f32 + alpha * c[k] as f32) as u8;
                        }
                    }
                });
            }
            x += font.h_advance(id);
        }
    }
    pub(super) fn finish(self) -> Result<Vec<u8>, String> {
        self.pix.encode_png().map_err(|e| e.to_string())
    }
}

fn offset(p: XY, angle: f32, length: f32) -> XY {
    let (s, c) = angle.to_radians().sin_cos();
    (p.0 + s * length, p.1 - c * length)
}

const CENTER: XY = (382., 420.);
fn project(map: &SpatialMap, pt: Point, ppm: f32) -> XY {
    let (f, r) = map.pose.local(pt);
    (CENTER.0 + r as f32 * ppm, CENTER.1 - f as f32 * ppm)
}

/// Produce a robot-centred map, looking up the page in the direction of the chassis.
pub fn render_png(map: &SpatialMap) -> Result<Vec<u8>, String> {
    map.validate()?;
    let mut canvas = Canvas::new(WIDTH, HEIGHT);
    let c = &mut canvas;
    c.rect(0., 0., WIDTH as f32, HEIGHT as f32, PAPER);
    // Fit known cells (a large unexplored border must not shrink a small room).
    let mut extent = 1.3_f64;
    for (i, &state) in map.cells.iter().enumerate() {
        if state == 0 {
            continue;
        }
        let p = Point::new(
            map.min_x_m + (0.5 + (i % map.cols) as f64) * map.cell_m,
            map.min_y_m + (0.5 + (i / map.cols) as f64) * map.cell_m,
        );
        let (f, r) = map.pose.local(p);
        extent = extent.max(f.abs()).max(r.abs());
    }
    for pt in map
        .landmarks
        .iter()
        .map(|p| p.position)
        .chain(map.viewpoints.iter().map(|v| v.pose.position))
        .chain(map.trail.iter().copied())
    {
        let (f, r) = map.pose.local(pt);
        extent = extent.max(f.abs()).max(r.abs());
    }
    let ppm = (326. / (extent + map.cell_m)) as f32;
    let xy = |p| project(map, p, ppm);
    let (sin, cos) = map.pose.heading_deg.to_radians().sin_cos();
    let pixels = c.pix.data_mut();
    for y in 60..780 {
        let f = (CENTER.1 - y as f32) / ppm;
        for x in 22..742 {
            let r = (x as f32 - CENTER.0) / ppm;
            let pos = Point::new(
                map.pose.position.x_m + f as f64 * sin + r as f64 * cos,
                map.pose.position.y_m + f as f64 * cos - r as f64 * sin,
            );
            let grid = ((f * 2.).round() - f * 2.)
                .abs()
                .min(((r * 2.).round() - r * 2.).abs())
                * ppm
                < 0.9;
            let color = match map.cell(pos) {
                Some(OCCUPIED) => INK,
                Some(FREE) => {
                    if grid {
                        [227, 235, 236, 255]
                    } else {
                        FLOOR
                    }
                }
                _ => {
                    if grid {
                        [196, 209, 220, 255]
                    } else {
                        HAZE
                    }
                }
            };
            let i = (y * WIDTH as usize + x) * 4;
            pixels[i..i + 4].copy_from_slice(&color);
        }
    }
    // Draw the optical fan only when the geometry is known.
    if let Some((pan, fov)) = map.pan_deg.zip(map.camera_fov_deg) {
        let half = fov as f32 / 2.;
        let pan = pan as f32;
        let length = (ppm * 1.45).min(295.);
        let mut fan = vec![CENTER];
        for i in 0..=48 {
            fan.push(offset(
                CENTER,
                pan - half + 2. * half * (i as f32) / 48.,
                length,
            ));
        }
        c.polygon(&fan, [248, 186, 57, 66]);
        for a in [pan - half, pan + half] {
            c.line(CENTER, offset(CENTER, a, length), 2., AMBER);
        }
    }
    for pair in map.trail.windows(2) {
        c.line(xy(pair[0]), xy(pair[1]), 4., TEAL);
    }
    if let Some(start) = map.trail.first() {
        c.disk(xy(*start), 6., TEAL);
    }
    for (i, v) in map.viewpoints.iter().enumerate() {
        let ink = ROUTES[i % 5];
        let mut from = CENTER;
        for p in &v.path {
            let next = xy(*p);
            c.line(from, next, 6., [255, 255, 255, 194]);
            c.line(from, next, 3., ink);
            from = next;
        }
    }
    // Separate labels for co-located turn-in-place candidates.
    for (i, v) in map.viewpoints.iter().enumerate() {
        let p = xy(v.pose.position);
        let ink = ROUTES[i % 5];
        let rel = (v.pose.heading_deg - map.pose.heading_deg) as f32;
        let target = if (p.0 - CENTER.0).hypot(p.1 - CENTER.1) < 38. {
            let end = offset(CENTER, rel, 64.);
            c.line(CENTER, end, 3., ink);
            end
        } else {
            p
        };
        c.disk(target, 18., FLOOR);
        c.disk(target, 15., ink);
        c.text(
            target.0 - 6.,
            target.1 + 7.,
            22.,
            &v.id.chars().take(1).collect::<String>(),
            FLOOR,
        );
    }
    for (i, lm) in map.landmarks.iter().enumerate() {
        let p = xy(lm.position);
        let ink = if lm.keep_out { RED } else { INK };
        if lm.keep_out {
            let r = (lm.radius_m as f32 * ppm).max(12.);
            c.disk(p, r + 2., RED);
            c.disk(p, r, [255, 211, 193, 255]);
        }
        c.disk(p, 14., FLOOR);
        c.disk(p, 12., ink);
        c.text(p.0 - 5., p.1 + 5., 17., &(i + 1).to_string(), FLOOR);
    }
    // Body and optical axis.
    c.disk(CENTER, 24., FLOOR);
    c.disk(CENTER, 21., TEAL);
    c.polygon(
        &[(382., 403.), (394., 432.), (382., 427.), (370., 432.)],
        FLOOR,
    );
    if let Some(pan) = map.pan_deg {
        c.disk(offset(CENTER, pan as f32, 22.), 6., AMBER);
    }
    c.text(22., 39., 27., "MOUSE   /   LOCAL MAP", INK);
    c.text(517., 37., 17., "FORWARD IS UP", DIM);
    c.text(758., 38., 18., &format!("REV  {}", map.revision), DIM);
    c.text(766., 83., 20., "FIELD OF VIEW", INK);
    c.text(
        766.,
        112.,
        17.,
        &match map.pan_deg.zip(map.camera_fov_deg) {
            Some((pan, fov)) => format!("Pan {pan:+.0}°  FOV {fov:.0}°"),
            None => "Uncalibrated".into(),
        },
        DIM,
    );
    c.text(
        766.,
        137.,
        17.,
        &format!("Yaw {:.0}° CW", map.pose.heading_deg.rem_euclid(360.)),
        DIM,
    );
    for (i, (color, label)) in [
        (FLOOR, "Free"),
        (INK, "Occupied"),
        (HAZE, "Unknown"),
        (AMBER, "Camera"),
        (TEAL, "Trail"),
        (RED, "Keep out"),
    ]
    .iter()
    .enumerate()
    {
        let x = 766. + (i % 2) as f32 * 121.;
        let y = 170. + (i / 2) as f32 * 29.;
        c.rect(x, y - 13., 15., 15., DIM);
        c.rect(x + 1., y - 12., 13., 13., *color);
        c.text(x + 22., y, 18., label, INK);
    }
    c.line((766., 253.), (1000., 253.), 1., HAZE);
    c.text(766., 286., 20., "VIEWPOINTS", INK);
    c.text(766., 309., 15., "     bearing    new area", DIM);
    for (i, v) in map.viewpoints.iter().take(5).enumerate() {
        let y = 340. + i as f32 * 32.;
        let ink = ROUTES[i];
        c.disk((778., y - 6.), 12., ink);
        c.text(
            773.,
            y,
            17.,
            &v.id.chars().take(1).collect::<String>(),
            FLOOR,
        );
        let (f, r) = map.pose.local(v.pose.position);
        let angle = if f.hypot(r) < 0.05 {
            (v.pose.heading_deg - map.pose.heading_deg + 180.).rem_euclid(360.) - 180.
        } else {
            r.atan2(f).to_degrees()
        };
        c.text(
            803.,
            y,
            18.,
            &format!("{angle:+4.0}°   {:4.2} m²", v.predicted_new_m2),
            INK,
        );
    }
    if map.viewpoints.is_empty() {
        c.text(766., 342., 17., "No current candidates", DIM);
    }
    c.line((766., 491.), (1000., 491.), 1., HAZE);
    c.text(766., 525., 20., "LANDMARKS", INK);
    if map.landmarks.is_empty() {
        c.text(766., 557., 17., "No pins yet", DIM);
    }
    for (i, pin) in map.landmarks.iter().take(6).enumerate() {
        let y = 557. + i as f32 * 29.;
        let ink = if pin.keep_out { RED } else { INK };
        c.disk((778., y - 6.), 11., ink);
        c.text(774., y, 16., &(i + 1).to_string(), FLOOR);
        c.text(
            800.,
            y,
            17.,
            &pin.label.chars().take(21).collect::<String>(),
            ink,
        );
    }
    if map.landmarks.len() > 6 {
        c.text(
            766.,
            727.,
            16.,
            &format!("+ {} more", map.landmarks.len() - 6),
            DIM,
        );
    }
    let bar = if ppm > 201. { 0.5 } else { 1.0 };
    c.line((766., 746.), (766. + bar * ppm, 746.), 3., INK);
    for x in [766., 766. + bar * ppm] {
        c.line((x, 741.), (x, 750.), 2., INK);
    }
    c.text(766., 775., 16., &format!("{bar} m    Grid 0.5 m"), DIM);
    canvas.finish()
}
#[cfg(test)]
mod projection_tests {
    use super::super::landmarks::MapPose;
    use super::*;
    #[test]
    fn heading_east_puts_east_on_top_and_south_on_right() {
        let map = SpatialMap {
            revision: 0,
            pose: MapPose {
                heading_deg: 90.,
                ..Default::default()
            },
            min_x_m: -1.,
            min_y_m: -1.,
            cell_m: 1.,
            cols: 2,
            rows: 2,
            cells: vec![FREE; 4],
            pan_deg: Some(0.),
            camera_fov_deg: Some(60.),
            trail: vec![],
            landmarks: vec![],
            viewpoints: vec![],
        };
        assert_eq!(
            project(&map, Point::new(1., 0.), 100.),
            (CENTER.0, CENTER.1 - 100.)
        );
        assert_eq!(
            project(&map, Point::new(0., -1.), 100.),
            (CENTER.0 + 100., CENTER.1)
        );
    }
}
