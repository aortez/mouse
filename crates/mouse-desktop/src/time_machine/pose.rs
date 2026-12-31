//! The comparison is display-only. Errors use simulator truth at each
//! recorded tick, never the current runtime while the player is scrubbing.
use super::*;
use egui::{Align2, FontId, Painter, Pos2, Sense, Shape, Stroke, Ui, pos2, vec2};
use mouse_sim::{
    chassis,
    comparison::bearing_deg,
    depth::world_xy,
    localization::{Mode, Profile, Reading, Settings},
};

const GOLD: Color32 = Color32::from_rgb(255, 190, 97);
const PINK: Color32 = Color32::from_rgb(255, 137, 202);

fn style(mode: Mode) -> (&'static str, Color32) {
    match mode {
        Mode::Wheels => ("A · Wheels", GOLD),
        Mode::Inertial => ("B · Wheels + IMU", BLUE),
        Mode::Fused => ("C · Full fusion", PINK),
    }
}

pub(crate) fn controls(ui: &mut Ui, settings: &mut Settings, compare: &mut bool, editable: bool) {
    ui.label(mono("POSE", FLOOR).strong());
    ui.add_enabled_ui(editable, |ui| pose_settings(ui, settings))
        .response
        .on_disabled_hover_text("Close the mission before restarting localization.");
    ui.checkbox(compare, "All ghosts")
        .on_hover_text("Also outline the two estimates that are not steering Mouse.");
}

fn pose_settings(ui: &mut Ui, settings: &mut Settings) {
    for mode in Mode::ALL {
        let (label, color) = style(mode);
        ui.selectable_value(&mut settings.mode, mode, RichText::new(label).color(color))
            .on_hover_text(match mode {
                Mode::Wheels => "Integrate forward motion and turns from the wheel encoders.",
                Mode::Inertial => "Use wheel distance and the IMU gyroscope for heading.",
                Mode::Fused => "Also match LiDAR sweeps to earlier observations to correct drift.",
            });
    }
    ui.separator();
    ui.label("Conditions");
    for (value, label, hint) in [
        (
            Profile::Ideal,
            "Ideal",
            "Calibrated sensors and instantaneous motors.",
        ),
        (
            Profile::Slip,
            "Slip + delay",
            "25 mm/s wheel slip, 40 ms motor lag and 120 ms LiDAR delay.",
        ),
        (
            Profile::Drift,
            "Slip + delay + bias",
            "Same slip and delay, plus left / right encoder errors of +3.5% / −0.5% and gyro bias of +0.35°/s.",
        ),
    ] {
        ui.selectable_value(&mut settings.profile, value, label)
            .on_hover_text(hint);
    }
    ui.separator();
}

fn error_mm(a: Pose, b: Pose) -> f64 {
    (a.x_m - b.x_m).hypot(a.y_m - b.y_m) * 1000.
}

/// Overlay the estimate in map coordinates. Both the trail and uncertainty
/// disk use the map scale, including in the small inset in replay.
pub(crate) fn paint(
    p: &Painter,
    r: Reading,
    trail: impl Iterator<Item = Pose>,
    compare: bool,
    scale: f32,
    project: impl Fn(f64, f64) -> Pos2,
) {
    let selected = r.settings.mode;
    let (_, color) = style(selected);
    let path: Vec<_> = trail
        .chain([r.selected().pose])
        .map(|q| project(q.x_m, q.y_m))
        .collect();
    if path.len() >= 2 {
        p.extend(Shape::dashed_line(
            &path,
            Stroke::new(2.0_f32, color),
            6.,
            4.,
        ));
    }
    for mode in Mode::ALL
        .into_iter()
        .filter(|&m| compare && m != selected)
        .chain([selected])
    {
        let estimate = r.estimate(mode);
        let pose = estimate.pose;
        let (_, color) = style(mode);
        let at = |pt| {
            let [x, y] = world_xy(pose, pt);
            project(x, y)
        };
        let center = at([0., 0.]);
        let active = mode == selected;
        if active {
            p.circle(
                center,
                estimate.radius_m as f32 * scale,
                color.gamma_multiply(0.09),
                Stroke::new(1.0_f32, color.gamma_multiply(0.80)),
            );
        }
        let hull = chassis::footprint().iter().copied().map(at).collect();
        let stroke = Stroke::new(if active { 1.8_f32 } else { 1. }, color);
        p.add(Shape::convex_polygon(
            hull,
            color.gamma_multiply(if active { 0.21 } else { 0.09 }),
            stroke,
        ));
        p.line_segment([at([-0.027, 0.059]), at([0., 0.095])], stroke);
        p.line_segment([at([0., 0.095]), at([0.027, 0.059])], stroke);
    }
}

impl TimeMachine {
    pub(crate) fn pose_panel(&self, ui: &mut Ui, rt: &ExperimentRuntime, r: Reading) {
        report(ui, r, rt.pose());
        let now = (rt.snapshot().sim_time_s * 1000.).round() as u64;
        let first = now.saturating_sub(10_000);
        let window = (now - first).max(2000);
        let values: Vec<_> = self
            .drive
            .frames
            .iter()
            .rev()
            .take_while(|f| f.ms >= first)
            .filter_map(|f| {
                let reading = f.localization?;
                Some((
                    f.ms,
                    Mode::ALL.map(|m| error_mm(reading.estimate(m).pose, f.pose)),
                    reading.corrections,
                ))
            })
            .collect();
        let max = values
            .iter()
            .flat_map(|(_, errors, _)| errors)
            .copied()
            .fold(5., f64::max);
        let max = (max / 5.).ceil() * 5.;
        let (rect, response) =
            ui.allocate_exact_size(vec2(ui.available_width(), 106.), Sense::hover());
        let p = ui.painter_at(rect);
        p.rect_filled(rect, 5., INK);
        let left = rect.left() + 7.;
        let right = rect.right() - 7.;
        let bottom = rect.bottom() - 14.;
        let top = rect.top() + 24.;
        let time = |ms| right - (right - left) * now.saturating_sub(ms) as f32 / window as f32;
        let height = |mm: f64| bottom - (bottom - top) * (mm / max) as f32;
        for y in [bottom, (top + bottom) * 0.5, top] {
            p.line_segment(
                [pos2(left, y), pos2(right, y)],
                Stroke::new(1.0_f32, Color32::from_rgb(32, 55, 70)),
            );
        }
        for (i, mode) in Mode::ALL.into_iter().enumerate() {
            let line: Vec<_> = values
                .iter()
                .map(|(ms, errors, _)| pos2(time(*ms), height(errors[i])))
                .collect();
            if line.len() >= 2 {
                let (_, color) = style(mode);
                p.circle_filled(line[0], 2.5, color);
                p.add(Shape::line(
                    line,
                    Stroke::new(
                        if r.settings.mode == mode {
                            2.1_f32
                        } else {
                            1.3
                        },
                        color,
                    ),
                ));
            }
        }
        for w in values.windows(2).filter(|w| w[0].2 != w[1].2) {
            let x = time(w[0].0);
            p.line_segment(
                [pos2(x, bottom + 5.), pos2(x, bottom + 9.)],
                Stroke::new(1.0_f32, PINK),
            );
        }
        p.text(
            pos2(left, rect.top() + 6.),
            Align2::LEFT_TOP,
            format!("0–{max:.0} mm"),
            FontId::monospace(11.),
            DIM,
        );
        p.text(
            pos2(right, rect.top() + 6.),
            Align2::RIGHT_TOP,
            format!("{:.1} s  →  now", window as f32 * 0.001),
            FontId::monospace(11.),
            DIM,
        );
        response.on_hover_text("Position error over time. Each pink tick marks a LiDAR correction to C. Press Space to inspect individual fixes.");
        correction(ui, r);
    }
}

pub(super) fn report(ui: &mut Ui, r: Reading, truth: Pose) {
    let active = r.settings.mode;
    let (rect, response) = ui.allocate_exact_size(vec2(ui.available_width(), 92.), Sense::hover());
    let p = ui.painter_at(rect);
    let left = rect.left() + 5.;
    let right = rect.right() - 5.;
    let split = right - 65.;
    for (x, align, header) in [
        (left, Align2::LEFT_CENTER, "POSE ERROR"),
        (split, Align2::RIGHT_CENTER, "DISTANCE"),
        (right, Align2::RIGHT_CENTER, "YAW"),
    ] {
        p.text(
            pos2(x, rect.top() + 8.),
            align,
            header,
            FontId::monospace(10.5),
            DIM,
        );
    }
    for (i, mode) in Mode::ALL.into_iter().enumerate() {
        let (label, color) = style(mode);
        let y = rect.top() + 30. + i as f32 * 24.;
        let pose = r.estimate(mode).pose;
        if mode == active {
            p.rect_filled(
                egui::Rect::from_min_max(pos2(rect.left(), y - 11.), pos2(rect.right(), y + 11.)),
                3.,
                color.gamma_multiply(0.12),
            );
            p.line_segment(
                [pos2(rect.left(), y - 8.), pos2(rect.left(), y + 8.)],
                Stroke::new(2.5_f32, color),
            );
        }
        p.text(
            pos2(left, y),
            Align2::LEFT_CENTER,
            label,
            FontId::proportional(12.5),
            color,
        );
        p.text(
            pos2(split, y),
            Align2::RIGHT_CENTER,
            format!("{:.1} mm", error_mm(pose, truth)),
            FontId::monospace(12.),
            color,
        );
        p.text(
            pos2(right, y),
            Align2::RIGHT_CENTER,
            format!("{:+.1}°", bearing_deg(pose.heading_deg, truth.heading_deg)),
            FontId::monospace(12.),
            color,
        );
    }
    response.on_hover_text("All three estimators see the same drive. The highlighted estimate controls the route. Errors compare each estimate with simulated truth.");
    let (_, color) = style(active);
    ui.label(mono(format!("Ghost ring   {:.1} mm uncertainty",r.selected().radius_m*1000.),color))
        .on_hover_text("Illustrative radius based on wheel travel and heading drift. Its statistical coverage has not been calibrated.");
}

pub(super) fn correction(ui: &mut Ui, r: Reading) {
    if r.rejected_scans > 0 {
        ui.colored_label(
            GOLD,
            format!("C · Holding odometry · {} unmatched", r.rejected_scans),
        );
    }
    let Some(fix) = r.last_correction else {
        ui.label(mono("C · No LiDAR corrections yet", DIM));
        return;
    };
    let dx = 1000. * (fix.matched.x_m - fix.prior.x_m);
    let dy = 1000. * (fix.matched.y_m - fix.prior.y_m);
    let yaw = bearing_deg(fix.matched.heading_deg, fix.prior.heading_deg);
    let (rect, response) = ui.allocate_exact_size(vec2(ui.available_width(), 66.), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 5., INK);
    // Corrections are often smaller than a pixel on the room map.
    let center = rect.left_center() + vec2(35., 0.);
    let grid = Stroke::new(1.0_f32, Color32::from_rgb(45, 67, 83));
    let radius = dx.hypot(dy).ceil().max(1.);
    for axis in [vec2(27., 0.), vec2(0., 27.)] {
        p.line_segment([center - axis, center + axis], grid);
    }
    p.circle_stroke(center, 25., grid);
    p.circle_filled(center, 2., DIM);
    let delta = vec2(dx as f32, -(dy as f32)) * (25. / radius as f32);
    p.arrow(center, delta, Stroke::new(1.8_f32, PINK));
    p.circle_filled(center + delta, 2.5, PINK);
    for (y, label, color) in [
        (-18., format!("C · LiDAR fix #{}", r.corrections), PINK),
        (
            0.,
            format!("{:.2} mm    {yaw:+.2}°", dx.hypot(dy)),
            Color32::WHITE,
        ),
        (
            18.,
            format!("{:.2} s  ·  {radius:.0} mm ring", fix.captured_at_s),
            DIM,
        ),
    ] {
        p.text(
            center + vec2(37., y),
            Align2::LEFT_CENTER,
            label,
            FontId::monospace(11.5),
            color,
        );
    }
    response.on_hover_text(format!(
        "Last correction to C, north up · {} inliers\nΔx {dx:+.2} mm    Δy {dy:+.2} mm\nTime is the original scan exposure. Press Space to inspect the replay.",fix.inliers
    ));
}
