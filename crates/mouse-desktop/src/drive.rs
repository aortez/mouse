//! Shared destination, steering and evidence overlays for the running
//! Playground and its frozen sensor history.
use crate::depth_view::{DROP, LOW};
use crate::time_machine::{BLUE, INK, STEER};
use eframe::egui::{self, Color32, Painter, Pos2, RichText, Stroke, Ui, vec2};
use mouse_sim::{
    chassis,
    depth::world_xy,
    destination::{DriveFrame, Status},
    occupancy::{Pose, RayKind},
    runtime::ExperimentRuntime,
    steering::Plan,
};

const ROUTE: Color32 = Color32::from_rgb(87, 250, 192);
const UNKNOWN: Color32 = Color32::from_rgb(174, 219, 249);

pub fn status_color(status: Status) -> Color32 {
    match status {
        Status::Driving | Status::Arrived => ROUTE,
        Status::Planning => BLUE,
        Status::Waiting => LOW,
        _ => DROP,
    }
}

pub fn summary(ui: &mut Ui, f: &DriveFrame) {
    let [x, y] = f.goal;
    ui.label(
        RichText::new(f.status.label())
            .color(status_color(f.status))
            .strong(),
    );
    ui.monospace(format!("Goal  {x:+.2}  {y:+.2} m"));
    if f.status == Status::Driving {
        ui.label(format!("{:.2} m left  ·  ~{:.1} s", f.remaining_m(), f.estimated_s))
            .on_hover_text(format!("Minimum centre clearance on the planned route  {:.0} mm. Travel time includes turning and settling.", f.clearance_m*1000.));
    }
    if f.reroutes > 0 {
        ui.label(RichText::new(format!("Detours  {}", f.reroutes)).color(LOW))
            .on_hover_text("Routes replaced because a new observation blocked the way");
    }
}

pub fn legend(ui: &mut Ui, arcs: &mut bool) {
    ui.colored_label(ROUTE, "Route");
    ui.colored_label(UNKNOWN, "··· Unseen");
    ui.colored_label(LOW, "○ Depth memory");
    ui.colored_label(STEER, "Steering");
    ui.checkbox(arcs,"C arcs")
        .on_hover_text("Show the alternatives and swept body. Blue circles are clear, red crosses mark shortened paths.");
}

/// Chassis-up local view alongside the north-up map. Keep the same
/// ground scale when the operator zooms out to see the whole route.
pub fn inspector(ui: &mut Ui, rt: &ExperimentRuntime, arcs: bool) {
    let pose = rt.navigation_pose();
    let (s, c) = pose.heading_deg.to_radians().sin_cos();
    let width = ui.available_width();
    let (rect, _) =
        ui.allocate_exact_size(vec2(width, (width * 0.75).min(262.)), egui::Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 6., INK);
    let origin = rect.center_bottom() - vec2(0., rect.height() * 0.23);
    let scale = rect.height() / 1.03;
    let project = |[x, y]: [f64; 2]| {
        let (x, y) = (x - pose.x_m, y - pose.y_m);
        origin + vec2((c * x - s * y) as f32, (-s * x - c * y) as f32) * scale
    };
    let muted = Color32::from_rgb(143, 168, 184);
    let guide = Stroke::new(1.0_f32, Color32::from_rgb(34, 57, 72));
    for radius in [0.2, 0.4, 0.6] {
        p.circle_stroke(origin, radius * scale, guide);
    }
    p.line_segment([rect.center_top(), origin], guide);
    let mount = rt.estimated_mount();
    let scan = mount.scanner_pose(rt.last_scan_pose());
    for &sample in rt.last_samples() {
        if let RayKind::Hit {
            bearing_deg,
            range_m,
        } = mount.classify(sample)
            && range_m < 1.1
        {
            let (sin, cos) = bearing_deg.to_radians().sin_cos();
            let hit = project(world_xy(scan, [sin * range_m, cos * range_m]));
            p.circle_filled(hit, 2., Color32::WHITE);
        }
    }
    if let Some(f) = rt.drive_frame() {
        paint(&p, f, true, arcs, |pt| Some(project(pt)));
    }
    let hull = chassis::footprint()
        .iter()
        .map(|&pt| project(world_xy(pose, pt)))
        .collect();
    p.add(egui::Shape::convex_polygon(
        hull,
        Color32::from_rgb(21, 52, 66),
        Stroke::new(1.6_f32, Color32::WHITE),
    ));
    p.arrow(
        origin + vec2(0., scale * 0.045),
        vec2(0., -scale * 0.115),
        Stroke::new(2.0_f32, ROUTE),
    );
    p.rect_filled(
        egui::Rect::from_min_size(rect.min + vec2(4., 4.), vec2(61., 19.)),
        3.,
        INK,
    );
    p.text(
        rect.min + vec2(10., 8.),
        egui::Align2::LEFT_TOP,
        "FORWARD",
        egui::FontId::monospace(10.5),
        muted,
    );
    let a = rect.left_bottom() + vec2(10., -11.);
    p.rect_filled(
        egui::Rect::from_min_size(a - vec2(5., 20.), vec2(0.2 * scale + 10., 26.)),
        3.,
        INK,
    );
    p.line_segment([a, a + vec2(scale * 0.2, 0.)], Stroke::new(2.0_f32, muted));
    p.text(
        a - vec2(0., 5.),
        egui::Align2::LEFT_BOTTOM,
        "20 cm",
        egui::FontId::monospace(10.5),
        muted,
    );
    ui.add_space(4.);
    let Some(f) = rt.drive_frame() else {
        if rt.mission().is_none() {
            ui.label(
                "Pick a destination on the map. Drag the amber box into the route to try a detour.",
            );
        }
        return;
    };
    let plan = &f.steering;
    let [x, y] = f.goal;
    let offset = (pose.x_m - x).hypot(pose.y_m - y);
    ui.horizontal_wrapped(|ui| {
        ui.strong(if f.status.active() {
            plan.action.label()
        } else {
            f.status.label()
        });
    });
    egui::Grid::new("sim_drive_stats")
        .spacing([16., 5.])
        .show(ui, |ui| {
            let mut row = |label: &str, value: String, color| {
                ui.colored_label(muted, label);
                ui.label(RichText::new(value).monospace().color(color));
                ui.end_row();
            };
            row(
                "Estimated to goal",
                format!("{:.0} mm", offset * 1000.),
                ROUTE,
            );
            let actual = (rt.pose().x_m - x).hypot(rt.pose().y_m - y);
            let missed = f.status == Status::Arrived && actual > 0.040;
            row(
                "Actual to goal",
                format!("{:.0} mm", actual * 1000.),
                if missed { DROP } else { Color32::WHITE },
            );
            if missed {
                row("Simulated result", "Outside 40 mm".into(), DROP);
            }
            if let Some(arc) = plan.selected() {
                row(
                    "Clear travel",
                    format!("{:.0} mm", arc.distance_m * 1000.),
                    STEER,
                );
                row(
                    "Predicted gap",
                    format!(
                        "{}{:.0} mm",
                        if arc.gap_m >= 0.1299 { "≥ " } else { "" },
                        arc.gap_m * 1000.
                    ),
                    STEER,
                );
            }
            if !plan.arcs.is_empty() {
                let limited = plan.arcs.iter().filter(|a| a.blocked).count();
                row(
                    "Shortened arcs",
                    format!("{limited} of {}", plan.arcs.len()),
                    DROP,
                );
            }
            row(
                "Depth memory",
                format!("{} points", f.remembered.len()),
                LOW,
            );
        });
    if f.first_unknown < f.route.len() && f.status.active() {
        ui.add_space(4.);
        ui.colored_label(UNKNOWN, "Dotted route still needs a scan.");
    }
}

pub fn paint(
    p: &Painter,
    f: &DriveFrame,
    map: bool,
    arcs: bool,
    project: impl Fn([f64; 2]) -> Option<Pos2>,
) {
    // Project each leg independently. Don't join distant points through a
    // wall or the camera's near plane when the middle is out of view.
    if f.status.active() {
        for (i, pair) in f.route.windows(2).enumerate() {
            if let (Some(a), Some(b)) = (project(pair[0]), project(pair[1])) {
                if i + 1 < f.first_unknown {
                    p.line_segment([a, b], Stroke::new(5.0_f32, INK));
                    p.line_segment([a, b], Stroke::new(2.8_f32, ROUTE));
                } else {
                    p.circle(b, 2.6, UNKNOWN, Stroke::new(1.0_f32, INK));
                }
            }
        }
    }
    for &hit in &f.remembered {
        if let Some(q) = project(hit) {
            p.circle(q, 3.3, INK, Stroke::new(1.5_f32, LOW));
        }
    }
    if f.status == Status::Driving {
        paths(p, f.origin, &f.steering, map, arcs, &project);
        if let Some(aim) = f.aim.filter(|a| *a != f.goal).and_then(&project) {
            p.circle(aim, 4., ROUTE, Stroke::new(1.8_f32, INK));
        }
    }
    if let Some(goal) = project(f.goal) {
        let color = status_color(f.status);
        p.circle_stroke(goal, 11., Stroke::new(4.8_f32, INK));
        p.circle_stroke(goal, 11., Stroke::new(2.5_f32, color));
        if f.status.active() || f.status == Status::Arrived {
            p.circle(goal, 4.5, color, Stroke::new(1.5_f32, INK));
        } else {
            for sign in [-1., 1.] {
                let d = vec2(4.5, 4.5 * sign);
                p.line_segment([goal - d, goal + d], Stroke::new(2.5_f32, color));
            }
        }
    }
}

// Replay the paths the planner actually checked. Anchor them at the sensor
// update even while the chassis moves between exposures.
pub fn paths(
    p: &Painter,
    origin: Pose,
    plan: &Plan,
    map: bool,
    alternatives: bool,
    project: impl Fn([f64; 2]) -> Option<Pos2>,
) {
    let screen = |xy| project(world_xy(origin, xy));
    let line = |arc: &mouse_sim::steering::Candidate| {
        let start: f64 = if map { 0. } else { 0.11 };
        if arc.distance_m <= start {
            return Vec::new();
        }
        (0..=28)
            .filter_map(|i| {
                let (xy, _) = arc.at(start + (arc.distance_m - start) * f64::from(i) / 28.);
                screen(xy)
            })
            .collect::<Vec<_>>()
    };
    for (i, arc) in plan.arcs.iter().enumerate() {
        if !alternatives || Some(i) == plan.chosen {
            continue;
        }
        let track = line(arc);
        let Some(&tip) = track.last() else {
            continue;
        };
        let color = if arc.blocked { DROP } else { BLUE };
        p.add(egui::Shape::line(
            track,
            Stroke::new(1.0_f32, color.gamma_multiply(0.45)),
        ));
        if arc.blocked {
            for sign in [-1., 1.] {
                let d = vec2(2.4, sign * 2.4);
                p.line_segment([tip - d, tip + d], Stroke::new(1.2_f32, color));
            }
        } else {
            p.circle_stroke(tip, 2., Stroke::new(1.0_f32, color));
        }
    }
    if let Some(arc) = plan.selected() {
        let track = line(arc);
        let Some(&tip) = track.last() else {
            return;
        };
        if map && alternatives {
            // Draw the full swept footprint, including tyre corners, at
            // successive poses. Emphasise the predicted terminal orientation.
            let n = (arc.distance_m / 0.08).ceil() as usize;
            for j in 1..=n {
                let (xy, yaw) = arc.at(arc.distance_m * j as f64 / n as f64);
                let relative = Pose {
                    x_m: xy[0],
                    y_m: xy[1],
                    heading_deg: yaw.to_degrees(),
                };
                let hull = chassis::footprint()
                    .iter()
                    .filter_map(|&pt| screen(world_xy(relative, pt)))
                    .collect();
                let alpha = if j == n { 0.95 } else { 0.38 };
                p.add(egui::Shape::convex_polygon(
                    hull,
                    STEER.gamma_multiply(0.06),
                    Stroke::new(1.1_f32, STEER.gamma_multiply(alpha)),
                ));
            }
        }
        p.add(egui::Shape::line(track.clone(), Stroke::new(6.0_f32, INK)));
        p.add(egui::Shape::line(track, Stroke::new(3.0_f32, STEER)));
        p.circle_filled(tip, 5., STEER);
        p.circle_filled(tip, 2., INK);
    }
}
