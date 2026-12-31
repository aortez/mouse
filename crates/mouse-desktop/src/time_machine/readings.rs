use super::*;
use egui::{Align2, FontId, Rect, Sense, Stroke, StrokeKind, Ui, pos2, vec2};
use mouse_sim::{
    comparison::bearing_deg, depth::Camera, occupancy::RayKind, tracking::GYRO_Z_LSB_PER_CW_DPS,
};

fn section(ui: &mut Ui, label: &str) {
    ui.add_space(7.);
    ui.separator();
    ui.add_space(4.);
    ui.label(mono(label, FLOOR).strong());
    ui.add_space(3.);
}

fn clearance(f: &Frame) -> String {
    f.clearance().map_or_else(
        || "—".to_owned(),
        |(mm, hit)| format!("{}{mm:.1} mm", if hit { "" } else { ">" }),
    )
}

pub(super) fn action(wheels: Wheels, stopped: bool) -> (&'static str, Color32) {
    let (v, w) = motion_of(wheels);
    if stopped && w.abs() > 1e-4 {
        ("Pivot only", LOW)
    } else if stopped {
        ("Stop", DROP)
    } else if v > 1e-4 {
        ("Forward", FLOOR)
    } else if v < -1e-4 {
        ("Reverse", FLOOR)
    } else if w.abs() > 1e-4 {
        ("Pivot", BLUE)
    } else {
        ("Idle", DIM)
    }
}

pub(super) fn show(
    ui: &mut Ui,
    frames: &VecDeque<Frame>,
    index: usize,
    ray: &mut Option<usize>,
    pair: Option<(&trials::Replay, usize)>,
) -> Option<usize> {
    let f = &frames[index];
    let mut seek = None;
    let top = ui.cursor().top();
    ui.label(mono("DRIVE DECISION   /   SIMULATION", FLOOR).strong());
    if let Some(m) = &f.mission {
        ui.horizontal_wrapped(|ui| crate::missions::summary(ui, m));
        let boundary = |&i: &usize| {
            let Some(after) = &frames[i].mission else {
                return false;
            };
            let before = i.checked_sub(1).and_then(|j| frames[j].mission.as_ref());
            after.target().is_some()
                && before.is_none_or(|b| b.home.is_none() || b.visits.len() != after.visits.len())
        };
        ui.horizontal(|ui| {
            for (label, target) in [
                ("Previous leg", (0..index).rev().find(boundary)),
                ("Next leg", (index + 1..frames.len()).find(boundary)),
            ] {
                if ui
                    .add_enabled(target.is_some(), egui::Button::new(label))
                    .clicked()
                {
                    seek = target;
                }
            }
        });
        crate::missions::inspector(ui, m, f.pose);
    }
    if let Some(drive) = &f.destination {
        ui.horizontal_wrapped(|ui| {
            crate::drive::summary(ui, drive);
        });
        ui.label(mono(
            format!("{} depth points in memory", drive.remembered.len()),
            LOW,
        ));
    }
    if f.navigating()
        && let Some(r) = f.localization
    {
        super::pose::report(ui, r, f.pose);
        super::pose::correction(ui, r);
        let is_fix = |&i: &usize| {
            let before = frames[i - 1].localization;
            let after = frames[i].localization;
            before
                .zip(after)
                .is_some_and(|(a, b)| b.corrections > a.corrections)
        };
        ui.horizontal(|ui| {
            for (label, target) in [
                ("Previous fix", (1..index).rev().find(is_fix)),
                ("Next fix", (index + 1..frames.len()).find(is_fix)),
            ] {
                if ui
                    .add_enabled(target.is_some(), egui::Button::new(label))
                    .clicked()
                {
                    seek = target;
                }
            }
        });
    }
    ui.add_space(4.);
    if let Some(d) = &f.decision {
        let (v, w) = motion_of(d.request);
        ui.label(mono(format!("Request   {v:+.2} m/s    {w:+.2} rad/s"), DIM))
            .on_hover_text(format!(
                "Requested wheels   L {:+.3}   R {:+.3} m/s",
                d.request.0, d.request.1
            ));
    } else {
        ui.horizontal(|ui| {
            ui.label(mono("Between ticks", DIM));
            if let Some(prev) = (0..index).rev().find(|&i| frames[i].decision.is_some())
                && ui
                    .small_button(format!("Last decision · {}", seconds(frames[prev].ms)))
                    .clicked()
            {
                seek = Some(prev);
            }
        });
    }
    ui.add_space(3.);
    egui::Grid::new("decision_grid").num_columns(3).spacing([14.,5.]).show(ui, |ui| {
        ui.label(mono("Policy",DIM));
        ui.label(mono("Output",DIM));
        ui.label(mono("First stop · gap",DIM));
        ui.end_row();
        let rows = if let Some((pair,_)) = pair {
            pair.histories.iter().zip(["A · LiDAR", "B · Depth", "C · Steer"])
                .map(|(h,name)| (&h.frames,false,name)).collect::<Vec<_>>()
        } else if f.navigating() {
            vec![(frames,false,"C · Steer")]
        } else {
            vec![(frames,false,"Controller"),(frames,true,"Shadow")]
        };
        for (frames,shadow,name) in rows {
            ui.strong(name);
            if let Some(d) = &frames[index].decision {
                let out = if shadow {d.shadow()} else {d.output};
                let (label,color) = action(out,d.halted() || shadow && d.block.is_some());
                ui.label(RichText::new(label).strong().color(color))
                    .on_hover_text(format!("Wheel command   L {:+.3}   R {:+.3} m/s",out.0,out.1));
            } else { ui.label("—"); }
            if let Some(i) = first_stop(frames,shadow) {
                let stop = &frames[i];
                if ui.button(mono(format!("{} · {}",seconds(stop.ms),clearance(stop)),if shadow {LOW} else {BLUE}))
                    .on_hover_text("Jump to the first veto in this window. The gap measures travel along the evaluated arc. Pivots have no linear gap.")
                    .clicked() {seek = Some(i);}
            } else {ui.label(mono("No veto",DIM));}
            ui.end_row();
        }
    });
    ui.add_space(4.);
    if let Some(d) = &f.decision {
        if let Some((_, plan)) = &f.steering {
            let (v, w) = motion_of(plan.wheels);
            ui.colored_label(if d.halted() { LOW } else { STEER }, plan.action.label());
            if !plan.arcs.is_empty() {
                let cut = plan.arcs.iter().filter(|a| a.blocked).count();
                ui.label(mono(format!("{:+.2} m/s   {:+.2} rad/s   ·   {cut}/{} cut short",v,w,plan.arcs.len()),DIM))
                    .on_hover_text("Each arc starts at a different turn rate, then continues straight. Red tips mark paths shortened by the clearance check.");
                if let Some(a) = plan.selected() {
                    ui.label(mono(format!("Plan {:.0} mm  ·  gap {}{:.0} mm  ·  need 25",a.distance_m*1000.,if a.gap_m >= 0.1299 {"≥"} else {""}, a.gap_m*1000.),STEER))
                        .on_hover_text("Clear travel and minimum predicted clearance of the D03 outline on the selected path. Gap scoring saturates at 130 mm.");
                }
                ui.label(mono(
                    format!("LiDAR + {} retained depth hits", plan.depth_points.len()),
                    DIM,
                ));
            }
        } else if let Some(b) = d.block {
            let hazard = if b.kind == HazardKind::Drop {
                "drop"
            } else {
                "low object"
            };
            let side = if motion_of(d.path()).0 < 0. {
                "Rear"
            } else {
                "Front"
            };
            ui.colored_label(
                LOW,
                format!("{side} {hazard} · ToF R{} C{}", b.row + 1, b.col + 1),
            );
            ui.label(mono(format!("Swept margin {:+.0} mm  <  {:.0} mm",b.margin_m*1000., STOP_MARGIN_M*1000.),DIM))
                .on_hover_text("Minimum predicted clearance of the Reflex body box to a confirmed depth point. Negative means overlap along the projected path.");
        } else if d.floor_confirmed {
            ui.colored_label(FLOOR,"Floor confirmed through pitch change")
                .on_hover_text("The apparent hazard lies on a level patch in two or more depth frames, including the newest. Each uses its own IMU sample.");
            ui.label(mono("Front ToF  ·  matched IMU samples", DIM));
        } else if let Some(gap) = d.passage {
            let (title, ink) = if gap.fits() {
                ("D03 fits between LiDAR returns", FLOOR)
            } else {
                ("Side clearance below buffer", LOW)
            };
            ui.colored_label(ink,title)
                .on_hover_text("Minimum raw LiDAR clearance on each side of the CAD outline along the straight path. The side buffer also applies to low depth points.");
            ui.label(mono(
                format!(
                    "L {:.1}  ·  R {:.1} mm  ·  need {:.0} mm",
                    gap.left_m * 1000.,
                    gap.right_m * 1000.,
                    mouse_sim::reflex::Passage::SIDE_PAD_M * 1000.
                ),
                DIM,
            ));
        } else if let Some(stop) = d.reflex.filter(|_| d.halted()) {
            let evidence = crate::inspection::Explanation::simulated(stop, 0.);
            ui.colored_label(DROP, evidence.title);
            ui.label(mono(evidence.detail, DIM));
        } else if let Some(limit) = d.limit {
            ui.colored_label(
                LOW,
                format!("LiDAR soft wall · {:.0}% speed", 100. * limit.scale),
            );
        } else if motion_of(d.output).0.abs() > 1e-4 {
            let sensor = f.sensor(motion_of(d.output).0 < 0.);
            ui.label(if matches!(pair, Some((_, 0))) {
                "LiDAR Reflex allowed translation"
            } else if sensor.is_some_and(|h| h.available) {
                "No extra depth veto on this arc"
            } else {
                "Depth unavailable · Controller only"
            });
        } else {
            ui.label("No translation requested");
        }
        if let Some(nav) = pair.and_then(|(p, i)| p.result.scores[i].navigation) {
            if ui.button(mono(format!("Closest CAD gap  {:.1} mm  ·  {}",nav.min_gap_mm, seconds(nav.closest_ms)),BLUE))
                .on_hover_text("Jump to the smallest measured gap over the whole run. Only scoring sees the simulated walls and pose.")
                .clicked() {
                seek = Some(frames.partition_point(|f|f.ms<nav.closest_ms));
            }
        } else if motion_of(d.request).0.abs() > 1e-4 {
            ui.label(mono(format!("CAD travel to contact   {}",clearance(f)),BLUE))
                .on_hover_text("Independent ground truth along the evaluated path. Limited to 500 mm or a half turn. The controllers cannot see it.");
        }
    }
    // Keep both sensor grids still while the decision changes during playback.
    let remaining = top + 162. - ui.cursor().top();
    if remaining > 0. {
        ui.add_space(remaining);
    }
    ui.label(
        RichText::new(if pair.is_some() {
            "Each row shows its own simulated motor command."
        } else if f.navigating() {
            "Mouse C checks depth along the steering arc."
        } else {
            "Shadow uses the same path and never drives."
        })
        .size(11.5)
        .color(DIM),
    );

    section(ui, "TIME OF FLIGHT   /   RAW MM");
    if let Some(depth) = &f.depth {
        let age = f.ms.saturating_sub(depth.raw.ms);
        ui.label(mono(
            format!("Captured {}   ·   {age} ms old", seconds(depth.raw.ms)),
            if age > LIVE_MAX_AGE_MS { DROP } else { DIM },
        ));
        let width = ((ui.available_width() - 10.) * 0.5).min(188.);
        ui.horizontal_top(|ui| {
            for (rear, title, cam) in [
                (false, "Front", Some(depth.raw.front)),
                (true, "Rear", depth.raw.rear),
            ] {
                ui.vertical(|ui| {
                    ui.set_width(width);
                    ui.strong(title);
                    if let Some(cam) = cam {
                        camera(ui, f, cam, rear, width);
                    } else {
                        ui.label("Not fitted");
                    }
                });
            }
        });
    } else {
        ui.label("No depth capture");
    }

    section(ui, "LIDAR   /   LD19");
    lidar(ui, f, ray);
    section(ui, "IMU  +  WHEELS");
    if let Some(depth) = &f.depth {
        let raw = &depth.raw;
        let a = raw.attitude;
        let [x, y, z] = a.up_body;
        ui.label(mono(
            format!("Pitch {:+.2}°    Roll {:+.2}°", a.pitch_deg, a.roll_deg),
            Color32::WHITE,
        ));
        ui.label(mono(
            format!(
                "Yaw {:+.2}°/s    Gyro Z {:+} counts",
                raw.yaw_dps,
                (raw.yaw_dps * GYRO_Z_LSB_PER_CW_DPS).round() as i64
            ),
            DIM,
        ));
        ui.label(mono(format!("Up  {x:+.3}  {y:+.3}  {z:+.3} g"), DIM))
            .on_hover_text("Right, forward, up · 1000 simulated counts per g");
        ui.label(mono(
            format!(
                "L {:+.3}   R {:+.3} m/s  ·  {}",
                raw.wheel_mps.0,
                raw.wheel_mps.1,
                seconds(raw.ms)
            ),
            DIM,
        ));
    } else {
        ui.label("No telemetry");
    }
    seek
}

fn camera(ui: &mut Ui, f: &Frame, cam: Camera, rear: bool, width: f32) {
    let sensor = f.sensor(rear).filter(|h| h.available);
    let blocker = f
        .decision
        .as_ref()
        .filter(|d| (motion_of(d.path()).0 < 0.) == rear)
        .and_then(|d| d.block);
    let side = width / 8.;
    let (rect, response) = ui.allocate_exact_size(vec2(width, width), Sense::hover());
    let p = ui.painter();
    for (row, values) in cam.raw_mm.iter().enumerate() {
        for (col, &mm) in values.iter().enumerate() {
            let cell = Rect::from_min_size(
                rect.min + vec2(col as f32, row as f32) * side,
                vec2(side - 1., side - 1.),
            );
            let hazard = sensor.and_then(|h| {
                h.low_points
                    .iter()
                    .chain(&h.drop_points)
                    .find(|pt| pt.row == row && pt.col == col)
            });
            let color = match hazard.map(|h| h.kind) {
                Some(HazardKind::Low) => LOW,
                Some(HazardKind::Drop) => DROP,
                _ => BLUE,
            };
            let strength = if hazard.is_some() {
                0.56
            } else {
                0.17 + 0.23 * (1. - f32::from(mm) / 1200.).max(0.)
            };
            let valid = cam.mount.point(col, row, mm).is_some();
            p.rect_filled(
                cell,
                2.,
                if valid {
                    color.gamma_multiply(strength)
                } else {
                    INK
                },
            );
            let text = if mm == 0 {
                "–".to_owned()
            } else {
                mm.to_string()
            };
            let size = if text.len() > 3 {
                side * 0.36
            } else {
                side * 0.43
            };
            p.text(
                cell.center(),
                Align2::CENTER_CENTER,
                text,
                FontId::monospace(size.min(10.)),
                Color32::WHITE,
            );
            let hovered = response.hover_pos().is_some_and(|pos| cell.contains(pos));
            if hovered || blocker.is_some_and(|b| b.row == row && b.col == col) {
                p.rect_stroke(
                    cell,
                    2.,
                    Stroke::new(1.5_f32, Color32::WHITE),
                    StrokeKind::Inside,
                );
            }
            if hovered {
                let mut tip = format!("R{} C{}  ·  {mm} mm axial", row + 1, col + 1);
                if !valid {
                    tip.push_str("  ·  No valid return");
                }
                if let Some(h) = hazard {
                    let [x, y] = h.body_xy_m;
                    tip += &format!(
                        "\nConfirmed {:?}   R {:+.0}   F {:+.0}   Z {:+.0} mm",
                        h.kind,
                        x * 1000.,
                        y * 1000.,
                        h.z_mm
                    );
                }
                response.clone().on_hover_text(tip);
            }
        }
    }
    if let Some(h) = sensor {
        if let Some(range) = h.nearest_low_m {
            ui.label(mono(format!("Low  {:.0} mm", range * 1000.), LOW));
        }
        if let Some(range) = h.nearest_drop_m {
            ui.label(mono(format!("Brink  {:.0} mm", range * 1000.), DROP));
        }
        if h.nearest_low_m.is_none() && h.nearest_drop_m.is_none() {
            ui.label(mono(format!("{} floor cells", h.floor_points), DIM));
        }
    } else {
        ui.label(mono("No fresh burst", DIM));
    }
}

fn lidar(ui: &mut Ui, f: &Frame, ray: &mut Option<usize>) {
    let samples = &f.sweep.samples;
    if samples.is_empty() {
        ui.label("No delivered scan");
        return;
    }
    let age = (f.scan_age_s * 1000.).round() as u64;
    ui.label(mono(
        format!(
            "{} rays   ·   {age} ms old   ·   sweep {}",
            samples.len(),
            f.sweep.epoch
        ),
        if f.scan_age_s > mouse_sim::reflex::MAX_SCAN_AGE_S {
            DROP
        } else {
            DIM
        },
    ));
    let (rect, response) =
        ui.allocate_exact_size(vec2(ui.available_width(), 74.), Sense::click_and_drag());
    let p = ui.painter().clone();
    p.rect_filled(rect, 4., INK);
    let x = |bearing: f64| rect.left() + rect.width() * ((bearing + 180.) / 360.) as f32;
    for angle in [-180., -90., 0., 90., 180.] {
        p.vline(
            x(angle),
            rect.y_range(),
            Stroke::new(1.0_f32, Color32::from_rgb(53, 70, 87)),
        );
    }
    let target = response.hover_pos().map_or(0., |pos| {
        f64::from((pos.x - rect.left()) / rect.width()) * 360. - 180.
    });
    let mut closest = (f64::INFINITY, 0);
    let max_mm = samples.iter().map(|s| s.range_mm).max().unwrap_or(1).max(1);
    for (i, &s) in samples.iter().enumerate() {
        let angle = bearing_deg(s.angle_deg, f.estimated.forward_deg);
        let delta = (angle - target).abs();
        if delta < closest.0 {
            closest = (delta, i);
        }
        let (height, color) = match f.estimated.classify(s) {
            RayKind::Hit { .. } => (
                (rect.height() - 6.) * f32::from(s.range_mm) / f32::from(max_mm),
                BLUE,
            ),
            RayKind::Masked => (5., LOW),
            RayKind::Missing => (5., DROP),
        };
        p.line_segment(
            [
                pos2(x(angle), rect.bottom()),
                pos2(x(angle), rect.bottom() - height),
            ],
            Stroke::new(1.0_f32, color),
        );
    }
    if response.clicked() || response.dragged() {
        *ray = Some(closest.1);
    }
    let mut chosen = ray.unwrap_or(closest.1).min(samples.len() - 1);
    if !response.hovered() {
        ui.horizontal(|ui| {
            let label = ui.label(mono("Ray", DIM));
            let mut number = chosen + 1;
            if ui
                .add(
                    egui::DragValue::new(&mut number)
                        .range(1..=samples.len())
                        .update_while_editing(false),
                )
                .labelled_by(label.id)
                .changed()
            {
                chosen = number - 1;
                *ray = Some(chosen);
            }
            if ui.small_button("◀").on_hover_text("Previous ray").clicked() {
                chosen = chosen.saturating_sub(1);
                *ray = Some(chosen);
            }
            if ui.small_button("▶").on_hover_text("Next ray").clicked() {
                chosen = (chosen + 1).min(samples.len() - 1);
                *ray = Some(chosen);
            }
            ui.label(mono(format!("Raw {:.2}°", samples[chosen].angle_deg), DIM));
        });
    } else {
        chosen = closest.1;
        ui.label(mono(
            format!(
                "Ray {}   ·   Raw {:.2}°   ·   Click to pin",
                chosen + 1,
                samples[chosen].angle_deg
            ),
            DIM,
        ));
    }
    let selected = samples[chosen];
    let angle = bearing_deg(selected.angle_deg, f.estimated.forward_deg);
    p.vline(
        x(angle),
        rect.y_range(),
        Stroke::new(1.5_f32, Color32::WHITE),
    );
    let label = match f.estimated.classify(selected) {
        RayKind::Hit { .. } => "hit",
        RayKind::Masked => "masked",
        RayKind::Missing => "missing",
    };
    ui.label(mono(
        format!(
            "{angle:+.1}°  ·  {} mm  ·  {} conf  ·  {label}",
            selected.range_mm, selected.confidence
        ),
        Color32::WHITE,
    ));
    response.on_hover_text(format!("Ray {}  ·  raw {:.2}°  ·  bearing {angle:+.2}°\nLeft to right  −180° to +180°  ·  peak {max_mm} mm",closest.1+1,selected.angle_deg));
}
