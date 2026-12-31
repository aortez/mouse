//! Reuse the simulator's physical camera and CAD renderer with recorded inputs.
use super::*;
use crate::{
    depth_view,
    fpv::{self, FpvOverlayState, SensorCameraView},
    inspection::{Explanation, Inspection, Layers, Optics, Orbit},
};
use egui::{Align2, FontId, Painter, Rect, Sense, Stroke, StrokeKind, Ui, pos2, vec2};
use mouse_sim::{chassis, depth::world_xy, occupancy::RayKind};

pub(super) struct Scene {
    orbit: Orbit,
    map: bool,
    inset: bool,
    truth: bool,
    belief: bool,
    layers: Layers,
}

impl Default for Scene {
    fn default() -> Self {
        Self {
            orbit: Orbit::lane(),
            map: false,
            inset: true,
            truth: true,
            belief: true,
            layers: Layers {
                depth: true,
                lidar: true,
                ..Default::default()
            },
        }
    }
}

impl Scene {
    pub(super) fn show(&mut self, ui: &mut Ui, f: &Frame) {
        ui.horizontal_wrapped(|ui| {
            ui.selectable_value(&mut self.map, false, "Orbit");
            ui.selectable_value(&mut self.map, true, "Map");
            ui.separator();
            if self.map {
                ui.checkbox(&mut self.truth, "Truth");
                ui.checkbox(&mut self.belief, "Belief");
            } else {
                ui.checkbox(&mut self.inset, "Map inset");
                ui.checkbox(&mut self.layers.clearance, "Path");
            }
            ui.checkbox(&mut self.layers.lidar, "LiDAR");
            ui.checkbox(&mut self.layers.depth, "Depth");
            if !self.map && ui.button("Reset view").clicked() {
                self.orbit = Orbit::lane();
            }
        });
        ui.add_space(5.);
        let rect = ui.available_rect_before_wrap();
        if rect.width() < 80. || rect.height() < 110. {
            return;
        }
        let response = ui.allocate_rect(rect, Sense::click_and_drag());
        let p = ui.painter_at(rect);
        if self.map {
            self.paint_map(&p, rect, f, false);
            return;
        }
        if response.hovered() {
            self.orbit
                .adjust(0., 0., ui.input(|i| i.smooth_scroll_delta.y));
        }
        if response.double_clicked() {
            self.orbit = Orbit::lane();
        } else if response.dragged() {
            let d = response.drag_delta();
            self.orbit.adjust(d.x * 0.25, -d.y * 0.18, 0.);
        }
        let overlay = self.overlay(f);
        let samples = if self.layers.lidar {
            f.sweep.samples.as_slice()
        } else {
            &[]
        };
        fpv::render_sim_scene(&p, rect, &f.room, &f.estimated, samples, &[], &overlay);
        let label = format!(
            "{}   /   {}   /   {}",
            f.room.layout.label(),
            if f.physical == SensorRig::Centered.lidar() {
                "D03"
            } else {
                "Original"
            },
            seconds(f.ms)
        );
        p.text(
            rect.min + vec2(12., 12.),
            Align2::LEFT_TOP,
            label,
            FontId::monospace(12.),
            FLOOR,
        );
        let size = (rect.width() * 0.31).min(rect.height() * 0.46).min(296.);
        if self.inset && size >= 172. {
            let inset = Rect::from_min_size(
                rect.left_bottom() + vec2(10., -size - 10.),
                vec2(size, size),
            );
            self.paint_map(&p.with_clip_rect(inset), inset, f, true);
        }
        if rect.width() > 400. {
            p.text(
                rect.right_bottom() - vec2(12., 10.),
                Align2::RIGHT_BOTTOM,
                "Drag to orbit   ·   Scroll to zoom",
                FontId::monospace(11.),
                DIM,
            );
        }
    }

    pub(super) fn overlay(&self, f: &Frame) -> FpvOverlayState {
        let mut optics = if f.physical == SensorRig::Centered.lidar() {
            Optics::d03()
        } else {
            Optics::for_rig(SensorRig::Original)
        };
        optics.laser = f.physical.clone();
        let output = f
            .decision
            .as_ref()
            .map_or((0., 0.), |d| motion_of(d.output));
        let path = f
            .decision
            .as_ref()
            .map_or((0., 0.), |d| motion_of(d.path()));
        let explanation = f.decision.as_ref().and_then(|d| {
            if let Some(stop) = d.reflex.filter(|_| d.halted()) {
                return Some(Explanation::simulated(stop, optics.height_m));
            }
            if d.halted()
                && let Some((scanner, bin, age)) = d.limit?.evidence
            {
                return Some(Explanation::laser(
                    "LiDAR soft wall",
                    scanner,
                    Some(bin),
                    age,
                    optics.height_m,
                    true,
                ));
            }
            let block = d.block?;
            let rear = output.0 < 0.;
            let sensor = f.sensor(rear)?;
            let point = sensor
                .low_points
                .iter()
                .chain(&sensor.drop_points)
                .find(|p| p.row == block.row && p.col == block.col && p.kind == block.kind)?;
            let capture = &f.depth.as_ref()?.raw;
            let [x, y] = world_xy(capture.pose, point.body_xy_m.map(f64::from));
            let z = (capture.attitude.pivot_mm + point.z_mm.max(0.)) * 0.001;
            Some(Explanation {
                title: format!(
                    "SHADOW STOP · {} {}",
                    if rear { "rear" } else { "front" },
                    if block.kind == HazardKind::Drop {
                        "drop"
                    } else {
                        "low object"
                    }
                ),
                detail: format!(
                    "ToF R{} C{}  ·  {:.0} mm from centre",
                    block.row + 1,
                    block.col + 1,
                    point.body_xy_m[0].hypot(point.body_xy_m[1]) * 1000.
                ),
                point: Some([x, y, z]),
                veto: true,
            })
        });
        let support = |pose| f.room.lane.map(|_| f.room.supports(pose));
        FpvOverlayState {
            pose: f.pose,
            v_mps: output.0,
            omega_rps: output.1,
            camera_geom: optics.camera,
            camera_view: SensorCameraView::Orbit,
            gimbal_pan_deg: self.orbit.azimuth_deg,
            gimbal_tilt_deg: -self.orbit.elevation_deg,
            inspection: Inspection {
                layers: self.layers,
                optics: Some(optics),
                orbit: self.orbit,
                motion: path,
                scan_pose: Some(f.sweep.pose),
                scan_support: support(f.sweep.pose),
                support: support(f.pose),
                scan_age_s: if f.decision.as_ref().is_some_and(|d| d.block.is_some()) {
                    f.depth.as_ref().map_or(f.scan_age_s, |d| {
                        f.ms.saturating_sub(d.raw.ms) as f64 * 0.001
                    })
                } else {
                    f.scan_age_s
                },
                depth: f.observation().filter(|_| self.layers.depth).cloned(),
                explanation,
            },
            forward_clearance_m: None,
            reflex_scale: f.decision.and_then(|d| d.limit).map_or(1., |m| m.scale),
            reflex_veto: f.decision.as_ref().is_some_and(Decision::halted),
            reflex_blocker_label: None,
            gear_label: "",
            clutch_label: "",
            mode_badge: String::new(),
            fps: None,
            drive_lockout: None,
        }
    }

    fn paint_map(&self, p: &Painter, rect: Rect, f: &Frame, inset: bool) {
        p.rect_filled(rect, 6., INK);
        let sweep = &f.sweep;
        let area = rect.shrink2(vec2(8., 29.));
        let size = area.width().min(area.height());
        let scale = if inset { size / 1.5 } else { size / 1.85 };
        let project = |x: f64, y: f64| {
            area.center() + vec2((x - f.pose.x_m) as f32, (f.pose.y_m - y) as f32) * scale
        };
        let painter = p.with_clip_rect(area);
        let truth = inset || self.truth;
        let belief = inset || self.belief;
        let drops: Vec<_> = f
            .room
            .fixtures()
            .filter(|s| s.kind == Fixture::StepDown)
            .collect();
        if belief {
            let side = sweep.cell as f32 * scale;
            for (i, &state) in sweep.cells.iter().enumerate() {
                if state == CellState::Unknown {
                    continue;
                }
                let [x, y] = sweep.center(i);
                let center = project(x, y);
                if !area.expand(side).contains(center) {
                    continue;
                }
                let conflict =
                    truth && state == CellState::Free && drops.iter().any(|s| sweep.inside(i, s));
                let color = if conflict {
                    Color32::from_rgb(102, 44, 66)
                } else if state == CellState::Free {
                    Color32::from_rgb(25, 59, 72)
                } else {
                    BLUE
                };
                let cell = Rect::from_center_size(center, vec2(side, side));
                painter.rect_filled(cell.shrink(0.35), 0., color);
                if conflict {
                    painter.line_segment(
                        [cell.left_bottom(), cell.right_top()],
                        Stroke::new(0.7_f32, DROP),
                    );
                }
            }
        }
        if truth {
            for [x, y, u, v] in f.room.segments() {
                painter.line_segment(
                    [project(x.into(), y.into()), project(u.into(), v.into())],
                    Stroke::new(2.0_f32, Color32::WHITE),
                );
            }
            depth_view::map_fixtures(&painter, &f.room, &project);
        }
        if self.layers.lidar {
            let scanner = f.estimated.scanner_pose(sweep.pose);
            for &sample in &sweep.samples {
                if let RayKind::Hit {
                    bearing_deg,
                    range_m,
                } = f.estimated.classify(sample)
                {
                    let (s, c) = (scanner.heading_deg + bearing_deg).to_radians().sin_cos();
                    painter.circle_filled(
                        project(scanner.x_m + range_m * s, scanner.y_m + range_m * c),
                        1.2,
                        FLOOR,
                    );
                }
            }
        }
        if self.layers.depth
            && let Some(obs) = f.observation()
        {
            depth_view::map_points(&painter, obs, &project);
        }
        let body = |pt| {
            let [x, y] = world_xy(f.pose, pt);
            project(x, y)
        };
        painter.add(egui::Shape::convex_polygon(
            chassis::footprint().iter().copied().map(body).collect(),
            INK,
            Stroke::new(1.3_f32, Color32::WHITE),
        ));
        painter.arrow(
            area.center(),
            body([0., 0.09]) - area.center(),
            Stroke::new(2.0_f32, FLOOR),
        );
        p.rect_stroke(
            rect,
            6.,
            Stroke::new(1.0_f32, Color32::from_rgb(52, 81, 96)),
            StrokeKind::Inside,
        );
        p.text(
            rect.left_top() + vec2(9., 7.),
            Align2::LEFT_TOP,
            match (truth, belief) {
                (true, true) => "TRUTH + LIDAR BELIEF",
                (true, _) => "GROUND TRUTH",
                (_, true) => "LIDAR BELIEF",
                _ => "SENSORS",
            },
            FontId::monospace(11.),
            Color32::WHITE,
        );
        let (caption, color) = if truth && belief && !drops.is_empty() {
            (
                format!("{} free cells over drop", sweep.free_over_drops(&f.room)),
                DROP,
            )
        } else {
            (format!("{:.0} mm grid · north up", sweep.cell * 1000.), DIM)
        };
        p.text(
            pos2(rect.left() + 9., rect.bottom() - 8.),
            Align2::LEFT_BOTTOM,
            caption,
            FontId::monospace(11.),
            color,
        );
    }
}
