//! Ego-centric polar brain radar widget and frontier candidate viewpoint overlays.

use eframe::egui::{
    self, Align2, Color32, CornerRadius, FontId, Margin, Painter, Pos2, Rect, RichText, Sense,
    Stroke, StrokeKind, Ui, vec2,
};
use mouse_sim::{
    frontier::{CandidateView, ExplorePolicy},
    occupancy::OccupancyGrid,
    polar::{POLAR_MAX_RANGE_M, POLAR_SECTORS, PolarObservation},
};

pub struct CandidatePanelOutput {
    pub policy_changed: Option<ExplorePolicy>,
    pub select_idx: Option<usize>,
    pub dispatch_idx: Option<usize>,
}

/// Render the 36-sector ego-centric polar observation ring (`[proximity, masked, missing]`
/// plus seam-free `(goal_sin, goal_cos)` target direction).
pub fn render_polar_ring(ui: &mut Ui, obs: &PolarObservation) {
    ui.horizontal(|ui| {
        let side = 108.0_f32;
        let (rect, _) = ui.allocate_exact_size(vec2(side, side), Sense::hover());
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, CornerRadius::same(7), Color32::from_rgb(10, 17, 24));
        painter.rect_stroke(
            rect,
            CornerRadius::same(7),
            Stroke::new(1.0_f32, Color32::from_rgb(36, 52, 66)),
            StrokeKind::Inside,
        );

        let center = rect.center();
        let max_r = side * 0.43;
        for frac in [0.5_f32, 1.0_f32] {
            painter.circle_stroke(
                center,
                max_r * frac,
                Stroke::new(0.8_f32, Color32::from_rgba_unmultiplied(162, 182, 199, 28)),
            );
        }

        let half_w = (180.0 / POLAR_SECTORS as f32) * 0.86;
        for bin in &obs.bins {
            let a0 = (bin.bearing_deg - half_w).to_radians();
            let a1 = (bin.bearing_deg + half_w).to_radians();
            let dir0 = vec2(a0.sin(), -a0.cos());
            let dir1 = vec2(a1.sin(), -a1.cos());

            if bin.masked {
                painter.add(egui::Shape::convex_polygon(
                    vec![center, center + dir0 * max_r, center + dir1 * max_r],
                    Color32::from_rgba_unmultiplied(236, 151, 214, 38),
                    Stroke::NONE,
                ));
                continue;
            }
            if let Some(range_m) = bin.range_m {
                let norm = (range_m / POLAR_MAX_RANGE_M).clamp(0.08, 1.0);
                let r = max_r * norm;
                let fill = Color32::from_rgba_unmultiplied(
                    105,
                    227,
                    206,
                    (40.0 + 130.0 * bin.proximity).round() as u8,
                );
                painter.add(egui::Shape::convex_polygon(
                    vec![center, center + dir0 * r, center + dir1 * r],
                    fill,
                    Stroke::NONE,
                ));
                let mid = bin.bearing_deg.to_radians();
                let tip = center + vec2(mid.sin(), -mid.cos()) * r;
                painter.circle_filled(tip, 1.5, Color32::from_rgb(105, 227, 206));
            }
        }

        // Body-relative goal direction arrow `(goal_sin, goal_cos)`.
        if obs.goal_dist_m > 0.02 {
            let dir = vec2(obs.goal_sin, -obs.goal_cos);
            let tip = center + dir * (max_r * 0.88);
            painter.line_segment(
                [center, tip],
                Stroke::new(2.0_f32, Color32::from_rgb(255, 187, 105)),
            );
            painter.circle_filled(tip, 2.8, Color32::from_rgb(255, 187, 105));
        }

        // Rover center + forward tick (0° up).
        painter.line_segment(
            [center, center + vec2(0.0, -10.0)],
            Stroke::new(1.5_f32, Color32::from_rgb(237, 245, 252)),
        );
        painter.circle_filled(center, 2.6, Color32::from_rgb(236, 151, 214));

        ui.vertical(|ui| {
            ui.label(
                RichText::new("36 × 10° body sectors")
                    .size(12.0)
                    .color(Color32::from_rgb(220, 233, 245)),
            );
            let front = obs.bins[0]
                .range_m
                .map_or_else(|| "clear / >2.5m".to_owned(), |r| format!("{r:.2} m"));
            let masked_n = obs.bins.iter().filter(|b| b.masked).count();
            ui.label(
                RichText::new(format!("Ahead (0°): {front}"))
                    .font(FontId::monospace(11.0))
                    .color(Color32::from_rgb(105, 227, 206)),
            );
            ui.label(
                RichText::new(format!("Masked bins: {masked_n}/{POLAR_SECTORS}"))
                    .font(FontId::monospace(11.0))
                    .color(Color32::from_rgb(236, 151, 214)),
            );
            if obs.goal_dist_m > 0.02 {
                ui.label(
                    RichText::new(format!(
                        "Goal sin {:+.2} cos {:+.2}\nDist {:.2} m",
                        obs.goal_sin, obs.goal_cos, obs.goal_dist_m
                    ))
                    .font(FontId::monospace(11.0))
                    .color(Color32::from_rgb(255, 187, 105)),
                );
            } else {
                ui.label(
                    RichText::new("111-float NN input\n[prox, mask, miss]×36 + goal")
                        .size(11.0)
                        .color(Color32::from_rgb(142, 162, 180)),
                );
            }
        });
    });
}

/// Render the policy selector and clickable `A / B / C` candidate viewpoint cards.
pub fn render_candidates_panel(
    ui: &mut Ui,
    candidates: &[CandidateView],
    policy: ExplorePolicy,
    selected_idx: usize,
    is_playground: bool,
) -> CandidatePanelOutput {
    let mut out = CandidatePanelOutput {
        policy_changed: None,
        select_idx: None,
        dispatch_idx: None,
    };

    ui.horizontal(|ui| {
        ui.label(
            RichText::new("Rank by:")
                .size(12.0)
                .color(Color32::from_rgb(162, 182, 199)),
        );
        if ui
            .selectable_label(policy == ExplorePolicy::Geometry, "Geometry")
            .clicked()
            && policy != ExplorePolicy::Geometry
        {
            out.policy_changed = Some(ExplorePolicy::Geometry);
        }
        if ui
            .selectable_label(policy == ExplorePolicy::Nearest, "Nearest")
            .clicked()
            && policy != ExplorePolicy::Nearest
        {
            out.policy_changed = Some(ExplorePolicy::Nearest);
        }
    });

    if candidates.is_empty() {
        ui.label(
            RichText::new("No reachable frontiers remaining.")
                .size(12.0)
                .color(Color32::from_rgb(142, 162, 180)),
        );
        return out;
    }

    ui.add_space(4.0);
    for (idx, cand) in candidates.iter().enumerate() {
        let selected = idx == selected_idx;
        let bg = if selected {
            Color32::from_rgb(24, 46, 62)
        } else {
            Color32::from_rgb(16, 28, 39)
        };
        let border = if selected {
            Color32::from_rgb(255, 187, 105)
        } else {
            Color32::from_rgb(38, 55, 70)
        };
        egui::Frame::NONE
            .fill(bg)
            .stroke(Stroke::new(1.0_f32, border))
            .corner_radius(CornerRadius::same(6))
            .inner_margin(Margin::symmetric(8, 5))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    let badge_txt = format!("[{}] {}", cand.id, cand.kind);
                    if ui
                        .selectable_label(
                            selected,
                            RichText::new(badge_txt)
                                .font(FontId::monospace(11.5))
                                .strong()
                                .color(if idx == 0 {
                                    Color32::from_rgb(255, 198, 112)
                                } else {
                                    Color32::from_rgb(220, 233, 245)
                                }),
                        )
                        .clicked()
                    {
                        out.select_idx = Some(idx);
                    }
                    ui.label(
                        RichText::new(format!(
                            "+{:.2} m² · {:.2}m / {:.0}°",
                            cand.predicted_unknown_m2, cand.travel_m, cand.turn_deg
                        ))
                        .font(FontId::monospace(11.0))
                        .color(Color32::from_rgb(162, 182, 199)),
                    );
                    if is_playground
                        && ui
                            .small_button(format!("Go {}", cand.id))
                            .on_hover_text("Drive autonomously along safe path to this viewpoint")
                            .clicked()
                    {
                        out.select_idx = Some(idx);
                        out.dispatch_idx = Some(idx);
                    }
                });
            });
        ui.add_space(3.0);
    }
    out
}

/// Overlay predicted unknown-gain cells, safe planned route, and `A / B / C` badges on the map.
pub fn draw_candidates_on_map(
    painter: &Painter,
    map_rect: Rect,
    candidates: &[CandidateView],
    selected_idx: usize,
    grid: &OccupancyGrid,
    click_pos: Option<Pos2>,
    to_screen: &dyn Fn(f64, f64) -> Pos2,
) -> Option<usize> {
    if candidates.is_empty() {
        return None;
    }

    let cell_w = map_rect.width() / grid.cols() as f32;
    let cell_h = map_rect.height() / grid.rows() as f32;

    if let Some(active) = candidates.get(selected_idx) {
        // Shade predicted newly-revealed unknown cells for the selected candidate.
        let tint = Color32::from_rgba_unmultiplied(255, 196, 98, 42);
        for &(c, r) in &active.predicted_unknown_cells {
            let (cx, cy) = grid.cell_center(c, r);
            let center = to_screen(cx, cy);
            let rect = Rect::from_center_size(center, vec2(cell_w.ceil(), cell_h.ceil()));
            painter.rect_filled(rect, CornerRadius::ZERO, tint);
        }

        // Safe known-free route polyline.
        if active.path.len() >= 2 {
            let pts: Vec<Pos2> = active.path.iter().map(|&(x, y)| to_screen(x, y)).collect();
            painter.add(egui::Shape::line(
                pts,
                Stroke::new(2.0_f32, Color32::from_rgba_unmultiplied(255, 196, 98, 195)),
            ));
        }
    }

    let mut clicked = None;
    // Draw non-selected markers first so the active marker sits on top.
    for pass in 0..2 {
        for (idx, cand) in candidates.iter().enumerate() {
            let is_sel = idx == selected_idx;
            if (pass == 0 && is_sel) || (pass == 1 && !is_sel) {
                continue;
            }
            let pt = to_screen(cand.pose.x_m, cand.pose.y_m);
            // Offset in-place turn badge slightly along its target look direction so it doesn't
            // sit directly under the rover center dot.
            let (sin, cos) = cand.pose.heading_deg.to_radians().sin_cos();
            let look = vec2(sin as f32, -cos as f32);
            let badge_pt = if cand.travel_m < 0.05 {
                pt + look * 24.0
            } else {
                pt
            };
            if !map_rect.contains(badge_pt) {
                continue;
            }

            let radius = if is_sel { 11.5_f32 } else { 9.5_f32 };
            if let Some(cp) = click_pos
                && cp.distance(badge_pt) <= radius + 4.0
            {
                clicked = Some(idx);
            }

            // Look-direction arrow tick from badge center.
            painter.line_segment(
                [badge_pt, badge_pt + look * (radius + 9.0)],
                Stroke::new(
                    if is_sel { 2.2_f32 } else { 1.5_f32 },
                    if is_sel {
                        Color32::from_rgb(255, 198, 112)
                    } else {
                        Color32::from_rgb(162, 182, 199)
                    },
                ),
            );
            painter.circle_filled(
                badge_pt,
                radius,
                if is_sel {
                    Color32::from_rgb(235, 168, 72)
                } else {
                    Color32::from_rgb(22, 38, 52)
                },
            );
            painter.circle_stroke(
                badge_pt,
                radius,
                Stroke::new(
                    1.5_f32,
                    if is_sel {
                        Color32::from_rgb(255, 232, 185)
                    } else {
                        Color32::from_rgb(220, 170, 96)
                    },
                ),
            );
            painter.text(
                badge_pt,
                Align2::CENTER_CENTER,
                cand.id.to_string(),
                FontId::monospace(if is_sel { 12.5 } else { 11.0 }),
                if is_sel {
                    Color32::from_rgb(12, 20, 29)
                } else {
                    Color32::from_rgb(238, 246, 253)
                },
            );
        }
    }
    clicked
}
