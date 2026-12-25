//! Motion Lab: synchronized time-series drivetrain plots & quantitative step-response diagnostics.
//!
//! Displays recorded `step_guard.py` JSON traces (both loaded from disk and captured live from
//! `Live Rover`) across three time-aligned charts:
//! 1. Wheel velocities (`cmd L/R` vs `measured L/R`, m/s)
//! 2. Encoder travel (`Δodl`, `Δodr`, cm) & differential steering trim (`cmd L − R`)
//! 3. Calibrated gyro yaw rate (`°/s`), integrated heading (`°`), and 2D LiDAR ground truth.

use std::path::{Path, PathBuf};

use eframe::egui::{
    self, Align2, Color32, CornerRadius, FontId, Margin, Painter, Pos2, Rect, RichText, Sense,
    Stroke, StrokeKind, Ui, pos2, vec2,
};
use mouse_motion::trace::{CommandSample, StepTrace, TelemetrySample};
use mouse_sim::{
    ld19,
    occupancy::{DEFAULT_CELL_M, OccupancyGrid, Pose},
    scan_match::{SearchWindow, match_scan_to_grid},
};
use moused::hex_decode;

#[derive(Debug, Clone)]
pub struct LidarTruth {
    pub delta_xy_cm: f64,
    pub delta_deg: f64,
    pub inlier_ratio: f64,
    pub accepted: bool,
}

#[derive(Debug, Clone)]
pub struct LoadedTrace {
    pub trace: StepTrace,
    pub lidar_truth: Option<LidarTruth>,
    pub source_path: Option<PathBuf>,
}

impl LoadedTrace {
    fn from_trace(trace: StepTrace, source_path: Option<PathBuf>) -> Self {
        let lidar_truth = compute_lidar_truth(&trace);
        Self {
            trace,
            lidar_truth,
            source_path,
        }
    }
}

fn compute_lidar_truth(trace: &StepTrace) -> Option<LidarTruth> {
    let pre_raw = hex_decode(trace.pre_scan_hex.as_deref()?)?;
    let post_raw = hex_decode(trace.post_scan_hex.as_deref()?)?;
    let pre_samples: Vec<_> = ld19::decode(&pre_raw)
        .frames
        .into_iter()
        .flat_map(|f| f.samples)
        .collect();
    let post_samples: Vec<_> = ld19::decode(&post_raw)
        .frames
        .into_iter()
        .flat_map(|f| f.samples)
        .collect();
    if pre_samples.len() < 100 || post_samples.len() < 100 {
        return None;
    }
    let mount = mouse_sim::rig::SensorRig::named(&trace.sensor_rig)?.lidar();
    let mut grid = OccupancyGrid::centered(4.0, DEFAULT_CELL_M);
    grid.integrate_scan(Pose::default(), &mount, &pre_samples);
    let window = if trace.metrics.move_spec.starts_with("pivot:")
        || trace.metrics.move_spec.starts_with("waypoint:")
        || trace.metrics.move_spec.starts_with("path:")
    {
        SearchWindow::wide_turn()
    } else {
        SearchWindow::local_step()
    };
    let res = match_scan_to_grid(&grid, &mount, &post_samples, Pose::default(), window);
    Some(LidarTruth {
        delta_xy_cm: res.delta_xy_m * 100.0,
        delta_deg: res.delta_deg,
        inlier_ratio: res.inlier_ratio,
        accepted: res.accepted,
    })
}

pub struct MotionLabState {
    pub traces: Vec<LoadedTrace>,
    pub selected: usize,
    pub folder_input: String,
    pub status_notice: Option<String>,
    hover_t_ms: Option<f64>,
}

impl MotionLabState {
    pub fn new(explicit_paths: &[PathBuf]) -> Result<Self, String> {
        let mut traces = Vec::new();
        for path in explicit_paths {
            let parsed = StepTrace::load_file(path)?;
            traces.push(LoadedTrace::from_trace(parsed, Some(path.clone())));
        }
        let mut state = Self {
            traces,
            selected: 0,
            folder_input: "work/floor-test".to_owned(),
            status_notice: None,
            hover_t_ms: None,
        };
        if explicit_paths.is_empty() {
            let default_dir = PathBuf::from(&state.folder_input);
            if default_dir.is_dir() {
                let loaded = state.load_folder(&default_dir);
                if loaded > 0 {
                    state.selected = state.traces.len().saturating_sub(1);
                }
            }
        }
        Ok(state)
    }

    /// Scan a directory for `step_guard.py` JSON traces (silently skipping non-trace JSON files).
    pub fn load_folder(&mut self, dir: &Path) -> usize {
        let Ok(entries) = std::fs::read_dir(dir) else {
            self.status_notice = Some(format!("Folder not found: {}", dir.display()));
            return 0;
        };
        let mut files: Vec<PathBuf> = entries
            .filter_map(Result::ok)
            .map(|e| e.path())
            .filter(|p| p.extension().and_then(|e| e.to_str()) == Some("json"))
            .collect();
        files.sort();
        let mut loaded = 0usize;
        let mut fresh = Vec::new();
        for path in files {
            if let Ok(parsed) = StepTrace::load_file(&path) {
                fresh.push(LoadedTrace::from_trace(parsed, Some(path)));
                loaded += 1;
            }
        }
        // Preserve any live-captured traces alongside reloaded folder traces.
        let live_only: Vec<LoadedTrace> = self
            .traces
            .drain(..)
            .filter(|t| t.source_path.is_none())
            .collect();
        fresh.extend(live_only);
        self.traces = fresh;
        if self.selected >= self.traces.len() {
            self.selected = self.traces.len().saturating_sub(1);
        }
        self.status_notice = Some(format!("Loaded {loaded} trace(s) from {}", dir.display()));
        loaded
    }

    pub fn ingest_live_report(&mut self, label: String, json: &str) {
        if let Ok(parsed) = StepTrace::parse_json(label, json) {
            self.traces.push(LoadedTrace::from_trace(parsed, None));
            self.selected = self.traces.len().saturating_sub(1);
        }
    }

    pub fn current(&self) -> Option<&LoadedTrace> {
        self.traces.get(self.selected)
    }

    pub fn render_top_bar(&mut self, ui: &mut Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.label(
                RichText::new("Trace folder:")
                    .size(12.5)
                    .color(Color32::from_rgb(162, 182, 199)),
            );
            ui.add(
                egui::TextEdit::singleline(&mut self.folder_input)
                    .desired_width(210.0)
                    .hint_text("work/floor-test"),
            );
            if ui.button("Reload traces").clicked() {
                let dir = PathBuf::from(self.folder_input.trim());
                self.load_folder(&dir);
            }
            ui.separator();
            let count = self.traces.len();
            if count > 0 {
                if ui
                    .add_enabled(self.selected > 0, egui::Button::new("Prev"))
                    .clicked()
                {
                    self.selected -= 1;
                }
                if ui
                    .add_enabled(self.selected + 1 < count, egui::Button::new("Next"))
                    .clicked()
                {
                    self.selected += 1;
                }
                if let Some(cur) = self.current() {
                    ui.label(
                        RichText::new(format!(
                            "{}/{} · {} ({})",
                            self.selected + 1,
                            count,
                            cur.trace.label,
                            cur.trace.metrics.move_spec
                        ))
                        .font(FontId::monospace(12.5))
                        .color(Color32::from_rgb(105, 227, 206)),
                    );
                }
            } else {
                ui.label(
                    RichText::new(
                        "No step traces loaded (pass --trace FILE.json or run a Live Rover step)",
                    )
                    .size(12.5)
                    .color(Color32::from_rgb(162, 182, 199)),
                );
            }
            if let Some(notice) = &self.status_notice {
                ui.separator();
                ui.label(
                    RichText::new(notice)
                        .size(12.0)
                        .color(Color32::from_rgb(162, 182, 199)),
                );
            }
        });
    }

    pub fn render_inspector(&mut self, ui: &mut Ui) {
        ui.label(
            RichText::new("Motion Lab · Drivetrain Diagnostics")
                .font(FontId::monospace(13.0))
                .color(Color32::from_rgb(105, 227, 206))
                .strong(),
        );
        ui.add_space(6.0);

        if let Some(loaded) = self.current().cloned() {
            let m = &loaded.trace.metrics;
            let rest_col = if m.settled_at_rest {
                Color32::from_rgb(71, 240, 166)
            } else {
                Color32::from_rgb(255, 118, 118)
            };
            let rest_txt = if m.settled_at_rest {
                m.settle_to_rest_ms
                    .map_or_else(|| "SETTLED".into(), |ms| format!("OK ({ms:.0} ms)"))
            } else {
                "NOT SETTLED".into()
            };

            ui.columns(2, |cols| {
                metric_card(
                    &mut cols[0],
                    "Move & Stop",
                    &m.move_spec,
                    &format!("{} · {} drives", m.stop_reason, m.drive_writes),
                    Color32::from_rgb(105, 227, 206),
                );
                metric_card(
                    &mut cols[1],
                    "Verified Rest",
                    &rest_txt,
                    &format!(
                        "Coast {:.1} cm · {:+.1}°",
                        m.coast_after_zero_cm, m.coast_gyro_yaw_deg
                    ),
                    rest_col,
                );
            });
            ui.add_space(6.0);

            let brk_val = match (m.breakaway_odo_l_ms, m.breakaway_odo_r_ms) {
                (Some(l), Some(r)) => format!("{l:.0} / {r:.0} ms"),
                (Some(l), None) => format!("{l:.0} / — ms"),
                (None, Some(r)) => format!("— / {r:.0} ms"),
                (None, None) => "—".into(),
            };
            let asym_col = match m.breakaway_asymmetry_ms {
                Some(a) if a >= 200.0 => Color32::from_rgb(255, 187, 105),
                Some(_) => Color32::from_rgb(71, 240, 166),
                None => Color32::from_rgb(162, 182, 199),
            };
            let asym_sub = m.breakaway_asymmetry_ms.map_or_else(
                || "Asymmetry: —".into(),
                |a| format!("L/R asymmetry: {a:.0} ms"),
            );
            let lidar_val = match &loaded.lidar_truth {
                Some(lt) if lt.accepted => {
                    format!("{:.1} cm · {:+.1}°", lt.delta_xy_cm, lt.delta_deg)
                }
                Some(_) => "Rejected".into(),
                None => "No scans".into(),
            };
            let lidar_sub = match &loaded.lidar_truth {
                Some(lt) => format!(
                    "Inliers {:.0}% · Gyro {:+.1}°",
                    lt.inlier_ratio * 100.0,
                    m.final_gyro_yaw_deg
                ),
                None => format!(
                    "Gyro {:+.1}° · bias {:.1}",
                    m.final_gyro_yaw_deg, m.gyro_bias_lsb
                ),
            };
            ui.columns(2, |cols| {
                metric_card(
                    &mut cols[0],
                    "Breakaway (1 cm)",
                    &brk_val,
                    &asym_sub,
                    asym_col,
                );
                metric_card(
                    &mut cols[1],
                    "2D LiDAR Truth",
                    &lidar_val,
                    &lidar_sub,
                    Color32::from_rgb(220, 233, 245),
                );
            });
            ui.add_space(6.0);

            let rates = format!(
                "Cmd {} · RX {} · max gap {:.0} ms",
                m.cmd_rate_hz
                    .map_or_else(|| "—".into(), |hz| format!("{hz:.1} Hz")),
                m.telemetry_rate_hz
                    .map_or_else(|| "—".into(), |hz| format!("{hz:.1} Hz")),
                m.max_telemetry_gap_ms
            );
            let batt = match (m.start_v_volts, m.min_v_volts) {
                (Some(s), Some(mn)) => format!("Battery {s:.2} V → min {mn:.2} V"),
                _ => "Battery —".into(),
            };
            ui.label(
                RichText::new(format!(
                    "Δodl {:+.0} cm · Δodr {:+.0} cm · peak |yaw| {:.1}°",
                    m.final_delta_odl_cm, m.final_delta_odr_cm, m.peak_abs_yaw_deg
                ))
                .font(FontId::monospace(11.5))
                .color(Color32::from_rgb(162, 182, 199)),
            );
            ui.label(
                RichText::new(format!("{rates}\n{batt}"))
                    .font(FontId::monospace(11.5))
                    .color(Color32::from_rgb(142, 162, 180)),
            );
            if let Some(detail) = loaded.trace.veto_detail.as_deref() {
                ui.label(
                    RichText::new(format!("Detail: {detail}"))
                        .font(FontId::monospace(10.5))
                        .color(Color32::from_rgb(255, 187, 105)),
                );
            }
            if let Some(policy) = loaded.trace.effectiveness_policy.as_deref() {
                ui.label(
                    RichText::new(format!(
                        "Effectiveness: {policy} ({} event(s))",
                        loaded.trace.effectiveness_events.len()
                    ))
                    .font(FontId::monospace(10.5))
                    .color(Color32::from_rgb(142, 162, 180)),
                );
            }
            if !loaded.trace.effectiveness_events.is_empty() {
                ui.add_space(4.0);
                egui::Frame::NONE
                    .fill(Color32::from_rgb(38, 22, 28))
                    .corner_radius(CornerRadius::same(6))
                    .inner_margin(Margin::symmetric(8, 6))
                    .stroke(Stroke::new(1.0_f32, Color32::from_rgb(220, 110, 96)))
                    .show(ui, |ui| {
                        for ev in &loaded.trace.effectiveness_events {
                            let col = match ev.severity.as_str() {
                                "critical" | "fault" => Color32::from_rgb(255, 128, 128),
                                "warn" | "warning" => Color32::from_rgb(255, 187, 105),
                                _ => Color32::from_rgb(142, 198, 214),
                            };
                            let side = ev
                                .affected_side
                                .as_deref()
                                .map_or_else(String::new, |s| format!(" ({s})"));
                            let disp = ev
                                .estimated_displacement_cm
                                .map_or_else(String::new, |cm| format!(" · Δ{cm:.1}cm"));
                            ui.label(
                                RichText::new(format!(
                                    "[{}] {}{side} · {} · +{:.0}→{:.0}ms{disp}",
                                    ev.severity,
                                    ev.kind,
                                    ev.action,
                                    ev.onset_t_ms,
                                    ev.confirmed_t_ms
                                ))
                                .font(FontId::monospace(10.0))
                                .strong()
                                .color(col),
                            );
                            if !ev.detail.is_empty() {
                                ui.label(
                                    RichText::new(&ev.detail)
                                        .font(FontId::monospace(9.5))
                                        .color(Color32::from_rgb(212, 194, 194)),
                                );
                            }
                            if !ev.possible_causes.is_empty() {
                                ui.label(
                                    RichText::new(format!(
                                        "Causes: {}",
                                        ev.possible_causes.join(", ")
                                    ))
                                    .font(FontId::monospace(9.5))
                                    .color(Color32::from_rgb(196, 174, 174)),
                                );
                            }
                        }
                    });
            }

            // Live crosshair readout when hovering any of the 3 plots.
            if let Some(ht) = self.hover_t_ms {
                ui.add_space(6.0);
                egui::Frame::NONE
                    .fill(Color32::from_rgb(18, 31, 44))
                    .corner_radius(CornerRadius::same(6))
                    .inner_margin(Margin::symmetric(10, 8))
                    .stroke(Stroke::new(1.0_f32, Color32::from_rgb(60, 96, 118)))
                    .show(ui, |ui| {
                        let cmd = latest_cmd(&loaded.trace.commands, ht);
                        let rx = nearest_rx(&loaded.trace.telemetry, ht);
                        ui.label(
                            RichText::new(format!("Cursor t = {ht:+.0} ms"))
                                .font(FontId::monospace(11.5))
                                .color(Color32::from_rgb(255, 187, 105))
                                .strong(),
                        );
                        if let Some(c) = cmd {
                            ui.label(
                                RichText::new(format!(
                                    "CMD  L {:+.3}  R {:+.3}  (Δ {:+.3}) m/s",
                                    c.left_mps,
                                    c.right_mps,
                                    c.left_mps - c.right_mps
                                ))
                                .font(FontId::monospace(11.0))
                                .color(Color32::from_rgb(188, 214, 232)),
                            );
                        }
                        if let Some(r) = rx {
                            ui.label(
                                RichText::new(format!(
                                    "MEAS L {:+.3}  R {:+.3} m/s · Δodo {:+.0}/{:+.0} cm\nGYRO ω {:+.1}°/s · yaw {:+.2}° · {:.2} V",
                                    r.left_mps,
                                    r.right_mps,
                                    r.delta_odl_cm,
                                    r.delta_odr_cm,
                                    r.yaw_rate_dps,
                                    r.integrated_yaw_deg,
                                    r.v_volts
                                ))
                                .font(FontId::monospace(11.0))
                                .color(Color32::from_rgb(162, 224, 212)),
                            );
                        }
                    });
            }
        }

        ui.add_space(10.0);
        ui.separator();
        ui.add_space(6.0);
        ui.label(
            RichText::new(format!("Recorded Traces ({})", self.traces.len()))
                .size(13.0)
                .strong(),
        );
        ui.add_space(4.0);

        for idx in 0..self.traces.len() {
            let selected = idx == self.selected;
            let loaded = &self.traces[idx];
            let m = &loaded.trace.metrics;
            let rest_tag = if m.settled_at_rest { "OK" } else { "NO" };
            let asym_tag = m
                .breakaway_asymmetry_ms
                .map_or_else(|| "—".into(), |a| format!("{a:.0}ms"));
            let line = format!(
                "{} · {} · asym {} · rest {}",
                loaded.trace.label, m.move_spec, asym_tag, rest_tag
            );
            let bg = if selected {
                Color32::from_rgb(31, 64, 78)
            } else {
                Color32::from_rgb(18, 30, 42)
            };
            let border = if selected {
                Color32::from_rgb(105, 227, 206)
            } else {
                Color32::from_rgb(38, 54, 70)
            };
            let resp = egui::Frame::NONE
                .fill(bg)
                .corner_radius(CornerRadius::same(6))
                .inner_margin(Margin::symmetric(8, 6))
                .stroke(Stroke::new(1.0_f32, border))
                .show(ui, |ui| {
                    ui.set_min_width(ui.available_width());
                    ui.label(RichText::new(line).font(FontId::monospace(11.0)).color(
                        if selected {
                            Color32::WHITE
                        } else {
                            Color32::from_rgb(198, 214, 228)
                        },
                    ));
                })
                .response
                .interact(Sense::click());
            if resp.clicked() {
                self.selected = idx;
            }
            ui.add_space(4.0);
        }
    }

    pub fn render_viewport(&mut self, ui: &mut Ui) {
        let Some(loaded) = self.current().cloned() else {
            ui.centered_and_justified(|ui| {
                ui.label(
                    RichText::new(
                        "No recorded step traces loaded.\nRun a supervised step in Live Rover or load work/floor-test above.",
                    )
                    .size(15.0)
                    .color(Color32::from_rgb(162, 182, 199)),
                );
            });
            return;
        };

        let trace = &loaded.trace;
        let (t_min, t_max) = time_bounds(trace);
        let avail = ui.available_size();
        let plot_gap = 10.0_f32;
        let plot_h = ((avail.y - 2.0 * plot_gap - 8.0) / 3.0).max(140.0);

        let mut new_hover = None;

        // Plot 1: Commanded vs. Measured Wheel Velocities (m/s).
        if let Some(t) = draw_velocity_plot(ui, trace, t_min, t_max, plot_h, self.hover_t_ms) {
            new_hover = Some(t);
        }
        ui.add_space(plot_gap);

        // Plot 2: Encoder Displacement (cm) & Steering Trim (cmd L − R).
        if let Some(t) = draw_odometer_plot(ui, trace, t_min, t_max, plot_h, self.hover_t_ms) {
            new_hover = Some(t);
        }
        ui.add_space(plot_gap);

        // Plot 3: Gyro Yaw Rate (°/s), Integrated Heading (°), and 2D LiDAR Truth.
        if let Some(t) = draw_gyro_plot(
            ui,
            trace,
            loaded.lidar_truth.as_ref(),
            t_min,
            t_max,
            plot_h,
            self.hover_t_ms,
        ) {
            new_hover = Some(t);
        }

        self.hover_t_ms = new_hover;
    }
}

fn time_bounds(trace: &StepTrace) -> (f64, f64) {
    let mut t_min = 0.0_f64;
    let mut t_max = 1000.0_f64;
    let mut any = false;
    for s in &trace.telemetry {
        if !any {
            t_min = s.t_ms;
            t_max = s.t_ms;
            any = true;
        } else {
            t_min = t_min.min(s.t_ms);
            t_max = t_max.max(s.t_ms);
        }
    }
    for c in &trace.commands {
        if !any {
            t_min = c.t_ms;
            t_max = c.t_ms;
            any = true;
        } else {
            t_min = t_min.min(c.t_ms);
            t_max = t_max.max(c.t_ms);
        }
    }
    // Keep preflight context tidy (at most 350 ms before first drive) so motion fills the width.
    let lo = t_min.max(-350.0);
    let hi = t_max.max(lo + 200.0);
    (lo, hi)
}

fn latest_cmd(cmds: &[CommandSample], t_ms: f64) -> Option<CommandSample> {
    cmds.iter().rev().find(|c| c.t_ms <= t_ms).copied()
}

fn nearest_rx(samples: &[TelemetrySample], t_ms: f64) -> Option<TelemetrySample> {
    samples
        .iter()
        .min_by(|a, b| (a.t_ms - t_ms).abs().total_cmp(&(b.t_ms - t_ms).abs()))
        .copied()
}

fn metric_card(ui: &mut Ui, title: &str, value: &str, subtitle: &str, accent: Color32) {
    egui::Frame::NONE
        .fill(Color32::from_rgb(18, 30, 42))
        .corner_radius(CornerRadius::same(8))
        .inner_margin(Margin::symmetric(10, 8))
        .stroke(Stroke::new(1.0_f32, Color32::from_rgb(38, 54, 70)))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.label(
                RichText::new(title)
                    .size(11.0)
                    .color(Color32::from_rgb(142, 162, 180)),
            );
            ui.label(
                RichText::new(value)
                    .font(FontId::monospace(14.5))
                    .color(accent)
                    .strong(),
            );
            ui.label(
                RichText::new(subtitle)
                    .size(11.0)
                    .color(Color32::from_rgb(162, 182, 199)),
            );
        });
}

fn allocate_plot_frame(
    ui: &mut Ui,
    title: &str,
    legend: &[(&str, Color32)],
    height: f32,
) -> (Rect, egui::Response, Painter) {
    let avail_w = ui.available_width().max(240.0);
    let (outer, resp) = ui.allocate_exact_size(vec2(avail_w, height), Sense::hover());
    let painter = ui.painter_at(outer);
    painter.rect(
        outer,
        CornerRadius::same(8),
        Color32::from_rgb(14, 24, 34),
        Stroke::new(1.0_f32, Color32::from_rgb(36, 52, 66)),
        StrokeKind::Inside,
    );
    painter.text(
        pos2(outer.left() + 12.0, outer.top() + 8.0),
        Align2::LEFT_TOP,
        title,
        FontId::proportional(13.0),
        Color32::from_rgb(220, 233, 245),
    );
    let mut lx = outer.left() + 14.0;
    let legend_y = outer.top() + 27.0;
    for &(lbl, col) in legend {
        painter.line_segment(
            [pos2(lx, legend_y + 6.0), pos2(lx + 10.0, legend_y + 6.0)],
            Stroke::new(2.0_f32, col),
        );
        let galley = painter.layout_no_wrap(lbl.to_owned(), FontId::monospace(10.5), col);
        let w = galley.size().x;
        painter.galley(pos2(lx + 14.0, legend_y), galley, col);
        lx += w + 26.0;
    }
    let inner = Rect::from_min_max(
        pos2(outer.left() + 56.0, outer.top() + 45.0),
        pos2(outer.right() - 14.0, outer.bottom() - 22.0),
    );
    (inner, resp, painter)
}

struct PlotAxes<'a> {
    t_min: f64,
    t_max: f64,
    y_min: f64,
    y_max: f64,
    y_unit: &'a str,
}

fn draw_common_grid_and_markers(
    painter: &Painter,
    inner: Rect,
    axes: PlotAxes<'_>,
    trace: &StepTrace,
    hover_t_ms: Option<f64>,
) -> (impl Fn(f64) -> f32, impl Fn(f64) -> f32) {
    let PlotAxes {
        t_min,
        t_max,
        y_min,
        y_max,
        y_unit,
    } = axes;
    let span_t = (t_max - t_min).max(1.0);
    let span_y = (y_max - y_min).max(1e-6);
    let x_of = move |t: f64| inner.left() + ((t - t_min) / span_t) as f32 * inner.width();
    let y_of = move |y: f64| inner.bottom() - ((y - y_min) / span_y) as f32 * inner.height();

    // Horizontal gridlines & Y-axis labels.
    for k in 0..=4 {
        let frac = k as f64 / 4.0;
        let yv = y_min + frac * span_y;
        let py = y_of(yv);
        painter.line_segment(
            [pos2(inner.left(), py), pos2(inner.right(), py)],
            Stroke::new(0.7_f32, Color32::from_rgb(26, 40, 54)),
        );
        painter.text(
            pos2(inner.left() - 6.0, py),
            Align2::RIGHT_CENTER,
            format!("{yv:+.2}{y_unit}"),
            FontId::monospace(10.0),
            Color32::from_rgb(130, 152, 170),
        );
    }
    // Zero horizontal line.
    if y_min < 0.0 && y_max > 0.0 {
        let zy = y_of(0.0);
        painter.line_segment(
            [pos2(inner.left(), zy), pos2(inner.right(), zy)],
            Stroke::new(1.0_f32, Color32::from_rgb(56, 78, 96)),
        );
    }

    // Vertical time ticks every 250 ms or 500 ms.
    let step_ms = if span_t > 2200.0 { 500.0 } else { 250.0 };
    let first_tick = (t_min / step_ms).ceil() * step_ms;
    let mut t = first_tick;
    while t <= t_max {
        let px = x_of(t);
        painter.line_segment(
            [pos2(px, inner.top()), pos2(px, inner.bottom())],
            Stroke::new(0.7_f32, Color32::from_rgb(24, 37, 50)),
        );
        let tick_val = if t.abs() < 0.5 { 0.0 } else { t };
        painter.text(
            pos2(px, inner.bottom() + 4.0),
            Align2::CENTER_TOP,
            format!("{tick_val:.0}ms"),
            FontId::monospace(10.0),
            Color32::from_rgb(130, 152, 170),
        );
        t += step_ms;
    }

    // Event markers: First Drive (t=0), Zero Stop, Settled at Rest, Effectiveness Windows.
    for ev in &trace.effectiveness_events {
        let xa = x_of(ev.onset_t_ms).clamp(inner.left(), inner.right());
        let xb = x_of(ev.last_seen_t_ms.max(ev.confirmed_t_ms)).clamp(inner.left(), inner.right());
        let xc = x_of(ev.confirmed_t_ms);
        let (fill, line_col) = if matches!(ev.severity.as_str(), "critical" | "fault") {
            (
                Color32::from_rgba_unmultiplied(235, 86, 86, 36),
                Color32::from_rgb(255, 118, 118),
            )
        } else {
            (
                Color32::from_rgba_unmultiplied(255, 187, 105, 32),
                Color32::from_rgb(255, 187, 105),
            )
        };
        if xb > xa {
            painter.rect_filled(
                Rect::from_min_max(pos2(xa, inner.top()), pos2(xb, inner.bottom())),
                CornerRadius::ZERO,
                fill,
            );
        }
        if xc >= inner.left() && xc <= inner.right() {
            painter.line_segment(
                [pos2(xc, inner.top()), pos2(xc, inner.bottom())],
                Stroke::new(1.4_f32, line_col),
            );
            painter.text(
                pos2(xc + 3.0, inner.bottom() - 12.0),
                Align2::LEFT_BOTTOM,
                ev.kind.to_uppercase(),
                FontId::monospace(9.0),
                line_col,
            );
        }
    }
    let x0 = x_of(0.0);
    if x0 >= inner.left() && x0 <= inner.right() {
        painter.line_segment(
            [pos2(x0, inner.top()), pos2(x0, inner.bottom())],
            Stroke::new(1.2_f32, Color32::from_rgb(105, 227, 206)),
        );
        painter.text(
            pos2(x0 + 3.0, inner.top() + 2.0),
            Align2::LEFT_TOP,
            "DRIVE",
            FontId::monospace(9.5),
            Color32::from_rgb(105, 227, 206),
        );
    }
    if let Some(z_ms) = trace.metrics.zero_stop_ms {
        let xz = x_of(z_ms);
        if xz >= inner.left() && xz <= inner.right() {
            painter.line_segment(
                [pos2(xz, inner.top()), pos2(xz, inner.bottom())],
                Stroke::new(1.2_f32, Color32::from_rgb(255, 187, 105)),
            );
            painter.text(
                pos2(xz + 3.0, inner.top() + 2.0),
                Align2::LEFT_TOP,
                "ZERO",
                FontId::monospace(9.5),
                Color32::from_rgb(255, 187, 105),
            );
        }
        if let Some(settle_ms) = trace.metrics.settle_to_rest_ms {
            let xs = x_of(z_ms + settle_ms);
            if xs >= inner.left() && xs <= inner.right() {
                painter.line_segment(
                    [pos2(xs, inner.top()), pos2(xs, inner.bottom())],
                    Stroke::new(1.2_f32, Color32::from_rgb(71, 240, 166)),
                );
                painter.text(
                    pos2(xs + 3.0, inner.top() + 14.0),
                    Align2::LEFT_TOP,
                    "REST",
                    FontId::monospace(9.5),
                    Color32::from_rgb(71, 240, 166),
                );
            }
        }
    }

    if let Some(ht) = hover_t_ms {
        let xh = x_of(ht);
        if xh >= inner.left() && xh <= inner.right() {
            painter.line_segment(
                [pos2(xh, inner.top()), pos2(xh, inner.bottom())],
                Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(255, 255, 255, 110)),
            );
        }
    }

    (x_of, y_of)
}

fn pointer_t_ms(resp: &egui::Response, inner: Rect, t_min: f64, t_max: f64) -> Option<f64> {
    let ptr = resp.hover_pos()?;
    if inner.contains(ptr) {
        let frac = f64::from((ptr.x - inner.left()) / inner.width().max(1.0));
        Some(t_min + frac * (t_max - t_min))
    } else {
        None
    }
}

fn draw_step_curve(
    painter: &Painter,
    pts: &[(f64, f64)],
    x_of: &impl Fn(f64) -> f32,
    y_of: &impl Fn(f64) -> f32,
    t_end: f64,
    stroke: Stroke,
) {
    if pts.is_empty() {
        return;
    }
    let mut poly = Vec::with_capacity(pts.len() * 2 + 1);
    for (idx, &(t, v)) in pts.iter().enumerate() {
        if idx > 0 {
            let prev_v = pts[idx - 1].1;
            poly.push(pos2(x_of(t), y_of(prev_v)));
        }
        poly.push(pos2(x_of(t), y_of(v)));
    }
    if let Some(&(_, last_v)) = pts.last() {
        poly.push(pos2(x_of(t_end), y_of(last_v)));
    }
    painter.add(egui::Shape::line(poly, stroke));
}

fn draw_velocity_plot(
    ui: &mut Ui,
    trace: &StepTrace,
    t_min: f64,
    t_max: f64,
    height: f32,
    hover_t_ms: Option<f64>,
) -> Option<f64> {
    let cmd_l_col = Color32::from_rgba_unmultiplied(78, 205, 245, 150);
    let meas_l_col = Color32::from_rgb(78, 232, 206);
    let cmd_r_col = Color32::from_rgba_unmultiplied(255, 160, 88, 150);
    let meas_r_col = Color32::from_rgb(255, 198, 92);

    let (inner, resp, painter) = allocate_plot_frame(
        ui,
        "1 · Wheel Velocities (m/s)",
        &[
            ("cmd L", cmd_l_col),
            ("meas L", meas_l_col),
            ("cmd R", cmd_r_col),
            ("meas R", meas_r_col),
        ],
        height,
    );

    let mut vmax = 0.24_f64;
    for c in &trace.commands {
        vmax = vmax.max(c.left_mps.abs()).max(c.right_mps.abs());
    }
    for s in &trace.telemetry {
        vmax = vmax.max(s.left_mps.abs()).max(s.right_mps.abs());
    }
    vmax = (vmax * 1.12).min(0.45);
    let (y_min, y_max) = (-vmax, vmax);

    let (x_of, y_of) = draw_common_grid_and_markers(
        &painter,
        inner,
        PlotAxes {
            t_min,
            t_max,
            y_min,
            y_max,
            y_unit: "",
        },
        trace,
        hover_t_ms,
    );

    let cmd_l: Vec<(f64, f64)> = trace
        .commands
        .iter()
        .filter(|c| c.t_ms >= t_min)
        .map(|c| (c.t_ms, c.left_mps))
        .collect();
    let cmd_r: Vec<(f64, f64)> = trace
        .commands
        .iter()
        .filter(|c| c.t_ms >= t_min)
        .map(|c| (c.t_ms, c.right_mps))
        .collect();
    draw_step_curve(
        &painter,
        &cmd_l,
        &x_of,
        &y_of,
        t_max,
        Stroke::new(1.5_f32, cmd_l_col),
    );
    draw_step_curve(
        &painter,
        &cmd_r,
        &x_of,
        &y_of,
        t_max,
        Stroke::new(1.5_f32, cmd_r_col),
    );

    let meas_l: Vec<Pos2> = trace
        .telemetry
        .iter()
        .filter(|s| s.t_ms >= t_min)
        .map(|s| pos2(x_of(s.t_ms), y_of(s.left_mps)))
        .collect();
    let meas_r: Vec<Pos2> = trace
        .telemetry
        .iter()
        .filter(|s| s.t_ms >= t_min)
        .map(|s| pos2(x_of(s.t_ms), y_of(s.right_mps)))
        .collect();
    if meas_l.len() >= 2 {
        painter.add(egui::Shape::line(
            meas_l.clone(),
            Stroke::new(2.0_f32, meas_l_col),
        ));
        for p in &meas_l {
            painter.circle_filled(*p, 2.1, meas_l_col);
        }
    }
    if meas_r.len() >= 2 {
        painter.add(egui::Shape::line(
            meas_r.clone(),
            Stroke::new(2.0_f32, meas_r_col),
        ));
        for p in &meas_r {
            painter.circle_filled(*p, 2.1, meas_r_col);
        }
    }

    pointer_t_ms(&resp, inner, t_min, t_max)
}

fn draw_odometer_plot(
    ui: &mut Ui,
    trace: &StepTrace,
    t_min: f64,
    t_max: f64,
    height: f32,
    hover_t_ms: Option<f64>,
) -> Option<f64> {
    let odl_col = Color32::from_rgb(78, 232, 206);
    let odr_col = Color32::from_rgb(255, 198, 92);
    let trim_col = Color32::from_rgb(186, 138, 255);

    let (inner, resp, painter) = allocate_plot_frame(
        ui,
        "2 · Encoder Travel & Trim",
        &[
            ("Δodl cm", odl_col),
            ("Δodr cm", odr_col),
            ("trim L−R ×50", trim_col),
        ],
        height,
    );

    let mut y_min = -2.0_f64;
    let mut y_max = 16.0_f64;
    for s in &trace.telemetry {
        if s.t_ms >= t_min {
            y_min = y_min.min(s.delta_odl_cm).min(s.delta_odr_cm);
            y_max = y_max.max(s.delta_odl_cm).max(s.delta_odr_cm);
        }
    }
    let pad = ((y_max - y_min) * 0.12).max(1.5);
    let (y_min, y_max) = (y_min - pad, y_max + pad);

    let (x_of, y_of) = draw_common_grid_and_markers(
        &painter,
        inner,
        PlotAxes {
            t_min,
            t_max,
            y_min,
            y_max,
            y_unit: "cm",
        },
        trace,
        hover_t_ms,
    );

    // Plot differential command trim (scaled ×50 so ±0.14 m/s shows cleanly on the cm axis).
    if !trace.metrics.move_spec.starts_with("pivot:") {
        let trim_pts: Vec<(f64, f64)> = trace
            .commands
            .iter()
            .filter(|c| c.t_ms >= t_min)
            .map(|c| (c.t_ms, (c.left_mps - c.right_mps) * 50.0))
            .collect();
        draw_step_curve(
            &painter,
            &trim_pts,
            &x_of,
            &y_of,
            t_max,
            Stroke::new(1.4_f32, trim_col),
        );
    }

    let pts_l: Vec<Pos2> = trace
        .telemetry
        .iter()
        .filter(|s| s.t_ms >= t_min)
        .map(|s| pos2(x_of(s.t_ms), y_of(s.delta_odl_cm)))
        .collect();
    let pts_r: Vec<Pos2> = trace
        .telemetry
        .iter()
        .filter(|s| s.t_ms >= t_min)
        .map(|s| pos2(x_of(s.t_ms), y_of(s.delta_odr_cm)))
        .collect();
    if pts_l.len() >= 2 {
        painter.add(egui::Shape::line(pts_l, Stroke::new(2.2_f32, odl_col)));
    }
    if pts_r.len() >= 2 {
        painter.add(egui::Shape::line(pts_r, Stroke::new(2.2_f32, odr_col)));
    }

    pointer_t_ms(&resp, inner, t_min, t_max)
}

fn draw_gyro_plot(
    ui: &mut Ui,
    trace: &StepTrace,
    lidar_truth: Option<&LidarTruth>,
    t_min: f64,
    t_max: f64,
    height: f32,
    hover_t_ms: Option<f64>,
) -> Option<f64> {
    let yaw_col = Color32::from_rgb(71, 240, 166);
    let rate_col = Color32::from_rgba_unmultiplied(110, 185, 255, 160);
    let truth_col = Color32::from_rgb(255, 128, 152);

    let (inner, resp, painter) = allocate_plot_frame(
        ui,
        "3 · Heading & Gyro Rate",
        &[
            ("yaw °", yaw_col),
            ("ω/2 °/s", rate_col),
            ("LiDAR °", truth_col),
        ],
        height,
    );

    let mut y_min = -12.0_f64;
    let mut y_max = 12.0_f64;
    for s in &trace.telemetry {
        if s.t_ms >= t_min {
            y_min = y_min.min(s.integrated_yaw_deg).min(s.yaw_rate_dps * 0.5);
            y_max = y_max.max(s.integrated_yaw_deg).max(s.yaw_rate_dps * 0.5);
        }
    }
    if let Some(lt) = lidar_truth
        && lt.accepted
    {
        y_min = y_min.min(lt.delta_deg);
        y_max = y_max.max(lt.delta_deg);
    }
    let pad = ((y_max - y_min) * 0.12).max(2.0);
    let (y_min, y_max) = (y_min - pad, y_max + pad);

    let (x_of, y_of) = draw_common_grid_and_markers(
        &painter,
        inner,
        PlotAxes {
            t_min,
            t_max,
            y_min,
            y_max,
            y_unit: "°",
        },
        trace,
        hover_t_ms,
    );

    if let Some(lt) = lidar_truth
        && lt.accepted
    {
        let yt = y_of(lt.delta_deg);
        painter.line_segment(
            [pos2(inner.left(), yt), pos2(inner.right(), yt)],
            Stroke::new(1.3_f32, truth_col),
        );
        painter.text(
            pos2(inner.right() - 4.0, yt - 2.0),
            Align2::RIGHT_BOTTOM,
            format!("LiDAR {:+.1}°", lt.delta_deg),
            FontId::monospace(10.0),
            truth_col,
        );
    }

    let rate_pts: Vec<Pos2> = trace
        .telemetry
        .iter()
        .filter(|s| s.t_ms >= t_min)
        .map(|s| pos2(x_of(s.t_ms), y_of(s.yaw_rate_dps * 0.5)))
        .collect();
    let yaw_pts: Vec<Pos2> = trace
        .telemetry
        .iter()
        .filter(|s| s.t_ms >= t_min)
        .map(|s| pos2(x_of(s.t_ms), y_of(s.integrated_yaw_deg)))
        .collect();
    if rate_pts.len() >= 2 {
        painter.add(egui::Shape::line(rate_pts, Stroke::new(1.4_f32, rate_col)));
    }
    if yaw_pts.len() >= 2 {
        painter.add(egui::Shape::line(yaw_pts, Stroke::new(2.3_f32, yaw_col)));
    }

    pointer_t_ms(&resp, inner, t_min, t_max)
}
