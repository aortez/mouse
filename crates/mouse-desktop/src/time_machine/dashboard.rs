//! Keep just the scorecards. A click regenerates each synchronized replay.
use super::trials::{self, Case, PROFILES, Profile, ResultRow, Score, Totals, Verdict};
use super::*;
use egui::{Align, Align2, FontId, Layout, Rect, Sense, Stroke, StrokeKind, Ui, pos2, vec2};
use std::sync::mpsc::{self, Receiver};

const PANEL: Color32 = Color32::from_rgb(18, 33, 46);
const LINE: Color32 = Color32::from_rgb(43, 65, 79);
const WHITE: Color32 = Color32::from_rgb(231, 241, 247);

#[derive(Default, PartialEq)]
enum Filter {
    #[default]
    All,
    Failures,
    CandidateFailures,
    Diverged,
}

impl Filter {
    fn includes(&self, row: &ResultRow) -> bool {
        match self {
            Self::All => true,
            Self::Failures => row.scores.iter().any(|s| !s.verdict.success()),
            Self::CandidateFailures => !row.scores.last().unwrap().verdict.success(),
            Self::Diverged => row.split_ms.is_some(),
        }
    }
}

#[derive(Default)]
pub(super) struct Dashboard {
    navigation: bool,
    rows: Vec<ResultRow>,
    pending: Option<Receiver<ResultRow>>,
    filter: Filter,
    interrupted: bool,
}

impl Dashboard {
    fn count(&self) -> usize {
        trials::scenarios(self.navigation).len() * PROFILES.len()
    }

    fn start(&mut self) {
        let navigation = self.navigation;
        self.rows.clear();
        let (send, recv) = mpsc::channel();
        self.pending = Some(recv);
        self.interrupted = false;
        std::thread::spawn(move || {
            for case in trials::suite(navigation) {
                if send.send(case.run().result).is_err() {
                    break;
                }
            }
        });
    }

    pub fn show(&mut self, ui: &mut Ui) -> Option<Case> {
        if self.rows.is_empty() && self.pending.is_none() && !self.interrupted {
            self.start();
        }
        if let Some(recv) = &self.pending {
            loop {
                match recv.try_recv() {
                    Ok(row) => self.rows.push(row),
                    Err(mpsc::TryRecvError::Disconnected) => {
                        self.interrupted = self.rows.len() != self.count();
                        self.pending = None;
                        break;
                    }
                    Err(mpsc::TryRecvError::Empty) => {
                        ui.ctx()
                            .request_repaint_after(std::time::Duration::from_millis(40));
                        break;
                    }
                }
            }
        }

        egui::CentralPanel::default()
            .frame(
                egui::Frame::new()
                    .fill(INK)
                    .inner_margin(egui::Margin::symmetric(24, 16)),
            )
            .show_inside(ui, |ui| {
                egui::ScrollArea::both()
                    .auto_shrink([false, false])
                    .show(ui, |ui| self.contents(ui))
                    .inner
            })
            .inner
    }

    fn contents(&mut self, ui: &mut Ui) -> Option<Case> {
        ui.set_min_width(ui.available_width().max(948.));
        ui.horizontal(|ui| {
            ui.label(
                RichText::new("Obstacle trials")
                    .size(25.)
                    .color(WHITE)
                    .strong(),
            );
            ui.separator();
            let mut nav = self.navigation;
            ui.selectable_value(&mut nav, false, "Braking");
            ui.selectable_value(&mut nav, true, "Navigation");
            if nav != self.navigation {
                self.navigation = nav;
                self.filter = Filter::All;
                self.start();
                ui.ctx().request_repaint();
            }
            ui.separator();
            ui.label(mono(
                format!(
                    "D03   /   {} OF {} {}",
                    self.rows.len(),
                    self.count(),
                    if self.navigation { "TRIOS" } else { "PAIRS" }
                ),
                FLOOR,
            ));
            if self.interrupted {
                ui.colored_label(DROP, "Run interrupted");
            }
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if self.pending.is_some() {
                    ui.spinner();
                } else if ui
                    .add_sized([116., 28.], egui::Button::new("Run again"))
                    .clicked()
                {
                    self.start();
                    ui.ctx().request_repaint();
                }
            });
        });
        ui.add_space(5.);
        ui.colored_label(
            DIM,
            if self.navigation {"A and B drive straight until braking. C steers using LiDAR and depth. Each run needs 25 mm of clearance over the full course."}
            else {"Same start, wheel requests and seed. B also checks straight openings against the D03 outline and matches depth to IMU tilt."},
        );
        ui.add_space(15.);
        summary(ui, &self.rows, self.navigation);
        ui.add_space(17.);
        ui.horizontal(|ui| {
            ui.label(mono("SHOW", DIM));
            ui.selectable_value(
                &mut self.filter,
                Filter::All,
                if self.navigation {
                    "All runs"
                } else {
                    "All pairs"
                },
            );
            ui.selectable_value(&mut self.filter, Filter::Failures, "Any failure");
            ui.selectable_value(
                &mut self.filter,
                Filter::CandidateFailures,
                if self.navigation {
                    "C failed"
                } else {
                    "B failed"
                },
            );
            ui.selectable_value(&mut self.filter, Filter::Diverged, "Different commands");
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if self.rows.len() == self.count()
                    && !self.rows.iter().any(|r| self.filter.includes(r))
                {
                    ui.label(mono("No results match this filter", FLOOR));
                } else {
                    if self.navigation {
                        ui.label(mono("A   /   B   /   C", STEER));
                        ui.label("Select a trio to replay");
                    } else {
                        ui.label(mono("A  LEFT   /   B  RIGHT", FLOOR));
                        ui.label("Select a pair to replay");
                    }
                }
            });
        });
        ui.add_space(8.);
        let pick = self.matrix(ui);
        ui.add_space(12.);
        ui.horizontal_wrapped(|ui| {
            if self.navigation {
                ui.colored_label(DROP, "Hit  /  Tight");
                ui.colored_label(DIM, "Contact or under 25 mm");
                ui.separator();
                ui.colored_label(LOW, "Block  /  Short");
                ui.colored_label(DIM, "Objective incomplete");
                ui.separator();
                ui.colored_label(FLOOR, "Pass  /  Exit  /  Stop");
                ui.colored_label(DIM, "Objective met");
                return;
            }
            ui.colored_label(DROP, "Miss");
            ui.colored_label(DIM, "Contact before a veto");
            ui.separator();
            ui.colored_label(LOW, "Block");
            ui.colored_label(DIM, "Stop on a passable route");
            ui.separator();
            ui.colored_label(FLOOR, "Stop  /  Pass  /  Resume");
            ui.colored_label(DIM, "Objective met");
        });
        pick
    }

    fn matrix(&self, ui: &mut Ui) -> Option<Case> {
        let mut pick = None;
        let width = ui.available_width();
        let label_w = (width * 0.20).clamp(198., 260.);
        let stride = (width - label_w) / PROFILES.len() as f32;
        let (header, _) = ui.allocate_exact_size(vec2(width, 42.), Sense::hover());
        let p = ui.painter();
        p.text(
            header.left_center(),
            Align2::LEFT_CENTER,
            "SCENARIO   /   GOAL",
            FontId::monospace(12.),
            DIM,
        );
        for (i, profile) in PROFILES.iter().enumerate() {
            let center = pos2(
                header.left() + label_w + (i as f32 + 0.5) * stride,
                header.center().y,
            );
            p.text(
                center - vec2(0., 9.),
                Align2::CENTER_CENTER,
                profile.name,
                FontId::proportional(15.),
                WHITE,
            );
            p.text(
                center + vec2(0., 9.),
                Align2::CENTER_CENTER,
                profile.caption(),
                FontId::monospace(11.),
                DIM,
            );
        }
        let scenarios = trials::scenarios(self.navigation);
        let h = ((ui.available_height() - 60.) / scenarios.len() as f32).clamp(40., 65.);
        for (i, scenario) in scenarios.iter().enumerate() {
            let (line, _) = ui.allocate_exact_size(vec2(width, h), Sense::hover());
            let p = ui.painter();
            p.hline(line.x_range(), line.top(), Stroke::new(1.0_f32, LINE));
            p.text(
                line.left_center() - vec2(0., 7.),
                Align2::LEFT_CENTER,
                scenario.label(),
                FontId::proportional(15.),
                WHITE,
            );
            p.text(
                line.left_center() + vec2(0., 10.),
                Align2::LEFT_CENTER,
                scenario.objective(),
                FontId::proportional(11.5),
                DIM,
            );
            for j in 0..PROFILES.len() {
                let rect = Rect::from_min_size(
                    pos2(line.left() + label_w + j as f32 * stride, line.top()),
                    vec2(stride, h),
                )
                .shrink2(vec2(3., 3.));
                let Some(row) = self
                    .rows
                    .get(i * PROFILES.len() + j)
                    .filter(|r| self.filter.includes(r))
                else {
                    ui.painter()
                        .rect_filled(rect, 4., Color32::from_rgb(15, 26, 36));
                    continue;
                };
                if trial_button(ui, rect, row) {
                    pick = Some(row.case);
                }
            }
        }
        pick
    }
}

impl Profile {
    fn caption(&self) -> String {
        if self.angle_deg != 0. && self.lidar_delay_ms != 0 {
            "All four".to_owned()
        } else if self.angle_deg != 0. {
            format!("{:+.0}° yaw", self.angle_deg)
        } else if self.lidar_delay_ms != 0 {
            format!("{} ms LiDAR", self.lidar_delay_ms)
        } else if self.slip_std_mps != 0. {
            format!("{:.3} m/s", self.slip_std_mps)
        } else {
            format!("{:.2} m/s", self.speed_mps)
        }
    }
}

impl Case {
    pub fn settings(self) -> String {
        let p = self.profile;
        format!(
            "{:.2} m/s   ·   {:+.0}°   ·   LiDAR {} ms   ·   Slip {:.3} m/s   ·   Seed {}",
            p.speed_mps, p.angle_deg, p.lidar_delay_ms, p.slip_std_mps, self.seed
        )
    }
}

fn trial_button(ui: &mut Ui, rect: Rect, row: &ResultRow) -> bool {
    let id = format!("{} · {}", row.case.scenario.label(), row.case.profile.name);
    let response = ui.interact(rect, ui.id().with(&id), Sense::click());
    response.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Button, true, &id));
    let p = ui.painter();
    for (i, s) in row.scores.iter().enumerate() {
        let (label, color, bg) = match s.verdict {
            Verdict::TooClose => ("Tight", DROP, Color32::from_rgb(65, 31, 44)),
            Verdict::Missed | Verdict::Contact => (
                if s.verdict == Verdict::Missed {
                    "Miss"
                } else {
                    "Hit"
                },
                DROP,
                Color32::from_rgb(65, 31, 44),
            ),
            Verdict::Blocked | Verdict::Incomplete => (
                if s.verdict == Verdict::Blocked {
                    "Block"
                } else {
                    "Short"
                },
                LOW,
                Color32::from_rgb(61, 46, 30),
            ),
            v => (
                match v {
                    Verdict::Stopped => "Stop",
                    Verdict::Passed => "Pass",
                    _ if s.navigation.is_some() => "Exit",
                    _ => "Resume",
                },
                FLOOR,
                Color32::from_rgb(16, 53, 54),
            ),
        };
        let width = rect.width() / row.scores.len() as f32;
        let half = Rect::from_min_size(
            rect.min + vec2(width * i as f32, 0.),
            vec2(width, rect.height()),
        )
        .shrink2(vec2(0.75, 0.));
        p.rect_filled(half, 3., bg);
        p.text(
            half.center(),
            Align2::CENTER_CENTER,
            label,
            FontId::proportional(if width < 46. { 11.5 } else { 13. }),
            color,
        );
    }
    if response.hovered() || response.has_focus() {
        p.rect_stroke(rect, 4., Stroke::new(1.5_f32, WHITE), StrokeKind::Outside);
    }
    response
        .on_hover_cursor(egui::CursorIcon::PointingHand)
        .on_hover_ui(|ui| {
            ui.strong(id);
            ui.label(row.case.settings());
            for (name, score) in ["A", "B", "C"].into_iter().zip(&row.scores) {
                ui.label(mono(format!("{name}   {}", describe(score)), WHITE));
            }
            ui.colored_label(FLOOR, "Open in Sensor time machine");
        })
        .clicked()
}

fn describe(score: &Score) -> String {
    let mut info = format!(
        "{}  ·  {:.0} mm driven",
        score.verdict.label(),
        score.travel_mm
    );
    if let Some(nav) = score.navigation {
        info += &format!("  ·  {:.1} mm min gap", nav.min_gap_mm);
        if let Some(ms) = nav.finish_ms {
            info += &format!("  ·  goal {}", seconds(ms));
        }
    }
    if let Some(ms) = score.stop_ms {
        info += &format!("  ·  veto {}", seconds(ms));
    }
    if let Some(ms) = score.contact_ms {
        info += &format!("  ·  contact {}", seconds(ms));
    }
    if let Some(mm) = score.settled_gap_mm {
        info += &format!("  ·  {mm:.0} mm left");
    }
    if let Some(gaps) = score.closest_sides {
        info += &format!(
            "  ·  min side gap {:.1} mm",
            gaps.left_mm.min(gaps.right_mm)
        );
    }
    if let Some(ms) = score.floor_confirmed_ms {
        info += &format!("  ·  floor confirmed {}", seconds(ms));
    }
    info
}

fn summary(ui: &mut Ui, rows: &[ResultRow], navigation: bool) {
    let width = ui.available_width();
    let label = (width * 0.20).clamp(198., 260.);
    let col = (width - label) / 6.;
    let headers = if navigation {
        [
            (
                "Success",
                "Objective completed, without contact or a clearance violation.",
            ),
            (
                "Contact rate",
                "Any CAD contact during the run, including settling.",
            ),
            (
                "Under 25 mm",
                "Runs below the minimum CAD clearance, including contacts.",
            ),
            (
                "Crossings",
                "Clear doorway, slalom, corner and passage runs.",
            ),
            (
                "Recoveries",
                "Entered the blind alley, stopped and backed clear.",
            ),
            (
                "Min gap",
                "Smallest ground-truth clearance between the CAD outline and solids at any recorded tick.",
            ),
        ]
    } else {
        [
            (
                "Success",
                "All objectives met, including recovery after missing scans.",
            ),
            (
                "Contact rate",
                "Percentage of runs with any CAD contact or loss of support. Each run counts once.",
            ),
            (
                "Missed hazards",
                "Contact before a translation veto on a hazardous approach.",
            ),
            (
                "False stops",
                "Any veto on a passable route through the doorway, rug or ramp.",
            ),
            (
                "Crossings",
                "Passable routes fully cleared without a veto or contact.",
            ),
            (
                "Min gap",
                "Smallest measurable CAD gap after settling on successful stops. Probed along the requested arc up to 500 mm.",
            ),
        ]
    };
    let (header, _) = ui.allocate_exact_size(vec2(width, 24.), Sense::hover());
    let x = |i: usize| header.left() + label + (i as f32 + 0.5) * col;
    ui.painter().text(
        header.left_center(),
        Align2::LEFT_CENTER,
        "CONTROLLER",
        FontId::monospace(12.),
        DIM,
    );
    for (i, (title, tip)) in headers.iter().enumerate() {
        let center = pos2(x(i), header.center().y);
        ui.painter().text(
            center,
            Align2::CENTER_CENTER,
            title,
            FontId::proportional(13.),
            DIM,
        );
        ui.interact(
            Rect::from_center_size(center, vec2(col, 24.)),
            ui.id().with(title),
            Sense::hover(),
        )
        .on_hover_text(*tip);
    }
    for (side, (name, color)) in [
        ("A   LiDAR Reflex", BLUE),
        ("B   Reflex + depth", FLOOR),
        ("C   Local steering", STEER),
    ]
    .into_iter()
    .take(if navigation { 3 } else { 2 })
    .enumerate()
    {
        let t = Totals::of(rows, side);
        let fraction = |n: usize, d: usize| {
            if d == 0 {
                "—".into()
            } else {
                format!("{n} / {d}")
            }
        };
        let warn = |n| if n > 0 { DROP } else { WHITE };
        let (r, _) = ui.allocate_exact_size(vec2(width, 48.), Sense::hover());
        let p = ui.painter();
        p.rect_filled(r, 6., PANEL);
        p.rect_filled(Rect::from_min_size(r.min, vec2(4., r.height())), 2., color);
        p.text(
            r.left_center() + vec2(14., 0.),
            Align2::LEFT_CENTER,
            name,
            FontId::proportional(16.),
            color,
        );
        let rate = if t.runs > 0 {
            format!(
                "{:.0}%  ({})",
                100. * t.contacts as f64 / t.runs as f64,
                t.contacts
            )
        } else {
            "—".into()
        };
        let values = if navigation {
            let completions = rows
                .iter()
                .filter(|row| {
                    !matches!(
                        row.case.scenario,
                        trials::Scenario::DeadEnd | trials::Scenario::BlockedRamp
                    )
                })
                .count();
            let recoveries = rows
                .iter()
                .filter(|row| row.case.scenario == trials::Scenario::DeadEnd)
                .count();
            let n = t.navigation.unwrap_or_default();
            [
                (fraction(t.successes, t.runs), color),
                (rate, warn(t.contacts)),
                (fraction(n.below_buffer, t.runs), warn(n.below_buffer)),
                (fraction(n.completions, completions), WHITE),
                (fraction(n.recoveries, recoveries), WHITE),
                (
                    if t.runs == 0 {
                        "—".into()
                    } else {
                        format!("{:.1} mm", n.min_gap_mm)
                    },
                    WHITE,
                ),
            ]
        } else {
            [
                (fraction(t.successes, t.runs), color),
                (rate, warn(t.contacts)),
                (fraction(t.missed, t.hazards), warn(t.missed)),
                (
                    fraction(t.blocked, t.passable),
                    if t.blocked > 0 { LOW } else { WHITE },
                ),
                (fraction(t.passed, t.passable), WHITE),
                (
                    t.min_settled_gap_mm
                        .map_or_else(|| "—".into(), |gap| format!("{gap:.0} mm")),
                    WHITE,
                ),
            ]
        };
        for (i, (value, ink)) in values.into_iter().enumerate() {
            let center = pos2(x(i), r.center().y);
            p.vline(
                x(i) - col / 2.,
                r.shrink(10.).y_range(),
                Stroke::new(1.0_f32, LINE),
            );
            p.text(
                center,
                Align2::CENTER_CENTER,
                value,
                FontId::monospace(16.),
                ink,
            );
        }
    }
}
