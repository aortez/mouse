//! Playground controls and read-only mission overlays shared with replay.
use crate::{
    depth_view::{DROP, FLOOR, LOW},
    time_machine::{BLUE, INK, STEER},
};
use eframe::egui::{self, Align2, Color32, FontId, Painter, Pos2, RichText, Stroke, Ui, vec2};
use mouse_sim::{
    exploration::{Rejection, Strategy},
    mission::{Action, Exploration, Issue, MAX_STOPS, MissionFrame, Phase},
    occupancy::Pose,
};

const MUTED: Color32 = Color32::from_rgb(154, 178, 196);

pub struct Options {
    strategy: Strategy,
    seconds: u16,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            strategy: Strategy::Lookahead,
            seconds: 60,
        }
    }
}

pub fn status(m: &MissionFrame) -> (String, Color32) {
    let n = m.stops.len();
    let leg = if m.returning() {
        "Return home".to_owned()
    } else if m.exploration.is_some() {
        format!("Explore · Stop {n}")
    } else {
        format!("Stop {} of {n}", m.visits.len() + 1)
    };
    match m.phase {
        Phase::Draft => (
            format!("Plan · {n} {}", if n == 1 { "stop" } else { "stops" }),
            BLUE,
        ),
        Phase::Running => (leg, FLOOR),
        Phase::Settling => (format!("{leg} · Checking arrival"), STEER),
        Phase::Paused => (format!("{leg} · Paused"), LOW),
        Phase::Recovering | Phase::Held => {
            let label = if m.phase == Phase::Held {
                "Held"
            } else if m.issue == Some(Issue::Lost) {
                "Relocalizing"
            } else {
                "Rescanning"
            };
            (
                format!("{leg} · {label}"),
                if m.phase == Phase::Held { DROP } else { LOW },
            )
        }
        Phase::Finished => {
            let label = if m.return_home { "Home" } else { "Finished" };
            if m.exploration.is_some() {
                (
                    format!("Home · {} visited · {} skipped", m.reached(), m.skipped()),
                    FLOOR,
                )
            } else if m.skipped() > 0 {
                (format!("{label} · {} skipped", m.skipped()), LOW)
            } else if n == 1 {
                (format!("{label} · Stop reached"), FLOOR)
            } else {
                (format!("{label} · All {n} stops reached"), FLOOR)
            }
        }
    }
}

pub fn summary(ui: &mut Ui, m: &MissionFrame) {
    let (text, color) = status(m);
    ui.label(RichText::new(text).color(color).strong());
    if let Some(issue) = m.issue {
        ui.colored_label(LOW, issue.label());
    }
    if let Some(e) = &m.exploration {
        ui.colored_label(
            BLUE,
            format!(
                "{}   {:.1} / {} s",
                e.strategy.label(),
                e.elapsed_s,
                e.seconds
            ),
        );
    }
}

pub fn controls(
    ui: &mut Ui,
    m: &MissionFrame,
    arcs: &mut bool,
    options: &mut Options,
) -> Option<Action> {
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new("MISSION").monospace().strong().color(FLOOR));
        summary(ui, m);
        ui.separator();
        let mut command = match m.phase {
            Phase::Draft if m.stops.is_empty() => explore_controls(ui, options),
            Phase::Draft => draft_controls(ui, m),
            Phase::Finished => ui.button("New mission").clicked().then_some(Action::New),
            _ => leg_controls(ui, m),
        };
        let close = if m.phase == Phase::Finished {
            "Close mission"
        } else {
            "Cancel mission"
        };
        if ui
            .button(close)
            .on_hover_text("Esc · Clear the mission and release control.")
            .clicked()
        {
            command = Some(Action::Cancel);
        }
        ui.separator();
        ui.checkbox(arcs, "C arcs");
        command
    })
    .inner
}

fn explore_controls(ui: &mut Ui, options: &mut Options) -> Option<Action> {
    ui.label("Click the map to add stops, or");
    let start = egui::Button::new("Explore & return").fill(Color32::from_rgb(29, 101, 86));
    let selected = ui
        .add(start)
        .on_hover_text(
            "Choose new viewpoints from observed floor and reserve time for the return trip.",
        )
        .clicked();
    egui::ComboBox::from_id_salt("choice_policy")
        .selected_text(options.strategy.label())
        .show_ui(ui, |ui| {
            for s in Strategy::ALL {
                ui.selectable_value(&mut options.strategy, s, s.label());
            }
        });
    ui.add(
        egui::DragValue::new(&mut options.seconds)
            .range(10..=180)
            .suffix(" s"),
    )
    .on_hover_text("Active simulation time, including the trip home. Pauses do not count.");
    selected.then_some(Action::Explore {
        strategy: options.strategy,
        seconds: options.seconds,
    })
}

fn draft_controls(ui: &mut Ui, m: &MissionFrame) -> Option<Action> {
    let mut command = None;
    let ready = !m.stops.is_empty();
    if ui
        .add_enabled(ready, egui::Button::new("Undo stop"))
        .clicked()
    {
        command = Some(Action::Undo);
    }
    let mut home = m.return_home;
    if ui
        .checkbox(&mut home, "Return home")
        .on_hover_text("After the last stop, navigate back to the estimated position at launch.")
        .changed()
    {
        command = Some(Action::Return(home));
    }
    let start = egui::Button::new("Start mission").fill(Color32::from_rgb(29, 101, 86));
    if ui.add_enabled(ready, start).clicked() {
        command = Some(Action::Start);
    }
    if m.stops.len() == MAX_STOPS {
        ui.colored_label(LOW, "Queue full");
    } else {
        ui.label("Click the map to add stops in order.");
    }
    command
}

fn leg_controls(ui: &mut Ui, m: &MissionFrame) -> Option<Action> {
    let mut command = None;
    let localized = m.issue != Some(Issue::Uncertain);
    if m.phase.active() {
        if ui.button("Pause mission").clicked() {
            command = Some(Action::Pause);
        }
    } else {
        let label = if m.phase == Phase::Paused {
            "Resume mission"
        } else {
            "Retry leg"
        };
        if ui
            .add_enabled(localized, egui::Button::new(label))
            .clicked()
        {
            command = Some(Action::Resume);
        }
        if m.can_skip() && ui.button("Skip stop").clicked() {
            command = Some(Action::Skip);
        }
    }
    if !m.returning()
        && localized
        && ui
            .button("Return now")
            .on_hover_text(
                "Mark remaining stops as skipped and plan a route to the launch position.",
            )
            .clicked()
    {
        command = Some(Action::Home);
    }
    command
}

fn marker(m: &MissionFrame, i: usize) -> (String, &'static str, Color32) {
    let home = i == m.stops.len();
    let label = if home {
        "H".into()
    } else {
        (i + 1).to_string()
    };
    let (state, color) = if let Some(v) = m.visits.get(i) {
        if v.skipped {
            ("Skipped", LOW)
        } else {
            ("Reached", FLOOR)
        }
    } else if m.visits.len() == i && m.phase != Phase::Draft {
        match m.phase {
            Phase::Recovering => ("Retry", LOW),
            Phase::Held => ("Held", DROP),
            Phase::Paused => ("Paused", LOW),
            Phase::Settling => ("Checking", STEER),
            _ => ("Active", Color32::WHITE),
        }
    } else if home {
        ("Home", STEER)
    } else {
        ("Queued", BLUE)
    };
    (label, state, color)
}

pub fn inspector(ui: &mut Ui, m: &MissionFrame, pose: Pose) {
    let home = m.home.unwrap_or([pose.x_m, pose.y_m]);
    if let Some(e) = &m.exploration {
        decision_panel(ui, e);
    }
    ui.horizontal_wrapped(|ui| {
        ui.strong(format!("{} / {} reached", m.reached(), m.stops.len()));
        ui.colored_label(
            MUTED,
            format!("{} detours   {} retries", m.reroutes, m.recoveries),
        );
    });
    egui::ScrollArea::vertical()
        .id_salt("mission_queue")
        .max_height(if m.exploration.is_some() { 98. } else { 152. })
        .stick_to_bottom(m.exploration.is_some())
        .show(ui, |ui| {
            let goals = m.stops.iter().copied().chain(m.return_home.then_some(home));
            for (i, [x, y]) in goals.enumerate() {
                let (label, state, color) = marker(m, i);
                let (rect, row) =
                    ui.allocate_exact_size(vec2(ui.available_width(), 21.), egui::Sense::hover());
                if let Some(issue) = m.visits.get(i).and_then(|v| v.issue) {
                    row.on_hover_text(issue.label());
                }
                let p = ui.painter();
                if i == m.visits.len() && m.phase != Phase::Draft {
                    p.rect_filled(rect, 3., color.gamma_multiply(0.1));
                }
                let left = rect.left_center();
                p.text(
                    left + vec2(6., 0.),
                    Align2::LEFT_CENTER,
                    label,
                    FontId::monospace(12.),
                    color,
                );
                p.text(
                    left + vec2(34., 0.),
                    Align2::LEFT_CENTER,
                    format!("{x:+.2}   {y:+.2} m"),
                    FontId::monospace(12.),
                    MUTED,
                );
                p.text(
                    rect.right_center() - vec2(6., 0.),
                    Align2::RIGHT_CENTER,
                    state,
                    FontId::proportional(12.),
                    color,
                );
            }
        });
    if m.issue == Some(Issue::Uncertain) {
        ui.colored_label(
            LOW,
            "Position too uncertain. Cancel and choose Full fusion to restart.",
        );
    } else if m.phase == Phase::Held {
        ui.colored_label(LOW, "Motion stopped. Clear the problem before retrying.");
    } else if m.phase == Phase::Finished && m.return_home {
        ui.label(format!(
            "Actual distance to home   {:.0} mm",
            (home[0] - pose.x_m).hypot(home[1] - pose.y_m) * 1000.
        ));
    }
    ui.separator();
}

fn decision_panel(ui: &mut Ui, e: &Exploration) {
    let plan = &e.decision;
    if let Some(reason) = e.ending {
        ui.colored_label(STEER, reason.label());
    } else if let Some(v) = plan.chosen() {
        let next = v
            .follow
            .map_or(String::new(), |id| format!("  ·  Next {id}?"));
        ui.horizontal_wrapped(|ui| {
            ui.strong(format!("Chosen   {}{next}", v.id));
            ui.colored_label(LOW, format!("+{:.2} m² predicted", v.gain_m2));
        });
    }
    if !plan.choices.is_empty() && (e.ending.is_none() || plan.selected.is_none()) {
        ui.colored_label(MUTED, "At decision   ·   area / travel / score");
        for item in &plan.choices {
            let color = if Some(item.id) == plan.selected {
                FLOOR
            } else if item.rejected.is_some() {
                LOW
            } else {
                BLUE
            };
            let detail = match item.rejected {
                Some(Rejection::Budget) => "Too little time".to_owned(),
                Some(Rejection::Outbound) => "Route blocked".to_owned(),
                Some(Rejection::Return) => "No route home".to_owned(),
                None => format!("{:>5.1} s   {:>5.2}", item.travel_s, item.score),
            };
            let mut tooltip = format!(
                "Map target  {:+.2}  {:+.2} m",
                item.target[0], item.target[1]
            );
            if !matches!(item.rejected, Some(Rejection::Outbound | Rejection::Return)) {
                tooltip.push_str(&format!(
                    "\nMinimum map clearance  {:.2} m\nHome from target  ~{:.1} s",
                    item.clearance_m, item.home_s
                ));
            }
            ui.label(
                RichText::new(format!("{}    {:.2} m²    {detail}", item.id, item.gain_m2))
                    .monospace()
                    .color(color),
            )
            .on_hover_text(tooltip);
        }
    }
    if e.ending.is_none()
        && let Some(v) = plan.chosen()
    {
        ui.horizontal_wrapped(|ui| {
            ui.colored_label(LOW, "Forecast");
            if v.follow.is_some() {
                ui.colored_label(BLUE, "– – Possible next");
            }
            ui.colored_label(STEER, "– – Home");
        });
    }
    if let Some(t) = e.home_s
        && t > 0.
    {
        ui.colored_label(STEER, format!("Home from here   ~{t:.1} s"));
    }
    if e.forecast_m2 > 0. {
        ui.colored_label(MUTED, format!("Seen at stops   {:.2} / {:.2} m² forecast", e.observed_m2, e.forecast_m2))
            .on_hover_text("Predicted cells classified as floor or obstacle by each confirmed arrival. Forecasts can overlap between stops.");
    }
    ui.separator();
}

/// A frozen decision overlay. The primary route and steering arcs are drawn on top.
pub fn forecast(p: &Painter, m: &MissionFrame, project: impl Fn(f64, f64) -> Pos2) {
    let Some(e) = &m.exploration else { return };
    if e.ending.is_some() {
        return;
    }
    let plan = &e.decision;
    let half = plan.cell_m * 0.5;
    for &[x, y] in &plan.forecast {
        let r = egui::Rect::from_two_pos(project(x - half, y - half), project(x + half, y + half));
        p.rect_filled(
            r.shrink(0.25),
            0.,
            Color32::from_rgba_unmultiplied(255, 185, 72, 53),
        );
    }
    for (path, color) in [(&plan.return_route, STEER), (&plan.follow_route, BLUE)] {
        let pts: Vec<_> = path.iter().map(|&[x, y]| project(x, y)).collect();
        if pts.len() > 1 {
            p.extend(egui::Shape::dashed_line(
                &pts,
                Stroke::new(1.8_f32, color),
                6.,
                5.,
            ));
        }
    }
    for v in &plan.choices {
        if Some(v.id) == plan.selected {
            continue;
        }
        let at = project(v.target[0], v.target[1]);
        let color = if v.rejected.is_some() { LOW } else { BLUE };
        p.circle(at, 10., INK, Stroke::new(1.3_f32, color));
        p.text(
            at,
            Align2::CENTER_CENTER,
            v.id,
            FontId::monospace(12.),
            color,
        );
    }
}

/// Future stops are labels only. The route is computed afresh for each leg.
pub fn paint(p: &Painter, m: &MissionFrame, estimate: Pose, project: impl Fn(f64, f64) -> Pos2) {
    let home = m.home.unwrap_or([estimate.x_m, estimate.y_m]);
    let goals = m.stops.iter().copied().chain(m.return_home.then_some(home));
    for (i, [x, y]) in goals.enumerate() {
        let (mut label, _, color) = marker(m, i);
        let anchor = project(x, y);
        let active = i == m.visits.len() && m.phase != Phase::Draft;
        if active
            && !m.returning()
            && let Some(id) = m.exploration.as_ref().and_then(|e| e.decision.selected)
        {
            label = id.to_string();
        }
        let center = if active || i == m.stops.len() || m.visits.get(i).is_some() {
            let dir = if i == m.stops.len() { 1. } else { -1. };
            let q = anchor + vec2(20., dir * 21.);
            p.line_segment([anchor, q], Stroke::new(1.3_f32, color));
            p.circle(anchor, 3., color, Stroke::new(1.0_f32, INK));
            q
        } else {
            anchor
        };
        p.circle_filled(center, 12.5, INK);
        p.circle(
            center,
            10.,
            if active { color } else { INK },
            Stroke::new(1.7_f32, color),
        );
        p.text(
            center,
            Align2::CENTER_CENTER,
            label,
            FontId::monospace(12.),
            if active { INK } else { color },
        );
    }
}
