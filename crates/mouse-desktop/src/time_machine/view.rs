//! Playback uses recorded virtual time, including single scans and settle scans.
use super::*;
use egui::{Align, Align2, FontId, Key, Layout, Margin, Rect, Sense, Stroke, Ui, pos2, vec2};

pub(super) struct Viewer {
    drive: History,
    source: Source,
    side: usize,
    together: bool,
    editing_ray: bool,
    player: Player,
    scene: scene::Scene,
    navigation_scene: scene::Scene,
    ray: Option<usize>,
}

enum Source {
    Drive,
    Example(Example, History),
    Dashboard,
    Trial(Box<trials::Replay>),
}

impl Source {
    // All simulated controllers share the same fixed-tick clock.
    fn recording<'a>(
        &'a self,
        drive: &'a History,
    ) -> Option<(&'a VecDeque<Frame>, Option<&'a trials::Replay>)> {
        match self {
            Self::Drive => Some((&drive.frames, None)),
            Self::Example(_, history) => Some((&history.frames, None)),
            Self::Dashboard => None,
            Self::Trial(pair) => Some((&pair.histories[0].frames, Some(pair))),
        }
    }
}

struct Player {
    index: usize,
    playing: bool,
    speed: f64,
    elapsed_ms: f64,
}

impl Player {
    fn new(index: usize) -> Self {
        Self {
            index,
            playing: false,
            speed: 1.,
            elapsed_ms: 0.,
        }
    }
    fn seek(&mut self, index: usize) {
        self.index = index;
        self.playing = false;
        self.elapsed_ms = 0.;
    }
    fn toggle(&mut self, last: usize) {
        if self.index == last {
            self.seek(0);
        }
        self.playing = !self.playing;
    }
    fn advance(&mut self, frames: &VecDeque<Frame>, dt: f64) {
        if !self.playing || !dt.is_finite() || dt <= 0. {
            return;
        }
        self.elapsed_ms += dt.min(0.1) * self.speed * 1000.;
        while let Some(next) = frames.get(self.index + 1) {
            let delta = next.ms.saturating_sub(frames[self.index].ms) as f64;
            if self.elapsed_ms < delta {
                return;
            }
            self.elapsed_ms -= delta;
            self.index += 1;
        }
        self.seek(frames.len() - 1);
    }

    fn keyboard(&mut self, ui: &Ui, last: usize) -> bool {
        ui.input_mut(|i| {
            if i.consume_key(egui::Modifiers::NONE, Key::Escape) {
                return true;
            }
            if i.consume_key(egui::Modifiers::NONE, Key::Space) {
                self.toggle(last);
            }
            let (modifiers, stride) = if i.modifiers.shift {
                (egui::Modifiers::SHIFT, 5)
            } else {
                (egui::Modifiers::NONE, 1)
            };
            if i.consume_key(modifiers, Key::Home) {
                self.seek(0);
            }
            if i.consume_key(modifiers, Key::End) {
                self.seek(last);
            }
            if i.consume_key(modifiers, Key::ArrowLeft) {
                self.seek(self.index.saturating_sub(stride));
            }
            if i.consume_key(modifiers, Key::ArrowRight) {
                self.seek((self.index + stride).min(last));
            }
            false
        })
    }

    fn timeline(&mut self, ui: &mut Ui, frames: &VecDeque<Frame>, pair: Option<&trials::Replay>) {
        let last = frames.len() - 1;
        ui.horizontal_wrapped(|ui| {
            if ui.button("Start").clicked() {
                self.seek(0);
            }
            if ui
                .button("◀")
                .on_hover_text("Previous tick · Left")
                .clicked()
            {
                self.seek(self.index.saturating_sub(1));
            }
            if ui
                .button(if self.playing { "Pause" } else { "Play" })
                .on_hover_text("Space")
                .clicked()
            {
                self.toggle(last);
            }
            if ui.button("▶").on_hover_text("Next tick · Right").clicked() {
                self.seek((self.index + 1).min(last));
            }
            if ui.button("End").clicked() {
                self.seek(last);
            }
            ui.separator();
            for rate in [0.25, 0.5, 1., 2.] {
                ui.selectable_value(&mut self.speed, rate, format!("{rate}×"));
            }
            ui.separator();
            ui.label(mono(
                format!(
                    "{} / {}",
                    seconds(frames[self.index].ms),
                    seconds(frames[last].ms)
                ),
                Color32::WHITE,
            ));
            ui.label(mono(format!("{} of {}", self.index + 1, last + 1), DIM));
            if ui.available_width() > 370. {
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    ui.label(mono(
                        "Space  play   ·   ← →  step   ·   Shift  5 ticks",
                        DIM,
                    ));
                });
            }
        });
        self.scrubber(ui, frames, pair);
        if let Some(trial) = pair {
            let result = &trial.result;
            let (a, b) = (&result.scores[0], &result.scores[1]);
            let c = result.scores.get(2);
            let nav = c.and_then(|s| s.navigation);
            ui.horizontal_wrapped(|ui| {
                ui.label(mono("EVENTS", DIM));
                for (name, color, ms) in [
                    ("Split", LOW, result.split_ms),
                    ("A stop", BLUE, a.stop_ms),
                    ("A contact", DROP, a.contact_ms),
                    ("B floor", FLOOR, b.floor_confirmed_ms),
                    ("B side gaps", FLOOR, b.closest_sides.map(|gap| gap.ms)),
                    ("B stop", FLOOR, b.stop_ms),
                    ("B contact", DROP, b.contact_ms),
                    ("C steer", STEER, nav.and_then(|n| n.steer_ms)),
                    ("C brake", DROP, c.and_then(|s| s.stop_ms)),
                    ("C reverse", STEER, nav.and_then(|n| n.reverse_ms)),
                    ("C closest", STEER, nav.map(|n| n.closest_ms)),
                    ("C goal", FLOOR, nav.and_then(|n| n.finish_ms)),
                    ("C contact", DROP, c.and_then(|s| s.contact_ms)),
                ] {
                    if let Some(ms) = ms
                        && ui
                            .button(mono(format!("{name}  {}", seconds(ms)), color))
                            .clicked()
                    {
                        self.seek(frames.partition_point(|f| f.ms < ms));
                    }
                }
                if result.split_ms.is_none() {
                    ui.label(mono("Same commands", DIM));
                }
            });
            return;
        }
        ui.horizontal_wrapped(|ui| {
            ui.label(mono("FIRST IN VIEW", DIM))
                .on_hover_text("First sightings and vetoes within the retained window");
            let mut any = false;
            for (rear, name) in [(false, "Front"), (true, "Rear")] {
                for (drop, label, color) in [(false, "low", LOW), (true, "drop", DROP)] {
                    let index = frames.iter().position(|f| {
                        f.sensor(rear).is_some_and(|h| {
                            h.available
                                && if drop {
                                    !h.drop_points.is_empty()
                                } else {
                                    !h.low_points.is_empty()
                                }
                        })
                    });
                    if let Some(i) = index {
                        any = true;
                        if ui
                            .button(mono(
                                format!("{name} {label}  {}", seconds(frames[i].ms)),
                                color,
                            ))
                            .on_hover_text(
                                "First confirmed three-frame observation in this recording",
                            )
                            .clicked()
                        {
                            self.seek(i);
                        }
                    }
                }
            }
            for (label, color, index) in [
                (
                    "Route",
                    FLOOR,
                    frames.iter().position(|f| {
                        f.destination
                            .as_ref()
                            .is_some_and(|d| d.status == mouse_sim::destination::Status::Driving)
                    }),
                ),
                (
                    "Detour",
                    STEER,
                    (1..frames.len()).find(|&i| {
                        let (Some(before), Some(after)) =
                            (&frames[i - 1].destination, &frames[i].destination)
                        else {
                            return false;
                        };
                        after.reroutes > before.reroutes
                    }),
                ),
                (
                    "Recovery",
                    LOW,
                    frames.iter().position(|f| {
                        f.mission
                            .as_ref()
                            .is_some_and(|m| m.phase == mouse_sim::mission::Phase::Recovering)
                    }),
                ),
                (
                    "Held",
                    LOW,
                    frames.iter().position(|f| {
                        f.mission
                            .as_ref()
                            .is_some_and(|m| m.phase == mouse_sim::mission::Phase::Held)
                    }),
                ),
                (
                    "Home leg",
                    STEER,
                    frames
                        .iter()
                        .position(|f| f.mission.as_ref().is_some_and(|m| m.returning())),
                ),
                (
                    "Result",
                    BLUE,
                    frames.iter().position(|f| {
                        f.mission
                            .as_ref()
                            .is_some_and(|m| m.phase == mouse_sim::mission::Phase::Finished)
                            || f.destination.as_ref().is_some_and(|d| !d.status.active())
                    }),
                ),
                ("Depth stop", LOW, first_depth_stop(frames)),
                ("Controller stop", BLUE, first_stop(frames, false)),
                (
                    "Contact",
                    DROP,
                    (1..frames.len()).find(|&i| frames[i].contacts > frames[i - 1].contacts),
                ),
            ] {
                if let Some(i) = index {
                    any = true;
                    if ui
                        .button(mono(format!("{label}  {}", seconds(frames[i].ms)), color))
                        .clicked()
                    {
                        self.seek(i);
                    }
                }
            }
            if !any {
                ui.label("No confirmed hazards, stops or contacts in this window.");
            }
        });
    }

    fn scrubber(&mut self, ui: &mut Ui, frames: &VecDeque<Frame>, pair: Option<&trials::Replay>) {
        let (rect, response) = ui.allocate_exact_size(
            vec2(
                ui.available_width(),
                if pair.is_some_and(|p| p.histories.len() == 3) {
                    85.
                } else {
                    68.
                },
            ),
            Sense::click_and_drag(),
        );
        let p = ui.painter_at(rect);
        let left = rect.left() + 92.;
        let width = (rect.width() - 104.).max(1.);
        let start = frames[0].ms;
        let span = frames.back().unwrap().ms.saturating_sub(start).max(1);
        let x = |ms: u64| left + ms.saturating_sub(start) as f32 / span as f32 * width;
        if (response.clicked() || response.dragged())
            && let Some(pos) = response.interact_pointer_pos()
        {
            let ms = start + (((pos.x - left) / width).clamp(0., 1.) * span as f32).round() as u64;
            let i = frames.partition_point(|f| f.ms < ms).min(frames.len() - 1);
            let prev = i.saturating_sub(1);
            self.seek(
                if frames[prev].ms.abs_diff(ms) < frames[i].ms.abs_diff(ms) {
                    prev
                } else {
                    i
                },
            );
        }
        let tick_ms = (FIXED_STEP_S * 1000.).round() as u64;
        let tracks = if let Some(pair) = pair {
            ["A · LiDAR", "B · Depth", "C · Steering"]
                .into_iter()
                .zip(pair.histories.iter().map(|h| &h.frames))
                .collect::<Vec<_>>()
        } else {
            vec![("Controller", frames), ("Shadow", frames)]
        };
        for (n, (label, frames)) in tracks.into_iter().enumerate() {
            let y = rect.top() + 26. + n as f32 * 17.;
            p.text(
                pos2(rect.left(), y),
                Align2::LEFT_CENTER,
                label,
                FontId::monospace(11.),
                DIM,
            );
            let strip = |a, b| Rect::from_min_max(pos2(a, y - 5.), pos2(b, y + 5.));
            p.rect_filled(strip(left, left + width), 2., Color32::from_rgb(38, 56, 72));
            for (i, f) in frames.iter().enumerate() {
                if pair.is_none() && n == 1 && f.navigating() {
                    continue;
                }
                if pair.is_some() && i > 0 && f.contacts > frames[i - 1].contacts {
                    p.circle_filled(pos2(x(f.ms), y + 6.), 2., DROP);
                }
                let Some(d) = &f.decision else { continue };
                let color = if d.halted() || n == 1 && d.block.is_some() {
                    DROP
                } else if n == 2 && motion_of(d.output).0 < -1e-4 {
                    BLUE
                } else if (n == 2 || n == 0 && f.destination.is_some())
                    && motion_of(d.output).1.abs() > 1e-4
                {
                    STEER
                } else if motion_of(d.output).0.abs() > 1e-4 {
                    FLOOR
                } else if motion_of(d.output).1.abs() > 1e-4 {
                    BLUE
                } else {
                    continue;
                };
                let a = x(f.ms);
                let end = frames
                    .get(i + 1)
                    .map_or(f.ms, |next| next.ms.min(f.ms.saturating_add(tick_ms)));
                p.rect_filled(strip(a, x(end).max(a + 1.)), 0., color.gamma_multiply(0.8));
            }
        }
        let steps = ((width / 115.).floor() as u64)
            .clamp(1, 10)
            .min((span / tick_ms).max(1));
        for k in 0..=steps {
            if span == 1 && k > 0 {
                break;
            }
            let ms = start + span * k / steps;
            let align = if k == 0 {
                Align2::LEFT_TOP
            } else if k == steps {
                Align2::RIGHT_TOP
            } else {
                Align2::CENTER_TOP
            };
            p.text(
                pos2(x(ms), rect.top() + 3.),
                align,
                seconds(ms),
                FontId::monospace(10.5),
                DIM,
            );
        }
        for (i, f) in frames.iter().enumerate() {
            if pair.is_none() && i > 0 && frames[i - 1].contacts < f.contacts {
                p.circle_filled(pos2(x(f.ms), rect.top() + 55.), 2., DROP);
            }
        }
        let x = x(frames[self.index].ms);
        p.vline(
            x,
            rect.top() + 16. ..=rect.bottom() - 5.,
            Stroke::new(2.0_f32, Color32::WHITE),
        );
        p.circle_filled(pos2(x, rect.bottom() - 6.), 4., Color32::WHITE);
        response.on_hover_text("Drag to seek  ·  Teal moves, red marks a veto, blue pivots or C reversing, violet steering, grey idles. Red dots mark physical contact.");
    }
}

pub(super) fn first_depth_stop(frames: &VecDeque<Frame>) -> Option<usize> {
    frames
        .iter()
        .position(|f| f.decision.is_some_and(|d| d.block.is_some()))
}

impl Viewer {
    pub(super) fn new(drive: History) -> Self {
        Self {
            player: Player::new(drive.frames.len() - 1),
            drive,
            source: Source::Drive,
            side: 0,
            together: true,
            editing_ray: false,
            scene: Default::default(),
            navigation_scene: scene::Scene::navigation_view(),
            ray: None,
        }
    }

    fn open_pair(&mut self, case: trials::Case) {
        let replay = case.run();
        let result = &replay.result;
        let failed = result
            .scores
            .iter()
            .position(|score| !score.verdict.success());
        let b = result.scores[1];
        self.side = if b.closest_sides.is_some() {
            1
        } else {
            failed.unwrap_or(1)
        };
        let event = failed
            .and_then(|i| {
                let score = &result.scores[i];
                score.contact_ms.or(score.stop_ms)
            })
            .or(result.split_ms)
            .or(b.floor_confirmed_ms)
            .or(b.closest_sides.map(|gap| gap.ms))
            .or(result.scores[0].stop_ms)
            .unwrap_or(300);
        let event = if let Some(nav) = result.scores.get(2).and_then(|s| s.navigation) {
            self.side = 2;
            self.together = false;
            nav.reverse_ms.or(nav.steer_ms).unwrap_or(nav.closest_ms)
        } else {
            self.together = true;
            event
        };
        self.player = Player::new(replay.histories[0].frames.partition_point(|f| f.ms < event));
        self.source = Source::Trial(Box::new(replay));
        self.ray = None;
        self.editing_ray = false;
    }

    pub(super) fn open_trials(&mut self) {
        self.source = Source::Dashboard;
        self.editing_ray = false;
        self.ray = None;
    }

    fn navigation(&mut self, ui: &mut Ui) {
        ui.label(mono("MOUSE", FLOOR));
        ui.label(RichText::new("Sensor time machine").size(19.).strong());
        ui.separator();
        match &self.source {
            Source::Dashboard => {
                if ui.button("My drive").clicked() {
                    self.source = Source::Drive;
                    self.player = Player::new(self.drive.frames.len() - 1);
                }
            }
            Source::Trial(pair) => {
                let case = pair.result.case;
                if ui
                    .button("Back to trials")
                    .on_hover_text("Esc · Back to results")
                    .clicked()
                {
                    self.open_trials();
                }
                ui.strong(format!("{} · {}", case.scenario.label(), case.profile.name))
                    .on_hover_text(case.settings());
                if ui.available_size_before_wrap().x > 500. {
                    ui.label(mono(case.scenario.objective(), DIM));
                }
            }
            Source::Drive | Source::Example(..) => {
                let current = if let Source::Example(id, _) = self.source {
                    Some(id)
                } else {
                    None
                };
                let mut pick = current;
                ui.selectable_value(&mut pick, None, "My drive");
                ui.separator();
                ui.label(mono("EXAMPLES", DIM));
                for (id, name) in [
                    (Example::Box, "Low box"),
                    (Example::Drop, "Rear drop"),
                    (Example::Post, "Post"),
                ] {
                    ui.selectable_value(&mut pick, Some(id), name);
                }
                ui.separator();
                if ui.button("Obstacle trials").clicked() {
                    self.open_trials();
                } else if current != pick {
                    self.ray = None;
                    if let Some(id) = pick {
                        let history = History::example(id);
                        self.player = Player::new(first_stop(&history.frames, true).unwrap_or(0));
                        self.source = Source::Example(id, history);
                    } else {
                        self.source = Source::Drive;
                        self.player = Player::new(self.drive.frames.len() - 1);
                    }
                }
            }
        }
    }

    pub(super) fn show(&mut self, ui: &mut Ui, dashboard: &mut dashboard::Dashboard) -> bool {
        if let Some((frames, pair)) = self.source.recording(&self.drive) {
            self.player
                .advance(frames, ui.input(|i| f64::from(i.stable_dt)));
            // Escape can clear focus before egui builds this frame. Remember
            // the editor and handle Space before a focused button can eat it.
            if !self.editing_ray
                && !ui.ctx().text_edit_focused()
                && self.player.keyboard(ui, frames.len() - 1)
            {
                if pair.is_none() {
                    return true;
                }
                self.open_trials();
            }
        } else if ui.input_mut(|i| i.consume_key(egui::Modifiers::NONE, Key::Escape)) {
            return true;
        }
        let mut close = false;
        let bar = egui::Frame::new()
            .fill(Color32::from_rgb(14, 24, 35))
            .inner_margin(Margin::symmetric(16, 10));
        egui::Panel::top("replay_header")
            .frame(bar)
            .show_inside(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    self.navigation(ui);
                    if ui.available_size_before_wrap().x < 145. {
                        ui.end_row();
                    }
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        close = ui
                            .button("Resume Playground")
                            .on_hover_text("Continue at the original paused pose")
                            .clicked();
                        if ui.available_width() > 125. {
                            ui.label(mono("SIM PAUSED", LOW));
                        }
                    });
                });
            });
        let Some((frames, pair)) = self.source.recording(&self.drive) else {
            if let Some(case) = dashboard.show(ui) {
                self.open_pair(case);
                ui.ctx().request_repaint();
            }
            return close;
        };
        egui::Panel::bottom("replay_timeline")
            .resizable(false)
            .frame(bar)
            .show_inside(ui, |ui| self.player.timeline(ui, frames, pair));
        let w = (ui.available_width() * 0.32).clamp(344., 412.);
        egui::Panel::right("replay_details")
            .resizable(false)
            .default_size(w)
            .frame(bar)
            .show_inside(ui, |ui| {
                if let Some(pair) = pair {
                    ui.horizontal_wrapped(|ui| {
                        if pair.histories.len() == 2 {
                            ui.label(mono("INSPECT", DIM));
                        }
                        ui.selectable_value(&mut self.side, 0, "Mouse A");
                        ui.selectable_value(&mut self.side, 1, "Mouse B");
                        if pair.histories.len() == 3 {
                            ui.selectable_value(&mut self.side, 2, "Mouse C");
                        }
                        ui.checkbox(&mut self.together, "Split view");
                    });
                    ui.separator();
                }
                let frames = pair.map_or(frames, |p| &p.histories[self.side].frames);
                egui::ScrollArea::vertical().show(ui, |ui| {
                    if let Some(i) = readings::show(
                        ui,
                        frames,
                        self.player.index,
                        &mut self.ray,
                        pair.map(|p| (p, self.side)),
                    ) {
                        self.player.seek(i);
                        ui.ctx().request_repaint();
                    }
                });
            });
        egui::CentralPanel::default().show_inside(ui, |ui| {
            let scene = if pair.is_some_and(|p| p.histories.len() == 3)
                || frames.iter().any(Frame::navigating)
            {
                &mut self.navigation_scene
            } else {
                &mut self.scene
            };
            if let Some(pair) = pair.filter(|_| self.together) {
                scene.compare(ui, pair, self.player.index);
            } else {
                let frames = pair.map_or(frames, |p| &p.histories[self.side].frames);
                scene.show(ui, frames, self.player.index);
            }
        });
        self.editing_ray = ui.ctx().text_edit_focused();
        if self.player.playing {
            ui.ctx().request_repaint();
        }
        close
    }
}
