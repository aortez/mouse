//! Playback uses recorded virtual time, including single scans and settle scans.
use super::*;
use egui::{Align, Align2, FontId, Key, Layout, Margin, Rect, Sense, Stroke, Ui, pos2, vec2};

pub(super) struct Viewer {
    drive: History,
    editing_ray: bool,
    example: Option<(Example, History)>,
    player: Player,
    scene: scene::Scene,
    ray: Option<usize>,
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

    fn timeline(&mut self, ui: &mut Ui, frames: &VecDeque<Frame>) {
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
        self.scrubber(ui, frames);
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

    fn scrubber(&mut self, ui: &mut Ui, frames: &VecDeque<Frame>) {
        let (rect, response) =
            ui.allocate_exact_size(vec2(ui.available_width(), 68.), Sense::click_and_drag());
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
        for (n, label) in ["Controller", "Shadow"].iter().enumerate() {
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
                let Some(d) = &f.decision else { continue };
                let color = if d.halted() || n == 1 && d.block.is_some() {
                    DROP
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
            if i > 0 && frames[i - 1].contacts < f.contacts {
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
        response.on_hover_text("Drag to seek  ·  Teal moves, red marks a veto, blue pivots, grey idles. Red dots mark physical contact.");
    }
}

pub(super) fn first_depth_stop(frames: &VecDeque<Frame>) -> Option<usize> {
    frames
        .iter()
        .position(|f| f.decision.is_some_and(|d| d.block.is_some()))
}

pub(super) fn first_stop(frames: &VecDeque<Frame>, shadow: bool) -> Option<usize> {
    frames.iter().position(|f| {
        f.decision
            .as_ref()
            .is_some_and(|d| d.halted() || shadow && d.block.is_some())
    })
}

impl Viewer {
    pub(super) fn new(drive: History) -> Self {
        Self {
            player: Player::new(drive.frames.len() - 1),
            drive,
            editing_ray: false,
            example: None,
            scene: Default::default(),
            ray: None,
        }
    }

    pub(super) fn show(&mut self, ui: &mut Ui) -> bool {
        let drive = &self.drive;
        let frames = &self.example.as_ref().map_or(drive, |e| &e.1).frames;
        self.player
            .advance(frames, ui.input(|i| f64::from(i.stable_dt)));
        // Escape can clear focus before egui builds this frame. Remember
        // the editor across that transition. Consume playback keys before
        // the focused header button can interpret Space as a click.
        if !self.editing_ray
            && !ui.ctx().text_edit_focused()
            && self.player.keyboard(ui, frames.len() - 1)
        {
            return true;
        }
        let mut close = false;
        let mut pick = self.example.as_ref().map(|e| e.0);
        let bar = egui::Frame::new()
            .fill(Color32::from_rgb(14, 24, 35))
            .inner_margin(Margin::symmetric(16, 10));
        egui::Panel::top("replay_header")
            .frame(bar)
            .show_inside(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.label(mono("MOUSE", FLOOR));
                    ui.label(RichText::new("Sensor time machine").size(19.).strong());
                    ui.separator();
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
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        close = ui
                            .button("Resume Playground")
                            .on_hover_text("Esc · Continue at the original paused pose")
                            .clicked();
                        if ui.available_width() > 125. {
                            ui.label(mono("SIM PAUSED", LOW));
                        }
                    });
                });
            });
        if pick != self.example.as_ref().map(|e| e.0) {
            self.example = pick.map(|e| (e, History::example(e)));
            self.ray = None;
            self.player = Player::new(
                self.example
                    .as_ref()
                    .map_or(drive.frames.len() - 1, |(_, h)| {
                        first_stop(&h.frames, true).unwrap_or(0)
                    }),
            );
        }
        let frames = &self.example.as_ref().map_or(drive, |e| &e.1).frames;
        egui::Panel::bottom("replay_timeline")
            .resizable(false)
            .frame(bar)
            .show_inside(ui, |ui| self.player.timeline(ui, frames));
        let w = (ui.available_width() * 0.32).clamp(344., 412.);
        egui::Panel::right("replay_details")
            .resizable(false)
            .default_size(w)
            .frame(bar)
            .show_inside(ui, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                    if let Some(i) = readings::show(ui, frames, self.player.index, &mut self.ray) {
                        self.player.seek(i);
                        ui.ctx().request_repaint();
                    }
                });
            });
        egui::CentralPanel::default()
            .show_inside(ui, |ui| self.scene.show(ui, &frames[self.player.index]));
        self.editing_ray = ui.ctx().text_edit_focused();
        if self.player.playing {
            ui.ctx().request_repaint();
        }
        close
    }
}
