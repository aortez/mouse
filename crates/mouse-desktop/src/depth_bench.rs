//! Read-only parked calibration. All trial values are local to this window.
//! A known flat floor or perpendicular wall supplies the independent reference.
use crate::{
    depth_view::{DROP, FLOOR, LOW},
    live::LiveRoverState,
};
use eframe::egui::{self, Align2, Color32, FontId, Rect, Stroke, Ui, pos2, vec2};
use mouse_sim::{
    depth::{self, Camera},
    rig::SensorRig,
    runtime::ExperimentRuntime,
    tof::{self, Grid},
};
use std::{
    fs::File,
    io::{BufRead, BufReader, Read},
    sync::mpsc::{self, Receiver, TryRecvError},
};

const BLUE: Color32 = Color32::from_rgb(121, 190, 249);
const DIM: Color32 = Color32::from_rgb(151, 174, 191);

#[derive(Clone, Copy)]
pub struct Input {
    pub camera: Camera,
    pub scanner_mm: f64,
    pub age_ms: u64,
}

pub fn simulated(rt: &ExperimentRuntime, rear: bool) -> Option<Input> {
    let last = rt.depth_window().last()?;
    let age_ms = ((rt.snapshot().sim_time_s * 1000.).round() as u64).saturating_sub(last.ms);
    if age_ms > mouse_brain::terrain::live::LIVE_MAX_AGE_MS {
        return None;
    }
    Some(Input {
        camera: if rear { last.rear? } else { last.front },
        scanner_mm: rt.physical_mount().forward_offset_m * 1000.,
        age_ms,
    })
}

pub fn live(rover: &LiveRoverState, rear: bool) -> Option<Input> {
    if !rover.parked_for_depth() {
        return None;
    }
    let (mount, raw_mm, age_ms) = if rear {
        let frame = rover.rear_terrain.as_ref()?;
        if frame.age_ms.is_none() || !frame.is_fresh(false) {
            return None;
        }
        (
            rover.rear_depth_mount()?,
            frame.raw_mm,
            frame.effective_age_ms()?,
        )
    } else {
        let frame = rover.terrain.as_ref()?;
        if !frame.valid || !frame.available || frame.state != "observed" {
            return None;
        }
        let age = frame
            .age_ms?
            .saturating_add(frame.received_at.elapsed().as_millis() as u64);
        if age > 2000 {
            return None;
        }
        (rover.depth_mount(), frame.raw_mm, age)
    };
    Some(Input {
        camera: Camera { mount, raw_mm },
        scanner_mm: rover.sensor_rig().lidar().forward_offset_m * 1000.,
        age_ms,
    })
}

#[derive(Clone, Copy, PartialEq)]
struct Trial {
    // Store offset in the axle frame so Original and centered profiles compare directly.
    mount: tof::Mount,
    flip: bool,
}

impl Trial {
    fn cad(rear: bool) -> Self {
        Self::from_mount(
            if rear { depth::REAR } else { depth::FRONT },
            SensorRig::Centered.lidar().forward_offset_m * 1000.,
        )
    }

    fn from_mount(mut mount: tof::Mount, scanner_mm: f64) -> Self {
        mount.forward_mm += scanner_mm;
        if mount.yaw_right_deg <= -135. {
            mount.yaw_right_deg += 360.;
        }
        Self { mount, flip: false }
    }
}

struct RecordedFrame {
    raw: Grid,
    mount: Option<tof::Mount>,
    rig: Option<SensorRig>,
}

impl RecordedFrame {
    fn profile(&self, selected: Option<SensorRig>) -> Option<Trial> {
        let scanner = self.rig.or(selected)?.lidar();
        Some(Trial::from_mount(
            self.mount?,
            scanner.forward_offset_m * 1000.,
        ))
    }
}

struct Recording {
    frames: Vec<RecordedFrame>,
    selected_rig: Option<SensorRig>,
    index: usize,
    rear: bool,
}

impl Recording {
    fn load(path: &str, rear: bool) -> Result<Self, String> {
        let path = path.trim();
        let metadata = std::fs::metadata(path).map_err(|e| e.to_string())?;
        if !metadata.is_file() || metadata.len() > 64 * 1024 * 1024 {
            return Err("Choose a regular NDJSON file up to 64 MiB.".into());
        }
        let file = File::open(path).map_err(|e| e.to_string())?;
        if !file
            .metadata()
            .is_ok_and(|m| m.is_file() && m.len() <= 64 * 1024 * 1024)
        {
            return Err("The capture changed while opening it.".into());
        }
        // Bound this read even if another process keeps appending frames.
        Self::read(BufReader::new(file.take(metadata.len())), rear)
    }

    fn read(reader: impl BufRead, rear: bool) -> Result<Self, String> {
        let mut frames = Vec::new();
        for (idx, line) in reader.lines().enumerate() {
            let line = line.map_err(|e| e.to_string())?;
            if line.trim().is_empty() {
                continue;
            }
            let v: serde_json::Value = serde_json::from_str(&line)
                .map_err(|_| format!("Invalid JSON at line {}", idx + 1))?;
            let sensor = v.pointer("/stamp/sensor").and_then(|v| v.as_str());
            if v.get("available").and_then(|v| v.as_bool()) == Some(false)
                || v.pointer("/summary/state").and_then(|v| v.as_str()) == Some("unavailable")
                || v.pointer("/stamp/valid").and_then(|v| v.as_bool()) == Some(false)
                || sensor.is_some_and(|s| s != if rear { "rear_depth" } else { "front_depth" })
            {
                continue;
            }
            let Some(rows) = v.pointer("/depth/raw_mm").or_else(|| v.get("raw_mm")) else {
                continue;
            };
            if rows.is_null() {
                continue;
            }
            let grid: Grid = serde_json::from_value(rows.clone())
                .map_err(|_| format!("Expected 8 × 8 ranges at line {}", idx + 1))?;
            // A depth mount is defined from the laser axis. Only use an
            // identified rig or an explicit selection to recover the axle offset.
            // The rear endpoint omits stamp.sensor. Never reinterpret a
            // tagged or physically oriented frame as the opposite camera.
            let mount = v
                .pointer("/depth/mount")
                .or_else(|| v.get("mount"))
                .filter(|m| !m.is_null())
                .map(|m| serde_json::from_value::<tof::Mount>(m.clone()))
                .transpose()
                .map_err(|_| format!("Invalid mount at line {}", idx + 1))?;
            if mount.is_some_and(|m| {
                if rear {
                    !m.is_valid_rear()
                } else {
                    !m.is_valid()
                }
            }) {
                continue;
            }
            let tag = v.pointer("/stamp/calibration").and_then(|v| v.as_str());
            let rig = [SensorRig::Original, SensorRig::Centered]
                .into_iter()
                .find(|r| Some(r.depth_calibration()) == tag);
            frames.push(RecordedFrame {
                raw: grid,
                mount,
                rig,
            });
        }
        if frames.is_empty() {
            return Err("No valid frames for this sensor.".into());
        }
        Ok(Self {
            frames,
            selected_rig: None,
            index: 0,
            rear,
        })
    }
}

pub struct Bench {
    pub open: bool,
    rear: bool,
    trials: [Trial; 2],
    wall: bool,
    distance: f64,
    show_error: bool,
    path: String,
    recording: Option<Recording>,
    loading: Option<Receiver<Result<Recording, String>>>,
    error: Option<String>,
}

impl Default for Bench {
    fn default() -> Self {
        Self {
            open: false,
            rear: false,
            trials: [Trial::cad(false), Trial::cad(true)],
            wall: false,
            distance: 400.,
            show_error: true,
            path: String::new(),
            recording: None,
            loading: None,
            error: None,
        }
    }
}

#[derive(Clone, Copy)]
struct Zone {
    raw: u16,
    // Side view of the floor or plan view of a perpendicular wall.
    across: f64,
    error: f64,
}

struct Fit {
    zones: [[Option<Zone>; 8]; 8],
    n: usize,
    mae: f64,
    bias: f64,
}

fn evaluate(grid: Grid, trial: Trial, wall: Option<f64>) -> Fit {
    let mut n = 0;
    let mut bias = 0.;
    let mut mae = 0.;
    let grid = if trial.flip {
        tof::Mount::rotate_grid_180(grid)
    } else {
        grid
    };
    let zones = std::array::from_fn(|r| {
        std::array::from_fn(|c| {
            let raw = grid[r][c];
            let [x, y, z] = trial.mount.point(c, r, raw)?;
            let forward = if trial.mount.is_rear_facing() { -y } else { y };
            let (across, error) = if let Some(distance) = wall {
                (x, forward - distance)
            } else {
                (forward, z)
            };
            // Use a fixed set of zones across trials, independent of the residual.
            if wall.is_some() || r >= 6 {
                n += 1;
                bias += error;
                mae += error.abs();
            }
            Some(Zone { raw, across, error })
        })
    });
    let count = n.max(1) as f64;
    Fit {
        zones,
        n,
        mae: mae / count,
        bias: bias / count,
    }
}

impl Fit {
    fn metric(&self, label: &str) -> String {
        if self.n == 0 {
            return format!("{label}   no returns");
        }
        format!(
            "{label}   {:.1} mm MAE    {:+.1} mm bias    {} cells",
            self.mae, self.bias, self.n
        )
    }
}

impl Bench {
    pub fn show(
        &mut self,
        ctx: &egui::Context,
        rt: &ExperimentRuntime,
        rover: Option<&LiveRoverState>,
    ) {
        if !self.open {
            return;
        }
        let mut open = true;
        egui::Window::new("Depth bench")
            .open(&mut open)
            .default_pos(pos2((ctx.content_rect().right() - 508.).max(12.), 130.))
            .default_height(550.)
            .default_width(468.)
            .resizable(false)
            .vscroll(true)
            .show(ctx, |ui| self.panel(ui, rt, rover));
        self.open = open;
    }

    // Disk access and decoding must not stall the live controls.
    fn start_load(&mut self, ctx: egui::Context) {
        let (tx, rx) = mpsc::channel();
        let path = self.path.clone();
        let rear = self.rear;
        self.recording = None;
        self.error = None;
        match std::thread::Builder::new()
            .name("depth-capture".into())
            .spawn(move || {
                let _ = tx.send(Recording::load(&path, rear));
                ctx.request_repaint();
            }) {
            Ok(_) => self.loading = Some(rx),
            Err(e) => self.error = Some(e.to_string()),
        }
    }

    fn panel(&mut self, ui: &mut Ui, rt: &ExperimentRuntime, rover: Option<&LiveRoverState>) {
        ui.set_width(458.);
        ui.horizontal(|ui| {
            let previous = self.rear;
            ui.selectable_value(&mut self.rear, false, "Front");
            ui.selectable_value(&mut self.rear, true, "Rear");
            if self.rear != previous {
                self.loading = None;
                self.recording = None;
                self.error = None;
            }
            ui.separator();
            ui.selectable_value(&mut self.wall, false, "Level floor");
            ui.selectable_value(&mut self.wall, true, "Square wall");
            if self.wall {
                ui.add(
                    egui::DragValue::new(&mut self.distance)
                        .range(120.0..=3500.)
                        .suffix(" mm"),
                )
                .on_hover_text("Perpendicular distance from the axle midpoint to the wall.");
            }
        });
        ui.collapsing("Open a parked capture", |ui| {
            ui.label(
                "Choose the sensor for an unlabelled grid. Load tof.ndjson or terrain.ndjson.",
            );
            ui.horizontal(|ui| {
                ui.add(
                    egui::TextEdit::singleline(&mut self.path)
                        .desired_width(338.)
                        .hint_text("Path to .ndjson file"),
                );
                if ui
                    .add_enabled(self.loading.is_none(), egui::Button::new("Load"))
                    .clicked()
                {
                    self.start_load(ui.ctx().clone());
                }
            });
        });
        if let Some(pending) = &self.loading {
            match pending.try_recv() {
                Ok(Ok(recording)) => self.recording = Some(recording),
                Ok(Err(e)) => self.error = Some(e),
                Err(TryRecvError::Disconnected) => {
                    self.error = Some("Capture reader stopped.".into())
                }
                Err(TryRecvError::Empty) => {
                    ui.label("Reading depth frames…");
                    return;
                }
            }
            self.loading = None;
        }
        if let Some(e) = &self.error {
            let dismiss = ui
                .horizontal(|ui| {
                    ui.colored_label(DROP, e);
                    ui.small_button("Dismiss").clicked()
                })
                .inner;
            if dismiss {
                self.error = None;
            }
            return;
        }
        let input = if let Some(state) = rover {
            live(state, self.rear)
        } else {
            simulated(rt, self.rear)
        };
        let (raw, profile) = if let Some(recording) = &mut self.recording {
            let mut close = false;
            ui.horizontal(|ui| {
                ui.colored_label(
                    LOW,
                    if recording.rear {
                        "FILE   REAR"
                    } else {
                        "FILE   FRONT"
                    },
                );
                let mut n = recording.index + 1;
                ui.add(egui::Slider::new(&mut n, 1..=recording.frames.len()).text("Frame"));
                recording.index = n - 1;
                close = ui.small_button("Unload").clicked();
            });
            let frame = &recording.frames[recording.index];
            if frame.mount.is_some() && frame.rig.is_none() {
                ui.horizontal(|ui| {
                    ui.label("Recorded LiDAR position");
                    ui.selectable_value(
                        &mut recording.selected_rig,
                        Some(SensorRig::Centered),
                        "Centered",
                    );
                    ui.selectable_value(
                        &mut recording.selected_rig,
                        Some(SensorRig::Original),
                        "Original",
                    );
                });
            }
            let sample = (frame.raw, frame.profile(recording.selected_rig));
            if close {
                self.recording = None;
            }
            sample
        } else if let Some(input) = input {
            let source = if rover.is_some() {
                "LIVE"
            } else {
                "PLAYGROUND"
            };
            ui.colored_label(
                FLOOR,
                format!("{source}    {} ms    ·    preview only", input.age_ms),
            );
            (
                input.camera.raw_mm,
                Some(Trial::from_mount(input.camera.mount, input.scanner_mm)),
            )
        } else {
            if let Some(rover) = rover {
                let reason = if !rover.parked_for_depth() {
                    "Waiting for fresh, stationary wheel and gyro readings with Mouse on the ground."
                } else if self.rear {
                    rover
                        .rear_terrain
                        .as_ref()
                        .and_then(|f| f.reason.as_deref())
                        .unwrap_or("Waiting for a valid rear frame with a known age and mount.")
                } else {
                    rover
                        .terrain
                        .as_ref()
                        .and_then(|f| f.reason.as_deref())
                        .unwrap_or("Waiting for a fresh parked front observation.")
                };
                ui.label(reason);
            } else {
                ui.label("Waiting for a fresh frame. Original has only a front depth sensor.");
            }
            return;
        };
        let trial = &mut self.trials[self.rear as usize];
        let nominal = Trial::cad(self.rear);
        ui.horizontal(|ui| {
            if ui.small_button("Reset to D03").clicked() {
                *trial = nominal;
            }
            if let Some(profile) = profile
                && ui.small_button("Use source mount").clicked()
            {
                *trial = profile;
            }
            ui.checkbox(&mut trial.flip, "Rotate input 180°")
                .on_hover_text("Check USB orientation. Live input may already be normalized.");
        });
        let m = &mut trial.mount;
        egui::Grid::new("mount_trial")
            .num_columns(4)
            .spacing([10., 4.])
            .show(ui, |ui| {
                for (label, x, min, max, suffix) in [
                    ("Height", &mut m.height_mm, 20., 350., " mm"),
                    ("Forward", &mut m.forward_mm, -250., 250., " mm"),
                    ("Pitch down", &mut m.pitch_down_deg, -40., 60., "°"),
                    (
                        "Yaw right",
                        &mut m.yaw_right_deg,
                        if self.rear { 135. } else { -45. },
                        if self.rear { 225. } else { 45. },
                        "°",
                    ),
                    ("Roll", &mut m.roll_right_down_deg, -45., 45., "°"),
                ]
                .into_iter()
                {
                    ui.label(label);
                    ui.add_sized(
                        [91., 19.],
                        egui::DragValue::new(x)
                            .range(min..=max)
                            .speed(0.1)
                            .fixed_decimals(2)
                            .suffix(suffix),
                    );
                    if label == "Forward" || label == "Yaw right" {
                        ui.end_row();
                    }
                }
                ui.label("Grid");
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.show_error, true, "Error");
                    ui.selectable_value(&mut self.show_error, false, "Range");
                });
                ui.end_row();
            });
        ui.separator();
        let wall = self.wall.then_some(self.distance);
        let baseline = evaluate(raw, nominal, wall);
        let fit = evaluate(raw, *trial, wall);
        ui.colored_label(
            BLUE,
            egui::RichText::new(baseline.metric("D03  ")).monospace(),
        );
        ui.colored_label(FLOOR, egui::RichText::new(fit.metric("Trial")).monospace());
        ui.horizontal(|ui| {
            heatmap(ui, &fit, self.show_error, self.wall);
            plot(ui, &fit, &baseline, self.wall);
        });
        ui.label(if self.wall {"Aim squarely at a wall that fills the grid. Use the distance from the axle midpoint. All valid cells count."}
            else {"Use a clear, flat floor. Only the bottom two rows count. Objects, steps and chassis tilt affect the result."});
        ui.weak("MAE is mean absolute error. Positive bias means above the floor or beyond the wall. Edits stay in this preview.");
    }
}

fn heatmap(ui: &mut Ui, fit: &Fit, error: bool, wall: bool) {
    let (rect, response) = ui.allocate_exact_size(vec2(232., 208.), egui::Sense::hover());
    let painter = ui.painter();
    for (row, zones) in fit.zones.iter().enumerate() {
        for (col, zone) in zones.iter().enumerate() {
            let start = rect.min + vec2(col as f32 * 29., row as f32 * 26.);
            let cell = Rect::from_min_size(start, vec2(28., 25.));
            let selected = wall || row >= 6;
            let (label, fill) = if let Some(zone) = zone {
                let delta = zone.error.round() as i32;
                if response.hover_pos().is_some_and(|p| cell.contains(p)) {
                    response.clone().on_hover_text(format!(
                        "Row {} · column {}\n{} mm axial · {:+.1} mm error",
                        row + 1,
                        col + 1,
                        zone.raw,
                        zone.error
                    ));
                }
                let color = if !error {
                    BLUE
                } else if delta.abs() < 10 {
                    FLOOR
                } else if delta < 0 {
                    BLUE
                } else {
                    LOW
                };
                let text = if error {
                    format!("{delta}")
                } else {
                    zone.raw.to_string()
                };
                let amount = if error {
                    (delta.abs() as f32 / 80.).min(1.)
                } else {
                    (1. - f32::from(zone.raw) / 1200.).max(0.)
                };
                (text, color.gamma_multiply(0.16 + 0.24 * amount))
            } else {
                ("–".into(), Color32::from_rgb(28, 40, 55))
            };
            painter.rect_filled(cell, 2_f32, fill);
            painter.text(
                cell.center(),
                Align2::CENTER_CENTER,
                label,
                FontId::monospace(9.25),
                if selected { Color32::WHITE } else { DIM },
            );
        }
    }
    let highlight = Rect::from_min_max(
        pos2(
            rect.left(),
            if wall {
                rect.top()
            } else {
                rect.bottom() - 52.
            },
        ),
        rect.max,
    );
    painter.rect_stroke(
        highlight,
        1_f32,
        Stroke::new(1_f32, FLOOR),
        egui::StrokeKind::Inside,
    );
}

fn plot(ui: &mut Ui, fit: &Fit, baseline: &Fit, wall: bool) {
    let (rect, _) = ui.allocate_exact_size(vec2(212., 208.), egui::Sense::hover());
    let p = ui.painter();
    p.rect_filled(rect, 5_f32, Color32::from_rgb(11, 23, 34));
    let area = rect.shrink2(vec2(16., 35.));
    let zones = |f: &Fit| {
        f.zones
            .iter()
            .skip(if wall { 0 } else { 6 })
            .flatten()
            .flatten()
            .copied()
            .collect::<Vec<_>>()
    };
    let (base, trial) = (zones(baseline), zones(fit));
    let all = base.iter().chain(&trial);
    let limit = all
        .clone()
        .map(|p| p.error.abs())
        .fold(30_f64, f64::max)
        .ceil();
    let reach = all.map(|p| p.across.abs()).fold(300_f64, f64::max).ceil();
    let label = |pt, align, text: &str, color| {
        p.text(pt, align, text, FontId::monospace(10.), color);
    };
    label(
        rect.center_top() + vec2(0., 8.),
        Align2::CENTER_TOP,
        if wall {
            "WALL   ·   PLAN VIEW"
        } else {
            "FLOOR   ·   SIDE VIEW"
        },
        DIM,
    );
    for frac in [0., 0.25, 0.5, 0.75, 1.] {
        let y = area.top() + frac * area.height();
        p.line_segment(
            [pos2(area.left(), y), pos2(area.right(), y)],
            Stroke::new(
                1_f32,
                if frac == 0.5 {
                    DIM
                } else {
                    Color32::from_rgb(37, 55, 70)
                },
            ),
        );
    }
    label(
        pos2(area.left(), area.top() - 2.),
        Align2::LEFT_BOTTOM,
        &format!("±{limit:.0} mm"),
        DIM,
    );
    label(
        area.center_bottom() + vec2(0., 3.),
        Align2::CENTER_TOP,
        &format!(
            "{}–{reach:.0} mm",
            if wall {
                format!("-{reach:.0}")
            } else {
                "0".into()
            }
        ),
        DIM,
    );
    let markers = p.with_clip_rect(area);
    for (points, nominal) in [(&base, true), (&trial, false)] {
        for v in points {
            let x = if wall {
                0.5 + v.across / (2. * reach)
            } else {
                v.across / reach
            };
            let pt = pos2(
                area.left() + x as f32 * area.width(),
                area.center().y - (v.error / limit) as f32 * area.height() * 0.5,
            );
            if nominal {
                markers.circle_stroke(pt, 4.6, Stroke::new(1.4_f32, BLUE));
            } else {
                markers.circle_filled(pt, 2.7, FLOOR);
            }
        }
    }
    label(
        rect.left_bottom() + vec2(25., -4.),
        Align2::LEFT_BOTTOM,
        "○ D03",
        BLUE,
    );
    label(
        rect.right_bottom() + vec2(-25., -4.),
        Align2::RIGHT_BOTTOM,
        "● Trial",
        FLOOR,
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn recording_filters_invalid_and_other_sensor_frames() {
        let grid = [[245u16; 8]; 8];
        let tagged = |sensor: &str, valid: bool| {
            serde_json::json!({
                "stamp": {"sensor": sensor, "valid": valid},
                "depth": {"raw_mm": grid}
            })
        };
        let data = format!(
            "{}\n{}\n{}",
            tagged("front_depth", true),
            tagged("rear_depth", false),
            tagged("front_depth", false)
        );
        let front = Recording::read(data.as_bytes(), false).unwrap();
        assert_eq!(front.frames.len(), 1);
        assert_eq!(front.frames[0].raw, grid);
        assert!(Recording::read(data.as_bytes(), true).is_err());
        let unlabelled = serde_json::json!({"raw_mm": grid}).to_string();
        let unlabelled = Recording::read(unlabelled.as_bytes(), true).unwrap();
        assert_eq!(unlabelled.frames[0].raw, grid);
        assert!(
            unlabelled.frames[0]
                .profile(Some(SensorRig::Original))
                .is_none()
        );
        assert!(Recording::read(&br#"{"raw_mm":[[1]]}"#[..], false).is_err());
    }

    #[test]
    fn sensorless_mount_selects_the_correct_end_and_missing_polls_are_skipped() {
        let grid = [[237u16; 8]; 8];
        let rows = [
            serde_json::json!({"raw_mm":null}),
            serde_json::json!({"depth":{"raw_mm":null}}),
            serde_json::json!({"available":false,"raw_mm":grid}),
            serde_json::json!({"summary":{"state":"unavailable"},"stamp":{"valid":true},"depth":{"raw_mm":grid}}),
            serde_json::json!({"available":true,"stamp":{"valid":true},"depth":{"raw_mm":grid,"mount":depth::REAR}}),
        ];
        let data = rows.map(|v| v.to_string()).join(
            "
",
        );
        assert!(Recording::read(data.as_bytes(), false).is_err());
        let rear = Recording::read(data.as_bytes(), true).unwrap();
        assert_eq!(rear.frames.len(), 1);
        assert_eq!(rear.frames[0].mount, Some(depth::REAR));
        let forward = serde_json::json!({"depth":{"raw_mm":grid,"mount":depth::FRONT}}).to_string();
        assert!(Recording::read(forward.as_bytes(), true).is_err());
    }

    #[test]
    fn recorded_profiles_keep_the_scanner_offset_of_each_frame() {
        for rig in [SensorRig::Original, SensorRig::Centered] {
            let grid = [[240u16; 8]; 8];
            let frame = serde_json::json!({
                "stamp": {"sensor": "front_depth", "calibration": rig.depth_calibration()},
                "depth": {"raw_mm": grid, "mount": rig.depth()}
            });
            let rec = Recording::read(frame.to_string().as_bytes(), false).unwrap();
            let trial = rec.frames[0].profile(None).unwrap();
            assert_eq!(trial.mount.forward_mm, 98.);
            assert_eq!(trial.mount.height_mm, rig.depth().height_mm);
        }
        let rear = RecordedFrame {
            raw: [[220; 8]; 8],
            mount: Some(depth::REAR),
            rig: None,
        };
        assert!(rear.profile(None).is_none());
        assert_eq!(
            rear.profile(Some(SensorRig::Centered)).unwrap().mount,
            Trial::cad(true).mount
        );
    }

    #[test]
    fn floor_and_inverted_input_recover_the_known_geometry() {
        for rear in [false, true] {
            let mut trial = Trial::cad(rear);
            let m = trial.mount;
            let raw = std::array::from_fn(|r| {
                std::array::from_fn(|c| {
                    let z = m.ray(c, r)[2];
                    if z < -0.01 {
                        (-m.height_mm / z).round() as u16
                    } else {
                        4000
                    }
                })
            });
            let reference = evaluate(raw, trial, None);
            assert_eq!(reference.n, 16);
            assert!(reference.mae < 0.5);
            trial.mount.height_mm -= 12.;
            let shifted = evaluate(raw, trial, None);
            assert!((shifted.bias + 12.).abs() < 0.5);
            trial.mount = m;
            trial.flip = true;
            assert!(evaluate(tof::Mount::rotate_grid_180(raw), trial, None).mae < 0.5);
            assert_eq!(evaluate([[4000; 8]; 8], trial, None).n, 0);
        }
    }

    #[test]
    fn perpendicular_wall_uses_signed_axle_offset_at_either_end() {
        for rear in [false, true] {
            let trial = Trial::cad(rear);
            let mount = trial.mount;
            let grid = std::array::from_fn(|r| {
                std::array::from_fn(|c| {
                    ((400. - mount.forward_mm.abs()) / mount.ray(c, r)[1].abs()).round() as u16
                })
            });
            let fit = evaluate(grid, trial, Some(400.));
            assert!(fit.mae < 0.5 && fit.n == 64);
        }
    }
}
