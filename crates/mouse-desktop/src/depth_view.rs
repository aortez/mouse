//! Bridge from the Playground's virtual clock into the real three-frame
//! terrain observer. Only raw readings, mounting geometry and telemetry cross it.
use crate::live::TerrainCellKind;
use eframe::egui::{self, Color32, Painter, Pos2, Rect, Stroke, Ui};
use mouse_brain::{
    Config, Run, Source,
    sensors::{Imu, Wheels},
    terrain::live::{LIVE_MAX_AGE_MS, LiveFrontHazard},
    terrain::{Alignment, Gravity},
};
use mouse_sim::{
    chassis::{self, Wheel},
    depth::{self, Capture, Fixture, Lane},
    occupancy::Pose,
    patrol::DynamicRoom,
    runtime::ExperimentRuntime,
    tracking::GYRO_Z_LSB_PER_CW_DPS,
};
use std::sync::Arc;

pub const FLOOR: Color32 = Color32::from_rgb(93, 216, 185);
pub const LOW: Color32 = Color32::from_rgb(255, 187, 83);
pub const DROP: Color32 = Color32::from_rgb(255, 94, 121);
const RAW: Color32 = Color32::from_rgb(149, 198, 227);

#[derive(Clone, Debug)]
pub struct Observation {
    pub points: Vec<([f64; 3], TerrainCellKind)>,
    pub front: LiveFrontHazard,
    pub rear: Option<LiveFrontHazard>,
}

#[derive(Clone, Default)]
pub struct Cache {
    inputs: Vec<Capture>,
    offset: [f64; 2],
    observation: Option<Arc<Observation>>,
}

impl Cache {
    pub fn current(&mut self, rt: &ExperimentRuntime) -> Option<Arc<Observation>> {
        let frames = rt.depth_window();
        let frame = frames.last()?;
        let now = (rt.snapshot().sim_time_s * 1000.).round() as u64;
        if now.saturating_sub(frame.ms) > LIVE_MAX_AGE_MS {
            return None;
        }
        let laser = rt.physical_mount();
        let offset = [laser.right_offset_m, laser.forward_offset_m];
        if self.inputs != frames || self.offset != offset {
            // Carry the previously accepted tilt through a turn or brake.
            // A reset, rig switch or discontinuous capture starts uncalibrated.
            let fallback = self
                .inputs
                .last()
                .filter(|prev| self.offset == offset && frames.contains(prev) && prev.ms < frame.ms)
                .and(self.observation.as_ref())
                .filter(|obs| obs.front.available)
                .map(|obs| obs.front.up_body);
            self.observation = Some(Arc::new(Observation::observe(
                frames, offset, now, fallback,
            )));
            self.inputs.clear();
            self.inputs.extend_from_slice(frames);
            self.offset = offset;
        } else if let Some(obs) = &mut self.observation {
            // Age changes between captures, while classification and points do not.
            let age = Some(now.saturating_sub(frame.ms));
            if obs.front.age_ms != age {
                let obs = Arc::make_mut(obs);
                obs.front.age_ms = age;
                if let Some(rear) = &mut obs.rear {
                    rear.age_ms = age;
                }
            }
        }
        self.observation.clone()
    }
}

// The simulated IMU axes coincide with right, forward and up. Use the
// production calibration fit with ideal level, front-up and left-up samples.
const COUNTS_PER_G: f64 = 1000.;
fn simulated_alignment() -> Alignment {
    let gravity = |v: [f64; 3]| Gravity {
        mean_counts: v.map(|a| a * COUNTS_PER_G),
        samples: 30,
        rms_fraction: 0.,
    };
    let (s, c) = 10_f64.to_radians().sin_cos();
    Alignment::fit([
        gravity([0., 0., 1.]),
        gravity([0., s, c]),
        gravity([-s, 0., c]),
    ])
    .expect("orthogonal simulated IMU")
}

impl Observation {
    fn observe(frames: &[Capture], offset: [f64; 2], now: u64, fallback: Option<[f64; 3]>) -> Self {
        let frame = frames.last().expect("non-empty capture window");
        let mut run = Run::open(
            Source::Simulation,
            Config {
                half_extent_m: 0.2,
                ..Default::default()
            },
        )
        .expect("valid depth-only run");
        for f in frames {
            let gyro = (f.yaw_dps * GYRO_Z_LSB_PER_CW_DPS).round() as i64;
            run.receive_telemetry(
                f.ms,
                Imu {
                    accel_raw: Some(f.attitude.up_body.map(|a| a * COUNTS_PER_G)),
                    ..Imu::gyro_only(gyro)
                },
                Wheels {
                    l_mps: f.wheel_mps.0,
                    r_mps: f.wheel_mps.1,
                    ..Default::default()
                },
            )
            .expect("ordered simulation telemetry");
            run.receive_depth_with_mount(f.ms, Some(f.front.raw_mm), f.front.mount, "sim_front")
                .expect("ordered front frame");
            if let Some(rear) = f.rear {
                run.receive_rear_depth_with_mount(f.ms, Some(rear.raw_mm), rear.mount, "sim_rear")
                    .expect("ordered rear frame");
            }
        }
        let alignment = Some(simulated_alignment());
        let front = LiveFrontHazard::observe_with_fallback(
            run.point(),
            alignment,
            offset[1],
            now,
            fallback,
        );
        let rear = frame.rear.map(|_| {
            LiveFrontHazard::observe_rear_with_fallback(
                run.point(),
                alignment,
                offset[1],
                now,
                fallback,
            )
        });
        let mut points = Vec::with_capacity(128);
        let mut camera = |cam: depth::Camera, hazard: &LiveFrontHazard| {
            for (row, values) in cam.raw_mm.iter().enumerate() {
                for (col, &mm) in values.iter().enumerate() {
                    let Some([x, y, z]) = cam.mount.point(col, row, mm) else {
                        continue;
                    };
                    let [x, y, z] = frame.attitude.rotate([
                        x * 0.001 + offset[0],
                        y * 0.001 + offset[1],
                        z * 0.001,
                    ]);
                    let [x, y] = depth::world_xy(frame.pose, [x, y]);
                    let kind = if z.abs() <= 0.025 {
                        TerrainCellKind::Floor
                    } else {
                        TerrainCellKind::None
                    };
                    points.push(([x, y, z + frame.attitude.pivot_mm * 0.001], kind));
                }
            }
            // Draw corroborated hazards at the actual observer coordinates.
            // A drop pin belongs at the estimated brink, above the raw hit.
            for p in hazard.low_points.iter().chain(&hazard.drop_points) {
                let [x, y] = depth::world_xy(frame.pose, p.body_xy_m.map(f64::from));
                let drop = p.kind == mouse_brain::terrain::live::HazardKind::Drop;
                points.push((
                    [
                        x,
                        y,
                        frame.attitude.pivot_mm * 0.001 + if drop { 0. } else { p.z_mm * 0.001 },
                    ],
                    if drop {
                        TerrainCellKind::Drop
                    } else {
                        TerrainCellKind::Low
                    },
                ));
            }
        };
        camera(frame.front, &front);
        if let (Some(cam), Some(hazard)) = (frame.rear, &rear) {
            camera(cam, hazard);
        }
        Self {
            points,
            front,
            rear,
        }
    }

    pub fn warning(&self) -> Option<(&'static str, Color32)> {
        if self.front.nearest_drop_m.is_some() {
            return Some(("FRONT DROP", DROP));
        }
        if self
            .rear
            .as_ref()
            .is_some_and(|r| r.nearest_drop_m.is_some())
        {
            return Some(("REAR DROP", DROP));
        }
        if self.front.nearest_low_m.is_some() {
            return Some(("FRONT LOW", LOW));
        }
        if self
            .rear
            .as_ref()
            .is_some_and(|r| r.nearest_low_m.is_some())
        {
            return Some(("REAR LOW", LOW));
        }
        None
    }

    pub fn summary(&self, ui: &mut Ui) {
        ui.horizontal_wrapped(|ui| {
            for (name, sensor) in [("Front", Some(&self.front)), ("Rear", self.rear.as_ref())] {
                let Some(s) = sensor else { continue };
                let (color, reading) = if !s.available {
                    (RAW, "warming up".into())
                } else if let Some(d) = s.nearest_drop_m {
                    (DROP, format!("brink {:.0} mm", d * 1000.))
                } else if let Some(d) = s.nearest_low_m {
                    (LOW, format!("low {:.0} mm", d * 1000.))
                } else {
                    (FLOOR, format!("{} floor cells", s.floor_points))
                };
                ui.colored_label(color, format!("{name} · {reading}"))
                    .on_hover_text("Three-frame ToF observer. Ranges are from the axle midpoint. Missing returns give no clearance evidence.");
            }
        });
    }
}

pub fn wheel_color(w: &Wheel) -> Color32 {
    if w.edge {
        DROP
    } else if w.height_mm > 0. {
        LOW
    } else {
        FLOOR
    }
}

pub fn wheel_status(ui: &mut Ui, room: &DynamicRoom, pose: Pose) {
    ui.horizontal_wrapped(|ui| {
        for (label, w) in ["FL", "FR", "RL", "RR"]
            .into_iter()
            .zip(chassis::wheels(room, pose))
        {
            let value = if w.edge {
                "edge".to_string()
            } else {
                format!("{:.0}", w.height_mm)
            };
            ui.colored_label(wheel_color(&w), format!("{label} {value}"))
                .on_hover_text(
                    "Height under the center of each tire, in mm. Red means a drop within 22 mm.",
                );
        }
    });
}

pub fn surface_color(f: Fixture) -> Color32 {
    match f {
        Fixture::StepDown => DROP,
        Fixture::Ramp | Fixture::Rug | Fixture::Threshold => Color32::from_rgb(80, 169, 163),
        Fixture::Overhang => Color32::from_rgb(174, 144, 235),
        _ => LOW,
    }
}
pub fn map_fixtures(p: &Painter, room: &DynamicRoom, project: &impl Fn(f64, f64) -> Pos2) {
    for f in room.fixtures() {
        let rect = Rect::from_two_pos(project(f.min[0], f.min[1]), project(f.max[0], f.max[1]));
        let color = surface_color(f.kind);
        p.rect_filled(rect, 1_f32, color.gamma_multiply(0.22));
        p.rect_stroke(
            rect,
            1_f32,
            Stroke::new(1.5_f32, color),
            egui::StrokeKind::Inside,
        );
        if rect.width() > 70. && rect.height() > 18. {
            p.text(
                rect.left_top() + egui::vec2(4., 2.),
                egui::Align2::LEFT_TOP,
                f.kind.label(),
                egui::FontId::monospace(10.),
                color,
            );
        }
    }
}

pub fn map_points(p: &Painter, obs: &Observation, project: &impl Fn(f64, f64) -> Pos2) {
    for &([x, y, _], kind) in &obs.points {
        let (r, color) = match kind {
            TerrainCellKind::Low => (3., LOW),
            TerrainCellKind::Drop => (3.5, DROP),
            TerrainCellKind::Floor => (1.7, FLOOR),
            _ => (1.5, RAW),
        };
        p.circle_filled(project(x, y), r, color);
    }
}

pub fn lane_controls(ui: &mut Ui, mut lane: Lane, pose: Pose) -> Option<Lane> {
    let original = lane;
    ui.horizontal_wrapped(|ui| {
        for (name, fixture) in [("Front", &mut lane.front), ("Rear", &mut lane.rear)] {
            ui.label(name);
            egui::ComboBox::from_id_salt(("lane", name))
                .selected_text(fixture.label())
                .width(104.)
                .show_ui(ui, |ui| {
                    for kind in Fixture::ALL {
                        ui.selectable_value(fixture, kind, kind.label());
                    }
                });
        }
        if ui.small_button("Clear lane").clicked() {
            lane.front = Fixture::Clear;
            lane.rear = Fixture::Clear;
        }
        ui.separator();
        ui.label("Doorway");
        ui.add(egui::Slider::new(&mut lane.opening_mm, 120..=800).suffix(" mm"));
        let [l, r] = chassis::jamb_gaps(pose, f64::from(lane.opening_mm) * 0.001);
        let color = if l.min(r) < 0. { DROP } else { FLOOR };
        let text = format!("Hull gaps  L {:+.1}  R {:+.1} mm", l * 1000., r * 1000.);
        ui.colored_label(color, text).on_hover_text(
            "Current lateral position and yaw. Negative means overlap. Reflex checks a larger area.");
        ui.weak("Edits reset the lane");
    });
    (lane != original).then_some(lane)
}

/// Show the physical cross-section even when the more conservative
/// LiDAR supervisor stops a drive before Mouse can reach the jambs.
pub fn fit_gauge(ui: &mut Ui, pose: Pose, lane: Lane) {
    let width = f64::from(lane.opening_mm) * 0.001;
    let [l, r] = chassis::jamb_gaps(pose, width);
    let color = if l.min(r) < 0. { DROP } else { FLOOR };
    let label = if l.min(r) < 0. { "Overlap" } else { "Fits" };
    let (rect, resp) =
        ui.allocate_exact_size(egui::vec2(ui.available_width(), 106.), egui::Sense::hover());
    let p = ui.painter();
    p.rect_filled(rect, 5_f32, Color32::from_rgb(12, 21, 32));
    let mid = rect.center() + egui::vec2(0., 4.);
    let scale =
        (rect.width() as f64 / (width + 0.18).max(pose.x_m.abs() * 2. + 0.32)).min(350.) as f32;
    let half = width as f32 * scale * 0.5;
    for sign in [-1_f32, 1.] {
        let edge = mid.x + sign * half;
        let end = mid.x + sign * (rect.width() * 0.5 - 6.);
        p.rect_filled(
            Rect::from_two_pos(egui::pos2(edge, mid.y - 20.), egui::pos2(end, mid.y + 20.)),
            2_f32,
            Color32::from_rgb(46, 78, 97),
        );
        p.vline(edge, mid.y - 30. ..=mid.y + 30., Stroke::new(1.5_f32, RAW));
    }
    let points = chassis::footprint()
        .iter()
        .map(|&pt| {
            let [x, y] = depth::world_xy(Pose { y_m: 0., ..pose }, pt);
            mid + egui::vec2(x as f32, -y as f32) * scale
        })
        .collect();
    p.add(egui::Shape::convex_polygon(
        points,
        color.gamma_multiply(0.22),
        Stroke::new(1.5_f32, color),
    ));
    p.text(
        rect.left_top() + egui::vec2(6., 5.),
        egui::Align2::LEFT_TOP,
        "CAD FIT",
        egui::FontId::monospace(10.),
        RAW,
    );
    p.text(
        rect.right_top() + egui::vec2(-6., 5.),
        egui::Align2::RIGHT_TOP,
        label,
        egui::FontId::monospace(11.),
        color,
    );
    p.text(
        rect.left_bottom() + egui::vec2(6., -4.),
        egui::Align2::LEFT_BOTTOM,
        format!("{:.0}°", pose.heading_deg),
        egui::FontId::monospace(11.),
        RAW,
    );
    p.text(
        rect.right_bottom() + egui::vec2(-6., -4.),
        egui::Align2::RIGHT_BOTTOM,
        format!("{} mm", lane.opening_mm),
        egui::FontId::monospace(11.),
        RAW,
    );
    resp.on_hover_text("Physical hull projected between the jambs. Turn with A / D to compare angles. Reflex can still veto a drive.");
}

#[cfg(test)]
mod tests {
    use super::*;
    use mouse_sim::rig::SensorRig;
    #[test]
    fn observer_uses_measured_tilt_motion_gates_and_virtual_frame_age() {
        use mouse_sim::{patrol::RoomLayout, runtime::RuntimeConfig};
        let room = DynamicRoom::test_lane(Lane {
            front: Fixture::Ramp,
            ..Default::default()
        });
        let pose = Pose {
            y_m: 0.39,
            ..Default::default()
        };
        let rig = SensorRig::Centered.lidar();
        let mut frames = [0, 100, 200].map(|ms| Capture::new(&room, pose, &rig, ms));
        let observe =
            |frames: &[Capture], fallback| Observation::observe(frames, [0., 0.003], 240, fallback);
        let stable = observe(&frames, None);
        assert!(stable.front.tilt_applied && stable.rear.as_ref().unwrap().tilt_applied);
        let up = stable.front.up_body;
        assert!(up[1] > 0.1 && (up[1] - frames[2].attitude.up_body[1]).abs() < 1e-6);
        assert_eq!(stable.front.age_ms, Some(40));
        frames[2].yaw_dps = 45.;
        let turn = observe(&frames, Some(up));
        assert!(!turn.front.tilt_applied && !turn.rear.unwrap().tilt_applied);
        assert_eq!(turn.front.up_body, up);
        frames[2].yaw_dps = 0.;
        frames[2].wheel_mps = (0.1, 0.1);
        assert!(!observe(&frames, None).front.tilt_applied);
        let mut cache = Cache::default();
        let mut rt = ExperimentRuntime::new(RuntimeConfig {
            simulate_depth: true,
            physical_mount: rig,
            ..RuntimeConfig::for_layout(RoomLayout::TestLane)
        });
        rt.step_ticks(10);
        assert_eq!(cache.current(&rt).unwrap().front.age_ms, Some(0));
        rt.step_ticks(2);
        let cached = cache.current(&rt).unwrap();
        assert_eq!(cached.front.age_ms, Some(40));
        assert_eq!(cached.rear.as_ref().unwrap().age_ms, Some(40));
    }

    #[test]
    fn real_observer_sees_the_low_box_and_rear_brink_after_three_frames() {
        let mut lane = Lane::default();
        let rig = SensorRig::Centered.lidar();
        let observe = |lane| {
            let room = DynamicRoom::test_lane(lane);
            let frames = [0, 100, 200].map(|ms| Capture::new(&room, Pose::default(), &rig, ms));
            assert!(
                !Observation::observe(&frames[..2], [0., 0.003], 100, None)
                    .front
                    .available
            );
            Observation::observe(&frames, [0., 0.003], 200, None)
        };
        let obs = observe(lane);
        assert!(obs.front.low_points.len() >= 2);
        let rear = obs.rear.unwrap();
        assert!(rear.drop_points.len() >= 2);
        assert!(
            rear.drop_points
                .iter()
                .all(|p| p.body_xy_m[1] < 0. && p.z_mm < -70.)
        );
        lane.front = Fixture::Rug;
        lane.rear = Fixture::Clear;
        let obs = observe(lane);
        assert!(obs.front.body_points().is_empty());
        assert!(obs.rear.unwrap().body_points().is_empty());
    }
}
