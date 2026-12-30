//! Synthetic fixed depth cameras. Geometry is in metres. Raw 8×8 readings
//! use axial millimetres in the same orientation as the live depth channel.
use crate::{
    occupancy::{Mount, Pose},
    patrol::DynamicRoom,
    rig::SensorRig,
    terrain::{Attitude, WHEELS},
    tof,
};

pub const FRONT: tof::Mount = tof::Mount {
    forward_mm: 100.6 - 3.,
    height_mm: 118.9,
    pitch_down_deg: 3.5,
    yaw_right_deg: 0.,
    roll_right_down_deg: 0.,
};
pub const REAR: tof::Mount = tof::Mount {
    forward_mm: -95.88 - 3.,
    height_mm: 126.36,
    pitch_down_deg: 15.,
    yaw_right_deg: 180.,
    ..FRONT
};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Fixture {
    #[default]
    Clear,
    LowBox,
    Rug,
    Threshold,
    Ramp,
    TableLeg,
    Overhang,
    StepDown,
}

impl Fixture {
    pub const ALL: [Self; 8] = [
        Self::Clear,
        Self::LowBox,
        Self::Rug,
        Self::Threshold,
        Self::Ramp,
        Self::TableLeg,
        Self::Overhang,
        Self::StepDown,
    ];
    pub const fn label(self) -> &'static str {
        match self {
            Self::Clear => "Clear",
            Self::LowBox => "Low box",
            Self::Rug => "Rug",
            Self::Threshold => "Threshold",
            Self::Ramp => "Ramp",
            Self::TableLeg => "Table leg",
            Self::Overhang => "Overhang",
            Self::StepDown => "Step down",
        }
    }

    /// Place the test piece ahead of or behind the starting pose.
    pub fn surface(self, rear: bool) -> Option<Surface> {
        // Width, near and far edges, underside and top heights at both edges.
        let (width, near, far, base, z0, z1) = match self {
            Self::Clear => return None,
            Self::LowBox => (0.24, 0.34, 0.49, 0., 0.08, 0.08),
            Self::Rug => (0.54, 0.28, 0.60, 0., 0.012, 0.012),
            Self::Threshold => (0.70, 0.32, 0.38, 0., 0.022, 0.022),
            Self::Ramp => (0.50, 0.23, 0.60, 0., 0., 0.040),
            Self::TableLeg => (0.068, 0.34, 0.408, 0., 0.48, 0.48),
            Self::Overhang => (0.48, 0.38, 0.55, 0.158, 0.224, 0.224),
            Self::StepDown => (0.70, 0.23, 0.69, -0.095, -0.095, -0.095),
        };
        let (y0, y1, z0, z1) = if rear {
            (-far, -near, z1, z0)
        } else {
            (near, far, z0, z1)
        };
        Some(Surface {
            kind: self,
            min: [-width * 0.5, y0],
            max: [width * 0.5, y1],
            base,
            z0,
            z1,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lane {
    pub opening_mm: u16,
    pub front: Fixture,
    pub rear: Fixture,
}
impl Default for Lane {
    fn default() -> Self {
        Self {
            opening_mm: 240,
            front: Fixture::LowBox,
            rear: Fixture::StepDown,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Surface {
    pub kind: Fixture,
    pub min: [f64; 2],
    pub max: [f64; 2],
    pub base: f64,
    pub z0: f64,
    pub z1: f64,
}

impl Surface {
    pub fn contains(self, [x, y]: [f64; 2]) -> bool {
        (self.min[0]..=self.max[0]).contains(&x) && (self.min[1]..=self.max[1]).contains(&y)
    }
    fn slope(self) -> f64 {
        (self.z1 - self.z0) / (self.max[1] - self.min[1])
    }
    pub fn span(self, origin: [f64; 2], direction: [f64; 2]) -> Option<(f64, f64)> {
        interval(
            self.min,
            self.max,
            [origin[0], origin[1], 0.],
            [direction[0], direction[1], 0.],
        )
    }
    pub fn height(self, y: f64) -> f64 {
        self.z0 + self.slope() * (y - self.min[1])
    }

    /// A ramp is a convex wedge. Clip the axial ray against the four sides,
    /// underside and sloped top. The opening of a down step has no lid.
    fn intersect(self, origin: [f64; 3], dir: [f64; 3]) -> f64 {
        let Some((mut near, mut far)) = interval(self.min, self.max, origin, dir) else {
            return f64::INFINITY;
        };
        if self.kind == Fixture::StepDown {
            if dir[2] >= 0. {
                return f64::INFINITY;
            }
            let floor = -origin[2] / dir[2];
            if !(near..=far).contains(&floor) {
                return f64::INFINITY;
            }
            return far.min((self.z0 - origin[2]) / dir[2]);
        }
        for (dist, rate) in [
            (origin[2] - self.base, dir[2]),
            (
                self.height(origin[1]) - origin[2],
                self.slope() * dir[1] - dir[2],
            ),
        ] {
            if rate.abs() < 1e-10 {
                if dist < 0. {
                    return f64::INFINITY;
                }
            } else if rate > 0. {
                near = near.max(-dist / rate);
            } else {
                far = far.min(-dist / rate);
            }
        }
        if near <= far { near } else { f64::INFINITY }
    }
}

fn interval(min: [f64; 2], max: [f64; 2], o: [f64; 3], d: [f64; 3]) -> Option<(f64, f64)> {
    let (mut near, mut far) = (0_f64, f64::INFINITY);
    for i in 0..2 {
        if d[i].abs() < 1e-10 {
            if !(min[i]..=max[i]).contains(&o[i]) {
                return None;
            }
        } else {
            let (a, b) = ((min[i] - o[i]) / d[i], (max[i] - o[i]) / d[i]);
            near = near.max(a.min(b));
            far = far.min(a.max(b));
        }
    }
    (near <= far).then_some((near, far))
}

pub const WALL_HEIGHT_M: f64 = 0.78;
pub const BOX_HEIGHT_M: f64 = 0.36;
pub const PARTITION_HEIGHT_M: f64 = 0.64;
pub const MOVABLE_HEIGHT_M: f64 = 0.26;

pub fn world_xy(pose: Pose, [x, y]: [f64; 2]) -> [f64; 2] {
    let (s, c) = pose.heading_deg.to_radians().sin_cos();
    [pose.x_m + x * c + y * s, pose.y_m + y * c - x * s]
}

impl DynamicRoom {
    pub fn fixtures(&self) -> impl Iterator<Item = Surface> {
        self.lane.into_iter().flat_map(|lane| {
            [lane.front.surface(false), lane.rear.surface(true)]
                .into_iter()
                .flatten()
        })
    }

    /// Height under each tire's nominal contact centre, in FL/FR/RL/RR order.
    pub fn supports(&self, pose: Pose) -> Attitude {
        let heights = WHEELS.map(|wheel| {
            let p = world_xy(pose, wheel.map(|mm| mm * 0.001));
            self.fixtures()
                .find(|f| {
                    f.contains(p)
                        && matches!(f.kind, Fixture::Rug | Fixture::Threshold | Fixture::Ramp)
                })
                .map_or(0., |f| f.height(p[1]) * 1000.)
        });
        Attitude::from_wheels(heights)
    }
}

/// Shared by the two depth modules and the test lane's horizontal laser.
pub(crate) struct Scene {
    min: [f64; 2],
    max: [f64; 2],
    solids: Vec<Surface>,
    pose: Pose,
    pub attitude: Attitude,
}

impl Scene {
    pub fn new(room: &DynamicRoom, pose: Pose) -> Self {
        let mut solids: Vec<_> = room.fixtures().collect();
        let mut block = |c: [f32; 2], h: [f32; 2], height| {
            solids.push(Surface {
                kind: Fixture::Clear,
                min: [f64::from(c[0] - h[0]), f64::from(c[1] - h[1])],
                max: [f64::from(c[0] + h[0]), f64::from(c[1] + h[1])],
                base: 0.,
                z0: height,
                z1: height,
            });
        };
        block(
            room.fixed_box_center,
            room.fixed_box_half,
            if room.lane.is_some() {
                PARTITION_HEIGHT_M
            } else {
                BOX_HEIGHT_M
            },
        );
        for &(c, h) in &room.extra_boxes {
            block(
                c,
                h,
                if h[0].max(h[1]) >= 0.30 {
                    PARTITION_HEIGHT_M
                } else {
                    BOX_HEIGHT_M
                },
            );
        }
        if room.movable_box_present {
            block(
                room.movable_box_center,
                room.movable_box_half,
                MOVABLE_HEIGHT_M,
            );
        }
        Self {
            min: room.outer_min.map(f64::from),
            max: room.outer_max.map(f64::from),
            solids,
            pose,
            attitude: room.supports(pose),
        }
    }

    pub fn cast(&self, origin: [f64; 3], ray: [f64; 3]) -> f64 {
        let [x, y, z] = self.attitude.level_point(origin);
        let [wx, wy] = world_xy(self.pose, [x, y]);
        let o = [wx, wy, z];
        let [r, f, u] = self.attitude.rotate(ray);
        let (s, c) = self.pose.heading_deg.to_radians().sin_cos();
        let d = [c * r + s * f, c * f - s * r, u];
        let mut depth = f64::INFINITY;
        if let Some((_, exit)) = interval(self.min, self.max, o, d)
            && (0.0..=WALL_HEIGHT_M).contains(&(o[2] + exit * u))
        {
            depth = exit;
        }
        if u < -1e-10 {
            let t = -o[2] / u;
            let floor = [o[0] + t * d[0], o[1] + t * d[1]];
            if t > 0.
                && !self
                    .solids
                    .iter()
                    .any(|b| b.kind == Fixture::StepDown && b.contains(floor))
            {
                depth = depth.min(t);
            }
        }
        for solid in &self.solids {
            depth = depth.min(solid.intersect(o, d));
        }
        depth
    }

    fn camera(&self, laser: &Mount, mount: tof::Mount) -> Camera {
        let origin = [
            laser.right_offset_m,
            laser.forward_offset_m + mount.forward_mm * 0.001,
            mount.height_mm * 0.001,
        ];
        let raw_mm = std::array::from_fn(|row| {
            std::array::from_fn(|col| {
                let depth = (self.cast(origin, mount.ray(col, row)) * 1000.).round();
                if (1.0..4000.).contains(&depth) {
                    depth as u16
                } else {
                    4000
                }
            })
        });
        Camera { mount, raw_mm }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Camera {
    pub mount: tof::Mount,
    pub raw_mm: tof::Grid,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Capture {
    pub ms: u64,
    pub pose: Pose,
    pub attitude: Attitude,
    pub wheel_mps: (f64, f64),
    pub yaw_dps: f64,
    pub front: Camera,
    pub rear: Option<Camera>,
}

impl Capture {
    pub fn new(room: &DynamicRoom, pose: Pose, laser: &Mount, ms: u64) -> Self {
        let scene = Scene::new(room, pose);
        let d03 = *laser == SensorRig::Centered.lidar();
        Self {
            ms,
            pose,
            attitude: scene.attitude,
            wheel_mps: (0., 0.),
            yaw_dps: 0.,
            front: scene.camera(laser, if d03 { FRONT } else { tof::Mount::MOUSE }),
            rear: d03.then(|| scene.camera(laser, REAR)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        patrol::RoomLayout,
        runtime::{ExperimentRuntime, RuntimeCommand, RuntimeConfig, SensorOverride},
    };

    #[test]
    fn laser_clears_low_targets_depth_sees_first_surface_and_floor() {
        let rig = SensorRig::Centered.lidar();
        let mut ahead = Vec::new();
        for front in Fixture::ALL {
            let room = DynamicRoom::test_lane(Lane {
                front,
                ..Default::default()
            });
            let sample = room.simulate_scan_at(Pose::default(), &rig, [90.])[0];
            if front == Fixture::TableLeg {
                assert_eq!(sample.range_mm, 337);
            } else {
                assert_eq!(sample.range_mm, 1647, "{front:?}");
            }
            let frame = Capture::new(&room, Pose::default(), &rig, 0);
            let at = |row| FRONT.point(3, row, frame.front.raw_mm[row][3]).unwrap();
            match front {
                Fixture::Clear => assert!(at(7)[2].abs() < 0.5),
                Fixture::LowBox => assert!((at(5)[1] - 337.).abs() < 0.6),
                Fixture::Overhang => assert!((at(1)[1] - 377.).abs() < 0.6),
                Fixture::StepDown => assert!((at(7)[2] + 95.).abs() < 0.6),
                _ => {}
            }
            ahead.push(frame.front.raw_mm);
            assert!(
                (REAR.point(3, 7, frame.rear.unwrap().raw_mm[7][3]).unwrap()[2] + 95.).abs() < 0.6
            );
        }
        for i in 1..ahead.len() {
            assert_ne!(ahead[0], ahead[i], "{:?}", Fixture::ALL[i]);
        }
    }

    #[test]
    fn captures_follow_pose_and_clock_across_drops_reset_and_checkpoint() {
        let mut rt = ExperimentRuntime::new(RuntimeConfig {
            simulate_depth: true,
            physical_mount: SensorRig::Centered.lidar(),
            ..RuntimeConfig::for_layout(RoomLayout::TestLane)
        });
        rt.execute(RuntimeCommand::AddSensorOverride(
            SensorOverride::DropScan { scan_seq: 2 },
        ));
        rt.execute(RuntimeCommand::SetManualWheels {
            left_mps: 0.1,
            right_mps: -0.1,
        });
        rt.step_ticks(11);
        let window = rt.depth_window().to_vec();
        assert_eq!(
            window.iter().map(|d| d.ms).collect::<Vec<_>>(),
            vec![0, 100, 200]
        );
        assert_ne!(window[0].pose, window[2].pose);
        assert_eq!(window[2].wheel_mps, (0.1, -0.1));
        assert!(window[2].yaw_dps > 60.);
        let mark = rt.checkpoint();
        rt.execute(RuntimeCommand::Reset);
        assert_eq!(rt.depth_window(), &window[..1]);
        rt.restore(mark);
        assert_eq!(rt.depth_window(), window);
        let original = Capture::new(rt.room(), rt.pose(), &Mount::mouse(), 0);
        assert!(original.rear.is_none() && original.front.mount == tof::Mount::MOUSE);
    }
}
