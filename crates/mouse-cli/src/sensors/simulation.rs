//! A parked, level rover looking over a low box. Only the generator knows
//! the scene. The same observers consume synthetic and recorded samples.
use mouse_brain::{
    Config, Mount, Pose, Run, Scan, Source, Stamp,
    sensors::{DepthFrame, FRONT_DEPTH, IMU, Imu},
};
use mouse_sim::{patrol::DynamicRoom, tof};

fn scene(wall_mm: f64) -> DepthFrame {
    let mount = tof::Mount::MOUSE;
    let raw_mm = std::array::from_fn(|r| {
        std::array::from_fn(|c| {
            let [x, y, z] = mount.ray(c, r);
            let wall = wall_mm / y;
            let floor = if z < 0. {
                -mount.height_mm / z
            } else {
                f64::INFINITY
            };
            let face = 300. / y;
            let hit = (face * x).abs() < 95. && (0. ..=70.).contains(&(mount.height_mm + face * z));
            let top = (70. - mount.height_mm) / z;
            let hits_top = (300. ..=450.).contains(&(top * y)) && (top * x).abs() < 95.;
            let depth = if hit {
                face
            } else if hits_top {
                top
            } else {
                floor.min(wall)
            };
            depth.round() as u16
        })
    });
    DepthFrame { mount, raw_mm }
}

pub(super) fn demo(mut visit: impl FnMut(&Run) -> Result<(), String>) -> Result<Run, String> {
    let mut run = Run::open(Source::Simulation, Config::default()).map_err(|e| e.to_string())?;
    // Put the tall box behind the scanner. The low box is below the laser.
    let room = DynamicRoom {
        fixed_box_center: [0., -0.8],
        movable_box_present: false,
        ..DynamicRoom::default()
    };
    let pose = Pose::default();
    let mount = Mount::mouse();
    let wall = (f64::from(room.outer_max[1]) - mount.forward_offset_m) * 1000.
        - tof::Mount::MOUSE.forward_mm;
    for step in 0..=10 {
        let ms = step * 50;
        let stamp = Stamp::new(IMU, step, ms, "esp32_imu", "raw_counts");
        run.publish(
            stamp,
            Imu {
                gyro_z_raw: if step == 3 { -16 } else { 0 },
                gyro_xy_raw: Some([0, 0]),
                accel_raw: Some([0., 0., 8192.]),
                device_ms: Some(ms as u32),
            },
        )
        .map_err(|e| e.to_string())?;
        visit(&run)?;
        if step % 2 == 0 {
            run.ingest(
                ms,
                Scan {
                    seq: step / 2,
                    captured_ms: ms,
                    pose,
                    mount: mount.clone(),
                    samples: room.simulate_scan(pose, &mount),
                    integrate_map: true,
                },
            )
            .map_err(|e| e.to_string())?;
            visit(&run)?;
        }
        // One depth frame arrives after a newer IMU packet. Drop frame 2.
        if matches!(step, 1 | 3 | 7 | 9) {
            let mut stamp = Stamp::new(FRONT_DEPTH, step / 2, ms - 25, "tof", "mouse_v1");
            stamp.available_ms = ms + 10;
            run.publish(stamp, scene(wall)).map_err(|e| e.to_string())?;
            visit(&run)?;
        }
    }
    Ok(run)
}
