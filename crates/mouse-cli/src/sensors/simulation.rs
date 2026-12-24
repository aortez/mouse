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

/// Synthetic parked stations. Supply only raw samples and the registered
/// turn-centre poses. The observer gets no visibility or removal labels.
pub(super) fn tracks(mut visit: impl FnMut(&Run) -> Result<(), String>) -> Result<Run, String> {
    use mouse_brain::terrain::BURST;
    let mut run = Run::open(Source::Simulation, Config::default()).map_err(|e| e.to_string())?;
    let mut floor = [[4000; 8]; 8];
    floor[5][2..=4].fill(430);
    floor[6][2..=4].fill(300);
    let mut face = floor;
    face[5][2..=4].fill(305);
    let mut partial = floor;
    partial[5][3] = 305;
    let mut seq = 0;
    for (at, heading_deg, grid) in [
        (0, 0., face),
        (3000, 90., floor),
        (6000, 90., [[4000; 8]; 8]),
        (12000, 0., partial),
        (12600, 0., face),
        (13200, 0., floor),
        (13800, 0., floor),
        (14400, 0., floor),
    ] {
        station(
            &mut run,
            &mut seq,
            at,
            Pose {
                heading_deg,
                ..Pose::default()
            },
            [grid; BURST],
            &mut visit,
        )?;
    }
    Ok(run)
}

/// A known turn-centre pose and one stationary depth burst. Pose changes
/// between stations stand in for registration, with no simulated traversal.
pub(super) fn station(
    run: &mut Run,
    seq: &mut u64,
    at: u64,
    pose: Pose,
    grids: [tof::Grid; mouse_brain::terrain::BURST],
    mut visit: impl FnMut(&Run) -> Result<(), String>,
) -> Result<(), String> {
    use mouse_brain::sensors::Wheels;
    run.advance_to(at).map_err(|e| e.to_string())?;
    run.correct_pose(pose).map_err(|e| e.to_string())?;
    visit(run)?;
    for (i, grid) in grids.into_iter().enumerate() {
        let ms = at + i as u64 * 66;
        *seq += 1;
        run.receive_telemetry(
            ms,
            Imu {
                gyro_z_raw: 0,
                gyro_xy_raw: None,
                accel_raw: Some([0., 0., 8200. + (i % 3) as f64 - 1.]),
                device_ms: Some(ms as u32),
            },
            Wheels {
                device_seq: Some(*seq),
                el_ticks: Some(0),
                er_ticks: Some(0),
                ..Wheels::default()
            },
        )
        .map_err(|e| e.to_string())?;
        visit(run)?;
        run.receive_depth(ms, Some(grid))
            .map_err(|e| e.to_string())?;
        visit(run)?;
    }
    Ok(())
}

/// An ideal synthetic IMU with body-aligned axes. This calibration is
/// only supplied to the simulated source, never loaded for a recording.
pub(super) fn alignment() -> Result<mouse_brain::terrain::Alignment, String> {
    use mouse_brain::terrain::{Alignment, Gravity};
    Alignment::fit(
        [[0., 0., 8200.], [0., 700., 8170.], [-500., 0., 8185.]].map(|mean_counts| Gravity {
            mean_counts,
            samples: 70,
            rms_fraction: 0.001,
        }),
    )
    .map_err(String::from)
}

pub(super) fn parked(
    scene: mouse_sim::terrain::Scene,
    mut visit: impl FnMut(&Run) -> Result<(), String>,
) -> Result<Run, String> {
    use mouse_brain::{sensors::Wheels, terrain::BURST};
    use mouse_sim::{runtime::SimRng, terrain::render};
    let mut run = Run::open(Source::Simulation, Config::default()).map_err(|e| e.to_string())?;
    let truth = scene.rays();
    let up = scene.attitude().up_body;
    let mut rng = SimRng::new(0);
    // Independent 20 Hz ESP32 and ~15 Hz Pico receipts at one fixed pose.
    let mut ms = 0;
    for i in 0..BURST {
        let at = i as u64 * 66;
        while ms <= at {
            let mut accel = up.map(|x| x * 8200.);
            accel[2] += (ms / 50 % 3) as f64 - 1.;
            let imu = Imu {
                gyro_z_raw: 0,
                gyro_xy_raw: Some([0; 2]),
                accel_raw: Some(accel),
                device_ms: Some(ms as u32),
            };
            let wheels = Wheels {
                el_ticks: Some(0),
                er_ticks: Some(0),
                device_seq: Some(ms / 50),
                ..Wheels::default()
            };
            run.receive_telemetry(ms, imu, wheels)
                .map_err(|e| e.to_string())?;
            visit(&run)?;
            ms += 50;
        }
        run.receive_depth(at, Some(render(&truth, &mut rng)))
            .map_err(|e| e.to_string())?;
        visit(&run)?;
    }
    Ok(run)
}
