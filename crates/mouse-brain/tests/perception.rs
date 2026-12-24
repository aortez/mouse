use mouse_brain::{
    Config, Error, LIDAR, Mount, Pose, Run, Source, Stamp, Timing,
    perception::Tracking,
    recording::{Recorder, Registry},
    sensors::{IMU, Imu, WHEELS, Wheels},
};
use mouse_sim::patrol::DynamicRoom;

fn run() -> Run {
    Run::open(Source::Live, Config::default()).unwrap()
}

fn packet(ticks: i64) -> Wheels {
    let speed = if ticks == 0 { 0. } else { 0.12 };
    Wheels {
        l_mps: speed,
        r_mps: speed,
        el_ticks: Some(ticks),
        er_ticks: Some(ticks),
        ..Wheels::default()
    }
}

fn observe(run: &mut Run, index: u64, driving: bool) {
    let mount = Mount::mouse();
    let samples = DynamicRoom::default().simulate_scan(Pose::default(), &mount);
    let mut stamp = Stamp::new(LIDAR, index, index * 100, "ld19", "inline");
    stamp.timing = Timing::Receipt;
    run.track_scan(stamp, mount, samples, Tracking::Rover { driving })
        .unwrap();
}

#[test]
fn live_recording_replays_tracking_and_independent_laser_fixes_at_every_cursor() {
    let mut live = run();
    let mut bytes = Vec::new();
    let mut recorder = Recorder::new(&mut bytes, &live).unwrap();
    let mut expected = Vec::new();
    for i in 1..=12 {
        live.receive_telemetry(i * 100 - 50, Imu::gyro_only(7), packet(0))
            .unwrap();
        observe(&mut live, i, i == 3);
        let point = live.snapshot();
        assert_eq!(point.map_revision(), if i < 10 { 1 } else { 2 });
        if i < 3 {
            assert!(point.last_lidar_fix().is_none());
        } else {
            assert_eq!(
                point.last_lidar_fix().unwrap().at_ms,
                if i < 10 { 300 } else { 1000 }
            );
        }
        recorder.flush_run(&live).unwrap();
        expected.push(point);
    }
    let before = live.snapshot();
    live.receive_telemetry(1250, Imu::gyro_only(7), packet(100))
        .unwrap();
    assert!(live.point().pose().y_m > before.pose().y_m + 0.01);
    assert_eq!(live.point().last_lidar_fix(), before.last_lidar_fix());
    live.reset_map(1260).unwrap();
    assert_eq!(live.point().pose(), Pose::default());
    assert_eq!(live.point().map_revision(), 0);
    assert!(live.point().sectors().is_empty());
    assert!(live.point().last_lidar_fix().is_none());
    live.receive_telemetry(1300, Imu::gyro_only(7), packet(200))
        .unwrap();
    assert!(
        live.point().pose().y_m > 0.01,
        "reset retains the encoder baseline"
    );
    live.correct_pose(Pose {
        x_m: 0.35,
        y_m: -0.1,
        heading_deg: 75.,
    })
    .unwrap();
    recorder.flush_run(&live).unwrap();

    let mut visits = expected.iter();
    let replay = Registry::default()
        .replay(bytes.as_slice(), |r| {
            let point = r.point();
            if point.last_event().unwrap().scan.is_some() {
                let original = visits.next().unwrap();
                assert_eq!(point.cursor().index(), original.cursor().index());
                assert_eq!(point.scan(), original.scan());
                assert_eq!(point.last_lidar_fix(), original.last_lidar_fix());
                assert_eq!(point.sectors(), original.sectors());
                assert_eq!(point.map_revision(), original.map_revision());
                for y in 0..point.grid().rows() {
                    for x in 0..point.grid().cols() {
                        assert_eq!(point.grid().log_odds(x, y), original.grid().log_odds(x, y));
                    }
                }
            }
            Ok(())
        })
        .unwrap();
    assert!(visits.next().is_none());
    assert_eq!(live.point().pose(), replay.point().pose());
    assert_eq!(replay.point().map_epoch(), 1);
    assert_eq!(
        replay.point().latest::<Wheels>(WHEELS).unwrap().stamp.seq,
        14
    );
    assert!(replay.point().last_lidar_fix().is_none());
}

#[test]
fn rejected_wheel_packet_cannot_leave_new_imu_or_advance_time() {
    let mut r = run();
    r.receive_telemetry(50, Imu::gyro_only(5), packet(0))
        .unwrap();
    let prior = r.snapshot();
    let bad = Wheels {
        l_mps: f64::NAN,
        ..packet(50)
    };
    assert!(r.receive_telemetry(100, Imu::gyro_only(500), bad).is_err());
    assert!(
        r.receive_telemetry(40, Imu::gyro_only(300), packet(50))
            .is_err()
    );
    let stamp = Stamp::new(WHEELS, 2, 100, "chassis", "mouse_v1");
    assert!(r.publish(stamp, packet(50)).is_err());
    assert_eq!(r.point().cursor(), prior.cursor());
    assert_eq!(r.point().decision_ms(), 50);
    assert_eq!(r.point().pose(), prior.pose());
    assert_eq!(r.point().latest::<Imu>(IMU).unwrap().value.gyro_z_raw, 5);
    assert_eq!(r.point().at(49).unwrap_err(), Error::ClockReversed);
    let at = prior.at(500).unwrap();
    assert_eq!(at.report().sensors.len(), 2);
    assert!(at.report().sensors.iter().all(|s| s.age_ms == 450));
    assert_eq!(
        at.fresh::<Wheels>(WHEELS, 100).unwrap_err(),
        Error::Stale {
            age_ms: 450,
            max_age_ms: 100
        }
    );
    r.receive_telemetry(100, Imu::gyro_only(5), packet(50))
        .unwrap();
    assert_eq!(at.report().wheels.unwrap().el_ticks, Some(0));
    assert_eq!(r.point().report().wheels.unwrap().el_ticks, Some(50));
}

#[test]
fn tracked_scan_rejection_precedes_all_map_mutations() {
    let mut r = run();
    observe(&mut r, 1, false);
    let before = r.snapshot();
    let mut s = Stamp::new(LIDAR, 1, 200, "ld19", "inline");
    let scan = before.scan().unwrap();
    for i in 0..3 {
        if i == 1 {
            s.seq = 2;
            s.available_ms = 199;
        }
        if i == 2 {
            s.available_ms = 200;
            s.valid = false;
        }
        assert!(
            r.track_scan(
                s.clone(),
                scan.mount.clone(),
                scan.samples.clone(),
                Tracking::Rover { driving: true }
            )
            .is_err()
        );
    }
    assert_eq!(r.point().cursor(), before.cursor());
    assert_eq!(r.point().map_revision(), before.map_revision());
    assert_eq!(r.point().last_lidar_fix(), None);
    assert_eq!(r.point().pose(), before.pose());
    assert_eq!(r.point().scan(), before.scan());
}

#[test]
fn perception_report_acoustic_picks_newest_channel_and_omits_invalid_or_clipped() {
    use mouse_brain::sensors::{AcousticFeatures, CAMERA_MIC, CHASSIS_MIC};

    let mk_feat = |rms: f64, clipped: bool| AcousticFeatures {
        sample_rate_hz: 48_000,
        window_samples: 1024,
        hop_samples: 1024,
        analysis_channel: "mix(auto)".to_owned(),
        rms_dbfs: rms,
        sub_db: -50.0,
        low_db: -50.0,
        mid_db: -50.0,
        hi_db: -50.0,
        ultra_db: -60.0,
        peak_hz: 1000.0,
        low_mid_peak_hz: 1000.0,
        low_mid_tonality_db: 5.0,
        spectral_flux: 0.5,
        clipped,
    };

    let mut r = run();
    assert!(r.point().report().acoustic.is_none());

    // Valid chassis reading -> exposed.
    r.publish(
        Stamp::new(CHASSIS_MIC, 1, 100, "chassis_audio_hat", "48000hz"),
        mk_feat(-40.0, false),
    )
    .unwrap();
    assert_eq!(r.point().report().acoustic.unwrap().rms_dbfs, -40.0);

    // Newer invalid camera reading must NOT silently fall back to older valid chassis reading.
    let mut bad_cam = Stamp::new(CAMERA_MIC, 1, 120, "gimbal_camera_mic", "48000hz");
    bad_cam.valid = false;
    r.publish(bad_cam, mk_feat(-10.0, false)).unwrap();
    assert!(r.point().report().acoustic.is_none());

    // Newer valid camera reading with clipped=true is also omitted (matching AcousticWindow).
    r.publish(
        Stamp::new(CAMERA_MIC, 2, 140, "gimbal_camera_mic", "48000hz"),
        mk_feat(-0.1, true),
    )
    .unwrap();
    assert!(r.point().report().acoustic.is_none());

    // Recovery to valid unclipped camera reading re-exposes Report.acoustic.
    r.publish(
        Stamp::new(CAMERA_MIC, 3, 160, "gimbal_camera_mic", "48000hz"),
        mk_feat(-35.0, false),
    )
    .unwrap();
    assert_eq!(r.point().report().acoustic.unwrap().rms_dbfs, -35.0);
}
