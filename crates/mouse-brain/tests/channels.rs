use mouse_brain::{
    Config, Error, LIDAR, Mount, PolarV1, Pose, Run, Sample, Scan, Source, Stamp,
    processing::{DepthWithImu, ImuWindow, ProjectDepth},
    sensors::{DepthFrame, FRONT_DEPTH, IMU, Imu},
};
use mouse_sim::tof;

fn open(history_len: usize) -> Run {
    Run::open(
        Source::Simulation,
        Config {
            history_len,
            ..Config::default()
        },
    )
    .unwrap()
}

fn imu(raw: i64) -> Imu {
    Imu {
        gyro_z_raw: raw,
        gyro_xy_raw: None,
        accel_raw: Some([10., 20., 8000.]),
        device_ms: None,
    }
}

fn stamp(id: &str, seq: u64, ms: u64) -> Stamp {
    Stamp::new(id, seq, ms, "body", "test")
}

fn frame() -> DepthFrame {
    let mut raw_mm = [[4000; 8]; 8];
    raw_mm[5][3] = 305;
    raw_mm[6][3] = 0;
    DepthFrame {
        raw_mm,
        mount: tof::Mount::MOUSE,
    }
}

fn sweep(seq: u64, captured_ms: u64) -> Scan {
    Scan {
        seq,
        captured_ms,
        pose: Pose::default(),
        mount: Mount::mouse(),
        samples: vec![Sample {
            angle_deg: 270.,
            range_mm: 600,
            confidence: 230,
        }],
        integrate_map: true,
    }
}

const WINDOW: ImuWindow<'static> = ImuWindow {
    sensor: IMU,
    length_ms: 150,
    max_age_ms: 50,
};
const JOIN: DepthWithImu<'static> = DepthWithImu {
    depth: ProjectDepth {
        sensor: FRONT_DEPTH,
        max_age_ms: 100,
    },
    imu: WINDOW,
};

#[test]
fn delayed_depth_uses_only_the_past_in_both_clocks() {
    let mut run = open(16);
    run.publish(stamp(IMU, 8, 120), imu(-10)).unwrap();
    let earlier = run.snapshot();
    run.publish(stamp(IMU, 9, 175), imu(-50)).unwrap();
    let mut delayed = stamp(FRONT_DEPTH, 1, 150);
    delayed.available_ms = 200;
    run.publish(delayed, frame()).unwrap();
    let anchor = run.snapshot();
    assert_eq!(earlier.process(&JOIN), Err(Error::Unavailable));
    let (points, result) = anchor.process(&JOIN).unwrap();
    assert_eq!(result.first_seq, 8);
    assert_eq!(result.last_seq, 8);
    assert_eq!(result.gyro_z_cw_dps, 10. / 16.384);
    assert_eq!(points.xyz_mm[5][3], tof::Mount::MOUSE.point(3, 5, 305));
    assert_eq!(points.xyz_mm[5][4], None);
    assert_eq!(points.xyz_mm[6][3], None);
    assert_eq!(anchor.process(&WINDOW).unwrap().last_seq, 9);
    run.publish(stamp(IMU, 12, 220), imu(0)).unwrap();
    assert_eq!(run.snapshot().process(&WINDOW).unwrap().missing_inside, 2);
    assert_eq!(anchor.process(&JOIN).unwrap().1, result);

    // The opposite order: an IMU sample available later cannot rewrite the earlier result.
    let mut other = open(8);
    other.publish(stamp(FRONT_DEPTH, 1, 150), frame()).unwrap();
    let old = other.snapshot();
    let mut late = stamp(IMU, 5, 120);
    late.available_ms = 160;
    other.publish(late, imu(100)).unwrap();
    assert_eq!(old.process(&JOIN), Err(Error::Unavailable));
    assert_eq!(other.snapshot().process(&JOIN).unwrap().1.last_seq, 5);
}

#[test]
fn busy_channels_cannot_evict_the_latest_scan_or_another_device_of_the_same_type() {
    let mut run = open(2);
    let start = run.snapshot().cursor();
    run.ingest(10, sweep(70, 10)).unwrap();
    run.publish(stamp(FRONT_DEPTH, 70, 10), frame()).unwrap();
    let mut rear = frame();
    rear.mount.yaw_right_deg += 180.;
    run.publish(stamp("rear", 1, 10), rear.clone()).unwrap();
    let point = run.snapshot();
    for n in 1..=4 {
        run.publish(stamp(IMU, n, n * 20), imu(1)).unwrap();
    }
    let now = run.snapshot();
    assert_eq!(
        now.sensors().collect::<Vec<_>>(),
        [FRONT_DEPTH, IMU, LIDAR, "rear"]
    );
    assert_eq!(now.latest::<DepthFrame>("rear").unwrap().value, &rear);
    assert_eq!(
        now.latest::<DepthFrame>(FRONT_DEPTH).unwrap().value,
        &frame()
    );
    assert_eq!(now.map_revision(), 1);
    assert_eq!(now.age_ms(), Some(70));
    assert!(now.last_event().unwrap().scan.is_none());
    assert_eq!(now.scan().unwrap().seq, 70);
    assert_eq!(point.latest::<Imu>(IMU).unwrap_err(), Error::Unavailable);
    assert_eq!(run.events(start, 1).err(), Some(Error::Expired));
    assert_eq!(now.window::<Imu>(IMU, 40).unwrap_err(), Error::Expired);
    let rows = now.window::<Imu>(IMU, 39).unwrap();
    assert_eq!(rows.len(), 2);
    assert_eq!(rows[0].stamp.captured_ms, 60);
    assert_eq!(now.between::<Imu>(IMU, 80, 80).unwrap().len(), 1);
    assert!(now.between::<Imu>(IMU, 78, 81).is_err());
    assert_eq!(
        now.latest::<DepthFrame>(IMU).unwrap_err(),
        Error::TypeMismatch
    );
}

#[test]
fn rejected_readings_are_atomic_and_reset_preserves_source_sequences() {
    let mut run = open(8);
    let c = run.publish(stamp(IMU, 5, 25), imu(10)).unwrap();
    assert_eq!(
        run.publish(stamp(IMU, 6, 30), frame()),
        Err(Error::TypeMismatch)
    );
    assert_eq!(
        run.publish(stamp(LIDAR, 1, 100), imu(1)),
        Err(Error::TypeMismatch)
    );
    assert!(run.publish(stamp(LIDAR, 1, 100), sweep(2, 100)).is_err());
    let mut bad = imu(0);
    bad.accel_raw = Some([0., f64::NAN, 1.]);
    assert!(run.publish(stamp(IMU, 6, 120), bad).is_err());
    assert_eq!(
        run.publish(stamp(IMU, 6, 24), imu(10)),
        Err(Error::ClockReversed)
    );
    let mut future = stamp(IMU, 6, 110);
    future.available_ms = 109;
    assert_eq!(run.publish(future, imu(1)), Err(Error::FutureCapture));
    assert_eq!(run.snapshot().cursor(), c);
    assert_eq!(run.snapshot().decision_ms(), 25);
    assert_eq!(run.snapshot().map_revision(), 0);
    run.publish(stamp(FRONT_DEPTH, 1, 30), frame()).unwrap();
    let before = run.snapshot();
    run.reset_map(50).unwrap();
    assert_eq!(run.snapshot().sensors().count(), 0);
    assert_eq!(run.snapshot().process(&JOIN), Err(Error::Unavailable));
    assert!(before.process(&JOIN).is_ok());
    let mut late = stamp(IMU, 6, 46);
    late.available_ms = 55;
    assert_eq!(run.publish(late, imu(1)), Err(Error::PreviousEpoch));
    assert!(matches!(
        run.publish(stamp(IMU, 5, 60), imu(0)),
        Err(Error::OutOfOrder { .. })
    ));
    run.publish(stamp(IMU, 8, 60), imu(0)).unwrap();
    assert_eq!(run.snapshot().last_event().unwrap().missing_before, 2);
    assert_eq!(run.snapshot().window::<Imu>(IMU, 100).unwrap().len(), 1);
}

#[test]
fn stale_invalid_and_mixed_calibration_do_not_become_fresh_observations() {
    let mut run = open(16);
    run.publish(stamp(IMU, 1, 20), imu(1)).unwrap();
    run.advance_to(70).unwrap();
    assert_eq!(run.snapshot().process(&WINDOW).unwrap().last_ms, 20);
    run.advance_to(71).unwrap();
    assert_eq!(
        run.snapshot().process(&WINDOW),
        Err(Error::Stale {
            age_ms: 51,
            max_age_ms: 50
        })
    );
    let mut changed = stamp(IMU, 2, 80);
    changed.calibration = "new".into();
    run.publish(changed, imu(2)).unwrap();
    assert!(matches!(
        run.snapshot().process(&WINDOW),
        Err(Error::Invalid(_))
    ));
    run.ingest(90, sweep(1, 90)).unwrap();
    let mut invalid = stamp(LIDAR, 2, 100);
    invalid.valid = false;
    run.publish(invalid, sweep(2, 100)).unwrap();
    let point = run.snapshot();
    assert_eq!(point.map_revision(), 1);
    assert_eq!(point.scan().unwrap().seq, 2);
    assert_eq!(
        point
            .observe(PolarV1 {
                goal_xy_m: None,
                max_age_ms: 300
            })
            .unwrap_err(),
        Error::InvalidReading
    );
    let mut invalid = stamp(IMU, 3, 110);
    invalid.valid = false;
    run.publish(invalid, imu(3)).unwrap();
    assert_eq!(run.snapshot().process(&WINDOW), Err(Error::InvalidReading));
    assert_eq!(
        run.snapshot().fresh::<Imu>(IMU, 100).unwrap_err(),
        Error::InvalidReading
    );
}
