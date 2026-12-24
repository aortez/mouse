use mouse_brain::{
    Config, Error, LIDAR, Mount, PolarV1, Pose, Run, Sample, Scan, Source, Stamp,
    processing::{AcousticWindow, AcousticWithImu, DepthWithImu, ImuWindow, ProjectDepth},
    recording::{Recorder, Registry},
    sensors::{AcousticFeatures, CAMERA_MIC, DepthFrame, FRONT_DEPTH, IMU, Imu},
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

fn acoustic_sample(low_db: f64, tonality_db: f64, flux: f64, clipped: bool) -> AcousticFeatures {
    AcousticFeatures {
        sample_rate_hz: 48_000,
        window_samples: 1024,
        hop_samples: 1024,
        analysis_channel: "mix(auto)".into(),
        rms_dbfs: -25.0,
        sub_db: -52.0,
        low_db,
        mid_db: -38.0,
        hi_db: -34.0,
        ultra_db: -30.0,
        peak_hz: 1078.0,
        low_mid_peak_hz: 1078.0,
        low_mid_tonality_db: tonality_db,
        spectral_flux: flux,
        clipped,
    }
}

#[test]
fn acoustic_window_pairs_causally_with_imu_round_trips_and_rejects_invalid_frames() {
    const AC_WIN: AcousticWindow<'static> = AcousticWindow {
        sensor: CAMERA_MIC,
        length_ms: 200,
        max_age_ms: 100,
    };
    const AC_JOIN: AcousticWithImu<'static> = AcousticWithImu {
        acoustic: AC_WIN,
        imu: WINDOW,
    };

    // Payload validation rejects nonfinite, out-of-range dB, bad window size, and >Nyquist peaks.
    let mut bad = acoustic_sample(-45.0, 20.0, 3.0, false);
    bad.window_samples = 1000;
    assert!(matches!(
        open(8).publish(stamp(CAMERA_MIC, 1, 10), bad),
        Err(Error::Invalid(_))
    ));
    let mut bad_nyq = acoustic_sample(-45.0, 20.0, 3.0, false);
    bad_nyq.peak_hz = 25_000.0;
    assert!(matches!(
        open(8).publish(stamp(CAMERA_MIC, 1, 10), bad_nyq),
        Err(Error::Invalid(_))
    ));
    let mut bad_db = acoustic_sample(-160.0, 20.0, 3.0, false);
    bad_db.low_db = -160.0;
    assert!(matches!(
        open(8).publish(stamp(CAMERA_MIC, 1, 10), bad_db),
        Err(Error::Invalid(_))
    ));
    let mut bad_flux = acoustic_sample(-45.0, 20.0, 1e308, false);
    bad_flux.spectral_flux = 1e308;
    assert!(matches!(
        open(8).publish(stamp(CAMERA_MIC, 1, 10), bad_flux),
        Err(Error::Invalid(_))
    ));

    // Causal pairing: delayed acoustic frame captured at 150 ms arriving at 200 ms must join
    // IMU packet at 120 ms (NOT later motion at 175 ms!), while leaving front_depth untouched.
    let mut run = open(32);
    let mut bytes = Vec::new();
    let mut rec = Recorder::new(&mut bytes, &run).unwrap();

    run.publish(stamp(FRONT_DEPTH, 1, 100), frame()).unwrap();
    rec.flush_run(&run).unwrap();
    run.publish(stamp(IMU, 8, 120), imu(-10)).unwrap();
    rec.flush_run(&run).unwrap();
    run.publish(
        stamp(CAMERA_MIC, 1, 120),
        acoustic_sample(-50.0, 14.0, 2.0, false),
    )
    .unwrap();
    rec.flush_run(&run).unwrap();
    run.publish(stamp(IMU, 9, 175), imu(-50)).unwrap();
    rec.flush_run(&run).unwrap();

    let mut delayed = stamp(CAMERA_MIC, 2, 150);
    delayed.available_ms = 200;
    run.publish(delayed, acoustic_sample(-30.0, 24.0, 6.5, false))
        .unwrap();
    rec.flush_run(&run).unwrap();

    let direct_point = run.snapshot();
    let (direct_ac, direct_imu) = direct_point.process(&AC_JOIN).unwrap();
    assert_eq!(direct_ac.samples, 2);
    assert_eq!(direct_ac.last_ms, 150);
    // Verify exact linear-power average of -50.0 dB and -30.0 dB: 10*log10((1e-5 + 1e-3)/2).
    let expected_low_db = 10.0 * ((1e-5_f64 + 1e-3_f64) / 2.0).log10();
    assert!(
        (direct_ac.low_db - expected_low_db).abs() < 1e-9,
        "low_db={} expected={expected_low_db}",
        direct_ac.low_db
    );
    assert_eq!(direct_ac.max_low_db, -30.0);
    assert_eq!(direct_ac.max_tonality_db, 24.0);
    assert_eq!(direct_ac.dominant_low_mid_peak_hz, 1078.0);
    assert_eq!(direct_ac.max_spectral_flux, 6.5);
    assert_eq!(direct_imu.first_seq, 8);
    assert_eq!(direct_imu.last_seq, 8);
    assert_eq!(direct_imu.gyro_z_cw_dps, 10. / 16.384);
    assert!(direct_point.fresh::<DepthFrame>(FRONT_DEPTH, 200).is_ok());

    // B4 strict receipt-time cutoff: (a) IMU captured at 120 ms but received at 180 ms MUST be
    // excluded from an acoustic frame captured at 150 ms (available at 200 ms); (b) a same-ms
    // IMU delivered at a later cursor MUST NOT leak when reprocessing the same acoustic frame.
    let mut strict_run = open(16);
    strict_run.publish(stamp(IMU, 1, 110), imu(-10)).unwrap();
    let mut delayed_imu = stamp(IMU, 2, 120);
    delayed_imu.available_ms = 180;
    strict_run.publish(delayed_imu, imu(-80)).unwrap();
    let mut ac_at_150 = stamp(CAMERA_MIC, 1, 150);
    ac_at_150.available_ms = 200;
    strict_run
        .publish(ac_at_150, acoustic_sample(-40.0, 18.0, 3.0, false))
        .unwrap();
    let (_, strict_imu) = strict_run.snapshot().process(&AC_JOIN).unwrap();
    assert_eq!(
        strict_imu.last_seq, 1,
        "IMU received at 180 ms must not join acoustic captured at 150 ms"
    );

    let mut tie_run = open(16);
    tie_run.publish(stamp(IMU, 1, 100), imu(-10)).unwrap();
    tie_run
        .publish(
            stamp(CAMERA_MIC, 1, 150),
            acoustic_sample(-40.0, 18.0, 3.0, false),
        )
        .unwrap();
    let at_ac = tie_run.snapshot().process(&AC_JOIN).unwrap();
    assert_eq!(at_ac.1.last_seq, 1);
    tie_run.publish(stamp(IMU, 2, 150), imu(-99)).unwrap();
    let after_same_ms_imu = tie_run.snapshot().process(&AC_JOIN).unwrap();
    assert_eq!(
        after_same_ms_imu.1.last_seq, 1,
        "same-ms IMU arriving after acoustic cursor must not leak on reprocessing"
    );

    // Replay through Registry::default() must produce identical AcousticSummary + InertialSummary.
    let mut replayed = None;
    Registry::default()
        .replay(bytes.as_slice(), |r| {
            let p = r.snapshot();
            if p.last_event()
                .and_then(|e| e.observation.as_ref())
                .is_some_and(|o| o.stamp.sensor == CAMERA_MIC && o.stamp.seq == 2)
            {
                replayed = Some(p.process(&AC_JOIN).map_err(|e| e.to_string())?);
            }
            Ok(())
        })
        .unwrap();
    assert_eq!(replayed, Some((direct_ac, direct_imu)));

    // A clipped frame supersedes earlier valid readings and invalidates the acoustic window.
    run.publish(
        stamp(CAMERA_MIC, 3, 210),
        acoustic_sample(-10.0, 30.0, 9.0, true),
    )
    .unwrap();
    assert_eq!(run.snapshot().process(&AC_WIN), Err(Error::InvalidReading));

    // Changing FFT geometry inside a window fails explicitly.
    let mut run2 = open(16);
    run2.publish(
        stamp(CAMERA_MIC, 1, 100),
        acoustic_sample(-50.0, 14.0, 2.0, false),
    )
    .unwrap();
    let mut changed = acoustic_sample(-48.0, 15.0, 2.5, false);
    changed.hop_samples = 512;
    run2.publish(stamp(CAMERA_MIC, 2, 120), changed).unwrap();
    assert!(matches!(
        run2.snapshot().process(&AC_WIN),
        Err(Error::Invalid(_))
    ));

    // Map reset clears the acoustic window cleanly without breaking subsequent sequence tracking.
    run.reset_map(250).unwrap();
    assert_eq!(run.snapshot().process(&AC_WIN), Err(Error::Unavailable));
    run.publish(
        stamp(CAMERA_MIC, 5, 260),
        acoustic_sample(-49.0, 12.0, 1.5, false),
    )
    .unwrap();
    assert_eq!(run.snapshot().last_event().unwrap().missing_before, 1);
    assert_eq!(run.snapshot().process(&AC_WIN).unwrap().samples, 1);
}
