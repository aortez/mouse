use mouse_brain::{
    Config, Error, Pose, Run, Scan, Source,
    sensors::{Imu, Wheels},
    terrain::{Alignment, Finding, Gravity, Terrain, tracks::Tracker},
};
use mouse_sim::{
    ld19,
    rig::SensorRig,
    runtime::SimRng,
    spatial_memory::{Evidence as TrackEvidence, State},
    terrain::{Course, Scene, render},
};

fn processor() -> Terrain {
    let refs =
        [[0., 0., 8200.], [0., 700., 8170.], [-500., 0., 8185.]].map(|mean_counts| Gravity {
            mean_counts,
            samples: 75,
            rms_fraction: 0.001,
        });
    Terrain {
        alignment: Some(Alignment::fit(refs).unwrap()),
    }
}

fn feedback(i: u64) -> (Imu, Wheels) {
    (
        Imu {
            gyro_z_raw: -12,
            gyro_xy_raw: None,
            accel_raw: Some([0., 0., 8200. + (i % 2) as f64]),
            device_ms: Some(500 + i as u32 * 60),
        },
        Wheels {
            el_ticks: Some(4),
            er_ticks: Some(5),
            device_seq: Some(i),
            ..Wheels::default()
        },
    )
}

fn feed(r: &mut Run, span: std::ops::Range<u64>, change: impl Fn(u64, &mut Imu, &mut Wheels)) {
    feed_on(r, span, change, SensorRig::Original, SensorRig::Original);
}
fn feed_on(
    r: &mut Run,
    span: std::ops::Range<u64>,
    change: impl Fn(u64, &mut Imu, &mut Wheels),
    laser: SensorRig,
    depth: SensorRig,
) {
    let mut rng = SimRng::new(0);
    let rays = Scene::new(Course::Box, 1, 0).unwrap().rays();
    for i in span {
        let ms = i * 60;
        let (mut imu, mut wheels) = feedback(i);
        change(i, &mut imu, &mut wheels);
        r.receive_telemetry(ms, imu, wheels).unwrap();
        if i % 2 == 0 {
            let samples = (0..360)
                .map(|d| ld19::Sample {
                    angle_deg: d as f64,
                    range_mm: 800,
                    confidence: 220,
                })
                .collect();
            r.ingest(
                ms,
                Scan {
                    seq: i / 2,
                    captured_ms: ms,
                    pose: Pose::default(),
                    mount: laser.lidar(),
                    samples,
                    integrate_map: false,
                },
            )
            .unwrap();
        }
        r.receive_depth_on(ms, Some(render(&rays, &mut rng)), depth)
            .unwrap();
    }
}

#[test]
fn centered_depth_only_uses_matching_scans() {
    for (laser, sweeps) in [(SensorRig::Centered, 5), (SensorRig::Original, 0)] {
        let mut run = Run::open(Source::Live, Config::default()).unwrap();
        feed_on(&mut run, 0..9, |_, _, _| {}, laser, SensorRig::Centered);
        let o = run.point().process(&processor()).unwrap();
        assert_eq!(o.local_map.sweeps, sweeps);
        assert_eq!(o.local_map.lidar_origin_mm, [0., -95., 150.]);
        assert_eq!(o.local_map.depth_frames, 9);
        let mut tracker = Tracker::new(run.point(), processor().alignment.unwrap());
        assert!(tracker.advance(run.point()).unwrap());
        assert_eq!(tracker.report(run.point()).unwrap().tracks.len(), 1);
        run.receive_depth(540, Some([[300; 8]; 8])).unwrap();
        assert!(run.point().process(&processor()).is_err());
    }
}

fn parked() -> Run {
    let mut r = Run::open(Source::Live, Config::default()).unwrap();
    feed(&mut r, 0..9, |_, _, _| {});
    r
}

#[test]
fn tracks_are_disjoint_aged_and_bound_to_one_run_and_map() {
    let mut run = parked();
    let start = run.snapshot();
    let mut tracker = Tracker::new(&start, processor().alignment.unwrap());
    assert!(tracker.advance(&start).unwrap());
    let first = tracker.report(&start).unwrap();
    assert_eq!(first.tracks.len(), 1);
    assert_eq!(first.tracks[0].state, State::Observed);
    assert_eq!(first.tracks[0].hits, 1);
    assert_eq!(first.tracks[0].evidence, TrackEvidence::Hit);
    assert!(!tracker.advance(&start).unwrap());
    let expired = tracker.report(&start.at(12_000).unwrap()).unwrap();
    assert!(expired.unavailable.is_some());
    assert_eq!(expired.tracks[0].state, State::Recheck);
    assert_eq!(expired.tracks[0].age_ms, 12_000 - 480);
    for i in 9..18 {
        feed(&mut run, i..i + 1, |_, _, _| {});
        assert_eq!(tracker.advance(run.point()).unwrap(), i == 17);
    }
    let now = tracker.report(run.point()).unwrap();
    assert_eq!(now.tracks[0].hits, 2);
    assert_eq!(
        now.window.unwrap().first_seq,
        first.window.unwrap().last_seq + 1
    );
    assert!(matches!(tracker.advance(&start), Err(Error::ClockReversed)));
    assert!(matches!(
        tracker.advance(parked().point()),
        Err(Error::ForeignCursor)
    ));
    assert!(tracker.report(&start).is_err());
    run.reset_map(1100).unwrap();
    tracker.advance(run.point()).unwrap();
    let reset = tracker.report(run.point()).unwrap();
    assert!(reset.tracks.is_empty());
    assert!(reset.window.is_none());
    assert_eq!(reset.map_epoch, 1);
    assert_eq!(first.tracks[0].hits, 1);
}

#[test]
fn tracks_reject_motion_bad_calibration_and_invalid_frames_but_keep_the_old_hit() {
    let mut run = parked();
    let mut tracker = Tracker::new(run.point(), processor().alignment.unwrap());
    tracker.advance(run.point()).unwrap();
    feed(&mut run, 9..18, |i, _, w| {
        if i == 12 {
            w.l_mps = 0.12;
        }
    });
    assert!(!tracker.advance(run.point()).unwrap());
    let veto = tracker.report(run.point()).unwrap();
    assert!(veto.unavailable.unwrap().contains("parked"));
    assert_eq!(veto.tracks[0].state, State::Remembered);
    feed(&mut run, 18..27, |_, imu, _| {
        imu.accel_raw.as_mut().unwrap()[2] += 600.;
    });
    tracker.advance(run.point()).unwrap();
    let old = tracker.report(run.point()).unwrap();
    assert!(old.unavailable.unwrap().contains("Gravity magnitude"));
    run.receive_depth(1620, None).unwrap();
    tracker.advance(run.point()).unwrap();
    let invalid = tracker.report(run.point()).unwrap();
    assert!(invalid.unavailable.is_some());
    assert_eq!(invalid.tracks[0].hits, 1);
    assert_eq!(invalid.tracks[0].last_seen_ms, 480);
    assert_eq!(invalid.tracks[0].beyond_windows, 0);
}

#[test]
fn tracks_require_a_supplied_pose_even_with_usable_depth() {
    let mut run = Run::open(Source::Simulation, Config::default()).unwrap();
    let mut tracker = Tracker::new(run.point(), processor().alignment.unwrap());
    let depth = Scene::new(Course::Box, 1, 0).unwrap().rays();
    let mut rng = SimRng::new(1);
    for i in 0..9 {
        let (imu, wheels) = feedback(i);
        run.receive_telemetry(i * 60, imu, wheels).unwrap();
        run.receive_depth(i * 60, Some(render(&depth, &mut rng)))
            .unwrap();
    }
    assert!(run.point().process(&processor()).is_ok());
    assert!(!tracker.advance(run.point()).unwrap());
    let report = tracker.report(run.point()).unwrap();
    assert!(report.unavailable.unwrap().contains("no map pose"));
    assert!(report.tracks.is_empty());
}

#[test]
fn low_box_survives_a_more_distant_laser_and_estimation_is_read_only() {
    let r = parked();
    let p = r.point();
    let cursor = p.cursor();
    let o = p.process(&processor()).unwrap();
    assert_eq!(o.estimate.finding, Finding::Raised);
    assert_eq!(o.estimate.low, 6);
    assert_eq!(o.local_map.sweeps, 5);
    assert!(!o.local_map.lidar.is_empty());
    assert!(
        o.local_map
            .samples
            .iter()
            .any(|s| s.laser_index.is_none() && (s.tof_xyz_mm[1] - 300.).abs() < 5.)
    );
    let detail = serde_json::to_value(processor().inspect(p)).unwrap();
    let report = serde_json::to_value(p.report_with_terrain(Some(processor()), None)).unwrap();
    assert_eq!(report["terrain"], detail["summary"]);
    assert_eq!(
        serde_json::to_value(p.report()).unwrap()["terrain"]["finding"],
        "untrusted_tilt"
    );
    let nearest = detail["summary"]["nearest_low_mm"][1].as_f64().unwrap();
    assert!((nearest - 300.).abs() < 5.);
    let nominal = p.process(&Terrain::default()).unwrap();
    assert_eq!(nominal.estimate.low, 6);
    assert_eq!(nominal.estimate.finding, Finding::UntrustedTilt);
    assert!(nominal.estimate.band.is_none());
    assert_eq!(p.cursor(), cursor);
    assert_eq!(p.map_revision(), 0);
    assert!(
        processor()
            .inspect_parked(p, Some("command in progress"))
            .observation
            .is_none()
    );
}

#[test]
fn broken_depth_stale_data_or_a_reset_cannot_reuse_a_prior_estimate() {
    let mut r = parked();
    let original = r.snapshot();
    let t = processor();
    assert!(matches!(
        original.at(631).unwrap().process(&t),
        Err(Error::Stale { .. })
    ));
    r.receive_depth(540, None).unwrap();
    assert!(matches!(r.point().process(&t), Err(Error::InvalidReading)));
    feed(&mut r, 10..18, |_, _, _| {});
    assert!(r.point().process(&t).is_err());
    feed(&mut r, 18..19, |_, _, _| {});
    assert!(r.point().process(&t).is_ok());
    r.reset_map(1100).unwrap();
    assert!(r.point().process(&t).is_err());
    assert!(original.process(&t).is_ok());
}

#[test]
fn later_feedback_vetoes_motion_without_leaking_into_tilt() {
    let mut r = parked();
    let t = processor();
    let prior = r.point().process(&t).unwrap().estimate.up_body;
    let (mut imu, w) = feedback(9);
    imu.accel_raw = Some([8000., 0., 0.]);
    r.receive_telemetry(540, imu, w).unwrap();
    assert_eq!(r.point().process(&t).unwrap().estimate.up_body, prior);
    let (imu, mut w) = feedback(10);
    w.el_ticks = Some(5);
    r.receive_telemetry(600, imu, w).unwrap();
    assert!(r.point().process(&t).is_err());
}

/// Two 50 ms device samples are read together while a scan match finishes.
/// The short history before the burst contains motion and a different tilt.
fn batched_feedback(history_len: usize, delay_ms: u64, moving: bool) -> Run {
    let mut run = Run::open(
        Source::Live,
        Config {
            history_len,
            ..Config::default()
        },
    )
    .unwrap();
    let mut packets = (0..22)
        .map(|i| {
            let device = i * 50;
            let (mut imu, mut wheels) = feedback(i);
            imu.device_ms = Some(1_000 + device as u32);
            if device < 600 {
                imu.accel_raw = Some([8000., 0., 0.]);
                imu.gyro_z_raw = 300;
                wheels.l_mps = 0.15;
            } else if device == 700 && moving {
                wheels.er_ticks = Some(6);
            }
            let receipt = if device > 600 {
                device.max(650 + delay_ms)
            } else {
                device
            };
            (receipt, imu, wheels)
        })
        .peekable();
    for ms in (600..=1080).step_by(60) {
        while packets.peek().is_some_and(|p| p.0 <= ms) {
            let (t, imu, wheels) = packets.next().unwrap();
            run.receive_telemetry(t, imu, wheels).unwrap();
        }
        run.receive_depth(ms, Some([[300; 8]; 8])).unwrap();
    }
    run
}

#[test]
fn delayed_pair_uses_prior_timestamps_but_only_current_gravity() {
    let fit = |delay| {
        batched_feedback(32, delay, false)
            .point()
            .process(&processor())
            .unwrap()
            .estimate
            .imu
            .unwrap()
    };
    let expected = fit(0);
    let actual = fit(88);
    assert!(actual.tilt.is_some(), "{:?}", actual.error);
    assert_eq!(
        actual.gravity.unwrap().mean_counts,
        expected.gravity.unwrap().mean_counts
    );
    assert_eq!(actual.gravity.unwrap().samples, 10);
}

#[test]
fn prior_timestamps_never_override_parked_feedback_checks() {
    let motion = batched_feedback(32, 88, true);
    assert!(motion.point().process(&processor()).is_err());
    // 50 ms cadence plus 103 ms of delay violates the receipt limit.
    let gap = batched_feedback(32, 103, false);
    assert!(gap.point().process(&processor()).is_err());
}

#[test]
fn evicted_clock_history_falls_back_to_the_burst_alone() {
    // All ten in-window packets fit. The earlier timestamps do not.
    let fit = |delay| {
        batched_feedback(10, delay, false)
            .point()
            .process(&processor())
            .unwrap()
            .estimate
            .imu
            .unwrap()
    };
    assert!(fit(0).tilt.is_some());
    assert_eq!(fit(88).error, Some("Gap in IMU coverage"));
}

#[test]
fn skipped_packets_motion_and_unreliable_gravity_cannot_produce_a_transition() {
    for fault in 0..6 {
        let mut r = Run::open(Source::Live, Config::default()).unwrap();
        feed(&mut r, 0..9, |i, a, w| {
            if i == 3 {
                match fault {
                    0 => w.device_seq = Some(87),
                    1 => w.r_mps = 0.1,
                    2 => a.gyro_z_raw = 85,
                    3 => w.er_ticks = None,
                    4 => a.accel_raw = None,
                    _ => a.accel_raw = Some([3000., 0., 8200.]),
                }
            }
        });
        let result = r.point().process(&processor());
        if fault < 4 {
            assert!(result.is_err())
        } else {
            let e = result.unwrap().estimate;
            assert_eq!(e.finding, Finding::UntrustedTilt);
            assert!(e.band.is_none());
            assert!(e.low > 0);
        }
    }
}

#[test]
fn custom_depth_profile_projects_floor_with_override_mount_and_no_legacy_bias() {
    use mouse_brain::terrain::check::{self, Verdict};
    use mouse_sim::tof::Mount;

    let r06 = Mount {
        forward_mm: 101.5,
        height_mm: 107.0,
        yaw_right_deg: 5.8,
        pitch_down_deg: 8.5,
        roll_right_down_deg: 0.0,
    };
    let mut grid = [[4000u16; 8]; 8];
    for (row, cells) in grid.iter_mut().enumerate().skip(5) {
        for (col, cell) in cells.iter_mut().enumerate() {
            let dz = r06.ray(col, row)[2];
            *cell = (-r06.height_mm / dz).round() as u16;
        }
    }

    let mut run = Run::open(Source::Live, Config::default()).unwrap();
    for i in 0..9u64 {
        let ms = i * 60;
        let (imu, wheels) = feedback(i);
        run.receive_telemetry(ms, imu, wheels).unwrap();
        if i % 2 == 0 {
            let samples = (0..360)
                .map(|d| ld19::Sample {
                    angle_deg: d as f64,
                    range_mm: 1200,
                    confidence: 220,
                })
                .collect();
            run.ingest(
                ms,
                Scan {
                    seq: i / 2,
                    captured_ms: ms,
                    pose: Pose::default(),
                    mount: SensorRig::Centered.lidar(),
                    samples,
                    integrate_map: false,
                },
            )
            .unwrap();
        }
        run.receive_depth_with_mount(ms, Some(grid), r06, "mouse_r06_3p5_v1")
            .unwrap();
    }

    let obs = run.point().process(&processor()).unwrap();
    assert_eq!(obs.local_map.mount, r06);
    assert_eq!(obs.local_map.sweeps, 5);
    assert_eq!(obs.local_map.lidar_origin_mm, [0., -101.5, 150.]);
    assert_eq!(obs.estimate.low, 0);
    assert_eq!(obs.estimate.raised, 0);
    assert_eq!(obs.estimate.finding, Finding::Level);
    for row in &obs.estimate.cells {
        for cell in row.iter().flatten() {
            assert_eq!(cell.correction_mm, 0.0);
            assert!(cell.xyz_mm[2].abs() < 1.0, "cell={cell:?}");
        }
    }

    let chk = check::assess(&obs.local_map, &obs.estimate.cells, 0, None);
    assert_eq!(chk.verdict, Verdict::Consistent);
    let f = chk.floor.unwrap();
    assert!(f.median_abs_error_mm < 0.5);
    assert!((f.pitch_down_deg - 8.5).abs() < 0.1);
}
