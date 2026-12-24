use mouse_brain::{Config, Error, ExplorePolicy, Mount, PolarV1, Pose, Run, Sample, Scan, Source};
use mouse_sim::{
    learned_nav::NavNet,
    runtime::{ExperimentRuntime, RuntimeCommand, RuntimeConfig, SensorOverride},
};

const VIEW: PolarV1 = PolarV1 {
    goal_xy_m: Some((0.8, 0.6)),
    max_age_ms: 100,
};

fn sweep(seq: u64, captured_ms: u64) -> Scan {
    Scan {
        seq,
        captured_ms,
        pose: Pose::default(),
        mount: Mount::mouse(),
        samples: vec![Sample {
            angle_deg: 270.0,
            range_mm: 550,
            confidence: 220,
        }],
        integrate_map: true,
    }
}

#[test]
fn delayed_input_and_map_reset_cannot_rewrite_a_decision() {
    let mut run = Run::open(
        Source::Replay,
        Config {
            history_len: 2,
            ..Config::default()
        },
    )
    .unwrap();
    let start = run.snapshot();
    assert_eq!(start.observe(VIEW).unwrap_err(), Error::Unavailable);

    let first = run.ingest(100, sweep(10, 100)).unwrap();
    run.advance_to(180).unwrap();
    let before = run.snapshot();
    let features = before.observe(VIEW).unwrap().to_features();
    let counts = before.grid().counts();
    assert!(counts.occupied > 0);
    assert_eq!(before.age_ms(), Some(80));

    // Captured before the decision, delivered afterwards. Sequence 11 never arrived.
    let mut late = sweep(12, 150);
    late.samples[0].range_mm = 0;
    late.integrate_map = false;
    let second = run.ingest(250, late).unwrap();
    let after = run.snapshot();
    assert_eq!(after.source(), Source::Replay);
    assert_eq!(after.age_ms(), Some(100));
    assert_eq!(after.map_revision(), before.map_revision());
    assert_ne!(after.observe(VIEW).unwrap().to_features(), features);
    let event = run.events(first, 1).unwrap().next().unwrap();
    assert_eq!(event.missing_before, 1);
    assert_eq!(event.available_ms, 250);
    assert_eq!(event.cursor, second);
    assert_eq!(run.events(second, 8).unwrap().count(), 0);

    run.advance_to(251).unwrap();
    assert_eq!(
        run.snapshot().observe(VIEW).unwrap_err(),
        Error::Stale {
            age_ms: 101,
            max_age_ms: 100
        }
    );
    assert!(after.observe(VIEW).is_ok());

    let reset = run.reset_map(300).unwrap();
    let cleared = run.snapshot();
    assert_eq!((cleared.map_epoch(), cleared.map_revision()), (1, 0));
    assert_eq!(cleared.grid().counts().occupied, 0);
    assert_eq!(cleared.observe(VIEW).unwrap_err(), Error::Unavailable);
    assert_eq!(
        cleared.candidates(ExplorePolicy::Geometry).unwrap_err(),
        Error::Unavailable
    );
    assert_eq!(run.events(start.cursor(), 1).err(), Some(Error::Expired));
    let cursors: Vec<_> = run.events(first, 2).unwrap().map(|e| e.cursor).collect();
    assert_eq!(cursors, [second, reset]);
    assert!(
        run.events(second, 1)
            .unwrap()
            .next()
            .unwrap()
            .scan
            .is_none()
    );
    assert_eq!(run.ingest(350, sweep(13, 299)), Err(Error::PreviousEpoch));
    run.ingest(350, sweep(13, 330)).unwrap();
    let new_map = run.snapshot();
    assert_eq!((new_map.map_epoch(), new_map.map_revision()), (1, 1));

    assert_eq!(before.cursor(), first);
    assert_eq!(before.decision_ms(), 180);
    assert_eq!((before.map_epoch(), before.map_revision()), (0, 1));
    assert_eq!(before.observe(VIEW).unwrap().to_features(), features);
    assert_eq!(before.grid().counts(), counts);
}

#[test]
fn input_errors_are_atomic_and_cursors_are_scoped_to_one_run() {
    let mut run = Run::open(Source::Simulation, Config::default()).unwrap();
    let other = Run::open(Source::Simulation, Config::default()).unwrap();
    assert_eq!(
        run.events(other.snapshot().cursor(), 1).err(),
        Some(Error::ForeignCursor)
    );
    let cursor = run.ingest(10, sweep(1, 10)).unwrap();
    let anchor = run.snapshot();
    assert!(matches!(run.events(cursor, 0), Err(Error::Invalid(_))));
    assert_eq!(run.ingest(21, sweep(2, 9)), Err(Error::ClockReversed));
    assert_eq!(
        run.ingest(20, sweep(1, 10)),
        Err(Error::OutOfOrder {
            previous: 1,
            received: 1
        })
    );
    assert_eq!(run.ingest(20, sweep(2, 21)), Err(Error::FutureCapture));
    assert_eq!(run.reset_map(9), Err(Error::ClockReversed));
    assert_eq!(run.ingest(9, sweep(2, 8)), Err(Error::ClockReversed));
    let mut invalid = sweep(2, 11);
    invalid.pose.heading_deg = f64::NAN;
    assert!(matches!(run.ingest(32, invalid), Err(Error::Invalid(_))));
    assert_eq!(run.snapshot().cursor(), cursor);
    assert_eq!(run.snapshot().decision_ms(), 10);
    assert_eq!(run.snapshot().grid().counts(), anchor.grid().counts());
    assert_eq!(run.ingest(11, sweep(2, 11)).unwrap().index(), 2);

    for config in [
        Config {
            cell_m: 0.,
            ..Config::default()
        },
        Config {
            half_extent_m: f64::INFINITY,
            ..Config::default()
        },
        Config {
            half_extent_m: 1e12,
            ..Config::default()
        },
        Config {
            history_len: 0,
            ..Config::default()
        },
    ] {
        assert!(Run::open(Source::Replay, config).is_err());
    }
}

#[test]
fn features_keep_masked_missing_and_distant_returns_distinct() {
    let mut run = Run::open(Source::Replay, Config::default()).unwrap();
    let mut scan = sweep(1, 0);
    scan.samples[0].range_mm = 3000;
    run.ingest(0, scan).unwrap();
    let point = run.snapshot();
    let features = point.observe(VIEW).unwrap().to_features();
    assert_eq!(&features[0..3], &[0., 0., 0.]); // distant hit
    assert_eq!(&features[27..30], &[0., 0., 1.]); // no right return
    assert_eq!(&features[54..57], &[0., 1., 0.]); // rear occlusion
    assert_eq!(&features[108..], &[0.8, 0.6, 0.4_f32.tanh()]);
    let without_goal = point
        .observe(PolarV1 {
            goal_xy_m: None,
            ..VIEW
        })
        .unwrap();
    assert_eq!(&without_goal.to_features()[108..], &[0., 0., 0.]);
}

#[test]
fn native_simulator_sweeps_match_without_packet_conversion() {
    let mut sim = ExperimentRuntime::new(RuntimeConfig::default());
    sim.execute(RuntimeCommand::AddSensorOverride(
        SensorOverride::DropScan { scan_seq: 2 },
    ));
    let mut run = Run::open(Source::Simulation, Config::default()).unwrap();
    let net = NavNet::pretrained();
    let mut first = None;
    for seq in 1..=3 {
        if seq > 1 {
            sim.execute(RuntimeCommand::TriggerSingleScan {
                advance_time_s: 0.1,
            });
        }
        if seq == 2 {
            run.advance_to(100).unwrap();
            continue;
        }
        let ms = (seq - 1) * 100;
        let scan = Scan {
            seq: sim.series().last().unwrap().scan_seq,
            captured_ms: ms,
            pose: sim.pose(),
            mount: sim.estimated_mount().clone(),
            samples: sim.last_samples().to_vec(),
            integrate_map: true,
        };
        assert_eq!(scan.samples.len(), 501);
        run.ingest(ms, scan).unwrap();
        let point = run.snapshot();
        let polar = point.observe(VIEW).unwrap();
        let reference = sim.polar_observation(VIEW.goal_xy_m);
        assert_eq!(polar.to_features(), reference.to_features());
        assert_eq!(
            net.forward(&polar.to_features()),
            sim.nav_net().forward(&reference.to_features())
        );
        assert_eq!(
            point.candidates(ExplorePolicy::Geometry).unwrap(),
            sim.candidates()
        );
        assert_eq!(point.grid().counts(), sim.grid().counts());
        if seq == 1 {
            first = Some(point);
        } else {
            assert_eq!(point.last_event().unwrap().missing_before, 1);
            assert_eq!(first.as_ref().unwrap().map_revision(), 1);
        }
    }
}
