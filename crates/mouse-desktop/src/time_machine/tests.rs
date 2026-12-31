use super::*;
use mouse_sim::{
    reflex::ReflexVeto,
    runtime::{PerturbationModel, SensorOverride},
};

fn lane() -> RuntimeConfig {
    RuntimeConfig {
        simulate_depth: true,
        physical_mount: SensorRig::Centered.lidar(),
        estimated_mount: SensorRig::Centered.lidar(),
        ..RuntimeConfig::for_layout(RoomLayout::TestLane)
    }
}

fn drive(v: f64) -> RuntimeCommand {
    RuntimeCommand::SetManualWheels {
        left_mps: v,
        right_mps: v,
    }
}

#[test]
fn box_and_drop_are_detected_before_unmodified_controller_makes_contact() {
    for (example, kind, gap) in [
        (Example::Box, HazardKind::Low, 248.45),
        (Example::Drop, HazardKind::Drop, 181.5),
    ] {
        let frames = History::example(example).frames;
        assert_eq!(frames.len(), 76);
        assert!(
            frames
                .iter()
                .enumerate()
                .all(|(i, f)| f.ms == i as u64 * 20)
        );
        assert_eq!(frames[0].sweep.free_over_drops(&frames[0].room), 112);
        let rear = example == Example::Drop;
        assert!(!frames[9].sensor(rear).unwrap().available);
        let h = frames[10].sensor(rear).unwrap();
        assert!(h.available && !h.body_points().is_empty());
        assert_eq!(frames[10].ms, 200);
        assert_eq!(view::first_stop(&frames, false), None);
        let f = &frames[view::first_stop(&frames, true).unwrap()];
        assert_eq!(f.ms, 300);
        let d = f.decision.as_ref().unwrap();
        assert_eq!(d.block.unwrap().kind, kind);
        assert_eq!(d.request, d.output);
        assert_eq!(d.shadow(), (0., 0.));
        let (mm, hit) = f.clearance().unwrap();
        assert!(hit && (mm - gap).abs() < 0.1);
        let contact = frames.iter().find(|f| f.contacts > 0).unwrap();
        assert_eq!(contact.ms, 960);
        assert!(contact.clearance().unwrap().0 < 0.1);
        assert!(frames.back().unwrap().decision.is_none());
    }
}

#[test]
fn lidar_veto_at_a_post_remains_in_force_and_keeps_its_own_scan() {
    let frames = History::example(Example::Post).frames;
    let earlier = &frames[view::first_stop(&frames, true).unwrap()];
    let later = &frames[view::first_stop(&frames, false).unwrap()];
    assert_eq!((earlier.ms, later.ms), (300, 500));
    assert!(earlier.clearance().unwrap().0 > later.clearance().unwrap().0);
    let d = later.decision.as_ref().unwrap();
    assert_eq!(d.reflex.unwrap().reason, ReflexVeto::ForwardObstacle);
    assert!(d.block.is_none());
    assert_eq!(d.shadow(), d.output);
    assert_eq!(later.sweep.pose, later.pose);
    assert_ne!(earlier.sweep.pose, later.sweep.pose);
    assert_ne!(earlier.sweep.samples, later.sweep.samples);
    assert_ne!(earlier.sweep.cells, later.sweep.cells);
    assert_eq!(frames.back().unwrap().contacts, 0);
}

#[test]
fn no_depth_veto_for_pivots_stale_unavailable_or_retreating_readings() {
    let frames = History::example(Example::Drop).frames;
    let f = &frames[15];
    let sensor = f.sensor(false).unwrap();
    assert!(depth_block((0.38, 0.38), sensor, 0).is_some());
    for v in [(-0.28, -0.28), (0., 0.), (-0.1, 0.1)] {
        assert!(depth_block(v, sensor, 0).is_none());
    }
    assert!(depth_block((0.38, 0.38), sensor, LIVE_MAX_AGE_MS + 1).is_none());
    let mut unavailable = sensor.clone();
    unavailable.available = false;
    assert!(depth_block((0.38, 0.38), &unavailable, 0).is_none());
    assert!(
        f.depth
            .as_ref()
            .unwrap()
            .fresh(f.ms + LIVE_MAX_AGE_MS + 1)
            .is_none()
    );
}

#[test]
fn recording_batched_ticks_preserves_rng_controller_map_and_world() {
    let config = RuntimeConfig {
        perturbation: PerturbationModel {
            seed: 124,
            scan_delay_ticks: 2,
            wheel_slip_std_mps: 0.01,
            range_noise_std_m: 0.004,
            motor_lag_s: 0.05,
            ..Default::default()
        },
        ..lane()
    };
    let mut baseline = ExperimentRuntime::new(config.clone());
    let mut rt = ExperimentRuntime::new(config);
    let mut cache = Cache::default();
    let mut history = History::default();
    for cmd in [
        RuntimeCommand::AddSensorOverride(SensorOverride::DropScan { scan_seq: 2 }),
        drive(0.2),
    ] {
        baseline.execute(cmd.clone());
        rt.execute(cmd);
    }
    for dt in [0.01, 0.09, 0.23, 0.89, 0.11] {
        assert_eq!(
            baseline.step(dt),
            history.step(&mut rt, &mut cache, dt, None)
        );
        assert_eq!(baseline.pose(), rt.pose());
        assert_eq!(
            baseline.snapshot().last_commanded_wheels,
            rt.snapshot().last_commanded_wheels
        );
        assert_eq!(baseline.last_samples(), rt.last_samples());
        assert_eq!(baseline.depth_window(), rt.depth_window());
        assert_eq!(baseline.grid().counts(), rt.grid().counts());
        assert_eq!(
            baseline.recorded_commands().len(),
            rt.recorded_commands().len()
        );
    }
    assert_eq!(history.frames.len(), 66);
    let frames = &history.frames;
    assert!(Arc::ptr_eq(&frames[0].sweep, &frames[11].sweep));
    assert_eq!(frames[11].depth.as_ref().unwrap().raw.ms, 200);
    assert_eq!(frames[12].sweep.epoch, 2);
    assert!((frames[12].scan_age_s - 0.04).abs() < 1e-9);
    assert_eq!(frames[12].sweep.pose, frames[10].pose);
    assert_ne!(frames[12].sweep.pose, frames[12].pose);
    assert!(!Arc::ptr_eq(&frames[0].sweep, &frames[12].sweep));
}

#[test]
fn new_depth_never_revives_commands_vetoed_on_a_stale_scan() {
    let mut rt = ExperimentRuntime::new(RuntimeConfig {
        perturbation: PerturbationModel {
            scan_drop_prob: 1.,
            ..Default::default()
        },
        ..lane()
    });
    let mut history = History::default();
    let mut cache = Cache::default();
    rt.execute(drive(0.38));
    history.step(&mut rt, &mut cache, 0.5, None);
    let f = &history.frames[20];
    assert!(f.sensor(false).unwrap().available);
    assert_eq!(f.sweep.epoch, 1);
    let d = f.decision.as_ref().unwrap();
    assert_eq!(d.reflex.unwrap().reason, ReflexVeto::MissingOrStaleScan);
    assert!(d.block.is_none());
    assert_eq!(d.shadow(), (0., 0.));
}

#[test]
fn history_limits_time_and_keeps_manual_scan_and_calibration_boundaries() {
    let mut rt = ExperimentRuntime::new(lane());
    let mut cache = Cache::default();
    let mut tm = TimeMachine::default();
    tm.step(&mut rt, &mut cache, 0.08, None);
    tm.open(&rt, &cache);
    tm.close();
    rt.execute(RuntimeCommand::SetEstimatedMount(Mount::mouse()));
    rt.execute(RuntimeCommand::SetMovableBoxPresent(true));
    tm.step(&mut rt, &mut cache, 0.02, None);
    let frames = &tm.drive.frames;
    assert_eq!(frames.len(), 5);
    assert_eq!(frames[4].ms, 80);
    assert!(frames[4].decision.is_some());
    assert_ne!(frames[3].estimated, frames[4].estimated);
    assert_ne!(
        frames[3].room.movable_box_present,
        frames[4].room.movable_box_present
    );
    rt.execute(RuntimeCommand::TriggerSingleScan {
        advance_time_s: 29.98,
    });
    tm.snapshot(&rt, &mut cache);
    assert_eq!(tm.drive.frames[0].ms, 80);
    assert_eq!(tm.drive.frames[1].ms, 30080);
    assert!(tm.drive.frames[1].decision.is_none());
    tm.reset();
    assert!(tm.drive.frames.is_empty());
    assert!(!tm.is_open());
}

#[test]
fn tapered_arc_drives_shadow_overlay_and_clearance_even_at_crawl_speed() {
    let mut rt = ExperimentRuntime::new(lane());
    let mut history = History::default();
    let mut cache = Cache::default();
    history.step(&mut rt, &mut cache, 0.3, None);
    let half = 1.35 * TRACK_WIDTH_M / 2.;
    let limited = (0.116 + half, 0.116 - half);
    rt.execute(RuntimeCommand::SetManualWheels {
        left_mps: limited.0,
        right_mps: limited.1,
    });
    history.step(
        &mut rt,
        &mut cache,
        0.02,
        Some(ManualLimit {
            request: (0.38 + half, 0.38 - half),
            scale: 0.116 / 0.38,
            evidence: None,
        }),
    );
    let f = history.frames.back().unwrap();
    let d = f.decision.unwrap();
    assert_eq!(d.path(), limited);
    assert_eq!(
        scene::Scene::default().overlay(f).inspection.motion,
        motion_of(limited)
    );
    // A slow straight approach must probe the same distance as a fast one.
    let mut slow = ExperimentRuntime::new(lane());
    slow.execute(drive(0.017));
    let mut history = History::default();
    history.step(&mut slow, &mut Cache::default(), 0.02, None);
    let (mm, hit) = history.frames[0].clearance().unwrap();
    assert!(hit && (mm - 248.45).abs() < 0.1);
}

#[test]
fn stale_scan_pivot_veto_is_a_stop_and_depth_has_its_own_jump() {
    let mut rt = ExperimentRuntime::new(RuntimeConfig {
        live_scanning: false,
        ..lane()
    });
    rt.step_ticks(20);
    rt.execute(RuntimeCommand::SetManualWheels {
        left_mps: 0.2,
        right_mps: -0.2,
    });
    let mut history = History::default();
    let mut cache = Cache::default();
    history.step(&mut rt, &mut cache, 0.02, None);
    let f = &history.frames[0];
    let d = f.decision.unwrap();
    assert!(d.halted() && !d.translation_stopped());
    assert_eq!(d.reflex.unwrap().reason, ReflexVeto::MissingOrStaleScan);
    assert_eq!(d.shadow(), (0., 0.));
    assert!(f.clearance().is_none());
    let overlay = scene::Scene::default().overlay(f);
    assert!(overlay.reflex_veto);
    assert!(
        overlay
            .inspection
            .explanation
            .unwrap()
            .title
            .contains("stale")
    );
    assert_eq!(view::first_stop(&history.frames, true), Some(0));
    assert!(view::first_depth_stop(&history.frames).is_none());
    rt.execute(drive(0.));
    rt.execute(RuntimeCommand::SetLiveScanning(true));
    history.step(&mut rt, &mut cache, 0.4, None);
    rt.execute(drive(0.38));
    history.step(&mut rt, &mut cache, 0.02, None);
    let depth_stop = view::first_depth_stop(&history.frames).unwrap();
    assert_eq!(history.frames[depth_stop].ms, 820);
    assert_eq!(view::first_stop(&history.frames, false), Some(0));
}

#[test]
fn blocked_without_scanning_keeps_laser_evidence_through_pause_and_backing_out() {
    let mut rt = ExperimentRuntime::new(RuntimeConfig {
        live_scanning: false,
        ..lane()
    });
    let mut cache = Cache::default();
    let mut tm = TimeMachine::default();
    let scanner = rt.estimated_mount().scanner_pose(rt.last_scan_pose());
    let bin = rt
        .polar_observation(None)
        .bins
        .into_iter()
        .find(|b| b.range_m.is_some())
        .unwrap();
    let limit = ManualLimit {
        request: (0.38, 0.38),
        scale: 0.,
        evidence: Some((scanner, bin, 0.)),
    };
    for _ in 0..10 {
        tm.step(&mut rt, &mut cache, 0.02, Some(limit));
    }
    tm.open(&rt, &cache);
    tm.close();
    assert_eq!(tm.drive.frames.len(), 1);
    let overlay = scene::Scene::default().overlay(&tm.drive.frames[0]);
    let evidence = overlay.inspection.explanation.unwrap();
    assert!(evidence.title.contains("soft wall") && evidence.point.is_some());
    rt.execute(drive(-0.15));
    tm.step(&mut rt, &mut cache, 0.02, None);
    assert_eq!(tm.drive.frames.len(), 2);
    assert!(tm.drive.frames[0].decision.unwrap().halted());
    assert_eq!(tm.drive.frames[1].decision.unwrap().output, (-0.15, -0.15));
}

#[test]
fn pausing_preserves_shadow_hud_and_budget_counts_distinct_sweeps() {
    let mut rt = ExperimentRuntime::new(lane());
    let mut cache = Cache::default();
    let mut tm = TimeMachine::default();
    tm.step(&mut rt, &mut cache, 0.3, None);
    rt.execute(drive(-0.28));
    tm.step(&mut rt, &mut cache, 0.1, None);
    assert_eq!(tm.shadow_stop(), Some("REAR DROP"));
    tm.open(&rt, &cache);
    tm.close();
    assert_eq!(tm.shadow_stop(), Some("REAR DROP"));
    assert_eq!(tm.drive.frames.len(), 20);
    let two_maps = tm.drive.frames[0].sweep.cells.len() * 2;
    tm.drive.trim(two_maps);
    assert_eq!(tm.drive.frames.len(), 10);
    assert_eq!(tm.drive.frames[0].ms, 200);
    assert_eq!(tm.drive.frames[9].ms, 380);
}

#[test]
fn autonomous_decisions_and_settle_scan_follow_virtual_time() {
    let mut rt = ExperimentRuntime::new(lane());
    let mut history = History::default();
    let mut cache = Cache::default();
    rt.execute(RuntimeCommand::SetCruise(true));
    history.step(&mut rt, &mut cache, 0.2, None);
    assert!(history.frames.iter().any(|f| {
        f.decision
            .is_some_and(|d| d.request != (0., 0.) && d.limit.is_none())
    }));
    let here = rt.pose();
    rt.execute(RuntimeCommand::DispatchGoal(
        mouse_sim::frontier::CandidateView {
            id: 'A',
            kind: "test",
            pose: here,
            path: vec![(here.x_m, here.y_m)],
            travel_m: 0.,
            turn_deg: 0.,
            cost: 0.,
            predicted_unknown_cells: Vec::new(),
            predicted_unknown_m2: 0.,
            geometry_score: 0.,
        },
    ));
    history.step(&mut rt, &mut cache, 0.02, None);
    let settled = history.frames.back().unwrap();
    assert_eq!(settled.ms, 300);
    assert_eq!(settled.sweep.pose, here);
    assert_eq!(settled.depth.as_ref().unwrap().raw.ms, 300);
    assert_eq!(settled.decision.unwrap().request, (0., 0.));
    assert_eq!(rt.snapshot().completed_goals, 1);
}
