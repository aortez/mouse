use super::*;

fn baseline(scenario: Scenario) -> Replay {
    suite(false).find(|c| c.scenario == scenario).unwrap().run()
}

#[test]
fn unsupervised_requests_reach_the_intended_obstacle_or_clear_the_course() {
    // Check the course labels without either gate, including approaches at
    // an angle. A "blocked" doorway must actually fit the assembled rover.
    for case in suite(false) {
        let (config, ((l, r), ticks)) = case.config();
        let mut pose = config.start_pose;
        let mut hit = false;
        for _ in 0..ticks {
            (pose, hit) = config.room.step_drive_with_mount(
                pose,
                l,
                r,
                FIXED_STEP_S,
                Some(&config.physical_mount),
            );
            if hit {
                break;
            }
        }
        assert_eq!(hit, matches!(case.scenario.goal(), Goal::Stop), "{case:?}");
        if let Goal::Cross(y) = case.scenario.goal() {
            assert!(pose.y_m >= y, "{case:?} {pose:?}");
        }
    }
}

#[test]
fn independent_depth_braking_changes_motion_then_new_sensor_frames() {
    for scenario in [LowBox, RearDrop] {
        let replay = baseline(scenario);
        let (a, b) = (&replay.histories[0], &replay.histories[1]);
        let (a_score, b_score) = (replay.result.scores[0], replay.result.scores[1]);
        assert_eq!(a_score.verdict, Verdict::Missed);
        assert_eq!(b_score.verdict, Verdict::Stopped);
        assert!(b_score.settled_gap_mm.unwrap() > 0.);
        assert!(b_score.settled_gap_mm.unwrap() < b_score.stop_gap_mm.unwrap());
        let split = replay.result.split_ms.unwrap();
        assert_eq!(Some(split), b_score.stop_ms);
        assert!(split < a_score.contact_ms.unwrap());
        for (a, b) in a.frames.iter().zip(&b.frames) {
            assert_eq!(a.ms, b.ms);
            if a.ms <= split {
                assert_eq!(a.pose, b.pose);
                assert_eq!(a.sweep.samples, b.sweep.samples);
                assert_eq!(a.depth.as_ref().unwrap().raw, b.depth.as_ref().unwrap().raw);
            }
            if a.ms == split {
                assert_ne!(a.decision.unwrap().output, (0., 0.));
                assert_eq!(b.decision.unwrap().output, (0., 0.));
                assert_eq!(a.clearance(), b.clearance());
                let overlay = scene::Scene::default().overlay(b);
                assert_eq!(overlay.v_mps, 0.);
                let report = overlay.inspection.explanation.unwrap();
                let end = if scenario == RearDrop {
                    "rear"
                } else {
                    "front"
                };
                assert!(report.title.starts_with(&format!("DEPTH STOP · {end}")));
                assert!(report.point.is_some());
            }
        }
        let (a, b) = (a.frames.back().unwrap(), b.frames.back().unwrap());
        assert_ne!(a.pose, b.pose);
        assert_ne!(a.sweep.samples, b.sweep.samples);
        assert_ne!(a.depth.as_ref().unwrap().raw, b.depth.as_ref().unwrap().raw);
        assert_eq!(b.contacts, 0);
    }
}

#[test]
fn missing_scans_and_recovery_are_scored_separately_from_passable_paths() {
    let drop = baseline(MissingScans);
    for score in &drop.result.scores {
        assert_eq!(score.verdict, Verdict::Recovered);
        assert_eq!(score.stop_ms, Some(860));
    }
    let rows = [drop.result, baseline(LowBox).result, baseline(Rug).result];
    for (side, contacts) in [(0, 1), (1, 0)] {
        let t = Totals::of(&rows, side);
        assert_eq!(t.runs, 3);
        assert_eq!(t.successes, 3 - contacts);
        assert_eq!((t.contacts, t.missed, t.hazards), (contacts, contacts, 1));
        assert_eq!((t.passed, t.blocked, t.passable), (1, 0, 1));
    }
}

#[test]
fn delayed_slipping_pairs_repeat_exactly_and_leave_reflex_in_force() {
    let case = suite(false)
        .find(|c| c.scenario == TableLeg && c.profile.name == "Mixed")
        .unwrap();
    let replay = case.run();
    let again = case.run();
    assert_eq!(replay.result, again.result);
    for (a, b) in replay.histories.iter().zip(&again.histories) {
        assert_eq!(a.frames.len(), b.frames.len());
        assert!(a.frames.iter().any(|f| f.scan_age_s > 0.20));
        for (a, b) in a.frames.iter().zip(&b.frames) {
            assert_eq!(a.pose, b.pose);
            assert_eq!(a.decision.map(|d| d.output), b.decision.map(|d| d.output));
        }
    }
    let a = &replay.histories[0];
    assert!(
        a.frames
            .iter()
            .any(|f| f.decision.and_then(|d| d.reflex).is_some())
    );
}

#[test]
fn impact_before_the_first_brake_and_impact_during_braking_both_fail() {
    let mut history = baseline(LowBox).histories.pop().unwrap();
    let brake = first_stop(&history.frames, false).unwrap();
    for (index, expected) in [(brake, Verdict::Missed), (brake + 1, Verdict::Contact)] {
        for (i, frame) in history.frames.iter_mut().enumerate() {
            frame.contacts = u64::from(i >= index);
        }
        let score = Score::evaluate(LowBox, &history);
        assert_eq!(score.verdict, expected);
        assert!(!score.verdict.success());
        assert!(score.settled_gap_mm.is_none());
    }
}

#[test]
fn d03_clears_each_ramp_and_doorway_while_the_reference_runs_unchanged() {
    for case in suite(false).filter(|c| matches!(c.scenario, Doorway | Ramp)) {
        let replay = case.run();
        let (a, b) = (replay.result.scores[0], replay.result.scores[1]);
        assert_eq!(b.verdict, Verdict::Passed, "{case:?}");
        assert_eq!((b.stop_ms, b.contact_ms), (None, None));
        if case.scenario == Doorway {
            assert_eq!(a.verdict, Verdict::Blocked);
            let gap = b.closest_sides.unwrap();
            assert!(gap.left_mm >= 25. && gap.right_mm >= 25.);
        } else {
            assert_eq!(a.verdict, Verdict::Passed);
            assert!(b.floor_confirmed_ms.is_some());
            assert_eq!(replay.result.split_ms, None);
        }
    }
}

#[test]
fn steering_recovers_clearance_where_the_straight_approach_loses_it_to_slip() {
    let case = Case {
        scenario: Doorway,
        profile: Profile {
            name: "Angled slip",
            speed_mps: 0.18,
            angle_deg: 6.,
            lidar_delay_ms: 60,
            slip_std_mps: 0.019,
        },
        seed: 48,
    };
    let score = case.run().result.scores[1];
    assert_eq!(score.verdict, Verdict::Blocked);
    assert_eq!(score.contact_ms, None);
    let sides = score.closest_sides.unwrap();
    assert!(sides.left_mm >= 25. && sides.right_mm < 25.);

    let (config, ((limit, _), ticks)) = case.config();
    assert_steered_crossing(config, limit, ticks, 1.03);
}

#[test]
fn narrow_or_misaligned_openings_and_in_path_hazards_still_stop() {
    for (opening_mm, offset_m, front) in [
        (160, 0., Fixture::Clear),
        (200, 0., Fixture::Clear),
        (280, 0.05, Fixture::Clear),
        (280, 0., Fixture::LowBox),
        (280, 0., Fixture::TableLeg),
        (280, 0., Fixture::StepDown),
    ] {
        let mut config = suite(false).next().unwrap().config().0;
        config.room = DynamicRoom::test_lane(Lane {
            front,
            rear: Fixture::Clear,
            opening_mm,
        });
        config.start_pose.x_m = offset_m;
        let mut driver = Driver::new(config, Doorway, true);
        for _ in 0..WARMUP {
            driver.step();
        }
        driver.rt.execute(RuntimeCommand::SetManualWheels {
            left_mps: 0.34,
            right_mps: 0.34,
        });
        for _ in 0..210 {
            driver.step();
        }
        let snap = driver.rt.snapshot();
        assert_eq!(snap.wall_contacts, 0, "{front:?} opening {opening_mm}");
        assert_eq!(snap.last_commanded_wheels, (0., 0.));
        assert!(snap.pose.y_m < 0.785);
    }
}

#[test]
fn a_pitch_change_needs_corroborated_floor_including_the_newest_exposure() {
    let replay = baseline(Ramp);
    let b = &replay.histories[1];
    let ms = replay.result.scores[1].floor_confirmed_ms.unwrap();
    let f = b.frames.iter().find(|f| f.ms == ms).unwrap();
    let front = f.sensor(false).unwrap();
    let point = front
        .low_points
        .iter()
        .find(|p| p.row == 7 && p.col == 3)
        .unwrap();
    let captures = [ms - 200, ms - 100, ms].map(|t| {
        b.frames
            .iter()
            .find(|f| f.ms == t)
            .unwrap()
            .depth
            .as_ref()
            .unwrap()
            .raw
    });
    let check = |frames: &[Capture; 3]| {
        let readings = frames.each_ref().map(|f| floor::Reading {
            camera: &f.front,
            up: f.attitude.up_body,
        });
        floor::confirmed(&readings, 3., front.up_body, point)
    };
    assert!(check(&captures));
    for mm in [0, 4000, 60, 260] {
        let mut bad = captures;
        // No return, a raised obstacle or a drop on the newest ray.
        bad[2].front.raw_mm[point.row][point.col] = mm;
        assert!(!check(&bad));
    }
    let mut bad = captures;
    for col in [point.col - 1, point.col + 1] {
        bad[2].front.raw_mm[point.row][col] = 0;
    }
    assert!(!check(&bad));
    let mut bad = captures;
    for frame in &mut bad[..2] {
        frame.front.raw_mm[point.row][point.col] = 0;
    }
    assert!(!check(&bad));
}

#[test]
fn navigation_records_what_reached_the_motors_on_the_same_clock() {
    let course = suite(true)
        .find(|c| c.scenario == DeadEnd && c.profile.name == "Mixed")
        .unwrap();
    let replay = course.run();
    let scores = &replay.result.scores;
    assert_eq!(scores.len(), 3);
    assert_eq!(scores[1].verdict, Verdict::Blocked);
    assert_eq!(scores[2].verdict, Verdict::Recovered);
    let c = &replay.histories[2].frames;
    let nav = scores[2].navigation.unwrap();
    assert!(scores[2].stop_ms.unwrap() < nav.reverse_ms.unwrap());
    assert!(nav.reverse_ms.unwrap() < nav.finish_ms.unwrap());
    for history in &replay.histories[..2] {
        assert_eq!(history.frames.len(), c.len());
        assert!(history.frames.iter().zip(c).all(|(a, b)| a.ms == b.ms));
        assert!(history.frames.iter().all(|f| f.steering.is_none()));
    }
    for f in c.iter().filter(|f| f.decision.is_some()) {
        let plan = &f.steering.as_ref().unwrap().1;
        let output = f.decision.unwrap().output;
        assert_eq!(output, plan.wheels);
        if let Some(arc) = plan.selected() {
            assert!(arc.gap_m >= 0.025);
            assert_eq!(arc.reverse, motion_of(output).0 < 0.);
        } else {
            assert_eq!(output, (0., 0.));
        }
    }
    assert_eq!(course.run().result, replay.result);
}

#[test]
fn passage_score_checks_the_actual_outline_even_if_the_goal_was_reached() {
    let mut replay = suite(true)
        .find(|c| c.scenario == OffsetDoor)
        .unwrap()
        .run();
    let history = &mut replay.histories[2];
    let ms = replay.result.scores[2].navigation.unwrap().closest_ms;
    let frame = history.frames.iter_mut().find(|f| f.ms == ms).unwrap();
    frame.pose = Pose {
        x_m: 0.040,
        y_m: 0.84,
        heading_deg: 0.,
    };
    let score = Score::evaluate(OffsetDoor, history);
    assert!(score.navigation.unwrap().finish_ms.is_some());
    assert_eq!(score.contact_ms, None);
    assert_eq!(score.verdict, Verdict::TooClose);
    let gap = score.navigation.unwrap().min_gap_mm;
    assert!((13.0..15.0).contains(&gap), "{gap}");
    history.frames.back_mut().unwrap().contacts = 1;
    assert_eq!(
        Score::evaluate(OffsetDoor, history).verdict,
        Verdict::Contact
    );
}

#[test]
fn delayed_wheel_slip_still_clears_the_long_passage() {
    let case = navigation::stress()
        .find(|c| c.scenario == Passage && c.seed == 43)
        .unwrap();
    let replay = case.run();
    assert_eq!(replay.result.scores[2].verdict, Verdict::Passed);
    assert!(replay.result.scores[2].navigation.unwrap().min_gap_mm >= 25.);
    assert!(
        replay.histories[2]
            .frames
            .iter()
            .any(|f| f.decision.is_some_and(|d| {
                let v = motion_of(d.output).0;
                v > 0. && v < 0.10
            }))
    );
}

#[test]
fn removing_the_barrier_lets_steering_cross_the_ramp_in_every_profile() {
    for case in suite(true).filter(|c| c.scenario == BlockedRamp) {
        let (mut config, ((limit, _), ticks)) = case.config();
        // Move the barrier behind the end wall. The same sensors and
        // speed request must now allow the entire chassis over the crest.
        config.room.fixed_box_center[1] = 1.25;
        assert_steered_crossing(config, limit, ticks, 0.73);
    }
}

fn assert_steered_crossing(config: RuntimeConfig, limit: f64, ticks: usize, finish_y: f64) {
    let mut rt = ExperimentRuntime::new(config);
    let mut steering = mouse_sim::steering::Steering::default();
    for tick in 0..WARMUP + ticks + SETTLE {
        let request = if (WARMUP..WARMUP + ticks).contains(&tick) {
            limit
        } else {
            0.
        };
        rt.step_steered(&mut steering, request, |_, _| {});
        let gap = mouse_sim::chassis::solid_gap_m(rt.room(), rt.pose());
        assert!(gap >= 0.025, "{gap} m at {:?}", rt.pose());
    }
    assert_eq!(rt.snapshot().wall_contacts, 0);
    assert!(rt.pose().y_m >= finish_y, "{:?}", rt.pose());
}
