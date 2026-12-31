use super::*;
use crate::{
    depth::{Fixture, Lane},
    localization::{Profile, Settings},
    patrol::RoomLayout::{self, *},
    rig::SensorRig,
    runtime::{ExperimentRuntime, RuntimeCommand::*, RuntimeConfig, SensorOverride},
};

fn playground(layout: RoomLayout) -> ExperimentRuntime {
    ExperimentRuntime::new(RuntimeConfig {
        physical_mount: SensorRig::Centered.lidar(),
        estimated_mount: SensorRig::Centered.lidar(),
        simulate_depth: true,
        ..RuntimeConfig::for_layout(layout)
    })
}

fn start(rt: &mut ExperimentRuntime, stops: &[Point]) {
    rt.mission_action(Action::New).unwrap();
    for &goal in stops {
        rt.mission_action(Action::Add(goal)).unwrap();
    }
    rt.mission_action(Action::Start).unwrap();
}

fn until(rt: &mut ExperimentRuntime, phase: Phase) {
    for _ in 0..3500 {
        if rt.mission().unwrap().phase == phase {
            break;
        }
        rt.step_ticks(1);
        let gap = crate::chassis::solid_gap_m(rt.room(), rt.pose());
        assert!(
            gap >= crate::reflex::Passage::SIDE_PAD_M,
            "{gap} at {:?}",
            rt.pose()
        );
        if !rt.driving() {
            break;
        }
    }
    let f = rt.mission().unwrap();
    assert_eq!(f.phase, phase, "{f:?}");
    assert_eq!(rt.snapshot().last_commanded_wheels, (0., 0.));
    assert_eq!(rt.snapshot().wall_contacts, 0);
}

#[test]
fn draft_is_inert_checked_and_optional_home_is_respected() {
    let mut rt = playground(TwoRooms);
    assert!(rt.mission_action(Action::Start).is_err());
    rt.mission_action(Action::New).unwrap();
    assert!(rt.mission_action(Action::Start).is_err());
    for p in [[f64::NAN, 0.], [4., 1.]] {
        assert!(rt.mission_action(Action::Add(p)).is_err());
    }
    rt.mission_action(Action::Add([0., 1.2])).unwrap();
    rt.step_ticks(40);
    assert_eq!(rt.snapshot().actual_travel_m, 0.);
    rt.mission_action(Action::Undo).unwrap();
    rt.mission_action(Action::Add([1., -0.8])).unwrap();
    rt.mission_action(Action::Return(false)).unwrap();
    rt.mission_action(Action::Start).unwrap();
    assert!(rt.mission_action(Action::Undo).is_err());
    until(&mut rt, Phase::Finished);
    assert_eq!(rt.mission().unwrap().visits.len(), 1);
    assert!(rt.pose().x_m > 0.96);
    assert_eq!(rt.snapshot().completed_goals, 1);
}

#[test]
fn drift_round_trip_uses_launch_estimate_and_restores_every_leg() {
    let mut rt = playground(TwoRooms);
    rt.execute(SetLocalization(Settings {
        mode: Mode::Fused,
        profile: Profile::Drift,
    }));
    rt.execute(SetManualWheels {
        left_mps: 0.16,
        right_mps: 0.16,
    });
    rt.step_ticks(36);
    rt.execute(SetManualWheels {
        left_mps: 0.,
        right_mps: 0.,
    });
    rt.step_ticks(30);
    let launch = rt.navigation_pose();
    let truth = rt.pose();
    let stops = [[-0.4, 0.8], [1.2, 1.2]];
    start(&mut rt, &stops);
    assert_eq!(rt.mission().unwrap().home, Some([launch.x_m, launch.y_m]));
    assert_ne!(truth, launch);
    until(&mut rt, Phase::Settling);
    let checkpoint = rt.checkpoint();
    until(&mut rt, Phase::Finished);
    let end = rt.mission().unwrap().clone();
    assert_eq!(end.visits.len(), 3);
    assert_eq!(end.reached(), 2);
    assert_eq!(rt.snapshot().completed_goals, 3);
    assert!(end.visits.windows(2).all(|v| v[1].tick > v[0].tick));
    let p = rt.pose();
    assert!((p.x_m - truth.x_m).hypot(p.y_m - truth.y_m) < 0.04);
    rt.restore(checkpoint);
    until(&mut rt, Phase::Finished);
    assert_eq!(rt.pose(), p);
    assert_eq!(&end, rt.mission().unwrap());
}

#[test]
fn detours_and_recovers_only_after_a_new_observation_of_an_open_door() {
    let mut rt = playground(TwoBoxes);
    start(&mut rt, &[[1.21, -0.33]]);
    rt.step_ticks(21);
    rt.execute(SetMovableBoxCenter {
        x_m: 0.72,
        y_m: -0.35,
    });
    rt.step_ticks(10);
    assert!(rt.mission().unwrap().reroutes > 0);
    rt.execute(SetLayout(TwoRooms));
    start(&mut rt, &[[0., 1.20]]);
    rt.step_ticks(30);
    rt.execute(SetMovableBoxCenter { x_m: 0., y_m: 0. });
    until(&mut rt, Phase::Recovering);
    assert_eq!(rt.mission().unwrap().issue, Some(Issue::NoRoute));
    let blocked = rt.checkpoint();
    rt.execute(SetMovableBoxPresent(false));
    rt.step_ticks(10);
    assert_eq!(rt.mission().unwrap().phase, Phase::Recovering);
    until(&mut rt, Phase::Finished);
    assert_eq!(rt.mission().unwrap().recoveries, 1);
    rt.restore(blocked);
    until(&mut rt, Phase::Held);
    assert_eq!(rt.mission().unwrap().retries, MAX_RETRIES);
    assert_eq!(rt.mission().unwrap().visits.len(), 0);
    rt.execute(SetMovableBoxPresent(false));
    rt.step_ticks(100);
    assert!(!rt.driving());
    rt.mission_action(Action::Resume).unwrap();
    until(&mut rt, Phase::Finished);
}

#[test]
fn a_blocked_trip_home_cannot_be_skipped_or_reported_as_finished() {
    let mut rt = playground(TwoRooms);
    start(&mut rt, &[[0., 1.2]]);
    until(&mut rt, Phase::Settling);
    rt.execute(SetMovableBoxCenter { x_m: 0., y_m: 0. });
    until(&mut rt, Phase::Held);
    let held = rt.mission().unwrap();
    assert!(held.returning());
    assert_eq!(held.reached(), 1);
    assert!(!held.can_skip());
    assert!(rt.mission_action(Action::Skip).is_err());
    assert!(rt.mission_action(Action::Home).is_err());
    rt.execute(SetMovableBoxPresent(false));
    rt.step_ticks(100);
    assert_eq!(rt.mission().unwrap().phase, Phase::Held);
    rt.mission_action(Action::Resume).unwrap();
    until(&mut rt, Phase::Finished);
    assert_eq!(rt.mission().unwrap().visits.len(), 2);
}

#[test]
fn skipped_stop_is_reported_and_return_now_does_not_claim_unvisited_stops() {
    let mut rt = playground(TwoBoxes);
    start(&mut rt, &[[0.35, 0.70], [1., -0.35], [-1., -0.35]]);
    until(&mut rt, Phase::Held);
    assert!(rt.mission().unwrap().can_skip());
    rt.mission_action(Action::Skip).unwrap();
    rt.step_ticks(70);
    assert_eq!(rt.mission().unwrap().target(), Some([1., -0.35]));
    rt.mission_action(Action::Pause).unwrap();
    let p = rt.pose();
    rt.step_ticks(80);
    assert_eq!(rt.pose(), p);
    rt.mission_action(Action::Home).unwrap();
    assert!(rt.mission().unwrap().returning());
    assert!(rt.mission_action(Action::Skip).is_err());
    until(&mut rt, Phase::Finished);
    let f = rt.mission().unwrap();
    assert_eq!((f.skipped(), f.reached()), (3, 0));
    assert_eq!(rt.snapshot().completed_goals, 1);
    assert!(rt.pose().x_m.abs() < 0.04);
}

#[test]
fn lost_tracking_and_missing_sweeps_brake_then_require_fresh_scans() {
    for lost in [true, false] {
        let mut rt = playground(TwoRooms);
        start(&mut rt, &[[0., 1.2]]);
        rt.step_ticks(40);
        let seq = rt.snapshot().scan_seq;
        for scan_seq in seq + 1..=seq + 70 {
            rt.execute(AddSensorOverride(if lost {
                SensorOverride::ForceZeroRanges { scan_seq }
            } else {
                SensorOverride::DropScan { scan_seq }
            }));
        }
        until(&mut rt, Phase::Recovering);
        let p = rt.pose();
        let reason = if lost { Issue::Lost } else { Issue::Sensors };
        assert_eq!(rt.mission().unwrap().issue, Some(reason));
        let ck = rt.checkpoint();
        until(&mut rt, Phase::Held);
        assert_eq!(rt.pose(), p);
        assert!(rt.mission_action(Action::Skip).is_err());
        rt.execute(ClearSensorOverrides);
        rt.step_ticks(30);
        assert_eq!(rt.pose(), p);
        rt.restore(ck);
        rt.step_ticks(60);
        let epoch = rt.grid().epoch();
        rt.execute(ClearSensorOverrides);
        // Rejected sweeps increment the grid epoch too. Even after the
        // minimum waiting period, one good observation is insufficient.
        rt.step_ticks(6);
        assert!((1..=2).contains(&(rt.grid().epoch() - epoch)));
        assert_eq!(rt.mission().unwrap().phase, Phase::Recovering);
        until(&mut rt, Phase::Finished);
        assert_eq!(rt.mission().unwrap().recoveries, 1);
    }
}

#[test]
fn uncertainty_cannot_be_bypassed_by_retry_and_override_cancels_the_queue() {
    let mut rt = playground(TwoRooms);
    rt.execute(SetLocalization(Settings {
        mode: Mode::Wheels,
        profile: Profile::Slip,
    }));
    start(&mut rt, &[[0., 1.2]]);
    until(&mut rt, Phase::Held);
    assert_eq!(rt.mission().unwrap().issue, Some(Issue::Uncertain));
    rt.mission_action(Action::Resume).unwrap();
    rt.step_ticks(1);
    assert_eq!(rt.mission().unwrap().phase, Phase::Held);
    assert_eq!(rt.snapshot().last_commanded_wheels, (0., 0.));
    for action in [
        CancelGoal,
        SetManualWheels {
            left_mps: -0.1,
            right_mps: -0.1,
        },
        SetLiveScanning(false),
        SetCruise(true),
        SetAutoExplore(true),
        Reset,
    ] {
        rt.execute(Reset);
        rt.execute(SetLiveScanning(true));
        start(&mut rt, &[[0., 1.2]]);
        rt.step_ticks(10);
        rt.execute(action);
        assert!(rt.mission().is_none());
        assert_eq!(rt.snapshot().last_commanded_wheels, (0., 0.));
    }
}

#[test]
fn lidar_invisible_obstacle_is_remembered_on_the_way_home() {
    let mut rt = playground(TestLane);
    rt.execute(SetTestLane(Lane {
        front: Fixture::LowBox,
        rear: Fixture::Clear,
        opening_mm: 650,
    }));
    start(&mut rt, &[[0., 1.25]]);
    rt.step_ticks(1);
    let hazards = rt.drive_frame().unwrap().remembered.clone();
    assert!(!hazards.is_empty());
    until(&mut rt, Phase::Settling);
    while !rt.mission().unwrap().returning() && rt.driving() {
        rt.step_ticks(1);
    }
    rt.step_ticks(1);
    assert!(rt.drive_frame().unwrap().remembered.starts_with(&hazards));
    until(&mut rt, Phase::Finished);
}

fn explore(rt: &mut ExperimentRuntime, strategy: Strategy, seconds: u16) {
    rt.mission_action(Action::New).unwrap();
    rt.mission_action(Action::Explore { strategy, seconds })
        .unwrap();
}

#[test]
fn exploration_prices_pairs_but_commits_only_one_leg_and_replans_at_the_stop() {
    let mut rt = playground(TwoBoxes);
    explore(&mut rt, Strategy::Lookahead, 60);
    let planned = rt.mission().unwrap().clone();
    let decision = &planned.exploration.as_ref().unwrap().decision;
    assert_eq!(planned.stops.len(), 1);
    assert!(decision.chosen().unwrap().follow.is_some());
    assert!(!decision.follow_route.is_empty());
    assert!(!decision.forecast.is_empty());
    assert_eq!(decision.return_route.last(), planned.home.as_ref());
    until(&mut rt, Phase::Finished);
    let end = rt.mission().unwrap();
    // One view revealed the other frontier. Do not blindly visit both.
    assert_eq!(end.reached(), 1);
    assert_eq!(end.arrivals(), 2);
    let e = end.exploration.as_ref().unwrap();
    assert_eq!(e.ending, Some(Reason::Complete));
    assert!(e.observed_m2 > 0. && e.observed_m2 <= e.forecast_m2);
    assert!(planned.visits.is_empty());
    assert_eq!(rt.snapshot().completed_goals, end.arrivals());
}

#[test]
fn exploration_reserves_time_for_home_and_pause_and_restore_do_not_spend_it() {
    let mut rt = playground(TwoRooms);
    rt.mission_action(Action::New).unwrap();
    for seconds in [0, 9, 181] {
        assert!(
            rt.mission_action(Action::Explore {
                strategy: Strategy::Lookahead,
                seconds
            })
            .is_err()
        );
    }
    explore(&mut rt, Strategy::Lookahead, 10);
    let e = rt.mission().unwrap().exploration.as_ref().unwrap();
    assert_eq!(e.ending, Some(Reason::Budget));
    assert!(e.decision.chosen().is_none());
    assert!(rt.mission().unwrap().returning());
    until(&mut rt, Phase::Finished);
    assert_eq!(rt.snapshot().actual_travel_m, 0.);
    explore(&mut rt, Strategy::Lookahead, 60);
    rt.step_ticks(75);
    rt.mission_action(Action::Pause).unwrap();
    let paused = rt.mission().unwrap().clone();
    rt.step_ticks(125);
    assert_eq!(&paused, rt.mission().unwrap());
    let ck = rt.checkpoint();
    rt.mission_action(Action::Resume).unwrap();
    until(&mut rt, Phase::Finished);
    let result = rt.mission().unwrap().clone();
    assert!(result.reached() > 0);
    rt.restore(ck);
    rt.mission_action(Action::Resume).unwrap();
    until(&mut rt, Phase::Finished);
    assert_eq!(&result, rt.mission().unwrap());
}

#[test]
fn exploration_handles_tight_corners_and_returns_on_all_five_maps() {
    for room in RoomLayout::ALL {
        let mut rt = playground(room);
        let home = rt.pose();
        let initial = rt.score().free_coverage_ratio;
        explore(&mut rt, Strategy::Lookahead, 60);
        until(&mut rt, Phase::Finished);
        let f = rt.mission().unwrap();
        assert!(f.reached() > 0, "{room:?}");
        assert!(rt.score().free_coverage_ratio > initial);
        assert!(rt.snapshot().sim_time_s <= 60.);
        assert_eq!(f.arrivals(), rt.snapshot().completed_goals);
        assert_eq!(
            rt.snapshot().last_goal_outcome,
            Some(crate::runtime::GoalOutcome::Arrived)
        );
        if room == TwoRooms {
            let retired = f.visits.iter().find(|v| v.skipped).unwrap();
            assert!(matches!(
                retired.issue,
                Some(Issue::Blocked | Issue::NoRoute | Issue::Stalled | Issue::Timeout)
            ));
        }
        assert!((rt.pose().x_m - home.x_m).hypot(rt.pose().y_m - home.y_m) <= 0.04);
    }
}

#[test]
fn exploration_holds_on_sensor_loss_instead_of_marking_a_viewpoint_skipped() {
    let mut rt = playground(TwoRooms);
    explore(&mut rt, Strategy::Nearest, 60);
    rt.step_ticks(35);
    let seq = rt.snapshot().scan_seq;
    for scan_seq in seq + 1..seq + 70 {
        rt.execute(AddSensorOverride(SensorOverride::DropScan { scan_seq }));
    }
    until(&mut rt, Phase::Held);
    let m = rt.mission().unwrap();
    assert_eq!(m.issue, Some(Issue::Sensors));
    assert!(m.visits.is_empty());
    assert!(!m.can_skip());
    rt.execute(ClearSensorOverrides);
    rt.step_ticks(30);
    rt.mission_action(Action::Home).unwrap();
    until(&mut rt, Phase::Finished);
    let m = rt.mission().unwrap();
    assert_eq!(
        m.exploration.as_ref().unwrap().ending,
        Some(Reason::Requested)
    );
    assert_eq!(m.skipped(), 1);
    assert_eq!(rt.snapshot().completed_goals, 1);
}
