use super::*;
use crate::{
    chassis,
    depth::{Fixture, Lane},
    occupancy::CellState,
    patrol::RoomLayout::{self, *},
    rig::SensorRig,
    runtime::{ExperimentRuntime, GoalOutcome, RuntimeCommand::*, RuntimeConfig, SensorOverride},
};

fn playground(layout: RoomLayout) -> ExperimentRuntime {
    ExperimentRuntime::new(RuntimeConfig {
        simulate_depth: true,
        physical_mount: SensorRig::Centered.lidar(),
        estimated_mount: SensorRig::Centered.lidar(),
        ..RuntimeConfig::for_layout(layout)
    })
}

fn finish(rt: &mut ExperimentRuntime, expected: Status) {
    for _ in 0..2251 {
        rt.step_ticks(1);
        let gap = chassis::solid_gap_m(rt.room(), rt.pose());
        assert!(
            gap >= crate::reflex::Passage::SIDE_PAD_M,
            "gap {gap} at {:?}",
            rt.pose()
        );
        if !rt.driving() {
            break;
        }
    }
    let f = rt.drive_frame().unwrap();
    assert_eq!(f.status, expected, "{:?} to {:?}", rt.room().layout, f.goal);
    assert_eq!(rt.snapshot().wall_contacts, 0);
    assert_eq!(rt.snapshot().last_commanded_wheels, (0., 0.));
    if expected == Status::Arrived {
        assert!(distance([rt.pose().x_m, rt.pose().y_m], f.goal) <= ARRIVAL_M);
        assert_eq!(rt.snapshot().completed_goals, 1);
    }
    let pose = rt.pose();
    rt.step_ticks(10);
    assert_eq!(rt.pose(), pose);
}

#[test]
fn reaches_occluded_goals_and_pivots_for_a_target_behind() {
    for (layout, goal) in [
        (TwoBoxes, [0., -0.95]),
        (TwoRooms, [-1.15, 1.26]),
        (LCorridor, [1.1, 1.20]),
        (Slalom, [0., 1.25]),
        (Crossroads, [1.25, 1.23]),
    ] {
        let mut rt = playground(layout);
        rt.execute(DriveTo(goal));
        rt.step_ticks(1);
        let f = rt.drive_frame().unwrap();
        if layout == TwoBoxes {
            assert_eq!(f.steering.action, Action::Pivot);
        }
        if layout == TwoRooms {
            assert!(f.first_unknown < f.route.len());
        }
        finish(&mut rt, Status::Arrived);
    }
}

#[test]
fn moving_a_box_only_changes_the_route_after_observation_and_restore_is_exact() {
    let mut rt = playground(TwoBoxes);
    rt.execute(DriveTo([1.21, -0.33]));
    rt.step_ticks(21);
    let before = rt.drive_frame().unwrap().clone();
    rt.execute(SetMovableBoxCenter {
        x_m: 0.72,
        y_m: -0.35,
    });
    rt.step_ticks(4);
    // A new scan has just been delivered. No retroactive use of world truth.
    assert!(Arc::ptr_eq(&before, rt.drive_frame().unwrap()));
    // Previously free cells may need repeated hits to change classification.
    rt.step_ticks(6);
    assert_eq!(before.reroutes, 0);
    assert_eq!(rt.drive_frame().unwrap().reroutes, 1);
    let checkpoint = rt.checkpoint();
    finish(&mut rt, Status::Arrived);
    let end = rt.snapshot();
    rt.restore(checkpoint);
    finish(&mut rt, Status::Arrived);
    assert_eq!(rt.pose(), end.pose);
    assert_eq!(rt.snapshot().actual_travel_m, end.actual_travel_m);
}

#[test]
fn occupied_goal_and_newly_sealed_door_end_in_a_hold() {
    let mut rt = playground(TwoBoxes);
    rt.execute(DriveTo([0.35, 0.70]));
    finish(&mut rt, Status::GoalBlocked);
    assert_eq!(rt.snapshot().actual_travel_m, 0.);
    rt.execute(SetLayout(TwoRooms));
    rt.execute(DriveTo([0., 1.20]));
    rt.step_ticks(30);
    rt.execute(SetMovableBoxCenter { x_m: 0., y_m: 0. });
    finish(&mut rt, Status::Unreachable);
    assert!(rt.pose().y_m < 0.);
    rt.execute(SetMovableBoxPresent(false));
    rt.step_ticks(50);
    assert!(!rt.driving());
    rt.execute(DriveTo([0., 1.20]));
    finish(&mut rt, Status::Arrived);
}

#[test]
fn reroutes_for_lidar_invisible_box_and_retains_depth_after_turn() {
    let mut rt = playground(TestLane);
    rt.execute(SetTestLane(Lane {
        front: Fixture::LowBox,
        rear: Fixture::Clear,
        opening_mm: 650,
    }));
    assert_eq!(rt.grid().state_at(0., 0.40), Some(CellState::Free));
    rt.execute(DriveTo([0., 1.25]));
    rt.step_ticks(1);
    let initial = rt.drive_frame().unwrap().clone();
    assert!(!initial.remembered.is_empty());
    assert!(initial.route.iter().any(|p| p[0].abs() > 0.21));
    finish(&mut rt, Status::Arrived);
    assert!(
        rt.drive_frame()
            .unwrap()
            .remembered
            .starts_with(&initial.remembered)
    );
}

#[test]
fn incomplete_scans_halt_immediately_then_expire_the_request() {
    let mut rt = playground(TwoBoxes);
    rt.execute(DriveTo([1., 0.]));
    rt.step_ticks(30);
    assert_ne!(rt.snapshot().last_commanded_wheels, (0., 0.));
    let seq = rt.snapshot().scan_seq;
    for scan_seq in seq + 1..=seq + 20 {
        rt.execute(AddSensorOverride(SensorOverride::ForceZeroRanges {
            scan_seq,
        }));
    }
    rt.step_ticks(6);
    assert_eq!(rt.drive_frame().unwrap().status, Status::Waiting);
    assert_eq!(rt.snapshot().last_commanded_wheels, (0., 0.));
    let pose = rt.pose();
    finish(&mut rt, Status::SensorStop);
    rt.execute(ClearSensorOverrides);
    rt.step_ticks(20);
    assert_eq!(rt.pose(), pose);
}

#[test]
fn manual_input_retargeting_and_other_controllers_own_their_commands() {
    let mut rt = playground(TwoBoxes);
    rt.execute(SetCruise(true));
    rt.execute(DriveTo([1., 0.]));
    rt.step_ticks(16);
    assert!(!rt.snapshot().cruise);
    rt.execute(DriveTo([-1., 0.]));
    rt.step_ticks(1);
    assert_eq!(rt.snapshot().last_commanded_wheels, (0., 0.));
    assert_eq!(rt.drive_frame().unwrap().goal, [-1., 0.]);
    for cmd in [
        SetManualWheels {
            left_mps: 0.1,
            right_mps: 0.1,
        },
        CancelGoal,
        SetCruise(true),
        SetAutoExplore(true),
        SetLiveScanning(false),
    ] {
        rt.execute(DriveTo([0., 0.]));
        rt.step_ticks(5);
        assert!(rt.driving());
        rt.execute(cmd);
        assert!(rt.drive_frame().is_none());
        assert_eq!(
            rt.snapshot().last_goal_outcome,
            Some(GoalOutcome::Cancelled)
        );
    }
    rt.execute(DriveTo([0., 1.]));
    assert!(!rt.driving());
    rt.execute(SetLiveScanning(true));
    rt.execute(DriveTo([f64::NAN, 1.]));
    assert!(!rt.driving());
    rt.execute(SetEstimatedMount(SensorRig::Original.lidar()));
    rt.execute(DriveTo([0., 1.]));
    assert!(!rt.driving());
}
