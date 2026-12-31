use super::*;
use crate::{
    destination::Status,
    patrol::{DynamicRoom, RoomLayout},
    rig::SensorRig,
    runtime::{ExperimentRuntime, RuntimeCommand::*, RuntimeConfig},
};

fn playground(mode: Mode) -> ExperimentRuntime {
    let mut rt = ExperimentRuntime::new(RuntimeConfig {
        simulate_depth: true,
        physical_mount: SensorRig::Centered.lidar(),
        estimated_mount: SensorRig::Centered.lidar(),
        ..RuntimeConfig::for_layout(RoomLayout::TwoRooms)
    });
    rt.execute(SetLocalization(Settings {
        mode,
        profile: Profile::Drift,
    }));
    rt
}

#[test]
fn wheel_only_yaw_and_gyro_are_independent_and_wrap_clockwise() {
    let start = Pose {
        heading_deg: 179.,
        ..Pose::default()
    };
    let mut l = Localizer::new(
        start,
        Settings {
            mode: Mode::Wheels,
            ..Default::default()
        },
    );
    l.predict((0.175, -0.175), -50.);
    let r = l.reading;
    assert_eq!((r.wheels.pose.x_m, r.wheels.pose.y_m), (0., 0.));
    assert!((l.yaw_dps - 2_f64.to_degrees()).abs() < 1e-9);
    assert!((r.wheels.pose.heading_deg - (-181. + 0.04_f64.to_degrees())).abs() < 1e-9);
    assert_eq!(r.inertial.pose.heading_deg, 178.);
    assert_eq!(r.inertial, r.fused);
    l.predict((0.3, 0.3), 0.);
    assert!(l.reading.wheels.pose.x_m < 0.);
    assert!(l.reading.inertial.pose.x_m > 0.);
    let still = l.reading;
    l.predict((0., 0.), 0.5);
    assert_eq!(l.reading, still);
}

#[test]
fn queued_scans_inherit_earlier_fixes_without_erasing_newer_motion() {
    let room = DynamicRoom::from_layout(RoomLayout::TwoBoxes);
    let mount = SensorRig::Centered.lidar();
    let mut l = Localizer::new(Pose::default(), Settings::default());
    let scan = |y_m| {
        room.simulate_scan(
            Pose {
                y_m,
                ..Pose::default()
            },
            &mount,
        )
    };
    l.register(l.exposure(), 0., &mount, &scan(0.), false);
    for _ in 0..5 {
        l.predict((0.30, 0.30), 6.);
    }
    let first = l.exposure();
    for _ in 0..5 {
        l.predict((0.30, 0.30), 0.);
    }
    let second = l.exposure();
    l.predict((0.30, 0.30), 0.);
    let matched = l.register(first, 0.1, &mount, &scan(0.024), false);
    assert!((matched.y_m - 0.024).abs() < 0.0003);
    assert!(matched.heading_deg.abs() < 0.02);
    assert!((l.reading.fused.pose.y_m - 0.060).abs() < 0.0003);
    assert!(l.reading.fused.pose.x_m.abs() < 0.0003);
    let matched = l.register(second, 0.2, &mount, &scan(0.050), false);
    let correction = l.reading.last_correction.unwrap();
    assert_eq!(l.reading.corrections, 2);
    assert!((correction.prior.y_m - 0.054).abs() < 0.0003);
    assert!((matched.y_m - 0.050).abs() < 0.0003);
    assert!((l.reading.fused.pose.y_m - 0.056).abs() < 0.0003);
    assert!(l.reading.inertial.pose.y_m > 0.065);
}

#[test]
fn single_wall_and_missing_returns_cannot_supply_a_fix() {
    let mount = SensorRig::Centered.lidar();
    let mut samples = DynamicRoom::default().simulate_scan(Pose::default(), &mount);
    for sample in &mut samples {
        let c = (sample.angle_deg - mount.forward_deg).to_radians().cos();
        sample.range_mm = if c > 0.5 {
            (1000. / c).round() as u16
        } else {
            0
        };
    }
    let reference = Keyframe::new(Pose::default(), &mount, &samples).unwrap();
    let prior = Pose {
        y_m: 0.012,
        ..Pose::default()
    };
    assert!(reference.align(prior, &mount, &samples).is_none());
    for sample in &mut samples {
        sample.range_mm = 0;
    }
    assert!(Keyframe::new(prior, &mount, &samples).is_none());
    assert!(reference.align(prior, &mount, &samples).is_none());
}

#[test]
fn map_route_and_arrival_use_the_chosen_estimate_even_when_it_is_wrong() {
    let mut errors = vec![];
    for mode in Mode::ALL {
        let mut rt = playground(mode);
        rt.execute(DriveTo([0., 1.2]));
        let mut poses = vec![rt.navigation_pose()];
        for tick in 1..=550 {
            let before = rt.navigation_pose();
            rt.step_ticks(1);
            poses.push(rt.navigation_pose());
            if mode != Mode::Fused && tick >= 11 && tick % 5 == 1 {
                assert_eq!(rt.last_scan_pose(), poses[tick - 6]);
            }
            if !rt.driving() {
                assert_eq!(rt.drive_frame().unwrap().origin, before);
                break;
            }
        }
        let f = rt.drive_frame().unwrap();
        assert_eq!(f.status, Status::Arrived);
        assert!(f.origin.x_m.hypot(f.origin.y_m - 1.2) <= 0.03);
        assert_eq!(rt.snapshot().wall_contacts, 0);
        let truth = rt.pose();
        errors.push(truth.x_m.hypot(truth.y_m - 1.2));
        let estimates = rt.localization().unwrap();
        assert!(estimates.corrections > 10);
        assert!(estimates.wheels.radius_m > estimates.inertial.radius_m);
        assert!(estimates.inertial.radius_m > estimates.fused.radius_m);
    }
    assert!(
        errors[0] > 0.25 && errors[1] > 0.04 && errors[1] < 0.10 && errors[2] < 0.04,
        "{errors:?}"
    );
}

#[test]
fn restoring_mid_drive_preserves_reference_pending_sweeps_and_seed() {
    let mut rt = playground(Mode::Fused);
    rt.execute(DriveTo([-1.15, 1.26]));
    rt.step_ticks(155);
    let checkpoint = rt.checkpoint();
    rt.step_ticks(100);
    let expected = (
        rt.pose(),
        rt.localization(),
        rt.grid().counts(),
        rt.estimate_trail().clone(),
    );
    rt.execute(SetLocalization(Settings::default()));
    assert_eq!(rt.localization().unwrap().corrections, 0);
    assert_eq!(rt.estimate_trail().len(), 1);
    assert!(!rt.driving());
    rt.restore(checkpoint);
    rt.step_ticks(100);
    assert_eq!(
        expected,
        (
            rt.pose(),
            rt.localization(),
            rt.grid().counts(),
            rt.estimate_trail().clone()
        )
    );
    rt.execute(Reset);
    assert_eq!(rt.localization().unwrap().settings.profile, Profile::Drift);
    assert_eq!(rt.localization().unwrap().last_correction, None);
    assert_eq!(
        rt.navigation_pose(),
        RoomLayout::TwoRooms.default_start_pose()
    );
}

#[test]
fn stopped_mission_can_recover_a_small_offset_beyond_the_tracking_window() {
    let room = DynamicRoom::from_layout(RoomLayout::TwoBoxes);
    let mount = SensorRig::Centered.lidar();
    let scan = room.simulate_scan(Pose::default(), &mount);
    let k = Keyframe::new(Pose::default(), &mount, &scan).unwrap();
    let prior = Pose {
        x_m: 0.036,
        y_m: 0.,
        heading_deg: 0.,
    };
    assert!(k.align(prior, &mount, &scan).is_none());
    let (matched, _) = k.reacquire(prior, &mount, &scan).unwrap();
    assert!(matched.x_m.hypot(matched.y_m) < 0.001);
    assert!(k.reacquire(prior, &mount, &[]).is_none());
    assert!(
        k.reacquire(Pose { x_m: 0.25, ..prior }, &mount, &scan)
            .is_none()
    );
}
