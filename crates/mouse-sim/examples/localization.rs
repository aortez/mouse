//! Replay the 156 parked-clearance goals in each layout set with each
//! localization source in control. CSV order is independent of scheduling.
//! cargo run --release -p mouse-sim --example localization > drives.csv
use mouse_sim::{
    chassis,
    destination::Status,
    localization::{Mode, Profile, Settings},
    occupancy::Pose,
    patrol::{DynamicRoom, RoomLayout},
    rig::SensorRig,
    runtime::{ExperimentRuntime, FIXED_STEP_S, RuntimeCommand, RuntimeConfig},
};

fn goals() -> Vec<(RoomLayout, Pose)> {
    let mut goals = Vec::new();
    for layout in RoomLayout::ALL {
        let room = DynamicRoom::from_layout(layout);
        for row in -3..=3 {
            for col in -3..=3 {
                let goal = Pose {
                    x_m: f64::from(col) * 0.40,
                    y_m: f64::from(row) * 0.40,
                    heading_deg: 0.,
                };
                if chassis::solid_gap_m(&room, goal) >= 0.132 {
                    goals.push((layout, goal));
                }
            }
        }
    }
    goals
}

fn main() {
    let goals = &goals();
    assert_eq!(goals.len(), 156, "The benchmark goal set changed");
    std::thread::scope(|scope| {
        let mut jobs = Vec::new();
        for profile in [Profile::Ideal, Profile::Slip, Profile::Drift] {
            for mode in Mode::ALL {
                jobs.push(scope.spawn(move || {
                    goals
                        .iter()
                        .map(|&(layout, goal)| run(layout, Settings { mode, profile }, goal))
                        .collect::<Vec<_>>()
                }));
            }
        }
        println!(
            "profile,mode,layout,x_m,y_m,status,within_40mm,estimated_goal_mm,true_goal_mm,settled_goal_mm,pose_error_mm,rms_pose_mm,min_gap_mm,contacts,time_s,reroutes,corrections"
        );
        for job in jobs {
            for result in job.join().unwrap() {
                println!("{result}");
            }
        }
    });
}

fn distance(p: Pose, q: Pose) -> f64 {
    (p.x_m - q.x_m).hypot(p.y_m - q.y_m) * 1000.
}

fn run(layout: RoomLayout, settings: Settings, goal: Pose) -> String {
    let mut rt = ExperimentRuntime::new(RuntimeConfig {
        physical_mount: SensorRig::Centered.lidar(),
        estimated_mount: SensorRig::Centered.lidar(),
        simulate_depth: true,
        ..RuntimeConfig::for_layout(layout)
    });
    rt.execute(RuntimeCommand::SetLocalization(settings));
    rt.execute(RuntimeCommand::DriveTo([goal.x_m, goal.y_m]));
    let mut min_gap = f64::INFINITY;
    let mut squared = 0.;
    let mut ticks = 0;
    while rt.driving() {
        rt.step_ticks(1);
        ticks += 1;
        assert!(ticks <= 2251);
        squared += distance(rt.navigation_pose(), rt.pose()).powi(2);
        min_gap = min_gap.min(chassis::solid_gap_m(rt.room(), rt.pose()));
    }
    let f = rt.drive_frame().unwrap().clone();
    let actual = distance(rt.pose(), goal);
    let error = distance(rt.navigation_pose(), rt.pose());
    let estimate = distance(rt.navigation_pose(), goal);
    let corrections = if settings.mode == Mode::Fused {
        rt.localization().unwrap().corrections
    } else {
        0
    };
    // Keep the original decision-time score, and separately check the
    // stop after 0.5 s to include any residual actuator lag.
    for _ in 0..25 {
        rt.step_ticks(1);
        min_gap = min_gap.min(chassis::solid_gap_m(rt.room(), rt.pose()));
    }
    let settled = distance(rt.pose(), goal);
    let snap = rt.snapshot();
    let success =
        f.status == Status::Arrived && actual <= 40. && settled <= 40. && snap.wall_contacts == 0;
    format!(
        "{:?},{:?},{layout:?},{:.1},{:.1},{:?},{success},{estimate:.3},{actual:.3},{settled:.3},{error:.3},{:.3},{:.3},{},{:.2},{},{}",
        settings.profile,
        settings.mode,
        goal.x_m,
        goal.y_m,
        f.status,
        (squared / f64::from(ticks)).sqrt(),
        min_gap * 1000.,
        snap.wall_contacts,
        f64::from(ticks) * FIXED_STEP_S,
        f.reroutes,
        corrections
    )
}
