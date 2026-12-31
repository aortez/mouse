//! Compare how the choice of the next viewpoint affects a timed round trip.
//! cargo run --release --locked -p mouse-sim --example explore > explore.csv
use mouse_sim::{
    chassis,
    exploration::Strategy,
    localization::{Mode, Profile, Settings},
    mission::{Action, Phase},
    navigation::distance,
    patrol::RoomLayout,
    rig::SensorRig,
    runtime::{ExperimentRuntime, FIXED_STEP_S, RuntimeCommand, RuntimeConfig},
};

const SECONDS: u16 = 60;

fn main() {
    println!(
        "layout,profile,strategy,phase,reason,issue,visits,skipped,pairs,initial_pct,final_pct,discovered_m2,travel_m,elapsed_s,home_mm,min_gap_mm,contacts,on_time,success"
    );
    let jobs = RoomLayout::ALL.map(|layout| {
        std::thread::spawn(move || {
            let mut rows = vec![];
            for profile in [Profile::Ideal, Profile::Slip, Profile::Drift] {
                for strategy in Strategy::ALL {
                    rows.push(run(layout, profile, strategy));
                }
            }
            rows
        })
    });
    for job in jobs {
        for row in job.join().unwrap() {
            println!("{row}");
        }
    }
}

fn run(layout: RoomLayout, profile: Profile, strategy: Strategy) -> String {
    let mut rt = ExperimentRuntime::new(RuntimeConfig {
        physical_mount: SensorRig::Centered.lidar(),
        estimated_mount: SensorRig::Centered.lidar(),
        simulate_depth: true,
        ..RuntimeConfig::for_layout(layout)
    });
    rt.execute(RuntimeCommand::SetLocalization(Settings {
        mode: Mode::Fused,
        profile,
    }));
    let start = rt.pose();
    let before = rt.score();
    rt.mission_action(Action::New).unwrap();
    rt.mission_action(Action::Explore {
        strategy,
        seconds: SECONDS,
    })
    .unwrap();
    let mut min_gap = f64::INFINITY;
    let mut pairs = 0;
    let mut legs = 0;
    while rt.driving() {
        let m = rt.mission().unwrap();
        if m.stops.len() > legs {
            let choice = m.exploration.as_ref().unwrap().decision.chosen().unwrap();
            pairs += usize::from(choice.follow.is_some());
            legs = m.stops.len();
        }
        rt.step_ticks(1);
        min_gap = min_gap.min(chassis::solid_gap_m(rt.room(), rt.pose()));
        assert!(rt.snapshot().tick_count < 20000);
    }
    let m = rt.mission().unwrap();
    let snap = rt.snapshot();
    let after = rt.score();
    let end = rt.pose();
    let home = distance([start.x_m, start.y_m], [end.x_m, end.y_m]) * 1000.;
    let reason = m.exploration.as_ref().unwrap().ending;
    let seconds = snap.tick_count as f64 * FIXED_STEP_S;
    let on_time = seconds <= f64::from(SECONDS);
    let success = m.phase == Phase::Finished
        && on_time
        && m.reached() > 0
        && home <= 40.
        && snap.wall_contacts == 0;
    format!(
        "{layout:?},{profile:?},{strategy:?},{:?},{reason:?},{:?},{},{},{pairs},{:.2},{:.2},{:.3},{:.3},{seconds:.2},{home:.2},{:.2},{},{on_time},{success}",
        m.phase,
        m.issue,
        m.reached(),
        m.skipped(),
        before.free_coverage_ratio * 100.,
        after.free_coverage_ratio * 100.,
        after.true_free_m2 - before.true_free_m2,
        snap.actual_travel_m,
        min_gap * 1000.,
        snap.wall_contacts
    )
}
