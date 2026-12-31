//! Ordered round trips, in both directions, under all three sensor presets.
//! cargo run --release --locked -p mouse-sim --example missions > missions.csv
use mouse_sim::{
    chassis,
    localization::{Mode, Profile, Settings},
    mission::{Action, Phase},
    patrol::RoomLayout::{self, *},
    rig::SensorRig,
    runtime::{ExperimentRuntime, FIXED_STEP_S, RuntimeCommand, RuntimeConfig},
};

type Stops = [[f64; 2]; 3];

const ROUTES: [(RoomLayout, Stops); 5] = [
    (TwoBoxes, [[1.2, -0.4], [0.8, 1.2], [-1.2, 0.8]]),
    (TwoRooms, [[-0.4, 0.8], [1.2, 1.2], [1.2, -0.8]]),
    (LCorridor, [[0.8, -0.8], [1.2, 1.2], [0.4, 0.4]]),
    (Slalom, [[-1.2, 0.4], [0., 1.2], [1.2, 0.]]),
    (Crossroads, [[-0.8, 1.2], [1.2, 1.2], [0.8, -0.8]]),
];

fn main() {
    println!(
        "layout,order,profile,phase,issue,stops,skipped,max_stop_mm,home_mm,success,min_gap_mm,contacts,travel_m,time_s,reroutes,retries"
    );
    let jobs = ROUTES.map(|(layout, stops)| {
        std::thread::spawn(move || {
            let mut rows = Vec::new();
            for profile in [Profile::Ideal, Profile::Slip, Profile::Drift] {
                for reverse in [false, true] {
                    rows.push(run(layout, stops, profile, reverse));
                }
            }
            rows
        })
    });
    for job in jobs {
        for result in job.join().unwrap() {
            println!("{result}");
        }
    }
}

fn run(layout: RoomLayout, mut stops: Stops, profile: Profile, reverse: bool) -> String {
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
    if reverse {
        stops.reverse();
    }
    let start = rt.pose();
    rt.mission_action(Action::New).unwrap();
    for stop in stops {
        rt.mission_action(Action::Add(stop)).unwrap();
    }
    rt.mission_action(Action::Start).unwrap();
    let mut min_gap = f64::INFINITY;
    let mut worst: f64 = 0.;
    let mut ticks = 0;
    while rt.driving() {
        let n = rt.mission().unwrap().visits.len();
        rt.step_ticks(1);
        ticks += 1;
        assert!(ticks < 30000);
        let p = rt.pose();
        min_gap = min_gap.min(chassis::solid_gap_m(rt.room(), p));
        if n < stops.len() && rt.mission().unwrap().visits.len() > n {
            worst = worst.max((p.x_m - stops[n][0]).hypot(p.y_m - stops[n][1]) * 1000.);
        }
    }
    let f = rt.mission().unwrap();
    let home = (rt.pose().x_m - start.x_m).hypot(rt.pose().y_m - start.y_m) * 1000.;
    let snap = rt.snapshot();
    let ok = f.phase == Phase::Finished
        && f.reached() == stops.len()
        && home <= 40.
        && worst <= 40.
        && snap.wall_contacts == 0;
    format!(
        "{layout:?},{},{profile:?},{:?},{:?},{},{},{worst:.2},{home:.2},{ok},{:.2},{},{:.3},{:.2},{},{}",
        if reverse { "reverse" } else { "forward" },
        f.phase,
        f.issue,
        f.reached(),
        f.skipped(),
        min_gap * 1000.,
        snap.wall_contacts,
        snap.actual_travel_m,
        f64::from(ticks) * FIXED_STEP_S,
        f.reroutes,
        f.recoveries
    )
}
