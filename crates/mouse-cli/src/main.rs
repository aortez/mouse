use std::{env, process::ExitCode};

use mouse_sim::one_more_scan::{ScreenSide, Station, scan};

const HELP: &str = "Usage: mouse gym one-more-scan

Compare the three observation stations in all four cardboard layouts.";

fn main() -> ExitCode {
    let args: Vec<_> = env::args().skip(1).collect();
    match args.as_slice() {
        [cmd, gym] if cmd == "gym" && gym == "one-more-scan" => run_one_more_scan(),
        [arg] if arg == "--help" || arg == "-h" => println!("{HELP}"),
        _ => {
            eprintln!("{HELP}");
            return ExitCode::from(2);
        }
    }
    ExitCode::SUCCESS
}

fn run_one_more_scan() {
    println!("One More Scan — range and target state by station");
    println!(
        "{:<9}{:<10}{:<20}{:<20}Right",
        "Screen", "Panel", "Start", "Left"
    );
    for screen in [ScreenSide::Left, ScreenSide::Right] {
        for present in [true, false] {
            let panel = if present { "Present" } else { "Absent" };
            let [start, left, right] =
                [Station::Start, Station::Left, Station::Right].map(|station| {
                    let observation = scan(station, screen, present);
                    format!(
                        "{:.2} m {:?}",
                        observation.range_m,
                        observation.target_state()
                    )
                });
            let side = format!("{screen:?}");
            println!("{side:<9}{panel:<10}{start:<20}{left:<20}{right}");
        }
    }
}
