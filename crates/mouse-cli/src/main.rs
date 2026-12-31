mod acoustic;
mod align;
mod bench;
mod brain;
mod depth_check;
mod effectiveness;
mod explore;
mod gimbal;
mod lidar;
mod longitudinal;
mod map;
mod motion;
mod ops;
mod report;
mod rover_cmd;
mod sensors;
mod step;
mod stress;
mod supervisor;
mod trace;
mod train_nav;
mod vision;

use std::{env, process::ExitCode};

use mouse_sim::one_more_scan::{ScreenSide, Station, scan};

const HELP: &str = "Usage: mouse status [HOST[:7421]] [--rover HOST[:7421]] [--json]
       mouse depth-check [HOST[:7421]] [--wake] [--scene-cm CARPET,DROP,HARDWOOD] [--save FILE] [--json]
       mouse depth-check --replay FILE [--scene-cm CARPET,DROP,HARDWOOD] [--json]
       mouse doctor [HOST[:7421]] [--rover HOST[:7421]] [--json]
       mouse logs [HOST[:7421]] [--rover HOST[:7421]] [--daemon|--power|--chat] [--lines N] [--follow] [--json]
       mouse attach [HOST[:7421]] [--rover HOST[:7421]] [--vlm-url URL] [--vlm-model ID]
       mouse perception [HOST[:7421]] [--rover HOST[:7421]] [--json]
       mouse sectors [HOST[:7421]] [--rover HOST[:7421]] [--json]
       mouse map [HOST[:7421]] [--rover HOST[:7421]] [--ascii] [--reset [--wipe-landmarks]] [--json]
       mouse viewpoints [HOST[:7421]] [--rover HOST[:7421]] [--policy geometry|nearest] [--json]
       mouse landmarks [HOST[:7421]] [list | add NAME ... | rm NAME | clear] [--json]
       mouse go [HOST[:7421]] <forward:M|pivot:DEG|waypoint:DX,DY|path:DX,DY;...> [--no-wait] [--json]
       mouse path [HOST[:7421]] [--append|--splice|--renew] [--world|--tail|--rover-frame|--anchor] [--lease-ms MS] [--step-id N] [--wait|--no-wait] [--json] [DX,DY;... | X,Y;...]
       mouse goto [HOST[:7421]] (--x M --y M | --dx M --dy M | --landmark NAME) [--standoff M] [--no-replan] [--dry-run] [--no-wait] [--json]
       mouse orbit [HOST[:7421]] (LANDMARK | --x M --y M) [--radius M] [--cw | --ccw] [--dry-run] [--no-wait] [--json]
       mouse stop [HOST[:7421]] [--rover HOST[:7421]] [--json]
       mouse standby [on|off|status] [HOST[:7421]] [--rover HOST[:7421]] [--json]
       mouse wake [HOST[:7421]] [--rover HOST[:7421]] [--json]
       mouse tether [HOST[:7421]] [connected|disconnected|unknown] [--json]
       mouse look [HOST[:7421]] [PAN [TILT] | center] [--speed N] [--acc N] [--save FILE.jpg] [--no-wait] [--json]
       mouse gym one-more-scan
       mouse gym brain [--session FILE.ndjson | --replay EVENTS] [--goal X,Y] [--route] [--ndjson]
       mouse gym sensors [--session FILE.ndjson | --capture DIR | --acoustic DIR | --replay EVENTS] [--record | --ndjson]
       mouse gym sensors --imu-study PROFILES --capture DIR
       mouse gym sensors --imu-flight PROFILES STREAM.ndjson
       mouse gym sensors --terrain [--scene COURSE] [--position N] [--ndjson]
       mouse gym sensors --tracks [(--capture DIR | --replay EVENTS) --calibration FILE] [--ndjson]
       mouse gym sensors --recheck [--seed N] [--trials N] [--html]
       mouse gym sensors --calibrate-terrain LEVEL FRONT_UP LEFT_UP
       mouse gym sensors (--capture DIR | --replay EVENTS) --terrain [--calibration FILE] [--ndjson]
       mouse gym two-boxes [--recording FILE] [--scans FIRST-LAST] [--forward-deg N] [--html]
       mouse gym wall --recording FILE [--before FILE [--turn-deg N]] [--scans FIRST-LAST] [--forward-deg N] [--html]
       mouse gym map [--station FILE[@X,Y,DEG]]... [--scans FIRST-LAST] [--cell-cm N] [--extent-m N]
                     [--forward-deg N] [--offset-cm N] [--mask START-END|none] [--html]
       mouse gym align [--station FILE[@X,Y,DEG]]... [--window local|turn|full]
                       [--cell-cm N] [--extent-m N] [--forward-deg N] [--offset-cm N]
                       [--mask START-END|none] [--json]
       mouse gym explore [--layout two-boxes|two-rooms|l-corridor|slalom|crossroads|all]
                         [--mode both|stations|drive] [--controller scripted|learned|both]
                         [--stops N] [--budget-m N]
       mouse gym explore --station FILE[@X,Y,DEG]...
       mouse gym stress [--scenario nominal|sensor-noise|latency-100ms|latency-200ms|drive-bias|miscalibrated|sim-to-real|all]
                        [--layout two-boxes|two-rooms|l-corridor|slalom|crossroads|all]
                        [--controller scripted|learned|both] [--policy geometry|nearest]
                        [--seeds N] [--time-s N] [--detail] [--json]
       mouse gym train-nav [--seed N] [--epochs N] [--dagger-rounds N] [--write-weights PATH]
       mouse gym motion-baseline --recording FILE.ndjson [--json]
       mouse gym gimbal-timing --recording FILE.ndjson [--json]
       mouse gym bench-stop --recording FILE.ndjson [--json]
       mouse gym watchdog --recording FILE.ndjson [--json]
       mouse gym supervisor [--recording TRIAL_DIR] [--json]
       mouse gym supervisor --recording TRIAL_DIR [--recording TRIAL_DIR ...] --html
       mouse gym step [--layout two-boxes|two-rooms|l-corridor|slalom|crossroads]
                      [--scenario nominal|sensor-noise|drive-bias|sim-to-real]
                      [--move forward:M|pivot:DEG]... [--steps N] [--no-align] [--json]
       mouse gym trace FILE.json [FILE2.json ...] [--json]
       mouse gym longitudinal [--sim [gentle-start|precision-stop|emergency-stop|all]]
                              [--trace FILE.json ...] [--surface carpet|hard-floor|all] [--catalog] [--json]
       mouse gym effectiveness [--sim] [--replay PATH ...] [--slam FILE.jsonl]
                               [--policy observe|protect] [--track-m M] [--persist-ms MS] [--json]
       mouse gym acoustic [--sim] [--recording DIR_OR_WAV] [--baseline DIR_OR_WAV]
                          [--compare DIR...] [--channel auto|left|right|mix]
                          [--window-samples N] [--hop-samples N] [--json | --ndjson | --html]
       mouse gym vision --vlm-url URL [--vlm-model ID] [--rover HOST:7421 [--panorama] | --image FILE.jpg | --list-models]
                        [--mission TEXT] [--json]

One More Scan compares three stations in four cardboard layouts.
Two Boxes compares simulated or raw LD19 readings with the measured box faces.
Wall fits a ±10° wall sector and can compare against an earlier capture or turn.
Map fuses simulated or recorded stations into a 2D occupancy grid.
Align matches subsequent LiDAR scans against the occupancy grid to recover pose without ground truth.
Explore ranks frontier viewpoints and compares Geometry vs Nearest policies across layouts and controllers.
Stress tests Scripted vs Learned navigation under noise, dropouts, latency, drive bias, and calibration errors.
Train Nav trains the 111-float ego-centric polar MLP navigation controller via multi-layout DAgger.
Motion Baseline checks a parked rover's recorded wheel, gyro and sensor timing data.
Gimbal Timing compares telemetry and serial echoes with gimbal polling on, off and restored.
Bench Stop checks the recorded wheel response to one pulse and an explicit stop.
Watchdog checks whether the wheels settled before any backup stop, with and without serial traffic.
Supervisor tests local stop rules under a virtual clock with no hardware access.
Step executes bounded supervised single-step moves (forward <= 0.25 m, pivot <= 90°) with 2D scan-to-map alignment.
Trace analyzes timestamped step_guard recordings (breakaway asymmetry, coast, rest settling, gyro vs. LiDAR truth).
Longitudinal runs #11 gentle-start, precision-stop, and emergency-stop simulations or replays recorded traces into a catalog.
Effectiveness runs #19 motion-effectiveness fault-injection simulations or replays recorded traces through moused's monitor.
Acoustic runs #25 offline USB audio FFT, band-energy, tonality, flux, and baseline-subtracted comparison against moused telemetry.
Vision captures a live frame or 3-view gimbal panorama from Stage 2 moused and asks an OpenAI-compatible VLM advisor.
Status/Logs/Attach/Sectors/Map/Viewpoints/Landmarks/Go/Stop/Tether/Look talk directly to moused HTTP (:7421) without manual curl or API boilerplate.
Scan numbers start at 1. Use --html to write a standalone viewer to stdout.";

fn main() -> ExitCode {
    let args: Vec<_> = env::args().skip(1).collect();
    match args.as_slice() {
        [cmd, rest @ ..] if cmd == "status" => {
            if let Err(message) = ops::run_status(rest) {
                eprintln!("{message}");
                return ExitCode::from(2);
            }
        }
        [cmd, rest @ ..] if cmd == "depth-check" => {
            if let Err(message) = depth_check::run(rest) {
                eprintln!("{message}");
                return ExitCode::from(2);
            }
        }
        [cmd, rest @ ..] if cmd == "doctor" => {
            if let Err(message) = ops::run_doctor(rest) {
                eprintln!("{message}");
                return ExitCode::from(2);
            }
        }
        [cmd, rest @ ..] if cmd == "logs" => {
            if let Err(message) = ops::run_logs(rest) {
                eprintln!("{message}");
                return ExitCode::from(2);
            }
        }
        [cmd, rest @ ..] if cmd == "attach" => {
            if let Err(message) = ops::run_attach(rest) {
                eprintln!("{message}");
                return ExitCode::from(2);
            }
        }
        [cmd, rest @ ..] if cmd == "perception" => {
            if let Err(message) = rover_cmd::run_perception(rest) {
                eprintln!("{message}");
                return ExitCode::from(2);
            }
        }
        [cmd, rest @ ..] if cmd == "sectors" => {
            if let Err(message) = rover_cmd::run_sectors(rest) {
                eprintln!("{message}");
                return ExitCode::from(2);
            }
        }
        [cmd, rest @ ..] if cmd == "map" => {
            if let Err(message) = rover_cmd::run_map(rest) {
                eprintln!("{message}");
                return ExitCode::from(2);
            }
        }
        [cmd, rest @ ..] if cmd == "viewpoints" => {
            if let Err(message) = rover_cmd::run_viewpoints(rest) {
                eprintln!("{message}");
                return ExitCode::from(2);
            }
        }
        [cmd, rest @ ..] if cmd == "landmarks" => {
            if let Err(message) = rover_cmd::run_landmarks(rest) {
                eprintln!("{message}");
                return ExitCode::from(2);
            }
        }
        [cmd, rest @ ..] if cmd == "go" => {
            if let Err(message) = rover_cmd::run_go(rest) {
                eprintln!("{message}");
                return ExitCode::from(2);
            }
        }
        [cmd, rest @ ..] if cmd == "path" => {
            if let Err(message) = rover_cmd::run_path(rest) {
                eprintln!("{message}");
                return ExitCode::from(2);
            }
        }
        [cmd, rest @ ..] if cmd == "goto" => {
            if let Err(message) = rover_cmd::run_goto(rest) {
                eprintln!("{message}");
                return ExitCode::from(2);
            }
        }
        [cmd, rest @ ..] if cmd == "orbit" => {
            if let Err(message) = rover_cmd::run_orbit(rest) {
                eprintln!("{message}");
                return ExitCode::from(2);
            }
        }
        [cmd, rest @ ..] if cmd == "stop" => {
            if let Err(message) = rover_cmd::run_stop(rest) {
                eprintln!("{message}");
                return ExitCode::from(2);
            }
        }
        [cmd, rest @ ..] if cmd == "standby" => {
            if let Err(message) = ops::run_standby(rest) {
                eprintln!("{message}");
                return ExitCode::from(2);
            }
        }
        [cmd, rest @ ..] if cmd == "wake" => {
            if let Err(message) = ops::run_wake(rest) {
                eprintln!("{message}");
                return ExitCode::from(2);
            }
        }
        [cmd, rest @ ..] if cmd == "tether" => {
            if let Err(message) = rover_cmd::run_tether(rest) {
                eprintln!("{message}");
                return ExitCode::from(2);
            }
        }
        [cmd, rest @ ..] if cmd == "look" => {
            if let Err(message) = rover_cmd::run_look(rest) {
                eprintln!("{message}");
                return ExitCode::from(2);
            }
        }
        [cmd, gym] if cmd == "gym" && gym == "one-more-scan" => run_one_more_scan(),
        [cmd, gym, rest @ ..] if cmd == "gym" && matches!(gym.as_str(), "two-boxes" | "wall") => {
            if let Err(message) = lidar::run(gym, rest) {
                eprintln!("{message}\n\n{HELP}");
                return ExitCode::from(2);
            }
        }
        [cmd, gym, rest @ ..] if cmd == "gym" && gym == "map" => {
            if let Err(message) = map::run(rest) {
                eprintln!("{message}\n\n{HELP}");
                return ExitCode::from(2);
            }
        }
        [cmd, gym, rest @ ..] if cmd == "gym" && gym == "align" => {
            if let Err(message) = align::run(rest) {
                eprintln!("{message}\n\n{HELP}");
                return ExitCode::from(2);
            }
        }
        [cmd, gym, rest @ ..] if cmd == "gym" && gym == "brain" => {
            if let Err(message) = brain::run(rest) {
                eprintln!("{message}");
                return ExitCode::from(2);
            }
        }
        [cmd, gym, rest @ ..] if cmd == "gym" && gym == "sensors" => {
            if let Err(message) = sensors::run(rest) {
                eprintln!("{message}");
                return ExitCode::from(2);
            }
        }
        [cmd, gym, rest @ ..] if cmd == "gym" && gym == "explore" => {
            if let Err(message) = explore::run(rest) {
                eprintln!("{message}\n\n{HELP}");
                return ExitCode::from(2);
            }
        }
        [cmd, gym, rest @ ..] if cmd == "gym" && gym == "stress" => {
            if let Err(message) = stress::run(rest) {
                eprintln!("{message}\n\n{HELP}");
                return ExitCode::from(2);
            }
        }
        [cmd, gym, rest @ ..] if cmd == "gym" && gym == "step" => {
            if let Err(message) = step::run(rest) {
                eprintln!("{message}\n\n{HELP}");
                return ExitCode::from(2);
            }
        }
        [cmd, gym, rest @ ..] if cmd == "gym" && gym == "trace" => {
            if let Err(message) = trace::run(rest) {
                eprintln!("{message}\n\n{HELP}");
                return ExitCode::from(2);
            }
        }
        [cmd, gym, rest @ ..] if cmd == "gym" && gym == "longitudinal" => {
            if let Err(message) = longitudinal::run(rest) {
                eprintln!("{message}\n\n{HELP}");
                return ExitCode::from(2);
            }
        }
        [cmd, gym, rest @ ..] if cmd == "gym" && gym == "effectiveness" => {
            if let Err(message) = effectiveness::run(rest) {
                eprintln!("{message}\n\n{HELP}");
                return ExitCode::from(2);
            }
        }
        [cmd, gym, rest @ ..] if cmd == "gym" && gym == "acoustic" => {
            if let Err(message) = acoustic::run(rest) {
                eprintln!("{message}\n\n{HELP}");
                return ExitCode::from(2);
            }
        }
        [cmd, gym, rest @ ..] if cmd == "gym" && gym == "train-nav" => {
            if let Err(message) = train_nav::run(rest) {
                eprintln!("{message}\n\n{HELP}");
                return ExitCode::from(2);
            }
        }
        [cmd, gym, rest @ ..] if cmd == "gym" && gym == "vision" => {
            if let Err(message) = vision::run(rest) {
                eprintln!("{message}\n\n{HELP}");
                return ExitCode::from(2);
            }
        }
        [cmd, gym, rest @ ..]
            if cmd == "gym"
                && matches!(
                    gym.as_str(),
                    "motion-baseline" | "bench-stop" | "watchdog" | "supervisor"
                ) =>
        {
            let run = match gym.as_str() {
                "bench-stop" => bench::run,
                "watchdog" => bench::watchdog::run,
                "supervisor" => supervisor::run,
                _ => motion::run,
            };
            match run(rest) {
                Ok(true) => {}
                Ok(false) => return ExitCode::FAILURE,
                Err(message) => {
                    eprintln!("{message}");
                    return ExitCode::from(2);
                }
            }
        }
        [cmd, gym, rest @ ..] if cmd == "gym" && gym == "gimbal-timing" => {
            if let Err(message) = gimbal::run(rest) {
                eprintln!("{message}");
                return ExitCode::from(2);
            }
        }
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
