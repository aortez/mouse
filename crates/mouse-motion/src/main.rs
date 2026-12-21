//! Single-session Linux worker. The launcher owns both transports and the
//! independently timed stop guard. This process never opens a motor device.
#[cfg(target_os = "linux")]
mod step_worker;
#[cfg(target_os = "linux")]
mod worker;

fn main() -> std::process::ExitCode {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if args == ["--help"] || args == ["-h"] {
        println!(
            "mouse-motion --worker CONTROLLER_FD GUARD_FD [--watch-wlan0]\n\
             mouse-motion --step-worker CONTROLLER_FD GUARD_FD --move forward:M|pivot:DEG [--watch-wlan0]\n\
             Requires two connected local sequenced packet sockets from the guard launcher."
        );
        return std::process::ExitCode::SUCCESS;
    }
    #[cfg(target_os = "linux")]
    if let [mode, ctrl, guard, rest @ ..] = args.as_slice()
        && mode == "--worker"
        && (rest.is_empty() || rest == ["--watch-wlan0"])
        && let (Ok(ctrl), Ok(guard)) = (ctrl.parse(), guard.parse())
    {
        return match worker::run(ctrl, guard, !rest.is_empty()) {
            Ok(()) => std::process::ExitCode::SUCCESS,
            Err(err) => {
                eprintln!("mouse-motion failed to complete the session ({err})");
                std::process::ExitCode::FAILURE
            }
        };
    }
    #[cfg(target_os = "linux")]
    if let [mode, ctrl, guard, mv_flag, mv_spec, rest @ ..] = args.as_slice()
        && mode == "--step-worker"
        && mv_flag == "--move"
        && (rest.is_empty() || rest == ["--watch-wlan0"])
        && let (Ok(ctrl), Ok(guard)) = (ctrl.parse(), guard.parse())
    {
        let mv = match step_worker::parse_move_arg(mv_spec) {
            Ok(mv) => mv,
            Err(err) => {
                eprintln!("{err}");
                return std::process::ExitCode::from(2);
            }
        };
        return match step_worker::run(ctrl, guard, mv, !rest.is_empty()) {
            Ok(()) => std::process::ExitCode::SUCCESS,
            Err(err) => {
                eprintln!("mouse-motion step session failed ({err})");
                std::process::ExitCode::FAILURE
            }
        };
    }
    eprintln!(
        "Use the Linux guard launcher for a live session or mouse gym supervisor / step to simulate."
    );
    std::process::ExitCode::from(2)
}
