//! Single-session Linux worker. The launcher owns both transports and the
//! independently timed stop guard. This process never opens a motor device.
#[cfg(target_os = "linux")]
mod worker;

fn main() -> std::process::ExitCode {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if args == ["--help"] || args == ["-h"] {
        println!(
            "mouse-motion --worker CONTROLLER_FD GUARD_FD [--watch-wlan0]\nRequires two connected local sequenced packet sockets from the bench launcher."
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
    eprintln!(
        "Use the Linux bench launcher for a live session or mouse gym supervisor to simulate."
    );
    std::process::ExitCode::from(2)
}
