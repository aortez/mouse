use std::fs;
use std::io;
use std::net::TcpListener;
use std::process::ExitCode;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::Duration;

use moused::{serve_replay_tcp, stream_replay_session};

const HELP: &str = "Usage: moused [OPTIONS]

Read-only LiDAR and ESP32 telemetry streaming daemon for Mouse.
Opens serial ports strictly O_RDONLY (never sends motor or servo commands).

Options:
  --stdio                      Stream NDJSON over stdout (for on-demand SSH sessions)
  --listen ADDR:PORT           Listen for TCP clients (default: 127.0.0.1:7420)
  --lidar DEV                  LD19 serial device (default: /dev/ttyUSB0)
  --uart DEV                   ESP32 UART device or 'none' (default: /dev/ttyAMA0)
  --pause-service UNIT         Pause systemd service (SIGSTOP) only during active stream
                               and resume (SIGCONT) immediately on disconnect or exit
  --replay FILE.bin            Mock mode: loop revolutions from a local LD19 capture at 10 Hz
  --max-clients N              Exit after serving N TCP clients
  -h, --help                   Print this help message";

static STOP_FLAG: AtomicBool = AtomicBool::new(false);

#[cfg(unix)]
extern "C" fn on_signal(_sig: libc::c_int) {
    STOP_FLAG.store(true, Ordering::Relaxed);
}

#[cfg(unix)]
fn install_signal_handlers() {
    unsafe {
        let _ = libc::signal(libc::SIGPIPE, libc::SIG_IGN);
        for sig in [libc::SIGINT, libc::SIGTERM, libc::SIGHUP] {
            let _ = libc::signal(sig, on_signal as *const () as libc::sighandler_t);
        }
    }
}

#[cfg(not(unix))]
fn install_signal_handlers() {}

fn main() -> ExitCode {
    install_signal_handlers();

    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.iter().any(|a| a == "--help" || a == "-h") {
        println!("{HELP}");
        return ExitCode::SUCCESS;
    }

    let mut stdio = false;
    let mut listen = String::from("127.0.0.1:7420");
    let mut lidar = String::from("/dev/ttyUSB0");
    let mut uart = String::from("/dev/ttyAMA0");
    let mut pause_service: Option<String> = None;
    let mut replay: Option<String> = None;
    let mut max_clients: Option<usize> = None;

    let mut iter = args.iter().map(String::as_str);
    let parse_res: Result<(), String> = (|| {
        while let Some(flag) = iter.next() {
            let mut val = || {
                iter.next()
                    .filter(|v| !v.is_empty())
                    .ok_or_else(|| format!("{flag} requires a value"))
            };
            match flag {
                "--stdio" => stdio = true,
                "--listen" => listen = val()?.to_owned(),
                "--lidar" => lidar = val()?.to_owned(),
                "--uart" => uart = val()?.to_owned(),
                "--pause-service" => pause_service = Some(val()?.to_owned()),
                "--replay" => replay = Some(val()?.to_owned()),
                "--max-clients" => {
                    max_clients = Some(
                        val()?
                            .parse::<usize>()
                            .ok()
                            .filter(|&n| n >= 1)
                            .ok_or("--max-clients requires an integer >= 1")?,
                    );
                }
                other => return Err(format!("unknown option {other}")),
            }
        }
        Ok(())
    })();

    if let Err(err) = parse_res {
        eprintln!("{err}\n\n{HELP}");
        return ExitCode::from(2);
    }

    let stop = Arc::new(AtomicBool::new(false));
    let stop_bg = Arc::clone(&stop);
    thread::spawn(move || {
        while !STOP_FLAG.load(Ordering::Relaxed) {
            thread::sleep(Duration::from_millis(20));
        }
        stop_bg.store(true, Ordering::Relaxed);
    });

    if let Some(replay_path) = replay {
        let bytes = match fs::read(&replay_path) {
            Ok(b) => b,
            Err(e) => {
                eprintln!("cannot read {replay_path}: {e}");
                return ExitCode::from(2);
            }
        };
        let res = if stdio {
            let mut out = io::stdout().lock();
            stream_replay_session(&mut out, &bytes, &stop, true)
        } else {
            match TcpListener::bind(&listen) {
                Ok(listener) => serve_replay_tcp(listener, bytes, max_clients, stop),
                Err(e) => Err(e),
            }
        };
        if let Err(e) = res
            && e.kind() != io::ErrorKind::BrokenPipe
        {
            eprintln!("moused replay error: {e}");
            return ExitCode::from(1);
        }
        return ExitCode::SUCCESS;
    }

    #[cfg(unix)]
    {
        let uart_opt = (uart != "none").then_some(uart.as_str());
        let pause_opt = pause_service.as_deref();
        if stdio {
            let mut out = io::stdout().lock();
            if let Err(e) =
                moused::stream_live_session(&mut out, &lidar, uart_opt, pause_opt, &stop, true)
                && e.kind() != io::ErrorKind::BrokenPipe
            {
                eprintln!("moused live stream error: {e}");
                return ExitCode::from(1);
            }
            return ExitCode::SUCCESS;
        }

        let listener = match TcpListener::bind(&listen) {
            Ok(l) => l,
            Err(e) => {
                eprintln!("cannot bind {listen}: {e}");
                return ExitCode::from(1);
            }
        };
        let _ = listener.set_nonblocking(true);
        let mut served = 0usize;
        while !stop.load(Ordering::Relaxed) {
            if let Some(limit) = max_clients
                && served >= limit
            {
                break;
            }
            match listener.accept() {
                Ok((mut stream, _peer)) => {
                    let _ = stream.set_nodelay(true);
                    let _ = moused::stream_live_session(
                        &mut stream,
                        &lidar,
                        uart_opt,
                        pause_opt,
                        &stop,
                        false,
                    );
                    served += 1;
                }
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                    thread::sleep(Duration::from_millis(20));
                }
                Err(e) => {
                    eprintln!("accept error: {e}");
                    return ExitCode::from(1);
                }
            }
        }
        ExitCode::SUCCESS
    }

    #[cfg(not(unix))]
    {
        eprintln!("live serial capture requires Unix; use --replay FILE.bin");
        ExitCode::from(2)
    }
}
