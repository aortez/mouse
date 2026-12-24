use std::fs;
use std::io;
use std::net::TcpListener;
#[cfg(unix)]
use std::os::fd::AsRawFd;
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::Duration;

#[cfg(unix)]
use moused::{BoundedFdWriter, DEFAULT_WRITE_TIMEOUT};
use moused::{
    daemon::{DEFAULT_STATUS_INTERVAL_SECS, DaemonConfig, run_daemon},
    effectiveness::EffectivenessPolicy,
    log::{self, LogLevel},
    serve_replay_tcp, stream_replay_session,
};

const HELP: &str = "Usage: moused [OPTIONS]

Persistent LiDAR, ESP32 telemetry, power-monitoring, camera-snapshot, and
(opt-in) supervised motion/gimbal daemon for Mouse.
Opens serial ports strictly O_RDONLY unless --enable-motion is explicitly passed.

Options:
  --daemon                     Run persistent multi-client sensor hub (recommended for systemd)
  --enable-motion              Opt-in Stage 2 supervised motion, gimbal & OLED control over UART
  --effectiveness-mode MODE    Motion effectiveness policy: protect (default) or observe
  --stdio                      Stream NDJSON over stdout (for on-demand SSH sessions)
  --listen ADDR:PORT           Listen for NDJSON TCP clients (default: 127.0.0.1:7420)
  --http ADDR:PORT             Enable HTTP status/metrics/snapshot server (implies --daemon)
  --lidar DEV                  LD19 serial device (default: /dev/ttyUSB0)
  --uart DEV                   ESP32 UART device or 'none' (default: /dev/ttyAMA0)
  --tof auto|BY-ID|none        Fixed Pico 8x8 depth reader (daemon only, default none)
  --terrain-calibration FILE   Three parked IMU references from mouse gym sensors
  --camera DEV                 V4L2 camera device or 'none' (default: /dev/video0)
  --power-log FILE.jsonl       Append power/charger events to JSONL log (daemon mode)
  --power-state FILE.json      Persist hybrid battery fuel-gauge state across restarts
  --critical-shutdown-secs N   Safely power off host after N seconds at critical battery (0=off)
  --tether-gpio-file PATH      Optional physical barrel-jack GPIO value file ('0'/'1')
  --tether-gpio-active-low     Treat GPIO '0' as cord connected instead of '1'
  --chat-log FILE.jsonl        Append VLM chat turns to rotating JSONL log (daemon mode)
  --log-level LEVEL            Log level: error, warn, info, debug (env: MOUSE_LOG, default: info)
  --status-interval-secs N     Periodic status heartbeat interval in seconds (default: 900, 0=off)
  --attach-or-run ADDR:PORT    In --stdio mode, relay from an already-running local moused
                               daemon if reachable, else open serial directly
  --pause-service UNIT         Pause systemd service (SIGSTOP) only during active stream
                               and resume (SIGCONT) immediately on disconnect or exit
  --replay FILE.bin            Mock mode: loop revolutions from a local LD19 capture at 10 Hz
  --max-clients N              Exit after serving N TCP clients (non-daemon mode)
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
        let mut sa: libc::sigaction = std::mem::zeroed();
        sa.sa_sigaction = on_signal as *const () as libc::sighandler_t;
        libc::sigemptyset(&mut sa.sa_mask);
        // Explicitly omit SA_RESTART so SIGTERM/SIGINT/SIGHUP interrupt blocking syscalls immediately.
        sa.sa_flags = 0;
        for sig in [libc::SIGINT, libc::SIGTERM, libc::SIGHUP] {
            let _ = libc::sigaction(sig, &sa, std::ptr::null_mut());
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

    let mut daemon_mode = false;
    let mut enable_motion = false;
    let mut effectiveness_policy = EffectivenessPolicy::default();
    let mut stdio = false;
    let mut listen = String::from("127.0.0.1:7420");
    let mut http: Option<String> = None;
    let mut lidar = String::from("/dev/ttyUSB0");
    let mut uart = String::from("/dev/ttyAMA0");
    let mut tof = None;
    let mut calibration = None;
    let mut camera = String::from("/dev/video0");
    let mut power_log: Option<PathBuf> = None;
    let mut power_state: Option<PathBuf> = None;
    let mut critical_shutdown_secs: u64 = 0;
    let mut tether_gpio_file: Option<PathBuf> = None;
    let mut tether_gpio_active_low = false;
    let mut chat_log: Option<PathBuf> = None;
    let mut log_level: Option<LogLevel> = None;
    let mut status_interval_secs: u64 = std::env::var("MOUSE_STATUS_INTERVAL_SECS")
        .ok()
        .and_then(|v| v.parse::<u64>().ok())
        .unwrap_or(DEFAULT_STATUS_INTERVAL_SECS);
    let mut attach_or_run: Option<String> = None;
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
                "--daemon" => daemon_mode = true,
                "--enable-motion" => {
                    enable_motion = true;
                    daemon_mode = true;
                }
                "--effectiveness-mode" => {
                    let raw = val()?;
                    effectiveness_policy = EffectivenessPolicy::parse(raw)
                        .ok_or("--effectiveness-mode requires one of: observe, protect")?;
                }
                "--stdio" => stdio = true,
                "--listen" => listen = val()?.to_owned(),
                "--http" => {
                    http = Some(val()?.to_owned());
                    daemon_mode = true;
                }
                "--lidar" => lidar = val()?.to_owned(),
                "--uart" => uart = val()?.to_owned(),
                "--tof" => {
                    let arg = val()?;
                    tof = (arg != "none").then(|| arg.to_owned());
                }
                "--terrain-calibration" => calibration = Some(val()?.to_owned()),
                "--camera" => camera = val()?.to_owned(),
                "--power-log" => power_log = Some(PathBuf::from(val()?)),
                "--power-state" => power_state = Some(PathBuf::from(val()?)),
                "--critical-shutdown-secs" => {
                    critical_shutdown_secs = val()?
                        .parse::<u64>()
                        .map_err(|_| "--critical-shutdown-secs requires a non-negative integer")?;
                }
                "--tether-gpio-file" => tether_gpio_file = Some(PathBuf::from(val()?)),
                "--tether-gpio-active-low" => tether_gpio_active_low = true,
                "--chat-log" => chat_log = Some(PathBuf::from(val()?)),
                "--log-level" => {
                    let raw = val()?;
                    log_level = Some(
                        LogLevel::parse(raw)
                            .ok_or("--log-level requires one of: error, warn, info, debug")?,
                    );
                }
                "--status-interval-secs" => {
                    status_interval_secs = val()?
                        .parse::<u64>()
                        .map_err(|_| "--status-interval-secs requires a non-negative integer")?;
                }
                "--attach-or-run" => attach_or_run = Some(val()?.to_owned()),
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

    if (tof.is_some() && (!daemon_mode || replay.is_some()))
        || (calibration.is_some() && tof.is_none())
    {
        eprintln!("--tof requires a live daemon and --terrain-calibration requires --tof");
        return ExitCode::from(2);
    }
    let terrain_alignment = match calibration {
        None => None,
        Some(path) => {
            let fit = fs::read(&path)
                .map_err(|e| e.to_string())
                .and_then(|bytes| {
                    serde_json::from_slice::<mouse_brain::terrain::References>(&bytes)
                        .map_err(|e| e.to_string())
                })
                .and_then(|r| r.align().map_err(String::from));
            match fit {
                Ok(a) => Some(a),
                Err(e) => {
                    eprintln!("invalid terrain calibration {path}: {e}");
                    return ExitCode::from(2);
                }
            }
        }
    };
    log::init(log_level);

    let stop = Arc::new(AtomicBool::new(false));
    let stop_bg = Arc::clone(&stop);
    thread::spawn(move || {
        while !STOP_FLAG.load(Ordering::Relaxed) {
            thread::sleep(Duration::from_millis(20));
        }
        stop_bg.store(true, Ordering::Relaxed);
    });

    let is_clean_stop = |e: &io::Error| {
        e.kind() == io::ErrorKind::BrokenPipe
            || (e.kind() == io::ErrorKind::ConnectionAborted && STOP_FLAG.load(Ordering::Relaxed))
    };

    if daemon_mode {
        let replay_bytes = match replay {
            Some(path) => match fs::read(&path) {
                Ok(b) => Some(b),
                Err(e) => {
                    eprintln!("cannot read {path}: {e}");
                    return ExitCode::from(2);
                }
            },
            None => None,
        };
        let cfg = DaemonConfig {
            listen_addr: listen,
            http_addr: http,
            lidar_dev: lidar,
            uart_dev: (uart != "none").then_some(uart),
            tof_dev: tof,
            terrain_alignment,
            camera_dev: (camera != "none").then_some(camera),
            power_log,
            power_state,
            chat_log,
            replay_bytes,
            status_interval_secs,
            critical_shutdown_secs,
            tether_gpio_file,
            tether_gpio_active_low,
            enable_motion,
            effectiveness_policy,
        };
        if let Err(e) = run_daemon(cfg, stop) {
            eprintln!("moused daemon error: {e}");
            return ExitCode::from(1);
        }
        return ExitCode::SUCCESS;
    }

    if let Some(replay_path) = replay {
        let bytes = match fs::read(&replay_path) {
            Ok(b) => b,
            Err(e) => {
                eprintln!("cannot read {replay_path}: {e}");
                return ExitCode::from(2);
            }
        };
        let res = if stdio {
            #[cfg(unix)]
            {
                BoundedFdWriter::new(libc::STDOUT_FILENO, &STOP_FLAG, true, DEFAULT_WRITE_TIMEOUT)
                    .and_then(|mut out| stream_replay_session(&mut out, &bytes, &STOP_FLAG, true))
            }
            #[cfg(not(unix))]
            {
                let mut out = io::stdout().lock();
                stream_replay_session(&mut out, &bytes, &stop, true)
            }
        } else {
            match TcpListener::bind(&listen) {
                Ok(listener) => serve_replay_tcp(listener, bytes, max_clients, stop),
                Err(e) => Err(e),
            }
        };
        if let Err(e) = res
            && !is_clean_stop(&e)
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
            if let Some(addr) = attach_or_run.as_deref()
                && let Ok(relayed) = moused::daemon::try_relay_tcp_to_stdio(addr, &STOP_FLAG)
                && relayed
            {
                return ExitCode::SUCCESS;
            }
            let res =
                BoundedFdWriter::new(libc::STDOUT_FILENO, &STOP_FLAG, true, DEFAULT_WRITE_TIMEOUT)
                    .and_then(|mut out| {
                        moused::stream_live_session(
                            &mut out, &lidar, uart_opt, pause_opt, &STOP_FLAG, true,
                        )
                    });
            if let Err(e) = res
                && !is_clean_stop(&e)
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
        while !STOP_FLAG.load(Ordering::Relaxed) {
            if let Some(limit) = max_clients
                && served >= limit
            {
                break;
            }
            match listener.accept() {
                Ok((stream, _peer)) => {
                    let _ = stream.set_nodelay(true);
                    if let Ok(mut out) = BoundedFdWriter::new(
                        stream.as_raw_fd(),
                        &STOP_FLAG,
                        false,
                        DEFAULT_WRITE_TIMEOUT,
                    ) {
                        let _ = moused::stream_live_session(
                            &mut out, &lidar, uart_opt, pause_opt, &STOP_FLAG, false,
                        );
                    }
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
