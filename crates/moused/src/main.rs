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
    acoustic::{
        AcousticConfig, DEFAULT_ACOUSTIC_CHANNELS, DEFAULT_ACOUSTIC_DISCARD_MS,
        DEFAULT_ACOUSTIC_RATE_HZ, DEFAULT_ACOUSTIC_WINDOW,
    },
    daemon::{DEFAULT_STATUS_INTERVAL_SECS, DaemonConfig, ImuFlightConfig, run_daemon},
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
  --teleop ADDR:PORT           Enable low-latency UDP teleop socket (e.g. 0.0.0.0:7422, implies --daemon)
  --sensor-rig NAME            Paired LD19/ToF mounting: original or centered (required for live motion)
  --lidar DEV                  LD19 serial device (default: /dev/ttyUSB0)
  --uart DEV                   ESP32 UART device or 'none' (default: /dev/ttyAMA0)
  --tof auto|BY-ID|none        Fixed Pico 8x8 front depth reader (daemon only, default none)
  --depth-profile FILE.json    Optional front ToF mount/calibration JSON (requires --tof)
  --rear-tof BY-ID|none        Optional rear Pico 8x8 depth reader (daemon only, explicit by-id)
  --rear-depth-profile FILE    Optional rear ToF mount/calibration JSON (requires --rear-tof)
  --console auto|BY-ID|none    Optional RP2040-Touch-LCD-1.69 USB-CDC console bridge (implies --daemon)
  --terrain-calibration FILE   Three parked IMU references from mouse gym sensors
  --imu-flight STUDY DIR       Record private IMU transition clips (live daemon UART only)
  --camera-mount MODE          fixed or pan-tilt (defaults to the selected rig)
  --camera-profile FILE.json   Optional camera optics/pose JSON (HFOV, mount pose, calibration)
  --camera DEV|rpicam|none     V4L2 MJPEG path, Pi CSI via rpicam-vid, or off (default: /dev/video0)
  --acoustic-device DEV        Opt-in ALSA capture device (e.g. hw:CARD=Camera,DEV=0) or 'none' (implies --daemon)
  --acoustic-rate HZ           Acoustic capture sample rate (default: 48000)
  --acoustic-channels N        Acoustic capture channels: 1 or 2 (default: 2)
  --acoustic-channel MODE      Analysis channel: auto (default), left, right, mix
  --acoustic-gain-pct N        Optional fixed ALSA Mic capture gain % (0..=100) via amixer
  --acoustic-discard-ms N      Startup DC-pop discard window in ms (default: 150)
  --power-log FILE.jsonl       Append power/charger events to JSONL log (daemon mode)
  --power-state FILE.json      Persist hybrid battery fuel-gauge state across restarts
  --charge-alert-soc-pct PCT   One-shot charge alert target SoC % (50..=100, default 90, 0=off)
  --critical-shutdown-secs N   Safely power off host after N seconds at critical battery (0=off)
  --idle-standby-secs N        Auto-enter low-power standby after N idle seconds (daemon mode, 0=off)
  --usb-power-control MODE     Standby USB root-hub VBUS gating: auto (default) or none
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
    let mut teleop: Option<String> = None;
    let mut lidar = String::from("/dev/ttyUSB0");
    let mut uart = String::from("/dev/ttyAMA0");
    let mut rig = None;
    let mut camera_mount = None;
    let mut camera_profile_path: Option<PathBuf> = None;
    let mut depth_profile_path: Option<PathBuf> = None;
    let mut rear_depth_profile_path: Option<PathBuf> = None;
    let mut tof = None;
    let mut rear_tof = None;
    let mut console = None;
    let mut calibration = None;
    let mut imu_flight = None;
    let mut camera = String::from("/dev/video0");
    let mut acoustic_device: Option<String> = None;
    let mut acoustic_rate_hz: u32 = DEFAULT_ACOUSTIC_RATE_HZ;
    let mut acoustic_channels: u16 = DEFAULT_ACOUSTIC_CHANNELS;
    let mut acoustic_channel = mouse_brain::acoustic::AcousticChannelMode::Auto;
    let mut acoustic_gain_pct: Option<u8> = None;
    let mut acoustic_discard_ms: u64 = DEFAULT_ACOUSTIC_DISCARD_MS;
    let mut power_log: Option<PathBuf> = None;
    let mut power_state: Option<PathBuf> = None;
    let mut critical_shutdown_secs: u64 = 0;
    let mut charge_alert_soc_pct: Option<f64> = Some(moused::power::DEFAULT_CHARGE_ALERT_SOC_PCT);
    let mut idle_standby_secs: u64 = 0;
    let mut usb_power_control = true;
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
                "--teleop" => {
                    let v = val()?;
                    if v == "none" {
                        teleop = None;
                    } else {
                        teleop = Some(v.to_owned());
                        daemon_mode = true;
                    }
                }
                "--lidar" => lidar = val()?.to_owned(),
                "--sensor-rig" => {
                    if rig.is_some() {
                        return Err("pass --sensor-rig exactly once".into());
                    }
                    rig = Some(
                        mouse_sim::rig::SensorRig::named(val()?)
                            .ok_or("--sensor-rig requires original or centered")?,
                    );
                }
                "--uart" => uart = val()?.to_owned(),
                "--tof" => {
                    let arg = val()?;
                    tof = (arg != "none").then(|| arg.to_owned());
                }
                "--rear-tof" => {
                    let arg = val()?;
                    rear_tof = (arg != "none").then(|| arg.to_owned());
                }
                "--console" => {
                    let arg = val()?;
                    if arg == "none" {
                        console = None;
                    } else {
                        console = Some(arg.to_owned());
                    }
                }
                "--depth-profile" => {
                    if depth_profile_path.is_some() {
                        return Err("pass --depth-profile exactly once".into());
                    }
                    depth_profile_path = Some(PathBuf::from(val()?));
                }
                "--rear-depth-profile" => {
                    if rear_depth_profile_path.is_some() {
                        return Err("pass --rear-depth-profile exactly once".into());
                    }
                    rear_depth_profile_path = Some(PathBuf::from(val()?));
                }
                "--terrain-calibration" => calibration = Some(val()?.to_owned()),
                "--imu-flight" => {
                    let mut path = || {
                        let arg = val()?;
                        if arg.starts_with("--") {
                            return Err("--imu-flight requires STUDY and DIR".to_owned());
                        }
                        Ok(PathBuf::from(arg))
                    };
                    imu_flight = Some(ImuFlightConfig {
                        study: path()?,
                        directory: path()?,
                    });
                }
                "--camera-mount" => {
                    if camera_mount.is_some() {
                        return Err("pass --camera-mount exactly once".into());
                    }
                    camera_mount = Some(match val()? {
                        "fixed" => mouse_sim::rig::CameraMount::Fixed,
                        "pan-tilt" => mouse_sim::rig::CameraMount::PanTilt,
                        _ => return Err("--camera-mount requires fixed or pan-tilt".into()),
                    });
                }
                "--camera-profile" => {
                    if camera_profile_path.is_some() {
                        return Err("pass --camera-profile exactly once".into());
                    }
                    camera_profile_path = Some(PathBuf::from(val()?));
                }
                "--camera" => camera = val()?.to_owned(),
                "--acoustic-device" => {
                    let dev = val()?;
                    if dev == "none" {
                        acoustic_device = None;
                    } else {
                        acoustic_device = Some(dev.to_owned());
                    }
                }
                "--acoustic-rate" => {
                    acoustic_rate_hz = val()?
                        .parse::<u32>()
                        .ok()
                        .filter(|&r| (8_000..=96_000).contains(&r))
                        .ok_or("--acoustic-rate requires an integer in 8000..=96000")?;
                }
                "--acoustic-channels" => {
                    acoustic_channels = val()?
                        .parse::<u16>()
                        .ok()
                        .filter(|&c| c == 1 || c == 2)
                        .ok_or("--acoustic-channels requires 1 or 2")?;
                }
                "--acoustic-channel" => {
                    let raw = val()?;
                    acoustic_channel = mouse_brain::acoustic::AcousticChannelMode::parse(raw)
                        .ok_or("--acoustic-channel requires one of: auto, left, right, mix")?;
                }
                "--acoustic-gain-pct" => {
                    acoustic_gain_pct = Some(
                        val()?
                            .parse::<u8>()
                            .ok()
                            .filter(|&g| g <= 100)
                            .ok_or("--acoustic-gain-pct requires an integer in 0..=100")?,
                    );
                }
                "--acoustic-discard-ms" => {
                    acoustic_discard_ms = val()?
                        .parse::<u64>()
                        .map_err(|_| "--acoustic-discard-ms requires a non-negative integer")?;
                }
                "--power-log" => power_log = Some(PathBuf::from(val()?)),
                "--power-state" => power_state = Some(PathBuf::from(val()?)),
                "--critical-shutdown-secs" => {
                    critical_shutdown_secs = val()?
                        .parse::<u64>()
                        .map_err(|_| "--critical-shutdown-secs requires a non-negative integer")?;
                }
                "--charge-alert-soc-pct" => {
                    let raw = val()?.parse::<u64>().map_err(
                        |_| "--charge-alert-soc-pct requires 0 or an integer in 50..=100",
                    )?;
                    charge_alert_soc_pct = if raw == 0 {
                        None
                    } else if (50..=100).contains(&raw) {
                        Some(raw as f64)
                    } else {
                        return Err(
                            "--charge-alert-soc-pct must be 0 (disable) or in 50..=100".to_owned()
                        );
                    };
                }
                "--idle-standby-secs" => {
                    idle_standby_secs = val()?
                        .parse::<u64>()
                        .map_err(|_| "--idle-standby-secs requires a non-negative integer")?;
                }
                "--usb-power-control" => {
                    usb_power_control = match val()? {
                        "auto" => true,
                        "none" => false,
                        _ => {
                            return Err(
                                "--usb-power-control requires one of: auto, none".to_owned()
                            );
                        }
                    };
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
        // Live motion must never inherit the legacy geometry from an untagged capture.
        if replay.is_none() && enable_motion && rig.is_none() {
            return Err(
                "--enable-motion requires an explicit --sensor-rig original or centered".into(),
            );
        }
        if let Some(expected) = std::env::var_os("MOUSE_EXPECTED_SENSOR_RIG") {
            let expected = expected
                .to_str()
                .and_then(mouse_sim::rig::SensorRig::named)
                .ok_or("invalid MOUSE_EXPECTED_SENSOR_RIG")?;
            if rig != Some(expected) {
                return Err("--sensor-rig disagrees with MOUSE_EXPECTED_SENSOR_RIG, check service overrides".into());
            }
        }
        if acoustic_device.is_some() {
            if stdio || max_clients.is_some() {
                return Err(
                    "--acoustic-device requires persistent --daemon mode (not supported with --stdio or --max-clients)"
                        .to_owned(),
                );
            }
            daemon_mode = true;
        }
        if console.is_some() {
            if stdio || max_clients.is_some() {
                return Err(
                    "--console requires persistent --daemon mode (not supported with --stdio or --max-clients)"
                        .to_owned(),
                );
            }
            daemon_mode = true;
        }
        Ok(())
    })();

    if let Err(err) = parse_res {
        eprintln!("{err}\n\n{HELP}");
        return ExitCode::from(2);
    }

    if rig.is_some() && (!daemon_mode || stdio || max_clients.is_some()) {
        eprintln!("--sensor-rig requires daemon mode");
        return ExitCode::from(2);
    }
    if imu_flight.is_some()
        && (!daemon_mode || stdio || replay.is_some() || max_clients.is_some() || uart == "none")
    {
        eprintln!("--imu-flight requires a live daemon with UART telemetry");
        return ExitCode::from(2);
    }
    if ((tof.is_some() || rear_tof.is_some()) && (!daemon_mode || replay.is_some()))
        || (depth_profile_path.is_some() && tof.is_none())
        || (rear_depth_profile_path.is_some() && rear_tof.is_none())
        || (calibration.is_some() && tof.is_none() && rear_tof.is_none())
    {
        eprintln!(
            "--tof/--rear-tof require a live daemon, --depth-profile requires --tof, --rear-depth-profile requires --rear-tof, and --terrain-calibration requires a ToF reader"
        );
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
        let acoustic = match acoustic_device {
            Some(dev) => {
                let acfg = AcousticConfig {
                    device: dev,
                    sample_rate_hz: acoustic_rate_hz,
                    channels: acoustic_channels,
                    window_samples: DEFAULT_ACOUSTIC_WINDOW,
                    channel_mode: acoustic_channel,
                    gain_pct: acoustic_gain_pct,
                    discard_initial_ms: acoustic_discard_ms,
                };
                if let Err(e) = acfg.validate() {
                    eprintln!("invalid acoustic configuration: {e}");
                    return ExitCode::from(2);
                }
                Some(acfg)
            }
            None => None,
        };
        let camera_profile = match camera_profile_path {
            Some(path) => match moused::daemon::CameraProfile::load(&path) {
                Ok(p) => Some(p),
                Err(e) => {
                    eprintln!("invalid --camera-profile: {e}");
                    return ExitCode::from(2);
                }
            },
            None => None,
        };
        let depth_profile = match depth_profile_path {
            Some(path) => match moused::daemon::DepthProfile::load(&path) {
                Ok(p) => Some(p),
                Err(e) => {
                    eprintln!("invalid --depth-profile: {e}");
                    return ExitCode::from(2);
                }
            },
            None => None,
        };
        let rear_depth_profile = match rear_depth_profile_path {
            Some(path) => match moused::daemon::DepthProfile::load_rear(&path) {
                Ok(p) => Some(p),
                Err(e) => {
                    eprintln!("invalid --rear-depth-profile: {e}");
                    return ExitCode::from(2);
                }
            },
            None => None,
        };
        let cfg = DaemonConfig {
            listen_addr: listen,
            http_addr: http,
            teleop_addr: teleop,
            lidar_dev: lidar,
            rig: rig.unwrap_or_default(),
            camera_mount,
            camera_profile,
            depth_profile,
            rear_depth_profile,
            uart_dev: (uart != "none").then_some(uart),
            tof_dev: tof,
            rear_tof_dev: rear_tof,
            console_dev: console,
            terrain_alignment,
            imu_flight,
            camera_dev: (camera != "none").then_some(camera),
            power_log,
            power_state,
            chat_log,
            replay_bytes,
            status_interval_secs,
            critical_shutdown_secs,
            charge_alert_soc_pct,
            idle_standby_secs,
            usb_power_control,
            usb_port_disable_paths: None,
            tether_gpio_file,
            tether_gpio_active_low,
            enable_motion,
            effectiveness_policy,
            acoustic,
            acoustic_replay_pcm: None,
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
