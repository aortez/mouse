use std::path::PathBuf;
use std::process::ExitCode;

use eframe::egui;
use mouse_desktop::{
    app::{DesktopConfig, MouseApp, ViewportMode, WorkbenchMode},
    log::Logger,
    timeline::RecordingInput,
};
use mouse_sim::{
    occupancy::{DEFAULT_CELL_M, Mount, Pose},
    patrol::RoomLayout,
    runtime::NavControllerKind,
};

const HELP: &str = "Usage: mouse-desktop [OPTIONS]

Native desktop workbench for inspecting Mouse's evolving 2D occupancy belief.

Options:
  --mode patrol|playground|live|motion-lab
                                 Initial workbench mode (default: patrol)
  --view map|fpv|split           Initial Playground/Live viewport layout (default: map)
  --layout two-boxes|two-rooms|l-corridor|slalom|crossroads|test-lane
                                 Playground room layout (default: two-boxes)
  --controller scripted|learned  Playground nav controller (default: scripted)
  --connect HOST:PORT|ssh://HOST Connect directly to a live or replay moused stream
  --chat-profile NAME            Managed Playtime profile for docked Operator Chat (env: MOUSE_CHAT_PROFILE)
  --chat-endpoint URL            Direct verified inference endpoint URL (env: MOUSE_CHAT_ENDPOINT)
  --chat-model-lock FILE         Reviewed model lock file for --chat-endpoint (env: MOUSE_CHAT_MODEL_LOCK)
  --chat-launcher PATH           Path to Playtime run-strata.py launcher (env: MOUSE_CHAT_LAUNCHER)
  --chat-bin PATH                Path to playtime-chat binary (env: PLAYTIME_CHAT_BIN)
  --chat-state-dir DIR           Private Operator Chat session directory (default: ~/.local/state/playtime-chat-ui)
  --chat-demo                    Start the docked Operator Chat drawer in offline demo mode
  --chat-open                    Open the docked Operator Chat drawer on startup (still lazy)
  --session FILE.ndjson          Replay a saved first-class live session recording
  --station [LABEL=]FILE[@X,Y,D] Append a raw LD19 capture at chassis pose (m, m, clockwise deg)
  --trace FILE.json              Open one or more step_guard.py recordings in Motion Lab
  --step N                       Start at 1-based scan step N
  --autoplay                     Begin timeline playback immediately
  --cell-cm N                    Grid cell size in cm (default: 5)
  --extent-m N                   Half-extent of square grid in metres
  --forward-deg N                Raw sensor forward angle in [0, 360) (default: 270)
  --offset-cm N                  Forward scanner offset from turning centre in cm (default: 5.8)
  --mask START-END|none          Rear chassis occlusion mask in raw degrees (default: 66-148)
  --log-dir DIR                  Directory for persistent JSONL logs (default: work/desktop-logs)
  --layout-file FILE.json        Path to persist inspector card layout (default: ~/.config/mouse/desktop_layout.json)
  --control-socket PATH          Bind local Unix UI Control API socket (env: MOUSE_DESKTOP_CONTROL_SOCKET,
                                 default: ~/.local/state/mouse-desktop/control.sock)
  --no-control-socket            Disable the local Unix UI Control API socket
  --arena-cam-bin PATH           Path override for the local mouse-arena helper (env: MOUSE_ARENA_BIN)
  --no-arena-cam                 Start with the integrated overhead Arena Camera paused
  --screenshot FILE.png          Render the configured frame to a PNG and exit
  --size WxH                     Initial window dimensions in pixels (default: 1280x820)
  -h, --help                     Print this help message

Subcommands:
  trials [--navigation [--stress]] [--json]  Run D03 trials headlessly
  ctl [OPTIONS] <COMMAND>        Inspect or drive a running mouse-desktop window (run `mouse-desktop ctl --help`)";

fn parse_station(spec: &str) -> Result<RecordingInput, String> {
    if spec.is_empty() {
        return Err("--station requires [LABEL=]FILE[@X,Y,DEG]".into());
    }
    let (label, rest) = match spec.split_once('=') {
        Some((l, r)) if !l.is_empty() && !r.is_empty() => (l.to_owned(), r),
        _ => (String::new(), spec),
    };
    let (path, pose) = if let Some((p, coords)) = rest.rsplit_once('@') {
        if p.is_empty() {
            return Err(format!("missing file path in --station {spec}"));
        }
        let nums: Option<Vec<f64>> = coords
            .split(',')
            .map(|s| s.parse::<f64>().ok().filter(|v| v.is_finite()))
            .collect();
        let Some(nums) = nums.filter(|v| v.len() == 3) else {
            return Err(format!("--station {spec} must end with @X,Y,DEG"));
        };
        (
            p.to_owned(),
            Pose {
                x_m: nums[0],
                y_m: nums[1],
                heading_deg: nums[2],
            },
        )
    } else {
        (rest.to_owned(), Pose::default())
    };
    Ok(RecordingInput { label, path, pose })
}

fn parse_mask(spec: &str) -> Result<Vec<(f64, f64)>, String> {
    if spec == "none" {
        return Ok(Vec::new());
    }
    let Some((a, b)) = spec.split_once('-') else {
        return Err("--mask requires START-END or 'none'".into());
    };
    let start = a
        .parse::<f64>()
        .ok()
        .filter(|v| (0.0..360.0).contains(v))
        .ok_or("--mask START must be in [0, 360)")?;
    let end = b
        .parse::<f64>()
        .ok()
        .filter(|v| (0.0..=360.0).contains(v))
        .ok_or("--mask END must be in [0, 360]")?;
    Ok(vec![(start, end)])
}

fn parse_size(spec: &str) -> Result<[f32; 2], String> {
    let Some((w, h)) = spec.split_once('x') else {
        return Err("--size requires WxH such as 1280x820".into());
    };
    let width = w
        .parse::<f32>()
        .ok()
        .filter(|v| (400.0..=4096.0).contains(v))
        .ok_or("--size width must be 400..=4096")?;
    let height = h
        .parse::<f32>()
        .ok()
        .filter(|v| (300.0..=4096.0).contains(v))
        .ok_or("--size height must be 300..=4096")?;
    Ok([width, height])
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.first().map(String::as_str) == Some("trials") {
        return mouse_desktop::run_trials(&args[1..]);
    }
    if args.first().map(String::as_str) == Some("ctl") {
        return mouse_desktop::control::run_ctl(&args[1..]);
    }
    if args.iter().any(|a| a == "--help" || a == "-h") {
        println!("{HELP}");
        return ExitCode::SUCCESS;
    }

    let mut config = DesktopConfig {
        cell_m: DEFAULT_CELL_M,
        mount: Mount::mouse(),
        ..DesktopConfig::default()
    };
    config.chat.profile = std::env::var("MOUSE_CHAT_PROFILE")
        .ok()
        .filter(|v| !v.trim().is_empty());
    config.chat.endpoint = std::env::var("MOUSE_CHAT_ENDPOINT")
        .ok()
        .filter(|v| !v.trim().is_empty());
    config.chat.model_lock = std::env::var_os("MOUSE_CHAT_MODEL_LOCK")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from);
    config.chat.launcher = std::env::var_os("MOUSE_CHAT_LAUNCHER")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from);
    config.chat.playtime_chat_bin = std::env::var_os("PLAYTIME_CHAT_BIN")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from);
    let mut log_dir = PathBuf::from("work/desktop-logs");
    let mut explicit_layout_path: Option<PathBuf> = None;
    let mut explicit_control_socket: Option<PathBuf> = None;
    let mut disable_control_socket = false;
    let mut disable_arena_cam = false;
    let mut size = [1280.0_f32, 820.0_f32];

    let mut iter = args.iter().map(String::as_str);
    let parse_res: Result<(), String> = (|| {
        while let Some(flag) = iter.next() {
            let mut val = || {
                iter.next()
                    .filter(|v| !v.is_empty())
                    .ok_or_else(|| format!("{flag} requires a value"))
            };
            match flag {
                "--autoplay" => config.autoplay = true,
                "--mode" => {
                    config.mode = match val()? {
                        "patrol" => WorkbenchMode::Patrol,
                        "playground" => WorkbenchMode::Playground,
                        "live" => WorkbenchMode::Live,
                        "motion-lab" => WorkbenchMode::MotionLab,
                        other => return Err(format!("unknown --mode {other}")),
                    };
                }
                "--view" => {
                    let spec = val()?;
                    config.viewport_mode = ViewportMode::parse(spec).ok_or_else(|| {
                        format!("unknown --view {spec} (expected map, fpv, or split)")
                    })?;
                }
                "--layout" => {
                    let spec = val()?;
                    config.layout = RoomLayout::parse(spec).ok_or_else(|| {
                        format!(
                            "unknown --layout {spec} (expected two-boxes, two-rooms, l-corridor, slalom, crossroads, or test-lane)"
                        )
                    })?;
                }
                "--controller" => {
                    config.controller = match val()? {
                        "scripted" => NavControllerKind::Scripted,
                        "learned" => NavControllerKind::Learned,
                        other => {
                            return Err(format!(
                                "unknown --controller {other} (expected scripted or learned)"
                            ));
                        }
                    };
                }
                "--connect" => config.connect_target = Some(val()?.to_owned()),
                "--chat-profile" => config.chat.profile = Some(val()?.to_owned()),
                "--chat-endpoint" => config.chat.endpoint = Some(val()?.to_owned()),
                "--chat-model-lock" => config.chat.model_lock = Some(PathBuf::from(val()?)),
                "--chat-launcher" => config.chat.launcher = Some(PathBuf::from(val()?)),
                "--chat-bin" => config.chat.playtime_chat_bin = Some(PathBuf::from(val()?)),
                "--chat-state-dir" => config.chat.state_dir = Some(PathBuf::from(val()?)),
                "--chat-demo" => config.chat.demo = true,
                "--chat-open" => config.chat.open_on_start = true,
                "--session" => config.session_path = Some(PathBuf::from(val()?)),
                "--station" => config.recordings.push(parse_station(val()?)?),
                "--trace" => config.trace_paths.push(PathBuf::from(val()?)),
                "--step" => {
                    let s = val()?
                        .parse::<usize>()
                        .ok()
                        .filter(|&n| n >= 1)
                        .ok_or("--step requires an integer >= 1")?;
                    config.initial_step = Some(s);
                }
                "--cell-cm" => {
                    let cm = val()?
                        .parse::<f64>()
                        .ok()
                        .filter(|v| v.is_finite() && (1.0..=100.0).contains(v))
                        .ok_or("--cell-cm requires 1..=100")?;
                    config.cell_m = cm / 100.0;
                }
                "--extent-m" => {
                    let m = val()?
                        .parse::<f64>()
                        .ok()
                        .filter(|v| v.is_finite() && (0.5..=25.0).contains(v))
                        .ok_or("--extent-m requires 0.5..=25")?;
                    config.extent_m = Some(m);
                }
                "--forward-deg" => {
                    config.mount.forward_deg = val()?
                        .parse::<f64>()
                        .ok()
                        .filter(|v| (0.0..360.0).contains(v))
                        .ok_or("--forward-deg requires [0, 360)")?;
                }
                "--offset-cm" => {
                    let cm = val()?
                        .parse::<f64>()
                        .ok()
                        .filter(|v| v.is_finite() && (-50.0..=50.0).contains(v))
                        .ok_or("--offset-cm requires [-50, 50]")?;
                    config.mount.forward_offset_m = cm / 100.0;
                }
                "--mask" => config.mount.masked_raw_deg = parse_mask(val()?)?,
                "--log-dir" => log_dir = PathBuf::from(val()?),
                "--layout-file" => explicit_layout_path = Some(PathBuf::from(val()?)),
                "--control-socket" => explicit_control_socket = Some(PathBuf::from(val()?)),
                "--no-control-socket" => disable_control_socket = true,
                "--arena-cam-bin" => config.arena_cam.bin_override = Some(PathBuf::from(val()?)),
                "--no-arena-cam" => disable_arena_cam = true,
                "--screenshot" => config.screenshot_path = Some(PathBuf::from(val()?)),
                "--size" => size = parse_size(val()?)?,
                other => return Err(format!("unknown option {other}")),
            }
        }
        Ok(())
    })();

    if let Err(err) = parse_res {
        eprintln!("{err}\n\n{HELP}");
        return ExitCode::from(2);
    }

    config.arena_cam.autostart = !disable_arena_cam && config.screenshot_path.is_none();

    config.layout_path = if let Some(path) = explicit_layout_path {
        Some(path)
    } else if config.screenshot_path.is_some() {
        None
    } else {
        mouse_desktop::inspector::InspectorLayout::default_config_path()
    };

    if !disable_control_socket {
        if let Some(path) = explicit_control_socket {
            config.control_socket = Some(path);
            config.control_socket_required = true;
        } else if config.screenshot_path.is_none() {
            config.control_socket = mouse_desktop::control::default_control_socket_path();
            config.control_socket_required =
                std::env::var_os("MOUSE_DESKTOP_CONTROL_SOCKET").is_some_and(|v| !v.is_empty());
        }
    }

    match Logger::open(&log_dir) {
        Ok(logger) => config.logger = logger,
        Err(err) => {
            eprintln!("cannot open log directory {}: {err}", log_dir.display());
            return ExitCode::from(2);
        }
    }

    let app = match MouseApp::new(config) {
        Ok(app) => app,
        Err(err) => {
            eprintln!("{err}");
            return ExitCode::from(2);
        }
    };

    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("Mouse · World Belief Workbench")
            .with_inner_size(size)
            .with_min_inner_size([860.0, 560.0]),
        ..eframe::NativeOptions::default()
    };

    if let Err(err) = eframe::run_native(
        "Mouse · World Belief Workbench",
        options,
        Box::new(|cc| {
            app.set_egui_ctx(cc.egui_ctx.clone());
            Ok(Box::new(app))
        }),
    ) {
        eprintln!("desktop runtime error: {err}");
        return ExitCode::from(1);
    }
    ExitCode::SUCCESS
}
