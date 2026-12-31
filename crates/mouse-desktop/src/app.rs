//! Native egui workbench for inspecting Mouse's evolving 2D world representation.

use std::path::PathBuf;
use std::sync::mpsc;
use std::time::{Duration, Instant};

/// Minimum interval between automatic frontier/viewpoint recomputations in Live mode.
const LIVE_CANDIDATES_MIN_INTERVAL: Duration = Duration::from_secs(1);

use eframe::egui::{
    self, Align, Align2, Color32, ColorImage, Context, CornerRadius, FontId, Key, Layout, Margin,
    Painter, Pos2, Rect, RichText, Sense, Stroke, StrokeKind, TextureHandle, TextureOptions, Ui,
    Vec2, pos2, vec2,
};
use mouse_sim::{
    comparison::bearing_deg,
    frontier::{CandidateView, ExplorePolicy, recommend_views},
    ld19::Sample,
    mission::{Action as MissionAction, Phase as MissionPhase},
    occupancy::{CellState, DEFAULT_CELL_M, Mount, OccupancyGrid, Pose, RayKind},
    patrol::{ROVER_RADIUS_M, RoomLayout, SCAN_DT_S, TRACK_WIDTH_M},
    polar::PolarObservation,
    rig::SensorRig,
    runtime::{
        ExperimentRuntime, GoalOutcome, NavControllerKind, RuntimeCheckpoint, RuntimeCommand,
        RuntimeConfig,
    },
    scan_match::SearchWindow,
};
use moused::session::SessionRecord;
use moused::teleop::{
    ClutchMode, ClutchRole, CockpitCommand, CockpitConfig, CockpitInput, CockpitMapper,
    GamepadDriveLayout, GamepadMonitor, GamepadSnapshot, Gear, apply_gimbal_deltas,
};
use serde_json::{Value, json};

use crate::chat_dock::{self, ChatDock, ChatDockConfig, ChatMapPin};
use crate::control::{BindError, ControlServer};
use crate::depth_view;
use crate::fpv::{
    self, FpvCameraGeometry, FpvOverlayState, LiveFpvSource, SensorCameraView, SensorFusionPoint,
    SensorLandmark, SensorTofView, SensorWorldScene,
};
use crate::inspection::{Explanation, Inspection, Layers, Optics, Orbit};
pub use crate::inspector::{InspectorCard, InspectorColumn, InspectorLayout};
use crate::live::{LiveRoverState, LiveStatus, TerrainCellKind, next_step_spec_for_candidate};
use crate::log::Logger;
use crate::motion_lab::MotionLabState;
use crate::rover;
use crate::timeline::{RecordingInput, TimelinePlayer};
use crate::views::{draw_candidates_on_map, render_candidates_panel, render_polar_ring};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WorkbenchMode {
    Patrol,
    Playground,
    Recorded,
    Live,
    MotionLab,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ViewportMode {
    Map,
    Fpv,
    Split,
}

impl ViewportMode {
    pub const ALL: [Self; 3] = [Self::Map, Self::Split, Self::Fpv];

    pub const fn label(self) -> &'static str {
        match self {
            Self::Map => "2D Map",
            Self::Split => "Split",
            Self::Fpv => "FPV",
        }
    }

    pub const fn next(self) -> Self {
        match self {
            Self::Map => Self::Split,
            Self::Split => Self::Fpv,
            Self::Fpv => Self::Map,
        }
    }

    pub fn parse(spec: &str) -> Option<Self> {
        match spec {
            "map" => Some(Self::Map),
            "fpv" => Some(Self::Fpv),
            "split" => Some(Self::Split),
            _ => None,
        }
    }
}

pub struct DesktopConfig {
    pub mode: WorkbenchMode,
    pub viewport_mode: ViewportMode,
    pub layout: RoomLayout,
    pub controller: NavControllerKind,
    pub session_path: Option<PathBuf>,
    pub recordings: Vec<RecordingInput>,
    pub trace_paths: Vec<PathBuf>,
    pub connect_target: Option<String>,
    pub chat: ChatDockConfig,
    pub arena_cam: crate::arena_cam::ArenaCameraConfig,
    pub initial_step: Option<usize>,
    pub autoplay: bool,
    pub cell_m: f64,
    pub extent_m: Option<f64>,
    /// True physical sensor placement/occlusion used only when generating simulated scans.
    pub physical_mount: Mount,
    /// Estimated sensor calibration used when interpreting scans and building belief maps.
    pub mount: Mount,
    pub screenshot_path: Option<PathBuf>,
    /// Optional local Unix-socket path for the live UI Control API (`mouse-desktop ctl`).
    /// Defaults to `None` so headless tests and screenshots stay hermetic.
    pub control_socket: Option<PathBuf>,
    /// When `true`, failing to bind `control_socket` (including already-in-use) aborts startup.
    /// When `false`, an already-active default socket is left untouched and the UI API is skipped.
    pub control_socket_required: bool,
    /// Optional JSON file path used to load and persist inspector card layout.
    /// Defaults to `None` so headless tests and screenshots stay hermetic.
    pub layout_path: Option<PathBuf>,
    pub logger: Logger,
}

impl Default for DesktopConfig {
    fn default() -> Self {
        Self {
            mode: WorkbenchMode::Patrol,
            viewport_mode: ViewportMode::Map,
            layout: RoomLayout::TwoBoxes,
            controller: NavControllerKind::Scripted,
            session_path: None,
            recordings: Vec::new(),
            trace_paths: Vec::new(),
            connect_target: None,
            chat: ChatDockConfig::default(),
            arena_cam: crate::arena_cam::ArenaCameraConfig::default(),
            initial_step: None,
            autoplay: false,
            cell_m: DEFAULT_CELL_M,
            extent_m: None,
            physical_mount: Mount::mouse(),
            mount: Mount::mouse(),
            screenshot_path: None,
            control_socket: None,
            control_socket_required: false,
            layout_path: None,
            logger: Logger::noop(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct HeadlessScreenshotTag;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct ApiScreenshotTag(u64);

struct PendingApiScreenshot {
    id: u64,
    path: PathBuf,
    deadline: Instant,
    reply_tx: mpsc::SyncSender<Value>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct CandidatesKey {
    mode: WorkbenchMode,
    epoch: u32,
    step: usize,
    policy: ExplorePolicy,
    offset_key: i64,
    has_mask: bool,
    pose_x_mm: i64,
    pose_y_mm: i64,
    pose_deg_cdeg: i64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CardAction {
    ToggleFold(InspectorCard),
    MoveUp(InspectorCard),
    MoveDown(InspectorCard),
    MoveColumn(InspectorCard),
}

#[derive(Clone)]
struct InspectorSnapshot {
    pose: Pose,
    phase: String,
    metrics: crate::timeline::StepMetrics,
    cell_m: f64,
    total_cells: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct GridTextureKey {
    mode: WorkbenchMode,
    epoch: u32,
    step: usize,
    cols: usize,
    rows: usize,
    show_frontiers: bool,
    show_changes: bool,
}

#[derive(Clone, Debug)]
struct MapContextPick {
    screen_pos: Pos2,
    desktop_xy: (f64, f64),
    pi_xy: (f64, f64),
    bearing_deg: f64,
    range_m: f64,
    is_live: bool,
    landmark_name: Option<String>,
}

struct PendingArenaMock {
    deadline: Instant,
    reply_tx: mpsc::SyncSender<Value>,
    result_rx: mpsc::Receiver<Result<crate::arena_cam::PreparedMockArenaFrame, String>>,
}

enum ArenaMockRequest {
    Clear,
    File(PathBuf),
    Rgb {
        width: u32,
        height: u32,
        rgb: [u8; 3],
    },
}

fn parse_arena_mock_request(req: &Value) -> Result<ArenaMockRequest, String> {
    if let Some(clear_val) = req.get("clear") {
        let Some(clear) = clear_val.as_bool() else {
            return Err("arena.set_mock_frame 'clear' must be a boolean".to_owned());
        };
        if clear {
            if req.get("path").is_some()
                || req.get("width").is_some()
                || req.get("height").is_some()
                || req.get("rgb").is_some()
            {
                return Err(
                    "arena.set_mock_frame cannot combine 'clear: true' with frame parameters"
                        .to_owned(),
                );
            }
            return Ok(ArenaMockRequest::Clear);
        }
    }
    if let Some(path_val) = req.get("path") {
        let Some(path_str) = path_val.as_str().map(str::trim).filter(|s| !s.is_empty()) else {
            return Err("arena.set_mock_frame 'path' must be a non-empty string".to_owned());
        };
        if req.get("width").is_some() || req.get("height").is_some() || req.get("rgb").is_some() {
            return Err(
                "arena.set_mock_frame cannot combine 'path' with width/height/rgb".to_owned(),
            );
        }
        return Ok(ArenaMockRequest::File(PathBuf::from(path_str)));
    }
    let width = match req.get("width") {
        None => 640u32,
        Some(v) => {
            let n = v
                .as_u64()
                .filter(|&n| (16..=1920).contains(&n))
                .ok_or_else(|| {
                    "arena.set_mock_frame 'width' must be an integer 16..=1920".to_owned()
                })?;
            n as u32
        }
    };
    let height = match req.get("height") {
        None => 360u32,
        Some(v) => {
            let n = v
                .as_u64()
                .filter(|&n| (16..=1080).contains(&n))
                .ok_or_else(|| {
                    "arena.set_mock_frame 'height' must be an integer 16..=1080".to_owned()
                })?;
            n as u32
        }
    };
    let rgb = match req.get("rgb") {
        None => [36, 72, 92],
        Some(v) => {
            let arr = v.as_array().filter(|a| a.len() == 3).ok_or_else(|| {
                "arena.set_mock_frame 'rgb' must be a 3-element array [r, g, b]".to_owned()
            })?;
            let r = arr[0]
                .as_u64()
                .filter(|&n| n <= 255)
                .ok_or_else(|| "rgb values must be integers 0..=255".to_owned())?
                as u8;
            let g = arr[1]
                .as_u64()
                .filter(|&n| n <= 255)
                .ok_or_else(|| "rgb values must be integers 0..=255".to_owned())?
                as u8;
            let b = arr[2]
                .as_u64()
                .filter(|&n| n <= 255)
                .ok_or_else(|| "rgb values must be integers 0..=255".to_owned())?
                as u8;
            [r, g, b]
        }
    };
    Ok(ArenaMockRequest::Rgb { width, height, rgb })
}

pub struct MouseApp {
    mode: WorkbenchMode,
    viewport_mode: ViewportMode,
    live_fpv_source: LiveFpvSource,
    sensor_camera_view: SensorCameraView,
    layers: Layers,
    orbit: Orbit,
    orbit_started: bool,
    depth_cache: depth_view::Cache,
    time_machine: crate::time_machine::TimeMachine,
    bench: crate::depth_bench::Bench,
    last_stop: Option<(WorkbenchMode, Instant, Explanation)>,
    soft_limit: Option<(Pose, mouse_sim::polar::PolarBin, f64)>,
    zen_cockpit: bool,
    os_fullscreen: bool,
    mount: Mount,
    saved_mask: Vec<(f64, f64)>,
    patrol: TimelinePlayer,
    recorded: Option<TimelinePlayer>,
    runtime: ExperimentRuntime,
    saved_checkpoint: Option<(RuntimeCheckpoint, depth_view::Cache)>,
    dragging_box: bool,
    click_drive: bool,
    drive_arcs: bool,
    exploration: crate::missions::Options,
    compare_poses: bool,
    retry_goal: Option<[f64; 2]>,
    live: LiveRoverState,
    poweroff_confirm_until: Option<Instant>,
    motion_lab: MotionLabState,

    playing: bool,
    speed: f64,
    play_accum_s: f64,

    show_frontiers: bool,
    show_candidates: bool,
    show_changes: bool,
    show_rays: bool,
    show_hits: bool,
    show_mask_wedge: bool,
    show_truth: bool,
    show_trail: bool,
    show_landmarks: bool,
    show_fusion: bool,

    inspector_layout: InspectorLayout,
    layout_path: Option<PathBuf>,
    chat_dock: ChatDock,
    map_context_pick: Option<MapContextPick>,

    policy: ExplorePolicy,
    selected_candidate: usize,
    cached_candidates: Vec<CandidateView>,
    candidates_key: Option<CandidatesKey>,
    last_candidates_refresh: Option<Instant>,

    zoom: f32,
    pan_px: Vec2,
    texture: Option<TextureHandle>,
    texture_key: Option<GridTextureKey>,
    live_camera_texture: Option<TextureHandle>,
    live_camera_texture_gen: u64,
    live_camera_texture_rot: u16,
    arena_cam: crate::arena_cam::ArenaCameraController,
    arena_camera_texture: Option<TextureHandle>,
    arena_camera_texture_gen: u64,
    pending_arena_mock: Option<PendingArenaMock>,
    display_textures: crate::displays::DisplayMirrorTextures,
    theme_applied: bool,

    screenshot_path: Option<PathBuf>,
    screenshot_requested: bool,
    control_server: Option<ControlServer>,
    pending_api_screenshot: Option<PendingApiScreenshot>,
    next_api_screenshot_id: u64,
    last_control_pass_nr: Option<u64>,
    suppress_live_drive_pass: Option<u64>,
    rendered_frames: u32,
    logger: Logger,

    gamepad: Option<GamepadMonitor>,
    gamepad_enabled: bool,
    gamepad_layout: GamepadDriveLayout,
    analog_clutch_on_rstick: bool,
    cockpit_gear: Gear,
    cockpit_clutch_mode: ClutchMode,
    cockpit_input: CockpitInput,
    cockpit_cmd: CockpitCommand,
    gamepad_snapshot: GamepadSnapshot,
    gamepad_prev_edges: [u64; 7],
    gamepad_was_driving: bool,
    last_gimbal_stick_tx: Option<Instant>,
    playground_reflex_scale: f64,
    playground_fwd_clearance_m: Option<f64>,
    sim_gimbal_pan_deg: f32,
    sim_gimbal_tilt_deg: f32,
}

impl MouseApp {
    pub fn new(config: DesktopConfig) -> Result<Self, String> {
        let sim_extent = config.extent_m.unwrap_or(2.0);
        let rec_extent = config.extent_m.unwrap_or(3.5);
        if !(rec_extent.is_finite()
            && config.cell_m.is_finite()
            && config.cell_m >= 0.01
            && rec_extent > 0.0
            && 2.0 * rec_extent / config.cell_m <= 1024.0)
        {
            return Err(
                "live map requires positive dimensions and at most 1024 cells per side".into(),
            );
        }
        let mut patrol = TimelinePlayer::simulated(
            &config.physical_mount,
            &config.mount,
            sim_extent,
            config.cell_m,
        );
        let mut recorded = if let Some(session_path) = &config.session_path {
            let session = SessionRecord::load(session_path)?;
            Some(TimelinePlayer::from_session(&session)?)
        } else if config.recordings.is_empty() {
            None
        } else {
            Some(TimelinePlayer::from_recordings(
                &config.recordings,
                &config.mount,
                rec_extent,
                config.cell_m,
            )?)
        };

        let motion_lab = MotionLabState::new(&config.trace_paths)?;
        let auto_connect = config.connect_target.is_some();
        let mut live = LiveRoverState::new(rec_extent, config.cell_m, config.connect_target);
        if auto_connect {
            live.connect();
        }

        let mode = if auto_connect {
            WorkbenchMode::Live
        } else if !config.trace_paths.is_empty() {
            WorkbenchMode::MotionLab
        } else if recorded.is_some() {
            WorkbenchMode::Recorded
        } else {
            config.mode
        };

        if let Some(step) = config.initial_step {
            if let Some(rec) = &mut recorded {
                rec.seek(step, &config.mount);
            } else {
                patrol.seek(step, &config.mount);
            }
        }

        let saved_mask = if config.mount.masked_raw_deg.is_empty() {
            vec![(66.0, 148.0)]
        } else {
            config.mount.masked_raw_deg.clone()
        };
        // Untagged captures and the scripted patrol retain their original rig.
        // Explicit physical/estimated pairs still support miscalibration experiments.
        let (physical_mount, estimated_mount) =
            if config.physical_mount == Mount::mouse() && config.mount == Mount::mouse() {
                let d03 = SensorRig::Centered.lidar();
                (d03.clone(), d03)
            } else {
                (config.physical_mount, config.mount.clone())
            };
        let runtime = ExperimentRuntime::new(RuntimeConfig {
            simulate_depth: true,
            physical_mount,
            estimated_mount,
            extent_m: sim_extent,
            cell_m: config.cell_m,
            controller: config.controller,
            ..RuntimeConfig::for_layout(config.layout)
        });

        config.logger.record(
            "startup",
            json!({
                "mode": format!("{mode:?}"),
                "recordings": config.recordings.len(),
                "cell_m": config.cell_m,
                "initial_step": config.initial_step,
            }),
        );

        let control_server = match config.control_socket {
            Some(path) => match ControlServer::bind(path) {
                Ok(server) => {
                    config.logger.record(
                        "control_socket_ready",
                        json!({"path": server.path().display().to_string()}),
                    );
                    Some(server)
                }
                Err(BindError::AlreadyInUse(path)) if !config.control_socket_required => {
                    eprintln!(
                        "mouse-desktop: control socket {} is already in use; disabling control API for this instance",
                        path.display()
                    );
                    config.logger.record(
                        "control_socket_skipped_in_use",
                        json!({"path": path.display().to_string()}),
                    );
                    None
                }
                Err(err) => return Err(err.to_string()),
            },
            None => None,
        };

        let inspector_layout = config
            .layout_path
            .as_deref()
            .and_then(InspectorLayout::load_from_file)
            .unwrap_or_default();

        let mut app = Self {
            mode,
            viewport_mode: config.viewport_mode,
            live_fpv_source: LiveFpvSource::Camera,
            sensor_camera_view: SensorCameraView::FirstPerson,
            layers: Layers::default(),
            orbit: Orbit::default(),
            orbit_started: false,
            depth_cache: Default::default(),
            time_machine: Default::default(),
            bench: Default::default(),
            last_stop: None,
            soft_limit: None,
            zen_cockpit: false,
            os_fullscreen: false,
            mount: config.mount,
            saved_mask,
            patrol,
            recorded,
            runtime,
            saved_checkpoint: None,
            dragging_box: false,
            click_drive: false,
            drive_arcs: true,
            exploration: Default::default(),
            compare_poses: false,
            retry_goal: None,
            live,
            poweroff_confirm_until: None,
            motion_lab,
            playing: config.autoplay,
            speed: 1.0,
            play_accum_s: 0.0,
            show_frontiers: true,
            show_candidates: true,
            show_changes: true,
            show_rays: false,
            show_hits: true,
            show_mask_wedge: true,
            show_truth: true,
            show_trail: true,
            show_landmarks: true,
            show_fusion: true,
            inspector_layout,
            layout_path: config.layout_path,
            chat_dock: ChatDock::new(config.chat),
            map_context_pick: None,
            policy: ExplorePolicy::Geometry,
            selected_candidate: 0,
            cached_candidates: Vec::new(),
            candidates_key: None,
            last_candidates_refresh: None,
            zoom: 1.0,
            pan_px: Vec2::ZERO,
            texture: None,
            texture_key: None,
            live_camera_texture: None,
            live_camera_texture_gen: 0,
            live_camera_texture_rot: 0,
            arena_cam: crate::arena_cam::ArenaCameraController::new(config.arena_cam),
            arena_camera_texture: None,
            arena_camera_texture_gen: 0,
            pending_arena_mock: None,
            display_textures: crate::displays::DisplayMirrorTextures::default(),
            theme_applied: false,
            screenshot_path: config.screenshot_path,
            screenshot_requested: false,
            control_server,
            pending_api_screenshot: None,
            next_api_screenshot_id: 1,
            last_control_pass_nr: None,
            suppress_live_drive_pass: None,
            rendered_frames: 0,
            logger: config.logger,
            gamepad: None,
            gamepad_enabled: true,
            gamepad_layout: GamepadDriveLayout::TwinStick,
            analog_clutch_on_rstick: false,
            cockpit_gear: Gear::Gear2,
            cockpit_clutch_mode: ClutchMode::PivotAndFeather,
            cockpit_input: CockpitInput::default(),
            cockpit_cmd: CockpitCommand::default(),
            gamepad_snapshot: GamepadSnapshot::default(),
            gamepad_prev_edges: [0; 7],
            gamepad_was_driving: false,
            last_gimbal_stick_tx: None,
            playground_reflex_scale: 1.0,
            playground_fwd_clearance_m: None,
            sim_gimbal_pan_deg: 0.0,
            sim_gimbal_tilt_deg: 0.0,
        };
        app.refresh_candidates();
        if app.mode == WorkbenchMode::Playground && app.runtime.room().lane.is_some() {
            app.inspect_lane();
        }
        Ok(app)
    }

    /// Register the `egui::Context` with the UI control server so incoming CLI
    /// commands immediately wake an idle window.
    pub fn set_egui_ctx(&self, ctx: Context) {
        if let Some(server) = &self.control_server {
            server.set_egui_ctx(ctx);
        }
    }

    pub fn control_socket_path(&self) -> Option<&std::path::Path> {
        self.control_server.as_ref().map(ControlServer::path)
    }

    pub fn mode(&self) -> WorkbenchMode {
        self.mode
    }

    pub fn viewport_mode(&self) -> ViewportMode {
        self.viewport_mode
    }

    pub fn chat_open(&self) -> bool {
        self.chat_dock.open
    }

    pub fn chat_connected(&self) -> bool {
        self.chat_dock.is_connected()
    }

    pub fn chat_map_pin(&self) -> Option<&ChatMapPin> {
        self.chat_dock.map_pin()
    }

    pub fn chat_pending_prompt(&self) -> Option<&str> {
        self.chat_dock.pending_prompt()
    }

    #[doc(hidden)]
    pub fn apply_chat_event_for_test(&mut self, event: playtime_chat_ui::ChatEvent) {
        self.chat_dock.apply_panel_event(event);
    }

    fn format_map_target_phrase(
        pi_xy: (f64, f64),
        bearing_deg: f64,
        range_m: f64,
        is_live: bool,
    ) -> String {
        let frame = if is_live { "world" } else { "map" };
        format!(
            "{frame} (x_m={:+.2}, y_m={:+.2}) ({range_m:.2} m away, bearing {bearing_deg:+.0}°)",
            pi_xy.0, pi_xy.1
        )
    }

    fn send_map_pick_to_chat(&mut self, ctx: &Context, prompt: String, pin: Option<ChatMapPin>) {
        self.chat_dock.queue_prompt_from_map(prompt, pin);
        self.map_context_pick = None;
        ctx.request_repaint();
    }

    fn draw_power_off_control(&mut self, ui: &mut Ui) {
        if self.live.stage2_http_addr().is_none() {
            self.poweroff_confirm_until = None;
            return;
        }
        let now = Instant::now();
        let armed = match self.poweroff_confirm_until {
            Some(until) if now < until => true,
            Some(_) => {
                self.poweroff_confirm_until = None;
                false
            }
            None => false,
        };
        if armed {
            if let Some(until) = self.poweroff_confirm_until {
                ui.ctx()
                    .request_repaint_after(until.saturating_duration_since(now));
            }
            let confirm_btn = egui::Button::new(
                RichText::new("Confirm Power Off")
                    .small()
                    .strong()
                    .color(Color32::from_rgb(255, 224, 224)),
            )
            .fill(Color32::from_rgb(148, 36, 42))
            .stroke(Stroke::new(1.0_f32, Color32::from_rgb(255, 118, 118)));
            if ui
                .add(confirm_btn)
                .on_hover_text(
                    "Stops motors, displays shutdown notice on OLED, and halts the Pi cleanly (POST /shutdown). Wait ~10s for the Pi LED to turn solid red before flipping the main switch.",
                )
                .clicked()
            {
                self.poweroff_confirm_until = None;
                self.live.shutdown_pi("operator_desktop");
            }
            if ui.small_button("Cancel").clicked() {
                self.poweroff_confirm_until = None;
            }
        } else {
            let off_btn = egui::Button::new(
                RichText::new("Power Off")
                    .small()
                    .color(Color32::from_rgb(245, 162, 156)),
            )
            .fill(Color32::from_rgb(56, 24, 28))
            .stroke(Stroke::new(1.0_f32, Color32::from_rgb(150, 62, 68)));
            if ui
                .add(off_btn)
                .on_hover_text(
                    "Cleanly power down the Raspberry Pi before flipping the main switch (click once to arm confirmation).",
                )
                .clicked()
            {
                self.poweroff_confirm_until = Some(now + Duration::from_secs(10));
            }
        }
    }

    pub fn set_viewport_mode(&mut self, mode: ViewportMode) {
        self.viewport_mode = mode;
    }

    pub fn live_fpv_source(&self) -> LiveFpvSource {
        self.live_fpv_source
    }

    pub fn set_live_fpv_source(&mut self, source: LiveFpvSource) {
        self.live_fpv_source = source;
    }

    pub fn sensor_camera_view(&self) -> SensorCameraView {
        self.sensor_camera_view
    }

    pub fn set_sensor_camera_view(&mut self, view: SensorCameraView) {
        self.sensor_camera_view = view;
        if view == SensorCameraView::Orbit && !self.orbit_started {
            self.orbit_started = true;
            self.layers.lidar = true;
            self.layers.depth = true;
            self.layers.camera = true;
            self.layers.clearance = true;
        }
    }

    fn inspect_lane(&mut self) {
        self.set_sensor_camera_view(SensorCameraView::Orbit);
        self.layers.depth = true;
        self.layers.clearance = true;
        self.layers.camera = false;
        self.show_truth = true;
        self.orbit = Orbit::lane();
    }

    fn reset_virtual_camera(&mut self) {
        if self.sensor_camera_view == SensorCameraView::Orbit {
            self.orbit =
                if self.mode == WorkbenchMode::Playground && self.runtime.room().lane.is_some() {
                    Orbit::lane()
                } else {
                    Orbit::default()
                };
        } else {
            self.sim_gimbal_pan_deg = 0.;
            self.sim_gimbal_tilt_deg = 0.;
        }
    }

    fn turn_virtual_camera(&mut self, pan: f32, tilt: f32) {
        if self.sensor_camera_view == SensorCameraView::Orbit {
            self.orbit.adjust(pan, -tilt, 0.);
        } else {
            (self.sim_gimbal_pan_deg, self.sim_gimbal_tilt_deg) =
                apply_gimbal_deltas(self.sim_gimbal_pan_deg, self.sim_gimbal_tilt_deg, pan, tilt);
        }
    }

    pub fn zen_cockpit(&self) -> bool {
        self.zen_cockpit
    }

    pub fn set_zen_cockpit(&mut self, zen: bool) {
        self.zen_cockpit = zen;
    }

    fn zen_active(&self) -> bool {
        self.zen_cockpit
            && matches!(
                self.mode,
                WorkbenchMode::Playground | WorkbenchMode::Live | WorkbenchMode::Recorded
            )
    }

    fn showing_3d_world(&self) -> bool {
        self.viewport_mode != ViewportMode::Map
            && (self.mode == WorkbenchMode::Playground
                || self.mode == WorkbenchMode::Recorded
                || (self.mode == WorkbenchMode::Live
                    && self.live_fpv_source == LiveFpvSource::Sensors3d))
    }

    pub fn secondary_column_open(&self) -> bool {
        self.inspector_layout.secondary_column_open
    }

    pub fn primary_cards(&self) -> &[InspectorCard] {
        &self.inspector_layout.primary_cards
    }

    pub fn secondary_cards(&self) -> &[InspectorCard] {
        &self.inspector_layout.secondary_cards
    }

    pub fn inspector_layout(&self) -> &InspectorLayout {
        &self.inspector_layout
    }

    pub fn is_card_collapsed(&self, card: InspectorCard) -> bool {
        self.inspector_layout.is_collapsed(card)
    }

    fn persist_inspector_layout(&self, action: &str) {
        self.logger.record(
            "inspector_layout_change",
            json!({
                "action": action,
                "secondary_column_open": self.inspector_layout.secondary_column_open,
                "collapsed_count": self.inspector_layout.collapsed_cards.len(),
            }),
        );
        if let Some(path) = &self.layout_path {
            let _ = self.inspector_layout.save_to_file(path);
        }
    }

    pub fn current_step(&self) -> usize {
        self.active_timeline()
            .map_or_else(|| self.runtime.series().len(), TimelinePlayer::current_step)
    }

    pub fn runtime(&self) -> &ExperimentRuntime {
        &self.runtime
    }

    pub fn candidates(&self) -> &[CandidateView] {
        &self.cached_candidates
    }

    pub fn live_state(&self) -> &LiveRoverState {
        &self.live
    }

    pub fn live_state_mut(&mut self) -> &mut LiveRoverState {
        &mut self.live
    }

    pub fn motion_lab(&self) -> &MotionLabState {
        &self.motion_lab
    }

    pub fn recorded_timeline(&self) -> Option<&TimelinePlayer> {
        self.recorded.as_ref()
    }

    pub fn recorded_timeline_mut(&mut self) -> Option<&mut TimelinePlayer> {
        self.recorded.as_mut()
    }

    fn live_has_gimbal(&self) -> bool {
        self.mode != WorkbenchMode::Live || self.live.has_gimbal()
    }

    pub fn active_mount(&self) -> &Mount {
        if self.mode == WorkbenchMode::Playground {
            return self.runtime.estimated_mount();
        }
        if self.mode == WorkbenchMode::Live
            && let Some(scan) = self.live.point().scan()
        {
            return &scan.mount;
        }
        if self.mode == WorkbenchMode::Recorded
            && let Some(rec) = &self.recorded
        {
            return rec.current_mount(&self.mount);
        }
        &self.mount
    }

    pub fn set_estimated_mount(&mut self, mount: Mount) {
        if self.mode == WorkbenchMode::Playground {
            self.runtime
                .execute(RuntimeCommand::SetEstimatedMount(mount));
            self.candidates_key = None;
            self.refresh_candidates();
            return;
        }
        if !mount.masked_raw_deg.is_empty() {
            self.saved_mask = mount.masked_raw_deg.clone();
        }
        self.mount = mount;
        self.rebuild_after_calibration_change();
    }

    pub fn active_grid(&self) -> &OccupancyGrid {
        match self.mode {
            WorkbenchMode::Patrol | WorkbenchMode::MotionLab => self.patrol.grid(),
            WorkbenchMode::Recorded => self
                .recorded
                .as_ref()
                .map_or_else(|| self.patrol.grid(), TimelinePlayer::grid),
            WorkbenchMode::Playground => self.runtime.grid(),
            WorkbenchMode::Live => self.live.grid(),
        }
    }

    fn active_timeline(&self) -> Option<&TimelinePlayer> {
        match self.mode {
            WorkbenchMode::Patrol => Some(&self.patrol),
            WorkbenchMode::Recorded => self.recorded.as_ref(),
            WorkbenchMode::Playground | WorkbenchMode::Live | WorkbenchMode::MotionLab => None,
        }
    }

    fn active_timeline_mut(&mut self) -> Option<&mut TimelinePlayer> {
        match self.mode {
            WorkbenchMode::Patrol => Some(&mut self.patrol),
            WorkbenchMode::Recorded => self.recorded.as_mut(),
            WorkbenchMode::Playground | WorkbenchMode::Live | WorkbenchMode::MotionLab => None,
        }
    }

    fn apply_theme(ctx: &Context) {
        let mut visuals = egui::Visuals::dark();
        visuals.panel_fill = Color32::from_rgb(12, 20, 29);
        visuals.window_fill = Color32::from_rgb(16, 29, 41);
        visuals.extreme_bg_color = Color32::from_rgb(10, 17, 24);
        visuals.faint_bg_color = Color32::from_rgb(19, 32, 45);
        visuals.widgets.noninteractive.bg_fill = Color32::from_rgb(18, 30, 42);
        visuals.widgets.noninteractive.bg_stroke =
            Stroke::new(1.0_f32, Color32::from_rgb(41, 58, 73));
        visuals.widgets.noninteractive.fg_stroke =
            Stroke::new(1.0_f32, Color32::from_rgb(220, 233, 245));
        visuals.widgets.inactive.bg_fill = Color32::from_rgb(24, 39, 54);
        visuals.widgets.hovered.bg_fill = Color32::from_rgb(35, 58, 78);
        visuals.widgets.active.bg_fill = Color32::from_rgb(45, 85, 102);
        visuals.selection.bg_fill = Color32::from_rgb(42, 112, 116);
        visuals.selection.stroke = Stroke::new(1.0_f32, Color32::from_rgb(105, 227, 206));
        ctx.set_visuals(visuals);
    }

    fn active_pose(&self) -> Pose {
        match self.mode {
            WorkbenchMode::Playground => self.runtime.navigation_pose(),
            WorkbenchMode::Live => self.live.pose(),
            _ => self
                .active_timeline()
                .and_then(TimelinePlayer::current_frame)
                .map_or_else(Pose::default, |f| f.pose),
        }
    }

    fn refresh_candidates(&mut self) {
        let epoch = self.active_grid().epoch();
        let step = self.current_step();
        let mount = self.active_mount().clone();
        let pose = self.active_pose();
        let offset_key = (mount.forward_offset_m * 10_000.0).round() as i64;
        let has_mask = !mount.masked_raw_deg.is_empty();
        let key = CandidatesKey {
            mode: self.mode,
            epoch,
            step,
            policy: self.policy,
            offset_key,
            has_mask,
            pose_x_mm: (pose.x_m * 1000.0).round() as i64,
            pose_y_mm: (pose.y_m * 1000.0).round() as i64,
            pose_deg_cdeg: (pose.heading_deg * 100.0).round() as i64,
        };
        if self.candidates_key == Some(key) {
            return;
        }
        // In Live mode, throttle automatic scan/pose viewpoint planning to ~1 Hz unless
        // explicitly invalidated (Clear Map / Align / Set Pose / Policy / Mount change)
        // or the very first scan just populated an empty grid.
        if self.mode == WorkbenchMode::Live
            && let Some(prev) = self.candidates_key
            && prev.mode == key.mode
            && prev.policy == key.policy
            && prev.offset_key == key.offset_key
            && prev.has_mask == key.has_mask
            && !(prev.epoch == 0 && key.epoch > 0)
            && self
                .last_candidates_refresh
                .is_some_and(|t| t.elapsed() < LIVE_CANDIDATES_MIN_INTERVAL)
        {
            return;
        }
        let views = recommend_views(self.active_grid(), pose, &mount, self.policy);
        self.cached_candidates = views;
        if self.selected_candidate >= self.cached_candidates.len() {
            self.selected_candidate = 0;
        }
        self.candidates_key = Some(key);
        self.last_candidates_refresh = Some(Instant::now());
    }

    fn dispatch_playground_candidate(&mut self, idx: usize) {
        if let Some(cand) = self.cached_candidates.get(idx).cloned() {
            self.click_drive = false;
            self.logger.record(
                "dispatch_candidate",
                json!({
                    "id": cand.id.to_string(),
                    "kind": cand.kind,
                    "pose": [cand.pose.x_m, cand.pose.y_m, cand.pose.heading_deg],
                    "pred_m2": cand.predicted_unknown_m2,
                }),
            );
            self.runtime.execute(RuntimeCommand::DispatchGoal(cand));
        }
    }

    /// Drain live telemetry, Operator Chat events, and UI Control API requests
    /// once per `egui` pass so occluded windows (`App::logic`) and visible frames
    /// (`App::ui` / headless `egui_kittest` harnesses) stay responsive without
    /// double-polling in the same frame.
    pub fn pump_background_and_control(&mut self, ctx: &Context) {
        let pass = ctx.cumulative_pass_nr();
        if self.last_control_pass_nr == Some(pass) {
            return;
        }
        self.last_control_pass_nr = Some(pass);
        if self.live.poll(&self.mount) {
            for (label, report_json) in self.live.captured_step_reports.drain(..) {
                self.motion_lab.ingest_live_report(label, &report_json);
            }
            if self.mode == WorkbenchMode::Live {
                self.refresh_candidates();
            }
        }
        self.chat_dock.poll_background(ctx);
        self.poll_pending_arena_mock(ctx);
        self.expire_api_screenshot();
        self.poll_control_requests(ctx);
        if self.chat_dock.is_busy()
            || self.pending_api_screenshot.is_some()
            || self.pending_arena_mock.is_some()
        {
            ctx.request_repaint_after(Duration::from_millis(50));
        }
    }

    fn tick(&mut self, ctx: &Context) {
        if let Some((_, at, _)) = &self.last_stop {
            let remaining = Duration::from_secs(3).saturating_sub(at.elapsed());
            if remaining.is_zero() {
                self.last_stop = None;
            } else {
                ctx.request_repaint_after(remaining);
            }
        }
        self.pump_background_and_control(ctx);
        let live_sensor_fpv = self.mode == WorkbenchMode::Live
            && self.viewport_mode != ViewportMode::Map
            && self.live_fpv_source == LiveFpvSource::Sensors3d;
        let terrain_card_open = self.mode == WorkbenchMode::Live
            && self.live.is_connected()
            && !self
                .inspector_layout
                .is_collapsed(InspectorCard::FrontTerrain)
            && (self.inspector_layout.column_of(InspectorCard::FrontTerrain)
                == Some(InspectorColumn::Primary)
                || self.inspector_layout.secondary_column_open);
        self.live.set_terrain_poll_enabled(
            terrain_card_open
                || ((live_sensor_fpv || (self.mode == WorkbenchMode::Live && self.bench.open))
                    && self.live.is_connected()),
        );
        self.live
            .set_terrain_fast_poll(live_sensor_fpv && self.live.is_connected());
        let displays_card_open = self.mode == WorkbenchMode::Live
            && self.live.is_connected()
            && !self
                .inspector_layout
                .is_collapsed(InspectorCard::LiveDisplays)
            && (self.inspector_layout.column_of(InspectorCard::LiveDisplays)
                == Some(InspectorColumn::Primary)
                || self.inspector_layout.secondary_column_open);
        self.live.set_displays_poll_enabled(displays_card_open);
        let want_full_cam = self.mode == WorkbenchMode::Live
            && self.viewport_mode != ViewportMode::Map
            && self.live_fpv_source == LiveFpvSource::Camera;
        let want_pip_cam = live_sensor_fpv
            && self.inspector_layout.sensor_3d_camera_pip
            && self.live.camera_enabled;
        self.live.set_camera_target_fps(if want_full_cam {
            30
        } else if want_pip_cam {
            15
        } else {
            5
        });
        let live_fpv_streaming = self.live.is_connected()
            && (live_sensor_fpv
                || (want_full_cam
                    && self.live.camera_enabled
                    && !self
                        .live
                        .standby
                        .as_ref()
                        .is_some_and(crate::live::LiveStandbyStatus::is_standby)));
        let arena_st = self.arena_cam.status();
        let arena_card_open = self.mode == WorkbenchMode::Live
            && !self
                .inspector_layout
                .is_collapsed(InspectorCard::ArenaCamera)
            && (self.inspector_layout.column_of(InspectorCard::ArenaCamera)
                == Some(InspectorColumn::Primary)
                || self.inspector_layout.secondary_column_open);
        let want_full_arena = self.mode == WorkbenchMode::Live
            && self.viewport_mode != ViewportMode::Map
            && self.live_fpv_source == LiveFpvSource::Arena;
        let arena_streaming_visible =
            arena_st.stream_enabled && arena_st.available && (arena_card_open || want_full_arena);
        if self.live.is_stepping()
            || self.live.is_auto_stepping()
            || self.live.is_live_driving()
            || self.live.is_gliding()
            || self.live.is_roaming()
            || live_fpv_streaming
        {
            ctx.request_repaint_after(Duration::from_millis(33));
        } else if self.live.is_connected() || self.chat_dock.is_busy() || arena_streaming_visible {
            ctx.request_repaint_after(Duration::from_millis(66));
        }
        match self
            .arena_cam
            .poll_display_frame(self.arena_camera_texture_gen)
        {
            crate::arena_cam::ArenaTextureUpdate::Frame(frame) => {
                let img =
                    ColorImage::from_rgba_unmultiplied([frame.width, frame.height], &frame.rgba);
                match &mut self.arena_camera_texture {
                    Some(tex) => tex.set(img, TextureOptions::LINEAR),
                    None => {
                        self.arena_camera_texture =
                            Some(ctx.load_texture("arena_camera", img, TextureOptions::LINEAR));
                    }
                }
                self.arena_camera_texture_gen = frame.display_gen;
            }
            crate::arena_cam::ArenaTextureUpdate::Clear => {
                self.arena_camera_texture = None;
                self.arena_camera_texture_gen = 0;
            }
            crate::arena_cam::ArenaTextureUpdate::Unchanged => {}
        }
        let cam_rot = self.inspector_layout.camera_rotation_deg;
        if (self.live.camera_frame_gen != self.live_camera_texture_gen
            || cam_rot != self.live_camera_texture_rot)
            && let Some(frame) = &self.live.camera_latest
        {
            let img = if cam_rot.is_multiple_of(360) {
                ColorImage::from_rgba_unmultiplied([frame.width, frame.height], &frame.rgba)
            } else {
                let (dims, rotated) =
                    fpv::rotate_rgba_cw(&frame.rgba, frame.width, frame.height, cam_rot);
                ColorImage::from_rgba_unmultiplied(dims, &rotated)
            };
            match &mut self.live_camera_texture {
                Some(tex) => tex.set(img, TextureOptions::LINEAR),
                None => {
                    self.live_camera_texture =
                        Some(ctx.load_texture("live_camera", img, TextureOptions::LINEAR));
                }
            }
            self.live_camera_texture_gen = self.live.camera_frame_gen;
            self.live_camera_texture_rot = cam_rot;
        }
        let drive_mode_active =
            matches!(self.mode, WorkbenchMode::Playground | WorkbenchMode::Live);
        if let Some(gamepad) = &self.gamepad {
            gamepad.set_wake_enabled(self.gamepad_enabled && drive_mode_active);
        }
        if self.mode == WorkbenchMode::MotionLab {
            return;
        }
        let dt_f32 = ctx.input(|i| i.stable_dt.clamp(0.005, 0.1));
        self.gamepad_snapshot = self
            .gamepad
            .as_ref()
            .map(GamepadMonitor::snapshot)
            .unwrap_or_default();
        let pad_active = self.gamepad_enabled && self.gamepad_snapshot.connected;
        let pad_deflected = pad_active
            && (self.gamepad_snapshot.lx.abs() > 0.08
                || self.gamepad_snapshot.ly.abs() > 0.08
                || self.gamepad_snapshot.rx.abs() > 0.08
                || self.gamepad_snapshot.ry.abs() > 0.08
                || self.gamepad_snapshot.hat_x.abs() > 0.1
                || self.gamepad_snapshot.rt > 0.04
                || self.gamepad_snapshot.lt > 0.04
                || self.gamepad_snapshot.lb_clutch > 0.04);
        if pad_deflected && matches!(self.mode, WorkbenchMode::Live | WorkbenchMode::Playground) {
            ctx.request_repaint_after(Duration::from_millis(16));
        }

        // Process rising button edges on the connected gamepad (never missed between frames).
        let edges = [
            self.gamepad_snapshot.shift_up_edges,
            self.gamepad_snapshot.shift_down_edges,
            self.gamepad_snapshot.estop_edges,
            self.gamepad_snapshot.clutch_mode_edges,
            self.gamepad_snapshot.gimbal_center_edges,
            self.gamepad_snapshot.wake_edges,
            self.gamepad_snapshot.arm_edges,
        ];
        let edge_delta = |idx: usize| edges[idx].saturating_sub(self.gamepad_prev_edges[idx]);
        let d_up = edge_delta(0);
        let d_down = edge_delta(1);
        let d_estop = edge_delta(2);
        let d_cmode = edge_delta(3);
        let d_gcenter = edge_delta(4);
        let d_wake = edge_delta(5);
        let d_arm = edge_delta(6);
        self.gamepad_prev_edges = edges;

        if self.mode == WorkbenchMode::Playground {
            if self.time_machine.is_open() {
                return;
            }
            if self.runtime.has_destination()
                && (d_estop > 0
                    || (!ctx.text_edit_focused() && ctx.input(|i| i.key_pressed(Key::Escape))))
            {
                if self.runtime.mission().is_some() {
                    self.click_drive = false;
                }
                self.runtime.execute(RuntimeCommand::CancelGoal);
            }
            if !ctx.egui_wants_keyboard_input()
                && ctx.input_mut(|i| i.consume_key(egui::Modifiers::NONE, Key::Space))
            {
                self.open_time_machine();
                return;
            }
        }

        if pad_active && matches!(self.mode, WorkbenchMode::Live | WorkbenchMode::Playground) {
            for _ in 0..d_up {
                self.cockpit_gear = self.cockpit_gear.shift_up();
            }
            for _ in 0..d_down {
                self.cockpit_gear = self.cockpit_gear.shift_down();
            }
            if d_cmode % 2 == 1 && self.live_has_gimbal() {
                self.cockpit_clutch_mode = self.cockpit_clutch_mode.toggle();
            }
            if d_estop > 0 {
                self.cockpit_gear = Gear::Park;
                if self.mode == WorkbenchMode::Live {
                    self.live.emergency_stop();
                    self.logger.record("live_gamepad_estop", json!({}));
                } else {
                    self.runtime.execute(RuntimeCommand::SetManualWheels {
                        left_mps: 0.0,
                        right_mps: 0.0,
                    });
                }
            }
        }

        if !ctx.egui_wants_keyboard_input() && ctx.input(|i| i.key_pressed(Key::F11)) {
            let next = !ctx.input(|i| i.viewport().fullscreen.unwrap_or(self.os_fullscreen));
            self.os_fullscreen = next;
            ctx.send_viewport_cmd(egui::ViewportCommand::Fullscreen(next));
            self.logger
                .record("os_fullscreen_toggle", json!({"fullscreen": next}));
        }

        if !ctx.egui_wants_keyboard_input()
            && matches!(
                self.mode,
                WorkbenchMode::Playground | WorkbenchMode::Live | WorkbenchMode::Recorded
            )
        {
            if ctx.input(|i| i.key_pressed(Key::V)) {
                self.viewport_mode = self.viewport_mode.next();
                self.logger.record(
                    "viewport_mode_change",
                    json!({"view": format!("{:?}", self.viewport_mode)}),
                );
            }
            if self.mode == WorkbenchMode::Live
                && self.viewport_mode != ViewportMode::Map
                && ctx.input(|i| i.key_pressed(Key::F))
            {
                self.live_fpv_source = self.live_fpv_source.toggle();
                self.logger.record(
                    "live_fpv_source_change",
                    json!({"source": format!("{:?}", self.live_fpv_source)}),
                );
            }
            if self.mode == WorkbenchMode::Live
                && self.viewport_mode != ViewportMode::Map
                && self.live_fpv_source == LiveFpvSource::Sensors3d
                && ctx.input(|i| i.key_pressed(Key::P))
            {
                self.inspector_layout.sensor_3d_camera_pip =
                    !self.inspector_layout.sensor_3d_camera_pip;
                self.persist_inspector_layout("toggle_camera_pip");
                self.logger.record(
                    "live_camera_pip_toggle",
                    json!({"enabled": self.inspector_layout.sensor_3d_camera_pip}),
                );
            }
            if self.showing_3d_world() && ctx.input(|i| i.key_pressed(Key::T)) {
                self.set_sensor_camera_view(self.sensor_camera_view.toggle());
                self.logger.record(
                    "sensor_camera_view_change",
                    json!({"camera_view": format!("{:?}", self.sensor_camera_view)}),
                );
            }
            if ctx.input(|i| i.key_pressed(Key::Z)) {
                self.zen_cockpit = !self.zen_cockpit;
                self.logger
                    .record("zen_cockpit_toggle", json!({"zen": self.zen_cockpit}));
            }
        }

        // Virtual Q/E/C look-around in 3D Sensor World (Live Sensors 3D and Recorded replay).
        if !ctx.egui_wants_keyboard_input()
            && self.showing_3d_world()
            && self.mode != WorkbenchMode::Playground
        {
            let (glance_l, glance_r, glance_center) = ctx.input(|i| {
                (
                    i.key_down(Key::Q),
                    i.key_down(Key::E),
                    i.key_pressed(Key::C),
                )
            });
            if glance_center {
                self.reset_virtual_camera();
            }
            let d_pan =
                (if glance_r { 95.0 } else { 0.0 } - if glance_l { 95.0 } else { 0.0 }) * dt_f32;
            if d_pan.abs() > 0.05 {
                self.turn_virtual_camera(d_pan, 0.0);
                ctx.request_repaint();
            }
        }

        if self.mode == WorkbenchMode::Live {
            // Only this frame's accepted inputs may supply a manual preview.
            self.cockpit_cmd = CockpitCommand::default();
            self.cockpit_input = CockpitInput::default();
            let editing_text = ctx
                .memory(|m| m.focused())
                .is_some_and(|id| egui::TextEdit::load_state(ctx, id).is_some());
            let wants_kb = ctx.egui_wants_keyboard_input();
            let focused = ctx.input(|i| i.focused);
            if self.live.is_motion_locked() {
                self.live.step_armed = false;
            }
            if pad_active && focused {
                if d_gcenter > 0 {
                    if self.showing_3d_world() {
                        self.reset_virtual_camera();
                    } else if self.live.stage2_motion_enabled && self.live.has_gimbal() {
                        self.live.center_gimbal();
                    }
                }
                if d_arm > 0 && self.live.stage2_motion_enabled {
                    if self.live.is_motion_locked() {
                        self.live.step_armed = false;
                    } else {
                        self.live.step_armed = !self.live.step_armed;
                    }
                    if !self.live.step_armed {
                        self.live.stop_manual_drive();
                    }
                }
                if d_wake > 0 {
                    let is_asleep = self.live.standby.as_ref().is_some_and(|s| s.is_standby());
                    if is_asleep {
                        self.live.set_standby(false);
                    } else if self.cockpit_gear == Gear::Park {
                        self.live.set_standby(true);
                    }
                }
            }
            // B2: Reserve Space / Escape for emergency STOP whenever not typing in a TextEdit,
            // consuming the key before any focused button (such as Acknowledge Lift) can activate.
            if !editing_text
                && self.live.can_control_motion()
                && ctx.input_mut(|i| {
                    i.consume_key(egui::Modifiers::NONE, Key::Space)
                        || i.consume_key(egui::Modifiers::NONE, Key::Escape)
                })
            {
                self.live.emergency_stop();
                self.logger.record("live_emergency_stop", json!({}));
                return;
            }
            if !focused || wants_kb {
                self.gamepad_was_driving = false;
                self.live.stop_manual_drive();
                return;
            }
            if self.live.stage2_motion_enabled
                && !self.live.is_lift_locked()
                && !self.live.is_stepping()
                && !self.live.is_auto_stepping()
                && !self.live.is_gliding()
            {
                let live_clutch_mode = if self.live.has_gimbal() {
                    self.cockpit_clutch_mode
                } else {
                    ClutchMode::PivotAndFeather
                };
                let pad_input = if pad_active {
                    self.gamepad_snapshot.to_cockpit_input(
                        self.cockpit_gear,
                        live_clutch_mode,
                        self.gamepad_layout,
                        self.analog_clutch_on_rstick,
                    )
                } else {
                    CockpitInput {
                        gear: self.cockpit_gear,
                        clutch_mode: live_clutch_mode,
                        ..CockpitInput::default()
                    }
                };
                let pad_cmd = CockpitMapper::default().map(pad_input, dt_f32);

                // Pan/tilt the virtual 3D camera in Sensors 3D (never touching hardware /gimbal),
                // or stream physical gimbal pan/tilt when viewing the live camera on a gimbal rig.
                if pad_active
                    && (pad_cmd.gimbal_delta_pan_deg.abs() > 0.05
                        || pad_cmd.gimbal_delta_tilt_deg.abs() > 0.05)
                {
                    if self.showing_3d_world() {
                        self.turn_virtual_camera(
                            pad_cmd.gimbal_delta_pan_deg,
                            pad_cmd.gimbal_delta_tilt_deg,
                        );
                    } else if self.live.has_gimbal() {
                        let (new_pan, new_tilt) = apply_gimbal_deltas(
                            self.live.gimbal_pan_deg,
                            self.live.gimbal_tilt_deg,
                            pad_cmd.gimbal_delta_pan_deg,
                            pad_cmd.gimbal_delta_tilt_deg,
                        );
                        self.live.gimbal_pan_deg = new_pan;
                        self.live.gimbal_tilt_deg = new_tilt;
                        let due_gimbal = self
                            .last_gimbal_stick_tx
                            .is_none_or(|t| t.elapsed() >= Duration::from_millis(65));
                        if due_gimbal {
                            self.live.send_gimbal(new_pan, new_tilt);
                            self.last_gimbal_stick_tx = Some(Instant::now());
                        }
                    }
                }

                let pad_wheel_intent =
                    pad_active && (pad_cmd.v_mps.abs() > 1e-4 || pad_cmd.omega_rps.abs() > 1e-4);

                let (fwd, back, left, right) = ctx.input(|i| {
                    (
                        i.key_down(Key::W) || i.key_down(Key::ArrowUp),
                        i.key_down(Key::S) || i.key_down(Key::ArrowDown),
                        i.key_down(Key::A) || i.key_down(Key::ArrowLeft),
                        i.key_down(Key::D) || i.key_down(Key::ArrowRight),
                    )
                });
                let kb_active = fwd || back || left || right;

                let drive_suppressed =
                    self.suppress_live_drive_pass == Some(ctx.cumulative_pass_nr());
                if !drive_suppressed && self.live.step_armed && pad_wheel_intent {
                    self.cockpit_input = pad_input;
                    self.cockpit_cmd = pad_cmd;
                    self.gamepad_was_driving = true;
                    self.live.update_cockpit_drive(pad_cmd);
                } else if !drive_suppressed && self.live.step_armed && kb_active {
                    self.gamepad_was_driving = false;
                    let v = if fwd {
                        0.15
                    } else if back {
                        -0.07
                    } else {
                        0.0
                    };
                    let omega = if right {
                        if fwd || back { 0.75 } else { 0.95 }
                    } else if left {
                        if fwd || back { -0.75 } else { -0.95 }
                    } else {
                        0.0
                    };
                    self.cockpit_input = CockpitInput {
                        throttle: if fwd { 0.75 } else { 0.0 },
                        brake: if back { 0.75 } else { 0.0 },
                        steer: if right {
                            1.0
                        } else if left {
                            -1.0
                        } else {
                            0.0
                        },
                        gear: if back {
                            Gear::Reverse
                        } else {
                            self.cockpit_gear
                        },
                        clutch_mode: live_clutch_mode,
                        ..CockpitInput::default()
                    };
                    self.cockpit_cmd = CockpitCommand {
                        v_mps: v,
                        omega_rps: omega,
                        allow_reverse: back && self.live.allow_reverse_drive,
                        ..CockpitCommand::default()
                    };
                    self.live.update_manual_drive(v, omega);
                } else {
                    self.cockpit_input = pad_input;
                    self.cockpit_cmd = pad_cmd;
                    if self.gamepad_was_driving || self.live.is_live_driving() {
                        self.gamepad_was_driving = false;
                        self.live.stop_manual_drive();
                    }
                }
            } else {
                self.gamepad_was_driving = false;
                self.live.stop_manual_drive();
            }
            return;
        }

        let dt = dt_f32 as f64;

        if self.mode == WorkbenchMode::Playground {
            let wants_kb = ctx.egui_wants_keyboard_input();
            let (fwd, back, left, right, glance_l, glance_r, glance_center) = if wants_kb {
                (false, false, false, false, false, false, false)
            } else {
                ctx.input(|i| {
                    (
                        i.key_down(Key::W) || i.key_down(Key::ArrowUp),
                        i.key_down(Key::S) || i.key_down(Key::ArrowDown),
                        i.key_down(Key::A) || i.key_down(Key::ArrowLeft),
                        i.key_down(Key::D) || i.key_down(Key::ArrowRight),
                        i.key_down(Key::Q),
                        i.key_down(Key::E),
                        i.key_pressed(Key::C),
                    )
                })
            };
            let kb_active = fwd || back || left || right;

            let sim_mapper = CockpitMapper::new(CockpitConfig {
                linear_scale: 1.9,
                omega_scale: 1.15,
                ..CockpitConfig::default()
            });
            let pad_input = if pad_active {
                self.gamepad_snapshot.to_cockpit_input(
                    self.cockpit_gear,
                    self.cockpit_clutch_mode,
                    self.gamepad_layout,
                    self.analog_clutch_on_rstick,
                )
            } else {
                CockpitInput {
                    gear: self.cockpit_gear,
                    clutch_mode: self.cockpit_clutch_mode,
                    ..CockpitInput::default()
                }
            };
            let pad_cmd = sim_mapper.map(pad_input, dt_f32);

            // Virtual FPV gimbal look-around in Playground (gamepad D-Pad/Stick/R3 or Q/E/C).
            if (pad_active && d_gcenter > 0) || glance_center {
                self.reset_virtual_camera();
            }
            let mut d_pan = if pad_active {
                pad_cmd.gimbal_delta_pan_deg
            } else {
                0.0
            };
            let d_tilt = if pad_active {
                pad_cmd.gimbal_delta_tilt_deg
            } else {
                0.0
            };
            if glance_l {
                d_pan -= 95.0 * dt_f32;
            }
            if glance_r {
                d_pan += 95.0 * dt_f32;
            }
            if d_pan.abs() > 0.05 || d_tilt.abs() > 0.05 {
                self.turn_virtual_camera(d_pan, d_tilt);
                ctx.request_repaint();
            }

            let pad_wheel_intent =
                pad_active && (pad_cmd.v_mps.abs() > 1e-4 || pad_cmd.omega_rps.abs() > 1e-4);

            let (lin, turn) = if pad_wheel_intent {
                self.cockpit_input = pad_input;
                self.cockpit_cmd = pad_cmd;
                (pad_cmd.v_mps, pad_cmd.omega_rps)
            } else if kb_active {
                let v = if fwd {
                    0.38
                } else if back {
                    -0.28
                } else {
                    0.0
                };
                let w = if right {
                    1.35
                } else if left {
                    -1.35
                } else {
                    0.0
                };
                self.cockpit_input = CockpitInput {
                    throttle: if fwd { 1.0 } else { 0.0 },
                    brake: if back { 1.0 } else { 0.0 },
                    steer: if right {
                        1.0
                    } else if left {
                        -1.0
                    } else {
                        0.0
                    },
                    gear: if back {
                        Gear::Reverse
                    } else {
                        self.cockpit_gear
                    },
                    clutch_mode: self.cockpit_clutch_mode,
                    ..CockpitInput::default()
                };
                self.cockpit_cmd = CockpitCommand {
                    v_mps: v,
                    omega_rps: w,
                    allow_reverse: back,
                    ..CockpitCommand::default()
                };
                (v, w)
            } else {
                self.cockpit_input = pad_input;
                self.cockpit_cmd = pad_cmd;
                (0.0, 0.0)
            };

            if self.step_playground(dt, lin, turn) {
                ctx.request_repaint();
            }
            self.refresh_candidates();
            return;
        }

        // Keyboard transport shortcuts in timeline modes.
        let (toggle_play, step_prev, step_next) = if ctx.egui_wants_keyboard_input() {
            (false, false, false)
        } else {
            ctx.input(|i| {
                (
                    i.key_pressed(Key::Space),
                    i.key_pressed(Key::ArrowLeft),
                    i.key_pressed(Key::ArrowRight),
                )
            })
        };
        if toggle_play {
            self.playing = !self.playing;
        }
        let mount = self.mount.clone();
        let (cur_step, total_len) = match self.active_timeline() {
            Some(tl) => (tl.current_step(), tl.len()),
            None => return,
        };
        let mut target_seek = None;
        if step_prev && cur_step > 1 {
            self.playing = false;
            target_seek = Some(cur_step - 1);
        } else if step_next && cur_step < total_len {
            self.playing = false;
            target_seek = Some(cur_step + 1);
        } else if self.playing {
            self.play_accum_s += dt * self.speed;
            let advance = (self.play_accum_s / SCAN_DT_S).floor() as usize;
            if advance > 0 {
                self.play_accum_s -= advance as f64 * SCAN_DT_S;
                let next = (cur_step + advance).min(total_len);
                target_seek = Some(next);
                if next >= total_len {
                    self.playing = false;
                }
            }
            ctx.request_repaint();
        }
        if let Some(next) = target_seek
            && let Some(tl) = self.active_timeline_mut()
        {
            tl.seek(next, &mount);
        }
        self.refresh_candidates();
    }

    fn open_time_machine(&mut self) {
        self.dragging_box = false;
        self.time_machine.open(&self.runtime, &self.depth_cache);
    }

    fn leave_click_drive(&mut self) {
        self.click_drive = false;
        if self.runtime.has_destination() {
            self.runtime.execute(RuntimeCommand::CancelGoal);
        }
    }

    fn navigation_modes(&mut self, ui: &mut Ui, enabled: bool) {
        let mission = self.runtime.mission().is_some();
        let select = ui
            .add_enabled(
                enabled,
                egui::Button::selectable(self.click_drive && !mission, "Click to drive"),
            )
            .on_hover_text("Simulated Mouse C · Pick or replace a destination on the map")
            .on_disabled_hover_text(
                "Select D03 with its default calibration and enable Live 10 Hz LiDAR",
            );
        if select.clicked() {
            let turn_on = mission || !self.click_drive;
            self.leave_click_drive();
            self.click_drive = turn_on;
            if turn_on && self.viewport_mode == ViewportMode::Fpv {
                self.viewport_mode = ViewportMode::Split;
            }
        }

        let action = if mission {
            MissionAction::Cancel
        } else {
            MissionAction::New
        };
        if ui.add_enabled(enabled, egui::Button::selectable(mission, "Mission"))
            .on_hover_text("Queue stops on the map and return to the starting position. Selecting again cancels the mission.")
            .clicked()
            && let Err(message) = self.mission_action(action)
        {
            ui.colored_label(depth_view::DROP, message);
        }
    }

    fn mission_action(&mut self, action: MissionAction) -> Result<(), String> {
        if self.mode != WorkbenchMode::Playground || self.time_machine.is_open() {
            return Err("Missions require the running Playground".into());
        }
        self.runtime.mission_action(action)?;
        self.click_drive = action != MissionAction::Cancel;
        self.retry_goal = None;
        if self.click_drive && self.viewport_mode == ViewportMode::Fpv {
            self.viewport_mode = ViewportMode::Split;
        }
        self.logger.record("sim_mission", json!(action));
        Ok(())
    }

    fn start_click_drive(&mut self, x: f64, y: f64) -> Result<(), String> {
        if self.mode != WorkbenchMode::Playground || self.time_machine.is_open() {
            return Err("Click to drive requires the running Playground".into());
        }
        if !self.runtime.supports_drive_to() || !self.runtime.snapshot().live_scanning {
            return Err("Use D03 with physical calibration and live scanning".into());
        }
        if !x.is_finite() || !y.is_finite() || self.runtime.grid().cell_of(x, y).is_none() {
            return Err("Destination outside the Playground map".into());
        }
        self.click_drive = true;
        self.retry_goal = None;
        self.runtime.execute(RuntimeCommand::DriveTo([x, y]));
        self.logger.record("sim_drive_to", json!({"x_m":x,"y_m":y}));
        Ok(())
    }

    fn click_drive_state(&self) -> Value {
        self.runtime.drive_frame().map_or(Value::Null, |f| {
            json!({
                "goal_m":f.goal, "status":f.status, "active":f.status.active(),
                "remaining_m":f.status.active().then(||f.remaining_m()),
                "estimated_s":f.status.active().then_some(f.estimated_s),
                "map_clearance_m":f.status.active().then_some(f.clearance_m),
                "first_unknown":f.first_unknown,
                "aim_m":f.aim,"reroutes":f.reroutes,"depth_points":f.remembered.len()
            })
        })
    }

    fn set_localization(
        &mut self,
        settings: mouse_sim::localization::Settings,
    ) -> Result<(), String> {
        if self.mode != WorkbenchMode::Playground
            || self.time_machine.is_open()
            || !self.runtime.supports_drive_to()
            || !self.runtime.snapshot().live_scanning
        {
            return Err(
                "Localization requires the running D03 Playground with live scanning".into(),
            );
        }
        let draft = self.runtime.mission().cloned();
        if draft
            .as_ref()
            .is_some_and(|m| m.phase != MissionPhase::Draft)
        {
            return Err("Close the mission before restarting localization".into());
        }
        let goal = self
            .runtime
            .drive_frame()
            .map(|f| f.goal)
            .or(self.retry_goal);
        self.runtime
            .execute(RuntimeCommand::SetLocalization(settings));
        self.restart_playground_history();
        self.click_drive = true;
        self.retry_goal = goal;
        if let Some(m) = draft {
            self.runtime.mission_action(MissionAction::New)?;
            for &p in &m.stops {
                self.runtime.mission_action(MissionAction::Add(p))?;
            }
            self.runtime
                .mission_action(MissionAction::Return(m.return_home))?;
        }
        self.candidates_key = None;
        self.texture_key = None;
        self.refresh_candidates();
        self.logger.record("sim_localization", json!(settings));
        Ok(())
    }

    fn drive_bar(&mut self, ui: &mut Ui) {
        let mission = self.runtime.mission().cloned();
        if let Some(m) = &mission {
            if let Some(action) =
                crate::missions::controls(ui, m, &mut self.drive_arcs, &mut self.exploration)
                && let Err(message) = self.mission_action(action)
            {
                ui.colored_label(depth_view::DROP, message);
            }
        } else {
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new("MOUSE C")
                        .monospace()
                        .strong()
                        .color(crate::time_machine::STEER),
                );
                if let Some(drive) = self.runtime.drive_frame() {
                    let label = if drive.status.active() {
                        "Stop drive"
                    } else {
                        "Clear goal"
                    };
                    if ui
                        .button(label)
                        .on_hover_text("Esc · Clear the destination")
                        .clicked()
                    {
                        self.runtime.execute(RuntimeCommand::CancelGoal);
                    } else {
                        crate::drive::summary(ui, drive);
                        if drive.status == mouse_sim::destination::Status::Driving {
                            ui.colored_label(
                                crate::time_machine::STEER,
                                drive.steering.action.label(),
                            );
                        }
                    }
                } else {
                    ui.label("Click a point on the map to drive there.");
                }
                ui.separator();
                crate::drive::legend(ui, &mut self.drive_arcs);
            });
        }
        if let Some(r) = self.runtime.localization() {
            ui.horizontal_wrapped(|ui| {
                let mut settings = r.settings;
                let editable = mission
                    .as_ref()
                    .is_none_or(|m| m.phase == MissionPhase::Draft);
                crate::time_machine::pose::controls(
                    ui,
                    &mut settings,
                    &mut self.compare_poses,
                    editable,
                );
                if !editable {
                    if let Some(d) = self.runtime.drive_frame() {
                        crate::drive::summary(ui, d);
                    }
                    return;
                }
                let goal = self
                    .runtime
                    .drive_frame()
                    .map(|f| f.goal)
                    .or(self.retry_goal);
                let retry = mission.is_none()
                    && ui
                        .add_enabled(goal.is_some(), egui::Button::new("Run again"))
                        .on_hover_text(goal.map_or_else(String::new, |[x, y]| {
                            format!("Restart the room and drive to ({x:+.2}, {y:+.2}) m.")
                        }))
                        .clicked();
                ui.weak("Changing pose source or conditions restarts the room.");
                if settings != r.settings || retry {
                    if let Err(message) = self.set_localization(settings) {
                        ui.colored_label(crate::depth_view::DROP, message);
                    } else if retry
                        && let Some([x, y]) = goal
                        && let Err(message) = self.start_click_drive(x, y)
                    {
                        ui.colored_label(crate::depth_view::DROP, message);
                    }
                }
            });
        }
    }

    fn step_playground(&mut self, dt: f64, lin: f64, turn: f64) -> bool {
        let half_diff = 0.5 * turn * TRACK_WIDTH_M;
        let tapered = self.playground_soft_wall(lin);
        let left_mps = tapered + half_diff;
        let right_mps = tapered - half_diff;
        let limit = (self.playground_reflex_scale < 1. && lin > 1e-4).then_some(
            crate::time_machine::ManualLimit {
                request: (lin + half_diff, lin - half_diff),
                scale: self.playground_reflex_scale,
                evidence: self.soft_limit,
            },
        );

        // Nonzero manual wheels take priority in the runtime. Keep that
        // priority when the cockpit has reduced the operator's input to zero.
        if self.runtime.mission().is_some() && (lin.abs() > 1e-4 || half_diff.abs() > 1e-4) {
            self.leave_click_drive();
        }
        if limit.is_some() && left_mps.abs() <= 1e-4 && right_mps.abs() <= 1e-4 {
            let snap = self.runtime.snapshot();
            if snap.cruise {
                self.runtime.execute(RuntimeCommand::SetCruise(false));
            }
            if snap.auto_explore || snap.has_active_goal {
                self.runtime.execute(RuntimeCommand::SetAutoExplore(false));
            }
        }
        self.runtime.execute(RuntimeCommand::SetManualWheels {
            left_mps,
            right_mps,
        });
        let active = self.runtime.is_active();
        let ticks = self
            .time_machine
            .step(&mut self.runtime, &mut self.depth_cache, dt, limit);
        active || ticks > 0
    }

    fn playground_soft_wall(&mut self, requested: f64) -> f64 {
        self.soft_limit = None;
        self.playground_reflex_scale = 1.;
        self.playground_fwd_clearance_m = None;
        let age = self.runtime.scan_age_s();
        if !(0.0..=mouse_sim::reflex::MAX_SCAN_AGE_S).contains(&age) {
            // Leave the request intact so Reflex can halt both wheels and
            // attribute the stop to freshness, with no stale obstacle pin.
            return requested;
        }
        let polar = self.runtime.polar_observation(None);
        let Some((range, bin)) = polar
            .bins
            .into_iter()
            .filter(|b| b.bearing_deg.abs() <= 20.0 && !b.masked && !b.missing)
            .filter_map(|b| Some((f64::from(b.range_m?), b)))
            .min_by(|a, b| a.0.total_cmp(&b.0))
        else {
            return requested;
        };
        let mount = self.runtime.estimated_mount();
        let setback = (moused::motion::SCANNER_FORWARD_OFFSET_M - mount.forward_offset_m).max(0.);
        let clearance = (range - setback).max(0.);
        self.playground_fwd_clearance_m = Some(clearance);
        if requested <= 0. {
            return requested;
        }
        let scale = ((clearance - 0.200) / (0.36 - 0.200)).clamp(0., 1.).sqrt();
        self.playground_reflex_scale = scale;
        if scale < 0.98 {
            self.soft_limit = Some((mount.scanner_pose(self.runtime.last_scan_pose()), bin, age));
        }
        requested * scale
    }

    fn restart_playground_history(&mut self) {
        self.retry_goal = None;
        self.click_drive &= self.runtime.supports_drive_to();
        self.time_machine.reset();
        self.depth_cache = Default::default();
        self.clear_playground_reflex();
    }

    fn clear_playground_reflex(&mut self) {
        self.playground_reflex_scale = 1.0;
        self.playground_fwd_clearance_m = None;
        self.soft_limit = None;
        self.last_stop = None;
    }

    fn set_playground_rig(&mut self, rig: SensorRig) {
        let snap = self.runtime.snapshot();
        let grid = self.runtime.grid();
        self.runtime = ExperimentRuntime::new(RuntimeConfig {
            simulate_depth: true,
            room: self
                .runtime
                .room()
                .lane
                .map(mouse_sim::patrol::DynamicRoom::test_lane)
                .unwrap_or_else(|| mouse_sim::patrol::DynamicRoom::from_layout(snap.layout)),
            physical_mount: rig.lidar(),
            estimated_mount: rig.lidar(),
            extent_m: grid.cols() as f64 * grid.cell_m() * 0.5,
            cell_m: grid.cell_m(),
            controller: snap.controller,
            policy: snap.policy,
            live_scanning: snap.live_scanning,
            ..RuntimeConfig::for_layout(snap.layout)
        });
        self.restart_playground_history();
        self.saved_checkpoint = None;
        self.candidates_key = None;
        self.texture_key = None;
        self.refresh_candidates();
    }

    fn rebuild_after_calibration_change(&mut self) {
        // Re-interpret fixed simulated and recorded raw observations with the new belief mount
        // without changing the underlying physical world or raw sensor sweeps.
        let patrol_step = self.patrol.current_step();
        self.patrol.rebuild(&self.mount, patrol_step);

        if let Some(rec) = &mut self.recorded {
            let step = rec.current_step();
            rec.rebuild(&self.mount, step);
        }
        self.live.record_calibration(&self.mount);
        self.candidates_key = None;
        self.texture_key = None;
        self.refresh_candidates();
        self.logger.record(
            "calibration_change",
            json!({
                "forward_offset_cm": self.mount.forward_offset_m * 100.0,
                "mask_enabled": !self.mount.masked_raw_deg.is_empty(),
            }),
        );
    }

    pub fn draw(&mut self, ui: &mut Ui) {
        let ctx = ui.ctx().clone();
        if !self.theme_applied {
            Self::apply_theme(&ctx);
            self.set_egui_ctx(ctx.clone());
            self.theme_applied = true;
        }
        self.tick(&ctx);
        if self.time_machine.is_open() {
            self.time_machine.show(ui);
            self.handle_api_screenshot(&ctx);
            self.handle_headless_screenshot(&ctx);
            return;
        }

        let zen = self.zen_active();

        if !zen {
            egui::Panel::top("top_bar")
                .frame(
                    egui::Frame::NONE
                        .fill(Color32::from_rgb(14, 24, 35))
                        .inner_margin(Margin::symmetric(16, 10))
                        .stroke(Stroke::new(1.0_f32, Color32::from_rgb(36, 52, 66))),
                )
                .show_inside(ui, |ui| {
                    self.render_top_bar(ui);
                });

            if matches!(self.mode, WorkbenchMode::Playground | WorkbenchMode::Live) {
                egui::Panel::bottom("cockpit_hud")
                    .resizable(false)
                    .frame(
                        egui::Frame::NONE
                            .fill(Color32::from_rgb(13, 22, 32))
                            .inner_margin(Margin::symmetric(16, 6))
                            .stroke(Stroke::new(1.0_f32, Color32::from_rgb(36, 52, 66))),
                    )
                    .show_inside(ui, |ui| self.render_cockpit_hud(ui));
            }
        }

        let chat_drawer_shown = !zen && self.chat_dock.open;
        if chat_drawer_shown {
            let live_http_url = self
                .live
                .stage2_http_addr()
                .map(chat_dock::normalize_http_url);
            let arena_cam_url = self.arena_cam.bridge_url().map(str::to_owned);
            egui::Panel::left("operator_chat_drawer")
                .resizable(true)
                .default_size(460.0)
                .size_range(380.0..=780.0)
                .frame(
                    egui::Frame::NONE
                        .fill(Color32::from_rgb(13, 22, 32))
                        .inner_margin(Margin::symmetric(12, 10))
                        .stroke(Stroke::new(1.0_f32, Color32::from_rgb(36, 52, 66))),
                )
                .show_inside(ui, |ui| {
                    self.chat_dock
                        .show(ui, live_http_url.as_deref(), arena_cam_url.as_deref());
                });
            if !self.chat_dock.open {
                ctx.request_repaint();
            }
        }

        if zen {
            // Inspector panels stay hidden in Full Cockpit / Zen mode so the viewport
            // spans edge-to-edge across the entire window / monitor.
        } else if self.mode == WorkbenchMode::MotionLab {
            egui::Panel::right("inspector")
                .resizable(false)
                .exact_size(380.0)
                .frame(
                    egui::Frame::NONE
                        .fill(Color32::from_rgb(14, 24, 35))
                        .inner_margin(Margin::symmetric(16, 14))
                        .stroke(Stroke::new(1.0_f32, Color32::from_rgb(36, 52, 66))),
                )
                .show_inside(ui, |ui| {
                    egui::ScrollArea::vertical().show(ui, |ui| {
                        self.motion_lab.render_inspector(ui);
                    });
                });
        } else {
            let snap = self.inspector_snapshot();

            egui::Panel::right("inspector_primary")
                .resizable(true)
                .default_size(340.0)
                .size_range(270.0..=520.0)
                .frame(
                    egui::Frame::NONE
                        .fill(Color32::from_rgb(14, 24, 35))
                        .inner_margin(Margin::symmetric(12, 12))
                        .stroke(Stroke::new(1.0_f32, Color32::from_rgb(36, 52, 66))),
                )
                .show_inside(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("ROVER & CONTROLS")
                                .font(FontId::monospace(11.0))
                                .color(Color32::from_rgb(105, 227, 206))
                                .strong(),
                        );
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            if !self.inspector_layout.secondary_column_open
                                && ui
                                    .small_button("<< Map")
                                    .on_hover_text("Expand the Map & Analytics inspector column")
                                    .clicked()
                            {
                                self.inspector_layout.secondary_column_open = true;
                                self.persist_inspector_layout("expand_secondary");
                            }
                            if ui
                                .add_enabled(
                                    !self.inspector_layout.is_default(),
                                    egui::Button::new(RichText::new("Reset layout").size(11.0))
                                        .small(),
                                )
                                .on_hover_text(
                                    "Restore default inspector columns, card order, and fold states",
                                )
                                .clicked()
                            {
                                self.inspector_layout.reset();
                                self.persist_inspector_layout("reset");
                            }
                        });
                    });
                    ui.add_space(6.0);
                    let cards = self.inspector_layout.primary_cards.clone();
                    egui::ScrollArea::vertical()
                        .id_salt("inspector_primary_scroll")
                        .show(ui, |ui| {
                            self.render_inspector_column(
                                ui,
                                InspectorColumn::Primary,
                                &cards,
                                &snap,
                            );
                        });
                });

            if self.inspector_layout.secondary_column_open {
                egui::Panel::right("inspector_secondary")
                    .resizable(true)
                    .default_size(315.0)
                    .size_range(250.0..=480.0)
                    .frame(
                        egui::Frame::NONE
                            .fill(Color32::from_rgb(13, 22, 32))
                            .inner_margin(Margin::symmetric(12, 12))
                            .stroke(Stroke::new(1.0_f32, Color32::from_rgb(36, 52, 66))),
                    )
                    .show_inside(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new("MAP & ANALYTICS")
                                    .font(FontId::monospace(11.0))
                                    .color(Color32::from_rgb(105, 227, 206))
                                    .strong(),
                            );
                            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                if ui
                                    .small_button("Collapse >>")
                                    .on_hover_text(
                                        "Collapse Map & Analytics column to widen the map",
                                    )
                                    .clicked()
                                {
                                    self.inspector_layout.secondary_column_open = false;
                                    self.persist_inspector_layout("collapse_secondary");
                                }
                            });
                        });
                        ui.add_space(6.0);
                        let cards = self.inspector_layout.secondary_cards.clone();
                        egui::ScrollArea::vertical()
                            .id_salt("inspector_secondary_scroll")
                            .show(ui, |ui| {
                                self.render_inspector_column(
                                    ui,
                                    InspectorColumn::Secondary,
                                    &cards,
                                    &snap,
                                );
                            });
                    });
            } else {
                egui::Panel::right("inspector_secondary_collapsed")
                    .resizable(false)
                    .exact_size(28.0)
                    .frame(
                        egui::Frame::NONE
                            .fill(Color32::from_rgb(13, 22, 32))
                            .inner_margin(Margin::symmetric(3, 12))
                            .stroke(Stroke::new(1.0_f32, Color32::from_rgb(36, 52, 66))),
                    )
                    .show_inside(ui, |ui| {
                        ui.vertical_centered(|ui| {
                            if ui
                                .add(egui::Button::new(
                                    RichText::new("<<").font(FontId::monospace(11.0)).strong(),
                                ))
                                .on_hover_text("Expand Map & Analytics column")
                                .clicked()
                            {
                                self.inspector_layout.secondary_column_open = true;
                                self.persist_inspector_layout("expand_secondary");
                            }
                        });
                    });
            }
        }

        egui::CentralPanel::default()
            .frame(
                egui::Frame::NONE
                    .fill(Color32::from_rgb(10, 17, 24))
                    .inner_margin(Margin::same(if zen { 0 } else { 12 })),
            )
            .show_inside(ui, |ui| {
                let central_origin = ui.available_rect_before_wrap().min;
                if self.mode == WorkbenchMode::MotionLab {
                    self.motion_lab.render_viewport(ui);
                    if !zen && !chat_drawer_shown {
                        self.render_floating_chat_launcher(&ctx, central_origin);
                    }
                } else {
                    self.render_viewport(&ctx, ui, chat_drawer_shown);
                }
            });

        if matches!(self.mode, WorkbenchMode::Live | WorkbenchMode::Playground) {
            self.bench.show(
                &ctx,
                &self.runtime,
                (self.mode == WorkbenchMode::Live).then_some(&self.live),
            );
        }
        self.handle_api_screenshot(&ctx);
        self.handle_headless_screenshot(&ctx);
    }

    fn render_cockpit_hud(&mut self, ui: &mut Ui) {
        let pad_connected = self.gamepad_snapshot.connected;
        let inp = self.cockpit_input;
        let mut cmd = self.cockpit_cmd;
        if self.mode == WorkbenchMode::Playground && self.runtime.driving() {
            let (l, r) = self.runtime.snapshot().last_commanded_wheels;
            cmd.v_mps = (l + r) * 0.5;
            cmd.omega_rps = (l - r) / TRACK_WIDTH_M;
        }

        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing.x = 8.0;

            let (pad_text, pad_col) = if pad_connected && self.gamepad_enabled {
                let short_name: String = self
                    .gamepad_snapshot
                    .device_name
                    .chars()
                    .take(26)
                    .collect();
                (format!("PAD: {short_name}"), Color32::from_rgb(71, 240, 166))
            } else if pad_connected {
                (
                    "PAD: paused".to_owned(),
                    Color32::from_rgb(255, 187, 105),
                )
            } else {
                (
                    "COCKPIT: WASD / plug gamepad".to_owned(),
                    Color32::from_rgb(142, 162, 180),
                )
            };
            let pad_help = if self.live_has_gimbal() {
                "Gamepad controls (Twin-Stick default for SN30 Pro):\n\
                 • Twin-Stick: Left Stick X = steer, Right Stick ↑/↓ = variable throttle & brake\n\
                 • Triggers: Left Stick X = steer, RT/LT = throttle & brake, Right Stick = gimbal\n\
                 • LB (or Stick Clutch ↓): variable clutch (feather / tank pivot / gimbal decouple)\n\
                 • D-Pad ↑/↓ or RB/Select: shift gear (P / R / 1 / 2 / 3)\n\
                 • D-Pad ←/→ + R3 (or Right Stick): gimbal pan/tilt & center\n\
                 • B: E-STOP + Park  |  A: Arm  |  X: Clutch mode  |  Y/Start: Wake/Standby"
            } else {
                "Gamepad controls (Twin-Stick default · fixed front CSI camera):\n\
                 • Twin-Stick: Left Stick X = steer, Right Stick ↑/↓ = variable throttle & brake\n\
                 • Triggers: Left Stick X = steer, RT/LT = throttle & brake\n\
                 • LB (or Stick Clutch ↓): variable clutch (feather / tank pivot)\n\
                 • D-Pad ↑/↓ or RB/Select: shift gear (P / R / 1 / 2 / 3)\n\
                 • B: E-STOP + Park  |  A: Arm  |  Y/Start: Wake/Standby"
            };
            ui.checkbox(&mut self.gamepad_enabled, "")
                .on_hover_text(pad_help);
            ui.label(
                RichText::new(pad_text)
                    .font(FontId::monospace(10.5))
                    .color(pad_col)
                    .strong(),
            );

            ui.separator();

            if ui.small_button("-").on_hover_text("Shift down").clicked() {
                self.cockpit_gear = self.cockpit_gear.shift_down();
            }
            let gear_col = match self.cockpit_gear {
                Gear::Park => Color32::from_rgb(162, 182, 199),
                Gear::Reverse => Color32::from_rgb(255, 187, 105),
                Gear::Gear1 | Gear::Gear2 => Color32::from_rgb(105, 227, 206),
                Gear::Gear3 => Color32::from_rgb(71, 240, 166),
            };
            egui::Frame::NONE
                .fill(Color32::from_rgb(20, 34, 48))
                .corner_radius(CornerRadius::same(4))
                .inner_margin(Margin::symmetric(8, 2))
                .stroke(Stroke::new(1.0_f32, gear_col))
                .show(ui, |ui| {
                    ui.label(
                        RichText::new(format!("GEAR {}", self.cockpit_gear.label()))
                            .font(FontId::monospace(11.5))
                            .color(gear_col)
                            .strong(),
                    )
                    .on_hover_text(self.cockpit_gear.description());
                });
            if ui.small_button("+").on_hover_text("Shift up").clicked() {
                self.cockpit_gear = self.cockpit_gear.shift_up();
            }

            ui.separator();

            draw_cockpit_bar(ui, "THR", inp.throttle, Color32::from_rgb(71, 240, 166));
            draw_cockpit_bar(ui, "BRK", inp.brake, Color32::from_rgb(235, 96, 96));
            let clt_col = match cmd.clutch_role {
                ClutchRole::TankPivot => Color32::from_rgb(255, 187, 105),
                ClutchRole::GimbalDecouple => Color32::from_rgb(138, 198, 255),
                _ => Color32::from_rgb(235, 198, 92),
            };
            draw_cockpit_bar(ui, "CLT", inp.clutch, clt_col);
            ui.label(
                RichText::new(cmd.clutch_role.label())
                    .font(FontId::monospace(9.5))
                    .color(clt_col),
            );
            draw_cockpit_steer_bar(ui, inp.steer);

            ui.separator();

            let (link_label, link_col) = if self.mode == WorkbenchMode::Live {
                let ts = &self.live.teleop_status;
                if ts.waking {
                    ("WAKING ~3s".to_owned(), Color32::from_rgb(138, 198, 255))
                } else if !self.live.stage2_motion_enabled {
                    ("READ-ONLY".to_owned(), Color32::from_rgb(142, 162, 180))
                } else if self.live.motion_diag.lift_latched {
                    ("LIFT LATCHED".to_owned(), Color32::from_rgb(235, 96, 96))
                } else if self.live.motion_diag.lift_hold_active {
                    ("LIFT HOLD".to_owned(), Color32::from_rgb(255, 187, 105))
                } else if self
                    .live
                    .power
                    .as_ref()
                    .is_some_and(|p| p.tether_state != moused::power::TetherState::Disconnected)
                {
                    (
                        "TETHER LOCKED".to_owned(),
                        Color32::from_rgb(255, 187, 105),
                    )
                } else if !self.live.step_armed {
                    ("DISARMED".to_owned(), Color32::from_rgb(255, 187, 105))
                } else if self.cockpit_gear == Gear::Park {
                    ("IN PARK".to_owned(), Color32::from_rgb(255, 187, 105))
                } else if ts.udp_active {
                    let rtt = ts
                        .rtt_ms
                        .map_or_else(String::new, |ms| format!(" {ms:.0}ms"));
                    if ts.reflex_scale <= 0.01 && ts.reflex_veto {
                        (
                            format!("UDP{rtt} · REFLEX STOP"),
                            Color32::from_rgb(235, 96, 96),
                        )
                    } else if ts.reflex_scale < 0.98 {
                        (
                            format!("UDP{rtt} · SOFT WALL {:.0}%", ts.reflex_scale * 100.0),
                            Color32::from_rgb(255, 187, 105),
                        )
                    } else {
                        (
                            format!("UDP{rtt} · OK"),
                            Color32::from_rgb(71, 240, 166),
                        )
                    }
                } else {
                    ("HTTP /drive".to_owned(), Color32::from_rgb(142, 162, 180))
                }
            } else {
                let s = self.playground_reflex_scale;
                if s <= 0.01 || (self.runtime.is_active() && self.runtime.snapshot().last_veto.is_some()) {
                    ("SIM · REFLEX STOP".to_owned(), Color32::from_rgb(235, 96, 96))
                } else if self.runtime.is_active() && let Some(reason) = self.time_machine.shadow_stop() {
                    (format!("SHADOW ONLY · STOP · {reason}"), depth_view::LOW)
                } else if let Some(m) = self.runtime.mission() {
                    crate::missions::status(m)
                } else if let Some(drive) = self.runtime.drive_frame() {
                    (format!("SIM · C · {}",drive.status.label()), crate::drive::status_color(drive.status))
                } else if s < 0.98 {
                    (
                        format!("SIM · SOFT WALL {:.0}%", s * 100.0),
                        Color32::from_rgb(255, 187, 105),
                    )
                } else if let Some((warning,color))=self.depth_cache.current(&self.runtime).and_then(|obs|obs.warning()) {
                    (format!("ToF · {warning}"),color)
                } else {
                    ("SIM · LiDAR".to_owned(), Color32::from_rgb(105,227,206))
                }
            };
            ui.label(
                RichText::new(format!(
                    "v={:+.2}m/s  w={:+.0}°/s",
                    cmd.v_mps,
                    cmd.omega_rps.to_degrees()
                ))
                .font(FontId::monospace(10.5))
                .color(Color32::from_rgb(212, 227, 240)),
            );
            ui.label(
                RichText::new(link_label)
                    .font(FontId::monospace(10.5))
                    .color(link_col)
                    .strong(),
            );

            ui.separator();

            if ui
                .small_button(self.gamepad_layout.label())
                .on_hover_text(
                    "Switch gamepad layout: Twin-Stick (default: L-Stick X steer, R-Stick ↑/↓ throttle & brake) vs Triggers (RT/LT throttle/brake)",
                )
                .clicked()
            {
                self.gamepad_layout = self.gamepad_layout.toggle();
            }
            if self.live_has_gimbal() {
                if ui
                    .small_button(self.cockpit_clutch_mode.label())
                    .on_hover_text(
                        "Toggle clutch behavior: Pivot/Feather vs Gimbal Decouple (Gamepad X)",
                    )
                    .clicked()
                {
                    self.cockpit_clutch_mode = self.cockpit_clutch_mode.toggle();
                }
            } else {
                ui.add_enabled(
                    false,
                    egui::Button::new(ClutchMode::PivotAndFeather.label()).small(),
                )
                .on_disabled_hover_text(
                    "Fixed camera on centered rig — clutch stays in Pivot/Feather mode",
                );
            }
            let stick_clutch_tip = match self.gamepad_layout {
                GamepadDriveLayout::TwinStick => {
                    "Use Left Stick ↓ as continuous 0–100% analog clutch (with 22% deadzone)"
                }
                GamepadDriveLayout::Triggers => {
                    "Use Right Stick ↓ as continuous 0–100% analog clutch"
                }
            };
            ui.checkbox(&mut self.analog_clutch_on_rstick, "Stick Clutch")
                .on_hover_text(stick_clutch_tip);
        });
    }

    fn render_chat_launcher_button(&mut self, ui: &mut Ui) {
        let connected = self.chat_dock.is_connected();
        let live_status = self.chat_dock.live_status().map(str::to_owned);
        let (label, fg, fill, border, tip) = if let Some(st) = live_status {
            (
                format!("Chat ● {st}"),
                Color32::from_rgb(105, 227, 206),
                Color32::from_rgba_unmultiplied(14, 42, 54, 232),
                Color32::from_rgba_unmultiplied(105, 227, 206, 175),
                "Operator Chat is actively running — click to open the drawer",
            )
        } else if connected {
            (
                "Chat ●".to_owned(),
                Color32::from_rgb(71, 240, 166),
                Color32::from_rgba_unmultiplied(16, 46, 38, 220),
                Color32::from_rgba_unmultiplied(71, 240, 166, 150),
                "Open left-side Operator Chat drawer (model hold active — click Disconnect chat inside the drawer to release)",
            )
        } else {
            (
                "Chat".to_owned(),
                Color32::from_rgb(184, 224, 232),
                Color32::from_rgba_unmultiplied(16, 29, 41, 210),
                Color32::from_rgba_unmultiplied(64, 96, 118, 175),
                "Open left-side Operator Chat drawer (idle until Connect; Shift+Click or right-click 2D map to reference a point)",
            )
        };
        let btn = egui::Button::new(
            RichText::new(label)
                .font(FontId::monospace(10.5_f32))
                .strong()
                .color(fg),
        )
        .fill(fill)
        .stroke(Stroke::new(1.0_f32, border))
        .corner_radius(CornerRadius::same(5))
        .small();
        if ui.add(btn).on_hover_text(tip).clicked() {
            self.chat_dock.open = true;
            ui.ctx().request_repaint();
        }
    }

    fn render_floating_chat_launcher(&mut self, ctx: &Context, origin: Pos2) {
        egui::Area::new(egui::Id::new("chat_dock_launcher"))
            .fixed_pos(origin)
            .movable(false)
            .fade_in(false)
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                self.render_chat_launcher_button(ui);
            });
    }

    fn render_top_bar(&mut self, ui: &mut Ui) {
        let previous_mode = self.mode;
        ui.horizontal_wrapped(|ui| {
            ui.label(
                RichText::new("MOUSE")
                    .font(FontId::monospace(13.0))
                    .color(Color32::from_rgb(105, 227, 206))
                    .strong(),
            );
            ui.label(RichText::new("World Belief Workbench").size(17.0).strong());
            ui.separator();

            if ui
                .selectable_label(self.mode == WorkbenchMode::Patrol, "Simulated Patrol")
                .clicked()
            {
                self.mode = WorkbenchMode::Patrol;
                self.refresh_candidates();
                self.logger.record("mode_change", json!({"mode": "Patrol"}));
            }
            if ui
                .selectable_label(self.mode == WorkbenchMode::Playground, "Live Playground")
                .clicked()
            {
                self.mode = WorkbenchMode::Playground;
                self.playing = false;
                self.refresh_candidates();
                self.logger
                    .record("mode_change", json!({"mode": "Playground"}));
            }
            if self.recorded.is_some()
                && ui
                    .selectable_label(self.mode == WorkbenchMode::Recorded, "Recorded Captures")
                    .clicked()
            {
                self.mode = WorkbenchMode::Recorded;
                self.refresh_candidates();
                self.logger
                    .record("mode_change", json!({"mode": "Recorded"}));
            }
            if ui
                .selectable_label(self.mode == WorkbenchMode::Live, "Live Rover")
                .clicked()
            {
                self.mode = WorkbenchMode::Live;
                self.playing = false;
                self.refresh_candidates();
                self.logger.record("mode_change", json!({"mode": "Live"}));
            }
            if ui
                .selectable_label(self.mode == WorkbenchMode::MotionLab, "Motion Lab")
                .clicked()
            {
                self.mode = WorkbenchMode::MotionLab;
                self.playing = false;
                self.logger
                    .record("mode_change", json!({"mode": "MotionLab"}));
            }

            if matches!(self.mode,WorkbenchMode::Live|WorkbenchMode::Playground) {
                ui.separator();
                if self.mode == WorkbenchMode::Playground && ui.button("Time machine")
                    .on_hover_text("Space · Pause and inspect sensors, decisions and the shadow policy")
                    .clicked() {
                    self.open_time_machine();
                    ui.ctx().request_repaint();
                }
                if self.mode == WorkbenchMode::Playground && ui.button("Trials")
                    .on_hover_text("Run paired D03 obstacle trials in the Sensor time machine")
                    .clicked() {
                    self.open_time_machine();
                    self.time_machine.open_trials();
                    ui.ctx().request_repaint();
                }
                ui.toggle_value(&mut self.bench.open,"Depth bench").on_hover_text("Compare depth frames with the D03 drawing. Trial adjustments are local to this preview.");
            }
            if self.mode == WorkbenchMode::Playground && ui.available_size_before_wrap().x < 305. {
                ui.end_row();
            }
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if self.mode != WorkbenchMode::MotionLab {
                    if ui.button("Fit view").clicked() {
                        self.zoom = 1.0;
                        self.pan_px = Vec2::ZERO;
                        self.reset_virtual_camera();
                    }
                    if ui
                        .selectable_label(self.inspector_layout.secondary_column_open, "2nd Column")
                        .on_hover_text("Show or collapse the Map & Analytics inspector column")
                        .clicked()
                    {
                        self.inspector_layout.secondary_column_open =
                            !self.inspector_layout.secondary_column_open;
                        self.persist_inspector_layout("toggle_secondary");
                    }
                    if matches!(
                        self.mode,
                        WorkbenchMode::Playground | WorkbenchMode::Live | WorkbenchMode::Recorded
                    ) {
                        ui.separator();
                        for view in ViewportMode::ALL.into_iter().rev() {
                            if ui
                                .selectable_label(self.viewport_mode == view, view.label())
                                .on_hover_text(
                                    "Switch viewport: 2D Map, Split (FPV + 2D Map), or full FPV windshield (shortcut: V)",
                                )
                                .clicked()
                            {
                                self.viewport_mode = view;
                                self.logger.record(
                                    "viewport_mode_change",
                                    json!({"view": format!("{view:?}")}),
                                );
                            }
                        }
                    }
                }
            });
        });

        if previous_mode != self.mode {
            self.leave_click_drive();
            self.bench = Default::default();
            self.cockpit_cmd = CockpitCommand::default();
            self.cockpit_input = CockpitInput::default();
            self.clear_playground_reflex();
        }

        ui.add_space(6.0);
        if self.mode == WorkbenchMode::MotionLab {
            self.motion_lab.render_top_bar(ui);
            return;
        }
        if self.mode == WorkbenchMode::Live {
            self.render_live_bar(ui);
            return;
        }
        if self.mode == WorkbenchMode::Playground {
            let can_drive =
                self.runtime.supports_drive_to() && self.runtime.snapshot().live_scanning;
            self.click_drive = can_drive && (self.click_drive || self.runtime.has_destination());
            ui.horizontal_wrapped(|ui| {
                let snap = self.runtime.snapshot();
                self.navigation_modes(ui, can_drive);
                ui.separator();
                let mut live_scanning = snap.live_scanning;
                if ui
                    .checkbox(&mut live_scanning, "Live 10 Hz LiDAR")
                    .changed()
                {
                    self.runtime
                        .execute(RuntimeCommand::SetLiveScanning(live_scanning));
                }
                let mut auto_explore = snap.auto_explore;
                if ui.checkbox(&mut auto_explore, "Auto-Explore").changed() {
                    self.click_drive = false;
                    self.runtime
                        .execute(RuntimeCommand::SetAutoExplore(auto_explore));
                    self.logger.record(
                        "auto_explore",
                        json!({"enabled": auto_explore, "policy": format!("{:?}", self.policy)}),
                    );
                }
                let mut cruise = snap.cruise;
                if ui
                    .checkbox(&mut cruise, "Drive Around (Cruise)")
                    .on_hover_text(
                        "Continuous clearance-centered roaming with visit-recency memory (keeps gliding even after the room is mapped; manual input overrides)",
                    )
                    .changed()
                {
                    self.runtime.execute(RuntimeCommand::SetCruise(cruise));
                    self.click_drive = false;
                    self.logger.record("sim_cruise", json!({"enabled": cruise}));
                }
                if ui.button("Single scan").clicked() {
                    self.runtime.execute(RuntimeCommand::TriggerSingleScan {
                        advance_time_s: SCAN_DT_S,
                    });
                    self.time_machine.snapshot(&self.runtime, &mut self.depth_cache);
                    self.refresh_candidates();
                }
                let box_label = if snap.movable_box_present {
                    "Remove West Box"
                } else {
                    "Restore West Box"
                };
                if ui.button(box_label).clicked() {
                    self.runtime.execute(RuntimeCommand::SetMovableBoxPresent(
                        !snap.movable_box_present,
                    ));
                    self.logger.record(
                        "obstacle_toggle",
                        json!({"present": !snap.movable_box_present}),
                    );
                }
                if ui.button("Checkpoint").clicked() {
                    self.saved_checkpoint = Some((self.runtime.checkpoint(), self.depth_cache.clone()));
                    self.logger.record(
                        "runtime_checkpoint",
                        json!({"tick": snap.tick_count, "scan_seq": snap.scan_seq}),
                    );
                }
                if let Some((ckpt, cache)) = self.saved_checkpoint.clone()
                    && ui.button("Restore").clicked()
                {
                    self.time_machine.reset();
                    self.runtime.restore(ckpt);
                    self.retry_goal = None;
                    self.click_drive = self.runtime.has_destination();
                    self.depth_cache = cache;
                    self.clear_playground_reflex();
                    self.candidates_key = None;
                    self.refresh_candidates();
                    let restored = self.runtime.snapshot();
                    self.logger.record(
                        "runtime_restore",
                        json!({"tick": restored.tick_count, "scan_seq": restored.scan_seq}),
                    );
                }
                if ui.button("Reset playground").clicked() {
                    self.runtime.execute(RuntimeCommand::Reset);
                    self.restart_playground_history();
                    self.candidates_key = None;
                    self.refresh_candidates();
                }
                ui.separator();
                if !self.click_drive && let Some(r) = self.runtime.localization() && r.settings != Default::default() {
                    ui.colored_label(crate::depth_view::LOW, format!("Pose {:?} · {:?}", r.settings.mode, r.settings.profile));
                }
                ui.label(
                    RichText::new(if self.runtime.mission().is_some() {
                        "H = home · Esc to cancel · Space for replay"
                    } else if self.click_drive {
                        "Click to retarget · Esc to stop · Drag amber box · Space for replay"
                    } else {
                        "WASD / Arrows · Click A/B/C or Auto-Explore · Drag amber box"
                    })
                        .size(12.5)
                        .color(Color32::from_rgb(162, 182, 199)),
                );
            });
            ui.add_space(4.0);
            ui.horizontal_wrapped(|ui| {
                let snap = self.runtime.snapshot();
                ui.label(
                    RichText::new("Layout:")
                        .size(12.0)
                        .color(Color32::from_rgb(162, 182, 199)),
                );
                for layout in RoomLayout::ALL.into_iter().chain([RoomLayout::TestLane]) {
                    if ui
                        .selectable_label(snap.layout == layout, layout.label())
                        .clicked()
                    {
                        self.runtime.execute(RuntimeCommand::SetLayout(layout));
                        if layout == RoomLayout::TestLane {
                            self.inspect_lane();
                        }
                        self.restart_playground_history();
                        self.saved_checkpoint = None;
                        self.candidates_key = None;
                        self.refresh_candidates();
                        self.logger
                            .record("layout_change", json!({"layout": layout.slug()}));
                    }
                }
                ui.separator();
                ui.label(
                    RichText::new(if self.click_drive {
                        "Explore controller"
                    } else {
                        "Controller:"
                    })
                    .size(12.0)
                    .color(Color32::from_rgb(162, 182, 199)),
                );
                for ctrl in [NavControllerKind::Scripted, NavControllerKind::Learned] {
                    if ui
                        .selectable_label(snap.controller == ctrl, ctrl.label())
                        .clicked()
                    {
                        self.runtime.execute(RuntimeCommand::SetController(ctrl));
                        self.logger
                            .record("controller_change", json!({"controller": ctrl.slug()}));
                    }
                }
                ui.separator();
                ui.label("Rig");
                for (rig, name) in [
                    (SensorRig::Centered, "D03"),
                    (SensorRig::Original, "Original"),
                ] {
                    let selected = self.runtime.physical_mount() == &rig.lidar();
                    let button = ui.selectable_label(selected, name).on_hover_text(
                        "Switch simulated hardware and reset the playground and its checkpoint.",
                    );
                    if button.clicked() && !selected {
                        self.set_playground_rig(rig);
                    }
                }
            });
            if let Some(lane) = self.runtime.room().lane
                && let Some(new) = depth_view::lane_controls(ui, lane, self.runtime.pose())
            {
                self.runtime.execute(RuntimeCommand::SetTestLane(new));
                self.saved_checkpoint = None;
                self.restart_playground_history();
                self.candidates_key = None;
                self.texture_key = None;
                self.refresh_candidates();
            }
            if self.click_drive {
                ui.add_space(4.);
                self.drive_bar(ui);
            }
            return;
        }

        // Timeline transport controls & scrubber.
        let mount = self.mount.clone();
        let mut seek_to = None;
        let mut log_action = None;

        let snapshot = self.active_timeline().map(|tl| {
            let total = tl.len();
            let step = tl.current_step();
            let time_s = tl.current_frame().map_or(0.0, |f| f.time_s);
            let phases = tl.phases().to_vec();
            let current_phase = tl
                .current_frame()
                .map(|f| f.phase.as_str())
                .unwrap_or_default()
                .to_owned();
            (total, step, time_s, phases, current_phase)
        });

        if let Some((total, mut step, time_s, phases, current_phase)) = snapshot {
            ui.horizontal(|ui| {
                let play_label = if self.playing { "Pause" } else { "Play" };
                if ui.button(play_label).clicked() {
                    if !self.playing && step >= total {
                        seek_to = Some(1);
                    }
                    self.playing = !self.playing;
                    log_action = Some(play_label);
                }
                if ui
                    .add_enabled(step > 1, egui::Button::new("Step Back"))
                    .clicked()
                {
                    self.playing = false;
                    seek_to = Some(step - 1);
                }
                if ui
                    .add_enabled(step < total, egui::Button::new("Step Forward"))
                    .clicked()
                {
                    self.playing = false;
                    seek_to = Some(step + 1);
                }
                if ui.button("Reset").clicked() {
                    self.playing = false;
                    seek_to = Some(1);
                    log_action = Some("Reset");
                }
                ui.separator();
                for (spd, label) in [(0.5, "0.5x"), (1.0, "1x"), (2.0, "2x"), (5.0, "5x")] {
                    if ui
                        .selectable_label((self.speed - spd).abs() < 1e-6, label)
                        .clicked()
                    {
                        self.speed = spd;
                    }
                }
                ui.separator();
                ui.label(
                    RichText::new(format!("t = {time_s:4.1} s · scan {step}/{total}"))
                        .font(FontId::monospace(12.5))
                        .color(Color32::from_rgb(162, 182, 199)),
                );
            });

            ui.horizontal(|ui| {
                let avail = (ui.available_width() - 12.0).max(120.0);
                ui.spacing_mut().slider_width = avail;
                let resp = ui.add(
                    egui::Slider::new(&mut step, 1..=total.max(1))
                        .show_value(false)
                        .trailing_fill(true),
                );
                if resp.changed() {
                    self.playing = false;
                    seek_to = Some(step);
                }
            });

            if phases.len() > 1 {
                ui.horizontal_wrapped(|ui| {
                    ui.label(
                        RichText::new("Phases:")
                            .size(12.0)
                            .color(Color32::from_rgb(162, 182, 199)),
                    );
                    for (start_step, name) in phases {
                        if ui.selectable_label(current_phase == name, &name).clicked() {
                            self.playing = false;
                            seek_to = Some(start_step);
                        }
                    }
                });
            }
        }

        if let Some(target) = seek_to
            && let Some(tl) = self.active_timeline_mut()
        {
            tl.seek(target, &mount);
        }
        self.refresh_candidates();
        if let Some(action) = log_action {
            self.logger.record(
                "transport",
                json!({"action": action, "step": self.current_step()}),
            );
        }
    }

    fn render_live_bar(&mut self, ui: &mut Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.label(
                RichText::new("Target:")
                    .size(12.5)
                    .color(Color32::from_rgb(162, 182, 199)),
            );
            ui.add_enabled(
                !self.live.is_connected(),
                egui::TextEdit::singleline(&mut self.live.target)
                    .desired_width(185.0)
                    .hint_text("127.0.0.1:7420 or ssh://host"),
            );
            if self.live.is_connected() {
                if ui.button("Disconnect").clicked() {
                    self.last_stop = None;
                    self.live.disconnect();
                    self.logger.record("live_disconnect", json!({}));
                }
            } else if ui.button("Connect").clicked() {
                self.last_stop = None;
                self.live.connect();
                self.logger
                    .record("live_connect", json!({"target": self.live.target}));
            }

            let (status_txt, status_col) = match &self.live.status {
                LiveStatus::Disconnected => {
                    ("Disconnected".to_owned(), Color32::from_rgb(142, 162, 180))
                }
                LiveStatus::Connecting => {
                    ("Connecting...".to_owned(), Color32::from_rgb(255, 187, 105))
                }
                LiveStatus::Streaming(src) => (
                    format!("● Streaming ({src}) · {} scans", self.live.scans_received),
                    Color32::from_rgb(71, 240, 166),
                ),
                LiveStatus::Error(err) => {
                    (format!("Error: {err}"), Color32::from_rgb(255, 125, 125))
                }
            };
            ui.label(
                RichText::new(status_txt)
                    .font(FontId::monospace(12.0))
                    .color(status_col),
            );

            ui.separator();
            ui.checkbox(&mut self.live.integrate_map, "Integrate into map");
            ui.label(
                RichText::new("Pose:")
                    .size(12.0)
                    .color(Color32::from_rgb(162, 182, 199)),
            );
            let mut edited_pose = self.live.pose();
            ui.add(
                egui::DragValue::new(&mut edited_pose.x_m)
                    .speed(0.02)
                    .prefix("x ")
                    .suffix(" m"),
            );
            ui.add(
                egui::DragValue::new(&mut edited_pose.y_m)
                    .speed(0.02)
                    .prefix("y ")
                    .suffix(" m"),
            );
            ui.add(
                egui::DragValue::new(&mut edited_pose.heading_deg)
                    .speed(1.0)
                    .suffix("°"),
            );
            if edited_pose != self.live.pose() {
                self.live.set_pose_with_label(edited_pose, "Manual pose");
                self.candidates_key = None;
            }
            if let Some(cand) = self.cached_candidates.get(self.selected_candidate).cloned()
                && ui
                    .button(format!("Set pose = {}", cand.id))
                    .on_hover_text(
                        "Update chassis pose after moving/rotating Mouse to this viewpoint",
                    )
                    .clicked()
            {
                self.live
                    .set_pose_with_label(cand.pose, format!("Candidate {}", cand.id));
                self.candidates_key = None;
                self.refresh_candidates();
            }
            if ui
                .add_enabled(
                    !self.live.last_samples().is_empty() && self.live.grid().counts().occupied >= 8,
                    egui::Button::new("Align pose"),
                )
                .on_hover_text(
                    "Match the latest live scan against the occupancy map (±28 cm, ±25°) to refine pose",
                )
                .clicked()
            {
                let mount = self.active_mount().clone();
                if let Some(res) = self.live.align_pose(&mount, SearchWindow::local_step()) {
                    self.candidates_key = None;
                    self.refresh_candidates();
                    self.logger.record(
                        "live_align_pose",
                        json!({
                            "window": "local",
                            "accepted": res.accepted,
                            "delta_xy_m": res.delta_xy_m,
                            "delta_deg": res.delta_deg,
                            "inlier_ratio": res.inlier_ratio,
                            "score": res.score,
                        }),
                    );
                }
            }
            if ui
                .add_enabled(
                    !self.live.last_samples().is_empty() && self.live.grid().counts().occupied >= 8,
                    egui::Button::new("Align turn"),
                )
                .on_hover_text(
                    "Wide scan-to-map alignment (±45 cm, ±105°) after rotating or carrying Mouse",
                )
                .clicked()
            {
                let mount = self.active_mount().clone();
                if let Some(res) = self.live.align_pose(&mount, SearchWindow::wide_turn()) {
                    self.candidates_key = None;
                    self.refresh_candidates();
                    self.logger.record(
                        "live_align_pose",
                        json!({
                            "window": "turn",
                            "accepted": res.accepted,
                            "delta_xy_m": res.delta_xy_m,
                            "delta_deg": res.delta_deg,
                            "inlier_ratio": res.inlier_ratio,
                            "score": res.score,
                        }),
                    );
                }
            }
            ui.push_id("toolbar_clear_local_map", |ui| {
                if ui
                    .button("Clear map")
                    .on_hover_text("Clear local Desktop occupancy map and trail only")
                    .clicked()
                {
                    self.live.clear_map();
                    self.candidates_key = None;
                    self.refresh_candidates();
                }
            });
            if self.live.stage2_http_online()
                && let Some(http_addr) = self.live.stage2_http_addr().map(str::to_owned)
            {
                ui.push_id(
                    (
                        "toolbar_clean_start_pi",
                        self.live.connection_seq(),
                        http_addr,
                    ),
                    |ui| {
                        if ui
                            .button("Clean Start (Pi)")
                            .on_hover_text(
                                "Clean start: stops active motion and resets Pi + local occupancy maps, ToF/tactile tracks, and saved landmarks (POST /map/reset?keep_landmarks=0)",
                            )
                            .clicked()
                        {
                            self.live.reset_server_map_clean();
                            self.candidates_key = None;
                            self.refresh_candidates();
                        }
                    },
                );
            }
            if self.live.is_recording() {
                let dur = crate::live::format_recording_duration(self.live.recording_elapsed_s());
                let scans = self.live.recording_scans();
                if ui
                    .add(
                        egui::Button::new(
                            RichText::new(format!("■ Stop & Save ({dur} · {scans} scans)"))
                                .color(Color32::WHITE)
                                .strong(),
                        )
                        .fill(Color32::from_rgb(185, 52, 52)),
                    )
                    .on_hover_text(
                        "Stop recording and save this clip to work/session-<timestamp>.ndjson",
                    )
                    .clicked()
                {
                    let events = self.live.session_event_count();
                    let rec_scans = self.live.recording_scans();
                    if let Ok(path) = self.live.stop_and_save_recording(std::path::Path::new("work"))
                    {
                        self.logger.record(
                            "live_session_saved",
                            json!({
                                "path": path.display().to_string(),
                                "events": events,
                                "scans": rec_scans,
                            }),
                        );
                    }
                }
                if ui
                    .button("Discard")
                    .on_hover_text("Stop recording and discard buffered events without saving")
                    .clicked()
                {
                    self.live.discard_recording();
                }
            } else if self.live.has_session_data() {
                let scans = self.live.recording_scans();
                if ui
                    .add(
                        egui::Button::new(
                            RichText::new(format!("Save clip ({scans} scans)"))
                                .color(Color32::WHITE)
                                .strong(),
                        )
                        .fill(Color32::from_rgb(44, 126, 94)),
                    )
                    .on_hover_text("Save buffered recording clip to work/session-<timestamp>.ndjson")
                    .clicked()
                {
                    let events = self.live.session_event_count();
                    if let Ok(path) = self.live.stop_and_save_recording(std::path::Path::new("work"))
                    {
                        self.logger.record(
                            "live_session_saved",
                            json!({
                                "path": path.display().to_string(),
                                "events": events,
                                "scans": scans,
                            }),
                        );
                    }
                }
                if ui
                    .button("Discard")
                    .on_hover_text("Discard buffered clip without saving")
                    .clicked()
                {
                    self.live.discard_recording();
                }
            } else if ui
                .add_enabled(
                    self.live.is_connected(),
                    egui::Button::new(
                        RichText::new("● Record").color(Color32::from_rgb(245, 118, 118)),
                    ),
                )
                .on_hover_text(
                    "Start recording a fresh .ndjson clip of live LiDAR scans, telemetry, and poses",
                )
                .clicked()
            {
                self.live.start_recording();
            }
            if let Some((is_err, msg)) = self.live.recording_banner().map(|(e, s)| (e, s.to_owned()))
            {
                let color = if is_err {
                    Color32::from_rgb(245, 118, 118)
                } else if msg.starts_with("Saved ") {
                    Color32::from_rgb(112, 224, 148)
                } else {
                    Color32::from_rgb(160, 174, 190)
                };
                let prefix = if is_err {
                    "!"
                } else if msg.starts_with("Saved ") {
                    "✓"
                } else {
                    "·"
                };
                ui.label(
                    RichText::new(format!("{prefix} {msg}"))
                        .font(FontId::monospace(11.0))
                        .color(color),
                );
                if ui.small_button("×").on_hover_text("Dismiss").clicked() {
                    self.live.dismiss_recording_banner();
                }
            }
        });

        // Only the persistent supervisor can arm motion.
        if self.live.can_control_motion() {
            ui.add_space(4.0);
            ui.horizontal_wrapped(|ui| {
                // Always-visible global immediate STOP button.
                let stop_label = if let Some(roam_lbl) = self.live.active_roam_label() {
                    format!("STOP ({roam_lbl})")
                } else if let Some(glide) = self.live.active_glide_label() {
                    format!("STOP ({glide})")
                } else if self.live.is_auto_stepping() {
                    format!(
                        "STOP ({} left · {})",
                        self.live.auto_steps_remaining(),
                        self.live.active_step_label().unwrap_or("pausing")
                    )
                } else if let Some(spec) = self.live.active_step_label() {
                    format!("STOP ({spec})")
                } else if self.live.is_live_driving() {
                    "STOP (driving)".to_owned()
                } else {
                    "STOP (Space)".to_owned()
                };
                if ui
                    .add(
                        egui::Button::new(
                            RichText::new(stop_label).color(Color32::WHITE).strong(),
                        )
                        .fill(Color32::from_rgb(175, 48, 48)),
                    )
                    .on_hover_text("Immediate unsmoothed wheel zero-stop (Space / Esc)")
                    .clicked()
                {
                    let active = self.live.active_step_label().map(ToOwned::to_owned);
                    let remaining = self.live.auto_steps_remaining();
                    self.live.emergency_stop();
                    self.logger.record(
                        "live_step_release",
                        json!({"move": active, "auto_remaining": remaining}),
                    );
                }

                let motion_locked = self.live.is_motion_locked();
                if motion_locked {
                    self.live.step_armed = false;
                }
                ui.add_enabled(
                    !motion_locked,
                    egui::Checkbox::new(&mut self.live.step_armed, "Arm motion (WASD + glide)"),
                )
                .on_hover_text(if self.live.is_map_reset_pending() {
                    "Motion arming is locked while a server map reset is in progress"
                } else if motion_locked {
                    "Motion arming is locked while a lift cutout or ground-rest hold is active"
                } else {
                    "Enable Pi-supervised moves (0.16 m/s fwd, gyro pivot, 10 Hz LiDAR Reflex, 300 ms ESP32 watchdog; Stage 2 also unlocks smooth WASD/Arrow driving & waypoint gliding)"
                });
                if self.live.stage2_motion_enabled {
                    ui.checkbox(&mut self.live.click_to_go_enabled, "Click-to-Go")
                        .on_hover_text(
                            "Click anywhere on the Live Rover map to curve smoothly toward that spot (clamped to 55 cm per bounded move)",
                        );
                    ui.checkbox(&mut self.live.live_slam_enabled, "Live SLAM")
                        .on_hover_text(
                            "Follow the Pi pose and map updates. Custom calibration or a raw stream uses the same estimator locally.",
                        );
                    let moving = self.live.is_actively_moving();
                    let reverse_tip = if self.live.has_gimbal() {
                        "Explicitly enable slow S/Down reverse driving (rear gimbal blind sector)"
                    } else if self
                        .live
                        .fusion
                        .as_ref()
                        .is_some_and(|f| f.is_rear_fresh(moving))
                    {
                        "Explicitly enable slow S/Down reverse driving (guarded by rear LiDAR + live rear ToF)"
                    } else if self.live.rear_depth_mount().is_some() {
                        "Explicitly enable slow S/Down reverse driving (guarded by rear LiDAR; rear ToF stale/waiting)"
                    } else {
                        "Explicitly enable slow S/Down reverse driving (guarded by rear LiDAR; no rear camera or rear ToF)"
                    };
                    ui.checkbox(&mut self.live.allow_reverse_drive, "Allow reverse")
                        .on_hover_text(reverse_tip);
                }

                if let Some(roam_lbl) = self.live.active_roam_label() {
                    ui.label(
                        RichText::new(format!("● {roam_lbl} (manual stick or Space cancels)"))
                            .font(FontId::monospace(11.5))
                            .color(Color32::from_rgb(71, 240, 166)),
                    );
                }

                if !self.live.is_stepping()
                    && !self.live.is_auto_stepping()
                    && !self.live.is_gliding()
                    && !self.live.is_roaming()
                {
                    let can_step = self.live.step_armed && !self.live.is_stepping();
                    let mut requested: Option<String> = None;
                    for (label, spec) in [
                        ("Pivot -90°", "pivot:-90"),
                        ("Pivot -45°", "pivot:-45"),
                        ("Step 10 cm", "forward:0.10"),
                        ("Step 15 cm", "forward:0.15"),
                        ("Step 20 cm", "forward:0.20"),
                        ("Pivot +45°", "pivot:45"),
                        ("Pivot +90°", "pivot:90"),
                    ] {
                        if ui.add_enabled(can_step, egui::Button::new(label)).clicked() {
                            requested = Some(spec.to_owned());
                        }
                    }
                    if let Some(cand) = self.cached_candidates.get(self.selected_candidate).cloned()
                    {
                        if self.live.stage2_motion_enabled
                            && !cand.path.is_empty()
                            && ui
                                .add_enabled(
                                    can_step,
                                    egui::Button::new(
                                        RichText::new(format!("Glide -> {}", cand.id))
                                            .color(Color32::from_rgb(18, 28, 34))
                                            .strong(),
                                    )
                                    .fill(Color32::from_rgb(92, 224, 198)),
                                )
                                .on_hover_text(
                                    "Smoothly follow the planned curved path to the selected viewpoint using live SLAM & Stage 2 arcs",
                                )
                                .clicked()
                        {
                            match self.live.start_glide_to_candidate(&cand) {
                                Ok(()) => {
                                    self.logger.record(
                                        "live_glide_start",
                                        json!({"candidate": cand.id, "travel_m": cand.travel_m}),
                                    );
                                }
                                Err(err) => {
                                    self.live.saved_notice = Some(format!("Glide error: {err}"));
                                }
                            }
                        }
                        if let Some(spec) = next_step_spec_for_candidate(self.live.pose(), &cand)
                            && ui
                                .add_enabled(
                                    can_step,
                                    egui::Button::new(format!("Step -> {} ({spec})", cand.id)),
                                )
                                .on_hover_text(
                                    "Execute one bounded supervised step toward the selected viewpoint",
                                )
                                .clicked()
                        {
                            requested = Some(spec);
                        }
                    }
                    if self.live.stage2_motion_enabled {
                        ui.separator();
                        for (mode, label) in [
                            (mouse_sim::roam::RoamMode::Cruise, "Cruise"),
                            (mouse_sim::roam::RoamMode::Explore, "Explore"),
                        ] {
                            if ui
                                .selectable_label(self.live.roam_mode == mode, label)
                                .on_hover_text(match mode {
                                    mouse_sim::roam::RoamMode::Cruise => {
                                        "Continuous onboard cruising with visit-recency flow"
                                    }
                                    mouse_sim::roam::RoamMode::Explore => {
                                        "Onboard continuous frontier exploration (stops when mapped)"
                                    }
                                })
                                .clicked()
                            {
                                self.live.roam_mode = mode;
                            }
                        }
                        for dur_s in [15u32, 30, 60] {
                            if ui
                                .selectable_label(
                                    self.live.roam_duration_s == dur_s,
                                    format!("{dur_s}s"),
                                )
                                .on_hover_text("Bounded onboard roam duration limit")
                                .clicked()
                            {
                                self.live.roam_duration_s = dur_s;
                            }
                        }
                        let roam_btn_label = format!("Drive Around ({}s)", self.live.roam_duration_s);
                        if ui
                            .add_enabled(
                                can_step,
                                egui::Button::new(
                                    RichText::new(roam_btn_label)
                                        .color(Color32::from_rgb(16, 26, 30))
                                        .strong(),
                                )
                                .fill(Color32::from_rgb(71, 240, 166)),
                            )
                            .on_hover_text(
                                "Start onboard autonomous roaming (POST /roam) routed through Pi-local soft-wall Reflex, tether, battery, stall & effectiveness gates (manual stick/WASD or Space cancels immediately)",
                            )
                            .clicked()
                        {
                            let mode = self.live.roam_mode;
                            let dur = f64::from(self.live.roam_duration_s);
                            match self.live.start_roam(mode, dur) {
                                Ok(()) => {
                                    self.logger.record(
                                        "live_roam_start",
                                        json!({
                                            "mode": mode.label().to_ascii_lowercase(),
                                            "duration_s": dur,
                                        }),
                                    );
                                }
                                Err(err) => {
                                    self.live.saved_notice =
                                        Some(format!("Drive Around error: {err}"));
                                }
                            }
                        }
                    }
                    ui.separator();
                    for budget in [3usize, 5, 8] {
                        if ui
                            .selectable_label(
                                self.live.auto_step_budget == budget,
                                format!("{budget}"),
                            )
                            .on_hover_text("Number of consecutive viewpoints to explore")
                            .clicked()
                        {
                            self.live.auto_step_budget = budget;
                        }
                    }
                    let budget = self.live.auto_step_budget;
                    if self.live.stage2_motion_enabled
                        && ui
                            .add_enabled(
                                can_step && !self.cached_candidates.is_empty(),
                                egui::Button::new(format!("Smooth Explore ({budget})")),
                            )
                            .on_hover_text(
                                "Glide smoothly through up to N consecutive frontier viewpoints using curved arcs and continuous live mapping (Space/Esc stops immediately)",
                            )
                            .clicked()
                    {
                        let mount = self.active_mount().clone();
                        match self.live.start_smooth_explore(budget, self.policy, &mount) {
                            Ok(label) => {
                                self.logger.record(
                                    "live_smooth_explore_start",
                                    json!({"budget": budget, "label": label}),
                                );
                            }
                            Err(err) => {
                                self.live.saved_notice =
                                    Some(format!("Smooth Explore error: {err}"));
                            }
                        }
                    }
                    if ui
                        .add_enabled(
                            can_step && !self.cached_candidates.is_empty(),
                            egui::Button::new(format!("Auto-Step ({budget})")),
                        )
                        .on_hover_text(
                            "Run up to N consecutive scan-aligned discrete supervised steps toward top frontier viewpoints (Space/Esc stops immediately)",
                        )
                        .clicked()
                    {
                        let mount = self.active_mount().clone();
                        match self.live.start_auto_steps(budget, self.policy, &mount) {
                            Ok(first_spec) => {
                                self.logger.record(
                                    "live_auto_step_start",
                                    json!({
                                        "budget": budget,
                                        "policy": format!("{:?}", self.policy),
                                        "first_move": first_spec,
                                    }),
                                );
                            }
                            Err(err) => {
                                self.live.saved_notice = Some(format!("Auto-Step error: {err}"));
                            }
                        }
                    }
                    if let Some(spec) = requested {
                        match self.live.start_supervised_step(spec.clone()) {
                            Ok(()) => {
                                self.logger
                                    .record("live_step_start", json!({"move": spec}));
                            }
                            Err(err) => {
                                self.live.saved_notice = Some(format!("Step error: {err}"));
                            }
                        }
                    }
                }
            });

            if self.live.stage2_motion_enabled && (self.live.has_gimbal() || self.live.step_armed) {
                ui.add_space(2.0);
                ui.horizontal_wrapped(|ui| {
                    if self.live.has_gimbal() {
                        ui.label(
                            RichText::new("Gimbal:")
                                .size(12.0_f32)
                                .color(Color32::from_rgb(162, 182, 199)),
                        );
                        let pan_resp = ui.add(
                            egui::Slider::new(&mut self.live.gimbal_pan_deg, -90.0_f32..=90.0_f32)
                                .text("Pan°")
                                .step_by(1.0),
                        );
                        let tilt_resp = ui.add(
                            egui::Slider::new(&mut self.live.gimbal_tilt_deg, -25.0_f32..=80.0_f32)
                                .text("Tilt°")
                                .step_by(1.0),
                        );
                        if pan_resp.drag_stopped()
                            || tilt_resp.drag_stopped()
                            || pan_resp.lost_focus()
                            || tilt_resp.lost_focus()
                        {
                            let p = self.live.gimbal_pan_deg;
                            let t = self.live.gimbal_tilt_deg;
                            self.live.send_gimbal(p, t);
                        }
                        if ui.button("Center").clicked() {
                            self.live.center_gimbal();
                        }
                        if self.live.step_armed {
                            ui.separator();
                        }
                    }
                    if self.live.step_armed {
                        ui.label(
                            RichText::new("WASD / Arrows: smooth arc drive (200 ms lease)")
                                .size(11.5_f32)
                                .color(Color32::from_rgb(105, 227, 206)),
                        );
                    }
                });
            }
        }
    }

    fn inspector_snapshot(&self) -> InspectorSnapshot {
        let (pose, phase, metrics, cell_m, total_cells) = match self.mode {
            WorkbenchMode::Live => {
                let m = self.live.series.last().copied().unwrap_or_default();
                let g = self.live.grid();
                let title = match &self.live.status {
                    LiveStatus::Streaming(src) if self.live.stage2_motion_enabled => {
                        format!("Live stream ({src}) · Stage 2 motion")
                    }
                    LiveStatus::Streaming(src) => format!("Live stream ({src}) · read-only"),
                    LiveStatus::Connecting => "Live stream · connecting".to_owned(),
                    LiveStatus::Disconnected => "Live stream · disconnected".to_owned(),
                    LiveStatus::Error(_) => "Live stream · error".to_owned(),
                };
                (self.live.pose(), title, m, g.cell_m(), g.cols() * g.rows())
            }
            WorkbenchMode::Playground => {
                let m = self.runtime.series().last().copied().unwrap_or_default();
                let g = self.runtime.grid();
                let snap = self.runtime.snapshot();
                let box_state = if snap.layout == RoomLayout::TestLane && !snap.movable_box_present
                {
                    "CAD contact"
                } else if snap.movable_box_present {
                    "Box present"
                } else {
                    "Box removed"
                };
                (
                    self.runtime.pose(),
                    format!("Interactive · {} · {box_state}", snap.layout.label()),
                    m,
                    g.cell_m(),
                    g.cols() * g.rows(),
                )
            }
            _ => {
                let tl = self.active_timeline().unwrap();
                let pose = tl.current_frame().map_or_else(Pose::default, |f| f.pose);
                let phase = tl
                    .current_frame()
                    .map_or_else(|| "Idle".to_owned(), |f| f.phase.clone());
                let g = tl.grid();
                (
                    pose,
                    phase,
                    tl.current_metrics(),
                    g.cell_m(),
                    g.cols() * g.rows(),
                )
            }
        };
        InspectorSnapshot {
            pose,
            phase,
            metrics,
            cell_m,
            total_cells,
        }
    }

    fn card_is_visible(&self, card: InspectorCard) -> bool {
        match card {
            InspectorCard::LiveCamera | InspectorCard::FrontTerrain => {
                self.mode == WorkbenchMode::Live && self.live.stage2_http_addr().is_some()
            }
            InspectorCard::ArenaCamera => self.mode == WorkbenchMode::Live,
            InspectorCard::LiveDisplays => {
                self.mode == WorkbenchMode::Live
                    && (self.live.stage2_http_addr().is_some()
                        || self.live.oled_display.is_some()
                        || self.live.console_display.is_some())
            }
            InspectorCard::LiveAcoustic => {
                self.mode == WorkbenchMode::Live
                    && (self.live.acoustic.features.is_some()
                        || self.live.acoustic.health.is_some()
                        || self.live.stage2_http_addr().is_some())
            }
            InspectorCard::PiLandmarks => {
                self.mode == WorkbenchMode::Live && !self.live.landmarks.is_empty()
            }
            _ => true,
        }
    }

    fn render_inspector_column(
        &mut self,
        ui: &mut Ui,
        col: InspectorColumn,
        cards: &[InspectorCard],
        snap: &InspectorSnapshot,
    ) {
        let mut rendered_any = false;
        let mut pending_action: Option<CardAction> = None;

        for &card in cards {
            if !self.card_is_visible(card) {
                continue;
            }
            if rendered_any {
                ui.add_space(8.0);
            }
            rendered_any = true;
            let collapsed = self.inspector_layout.is_collapsed(card);
            inspector_card_frame().show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                ui.push_id(card, |ui| {
                    if let Some(act) = self.render_card_header(ui, card, col) {
                        pending_action = Some(act);
                    }
                    if !collapsed {
                        ui.add_space(4.0);
                        self.render_inspector_card(ui, card, snap);
                    }
                });
            });
        }

        if !rendered_any {
            ui.label(
                RichText::new(
                    "No visible cards in this column. Use << / >> on a card header to move it here.",
                )
                .size(11.5)
                .color(Color32::from_rgb(122, 140, 156)),
            );
        }

        if let Some(act) = pending_action {
            match act {
                CardAction::ToggleFold(card) => {
                    let now_collapsed = self.inspector_layout.toggle_collapsed(card);
                    self.persist_inspector_layout(if now_collapsed {
                        "fold_card"
                    } else {
                        "unfold_card"
                    });
                }
                CardAction::MoveUp(card) => {
                    let vis: Vec<(InspectorCard, bool)> = InspectorCard::ALL
                        .iter()
                        .map(|&c| (c, self.card_is_visible(c)))
                        .collect();
                    if self
                        .inspector_layout
                        .move_up(card, |c| vis.iter().any(|&(k, v)| k == c && v))
                    {
                        self.persist_inspector_layout("move_card_up");
                    }
                }
                CardAction::MoveDown(card) => {
                    let vis: Vec<(InspectorCard, bool)> = InspectorCard::ALL
                        .iter()
                        .map(|&c| (c, self.card_is_visible(c)))
                        .collect();
                    if self
                        .inspector_layout
                        .move_down(card, |c| vis.iter().any(|&(k, v)| k == c && v))
                    {
                        self.persist_inspector_layout("move_card_down");
                    }
                }
                CardAction::MoveColumn(card) => {
                    if self.inspector_layout.move_to_other_column(card) {
                        self.persist_inspector_layout("move_card_column");
                    }
                }
            }
        }
    }

    fn render_card_header(
        &self,
        ui: &mut Ui,
        card: InspectorCard,
        col: InspectorColumn,
    ) -> Option<CardAction> {
        let collapsed = self.inspector_layout.is_collapsed(card);
        let title = if self.mode == WorkbenchMode::Playground && self.click_drive {
            match card {
                InspectorCard::Viewpoints if self.runtime.mission().is_some() => {
                    "Mission · Stops and steering"
                }
                InspectorCard::Viewpoints => "Mouse C · Local steering",
                InspectorCard::MapMetrics => "Localization · Same drive",
                _ => card.title(),
            }
        } else {
            card.title()
        };
        let can_up = self
            .inspector_layout
            .can_move_up(card, |c| self.card_is_visible(c));
        let can_down = self
            .inspector_layout
            .can_move_down(card, |c| self.card_is_visible(c));
        let move_glyph = match col {
            InspectorColumn::Primary => "<<",
            InspectorColumn::Secondary => ">>",
        };
        let move_hint = format!("Move {title} to {}", col.opposite().label());
        let fold_glyph = if collapsed { ">" } else { "v" };
        let fold_hint = if collapsed {
            format!("Expand {title}")
        } else {
            format!("Collapse {title}")
        };
        let up_hint = format!("Move {title} up");
        let down_hint = format!("Move {title} down");

        let header_btn = |glyph: &str, color: Color32, min_w: f32| {
            egui::Button::new(
                RichText::new(glyph)
                    .font(FontId::monospace(10.5))
                    .color(color),
            )
            .fill(Color32::TRANSPARENT)
            .stroke(Stroke::NONE)
            .min_size(vec2(min_w, 18.0))
        };

        let (left_action, right_action) = egui::Sides::new().shrink_left().spacing(4.0).show(
            ui,
            |ui| {
                let mut left = None;
                ui.spacing_mut().item_spacing.x = 4.0;
                let fold_resp = ui
                    .add(header_btn(
                        fold_glyph,
                        Color32::from_rgb(105, 227, 206),
                        16.0,
                    ))
                    .on_hover_text(&fold_hint);
                fold_resp.widget_info(|| {
                    egui::WidgetInfo::labeled(egui::WidgetType::Button, ui.is_enabled(), &fold_hint)
                });
                if fold_resp.clicked() {
                    left = Some(CardAction::ToggleFold(card));
                }

                let title_color = if card == InspectorCard::PiLandmarks {
                    Color32::from_rgb(255, 206, 92)
                } else if collapsed {
                    Color32::from_rgb(156, 176, 194)
                } else {
                    Color32::from_rgb(220, 234, 245)
                };
                let title_resp = ui.add(
                    egui::Label::new(RichText::new(title).size(12.5).strong().color(title_color))
                        .truncate()
                        .sense(Sense::click()),
                );
                if title_resp.clicked() {
                    left = Some(CardAction::ToggleFold(card));
                }
                if card == InspectorCard::PiLandmarks {
                    ui.label(
                        RichText::new(format!("({})", self.live.landmarks.len()))
                            .font(FontId::monospace(10.5))
                            .color(Color32::from_rgb(255, 206, 92)),
                    );
                } else if card == InspectorCard::LiveAcoustic {
                    let recent_transient = self
                        .live
                        .acoustic
                        .last_transient_at
                        .is_some_and(|t| t.elapsed() <= Duration::from_millis(1_200));
                    if recent_transient {
                        ui.label(
                            RichText::new("TRANSIENT")
                                .font(FontId::monospace(9.5))
                                .strong()
                                .color(Color32::from_rgb(255, 168, 92)),
                        );
                    } else if self
                        .live
                        .acoustic
                        .features
                        .as_ref()
                        .is_some_and(|f| f.clipped)
                    {
                        ui.label(
                            RichText::new("CLIP")
                                .font(FontId::monospace(9.5))
                                .strong()
                                .color(Color32::from_rgb(255, 108, 108)),
                        );
                    } else if self.live.acoustic.features.is_some() && !self.live.acoustic.valid {
                        ui.label(
                            RichText::new("GAP")
                                .font(FontId::monospace(9.5))
                                .strong()
                                .color(Color32::from_rgb(255, 187, 105)),
                        );
                    }
                } else if card == InspectorCard::FrontTerrain
                    && let Some(t) = &self.live.terrain
                    && t.available
                    && let Some(finding) = t.finding.as_deref()
                {
                    let col = terrain_finding_color(finding);
                    ui.label(
                        RichText::new(finding.to_uppercase())
                            .font(FontId::monospace(9.5))
                            .strong()
                            .color(col),
                    );
                }
                left
            },
            |ui| {
                // `egui::Sides` lays out the right closure right-to-left, so adding
                // move -> down -> up renders visually left-to-right as `^ v <<` / `^ v >>`.
                let mut right = None;
                ui.spacing_mut().item_spacing.x = 1.0;
                let muted = Color32::from_rgb(138, 160, 178);
                let dim = Color32::from_rgb(66, 84, 98);

                let move_resp = ui
                    .add(header_btn(
                        move_glyph,
                        Color32::from_rgb(105, 227, 206),
                        22.0,
                    ))
                    .on_hover_text(&move_hint);
                move_resp.widget_info(|| {
                    egui::WidgetInfo::labeled(egui::WidgetType::Button, ui.is_enabled(), &move_hint)
                });
                if move_resp.clicked() {
                    right = Some(CardAction::MoveColumn(card));
                }

                let down_resp = ui
                    .add_enabled(
                        can_down,
                        header_btn("v", if can_down { muted } else { dim }, 16.0),
                    )
                    .on_hover_text(&down_hint);
                down_resp.widget_info(|| {
                    egui::WidgetInfo::labeled(egui::WidgetType::Button, can_down, &down_hint)
                });
                if down_resp.clicked() {
                    right = Some(CardAction::MoveDown(card));
                }

                let up_resp = ui
                    .add_enabled(
                        can_up,
                        header_btn("^", if can_up { muted } else { dim }, 16.0),
                    )
                    .on_hover_text(&up_hint);
                up_resp.widget_info(|| {
                    egui::WidgetInfo::labeled(egui::WidgetType::Button, can_up, &up_hint)
                });
                if up_resp.clicked() {
                    right = Some(CardAction::MoveUp(card));
                }
                right
            },
        );

        right_action.or(left_action)
    }

    fn render_inspector_card(
        &mut self,
        ui: &mut Ui,
        card: InspectorCard,
        snap: &InspectorSnapshot,
    ) {
        match card {
            InspectorCard::RoverStatus => self.render_card_rover_status(ui, snap),
            InspectorCard::LiveCamera => self.render_card_live_camera(ui),
            InspectorCard::ArenaCamera => self.render_card_arena_camera(ui),
            InspectorCard::LiveDisplays => self.render_card_live_displays(ui),
            InspectorCard::LiveAcoustic => self.render_card_live_acoustic(ui),
            InspectorCard::FrontTerrain => self.render_card_front_terrain(ui),
            InspectorCard::PiLandmarks => self.render_card_pi_landmarks(ui),
            InspectorCard::MapMetrics => self.render_card_map_metrics(ui, snap),
            InspectorCard::Viewpoints => self.render_card_viewpoints(ui),
            InspectorCard::PolarBrain => self.render_card_polar_brain(ui, snap),
            InspectorCard::BeliefHistory => self.render_card_belief_history(ui),
            InspectorCard::Layers => self.render_card_layers(ui),
            InspectorCard::Calibration => self.render_card_calibration(ui),
        }
    }

    fn render_card_live_displays(&mut self, ui: &mut Ui) {
        let standby_usb_off = self.live.standby.as_ref().is_some_and(|s| s.usb_vbus_off);
        if let Some(page) = crate::displays::render_rover_displays_card(
            ui,
            self.live.oled_display.as_ref(),
            self.live.console_display.as_ref(),
            standby_usb_off,
            &mut self.display_textures,
        ) {
            self.live.set_console_page(page);
        }
    }

    fn render_card_rover_status(&mut self, ui: &mut Ui, snap: &InspectorSnapshot) {
        ui.label(
            RichText::new(&snap.phase)
                .font(FontId::monospace(12.5))
                .color(Color32::from_rgb(105, 227, 206)),
        );
        ui.label(
            RichText::new(format!(
                "Chassis ({:+.2} m, {:+.2} m, {:+.1}°)",
                snap.pose.x_m, snap.pose.y_m, snap.pose.heading_deg
            ))
            .size(13.0)
            .color(Color32::from_rgb(162, 182, 199)),
        );
        if self.mode == WorkbenchMode::Playground {
            let rsnap = self.runtime.snapshot();
            let score = self.runtime.score();
            ui.label(
                RichText::new(format!(
                    "t = {:.1} s · driven {:.2} m · turned {:.0}° · true floor {:.1}% ({} false-free)",
                    rsnap.sim_time_s,
                    rsnap.actual_travel_m,
                    rsnap.actual_turn_deg,
                    score.free_coverage_ratio * 100.0,
                    score.false_free_obstacles,
                ))
                .font(FontId::monospace(11.0))
                .color(Color32::from_rgb(142, 162, 180)),
            );
            if self.layers.depth
                && let Some(obs) = self.depth_cache.current(&self.runtime)
            {
                obs.summary(ui);
            }
            if self.layers.clearance {
                depth_view::wheel_status(ui, self.runtime.room(), rsnap.pose);
                if let Some(lane) = self.runtime.room().lane {
                    depth_view::fit_gauge(ui, rsnap.pose, lane);
                }
            }
            if let Some(outcome) = rsnap.last_goal_outcome
                && outcome != GoalOutcome::InProgress
            {
                ui.label(
                    RichText::new(format!("Last goal outcome: {}", outcome.label()))
                        .font(FontId::monospace(11.0))
                        .color(Color32::from_rgb(162, 182, 199)),
                );
            }
            if let Some(veto) = rsnap.last_veto {
                ui.label(
                    RichText::new(format!("Reflex veto: {veto:?}"))
                        .font(FontId::monospace(11.5))
                        .color(Color32::from_rgb(255, 168, 112)),
                );
            }
        }
        if self.mode == WorkbenchMode::Recorded
            && let Some(rec) = &self.recorded
        {
            if !rec.current_integrated() {
                ui.label(
                    RichText::new("Map integration paused (scan recorded, not integrated)")
                        .font(FontId::monospace(11.0))
                        .color(Color32::from_rgb(255, 187, 105)),
                );
            }
            if let Some(tel) = rec.current_telemetry() {
                let gimbal = match (tel.pan_deg, tel.tilt_deg) {
                    (Some(pan), Some(tilt)) => format!("· Gimbal pan {pan:+.1}° tilt {tilt:+.1}°"),
                    _ => "· Gimbal angles unavailable".to_owned(),
                };
                ui.label(
                    RichText::new(format!("Battery {:.2} V {gimbal}", tel.v_volts))
                        .font(FontId::monospace(11.5))
                        .color(Color32::from_rgb(162, 182, 199)),
                );
                ui.label(
                    RichText::new(format!(
                        "Odom L {:.0} cm R {:.0} cm · gyro gz {} · CRC err {}",
                        tel.odl_cm,
                        tel.odr_cm,
                        tel.gz_raw,
                        rec.current_crc_errors()
                    ))
                    .font(FontId::monospace(11.0))
                    .color(Color32::from_rgb(142, 162, 180)),
                );
            }
        }
        if self.mode == WorkbenchMode::Live {
            if let Some(v_volts) = self
                .live
                .telemetry
                .map(|t| t.v_volts)
                .or_else(|| self.live.power.as_ref().map(|p| p.v_volts))
            {
                draw_battery_estimator_widget(ui, v_volts, self.live.power.as_ref());
            }
            if let Some(tel) = self.live.telemetry {
                let camera_status = if !self.live.has_gimbal() {
                    "Camera: fixed front CSI (IMX708)".to_owned()
                } else {
                    match (tel.pan_deg, tel.tilt_deg) {
                        (Some(pan), Some(tilt)) => {
                            format!("Gimbal pan {pan:+.1}° tilt {tilt:+.1}°")
                        }
                        _ if self.live.stage2_motion_enabled => {
                            format!(
                                "Gimbal {:+.0}° / {:+.0}°",
                                self.live.gimbal_pan_deg, self.live.gimbal_tilt_deg
                            )
                        }
                        _ => "Gimbal angles unavailable".to_owned(),
                    }
                };
                ui.label(
                    RichText::new(camera_status)
                        .font(FontId::monospace(11.0))
                        .color(Color32::from_rgb(162, 182, 199)),
                );
                if let Some(p) = &self.live.power {
                    let (tether_label, tether_col) = match p.tether_state {
                        moused::power::TetherState::Disconnected => (
                            "Tether: unplugged (floor armed)",
                            Color32::from_rgb(71, 240, 166),
                        ),
                        moused::power::TetherState::Connected => (
                            "Tether: connected (wheels locked)",
                            Color32::from_rgb(255, 187, 105),
                        ),
                        moused::power::TetherState::Unknown => (
                            "Tether: unknown (wheels locked)",
                            Color32::from_rgb(255, 187, 105),
                        ),
                    };
                    let cur_tether = p.tether_state;
                    ui.horizontal_wrapped(|ui| {
                        ui.label(
                            RichText::new(tether_label)
                                .font(FontId::monospace(10.5))
                                .color(tether_col),
                        );
                        if self.live.stage2_motion_enabled {
                            if cur_tether != moused::power::TetherState::Disconnected {
                                if ui
                                    .small_button("Confirm Unplugged")
                                    .on_hover_text(
                                        "Confirm the charger cable is physically unplugged so moused allows wheel moves",
                                    )
                                    .clicked()
                                {
                                    self.live.set_tether_state(
                                        moused::power::TetherState::Disconnected,
                                    );
                                }
                            } else if ui
                                .small_button("Mark Tethered")
                                .on_hover_text("Lock wheel moves while plugged into the charger")
                                .clicked()
                            {
                                self.live
                                    .set_tether_state(moused::power::TetherState::Connected);
                            }
                        }
                    });
                }
                if let Some(ev) = self
                    .live
                    .power
                    .as_ref()
                    .and_then(|p| p.recent_event.as_deref())
                {
                    ui.label(
                        RichText::new(format!("Power event: {ev}"))
                            .font(FontId::monospace(10.5))
                            .color(Color32::from_rgb(142, 162, 180)),
                    );
                }
                let clr_str = match self.live.last_lidar_clearance {
                    Some(c) if c.reflex_veto => {
                        format!(" · VETO ({:.2}m)", c.forward_clearance_m.unwrap_or(0.0))
                    }
                    Some(c) => c
                        .forward_clearance_m
                        .map_or_else(String::new, |m| format!(" · clr {m:.2}m")),
                    None => String::new(),
                };
                ui.label(
                    RichText::new(format!(
                        "Odom L {:.0} R {:.0} cm · yaw {:+.0}°/s{clr_str} · CRC {}",
                        tel.odl_cm,
                        tel.odr_cm,
                        self.live.yaw_rate_dps(),
                        self.live.crc_errors
                    ))
                    .font(FontId::monospace(11.0))
                    .color(Color32::from_rgb(142, 162, 180)),
                );
            }
            self.render_live_faults_and_health(ui);
            if let Some(note) = &self.live.saved_notice {
                ui.label(
                    RichText::new(note)
                        .font(FontId::monospace(11.0))
                        .color(Color32::from_rgb(105, 227, 206)),
                );
            }
        }
    }

    fn render_live_faults_and_health(&mut self, ui: &mut Ui) {
        let lift_latched = self.live.motion_diag.lift_latched;
        let lift_hold_active = self.live.motion_diag.lift_hold_active;
        let lift_event_id = self.live.motion_diag.lift_event_id;
        if lift_latched || lift_hold_active {
            ui.add_space(4.0);
            let (fill, border, title_col) = if lift_latched {
                (
                    Color32::from_rgb(56, 24, 28),
                    Color32::from_rgb(235, 96, 96),
                    Color32::from_rgb(255, 146, 146),
                )
            } else {
                (
                    Color32::from_rgb(54, 40, 18),
                    Color32::from_rgb(245, 180, 74),
                    Color32::from_rgb(255, 206, 118),
                )
            };
            egui::Frame::NONE
                .fill(fill)
                .corner_radius(CornerRadius::same(6))
                .inner_margin(Margin::symmetric(8, 6))
                .stroke(Stroke::new(1.2_f32, border))
                .show(ui, |ui| {
                    if lift_latched {
                        let id_str = lift_event_id
                            .map(|id| format!(" (#{id})"))
                            .unwrap_or_default();
                        ui.label(
                            RichText::new(format!("LATCHED LIFT CUTOUT{id_str}"))
                                .font(FontId::monospace(10.5))
                                .strong()
                                .color(title_col),
                        );
                        let hold_note = if lift_hold_active {
                            " Waiting for flat, stationary floor contact."
                        } else {
                            ""
                        };
                        ui.label(
                            RichText::new(format!(
                                "Motors locked after mid-motion lift. Set Mouse flat on the floor before acknowledging.{hold_note}"
                            ))
                            .font(FontId::monospace(9.8))
                            .color(Color32::from_rgb(232, 194, 194)),
                        );
                        if self.live.stage2_motion_enabled
                            && let Some(id) = lift_event_id
                        {
                            ui.add_space(3.0);
                            // B1: Bind a stable widget identity per lift event ID so a new lift
                            // arriving mid-press cannot transfer a pointer release from an older
                            // button or from Reset Map into acknowledging the new event.
                            ui.push_id(("live_acknowledge_lift", id), |ui| {
                                if ui
                                    .small_button(format!("Acknowledge Lift (#{id})"))
                                    .on_hover_text(
                                        "Send explicit POST /stop {\"acknowledge_lift\":true,\"lift_event_id\":...} once Mouse is flat and stationary (click or press Enter; Space always issues emergency STOP)",
                                    )
                                    .clicked()
                                {
                                    self.live.acknowledge_lift(id);
                                }
                            });
                        }
                    } else {
                        ui.label(
                            RichText::new("LIFT HOLD ACTIVE")
                                .font(FontId::monospace(10.5))
                                .strong()
                                .color(title_col),
                        );
                        ui.label(
                            RichText::new(
                                "Mouse was picked up while idle — waiting for flat, stationary floor contact before allowing motion.",
                            )
                            .font(FontId::monospace(9.8))
                            .color(Color32::from_rgb(236, 214, 174)),
                        );
                    }
                });
        }

        if self.live.motion_diag.pose_uncertain {
            ui.add_space(4.0);
            let reason_suffix = self
                .live
                .motion_diag
                .pose_uncertain_reason
                .as_deref()
                .map_or_else(String::new, |r| format!(" ({r})"));
            egui::Frame::NONE
                .fill(Color32::from_rgb(48, 38, 18))
                .corner_radius(CornerRadius::same(6))
                .inner_margin(Margin::symmetric(8, 6))
                .stroke(Stroke::new(1.1_f32, Color32::from_rgb(238, 178, 72)))
                .show(ui, |ui| {
                    ui.label(
                        RichText::new(format!("POSE UNCERTAIN{reason_suffix}"))
                            .font(FontId::monospace(10.5))
                            .strong()
                            .color(Color32::from_rgb(255, 206, 118)),
                    );
                    ui.label(
                        RichText::new(
                            "Mouse was lifted or relocated; occupancy map may be offset until reset. Verify retained landmarks after physical relocation.",
                        )
                        .font(FontId::monospace(9.8))
                        .color(Color32::from_rgb(232, 214, 178)),
                    );
                    if let Some(http_addr) = self.live.stage2_http_addr().map(str::to_owned) {
                        let conn_seq = self.live.connection_seq();
                        ui.add_space(3.0);
                        ui.horizontal(|ui| {
                            ui.push_id(
                                ("live_reset_server_map_clean", conn_seq, &http_addr),
                                |ui| {
                                    if ui
                                        .small_button("Clean Start (Clear All)")
                                        .on_hover_text(
                                            "Reset the Pi and local occupancy maps, clear ToF/tactile tracks and saved landmarks (POST /map/reset?keep_landmarks=0)",
                                        )
                                        .clicked()
                                    {
                                        self.live.reset_server_map_clean();
                                    }
                                },
                            );
                            ui.push_id(("live_reset_server_map", conn_seq, &http_addr), |ui| {
                                if ui
                                    .small_button("Reset Map (Keep Landmarks)")
                                    .on_hover_text(
                                        "Reset the Pi occupancy map (POST /map/reset?keep_landmarks=1) and clear pose_uncertain; verify retained landmarks after relocation",
                                    )
                                    .clicked()
                                {
                                    self.live.reset_server_map();
                                }
                            });
                        });
                    }
                });
        }

        let has_fault = self.live.motion_diag.motion_fault.is_some();
        let has_stall = self.live.motion_diag.motor_stall.is_some();
        if has_fault || has_stall {
            ui.add_space(4.0);
            egui::Frame::NONE
                .fill(Color32::from_rgb(56, 24, 28))
                .corner_radius(CornerRadius::same(6))
                .inner_margin(Margin::symmetric(8, 6))
                .stroke(Stroke::new(1.2_f32, Color32::from_rgb(235, 96, 96)))
                .show(ui, |ui| {
                    if let Some(fault) = &self.live.motion_diag.motion_fault {
                        let side = fault
                            .affected_side
                            .map(|s| format!(" ({s:?})"))
                            .unwrap_or_default();
                        ui.label(
                            RichText::new(format!(
                                "LATCHED MOTION FAULT: {}{side}",
                                fault.kind.as_str()
                            ))
                            .font(FontId::monospace(10.5))
                            .strong()
                            .color(Color32::from_rgb(255, 146, 146)),
                        );
                        if !fault.detail.is_empty() {
                            ui.label(
                                RichText::new(&fault.detail)
                                    .font(FontId::monospace(10.0))
                                    .color(Color32::from_rgb(232, 194, 194)),
                            );
                        }
                        if !fault.possible_causes.is_empty() {
                            ui.label(
                                RichText::new(format!(
                                    "Causes: {}",
                                    fault.possible_causes.join(", ")
                                ))
                                .font(FontId::monospace(9.5))
                                .color(Color32::from_rgb(214, 174, 174)),
                            );
                        }
                    }
                    if let Some(stall) = self.live.motion_diag.motor_stall {
                        ui.label(
                            RichText::new(format!(
                                "LATCHED MOTOR STALL: {} · stalls {} (rec L:{} R:{})",
                                stall.side_label(),
                                stall.stalls_total,
                                stall.recoveries_left,
                                stall.recoveries_right,
                            ))
                            .font(FontId::monospace(10.5))
                            .strong()
                            .color(Color32::from_rgb(255, 187, 105)),
                        );
                    }
                    if self.live.stage2_motion_enabled {
                        ui.add_space(3.0);
                        ui.push_id("live_acknowledge_fault_or_stall", |ui| {
                            if ui
                                .small_button("Acknowledge & Clear (POST /stop)")
                                .on_hover_text(
                                    "Inspect wheels/encoders first, then send stationary POST /stop to clear the HTTP 409 latch",
                                )
                                .clicked()
                            {
                                self.live.acknowledge_fault_or_stall();
                            }
                        });
                    }
                });
        }

        if let Some(policy) = self.live.motion_diag.effectiveness_policy.as_deref() {
            let recent_n = self.live.motion_diag.recent_effectiveness.len();
            let stop_suffix = self
                .live
                .motion_diag
                .last_stop_reason
                .as_deref()
                .map_or_else(String::new, |r| format!(" · last stop {r}"));
            ui.label(
                RichText::new(format!(
                    "Effectiveness: {policy} ({recent_n} recent){stop_suffix}"
                ))
                .font(FontId::monospace(10.5))
                .color(Color32::from_rgb(142, 162, 180)),
            );
        }

        for ev in self.live.motion_diag.recent_effectiveness.iter().take(2) {
            let col = match ev.severity {
                moused::effectiveness::EffectivenessSeverity::Critical => {
                    Color32::from_rgb(255, 128, 128)
                }
                moused::effectiveness::EffectivenessSeverity::Warn => {
                    Color32::from_rgb(255, 187, 105)
                }
            };
            let disp = ev
                .estimated_displacement_cm
                .map_or_else(String::new, |cm| format!(" · Δ{cm:.1}cm"));
            ui.label(
                RichText::new(format!(
                    "  [{:?}] {} ({}{disp})",
                    ev.severity,
                    ev.kind.as_str(),
                    ev.action.as_str()
                ))
                .font(FontId::monospace(10.0))
                .color(col),
            )
            .on_hover_text(&ev.detail);
        }

        if let Some(surf) = &self.live.motion_diag.console_surface
            && surf.is_fresh()
        {
            let surf_col = if surf.rough_active || matches!(surf.surface.as_str(), "rough" | "bump")
            {
                Color32::from_rgb(255, 192, 92)
            } else if surf.surface == "smooth" {
                Color32::from_rgb(105, 227, 206)
            } else {
                Color32::from_rgb(142, 162, 180)
            };
            let edges = if surf.rough_transitions > 0 {
                format!(" · {} rough edges", surf.rough_transitions)
            } else {
                String::new()
            };
            let mod_note = if surf.rough_active {
                " · ROUGH (~0.8× cruise)"
            } else {
                ""
            };
            ui.label(
                RichText::new(format!(
                    "Surface: {} · {} mg (EMA {:.0} mg){edges}{mod_note}",
                    surf.surface, surf.vib_rms_mg, surf.vib_ema_mg
                ))
                .font(FontId::monospace(10.2))
                .color(surf_col),
            );
        } else if self.live.motion_diag.console_connected {
            ui.label(
                RichText::new("Surface: console connected · waiting for IMU")
                    .font(FontId::monospace(10.0))
                    .color(Color32::from_rgb(122, 140, 156)),
            );
        }
        if !self.live.tactile_obstacles.is_empty() {
            ui.label(
                RichText::new(format!(
                    "Tactile bumps: {} active on map",
                    self.live.tactile_obstacles.len()
                ))
                .font(FontId::monospace(10.2))
                .color(Color32::from_rgb(255, 152, 206)),
            );
        }

        if let Some(sb) = self.live.standby.clone() {
            ui.horizontal_wrapped(|ui| {
                let (label, col) = if sb.is_standby() {
                    let dur = sb
                        .standby_for_s
                        .map_or_else(String::new, |s| format!(" ({:.0}s)", s));
                    let usb = if sb.usb_vbus_off {
                        " · USB VBUS off"
                    } else {
                        ""
                    };
                    (
                        format!("Power: STANDBY{dur}{usb}"),
                        Color32::from_rgb(138, 198, 255),
                    )
                } else {
                    let timer = if sb.idle_standby_secs == 0 {
                        "auto off".to_owned()
                    } else if let Some(rem) = sb.idle_remaining_s {
                        format!("auto in {:.0}s", rem)
                    } else {
                        format!("auto {}s", sb.idle_standby_secs)
                    };
                    (
                        format!("Power: active ({timer})"),
                        Color32::from_rgb(142, 162, 180),
                    )
                };
                ui.label(
                    RichText::new(label)
                        .font(FontId::monospace(10.5))
                        .color(col),
                );
                if sb.is_standby() {
                    if ui
                        .small_button("Wake")
                        .on_hover_text(
                            "Restore USB VBUS and resume LiDAR, depth, acoustic, and camera (~3s)",
                        )
                        .clicked()
                    {
                        self.live.set_standby(false);
                    }
                } else if ui
                    .small_button("Standby")
                    .on_hover_text(
                        "Pause USB sensors and gate Pi 5 USB VBUS to save ~1.5-2.0 W while keeping battery monitor & Wi-Fi online",
                    )
                    .clicked()
                {
                    self.live.set_standby(true);
                }
                self.draw_power_off_control(ui);
            });
        } else if self.live.stage2_http_addr().is_some() {
            ui.horizontal_wrapped(|ui| {
                self.draw_power_off_control(ui);
            });
        }

        if let Some(h) = &self.live.host_health {
            let mut host_parts = Vec::new();
            if let Some(mhz) = h.cpu_freq_mhz {
                let gov = h
                    .cpu_governor
                    .as_deref()
                    .map_or_else(String::new, |g| format!(" ({g})"));
                host_parts.push(format!("{mhz:.0}MHz{gov}"));
            }
            if let Some(cpu) = h.cpu_pct {
                host_parts.push(format!("CPU {cpu:.1}%"));
            }
            if let Some(t) = h.cpu_temp_c {
                host_parts.push(format!("{t:.1}°C"));
            }
            if let Some(rpm) = h.fan_rpm {
                host_parts.push(format!("fan {rpm}rpm"));
            }
            if !host_parts.is_empty() {
                ui.label(
                    RichText::new(format!("Pi5 {}", host_parts.join(" · ")))
                        .font(FontId::monospace(10.0))
                        .color(Color32::from_rgb(132, 152, 170)),
                );
            }

            let mut pwr_parts = Vec::new();
            if let Some(w) = h.pmic_watts {
                pwr_parts.push(format!("PMIC {w:.2}W"));
            }
            if h.ina219_overflow {
                pwr_parts.push("5V bus OVERFLOW".to_owned());
            } else if let Some(w) = h.bus_power_w {
                pwr_parts.push(format!("5V bus {w:.2}W"));
            }
            if let Some(fw) = h.esp32_fw {
                let miss = h.esp32_missed_deadlines.unwrap_or(0);
                pwr_parts.push(format!("ESP32 v{fw} (miss {miss})"));
            }
            if let (Some(st), Some(rl), Some(rr)) =
                (h.stalls_total, h.recoveries_left, h.recoveries_right)
                && (st > 0 || rl > 0 || rr > 0)
            {
                pwr_parts.push(format!("stalls {st} rec {rl}/{rr}"));
            }
            if !pwr_parts.is_empty() {
                let pwr_col = if h.ina219_overflow {
                    Color32::from_rgb(255, 187, 105)
                } else {
                    Color32::from_rgb(132, 152, 170)
                };
                ui.label(
                    RichText::new(pwr_parts.join(" · "))
                        .font(FontId::monospace(10.0))
                        .color(pwr_col),
                );
            }

            if !h.checks.is_empty() {
                let ok_count = h.checks.iter().filter(|c| c.status == "ok").count();
                let total = h.checks.len();
                let healthy = h.healthy.unwrap_or(ok_count == total);
                let (badge, col) = if healthy && h.warnings.is_empty() && h.errors.is_empty() {
                    (
                        format!("Devices: {ok_count}/{total} ok"),
                        Color32::from_rgb(71, 240, 166),
                    )
                } else if !h.errors.is_empty() {
                    (
                        format!(
                            "Devices: {ok_count}/{total} ok · {} err · {} warn",
                            h.errors.len(),
                            h.warnings.len()
                        ),
                        Color32::from_rgb(255, 118, 118),
                    )
                } else {
                    (
                        format!("Devices: {ok_count}/{total} ok · {} warn", h.warnings.len()),
                        Color32::from_rgb(255, 187, 105),
                    )
                };
                let tooltip: String = h
                    .checks
                    .iter()
                    .map(|c| format!("{}: [{}] {}", c.subsystem, c.status, c.summary))
                    .collect::<Vec<_>>()
                    .join("\n");
                ui.label(
                    RichText::new(badge)
                        .font(FontId::monospace(10.0))
                        .color(col),
                )
                .on_hover_text(tooltip);
            }
        }
    }

    fn render_card_live_acoustic(&mut self, ui: &mut Ui) {
        let ac = &self.live.acoustic;
        let Some(feat) = &ac.features else {
            if let Some(health) = &ac.health {
                ui.label(
                    RichText::new(format!(
                        "{} · {} (waiting for live acoustic stream...)",
                        health.device, health.state
                    ))
                    .font(FontId::monospace(10.5))
                    .color(Color32::from_rgb(142, 162, 180)),
                );
            } else {
                ui.label(
                    RichText::new("No live acoustic stream (--acoustic-device off or warming)")
                        .font(FontId::monospace(10.5))
                        .color(Color32::from_rgb(122, 140, 156)),
                );
            }
            return;
        };

        let delta_text = match ac.delta_rms_db {
            Some(d) => {
                let d = if d.abs() < 0.05 { 0.0 } else { d };
                format!("Δ{d:+.1}dB")
            }
            None => "warming".to_owned(),
        };
        let delta_col = match ac.delta_rms_db {
            Some(d) if d >= 10.0 => Color32::from_rgb(255, 140, 112),
            Some(d) if d >= 5.0 => Color32::from_rgb(255, 192, 105),
            Some(_) => Color32::from_rgb(105, 227, 206),
            None => Color32::from_rgb(132, 152, 170),
        };
        ui.horizontal_wrapped(|ui| {
            ui.label(
                RichText::new(format!(
                    "{} ({}) · {:.1} dBFS",
                    ac.sensor, feat.analysis_channel, feat.rms_dbfs
                ))
                .font(FontId::monospace(11.0))
                .color(Color32::from_rgb(220, 234, 245)),
            );
            ui.label(
                RichText::new(delta_text)
                    .font(FontId::monospace(10.5))
                    .strong()
                    .color(delta_col),
            );
        });

        // 5-band spectrum bar chart (SUB / LOW / MID / HI / ULTRA).
        let bands: [(&str, f64, Option<f64>); 5] = [
            ("SUB", feat.sub_db, None),
            ("LOW", feat.low_db, ac.delta_low_db),
            ("MID", feat.mid_db, ac.delta_mid_db),
            ("HI", feat.hi_db, ac.delta_hi_db),
            ("ULT", feat.ultra_db, None),
        ];
        let avail_w = ui.available_width().max(180.0);
        let (bar_rect, _) = ui.allocate_exact_size(vec2(avail_w, 82.0), Sense::hover());
        let painter = ui.painter_at(bar_rect);
        painter.rect(
            bar_rect,
            CornerRadius::same(6),
            Color32::from_rgb(12, 21, 31),
            Stroke::new(1.0_f32, Color32::from_rgb(36, 52, 66)),
            StrokeKind::Inside,
        );
        let pad_x = 8.0_f32;
        let top_y = bar_rect.top() + 14.0;
        let bot_y = bar_rect.bottom() - 22.0;
        let bar_h_max = (bot_y - top_y).max(12.0);
        let col_w = ((bar_rect.width() - pad_x * 2.0) / 5.0).max(16.0);
        for (idx, &(lbl, db, delta)) in bands.iter().enumerate() {
            let x0 = bar_rect.left() + pad_x + idx as f32 * col_w + 4.0;
            let x1 = x0 + col_w - 8.0;
            let cx = 0.5 * (x0 + x1);
            let frac = ((db + 90.0) / 80.0).clamp(0.03, 1.0) as f32;
            let fill_y = bot_y - frac * bar_h_max;
            let bar_col = if feat.clipped {
                Color32::from_rgb(235, 92, 92)
            } else if delta.is_some_and(|d| d >= 14.0) {
                Color32::from_rgb(245, 118, 102)
            } else if delta.is_some_and(|d| d >= 6.0) {
                Color32::from_rgb(255, 187, 105)
            } else {
                Color32::from_rgb(76, 212, 194)
            };
            painter.rect_filled(
                Rect::from_min_max(pos2(x0, top_y), pos2(x1, bot_y)),
                CornerRadius::same(3),
                Color32::from_rgb(22, 34, 46),
            );
            painter.rect_filled(
                Rect::from_min_max(pos2(x0, fill_y), pos2(x1, bot_y)),
                CornerRadius::same(3),
                bar_col,
            );
            painter.text(
                pos2(cx, top_y - 2.0),
                Align2::CENTER_BOTTOM,
                format!("{db:.0}"),
                FontId::monospace(9.5),
                Color32::from_rgb(174, 194, 210),
            );
            painter.text(
                pos2(cx, bot_y + 2.0),
                Align2::CENTER_TOP,
                lbl,
                FontId::monospace(9.5),
                Color32::from_rgb(142, 162, 180),
            );
            if let Some(d) = delta {
                let d_disp = if d.abs() < 0.5 { 0.0 } else { d };
                let dcol = if d >= 6.0 {
                    Color32::from_rgb(255, 187, 105)
                } else {
                    Color32::from_rgb(112, 146, 164)
                };
                painter.text(
                    pos2(cx, bot_y + 12.0),
                    Align2::CENTER_TOP,
                    format!("{d_disp:+.0}"),
                    FontId::monospace(8.5),
                    dcol,
                );
            }
        }

        // Rolling RMS & transient sparkline (~4 s history).
        ui.add_space(4.0);
        let (spark_rect, _) = ui.allocate_exact_size(vec2(avail_w, 46.0), Sense::hover());
        let sp = ui.painter_at(spark_rect);
        sp.rect(
            spark_rect,
            CornerRadius::same(6),
            Color32::from_rgb(12, 21, 31),
            Stroke::new(1.0_f32, Color32::from_rgb(36, 52, 66)),
            StrokeKind::Inside,
        );
        let s_inner = spark_rect.shrink2(vec2(6.0, 5.0));
        let map_rms_y = |db: f64| {
            let frac = ((db + 85.0) / 75.0).clamp(0.0, 1.0) as f32;
            s_inner.bottom() - frac * s_inner.height()
        };
        if let Some(base_db) = ac.health.as_ref().and_then(|h| h.baseline_rms_dbfs) {
            let by = map_rms_y(base_db);
            sp.line_segment(
                [pos2(s_inner.left(), by), pos2(s_inner.right(), by)],
                Stroke::new(1.0_f32, Color32::from_rgb(64, 108, 122)),
            );
        }
        let n = ac.history.len();
        if n >= 2 {
            let denom = (n - 1) as f32;
            let mut pts = Vec::with_capacity(n);
            for (i, pt) in ac.history.iter().enumerate() {
                let x = s_inner.left() + (i as f32 / denom) * s_inner.width();
                let y = map_rms_y(pt.rms_dbfs);
                pts.push(pos2(x, y));
                if pt.clipped {
                    sp.line_segment(
                        [pos2(x, s_inner.top()), pos2(x, s_inner.bottom())],
                        Stroke::new(1.4_f32, Color32::from_rgb(235, 88, 88)),
                    );
                } else if pt.transient {
                    sp.line_segment(
                        [pos2(x, s_inner.top()), pos2(x, s_inner.bottom())],
                        Stroke::new(1.4_f32, Color32::from_rgb(255, 182, 92)),
                    );
                } else if !pt.valid {
                    sp.line_segment(
                        [pos2(x, s_inner.top()), pos2(x, s_inner.bottom())],
                        Stroke::new(1.0_f32, Color32::from_rgb(138, 98, 62)),
                    );
                }
            }
            sp.add(egui::Shape::line(
                pts,
                Stroke::new(1.5_f32, Color32::from_rgb(105, 227, 206)),
            ));
        }

        ui.label(
            RichText::new(format!(
                "Peak {:.0} Hz (+{:.1} dB) · flux {:.2} · #{} ({} rx)",
                feat.low_mid_peak_hz,
                feat.low_mid_tonality_db,
                feat.spectral_flux,
                ac.seq,
                ac.frames_received
            ))
            .font(FontId::monospace(10.0))
            .color(Color32::from_rgb(142, 162, 180)),
        );
        if let Some(health) = &ac.health {
            let warn = health.xruns_total > 0 || ac.clipped_received > 0;
            ui.label(
                RichText::new(format!(
                    "DSP {:.0} µs (max {} µs) · xruns {} · clips {} · base {}",
                    health.dsp_us_ema,
                    health.dsp_us_max,
                    health.xruns_total,
                    ac.clipped_received,
                    health
                        .baseline_rms_dbfs
                        .map_or_else(|| "warming".to_owned(), |b| format!("{b:.1} dBFS")),
                ))
                .font(FontId::monospace(10.0))
                .color(if warn {
                    Color32::from_rgb(255, 187, 105)
                } else {
                    Color32::from_rgb(122, 144, 162)
                }),
            );
        }
    }

    fn render_card_front_terrain(&mut self, ui: &mut Ui) {
        let Some(t) = &self.live.terrain else {
            ui.label(
                RichText::new("Polling GET /terrain...")
                    .font(FontId::monospace(10.5))
                    .color(Color32::from_rgb(142, 162, 180)),
            );
            return;
        };
        if !t.available {
            ui.label(
                RichText::new(
                    t.reason
                        .as_deref()
                        .unwrap_or("Front 8x8 ToF disabled on moused (--tof none)"),
                )
                .font(FontId::monospace(10.5))
                .color(Color32::from_rgb(122, 140, 156)),
            );
            return;
        }

        if let Some(finding) = t.finding.as_deref() {
            let col = terrain_finding_color(finding);
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new(finding.to_uppercase())
                        .font(FontId::monospace(11.0))
                        .strong()
                        .color(col),
                );
                let sup = t.supported.unwrap_or(0);
                let low = t.low.unwrap_or(0);
                let raised = t.raised.unwrap_or(0);
                let sweeps = t.lidar_sweeps.unwrap_or(0);
                ui.label(
                    RichText::new(format!(
                        "{sup}/24 floor · {low} low · {raised} raised · {sweeps} sweeps"
                    ))
                    .font(FontId::monospace(10.0))
                    .color(Color32::from_rgb(162, 182, 199)),
                );
            });
            if t.nearest_low_mm.is_some() || t.delta_mm.is_some() {
                let mut parts = Vec::new();
                if let Some(near) = t.nearest_low_mm {
                    parts.push(format!("nearest low {near:.0} mm"));
                }
                if let Some(d) = t.delta_mm {
                    parts.push(format!("step Δ {d:+.0} mm"));
                }
                ui.label(
                    RichText::new(parts.join(" · "))
                        .font(FontId::monospace(10.0))
                        .color(Color32::from_rgb(255, 187, 105)),
                );
            }
        } else if let Some(reason) = t.reason.as_deref() {
            ui.label(
                RichText::new(format!("Terrain {}: {reason}", t.state))
                    .font(FontId::monospace(10.5))
                    .color(Color32::from_rgb(255, 187, 105)),
            );
        }

        // Tilt & sequence line.
        let tilt_str = match (t.pitch_deg, t.roll_deg) {
            (Some(p), Some(r)) => format!("Tilt pitch {p:+.1}° · roll {r:+.1}°"),
            _ => t
                .tilt_error
                .as_deref()
                .map_or_else(|| "Tilt n/a".to_owned(), |e| format!("Tilt: {e}")),
        };
        let meta_str = format!(
            "{} · #{} ({}ms)",
            tilt_str,
            t.seq.unwrap_or(0),
            t.age_ms.unwrap_or(0)
        );
        ui.label(RichText::new(meta_str).font(FontId::monospace(10.0)).color(
            if t.tilt_error.is_some() {
                Color32::from_rgb(255, 187, 105)
            } else {
                Color32::from_rgb(132, 152, 170)
            },
        ));

        // Live 3-frame sensor fusion status (stays active while driving even when
        // the parked 9-frame terrain estimator reports `moving`).
        if let Some(fusion) = &self.live.fusion {
            let moving = self.live.is_actively_moving();
            let (badge_col, badge_txt) = if !fusion.is_fresh(moving) {
                (
                    Color32::from_rgb(122, 140, 156),
                    "Front fusion: stale / waiting".to_owned(),
                )
            } else {
                let low_str = match fusion.nearest_tof_low_m {
                    Some(d) => format!("{} low @ {:.2}m", fusion.live_tof_low_points, d),
                    None => format!("{} low", fusion.live_tof_low_points),
                };
                let drop_str = match fusion.nearest_tof_drop_m {
                    Some(d) => format!("{} drop @ {:.2}m", fusion.live_tof_drop_points, d),
                    None => format!("{} drop", fusion.live_tof_drop_points),
                };
                let tilt_mode = if fusion.live_tof_tilt_applied {
                    "tilt live"
                } else {
                    "tilt fallback"
                };
                let col = if fusion.live_tof_drop_points > 0 {
                    Color32::from_rgb(255, 112, 112)
                } else if fusion.live_tof_low_points > 0 {
                    Color32::from_rgb(255, 192, 92)
                } else {
                    Color32::from_rgb(105, 227, 206)
                };
                let tactile_suffix = if self.live.tactile_obstacles.is_empty() {
                    String::new()
                } else {
                    format!(" · {} tactile", self.live.tactile_obstacles.len())
                };
                (
                    col,
                    format!(
                        "Front fusion: {low_str} · {drop_str} · {} tracked{tactile_suffix} · {tilt_mode}",
                        fusion.tracked_low_obstacles
                    ),
                )
            };
            ui.label(
                RichText::new(badge_txt)
                    .font(FontId::monospace(10.0))
                    .color(badge_col),
            );
            if fusion.rear_tof_available
                || self.live.rear_terrain.as_ref().is_some_and(|r| r.available)
            {
                let (r_col, r_txt) = if !fusion.is_rear_fresh(moving) {
                    (
                        Color32::from_rgb(122, 140, 156),
                        "Rear fusion: stale / waiting".to_owned(),
                    )
                } else {
                    let low_str = match fusion.nearest_rear_tof_low_m {
                        Some(d) => format!("{} low @ {:.2}m", fusion.rear_tof_low_points, d),
                        None => format!("{} low", fusion.rear_tof_low_points),
                    };
                    let drop_str = match fusion.nearest_rear_tof_drop_m {
                        Some(d) => format!("{} drop @ {:.2}m", fusion.rear_tof_drop_points, d),
                        None => format!("{} drop", fusion.rear_tof_drop_points),
                    };
                    let tilt_mode = if fusion.rear_tof_tilt_applied {
                        "tilt live"
                    } else {
                        "tilt fallback"
                    };
                    let col = if fusion.rear_tof_drop_points > 0 {
                        Color32::from_rgb(255, 112, 112)
                    } else if fusion.rear_tof_low_points > 0 {
                        Color32::from_rgb(255, 192, 92)
                    } else {
                        Color32::from_rgb(105, 212, 232)
                    };
                    (
                        col,
                        format!("Rear fusion: {low_str} · {drop_str} · {tilt_mode}"),
                    )
                };
                ui.label(
                    RichText::new(r_txt)
                        .font(FontId::monospace(10.0))
                        .color(r_col),
                );
            }
        }

        // Front 8x8 ToF depth heatmap with cell-class border overlays.
        ui.add_space(4.0);
        draw_tof_heatmap_grid(ui, &t.raw_mm, &t.cell_kinds, 276.0);
        ui.label(
            RichText::new("Borders: teal floor · amber low · ice raised · red drop (mm)")
                .font(FontId::monospace(9.5))
                .color(Color32::from_rgb(112, 134, 152)),
        );

        // Optional Rear 8x8 ToF heatmap when a rear ToF sensor is active on moused.
        if let Some(rt) = self.live.rear_terrain.as_ref().filter(|r| r.available) {
            ui.add_space(6.0);
            let moving = self.live.is_actively_moving();
            let eff_age = rt.effective_age_ms().unwrap_or(0);
            let fresh = rt.is_fresh(moving);
            let (lbl, lbl_col) = if !rt.valid {
                (
                    format!("Rear 8×8 ToF · INVALID ({eff_age}ms)"),
                    Color32::from_rgb(255, 187, 105),
                )
            } else if !fresh {
                (
                    format!("Rear 8×8 ToF · STALE ({eff_age}ms)"),
                    Color32::from_rgb(142, 160, 176),
                )
            } else {
                (
                    format!("Rear 8×8 ToF · #{} ({eff_age}ms)", rt.seq.unwrap_or(0)),
                    Color32::from_rgb(122, 206, 224),
                )
            };
            ui.label(
                RichText::new(lbl)
                    .font(FontId::monospace(10.0))
                    .color(lbl_col),
            );
            let kinds = if fresh {
                rt.cell_kinds
            } else {
                [[TerrainCellKind::None; 8]; 8]
            };
            draw_tof_heatmap_grid(ui, &rt.raw_mm, &kinds, 236.0);
        }
    }

    fn render_card_live_camera(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.live.camera_enabled, "Stream video");
            if self.live.camera_enabled && self.live.camera_fps > 0.1 {
                ui.label(
                    RichText::new(format!("{:.1} fps", self.live.camera_fps))
                        .font(FontId::monospace(10.5))
                        .color(Color32::from_rgb(71, 240, 166)),
                );
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let rot_label = format!("Rot {}°", self.inspector_layout.camera_rotation_deg);
                if ui
                    .small_button(rot_label)
                    .on_hover_text(
                        "Rotate live camera display 90° clockwise (desktop-side, persisted in layout)",
                    )
                    .clicked()
                {
                    let deg = self.inspector_layout.cycle_camera_rotation_cw();
                    self.persist_inspector_layout("camera_rotation");
                    self.logger
                        .record("live_camera_rotation", json!({"deg": deg}));
                }
                if !self.live.has_gimbal() {
                    ui.label(
                        RichText::new("Fixed CSI")
                            .font(FontId::monospace(10.5))
                            .color(Color32::from_rgb(142, 162, 180)),
                    );
                } else if self.live.stage2_motion_enabled {
                    ui.label(
                        RichText::new(format!(
                            "P {:+.0}° T {:+.0}°",
                            self.live.gimbal_pan_deg, self.live.gimbal_tilt_deg
                        ))
                        .font(FontId::monospace(10.5))
                        .color(Color32::from_rgb(142, 162, 180)),
                    );
                }
            });
        });
        if self.live.camera_enabled {
            if let Some(tex) = &self.live_camera_texture {
                let [tw, th] = tex.size();
                let aspect = (tw.max(1) as f32) / (th.max(1) as f32);
                let max_w = ui.available_width().max(120.0_f32);
                let max_h = if aspect < 1.0 { 280.0_f32 } else { 230.0_f32 };
                let (w, h) = if max_w / max_h > aspect {
                    (max_h * aspect, max_h)
                } else {
                    (max_w, max_w / aspect)
                };
                ui.vertical_centered(|ui| {
                    ui.image(egui::load::SizedTexture::new(tex.id(), vec2(w, h)));
                });
            } else if let Some(err) = &self.live.camera_error {
                ui.label(
                    RichText::new(err)
                        .font(FontId::monospace(10.5))
                        .color(Color32::from_rgb(255, 168, 112)),
                );
            } else {
                ui.label(
                    RichText::new("Warming up rover camera...")
                        .font(FontId::monospace(10.5))
                        .color(Color32::from_rgb(142, 162, 180)),
                );
            }
        } else {
            ui.label(
                RichText::new("Camera paused (rover stops camera stream after 10 s)")
                    .font(FontId::monospace(10.5))
                    .color(Color32::from_rgb(122, 140, 156)),
            );
        }
    }

    fn render_card_arena_camera(&mut self, ui: &mut Ui) {
        let st = self.arena_cam.status();
        let mut stream_enabled = st.stream_enabled;
        let mut allow_mouse = st.allow_agent_view;
        ui.horizontal_wrapped(|ui| {
            if ui
                .checkbox(&mut stream_enabled, "Stream")
                .on_hover_text("Stream overhead arena camera via local mouse-arena --frames")
                .changed()
            {
                self.arena_cam.set_stream_enabled(stream_enabled);
                self.logger
                    .record("arena_cam_stream_toggle", json!({"enabled": stream_enabled}));
            }
            if ui
                .checkbox(&mut allow_mouse, "Allow Mouse")
                .on_hover_text(
                    "Allow Mouse Chat to call look_arena and see itself from the overhead arena camera",
                )
                .changed()
            {
                self.arena_cam.set_allow_agent_view(allow_mouse);
                self.logger.record(
                    "arena_cam_allow_mouse_toggle",
                    json!({"enabled": allow_mouse}),
                );
            }
            if st.mocked {
                ui.label(
                    RichText::new("MOCK")
                        .font(FontId::monospace(10.5))
                        .color(Color32::from_rgb(105, 227, 206)),
                );
            } else if st.stale {
                ui.label(
                    RichText::new("STALE")
                        .font(FontId::monospace(10.5))
                        .color(Color32::from_rgb(255, 168, 112)),
                );
            } else if st.stream_enabled && st.fps > 0.1 {
                ui.label(
                    RichText::new(format!("{:.1} fps", st.fps))
                        .font(FontId::monospace(10.5))
                        .color(Color32::from_rgb(71, 240, 166)),
                );
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .small_button("Main view")
                    .on_hover_text("Show the overhead Arena Camera in the main viewport")
                    .clicked()
                {
                    self.live_fpv_source = LiveFpvSource::Arena;
                    if self.viewport_mode == ViewportMode::Map {
                        self.viewport_mode = ViewportMode::Split;
                    }
                    self.logger
                        .record("live_fpv_source_change", json!({"source": "Arena"}));
                }
            });
        });

        if !st.available {
            ui.label(
                RichText::new("mouse-arena helper not found (install ~/.local/bin/mouse-arena)")
                    .font(FontId::monospace(10.5))
                    .color(Color32::from_rgb(142, 162, 180)),
            );
            return;
        }

        if st.stream_enabled || st.mocked {
            if let Some(tex) = &self.arena_camera_texture {
                let [tw, th] = tex.size();
                let aspect = (tw.max(1) as f32) / (th.max(1) as f32);
                let max_w = ui.available_width().max(120.0_f32);
                let max_h = 220.0_f32;
                let (w, h) = if max_w / max_h > aspect {
                    (max_h * aspect, max_h)
                } else {
                    (max_w, max_w / aspect)
                };
                let clicked = ui
                    .vertical_centered(|ui| {
                        ui.add(
                            egui::Image::new(egui::load::SizedTexture::new(tex.id(), vec2(w, h)))
                                .sense(Sense::click()),
                        )
                        .on_hover_text("Click to show Arena Camera in main viewport")
                        .clicked()
                    })
                    .inner;
                if clicked {
                    self.live_fpv_source = LiveFpvSource::Arena;
                    if self.viewport_mode == ViewportMode::Map {
                        self.viewport_mode = ViewportMode::Split;
                    }
                }
                if let Some(err) = &st.error {
                    ui.label(
                        RichText::new(err)
                            .font(FontId::monospace(10.5))
                            .color(Color32::from_rgb(255, 168, 112)),
                    );
                }
            } else if let Some(err) = &st.error {
                ui.label(
                    RichText::new(err)
                        .font(FontId::monospace(10.5))
                        .color(Color32::from_rgb(255, 168, 112)),
                );
            } else {
                ui.label(
                    RichText::new("Connecting to overhead arena camera...")
                        .font(FontId::monospace(10.5))
                        .color(Color32::from_rgb(142, 162, 180)),
                );
            }
        } else {
            let note = if st.allow_agent_view {
                "Arena stream paused (Mouse look_arena uses on-demand snapshot)"
            } else {
                "Arena stream paused (Mouse look_arena disabled)"
            };
            ui.label(
                RichText::new(note)
                    .font(FontId::monospace(10.5))
                    .color(Color32::from_rgb(122, 140, 156)),
            );
        }
    }

    fn render_card_pi_landmarks(&mut self, ui: &mut Ui) {
        let landmarks: Vec<_> = self
            .live
            .landmarks
            .iter()
            .map(|lm| {
                let (brg, range) = self.live.landmark_relative_polar(lm);
                let desktop_xy = self.live.landmark_desktop_xy(lm);
                (lm.clone(), brg, range, desktop_xy)
            })
            .collect();
        let mut ask_action: Option<(String, ChatMapPin)> = None;
        for (lm, brg, range, desktop_xy) in landmarks {
            let (badge, col) = if lm.low_obstacle {
                ("! LOW", Color32::from_rgb(255, 112, 112))
            } else {
                ("★", Color32::from_rgb(255, 206, 92))
            };
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new(format!("{badge} {}", lm.name))
                        .font(FontId::monospace(11.0))
                        .strong()
                        .color(col),
                );
                ui.label(
                    RichText::new(format!("[{}] {:.2}m ({:+.0}°)", lm.kind, range, brg))
                        .font(FontId::monospace(10.5))
                        .color(Color32::from_rgb(156, 176, 194)),
                );
                if ui
                    .small_button("Ask")
                    .on_hover_text("Open Operator Chat with this landmark pre-filled")
                    .clicked()
                {
                    ask_action = Some((
                        format!(
                            "Inspect or navigate to landmark \"{}\" (world x_m={:+.2}, y_m={:+.2}, {range:.2} m away at {brg:+.0}°).",
                            lm.name, lm.x_m, lm.y_m
                        ),
                        ChatMapPin {
                            label: format!("Chat: {}", lm.name),
                            desktop_xy,
                            pi_xy: (lm.x_m, lm.y_m),
                        },
                    ));
                }
            });
            if !lm.note.is_empty() {
                ui.label(
                    RichText::new(format!("   {}", lm.note))
                        .size(10.5_f32)
                        .color(Color32::from_rgb(132, 152, 170)),
                );
            }
        }
        if let Some((prompt, pin)) = ask_action {
            let ctx = ui.ctx().clone();
            self.send_map_pick_to_chat(&ctx, prompt, Some(pin));
        }
    }

    fn render_card_map_metrics(&self, ui: &mut Ui, snap: &InspectorSnapshot) {
        if self.mode == WorkbenchMode::Playground
            && self.click_drive
            && let Some(r) = self.runtime.localization()
        {
            self.time_machine.pose_panel(ui, &self.runtime, r);
            ui.collapsing("Map metrics", |ui| Self::map_counts(ui, snap));
        } else {
            Self::map_counts(ui, snap);
        }
    }

    fn map_counts(ui: &mut Ui, snap: &InspectorSnapshot) {
        let free_m2 = snap.metrics.counts.free as f64 * snap.cell_m * snap.cell_m;
        let known_pct = 100.0 * (snap.metrics.counts.free + snap.metrics.counts.occupied) as f64
            / snap.total_cells.max(1) as f64;

        ui.columns(2, |cols| {
            metric_card(
                &mut cols[0],
                "Known free",
                &format!("{free_m2:.2} m²"),
                &format!("{} cells ({known_pct:.0}% grid)", snap.metrics.counts.free),
                Color32::from_rgb(105, 227, 206),
            );
            cols[0].add_space(8.0);
            metric_card(
                &mut cols[0],
                "Frontiers",
                &format!("{}", snap.metrics.frontiers),
                "Free bordering unknown",
                Color32::from_rgb(255, 187, 105),
            );

            metric_card(
                &mut cols[1],
                "Occupied walls",
                &format!("{} cells", snap.metrics.counts.occupied),
                &format!("{} unknown", snap.metrics.counts.unknown),
                Color32::from_rgb(237, 245, 252),
            );
            cols[1].add_space(8.0);
            metric_card(
                &mut cols[1],
                "Cleared obstacles",
                &format!("{} cells", snap.metrics.cleared_obstacles),
                "Occupied -> Free updates",
                Color32::from_rgb(71, 240, 166),
            );
        });

        ui.add_space(6.0);
        ui.label(
            RichText::new(format!(
                "Last scan: {} hits · {} masked · {} missing",
                snap.metrics.last_scan.hits,
                snap.metrics.last_scan.masked,
                snap.metrics.last_scan.missing
            ))
            .font(FontId::monospace(11.0))
            .color(Color32::from_rgb(162, 182, 199)),
        );
    }

    fn render_card_viewpoints(&mut self, ui: &mut Ui) {
        if self.mode == WorkbenchMode::Playground && self.click_drive {
            if let Some(m) = self.runtime.mission() {
                crate::missions::inspector(ui, m, self.runtime.pose());
            }
            crate::drive::inspector(ui, &self.runtime, self.drive_arcs);
            return;
        }
        let cand_out = render_candidates_panel(
            ui,
            &self.cached_candidates,
            self.policy,
            self.selected_candidate,
            self.mode == WorkbenchMode::Playground,
        );
        if let Some(new_policy) = cand_out.policy_changed {
            self.policy = new_policy;
            self.runtime.execute(RuntimeCommand::SetPolicy(new_policy));
            self.selected_candidate = 0;
            self.refresh_candidates();
        }
        if let Some(sel) = cand_out.select_idx {
            self.selected_candidate = sel;
        }
        if let Some(go_idx) = cand_out.dispatch_idx {
            self.dispatch_playground_candidate(go_idx);
        }
    }

    fn render_card_polar_brain(&self, ui: &mut Ui, snap: &InspectorSnapshot) {
        if self.mode == WorkbenchMode::Playground {
            let ctrl = self.runtime.snapshot().controller;
            let desc = if self.runtime.driving() {
                "Active controller · Mouse C local steering"
            } else {
                match ctrl {
                    NavControllerKind::Scripted => {
                        "Active controller: Scripted polar follower + Reflex"
                    }
                    NavControllerKind::Learned => {
                        "Active controller: Learned 111->32->16->2 MLP + Reflex"
                    }
                }
            };
            ui.label(
                RichText::new(desc)
                    .font(FontId::monospace(11.0))
                    .color(Color32::from_rgb(105, 227, 206)),
            );
        }
        let mut goal_xy = self
            .runtime
            .active_goal()
            .filter(|_| self.mode == WorkbenchMode::Playground)
            .or_else(|| self.cached_candidates.get(self.selected_candidate))
            .map(|c| (c.pose.x_m, c.pose.y_m));
        if self.mode == WorkbenchMode::Playground && self.click_drive {
            goal_xy = self
                .runtime
                .drive_frame()
                .and_then(|f| f.aim.map(Into::into));
        }
        let active_samples: &[Sample] = match self.mode {
            WorkbenchMode::Playground => self.runtime.last_samples(),
            WorkbenchMode::Live => self.live.last_samples(),
            _ => self
                .active_timeline()
                .and_then(TimelinePlayer::current_frame)
                .map_or(&[], |f| f.samples.as_slice()),
        };
        let active_mount = self.active_mount().clone();
        let pose = if self.mode == WorkbenchMode::Playground {
            self.runtime.navigation_pose()
        } else {
            snap.pose
        };
        let polar_obs = PolarObservation::from_scan(pose, &active_mount, active_samples, goal_xy);
        render_polar_ring(ui, &polar_obs);
    }

    fn render_card_belief_history(&self, ui: &mut Ui) {
        self.render_history_chart(ui);
    }

    fn render_card_layers(&mut self, ui: &mut Ui) {
        if !self.showing_3d_world() || self.sensor_camera_view == SensorCameraView::FirstPerson {
            self.layers.controls(ui);
            ui.separator();
        }
        ui.checkbox(&mut self.show_candidates, "Candidate viewpoints (A/B/C)");
        ui.checkbox(&mut self.show_changes, "Highlight recent & cleared changes");
        ui.checkbox(&mut self.show_frontiers, "Frontier cells (amber)");
        ui.checkbox(&mut self.show_hits, "Current scan hits (teal)");
        ui.checkbox(&mut self.show_rays, "Laser ray fan");
        ui.checkbox(&mut self.show_mask_wedge, "Rear gimbal blind wedge");
        ui.checkbox(&mut self.show_trail, "Rover trajectory trail");
        if self.mode == WorkbenchMode::Live {
            ui.checkbox(
                &mut self.show_landmarks,
                format!(
                    "Pi landmarks & low obstacles ({})",
                    self.live.landmarks.len()
                ),
            );
            let moving = self.live.is_actively_moving();
            let live_pts = self.live.fusion.as_ref().map_or(0, |f| {
                let front = if f.is_fresh(moving) {
                    f.low_points_body_m.len() + f.drop_points_body_m.len()
                } else {
                    0
                };
                let rear = if f.is_rear_fresh(moving) {
                    f.rear_low_points_body_m.len() + f.rear_drop_points_body_m.len()
                } else {
                    0
                };
                front + rear
            });
            let tactile_suffix = if self.live.tactile_obstacles.is_empty() {
                String::new()
            } else {
                format!(" · {} tactile", self.live.tactile_obstacles.len())
            };
            ui.checkbox(
                &mut self.show_fusion,
                format!(
                    "Fused ToF hazards & tracks ({live_pts} live · {} tracked{tactile_suffix})",
                    self.live.tracked_low_obstacles.len()
                ),
            );
        }
        ui.checkbox(
            self.chat_dock.show_overlays_mut(),
            "Chat routes, surveys & pins",
        );
        if !matches!(self.mode, WorkbenchMode::Recorded | WorkbenchMode::Live) {
            ui.checkbox(&mut self.show_truth, "True world walls & boxes");
        }
    }

    fn render_card_calibration(&mut self, ui: &mut Ui) {
        if self.mode == WorkbenchMode::Live
            && (self.live.sensor_rig() == mouse_sim::rig::SensorRig::Centered
                || *self.active_mount() == mouse_sim::rig::SensorRig::Centered.lidar())
        {
            ui.label("Pi calibration · centered LD19");
            ui.label("Forward 90° · no gimbal mask");
            return;
        }
        let playground = self.mode == WorkbenchMode::Playground;
        let mut mount = if playground {
            self.runtime.estimated_mount().clone()
        } else {
            self.mount.clone()
        };
        let mut changed = false;
        if playground && self.runtime.physical_mount() == &SensorRig::Centered.lidar() {
            ui.label("D03 · 90° forward · 360° scan");
        } else {
            let mut masked = !mount.masked_raw_deg.is_empty();
            if ui
                .checkbox(&mut masked, "Mask rear gimbal [66°, 148°)")
                .changed()
            {
                mount.masked_raw_deg = if !masked {
                    Vec::new()
                } else if playground {
                    self.runtime.physical_mount().masked_raw_deg.clone()
                } else {
                    self.saved_mask.clone()
                };
                changed = true;
            }
        }
        let mut offset_cm = (mount.forward_offset_m * 100.0) as f32;
        ui.horizontal(|ui| {
            ui.label("Forward offset:");
            if ui
                .add(egui::Slider::new(&mut offset_cm, 0.0..=12.0).suffix(" cm"))
                .changed()
            {
                mount.forward_offset_m = f64::from(offset_cm) / 100.0;
                changed = true;
            }
        });
        if playground
            && mount != *self.runtime.physical_mount()
            && ui.small_button("Use physical calibration").clicked()
        {
            mount = self.runtime.physical_mount().clone();
            changed = true;
        }
        if changed {
            self.set_estimated_mount(mount);
        }
    }

    fn render_history_chart(&self, ui: &mut Ui) {
        let (series, cursor_idx, cell_m) = match self.mode {
            WorkbenchMode::Playground => (
                self.runtime.series(),
                self.runtime.series().len().saturating_sub(1),
                self.runtime.grid().cell_m(),
            ),
            WorkbenchMode::Live => (
                self.live.series.as_slice(),
                self.live.series.len().saturating_sub(1),
                self.live.grid().cell_m(),
            ),
            _ => {
                let tl = self.active_timeline().unwrap();
                (
                    tl.series(),
                    tl.current_step().saturating_sub(1),
                    tl.grid().cell_m(),
                )
            }
        };

        let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 78.0), Sense::hover());
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, CornerRadius::same(6), Color32::from_rgb(10, 17, 24));
        painter.rect_stroke(
            rect,
            CornerRadius::same(6),
            Stroke::new(1.0_f32, Color32::from_rgb(36, 52, 66)),
            StrokeKind::Inside,
        );
        if series.len() < 2 {
            return;
        }

        let inner = rect.shrink2(vec2(8.0, 10.0));
        let area = cell_m * cell_m;
        let max_free = series
            .iter()
            .map(|s| s.counts.free as f64 * area)
            .fold(1.0_f64, f64::max);
        let max_occ = series
            .iter()
            .map(|s| s.counts.occupied.max(s.cleared_obstacles * 4))
            .max()
            .unwrap_or(1)
            .max(1) as f64;

        let x_of = |i: usize| inner.left() + inner.width() * (i as f32 / (series.len() - 1) as f32);
        let free_pts: Vec<Pos2> = series
            .iter()
            .enumerate()
            .map(|(i, s)| {
                let y_norm = ((s.counts.free as f64 * area) / max_free) as f32;
                pos2(x_of(i), inner.bottom() - y_norm * inner.height())
            })
            .collect();
        let occ_pts: Vec<Pos2> = series
            .iter()
            .enumerate()
            .map(|(i, s)| {
                let y_norm = (s.counts.occupied as f64 / max_occ) as f32;
                pos2(x_of(i), inner.bottom() - y_norm * inner.height())
            })
            .collect();
        let clr_pts: Vec<Pos2> = series
            .iter()
            .enumerate()
            .map(|(i, s)| {
                let y_norm = ((s.cleared_obstacles * 4) as f64 / max_occ).min(1.0) as f32;
                pos2(x_of(i), inner.bottom() - y_norm * inner.height())
            })
            .collect();

        painter.add(egui::Shape::line(
            free_pts,
            Stroke::new(1.8_f32, Color32::from_rgb(105, 227, 206)),
        ));
        painter.add(egui::Shape::line(
            occ_pts,
            Stroke::new(1.4_f32, Color32::from_rgb(220, 233, 245)),
        ));
        if series.iter().any(|s| s.cleared_obstacles > 0) {
            painter.add(egui::Shape::line(
                clr_pts,
                Stroke::new(1.6_f32, Color32::from_rgb(71, 240, 166)),
            ));
        }

        let cx = x_of(cursor_idx.min(series.len() - 1));
        painter.line_segment(
            [pos2(cx, rect.top() + 2.0), pos2(cx, rect.bottom() - 2.0)],
            Stroke::new(1.2_f32, Color32::from_rgb(255, 187, 105)),
        );

        ui.horizontal(|ui| {
            for (label, color) in [
                ("Free m²", Color32::from_rgb(105, 227, 206)),
                ("Occupied", Color32::from_rgb(220, 233, 245)),
                ("Cleared", Color32::from_rgb(71, 240, 166)),
            ] {
                let (swatch, _) = ui.allocate_exact_size(vec2(10.0, 3.0), Sense::hover());
                ui.painter()
                    .rect_filled(swatch, CornerRadius::same(1), color);
                ui.label(RichText::new(label).size(11.0).color(color));
                ui.add_space(6.0);
            }
        });
    }

    fn build_grid_image(&self) -> ColorImage {
        let (grid, frontiers) = match self.mode {
            WorkbenchMode::Playground => (self.runtime.grid(), self.runtime.frontiers()),
            WorkbenchMode::Live => (self.live.grid(), self.live.frontiers.as_slice()),
            _ => {
                let tl = self.active_timeline().unwrap();
                (tl.grid(), tl.frontiers())
            }
        };
        let cols = grid.cols();
        let rows = grid.rows();
        let mut is_frontier = vec![false; cols * rows];
        if self.show_frontiers {
            for &(c, r) in frontiers {
                is_frontier[r * cols + c] = true;
            }
        }

        let mut pixels = vec![Color32::from_rgb(14, 25, 35); cols * rows];
        for row in 0..rows {
            let img_y = rows - 1 - row;
            for col in 0..cols {
                let state = grid.state(col, row);
                let conf = grid.confidence(col, row);
                let age = grid.change_age(col, row);
                let color = match state {
                    CellState::Unknown => {
                        if conf.abs() > 0.04 {
                            Color32::from_rgb(19, 32, 44)
                        } else {
                            Color32::from_rgb(14, 25, 35)
                        }
                    }
                    CellState::Free => {
                        if is_frontier[row * cols + col] {
                            Color32::from_rgb(226, 160, 74)
                        } else if self.show_changes && grid.cleared_obstacle(col, row) {
                            let fresh = age.map_or(0.0, |a| (1.0 - a as f32 / 14.0).max(0.0));
                            lerp_color(
                                Color32::from_rgb(35, 118, 92),
                                Color32::from_rgb(82, 245, 174),
                                fresh,
                            )
                        } else {
                            let base = lerp_color(
                                Color32::from_rgb(21, 44, 56),
                                Color32::from_rgb(30, 70, 88),
                                (-conf).clamp(0.0, 1.0),
                            );
                            if self.show_changes
                                && let Some(a) = age
                                && a <= 8
                            {
                                lerp_color(
                                    base,
                                    Color32::from_rgb(64, 156, 172),
                                    1.0 - a as f32 / 9.0,
                                )
                            } else {
                                base
                            }
                        }
                    }
                    CellState::Occupied => {
                        let base = lerp_color(
                            Color32::from_rgb(115, 138, 158),
                            Color32::from_rgb(238, 246, 253),
                            conf.clamp(0.0, 1.0),
                        );
                        if self.show_changes
                            && let Some(a) = age
                            && a <= 8
                        {
                            lerp_color(base, Color32::from_rgb(255, 176, 98), 1.0 - a as f32 / 9.0)
                        } else {
                            base
                        }
                    }
                };
                pixels[img_y * cols + col] = color;
            }
        }
        ColorImage {
            size: [cols, rows],
            source_size: vec2(cols as f32, rows as f32),
            pixels,
        }
    }

    fn build_fpv_overlay(&mut self) -> FpvOverlayState {
        let mut overlay = self.base_fpv_overlay();
        if overlay.camera_view == SensorCameraView::Orbit {
            overlay.gimbal_pan_deg = self.orbit.azimuth_deg;
            overlay.gimbal_tilt_deg = -self.orbit.elevation_deg;
        }
        let mut inspection = Inspection {
            layers: self.layers,
            orbit: self.orbit,
            motion: (overlay.v_mps, overlay.omega_rps),
            ..Default::default()
        };
        let rig = if *self.active_mount() == SensorRig::Centered.lidar() {
            SensorRig::Centered
        } else {
            SensorRig::Original
        };
        let mut optics = Optics::for_rig(rig);
        optics.laser = self.active_mount().clone();
        match self.mode {
            WorkbenchMode::Live => {
                optics.laser = self.live.sensor_rig().lidar();
                optics.height_m = self.live.sensor_rig().laser_height_mm() * 0.001;
                optics.front = Some(self.live.depth_mount());
                optics.rear = self.live.rear_depth_mount();
                optics.camera = self.live.camera_geometry();
                if self.live.has_gimbal() {
                    optics.camera.yaw_deg += f64::from(self.live.gimbal_pan_deg);
                    optics.camera.base_pitch_deg += f64::from(self.live.gimbal_tilt_deg);
                }
                inspection.scan_pose = self.live.point().scan().map(|scan| scan.pose);
                inspection.scan_age_s = self.live.lidar_age_ms().unwrap_or(0) as f64 * 0.001;
                if !self.live.is_connected() {
                    inspection.motion = (0., 0.);
                } else if self.live.is_live_driving()
                    || self.cockpit_cmd.v_mps.abs() > 1e-4
                    || self.cockpit_cmd.omega_rps.abs() > 1e-4
                {
                    inspection.motion = (self.cockpit_cmd.v_mps, self.cockpit_cmd.omega_rps);
                }
                if self.layers.reflex {
                    inspection.explanation = Explanation::live(
                        &self.live,
                        overlay.forward_clearance_m,
                        inspection.motion,
                    );
                }
            }
            WorkbenchMode::Playground => {
                let snap = self.runtime.snapshot();
                let physical = self.runtime.physical_mount();
                inspection.destination = self
                    .runtime
                    .drive_frame()
                    .cloned()
                    .map(|d| (d, self.drive_arcs));
                optics = if *physical == SensorRig::Centered.lidar() {
                    Optics::d03()
                } else {
                    Optics::for_rig(SensorRig::Original)
                };
                optics.laser = physical.clone();
                overlay.camera_geom = optics.camera;
                if self.layers.depth {
                    inspection.depth = self.depth_cache.current(&self.runtime);
                }
                if self.runtime.room().lane.is_some() {
                    inspection.support = Some(self.runtime.room().supports(overlay.pose));
                    inspection.scan_support =
                        Some(self.runtime.room().supports(self.runtime.last_scan_pose()));
                }
                inspection.scan_pose = Some(self.runtime.last_scan_pose());
                inspection.scan_age_s = snap.scan_age_s;
                if let Some(stop) = snap.reflex_stop.filter(|_| self.runtime.is_active()) {
                    let (l, r) = stop.requested_wheels;
                    inspection.motion = (0.5 * (l + r), (l - r) / TRACK_WIDTH_M);
                    if self.layers.reflex {
                        inspection.explanation =
                            Some(Explanation::simulated(stop, optics.height_m));
                    }
                } else if self.layers.reflex
                    && let Some((pose, bin, age)) = self.soft_limit
                {
                    inspection.explanation = Some(Explanation::laser(
                        "front LiDAR",
                        pose,
                        Some(bin),
                        age,
                        optics.height_m,
                        overlay.reflex_veto,
                    ));
                }
                if self.playground_reflex_scale < 1.0 {
                    inspection.motion = (self.cockpit_cmd.v_mps, self.cockpit_cmd.omega_rps);
                }
            }
            _ => {
                inspection.motion = (0., 0.);
            }
        }
        // Keep the cause readable after key-up. A past stop never leaves a
        // marker attached to a world point that may already have changed.
        if !self.layers.reflex || (self.mode == WorkbenchMode::Live && !self.live.is_connected()) {
            self.last_stop = None;
        } else if let Some(report) = &inspection.explanation {
            self.last_stop = report
                .veto
                .then(|| (self.mode, Instant::now(), report.as_history()));
        } else if let Some((mode, _, report)) = &self.last_stop {
            if *mode == self.mode
                && inspection.motion.0.abs() < 1e-4
                && inspection.motion.1.abs() < 1e-4
            {
                inspection.explanation = Some(report.clone());
            } else {
                self.last_stop = None;
            }
        }
        inspection.optics = Some(optics);
        overlay.inspection = inspection;
        overlay
    }

    fn base_fpv_overlay(&self) -> FpvOverlayState {
        if self.mode == WorkbenchMode::Live {
            let ts = &self.live.teleop_status;
            let connected = self.live.is_connected();
            let ts_fresh = connected && ts.is_fresh();
            let roaming = self.live.is_roaming();
            let manual_active = self.live.is_live_driving()
                || self.cockpit_cmd.v_mps.abs() > 1e-4
                || self.cockpit_cmd.omega_rps.abs() > 1e-4;
            let (v_mps, omega_rps, reflex_scale) = if !connected {
                (0., 0., 1.)
            } else if roaming && !manual_active {
                let v = self
                    .live
                    .telemetry
                    .map_or(0.0, |t| 0.5 * (t.l_mps + t.r_mps));
                let w = self.live.yaw_rate_dps().to_radians();
                (v, w, 1.0)
            } else if ts_fresh {
                (ts.applied_v_mps, ts.applied_omega_rps, ts.reflex_scale)
            } else {
                (self.cockpit_cmd.v_mps, self.cockpit_cmd.omega_rps, 1.0)
            };
            let drive_lockout = if !self.live.stage2_motion_enabled || roaming {
                None
            } else if self.live.motion_diag.lift_latched {
                let id_str = self
                    .live
                    .motion_diag
                    .lift_event_id
                    .map(|id| format!(" (#{id})"))
                    .unwrap_or_default();
                Some(format!("LIFT LATCHED{id_str} — set flat & acknowledge"))
            } else if self.live.motion_diag.lift_hold_active {
                Some("LIFT HOLD — waiting for flat ground rest".to_owned())
            } else if self
                .live
                .power
                .as_ref()
                .is_some_and(|p| p.tether_state != moused::power::TetherState::Disconnected)
            {
                Some("TETHER LOCKED — Confirm Unplugged".to_owned())
            } else if !self.live.step_armed {
                Some("DISARMED — check Arm motion".to_owned())
            } else if self.cockpit_gear == Gear::Park {
                Some("IN PARK — shift to G1–G3".to_owned())
            } else {
                None
            };
            let clutch_label = if roaming && !manual_active {
                if self.live.roam.as_ref().is_some_and(|r| r.escaping) {
                    "ESCAPE"
                } else {
                    "ROAM"
                }
            } else {
                self.cockpit_cmd.clutch_role.label()
            };
            let sensor_3d = self.live_fpv_source == LiveFpvSource::Sensors3d;
            let (gimbal_pan_deg, gimbal_tilt_deg) = if sensor_3d {
                (self.sim_gimbal_pan_deg, self.sim_gimbal_tilt_deg)
            } else if self.live.has_gimbal() {
                (self.live.gimbal_pan_deg, self.live.gimbal_tilt_deg)
            } else {
                (0.0, 0.0)
            };
            let camera_view = if sensor_3d {
                self.sensor_camera_view
            } else {
                SensorCameraView::FirstPerson
            };
            let mode_badge = if sensor_3d {
                format!(
                    "LIVE SENSORS 3D · {}",
                    self.sensor_camera_view.label().to_uppercase()
                )
            } else {
                "LIVE FPV".to_owned()
            };
            let frame_aspect = self
                .live
                .camera_latest
                .as_ref()
                .filter(|f| f.width > 0 && f.height > 0)
                .map_or(4.0 / 3.0, |f| f.width as f64 / f.height as f64);
            let scan = self.live.last_lidar_clearance.filter(|_| {
                connected
                    && self
                        .live
                        .lidar_age_ms()
                        .is_some_and(|ms| ms <= moused::motion::MAX_LIDAR_AGE_MS)
            });
            let lidar_fwd_clr = scan.and_then(|c| c.forward_clearance_m);
            let status = self.live.motion_diag.fresh_reflex().filter(|_| connected);
            let eff_fwd_clr = if ts_fresh && ts.forward_clearance_m.is_some() {
                ts.forward_clearance_m
            } else {
                status
                    .and_then(|s| s.effective_forward_clearance_m)
                    .or(lidar_fwd_clr)
            };
            let reflex_veto = if ts_fresh {
                ts.reflex_veto
            } else {
                scan.is_some_and(|c| c.reflex_veto)
            };
            let server_blocker = if ts_fresh {
                ts.reflex_blocker.as_deref()
            } else {
                status.and_then(|s| s.reflex_blocker.as_deref())
            };
            let reflex_blocker_label = match server_blocker {
                Some("low_tof") => Some("low/ToF"),
                Some("rear") => Some("rear"),
                Some("rear_drop") => Some("rear drop"),
                Some("arc") => Some("arc"),
                Some("blind") => Some("blind"),
                _ => None,
            };
            FpvOverlayState {
                inspection: Inspection::default(),
                pose: self.live.pose(),
                v_mps,
                omega_rps,
                forward_clearance_m: eff_fwd_clr,
                reflex_scale,
                reflex_veto,
                reflex_blocker_label,
                gimbal_pan_deg,
                gimbal_tilt_deg,
                camera_geom: self.live.camera_geometry().rotated_deg_with_aspect(
                    self.inspector_layout.camera_rotation_deg,
                    frame_aspect,
                ),
                camera_view,
                gear_label: self.cockpit_gear.label(),
                clutch_label,
                mode_badge,
                fps: (!sensor_3d && self.live.camera_fps > 0.1).then_some(self.live.camera_fps),
                drive_lockout,
            }
        } else if self.mode == WorkbenchMode::Recorded {
            let pose = self
                .recorded
                .as_ref()
                .and_then(TimelinePlayer::current_frame)
                .map_or_else(Pose::default, |f| f.pose);
            let rec_rig = self
                .recorded
                .as_ref()
                .map(|rec| rec.current_mount(&self.mount))
                .filter(|m| *m == &mouse_sim::rig::SensorRig::Centered.lidar())
                .map_or(mouse_sim::rig::SensorRig::Original, |_| {
                    mouse_sim::rig::SensorRig::Centered
                });
            FpvOverlayState {
                inspection: Inspection::default(),
                pose,
                v_mps: 0.0,
                omega_rps: 0.0,
                forward_clearance_m: None,
                reflex_scale: 1.0,
                reflex_veto: false,
                reflex_blocker_label: None,
                gimbal_pan_deg: self.sim_gimbal_pan_deg,
                gimbal_tilt_deg: self.sim_gimbal_tilt_deg,
                camera_geom: FpvCameraGeometry::for_rig(rec_rig),
                camera_view: self.sensor_camera_view,
                gear_label: "P",
                clutch_label: "REPLAY",
                mode_badge: format!(
                    "REPLAY SENSORS 3D · {}",
                    self.sensor_camera_view.label().to_uppercase()
                ),
                fps: None,
                drive_lockout: None,
            }
        } else {
            let snap = self.runtime.snapshot();
            let autonomous = snap.cruise || snap.auto_explore || snap.has_active_goal;
            let manual_active =
                self.cockpit_cmd.v_mps.abs() > 1e-4 || self.cockpit_cmd.omega_rps.abs() > 1e-4;
            let (v_mps, omega_rps) = if autonomous && !manual_active {
                let (wl, wr) = snap.last_commanded_wheels;
                (0.5 * (wl + wr), (wl - wr) / TRACK_WIDTH_M)
            } else {
                (
                    self.cockpit_cmd.v_mps * self.playground_reflex_scale,
                    self.cockpit_cmd.omega_rps,
                )
            };
            let clutch_label = if snap.cruise && !manual_active {
                "CRUISE"
            } else if (snap.auto_explore || snap.has_active_goal) && !manual_active {
                "AUTO"
            } else {
                self.cockpit_cmd.clutch_role.label()
            };
            FpvOverlayState {
                inspection: Inspection::default(),
                pose: self.runtime.pose(),
                v_mps,
                omega_rps,
                forward_clearance_m: self.playground_fwd_clearance_m,
                reflex_scale: self.playground_reflex_scale,
                reflex_veto: self.playground_reflex_scale <= 0.01
                    || (self.runtime.is_active() && snap.last_veto.is_some()),
                reflex_blocker_label: None,
                gimbal_pan_deg: self.sim_gimbal_pan_deg,
                gimbal_tilt_deg: self.sim_gimbal_tilt_deg,
                camera_geom: FpvCameraGeometry::ORIGINAL,
                camera_view: self.sensor_camera_view,
                gear_label: self.cockpit_gear.label(),
                clutch_label,
                mode_badge: format!(
                    "SIM 3D {} · {}",
                    self.sensor_camera_view.label().to_uppercase(),
                    snap.layout.label()
                ),
                fps: None,
                drive_lockout: (!autonomous && self.cockpit_gear == Gear::Park)
                    .then(|| "IN PARK — shift to G1–G3".to_owned()),
            }
        }
    }

    fn render_fpv_in_rect(&mut self, ui: &mut Ui, avail: Rect) {
        let pip_rect = if self.mode == WorkbenchMode::Live
            && self.live_fpv_source == LiveFpvSource::Sensors3d
            && self.inspector_layout.sensor_3d_camera_pip
        {
            fpv::camera_pip_rect(avail, self.live_camera_texture.as_ref().map(|t| t.size()))
        } else {
            None
        };
        let response = ui.allocate_rect(avail, Sense::click_and_drag());
        let pointer_in_pip = response
            .interact_pointer_pos()
            .is_some_and(|pos| pip_rect.is_some_and(|r| r.contains(pos)));
        if pointer_in_pip && response.clicked() {
            self.live_fpv_source = LiveFpvSource::Camera;
            self.logger
                .record("live_fpv_source_change", json!({"source": "Camera"}));
        } else if self.showing_3d_world() && !pointer_in_pip {
            if response.hovered() && self.sensor_camera_view == SensorCameraView::Orbit {
                let scroll = ui.input(|i| i.smooth_scroll_delta.y);
                self.orbit.adjust(0., 0., scroll);
            }
            if response.double_clicked() {
                self.reset_virtual_camera();
            } else if response.dragged_by(egui::PointerButton::Primary) {
                let d = response.drag_delta();
                self.turn_virtual_camera(d.x * 0.25, -d.y * 0.18);
            }
        }

        let overlay = self.build_fpv_overlay();
        let painter = ui.painter_at(avail);
        if self.mode == WorkbenchMode::Playground {
            let mount = self.active_mount().clone();
            fpv::render_sim_fpv_3d(
                &painter,
                avail,
                self.runtime.room(),
                &mount,
                self.runtime.last_samples(),
                if self.click_drive {
                    &[]
                } else {
                    &self.cached_candidates
                },
                &overlay,
            );
        } else if self.mode == WorkbenchMode::Recorded {
            if let Some(rec) = &self.recorded {
                let mount = rec.current_mount(&self.mount).clone();
                let samples = rec
                    .current_frame()
                    .map_or(&[][..], |frame| frame.samples.as_slice());
                let laser_height_m = if mount == mouse_sim::rig::SensorRig::Centered.lidar() {
                    mouse_sim::rig::SensorRig::Centered.laser_height_mm() / 1000.0
                } else {
                    mouse_sim::rig::SensorRig::Original.laser_height_mm() / 1000.0
                };
                let scene = SensorWorldScene {
                    grid: rec.grid(),
                    mount: &mount,
                    samples,
                    laser_height_m,
                    tof: None,
                    rear_tof: None,
                    landmarks: &[],
                    fusion_points: &[],
                    candidates: &self.cached_candidates,
                };
                fpv::render_sensor_fpv_3d(&painter, avail, &scene, &overlay);
            }
        } else if self.live_fpv_source == LiveFpvSource::Sensors3d {
            let rig = self.live.sensor_rig();
            let depth_mount = self.live.depth_mount();
            let mount = self.active_mount().clone();
            let tof = self
                .live
                .terrain
                .as_ref()
                .filter(|t| {
                    t.available
                        || t.raw_mm
                            .iter()
                            .flatten()
                            .any(|&mm| (20..=3200).contains(&mm))
                })
                .map(|t| SensorTofView {
                    mount: depth_mount,
                    raw_mm: t.raw_mm,
                    cell_kinds: t.cell_kinds,
                });
            let moving = self.live.is_actively_moving();
            let rear_tof = self.live.rear_depth_mount().and_then(|rear_mount| {
                self.live
                    .rear_terrain
                    .as_ref()
                    .filter(|t| t.is_fresh(moving))
                    .map(|t| SensorTofView {
                        mount: rear_mount,
                        raw_mm: t.raw_mm,
                        cell_kinds: t.cell_kinds,
                    })
            });
            let mut landmarks: Vec<SensorLandmark> = self
                .live
                .landmarks
                .iter()
                .map(|lm| {
                    let (x_m, y_m) = self.live.landmark_desktop_xy(lm);
                    SensorLandmark {
                        name: lm.name.clone(),
                        x_m,
                        y_m,
                        radius_m: lm.radius_m,
                        low_obstacle: lm.low_obstacle,
                    }
                })
                .collect();
            let mut fusion_points: Vec<SensorFusionPoint> = Vec::new();
            if self.show_fusion {
                for tr in &self.live.tracked_low_obstacles {
                    let (x_m, y_m) = self.live.tracked_low_desktop_xy(tr);
                    landmarks.push(SensorLandmark {
                        name: format!("ToF #{} ({:.0}cm)", tr.id, tr.z_m * 100.0),
                        x_m,
                        y_m,
                        radius_m: tr.radius_m,
                        low_obstacle: true,
                    });
                }
                for obs in &self.live.tactile_obstacles {
                    let (x_m, y_m) = self.live.tactile_obstacle_desktop_xy(obs);
                    landmarks.push(SensorLandmark {
                        name: format!("BUMP {} ({}mg)", obs.dir, obs.peak_mg),
                        x_m,
                        y_m,
                        radius_m: obs.radius_m,
                        low_obstacle: true,
                    });
                }
                let moving = self.live.is_actively_moving();
                if let Some(fusion) = self.live.fusion.as_ref() {
                    if fusion.is_fresh(moving) {
                        for &[rx, fy, z] in &fusion.low_points_body_m {
                            let (x_m, y_m) = self.live.fusion_point_desktop_xy(fusion, rx, fy);
                            fusion_points.push(SensorFusionPoint {
                                x_m,
                                y_m,
                                z_m: z,
                                is_drop: false,
                            });
                        }
                        for &[rx, fy, z] in &fusion.drop_points_body_m {
                            let (x_m, y_m) = self.live.fusion_point_desktop_xy(fusion, rx, fy);
                            fusion_points.push(SensorFusionPoint {
                                x_m,
                                y_m,
                                z_m: z,
                                is_drop: true,
                            });
                        }
                    }
                    if fusion.is_rear_fresh(moving) {
                        for &[rx, fy, z] in &fusion.rear_low_points_body_m {
                            let (x_m, y_m) = self.live.fusion_point_desktop_xy(fusion, rx, fy);
                            fusion_points.push(SensorFusionPoint {
                                x_m,
                                y_m,
                                z_m: z,
                                is_drop: false,
                            });
                        }
                        for &[rx, fy, z] in &fusion.rear_drop_points_body_m {
                            let (x_m, y_m) = self.live.fusion_point_desktop_xy(fusion, rx, fy);
                            fusion_points.push(SensorFusionPoint {
                                x_m,
                                y_m,
                                z_m: z,
                                is_drop: true,
                            });
                        }
                    }
                }
            }
            if self.chat_dock.show_overlays() {
                if let Some(pin) = self.chat_dock.map_pin() {
                    landmarks.push(SensorLandmark {
                        name: pin.label.clone(),
                        x_m: pin.desktop_xy.0,
                        y_m: pin.desktop_xy.1,
                        radius_m: 0.08,
                        low_obstacle: false,
                    });
                }
                let chat_ov = self.chat_dock.spatial_overlays();
                if let Some(route) = &chat_ov.latest_route
                    && let Some(&[gx, gy]) = route.world_waypoints.last()
                {
                    let (dx, dy) = self.live.pi_world_to_desktop_xy(gx, gy);
                    landmarks.push(SensorLandmark {
                        name: format!("Chat: {}", route.label),
                        x_m: dx,
                        y_m: dy,
                        radius_m: 0.10,
                        low_obstacle: false,
                    });
                }
                if let Some(survey) = &chat_ov.latest_survey {
                    let (sx, sy) = self
                        .live
                        .pi_world_to_desktop_xy(survey.start_x_m, survey.start_y_m);
                    let h_off = self.live.pi_to_desktop_heading_offset_deg();
                    for stop in &survey.stops {
                        if stop.low_hazard {
                            let r = stop
                                .nearest_low_m
                                .or(stop.forward_clearance_m)
                                .unwrap_or(0.35)
                                .clamp(0.15, 2.0);
                            let (sin_h, cos_h) = (stop.heading_deg + h_off).to_radians().sin_cos();
                            landmarks.push(SensorLandmark {
                                name: format!("Survey #{} LOW", stop.index),
                                x_m: sx + r * sin_h,
                                y_m: sy + r * cos_h,
                                radius_m: 0.09,
                                low_obstacle: true,
                            });
                        }
                    }
                }
            }
            let scene = SensorWorldScene {
                grid: self.live.grid(),
                mount: &mount,
                samples: self.live.last_samples(),
                laser_height_m: rig.laser_height_mm() / 1000.0,
                tof,
                rear_tof,
                landmarks: &landmarks,
                fusion_points: &fusion_points,
                candidates: &self.cached_candidates,
            };
            fpv::render_sensor_fpv_3d(&painter, avail, &scene, &overlay);
            if let Some(pip_rect) = pip_rect {
                let tex = self
                    .live_camera_texture
                    .as_ref()
                    .map(|t| (t.id(), t.size()));
                let status = if self
                    .live
                    .standby
                    .as_ref()
                    .is_some_and(crate::live::LiveStandbyStatus::is_standby)
                {
                    Some("Standby")
                } else if !self.live.camera_enabled {
                    Some("Camera paused")
                } else if !self.live.is_connected() {
                    Some("Offline")
                } else {
                    self.live.camera_error.as_deref()
                };
                let fps = (self.live.camera_fps > 0.1).then_some(self.live.camera_fps);
                fpv::draw_camera_pip(&painter, pip_rect, tex, status, fps);
            }
        } else if self.live_fpv_source == LiveFpvSource::Arena {
            let st = self.arena_cam.status();
            let tex = if st.stream_enabled || st.mocked {
                self.arena_camera_texture
                    .as_ref()
                    .map(|t| (t.id(), t.size()))
            } else {
                None
            };
            let mouse_tag = if st.allow_agent_view {
                "Mouse ON"
            } else {
                "Mouse OFF"
            };
            let pill = if st.mocked {
                format!(
                    "ARENA · MOCK {}x{} · {mouse_tag}",
                    st.width.unwrap_or(0),
                    st.height.unwrap_or(0)
                )
            } else if st.stale {
                format!("ARENA · STALE · {mouse_tag}")
            } else if st.stream_enabled && st.fps > 0.1 {
                format!("ARENA · {:.1} fps · {mouse_tag}", st.fps)
            } else if !st.available {
                format!("ARENA · unavailable · {mouse_tag}")
            } else if !st.stream_enabled {
                format!("ARENA · paused · {mouse_tag}")
            } else {
                format!("ARENA · connecting... · {mouse_tag}")
            };
            let err = if !st.available {
                Some("mouse-arena helper not found (install ~/.local/bin/mouse-arena)")
            } else if !st.stream_enabled && !st.mocked {
                st.error.as_deref().or(Some(
                    "Arena camera stream paused — enable Stream in toolbar or Arena Camera card",
                ))
            } else {
                st.error.as_deref()
            };
            fpv::render_arena_camera_fpv(&painter, avail, tex, &pill, err, Some(&overlay));
        } else {
            let tex = self
                .live_camera_texture
                .as_ref()
                .map(|t| (t.id(), t.size()));
            let err = if self
                .live
                .standby
                .as_ref()
                .is_some_and(crate::live::LiveStandbyStatus::is_standby)
            {
                Some("Rover in standby — click Wake or drive to resume FPV")
            } else if !self.live.camera_enabled {
                Some("Live camera paused — enable Camera in inspector")
            } else {
                self.live.camera_error.as_deref()
            };
            fpv::render_live_camera_fpv(&painter, avail, tex, err, &overlay);
        }
    }

    fn render_viewport(&mut self, ctx: &Context, ui: &mut Ui, chat_drawer_shown: bool) {
        let effective_view = if matches!(
            self.mode,
            WorkbenchMode::Playground | WorkbenchMode::Live | WorkbenchMode::Recorded
        ) {
            self.viewport_mode
        } else {
            ViewportMode::Map
        };
        let zen = self.zen_active();
        let show_viewport_bar = effective_view != ViewportMode::Map && !zen;
        if show_viewport_bar {
            ui.horizontal_wrapped(|ui| {
                if !chat_drawer_shown {
                    self.render_chat_launcher_button(ui);
                    ui.separator();
                }
                if self.mode == WorkbenchMode::Live {
                    ui.label(
                        RichText::new("FPV:")
                            .size(11.5_f32)
                            .color(Color32::from_rgb(162, 182, 199)),
                    );
                    for src in LiveFpvSource::ALL {
                        if ui
                            .selectable_label(self.live_fpv_source == src, src.label())
                            .on_hover_text(
                                "Switch Live FPV source: rover Camera video vs live 3D Sensor World (SLAM walls, 360° LiDAR, 8×8 ToF, landmarks; shortcut: F)",
                            )
                            .clicked()
                        {
                            self.live_fpv_source = src;
                            self.logger.record(
                                "live_fpv_source_change",
                                json!({"source": format!("{src:?}")}),
                            );
                        }
                    }
                    if self.live_fpv_source == LiveFpvSource::Camera {
                        let rot_label = format!("Rot {}°", self.inspector_layout.camera_rotation_deg);
                        if ui
                            .small_button(rot_label)
                            .on_hover_text(
                                "Rotate live camera display 90° clockwise (desktop-side, persisted in layout)",
                            )
                            .clicked()
                        {
                            let deg = self.inspector_layout.cycle_camera_rotation_cw();
                            self.persist_inspector_layout("camera_rotation");
                            self.logger
                                .record("live_camera_rotation", json!({"deg": deg}));
                        }
                    } else if self.live_fpv_source == LiveFpvSource::Arena {
                        let st = self.arena_cam.status();
                        let mut stream_on = st.stream_enabled;
                        let mut allow_mouse = st.allow_agent_view;
                        if ui.checkbox(&mut stream_on, "Stream").changed() {
                            self.arena_cam.set_stream_enabled(stream_on);
                        }
                        if ui
                            .checkbox(&mut allow_mouse, "Allow Mouse")
                            .on_hover_text("Allow Mouse Chat to call look_arena")
                            .changed()
                        {
                            self.arena_cam.set_allow_agent_view(allow_mouse);
                        }
                    } else if ui
                        .selectable_label(self.inspector_layout.sensor_3d_camera_pip, "Cam PiP")
                        .on_hover_text(
                            "Show or hide the corner live camera Picture-in-Picture inset inside Sensors 3D (shortcut: P; click inset to expand)",
                        )
                        .clicked()
                    {
                        self.inspector_layout.sensor_3d_camera_pip =
                            !self.inspector_layout.sensor_3d_camera_pip;
                        self.persist_inspector_layout("toggle_camera_pip");
                        self.logger.record(
                            "live_camera_pip_toggle",
                            json!({"enabled": self.inspector_layout.sensor_3d_camera_pip}),
                        );
                    }
                    ui.separator();
                }
                if self.showing_3d_world() {
                    ui.label(
                        RichText::new("View:")
                            .size(11.5_f32)
                            .color(Color32::from_rgb(162, 182, 199)),
                    );
                    for cam_view in SensorCameraView::ALL {
                        if ui
                            .selectable_label(self.sensor_camera_view == cam_view, cam_view.label())
                            .on_hover_text(
                                "T switches 1st-Person and Chase. Orbit is a free inspection camera. The cyan ring follows the active LiDAR calibration.",
                            )
                            .clicked()
                        {
                            self.set_sensor_camera_view(cam_view);
                            self.logger.record(
                                "sensor_camera_view_change",
                                json!({"camera_view": format!("{cam_view:?}")}),
                            );
                        }
                    }
                    ui.separator();
                }
                if ui
                    .small_button("Full Cockpit")
                    .on_hover_text(
                        "Hide toolbars and sidebars so the viewport fills the entire window (shortcut: Z; press F11 for OS fullscreen)",
                    )
                    .clicked()
                {
                    self.zen_cockpit = true;
                    self.logger
                        .record("zen_cockpit_toggle", json!({"zen": true}));
                }
                if self.showing_3d_world() {
                    ui.separator();
                    let hint = if self.sensor_camera_view == SensorCameraView::Orbit {
                        "Drag to orbit · Scroll to zoom · C reset · Z full"
                    } else if self.mode == WorkbenchMode::Live {
                        "Drag / Q·E glance · C center · F source · P PiP · T view · Z full · F11 screen"
                    } else {
                        "Drag / Q·E glance · C center · T view · Z full · F11 screen"
                    };
                    ui.label(
                        RichText::new(hint)
                            .size(11.0_f32)
                            .color(Color32::from_rgb(132, 152, 170)),
                    );
                }
            });
            ui.add_space(4.0);
        }
        if !zen
            && self.showing_3d_world()
            && self.sensor_camera_view != SensorCameraView::FirstPerson
        {
            self.layers.controls(ui);
            ui.add_space(4.);
        }
        let avail = ui.available_rect_before_wrap();
        match effective_view {
            ViewportMode::Map => self.render_map_in_rect(ctx, ui, avail),
            ViewportMode::Fpv => self.render_fpv_in_rect(ui, avail),
            ViewportMode::Split => {
                let gap = 8.0_f32;
                if avail.width() > avail.height() * 1.85 && avail.width() >= 1050.0 {
                    // Ultrawide layout: side-by-side 3D windshield (62%) + full-height 2D Map (38%).
                    let fpv_w = ((avail.width() - gap) * 0.62)
                        .clamp(320.0, (avail.width() - 300.0).max(320.0));
                    let fpv_rect =
                        Rect::from_min_max(avail.min, pos2(avail.left() + fpv_w, avail.bottom()));
                    let map_rect =
                        Rect::from_min_max(pos2(fpv_rect.right() + gap, avail.top()), avail.max);
                    self.render_fpv_in_rect(ui, fpv_rect);
                    self.render_map_in_rect(ctx, ui, map_rect);
                } else {
                    let fpv_h = ((avail.height() - gap) * 0.56)
                        .clamp(140.0, (avail.height() - 140.0).max(140.0));
                    let fpv_rect =
                        Rect::from_min_max(avail.min, pos2(avail.right(), avail.top() + fpv_h));
                    let map_rect =
                        Rect::from_min_max(pos2(avail.left(), fpv_rect.bottom() + gap), avail.max);
                    self.render_fpv_in_rect(ui, fpv_rect);
                    self.render_map_in_rect(ctx, ui, map_rect);
                }
            }
        }
        if !zen && !show_viewport_bar && !chat_drawer_shown {
            self.render_floating_chat_launcher(ctx, avail.min);
        }
        if zen {
            let bar_w = 230.0_f32;
            egui::Area::new(egui::Id::new("zen_cockpit_controls"))
                .fixed_pos(pos2(
                    (avail.right() - bar_w - 10.0).max(avail.left() + 10.0),
                    avail.top() + 10.0,
                ))
                .default_size(egui::vec2(bar_w, 28.0))
                .movable(false)
                .sense(Sense::hover())
                .fade_in(false)
                .order(egui::Order::Foreground)
                .show(ctx, |ui| {
                    ui.set_width(bar_w);
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        egui::Frame::NONE
                            .fill(Color32::from_rgba_unmultiplied(10, 18, 28, 195))
                            .stroke(Stroke::new(
                                1.0_f32,
                                Color32::from_rgba_unmultiplied(64, 96, 118, 175),
                            ))
                            .corner_radius(CornerRadius::same(5))
                            .inner_margin(Margin::symmetric(8, 4))
                            .show(ui, |ui| {
                                ui.horizontal(|ui| {
                                    if ui
                                        .small_button("Exit Full (Z)")
                                        .on_hover_text(
                                            "Restore workbench toolbars and inspector panels",
                                        )
                                        .clicked()
                                    {
                                        self.zen_cockpit = false;
                                        self.logger
                                            .record("zen_cockpit_toggle", json!({"zen": false}));
                                    }
                                    let is_fs = ctx.input(|i| {
                                        i.viewport().fullscreen.unwrap_or(self.os_fullscreen)
                                    });
                                    let fs_label = if is_fs {
                                        "Window (F11)"
                                    } else {
                                        "Screen (F11)"
                                    };
                                    if ui
                                        .small_button(fs_label)
                                        .on_hover_text("Toggle OS fullscreen (F11)")
                                        .clicked()
                                    {
                                        let next = !is_fs;
                                        self.os_fullscreen = next;
                                        ctx.send_viewport_cmd(egui::ViewportCommand::Fullscreen(
                                            next,
                                        ));
                                        self.logger.record(
                                            "os_fullscreen_toggle",
                                            json!({"fullscreen": next}),
                                        );
                                    }
                                });
                            });
                    });
                });
        }
    }

    fn render_map_in_rect(&mut self, ctx: &Context, ui: &mut Ui, avail: Rect) {
        let inspection = self.build_fpv_overlay().inspection;
        let response = ui.allocate_rect(avail, Sense::click_and_drag());

        // Scroll-wheel zoom inside viewport.
        if response.hovered() {
            let scroll = ctx.input(|i| i.smooth_scroll_delta.y);
            if scroll.abs() > 0.5 {
                self.zoom = (self.zoom * (1.0 + scroll * 0.0015)).clamp(0.55, 4.0);
            }
        }

        let (cols, rows, cell_m, min_x, min_y, epoch) = {
            let g = self.active_grid();
            (
                g.cols(),
                g.rows(),
                g.cell_m(),
                g.min_x_m(),
                g.min_y_m(),
                g.epoch(),
            )
        };
        let tex_key = GridTextureKey {
            mode: self.mode,
            epoch,
            step: self.current_step(),
            cols,
            rows,
            show_frontiers: self.show_frontiers,
            show_changes: self.show_changes,
        };
        let tex_id = if let Some(tex) = &self.texture
            && self.texture_key == Some(tex_key)
        {
            tex.id()
        } else {
            let image = self.build_grid_image();
            let tex = self.texture.get_or_insert_with(|| {
                ctx.load_texture("occupancy_grid", image.clone(), TextureOptions::NEAREST)
            });
            tex.set(image, TextureOptions::NEAREST);
            self.texture_key = Some(tex_key);
            tex.id()
        };
        let world_w = cols as f64 * cell_m;
        let world_h = rows as f64 * cell_m;
        let aspect = (world_w / world_h) as f32;
        let pad = 28.0;
        let max_w = (avail.width() - 2.0 * pad).max(80.0);
        let max_h = (avail.height() - 2.0 * pad).max(80.0);
        let (base_w, base_h) = if max_w / max_h > aspect {
            (max_h * aspect, max_h)
        } else {
            (max_w, max_w / aspect)
        };
        let center = avail.center() + self.pan_px;
        let map_rect = Rect::from_center_size(center, vec2(base_w, base_h) * self.zoom);

        let to_screen = |wx: f64, wy: f64| -> Pos2 {
            let u = ((wx - min_x) / world_w) as f32;
            let v = (1.0 - (wy - min_y) / world_h) as f32;
            pos2(
                map_rect.left() + u * map_rect.width(),
                map_rect.top() + v * map_rect.height(),
            )
        };
        let to_world = |p: Pos2| -> (f64, f64) {
            let u = f64::from((p.x - map_rect.left()) / map_rect.width());
            let v = f64::from((p.y - map_rect.top()) / map_rect.height());
            (min_x + u * world_w, min_y + (1.0 - v) * world_h)
        };
        let px_per_m = map_rect.width() / world_w as f32;

        let shift_held = ui.input(|i| i.modifiers.shift);
        if response.secondary_clicked()
            && let Some(ptr) = response.interact_pointer_pos()
            && map_rect.contains(ptr)
        {
            let (wx, wy) = to_world(ptr);
            let is_live = self.mode == WorkbenchMode::Live;
            let pi_xy = if is_live {
                self.live.desktop_xy_to_pi_world(wx, wy)
            } else {
                (wx, wy)
            };
            let cur_pose = self.active_pose();
            let dwx = wx - cur_pose.x_m;
            let dwy = wy - cur_pose.y_m;
            let range_m = dwx.hypot(dwy);
            let world_deg = dwx.atan2(dwy).to_degrees();
            let bearing_deg = mouse_sim::comparison::bearing_deg(world_deg, cur_pose.heading_deg);
            let landmark_name = if is_live && self.show_landmarks {
                self.live
                    .landmarks
                    .iter()
                    .filter_map(|lm| {
                        let (lx, ly) = self.live.landmark_desktop_xy(lm);
                        let lpt = to_screen(lx, ly);
                        let hit_r = (lm.radius_m as f32 * px_per_m + 6.0_f32).max(18.0_f32);
                        let d = lpt.distance(ptr);
                        (d <= hit_r).then(|| (d, lm.name.clone()))
                    })
                    .min_by(|a, b| a.0.total_cmp(&b.0))
                    .map(|(_, name)| name)
            } else {
                None
            };
            self.map_context_pick = Some(MapContextPick {
                screen_pos: ptr,
                desktop_xy: (wx, wy),
                pi_xy,
                bearing_deg,
                range_m,
                is_live,
                landmark_name,
            });
        } else if shift_held
            && response.clicked_by(egui::PointerButton::Primary)
            && let Some(ptr) = response.interact_pointer_pos()
            && map_rect.contains(ptr)
        {
            let (wx, wy) = to_world(ptr);
            let is_live = self.mode == WorkbenchMode::Live;
            let pi_xy = if is_live {
                self.live.desktop_xy_to_pi_world(wx, wy)
            } else {
                (wx, wy)
            };
            let cur_pose = self.active_pose();
            let dwx = wx - cur_pose.x_m;
            let dwy = wy - cur_pose.y_m;
            let range_m = dwx.hypot(dwy);
            let world_deg = dwx.atan2(dwy).to_degrees();
            let bearing_deg = mouse_sim::comparison::bearing_deg(world_deg, cur_pose.heading_deg);
            let phrase = Self::format_map_target_phrase(pi_xy, bearing_deg, range_m, is_live);
            self.send_map_pick_to_chat(
                ctx,
                format!("Inspect {phrase} and tell me whether it is safe to go there."),
                Some(ChatMapPin {
                    label: format!("Chat pin ({:+.2}, {:+.2})", pi_xy.0, pi_xy.1),
                    desktop_xy: (wx, wy),
                    pi_xy,
                }),
            );
        } else if self.mode == WorkbenchMode::Playground {
            if response.clicked_by(egui::PointerButton::Primary) {
                self.map_context_pick = None;
                if self.click_drive
                    && let Some(ptr) = response.interact_pointer_pos()
                    && map_rect.contains(ptr)
                {
                    let (x, y) = to_world(ptr);
                    if let Some(m) = self.runtime.mission() {
                        if m.phase == MissionPhase::Draft
                            && self.mission_action(MissionAction::Add([x, y])).is_ok()
                        {
                            ctx.request_repaint();
                        }
                    } else if self.start_click_drive(x, y).is_ok() {
                        ctx.request_repaint();
                    }
                }
            }
            if response.drag_started_by(egui::PointerButton::Primary)
                && let Some(ptr) = response.interact_pointer_pos()
            {
                let (wx, wy) = to_world(ptr);
                if self
                    .runtime
                    .room()
                    .contains_movable_box(wx as f32, wy as f32, 0.06)
                {
                    self.dragging_box = true;
                }
            }
            if response.dragged_by(egui::PointerButton::Primary) {
                if self.dragging_box {
                    if let Some(ptr) = response.interact_pointer_pos() {
                        let (wx, wy) = to_world(ptr);
                        self.runtime.execute(RuntimeCommand::SetMovableBoxCenter {
                            x_m: wx as f32,
                            y_m: wy as f32,
                        });
                    }
                } else {
                    self.pan_px += response.drag_delta();
                }
            }
            if response.drag_stopped() {
                self.dragging_box = false;
            }
        } else if self.mode == WorkbenchMode::Live
            && self.live.click_to_go_enabled
            && self.live.step_armed
            && response.clicked_by(egui::PointerButton::Primary)
            && let Some(ptr) = response.interact_pointer_pos()
            && map_rect.contains(ptr)
        {
            let (wx, wy) = to_world(ptr);
            match self.live.start_click_waypoint(wx, wy) {
                Ok(spec) => {
                    self.logger.record(
                        "live_click_waypoint",
                        json!({"wx": wx, "wy": wy, "move": spec}),
                    );
                }
                Err(err) => {
                    self.live.saved_notice = Some(format!("Click-to-Go: {err}"));
                }
            }
        } else if response.dragged() {
            self.map_context_pick = None;
            self.pan_px += response.drag_delta();
        } else if response.clicked_by(egui::PointerButton::Primary) {
            self.map_context_pick = None;
        }

        let painter = ui.painter_at(avail);
        painter.rect_filled(avail, CornerRadius::same(8), Color32::from_rgb(10, 17, 24));

        painter.image(
            tex_id,
            map_rect,
            Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)),
            Color32::WHITE,
        );
        painter.rect_stroke(
            map_rect,
            CornerRadius::ZERO,
            Stroke::new(1.0_f32, Color32::from_rgb(45, 64, 80)),
            StrokeKind::Outside,
        );

        // Metric 1 m grid lines.
        let grid_stroke = Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(162, 182, 199, 26));
        let max_x = min_x + world_w;
        let max_y = min_y + world_h;
        for m in (min_x.ceil() as i32)..=(max_x.floor() as i32) {
            let x = to_screen(f64::from(m), 0.0).x;
            painter.line_segment(
                [pos2(x, map_rect.top()), pos2(x, map_rect.bottom())],
                grid_stroke,
            );
            painter.text(
                pos2(x, map_rect.bottom() + 4.0),
                egui::Align2::CENTER_TOP,
                format!("{m} m"),
                FontId::monospace(11.0),
                Color32::from_rgb(138, 158, 176),
            );
        }
        for m in (min_y.ceil() as i32)..=(max_y.floor() as i32) {
            let y = to_screen(0.0, f64::from(m)).y;
            painter.line_segment(
                [pos2(map_rect.left(), y), pos2(map_rect.right(), y)],
                grid_stroke,
            );
            painter.text(
                pos2(map_rect.left() - 6.0, y),
                egui::Align2::RIGHT_CENTER,
                format!("{m} m"),
                FontId::monospace(11.0),
                Color32::from_rgb(138, 158, 176),
            );
        }

        // Gather active pose, samples, trail, and true world segments.
        let (pose, samples, trail, world_segments): (Pose, &[Sample], Vec<Pose>, Vec<[f32; 4]>) =
            match self.mode {
                WorkbenchMode::Playground => (
                    self.runtime.pose(),
                    self.runtime.last_samples(),
                    self.runtime.trail().to_vec(),
                    self.runtime.room().segments(),
                ),
                WorkbenchMode::Live => (
                    self.live.pose(),
                    self.live.last_samples(),
                    self.live.trail.clone(),
                    Vec::new(),
                ),
                _ => {
                    let tl = self.active_timeline().unwrap();
                    let step = tl.current_step();
                    let trail: Vec<Pose> = tl.frames()[..step].iter().map(|f| f.pose).collect();
                    if let Some(frame) = tl.current_frame() {
                        (
                            frame.pose,
                            &frame.samples,
                            trail,
                            frame.world_segments.clone(),
                        )
                    } else {
                        (Pose::default(), &[], trail, Vec::new())
                    }
                }
            };

        if self.show_truth && self.mode == WorkbenchMode::Playground {
            depth_view::map_fixtures(&painter, self.runtime.room(), &to_screen);
        }
        if self.show_truth && !world_segments.is_empty() {
            let truth_stroke =
                Stroke::new(1.6_f32, Color32::from_rgba_unmultiplied(255, 187, 105, 170));
            for [x1, y1, x2, y2] in world_segments {
                painter.line_segment(
                    [
                        to_screen(f64::from(x1), f64::from(y1)),
                        to_screen(f64::from(x2), f64::from(y2)),
                    ],
                    truth_stroke,
                );
            }
        }

        if self.show_trail && trail.len() >= 2 {
            let pts: Vec<Pos2> = trail.iter().map(|p| to_screen(p.x_m, p.y_m)).collect();
            painter.add(egui::Shape::line(
                pts,
                Stroke::new(1.5_f32, Color32::from_rgba_unmultiplied(105, 227, 206, 110)),
            ));
        }

        if self.mode == WorkbenchMode::Playground
            && let Some((tx, ty)) = self.runtime.snapshot().cruise_target_xy
        {
            let tgt_pt = to_screen(tx, ty);
            let rover_pt = to_screen(pose.x_m, pose.y_m);
            painter.line_segment(
                [rover_pt, tgt_pt],
                Stroke::new(1.5_f32, Color32::from_rgba_unmultiplied(71, 240, 166, 145)),
            );
            painter.circle_stroke(
                tgt_pt,
                6.0_f32,
                Stroke::new(1.6_f32, Color32::from_rgb(71, 240, 166)),
            );
            painter.circle_filled(tgt_pt, 2.5_f32, Color32::from_rgb(71, 240, 166));
        }

        let active_mount = self.active_mount().clone();
        let scanner = active_mount.scanner_pose(pose);
        let scanner_pt = to_screen(scanner.x_m, scanner.y_m);

        if self.show_mask_wedge {
            for &(raw_a, raw_b) in &active_mount.masked_raw_deg {
                let b0 = bearing_deg(raw_a, active_mount.forward_deg);
                let mut b1 = bearing_deg(raw_b, active_mount.forward_deg);
                if b1 <= b0 {
                    b1 += 360.0;
                }
                draw_wedge(
                    &painter,
                    scanner_pt,
                    scanner.heading_deg + b0,
                    scanner.heading_deg + b1,
                    (0.95 * px_per_m).min(map_rect.width() * 0.34),
                );
            }
        }

        if self.show_rays || self.show_hits {
            let height = inspection.optics.as_ref().map_or(0., |o| o.height_m);
            let project_scan = |bearing, range| {
                let [x, y, _] = inspection.scan_point(&active_mount, pose, height, bearing, range);
                to_screen(x, y)
            };
            let ray_start = project_scan(0., 0.);
            let ray_stroke =
                Stroke::new(0.8_f32, Color32::from_rgba_unmultiplied(105, 227, 206, 28));
            for &s in samples {
                if let RayKind::Hit {
                    bearing_deg: b,
                    range_m,
                } = active_mount.classify(s)
                {
                    let hp = project_scan(b, range_m);
                    if map_rect.contains(hp) {
                        if self.show_rays {
                            painter.line_segment([ray_start, hp], ray_stroke);
                        }
                        if self.show_hits {
                            painter.circle_filled(hp, 2.0, Color32::from_rgb(105, 227, 206));
                        }
                    }
                }
            }
        }

        let point_mode = self.mode == WorkbenchMode::Playground && self.click_drive;
        if self.show_candidates && !point_mode {
            let click_pos = response
                .interact_pointer_pos()
                .filter(|_| !shift_held && response.clicked_by(egui::PointerButton::Primary));
            if let Some(clicked_idx) = draw_candidates_on_map(
                &painter,
                map_rect,
                &self.cached_candidates,
                self.selected_candidate,
                self.active_grid(),
                click_pos,
                &to_screen,
            ) {
                self.selected_candidate = clicked_idx;
                if self.mode == WorkbenchMode::Playground {
                    self.dispatch_playground_candidate(clicked_idx);
                }
            }
        }

        if self.mode == WorkbenchMode::Live
            && let Some((tx, ty)) = self.live.roam_target_desktop_xy()
        {
            let tgt_pt = to_screen(tx, ty);
            let rover_pt = to_screen(pose.x_m, pose.y_m);
            painter.line_segment(
                [rover_pt, tgt_pt],
                Stroke::new(1.6_f32, Color32::from_rgba_unmultiplied(71, 240, 166, 155)),
            );
            painter.circle_stroke(
                tgt_pt,
                6.5_f32,
                Stroke::new(1.8_f32, Color32::from_rgb(71, 240, 166)),
            );
            painter.circle_filled(tgt_pt, 2.5_f32, Color32::from_rgb(71, 240, 166));
        }

        if self.mode == WorkbenchMode::Live
            && let Some(glide_path) = self.live.active_glide_path()
            && glide_path.len() >= 2
        {
            let pts: Vec<Pos2> = glide_path.iter().map(|&(x, y)| to_screen(x, y)).collect();
            painter.add(egui::Shape::line(
                pts,
                Stroke::new(2.5_f32, Color32::from_rgb(92, 240, 188)),
            ));
        }

        if self.mode == WorkbenchMode::Live
            && let Some((wx, wy)) = self.live.click_waypoint_world
        {
            let target_pt = to_screen(wx, wy);
            let rover_pt = to_screen(pose.x_m, pose.y_m);
            painter.line_segment(
                [rover_pt, target_pt],
                Stroke::new(2.0_f32, Color32::from_rgba_unmultiplied(92, 240, 188, 175)),
            );
            painter.circle_stroke(
                target_pt,
                8.0_f32,
                Stroke::new(2.0_f32, Color32::from_rgb(92, 240, 188)),
            );
            painter.circle_filled(target_pt, 3.0_f32, Color32::from_rgb(235, 255, 248));
        }

        if self.mode == WorkbenchMode::Live
            && self.show_landmarks
            && !self.live.landmarks.is_empty()
        {
            for lm in &self.live.landmarks {
                let (wx, wy) = self.live.landmark_desktop_xy(lm);
                let pt = to_screen(wx, wy);
                if !map_rect.expand(24.0).contains(pt) {
                    continue;
                }
                let r_px = (lm.radius_m as f32 * px_per_m).max(7.0);
                if lm.low_obstacle {
                    painter.circle_filled(
                        pt,
                        r_px,
                        Color32::from_rgba_unmultiplied(245, 76, 76, 48),
                    );
                    painter.circle_stroke(
                        pt,
                        r_px,
                        Stroke::new(2.0_f32, Color32::from_rgb(255, 96, 96)),
                    );
                    let x_arm = (r_px * 0.45).clamp(3.5, 9.0);
                    let x_stroke = Stroke::new(1.8_f32, Color32::from_rgb(255, 132, 132));
                    painter.line_segment(
                        [
                            pos2(pt.x - x_arm, pt.y - x_arm),
                            pos2(pt.x + x_arm, pt.y + x_arm),
                        ],
                        x_stroke,
                    );
                    painter.line_segment(
                        [
                            pos2(pt.x - x_arm, pt.y + x_arm),
                            pos2(pt.x + x_arm, pt.y - x_arm),
                        ],
                        x_stroke,
                    );
                } else {
                    painter.circle_filled(
                        pt,
                        r_px,
                        Color32::from_rgba_unmultiplied(255, 206, 92, 34),
                    );
                    painter.circle_stroke(
                        pt,
                        r_px,
                        Stroke::new(1.8_f32, Color32::from_rgb(255, 206, 92)),
                    );
                    painter.circle_filled(pt, 3.0_f32, Color32::from_rgb(255, 236, 170));
                }
                let label = if lm.low_obstacle {
                    format!("! {} (low)", lm.name)
                } else {
                    format!("★ {}", lm.name)
                };
                let label_color = if lm.low_obstacle {
                    Color32::from_rgb(255, 148, 148)
                } else {
                    Color32::from_rgb(255, 224, 132)
                };
                let galley = painter.layout_no_wrap(label, FontId::monospace(10.5), label_color);
                let text_pos = pos2(pt.x + r_px + 4.0, pt.y - galley.size().y * 0.5);
                let pill =
                    Rect::from_min_size(text_pos - vec2(4.0, 2.0), galley.size() + vec2(8.0, 4.0));
                painter.rect_filled(
                    pill,
                    CornerRadius::same(4),
                    Color32::from_rgba_unmultiplied(10, 17, 24, 215),
                );
                painter.rect_stroke(
                    pill,
                    CornerRadius::same(4),
                    Stroke::new(1.0_f32, label_color.gamma_multiply(0.45)),
                    StrokeKind::Outside,
                );
                painter.galley(text_pos, galley, label_color);
            }
        }

        if self.mode == WorkbenchMode::Live && self.show_fusion {
            // Subtle front ToF horizontal corridor polygon derived from calibrated `Mount::ray()`
            // geometry and the observer's forward (`<= 0.55 m`) + lateral (`|x| <= 0.35 m`) gate.
            let moving = self.live.is_actively_moving();
            if let Some(fusion) = self.live.fusion.as_ref().filter(|f| f.is_fresh(moving)) {
                let dmount = self.live.depth_mount();
                let scanner_fwd = self.live.sensor_rig().lidar().forward_offset_m;
                let poly = crate::live::tof_corridor_body_polygon(dmount, scanner_fwd);
                let wedge_stroke =
                    Stroke::new(1.1_f32, Color32::from_rgba_unmultiplied(255, 184, 72, 72));
                if poly.len() >= 3 {
                    let screen_pts: Vec<Pos2> = poly
                        .iter()
                        .map(|&(rx, fy)| {
                            let (wx, wy) = self.live.body_xy_to_desktop_xy(rx, fy);
                            to_screen(wx, wy)
                        })
                        .collect();
                    for seg in screen_pts.windows(2) {
                        painter.line_segment([seg[0], seg[1]], wedge_stroke);
                    }
                    painter
                        .line_segment([*screen_pts.last().unwrap(), screen_pts[0]], wedge_stroke);
                }

                // Live corroborated low-obstacle ToF hits (glowing amber diamonds, anchored at observation pose).
                for &[rx, fy, _z] in &fusion.low_points_body_m {
                    let (wx, wy) = self.live.fusion_point_desktop_xy(fusion, rx, fy);
                    let pt = to_screen(wx, wy);
                    if !map_rect.expand(16.0).contains(pt) {
                        continue;
                    }
                    let r = 4.5_f32;
                    let diamond = vec![
                        pos2(pt.x, pt.y - r),
                        pos2(pt.x + r, pt.y),
                        pos2(pt.x, pt.y + r),
                        pos2(pt.x - r, pt.y),
                    ];
                    painter.add(egui::Shape::convex_polygon(
                        diamond,
                        Color32::from_rgba_unmultiplied(255, 168, 44, 235),
                        Stroke::new(1.1_f32, Color32::from_rgb(24, 16, 8)),
                    ));
                }

                // Live corroborated floor-drop brink points (crimson warning triangles, anchored at observation pose).
                for &[rx, fy, _z] in &fusion.drop_points_body_m {
                    let (wx, wy) = self.live.fusion_point_desktop_xy(fusion, rx, fy);
                    let pt = to_screen(wx, wy);
                    if !map_rect.expand(16.0).contains(pt) {
                        continue;
                    }
                    let r = 5.5_f32;
                    let tri = vec![
                        pos2(pt.x, pt.y - r),
                        pos2(pt.x - r * 0.9, pt.y + r * 0.75),
                        pos2(pt.x + r * 0.9, pt.y + r * 0.75),
                    ];
                    painter.add(egui::Shape::convex_polygon(
                        tri,
                        Color32::from_rgba_unmultiplied(245, 72, 72, 240),
                        Stroke::new(1.2_f32, Color32::from_rgb(255, 226, 226)),
                    ));
                }
            }

            // Rear ToF corridor polygon (cool cyan-teal) + anchored live rear low/drop hits.
            if let Some(fusion) = self
                .live
                .fusion
                .as_ref()
                .filter(|f| f.is_rear_fresh(moving))
            {
                if let Some(rear_mount) = self.live.rear_depth_mount() {
                    let scanner_fwd = self.live.sensor_rig().lidar().forward_offset_m;
                    let poly = crate::live::tof_corridor_body_polygon(rear_mount, scanner_fwd);
                    let wedge_stroke =
                        Stroke::new(1.1_f32, Color32::from_rgba_unmultiplied(92, 206, 218, 76));
                    if poly.len() >= 3 {
                        let screen_pts: Vec<Pos2> = poly
                            .iter()
                            .map(|&(rx, fy)| {
                                let (wx, wy) = self.live.body_xy_to_desktop_xy(rx, fy);
                                to_screen(wx, wy)
                            })
                            .collect();
                        for seg in screen_pts.windows(2) {
                            painter.line_segment([seg[0], seg[1]], wedge_stroke);
                        }
                        painter.line_segment(
                            [*screen_pts.last().unwrap(), screen_pts[0]],
                            wedge_stroke,
                        );
                    }
                }
                for &[rx, fy, _z] in &fusion.rear_low_points_body_m {
                    let (wx, wy) = self.live.fusion_point_desktop_xy(fusion, rx, fy);
                    let pt = to_screen(wx, wy);
                    if !map_rect.expand(16.0).contains(pt) {
                        continue;
                    }
                    let r = 4.5_f32;
                    let diamond = vec![
                        pos2(pt.x, pt.y - r),
                        pos2(pt.x + r, pt.y),
                        pos2(pt.x, pt.y + r),
                        pos2(pt.x - r, pt.y),
                    ];
                    painter.add(egui::Shape::convex_polygon(
                        diamond,
                        Color32::from_rgba_unmultiplied(255, 168, 44, 235),
                        Stroke::new(1.2_f32, Color32::from_rgb(92, 206, 218)),
                    ));
                }
                for &[rx, fy, _z] in &fusion.rear_drop_points_body_m {
                    let (wx, wy) = self.live.fusion_point_desktop_xy(fusion, rx, fy);
                    let pt = to_screen(wx, wy);
                    if !map_rect.expand(16.0).contains(pt) {
                        continue;
                    }
                    let r = 5.5_f32;
                    let tri = vec![
                        pos2(pt.x, pt.y - r),
                        pos2(pt.x - r * 0.9, pt.y + r * 0.75),
                        pos2(pt.x + r * 0.9, pt.y + r * 0.75),
                    ];
                    painter.add(egui::Shape::convex_polygon(
                        tri,
                        Color32::from_rgba_unmultiplied(245, 72, 72, 240),
                        Stroke::new(1.2_f32, Color32::from_rgb(255, 226, 226)),
                    ));
                }
            }

            // Persistent world-frame tracked low obstacles from `moused` terrain tracker.
            for tr in &self.live.tracked_low_obstacles {
                let (wx, wy) = self.live.tracked_low_desktop_xy(tr);
                let pt = to_screen(wx, wy);
                if !map_rect.expand(24.0).contains(pt) {
                    continue;
                }
                let is_recheck = tr.state == "recheck";
                let r_px = (tr.radius_m as f32 * px_per_m).max(8.0);
                let fill = if is_recheck {
                    Color32::from_rgba_unmultiplied(255, 178, 66, 28)
                } else {
                    Color32::from_rgba_unmultiplied(255, 164, 42, 52)
                };
                let stroke_col = if is_recheck {
                    Color32::from_rgba_unmultiplied(255, 186, 86, 170)
                } else {
                    Color32::from_rgb(255, 176, 56)
                };
                painter.circle_filled(pt, r_px, fill);
                painter.circle_stroke(pt, r_px, Stroke::new(2.0_f32, stroke_col));
                painter.circle_stroke(
                    pt,
                    (r_px - 3.5).max(3.0),
                    Stroke::new(1.0_f32, stroke_col.gamma_multiply(0.55)),
                );
                painter.circle_filled(pt, 2.6_f32, stroke_col);

                let cm = (tr.z_m * 100.0).round();
                let label = if is_recheck {
                    format!("ToF #{} · {:.0}cm ?", tr.id, cm)
                } else {
                    format!("ToF #{} · {:.0}cm", tr.id, cm)
                };
                let label_col = if is_recheck {
                    Color32::from_rgb(235, 188, 118)
                } else {
                    Color32::from_rgb(255, 206, 118)
                };
                let galley = painter.layout_no_wrap(label, FontId::monospace(10.0), label_col);
                let text_pos = pos2(pt.x + r_px + 4.0, pt.y - galley.size().y * 0.5);
                let pill =
                    Rect::from_min_size(text_pos - vec2(4.0, 2.0), galley.size() + vec2(8.0, 4.0));
                painter.rect_filled(
                    pill,
                    CornerRadius::same(4),
                    Color32::from_rgba_unmultiplied(12, 16, 22, 215),
                );
                painter.rect_stroke(
                    pill,
                    CornerRadius::same(4),
                    Stroke::new(1.0_f32, label_col.gamma_multiply(0.45)),
                    StrokeKind::Outside,
                );
                painter.galley(text_pos, galley, label_col);
            }

            // Short-lived world-frame tactile bump obstacles from console IMU impacts.
            for obs in &self.live.tactile_obstacles {
                let (wx, wy) = self.live.tactile_obstacle_desktop_xy(obs);
                let pt = to_screen(wx, wy);
                if !map_rect.expand(24.0).contains(pt) {
                    continue;
                }
                let r_px = (obs.radius_m as f32 * px_per_m).max(8.5);
                let fill = Color32::from_rgba_unmultiplied(245, 88, 164, 52);
                let stroke_col = Color32::from_rgb(255, 108, 182);
                painter.circle_filled(pt, r_px, fill);
                painter.circle_stroke(pt, r_px, Stroke::new(2.0_f32, stroke_col));
                let cross = (r_px * 0.45).clamp(3.0, 7.0);
                painter.line_segment(
                    [
                        pos2(pt.x - cross, pt.y - cross),
                        pos2(pt.x + cross, pt.y + cross),
                    ],
                    Stroke::new(1.5_f32, stroke_col),
                );
                painter.line_segment(
                    [
                        pos2(pt.x - cross, pt.y + cross),
                        pos2(pt.x + cross, pt.y - cross),
                    ],
                    Stroke::new(1.5_f32, stroke_col),
                );

                let hits_str = if obs.hits > 1 {
                    format!(" ×{}", obs.hits)
                } else {
                    String::new()
                };
                let label = format!("BUMP {}{hits_str} · {}mg", obs.dir, obs.peak_mg);
                let label_col = Color32::from_rgb(255, 152, 206);
                let galley = painter.layout_no_wrap(label, FontId::monospace(10.0), label_col);
                let text_pos = pos2(pt.x + r_px + 4.0, pt.y - galley.size().y * 0.5);
                let pill =
                    Rect::from_min_size(text_pos - vec2(4.0, 2.0), galley.size() + vec2(8.0, 4.0));
                painter.rect_filled(
                    pill,
                    CornerRadius::same(4),
                    Color32::from_rgba_unmultiplied(18, 12, 20, 220),
                );
                painter.rect_stroke(
                    pill,
                    CornerRadius::same(4),
                    Stroke::new(1.0_f32, label_col.gamma_multiply(0.5)),
                    StrokeKind::Outside,
                );
                painter.galley(text_pos, galley, label_col);
            }
        }

        if self.chat_dock.show_overlays() {
            let chat_ov = self.chat_dock.spatial_overlays();
            let project_chat_xy = |x_m: f64, y_m: f64| -> (f64, f64) {
                if self.mode == WorkbenchMode::Live {
                    self.live.pi_world_to_desktop_xy(x_m, y_m)
                } else {
                    (x_m, y_m)
                }
            };
            let heading_off = if self.mode == WorkbenchMode::Live {
                self.live.pi_to_desktop_heading_offset_deg()
            } else {
                0.0
            };

            // 1. Latest `survey_from_here` 6-spoke clearance & low-ToF hazard ring.
            if let Some(survey) = &chat_ov.latest_survey {
                let (sx, sy) = project_chat_xy(survey.start_x_m, survey.start_y_m);
                let center_pt = to_screen(sx, sy);
                if map_rect.expand(48.0_f32).contains(center_pt) {
                    painter.circle_stroke(
                        center_pt,
                        7.0_f32,
                        Stroke::new(1.5_f32, Color32::from_rgba_unmultiplied(105, 227, 206, 175)),
                    );
                    for stop in &survey.stops {
                        let r_m = stop
                            .nearest_low_m
                            .filter(|_| stop.low_hazard)
                            .or(stop.forward_clearance_m)
                            .unwrap_or(0.55)
                            .clamp(0.18, 2.2);
                        let (sin_h, cos_h) =
                            (stop.heading_deg + heading_off).to_radians().sin_cos();
                        let tip_pt = to_screen(sx + r_m * sin_h, sy + r_m * cos_h);
                        let col = if stop.low_hazard {
                            Color32::from_rgb(248, 178, 56)
                        } else {
                            Color32::from_rgba_unmultiplied(105, 227, 206, 170)
                        };
                        painter.line_segment(
                            [center_pt, tip_pt],
                            Stroke::new(if stop.low_hazard { 2.0_f32 } else { 1.3_f32 }, col),
                        );
                        painter.circle_filled(
                            tip_pt,
                            if stop.low_hazard { 4.2_f32 } else { 2.6_f32 },
                            col,
                        );
                        if stop.low_hazard {
                            let low_txt = match stop.nearest_low_m {
                                Some(d) => format!("S#{} LOW {d:.2}m", stop.index),
                                None => format!("S#{} LOW", stop.index),
                            };
                            painter.text(
                                pos2(tip_pt.x + 5.0_f32, tip_pt.y - 6.0_f32),
                                egui::Align2::LEFT_CENTER,
                                low_txt,
                                FontId::monospace(9.5_f32),
                                col,
                            );
                        }
                    }
                }
            }

            // 2. Latest Chat planned/previewed route (`goto`, `orbit_landmark`, etc.).
            if let Some(route) = &chat_ov.latest_route
                && !route.world_waypoints.is_empty()
            {
                let route_col = if route.dry_run {
                    Color32::from_rgb(188, 148, 255)
                } else {
                    Color32::from_rgb(142, 198, 255)
                };
                let mut prev = to_screen(pose.x_m, pose.y_m);
                for &[wx, wy] in &route.world_waypoints {
                    let (dx, dy) = project_chat_xy(wx, wy);
                    let pt = to_screen(dx, dy);
                    draw_dashed_segment(
                        &painter,
                        prev,
                        pt,
                        7.0_f32,
                        4.0_f32,
                        Stroke::new(2.0_f32, route_col),
                    );
                    painter.circle_filled(pt, 3.0_f32, route_col);
                    prev = pt;
                }
                painter.circle_stroke(prev, 8.0_f32, Stroke::new(1.8_f32, route_col));
                let badge = format!("Chat: {}", route.label);
                let galley = painter.layout_no_wrap(badge, FontId::monospace(10.0_f32), route_col);
                let text_pos = pos2(prev.x + 11.0_f32, prev.y - galley.size().y * 0.5_f32);
                let pill = Rect::from_min_size(
                    text_pos - vec2(4.0_f32, 2.0_f32),
                    galley.size() + vec2(8.0_f32, 4.0_f32),
                );
                painter.rect_filled(
                    pill,
                    CornerRadius::same(4),
                    Color32::from_rgba_unmultiplied(12, 18, 28, 220),
                );
                painter.rect_stroke(
                    pill,
                    CornerRadius::same(4),
                    Stroke::new(1.0_f32, route_col.gamma_multiply(0.55_f32)),
                    StrokeKind::Outside,
                );
                painter.galley(text_pos, galley, route_col);
            }

            // 3. Operator-clicked `ChatMapPin` crosshair.
            if let Some(pin) = self.chat_dock.map_pin() {
                let pt = to_screen(pin.desktop_xy.0, pin.desktop_xy.1);
                if map_rect.expand(24.0_f32).contains(pt) {
                    let pin_col = Color32::from_rgb(196, 154, 255);
                    painter.circle_filled(
                        pt,
                        10.0_f32,
                        Color32::from_rgba_unmultiplied(196, 154, 255, 34),
                    );
                    painter.circle_stroke(pt, 10.0_f32, Stroke::new(1.8_f32, pin_col));
                    painter.line_segment(
                        [pos2(pt.x - 14.0_f32, pt.y), pos2(pt.x + 14.0_f32, pt.y)],
                        Stroke::new(1.3_f32, pin_col),
                    );
                    painter.line_segment(
                        [pos2(pt.x, pt.y - 14.0_f32), pos2(pt.x, pt.y + 14.0_f32)],
                        Stroke::new(1.3_f32, pin_col),
                    );
                    let galley = painter.layout_no_wrap(
                        pin.label.clone(),
                        FontId::monospace(10.0_f32),
                        pin_col,
                    );
                    let text_pos = pos2(pt.x + 14.0_f32, pt.y - galley.size().y * 0.5_f32);
                    let pill = Rect::from_min_size(
                        text_pos - vec2(4.0_f32, 2.0_f32),
                        galley.size() + vec2(8.0_f32, 4.0_f32),
                    );
                    painter.rect_filled(
                        pill,
                        CornerRadius::same(4),
                        Color32::from_rgba_unmultiplied(12, 18, 28, 220),
                    );
                    painter.rect_stroke(
                        pill,
                        CornerRadius::same(4),
                        Stroke::new(1.0_f32, pin_col.gamma_multiply(0.55_f32)),
                        StrokeKind::Outside,
                    );
                    painter.galley(text_pos, galley, pin_col);
                }
            }
        }

        inspection.paint(
            &painter,
            pose,
            true,
            |points| points.iter().map(|&[x, y, _]| to_screen(x, y)).collect(),
            |[x, y, _], [a, b, _], stroke| {
                painter.line_segment([to_screen(x, y), to_screen(a, b)], stroke);
            },
        );
        if let Some(obs) = &inspection.depth {
            depth_view::map_points(&painter, obs, &to_screen);
        }
        if point_mode && let Some(m) = self.runtime.mission() {
            crate::missions::forecast(&painter, m, to_screen);
        }
        if let Some((drive, arcs)) = &inspection.destination {
            crate::drive::paint(&painter, drive, true, *arcs, |[x, y]| Some(to_screen(x, y)));
        }
        draw_rover(
            &painter,
            to_screen(pose.x_m, pose.y_m),
            scanner_pt,
            pose.heading_deg,
            px_per_m,
        );

        if point_mode && let Some(r) = self.runtime.localization() {
            let trail = self
                .runtime
                .estimate_trail()
                .iter()
                .copied()
                .filter(|_| self.show_trail);
            crate::time_machine::pose::paint(
                &painter,
                r,
                trail,
                self.compare_poses,
                px_per_m,
                to_screen,
            );
        }
        if self.mode == WorkbenchMode::Playground && self.layers.clearance {
            for wheel in mouse_sim::chassis::wheels(self.runtime.room(), pose) {
                let pt = to_screen(wheel.xy[0], wheel.xy[1]);
                painter.circle(
                    pt,
                    (px_per_m * 0.009).clamp(1.7, 5.),
                    depth_view::wheel_color(&wheel),
                    Stroke::new(0.8_f32, Color32::BLACK),
                );
            }
        }
        if let Some(report) = &inspection.explanation {
            report.paint(
                &painter,
                avail,
                report.point.map(|[x, y, _]| to_screen(x, y)),
                self.viewport_mode != ViewportMode::Split,
            );
        }

        // Hover cell inspector badge.
        if point_mode && let Some(m) = self.runtime.mission() {
            crate::missions::paint(&painter, m, self.runtime.navigation_pose(), to_screen);
        }
        if point_mode
            && !shift_held
            && self.runtime.mission().is_none_or(|m| {
                m.phase == MissionPhase::Draft && m.stops.len() < mouse_sim::mission::MAX_STOPS
            })
        {
            if let Some(ptr) = response.hover_pos().filter(|p| map_rect.contains(*p)) {
                ctx.set_cursor_icon(egui::CursorIcon::Crosshair);
                let (x, y) = to_world(ptr);
                let pos = pos2(
                    (ptr.x + 12.).min(avail.right() - 150.),
                    (ptr.y - 28.).max(avail.top() + 4.),
                );
                painter.rect_filled(
                    Rect::from_min_size(pos, vec2(142., 22.)),
                    4.,
                    crate::time_machine::INK,
                );
                painter.text(
                    pos + vec2(7., 11.),
                    Align2::LEFT_CENTER,
                    if self.runtime.mission().is_some() {
                        format!("Add {x:+.2}  {y:+.2} m")
                    } else {
                        format!("Go  {x:+.2}  {y:+.2} m")
                    },
                    FontId::monospace(12.),
                    depth_view::FLOOR,
                );
            }
        } else if let Some(ptr) = response.hover_pos()
            && map_rect.contains(ptr)
        {
            let (wx, wy) = to_world(ptr);
            let grid = self.active_grid();
            if let Some((col, row)) = grid.cell_of(wx, wy) {
                let state = grid.state(col, row);
                let lo = grid.log_odds(col, row);
                let label = if state == CellState::Free && grid.cleared_obstacle(col, row) {
                    "Free (cleared prior obstacle)"
                } else {
                    match state {
                        CellState::Unknown => "Unknown",
                        CellState::Free => "Free",
                        CellState::Occupied => "Occupied",
                    }
                };
                let age_str = grid.change_age(col, row).map_or_else(
                    || "never changed".to_owned(),
                    |a| format!("changed {a} scans ago"),
                );
                let text = format!(
                    "({:+.1} cm, {:+.1} cm) · cell ({col}, {row}) · {label} · log-odds {lo:+.2} · {age_str}",
                    wx * 100.0,
                    wy * 100.0
                );
                let badge = Rect::from_min_size(
                    pos2(avail.left() + 12.0, avail.top() + 10.0),
                    vec2(540.0_f32.min(avail.width() - 24.0), 26.0),
                );
                painter.rect_filled(
                    badge,
                    CornerRadius::same(5),
                    Color32::from_rgba_unmultiplied(12, 20, 29, 225),
                );
                painter.text(
                    pos2(badge.left() + 10.0, badge.center().y),
                    egui::Align2::LEFT_CENTER,
                    text,
                    FontId::monospace(11.5),
                    Color32::from_rgb(220, 233, 245),
                );
            }
        }

        self.render_map_context_menu(ctx);
    }

    fn render_map_context_menu(&mut self, ctx: &Context) {
        let Some(pick) = self.map_context_pick.clone() else {
            return;
        };
        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.map_context_pick = None;
            return;
        }
        let phrase = Self::format_map_target_phrase(
            pick.pi_xy,
            pick.bearing_deg,
            pick.range_m,
            pick.is_live,
        );
        let pin = ChatMapPin {
            label: pick.landmark_name.as_ref().map_or_else(
                || format!("Chat pin ({:+.2}, {:+.2})", pick.pi_xy.0, pick.pi_xy.1),
                |n| format!("Chat: {n}"),
            ),
            desktop_xy: pick.desktop_xy,
            pi_xy: pick.pi_xy,
        };
        let mut chosen: Option<(String, Option<ChatMapPin>)> = None;
        let mut clear_pin = false;
        let mut close_menu = false;

        egui::Area::new(egui::Id::new("map_chat_context_menu"))
            .fixed_pos(pick.screen_pos + vec2(4.0_f32, 4.0_f32))
            .order(egui::Order::Foreground)
            .constrain(true)
            .show(ctx, |ui| {
                egui::Frame::new()
                    .fill(Color32::from_rgb(13, 22, 32))
                    .stroke(Stroke::new(1.0_f32, Color32::from_rgb(76, 112, 138)))
                    .corner_radius(CornerRadius::same(7))
                    .inner_margin(Margin::same(8))
                    .show(ui, |ui| {
                        ui.set_min_width(230.0_f32);
                        let hdr = format!(
                            "{} ({:+.2}, {:+.2}) · {:.2}m @ {:+.0}°",
                            if pick.is_live { "PI WORLD" } else { "MAP" },
                            pick.pi_xy.0,
                            pick.pi_xy.1,
                            pick.range_m,
                            pick.bearing_deg
                        );
                        ui.label(
                            RichText::new(hdr)
                                .font(FontId::monospace(10.0_f32))
                                .color(Color32::from_rgb(142, 172, 194)),
                        );
                        ui.separator();
                        if let Some(lm_name) = &pick.landmark_name {
                            if ui
                                .button(format!("★ Chat: Go to \"{lm_name}\""))
                                .clicked()
                            {
                                chosen = Some((
                                    format!(
                                        "Navigate to landmark \"{lm_name}\" using goto and report when settled."
                                    ),
                                    Some(pin.clone()),
                                ));
                            }
                            if ui
                                .button(format!("★ Chat: Orbit \"{lm_name}\""))
                                .clicked()
                            {
                                chosen = Some((
                                    format!(
                                        "Inspect around landmark \"{lm_name}\" using orbit_landmark if clearance allows."
                                    ),
                                    Some(pin.clone()),
                                ));
                            }
                            ui.separator();
                        }
                        if ui.button("Chat: Go to this spot").clicked() {
                            chosen = Some((
                                format!(
                                    "Go to {phrase} using goto (preview with dry_run first if unsure)."
                                ),
                                Some(pin.clone()),
                            ));
                        }
                        if ui.button("Chat: Inspect & pin this spot").clicked() {
                            chosen = Some((
                                format!(
                                    "Inspect the area near {phrase}, describe what you see, and pin any notable landmark or low obstacle."
                                ),
                                Some(pin.clone()),
                            ));
                        }
                        if ui.button("Chat: Insert coordinates").clicked() {
                            chosen = Some((
                                format!("(x_m={:+.2}, y_m={:+.2})", pick.pi_xy.0, pick.pi_xy.1),
                                Some(pin.clone()),
                            ));
                        }
                        if ui.button("Chat: Run 360° survey from here").clicked() {
                            chosen = Some((
                                "Run a 360° survey from here (survey_from_here) and summarize any low obstacles or landmarks.".to_owned(),
                                None,
                            ));
                        }
                        if self.chat_dock.map_pin().is_some() {
                            ui.separator();
                            if ui.button("Clear chat pin").clicked() {
                                clear_pin = true;
                            }
                        }
                        if ui.small_button("Cancel").clicked() {
                            close_menu = true;
                        }
                    });
            });

        if let Some((prompt, maybe_pin)) = chosen {
            self.send_map_pick_to_chat(ctx, prompt, maybe_pin);
        } else if clear_pin {
            self.chat_dock.set_map_pin(None);
            self.map_context_pick = None;
            ctx.request_repaint();
        } else if close_menu {
            self.map_context_pick = None;
        }
    }

    fn handle_headless_screenshot(&mut self, ctx: &Context) {
        let Some(path) = self.screenshot_path.clone() else {
            return;
        };
        let captured = if self.screenshot_requested {
            ctx.input(|i| {
                i.events.iter().find_map(|e| {
                    if let egui::Event::Screenshot {
                        user_data, image, ..
                    } = e
                        && user_data
                            .data
                            .as_ref()
                            .and_then(|d| d.downcast_ref::<HeadlessScreenshotTag>())
                            .is_some()
                    {
                        Some(image.clone())
                    } else {
                        None
                    }
                })
            })
        } else {
            None
        };
        if let Some(img) = captured {
            if let Some(parent) = path.parent() {
                let _ = std::fs::create_dir_all(parent);
            }
            let bytes: Vec<u8> = img
                .pixels
                .iter()
                .flat_map(|c| c.to_srgba_unmultiplied())
                .collect();
            let result = image::save_buffer(
                &path,
                &bytes,
                img.width() as u32,
                img.height() as u32,
                image::ColorType::Rgba8,
            );
            self.logger.record(
                "screenshot_saved",
                json!({
                    "path": path.display().to_string(),
                    "width": img.width(),
                    "height": img.height(),
                    "ok": result.is_ok(),
                }),
            );
            self.screenshot_path = None;
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            return;
        }

        self.rendered_frames += 1;
        let live_ready = self.mode != WorkbenchMode::Live
            || !self.live.is_connected()
            || self.live.scans_received >= 5
            || self.rendered_frames >= 90;
        let depth_ready = self.mode != WorkbenchMode::Playground
            || !self.layers.depth
            || self.runtime.depth_window().len() >= 3
            || self.rendered_frames >= 90;
        if self.rendered_frames >= 3 && live_ready && depth_ready && !self.screenshot_requested {
            self.screenshot_requested = true;
            ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(egui::UserData::new(
                HeadlessScreenshotTag,
            )));
        }
        ctx.request_repaint();
    }

    fn expire_api_screenshot(&mut self) {
        if let Some(pending) = self.pending_api_screenshot.take() {
            if Instant::now() >= pending.deadline {
                let msg = "timed out waiting for viewport screenshot event";
                self.logger.record(
                    "control_screenshot_failed",
                    json!({"path": pending.path.display().to_string(), "error": msg}),
                );
                let _ = pending.reply_tx.send(json!({ "ok": false, "error": msg }));
            } else {
                self.pending_api_screenshot = Some(pending);
            }
        }
    }

    fn handle_api_screenshot(&mut self, ctx: &Context) {
        self.expire_api_screenshot();
        let Some(pending) = self.pending_api_screenshot.take() else {
            return;
        };
        let expected_tag = ApiScreenshotTag(pending.id);
        let captured = ctx.input(|i| {
            i.events.iter().find_map(|e| {
                if let egui::Event::Screenshot {
                    user_data, image, ..
                } = e
                    && user_data
                        .data
                        .as_ref()
                        .and_then(|d| d.downcast_ref::<ApiScreenshotTag>())
                        == Some(&expected_tag)
                {
                    Some(image.clone())
                } else {
                    None
                }
            })
        });
        if let Some(img) = captured {
            if let Some(parent) = pending.path.parent()
                && !parent.as_os_str().is_empty()
                && let Err(err) = std::fs::create_dir_all(parent)
            {
                let msg = format!(
                    "cannot create screenshot directory {}: {err}",
                    parent.display()
                );
                let _ = pending.reply_tx.send(json!({ "ok": false, "error": msg }));
                return;
            }
            let bytes: Vec<u8> = img
                .pixels
                .iter()
                .flat_map(|c| c.to_srgba_unmultiplied())
                .collect();
            match image::save_buffer(
                &pending.path,
                &bytes,
                img.width() as u32,
                img.height() as u32,
                image::ColorType::Rgba8,
            ) {
                Ok(()) => {
                    let result = json!({
                        "path": pending.path.display().to_string(),
                        "width": img.width(),
                        "height": img.height(),
                    });
                    self.logger
                        .record("control_screenshot_saved", result.clone());
                    let _ = pending
                        .reply_tx
                        .send(json!({ "ok": true, "result": result }));
                }
                Err(err) => {
                    let msg = format!("failed saving screenshot {}: {err}", pending.path.display());
                    self.logger.record(
                        "control_screenshot_failed",
                        json!({"path": pending.path.display().to_string(), "error": msg}),
                    );
                    let _ = pending.reply_tx.send(json!({ "ok": false, "error": msg }));
                }
            }
            return;
        }

        self.pending_api_screenshot = Some(pending);
        ctx.request_repaint();
    }

    fn poll_pending_arena_mock(&mut self, ctx: &Context) {
        let Some(pending) = self.pending_arena_mock.take() else {
            return;
        };
        if Instant::now() >= pending.deadline {
            let _ = pending
                .reply_tx
                .send(json!({ "ok": false, "error": "arena mock preparation timed out" }));
            return;
        }
        match pending.result_rx.try_recv() {
            Ok(Ok(prepared)) => {
                match self.arena_cam.apply_prepared_mock_frame(prepared) {
                    Ok(_) => {
                        self.logger.record(
                            "control_api",
                            json!({"cmd": "arena.set_mock_frame", "ok": true}),
                        );
                        let _ = pending
                            .reply_tx
                            .send(json!({ "ok": true, "result": self.arena_cam.status_json() }));
                    }
                    Err(err) => {
                        self.logger.record(
                            "control_api",
                            json!({"cmd": "arena.set_mock_frame", "ok": false, "error": err}),
                        );
                        let _ = pending.reply_tx.send(json!({ "ok": false, "error": err }));
                    }
                }
                ctx.request_repaint();
            }
            Ok(Err(err)) => {
                self.logger.record(
                    "control_api",
                    json!({"cmd": "arena.set_mock_frame", "ok": false, "error": err}),
                );
                let _ = pending.reply_tx.send(json!({ "ok": false, "error": err }));
                ctx.request_repaint();
            }
            Err(mpsc::TryRecvError::Disconnected) => {
                let _ = pending.reply_tx.send(
                    json!({ "ok": false, "error": "arena mock preparation worker exited unexpectedly" }),
                );
                ctx.request_repaint();
            }
            Err(mpsc::TryRecvError::Empty) => {
                self.pending_arena_mock = Some(pending);
            }
        }
    }

    fn poll_control_requests(&mut self, ctx: &Context) {
        let requests = match &self.control_server {
            Some(server) => server.drain_requests(),
            None => return,
        };
        if requests.is_empty() {
            return;
        }
        for pending in requests {
            if !pending.try_claim() {
                // Waiting client already timed out and cancelled this request.
                continue;
            }
            let cmd_name = pending
                .request
                .get("cmd")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_owned();

            if cmd_name == "screenshot" {
                let Some(path_str) = pending
                    .request
                    .get("path")
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                else {
                    pending.respond_err("screenshot requires a non-empty string 'path'");
                    continue;
                };
                if self.pending_api_screenshot.is_some() {
                    pending.respond_err("another live screenshot capture is already in progress");
                    continue;
                }
                let path = PathBuf::from(path_str);
                let (_req, req_deadline, reply_tx) = pending.into_async_parts();
                let id = self.next_api_screenshot_id;
                self.next_api_screenshot_id = self.next_api_screenshot_id.wrapping_add(1);
                let deadline = req_deadline.min(Instant::now() + Duration::from_secs(10));
                self.pending_api_screenshot = Some(PendingApiScreenshot {
                    id,
                    path: path.clone(),
                    deadline,
                    reply_tx,
                });
                self.logger.record(
                    "control_api",
                    json!({"cmd": "screenshot", "path": path.display().to_string()}),
                );
                ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(egui::UserData::new(
                    ApiScreenshotTag(id),
                )));
                ctx.request_repaint();
                continue;
            }

            if cmd_name == "arena.set_mock_frame" {
                match parse_arena_mock_request(&pending.request) {
                    Err(err) => {
                        self.logger.record(
                            "control_api",
                            json!({"cmd": "arena.set_mock_frame", "ok": false, "error": err}),
                        );
                        pending.respond_err(err);
                    }
                    Ok(ArenaMockRequest::Clear) => {
                        let _ = self.arena_cam.clear_mock_frame();
                        self.arena_camera_texture = None;
                        self.arena_camera_texture_gen = 0;
                        self.logger.record(
                            "control_api",
                            json!({"cmd": "arena.set_mock_frame", "ok": true}),
                        );
                        pending.respond_ok(self.arena_cam.status_json());
                    }
                    Ok(work) => {
                        if self.pending_arena_mock.is_some() {
                            pending.respond_err(
                                "another arena mock frame preparation is already in progress",
                            );
                            continue;
                        }
                        let (_req, req_deadline, reply_tx) = pending.into_async_parts();
                        let (res_tx, res_rx) = mpsc::sync_channel(1);
                        let ctx_wake = ctx.clone();
                        match std::thread::Builder::new()
                            .name("mouse-arena-mock-prep".into())
                            .spawn(move || {
                                let res = match work {
                                    ArenaMockRequest::File(path) => {
                                        crate::arena_cam::prepare_mock_frame_file(&path)
                                    }
                                    ArenaMockRequest::Rgb { width, height, rgb } => {
                                        crate::arena_cam::prepare_mock_frame_rgb(width, height, rgb)
                                    }
                                    ArenaMockRequest::Clear => unreachable!(),
                                };
                                let _ = res_tx.send(res);
                                ctx_wake.request_repaint();
                            }) {
                            Ok(_) => {
                                self.pending_arena_mock = Some(PendingArenaMock {
                                    deadline: req_deadline,
                                    reply_tx,
                                    result_rx: res_rx,
                                });
                            }
                            Err(err) => {
                                let _ = reply_tx.send(json!({
                                    "ok": false,
                                    "error": format!("failed spawning arena mock worker: {err}"),
                                }));
                            }
                        }
                    }
                }
                ctx.request_repaint();
                continue;
            }

            if cmd_name == "quit" {
                self.logger.record("control_api", json!({"cmd": "quit"}));
                pending.respond_ok(json!({"quitting": true}));
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                ctx.request_repaint();
                continue;
            }

            match self.execute_control_request(ctx, &pending.request) {
                Ok(result) => {
                    if cmd_name != "ping"
                        && cmd_name != "state"
                        && cmd_name != "chat.state"
                        && cmd_name != "chat.turn"
                    {
                        self.logger
                            .record("control_api", json!({"cmd": cmd_name, "ok": true}));
                    }
                    pending.respond_ok(result);
                }
                Err(err) => {
                    self.logger.record(
                        "control_api",
                        json!({"cmd": cmd_name, "ok": false, "error": err}),
                    );
                    pending.respond_err(err);
                }
            }
            ctx.request_repaint();
        }
    }

    /// Execute one JSON UI Control API request directly against `MouseApp` on the UI thread.
    ///
    /// Used both by the live Unix-socket control server and by in-process functional tests.
    pub fn execute_control_request(&mut self, ctx: &Context, req: &Value) -> Result<Value, String> {
        let cmd = req
            .get("cmd")
            .and_then(Value::as_str)
            .ok_or_else(|| "control request missing string 'cmd'".to_owned())?;

        match cmd {
            "ping" => Ok(json!({
                "pid": std::process::id(),
                "version": env!("CARGO_PKG_VERSION"),
                "socket": self.control_socket_path().map(|p| p.display().to_string()),
            })),
            "state" => Ok(self.api_state_snapshot()),
            "set_mode" => {
                let raw = req
                    .get("mode")
                    .and_then(Value::as_str)
                    .ok_or_else(|| "set_mode requires string 'mode'".to_owned())?;
                let next = parse_workbench_mode(raw)?;
                if next == WorkbenchMode::Recorded && self.recorded.is_none() {
                    return Err("cannot switch to recorded mode: no recording is loaded".into());
                }
                let prev = self.mode;
                self.mode = next;
                if matches!(
                    next,
                    WorkbenchMode::Playground | WorkbenchMode::Live | WorkbenchMode::MotionLab
                ) {
                    self.playing = false;
                }
                if prev != next {
                    self.leave_click_drive();
                    self.time_machine.close();
                    self.cockpit_cmd = CockpitCommand::default();
                    self.cockpit_input = CockpitInput::default();
                    self.clear_playground_reflex();
                }
                if next != WorkbenchMode::MotionLab {
                    self.refresh_candidates();
                }
                self.logger
                    .record("mode_change", json!({"mode": format!("{next:?}")}));
                Ok(json!({ "mode": workbench_mode_slug(self.mode) }))
            }
            "set_view" => {
                let raw = req
                    .get("view")
                    .and_then(Value::as_str)
                    .ok_or_else(|| "set_view requires string 'view'".to_owned())?;
                let view = ViewportMode::parse(raw)
                    .ok_or_else(|| format!("unknown view '{raw}' (expected map, split, or fpv)"))?;
                self.viewport_mode = view;
                self.logger
                    .record("viewport_mode_change", json!({"view": format!("{view:?}")}));
                Ok(json!({ "viewport": viewport_mode_slug(self.viewport_mode) }))
            }
            "set_live_fpv" => {
                // Validate all fields before mutating state (N6).
                let next_src = match req.get("source") {
                    None => None,
                    Some(v) => match v.as_str() {
                        Some("camera") => Some(LiveFpvSource::Camera),
                        Some("sensors_3d" | "sensors3d") => Some(LiveFpvSource::Sensors3d),
                        Some("arena") => Some(LiveFpvSource::Arena),
                        _ => {
                            return Err(
                                "invalid 'source' (expected 'camera', 'sensors_3d', or 'arena')"
                                    .into(),
                            );
                        }
                    },
                };
                let next_cam = match req.get("camera_view") {
                    None => None,
                    Some(v) => match v.as_str() {
                        Some("first_person" | "1st_person" | "fpv") => {
                            Some(SensorCameraView::FirstPerson)
                        }
                        Some("chase") => Some(SensorCameraView::Chase),
                        Some("orbit") => Some(SensorCameraView::Orbit),
                        _ => {
                            return Err(
                                "invalid 'camera_view' (expected 'first_person', 'chase', or 'orbit')"
                                    .into(),
                            );
                        }
                    },
                };
                let next_pip = match req.get("pip") {
                    None => None,
                    Some(v) => Some(
                        v.as_bool()
                            .ok_or_else(|| "set_live_fpv 'pip' must be a boolean".to_owned())?,
                    ),
                };
                if let Some(src) = next_src {
                    self.set_live_fpv_source(src);
                }
                if let Some(cam) = next_cam {
                    self.set_sensor_camera_view(cam);
                }
                if let Some(pip) = next_pip {
                    self.inspector_layout.sensor_3d_camera_pip = pip;
                    self.persist_inspector_layout("set_sensor_3d_pip");
                }
                Ok(json!({
                    "live_fpv_source": live_fpv_source_slug(self.live_fpv_source),
                    "sensor_camera_view": sensor_camera_view_slug(self.sensor_camera_view),
                    "sensor_3d_camera_pip": self.inspector_layout.sensor_3d_camera_pip,
                }))
            }
            "set_zen" => {
                let enabled = req
                    .get("enabled")
                    .and_then(Value::as_bool)
                    .ok_or_else(|| "set_zen requires boolean 'enabled'".to_owned())?;
                self.set_zen_cockpit(enabled);
                Ok(json!({
                    "zen_cockpit": self.zen_cockpit,
                    "zen_active": self.zen_active(),
                }))
            }
            "fit_view" => {
                self.zoom = 1.0;
                self.pan_px = Vec2::ZERO;
                self.reset_virtual_camera();
                Ok(json!({ "zoom": self.zoom, "pan_px": [self.pan_px.x, self.pan_px.y] }))
            }
            "set_layer" => {
                let layer = req
                    .get("layer")
                    .and_then(Value::as_str)
                    .ok_or_else(|| "set_layer requires string 'layer'".to_owned())?;
                let enabled = req
                    .get("enabled")
                    .and_then(Value::as_bool)
                    .ok_or_else(|| "set_layer requires boolean 'enabled'".to_owned())?;
                match layer {
                    "frontiers" => self.show_frontiers = enabled,
                    "candidates" => self.show_candidates = enabled,
                    "changes" => self.show_changes = enabled,
                    "rays" => self.show_rays = enabled,
                    "hits" => self.show_hits = enabled,
                    "mask_wedge" => self.show_mask_wedge = enabled,
                    "truth" => self.show_truth = enabled,
                    "trail" => self.show_trail = enabled,
                    "landmarks" => self.show_landmarks = enabled,
                    "fusion" => self.show_fusion = enabled,
                    "chat_overlays" => *self.chat_dock.show_overlays_mut() = enabled,
                    "3d_lidar" => self.layers.lidar = enabled,
                    "3d_depth" => self.layers.depth = enabled,
                    "3d_camera" => self.layers.camera = enabled,
                    "3d_clearance" => self.layers.clearance = enabled,
                    "3d_reflex" => self.layers.reflex = enabled,
                    other => return Err(format!("unknown layer '{other}'")),
                }
                Ok(json!({ "layer": layer, "enabled": enabled }))
            }
            "inspector.set" => {
                // Validate the complete request before mutating inspector layout (N6).
                let do_reset = match req.get("reset") {
                    None => false,
                    Some(v) => v
                        .as_bool()
                        .ok_or_else(|| "inspector.set 'reset' must be a boolean".to_owned())?,
                };
                let secondary_open = match req.get("secondary_open") {
                    None => None,
                    Some(v) => Some(v.as_bool().ok_or_else(|| {
                        "inspector.set 'secondary_open' must be a boolean".to_owned()
                    })?),
                };
                let collapse = match req.get("collapse") {
                    None => None,
                    Some(v) => {
                        let obj = v.as_object().ok_or_else(|| {
                            "inspector.set 'collapse' must be an object".to_owned()
                        })?;
                        let key = obj.get("card").and_then(Value::as_str).ok_or_else(|| {
                            "inspector.set collapse requires string 'card'".to_owned()
                        })?;
                        let collapsed =
                            obj.get("collapsed")
                                .and_then(Value::as_bool)
                                .ok_or_else(|| {
                                    "inspector.set collapse requires boolean 'collapsed'".to_owned()
                                })?;
                        let card = InspectorCard::from_key(key)
                            .ok_or_else(|| format!("unknown inspector card '{key}'"))?;
                        Some((card, collapsed))
                    }
                };
                let move_column = match req.get("move_column") {
                    None => None,
                    Some(v) => {
                        let key = v.as_str().ok_or_else(|| {
                            "inspector.set 'move_column' must be a string".to_owned()
                        })?;
                        Some(
                            InspectorCard::from_key(key)
                                .ok_or_else(|| format!("unknown inspector card '{key}'"))?,
                        )
                    }
                };
                let move_up = match req.get("move_up") {
                    None => None,
                    Some(v) => {
                        let key = v
                            .as_str()
                            .ok_or_else(|| "inspector.set 'move_up' must be a string".to_owned())?;
                        Some(
                            InspectorCard::from_key(key)
                                .ok_or_else(|| format!("unknown inspector card '{key}'"))?,
                        )
                    }
                };
                let move_down = match req.get("move_down") {
                    None => None,
                    Some(v) => {
                        let key = v.as_str().ok_or_else(|| {
                            "inspector.set 'move_down' must be a string".to_owned()
                        })?;
                        Some(
                            InspectorCard::from_key(key)
                                .ok_or_else(|| format!("unknown inspector card '{key}'"))?,
                        )
                    }
                };
                let camera_rot = match req.get("camera_rotation_deg") {
                    None => None,
                    Some(v) => {
                        let rot = v.as_u64().ok_or_else(|| {
                            "camera_rotation_deg must be 0, 90, 180, or 270".to_owned()
                        })?;
                        if !matches!(rot, 0 | 90 | 180 | 270) {
                            return Err("camera_rotation_deg must be 0, 90, 180, or 270".into());
                        }
                        Some(rot as u16)
                    }
                };

                if do_reset {
                    self.inspector_layout.reset();
                }
                if let Some(open) = secondary_open {
                    self.inspector_layout.secondary_column_open = open;
                }
                if let Some((card, collapsed)) = collapse {
                    self.inspector_layout.set_collapsed(card, collapsed);
                }
                if let Some(card) = move_column {
                    self.inspector_layout.move_to_other_column(card);
                }
                if let Some(card) = move_up {
                    let vis: Vec<(InspectorCard, bool)> = InspectorCard::ALL
                        .iter()
                        .map(|&c| (c, self.card_is_visible(c)))
                        .collect();
                    self.inspector_layout
                        .move_up(card, |c| vis.iter().any(|&(k, v)| k == c && v));
                }
                if let Some(card) = move_down {
                    let vis: Vec<(InspectorCard, bool)> = InspectorCard::ALL
                        .iter()
                        .map(|&c| (c, self.card_is_visible(c)))
                        .collect();
                    self.inspector_layout
                        .move_down(card, |c| vis.iter().any(|&(k, v)| k == c && v));
                }
                if let Some(rot) = camera_rot {
                    self.inspector_layout.camera_rotation_deg = rot;
                }
                self.persist_inspector_layout("control_api");
                Ok(self.inspector_layout.to_json_value())
            }
            "timeline.step" => {
                if !matches!(self.mode, WorkbenchMode::Patrol | WorkbenchMode::Recorded) {
                    return Err("timeline.step requires patrol or recorded mode".into());
                }
                // Validate all fields before applying any mutations (N6).
                let next_playing =
                    match req.get("playing") {
                        None => None,
                        Some(v) => Some(v.as_bool().ok_or_else(|| {
                            "timeline.step 'playing' must be a boolean".to_owned()
                        })?),
                    };
                let next_speed = match req.get("speed") {
                    None => None,
                    Some(v) => {
                        let sp = v
                            .as_f64()
                            .ok_or_else(|| "timeline speed must be in 0.1..=16.0".to_owned())?;
                        if !sp.is_finite() || !(0.1..=16.0).contains(&sp) {
                            return Err("timeline speed must be in 0.1..=16.0".into());
                        }
                        Some(sp)
                    }
                };
                if req.get("step").is_some() && req.get("delta").is_some() {
                    return Err("timeline.step accepts 'step' or 'delta', not both".into());
                }
                let target_step = {
                    let player = self
                        .active_timeline()
                        .ok_or_else(|| "no active timeline".to_owned())?;
                    let len = player.len().max(1);
                    let cur = player.current_step();
                    if let Some(v) = req.get("step") {
                        let step = v
                            .as_u64()
                            .filter(|&n| n >= 1)
                            .ok_or_else(|| "timeline 'step' must be an integer >= 1".to_owned())?;
                        Some((step as usize).clamp(1, len))
                    } else if let Some(v) = req.get("delta") {
                        let delta = v
                            .as_i64()
                            .ok_or_else(|| "timeline 'delta' must be an integer".to_owned())?;
                        let next = (cur as i128 + i128::from(delta)).clamp(1, len as i128) as usize;
                        Some(next)
                    } else {
                        None
                    }
                };

                if let Some(playing) = next_playing {
                    self.playing = playing;
                }
                if let Some(speed) = next_speed {
                    self.speed = speed;
                }
                let mount = self.mount.clone();
                if let Some(step) = target_step {
                    if let Some(player) = self.active_timeline_mut() {
                        player.seek(step, &mount);
                    }
                    self.refresh_candidates();
                }
                let player = self.active_timeline().unwrap();
                Ok(json!({
                    "step": player.current_step(),
                    "total_steps": player.len(),
                    "playing": self.playing,
                    "speed": self.speed,
                    "phase": player.current_frame().map(|f| f.phase.as_str()),
                }))
            }
            "playground.action" => {
                if self.time_machine.is_open() {
                    return Err("Playground is paused in the time machine".into());
                }
                let action = req
                    .get("action")
                    .and_then(Value::as_str)
                    .ok_or_else(|| "playground.action requires string 'action'".to_owned())?;
                match action {
                    "mission" => {
                        let action = serde_json::from_value(req["mission"].clone())
                            .map_err(|e| format!("Invalid mission action · {e}"))?;
                        self.mission_action(action)?;
                    }
                    "localization" => {
                        let settings = serde_json::from_value(req["settings"].clone())
                            .map_err(|e| format!("Invalid localization settings · {e}"))?;
                        self.set_localization(settings)?;
                    }
                    "drive_to" => {
                        let x = req
                            .get("x_m")
                            .and_then(Value::as_f64)
                            .ok_or("drive_to requires x_m")?;
                        let y = req
                            .get("y_m")
                            .and_then(Value::as_f64)
                            .ok_or("drive_to requires y_m")?;
                        self.start_click_drive(x, y)?;
                    }
                    "stop_drive" => {
                        if self.mode != WorkbenchMode::Playground {
                            return Err("stop_drive requires the Playground".into());
                        }
                        if self.runtime.has_destination() {
                            self.runtime.execute(RuntimeCommand::CancelGoal);
                        }
                    }
                    "single_scan" => {
                        self.runtime.execute(RuntimeCommand::TriggerSingleScan {
                            advance_time_s: SCAN_DT_S,
                        });
                        self.time_machine
                            .snapshot(&self.runtime, &mut self.depth_cache);
                        self.refresh_candidates();
                    }
                    "toggle_west_box" => {
                        let present = self.runtime.snapshot().movable_box_present;
                        self.runtime
                            .execute(RuntimeCommand::SetMovableBoxPresent(!present));
                        self.logger
                            .record("obstacle_toggle", json!({"present": !present}));
                    }
                    "checkpoint" => {
                        let snap = self.runtime.snapshot();
                        self.saved_checkpoint =
                            Some((self.runtime.checkpoint(), self.depth_cache.clone()));
                        self.logger.record(
                            "runtime_checkpoint",
                            json!({"tick": snap.tick_count, "scan_seq": snap.scan_seq}),
                        );
                    }
                    "restore" => {
                        let (ckpt, cache) = self.saved_checkpoint.clone().ok_or_else(|| {
                            "no saved playground checkpoint to restore".to_owned()
                        })?;
                        self.time_machine.reset();
                        self.runtime.restore(ckpt);
                        self.retry_goal = None;
                        self.click_drive = self.runtime.has_destination();
                        self.depth_cache = cache;
                        self.clear_playground_reflex();
                        self.candidates_key = None;
                        self.refresh_candidates();
                    }
                    "reset" => {
                        self.runtime.execute(RuntimeCommand::Reset);
                        self.restart_playground_history();
                        self.candidates_key = None;
                        self.refresh_candidates();
                    }
                    "set_layout" => {
                        let slug = req
                            .get("layout")
                            .and_then(Value::as_str)
                            .ok_or_else(|| "set_layout requires string 'layout'".to_owned())?;
                        let layout = RoomLayout::parse(slug)
                            .ok_or_else(|| format!("unknown layout '{slug}'"))?;
                        self.runtime.execute(RuntimeCommand::SetLayout(layout));
                        if layout == RoomLayout::TestLane {
                            self.inspect_lane();
                        }
                        self.restart_playground_history();
                        self.saved_checkpoint = None;
                        self.candidates_key = None;
                        self.refresh_candidates();
                        self.logger
                            .record("layout_change", json!({"layout": layout.slug()}));
                    }
                    "set_controller" => {
                        let slug =
                            req.get("controller")
                                .and_then(Value::as_str)
                                .ok_or_else(|| {
                                    "set_controller requires string 'controller'".to_owned()
                                })?;
                        let ctrl = match slug {
                            "scripted" => NavControllerKind::Scripted,
                            "learned" => NavControllerKind::Learned,
                            other => {
                                return Err(format!(
                                    "unknown controller '{other}' (expected scripted or learned)"
                                ));
                            }
                        };
                        self.runtime.execute(RuntimeCommand::SetController(ctrl));
                        self.logger
                            .record("controller_change", json!({"controller": ctrl.slug()}));
                    }
                    "set_live_scanning" => {
                        let enabled =
                            req.get("enabled").and_then(Value::as_bool).ok_or_else(|| {
                                "set_live_scanning requires boolean 'enabled'".to_owned()
                            })?;
                        self.runtime
                            .execute(RuntimeCommand::SetLiveScanning(enabled));
                    }
                    "set_auto_explore" => {
                        let enabled =
                            req.get("enabled").and_then(Value::as_bool).ok_or_else(|| {
                                "set_auto_explore requires boolean 'enabled'".to_owned()
                            })?;
                        self.runtime
                            .execute(RuntimeCommand::SetAutoExplore(enabled));
                        self.click_drive = false;
                        self.logger.record(
                            "auto_explore",
                            json!({"enabled": enabled, "policy": format!("{:?}", self.policy)}),
                        );
                    }
                    "set_cruise" => {
                        let enabled = req
                            .get("enabled")
                            .and_then(Value::as_bool)
                            .ok_or_else(|| "set_cruise requires boolean 'enabled'".to_owned())?;
                        self.runtime.execute(RuntimeCommand::SetCruise(enabled));
                        if enabled {
                            self.click_drive = false;
                        }
                        self.logger
                            .record("sim_cruise", json!({"enabled": enabled}));
                    }
                    other => return Err(format!("unknown playground action '{other}'")),
                }
                let snap = self.runtime.snapshot();
                Ok(json!({
                    "layout": snap.layout.slug(),
                    "controller": snap.controller.slug(),
                    "scan_seq": snap.scan_seq,
                    "tick_count": snap.tick_count,
                    "live_scanning": snap.live_scanning,
                    "auto_explore": snap.auto_explore,
                    "cruise": snap.cruise,
                    "movable_box_present": snap.movable_box_present,
                    "has_checkpoint": self.saved_checkpoint.is_some(),
                    "drive": self.click_drive_state(),
                "localization": self.runtime.localization(),
                "mission": self.runtime.mission().map(|m|m.as_ref()),
                }))
            }
            "live.connect" => {
                // Guard regardless of whether a target was supplied so repeated calls
                // never reset observations or freeze an active recording (N7).
                if self.live.is_connected() {
                    return Err(
                        "live rover is already connected; call live.disconnect first".into(),
                    );
                }
                if let Some(target) = req.get("target") {
                    let target = target
                        .as_str()
                        .map(str::trim)
                        .filter(|s| !s.is_empty())
                        .ok_or_else(|| {
                            "live.connect 'target' must be a non-empty string".to_owned()
                        })?;
                    self.live.target = target.to_owned();
                }
                self.last_stop = None;
                self.live.connect();
                self.logger
                    .record("live_connect", json!({"target": self.live.target}));
                Ok(json!({
                    "target": self.live.target,
                    "connected": self.live.is_connected(),
                    "status": live_status_str(&self.live.status),
                }))
            }
            "live.disconnect" => {
                self.last_stop = None;
                self.live.disconnect();
                self.logger.record("live_disconnect", json!({}));
                Ok(json!({
                    "connected": self.live.is_connected(),
                    "status": live_status_str(&self.live.status),
                }))
            }
            "live.stop" => {
                // B1: Disarm motion, clear cockpit commands, and suppress any further
                // manual drive in this pass before queuing STOP to live transports.
                let dispatch = self.live.emergency_stop_with_dispatch();
                self.cockpit_cmd = CockpitCommand::default();
                self.cockpit_input = CockpitInput::default();
                self.gamepad_was_driving = false;
                self.suppress_live_drive_pass = Some(ctx.cumulative_pass_nr());
                self.logger.record(
                    "live_estop",
                    json!({
                        "source": "control_api",
                        "disarmed": true,
                        "stage2_http_queued": dispatch.stage2_http_queued,
                        "teleop_udp_queued": dispatch.teleop_udp_queued,
                    }),
                );
                if !dispatch.any_queued() {
                    return Err(
                        "no live rover motion transport available (local motion controls disarmed)"
                            .into(),
                    );
                }
                Ok(json!({
                    "queued": true,
                    "acknowledged": false,
                    "transport_available": true,
                    "stage2_http_queued": dispatch.stage2_http_queued,
                    "teleop_udp_queued": dispatch.teleop_udp_queued,
                    "disarmed": true,
                }))
            }
            "live.set" => {
                // Validate all fields before mutating state (N6).
                let next_integrate =
                    match req.get("integrate_map") {
                        None => None,
                        Some(v) => Some(v.as_bool().ok_or_else(|| {
                            "live.set 'integrate_map' must be a boolean".to_owned()
                        })?),
                    };
                let next_pose = match req.get("pose") {
                    None => None,
                    Some(v) => {
                        let pose_obj = v
                            .as_object()
                            .ok_or_else(|| "live.set 'pose' must be an object".to_owned())?;
                        let x_m = pose_obj
                            .get("x_m")
                            .and_then(Value::as_f64)
                            .filter(|v| v.is_finite())
                            .ok_or_else(|| "pose.x_m must be a finite number".to_owned())?;
                        let y_m = pose_obj
                            .get("y_m")
                            .and_then(Value::as_f64)
                            .filter(|v| v.is_finite())
                            .ok_or_else(|| "pose.y_m must be a finite number".to_owned())?;
                        let heading_deg = pose_obj
                            .get("heading_deg")
                            .and_then(Value::as_f64)
                            .filter(|v| v.is_finite())
                            .ok_or_else(|| "pose.heading_deg must be a finite number".to_owned())?;
                        Some(Pose {
                            x_m,
                            y_m,
                            heading_deg,
                        })
                    }
                };
                if let Some(integrate) = next_integrate {
                    self.live.integrate_map = integrate;
                }
                if let Some(pose) = next_pose {
                    self.live.set_pose_with_label(pose, "Control API pose");
                    self.candidates_key = None;
                    self.refresh_candidates();
                }
                let p = self.live.pose();
                Ok(json!({
                    "integrate_map": self.live.integrate_map,
                    "pose": { "x_m": p.x_m, "y_m": p.y_m, "heading_deg": p.heading_deg },
                }))
            }
            "live.console_page" => {
                let page = req
                    .get("page")
                    .and_then(Value::as_str)
                    .ok_or_else(|| "live.console_page requires string 'page'".to_owned())?;
                if !crate::displays::CONSOLE_PAGES
                    .iter()
                    .any(|(key, _)| *key == page)
                {
                    return Err(format!(
                        "invalid console page '{page}' (expected face|radar|controls|thought|imu|canvas)"
                    ));
                }
                if !self.live.set_console_page(page) {
                    return Err("live console page requires an active live connection".to_owned());
                }
                Ok(json!({ "page": page, "dispatched": true }))
            }
            "arena.status" => Ok(self.arena_cam.status_json()),
            "arena.set_stream" => {
                let enabled = req
                    .get("enabled")
                    .and_then(Value::as_bool)
                    .ok_or_else(|| "arena.set_stream requires boolean 'enabled'".to_owned())?;
                self.arena_cam.set_stream_enabled(enabled);
                Ok(self.arena_cam.status_json())
            }
            "arena.set_allow_mouse" => {
                let enabled = req
                    .get("enabled")
                    .and_then(Value::as_bool)
                    .ok_or_else(|| "arena.set_allow_mouse requires boolean 'enabled'".to_owned())?;
                self.arena_cam.set_allow_agent_view(enabled);
                Ok(self.arena_cam.status_json())
            }
            "arena.set_mock_frame" => match parse_arena_mock_request(req)? {
                ArenaMockRequest::Clear => {
                    let _ = self.arena_cam.clear_mock_frame();
                    self.arena_camera_texture = None;
                    self.arena_camera_texture_gen = 0;
                    Ok(self.arena_cam.status_json())
                }
                ArenaMockRequest::File(path) => {
                    self.arena_cam.set_mock_frame_file(&path)?;
                    Ok(self.arena_cam.status_json())
                }
                ArenaMockRequest::Rgb { width, height, rgb } => {
                    self.arena_cam.set_mock_frame_rgb(width, height, rgb)?;
                    Ok(self.arena_cam.status_json())
                }
            },
            "chat.state" => {
                let include_turns = req
                    .get("include_turns")
                    .and_then(Value::as_bool)
                    .unwrap_or(false);
                Ok(self.chat_dock.api_state(include_turns))
            }
            "chat.turn" => {
                let sid = req
                    .get("session_id")
                    .and_then(Value::as_str)
                    .filter(|s| !s.is_empty())
                    .ok_or_else(|| "chat.turn requires non-empty string 'session_id'".to_owned())?;
                let tid = req
                    .get("turn_id")
                    .and_then(Value::as_str)
                    .filter(|s| !s.is_empty())
                    .ok_or_else(|| "chat.turn requires non-empty string 'turn_id'".to_owned())?;
                Ok(self.chat_dock.api_turn(sid, tid))
            }
            "chat.open" => {
                let open = req
                    .get("open")
                    .and_then(Value::as_bool)
                    .ok_or_else(|| "chat.open requires boolean 'open'".to_owned())?;
                self.chat_dock.api_open(open);
                Ok(self.chat_dock.api_summary())
            }
            "chat.connect" => {
                let profile = req
                    .get("profile")
                    .and_then(Value::as_str)
                    .map(ToOwned::to_owned);
                let demo = req.get("demo").and_then(Value::as_bool).unwrap_or(false);
                let live_http_url = self
                    .live
                    .stage2_http_addr()
                    .map(chat_dock::normalize_http_url);
                let arena_cam_url = self.arena_cam.bridge_url().map(str::to_owned);
                self.chat_dock.api_connect(
                    ctx,
                    profile,
                    demo,
                    live_http_url.as_deref(),
                    arena_cam_url.as_deref(),
                )
            }
            "chat.disconnect" => {
                self.chat_dock.disconnect();
                Ok(self.chat_dock.api_summary())
            }
            "chat.new_session" => self.chat_dock.api_new_session(ctx),
            "chat.select_session" => {
                let sid = req
                    .get("session_id")
                    .and_then(Value::as_str)
                    .ok_or_else(|| "chat.select_session requires string 'session_id'".to_owned())?;
                self.chat_dock.api_select_session(ctx, sid.to_owned())
            }
            "chat.set_motion_mode" => {
                let raw = req
                    .get("mode")
                    .and_then(Value::as_str)
                    .ok_or_else(|| "chat.set_motion_mode requires string 'mode'".to_owned())?;
                let mode = match raw {
                    "read_only" => playtime_chat_ui::MotionMode::ReadOnly,
                    "armed" => playtime_chat_ui::MotionMode::Armed,
                    other => {
                        return Err(format!(
                            "unknown motion mode '{other}' (expected read_only or armed)"
                        ));
                    }
                };
                self.chat_dock.api_set_motion_mode(ctx, mode)
            }
            "chat.send" => {
                let prompt = req
                    .get("prompt")
                    .and_then(Value::as_str)
                    .ok_or_else(|| "chat.send requires string 'prompt'".to_owned())?;
                let session_id = req
                    .get("session_id")
                    .and_then(Value::as_str)
                    .map(ToOwned::to_owned);
                self.chat_dock
                    .api_send_prompt(ctx, prompt.to_owned(), session_id)
            }
            "chat.queue_prompt" => {
                let prompt = req
                    .get("prompt")
                    .and_then(Value::as_str)
                    .filter(|s| !s.trim().is_empty())
                    .ok_or_else(|| {
                        "chat.queue_prompt requires non-empty string 'prompt'".to_owned()
                    })?;
                self.chat_dock
                    .queue_prompt_from_map(prompt.to_owned(), None);
                Ok(self.chat_dock.api_summary())
            }
            "chat.stop_turn" => {
                let turn_id = req
                    .get("turn_id")
                    .and_then(Value::as_str)
                    .map(ToOwned::to_owned);
                self.chat_dock.api_stop_turn(ctx, turn_id)
            }
            "chat.start_behavior" => {
                let raw = req
                    .get("behavior")
                    .and_then(Value::as_str)
                    .ok_or_else(|| "chat.start_behavior requires string 'behavior'".to_owned())?;
                let behavior = match raw {
                    "explorer" => playtime_chat_ui::BehaviorId::Explorer,
                    "return_home" => playtime_chat_ui::BehaviorId::ReturnHome,
                    other => {
                        return Err(format!(
                            "unknown behavior '{other}' (expected explorer or return_home)"
                        ));
                    }
                };
                let max_stops = req
                    .get("max_stops")
                    .and_then(Value::as_u64)
                    .unwrap_or(4)
                    .clamp(1, 32) as u32;
                let return_home = req
                    .get("return_home")
                    .and_then(Value::as_bool)
                    .unwrap_or(true);
                self.chat_dock
                    .api_start_behavior(ctx, behavior, max_stops, return_home)
            }
            "chat.behavior_control" => {
                let action = req
                    .get("action")
                    .and_then(Value::as_str)
                    .ok_or_else(|| "chat.behavior_control requires string 'action'".to_owned())?;
                self.chat_dock.api_behavior_control(ctx, action)
            }
            "chat.proposal" => {
                let action = req
                    .get("action")
                    .and_then(Value::as_str)
                    .ok_or_else(|| "chat.proposal requires string 'action'".to_owned())?;
                let turn_id = req
                    .get("turn_id")
                    .and_then(Value::as_str)
                    .ok_or_else(|| "chat.proposal requires string 'turn_id'".to_owned())?;
                let card_id = req
                    .get("card_id")
                    .and_then(Value::as_str)
                    .ok_or_else(|| "chat.proposal requires string 'card_id'".to_owned())?;
                self.chat_dock.api_proposal_action(
                    ctx,
                    action,
                    turn_id.to_owned(),
                    card_id.to_owned(),
                )
            }
            "chat.notes" => Ok(self.chat_dock.api_notes()),
            "chat.save_notes" => {
                let content = req
                    .get("content")
                    .and_then(Value::as_str)
                    .ok_or_else(|| "chat.save_notes requires string 'content'".to_owned())?;
                self.chat_dock.api_save_notes(ctx, content.to_owned())
            }
            "chat.clear_notes" => self.chat_dock.api_clear_notes(ctx),
            "chat.emergency_stop" => self.chat_dock.api_emergency_stop(ctx),
            "chat.confirm_unplugged" => self.chat_dock.api_confirm_unplugged(ctx),
            other => Err(format!("unknown control command '{other}'")),
        }
    }

    fn api_state_snapshot(&self) -> Value {
        let pg = self.runtime.snapshot();
        let pg_pose = self.runtime.pose();
        let live_pose = self.live.pose();
        let timeline = self.active_timeline().map(|t| {
            json!({
                "step": t.current_step(),
                "total_steps": t.len(),
                "playing": self.playing,
                "speed": self.speed,
                "phase": t.current_frame().map(|f| f.phase.as_str()),
            })
        });
        json!({
            "pid": std::process::id(),
            "mode": workbench_mode_slug(self.mode),
            "time_machine_open": self.time_machine.is_open(),
            "viewport": viewport_mode_slug(self.viewport_mode),
            "live_fpv_source": live_fpv_source_slug(self.live_fpv_source),
            "sensor_camera_view": sensor_camera_view_slug(self.sensor_camera_view),
            "zen_cockpit": self.zen_cockpit,
            "zen_active": self.zen_active(),
            "zoom": self.zoom,
            "pan_px": [self.pan_px.x, self.pan_px.y],
            "layers": {
                "frontiers": self.show_frontiers,
                "candidates": self.show_candidates,
                "changes": self.show_changes,
                "rays": self.show_rays,
                "hits": self.show_hits,
                "mask_wedge": self.show_mask_wedge,
                "truth": self.show_truth,
                "trail": self.show_trail,
                "landmarks": self.show_landmarks,
                "fusion": self.show_fusion,
                "chat_overlays": self.chat_dock.show_overlays(),
                "3d_lidar": self.layers.lidar,
                "3d_depth": self.layers.depth,
                "3d_camera": self.layers.camera,
                "3d_clearance": self.layers.clearance,
                "3d_reflex": self.layers.reflex,
            },
            "inspector": self.inspector_layout.to_json_value(),
            "timeline": timeline,
            "playground": {
                "layout": pg.layout.slug(),
                "controller": pg.controller.slug(),
                "drive": self.click_drive_state(),
                "localization": self.runtime.localization(),
                "mission": self.runtime.mission().map(|m|m.as_ref()),
                "scan_seq": pg.scan_seq,
                "tick_count": pg.tick_count,
                "live_scanning": pg.live_scanning,
                "auto_explore": pg.auto_explore,
                "cruise": pg.cruise,
                "movable_box_present": pg.movable_box_present,
                "pose": {
                    "x_m": pg_pose.x_m,
                    "y_m": pg_pose.y_m,
                    "heading_deg": pg_pose.heading_deg,
                },
            },
            "live": {
                "target": self.live.target,
                "status": live_status_str(&self.live.status),
                "connected": self.live.is_connected(),
                "scans_received": self.live.scans_received,
                "integrate_map": self.live.integrate_map,
                "stage2_http": self.live.stage2_http_addr(),
                "stage2_motion_enabled": self.live.stage2_motion_enabled,
                "step_armed": self.live.step_armed,
                "stepping": self.live.is_stepping(),
                "auto_stepping": self.live.is_auto_stepping(),
                "roaming": self.live.is_roaming(),
                "landmarks_count": self.live.landmarks.len(),
                "pose": {
                    "x_m": live_pose.x_m,
                    "y_m": live_pose.y_m,
                    "heading_deg": live_pose.heading_deg,
                },
                "charge_alert_soc_pct": self.live.power.as_ref().and_then(|p| p.charge_alert_soc_pct),
                "charge_alert_reached": self.live.power.as_ref().is_some_and(|p| p.charge_alert_reached),
                "displays": {
                    "oled_fresh": self.live.oled_display.as_ref().is_some_and(crate::displays::LiveOledDisplay::is_fresh),
                    "oled_mode": self.live.oled_display.as_ref().filter(|o| o.is_fresh()).map(|o| o.mode.as_str()),
                    "oled_layout": self.live.oled_display.as_ref().filter(|o| o.is_fresh()).map(|o| o.layout.as_str()),
                    "oled_has_bitmap": self.live.oled_display.as_ref().is_some_and(|o| o.is_fresh() && o.bitmap.is_some()),
                    "console_fresh": self.live.console_display.as_ref().is_some_and(crate::displays::LiveConsoleDisplay::is_fresh),
                    "console_has_display": self.live.console_display.as_ref().is_some_and(|c| c.is_fresh() && c.has_display),
                    "console_connected": self.live.console_display.as_ref().is_some_and(|c| c.is_fresh() && c.connected),
                    "console_page": self.live.console_display.as_ref().filter(|c| c.is_fresh()).map(|c| c.page.as_str()),
                    "console_pill": self.live.console_display.as_ref().filter(|c| c.is_fresh() && c.has_display).map(|c| c.display.pill.as_str()),
                    "console_has_canvas": self.live.console_display.as_ref().is_some_and(|c| c.is_fresh() && c.canvas.is_some()),
                },
            },
            "motion_lab": {
                "traces_count": self.motion_lab.traces.len(),
                "selected": self.motion_lab.selected,
                "current_label": self.motion_lab.current().map(|t| t.trace.label.as_str()),
            },
            "arena_camera": self.arena_cam.status_json(),
            "chat": self.chat_dock.api_summary(),
            "control_socket": self.control_socket_path().map(|p| p.display().to_string()),
            "log_path": self.logger.path().map(|p| p.display().to_string()),
        })
    }
}

fn parse_workbench_mode(raw: &str) -> Result<WorkbenchMode, String> {
    match raw {
        "patrol" => Ok(WorkbenchMode::Patrol),
        "playground" => Ok(WorkbenchMode::Playground),
        "recorded" => Ok(WorkbenchMode::Recorded),
        "live" => Ok(WorkbenchMode::Live),
        "motion-lab" | "motion_lab" => Ok(WorkbenchMode::MotionLab),
        other => Err(format!(
            "unknown mode '{other}' (expected patrol, playground, recorded, live, or motion-lab)"
        )),
    }
}

fn workbench_mode_slug(mode: WorkbenchMode) -> &'static str {
    match mode {
        WorkbenchMode::Patrol => "patrol",
        WorkbenchMode::Playground => "playground",
        WorkbenchMode::Recorded => "recorded",
        WorkbenchMode::Live => "live",
        WorkbenchMode::MotionLab => "motion-lab",
    }
}

fn viewport_mode_slug(view: ViewportMode) -> &'static str {
    match view {
        ViewportMode::Map => "map",
        ViewportMode::Split => "split",
        ViewportMode::Fpv => "fpv",
    }
}

fn live_fpv_source_slug(src: LiveFpvSource) -> &'static str {
    match src {
        LiveFpvSource::Camera => "camera",
        LiveFpvSource::Sensors3d => "sensors_3d",
        LiveFpvSource::Arena => "arena",
    }
}

fn sensor_camera_view_slug(view: SensorCameraView) -> &'static str {
    match view {
        SensorCameraView::FirstPerson => "first_person",
        SensorCameraView::Chase => "chase",
        SensorCameraView::Orbit => "orbit",
    }
}

fn live_status_str(status: &LiveStatus) -> String {
    match status {
        LiveStatus::Disconnected => "disconnected".to_owned(),
        LiveStatus::Connecting => "connecting".to_owned(),
        LiveStatus::Streaming(src) => format!("streaming:{src}"),
        LiveStatus::Error(err) => format!("error:{err}"),
    }
}

impl eframe::App for MouseApp {
    fn logic(&mut self, ctx: &Context, _frame: &mut eframe::Frame) {
        self.pump_background_and_control(ctx);
    }

    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        // Only an interactive native window should listen for physical
        // input. Headless draw calls must not take over a simulated drive.
        if self.gamepad.is_none() && self.screenshot_path.is_none() {
            let gamepad = GamepadMonitor::spawn();
            let ctx = ui.ctx().clone();
            gamepad.set_on_event(move || ctx.request_repaint());
            self.gamepad = Some(gamepad);
        }
        self.draw(ui);
    }
}

fn inspector_card_frame() -> egui::Frame {
    egui::Frame::new()
        .fill(Color32::from_rgb(15, 22, 30))
        .stroke(Stroke::new(1.0_f32, Color32::from_rgb(36, 52, 68)))
        .corner_radius(CornerRadius::same(7))
        .inner_margin(Margin::symmetric(10, 8))
}

fn metric_card(ui: &mut Ui, title: &str, value: &str, subtitle: &str, accent: Color32) {
    egui::Frame::NONE
        .fill(Color32::from_rgb(18, 30, 42))
        .stroke(Stroke::new(1.0_f32, Color32::from_rgb(38, 55, 70)))
        .corner_radius(CornerRadius::same(7))
        .inner_margin(Margin::symmetric(8, 7))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.vertical(|ui| {
                ui.label(
                    RichText::new(title)
                        .size(11.5)
                        .color(Color32::from_rgb(162, 182, 199)),
                );
                ui.label(RichText::new(value).size(17.5).strong().color(accent));
                ui.label(
                    RichText::new(subtitle)
                        .size(10.5)
                        .color(Color32::from_rgb(142, 162, 180)),
                );
            });
        });
}

fn lerp_color(a: Color32, b: Color32, t: f32) -> Color32 {
    let t = t.clamp(0.0, 1.0);
    let mix = |x: u8, y: u8| (f32::from(x) + (f32::from(y) - f32::from(x)) * t).round() as u8;
    Color32::from_rgb(mix(a.r(), b.r()), mix(a.g(), b.g()), mix(a.b(), b.b()))
}

fn draw_wedge(painter: &Painter, origin: Pos2, start_deg: f64, end_deg: f64, radius_px: f32) {
    let steps = 18;
    let mut pts = Vec::with_capacity(steps + 2);
    pts.push(origin);
    for i in 0..=steps {
        let deg = start_deg + (end_deg - start_deg) * (i as f64 / steps as f64);
        let (sin, cos) = deg.to_radians().sin_cos();
        pts.push(pos2(
            origin.x + radius_px * sin as f32,
            origin.y - radius_px * cos as f32,
        ));
    }
    painter.add(egui::Shape::convex_polygon(
        pts,
        Color32::from_rgba_unmultiplied(236, 151, 214, 28),
        Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(236, 151, 214, 95)),
    ));
}

fn draw_dashed_segment(
    painter: &Painter,
    from: Pos2,
    to: Pos2,
    dash_px: f32,
    gap_px: f32,
    stroke: Stroke,
) {
    let delta = to - from;
    let total = delta.length();
    if !total.is_finite() || total <= 0.5_f32 {
        return;
    }
    let dir = delta / total;
    let step = (dash_px + gap_px).max(1.0_f32);
    // Cap dash iterations so out-of-range coordinates can never stall UI rendering.
    let max_total = total.min(step * 512.0_f32);
    let mut dist = 0.0_f32;
    while dist < max_total {
        let end = (dist + dash_px).min(max_total);
        painter.line_segment([from + dir * dist, from + dir * end], stroke);
        dist += step;
    }
}

fn draw_rover(
    painter: &Painter,
    chassis_pt: Pos2,
    scanner_pt: Pos2,
    heading_deg: f64,
    px_per_m: f32,
) {
    let heading = heading_deg.to_radians() as f32;
    rover::draw(
        painter,
        rover::View::Map,
        chassis_pt,
        px_per_m,
        heading,
        rover::project_map,
    );

    // Keep heading and the session's calibrated laser origin legible at room scale.
    let (sin, cos) = heading.sin_cos();
    let fwd = vec2(sin, -cos);
    let right = vec2(cos, sin);
    // On a zoomed-out split map the whole rover may be only seven pixels
    // wide. Move the pointer clear of the scanner without scaling the body.
    let tip = chassis_pt + fwd * (ROVER_RADIUS_M * px_per_m).max(13.0);
    let size = (0.043 * px_per_m).clamp(5.5, 10.0);
    let base = tip - fwd * size;
    painter.add(egui::Shape::convex_polygon(
        vec![base - right * size, tip, base + right * size],
        Color32::from_rgb(105, 255, 206),
        Stroke::new(1.1_f32, Color32::from_rgb(10, 32, 39)),
    ));
    painter.circle(
        scanner_pt,
        (rover::LASER_RADIUS_M as f32 * px_per_m).clamp(2.0, 3.6),
        Color32::from_rgb(236, 151, 214),
        Stroke::new(0.8_f32, Color32::from_rgb(45, 28, 45)),
    );
}

fn draw_cockpit_bar(ui: &mut Ui, label: &str, value: f32, fill_color: Color32) {
    let frac = value.clamp(0.0, 1.0);
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 3.0;
        ui.label(
            RichText::new(label)
                .font(FontId::monospace(9.5))
                .color(Color32::from_rgb(142, 162, 180)),
        );
        let (rect, _) = ui.allocate_exact_size(vec2(48.0, 10.0), Sense::hover());
        let painter = ui.painter();
        painter.rect_filled(rect, 3.0_f32, Color32::from_rgb(22, 34, 46));
        if frac > 0.01 {
            let fill =
                Rect::from_min_max(rect.min, pos2(rect.min.x + rect.width() * frac, rect.max.y));
            painter.rect_filled(fill, 3.0_f32, fill_color);
        }
        painter.rect_stroke(
            rect,
            3.0_f32,
            Stroke::new(1.0_f32, Color32::from_rgb(46, 66, 84)),
            StrokeKind::Inside,
        );
    });
}

fn draw_cockpit_steer_bar(ui: &mut Ui, steer: f32) {
    let s = steer.clamp(-1.0, 1.0);
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 3.0;
        ui.label(
            RichText::new("STR")
                .font(FontId::monospace(9.5))
                .color(Color32::from_rgb(142, 162, 180)),
        );
        let (rect, _) = ui.allocate_exact_size(vec2(64.0, 10.0), Sense::hover());
        let painter = ui.painter();
        painter.rect_filled(rect, 3.0_f32, Color32::from_rgb(22, 34, 46));
        let cx = rect.center().x;
        painter.line_segment(
            [pos2(cx, rect.min.y), pos2(cx, rect.max.y)],
            Stroke::new(1.0_f32, Color32::from_rgb(76, 98, 118)),
        );
        if s.abs() > 0.02 {
            let x1 = cx + (rect.width() * 0.5) * s;
            let fill = Rect::from_min_max(
                pos2(cx.min(x1), rect.min.y + 1.0),
                pos2(cx.max(x1), rect.max.y - 1.0),
            );
            painter.rect_filled(fill, 2.0_f32, Color32::from_rgb(105, 227, 206));
        }
        painter.rect_stroke(
            rect,
            3.0_f32,
            Stroke::new(1.0_f32, Color32::from_rgb(46, 66, 84)),
            StrokeKind::Inside,
        );
    });
}

fn format_remaining_hm(minutes: f64) -> String {
    let total = minutes.max(0.0).round() as u64;
    let h = total / 60;
    let m = total % 60;
    if h > 0 {
        format!("~{h}h {m:02}m left")
    } else {
        format!("~{m}m left")
    }
}

/// Graphical + numeric 3S Li-ion battery life remaining estimator widget for Live Rover.
fn draw_battery_estimator_widget(
    ui: &mut Ui,
    tel_volts: f64,
    power: Option<&crate::live::LivePowerStatus>,
) {
    let soc_pct = power.map_or_else(
        || moused::power::estimate_soc_from_ocv(tel_volts + 0.125),
        |p| p.soc_pct,
    );
    let soc_frac = (soc_pct / 100.0).clamp(0.0, 1.0) as f32;
    let state = power.map_or(moused::power::PowerState::Unknown, |p| p.state);
    let level = power.map_or(moused::power::BatteryLevel::Ok, |p| p.level);
    let on_charger = state.is_on_charger();
    let charge_alert_reached = on_charger && power.is_some_and(|p| p.charge_alert_reached);
    let calibrated = power.is_some_and(|p| p.soc_calibrated);

    let fill_col = if on_charger {
        Color32::from_rgb(71, 240, 166)
    } else if level == moused::power::BatteryLevel::Critical || soc_pct < 15.0 {
        Color32::from_rgb(255, 110, 110)
    } else if level == moused::power::BatteryLevel::Low || soc_pct < 38.0 {
        Color32::from_rgb(255, 187, 105)
    } else {
        Color32::from_rgb(82, 228, 204)
    };

    let primary_status = match state {
        moused::power::PowerState::Full => "Full".to_owned(),
        moused::power::PowerState::Charging if charge_alert_reached => "Charged".to_owned(),
        moused::power::PowerState::Charging => "Charging".to_owned(),
        _ => power
            .and_then(|p| p.remaining_minutes)
            .map(format_remaining_hm)
            .unwrap_or_else(|| "est.".to_owned()),
    };

    let frame = egui::Frame::new()
        .fill(if charge_alert_reached {
            Color32::from_rgb(12, 34, 28)
        } else {
            Color32::from_rgb(13, 24, 34)
        })
        .stroke(Stroke::new(
            if charge_alert_reached {
                1.4_f32
            } else {
                1.0_f32
            },
            if charge_alert_reached {
                Color32::from_rgb(71, 240, 166)
            } else {
                Color32::from_rgb(38, 56, 72)
            },
        ))
        .corner_radius(CornerRadius::same(6))
        .inner_margin(egui::Margin::symmetric(8, 6));

    let resp = frame
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                // Graphical battery icon: shell + cap + smooth fill + quarter dividers + bolt glyph.
                let (icon_rect, _) = ui.allocate_exact_size(vec2(60.0, 26.0), Sense::hover());
                let painter = ui.painter();
                let body = Rect::from_min_size(
                    pos2(icon_rect.min.x, icon_rect.min.y + 1.0),
                    vec2(53.0, 24.0),
                );
                let cap = Rect::from_min_size(
                    pos2(body.max.x + 1.0, body.center().y - 5.0),
                    vec2(4.0, 10.0),
                );
                painter.rect_filled(body, CornerRadius::same(4), Color32::from_rgb(9, 16, 23));
                painter.rect_filled(cap, CornerRadius::same(2), Color32::from_rgb(130, 152, 170));

                let inner = body.shrink(3.0);
                let fill_w = (inner.width() * soc_frac).clamp(0.0, inner.width());
                if fill_w >= 1.0 {
                    let fill_rect = Rect::from_min_size(inner.min, vec2(fill_w, inner.height()));
                    painter.rect_filled(fill_rect, CornerRadius::same(2), fill_col);
                }

                // Subtle 25% / 50% / 75% cell division hairlines.
                for q in [0.25_f32, 0.50, 0.75] {
                    let x = inner.min.x + inner.width() * q;
                    painter.line_segment(
                        [pos2(x, inner.min.y + 1.0), pos2(x, inner.max.y - 1.0)],
                        Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(10, 17, 24, 150)),
                    );
                }

                painter.rect_stroke(
                    body,
                    CornerRadius::same(4),
                    Stroke::new(1.5_f32, Color32::from_rgb(136, 158, 176)),
                    StrokeKind::Inside,
                );

                // Crisp two-triangle lightning bolt overlay when actively charging.
                if on_charger {
                    let c = body.center();
                    let top_tri = vec![
                        pos2(c.x + 2.0, c.y - 7.0),
                        pos2(c.x - 4.0, c.y + 1.0),
                        pos2(c.x + 0.5, c.y + 1.0),
                    ];
                    let bot_tri = vec![
                        pos2(c.x - 0.5, c.y - 1.0),
                        pos2(c.x + 4.0, c.y - 1.0),
                        pos2(c.x - 2.0, c.y + 7.0),
                    ];
                    for tri in [top_tri, bot_tri] {
                        painter.add(egui::Shape::convex_polygon(
                            tri,
                            Color32::from_rgb(245, 255, 250),
                            Stroke::new(0.8_f32, Color32::from_rgb(10, 20, 26)),
                        ));
                    }
                }

                ui.add_space(4.0_f32);
                ui.vertical(|ui| {
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(format!("{soc_pct:.0}%"))
                                .size(15.5_f32)
                                .strong()
                                .color(fill_col),
                        );
                        ui.label(
                            RichText::new(&primary_status)
                                .font(FontId::monospace(11.5))
                                .strong()
                                .color(Color32::from_rgb(224, 236, 246)),
                        );
                        if !calibrated {
                            ui.label(
                                RichText::new("est")
                                    .font(FontId::monospace(9.5))
                                    .color(Color32::from_rgb(132, 152, 170)),
                            );
                        }
                    });
                    let mut detail = format!("{tel_volts:.2} V");
                    if let Some(p) = power {
                        if let Some(w) = p.ema_load_w {
                            detail.push_str(&format!(" · {w:.1} W"));
                        }
                        detail.push_str(&format!(" · {:.1} Wh", p.remaining_wh));
                        if p.dv_dt_v_per_min.abs() >= 0.02 {
                            detail.push_str(&format!(" ({:+.2} V/m)", p.dv_dt_v_per_min));
                        }
                    }
                    ui.label(
                        RichText::new(detail)
                            .font(FontId::monospace(10.5))
                            .color(Color32::from_rgb(154, 176, 194)),
                    );
                    if charge_alert_reached {
                        let target = power
                            .and_then(|p| p.charge_alert_soc_pct)
                            .unwrap_or(moused::power::DEFAULT_CHARGE_ALERT_SOC_PCT);
                        let accent = Color32::from_rgb(96, 248, 182);
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 4.0;
                            let (chk, _) = ui.allocate_exact_size(vec2(10.0, 10.0), Sense::hover());
                            let p = ui.painter();
                            let s = Stroke::new(1.8_f32, accent);
                            p.line_segment(
                                [
                                    pos2(chk.min.x + 1.0, chk.min.y + 5.5),
                                    pos2(chk.min.x + 3.8, chk.max.y - 1.5),
                                ],
                                s,
                            );
                            p.line_segment(
                                [
                                    pos2(chk.min.x + 3.8, chk.max.y - 1.5),
                                    pos2(chk.max.x - 1.0, chk.min.y + 1.5),
                                ],
                                s,
                            );
                            let ready_label = if soc_pct + 0.05 >= target {
                                format!("Ready to unplug (≥{target:.0}%)")
                            } else {
                                "Ready to unplug (Full)".to_owned()
                            };
                            ui.label(
                                RichText::new(ready_label)
                                    .font(FontId::monospace(10.0))
                                    .strong()
                                    .color(accent),
                            );
                        });
                    }
                });
            });
        })
        .response;

    let low_line = power
        .and_then(|p| p.remaining_to_low_minutes)
        .map_or(String::new(), |m| {
            format!(
                "\nLow battery margin (10.35 V; motion floor 10.25 V): ~{:.0} min",
                m.max(0.0)
            )
        });
    resp.on_hover_text(format!(
        "Load-compensated 3S Li-ion estimator ({:.1} Wh nominal usable pack).\n\
         State: {} · Level: {}{}\n\
         INA219 load covers the 5V DC-DC branch (excludes direct DC_IN motors & gimbal servos).\n\
         Calibration: {} (will refine after a full discharge curve).",
        moused::power::USABLE_PACK_WH,
        state.as_str(),
        level.as_str(),
        low_line,
        if calibrated {
            "calibrated"
        } else {
            "initial uncalibrated model"
        }
    ));
}

fn terrain_finding_color(finding: &str) -> Color32 {
    match finding {
        "level" | "floor" => Color32::from_rgb(71, 240, 166),
        "low" => Color32::from_rgb(255, 187, 105),
        "drop" | "cliff" => Color32::from_rgb(255, 112, 112),
        "raised" => Color32::from_rgb(184, 222, 248),
        "untrusted_tilt" => Color32::from_rgb(255, 187, 105),
        _ => Color32::from_rgb(162, 182, 199),
    }
}

fn depth_cell_color(mm: u16) -> Color32 {
    if mm == 0 || mm >= 3900 {
        return Color32::from_rgb(16, 26, 36);
    }
    let d = f32::from(mm);
    if d <= 380.0 {
        // Near obstacle/floor close-up: warm amber/coral gradient.
        let t = ((d - 120.0) / 260.0).clamp(0.0, 1.0);
        Color32::from_rgb(
            (175.0 - 55.0 * t) as u8,
            (72.0 + 48.0 * t) as u8,
            (46.0 + 36.0 * t) as u8,
        )
    } else if d <= 900.0 {
        // Mid working floor zone: teal gradient.
        let t = ((d - 380.0) / 520.0).clamp(0.0, 1.0);
        Color32::from_rgb(
            (38.0 - 12.0 * t) as u8,
            (116.0 - 38.0 * t) as u8,
            (118.0 - 20.0 * t) as u8,
        )
    } else {
        // Far returns (> 900 mm): deep cool slate-blue.
        let t = ((d - 900.0) / 1600.0).clamp(0.0, 1.0);
        Color32::from_rgb(
            (26.0 - 8.0 * t) as u8,
            (68.0 - 30.0 * t) as u8,
            (98.0 - 42.0 * t) as u8,
        )
    }
}

fn draw_tof_heatmap_grid(
    ui: &mut Ui,
    raw_mm: &[[u16; 8]; 8],
    cell_kinds: &[[TerrainCellKind; 8]; 8],
    max_side: f32,
) {
    let grid_side = ui.available_width().clamp(160.0, max_side);
    let (rect, _) = ui.allocate_exact_size(vec2(grid_side, grid_side), Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect(
        rect,
        CornerRadius::same(6),
        Color32::from_rgb(11, 19, 28),
        Stroke::new(1.0_f32, Color32::from_rgb(36, 52, 66)),
        StrokeKind::Inside,
    );
    let inner = rect.shrink(4.0);
    let cell_w = inner.width() / 8.0;
    let cell_h = inner.height() / 8.0;
    for r in 0..8usize {
        for c in 0..8usize {
            let mm = raw_mm[r][c];
            let kind = cell_kinds[r][c];
            let cr = Rect::from_min_size(
                pos2(
                    inner.left() + c as f32 * cell_w,
                    inner.top() + r as f32 * cell_h,
                ),
                vec2(cell_w - 1.5, cell_h - 1.5),
            );
            let fill = depth_cell_color(mm);
            let stroke = match kind {
                TerrainCellKind::Low => Stroke::new(1.8_f32, Color32::from_rgb(255, 187, 82)),
                TerrainCellKind::Drop => Stroke::new(1.8_f32, Color32::from_rgb(245, 86, 86)),
                TerrainCellKind::Raised => Stroke::new(1.4_f32, Color32::from_rgb(214, 232, 248)),
                TerrainCellKind::Floor => Stroke::new(1.0_f32, Color32::from_rgb(66, 176, 160)),
                TerrainCellKind::None => Stroke::new(0.6_f32, Color32::from_rgb(28, 42, 56)),
            };
            painter.rect(cr, CornerRadius::same(2), fill, stroke, StrokeKind::Inside);
            let label = if mm == 0 || mm >= 3900 {
                "—".to_owned()
            } else if mm >= 1000 {
                format!("{:.1}m", f64::from(mm) / 1000.0)
            } else {
                format!("{mm}")
            };
            let txt_col = if mm == 0 || mm >= 3900 {
                Color32::from_rgb(86, 104, 120)
            } else {
                Color32::from_rgb(232, 242, 248)
            };
            painter.text(
                cr.center(),
                Align2::CENTER_CENTER,
                label,
                FontId::monospace(8.5),
                txt_col,
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn playground_at_wall(range: f64) -> MouseApp {
        let mut app = MouseApp::new(DesktopConfig {
            mode: WorkbenchMode::Playground,
            ..Default::default()
        })
        .unwrap();
        let mount = SensorRig::Centered.lidar();
        app.runtime = ExperimentRuntime::new(RuntimeConfig {
            start_pose: Pose {
                x_m: -0.90,
                y_m: 1.60 - mount.forward_offset_m - range,
                heading_deg: 0.,
            },
            physical_mount: mount.clone(),
            estimated_mount: mount,
            live_scanning: false,
            ..RuntimeConfig::for_layout(RoomLayout::TwoBoxes)
        });
        app.cockpit_cmd.v_mps = 0.2;
        app.cockpit_cmd.omega_rps = 1.35;
        app
    }

    #[test]
    fn time_machine_keeps_a_blocked_operator_stop_with_scanning_off() {
        use egui_kittest::{Harness, kittest::Queryable};
        let mut app = playground_at_wall(0.240);
        app.runtime.execute(RuntimeCommand::SetCruise(true));
        let pose = app.runtime.pose();
        assert!(!app.step_playground(0.02, 0.38, 0.));
        assert!(!app.runtime.snapshot().cruise);
        app.runtime.execute(RuntimeCommand::SetAutoExplore(true));
        assert!(!app.step_playground(0.02, 0.38, 0.));
        assert!(!app.runtime.snapshot().auto_explore);
        assert_eq!(app.runtime.pose(), pose);
        assert_eq!(app.runtime.snapshot().tick_count, 0);
        app.dragging_box = true;
        app.open_time_machine();
        assert!(!app.dragging_box);
        let mut h = Harness::builder()
            .with_size([1240., 940.])
            .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);
        h.run_steps(2);
        h.get_by_label("1 of 1");
        h.get_by_label("Controller stop  0.00 s");
        h.get_by_label("LiDAR soft wall · 0% speed");
    }

    #[test]
    fn soft_wall_applies_setback_and_keeps_requested_arc_when_blocked() {
        let mut app = playground_at_wall(0.355);
        let v = app.playground_soft_wall(0.20);
        assert!((app.playground_fwd_clearance_m.unwrap() - 0.300).abs() < 0.004);
        assert!((v - 0.158).abs() < 0.004);
        let mut app = playground_at_wall(0.240);
        assert_eq!(app.playground_soft_wall(0.2), 0.);
        let overlay = app.build_fpv_overlay();
        assert_eq!(overlay.v_mps, 0.);
        assert_eq!(overlay.inspection.motion, (0.2, 1.35));
        assert!(overlay.inspection.explanation.unwrap().point.is_some());
        app.cockpit_cmd = CockpitCommand::default();
        app.playground_soft_wall(0.);
        let history = app.build_fpv_overlay().inspection.explanation.unwrap();
        assert!(history.title.contains("Last stop") && history.point.is_none());
        app.set_playground_rig(SensorRig::Original);
        assert!(app.build_fpv_overlay().inspection.explanation.is_none());
    }

    #[test]
    fn stale_wall_return_defers_to_the_pinless_two_wheel_stop() {
        let mut app = playground_at_wall(0.18);
        assert_eq!(app.playground_soft_wall(0.2), 0.);
        app.runtime.step_ticks(20);
        let v = app.playground_soft_wall(0.2);
        assert_eq!(v, 0.2);
        assert!(app.playground_fwd_clearance_m.is_none());
        app.runtime.execute(RuntimeCommand::SetManualWheels {
            left_mps: v + 0.05,
            right_mps: v - 0.05,
        });
        app.runtime.step_ticks(1);
        assert_eq!(app.runtime.snapshot().last_commanded_wheels, (0., 0.));
        let stop = app.build_fpv_overlay().inspection.explanation.unwrap();
        assert!(stop.title.contains("stale") && stop.point.is_none());
    }

    #[test]
    fn tilted_scan_uses_the_support_plane_at_capture() {
        let support = mouse_sim::terrain::Attitude::from_wheels([22., 22., 0., 0.]);
        let inspection = Inspection {
            scan_pose: Some(Pose::default()),
            scan_support: Some(support),
            ..Default::default()
        };
        let mount = SensorRig::Centered.lidar();
        let origin = inspection.scan_point(&mount, Pose::default(), 0.165, 0., 0.);
        let hit = inspection.scan_point(&mount, Pose::default(), 0.165, 0., 0.4);
        assert!(origin[1] < -0.03 && origin[2] > 0.17);
        let dy = hit[1] - origin[1];
        let dz = hit[2] - origin[2];
        assert!((dz / dy - 22. / 97.).abs() < 1e-9);
        assert!((dy.hypot(dz) - 0.4).abs() < 1e-9);
    }

    #[test]
    fn scan_hits_stay_registered_while_the_chassis_turns_between_sweeps() {
        let mut app = MouseApp::new(DesktopConfig {
            mode: WorkbenchMode::Playground,
            ..Default::default()
        })
        .unwrap();
        let initial = app.runtime.pose();
        app.runtime.execute(RuntimeCommand::SetManualWheels {
            left_mps: 0.1,
            right_mps: -0.1,
        });
        app.runtime.step_ticks(3);
        let view = app.build_fpv_overlay();
        let mount = app.active_mount();
        assert_ne!(view.pose.heading_deg, initial.heading_deg);
        let origin = mount.scanner_pose(initial);
        let [x, y, _] = view.inspection.scan_point(mount, view.pose, 0.165, 0., 0.);
        assert!((x - origin.x_m).hypot(y - origin.y_m) < 1e-9);
        app.runtime.step_ticks(2);
        let view = app.build_fpv_overlay();
        assert_eq!(view.inspection.scan_pose, Some(view.pose));
    }
}
