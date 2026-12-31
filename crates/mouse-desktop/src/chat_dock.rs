//! Left-side docked Playtime Operator Chat drawer for `mouse-desktop`.
//!
//! Uses a lazy GPU-hold lifecycle: opening the drawer does not touch any model
//! server until the user clicks **Connect** (or **Demo**). Clicking **Disconnect**
//! or closing the desktop window drops [`PlaytimeRunner`], releasing any active
//! `run-strata.py --hold` immediately.

use std::path::PathBuf;
use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
};
use std::thread::{self, JoinHandle};

use eframe::egui::{
    self, Align, Color32, CornerRadius, FontId, Layout, Margin, RichText, Stroke, Ui,
};
use playtime_chat_ui::{
    BehaviorId, ChatBackend, ChatCommand, ChatConfigView, ChatEvent, ChatPanel, ChatPreset,
    ChatSessionSummary, ChatTheme, ChatTurn, EndpointSource, MissionSnapshot, MissionStatus,
    MotionMode, MouseRunnerConfig, MouseSpatialAnnotation, PlaytimeRunner, ProposalStatus,
    RunnerConfig, SurveyStopAnnotation, ToolStatus, TurnStatus, default_state_dir,
    derive_lock_label, resolve_launcher, resolve_playtime_chat_bin,
};
use serde_json::{Value, json};

/// Operator-picked map reference dropped into the Chat composer via `Shift+Click`,
/// right-click context menu, or a landmark `Ask` button.
#[derive(Clone, Debug, PartialEq)]
pub struct ChatMapPin {
    pub label: String,
    /// Coordinate in desktop 2D map world frame (`x_m`, `y_m`).
    pub desktop_xy: (f64, f64),
    /// Coordinate in Pi world frame (`x_m`, `y_m`) for live chat prompts.
    pub pi_xy: (f64, f64),
}

/// Latest `survey_from_here` ring extracted from the active chat session.
#[derive(Clone, Debug, PartialEq)]
pub struct ChatSurveyOverlay {
    pub start_x_m: f64,
    pub start_y_m: f64,
    pub start_heading_deg: f64,
    pub stops: Vec<SurveyStopAnnotation>,
}

/// Latest planned/previewed route (`goto`, `orbit_landmark`, `move_path`, etc.)
/// extracted from the active chat session.
#[derive(Clone, Debug, PartialEq)]
pub struct ChatRouteOverlay {
    pub label: String,
    pub dry_run: bool,
    pub world_waypoints: Vec<[f64; 2]>,
}

/// Spatial overlays derived from the active chat session for rendering on the
/// desktop 2D map and 3D Sensor World.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ChatSpatialOverlays {
    pub latest_survey: Option<ChatSurveyOverlay>,
    pub latest_route: Option<ChatRouteOverlay>,
    pub pending_proposal_label: Option<String>,
}

/// Startup configuration for the docked left-side Operator Chat drawer.
#[derive(Clone, Debug, Default)]
pub struct ChatDockConfig {
    pub profile: Option<String>,
    pub endpoint: Option<String>,
    pub model_lock: Option<PathBuf>,
    pub launcher: Option<PathBuf>,
    pub playtime_chat_bin: Option<PathBuf>,
    pub state_dir: Option<PathBuf>,
    pub demo: bool,
    pub open_on_start: bool,
}

/// Normalize a rover HTTP control address (`host:port` or `http://host:port`) into a base URL.
pub fn normalize_http_url(addr: &str) -> String {
    let trimmed = addr.trim().trim_end_matches('/');
    if trimmed.starts_with("http://") || trimmed.starts_with("https://") {
        trimmed.to_owned()
    } else {
        format!("http://{trimmed}")
    }
}

/// Harmonize [`ChatTheme`] with `mouse-desktop`'s dark teal-slate workbench surfaces.
fn mouse_chat_theme() -> ChatTheme {
    ChatTheme {
        bg_sidebar: Color32::from_rgb(10, 17, 24),
        bg_canvas: Color32::from_rgb(13, 22, 32),
        bg_inset: Color32::from_rgb(10, 17, 24),
        bg_card: Color32::from_rgb(17, 28, 39),
        bg_box: Color32::from_rgb(22, 36, 49),
        bg_box_hover: Color32::from_rgb(30, 48, 64),
        bg_button: Color32::from_rgb(24, 39, 54),
        bg_button_hover: Color32::from_rgb(35, 58, 78),
        border_subtle: Color32::from_rgb(36, 52, 66),
        border_strong: Color32::from_rgb(56, 80, 100),
        teal: Color32::from_rgb(105, 227, 206),
        ..ChatTheme::default()
    }
}

/// Docked Operator Chat drawer state owned by `MouseApp`.
pub struct ChatDock {
    pub open: bool,
    profile: String,
    direct_endpoint: Option<(String, PathBuf)>,
    launcher: Option<PathBuf>,
    playtime_chat_bin: Option<PathBuf>,
    state_dir: Option<PathBuf>,
    autostart_demo: bool,
    theme: ChatTheme,
    panel: ChatPanel,
    runner: Option<PlaytimeRunner>,
    disconnect_worker: Option<JoinHandle<()>>,
    disconnecting: Arc<AtomicBool>,
    active_target_label: Option<String>,
    connect_error: Option<String>,
    pending_prompt: Option<String>,
    map_pin: Option<ChatMapPin>,
    show_overlays: bool,
    // Mirrored read-only view of backend events for external UI Control API queries.
    config_received: bool,
    mirrored_session_id: Option<String>,
    sessions: Vec<ChatSessionSummary>,
    active_turn_id: Option<String>,
    status_banner: Option<String>,
    notes_content: String,
    last_error: Option<String>,
    mission: MissionSnapshot,
    rover_tether_state: Option<String>,
    needs_recovery: bool,
}

impl Drop for ChatDock {
    fn drop(&mut self) {
        if let Some(handle) = self.disconnect_worker.take() {
            let _ = handle.join();
        }
    }
}

impl ChatDock {
    pub fn new(config: ChatDockConfig) -> Self {
        let theme = mouse_chat_theme();
        let direct_endpoint = config.endpoint.zip(config.model_lock);
        Self {
            open: config.open_on_start || config.demo,
            profile: config.profile.unwrap_or_default(),
            direct_endpoint,
            launcher: config.launcher,
            playtime_chat_bin: config.playtime_chat_bin,
            state_dir: config.state_dir,
            autostart_demo: config.demo,
            theme,
            panel: ChatPanel::new(ChatConfigView::default()).with_theme(theme),
            runner: None,
            disconnect_worker: None,
            disconnecting: Arc::new(AtomicBool::new(false)),
            active_target_label: None,
            connect_error: None,
            pending_prompt: None,
            map_pin: None,
            show_overlays: true,
            config_received: false,
            mirrored_session_id: None,
            sessions: Vec::new(),
            active_turn_id: None,
            status_banner: None,
            notes_content: String::new(),
            last_error: None,
            mission: MissionSnapshot::default(),
            rover_tether_state: None,
            needs_recovery: false,
        }
    }

    /// True while a runner (GPU profile hold, direct endpoint, or demo) is attached.
    pub fn is_connected(&self) -> bool {
        self.runner.is_some()
    }

    /// True while an asynchronous runner disconnect/hold-release worker is still running.
    pub fn is_disconnecting(&self) -> bool {
        self.disconnecting.load(Ordering::SeqCst)
    }

    /// True once a runner has delivered its initial config and enabled interactive controls.
    pub fn is_ready(&self) -> bool {
        self.runner.is_some() && self.config_received && self.panel.config.controls_enabled
    }

    /// True while a turn is actively streaming or a backend is connected and polling.
    pub fn is_busy(&self) -> bool {
        self.is_disconnecting()
            || (self.runner.is_some() && (self.panel.is_busy() || !self.config_received))
    }

    /// Short live activity label (e.g. `thinking`, `tool:survey_from_here`) while a
    /// turn is streaming, surfaced on the collapsed viewport `Chat` launcher pill.
    pub fn live_status(&self) -> Option<&str> {
        self.runner
            .is_some()
            .then(|| self.panel.live_status())
            .flatten()
    }

    /// Current operator-picked map reference pin dropped into Chat (if any).
    pub fn map_pin(&self) -> Option<&ChatMapPin> {
        self.map_pin.as_ref()
    }

    /// Set or clear the operator-picked map reference pin.
    pub fn set_map_pin(&mut self, pin: Option<ChatMapPin>) {
        self.map_pin = pin;
    }

    /// Whether Chat spatial overlays (routes, survey rings, map pin) are shown on maps.
    pub fn show_overlays(&self) -> bool {
        self.show_overlays
    }

    /// Mutable access to the Chat overlay layer toggle for the Layers inspector card.
    pub fn show_overlays_mut(&mut self) -> &mut bool {
        &mut self.show_overlays
    }

    /// Open the left Chat drawer, optionally place a reference pin on the map, and
    /// insert the prompt into the composer (or queue it until `Connect`/`Demo` if idle).
    pub fn queue_prompt_from_map(&mut self, prompt: String, pin: Option<ChatMapPin>) {
        self.open = true;
        if let Some(p) = pin {
            self.map_pin = Some(p);
        }
        if self.runner.is_some() {
            self.panel.insert_prompt(&prompt);
        } else {
            self.pending_prompt = Some(prompt);
        }
    }

    /// Pending prompt waiting for the user to click Connect or Demo (when queued while idle).
    pub fn pending_prompt(&self) -> Option<&str> {
        self.pending_prompt.as_deref()
    }

    /// Extract the most recent structured survey ring, planned route, and pending
    /// proposal label from the active chat session's turns.
    pub fn spatial_overlays(&self) -> ChatSpatialOverlays {
        let mut out = ChatSpatialOverlays::default();
        for turn in self.panel.turns().iter().rev() {
            if out.pending_proposal_label.is_none()
                && let Some(card) = turn
                    .proposals
                    .iter()
                    .rev()
                    .find(|c| c.status == ProposalStatus::Pending)
            {
                out.pending_proposal_label = Some(card.label.clone());
            }
            for tool in turn.tools.iter().rev() {
                match tool.spatial.as_ref() {
                    Some(MouseSpatialAnnotation::Survey {
                        start_x_m,
                        start_y_m,
                        start_heading_deg,
                        stops,
                    }) if out.latest_survey.is_none() => {
                        out.latest_survey = Some(ChatSurveyOverlay {
                            start_x_m: *start_x_m,
                            start_y_m: *start_y_m,
                            start_heading_deg: *start_heading_deg,
                            stops: stops.clone(),
                        });
                    }
                    Some(MouseSpatialAnnotation::PlannedRoute {
                        label,
                        dry_run,
                        world_waypoints,
                    }) if out.latest_route.is_none() => {
                        out.latest_route = Some(ChatRouteOverlay {
                            label: label.clone(),
                            dry_run: *dry_run,
                            world_waypoints: world_waypoints.clone(),
                        });
                    }
                    _ => {}
                }
            }
            if out.latest_survey.is_some()
                && out.latest_route.is_some()
                && out.pending_proposal_label.is_some()
            {
                break;
            }
        }
        out
    }

    /// Forward a synthetic [`ChatEvent`] into the embedded panel (used by headless UI tests).
    #[doc(hidden)]
    pub fn apply_panel_event(&mut self, event: ChatEvent) {
        self.observe_event(&event);
        self.panel.apply_event(event);
    }

    fn reset_observed_state(&mut self) {
        self.config_received = false;
        self.mirrored_session_id = None;
        self.sessions.clear();
        self.active_turn_id = None;
        self.status_banner = None;
        self.notes_content.clear();
        self.last_error = None;
        self.mission = MissionSnapshot::default();
        self.rover_tether_state = None;
        self.needs_recovery = false;
    }

    fn reap_disconnect_worker(&mut self) {
        if !self.disconnecting.load(Ordering::SeqCst)
            && let Some(handle) = self.disconnect_worker.take()
        {
            let _ = handle.join();
        }
    }

    fn observe_event(&mut self, event: &ChatEvent) {
        match event {
            ChatEvent::ConfigUpdated(_) => {
                self.config_received = true;
            }
            ChatEvent::SessionsListed { sessions, selected } => {
                self.sessions = sessions.clone();
                if let Some(sel) = selected {
                    if self.mirrored_session_id.as_deref() != Some(sel.as_str()) {
                        self.notes_content.clear();
                        self.mission = MissionSnapshot::default();
                        self.rover_tether_state = None;
                        self.mirrored_session_id = Some(sel.clone());
                    }
                } else if self
                    .mirrored_session_id
                    .as_ref()
                    .is_none_or(|cur| !self.sessions.iter().any(|s| s.id == *cur))
                {
                    let next = self.sessions.first().map(|s| s.id.clone());
                    if self.mirrored_session_id != next {
                        self.notes_content.clear();
                        self.mission = MissionSnapshot::default();
                        self.rover_tether_state = None;
                        self.mirrored_session_id = next;
                    }
                }
            }
            ChatEvent::HistoryLoaded {
                session_id,
                turns,
                needs_recovery,
                active_turn,
                ..
            } => {
                if self.mirrored_session_id.as_deref() != Some(session_id.as_str()) {
                    self.notes_content.clear();
                    self.mission = MissionSnapshot::default();
                    self.mirrored_session_id = Some(session_id.clone());
                }
                // Always derive historical tether state explicitly from the loaded turns
                // so switching to a session with no tether telemetry clears stale state.
                self.rover_tether_state = turns
                    .iter()
                    .rev()
                    .find_map(|t| t.telemetry.as_ref()?.tether_state.as_ref())
                    .cloned();
                self.active_turn_id = active_turn.clone();
                self.needs_recovery = *needs_recovery;
                self.last_error = None;
            }
            ChatEvent::TurnUpdated {
                session_id, turn, ..
            } => {
                if self.mirrored_session_id.as_deref() != Some(session_id.as_str()) {
                    self.mirrored_session_id = Some(session_id.clone());
                }
                if turn.status == TurnStatus::Running {
                    self.active_turn_id = Some(turn.id.clone());
                }
                if let Some(tether) = turn
                    .telemetry
                    .as_ref()
                    .and_then(|t| t.tether_state.as_ref())
                {
                    self.rover_tether_state = Some(tether.clone());
                }
            }
            ChatEvent::TurnFinished {
                session_id, turn, ..
            } => {
                if self.mirrored_session_id.as_deref() == Some(session_id.as_str()) {
                    if self.active_turn_id.as_deref() == Some(turn.id.as_str()) {
                        self.active_turn_id = None;
                    }
                    self.needs_recovery = turn.needs_recovery;
                    if let Some(tether) = turn
                        .telemetry
                        .as_ref()
                        .and_then(|t| t.tether_state.as_ref())
                    {
                        self.rover_tether_state = Some(tether.clone());
                    }
                }
            }
            ChatEvent::StatusBanner(banner) => {
                self.status_banner = banner.clone();
            }
            ChatEvent::NotesUpdated {
                session_id,
                content,
            } => {
                if self.mirrored_session_id.as_deref() == Some(session_id.as_str()) {
                    self.notes_content = content.clone();
                }
            }
            ChatEvent::MissionUpdated(mission) => {
                if self.mirrored_session_id.as_deref() == Some(mission.session_id.as_str())
                    || mission.session_id.is_empty()
                {
                    self.mission = mission.clone();
                }
            }
            ChatEvent::RoverTetherState(tether) => {
                self.rover_tether_state = tether.clone();
            }
            ChatEvent::Error(err) => {
                self.last_error = err.clone();
            }
            ChatEvent::ProposalUpdated { .. }
            | ChatEvent::ScratchUpdated(_)
            | ChatEvent::MemoryUpdated(_)
            | ChatEvent::JournalUpdated(_) => {}
        }
    }

    fn poll_runner(&mut self, ctx: &egui::Context) -> Vec<ChatEvent> {
        self.reap_disconnect_worker();
        let events = match self.runner.as_mut() {
            Some(runner) => runner.poll(ctx),
            None => return Vec::new(),
        };
        for ev in &events {
            self.observe_event(ev);
            self.panel.apply_event(ev.clone());
        }
        events
    }

    /// Start offline Demo mode if configured via `--chat-demo`.
    pub fn maybe_autostart(&mut self, ctx: &egui::Context) {
        self.reap_disconnect_worker();
        if self.autostart_demo && self.runner.is_none() && !self.is_disconnecting() {
            self.autostart_demo = false;
            self.connect_demo(ctx);
        }
    }

    /// Keep draining runner events while the drawer is collapsed so an in-flight
    /// turn or hold startup finishes cleanly without dropping the GPU hold.
    pub fn poll_background(&mut self, ctx: &egui::Context) {
        let _ = self.poll_runner(ctx);
    }

    /// Detach the active runner and release any `run-strata.py --hold` on a
    /// background thread so UI frames and emergency controls are never blocked.
    pub fn disconnect(&mut self) {
        self.reap_disconnect_worker();
        if let Some(old_runner) = self.runner.take() {
            let flag = Arc::clone(&self.disconnecting);
            flag.store(true, Ordering::SeqCst);
            let spawn_res = thread::Builder::new()
                .name("mouse-chat-disconnect".into())
                .spawn(move || {
                    struct ResetFlag(Arc<AtomicBool>);
                    impl Drop for ResetFlag {
                        fn drop(&mut self) {
                            self.0.store(false, Ordering::SeqCst);
                        }
                    }
                    let _guard = ResetFlag(flag);
                    drop(old_runner);
                });
            match spawn_res {
                Ok(handle) => {
                    if let Some(prev) = self.disconnect_worker.replace(handle) {
                        let _ = prev.join();
                    }
                }
                Err(_) => {
                    // Fallback to synchronous drop if thread creation fails.
                    self.disconnecting.store(false, Ordering::SeqCst);
                }
            }
        }
        self.active_target_label = None;
        self.connect_error = None;
        self.reset_observed_state();
        self.panel = ChatPanel::new(ChatConfigView::default()).with_theme(self.theme);
    }

    /// Compact chat dock summary embedded in the top-level UI API `state` snapshot.
    pub fn api_summary(&self) -> Value {
        json!({
            "open": self.open,
            "connected": self.is_connected(),
            "disconnecting": self.is_disconnecting(),
            "ready": self.is_ready(),
            "busy": self.panel.is_busy(),
            "live_status": self.live_status(),
            "profile": self.panel.config.profile_label.as_deref().or_else(|| {
                (!self.profile.trim().is_empty()).then_some(self.profile.trim())
            }),
            "target_label": self.active_target_label,
            "selected_session": self.panel.selected_session(),
            "turns_count": self.panel.turns().len(),
            "motion_mode": self.panel.config.motion_mode.map(motion_mode_str),
            "status_banner": self.status_banner,
            "connect_error": self.connect_error,
            "error": self.last_error,
            "mission_status": self.mission.active.then(|| self.mission.status.label()),
        })
    }

    /// Detailed chat dock snapshot returned by the UI API `chat.state` command.
    pub fn api_state(&self, include_turns: bool) -> Value {
        let overlays = self.spatial_overlays();
        let sessions: Vec<Value> = self
            .sessions
            .iter()
            .map(|s| {
                json!({
                    "id": s.id,
                    "title": s.title,
                    "turns_count": s.turns_count,
                    "updated_at": s.updated_at,
                    "badge": s.badge,
                    "needs_recovery": s.needs_recovery,
                    "motion_mode": s.motion_mode.map(motion_mode_str),
                })
            })
            .collect();

        let mission = if self.mission.active || self.mission.behavior_id.is_some() {
            json!({
                "session_id": self.mission.session_id,
                "active": self.mission.active,
                "behavior": self.mission.behavior_id.map(BehaviorId::as_str),
                "behavior_label": self.mission.behavior_label,
                "status": self.mission.status.label(),
                "phase_label": self.mission.phase_label,
                "stops_documented": self.mission.stops_documented,
                "max_stops": self.mission.max_stops,
                "pending_candidates": self.mission.pending_candidates,
                "last_note": self.mission.last_note,
            })
        } else {
            Value::Null
        };

        let mut out = json!({
            "open": self.open,
            "connected": self.is_connected(),
            "disconnecting": self.is_disconnecting(),
            "ready": self.is_ready(),
            "busy": self.panel.is_busy(),
            "controls_enabled": self.config_received && self.panel.config.controls_enabled,
            "emergency_stop_available": self.config_received && self.panel.config.emergency_stop_available,
            "live_status": self.live_status(),
            "active_turn_id": self.active_turn_id,
            "profile": self.panel.config.profile_label.as_deref().or_else(|| {
                (!self.profile.trim().is_empty()).then_some(self.profile.trim())
            }),
            "target_label": self.active_target_label,
            "selected_session": self.panel.selected_session(),
            "sessions": sessions,
            "turns_count": self.panel.turns().len(),
            "motion_mode": self.panel.config.motion_mode.map(motion_mode_str),
            "behaviors_available": self.panel.config.behaviors_available,
            "notes_available": self.panel.config.notes_available,
            "notes_len": self.notes_content.len(),
            "rover_tether_state": self.rover_tether_state,
            "needs_recovery": self.needs_recovery,
            "status_banner": self.status_banner,
            "connect_error": self.connect_error,
            "error": self.last_error,
            "pending_prompt": self.pending_prompt,
            "show_overlays": self.show_overlays,
            "mission": mission,
            "spatial_overlays": {
                "has_survey": overlays.latest_survey.is_some(),
                "survey_stops": overlays.latest_survey.as_ref().map(|s| s.stops.len()).unwrap_or(0),
                "has_route": overlays.latest_route.is_some(),
                "route_label": overlays.latest_route.as_ref().map(|r| r.label.as_str()),
                "pending_proposal_label": overlays.pending_proposal_label,
            },
        });
        if include_turns {
            let turns: Vec<Value> = self.panel.turns().iter().map(turn_to_json).collect();
            out["turns"] = Value::Array(turns);
        }
        out
    }

    pub fn api_notes(&self) -> Value {
        json!({
            "session_id": self.panel.selected_session(),
            "notes_available": self.panel.config.notes_available,
            "content": self.notes_content,
        })
    }

    pub fn api_open(&mut self, open: bool) {
        self.open = open;
    }

    pub fn api_turn(&self, session_id: &str, turn_id: &str) -> Value {
        if !self.is_connected() {
            return json!({
                "connected": false,
                "found": false,
                "session_changed": false,
            });
        }
        let selected = self.panel.selected_session();
        if selected != Some(session_id) {
            return json!({
                "connected": true,
                "found": false,
                "session_changed": true,
                "selected_session": selected,
                "busy": self.panel.is_busy(),
                "live_status": self.live_status(),
            });
        }
        if let Some(turn) = self.panel.turns().iter().find(|t| t.id == turn_id) {
            json!({
                "connected": true,
                "found": true,
                "session_changed": false,
                "session_id": session_id,
                "busy": self.panel.is_busy(),
                "live_status": self.live_status(),
                "turn": turn_to_json(turn),
            })
        } else {
            json!({
                "connected": true,
                "found": false,
                "session_changed": false,
                "session_id": session_id,
                "busy": self.panel.is_busy(),
                "live_status": self.live_status(),
            })
        }
    }

    pub fn api_connect(
        &mut self,
        ctx: &egui::Context,
        profile: Option<String>,
        demo: bool,
        live_http_url: Option<&str>,
        arena_cam_url: Option<&str>,
    ) -> Result<Value, String> {
        self.reap_disconnect_worker();
        if self.is_disconnecting() {
            return Err(
                "previous Operator Chat session is still disconnecting; retry shortly".into(),
            );
        }
        self.open = true;
        if self.runner.is_some() {
            if demo || profile.is_some() {
                return Err(
                    "Operator Chat is already connected; call chat.disconnect first to switch profile/mode"
                        .into(),
                );
            }
            let mut state = self.api_state(false);
            state["already_connected"] = Value::Bool(true);
            return Ok(state);
        }
        if let Some(p) = profile {
            self.profile = p;
        }
        if demo {
            self.connect_demo(ctx);
        } else {
            self.connect(ctx, live_http_url, arena_cam_url);
        }
        if let Some(err) = self.connect_error.clone() {
            return Err(err);
        }
        let _ = self.poll_runner(ctx);
        ctx.request_repaint();
        Ok(self.api_state(false))
    }

    fn require_connected(&self) -> Result<(), String> {
        if self.runner.is_none() {
            return Err("Operator Chat is not connected (call chat.connect first)".into());
        }
        Ok(())
    }

    fn require_ready_idle(&self) -> Result<(), String> {
        self.require_connected()?;
        if !self.is_ready() {
            return Err("Operator Chat is still connecting (controls not ready yet)".into());
        }
        if self.panel.is_busy() {
            return Err("Operator Chat already has a running turn".into());
        }
        Ok(())
    }

    fn dispatch_and_poll(
        &mut self,
        ctx: &egui::Context,
        cmd: ChatCommand,
    ) -> Result<Vec<ChatEvent>, String> {
        // Drain any pre-existing events before dispatching so stale errors never
        // get blamed on this command.
        let _ = self.poll_runner(ctx);
        let runner = self
            .runner
            .as_mut()
            .ok_or_else(|| "Operator Chat is not connected".to_owned())?;
        runner.dispatch(ctx, cmd);
        let events = self.poll_runner(ctx);
        ctx.request_repaint();
        if let Some(err) = events.iter().rev().find_map(|ev| match ev {
            ChatEvent::Error(Some(msg)) => Some(msg.clone()),
            _ => None,
        }) {
            return Err(err);
        }
        Ok(events)
    }

    pub fn api_new_session(&mut self, ctx: &egui::Context) -> Result<Value, String> {
        self.require_ready_idle()?;
        self.open = true;
        self.dispatch_and_poll(ctx, ChatCommand::NewSession)?;
        Ok(self.api_state(false))
    }

    pub fn api_select_session(
        &mut self,
        ctx: &egui::Context,
        session_id: String,
    ) -> Result<Value, String> {
        self.require_ready_idle()?;
        if !self.sessions.iter().any(|s| s.id == session_id) {
            return Err(format!("unknown chat session id '{session_id}'"));
        }
        self.open = true;
        self.dispatch_and_poll(ctx, ChatCommand::SelectSession(session_id))?;
        Ok(self.api_state(false))
    }

    pub fn api_set_motion_mode(
        &mut self,
        ctx: &egui::Context,
        mode: MotionMode,
    ) -> Result<Value, String> {
        self.require_ready_idle()?;
        self.dispatch_and_poll(ctx, ChatCommand::SetMotionMode(mode))?;
        Ok(self.api_state(false))
    }

    pub fn api_send_prompt(
        &mut self,
        ctx: &egui::Context,
        prompt: String,
        session_id: Option<String>,
    ) -> Result<Value, String> {
        let trimmed = prompt.trim();
        if trimmed.is_empty() {
            return Err("prompt cannot be empty".into());
        }
        self.require_ready_idle()?;
        if self.needs_recovery {
            return Err("active chat session needs recovery before sending another prompt".into());
        }
        // B2: Require the target session to already be the selected session so
        // PlaytimeRunner's loaded motion_mode and transcript stay in lockstep.
        let selected = self.panel.selected_session().map(ToOwned::to_owned);
        let target_session = match session_id {
            Some(sid) => {
                if selected.as_deref() != Some(sid.as_str()) {
                    return Err(format!(
                        "session '{sid}' is not currently selected; call chat.select_session first"
                    ));
                }
                Some(sid)
            }
            None => selected,
        };
        self.open = true;
        let events = self.dispatch_and_poll(
            ctx,
            ChatCommand::SendPrompt {
                session_id: target_session.clone(),
                prompt: trimmed.to_owned(),
            },
        )?;
        let dispatched = events.iter().rev().find_map(|ev| match ev {
            ChatEvent::TurnUpdated {
                session_id, turn, ..
            }
            | ChatEvent::TurnFinished {
                session_id, turn, ..
            } => Some((session_id.clone(), turn.id.clone(), turn.status.as_str())),
            _ => None,
        });
        let Some((dispatched_sid, dispatched_tid, turn_status)) = dispatched else {
            return Err("chat backend did not start a turn".into());
        };
        Ok(json!({
            "dispatched": true,
            "session_id": dispatched_sid,
            "turn_id": dispatched_tid,
            "turn_status": turn_status,
            "busy": self.panel.is_busy(),
            "live_status": self.live_status(),
        }))
    }

    pub fn api_stop_turn(
        &mut self,
        ctx: &egui::Context,
        turn_id: Option<String>,
    ) -> Result<Value, String> {
        self.require_connected()?;
        let session_id = self
            .panel
            .selected_session()
            .map(ToOwned::to_owned)
            .ok_or_else(|| "no active chat session".to_owned())?;
        let active_id = self
            .active_turn_id
            .clone()
            .or_else(|| {
                self.panel
                    .turns()
                    .iter()
                    .rev()
                    .find(|t| t.status == TurnStatus::Running)
                    .map(|t| t.id.clone())
            })
            .ok_or_else(|| "no running chat turn to stop".to_owned())?;
        if let Some(requested) = turn_id
            && requested != active_id
        {
            return Err(format!(
                "turn '{requested}' is not the currently running turn (active turn: '{active_id}')"
            ));
        }
        self.dispatch_and_poll(
            ctx,
            ChatCommand::StopTurn {
                session_id: session_id.clone(),
                turn_id: active_id.clone(),
            },
        )?;
        Ok(json!({
            "stop_requested": true,
            "session_id": session_id,
            "turn_id": active_id,
        }))
    }

    pub fn api_start_behavior(
        &mut self,
        ctx: &egui::Context,
        behavior: BehaviorId,
        max_stops: u32,
        return_home: bool,
    ) -> Result<Value, String> {
        self.require_ready_idle()?;
        if self.needs_recovery {
            return Err(
                "active chat session needs recovery before starting an autonomous behavior".into(),
            );
        }
        if !self.panel.config.behaviors_available {
            return Err("autonomous behaviors are not available in this chat session".into());
        }
        if self.mission.active {
            return Err(format!(
                "an autonomous behavior is already active (status: {})",
                self.mission.status.label()
            ));
        }
        if max_stops == 0 {
            return Err("max_stops must be >= 1".into());
        }
        self.open = true;
        let session_id = self.panel.selected_session().map(ToOwned::to_owned);
        self.dispatch_and_poll(
            ctx,
            ChatCommand::StartBehavior {
                session_id,
                behavior,
                max_stops,
                return_home,
            },
        )?;
        Ok(self.api_state(false))
    }

    pub fn api_behavior_control(
        &mut self,
        ctx: &egui::Context,
        action: &str,
    ) -> Result<Value, String> {
        self.require_connected()?;
        let session_id = self
            .panel
            .selected_session()
            .map(ToOwned::to_owned)
            .ok_or_else(|| "no active chat session".to_owned())?;
        if !self.mission.active {
            return Err("no active autonomous behavior in the selected session".into());
        }
        let status = self.mission.status;
        let cmd = match action {
            "pause" => {
                if !matches!(
                    status,
                    MissionStatus::Running | MissionStatus::WaitingConfirmation
                ) {
                    return Err(format!(
                        "cannot pause autonomous behavior in status '{}'",
                        status.label()
                    ));
                }
                ChatCommand::PauseBehavior { session_id }
            }
            "resume" => {
                if status != MissionStatus::Paused {
                    return Err(format!(
                        "cannot resume autonomous behavior in status '{}'",
                        status.label()
                    ));
                }
                if !self.is_ready() || self.panel.is_busy() {
                    return Err(
                        "Operator Chat must be ready and idle before resuming behavior".into(),
                    );
                }
                ChatCommand::ResumeBehavior { session_id }
            }
            "stop" => {
                if matches!(
                    status,
                    MissionStatus::Idle | MissionStatus::Completed | MissionStatus::Stopped
                ) {
                    return Err(format!(
                        "cannot stop autonomous behavior in status '{}'",
                        status.label()
                    ));
                }
                ChatCommand::StopBehavior { session_id }
            }
            "dismiss" => {
                if !matches!(status, MissionStatus::Completed | MissionStatus::Stopped) {
                    return Err(format!(
                        "cannot dismiss autonomous behavior in status '{}' (stop it first)",
                        status.label()
                    ));
                }
                ChatCommand::DismissBehavior { session_id }
            }
            other => {
                return Err(format!(
                    "unknown behavior action '{other}' (expected pause, resume, stop, or dismiss)"
                ));
            }
        };
        self.dispatch_and_poll(ctx, cmd)?;
        Ok(self.api_state(false))
    }

    pub fn api_proposal_action(
        &mut self,
        ctx: &egui::Context,
        action: &str,
        turn_id: String,
        card_id: String,
    ) -> Result<Value, String> {
        self.require_connected()?;
        let session_id = self
            .panel
            .selected_session()
            .map(ToOwned::to_owned)
            .ok_or_else(|| "no active chat session".to_owned())?;
        let card = self
            .panel
            .turns()
            .iter()
            .find(|t| t.id == turn_id)
            .and_then(|t| t.proposals.iter().find(|c| c.id == card_id))
            .cloned()
            .ok_or_else(|| format!("proposal card '{card_id}' not found in turn '{turn_id}'"))?;
        if card.status != ProposalStatus::Pending {
            return Err(format!(
                "proposal card '{card_id}' is not pending (status: {})",
                card.status.label()
            ));
        }
        let allow_offline = matches!(card.action.as_str(), "memory_remember" | "memory_forget");
        let cmd = match action {
            "confirm" => {
                if !self.is_ready() && !allow_offline {
                    return Err("Operator Chat controls are not ready yet".into());
                }
                ChatCommand::ConfirmProposal {
                    session_id,
                    turn_id,
                    card_id,
                }
            }
            "refresh" => {
                if !self.is_ready() {
                    return Err("Operator Chat controls are not ready yet".into());
                }
                if !card.can_refresh {
                    return Err(format!(
                        "proposal card '{card_id}' does not support refresh"
                    ));
                }
                ChatCommand::RefreshProposal {
                    session_id,
                    turn_id,
                    card_id,
                }
            }
            "discard" => {
                if !self.is_ready() {
                    return Err("Operator Chat controls are not ready yet".into());
                }
                ChatCommand::DiscardProposal {
                    session_id,
                    turn_id,
                    card_id,
                }
            }
            other => {
                return Err(format!(
                    "unknown proposal action '{other}' (expected confirm, refresh, or discard)"
                ));
            }
        };
        self.dispatch_and_poll(ctx, cmd)?;
        Ok(self.api_state(true))
    }

    pub fn api_save_notes(
        &mut self,
        ctx: &egui::Context,
        content: String,
    ) -> Result<Value, String> {
        self.require_ready_idle()?;
        if !self.panel.config.notes_available {
            return Err("notes are not available in this chat session".into());
        }
        let session_id = self
            .panel
            .selected_session()
            .map(ToOwned::to_owned)
            .ok_or_else(|| "no active chat session".to_owned())?;
        let events = self.dispatch_and_poll(
            ctx,
            ChatCommand::SaveNotes {
                session_id,
                content,
            },
        )?;
        if !events
            .iter()
            .any(|ev| matches!(ev, ChatEvent::NotesUpdated { .. }))
        {
            return Err("notes update was not acknowledged by chat backend".into());
        }
        Ok(self.api_notes())
    }

    pub fn api_clear_notes(&mut self, ctx: &egui::Context) -> Result<Value, String> {
        self.require_ready_idle()?;
        if !self.panel.config.notes_available {
            return Err("notes are not available in this chat session".into());
        }
        let session_id = self
            .panel
            .selected_session()
            .map(ToOwned::to_owned)
            .ok_or_else(|| "no active chat session".to_owned())?;
        let events = self.dispatch_and_poll(ctx, ChatCommand::ClearNotes { session_id })?;
        if !events
            .iter()
            .any(|ev| matches!(ev, ChatEvent::NotesUpdated { .. }))
        {
            return Err("notes clear was not acknowledged by chat backend".into());
        }
        Ok(self.api_notes())
    }

    pub fn api_emergency_stop(&mut self, ctx: &egui::Context) -> Result<Value, String> {
        self.require_connected()?;
        if !self.config_received || !self.panel.config.emergency_stop_available {
            return Err(
                "chat rover emergency stop is unavailable (no live rover HTTP target configured)"
                    .into(),
            );
        }
        self.dispatch_and_poll(ctx, ChatCommand::EmergencyStopRover)?;
        Ok(json!({ "queued": true, "acknowledged": false }))
    }

    pub fn api_confirm_unplugged(&mut self, ctx: &egui::Context) -> Result<Value, String> {
        self.require_connected()?;
        if !self.is_ready() {
            return Err("Operator Chat controls are not ready yet".into());
        }
        if !self.panel.config.emergency_stop_available {
            return Err(
                "confirm-unplugged is unavailable (no live rover HTTP target configured)".into(),
            );
        }
        self.dispatch_and_poll(ctx, ChatCommand::ConfirmRoverUnplugged)?;
        Ok(json!({ "queued": true, "acknowledged": false }))
    }

    fn connect_demo(&mut self, ctx: &egui::Context) {
        self.connect_error = None;
        let runner_cfg = RunnerConfig {
            preset: ChatPreset::Mouse,
            endpoint_source: EndpointSource::Demo,
            playtime_chat_bin: resolve_playtime_chat_bin(self.playtime_chat_bin.clone()),
            workspace: std::env::current_dir().unwrap_or_else(|_| PathBuf::from(".")),
            state_dir: self.state_dir.clone().unwrap_or_else(default_state_dir),
            mouse: MouseRunnerConfig {
                url: None,
                sim: true,
                sim_unplugged: false,
                sim_fixed_camera: false,
                initial_motion_mode: MotionMode::ReadOnly,
                ..Default::default()
            },
            spacewars: Default::default(),
            extra_args: Vec::new(),
            show_close_button: false,
        };
        self.reset_observed_state();
        self.panel = ChatPanel::new(ChatConfigView::default()).with_theme(self.theme);
        if let Some(prompt) = self.pending_prompt.take() {
            self.panel.insert_prompt(&prompt);
        }
        self.runner = Some(PlaytimeRunner::start(runner_cfg, Some(ctx.clone())));
        self.active_target_label = Some("Demo (offline preview)".to_owned());
        self.poll_runner(ctx);
    }

    fn connect(
        &mut self,
        ctx: &egui::Context,
        live_http_url: Option<&str>,
        arena_cam_url: Option<&str>,
    ) {
        self.connect_error = None;

        let endpoint_source = if let Some((endpoint, model_lock)) = &self.direct_endpoint {
            EndpointSource::Direct {
                endpoint: endpoint.clone(),
                model_lock: model_lock.clone(),
                profile_label: derive_lock_label(model_lock),
            }
        } else {
            let profile = self.profile.trim().to_owned();
            if profile.is_empty() {
                self.connect_error = Some(
                    "Enter a Playtime profile name (or set MOUSE_CHAT_PROFILE / --chat-profile), or click Demo."
                        .to_owned(),
                );
                return;
            }
            match resolve_launcher(self.launcher.clone()) {
                Ok(launcher) => EndpointSource::ProfileHold { profile, launcher },
                Err(err) => {
                    self.connect_error = Some(err);
                    return;
                }
            }
        };

        let (mouse_cfg, target_label) = match live_http_url {
            Some(url) => (
                MouseRunnerConfig {
                    url: Some(url.to_owned()),
                    sim: false,
                    sim_unplugged: false,
                    sim_fixed_camera: false,
                    initial_motion_mode: MotionMode::ReadOnly,
                    arena_cam: Some(arena_cam_url.unwrap_or("off").to_owned()),
                    ..Default::default()
                },
                format!("Live: {url}"),
            ),
            None => (
                MouseRunnerConfig {
                    url: None,
                    sim: true,
                    sim_unplugged: false,
                    sim_fixed_camera: false,
                    initial_motion_mode: MotionMode::ReadOnly,
                    ..Default::default()
                },
                "Simulated Mouse (sim)".to_owned(),
            ),
        };

        let runner_cfg = RunnerConfig {
            preset: ChatPreset::Mouse,
            endpoint_source,
            playtime_chat_bin: resolve_playtime_chat_bin(self.playtime_chat_bin.clone()),
            workspace: std::env::current_dir().unwrap_or_else(|_| PathBuf::from(".")),
            state_dir: self.state_dir.clone().unwrap_or_else(default_state_dir),
            mouse: mouse_cfg,
            spacewars: Default::default(),
            extra_args: Vec::new(),
            show_close_button: false,
        };
        self.reset_observed_state();
        self.panel = ChatPanel::new(ChatConfigView::default()).with_theme(self.theme);
        if let Some(prompt) = self.pending_prompt.take() {
            self.panel.insert_prompt(&prompt);
        }
        self.runner = Some(PlaytimeRunner::start(runner_cfg, Some(ctx.clone())));
        self.active_target_label = Some(target_label);
        self.poll_runner(ctx);
    }

    /// Render the docked left-side drawer contents.
    pub fn show(&mut self, ui: &mut Ui, live_http_url: Option<&str>, arena_cam_url: Option<&str>) {
        ui.set_max_width(ui.available_width().max(240.0));
        let ctx = ui.ctx().clone();
        self.maybe_autostart(&ctx);

        // Top compact dock control bar (connection status + Disconnect / Hide).
        let mut want_disconnect = false;
        let mut want_hide = false;

        ui.horizontal(|ui| {
            ui.label(
                RichText::new("OPERATOR CHAT")
                    .font(FontId::monospace(11.0))
                    .color(Color32::from_rgb(105, 227, 206))
                    .strong(),
            );
            if let Some(target) = &self.active_target_label {
                ui.add(
                    egui::Label::new(
                        RichText::new(format!("· {target}"))
                            .font(FontId::monospace(10.5))
                            .color(Color32::from_rgb(156, 176, 194)),
                    )
                    .truncate(),
                );
            }
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if ui
                    .small_button("Hide")
                    .on_hover_text(if self.runner.is_some() {
                        "Collapse the chat drawer without releasing the model hold"
                    } else {
                        "Close the chat drawer"
                    })
                    .clicked()
                {
                    want_hide = true;
                }
                if self.runner.is_some()
                    && ui
                        .add(
                            egui::Button::new(
                                RichText::new("Disconnect chat")
                                    .size(11.0)
                                    .color(self.theme.amber),
                            )
                            .small(),
                        )
                        .on_hover_text("Stop chat session and release the active model GPU hold")
                        .clicked()
                {
                    want_disconnect = true;
                }
            });
        });

        ui.add_space(6.0);
        ui.separator();
        ui.add_space(6.0);

        if want_disconnect {
            self.disconnect();
        }
        if want_hide {
            self.open = false;
            return;
        }

        if self.runner.is_some() {
            self.poll_runner(&ctx);
            let cmds = self.panel.draw_ui(ui);
            for cmd in cmds {
                if matches!(cmd, ChatCommand::ClosePanel) {
                    self.open = false;
                }
                if let Some(runner) = self.runner.as_mut() {
                    runner.dispatch(&ctx, cmd);
                }
            }
        } else {
            self.render_disconnected_setup(ui, &ctx, live_http_url, arena_cam_url);
        }
    }

    fn render_disconnected_setup(
        &mut self,
        ui: &mut Ui,
        ctx: &egui::Context,
        live_http_url: Option<&str>,
        arena_cam_url: Option<&str>,
    ) {
        let mut want_connect = false;
        let mut want_demo = false;

        egui::Frame::new()
            .fill(self.theme.bg_card)
            .stroke(Stroke::new(1.0_f32, self.theme.border_subtle))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(12))
            .show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                ui.label(
                    RichText::new("Mouse Operator Chat")
                        .size(15.0)
                        .strong()
                        .color(self.theme.ink_primary),
                );
                ui.add_space(4.0);
                ui.label(
                    RichText::new(
                        "Idle — no model server is running yet. Click Connect to hold the model on demand; Disconnect or closing the window releases it automatically.",
                    )
                    .size(12.0)
                    .color(self.theme.ink_secondary),
                );
                ui.add_space(10.0);

                if let Some((endpoint, lock)) = &self.direct_endpoint {
                    ui.label(
                        RichText::new(format!("Direct endpoint: {endpoint}"))
                            .font(FontId::monospace(11.0))
                            .color(self.theme.teal),
                    );
                    ui.label(
                        RichText::new(format!("Model lock: {}", lock.display()))
                            .font(FontId::monospace(10.5))
                            .color(self.theme.ink_muted),
                    );
                } else {
                    ui.label(
                        RichText::new("Playtime profile")
                            .size(11.5)
                            .color(self.theme.ink_secondary),
                    );
                    let resp = ui.add(
                        egui::TextEdit::singleline(&mut self.profile)
                            .hint_text("e.g. your-verified-vl-profile")
                            .desired_width(ui.available_width()),
                    );
                    if resp.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)) {
                        want_connect = true;
                    }
                }

                ui.add_space(8.0);
                let (target_text, target_col) = match live_http_url {
                    Some(url) => (format!("Rover target: {url} (live)"), self.theme.emerald),
                    None => (
                        "Rover target: Simulated Mouse (connect Live Rover for hardware)"
                            .to_owned(),
                        self.theme.ink_secondary,
                    ),
                };
                ui.label(
                    RichText::new(target_text)
                        .font(FontId::monospace(11.0))
                        .color(target_col),
                );

                ui.add_space(10.0);
                let disconnecting = self.is_disconnecting();
                if disconnecting {
                    ui.label(
                        RichText::new("Releasing previous model hold…")
                            .size(11.5)
                            .color(self.theme.amber),
                    );
                    ui.add_space(6.0);
                    ctx.request_repaint_after(std::time::Duration::from_millis(50));
                }
                ui.horizontal(|ui| {
                    let can_connect = !disconnecting
                        && (self.direct_endpoint.is_some() || !self.profile.trim().is_empty());
                    let connect_btn = egui::Button::new(
                        RichText::new("Connect")
                            .strong()
                            .color(Color32::from_rgb(236, 250, 245)),
                    )
                    .fill(self.theme.primary_button_fill);
                    if ui
                        .add_enabled(can_connect, connect_btn)
                        .on_hover_text(
                            "Acquire the configured Playtime profile hold and start Mouse Operator Chat",
                        )
                        .clicked()
                    {
                        want_connect = true;
                    }
                    if ui
                        .add_enabled(!disconnecting, egui::Button::new("Demo"))
                        .on_hover_text("Open an offline preview conversation without any GPU hold")
                        .clicked()
                    {
                        want_demo = true;
                    }
                });

                if let Some(queued) = self.pending_prompt.clone() {
                    ui.add_space(8.0);
                    let mut clear_queued = false;
                    egui::Frame::new()
                        .fill(self.theme.bg_inset)
                        .stroke(Stroke::new(1.0_f32, self.theme.teal.linear_multiply(0.5_f32)))
                        .corner_radius(CornerRadius::same(6))
                        .inner_margin(Margin::same(8))
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.label(
                                    RichText::new("Queued from map (connect to send)")
                                        .size(10.5_f32)
                                        .strong()
                                        .color(self.theme.teal),
                                );
                                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                    if ui.small_button("Clear").clicked() {
                                        clear_queued = true;
                                    }
                                });
                            });
                            ui.label(
                                RichText::new(queued)
                                    .size(11.0_f32)
                                    .color(self.theme.ink_primary),
                            );
                        });
                    if clear_queued {
                        self.pending_prompt = None;
                    }
                }

                if let Some(err) = &self.connect_error {
                    ui.add_space(8.0);
                    ui.label(
                        RichText::new(err)
                            .size(11.5)
                            .color(self.theme.coral),
                    );
                }
            });

        if want_connect {
            self.connect(ctx, live_http_url, arena_cam_url);
        } else if want_demo {
            self.connect_demo(ctx);
        }
    }
}

fn motion_mode_str(mode: MotionMode) -> &'static str {
    match mode {
        MotionMode::ReadOnly => "read_only",
        MotionMode::Armed => "armed",
    }
}

fn tool_status_str(status: ToolStatus) -> &'static str {
    match status {
        ToolStatus::Running => "running",
        ToolStatus::Done => "done",
        ToolStatus::Error => "error",
    }
}

fn turn_to_json(turn: &ChatTurn) -> Value {
    let tools: Vec<Value> = turn
        .tools
        .iter()
        .map(|t| {
            json!({
                "index": t.index,
                "name": t.name,
                "status": tool_status_str(t.status),
                "summary": t.summary,
            })
        })
        .collect();
    let proposals: Vec<Value> = turn
        .proposals
        .iter()
        .map(|p| {
            json!({
                "id": p.id,
                "action": p.action,
                "label": p.label,
                "status": p.status.label(),
                "error": p.error,
            })
        })
        .collect();
    let images: Vec<Value> = turn
        .images
        .iter()
        .map(|img| {
            json!({
                "id": img.id,
                "label": img.label,
                "mime": img.mime,
                "bytes": img.bytes.len(),
            })
        })
        .collect();
    json!({
        "id": turn.id,
        "prompt": turn.prompt,
        "status": turn.status.as_str(),
        "started_at": turn.started_at,
        "finished_at": turn.finished_at,
        "assistant_text": turn.assistant_text,
        "tools": tools,
        "images": images,
        "proposals": proposals,
        "stop_reason": turn.stop_reason,
        "error": turn.error,
        "needs_recovery": turn.needs_recovery,
        "usage": turn.usage.as_ref().map(|u| json!({
            "context_input_tokens": u.context_input_tokens,
            "context_tokens": u.context_tokens,
            "generated_tokens": u.generated_tokens,
            "model_calls": u.model_calls,
            "elapsed_ms": u.elapsed_ms,
            "compacted": u.compacted,
        })),
        "telemetry": turn.telemetry.as_ref().map(|t| json!({
            "x_m": t.x_m,
            "y_m": t.y_m,
            "heading_deg": t.heading_deg,
            "battery_v": t.battery_v,
            "soc_pct": t.soc_pct,
            "tether_state": t.tether_state,
            "motion_armed": t.motion_armed,
            "view_id": t.view_id,
        })),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn normalize_http_url_adds_scheme_and_strips_trailing_slash() {
        assert_eq!(
            normalize_http_url("127.0.0.1:7421"),
            "http://127.0.0.1:7421"
        );
        assert_eq!(
            normalize_http_url("http://rover.local:7421/"),
            "http://rover.local:7421"
        );
        assert_eq!(
            normalize_http_url("https://rover.example/api/"),
            "https://rover.example/api"
        );
    }

    #[test]
    fn chat_dock_starts_idle_without_gpu_hold_by_default() {
        let dock = ChatDock::new(ChatDockConfig {
            profile: Some("sample-profile".to_owned()),
            ..ChatDockConfig::default()
        });
        assert!(!dock.open);
        assert!(!dock.is_connected());
        assert!(!dock.is_busy());
    }

    #[test]
    fn queue_prompt_from_map_opens_drawer_pins_and_extracts_spatial_overlays() {
        use playtime_chat_ui::{ChatTurn, ToolStatus, ToolTrace, TurnStatus};

        let mut dock = ChatDock::new(ChatDockConfig::default());
        dock.queue_prompt_from_map(
            "Go to (x_m=+0.40, y_m=+0.80)".to_owned(),
            Some(ChatMapPin {
                label: "Chat pin (+0.40, +0.80)".to_owned(),
                desktop_xy: (0.40, 0.80),
                pi_xy: (0.40, 0.80),
            }),
        );
        assert!(dock.open);
        assert_eq!(dock.pending_prompt(), Some("Go to (x_m=+0.40, y_m=+0.80)"));
        assert_eq!(dock.map_pin().unwrap().desktop_xy, (0.40, 0.80));

        dock.apply_panel_event(ChatEvent::HistoryLoaded {
            session_id: "s1".to_owned(),
            turns: vec![ChatTurn {
                id: "t1".to_owned(),
                prompt: "Survey and plan".to_owned(),
                status: TurnStatus::Completed,
                tools: vec![
                    ToolTrace {
                        index: 1,
                        name: "survey_from_here".to_owned(),
                        status: ToolStatus::Done,
                        summary: Some("6/6 stops".to_owned()),
                        detail: None,
                        started_at_ms: None,
                        elapsed_ms: None,
                        spatial: Some(MouseSpatialAnnotation::Survey {
                            start_x_m: 0.1,
                            start_y_m: 0.2,
                            start_heading_deg: 0.0,
                            stops: vec![SurveyStopAnnotation {
                                index: 1,
                                bearing_deg: 0.0,
                                heading_deg: 0.0,
                                forward_clearance_m: Some(0.72),
                                low_hazard: true,
                                nearest_low_m: Some(0.34),
                            }],
                        }),
                    },
                    ToolTrace {
                        index: 2,
                        name: "goto".to_owned(),
                        status: ToolStatus::Done,
                        summary: Some("ok".to_owned()),
                        detail: None,
                        started_at_ms: None,
                        elapsed_ms: None,
                        spatial: Some(MouseSpatialAnnotation::PlannedRoute {
                            label: "goto (preview)".to_owned(),
                            dry_run: true,
                            world_waypoints: vec![[0.1, 0.5], [0.4, 0.8]],
                        }),
                    },
                ],
                ..Default::default()
            }],
            context: None,
            needs_recovery: false,
            active_turn: None,
        });

        let ov = dock.spatial_overlays();
        assert_eq!(ov.latest_survey.as_ref().unwrap().stops.len(), 1);
        assert!(ov.latest_survey.as_ref().unwrap().stops[0].low_hazard);
        assert_eq!(
            ov.latest_route.as_ref().unwrap().world_waypoints,
            vec![[0.1, 0.5], [0.4, 0.8]]
        );
    }
}
