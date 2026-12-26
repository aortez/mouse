//! Left-side docked Playtime Operator Chat drawer for `mouse-desktop`.
//!
//! Uses a lazy GPU-hold lifecycle: opening the drawer does not touch any model
//! server until the user clicks **Connect** (or **Demo**). Clicking **Disconnect**
//! or closing the desktop window drops [`PlaytimeRunner`], releasing any active
//! `run-strata.py --hold` immediately.

use std::path::PathBuf;

use eframe::egui::{
    self, Align, Color32, CornerRadius, FontId, Layout, Margin, RichText, Stroke, Ui,
};
use playtime_chat_ui::{
    ChatBackend, ChatCommand, ChatConfigView, ChatPanel, ChatPreset, ChatTheme, EndpointSource,
    MotionMode, MouseRunnerConfig, PlaytimeRunner, RunnerConfig, default_state_dir,
    derive_lock_label, resolve_launcher, resolve_playtime_chat_bin,
};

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
    active_target_label: Option<String>,
    connect_error: Option<String>,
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
            active_target_label: None,
            connect_error: None,
        }
    }

    /// True while a runner (GPU profile hold, direct endpoint, or demo) is attached.
    pub fn is_connected(&self) -> bool {
        self.runner.is_some()
    }

    /// True while a turn is actively streaming or a backend is connected and polling.
    pub fn is_busy(&self) -> bool {
        self.runner.is_some() && (self.panel.is_busy() || self.panel.selected_session().is_none())
    }

    /// Start offline Demo mode if configured via `--chat-demo`.
    pub fn maybe_autostart(&mut self, ctx: &egui::Context) {
        if self.autostart_demo && self.runner.is_none() {
            self.autostart_demo = false;
            self.connect_demo(ctx);
        }
    }

    /// Keep draining runner events while the drawer is collapsed so an in-flight
    /// turn or hold startup finishes cleanly without dropping the GPU hold.
    pub fn poll_background(&mut self, ctx: &egui::Context) {
        if let Some(runner) = self.runner.as_mut() {
            for ev in runner.poll(ctx) {
                self.panel.apply_event(ev);
            }
        }
    }

    /// Drop the active runner, immediately releasing any `run-strata.py --hold`.
    pub fn disconnect(&mut self) {
        self.runner = None;
        self.active_target_label = None;
        self.connect_error = None;
        self.panel = ChatPanel::new(ChatConfigView::default()).with_theme(self.theme);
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
            },
            extra_args: Vec::new(),
            show_close_button: false,
        };
        self.panel = ChatPanel::new(ChatConfigView::default()).with_theme(self.theme);
        self.runner = Some(PlaytimeRunner::start(runner_cfg, Some(ctx.clone())));
        self.active_target_label = Some("Demo (offline preview)".to_owned());
    }

    fn connect(&mut self, ctx: &egui::Context, live_http_url: Option<&str>) {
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
            extra_args: Vec::new(),
            show_close_button: false,
        };
        self.panel = ChatPanel::new(ChatConfigView::default()).with_theme(self.theme);
        self.runner = Some(PlaytimeRunner::start(runner_cfg, Some(ctx.clone())));
        self.active_target_label = Some(target_label);
    }

    /// Render the docked left-side drawer contents.
    pub fn show(&mut self, ui: &mut Ui, live_http_url: Option<&str>) {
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
                ui.label(
                    RichText::new(format!("· {target}"))
                        .font(FontId::monospace(10.5))
                        .color(Color32::from_rgb(156, 176, 194)),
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

        if let Some(runner) = self.runner.as_mut() {
            let cmds = self.panel.show(ui, runner);
            if cmds
                .iter()
                .any(|cmd| matches!(cmd, ChatCommand::ClosePanel))
            {
                self.open = false;
            }
        } else {
            self.render_disconnected_setup(ui, &ctx, live_http_url);
        }
    }

    fn render_disconnected_setup(
        &mut self,
        ui: &mut Ui,
        ctx: &egui::Context,
        live_http_url: Option<&str>,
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
                ui.horizontal(|ui| {
                    let can_connect =
                        self.direct_endpoint.is_some() || !self.profile.trim().is_empty();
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
                        .button("Demo")
                        .on_hover_text("Open an offline preview conversation without any GPU hold")
                        .clicked()
                    {
                        want_demo = true;
                    }
                });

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
            self.connect(ctx, live_http_url);
        } else if want_demo {
            self.connect_demo(ctx);
        }
    }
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
}
