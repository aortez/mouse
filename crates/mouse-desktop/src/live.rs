//! Background client for `moused` live LiDAR + ESP32 telemetry streams
//! (supports both direct `HOST:PORT` TCP sockets and on-demand `ssh://HOST` sessions).

use std::io::{BufRead, BufReader};
use std::net::{TcpStream, ToSocketAddrs};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use mouse_sim::{
    comparison::bearing_deg,
    frontier::{CandidateView, ExplorePolicy, recommend_views},
    ld19::{self, Sample},
    occupancy::{DEFAULT_CELL_M, Mount, OccupancyGrid, Pose},
    scan_match::{ScanMatchResult, SearchWindow, match_scan_to_grid},
};
use moused::{
    StreamEvent, hex_decode,
    power::{BatteryLevel, PowerState},
    session::{SESSION_VERSION, SessionEvent, SessionRecord, SessionTelemetry},
};

use crate::timeline::StepMetrics;

#[derive(Clone, Debug)]
pub struct LivePowerStatus {
    pub mono_ms: u64,
    pub state: PowerState,
    pub level: BatteryLevel,
    pub v_volts: f64,
    pub ema_v: f64,
    pub dv_dt_v_per_min: f64,
    pub recent_event: Option<String>,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct LiveTelemetry {
    pub mono_ms: u64,
    pub v_volts: f64,
    pub pan_deg: Option<f64>,
    pub tilt_deg: Option<f64>,
    pub odl_cm: f64,
    pub odr_cm: f64,
    pub l_mps: f64,
    pub r_mps: f64,
    pub gz_raw: i64,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LiveStatus {
    Disconnected,
    Connecting,
    Streaming(String),
    Error(String),
}

enum WorkerMsg {
    Status(LiveStatus),
    Scan {
        seq: u64,
        mono_ms: u64,
        crc_errors: u64,
        raw: Vec<u8>,
        samples: Vec<Sample>,
    },
    Telemetry {
        tel: LiveTelemetry,
        raw_esp32: Option<String>,
    },
    Power(LivePowerStatus),
}

struct StepOutcomeMsg {
    move_spec: String,
    result: Result<CompletedStep, String>,
}

struct CompletedStep {
    stop_reason: String,
    settled_at_rest: bool,
    drive_writes: usize,
    post_raw: Option<Vec<u8>>,
    post_samples: Vec<Sample>,
    tail_tel: Option<LiveTelemetry>,
    report_json: String,
}

/// Gate deciding whether a supervised multi-step `Auto-Step` tour may safely queue another move.
/// Requires nominal completion (`target_reached`), verified stationary rest, a post-step scan,
/// and (whenever a prior map exists) an accepted scan-to-map pose alignment.
pub fn can_continue_auto_step(
    stop_reason: &str,
    settled_at_rest: bool,
    has_post_scan: bool,
    align_required: bool,
    align_accepted: bool,
) -> Result<(), &'static str> {
    if stop_reason != "target_reached" {
        return Err("step did not reach target");
    }
    if !settled_at_rest {
        return Err("wheels did not settle at rest");
    }
    if !has_post_scan {
        return Err("missing post-step LiDAR scan");
    }
    if align_required && !align_accepted {
        return Err("scan alignment rejected");
    }
    Ok(())
}

fn verify_settle_tail_quiet(tail: &[serde_json::Value]) -> bool {
    if tail.len() < 5 {
        return false;
    }
    let recent = &tail[tail.len() - 5..];
    let mut ref_odo: Option<(f64, f64)> = None;
    for s in recent {
        let (Some(l), Some(r), Some(odl), Some(odr)) = (
            s.get("L").and_then(serde_json::Value::as_f64),
            s.get("R").and_then(serde_json::Value::as_f64),
            s.get("odl").and_then(serde_json::Value::as_f64),
            s.get("odr").and_then(serde_json::Value::as_f64),
        ) else {
            return false;
        };
        if !l.is_finite() || !r.is_finite() || l != 0.0 || r != 0.0 {
            return false;
        }
        match ref_odo {
            None => ref_odo = Some((odl, odr)),
            Some(prev) if prev != (odl, odr) => return false,
            _ => {}
        }
    }
    true
}

struct ActiveStep {
    move_spec: String,
    release: Arc<AtomicBool>,
    rx: Receiver<StepOutcomeMsg>,
    reconnect_after: bool,
    child_slot: Arc<std::sync::Mutex<Option<Child>>>,
    _handle: JoinHandle<()>,
}

impl Drop for ActiveStep {
    fn drop(&mut self) {
        self.release.store(true, Ordering::Relaxed);
        if let Ok(mut guard) = self.child_slot.lock()
            && let Some(mut child) = guard.take()
        {
            drop(child.stdin.take());
            thread::sleep(Duration::from_millis(40));
            let _ = child.kill();
            let _ = child.wait();
        }
    }
}

/// Convert a frontier candidate viewpoint into a single bounded supervised step
/// (`pivot:±DEG` in `5..=90°` or `forward:DIST` in `0.05..=0.20 m`).
pub fn next_step_spec_for_candidate(pose: Pose, cand: &CandidateView) -> Option<String> {
    let goal_dist = (cand.pose.x_m - pose.x_m).hypot(cand.pose.y_m - pose.y_m);
    if goal_dist <= 0.10 {
        let yaw_err = bearing_deg(cand.pose.heading_deg, pose.heading_deg);
        if yaw_err.abs() < 5.0 {
            return None;
        }
        return Some(format!("pivot:{:.0}", yaw_err.clamp(-90.0, 90.0)));
    }
    let wp = cand
        .path
        .iter()
        .copied()
        .find(|&(wx, wy)| (wx - pose.x_m).hypot(wy - pose.y_m) >= 0.12)
        .unwrap_or((cand.pose.x_m, cand.pose.y_m));
    let dx = wp.0 - pose.x_m;
    let dy = wp.1 - pose.y_m;
    let dist = dx.hypot(dy);
    let target_heading = dx.atan2(dy).to_degrees();
    let yaw_err = bearing_deg(target_heading, pose.heading_deg);
    if yaw_err.abs() >= 15.0 {
        Some(format!("pivot:{:.0}", yaw_err.clamp(-90.0, 90.0)))
    } else {
        Some(format!("forward:{:.2}", dist.clamp(0.05, 0.20)))
    }
}

struct ActiveWorker {
    stop: Arc<AtomicBool>,
    rx: Receiver<WorkerMsg>,
    child_stdin_kill: Option<Arc<std::sync::Mutex<Option<Child>>>>,
    _handle: JoinHandle<()>,
}

impl Drop for ActiveWorker {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(lock) = &self.child_stdin_kill
            && let Ok(mut guard) = lock.lock()
            && let Some(mut child) = guard.take()
        {
            // Dropping stdin signals remote `moused --stdio` to resume rasprover.service cleanly.
            drop(child.stdin.take());
            thread::sleep(Duration::from_millis(40));
            let _ = child.kill();
            let _ = child.wait();
        }
    }
}

pub struct LiveRoverState {
    pub target: String,
    pub status: LiveStatus,
    pub pose: Pose,
    pub integrate_map: bool,
    pub grid: OccupancyGrid,
    pub frontiers: Vec<(usize, usize)>,
    pub last_samples: Vec<Sample>,
    pub trail: Vec<Pose>,
    pub series: Vec<StepMetrics>,
    pub scans_received: u64,
    pub crc_errors: u64,
    pub telemetry: Option<LiveTelemetry>,
    pub power: Option<LivePowerStatus>,
    pub saved_notice: Option<String>,
    pub step_armed: bool,
    pub auto_step_budget: usize,
    /// Full `step_guard.py` JSON reports captured during live supervised steps (for Motion Lab).
    pub captured_step_reports: Vec<(String, String)>,
    auto_steps_remaining: usize,
    auto_step_policy: ExplorePolicy,
    auto_step_reconnect_at_end: bool,
    auto_step_cooldown_until: Option<Instant>,
    extent_m: f64,
    cell_m: f64,
    stream_source: String,
    session_events: Vec<SessionEvent>,
    last_stream_mono_ms: u64,
    last_recorded_pose: Pose,
    last_recorded_integrate: bool,
    last_recorded_mount: Option<Mount>,
    pending_pose_label: Option<String>,
    worker: Option<ActiveWorker>,
    active_step: Option<ActiveStep>,
}

impl LiveRoverState {
    pub fn new(extent_m: f64, cell_m: f64, initial_target: Option<String>) -> Self {
        let cell_m = cell_m.max(0.01);
        Self {
            target: initial_target.unwrap_or_else(|| "127.0.0.1:7420".to_owned()),
            status: LiveStatus::Disconnected,
            pose: Pose::default(),
            integrate_map: true,
            grid: OccupancyGrid::centered(extent_m, cell_m),
            frontiers: Vec::new(),
            last_samples: Vec::new(),
            trail: vec![Pose::default()],
            series: Vec::new(),
            scans_received: 0,
            crc_errors: 0,
            telemetry: None,
            power: None,
            saved_notice: None,
            step_armed: false,
            auto_step_budget: 5,
            captured_step_reports: Vec::new(),
            auto_steps_remaining: 0,
            auto_step_policy: ExplorePolicy::Geometry,
            auto_step_reconnect_at_end: false,
            auto_step_cooldown_until: None,
            extent_m,
            cell_m,
            stream_source: "live".to_owned(),
            session_events: Vec::new(),
            last_stream_mono_ms: 0,
            last_recorded_pose: Pose::default(),
            last_recorded_integrate: true,
            last_recorded_mount: None,
            pending_pose_label: None,
            worker: None,
            active_step: None,
        }
    }

    pub fn is_ssh_target(&self) -> bool {
        self.target
            .trim()
            .strip_prefix("ssh://")
            .is_some_and(|h| !h.is_empty() && !h.starts_with('-'))
    }

    pub fn is_stepping(&self) -> bool {
        self.active_step.is_some()
    }

    pub fn is_auto_stepping(&self) -> bool {
        self.auto_steps_remaining > 0
    }

    pub fn auto_steps_remaining(&self) -> usize {
        self.auto_steps_remaining
    }

    pub fn active_step_label(&self) -> Option<&str> {
        self.active_step.as_ref().map(|s| s.move_spec.as_str())
    }

    /// Request immediate deadman release (`{"op":"release"}`) on any active supervised step
    /// and cancel any remaining queued Auto-Step moves.
    pub fn release_step(&mut self) {
        let was_auto = self.auto_steps_remaining > 0;
        self.auto_steps_remaining = 0;
        self.auto_step_cooldown_until = None;
        if let Some(step) = &mut self.active_step {
            if was_auto && self.auto_step_reconnect_at_end {
                step.reconnect_after = true;
                self.auto_step_reconnect_at_end = false;
            }
            step.release.store(true, Ordering::Relaxed);
            self.saved_notice = Some(format!("Release requested for {}...", step.move_spec));
        } else if was_auto {
            let reconnect = std::mem::take(&mut self.auto_step_reconnect_at_end);
            self.saved_notice = Some("Auto-Step tour stopped by operator".into());
            if reconnect {
                self.connect();
            }
        }
    }

    /// Stop an active Auto-Step tour immediately (releasing any in-flight move too).
    pub fn stop_auto_steps(&mut self) {
        self.release_step();
    }

    /// Start a bounded multi-step autonomous exploration tour (1..=N consecutive supervised steps),
    /// auto-aligning and re-planning from the updated occupancy grid after each step without
    /// churning the read-only `moused` stream in between.
    pub fn start_auto_steps(
        &mut self,
        count: usize,
        policy: ExplorePolicy,
        mount: &Mount,
    ) -> Result<String, String> {
        if !self.step_armed {
            return Err("arm single-step moves before starting Auto-Step".into());
        }
        if self.active_step.is_some() || self.auto_steps_remaining > 0 {
            return Err("a supervised step is already running".into());
        }
        if !self.is_ssh_target() {
            return Err("supervised steps require an ssh://HOST target".into());
        }
        if count == 0 {
            return Err("auto-step budget must be at least 1".into());
        }
        let spec = self
            .plan_next_auto_step(policy, mount)
            .ok_or_else(|| "no reachable frontier viewpoint yet (scan first)".to_owned())?;
        self.auto_step_reconnect_at_end = self.is_connected();
        self.auto_steps_remaining = count;
        self.auto_step_policy = policy;
        self.auto_step_cooldown_until = None;
        if let Err(err) = self.launch_supervised_step(spec.clone(), false) {
            self.auto_steps_remaining = 0;
            self.auto_step_reconnect_at_end = false;
            return Err(err);
        }
        Ok(spec)
    }

    fn plan_next_auto_step(&self, policy: ExplorePolicy, mount: &Mount) -> Option<String> {
        let views = recommend_views(&self.grid, self.pose, mount, policy);
        views
            .iter()
            .find_map(|cand| next_step_spec_for_candidate(self.pose, cand))
    }

    /// Execute one bounded supervised single-step move on the SSH rover via `step_guard.py`,
    /// auto-aligning the post-step LiDAR scan onto the occupancy grid upon completion.
    pub fn start_supervised_step(&mut self, move_spec: impl Into<String>) -> Result<(), String> {
        let reconnect_after = self.is_connected();
        self.launch_supervised_step(move_spec.into(), reconnect_after)
    }

    fn launch_supervised_step(
        &mut self,
        move_spec: String,
        reconnect_after: bool,
    ) -> Result<(), String> {
        if !self.step_armed {
            return Err("arm single-step moves before executing a step".into());
        }
        if self.active_step.is_some() {
            return Err("a supervised step is already running".into());
        }
        let Some(ssh_host) = self
            .target
            .trim()
            .strip_prefix("ssh://")
            .filter(|h| !h.is_empty() && !h.starts_with('-'))
            .map(ToOwned::to_owned)
        else {
            return Err("supervised steps require an ssh://HOST target".into());
        };
        // Disconnect read-only moused first so step_guard.py has exclusive serial ownership.
        self.integrate_map = false;
        self.disconnect();
        let tour_note = if self.auto_steps_remaining > 0 {
            format!(" · Auto-Step ({} left)", self.auto_steps_remaining)
        } else {
            String::new()
        };
        self.status = LiveStatus::Streaming(format!("step {move_spec}{tour_note}"));
        self.saved_notice = Some(format!(
            "Running supervised step `{move_spec}`{tour_note}..."
        ));

        let release = Arc::new(AtomicBool::new(false));
        let release_bg = Arc::clone(&release);
        let child_slot: Arc<std::sync::Mutex<Option<Child>>> =
            Arc::new(std::sync::Mutex::new(None));
        let child_slot_bg = Arc::clone(&child_slot);
        let (tx, rx) = mpsc::channel();
        let spec_bg = move_spec.clone();

        let handle = thread::spawn(move || {
            let result = run_ssh_step_worker(&ssh_host, &spec_bg, &release_bg, &child_slot_bg);
            let _ = tx.send(StepOutcomeMsg {
                move_spec: spec_bg,
                result,
            });
        });

        self.active_step = Some(ActiveStep {
            move_spec,
            release,
            rx,
            reconnect_after,
            child_slot,
            _handle: handle,
        });
        Ok(())
    }

    pub fn is_connected(&self) -> bool {
        self.worker.is_some()
            && matches!(
                self.status,
                LiveStatus::Connecting | LiveStatus::Streaming(_)
            )
    }

    pub fn has_session_data(&self) -> bool {
        self.scans_received > 0
    }

    pub fn session_event_count(&self) -> usize {
        self.session_events.len()
    }

    pub fn session_record(&self) -> SessionRecord {
        SessionRecord {
            events: self.session_events.clone(),
        }
    }

    pub fn set_pose_with_label(&mut self, pose: Pose, label: impl Into<String>) {
        self.pose = pose;
        self.pending_pose_label = Some(label.into());
    }

    /// Align the latest live scan against the current occupancy map and snap `self.pose`
    /// if the correlative scan match passes its confidence gate.
    pub fn align_pose(&mut self, mount: &Mount, window: SearchWindow) -> Option<ScanMatchResult> {
        if self.last_samples.is_empty() {
            self.saved_notice = Some("Align skipped: no live scan received yet".into());
            return None;
        }
        let res = match_scan_to_grid(&self.grid, mount, &self.last_samples, self.pose, window);
        if res.accepted {
            self.set_pose_with_label(res.pose, "Aligned");
            self.sync_session_controls(mount);
            self.saved_notice = Some(format!(
                "Aligned pose: Δ{:.1} cm, {:+.1}° (inliers {:.0}%, score {:.2})",
                res.delta_xy_m * 100.0,
                res.delta_deg,
                res.inlier_ratio * 100.0,
                res.score
            ));
        } else {
            self.saved_notice = Some(format!(
                "Align rejected: inliers {:.0}%, score {:.2} (pose unchanged)",
                res.inlier_ratio * 100.0,
                res.score
            ));
        }
        Some(res)
    }

    /// Record any calibration change immediately so history is preserved even before the next scan.
    pub fn record_calibration(&mut self, mount: &Mount) {
        if self.session_events.is_empty() {
            return;
        }
        if self.last_recorded_mount.as_ref() != Some(mount) {
            self.session_events.push(SessionEvent::Calibration {
                mono_ms: self.last_stream_mono_ms,
                mount: mount.into(),
            });
            self.last_recorded_mount = Some(mount.clone());
        }
    }

    fn ensure_session_meta(&mut self, mount: &Mount) {
        if !self.session_events.is_empty() {
            return;
        }
        self.session_events.push(SessionEvent::Meta {
            version: SESSION_VERSION,
            source: self.stream_source.clone(),
            extent_m: self.extent_m,
            cell_m: self.cell_m,
            pose: self.pose.into(),
            integrate_map: self.integrate_map,
            mount: mount.into(),
        });
        self.last_recorded_pose = self.pose;
        self.last_recorded_integrate = self.integrate_map;
        self.last_recorded_mount = Some(mount.clone());
        self.pending_pose_label = None;
    }

    /// Flush any operator pose, integration-toggle, or calibration edits into the session log
    /// before applying subsequent sensor observations.
    fn sync_session_controls(&mut self, mount: &Mount) {
        if self.session_events.is_empty() {
            return;
        }
        if self.last_recorded_mount.as_ref() != Some(mount) {
            self.session_events.push(SessionEvent::Calibration {
                mono_ms: self.last_stream_mono_ms,
                mount: mount.into(),
            });
            self.last_recorded_mount = Some(mount.clone());
        }
        if self.pose != self.last_recorded_pose || self.pending_pose_label.is_some() {
            self.session_events.push(SessionEvent::Pose {
                mono_ms: self.last_stream_mono_ms,
                pose: self.pose.into(),
                label: self.pending_pose_label.take(),
            });
            self.last_recorded_pose = self.pose;
        }
        if self.integrate_map != self.last_recorded_integrate {
            self.session_events.push(SessionEvent::Integration {
                mono_ms: self.last_stream_mono_ms,
                enabled: self.integrate_map,
            });
            self.last_recorded_integrate = self.integrate_map;
        }
    }

    pub fn connect(&mut self) {
        self.disconnect();
        let target = self.target.trim().to_owned();
        if target.is_empty() {
            self.status = LiveStatus::Error("target address is empty".into());
            return;
        }
        self.status = LiveStatus::Connecting;
        self.saved_notice = None;

        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);
        let (tx, rx) = mpsc::channel();
        let child_slot: Arc<std::sync::Mutex<Option<Child>>> =
            Arc::new(std::sync::Mutex::new(None));
        let child_slot_bg = Arc::clone(&child_slot);

        let handle = thread::spawn(move || {
            if let Some(ssh_host) = target.strip_prefix("ssh://") {
                run_ssh_worker(ssh_host, &stop_bg, &tx, &child_slot_bg);
            } else {
                run_tcp_worker(&target, &stop_bg, &tx);
            }
        });

        self.worker = Some(ActiveWorker {
            stop,
            rx,
            child_stdin_kill: Some(child_slot),
            _handle: handle,
        });
    }

    pub fn disconnect(&mut self) {
        self.worker = None;
        if matches!(
            self.status,
            LiveStatus::Connecting | LiveStatus::Streaming(_)
        ) {
            self.status = LiveStatus::Disconnected;
        }
    }

    pub fn clear_map(&mut self) {
        self.grid.reset();
        self.frontiers.clear();
        self.trail.clear();
        self.trail.push(self.pose);
        self.series.clear();
        if !self.session_events.is_empty() {
            self.session_events.push(SessionEvent::ClearMap {
                mono_ms: self.last_stream_mono_ms,
            });
        }
    }

    pub fn clear_recording(&mut self) {
        self.session_events.clear();
        self.last_stream_mono_ms = 0;
        self.last_recorded_mount = None;
        self.scans_received = 0;
        self.saved_notice = None;
    }

    pub fn save_session(&mut self, dir: &Path) -> Result<PathBuf, String> {
        if !self.has_session_data() {
            return Err("no live scans buffered yet".into());
        }
        let ts = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| d.as_secs());
        let path = dir.join(format!("session-{ts}.ndjson"));
        let record = self.session_record();
        record.save(&path)?;
        let msg = format!(
            "Saved {} events ({} scans) to {}",
            record.events.len(),
            self.scans_received,
            path.display()
        );
        self.saved_notice = Some(msg);
        Ok(path)
    }

    /// Drain any newly arrived scans/telemetry from the background stream thread
    /// and handle completion of any in-flight supervised single-step move.
    /// Returns `true` if at least one event updated UI state.
    pub fn poll(&mut self, mount: &Mount) -> bool {
        self.sync_session_controls(mount);
        let mut updated = false;

        if let Some(step_done) = self.active_step.as_ref().and_then(|s| s.rx.try_recv().ok()) {
            updated = true;
            let reconnect = self.active_step.take().is_some_and(|s| s.reconnect_after);
            self.finish_supervised_step(step_done, mount, reconnect);
        }

        let mut pending = Vec::new();
        if let Some(worker) = &self.worker {
            while let Ok(msg) = worker.rx.try_recv() {
                pending.push(msg);
            }
        }
        updated |= !pending.is_empty();
        let mut ended = false;
        for msg in pending {
            match msg {
                WorkerMsg::Status(st) => {
                    if let LiveStatus::Streaming(src) = &st {
                        self.stream_source = src.clone();
                    }
                    if matches!(st, LiveStatus::Disconnected | LiveStatus::Error(_)) {
                        ended = true;
                    }
                    self.status = st;
                }
                WorkerMsg::Power(p) => {
                    self.power = Some(p);
                }
                WorkerMsg::Telemetry { tel, raw_esp32 } => {
                    self.ensure_session_meta(mount);
                    self.sync_session_controls(mount);
                    self.last_stream_mono_ms = self.last_stream_mono_ms.max(tel.mono_ms);
                    self.telemetry = Some(tel);
                    self.session_events
                        .push(SessionEvent::Telemetry(SessionTelemetry {
                            mono_ms: tel.mono_ms,
                            v_volts: tel.v_volts,
                            pan_deg: tel.pan_deg,
                            tilt_deg: tel.tilt_deg,
                            odl_cm: tel.odl_cm,
                            odr_cm: tel.odr_cm,
                            l_mps: tel.l_mps,
                            r_mps: tel.r_mps,
                            gz_raw: tel.gz_raw,
                            raw_esp32,
                        }));
                }
                WorkerMsg::Scan {
                    seq,
                    mono_ms,
                    crc_errors,
                    raw,
                    samples,
                } => {
                    self.ensure_session_meta(mount);
                    self.sync_session_controls(mount);
                    self.last_stream_mono_ms = self.last_stream_mono_ms.max(mono_ms);
                    self.scans_received = seq;
                    self.crc_errors = crc_errors;
                    self.session_events
                        .push(SessionRecord::scan_event(seq, mono_ms, crc_errors, &raw));
                    self.last_samples = samples;

                    if self.integrate_map {
                        let last_scan =
                            self.grid
                                .integrate_scan(self.pose, mount, &self.last_samples);
                        self.frontiers = self.grid.frontiers();
                        if self.trail.last().is_none_or(|p| {
                            (p.x_m - self.pose.x_m).hypot(p.y_m - self.pose.y_m) > 0.02
                                || (p.heading_deg - self.pose.heading_deg).abs() > 2.0
                        }) {
                            self.trail.push(self.pose);
                        }
                        if self.series.len() >= 600 {
                            self.series.remove(0);
                        }
                        self.series.push(StepMetrics {
                            scan_seq: seq,
                            time_s: mono_ms as f64 / 1000.0,
                            counts: self.grid.counts(),
                            frontiers: self.frontiers.len(),
                            cleared_obstacles: self.grid.cleared_obstacle_count(),
                            last_scan,
                        });
                    }
                }
            }
        }
        if ended {
            self.worker = None;
        }
        if self.active_step.is_none()
            && self.auto_steps_remaining > 0
            && self
                .auto_step_cooldown_until
                .is_none_or(|deadline| Instant::now() >= deadline)
        {
            self.auto_step_cooldown_until = None;
            updated = true;
            if let Some(next_spec) = self.plan_next_auto_step(self.auto_step_policy, mount) {
                if let Err(err) = self.launch_supervised_step(next_spec, false) {
                    self.auto_steps_remaining = 0;
                    let reconnect = std::mem::take(&mut self.auto_step_reconnect_at_end);
                    self.saved_notice = Some(format!("Auto-Step stopped: {err}"));
                    if reconnect {
                        self.connect();
                    }
                }
            } else {
                self.auto_steps_remaining = 0;
                let reconnect = std::mem::take(&mut self.auto_step_reconnect_at_end);
                self.saved_notice =
                    Some("Auto-Step tour complete: no reachable frontier viewpoints left".into());
                if reconnect {
                    self.connect();
                }
            }
        }
        updated
    }

    fn finish_supervised_step(&mut self, msg: StepOutcomeMsg, mount: &Mount, reconnect: bool) {
        let in_tour = self.auto_steps_remaining > 0;
        match msg.result {
            Ok(done) => {
                let report_label = format!(
                    "live #{}: {}",
                    self.captured_step_reports.len() + 1,
                    msg.move_spec
                );
                self.captured_step_reports
                    .push((report_label, done.report_json));

                let mut notice = format!(
                    "Step `{}` -> {} ({} drives{})",
                    msg.move_spec,
                    done.stop_reason,
                    done.drive_writes,
                    if done.settled_at_rest {
                        ""
                    } else {
                        ", NOT settled"
                    }
                );
                let has_post_scan = !done.post_samples.is_empty();
                let align_required = self.grid.counts().occupied >= 8;
                let mut align_accepted = false;

                if has_post_scan {
                    self.last_samples = done.post_samples;
                    if align_required {
                        let m = match_scan_to_grid(
                            &self.grid,
                            mount,
                            &self.last_samples,
                            self.pose,
                            SearchWindow::wide_turn(),
                        );
                        align_accepted = m.accepted;
                        if m.accepted {
                            self.set_pose_with_label(m.pose, format!("After {}", msg.move_spec));
                            notice.push_str(&format!(
                                " · aligned Δ{:.1} cm, {:+.1}° ({:.0}% inliers)",
                                m.delta_xy_m * 100.0,
                                m.delta_deg,
                                m.inlier_ratio * 100.0
                            ));
                        } else {
                            notice.push_str(&format!(
                                " · align rejected ({:.0}% inliers; map not fused)",
                                m.inlier_ratio * 100.0
                            ));
                        }
                    }

                    // Record stationary post-step scan & telemetry; fuse into belief grid only
                    // when rest and (if prior map exists) scan alignment are verified.
                    let can_fuse = done.settled_at_rest && (!align_required || align_accepted);
                    self.integrate_map = can_fuse;
                    self.ensure_session_meta(mount);
                    self.sync_session_controls(mount);
                    self.last_stream_mono_ms += 100;
                    if let Some(tel) = done.tail_tel {
                        self.telemetry = Some(tel);
                        self.session_events
                            .push(SessionEvent::Telemetry(SessionTelemetry {
                                mono_ms: self.last_stream_mono_ms,
                                v_volts: tel.v_volts,
                                pan_deg: tel.pan_deg,
                                tilt_deg: tel.tilt_deg,
                                odl_cm: tel.odl_cm,
                                odr_cm: tel.odr_cm,
                                l_mps: tel.l_mps,
                                r_mps: tel.r_mps,
                                gz_raw: tel.gz_raw,
                                raw_esp32: None,
                            }));
                    }
                    if let Some(raw) = done.post_raw {
                        self.scans_received += 1;
                        self.session_events.push(SessionRecord::scan_event(
                            self.scans_received,
                            self.last_stream_mono_ms,
                            0,
                            &raw,
                        ));
                    }
                    if can_fuse {
                        let last_scan =
                            self.grid
                                .integrate_scan(self.pose, mount, &self.last_samples);
                        self.frontiers = self.grid.frontiers();
                        if self.trail.last().is_none_or(|p| {
                            (p.x_m - self.pose.x_m).hypot(p.y_m - self.pose.y_m) > 0.02
                                || bearing_deg(self.pose.heading_deg, p.heading_deg).abs() > 2.0
                        }) {
                            self.trail.push(self.pose);
                        }
                        if self.series.len() >= 600 {
                            self.series.remove(0);
                        }
                        self.series.push(StepMetrics {
                            scan_seq: self.scans_received,
                            time_s: self.last_stream_mono_ms as f64 / 1000.0,
                            counts: self.grid.counts(),
                            frontiers: self.frontiers.len(),
                            cleared_obstacles: self.grid.cleared_obstacle_count(),
                            last_scan,
                        });
                    }
                }

                let mut should_reconnect = reconnect;
                if in_tour {
                    match can_continue_auto_step(
                        &done.stop_reason,
                        done.settled_at_rest,
                        has_post_scan,
                        align_required,
                        align_accepted,
                    ) {
                        Ok(()) => {
                            self.auto_steps_remaining = self.auto_steps_remaining.saturating_sub(1);
                            if self.auto_steps_remaining > 0 {
                                self.auto_step_cooldown_until =
                                    Some(Instant::now() + Duration::from_millis(650));
                                notice.push_str(&format!(
                                    " · Auto-Step ({} left)",
                                    self.auto_steps_remaining
                                ));
                                should_reconnect = false;
                            } else {
                                notice.push_str(" · Auto-Step tour complete");
                                should_reconnect =
                                    std::mem::take(&mut self.auto_step_reconnect_at_end);
                            }
                        }
                        Err(halt_reason) => {
                            self.auto_steps_remaining = 0;
                            self.auto_step_cooldown_until = None;
                            notice.push_str(&format!(" · Auto-Step halted ({halt_reason})"));
                            should_reconnect = std::mem::take(&mut self.auto_step_reconnect_at_end);
                        }
                    }
                }
                self.status = if self.auto_steps_remaining > 0 {
                    LiveStatus::Streaming(format!(
                        "Auto-Step pause ({} left)",
                        self.auto_steps_remaining
                    ))
                } else {
                    LiveStatus::Disconnected
                };
                self.saved_notice = Some(notice);
                if should_reconnect {
                    self.connect();
                }
            }
            Err(err) => {
                let mut should_reconnect = reconnect;
                if in_tour {
                    self.auto_steps_remaining = 0;
                    self.auto_step_cooldown_until = None;
                    should_reconnect = std::mem::take(&mut self.auto_step_reconnect_at_end);
                }
                self.status = LiveStatus::Error(format!("step failed: {err}"));
                self.saved_notice = Some(format!("Step `{}` error: {err}", msg.move_spec));
                if should_reconnect {
                    self.connect();
                }
            }
        }
    }
}

impl Default for LiveRoverState {
    fn default() -> Self {
        Self::new(3.5, DEFAULT_CELL_M, None)
    }
}

fn process_ndjson_line(line: &str, tx: &Sender<WorkerMsg>) {
    let trimmed = line.trim();
    if trimmed.is_empty() {
        return;
    }
    let Ok(event) = serde_json::from_str::<StreamEvent>(trimmed) else {
        return;
    };
    match event {
        StreamEvent::Hello { source, .. } => {
            let _ = tx.send(WorkerMsg::Status(LiveStatus::Streaming(source)));
        }
        // A failed servo read supplies no fresh pose or wheel data.
        StreamEvent::ServoError { .. } => {}
        StreamEvent::Scan {
            seq,
            mono_ms,
            crc_errors,
            raw_hex,
        } => {
            if let Some(raw) = hex_decode(&raw_hex) {
                let rec = ld19::decode(&raw);
                let samples: Vec<Sample> = rec.frames.into_iter().flat_map(|f| f.samples).collect();
                if !samples.is_empty() {
                    let _ = tx.send(WorkerMsg::Scan {
                        seq,
                        mono_ms,
                        crc_errors,
                        raw,
                        samples,
                    });
                }
            }
        }
        StreamEvent::Power {
            mono_ms,
            state,
            level,
            v_volts,
            ema_v,
            dv_dt_v_per_min,
            recent_event,
        } => {
            let _ = tx.send(WorkerMsg::Power(LivePowerStatus {
                mono_ms,
                state,
                level,
                v_volts,
                ema_v,
                dv_dt_v_per_min,
                recent_event,
            }));
        }
        StreamEvent::Telemetry {
            mono_ms,
            v_volts,
            pan_deg,
            tilt_deg,
            odl_cm,
            odr_cm,
            l_mps,
            r_mps,
            gz_raw,
            raw_esp32,
        } => {
            let _ = tx.send(WorkerMsg::Telemetry {
                tel: LiveTelemetry {
                    mono_ms,
                    v_volts,
                    pan_deg,
                    tilt_deg,
                    odl_cm,
                    odr_cm,
                    l_mps,
                    r_mps,
                    gz_raw,
                },
                raw_esp32,
            });
        }
    }
}

fn run_tcp_worker(addr_str: &str, stop: &AtomicBool, tx: &Sender<WorkerMsg>) {
    let sock_addr = match addr_str.to_socket_addrs().ok().and_then(|mut a| a.next()) {
        Some(a) => a,
        None => {
            let _ = tx.send(WorkerMsg::Status(LiveStatus::Error(format!(
                "cannot resolve {addr_str}"
            ))));
            return;
        }
    };
    let stream = match TcpStream::connect_timeout(&sock_addr, Duration::from_secs(3)) {
        Ok(s) => s,
        Err(e) => {
            let _ = tx.send(WorkerMsg::Status(LiveStatus::Error(format!(
                "connect {addr_str}: {e}"
            ))));
            return;
        }
    };
    let _ = stream.set_read_timeout(Some(Duration::from_millis(200)));
    let mut reader = BufReader::new(stream);
    let mut line = String::new();
    while !stop.load(Ordering::Relaxed) {
        line.clear();
        match reader.read_line(&mut line) {
            Ok(0) => {
                let _ = tx.send(WorkerMsg::Status(LiveStatus::Disconnected));
                return;
            }
            Ok(_) => process_ndjson_line(&line, tx),
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) => {}
            Err(e) => {
                let _ = tx.send(WorkerMsg::Status(LiveStatus::Error(format!(
                    "stream read error: {e}"
                ))));
                return;
            }
        }
    }
}

fn run_ssh_worker(
    host: &str,
    stop: &AtomicBool,
    tx: &Sender<WorkerMsg>,
    child_slot: &Arc<std::sync::Mutex<Option<Child>>>,
) {
    if host.is_empty() || host.starts_with('-') {
        let _ = tx.send(WorkerMsg::Status(LiveStatus::Error(
            "invalid SSH host".into(),
        )));
        return;
    }
    for attempt in 0..2 {
        let mut child = match Command::new("ssh")
            .args([
                "-o",
                "BatchMode=yes",
                "-o",
                "ConnectTimeout=5",
                "-T",
                host,
                ".local/bin/moused --stdio --attach-or-run 127.0.0.1:7420 --pause-service rasprover.service",
            ])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
        {
            Ok(c) => c,
            Err(e) => {
                let _ = tx.send(WorkerMsg::Status(LiveStatus::Error(format!(
                    "cannot spawn ssh: {e}"
                ))));
                return;
            }
        };
        let Some(stdout) = child.stdout.take() else {
            let _ = tx.send(WorkerMsg::Status(LiveStatus::Error(
                "missing ssh stdout".into(),
            )));
            return;
        };
        let stderr_handle = child.stderr.take().map(|stderr| {
            thread::spawn(move || {
                let mut text = String::new();
                let mut reader = BufReader::new(stderr);
                let _ = std::io::Read::read_to_string(&mut reader, &mut text);
                text
            })
        });
        if let Ok(mut guard) = child_slot.lock() {
            *guard = Some(child);
        }

        let mut reader = BufReader::new(stdout);
        let mut line = String::new();
        let mut got_output = false;
        while !stop.load(Ordering::Relaxed) {
            line.clear();
            match reader.read_line(&mut line) {
                Ok(0) => {
                    if stop.load(Ordering::Relaxed) {
                        return;
                    }
                    let stderr_text = stderr_handle
                        .and_then(|h| h.join().ok())
                        .unwrap_or_default();
                    let detail = stderr_text
                        .lines()
                        .rev()
                        .map(str::trim)
                        .find(|l| !l.is_empty())
                        .unwrap_or(
                            "remote moused stream closed (is ~/.local/bin/moused installed?)",
                        );
                    // Retry once on transient mDNS `.local` name-resolution hiccups before failing.
                    if attempt == 0
                        && !got_output
                        && detail.contains("Temporary failure in name resolution")
                    {
                        thread::sleep(Duration::from_millis(450));
                        break;
                    }
                    let _ = tx.send(WorkerMsg::Status(LiveStatus::Error(detail.to_owned())));
                    return;
                }
                Ok(_) => {
                    got_output = true;
                    process_ndjson_line(&line, tx);
                }
                Err(e) => {
                    if !stop.load(Ordering::Relaxed) {
                        let _ = tx.send(WorkerMsg::Status(LiveStatus::Error(format!(
                            "ssh stream error: {e}"
                        ))));
                    }
                    return;
                }
            }
        }
        if stop.load(Ordering::Relaxed) {
            return;
        }
    }
}

fn run_ssh_step_worker(
    host: &str,
    move_spec: &str,
    release: &AtomicBool,
    child_slot: &Arc<std::sync::Mutex<Option<Child>>>,
) -> Result<CompletedStep, String> {
    use std::io::Write as _;

    // Allow remote moused to exit cleanly and resume rasprover.service before taking the UART.
    thread::sleep(Duration::from_millis(220));

    let remote_cmd = format!(
        "python3 ~/.local/bin/step_guard.py --live --worker ~/.local/bin/mouse-motion --move {move_spec} --enable-motors"
    );
    let mut child = Command::new("ssh")
        .args([
            "-o",
            "BatchMode=yes",
            "-o",
            "ConnectTimeout=5",
            "-T",
            host,
            &remote_cmd,
        ])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| format!("cannot spawn ssh: {e}"))?;

    let mut stdin = child
        .stdin
        .take()
        .ok_or_else(|| "missing ssh stdin".to_owned())?;
    let stdout = child
        .stdout
        .take()
        .ok_or_else(|| "missing ssh stdout".to_owned())?;
    let stderr = child
        .stderr
        .take()
        .ok_or_else(|| "missing ssh stderr".to_owned())?;

    if let Ok(mut guard) = child_slot.lock() {
        *guard = Some(child);
    }

    let stderr_handle = thread::spawn(move || {
        let mut text = String::new();
        let mut reader = BufReader::new(stderr);
        let _ = std::io::Read::read_to_string(&mut reader, &mut text);
        text
    });

    let mut reader = BufReader::new(stdout);
    let mut line = String::new();
    let mut sent_release = false;
    loop {
        line.clear();
        match reader.read_line(&mut line) {
            Ok(0) => break,
            Ok(_) => {
                let trimmed = line.trim();
                if trimmed.is_empty() {
                    continue;
                }
                let Ok(v) = serde_json::from_str::<serde_json::Value>(trimmed) else {
                    continue;
                };
                if v.get("action").and_then(|a| a.as_str()) == Some("stop") {
                    break;
                }
                if let Some(prompt) = v.get("prompt").and_then(|p| p.as_str()) {
                    let reply = if release.load(Ordering::Relaxed) {
                        sent_release = true;
                        serde_json::json!({"op": "release"})
                    } else {
                        serde_json::json!({"op": prompt, "ticket": v["ticket"]})
                    };
                    if writeln!(stdin, "{reply}").is_err() || stdin.flush().is_err() {
                        break;
                    }
                    if sent_release {
                        break;
                    }
                }
            }
            Err(_) => break,
        }
    }
    drop(stdin);

    let status = if let Ok(mut guard) = child_slot.lock()
        && let Some(mut child) = guard.take()
    {
        child.wait().ok()
    } else {
        None
    };
    let stderr_text = stderr_handle.join().unwrap_or_default();

    let (report_line, report) = stderr_text
        .lines()
        .rev()
        .find_map(|l| {
            let trimmed = l.trim();
            let v = serde_json::from_str::<serde_json::Value>(trimmed).ok()?;
            v.get("stop_reason")
                .is_some()
                .then(|| (trimmed.to_owned(), v))
        })
        .ok_or_else(|| {
            let tail = stderr_text
                .lines()
                .rev()
                .find(|l| !l.trim().is_empty())
                .unwrap_or("step_guard exited without report");
            format!("{tail} (status {status:?})")
        })?;

    let stop_reason = report["stop_reason"]
        .as_str()
        .unwrap_or("unknown")
        .to_owned();
    let tail_arr = report["settle_tail"]
        .as_array()
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    let tail_quiet = verify_settle_tail_quiet(tail_arr);
    let settled_at_rest = report["settled_at_rest"]
        .as_bool()
        .map_or(tail_quiet, |flag| flag && tail_quiet);
    let drive_writes = report["drive_writes"].as_u64().unwrap_or(0) as usize;
    let post_raw = report["post_scan_hex"].as_str().and_then(hex_decode);
    let post_samples = post_raw
        .as_deref()
        .map(|raw| {
            ld19::decode(raw)
                .frames
                .into_iter()
                .flat_map(|f| f.samples)
                .collect()
        })
        .unwrap_or_default();
    let tail_tel = tail_arr.last().and_then(|last| {
        let raw_v = last.get("v")?.as_f64()?;
        Some(LiveTelemetry {
            mono_ms: 0,
            v_volts: if raw_v > 40.0 { raw_v / 100.0 } else { raw_v },
            pan_deg: None,
            tilt_deg: None,
            odl_cm: last.get("odl")?.as_f64()?,
            odr_cm: last.get("odr")?.as_f64()?,
            l_mps: last.get("L")?.as_f64()?,
            r_mps: last.get("R")?.as_f64()?,
            gz_raw: last.get("gz")?.as_i64()?,
        })
    });

    Ok(CompletedStep {
        stop_reason,
        settled_at_rest,
        drive_writes,
        post_raw,
        post_samples,
        tail_tel,
        report_json: report_line,
    })
}
