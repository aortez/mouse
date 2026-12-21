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
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use mouse_sim::{
    ld19::{self, Sample},
    occupancy::{DEFAULT_CELL_M, Mount, OccupancyGrid, Pose},
    scan_match::{ScanMatchResult, SearchWindow, match_scan_to_grid},
};
use moused::{
    StreamEvent, hex_decode,
    session::{SESSION_VERSION, SessionEvent, SessionRecord, SessionTelemetry},
};

use crate::timeline::StepMetrics;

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
    pub saved_notice: Option<String>,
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
            saved_notice: None,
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
        }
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

    /// Drain any newly arrived scans/telemetry from the background stream thread.
    /// Returns `true` if at least one event updated UI state.
    pub fn poll(&mut self, mount: &Mount) -> bool {
        self.sync_session_controls(mount);
        let mut pending = Vec::new();
        if let Some(worker) = &self.worker {
            while let Ok(msg) = worker.rx.try_recv() {
                pending.push(msg);
            }
        }
        let updated = !pending.is_empty();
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
        updated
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
    let mut child = match Command::new("ssh")
        .args([
            "-o",
            "BatchMode=yes",
            "-o",
            "ConnectTimeout=5",
            "-T",
            host,
            ".local/bin/moused --stdio --pause-service rasprover.service",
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
    if let Ok(mut guard) = child_slot.lock() {
        *guard = Some(child);
    }

    let mut reader = BufReader::new(stdout);
    let mut line = String::new();
    while !stop.load(Ordering::Relaxed) {
        line.clear();
        match reader.read_line(&mut line) {
            Ok(0) => {
                if !stop.load(Ordering::Relaxed) {
                    let _ = tx.send(WorkerMsg::Status(LiveStatus::Error(
                        "remote moused stream closed (is ~/.local/bin/moused installed?)".into(),
                    )));
                }
                return;
            }
            Ok(_) => process_ndjson_line(&line, tx),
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
}
