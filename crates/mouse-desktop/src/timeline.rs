//! Checkpointed 10 Hz scan timeline and cumulative belief time-series metrics.

use std::fs;
use std::path::Path;

pub use mouse_sim::runtime::StepMetrics;
use mouse_sim::{
    comparison, ld19,
    occupancy::{IntegrateStats, Mount, OccupancyGrid, Pose},
    patrol::{SCAN_DT_S, ScanFrame, simulated_patrol},
};
use moused::session::{SessionRecord, SessionTelemetry};

const CHECKPOINT_STRIDE: usize = 16;

#[derive(Clone, Debug)]
pub struct RecordingInput {
    pub label: String,
    pub path: String,
    pub pose: Pose,
}

#[derive(Clone, Debug)]
struct FrameControl {
    mount: Mount,
    integrate_map: bool,
    clear_before: bool,
    crc_errors: u64,
    telemetry: Option<SessionTelemetry>,
}

pub struct TimelinePlayer {
    frames: Vec<ScanFrame>,
    controls: Option<Vec<FrameControl>>,
    use_recorded_mounts: bool,
    phases: Vec<(usize, String)>,
    extent_m: f64,
    cell_m: f64,
    grid: OccupancyGrid,
    applied_count: usize,
    checkpoints: Vec<(usize, OccupancyGrid)>,
    series: Vec<StepMetrics>,
    frontiers_cache: Vec<(usize, usize)>,
}

impl TimelinePlayer {
    pub fn simulated(
        physical_mount: &Mount,
        estimated_mount: &Mount,
        extent_m: f64,
        cell_m: f64,
    ) -> Self {
        let frames = simulated_patrol(physical_mount);
        Self::from_frames(frames, estimated_mount, extent_m, cell_m)
    }

    pub fn from_recordings(
        inputs: &[RecordingInput],
        mount: &Mount,
        extent_m: f64,
        cell_m: f64,
    ) -> Result<Self, String> {
        let mut frames = Vec::new();
        for (idx, item) in inputs.iter().enumerate() {
            let bytes =
                fs::read(&item.path).map_err(|e| format!("cannot read {}: {e}", item.path))?;
            let decoded = ld19::decode(&bytes);
            let scans = comparison::revolutions(&decoded);
            if scans.is_empty() {
                return Err(format!(
                    "{} contains no complete LiDAR rotations",
                    item.path
                ));
            }
            let phase = if item.label.is_empty() {
                default_label(idx + 1, &item.path)
            } else {
                format!("{} · {}", idx + 1, item.label)
            };
            for samples in scans {
                let time_s = frames.len() as f64 * SCAN_DT_S;
                frames.push(ScanFrame {
                    time_s,
                    phase: phase.clone(),
                    pose: item.pose,
                    samples,
                    world_segments: Vec::new(),
                });
            }
        }
        Ok(Self::from_frames(frames, mount, extent_m, cell_m))
    }

    /// Build a timeline from a first-class `.ndjson` session recording, honoring
    /// recorded pose changes, calibration history, map-integration pauses, map clears,
    /// and ESP32 telemetry timing.
    pub fn from_session(session: &SessionRecord) -> Result<Self, String> {
        let (meta, decoded) = session.decode_frames()?;
        if decoded.is_empty() {
            return Err("session recording contains no LiDAR scans".into());
        }
        let mut frames = Vec::with_capacity(decoded.len());
        let mut controls = Vec::with_capacity(decoded.len());
        for sf in decoded {
            frames.push(ScanFrame {
                time_s: sf.time_s,
                phase: sf.phase,
                pose: sf.pose,
                samples: sf.samples,
                world_segments: Vec::new(),
            });
            controls.push(FrameControl {
                mount: sf.mount,
                integrate_map: sf.integrate_map,
                clear_before: sf.clear_before,
                crc_errors: sf.crc_errors,
                telemetry: sf.telemetry,
            });
        }
        let mut player = Self {
            frames,
            controls: Some(controls),
            use_recorded_mounts: true,
            phases: Vec::new(),
            extent_m: meta.extent_m,
            cell_m: meta.cell_m,
            grid: OccupancyGrid::centered(meta.extent_m, meta.cell_m),
            applied_count: 0,
            checkpoints: Vec::new(),
            series: Vec::new(),
            frontiers_cache: Vec::new(),
        };
        let target = player.frames.len();
        player.rebuild_inner(&meta.mount, target);
        Ok(player)
    }

    pub fn from_frames(frames: Vec<ScanFrame>, mount: &Mount, extent_m: f64, cell_m: f64) -> Self {
        let mut player = Self {
            frames,
            controls: None,
            use_recorded_mounts: false,
            phases: Vec::new(),
            extent_m,
            cell_m,
            grid: OccupancyGrid::centered(extent_m, cell_m),
            applied_count: 0,
            checkpoints: Vec::new(),
            series: Vec::new(),
            frontiers_cache: Vec::new(),
        };
        player.rebuild_inner(mount, 1);
        player
    }

    fn apply_frame(
        grid: &mut OccupancyGrid,
        frame: &ScanFrame,
        ctrl: Option<&FrameControl>,
        use_recorded_mounts: bool,
        fallback_mount: &Mount,
    ) -> IntegrateStats {
        if let Some(c) = ctrl {
            if c.clear_before {
                grid.reset();
            }
            if !c.integrate_map {
                return IntegrateStats::default();
            }
            let active_mount = if use_recorded_mounts {
                &c.mount
            } else {
                fallback_mount
            };
            grid.integrate_scan(frame.pose, active_mount, &frame.samples)
        } else {
            grid.integrate_scan(frame.pose, fallback_mount, &frame.samples)
        }
    }

    /// Recompute checkpoints and full time-series metrics after an explicit user calibration change.
    pub fn rebuild(&mut self, mount: &Mount, target_count: usize) {
        self.use_recorded_mounts = false;
        self.rebuild_inner(mount, target_count);
    }

    fn rebuild_inner(&mut self, mount: &Mount, target_count: usize) {
        self.phases.clear();
        for (i, frame) in self.frames.iter().enumerate() {
            if self.phases.last().is_none_or(|(_, p)| p != &frame.phase) {
                self.phases.push((i + 1, frame.phase.clone()));
            }
        }

        let mut scratch = OccupancyGrid::centered(self.extent_m, self.cell_m);
        self.checkpoints.clear();
        self.checkpoints.push((0, scratch.clone()));
        self.series.clear();

        for (idx, frame) in self.frames.iter().enumerate() {
            let ctrl = self.controls.as_ref().and_then(|v| v.get(idx));
            let last_scan =
                Self::apply_frame(&mut scratch, frame, ctrl, self.use_recorded_mounts, mount);
            let step_count = idx + 1;
            let frontiers = scratch.frontiers().len();
            self.series.push(StepMetrics {
                scan_seq: step_count as u64,
                time_s: frame.time_s,
                counts: scratch.counts(),
                frontiers,
                cleared_obstacles: scratch.cleared_obstacle_count(),
                last_scan,
            });
            if step_count % CHECKPOINT_STRIDE == 0 {
                self.checkpoints.push((step_count, scratch.clone()));
            }
        }

        self.applied_count = usize::MAX;
        let clamped = target_count.clamp(1, self.frames.len().max(1));
        self.seek(clamped, mount);
    }

    /// Seek to 1-based scan count `target_count` (`1..=len`), using nearest checkpoint.
    pub fn seek(&mut self, target_count: usize, mount: &Mount) {
        if self.frames.is_empty() {
            self.grid.reset();
            self.applied_count = 0;
            self.frontiers_cache.clear();
            return;
        }
        let target = target_count.clamp(1, self.frames.len());
        if target == self.applied_count {
            return;
        }
        let start_idx =
            if target > self.applied_count && target - self.applied_count <= CHECKPOINT_STRIDE {
                self.applied_count
            } else {
                let (base_count, snapshot) = self
                    .checkpoints
                    .iter()
                    .rev()
                    .find(|(count, _)| *count <= target)
                    .expect("checkpoint 0 always exists");
                self.grid = snapshot.clone();
                *base_count
            };
        for idx in start_idx..target {
            let frame = &self.frames[idx];
            let ctrl = self.controls.as_ref().and_then(|v| v.get(idx));
            Self::apply_frame(&mut self.grid, frame, ctrl, self.use_recorded_mounts, mount);
        }
        self.applied_count = target;
        self.frontiers_cache = self.grid.frontiers();
    }

    pub fn len(&self) -> usize {
        self.frames.len()
    }

    pub fn is_empty(&self) -> bool {
        self.frames.is_empty()
    }

    pub fn current_step(&self) -> usize {
        self.applied_count
    }

    pub fn frames(&self) -> &[ScanFrame] {
        &self.frames
    }

    pub fn current_frame(&self) -> Option<&ScanFrame> {
        self.applied_count
            .checked_sub(1)
            .and_then(|i| self.frames.get(i))
    }

    fn current_control(&self) -> Option<&FrameControl> {
        self.applied_count
            .checked_sub(1)
            .and_then(|i| self.controls.as_ref().and_then(|v| v.get(i)))
    }

    /// Active mount calibration for the current frame (honoring recorded session calibration
    /// history unless the user explicitly overrode calibration in the inspector).
    pub fn current_mount<'a>(&'a self, fallback: &'a Mount) -> &'a Mount {
        if self.use_recorded_mounts
            && let Some(ctrl) = self.current_control()
        {
            return &ctrl.mount;
        }
        fallback
    }

    pub fn current_integrated(&self) -> bool {
        self.current_control().is_none_or(|c| c.integrate_map)
    }

    pub fn current_telemetry(&self) -> Option<&SessionTelemetry> {
        self.current_control().and_then(|c| c.telemetry.as_ref())
    }

    pub fn current_crc_errors(&self) -> u64 {
        self.current_control().map_or(0, |c| c.crc_errors)
    }

    pub fn phases(&self) -> &[(usize, String)] {
        &self.phases
    }

    pub fn grid(&self) -> &OccupancyGrid {
        &self.grid
    }

    pub fn frontiers(&self) -> &[(usize, usize)] {
        &self.frontiers_cache
    }

    pub fn series(&self) -> &[StepMetrics] {
        &self.series
    }

    pub fn current_metrics(&self) -> StepMetrics {
        self.applied_count
            .checked_sub(1)
            .and_then(|i| self.series.get(i).copied())
            .unwrap_or_default()
    }
}

fn default_label(index: usize, path: &str) -> String {
    let p = Path::new(path);
    let raw = p
        .parent()
        .and_then(|d| d.file_name())
        .or_else(|| p.file_stem())
        .and_then(|s| s.to_str())
        .unwrap_or("capture");
    let short = raw.split("-202").next().unwrap_or(raw);
    format!("{index} · {short}")
}
