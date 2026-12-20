//! Checkpointed 10 Hz scan timeline and cumulative belief time-series metrics.

use std::fs;
use std::path::Path;

use mouse_sim::{
    comparison, ld19,
    occupancy::{CellCounts, IntegrateStats, Mount, OccupancyGrid, Pose},
    patrol::{SCAN_DT_S, ScanFrame, simulated_patrol},
};

const CHECKPOINT_STRIDE: usize = 16;

#[derive(Clone, Debug)]
pub struct RecordingInput {
    pub label: String,
    pub path: String,
    pub pose: Pose,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct StepMetrics {
    pub time_s: f64,
    pub counts: CellCounts,
    pub frontiers: usize,
    pub cleared_obstacles: usize,
    pub last_scan: IntegrateStats,
}

pub struct TimelinePlayer {
    frames: Vec<ScanFrame>,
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

    pub fn from_frames(frames: Vec<ScanFrame>, mount: &Mount, extent_m: f64, cell_m: f64) -> Self {
        let mut player = Self {
            frames,
            phases: Vec::new(),
            extent_m,
            cell_m,
            grid: OccupancyGrid::centered(extent_m, cell_m),
            applied_count: 0,
            checkpoints: Vec::new(),
            series: Vec::new(),
            frontiers_cache: Vec::new(),
        };
        player.rebuild(mount, 1);
        player
    }

    /// Recompute checkpoints and full time-series metrics after a mount calibration change.
    pub fn rebuild(&mut self, mount: &Mount, target_count: usize) {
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
            let last_scan = scratch.integrate_scan(frame.pose, mount, &frame.samples);
            let step_count = idx + 1;
            let frontiers = scratch.frontiers().len();
            self.series.push(StepMetrics {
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
        if target > self.applied_count && target - self.applied_count <= CHECKPOINT_STRIDE {
            for frame in &self.frames[self.applied_count..target] {
                self.grid.integrate_scan(frame.pose, mount, &frame.samples);
            }
        } else {
            let (base_count, snapshot) = self
                .checkpoints
                .iter()
                .rev()
                .find(|(count, _)| *count <= target)
                .expect("checkpoint 0 always exists");
            self.grid = snapshot.clone();
            for frame in &self.frames[*base_count..target] {
                self.grid.integrate_scan(frame.pose, mount, &frame.samples);
            }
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
