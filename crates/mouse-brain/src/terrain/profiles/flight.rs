//! Bounded memory only. The caller owns persistence, rotation and privacy.
//! No sampling thread, device open, client subscription or filesystem writes.
use super::{Detector, Models, Profile, Status};
use serde::Serialize;
use std::collections::VecDeque;

const BEFORE: u64 = 30_000;
const AFTER: u64 = 60_000;
const HISTORY: usize = 1024;
const MAX_PACKETS: usize = 3072;

#[derive(Clone, Debug, Serialize)]
pub struct Record {
    pub mono_ms: u64,
    pub raw_esp32: Option<String>,
    pub status: Status,
}

#[derive(Debug, Serialize)]
pub struct Change {
    pub confirmed_ms: u64,
    pub previous: Option<Profile>,
    pub previous_seen_ms: Option<u64>,
    pub current: Profile,
}

#[derive(Debug, Serialize)]
pub struct Clip {
    pub schema: &'static str,
    pub changes: Vec<Change>,
    pub records: Vec<Record>,
    /// Post-trigger time coverage was interrupted or ended early.
    pub truncated: bool,
    /// Less than 30 seconds available or a receipt gap in the lead-in.
    pub history_limited: bool,
}

/// Use a separate instance per host stream. A second confirmation in the
/// same post-trigger interval is marked on that clip, without extending it.
pub struct FlightRecorder {
    detector: Detector,
    history: VecDeque<Record>,
    last_history_loss: Option<u64>,
    last_match: Option<(Profile, u64)>,
    pending: Option<Clip>,
    post_gap: bool,
}

impl FlightRecorder {
    /// Bound the raw body before copying it into an asynchronous queue.
    pub const MAX_PACKET_BYTES: usize = 2048;

    pub fn new(models: Models) -> Self {
        Self {
            detector: Detector::new(models),
            history: VecDeque::new(),
            last_history_loss: None,
            last_match: None,
            pending: None,
            post_gap: false,
        }
    }

    /// True while collecting the post-trigger portion of a clip.
    pub fn is_pending(&self) -> bool {
        self.pending.is_some()
    }

    /// End the current input stream. Include a partial clip if triggered.
    pub fn finish(self) -> Option<Clip> {
        self.pending
    }

    pub fn observe(&mut self, ms: u64, raw: Option<&str>) -> Option<Clip> {
        let mut ready = None;
        if self.history.back().is_some_and(|p| ms < p.mono_ms) {
            ready = self.pending.take();
            *self = Self::new(self.detector.models);
        }
        let raw = raw.filter(|s| s.len() <= Self::MAX_PACKET_BYTES);
        if raw.is_none() || self.history.back().is_some_and(|p| ms - p.mono_ms > 150) {
            self.last_history_loss = Some(ms);
            self.post_gap = true;
        }
        let status = self.detector.observe(ms, raw);
        let start = ms.saturating_sub(BEFORE);
        while self.history.front().is_some_and(|v| v.mono_ms < start) {
            self.history.pop_front();
        }
        let record = Record {
            mono_ms: ms,
            raw_esp32: raw.map(str::to_owned),
            status,
        };
        if let Some(clip) = &mut self.pending
            && ms - clip.changes[0].confirmed_ms > AFTER
        {
            clip.truncated = self.post_gap;
            ready = self.pending.take();
        }
        if let Some(current) = status.profile {
            let previous = self.last_match.replace((current, ms));
            if previous.map_or(current == Profile::Outside, |(p, _)| p != current) {
                if self.pending.is_none() {
                    self.post_gap = false;
                }
                let clip = self.pending.get_or_insert_with(|| Clip {
                    schema: "mouse.imu.flight.v1",
                    changes: vec![],
                    records: self.history.iter().cloned().collect(),
                    history_limited: self.last_history_loss.is_some_and(|t| t >= start)
                        || self
                            .history
                            .front()
                            .is_none_or(|r| ms - r.mono_ms < BEFORE - 150),
                    truncated: true,
                });
                clip.changes.push(Change {
                    confirmed_ms: ms,
                    previous: previous.map(|v| v.0),
                    previous_seen_ms: previous.map(|v| v.1),
                    current,
                });
            }
        }
        if let Some(clip) = &mut self.pending {
            clip.records.push(record.clone());
            let ended = ms - clip.changes[0].confirmed_ms >= AFTER;
            if ended || clip.records.len() >= MAX_PACKETS {
                clip.truncated = !ended || self.post_gap;
                ready = self.pending.take();
            }
        }
        if self.history.len() == HISTORY {
            self.last_history_loss = self.history.pop_front().map(|r| r.mono_ms);
        }
        self.history.push_back(record);
        ready
    }
}
