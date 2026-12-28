//! A caller-owned, read-only observer for short offline runs. Feed delivery
//! snapshots in order. Re-reading a cursor cannot cast a second vote.
use super::{Alignment, BURST, MAX_AGE_MS, MAX_DEPTH_GAP_MS, Terrain, Tilt, burst};
use crate::{
    Cursor, Error, LIDAR, POSE, Pose, Scan, Snapshot, Source,
    sensors::{DepthFrame, FRONT_DEPTH},
};
use mouse_sim::{
    landmarks::{MapPose, Point},
    spatial_memory::{self, Evidence, Memory, REVISIT_MS, State, Window},
};
use serde::Serialize;

#[derive(Debug, Clone, Copy, Serialize)]
pub struct Accepted {
    pub cursor: u64,
    pub first_seq: u64,
    pub last_seq: u64,
    pub first_ms: u64,
    pub last_ms: u64,
    pub pose: Pose,
    pub pose_cursor: u64,
    pub tilt: Tilt,
}

#[derive(Debug, Serialize)]
pub struct Obstacle {
    pub id: usize,
    pub state: State,
    pub evidence: Evidence,
    /// Millimetres right, forward, up from the map origin.
    pub center_mm: [f64; 3],
    /// Estimated horizontal radius (mm) from observed footprint bounds.
    pub radius_mm: f64,
    /// Millimetres right, forward from the current turn centre.
    pub body_mm: [f64; 2],
    pub last_seen_ms: u64,
    pub age_ms: u64,
    pub hits: usize,
    pub last_hit_support: f64,
    pub support_truncated: bool,
    pub beyond_windows: usize,
}

#[derive(Debug, Serialize)]
pub struct Report {
    pub schema: &'static str,
    pub source: Source,
    pub cursor: u64,
    pub map_epoch: u64,
    pub decision_ms: u64,
    pub pose: Pose,
    /// Last accepted disjoint burst. Inspect its timestamp on later reads.
    pub window: Option<Accepted>,
    /// Set when the input failed a gate. Retained tracks are historical.
    pub unavailable: Option<String>,
    pub tracks: Vec<Obstacle>,
}

pub struct Tracker {
    alignment: Alignment,
    cursor: Cursor,
    epoch: u64,
    memory: Memory,
    window: Option<Accepted>,
    unavailable: Option<String>,
}

impl Tracker {
    /// Simulation-only comparison at an accepted decision. Scoring is
    /// read-only, and a suggestion is never an observation or a motion goal.
    pub fn recheck_views(
        &self,
        point: &Snapshot,
        id: usize,
        candidates: &[MapPose],
    ) -> Result<spatial_memory::recheck::Search, Error> {
        if point.source() != Source::Simulation
            || point.cursor() != self.cursor
            || point.map_epoch() != self.epoch
            || !point.stationary()
            || self.unavailable.is_some()
            || self.window.is_none_or(|w| w.cursor != self.cursor.index())
        {
            return Err(Error::Invalid(
                "expected the latest parked simulation window",
            ));
        }
        point.fresh::<DepthFrame>(FRONT_DEPTH, MAX_AGE_MS)?;
        spatial_memory::recheck::search(&self.memory, id, point.pose().into(), candidates)
            .map_err(Error::Invalid)
    }

    pub fn new(point: &Snapshot, alignment: Alignment) -> Self {
        Self {
            alignment,
            cursor: Cursor {
                index: 0,
                ..point.cursor()
            },
            epoch: point.map_epoch(),
            memory: Memory::default(),
            window: None,
            unavailable: Some("no parked window yet".into()),
        }
    }

    /// Supply every delivered event. Returns true on a newly accepted burst.
    /// An epoch change discards all coordinates and starts ID allocation over.
    pub fn advance(&mut self, point: &Snapshot) -> Result<bool, Error> {
        let cursor = point.cursor();
        if cursor.run_id() != self.cursor.run_id() {
            return Err(Error::ForeignCursor);
        }
        if cursor.index() < self.cursor.index() {
            return Err(Error::ClockReversed);
        }
        if cursor == self.cursor {
            return Ok(false);
        }
        if point.map_epoch() != self.epoch {
            *self = Self::new(point, self.alignment);
        }
        self.cursor = cursor;
        let Some(obs) = point.last_event().and_then(|e| e.observation.as_ref()) else {
            return Ok(false);
        };
        if obs.stamp.sensor != FRONT_DEPTH {
            return Ok(false);
        }
        match self.consume(point) {
            Ok(Some(window)) => {
                self.window = Some(window);
                self.unavailable = None;
                Ok(true)
            }
            Ok(None) => Ok(false),
            Err(e) => {
                self.memory.interrupt();
                self.unavailable = Some(e.to_string());
                Ok(false)
            }
        }
    }

    fn consume(&mut self, point: &Snapshot) -> Result<Option<Accepted>, Error> {
        let rows = burst(point)?;
        let (a, b) = (rows[0].stamp, rows[BURST - 1].stamp);
        let (start, end) = (a.captured_ms, b.captured_ms);
        if let Some(prev) = self.window {
            if a.seq <= prev.last_seq {
                return Ok(None);
            }
            if start <= prev.last_ms {
                return Err(Error::Invalid("overlapping parked observations"));
            }
            if a.seq - prev.last_seq != 1 || start - prev.last_ms > MAX_DEPTH_GAP_MS {
                self.memory.interrupt();
            }
        }
        let imu = Terrain {
            alignment: Some(self.alignment),
        }
        .parked_imu(point, start, end)?;
        let tilt = imu
            .tilt
            .ok_or(Error::Invalid(imu.error.unwrap_or("missing tilt")))?;
        // A default tracker pose alone does not place this observation in a
        // common frame. Require a supplied pose or primary sweep in the burst.
        let latest_scan = point.latest::<Scan>(LIDAR).ok();
        if let Some(ref r) = latest_scan {
            self.memory
                .set_scanner_offset(r.value.mount.forward_offset_m, r.value.mount.right_offset_m);
        }
        let scan = latest_scan.map(|r| (r.stamp, r.cursor));
        let correction = point.latest::<Pose>(POSE).ok().map(|r| (r.stamp, r.cursor));
        let (_, pose_cursor) = scan
            .into_iter()
            .chain(correction)
            .filter(|(s, _)| s.valid && (start..=end).contains(&s.captured_ms))
            .max_by_key(|(_, cursor)| cursor.index())
            .ok_or(Error::Invalid("no map pose in parked window"))?;
        let pose = point.pose();
        let frames: Vec<_> = rows.iter().map(|r| r.value.raw_mm).collect();
        self.memory
            .update_low(
                Window {
                    pose: pose.into(),
                    start_ms: start,
                    end_ms: end,
                    source: match point.source() {
                        Source::Simulation => spatial_memory::Source::Simulated,
                        Source::Replay | Source::Live => spatial_memory::Source::Recorded,
                    },
                    mount: rows[0].value.mount,
                    depths: &frames,
                    // Low patches are entirely below the laser plane. A ray over
                    // their tops cannot locate them or contradict their presence.
                    scans: &[],
                },
                tilt.up_body,
            )
            .map_err(Error::Invalid)?;
        Ok(Some(Accepted {
            cursor: point.cursor().index(),
            first_seq: a.seq,
            last_seq: b.seq,
            first_ms: start,
            last_ms: end,
            pose,
            pose_cursor: pose_cursor.index(),
            tilt,
        }))
    }

    /// A later decision time can age a track, never remove it. Pin the
    /// returned value if a policy needs to revisit this decision later.
    pub fn report(&self, point: &Snapshot) -> Result<Report, Error> {
        if point.cursor() != self.cursor {
            return Err(Error::Invalid("advance tracker to the requested snapshot"));
        }
        let pose = MapPose::from(point.pose());
        let now = point.decision_ms();
        let stale = point.fresh::<DepthFrame>(FRONT_DEPTH, MAX_AGE_MS).err();
        let unavailable = self
            .unavailable
            .clone()
            .or_else(|| stale.map(|e| e.to_string()));
        let tracks = self
            .memory
            .tracks()
            .iter()
            .map(|t| {
                let [x, y, _] = t.center_mm;
                let (forward, right) = pose.local(Point::new(x * 0.001, y * 0.001));
                let age_ms = now - t.last_seen_ms;
                let state = match t.state {
                    State::Retired => State::Retired,
                    _ if age_ms >= REVISIT_MS => State::Recheck,
                    State::Observed if age_ms > MAX_AGE_MS || unavailable.is_some() => {
                        State::Remembered
                    }
                    other => other,
                };
                let (min_mm, max_mm) = t.footprint.bounds_mm();
                let radius_mm = if min_mm[0].is_finite()
                    && max_mm[0].is_finite()
                    && min_mm[1].is_finite()
                    && max_mm[1].is_finite()
                {
                    (0.5 * (max_mm[0] - min_mm[0]).hypot(max_mm[1] - min_mm[1])).clamp(60.0, 250.0)
                } else {
                    80.0
                };
                Obstacle {
                    id: t.id,
                    state,
                    evidence: t.evidence,
                    center_mm: t.center_mm,
                    radius_mm,
                    body_mm: [1000. * right, 1000. * forward],
                    last_seen_ms: t.last_seen_ms,
                    age_ms,
                    hits: t.recorded_hits + t.simulated_hits,
                    last_hit_support: t.last_hit_support,
                    support_truncated: t.footprint.support_truncated,
                    beyond_windows: t.beyond_windows,
                }
            })
            .collect();
        Ok(Report {
            schema: "mouse.low_obstacles.v1",
            source: point.source(),
            cursor: self.cursor.index(),
            map_epoch: self.epoch,
            decision_ms: now,
            pose: point.pose(),
            window: self.window,
            unavailable,
            tracks,
        })
    }
}
