//! Causal, read-only observations for offline Mouse policies.
//!
//! Adapters feed a [`Run`] in delivery order. Hand consumers a [`Snapshot`]
//! or just its [`PolarObservation`] feature vector. Neither gives a caller
//! access to the simulation's room, actuators, or later events.
//!
//! ```
//! use mouse_brain::{Config, Mount, PolarV1, Pose, Run, Sample, Scan, Source};
//!
//! let mut run = Run::open(Source::Simulation, Config::default())?;
//! run.ingest(130, Scan {
//!     seq: 1, captured_ms: 100, pose: Pose::default(), mount: Mount::mouse(),
//!     samples: vec![Sample { angle_deg: 270., range_mm: 550, confidence: 220 }],
//!     integrate_map: true,
//! })?;
//! let point = run.snapshot();
//! let polar = point.observe(PolarV1 { goal_xy_m: Some((0., 1.)), max_age_ms: 50 })?;
//! assert_eq!(point.age_ms(), Some(30));
//! assert_eq!(polar.to_features().len(), 111);
//! # Ok::<(), mouse_brain::Error>(())
//! ```

mod channel;
mod history;
pub mod processing;
pub mod recording;
pub mod sensors;

pub use channel::{Observation, Payload, Reading, Stamp, Timing};
pub use processing::Processor;

use serde::{Deserialize, Serialize};
use std::any::Any;
use std::collections::VecDeque;
use std::fmt;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};

use mouse_sim::frontier::recommend_views;
pub use mouse_sim::{
    frontier::{CandidateView, ExplorePolicy},
    ld19::Sample,
    occupancy::{Mount, OccupancyGrid, Pose},
    polar::PolarObservation,
};

/// The primary scan stream is the only input to the occupancy grid.
pub const LIDAR: &str = "lidar";

/// Origin of this offline run. The caller owns the source adapter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    Simulation,
    Replay,
}

/// A square occupancy grid centered at the origin and a bounded event log.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Config {
    pub half_extent_m: f64,
    pub cell_m: f64,
    /// Number of events retained in the delivery journal and independently per sensor.
    pub history_len: usize,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            half_extent_m: 2.0,
            cell_m: mouse_sim::occupancy::DEFAULT_CELL_M,
            history_len: 32,
        }
    }
}

/// Decoded laser samples with the pose, calibration and fusion choice for
/// this sweep. Time is in the run's monotonic clock domain.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Scan {
    pub seq: u64,
    pub captured_ms: u64,
    pub pose: Pose,
    pub mount: Mount,
    pub samples: Vec<Sample>,
    pub integrate_map: bool,
}

/// The goal uses map metres (+X right, +Y forward at zero heading).
/// `None` encodes the three goal inputs as zero.
#[derive(Debug, Clone, Copy)]
pub struct PolarV1 {
    pub goal_xy_m: Option<(f64, f64)>,
    pub max_age_ms: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    Invalid(&'static str),
    ClockReversed,
    FutureCapture,
    PreviousEpoch,
    OutOfOrder { previous: u64, received: u64 },
    ForeignCursor,
    Expired,
    Unavailable,
    InvalidReading,
    TypeMismatch,
    Stale { age_ms: u64, max_age_ms: u64 },
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Invalid(reason) => f.write_str(reason),
            Self::ClockReversed => f.write_str("run clock moved backwards"),
            Self::FutureCapture => f.write_str("sample capture follows its delivery"),
            Self::PreviousEpoch => f.write_str("sample predates the last map reset"),
            Self::OutOfOrder { previous, received } => write!(
                f,
                "expected sensor sequence after {previous}, received {received}"
            ),
            Self::ForeignCursor => f.write_str("cursor belongs to another run"),
            Self::Expired => f.write_str("event cursor expired, take a fresh snapshot"),
            Self::Unavailable => f.write_str("no matching sensor data in this interval"),
            Self::InvalidReading => f.write_str("measurement flagged invalid"),
            Self::TypeMismatch => f.write_str("sensor payload type mismatch"),
            Self::Stale { age_ms, max_age_ms } => {
                write!(f, "sample age {age_ms} ms exceeds {max_age_ms} ms")
            }
        }
    }
}
impl std::error::Error for Error {}

/// A position *after* a particular event. The run ID is process-local.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Cursor {
    run_id: u64,
    index: u64,
}

impl Cursor {
    pub fn run_id(self) -> u64 {
        self.run_id
    }

    pub fn index(self) -> u64 {
        self.index
    }
}

/// One event in delivery order. An absent observation is a map reset.
/// Sequence gaps are counted within the reporting sensor only.
#[derive(Debug, Clone)]
pub struct Event {
    pub cursor: Cursor,
    pub available_ms: u64,
    pub map_epoch: u64,
    pub map_revision: u32,
    pub missing_before: u64,
    pub observation: Option<Observation>,
    /// Compatibility view of the primary laser event, sharing the same allocation.
    pub scan: Option<Arc<Scan>>,
}

/// A pinned decision point. Retaining one shares the scan and map until
/// the next integration. It remains readable after the event log rolls over.
#[derive(Debug, Clone)]
pub struct Snapshot {
    source: Source,
    cursor: Cursor,
    decision_ms: u64,
    last: Option<Arc<Event>>,
    channels: Arc<history::History>,
    grid: Arc<OccupancyGrid>,
}

impl Snapshot {
    pub fn source(&self) -> Source {
        self.source
    }

    pub fn cursor(&self) -> Cursor {
        self.cursor
    }

    pub fn decision_ms(&self) -> u64 {
        self.decision_ms
    }

    pub fn map_epoch(&self) -> u64 {
        self.last.as_ref().map_or(0, |event| event.map_epoch)
    }

    /// The integration counter within the current map epoch.
    pub fn map_revision(&self) -> u32 {
        self.grid.epoch()
    }

    pub fn grid(&self) -> &OccupancyGrid {
        &self.grid
    }

    pub fn last_event(&self) -> Option<&Event> {
        self.last.as_deref()
    }

    pub fn scan(&self) -> Option<&Scan> {
        self.latest::<Scan>(LIDAR).ok().map(|r| r.value)
    }

    pub fn age_ms(&self) -> Option<u64> {
        Some(self.decision_ms - self.scan()?.captured_ms)
    }

    /// Encode the sweep in its capture frame. Missing and masked sectors
    /// have distinct feature bits, even with a completely empty field of view.
    pub fn observe(&self, spec: PolarV1) -> Result<PolarObservation, Error> {
        let scan = self.fresh::<Scan>(LIDAR, spec.max_age_ms)?.value;
        if let Some((x, y)) = spec.goal_xy_m
            && !(x.is_finite() && y.is_finite())
        {
            return Err(Error::Invalid("goal must be finite"));
        }
        Ok(PolarObservation::from_scan(
            scan.pose,
            &scan.mount,
            &scan.samples,
            spec.goal_xy_m,
        ))
    }

    /// Rank viewpoints against this point's grid. IDs apply only to this result.
    /// This geometry query has no freshness or motion authorization semantics.
    pub fn candidates(&self, policy: ExplorePolicy) -> Result<Vec<CandidateView>, Error> {
        let scan = self.fresh::<Scan>(LIDAR, u64::MAX)?.value;
        Ok(recommend_views(&self.grid, scan.pose, &scan.mount, policy))
    }
}

/// Mutable input side, owned by the adapter. No wall clock, I/O or commands.
pub struct Run {
    current: Snapshot,
    history: VecDeque<Arc<Event>>,
    config: Config,
    epoch_start_ms: u64,
}

impl Run {
    pub fn open(source: Source, config: Config) -> Result<Self, Error> {
        let Config {
            half_extent_m,
            cell_m,
            history_len,
        } = config;
        // Bound both allocation and the clearance search radius before
        // passing dimensions originating in a session header to the planner.
        let side = 2.0 * half_extent_m / cell_m;
        if !(side > 0.0 && side <= 1024.0 && cell_m.is_finite() && cell_m >= 0.001) {
            return Err(Error::Invalid(
                "expected a positive map with at most 1024 cells per side and cells >= 1 mm",
            ));
        }
        if history_len == 0 {
            return Err(Error::Invalid("history_len must be positive"));
        }
        static NEXT_ID: AtomicU64 = AtomicU64::new(1);
        Ok(Self {
            current: Snapshot {
                source,
                cursor: Cursor {
                    run_id: NEXT_ID.fetch_add(1, Ordering::Relaxed),
                    index: 0,
                },
                decision_ms: 0,
                grid: Arc::new(OccupancyGrid::centered(half_extent_m, cell_m)),
                last: None,
                channels: Arc::default(),
            },
            history: VecDeque::new(),
            config,
            epoch_start_ms: 0,
        })
    }

    pub fn snapshot(&self) -> Snapshot {
        self.current.clone()
    }

    /// Read at most `limit` events strictly after the cursor. Pass the
    /// last returned cursor for the next page. An empty page is current.
    pub fn events(
        &self,
        after: Cursor,
        limit: usize,
    ) -> Result<impl Iterator<Item = &Event>, Error> {
        if after.run_id != self.current.cursor.run_id {
            return Err(Error::ForeignCursor);
        }
        if limit == 0 {
            return Err(Error::Invalid("event page size must be positive"));
        }
        let pending = self.current.cursor.index - after.index;
        if pending > self.history.len() as u64 {
            return Err(Error::Expired);
        }
        Ok(self
            .history
            .iter()
            .skip(self.history.len() - pending as usize)
            .take(limit)
            .map(Arc::as_ref))
    }

    /// Advance the decision clock without an event.
    pub fn advance_to(&mut self, at_ms: u64) -> Result<(), Error> {
        if at_ms < self.current.decision_ms {
            return Err(Error::ClockReversed);
        }
        self.current.decision_ms = at_ms;
        Ok(())
    }

    /// A frame change clears the map and all current sensor windows. Source
    /// sequences continue across resets. Open a new run after a source restart.
    pub fn reset_map(&mut self, at_ms: u64) -> Result<Cursor, Error> {
        self.advance_to(at_ms)?;
        self.epoch_start_ms = at_ms;
        Arc::make_mut(&mut self.current.grid).reset();
        Ok(self.record(None, None, 0))
    }

    /// Convenience adapter for a primary LD19 sweep with a known capture time.
    pub fn ingest(&mut self, available_ms: u64, scan: Scan) -> Result<Cursor, Error> {
        let mut stamp = Stamp::new(LIDAR, scan.seq, scan.captured_ms, "ld19", "inline");
        stamp.available_ms = available_ms;
        self.publish(stamp, scan)
    }

    /// All sensors share delivery order. Capture time and sequence advance per ID.
    /// An input failure leaves the clock, cursor, map and histories unchanged.
    pub fn publish<T: Payload>(&mut self, stamp: Stamp, value: T) -> Result<Cursor, Error> {
        stamp.validate()?;
        if stamp.captured_ms < self.epoch_start_ms {
            return Err(Error::PreviousEpoch);
        }
        if T::SCHEMA.trim().is_empty() || T::SCHEMA.len() > 128 {
            return Err(Error::Invalid("invalid payload schema"));
        }
        value.validate()?;
        let obs = Observation {
            stamp,
            data: Arc::new(value),
        };
        let missing_before = self.current.channels.check(&obs)?;
        let scan = if obs.stamp.sensor == LIDAR {
            let raw: Arc<dyn Any + Send + Sync> = obs.data.clone();
            Some(raw.downcast::<Scan>().map_err(|_| Error::TypeMismatch)?)
        } else {
            None
        };
        if let Ok(s) = obs.value::<Scan>()
            && (s.seq != obs.stamp.seq || s.captured_ms != obs.stamp.captured_ms)
        {
            return Err(Error::Invalid("sweep and stamp disagree"));
        }
        self.advance_to(obs.stamp.available_ms)?;
        if let Some(s) = &scan
            && obs.stamp.valid
            && s.integrate_map
        {
            Arc::make_mut(&mut self.current.grid).integrate_scan(s.pose, &s.mount, &s.samples);
        }
        Ok(self.record(Some(obs), scan, missing_before))
    }

    fn record(
        &mut self,
        observation: Option<Observation>,
        scan: Option<Arc<Scan>>,
        missing_before: u64,
    ) -> Cursor {
        self.current.cursor.index += 1;
        let event = Arc::new(Event {
            cursor: self.current.cursor,
            available_ms: self.current.decision_ms,
            map_epoch: self.current.map_epoch() + u64::from(observation.is_none()),
            map_revision: self.current.map_revision(),
            missing_before,
            observation,
            scan,
        });
        let limit = self.config.history_len;
        if self.history.len() == limit {
            self.history.pop_front();
        }
        self.history.push_back(event.clone());
        Arc::make_mut(&mut self.current.channels).record(event.clone(), limit);
        self.current.last = Some(event);
        self.current.cursor
    }
}

impl Payload for Scan {
    const SCHEMA: &'static str = "mouse.lidar.v1";

    fn validate(&self) -> Result<(), Error> {
        let p = self.pose;
        let m = &self.mount;
        if ![
            p.x_m,
            p.y_m,
            p.heading_deg,
            m.forward_deg,
            m.forward_offset_m,
            m.right_offset_m,
            m.min_range_m,
            m.max_range_m,
        ]
        .into_iter()
        .all(f64::is_finite)
            || m.min_range_m < 0.0
            || m.max_range_m <= m.min_range_m
            || m.masked_raw_deg
                .iter()
                .any(|(a, b)| !a.is_finite() || !b.is_finite())
        {
            return Err(Error::Invalid("invalid capture pose or calibration"));
        }
        if self.samples.is_empty() || self.samples.iter().any(|s| !s.angle_deg.is_finite()) {
            return Err(Error::Invalid(
                "expected a nonempty sweep with finite angles",
            ));
        }
        Ok(())
    }
}
