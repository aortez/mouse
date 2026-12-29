//! Causal, read-only observations for live Mouse perception, simulation and replay.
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

pub mod acoustic;
mod channel;
mod history;
pub mod perception;
pub mod processing;
pub mod recording;
pub mod sensors;
pub mod terrain;

pub use channel::{Observation, Payload, Reading, Stamp, Timing};
pub use processing::Processor;

use mouse_sim::effectiveness::Fix;
use mouse_sim::occupancy::IntegrateStats;
use mouse_sim::tracking::OdometryTracker;
use perception::Tracking;
use sensors::{IMU, Imu, WHEELS, Wheels};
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
/// An explicit operator pose correction. Never an accepted laser fix.
pub const POSE: &str = "pose";

/// Origin of this run. The caller owns the source adapter.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Source {
    Live,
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
    /// How this sweep was localized, when the pose came from this run.
    pub tracking: Option<Tracking>,
    /// Map update from this event only.
    pub integrated: Option<IntegrateStats>,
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
    tracker: OdometryTracker,
    last_fix: Option<Fix>,
}

impl Snapshot {
    /// Age this pinned point to a reader's clock without advancing the writer.
    pub fn at(&self, now_ms: u64) -> Result<Self, Error> {
        if now_ms < self.decision_ms {
            return Err(Error::ClockReversed);
        }
        Ok(Self {
            decision_ms: now_ms,
            ..self.clone()
        })
    }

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
    scans_seen: u64,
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
                tracker: OdometryTracker::default(),
                last_fix: None,
            },
            history: VecDeque::new(),
            config,
            epoch_start_ms: 0,
            scans_seen: 0,
        })
    }

    /// Borrow the current point without pinning a copy across a write.
    pub fn point(&self) -> &Snapshot {
        &self.current
    }

    /// Local sequence for adapters without a monotonic device counter.
    pub fn next_sequence(&self, id: &str) -> Result<u64, Error> {
        self.current.channels.next_sequence(id)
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
        self.current.tracker.rebase_pose(Pose::default());
        self.current.last_fix = None;
        Ok(self.record(None, 0, None, None))
    }

    /// Convenience adapter for a primary LD19 sweep with a known capture time.
    pub fn ingest(&mut self, available_ms: u64, scan: Scan) -> Result<Cursor, Error> {
        let mut stamp = Stamp::new(LIDAR, scan.seq, scan.captured_ms, "ld19", "inline");
        stamp.available_ms = available_ms;
        self.publish(stamp, scan)
    }

    fn check<T: Payload>(&self, stamp: &Stamp, value: &T) -> Result<u64, Error> {
        stamp.validate()?;
        if stamp.captured_ms < self.epoch_start_ms {
            return Err(Error::PreviousEpoch);
        }
        if stamp.available_ms < self.current.decision_ms {
            return Err(Error::ClockReversed);
        }
        if T::SCHEMA.trim().is_empty() || T::SCHEMA.len() > 128 {
            return Err(Error::Invalid("invalid payload schema"));
        }
        value.validate()?;
        let any = value as &dyn Any;
        if (stamp.sensor == LIDAR && !any.is::<Scan>())
            || (stamp.sensor == POSE && !any.is::<Pose>())
            || (stamp.sensor == WHEELS && !any.is::<Wheels>())
            || (stamp.sensor == IMU && !any.is::<Imu>())
            || (stamp.sensor == sensors::FRONT_DEPTH && !any.is::<sensors::DepthFrame>())
            || (stamp.sensor == sensors::REAR_DEPTH && !any.is::<sensors::DepthFrame>())
        {
            return Err(Error::TypeMismatch);
        }
        if let Some(s) = any.downcast_ref::<Scan>()
            && (s.seq != stamp.seq || s.captured_ms != stamp.captured_ms)
        {
            return Err(Error::Invalid("sweep and stamp disagree"));
        }
        self.current.channels.check::<T>(stamp)
    }

    /// All sensors share delivery order. Capture time and sequence advance per ID.
    /// An input failure leaves the clock, cursor, map and histories unchanged.
    pub fn publish<T: Payload>(&mut self, stamp: Stamp, value: T) -> Result<Cursor, Error> {
        let missing = self.check(&stamp, &value)?;
        let mut integrated = None;
        if stamp.valid {
            match stamp.sensor.as_str() {
                POSE => {
                    self.current
                        .tracker
                        .set_pose(*(&value as &dyn Any).downcast_ref::<Pose>().unwrap());
                }
                LIDAR => {
                    let scan = (&value as &dyn Any).downcast_ref::<Scan>().unwrap();
                    self.scans_seen += 1;
                    self.current.tracker.set_pose(scan.pose);
                    if scan.integrate_map {
                        integrated = Some(Arc::make_mut(&mut self.current.grid).integrate_scan(
                            scan.pose,
                            &scan.mount,
                            &scan.samples,
                        ));
                    }
                }
                WHEELS => {
                    let wheels = (&value as &dyn Any).downcast_ref::<Wheels>().unwrap();
                    let imu = self.current.latest::<Imu>(IMU)?;
                    if !imu.stamp.valid
                        || imu.stamp.seq != stamp.seq
                        || imu.stamp.captured_ms != stamp.captured_ms
                        || imu.stamp.timing != stamp.timing
                    {
                        return Err(Error::Invalid(
                            "wheel feedback requires the matching IMU packet",
                        ));
                    }
                    let gyro = imu.value.gyro_z_raw;
                    self.current.tracker.observe_telemetry(
                        stamp.captured_ms,
                        wheels.l_mps,
                        wheels.r_mps,
                        wheels.odl_cm,
                        wheels.odr_cm,
                        wheels.el_ticks,
                        wheels.er_ticks,
                        gyro,
                    );
                }
                _ => {}
            }
        }
        let obs = Observation {
            stamp,
            data: Arc::new(value),
        };
        Ok(self.record(Some(obs), missing, None, integrated))
    }

    fn record(
        &mut self,
        observation: Option<Observation>,
        missing_before: u64,
        tracking: Option<Tracking>,
        integrated: Option<IntegrateStats>,
    ) -> Cursor {
        if let Some(obs) = &observation {
            self.current.decision_ms = obs.stamp.available_ms;
        }
        let scan = observation.as_ref().and_then(|obs| {
            if obs.stamp.sensor != LIDAR {
                return None;
            }
            let raw: Arc<dyn Any + Send + Sync> = obs.data.clone();
            raw.downcast::<Scan>().ok()
        });
        self.current.cursor.index += 1;
        let event = Arc::new(Event {
            cursor: self.current.cursor,
            available_ms: self.current.decision_ms,
            map_epoch: self.current.map_epoch() + u64::from(observation.is_none()),
            map_revision: self.current.map_revision(),
            missing_before,
            observation,
            scan,
            tracking,
            integrated,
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
