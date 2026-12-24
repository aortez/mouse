//! Shared state estimation for the Pi, desktop and recorded runs. Raw scans
//! can request tracking. Imported scans with a supplied pose use Run::publish.
use std::sync::Arc;

use mouse_sim::{comparison::bearing_deg, effectiveness::Fix};
use serde::{Deserialize, Serialize};

use crate::{
    Cursor, Error, LIDAR, Mount, Observation, POSE, Payload, Pose, Run, Sample, Scan, Snapshot,
    Stamp, Timing,
    sensors::{AcousticFeatures, IMU, Imu, WHEELS, Wheels},
};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "mode", rename_all = "snake_case", deny_unknown_fields)]
pub enum Tracking {
    /// Always seed. Localize every moving or commanded sweep, otherwise every
    /// tenth. A commanded but stationary chassis needs fixes, not extra fusion.
    Rover { driving: bool },
    /// A session with an operator-selected prior and integration switch.
    Session { prior: Pose, integrate: bool },
}

impl Snapshot {
    /// Predicted pose including all delivered wheel samples since the last scan.
    pub fn pose(&self) -> Pose {
        self.tracker.pose()
    }
    pub fn stationary(&self) -> bool {
        self.tracker.is_stationary()
    }
    pub fn yaw_rate_dps(&self) -> f64 {
        self.tracker.yaw_rate_dps()
    }
    /// Only a successful scan match updates this independent motion reference.
    pub fn last_lidar_fix(&self) -> Option<Fix> {
        self.last_fix
    }

    pub fn sectors(&self) -> Vec<LidarSector> {
        match self.fresh::<Scan>(LIDAR, u64::MAX) {
            Ok(r) => lidar_sectors(&r.value.samples, &r.value.mount),
            Err(_) => Vec::new(),
        }
    }
}

impl Payload for Pose {
    const SCHEMA: &'static str = "mouse.pose.v1";
    fn validate(&self) -> Result<(), Error> {
        if ![self.x_m, self.y_m, self.heading_deg]
            .into_iter()
            .all(f64::is_finite)
        {
            return Err(Error::Invalid("invalid pose correction"));
        }
        Ok(())
    }
}

impl Run {
    /// Record a manual alignment while preserving encoder baselines.
    pub fn correct_pose(&mut self, pose: Pose) -> Result<Cursor, Error> {
        self.publish(
            Stamp::new(
                POSE,
                self.next_sequence(POSE)?,
                self.current.decision_ms,
                "map",
                "operator",
            ),
            pose,
        )
    }

    /// Publish one received packet under two typed IDs. Preflight both before
    /// writing either. The wheel event advances the tracker exactly once.
    pub fn receive_telemetry(
        &mut self,
        ms: u64,
        imu: Imu,
        wheels: Wheels,
    ) -> Result<Cursor, Error> {
        let seq = self.next_sequence(IMU)?.max(self.next_sequence(WHEELS)?);
        let mut inertial = Stamp::new(IMU, seq, ms, "esp32_imu", "raw_counts");
        inertial.timing = Timing::Receipt;
        inertial.available_ms = ms.max(self.current.decision_ms);
        let mut wheel = Stamp::new(WHEELS, seq, ms, "chassis", "mouse_v1");
        wheel.timing = inertial.timing;
        wheel.available_ms = inertial.available_ms;
        self.current.channels.require_room(&[IMU, WHEELS])?;
        self.check(&wheel, &wheels)?;
        self.publish(inertial, imu)?;
        self.publish(wheel, wheels)
    }

    /// Localize and integrate once, then publish the sweep with the actual pose
    /// and fusion decision. The journal retains the policy for deterministic replay.
    pub fn track_scan(
        &mut self,
        stamp: Stamp,
        mount: Mount,
        samples: Vec<Sample>,
        policy: Tracking,
    ) -> Result<Cursor, Error> {
        if stamp.sensor != LIDAR || !stamp.valid {
            return Err(Error::Invalid("tracking requires a valid primary sweep"));
        }
        let mut scan = Scan {
            seq: stamp.seq,
            captured_ms: stamp.captured_ms,
            samples,
            mount,
            pose: match policy {
                Tracking::Rover { .. } => self.current.pose(),
                Tracking::Session { prior, .. } => prior,
            },
            integrate_map: false,
        };
        let missing = self.check(&stamp, &scan)?;
        self.scans_seen += 1;
        let (localize, integrate) = match policy {
            Tracking::Rover { driving } => {
                let due = self.current.map_revision() == 0
                    || !self.current.stationary()
                    || self.scans_seen.is_multiple_of(10);
                ((driving || due) && scan.samples.len() >= 40, due)
            }
            Tracking::Session { prior, integrate } => {
                self.current.tracker.set_pose(prior);
                (true, integrate)
            }
        };
        let mut integrated = None;
        if localize {
            let result = self.current.tracker.localize_and_fuse_scan(
                Arc::make_mut(&mut self.current.grid),
                &scan.mount,
                &scan.samples,
                integrate,
            );
            if let Some(m) = result.scan_match.filter(|m| m.accepted) {
                self.current.last_fix = Some(Fix {
                    at_ms: stamp.captured_ms,
                    xy_m: [m.pose.x_m, m.pose.y_m],
                });
            }
            scan.pose = result.pose;
            integrated = result.fused;
            scan.integrate_map = integrated.is_some();
        }
        let obs = Observation {
            stamp,
            data: Arc::new(scan),
        };
        Ok(self.record(Some(obs), missing, Some(policy), integrated))
    }
}

const SECTOR_WIDTH_DEG: f64 = 15.0;
const SECTOR_COUNT: usize = 24;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct LidarSector {
    /// Center bearing in rover frame (`0` = forward, `+90` = right, `-90` = left, `180` = rear).
    pub bearing_deg: i32,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub min_m: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub p10_m: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub median_m: Option<f64>,
    pub hits: usize,
    pub masked: bool,
}

/// Compute 24 rover-centric 15° clearance sectors from one decoded LD19 revolution.
pub fn lidar_sectors(samples: &[Sample], mount: &Mount) -> Vec<LidarSector> {
    let mut buckets: [Vec<f64>; SECTOR_COUNT] = std::array::from_fn(|_| Vec::new());
    let mut masked_hits = [0usize; SECTOR_COUNT];
    let mut total_hits = [0usize; SECTOR_COUNT];

    for sample in samples {
        if !sample.angle_deg.is_finite() {
            continue;
        }
        let b = bearing_deg(sample.angle_deg, mount.forward_deg);
        let idx = (((b + 180.0 + SECTOR_WIDTH_DEG * 0.5) / SECTOR_WIDTH_DEG).floor() as isize)
            .rem_euclid(SECTOR_COUNT as isize) as usize;
        total_hits[idx] += 1;
        if mount.is_masked(sample.angle_deg) {
            masked_hits[idx] += 1;
            continue;
        }
        if sample.range_mm < 80 || sample.range_mm > 12_000 {
            continue;
        }
        buckets[idx].push(f64::from(sample.range_mm) / 1000.0);
    }

    let mut out = Vec::with_capacity(SECTOR_COUNT);
    for idx in 0..SECTOR_COUNT {
        let mut center = -180 + (idx as i32) * (SECTOR_WIDTH_DEG as i32);
        if center == -180 {
            center = 180;
        }
        let vals = &mut buckets[idx];
        vals.sort_by(f64::total_cmp);
        let hits = vals.len();
        let masked = hits == 0 && masked_hits[idx] > 0 && masked_hits[idx] * 2 >= total_hits[idx];
        let round3 = |v: f64| (v * 1000.0).round() / 1000.0;
        let min_m = vals.first().copied().map(round3);
        let p10_m = (!vals.is_empty()).then(|| round3(vals[(vals.len() - 1) / 10]));
        let median_m = (!vals.is_empty()).then(|| round3(vals[vals.len() / 2]));
        out.push(LidarSector {
            bearing_deg: center,
            min_m,
            p10_m,
            median_m,
            hits,
            masked,
        });
    }
    out.sort_by_key(|s| s.bearing_deg);
    out
}

/// Small, coherent client view. Ages are relative to the stamped time,
/// which may be receipt. A client chooses its own freshness limits.
#[derive(Debug, Serialize)]
pub struct Report<'a> {
    pub schema: &'static str,
    pub source: crate::Source,
    pub run_id: u64,
    pub cursor: u64,
    pub decision_ms: u64,
    pub map_epoch: u64,
    pub map_revision: u32,
    pub pose: Pose,
    pub stationary: bool,
    pub yaw_rate_dps: f64,
    pub last_lidar_fix: Option<Fix>,
    pub sensors: Vec<SensorStatus<'a>>,
    pub sectors: Vec<LidarSector>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub terrain: Option<crate::terrain::Summary>,
    pub imu: Option<&'a Imu>,
    pub wheels: Option<&'a Wheels>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub acoustic: Option<&'a AcousticFeatures>,
}

#[derive(Debug, Serialize)]
pub struct SensorStatus<'a> {
    pub cursor: u64,
    pub schema: &'static str,
    pub stamp: &'a Stamp,
    pub age_ms: u64,
    pub missing_before: u64,
}

impl Snapshot {
    /// Report latest evidence without opening media or copying raw sweeps.
    pub fn report(&self) -> Report<'_> {
        let depth = self.sensors().any(|id| id == crate::sensors::FRONT_DEPTH);
        self.report_with_terrain(depth.then(crate::terrain::Terrain::default), None)
    }

    /// Supply the run's calibration and an optional additional motion veto.
    /// With no depth reader, the existing lightweight report stays unchanged.
    pub fn report_with_terrain(
        &self,
        terrain: Option<crate::terrain::Terrain>,
        veto: Option<&'static str>,
    ) -> Report<'_> {
        let sensors = self
            .channels
            .latest_events()
            .filter_map(|event| {
                let obs = event.observation.as_ref()?;
                Some(SensorStatus {
                    cursor: event.cursor.index(),
                    schema: obs.schema(),
                    stamp: &obs.stamp,
                    age_ms: self.decision_ms - obs.stamp.captured_ms,
                    missing_before: event.missing_before,
                })
            })
            .collect();
        Report {
            schema: "mouse.perception.v1",
            source: self.source,
            run_id: self.cursor.run_id(),
            cursor: self.cursor.index(),
            decision_ms: self.decision_ms,
            map_epoch: self.map_epoch(),
            map_revision: self.map_revision(),
            pose: self.pose(),
            stationary: self.stationary(),
            yaw_rate_dps: self.yaw_rate_dps(),
            last_lidar_fix: self.last_lidar_fix(),
            sensors,
            sectors: self.sectors(),
            terrain: terrain.map(|t| t.inspect_parked(self, veto).summary),
            imu: self.fresh::<Imu>(IMU, u64::MAX).ok().map(|r| r.value),
            wheels: self.fresh::<Wheels>(WHEELS, u64::MAX).ok().map(|r| r.value),
            acoustic: self
                .channels
                .latest_events()
                .filter_map(|event| {
                    let obs = event.observation.as_ref()?;
                    let val = obs.value::<AcousticFeatures>().ok()?;
                    Some((event.cursor.index(), obs.stamp.valid, val))
                })
                .max_by_key(|(idx, _, _)| *idx)
                .and_then(|(_, valid, val)| (valid && !val.clipped).then_some(val)),
        }
    }
}
