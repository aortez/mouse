//! Read-only front depth and terrain at a single decision point.
//! Only a parked burst can support fusion. This does not infer free space,
//! traversability, material, or the absence of a drop.
pub mod check;
mod estimate;
mod gravity;
pub mod live;
pub mod profiles;
pub mod tracks;

use crate::{
    Error, LIDAR, Processor, Reading, Run, Scan, Snapshot, Stamp, Timing,
    sensors::{DepthFrame, FRONT_DEPTH, IMU, Imu, REAR_DEPTH, WHEELS, Wheels},
};
pub use estimate::{Band, Cell, Estimate, Evidence, Finding, Split};
pub use gravity::{Alignment, DeviceClock, Gravity, Inertial, InertialSample, References, Tilt};
use mouse_sim::{
    local_map::{Kind, LocalMap, NEAR_MM},
    occupancy::RayKind,
    rig::SensorRig,
    tof::{Grid, Mount},
    tracking::GYRO_Z_LSB_PER_CW_DPS,
};
use serde::Serialize;

pub const BURST: usize = 9;
pub const MAX_AGE_MS: u64 = 150;
const MAX_DEPTH_GAP_MS: u64 = 100;
const MAX_FEEDBACK_GAP_MS: u64 = 150;
// About ten 20 Hz feedback packets, within the default 32-sample history
// alongside the depth window. Optional even on a smaller history.
const CLOCK_HISTORY_MS: u64 = 500;

impl Run {
    /// One complete forward sensor frame. A damaged burst advances the
    /// channel with an explicit invalid event, never a synthetic clear grid.
    pub fn receive_depth(&mut self, ms: u64, frame: Option<Grid>) -> Result<crate::Cursor, Error> {
        self.receive_depth_on(ms, frame, SensorRig::Original)
    }

    pub fn receive_depth_on(
        &mut self,
        ms: u64,
        frame: Option<Grid>,
        rig: SensorRig,
    ) -> Result<crate::Cursor, Error> {
        self.receive_depth_with_mount(ms, frame, rig.depth(), rig.depth_calibration())
    }

    pub fn receive_depth_with_mount(
        &mut self,
        ms: u64,
        frame: Option<Grid>,
        mount: Mount,
        calibration: &str,
    ) -> Result<crate::Cursor, Error> {
        self.receive_depth_channel_with_mount(FRONT_DEPTH, ms, frame, mount, calibration)
    }

    pub fn receive_rear_depth_with_mount(
        &mut self,
        ms: u64,
        frame: Option<Grid>,
        mount: Mount,
        calibration: &str,
    ) -> Result<crate::Cursor, Error> {
        self.receive_depth_channel_with_mount(REAR_DEPTH, ms, frame, mount, calibration)
    }

    fn receive_depth_channel_with_mount(
        &mut self,
        channel: &'static str,
        ms: u64,
        frame: Option<Grid>,
        mount: Mount,
        calibration: &str,
    ) -> Result<crate::Cursor, Error> {
        let mut stamp = Stamp::new(
            channel,
            self.next_sequence(channel)?,
            ms,
            "tof",
            calibration,
        );
        stamp.timing = Timing::Receipt;
        stamp.available_ms = ms.max(self.point().decision_ms());
        stamp.valid = frame.is_some();
        self.publish(
            stamp,
            DepthFrame {
                raw_mm: frame.unwrap_or_default(),
                mount,
            },
        )
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Terrain {
    pub alignment: Option<Alignment>,
}

#[derive(Debug, Serialize)]
pub struct Observation {
    pub first_seq: u64,
    pub last_seq: u64,
    pub first_ms: u64,
    pub last_ms: u64,
    pub estimate: Estimate,
    /// Repeated surfaces in mm relative to the floor below the ToF window.
    /// This overlay never modifies the navigation grid.
    pub local_map: LocalMap,
}

/// A small view for perception clients. Raw low/raised counts are zones,
/// not object counts, and survive a disagreement with tilt compensation.
#[derive(Debug, Serialize)]
#[serde(tag = "state", rename_all = "snake_case")]
pub enum Summary {
    Unavailable {
        reason: String,
    },
    Observed {
        first_seq: u64,
        last_seq: u64,
        age_ms: u64,
        finding: Finding,
        supported: usize,
        low: usize,
        raised: usize,
        nearest_low_mm: Option<[f64; 3]>,
        lidar_sweeps: usize,
        delta_mm: Option<f64>,
        tilt: Option<Tilt>,
        tilt_error: Option<&'static str>,
    },
}

#[derive(Debug, Serialize)]
pub struct Inspection<'a> {
    pub schema: &'static str,
    pub cursor: u64,
    pub decision_ms: u64,
    pub map_epoch: u64,
    pub stamp: Option<&'a Stamp>,
    pub depth: Option<&'a DepthFrame>,
    pub summary: Summary,
    pub observation: Option<Observation>,
}

impl Terrain {
    /// Include the latest frame for diagnostics even if it is stale.
    /// Corrupt or partial frames have a stamp but no valid payload here.
    pub fn inspect<'a>(&self, point: &'a Snapshot) -> Inspection<'a> {
        self.inspect_parked(point, None)
    }

    /// An adapter can add an idle veto. It cannot override the processor's
    /// own window and motion checks.
    pub fn inspect_parked<'a>(
        &self,
        point: &'a Snapshot,
        veto: Option<&'static str>,
    ) -> Inspection<'a> {
        let latest = point.latest::<DepthFrame>(FRONT_DEPTH).ok();
        let (summary, observation) =
            match veto.map_or_else(|| self.process(point), |reason| Err(Error::Invalid(reason))) {
                Err(e) => (
                    Summary::Unavailable {
                        reason: e.to_string(),
                    },
                    None,
                ),
                Ok(o) => {
                    let e = &o.estimate;
                    let nearest_low_mm = o
                        .local_map
                        .samples
                        .iter()
                        .filter(|s| s.kind == Kind::Low && s.tof_xyz_mm[1] <= NEAR_MM)
                        .map(|s| s.tof_xyz_mm)
                        .min_by(|a, b| a[0].hypot(a[1]).total_cmp(&b[0].hypot(b[1])));
                    let s = Summary::Observed {
                        first_seq: o.first_seq,
                        last_seq: o.last_seq,
                        age_ms: point.decision_ms() - o.last_ms,
                        finding: e.finding,
                        supported: e.supported,
                        low: e.low,
                        raised: e.raised,
                        nearest_low_mm,
                        lidar_sweeps: o.local_map.sweeps,
                        delta_mm: e.delta_mm,
                        tilt: e.imu.and_then(|i| i.tilt),
                        tilt_error: e.imu.and_then(|i| i.error),
                    };
                    (s, Some(o))
                }
            };
        Inspection {
            schema: "mouse.terrain.v1",
            cursor: point.cursor().index(),
            decision_ms: point.decision_ms(),
            map_epoch: point.map_epoch(),
            stamp: latest.as_ref().map(|r| r.stamp),
            depth: latest.filter(|r| r.stamp.valid).map(|r| r.value),
            summary,
            observation,
        }
    }
}

fn same_setup(a: &Stamp, b: &Stamp) -> bool {
    a.timing == b.timing && a.frame == b.frame && a.calibration == b.calibration
}

/// A delayed pair at the start of a burst can otherwise give two distinct
/// device samples the same inferred time. Prime only the receipt offset.
/// History is local to this snapshot and never supplies a gravity vector.
fn prior_clock(point: &Snapshot, start: u64, first: &Reading<'_, Imu>) -> DeviceClock {
    let mut clock = DeviceClock::default();
    if start == 0 {
        return clock;
    }
    let Ok(rows) = point.between::<Imu>(IMU, start.saturating_sub(CLOCK_HISTORY_MS), start - 1)
    else {
        return clock;
    };
    let mut next = first;
    let mut count = 0;
    for row in rows.iter().rev() {
        if !row.stamp.valid
            || !same_setup(first.stamp, row.stamp)
            || next.missing_before != 0
            || next.stamp.captured_ms - row.stamp.captured_ms > MAX_FEEDBACK_GAP_MS
            || row.value.device_ms.is_none()
        {
            break;
        }
        next = row;
        count += 1;
    }
    for row in &rows[rows.len() - count..] {
        clock.observe(row.stamp.captured_ms, row.value.device_ms);
    }
    clock
}

/// Reject movement through the current decision, including a wheel event
/// arriving just after the last depth frame. Fit only through the frame time.
fn feedback(
    point: &Snapshot,
    start: u64,
    end: u64,
) -> Result<(DeviceClock, Vec<InertialSample>), Error> {
    let imu = point.between::<Imu>(IMU, start, point.decision_ms())?;
    let wheels = point.between::<Wheels>(WHEELS, start, point.decision_ms())?;
    if imu.len() != wheels.len() || imu.len() < 6 {
        return Err(Error::Invalid(
            "need matching parked wheel and IMU feedback",
        ));
    }
    let mut ticks = None;
    let mut last_ms = start;
    let mut device_seq = None;
    let mut samples = Vec::with_capacity(imu.len());
    for (i, (a, w)) in imu.iter().zip(&wheels).enumerate() {
        let ms = a.stamp.captured_ms;
        if !a.stamp.valid
            || !w.stamp.valid
            || w.stamp.captured_ms != ms
            || a.stamp.seq != w.stamp.seq
            || a.stamp.timing != w.stamp.timing
            || !same_setup(imu[0].stamp, a.stamp)
            || !same_setup(wheels[0].stamp, w.stamp)
            || (i > 0 && (a.missing_before != 0 || w.missing_before != 0))
            || ms - last_ms > MAX_FEEDBACK_GAP_MS
        {
            return Err(Error::Invalid("interrupted wheel or IMU feedback"));
        }
        let v = w.value;
        if i > 0 && v.device_seq != device_seq.and_then(|n: u64| n.checked_add(1)) {
            return Err(Error::Invalid("ESP32 sequence changed or skipped"));
        }
        device_seq = v.device_seq;
        let pair = v
            .el_ticks
            .zip(v.er_ticks)
            .ok_or(Error::Invalid("missing encoder ticks"))?;
        if v.l_mps != 0.
            || v.r_mps != 0.
            || ticks.replace(pair).is_some_and(|p| p != pair)
            || (a.value.gyro_z_raw as f64 / GYRO_Z_LSB_PER_CW_DPS).abs() > 3.
        {
            return Err(Error::Invalid(
                "terrain requires parked wheels and a quiet gyro",
            ));
        }
        last_ms = ms;
        if ms <= end {
            samples.push(InertialSample {
                ms,
                device_ms: a.value.device_ms,
                gyro_z: a.value.gyro_z_raw,
                accel: a.value.accel_raw,
            });
        }
    }
    if point.decision_ms() - last_ms > MAX_FEEDBACK_GAP_MS
        || samples.len() < 6
        || end - samples.last().unwrap().ms > MAX_FEEDBACK_GAP_MS
    {
        return Err(Error::Invalid("insufficient overlapping feedback"));
    }
    Ok((prior_clock(point, start, &imu[0]), samples))
}

/// Corroboration only. A stale or incompatible laser window contributes
/// no anchors. It cannot erase a stable low surface in the depth grid.
fn laser_hits(point: &Snapshot, start: u64, end: u64, rig: SensorRig) -> Vec<Vec<[f64; 2]>> {
    let Ok(rows) = point.between::<Scan>(LIDAR, start, end) else {
        return vec![];
    };
    let expected = rig.lidar();
    if rows.len() < 3
        || end - rows.last().unwrap().stamp.captured_ms > MAX_FEEDBACK_GAP_MS
        || rows.iter().enumerate().any(|(i, r)| {
            !r.stamp.valid
                || r.value.samples.len() < 40
                || !same_setup(rows[0].stamp, r.stamp)
                || r.value.mount != expected
                || (i > 0
                    && (r.missing_before != 0
                        || r.stamp.captured_ms - rows[i - 1].stamp.captured_ms
                            > MAX_FEEDBACK_GAP_MS))
        })
    {
        return vec![];
    }
    rows.iter()
        .map(|r| {
            r.value
                .samples
                .iter()
                .filter_map(|s| {
                    let RayKind::Hit {
                        bearing_deg,
                        range_m,
                    } = r.value.mount.classify(*s)
                    else {
                        return None;
                    };
                    let (right, forward) = bearing_deg.to_radians().sin_cos();
                    Some([1000. * range_m * right, 1000. * range_m * forward])
                })
                .collect()
        })
        .collect()
}

fn burst(point: &Snapshot) -> Result<Vec<Reading<'_, DepthFrame>>, Error> {
    let end = point
        .fresh::<DepthFrame>(FRONT_DEPTH, MAX_AGE_MS)?
        .stamp
        .captured_ms;
    let mut rows = point.between::<DepthFrame>(
        FRONT_DEPTH,
        end.saturating_sub((BURST - 1) as u64 * MAX_DEPTH_GAP_MS),
        end,
    )?;
    if rows.len() < BURST {
        return Err(Error::Invalid("need nine consecutive depth frames"));
    }
    rows.drain(..rows.len() - BURST);
    let mount = rows[0].value.mount;
    if !mount.is_valid()
        || rows.iter().any(|r| {
            !r.stamp.valid || r.value.mount != mount || !same_setup(rows[0].stamp, r.stamp)
        })
        || rows.windows(2).any(|w| {
            w[1].missing_before != 0
                || !(1..=MAX_DEPTH_GAP_MS)
                    .contains(&(w[1].stamp.captured_ms - w[0].stamp.captured_ms))
        })
    {
        return Err(Error::Invalid("interrupted or incompatible depth burst"));
    }
    Ok(rows)
}

fn infer_rig(point: &Snapshot, mount: Mount) -> SensorRig {
    if let Some(rig) = SensorRig::from_depth(mount) {
        return rig;
    }
    if let Ok(scan) = point.latest::<Scan>(LIDAR)
        && let Some(rig) = [SensorRig::Original, SensorRig::Centered]
            .into_iter()
            .find(|r| r.lidar() == scan.value.mount)
    {
        return rig;
    }
    SensorRig::Centered
}

pub(super) fn window_origin(point: &Snapshot, mount: Mount) -> [f64; 3] {
    let rig = infer_rig(point, mount);
    [
        0.,
        rig.lidar().forward_offset_m * 1000. + mount.forward_mm,
        mount.height_mm,
    ]
}

impl Terrain {
    fn parked_imu(&self, point: &Snapshot, start: u64, end: u64) -> Result<Inertial, Error> {
        let (clock, samples) = feedback(point, start, end)?;
        let mut imu = Inertial::from_gravity(
            Gravity::in_window(start, end as f64, samples, clock),
            self.alignment,
        );
        if self.alignment.is_none() && imu.error.is_none() {
            imu.error = Some("no IMU alignment configured");
        }
        Ok(imu)
    }
}

impl Processor for Terrain {
    type Output = Observation;
    fn process(&self, point: &Snapshot) -> Result<Self::Output, Error> {
        let rows = burst(point)?;
        let (a, b) = (rows[0].stamp, rows[BURST - 1].stamp);
        let (start, end) = (a.captured_ms, b.captured_ms);
        let imu = self.parked_imu(point, start, end)?;
        let frames: Vec<_> = rows.iter().map(|r| r.value.raw_mm).collect();
        let mount = rows[0].value.mount;
        let rig = infer_rig(point, mount);
        let map = LocalMap::build_with_laser_height(
            mount,
            rig.laser_height_mm(),
            &frames,
            &laser_hits(point, start, end, rig),
        );
        let origin = window_origin(point, mount);
        let estimate = Estimate::with_map(&frames, &map, origin, imu, true);
        Ok(Observation {
            first_seq: a.seq,
            last_seq: b.seq,
            first_ms: start,
            last_ms: end,
            estimate,
            local_map: map,
        })
    }
}
