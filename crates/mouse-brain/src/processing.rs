//! Read-only, deterministic transformations of a decision point.
use crate::{
    Error, Snapshot, Timing,
    sensors::{DepthFrame, Imu},
};
use mouse_sim::tracking::GYRO_Z_LSB_PER_CW_DPS;
use serde::Serialize;

/// A processor receives only the pinned view. Evaluate on demand, with no
/// changes to the clock, input journal, simulator or motion controller.
pub trait Processor {
    type Output;
    fn process(&self, point: &Snapshot) -> Result<Self::Output, Error>;
}

impl Snapshot {
    pub fn process<P: Processor>(&self, processor: &P) -> Result<P::Output, Error> {
        processor.process(self)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ImuWindow<'a> {
    pub sensor: &'a str,
    pub length_ms: u64,
    pub max_age_ms: u64,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct InertialSummary {
    pub sensor: String,
    pub timing: Timing,
    pub calibration: String,
    pub frame: String,
    pub first_seq: u64,
    pub last_seq: u64,
    pub samples: usize,
    pub span_ms: u64,
    pub missing_inside: u64,
    pub last_ms: u64,
    /// Sample mean with clockwise-positive scaling, before gyro bias correction.
    pub gyro_z_cw_dps: f64,
    /// Only available when every reading in the interval includes acceleration.
    pub accel_mean_raw: Option<[f64; 3]>,
}

impl Processor for ImuWindow<'_> {
    type Output = InertialSummary;
    fn process(&self, point: &Snapshot) -> Result<Self::Output, Error> {
        self.ending_at(point, point.decision_ms())
    }
}

impl ImuWindow<'_> {
    fn ending_at(&self, point: &Snapshot, end: u64) -> Result<InertialSummary, Error> {
        let rows = point.between::<Imu>(self.sensor, end.saturating_sub(self.length_ms), end)?;
        let first = rows[0].stamp;
        let last = rows.last().unwrap().stamp;
        let age_ms = end - last.captured_ms;
        if age_ms > self.max_age_ms {
            return Err(Error::Stale {
                age_ms,
                max_age_ms: self.max_age_ms,
            });
        }
        if rows.iter().any(|r| !r.stamp.valid) {
            return Err(Error::InvalidReading);
        }
        if rows.iter().any(|r| {
            r.stamp.frame != first.frame
                || r.stamp.calibration != first.calibration
                || r.stamp.timing != first.timing
        }) {
            return Err(Error::Invalid(
                "IMU timing, frame or calibration changed within the window",
            ));
        }
        let n = rows.len() as f64;
        let gyro = rows.iter().map(|r| r.value.gyro_z_raw as f64).sum::<f64>() / n;
        let accel_mean_raw = rows.iter().try_fold([0.; 3], |sum, r| {
            let a = r.value.accel_raw?;
            Some(std::array::from_fn(|i| sum[i] + a[i] / n))
        });
        Ok(InertialSummary {
            sensor: first.sensor.clone(),
            frame: first.frame.clone(),
            calibration: first.calibration.clone(),
            timing: first.timing,
            first_seq: first.seq,
            last_seq: last.seq,
            samples: rows.len(),
            span_ms: last.captured_ms - first.captured_ms,
            missing_inside: rows.iter().skip(1).map(|r| r.missing_before).sum(),
            last_ms: last.captured_ms,
            gyro_z_cw_dps: gyro / GYRO_Z_LSB_PER_CW_DPS,
            accel_mean_raw,
        })
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ProjectDepth<'a> {
    pub sensor: &'a str,
    pub max_age_ms: u64,
}

/// Nominal body coordinates, ordered right, forward, up in mm. The horizontal
/// origin is the scanner axis. These are returns, including floor and walls.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct DepthPoints {
    pub seq: u64,
    pub captured_ms: u64,
    pub xyz_mm: [[Option<[f64; 3]>; 8]; 8],
}

impl Processor for ProjectDepth<'_> {
    type Output = DepthPoints;
    fn process(&self, point: &Snapshot) -> Result<Self::Output, Error> {
        let r = point.fresh::<DepthFrame>(self.sensor, self.max_age_ms)?;
        let depth = r.value;
        let xyz_mm = std::array::from_fn(|row| {
            std::array::from_fn(|col| depth.mount.point(col, row, depth.raw_mm[row][col]))
        });
        Ok(DepthPoints {
            seq: r.stamp.seq,
            captured_ms: r.stamp.captured_ms,
            xyz_mm,
        })
    }
}

/// Pair each projection with an IMU interval ending at that depth timestamp.
/// Delayed depth must never pick up later motion just because it arrived first.
#[derive(Clone, Copy, Debug)]
pub struct DepthWithImu<'a> {
    pub depth: ProjectDepth<'a>,
    pub imu: ImuWindow<'a>,
}

impl Processor for DepthWithImu<'_> {
    type Output = (DepthPoints, InertialSummary);
    fn process(&self, point: &Snapshot) -> Result<Self::Output, Error> {
        let depth = point.process(&self.depth)?;
        let imu = self.imu.ending_at(point, depth.captured_ms)?;
        Ok((depth, imu))
    }
}
