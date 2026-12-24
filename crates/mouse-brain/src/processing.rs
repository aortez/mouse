//! Read-only, deterministic transformations of a decision point.
use crate::{
    Error, Snapshot, Timing,
    sensors::{AcousticFeatures, DepthFrame, Imu},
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
        self.summarize(rows, end)
    }

    /// Strict receipt-time variant: requires every joined IMU reading to have been
    /// received on or before `receipt_end_ms` and before `before_cursor_index`.
    fn ending_at_strict(
        &self,
        point: &Snapshot,
        capture_end_ms: u64,
        receipt_end_ms: u64,
        before_cursor_index: u64,
    ) -> Result<InertialSummary, Error> {
        let all = point.between::<Imu>(
            self.sensor,
            capture_end_ms.saturating_sub(self.length_ms),
            capture_end_ms,
        )?;
        let rows: Vec<_> = all
            .into_iter()
            .filter(|r| {
                r.stamp.available_ms <= receipt_end_ms && r.cursor.index() < before_cursor_index
            })
            .collect();
        if rows.is_empty() {
            return Err(Error::Unavailable);
        }
        self.summarize(rows, capture_end_ms)
    }

    fn summarize(
        &self,
        rows: Vec<crate::Reading<'_, Imu>>,
        end: u64,
    ) -> Result<InertialSummary, Error> {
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
        let gyro = rows
            .iter()
            .map(|r| r.value.gyro_z_raw as f64 / n)
            .sum::<f64>();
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

#[derive(Clone, Copy, Debug)]
pub struct AcousticWindow<'a> {
    pub sensor: &'a str,
    pub length_ms: u64,
    pub max_age_ms: u64,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct AcousticSummary {
    pub sensor: String,
    pub timing: Timing,
    pub calibration: String,
    pub frame: String,
    pub analysis_channel: String,
    pub sample_rate_hz: u32,
    pub window_samples: u32,
    pub hop_samples: u32,
    pub first_seq: u64,
    pub last_seq: u64,
    pub samples: usize,
    pub span_ms: u64,
    pub missing_inside: u64,
    pub last_ms: u64,
    pub rms_dbfs: f64,
    pub sub_db: f64,
    pub low_db: f64,
    pub mid_db: f64,
    pub hi_db: f64,
    pub ultra_db: f64,
    pub max_low_db: f64,
    pub max_tonality_db: f64,
    pub dominant_low_mid_peak_hz: f64,
    pub mean_spectral_flux: f64,
    pub max_spectral_flux: f64,
}

fn mean_power_db(values: impl Iterator<Item = f64>, n: usize) -> f64 {
    let nf = n as f64;
    let mean_p: f64 = values.map(|db| 10.0_f64.powf(db / 10.0) / nf).sum();
    10.0 * mean_p.max(1e-12).log10()
}

impl Processor for AcousticWindow<'_> {
    type Output = AcousticSummary;
    fn process(&self, point: &Snapshot) -> Result<Self::Output, Error> {
        self.ending_at_with_cursor(point, point.decision_ms())
            .map(|(summary, _)| summary)
    }
}

impl AcousticWindow<'_> {
    fn ending_at_with_cursor(
        &self,
        point: &Snapshot,
        end: u64,
    ) -> Result<(AcousticSummary, u64), Error> {
        let rows = point.between::<AcousticFeatures>(
            self.sensor,
            end.saturating_sub(self.length_ms),
            end,
        )?;
        let first = rows[0].stamp;
        let first_val = rows[0].value;
        let last_row = rows.last().unwrap();
        let last = last_row.stamp;
        let last_cursor = last_row.cursor.index();
        let age_ms = end - last.captured_ms;
        if age_ms > self.max_age_ms {
            return Err(Error::Stale {
                age_ms,
                max_age_ms: self.max_age_ms,
            });
        }
        if rows.iter().any(|r| !r.stamp.valid || r.value.clipped) {
            return Err(Error::InvalidReading);
        }
        if rows.iter().any(|r| {
            r.stamp.frame != first.frame
                || r.stamp.calibration != first.calibration
                || r.stamp.timing != first.timing
                || r.value.sample_rate_hz != first_val.sample_rate_hz
                || r.value.window_samples != first_val.window_samples
                || r.value.hop_samples != first_val.hop_samples
                || r.value.analysis_channel != first_val.analysis_channel
        }) {
            return Err(Error::Invalid(
                "acoustic timing, frame, calibration or FFT geometry changed within the window",
            ));
        }
        let n = rows.len();
        let max_low_db = rows
            .iter()
            .map(|r| r.value.low_db)
            .fold(f64::NEG_INFINITY, f64::max);
        let peak_ton_row = rows
            .iter()
            .max_by(|a, b| {
                a.value
                    .low_mid_tonality_db
                    .total_cmp(&b.value.low_mid_tonality_db)
            })
            .unwrap();
        let mean_spectral_flux: f64 = rows.iter().map(|r| r.value.spectral_flux / n as f64).sum();
        let max_spectral_flux = rows
            .iter()
            .map(|r| r.value.spectral_flux)
            .fold(0.0_f64, f64::max);
        Ok((
            AcousticSummary {
                sensor: first.sensor.clone(),
                timing: first.timing,
                calibration: first.calibration.clone(),
                frame: first.frame.clone(),
                analysis_channel: first_val.analysis_channel.clone(),
                sample_rate_hz: first_val.sample_rate_hz,
                window_samples: first_val.window_samples,
                hop_samples: first_val.hop_samples,
                first_seq: first.seq,
                last_seq: last.seq,
                samples: n,
                span_ms: last.captured_ms - first.captured_ms,
                missing_inside: rows.iter().skip(1).map(|r| r.missing_before).sum(),
                last_ms: last.captured_ms,
                rms_dbfs: mean_power_db(rows.iter().map(|r| r.value.rms_dbfs), n),
                sub_db: mean_power_db(rows.iter().map(|r| r.value.sub_db), n),
                low_db: mean_power_db(rows.iter().map(|r| r.value.low_db), n),
                mid_db: mean_power_db(rows.iter().map(|r| r.value.mid_db), n),
                hi_db: mean_power_db(rows.iter().map(|r| r.value.hi_db), n),
                ultra_db: mean_power_db(rows.iter().map(|r| r.value.ultra_db), n),
                max_low_db,
                max_tonality_db: peak_ton_row.value.low_mid_tonality_db,
                dominant_low_mid_peak_hz: peak_ton_row.value.low_mid_peak_hz,
                mean_spectral_flux,
                max_spectral_flux,
            },
            last_cursor,
        ))
    }
}

/// Pair an acoustic window with an IMU interval ending at the acoustic window's
/// last capture timestamp, enforcing both capture-time (`captured_ms <= last_ms`)
/// and receipt-time (`available_ms <= last_ms` and earlier delivery cursor) eligibility.
#[derive(Clone, Copy, Debug)]
pub struct AcousticWithImu<'a> {
    pub acoustic: AcousticWindow<'a>,
    pub imu: ImuWindow<'a>,
}

impl Processor for AcousticWithImu<'_> {
    type Output = (AcousticSummary, InertialSummary);
    fn process(&self, point: &Snapshot) -> Result<Self::Output, Error> {
        let (acoustic, last_cursor) = self
            .acoustic
            .ending_at_with_cursor(point, point.decision_ms())?;
        let imu =
            self.imu
                .ending_at_strict(point, acoustic.last_ms, acoustic.last_ms, last_cursor)?;
        Ok((acoustic, imu))
    }
}
