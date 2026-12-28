//! Stationary accelerometer alignment. Only the *direction* of each tilt
//! sets the axes. Neither the rug height nor the depth grid enters the fit.
use mouse_sim::{
    terrain::{TRACK_MM, WHEELBASE_MM},
    tracking::GYRO_Z_LSB_PER_CW_DPS,
};
use serde::{Deserialize, Serialize};

/// Align the ESP32 sample clock using only offsets seen so far. The median
/// rejects both batching delays and occasional early daemon timestamps.
#[derive(Default)]
pub struct DeviceClock {
    last: Option<u32>,
    offsets: std::collections::VecDeque<i64>,
}

impl DeviceClock {
    pub fn observe(&mut self, receipt: u64, device: Option<u32>) -> (u64, bool) {
        let Some(t) = device else {
            *self = Self::default();
            return (receipt, true);
        };
        let valid = self.last.is_none_or(|last| t > last && t - last <= 100);
        self.last = Some(t);
        if !valid {
            self.offsets.clear();
        }
        self.offsets.push_back(receipt as i64 - i64::from(t));
        if self.offsets.len() > 21 {
            self.offsets.pop_front();
        }
        let mut offsets: Vec<_> = self.offsets.iter().copied().collect();
        let middle = offsets.len() / 2;
        let offset = *offsets.select_nth_unstable(middle).1;
        let estimate = (i64::from(t) + offset) as u64;
        // Allow 5 ms for receipt jitter. Larger clock contradictions
        // invalidate this sample. Never apply a future measurement.
        (
            estimate.min(receipt),
            valid && estimate.saturating_sub(receipt) <= 5,
        )
    }
}

/// One ESP32 observation in receipt order. Device time and host time
/// have independent epochs.
#[derive(Debug, Clone, Copy)]
pub struct InertialSample {
    pub ms: u64,
    pub device_ms: Option<u32>,
    pub gyro_z: i64,
    pub accel: Option<[f64; 3]>,
}

type Vector = [f64; 3];
// Parked bursts only. Allow two missed 20 Hz packets at a burst boundary
// or across a clock rejection. Never include a later receipt.
const MAX_GAP_MS: u64 = 150;

fn dot(a: Vector, b: Vector) -> f64 {
    a.into_iter().zip(b).map(|(x, y)| x * y).sum()
}
fn norm(v: Vector) -> f64 {
    dot(v, v).sqrt()
}
fn unit(v: Vector) -> Vector {
    let n = norm(v);
    v.map(|x| x / n)
}
fn cross([x, y, z]: Vector, [a, b, c]: Vector) -> Vector {
    [y * c - z * b, z * a - x * c, x * b - y * a]
}
fn degrees(v: f64) -> f64 {
    v.clamp(-1., 1.).asin().to_degrees()
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Gravity {
    pub mean_counts: Vector,
    pub samples: usize,
    pub rms_fraction: f64,
}

impl Gravity {
    /// Use only the window's samples and clock history already received.
    /// The parked reader has checked wheel speeds and encoder ticks.
    pub fn measure(
        times: &[f64],
        telemetry: impl IntoIterator<Item = InertialSample>,
    ) -> Result<Self, &'static str> {
        if times.len() < 5
            || times
                .windows(2)
                .any(|t| !(1. ..=100.).contains(&(t[1] - t[0])))
        {
            return Err("Short or interrupted depth window");
        }
        let start = times[0].round() as u64;
        let end = *times.last().unwrap();
        Self::in_window(start, end, telemetry, DeviceClock::default())
    }

    /// Both callers have already checked the depth cadence.
    pub(super) fn in_window(
        start: u64,
        end: f64,
        telemetry: impl IntoIterator<Item = InertialSample>,
        mut clock: DeviceClock,
    ) -> Result<Self, &'static str> {
        let mut last = start;
        let mut vectors = vec![];
        for t in telemetry.into_iter().take_while(|t| t.ms as f64 <= end) {
            let (ms, valid) = clock.observe(t.ms, t.device_ms);
            if ms < start {
                continue;
            }
            if (t.gyro_z as f64 / GYRO_Z_LSB_PER_CW_DPS).abs() > 3. {
                return Err("Gyro motion during depth window");
            }
            let a = t.accel.ok_or("Missing accelerometer")?;
            if !a.iter().all(|n| n.is_finite() && n.abs() < 32767.) || norm(a) == 0. {
                return Err("Invalid accelerometer vector");
            }
            // Exclude a contradictory timestamp. There must still be
            // overlapping measurements on both sides of any small hole.
            if !valid || t.device_ms.is_none() {
                continue;
            }
            if (!vectors.is_empty() && ms <= last) || ms - last > MAX_GAP_MS {
                return Err("Gap in IMU coverage");
            }
            last = ms;
            vectors.push(a);
        }
        if vectors.len() < 6 || end - last as f64 > MAX_GAP_MS as f64 {
            return Err("Insufficient overlapping IMU data");
        }
        if vectors.iter().all(|v| *v == vectors[0]) {
            return Err("Repeated accelerometer vector");
        }
        let samples = vectors.len();
        let n = samples as f64;
        let mean_counts = std::array::from_fn(|i| vectors.iter().map(|v| v[i]).sum::<f64>() / n);
        let residual = vectors
            .iter()
            .map(|v| {
                let d = std::array::from_fn(|i| v[i] - mean_counts[i]);
                dot(d, d)
            })
            .sum::<f64>();
        let rms_fraction = (residual / n).sqrt() / norm(mean_counts);
        if !rms_fraction.is_finite() || rms_fraction > 0.02 {
            return Err("Unsteady accelerometer");
        }
        Ok(Self {
            mean_counts,
            samples,
            rms_fraction,
        })
    }

    pub fn reference(
        times: &[f64],
        telemetry: impl IntoIterator<Item = InertialSample>,
    ) -> Result<Self, &'static str> {
        let g = Self::measure(times, telemetry)?;
        if g.samples < 25 {
            return Err("Use a longer parked reference");
        }
        Ok(g)
    }
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct Alignment {
    /// Unit rows in sensor coordinates, right, forward, up.
    axes: [Vector; 3],
    level_counts: f64,
    pub front_deg: f64,
    pub left_deg: f64,
    pub axis_error_deg: f64,
    pub front_lift_mm: f64,
    pub left_lift_mm: f64,
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct Tilt {
    pub pitch_deg: f64,
    pub roll_deg: f64,
    pub up_body: Vector,
}

impl Alignment {
    pub fn fit([level, front, left]: [Gravity; 3]) -> Result<Self, &'static str> {
        for g in [level, front, left] {
            if g.samples < 25
                || !(0. ..=0.02).contains(&g.rms_fraction)
                || !g
                    .mean_counts
                    .iter()
                    .all(|n| n.is_finite() && n.abs() < 32767.)
                || norm(g.mean_counts) < 1.
            {
                return Err("Invalid parked gravity reference");
            }
        }
        let level_counts = norm(level.mean_counts);
        let up = unit(level.mean_counts);
        let direction = |g: Gravity| {
            let v = checked_vector(level_counts, g)?;
            let d = dot(v, up);
            let angle = d.clamp(-1., 1.).acos().to_degrees();
            if !(2. ..=15.).contains(&angle) {
                return Err("Each reference tilt must be between 2 and 15 degrees");
            }
            let tangent = unit(std::array::from_fn(|i| v[i] - d * up[i]));
            Ok((tangent, angle))
        };
        let (forward, front_deg) = direction(front)?;
        let (left, left_deg) = direction(left)?;
        let right = left.map(|v| -v);
        let axis_error_deg = degrees(dot(forward, right)).abs();
        let predicted = cross(forward, up);
        if axis_error_deg > 12. || dot(right, predicted) <= 0. {
            return Err(
                "Check reference order and wheel placements. Expected front up, then left up",
            );
        }
        // Share the measured axis error equally. Orthogonal rows ensure
        // applying the rotation cannot change the gravity magnitude.
        let right = unit(std::array::from_fn(|i| right[i] + predicted[i]));
        let axes = [right, cross(up, right), up];
        Ok(Self {
            axes,
            level_counts,
            front_deg,
            left_deg,
            axis_error_deg,
            front_lift_mm: WHEELBASE_MM * front_deg.to_radians().tan(),
            left_lift_mm: TRACK_MM * left_deg.to_radians().tan(),
        })
    }

    pub fn project(self, g: Gravity) -> Result<Tilt, &'static str> {
        let u = checked_vector(self.level_counts, g)?;
        let up_body = self.axes.map(|axis| dot(axis, u));
        if up_body[2] < 20_f64.to_radians().cos() {
            return Err("Tilt outside the parked calibration range");
        }
        Ok(Tilt {
            up_body,
            pitch_deg: degrees(up_body[1]),
            roll_deg: degrees(up_body[0]),
        })
    }

    /// Estimate live body tilt from steady accelerometer samples (used for
    /// moving-frame ToF fusion). Rejects samples whose magnitude differs from
    /// `level_counts` by more than 3% or whose window RMS exceeds 2.5% so
    /// vibration, launch, braking, and bump transients do not skew gravity.
    pub fn project_steady_samples(self, samples: &[[f64; 3]]) -> Option<Tilt> {
        let mut accepted: Vec<Vector> = Vec::with_capacity(samples.len());
        let mut sum = [0.0_f64; 3];
        for &a in samples {
            if !a.iter().all(|n| n.is_finite() && n.abs() < 32767.0) {
                continue;
            }
            let ratio = norm(a) / self.level_counts;
            if !(0.97..=1.03).contains(&ratio) {
                continue;
            }
            for i in 0..3 {
                sum[i] += a[i];
            }
            accepted.push(a);
        }
        if accepted.is_empty() {
            return None;
        }
        let n = accepted.len() as f64;
        let mean = sum.map(|s| s / n);
        let mean_norm = norm(mean);
        let ratio = mean_norm / self.level_counts;
        if !(0.97..=1.03).contains(&ratio) {
            return None;
        }
        if accepted.len() >= 2 {
            let residual: f64 = accepted
                .iter()
                .map(|v| {
                    let d = std::array::from_fn(|i| v[i] - mean[i]);
                    dot(d, d)
                })
                .sum();
            let rms_fraction = (residual / n).sqrt() / mean_norm;
            if !rms_fraction.is_finite() || rms_fraction > 0.025 {
                return None;
            }
        }
        let u = unit(mean);
        let up_body = self.axes.map(|axis| dot(axis, u));
        if up_body[2] < 20_f64.to_radians().cos() {
            return None;
        }
        Some(Tilt {
            up_body,
            pitch_deg: degrees(up_body[1]),
            roll_deg: degrees(up_body[0]),
        })
    }
}

fn checked_vector(level_counts: f64, gravity: Gravity) -> Result<Vector, &'static str> {
    if !(0.97..=1.03).contains(&(norm(gravity.mean_counts) / level_counts)) {
        return Err("Gravity magnitude differs from the level reference by over 3%");
    }
    Ok(unit(gravity.mean_counts))
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct Inertial {
    pub gravity: Option<Gravity>,
    pub tilt: Option<Tilt>,
    pub error: Option<&'static str>,
}

impl Inertial {
    pub fn from_gravity(g: Result<Gravity, &'static str>, alignment: Option<Alignment>) -> Self {
        let result = g.and_then(|reading| alignment.map(|a| a.project(reading)).transpose());
        Self {
            gravity: g.ok(),
            tilt: result.ok().flatten(),
            error: result.err(),
        }
    }
}

/// Portable three-pose calibration. Refit on load so callers cannot supply
/// unchecked axes or a transform inconsistent with the reference vectors.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct References {
    pub level: Gravity,
    pub front_up: Gravity,
    pub left_up: Gravity,
}

impl References {
    pub fn align(self) -> Result<Alignment, &'static str> {
        Alignment::fit([self.level, self.front_up, self.left_up])
    }
}
