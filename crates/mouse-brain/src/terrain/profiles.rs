//! Parked IMU experiments only. A match is evidence about sensor readings.
//! It never reconfigures a Run, the live estimator, a track or a motion gate.
mod detector;
mod flight;

use super::{Alignment, Estimate, Finding, Gravity, Inertial, References, Terrain, Tilt, burst};
use crate::{
    Processor, Snapshot,
    sensors::{WHEELS, Wheels},
};
pub use detector::{Detector, Profile, Reason, Status};
pub use flight::{Clip, FlightRecorder};
use mouse_sim::local_map::{FLOOR_BAND_MM, Kind};
use serde::{Deserialize, Serialize};

type Vector = [f64; 3];
fn norm(v: Vector) -> f64 {
    v[0].hypot(v[1]).hypot(v[2])
}
fn subtract(v: Vector, b: Vector) -> Vector {
    std::array::from_fn(|i| v[i] - b[i])
}

#[derive(Deserialize)]
#[serde(tag = "schema", deny_unknown_fields)]
pub enum Calibration {
    #[serde(rename = "mouse.imu.study.v1")]
    V1 {
        reference: References,
        high: References,
        high_offset_counts: Vector,
    },
}

#[derive(Clone, Copy)]
struct Model {
    alignment: Alignment,
    offset: Vector,
    radius: f64,
}

fn shift(g: Gravity, b: Vector) -> Result<Gravity, &'static str> {
    let v = subtract(g.mean_counts, b);
    // Subtracting a constant changes the denominator, not the scatter in counts.
    let rms = g.rms_fraction * norm(g.mean_counts) / norm(v);
    if !(0.0..=0.02).contains(&rms) || norm(v) < 1. {
        return Err("invalid or unsteady corrected gravity");
    }
    Ok(Gravity {
        mean_counts: v,
        rms_fraction: rms,
        samples: g.samples,
    })
}

impl Model {
    fn fit(r: References, offset: Vector) -> Result<Self, &'static str> {
        let level = shift(r.level, offset)?;
        let alignment =
            Alignment::fit([level, shift(r.front_up, offset)?, shift(r.left_up, offset)?])?;
        Ok(Self {
            alignment,
            offset,
            radius: norm(level.mean_counts),
        })
    }
    fn residual(self, v: Vector) -> f64 {
        (norm(subtract(v, self.offset)) / self.radius - 1.).abs()
    }
}

/// Both experimental projections use the same measured poses, including
/// their actual level magnitude. Never scale an unknown reading to 1 g.
#[derive(Clone, Copy)]
pub struct Models {
    reference: Model,
    high: Model,
    corrected: Model,
}
impl Calibration {
    pub fn fit(self) -> Result<Models, &'static str> {
        let Self::V1 {
            reference,
            high,
            high_offset_counts,
        } = self;
        let models = Models {
            reference: Model::fit(reference, [0.; 3])?,
            high: Model::fit(high, [0.; 3])?,
            corrected: Model::fit(high, high_offset_counts)?,
        };
        if models.high.radius <= models.reference.radius
            || models.identify(reference.level.mean_counts) != Some(Profile::Reference)
            || models.identify(high.level.mean_counts) != Some(Profile::High)
        {
            return Err("IMU level profiles overlap or have inconsistent order");
        }
        Ok(models)
    }
}

/// All counts refer to the same raw zones, even when the wall dominates the
/// overall finding. Null means that gravity cannot support a comparison.
#[derive(Debug, Clone, Serialize)]
pub struct Projection {
    pub finding: Finding,
    pub near: Finding,
    pub delta_mm: Option<f64>,
    pub near_delta_mm: Option<f64>,
    pub low_above_band: Option<usize>,
    pub low_below_band: Option<usize>,
    pub bias_conflicts: usize,
    pub tilt: Option<Tilt>,
    pub error: Option<&'static str>,
}

impl Projection {
    fn of(e: &Estimate) -> Self {
        let imu = e.imu.expect("parked estimate carries IMU evidence");
        let count = |sign: f64| {
            imu.tilt.map(|_| {
                e.evidence
                    .iter()
                    .filter(|v| v.kind == Kind::Low && sign * v.rotated_mm > FLOOR_BAND_MM)
                    .count()
            })
        };
        Self {
            finding: e.finding,
            near: e.near,
            delta_mm: e.delta_mm,
            near_delta_mm: e.near_delta_mm,
            low_above_band: count(1.),
            low_below_band: count(-1.),
            bias_conflicts: e.bias_conflicts,
            tilt: imu.tilt,
            error: imu.error,
        }
    }
}

#[derive(Debug, Serialize)]
pub struct Comparison {
    pub schema: &'static str,
    pub decision_ms: u64,
    pub cursor: u64,
    pub status: Status,
    pub raw_low: Option<usize>,
    pub raw_raised: Option<usize>,
    pub baseline: Option<Projection>,
    pub direction: Option<Projection>,
    pub offset: Option<Projection>,
    pub withheld: Option<String>,
}

impl Detector {
    /// Feed one detector per recording, with the raw packet for each wheel
    /// event. Inspect only after the corresponding snapshot is available.
    pub fn compare(&self, point: &Snapshot) -> Comparison {
        let mut report = Comparison {
            schema: "mouse.imu.comparison.v1",
            decision_ms: point.decision_ms(),
            cursor: point.cursor().index(),
            status: self.status(point.decision_ms()),
            raw_low: None,
            raw_raised: None,
            baseline: None,
            direction: None,
            offset: None,
            withheld: None,
        };
        report.withheld = self.fill(point, &mut report).err();
        report
    }
    fn fill(&self, point: &Snapshot, report: &mut Comparison) -> Result<(), String> {
        let models = self.models;
        let baseline = Terrain {
            alignment: Some(models.reference.alignment),
        }
        .process(point)
        .map_err(|e| e.to_string())?;
        let e = &baseline.estimate;
        report.raw_low = Some(e.low);
        report.raw_raised = Some(e.raised);
        report.baseline = Some(Projection::of(e));
        let profile = report.status.profile.ok_or("profile unconfirmed")?;
        if profile == Profile::Outside {
            return Err("outside both profiles".into());
        }
        let w = point.latest::<Wheels>(WHEELS).map_err(|e| e.to_string())?;
        if !self.matches(w.stamp.captured_ms, w.value) {
            return Err("profile and feedback out of sync".into());
        }
        let imu = e.imu.ok_or("no inertial estimate")?;
        let g = imu
            .gravity
            .ok_or(imu.error.unwrap_or("no parked gravity"))?;
        if models.identify(g.mean_counts) != Some(profile) {
            return Err("depth window disagrees with profile".into());
        }
        if profile == Profile::Reference {
            report.direction = report.baseline.clone();
            report.offset = report.baseline.clone();
        } else {
            let frames: Vec<_> = burst(point)
                .map_err(|e| e.to_string())?
                .iter()
                .map(|r| r.value.raw_mm)
                .collect();
            let origin = super::window_origin(point, baseline.local_map.mount);
            let project = |m: Model| {
                let imu = Inertial::from_gravity(shift(g, m.offset), Some(m.alignment));
                Projection::of(&Estimate::with_map(
                    &frames,
                    &baseline.local_map,
                    origin,
                    imu,
                    true,
                ))
            };
            report.direction = Some(project(models.high));
            report.offset = Some(project(models.corrected));
        }
        Ok(())
    }
}
