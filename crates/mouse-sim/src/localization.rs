//! Parallel pose estimates for the simulated D03. The only absolute fix is
//! the known starting pose. The estimator has no room or collision model.
use crate::{
    comparison::bearing_deg,
    ld19::Sample,
    occupancy::{Mount, Pose},
    patrol::TRACK_WIDTH_M,
    runtime::{FIXED_STEP_S, PerturbationModel},
};

mod registration;
use registration::Keyframe;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Mode {
    Wheels,
    Inertial,
    #[default]
    Fused,
}

impl Mode {
    pub const ALL: [Self; 3] = [Self::Wheels, Self::Inertial, Self::Fused];
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Profile {
    #[default]
    Ideal,
    Slip,
    Drift,
}

impl Profile {
    pub fn perturbation(self) -> PerturbationModel {
        if self == Self::Ideal {
            return PerturbationModel::ideal();
        }
        PerturbationModel {
            seed: 42,
            scan_delay_ticks: 6,
            motor_lag_s: 0.04,
            wheel_slip_std_mps: 0.025,
            ..PerturbationModel::ideal()
        }
    }

    // Calibration acts on observations, never on the simulated motors.
    fn measure(self, (l, r): (f64, f64), gyro: f64) -> ((f64, f64), f64) {
        if self == Self::Drift {
            ((l * 1.035, r * 0.995), gyro + 0.35)
        } else {
            ((l, r), gyro)
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Settings {
    pub mode: Mode,
    pub profile: Profile,
}

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub struct Correction {
    pub captured_at_s: f64,
    pub prior: Pose,
    pub matched: Pose,
    pub inliers: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub struct Estimate {
    pub pose: Pose,
    /// Illustrative dead-reckoning error budget, not a confidence interval.
    pub radius_m: f64,
    heading_spread_deg: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub struct Reading {
    pub settings: Settings,
    pub wheels: Estimate,
    pub inertial: Estimate,
    pub fused: Estimate,
    /// Consecutive delivered sweeps with insufficient geometry for a fix.
    pub rejected_scans: u64,
    pub corrections: u64,
    pub last_correction: Option<Correction>,
}

impl Reading {
    /// Raw measurements still inform local braking during a rejected fix,
    /// but must not be projected into persistent world coordinates.
    pub(crate) fn can_map(self) -> bool {
        self.settings.mode != Mode::Fused || self.rejected_scans == 0
    }

    pub fn estimate(&self, mode: Mode) -> Estimate {
        match mode {
            Mode::Wheels => self.wheels,
            Mode::Inertial => self.inertial,
            Mode::Fused => self.fused,
        }
    }

    pub fn selected(&self) -> Estimate {
        self.estimate(self.settings.mode)
    }
}

impl Estimate {
    fn advance(&mut self, distance: f64, turn: f64, wheel_heading: bool) {
        let (s, c) = (self.pose.heading_deg + turn * 0.5).to_radians().sin_cos();
        self.pose.x_m += distance * s;
        self.pose.y_m += distance * c;
        self.pose.heading_deg = bearing_deg(self.pose.heading_deg + turn, 0.);
        // Accumulate a nominal 2% range allowance plus lateral drift from
        // uncertain heading. Wheel yaw is particularly sensitive to slip.
        self.heading_spread_deg += if wheel_heading {
            distance.abs() * 8. + turn.abs() * 0.025
        } else {
            FIXED_STEP_S * 0.4
        };
        self.radius_m += distance.abs() * (0.02 + self.heading_spread_deg.to_radians().min(1.));
    }
}

/// Raw odometry at the shutter. Keep it in the uncorrected frame so fixes
/// arriving while this sweep is queued also affect its registration.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Exposure {
    wheels: Pose,
    inertial: Estimate,
}

#[derive(Clone, Debug)]
pub(crate) struct Localizer {
    pub reading: Reading,
    pub encoders: (f64, f64),
    pub yaw_dps: f64,
    pub travel_m: f64,
    // Pair of equivalent poses before/after the last absolute correction.
    anchor: (Pose, Pose),
    reference: Option<Keyframe>,
}

/// Apply the rigid transform that maps a prior to its corrected pose, keeping
/// all translation and rotation observed since the exposure.
fn rebase(pose: Pose, (from, to): (Pose, Pose)) -> Pose {
    let yaw = bearing_deg(to.heading_deg, from.heading_deg);
    let (s, c) = yaw.to_radians().sin_cos();
    let dx = pose.x_m - from.x_m;
    let dy = pose.y_m - from.y_m;
    Pose {
        x_m: to.x_m + c * dx + s * dy,
        y_m: to.y_m - s * dx + c * dy,
        heading_deg: bearing_deg(pose.heading_deg + yaw, 0.),
    }
}

impl Localizer {
    pub fn new(start: Pose, settings: Settings) -> Self {
        let initial = Estimate {
            pose: start,
            radius_m: 0.,
            heading_spread_deg: 0.,
        };
        Self {
            reading: Reading {
                settings,
                wheels: initial,
                inertial: initial,
                fused: initial,
                rejected_scans: 0,
                corrections: 0,
                last_correction: None,
            },
            travel_m: 0.,
            encoders: (0., 0.),
            yaw_dps: 0.,
            anchor: (start, start),
            reference: None,
        }
    }

    pub fn predict(&mut self, wheels: (f64, f64), gyro_dps: f64) {
        let r = &mut self.reading;
        let ((l, right), gyro) = r.settings.profile.measure(wheels, gyro_dps);
        self.encoders = (l, right);
        // Zero-rate update at rest. Waiting before a run should not
        // accumulate a fictitious turn or change its result.
        if l.abs().max(right.abs()) < 1e-4 {
            self.yaw_dps = 0.;
            return;
        }
        let yaw = ((l - right) / TRACK_WIDTH_M).to_degrees();
        self.yaw_dps = if r.settings.mode == Mode::Wheels {
            yaw
        } else {
            gyro
        };
        let d = 0.5 * (l + right) * FIXED_STEP_S;
        self.travel_m += d.abs();
        r.wheels.advance(d, yaw * FIXED_STEP_S, true);
        r.inertial.advance(d, gyro * FIXED_STEP_S, false);
        r.fused.advance(d, gyro * FIXED_STEP_S, false);
    }

    pub fn reset_reference(&mut self) {
        self.reference = None;
    }

    pub fn exposure(&self) -> Exposure {
        Exposure {
            wheels: self.reading.wheels.pose,
            inertial: self.reading.inertial,
        }
    }

    pub fn register(
        &mut self,
        exposure: Exposure,
        time: f64,
        mount: &Mount,
        samples: &[Sample],
        reacquire: bool,
    ) -> Pose {
        let prior = rebase(exposure.inertial.pose, self.anchor);
        let r = &mut self.reading;
        let mut fused = prior;
        if let Some(reference) = &self.reference {
            let fix = reference.align(prior, mount, samples).or_else(|| {
                if reacquire {
                    reference.reacquire(prior, mount, samples)
                } else {
                    None
                }
            });
            if let Some((matched, inliers)) = fix {
                r.rejected_scans = 0;
                // A late fix cannot reduce the error accrued since capture.
                let since = (r.inertial.radius_m - exposure.inertial.radius_m).max(0.);
                let heading = r.inertial.heading_spread_deg - exposure.inertial.heading_spread_deg;
                r.fused.radius_m = (0.004 + since).min(r.fused.radius_m);
                r.fused.heading_spread_deg = (0.15 + heading).min(r.fused.heading_spread_deg);
                if (matched.x_m - prior.x_m).hypot(matched.y_m - prior.y_m) > 0.00025
                    || bearing_deg(matched.heading_deg, prior.heading_deg).abs() > 0.01
                {
                    self.anchor = (exposure.inertial.pose, matched);
                    fused = matched;
                    r.fused.pose = rebase(r.inertial.pose, self.anchor);
                    r.corrections += 1;
                    r.last_correction = Some(Correction {
                        captured_at_s: time,
                        prior,
                        matched,
                        inliers,
                    });
                }
                if reference.needs_refresh(fused) {
                    self.reference = Keyframe::new(fused, mount, samples);
                }
            } else {
                r.rejected_scans += 1;
            }
        } else {
            self.reference = Keyframe::new(prior, mount, samples);
            if self.reference.is_some() {
                r.rejected_scans = 0;
            } else {
                r.rejected_scans += 1;
            }
        }
        match r.settings.mode {
            Mode::Wheels => exposure.wheels,
            Mode::Inertial => exposure.inertial.pose,
            Mode::Fused => fused,
        }
    }
}

#[cfg(test)]
mod tests;
