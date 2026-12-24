//! Passive motion checks. One instance per maneuver. All thresholds below
//! are experimental. There is no stop, retry or control output.
use crate::tracking::METERS_PER_TICK;
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;

pub const WINDOW_MS: u64 = 500;
const MAX_SAMPLE_GAP_MS: u64 = 125;
const MAX_HOST_GAP_MS: u64 = 200;
const MAX_FIX_AGE_MS: u64 = 175;
const ROLL_MPS: f64 = 0.020;
const MIN_SPLIT_MPS: f64 = 0.15;
pub const MIN_RESPONSE: f64 = 0.25;
const HIGH_PWM: u16 = 220;
const YAW_PERSIST_MS: u64 = 100;

/// A position available at this host time, in a single continuous frame.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Fix {
    pub at_ms: u64,
    pub xy_m: [f64; 2],
}

#[derive(Clone, Copy, Debug)]
pub struct Sample {
    /// Host receipt time and ESP32 sampling clock have unrelated epochs.
    pub at_ms: u64,
    pub sample_ms: u64,
    /// Most recent command already issued when the packet was received.
    pub command_ms: u64,
    pub command_mps: [f64; 2],
    pub ticks: Option<[i64; 2]>,
    /// Clockwise mean over the interval ending at this packet.
    pub gyro_dps: Option<f64>,
    pub pwm: Option<[i16; 2]>,
    pub fix: Option<Fix>,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Hash)]
#[serde(rename_all = "snake_case")]
pub enum State {
    Waiting,
    Idle,
    Unknown,
    Consistent,
    NoEncoderProgress,
    WeakTurn,
    LowTranslation,
    UnexpectedYaw,
    OscillatingYaw,
    HighEffort,
}

impl State {
    pub fn is_finding(self) -> bool {
        !matches!(
            self,
            Self::Waiting | Self::Idle | Self::Unknown | Self::Consistent
        )
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Waiting => "waiting",
            Self::Idle => "idle",
            Self::Unknown => "unknown",
            Self::Consistent => "consistent",
            Self::NoEncoderProgress => "no_encoder_progress",
            Self::WeakTurn => "weak_turn",
            Self::LowTranslation => "low_translation",
            Self::UnexpectedYaw => "unexpected_yaw",
            Self::OscillatingYaw => "oscillating_yaw",
            Self::HighEffort => "high_effort",
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Hash)]
#[serde(rename_all = "snake_case")]
pub enum Side {
    Left,
    Right,
    Both,
}

impl Side {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Left => "left",
            Self::Right => "right",
            Self::Both => "both",
        }
    }
}

fn sides([l, r]: [bool; 2]) -> Option<Side> {
    match (l, r) {
        (true, true) => Some(Side::Both),
        (true, false) => Some(Side::Left),
        (false, true) => Some(Side::Right),
        _ => None,
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Evidence {
    /// First supporting packet on the host timeline. The actual physical
    /// onset of a problem can be anywhere inside the interval.
    pub start_ms: u64,
    pub span_ms: u64,
    pub commanded_cm: [f64; 2],
    pub encoder_cm: [f64; 2],
    pub mean_abs_pwm: Option<[f64; 2]>,
    pub commanded_deg: f64,
    pub encoder_deg: f64,
    pub gyro_deg: Option<f64>,
    pub turn_fraction: Option<f64>,
    pub fix_age_ms: Option<u64>,
    pub position_span_ms: Option<u64>,
    pub displacement_cm: Option<f64>,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Observation {
    pub at_ms: u64,
    pub state: State,
    pub side: Option<Side>,
    pub evidence: Option<Evidence>,
}

pub struct Monitor {
    track_m: f64,
    samples: VecDeque<Sample>,
    yaw_since: Option<(u64, bool)>,
}

impl Monitor {
    pub fn new(effective_track_m: f64) -> Result<Self, &'static str> {
        if !(0.10..=0.80).contains(&effective_track_m) {
            return Err("invalid effective track");
        }
        Ok(Self {
            track_m: effective_track_m,
            samples: VecDeque::new(),
            yaw_since: None,
        })
    }

    pub fn effective_track_m(&self) -> f64 {
        self.track_m
    }

    /// Call on every report, including incomplete reports. A loss of
    /// continuity invalidates the window. No interpolation across gaps.
    pub fn observe(&mut self, sample: Sample) -> Observation {
        let mut out = Observation {
            at_ms: sample.at_ms,
            state: State::Unknown,
            side: None,
            evidence: None,
        };
        let prior_yaw = self.yaw_since.take();
        let buf = &mut self.samples;
        if sample.ticks.is_none()
            || !sample
                .command_mps
                .iter()
                .all(|v| v.is_finite() && v.abs() <= 1.)
            || sample
                .at_ms
                .checked_sub(sample.command_ms)
                .is_none_or(|age| age > MAX_HOST_GAP_MS)
        {
            buf.clear();
            return out;
        }
        if sample.command_mps == [0.; 2] {
            buf.clear();
            out.state = State::Idle;
            return out;
        }
        let gap = buf.back().is_some_and(|prev| {
            sample
                .at_ms
                .checked_sub(prev.at_ms)
                .is_none_or(|ms| ms > MAX_HOST_GAP_MS)
                || sample
                    .sample_ms
                    .checked_sub(prev.sample_ms)
                    .is_none_or(|ms| ms == 0 || ms > MAX_SAMPLE_GAP_MS)
        });
        if gap {
            buf.clear();
        }
        buf.push_back(sample);
        while buf.len() > 1 && sample.sample_ms - buf[1].sample_ms >= WINDOW_MS {
            buf.pop_front();
        }
        let start = buf[0];
        let span = sample.sample_ms - start.sample_ms;
        if span < WINDOW_MS {
            if !gap {
                out.state = State::Waiting;
            }
            return out;
        }
        let seconds = span as f64 / 1000.;
        let mut command = [0.; 2];
        let mut gyro = Some(0.);
        let mut pwm = Some([0.; 2]);
        let mut yaw_sign = 0.;
        let mut crossings = 0;
        let mut unchanged = [true; 2];
        let mut prev = start;
        for s in buf.iter().skip(1) {
            let dt = (s.sample_ms - prev.sample_ms) as f64 / 1000.;
            for i in 0..2 {
                command[i] += prev.command_mps[i] * dt;
                unchanged[i] &= s.ticks.unwrap()[i] == start.ticks.unwrap()[i];
            }
            let rate = s.gyro_dps.filter(|v| v.is_finite() && v.abs() <= 2000.);
            gyro = gyro.zip(rate).map(|(sum, r)| sum + r * dt);
            if let Some(rate) = rate.filter(|r| r.abs() >= 18.) {
                if yaw_sign * rate < 0. {
                    crossings += 1;
                }
                yaw_sign = rate.signum();
            }
            pwm = pwm
                .zip(s.pwm.filter(|p| p.iter().all(|v| (-255..=255).contains(v))))
                .map(|(sum, p)| {
                    std::array::from_fn(|i| sum[i] + f64::from(p[i]).abs() * dt / seconds)
                });
            prev = *s;
        }
        let before = start.ticks.unwrap();
        let after = sample.ticks.unwrap();
        let travel: [f64; 2] = std::array::from_fn(|i| {
            (i128::from(after[i]) - i128::from(before[i])) as f64 * METERS_PER_TICK
        });
        if travel.iter().any(|x| x.abs() > seconds) {
            buf.clear();
            return out;
        }
        let requested = command[0] - command[1];
        let split = travel[0] - travel[1];
        let predicted = (split / self.track_m).to_degrees();
        let rolling = buf.iter().all(|s| {
            let [l, r] = s.command_mps;
            l.min(r) > 0. && (l - r) * requested.signum() >= MIN_SPLIT_MPS - 1e-9
        }) && travel[0].min(travel[1]) >= 0.01 * seconds
            && split * requested.signum() >= 0.10 * seconds;
        let fraction = gyro.filter(|_| rolling).map(|deg| deg / predicted);
        let straight = buf.iter().all(|s| {
            let [l, r] = s.command_mps;
            l.min(r) >= 0.05 && (l - r).abs() <= 0.02
        });
        let fresh = |s: &Sample| {
            s.fix.filter(|f| {
                f.xy_m.iter().all(|x| x.is_finite())
                    && s.at_ms
                        .checked_sub(f.at_ms)
                        .is_some_and(|age| age <= MAX_FIX_AGE_MS)
            })
        };
        let position = fresh(&start).zip(fresh(&sample)).and_then(|(a, b)| {
            let dt = b.at_ms.checked_sub(a.at_ms)?;
            if !(350..=700).contains(&dt) || !buf.iter().all(|s| fresh(s).is_some()) {
                return None;
            }
            let distance = (b.xy_m[0] - a.xy_m[0]).hypot(b.xy_m[1] - a.xy_m[1]);
            (distance <= dt as f64 / 1000.).then_some((dt, distance))
        });
        out.evidence = Some(Evidence {
            start_ms: start.at_ms,
            span_ms: span,
            commanded_cm: command.map(|d| d * 100.),
            encoder_cm: travel.map(|d| d * 100.),
            mean_abs_pwm: pwm,
            commanded_deg: (requested / self.track_m).to_degrees(),
            encoder_deg: predicted,
            gyro_deg: gyro,
            turn_fraction: fraction,
            fix_age_ms: fresh(&sample).map(|f| sample.at_ms - f.at_ms),
            position_span_ms: position.map(|(dt, _)| dt),
            displacement_cm: position.map(|(_, d)| d * 100.),
        });
        // A fixed encoder can mean a stopped shaft or a reporting fault.
        // A side can also be commanded forward with zero bridge effort.
        let driven: [bool; 2] = std::array::from_fn(|i| {
            buf.iter()
                .all(|s| s.command_mps[i] * command[i].signum() >= ROLL_MPS)
        });
        let frozen = sides(std::array::from_fn(|i| driven[i] && unchanged[i]));
        let high = pwm.and_then(|_| {
            sides(std::array::from_fn(|i| {
                driven[i]
                    && buf
                        .iter()
                        .skip(1)
                        .all(|s| s.pwm.is_some_and(|p| p[i].unsigned_abs() >= HIGH_PWM))
            }))
        });
        // Steering can persist briefly after the setpoints converge. Require
        // sustained yaw in the same direction across consecutive windows.
        if straight && let Some(turn) = gyro.filter(|g| g.abs() >= 18. * seconds) {
            let positive = turn > 0.;
            self.yaw_since = Some(
                prior_yaw
                    .filter(|(_, sign)| *sign == positive)
                    .unwrap_or((sample.sample_ms, positive)),
            );
        }
        out.state = if let Some(side) = frozen {
            out.side = Some(side);
            State::NoEncoderProgress
        } else if fraction.is_some_and(|f| f < MIN_RESPONSE) {
            State::WeakTurn
        } else if straight && gyro.is_some() && crossings >= 3 {
            State::OscillatingYaw
        } else if self
            .yaw_since
            .is_some_and(|(t, _)| sample.sample_ms - t >= YAW_PERSIST_MS)
        {
            State::UnexpectedYaw
        } else if straight
            && travel[0].min(travel[1]) >= 0.04 * seconds
            && position.is_some_and(|(dt, d)| {
                d * 1000. / (dt as f64) < 0.25 * (travel[0] + travel[1]) / (2. * seconds)
            })
        {
            State::LowTranslation
        } else if let Some(side) = high {
            out.side = Some(side);
            State::HighEffort
        } else if gyro.is_none() || (straight && position.is_none()) {
            State::Unknown
        } else {
            State::Consistent
        };
        out
    }
}

#[cfg(test)]
mod tests;
