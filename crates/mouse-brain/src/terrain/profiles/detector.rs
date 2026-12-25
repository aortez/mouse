use super::{Models, Vector, norm, subtract};
use crate::sensors::{Imu, Wheels};
use serde::{Deserialize, Serialize};
const WINDOW: usize = 24;
const GAP: u64 = 150;

#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Profile {
    Reference,
    High,
    Outside,
}

#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Reason {
    WarmingUp,
    Confirming,
    Interrupted,
    Motion,
    Missing,
    Stale,
    Unsteady,
    Ambiguous,
    RegisterDisagreement,
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct Status {
    pub profile: Option<Profile>,
    pub reason: Option<Reason>,
    /// Last complete quiet window, if any, since the last interruption.
    pub magnitude_counts: Option<f64>,
    pub device_seq: Option<u64>,
    pub receipt_ms: Option<u64>,
}

impl Models {
    pub(super) fn identify(self, a: Vector) -> Option<Profile> {
        let low = self.reference.residual(a);
        let high = self.high.residual(a);
        let shifted = self.corrected.residual(a);
        if low <= 0.015 && high > 0.03 && shifted > 0.03 {
            Some(Profile::Reference)
        } else if high <= 0.015 && shifted <= 0.015 && low > 0.03 {
            Some(Profile::High)
        } else if low > 0.03 && high > 0.03 && shifted > 0.03 {
            Some(Profile::Outside)
        } else {
            None
        }
    }
}

#[derive(Deserialize)]
struct Packet {
    #[serde(rename = "T")]
    kind: u16,
    fw: u32,
    gz: i64,
    el: i64,
    er: i64,
    pl: i32,
    pr: i32,
    stall: u32,
    #[serde(rename = "L")]
    left: f64,
    #[serde(rename = "R")]
    right: f64,
    imu_diag: Option<Diagnostic>,
}
#[derive(Deserialize)]
struct Diagnostic {
    reg: Option<Vector>,
    err: Option<serde_json::Value>,
}

#[derive(Clone, Copy)]
struct Frame {
    seq: u64,
    ms: u32,
    host: u64,
    ticks: [i64; 2],
    a: Vector,
    reg: Option<Vector>,
}

fn vector(a: Vector) -> bool {
    a.iter().all(|x| x.is_finite() && x.abs() < 32767.) && norm(a) > 0.
}
impl Frame {
    fn parse(host: u64, raw: Option<&str>) -> Result<Self, Reason> {
        let line = raw.ok_or(Reason::Missing)?;
        let p: Packet = serde_json::from_str(line).map_err(|_| Reason::Missing)?;
        if p.kind != 1001 || p.fw != 7 {
            return Err(Reason::Missing);
        }
        let (imu, seq) = Imu::from_packet(p.gz, raw).map_err(|_| Reason::Missing)?;
        let [gx, gy] = imu.gyro_xy_raw.ok_or(Reason::Missing)?;
        if p.stall != 0
            || p.left != 0.
            || p.right != 0.
            || p.pl != 0
            || p.pr != 0
            || [gx, gy, p.gz].iter().any(|x| x.unsigned_abs() > 49)
        {
            return Err(Reason::Motion);
        }
        let reg = match p.imu_diag {
            Some(d) if d.err.is_none() => {
                Some(d.reg.filter(|a| vector(*a)).ok_or(Reason::Missing)?)
            }
            _ => None,
        };
        Ok(Self {
            seq: seq.ok_or(Reason::Missing)?,
            ms: imu.device_ms.ok_or(Reason::Missing)?,
            host,
            ticks: [p.el, p.er],
            a: imu
                .accel_raw
                .filter(|a| vector(*a))
                .ok_or(Reason::Missing)?,
            reg,
        })
    }
    fn follows(&self, prev: Self) -> bool {
        self.ticks == prev.ticks
            && prev.seq.checked_add(1) == Some(self.seq)
            && (1..=GAP).contains(&u64::from(self.ms.saturating_sub(prev.ms)))
            && self.host.checked_sub(prev.host).is_some_and(|dt| dt <= GAP)
    }
}

/// One sensor stream, in delivery order. Current evidence expires on silence,
/// motion or inconsistent data. No confidence survives a packet gap.
pub struct Detector {
    pub(super) models: Models,
    previous: Option<Frame>,
    window: Vec<Frame>,
    pending: Option<Profile>,
    state: Status,
}

impl Detector {
    pub fn new(models: Models) -> Self {
        Self {
            models,
            previous: None,
            window: Vec::with_capacity(WINDOW),
            pending: None,
            state: Status {
                profile: None,
                reason: Some(Reason::WarmingUp),
                magnitude_counts: None,
                device_seq: None,
                receipt_ms: None,
            },
        }
    }
    fn reset(&mut self, reason: Reason) {
        self.pending = None;
        self.window.clear();
        self.state = Status {
            profile: None,
            reason: Some(reason),
            magnitude_counts: None,
            device_seq: None,
            receipt_ms: None,
        };
    }
    pub(super) fn matches(&self, host: u64, w: &Wheels) -> bool {
        self.previous.is_some_and(|f| {
            f.host == host
                && w.device_seq == Some(f.seq)
                && w.el_ticks.zip(w.er_ticks) == Some((f.ticks[0], f.ticks[1]))
        })
    }
    pub fn status(&self, now: u64) -> Status {
        let mut s = self.state;
        if let Some(last) = s.receipt_ms
            && (now < last || now - last > GAP)
        {
            s.profile = None;
            s.reason = Some(Reason::Stale);
        }
        s
    }
    pub fn observe(&mut self, host_ms: u64, raw: Option<&str>) -> Status {
        let f = match Frame::parse(host_ms, raw) {
            Err(r) => {
                self.previous = None;
                self.reset(r);
                return self.state;
            }
            Ok(v) => v,
        };
        if self.previous.is_some_and(|prev| !f.follows(prev)) {
            self.reset(Reason::Interrupted);
        }
        self.previous = Some(f);
        // A new incompatible sample must withdraw a previous decision even
        // before a complete window of the new profile has arrived.
        if let Some(p) = self.pending {
            let incompatible = |a| match p {
                Profile::Reference => self.models.reference.residual(a) > 0.03,
                Profile::High => {
                    self.models.high.residual(a) > 0.03 || self.models.corrected.residual(a) > 0.03
                }
                Profile::Outside => self.models.identify(a) != Some(Profile::Outside),
            };
            if incompatible(f.a) || f.reg.is_some_and(incompatible) {
                self.reset(Reason::Ambiguous);
            }
        }
        self.window.push(f);
        if self.window.len() == WINDOW {
            match self.classify() {
                Err(r) => self.reset(r),
                Ok((p, magnitude)) => {
                    self.window.clear();
                    let confirmed = self.pending == Some(p);
                    self.pending = Some(p);
                    self.state.magnitude_counts = Some(magnitude);
                    self.state.profile = confirmed.then_some(p);
                    self.state.reason = (!confirmed).then_some(Reason::Confirming);
                }
            }
        }
        self.state.device_seq = Some(f.seq);
        self.state.receipt_ms = Some(f.host);
        self.state
    }
    fn classify(&self) -> Result<(Profile, f64), Reason> {
        let w = &self.window;
        if w[WINDOW - 1].ms - w[0].ms < 1000 || w.iter().all(|v| v.a == w[0].a) {
            return Err(Reason::Unsteady);
        }
        let a = std::array::from_fn(|i| w.iter().map(|v| v.a[i]).sum::<f64>() / WINDOW as f64);
        let rms = (w
            .iter()
            .map(|v| norm(subtract(v.a, a)).powi(2))
            .sum::<f64>()
            / WINDOW as f64)
            .sqrt();
        if rms > 0.02 * norm(a) {
            return Err(Reason::Unsteady);
        }
        let p = self.models.identify(a).ok_or(Reason::Ambiguous)?;
        let regs: Vec<_> = w.iter().filter_map(|v| v.reg).collect();
        if !regs.is_empty() {
            let avg =
                std::array::from_fn(|i| regs.iter().map(|r| r[i]).sum::<f64>() / regs.len() as f64);
            if self.models.identify(avg) != Some(p) {
                return Err(Reason::RegisterDisagreement);
            }
        }
        Ok((p, norm(a)))
    }
}
