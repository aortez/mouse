//! One guarded wheels-clear session. The caller supplies Pi monotonic time.
//! No sockets, devices, timers, sleeping or motor writes in the decision path.

mod feedback;
pub mod step;
pub mod trace;

use serde::{Deserialize, Serialize};

pub const WHEEL_MPS: f64 = 0.08;
pub const MAX_DRIVE_MS: u64 = 350;
pub const MIN_INTERVAL_MS: u64 = 50;
pub const REPLY_MS: u64 = 90;
pub const LEASE_MS: u64 = 125;
pub const FEEDBACK_MS: u64 = 125;
const PREFLIGHT_MS: u64 = 1_500;
const QUIET_MS: u64 = 350;
const IMU_MS: u64 = 300;

/// One reply to one Pi-issued prompt. No client timestamp or arbitrary speed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Ticket {
    pub session: u64,
    pub turn: u32,
    pub issued_ms: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "prompt", rename_all = "snake_case", deny_unknown_fields)]
pub enum Prompt {
    Arm { ticket: Ticket },
    Hold { ticket: Ticket },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "op", rename_all = "snake_case", deny_unknown_fields)]
pub enum Request {
    Arm { ticket: Ticket },
    Hold { ticket: Ticket },
    Release,
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(try_from = "feedback::Sample")]
pub struct Feedback {
    pub speeds_mps: [f64; 2],
    pub odometers_cm: [f64; 2],
    pub centivolts: u16,
    pub axes: [i16; 9],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Stop {
    Released,
    Disconnected,
    LinkDown,
    InvalidInput,
    UnexpectedReply,
    ExpiredReply,
    LeaseExpired,
    DurationLimit,
    ClockReversed,
    PreflightTimeout,
    NotStationary,
    InvalidFeedback,
    StaleFeedback,
    FrozenImu,
    OutputFailed,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Input {
    Tick,
    Feedback(Feedback),
    Request(Request),
    Fault(Stop),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "action", rename_all = "snake_case")]
pub enum Decision {
    Prompt {
        prompt: Prompt,
    },
    /// One fixed bench setpoint. Never enqueue or repeat this decision.
    Forward {
        issued_ms: u64,
        expires_ms: u64,
    },
    /// Terminal. Only a new session with new local preflight may move again.
    Stop {
        reason: Stop,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    Preflight,
    Ready,
    Armed,
    Driving {
        first_ms: u64,
        last_ms: u64,
        expires_ms: u64,
    },
    Ended(Stop),
}

pub struct Supervisor {
    session: u64,
    opened_ms: u64,
    now_ms: u64,
    state: State,
    pending: Option<Ticket>,
    turn: u32,
    last: Option<(u64, Feedback)>,
    first_sample_ms: Option<u64>,
    samples: usize,
    changed_ms: u64,
    changes: usize,
}

impl Supervisor {
    pub fn new(session: u64, now_ms: u64) -> Self {
        Self {
            session,
            opened_ms: now_ms,
            now_ms,
            state: State::Preflight,
            pending: None,
            turn: 0,
            last: None,
            first_sample_ms: None,
            samples: 0,
            changed_ms: now_ms,
            changes: 0,
        }
    }

    pub fn stopped(&self) -> Option<Stop> {
        match self.state {
            State::Ended(reason) => Some(reason),
            _ => None,
        }
    }

    /// Check deadlines *before* processing input. A late sample must not
    /// erase a period of lost feedback or restart an expired session.
    pub fn step(&mut self, now_ms: u64, input: Input) -> Option<Decision> {
        if self.stopped().is_some() {
            return None;
        }
        let result = self.check_time(now_ms).and_then(|()| {
            self.now_ms = now_ms;
            match input {
                Input::Fault(reason) => Err(reason),
                Input::Feedback(f) => self.observe(f).map(|()| None),
                Input::Request(r) => self.request(r),
                Input::Tick => Ok(self.prompt()),
            }
        });
        match result {
            Ok(output) => output,
            Err(reason) => {
                self.state = State::Ended(reason);
                self.pending = None;
                Some(Decision::Stop { reason })
            }
        }
    }

    fn check_time(&self, now: u64) -> Result<(), Stop> {
        if now < self.now_ms {
            return Err(Stop::ClockReversed);
        }
        if let State::Driving {
            first_ms,
            expires_ms,
            ..
        } = self.state
        {
            if now - first_ms >= MAX_DRIVE_MS {
                return Err(Stop::DurationLimit);
            }
            if now >= expires_ms {
                return Err(Stop::LeaseExpired);
            }
        }
        if self.last.is_some_and(|(ms, _)| now - ms >= FEEDBACK_MS) {
            return Err(Stop::StaleFeedback);
        }
        if self.last.is_some() && now - self.changed_ms >= IMU_MS {
            return Err(Stop::FrozenImu);
        }
        if self.pending.is_some_and(|p| now - p.issued_ms >= REPLY_MS) {
            return Err(Stop::ExpiredReply);
        }
        if matches!(self.state, State::Preflight) && now - self.opened_ms >= PREFLIGHT_MS {
            return Err(Stop::PreflightTimeout);
        }
        Ok(())
    }

    fn observe(&mut self, f: Feedback) -> Result<(), Stop> {
        if !(1100..=1280).contains(&f.centivolts)
            || f.axes[5].unsigned_abs() >= 180
            || f.speeds_mps.iter().any(|v| !(-0.02..0.2).contains(v))
            || !f.odometers_cm.iter().all(|v| v.is_finite())
        {
            return Err(Stop::InvalidFeedback);
        }
        if !matches!(self.state, State::Driving { .. })
            && (f.speeds_mps != [0.; 2]
                || self
                    .last
                    .is_some_and(|(_, v)| v.odometers_cm != f.odometers_cm))
        {
            return Err(Stop::NotStationary);
        }
        if let Some((_, old)) = self.last {
            if f.axes != old.axes {
                self.changed_ms = self.now_ms;
                self.changes += 1;
            }
        } else {
            self.changed_ms = self.now_ms;
        }
        self.samples += 1;
        self.last = Some((self.now_ms, f));
        let first = *self.first_sample_ms.get_or_insert(self.now_ms);
        if self.state == State::Preflight
            && self.samples >= 7
            && self.changes >= 3
            && self.now_ms - first >= QUIET_MS
        {
            self.state = State::Ready;
        }
        Ok(())
    }

    fn prompt(&mut self) -> Option<Decision> {
        if self.pending.is_some() {
            return None;
        }
        let ticket = Ticket {
            session: self.session,
            turn: self.turn,
            issued_ms: self.now_ms,
        };
        let prompt = match self.state {
            State::Ready => Prompt::Arm { ticket },
            State::Armed => Prompt::Hold { ticket },
            State::Driving { last_ms, .. } if self.now_ms - last_ms >= MIN_INTERVAL_MS => {
                Prompt::Hold { ticket }
            }
            _ => return None,
        };
        self.turn += 1;
        self.pending = Some(ticket);
        Some(Decision::Prompt { prompt })
    }

    fn request(&mut self, request: Request) -> Result<Option<Decision>, Stop> {
        if request == Request::Release {
            return Err(Stop::Released);
        }
        let expected = self.pending.take().ok_or(Stop::UnexpectedReply)?;
        match (self.state, request) {
            (State::Ready, Request::Arm { ticket }) if ticket == expected => {
                self.state = State::Armed;
                Ok(None)
            }
            (State::Armed | State::Driving { .. }, Request::Hold { ticket })
                if ticket == expected =>
            {
                let first_ms = match self.state {
                    State::Driving { first_ms, .. } => first_ms,
                    _ => self.now_ms,
                };
                // A delayed reply consumes its own lifetime. Arrival never
                // restarts a full lease, and a burst cannot extend the cap.
                let expires_ms = ticket
                    .issued_ms
                    .saturating_add(LEASE_MS)
                    .min(first_ms.saturating_add(MAX_DRIVE_MS));
                if self.now_ms >= expires_ms {
                    return Err(Stop::LeaseExpired);
                }
                self.state = State::Driving {
                    first_ms,
                    last_ms: self.now_ms,
                    expires_ms,
                };
                Ok(Some(Decision::Forward {
                    issued_ms: self.now_ms,
                    expires_ms,
                }))
            }
            _ => Err(Stop::UnexpectedReply),
        }
    }
}
