//! Quiet, level-filtered operational logging for `moused` with native systemd journald
//! severity prefixes (`<3>` err, `<4>` warn, `<6>` info, `<7>` debug) and rate limiting.
//!
//! High-rate sensor frames (10 Hz LiDAR, 20 Hz ESP32, 15 s metrics scrapes) must never
//! be logged here; this channel is reserved for startup/shutdown, discrete state
//! transitions, rate-limited faults, and the periodic status heartbeat.

use serde::Serialize;
use std::collections::VecDeque;
use std::io::{self, Write};
use std::sync::atomic::{AtomicU8, Ordering};
use std::sync::{Mutex, OnceLock};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const MAX_RETAINED_LOGS: usize = 500;

#[derive(Clone, Debug, Serialize)]
pub struct LogEntry {
    pub seq: u64,
    pub unix_s: u64,
    pub level: String,
    pub subsystem: String,
    pub message: String,
}

#[derive(Default)]
struct LogRing {
    next_seq: u64,
    entries: VecDeque<LogEntry>,
}

static LOG_RING: OnceLock<Mutex<LogRing>> = OnceLock::new();

fn log_ring() -> &'static Mutex<LogRing> {
    LOG_RING.get_or_init(|| Mutex::new(LogRing::default()))
}

fn push_ring(level: LogLevel, subsystem: &str, msg: &str) {
    let unix_s = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    if let Ok(mut ring) = log_ring().lock() {
        ring.next_seq += 1;
        let seq = ring.next_seq;
        if ring.entries.len() >= MAX_RETAINED_LOGS {
            ring.entries.pop_front();
        }
        ring.entries.push_back(LogEntry {
            seq,
            unix_s,
            level: level.as_str().to_owned(),
            subsystem: subsystem.to_owned(),
            message: msg.to_owned(),
        });
    }
}

/// Return recent in-memory daemon log entries, optionally filtered to `seq > since_seq`
/// and capped to the newest `limit` entries.
pub fn recent_entries(since_seq: Option<u64>, limit: usize) -> Vec<LogEntry> {
    let cap = limit.clamp(1, MAX_RETAINED_LOGS);
    let Ok(ring) = log_ring().lock() else {
        return Vec::new();
    };
    let filtered: Vec<LogEntry> = ring
        .entries
        .iter()
        .filter(|e| since_seq.is_none_or(|s| e.seq > s))
        .cloned()
        .collect();
    if filtered.len() > cap {
        filtered[filtered.len() - cap..].to_vec()
    } else {
        filtered
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
pub enum LogLevel {
    Error = 1,
    Warn = 2,
    Info = 3,
    Debug = 4,
}

impl LogLevel {
    pub fn parse(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "error" | "err" => Some(Self::Error),
            "warn" | "warning" => Some(Self::Warn),
            "info" => Some(Self::Info),
            "debug" => Some(Self::Debug),
            _ => None,
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Error => "error",
            Self::Warn => "warn",
            Self::Info => "info",
            Self::Debug => "debug",
        }
    }

    fn sd_prefix(self) -> &'static str {
        match self {
            Self::Error => "<3>",
            Self::Warn => "<4>",
            Self::Info => "<6>",
            Self::Debug => "<7>",
        }
    }

    fn tag(self) -> &'static str {
        match self {
            Self::Error => "ERROR",
            Self::Warn => "WARN",
            Self::Info => "INFO",
            Self::Debug => "DEBUG",
        }
    }
}

static MAX_LEVEL: AtomicU8 = AtomicU8::new(LogLevel::Info as u8);
static USE_SD_PREFIX: AtomicU8 = AtomicU8::new(0);

/// Initialize logging level (CLI override > `MOUSE_LOG` env > `info`) and detect
/// whether stderr is attached to systemd's journal (`JOURNAL_STREAM`).
pub fn init(cli_level: Option<LogLevel>) {
    let level = cli_level
        .or_else(|| {
            std::env::var("MOUSE_LOG")
                .ok()
                .and_then(|v| LogLevel::parse(&v))
        })
        .unwrap_or(LogLevel::Info);
    MAX_LEVEL.store(level as u8, Ordering::Relaxed);
    let sd = u8::from(std::env::var_os("JOURNAL_STREAM").is_some());
    USE_SD_PREFIX.store(sd, Ordering::Relaxed);
}

pub fn max_level() -> LogLevel {
    match MAX_LEVEL.load(Ordering::Relaxed) {
        1 => LogLevel::Error,
        2 => LogLevel::Warn,
        4 => LogLevel::Debug,
        _ => LogLevel::Info,
    }
}

pub fn enabled(level: LogLevel) -> bool {
    (level as u8) <= MAX_LEVEL.load(Ordering::Relaxed)
}

pub fn format_line(level: LogLevel, subsystem: &str, msg: &str, sd_prefix: bool) -> String {
    if sd_prefix {
        format!("{}[{subsystem}] {msg}", level.sd_prefix())
    } else {
        format!("[{}][{subsystem}] {msg}", level.tag())
    }
}

pub fn log(level: LogLevel, subsystem: &str, msg: &str) {
    if !enabled(level) {
        return;
    }
    push_ring(level, subsystem, msg);
    let sd = USE_SD_PREFIX.load(Ordering::Relaxed) != 0;
    let line = format_line(level, subsystem, msg, sd);
    let mut stderr = io::stderr().lock();
    let _ = writeln!(stderr, "{line}");
}

pub fn error(subsystem: &str, msg: &str) {
    log(LogLevel::Error, subsystem, msg);
}

pub fn warn(subsystem: &str, msg: &str) {
    log(LogLevel::Warn, subsystem, msg);
}

pub fn info(subsystem: &str, msg: &str) {
    log(LogLevel::Info, subsystem, msg);
}

pub fn debug(subsystem: &str, msg: &str) {
    log(LogLevel::Debug, subsystem, msg);
}

/// Coalesces repeated fault counts (such as CRC or deadline spikes) so noisy hardware
/// conditions emit at most one warning per `min_interval` with the accumulated delta.
pub struct RateLimitedCounter {
    min_interval: Duration,
    last_emit: Option<Instant>,
    last_reported_total: u64,
}

impl RateLimitedCounter {
    pub fn new(min_interval: Duration) -> Self {
        Self {
            min_interval,
            last_emit: None,
            last_reported_total: 0,
        }
    }

    /// Returns `Some(delta)` when `total` increased and the rate-limit interval elapsed.
    pub fn check(&mut self, now: Instant, total: u64) -> Option<u64> {
        let delta = total.saturating_sub(self.last_reported_total);
        if delta == 0 {
            return None;
        }
        if self
            .last_emit
            .is_some_and(|prev| now.saturating_duration_since(prev) < self.min_interval)
        {
            return None;
        }
        self.last_emit = Some(now);
        self.last_reported_total = total;
        Some(delta)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_levels_and_formats_systemd_vs_terminal_lines() {
        assert_eq!(LogLevel::parse("ERROR"), Some(LogLevel::Error));
        assert_eq!(LogLevel::parse("warning"), Some(LogLevel::Warn));
        assert_eq!(LogLevel::parse("info"), Some(LogLevel::Info));
        assert_eq!(LogLevel::parse("debug"), Some(LogLevel::Debug));
        assert_eq!(LogLevel::parse("trace"), None);

        assert_eq!(
            format_line(LogLevel::Warn, "power", "battery low 10.55V", true),
            "<4>[power] battery low 10.55V"
        );
        assert_eq!(
            format_line(LogLevel::Info, "status", "v=12.00V", false),
            "[INFO][status] v=12.00V"
        );
    }

    #[test]
    fn rate_limited_counter_coalesces_bursts() {
        let mut rl = RateLimitedCounter::new(Duration::from_secs(60));
        let t0 = Instant::now();
        assert_eq!(rl.check(t0, 0), None);
        assert_eq!(rl.check(t0, 3), Some(3));
        // Burst within 60 s is held back rather than spamming the journal.
        assert_eq!(rl.check(t0 + Duration::from_secs(10), 12), None);
        assert_eq!(rl.check(t0 + Duration::from_secs(59), 20), None);
        // After 60 s, reports the coalesced delta (20 - 3 = 17).
        assert_eq!(rl.check(t0 + Duration::from_secs(60), 20), Some(17));
        assert_eq!(rl.check(t0 + Duration::from_secs(120), 20), None);
    }
}
