//! Passive tap of the existing UART reader. The hub owns the only sender.
//! There is no subscription, device access, wake request or control output.
mod storage;
#[cfg(all(test, unix))]
mod tests;

use crate::log;
use mouse_brain::terrain::profiles::{Calibration, Clip, FlightRecorder};
use serde_json::{Value, json};
use std::{
    fs::File,
    io::{self, Read},
    path::{Path, PathBuf},
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicU64, Ordering::Relaxed},
        mpsc::{self, SyncSender},
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

const QUEUE: usize = 128;
const STUDY_LIMIT: u64 = 64 * 1024;

pub struct ImuFlightConfig {
    pub study: PathBuf,
    pub directory: PathBuf,
}

struct Sample {
    mono_ms: u64,
    raw: Option<String>,
    dropped_total: u64,
}

#[derive(Default)]
struct Counters {
    processed: AtomicU64,
    dropped: AtomicU64,
    pending: AtomicBool,
    saved: AtomicU64,
    errors: AtomicU64,
}

pub(super) struct Input {
    sender: SyncSender<Sample>,
    counters: Arc<Counters>,
    missing: u64,
}

impl Input {
    // Called under the sensor hub lock. Bound the copy even for a faulty
    // controller and never wait for the detector, storage or queue space.
    pub(super) fn offer(&mut self, mono_ms: u64, raw: Option<&str>) {
        let raw = raw.filter(|s| s.len() <= FlightRecorder::MAX_PACKET_BYTES);
        self.missing += u64::from(raw.is_none());
        let sample = Sample {
            mono_ms,
            raw: raw.map(str::to_owned),
            dropped_total: self.counters.dropped.load(Relaxed),
        };
        if self.sender.try_send(sample).is_err() {
            self.counters.dropped.fetch_add(1, Relaxed);
        }
    }

    pub(super) fn status(&self) -> Value {
        json!({
            "processed_total": self.counters.processed.load(Relaxed),
            "dropped_total": self.counters.dropped.load(Relaxed),
            "missing_raw_total": self.missing,
            "pending": self.counters.pending.load(Relaxed),
            "saved_total": self.counters.saved.load(Relaxed),
            "storage_errors_total": self.counters.errors.load(Relaxed),
        })
    }
}

impl ImuFlightConfig {
    pub(super) fn start(self, started_unix_s: u64) -> io::Result<(Input, JoinHandle<()>)> {
        if !cfg!(unix) {
            return Err(io::Error::new(
                io::ErrorKind::Unsupported,
                "private IMU storage requires Unix",
            ));
        }
        if !self.study.metadata()?.is_file() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "IMU study must be a regular file",
            ));
        }
        let mut bytes = Vec::new();
        File::open(self.study)?
            .take(STUDY_LIMIT + 1)
            .read_to_end(&mut bytes)?;
        if bytes.len() as u64 > STUDY_LIMIT {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "IMU study exceeds 64 KiB",
            ));
        }
        let study: Calibration = serde_json::from_slice(&bytes)
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "invalid IMU study JSON"))?;
        let models = study
            .fit()
            .map_err(|e| io::Error::new(io::ErrorKind::InvalidInput, e))?;
        let (input, receiver) = channel();
        let counters = Arc::clone(&input.counters);
        let dir = self.directory.join("imu-flight-v1");
        let worker = thread::Builder::new()
            .name("imu-flight".into())
            .spawn(move || {
                record(
                    receiver,
                    FlightRecorder::new(models),
                    &dir,
                    started_unix_s,
                    &counters,
                );
            })?;
        Ok((input, worker))
    }
}

fn channel() -> (Input, mpsc::Receiver<Sample>) {
    let (sender, receiver) = mpsc::sync_channel::<Sample>(QUEUE);
    let counters = Arc::new(Counters::default());
    let input = Input {
        sender,
        counters,
        missing: 0,
    };
    (input, receiver)
}

fn record(
    receiver: impl IntoIterator<Item = Sample>,
    mut recorder: FlightRecorder,
    dir: &Path,
    started_unix_s: u64,
    counters: &Counters,
) {
    let mut dropped = 0;
    let error = |e: io::Error| {
        let n = counters.errors.fetch_add(1, Relaxed) + 1;
        if n.is_power_of_two() {
            log::warn(
                "imu-flight",
                &format!("storage failure #{} ({:?})", n, e.kind()),
            );
        }
    };
    // Probe the destination even if the first trigger is days away.
    // A broken or temporarily missing disk must not stop the daemon.
    if let Err(e) = storage::prepare(dir) {
        error(e);
    }
    let save = |clip: Clip, dropped| match storage::save(dir, started_unix_s, dropped, &clip) {
        Ok(()) => {
            counters.saved.fetch_add(1, Relaxed);
        }
        Err(e) => error(e),
    };
    for sample in receiver {
        if dropped != sample.dropped_total {
            dropped = sample.dropped_total;
            // Make even a short queue overrun explicit in the clip.
            // Keep the prior identity, but require two fresh windows.
            if let Some(clip) = recorder.observe(sample.mono_ms, None) {
                save(clip, dropped);
            }
        }
        if let Some(clip) = recorder.observe(sample.mono_ms, sample.raw.as_deref()) {
            save(clip, dropped);
        }
        counters.pending.store(recorder.is_pending(), Relaxed);
        counters.processed.fetch_add(1, Relaxed);
    }
    if let Some(clip) = recorder.finish() {
        save(clip, counters.dropped.load(Relaxed));
    }
    counters.pending.store(false, Relaxed);
}

// Stop the recorder after the UART shutdown stop and USB restore. A disk
// hang must not prevent a service restart. Only complete files are published.
pub(super) fn finish(worker: JoinHandle<()>) {
    let deadline = Instant::now() + Duration::from_secs(1);
    while !worker.is_finished() {
        if Instant::now() >= deadline {
            log::warn("imu-flight", "timed out draining recorder on shutdown");
            return;
        }
        thread::sleep(Duration::from_millis(5));
    }
    if worker.join().is_err() {
        log::warn("imu-flight", "recorder worker exited unexpectedly");
    }
}
