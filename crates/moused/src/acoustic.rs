//! Live opt-in USB audio capture and real-time Hann STFT feature extraction for `moused` (#25 Phase 2).
//!
//! Uses `arecord` raw PCM streaming with `libc::poll` over stdout/stderr so `moused`
//! stays a zero-C-dependency static ARM64 musl binary while detecting ALSA xruns and
//! negotiated format mismatches in real time, running preallocated FFTs outside the
//! hub mutex, and publishing causal `mouse.acoustic.features.v1` observations into
//! `mouse-brain`.

use std::fmt::Write as _;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};
#[cfg(unix)]
use std::{
    io::{self, Read},
    os::fd::AsRawFd,
    process::{Child, Command, Stdio},
};

use mouse_brain::acoustic::{
    AcousticBaseline, AcousticChannelMode, AcousticDelta, AcousticExtractor,
    AcousticExtractorConfig, DEFAULT_WINDOW_SAMPLES,
};
use mouse_brain::sensors::{AcousticFeatures, CAMERA_MIC, CHASSIS_MIC};
use serde::Serialize;

pub const DEFAULT_ACOUSTIC_RATE_HZ: u32 = 48_000;
pub const DEFAULT_ACOUSTIC_CHANNELS: u16 = 2;
pub const DEFAULT_ACOUSTIC_DISCARD_MS: u64 = 150;
pub const DEFAULT_ACOUSTIC_WINDOW: usize = DEFAULT_WINDOW_SAMPLES;

const ARECORD_PERIOD_US: u64 = 20_000;
const ARECORD_BUFFER_US: u64 = 200_000;
const ACOUSTIC_UNCERTAINTY_MS: u32 = 25;
const RECONNECT_BACKOFF_MS: u64 = 2_000;
const MAX_PCM_BUFFER_MULTIPLIER: usize = 32;
#[cfg(unix)]
const MAX_STDERR_LINE_BUF: usize = 4096;
#[cfg(unix)]
const MAX_CMD_STDERR_BYTES: usize = 1024;
#[cfg(unix)]
const DEFAULT_STALL_TIMEOUT_MS: u64 = 3_000;

/// Runtime configuration for opt-in live acoustic capture in `moused`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AcousticConfig {
    pub device: String,
    pub sample_rate_hz: u32,
    pub channels: u16,
    pub window_samples: usize,
    pub channel_mode: AcousticChannelMode,
    pub gain_pct: Option<u8>,
    pub discard_initial_ms: u64,
}

impl AcousticConfig {
    pub fn new(device: impl Into<String>) -> Self {
        Self {
            device: device.into(),
            sample_rate_hz: DEFAULT_ACOUSTIC_RATE_HZ,
            channels: DEFAULT_ACOUSTIC_CHANNELS,
            window_samples: DEFAULT_ACOUSTIC_WINDOW,
            channel_mode: AcousticChannelMode::Auto,
            gain_pct: None,
            discard_initial_ms: DEFAULT_ACOUSTIC_DISCARD_MS,
        }
    }

    /// Map an ALSA device name to a canonical `mouse-brain` sensor ID and physical frame.
    pub fn sensor_id_and_frame(&self) -> (&'static str, &'static str) {
        let hint = self.device.to_ascii_lowercase();
        if hint.contains("camera") {
            (CAMERA_MIC, "gimbal_camera_mic")
        } else if hint.contains("device") {
            (CHASSIS_MIC, "chassis_audio_hat")
        } else {
            ("audio_mic", "usb_audio_mic")
        }
    }

    /// Extract a safe ALSA card identifier from `hw:CARD=Camera,DEV=0` or `hw:0,0`.
    pub fn alsa_card_name(&self) -> Option<String> {
        let dev = self.device.trim();
        let candidate = if let Some(idx) = dev.find("CARD=") {
            let rest = &dev[idx + 5..];
            rest.split(',').next().unwrap_or("")
        } else if let Some(rest) = dev
            .strip_prefix("hw:")
            .or_else(|| dev.strip_prefix("plughw:"))
        {
            let tok = rest.split(',').next().unwrap_or("");
            if !tok.is_empty() && tok.bytes().all(|b| b.is_ascii_digit()) {
                tok
            } else {
                ""
            }
        } else {
            ""
        };
        if !candidate.is_empty()
            && candidate.len() <= 32
            && candidate
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'-'))
        {
            Some(candidate.to_owned())
        } else {
            None
        }
    }

    pub fn validate(&self) -> Result<(), String> {
        if self.device.trim().is_empty() {
            return Err("acoustic device must not be empty".to_owned());
        }
        if !(8_000..=96_000).contains(&self.sample_rate_hz) {
            return Err("acoustic sample rate must be within 8000..=96000 Hz".to_owned());
        }
        if self.channels == 0 || self.channels > 2 {
            return Err("acoustic channels must be 1 or 2".to_owned());
        }
        if self.channels == 1 && self.channel_mode == AcousticChannelMode::Right {
            return Err("acoustic channel 'right' requires 2 capture channels".to_owned());
        }
        if self.window_samples < 64 || !self.window_samples.is_power_of_two() {
            return Err("acoustic window_samples must be a power of two >= 64".to_owned());
        }
        if let Some(g) = self.gain_pct
            && g > 100
        {
            return Err("acoustic gain_pct must be within 0..=100".to_owned());
        }
        Ok(())
    }
}

/// One causally timestamped acoustic feature frame emitted by the capture/DSP worker.
#[derive(Clone, Debug)]
pub struct AcousticFrameEvent {
    pub seq: u64,
    pub sensor: String,
    pub physical_frame: String,
    pub calibration: String,
    pub captured_ms: u64,
    pub available_ms: u64,
    pub uncertainty_ms: Option<u32>,
    pub valid: bool,
    pub features: AcousticFeatures,
    pub dsp_us: u64,
    pub discontinuity: bool,
}

/// Lifecycle/health notifications sent from the capture worker to `HubState`.
#[derive(Clone, Debug)]
pub enum AcousticWorkerEvent {
    Connected,
    Standby,
    Xrun { message: String },
    Disconnected { error: String },
}

/// Pure stateful PCM chunk framer + causal sample-index timestamp estimator + preallocated STFT extractor.
///
/// Decoupled from OS pipes so both live `arecord` capture and deterministic unit/daemon
/// tests exercise the exact same framing, startup discard, xrun/gap handling, and DSP path.
pub struct AcousticPcmPump {
    cfg: AcousticConfig,
    sensor: String,
    physical_frame: String,
    extractor: AcousticExtractor,
    seq: u64,
    frame_bytes: usize,
    window_bytes: usize,
    gap_threshold_ns: u64,
    discard_remaining_bytes: usize,
    align_skip_bytes: usize,
    pcm_buf: Vec<u8>,
    session_origin_ns: Option<u64>,
    first_fragment_ns: Option<u64>,
    session_emitted_frames: u64,
    last_ingest_avail_ms: u64,
    last_ingest_now_ns: u64,
    prev_captured_ms: u64,
    prev_available_ms: u64,
    pending_discontinuity: bool,
}

impl AcousticPcmPump {
    pub fn new(cfg: AcousticConfig) -> Result<Self, String> {
        cfg.validate()?;
        let (sensor, physical_frame) = cfg.sensor_id_and_frame();
        let extractor = AcousticExtractor::new(AcousticExtractorConfig {
            sample_rate_hz: cfg.sample_rate_hz,
            channels: cfg.channels,
            window_samples: cfg.window_samples,
            hop_samples: cfg.window_samples,
            channel_mode: cfg.channel_mode,
        })
        .map_err(|e| format!("acoustic extractor init: {e}"))?;
        let frame_bytes = usize::from(cfg.channels) * 2;
        let window_bytes = cfg.window_samples * frame_bytes;
        let window_dur_ns =
            ((cfg.window_samples as u128 * 1_000_000_000) / u128::from(cfg.sample_rate_hz)) as u64;
        let gap_threshold_ns = (window_dur_ns * 4).max(80_000_000);
        let mut pump = Self {
            cfg,
            sensor: sensor.to_owned(),
            physical_frame: physical_frame.to_owned(),
            extractor,
            seq: 0,
            frame_bytes,
            window_bytes,
            gap_threshold_ns,
            discard_remaining_bytes: 0,
            align_skip_bytes: 0,
            pcm_buf: Vec::with_capacity(window_bytes * 4),
            session_origin_ns: None,
            first_fragment_ns: None,
            session_emitted_frames: 0,
            last_ingest_avail_ms: 0,
            last_ingest_now_ns: 0,
            prev_captured_ms: 0,
            prev_available_ms: 0,
            pending_discontinuity: false,
        };
        pump.on_stream_open();
        Ok(pump)
    }

    pub fn has_window(&self) -> bool {
        self.pcm_buf.len() >= self.window_bytes
    }

    pub fn buffered_bytes(&self) -> usize {
        self.pcm_buf.len()
    }

    pub fn max_buffer_bytes(&self) -> usize {
        self.window_bytes * MAX_PCM_BUFFER_MULTIPLIER
    }

    fn frames_to_ns(&self, frames: u64) -> u64 {
        ((u128::from(frames) * 1_000_000_000) / u128::from(self.cfg.sample_rate_hz)) as u64
    }

    fn mark_discontinuity_keep_buf(&mut self) {
        self.pending_discontinuity = true;
        self.extractor.reset_continuity();
        self.session_origin_ns = None;
        self.first_fragment_ns = None;
        self.session_emitted_frames = 0;
    }

    /// Account for `count` raw PCM bytes discarded directly from the capture stream after a
    /// wall-clock gap so subsequent reads resume on an exact interleaved sample-frame boundary.
    pub fn note_discarded_bytes(&mut self, count: usize) {
        if count == 0 {
            return;
        }
        let rem = count % self.frame_bytes;
        self.align_skip_bytes = (self.align_skip_bytes + self.frame_bytes - rem) % self.frame_bytes;
    }

    /// Reset framing and startup DC-pop discard on each new ALSA open/reconnect.
    pub fn on_stream_open(&mut self) {
        let discard_frames =
            ((u64::from(self.cfg.sample_rate_hz) * self.cfg.discard_initial_ms) / 1000) as usize;
        self.discard_remaining_bytes = discard_frames * self.frame_bytes;
        self.align_skip_bytes = 0;
        self.pcm_buf.clear();
        self.session_origin_ns = None;
        self.first_fragment_ns = None;
        self.session_emitted_frames = 0;
        self.extractor.reset_continuity();
        // If reconnecting mid-run after frames were already published (or after an xrun),
        // preserve the discontinuity flag so the first post-restart window resets downstream.
        if self.seq > 0 {
            self.pending_discontinuity = true;
        }
    }

    /// Record an explicit ALSA xrun reported on stderr.
    ///
    /// Because independent stdout/stderr pipes cannot locate the exact byte boundary inside
    /// queued PCM, conservatively discard ambiguous buffered bytes so pre-gap and post-gap
    /// samples are never stitched into a valid window.
    pub fn note_xrun(&mut self) {
        self.align_skip_bytes = 0;
        self.pcm_buf.clear();
        self.mark_discontinuity_keep_buf();
    }

    /// Ingest one complete immediately-available batch of raw interleaved `S16_LE` bytes
    /// arriving at daemon monotonic `(now_ms, now_ns)` and anchor the sample-index clock
    /// across the entire received backlog before popping any complete windows.
    ///
    /// Returns `true` when a wall-clock discontinuity was detected and the ambiguous
    /// `[pcm_buf || bytes]` backlog was conservatively discarded (preserving sample-frame
    /// alignment); callers reading from an OS pipe should also flush any remaining
    /// immediately-available pipe backlog via [`Self::note_discarded_bytes`].
    pub fn ingest_bytes(&mut self, bytes: &[u8], now_ms: u64, now_ns: u64) -> bool {
        if bytes.is_empty() {
            return false;
        }
        let mut slice = bytes;
        if self.discard_remaining_bytes > 0 {
            let drop_n = self.discard_remaining_bytes.min(slice.len());
            self.discard_remaining_bytes -= drop_n;
            slice = &slice[drop_n..];
            if slice.is_empty() {
                return false;
            }
        }
        if self.align_skip_bytes > 0 {
            let drop_n = self.align_skip_bytes.min(slice.len());
            self.align_skip_bytes -= drop_n;
            slice = &slice[drop_n..];
            if slice.is_empty() {
                return false;
            }
        }

        // Detect wall-clock gaps BEFORE extending `pcm_buf`: if a gap occurs (including
        // after an initial sub-frame fragment), neither `pcm_buf` nor the incoming pipe
        // batch `slice` can be assumed to lie strictly on one side of the missing samples.
        // Conservatively discard BOTH `[pcm_buf || slice]` while tracking exact sample-frame
        // alignment so pre-gap and post-gap PCM are never spliced into a valid window and
        // `pending_discontinuity` lands on the first fresh post-gap window.
        let total_after_bytes = self.pcm_buf.len() + slice.len();
        let total_after_frames = self
            .session_emitted_frames
            .saturating_add((total_after_bytes / self.frame_bytes) as u64);
        let wall_gap = match (self.session_origin_ns, self.first_fragment_ns) {
            (Some(orig), _) => {
                let expected_end_ns = orig.saturating_add(self.frames_to_ns(total_after_frames));
                now_ns > expected_end_ns.saturating_add(self.gap_threshold_ns)
            }
            (None, Some(frag_ns)) => {
                let expected_end_ns = frag_ns.saturating_add(self.frames_to_ns(total_after_frames));
                now_ns > expected_end_ns.saturating_add(self.gap_threshold_ns)
            }
            (None, None) => false,
        };
        if wall_gap {
            self.pcm_buf.clear();
            self.mark_discontinuity_keep_buf();
            self.note_discarded_bytes(total_after_bytes);
            return true;
        }

        // Bounded memory protection: compute a true frame-aligned suffix over the logical
        // concatenation [pcm_buf || slice] so partial old bytes are never spliced into later
        // sample frames, and mark a causal discontinuity.
        let max_buf = self.max_buffer_bytes();
        let total_len = self.pcm_buf.len() + slice.len();
        if total_len > max_buf {
            let need_drop = total_len - max_buf;
            let drop_total = need_drop.div_ceil(self.frame_bytes) * self.frame_bytes;
            if drop_total < self.pcm_buf.len() {
                self.pcm_buf.drain(..drop_total);
            } else {
                let skip_in_slice = drop_total - self.pcm_buf.len();
                self.pcm_buf.clear();
                if skip_in_slice >= slice.len() {
                    self.align_skip_bytes = skip_in_slice - slice.len();
                    self.mark_discontinuity_keep_buf();
                    return false;
                }
                slice = &slice[skip_in_slice..];
            }
            self.mark_discontinuity_keep_buf();
        }
        self.pcm_buf.extend_from_slice(slice);

        // Track exact received sample frames (including any partial-window tail) so
        // capture timestamps reflect actual sample indices and gaps are detected even
        // before the first complete frame or window finishes.
        let buffered_frames = (self.pcm_buf.len() / self.frame_bytes) as u64;
        let frames_now = self.session_emitted_frames.saturating_add(buffered_frames);
        if frames_now == 0 {
            self.first_fragment_ns.get_or_insert(now_ns);
            return false;
        }
        self.first_fragment_ns = None;
        let total_dur_ns = self.frames_to_ns(frames_now);
        let origin_ns = match self.session_origin_ns {
            Some(orig) => {
                let expected_end_ns = orig.saturating_add(total_dur_ns);
                if expected_end_ns > now_ns {
                    // Tight upper-bound clock tracking: never let nominal audio clock drift ahead of wall.
                    now_ns.saturating_sub(total_dur_ns)
                } else {
                    orig
                }
            }
            None => {
                self.session_emitted_frames = 0;
                now_ns.saturating_sub(self.frames_to_ns(buffered_frames))
            }
        };
        self.session_origin_ns = Some(origin_ns);
        self.last_ingest_avail_ms = now_ms.max(self.prev_available_ms);
        self.last_ingest_now_ns = now_ns;
        false
    }

    /// Pop and process the next complete analysis window from the buffered backlog.
    pub fn pop_next_window(&mut self) -> Option<AcousticFrameEvent> {
        if self.pcm_buf.len() < self.window_bytes {
            return None;
        }
        let origin_ns = self.session_origin_ns.unwrap_or(self.last_ingest_now_ns);
        let avail_ms = self.last_ingest_avail_ms.max(self.prev_available_ms);
        let win_samples = self.cfg.window_samples as u64;
        self.session_emitted_frames = self.session_emitted_frames.saturating_add(win_samples);
        let nominal_end_ns =
            origin_ns.saturating_add(self.frames_to_ns(self.session_emitted_frames));
        let discontinuity = std::mem::take(&mut self.pending_discontinuity);
        let t0 = Instant::now();
        let features = match self
            .extractor
            .process_interleaved_s16le(&self.pcm_buf[..self.window_bytes], discontinuity)
        {
            Ok(f) => f,
            Err(_) => {
                self.pcm_buf.drain(..self.window_bytes);
                return None;
            }
        };
        let dsp_us = t0.elapsed().as_micros() as u64;
        self.pcm_buf.drain(..self.window_bytes);

        let captured_ms = (nominal_end_ns.min(self.last_ingest_now_ns) / 1_000_000)
            .min(avail_ms)
            .max(self.prev_captured_ms);
        self.prev_captured_ms = captured_ms;
        self.prev_available_ms = avail_ms;
        self.seq += 1;
        let calibration = self.extractor.calibration_string_or_default();
        let valid = !discontinuity && !features.clipped;

        Some(AcousticFrameEvent {
            seq: self.seq,
            sensor: self.sensor.clone(),
            physical_frame: self.physical_frame.clone(),
            calibration,
            captured_ms,
            available_ms: avail_ms,
            uncertainty_ms: Some(ACOUSTIC_UNCERTAINTY_MS),
            valid,
            features,
            dsp_us,
            discontinuity,
        })
    }

    /// Feed newly read raw interleaved `S16_LE` bytes arriving at daemon monotonic `(now_ms, now_ns)`
    /// and return all complete windows ready for emission.
    pub fn push_bytes(
        &mut self,
        bytes: &[u8],
        now_ms: u64,
        now_ns: u64,
    ) -> Vec<AcousticFrameEvent> {
        self.ingest_bytes(bytes, now_ms, now_ns);
        let mut out = Vec::new();
        while let Some(frame) = self.pop_next_window() {
            out.push(frame);
        }
        out
    }
}

/// Compact JSON summary of live acoustic state exposed on `GET /status` and `GET /devices`.
#[derive(Clone, Debug, Serialize)]
pub struct AcousticStatusSnapshot {
    pub device: String,
    pub sensor: String,
    pub state: &'static str,
    pub connected: bool,
    pub sample_rate_hz: u32,
    pub channels: u16,
    pub opens_total: u64,
    pub disconnects_total: u64,
    pub frames_total: u64,
    pub valid_frames_total: u64,
    pub clipped_frames_total: u64,
    pub xruns_total: u64,
    pub discontinuities_total: u64,
    pub dsp_us_ema: f64,
    pub dsp_us_max: u64,
    pub baseline_ready: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub baseline_rms_dbfs: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub age_ms: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub last_error: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub latest: Option<AcousticFeatures>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub delta: Option<AcousticDelta>,
}

/// Hub-side acoustic health, causal stationary-idle baseline, and DSP metrics tracker.
pub struct AcousticTracker {
    device: String,
    sensor: String,
    sample_rate_hz: u32,
    channels: u16,
    state: &'static str,
    connected: bool,
    opens_total: u64,
    disconnects_total: u64,
    frames_total: u64,
    valid_frames_total: u64,
    clipped_frames_total: u64,
    xruns_total: u64,
    discontinuities_total: u64,
    dsp_us_ema: f64,
    dsp_us_max: u64,
    last_mono_ms: Option<u64>,
    last_error: Option<String>,
    baseline: AcousticBaseline,
    latest: Option<AcousticFeatures>,
    latest_delta: Option<AcousticDelta>,
}

impl AcousticTracker {
    pub fn new(cfg: &AcousticConfig) -> Self {
        let (sensor, _) = cfg.sensor_id_and_frame();
        Self {
            device: cfg.device.clone(),
            sensor: sensor.to_owned(),
            sample_rate_hz: cfg.sample_rate_hz,
            channels: cfg.channels,
            state: "starting",
            connected: false,
            opens_total: 0,
            disconnects_total: 0,
            frames_total: 0,
            valid_frames_total: 0,
            clipped_frames_total: 0,
            xruns_total: 0,
            discontinuities_total: 0,
            dsp_us_ema: 0.0,
            dsp_us_max: 0,
            last_mono_ms: None,
            last_error: None,
            baseline: AcousticBaseline::default(),
            latest: None,
            latest_delta: None,
        }
    }

    pub fn observe_worker_event(&mut self, ev: &AcousticWorkerEvent) {
        match ev {
            AcousticWorkerEvent::Connected => {
                self.opens_total += 1;
                self.connected = true;
                self.state = "running";
                self.last_error = None;
            }
            AcousticWorkerEvent::Standby => {
                self.connected = false;
                self.state = "standby";
                self.last_error = None;
            }
            AcousticWorkerEvent::Xrun { message } => {
                self.xruns_total += 1;
                self.last_error = Some(message.clone());
            }
            AcousticWorkerEvent::Disconnected { error } => {
                if self.connected {
                    self.disconnects_total += 1;
                }
                self.connected = false;
                self.state = "reconnecting";
                self.last_error = Some(error.clone());
            }
        }
    }

    /// Record one newly published acoustic frame and compute causal baseline deltas.
    ///
    /// `verified_stationary` must only be `true` when fresh wheel telemetry and the motion
    /// supervisor confirm the entire captured window fell inside verified rest.
    /// `gimbal_idle` must only be `true` when the entire captured window started after any
    /// gimbal settle window; frames captured during gimbal motion suppress `transient` cues
    /// and never update the stationary-idle baseline.
    pub fn observe_frame(
        &mut self,
        frame: &AcousticFrameEvent,
        verified_stationary: bool,
        gimbal_idle: bool,
    ) -> Option<AcousticDelta> {
        self.connected = true;
        self.state = "running";
        self.frames_total += 1;
        if frame.valid {
            self.valid_frames_total += 1;
        }
        if frame.features.clipped {
            self.clipped_frames_total += 1;
        }
        if frame.discontinuity {
            self.discontinuities_total += 1;
        }
        let dsp = frame.dsp_us as f64;
        if self.frames_total == 1 {
            self.dsp_us_ema = dsp;
        } else {
            self.dsp_us_ema = 0.9 * self.dsp_us_ema + 0.1 * dsp;
        }
        self.dsp_us_max = self.dsp_us_max.max(frame.dsp_us);
        self.last_mono_ms = Some(frame.available_ms);

        // Strictly causal baseline comparison: compare against the baseline BEFORE
        // incorporating this frame, only update during verified stationary + gimbal-idle
        // capture windows, and suppress false transient triggers during gimbal sweeps.
        let delta = if frame.valid {
            let d = self.baseline.compare(&frame.features).map(|mut delta| {
                if !gimbal_idle {
                    delta.transient = false;
                }
                delta
            });
            if verified_stationary && gimbal_idle {
                self.baseline.observe_idle(&frame.features);
            }
            d
        } else {
            None
        };
        self.latest = Some(frame.features.clone());
        self.latest_delta = delta;
        delta
    }

    pub fn snapshot(&self, now_ms: u64) -> AcousticStatusSnapshot {
        AcousticStatusSnapshot {
            device: self.device.clone(),
            sensor: self.sensor.clone(),
            state: self.state,
            connected: self.connected,
            sample_rate_hz: self.sample_rate_hz,
            channels: self.channels,
            opens_total: self.opens_total,
            disconnects_total: self.disconnects_total,
            frames_total: self.frames_total,
            valid_frames_total: self.valid_frames_total,
            clipped_frames_total: self.clipped_frames_total,
            xruns_total: self.xruns_total,
            discontinuities_total: self.discontinuities_total,
            dsp_us_ema: (self.dsp_us_ema * 10.0).round() / 10.0,
            dsp_us_max: self.dsp_us_max,
            baseline_ready: self.baseline.is_ready(),
            baseline_rms_dbfs: self.baseline.baseline_rms_dbfs(),
            age_ms: self.last_mono_ms.map(|ts| now_ms.saturating_sub(ts)),
            last_error: self.last_error.clone(),
            latest: self.latest.clone(),
            delta: self.latest_delta,
        }
    }

    pub fn write_prometheus_metrics(&self, out: &mut String) {
        let _ = writeln!(
            out,
            "# HELP mouse_acoustic_connected 1 when live USB acoustic capture is active."
        );
        let _ = writeln!(out, "# TYPE mouse_acoustic_connected gauge");
        let _ = writeln!(
            out,
            "mouse_acoustic_connected {}",
            if self.connected { 1 } else { 0 }
        );
        let _ = writeln!(
            out,
            "# HELP mouse_acoustic_frames_total Total live acoustic STFT frames processed."
        );
        let _ = writeln!(out, "# TYPE mouse_acoustic_frames_total counter");
        let _ = writeln!(out, "mouse_acoustic_frames_total {}", self.frames_total);
        let _ = writeln!(
            out,
            "# HELP mouse_acoustic_clipped_frames_total Total clipped live acoustic frames."
        );
        let _ = writeln!(out, "# TYPE mouse_acoustic_clipped_frames_total counter");
        let _ = writeln!(
            out,
            "mouse_acoustic_clipped_frames_total {}",
            self.clipped_frames_total
        );
        let _ = writeln!(
            out,
            "# HELP mouse_acoustic_xruns_total Total ALSA capture xruns detected."
        );
        let _ = writeln!(out, "# TYPE mouse_acoustic_xruns_total counter");
        let _ = writeln!(out, "mouse_acoustic_xruns_total {}", self.xruns_total);
        let _ = writeln!(
            out,
            "# HELP mouse_acoustic_dsp_microseconds Exponential moving average STFT processing time per frame in microseconds."
        );
        let _ = writeln!(out, "# TYPE mouse_acoustic_dsp_microseconds gauge");
        let _ = writeln!(
            out,
            "mouse_acoustic_dsp_microseconds {:.1}",
            self.dsp_us_ema
        );
        let _ = writeln!(
            out,
            "# HELP mouse_acoustic_dsp_max_microseconds Peak STFT processing time per frame in microseconds."
        );
        let _ = writeln!(out, "# TYPE mouse_acoustic_dsp_max_microseconds gauge");
        let _ = writeln!(
            out,
            "mouse_acoustic_dsp_max_microseconds {}",
            self.dsp_us_max
        );
        if let Some(ref f) = self.latest {
            let _ = writeln!(
                out,
                "# HELP mouse_acoustic_rms_dbfs Latest live acoustic frame RMS level in dBFS."
            );
            let _ = writeln!(out, "# TYPE mouse_acoustic_rms_dbfs gauge");
            let _ = writeln!(out, "mouse_acoustic_rms_dbfs {:.2}", f.rms_dbfs);
            let _ = writeln!(
                out,
                "# HELP mouse_acoustic_low_db Latest live acoustic low-band (100-400 Hz) power in dB."
            );
            let _ = writeln!(out, "# TYPE mouse_acoustic_low_db gauge");
            let _ = writeln!(out, "mouse_acoustic_low_db {:.2}", f.low_db);
            let _ = writeln!(
                out,
                "# HELP mouse_acoustic_mid_db Latest live acoustic mid-band (400-1500 Hz) power in dB."
            );
            let _ = writeln!(out, "# TYPE mouse_acoustic_mid_db gauge");
            let _ = writeln!(out, "mouse_acoustic_mid_db {:.2}", f.mid_db);
            let _ = writeln!(
                out,
                "# HELP mouse_acoustic_hi_db Latest live acoustic high-band (1500-6000 Hz) power in dB."
            );
            let _ = writeln!(out, "# TYPE mouse_acoustic_hi_db gauge");
            let _ = writeln!(out, "mouse_acoustic_hi_db {:.2}", f.hi_db);
            let _ = writeln!(
                out,
                "# HELP mouse_acoustic_tonality_db Latest live low/mid narrowband tonality in dB."
            );
            let _ = writeln!(out, "# TYPE mouse_acoustic_tonality_db gauge");
            let _ = writeln!(
                out,
                "mouse_acoustic_tonality_db {:.2}",
                f.low_mid_tonality_db
            );
            let _ = writeln!(
                out,
                "# HELP mouse_acoustic_spectral_flux Latest live positive log-power onset flux."
            );
            let _ = writeln!(out, "# TYPE mouse_acoustic_spectral_flux gauge");
            let _ = writeln!(out, "mouse_acoustic_spectral_flux {:.3}", f.spectral_flux);
        }
        if let Some(d) = self.latest_delta {
            let _ = writeln!(
                out,
                "# HELP mouse_acoustic_delta_rms_db Latest live RMS delta above stationary idle baseline in dB."
            );
            let _ = writeln!(out, "# TYPE mouse_acoustic_delta_rms_db gauge");
            let _ = writeln!(out, "mouse_acoustic_delta_rms_db {:.2}", d.delta_rms_db);
        }
    }
}

#[cfg(target_os = "linux")]
fn attach_parent_death_sig(cmd: &mut Command) {
    use std::os::unix::process::CommandExt;
    let parent_pid = unsafe { libc::getpid() };
    unsafe {
        cmd.pre_exec(move || {
            if libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGKILL) != 0 {
                return Err(io::Error::last_os_error());
            }
            if libc::getppid() != parent_pid {
                libc::_exit(1);
            }
            Ok(())
        });
    }
}

#[cfg(all(unix, not(target_os = "linux")))]
fn attach_parent_death_sig(_cmd: &mut Command) {}

/// Apply optional fixed ALSA mic capture gain and disable Loudness/AGC under bounded deadlines.
#[cfg(unix)]
fn apply_fixed_mic_gain(amixer_bin: &str, cfg: &AcousticConfig, stop: &AtomicBool) {
    let Some(gain_pct) = cfg.gain_pct else {
        return;
    };
    if stop.load(Ordering::Relaxed) {
        return;
    }
    let Some(card) = cfg.alsa_card_name() else {
        crate::log::warn(
            "acoustic",
            &format!(
                "cannot infer ALSA card from '{}' to apply --acoustic-gain-pct",
                cfg.device
            ),
        );
        return;
    };
    let pct_arg = format!("{}%", gain_pct.min(100));
    match run_cmd_bounded(
        amixer_bin,
        &["-c", &card, "sset", "Mic", &pct_arg, "cap"],
        Duration::from_secs(2),
        stop,
    ) {
        Ok(()) => crate::log::info(
            "acoustic",
            &format!("locked ALSA card={card} Mic capture gain to {pct_arg}"),
        ),
        Err(e) => crate::log::warn(
            "acoustic",
            &format!("amixer gain setup for card={card} failed: {e}"),
        ),
    }
    if stop.load(Ordering::Relaxed) {
        return;
    }
    // Best-effort disable hardware Loudness/AGC if the card exposes it.
    let _ = run_cmd_bounded(
        amixer_bin,
        &["-c", &card, "sset", "Loudness", "off"],
        Duration::from_secs(1),
        stop,
    );
}

#[cfg(unix)]
fn run_cmd_bounded(
    program: &str,
    args: &[&str],
    timeout: Duration,
    stop: &AtomicBool,
) -> Result<(), String> {
    if stop.load(Ordering::Relaxed) {
        return Err("stopping".to_owned());
    }
    let mut cmd = Command::new(program);
    cmd.args(args)
        .env("LC_ALL", "C")
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::piped());
    attach_parent_death_sig(&mut cmd);
    let mut child = cmd.spawn().map_err(|e| format!("{program} spawn: {e}"))?;

    let mut stderr = child.stderr.take();
    if let Some(ref err_pipe) = stderr
        && let Err(e) = set_nonblocking(err_pipe.as_raw_fd())
    {
        terminate_child(&mut child);
        return Err(format!("{program} stderr nonblocking: {e}"));
    }

    let mut err_buf = Vec::<u8>::with_capacity(MAX_CMD_STDERR_BYTES);
    let mut tmp = [0u8; 256];
    let mut drain_err = |pipe: &mut Option<std::process::ChildStderr>, buf: &mut Vec<u8>| {
        let Some(p) = pipe.as_mut() else {
            return;
        };
        for _ in 0..8 {
            match p.read(&mut tmp) {
                Ok(0) => {
                    *pipe = None;
                    break;
                }
                Ok(n) => {
                    let room = MAX_CMD_STDERR_BYTES.saturating_sub(buf.len());
                    if room > 0 {
                        buf.extend_from_slice(&tmp[..n.min(room)]);
                    }
                }
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(_) => {
                    *pipe = None;
                    break;
                }
            }
        }
    };

    let deadline = Instant::now() + timeout;
    loop {
        drain_err(&mut stderr, &mut err_buf);
        match child.try_wait() {
            Ok(Some(status)) => {
                // One final nonblocking drain — never block on descendants holding stderr.
                drain_err(&mut stderr, &mut err_buf);
                if status.success() {
                    return Ok(());
                }
                let txt = String::from_utf8_lossy(&err_buf);
                let msg = txt.trim();
                return Err(if msg.is_empty() {
                    format!("exit {status}")
                } else {
                    msg.to_owned()
                });
            }
            Ok(None) => {
                if stop.load(Ordering::Relaxed) {
                    terminate_child(&mut child);
                    return Err("cancelled".to_owned());
                }
                if Instant::now() >= deadline {
                    terminate_child(&mut child);
                    return Err("timed out".to_owned());
                }
                std::thread::sleep(Duration::from_millis(20));
            }
            Err(e) => {
                terminate_child(&mut child);
                return Err(e.to_string());
            }
        }
    }
}

#[cfg(unix)]
fn set_nonblocking(fd: libc::c_int) -> io::Result<()> {
    unsafe {
        let flags = libc::fcntl(fd, libc::F_GETFL);
        if flags < 0 {
            return Err(io::Error::last_os_error());
        }
        if libc::fcntl(fd, libc::F_SETFL, flags | libc::O_NONBLOCK) < 0 {
            return Err(io::Error::last_os_error());
        }
    }
    Ok(())
}

#[cfg(unix)]
fn terminate_child(child: &mut Child) {
    let pid = child.id() as libc::pid_t;
    if pid > 0 {
        unsafe {
            let _ = libc::kill(pid, libc::SIGTERM);
        }
    }
    let deadline = Instant::now() + Duration::from_millis(300);
    while Instant::now() < deadline {
        if let Ok(Some(_)) = child.try_wait() {
            return;
        }
        std::thread::sleep(Duration::from_millis(15));
    }
    let _ = child.kill();
    let _ = child.wait();
}

#[cfg(unix)]
#[derive(Debug, PartialEq, Eq)]
enum StderrEvent {
    Ignore,
    Xrun(String),
    FatalFormat(String),
    Error(String),
}

#[cfg(unix)]
fn parse_banner_rate_hz(low: &str) -> Option<u32> {
    let idx = low.find("rate ")?;
    let rest = &low[idx + 5..];
    let digits: String = rest
        .chars()
        .skip_while(|c| c.is_ascii_whitespace())
        .take_while(|c| c.is_ascii_digit())
        .collect();
    digits.parse::<u32>().ok()
}

#[cfg(unix)]
fn parse_banner_channels(low: &str) -> Option<u16> {
    if low.contains(", mono") || low.ends_with(" mono") {
        return Some(1);
    }
    if low.contains(", stereo") || low.ends_with(" stereo") {
        return Some(2);
    }
    let idx = low.find("channels ")?;
    let rest = &low[idx + 9..];
    let digits: String = rest
        .chars()
        .skip_while(|c| c.is_ascii_whitespace())
        .take_while(|c| c.is_ascii_digit())
        .collect();
    digits.parse::<u16>().ok()
}

#[cfg(unix)]
fn parse_stderr_line(line: &str, expected_rate_hz: u32, expected_channels: u16) -> StderrEvent {
    let trimmed = line.trim();
    if trimmed.is_empty() {
        return StderrEvent::Ignore;
    }
    let low = trimmed.to_ascii_lowercase();
    if low.contains("rate is not accurate") {
        return StderrEvent::FatalFormat(format!(
            "ALSA negotiated non-matching sample rate: {trimmed}"
        ));
    }
    if low.contains("overrun") || low.contains("xrun") || low.contains("underrun") {
        return StderrEvent::Xrun(trimmed.to_owned());
    }
    if low.starts_with("recording raw data") {
        if let Some(actual_rate) = parse_banner_rate_hz(&low)
            && actual_rate != expected_rate_hz
        {
            return StderrEvent::FatalFormat(format!(
                "ALSA negotiated {actual_rate} Hz instead of requested {expected_rate_hz} Hz ({trimmed})"
            ));
        }
        if let Some(actual_ch) = parse_banner_channels(&low)
            && actual_ch != expected_channels
        {
            return StderrEvent::FatalFormat(format!(
                "ALSA negotiated {actual_ch}ch instead of requested {expected_channels}ch ({trimmed})"
            ));
        }
        return StderrEvent::Ignore;
    }
    StderrEvent::Error(trimmed.to_owned())
}

#[cfg(unix)]
struct StderrDrainState {
    open: bool,
    buf: Vec<u8>,
    last_err: Option<String>,
}

#[cfg(unix)]
struct StderrDrainResult {
    xruns: Vec<String>,
    fatal_format: Option<String>,
}

#[cfg(unix)]
fn drain_arecord_stderr(
    stderr: &mut std::process::ChildStderr,
    state: &mut StderrDrainState,
    expected_rate_hz: u32,
    expected_channels: u16,
) -> StderrDrainResult {
    let mut res = StderrDrainResult {
        xruns: Vec::new(),
        fatal_format: None,
    };
    if !state.open {
        return res;
    }
    let mut tmp = [0u8; 1024];
    for _ in 0..16 {
        match stderr.read(&mut tmp) {
            Ok(0) => {
                state.open = false;
                break;
            }
            Ok(n) => {
                if state.buf.len() + n > MAX_STDERR_LINE_BUF {
                    state.buf.clear();
                }
                state.buf.extend_from_slice(&tmp[..n]);
                while let Some(pos) = state.buf.iter().position(|&b| b == b'\n' || b == b'\r') {
                    let line = String::from_utf8_lossy(&state.buf[..pos]).into_owned();
                    state.buf.drain(..=pos);
                    match parse_stderr_line(&line, expected_rate_hz, expected_channels) {
                        StderrEvent::Ignore => {}
                        StderrEvent::Xrun(msg) => res.xruns.push(msg),
                        StderrEvent::FatalFormat(msg) => {
                            state.last_err = Some(msg.clone());
                            res.fatal_format = Some(msg);
                        }
                        StderrEvent::Error(msg) => {
                            state.last_err = Some(msg);
                        }
                    }
                }
            }
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(_) => {
                state.open = false;
                break;
            }
        }
    }
    res
}

/// Run the live ALSA capture + DSP worker loop until `stop` is signaled.
///
/// Reconnects automatically with backoff if the USB mic is absent or detached.
/// All FFT computation happens on this thread before invoking `on_frame`.
#[cfg(unix)]
pub fn run_live_acoustic_worker(
    cfg: AcousticConfig,
    started_at: Instant,
    stop: Arc<AtomicBool>,
    on_event: impl FnMut(AcousticWorkerEvent),
    on_frame: impl FnMut(AcousticFrameEvent),
) {
    run_live_acoustic_worker_inner(
        "arecord",
        "amixer",
        Duration::from_millis(DEFAULT_STALL_TIMEOUT_MS),
        RECONNECT_BACKOFF_MS,
        cfg,
        started_at,
        stop,
        None,
        on_event,
        on_frame,
    );
}

#[cfg(unix)]
pub fn run_live_acoustic_worker_with_standby(
    cfg: AcousticConfig,
    started_at: Instant,
    stop: Arc<AtomicBool>,
    standby: Arc<crate::standby::StandbyCoordinator>,
    on_event: impl FnMut(AcousticWorkerEvent),
    on_frame: impl FnMut(AcousticFrameEvent),
) {
    run_live_acoustic_worker_inner(
        "arecord",
        "amixer",
        Duration::from_millis(DEFAULT_STALL_TIMEOUT_MS),
        RECONNECT_BACKOFF_MS,
        cfg,
        started_at,
        stop,
        Some(standby),
        on_event,
        on_frame,
    );
}

#[cfg(all(unix, test))]
#[allow(clippy::too_many_arguments)]
fn run_live_acoustic_worker_with_bins(
    arecord_bin: &str,
    amixer_bin: &str,
    stall_timeout: Duration,
    reconnect_backoff_ms: u64,
    cfg: AcousticConfig,
    started_at: Instant,
    stop: Arc<AtomicBool>,
    on_event: impl FnMut(AcousticWorkerEvent),
    on_frame: impl FnMut(AcousticFrameEvent),
) {
    run_live_acoustic_worker_inner(
        arecord_bin,
        amixer_bin,
        stall_timeout,
        reconnect_backoff_ms,
        cfg,
        started_at,
        stop,
        None,
        on_event,
        on_frame,
    );
}

#[cfg(unix)]
#[allow(clippy::too_many_arguments)]
fn run_live_acoustic_worker_inner(
    arecord_bin: &str,
    amixer_bin: &str,
    stall_timeout: Duration,
    reconnect_backoff_ms: u64,
    cfg: AcousticConfig,
    started_at: Instant,
    stop: Arc<AtomicBool>,
    standby: Option<Arc<crate::standby::StandbyCoordinator>>,
    mut on_event: impl FnMut(AcousticWorkerEvent),
    mut on_frame: impl FnMut(AcousticFrameEvent),
) {
    let mut pump = match AcousticPcmPump::new(cfg.clone()) {
        Ok(p) => p,
        Err(e) => {
            crate::log::error("acoustic", &format!("invalid acoustic config: {e}"));
            on_event(AcousticWorkerEvent::Disconnected { error: e });
            return;
        }
    };

    let mut xrun_limiter = crate::log::RateLimitedCounter::new(Duration::from_secs(30));
    let mut err_limiter = crate::log::RateLimitedCounter::new(Duration::from_secs(30));
    let mut xruns_seen = 0u64;
    let mut errors_seen = 0u64;
    let mut read_buf = [0u8; 8192];
    let mut staged = Vec::<u8>::with_capacity(pump.max_buffer_bytes());

    #[derive(Clone, Copy, PartialEq, Eq)]
    enum StderrAction {
        Continue,
        RestartForXrun,
        FatalError,
    }

    #[derive(Clone, Copy, PartialEq, Eq)]
    enum SessionExit {
        Stop,
        Standby,
        XrunRestart,
        Error,
    }

    let is_standby = || standby.as_ref().is_some_and(|s| s.is_standby());
    let in_wake_grace = || standby.as_ref().is_some_and(|s| s.in_wake_grace());

    while !stop.load(Ordering::Relaxed) {
        if is_standby() {
            on_event(AcousticWorkerEvent::Standby);
            if let Some(ref sb) = standby {
                sb.set_acoustic_paused(true);
            }
            while !stop.load(Ordering::Relaxed) && is_standby() {
                std::thread::sleep(Duration::from_millis(50));
            }
            if let Some(ref sb) = standby {
                sb.set_acoustic_paused(false);
            }
            continue;
        }
        apply_fixed_mic_gain(amixer_bin, &cfg, &stop);
        if stop.load(Ordering::Relaxed) || is_standby() {
            continue;
        }
        pump.on_stream_open();

        let mut cmd = Command::new(arecord_bin);
        cmd.args([
            "-D",
            &cfg.device,
            "-f",
            "S16_LE",
            "-r",
            &cfg.sample_rate_hz.to_string(),
            "-c",
            &cfg.channels.to_string(),
            "--period-time",
            &ARECORD_PERIOD_US.to_string(),
            "--buffer-time",
            &ARECORD_BUFFER_US.to_string(),
            "-t",
            "raw",
            "-",
        ])
        .env("LC_ALL", "C")
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
        attach_parent_death_sig(&mut cmd);

        let mut child = match cmd.spawn() {
            Ok(c) => c,
            Err(e) => {
                errors_seen += 1;
                let msg = format!("failed to spawn {arecord_bin} for '{}': {e}", cfg.device);
                if err_limiter.check(Instant::now(), errors_seen).is_some() {
                    crate::log::warn("acoustic", &msg);
                }
                on_event(AcousticWorkerEvent::Disconnected { error: msg });
                sleep_interruptible(&stop, standby.as_deref(), reconnect_backoff_ms);
                continue;
            }
        };

        let Some(mut stdout) = child.stdout.take() else {
            terminate_child(&mut child);
            sleep_interruptible(&stop, standby.as_deref(), reconnect_backoff_ms);
            continue;
        };
        let Some(mut stderr) = child.stderr.take() else {
            terminate_child(&mut child);
            sleep_interruptible(&stop, standby.as_deref(), reconnect_backoff_ms);
            continue;
        };
        if let Err(e) =
            set_nonblocking(stdout.as_raw_fd()).and_then(|()| set_nonblocking(stderr.as_raw_fd()))
        {
            let msg = format!("failed to set nonblocking capture pipes: {e}");
            crate::log::warn("acoustic", &msg);
            terminate_child(&mut child);
            on_event(AcousticWorkerEvent::Disconnected { error: msg });
            sleep_interruptible(&stop, standby.as_deref(), reconnect_backoff_ms);
            continue;
        }

        let mut connected_reported = false;
        let mut stdout_eof = false;
        let mut session_exit = SessionExit::Error;
        let mut stderr_state = StderrDrainState {
            open: true,
            buf: Vec::new(),
            last_err: None,
        };
        let mut last_frame_at = Instant::now();
        let startup_deadline =
            stall_timeout.saturating_add(Duration::from_millis(cfg.discard_initial_ms));

        let mut handle_stderr = |stderr_pipe: &mut std::process::ChildStderr,
                                 st: &mut StderrDrainState,
                                 pump: &mut AcousticPcmPump,
                                 on_event: &mut dyn FnMut(AcousticWorkerEvent)|
         -> StderrAction {
            let res = drain_arecord_stderr(stderr_pipe, st, cfg.sample_rate_hz, cfg.channels);
            if !res.xruns.is_empty() {
                // Treat an ALSA xrun as a capture-session boundary: discard queued and
                // kernel-buffered PCM by restarting the recorder cleanly with flux reset.
                pump.note_xrun();
                for text in res.xruns {
                    xruns_seen += 1;
                    if let Some(delta) = xrun_limiter.check(Instant::now(), xruns_seen) {
                        crate::log::warn(
                            "acoustic",
                            &format!(
                                "+{delta} ALSA capture xruns (total={xruns_seen}); restarting recorder: {text}"
                            ),
                        );
                    }
                    on_event(AcousticWorkerEvent::Xrun { message: text });
                }
                return StderrAction::RestartForXrun;
            }
            if let Some(fatal) = res.fatal_format {
                crate::log::error("acoustic", &fatal);
                return StderrAction::FatalError;
            }
            StderrAction::Continue
        };

        while !stop.load(Ordering::Relaxed) {
            if is_standby() {
                session_exit = SessionExit::Standby;
                break;
            }
            let active_timeout = if connected_reported {
                stall_timeout
            } else {
                startup_deadline
            };
            if last_frame_at.elapsed() >= active_timeout {
                stderr_state.last_err = Some(format!(
                    "acoustic capture stalled (no frames for {}ms)",
                    active_timeout.as_millis()
                ));
                session_exit = SessionExit::Error;
                break;
            }

            // 1. If complete windows are already buffered in the pump, drain them one per
            // iteration using their original sample clock BEFORE reading more stdout bytes
            // (and even after clean stdout/stderr EOF). Still check nonblocking stderr and
            // `stop` FIRST so explicit xruns/fatal errors cancel queued windows immediately.
            if pump.has_window() {
                if stderr_state.open {
                    match handle_stderr(&mut stderr, &mut stderr_state, &mut pump, &mut on_event) {
                        StderrAction::Continue => {}
                        StderrAction::RestartForXrun => {
                            session_exit = SessionExit::XrunRestart;
                            break;
                        }
                        StderrAction::FatalError => {
                            session_exit = SessionExit::Error;
                            break;
                        }
                    }
                }
                if stop.load(Ordering::Relaxed) {
                    session_exit = SessionExit::Stop;
                    break;
                }
                if let Some(frame) = pump.pop_next_window() {
                    last_frame_at = Instant::now();
                    if !connected_reported {
                        connected_reported = true;
                        crate::log::info(
                            "acoustic",
                            &format!(
                                "live acoustic capture active device={} rate={}Hz ch={}",
                                cfg.device, cfg.sample_rate_hz, cfg.channels
                            ),
                        );
                        on_event(AcousticWorkerEvent::Connected);
                    }
                    on_frame(frame);
                }
                continue;
            }

            // No complete buffered windows remain; if stdout hit EOF, collect any trailing
            // stderr diagnostics (or late xrun) briefly before ending this capture session.
            if stdout_eof {
                if stderr_state.open {
                    match handle_stderr(&mut stderr, &mut stderr_state, &mut pump, &mut on_event) {
                        StderrAction::Continue => {}
                        StderrAction::RestartForXrun => {
                            session_exit = SessionExit::XrunRestart;
                            break;
                        }
                        StderrAction::FatalError => {
                            session_exit = SessionExit::Error;
                            break;
                        }
                    }
                    if stderr_state.open && stderr_state.last_err.is_none() {
                        let mut err_fd = libc::pollfd {
                            fd: stderr.as_raw_fd(),
                            events: libc::POLLIN,
                            revents: 0,
                        };
                        let _ = unsafe { libc::poll(&mut err_fd, 1, 20) };
                        match handle_stderr(
                            &mut stderr,
                            &mut stderr_state,
                            &mut pump,
                            &mut on_event,
                        ) {
                            StderrAction::RestartForXrun => {
                                session_exit = SessionExit::XrunRestart;
                                break;
                            }
                            StderrAction::Continue | StderrAction::FatalError => {}
                        }
                    }
                }
                session_exit = SessionExit::Error;
                break;
            }

            let mut fds = [
                libc::pollfd {
                    fd: stderr.as_raw_fd(),
                    events: libc::POLLIN,
                    revents: 0,
                },
                libc::pollfd {
                    fd: stdout.as_raw_fd(),
                    events: libc::POLLIN,
                    revents: 0,
                },
            ];
            let (ptr, nfds) = if stderr_state.open {
                (fds.as_mut_ptr(), 2)
            } else {
                (&mut fds[1] as *mut libc::pollfd, 1)
            };
            let rc = unsafe { libc::poll(ptr, nfds, 50) };
            if rc < 0 {
                let err = io::Error::last_os_error();
                if err.kind() == io::ErrorKind::Interrupted {
                    continue;
                }
                stderr_state.last_err = Some(format!("poll error: {err}"));
                session_exit = SessionExit::Error;
                break;
            }

            // 2. Drain stderr FIRST on every poll so overruns/format mismatches win
            // before newly arrived PCM is committed or emitted.
            if stderr_state.open {
                match handle_stderr(&mut stderr, &mut stderr_state, &mut pump, &mut on_event) {
                    StderrAction::Continue => {}
                    StderrAction::RestartForXrun => {
                        session_exit = SessionExit::XrunRestart;
                        break;
                    }
                    StderrAction::FatalError => {
                        session_exit = SessionExit::Error;
                        break;
                    }
                }
            }

            if stop.load(Ordering::Relaxed) {
                session_exit = SessionExit::Stop;
                break;
            }

            // 3. Drain the complete immediately-available stdout backlog (up to pump
            // capacity) so initial/recovery sample-clock anchoring accounts for coalesced
            // or oversized ALSA periods before the first window is published.
            let room = pump
                .max_buffer_bytes()
                .saturating_sub(pump.buffered_bytes());
            if room > 0 && (fds[1].revents & (libc::POLLIN | libc::POLLHUP | libc::POLLERR) != 0) {
                staged.clear();
                while staged.len() < room && !stop.load(Ordering::Relaxed) {
                    let want = (room - staged.len()).min(read_buf.len());
                    match stdout.read(&mut read_buf[..want]) {
                        Ok(0) => {
                            stdout_eof = true;
                            break;
                        }
                        Ok(n) => {
                            staged.extend_from_slice(&read_buf[..n]);
                        }
                        Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                        Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                        Err(e) => {
                            stderr_state.last_err = Some(format!("PCM read error: {e}"));
                            stdout_eof = true;
                            break;
                        }
                    }
                }

                // Check stderr again BEFORE committing the staged backlog in case an
                // overrun or format mismatch arrived right alongside these bytes.
                if stderr_state.open {
                    match handle_stderr(&mut stderr, &mut stderr_state, &mut pump, &mut on_event) {
                        StderrAction::Continue => {}
                        StderrAction::RestartForXrun => {
                            staged.clear();
                            session_exit = SessionExit::XrunRestart;
                            break;
                        }
                        StderrAction::FatalError => {
                            staged.clear();
                            session_exit = SessionExit::Error;
                            break;
                        }
                    }
                }
                if stop.load(Ordering::Relaxed) {
                    session_exit = SessionExit::Stop;
                    break;
                }
                if !staged.is_empty() {
                    let elapsed = started_at.elapsed();
                    let now_ms = elapsed.as_millis() as u64;
                    let now_ns = elapsed.as_nanos() as u64;
                    let wall_gap = pump.ingest_bytes(&staged, now_ms, now_ns);
                    staged.clear();
                    if wall_gap && !stdout_eof {
                        // A wall-clock gap means both `staged` and any remaining bytes
                        // already queued in the kernel stdout pipe may span the gap.
                        // Drain the remaining immediately-available pipe backlog while
                        // preserving frame alignment; if a fast pipe cannot be drained
                        // cleanly, fall back to an xrun session-boundary restart.
                        const MAX_GAP_FLUSH_BYTES: usize = 128 * 1024;
                        let mut flushed = 0usize;
                        let mut drained_clean = false;
                        while flushed < MAX_GAP_FLUSH_BYTES && !stop.load(Ordering::Relaxed) {
                            let want = read_buf.len().min(MAX_GAP_FLUSH_BYTES - flushed);
                            match stdout.read(&mut read_buf[..want]) {
                                Ok(0) => {
                                    stdout_eof = true;
                                    drained_clean = true;
                                    break;
                                }
                                Ok(n) => {
                                    flushed += n;
                                    pump.note_discarded_bytes(n);
                                }
                                Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                                    drained_clean = true;
                                    break;
                                }
                                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                                Err(e) => {
                                    stderr_state.last_err = Some(format!("PCM read error: {e}"));
                                    stdout_eof = true;
                                    drained_clean = true;
                                    break;
                                }
                            }
                        }
                        if stop.load(Ordering::Relaxed) {
                            session_exit = SessionExit::Stop;
                            break;
                        }
                        if !drained_clean {
                            pump.note_xrun();
                            session_exit = SessionExit::XrunRestart;
                            break;
                        }
                    }
                }
            }

            if stop.load(Ordering::Relaxed) {
                session_exit = SessionExit::Stop;
                break;
            }

            // 4. Emit at most ONE window per poll iteration; any remaining complete
            // windows are drained on subsequent iterations (each checking stderr & stop).
            if let Some(frame) = pump.pop_next_window() {
                last_frame_at = Instant::now();
                if !connected_reported {
                    connected_reported = true;
                    crate::log::info(
                        "acoustic",
                        &format!(
                            "live acoustic capture active device={} rate={}Hz ch={}",
                            cfg.device, cfg.sample_rate_hz, cfg.channels
                        ),
                    );
                    on_event(AcousticWorkerEvent::Connected);
                }
                on_frame(frame);
            }
        }

        terminate_child(&mut child);
        if stop.load(Ordering::Relaxed) || session_exit == SessionExit::Stop {
            break;
        }
        if session_exit == SessionExit::Standby || is_standby() {
            continue;
        }
        if session_exit == SessionExit::XrunRestart {
            // Brief settle before restarting arecord cleanly without counting a disconnect.
            sleep_interruptible(&stop, standby.as_deref(), 20);
            continue;
        }
        if !stderr_state.buf.is_empty() {
            let tail = String::from_utf8_lossy(&stderr_state.buf).into_owned();
            match parse_stderr_line(&tail, cfg.sample_rate_hz, cfg.channels) {
                StderrEvent::FatalFormat(msg) | StderrEvent::Error(msg) => {
                    stderr_state.last_err = Some(msg);
                }
                _ => {}
            }
        }
        if in_wake_grace() {
            sleep_interruptible(&stop, standby.as_deref(), 300);
            continue;
        }
        errors_seen += 1;
        let err_msg = stderr_state
            .last_err
            .unwrap_or_else(|| format!("{arecord_bin} stream ended for '{}'", cfg.device));
        if err_limiter.check(Instant::now(), errors_seen).is_some() {
            crate::log::warn(
                "acoustic",
                &format!("{err_msg}; retrying in {reconnect_backoff_ms}ms"),
            );
        }
        on_event(AcousticWorkerEvent::Disconnected { error: err_msg });
        sleep_interruptible(&stop, standby.as_deref(), reconnect_backoff_ms);
    }
}

/// Deterministic mock PCM feeder for testing live `moused` acoustic wiring without hardware.
pub fn run_replay_acoustic_worker(
    cfg: AcousticConfig,
    pcm_bytes: Vec<u8>,
    started_at: Instant,
    stop: Arc<AtomicBool>,
    mut on_event: impl FnMut(AcousticWorkerEvent),
    mut on_frame: impl FnMut(AcousticFrameEvent),
) {
    let mut pump = match AcousticPcmPump::new(cfg.clone()) {
        Ok(p) => p,
        Err(e) => {
            on_event(AcousticWorkerEvent::Disconnected { error: e });
            return;
        }
    };
    if pcm_bytes.is_empty() {
        return;
    }
    let mut connected = false;
    let chunk_bytes = cfg.window_samples * usize::from(cfg.channels) * 2;
    let period = Duration::from_nanos(
        (cfg.window_samples as u64 * 1_000_000_000) / u64::from(cfg.sample_rate_hz),
    );
    let mut offset = 0usize;
    while !stop.load(Ordering::Relaxed) {
        let end = (offset + chunk_bytes).min(pcm_bytes.len());
        let elapsed = started_at.elapsed();
        for frame in pump.push_bytes(
            &pcm_bytes[offset..end],
            elapsed.as_millis() as u64,
            elapsed.as_nanos() as u64,
        ) {
            if stop.load(Ordering::Relaxed) {
                break;
            }
            if !connected {
                connected = true;
                on_event(AcousticWorkerEvent::Connected);
            }
            on_frame(frame);
        }
        offset = if end >= pcm_bytes.len() { 0 } else { end };
        std::thread::sleep(period.min(Duration::from_millis(25)));
    }
}

#[cfg(unix)]
fn sleep_interruptible(
    stop: &AtomicBool,
    standby: Option<&crate::standby::StandbyCoordinator>,
    total_ms: u64,
) {
    let mut remaining = total_ms;
    while remaining > 0
        && !stop.load(Ordering::Relaxed)
        && !standby.is_some_and(crate::standby::StandbyCoordinator::is_standby)
    {
        let step = remaining.min(50);
        std::thread::sleep(Duration::from_millis(step));
        remaining -= step;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn stereo_tone_bytes(rate: u32, frames: usize, hz: f64, amp: f64) -> Vec<u8> {
        let mut out = Vec::with_capacity(frames * 4);
        for i in 0..frames {
            let t = i as f64 / f64::from(rate);
            let s = (amp * (2.0 * PI * hz * t).sin()).round() as i16;
            out.extend_from_slice(&s.to_le_bytes());
            out.extend_from_slice(&s.to_le_bytes());
        }
        out
    }

    #[test]
    fn config_maps_devices_and_extracts_safe_alsa_card() {
        let cam = AcousticConfig::new("hw:CARD=Camera,DEV=0");
        assert_eq!(cam.sensor_id_and_frame(), (CAMERA_MIC, "gimbal_camera_mic"));
        assert_eq!(cam.alsa_card_name().as_deref(), Some("Camera"));

        let hat = AcousticConfig::new("hw:CARD=Device,DEV=0");
        assert_eq!(
            hat.sensor_id_and_frame(),
            (CHASSIS_MIC, "chassis_audio_hat")
        );
        assert_eq!(hat.alsa_card_name().as_deref(), Some("Device"));

        let num = AcousticConfig::new("plughw:1,0");
        assert_eq!(num.alsa_card_name().as_deref(), Some("1"));

        let weird = AcousticConfig::new("hw:CARD=bad;rm,DEV=0");
        assert_eq!(weird.alsa_card_name(), None);
    }

    #[test]
    fn pcm_pump_tracks_sample_index_timestamps_and_detects_pre_window_gaps() {
        // B2: 20 ms ALSA periods (960 frames at 48 kHz) with 0 discard must stamp
        // window ends at actual nominal sample times (21, 42, 64 ms), NOT receipt (40, 60, 80 ms).
        let mut cfg = AcousticConfig::new("hw:CARD=Camera,DEV=0");
        cfg.discard_initial_ms = 0;
        let mut pump = AcousticPcmPump::new(cfg).unwrap();
        let period_pcm = stereo_tone_bytes(48_000, 960, 1078.125, 4_000.0);

        assert!(pump.push_bytes(&period_pcm, 20, 20_000_000).is_empty());
        let w1 = pump.push_bytes(&period_pcm, 40, 40_000_000);
        assert_eq!(w1.len(), 1);
        assert_eq!(w1[0].captured_ms, 21);
        assert_eq!(w1[0].available_ms, 40);

        let w2 = pump.push_bytes(&period_pcm, 60, 60_000_000);
        assert_eq!(w2.len(), 1);
        assert_eq!(w2[0].captured_ms, 42);
        assert_eq!(w2[0].available_ms, 60);

        let w3 = pump.push_bytes(&period_pcm, 80, 80_000_000);
        assert_eq!(w3.len(), 1);
        assert_eq!(w3[0].captured_ms, 64);
        assert_eq!(w3[0].available_ms, 80);

        // B2 with 150 ms startup discard: first kept window ends at 171 ms (not 180 ms).
        let mut cfg_disc = AcousticConfig::new("hw:CARD=Camera,DEV=0");
        cfg_disc.discard_initial_ms = 150;
        let mut pump_disc = AcousticPcmPump::new(cfg_disc).unwrap();
        let mut first = None;
        for step in 1..=10u64 {
            let ms = step * 20;
            let got = pump_disc.push_bytes(&period_pcm, ms, ms * 1_000_000);
            if !got.is_empty() && first.is_none() {
                first = Some(got[0].clone());
            }
        }
        let f0 = first.expect("first window after 150 ms discard");
        assert_eq!(f0.captured_ms, 171);
        assert_eq!(f0.available_ms, 180);

        // B2 + Pass 3/4 B1: 489 ms gap between two halves of the initial window discards
        // BOTH the stale pre-gap half and the ambiguous gap batch (no mixed window!) and
        // flags discontinuity on the first fresh post-gap window.
        let mut cfg_gap = AcousticConfig::new("hw:CARD=Camera,DEV=0");
        cfg_gap.discard_initial_ms = 0;
        let mut pump_gap = AcousticPcmPump::new(cfg_gap).unwrap();
        let half = stereo_tone_bytes(48_000, 512, 1078.125, 4_000.0);
        let full = stereo_tone_bytes(48_000, 1024, 1078.125, 4_000.0);
        assert!(pump_gap.push_bytes(&half, 11, 11_000_000).is_empty());
        assert!(
            pump_gap.push_bytes(&half, 500, 500_000_000).is_empty(),
            "stale pre-gap half and ambiguous gap batch must be discarded instead of spliced"
        );
        assert_eq!(pump_gap.buffered_bytes(), 0);
        let g = pump_gap.push_bytes(&full, 522, 522_000_000);
        assert_eq!(g.len(), 1);
        assert!(!g[0].valid);
        assert!(g[0].discontinuity);
        assert_eq!(g[0].captured_ms, 522);
        assert_eq!(g[0].available_ms, 522);

        // B2: 96 kHz single 20 ms period (1920 frames > 1024 window) ingested as complete
        // backlog must stamp Window 1 at 10 ms (NOT 20 ms), excluding an IMU at 15 ms.
        let mut cfg_96k = AcousticConfig::new("hw:CARD=Camera,DEV=0");
        cfg_96k.sample_rate_hz = 96_000;
        cfg_96k.discard_initial_ms = 0;
        let mut pump_96k = AcousticPcmPump::new(cfg_96k).unwrap();
        let period_96k = stereo_tone_bytes(96_000, 1920, 1000.0, 2_000.0);
        let w96 = pump_96k.push_bytes(&period_96k, 20, 20_000_000);
        assert_eq!(w96.len(), 1);
        assert_eq!(w96[0].captured_ms, 10);
        assert_eq!(w96[0].available_ms, 20);

        // B2: 48 kHz two coalesced 20 ms periods (1920 frames) arriving at 40 ms must stamp
        // Window 1 at 21 ms (NOT 40 ms), excluding an IMU at 30 ms.
        let mut cfg_coal = AcousticConfig::new("hw:CARD=Camera,DEV=0");
        cfg_coal.discard_initial_ms = 0;
        let mut pump_coal = AcousticPcmPump::new(cfg_coal).unwrap();
        let coalesced_48k = stereo_tone_bytes(48_000, 1920, 1000.0, 2_000.0);
        let wcoal = pump_coal.push_bytes(&coalesced_48k, 40, 40_000_000);
        assert_eq!(wcoal.len(), 1);
        assert_eq!(wcoal[0].captured_ms, 21);
        assert_eq!(wcoal[0].available_ms, 40);
    }

    #[test]
    fn pcm_pump_xrun_discards_queued_bytes_and_overflow_preserves_true_alignment() {
        // B1: partial pre-gap bytes in pcm_buf must be discarded by note_xrun().
        let mut cfg = AcousticConfig::new("hw:CARD=Camera,DEV=0");
        cfg.discard_initial_ms = 0;
        let mut pump = AcousticPcmPump::new(cfg).unwrap();
        let half = stereo_tone_bytes(48_000, 512, 500.0, 20_000.0);
        assert!(pump.push_bytes(&half, 11, 11_000_000).is_empty());
        pump.note_xrun();
        // After note_xrun, another half window is NOT enough to complete a stitched frame.
        assert!(pump.push_bytes(&half, 40, 40_000_000).is_empty());
        let after = pump.push_bytes(&half, 51, 51_000_000);
        assert_eq!(after.len(), 1);
        assert!(!after[0].valid);
        assert!(after[0].discontinuity);
        assert_eq!(after[0].features.spectral_flux, 0.0);

        // N6: 2-byte partial stereo frame + oversized right-only slice must NOT splice
        // into left channel or lock left(auto).
        let mut cfg64 = AcousticConfig::new("hw:CARD=Camera,DEV=0");
        cfg64.window_samples = 64;
        cfg64.discard_initial_ms = 0;
        let mut p64 = AcousticPcmPump::new(cfg64).unwrap();
        let mut right_only = Vec::with_capacity(4096 * 4);
        for i in 0..4096 {
            let t = i as f64 / 48_000.0;
            let r = (6_000.0 * (2.0 * PI * 1_500.0 * t).sin()).round() as i16;
            right_only.extend_from_slice(&0i16.to_le_bytes());
            right_only.extend_from_slice(&r.to_le_bytes());
        }
        // Feed first 2 bytes (left half of frame 0), then the rest (overflows 64*4*32 = 8192 bytes).
        assert!(p64.push_bytes(&right_only[..2], 1, 1_000_000).is_empty());
        let frames = p64.push_bytes(&right_only[2..], 100, 100_000_000);
        assert!(frames.len() >= 2);
        assert!(!frames[0].valid);
        assert!(frames[0].discontinuity);
        assert!(frames[1].valid);
        assert_eq!(frames[1].features.analysis_channel, "right(auto)");
        assert!(
            frames[1].features.rms_dbfs > -30.0,
            "expected right-channel energy preserved, got {}",
            frames[1].features.rms_dbfs
        );
    }

    #[test]
    fn tracker_gates_idle_baseline_on_motion_and_gimbal_state() {
        let cfg = AcousticConfig::new("hw:CARD=Camera,DEV=0");
        let mut tracker = AcousticTracker::new(&cfg);
        let mut pump = AcousticPcmPump::new(AcousticConfig {
            discard_initial_ms: 0,
            ..cfg
        })
        .unwrap();

        let quiet = stereo_tone_bytes(48_000, 1024, 300.0, 400.0);
        let loud = stereo_tone_bytes(48_000, 1024, 1078.125, 16_000.0);

        // Moving frames must NOT warm up the stationary-idle baseline.
        for i in 0..25u64 {
            let f = pump.push_bytes(&loud, 100 + i * 22, (100 + i * 22) * 1_000_000);
            assert!(tracker.observe_frame(&f[0], false, true).is_none());
        }
        assert!(!tracker.snapshot(700).baseline_ready);

        // Gimbal-active frames must NOT warm up the stationary-idle baseline.
        for i in 25..50u64 {
            let f = pump.push_bytes(&loud, 100 + i * 22, (100 + i * 22) * 1_000_000);
            assert!(tracker.observe_frame(&f[0], true, false).is_none());
        }
        assert!(!tracker.snapshot(1300).baseline_ready);

        // 20 clean stationary + gimbal-idle frames establish the idle floor.
        for i in 50..70u64 {
            let f = pump.push_bytes(&quiet, 100 + i * 22, (100 + i * 22) * 1_000_000);
            let _ = tracker.observe_frame(&f[0], true, true);
        }
        let snap = tracker.snapshot(1700);
        assert!(snap.baseline_ready);

        // B4: Loud low-band impact during gimbal motion suppresses transient=true and
        // does not alter the baseline floor.
        let before_base = tracker.snapshot(1700).baseline_rms_dbfs;
        let thump = stereo_tone_bytes(48_000, 1024, 220.0, 16_000.0);
        let gimbal_hit = pump.push_bytes(&thump, 1640, 1_640_000_000);
        let gimbal_delta = tracker
            .observe_frame(&gimbal_hit[0], true, false)
            .expect("baseline ready");
        assert!(!gimbal_delta.transient);
        assert_eq!(tracker.snapshot(1700).baseline_rms_dbfs, before_base);

        // Driving mid-band whine reports strong positive RMS and mid-band delta.
        let drive = pump.push_bytes(&loud, 1662, 1_662_000_000);
        let delta = tracker
            .observe_frame(&drive[0], false, true)
            .expect("baseline ready");
        assert!(
            delta.delta_rms_db > 25.0 && delta.delta_mid_db > 25.0,
            "expected large driving excess, got {delta:?}"
        );

        // Low-band impact thump (220 Hz) with gimbal idle triggers the transient cue.
        let impact = pump.push_bytes(&thump, 1684, 1_684_000_000);
        let impact_delta = tracker
            .observe_frame(&impact[0], false, true)
            .expect("baseline ready");
        assert!(
            impact_delta.delta_low_db > 25.0 && impact_delta.transient,
            "expected low-band impact transient, got {impact_delta:?}"
        );
    }

    #[cfg(unix)]
    #[test]
    fn live_worker_handles_xrun_stop_rate_mismatch_stall_and_amixer_timeout() {
        use std::fs;
        use std::os::unix::fs::PermissionsExt;

        let dir = std::env::temp_dir().join(format!(
            "moused-ac-subproc-{}-{}",
            std::process::id(),
            Instant::now().elapsed().as_nanos()
        ));
        fs::create_dir_all(&dir).unwrap();
        let write_script = |name: &str, body: &str| {
            let path = dir.join(name);
            fs::write(&path, body).unwrap();
            fs::set_permissions(&path, fs::Permissions::from_mode(0o755)).unwrap();
            path
        };

        let run_bounded = |f: &mut dyn FnMut(Arc<AtomicBool>)| {
            let stop = Arc::new(AtomicBool::new(false));
            let wd_stop = Arc::clone(&stop);
            let wd = std::thread::spawn(move || {
                for _ in 0..100 {
                    if wd_stop.load(Ordering::Relaxed) {
                        return;
                    }
                    std::thread::sleep(Duration::from_millis(50));
                }
                wd_stop.store(true, Ordering::Relaxed);
            });
            f(Arc::clone(&stop));
            stop.store(true, Ordering::Relaxed);
            let _ = wd.join();
        };

        // 1. N4: Negotiated 44100 Hz mismatch is rejected before emitting any frame.
        let bad_rate = write_script(
            "bad_rate.sh",
            "#!/bin/sh\necho \"Recording raw data 'stdin' : Signed 16 bit Little Endian, Rate 44100 Hz, Stereo\" >&2\nhead -c 8192 /dev/zero\n",
        );
        let mut bad_frames = 0usize;
        let mut saw_rate_err = false;
        let mut cfg = AcousticConfig::new("hw:CARD=Camera,DEV=0");
        cfg.discard_initial_ms = 0;
        run_bounded(&mut |stop| {
            let stop_c = Arc::clone(&stop);
            run_live_acoustic_worker_with_bins(
                bad_rate.to_str().unwrap(),
                "true",
                Duration::from_millis(500),
                50,
                cfg.clone(),
                Instant::now(),
                stop,
                |ev| {
                    if let AcousticWorkerEvent::Disconnected { error } = ev
                        && error.contains("44100")
                    {
                        saw_rate_err = true;
                        stop_c.store(true, Ordering::Relaxed);
                    }
                },
                |_| bad_frames += 1,
            );
        });
        assert!(saw_rate_err, "expected negotiated rate mismatch error");
        assert_eq!(bad_frames, 0, "must not publish frames at wrong rate");

        // 2. B1: Multiple queued silent pre-xrun periods + overrun + constant post-xrun
        // period must restart the recorder and NEVER emit a valid mixed transition window!
        let marker = dir.join("restarted.flag");
        let rec_gap = write_script(
            "rec_gap.py",
            &format!(
                r#"#!/usr/bin/env python3
import os, struct, sys, time

marker = {marker:?}
silent_period = b"\x00\x00\x00\x00" * 960
const_period = struct.pack("<hh", 12000, 12000) * 960

sys.stderr.write("Recording raw data 'stdin' : Signed 16 bit Little Endian, Rate 48000 Hz, Stereo\n")
sys.stderr.flush()
if not os.path.exists(marker):
    open(marker, "w").close()
    # Emit 2 silent periods (1920 frames -> Frame 1 valid silence, 896 silent frames queued),
    # then overrun + constant period queued in the same pipe.
    sys.stdout.buffer.write(silent_period * 2)
    sys.stdout.buffer.flush()
    time.sleep(0.03)
    sys.stderr.write("overrun!!! (at least 42.0 ms long)\n")
    sys.stderr.flush()
    sys.stdout.buffer.write(const_period * 2)
    sys.stdout.buffer.flush()
    time.sleep(1.0)
else:
    # Fresh restarted session: pure constant post-xrun signal (zero AC energy).
    sys.stdout.buffer.write(const_period * 4)
    sys.stdout.buffer.flush()
    time.sleep(1.0)
"#,
                marker = marker.to_str().unwrap()
            ),
        );
        let mut xrun_frames = Vec::new();
        let mut xrun_events = 0usize;
        run_bounded(&mut |stop| {
            let stop_c = Arc::clone(&stop);
            run_live_acoustic_worker_with_bins(
                rec_gap.to_str().unwrap(),
                "true",
                Duration::from_secs(2),
                50,
                cfg.clone(),
                Instant::now(),
                stop,
                |ev| {
                    if matches!(ev, AcousticWorkerEvent::Xrun { .. }) {
                        xrun_events += 1;
                    }
                },
                |f| {
                    xrun_frames.push(f);
                    if xrun_frames.len() >= 3 {
                        stop_c.store(true, Ordering::Relaxed);
                    }
                },
            );
        });
        assert_eq!(xrun_events, 1, "expected exactly 1 xrun restart");
        assert_eq!(xrun_frames.len(), 3);
        assert!(xrun_frames[0].valid);
        assert!(
            xrun_frames[0].features.rms_dbfs <= -119.0,
            "frame 0 must be pure silence"
        );
        assert!(
            !xrun_frames[1].valid && xrun_frames[1].discontinuity,
            "first post-restart frame must be invalid discontinuity"
        );
        assert_eq!(xrun_frames[1].features.spectral_flux, 0.0);
        assert!(xrun_frames[2].valid);
        assert!(
            xrun_frames[2].features.rms_dbfs <= -119.0,
            "post-restart constant frame must have zero AC energy (no pre/post splice!), got {}",
            xrun_frames[2].features.rms_dbfs
        );
        assert_eq!(xrun_frames[2].features.spectral_flux, 0.0);

        // 3. B2 live subprocess: 96 kHz single 20 ms period (1920 frames > 1024 window)
        // must anchor over the entire 1920-frame backlog, giving captured_ms <= available_ms - 8.
        let rec_96k = write_script(
            "rec_96k.py",
            r#"#!/usr/bin/env python3
import sys, time
sys.stderr.write("Recording raw data 'stdin' : Signed 16 bit Little Endian, Rate 96000 Hz, Stereo\n")
sys.stderr.flush()
time.sleep(0.03)
sys.stdout.buffer.write(b"\x00\x00\x00\x00" * 1920)
sys.stdout.buffer.flush()
time.sleep(0.5)
"#,
        );
        let mut cfg96 = AcousticConfig::new("hw:CARD=Camera,DEV=0");
        cfg96.sample_rate_hz = 96_000;
        cfg96.discard_initial_ms = 0;
        let mut f96 = None;
        run_bounded(&mut |stop| {
            let stop_c = Arc::clone(&stop);
            run_live_acoustic_worker_with_bins(
                rec_96k.to_str().unwrap(),
                "true",
                Duration::from_secs(2),
                50,
                cfg96.clone(),
                Instant::now(),
                stop,
                |_| {},
                |f| {
                    f96 = Some(f);
                    stop_c.store(true, Ordering::Relaxed);
                },
            );
        });
        let f96 = f96.expect("96 kHz frame");
        assert!(
            f96.available_ms.saturating_sub(f96.captured_ms) >= 8,
            "96 kHz 1920-sample period must stamp window 1 ~9.3 ms before receipt (cap={} avail={})",
            f96.captured_ms,
            f96.available_ms
        );

        // 4. B3: Continuously readable pipe stops immediately after frame 1 when stop is set.
        let flood = write_script(
            "flood.sh",
            "#!/bin/sh\nhead -c 823296 /dev/zero\n", // 201 stereo 1024-sample windows
        );
        let mut flood_count = 0usize;
        run_bounded(&mut |stop| {
            let stop_c = Arc::clone(&stop);
            run_live_acoustic_worker_with_bins(
                flood.to_str().unwrap(),
                "true",
                Duration::from_secs(2),
                50,
                cfg.clone(),
                Instant::now(),
                stop,
                |_| {},
                |_| {
                    flood_count += 1;
                    stop_c.store(true, Ordering::Relaxed);
                },
            );
        });
        assert_eq!(
            flood_count, 1,
            "worker must honor stop immediately instead of draining all 201 queued frames"
        );

        // 5. N7: Stalled recorder (1 byte then silence) disconnects after stall timeout without reporting Connected.
        let stall = write_script("stall.sh", "#!/bin/sh\nprintf 'x'\nsleep 5\n");
        let mut saw_connected = false;
        let mut saw_stall = false;
        run_bounded(&mut |stop| {
            let stop_c = Arc::clone(&stop);
            run_live_acoustic_worker_with_bins(
                stall.to_str().unwrap(),
                "true",
                Duration::from_millis(180),
                50,
                cfg.clone(),
                Instant::now(),
                stop,
                |ev| match ev {
                    AcousticWorkerEvent::Connected => saw_connected = true,
                    AcousticWorkerEvent::Disconnected { error } if error.contains("stalled") => {
                        saw_stall = true;
                        stop_c.store(true, Ordering::Relaxed);
                    }
                    _ => {}
                },
                |_| {},
            );
        });
        assert!(!saw_connected, "1-byte stall must not report Connected");
        assert!(saw_stall, "expected stall detection and restart");

        // 6. N3: Failing amixer whose descendant holds stderr open must NOT hang past deadline.
        let leaky_amixer = write_script(
            "leaky_amixer.sh",
            "#!/bin/sh\n(sleep 3) &\necho 'mixer failed' >&2\nexit 1\n",
        );
        let t0 = Instant::now();
        let stop5 = Arc::new(AtomicBool::new(false));
        let err = run_cmd_bounded(
            leaky_amixer.to_str().unwrap(),
            &[],
            Duration::from_millis(500),
            &stop5,
        )
        .unwrap_err();
        assert!(
            t0.elapsed() < Duration::from_millis(450),
            "bounded cmd must not block on descendant holding stderr (elapsed {:?})",
            t0.elapsed()
        );
        assert!(err.contains("mixer failed"), "got: {err}");

        // 7. Pass 3 & Pass 4 B1: Delayed on_frame callback while pre-gap periods, a silent
        // capture gap, AND post-gap constant PCM accumulate in BOTH pcm_buf and the kernel
        // stdout pipe (48 kHz stereo with default 150 ms startup discard) must flush the
        // ambiguous pipe backlog and NEVER emit a mixed valid window or contaminate baseline.
        let pipe_gap48 = write_script(
            "pipe_gap48.py",
            r#"#!/usr/bin/env python3
import struct, sys, time
silence_p = b"\x00\x00\x00\x00" * 960
const_p = struct.pack("<hh", 10000, 10000) * 960
# 150 ms startup discard (~8 periods) + 24 silent periods (~22 windows) + 2 extra pre-gap
# periods written into the kernel pipe while the callback sleeps 250 ms.
for _ in range(34):
    sys.stdout.buffer.write(silence_p)
    sys.stdout.buffer.flush()
    time.sleep(0.02)
# 135 ms silent capture gap without stderr xrun, followed by continuous post-gap constant PCM.
time.sleep(0.135)
for _ in range(12):
    sys.stdout.buffer.write(const_p)
    sys.stdout.buffer.flush()
    time.sleep(0.02)
"#,
        );
        let cfg48_gap = AcousticConfig::new("hw:CARD=Camera,DEV=0"); // 48 kHz, 150 ms discard
        let mut gap_tracker = AcousticTracker::new(&cfg48_gap);
        let mut gap_frames = Vec::new();
        let mut saw_false_transient = false;
        let mut base_before_gap = None;
        run_bounded(&mut |stop| {
            let stop_c = Arc::clone(&stop);
            run_live_acoustic_worker_with_bins(
                pipe_gap48.to_str().unwrap(),
                "true",
                Duration::from_secs(2),
                50,
                cfg48_gap.clone(),
                Instant::now(),
                stop,
                |_| {},
                |f| {
                    if let Some(d) = gap_tracker.observe_frame(&f, true, true)
                        && d.transient
                    {
                        saw_false_transient = true;
                    }
                    gap_frames.push(f);
                    if gap_frames.len() == 21 {
                        base_before_gap = gap_tracker.snapshot(1_000).baseline_rms_dbfs;
                        std::thread::sleep(Duration::from_millis(250));
                    }
                    if gap_frames.len() >= 25 {
                        stop_c.store(true, Ordering::Relaxed);
                    }
                },
            );
        });
        assert!(gap_frames.len() >= 25, "got {} frames", gap_frames.len());
        let base_before_gap = base_before_gap.expect("baseline warmed by window 21");
        assert!(
            base_before_gap <= -119.0,
            "expected -120 dBFS baseline, got {base_before_gap}"
        );
        assert!(
            gap_frames.iter().any(|f| f.discontinuity && !f.valid),
            "expected an invalid discontinuity frame after silent capture gap"
        );
        for f in &gap_frames {
            if f.valid {
                assert!(
                    f.features.rms_dbfs <= -119.0,
                    "no valid window may contain a mixed silence/DC step edge: {f:?}"
                );
            }
        }
        assert!(
            !saw_false_transient,
            "kernel-pipe wall-clock gap must not fire a false transient"
        );
        assert_eq!(
            gap_tracker.snapshot(2_000).baseline_rms_dbfs,
            Some(base_before_gap),
            "idle baseline must remain uncontaminated across kernel-pipe wall-clock gap"
        );

        // 8. Pass 3 N1: Clean recorder EOF after writing 3 complete windows and closing
        // both stdout and stderr must publish ALL 3 windows before disconnecting.
        let clean_eof = write_script(
            "clean_eof.py",
            r#"#!/usr/bin/env python3
import os, sys
os.close(2)
sys.stdout.buffer.write(b"\x00\x00\x00\x00" * (1024 * 3))
sys.stdout.buffer.flush()
"#,
        );
        let mut eof_frames = 0usize;
        run_bounded(&mut |stop| {
            let stop_c = Arc::clone(&stop);
            run_live_acoustic_worker_with_bins(
                clean_eof.to_str().unwrap(),
                "true",
                Duration::from_secs(2),
                50,
                cfg.clone(),
                Instant::now(),
                stop,
                |ev| {
                    if matches!(ev, AcousticWorkerEvent::Disconnected { .. }) {
                        stop_c.store(true, Ordering::Relaxed);
                    }
                },
                |_| eof_frames += 1,
            );
        });
        assert_eq!(
            eof_frames, 3,
            "clean recorder EOF must drain all 3 already-buffered complete windows"
        );

        // 9. Pass 4 N1: Initial 2-byte incomplete stereo fragment followed by a 250 ms gap
        // and clean constant PCM must trigger wall-clock gap detection instead of splicing
        // the stale fragment into a valid window.
        let sub_frag = write_script(
            "sub_frag.py",
            r#"#!/usr/bin/env python3
import struct, sys, time
sys.stdout.buffer.write(b"\x7f\x7f")
sys.stdout.buffer.flush()
time.sleep(0.25)
# Finish that straddling frame + write ambiguous batch, then fresh aligned post-gap periods.
sys.stdout.buffer.write(b"\x00\x00" + struct.pack("<hh", 10000, 10000) * 1024)
sys.stdout.buffer.flush()
for _ in range(4):
    time.sleep(0.02)
    sys.stdout.buffer.write(struct.pack("<hh", 10000, 10000) * 1024)
    sys.stdout.buffer.flush()
"#,
        );
        let mut frag_frames = Vec::new();
        run_bounded(&mut |stop| {
            let stop_c = Arc::clone(&stop);
            run_live_acoustic_worker_with_bins(
                sub_frag.to_str().unwrap(),
                "true",
                Duration::from_secs(2),
                50,
                cfg.clone(),
                Instant::now(),
                stop,
                |_| {},
                |f| {
                    frag_frames.push(f);
                    if frag_frames.len() >= 2 {
                        stop_c.store(true, Ordering::Relaxed);
                    }
                },
            );
        });
        assert!(frag_frames.len() >= 2, "got {} frames", frag_frames.len());
        assert!(
            frag_frames[0].discontinuity && !frag_frames[0].valid,
            "gap after initial sub-frame fragment must mark first emitted window discontinuous: {:?}",
            frag_frames[0]
        );
        assert!(
            frag_frames[1].valid && frag_frames[1].features.rms_dbfs <= -119.0,
            "second window must be pure post-gap aligned DC (-120 dBFS), got {:?}",
            frag_frames[1]
        );

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn wall_clock_gap_with_queued_window_and_partial_tail_preserves_alignment_and_discontinuity() {
        // Direct pump reproduction of Pass 3 & Pass 4 B1 at 96 kHz: ingest two 1920-sample
        // silent periods, popping one window after each so 1 complete window + 768 partial
        // tail remain buffered, then jump +200 ms with an ambiguous mixed batch [silence || DC].
        let mut cfg = AcousticConfig::new("hw:CARD=Camera,DEV=0");
        cfg.sample_rate_hz = 96_000;
        cfg.discard_initial_ms = 0;
        let mut pump = AcousticPcmPump::new(cfg.clone()).unwrap();
        let mut tracker = AcousticTracker::new(&cfg);

        // Warm idle baseline to -120 dBFS first.
        let zero_win = vec![0u8; 4096];
        let mut warm = AcousticPcmPump::new(cfg).unwrap();
        for i in 0..20u64 {
            let f = warm
                .push_bytes(&zero_win, 10 + i * 11, (10 + i * 11) * 1_000_000)
                .pop()
                .unwrap();
            let _ = tracker.observe_frame(&f, true, true);
        }
        let base_before = tracker.snapshot(300).baseline_rms_dbfs.unwrap();

        let silence_period = vec![0u8; 1920 * 4];
        assert!(!pump.ingest_bytes(&silence_period, 20, 20_000_000));
        let f1 = pump.pop_next_window().unwrap();
        assert!(f1.valid);
        assert!(!pump.ingest_bytes(&silence_period, 40, 40_000_000));
        let f2 = pump.pop_next_window().unwrap();
        assert!(f2.valid);
        // 1792 pre-gap frames remain (1 complete window + 768-sample partial tail).
        assert_eq!(pump.buffered_bytes(), 1792 * 4);

        let mut const_pcm = Vec::with_capacity(2048 * 4);
        for _ in 0..2048 {
            const_pcm.extend_from_slice(&10_000i16.to_le_bytes());
            const_pcm.extend_from_slice(&10_000i16.to_le_bytes());
        }
        // Ambiguous kernel-pipe batch containing pre-gap silence followed by post-gap DC:
        let mut mixed_batch = silence_period.clone();
        mixed_batch.extend_from_slice(&const_pcm);
        assert!(
            pump.ingest_bytes(&mixed_batch, 240, 240_000_000),
            "wall-clock gap must return true and discard both pcm_buf and ambiguous batch"
        );
        assert!(pump.pop_next_window().is_none());

        // Fresh post-gap batch arrives cleanly: first window carries discontinuity=true,
        // second window is valid -120 dBFS with no false transient or baseline shift.
        assert!(!pump.ingest_bytes(&const_pcm, 262, 262_000_000));
        let f3 = pump.pop_next_window().unwrap();
        let f4 = pump.pop_next_window().unwrap();
        assert!(f3.discontinuity && !f3.valid);
        assert!(f3.features.rms_dbfs <= -119.0);
        assert!(!f4.discontinuity && f4.valid);
        assert!(f4.features.rms_dbfs <= -119.0);
        assert!(tracker.observe_frame(&f3, true, true).is_none());
        let d4 = tracker.observe_frame(&f4, true, true).unwrap();
        assert!(!d4.transient);
        assert_eq!(tracker.snapshot(270).baseline_rms_dbfs, Some(base_before));

        // Mid-frame alignment across a wall-clock gap: leave 2 dangling bytes (half of a
        // 4-byte stereo frame), hit a gap on an ambiguous 1-byte fragment (3 discarded bytes
        // -> align_skip_bytes = 1), then deliver the remaining 1 completion byte + right-only tone.
        let mut cfg_r = AcousticConfig::new("hw:CARD=Camera,DEV=0");
        cfg_r.discard_initial_ms = 0;
        cfg_r.channel_mode = AcousticChannelMode::Right;
        let mut pump_r = AcousticPcmPump::new(cfg_r).unwrap();
        let pre = vec![0u8; 4098]; // 1024 frames + 2 dangling bytes
        assert!(!pump_r.ingest_bytes(&pre, 30, 30_000_000));
        assert!(pump_r.pop_next_window().is_some());
        assert_eq!(pump_r.buffered_bytes(), 2);

        let mut right_only = Vec::with_capacity(2 + 2048 * 4);
        right_only.extend_from_slice(&[0xAA, 0xBB]); // completes discarded pre-gap frame
        for i in 0..2048 {
            let t = i as f64 / 48_000.0;
            let s = (12_000.0 * (2.0 * std::f64::consts::PI * 1_000.0 * t).sin()).round() as i16;
            right_only.extend_from_slice(&0i16.to_le_bytes());
            right_only.extend_from_slice(&s.to_le_bytes());
        }
        assert!(pump_r.ingest_bytes(&right_only[..1], 300, 300_000_000));
        assert_eq!(pump_r.buffered_bytes(), 0);
        let post = pump_r.push_bytes(&right_only[1..], 343, 343_000_000);
        assert_eq!(post.len(), 2);
        assert!(post[0].discontinuity && !post[0].valid);
        assert!(!post[1].discontinuity && post[1].valid);
        assert!(
            post[1].features.rms_dbfs > -20.0,
            "right-channel alignment must survive mid-frame wall-clock gap, got {}",
            post[1].features.rms_dbfs
        );

        // Pass 4 N1: Initial 1..=3 byte stereo fragment followed by 499 ms gap must detect
        // the gap, discard the stale fragment + ambiguous batch, and preserve exact alignment.
        for frag_len in 1..=3usize {
            let mut cfg_n1 = AcousticConfig::new("hw:CARD=Camera,DEV=0");
            cfg_n1.discard_initial_ms = 0;
            let mut pump_n1 = AcousticPcmPump::new(cfg_n1).unwrap();
            let frag = vec![0x7Fu8; frag_len];
            assert!(!pump_n1.ingest_bytes(&frag, 1, 1_000_000));
            let mut tail_plus_win = vec![0u8; 4 - frag_len];
            tail_plus_win.extend_from_slice(&const_pcm[..4096]);
            assert!(
                pump_n1.ingest_bytes(&tail_plus_win, 500, 500_000_000),
                "499 ms gap after {frag_len}-byte initial fragment must trigger wall-clock gap"
            );
            assert_eq!(pump_n1.buffered_bytes(), 0);
            let fresh = pump_n1.push_bytes(&const_pcm, 543, 543_000_000);
            assert_eq!(fresh.len(), 2);
            assert!(fresh[0].discontinuity && !fresh[0].valid);
            assert!(fresh[0].features.rms_dbfs <= -119.0);
            assert!(!fresh[1].discontinuity && fresh[1].valid);
            assert!(fresh[1].features.rms_dbfs <= -119.0);
        }
    }
}
