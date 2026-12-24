//! Pure, deterministic streaming STFT feature extraction and causal idle-baseline
//! tracking for `AcousticFeatures` (`mouse.acoustic.features.v1`).
//!
//! Shared between live Pi capture (`moused`) and offline replay importers
//! (`mouse gym sensors --acoustic`) so live and offline features agree bit-for-bit.
//! Performs no I/O, spawns no threads, and reuses preallocated scratch buffers
//! across frames.

use std::f64::consts::PI;

use serde::{Deserialize, Serialize};

use crate::{Error, sensors::AcousticFeatures};

/// Default Hann STFT analysis window (1024 samples ≈ 21.33 ms at 48 kHz).
pub const DEFAULT_WINDOW_SAMPLES: usize = 1024;
/// Raw signed 16-bit PCM clipping threshold (~-0.002 dBFS, matching Phase 1).
pub const CLIP_THRESHOLD_I16: i16 = 32_760;
/// Linear power floor corresponding to `-120.0 dB`.
pub const POWER_FLOOR: f64 = 1e-12;

/// Channel selection policy for stereo/mono capture streams.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AcousticChannelMode {
    /// Calibrate causally from window 0 only (`left`/`right` if `|L-R| > 6 dB`,
    /// `left` if anti-phase `corr < -0.5`, else `mix`), then freeze for the stream.
    #[default]
    Auto,
    Left,
    Right,
    Mix,
}

impl AcousticChannelMode {
    pub fn parse(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "auto" => Some(Self::Auto),
            "left" => Some(Self::Left),
            "right" => Some(Self::Right),
            "mix" => Some(Self::Mix),
            _ => None,
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Auto => "auto",
            Self::Left => "left",
            Self::Right => "right",
            Self::Mix => "mix",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ResolvedChannel {
    Left,
    Right,
    Mix,
}

/// Configuration for [`AcousticExtractor`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AcousticExtractorConfig {
    pub sample_rate_hz: u32,
    pub channels: u16,
    pub window_samples: usize,
    pub hop_samples: usize,
    pub channel_mode: AcousticChannelMode,
}

impl Default for AcousticExtractorConfig {
    fn default() -> Self {
        Self {
            sample_rate_hz: 48_000,
            channels: 2,
            window_samples: DEFAULT_WINDOW_SAMPLES,
            hop_samples: DEFAULT_WINDOW_SAMPLES,
            channel_mode: AcousticChannelMode::Auto,
        }
    }
}

/// Preallocated streaming Hann-windowed STFT extractor producing [`AcousticFeatures`].
pub struct AcousticExtractor {
    cfg: AcousticExtractorConfig,
    df: f64,
    bins: usize,
    hann: Vec<f64>,
    win_energy: f64,
    bit_rev: Vec<usize>,
    twiddles: Vec<Vec<(f64, f64)>>,
    resolved: Option<(ResolvedChannel, String)>,
    left_f32: Vec<f32>,
    right_f32: Vec<f32>,
    mono: Vec<f32>,
    fft_buf: Vec<(f64, f64)>,
    psd: Vec<f64>,
    cur_log: Vec<f64>,
    prev_log: Vec<f64>,
    has_prev_log: bool,
    tonal_scratch: Vec<f64>,
}

impl AcousticExtractor {
    pub fn new(cfg: AcousticExtractorConfig) -> Result<Self, Error> {
        if cfg.sample_rate_hz == 0 {
            return Err(Error::Invalid("acoustic sample_rate_hz must be positive"));
        }
        if cfg.channels == 0 || cfg.channels > 2 {
            return Err(Error::Invalid("acoustic channels must be 1 or 2"));
        }
        if cfg.channels == 1 && cfg.channel_mode == AcousticChannelMode::Right {
            return Err(Error::Invalid(
                "right acoustic channel requested on mono input",
            ));
        }
        let n = cfg.window_samples;
        if n < 64 || !n.is_power_of_two() || u32::try_from(n).is_err() {
            return Err(Error::Invalid(
                "acoustic window_samples must be a power of two >= 64",
            ));
        }
        if cfg.hop_samples == 0 || u32::try_from(cfg.hop_samples).is_err() {
            return Err(Error::Invalid("acoustic hop_samples must be positive"));
        }

        let df = f64::from(cfg.sample_rate_hz) / n as f64;
        let bins = n / 2 + 1;
        let hann: Vec<f64> = (0..n)
            .map(|i| 0.5 * (1.0 - (2.0 * PI * i as f64 / (n - 1) as f64).cos()))
            .collect();
        let win_energy: f64 = hann.iter().map(|w| w * w).sum();

        // Precompute bit-reversal table and per-stage FFT twiddle factors once.
        let mut bit_rev = vec![0usize; n];
        let mut j = 0usize;
        for slot in &mut bit_rev {
            *slot = j;
            let mut bit = n >> 1;
            while j & bit != 0 {
                j ^= bit;
                bit >>= 1;
            }
            j ^= bit;
        }
        let mut twiddles = Vec::new();
        let mut len = 2usize;
        while len <= n {
            let half = len / 2;
            // Use the exact Phase 1 multiplicative recurrence so floating-point
            // rounding and spectral-peak tie-breaking remain bit-for-bit identical.
            let angle = -2.0 * PI / len as f64;
            let wlen = (angle.cos(), angle.sin());
            let mut w = (1.0f64, 0.0f64);
            let mut stage = Vec::with_capacity(half);
            for _ in 0..half {
                stage.push(w);
                w = (w.0 * wlen.0 - w.1 * wlen.1, w.0 * wlen.1 + w.1 * wlen.0);
            }
            twiddles.push(stage);
            len <<= 1;
        }

        Ok(Self {
            cfg,
            df,
            bins,
            hann,
            win_energy,
            bit_rev,
            twiddles,
            resolved: None,
            left_f32: vec![0.0; n],
            right_f32: vec![0.0; n],
            mono: vec![0.0; n],
            fft_buf: vec![(0.0, 0.0); n],
            psd: vec![0.0; bins],
            cur_log: vec![0.0; bins],
            prev_log: vec![0.0; bins],
            has_prev_log: false,
            tonal_scratch: Vec::with_capacity(bins),
        })
    }

    pub fn config(&self) -> AcousticExtractorConfig {
        self.cfg
    }

    /// Frozen channel label once the first window has calibrated (`None` before window 0).
    pub fn analysis_channel(&self) -> Option<&str> {
        self.resolved.as_ref().map(|(_, name)| name.as_str())
    }

    /// Calibration identifier matching `mouse gym sensors --acoustic` (e.g. `48000hz_mix(auto)_n1024_h1024`).
    pub fn calibration_string(&self) -> Option<String> {
        let ch = self.analysis_channel()?;
        Some(format!(
            "{}hz_{}_n{}_h{}",
            self.cfg.sample_rate_hz, ch, self.cfg.window_samples, self.cfg.hop_samples
        ))
    }

    /// Fallback calibration string when only invalid/discontinuity windows have been seen
    /// and automatic stereo calibration has not yet been locked.
    pub fn calibration_string_or_default(&self) -> String {
        self.calibration_string().unwrap_or_else(|| {
            format!(
                "{}hz_{}_n{}_h{}",
                self.cfg.sample_rate_hz,
                self.cfg.channel_mode.as_str(),
                self.cfg.window_samples,
                self.cfg.hop_samples
            )
        })
    }

    /// Reset frame-to-frame spectral flux continuity across an xrun, gap, or device reconnect.
    pub fn reset_continuity(&mut self) {
        self.has_prev_log = false;
    }

    /// Process one complete window of raw interleaved signed 16-bit little-endian PCM bytes.
    ///
    /// `pcm_bytes.len()` must equal `window_samples * channels * 2`.
    pub fn process_interleaved_s16le(
        &mut self,
        pcm_bytes: &[u8],
        discontinuity: bool,
    ) -> Result<AcousticFeatures, Error> {
        let n = self.cfg.window_samples;
        let ch = usize::from(self.cfg.channels);
        let expected = n * ch * 2;
        if pcm_bytes.len() != expected {
            return Err(Error::Invalid("unexpected PCM byte length for window"));
        }
        let mut clipped = false;
        let clip_u16 = CLIP_THRESHOLD_I16 as u16;
        if ch == 1 {
            for (i, chunk) in pcm_bytes.as_chunks::<2>().0.iter().enumerate() {
                let s = i16::from_le_bytes(*chunk);
                if s.unsigned_abs() >= clip_u16 {
                    clipped = true;
                }
                self.left_f32[i] = f32::from(s) / 32_768.0;
            }
            self.compute_window(false, clipped, discontinuity)
        } else {
            for (i, chunk) in pcm_bytes.as_chunks::<4>().0.iter().enumerate() {
                let l = i16::from_le_bytes([chunk[0], chunk[1]]);
                let r = i16::from_le_bytes([chunk[2], chunk[3]]);
                if l.unsigned_abs() >= clip_u16 || r.unsigned_abs() >= clip_u16 {
                    clipped = true;
                }
                self.left_f32[i] = f32::from(l) / 32_768.0;
                self.right_f32[i] = f32::from(r) / 32_768.0;
            }
            self.compute_window(true, clipped, discontinuity)
        }
    }

    /// Process one complete window of normalized `[-1.0, 1.0]` f32 samples.
    pub fn process_window_f32(
        &mut self,
        left: &[f32],
        right: Option<&[f32]>,
        discontinuity: bool,
    ) -> Result<AcousticFeatures, Error> {
        let n = self.cfg.window_samples;
        if left.len() != n {
            return Err(Error::Invalid("left channel window length mismatch"));
        }
        let has_right = match (self.cfg.channels, right) {
            (1, None) => false,
            (2, Some(r)) if r.len() == n => true,
            _ => return Err(Error::Invalid("right channel presence/length mismatch")),
        };
        let clip_thresh = f32::from(CLIP_THRESHOLD_I16) / 32_768.0;
        let mut clipped = false;
        for (dst, &src) in self.left_f32.iter_mut().zip(left.iter()) {
            if !src.is_finite() {
                return Err(Error::Invalid("nonfinite audio sample"));
            }
            if src.abs() >= clip_thresh {
                clipped = true;
            }
            *dst = src;
        }
        if let Some(r) = right {
            for (dst, &src) in self.right_f32.iter_mut().zip(r.iter()) {
                if !src.is_finite() {
                    return Err(Error::Invalid("nonfinite audio sample"));
                }
                if src.abs() >= clip_thresh {
                    clipped = true;
                }
                *dst = src;
            }
        }
        self.compute_window(has_right, clipped, discontinuity)
    }

    fn resolve_channel(
        &mut self,
        has_right: bool,
        discontinuity: bool,
    ) -> (ResolvedChannel, String) {
        if let Some(ref existing) = self.resolved {
            return existing.clone();
        }
        // Never allow a corrupted discontinuity window (e.g. after overflow/xrun) to
        // permanently lock automatic channel calibration; use a temporary fallback until
        // the first clean window arrives.
        if discontinuity && self.cfg.channel_mode == AcousticChannelMode::Auto {
            return if has_right {
                (ResolvedChannel::Mix, "mix(auto)".to_owned())
            } else {
                (ResolvedChannel::Left, "left".to_owned())
            };
        }
        let chosen = match (self.cfg.channel_mode, has_right) {
            (AcousticChannelMode::Left, _) => (ResolvedChannel::Left, "left".to_owned()),
            (AcousticChannelMode::Right, true) => (ResolvedChannel::Right, "right".to_owned()),
            (AcousticChannelMode::Right, false) => (ResolvedChannel::Left, "left".to_owned()),
            (AcousticChannelMode::Mix, true) => (ResolvedChannel::Mix, "mix".to_owned()),
            (AcousticChannelMode::Mix, false) => (ResolvedChannel::Left, "left".to_owned()),
            (AcousticChannelMode::Auto, false) => (ResolvedChannel::Left, "left".to_owned()),
            (AcousticChannelMode::Auto, true) => {
                let (corr, bal_db) = stereo_corr_balance(&self.left_f32, &self.right_f32);
                if bal_db > 6.0 {
                    (ResolvedChannel::Left, "left(auto)".to_owned())
                } else if bal_db < -6.0 {
                    (ResolvedChannel::Right, "right(auto)".to_owned())
                } else if corr < -0.5 {
                    (ResolvedChannel::Left, "left(auto)".to_owned())
                } else {
                    (ResolvedChannel::Mix, "mix(auto)".to_owned())
                }
            }
        };
        self.resolved = Some(chosen.clone());
        chosen
    }

    fn compute_window(
        &mut self,
        has_right: bool,
        clipped: bool,
        discontinuity: bool,
    ) -> Result<AcousticFeatures, Error> {
        let n = self.cfg.window_samples;
        let (resolved_ch, channel_name) = self.resolve_channel(has_right, discontinuity);
        match resolved_ch {
            ResolvedChannel::Left => self.mono.copy_from_slice(&self.left_f32),
            ResolvedChannel::Right => self.mono.copy_from_slice(&self.right_f32),
            ResolvedChannel::Mix => {
                for i in 0..n {
                    self.mono[i] = 0.5 * (self.left_f32[i] + self.right_f32[i]);
                }
            }
        }

        let n_f64 = n as f64;
        let mean_seg: f64 = self.mono.iter().map(|&v| f64::from(v)).sum::<f64>() / n_f64;
        let var_seg: f64 = self
            .mono
            .iter()
            .map(|&v| {
                let d = f64::from(v) - mean_seg;
                d * d
            })
            .sum::<f64>()
            / n_f64;
        let rms_mono_dbfs = 10.0 * (var_seg + POWER_FLOOR).log10();

        for i in 0..n {
            let windowed = (f64::from(self.mono[i]) - mean_seg) * self.hann[i];
            self.fft_buf[self.bit_rev[i]] = (windowed, 0.0);
        }
        fft_stages_in_place(&mut self.fft_buf, &self.twiddles);

        let norm = n_f64 * self.win_energy;
        for k in 0..self.bins {
            let (re, im) = self.fft_buf[k];
            let mag2 = re * re + im * im;
            let scale = if k == 0 || k == n / 2 { 1.0 } else { 2.0 };
            self.psd[k] = scale * mag2 / norm;
        }

        let sub_db = band_power_db(&self.psd, self.df, 20.0, 100.0);
        let low_db = band_power_db(&self.psd, self.df, 100.0, 400.0);
        let mid_db = band_power_db(&self.psd, self.df, 400.0, 1500.0);
        let hi_db = band_power_db(&self.psd, self.df, 1500.0, 6000.0);
        let ultra_db = band_power_db(&self.psd, self.df, 6000.0, 20000.0);
        let (peak_hz, _, _) =
            tonal_peak(&self.psd, self.df, 100.0, 20000.0, &mut self.tonal_scratch);
        let (low_mid_peak_hz, _, low_mid_tonality_db) =
            tonal_peak(&self.psd, self.df, 100.0, 6000.0, &mut self.tonal_scratch);

        for (dst, &p) in self.cur_log.iter_mut().zip(self.psd.iter()) {
            *dst = 10.0 * (p + POWER_FLOOR).log10();
        }
        let spectral_flux = if discontinuity {
            self.has_prev_log = false;
            0.0
        } else {
            let flux = if self.has_prev_log {
                let mut sum = 0.0;
                let mut count = 0usize;
                for k in 1..self.bins {
                    let f = k as f64 * self.df;
                    if (100.0..6000.0).contains(&f) {
                        let diff = self.cur_log[k] - self.prev_log[k];
                        if diff > 0.0 {
                            sum += diff;
                        }
                        count += 1;
                    }
                }
                if count > 0 { sum / count as f64 } else { 0.0 }
            } else {
                0.0
            };
            if clipped {
                self.has_prev_log = false;
            } else {
                self.prev_log.copy_from_slice(&self.cur_log);
                self.has_prev_log = true;
            }
            flux
        };

        let features = AcousticFeatures {
            sample_rate_hz: self.cfg.sample_rate_hz,
            window_samples: self.cfg.window_samples as u32,
            hop_samples: self.cfg.hop_samples as u32,
            analysis_channel: channel_name,
            rms_dbfs: round2(rms_mono_dbfs.clamp(-120.0, 100.0)),
            sub_db: round2(sub_db.clamp(-120.0, 100.0)),
            low_db: round2(low_db.clamp(-120.0, 100.0)),
            mid_db: round2(mid_db.clamp(-120.0, 100.0)),
            hi_db: round2(hi_db.clamp(-120.0, 100.0)),
            ultra_db: round2(ultra_db.clamp(-120.0, 100.0)),
            peak_hz: round1(peak_hz),
            low_mid_peak_hz: round1(low_mid_peak_hz),
            low_mid_tonality_db: round2(low_mid_tonality_db.clamp(0.0, 200.0)),
            spectral_flux: round3(spectral_flux.clamp(0.0, 1_000.0)),
            clipped,
        };
        Ok(features)
    }
}

/// Baseline-relative live acoustic deltas computed strictly causally against
/// stationary idle linear-power estimates.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct AcousticDelta {
    pub delta_rms_db: f64,
    pub delta_low_db: f64,
    pub delta_mid_db: f64,
    pub delta_hi_db: f64,
    pub transient: bool,
}

/// Causal stationary-idle noise-floor tracker operating in linear power.
///
/// Only callers that know the rover and gimbal are stationary should call
/// [`AcousticBaseline::observe_idle`].
#[derive(Clone, Debug)]
pub struct AcousticBaseline {
    alpha: f64,
    min_samples: u64,
    samples: u64,
    rms_p: f64,
    low_p: f64,
    mid_p: f64,
    hi_p: f64,
}

impl Default for AcousticBaseline {
    fn default() -> Self {
        Self::new(0.05, 20)
    }
}

impl AcousticBaseline {
    pub fn new(alpha: f64, min_samples: u64) -> Self {
        Self {
            alpha: alpha.clamp(0.001, 0.5),
            min_samples: min_samples.max(1),
            samples: 0,
            rms_p: 0.0,
            low_p: 0.0,
            mid_p: 0.0,
            hi_p: 0.0,
        }
    }

    pub fn reset(&mut self) {
        self.samples = 0;
        self.rms_p = 0.0;
        self.low_p = 0.0;
        self.mid_p = 0.0;
        self.hi_p = 0.0;
    }

    pub fn samples(&self) -> u64 {
        self.samples
    }

    pub fn is_ready(&self) -> bool {
        self.samples >= self.min_samples
    }

    pub fn baseline_rms_dbfs(&self) -> Option<f64> {
        self.is_ready().then(|| round2(power_to_db(self.rms_p)))
    }

    /// Update the stationary-idle noise floor from one clean, unclipped idle frame.
    pub fn observe_idle(&mut self, f: &AcousticFeatures) {
        if f.clipped
            || ![f.rms_dbfs, f.low_db, f.mid_db, f.hi_db]
                .into_iter()
                .all(f64::is_finite)
        {
            return;
        }
        let rms = db_to_power(f.rms_dbfs);
        let low = db_to_power(f.low_db);
        let mid = db_to_power(f.mid_db);
        let hi = db_to_power(f.hi_db);
        self.samples += 1;
        if self.samples <= self.min_samples {
            // Exact running arithmetic mean in linear power during warm-up.
            let w = 1.0 / self.samples as f64;
            self.rms_p += (rms - self.rms_p) * w;
            self.low_p += (low - self.low_p) * w;
            self.mid_p += (mid - self.mid_p) * w;
            self.hi_p += (hi - self.hi_p) * w;
        } else {
            let a = self.alpha;
            self.rms_p = (1.0 - a) * self.rms_p + a * rms;
            self.low_p = (1.0 - a) * self.low_p + a * low;
            self.mid_p = (1.0 - a) * self.mid_p + a * mid;
            self.hi_p = (1.0 - a) * self.hi_p + a * hi;
        }
    }

    /// Compare one observation against the currently frozen causal baseline.
    pub fn compare(&self, f: &AcousticFeatures) -> Option<AcousticDelta> {
        if !self.is_ready() {
            return None;
        }
        let delta_rms_db = round2(f.rms_dbfs - power_to_db(self.rms_p));
        let delta_low_db = round2(f.low_db - power_to_db(self.low_p));
        let delta_mid_db = round2(f.mid_db - power_to_db(self.mid_p));
        let delta_hi_db = round2(f.hi_db - power_to_db(self.hi_p));
        // Calibrated against non-overlapping 1024-sample idle floor (p95 flux ~3.8 dB)
        // vs. carpet-lip / start impulses (flux >= 6.0 dB with >= +6 dB RMS excess, or
        // >= +15 dB low-band impact spike).
        let transient = (f.spectral_flux >= 6.0 && delta_rms_db >= 6.0) || delta_low_db >= 15.0;
        Some(AcousticDelta {
            delta_rms_db,
            delta_low_db,
            delta_mid_db,
            delta_hi_db,
            transient,
        })
    }
}

fn db_to_power(db: f64) -> f64 {
    10.0_f64.powf(db.clamp(-120.0, 100.0) / 10.0)
}

fn power_to_db(power: f64) -> f64 {
    10.0 * power.max(POWER_FLOOR).log10()
}

fn stereo_corr_balance(left: &[f32], right: &[f32]) -> (f64, f64) {
    let n = left.len().max(1) as f64;
    let mean_l = left.iter().map(|&v| f64::from(v)).sum::<f64>() / n;
    let var_l = left
        .iter()
        .map(|&v| {
            let d = f64::from(v) - mean_l;
            d * d
        })
        .sum::<f64>()
        / n;
    let rms_l = var_l.sqrt();
    let dbfs_l = 10.0 * (var_l + POWER_FLOOR).log10();

    let mean_r = right.iter().map(|&v| f64::from(v)).sum::<f64>() / n;
    let var_r = right
        .iter()
        .map(|&v| {
            let d = f64::from(v) - mean_r;
            d * d
        })
        .sum::<f64>()
        / n;
    let rms_r = var_r.sqrt();
    let dbfs_r = 10.0 * (var_r + POWER_FLOOR).log10();

    let cov = left
        .iter()
        .zip(right.iter())
        .map(|(&a, &b)| (f64::from(a) - mean_l) * (f64::from(b) - mean_r))
        .sum::<f64>()
        / n;
    let corr = if rms_l > 1e-9 && rms_r > 1e-9 {
        (cov / (rms_l * rms_r)).clamp(-1.0, 1.0)
    } else {
        0.0
    };
    (corr, dbfs_l - dbfs_r)
}

fn fft_stages_in_place(buf: &mut [(f64, f64)], twiddles: &[Vec<(f64, f64)>]) {
    let n = buf.len();
    for (stage_idx, stage_tw) in twiddles.iter().enumerate() {
        let half = 1usize << stage_idx;
        let len = half << 1;
        let mut i = 0usize;
        while i < n {
            for (k, &(wr, wi)) in stage_tw.iter().enumerate() {
                let u = buf[i + k];
                let v = buf[i + k + half];
                let tr = wr * v.0 - wi * v.1;
                let ti = wr * v.1 + wi * v.0;
                buf[i + k] = (u.0 + tr, u.1 + ti);
                buf[i + k + half] = (u.0 - tr, u.1 - ti);
            }
            i += len;
        }
    }
}

fn band_power_db(psd: &[f64], df: f64, f_lo: f64, f_hi: f64) -> f64 {
    let mut sum = 0.0;
    for (k, &p) in psd.iter().enumerate().skip(1) {
        let f = k as f64 * df;
        if f >= f_lo && f < f_hi {
            sum += p;
        }
    }
    10.0 * (sum + POWER_FLOOR).log10()
}

fn tonal_peak(
    psd: &[f64],
    df: f64,
    f_lo: f64,
    f_hi: f64,
    scratch: &mut Vec<f64>,
) -> (f64, f64, f64) {
    scratch.clear();
    let mut best_p = -1.0f64;
    let mut best_hz = 0.0f64;
    for (k, &p) in psd.iter().enumerate().skip(1) {
        let f = k as f64 * df;
        if f >= f_lo && f < f_hi {
            scratch.push(p);
            if p > best_p {
                best_p = p;
                best_hz = f;
            }
        }
    }
    if scratch.is_empty() {
        return (0.0, -120.0, 0.0);
    }
    scratch.sort_by(|a, b| a.total_cmp(b));
    let idx = ((scratch.len() - 1) as f64 * 0.50).round() as usize;
    let med = scratch[idx];
    let peak_db = 10.0 * (best_p + POWER_FLOOR).log10();
    let med_db = 10.0 * (med + POWER_FLOOR).log10();
    (best_hz, peak_db, (peak_db - med_db).max(0.0))
}

fn round1(v: f64) -> f64 {
    (v * 10.0).round() / 10.0
}

fn round2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Payload;

    #[test]
    fn extractor_recovers_tone_enforces_causal_channel_lock_and_resets_flux() {
        let rate = 48_000u32;
        let n = 1024usize;
        let mut ex = AcousticExtractor::new(AcousticExtractorConfig {
            sample_rate_hz: rate,
            channels: 2,
            window_samples: n,
            hop_samples: n,
            channel_mode: AcousticChannelMode::Auto,
        })
        .unwrap();

        // Window 0: loud 1078 Hz tone on left, quiet on right -> locks left(auto).
        let mut w0 = Vec::with_capacity(n * 4);
        for i in 0..n {
            let t = i as f64 / f64::from(rate);
            let l = (10_000.0 * (2.0 * PI * 1078.125 * t).sin()).round() as i16;
            w0.extend_from_slice(&l.to_le_bytes());
            w0.extend_from_slice(&0i16.to_le_bytes());
        }
        let f0 = ex.process_interleaved_s16le(&w0, false).unwrap();
        f0.validate().unwrap();
        assert_eq!(f0.analysis_channel, "left(auto)");
        assert!((f0.low_mid_peak_hz - 1078.1).abs() <= 1.0);
        assert!(f0.low_mid_tonality_db > 30.0);
        assert_eq!(f0.spectral_flux, 0.0);
        assert!(!f0.clipped);

        // Window 1: flip energy to right channel -> channel must remain frozen to left(auto)!
        let mut w1 = Vec::with_capacity(n * 4);
        for i in 0..n {
            let t = i as f64 / f64::from(rate);
            let r = (12_000.0 * (2.0 * PI * 1078.125 * t).sin()).round() as i16;
            w1.extend_from_slice(&0i16.to_le_bytes());
            w1.extend_from_slice(&r.to_le_bytes());
        }
        let f1 = ex.process_interleaved_s16le(&w1, false).unwrap();
        assert_eq!(f1.analysis_channel, "left(auto)");
        assert!(f1.rms_dbfs <= -119.0);

        // Window 2: strong narrowband onset on left -> positive spectral flux.
        let f2 = ex.process_interleaved_s16le(&w0, false).unwrap();
        assert!(
            f2.spectral_flux > 1.5,
            "expected positive tonal onset flux, got {}",
            f2.spectral_flux
        );

        // Discontinuity resets flux to 0.0.
        let f3 = ex.process_interleaved_s16le(&w0, true).unwrap();
        assert_eq!(f3.spectral_flux, 0.0);
        // Next clean frame after discontinuity also starts with 0.0 flux.
        let f4 = ex.process_interleaved_s16le(&w0, false).unwrap();
        assert_eq!(f4.spectral_flux, 0.0);
    }

    #[test]
    fn baseline_tracks_linear_power_and_flags_transients() {
        let mut base = AcousticBaseline::new(0.1, 4);
        let quiet = AcousticFeatures {
            sample_rate_hz: 48_000,
            window_samples: 1024,
            hop_samples: 1024,
            analysis_channel: "mix(auto)".to_owned(),
            rms_dbfs: -50.0,
            sub_db: -60.0,
            low_db: -55.0,
            mid_db: -52.0,
            hi_db: -54.0,
            ultra_db: -70.0,
            peak_hz: 1000.0,
            low_mid_peak_hz: 1000.0,
            low_mid_tonality_db: 5.0,
            spectral_flux: 0.3,
            clipped: false,
        };
        for _ in 0..3 {
            base.observe_idle(&quiet);
            assert!(!base.is_ready());
        }
        base.observe_idle(&quiet);
        assert!(base.is_ready());
        assert_eq!(base.baseline_rms_dbfs(), Some(-50.0));

        let steady = base.compare(&quiet).unwrap();
        assert!((steady.delta_rms_db).abs() < 0.05);
        assert!(!steady.transient);

        // Quiet non-overlapping idle frames naturally reach flux ~3.5 dB without being transients.
        let idle_jitter = AcousticFeatures {
            spectral_flux: 3.8,
            ..quiet.clone()
        };
        assert!(!base.compare(&idle_jitter).unwrap().transient);

        let impact = AcousticFeatures {
            rms_dbfs: -30.0,
            low_db: -35.0,
            mid_db: -34.0,
            hi_db: -36.0,
            spectral_flux: 6.5,
            ..quiet.clone()
        };
        let d = base.compare(&impact).unwrap();
        assert!((d.delta_rms_db - 20.0).abs() < 0.05);
        assert!((d.delta_low_db - 20.0).abs() < 0.05);
        assert!(d.transient);

        // N5: Silence (-120 dBFS) must not double-add POWER_FLOOR (-116.99 dBFS / -3.01 dB).
        let mut silent_base = AcousticBaseline::new(0.05, 20);
        let silent = AcousticFeatures {
            rms_dbfs: -120.0,
            sub_db: -120.0,
            low_db: -120.0,
            mid_db: -120.0,
            hi_db: -120.0,
            ultra_db: -120.0,
            ..quiet.clone()
        };
        for _ in 0..20 {
            silent_base.observe_idle(&silent);
        }
        assert_eq!(silent_base.baseline_rms_dbfs(), Some(-120.0));
        assert_eq!(silent_base.compare(&silent).unwrap().delta_rms_db, 0.0);

        // Linear-power arithmetic mean of -20 dB (0.01) and -30 dB (0.001) = 0.0055 (-22.60 dB).
        let mut mixed = AcousticBaseline::new(0.05, 2);
        mixed.observe_idle(&AcousticFeatures {
            rms_dbfs: -20.0,
            ..quiet.clone()
        });
        mixed.observe_idle(&AcousticFeatures {
            rms_dbfs: -30.0,
            ..quiet
        });
        assert!((mixed.baseline_rms_dbfs().unwrap() - (-22.60)).abs() <= 0.02);
    }

    #[test]
    fn clipping_threshold_and_discontinuity_auto_channel_deferral() {
        let mut ex = AcousticExtractor::new(AcousticExtractorConfig {
            sample_rate_hz: 48_000,
            channels: 2,
            window_samples: 1024,
            hop_samples: 1024,
            channel_mode: AcousticChannelMode::Auto,
        })
        .unwrap();

        // N6: Discontinuity on window 0 must NOT lock Auto channel calibration.
        let mut left_bad = Vec::with_capacity(1024 * 4);
        let mut right_good = Vec::with_capacity(1024 * 4);
        for i in 0..1024 {
            let t = i as f64 / 48_000.0;
            let s = (8_000.0 * (2.0 * PI * 1_000.0 * t).sin()).round() as i16;
            left_bad.extend_from_slice(&s.to_le_bytes());
            left_bad.extend_from_slice(&0i16.to_le_bytes());
            right_good.extend_from_slice(&0i16.to_le_bytes());
            right_good.extend_from_slice(&s.to_le_bytes());
        }
        let d0 = ex.process_interleaved_s16le(&left_bad, true).unwrap();
        assert_eq!(d0.spectral_flux, 0.0);
        assert!(ex.analysis_channel().is_none());
        let g1 = ex.process_interleaved_s16le(&right_good, false).unwrap();
        assert_eq!(g1.analysis_channel, "right(auto)");
        assert!(g1.rms_dbfs > -20.0);

        // B5: Sample 32_720 is below CLIP_THRESHOLD_I16 (32_760) and must NOT clip;
        // 32_760 must clip.
        let mut below = vec![0u8; 1024 * 4];
        below[2..4].copy_from_slice(&32_720i16.to_le_bytes());
        assert!(!ex.process_interleaved_s16le(&below, false).unwrap().clipped);
        let mut at_thresh = vec![0u8; 1024 * 4];
        at_thresh[2..4].copy_from_slice(&32_760i16.to_le_bytes());
        assert!(
            ex.process_interleaved_s16le(&at_thresh, false)
                .unwrap()
                .clipped
        );
    }
}
