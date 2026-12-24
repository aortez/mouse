//! Offline Phase 1 vibro-acoustic analyzer (`mouse gym acoustic`, #25).
//!
//! Reads synchronized `mouse.acoustic.recording.v1` bundles (`manifest.json`,
//! `audio.wav`, `telemetry.ndjson`) produced by `scripts/record-acoustic.py`,
//! computes causal Hann-windowed STFT features (`mouse.acoustic.v1`), and
//! evaluates baseline-subtracted regime separation without touching `moused`.
//!
//! Causal contract (aligned with `docs/brain.md`):
//! - Each STFT frame is stamped at the end of its causal sample window
//!   (`captured_ms`) and mapped to floored `moused_mono_ms` and Pi monotonic
//!   `frame_end_mono_ns` via `manifest.clock`. Pre-epoch frames stay `unaligned`.
//! - Telemetry joins enforce BOTH capture-time eligibility (`mono_ms <= frame_end`)
//!   and Pi monotonic receipt eligibility (`arrival_mono_ns <= frame_end_mono_ns`),
//!   with separate freshness caps for wheel telemetry (`--max-telemetry-age-ms`,
//!   default `500 ms`, governing wheel-aligned `ok` status) and supplementary
//!   HTTP `/status` snapshots (`1500 ms`).
//! - Recorded ALSA overruns (`xrun_events`) and suspected sample-loss gaps mark
//!   overlapping frames `xrun_gap`, reset spectral-flux history across the fault,
//!   and invalidate subsequent sample-clock alignment (`unaligned`) until resync.

use std::f64::consts::PI;
use std::fs::{self, File};
use std::io::{BufRead, BufReader};
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

pub const RECORDING_SCHEMA: &str = "mouse.acoustic.recording.v1";
pub const FEATURE_SCHEMA: &str = "mouse.acoustic.v1";

const DEFAULT_WINDOW_SAMPLES: usize = 1024;
const DEFAULT_HOP_SAMPLES: usize = 512;
const DEFAULT_MAX_TEL_AGE_MS: u64 = 500;
const DEFAULT_MAX_STATUS_AGE_MS: u64 = 1_500;
const POWER_FLOOR: f64 = 1e-12;
const CLIP_THRESHOLD: i16 = 32_760;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ChannelMode {
    Auto,
    Left,
    Right,
    Mix,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ResolvedChannel {
    Left,
    Right,
    Mix,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FrameStatus {
    Ok,
    Clipped,
    XrunGap,
    Unaligned,
}

#[derive(Clone, Debug, Default, Deserialize)]
struct RecordingManifest {
    #[serde(default)]
    schema: String,
    #[serde(default)]
    label: String,
    #[serde(default)]
    note: String,
    #[serde(default = "default_audio_file")]
    audio_file: String,
    #[serde(default = "default_telemetry_file")]
    telemetry_file: String,
    #[serde(default)]
    clock: ManifestClock,
    #[serde(default)]
    audio: ManifestAudio,
}

impl RecordingManifest {
    fn with_default_filenames(schema: &str, label: String) -> Self {
        Self {
            schema: schema.to_owned(),
            label,
            audio_file: default_audio_file(),
            telemetry_file: default_telemetry_file(),
            ..Self::default()
        }
    }
}

fn default_audio_file() -> String {
    "audio.wav".to_owned()
}

fn default_telemetry_file() -> String {
    "telemetry.ndjson".to_owned()
}

#[derive(Clone, Debug, Default, Deserialize)]
struct ManifestClock {
    #[serde(default)]
    domain: String,
    #[serde(default)]
    moused_epoch_mono_ns: Option<u64>,
    #[serde(default)]
    audio_start_mono_ns: Option<u64>,
    #[serde(default)]
    audio_end_mono_ns: Option<u64>,
    #[serde(default)]
    audio_start_moused_ms: Option<f64>,
    #[serde(default)]
    clock_uncertainty_ms: Option<f64>,
}

#[derive(Clone, Debug, Default, Deserialize)]
struct ManifestAudio {
    #[serde(default)]
    device: String,
    #[serde(default)]
    card: Option<String>,
    #[serde(default)]
    sample_rate_hz: u32,
    #[serde(default)]
    channels: u16,
    #[serde(default)]
    frames: Option<u64>,
    #[serde(default)]
    xruns: u64,
    #[serde(default)]
    xrun_events: Vec<AudioXrunEvent>,
    #[serde(default)]
    gap_events: Vec<AudioGapEvent>,
}

#[derive(Clone, Debug, Default, Deserialize)]
struct AudioXrunEvent {
    #[serde(default)]
    frame_index: usize,
    #[serde(default)]
    arrival_mono_ns: Option<u64>,
}

#[derive(Clone, Debug, Default, Deserialize)]
struct AudioGapEvent {
    #[serde(default)]
    frame_index: usize,
    #[serde(default)]
    arrival_mono_ns: Option<u64>,
    #[serde(default)]
    sample_loss_suspected: Option<bool>,
}

#[derive(Clone, Debug)]
struct WavAudio {
    sample_rate_hz: u32,
    channels: u16,
    left: Vec<f32>,
    right: Option<Vec<f32>>,
    left_raw_peak: u16,
    right_raw_peak: u16,
    clipped_samples: usize,
}

#[derive(Clone, Debug)]
struct TelPoint {
    mono_ms: u64,
    arrival_mono_ns: Option<u64>,
    l_mps: Option<f64>,
    r_mps: Option<f64>,
    gz_raw: Option<i64>,
    v_volts: Option<f64>,
    pan_deg: Option<f64>,
    tilt_deg: Option<f64>,
}

#[derive(Clone, Debug)]
struct StatusPoint {
    arrival_mono_ns: Option<u64>,
    power_last_mono_ms: Option<u64>,
    legacy_mono_ms: Option<u64>,
    motion_mode: Option<String>,
    cmd_left_mps: Option<f64>,
    cmd_right_mps: Option<f64>,
    fan_rpm: Option<u64>,
    power_w: Option<f64>,
    current_a: Option<f64>,
    ina219_overflow: bool,
    gimbal_pan_deg: Option<f64>,
    gimbal_tilt_deg: Option<f64>,
    stall_mask: Option<u64>,
}

#[derive(Clone, Debug, Default)]
struct TelemetryTimeline {
    tel: Vec<TelPoint>,
    status: Vec<StatusPoint>,
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct FrameTelemetry {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub telemetry_age_ms: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub status_age_ms: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub l_mps: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub r_mps: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub gz_raw: Option<i64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub v_volts: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cmd_left_mps: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cmd_right_mps: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub motion_mode: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub fan_rpm: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bus_power_w: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bus_current_a: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ina219_overflow: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub gimbal_pan_deg: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub gimbal_tilt_deg: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub stall_mask: Option<u64>,
}

#[derive(Clone, Debug, Serialize)]
pub struct AcousticFrame {
    pub schema: &'static str,
    pub cursor: u64,
    pub window_start_ms: f64,
    pub captured_ms: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub moused_mono_ms: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub clock_uncertainty_ms: Option<f64>,
    pub status: FrameStatus,
    pub rms_left_dbfs: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rms_right_dbfs: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lr_corr: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lr_balance_db: Option<f64>,
    pub clipped: bool,
    pub sub_db: f64,
    pub low_db: f64,
    pub mid_db: f64,
    pub hi_db: f64,
    pub ultra_db: f64,
    pub peak_hz: f64,
    pub peak_db: f64,
    pub tonality_db: f64,
    pub low_mid_peak_hz: f64,
    pub low_mid_tonality_db: f64,
    pub spectral_flux: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub delta_sub_db: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub delta_low_db: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub delta_mid_db: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub delta_hi_db: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub delta_ultra_db: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub excess_100_6000_db: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub excess_peak_hz: Option<f64>,
    pub telemetry: FrameTelemetry,
}

#[derive(Clone, Debug)]
struct BaselineProfile {
    label: String,
    sample_rate_hz: u32,
    window_samples: usize,
    resolved_channel: ResolvedChannel,
    clean_frames: usize,
    median_psd: Vec<f64>,
    sub_db: f64,
    low_db: f64,
    mid_db: f64,
    hi_db: f64,
    ultra_db: f64,
    broadband_100_6000_db: f64,
}

#[derive(Clone, Debug, Serialize)]
pub struct BandSummary {
    pub sub_db: f64,
    pub low_db: f64,
    pub mid_db: f64,
    pub hi_db: f64,
    pub ultra_db: f64,
}

#[derive(Clone, Debug, Serialize)]
pub struct TopBin {
    pub hz: f64,
    pub db: f64,
}

#[derive(Clone, Debug, Serialize)]
pub struct RecordingSummary {
    pub schema: &'static str,
    pub label: String,
    pub note: String,
    pub device: String,
    pub sample_rate_hz: u32,
    pub channels: u16,
    pub analysis_channel: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub channel_warning: Option<String>,
    pub duration_s: f64,
    pub window_samples: usize,
    pub hop_samples: usize,
    pub frames_total: usize,
    pub frames_clean: usize,
    pub frames_excluded_from_stats: usize,
    pub frames_ok: usize,
    pub frames_clipped: usize,
    pub frames_xrun_gap: usize,
    pub frames_unaligned: usize,
    pub xruns: u64,
    pub clock_domain: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub clock_uncertainty_ms: Option<f64>,
    pub rms_left_dbfs: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rms_right_dbfs: Option<f64>,
    pub peak_left_dbfs: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub peak_right_dbfs: Option<f64>,
    pub clipped_samples: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lr_corr: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lr_balance_db: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub median_bands: Option<BandSummary>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub p95_bands: Option<BandSummary>,
    pub top_idle_or_dominant_bins: Vec<TopBin>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub median_low_mid_tonality_db: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub p95_low_mid_tonality_db: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_low_mid_tonality_db: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub dominant_low_mid_peak_hz: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub median_spectral_flux: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub p95_spectral_flux: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_spectral_flux: Option<f64>,
    pub moving_frames: usize,
    pub commanded_frames: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mean_fan_rpm: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mean_bus_power_w: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub baseline_label: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub delta_median_bands: Option<BandSummary>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub delta_p95_bands: Option<BandSummary>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub median_excess_snr_db: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub p95_excess_snr_db: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub excess_top_bins: Option<Vec<TopBin>>,
}

struct AnalyzedRecording {
    summary: RecordingSummary,
    frames: Vec<AcousticFrame>,
    psds: Vec<Vec<f64>>,
    excess_psds: Option<Vec<Vec<f64>>>,
    baseline_profile: BaselineProfile,
}

#[derive(Clone, Debug)]
struct AnalysisConfig {
    window_samples: usize,
    hop_samples: usize,
    channel: ChannelMode,
    max_tel_age_ms: u64,
}

impl Default for AnalysisConfig {
    fn default() -> Self {
        Self {
            window_samples: DEFAULT_WINDOW_SAMPLES,
            hop_samples: DEFAULT_HOP_SAMPLES,
            channel: ChannelMode::Auto,
            max_tel_age_ms: DEFAULT_MAX_TEL_AGE_MS,
        }
    }
}

pub fn run(args: &[String]) -> Result<(), String> {
    let mut sim = false;
    let mut recording: Option<PathBuf> = None;
    let mut baseline: Option<PathBuf> = None;
    let mut compare: Vec<PathBuf> = Vec::new();
    let mut json_out = false;
    let mut ndjson_out = false;
    let mut html_out = false;
    let mut cfg = AnalysisConfig::default();

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--sim" => {
                sim = true;
                i += 1;
            }
            "--recording" => {
                let Some(p) = args.get(i + 1) else {
                    return Err("--recording requires a directory or WAV path".to_owned());
                };
                recording = Some(PathBuf::from(p));
                i += 2;
            }
            "--baseline" => {
                let Some(p) = args.get(i + 1) else {
                    return Err("--baseline requires a directory or WAV path".to_owned());
                };
                baseline = Some(PathBuf::from(p));
                i += 2;
            }
            "--compare" => {
                i += 1;
                while i < args.len() && !args[i].starts_with("--") {
                    compare.push(PathBuf::from(&args[i]));
                    i += 1;
                }
                if compare.len() < 2 {
                    return Err(
                        "--compare requires at least BASELINE_DIR TRIAL_DIR [TRIAL_DIR ...]"
                            .to_owned(),
                    );
                }
            }
            "--window-samples" => {
                let Some(v) = args.get(i + 1) else {
                    return Err("--window-samples requires a power-of-two integer".to_owned());
                };
                let n: usize = v
                    .parse()
                    .map_err(|_| format!("invalid --window-samples '{v}'"))?;
                if n < 64 || !n.is_power_of_two() {
                    return Err(format!(
                        "--window-samples must be a power of two >= 64, got {n}"
                    ));
                }
                cfg.window_samples = n;
                i += 2;
            }
            "--hop-samples" => {
                let Some(v) = args.get(i + 1) else {
                    return Err("--hop-samples requires a positive integer".to_owned());
                };
                let n: usize = v
                    .parse()
                    .map_err(|_| format!("invalid --hop-samples '{v}'"))?;
                if n == 0 {
                    return Err("--hop-samples must be > 0".to_owned());
                }
                cfg.hop_samples = n;
                i += 2;
            }
            "--channel" => {
                let Some(v) = args.get(i + 1) else {
                    return Err("--channel requires auto|left|right|mix".to_owned());
                };
                cfg.channel = match v.as_str() {
                    "auto" => ChannelMode::Auto,
                    "left" => ChannelMode::Left,
                    "right" => ChannelMode::Right,
                    "mix" => ChannelMode::Mix,
                    _ => return Err(format!("invalid --channel '{v}' (use auto|left|right|mix)")),
                };
                i += 2;
            }
            "--max-telemetry-age-ms" => {
                let Some(v) = args.get(i + 1) else {
                    return Err("--max-telemetry-age-ms requires milliseconds".to_owned());
                };
                cfg.max_tel_age_ms = v
                    .parse()
                    .map_err(|_| format!("invalid --max-telemetry-age-ms '{v}'"))?;
                i += 2;
            }
            "--json" => {
                json_out = true;
                i += 1;
            }
            "--ndjson" => {
                ndjson_out = true;
                i += 1;
            }
            "--html" => {
                html_out = true;
                i += 1;
            }
            other => {
                return Err(format!("unknown acoustic option '{other}'"));
            }
        }
    }

    let modes =
        usize::from(sim) + usize::from(recording.is_some()) + usize::from(!compare.is_empty());
    if modes != 1 {
        return Err(
            "choose exactly one mode: --sim, --recording PATH, or --compare BASELINE TRIAL ..."
                .to_owned(),
        );
    }
    let out_modes = usize::from(json_out) + usize::from(ndjson_out) + usize::from(html_out);
    if out_modes > 1 {
        return Err("choose at most one output format: --json, --ndjson, or --html".to_owned());
    }

    if sim {
        if baseline.is_some() {
            return Err("--baseline cannot be combined with --sim".to_owned());
        }
        if ndjson_out || html_out {
            return Err("--sim only supports human-readable or --json output".to_owned());
        }
        return run_sim_suite(&cfg, json_out);
    }

    if !compare.is_empty() {
        if baseline.is_some() {
            return Err("--baseline cannot be combined with --compare (first --compare path is the baseline)".to_owned());
        }
        if ndjson_out || html_out {
            return Err("--compare only supports human-readable or --json output".to_owned());
        }
        let base_res = analyze_path(&compare[0], None, &cfg)?;
        if base_res.baseline_profile.clean_frames == 0 {
            return Err(format!(
                "baseline '{}' has 0 clean (unclipped, gap-free) frames",
                base_res.summary.label
            ));
        }
        let mut results = vec![base_res.summary.clone()];
        for path in &compare[1..] {
            let trial = analyze_path(path, Some(&base_res.baseline_profile), &cfg)?;
            results.push(trial.summary);
        }
        if json_out {
            println!(
                "{}",
                serde_json::to_string_pretty(&results).map_err(|e| e.to_string())?
            );
        } else {
            print_comparison_table(&results);
        }
        return Ok(());
    }

    let rec_path = recording.expect("checked above");
    let base_profile = match baseline {
        Some(ref bpath) => {
            let bres = analyze_path(bpath, None, &cfg)?;
            if bres.baseline_profile.clean_frames == 0 {
                return Err(format!(
                    "baseline '{}' has 0 clean (unclipped, gap-free) frames",
                    bres.summary.label
                ));
            }
            Some(bres.baseline_profile)
        }
        None => None,
    };
    let analyzed = analyze_path(&rec_path, base_profile.as_ref(), &cfg)?;
    if ndjson_out {
        for frame in &analyzed.frames {
            println!(
                "{}",
                serde_json::to_string(frame).map_err(|e| e.to_string())?
            );
        }
    } else if html_out {
        println!("{}", render_html_viewer(&analyzed));
    } else if json_out {
        println!(
            "{}",
            serde_json::to_string_pretty(&analyzed.summary).map_err(|e| e.to_string())?
        );
    } else {
        print_single_summary(&analyzed.summary);
    }
    Ok(())
}

fn analyze_path(
    path: &Path,
    baseline: Option<&BaselineProfile>,
    cfg: &AnalysisConfig,
) -> Result<AnalyzedRecording, String> {
    let (manifest, wav_path, tel_path, is_synchronized_bundle) = if path.is_dir() {
        let mpath = path.join("manifest.json");
        let (manifest, has_manifest) = if mpath.exists() {
            let raw = fs::read_to_string(&mpath)
                .map_err(|e| format!("failed reading {}: {e}", mpath.display()))?;
            let parsed: RecordingManifest = serde_json::from_str(&raw)
                .map_err(|e| format!("invalid {}: {e}", mpath.display()))?;
            if !parsed.schema.is_empty() && parsed.schema != RECORDING_SCHEMA {
                return Err(format!(
                    "unsupported manifest schema '{}' in {} (expected '{RECORDING_SCHEMA}')",
                    parsed.schema,
                    mpath.display()
                ));
            }
            (parsed, true)
        } else {
            let label = path
                .file_name()
                .and_then(|s| s.to_str())
                .unwrap_or("recording")
                .to_owned();
            (
                RecordingManifest::with_default_filenames("standalone.wav", label),
                false,
            )
        };
        let wpath = path.join(&manifest.audio_file);
        if !wpath.is_file() {
            return Err(format!(
                "missing audio file {} in directory {}",
                wpath.display(),
                path.display()
            ));
        }
        let tpath = path.join(&manifest.telemetry_file);
        let tel_exists = tpath.is_file();
        let synchronized = has_manifest || tel_exists;
        (manifest, wpath, tel_exists.then_some(tpath), synchronized)
    } else {
        let label = path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("wav")
            .to_owned();
        (
            RecordingManifest::with_default_filenames("standalone.wav", label),
            path.to_path_buf(),
            None,
            false,
        )
    };

    let wav = read_wav_pcm16(&wav_path)?;
    let timeline = match tel_path {
        Some(ref tp) => read_telemetry_ndjson(tp)?,
        None => TelemetryTimeline::default(),
    };
    analyze_in_memory(
        &manifest,
        &wav,
        &timeline,
        baseline,
        cfg,
        is_synchronized_bundle,
    )
}

fn analyze_in_memory(
    manifest: &RecordingManifest,
    wav: &WavAudio,
    timeline: &TelemetryTimeline,
    baseline: Option<&BaselineProfile>,
    cfg: &AnalysisConfig,
    is_synchronized_bundle: bool,
) -> Result<AnalyzedRecording, String> {
    if manifest.audio.sample_rate_hz != 0 && manifest.audio.sample_rate_hz != wav.sample_rate_hz {
        return Err(format!(
            "manifest sample_rate_hz ({}) does not match WAV ({})",
            manifest.audio.sample_rate_hz, wav.sample_rate_hz
        ));
    }
    if manifest.audio.channels != 0 && manifest.audio.channels != wav.channels {
        return Err(format!(
            "manifest channels ({}) does not match WAV ({})",
            manifest.audio.channels, wav.channels
        ));
    }
    if wav.left.len() < cfg.window_samples {
        return Err(format!(
            "audio too short ({} samples) for window size {}",
            wav.left.len(),
            cfg.window_samples
        ));
    }
    if let Some(base) = baseline {
        if base.clean_frames == 0 {
            return Err(format!(
                "baseline '{}' has 0 clean (unclipped, gap-free) frames",
                base.label
            ));
        }
        if base.sample_rate_hz != wav.sample_rate_hz || base.window_samples != cfg.window_samples {
            return Err(format!(
                "baseline ({} Hz, N={}) does not match trial ({} Hz, N={})",
                base.sample_rate_hz, base.window_samples, wav.sample_rate_hz, cfg.window_samples
            ));
        }
    }

    let (rms_l_all, rms_r_all, lr_corr_all, lr_bal_all) =
        stereo_stats(&wav.left, wav.right.as_deref());
    let (resolved_channel, analysis_channel_name, mono_samples, channel_warning) =
        select_analysis_channel(
            &wav.left,
            wav.right.as_deref(),
            cfg.channel,
            baseline.map(|b| b.resolved_channel),
            lr_bal_all,
            lr_corr_all,
        )?;

    let n = cfg.window_samples;
    let hop = cfg.hop_samples;
    let sr = wav.sample_rate_hz as f64;
    let df = sr / n as f64;
    let bins = n / 2 + 1;

    let hann: Vec<f64> = (0..n)
        .map(|i| 0.5 * (1.0 - (2.0 * PI * i as f64 / (n - 1) as f64).cos()))
        .collect();
    let win_energy: f64 = hann.iter().map(|w| w * w).sum();

    // Any ALSA overrun/xrun or suspected sample-loss gap marks overlapping frames `xrun_gap`,
    // resets spectral-flux history across the discontinuity, and invalidates sample-to-wall
    // alignment for all subsequent frames because lost sample counts are unknown.
    let mut loss_positions: Vec<usize> = manifest
        .audio
        .xrun_events
        .iter()
        .map(|e| e.frame_index)
        .collect();
    for g in &manifest.audio.gap_events {
        if g.sample_loss_suspected != Some(false) {
            loss_positions.push(g.frame_index);
        }
    }
    let unpositioned_xrun = manifest.audio.xruns > 0 && manifest.audio.xrun_events.is_empty();
    let timeline_invalid_from: Option<usize> = if unpositioned_xrun {
        Some(0)
    } else {
        loss_positions.iter().copied().min()
    };

    // Derive audio_start_mono_ns from moused_epoch_mono_ns + audio_start_moused_ms
    // when audio_start_mono_ns is omitted, so receipt-time causality can still be checked.
    let resolved_audio_start_mono_ns: Option<u64> =
        manifest.clock.audio_start_mono_ns.or_else(|| {
            let epoch = manifest.clock.moused_epoch_mono_ns?;
            let start_ms = manifest.clock.audio_start_moused_ms?;
            if !start_ms.is_finite() || start_ms.abs() > 1e12 {
                return None;
            }
            let offset_ns = (start_ms * 1_000_000.0).round() as i128;
            let total = i128::from(epoch).checked_add(offset_ns)?;
            u64::try_from(total).ok()
        });

    let mut frames = Vec::new();
    let mut psds: Vec<Vec<f64>> = Vec::new();
    let mut excess_psds: Option<Vec<Vec<f64>>> = baseline.map(|_| Vec::new());
    let mut prev_log_mag: Option<Vec<f64>> = None;
    let mut prev_window_start: Option<usize> = None;

    let mut cursor = 0u64;
    let mut start = 0usize;
    while let Some(end) = start.checked_add(n) {
        if end > mono_samples.len() {
            break;
        }
        cursor += 1;
        let window_start_ms = start as f64 * 1000.0 / sr;
        let captured_ms = end as f64 * 1000.0 / sr;
        let captured_ns = (end as f64 * 1_000_000_000.0 / sr).floor() as u64;

        let in_gap =
            unpositioned_xrun || loss_positions.iter().any(|&pos| pos >= start && pos < end);
        let crossed_gap_since_prev = prev_window_start
            .is_some_and(|pstart| loss_positions.iter().any(|&pos| pos >= pstart && pos < end));
        let timeline_lost = timeline_invalid_from.is_some_and(|cut| end > cut);

        // Floor fractional conversion boundaries and keep pre-epoch frames unaligned (never clamp to 0).
        let frame_end_mono_ns = if timeline_lost {
            None
        } else {
            resolved_audio_start_mono_ns.and_then(|s| s.checked_add(captured_ns))
        };
        let moused_mono_ms = if timeline_lost {
            None
        } else if let (Some(end_ns), Some(epoch_ns)) =
            (frame_end_mono_ns, manifest.clock.moused_epoch_mono_ns)
        {
            end_ns.checked_sub(epoch_ns).map(|d| d / 1_000_000)
        } else {
            manifest.clock.audio_start_moused_ms.and_then(|base_ms| {
                let raw = base_ms + captured_ms;
                (raw >= 0.0).then(|| raw.floor() as u64)
            })
        };

        let (fl_rms, fr_rms, flr_corr, flr_bal) = stereo_stats(
            &wav.left[start..end],
            wav.right.as_deref().map(|r| &r[start..end]),
        );
        let clip_thresh = f32::from(CLIP_THRESHOLD) / 32_768.0;
        let clipped = wav.left[start..end].iter().any(|&x| x.abs() >= clip_thresh)
            || wav
                .right
                .as_deref()
                .is_some_and(|r| r[start..end].iter().any(|&x| x.abs() >= clip_thresh));

        let mean_seg: f64 = mono_samples[start..end]
            .iter()
            .map(|&v| f64::from(v))
            .sum::<f64>()
            / n as f64;
        let mut buf: Vec<(f64, f64)> = (0..n)
            .map(|i| {
                (
                    (f64::from(mono_samples[start + i]) - mean_seg) * hann[i],
                    0.0,
                )
            })
            .collect();
        fft_in_place(&mut buf);

        // One-sided Hann-energy-normalized power per bin:
        // sum_{k=0..N/2} psd[k] == Hann-weighted mean-square AC signal power (not density per Hz).
        let mut psd = vec![0.0f64; bins];
        for k in 0..bins {
            let (re, im) = buf[k];
            let mag2 = re * re + im * im;
            let scale = if k == 0 || k == n / 2 { 1.0 } else { 2.0 };
            psd[k] = scale * mag2 / (n as f64 * win_energy);
        }

        let sub_db = band_power_db(&psd, df, 20.0, 100.0);
        let low_db = band_power_db(&psd, df, 100.0, 400.0);
        let mid_db = band_power_db(&psd, df, 400.0, 1500.0);
        let hi_db = band_power_db(&psd, df, 1500.0, 6000.0);
        let ultra_db = band_power_db(&psd, df, 6000.0, 20000.0);

        let (peak_hz, peak_db, tonality_db) = tonal_peak(&psd, df, 100.0, 20000.0);
        let (low_mid_peak_hz, _, low_mid_tonality_db) = tonal_peak(&psd, df, 100.0, 6000.0);

        // Positive spectral flux on log-power across 100..6000 Hz. Reset history across
        // xrun/gap discontinuities (including gaps falling between non-overlapping windows)
        // and clipped windows so recording faults or saturation never fabricate clean-frame onsets.
        let mut cur_log = Vec::with_capacity(bins);
        for &p in &psd {
            cur_log.push(10.0 * (p + POWER_FLOOR).log10());
        }
        let spectral_flux = if in_gap {
            prev_log_mag = None;
            0.0
        } else {
            if crossed_gap_since_prev {
                prev_log_mag = None;
            }
            let flux = if let Some(ref prev) = prev_log_mag {
                let mut sum = 0.0;
                let mut count = 0usize;
                for k in 1..bins {
                    let f = k as f64 * df;
                    if (100.0..6000.0).contains(&f) {
                        let diff = cur_log[k] - prev[k];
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
            prev_log_mag = if clipped { None } else { Some(cur_log) };
            flux
        };
        prev_window_start = Some(start);

        let (
            delta_sub_db,
            delta_low_db,
            delta_mid_db,
            delta_hi_db,
            delta_ultra_db,
            excess_100_6000_db,
            excess_peak_hz,
        ) = if let Some(base) = baseline {
            let mut exc = vec![0.0f64; bins];
            for k in 0..bins {
                exc[k] = (psd[k] - base.median_psd[k]).max(0.0);
            }
            let exc_bb = band_power_db(&exc, df, 100.0, 6000.0);
            let ep_hz = excess_tonal_peak_hz(&exc, df, 100.0, 6000.0);
            if let Some(ref mut v) = excess_psds {
                v.push(exc);
            }
            (
                Some(round2(sub_db - base.sub_db)),
                Some(round2(low_db - base.low_db)),
                Some(round2(mid_db - base.mid_db)),
                Some(round2(hi_db - base.hi_db)),
                Some(round2(ultra_db - base.ultra_db)),
                Some(round2(exc_bb)),
                ep_hz.map(round1),
            )
        } else {
            (None, None, None, None, None, None, None)
        };

        let (telemetry, tel_ok) = if timeline_lost {
            (FrameTelemetry::default(), false)
        } else {
            join_causal_telemetry(
                timeline,
                moused_mono_ms,
                frame_end_mono_ns,
                is_synchronized_bundle,
                cfg.max_tel_age_ms,
                DEFAULT_MAX_STATUS_AGE_MS,
            )
        };
        let status = if in_gap {
            FrameStatus::XrunGap
        } else if clipped {
            FrameStatus::Clipped
        } else if is_synchronized_bundle && (timeline_lost || !tel_ok) {
            FrameStatus::Unaligned
        } else {
            FrameStatus::Ok
        };

        psds.push(psd);
        frames.push(AcousticFrame {
            schema: FEATURE_SCHEMA,
            cursor,
            window_start_ms: round2(window_start_ms),
            captured_ms: round2(captured_ms),
            moused_mono_ms,
            clock_uncertainty_ms: manifest.clock.clock_uncertainty_ms,
            status,
            rms_left_dbfs: round2(fl_rms),
            rms_right_dbfs: fr_rms.map(round2),
            lr_corr: flr_corr.map(round3),
            lr_balance_db: flr_bal.map(round2),
            clipped,
            sub_db: round2(sub_db),
            low_db: round2(low_db),
            mid_db: round2(mid_db),
            hi_db: round2(hi_db),
            ultra_db: round2(ultra_db),
            peak_hz: round1(peak_hz),
            peak_db: round2(peak_db),
            tonality_db: round2(tonality_db),
            low_mid_peak_hz: round1(low_mid_peak_hz),
            low_mid_tonality_db: round2(low_mid_tonality_db),
            spectral_flux: round3(spectral_flux),
            delta_sub_db,
            delta_low_db,
            delta_mid_db,
            delta_hi_db,
            delta_ultra_db,
            excess_100_6000_db,
            excess_peak_hz,
            telemetry,
        });

        start = match start.checked_add(hop) {
            Some(next) => next,
            None => break,
        };
    }

    // Aggregate spectral summary and baseline statistics over acoustically clean frames
    // (excluding clipped and xrun_gap frames).
    let clean_indices: Vec<usize> = frames
        .iter()
        .enumerate()
        .filter_map(|(idx, f)| {
            (!matches!(f.status, FrameStatus::Clipped | FrameStatus::XrunGap)).then_some(idx)
        })
        .collect();
    let frames_clean = clean_indices.len();
    let frames_excluded_from_stats = frames.len().saturating_sub(frames_clean);

    let mut median_psd = vec![0.0f64; bins];
    if !clean_indices.is_empty() {
        let mut scratch = Vec::with_capacity(clean_indices.len());
        for k in 0..bins {
            scratch.clear();
            for &idx in &clean_indices {
                scratch.push(psds[idx][k]);
            }
            median_psd[k] = percentile(&mut scratch, 0.50);
        }
    }

    let profile = BaselineProfile {
        label: manifest.label.clone(),
        sample_rate_hz: wav.sample_rate_hz,
        window_samples: n,
        resolved_channel,
        clean_frames: frames_clean,
        sub_db: band_power_db(&median_psd, df, 20.0, 100.0),
        low_db: band_power_db(&median_psd, df, 100.0, 400.0),
        mid_db: band_power_db(&median_psd, df, 400.0, 1500.0),
        hi_db: band_power_db(&median_psd, df, 1500.0, 6000.0),
        ultra_db: band_power_db(&median_psd, df, 6000.0, 20000.0),
        broadband_100_6000_db: band_power_db(&median_psd, df, 100.0, 6000.0),
        median_psd: median_psd.clone(),
    };

    let stat_frames: Vec<&AcousticFrame> = clean_indices.iter().map(|&i| &frames[i]).collect();
    let has_clean = !stat_frames.is_empty();
    let mut sub_vals: Vec<f64> = stat_frames.iter().map(|f| f.sub_db).collect();
    let mut low_vals: Vec<f64> = stat_frames.iter().map(|f| f.low_db).collect();
    let mut mid_vals: Vec<f64> = stat_frames.iter().map(|f| f.mid_db).collect();
    let mut hi_vals: Vec<f64> = stat_frames.iter().map(|f| f.hi_db).collect();
    let mut ultra_vals: Vec<f64> = stat_frames.iter().map(|f| f.ultra_db).collect();
    let ton_vals: Vec<f64> = stat_frames.iter().map(|f| f.low_mid_tonality_db).collect();
    let flux_vals: Vec<f64> = stat_frames.iter().map(|f| f.spectral_flux).collect();

    let median_bands = has_clean.then(|| BandSummary {
        sub_db: round2(percentile(&mut sub_vals.clone(), 0.50)),
        low_db: round2(percentile(&mut low_vals.clone(), 0.50)),
        mid_db: round2(percentile(&mut mid_vals.clone(), 0.50)),
        hi_db: round2(percentile(&mut hi_vals.clone(), 0.50)),
        ultra_db: round2(percentile(&mut ultra_vals.clone(), 0.50)),
    });
    let p95_bands = has_clean.then(|| BandSummary {
        sub_db: round2(percentile(&mut sub_vals, 0.95)),
        low_db: round2(percentile(&mut low_vals, 0.95)),
        mid_db: round2(percentile(&mut mid_vals, 0.95)),
        hi_db: round2(percentile(&mut hi_vals, 0.95)),
        ultra_db: round2(percentile(&mut ultra_vals, 0.95)),
    });

    let top_bins = if has_clean {
        top_spectral_bins(&median_psd, df, 6)
    } else {
        Vec::new()
    };
    let dominant_low_mid_peak_hz = if has_clean {
        excess_tonal_peak_hz(&median_psd, df, 100.0, 6000.0).map(round1)
    } else {
        None
    };

    let frames_ok = frames
        .iter()
        .filter(|f| f.status == FrameStatus::Ok)
        .count();
    let frames_clipped = frames
        .iter()
        .filter(|f| f.status == FrameStatus::Clipped)
        .count();
    let frames_xrun_gap = frames
        .iter()
        .filter(|f| f.status == FrameStatus::XrunGap)
        .count();
    let frames_unaligned = frames
        .iter()
        .filter(|f| f.status == FrameStatus::Unaligned)
        .count();

    let moving_frames = frames
        .iter()
        .filter(|f| {
            f.telemetry
                .l_mps
                .zip(f.telemetry.r_mps)
                .is_some_and(|(l, r)| l.abs().max(r.abs()) >= 0.01)
        })
        .count();
    let commanded_frames = frames
        .iter()
        .filter(|f| {
            f.telemetry
                .cmd_left_mps
                .zip(f.telemetry.cmd_right_mps)
                .is_some_and(|(l, r)| l.abs().max(r.abs()) >= 0.005)
        })
        .count();

    let fan_vals: Vec<f64> = frames
        .iter()
        .filter_map(|f| f.telemetry.fan_rpm.map(|r| r as f64))
        .collect();
    let mean_fan_rpm = (!fan_vals.is_empty())
        .then(|| round1(fan_vals.iter().sum::<f64>() / fan_vals.len() as f64));

    let pw_vals: Vec<f64> = frames
        .iter()
        .filter_map(|f| f.telemetry.bus_power_w)
        .collect();
    let mean_bus_power_w =
        (!pw_vals.is_empty()).then(|| round2(pw_vals.iter().sum::<f64>() / pw_vals.len() as f64));

    let (
        baseline_label,
        delta_median_bands,
        delta_p95_bands,
        median_excess_snr_db,
        p95_excess_snr_db,
        excess_top_bins,
    ) = if let Some(base) = baseline {
        if has_clean {
            let mut d_sub: Vec<f64> = stat_frames.iter().filter_map(|f| f.delta_sub_db).collect();
            let mut d_low: Vec<f64> = stat_frames.iter().filter_map(|f| f.delta_low_db).collect();
            let mut d_mid: Vec<f64> = stat_frames.iter().filter_map(|f| f.delta_mid_db).collect();
            let mut d_hi: Vec<f64> = stat_frames.iter().filter_map(|f| f.delta_hi_db).collect();
            let mut d_ultra: Vec<f64> = stat_frames
                .iter()
                .filter_map(|f| f.delta_ultra_db)
                .collect();
            let mut exc_snr: Vec<f64> = stat_frames
                .iter()
                .filter_map(|f| f.excess_100_6000_db.map(|e| e - base.broadband_100_6000_db))
                .collect();

            let mut med_excess = vec![0.0f64; bins];
            for k in 0..bins {
                med_excess[k] = (median_psd[k] - base.median_psd[k]).max(0.0);
            }

            (
                Some(base.label.clone()),
                Some(BandSummary {
                    sub_db: round2(percentile(&mut d_sub.clone(), 0.50)),
                    low_db: round2(percentile(&mut d_low.clone(), 0.50)),
                    mid_db: round2(percentile(&mut d_mid.clone(), 0.50)),
                    hi_db: round2(percentile(&mut d_hi.clone(), 0.50)),
                    ultra_db: round2(percentile(&mut d_ultra.clone(), 0.50)),
                }),
                Some(BandSummary {
                    sub_db: round2(percentile(&mut d_sub, 0.95)),
                    low_db: round2(percentile(&mut d_low, 0.95)),
                    mid_db: round2(percentile(&mut d_mid, 0.95)),
                    hi_db: round2(percentile(&mut d_hi, 0.95)),
                    ultra_db: round2(percentile(&mut d_ultra, 0.95)),
                }),
                Some(round2(percentile(&mut exc_snr.clone(), 0.50))),
                Some(round2(percentile(&mut exc_snr, 0.95))),
                Some(top_spectral_bins(&med_excess, df, 6)),
            )
        } else {
            (Some(base.label.clone()), None, None, None, None, None)
        }
    } else {
        (None, None, None, None, None, None)
    };

    let peak_left_dbfs = round2(20.0 * ((wav.left_raw_peak as f64 / 32_768.0).max(1e-6)).log10());
    let peak_right_dbfs = wav
        .right
        .as_ref()
        .map(|_| round2(20.0 * ((wav.right_raw_peak as f64 / 32_768.0).max(1e-6)).log10()));

    let median_low_mid_tonality_db =
        has_clean.then(|| round2(percentile(&mut ton_vals.clone(), 0.50)));
    let p95_low_mid_tonality_db =
        has_clean.then(|| round2(percentile(&mut ton_vals.clone(), 0.95)));
    let max_low_mid_tonality_db =
        has_clean.then(|| round2(ton_vals.iter().copied().fold(f64::NEG_INFINITY, f64::max)));
    let median_spectral_flux = has_clean.then(|| round3(percentile(&mut flux_vals.clone(), 0.50)));
    let p95_spectral_flux = has_clean.then(|| round3(percentile(&mut flux_vals.clone(), 0.95)));
    let max_spectral_flux =
        has_clean.then(|| round3(flux_vals.iter().copied().fold(0.0f64, f64::max)));

    let summary = RecordingSummary {
        schema: FEATURE_SCHEMA,
        label: if manifest.label.is_empty() {
            "unlabeled".to_owned()
        } else {
            manifest.label.clone()
        },
        note: manifest.note.clone(),
        device: manifest.audio.device.clone(),
        sample_rate_hz: wav.sample_rate_hz,
        channels: wav.channels,
        analysis_channel: analysis_channel_name,
        channel_warning,
        duration_s: round3(wav.left.len() as f64 / sr),
        window_samples: n,
        hop_samples: hop,
        frames_total: frames.len(),
        frames_clean,
        frames_excluded_from_stats,
        frames_ok,
        frames_clipped,
        frames_xrun_gap,
        frames_unaligned,
        xruns: manifest.audio.xruns,
        clock_domain: if manifest.clock.domain.is_empty() {
            "sample_clock_only".to_owned()
        } else {
            manifest.clock.domain.clone()
        },
        clock_uncertainty_ms: manifest.clock.clock_uncertainty_ms,
        rms_left_dbfs: round2(rms_l_all),
        rms_right_dbfs: rms_r_all.map(round2),
        peak_left_dbfs,
        peak_right_dbfs,
        clipped_samples: wav.clipped_samples,
        lr_corr: lr_corr_all.map(round3),
        lr_balance_db: lr_bal_all.map(round2),
        median_bands,
        p95_bands,
        top_idle_or_dominant_bins: top_bins,
        median_low_mid_tonality_db,
        p95_low_mid_tonality_db,
        max_low_mid_tonality_db,
        dominant_low_mid_peak_hz,
        median_spectral_flux,
        p95_spectral_flux,
        max_spectral_flux,
        moving_frames,
        commanded_frames,
        mean_fan_rpm,
        mean_bus_power_w,
        baseline_label,
        delta_median_bands,
        delta_p95_bands,
        median_excess_snr_db,
        p95_excess_snr_db,
        excess_top_bins,
    };

    Ok(AnalyzedRecording {
        summary,
        frames,
        psds,
        excess_psds,
        baseline_profile: profile,
    })
}

pub(crate) struct BrainAcousticFrame {
    pub seq: u64,
    pub captured_ms: u64,
    pub available_ms: u64,
    pub valid: bool,
    pub features: mouse_brain::sensors::AcousticFeatures,
}

pub(crate) struct BrainWavRef {
    pub file: String,
    pub frames: u64,
    pub captured_ms: u64,
    pub available_ms: u64,
}

pub(crate) struct BrainAcousticBundle {
    pub sensor_id: String,
    pub physical_frame: String,
    pub calibration: String,
    pub wav_calibration: String,
    pub uncertainty_ms: Option<u32>,
    pub sample_rate_hz: u32,
    pub channels: u16,
    pub moused_epoch_mono_ns: u64,
    pub telemetry_path: PathBuf,
    pub frames: Vec<BrainAcousticFrame>,
    pub wav_ref: Option<BrainWavRef>,
}

fn validate_bundle_rel_path(field: &str, file: &str) -> Result<(), String> {
    if file.contains([':', '\\', '\0'])
        || file.split('/').any(|part| matches!(part, "" | "." | ".."))
    {
        return Err(format!(
            "manifest {field} '{file}' must be a clean bundle-relative path"
        ));
    }
    Ok(())
}

/// Extract causally timestamped `mouse.acoustic.features.v1` frames and clock metadata
/// from a `mouse.acoustic.recording.v1` trial directory for ingestion into `mouse-brain`.
pub(crate) fn extract_bundle_for_brain(dir: &Path) -> Result<BrainAcousticBundle, String> {
    if !dir.is_dir() {
        return Err(format!(
            "acoustic bundle path {} is not a directory",
            dir.display()
        ));
    }
    let mpath = dir.join("manifest.json");
    if !mpath.is_file() {
        return Err(format!(
            "missing manifest.json in acoustic bundle {}",
            dir.display()
        ));
    }
    let raw = fs::read_to_string(&mpath)
        .map_err(|e| format!("failed reading {}: {e}", mpath.display()))?;
    let manifest: RecordingManifest =
        serde_json::from_str(&raw).map_err(|e| format!("invalid {}: {e}", mpath.display()))?;
    if manifest.schema != RECORDING_SCHEMA {
        return Err(format!(
            "unsupported manifest schema '{}' in {} (expected '{RECORDING_SCHEMA}')",
            manifest.schema,
            mpath.display()
        ));
    }
    if manifest.clock.domain != "pi_clock_monotonic" {
        return Err(format!(
            "unsupported manifest clock domain '{}' in {} (expected 'pi_clock_monotonic')",
            manifest.clock.domain,
            mpath.display()
        ));
    }
    validate_bundle_rel_path("audio_file", &manifest.audio_file)?;
    validate_bundle_rel_path("telemetry_file", &manifest.telemetry_file)?;

    let wpath = dir.join(&manifest.audio_file);
    let tpath = dir.join(&manifest.telemetry_file);
    if !wpath.is_file() {
        return Err(format!("missing audio file {}", wpath.display()));
    }
    if !tpath.is_file() {
        return Err(format!("missing telemetry file {}", tpath.display()));
    }

    let moused_epoch_mono_ns = manifest.clock.moused_epoch_mono_ns.ok_or_else(|| {
        "manifest.clock.moused_epoch_mono_ns is required for brain replay".to_owned()
    })?;
    let resolved_audio_start_mono_ns = manifest
        .clock
        .audio_start_mono_ns
        .or_else(|| {
            let start_ms = manifest.clock.audio_start_moused_ms?;
            if !start_ms.is_finite() || start_ms.abs() > 1e12 {
                return None;
            }
            let offset_ns = (start_ms * 1_000_000.0).round() as i128;
            let total = i128::from(moused_epoch_mono_ns).checked_add(offset_ns)?;
            u64::try_from(total).ok()
        })
        .ok_or_else(|| {
            "manifest.clock.audio_start_mono_ns is required for brain replay".to_owned()
        })?;

    let wav = read_wav_pcm16(&wpath)?;
    if manifest.audio.sample_rate_hz != 0 && manifest.audio.sample_rate_hz != wav.sample_rate_hz {
        return Err(format!(
            "manifest sample_rate_hz ({}) does not match WAV ({})",
            manifest.audio.sample_rate_hz, wav.sample_rate_hz
        ));
    }
    if manifest.audio.channels != 0 && manifest.audio.channels != wav.channels {
        return Err(format!(
            "manifest channels ({}) does not match WAV ({})",
            manifest.audio.channels, wav.channels
        ));
    }
    if let Some(declared_frames) = manifest.audio.frames
        && declared_frames != wav.left.len() as u64
    {
        return Err(format!(
            "manifest audio.frames ({declared_frames}) does not match WAV ({})",
            wav.left.len()
        ));
    }

    let n = DEFAULT_WINDOW_SAMPLES;
    let hop = DEFAULT_WINDOW_SAMPLES; // Non-overlapping 21.3 ms frames (~46.9 Hz at 48 kHz)
    if wav.left.len() < n {
        return Err(format!(
            "audio too short ({} samples) for window size {n}",
            wav.left.len()
        ));
    }

    // Causal channel calibration: decide auto channel solely from the initial
    // window [0..n) already available at frame 0, then freeze it for the run so
    // future audio samples can never alter earlier observations.
    let (_, _, lr_corr_init, lr_bal_init) =
        stereo_stats(&wav.left[..n], wav.right.as_deref().map(|r| &r[..n]));
    let (_, analysis_channel_name, mono_samples, _) = select_analysis_channel(
        &wav.left,
        wav.right.as_deref(),
        ChannelMode::Auto,
        None,
        lr_bal_init,
        lr_corr_init,
    )?;

    let sr = wav.sample_rate_hz as f64;
    let df = sr / n as f64;
    let bins = n / 2 + 1;
    let hann: Vec<f64> = (0..n)
        .map(|i| 0.5 * (1.0 - (2.0 * PI * i as f64 / (n - 1) as f64).cos()))
        .collect();
    let win_energy: f64 = hann.iter().map(|w| w * w).sum();

    for e in &manifest.audio.xrun_events {
        if e.frame_index > wav.left.len() {
            return Err(format!(
                "manifest audio.xrun_events frame_index ({}) exceeds WAV length ({})",
                e.frame_index,
                wav.left.len()
            ));
        }
    }
    for g in &manifest.audio.gap_events {
        if g.frame_index > wav.left.len() {
            return Err(format!(
                "manifest audio.gap_events frame_index ({}) exceeds WAV length ({})",
                g.frame_index,
                wav.left.len()
            ));
        }
    }
    if manifest.audio.xrun_events.len() as u64 > manifest.audio.xruns {
        return Err(format!(
            "manifest audio.xruns ({}) is smaller than audio.xrun_events count ({})",
            manifest.audio.xruns,
            manifest.audio.xrun_events.len()
        ));
    }

    let mut loss_positions: Vec<usize> = manifest
        .audio
        .xrun_events
        .iter()
        .map(|e| e.frame_index)
        .collect();
    let mut delivery_bounds: Vec<(usize, u64)> = manifest
        .audio
        .xrun_events
        .iter()
        .filter_map(|e| e.arrival_mono_ns.map(|ns| (e.frame_index, ns)))
        .collect();
    for g in &manifest.audio.gap_events {
        if let Some(ns) = g.arrival_mono_ns {
            delivery_bounds.push((g.frame_index, ns));
        }
        if g.sample_loss_suspected != Some(false) {
            loss_positions.push(g.frame_index);
        }
    }
    // Any missing xrun position (xruns > xrun_events.len()) conservatively invalidates
    // timeline alignment from sample 0 so unpositioned loss never yields valid audio.
    let unpositioned_xrun = manifest.audio.xruns > manifest.audio.xrun_events.len() as u64;
    let timeline_invalid_from: Option<usize> = if unpositioned_xrun {
        Some(0)
    } else {
        loss_positions.iter().copied().min()
    };

    let clip_thresh = f32::from(CLIP_THRESHOLD) / 32_768.0;
    let mut prev_log_mag: Option<Vec<f64>> = None;
    let mut prev_window_start: Option<usize> = None;
    let mut prev_avail_ns = 0u64;
    let mut frames = Vec::new();
    let mut seq = 0u64;
    let mut start = 0usize;

    while let Some(end) = start.checked_add(n) {
        if end > mono_samples.len() {
            break;
        }
        seq += 1;
        let captured_ns = (end as f64 * 1_000_000_000.0 / sr).floor() as u64;
        let in_gap =
            unpositioned_xrun || loss_positions.iter().any(|&pos| pos >= start && pos < end);
        let crossed_gap_since_prev = prev_window_start
            .is_some_and(|pstart| loss_positions.iter().any(|&pos| pos >= pstart && pos < end));
        let timeline_lost = timeline_invalid_from.is_some_and(|cut| end > cut);

        if timeline_lost && !in_gap {
            // Stop publishing after sample loss because sample-to-wall alignment is unknown.
            break;
        }

        let Some(nominal_end_ns) = resolved_audio_start_mono_ns.checked_add(captured_ns) else {
            return Err("audio timestamp overflow".to_owned());
        };
        let Some(rel_cap_ns) = nominal_end_ns.checked_sub(moused_epoch_mono_ns) else {
            prev_window_start = Some(start);
            start = match start.checked_add(hop) {
                Some(next) => next,
                None => break,
            };
            continue;
        };
        // Raise frame availability to any recorded chunk/xrun arrival covering samples in [0..end).
        let mut effective_avail_ns = nominal_end_ns.max(prev_avail_ns);
        for &(pos, arr_ns) in &delivery_bounds {
            if pos < end {
                effective_avail_ns = effective_avail_ns.max(arr_ns);
            }
        }
        prev_avail_ns = effective_avail_ns;
        let rel_avail_ns = effective_avail_ns
            .checked_sub(moused_epoch_mono_ns)
            .ok_or_else(|| "audio arrival precedes moused_epoch_mono_ns".to_owned())?;
        let captured_ms = rel_cap_ns / 1_000_000;
        let available_ms = rel_avail_ns.div_ceil(1_000_000).max(captured_ms);

        let clipped = wav.left[start..end].iter().any(|&x| x.abs() >= clip_thresh)
            || wav
                .right
                .as_deref()
                .is_some_and(|r| r[start..end].iter().any(|&x| x.abs() >= clip_thresh));

        let (rms_mono_dbfs, _, _, _) = stereo_stats(&mono_samples[start..end], None);
        let mean_seg: f64 = mono_samples[start..end]
            .iter()
            .map(|&v| f64::from(v))
            .sum::<f64>()
            / n as f64;
        let mut buf: Vec<(f64, f64)> = (0..n)
            .map(|i| {
                (
                    (f64::from(mono_samples[start + i]) - mean_seg) * hann[i],
                    0.0,
                )
            })
            .collect();
        fft_in_place(&mut buf);

        let mut psd = vec![0.0f64; bins];
        for k in 0..bins {
            let (re, im) = buf[k];
            let mag2 = re * re + im * im;
            let scale = if k == 0 || k == n / 2 { 1.0 } else { 2.0 };
            psd[k] = scale * mag2 / (n as f64 * win_energy);
        }

        let sub_db = band_power_db(&psd, df, 20.0, 100.0);
        let low_db = band_power_db(&psd, df, 100.0, 400.0);
        let mid_db = band_power_db(&psd, df, 400.0, 1500.0);
        let hi_db = band_power_db(&psd, df, 1500.0, 6000.0);
        let ultra_db = band_power_db(&psd, df, 6000.0, 20000.0);
        let (peak_hz, _, _) = tonal_peak(&psd, df, 100.0, 20000.0);
        let (low_mid_peak_hz, _, low_mid_tonality_db) = tonal_peak(&psd, df, 100.0, 6000.0);

        let mut cur_log = Vec::with_capacity(bins);
        for &p in &psd {
            cur_log.push(10.0 * (p + POWER_FLOOR).log10());
        }
        let spectral_flux = if in_gap {
            prev_log_mag = None;
            0.0
        } else {
            if crossed_gap_since_prev {
                prev_log_mag = None;
            }
            let flux = if let Some(ref prev) = prev_log_mag {
                let mut sum = 0.0;
                let mut count = 0usize;
                for k in 1..bins {
                    let f = k as f64 * df;
                    if (100.0..6000.0).contains(&f) {
                        let diff = cur_log[k] - prev[k];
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
            prev_log_mag = if clipped { None } else { Some(cur_log) };
            flux
        };
        prev_window_start = Some(start);

        frames.push(BrainAcousticFrame {
            seq,
            captured_ms,
            available_ms,
            valid: !in_gap && !clipped,
            features: mouse_brain::sensors::AcousticFeatures {
                sample_rate_hz: wav.sample_rate_hz,
                window_samples: n as u32,
                hop_samples: hop as u32,
                analysis_channel: analysis_channel_name.clone(),
                rms_dbfs: round2(rms_mono_dbfs),
                sub_db: round2(sub_db),
                low_db: round2(low_db),
                mid_db: round2(mid_db),
                hi_db: round2(hi_db),
                ultra_db: round2(ultra_db),
                peak_hz: round1(peak_hz),
                low_mid_peak_hz: round1(low_mid_peak_hz),
                low_mid_tonality_db: round2(low_mid_tonality_db),
                spectral_flux: round3(spectral_flux),
                clipped,
            },
        });

        if in_gap {
            // Emit the invalid discontinuity reading and stop before post-loss samples.
            break;
        }

        start = match start.checked_add(hop) {
            Some(next) => next,
            None => break,
        };
    }

    if frames.is_empty() {
        return Err("no acoustic frames fall on or after moused_epoch_mono_ns".to_owned());
    }

    // Build MediaRef::Wav only over the causally aligned sample prefix, timestamped at
    // that interval's actual end/arrival time (never before the referenced samples and
    // any cutoff-establishing discontinuity event have arrived).
    let aligned_wav_frames: usize = match timeline_invalid_from {
        None => wav.left.len(),
        Some(cut) => cut.min(wav.left.len()),
    };
    let prefix_events_timed = manifest
        .audio
        .xrun_events
        .iter()
        .filter(|e| e.frame_index <= aligned_wav_frames)
        .all(|e| e.arrival_mono_ns.is_some())
        && manifest
            .audio
            .gap_events
            .iter()
            .filter(|g| g.frame_index <= aligned_wav_frames)
            .all(|g| g.arrival_mono_ns.is_some());
    let wav_avail_bounded = if timeline_invalid_from.is_some() {
        // Truncated prefixes require arrival timestamps on the cutoff event at pos == cut
        // and every prior delivery/discontinuity event so post-cut info cannot leak.
        prefix_events_timed
    } else {
        prefix_events_timed || manifest.clock.audio_end_mono_ns.is_some()
    };
    let wav_ref = if aligned_wav_frames > 0 && wav_avail_bounded {
        let wav_dur_ns = (aligned_wav_frames as f64 * 1_000_000_000.0 / sr).floor() as u64;
        let nominal_wav_end_ns = resolved_audio_start_mono_ns
            .checked_add(wav_dur_ns)
            .ok_or_else(|| "WAV end timestamp overflow".to_owned())?;
        if let Some(rel_cap_ns) = nominal_wav_end_ns.checked_sub(moused_epoch_mono_ns) {
            let mut wav_avail_ns = nominal_wav_end_ns;
            if aligned_wav_frames == wav.left.len()
                && let Some(end_ns) = manifest.clock.audio_end_mono_ns
            {
                wav_avail_ns = wav_avail_ns.max(end_ns);
            }
            if timeline_invalid_from.is_none() {
                wav_avail_ns = wav_avail_ns.max(prev_avail_ns);
            }
            // Include pos == aligned_wav_frames so truncated prefixes wait for the
            // discontinuity event that establishes the cutoff.
            for &(pos, arr_ns) in &delivery_bounds {
                if pos <= aligned_wav_frames {
                    wav_avail_ns = wav_avail_ns.max(arr_ns);
                }
            }
            let rel_avail_ns = wav_avail_ns
                .checked_sub(moused_epoch_mono_ns)
                .ok_or_else(|| "WAV availability precedes moused_epoch_mono_ns".to_owned())?;
            let captured_ms = rel_cap_ns / 1_000_000;
            let available_ms = rel_avail_ns.div_ceil(1_000_000).max(captured_ms);
            Some(BrainWavRef {
                file: manifest.audio_file,
                frames: aligned_wav_frames as u64,
                captured_ms,
                available_ms,
            })
        } else {
            None
        }
    } else {
        None
    };

    let card_hint = manifest
        .audio
        .card
        .as_deref()
        .unwrap_or(&manifest.audio.device)
        .to_ascii_lowercase();
    let (sensor_id, physical_frame) = if card_hint.contains("camera") {
        (
            mouse_brain::sensors::CAMERA_MIC.to_owned(),
            "gimbal_camera_mic".to_owned(),
        )
    } else if card_hint.contains("device") {
        (
            mouse_brain::sensors::CHASSIS_MIC.to_owned(),
            "chassis_audio_hat".to_owned(),
        )
    } else {
        ("audio_mic".to_owned(), "usb_audio_mic".to_owned())
    };
    let calibration = format!(
        "{}hz_{}_n{}_h{}",
        wav.sample_rate_hz, analysis_channel_name, n, hop
    );
    let wav_calibration = format!("{}hz_{}ch_pcm16", wav.sample_rate_hz, wav.channels);
    let uncertainty_ms = manifest
        .clock
        .clock_uncertainty_ms
        .filter(|u| u.is_finite() && *u >= 0.0)
        .map(|u| u.ceil().min(u32::MAX as f64) as u32);

    Ok(BrainAcousticBundle {
        sensor_id,
        physical_frame,
        calibration,
        wav_calibration,
        uncertainty_ms,
        sample_rate_hz: wav.sample_rate_hz,
        channels: wav.channels,
        moused_epoch_mono_ns,
        telemetry_path: tpath,
        frames,
        wav_ref,
    })
}

fn select_analysis_channel(
    left: &[f32],
    right: Option<&[f32]>,
    mode: ChannelMode,
    baseline_locked: Option<ResolvedChannel>,
    lr_balance_db: Option<f64>,
    lr_corr: Option<f64>,
) -> Result<(ResolvedChannel, String, Vec<f32>, Option<String>), String> {
    let antiphase = lr_corr.is_some_and(|c| c < -0.5);
    match mode {
        ChannelMode::Left => Ok((
            ResolvedChannel::Left,
            "left".to_owned(),
            left.to_vec(),
            None,
        )),
        ChannelMode::Right => match right {
            Some(r) => Ok((ResolvedChannel::Right, "right".to_owned(), r.to_vec(), None)),
            None => Err("--channel right requested on mono audio input".to_owned()),
        },
        ChannelMode::Mix => match right {
            Some(r) => {
                let warn = antiphase.then(|| {
                    format!(
                        "destructive stereo mix: L/R correlation is {:+.3}",
                        lr_corr.unwrap_or(0.0)
                    )
                });
                Ok((
                    ResolvedChannel::Mix,
                    "mix".to_owned(),
                    left.iter()
                        .zip(r.iter())
                        .map(|(&a, &b)| 0.5 * (a + b))
                        .collect(),
                    warn,
                ))
            }
            None => Ok((
                ResolvedChannel::Left,
                "left".to_owned(),
                left.to_vec(),
                None,
            )),
        },
        ChannelMode::Auto => {
            if let Some(locked) = baseline_locked {
                return match (locked, right) {
                    (ResolvedChannel::Left, _) => Ok((
                        ResolvedChannel::Left,
                        "left(base)".to_owned(),
                        left.to_vec(),
                        None,
                    )),
                    (ResolvedChannel::Right, Some(r)) => Ok((
                        ResolvedChannel::Right,
                        "right(base)".to_owned(),
                        r.to_vec(),
                        None,
                    )),
                    (ResolvedChannel::Right, None) => Err(
                        "baseline resolved to right channel, but trial audio is mono".to_owned(),
                    ),
                    (ResolvedChannel::Mix, Some(r)) => {
                        let warn = antiphase.then(|| {
                            format!(
                                "destructive stereo mix under baseline lock: L/R correlation is {:+.3}",
                                lr_corr.unwrap_or(0.0)
                            )
                        });
                        Ok((
                            ResolvedChannel::Mix,
                            "mix(base)".to_owned(),
                            left.iter()
                                .zip(r.iter())
                                .map(|(&a, &b)| 0.5 * (a + b))
                                .collect(),
                            warn,
                        ))
                    }
                    (ResolvedChannel::Mix, None) => {
                        Err("baseline resolved to stereo mix, but trial audio is mono".to_owned())
                    }
                };
            }
            match right {
                None => Ok((
                    ResolvedChannel::Left,
                    "left".to_owned(),
                    left.to_vec(),
                    None,
                )),
                Some(r) => match lr_balance_db {
                    Some(bal) if bal > 6.0 => Ok((
                        ResolvedChannel::Left,
                        "left(auto)".to_owned(),
                        left.to_vec(),
                        None,
                    )),
                    Some(bal) if bal < -6.0 => Ok((
                        ResolvedChannel::Right,
                        "right(auto)".to_owned(),
                        r.to_vec(),
                        None,
                    )),
                    _ if antiphase => Ok((
                        ResolvedChannel::Left,
                        "left(auto)".to_owned(),
                        left.to_vec(),
                        Some(format!(
                            "avoided destructive L+R mix (corr={:+.3}); using left channel",
                            lr_corr.unwrap_or(0.0)
                        )),
                    )),
                    _ => Ok((
                        ResolvedChannel::Mix,
                        "mix(auto)".to_owned(),
                        left.iter()
                            .zip(r.iter())
                            .map(|(&a, &b)| 0.5 * (a + b))
                            .collect(),
                        None,
                    )),
                },
            }
        }
    }
}

fn stereo_stats(
    left: &[f32],
    right: Option<&[f32]>,
) -> (f64, Option<f64>, Option<f64>, Option<f64>) {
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

    let Some(r) = right else {
        return (dbfs_l, None, None, None);
    };
    let mean_r = r.iter().map(|&v| f64::from(v)).sum::<f64>() / n;
    let var_r = r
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
        .zip(r.iter())
        .map(|(&a, &b)| (f64::from(a) - mean_l) * (f64::from(b) - mean_r))
        .sum::<f64>()
        / n;
    let corr = if rms_l > 1e-9 && rms_r > 1e-9 {
        (cov / (rms_l * rms_r)).clamp(-1.0, 1.0)
    } else {
        0.0
    };
    let bal_db = dbfs_l - dbfs_r;
    (dbfs_l, Some(dbfs_r), Some(corr), Some(bal_db))
}

fn join_causal_telemetry(
    timeline: &TelemetryTimeline,
    moused_mono_ms: Option<u64>,
    frame_end_mono_ns: Option<u64>,
    require_receipt_clock: bool,
    max_tel_age_ms: u64,
    max_status_age_ms: u64,
) -> (FrameTelemetry, bool) {
    let Some(target_ms) = moused_mono_ms else {
        return (FrameTelemetry::default(), false);
    };
    if require_receipt_clock && frame_end_mono_ns.is_none() {
        return (FrameTelemetry::default(), false);
    }
    let mut out = FrameTelemetry::default();
    let mut tel_ok = false;

    // Strictly causal wheel/ESP32 join: both capture timestamp (`mono_ms <= target_ms`)
    // AND Pi monotonic receipt time (`arrival_mono_ns <= frame_end_mono_ns`) must be
    // eligible by the end of the acoustic window. When `require_receipt_clock` is true,
    // records missing `arrival_mono_ns` are withheld rather than assumed timely.
    if let Some(p) = timeline
        .tel
        .iter()
        .filter(|p| {
            p.mono_ms <= target_ms
                && match (p.arrival_mono_ns, frame_end_mono_ns) {
                    (Some(arr), Some(end_ns)) => arr <= end_ns,
                    _ => !require_receipt_clock,
                }
        })
        .max_by_key(|p| (p.mono_ms, p.arrival_mono_ns.unwrap_or(0)))
    {
        let age = target_ms.saturating_sub(p.mono_ms);
        if age <= max_tel_age_ms && p.l_mps.is_some() && p.r_mps.is_some() {
            out.telemetry_age_ms = Some(age);
            out.l_mps = p.l_mps.map(round3);
            out.r_mps = p.r_mps.map(round3);
            out.gz_raw = p.gz_raw;
            out.v_volts = p.v_volts.map(round2);
            out.gimbal_pan_deg = p.pan_deg;
            out.gimbal_tilt_deg = p.tilt_deg;
            tel_ok = true;
        }
    }

    // Strictly causal HTTP /status join: when `require_receipt_clock` is true (or Pi
    // monotonic receipt timestamps are present), eligibility and age are gated strictly by
    // `arrival_mono_ns <= frame_end_mono_ns` (and `power_last_mono_ms <= target_ms`).
    if let Some((s, status_age_ms)) = timeline
        .status
        .iter()
        .filter_map(|s| match (s.arrival_mono_ns, frame_end_mono_ns) {
            (Some(arr), Some(end_ns)) => {
                if arr > end_ns {
                    return None;
                }
                if s.power_last_mono_ms.is_some_and(|pm| pm > target_ms) {
                    return None;
                }
                let age_ms = (end_ns - arr) / 1_000_000;
                (age_ms <= max_status_age_ms).then_some((s, age_ms))
            }
            _ if require_receipt_clock => None,
            _ => {
                let sm = s.legacy_mono_ms?;
                if sm > target_ms {
                    return None;
                }
                let age_ms = target_ms - sm;
                (age_ms <= max_status_age_ms).then_some((s, age_ms))
            }
        })
        .max_by_key(|(s, _)| {
            (
                s.arrival_mono_ns.unwrap_or(0),
                s.legacy_mono_ms.unwrap_or(0),
            )
        })
    {
        out.status_age_ms = Some(status_age_ms);
        out.motion_mode = s.motion_mode.clone();
        out.cmd_left_mps = s.cmd_left_mps;
        out.cmd_right_mps = s.cmd_right_mps;
        out.fan_rpm = s.fan_rpm;
        if s.ina219_overflow {
            out.ina219_overflow = Some(true);
        } else {
            out.bus_power_w = s.power_w;
            out.bus_current_a = s.current_a;
        }
        if out.gimbal_pan_deg.is_none() {
            out.gimbal_pan_deg = s.gimbal_pan_deg;
        }
        if out.gimbal_tilt_deg.is_none() {
            out.gimbal_tilt_deg = s.gimbal_tilt_deg;
        }
        out.stall_mask = s.stall_mask;
    }

    (out, tel_ok)
}

fn finite_f64(v: Option<&serde_json::Value>) -> Option<f64> {
    v.and_then(|x| x.as_f64()).filter(|x| x.is_finite())
}

fn read_telemetry_ndjson(path: &Path) -> Result<TelemetryTimeline, String> {
    let file = File::open(path).map_err(|e| format!("failed opening {}: {e}", path.display()))?;
    let reader = BufReader::new(file);
    let mut tl = TelemetryTimeline::default();

    for line in reader.lines() {
        let line = line.map_err(|e| format!("failed reading {}: {e}", path.display()))?;
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let Ok(v) = serde_json::from_str::<serde_json::Value>(trimmed) else {
            continue;
        };
        let arrival_mono_ns = v.get("arrival_mono_ns").and_then(|x| x.as_u64());
        match v.get("kind").and_then(|k| k.as_str()) {
            Some("stream_event") => {
                let Some(ev) = v.get("event") else {
                    continue;
                };
                if ev.get("type").and_then(|t| t.as_str()) != Some("telemetry") {
                    continue;
                }
                let Some(mono_ms) = ev.get("mono_ms").and_then(|m| m.as_u64()) else {
                    continue;
                };
                tl.tel.push(TelPoint {
                    mono_ms,
                    arrival_mono_ns,
                    l_mps: finite_f64(ev.get("l_mps")),
                    r_mps: finite_f64(ev.get("r_mps")),
                    gz_raw: ev.get("gz_raw").and_then(|x| x.as_i64()),
                    v_volts: finite_f64(ev.get("v_volts")),
                    pan_deg: finite_f64(ev.get("pan_deg")),
                    tilt_deg: finite_f64(ev.get("tilt_deg")),
                });
            }
            Some("status_snapshot") => {
                let power_last_mono_ms = v
                    .get("power_last_mono_ms")
                    .or_else(|| v.get("moused_mono_ms"))
                    .and_then(|m| m.as_u64());
                let legacy_mono_ms = v.get("moused_mono_ms").and_then(|m| m.as_u64());
                if arrival_mono_ns.is_none() && legacy_mono_ms.is_none() {
                    continue;
                }
                tl.status.push(StatusPoint {
                    arrival_mono_ns,
                    power_last_mono_ms,
                    legacy_mono_ms,
                    motion_mode: v
                        .get("motion_mode")
                        .and_then(|x| x.as_str())
                        .map(str::to_owned),
                    cmd_left_mps: finite_f64(v.get("cmd_left_mps")),
                    cmd_right_mps: finite_f64(v.get("cmd_right_mps")),
                    fan_rpm: v.get("fan_rpm").and_then(|x| x.as_u64()),
                    power_w: finite_f64(v.get("power_w")),
                    current_a: finite_f64(v.get("current_a")),
                    ina219_overflow: v
                        .get("ina219_overflow")
                        .and_then(|x| x.as_bool())
                        .unwrap_or(false),
                    gimbal_pan_deg: finite_f64(v.get("gimbal_pan_deg")),
                    gimbal_tilt_deg: finite_f64(v.get("gimbal_tilt_deg")),
                    stall_mask: v.get("stall_mask").and_then(|x| x.as_u64()),
                });
            }
            _ => {}
        }
    }

    tl.tel
        .sort_by_key(|p| (p.mono_ms, p.arrival_mono_ns.unwrap_or(0)));
    tl.status.sort_by_key(|p| {
        (
            p.arrival_mono_ns.unwrap_or(0),
            p.legacy_mono_ms.unwrap_or(0),
        )
    });
    Ok(tl)
}

fn read_wav_pcm16(path: &Path) -> Result<WavAudio, String> {
    let data = fs::read(path).map_err(|e| format!("failed reading {}: {e}", path.display()))?;
    parse_wav_pcm16_bytes(&data).map_err(|e| format!("{}: {e}", path.display()))
}

fn parse_wav_pcm16_bytes(data: &[u8]) -> Result<WavAudio, String> {
    if data.len() < 12 || &data[0..4] != b"RIFF" || &data[8..12] != b"WAVE" {
        return Err("not a RIFF/WAVE file".to_owned());
    }
    let riff_size = u32::from_le_bytes(data[4..8].try_into().unwrap()) as usize;
    if riff_size < 4 {
        return Err("invalid WAV RIFF chunk size".to_owned());
    }
    let riff_end = riff_size
        .checked_add(8)
        .ok_or_else(|| "WAV RIFF chunk size overflow".to_owned())?;
    if riff_end > data.len() {
        return Err(format!(
            "WAV RIFF chunk size ({riff_end} bytes) exceeds file length ({} bytes)",
            data.len()
        ));
    }

    let mut pos = 12usize;
    let mut fmt_channels: Option<u16> = None;
    let mut fmt_rate: Option<u32> = None;
    let mut fmt_byte_rate: Option<u32> = None;
    let mut fmt_block_align: Option<u16> = None;
    let mut fmt_bits: Option<u16> = None;
    let mut pcm_bytes: Option<&[u8]> = None;

    while pos < riff_end {
        if riff_end - pos < 8 {
            return Err("truncated trailing WAV chunk header".to_owned());
        }
        let id = &data[pos..pos + 4];
        let size = u32::from_le_bytes(data[pos + 4..pos + 8].try_into().unwrap()) as usize;
        let payload_start = pos + 8;
        if size > riff_end - payload_start {
            return Err("truncated WAV chunk".to_owned());
        }
        let padded = size
            .checked_add(size & 1)
            .ok_or_else(|| "WAV chunk offset overflow".to_owned())?;
        if padded > riff_end - payload_start {
            return Err("odd-sized WAV chunk missing RIFF pad byte".to_owned());
        }
        let payload = &data[payload_start..payload_start + size];
        if id == b"fmt " {
            if payload.len() < 16 {
                return Err("truncated WAV fmt chunk".to_owned());
            }
            let audio_fmt = u16::from_le_bytes(payload[0..2].try_into().unwrap());
            if audio_fmt != 1 {
                return Err(format!(
                    "unsupported WAV format tag {audio_fmt} (expected PCM=1)"
                ));
            }
            fmt_channels = Some(u16::from_le_bytes(payload[2..4].try_into().unwrap()));
            fmt_rate = Some(u32::from_le_bytes(payload[4..8].try_into().unwrap()));
            fmt_byte_rate = Some(u32::from_le_bytes(payload[8..12].try_into().unwrap()));
            fmt_block_align = Some(u16::from_le_bytes(payload[12..14].try_into().unwrap()));
            fmt_bits = Some(u16::from_le_bytes(payload[14..16].try_into().unwrap()));
        } else if id == b"data" {
            pcm_bytes = Some(payload);
        }
        pos = payload_start
            .checked_add(padded)
            .ok_or_else(|| "WAV chunk offset overflow".to_owned())?;
    }

    let channels = fmt_channels.ok_or_else(|| "missing WAV fmt chunk".to_owned())?;
    let sample_rate_hz = fmt_rate.ok_or_else(|| "missing WAV sample rate".to_owned())?;
    let byte_rate = fmt_byte_rate.ok_or_else(|| "missing WAV byte rate".to_owned())?;
    let block_align = fmt_block_align.ok_or_else(|| "missing WAV block align".to_owned())?;
    let bits = fmt_bits.ok_or_else(|| "missing WAV bits per sample".to_owned())?;
    if sample_rate_hz == 0 {
        return Err("WAV sample rate must be > 0".to_owned());
    }
    if bits != 16 {
        return Err(format!(
            "unsupported WAV bit depth {bits} (expected 16-bit PCM)"
        ));
    }
    if channels != 1 && channels != 2 {
        return Err(format!(
            "unsupported WAV channel count {channels} (expected 1 or 2)"
        ));
    }
    let expected_block_align = channels * 2;
    if block_align != expected_block_align {
        return Err(format!(
            "invalid WAV block_align {block_align} (expected {expected_block_align} for {channels}ch 16-bit PCM)"
        ));
    }
    let expected_byte_rate = sample_rate_hz
        .checked_mul(u32::from(expected_block_align))
        .ok_or_else(|| "WAV byte rate overflow".to_owned())?;
    if byte_rate != expected_byte_rate {
        return Err(format!(
            "invalid WAV byte_rate {byte_rate} (expected {expected_byte_rate})"
        ));
    }
    let pcm = pcm_bytes.ok_or_else(|| "missing WAV data chunk".to_owned())?;
    let frame_bytes = usize::from(expected_block_align);
    if !pcm.len().is_multiple_of(frame_bytes) {
        return Err(format!(
            "WAV data chunk length ({} bytes) is not divisible by frame size ({frame_bytes} bytes)",
            pcm.len()
        ));
    }
    let n_frames = pcm.len() / frame_bytes;
    let mut left = Vec::with_capacity(n_frames);
    let mut right = (channels == 2).then(|| Vec::with_capacity(n_frames));
    let mut left_raw_peak = 0u16;
    let mut right_raw_peak = 0u16;
    let mut clipped_samples = 0usize;

    for f in 0..n_frames {
        let base = f * frame_bytes;
        let sl = i16::from_le_bytes(pcm[base..base + 2].try_into().unwrap());
        let al = sl.unsigned_abs();
        left_raw_peak = left_raw_peak.max(al);
        if al >= CLIP_THRESHOLD as u16 {
            clipped_samples += 1;
        }
        left.push(f32::from(sl) / 32_768.0);
        if let Some(ref mut rbuf) = right {
            let sr = i16::from_le_bytes(pcm[base + 2..base + 4].try_into().unwrap());
            let ar = sr.unsigned_abs();
            right_raw_peak = right_raw_peak.max(ar);
            if ar >= CLIP_THRESHOLD as u16 {
                clipped_samples += 1;
            }
            rbuf.push(f32::from(sr) / 32_768.0);
        }
    }

    Ok(WavAudio {
        sample_rate_hz,
        channels,
        left,
        right,
        left_raw_peak,
        right_raw_peak,
        clipped_samples,
    })
}

/// Iterative in-place radix-2 Cooley-Tukey FFT (`buf.len()` must be a power of two).
fn fft_in_place(buf: &mut [(f64, f64)]) {
    let n = buf.len();
    debug_assert!(n.is_power_of_two());
    if n <= 1 {
        return;
    }

    // Bit-reversal permutation.
    let mut j = 0usize;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if i < j {
            buf.swap(i, j);
        }
    }

    let mut len = 2usize;
    while len <= n {
        let half = len / 2;
        let angle = -2.0 * PI / len as f64;
        let wlen = (angle.cos(), angle.sin());
        let mut i = 0usize;
        while i < n {
            let mut w = (1.0f64, 0.0f64);
            for k in 0..half {
                let u = buf[i + k];
                let v = buf[i + k + half];
                let t = (w.0 * v.0 - w.1 * v.1, w.0 * v.1 + w.1 * v.0);
                buf[i + k] = (u.0 + t.0, u.1 + t.1);
                buf[i + k + half] = (u.0 - t.0, u.1 - t.1);
                w = (w.0 * wlen.0 - w.1 * wlen.1, w.0 * wlen.1 + w.1 * wlen.0);
            }
            i += len;
        }
        len <<= 1;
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

fn tonal_peak(psd: &[f64], df: f64, f_lo: f64, f_hi: f64) -> (f64, f64, f64) {
    let mut vals = Vec::new();
    let mut best_p = -1.0f64;
    let mut best_hz = 0.0f64;
    for (k, &p) in psd.iter().enumerate().skip(1) {
        let f = k as f64 * df;
        if f >= f_lo && f < f_hi {
            vals.push(p);
            if p > best_p {
                best_p = p;
                best_hz = f;
            }
        }
    }
    if vals.is_empty() {
        return (0.0, -120.0, 0.0);
    }
    let med = percentile(&mut vals, 0.50);
    let peak_db = 10.0 * (best_p + POWER_FLOOR).log10();
    let med_db = 10.0 * (med + POWER_FLOOR).log10();
    (best_hz, peak_db, (peak_db - med_db).max(0.0))
}

fn excess_tonal_peak_hz(exc: &[f64], df: f64, f_lo: f64, f_hi: f64) -> Option<f64> {
    let mut best_p = 0.0f64;
    let mut best_hz = None;
    for (k, &p) in exc.iter().enumerate().skip(1) {
        let f = k as f64 * df;
        if f >= f_lo && f < f_hi && p > POWER_FLOOR && p > best_p {
            best_p = p;
            best_hz = Some(f);
        }
    }
    best_hz
}

fn top_spectral_bins(psd: &[f64], df: f64, limit: usize) -> Vec<TopBin> {
    let mut pairs: Vec<(f64, f64)> = psd
        .iter()
        .enumerate()
        .skip(1)
        .filter(|&(_, &p)| p > POWER_FLOOR)
        .map(|(k, &p)| (p, k as f64 * df))
        .collect();
    pairs.sort_by(|a, b| b.0.total_cmp(&a.0));
    pairs
        .into_iter()
        .take(limit)
        .map(|(p, hz)| TopBin {
            hz: round1(hz),
            db: round2(10.0 * (p + POWER_FLOOR).log10()),
        })
        .collect()
}

fn percentile(values: &mut [f64], q: f64) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    values.sort_by(|a, b| a.total_cmp(b));
    let idx = ((values.len() - 1) as f64 * q.clamp(0.0, 1.0)).round() as usize;
    values[idx]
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

fn print_single_summary(s: &RecordingSummary) {
    println!(
        "Acoustic recording '{}' ({:.2}s @ {} Hz, {}ch, analysis={}, {} frames: clean={} excl={} ok={} clip={} gap={} unaligned={})",
        s.label,
        s.duration_s,
        s.sample_rate_hz,
        s.channels,
        s.analysis_channel,
        s.frames_total,
        s.frames_clean,
        s.frames_excluded_from_stats,
        s.frames_ok,
        s.frames_clipped,
        s.frames_xrun_gap,
        s.frames_unaligned,
    );
    if let Some(ref warn) = s.channel_warning {
        println!("  Warning: {warn}");
    }
    if !s.device.is_empty() {
        let unc_str = s
            .clock_uncertainty_ms
            .map(|u| format!("{u:.2} ms"))
            .unwrap_or_else(|| "n/a".to_owned());
        println!(
            "  Device: {} | clock={} (unc={unc_str}) | xruns={}",
            s.device, s.clock_domain, s.xruns
        );
    }
    print!(
        "  Levels: L={:.1} dBFS (pk {:.1})",
        s.rms_left_dbfs, s.peak_left_dbfs
    );
    if let Some(r) = s.rms_right_dbfs {
        if let Some(pr) = s.peak_right_dbfs {
            print!(" R={r:.1} dBFS (pk {pr:.1})");
        } else {
            print!(" R={r:.1} dBFS");
        }
    }
    if s.clipped_samples > 0 {
        print!(" clipped_samples={}", s.clipped_samples);
    }
    if let Some(bal) = s.lr_balance_db {
        print!(" (L-R={bal:+.1} dB)");
    }
    if let Some(corr) = s.lr_corr {
        print!(" corr={corr:+.3}");
    }
    println!();
    if let (Some(med), Some(p95)) = (&s.median_bands, &s.p95_bands) {
        println!(
            "  Median bands (dB): sub<100={:6.1}  low100-400={:6.1}  mid400-1.5k={:6.1}  hi1.5-6k={:6.1}  ultra6-20k={:6.1}",
            med.sub_db, med.low_db, med.mid_db, med.hi_db, med.ultra_db
        );
        println!(
            "  P95 bands    (dB): sub<100={:6.1}  low100-400={:6.1}  mid400-1.5k={:6.1}  hi1.5-6k={:6.1}  ultra6-20k={:6.1}",
            p95.sub_db, p95.low_db, p95.mid_db, p95.hi_db, p95.ultra_db
        );
    } else {
        println!("  Bands: n/a (0 clean frames)");
    }
    if let (Some(tmed), Some(tp95), Some(tmax), Some(fmed), Some(fp95), Some(fmax)) = (
        s.median_low_mid_tonality_db,
        s.p95_low_mid_tonality_db,
        s.max_low_mid_tonality_db,
        s.median_spectral_flux,
        s.p95_spectral_flux,
        s.max_spectral_flux,
    ) {
        let dom = s
            .dominant_low_mid_peak_hz
            .map(|h| format!("{h:.0} Hz"))
            .unwrap_or_else(|| "n/a".to_owned());
        println!(
            "  Tonality (100-6k Hz): med={tmed:.1} dB p95={tp95:.1} dB max={tmax:.1} dB (dom={dom}) | Flux: med={fmed:.2} p95={fp95:.2} max={fmax:.2}"
        );
    } else {
        println!("  Tonality / Flux: n/a (0 clean frames)");
    }
    let bins_str = s
        .top_idle_or_dominant_bins
        .iter()
        .map(|b| format!("{:.0}Hz:{:.1}", b.hz, b.db))
        .collect::<Vec<_>>()
        .join(", ");
    println!("  Top narrowband bins: {bins_str}");
    let fan_str = s
        .mean_fan_rpm
        .map(|f| format!("{f:.0} rpm"))
        .unwrap_or_else(|| "n/a".to_owned());
    let power_str = s
        .mean_bus_power_w
        .map(|p| format!("{p:.2} W"))
        .unwrap_or_else(|| "n/a".to_owned());
    println!(
        "  Telemetry context: moving={}/{} commanded={}/{} mean_fan={fan_str} mean_power={power_str}",
        s.moving_frames, s.frames_total, s.commanded_frames, s.frames_total
    );
    if let (Some(bl), Some(dm), Some(dp)) =
        (&s.baseline_label, &s.delta_median_bands, &s.delta_p95_bands)
    {
        println!(
            "  vs baseline '{bl}' (median Δ dB): sub={:+5.1}  low={:+5.1}  mid={:+5.1}  hi={:+5.1}  ultra={:+5.1}",
            dm.sub_db, dm.low_db, dm.mid_db, dm.hi_db, dm.ultra_db
        );
        println!(
            "  vs baseline '{bl}' (p95    Δ dB): sub={:+5.1}  low={:+5.1}  mid={:+5.1}  hi={:+5.1}  ultra={:+5.1} | excess_100-6k SNR med={:+.1} p95={:+.1} dB",
            dp.sub_db,
            dp.low_db,
            dp.mid_db,
            dp.hi_db,
            dp.ultra_db,
            s.median_excess_snr_db.unwrap_or(0.0),
            s.p95_excess_snr_db.unwrap_or(0.0)
        );
    }
}

fn print_comparison_table(results: &[RecordingSummary]) {
    let base = &results[0];
    println!(
        "Acoustic Phase 1 comparison (baseline='{}', {} Hz, N={}, clean-frame stats)",
        base.label, base.sample_rate_hz, base.window_samples
    );
    println!(
        "{:<22} {:>5} {:>7} {:>7} {:>7} {:>7} {:>7} {:>7} {:>7} {:>7} {:>5} {:>5}",
        "Regime",
        "Dur",
        "ΔLow",
        "ΔMid",
        "ΔHi",
        "ΔUltra",
        "MedSNR",
        "P95SNR",
        "P95Ton",
        "MaxFlx",
        "Excl",
        "Move%"
    );
    for s in results {
        let move_pct = if s.frames_total > 0 {
            100.0 * s.moving_frames as f64 / s.frames_total as f64
        } else {
            0.0
        };
        let ton_str = s
            .p95_low_mid_tonality_db
            .map(|v| format!("{v:>6.1}d"))
            .unwrap_or_else(|| "    n/a".to_owned());
        let flx_str = s
            .max_spectral_flux
            .map(|v| format!("{v:>7.2}"))
            .unwrap_or_else(|| "    n/a".to_owned());
        if let Some(ref dm) = s.delta_median_bands {
            println!(
                "{:<22} {:>4.1}s {:>+6.1}d {:>+6.1}d {:>+6.1}d {:>+6.1}d {:>+6.1}d {:>+6.1}d {ton_str} {flx_str} {:>5} {:>4.0}%",
                s.label,
                s.duration_s,
                dm.low_db,
                dm.mid_db,
                dm.hi_db,
                dm.ultra_db,
                s.median_excess_snr_db.unwrap_or(0.0),
                s.p95_excess_snr_db.unwrap_or(0.0),
                s.frames_excluded_from_stats,
                move_pct
            );
        } else if s.baseline_label.is_some() {
            println!(
                "{:<22} {:>4.1}s {:>7} {:>7} {:>7} {:>7} {:>7} {:>7} {ton_str} {flx_str} {:>5} {:>4.0}%",
                s.label,
                s.duration_s,
                "n/a",
                "n/a",
                "n/a",
                "n/a",
                "n/a",
                "n/a",
                s.frames_excluded_from_stats,
                move_pct
            );
        } else {
            println!(
                "{:<22} {:>4.1}s {:>7} {:>7} {:>7} {:>7} {:>7} {:>7} {ton_str} {flx_str} {:>5} {:>4.0}%",
                s.label,
                s.duration_s,
                "(base)",
                "(base)",
                "(base)",
                "(base)",
                "(base)",
                "(base)",
                s.frames_excluded_from_stats,
                move_pct
            );
        }
    }
}

fn escape_html(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    for ch in input.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&#39;"),
            _ => out.push(ch),
        }
    }
    out
}

fn escape_inline_script_json(raw: &str) -> String {
    raw.replace('<', "\\u003c")
        .replace('>', "\\u003e")
        .replace('&', "\\u0026")
        .replace('\u{2028}', "\\u2028")
        .replace('\u{2029}', "\\u2029")
}

fn render_html_viewer(a: &AnalyzedRecording) -> String {
    let df = a.summary.sample_rate_hz as f64 / a.summary.window_samples as f64;
    let bins = a.summary.window_samples / 2 + 1;
    // Downsample spectrogram rows slightly if very long (>1200 frames) so HTML stays crisp & light.
    let stride = (a.frames.len() / 1200).max(1);
    let mut times_ms = Vec::new();
    let mut rms_db = Vec::new();
    let mut flux = Vec::new();
    let mut wheel: Vec<Option<f64>> = Vec::new();
    let mut raw_db_rows: Vec<Vec<i16>> = Vec::new();
    let mut exc_db_rows: Vec<Vec<i16>> = Vec::new();

    for idx in (0..a.frames.len()).step_by(stride) {
        let bucket_end = (idx + stride).min(a.frames.len());
        let f = &a.frames[idx];
        times_ms.push(f.captured_ms);
        rms_db.push(f.rms_left_dbfs);
        flux.push(f.spectral_flux);
        let bucket_all_present = a.frames[idx..bucket_end]
            .iter()
            .all(|bf| bf.telemetry.l_mps.is_some() && bf.telemetry.r_mps.is_some());
        let w = if bucket_all_present {
            a.frames[idx..bucket_end]
                .iter()
                .filter_map(|bf| {
                    bf.telemetry
                        .l_mps
                        .zip(bf.telemetry.r_mps)
                        .map(|(l, r)| l.abs().max(r.abs()))
                })
                .fold(0.0f64, f64::max)
                .into()
        } else {
            None
        };
        wheel.push(w.map(round3));
        let row: Vec<i16> = a.psds[idx]
            .iter()
            .map(|&p| (10.0 * (p + POWER_FLOOR).log10() * 10.0).round() as i16)
            .collect();
        raw_db_rows.push(row);
        if let Some(ref ex) = a.excess_psds {
            let erow: Vec<i16> = ex[idx]
                .iter()
                .map(|&p| (10.0 * (p + POWER_FLOOR).log10() * 10.0).round() as i16)
                .collect();
            exc_db_rows.push(erow);
        }
    }

    // Serialize only viewer-required metadata (intentionally omits free-form manifest `note`).
    let viewer_summary = serde_json::json!({
        "label": a.summary.label,
        "duration_s": a.summary.duration_s,
        "sample_rate_hz": a.summary.sample_rate_hz,
        "analysis_channel": a.summary.analysis_channel,
        "rms_left_dbfs": a.summary.rms_left_dbfs,
        "dominant_low_mid_peak_hz": a.summary.dominant_low_mid_peak_hz,
        "max_spectral_flux": a.summary.max_spectral_flux,
        "clock_uncertainty_ms": a.summary.clock_uncertainty_ms,
        "frames_clean": a.summary.frames_clean,
        "frames_excluded_from_stats": a.summary.frames_excluded_from_stats,
    });
    let payload = serde_json::json!({
        "summary": viewer_summary,
        "df_hz": df,
        "bins": bins,
        "times_ms": times_ms,
        "rms_db": rms_db,
        "flux": flux,
        "wheel_mps": wheel,
        "raw_db10": raw_db_rows,
        "exc_db10": exc_db_rows,
    });
    let json_blob = escape_inline_script_json(
        &serde_json::to_string(&payload).unwrap_or_else(|_| "{}".to_owned()),
    );
    let title = escape_html(&format!("Mouse Acoustic Spectrogram — {}", a.summary.label));

    format!(
        r#"<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>{title}</title>
<style>
  body {{ font-family: system-ui, sans-serif; background: #10141a; color: #e6edf3; margin: 18px; }}
  h1 {{ font-size: 18px; margin: 0 0 8px 0; }}
  .meta {{ color: #9aa7b8; font-size: 13px; margin-bottom: 12px; }}
  .controls {{ margin-bottom: 10px; display: flex; gap: 12px; align-items: center; font-size: 13px; }}
  canvas {{ width: 100%; border: 1px solid #2b3442; border-radius: 6px; display: block; background: #0a0d12; margin-bottom: 10px; }}
  button {{ background: #1f6feb; color: #fff; border: 0; padding: 6px 10px; border-radius: 5px; cursor: pointer; }}
  button.alt {{ background: #30363d; }}
</style>
</head>
<body>
<h1>{title}</h1>
<div class="meta" id="meta"></div>
<div class="controls">
  <button id="btnRaw">Raw PSD</button>
  <button id="btnExc" class="alt">Baseline-Subtracted Excess</button>
  <span id="readout">Hover over spectrogram to inspect time & frequency.</span>
</div>
<canvas id="spec" width="1100" height="360"></canvas>
<canvas id="series" width="1100" height="170"></canvas>
<script>
const D = {json_blob};
document.getElementById('meta').textContent =
  `${{D.summary.duration_s}}s @ ${{D.summary.sample_rate_hz}} Hz (${{D.summary.analysis_channel}}) · ` +
  `L=${{D.summary.rms_left_dbfs}} dBFS · dom100-6k=${{D.summary.dominant_low_mid_peak_hz ?? 'n/a'}} Hz · ` +
  `maxFlux=${{D.summary.max_spectral_flux ?? 'n/a'}} · clock_unc=${{D.summary.clock_uncertainty_ms ?? 'n/a'}} ms`;

let mode = (D.exc_db10 && D.exc_db10.length) ? 'exc' : 'raw';
function colorFor(db) {{
  const t = Math.max(0, Math.min(1, (db + 95) / 65));
  const r = Math.round(255 * Math.min(1, Math.max(0, 1.6 * t - 0.2)));
  const g = Math.round(255 * Math.min(1, Math.max(0, 1.8 * t - 0.65)));
  const b = Math.round(255 * Math.sin(Math.PI * Math.min(1, t * 1.15)) * 0.75 + 20 * t);
  return [r, g, b];
}}

const spec = document.getElementById('spec');
const sctx = spec.getContext('2d');
function drawSpec() {{
  const rows = (mode === 'exc' && D.exc_db10.length) ? D.exc_db10 : D.raw_db10;
  const W = spec.width, H = spec.height;
  const img = sctx.createImageData(W, H);
  const maxBin = Math.min(D.bins - 1, Math.floor(20000 / D.df_hz));
  for (let x = 0; x < W; x++) {{
    const fi = Math.min(rows.length - 1, Math.floor(x * rows.length / W));
    const row = rows[fi];
    for (let y = 0; y < H; y++) {{
      const k = Math.max(1, Math.min(maxBin, Math.floor((1 - y / H) * maxBin)));
      const [r, g, b] = colorFor(row[k] / 10.0);
      const p = (y * W + x) * 4;
      img.data[p] = r; img.data[p+1] = g; img.data[p+2] = b; img.data[p+3] = 255;
    }}
  }}
  sctx.putImageData(img, 0, 0);
  sctx.fillStyle = 'rgba(255,255,255,0.75)';
  sctx.font = '11px monospace';
  for (const khz of [1, 2, 5, 10, 15, 18]) {{
    const y = H * (1 - (khz * 1000) / (maxBin * D.df_hz));
    sctx.fillText(khz + ' kHz', 6, y - 2);
    sctx.fillStyle = 'rgba(255,255,255,0.14)';
    sctx.fillRect(0, y, W, 1);
    sctx.fillStyle = 'rgba(255,255,255,0.75)';
  }}
}}

function drawSeries() {{
  const c = document.getElementById('series');
  const ctx = c.getContext('2d');
  const W = c.width, H = c.height;
  ctx.clearRect(0, 0, W, H);
  const n = D.times_ms.length;
  if (!n) return;
  const plot = (arr, lo, hi, color) => {{
    ctx.strokeStyle = color; ctx.lineWidth = 1.6; ctx.beginPath();
    let penDown = false;
    for (let i = 0; i < n; i++) {{
      if (arr[i] === null || arr[i] === undefined) {{ penDown = false; continue; }}
      const x = (i / Math.max(1, n - 1)) * W;
      const y = H - 14 - ((arr[i] - lo) / Math.max(1e-6, hi - lo)) * (H - 28);
      if (!penDown) {{ ctx.moveTo(x, y); penDown = true; }} else {{ ctx.lineTo(x, y); }}
    }}
    ctx.stroke();
  }};
  plot(D.rms_db, -75, -10, '#58a6ff');
  const maxFlx = Math.max(3.0, ...D.flux);
  plot(D.flux, 0, maxFlx, '#f0883e');
  const validW = D.wheel_mps.filter(v => v !== null && v !== undefined);
  const maxW = Math.max(0.25, ...(validW.length ? validW : [0]));
  plot(D.wheel_mps, 0, maxW, '#3fb950');
  ctx.font = '11px monospace';
  ctx.fillStyle = '#58a6ff'; ctx.fillText('RMS dBFS', 8, 13);
  ctx.fillStyle = '#f0883e'; ctx.fillText('Spectral Flux (max ' + maxFlx.toFixed(1) + ')', 90, 13);
  ctx.fillStyle = '#3fb950'; ctx.fillText(validW.length ? ('Wheel |v| m/s (max ' + maxW.toFixed(2) + ')') : 'Wheel |v| m/s (no telemetry)', 290, 13);
}}

document.getElementById('btnRaw').onclick = () => {{ mode = 'raw'; drawSpec(); }};
document.getElementById('btnExc').onclick = () => {{ mode = 'exc'; drawSpec(); }};
spec.onmousemove = (ev) => {{
  const rect = spec.getBoundingClientRect();
  const nx = Math.max(0, Math.min(1, (ev.clientX - rect.left) / rect.width));
  const ny = Math.max(0, Math.min(1, (ev.clientY - rect.top) / rect.height));
  const fi = Math.min(D.times_ms.length - 1, Math.floor(nx * D.times_ms.length));
  const maxBin = Math.min(D.bins - 1, Math.floor(20000 / D.df_hz));
  const hz = (1 - ny) * maxBin * D.df_hz;
  const wv = D.wheel_mps[fi];
  const wTxt = (wv === null || wv === undefined) ? 'n/a' : (wv + ' m/s');
  document.getElementById('readout').textContent =
    `t=${{(D.times_ms[fi]/1000).toFixed(2)}}s  f=${{hz.toFixed(0)}} Hz  RMS=${{D.rms_db[fi]}} dBFS  flux=${{D.flux[fi]}}  wheel=${{wTxt}}`;
}};
drawSpec();
drawSeries();
</script>
</body>
</html>"#
    )
}

fn synth_wave(
    rate: u32,
    duration_s: f64,
    mut sample_fn: impl FnMut(usize, f64) -> (f64, f64),
) -> WavAudio {
    let n = (rate as f64 * duration_s).round() as usize;
    let mut left = Vec::with_capacity(n);
    let mut right = Vec::with_capacity(n);
    let mut left_raw_peak = 0u16;
    let mut right_raw_peak = 0u16;
    let mut clipped_samples = 0usize;
    for i in 0..n {
        let t = i as f64 / rate as f64;
        let (l, r) = sample_fn(i, t);
        let lf = l.clamp(-1.0, 1.0);
        let rf = r.clamp(-1.0, 1.0);
        let li = (lf * 32_767.0).round() as i16;
        let ri = (rf * 32_767.0).round() as i16;
        let la = li.unsigned_abs();
        let ra = ri.unsigned_abs();
        left_raw_peak = left_raw_peak.max(la);
        right_raw_peak = right_raw_peak.max(ra);
        if la >= CLIP_THRESHOLD as u16 {
            clipped_samples += 1;
        }
        if ra >= CLIP_THRESHOLD as u16 {
            clipped_samples += 1;
        }
        left.push(f32::from(li) / 32_768.0);
        right.push(f32::from(ri) / 32_768.0);
    }
    WavAudio {
        sample_rate_hz: rate,
        channels: 2,
        left,
        right: Some(right),
        left_raw_peak,
        right_raw_peak,
        clipped_samples,
    }
}

fn synth_timeline(duration_s: f64, l_mps: f64, r_mps: f64, cmd: f64) -> TelemetryTimeline {
    let mut tl = TelemetryTimeline::default();
    let end_ms = (duration_s * 1000.0).round() as u64;
    let mut t = 0u64;
    while t <= end_ms {
        let arr_ns = 1_000_000_000u64 + t * 1_000_000 + 500_000; // +0.5 ms synthetic delivery
        tl.tel.push(TelPoint {
            mono_ms: t,
            arrival_mono_ns: Some(arr_ns),
            l_mps: Some(l_mps),
            r_mps: Some(r_mps),
            gz_raw: Some(0),
            v_volts: Some(11.85),
            pan_deg: Some(0.0),
            tilt_deg: Some(0.0),
        });
        if t.is_multiple_of(250) {
            tl.status.push(StatusPoint {
                arrival_mono_ns: Some(arr_ns),
                power_last_mono_ms: Some(t),
                legacy_mono_ms: Some(t),
                motion_mode: Some(if cmd.abs() > 0.0 { "drive" } else { "idle" }.to_owned()),
                cmd_left_mps: Some(cmd),
                cmd_right_mps: Some(cmd),
                fan_rpm: Some(0),
                power_w: Some(5.6),
                current_a: Some(0.47),
                ina219_overflow: false,
                gimbal_pan_deg: Some(0.0),
                gimbal_tilt_deg: Some(0.0),
                stall_mask: Some(0),
            });
        }
        t += 50;
    }
    tl
}

fn run_sim_suite(cfg: &AnalysisConfig, json_out: bool) -> Result<(), String> {
    let sr = 48_000u32;
    let dur = 1.5;
    let mut rng_state = 0x1234_5678_9abc_def0u64;
    let mut next_noise = || -> f64 {
        rng_state = rng_state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let u = ((rng_state >> 33) as f64) / (u32::MAX as f64);
        u * 2.0 - 1.0
    };

    // 1. Idle baseline: quiet noise floor + strong 15.4 kHz stationary LiDAR/buck carrier.
    let idle_wav = synth_wave(sr, dur, |_, t| {
        let s = 0.002 * next_noise() + 0.025 * (2.0 * PI * 15_422.0 * t).sin();
        (s, 0.2 * s)
    });
    let mk_manifest = |label: &str| RecordingManifest {
        schema: RECORDING_SCHEMA.to_owned(),
        label: label.to_owned(),
        note: "synthetic Phase 1 verification".to_owned(),
        audio_file: default_audio_file(),
        telemetry_file: default_telemetry_file(),
        clock: ManifestClock {
            domain: "synthetic_clock".to_owned(),
            moused_epoch_mono_ns: Some(1_000_000_000),
            audio_start_mono_ns: Some(1_000_000_000),
            audio_end_mono_ns: None,
            audio_start_moused_ms: Some(0.0),
            clock_uncertainty_ms: Some(2.0),
        },
        audio: ManifestAudio {
            device: "synthetic".to_owned(),
            sample_rate_hz: sr,
            channels: 2,
            ..ManifestAudio::default()
        },
    };

    let idle_res = analyze_in_memory(
        &mk_manifest("idle"),
        &idle_wav,
        &synth_timeline(dur, 0.0, 0.0, 0.0),
        None,
        cfg,
        true,
    )?;

    // 2. Rolling drive: broadband 150-2500 Hz rolling rumble + gear texture + same 15.4 kHz tone.
    let rolling_wav = synth_wave(sr, dur, |_, t| {
        let tone = 0.025 * (2.0 * PI * 15_422.0 * t).sin();
        let rumble = 0.020 * (2.0 * PI * 240.0 * t).sin()
            + 0.015 * (2.0 * PI * 780.0 * t).sin()
            + 0.018 * next_noise();
        let s = tone + rumble;
        (s, 0.2 * s)
    });
    let rolling_res = analyze_in_memory(
        &mk_manifest("rolling"),
        &rolling_wav,
        &synth_timeline(dur, 0.14, 0.14, 0.14),
        Some(&idle_res.baseline_profile),
        cfg,
        true,
    )?;

    // 3. Stalled motor PWM whine: narrowband 2.2 kHz tonal whine while cmd != 0 and wheel == 0.
    let stall_wav = synth_wave(sr, dur, |_, t| {
        let tone = 0.025 * (2.0 * PI * 15_422.0 * t).sin();
        let whine = 0.040 * (2.0 * PI * 2_200.0 * t).sin() + 0.002 * next_noise();
        let s = tone + whine;
        (s, 0.2 * s)
    });
    let stall_res = analyze_in_memory(
        &mk_manifest("stall_whine"),
        &stall_wav,
        &synth_timeline(dur, 0.0, 0.0, 0.12),
        Some(&idle_res.baseline_profile),
        cfg,
        true,
    )?;

    // 4. Light bumper tap: short 25 ms broadband impulse at t=0.75 s on top of idle.
    let bump_wav = synth_wave(sr, dur, |_, t| {
        let tone = 0.025 * (2.0 * PI * 15_422.0 * t).sin();
        let tap = if (0.75..0.775).contains(&t) {
            let env = ((t - 0.75) / 0.025 * PI).sin();
            0.18 * env * next_noise()
        } else {
            0.0
        };
        let s = tone + 0.002 * next_noise() + tap;
        (s, 0.2 * s)
    });
    let bump_res = analyze_in_memory(
        &mk_manifest("bump_tap"),
        &bump_wav,
        &synth_timeline(dur, 0.08, 0.08, 0.08),
        Some(&idle_res.baseline_profile),
        cfg,
        true,
    )?;

    let results = vec![
        idle_res.summary,
        rolling_res.summary,
        stall_res.summary,
        bump_res.summary,
    ];

    // Verify causal alignment invariants across all synthetic trials and delayed-arrival rejection.
    for s in &results {
        if s.frames_unaligned != 0 || s.frames_ok != s.frames_total {
            return Err(format!(
                "synthetic causal alignment check failed for '{}': ok={}/{} unaligned={}",
                s.label, s.frames_ok, s.frames_total, s.frames_unaligned
            ));
        }
    }
    let delayed_tl = TelemetryTimeline {
        tel: vec![TelPoint {
            mono_ms: 10,
            arrival_mono_ns: Some(1_050_000_000), // arrived at +50 ms > frame end +21 ms
            l_mps: Some(0.2),
            r_mps: Some(0.2),
            gz_raw: Some(0),
            v_volts: Some(11.8),
            pan_deg: None,
            tilt_deg: None,
        }],
        status: Vec::new(),
    };
    let (delayed_join, delayed_ok) =
        join_causal_telemetry(&delayed_tl, Some(21), Some(1_021_000_000), true, 500, 1_500);
    if delayed_ok || delayed_join.l_mps.is_some() {
        return Err(
            "synthetic causal self-check failed: delayed arrival leaked into earlier frame"
                .to_owned(),
        );
    }

    // Verify synthetic separation invariants.
    let roll_snr = results[1].median_excess_snr_db.unwrap_or(-99.0);
    let stall_ton = results[2].p95_low_mid_tonality_db.unwrap_or(0.0);
    let bump_flux = results[3].max_spectral_flux.unwrap_or(0.0);
    let idle_flux = results[0].max_spectral_flux.unwrap_or(0.0);
    if roll_snr < 8.0 || stall_ton < 20.0 || bump_flux < idle_flux + 5.0 {
        return Err(format!(
            "synthetic acoustic separation below threshold: roll_snr={roll_snr:.1}dB stall_ton={stall_ton:.1}dB bump_flux={bump_flux:.2} idle_flux={idle_flux:.2}"
        ));
    }

    if json_out {
        println!(
            "{}",
            serde_json::to_string_pretty(&results).map_err(|e| e.to_string())?
        );
    } else {
        print_comparison_table(&results);
        println!(
            "Sim checks passed: rolling excess SNR={roll_snr:+.1} dB, stall tonality={stall_ton:.1} dB, bump max flux={bump_flux:.2} (vs idle {idle_flux:.2}), causal alignment verified."
        );
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn encode_wav_pcm16(
        rate: u32,
        left: &[i16],
        right: Option<&[i16]>,
        extra_chunk: bool,
    ) -> Vec<u8> {
        let ch: u16 = if right.is_some() { 2 } else { 1 };
        let data_bytes = left.len() * usize::from(ch) * 2;
        let extra = if extra_chunk {
            b"JUNK\x04\x00\x00\x00abcd".as_slice()
        } else {
            &[]
        };
        let riff_size = (4 + 24 + extra.len() + 8 + data_bytes) as u32;
        let mut out = Vec::with_capacity(riff_size as usize + 8);
        out.extend_from_slice(b"RIFF");
        out.extend_from_slice(&riff_size.to_le_bytes());
        out.extend_from_slice(b"WAVE");
        out.extend_from_slice(b"fmt ");
        out.extend_from_slice(&16u32.to_le_bytes());
        out.extend_from_slice(&1u16.to_le_bytes()); // PCM
        out.extend_from_slice(&ch.to_le_bytes());
        out.extend_from_slice(&rate.to_le_bytes());
        let byte_rate = rate * u32::from(ch) * 2;
        out.extend_from_slice(&byte_rate.to_le_bytes());
        out.extend_from_slice(&(ch * 2).to_le_bytes());
        out.extend_from_slice(&16u16.to_le_bytes());
        out.extend_from_slice(extra);
        out.extend_from_slice(b"data");
        out.extend_from_slice(&(data_bytes as u32).to_le_bytes());
        for i in 0..left.len() {
            out.extend_from_slice(&left[i].to_le_bytes());
            if let Some(r) = right {
                out.extend_from_slice(&r[i].to_le_bytes());
            }
        }
        out
    }

    #[test]
    fn fft_recovers_exact_frequency_and_parseval_power() {
        let sr = 48_000.0;
        let n = 1024usize;
        let k_target = 64usize; // exact bin = 3000.0 Hz
        let f_hz = k_target as f64 * sr / n as f64;
        let amp = 0.5;
        let hann: Vec<f64> = (0..n)
            .map(|i| 0.5 * (1.0 - (2.0 * PI * i as f64 / (n - 1) as f64).cos()))
            .collect();
        let win_energy: f64 = hann.iter().map(|w| w * w).sum();
        let mut buf: Vec<(f64, f64)> = (0..n)
            .map(|i| {
                let s = amp * (2.0 * PI * f_hz * i as f64 / sr).sin();
                (s * hann[i], 0.0)
            })
            .collect();
        fft_in_place(&mut buf);
        let bins = n / 2 + 1;
        let mut psd = vec![0.0; bins];
        for k in 0..bins {
            let (re, im) = buf[k];
            let scale = if k == 0 || k == n / 2 { 1.0 } else { 2.0 };
            psd[k] = scale * (re * re + im * im) / (n as f64 * win_energy);
        }
        let (peak_hz, _, ton_db) = tonal_peak(&psd, sr / n as f64, 100.0, 20_000.0);
        assert!((peak_hz - f_hz).abs() < 1.0, "peak_hz={peak_hz} vs {f_hz}");
        assert!(ton_db > 40.0, "expected strong tonal peak, got {ton_db}");
        let total_p: f64 = psd.iter().sum();
        let expected_p = 0.5 * amp * amp;
        assert!(
            (total_p - expected_p).abs() < 0.005,
            "Parseval power mismatch: {total_p} vs {expected_p}"
        );
    }

    #[test]
    fn wav_pcm16_roundtrip_handles_extra_chunks_and_rejects_malformed_containers() {
        let left = vec![0i16, 16384, -16384, 32767];
        let right = vec![0i16, 8192, -8192, 1000];
        let bytes = encode_wav_pcm16(48_000, &left, Some(&right), true);
        let wav = parse_wav_pcm16_bytes(&bytes).expect("valid wav");
        assert_eq!(wav.sample_rate_hz, 48_000);
        assert_eq!(wav.channels, 2);
        assert_eq!(wav.left.len(), 4);
        assert_eq!(wav.clipped_samples, 1);
        assert_eq!(wav.left_raw_peak, 32767);
        assert_eq!(wav.right_raw_peak, 8192);

        // Truncated payload
        let truncated = &bytes[..bytes.len() - 5];
        assert!(parse_wav_pcm16_bytes(truncated).is_err());

        // RIFF size exceeding actual buffer
        let mut bad_riff = bytes.clone();
        let inflated = (bad_riff.len() as u32) + 100;
        bad_riff[4..8].copy_from_slice(&inflated.to_le_bytes());
        assert!(parse_wav_pcm16_bytes(&bad_riff).is_err());

        // Invalid block_align (set to 2 instead of 4 for 2ch 16-bit)
        let mut bad_align = bytes.clone();
        bad_align[32..34].copy_from_slice(&2u16.to_le_bytes());
        assert!(parse_wav_pcm16_bytes(&bad_align).is_err());

        // Invalid byte_rate
        let mut bad_br = bytes.clone();
        bad_br[28..32].copy_from_slice(&999u32.to_le_bytes());
        assert!(parse_wav_pcm16_bytes(&bad_br).is_err());

        // Partial stereo frame (data chunk size not divisible by 4)
        let mut partial = encode_wav_pcm16(48_000, &left, Some(&right), false);
        let data_len = (left.len() * 4 - 2) as u32;
        partial[40..44].copy_from_slice(&data_len.to_le_bytes());
        let new_riff = (partial.len() - 8 - 2) as u32;
        partial[4..8].copy_from_slice(&new_riff.to_le_bytes());
        partial.truncate(partial.len() - 2);
        assert!(parse_wav_pcm16_bytes(&partial).is_err());

        // Trailing incomplete chunk header (< 8 bytes inside RIFF boundary)
        let mut trailing_hdr = encode_wav_pcm16(48_000, &left, Some(&right), false);
        trailing_hdr.extend_from_slice(b"JUNK");
        let new_riff_hdr = (trailing_hdr.len() - 8) as u32;
        trailing_hdr[4..8].copy_from_slice(&new_riff_hdr.to_le_bytes());
        assert!(parse_wav_pcm16_bytes(&trailing_hdr).is_err());

        // Odd-sized final JUNK chunk missing its mandatory RIFF pad byte
        let mut unpadded_odd = encode_wav_pcm16(48_000, &left, Some(&right), false);
        unpadded_odd.extend_from_slice(b"JUNK\x03\x00\x00\x00abc");
        let new_riff_odd = (unpadded_odd.len() - 8) as u32;
        unpadded_odd[4..8].copy_from_slice(&new_riff_odd.to_le_bytes());
        assert!(parse_wav_pcm16_bytes(&unpadded_odd).is_err());
    }

    #[test]
    fn causal_alignment_enforces_capture_arrival_floor_pre_epoch_and_ina219_overflow() {
        let mut tl = TelemetryTimeline::default();
        // t=500 ms captured at 500, arrived at 1_510_000_000 ns (+10 ms late!)
        tl.tel.push(TelPoint {
            mono_ms: 500,
            arrival_mono_ns: Some(1_510_000_000),
            l_mps: Some(0.12),
            r_mps: Some(0.12),
            gz_raw: Some(5),
            v_volts: Some(11.80),
            pan_deg: None,
            tilt_deg: None,
        });
        // t=2000 ms missing l_mps/r_mps (timestamp-only malformed record must never fabricate 0.0)
        tl.tel.push(TelPoint {
            mono_ms: 2_000,
            arrival_mono_ns: Some(3_001_000_000),
            l_mps: None,
            r_mps: None,
            gz_raw: None,
            v_volts: None,
            pan_deg: None,
            tilt_deg: None,
        });
        // HTTP status arrived at 1_505_000_000 ns with INA219 overflow true
        tl.status.push(StatusPoint {
            arrival_mono_ns: Some(1_505_000_000),
            power_last_mono_ms: Some(495),
            legacy_mono_ms: Some(495),
            motion_mode: Some("drive".to_owned()),
            cmd_left_mps: Some(0.15),
            cmd_right_mps: Some(0.15),
            fan_rpm: Some(3000),
            power_w: Some(99.9),
            current_a: Some(8.5),
            ina219_overflow: true,
            gimbal_pan_deg: Some(10.0),
            gimbal_tilt_deg: Some(0.0),
            stall_mask: Some(0),
        });

        // At frame end 500 ms (1_500_000_000 ns), TCP arrived at 1_510_000_000 ns -> MUST be excluded!
        let (delayed, ok_delayed) =
            join_causal_telemetry(&tl, Some(500), Some(1_500_000_000), true, 500, 1_500);
        assert!(!ok_delayed);
        assert!(delayed.l_mps.is_none());
        assert!(
            delayed.motion_mode.is_none(),
            "HTTP status arriving at +505 ms must not leak into +500 ms frame"
        );

        // At frame end 510 ms (1_510_000_000 ns), both TCP and HTTP have arrived; INA219 overflow hides power/current.
        let (at_510, ok_510) =
            join_causal_telemetry(&tl, Some(510), Some(1_510_000_000), true, 500, 1_500);
        assert!(ok_510);
        assert_eq!(at_510.telemetry_age_ms, Some(10));
        assert_eq!(at_510.status_age_ms, Some(5));
        assert_eq!(at_510.l_mps, Some(0.12));
        assert_eq!(at_510.ina219_overflow, Some(true));
        assert!(at_510.bus_power_w.is_none());
        assert!(at_510.bus_current_a.is_none());

        // Missing receipt clock (frame_end_mono_ns = None or arrival_mono_ns = None) on a synchronized bundle MUST withhold telemetry!
        let (no_end, ok_no_end) = join_causal_telemetry(&tl, Some(510), None, true, 500, 1_500);
        assert!(!ok_no_end);
        assert!(no_end.l_mps.is_none());
        let no_arr_tl = TelemetryTimeline {
            tel: vec![TelPoint {
                mono_ms: 500,
                arrival_mono_ns: None,
                l_mps: Some(0.12),
                r_mps: Some(0.12),
                gz_raw: Some(0),
                v_volts: Some(11.8),
                pan_deg: None,
                tilt_deg: None,
            }],
            status: Vec::new(),
        };
        let (no_arr, ok_no_arr) =
            join_causal_telemetry(&no_arr_tl, Some(510), Some(1_510_000_000), true, 500, 1_500);
        assert!(!ok_no_arr);
        assert!(no_arr.l_mps.is_none());

        // At frame end 1100 ms, wheel tel is 600 ms old (> 500 ms cap), even though HTTP status is still < 1500 ms old -> NOT ok!
        let (stale, ok_stale) =
            join_causal_telemetry(&tl, Some(1_100), Some(2_100_000_000), true, 500, 1_500);
        assert!(!ok_stale, "stale HTTP status alone must not keep frame ok");
        assert!(stale.l_mps.is_none());

        // At frame end 2010 ms, timestamp-only record with missing l_mps/r_mps must not align or fabricate 0.0.
        let (missing_fields, ok_missing) =
            join_causal_telemetry(&tl, Some(2_010), Some(3_010_000_000), true, 500, 1_500);
        assert!(!ok_missing);
        assert!(missing_fields.l_mps.is_none());

        // Pre-epoch frames (audio_start_moused_ms = -100.0) must stay unaligned with moused_mono_ms = None.
        let wav = synth_wave(48_000, 0.05, |_, _| (0.01, 0.01));
        let pre_manifest = RecordingManifest {
            schema: RECORDING_SCHEMA.to_owned(),
            label: "pre_epoch".to_owned(),
            audio_file: default_audio_file(),
            telemetry_file: default_telemetry_file(),
            clock: ManifestClock {
                domain: "pi_clock_monotonic".to_owned(),
                moused_epoch_mono_ns: Some(2_000_000_000),
                audio_start_mono_ns: Some(1_900_000_000), // -100 ms before epoch
                audio_end_mono_ns: None,
                audio_start_moused_ms: Some(-100.0),
                clock_uncertainty_ms: Some(2.0),
            },
            audio: ManifestAudio {
                device: "test".to_owned(),
                sample_rate_hz: 48_000,
                channels: 2,
                ..ManifestAudio::default()
            },
            ..RecordingManifest::default()
        };
        let pre_res = analyze_in_memory(
            &pre_manifest,
            &wav,
            &TelemetryTimeline::default(),
            None,
            &AnalysisConfig::default(),
            true,
        )
        .expect("pre-epoch analyze");
        assert_eq!(
            pre_res.summary.frames_unaligned,
            pre_res.summary.frames_total
        );
        assert!(pre_res.frames.iter().all(|f| f.moused_mono_ms.is_none()));
    }

    #[test]
    fn xrun_and_loss_gaps_invalidate_subsequent_timeline_and_reset_flux() {
        // Sudden loud step at sample 2048 coincides with an xrun event: flux must reset and
        // subsequent frames must lose sample-clock alignment (moused_mono_ms = None, Unaligned).
        let wav = synth_wave(48_000, 0.15, |i, t| {
            let amp = if i < 2048 { 0.002 } else { 0.20 };
            let s = amp * (2.0 * PI * 1_000.0 * t).sin();
            (s, s)
        });
        let manifest = RecordingManifest {
            schema: RECORDING_SCHEMA.to_owned(),
            label: "xrun_test".to_owned(),
            audio_file: default_audio_file(),
            telemetry_file: default_telemetry_file(),
            clock: ManifestClock {
                domain: "pi_clock_monotonic".to_owned(),
                moused_epoch_mono_ns: Some(1_000_000_000),
                audio_start_mono_ns: Some(1_000_000_000),
                audio_end_mono_ns: None,
                audio_start_moused_ms: Some(0.0),
                clock_uncertainty_ms: Some(2.0),
            },
            audio: ManifestAudio {
                device: "test".to_owned(),
                card: None,
                sample_rate_hz: 48_000,
                channels: 2,
                frames: None,
                xruns: 1,
                xrun_events: vec![AudioXrunEvent {
                    frame_index: 2048,
                    arrival_mono_ns: None,
                }],
                gap_events: Vec::new(),
            },
            ..RecordingManifest::default()
        };
        let res = analyze_in_memory(
            &manifest,
            &wav,
            &synth_timeline(0.15, 0.1, 0.1, 0.1),
            None,
            &AnalysisConfig::default(),
            true,
        )
        .expect("xrun analyze");
        assert!(res.summary.frames_xrun_gap >= 1);
        assert!(res.summary.frames_unaligned >= 1);
        // Every frame extending past sample 2048 must have lost timeline alignment.
        for f in &res.frames {
            if f.captured_ms > (2048.0 * 1000.0 / 48_000.0) + 0.01 {
                assert!(
                    f.moused_mono_ms.is_none(),
                    "frame at {} ms kept stale moused_mono_ms after xrun",
                    f.captured_ms
                );
            }
        }
        // First clean frame right after the xrun_gap must start fresh with spectral_flux == 0.0.
        let last_gap_idx = res
            .frames
            .iter()
            .rposition(|f| f.status == FrameStatus::XrunGap)
            .expect("at least one xrun_gap frame");
        assert_eq!(res.frames[last_gap_idx].spectral_flux, 0.0);
        if let Some(after) = res.frames.get(last_gap_idx + 1) {
            assert_eq!(
                after.spectral_flux, 0.0,
                "first frame after xrun_gap must not compute flux across discontinuity"
            );
        }

        // Unpositioned xrun (xruns=1, xrun_events=[]) must flag all frames as xrun_gap.
        let mut unpos = manifest;
        unpos.audio.xrun_events.clear();
        let unpos_res = analyze_in_memory(
            &unpos,
            &wav,
            &synth_timeline(0.15, 0.0, 0.0, 0.0),
            None,
            &AnalysisConfig::default(),
            true,
        )
        .expect("unpositioned xrun");
        assert_eq!(
            unpos_res.summary.frames_xrun_gap,
            unpos_res.summary.frames_total
        );
    }

    #[test]
    fn baseline_channel_lock_clean_stats_zero_excess_and_html_escaping() {
        // N2: Identical left signal, slight right-channel tweak around 6 dB threshold with opposite polarity.
        // Baseline locks the analysis channel so trial cannot switch channels and manufacture fake SNR.
        let base_wav = synth_wave(48_000, 0.1, |_, t| {
            let l = 0.05 * (2.0 * PI * 1_000.0 * t).sin();
            (l, -0.45 * l) // L-R ≈ +6.9 dB -> left(auto)
        });
        let trial_wav = synth_wave(48_000, 0.1, |_, t| {
            let l = 0.05 * (2.0 * PI * 1_000.0 * t).sin();
            (l, -0.55 * l) // L-R ≈ +5.2 dB -> would flip to mix without baseline lock!
        });
        let mk = |label: &str, note: &str| RecordingManifest {
            schema: "standalone.wav".to_owned(),
            label: label.to_owned(),
            note: note.to_owned(),
            audio_file: default_audio_file(),
            telemetry_file: default_telemetry_file(),
            ..RecordingManifest::default()
        };
        let cfg = AnalysisConfig::default();
        let base_res = analyze_in_memory(
            &mk("base", "private note"),
            &base_wav,
            &TelemetryTimeline::default(),
            None,
            &cfg,
            false,
        )
        .unwrap();
        let trial_res = analyze_in_memory(
            &mk("<img src=x onerror=alert(1)>", "SECRET_PRIVATE_NOTE_123"),
            &trial_wav,
            &TelemetryTimeline::default(),
            Some(&base_res.baseline_profile),
            &cfg,
            false,
        )
        .unwrap();
        assert_eq!(trial_res.summary.analysis_channel, "left(base)");
        // Identical left channel -> median_psd equals baseline median_psd identically (zero excess top bins).
        assert_eq!(trial_res.summary.excess_top_bins.as_ref().unwrap().len(), 0);
        // Single-frame identical baseline must also emit excess_peak_hz = None (never a spurious bin).
        let single_wav = synth_wave(48_000, 1024.0 / 48_000.0, |_, t| {
            let l = 0.05 * (2.0 * PI * 3_000.0 * t).sin();
            (l, l)
        });
        let single_base = analyze_in_memory(
            &mk("single_base", ""),
            &single_wav,
            &TelemetryTimeline::default(),
            None,
            &cfg,
            false,
        )
        .unwrap();
        let single_trial = analyze_in_memory(
            &mk("single_trial", ""),
            &single_wav,
            &TelemetryTimeline::default(),
            Some(&single_base.baseline_profile),
            &cfg,
            false,
        )
        .unwrap();
        assert_eq!(single_trial.frames.len(), 1);
        assert!(single_trial.frames[0].excess_peak_hz.is_none());
        assert_eq!(
            single_trial.summary.excess_top_bins.as_ref().unwrap().len(),
            0
        );

        // N5: Manifest-free directory containing only audio.wav must analyze cleanly (not read the directory itself).
        let tmp_dir = std::env::temp_dir().join(format!(
            "mouse_acoustic_manifest_free_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&tmp_dir);
        fs::create_dir_all(&tmp_dir).unwrap();
        let pcm_samples: Vec<i16> = vec![1000i16; 1024];
        let wav_bytes = encode_wav_pcm16(48_000, &pcm_samples, Some(&pcm_samples), false);
        fs::write(tmp_dir.join("audio.wav"), &wav_bytes).unwrap();
        let dir_res = analyze_path(&tmp_dir, None, &cfg).expect("manifest-free dir with audio.wav");
        assert_eq!(dir_res.frames.len(), 1);
        assert_eq!(dir_res.summary.frames_ok, 1);
        // Synchronized bundle directory with manifest.json + empty telemetry.ndjson must mark frames unaligned (B4).
        fs::write(
            tmp_dir.join("manifest.json"),
            r#"{"schema":"mouse.acoustic.recording.v1","label":"empty_tel","clock":{"domain":"pi_clock_monotonic","audio_start_moused_ms":0.0},"audio":{"sample_rate_hz":48000,"channels":2}}"#,
        )
        .unwrap();
        fs::write(tmp_dir.join("telemetry.ndjson"), "").unwrap();
        let empty_tel_res = analyze_path(&tmp_dir, None, &cfg).expect("empty telemetry bundle");
        let _ = fs::remove_dir_all(&tmp_dir);
        assert_eq!(empty_tel_res.summary.frames_ok, 0);
        assert_eq!(empty_tel_res.summary.frames_unaligned, 1);

        // N1: HTML viewer escapes markup in label, strips private `note`, and emits null for missing wheel telemetry.
        let html = render_html_viewer(&trial_res);
        assert!(html.contains("&lt;img src=x onerror=alert(1)&gt;"));
        assert!(!html.contains("<img src=x"));
        assert!(!html.contains("SECRET_PRIVATE_NOTE_123"));
        assert!(html.contains("\"wheel_mps\":[null"));

        // B3: Discontinuity strictly between non-overlapping windows (window=64, hop=512, xrun at 128) resets flux!
        let step_wav = synth_wave(48_000, 1024.0 / 48_000.0, |i, t| {
            let amp = if i < 128 { 0.001 } else { 0.30 };
            let s = amp * (2.0 * PI * 1_500.0 * t).sin();
            (s, s)
        });
        let inter_gap_manifest = RecordingManifest {
            schema: RECORDING_SCHEMA.to_owned(),
            label: "inter_gap".to_owned(),
            audio_file: default_audio_file(),
            telemetry_file: default_telemetry_file(),
            audio: ManifestAudio {
                device: "test".to_owned(),
                card: None,
                sample_rate_hz: 48_000,
                channels: 2,
                frames: None,
                xruns: 1,
                xrun_events: vec![AudioXrunEvent {
                    frame_index: 128,
                    arrival_mono_ns: None,
                }],
                gap_events: Vec::new(),
            },
            ..RecordingManifest::default()
        };
        let inter_cfg = AnalysisConfig {
            window_samples: 64,
            hop_samples: 512,
            ..AnalysisConfig::default()
        };
        let inter_res = analyze_in_memory(
            &inter_gap_manifest,
            &step_wav,
            &TelemetryTimeline::default(),
            None,
            &inter_cfg,
            true,
        )
        .unwrap();
        assert_eq!(inter_res.frames.len(), 2);
        assert_eq!(
            inter_res.frames[1].spectral_flux, 0.0,
            "discontinuity falling between windows must reset flux"
        );

        // N3: Clipped first window resets flux history so second clean window starts at flux 0.0.
        let clip_then_clean = synth_wave(48_000, 2048.0 / 48_000.0, |i, t| {
            let amp = if i < 1024 { 1.0 } else { 0.05 };
            let s = amp * (2.0 * PI * 1_500.0 * t).sin();
            (s, s)
        });
        let ctc_cfg = AnalysisConfig {
            window_samples: 1024,
            hop_samples: 1024,
            ..AnalysisConfig::default()
        };
        let ctc_res = analyze_in_memory(
            &mk("clip_then_clean", ""),
            &clip_then_clean,
            &TelemetryTimeline::default(),
            None,
            &ctc_cfg,
            false,
        )
        .unwrap();
        assert_eq!(ctc_res.frames[0].status, FrameStatus::Clipped);
        assert_eq!(ctc_res.frames[1].status, FrameStatus::Ok);
        assert_eq!(
            ctc_res.frames[1].spectral_flux, 0.0,
            "clean frame immediately following a clipped frame must reset flux"
        );

        // N2: Explicit --channel right on mono input must error.
        let mono = WavAudio {
            sample_rate_hz: 48_000,
            channels: 1,
            left: base_wav.left.clone(),
            right: None,
            left_raw_peak: base_wav.left_raw_peak,
            right_raw_peak: 0,
            clipped_samples: 0,
        };
        let right_cfg = AnalysisConfig {
            channel: ChannelMode::Right,
            ..AnalysisConfig::default()
        };
        assert!(
            analyze_in_memory(
                &mk("mono", ""),
                &mono,
                &TelemetryTimeline::default(),
                None,
                &right_cfg,
                false,
            )
            .is_err()
        );

        // N3: 0-clean-frame trial omits fabricated summary statistics, and 0-clean-frame baseline is rejected.
        let all_clipped = synth_wave(48_000, 0.05, |_, _| (1.0, 1.0));
        let clip_res = analyze_in_memory(
            &mk("clipped_base", ""),
            &all_clipped,
            &TelemetryTimeline::default(),
            None,
            &cfg,
            false,
        )
        .unwrap();
        assert_eq!(clip_res.baseline_profile.clean_frames, 0);
        assert!(clip_res.summary.median_bands.is_none());
        assert!(clip_res.summary.p95_bands.is_none());
        assert!(clip_res.summary.dominant_low_mid_peak_hz.is_none());
        assert!(clip_res.summary.max_spectral_flux.is_none());
        let clipped_trial = analyze_in_memory(
            &mk("clipped_trial", ""),
            &all_clipped,
            &TelemetryTimeline::default(),
            Some(&base_res.baseline_profile),
            &cfg,
            false,
        )
        .unwrap();
        assert_eq!(clipped_trial.summary.frames_clean, 0);
        assert!(clipped_trial.summary.delta_median_bands.is_none());
        assert!(clipped_trial.summary.median_excess_snr_db.is_none());
        assert!(
            analyze_in_memory(
                &mk("trial", ""),
                &trial_wav,
                &TelemetryTimeline::default(),
                Some(&clip_res.baseline_profile),
                &cfg,
                false,
            )
            .is_err()
        );

        // N5: Huge hop_samples must not overflow/panic.
        let huge_hop = AnalysisConfig {
            hop_samples: usize::MAX,
            ..AnalysisConfig::default()
        };
        let one_frame = analyze_in_memory(
            &mk("huge_hop", ""),
            &base_wav,
            &TelemetryTimeline::default(),
            None,
            &huge_hop,
            false,
        )
        .unwrap();
        assert_eq!(one_frame.frames.len(), 1);
    }

    #[test]
    fn sim_suite_separates_rolling_stall_whine_and_bump_from_idle_with_15khz_tone() {
        run_sim_suite(&AnalysisConfig::default(), false).expect("sim suite must pass");
    }

    #[test]
    fn cli_argument_validation_rejects_conflicting_and_bad_options() {
        assert!(run(&[]).is_err());
        assert!(run(&["--sim".to_owned(), "--recording".to_owned(), "x".to_owned()]).is_err());
        assert!(run(&["--sim".to_owned(), "--ndjson".to_owned()]).is_err());
        assert!(run(&["--sim".to_owned(), "--html".to_owned()]).is_err());
        assert!(run(&["--sim".to_owned(), "--baseline".to_owned(), "x".to_owned()]).is_err());
        assert!(
            run(&[
                "--compare".to_owned(),
                "a".to_owned(),
                "b".to_owned(),
                "--html".to_owned()
            ])
            .is_err()
        );
        assert!(
            run(&[
                "--compare".to_owned(),
                "a".to_owned(),
                "b".to_owned(),
                "--baseline".to_owned(),
                "c".to_owned()
            ])
            .is_err()
        );
        assert!(
            run(&[
                "--sim".to_owned(),
                "--window-samples".to_owned(),
                "1000".to_owned()
            ])
            .is_err()
        );
        assert!(run(&["--compare".to_owned(), "only_one".to_owned()]).is_err());
    }
}
