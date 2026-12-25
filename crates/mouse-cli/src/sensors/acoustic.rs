//! Import a `mouse.acoustic.recording.v1` trial directory into a `mouse_brain::Run`.
//!
//! Merges `telemetry.ndjson` (`StreamEvent::Scan` and `StreamEvent::Telemetry`) with
//! non-overlapping Hann STFT `AcousticFeatures` frames and an aligned `MediaRef::Wav`
//! reference in Pi monotonic receipt (`available_ms`) order. Moving scans have no SLAM
//! pose in the daemon stream, so LiDAR sweeps are published with `integrate_map: false`
//! to avoid smearing the occupancy grid.

use std::{
    fs::File,
    io::{BufRead, BufReader},
    path::Path,
};

use mouse_brain::{
    Config, LIDAR, Payload, Pose, Run, Scan, Source, Stamp, Timing,
    sensors::{AcousticFeatures, Imu, MediaRef},
};
use mouse_sim::ld19;
use moused::StreamEvent;
use serde::Deserialize;

use super::InertialInput;
use crate::acoustic::extract_bundle_for_brain;

const ACOUSTIC_HISTORY_LEN: usize = 256;

#[derive(Deserialize)]
struct TelemetryRow {
    kind: String,
    arrival_mono_ns: Option<u64>,
    event: Option<serde_json::Value>,
}

enum EventKind {
    Acoustic {
        stamp: Stamp,
        features: AcousticFeatures,
    },
    WavRef {
        stamp: Stamp,
        media: MediaRef,
    },
    Imu {
        stamp: Stamp,
        imu: Imu,
    },
    Laser {
        stamp: Stamp,
        scan: Scan,
    },
}

struct TimelineItem {
    available_ms: u64,
    tie_rank: u8,
    source_order: usize,
    kind: EventKind,
}

pub(super) fn acoustic(
    dir: &Path,
    mut visit: impl FnMut(&Run) -> Result<(), String>,
) -> Result<Run, String> {
    let bundle = extract_bundle_for_brain(dir)?;
    let epoch_ns = bundle.moused_epoch_mono_ns;

    let mut entries: Vec<TimelineItem> = Vec::new();
    let mut order = 0usize;

    // Tie rank 0: acoustic frames precede same-ms daemon events so rounded-ms ties never
    // leak same-millisecond motion into an acoustic window.
    for frame in bundle.frames {
        let mut stamp = Stamp::new(
            &bundle.sensor_id,
            frame.seq,
            frame.captured_ms,
            &bundle.physical_frame,
            &bundle.calibration,
        );
        stamp.available_ms = frame.available_ms;
        stamp.timing = Timing::EstimatedReceipt;
        stamp.uncertainty_ms = bundle.uncertainty_ms;
        stamp.valid = frame.valid;
        frame
            .features
            .validate()
            .map_err(|e| format!("acoustic {}: {e}", frame.seq))?;
        entries.push(TimelineItem {
            available_ms: frame.available_ms,
            tie_rank: 0,
            source_order: order,
            kind: EventKind::Acoustic {
                stamp,
                features: frame.features,
            },
        });
        order += 1;
    }

    // Tie rank 1: preserve lossless WAV reference over the causally aligned sample prefix,
    // using raw PCM calibration metadata independent of STFT channel selection.
    let wav_sensor = format!("{}_wav", bundle.sensor_id);
    if let Some(wav_ref) = bundle.wav_ref {
        let mut stamp = Stamp::new(
            &wav_sensor,
            1,
            wav_ref.captured_ms,
            &bundle.physical_frame,
            &bundle.wav_calibration,
        );
        stamp.available_ms = wav_ref.available_ms;
        stamp.timing = Timing::EstimatedReceipt;
        stamp.uncertainty_ms = bundle.uncertainty_ms;
        let media = MediaRef::Wav {
            file: wav_ref.file,
            start_frame: 0,
            frames: wav_ref.frames,
            rate_hz: bundle.sample_rate_hz,
            channels: bundle.channels,
        };
        media
            .validate()
            .map_err(|e| format!("audio media ref: {e}"))?;
        entries.push(TimelineItem {
            available_ms: wav_ref.available_ms,
            tie_rank: 1,
            source_order: order,
            kind: EventKind::WavRef { stamp, media },
        });
        order += 1;
    }

    // Read and validate daemon TCP stream events (including nested raw_esp32 packets,
    // LD19 frames, and sequence/clock monotonicity) from telemetry.ndjson upfront before
    // publishing any observation so malformed inputs fail without partial output.
    // All daemon events share tie_rank = 2 and preserve their recorded file/receipt order.
    let file = File::open(&bundle.telemetry_path)
        .map_err(|e| format!("{}: {e}", bundle.telemetry_path.display()))?;
    let mut imu = InertialInput::default();
    let mut prev_scan_seq: Option<u64> = None;
    let mut prev_scan_avail = 0u64;
    let mut prev_scan_cap = 0u64;
    let mut prev_tel_avail = 0u64;
    let mut prev_tel_cap = 0u64;
    for (idx, line) in BufReader::new(file).lines().enumerate() {
        let line_no = idx + 1;
        let line = line.map_err(|e| format!("{}: {e}", bundle.telemetry_path.display()))?;
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let row: TelemetryRow = serde_json::from_str(trimmed)
            .map_err(|e| format!("{} line {line_no}: {e}", bundle.telemetry_path.display()))?;
        if row.kind != "stream_event" {
            continue;
        }
        let Some(ev_val) = row.event else {
            return Err(format!(
                "{} line {line_no}: stream_event missing event payload",
                bundle.telemetry_path.display()
            ));
        };
        let ev_type = match ev_val.get("type").and_then(|t| t.as_str()) {
            Some("telemetry") => "telemetry",
            Some("scan") => "scan",
            Some(_) => continue,
            None => {
                return Err(format!(
                    "{} line {line_no}: stream_event missing event.type",
                    bundle.telemetry_path.display()
                ));
            }
        };
        let ev: StreamEvent = serde_json::from_value(ev_val).map_err(|e| {
            format!(
                "{} line {line_no}: malformed {ev_type} event: {e}",
                bundle.telemetry_path.display()
            )
        })?;
        let Some(arr_ns) = row.arrival_mono_ns else {
            return Err(format!(
                "{} line {line_no}: stream_event missing arrival_mono_ns",
                bundle.telemetry_path.display()
            ));
        };
        let Some(rel_ns) = arr_ns.checked_sub(epoch_ns) else {
            continue;
        };
        let arr_ms = rel_ns.div_ceil(1_000_000);
        match ev {
            StreamEvent::Telemetry {
                mono_ms,
                gz_raw,
                raw_esp32,
                ..
            } => {
                let avail_ms = arr_ms.max(mono_ms);
                if avail_ms < prev_tel_avail || mono_ms < prev_tel_cap {
                    return Err(format!(
                        "{} line {line_no}: telemetry stream clock reversed",
                        bundle.telemetry_path.display()
                    ));
                }
                let (stamp, prepared) = imu
                    .prepare(
                        mono_ms,
                        avail_ms,
                        Timing::Capture,
                        gz_raw,
                        raw_esp32.as_deref(),
                    )
                    .map_err(|e| {
                        format!("{} line {line_no}: {e}", bundle.telemetry_path.display())
                    })?;
                prev_tel_avail = avail_ms;
                prev_tel_cap = mono_ms;
                entries.push(TimelineItem {
                    available_ms: avail_ms,
                    tie_rank: 2,
                    source_order: order,
                    kind: EventKind::Imu {
                        stamp,
                        imu: prepared,
                    },
                });
                order += 1;
            }
            StreamEvent::Scan {
                rig,
                seq,
                mono_ms,
                raw_hex,
                ..
            } => {
                let avail_ms = arr_ms.max(mono_ms);
                if avail_ms < prev_scan_avail || mono_ms < prev_scan_cap {
                    return Err(format!(
                        "{} line {line_no}: laser stream clock reversed",
                        bundle.telemetry_path.display()
                    ));
                }
                if let Some(prev) = prev_scan_seq
                    && seq <= prev
                {
                    return Err(format!(
                        "{} line {line_no}: laser sequence did not advance ({seq} after {prev})",
                        bundle.telemetry_path.display()
                    ));
                }
                let raw = moused::hex_decode(&raw_hex).ok_or_else(|| {
                    format!(
                        "{} line {line_no}: invalid laser hex for sweep {seq}",
                        bundle.telemetry_path.display()
                    )
                })?;
                let decoded = ld19::decode(&raw);
                if decoded.crc_errors + decoded.trailing_bytes + decoded.skipped_bytes != 0 {
                    return Err(format!(
                        "{} line {line_no}: damaged laser sweep {seq}",
                        bundle.telemetry_path.display()
                    ));
                }
                let samples: Vec<_> = decoded.frames.into_iter().flat_map(|f| f.samples).collect();
                if samples.is_empty() {
                    return Err(format!(
                        "{} line {line_no}: empty laser sweep {seq}",
                        bundle.telemetry_path.display()
                    ));
                }
                let mut stamp = Stamp::new(LIDAR, seq, mono_ms, "ld19", "inline");
                stamp.available_ms = avail_ms;
                stamp.timing = Timing::Capture;
                // Moving acoustic recordings carry no SLAM pose, so never smear the map.
                let scan = Scan {
                    seq,
                    captured_ms: mono_ms,
                    pose: Pose::default(),
                    mount: rig.lidar(),
                    samples,
                    integrate_map: false,
                };
                scan.validate().map_err(|e| {
                    format!(
                        "{} line {line_no}: laser {seq}: {e}",
                        bundle.telemetry_path.display()
                    )
                })?;
                prev_scan_seq = Some(seq);
                prev_scan_avail = avail_ms;
                prev_scan_cap = mono_ms;
                entries.push(TimelineItem {
                    available_ms: avail_ms,
                    tie_rank: 2,
                    source_order: order,
                    kind: EventKind::Laser { stamp, scan },
                });
                order += 1;
            }
            _ => {}
        }
    }

    entries.sort_by_key(|e| (e.available_ms, e.tie_rank, e.source_order));

    let mut run = Run::open(
        Source::Replay,
        Config {
            history_len: ACOUSTIC_HISTORY_LEN,
            ..Config::default()
        },
    )
    .map_err(|e| e.to_string())?;

    for item in entries {
        match item.kind {
            EventKind::Acoustic { stamp, features } => {
                let seq = stamp.seq;
                run.publish(stamp, features)
                    .map_err(|e| format!("acoustic {seq}: {e}"))?;
            }
            EventKind::WavRef { stamp, media } => {
                run.publish(stamp, media)
                    .map_err(|e| format!("audio media ref: {e}"))?;
            }
            EventKind::Imu { stamp, imu } => {
                run.publish(stamp, imu).map_err(|e| format!("IMU: {e}"))?;
            }
            EventKind::Laser { stamp, scan } => {
                let seq = stamp.seq;
                run.publish(stamp, scan)
                    .map_err(|e| format!("laser {seq}: {e}"))?;
            }
        }
        visit(&run)?;
    }

    Ok(run)
}
