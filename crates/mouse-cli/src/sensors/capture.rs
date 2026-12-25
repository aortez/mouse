//! Import a short, parked Sensor Lab directory. Its independent files have
//! no shared delivery cursor. Use the recorded receipt estimates and preserve
//! order within each input, rejecting reversals instead of sorting them away.

use std::{
    fs::File,
    io::{BufRead, BufReader},
    path::Path,
};

use mouse_brain::{
    Config, LIDAR, Pose, Run, Scan, Source, Stamp, Timing,
    sensors::{DepthFrame, FRONT_DEPTH, IMU, Imu, MediaRef, WHEELS, Wheels},
    terrain::{Gravity, InertialSample},
};
use mouse_sim::{ld19, rig::SensorRig, tof};
use moused::StreamEvent;
use serde::{Deserialize, de::DeserializeOwned};

use super::InertialInput;

#[derive(Deserialize)]
struct Depth {
    frame: u64,
    raw_mm: tof::Grid,
    estimated_moused_receipt_ms: f64,
    receipt_ms: Option<f64>,
}

#[derive(Deserialize)]
struct Photo {
    receipt_ms: Option<f64>,
}

fn rows<T: DeserializeOwned>(path: &Path) -> Result<Vec<T>, String> {
    let file = File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
    BufReader::new(file)
        .lines()
        .enumerate()
        .map(|(i, line)| {
            let line = line.map_err(|e| e.to_string())?;
            serde_json::from_str(&line)
                .map_err(|e| format!("{} line {}: {e}", path.display(), i + 1))
        })
        .collect()
}

enum Input {
    Telemetry(i64, Option<String>, Wheels),
    Laser(u64, String),
    Depth(u64, tof::Grid),
    Camera(usize),
}

fn estimated(ms: f64) -> Result<u64, String> {
    if !(0. ..u64::MAX as f64).contains(&ms) {
        return Err("invalid estimated receipt time".into());
    }
    Ok(ms.ceil() as u64)
}

struct Timeline {
    rig: SensorRig,
    entries: Vec<(u64, Input)>,
}
fn timeline(dir: &Path) -> Result<Timeline, String> {
    let depth: Vec<Depth> = rows(&dir.join("tof.ndjson"))?;
    let first = depth.first().ok_or("no depth frames")?;
    let offset = first
        .receipt_ms
        .map(|t| first.estimated_moused_receipt_ms - t);
    let mut entries = Vec::new();
    let mut last = 0.;
    for d in depth {
        if d.estimated_moused_receipt_ms < last {
            return Err("depth clock reversed".into());
        }
        last = d.estimated_moused_receipt_ms;
        entries.push((estimated(last)?, Input::Depth(d.frame, d.raw_mm)));
    }

    let photos = dir.join("photos.json");
    if photos.try_exists().map_err(|e| e.to_string())? {
        let file = File::open(photos).map_err(|e| e.to_string())?;
        let index: Vec<Photo> = serde_json::from_reader(file).map_err(|e| e.to_string())?;
        let mut previous = None;
        for (i, photo) in index.into_iter().enumerate() {
            if let Some(t) = photo.receipt_ms {
                if previous.is_some_and(|p| t < p) {
                    return Err("camera clock reversed".into());
                }
                previous = Some(t);
                let ms = estimated(t + offset.ok_or("no camera clock alignment")?)?;
                entries.push((ms, Input::Camera(i)));
            }
        }
    }

    // No tracking data here. A single pose is only justified by a parked capture.
    let mut ticks = None;
    let mut previous = 0;
    let mut rig = None;
    for e in rows(&dir.join("stream.ndjson"))? {
        let (ms, input) = match e {
            StreamEvent::Scan {
                rig: scan_rig,
                seq,
                mono_ms,
                raw_hex,
                ..
            } => {
                if rig
                    .replace(scan_rig)
                    .is_some_and(|previous| previous != scan_rig)
                {
                    return Err("sensor rig changed during parked capture".into());
                }
                (mono_ms, Input::Laser(seq, raw_hex))
            }
            StreamEvent::Telemetry {
                mono_ms,
                el_ticks,
                er_ticks,
                l_mps,
                r_mps,
                odl_cm,
                odr_cm,
                gz_raw,
                raw_esp32,
                ..
            } => {
                let pair = el_ticks
                    .zip(er_ticks)
                    .ok_or("missing parked encoder ticks")?;
                if l_mps != 0. || r_mps != 0. || ticks.replace(pair).is_some_and(|p| p != pair) {
                    return Err("wheel feedback changed in parked capture".into());
                }
                (
                    mono_ms,
                    Input::Telemetry(
                        gz_raw,
                        raw_esp32,
                        Wheels {
                            l_mps,
                            r_mps,
                            odl_cm,
                            odr_cm,
                            el_ticks,
                            er_ticks,
                            device_seq: None,
                        },
                    ),
                )
            }
            StreamEvent::Motion { .. } => return Err("motion during parked capture".into()),
            _ => continue,
        };
        if ms < previous {
            return Err("daemon stream clock reversed".into());
        }
        previous = ms;
        entries.push((ms, input));
    }
    let (Some(rig), Some(_)) = (rig, ticks) else {
        return Err("expected LiDAR and parked wheel feedback".into());
    };
    // Stable tie break: depth first, then photo, then daemon events.
    // An IMU packet in the same rounded millisecond cannot leak into depth.
    entries.sort_by_key(|(ms, _)| *ms);
    Ok(Timeline { rig, entries })
}

pub(super) fn parked(
    dir: &Path,
    mut visit: impl FnMut(&Run) -> Result<(), String>,
) -> Result<Run, String> {
    with_packets(dir, |run, _| visit(run))
}

/// Supply the original v7 packet only on the matching wheel delivery. It
/// carries diagnostics and motor outputs absent from a generic IMU journal.
pub(super) fn with_packets(
    dir: &Path,
    mut visit: impl FnMut(&Run, Option<&str>) -> Result<(), String>,
) -> Result<Run, String> {
    let mut run = Run::open(Source::Replay, Config::default()).map_err(|e| e.to_string())?;
    let mut imu = InertialInput::default();
    let Timeline { rig, entries } = timeline(dir)?;
    for (ms, input) in entries {
        match input {
            Input::Laser(seq, hex) => {
                let raw = moused::hex_decode(&hex).ok_or("invalid laser hex")?;
                let decoded = ld19::decode(&raw);
                if decoded.crc_errors + decoded.trailing_bytes + decoded.skipped_bytes != 0 {
                    return Err(format!("damaged laser sweep {seq}"));
                }
                let mut stamp = Stamp::new(LIDAR, seq, ms, "ld19", "inline");
                stamp.timing = Timing::Receipt;
                run.publish(
                    stamp,
                    Scan {
                        seq,
                        captured_ms: ms,
                        pose: Pose::default(),
                        mount: rig.lidar(),
                        samples: decoded.frames.into_iter().flat_map(|f| f.samples).collect(),
                        integrate_map: true,
                    },
                )
                .map_err(|e| format!("laser {seq}: {e}"))?;
            }
            Input::Telemetry(gz, raw, mut wheels) => {
                let (seq, device_seq) =
                    imu.add(&mut run, ms, ms, Timing::Receipt, gz, raw.as_deref())?;
                visit(&run, None)?;
                wheels.device_seq = device_seq;
                let mut stamp = Stamp::new(WHEELS, seq, ms, "chassis", "mouse_v1");
                stamp.timing = Timing::Receipt;
                run.publish(stamp, wheels)
                    .map_err(|e| format!("wheel feedback: {e}"))?;
                visit(&run, raw.as_deref())?;
                continue;
            }
            Input::Depth(seq, raw_mm) => {
                let mut stamp = Stamp::new(FRONT_DEPTH, seq, ms, "tof", rig.depth_calibration());
                stamp.timing = Timing::EstimatedReceipt;
                run.publish(
                    stamp,
                    DepthFrame {
                        raw_mm,
                        mount: rig.depth(),
                    },
                )
                .map_err(|e| format!("depth {seq}: {e}"))?;
            }
            Input::Camera(index) => {
                let mut stamp = Stamp::new(
                    "camera",
                    index as u64,
                    ms,
                    if rig.is_original() {
                        "gimbal"
                    } else {
                        "front_camera"
                    },
                    "unknown",
                );
                stamp.timing = Timing::EstimatedReceipt;
                run.publish(
                    stamp,
                    MediaRef::Jpeg {
                        file: format!("camera{index}.jpg"),
                    },
                )
                .map_err(|e| e.to_string())?;
            }
        }
        visit(&run, None)?;
    }
    Ok(run)
}

/// Calibrate from a full, validated stationary capture, independent of the
/// live run's bounded history. Only the three summary vectors leave the CLI.
pub(super) fn reference(dir: &Path) -> Result<Gravity, String> {
    let mut times = Vec::new();
    let mut samples = Vec::new();
    parked(dir, |run| {
        let Some(event) = run.point().last_event() else {
            return Ok(());
        };
        let Some(obs) = event.observation.as_ref() else {
            return Ok(());
        };
        match obs.stamp.sensor.as_str() {
            IMU => {
                let imu = obs.value::<Imu>().map_err(|e| e.to_string())?;
                samples.push(InertialSample {
                    ms: obs.stamp.captured_ms,
                    device_ms: imu.device_ms,
                    gyro_z: imu.gyro_z_raw,
                    accel: imu.accel_raw,
                });
            }
            FRONT_DEPTH => {
                if event.missing_before != 0 {
                    return Err("missing depth frame in reference".into());
                }
                times.push(obs.stamp.captured_ms as f64);
            }
            _ => {}
        }
        Ok(())
    })?;
    Gravity::reference(&times, samples).map_err(|e| format!("{}: {e}", dir.display()))
}
