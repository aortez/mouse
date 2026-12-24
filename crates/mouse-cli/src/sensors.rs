//! Offline adapters for the shared sensor timeline. All sources feed the
//! same observer. The command has no connection to the rover.
mod capture;
pub(crate) mod desktop;
mod simulation;

use std::{
    collections::BTreeMap,
    fs::File,
    io::{self, BufReader, Write},
    path::Path,
};

use mouse_brain::{
    Run, Snapshot, Stamp, Timing,
    processing::{DepthWithImu, ImuWindow, ProjectDepth},
    recording::{Recorder, Registry},
    sensors::{DepthFrame, IMU, Imu, MediaRef},
};
use serde::Deserialize;
use serde_json::{Value, json};

enum Input<'a> {
    Simulation,
    Desktop(&'a Path),
    Parked(&'a Path),
    Recording(&'a Path),
}

impl Input<'_> {
    fn read(&self, visit: impl FnMut(&Run) -> Result<(), String>) -> Result<Run, String> {
        let open = |p: &Path| {
            File::open(p)
                .map(BufReader::new)
                .map_err(|e| format!("{}: {e}", p.display()))
        };
        match self {
            Self::Simulation => simulation::demo(visit),
            Self::Desktop(path) => desktop::read(open(path)?, true, visit),
            Self::Parked(path) => capture::parked(path, visit),
            Self::Recording(path) => Registry::default().replay(open(path)?, visit),
        }
    }
}

#[derive(Deserialize, Default)]
struct Packet {
    #[serde(rename = "ms")]
    device_ms: Option<u32>,
    seq: Option<u64>,
    gx: Option<i64>,
    gy: Option<i64>,
    ax: Option<f64>,
    ay: Option<f64>,
    az: Option<f64>,
}

#[derive(Default)]
struct InertialInput {
    count: u64,
    hardware_seq: Option<bool>,
}

impl InertialInput {
    fn has_readings(&self) -> bool {
        self.count > 0
    }

    fn add(
        &mut self,
        run: &mut Run,
        ms: u64,
        available_ms: u64,
        timing: Timing,
        gyro_z_raw: i64,
        raw: Option<&str>,
    ) -> Result<(), String> {
        let packet: Packet = raw
            .map(serde_json::from_str)
            .transpose()
            .map_err(|e| format!("invalid IMU packet: {e}"))?
            .unwrap_or_default();
        let gyro_xy_raw = match (packet.gx, packet.gy) {
            (Some(x), Some(y)) => Some([x, y]),
            (None, None) => None,
            _ => return Err("partial gyro X/Y pair".into()),
        };
        let accel_raw = match (packet.ax, packet.ay, packet.az) {
            (Some(x), Some(y), Some(z)) => Some([x, y, z]),
            (None, None, None) => None,
            _ => return Err("partial accelerometer vector".into()),
        };
        if self
            .hardware_seq
            .is_some_and(|hw| hw != packet.seq.is_some())
        {
            return Err("IMU sequence source changed within the recording".into());
        }
        self.hardware_seq = Some(packet.seq.is_some());
        self.count += 1;
        let mut stamp = Stamp::new(
            IMU,
            packet.seq.unwrap_or(self.count),
            ms,
            "esp32_imu",
            "raw_counts",
        );
        stamp.available_ms = available_ms;
        stamp.timing = timing;
        run.publish(
            stamp,
            Imu {
                gyro_z_raw,
                gyro_xy_raw,
                accel_raw,
                device_ms: packet.device_ms,
            },
        )
        .map_err(|e| format!("IMU: {e}"))?;
        Ok(())
    }
}

const IMU_WINDOW: ImuWindow<'static> = ImuWindow {
    sensor: IMU,
    length_ms: 250,
    max_age_ms: 100,
};

/// Materialize views only on the event that requested them. A missing join
/// leaves the independent projection visible and reports the reason.
fn view(point: &Snapshot) -> Result<Value, String> {
    let event = point.last_event().ok_or("empty sensor run")?;
    let mut row = json!({
        "index": event.cursor.index(), "available_ms": event.available_ms,
        "map_epoch": point.map_epoch(), "map_revision": point.map_revision(),
        "missing_before": event.missing_before,
    });
    let Some(obs) = &event.observation else {
        row["type"] = json!("reset");
        return Ok(row);
    };
    row["type"] = json!(obs.schema());
    row["stamp"] = json!(obs.stamp);
    if !obs.stamp.valid {
        row["unavailable"] = json!("invalid reading");
    } else if obs.value::<DepthFrame>().is_ok() {
        let depth = ProjectDepth {
            sensor: &obs.stamp.sensor,
            max_age_ms: 150,
        };
        let joined = DepthWithImu {
            depth,
            imu: IMU_WINDOW,
        };
        let projection = match point.process(&joined) {
            Ok((points, imu)) => {
                row["imu"] = json!(imu);
                Ok(points)
            }
            Err(e) => {
                row["imu_unavailable"] = json!(e.to_string());
                point.process(&depth)
            }
        };
        match projection {
            Ok(points) => {
                row["valid_zones"] = json!(points.xyz_mm.iter().flatten().flatten().count());
                row["xyz_mm"] = json!(points.xyz_mm);
            }
            Err(e) => row["unavailable"] = json!(e.to_string()),
        }
    } else if obs.value::<Imu>().is_ok() {
        let window = ImuWindow {
            sensor: &obs.stamp.sensor,
            ..IMU_WINDOW
        };
        match point.process(&window) {
            Ok(imu) => row["imu"] = json!(imu),
            Err(e) => row["imu_unavailable"] = json!(e.to_string()),
        }
    } else if let Ok(media) = obs.value::<MediaRef>() {
        row["media"] = json!(media);
    } else if let Some(scan) = &event.scan {
        row["samples"] = json!(scan.samples.len());
    }
    Ok(row)
}

pub fn run(args: &[String]) -> Result<(), String> {
    let mut args = args.iter();
    let mut input = None;
    let (mut ndjson, mut record) = (false, false);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--record" if !ndjson && !record => record = true,
            "--ndjson" if !ndjson && !record => ndjson = true,
            opt @ ("--session" | "--capture" | "--replay") if input.is_none() => {
                let path = Path::new(
                    args.next()
                        .ok_or_else(|| format!("missing path for {opt}"))?,
                );
                input = Some(match opt {
                    "--capture" => Input::Parked(path),
                    "--session" => Input::Desktop(path),
                    _ => Input::Recording(path),
                });
            }
            other => return Err(format!("unexpected or conflicting sensor option {other}")),
        }
    }
    let input = input.unwrap_or(Input::Simulation);
    if record {
        let mut writer = None;
        let run = input.read(|run| {
            if writer.is_none() {
                writer = Some(Recorder::new(io::stdout().lock(), run)?);
            }
            writer.as_mut().unwrap().flush_run(run)
        })?;
        return writer.ok_or("no samples to record")?.flush_run(&run);
    }

    let mut out = io::stdout().lock();
    let mut counts = BTreeMap::<String, usize>::new();
    let (mut gaps, mut paired, mut depths) = (0u128, 0, 0);
    let mut last_index = 0;
    let run = input.read(|run| {
        let point = run.snapshot();
        if point.cursor().index() == last_index {
            return Ok(()); // Clock advance only.
        }
        last_index = point.cursor().index();
        let row = view(&point)?;
        let event = point.last_event().unwrap();
        if let Some(obs) = &event.observation {
            *counts.entry(obs.stamp.sensor.clone()).or_default() += 1;
            gaps += event.missing_before as u128;
            if obs.value::<DepthFrame>().is_ok() {
                depths += 1;
                paired += usize::from(!row["imu"].is_null());
            }
        }
        if ndjson {
            writeln!(out, "{row}").map_err(|e| e.to_string())?;
        }
        Ok(())
    })?;
    if counts.is_empty() {
        return Err("no sensor samples".into());
    }
    if !ndjson {
        let point = run.snapshot();
        writeln!(
            out,
            "Offline sensors · {} events · {} missing · map {}.{}",
            point.cursor().index(),
            gaps,
            point.map_epoch(),
            point.map_revision()
        )
        .map_err(|e| e.to_string())?;
        for (name, count) in counts {
            writeln!(out, "{name:<20} {count:>5}").map_err(|e| e.to_string())?;
        }
        if depths > 0 {
            writeln!(
                out,
                "{paired}/{depths} depth frames paired with a preceding IMU window"
            )
            .map_err(|e| e.to_string())?;
        }
    }
    Ok(())
}
