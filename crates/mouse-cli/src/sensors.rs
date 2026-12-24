//! Offline adapters for the shared sensor timeline. All sources feed the
//! same observer. The command has no connection to the rover.
mod acoustic;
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
    Payload, Run, Snapshot, Stamp, Timing,
    processing::{AcousticWindow, AcousticWithImu, DepthWithImu, ImuWindow, ProjectDepth},
    recording::{Recorder, Registry},
    sensors::{AcousticFeatures, DepthFrame, IMU, Imu, MediaRef},
};
use serde_json::{Value, json};

enum Input<'a> {
    Simulation,
    Desktop(&'a Path),
    Parked(&'a Path),
    Acoustic(&'a Path),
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
            Self::Acoustic(path) => acoustic::acoustic(path, visit),
            Self::Recording(path) => Registry::default().replay(open(path)?, visit),
        }
    }
}

#[derive(Default)]
struct InertialInput {
    count: u64,
    hardware_seq: Option<bool>,
    last_seq: Option<u64>,
}

impl InertialInput {
    fn has_readings(&self) -> bool {
        self.count > 0
    }

    fn prepare(
        &mut self,
        ms: u64,
        available_ms: u64,
        timing: Timing,
        gyro_z_raw: i64,
        raw: Option<&str>,
    ) -> Result<(Stamp, Imu), String> {
        let (imu, hw_seq) = Imu::from_packet(gyro_z_raw, raw).map_err(|e| e.to_string())?;
        if self.hardware_seq.is_some_and(|hw| hw != hw_seq.is_some()) {
            return Err("IMU sequence source changed within the recording".into());
        }
        let next_count = self.count + 1;
        let seq = hw_seq.unwrap_or(next_count);
        if let Some(prev) = self.last_seq
            && seq <= prev
        {
            return Err(format!(
                "IMU: sequence did not advance ({seq} after {prev})"
            ));
        }
        let mut stamp = Stamp::new(IMU, seq, ms, "esp32_imu", "raw_counts");
        stamp.available_ms = available_ms;
        stamp.timing = timing;
        imu.validate().map_err(|e| format!("IMU: {e}"))?;
        self.hardware_seq = Some(hw_seq.is_some());
        self.count = next_count;
        self.last_seq = Some(seq);
        Ok((stamp, imu))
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
        let (stamp, imu) = self.prepare(ms, available_ms, timing, gyro_z_raw, raw)?;
        run.publish(stamp, imu).map_err(|e| format!("IMU: {e}"))?;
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
    } else if obs.value::<AcousticFeatures>().is_ok() {
        let acoustic = AcousticWindow {
            sensor: &obs.stamp.sensor,
            length_ms: 250,
            max_age_ms: 150,
        };
        match point.process(&acoustic) {
            Ok(summary) => {
                row["acoustic"] = json!(summary);
                let joined = AcousticWithImu {
                    acoustic,
                    imu: IMU_WINDOW,
                };
                match point.process(&joined) {
                    Ok((_, imu)) => row["imu"] = json!(imu),
                    Err(e) => row["imu_unavailable"] = json!(e.to_string()),
                }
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
            opt @ ("--session" | "--capture" | "--acoustic" | "--replay") if input.is_none() => {
                let path = Path::new(
                    args.next()
                        .ok_or_else(|| format!("missing path for {opt}"))?,
                );
                input = Some(match opt {
                    "--capture" => Input::Parked(path),
                    "--acoustic" => Input::Acoustic(path),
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
    let (mut gaps, mut paired, mut depths, mut acoustic_paired, mut acoustics) =
        (0u128, 0, 0, 0, 0);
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
            } else if obs.value::<AcousticFeatures>().is_ok() {
                acoustics += 1;
                acoustic_paired += usize::from(!row["imu"].is_null());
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
        if acoustics > 0 {
            writeln!(
                out,
                "{acoustic_paired}/{acoustics} acoustic frames paired with a preceding IMU window"
            )
            .map_err(|e| e.to_string())?;
        }
    }
    Ok(())
}
