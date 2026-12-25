//! Parked replay and a passive flight recorder fed exclusively from a file.
use super::capture;
use mouse_brain::{
    sensors::{FRONT_DEPTH, WHEELS},
    terrain::profiles::{Calibration, Detector, FlightRecorder, Models},
};
use moused::StreamEvent;
use std::{
    fs::File,
    io::{self, BufRead, BufReader, Write},
    path::Path,
};

fn open(path: &str) -> Result<BufReader<File>, String> {
    File::open(path)
        .map(BufReader::new)
        .map_err(|e| format!("{path}: {e}"))
}

fn load(path: &str) -> Result<Models, String> {
    let config: Calibration =
        serde_json::from_reader(open(path)?).map_err(|e| format!("{path}: {e}"))?;
    config.fit().map_err(str::to_owned)
}

fn emit(out: &mut impl Write, v: &impl serde::Serialize) -> Result<(), String> {
    serde_json::to_writer(&mut *out, v).map_err(|e| e.to_string())?;
    writeln!(out).map_err(|e| e.to_string())
}

pub(super) fn run(args: &[String]) -> Result<(), String> {
    let mut out = io::stdout().lock();
    match args {
        [flag, config, opt, dir] if flag == "--imu-study" && opt == "--capture" => {
            let mut detector = Detector::new(load(config)?);
            capture::with_packets(Path::new(dir), |r, raw| {
                let p = r.point();
                if let Some(o) = p.last_event().and_then(|e| e.observation.as_ref()) {
                    match o.stamp.sensor.as_str() {
                        WHEELS => {
                            detector.observe(o.stamp.captured_ms, raw);
                        }
                        FRONT_DEPTH => emit(&mut out, &detector.compare(p))?,
                        _ => {}
                    }
                }
                Ok(())
            })?;
        }
        [flag, config, path] if flag == "--imu-flight" => {
            let mut recorder = FlightRecorder::new(load(config)?);
            for (i, line) in open(path)?.lines().enumerate() {
                let event: StreamEvent = serde_json::from_str(&line.map_err(|e| e.to_string())?)
                    .map_err(|e| format!("stream line {}: {e}", i + 1))?;
                if let StreamEvent::Telemetry {
                    mono_ms, raw_esp32, ..
                } = event
                    && let Some(clip) = recorder.observe(mono_ms, raw_esp32.as_deref())
                {
                    emit(&mut out, &clip)?;
                }
            }
            if let Some(clip) = recorder.finish() {
                emit(&mut out, &clip)?;
            }
        }
        _ => return Err(
            "expected --imu-study PROFILES --capture DIR or --imu-flight PROFILES STREAM.ndjson"
                .into(),
        ),
    }
    Ok(())
}
