//! Compare the three stationary UART windows using the Pi's monotonic timestamps.
use std::collections::BTreeMap;
use std::fs::File;
use std::io::{BufRead, BufReader};

use super::motion::{ImuVariation, median};
use moused::{StreamEvent, parse_esp32_telemetry};
use serde::{Deserialize, Serialize};
use serde_json::Value;

const PHASES: [&str; 3] = ["original", "without_gimbal", "restored"];
const SETTLE_MS: u64 = 1500;

#[derive(Deserialize)]
struct Record {
    us: u64,
    kind: String,
    raw: String,
}

#[derive(Default)]
struct Window {
    times: Vec<u64>,
    gyro: Vec<f64>,
    imu: ImuVariation,
    errors: usize,
    sent: usize,
    delays: Vec<f64>,
}

#[derive(Serialize)]
struct Echo {
    sent: usize,
    matched: usize,
    median_ms: Option<f64>,
    max_ms: Option<f64>,
}

#[derive(Serialize)]
struct Summary {
    phase: &'static str,
    samples: usize,
    hz: f64,
    median_gap_ms: f64,
    max_gap_ms: f64,
    servo_errors: usize,
    imu: ImuVariation,
    gz_median_raw: f64,
    gz_range_raw: [f64; 2],
    gz_mad_raw: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    echo: Option<Echo>,
}

impl Window {
    fn summarize(mut self, phase: &'static str) -> Result<Summary, String> {
        if self.times.first() == self.times.last() {
            return Err(format!(
                "{phase} needs at least two distinct settled telemetry times"
            ));
        }
        let samples = self.times.len();
        let elapsed = self.times[samples - 1] - self.times[0];
        let mut gaps: Vec<_> = self
            .times
            .windows(2)
            .map(|t| (t[1] - t[0]) as f64 / 1000.)
            .collect();
        let center = median(&mut self.gyro);
        let gz_range_raw = [self.gyro[0], self.gyro[samples - 1]];
        for x in &mut self.gyro {
            *x = (*x - center).abs();
        }
        Ok(Summary {
            phase,
            samples,
            hz: gaps.len() as f64 * 1_000_000. / elapsed as f64,
            median_gap_ms: median(&mut gaps),
            max_gap_ms: gaps[gaps.len() - 1],
            servo_errors: self.errors,
            imu: self.imu,
            gz_median_raw: center,
            gz_range_raw,
            gz_mad_raw: median(&mut self.gyro),
            echo: (self.sent > 0).then(|| Echo {
                sent: self.sent,
                matched: self.delays.len(),
                median_ms: (!self.delays.is_empty()).then(|| median(&mut self.delays)),
                max_ms: self.delays.last().copied(),
            }),
        })
    }
}

fn analyze(reader: impl BufRead) -> Result<Vec<Summary>, String> {
    let mut windows = [Window::default(), Window::default(), Window::default()];
    let mut probes = BTreeMap::new();
    let mut odometers = None;
    let mut last = 0;
    let mut start = 0;
    let mut phase = "";
    let mut first_rx = true;
    for (index, line) in reader.lines().enumerate() {
        let line = line.map_err(|e| e.to_string())?;
        let Record { us, kind, raw } =
            serde_json::from_str(&line).map_err(|e| format!("line {}: {e}", index + 1))?;
        if us < last || phase == "end" {
            return Err(format!("out-of-order record at line {}", index + 1));
        }
        last = us;
        match (kind.as_str(), phase, raw.as_str()) {
            ("phase", "", "preflight") => phase = "preflight",
            ("phase", "" | "preflight", "original") => phase = "original",
            ("phase", "original", "without_gimbal") => phase = "without_gimbal",
            ("phase", "without_gimbal", "restored") => phase = "restored",
            ("phase", "restored", "reset") => phase = "reset",
            ("phase", "reset", "verified") => phase = "verified",
            ("end", "restored" | "verified", "app resumed") => phase = "end",
            ("rx" | "tx", _, _) if !phase.is_empty() => {}
            _ => return Err(format!("unexpected record at line {}", index + 1)),
        }
        if kind == "phase" || kind == "end" {
            start = us;
            continue;
        }
        let settled = us - start >= SETTLE_MS * 1000;
        let window = PHASES
            .iter()
            .position(|&name| name == phase)
            .filter(|_| settled);
        let tx = kind == "tx";
        // The very first read can start in the middle of a serial line.
        let partial_allowed = !tx && std::mem::take(&mut first_rx);
        let msg: Value = match serde_json::from_str(&raw) {
            Ok(v) => v,
            Err(_) if partial_allowed && !settled => continue,
            Err(e) => return Err(format!("invalid UART line at {us} us: {e}")),
        };
        match msg["T"].as_i64() {
            Some(4) if matches!(msg["cmd"].as_i64(), Some(0 | 2)) => continue,
            Some(143) => {
                let probe = msg["probe"].as_i64().ok_or("missing echo probe number")?;
                if probe < 0 {
                    continue;
                }
                if msg["cmd"] != 1 {
                    return Err(format!("invalid probe {probe}"));
                }
                if tx {
                    if probes.insert(probe, Some((us, window))).is_some() {
                        return Err(format!("duplicate probe {probe}"));
                    }
                    if let Some(i) = window {
                        windows[i].sent += 1;
                    }
                } else {
                    let (sent, origin) = probes
                        .get_mut(&probe)
                        .and_then(Option::take)
                        .ok_or_else(|| format!("unmatched or duplicate echo {probe}"))?;
                    if let Some(i) = origin {
                        windows[i].delays.push((us - sent) as f64 / 1000.);
                    }
                }
                continue;
            }
            _ if tx => return Err(format!("unexpected command at {us} us")),
            _ => {}
        }
        match parse_esp32_telemetry(&raw, us / 1000) {
            Some(StreamEvent::ServoError { .. }) => {
                if let Some(i) = window {
                    windows[i].errors += 1;
                }
            }
            Some(StreamEvent::Telemetry {
                l_mps,
                r_mps,
                odl_cm,
                odr_cm,
                pan_deg,
                gz_raw,
                ..
            }) => {
                let odo = [odl_cm, odr_cm];
                if l_mps != 0. || r_mps != 0. || *odometers.get_or_insert(odo) != odo {
                    return Err(format!("wheel speed or odometer changed at {us} us"));
                }
                if settled && pan_deg.is_some() != (phase != "without_gimbal") {
                    return Err(format!(
                        "unexpected gimbal fields during {phase} at {us} us"
                    ));
                }
                if let Some(i) = window {
                    windows[i].times.push(us);
                    windows[i].gyro.push(gz_raw as f64);
                    windows[i].imu.observe(&msg);
                }
            }
            _ => return Err(format!("invalid feedback at {us} us")),
        }
    }
    if phase != "end" {
        return Err("incomplete gimbal timing recording".into());
    }
    windows
        .into_iter()
        .zip(PHASES)
        .map(|(w, name)| w.summarize(name))
        .collect()
}

pub fn run(args: &[String]) -> Result<(), String> {
    let (file, json) = match args {
        [opt, path] if opt == "--recording" => (path, false),
        [opt, path, flag] if opt == "--recording" && flag == "--json" => (path, true),
        _ => return Err("expected --recording FILE.ndjson [--json]".into()),
    };
    let input = File::open(file).map_err(|e| format!("{file}: {e}"))?;
    let phases = analyze(BufReader::new(input))?;
    if json {
        let report =
            serde_json::json!({"wheels_quiet": true, "settle_ms": SETTLE_MS, "phases": phases});
        println!(
            "{}",
            serde_json::to_string_pretty(&report).map_err(|e| e.to_string())?
        );
    } else {
        println!("No wheel motion reported. First {SETTLE_MS} ms excluded from each phase.");
        for p in phases {
            println!(
                "{:<15} {:>4} samples, {:>5.2} Hz, median/max gap {:.1}/{:.1} ms, {} servo errors",
                p.phase, p.samples, p.hz, p.median_gap_ms, p.max_gap_ms, p.servo_errors
            );
            println!(
                "  Gyro Z (raw)  {} to {}, median {}, MAD {}",
                p.gz_range_raw[0], p.gz_range_raw[1], p.gz_median_raw, p.gz_mad_raw
            );
            p.imu.print(p.samples);
            if let Some(e) = p.echo {
                print!("  UART echoes   {}/{} matched", e.matched, e.sent);
                if let (Some(med), Some(max)) = (e.median_ms, e.max_ms) {
                    print!(", median/max round trip {med:.2}/{max:.2} ms");
                }
                println!();
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn record(us: u64, kind: &str, raw: &str) -> String {
        json!({"us": us, "kind": kind, "raw": raw}).to_string()
    }

    fn sample(us: u64, with_gimbal: bool, speed: f64, odo: i32) -> String {
        let mut t = json!({"T":1001,"L":speed,"R":0,"odl":odo,"odr":3,"gz":-7,"v":1170});
        if with_gimbal {
            t["pan"] = json!(1);
            t["tilt"] = json!(2);
        }
        record(us, "rx", &t.to_string())
    }

    fn fixture() -> Vec<String> {
        let mut data = vec![];
        for (i, phase) in PHASES.iter().enumerate() {
            let us = i as u64 * 2_000_000;
            data.push(record(us, "phase", phase));
            data.push(sample(us + 10, i == 1, 0., 5)); // previous mode during settling
            data.push(sample(us + 1_500_000, i != 1, 0., 5));
            data.push(sample(us + 1_550_000, i != 1, 0., 5));
        }
        data.push(record(6_000_000, "end", "app resumed"));
        data
    }

    #[test]
    fn pairs_echoes_by_id_and_excludes_setup_and_unmatched_delays() {
        let mut data = fixture();
        let ping =
            |us, kind, id: i64| record(us, kind, &json!({"T":143,"cmd":1,"probe":id}).to_string());
        data.splice(
            3..3,
            [
                ping(1_500_100, "tx", -1),
                ping(1_501_000, "tx", 3),
                ping(1_510_000, "tx", 5),
                ping(1_515_000, "rx", 5),
            ],
        );
        data.insert(1, record(1, "rx", "fragment"));
        let results = analyze(data.join("\n").as_bytes()).unwrap();
        let e = results[0].echo.as_ref().unwrap();
        assert_eq!(
            (e.matched, e.sent, e.median_ms, e.max_ms),
            (1, 2, Some(5.), Some(5.))
        );
        assert_eq!(results[0].samples, 2);
        assert_eq!(results[0].hz, 20.);
        assert!(results[1].echo.is_none());
        data.insert(8, ping(1_519_000, "rx", 5));
        assert!(analyze(data.join("\n").as_bytes()).is_err());
    }

    #[test]
    fn rejects_motion_even_during_settling_and_invalid_recordings() {
        for (i, replacement) in [
            (1, sample(10, true, 0.01, 5)),
            (5, sample(2_000_010, true, 0., 6)),
            (6, sample(3_500_000, true, 0., 5)),
            (8, record(4_000_000, "phase", "original")),
            (3, sample(40, true, 0., 5)),
            (2, record(1_500_000, "rx", "fragment")),
            (7, record(3_550_000, "tx", r#"{"T":1,"L":0,"R":0}"#)),
        ] {
            let mut data = fixture();
            data[i] = replacement;
            assert!(analyze(data.join("\n").as_bytes()).is_err(), "{}", data[i]);
        }
        let mut data = fixture();
        data.pop();
        assert!(analyze(data.join("\n").as_bytes()).is_err());
    }
}
