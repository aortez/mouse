//! Offline analysis of a single forward wheel pulse. All times are Pi observations.
use std::fs::File;
use std::io::{BufRead, BufReader};

use moused::{StreamEvent, parse_esp32_telemetry};
use serde::{Deserialize, Serialize};
use serde_json::Value;

pub(super) mod watchdog;

const QUIET_SAMPLES: usize = 5;

#[derive(Deserialize)]
struct Record {
    at_ms: f64,
    kind: String,
    raw: String,
}

struct Sample {
    ms: f64,
    speed: [f64; 2],
    odo: [f64; 2],
}

impl Sample {
    fn quiet_at(&self, odo: [f64; 2]) -> bool {
        self.speed == [0.; 2] && self.odo == odo
    }
}

/// A zero speed may precede the last encoder change by one or more reports.
fn quiet_tail(samples: &[Sample]) -> &[Sample] {
    let Some(last) = samples.last() else {
        return samples;
    };
    let count = samples
        .iter()
        .rev()
        .take_while(|s| s.quiet_at(last.odo))
        .count();
    &samples[samples.len() - count..]
}

#[derive(Debug, Serialize)]
struct Report {
    pulse_ms: f64,
    pre_samples: usize,
    pre_quiet: bool,
    first_motion_after_start_ms: Option<f64>,
    forward_during_pulse: [bool; 2],
    first_zero_after_stop_ms: Option<f64>,
    final_quiet_after_stop_ms: Option<f64>,
    final_quiet_samples: usize,
    odometer_delta_cm: [f64; 2],
    max_gap_ms: f64,
    servo_errors: usize,
    servo_errors_since_start: usize,
    feedback_check_passed: bool,
}

fn analyze(reader: impl BufRead) -> Result<Report, String> {
    let mut samples = Vec::new();
    let mut start = None;
    let mut stop = None;
    let mut previous_ms = 0.;
    let mut servo_errors = 0;
    let mut servo_errors_since_start = 0;
    for (index, line) in reader.lines().enumerate() {
        let line = line.map_err(|e| e.to_string())?;
        let Record { at_ms, kind, raw } =
            serde_json::from_str(&line).map_err(|e| format!("line {}: {e}", index + 1))?;
        if at_ms < previous_ms {
            return Err(format!("out-of-order time at line {}", index + 1));
        }
        previous_ms = at_ms;
        if kind == "rx" {
            match parse_esp32_telemetry(&raw, at_ms as u64) {
                Some(StreamEvent::Telemetry {
                    l_mps,
                    r_mps,
                    odl_cm,
                    odr_cm,
                    ..
                }) => {
                    samples.push(Sample {
                        ms: at_ms,
                        speed: [l_mps, r_mps],
                        odo: [odl_cm, odr_cm],
                    });
                }
                Some(StreamEvent::ServoError { .. }) => {
                    servo_errors += 1;
                    servo_errors_since_start += usize::from(start.is_some());
                }
                // Opening the UART mid-line can leave an initial serial fragment.
                None if index == 0 && serde_json::from_str::<Value>(&raw).is_err() => {}
                _ => return Err(format!("invalid feedback at {at_ms} ms")),
            }
            continue;
        }
        if kind != "tx" {
            return Err(format!("unexpected record at {at_ms} ms"));
        }
        let cmd: Value =
            serde_json::from_str(&raw).map_err(|e| format!("command at {at_ms} ms: {e}"))?;
        match cmd["T"].as_i64() {
            Some(4)
                if matches!(cmd["cmd"].as_i64(), Some(0 | 2))
                    && (start.is_none() || stop.is_some()) =>
            {
                continue;
            }
            Some(1) => {}
            _ => return Err(format!("unexpected command at {at_ms} ms")),
        }
        match (cmd["L"].as_f64(), cmd["R"].as_f64()) {
            (Some(0.), Some(0.)) => {
                // Keep the first explicit stop. Later redundant writes cannot move it.
                if start.is_some() {
                    stop.get_or_insert(at_ms);
                }
            }
            (Some(l), Some(r)) if l == r && l > 0. && start.is_none() => start = Some(at_ms),
            _ => return Err(format!("expected a single forward pulse at {at_ms} ms")),
        }
    }
    let start = start.ok_or("missing forward pulse")?;
    let stop = stop
        .filter(|t| *t > start)
        .ok_or("missing stop after pulse")?;
    summarize(
        &samples,
        start,
        stop,
        servo_errors,
        servo_errors_since_start,
    )
}

fn summarize(
    samples: &[Sample],
    start: f64,
    stop: f64,
    servo_errors: usize,
    servo_errors_since_start: usize,
) -> Result<Report, String> {
    let (pre, response) = samples.split_at(samples.partition_point(|s| s.ms < start));
    let initial = pre.last().ok_or("missing pre-pulse feedback")?;
    let during = &response[..response.partition_point(|s| s.ms < stop)];
    let post = &response[response.partition_point(|s| s.ms <= stop)..];
    let last = post.last().ok_or("missing post-stop feedback")?;
    let pre_quiet = pre.len() >= QUIET_SAMPLES && pre.iter().all(|s| s.quiet_at(initial.odo));
    let forward_during_pulse =
        [0, 1].map(|i| during.iter().any(|s| s.ms > start && s.speed[i] > 0.));
    let tail = quiet_tail(post);
    let final_quiet_samples = tail.len();
    let quiet_start = tail.first();
    let first_motion = response.iter().find(|s| s.speed != [0.; 2]);
    let first_zero = post.iter().find(|s| s.speed == [0.; 2]);
    // Match the Pi logger's microsecond resolution in exported summaries.
    let ms = |delta: f64| (delta * 1000.).round() / 1000.;
    Ok(Report {
        pulse_ms: ms(stop - start),
        pre_samples: pre.len(),
        pre_quiet,
        first_motion_after_start_ms: first_motion.map(|s| ms(s.ms - start)),
        forward_during_pulse,
        first_zero_after_stop_ms: first_zero.map(|s| ms(s.ms - stop)),
        final_quiet_after_stop_ms: quiet_start.map(|s| ms(s.ms - stop)),
        final_quiet_samples,
        odometer_delta_cm: [0, 1].map(|i| last.odo[i] - initial.odo[i]),
        max_gap_ms: ms(samples[pre.len() - 1..]
            .windows(2)
            .map(|p| p[1].ms - p[0].ms)
            .fold(0., f64::max)),
        servo_errors,
        servo_errors_since_start,
        feedback_check_passed: pre_quiet
            && forward_during_pulse == [true; 2]
            && final_quiet_samples >= QUIET_SAMPLES,
    })
}

pub fn run(args: &[String]) -> Result<bool, String> {
    let (path, json) = match args {
        [opt, path] if opt == "--recording" => (path, false),
        [opt, path, flag] if opt == "--recording" && flag == "--json" => (path, true),
        _ => return Err("Usage: mouse gym bench-stop --recording FILE.ndjson [--json]".into()),
    };
    let file = File::open(path).map_err(|e| format!("{path}: {e}"))?;
    let r = analyze(BufReader::new(file))?;
    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&r).map_err(|e| e.to_string())?
        );
    } else {
        let time =
            |ms: Option<f64>| ms.map_or_else(|| "unobserved".into(), |ms| format!("{ms:.3} ms"));
        let [left, right] = r.forward_during_pulse;
        let [dl, dr] = r.odometer_delta_cm;
        println!(
            "Pi arrival times, {:.3} ms pulse, {} pre-pulse reports, quiet {}",
            r.pulse_ms, r.pre_samples, r.pre_quiet
        );
        println!(
            "First motion after start   {}   forward during pulse L {left} / R {right}",
            time(r.first_motion_after_start_ms)
        );
        println!(
            "First zero after stop   {}",
            time(r.first_zero_after_stop_ms)
        );
        println!(
            "Zero speed and fixed odometers through end   {} after stop, {} reports",
            time(r.final_quiet_after_stop_ms),
            r.final_quiet_samples
        );
        println!(
            "Odometer change L {dl} / R {dr} cm, max feedback gap {:.3} ms",
            r.max_gap_ms
        );
        println!(
            "Servo errors   {} since pulse start, {} in file",
            r.servo_errors_since_start, r.servo_errors
        );
        let outcome = if r.feedback_check_passed {
            "passed"
        } else {
            "incomplete"
        };
        println!("Feedback check {outcome}. Physical stopping time is unknown.");
    }
    Ok(r.feedback_check_passed)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn row(ms: u64, kind: &str, msg: Value) -> String {
        json!({"at_ms":ms,"kind":kind,"raw":msg.to_string()}).to_string()
    }

    fn feedback(ms: u64, speeds: [f64; 2], left: i32) -> String {
        row(
            ms,
            "rx",
            json!({
                "T":1001,"L":speeds[0],"R":speeds[1],"odl":left,"odr":5,"v":1200,"gz":-12
            }),
        )
    }

    fn command(ms: u64, speed: f64) -> String {
        row(ms, "tx", json!({"T":1,"L":speed,"R":speed}))
    }

    fn trial() -> Vec<String> {
        let mut rows: Vec<_> = (1..=5).map(|i| feedback(i * 50, [0.; 2], 2)).collect();
        rows.extend([
            command(280, 0.08),
            feedback(330, [0.03; 2], 3),
            command(630, 0.),
            feedback(680, [0.03; 2], 4),
            feedback(730, [0.; 2], 4), // The last encoder change can follow zero speed.
            command(750, 0.),
        ]);
        rows.extend((0..5).map(|i| feedback(780 + i * 50, [0.; 2], 5)));
        rows
    }

    fn replay(rows: &[String]) -> Result<Report, String> {
        analyze(rows.join("\n").as_bytes())
    }

    #[test]
    fn separates_first_zero_from_last_odometer_change_and_ignores_redundant_stops() {
        let mut rows = trial();
        rows.insert(0, row(10, "rx", json!({"T":1005,"id":2,"status":0})));
        rows.insert(1, row(20, "tx", json!({"T":4,"cmd":0})));
        rows.insert(
            0,
            json!({"at_ms":0,"kind":"rx","raw":"fragment"}).to_string(),
        );
        rows.push(row(1000, "tx", json!({"T":4,"cmd":2})));
        let r = replay(&rows).unwrap();
        assert!(r.feedback_check_passed);
        assert_eq!(r.pulse_ms, 350.);
        assert_eq!(r.first_motion_after_start_ms, Some(50.));
        assert_eq!(r.first_zero_after_stop_ms, Some(100.));
        assert_eq!(r.final_quiet_after_stop_ms, Some(150.));
        assert_eq!(r.final_quiet_samples, 5);
        assert_eq!(r.odometer_delta_cm, [3., 0.]);
        assert_eq!(r.servo_errors, 1);
        assert_eq!(r.servo_errors_since_start, 0);
    }

    #[test]
    fn late_or_one_sided_response_is_incomplete_even_with_a_quiet_end() {
        let mut rows = trial();
        rows[6] = feedback(330, [0.; 2], 2);
        let r = replay(&rows).unwrap();
        assert_eq!(r.first_motion_after_start_ms, Some(400.));
        assert!(!r.feedback_check_passed);
        rows[6] = feedback(330, [0., 0.03], 3);
        assert!(!replay(&rows).unwrap().feedback_check_passed);
    }

    #[test]
    fn requires_quiet_preflight_and_five_consecutive_final_samples() {
        let mut rows = trial();
        rows[2] = feedback(150, [0.; 2], 1);
        assert!(!replay(&rows).unwrap().feedback_check_passed);
        let mut rows = trial();
        rows.pop();
        assert!(!replay(&rows).unwrap().feedback_check_passed);
        rows.push(feedback(980, [0.01, 0.], 5));
        let r = replay(&rows).unwrap();
        assert_eq!(r.final_quiet_after_stop_ms, None);
        assert!(!r.feedback_check_passed);
    }

    #[test]
    fn rejects_invalid_input_or_extra_commands() {
        for bad in [
            command(300, 0.08),
            command(300, -0.08),
            row(300, "tx", json!({"T":4,"cmd":2})),
            row(300, "tx", json!({"T":1,"L":0})),
            row(300, "rx", json!({"T":1001,"L":0,"R":0})),
            feedback(270, [0.; 2], 2),
        ] {
            let mut rows = trial();
            rows.insert(6, bad);
            assert!(replay(&rows).is_err());
        }
        assert!(replay(&trial()[..7]).is_err());
        assert!(replay(&trial()[..8]).is_err());
    }
}
