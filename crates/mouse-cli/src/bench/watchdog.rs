//! Look for a sustained stop *before* the first intervention by either Pi process.
use std::fs::File;
use std::io::{BufRead, BufReader};

use moused::{StreamEvent, parse_esp32_telemetry};
use serde::{Deserialize, Serialize};
use serde_json::Value;

use super::{QUIET_SAMPLES, Sample, quiet_tail};

const PHASES: [&str; 4] = ["preflight", "silence", "traffic", "recovery"];
const TIMEOUT_MS: u64 = 300;
const STOCK_MS: u64 = 3000;
const MAX_GAP_MS: f64 = 125.;

#[derive(Deserialize)]
struct Row {
    us: u64,
    kind: String,
    raw: String,
}

#[derive(Default)]
struct Phase {
    samples: Vec<Sample>,
    writes: Vec<(u64, Value)>,
    echoes: Vec<(u64, Value)>,
}

#[derive(Serialize)]
struct Trial {
    phase: &'static str,
    first_motion_ms: Option<f64>,
    last_motion_ms: Option<f64>,
    quiet_from_ms: Option<f64>,
    quiet_samples_before_stop: usize,
    first_stop_write_ms: f64,
    max_gap_ms: f64,
    matched_probes: usize,
    probe_echoes_after_quiet: usize,
    post_stop_samples: usize,
    passed: bool,
}

#[derive(Serialize)]
struct Report {
    requested_timeout_ms: u64,
    trials: [Trial; 2],
    echoed_restore_setting_ms: u64,
    passed: bool,
}

// This experiment uses one fixed forward setpoint and no other motion commands.
fn wheels(msg: &Value, target: f64) -> bool {
    msg["T"] == 1
        && ["L", "R"]
            .iter()
            .all(|key| msg[*key].as_f64() == Some(target))
}

fn read_phases(reader: impl BufRead) -> Result<[Phase; 4], String> {
    let mut windows: [Phase; 4] = Default::default();
    let mut next = 0;
    let mut previous = 0;
    let mut first_rx = true;
    let mut ended = false;
    for (index, line) in reader.lines().enumerate() {
        let row: Row = serde_json::from_str(&line.map_err(|e| e.to_string())?)
            .map_err(|e| format!("line {}: {e}", index + 1))?;
        if ended || row.us < previous {
            return Err(format!("out of order at line {}", index + 1));
        }
        previous = row.us;
        match row.kind.as_str() {
            "phase" if PHASES.get(next) == Some(&row.raw.as_str()) => {
                next += 1;
                continue;
            }
            "end" if next == 4 && row.raw == "app resumed" => {
                ended = true;
                continue;
            }
            // Derive the outcome from observations, never the logger's verdict.
            "pass" if matches!(next, 2 | 3) && row.raw == PHASES[next - 1] => continue,
            "rx" | "tx" | "backup" if next > 0 => {}
            _ => return Err(format!("unexpected event at line {}", index + 1)),
        }
        let phase = &mut windows[next - 1];
        let rx = row.kind == "rx";
        let partial = rx && std::mem::take(&mut first_rx) && next == 1;
        let msg: Value = match serde_json::from_str(&row.raw) {
            Ok(v) => v,
            Err(_) if partial => continue,
            Err(e) => return Err(format!("invalid UART line at {} us: {e}", row.us)),
        };
        if rx && msg["T"] == 1001 {
            let Some(StreamEvent::Telemetry {
                l_mps,
                r_mps,
                odl_cm,
                odr_cm,
                pan_deg: None,
                ..
            }) = parse_esp32_telemetry(&row.raw, row.us / 1000)
            else {
                return Err(format!("invalid module 0 report at {} us", row.us));
            };
            phase.samples.push(Sample {
                ms: row.us as f64 / 1000.,
                speed: [l_mps, r_mps],
                odo: [odl_cm, odr_cm],
            });
            continue;
        }
        let allowed = match next {
            1 | 4 => wheels(&msg, 0.) || matches!(msg["T"].as_i64(), Some(136 | 143)),
            2 | 3 => {
                wheels(&msg, 0.)
                    || wheels(&msg, 0.08)
                    || (next == 3 && msg["T"] == 143 && msg["cmd"] == 1 && msg["probe"].is_u64())
            }
            _ => false,
        };
        if !allowed || (row.kind == "backup" && !wheels(&msg, 0.)) {
            return Err(format!("unexpected UART message at {} us", row.us));
        }
        if rx {
            phase.echoes.push((row.us, msg));
        } else {
            phase.writes.push((row.us, msg));
        }
    }
    if !ended {
        return Err("incomplete watchdog recording".into());
    }
    Ok(windows)
}

fn timeout_echo(phase: &Phase, expected: u64) -> Result<(), String> {
    let timeouts = |row: &&(u64, Value)| row.1["T"] == 136;
    let tx: Vec<_> = phase.writes.iter().filter(timeouts).collect();
    let rx: Vec<_> = phase.echoes.iter().filter(timeouts).collect();
    if tx.len() != 1
        || rx.len() != 1
        || tx[0].1["cmd"] != expected
        || rx[0].1 != tx[0].1
        || rx[0].0 < tx[0].0
    {
        return Err(format!(
            "expected one echoed {expected} ms watchdog setting"
        ));
    }
    Ok(())
}

fn all_quiet(rows: &[Sample]) -> bool {
    let (Some(first), Some(last)) = (rows.first(), rows.last()) else {
        return false;
    };
    rows.len() >= QUIET_SAMPLES
        && last.ms - first.ms >= 150.
        && rows.iter().all(|s| s.quiet_at(first.odo))
}

fn trial(phase: &Phase, name: &'static str) -> Result<Trial, String> {
    let Some((start, drive)) = phase.writes.first() else {
        return Err(format!("{name} missing drive"));
    };
    let Some((stop, _)) = phase.writes.iter().find(|(_, msg)| wheels(msg, 0.)) else {
        return Err(format!("{name} missing stop boundary"));
    };
    if !wheels(drive, 0.08)
        || start >= stop
        || phase.writes[1..].iter().any(|(_, m)| wheels(m, 0.08))
    {
        return Err(format!("{name} expected exactly one pulse"));
    }
    let mut drive_echoes = phase.echoes.iter().filter(|(_, m)| m == drive);
    let drive_echoed = drive_echoes
        .next()
        .is_some_and(|(us, _)| us >= start && us < stop)
        && drive_echoes.next().is_none();
    if phase
        .echoes
        .iter()
        .any(|(us, m)| us < stop && wheels(m, 0.))
    {
        return Err(format!("{name} unaccounted stop echo"));
    }
    let probes: Vec<_> = phase.writes.iter().filter(|(_, m)| m["T"] == 143).collect();
    let mut matched = Vec::new();
    for (i, (us, msg)) in probes.iter().enumerate() {
        if msg["probe"] != i + 1 || us >= stop {
            return Err("out-of-order or late non-motion probe".into());
        }
        let mut replies = phase
            .echoes
            .iter()
            .filter(|(t, m)| t >= us && t < stop && m == msg);
        if let Some((reply_us, _)) = replies.next()
            && replies.next().is_none()
        {
            matched.push(*reply_us);
        }
    }
    // A burst after the experiment cannot substitute for continuous traffic.
    let traffic_ok = if name == "traffic" {
        probes.len() == 15
            && phase.echoes.iter().filter(|(_, m)| m["T"] == 143).count() == 15
            && matched.len() == 15
            && probes
                .iter()
                .enumerate()
                .all(|(i, (us, _))| (us - start).abs_diff((i as u64 + 1) * 50_000) <= 20_000)
    } else {
        probes.is_empty()
    };
    let t = *start as f64 / 1000.;
    let end = *stop as f64 / 1000.;
    let after_start = phase.samples.partition_point(|s| s.ms < t);
    let after_stop = phase.samples.partition_point(|s| s.ms < end);
    let pre = &phase.samples[..after_start];
    let window = &phase.samples[after_start..after_stop];
    let post = &phase.samples[after_stop..];
    let tail = quiet_tail(window);
    let moving = |s: &&Sample| s.speed != [0.; 2];
    let rel = |s: &Sample| ((s.ms - t) * 1000.).round() / 1000.;
    let first_motion_ms = window.iter().find(moving).map(rel);
    let last_motion_ms = window.iter().rfind(moving).map(rel);
    let quiet_from_ms = tail.first().map(rel);
    let probe_echoes_after_quiet = matched
        .iter()
        .filter(|&&us| {
            tail.first()
                .is_some_and(|sample| us as f64 / 1000. > sample.ms)
        })
        .count();
    let max_gap = phase
        .samples
        .windows(2)
        .map(|p| p[1].ms - p[0].ms)
        .fold(0., f64::max);
    let responded = (0..2).all(|i| {
        window
            .iter()
            .any(|s| s.speed[i] > 0. && s.ms > t && s.ms < t + TIMEOUT_MS as f64)
    });
    let settled = all_quiet(tail)
        && quiet_from_ms.is_some_and(|ms| ms >= TIMEOUT_MS as f64)
        && all_quiet(post)
        && tail[0].odo == post[0].odo;
    Ok(Trial {
        phase: name,
        first_motion_ms,
        last_motion_ms,
        quiet_from_ms,
        quiet_samples_before_stop: tail.len(),
        first_stop_write_ms: (stop - start) as f64 / 1000.,
        max_gap_ms: (max_gap * 1000.).round() / 1000.,
        matched_probes: matched.len(),
        probe_echoes_after_quiet,
        post_stop_samples: post.len(),
        passed: all_quiet(pre)
            && responded
            && drive_echoed
            && traffic_ok
            && settled
            && max_gap < MAX_GAP_MS,
    })
}

fn analyze(reader: impl BufRead) -> Result<Report, String> {
    let [setup, silence, traffic, recovery] = read_phases(reader)?;
    timeout_echo(&setup, TIMEOUT_MS)?;
    timeout_echo(&recovery, STOCK_MS)?;
    let trials = [trial(&silence, "silence")?, trial(&traffic, "traffic")?];
    let passed = trials.iter().all(|trial| trial.passed)
        && all_quiet(&setup.samples)
        && all_quiet(&recovery.samples);
    Ok(Report {
        requested_timeout_ms: TIMEOUT_MS,
        trials,
        echoed_restore_setting_ms: STOCK_MS,
        passed,
    })
}

pub fn run(args: &[String]) -> Result<bool, String> {
    let (file, json) = match args {
        [opt, path] if opt == "--recording" => (path, false),
        [opt, path, flag] if opt == "--recording" && flag == "--json" => (path, true),
        _ => return Err("Usage: mouse gym watchdog --recording FILE.ndjson [--json]".into()),
    };
    let report = analyze(BufReader::new(
        File::open(file).map_err(|e| format!("{file}: {e}"))?,
    ))?;
    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&report).map_err(|e| e.to_string())?
        );
    } else {
        println!(
            "Requested {} ms, restore echo {} ms. Times from the single drive write.",
            report.requested_timeout_ms, report.echoed_restore_setting_ms
        );
        for r in &report.trials {
            let rest = r
                .quiet_from_ms
                .map_or_else(|| "unobserved".into(), |ms| format!("{ms:.1} ms"));
            println!(
                "{:8}  steady from {rest}, {} quiet reports before first stop write at {:.1} ms",
                r.phase, r.quiet_samples_before_stop, r.first_stop_write_ms
            );
            if r.phase == "traffic" {
                println!(
                    "Probes    {}/15 matched, {} echoes after reported rest",
                    r.matched_probes, r.probe_echoes_after_quiet
                );
            }
        }
        let outcome = if report.passed {
            "passed"
        } else {
            "incomplete"
        };
        println!("Feedback check {outcome}. Physical stopping time remains unknown.");
    }
    Ok(report.passed)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn row(ms: u64, kind: &str, raw: &str) -> String {
        json!({"us":ms*1000,"kind":kind,"raw":raw}).to_string()
    }

    // Simulate 20 Hz reports, one wheel write, and a delayed coast to rest.
    // In the faulty case each probe refreshes the drive until the backup intervenes.
    fn fixture(refresh_on_traffic: bool) -> Vec<String> {
        let mut log = Vec::new();
        let mut odo = 0;
        for (index, name) in PHASES.iter().enumerate() {
            let t = index as u64 * 2000;
            log.push(row(t, "phase", name));
            let moving = matches!(index, 1 | 2);
            let mut expires = 600;
            for tick in 0..30 {
                let ms = tick * 50;
                let at = t + ms;
                let msg = if !moving && tick == 1 {
                    Some(json!({"T":136,"cmd":if index==0 {300}else{3000}}))
                } else if moving && tick == 6 {
                    Some(json!({"T":1,"L":0.08,"R":0.08}))
                } else if index == 2 && (7..=21).contains(&tick) {
                    if refresh_on_traffic {
                        expires = ms + 300;
                    }
                    Some(json!({"T":143,"cmd":1,"probe":tick-6}))
                } else if moving && tick == 22 {
                    expires = expires.min(ms);
                    Some(json!({"T":1,"L":0.0,"R":0.0}))
                } else {
                    None
                };
                if let Some(msg) = msg {
                    let cmd = msg.to_string();
                    log.push(row(at, if tick == 22 { "backup" } else { "tx" }, &cmd));
                    log.push(row(at + 7, "rx", &cmd));
                }
                let speed = if moving && ms >= 350 && ms < expires + 150 {
                    0.08
                } else {
                    0.
                };
                if speed > 0. && tick % 3 == 0 {
                    odo += 1;
                }
                let sample =
                    json!({"T":1001,"L":speed,"R":speed,"odl":odo,"odr":odo,"gz":-12,"v":1219});
                log.push(row(at + 20, "rx", &sample.to_string()));
            }
            if moving {
                log.push(row(t + 1500, "pass", name));
            }
        }
        log.push(row(8000, "end", "app resumed"));
        log
    }

    fn replay(log: &[String]) -> Result<Report, String> {
        analyze(log.join("\n").as_bytes())
    }

    #[test]
    fn measures_both_windows_relative_to_the_last_motion_command() {
        let r = replay(&fixture(false)).unwrap();
        assert!(r.passed);
        for t in &r.trials {
            assert_eq!(t.first_motion_ms, Some(70.));
            assert_eq!(t.last_motion_ms, Some(420.));
            assert_eq!(t.quiet_from_ms, Some(470.));
            assert_eq!(t.quiet_samples_before_stop, 7);
            assert_eq!(t.first_stop_write_ms, 800.);
        }
        assert_eq!(r.trials[0].matched_probes, 0);
        assert_eq!(r.trials[1].matched_probes, 15);
        assert_eq!(r.trials[1].probe_echoes_after_quiet, 6);
    }

    #[test]
    fn backup_stop_cannot_pass_for_a_watchdog_stop() {
        let r = replay(&fixture(true)).unwrap();
        assert!(r.trials[0].passed);
        assert!(!r.trials[1].passed);
        assert_eq!(r.trials[1].quiet_from_ms, None);
        assert!(!r.passed);
    }

    #[test]
    fn missing_echo_or_missing_reports_invalidate_evidence() {
        for missing in [vec![4357], vec![4720, 4770]] {
            let mut log = fixture(false);
            log.retain(|line| {
                let r: Row = serde_json::from_str(line).unwrap();
                !missing.contains(&(r.us / 1000))
            });
            assert!(!replay(&log).unwrap().passed);
        }
    }

    #[test]
    fn rejects_an_extra_drive_write_or_incomplete_recovery() {
        let mut log = fixture(false);
        let index = log
            .iter()
            .position(|line| line.contains("\"us\":2300000"))
            .unwrap();
        log.insert(index, log[index].clone());
        assert!(replay(&log).is_err());
        let mut log = fixture(false);
        log.pop();
        assert!(replay(&log).is_err());
        let mut log = fixture(false);
        log.retain(|line| !line.contains("\"us\":6057000"));
        assert!(replay(&log).is_err());
    }
}
