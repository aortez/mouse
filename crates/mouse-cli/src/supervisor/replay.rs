//! Read a single private bench directory. All event comparisons use the Pi
//! clock. The remote controller clock has no part in the measured intervals.
use super::network::{self, Network};
use std::path::Path;

use mouse_motion::{FEEDBACK_MS, MAX_DRIVE_MS, Request, WHEEL_MPS};
use serde::{Deserialize, Serialize};
use serde_json::Value;

// Margin for waking the poll loop and observing the local UART write. This
// affects the offline verdict only. Never extend authorization on the Pi.
const WRITE_MARGIN_MS: u64 = 15;

#[derive(Deserialize)]
struct Row {
    us: u64,
    kind: String,
    raw: Value,
}

#[derive(Serialize)]
struct Report {
    scenario: String,
    simulated_uart: bool,
    stop: String,
    forward_writes: usize,
    last_forward_to_zero_ms: Option<f64>,
    zero_minus_expiry_ms: Option<f64>,
    release_to_zero_ms: Option<f64>,
    network: Option<Network>,
    rover_shifted: Option<bool>,
    first_zero_speed_ms: Option<f64>,
    nonzero_reports_after_first_zero: usize,
    first_backup_after_zero_ms: f64,
    quiet_after_zero_ms: Option<f64>,
    quiet_reports: usize,
    max_feedback_gap_ms: f64,
    peak_abs_gz: u16,
    gyro_outliers_after_stop_ms: Vec<f64>,
    stop_verified: bool,
    passed: bool,
}

pub(super) fn ms(us: u64) -> f64 {
    us as f64 / 1000.
}

pub(super) fn read<T: for<'de> Deserialize<'de>>(s: &str) -> Result<T, String> {
    serde_json::from_str(s).map_err(|e| e.to_string())
}

pub(super) fn load(dir: &Path, name: &str) -> Result<String, String> {
    let path = dir.join(name);
    std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))
}

fn rows(text: &str) -> Result<Vec<Row>, String> {
    let rows: Vec<Row> = text.lines().map(read).collect::<Result<_, _>>()?;
    if rows.is_empty() || !rows.is_sorted_by_key(|r| r.us) {
        return Err("expected nonempty time-ordered records".into());
    }
    Ok(rows)
}

fn serial(row: &Row) -> Result<Value, String> {
    read(row.raw.as_str().ok_or("missing UART line")?)
}

fn wheel(cmd: &Value, speed: f64) -> bool {
    cmd["T"] == 1
        && ["L", "R"].iter().all(|k| cmd[*k].as_f64() == Some(speed))
        && cmd.as_object().is_some_and(|v| v.len() == 3)
}

#[derive(Default)]
struct Capture {
    name: String,
    begin: u64,
    post: u64,
    restore: u64,
    end: Value,
    frames: Vec<(u64, mouse_motion::Feedback)>,
    forwards: Vec<u64>,
    zero: u64,
    backup: [u64; 2],
    trace: String,
    actions: Vec<(u64, Value)>,
}

fn capture(events: &[Row], backup: &[Row]) -> Result<Capture, String> {
    let mut c = Capture::default();
    let mut phase = 0;
    let mut first_rx = true;
    let mut settings = Vec::new();
    for e in events {
        match (phase, e.kind.as_str()) {
            (0, "phase") if e.raw == "preflight" => phase = 1,
            (1, "phase")
                if matches!(e.raw.as_str(), Some("release" | "death" | "wifi" | "stale")) =>
            {
                phase = 2;
                c.begin = e.us;
                c.name = e.raw.as_str().unwrap().to_owned();
            }
            (2, "phase") if e.raw == "post" => {
                phase = 3;
                c.post = e.us;
            }
            (3, "phase") if e.raw == "restore" => {
                phase = 4;
                c.restore = e.us;
            }
            (4, "recovery") => phase = 5,
            (5, "end") if e.raw["backup"] == 0 => {
                c.end = e.raw.clone();
                phase = 6;
            }
            (2, "worker_pid" | "worker_exit" | "stop") => {}
            (2, "worker") => c.actions.push((e.us, e.raw.clone())),
            (2, "worker_trace") if c.trace.is_empty() => {
                c.trace = e.raw.as_str().ok_or("missing worker trace")?.to_owned();
            }
            (1..=4, "tx" | "rx") => {
                let rx = e.kind == "rx";
                let partial = rx && std::mem::take(&mut first_rx) && phase == 1;
                let v = match serial(e) {
                    Ok(v) => v,
                    Err(_) if partial => continue,
                    Err(s) => return Err(s),
                };
                if rx && v["T"] == 1001 {
                    c.frames
                        .push((e.us, read(e.raw.as_str().ok_or("invalid feedback")?)?));
                } else if !rx && wheel(&v, 0.) {
                    if phase == 2 {
                        if c.zero != 0 {
                            return Err("extra primary stop".into());
                        }
                        c.zero = e.us;
                    }
                } else if !rx && phase == 2 && c.zero == 0 && wheel(&v, WHEEL_MPS) {
                    c.forwards.push(e.us);
                } else if matches!(phase, 1 | 4) && v["T"] == 136 {
                    settings.push((phase, rx, v["cmd"].as_u64().ok_or("invalid timeout")?));
                } else if !(matches!(phase, 1 | 4)
                    && v["T"] == 143
                    && matches!(v["cmd"].as_u64(), Some(0 | 1)))
                {
                    return Err(format!("unexpected UART data at {} us", e.us));
                }
            }
            _ => return Err(format!("unexpected {} at {} us", e.kind, e.us)),
        }
    }
    if phase != 6
        || c.zero == 0
        || c.trace.is_empty()
        || settings
            != [
                (1, false, 300),
                (1, true, 300),
                (4, false, 3000),
                (4, true, 3000),
            ]
    {
        return Err("incomplete trial or missing watchdog exchange".into());
    }
    if backup.len() != 2 {
        return Err("expected two backup stops".into());
    }
    for b in backup {
        if b.kind != "backup" || !wheel(&serial(b)?, 0.) || b.us <= c.zero || b.us >= c.restore {
            return Err("backup stop out of sequence".into());
        }
    }
    c.backup = [backup[0].us, backup[1].us];
    Ok(c)
}

#[derive(Deserialize)]
struct Event {
    us: u64,
    request: Option<Request>,
    decision: Option<mouse_motion::Decision>,
    delivered: Option<bool>,
}

#[derive(Default)]
struct Evidence {
    release: Option<u64>,
    stop_us: Option<u64>,
    foreign_hold: Option<Request>,
    expiry: Option<u64>,
    reason: Option<mouse_motion::Stop>,
}

// Re-run the supervisor on the recorded prompts, replies and Pi arrival
// times. A trace can claim success only if its grants match the UART writes.
fn replay(c: &Capture) -> Result<Evidence, String> {
    use mouse_motion::{Decision, Input, Prompt, Stop, Supervisor};
    let events: Vec<Event> = c.trace.lines().map(read).collect::<Result<_, _>>()?;
    let Some(Decision::Prompt {
        prompt: Prompt::Arm { ticket },
    }) = events.first().and_then(|e| e.decision)
    else {
        return Err("missing arm prompt".into());
    };
    if !events.is_sorted_by_key(|e| e.us) || events.iter().any(|e| e.us < c.begin || e.us > c.post)
    {
        return Err("worker time outside trial".into());
    }
    let mut gate = Supervisor::new(ticket.session, c.begin / 1000);
    let mut samples = c.frames.iter().filter(|(t, _)| *t >= c.begin).peekable();
    let mut evidence = Evidence::default();
    let mut pending = None;
    let mut count = 0;
    let mut hold_offered = false;
    for event in events {
        if evidence.reason.is_some() {
            return Err("event after stop".into());
        }
        while let Some(&&(t, f)) = samples.peek() {
            if t > event.us {
                break;
            }
            samples.next();
            if let Some(decision) = gate.step(t / 1000, Input::Feedback(f)) {
                if pending.is_some() {
                    return Err("unrecorded decision".into());
                }
                pending = Some(decision);
            }
        }
        let now = event.us / 1000;
        match (event.request, event.decision) {
            (Some(r), None) if pending.is_none() => {
                if r == Request::Release {
                    evidence.release = Some(event.us);
                }
                if let Request::Hold { ticket: t } = r
                    && hold_offered
                    && t.session != ticket.session
                {
                    evidence.foreign_hold = Some(r);
                }
                hold_offered = false;
                pending = gate.step(now, Input::Request(r));
            }
            (None, Some(d @ Decision::Prompt { prompt })) if pending.is_none() => {
                if gate.step(now, Input::Tick) != Some(d) {
                    return Err("recorded prompt disagrees with supervisor".into());
                }
                hold_offered = matches!(prompt, Prompt::Hold { .. });
            }
            (
                None,
                Some(
                    d @ Decision::Forward {
                        issued_ms,
                        expires_ms,
                    },
                ),
            ) if pending.take() == Some(d) => {
                let &t = c.forwards.get(count).ok_or("missing write for grant")?;
                let (at, action) = c.actions.get(count).ok_or("missing actuator grant")?;
                if *at > t
                    || *at < event.us
                    || *action != serde_json::json!(d)
                    || t / 1000 < issued_ms
                    || t / 1000 - issued_ms >= WRITE_MARGIN_MS
                    || t / 1000 >= expires_ms
                    || evidence.expiry.is_some_and(|end| t / 1000 >= end)
                {
                    return Err("late or mismatched grant".into());
                }
                evidence.expiry = Some(expires_ms);
                count += 1;
            }
            (None, Some(d @ Decision::Stop { reason })) => {
                let input = match reason {
                    Stop::LinkDown | Stop::Disconnected => Input::Fault(reason),
                    _ => Input::Tick,
                };
                let actual = pending.take().or_else(|| gate.step(now, input));
                if actual != Some(d) || event.delivered != Some(true) {
                    return Err("stop decision mismatch".into());
                }
                evidence.reason = Some(reason);
                evidence.stop_us = Some(event.us);
            }
            _ => return Err("inconsistent worker trace".into()),
        }
    }
    if count != c.forwards.len() || evidence.reason.is_none() {
        return Err("wheel writes or stop unaccounted for".into());
    }
    if c.forwards.iter().any(|&t| t >= c.zero) {
        return Err("forward write not before primary stop".into());
    }
    if let Some(release_us) = evidence.release
        && c.forwards.iter().any(|&t| t > release_us)
    {
        return Err("forward write after release".into());
    }
    if let Some(stop_us) = evidence.stop_us
        && c.forwards.iter().any(|&t| t > stop_us)
    {
        return Err("forward write after stop decision".into());
    }
    Ok(evidence)
}

fn check_scenario(
    dir: &Path,
    c: &Capture,
    e: &Evidence,
    network: Option<&Network>,
) -> Result<bool, String> {
    use mouse_motion::Stop;
    let status: Value = read(&load(dir, "process.json")?)?;
    let ok = match c.name.as_str() {
        "release" => {
            status["controller"] == 0
                && e.reason == Some(Stop::Released)
                && e.release.is_some_and(|t| t <= c.zero)
        }
        "death" => status["controller"] == -9 && e.reason == Some(Stop::Disconnected),
        "wifi" => match network.map(|n| n.source) {
            Some("silent_client") => e.reason == Some(Stop::LeaseExpired),
            Some("supplicant" | "carrier") => {
                status["transport"] == 255
                    && matches!(
                        e.reason,
                        Some(Stop::LinkDown | Stop::LeaseExpired | Stop::Disconnected)
                    )
            }
            _ => false,
        },
        "stale" => {
            let log = load(&dir.join("../wifi"), "client.ndjson")?;
            let mut old = None;
            for row in log.lines() {
                let v: Value = read(row)?;
                if v["kind"] == "reply" && v["event"]["op"] == "hold" {
                    old = Some(
                        serde_json::from_value(v["event"].clone()).map_err(|e| e.to_string())?,
                    );
                }
            }
            status["controller"] == 0
                && e.reason == Some(Stop::UnexpectedReply)
                && old.is_some()
                && e.foreign_hold == old
        }
        _ => false,
    };
    Ok(ok)
}

fn read_capture(dir: &Path) -> Result<Capture, String> {
    capture(
        &rows(&load(dir, "events.ndjson")?)?,
        &rows(&load(dir, "backup.ndjson")?)?,
    )
}

fn analyze(dir: &Path, c: &Capture) -> Result<Report, String> {
    let simulated_uart = c.end["app"].as_u64().ok_or("missing app status")? == 0;
    let evidence = replay(c)?;
    let stop = c.end["stop"]
        .as_str()
        .ok_or("missing stop reason")?
        .to_string();
    let reason = serde_json::json!(evidence.reason);
    let consistent = if stop == "guard_deadline" {
        c.actions.len() == c.forwards.len()
            && evidence.reason == Some(mouse_motion::Stop::LeaseExpired)
    } else {
        c.actions.len() == c.forwards.len() + 1
            && c.actions.last().is_some_and(|(t, v)| {
                *t <= c.zero && v["action"] == "stop" && v["reason"] == reason
            })
            && reason == stop
    };
    let network = if c.name == "wifi" {
        Some(network::analyze(
            dir,
            *c.forwards.last().ok_or("missing forward write")?,
            c.zero,
        )?)
    } else {
        None
    };
    let scenario_ok = check_scenario(dir, c, &evidence, network.as_ref())?;
    let rover_shifted = if dir
        .join("observation.json")
        .try_exists()
        .map_err(|e| e.to_string())?
    {
        let observation: Value = read(&load(dir, "observation.json")?)?;
        Some(
            observation["rover_shifted"]
                .as_bool()
                .ok_or("invalid operator observation")?,
        )
    } else {
        None
    };
    let initial = c.frames.first().ok_or("no wheel reports")?.1.odometers_cm;
    let tail = c.frames.last().ok_or("no wheel reports")?.1.odometers_cm;
    let first = c.forwards.first().copied().unwrap_or(c.zero);
    let is_quiet =
        |f: &mouse_motion::Feedback, odo| f.speeds_mps == [0., 0.] && f.odometers_cm == odo;
    let quiet: Vec<_> = c
        .frames
        .iter()
        .rev()
        .take_while(|(t, f)| *t >= c.zero && is_quiet(f, tail))
        .collect();
    let pre: Vec<_> = c.frames.iter().take_while(|(t, _)| *t < first).collect();
    let after = c.frames.iter().filter(|(t, _)| *t >= c.restore).count();
    let max_gap = c
        .frames
        .windows(2)
        .map(|w| w[1].0 - w[0].0)
        .max()
        .unwrap_or_default();
    let gyro: Vec<_> = c
        .frames
        .iter()
        .filter(|(t, f)| *t > c.zero && f.axes[5].unsigned_abs() >= 180)
        .map(|(t, _)| ms(t - c.zero))
        .collect();
    let peak = c
        .frames
        .iter()
        .map(|(_, f)| f.axes[5].unsigned_abs())
        .max()
        .unwrap_or_default();
    let motion = if c.name == "stale" {
        c.forwards.is_empty() && c.frames.iter().all(|(_, f)| is_quiet(f, initial))
    } else {
        (2..=7).contains(&c.forwards.len())
            && c.zero - first < (MAX_DRIVE_MS + WRITE_MARGIN_MS) * 1000
            && evidence
                .expiry
                .is_some_and(|end| c.zero / 1000 < end.saturating_add(WRITE_MARGIN_MS))
            && c.forwards
                .windows(2)
                .all(|w| (45_000..125_000).contains(&(w[1] - w[0])))
            && [0, 1].iter().all(|&i| {
                c.frames
                    .iter()
                    .any(|(t, f)| *t > first && f.speeds_mps[i] > 0.)
            })
    };
    let stop_verified = scenario_ok
        && consistent
        && motion
        && max_gap < FEEDBACK_MS * 1000
        && pre.len() >= 21
        && pre.iter().all(|(_, f)| is_quiet(f, initial))
        && after >= 7
        && quiet.len() >= after + 2
        && quiet.len() >= 10;
    let first_zero = c
        .frames
        .iter()
        .find(|(t, f)| *t > c.zero && f.speeds_mps == [0.; 2])
        .map(|(t, _)| *t);
    let nonzero_reports_after_first_zero = c
        .frames
        .iter()
        .filter(|(t, f)| first_zero.is_some_and(|z| *t > z) && f.speeds_mps != [0.; 2])
        .count();
    let passed = stop_verified
        && c.end["result"] == true
        && peak < 180
        && rover_shifted != Some(true)
        && network.as_ref().is_none_or(|n| n.monitor_passed);
    Ok(Report {
        scenario: c.name.clone(),
        simulated_uart,
        stop,
        forward_writes: c.forwards.len(),
        last_forward_to_zero_ms: c.forwards.last().map(|t| ms(c.zero - t)),
        zero_minus_expiry_ms: evidence
            .expiry
            .map(|t| (i128::from(c.zero) - i128::from(t) * 1000) as f64 / 1000.),
        release_to_zero_ms: evidence
            .release
            .filter(|t| *t <= c.zero)
            .map(|t| ms(c.zero - t)),
        network,
        rover_shifted,
        first_zero_speed_ms: first_zero
            .filter(|_| !c.forwards.is_empty())
            .map(|z| ms(z - c.zero)),
        nonzero_reports_after_first_zero,
        first_backup_after_zero_ms: ms(c.backup[0] - c.zero),
        quiet_after_zero_ms: quiet
            .last()
            .filter(|_| !c.forwards.is_empty())
            .map(|(t, _)| ms(t - c.zero)),
        quiet_reports: quiet.len(),
        max_feedback_gap_ms: ms(max_gap),
        peak_abs_gz: peak,
        gyro_outliers_after_stop_ms: gyro,
        stop_verified,
        passed,
    })
}

pub(super) fn run(path: &str, json: bool) -> Result<bool, String> {
    let dir = Path::new(path);
    let report = analyze(dir, &read_capture(dir)?)?;
    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&report).map_err(|e| e.to_string())?
        );
    } else {
        let source = if report.simulated_uart {
            "simulated UART"
        } else {
            "bench UART"
        };
        let result = if report.passed { "passed" } else { "flagged" };
        println!(
            "{} ({source})   {}   {} forward writes   {result}",
            report.scenario, report.stop, report.forward_writes
        );
        if let Some(t) = report.last_forward_to_zero_ms {
            println!("Last forward write to first zero   {t:.3} ms");
        }
        if let Some(t) = report.release_to_zero_ms {
            println!("Pi release receipt to first zero   {t:.3} ms");
        }
        if let Some(n) = report.network {
            if let Some(t) = n.disconnect_to_zero_ms {
                println!(
                    "Observed Wi-Fi loss to first zero   {t:+.3} ms ({})",
                    n.source
                );
            }
            if !n.monitor_passed {
                println!("Carrier check failed. Wi-Fi disassociation verified separately.");
            }
        }
        if report.rover_shifted == Some(true) {
            println!("Operator observed the rover shift. Bench setup failed.");
        }
        if let Some(t) = report.first_zero_speed_ms {
            println!(
                "First zero-speed report at {t:.3} ms, {} later nonzero reports",
                report.nonzero_reports_after_first_zero
            );
        }
        if let Some(t) = report.quiet_after_zero_ms {
            println!(
                "Sustained quiet feedback from {t:.3} ms after zero ({} reports)",
                report.quiet_reports
            );
        }
        println!(
            "Stop command and quiet tail verified   {}    Peak absolute gyro Z   {}",
            report.stop_verified, report.peak_abs_gz
        );
    }
    Ok(report.passed)
}

/// Limit the offline viewer to measured rows around the primary stop.
/// No paths, session tickets, raw logs or operator prose enter the page.
pub(super) fn html<'a>(paths: impl Iterator<Item = &'a String>) -> Result<bool, String> {
    let mut trials = Vec::new();
    let mut passed = true;
    for path in paths {
        let dir = Path::new(path);
        let c = read_capture(dir)?;
        let report = analyze(dir, &c)?;
        passed &= report.passed;
        let relative = |t: u64| (i128::from(t) - i128::from(c.zero)) as f64 / 1000.;
        let samples: Vec<_> = c
            .frames
            .iter()
            .filter_map(|(t, f)| {
                let at = relative(*t);
                (-400.0..=800.0).contains(&at).then_some((
                    at,
                    f.speeds_mps,
                    f.odometers_cm,
                    f.axes[5],
                ))
            })
            .collect();
        if samples.is_empty() {
            return Err("no feedback around stop".into());
        }
        trials.push(serde_json::json!({
            "summary":report,
            "samples":samples,
            "forward":c.forwards.into_iter().map(relative).collect::<Vec<_>>(),
            "backup":c.backup.map(relative),
        }));
    }
    let data = serde_json::to_string(&trials)
        .map_err(|e| e.to_string())?
        .replace('<', "\\u003c");
    println!(
        "{}",
        include_str!("timeline.html").replace("/* TRIALS */", &data)
    );
    Ok(passed)
}
