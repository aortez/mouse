//! Synthetic recordings for the CLI. No sockets or hardware are involved.
use serde_json::{Value, json};
use std::fs;
use std::path::PathBuf;
use std::process::Command;
use std::time::{SystemTime, UNIX_EPOCH};

struct Recording {
    dir: PathBuf,
    events: Vec<Value>,
    backups: Vec<Value>,
}

impl Drop for Recording {
    fn drop(&mut self) {
        fs::remove_dir_all(&self.dir).unwrap();
    }
}

fn event(ms: u64, kind: &str, raw: impl Into<Value>) -> Value {
    json!({"us":ms*1000, "kind":kind, "raw":raw.into()})
}

fn lines(rows: &[Value]) -> String {
    rows.iter()
        .map(Value::to_string)
        .collect::<Vec<_>>()
        .join("\n")
}

fn forward() -> String {
    json!({"T":1,"L":0.08,"R":0.08}).to_string()
}

fn stop() -> String {
    json!({"T":1,"L":0.0,"R":0.0}).to_string()
}

fn frame(t: u64, gz: i16) -> Value {
    let speed = if (1450..1600).contains(&t) { 0.06 } else { 0. };
    let odo = if t < 1500 { 0 } else { 1 };
    event(
        t,
        "rx",
        json!({"T":1001,"L":speed,"R":speed,"v":1215,"odl":odo,"odr":odo,
        "ax":t,"ay":4,"az":8710,"gx":-20,"gy":5,"gz":gz,"mx":-582,"my":-227,"mz":1208})
        .to_string(),
    )
}

// Departure at 1410 ms. The controller releases at 1520 ms. A motor reading
// stays positive for one more sample. Both backup writes follow the guard.
fn recording() -> Recording {
    let nonce = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    let dir = std::env::temp_dir().join(format!("mouse-test-{}-{nonce}", std::process::id()));
    fs::create_dir(&dir).unwrap();
    fs::write(
        dir.join("process.json"),
        r#"{"controller":0,"transport":0}"#,
    )
    .unwrap();
    let mut events = vec![
        event(0, "phase", "preflight"),
        event(1040, "phase", "release"),
        event(1522, "tx", stop()),
        event(1525, "phase", "post"),
        event(2000, "phase", "restore"),
        event(2551, "recovery", "echo off"),
        event(
            2552,
            "end",
            json!({"result":true,"backup":0,"app":0,"stop":"released"}),
        ),
    ];
    for (t, timeout) in [(950, 300), (2070, 3000)] {
        let line = json!({"T":136,"cmd":timeout}).to_string();
        events.push(event(t, "tx", line.clone()));
        events.push(event(t + 1, "rx", line));
    }
    for t in (0..=2550).step_by(50) {
        events.push(frame(t, -11));
    }
    let mut trace = vec![];
    for (turn, ms) in [1400, 1405, 1460, 1515].into_iter().enumerate() {
        let ticket = json!({"session":78,"turn":turn,"issued_ms":ms});
        let op = if turn == 0 { "arm" } else { "hold" };
        trace.push(json!({"us":ms*1000,"decision":{"action":"prompt","prompt":{"prompt":op,"ticket":ticket}}}));
        let request = if turn == 3 {
            json!({"op":"release"})
        } else {
            json!({"op":op,"ticket":ticket})
        };
        trace.push(json!({"us":(ms+5)*1000,"request":request}));
        if matches!(turn, 1 | 2) {
            let grant = json!({"action":"forward","issued_ms":ms+5,"expires_ms":ms+125});
            trace.push(json!({"us":(ms+5)*1000,"decision":grant}));
            events.push(event(ms + 5, "worker", grant));
            events.push(event(ms + 6, "tx", forward()));
        }
    }
    let end = json!({"action":"stop","reason":"released"});
    trace.push(json!({"us":1520000,"decision":end,"delivered":true}));
    events.push(event(1521, "worker", end));
    events.push(event(1524, "worker_trace", lines(&trace)));
    events.sort_by_key(|e| e["us"].as_u64());
    Recording {
        dir,
        events,
        backups: vec![event(1592, "backup", stop()), event(1662, "backup", stop())],
    }
}

impl Recording {
    fn save(&self) {
        fs::write(self.dir.join("events.ndjson"), lines(&self.events)).unwrap();
        fs::write(self.dir.join("backup.ndjson"), lines(&self.backups)).unwrap();
    }
    fn replay(&self, expected: i32) -> Value {
        self.save();
        let output = Command::new(env!("CARGO_BIN_EXE_mouse"))
            .args(["gym", "supervisor", "--recording"])
            .arg(&self.dir)
            .arg("--json")
            .output()
            .unwrap();
        assert_eq!(
            output.status.code(),
            Some(expected),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        if expected == 2 {
            return Value::Null;
        }
        serde_json::from_slice(&output.stdout).unwrap()
    }
}

#[test]
fn stop_verification_and_post_stop_health_are_separate() {
    let mut trial = recording();
    let report = trial.replay(0);
    assert_eq!(report["release_to_zero_ms"], 2.);
    assert_eq!(report["quiet_after_zero_ms"], 78.);
    assert_eq!(report["first_backup_after_zero_ms"], 70.);
    assert_eq!(report["forward_writes"], 2);
    assert_eq!(report["stop_verified"], true);
    let spike = trial
        .events
        .iter_mut()
        .find(|e| e["us"] == 1750000)
        .unwrap();
    *spike = frame(1750, 216);
    let flagged = trial.replay(1);
    assert_eq!(flagged["stop_verified"], true);
    assert_eq!(flagged["passed"], false);
    assert_eq!(flagged["gyro_outliers_after_stop_ms"], json!([228.]));
}

#[test]
fn early_intervention_and_writes_after_release_cannot_pass() {
    let mut trial = recording();
    trial.backups[0]["us"] = json!(1519000);
    trial.replay(2);
    trial.backups[0]["us"] = json!(1592000);
    let i = trial
        .events
        .iter()
        .position(|e| e["us"] == 1522000)
        .unwrap();
    trial.events.insert(i + 1, event(1523, "tx", forward()));
    trial.replay(2);
    trial.events.remove(i + 1);
    trial.events.remove(i);
    trial.replay(2);
}

#[test]
fn forward_uart_write_after_release_before_zero_cannot_pass() {
    // Reproduces a grant issued at 1515 ms whose UART forward write lands at 1528 ms —
    // 8 ms after the Pi already processed Release and emitted Stop at 1520 ms, but still
    // within WRITE_MARGIN_MS (15 ms) of issued_ms and before the primary zero write at 1529 ms.
    let mut trial = recording();
    trial.events.retain(|e| {
        !(e["kind"] == "worker_trace"
            || e["kind"] == "worker"
            || (e["kind"] == "tx" && e["raw"] == forward())
            || (e["kind"] == "tx" && e["raw"] == stop())
            || (e["kind"] == "phase" && e["raw"] == "post"))
    });
    let mut trace = Vec::new();
    for (turn, ms, req_ms) in [
        (0, 1400_u64, 1405_u64),
        (1, 1405, 1410),
        (2, 1510, 1515),
        (3, 1517, 1520),
    ] {
        let ticket = json!({"session":78,"turn":turn,"issued_ms":ms});
        let op = if turn == 0 { "arm" } else { "hold" };
        trace.push(json!({"us":ms*1000,"decision":{"action":"prompt","prompt":{"prompt":op,"ticket":ticket}}}));
        let request = if turn == 3 {
            json!({"op":"release"})
        } else {
            json!({"op":op,"ticket":ticket})
        };
        trace.push(json!({"us":req_ms*1000,"request":request}));
        if matches!(turn, 1 | 2) {
            let grant = json!({"action":"forward","issued_ms":req_ms,"expires_ms":req_ms+120});
            trace.push(json!({"us":req_ms*1000,"decision":grant}));
            trial.events.push(event(req_ms, "worker", grant));
            // Turn 1 writes promptly at 1411 ms; turn 2 writes late at 1528 ms (+8 ms after Release!).
            let write_ms = if turn == 1 { 1411 } else { 1528 };
            trial.events.push(event(write_ms, "tx", forward()));
        }
    }
    let end = json!({"action":"stop","reason":"released"});
    trace.push(json!({"us":1520000,"decision":end,"delivered":true}));
    trial.events.push(event(1521, "worker", end));
    trial.events.push(event(1529, "tx", stop()));
    trial
        .events
        .push(event(1530, "worker_trace", lines(&trace)));
    trial.events.push(event(1531, "phase", "post"));
    trial.events.sort_by_key(|e| e["us"].as_u64());
    trial.replay(2);
}

#[test]
fn missing_feedback_and_altered_tickets_cannot_pass() {
    let mut trial = recording();
    trial
        .events
        .retain(|e| e["kind"] != "rx" || !(1700000..1850000).contains(&e["us"].as_u64().unwrap()));
    assert_eq!(trial.replay(1)["stop_verified"], false);
    let mut trial = recording();
    let trace = trial
        .events
        .iter_mut()
        .find(|e| e["kind"] == "worker_trace")
        .unwrap();
    let mut rows: Vec<Value> = trace["raw"]
        .as_str()
        .unwrap()
        .lines()
        .map(|s| serde_json::from_str(s).unwrap())
        .collect();
    rows[3]["request"]["ticket"]["session"] = json!(77);
    trace["raw"] = lines(&rows).into();
    trial.replay(2);
}

#[test]
fn an_operator_observation_outweighs_the_logger_verdict() {
    let trial = recording();
    fs::write(
        trial.dir.join("observation.json"),
        r#"{"source":"operator","rover_shifted":true}"#,
    )
    .unwrap();
    let report = trial.replay(1);
    assert_eq!(report["rover_shifted"], true);
    assert_eq!(report["stop_verified"], true);
    assert_eq!(report["passed"], false);
}

#[test]
fn a_nonzero_sample_after_four_quiet_reports_restarts_the_quiet_interval() {
    let mut trial = recording();
    let late = trial
        .events
        .iter_mut()
        .find(|e| e["us"] == 1800000)
        .unwrap();
    let mut sample: Value = serde_json::from_str(late["raw"].as_str().unwrap()).unwrap();
    sample["R"] = json!(0.06);
    late["raw"] = sample.to_string().into();
    let report = trial.replay(0);
    assert_eq!(report["first_zero_speed_ms"], 78.);
    assert_eq!(report["nonzero_reports_after_first_zero"], 1);
    assert_eq!(report["quiet_after_zero_ms"], 328.);
}

#[test]
fn a_delayed_stop_write_cannot_pass_on_quiet_feedback_alone() {
    let mut trial = recording();
    for row in &mut trial.events {
        match row["us"].as_u64().unwrap() {
            1522000 => row["us"] = json!(1610000),
            1524000 => row["us"] = json!(1611000),
            1525000 => row["us"] = json!(1612000),
            _ => {}
        }
    }
    trial.backups[0]["us"] = json!(1620000);
    trial.events.sort_by_key(|e| e["us"].as_u64());
    let report = trial.replay(1);
    assert_eq!(report["zero_minus_expiry_ms"], 25.);
    assert_eq!(report["stop_verified"], false);
}

#[test]
fn html_review_keeps_flagged_trials_and_excludes_private_fields() {
    let trial = recording();
    trial.save();
    fs::write(
        trial.dir.join("observation.json"),
        r#"{"rover_shifted":true,"description":"private note"}"#,
    )
    .unwrap();
    let output = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args(["gym", "supervisor", "--recording"])
        .arg(&trial.dir)
        .arg("--recording")
        .arg(&trial.dir)
        .arg("--html")
        .output()
        .unwrap();
    assert_eq!(
        output.status.code(),
        Some(1),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let html = String::from_utf8(output.stdout).unwrap();
    assert!(html.starts_with("<!doctype html>"));
    assert_eq!(html.matches("\"forward_writes\":2").count(), 2);
    for private in [
        "private note",
        "\"ticket\"",
        "\"session\"",
        "/* TRIALS */",
        trial.dir.to_str().unwrap(),
    ] {
        assert!(!html.contains(private));
    }
}
