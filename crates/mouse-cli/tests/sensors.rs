use serde_json::{Value, json};
use std::{
    fs,
    path::PathBuf,
    process::{Command, Output},
};

struct Fixture(PathBuf);
impl Fixture {
    fn new(name: &str) -> Self {
        let dir = std::env::temp_dir().join(format!("mouse-sensors-{}-{name}", std::process::id()));
        fs::create_dir(&dir).unwrap();
        Self(dir)
    }
    fn write(&self, name: &str, data: impl AsRef<[u8]>) -> String {
        let path = self.0.join(name);
        fs::write(&path, data).unwrap();
        path.to_str().unwrap().to_owned()
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn run(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_mouse"))
        .arg("gym")
        .args(args)
        .output()
        .unwrap()
}
fn output(args: &[&str]) -> String {
    let cmd = run(args);
    assert!(
        cmd.status.success(),
        "{}",
        String::from_utf8_lossy(&cmd.stderr)
    );
    String::from_utf8(cmd.stdout).unwrap()
}
fn rows(args: &[&str]) -> Vec<Value> {
    output(args)
        .lines()
        .map(|r| serde_json::from_str(r).unwrap())
        .collect()
}

#[test]
fn demo_round_trips_every_processed_row_and_preserves_native_laser_angles() {
    let dir = Fixture::new("demo");
    let stream = output(&["sensors", "--record"]);
    let file = dir.write("events.ndjson", &stream);
    assert_eq!(stream, output(&["sensors", "--replay", &file, "--record"]));
    let direct = output(&["sensors", "--ndjson"]);
    assert_eq!(direct, output(&["sensors", "--replay", &file, "--ndjson"]));
    let data = rows(&["sensors", "--replay", &file, "--ndjson"]);
    let depth: Vec<_> = data
        .iter()
        .filter(|r| r["type"] == "mouse.depth8.v1")
        .collect();
    assert_eq!(depth.len(), 4);
    assert_eq!(depth[1]["stamp"]["captured_ms"], 125);
    assert_eq!(depth[1]["imu"]["last_ms"], 100);
    assert_eq!(depth[1]["imu"]["gyro_z_cw_dps"], 0.);
    assert_eq!(depth[2]["missing_before"], 1);
    assert_eq!(depth[2]["map_revision"], 4);
    assert!(
        depth[0]["xyz_mm"][5][3][2]
            .as_f64()
            .is_some_and(|z| z > 0. && z < 70.)
    );
    let laser = rows(&["brain", "--replay", &file, "--ndjson"]);
    assert_eq!(laser.len(), 6);
    assert!(
        laser
            .iter()
            .all(|v| v["samples"] == 501 && v["features"].as_array().unwrap().len() == 111)
    );

    let invalid = dir.write(
        "bad-scan.ndjson",
        stream
            .lines()
            .map(|l| {
                if l.contains("mouse.lidar.v1") {
                    l.replace("\"valid\":true", "\"valid\":false")
                } else {
                    l.to_string()
                }
            })
            .collect::<Vec<_>>()
            .join("\n"),
    );
    let laser = rows(&["brain", "--replay", &invalid, "--ndjson"]);
    assert_eq!(laser.len(), 6);
    assert!(laser.iter().all(|v| v["integrated"] == false
        && v["status"] == "invalid"
        && v["nav_output"].is_null()
        && v["map_revision"] == 0));
}

#[test]
fn quiet_intervals_survive_recording_without_repeating_the_last_observation() {
    let dir = Fixture::new("clock");
    let original = output(&["sensors", "--record"]);
    let mut timed = String::new();
    let mut inserted = false;
    for line in original.lines() {
        timed.push_str(line);
        timed.push('\n');
        if !inserted && line.contains("mouse.lidar.v1") {
            timed.push_str("{\"type\":\"advance\",\"decision_ms\":30}\n");
            inserted = true;
        }
    }
    assert!(inserted);
    timed.push_str("{\"type\":\"advance\",\"decision_ms\":1010}\n");
    let file = dir.write("clock.ndjson", &timed);
    let base = dir.write("demo.ndjson", original);
    assert_eq!(output(&["sensors", "--replay", &file, "--record"]), timed);
    for command in ["sensors", "brain"] {
        assert_eq!(
            output(&[command, "--replay", &file, "--ndjson"]),
            output(&[command, "--replay", &base, "--ndjson"])
        );
    }
}

fn laser() -> Value {
    let mut frame = [0u8; 47];
    frame[0..2].copy_from_slice(&[0x54, 0x2c]);
    for s in frame[6..42].as_chunks_mut::<3>().0 {
        *s = [0x90, 1, 200];
    }
    frame[42..44].copy_from_slice(&917u16.to_le_bytes());
    frame[46] = mouse_sim::ld19::crc8(&frame[..46]);
    json!({"type":"scan","mono_ms":150,"seq":13,"crc_errors":0,"raw_hex":moused::hex_encode(&frame)})
}

fn tel() -> Value {
    json!({"type":"telemetry","mono_ms":100,"l_mps":0.,"r_mps":0.,"odl_cm":2.,"odr_cm":3.,
    "el_ticks":30,"er_ticks":40,"v_volts":12.,"gz_raw":-25,
    "raw_esp32":json!({"seq":944,"ms":10010,"gx":6,"gy":-8,"ax":123,"ay":-100,"az":8400}).to_string()})
}

#[test]
fn parked_capture_is_ordered_conservatively_and_fails_on_wheel_motion() {
    let dir = Fixture::new("parked");
    let folder = dir.0.to_str().unwrap();
    let data = |n, t| json!({"frame":n,"receipt_ms":t,"estimated_moused_receipt_ms":t,"raw_mm":([[305;8];8])});
    dir.write(
        "tof.ndjson",
        format!("{}\n{}\n{}\n", data(0, 99.9), data(1, 170.), data(2, 260.)),
    );
    dir.write("stream.ndjson", format!("{}\n{}\n", tel(), laser()));
    dir.write("photos.json", r#"[{"receipt_ms":120}]"#);
    let views = rows(&["sensors", "--capture", folder, "--ndjson"]);
    assert_eq!(views[0]["type"], "mouse.depth8.v1");
    assert_eq!(views[0]["stamp"]["timing"], "estimated_receipt");
    assert!(views[0]["imu_unavailable"].is_string());
    assert_eq!(
        views[1]["imu"]["accel_mean_raw"],
        json!([123., -100., 8400.])
    );
    assert_eq!(views[2]["media"]["file"], "camera0.jpg");
    assert_eq!(views[3]["map_revision"], 1);
    assert_eq!(views[4]["imu"]["last_seq"], 944);
    assert_eq!(views[5]["valid_zones"], 64);
    assert!(
        views[5]["imu_unavailable"]
            .as_str()
            .unwrap()
            .contains("160 ms")
    );
    let stream = output(&["sensors", "--capture", folder, "--record"]);
    let packet: Value = serde_json::from_str(stream.lines().nth(2).unwrap()).unwrap();
    assert_eq!(packet["value"]["gyro_xy_raw"], json!([6, -8]));
    assert_eq!(packet["value"]["gyro_z_raw"], -25);
    assert_eq!(packet["value"]["device_ms"], 10010);
    let file = dir.write("events.ndjson", stream);
    assert_eq!(views, rows(&["sensors", "--replay", &file, "--ndjson"]));
    dir.write("photos.json", r#"[{"receipt_ms":120},{"receipt_ms":119}]"#);
    let result = run(&["sensors", "--capture", folder]);
    assert!(String::from_utf8_lossy(&result.stderr).contains("camera clock reversed"));
    dir.write("photos.json", "[]");
    let mut moved = tel();
    moved["el_ticks"] = json!(32);
    dir.write(
        "stream.ndjson",
        format!("{}\n{}\n{}\n", tel(), moved, laser()),
    );
    let result = run(&["sensors", "--capture", folder, "--record"]);
    assert!(!result.status.success());
    assert!(result.stdout.is_empty());
    assert!(String::from_utf8_lossy(&result.stderr).contains("wheel feedback"));
}

#[test]
fn desktop_import_exposes_telemetry_and_scan_predictions_without_backfill() {
    let dir = Fixture::new("desktop");
    let header = json!({"type":"meta","version":1,"source":"synthetic","extent_m":2.,"cell_m":0.05,
        "pose":{"x_m":0.,"y_m":0.,"heading_deg":20.849999999999994},
        "integrate_map":true,"mount":mouse_sim::occupancy::Mount::mouse()});
    let mut old = tel();
    old.as_object_mut().unwrap().remove("raw_esp32");
    let text = format!("{header}\n{old}\n{}\n", laser());
    let session = dir.write("session.ndjson", text.clone());
    let a = rows(&["sensors", "--session", &session, "--ndjson"]);
    assert_eq!(a[0]["stamp"]["timing"], "session_high_water");
    assert!(a[0]["imu"]["accel_mean_raw"].is_null());
    let mut newer = old;
    newer["gz_raw"] = json!(50);
    let edited = dir.write(
        "changed.ndjson",
        format!("{header}\n{newer}\n{}\n", laser()),
    );
    let b = rows(&["sensors", "--session", &edited, "--ndjson"]);
    assert_ne!(a[0]["imu"]["gyro_z_cw_dps"], b[0]["imu"]["gyro_z_cw_dps"]);
    let events = dir.write(
        "recorded.ndjson",
        output(&["sensors", "--session", &session, "--record"]),
    );
    let old_polar = rows(&["brain", "--session", &session, "--ndjson"]);
    let new_polar = rows(&["brain", "--replay", &events, "--ndjson"]);
    assert_eq!(old_polar[0]["cursor"], 1);
    assert_eq!(new_polar[0]["cursor"], 2);
    for field in [
        "features",
        "nav_output",
        "pose",
        "mount",
        "candidates",
        "map_revision",
    ] {
        assert_eq!(old_polar[0][field], new_polar[0][field]);
    }
}

#[test]
fn rejects_conflicting_inputs_and_output_modes() {
    for args in [
        &["sensors", "--record", "--ndjson"][..],
        &["sensors", "--rover", "example.invalid"],
        &["sensors", "--session", "a", "--replay", "b"],
        &["brain", "--session", "a", "--replay", "b"],
    ] {
        let result = run(args);
        assert!(!result.status.success());
        assert!(result.stdout.is_empty());
    }
}
