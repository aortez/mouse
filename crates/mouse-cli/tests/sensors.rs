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
fn track_demo_keeps_one_id_through_a_turn_outage_and_weak_return() {
    let all = rows(&["sensors", "--tracks", "--ndjson"]);
    let views: Vec<_> = all
        .iter()
        .filter(|r| r["window"]["cursor"] == r["cursor"])
        .collect();
    assert_eq!(views.len(), 8);
    let t = |i: usize| &views[i]["tracks"][0];
    for v in &views {
        assert_eq!(v["schema"], "mouse.low_obstacles.v1");
        assert_eq!(v["tracks"].as_array().unwrap().len(), 1);
        assert_eq!(v["tracks"][0]["id"], 1);
        assert_eq!(v["tracks"][0]["center_mm"], t(0)["center_mm"]);
    }
    assert_eq!(t(0)["state"], "observed");
    assert_eq!(t(1)["evidence"], "out_of_view");
    assert!(t(1)["body_mm"][0].as_f64().unwrap() < -390.);
    assert_eq!(t(2)["evidence"], "no_depth");
    assert_eq!(t(3)["evidence"], "isolated");
    assert_eq!(t(3)["state"], "recheck");
    assert_eq!(t(3)["last_seen_ms"], t(0)["last_seen_ms"]);
    assert_eq!(t(4)["hits"], 2);
    for i in 5..=7 {
        assert_eq!(t(i)["beyond_windows"], i - 4);
        assert_eq!(t(i)["state"], if i == 7 { "retired" } else { "recheck" });
    }
    let last: Value = serde_json::from_str(&output(&["sensors", "--tracks"])).unwrap();
    assert_eq!(last, *views[7]);
    assert!(!run(&["sensors", "--tracks", "--terrain"]).status.success());
    assert!(
        !run(&["sensors", "--tracks", "--capture", "nothing"])
            .status
            .success()
    );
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
    assert_eq!(views[2]["type"], "mouse.wheels.v1");
    assert_eq!(views[2]["stamp"]["seq"], 944);
    assert_eq!(views[3]["media"]["file"], "camera0.jpg");
    assert_eq!(views[4]["map_revision"], 1);
    assert_eq!(views[5]["imu"]["last_seq"], 944);
    assert_eq!(views[6]["valid_zones"], 64);
    assert!(
        views[6]["imu_unavailable"]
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
        &["sensors", "--acoustic", "a", "--replay", "b"],
        &["brain", "--session", "a", "--replay", "b"],
    ] {
        let result = run(args);
        assert!(!result.status.success());
        assert!(result.stdout.is_empty());
    }
}

fn synthetic_wav_pcm16_stereo(rate: u32, samples: &[(i16, i16)]) -> Vec<u8> {
    let data_bytes = (samples.len() * 4) as u32;
    let riff_size = 36 + data_bytes;
    let mut out = Vec::with_capacity(riff_size as usize + 8);
    out.extend_from_slice(b"RIFF");
    out.extend_from_slice(&riff_size.to_le_bytes());
    out.extend_from_slice(b"WAVE");
    out.extend_from_slice(b"fmt ");
    out.extend_from_slice(&16u32.to_le_bytes());
    out.extend_from_slice(&1u16.to_le_bytes());
    out.extend_from_slice(&2u16.to_le_bytes());
    out.extend_from_slice(&rate.to_le_bytes());
    out.extend_from_slice(&(rate * 4).to_le_bytes());
    out.extend_from_slice(&4u16.to_le_bytes());
    out.extend_from_slice(&16u16.to_le_bytes());
    out.extend_from_slice(b"data");
    out.extend_from_slice(&data_bytes.to_le_bytes());
    for &(l, r) in samples {
        out.extend_from_slice(&l.to_le_bytes());
        out.extend_from_slice(&r.to_le_bytes());
    }
    out
}

#[test]
fn acoustic_bundle_import_round_trips_pairs_causally_with_imu_and_flags_clipping() {
    let dir = Fixture::new("acoustic");
    let rate = 48_000u32;
    // 4 non-overlapping 1024-sample frames (~85.3 ms); frame 4 clips cleanly at full scale.
    let samples: Vec<(i16, i16)> = (0..4096)
        .map(|i| {
            let t = i as f64 / f64::from(rate);
            let amp = if i >= 3072 { 32_767.0 } else { 2_500.0 };
            let s = (amp * (2.0 * std::f64::consts::PI * 1_078.0 * t).sin()).round() as i16;
            (s, s)
        })
        .collect();
    dir.write("audio.wav", synthetic_wav_pcm16_stereo(rate, &samples));

    let epoch_ns = 1_000_000_000_u64;
    let audio_start_ns = epoch_ns + 1_000_000_000; // t = 1000 ms in moused clock
    dir.write(
        "manifest.json",
        serde_json::to_string_pretty(&json!({
            "schema": "mouse.acoustic.recording.v1",
            "label": "synthetic_drive",
            "note": "private note should not leak",
            "audio_file": "audio.wav",
            "telemetry_file": "telemetry.ndjson",
            "clock": {
                "domain": "pi_clock_monotonic",
                "moused_epoch_mono_ns": epoch_ns,
                "audio_start_mono_ns": audio_start_ns,
                "audio_start_moused_ms": 1000.0,
                "clock_uncertainty_ms": 6.4
            },
            "audio": {
                "device": "hw:CARD=Camera,DEV=0",
                "card": "Camera",
                "sample_rate_hz": rate,
                "channels": 2,
                "frames": 4096,
                "xruns": 0,
                "xrun_events": [],
                "gap_events": []
            }
        }))
        .unwrap(),
    );

    let mut tel1 = tel();
    tel1["mono_ms"] = json!(980);
    tel1["gz_raw"] = json!(-16);
    tel1["raw_esp32"] =
        json!("{\"ms\":980,\"seq\":1,\"ax\":0,\"ay\":0,\"az\":8192,\"gx\":0,\"gy\":0}");
    let mut tel2 = tel();
    tel2["mono_ms"] = json!(1030);
    tel2["gz_raw"] = json!(-32);
    tel2["raw_esp32"] =
        json!("{\"ms\":1030,\"seq\":2,\"ax\":0,\"ay\":0,\"az\":8192,\"gx\":0,\"gy\":0}");
    let mut scan1 = laser();
    scan1["seq"] = json!(10);
    scan1["mono_ms"] = json!(1010);

    let tel_ndjson = format!(
        "{}\n{}\n{}\n",
        json!({"kind": "stream_event", "arrival_mono_ns": epoch_ns + 981_000_000, "event": tel1}),
        json!({"kind": "stream_event", "arrival_mono_ns": epoch_ns + 1_012_000_000, "event": scan1}),
        json!({"kind": "stream_event", "arrival_mono_ns": epoch_ns + 1_031_000_000, "event": tel2}),
    );
    dir.write("telemetry.ndjson", tel_ndjson);

    let folder = dir.0.to_str().unwrap();
    let stream = output(&["sensors", "--acoustic", folder, "--record"]);
    // Private manifest note must never leak into recorded events or derived views.
    assert!(!stream.contains("private note should not leak"));
    let events_file = dir.write("events.ndjson", &stream);
    assert_eq!(
        stream,
        output(&["sensors", "--replay", &events_file, "--record"])
    );
    let direct = output(&["sensors", "--acoustic", folder, "--ndjson"]);
    assert!(!direct.contains("private note should not leak"));
    assert_eq!(
        direct,
        output(&["sensors", "--replay", &events_file, "--ndjson"])
    );

    let data = rows(&["sensors", "--replay", &events_file, "--ndjson"]);
    let ac_rows: Vec<_> = data
        .iter()
        .filter(|r| r["type"] == "mouse.acoustic.features.v1")
        .collect();
    assert_eq!(ac_rows.len(), 4);
    assert_eq!(ac_rows[0]["stamp"]["sensor"], "camera_mic");
    assert_eq!(ac_rows[0]["stamp"]["timing"], "estimated_receipt");
    assert_eq!(ac_rows[0]["stamp"]["uncertainty_ms"], 7);
    assert_eq!(ac_rows[0]["stamp"]["valid"], true);
    // Frame 1 ends at ~1021 ms -> must pair only with IMU at 980 ms (not future 1030 ms).
    assert_eq!(ac_rows[0]["imu"]["last_ms"], 980);
    assert!(ac_rows[0]["acoustic"]["low_db"].as_f64().is_some());
    // Frame 3 ends at ~1064 ms -> now sees both 980 ms and 1030 ms IMU samples.
    assert_eq!(ac_rows[2]["imu"]["last_ms"], 1030);
    // Frame 4 clips -> valid=false and reported unavailable without falsely blaming IMU.
    assert_eq!(ac_rows[3]["stamp"]["valid"], false);
    assert_eq!(ac_rows[3]["unavailable"], "invalid reading");
    assert!(ac_rows[3]["imu_unavailable"].is_null());

    // Lossless WAV reference is recorded alongside features, and unposed LiDAR does not smear map.
    let media_rows: Vec<_> = data
        .iter()
        .filter(|r| r["type"] == "mouse.media.v1")
        .collect();
    assert_eq!(media_rows.len(), 1);
    assert_eq!(media_rows[0]["media"]["kind"], "wav");
    assert_eq!(media_rows[0]["media"]["file"], "audio.wav");
    assert_eq!(media_rows[0]["media"]["frames"], 4096);
    assert!(data.iter().all(|r| r["map_revision"] == 0));

    let summary = output(&["sensors", "--acoustic", folder]);
    assert!(summary.contains("camera_mic"));
    assert!(summary.contains("3/4 acoustic frames paired with a preceding IMU window"));
}

#[test]
fn acoustic_importer_enforces_causal_channel_delays_wav_bounds_tie_order_and_validation() {
    let rate = 48_000u32;
    let epoch_ns = 1_000_000_000_u64;
    let audio_start_ns = epoch_ns + 1_000_000_000; // t = 1000 ms

    let mk_tel = |ms: u64, seq: u64| {
        let mut t = tel();
        t["mono_ms"] = json!(ms);
        t["gz_raw"] = json!(-16);
        t["raw_esp32"] = json!(format!(
            "{{\"ms\":{ms},\"seq\":{seq},\"ax\":0,\"ay\":0,\"az\":8192,\"gx\":0,\"gy\":0}}"
        ));
        t
    };

    // B1: Identical first 1024 samples, opposite-channel second window -> frame 0 must match identically!
    let make_b1 = |name: &str, second_right_loud: bool| {
        let d = Fixture::new(name);
        let samples: Vec<(i16, i16)> = (0..2048)
            .map(|i| {
                let t = i as f64 / f64::from(rate);
                let s = (1_000.0 * (2.0 * std::f64::consts::PI * 500.0 * t).sin()).round() as i16;
                if i < 1024 {
                    (s, 0) // Left-only initial window -> left(auto)
                } else if second_right_loud {
                    (0, (s as i32 * 20).clamp(-30_000, 30_000) as i16)
                } else {
                    (s, 0)
                }
            })
            .collect();
        d.write("audio.wav", synthetic_wav_pcm16_stereo(rate, &samples));
        d.write(
            "manifest.json",
            serde_json::to_string(&json!({
                "schema": "mouse.acoustic.recording.v1",
                "label": name,
                "audio_file": "audio.wav",
                "telemetry_file": "telemetry.ndjson",
                "clock": {
                    "domain": "pi_clock_monotonic",
                    "moused_epoch_mono_ns": epoch_ns,
                    "audio_start_mono_ns": audio_start_ns,
                    "audio_start_moused_ms": 1000.0
                },
                "audio": {
                    "device": "hw:CARD=Camera,DEV=0",
                    "card": "Camera",
                    "sample_rate_hz": rate,
                    "channels": 2,
                    "frames": 2048
                }
            }))
            .unwrap(),
        );
        d.write(
            "telemetry.ndjson",
            format!(
                "{}\n",
                json!({"kind": "stream_event", "arrival_mono_ns": epoch_ns + 990_000_000, "event": mk_tel(990, 1)})
            ),
        );
        let rs = rows(&["sensors", "--acoustic", d.0.to_str().unwrap(), "--ndjson"]);
        rs.into_iter()
            .find(|r| r["type"] == "mouse.acoustic.features.v1")
            .unwrap()
    };
    let a0 = make_b1("b1a", false);
    let b0 = make_b1("b1b", true);
    assert_eq!(a0["stamp"]["calibration"], b0["stamp"]["calibration"]);
    assert_eq!(a0["acoustic"], b0["acoustic"]);

    // B2 & B3 & N2 & N5:
    // - 4800 samples (100 ms total: 1000..1100 ms) with recovered delay at sample 1440 arriving at 1110 ms
    // - Frame 3 [2048..3072) clips, Frame 4 [3072..4096) is clean -> Frame 4 fails AcousticWindow without blaming IMU (N5)
    // - Scan followed by telemetry at identical arrival_mono_ns preserves scan-before-telemetry order (N2)
    let d2 = Fixture::new("b2_b3_n2_n5");
    let samples_4800: Vec<(i16, i16)> = (0..4800)
        .map(|i| {
            let t = i as f64 / f64::from(rate);
            let amp = if (2048..3072).contains(&i) {
                32_767.0
            } else {
                2_000.0
            };
            let s = (amp * (2.0 * std::f64::consts::PI * 1_000.0 * t).sin()).round() as i16;
            (s, s)
        })
        .collect();
    d2.write("audio.wav", synthetic_wav_pcm16_stereo(rate, &samples_4800));
    d2.write(
        "manifest.json",
        serde_json::to_string(&json!({
            "schema": "mouse.acoustic.recording.v1",
            "label": "delayed_4800",
            "audio_file": "audio.wav",
            "telemetry_file": "telemetry.ndjson",
            "clock": {
                "domain": "pi_clock_monotonic",
                "moused_epoch_mono_ns": epoch_ns,
                "audio_start_mono_ns": audio_start_ns,
                "audio_end_mono_ns": audio_start_ns + 100_000_000,
                "audio_start_moused_ms": 1000.0
            },
            "audio": {
                "device": "hw:CARD=Camera,DEV=0",
                "card": "Camera",
                "sample_rate_hz": rate,
                "channels": 2,
                "frames": 4800,
                "gap_events": [{
                    "frame_index": 1440,
                    "arrival_mono_ns": epoch_ns + 1_110_000_000,
                    "sample_loss_suspected": false
                }]
            }
        }))
        .unwrap(),
    );
    let mut scan_tie = laser();
    scan_tie["seq"] = json!(5);
    scan_tie["mono_ms"] = json!(995);
    d2.write(
        "telemetry.ndjson",
        format!(
            "{}\n{}\n{}\n",
            json!({"kind": "stream_event", "arrival_mono_ns": epoch_ns + 995_000_000, "event": scan_tie}),
            json!({"kind": "stream_event", "arrival_mono_ns": epoch_ns + 995_000_000, "event": mk_tel(995, 1)}),
            json!({"kind": "stream_event", "arrival_mono_ns": epoch_ns + 1_050_000_000, "event": {"type": "power", "mono_ms": 1050}}),
        ),
    );
    let r2 = rows(&["sensors", "--acoustic", d2.0.to_str().unwrap(), "--ndjson"]);
    // N2: Scan at 995 ms stays before Telemetry at 995 ms!
    assert_eq!(r2[0]["type"], "mouse.lidar.v1");
    assert_eq!(r2[1]["type"], "mouse.imu.v1");
    let ac2: Vec<_> = r2
        .iter()
        .filter(|r| r["type"] == "mouse.acoustic.features.v1")
        .collect();
    assert_eq!(ac2.len(), 4);
    // B2: Frame 2 [1024..2048) contains sample 1440 -> available_ms >= 1110 ms while captured_ms = 1042 ms!
    assert_eq!(ac2[1]["stamp"]["captured_ms"], 1042);
    assert_eq!(ac2[1]["stamp"]["available_ms"], 1110);
    // N5: Frame 4 (clean after clipped Frame 3) sets unavailable WITHOUT setting imu_unavailable!
    assert_eq!(ac2[3]["stamp"]["valid"], true);
    assert_eq!(ac2[3]["unavailable"], "measurement flagged invalid");
    assert!(ac2[3]["imu_unavailable"].is_null());
    // B3: Full WAV reference is available no earlier than WAV end (1100 ms) AND delayed arrival (1110 ms)!
    let wav2 = r2.iter().find(|r| r["type"] == "mouse.media.v1").unwrap();
    assert_eq!(wav2["media"]["frames"], 4800);
    assert_eq!(wav2["stamp"]["captured_ms"], 1100);
    assert_eq!(wav2["stamp"]["available_ms"], 1110);

    // B3 xrun cases: positioned xrun at 1024 publishes WAV prefix 0..1024 only; unpositioned xrun omits WAV ref!
    let d_xrun = Fixture::new("b3_xrun");
    d_xrun.write("audio.wav", synthetic_wav_pcm16_stereo(rate, &samples_4800));
    d_xrun.write(
        "telemetry.ndjson",
        format!(
            "{}\n",
            json!({"kind": "stream_event", "arrival_mono_ns": epoch_ns + 995_000_000, "event": mk_tel(995, 1)})
        ),
    );
    d_xrun.write(
        "manifest.json",
        serde_json::to_string(&json!({
            "schema": "mouse.acoustic.recording.v1",
            "label": "xrun_1024",
            "audio_file": "audio.wav",
            "telemetry_file": "telemetry.ndjson",
            "clock": {
                "domain": "pi_clock_monotonic",
                "moused_epoch_mono_ns": epoch_ns,
                "audio_start_mono_ns": audio_start_ns,
                "audio_start_moused_ms": 1000.0
            },
            "audio": {
                "device": "hw:CARD=Camera,DEV=0",
                "card": "Camera",
                "sample_rate_hz": rate,
                "channels": 2,
                "frames": 4800,
                "xruns": 1,
                "xrun_events": [{"frame_index": 1024, "arrival_mono_ns": epoch_ns + 1_120_000_000}]
            }
        }))
        .unwrap(),
    );
    let rx = rows(&[
        "sensors",
        "--acoustic",
        d_xrun.0.to_str().unwrap(),
        "--ndjson",
    ]);
    let wx = rx.iter().find(|r| r["type"] == "mouse.media.v1").unwrap();
    assert_eq!(wx["media"]["frames"], 1024);
    assert_eq!(wx["stamp"]["captured_ms"], 1021);
    assert_eq!(wx["stamp"]["available_ms"], 1120);
    assert_eq!(wx["stamp"]["calibration"], "48000hz_2ch_pcm16");
    let acx: Vec<_> = rx
        .iter()
        .filter(|r| r["type"] == "mouse.acoustic.features.v1")
        .collect();
    assert_eq!(acx.len(), 2);
    assert_eq!(acx[0]["stamp"]["valid"], true);
    assert_eq!(acx[0]["stamp"]["available_ms"], 1022);
    assert_eq!(acx[1]["stamp"]["valid"], false);
    assert_eq!(acx[1]["stamp"]["available_ms"], 1120);

    // Unpositioned xrun (xruns=1, xrun_events=[]): no valid MediaRef::Wav emitted!
    d_xrun.write(
        "manifest.json",
        serde_json::to_string(&json!({
            "schema": "mouse.acoustic.recording.v1",
            "label": "xrun_unpos",
            "audio_file": "audio.wav",
            "telemetry_file": "telemetry.ndjson",
            "clock": {
                "domain": "pi_clock_monotonic",
                "moused_epoch_mono_ns": epoch_ns,
                "audio_start_mono_ns": audio_start_ns,
                "audio_start_moused_ms": 1000.0
            },
            "audio": {
                "device": "hw:CARD=Camera,DEV=0",
                "card": "Camera",
                "sample_rate_hz": rate,
                "channels": 2,
                "frames": 4800,
                "xruns": 1,
                "xrun_events": []
            }
        }))
        .unwrap(),
    );
    let rx_unpos = rows(&[
        "sensors",
        "--acoustic",
        d_xrun.0.to_str().unwrap(),
        "--ndjson",
    ]);
    assert!(rx_unpos.iter().all(|r| r["type"] != "mouse.media.v1"));

    // N4 & N1: Reject non-relative audio_file ("./audio.wav"), frame-count mismatch, and malformed telemetry BEFORE emitting stdout!
    let bad_path = Fixture::new("n4_bad_path");
    bad_path.write("audio.wav", synthetic_wav_pcm16_stereo(rate, &samples_4800));
    bad_path.write("telemetry.ndjson", "");
    bad_path.write(
        "manifest.json",
        serde_json::to_string(&json!({
            "schema": "mouse.acoustic.recording.v1",
            "label": "bad_path",
            "audio_file": "./audio.wav",
            "telemetry_file": "telemetry.ndjson",
            "clock": {
                "domain": "pi_clock_monotonic",
                "moused_epoch_mono_ns": epoch_ns,
                "audio_start_mono_ns": audio_start_ns
            },
            "audio": {"sample_rate_hz": rate, "channels": 2, "frames": 4800}
        }))
        .unwrap(),
    );
    let res_path = run(&[
        "sensors",
        "--acoustic",
        bad_path.0.to_str().unwrap(),
        "--record",
    ]);
    assert!(!res_path.status.success());
    assert!(res_path.stdout.is_empty());

    // Frame count mismatch
    bad_path.write(
        "manifest.json",
        serde_json::to_string(&json!({
            "schema": "mouse.acoustic.recording.v1",
            "label": "bad_frames",
            "audio_file": "audio.wav",
            "telemetry_file": "telemetry.ndjson",
            "clock": {
                "domain": "pi_clock_monotonic",
                "moused_epoch_mono_ns": epoch_ns,
                "audio_start_mono_ns": audio_start_ns
            },
            "audio": {"sample_rate_hz": rate, "channels": 2, "frames": 4096}
        }))
        .unwrap(),
    );
    let res_frames = run(&[
        "sensors",
        "--acoustic",
        bad_path.0.to_str().unwrap(),
        "--record",
    ]);
    assert!(!res_frames.status.success());
    assert!(res_frames.stdout.is_empty());

    // Malformed telemetry event (missing gz_raw) must fail with zero stdout (N1)!
    bad_path.write(
        "manifest.json",
        serde_json::to_string(&json!({
            "schema": "mouse.acoustic.recording.v1",
            "label": "bad_tel",
            "audio_file": "audio.wav",
            "telemetry_file": "telemetry.ndjson",
            "clock": {
                "domain": "pi_clock_monotonic",
                "moused_epoch_mono_ns": epoch_ns,
                "audio_start_mono_ns": audio_start_ns
            },
            "audio": {"sample_rate_hz": rate, "channels": 2, "frames": 4800}
        }))
        .unwrap(),
    );
    bad_path.write(
        "telemetry.ndjson",
        format!(
            "{}\n",
            json!({"kind": "stream_event", "arrival_mono_ns": epoch_ns + 995_000_000, "event": {"type": "telemetry", "mono_ms": 995}})
        ),
    );
    let res_tel = run(&[
        "sensors",
        "--acoustic",
        bad_path.0.to_str().unwrap(),
        "--record",
    ]);
    assert!(!res_tel.status.success());
    assert!(res_tel.stdout.is_empty());
}

#[test]
fn acoustic_prefix_causality_discontinuity_bounds_and_nested_validation() {
    let rate = 48_000u32;
    let epoch_ns = 10_000_000_000u64;
    let audio_start_ns = epoch_ns + 1_000_000_000;
    let mk_tel = |ms: u64, raw: &str| {
        let mut t = tel();
        t["mono_ms"] = json!(ms);
        t["gz_raw"] = json!(100);
        t["raw_esp32"] = json!(raw);
        t
    };

    // Helper: two stereo 4800-sample waveforms identical on [0..cut) and opposite L/R after cut.
    let pair_waveforms = |cut: usize| {
        let mut a = Vec::with_capacity(4800);
        let mut b = Vec::with_capacity(4800);
        for i in 0..4800 {
            let t = i as f64 / f64::from(rate);
            let s = (2_000.0 * (2.0 * std::f64::consts::PI * 500.0 * t).sin()).round() as i16;
            if i < cut {
                a.push((s, s));
                b.push((s, s));
            } else {
                let loud =
                    (14_000.0 * (2.0 * std::f64::consts::PI * 1_100.0 * t).sin()).round() as i16;
                a.push((loud, 0));
                b.push((0, loud));
            }
        }
        (a, b)
    };

    // B3 case 1: short cutoff at frame 480 (< 1024) via xrun arriving at 1120 ms.
    // Post-cut difference at sample 512..1024 must NOT leak into the 480-frame WAV prefix.
    let (wa480, wb480) = pair_waveforms(480);
    let m480 = json!({
        "schema": "mouse.acoustic.recording.v1",
        "label": "cut_480",
        "audio_file": "audio.wav",
        "telemetry_file": "telemetry.ndjson",
        "clock": {
            "domain": "pi_clock_monotonic",
            "moused_epoch_mono_ns": epoch_ns,
            "audio_start_mono_ns": audio_start_ns
        },
        "audio": {
            "device": "hw:CARD=Camera,DEV=0",
            "card": "Camera",
            "sample_rate_hz": rate,
            "channels": 2,
            "frames": 4800,
            "xruns": 1,
            "xrun_events": [{"frame_index": 480, "arrival_mono_ns": epoch_ns + 1_120_000_000}]
        }
    });
    let da = Fixture::new("b3_480_a");
    let db = Fixture::new("b3_480_b");
    da.write("audio.wav", synthetic_wav_pcm16_stereo(rate, &wa480));
    db.write("audio.wav", synthetic_wav_pcm16_stereo(rate, &wb480));
    da.write("telemetry.ndjson", "");
    db.write("telemetry.ndjson", "");
    da.write("manifest.json", serde_json::to_string(&m480).unwrap());
    db.write("manifest.json", serde_json::to_string(&m480).unwrap());
    let ra480 = rows(&["sensors", "--acoustic", da.0.to_str().unwrap(), "--ndjson"]);
    let rb480 = rows(&["sensors", "--acoustic", db.0.to_str().unwrap(), "--ndjson"]);
    let wav_a480 = ra480
        .iter()
        .find(|r| r["type"] == "mouse.media.v1")
        .unwrap();
    let wav_b480 = rb480
        .iter()
        .find(|r| r["type"] == "mouse.media.v1")
        .unwrap();
    assert_eq!(wav_a480, wav_b480);
    assert_eq!(wav_a480["media"]["frames"], 480);
    assert_eq!(wav_a480["stamp"]["captured_ms"], 1010);
    assert_eq!(wav_a480["stamp"]["available_ms"], 1120);
    assert_eq!(wav_a480["stamp"]["calibration"], "48000hz_2ch_pcm16");

    // B3 untimed cutoff at 480 (missing arrival_mono_ns) must omit the truncated WAV ref.
    let m480_untimed = json!({
        "schema": "mouse.acoustic.recording.v1",
        "label": "cut_480_untimed",
        "audio_file": "audio.wav",
        "telemetry_file": "telemetry.ndjson",
        "clock": {
            "domain": "pi_clock_monotonic",
            "moused_epoch_mono_ns": epoch_ns,
            "audio_start_mono_ns": audio_start_ns
        },
        "audio": {
            "device": "hw:CARD=Camera,DEV=0",
            "card": "Camera",
            "sample_rate_hz": rate,
            "channels": 2,
            "frames": 4800,
            "xruns": 1,
            "xrun_events": [{"frame_index": 480}]
        }
    });
    da.write(
        "manifest.json",
        serde_json::to_string(&m480_untimed).unwrap(),
    );
    let r_untimed = rows(&["sensors", "--acoustic", da.0.to_str().unwrap(), "--ndjson"]);
    assert!(r_untimed.iter().all(|r| r["type"] != "mouse.media.v1"));

    // B3 case 2: exact window cutoff at 1024 with differing post-1024 samples.
    let (wa1024, wb1024) = pair_waveforms(1024);
    let m1024 = json!({
        "schema": "mouse.acoustic.recording.v1",
        "label": "cut_1024",
        "audio_file": "audio.wav",
        "telemetry_file": "telemetry.ndjson",
        "clock": {
            "domain": "pi_clock_monotonic",
            "moused_epoch_mono_ns": epoch_ns,
            "audio_start_mono_ns": audio_start_ns
        },
        "audio": {
            "device": "hw:CARD=Camera,DEV=0",
            "card": "Camera",
            "sample_rate_hz": rate,
            "channels": 2,
            "frames": 4800,
            "xruns": 1,
            "xrun_events": [{"frame_index": 1024, "arrival_mono_ns": epoch_ns + 1_120_000_000}]
        }
    });
    da.write("audio.wav", synthetic_wav_pcm16_stereo(rate, &wa1024));
    db.write("audio.wav", synthetic_wav_pcm16_stereo(rate, &wb1024));
    da.write("manifest.json", serde_json::to_string(&m1024).unwrap());
    db.write("manifest.json", serde_json::to_string(&m1024).unwrap());
    let ra1024 = rows(&["sensors", "--acoustic", da.0.to_str().unwrap(), "--ndjson"]);
    let rb1024 = rows(&["sensors", "--acoustic", db.0.to_str().unwrap(), "--ndjson"]);
    assert_eq!(ra1024[0], rb1024[0]); // Frame 0 valid and identical
    let wav_a1024 = ra1024
        .iter()
        .find(|r| r["type"] == "mouse.media.v1")
        .unwrap();
    let wav_b1024 = rb1024
        .iter()
        .find(|r| r["type"] == "mouse.media.v1")
        .unwrap();
    assert_eq!(wav_a1024, wav_b1024);
    assert_eq!(wav_a1024["media"]["frames"], 1024);
    assert_eq!(wav_a1024["stamp"]["captured_ms"], 1021);
    assert_eq!(wav_a1024["stamp"]["available_ms"], 1120);
    assert_eq!(wav_a1024["stamp"]["calibration"], "48000hz_2ch_pcm16");

    // B3 case 3: suspected-loss gap in the incomplete final window (4200 inside [4096..4800)).
    let (wa4200, wb4200) = pair_waveforms(4200);
    let m4200 = json!({
        "schema": "mouse.acoustic.recording.v1",
        "label": "cut_4200",
        "audio_file": "audio.wav",
        "telemetry_file": "telemetry.ndjson",
        "clock": {
            "domain": "pi_clock_monotonic",
            "moused_epoch_mono_ns": epoch_ns,
            "audio_start_mono_ns": audio_start_ns
        },
        "audio": {
            "device": "hw:CARD=Camera,DEV=0",
            "card": "Camera",
            "sample_rate_hz": rate,
            "channels": 2,
            "frames": 4800,
            "gap_events": [{
                "frame_index": 4200,
                "arrival_mono_ns": epoch_ns + 1_150_000_000,
                "sample_loss_suspected": true
            }]
        }
    });
    da.write("audio.wav", synthetic_wav_pcm16_stereo(rate, &wa4200));
    db.write("audio.wav", synthetic_wav_pcm16_stereo(rate, &wb4200));
    da.write("manifest.json", serde_json::to_string(&m4200).unwrap());
    db.write("manifest.json", serde_json::to_string(&m4200).unwrap());
    let ra4200 = rows(&["sensors", "--acoustic", da.0.to_str().unwrap(), "--ndjson"]);
    let rb4200 = rows(&["sensors", "--acoustic", db.0.to_str().unwrap(), "--ndjson"]);
    assert_eq!(ra4200, rb4200);
    let wav_4200 = ra4200
        .iter()
        .find(|r| r["type"] == "mouse.media.v1")
        .unwrap();
    assert_eq!(wav_4200["media"]["frames"], 4200);
    assert_eq!(wav_4200["stamp"]["captured_ms"], 1087);
    assert_eq!(wav_4200["stamp"]["available_ms"], 1150);

    // N6: xruns=2 with only 1 xrun_event -> conservatively treated as unpositioned (0 valid frames, no WAV ref).
    let m_partial_xrun = json!({
        "schema": "mouse.acoustic.recording.v1",
        "label": "partial_xrun",
        "audio_file": "audio.wav",
        "telemetry_file": "telemetry.ndjson",
        "clock": {
            "domain": "pi_clock_monotonic",
            "moused_epoch_mono_ns": epoch_ns,
            "audio_start_mono_ns": audio_start_ns
        },
        "audio": {
            "device": "hw:CARD=Camera,DEV=0",
            "card": "Camera",
            "sample_rate_hz": rate,
            "channels": 2,
            "frames": 4800,
            "xruns": 2,
            "xrun_events": [{"frame_index": 3072, "arrival_mono_ns": epoch_ns + 1_120_000_000}]
        }
    });
    da.write(
        "manifest.json",
        serde_json::to_string(&m_partial_xrun).unwrap(),
    );
    let r_partial = rows(&["sensors", "--acoustic", da.0.to_str().unwrap(), "--ndjson"]);
    assert!(
        r_partial
            .iter()
            .filter(|r| r["type"] == "mouse.acoustic.features.v1")
            .all(|r| r["stamp"]["valid"] == false)
    );
    assert!(r_partial.iter().all(|r| r["type"] != "mouse.media.v1"));

    // N6 + N8: legitimate xrun at exact EOF (4800) succeeds with 4 valid frames,
    // and respects both EOF event arrival and declared audio_end_mono_ns (1180 ms).
    let m_eof = json!({
        "schema": "mouse.acoustic.recording.v1",
        "label": "eof_xrun",
        "audio_file": "audio.wav",
        "telemetry_file": "telemetry.ndjson",
        "clock": {
            "domain": "pi_clock_monotonic",
            "moused_epoch_mono_ns": epoch_ns,
            "audio_start_mono_ns": audio_start_ns,
            "audio_end_mono_ns": epoch_ns + 1_180_000_000
        },
        "audio": {
            "device": "hw:CARD=Camera,DEV=0",
            "card": "Camera",
            "sample_rate_hz": rate,
            "channels": 2,
            "frames": 4800,
            "xruns": 1,
            "xrun_events": [{"frame_index": 4800, "arrival_mono_ns": epoch_ns + 1_150_000_000}]
        }
    });
    da.write("manifest.json", serde_json::to_string(&m_eof).unwrap());
    let r_eof = rows(&["sensors", "--acoustic", da.0.to_str().unwrap(), "--ndjson"]);
    assert_eq!(
        r_eof
            .iter()
            .filter(|r| r["type"] == "mouse.acoustic.features.v1" && r["stamp"]["valid"] == true)
            .count(),
        4
    );
    let wav_eof = r_eof
        .iter()
        .find(|r| r["type"] == "mouse.media.v1")
        .unwrap();
    assert_eq!(wav_eof["media"]["frames"], 4800);
    assert_eq!(wav_eof["stamp"]["available_ms"], 1180);

    // N6: out-of-range xrun frame_index (4801 > 4800) fails before stdout.
    let m_oob = json!({
        "schema": "mouse.acoustic.recording.v1",
        "label": "oob_xrun",
        "audio_file": "audio.wav",
        "telemetry_file": "telemetry.ndjson",
        "clock": {
            "domain": "pi_clock_monotonic",
            "moused_epoch_mono_ns": epoch_ns,
            "audio_start_mono_ns": audio_start_ns
        },
        "audio": {
            "sample_rate_hz": rate,
            "channels": 2,
            "frames": 4800,
            "xruns": 1,
            "xrun_events": [{"frame_index": 4801, "arrival_mono_ns": epoch_ns + 1_150_000_000}]
        }
    });
    da.write("manifest.json", serde_json::to_string(&m_oob).unwrap());
    let res_oob = run(&["sensors", "--acoustic", da.0.to_str().unwrap(), "--record"]);
    assert!(!res_oob.status.success());
    assert!(res_oob.stdout.is_empty());

    // N6: xruns=0 with non-empty xrun_events fails before stdout.
    let m_inconsistent = json!({
        "schema": "mouse.acoustic.recording.v1",
        "label": "inconsistent_xruns",
        "audio_file": "audio.wav",
        "telemetry_file": "telemetry.ndjson",
        "clock": {
            "domain": "pi_clock_monotonic",
            "moused_epoch_mono_ns": epoch_ns,
            "audio_start_mono_ns": audio_start_ns
        },
        "audio": {
            "sample_rate_hz": rate,
            "channels": 2,
            "frames": 4800,
            "xruns": 0,
            "xrun_events": [{"frame_index": 1024, "arrival_mono_ns": epoch_ns + 1_120_000_000}]
        }
    });
    da.write(
        "manifest.json",
        serde_json::to_string(&m_inconsistent).unwrap(),
    );
    let res_inc = run(&["sensors", "--acoustic", da.0.to_str().unwrap(), "--record"]);
    assert!(!res_inc.status.success());
    assert!(res_inc.stdout.is_empty());

    // N1 follow-up: nested IMU packet error on line 2 (after valid line 1) fails with zero stdout and reports line 2.
    let clean_manifest = json!({
        "schema": "mouse.acoustic.recording.v1",
        "label": "nested_val",
        "audio_file": "audio.wav",
        "telemetry_file": "telemetry.ndjson",
        "clock": {
            "domain": "pi_clock_monotonic",
            "moused_epoch_mono_ns": epoch_ns,
            "audio_start_mono_ns": audio_start_ns
        },
        "audio": {"sample_rate_hz": rate, "channels": 2, "frames": 4800}
    });
    da.write(
        "manifest.json",
        serde_json::to_string(&clean_manifest).unwrap(),
    );
    da.write(
        "telemetry.ndjson",
        format!(
            "{}\n{}\n",
            json!({"kind": "stream_event", "arrival_mono_ns": epoch_ns + 990_000_000, "event": mk_tel(990, r#"{"seq":1,"gx":1,"gy":2}"#)}),
            json!({"kind": "stream_event", "arrival_mono_ns": epoch_ns + 995_000_000, "event": mk_tel(995, r#"{"gx":1}"#)}),
        ),
    );
    let res_partial_gyro = run(&["sensors", "--acoustic", da.0.to_str().unwrap(), "--record"]);
    assert!(!res_partial_gyro.status.success());
    assert!(res_partial_gyro.stdout.is_empty());
    let stderr_gyro = String::from_utf8_lossy(&res_partial_gyro.stderr);
    assert!(stderr_gyro.contains("telemetry.ndjson"));
    assert!(stderr_gyro.contains("line 2"));
    assert!(stderr_gyro.contains("partial gyro"));
    let res_partial_ndjson = run(&["sensors", "--acoustic", da.0.to_str().unwrap(), "--ndjson"]);
    assert!(!res_partial_ndjson.status.success());
    assert!(res_partial_ndjson.stdout.is_empty());

    // N1 follow-up: duplicate IMU hardware sequence on line 2 fails with zero stdout and reports line 2.
    da.write(
        "telemetry.ndjson",
        format!(
            "{}\n{}\n",
            json!({"kind": "stream_event", "arrival_mono_ns": epoch_ns + 990_000_000, "event": mk_tel(990, r#"{"seq":5}"#)}),
            json!({"kind": "stream_event", "arrival_mono_ns": epoch_ns + 995_000_000, "event": mk_tel(995, r#"{"seq":5}"#)}),
        ),
    );
    let res_dup_imu = run(&["sensors", "--acoustic", da.0.to_str().unwrap(), "--record"]);
    assert!(!res_dup_imu.status.success());
    assert!(res_dup_imu.stdout.is_empty());
    let stderr_imu = String::from_utf8_lossy(&res_dup_imu.stderr);
    assert!(stderr_imu.contains("line 2"));

    // N1 follow-up: duplicate laser scan sequence on line 2 fails with zero stdout and reports line 2.
    let mut scan1 = laser();
    scan1["seq"] = json!(7);
    scan1["mono_ms"] = json!(990);
    let mut scan2 = laser();
    scan2["seq"] = json!(7);
    scan2["mono_ms"] = json!(995);
    da.write(
        "telemetry.ndjson",
        format!(
            "{}\n{}\n",
            json!({"kind": "stream_event", "arrival_mono_ns": epoch_ns + 990_000_000, "event": scan1}),
            json!({"kind": "stream_event", "arrival_mono_ns": epoch_ns + 995_000_000, "event": scan2}),
        ),
    );
    let res_dup_scan = run(&["sensors", "--acoustic", da.0.to_str().unwrap(), "--record"]);
    assert!(!res_dup_scan.status.success());
    assert!(res_dup_scan.stdout.is_empty());
    let stderr_scan = String::from_utf8_lossy(&res_dup_scan.stderr);
    assert!(stderr_scan.contains("line 2"));

    // N7: zero-based hardware IMU sequences [0, 1] remain accepted across adapters.
    da.write(
        "telemetry.ndjson",
        format!(
            "{}\n{}\n",
            json!({"kind": "stream_event", "arrival_mono_ns": epoch_ns + 990_000_000, "event": mk_tel(990, r#"{"seq":0}"#)}),
            json!({"kind": "stream_event", "arrival_mono_ns": epoch_ns + 995_000_000, "event": mk_tel(995, r#"{"seq":1}"#)}),
        ),
    );
    let r_zero = rows(&["sensors", "--acoustic", da.0.to_str().unwrap(), "--ndjson"]);
    let imu_seqs: Vec<_> = r_zero
        .iter()
        .filter(|r| r["type"] == "mouse.imu.v1")
        .map(|r| r["stamp"]["seq"].as_u64().unwrap())
        .collect();
    assert_eq!(imu_seqs, vec![0, 1]);

    // B5/N6: Clean pre-epoch window 0 (right-only) must lock Auto channel to right(auto)
    // for all subsequent post-epoch windows (left-only -> -120 dBFS on right(auto)).
    let mut pre_samples = Vec::with_capacity(3072);
    for i in 0..3072 {
        let t = i as f64 / f64::from(rate);
        let s = (10_000.0 * (2.0 * std::f64::consts::PI * 1_000.0 * t).sin()).round() as i16;
        if i < 1024 {
            pre_samples.push((0, s));
        } else {
            pre_samples.push((s, 0));
        }
    }
    let d_pre = Fixture::new("b5_pre_epoch_cal");
    d_pre.write("audio.wav", synthetic_wav_pcm16_stereo(rate, &pre_samples));
    d_pre.write("telemetry.ndjson", "");
    d_pre.write(
        "manifest.json",
        serde_json::to_string(&json!({
            "schema": "mouse.acoustic.recording.v1",
            "label": "pre_epoch_cal",
            "audio_file": "audio.wav",
            "telemetry_file": "telemetry.ndjson",
            "clock": {
                "domain": "pi_clock_monotonic",
                "moused_epoch_mono_ns": epoch_ns + 30_000_000,
                "audio_start_mono_ns": epoch_ns
            },
            "audio": {"device": "hw:CARD=Camera,DEV=0", "card": "Camera", "sample_rate_hz": rate, "channels": 2, "frames": 3072}
        }))
        .unwrap(),
    );
    let r_pre = rows(&[
        "sensors",
        "--acoustic",
        d_pre.0.to_str().unwrap(),
        "--ndjson",
    ]);
    let ac_pre: Vec<_> = r_pre
        .iter()
        .filter(|r| r["type"] == "mouse.acoustic.features.v1")
        .collect();
    assert_eq!(ac_pre.len(), 2);
    assert_eq!(
        ac_pre[0]["stamp"]["calibration"],
        "48000hz_right(auto)_n1024_h1024"
    );
    assert_eq!(ac_pre[0]["acoustic"]["analysis_channel"], "right(auto)");
    assert!(ac_pre[0]["acoustic"]["rms_dbfs"].as_f64().unwrap() <= -119.0);
}

#[test]
fn synthetic_terrain_distinguishes_edges_boxes_and_missing_support() {
    for (scene, expected) in [
        ("hardwood", "level"),
        ("carpet", "level"),
        ("edge", "lateral"),
        ("crossing", "transverse"),
        ("descent", "transverse"),
        ("diagonal", "oblique"),
        ("diagonal-down", "oblique"),
        ("box", "raised"),
        ("box-beyond", "raised"),
        ("diagonal-box", "raised"),
        ("slope", "cross_slope"),
        ("step", "raised"),
        ("drop", "missing"),
    ] {
        let result: Value =
            serde_json::from_str(&output(&["sensors", "--terrain", "--scene", scene])).unwrap();
        let s = &result["summary"];
        assert_eq!(s["finding"], expected, "{scene}: {s}");
        if let Some(height) = s["delta_mm"].as_f64() {
            assert_eq!(height > 0., !matches!(scene, "descent" | "diagonal-down"));
        }
        if scene == "box" {
            assert_eq!(s["low"], 6);
            assert!(s["nearest_low_mm"].is_array());
        }
    }
    let points = rows(&[
        "sensors",
        "--terrain",
        "--scene",
        "crossing",
        "--position",
        "35",
        "--ndjson",
    ]);
    assert_eq!(points.len(), 9);
    assert!(points[..8].iter().all(|p| p["observation"].is_null()));
    assert!((points[8]["summary"]["tilt"]["pitch_deg"].as_f64().unwrap() - 5.886).abs() < 0.01);
    assert_eq!(points[8]["summary"]["finding"], "level");
}

#[test]
fn imu_study_uses_only_earlier_packets_and_retains_the_baseline() {
    let dir = Fixture::new("imu-study");
    let folder = dir.0.to_str().unwrap();
    let g = |v: [i32; 3]| json!({"mean_counts":v,"samples":60,"rms_fraction":0.01});
    let refs = |z| json!({"level":g([0,0,z]),"front_up":g([800,0,z-35]),"left_up":g([0,625,z-24])});
    let config = dir.write(
        "study.json",
        json!({
            "schema":"mouse.imu.study.v1","reference":refs(8200),"high":refs(8900),
            "high_offset_counts":[0,0,700]
        })
        .to_string(),
    );
    let reference = dir.write("reference.json", refs(8200).to_string());
    let mut stream = String::new();
    let mut depths = String::new();
    let mut grid = [[4000; 8]; 8];
    for row in &mut grid[4..=5] {
        row[3..=4].fill(300);
    }
    for i in 0..120 {
        let z = if i < 60 { 8900 } else { 8200 };
        let mut t = tel();
        t["mono_ms"] = json!(i * 50);
        t["raw_esp32"] = json!(
            json!({"T":1001,"fw":7,"seq":i,"ms":i*50,"ax":i%2,"ay":0,"az":z,
            "L":0,"R":0,"pl":0,"pr":0,"el":30,"er":40,"stall":0,"gx":1,"gy":-2,"gz":-25})
            .to_string()
        );
        stream += &format!("{t}\n");
        if i == 3 {
            stream += &format!("{}\n", laser());
        }
        let d = json!({"raw_mm":grid,"estimated_moused_receipt_ms":i*50,"frame":i});
        depths += &format!("{d}\n");
    }
    dir.write("tof.ndjson", depths);
    let path = dir.write("stream.ndjson", &stream);
    let study = || rows(&["sensors", "--imu-study", &config, "--capture", folder]);
    let all = study();
    let base = rows(&[
        "sensors",
        "--terrain",
        "--capture",
        folder,
        "--calibration",
        &reference,
        "--ndjson",
    ]);
    assert_eq!(base.len(), 120);
    assert_eq!(base.len(), all.len());
    for (trial, prior) in all.iter().zip(&base) {
        assert_eq!(trial["cursor"], prior["cursor"]);
        assert_eq!(trial["raw_low"], prior["summary"]["low"]);
        assert_eq!(trial["baseline"]["finding"], prior["summary"]["finding"]);
        assert_eq!(trial["baseline"]["tilt"], prior["summary"]["tilt"]);
    }
    // Depth wins receipt ties. The packet at 2350 ms only affects later frames.
    assert!(all[47]["direction"].is_null());
    assert_eq!(all[48]["status"]["profile"], "high");
    assert_eq!(all[48]["baseline"]["finding"], "untrusted_tilt");
    assert!(all[48]["raw_low"].as_u64().unwrap() > 0);
    assert_eq!(all[48]["direction"]["low_above_band"], all[48]["raw_low"]);
    assert_eq!(all[48]["offset"]["low_above_band"], all[48]["raw_low"]);
    assert!(all[61]["direction"].is_null());
    assert_eq!(all[108]["status"]["profile"], "reference");
    assert_eq!(all[108]["baseline"], all[108]["direction"]);
    let clips = rows(&["sensors", "--imu-flight", &config, &path]);
    assert_eq!(clips.len(), 1);
    assert_eq!(clips[0]["changes"][0]["current"], "reference");
    assert_eq!(clips[0]["records"].as_array().unwrap().len(), 120);
    assert_eq!(clips[0]["truncated"], true);
    dir.write(
        "stream.ndjson",
        stream.lines().take(61).collect::<Vec<_>>().join("\n"),
    );
    assert_eq!(study()[..=60], all[..=60]);
    assert!(rows(&["sensors", "--imu-flight", &config, &path]).is_empty());
    assert!(
        !run(&["sensors", "--imu-flight", &reference, &path])
            .status
            .success()
    );
}

#[test]
fn fit_parked_references_and_replay_the_same_depth_decision() {
    let dir = Fixture::new("gravity");
    let mut refs = Vec::new();
    for (folder, [x, y, z]) in [
        ("level", [0, 0, 8200]),
        ("front", [700, 0, 8170]),
        ("left", [0, 500, 8185]),
    ] {
        let path = dir.0.join(folder);
        fs::create_dir(&path).unwrap();
        let mut stream = String::new();
        let mut depths = String::new();
        for i in 0..=32 {
            let ms = i * 50;
            let mut t = tel();
            t["mono_ms"] = json!(ms);
            t["raw_esp32"] = json!(json!({"seq":i,"ms":ms,"ax":x,"ay":y,"az":z+i%2}).to_string());
            stream += &format!("{t}\n");
            if i == 3 {
                stream += &format!("{}\n", laser());
            }
        }
        for i in 0..=24 {
            let d = json!({"frame":i,"estimated_moused_receipt_ms":66*i,"raw_mm":([[305;8];8])});
            depths += &format!("{d}\n");
        }
        fs::write(path.join("stream.ndjson"), stream).unwrap();
        fs::write(path.join("tof.ndjson"), depths).unwrap();
        refs.push(path.to_string_lossy().into_owned());
    }
    let fit = output(&[
        "sensors",
        "--calibrate-terrain",
        &refs[0],
        &refs[1],
        &refs[2],
    ]);
    let calib = dir.write("calibration.json", fit);
    let direct = output(&[
        "sensors",
        "--capture",
        &refs[1],
        "--terrain",
        "--calibration",
        &calib,
    ]);
    let decision: Value = serde_json::from_str(&direct).unwrap();
    assert!(decision["summary"]["tilt"]["pitch_deg"].as_f64().unwrap() > 4.);
    let events = dir.write(
        "sensors.ndjson",
        output(&["sensors", "--capture", &refs[1], "--record"]),
    );
    let track_rows = |opt, path| {
        rows(&[
            "sensors",
            opt,
            path,
            "--tracks",
            "--calibration",
            &calib,
            "--ndjson",
        ])
    };
    let tracked = track_rows("--capture", &refs[1]);
    assert_eq!(tracked, track_rows("--replay", &events));
    assert!(tracked.iter().any(|r| r["window"]["cursor"] == r["cursor"]));
    assert_eq!(
        direct,
        output(&[
            "sensors",
            "--replay",
            &events,
            "--terrain",
            "--calibration",
            &calib
        ])
    );
    assert!(
        !run(&[
            "sensors",
            "--calibrate-terrain",
            &refs[0],
            &refs[2],
            &refs[1]
        ])
        .status
        .success()
    );
}

#[test]
fn recheck_selects_before_the_hidden_world_and_waits_for_three_disjoint_bursts() {
    let out = output(&["sensors", "--recheck", "--trials", "4"]);
    let result: Value = serde_json::from_str(&out).unwrap();
    assert_eq!(result["schema"], "mouse.recheck.v1");
    assert_eq!(result["simulation_only"], true);
    let selected = &result["search"]["selected"];
    assert_eq!(selected["nominal"], true);
    let rows = result["results"].as_array().unwrap();
    assert_eq!(rows.len(), 16);
    for r in rows {
        let n = |k: &str| r["total"][k].as_u64().unwrap();
        assert_eq!(n("hits") + n("held") + n("retired"), 4);
        if r["world"] == "blackout" {
            assert_eq!(n("held"), 4);
            assert_eq!(r["turned_again"], 0);
        }
        if r["world"] == "present" {
            assert_eq!(n("retired"), 0);
        }
        if r["action"] != "selected" {
            assert_eq!(r["turned_again"], 0);
            continue;
        }
        assert_eq!(r["target"], selected["pose"]);
        if r["world"] == "present" {
            assert_eq!(n("hits"), 4);
        }
        if !r["world"].as_str().unwrap().starts_with("removed_") {
            continue;
        }
        let windows = r["example"]["first"]["windows"].as_array().unwrap();
        assert_eq!(windows.len(), 3);
        for (i, w) in windows.iter().enumerate() {
            let t = &w["tracks"][0];
            assert_eq!(t["id"], 1);
            assert_eq!(t["hits"], 1);
            assert_eq!(t["beyond_windows"], i + 1);
            assert_eq!(t["state"], if i < 2 { "recheck" } else { "retired" });
            assert_eq!(w["cursor"], w["window"]["cursor"]);
        }
    }
    for args in [
        ["--trials", "0"],
        ["--trials", "129"],
        ["--seed", "-2"],
        ["--capture", "unused"],
    ] {
        assert!(
            !run(&["sensors", "--recheck", args[0], args[1]])
                .status
                .success()
        );
    }
}

#[test]
fn recheck_report_embeds_the_seeded_simulation_without_external_resources() {
    let page = output(&[
        "sensors",
        "--recheck",
        "--seed",
        "3000",
        "--trials",
        "1",
        "--html",
    ]);
    assert!(page.contains("mouse.recheck.v1"));
    assert!(page.contains("\"seed\":3000"));
    assert!(
        !page.contains("__REPORT__") && !page.contains("https://") && !page.contains("http://")
    );
}

#[test]
fn depth_check_replays_only_distinct_parked_windows() {
    let tmp = Fixture::new("quick-depth");
    let window = |scene: &str| {
        rows(&["sensors", "--terrain", "--scene", scene, "--ndjson"])
            .pop()
            .unwrap()
    };
    let mut input = window("carpet");
    let check = |data: &[Value]| {
        let path = tmp.write(
            "check.ndjson",
            data.iter()
                .map(Value::to_string)
                .collect::<Vec<_>>()
                .join("\n"),
        );
        Command::new(env!("CARGO_BIN_EXE_mouse"))
            .args(["depth-check", "--replay", &path, "--json"])
            .env("MOUSE_ROVER", "invalid.invalid")
            .output()
            .unwrap()
    };
    let report = |data: &[Value]| {
        let out = check(data);
        assert!(
            out.status.success(),
            "{}",
            String::from_utf8_lossy(&out.stderr)
        );
        serde_json::from_slice::<Value>(&out.stdout).unwrap()
    };
    let repeated = report(&vec![input.clone(); 4]);
    assert_eq!(repeated["windows"].as_array().unwrap().len(), 1);
    assert_eq!(repeated["floor_check"], "insufficient");
    let series = |sample: &Value| {
        (0..3)
            .map(|i| {
                let mut v = sample.clone();
                for path in [
                    "/stamp/seq",
                    "/observation/first_seq",
                    "/observation/last_seq",
                    "/summary/first_seq",
                    "/summary/last_seq",
                ] {
                    let f = v.pointer_mut(path).unwrap();
                    *f = json!(f.as_u64().unwrap() + 9 * i);
                }
                for path in [
                    "/stamp/captured_ms",
                    "/stamp/available_ms",
                    "/decision_ms",
                    "/observation/first_ms",
                    "/observation/last_ms",
                ] {
                    let f = v.pointer_mut(path).unwrap();
                    *f = json!(f.as_u64().unwrap() + 600 * i);
                }
                v
            })
            .collect::<Vec<_>>()
    };
    let ok = report(&series(&input));
    assert_eq!(ok["floor_check"], "consistent");
    assert!(ok["measured_drop_mm"].is_null());
    assert_eq!(report(&series(&window("box")))["floor_check"], "recheck");
    input["decision_ms"] = json!(1000);
    assert!(!check(&[input]).status.success());
}
