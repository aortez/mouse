use std::process::Command;

#[test]
fn reports_both_possible_results_for_each_screen_position() {
    let run = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args(["gym", "one-more-scan"])
        .output()
        .unwrap();
    assert!(run.status.success());
    let table = String::from_utf8(run.stdout).unwrap();
    let rows: Vec<_> = table
        .lines()
        .skip(2)
        .map(|line| line.split_whitespace().collect::<Vec<_>>().join(" "))
        .collect();
    assert_eq!(
        rows,
        [
            "Left Present 0.60 m Unknown 0.72 m Unknown 1.44 m Occupied",
            "Left Absent 0.60 m Unknown 0.72 m Unknown 2.16 m Clear",
            "Right Present 0.60 m Unknown 1.44 m Occupied 0.72 m Unknown",
            "Right Absent 0.60 m Unknown 2.16 m Clear 0.72 m Unknown",
        ]
    );
}

#[test]
fn rejects_an_unknown_gym() {
    let run = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args(["gym", "no-such-gym"])
        .output()
        .unwrap();
    assert_eq!(run.status.code(), Some(2));
    assert!(String::from_utf8(run.stderr).unwrap().contains("Usage:"));
}

#[test]
fn two_boxes_simulates_both_faces_and_can_export_a_report() {
    let run = |args: &[&str]| {
        let result = Command::new(env!("CARGO_BIN_EXE_mouse"))
            .args(["gym", "two-boxes"])
            .args(args)
            .output()
            .unwrap();
        assert!(result.status.success());
        String::from_utf8(result.stdout).unwrap()
    };
    let table = run(&[]);
    assert!(table.contains("501 samples"));
    assert!(table.contains("48/48"));
    assert!(table.contains("21/21"));
    let page = run(&["--html"]);
    assert!(page.starts_with("<!doctype html>"));
    assert!(page.contains("recorded=false"));
    assert!(!page.contains("/* SCAN_DATA */"));
}

#[test]
fn replay_requires_a_complete_rotation() {
    let result = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args(["gym", "two-boxes", "--recording", "Cargo.toml"])
        .output()
        .unwrap();
    assert_eq!(result.status.code(), Some(2));
    assert!(
        String::from_utf8(result.stderr)
            .unwrap()
            .contains("no complete scans")
    );
}

#[test]
fn the_wall_measurement_requires_a_capture() {
    for args in [
        &["gym", "wall"][..],
        &["gym", "two-boxes", "--before", "previous.bin"][..],
        &[
            "gym",
            "wall",
            "--recording",
            "current.bin",
            "--turn-deg",
            "90",
        ][..],
        &[
            "gym",
            "two-boxes",
            "--before",
            "previous.bin",
            "--turn-deg",
            "90",
        ][..],
    ] {
        let run = Command::new(env!("CARGO_BIN_EXE_mouse"))
            .args(args)
            .output()
            .unwrap();
        assert_eq!(run.status.code(), Some(2));
        assert!(run.stdout.is_empty());
    }
}

fn crc8(bytes: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &byte in bytes {
        crc ^= byte;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 {
                (crc << 1) ^ 0x4d
            } else {
                crc << 1
            };
        }
    }
    crc
}

fn synthetic_wall_capture(wall_deg: f64, depth_mm: f64, slope_deg: f64) -> Vec<u8> {
    let slope = slope_deg.to_radians().tan();
    let mut out = Vec::new();
    for turn in 0..2 {
        for step in 0..36 {
            let start_deg = (step * 10) as f64;
            let end_deg = start_deg + 9.1667;
            let mut pkt = [0u8; 47];
            pkt[0] = 0x54;
            pkt[1] = 0x2c;
            pkt[2..4].copy_from_slice(&3600u16.to_le_bytes());
            pkt[4..6].copy_from_slice(&((start_deg * 100.0).round() as u16).to_le_bytes());
            for i in 0..12 {
                let raw = (start_deg + (end_deg - start_deg) * i as f64 / 11.0).rem_euclid(360.0);
                let rel = (raw - wall_deg + 180.0).rem_euclid(360.0) - 180.0;
                let range = if (-15.0..=15.0).contains(&rel) {
                    let (sin, cos) = rel.to_radians().sin_cos();
                    (depth_mm / (cos - slope * sin)).round() as u16
                } else {
                    1500
                };
                let pos = 6 + i * 3;
                pkt[pos..pos + 2].copy_from_slice(&range.to_le_bytes());
                pkt[pos + 2] = 200;
            }
            pkt[42..44].copy_from_slice(&((end_deg * 100.0).round() as u16).to_le_bytes());
            pkt[44..46].copy_from_slice(&((turn * 100 + step) as u16).to_le_bytes());
            pkt[46] = crc8(&pkt[..46]);
            out.extend_from_slice(&pkt);
        }
    }
    out
}

#[test]
fn wall_turn_estimates_yaw_and_exports_html() {
    let dir = std::env::temp_dir();
    let pid = std::process::id();
    let before = dir.join(format!("mouse-wall-before-{pid}.bin"));
    let after = dir.join(format!("mouse-wall-after-{pid}.bin"));
    std::fs::write(&before, synthetic_wall_capture(270.0, 940.0, 1.325)).unwrap();
    std::fs::write(&after, synthetic_wall_capture(180.0, 1000.0, -1.978)).unwrap();

    let text_run = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args(["gym", "wall", "--recording"])
        .arg(&after)
        .arg("--before")
        .arg(&before)
        .args(["--turn-deg", "90"])
        .output()
        .unwrap();
    assert!(text_run.status.success());
    let summary = String::from_utf8(text_run.stdout).unwrap();
    assert!(summary.contains("Estimated turn +86.7"), "{summary}");
    assert!(
        summary.contains("Perpendicular scanner-to-wall distance"),
        "{summary}"
    );

    let html_run = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args(["gym", "wall", "--recording"])
        .arg(&after)
        .arg("--before")
        .arg(&before)
        .args(["--turn-deg", "90", "--html"])
        .output()
        .unwrap();
    let _ = std::fs::remove_file(&before);
    let _ = std::fs::remove_file(&after);
    assert!(html_run.status.success());
    let page = String::from_utf8(html_run.stdout).unwrap();
    assert!(page.contains("turn:{nominal:90,yaw:86."));
    assert!(!page.contains("/* SCAN_DATA */"));
}

#[test]
fn map_runs_simulated_tour_and_fuses_recorded_stations() {
    let sim = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args(["gym", "map"])
        .output()
        .unwrap();
    assert!(sim.status.success());
    let table = String::from_utf8(sim.stdout).unwrap();
    assert!(table.contains("Occupancy Map — simulation"), "{table}");
    assert!(table.contains("Station 3 · Step left past box"), "{table}");

    let sim_html = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args(["gym", "map", "--html"])
        .output()
        .unwrap();
    assert!(sim_html.status.success());
    let html = String::from_utf8(sim_html.stdout).unwrap();
    assert!(html.contains("recorded=false"));
    assert!(!html.contains("/* MAP_DATA */"));

    let dir = std::env::temp_dir();
    let pid = std::process::id();
    let s1 = dir.join(format!("mouse-map-s1-{pid}.bin"));
    let s2 = dir.join(format!("mouse-map-s2-{pid}.bin"));
    std::fs::write(&s1, synthetic_wall_capture(270.0, 942.0, 0.0)).unwrap();
    std::fs::write(&s2, synthetic_wall_capture(180.0, 1000.0, 0.0)).unwrap();

    let s1_arg = format!("{}@0,0,0", s1.display());
    let s2_arg = format!("{}@0,0,90", s2.display());
    let fused = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args(["gym", "map", "--station", &s1_arg, "--station", &s2_arg])
        .output()
        .unwrap();
    let _ = std::fs::remove_file(&s1);
    let _ = std::fs::remove_file(&s2);
    assert!(fused.status.success());
    let fused_out = String::from_utf8(fused.stdout).unwrap();
    assert!(
        fused_out.contains("Occupancy Map — recording"),
        "{fused_out}"
    );
    assert!(fused_out.contains("(+0.00, +0.00, +90.0°)"), "{fused_out}");
}

#[test]
fn explore_compares_geometry_and_nearest_policies() {
    let run = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args(["gym", "explore", "--stops", "3"])
        .output()
        .unwrap();
    assert!(run.status.success());
    let text = String::from_utf8(run.stdout).unwrap();
    assert!(
        text.contains("Frontier Exploration Benchmark — 3 stops"),
        "{text}"
    );
    assert!(
        text.contains("Benchmark 1: Ideal Viewpoint Selection"),
        "{text}"
    );
    assert!(
        text.contains("Benchmark 2: Closed-Loop Navigation"),
        "{text}"
    );
    assert!(text.contains("Policy: Geometry"), "{text}");
    assert!(text.contains("Policy: Nearest"), "{text}");
    assert!(text.contains("0 false-free"), "{text}");
    assert!(text.contains("0 contacts"), "{text}");

    // Equal travel-budget closed-loop benchmark (--mode drive --budget-m 1.6).
    let budgeted = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args([
            "gym",
            "explore",
            "--mode",
            "drive",
            "--stops",
            "6",
            "--budget-m",
            "1.6",
        ])
        .output()
        .unwrap();
    assert!(budgeted.status.success());
    let btext = String::from_utf8(budgeted.stdout).unwrap();
    assert!(btext.contains("travel budget 1.60 m"), "{btext}");
    assert!(btext.contains("0 false-free"), "{btext}");

    // Multi-room layout comparing Scripted vs Learned (111-float MLP) closed-loop controllers.
    let learned = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args([
            "gym",
            "explore",
            "--layout",
            "crossroads",
            "--mode",
            "drive",
            "--controller",
            "both",
            "--stops",
            "3",
        ])
        .output()
        .unwrap();
    assert!(learned.status.success());
    let ltext = String::from_utf8(learned.stdout).unwrap();
    assert!(ltext.contains("[Crossroads]"), "{ltext}");
    assert!(ltext.contains("Controller: Scripted"), "{ltext}");
    assert!(ltext.contains("Controller: Learned (MLP)"), "{ltext}");
    assert!(ltext.contains("0 false-free · 0 contacts"), "{ltext}");
}

#[test]
fn supervisor_runs_without_hardware_and_rejects_partial_recordings() {
    let gym = |args: &[&str]| {
        Command::new(env!("CARGO_BIN_EXE_mouse"))
            .args(["gym", "supervisor"])
            .args(args)
            .output()
            .unwrap()
    };
    let first = gym(&["--json"]);
    assert!(first.status.success());
    assert_eq!(first.stdout, gym(&["--json"]).stdout);
    let cases: Vec<serde_json::Value> = serde_json::from_slice(&first.stdout).unwrap();
    assert_eq!(cases.len(), 10);
    assert!(cases.iter().all(|c| c["passed"] == true));
    let stale = cases
        .iter()
        .find(|c| c["scenario"] == "old-session")
        .unwrap();
    assert_eq!(stale["forward_ms"], serde_json::json!([]));
    for args in [&["--recording", "."][..], &["--drive"], &["--recording"]] {
        assert_eq!(gym(args).status.code(), Some(2));
    }
}

#[test]
fn stress_benchmarks_scripted_and_learned_under_sim_to_real_perturbations() {
    let run = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args([
            "gym",
            "stress",
            "--scenario",
            "sim-to-real",
            "--layout",
            "two-boxes",
            "--controller",
            "both",
            "--seeds",
            "1",
            "--time-s",
            "15",
            "--detail",
        ])
        .output()
        .unwrap();
    assert!(
        run.status.success(),
        "{}",
        String::from_utf8_lossy(&run.stderr)
    );
    let text = String::from_utf8(run.stdout).unwrap();
    assert!(
        text.contains("Sim-to-Real Robustness Stress Suite"),
        "{text}"
    );
    assert!(text.contains("Combined sim-to-real"), "{text}");
    assert!(text.contains("Scripted"), "{text}");
    assert!(text.contains("Learned (MLP)"), "{text}");

    let json_run = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args([
            "gym",
            "stress",
            "--scenario",
            "nominal",
            "--layout",
            "crossroads",
            "--controller",
            "learned",
            "--seeds",
            "1",
            "--time-s",
            "12",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(json_run.status.success());
    let rows: serde_json::Value = serde_json::from_slice(&json_run.stdout).unwrap();
    assert_eq!(rows.as_array().unwrap().len(), 1);
    assert_eq!(rows[0]["scenario"], "nominal");
    assert_eq!(rows[0]["layout"], "crossroads");
    assert_eq!(rows[0]["wall_contacts"], 0);
}

#[test]
fn align_recovers_pose_in_simulation_and_rejects_single_station() {
    let run = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args(["gym", "align", "--json"])
        .output()
        .unwrap();
    assert!(
        run.status.success(),
        "{}",
        String::from_utf8_lossy(&run.stderr)
    );
    let rows: serde_json::Value = serde_json::from_slice(&run.stdout).unwrap();
    let arr = rows.as_array().unwrap();
    assert_eq!(arr.len(), 3);
    assert_eq!(arr[1]["accepted"], true);
    assert!(arr[1]["truth_err_mm"].as_f64().unwrap() < 30.0);
    assert!(arr[1]["truth_err_deg"].as_f64().unwrap() < 1.5);
    assert_eq!(arr[2]["accepted"], true);
    assert!(arr[2]["truth_err_mm"].as_f64().unwrap() < 35.0);
    assert!(arr[2]["truth_err_deg"].as_f64().unwrap() < 1.5);

    let bad = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args(["gym", "align", "--station", "only-one.bin"])
        .output()
        .unwrap();
    assert_eq!(bad.status.code(), Some(2));
}

#[test]
fn step_executes_supervised_moves_and_scan_alignment_controls_drift() {
    let aligned = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args([
            "gym",
            "step",
            "--layout",
            "two-boxes",
            "--scenario",
            "drive-bias",
            "--move",
            "pivot:85",
            "--move",
            "forward:0.20",
            "--move",
            "forward:0.20",
            "--move",
            "pivot:-45",
            "--move",
            "forward:0.20",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        aligned.status.success(),
        "{}",
        String::from_utf8_lossy(&aligned.stderr)
    );
    let a: serde_json::Value = serde_json::from_slice(&aligned.stdout).unwrap();
    assert_eq!(a["wall_contacts"], 0);
    assert_eq!(a["steps_run"], 5);
    assert!(
        a["final_pose_err_mm"].as_f64().unwrap() < 45.0,
        "expected tight aligned pose error, got {a}"
    );
    assert!(
        a["final_pose_err_deg"].as_f64().unwrap() < 2.5,
        "expected tight aligned yaw error, got {a}"
    );

    // Out-of-bounds single-step move must be rejected with exit code 2.
    let bad = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args(["gym", "step", "--move", "forward:0.50"])
        .output()
        .unwrap();
    assert_eq!(bad.status.code(), Some(2));
}

#[test]
fn trace_analyzes_recorded_step_json_and_flags_unsettled_chatter() {
    let dir = std::env::temp_dir().join(format!("mouse-cli-trace-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let ok_path = dir.join("ok-step.json");
    let bad_path = dir.join("chatter-step.json");
    let base = 50_000_000u64;
    let ok_payload = serde_json::json!({
        "move": "forward:0.15",
        "enabled": true,
        "stop_reason": "target_reached",
        "events": [
            {"us": base, "kind": "rx", "raw": "{\"T\":1001,\"L\":0,\"R\":0,\"ax\":0,\"ay\":0,\"az\":8700,\"gx\":0,\"gy\":0,\"gz\":-10,\"mx\":0,\"my\":0,\"mz\":0,\"odl\":0,\"odr\":0,\"v\":1130}\r\n"},
            {"us": base + 50_000, "kind": "tx", "raw": "{\"T\":1,\"L\":0.16,\"R\":0.16}\n"},
            {"us": base + 100_000, "kind": "rx", "raw": "{\"T\":1001,\"L\":0.12,\"R\":0.00,\"ax\":0,\"ay\":0,\"az\":8700,\"gx\":0,\"gy\":0,\"gz\":-10,\"mx\":0,\"my\":0,\"mz\":0,\"odl\":1,\"odr\":0,\"v\":1130}\r\n"},
            {"us": base + 250_000, "kind": "rx", "raw": "{\"T\":1001,\"L\":0.16,\"R\":0.16,\"ax\":0,\"ay\":0,\"az\":8700,\"gx\":0,\"gy\":0,\"gz\":-10,\"mx\":0,\"my\":0,\"mz\":0,\"odl\":3,\"odr\":1,\"v\":1130}\r\n"},
            {"us": base + 300_000, "kind": "tx", "raw": "{\"T\":1,\"L\":0.0,\"R\":0.0}\n"},
            {"us": base + 350_000, "kind": "post_rx", "raw": "{\"T\":1001,\"L\":0,\"R\":0,\"ax\":0,\"ay\":0,\"az\":8700,\"gx\":0,\"gy\":0,\"gz\":-10,\"mx\":0,\"my\":0,\"mz\":0,\"odl\":4,\"odr\":2,\"v\":1130}\r\n"},
            {"us": base + 400_000, "kind": "post_rx", "raw": "{\"T\":1001,\"L\":0,\"R\":0,\"ax\":0,\"ay\":0,\"az\":8700,\"gx\":0,\"gy\":0,\"gz\":-10,\"mx\":0,\"my\":0,\"mz\":0,\"odl\":4,\"odr\":2,\"v\":1130}\r\n"},
            {"us": base + 450_000, "kind": "post_rx", "raw": "{\"T\":1001,\"L\":0,\"R\":0,\"ax\":0,\"ay\":0,\"az\":8700,\"gx\":0,\"gy\":0,\"gz\":-10,\"mx\":0,\"my\":0,\"mz\":0,\"odl\":4,\"odr\":2,\"v\":1130}\r\n"},
            {"us": base + 500_000, "kind": "post_rx", "raw": "{\"T\":1001,\"L\":0,\"R\":0,\"ax\":0,\"ay\":0,\"az\":8700,\"gx\":0,\"gy\":0,\"gz\":-10,\"mx\":0,\"my\":0,\"mz\":0,\"odl\":4,\"odr\":2,\"v\":1130}\r\n"},
            {"us": base + 550_000, "kind": "post_rx", "raw": "{\"T\":1001,\"L\":0,\"R\":0,\"ax\":0,\"ay\":0,\"az\":8700,\"gx\":0,\"gy\":0,\"gz\":-10,\"mx\":0,\"my\":0,\"mz\":0,\"odl\":4,\"odr\":2,\"v\":1130}\r\n"}
        ]
    });
    let chatter_payload = serde_json::json!({
        "move": "pivot:-45",
        "enabled": true,
        "stop_reason": "target_reached",
        "events": [
            {"us": base, "kind": "rx", "raw": "{\"T\":1001,\"L\":0,\"R\":0,\"ax\":0,\"ay\":0,\"az\":8700,\"gx\":0,\"gy\":0,\"gz\":-10,\"mx\":0,\"my\":0,\"mz\":0,\"odl\":0,\"odr\":0,\"v\":1130}\r\n"},
            {"us": base + 50_000, "kind": "tx", "raw": "{\"T\":1,\"L\":-0.15,\"R\":0.15}\n"},
            {"us": base + 150_000, "kind": "tx", "raw": "{\"T\":1,\"L\":0.0,\"R\":0.0}\n"},
            {"us": base + 200_000, "kind": "post_rx", "raw": "{\"T\":1001,\"L\":-0.0299,\"R\":0,\"ax\":0,\"ay\":0,\"az\":8700,\"gx\":0,\"gy\":0,\"gz\":-10,\"mx\":0,\"my\":0,\"mz\":0,\"odl\":-1,\"odr\":1,\"v\":1130}\r\n"},
            {"us": base + 250_000, "kind": "post_rx", "raw": "{\"T\":1001,\"L\":0,\"R\":0,\"ax\":0,\"ay\":0,\"az\":8700,\"gx\":0,\"gy\":0,\"gz\":-10,\"mx\":0,\"my\":0,\"mz\":0,\"odl\":-1,\"odr\":1,\"v\":1130}\r\n"}
        ]
    });
    std::fs::write(&ok_path, ok_payload.to_string()).unwrap();
    std::fs::write(&bad_path, chatter_payload.to_string()).unwrap();

    let out = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args([
            "gym",
            "trace",
            ok_path.to_str().unwrap(),
            bad_path.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    let _ = std::fs::remove_dir_all(&dir);
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let rows: Vec<serde_json::Value> = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(rows.len(), 2);
    assert_eq!(rows[0]["metrics"]["settled_at_rest"], true);
    assert_eq!(rows[0]["metrics"]["breakaway_asymmetry_ms"], 150.0);
    assert_eq!(rows[1]["metrics"]["settled_at_rest"], false);
}

#[test]
fn longitudinal_sim_and_trace_replay_score_start_stop_and_estop() {
    let sim = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args([
            "gym",
            "longitudinal",
            "--sim",
            "emergency-stop",
            "--surface",
            "carpet",
            "--catalog",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        sim.status.success(),
        "{}",
        String::from_utf8_lossy(&sim.stderr)
    );
    let report: serde_json::Value = serde_json::from_slice(&sim.stdout).unwrap();
    let trials = report["trials"].as_array().unwrap();
    assert_eq!(trials.len(), 3);
    for t in trials {
        assert_eq!(t["case"], "emergency-stop");
        assert_eq!(t["original_stop_reason"], "operator_stop");
        assert_eq!(t["aborted"], false);
        assert_eq!(t["emergency_stop"]["smoothing_delayed_estop"], false);
        assert_eq!(t["emergency_stop"]["nonzero_cmds_after_request"], 0);
        assert_eq!(t["emergency_stop"]["triggered_before_normal_decel"], true);
        assert!(t["emergency_stop"]["request_to_cmd_ms"].as_f64().unwrap() <= 1.0);
        assert!(t["emergency_stop"]["request_to_uart_ms"].as_f64().unwrap() <= 2.0);
    }

    // Verify trace replay flags smoothing-delayed E-stop when a non-zero command follows stop_request.
    let dir = std::env::temp_dir().join(format!("mouse-cli-longit-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let bad_path = dir.join("delayed-estop.json");
    let base = 10_000_000u64;
    let payload = serde_json::json!({
        "move": "forward:0.40@0.16",
        "case": "emergency-stop",
        "surface": "carpet",
        "requested_distance_m": 0.40,
        "requested_speed_mps": 0.16,
        "moused_version": "0.1.0",
        "esp32_fw": 7,
        "enabled": true,
        "stop_reason": "operator_stop",
        "events": [
            {"us": base, "kind": "rx", "raw": "{\"T\":1001,\"L\":0,\"R\":0,\"odl\":0,\"odr\":0,\"el\":0,\"er\":0,\"gz\":-12,\"v\":1180,\"fw\":7}\r\n"},
            {"us": base + 50_000, "kind": "tx", "raw": "{\"T\":1,\"L\":0.160,\"R\":0.160}\n"},
            {"us": base + 200_000, "kind": "rx", "raw": "{\"T\":1001,\"L\":0.160,\"R\":0.160,\"odl\":3,\"odr\":3,\"el\":250,\"er\":250,\"gz\":-12,\"v\":1180,\"fw\":7}\r\n"},
            {"us": base + 210_000, "kind": "stop_request", "raw": "operator_stop"},
            {"us": base + 220_000, "kind": "tx", "raw": "{\"T\":1,\"L\":0.080,\"R\":0.080}\n"},
            {"us": base + 260_000, "kind": "tx", "raw": "{\"T\":1,\"L\":0.000,\"R\":0.000}\n"},
            {"us": base + 310_000, "kind": "post_rx", "raw": "{\"T\":1001,\"L\":0,\"R\":0,\"odl\":4,\"odr\":4,\"el\":330,\"er\":330,\"gz\":-12,\"v\":1180,\"fw\":7}\r\n"},
            {"us": base + 360_000, "kind": "post_rx", "raw": "{\"T\":1001,\"L\":0,\"R\":0,\"odl\":4,\"odr\":4,\"el\":330,\"er\":330,\"gz\":-12,\"v\":1180,\"fw\":7}\r\n"},
            {"us": base + 410_000, "kind": "post_rx", "raw": "{\"T\":1001,\"L\":0,\"R\":0,\"odl\":4,\"odr\":4,\"el\":330,\"er\":330,\"gz\":-12,\"v\":1180,\"fw\":7}\r\n"},
            {"us": base + 460_000, "kind": "post_rx", "raw": "{\"T\":1001,\"L\":0,\"R\":0,\"odl\":4,\"odr\":4,\"el\":330,\"er\":330,\"gz\":-12,\"v\":1180,\"fw\":7}\r\n"},
            {"us": base + 510_000, "kind": "post_rx", "raw": "{\"T\":1001,\"L\":0,\"R\":0,\"odl\":4,\"odr\":4,\"el\":330,\"er\":330,\"gz\":-12,\"v\":1180,\"fw\":7}\r\n"}
        ]
    });
    std::fs::write(&bad_path, payload.to_string()).unwrap();

    let replay = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args([
            "gym",
            "longitudinal",
            "--trace",
            bad_path.to_str().unwrap(),
            "--catalog",
            "--json",
        ])
        .output()
        .unwrap();
    let _ = std::fs::remove_dir_all(&dir);
    assert!(
        replay.status.success(),
        "{}",
        String::from_utf8_lossy(&replay.stderr)
    );
    let rep: serde_json::Value = serde_json::from_slice(&replay.stdout).unwrap();
    let t = &rep["trials"][0];
    assert_eq!(t["emergency_stop"]["nonzero_cmds_after_request"], 1);
    assert_eq!(t["emergency_stop"]["smoothing_delayed_estop"], true);
    assert!(
        rep["catalog"]
            .as_array()
            .unwrap()
            .iter()
            .any(|c| c["surface"] == "hard-floor" && c["status"] == "unknown")
    );
}

#[test]
fn effectiveness_sim_and_trace_replay_validate_faults_controls_and_lead_time() {
    let sim = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args(["gym", "effectiveness", "--sim", "--json"])
        .output()
        .unwrap();
    assert!(
        sim.status.success(),
        "{}",
        String::from_utf8_lossy(&sim.stderr)
    );
    let out: serde_json::Value = serde_json::from_slice(&sim.stdout).unwrap();
    assert_eq!(out["sim"]["all_passed"], true);
    assert_eq!(out["sim"]["missed_events"], 0);
    assert_eq!(out["sim"]["false_alarms"], 0);
    assert_eq!(out["sim"]["cases_total"], 17);

    // Synthetic trace with frozen left encoder followed by a late corrective pivot at 1500 ms.
    let dir = std::env::temp_dir().join(format!("mouse-eff-cli-test-{}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    let trace_path = dir.join("last_trace.json");
    let mut events = vec![serde_json::json!({
        "us": 1_000_000_u64,
        "kind": "rx",
        "raw": "{\"T\":1001,\"L\":0,\"R\":0,\"odl\":0,\"odr\":0,\"el\":100,\"er\":100,\"pl\":0,\"pr\":0,\"gz\":0,\"v\":1180,\"fw\":7,\"ms\":1000}\r\n"
    })];
    let mut er = 100_i64;
    for step in 0..=36_u64 {
        let dt_ms = step * 50;
        let us = 1_000_000 + dt_ms * 1000;
        let (cl, cr) = if dt_ms >= 1_500 {
            (-0.10, 0.10)
        } else {
            (0.025, 0.18)
        };
        events.push(serde_json::json!({
            "us": us,
            "kind": "tx",
            "raw": format!("{{\"T\":1,\"L\":{cl:.3},\"R\":{cr:.3}}}\n"),
        }));
        er += (cr * 0.05 / (std::f64::consts::PI * 0.08 / 2100.0)).round() as i64;
        events.push(serde_json::json!({
            "us": us + 20_000,
            "kind": "rx",
            "raw": format!(
                "{{\"T\":1001,\"L\":0,\"R\":{cr:.3},\"odl\":1,\"odr\":2,\"el\":100,\"er\":{er},\"pl\":0,\"pr\":140,\"gz\":-150,\"v\":1180,\"fw\":7,\"ms\":{}}}\r\n",
                1000 + dt_ms + 20
            ),
        }));
    }
    let payload = serde_json::json!({
        "move": "path:test",
        "stop_reason": "duration_limit",
        "events": events,
    });
    std::fs::write(&trace_path, payload.to_string()).unwrap();

    let replay = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args([
            "gym",
            "effectiveness",
            "--replay",
            trace_path.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    let _ = std::fs::remove_dir_all(&dir);
    assert!(
        replay.status.success(),
        "{}",
        String::from_utf8_lossy(&replay.stderr)
    );
    let rep: serde_json::Value = serde_json::from_slice(&replay.stdout).unwrap();
    let r = &rep["replays"][0]["report"];
    assert_eq!(r["protective_stop_triggered"], true);
    assert_eq!(r["events"][0]["kind"], "no_encoder_progress");
    assert_eq!(r["events"][0]["affected_side"], "left");
    assert!(
        r["lead_before_pivot_ms"].as_i64().unwrap() > 500,
        "must detect frozen left encoder well before the corrective pivot: {r}"
    );
}

#[test]
fn acoustic_sim_separates_regimes_in_json() {
    let run = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args(["gym", "acoustic", "--sim", "--json"])
        .output()
        .unwrap();
    assert!(
        run.status.success(),
        "{}",
        String::from_utf8_lossy(&run.stderr)
    );
    let results: serde_json::Value = serde_json::from_slice(&run.stdout).unwrap();
    let arr = results.as_array().expect("sim json should be an array");
    assert_eq!(arr.len(), 4);
    assert_eq!(arr[0]["label"], "idle");
    assert_eq!(arr[0]["analysis_channel"], "left(auto)");
    assert_eq!(arr[1]["label"], "rolling");
    assert!(
        arr[1]["median_excess_snr_db"].as_f64().unwrap() > 10.0,
        "rolling should show clear excess SNR above idle: {}",
        arr[1]
    );
    assert_eq!(arr[2]["label"], "stall_whine");
    assert!(
        arr[2]["median_low_mid_tonality_db"].as_f64().unwrap() > 15.0,
        "stall whine should show strong narrowband tonality: {}",
        arr[2]
    );
    assert_eq!(arr[3]["label"], "bump_tap");
    assert!(
        arr[3]["max_spectral_flux"].as_f64().unwrap()
            > arr[0]["max_spectral_flux"].as_f64().unwrap() + 10.0,
        "bump tap should spike spectral flux above idle: {}",
        arr[3]
    );
}
