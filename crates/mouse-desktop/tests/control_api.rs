use std::fs;
use std::io::{Read, Write};
use std::net::TcpListener;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::sync::{
    Arc, Mutex,
    atomic::{AtomicBool, AtomicU64, Ordering},
    mpsc,
};
use std::thread;
use std::time::{Duration, Instant};

use eframe::egui;
use egui_kittest::Harness;
use mouse_desktop::{
    app::{DesktopConfig, MouseApp},
    chat_dock::ChatDockConfig,
    control::{ControlServer, send_request},
    log::Logger,
};
use playtime_chat_ui::{ChatEvent, ChatTurn, TurnStatus, TurnTelemetry};
use serde_json::{Value, json};

static TEST_DIR_SEQ: AtomicU64 = AtomicU64::new(1);

struct TempTestDir(PathBuf);

impl TempTestDir {
    fn new(label: &str) -> Self {
        let seq = TEST_DIR_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!("md-{label}-{}-{seq}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        Self(dir)
    }

    fn path(&self) -> &Path {
        &self.0
    }
}

impl Drop for TempTestDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn run_ctl_while_pumping(harness: &mut Harness<MouseApp>, sock: &Path, args: &[&str]) -> Output {
    let sock = sock.to_path_buf();
    let owned_args: Vec<String> = args.iter().map(|s| (*s).to_owned()).collect();
    let (tx, rx) = mpsc::channel();
    let handle = thread::spawn(move || {
        let out = Command::new(env!("CARGO_BIN_EXE_mouse-desktop"))
            .arg("ctl")
            .arg("--socket")
            .arg(&sock)
            .args(&owned_args)
            .output()
            .expect("spawn mouse-desktop ctl");
        let _ = tx.send(out);
    });

    let deadline = Instant::now() + Duration::from_secs(15);
    let out = loop {
        harness.step();
        match rx.try_recv() {
            Ok(out) => break out,
            Err(mpsc::TryRecvError::Disconnected) => {
                panic!("ctl worker thread exited without returning output for {args:?}");
            }
            Err(mpsc::TryRecvError::Empty) => {}
        }
        assert!(
            Instant::now() < deadline,
            "timed out waiting for `mouse-desktop ctl {args:?}`"
        );
        thread::sleep(Duration::from_millis(8));
    };
    handle.join().unwrap();
    out
}

fn send_raw_while_pumping(harness: &mut Harness<MouseApp>, sock: &Path, req: Value) -> Value {
    let sock_c = sock.to_path_buf();
    let (tx, rx) = mpsc::channel();
    let t = thread::spawn(move || {
        let r = send_request(&sock_c, &req, Duration::from_secs(5));
        let _ = tx.send(r);
    });
    let deadline = Instant::now() + Duration::from_secs(10);
    let res = loop {
        harness.step();
        match rx.try_recv() {
            Ok(r) => break r,
            Err(mpsc::TryRecvError::Disconnected) => {
                panic!("raw request worker disconnected unexpectedly");
            }
            Err(mpsc::TryRecvError::Empty) => {}
        }
        assert!(
            Instant::now() < deadline,
            "timed out waiting for raw request"
        );
        thread::sleep(Duration::from_millis(5));
    };
    t.join().unwrap();
    res.unwrap()
}

fn ctl_json_ok(harness: &mut Harness<MouseApp>, sock: &Path, args: &[&str]) -> Value {
    let out = run_ctl_while_pumping(harness, sock, args);
    let stdout = String::from_utf8_lossy(&out.stdout);
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(
        out.status.success(),
        "expected success for `ctl {args:?}`, got {:?}\nstdout: {stdout}\nstderr: {stderr}",
        out.status.code()
    );
    serde_json::from_str(&stdout).unwrap_or_else(|e| {
        panic!("invalid JSON from `ctl {args:?}`: {e}\nstdout: {stdout}\nstderr: {stderr}")
    })
}

#[test]
fn ctl_cli_help_and_invalid_args_exit_cleanly() {
    let ok = Command::new(env!("CARGO_BIN_EXE_mouse-desktop"))
        .args(["ctl", "--help"])
        .output()
        .unwrap();
    assert!(ok.status.success());
    let text = String::from_utf8(ok.stdout).unwrap();
    assert!(text.contains("Usage: mouse-desktop ctl"));
    assert!(text.contains("chat send"));

    let bad = Command::new(env!("CARGO_BIN_EXE_mouse-desktop"))
        .args(["ctl", "--unknown-flag"])
        .output()
        .unwrap();
    assert_eq!(bad.status.code(), Some(2));
}

#[test]
fn optional_default_socket_skips_when_already_in_use_while_required_fails() {
    let tmp = TempTestDir::new("dup");
    let sock = tmp.path().join("control.sock");
    let existing = ControlServer::bind(sock.clone()).unwrap();

    let app = MouseApp::new(DesktopConfig {
        control_socket: Some(sock.clone()),
        control_socket_required: false,
        ..DesktopConfig::default()
    })
    .unwrap();
    assert!(app.control_socket_path().is_none());

    let err = MouseApp::new(DesktopConfig {
        control_socket: Some(sock.clone()),
        control_socket_required: true,
        ..DesktopConfig::default()
    })
    .err()
    .expect("expected required duplicate socket bind to fail");
    assert!(err.contains("already in use"), "unexpected error: {err}");

    drop(app);
    assert!(
        sock.exists(),
        "dropping skipped instance must not unlink the primary socket"
    );
    drop(existing);
    assert!(!sock.exists());
}

#[test]
fn ctl_cli_navigates_screens_settings_playground_and_demo_chat_over_unix_socket() {
    let tmp = TempTestDir::new("e2e");
    let sock = tmp.path().join("control.sock");
    let log_dir = tmp.path().join("logs");
    let chat_dir = tmp.path().join("chat-state");
    let layout_file = tmp.path().join("layout.json");

    let logger = Logger::open(&log_dir).unwrap();
    let app = MouseApp::new(DesktopConfig {
        control_socket: Some(sock.clone()),
        control_socket_required: true,
        layout_path: Some(layout_file.clone()),
        chat: ChatDockConfig {
            state_dir: Some(chat_dir),
            ..ChatDockConfig::default()
        },
        logger,
        ..DesktopConfig::default()
    })
    .unwrap();

    let mut harness = Harness::builder()
        .with_size([1360.0, 900.0])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);
    harness.step();

    // 1. Ping & initial state.
    let ping = ctl_json_ok(&mut harness, &sock, &["ping"]);
    assert_eq!(ping["pid"].as_u64(), Some(u64::from(std::process::id())));
    let state = ctl_json_ok(&mut harness, &sock, &["state"]);
    assert_eq!(state["mode"], "patrol");
    assert_eq!(state["viewport"], "map");
    assert_eq!(state["timeline"]["step"], 1);
    assert_eq!(state["chat"]["open"], false);
    assert_eq!(state["chat"]["connected"], false);

    // 2. Patrol timeline controls + atomic validation (N6).
    let bad_tl = run_ctl_while_pumping(
        &mut harness,
        &sock,
        &["timeline", "--play", "--speed", "17"],
    );
    assert!(!bad_tl.status.success());
    let state_after_bad = ctl_json_ok(&mut harness, &sock, &["state"]);
    assert_eq!(
        state_after_bad["timeline"]["playing"], false,
        "failed compound timeline request must not partially mutate playing state"
    );

    let tl = ctl_json_ok(
        &mut harness,
        &sock,
        &["timeline", "--step", "15", "--speed", "2.0"],
    );
    assert_eq!(tl["step"], 15);
    assert_eq!(tl["speed"], 2.0);
    let tl2 = ctl_json_ok(&mut harness, &sock, &["timeline", "--delta", "-3"]);
    assert_eq!(tl2["step"], 12);
    // Extreme positive delta clamps cleanly without integer overflow (N6).
    let tl_clamp = ctl_json_ok(
        &mut harness,
        &sock,
        &["timeline", "--delta", "9223372036854775807"],
    );
    assert_eq!(tl_clamp["step"], tl_clamp["total_steps"]);

    // 3. Switch modes, views, FPV camera settings, Zen, layers, and inspector cards.
    let err_rec = run_ctl_while_pumping(&mut harness, &sock, &["mode", "recorded"]);
    assert!(
        !err_rec.status.success(),
        "recorded mode must fail when no capture loaded"
    );

    assert_eq!(
        ctl_json_ok(&mut harness, &sock, &["mode", "playground"])["mode"],
        "playground"
    );
    assert_eq!(
        ctl_json_ok(&mut harness, &sock, &["view", "split"])["viewport"],
        "split"
    );
    let fpv = ctl_json_ok(
        &mut harness,
        &sock,
        &[
            "fpv",
            "--source",
            "sensors_3d",
            "--camera-view",
            "chase",
            "--pip",
            "off",
        ],
    );
    assert_eq!(fpv["live_fpv_source"], "sensors_3d");
    assert_eq!(fpv["sensor_camera_view"], "chase");
    assert_eq!(fpv["sensor_3d_camera_pip"], false);

    assert_eq!(
        ctl_json_ok(&mut harness, &sock, &["zen", "on"])["zen_active"],
        true
    );
    assert_eq!(
        ctl_json_ok(&mut harness, &sock, &["zen", "off"])["zen_active"],
        false
    );
    assert_eq!(
        ctl_json_ok(&mut harness, &sock, &["layer", "rays", "on"])["enabled"],
        true
    );
    assert_eq!(
        ctl_json_ok(&mut harness, &sock, &["layer", "3d_reflex", "off"])["enabled"],
        false
    );

    // Atomic validation on inspector.set (N6): invalid rotation must not collapse secondary column.
    let bad_insp = send_raw_while_pumping(
        &mut harness,
        &sock,
        json!({"cmd": "inspector.set", "secondary_open": false, "camera_rotation_deg": 45}),
    );
    assert_eq!(bad_insp["ok"], false);
    assert_eq!(
        ctl_json_ok(&mut harness, &sock, &["state"])["inspector"]["secondary_column_open"],
        true
    );

    let insp = ctl_json_ok(
        &mut harness,
        &sock,
        &[
            "inspector",
            "--secondary",
            "off",
            "--collapse",
            "rover_status",
            "--camera-rot",
            "90",
        ],
    );
    assert_eq!(insp["secondary_column_open"], false);
    assert_eq!(insp["camera_rotation_deg"], 90);
    assert!(
        layout_file.exists(),
        "inspector.set must persist layout JSON"
    );
    ctl_json_ok(&mut harness, &sock, &["inspector", "--reset"]);

    // 4. Playground simulation actions.
    let pg = ctl_json_ok(&mut harness, &sock, &["playground", "layout", "two-rooms"]);
    assert_eq!(pg["layout"], "two-rooms");
    let pg = ctl_json_ok(
        &mut harness,
        &sock,
        &["playground", "controller", "learned"],
    );
    assert_eq!(pg["controller"], "learned");
    let prev_seq = pg["scan_seq"].as_u64().unwrap();
    let pg = ctl_json_ok(&mut harness, &sock, &["playground", "single-scan"]);
    assert!(pg["scan_seq"].as_u64().unwrap() > prev_seq);
    let pg = ctl_json_ok(&mut harness, &sock, &["playground", "checkpoint"]);
    assert_eq!(pg["has_checkpoint"], true);
    let pg = ctl_json_ok(&mut harness, &sock, &["playground", "toggle-west-box"]);
    assert_eq!(pg["movable_box_present"], false);
    ctl_json_ok(&mut harness, &sock, &["playground", "restore"]);
    let settings = ["playground", "localization", "inertial", "drift"];
    let changed = ctl_json_ok(&mut harness, &sock, &settings);
    assert_eq!(
        changed["localization"]["settings"],
        json!({"mode":"inertial","profile":"drift"})
    );
    assert!(changed["drive"].is_null());
    assert!(
        !run_ctl_while_pumping(
            &mut harness,
            &sock,
            &["playground", "localization", "truth", "drift"]
        )
        .status
        .success()
    );
    let drive = ctl_json_ok(
        &mut harness,
        &sock,
        &["playground", "drive-to", "-1.15", "1.26"],
    );
    assert_eq!(drive["drive"]["goal_m"], json!([-1.15, 1.26]));
    assert!(
        !run_ctl_while_pumping(&mut harness, &sock, &["playground", "drive-to", "0", "500"])
            .status
            .success()
    );
    let state = ctl_json_ok(&mut harness, &sock, &["state"]);
    assert_eq!(state["playground"]["drive"]["active"], true);
    assert_eq!(
        state["playground"]["localization"]["settings"],
        changed["localization"]["settings"]
    );
    assert!(ctl_json_ok(&mut harness, &sock, &["playground", "stop-drive"])["drive"].is_null());

    let new_mission = ["playground", "mission", "new"];
    let pg = ctl_json_ok(&mut harness, &sock, &new_mission);
    assert_eq!(pg["mission"]["phase"], "draft");
    assert!(
        !run_ctl_while_pumping(&mut harness, &sock, &["playground", "mission", "start"])
            .status
            .success()
    );
    let pg = ctl_json_ok(
        &mut harness,
        &sock,
        &["playground", "mission", "add", "-1.15", "1.26"],
    );
    assert_eq!(pg["mission"]["stops"], json!([[-1.15, 1.26]]));
    let pg = ctl_json_ok(
        &mut harness,
        &sock,
        &["playground", "mission", "return", "off"],
    );
    assert_eq!(pg["mission"]["return_home"], false);
    for (action, phase) in [
        ("start", "running"),
        ("pause", "paused"),
        ("resume", "running"),
    ] {
        let pg = ctl_json_ok(&mut harness, &sock, &["playground", "mission", action]);
        assert_eq!(pg["mission"]["phase"], phase);
    }
    let state = ctl_json_ok(&mut harness, &sock, &["state"]);
    assert_eq!(
        state["playground"]["mission"]["stops"],
        json!([[-1.15, 1.26]])
    );
    let pg = ctl_json_ok(&mut harness, &sock, &["playground", "mission", "cancel"]);
    assert!(pg["mission"].is_null());

    ctl_json_ok(&mut harness, &sock, &new_mission);
    assert!(
        !run_ctl_while_pumping(
            &mut harness,
            &sock,
            &["playground", "mission", "explore", "0"]
        )
        .status
        .success()
    );
    let pg = ctl_json_ok(
        &mut harness,
        &sock,
        &["playground", "mission", "explore", "45", "geometry"],
    );
    let explore = &pg["mission"]["exploration"];
    assert_eq!(explore["seconds"], 45);
    assert_eq!(explore["strategy"], "geometry");
    assert!(explore["decision"]["choices"].is_array());
    ctl_json_ok(&mut harness, &sock, &["playground", "mission", "cancel"]);

    // 5. Live Rover & Motion Lab navigation + live settings + honest disconnected E-stop (B1/N6).
    assert_eq!(
        ctl_json_ok(&mut harness, &sock, &["mode", "live"])["mode"],
        "live"
    );
    assert!(
        !run_ctl_while_pumping(&mut harness, &sock, &new_mission)
            .status
            .success()
    );
    assert!(
        !run_ctl_while_pumping(&mut harness, &sock, &settings)
            .status
            .success()
    );
    let bad_live_set = send_raw_while_pumping(
        &mut harness,
        &sock,
        json!({"cmd": "live.set", "integrate_map": false, "pose": {"x_m": "bad", "y_m": 0.0, "heading_deg": 0.0}}),
    );
    assert_eq!(bad_live_set["ok"], false);
    assert!(
        !run_ctl_while_pumping(&mut harness, &sock, &["playground", "drive-to", "1", "1"])
            .status
            .success()
    );
    assert_eq!(
        ctl_json_ok(&mut harness, &sock, &["state"])["live"]["integrate_map"],
        true
    );

    let live_set = ctl_json_ok(
        &mut harness,
        &sock,
        &["live", "pose", "0.25", "-0.10", "45"],
    );
    assert!((live_set["pose"]["x_m"].as_f64().unwrap() - 0.25).abs() < 1e-6);
    assert!((live_set["pose"]["heading_deg"].as_f64().unwrap() - 45.0).abs() < 1e-6);

    // When disconnected, live.stop must honestly report no transport available (B1).
    let stop_disconn = run_ctl_while_pumping(&mut harness, &sock, &["live", "stop"]);
    assert!(
        !stop_disconn.status.success(),
        "live stop while disconnected must fail honestly"
    );
    assert!(
        String::from_utf8_lossy(&stop_disconn.stderr).contains("no live rover motion transport")
    );

    assert_eq!(
        ctl_json_ok(&mut harness, &sock, &["mode", "motion-lab"])["mode"],
        "motion-lab"
    );
    assert_eq!(
        ctl_json_ok(&mut harness, &sock, &["mode", "live"])["mode"],
        "live"
    );

    // 6. Operator Chat dock end-to-end via offline Demo mode + B2/B6/B7/N3/N4 guards.
    let send_disconn = run_ctl_while_pumping(&mut harness, &sock, &["chat", "send", "hello"]);
    assert!(
        !send_disconn.status.success(),
        "chat send while disconnected must return error"
    );

    let connected = ctl_json_ok(
        &mut harness,
        &sock,
        &["chat", "connect", "--demo", "--wait"],
    );
    assert_eq!(connected["open"], true);
    assert_eq!(connected["connected"], true);
    assert_eq!(connected["ready"], true);
    let sess_a = connected["selected_session"]
        .as_str()
        .expect("demo mode should select seeded session")
        .to_owned();

    // B6: rover hardware actions are rejected in Demo mode (no live rover HTTP target).
    let demo_estop = run_ctl_while_pumping(&mut harness, &sock, &["chat", "estop"]);
    assert!(!demo_estop.status.success());
    let demo_unplug = run_ctl_while_pumping(&mut harness, &sock, &["chat", "confirm-unplugged"]);
    assert!(!demo_unplug.status.success());

    // B6: non-refreshable demo proposal rejects refresh, and discarding twice rejects the second.
    let full_state = ctl_json_ok(&mut harness, &sock, &["chat", "state", "--turns"]);
    let seeded_turn = &full_state["turns"][0];
    let seeded_tid = seeded_turn["id"].as_str().unwrap().to_owned();
    let seeded_card_id = seeded_turn["proposals"][0]["id"]
        .as_str()
        .unwrap()
        .to_owned();
    let bad_refresh = run_ctl_while_pumping(
        &mut harness,
        &sock,
        &["chat", "proposal", "refresh", &seeded_tid, &seeded_card_id],
    );
    assert!(
        !bad_refresh.status.success(),
        "non-refreshable proposal must reject refresh"
    );
    ctl_json_ok(
        &mut harness,
        &sock,
        &["chat", "proposal", "discard", &seeded_tid, &seeded_card_id],
    );
    let second_discard = run_ctl_while_pumping(
        &mut harness,
        &sock,
        &["chat", "proposal", "discard", &seeded_tid, &seeded_card_id],
    );
    assert!(
        !second_discard.status.success(),
        "discarded proposal must reject further actions"
    );

    // N4: saving oversized notes must propagate synchronous backend error (16 KiB limit).
    let oversized = "x".repeat(16_385);
    let bad_notes = send_raw_while_pumping(
        &mut harness,
        &sock,
        json!({"cmd": "chat.save_notes", "content": oversized}),
    );
    assert_eq!(
        bad_notes["ok"], false,
        "oversized notes save must return error, got: {bad_notes}"
    );

    let notes_saved = ctl_json_ok(
        &mut harness,
        &sock,
        &["chat", "save-notes", "# Arena notes"],
    );
    assert_eq!(notes_saved["content"], "# Arena notes");
    let notes_read = ctl_json_ok(&mut harness, &sock, &["chat", "notes"]);
    assert_eq!(notes_read["content"], "# Arena notes");

    // Send a real prompt in Demo mode and wait for exact dispatched (session_id, turn_id) (B7).
    let turn_res = ctl_json_ok(
        &mut harness,
        &sock,
        &[
            "chat",
            "send",
            "Survey the arena",
            "--wait",
            "--timeout",
            "10",
        ],
    );
    assert_eq!(turn_res["session_id"], sess_a);
    assert_eq!(turn_res["turn"]["prompt"], "Survey the arena");
    assert_eq!(turn_res["turn"]["status"], "completed");
    let sent_tid = turn_res["turn"]["id"].as_str().unwrap().to_owned();
    assert!(
        !turn_res["turn"]["assistant_text"]
            .as_str()
            .unwrap_or("")
            .is_empty(),
        "demo turn should populate assistant_text"
    );

    // N3: Inject tether telemetry on session A, then create & switch to empty session B -> tether clears.
    harness
        .state_mut()
        .apply_chat_event_for_test(ChatEvent::HistoryLoaded {
            session_id: sess_a.clone(),
            turns: vec![ChatTurn {
                id: "t-tether".into(),
                prompt: "vitals".into(),
                status: TurnStatus::Completed,
                telemetry: Some(TurnTelemetry {
                    tether_state: Some("disconnected".into()),
                    ..Default::default()
                }),
                ..Default::default()
            }],
            context: None,
            needs_recovery: false,
            active_turn: None,
        });
    assert_eq!(
        ctl_json_ok(&mut harness, &sock, &["chat", "state"])["rover_tether_state"],
        "disconnected"
    );

    // B2 + N3: Create session B, arm motion on B, verify tether reset & cross-session send blocked!
    let new_sess = ctl_json_ok(&mut harness, &sock, &["chat", "new-session"]);
    assert_eq!(new_sess["turns_count"], 0);
    assert_eq!(
        new_sess["rover_tether_state"],
        Value::Null,
        "switching to empty session must clear previous session's tether state"
    );
    let armed = ctl_json_ok(&mut harness, &sock, &["chat", "motion-mode", "armed"]);
    assert_eq!(armed["motion_mode"], "armed");

    // Attempting to send to unselected read-only session A while B is armed MUST fail (B2).
    let cross_send = run_ctl_while_pumping(
        &mut harness,
        &sock,
        &["chat", "send", "--session", &sess_a, "do not arm A"],
    );
    assert!(
        !cross_send.status.success(),
        "sending to an unselected session must be rejected"
    );
    assert!(
        String::from_utf8_lossy(&cross_send.stderr).contains("not currently selected"),
        "unexpected error: {}",
        String::from_utf8_lossy(&cross_send.stderr)
    );

    // B7: Querying session A's turn while session B is selected reports session_changed.
    let turn_check = send_raw_while_pumping(
        &mut harness,
        &sock,
        json!({"cmd": "chat.turn", "session_id": sess_a, "turn_id": sent_tid}),
    );
    assert_eq!(turn_check["ok"], true);
    assert_eq!(turn_check["result"]["found"], false);
    assert_eq!(turn_check["result"]["session_changed"], true);

    // B6: Stopping a non-active turn ID fails.
    let bad_stop =
        run_ctl_while_pumping(&mut harness, &sock, &["chat", "stop", "--turn-id", "old"]);
    assert!(!bad_stop.status.success());

    let disconn = ctl_json_ok(&mut harness, &sock, &["chat", "disconnect"]);
    assert_eq!(disconn["connected"], false);

    // 7. Raw request error handling.
    let bad_resp = send_raw_while_pumping(&mut harness, &sock, json!({"cmd": "does_not_exist"}));
    assert_eq!(bad_resp["ok"], false);
    assert!(
        bad_resp["error"]
            .as_str()
            .unwrap_or("")
            .contains("unknown control command")
    );

    // 8. Persistent JSONL log verification.
    let log_text = fs::read_to_string(log_dir.join("desktop.jsonl")).unwrap();
    assert!(log_text.contains("\"control_socket_ready\""));
    assert!(log_text.contains("\"control_api\""));
    assert!(log_text.contains("\"mode_change\""));
}

#[test]
fn live_stop_disarms_and_suppresses_held_keyboard_drive_and_guards_repeated_connect() {
    // B1 + N7: Reproduce held W key during `live.stop` against a loopback HTTP mock,
    // verifying POST /stop is NOT followed by POST /drive and repeated `live.connect` is rejected.
    let tmp = TempTestDir::new("b1");
    let sock = tmp.path().join("control.sock");

    let tcp_l = TcpListener::bind("127.0.0.1:0").unwrap();
    let tcp_port = tcp_l.local_addr().unwrap().port();
    let http_l = TcpListener::bind(format!("127.0.0.1:{}", tcp_port + 1))
        .or_else(|_| TcpListener::bind("127.0.0.1:0"))
        .unwrap();
    // Derive exact TCP/HTTP port pair (`http_port = tcp_port + 1`).
    let (tcp_l, http_l, tcp_port) = if http_l.local_addr().unwrap().port() == tcp_port + 1 {
        (tcp_l, http_l, tcp_port)
    } else {
        // Retry a fresh ephemeral pair if tcp_port+1 happened to be taken.
        let mut pair = None;
        for _ in 0..32 {
            let tl = TcpListener::bind("127.0.0.1:0").unwrap();
            let tp = tl.local_addr().unwrap().port();
            if let Ok(hl) = TcpListener::bind(format!("127.0.0.1:{}", tp + 1)) {
                pair = Some((tl, hl, tp));
                break;
            }
        }
        pair.expect("find adjacent TCP/HTTP loopback ports")
    };
    tcp_l.set_nonblocking(true).unwrap();
    http_l.set_nonblocking(true).unwrap();

    let stop_flag = Arc::new(AtomicBool::new(false));
    let http_requests = Arc::new(Mutex::new(Vec::<String>::new()));

    let stop_c = Arc::clone(&stop_flag);
    let reqs_c = Arc::clone(&http_requests);
    let http_srv = thread::spawn(move || {
        while !stop_c.load(Ordering::Relaxed) {
            if let Ok((mut stream, _)) = http_l.accept() {
                let _ = stream.set_read_timeout(Some(Duration::from_millis(500)));
                let mut buf = [0u8; 4096];
                if let Ok(n) = stream.read(&mut buf)
                    && n > 0
                {
                    let req_line = String::from_utf8_lossy(&buf[..n])
                        .lines()
                        .next()
                        .unwrap_or("")
                        .to_owned();
                    reqs_c.lock().unwrap().push(req_line.clone());
                    let body = if req_line.starts_with("GET /motion") {
                        r#"{"motion_enabled":true,"active_step":null}"#
                    } else if req_line.starts_with("GET /status") {
                        r#"{"power":{"v":11.8,"tether_state":"disconnected"}}"#
                    } else {
                        r#"{"ok":true}"#
                    };
                    let resp = format!(
                        "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
                        body.len(),
                        body
                    );
                    let _ = stream.write_all(resp.as_bytes());
                }
            } else {
                thread::sleep(Duration::from_millis(5));
            }
        }
    });

    let stop_tcp = Arc::clone(&stop_flag);
    let tcp_srv = thread::spawn(move || {
        let mut held = Vec::new();
        while !stop_tcp.load(Ordering::Relaxed) {
            if let Ok((s, _)) = tcp_l.accept() {
                held.push(s);
            }
            thread::sleep(Duration::from_millis(10));
        }
    });

    let app = MouseApp::new(DesktopConfig {
        mode: mouse_desktop::app::WorkbenchMode::Live,
        connect_target: Some(format!("127.0.0.1:{tcp_port}")),
        control_socket: Some(sock.clone()),
        control_socket_required: true,
        ..DesktopConfig::default()
    })
    .unwrap();

    let mut harness = Harness::builder()
        .with_size([1280.0, 820.0])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);

    // Wait for Stage 2 HTTP probe to mark motion enabled.
    let probe_deadline = Instant::now() + Duration::from_secs(5);
    while Instant::now() < probe_deadline {
        harness.step();
        if harness.state().live_state().stage2_motion_enabled {
            break;
        }
        thread::sleep(Duration::from_millis(15));
    }
    assert!(
        harness.state().live_state().stage2_motion_enabled,
        "expected mock Stage 2 /motion probe to succeed"
    );

    // N7: Repeated live.connect without a target while connected must fail cleanly.
    let dup_conn = send_raw_while_pumping(&mut harness, &sock, json!({"cmd": "live.connect"}));
    assert_eq!(dup_conn["ok"], false);
    assert!(
        dup_conn["error"]
            .as_str()
            .unwrap_or("")
            .contains("already connected")
    );

    // Arm motion and hold W down while issuing `live.stop` via the control socket.
    harness.state_mut().live_state_mut().step_armed = true;
    harness.input_mut().events.push(egui::Event::Key {
        key: egui::Key::W,
        physical_key: None,
        pressed: true,
        repeat: false,
        modifiers: egui::Modifiers::NONE,
    });

    let stop_resp = send_raw_while_pumping(&mut harness, &sock, json!({"cmd": "live.stop"}));
    assert_eq!(
        stop_resp["ok"], true,
        "unexpected live.stop resp: {stop_resp}"
    );
    assert_eq!(stop_resp["result"]["queued"], true);
    assert_eq!(stop_resp["result"]["acknowledged"], false);
    assert_eq!(stop_resp["result"]["stage2_http_queued"], true);
    assert_eq!(stop_resp["result"]["disarmed"], true);
    assert!(
        !harness.state().live_state().step_armed,
        "live.stop must disarm step_armed immediately"
    );

    // Keep W held across several more frames and confirm zero POST /drive after POST /stop.
    for _ in 0..5 {
        harness.step();
        thread::sleep(Duration::from_millis(20));
    }

    let reqs = http_requests.lock().unwrap().clone();
    let stop_idx = reqs
        .iter()
        .position(|r| r.starts_with("POST /stop"))
        .expect("expected POST /stop to hit mock server");
    let drive_after_stop = reqs[stop_idx + 1..]
        .iter()
        .any(|r| r.starts_with("POST /drive"));
    assert!(
        !drive_after_stop,
        "POST /drive must never be sent after live.stop with held W; requests={reqs:?}"
    );

    harness.state_mut().live_state_mut().disconnect();
    stop_flag.store(true, Ordering::Relaxed);
    let _ = http_srv.join();
    let _ = tcp_srv.join();
}

#[test]
fn pump_background_and_control_handles_requests_without_ui_draw_and_isolates_screenshots() {
    // B3 + N1: Non-rendering `pump_background_and_control` (called by `eframe::App::logic`
    // even when a window is occluded) serves control requests without calling `draw()`,
    // and unrelated screenshot events are ignored by live API screenshot capture.
    let tmp = TempTestDir::new("logic");
    let sock = tmp.path().join("control.sock");
    let shot_path = tmp.path().join("should-not-write.png");

    let mut app = MouseApp::new(DesktopConfig {
        control_socket: Some(sock.clone()),
        control_socket_required: true,
        ..DesktopConfig::default()
    })
    .unwrap();

    let ctx = egui::Context::default();
    app.set_egui_ctx(ctx.clone());

    // Dispatch `set_mode` while only pumping `pump_background_and_control` (never `draw`).
    let sock_c = sock.clone();
    let client = thread::spawn(move || {
        send_request(
            &sock_c,
            &json!({"cmd": "set_mode", "mode": "playground"}),
            Duration::from_secs(3),
        )
    });
    let deadline = Instant::now() + Duration::from_secs(3);
    loop {
        let _ = ctx.run_ui(egui::RawInput::default(), |ui| {
            app.pump_background_and_control(ui.ctx());
        });
        if client.is_finished() {
            break;
        }
        assert!(Instant::now() < deadline, "occluded logic pump timed out");
        thread::sleep(Duration::from_millis(8));
    }
    let resp = client.join().unwrap().unwrap();
    assert_eq!(resp, json!({"ok": true, "result": {"mode": "playground"}}));

    // N1: Start an API screenshot with a tight timeout, feed an untagged (unrelated)
    // screenshot event, and verify it is NOT written and expires cleanly instead.
    let sock_c = sock.clone();
    let shot_c = shot_path.clone();
    let shot_client = thread::spawn(move || {
        send_request(
            &sock_c,
            &json!({
                "cmd": "screenshot",
                "path": shot_c.display().to_string(),
                "timeout_ms": 150
            }),
            Duration::from_secs(3),
        )
    });

    let mut raw = egui::RawInput::default();
    raw.events.push(egui::Event::Screenshot {
        viewport_id: egui::ViewportId::ROOT,
        user_data: egui::UserData::default(),
        image: Arc::new(egui::ColorImage::filled([3, 2], egui::Color32::RED)),
    });
    let shot_deadline = Instant::now() + Duration::from_secs(3);
    loop {
        let input = raw.clone();
        let _ = ctx.run_ui(input, |ui| {
            app.draw(ui);
        });
        if shot_client.is_finished() {
            break;
        }
        assert!(
            Instant::now() < shot_deadline,
            "screenshot timeout test hung"
        );
        thread::sleep(Duration::from_millis(15));
    }
    let shot_resp = shot_client.join().unwrap().unwrap();
    assert_eq!(
        shot_resp["ok"], false,
        "untagged event must not satisfy API screenshot: {shot_resp}"
    );
    assert!(
        !shot_path.exists(),
        "unrelated/expired screenshot must not write any PNG file"
    );
}

#[test]
fn arena_camera_control_api_mock_frame_viewport_and_bridge_work_end_to_end() {
    use mouse_desktop::app::{ViewportMode, WorkbenchMode};
    use mouse_desktop::control::parse_ctl_request;
    use std::net::TcpStream;

    // 1. CLI ctl parser covers arena subcommands and fpv --source arena.
    assert_eq!(
        parse_ctl_request(&["fpv".into(), "--source".into(), "arena".into()]).unwrap(),
        json!({"cmd": "set_live_fpv", "source": "arena"})
    );
    assert_eq!(
        parse_ctl_request(&["arena".into(), "status".into()]).unwrap(),
        json!({"cmd": "arena.status"})
    );
    assert_eq!(
        parse_ctl_request(&["arena".into(), "stream".into(), "on".into()]).unwrap(),
        json!({"cmd": "arena.set_stream", "enabled": true})
    );
    assert_eq!(
        parse_ctl_request(&["arena".into(), "allow-mouse".into(), "off".into()]).unwrap(),
        json!({"cmd": "arena.set_allow_mouse", "enabled": false})
    );
    assert_eq!(
        parse_ctl_request(&["arena".into(), "mock-frame".into(), "clear".into()]).unwrap(),
        json!({"cmd": "arena.set_mock_frame", "clear": true})
    );

    let dir = TempTestDir::new("ac");
    let sock = dir.0.join("control.sock");
    let mut cfg = DesktopConfig {
        mode: WorkbenchMode::Live,
        viewport_mode: ViewportMode::Split,
        control_socket: Some(sock.clone()),
        control_socket_required: true,
        ..DesktopConfig::default()
    };
    cfg.arena_cam.bin_override = Some(dir.0.join("missing-mouse-arena"));
    cfg.arena_cam.autostart = false;
    let mut app = MouseApp::new(cfg).unwrap();
    let ctx = egui::Context::default();
    app.set_egui_ctx(ctx.clone());

    let call = |app: &mut MouseApp, req: Value| -> Value {
        let sock_c = sock.clone();
        let client = thread::spawn(move || send_request(&sock_c, &req, Duration::from_secs(3)));
        let deadline = Instant::now() + Duration::from_secs(3);
        loop {
            let _ = ctx.run_ui(egui::RawInput::default(), |ui| {
                app.draw(ui);
            });
            if client.is_finished() {
                break;
            }
            assert!(Instant::now() < deadline, "arena control request timed out");
            thread::sleep(Duration::from_millis(8));
        }
        client.join().unwrap().unwrap()
    };

    // Switch live FPV viewport to Arena and inject a mock frame.
    let fpv_resp = call(&mut app, json!({"cmd": "set_live_fpv", "source": "arena"}));
    assert_eq!(fpv_resp["ok"], true);
    assert_eq!(fpv_resp["result"]["live_fpv_source"], "arena");

    // Reject invalid JSON parameters strictly without mutating state (N3).
    let bad_w = call(
        &mut app,
        json!({"cmd": "arena.set_mock_frame", "width": 4294967300u64, "height": 360}),
    );
    assert_eq!(bad_w["ok"], false, "overflowing width must be rejected");
    let bad_rgb = call(
        &mut app,
        json!({"cmd": "arena.set_mock_frame", "width": 320, "height": 180, "rgb": [9, 1]}),
    );
    assert_eq!(bad_rgb["ok"], false, "short rgb array must be rejected");
    let bad_path = call(
        &mut app,
        json!({"cmd": "arena.set_mock_frame", "path": dir.0.join("no-such.png").display().to_string()}),
    );
    assert_eq!(bad_path["ok"], false, "missing image file must be rejected");
    let st_unmodified = call(&mut app, json!({"cmd": "arena.status"}));
    assert_eq!(st_unmodified["result"]["mocked"], false);

    // Inject a valid mock frame (prepared asynchronously off the UI thread).
    let mock_resp = call(
        &mut app,
        json!({"cmd": "arena.set_mock_frame", "width": 320, "height": 180, "rgb": [30, 90, 120]}),
    );
    assert_eq!(mock_resp["ok"], true);
    assert_eq!(mock_resp["result"]["mocked"], true);
    assert_eq!(mock_resp["result"]["available"], true);
    let bridge_url = mock_resp["result"]["bridge_url"]
        .as_str()
        .expect("bridge_url")
        .to_owned();

    // Render one frame with the Arena card + Arena main viewport active.
    let _ = ctx.run_ui(egui::RawInput::default(), |ui| {
        app.draw(ui);
    });

    // Enable Mouse access and verify loopback /arena.jpg returns JPEG.
    let allow_resp = call(
        &mut app,
        json!({"cmd": "arena.set_allow_mouse", "enabled": true}),
    );
    assert_eq!(allow_resp["ok"], true);
    assert_eq!(allow_resp["result"]["allow_agent_view"], true);

    let addr = bridge_url.trim_start_matches("http://");
    let mut s = TcpStream::connect(addr).unwrap();
    s.write_all(b"GET /arena.jpg?fresh=1 HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        .unwrap();
    let mut raw = Vec::new();
    s.read_to_end(&mut raw).unwrap();
    assert!(raw.starts_with(b"HTTP/1.1 200 OK"));
    let split = raw.windows(4).position(|w| w == b"\r\n\r\n").unwrap();
    assert!(raw[split + 4..].starts_with(&[0xFF, 0xD8]));

    // State snapshot exposes arena_camera block cleanly.
    let state = call(&mut app, json!({"cmd": "state"}));
    assert_eq!(state["ok"], true);
    assert_eq!(state["result"]["live_fpv_source"], "arena");
    assert_eq!(state["result"]["arena_camera"]["mocked"], true);
    assert_eq!(state["result"]["arena_camera"]["allow_agent_view"], true);
}
