use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use egui_kittest::Harness;
use mouse_desktop::{
    app::{DesktopConfig, MouseApp},
    chat_dock::ChatDockConfig,
    control::{ControlServer, send_request},
    log::Logger,
};
use serde_json::{Value, json};

struct TempTestDir(PathBuf);

impl TempTestDir {
    fn new(label: &str) -> Self {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| d.as_nanos());
        let dir = std::env::temp_dir().join(format!(
            "mouse-desktop-ctl-test-{label}-{}-{nanos}",
            std::process::id()
        ));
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
        if let Ok(out) = rx.try_recv() {
            break out;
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
    let tmp = TempTestDir::new("dup-sock");
    let sock = tmp.path().join("control.sock");
    let existing = ControlServer::bind(sock.clone()).unwrap();

    // Non-required default startup must succeed and leave the existing server untouched.
    let app = MouseApp::new(DesktopConfig {
        control_socket: Some(sock.clone()),
        control_socket_required: false,
        ..DesktopConfig::default()
    })
    .unwrap();
    assert!(app.control_socket_path().is_none());

    // Required explicit --control-socket must reject an active socket cleanly.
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

    // 2. Patrol timeline controls.
    let tl = ctl_json_ok(
        &mut harness,
        &sock,
        &["timeline", "--step", "15", "--speed", "2.0"],
    );
    assert_eq!(tl["step"], 15);
    assert_eq!(tl["speed"], 2.0);
    let tl2 = ctl_json_ok(&mut harness, &sock, &["timeline", "--delta", "-3"]);
    assert_eq!(tl2["step"], 12);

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

    // 5. Live Rover & Motion Lab navigation + live settings.
    assert_eq!(
        ctl_json_ok(&mut harness, &sock, &["mode", "live"])["mode"],
        "live"
    );
    let live_set = ctl_json_ok(
        &mut harness,
        &sock,
        &["live", "pose", "0.25", "-0.10", "45"],
    );
    assert!((live_set["pose"]["x_m"].as_f64().unwrap() - 0.25).abs() < 1e-6);
    assert!((live_set["pose"]["heading_deg"].as_f64().unwrap() - 45.0).abs() < 1e-6);
    assert_eq!(
        ctl_json_ok(&mut harness, &sock, &["live", "stop"])["stopped"],
        true
    );
    assert_eq!(
        ctl_json_ok(&mut harness, &sock, &["mode", "motion-lab"])["mode"],
        "motion-lab"
    );
    assert_eq!(
        ctl_json_ok(&mut harness, &sock, &["mode", "live"])["mode"],
        "live"
    );

    // 6. Operator Chat dock end-to-end via offline Demo mode.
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
    assert!(
        connected["selected_session"].as_str().is_some(),
        "demo mode should select seeded session"
    );

    let armed = ctl_json_ok(&mut harness, &sock, &["chat", "motion-mode", "armed"]);
    assert_eq!(armed["motion_mode"], "armed");
    let ro = ctl_json_ok(&mut harness, &sock, &["chat", "motion-mode", "read_only"]);
    assert_eq!(ro["motion_mode"], "read_only");

    let notes_saved = ctl_json_ok(
        &mut harness,
        &sock,
        &["chat", "save-notes", "# Arena notes"],
    );
    assert_eq!(notes_saved["content"], "# Arena notes");
    let notes_read = ctl_json_ok(&mut harness, &sock, &["chat", "notes"]);
    assert_eq!(notes_read["content"], "# Arena notes");

    // Send a real prompt in Demo mode and wait for the demo turn to complete.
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
    assert_eq!(turn_res["turn"]["prompt"], "Survey the arena");
    assert_eq!(turn_res["turn"]["status"], "completed");
    assert!(
        !turn_res["turn"]["assistant_text"]
            .as_str()
            .unwrap_or("")
            .is_empty(),
        "demo turn should populate assistant_text"
    );

    // Start a fresh session, then disconnect cleanly.
    let new_sess = ctl_json_ok(&mut harness, &sock, &["chat", "new-session"]);
    assert_eq!(new_sess["turns_count"], 0);
    let disconn = ctl_json_ok(&mut harness, &sock, &["chat", "disconnect"]);
    assert_eq!(disconn["connected"], false);

    // 7. Raw request error handling directly via client helper.
    let bad_resp = {
        let sock_c = sock.clone();
        let (tx, rx) = mpsc::channel();
        let t = thread::spawn(move || {
            let r = send_request(
                &sock_c,
                &json!({"cmd": "does_not_exist"}),
                Duration::from_secs(5),
            );
            let _ = tx.send(r);
        });
        let r = loop {
            harness.step();
            if let Ok(r) = rx.try_recv() {
                break r;
            }
            thread::sleep(Duration::from_millis(5));
        };
        t.join().unwrap();
        r.unwrap()
    };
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
