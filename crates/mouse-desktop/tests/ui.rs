use std::process::Command;

use egui_kittest::{Harness, kittest::Queryable};
use mouse_desktop::{
    app::{DesktopConfig, MouseApp, WorkbenchMode},
    log::Logger,
};
use mouse_sim::{patrol::RoomLayout, runtime::NavControllerKind};

#[test]
fn cli_help_and_invalid_flag_exit_cleanly() {
    let ok = Command::new(env!("CARGO_BIN_EXE_mouse-desktop"))
        .arg("--help")
        .output()
        .unwrap();
    assert!(ok.status.success());
    let text = String::from_utf8(ok.stdout).unwrap();
    assert!(text.contains("Usage: mouse-desktop"));

    let bad = Command::new(env!("CARGO_BIN_EXE_mouse-desktop"))
        .arg("--no-such-flag")
        .output()
        .unwrap();
    assert_eq!(bad.status.code(), Some(2));
}

#[test]
fn gui_drives_timeline_phases_playground_and_persistent_logs() {
    let log_dir = std::env::temp_dir().join(format!("mouse-desktop-test-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&log_dir);
    let logger = Logger::open(&log_dir).unwrap();

    let app = MouseApp::new(DesktopConfig {
        logger,
        ..DesktopConfig::default()
    })
    .unwrap();

    let mut harness = Harness::builder()
        .with_size([1280.0, 1040.0])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);

    assert_eq!(harness.state().mode(), WorkbenchMode::Patrol);
    assert_eq!(harness.state().current_step(), 1);

    // Step forward one scan through the actual UI button.
    harness.get_by_label("Step Forward").click();
    harness.run();
    assert_eq!(harness.state().current_step(), 2);

    // Jump to Phase 4 (when the movable west box is removed) and step forward so rays clear it.
    harness.get_by_label("4 · West box removed").click();
    harness.run();
    assert_eq!(harness.state().current_step(), 106);

    for _ in 0..35 {
        harness.get_by_label("Step Forward").click();
        harness.run();
    }
    assert!(
        harness.state().active_grid().cleared_obstacle_count() >= 4,
        "expected removed box cells to transition Occupied -> Free"
    );

    // Toggle rear gimbal mask off and verify calibration recomputation does not invent physical room hits.
    let free_before_unmask = harness.state().active_grid().counts().free;
    harness
        .get_by_label("Mask rear gimbal [66°, 148°)")
        .scroll_to_me();
    harness.run();
    harness.get_by_label("Mask rear gimbal [66°, 148°)").click();
    harness.run();
    assert_eq!(
        harness.state().active_grid().counts().free,
        free_before_unmask,
        "disabling estimated mask in UI must not invent simulated room hits through physical gimbal"
    );
    harness.get_by_label("Mask rear gimbal [66°, 148°)").click();
    harness.run();

    // Switch to Live Playground and exercise interactive obstacle removal + scanning.
    harness.get_by_label("Live Playground").click();
    harness.step();
    assert_eq!(harness.state().mode(), WorkbenchMode::Playground);
    assert!(
        !harness.state().candidates().is_empty(),
        "expected A/B/C frontier viewpoints in Live Playground"
    );

    // Switch ranking policy to Nearest and back to Geometry through the sidebar pills.
    harness.get_by_label("Nearest").click();
    harness.step();
    harness.get_by_label("Geometry").click();
    harness.step();

    // Dispatch autonomous travel to Candidate A ("Go A") and step frames to verify motion/coverage growth.
    let initial_free = harness.state().active_grid().counts().free;
    harness.get_by_label("Go A").click();
    for _ in 0..85 {
        harness.step();
    }
    assert!(
        harness.state().active_grid().counts().free > initial_free,
        "autonomous drive to Candidate A should reveal new free cells"
    );

    // Pause continuous 10 Hz auto-repaint so manual single-scan clicks are deterministic.
    harness.get_by_label("Live 10 Hz LiDAR").click();
    harness.run();

    // Exercise deterministic runtime Checkpoint & Restore buttons through the GUI.
    harness.get_by_label("Checkpoint").click();
    harness.run();
    let ckpt_cleared = harness.state().active_grid().cleared_obstacle_count();
    let ckpt_seq = harness.state().runtime().snapshot().scan_seq;

    for _ in 0..5 {
        harness.get_by_label("Single scan").click();
        harness.run();
    }
    harness.get_by_label("Remove West Box").click();
    harness.run();
    // Button now reads "Restore West Box".
    harness.get_by_label("Restore West Box");
    for _ in 0..12 {
        harness.get_by_label("Single scan").click();
        harness.run();
    }
    assert!(
        harness.state().active_grid().cleared_obstacle_count() >= 2,
        "playground scans should clear the removed west box"
    );

    harness.get_by_label("Restore").click();
    harness.run();
    assert_eq!(harness.state().runtime().snapshot().scan_seq, ckpt_seq);
    assert_eq!(
        harness.state().active_grid().cleared_obstacle_count(),
        ckpt_cleared
    );
    harness.get_by_label("Remove West Box");

    // Switch layout to Two Rooms and controller to Learned (MLP), then step autonomous navigation.
    harness.get_by_label("Live 10 Hz LiDAR").click();
    harness.step();
    harness.get_by_label("Two Rooms").click();
    harness.step();
    harness.get_by_label("Learned (MLP)").click();
    harness.step();
    assert_eq!(
        harness.state().runtime().snapshot().layout,
        RoomLayout::TwoRooms
    );
    assert_eq!(
        harness.state().runtime().snapshot().controller,
        NavControllerKind::Learned
    );
    let two_rooms_free_0 = harness.state().active_grid().counts().free;
    harness.get_by_label("Go A").click();
    for _ in 0..80 {
        harness.step();
    }
    assert!(harness.state().active_grid().counts().free > two_rooms_free_0);
    assert_eq!(harness.state().runtime().snapshot().wall_contacts, 0);

    let log_contents = std::fs::read_to_string(log_dir.join("desktop.jsonl")).unwrap();
    let _ = std::fs::remove_dir_all(&log_dir);
    assert!(log_contents.contains("\"startup\""));
    assert!(log_contents.contains("\"calibration_change\""));
    assert!(log_contents.contains("\"mode_change\""));
    assert!(log_contents.contains("\"dispatch_candidate\""));
    assert!(log_contents.contains("\"obstacle_toggle\""));
    assert!(log_contents.contains("\"runtime_checkpoint\""));
    assert!(log_contents.contains("\"runtime_restore\""));
    assert!(log_contents.contains("\"layout_change\""));
    assert!(log_contents.contains("\"controller_change\""));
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

fn synthetic_ld19_stream() -> Vec<u8> {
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
                let pos = 6 + i * 3;
                pkt[pos..pos + 2].copy_from_slice(&950u16.to_le_bytes());
                pkt[pos + 2] = 210;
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
fn live_rover_streams_scans_and_telemetry_from_moused_over_tcp() {
    let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let stop_srv = std::sync::Arc::clone(&stop);
    let raw = synthetic_ld19_stream();
    let server = std::thread::spawn(move || {
        let _ = moused::serve_replay_tcp(listener, raw, Some(1), stop_srv);
    });

    let app = MouseApp::new(DesktopConfig {
        connect_target: Some(addr.to_string()),
        ..DesktopConfig::default()
    })
    .unwrap();

    let mut harness = Harness::builder()
        .with_size([1280.0, 960.0])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);

    assert_eq!(harness.state().mode(), WorkbenchMode::Live);

    // Wait up to 1.5 s for at least one live revolution + telemetry frame to arrive.
    for _ in 0..30 {
        std::thread::sleep(std::time::Duration::from_millis(40));
        harness.step();
        if harness.state().live_state().scans_received >= 1
            && harness.state().live_state().telemetry.is_some()
        {
            break;
        }
    }

    assert!(harness.state().live_state().scans_received >= 1);
    let tel = harness.state().live_state().telemetry.unwrap();
    assert!((tel.v_volts - 11.40).abs() < 1e-3);
    assert!(harness.state().active_grid().counts().free > 100);

    // Disconnect cleanly through the actual UI button.
    harness.get_by_label("Disconnect").click();
    harness.step();
    stop.store(true, std::sync::atomic::Ordering::Relaxed);
    let _ = server.join();
}
