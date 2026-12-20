use std::process::Command;

use egui_kittest::{Harness, kittest::Queryable};
use mouse_desktop::{
    app::{DesktopConfig, MouseApp, WorkbenchMode},
    log::Logger,
};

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

    // Toggle rear gimbal mask off and verify calibration recomputation is logged.
    harness
        .get_by_label("Mask rear gimbal [66°, 148°)")
        .scroll_to_me();
    harness.run();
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

    let log_contents = std::fs::read_to_string(log_dir.join("desktop.jsonl")).unwrap();
    let _ = std::fs::remove_dir_all(&log_dir);
    assert!(log_contents.contains("\"startup\""));
    assert!(log_contents.contains("\"calibration_change\""));
    assert!(log_contents.contains("\"mode_change\""));
    assert!(log_contents.contains("\"dispatch_candidate\""));
    assert!(log_contents.contains("\"obstacle_toggle\""));
}
