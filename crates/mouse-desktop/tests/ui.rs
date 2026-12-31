use std::process::Command;

use egui_kittest::{Harness, kittest::Queryable};
use mouse_desktop::{
    app::{DesktopConfig, MouseApp, ViewportMode, WorkbenchMode},
    log::Logger,
};
use mouse_sim::{
    frontier::{ExplorePolicy, recommend_views},
    learned_nav::NavNet,
    occupancy::{Mount, Pose},
    patrol::RoomLayout,
    polar::{PolarObservation, drive_toward_view},
    runtime::NavControllerKind,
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

#[test]
fn live_session_ndjson_round_trip_reproduces_exact_map_recommendations_and_controller() {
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

    // Start explicit clip recording through the actual UI button and reset the map so the
    // recorded clip matches the live occupancy grid bit-for-bit from scan 1.
    harness.step();
    assert!(
        !harness.state().live_state().is_recording(),
        "recording should stay off until operator clicks Record"
    );
    harness.get_by_label("● Record").click();
    harness.step();
    assert!(harness.state().live_state().is_recording());
    harness.get_by_label("Clear map").click();
    harness.step();

    // Phase 1: integrate at least 2 recorded scans at initial pose (0, 0, 0°) and Mount::mouse().
    for _ in 0..40 {
        std::thread::sleep(std::time::Duration::from_millis(35));
        harness.step();
        if harness.state().live_state().recording_scans() >= 2 {
            break;
        }
    }
    let scans_after_p1 = harness.state().live_state().recording_scans();
    assert!(scans_after_p1 >= 2);

    // Phase 2: pause map integration, verify scans keep arriving without changing grid epoch!
    harness.state_mut().live_state_mut().integrate_map = false;
    let epoch_when_paused = harness.state().active_grid().epoch();
    for _ in 0..40 {
        std::thread::sleep(std::time::Duration::from_millis(35));
        harness.step();
        if harness.state().live_state().recording_scans() >= scans_after_p1 + 2 {
            break;
        }
    }
    let scans_after_pause = harness.state().live_state().recording_scans();
    assert!(scans_after_pause >= scans_after_p1 + 2);
    assert_eq!(
        harness.state().active_grid().epoch(),
        epoch_when_paused,
        "scans arriving while integrate_map is false must not mutate the live map"
    );

    // Phase 3: update pose AND calibration, re-enable integration, and receive more scans.
    let pose_b = Pose {
        x_m: 0.30,
        y_m: -0.20,
        heading_deg: 60.0,
    };
    let mount_b = Mount {
        forward_offset_m: 0.085,
        masked_raw_deg: vec![(60.0, 155.0)],
        ..Mount::mouse()
    };
    harness
        .state_mut()
        .live_state_mut()
        .set_pose_with_label(pose_b, "Moved Station");
    harness.state_mut().set_estimated_mount(mount_b.clone());
    harness.state_mut().live_state_mut().integrate_map = true;

    for _ in 0..40 {
        std::thread::sleep(std::time::Duration::from_millis(35));
        harness.step();
        if harness.state().live_state().recording_scans() >= scans_after_pause + 2 {
            break;
        }
    }
    assert!(harness.state().live_state().recording_scans() >= scans_after_pause + 2);

    // Disconnect cleanly mid-recording -> stops recording while preserving buffered clip to save!
    harness.get_by_label("Disconnect").click();
    harness.step();
    assert!(!harness.state().live_state().is_recording());
    assert!(harness.state().live_state().has_session_data());
    stop.store(true, std::sync::atomic::Ordering::Relaxed);
    let _ = server.join();

    // Snapshot exact live state (grid log-odds, viewpoints, polar ring, scripted & learned outputs).
    let live_grid = harness.state().active_grid().clone();
    let live_pose = harness.state().live_state().pose();
    let live_mount = harness.state().active_mount().clone();
    let live_samples = harness.state().live_state().last_samples().to_vec();
    let live_views = recommend_views(&live_grid, live_pose, &live_mount, ExplorePolicy::Geometry);
    assert!(!live_views.is_empty());

    let tmp_dir = std::env::temp_dir().join(format!("mouse-session-rt-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp_dir);
    let saved_path = harness
        .state_mut()
        .live_state_mut()
        .save_session(&tmp_dir)
        .unwrap();
    assert!(saved_path.extension().and_then(|s| s.to_str()) == Some("ndjson"));

    // Load the persisted `.ndjson` session into a brand-new desktop app instance.
    let replay_app = MouseApp::new(DesktopConfig {
        session_path: Some(saved_path.clone()),
        ..DesktopConfig::default()
    })
    .unwrap();
    let _ = std::fs::remove_dir_all(&tmp_dir);

    assert_eq!(replay_app.mode(), WorkbenchMode::Recorded);
    let tl = replay_app.recorded_timeline().unwrap();
    assert!(tl.len() >= scans_after_pause as usize + 2);
    assert_eq!(replay_app.active_mount(), &mount_b);
    assert!(tl.current_telemetry().is_some());

    // Verify exact bit-for-bit occupancy grid log-odds and frontiers.
    let replay_grid = replay_app.active_grid();
    assert_eq!(replay_grid.counts(), live_grid.counts());
    assert_eq!(replay_grid.frontiers(), live_grid.frontiers());
    for r in 0..live_grid.rows() {
        for c in 0..live_grid.cols() {
            assert_eq!(
                replay_grid.log_odds(c, r).to_bits(),
                live_grid.log_odds(c, r).to_bits(),
                "log-odds mismatch at ({c}, {r})"
            );
        }
    }

    // Verify identical next-best viewpoint recommendations.
    let replay_views = replay_app.candidates();
    assert_eq!(replay_views.len(), live_views.len());
    for (a, b) in live_views.iter().zip(replay_views) {
        assert_eq!(a.id, b.id);
        assert_eq!(a.kind, b.kind);
        assert_eq!(a.pose, b.pose);
        assert_eq!(a.travel_m.to_bits(), b.travel_m.to_bits());
        assert_eq!(a.predicted_unknown_cells, b.predicted_unknown_cells);
        assert_eq!(a.geometry_score.to_bits(), b.geometry_score.to_bits());
    }

    // Verify identical polar features and controller outputs (both Scripted and Learned).
    let replay_frame = tl.current_frame().unwrap();
    assert_eq!(replay_frame.pose, live_pose);
    let goal = (live_views[0].pose.x_m, live_views[0].pose.y_m);
    let live_polar = PolarObservation::from_scan(live_pose, &live_mount, &live_samples, Some(goal));
    let replay_polar = PolarObservation::from_scan(
        replay_frame.pose,
        replay_app.active_mount(),
        &replay_frame.samples,
        Some(goal),
    );
    assert_eq!(live_polar.to_features(), replay_polar.to_features());

    let live_scripted = drive_toward_view(
        live_pose,
        &live_polar,
        goal,
        goal,
        live_views[0].pose.heading_deg,
    );
    let replay_scripted = drive_toward_view(
        replay_frame.pose,
        &replay_polar,
        goal,
        goal,
        live_views[0].pose.heading_deg,
    );
    assert_eq!(live_scripted, replay_scripted);

    let net = NavNet::pretrained();
    let live_learned =
        net.drive_toward_view(live_pose, &live_polar, goal, live_views[0].pose.heading_deg);
    let replay_learned = net.drive_toward_view(
        replay_frame.pose,
        &replay_polar,
        goal,
        live_views[0].pose.heading_deg,
    );
    assert_eq!(live_learned, replay_learned);

    // Also verify seeking back to the paused mid-session step leaves the grid untouched.
    let mut replay_app = replay_app;
    let fallback = Mount::mouse();
    let paused_step = (scans_after_p1 + 1) as usize;
    replay_app
        .recorded_timeline_mut()
        .unwrap()
        .seek(scans_after_p1 as usize, &fallback);
    let counts_before_paused = replay_app.active_grid().counts();
    replay_app
        .recorded_timeline_mut()
        .unwrap()
        .seek(paused_step, &fallback);
    assert!(!replay_app.recorded_timeline().unwrap().current_integrated());
    assert_eq!(replay_app.active_grid().counts(), counts_before_paused);

    // Verify Recorded Captures renders the 3D Sensor World in FPV and Chase Cam without panicking.
    let mut replay_harness = Harness::builder()
        .with_size([1280.0, 960.0])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), replay_app);
    replay_harness.step();
    replay_harness.get_by_label("FPV").click();
    replay_harness.step();
    assert_eq!(replay_harness.state().viewport_mode(), ViewportMode::Fpv);
    replay_harness.get_by_label("Chase").click();
    replay_harness.step();
    assert_eq!(
        replay_harness.state().sensor_camera_view(),
        mouse_desktop::fpv::SensorCameraView::Chase
    );
    replay_harness.get_by_label("Split").click();
    replay_harness.step();
    assert_eq!(replay_harness.state().viewport_mode(), ViewportMode::Split);
}

#[test]
fn live_rover_step_controls_require_explicit_arming_and_plan_bounded_steps() {
    use mouse_desktop::live::{LiveRoverState, next_step_spec_for_candidate};
    use mouse_sim::frontier::CandidateView;

    let mut live = LiveRoverState::new(3.5, 0.05, Some("ssh://rover-host".into()));
    assert!(live.is_ssh_target());
    assert!(!live.can_control_motion());
    live.step_armed = true;
    assert!(live.start_supervised_step("forward:0.15").is_err());
    assert!(!live.is_stepping());
    // Even a stale positive probe cannot replace a disconnected client.
    live.stage2_motion_enabled = true;
    assert!(live.start_supervised_step("pivot:45").is_err());
    live.disconnect();
    assert!(!live.can_control_motion());
    assert!(!live.step_armed);
    assert!(
        live.start_supervised_step("pivot:45").is_err(),
        "step execution must be refused while unarmed"
    );

    let pose = Pose {
        x_m: 0.0,
        y_m: 0.0,
        heading_deg: 0.0,
    };
    let forward_cand = CandidateView {
        id: 'A',
        kind: "Frontier view",
        pose: Pose {
            x_m: 0.0,
            y_m: 0.60,
            heading_deg: 0.0,
        },
        path: vec![(0.0, 0.0), (0.0, 0.30), (0.0, 0.60)],
        travel_m: 0.60,
        turn_deg: 0.0,
        cost: 0.60,
        predicted_unknown_cells: Vec::new(),
        predicted_unknown_m2: 1.0,
        geometry_score: 1.0,
    };
    assert_eq!(
        next_step_spec_for_candidate(pose, &forward_cand).as_deref(),
        Some("forward:0.20")
    );

    let turn_cand = CandidateView {
        id: 'B',
        kind: "Turn in place",
        pose: Pose {
            x_m: 0.0,
            y_m: 0.0,
            heading_deg: 90.0,
        },
        path: vec![(0.0, 0.0)],
        travel_m: 0.0,
        turn_deg: 90.0,
        cost: 0.25,
        predicted_unknown_cells: Vec::new(),
        predicted_unknown_m2: 1.0,
        geometry_score: 4.0,
    };
    assert_eq!(
        next_step_spec_for_candidate(pose, &turn_cand).as_deref(),
        Some("pivot:90")
    );

    // Auto-Step refuses while unarmed and refuses before a map with frontiers exists.
    let mount = Mount::mouse();
    assert!(
        live.start_auto_steps(5, ExplorePolicy::Geometry, &mount)
            .is_err(),
        "Auto-Step must be refused while unarmed"
    );
    live.step_armed = true;
    assert!(
        live.start_auto_steps(5, ExplorePolicy::Geometry, &mount)
            .is_err(),
        "Auto-Step must be refused when no frontier viewpoints exist"
    );
    assert!(!live.is_auto_stepping());
    live.stop_auto_steps();
    assert_eq!(live.auto_steps_remaining(), 0);

    // Auto-Step continuation gate requires target_reached + settled rest + post-scan + accepted alignment.
    use mouse_desktop::live::can_continue_auto_step;
    assert!(can_continue_auto_step("target_reached", true, true, true, true).is_ok());
    assert!(can_continue_auto_step("target_reached", true, true, false, false).is_ok());
    assert!(can_continue_auto_step("duration_limit", true, true, true, true).is_err());
    assert!(can_continue_auto_step("target_reached", false, true, true, true).is_err());
    assert!(can_continue_auto_step("target_reached", true, false, true, true).is_err());
    assert!(can_continue_auto_step("target_reached", true, true, true, false).is_err());
}

#[test]
fn motion_lab_renders_synchronized_step_traces_and_metrics() {
    let tmp = std::env::temp_dir().join(format!("mouse-motion-lab-{}.json", std::process::id()));
    let base = 10_000_000u64;
    let payload = serde_json::json!({
        "move": "forward:0.15",
        "enabled": true,
        "stop_reason": "target_reached",
        "settled_at_rest": true,
        "events": [
            {"us": base, "kind": "rx", "raw": "{\"T\":1001,\"L\":0,\"R\":0,\"ax\":0,\"ay\":0,\"az\":8700,\"gx\":0,\"gy\":0,\"gz\":-10,\"mx\":0,\"my\":0,\"mz\":0,\"odl\":0,\"odr\":0,\"v\":1130}\r\n"},
            {"us": base + 50_000, "kind": "tx", "raw": "{\"T\":1,\"L\":0.160,\"R\":0.160}\n"},
            {"us": base + 100_000, "kind": "rx", "raw": "{\"T\":1001,\"L\":0.12,\"R\":0.00,\"ax\":0,\"ay\":0,\"az\":8700,\"gx\":0,\"gy\":0,\"gz\":-200,\"mx\":0,\"my\":0,\"mz\":0,\"odl\":1,\"odr\":0,\"v\":1125}\r\n"},
            {"us": base + 200_000, "kind": "rx", "raw": "{\"T\":1001,\"L\":0.16,\"R\":0.16,\"ax\":0,\"ay\":0,\"az\":8700,\"gx\":0,\"gy\":0,\"gz\":-10,\"mx\":0,\"my\":0,\"mz\":0,\"odl\":3,\"odr\":2,\"v\":1125}\r\n"},
            {"us": base + 250_000, "kind": "tx", "raw": "{\"T\":1,\"L\":0.0,\"R\":0.0}\n"},
            {"us": base + 300_000, "kind": "post_rx", "raw": "{\"T\":1001,\"L\":0,\"R\":0,\"ax\":0,\"ay\":0,\"az\":8700,\"gx\":0,\"gy\":0,\"gz\":-10,\"mx\":0,\"my\":0,\"mz\":0,\"odl\":4,\"odr\":3,\"v\":1130}\r\n"},
            {"us": base + 350_000, "kind": "post_rx", "raw": "{\"T\":1001,\"L\":0,\"R\":0,\"ax\":0,\"ay\":0,\"az\":8700,\"gx\":0,\"gy\":0,\"gz\":-10,\"mx\":0,\"my\":0,\"mz\":0,\"odl\":4,\"odr\":3,\"v\":1130}\r\n"},
            {"us": base + 400_000, "kind": "post_rx", "raw": "{\"T\":1001,\"L\":0,\"R\":0,\"ax\":0,\"ay\":0,\"az\":8700,\"gx\":0,\"gy\":0,\"gz\":-10,\"mx\":0,\"my\":0,\"mz\":0,\"odl\":4,\"odr\":3,\"v\":1130}\r\n"},
            {"us": base + 450_000, "kind": "post_rx", "raw": "{\"T\":1001,\"L\":0,\"R\":0,\"ax\":0,\"ay\":0,\"az\":8700,\"gx\":0,\"gy\":0,\"gz\":-10,\"mx\":0,\"my\":0,\"mz\":0,\"odl\":4,\"odr\":3,\"v\":1130}\r\n"},
            {"us": base + 500_000, "kind": "post_rx", "raw": "{\"T\":1001,\"L\":0,\"R\":0,\"ax\":0,\"ay\":0,\"az\":8700,\"gx\":0,\"gy\":0,\"gz\":-10,\"mx\":0,\"my\":0,\"mz\":0,\"odl\":4,\"odr\":3,\"v\":1130}\r\n"}
        ]
    });
    std::fs::write(&tmp, payload.to_string()).unwrap();

    let app = MouseApp::new(DesktopConfig {
        trace_paths: vec![tmp.clone()],
        ..DesktopConfig::default()
    })
    .unwrap();
    let _ = std::fs::remove_file(&tmp);

    let mut harness = Harness::builder()
        .with_size([1280.0, 820.0])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);

    assert_eq!(harness.state().mode(), WorkbenchMode::MotionLab);
    assert_eq!(harness.state().motion_lab().traces.len(), 1);
    let m = &harness
        .state()
        .motion_lab()
        .current()
        .unwrap()
        .trace
        .metrics;
    assert!(m.settled_at_rest);
    assert_eq!(m.breakaway_asymmetry_ms, Some(100.0));
    harness.step();
    harness.get_by_label("Reload traces");
}

#[test]
fn inspector_second_column_collapses_and_expands_cleanly() {
    let app = MouseApp::new(DesktopConfig::default()).unwrap();
    let mut harness = Harness::builder()
        .with_size([1360.0, 900.0])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);

    // Starts expanded with cards distributed across both columns.
    assert!(harness.state().secondary_column_open());
    assert!(!harness.state().primary_cards().is_empty());
    assert!(!harness.state().secondary_cards().is_empty());
    harness.get_by_label("Next-best viewpoints (A / B / C)");
    harness.get_by_label("Map metrics");
    harness.get_by_label("Layers");

    // Collapse via the second column's own header button.
    harness.get_by_label("Collapse >>").click();
    harness.run();
    assert!(!harness.state().secondary_column_open());
    assert!(harness.query_by_label("Map metrics").is_none());
    // Primary column remains active and offers a quick reopen button.
    harness.get_by_label("Next-best viewpoints (A / B / C)");

    // Re-expand via the slim collapsed reopen strip.
    harness.get_by_label("<<").click();
    harness.run();
    assert!(harness.state().secondary_column_open());
    harness.get_by_label("Map metrics");

    // Toggle collapse and re-expand via the top-bar "2nd Column" control.
    harness.get_by_label("2nd Column").click();
    harness.run();
    assert!(!harness.state().secondary_column_open());
    harness.get_by_label("2nd Column").click();
    harness.run();
    assert!(harness.state().secondary_column_open());
    harness.get_by_label("Map metrics");
}

#[test]
fn inspector_cards_fold_reorder_move_across_columns_persist_and_reset() {
    use mouse_desktop::inspector::InspectorCard;

    let tmp_dir =
        std::env::temp_dir().join(format!("mouse-desktop-layout-ui-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp_dir);
    let layout_path = tmp_dir.join("desktop_layout.json");

    let app = MouseApp::new(DesktopConfig {
        layout_path: Some(layout_path.clone()),
        ..DesktopConfig::default()
    })
    .unwrap();

    let mut harness = Harness::builder()
        .with_size([1360.0, 960.0])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);

    // 1. Fold and unfold Map metrics while keeping its 1-line title visible.
    assert!(!harness.state().is_card_collapsed(InspectorCard::MapMetrics));
    harness.get_by_label("Known free");
    harness.get_by_label("Collapse Map metrics").click();
    harness.run();
    assert!(harness.state().is_card_collapsed(InspectorCard::MapMetrics));
    harness.get_by_label("Map metrics");
    assert!(harness.query_by_label("Known free").is_none());

    harness.get_by_label("Expand Map metrics").click();
    harness.run();
    assert!(!harness.state().is_card_collapsed(InspectorCard::MapMetrics));
    harness.get_by_label("Known free");

    // Leave Calibration folded so we also verify fold-state persistence.
    harness
        .get_by_label("Collapse Sensor mount calibration")
        .scroll_to_me();
    harness.run();
    harness
        .get_by_label("Collapse Sensor mount calibration")
        .click();
    harness.run();
    assert!(
        harness
            .state()
            .is_card_collapsed(InspectorCard::Calibration)
    );

    // 2. Reorder within Primary column (skipping hidden LiveCamera in Patrol mode).
    harness
        .get_by_label("Move Next-best viewpoints (A / B / C) up")
        .click();
    harness.run();
    let vp_idx = harness
        .state()
        .primary_cards()
        .iter()
        .position(|&c| c == InspectorCard::Viewpoints)
        .unwrap();
    let rs_idx = harness
        .state()
        .primary_cards()
        .iter()
        .position(|&c| c == InspectorCard::RoverStatus)
        .unwrap();
    assert!(vp_idx < rs_idx, "Viewpoints should move above RoverStatus");

    // Reorder within Secondary column (MapMetrics moves past PolarBrain, skipping hidden PiLandmarks).
    harness.get_by_label("Move Map metrics down").scroll_to_me();
    harness.run();
    harness.get_by_label("Move Map metrics down").click();
    harness.run();
    let mm_idx = harness
        .state()
        .secondary_cards()
        .iter()
        .position(|&c| c == InspectorCard::MapMetrics)
        .unwrap();
    let pb_idx = harness
        .state()
        .secondary_cards()
        .iter()
        .position(|&c| c == InspectorCard::PolarBrain)
        .unwrap();
    assert!(mm_idx > pb_idx, "MapMetrics should move below PolarBrain");

    // 3. Collapse 2nd column, then move a Primary card into it -> auto-expands 2nd column.
    harness.get_by_label("Collapse >>").click();
    harness.run();
    assert!(!harness.state().secondary_column_open());

    harness
        .get_by_label("Move Next-best viewpoints (A / B / C) to Map & Analytics")
        .click();
    harness.run();
    assert!(
        harness.state().secondary_column_open(),
        "moving a card into the collapsed 2nd column must auto-expand it"
    );
    assert!(
        harness
            .state()
            .secondary_cards()
            .contains(&InspectorCard::Viewpoints)
    );
    assert!(
        !harness
            .state()
            .primary_cards()
            .contains(&InspectorCard::Viewpoints)
    );

    // Move Layers from Secondary into Primary.
    harness
        .get_by_label("Move Layers to Rover & Controls")
        .scroll_to_me();
    harness.run();
    harness
        .get_by_label("Move Layers to Rover & Controls")
        .click();
    harness.run();
    assert!(
        harness
            .state()
            .primary_cards()
            .contains(&InspectorCard::Layers)
    );
    assert!(
        !harness
            .state()
            .secondary_cards()
            .contains(&InspectorCard::Layers)
    );

    // 4. Verify persisted JSON restores exact layout in a fresh MouseApp instance.
    let expected_layout = harness.state().inspector_layout().clone();
    assert!(!expected_layout.is_default());
    let restored_app = MouseApp::new(DesktopConfig {
        layout_path: Some(layout_path.clone()),
        ..DesktopConfig::default()
    })
    .unwrap();
    assert_eq!(restored_app.inspector_layout(), &expected_layout);

    // 5. Reset layout restores default columns, order, and fold states with zero repaint loops.
    harness.get_by_label("Reset layout").click();
    harness.run();
    assert!(harness.state().inspector_layout().is_default());
    assert!(
        !harness
            .state()
            .is_card_collapsed(InspectorCard::Calibration)
    );

    let reloaded_after_reset = MouseApp::new(DesktopConfig {
        layout_path: Some(layout_path),
        ..DesktopConfig::default()
    })
    .unwrap();
    assert!(reloaded_after_reset.inspector_layout().is_default());
    let _ = std::fs::remove_dir_all(&tmp_dir);
}

#[test]
fn live_rover_renders_acoustic_front_terrain_fault_banner_and_motion_lab_effectiveness() {
    use std::io::{Read, Write};
    use std::net::TcpListener;
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    use std::time::Duration;

    let tcp_listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let tcp_addr = tcp_listener.local_addr().unwrap();
    let http_listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let http_addr = http_listener.local_addr().unwrap();

    let latched = Arc::new(AtomicBool::new(true));
    let latched_srv = Arc::clone(&latched);
    let stop = Arc::new(AtomicBool::new(false));
    let stop_http = Arc::clone(&stop);
    let _ = http_listener.set_nonblocking(true);

    let http_srv = std::thread::spawn(move || {
        let mut raw_grid = [[500u16; 8]; 8];
        raw_grid[7][4] = 230;
        raw_grid[4][4] = 320;
        while !stop_http.load(Ordering::Relaxed) {
            let Ok((mut s, _)) = http_listener.accept() else {
                std::thread::sleep(Duration::from_millis(10));
                continue;
            };
            let _ = s.set_read_timeout(Some(Duration::from_millis(200)));
            let mut buf = [0u8; 2048];
            let n = s.read(&mut buf).unwrap_or(0);
            let req = String::from_utf8_lossy(&buf[..n]);
            let first = req.lines().next().unwrap_or("");
            let mut parts = first.split_whitespace();
            let method = parts.next().unwrap_or("");
            let path = parts.next().unwrap_or("");
            let (status, body) = match (method, path) {
                ("GET", "/motion") => (
                    "200 OK",
                    serde_json::json!({
                        "motion_enabled": true,
                        "gimbal": {"pan_deg": 0.0, "tilt_deg": 0.0}
                    })
                    .to_string(),
                ),
                ("POST", "/stop") => {
                    latched_srv.store(false, Ordering::Relaxed);
                    ("200 OK", serde_json::json!({"ok": true}).to_string())
                }
                ("GET", "/status") => {
                    let is_latched = latched_srv.load(Ordering::Relaxed);
                    let fault = if is_latched {
                        serde_json::json!({
                            "id": 1,
                            "maneuver": "forward:0.20",
                            "kind": "no_encoder_progress",
                            "affected_side": "both",
                            "severity": "critical",
                            "action": "protective_stop",
                            "onset_ms": 100,
                            "detected_ms": 350,
                            "confirmed_ms": 600,
                            "last_seen_ms": 600,
                            "duration_ms": 500,
                            "detection_delay_ms": 500,
                            "estimated_displacement_cm": 0.0,
                            "displacement_source": "encoders",
                            "evidence": {
                                "start_ms": 100,
                                "span_ms": 500,
                                "commanded_cm": [8.0, 8.0],
                                "encoder_cm": [0.0, 0.0],
                                "mean_abs_pwm": [180.0, 180.0],
                                "commanded_deg": 0.0,
                                "encoder_deg": 0.0,
                                "gyro_deg": 0.0,
                                "turn_fraction": null,
                                "fix_age_ms": null,
                                "position_span_ms": null,
                                "displacement_cm": 0.0
                            },
                            "possible_causes": ["wheel_jam"],
                            "sensor_freshness": {
                                "telemetry": "fresh",
                                "encoders": "fresh",
                                "gyro": "fresh",
                                "pwm": "fresh",
                                "position_fix": "unavailable"
                            },
                            "outcome": "protective_stop_triggered",
                            "detail": "zero encoder ticks under drive"
                        })
                    } else {
                        serde_json::Value::Null
                    };
                    (
                        "200 OK",
                        serde_json::json!({
                            "host": {
                                "cpu_usage_ratio": 0.025,
                                "cpu_freq_mhz": 1500.0,
                                "cpu_governor": "schedutil",
                                "cpu_temp_c": 49.0,
                                "fan": {"rpm": 3500},
                                "pmic_power": {"total_watts": 1.98}
                            },
                            "esp32": {
                                "fw": 7,
                                "ctrl_missed_deadlines": 0,
                                "power_w": 5.62,
                                "ina219_overflow": false
                            },
                            "acoustic": {
                                "device": "hw:CARD=Camera,DEV=0",
                                "state": "running",
                                "connected": true,
                                "dsp_us_ema": 100.0,
                                "dsp_us_max": 135,
                                "xruns_total": 0,
                                "discontinuities_total": 0,
                                "baseline_ready": true,
                                "baseline_rms_dbfs": -46.0
                            },
                            "motion": {
                                "effectiveness_policy": "protect_validated",
                                "motion_fault": fault,
                                "motor_stall": null,
                                "active_effectiveness_events": [],
                                "recent_effectiveness_events": []
                            }
                        })
                        .to_string(),
                    )
                }
                ("GET", "/devices") => (
                    "200 OK",
                    serde_json::json!({
                        "healthy": true,
                        "warnings": [],
                        "errors": [],
                        "checks": [
                            {"subsystem": "lidar", "status": "ok", "summary": "online"},
                            {"subsystem": "acoustic", "status": "ok", "summary": "running"}
                        ]
                    })
                    .to_string(),
                ),
                ("GET", "/terrain") => (
                    "200 OK",
                    serde_json::json!({
                        "schema": "mouse.terrain.v1",
                        "stamp": {"seq": 15, "valid": true},
                        "depth": {"raw_mm": raw_grid},
                        "summary": {
                            "state": "observed",
                            "finding": "low",
                            "age_ms": 22,
                            "supported": 24,
                            "low": 1,
                            "raised": 0,
                            "nearest_low_mm": 320.0,
                            "lidar_sweeps": 4,
                            "tilt": {"pitch_deg": 0.2, "roll_deg": 1.1}
                        },
                        "observation": {
                            "estimate": {
                                "evidence": [{"row": 4, "col": 4, "kind": "low"}]
                            }
                        }
                    })
                    .to_string(),
                ),
                ("GET", "/landmarks") => (
                    "200 OK",
                    serde_json::json!({
                        "landmarks": [{
                            "id": 1,
                            "name": "chair",
                            "x_m": 0.45,
                            "y_m": 0.25,
                            "radius_m": 0.12,
                            "low_obstacle": true
                        }]
                    })
                    .to_string(),
                ),
                _ => ("404 Not Found", "{}".to_owned()),
            };
            let resp = format!(
                "HTTP/1.1 {status}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
                body.len()
            );
            let _ = s.write_all(resp.as_bytes());
        }
    });

    let tcp_srv = std::thread::spawn(move || {
        let Ok((mut s, _)) = tcp_listener.accept() else {
            return;
        };
        let hello = serde_json::to_string(&moused::StreamEvent::Hello {
            version: 1,
            source: "live".to_owned(),
        })
        .unwrap();
        let ac = serde_json::to_string(&moused::StreamEvent::Acoustic {
            mono_ms: 100,
            sensor: "camera_mic".to_owned(),
            seq: 1,
            captured_ms: 98,
            valid: true,
            features: mouse_brain::sensors::AcousticFeatures {
                sample_rate_hz: 48_000,
                window_samples: 1024,
                hop_samples: 1024,
                analysis_channel: "mix(auto)".to_owned(),
                rms_dbfs: -34.0,
                sub_db: -50.0,
                low_db: -33.0,
                mid_db: -42.0,
                hi_db: -46.0,
                ultra_db: -54.0,
                peak_hz: 234.4,
                low_mid_peak_hz: 234.4,
                low_mid_tonality_db: 18.0,
                spectral_flux: 7.2,
                clipped: false,
            },
            delta_rms_db: Some(12.0),
            delta_low_db: Some(16.0),
            delta_mid_db: Some(4.0),
            delta_hi_db: Some(2.0),
            transient: Some(true),
        })
        .unwrap();
        let raw_hex: String = synthetic_ld19_stream()
            .into_iter()
            .map(|b| format!("{b:02x}"))
            .collect();
        let scan = serde_json::to_string(&moused::StreamEvent::Scan {
            rig: mouse_sim::rig::SensorRig::Centered,
            seq: 1,
            mono_ms: 90,
            crc_errors: 0,
            raw_hex,
            perception: None,
            airborne: false,
        })
        .unwrap();
        let _ = writeln!(s, "{hello}");
        let _ = writeln!(s, "{scan}");
        let _ = writeln!(s, "{ac}");
        let _ = s.flush();
        std::thread::sleep(Duration::from_millis(900));
    });

    // Write a step trace containing effectiveness_events to verify Motion Lab overlay rendering.
    let tmp_dir = std::env::temp_dir().join(format!("mouse-ui-eff-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp_dir);
    std::fs::create_dir_all(&tmp_dir).unwrap();
    let trace_path = tmp_dir.join("fault-trace.json");
    let base_ms = 5_000u64;
    let trace_json = serde_json::json!({
        "move": "forward:0.20",
        "enabled": true,
        "stop_reason": "motion_fault",
        "veto_detail": "no_encoder_progress (both)",
        "effectiveness_policy": "protect_validated",
        "effectiveness_events": [{
            "id": 1,
            "kind": "no_encoder_progress",
            "severity": "critical",
            "action": "protective_stop",
            "affected_side": "both",
            "onset_ms": base_ms + 150,
            "confirmed_ms": base_ms + 650,
            "last_seen_ms": base_ms + 650,
            "duration_ms": 500,
            "detection_delay_ms": 500,
            "estimated_displacement_cm": 0.0,
            "displacement_source": "encoders",
            "detail": "zero encoder ticks under drive",
            "possible_causes": ["wheel_jam"]
        }],
        "events": [
            {"us": base_ms * 1000, "kind": "rx", "raw": "{\"T\":1001,\"L\":0.0,\"R\":0.0,\"odl\":0,\"odr\":0,\"gz\":0,\"v\":1140}\r\n"},
            {"us": (base_ms + 100) * 1000, "kind": "tx", "raw": "{\"T\":1,\"L\":0.160,\"R\":0.160}\n"},
            {"us": (base_ms + 650) * 1000, "kind": "rx", "raw": "{\"T\":1001,\"L\":0.0,\"R\":0.0,\"odl\":0,\"odr\":0,\"gz\":0,\"v\":1135}\r\n"},
            {"us": (base_ms + 660) * 1000, "kind": "tx", "raw": "{\"T\":1,\"L\":0.000,\"R\":0.000}\n"}
        ]
    });
    std::fs::write(&trace_path, trace_json.to_string()).unwrap();

    let mut app = MouseApp::new(DesktopConfig {
        connect_target: Some(tcp_addr.to_string()),
        trace_paths: vec![trace_path],
        ..DesktopConfig::default()
    })
    .unwrap();
    app.live_state_mut()
        .set_http_control_addr_override(Some(http_addr.to_string()));
    app.live_state_mut().connect();

    let mut harness = Harness::builder()
        .with_size([1440.0, 1080.0])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);

    for _ in 0..45 {
        harness.step();
        let st = harness.state().live_state();
        if st.scans_received >= 1
            && st.acoustic.frames_received >= 1
            && st.terrain.is_some()
            && st.motion_diag.motion_fault.is_some()
            && st.stage2_motion_enabled
        {
            break;
        }
        std::thread::sleep(Duration::from_millis(25));
    }
    harness.step();

    // Exercise live 3D Sensor World (extruded SLAM walls + 360° LiDAR + 8x8 ToF + landmarks + Chase Cam).
    harness.get_by_label("FPV").click();
    harness.step();
    harness.get_by_label("Sensors 3D").click();
    harness.step();
    assert_eq!(
        harness.state().live_fpv_source(),
        mouse_desktop::fpv::LiveFpvSource::Sensors3d
    );
    assert!(harness.state().inspector_layout().sensor_3d_camera_pip);
    harness.get_by_label("Cam PiP").click();
    harness.step();
    assert!(!harness.state().inspector_layout().sensor_3d_camera_pip);
    harness.get_by_label("Cam PiP").click();
    harness.step();
    assert!(harness.state().inspector_layout().sensor_3d_camera_pip);
    harness.get_by_label("Chase").click();
    harness.step();
    assert_eq!(
        harness.state().sensor_camera_view(),
        mouse_desktop::fpv::SensorCameraView::Chase
    );
    harness.get_by_label("Split").click();
    harness.step();
    harness.get_by_label("2D Map").click();
    harness.step();

    // Verify new cards, live camera rotation toggle, and fault banner render cleanly.
    harness.get_by_label("Live Acoustic");
    harness.get_by_label("Front Terrain (8x8 ToF)");
    harness.get_by_label("Rot 0°").click();
    harness.step();
    assert_eq!(harness.state().inspector_layout().camera_rotation_deg, 90);
    harness.step();
    harness.get_by_label("Rot 90°");
    harness
        .get_by_label("Acknowledge & Clear (POST /stop)")
        .click();
    for _ in 0..40 {
        harness.step();
        if harness
            .state()
            .live_state()
            .motion_diag
            .motion_fault
            .is_none()
        {
            break;
        }
        std::thread::sleep(Duration::from_millis(25));
    }
    assert!(
        harness
            .state()
            .live_state()
            .motion_diag
            .motion_fault
            .is_none(),
        "clicking Acknowledge & Clear must send POST /stop and refresh diagnostics to clear fault"
    );

    // Switch to Motion Lab and verify trace with effectiveness_events renders without panic.
    harness.get_by_label("Motion Lab").click();
    harness.step();
    assert_eq!(harness.state().mode(), WorkbenchMode::MotionLab);

    harness.state_mut().live_state_mut().disconnect();
    stop.store(true, Ordering::Relaxed);
    let _ = http_srv.join();
    let _ = tcp_srv.join();
    let _ = std::fs::remove_dir_all(&tmp_dir);
}

#[test]
fn gui_switches_playground_between_map_split_and_3d_fpv() {
    let app = MouseApp::new(DesktopConfig {
        mode: WorkbenchMode::Playground,
        layout: RoomLayout::TwoRooms,
        ..DesktopConfig::default()
    })
    .unwrap();

    let mut harness = Harness::builder()
        .with_size([1280.0, 820.0])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);

    harness.step();
    assert_eq!(harness.state().mode(), WorkbenchMode::Playground);
    assert_eq!(harness.state().viewport_mode(), ViewportMode::Map);

    harness.get_by_label("Split").click();
    harness.step();
    assert_eq!(harness.state().viewport_mode(), ViewportMode::Split);

    harness.get_by_label("FPV").click();
    harness.step();
    assert_eq!(harness.state().viewport_mode(), ViewportMode::Fpv);
    assert_eq!(
        harness.state().sensor_camera_view(),
        mouse_desktop::fpv::SensorCameraView::FirstPerson
    );

    harness.get_by_label("Chase").click();
    harness.step();
    assert_eq!(
        harness.state().sensor_camera_view(),
        mouse_desktop::fpv::SensorCameraView::Chase
    );

    // Enable Drive Around (Cruise) in Playground and step frames to verify smooth roaming.
    harness.get_by_label("Drive Around (Cruise)").click();
    for _ in 0..35 {
        harness.step();
    }
    let cruise_snap = harness.state().runtime().snapshot();
    assert!(cruise_snap.cruise);
    assert_eq!(cruise_snap.wall_contacts, 0);
    assert!(
        cruise_snap.actual_travel_m > 0.05 || cruise_snap.actual_turn_deg > 5.0,
        "Cruise should actively drive Mouse in Playground"
    );
    harness.get_by_label("Drive Around (Cruise)").click();
    harness.step();
    assert!(!harness.state().runtime().snapshot().cruise);

    harness.get_by_label("1st-Person").click();
    harness.step();
    assert_eq!(
        harness.state().sensor_camera_view(),
        mouse_desktop::fpv::SensorCameraView::FirstPerson
    );

    // Switch to Live Rover mode and toggle Camera <-> Sensors 3D and 1st-Person <-> Chase.
    harness.get_by_label("Live Rover").click();
    harness.step();
    assert_eq!(harness.state().mode(), WorkbenchMode::Live);
    assert_eq!(
        harness.state().live_fpv_source(),
        mouse_desktop::fpv::LiveFpvSource::Camera
    );

    harness.get_by_label("Sensors 3D").click();
    harness.step();
    assert_eq!(
        harness.state().live_fpv_source(),
        mouse_desktop::fpv::LiveFpvSource::Sensors3d
    );
    assert!(harness.state().inspector_layout().sensor_3d_camera_pip);
    harness.get_by_label("Cam PiP").click();
    harness.step();
    assert!(!harness.state().inspector_layout().sensor_3d_camera_pip);
    harness.get_by_label("Cam PiP").click();
    harness.step();
    assert!(harness.state().inspector_layout().sensor_3d_camera_pip);
    harness.get_by_label("Chase").click();
    harness.step();
    assert_eq!(
        harness.state().sensor_camera_view(),
        mouse_desktop::fpv::SensorCameraView::Chase
    );

    harness.get_by_label("Split").click();
    harness.step();
    assert_eq!(harness.state().viewport_mode(), ViewportMode::Split);

    harness.get_by_label("Camera").click();
    harness.step();
    assert_eq!(
        harness.state().live_fpv_source(),
        mouse_desktop::fpv::LiveFpvSource::Camera
    );

    harness.get_by_label("2D Map").click();
    harness.step();
    assert_eq!(harness.state().viewport_mode(), ViewportMode::Map);

    // Exercise Full Cockpit (Zen) mode and ultrawide 32:9 side-by-side Split + cylindrical 3D.
    let mut uw_app = MouseApp::new(DesktopConfig {
        mode: WorkbenchMode::Playground,
        viewport_mode: ViewportMode::Split,
        layout: RoomLayout::TwoRooms,
        ..DesktopConfig::default()
    })
    .unwrap();
    uw_app.set_sensor_camera_view(mouse_desktop::fpv::SensorCameraView::Chase);
    let mut uw_harness = Harness::builder()
        .with_size([5120.0, 1440.0])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), uw_app);
    uw_harness.step();
    assert!(!uw_harness.state().zen_cockpit());

    uw_harness.get_by_label("Full Cockpit").click();
    uw_harness.step();
    assert!(uw_harness.state().zen_cockpit());

    uw_harness.state_mut().set_viewport_mode(ViewportMode::Fpv);
    uw_harness.step();
    assert_eq!(uw_harness.state().viewport_mode(), ViewportMode::Fpv);

    uw_harness.get_by_label("Exit Full (Z)").click();
    uw_harness.step();
    assert!(!uw_harness.state().zen_cockpit());
}

#[test]
fn live_drive_around_button_starts_and_stops_onboard_roam() {
    use std::io::{Read, Write};
    use std::net::TcpListener;
    use std::sync::Arc;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::time::Duration;

    let http_l = TcpListener::bind("127.0.0.1:0").unwrap();
    let http_addr = http_l.local_addr().unwrap();
    let _ = http_l.set_nonblocking(true);
    let tcp_l = TcpListener::bind("127.0.0.1:0").unwrap();
    let tcp_addr = tcp_l.local_addr().unwrap();

    let stop = Arc::new(AtomicBool::new(false));
    let stop_http = Arc::clone(&stop);
    let roam_active = Arc::new(AtomicBool::new(false));
    let roam_active_bg = Arc::clone(&roam_active);

    let http_srv = std::thread::spawn(move || {
        while !stop_http.load(Ordering::Relaxed) {
            let Ok((mut s, _)) = http_l.accept() else {
                std::thread::sleep(Duration::from_millis(10));
                continue;
            };
            let _ = s.set_nonblocking(false);
            let mut buf = [0u8; 2048];
            let n = s.read(&mut buf).unwrap_or(0);
            let req = String::from_utf8_lossy(&buf[..n]);
            let active = roam_active_bg.load(Ordering::Relaxed);
            let (code, body) = if req.starts_with("POST /roam") {
                roam_active_bg.store(true, Ordering::Relaxed);
                (
                    "202 Accepted",
                    serde_json::json!({
                        "ok": true,
                        "roam_id": 1,
                        "roam": {
                            "active": true,
                            "id": 1,
                            "mode": "cruise",
                            "elapsed_s": 1.0,
                            "duration_s": 30.0,
                            "distance_m": 0.16,
                            "speed_mps": 0.16,
                            "escaping": false,
                            "target_xy": [0.40, 0.70]
                        }
                    })
                    .to_string(),
                )
            } else if req.starts_with("POST /stop") {
                roam_active_bg.store(false, Ordering::Relaxed);
                ("200 OK", serde_json::json!({"ok": true}).to_string())
            } else if req.starts_with("GET /motion") {
                (
                    "200 OK",
                    serde_json::json!({
                        "motion_enabled": true,
                        "gimbal": {"pan_deg": 0.0, "tilt_deg": 0.0},
                        "roam": {
                            "active": active,
                            "id": 1,
                            "mode": "cruise",
                            "elapsed_s": 1.0,
                            "duration_s": 30.0,
                            "distance_m": 0.16,
                            "speed_mps": 0.16,
                            "escaping": false
                        }
                    })
                    .to_string(),
                )
            } else if req.starts_with("GET /status") {
                (
                    "200 OK",
                    serde_json::json!({
                        "sensor_rig": "centered",
                        "host": {},
                        "esp32": {},
                        "motion": {
                            "motion_enabled": true,
                            "roam": {
                                "active": active,
                                "id": 1,
                                "mode": "cruise",
                                "elapsed_s": 1.0,
                                "duration_s": 30.0,
                                "distance_m": 0.16,
                                "speed_mps": 0.16,
                                "escaping": false,
                                "target_xy": if active { serde_json::json!([0.40, 0.70]) } else { serde_json::Value::Null }
                            }
                        }
                    })
                    .to_string(),
                )
            } else {
                ("200 OK", serde_json::json!({"ok": true}).to_string())
            };
            let reply = format!(
                "HTTP/1.1 {code}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
                body.len()
            );
            let _ = s.write_all(reply.as_bytes());
        }
    });

    let tcp_srv = std::thread::spawn(move || {
        let Ok((mut s, _)) = tcp_l.accept() else {
            return;
        };
        let hello = serde_json::to_string(&moused::StreamEvent::Hello {
            version: 1,
            source: "live".into(),
        })
        .unwrap();
        let _ = writeln!(s, "{hello}");
        let _ = s.flush();
        std::thread::sleep(Duration::from_millis(800));
    });

    let mut app = MouseApp::new(DesktopConfig {
        mode: WorkbenchMode::Live,
        viewport_mode: ViewportMode::Split,
        connect_target: Some(tcp_addr.to_string()),
        ..DesktopConfig::default()
    })
    .unwrap();
    app.live_state_mut()
        .set_http_control_addr_override(Some(http_addr.to_string()));
    app.live_state_mut().connect();

    let mut harness = Harness::builder()
        .with_size([1600.0, 960.0])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);

    for _ in 0..40 {
        harness.step();
        if harness.state().live_state().stage2_motion_enabled {
            break;
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    assert!(harness.state().live_state().stage2_motion_enabled);

    harness.state_mut().live_state_mut().step_armed = true;
    harness.step();

    harness.get_by_label("Drive Around (30s)").click();
    for _ in 0..25 {
        harness.step();
        if roam_active.load(Ordering::Relaxed)
            && harness
                .state()
                .live_state()
                .roam_target_desktop_xy()
                .is_some()
        {
            break;
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    assert!(harness.state().live_state().is_roaming());
    assert!(roam_active.load(Ordering::Relaxed));

    // Switch to Sensors 3D Chase view while roaming to verify live ROAM HUD & 2D target render.
    harness.get_by_label("Sensors 3D").click();
    harness.step();
    harness.get_by_label("Chase").click();
    harness.step();

    // Stop via emergency_stop / red STOP button clears live roam and posts /stop.
    let stop_lbl = format!(
        "STOP ({})",
        harness
            .state()
            .live_state()
            .active_roam_label()
            .expect("active roam label")
    );
    harness.get_by_label(stop_lbl.as_str()).click();
    for _ in 0..25 {
        harness.step();
        if !roam_active.load(Ordering::Relaxed) {
            break;
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    assert!(!harness.state().live_state().is_roaming());
    assert!(!roam_active.load(Ordering::Relaxed));

    stop.store(true, Ordering::Relaxed);
    let _ = http_srv.join();
    let _ = tcp_srv.join();
}

#[test]
fn operator_chat_drawer_opens_on_left_starts_demo_hides_and_disconnects() {
    use mouse_desktop::chat_dock::ChatDockConfig;

    let tmp_dir =
        std::env::temp_dir().join(format!("mouse-desktop-chat-dock-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp_dir);

    let app = MouseApp::new(DesktopConfig {
        chat: ChatDockConfig {
            state_dir: Some(tmp_dir.clone()),
            ..ChatDockConfig::default()
        },
        ..DesktopConfig::default()
    })
    .unwrap();

    let mut harness = Harness::builder()
        .with_size([1600.0, 960.0])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);

    // Starts closed and idle (zero GPU hold on startup).
    assert!(!harness.state().chat_open());
    assert!(!harness.state().chat_connected());

    // Open the left-side Operator Chat drawer from the top-left viewport launcher widget.
    harness.get_by_label("Chat").click();
    harness.step();
    harness.step();
    assert!(harness.state().chat_open());
    assert!(!harness.state().chat_connected());
    harness.get_by_label("Connect");

    // Start offline Demo mode inside the drawer.
    harness.get_by_label("Demo").click();
    harness.step();
    harness.step();
    assert!(harness.state().chat_connected());
    harness.get_by_label("New chat");
    harness.get_by_label("Disconnect chat");

    // Hiding the drawer keeps the active chat session/hold alive and shows the live indicator.
    harness.get_by_label("Hide").click();
    harness.step();
    harness.step();
    assert!(!harness.state().chat_open());
    assert!(harness.state().chat_connected());
    harness.get_by_label("Chat ●").click();
    harness.step();
    harness.step();
    assert!(harness.state().chat_open());
    harness.get_by_label("New chat");

    // Disconnecting drops the runner immediately and returns to the idle setup card.
    harness.get_by_label("Disconnect chat").click();
    harness.run();
    assert!(harness.state().chat_open());
    assert!(!harness.state().chat_connected());
    harness.get_by_label("Connect");

    // Verify the viewport launcher also works in Split view without colliding with FPV controls.
    harness.get_by_label("Hide").click();
    harness.step();
    harness.step();
    harness.get_by_label("Live Playground").click();
    harness.step();
    harness.get_by_label("Split").click();
    harness.step();
    harness.get_by_label("Chat").click();
    harness.step();
    harness.step();
    assert!(harness.state().chat_open());

    let _ = std::fs::remove_dir_all(&tmp_dir);
}

#[test]
fn chat_map_integration_queues_map_pick_and_renders_survey_and_route_overlays() {
    use eframe::egui;
    use mouse_desktop::chat_dock::ChatDockConfig;
    use playtime_chat_ui::{
        ChatEvent, ChatTurn, MouseSpatialAnnotation, SurveyStopAnnotation, ToolStatus, ToolTrace,
        TurnStatus,
    };

    let tmp_dir = std::env::temp_dir().join(format!(
        "mouse-desktop-chat-map-integration-{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&tmp_dir);

    let app = MouseApp::new(DesktopConfig {
        chat: ChatDockConfig {
            state_dir: Some(tmp_dir.clone()),
            ..ChatDockConfig::default()
        },
        ..DesktopConfig::default()
    })
    .unwrap();

    let mut harness = Harness::builder()
        .with_size([1600.0, 960.0])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);

    harness.get_by_label("Live Playground").click();
    harness.step();

    // Right-click on the 2D map viewport opens the Chat map context menu.
    let map_pos = egui::pos2(520.0_f32, 480.0_f32);
    harness.hover_at(map_pos);
    harness.step();
    harness.event(egui::Event::PointerButton {
        pos: map_pos,
        button: egui::PointerButton::Secondary,
        pressed: true,
        modifiers: egui::Modifiers::NONE,
    });
    harness.event(egui::Event::PointerButton {
        pos: map_pos,
        button: egui::PointerButton::Secondary,
        pressed: false,
        modifiers: egui::Modifiers::NONE,
    });
    harness.step();
    harness.get_by_label("Chat: Go to this spot").click();
    harness.step();
    harness.step();

    assert!(harness.state().chat_open());
    assert!(harness.state().chat_map_pin().is_some());
    assert!(
        harness
            .state()
            .chat_pending_prompt()
            .is_some_and(|p| p.contains("x_m=") && p.contains("y_m=")),
        "expected map context menu to queue world coordinates into Chat"
    );

    // Connecting Demo flushes the queued prompt into the live composer and lets us
    // verify Survey + PlannedRoute overlays render cleanly in both 2D Map and Split views.
    harness.get_by_label("Demo").click();
    harness.step();
    harness.step();
    assert!(harness.state().chat_connected());
    assert!(harness.state().chat_pending_prompt().is_none());

    harness
        .state_mut()
        .apply_chat_event_for_test(ChatEvent::HistoryLoaded {
            session_id: "demo-spatial".to_owned(),
            turns: vec![ChatTurn {
                id: "t-spatial".to_owned(),
                prompt: "Survey and plan route".to_owned(),
                status: TurnStatus::Completed,
                tools: vec![
                    ToolTrace {
                        index: 1,
                        name: "survey_from_here".to_owned(),
                        status: ToolStatus::Done,
                        summary: Some("6/6 stops · 1 low hazard(s)".to_owned()),
                        detail: None,
                        started_at_ms: None,
                        elapsed_ms: None,
                        spatial: Some(MouseSpatialAnnotation::Survey {
                            start_x_m: 0.0,
                            start_y_m: 0.0,
                            start_heading_deg: 0.0,
                            stops: vec![
                                SurveyStopAnnotation {
                                    index: 1,
                                    bearing_deg: 0.0,
                                    heading_deg: 0.0,
                                    forward_clearance_m: Some(0.72),
                                    low_hazard: true,
                                    nearest_low_m: Some(0.34),
                                },
                                SurveyStopAnnotation {
                                    index: 2,
                                    bearing_deg: 60.0,
                                    heading_deg: 60.0,
                                    forward_clearance_m: Some(1.40),
                                    low_hazard: false,
                                    nearest_low_m: None,
                                },
                            ],
                        }),
                    },
                    ToolTrace {
                        index: 2,
                        name: "goto".to_owned(),
                        status: ToolStatus::Done,
                        summary: Some("ok".to_owned()),
                        detail: None,
                        started_at_ms: None,
                        elapsed_ms: None,
                        spatial: Some(MouseSpatialAnnotation::PlannedRoute {
                            label: "goto (preview)".to_owned(),
                            dry_run: true,
                            world_waypoints: vec![[0.25, 0.35], [0.55, 0.70]],
                        }),
                    },
                ],
                ..Default::default()
            }],
            context: None,
            needs_recovery: false,
            active_turn: None,
        });
    harness.step();
    harness.get_by_label("Split").click();
    harness.step();

    let _ = std::fs::remove_dir_all(&tmp_dir);
}

#[test]
fn docked_chat_with_multiple_images_preserves_ultrawide_split_viewport() {
    use eframe::egui;
    use mouse_desktop::chat_dock::ChatDockConfig;
    use playtime_chat_ui::{ChatEvent, ChatTurn, TurnImage, TurnStatus};

    let tmp_dir = std::env::temp_dir().join(format!(
        "mouse-desktop-chat-ultrawide-{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&tmp_dir);

    let mut png_bytes = Vec::new();
    let img = image::RgbaImage::from_pixel(640, 480, image::Rgba([40, 120, 180, 255]));
    image::DynamicImage::ImageRgba8(img)
        .write_to(
            &mut std::io::Cursor::new(&mut png_bytes),
            image::ImageFormat::Png,
        )
        .expect("encode png");

    let app = MouseApp::new(DesktopConfig {
        chat: ChatDockConfig {
            state_dir: Some(tmp_dir.clone()),
            ..ChatDockConfig::default()
        },
        ..DesktopConfig::default()
    })
    .unwrap();

    let mut harness = Harness::builder()
        .with_size([2560.0, 1080.0])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);

    harness.get_by_label("Live Playground").click();
    harness.step();
    harness.get_by_label("Split").click();
    harness.step();
    harness.get_by_label("Chat").click();
    harness.step();
    harness.step();
    harness.get_by_label("Demo").click();
    harness.step();
    harness.step();

    let images = (0..4)
        .map(|i| TurnImage {
            id: format!("wide-img-{i}"),
            label: format!("Mouse look frame #{i} (fixed front CSI)"),
            mime: "image/png".to_owned(),
            bytes: png_bytes.clone(),
        })
        .collect();
    harness
        .state_mut()
        .apply_chat_event_for_test(ChatEvent::HistoryLoaded {
            session_id: "demo-wide".to_owned(),
            turns: vec![ChatTurn {
                id: "t-wide".to_owned(),
                prompt: "Inspect around the corner".to_owned(),
                status: TurnStatus::Completed,
                images,
                assistant_text: format!(
                    "- **Summary:** {}",
                    "Long bullet line that must wrap cleanly inside the 460 px chat drawer. "
                        .repeat(5)
                ),
                ..Default::default()
            }],
            context: None,
            needs_recovery: false,
            active_turn: None,
        });
    harness.run_steps(3);

    let drawer_state = egui::containers::panel::PanelState::load(
        &harness.ctx,
        egui::Id::new("operator_chat_drawer"),
    )
    .expect("operator_chat_drawer panel state");
    assert!(
        drawer_state.rect.width() <= 470.0,
        "operator_chat_drawer overflowed on ultrawide Split view: got {} px (expected <= 470 px)",
        drawer_state.rect.width()
    );

    let _ = std::fs::remove_dir_all(&tmp_dir);
}

#[test]
fn live_console_lift_pose_uncertain_surface_and_tactile_ui_renders() {
    use eframe::egui;
    use std::io::{Read, Write};
    use std::net::TcpListener;
    use std::sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    };
    use std::thread;
    use std::time::{Duration, Instant};

    let http_l = TcpListener::bind("127.0.0.1:0").unwrap();
    let http_addr = http_l.local_addr().unwrap();
    let _ = http_l.set_nonblocking(true);
    let tcp_l = TcpListener::bind("127.0.0.1:0").unwrap();
    let tcp_addr = tcp_l.local_addr().unwrap();

    let done = Arc::new(AtomicBool::new(false));
    let done_bg = Arc::clone(&done);
    let requests = Arc::new(Mutex::new(Vec::<(String, String)>::new()));
    let reqs_bg = Arc::clone(&requests);
    let server = thread::spawn(move || {
        while !done_bg.load(Ordering::Relaxed) {
            let Ok((mut s, _)) = http_l.accept() else {
                thread::sleep(Duration::from_millis(5));
                continue;
            };
            let _ = s.set_nonblocking(false);
            let mut buf = [0u8; 4096];
            let n = s.read(&mut buf).unwrap_or(0);
            let raw = String::from_utf8_lossy(&buf[..n]).into_owned();
            let line0 = raw.lines().next().unwrap_or("").to_owned();
            let body = raw
                .split_once("\r\n\r\n")
                .map(|(_, b)| b.to_owned())
                .unwrap_or_default();
            if let Ok(mut g) = reqs_bg.lock() {
                g.push((line0.clone(), body));
            }
            let resp = if line0.starts_with("POST /stop") {
                r#"{"ok":true,"lift_acknowledged":true}"#.to_owned()
            } else if line0.starts_with("POST /map/reset") {
                r#"{"ok":true,"pose_uncertain":false}"#.to_owned()
            } else if line0.starts_with("GET /motion") {
                r#"{"ok":true,"motion_enabled":true,"gimbal":{"pan_deg":0.0,"tilt_deg":0.0}}"#
                    .to_owned()
            } else if line0.starts_with("GET /status") {
                serde_json::json!({
                    "started_unix_s": 1000,
                    "motion": {
                        "motion_enabled": true,
                        "lift_latched": true,
                        "lift_event_id": 42
                    },
                    "console": {
                        "enabled": true,
                        "connected": true,
                        "lift_latched": true,
                        "lift_hold_active": true,
                        "lift_event_id": 42,
                        "surface": {
                            "surface": "rough",
                            "vib_rms_mg": 145,
                            "vib_ema_mg": 120.0,
                            "rough_streak_ms": 500,
                            "rough_transitions": 2,
                            "rough_active": true,
                            "age_ms": 100
                        }
                    },
                    "world": {
                        "map_epoch": 1,
                        "mono_ms": 5000,
                        "pose": { "x_m": 0.0, "y_m": 0.0, "heading_deg": 0.0 },
                        "pose_uncertain": true,
                        "pose_uncertain_reason": "console_lift",
                        "tactile_obstacles": [{
                            "id": 1,
                            "x_m": 0.0,
                            "y_m": 0.45,
                            "radius_m": 0.08,
                            "dir": "front",
                            "peak_mg": 560,
                            "hits": 2,
                            "expires_mono_ms": 95000
                        }]
                    },
                    "host": {}
                })
                .to_string()
            } else {
                r#"{"ok":true,"landmarks":[],"tracked_low_obstacles":[]}"#.to_owned()
            };
            let reply = format!(
                "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{resp}",
                resp.len()
            );
            let _ = s.write_all(reply.as_bytes());
        }
    });

    let app = MouseApp::new(DesktopConfig {
        mode: WorkbenchMode::Live,
        viewport_mode: ViewportMode::Split,
        ..DesktopConfig::default()
    })
    .unwrap();

    let mut harness = Harness::builder()
        .with_size([1440.0, 960.0])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);

    {
        let live = harness.state_mut().live_state_mut();
        live.target = tcp_addr.to_string();
        live.set_http_control_addr_override(Some(http_addr.to_string()));
        live.connect();
    }

    // Wait for DiagnosticsWorker + Stage2Client Probe to populate live lift/surface/tactile state.
    let deadline = Instant::now() + Duration::from_secs(3);
    while Instant::now() < deadline {
        harness.step();
        let live = harness.state().live_state();
        if live.stage2_motion_enabled
            && live.motion_diag.lift_latched
            && live.motion_diag.lift_event_id == Some(42)
            && !live.tactile_obstacles.is_empty()
        {
            break;
        }
        thread::sleep(Duration::from_millis(15));
    }
    harness.run_steps(2);

    harness.get_by_label("Acknowledge Lift (#42)");
    harness.get_by_label("LATCHED LIFT CUTOUT (#42)");
    harness.get_by_label("POSE UNCERTAIN (console_lift)");
    harness.get_by_label(
        "Surface: rough · 145 mg (EMA 120 mg) · 2 rough edges · ROUGH (~0.8× cruise)",
    );
    harness.get_by_label("Tactile bumps: 1 active on map");

    // B2: Focusing Acknowledge Lift (#42) and pressing Space MUST send ordinary STOP (`{}`),
    // never AcknowledgeLift!
    harness.get_by_label("Acknowledge Lift (#42)").focus();
    harness.run_steps(2);
    harness.key_press(egui::Key::Space);
    harness.run_steps(3);

    let deadline = Instant::now() + Duration::from_secs(2);
    let mut saw_plain_stop = false;
    while Instant::now() < deadline && !saw_plain_stop {
        harness.step();
        if let Ok(g) = requests.lock() {
            for (line0, body) in g.iter() {
                if line0.starts_with("POST /stop ")
                    && let Ok(v) = serde_json::from_str::<serde_json::Value>(body)
                {
                    assert_ne!(
                        v.get("acknowledge_lift").and_then(|b| b.as_bool()),
                        Some(true),
                        "Space with focused Acknowledge Lift must NEVER acknowledge lift"
                    );
                    saw_plain_stop = true;
                }
            }
        }
        thread::sleep(Duration::from_millis(10));
    }
    assert!(saw_plain_stop, "Space should dispatch plain POST /stop");

    // Explicit click on Acknowledge Lift (#42) and Reset Map (Keep Landmarks) dispatches both.
    harness.get_by_label("Acknowledge Lift (#42)").click();
    harness.run_steps(2);
    harness.get_by_label("Reset Map (Keep Landmarks)").click();
    harness.run_steps(2);

    let deadline = Instant::now() + Duration::from_secs(2);
    let mut saw_ack_42 = false;
    let mut saw_reset = false;
    while Instant::now() < deadline && !(saw_ack_42 && saw_reset) {
        harness.step();
        if let Ok(g) = requests.lock() {
            for (line0, body) in g.iter() {
                if line0.starts_with("POST /stop ")
                    && let Ok(v) = serde_json::from_str::<serde_json::Value>(body)
                    && v["acknowledge_lift"] == true
                    && v["lift_event_id"] == 42
                {
                    saw_ack_42 = true;
                }
                if line0.starts_with("POST /map/reset?keep_landmarks=1 ") {
                    saw_reset = true;
                }
            }
        }
        thread::sleep(Duration::from_millis(10));
    }
    assert!(
        saw_ack_42,
        "clicking Acknowledge Lift (#42) should POST explicit ack"
    );
    assert!(
        saw_reset,
        "clicking Reset Map should POST /map/reset?keep_landmarks=1"
    );

    // Exercise Sensors 3D + Full Cockpit rendering with lift warning and tactile obstacles.
    harness.get_by_label("Sensors 3D").click();
    harness.run_steps(2);
    harness.get_by_label("Full Cockpit").click();
    harness.run_steps(2);

    harness.state_mut().live_state_mut().disconnect();
    drop(tcp_l);
    done.store(true, Ordering::SeqCst);
    let _ = server.join();
}

#[test]
fn inspection_layers_and_playground_rigs_leave_patrol_calibration_alone() {
    use mouse_desktop::fpv::SensorCameraView;
    use mouse_sim::rig::SensorRig;
    let app = MouseApp::new(DesktopConfig {
        mode: WorkbenchMode::Playground,
        viewport_mode: ViewportMode::Fpv,
        ..Default::default()
    })
    .unwrap();
    let mut h = Harness::builder()
        .with_size([1460., 980.])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);
    h.step();
    let d03 = SensorRig::Centered.lidar();
    assert_eq!(h.state().runtime().physical_mount(), &d03);
    assert_eq!(h.state().active_mount(), &d03);
    h.get_by_label("Orbit").click();
    h.run_steps(2);
    assert_eq!(h.state().sensor_camera_view(), SensorCameraView::Orbit);
    for layer in ["LiDAR", "ToF", "Camera FOV", "Clearance", "Reflex"] {
        // Both the Layers inspector and the FPV toolbar bind to the same flags.
        let toolbar = h.query_all_by_label(layer).last().unwrap();
        toolbar.click();
        h.run_steps(2);
    }
    h.state_mut().set_estimated_mount(Mount {
        forward_offset_m: 0.08,
        ..d03.clone()
    });
    assert_eq!(h.state().runtime().physical_mount(), &d03);
    assert_eq!(h.state().active_mount().forward_offset_m, 0.08);
    h.get_by_label("Simulated Patrol").click();
    h.step();
    assert_eq!(h.state().active_mount(), &Mount::mouse());
    h.get_by_label("Live Playground").click();
    h.step();
    h.get_by_label("Original").click();
    h.step();
    assert_eq!(h.state().runtime().physical_mount(), &Mount::mouse());
    assert_eq!(h.state().active_mount(), &Mount::mouse());
    h.get_by_label("D03").click();
    h.step();
    assert_eq!(h.state().active_mount(), &d03);
    assert!(!h.state().runtime().last_samples().is_empty());
}

#[test]
fn test_lane_and_depth_bench_keep_physical_inputs_separate() {
    use mouse_sim::depth::Fixture;
    let app = MouseApp::new(DesktopConfig {
        mode: WorkbenchMode::Playground,
        viewport_mode: ViewportMode::Fpv,
        ..Default::default()
    })
    .unwrap();
    let mut h = Harness::builder()
        .with_size([1460., 1000.])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);
    h.step();
    h.get_by_label("Test lane").click();
    h.run_steps(3);
    let lane = h.state().runtime().room().lane.unwrap();
    assert_eq!(
        (lane.front, lane.rear),
        (Fixture::LowBox, Fixture::StepDown)
    );
    assert_eq!(
        h.state().sensor_camera_view(),
        mouse_desktop::fpv::SensorCameraView::Orbit
    );
    h.get_by_label("Clear lane").click();
    h.run_steps(3);
    let room = h.state().runtime().room();
    assert_eq!(room.fixtures().count(), 0);
    let frame = *h.state().runtime().depth_window().last().unwrap();
    h.get_by_label("Depth bench").click();
    h.run_steps(3);
    h.get_by_label("Rotate input 180°").click();
    h.run_steps(2);
    assert_eq!(
        h.state().runtime().depth_window().last().unwrap().front,
        frame.front
    );
    h.get_by_label("Square wall").click();
    h.run_steps(2);
    h.get_by_label("Use source mount").click();
    h.run_steps(2);
    h.get_by_label("Original").click();
    h.run_steps(2);
    assert!(
        h.state()
            .runtime()
            .depth_window()
            .last()
            .unwrap()
            .rear
            .is_none()
    );
    assert_eq!(h.state().runtime().room().fixtures().count(), 0);
}

#[test]
fn time_machine_scrubs_examples_and_resumes_the_untouched_playground() {
    use eframe::egui::{Context, Key};
    use serde_json::json;

    let app = MouseApp::new(DesktopConfig {
        mode: WorkbenchMode::Playground,
        layout: RoomLayout::TestLane,
        ..DesktopConfig::default()
    })
    .unwrap();
    let mut h = Harness::builder()
        .with_size([1280., 960.])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);
    h.run_steps(5);
    h.key_press(Key::Space);
    h.run_steps(2);
    h.get_by_label("Resume Playground");
    let before = h.state().runtime().snapshot();
    let inputs = h.state().runtime().recorded_commands().len();
    let ctx = Context::default();
    assert!(
        h.state_mut()
            .execute_control_request(&ctx, &json!({"cmd":"playground.action","action":"reset"}))
            .is_err()
    );
    h.get_by_label("Rear drop").click();
    h.run_steps(2);
    h.get_by_label("Reverse");
    h.get_by_label("Stop");
    h.get_by_label("0.30 s · 181.5 mm");
    h.key_press(Key::Home);
    h.run_steps(2);
    h.get_by_label("1 of 76");
    h.key_press(Key::ArrowRight);
    h.run_steps(2);
    h.get_by_label("2 of 76");
    h.get_by_label("Rear drop  0.20 s").click();
    h.run_steps(2);
    h.get_by_label("11 of 76");
    h.get_by_label("Map").click();
    h.key_press(Key::Space);
    h.run_steps(3);
    h.get_by_label("Pause");
    h.get_by_label("Belief").click();
    h.run_steps(2);
    h.get_by_label("My drive").click();
    h.run_steps(2);
    let rt = h.state().runtime();
    assert_eq!(before.tick_count, rt.snapshot().tick_count);
    assert_eq!(before.scan_seq, rt.snapshot().scan_seq);
    assert_eq!(before.pose, rt.pose());
    assert_eq!(inputs, rt.recorded_commands().len());
    h.key_press(Key::Escape);
    h.run_steps(4);
    assert!(h.state().runtime().snapshot().tick_count > before.tick_count);
    h.get_by_label("Time machine").click();
    h.run_steps(2);
    h.get_by_label("Resume Playground").click();
    h.run_steps(2);
    h.get_by_label("Reset playground").click();
    h.step();
    assert_eq!(h.state().runtime().snapshot().tick_count, 0);
}

#[test]
fn time_machine_keyboard_respects_ray_edits_and_focused_buttons() {
    use eframe::egui::Key;
    let app = MouseApp::new(DesktopConfig {
        mode: WorkbenchMode::Playground,
        layout: RoomLayout::TestLane,
        ..DesktopConfig::default()
    })
    .unwrap();
    let mut h = Harness::builder()
        .with_size([1280., 960.])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);
    h.key_press(Key::Space);
    h.run_steps(2);
    h.get_by_label("Rear drop").click();
    h.run_steps(2);
    h.get_by_label("16 of 76");
    h.query_all_by_label("Ray").last().unwrap().click();
    h.run_steps(2);
    assert!(h.ctx.text_edit_focused());
    for key in [
        Key::ArrowLeft,
        Key::ArrowRight,
        Key::End,
        Key::Home,
        Key::Space,
        Key::Escape,
    ] {
        h.key_press(key);
        h.run_steps(2);
        h.get_by_label("16 of 76");
        h.get_by_label("Play");
    }
    h.get_by_label("Resume Playground").focus();
    h.run_steps(2);
    h.key_press(Key::Space);
    h.run_steps(2);
    h.get_by_label("Pause");
    h.get_by_label("Resume Playground");
}

#[test]
fn time_machine_starts_fresh_at_the_restored_checkpoint() {
    use eframe::egui::{Context, Key};
    use serde_json::json;
    let mut app = MouseApp::new(DesktopConfig {
        mode: WorkbenchMode::Playground,
        layout: RoomLayout::TestLane,
        ..Default::default()
    })
    .unwrap();
    let ctx = Context::default();
    for action in [
        "set_live_scanning",
        "single_scan",
        "single_scan",
        "checkpoint",
        "single_scan",
        "restore",
    ] {
        app.execute_control_request(
            &ctx,
            &json!({"cmd":"playground.action","action":action,"enabled":false}),
        )
        .unwrap();
    }
    assert_eq!(app.runtime().depth_window().last().unwrap().ms, 200);
    let mut h = Harness::builder()
        .with_size([1280., 960.])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);
    h.key_press(Key::Space);
    h.run_steps(2);
    h.get_by_label("1 of 1");
    h.get_by_label("Rear drop  0.20 s");
}

#[test]
fn live_rover_displays_mirror_oled_console_pages_standby_and_charged_badge() {
    use eframe::egui::Context;
    use moused::{
        StreamEvent,
        daemon::CONSOLE_CANVAS_BYTES,
        motion::OledStatus,
        oled_pixel::{OledMouseActor, OledScene, base64_encode},
        power::{BatteryLevel, PowerState, TetherState},
    };
    use serde_json::json;
    use std::io::{Read, Write};
    use std::net::TcpListener;
    use std::sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    };
    use std::thread;
    use std::time::{Duration, Instant};

    let http_l = TcpListener::bind("127.0.0.1:0").unwrap();
    let http_addr = http_l.local_addr().unwrap();
    let _ = http_l.set_nonblocking(true);
    let tcp_l = TcpListener::bind("127.0.0.1:0").unwrap();
    let tcp_addr = tcp_l.local_addr().unwrap();
    let _ = tcp_l.set_nonblocking(true);

    // Build a real 128x32 OLED bitmap (charging + charge_alert_reached checkmark icon).
    let mut oled_actor = OledMouseActor::new();
    let oled_fb = oled_actor.render_frame(
        &OledStatus {
            v_volts: Some(12.36),
            soc_pct: Some(91.0),
            remaining_minutes: None,
            power_w: Some(4.8),
            ipv4: None,
            wifi_rssi_dbm: None,
            cpu_temp_c: Some(47.0),
            power_state: "charging",
            battery_level: "ok",
            tether_state: "connected",
            charge_alert_reached: true,
            fw_ver: Some(8),
            critical_shutdown_in_s: None,
            standby: false,
            standby_shift_step: 0,
        },
        &OledScene::Idle,
        false,
    );
    let oled_b64 = base64_encode(oled_fb.as_bytes());
    let mut canvas_pixels = vec![0x11u8; CONSOLE_CANVAS_BYTES];
    canvas_pixels[0] = 0x2F;
    let canvas_b64 = base64_encode(&canvas_pixels);

    let done = Arc::new(AtomicBool::new(false));
    let done_tcp = Arc::clone(&done);
    let tcp_server = thread::spawn(move || {
        let power_ev = StreamEvent::Power {
            mono_ms: 5000,
            state: PowerState::Charging,
            level: BatteryLevel::Ok,
            tether_state: TetherState::Connected,
            v_volts: 12.36,
            ema_v: 12.35,
            dv_dt_v_per_min: 0.01,
            soc_pct: 91.0,
            remaining_wh: 26.8,
            remaining_minutes: None,
            remaining_to_low_minutes: None,
            ema_load_w: Some(4.8),
            soc_calibrated: false,
            charge_alert_soc_pct: Some(90.0),
            charge_alert_reached: true,
            recent_event: Some("charge_target_reached".to_owned()),
        };
        let tel_ev = StreamEvent::Telemetry {
            mono_ms: 5000,
            v_volts: 12.36,
            pan_deg: None,
            tilt_deg: None,
            odl_cm: 0.0,
            odr_cm: 0.0,
            el_ticks: Some(0),
            er_ticks: Some(0),
            l_mps: 0.0,
            r_mps: 0.0,
            gz_raw: 0,
            raw_esp32: None,
        };
        let line = format!(
            "{}\n{}\n",
            serde_json::to_string(&tel_ev).unwrap(),
            serde_json::to_string(&power_ev).unwrap()
        );
        while !done_tcp.load(Ordering::Relaxed) {
            let Ok((mut s, _)) = tcp_l.accept() else {
                thread::sleep(Duration::from_millis(10));
                continue;
            };
            let _ = s.set_nonblocking(false);
            let _ = s.write_all(line.as_bytes());
            let _ = s.flush();
            while !done_tcp.load(Ordering::Relaxed) {
                thread::sleep(Duration::from_millis(25));
            }
        }
    });

    let active_page = Arc::new(Mutex::new("face".to_owned()));
    let standby_usb_off = Arc::new(AtomicBool::new(false));
    let page_posts = Arc::new(Mutex::new(Vec::<String>::new()));

    let done_http = Arc::clone(&done);
    let page_http = Arc::clone(&active_page);
    let standby_http = Arc::clone(&standby_usb_off);
    let posts_http = Arc::clone(&page_posts);
    let http_server = thread::spawn(move || {
        while !done_http.load(Ordering::Relaxed) {
            let Ok((mut s, _)) = http_l.accept() else {
                thread::sleep(Duration::from_millis(5));
                continue;
            };
            let _ = s.set_nonblocking(false);
            let mut buf = [0u8; 4096];
            let n = s.read(&mut buf).unwrap_or(0);
            let raw = String::from_utf8_lossy(&buf[..n]).into_owned();
            let line0 = raw.lines().next().unwrap_or("").to_owned();
            let body = raw
                .split_once("\r\n\r\n")
                .map(|(_, b)| b.to_owned())
                .unwrap_or_default();
            let usb_off = standby_http.load(Ordering::Relaxed);
            let resp = if line0.starts_with("POST /console") {
                if let Ok(v) = serde_json::from_str::<serde_json::Value>(&body)
                    && let Some(p) = v.get("page").and_then(|x| x.as_str())
                {
                    *page_http.lock().unwrap() = p.to_owned();
                    posts_http.lock().unwrap().push(p.to_owned());
                }
                json!({"ok": true, "page": *page_http.lock().unwrap()}).to_string()
            } else if line0.starts_with("GET /oled") {
                json!({
                    "ok": true,
                    "mode": "pixel",
                    "layout": "instrument_single_row",
                    "pixel_capable": true,
                    "bitmap_b64": oled_b64,
                    "lines": ["91% 4.8W", "", "", ""],
                    "override_active": false,
                    "source": null
                })
                .to_string()
            } else if line0.starts_with("GET /console") {
                let page = page_http.lock().unwrap().clone();
                json!({
                    "enabled": true,
                    "connected": !usb_off,
                    "session_ready": !usb_off,
                    "fw": "mouse-console-0.3",
                    "page": page,
                    "backlight_pct": 85,
                    "imu_ok": true,
                    "standby_usb_off": usb_off,
                    "display": {
                        "mood": "happy",
                        "pill": "CHARGED",
                        "txt": "91% charged (target 90%) - ready to unplug!",
                        "gaze": [0, 0],
                        "batt_mv": 12360,
                        "soc": 91,
                        "chg": true,
                        "tether": true,
                        "oct": [1600, 1250, 920, 650, 1800, 1400, 820, 520],
                        "f_mm": 640,
                        "f_drop": false,
                        "r_mm": 0,
                        "r_drop": false,
                        "lifted": false,
                        "shutdown": false,
                        "temp_c": 47
                    },
                    "imu": {
                        "pitch_deg": 1.2,
                        "roll_deg": -0.8,
                        "yaw_dps": 0.0,
                        "vib_rms_mg": 14,
                        "surface": "still",
                        "cal_locked": true,
                        "fresh": true
                    },
                    "canvas": {
                        "id": 7,
                        "title": "ARENA SKETCH",
                        "subtitle": "91% READY",
                        "show": true,
                        "palette_rgb565": [0x0000, 0x07FF, 0xF81F, 0xFFFF, 0x07E0, 0xFFE0, 0xF800, 0x001F, 0x7BEF, 0x39E7, 0xFD20, 0x8410, 0x0410, 0x8010, 0x0400, 0xFFFF],
                        "pixels_b64": canvas_b64
                    }
                })
                .to_string()
            } else if line0.starts_with("GET /motion") {
                r#"{"ok":true,"motion_enabled":true,"gimbal":{"pan_deg":0.0,"tilt_deg":0.0}}"#
                    .to_owned()
            } else if line0.starts_with("GET /status") {
                json!({
                    "started_unix_s": 1000,
                    "standby": {
                        "mode": if usb_off { "standby" } else { "active" },
                        "usb_vbus_off": usb_off
                    },
                    "motion": { "motion_enabled": true },
                    "world": {
                        "map_epoch": 1,
                        "mono_ms": 5000,
                        "pose": { "x_m": 0.0, "y_m": 0.0, "heading_deg": 0.0 }
                    },
                    "host": {}
                })
                .to_string()
            } else {
                r#"{"ok":true,"landmarks":[],"tracked_low_obstacles":[]}"#.to_owned()
            };
            let reply = format!(
                "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{resp}",
                resp.len()
            );
            let _ = s.write_all(reply.as_bytes());
        }
    });

    let app = MouseApp::new(DesktopConfig {
        mode: WorkbenchMode::Live,
        viewport_mode: ViewportMode::Split,
        ..DesktopConfig::default()
    })
    .unwrap();

    let mut harness = Harness::builder()
        .with_size([1520.0, 960.0])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);

    {
        let live = harness.state_mut().live_state_mut();
        live.target = tcp_addr.to_string();
        live.set_http_control_addr_override(Some(http_addr.to_string()));
        live.connect();
    }

    let deadline = Instant::now() + Duration::from_secs(4);
    while Instant::now() < deadline {
        harness.step();
        let live = harness.state().live_state();
        if live.power.as_ref().is_some_and(|p| p.charge_alert_reached)
            && live
                .oled_display
                .as_ref()
                .is_some_and(|o| o.bitmap.is_some())
            && live
                .console_display
                .as_ref()
                .is_some_and(|c| c.connected && c.canvas.is_some())
        {
            break;
        }
        thread::sleep(Duration::from_millis(15));
    }
    harness.run_steps(3);

    // 1. Charged ready-to-unplug badge and both display headers render cleanly.
    harness.get_by_label("Ready to unplug (≥90%)");
    harness.get_by_label("0.91\" OLED · 128×32");
    harness.get_by_label("1.69\" Console · 240×280");

    // 2. Click "Art" page pill -> dispatches POST /console {"page":"canvas"}.
    harness.get_by_label("Art").scroll_to_me();
    harness.run_steps(1);
    harness.get_by_label("Art").click();
    let deadline_art = Instant::now() + Duration::from_secs(2);
    while Instant::now() < deadline_art {
        harness.step();
        if page_posts.lock().unwrap().iter().any(|p| p == "canvas")
            && harness
                .state()
                .live_state()
                .console_display
                .as_ref()
                .is_some_and(|c| c.page == "canvas")
        {
            break;
        }
        thread::sleep(Duration::from_millis(15));
    }
    assert!(
        page_posts.lock().unwrap().iter().any(|p| p == "canvas"),
        "clicking Art button must POST page=canvas"
    );

    // 3. Control API (`state` + `live.console_page`) reports display state & switches pages.
    let ctx = Context::default();
    let st = harness
        .state_mut()
        .execute_control_request(&ctx, &json!({"cmd": "state"}))
        .unwrap();
    assert_eq!(st["live"]["charge_alert_reached"], true);
    assert_eq!(st["live"]["charge_alert_soc_pct"], 90.0);
    assert_eq!(st["live"]["displays"]["oled_has_bitmap"], true);
    assert_eq!(st["live"]["displays"]["console_connected"], true);
    assert_eq!(st["live"]["displays"]["console_page"], "canvas");
    assert_eq!(st["live"]["displays"]["console_pill"], "CHARGED");
    assert_eq!(st["live"]["displays"]["console_has_canvas"], true);

    let page_res = harness
        .state_mut()
        .execute_control_request(&ctx, &json!({"cmd": "live.console_page", "page": "radar"}))
        .unwrap();
    assert_eq!(page_res["dispatched"], true);
    let deadline_radar = Instant::now() + Duration::from_secs(2);
    while Instant::now() < deadline_radar {
        harness.step();
        if page_posts.lock().unwrap().iter().any(|p| p == "radar") {
            break;
        }
        thread::sleep(Duration::from_millis(15));
    }
    assert!(
        page_posts.lock().unwrap().iter().any(|p| p == "radar"),
        "live.console_page ctl command must POST page=radar"
    );

    // 4. Switching mock rover into USB-off standby renders the standby screen-off badge cleanly.
    standby_usb_off.store(true, Ordering::Relaxed);
    harness
        .state_mut()
        .live_state_mut()
        .request_diagnostics_refresh();
    let deadline_sb = Instant::now() + Duration::from_secs(2);
    while Instant::now() < deadline_sb {
        harness.step();
        if harness
            .state()
            .live_state()
            .console_display
            .as_ref()
            .is_some_and(|c| c.standby_usb_off)
        {
            break;
        }
        thread::sleep(Duration::from_millis(15));
    }
    harness.run_steps(2);
    harness.get_by_label("USB STANDBY");

    harness.state_mut().live_state_mut().disconnect();
    done.store(true, Ordering::Relaxed);
    let _ = http_server.join();
    let _ = tcp_server.join();
}

#[test]
fn time_machine_trials_open_at_contact_and_return_to_the_frozen_drive() {
    use eframe::egui::Key;
    use std::time::{Duration, Instant};

    let app = MouseApp::new(DesktopConfig {
        mode: WorkbenchMode::Playground,
        ..DesktopConfig::default()
    })
    .unwrap();
    let mut h = Harness::builder()
        .with_size([1050., 740.])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);
    h.run_steps(4);
    h.get_by_label("Trials").click();
    h.run_steps(3);
    h.get_by_label("Obstacle trials");
    let before = h.state().runtime().snapshot();
    let inputs = h.state().runtime().recorded_commands().len();
    let deadline = Instant::now() + Duration::from_secs(15);
    while h.query_by_label("Low box · Baseline").is_none() {
        assert!(Instant::now() < deadline, "first pair did not finish");
        std::thread::sleep(Duration::from_millis(15));
        h.step();
    }
    h.get_by_label("B failed").click();
    h.run_steps(2);
    assert!(h.query_by_label("Low box · Baseline").is_none());
    h.get_by_label("Any failure").click();
    h.run_steps(2);
    h.get_by_label("Low box · Baseline").click();
    h.run_steps(3);
    h.get_by_label("Back to trials");
    h.get_by_label("Contact");
    h.get_by_label("Mouse B").click();
    h.run_steps(2);
    h.get_by_label("Split view").click();
    h.run_steps(2);
    h.get_by_label("Map").click();
    h.key_press(Key::Home);
    h.run_steps(2);
    h.get_by_label("1 of 141");
    h.get_by_label("A contact  1.84 s").click();
    h.run_steps(2);
    h.get_by_label("93 of 141");
    h.key_press(Key::Escape);
    h.run_steps(2);
    h.get_by_label("Navigation").click();
    h.run_steps(2);
    let deadline = Instant::now() + Duration::from_secs(15);
    while h.query_by_label("Offset doorway · Baseline").is_none() {
        assert!(
            Instant::now() < deadline,
            "first navigation run did not finish"
        );
        std::thread::sleep(Duration::from_millis(15));
        h.step();
    }
    h.get_by_label("Offset doorway · Baseline").click();
    h.run_steps(3);
    h.get_by_label("Track the clearest forward arc");
    h.get_by_label("C arcs").click();
    h.run_steps(2);
    h.get_by_label("Split view").click();
    h.run_steps(2);
    h.get_by_label("Mouse A").click();
    h.run_steps(2);
    h.get_by_label("Mouse C").click();
    h.run_steps(2);
    h.key_press(Key::Home);
    h.run_steps(2);
    h.get_by_label("1 of 336");
    h.get_by_label("C steer  0.30 s").click();
    h.run_steps(2);
    h.get_by_label("16 of 336");
    h.key_press(Key::Escape);
    h.run_steps(2);
    h.get_by_label("My drive").click();
    h.run_steps(2);
    h.get_by_label("Shadow");
    let rt = h.state().runtime();
    assert_eq!(before.tick_count, rt.snapshot().tick_count);
    assert_eq!(before.scan_seq, rt.snapshot().scan_seq);
    assert_eq!(before.pose, rt.pose());
    assert_eq!(inputs, rt.recorded_commands().len());
    h.key_press(Key::Escape);
    h.run_steps(4);
    assert!(h.state().runtime().snapshot().tick_count > before.tick_count);
}

#[test]
fn trials_cli_reports_every_pair_without_a_display() {
    let cmd = || Command::new(env!("CARGO_BIN_EXE_mouse-desktop"));
    let report = cmd()
        .env_remove("DISPLAY")
        .env_remove("WAYLAND_DISPLAY")
        .args(["trials", "--json"])
        .output()
        .unwrap();
    assert!(report.status.success());
    let json: serde_json::Value = serde_json::from_slice(&report.stdout).unwrap();
    let pairs = json["trials"].as_array().unwrap();
    let labels: std::collections::HashSet<_> = pairs
        .iter()
        .map(|p| {
            let case = &p["case"];
            assert_eq!(p["scores"].as_array().unwrap().len(), 2);
            (
                case["scenario"].as_str().unwrap(),
                case["profile"]["name"].as_str().unwrap(),
            )
        })
        .collect();
    assert_eq!(labels.len(), 48);
    assert_eq!(pairs.len(), 48);
    assert_eq!(json["totals"][1]["successes"], 48);
    assert_eq!(json["totals"][1]["contacts"], 0);
    assert_eq!(json["totals"][1]["blocked"], 0);
    for side in 0..2 {
        let totals = &json["totals"][side];
        assert_eq!(totals["runs"], pairs.len());
        assert_eq!(totals["passable"], 18);
        assert_eq!(totals["hazards"], 24);
        let contacts = pairs
            .iter()
            .filter(|row| row["scores"][side]["contact_ms"].is_number())
            .count();
        assert_eq!(totals["contacts"], contacts);
    }
    assert!(
        !cmd()
            .args(["trials", "--unknown"])
            .output()
            .unwrap()
            .status
            .success()
    );
}

#[test]
fn navigation_benchmark_measures_all_three_independent_drives() {
    let output = Command::new(env!("CARGO_BIN_EXE_mouse-desktop"))
        .env_remove("DISPLAY")
        .env_remove("WAYLAND_DISPLAY")
        .args(["trials", "--navigation", "--json"])
        .output()
        .unwrap();
    assert!(output.status.success());
    let report: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    let rows = report["trials"].as_array().unwrap();
    assert_eq!(rows.len(), 36);
    assert_eq!(report["policies"].as_array().unwrap().len(), 3);
    let mut min = f64::INFINITY;
    for row in rows {
        let scores = row["scores"].as_array().unwrap();
        assert_eq!(scores.len(), 3);
        let c = &scores[2];
        assert!(c["contact_ms"].is_null());
        let nav = &c["navigation"];
        assert!(nav["finish_ms"].is_number(), "{row}");
        min = min.min(nav["min_gap_mm"].as_f64().unwrap());
        match row["case"]["scenario"].as_str().unwrap() {
            "BlockedRamp" => assert_eq!(c["verdict"], "Stopped"),
            "DeadEnd" => assert_eq!(c["verdict"], "Recovered"),
            _ => assert_eq!(c["verdict"], "Passed"),
        }
    }
    let totals = &report["totals"][2];
    assert_eq!(totals["successes"], 36);
    assert_eq!(totals["contacts"], 0);
    assert_eq!(totals["navigation"]["below_buffer"], 0);
    assert_eq!(totals["navigation"]["min_gap_mm"], min);
    assert!(min >= 25.);
}

#[test]
fn click_to_drive_uses_the_playground_map_and_replay_leaves_it_paused() {
    use eframe::egui::{self, Key};
    let app = MouseApp::new(DesktopConfig {
        mode: WorkbenchMode::Playground,
        layout: RoomLayout::TwoRooms,
        viewport_mode: ViewportMode::Fpv,
        ..Default::default()
    })
    .unwrap();
    let mut h = Harness::builder()
        .with_size([1460., 940.])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);
    h.run_steps(3);
    h.get_by_label("Click to drive").click();
    h.run_steps(3);
    assert_eq!(h.state().viewport_mode(), ViewportMode::Split);
    h.get_by_label("2D Map").click();
    h.run_steps(3);
    for x in [375., 182.] {
        let pos = egui::pos2(x, 300.);
        h.hover_at(pos);
        h.step();
        for pressed in [true, false] {
            h.event(egui::Event::PointerButton {
                pos,
                pressed,
                button: egui::PointerButton::Primary,
                modifiers: Default::default(),
            });
            h.step();
        }
        h.run_steps(12);
        let rt = h.state().runtime();
        let frame = rt.drive_frame().unwrap();
        assert!(rt.driving());
        assert!((frame.goal[0] - (x as f64 - 375.) / 168.).abs() < 0.15);
        assert!(frame.goal[1] > 1.0);
        assert!(!frame.route.is_empty());
    }
    h.get_by_label("Predicted gap");
    let goal = h.state().runtime().drive_frame().unwrap().goal;
    h.get_by_label("Slip + delay + bias").click();
    h.run_steps(3);
    assert!(h.state().runtime().drive_frame().is_none());
    h.get_by_label("A · Wheels").click();
    h.run_steps(3);
    h.get_by_label("All ghosts").click();
    h.run_steps(2);
    h.get_by_label("Run again").click();
    h.run_steps(40);
    let rt = h.state().runtime();
    let reading = rt.localization().unwrap();
    assert_eq!(reading.settings.mode, mouse_sim::localization::Mode::Wheels);
    assert_eq!(
        reading.settings.profile,
        mouse_sim::localization::Profile::Drift
    );
    assert_eq!(rt.drive_frame().unwrap().goal, goal);
    assert!(reading.corrections > 1);
    assert_ne!(rt.navigation_pose(), rt.pose());
    h.get_by_label("C arcs").click();
    h.run_steps(2);
    h.key_press(Key::Space);
    h.run_steps(2);
    let paused = h.state().runtime().snapshot();
    let destination = h.state().runtime().drive_frame().unwrap().clone();
    let frozen = h.state().runtime().localization();
    h.get_by_label("Previous fix").click();
    h.run_steps(3);
    h.get_by_label("Next fix").click();
    h.run_steps(3);
    assert_eq!(frozen, h.state().runtime().localization());
    h.get_by_label("C arcs");
    h.key_press(Key::Home);
    h.run_steps(2);
    h.key_press(Key::End);
    h.run_steps(2);
    h.get_by_label("Orbit").click();
    h.run_steps(2);
    assert_eq!(paused.tick_count, h.state().runtime().snapshot().tick_count);
    assert!(std::sync::Arc::ptr_eq(
        &destination,
        h.state().runtime().drive_frame().unwrap()
    ));
    h.get_by_label("Resume Playground").click();
    h.run_steps(3);
    assert!(h.state().runtime().driving());
    h.key_press(Key::Escape);
    h.run_steps(2);
    assert!(h.state().runtime().drive_frame().is_none());
    assert_eq!(
        h.state().runtime().snapshot().last_commanded_wheels,
        (0., 0.)
    );
    h.get_by_label("Live Rover").click();
    h.run_steps(2);
    assert!(h.query_by_label("Click to drive").is_none());
    assert!(h.query_by_label("C · Full fusion").is_none());
}

#[test]
fn mission_map_pause_replay_and_checkpoint_preserve_the_queue() {
    use eframe::egui::{self, Key};
    use mouse_sim::mission::Phase;
    let app = MouseApp::new(DesktopConfig {
        mode: WorkbenchMode::Playground,
        layout: RoomLayout::TwoRooms,
        viewport_mode: ViewportMode::Map,
        ..Default::default()
    })
    .unwrap();
    let mut h = Harness::builder()
        .with_size([1460., 940.])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);
    h.run_steps(3);
    h.get_by_label("Mission").click();
    h.run_steps(3);
    for pos in [egui::pos2(309., 389.), egui::pos2(576., 322.)] {
        h.hover_at(pos);
        h.step();
        for pressed in [true, false] {
            h.event(egui::Event::PointerButton {
                pos,
                pressed,
                button: egui::PointerButton::Primary,
                modifiers: Default::default(),
            });
            h.step();
        }
        h.run_steps(2);
    }
    let draft = h.state().runtime().mission().unwrap().clone();
    assert_eq!(draft.stops.len(), 2);
    h.get_by_label("Slip + delay + bias").click();
    h.run_steps(3);
    assert_eq!(h.state().runtime().mission().unwrap(), &draft);
    h.get_by_label("Start mission").click();
    h.run_steps(45);
    assert!(h.state().runtime().driving());
    h.get_by_label("Pause mission").click();
    h.run_steps(15);
    let rt = h.state().runtime();
    let paused = rt.mission().unwrap().clone();
    assert_eq!(paused.phase, Phase::Paused);
    assert_eq!(rt.snapshot().last_commanded_wheels, (0., 0.));
    let tick = rt.snapshot().tick_count;
    h.key_press(Key::Space);
    h.run_steps(3);
    h.get_by_label("Previous leg").click();
    h.run_steps(3);
    h.get_by_label("Next leg");
    h.key_press(Key::End);
    h.run_steps(2);
    assert_eq!(tick, h.state().runtime().snapshot().tick_count);
    assert_eq!(h.state().runtime().mission().unwrap(), &paused);
    h.get_by_label("Resume Playground").click();
    h.run_steps(3);
    h.get_by_label("Checkpoint").click();
    h.run_steps(3);
    h.get_by_label("Return now").click();
    h.run_steps(3);
    assert_eq!(h.state().runtime().mission().unwrap().skipped(), 2);
    h.get_by_label("Restore").click();
    h.run_steps(3);
    assert_eq!(h.state().runtime().mission().unwrap(), &paused);
    h.get_by_label("Resume mission").click();
    h.run_steps(3);
    assert!(h.state().runtime().driving());
    h.key_press(Key::Escape);
    h.run_steps(2);
    assert!(!h.state().runtime().has_destination());
    assert!(h.query_by_label("C · Full fusion").is_none());
}

#[test]
fn explore_and_return_displays_its_time_budget_and_frozen_selection_in_replay() {
    let app = MouseApp::new(DesktopConfig {
        mode: WorkbenchMode::Playground,
        layout: RoomLayout::TwoRooms,
        viewport_mode: ViewportMode::Map,
        ..Default::default()
    })
    .unwrap();
    let mut h = Harness::builder()
        .with_size([1460., 940.])
        .build_ui_state(|ui, app: &mut MouseApp| app.draw(ui), app);
    h.run_steps(3);
    h.get_by_label("Mission").click();
    h.run_steps(3);
    h.get_by_label("Explore & return").click();
    h.run_steps(12);
    let m = h.state().runtime().mission().unwrap().clone();
    let e = m.exploration.as_ref().unwrap();
    assert_eq!(e.seconds, 60);
    assert!(e.decision.chosen().is_some());
    h.get_by_label("Forecast");
    h.key_press(eframe::egui::Key::Space);
    h.run_steps(3);
    h.get_by_label("Forecast");
    assert_eq!(h.state().runtime().mission().unwrap(), &m);
    h.get_by_label("Resume Playground").click();
    h.run_steps(3);
    h.get_by_label("Return now").click();
    h.run_steps(3);
    assert!(h.state().runtime().mission().unwrap().returning());
}
