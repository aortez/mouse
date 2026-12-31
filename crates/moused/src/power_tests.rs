use super::*;

#[test]
fn detects_charger_attach_detach_and_ignores_motor_sag_rebound() {
    let mut tracker = PowerTracker::new(None);
    let mut t = 0u64;
    // Boot at 11.20 V idle: charging estimate and tether must start Unknown, not Discharging.
    let boot = tracker.observe(t, 1_700_000_000, 11.20, true);
    assert_eq!(boot.len(), 1);
    assert_eq!(boot[0].kind, PowerEventKind::Boot);
    assert_eq!(tracker.snapshot().state, PowerState::Unknown);
    assert_eq!(tracker.snapshot().tether_state, TetherState::Unknown);

    // Stay idle for 10 s at 11.20 V.
    for _ in 0..20 {
        t += 500;
        assert!(
            tracker
                .observe(t, 1_700_000_000 + t / 1000, 11.20, true)
                .is_empty()
        );
    }

    // Simulate a 2 s motor burst sagging 11.20 -> 10.75 V, then rebounding back to 11.20 V
    // followed by slow +0.025 V/min post-drive chemical relaxation over 60 s.
    for _ in 0..10 {
        t += 200;
        let _ = tracker.observe(t, 1_700_000_000 + t / 1000, 10.75, false);
    }
    for step in 0..120 {
        t += 500;
        let relaxed_v = 11.20 + 0.025 * (step as f64 / 120.0);
        let evs = tracker.observe(t, 1_700_000_000 + t / 1000, relaxed_v, true);
        assert!(
            !evs.iter()
                .any(|e| e.kind == PowerEventKind::ChargerAttached),
            "motor sag rebound / slow relaxation must never trigger false ChargerAttached: {evs:?}"
        );
    }
    assert_eq!(tracker.snapshot().state, PowerState::Unknown);

    // Plug in AC charger while idle: sustained +0.55 V jump (11.20 -> 11.75 V for > 3 s).
    let mut attached = false;
    for _ in 0..24 {
        t += 500;
        let evs = tracker.observe(t, 1_700_000_000 + t / 1000, 11.75, true);
        if evs
            .iter()
            .any(|e| e.kind == PowerEventKind::ChargerAttached)
        {
            attached = true;
        }
    }
    assert!(
        attached,
        "expected ChargerAttached on sustained +0.55 V idle jump"
    );
    assert_eq!(tracker.snapshot().state, PowerState::Charging);
    assert_eq!(tracker.snapshot().tether_state, TetherState::Connected);

    // Wait 10 s at 11.80 V, then unplug AC charger: sustained -0.45 V drop (11.80 -> 11.35 V).
    for _ in 0..20 {
        t += 500;
        let _ = tracker.observe(t, 1_700_000_000 + t / 1000, 11.80, true);
    }
    let mut detached = false;
    for _ in 0..24 {
        t += 500;
        let evs = tracker.observe(t, 1_700_000_000 + t / 1000, 11.35, true);
        if evs
            .iter()
            .any(|e| e.kind == PowerEventKind::ChargerDetached)
        {
            detached = true;
        }
    }
    assert!(
        detached,
        "expected ChargerDetached on sustained -0.45 V idle drop"
    );
    assert_eq!(tracker.snapshot().state, PowerState::Discharging);
    // Voltage drop alone never proves the physical cord is disconnected.
    assert_eq!(tracker.snapshot().tether_state, TetherState::Unknown);
}

#[test]
fn ignores_brief_voltage_dip_and_camera_load_step_while_charging() {
    let mut tracker = PowerTracker::new(None);
    let mut t = 0u64;
    // Start charging at 12.22 V @ 5.5 W idle (simulate steady charging plateau).
    let _ = tracker.observe_with_bus(t, 1_700_000_000, 12.40, true, Some(0.45), Some(5.5));
    assert_eq!(tracker.snapshot().state, PowerState::Charging);
    assert_eq!(tracker.snapshot().tether_state, TetherState::Connected);

    // Settle at 12.22 V @ 5.54 W for 70 s (reproducing the 23:21:33 pre-incident plateau).
    for _ in 0..140 {
        t += 500;
        let evs = tracker.observe_with_bus(
            t,
            1_700_000_000 + t / 1000,
            12.22,
            true,
            Some(0.45),
            Some(5.54),
        );
        assert!(
            !evs.iter()
                .any(|e| e.kind == PowerEventKind::ChargerDetached),
            "steady plateau should stay charging: {evs:?}"
        );
    }

    // Reproduce the exact 23:21:37 incident: camera load jumps 5.54 W -> 7.50 W and bus sags
    // 0.05 V (12.22 -> 12.17 V) for 10 s, then settles at 12.19 V @ 6.94 W for 30 s.
    for i in 0..80 {
        t += 500;
        let (v, w) = if i < 20 { (12.17, 7.50) } else { (12.19, 6.94) };
        let evs =
            tracker.observe_with_bus(t, 1_700_000_000 + t / 1000, v, true, Some(w / v), Some(w));
        assert!(
            !evs.iter()
                .any(|e| e.kind == PowerEventKind::ChargerDetached),
            "camera load step / 0.05 V dip must not emit false ChargerDetached: {evs:?}"
        );
    }
    assert_eq!(tracker.snapshot().state, PowerState::Charging);
    assert_eq!(tracker.snapshot().tether_state, TetherState::Connected);

    // Also verify a 0.5 s dip without any power_w telemetry does not falsely detach.
    for _ in 0..2 {
        t += 250;
        let evs = tracker.observe(t, 1_700_000_000 + t / 1000, 12.15, true);
        assert!(
            !evs.iter()
                .any(|e| e.kind == PowerEventKind::ChargerDetached),
            "0.5 s dip must not falsely detach: {evs:?}"
        );
    }
    assert_eq!(tracker.snapshot().state, PowerState::Charging);
}

#[test]
fn operator_tether_confirmation_is_overridden_if_charging_is_later_inferred() {
    let mut tracker = PowerTracker::new(None);
    let mut t = 0u64;
    let _ = tracker.observe(t, 1_700_000_000, 11.40, true);
    assert_eq!(tracker.snapshot().tether_state, TetherState::Unknown);
    assert!(!tracker.snapshot().tether_state.is_safe_for_motion());

    let ev = tracker
        .set_tether_state(
            TetherState::Disconnected,
            "operator",
            t + 500,
            1_700_000_001,
        )
        .expect("expected TetherChanged event");
    assert_eq!(ev.kind, PowerEventKind::TetherChanged);
    assert_eq!(tracker.snapshot().tether_state, TetherState::Disconnected);
    assert!(tracker.snapshot().tether_state.is_safe_for_motion());

    // Settle idle, then plug charger in (+0.45 V sustained) -> auto-latches TetherState::Connected.
    for _ in 0..20 {
        t += 500;
        let _ = tracker.observe(t, 1_700_000_000 + t / 1000, 11.40, true);
    }
    for _ in 0..24 {
        t += 500;
        let _ = tracker.observe(t, 1_700_000_000 + t / 1000, 11.85, true);
    }
    assert_eq!(tracker.snapshot().state, PowerState::Charging);
    assert_eq!(tracker.snapshot().tether_state, TetherState::Connected);
    assert!(!tracker.snapshot().tether_state.is_safe_for_motion());
}

#[test]
fn enforces_low_and_critical_hysteresis_and_writes_jsonl_log() {
    let log_path =
        std::env::temp_dir().join(format!("mouse-power-log-{}.jsonl", std::process::id()));
    let _ = fs::remove_file(&log_path);
    let mut tracker = PowerTracker::new(Some(log_path.clone()));
    let mut t = 0u64;
    let _ = tracker.observe(t, 1_700_000_000, 11.00, true);

    // Verify brief 1.5 s motor-sag dips below 10.35 V do NOT bounce BatteryLow.
    for _ in 0..3 {
        t += 500;
        let evs = tracker.observe_with_bus(
            t,
            1_700_000_000 + t / 1000,
            10.28,
            false,
            Some(1.8),
            Some(19.0),
        );
        assert!(
            !evs.iter().any(|e| e.kind == PowerEventKind::BatteryLow),
            "brief motor sag must not emit BatteryLow: {evs:?}"
        );
    }
    assert_eq!(tracker.snapshot().level, BatteryLevel::Ok);
    // Rebound back above 10.35 V clears debounce timer cleanly.
    for _ in 0..4 {
        t += 500;
        let _ = tracker.observe_with_bus(
            t,
            1_700_000_000 + t / 1000,
            10.60,
            true,
            Some(0.5),
            Some(5.4),
        );
    }

    // Sustained discharge below 10.35 V (> 3 s hold) -> Low with cycle runtime & Ah/Wh summary.
    let mut low_detail = None;
    for _ in 0..24 {
        t += 500;
        let evs = tracker.observe_with_bus(
            t,
            1_700_000_000 + t / 1000,
            10.25,
            true,
            Some(0.6),
            Some(6.3),
        );
        if let Some(ev) = evs.iter().find(|e| e.kind == PowerEventKind::BatteryLow) {
            low_detail = Some(ev.detail.clone());
        }
    }
    let low_detail = low_detail.expect("expected sustained BatteryLow");
    assert!(
        low_detail.contains("Wh)"),
        "expected cycle Wh summary: {low_detail}"
    );
    assert_eq!(tracker.snapshot().level, BatteryLevel::Low);

    // Slight bounce to 10.44 V must stay Low due to +0.15 V hysteresis (LOW_EXIT_V = 10.50 V).
    for _ in 0..12 {
        t += 500;
        let _ = tracker.observe(t, 1_700_000_000 + t / 1000, 10.44, true);
    }
    assert_eq!(tracker.snapshot().level, BatteryLevel::Low);

    // Discharge below 10.10 V (> 1 s hold) -> Critical.
    let mut saw_crit = false;
    for _ in 0..20 {
        t += 500;
        let evs = tracker.observe(t, 1_700_000_000 + t / 1000, 9.95, true);
        saw_crit |= evs
            .iter()
            .any(|e| e.kind == PowerEventKind::BatteryCritical);
    }
    assert!(saw_crit);
    assert_eq!(tracker.snapshot().level, BatteryLevel::Critical);

    // Charge back up to 11.20 V (> 3 s hold) -> Recovered to Ok.
    let mut saw_rec = false;
    for _ in 0..30 {
        t += 500;
        let evs = tracker.observe(t, 1_700_000_000 + t / 1000, 11.20, true);
        saw_rec |= evs
            .iter()
            .any(|e| e.kind == PowerEventKind::BatteryRecovered);
    }
    assert!(saw_rec);
    assert_eq!(tracker.snapshot().level, BatteryLevel::Ok);

    let lines = fs::read_to_string(&log_path).unwrap();
    let _ = fs::remove_file(&log_path);
    assert!(lines.contains("\"battery_low\""));
    assert!(lines.contains("\"battery_critical\""));
    assert!(lines.contains("\"battery_recovered\""));
}

#[test]
fn rotates_power_jsonl_and_caps_backup_count() {
    let dir = std::env::temp_dir().join(format!("mouse-power-rotate-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    let base = dir.join("power.jsonl");

    for i in 0..12u64 {
        let ev = PowerEvent {
            unix_s: 1_700_000_000 + i,
            mono_ms: i * 1000,
            kind: PowerEventKind::ChargerAttached,
            v_volts: 11.80,
            prev_v_volts: Some(11.40),
            detail: format!("rotation test event #{i:02}"),
        };
        append_jsonl_rotating(&base, &ev, 160, 3).unwrap();
    }

    assert!(base.exists());
    assert!(rotated_path(&base, 1).exists());
    assert!(rotated_path(&base, 2).exists());
    assert!(rotated_path(&base, 3).exists());
    assert!(!rotated_path(&base, 4).exists());

    let active = fs::read_to_string(&base).unwrap();
    assert!(active.contains("rotation test event #11"));
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn estimates_load_compensated_soc_and_runtime_on_battery_vs_charger() {
    assert_eq!(estimate_soc_from_ocv(9.80), 0.0);
    assert_eq!(estimate_soc_from_ocv(10.30), 0.0);
    assert!((estimate_soc_from_ocv(11.35) - 50.0).abs() < 0.01);
    assert_eq!(estimate_soc_from_ocv(12.31), 100.0);
    assert_eq!(estimate_soc_from_ocv(12.60), 100.0);

    let mut tracker = PowerTracker::new(None);
    // Unplugged at 11.82 V under 6.8 W (~0.575 A -> OCV ~11.96 V -> ~79% SoC on Molicel P28A).
    tracker.observe_with_bus(0, 1_700_000_000, 11.82, true, Some(0.575), Some(6.8));
    let snap = tracker.snapshot();
    assert!(
        (75.0..=84.0).contains(&snap.soc_pct),
        "expected ~79% SoC at 11.82V/6.8W, got {}",
        snap.soc_pct
    );
    let mins = snap
        .remaining_minutes
        .expect("runtime estimate should be present off-charger");
    assert!(
        (135.0..=170.0).contains(&mins),
        "expected ~150 min remaining at 6.8W on 21.6 Wh pack, got {mins}"
    );
    assert!(!snap.soc_calibrated);

    // Opening camera jumps load by +2 W and sags bus voltage by 0.04 V: load-compensated
    // SoC should stay steady within ~1% instead of dropping sharply.
    let soc_before = snap.soc_pct;
    for step in 1..=40 {
        tracker.observe_with_bus(
            step * 50,
            1_700_000_000 + step / 20,
            11.78,
            true,
            Some(0.745),
            Some(8.8),
        );
    }
    let soc_after = tracker.snapshot().soc_pct;
    assert!(
        (soc_after - soc_before).abs() < 1.5,
        "load-compensated SoC drifted too much on camera load step: {soc_before} -> {soc_after}"
    );

    // When charging, runtime countdown is suppressed (None).
    let mut chg = PowerTracker::new(None);
    chg.observe_with_bus(0, 1_700_000_000, 12.40, true, Some(0.45), Some(5.5));
    assert_eq!(chg.snapshot().state, PowerState::Charging);
    assert!(chg.snapshot().remaining_minutes.is_none());
}

#[test]
fn persists_hybrid_fuel_gauge_across_restarts_and_calibrates_on_full_discharge() {
    let dir = std::env::temp_dir().join(format!("mouse-power-state-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    let state_path = dir.join("power_state.json");

    // 1. Start near full charge (12.24 V) and discharge ~18.0 Wh down to Low (10.55 V).
    let mut tracker = PowerTracker::with_config(None, Some(state_path.clone()), 0);
    let mut t_ms = 0u64;
    let unix0 = 1_700_100_000u64;
    tracker.observe_with_bus(t_ms, unix0, 12.24, true, Some(0.50), Some(6.1));
    tracker.set_tether_state(TetherState::Disconnected, "operator", t_ms, unix0);
    assert!(tracker.snapshot().soc_pct > 95.0);

    // Simulate 1800 ticks * 4 s = 2.0 hours at 9.0 W = 18.0 Wh discharged while sagging to 10.75 V.
    for i in 1..=1800u64 {
        t_ms += 4_000;
        let frac = i as f64 / 1800.0;
        let v = 12.24 - (12.24 - 10.75) * frac;
        tracker.observe_with_bus(t_ms, unix0 + t_ms / 1000, v, true, Some(0.80), Some(9.0));
    }
    let pre_restart = tracker.snapshot();
    assert!((pre_restart.cycle_wh - 18.0).abs() < 0.2, "{pre_restart:?}");
    tracker.save_state();
    assert!(state_path.exists());

    // 2. Quick daemon restart 30 s later: restores cycle_wh & SoC, but NEVER restores Disconnected tether.
    let mut restarted = PowerTracker::with_config(None, Some(state_path.clone()), 0);
    let restart_unix = unix0 + t_ms / 1000 + 30;
    restarted.observe_with_bus(0, restart_unix, 10.75, true, Some(0.80), Some(9.0));
    let post_restart = restarted.snapshot();
    assert_eq!(post_restart.tether_state, TetherState::Unknown);
    assert_eq!(post_restart.tether_source, "boot_unknown");
    assert!(
        (post_restart.cycle_wh - 18.0).abs() < 0.25,
        "quick restart must preserve active discharge cycle_wh: got {}",
        post_restart.cycle_wh
    );
    assert!(post_restart.cycle_duration_s >= 7_000);

    // 3. Cross below LOW_ENTER_V (10.35 V) for > 3 s -> auto-calibrates usable_wh (~18.0 / 0.90 = 20.0 Wh).
    let mut saw_cal = false;
    let mut rt_ms = 0u64;
    for _ in 0..24 {
        rt_ms += 500;
        let evs = restarted.observe_with_bus(
            rt_ms,
            restart_unix + rt_ms / 1000,
            10.25,
            true,
            Some(0.80),
            Some(8.4),
        );
        saw_cal |= evs.iter().any(|e| e.kind == PowerEventKind::PackCalibrated);
    }
    assert!(saw_cal, "full-to-low run must auto-calibrate pack capacity");
    let cal_snap = restarted.snapshot();
    assert!(cal_snap.soc_calibrated);
    assert!(
        (19.5..=20.6).contains(&cal_snap.usable_wh),
        "expected ~20.0 Wh calibrated pack capacity, got {}",
        cal_snap.usable_wh
    );

    // 4. Long power-off (24 h later, recharged to 12.20 V): learned usable_wh persists, stale cycle does NOT.
    let mut next_day = PowerTracker::with_config(None, Some(state_path.clone()), 0);
    next_day.observe_with_bus(0, restart_unix + 86_400, 12.20, true, Some(0.45), Some(5.5));
    let nd = next_day.snapshot();
    assert!(nd.soc_calibrated);
    assert!((nd.usable_wh - cal_snap.usable_wh).abs() < 0.05);
    assert!(nd.cycle_wh < 0.01);

    // 5. Legacy v2 persisted state (calibrated under pre-empirical 10.60 V / 0.95 thresholds)
    //    upgrades cleanly back to the empirical USABLE_PACK_WH default instead of keeping stale Wh.
    let v2_path = dir.join("legacy_v2_state.json");
    let legacy = PersistedPowerState {
        version: 2,
        saved_unix_s: restart_unix + 86_400,
        soc_pct: 50.0,
        usable_wh: 14.99,
        soc_calibrated: true,
        last_v_volts: 11.30,
        last_state: PowerState::Discharging,
        cycle_wh: 0.0,
        cycle_ah: 0.0,
        cycle_duration_s: 0,
        cycle_start_v: 12.20,
        full_start_anchor: false,
        calib_eligible: false,
        calib_discharge_wh: 0.0,
        calib_start_v: 0.0,
        charging_estimator_active: false,
        charge_overpotential_v: 0.0,
        charge_anchor_v: 0.0,
        charge_alert_latched: false,
        charge_alert_latched_soc_pct: None,
    };
    fs::write(&v2_path, serde_json::to_vec(&legacy).unwrap()).unwrap();
    let mut upgraded = PowerTracker::with_config(None, Some(v2_path), 0);
    upgraded.observe_with_bus(0, restart_unix + 86_500, 11.30, true, Some(0.65), Some(7.4));
    assert_eq!(upgraded.snapshot().usable_wh, USABLE_PACK_WH);
    assert!(!upgraded.snapshot().soc_calibrated);

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn sustained_critical_battery_counts_down_cancels_on_recovery_and_triggers_safe_shutdown() {
    let mut tracker = PowerTracker::with_config(None, None, 60);
    let unix0 = 1_700_200_000u64;
    // Boot into Critical at 9.95 V off-charger: one sample alone must NOT arm shutdown.
    tracker.observe(0, unix0, 9.95, true);
    assert_eq!(tracker.snapshot().level, BatteryLevel::Critical);
    assert_eq!(tracker.snapshot().critical_shutdown_in_s, None);
    assert!(
        tracker.poll_safe_shutdown(60_000, unix0 + 60).is_none(),
        "telemetry silence after a single boot sample must never trigger safe shutdown"
    );

    // Fresh periodic critical telemetry confirms Critical and counts down cleanly.
    let mut t = 65_000u64;
    for _ in 0..20 {
        tracker.observe(t, unix0 + t / 1000, 9.95, true);
        t += 500;
    }
    assert!(tracker.poll_safe_shutdown(t, unix0 + t / 1000).is_none());
    assert_eq!(tracker.snapshot().critical_shutdown_in_s, Some(50));

    // Sustained voltage recovery cancels the countdown completely.
    for _ in 0..24 {
        t += 500;
        tracker.observe(t, unix0 + t / 1000, 11.40, true);
    }
    assert_eq!(tracker.snapshot().level, BatteryLevel::Ok);
    assert_eq!(tracker.snapshot().critical_shutdown_in_s, None);

    // Drop back into Critical and feed continuous fresh telemetry for 60 s -> fires once.
    let mut fired = 0usize;
    for _ in 0..140 {
        t += 500;
        tracker.observe(t, unix0 + t / 1000, 9.90, true);
        if tracker.poll_safe_shutdown(t, unix0 + t / 1000).is_some() {
            fired += 1;
        }
    }
    assert_eq!(
        fired, 1,
        "sustained fresh critical telemetry must emit SafeShutdown once"
    );
}

#[test]
fn small_voltage_rebound_at_critical_cannot_cancel_safe_shutdown_indefinitely() {
    let unix0 = 1_700_200_000u64;

    // Case A: Physical GPIO switch reports Disconnected -> 9.99 V -> 10.05 V rebound must
    // NOT infer charging and must still fire right at 60 s.
    let mut with_gpio = PowerTracker::with_config(None, None, 60);
    with_gpio.set_tether_state(TetherState::Disconnected, "gpio_switch", 0, unix0);
    let mut fired_at_s = None;
    for m in (0u64..=120_000).step_by(50) {
        let v = if m < 16_000 { 9.99 } else { 10.05 };
        with_gpio.observe_with_bus(m, unix0 + m / 1000, v, true, Some(0.6), Some(6.0));
        if m % 250 == 0 {
            with_gpio.set_tether_state(
                TetherState::Disconnected,
                "gpio_switch",
                m,
                unix0 + m / 1000,
            );
        }
        if with_gpio.poll_safe_shutdown(m, unix0 + m / 1000).is_some() {
            fired_at_s = Some(m / 1000);
            break;
        }
    }
    assert_eq!(fired_at_s, Some(60));
    assert_ne!(with_gpio.snapshot().state, PowerState::Charging);

    // Case B: Even without a GPIO switch, a 9.99 V -> 10.05 V rebound below CRIT_EXIT_V
    // only gets a bounded grace window (<= 30 s) and STILL triggers safe shutdown.
    let mut no_gpio = PowerTracker::with_config(None, None, 60);
    let mut no_gpio_fired_at_s = None;
    for m in (0u64..=180_000).step_by(50) {
        let v = if m < 16_000 { 9.99 } else { 10.05 };
        no_gpio.observe_with_bus(m, unix0 + m / 1000, v, true, Some(0.6), Some(6.0));
        if no_gpio.poll_safe_shutdown(m, unix0 + m / 1000).is_some() {
            no_gpio_fired_at_s = Some(m / 1000);
            break;
        }
    }
    assert!(
        no_gpio_fired_at_s.is_some_and(|s| s <= 95),
        "expected bounded grace and shutdown <= 95 s without GPIO, got {no_gpio_fired_at_s:?}"
    );
}

#[test]
fn docked_external_power_time_never_pollutes_pack_calibration() {
    let mut learned = Vec::new();
    for dock_s in [0u64, 7_200u64] {
        let mut p = PowerTracker::with_config(None, None, 0);
        let unix = 1_700_200_000u64;
        let mut cur_tether = TetherState::Unknown;
        let mut cal_wh = None;
        for tick in 0..(dock_s + 9_400) * 20 {
            let elapsed = tick * 50;
            let discharge = (tick.saturating_sub(dock_s * 20) as f64 / 20.0).min(9_000.0);
            let tether = if tick < dock_s * 20 {
                TetherState::Connected
            } else {
                TetherState::Disconnected
            };
            if cur_tether != tether {
                p.set_tether_state(tether, "gpio_switch", elapsed, unix + elapsed / 1000);
                cur_tether = tether;
            }
            let v = 12.20 - 1.95 * discharge / 9_000.0;
            for ev in p.observe_with_bus(
                elapsed,
                unix + elapsed / 1000,
                v,
                true,
                Some(6.0 / v),
                Some(6.0),
            ) {
                if ev.kind == PowerEventKind::PackCalibrated {
                    cal_wh = Some(p.snapshot().usable_wh);
                }
            }
        }
        learned.push(cal_wh.expect("full discharge must calibrate pack capacity"));
    }
    assert!(
        (learned[0] - learned[1]).abs() < 0.05,
        "docked time must not inflate calibrated usable_wh: 0s={} vs 7200s={}",
        learned[0],
        learned[1]
    );
    assert!(
        (15.2..=16.5).contains(&learned[1]),
        "expected ~15.8 Wh calibrated pack, got {}",
        learned[1]
    );
}

#[test]
fn safe_shutdown_failure_retries_after_backoff_and_cancels_on_recovery() {
    let mut tracker = PowerTracker::with_config(None, None, 10);
    let unix0 = 1_700_300_000u64;
    let mut t = 0u64;
    let mut first_fired = false;
    while t <= 12_000 {
        tracker.observe(t, unix0 + t / 1000, 9.90, true);
        if tracker.poll_safe_shutdown(t, unix0 + t / 1000).is_some() {
            first_fired = true;
            break;
        }
        t += 500;
    }
    assert!(first_fired);

    // Report host poweroff failure -> must clear latch and retry after SAFE_SHUTDOWN_RETRY_SECS.
    let fail_ev = tracker.report_safe_shutdown_failed(t, unix0 + t / 1000, "sudo exit 1");
    assert!(fail_ev.detail.contains("retrying"));
    assert_eq!(
        tracker.snapshot().critical_shutdown_in_s,
        Some(SAFE_SHUTDOWN_RETRY_SECS)
    );

    let fail_t = t;
    let mut retried_at = None;
    for _ in 0..40 {
        t += 500;
        tracker.observe(t, unix0 + t / 1000, 9.90, true);
        if tracker.poll_safe_shutdown(t, unix0 + t / 1000).is_some() {
            retried_at = Some(t - fail_t);
            break;
        }
    }
    assert_eq!(retried_at, Some(SAFE_SHUTDOWN_RETRY_SECS * 1000));

    // Fail again, then recover voltage before retry expires -> retry must cancel.
    tracker.report_safe_shutdown_failed(t, unix0 + t / 1000, "sudo exit 1");
    for _ in 0..24 {
        t += 500;
        tracker.observe(t, unix0 + t / 1000, 11.40, true);
        assert!(tracker.poll_safe_shutdown(t, unix0 + t / 1000).is_none());
    }
    assert_eq!(tracker.snapshot().level, BatteryLevel::Ok);
    assert_eq!(tracker.snapshot().critical_shutdown_in_s, None);
}

#[test]
fn reads_physical_tether_gpio_active_high_and_active_low() {
    let dir = std::env::temp_dir().join(format!("mouse-tether-gpio-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    let pin = dir.join("value");

    fs::write(&pin, "1\n").unwrap();
    assert_eq!(read_tether_gpio(&pin, false), Some(TetherState::Connected));
    assert_eq!(
        read_tether_gpio(&pin, true),
        Some(TetherState::Disconnected)
    );

    fs::write(&pin, "0\n").unwrap();
    assert_eq!(
        read_tether_gpio(&pin, false),
        Some(TetherState::Disconnected)
    );
    assert_eq!(read_tether_gpio(&pin, true), Some(TetherState::Connected));

    fs::write(&pin, "bogus\n").unwrap();
    assert_eq!(read_tether_gpio(&pin, false), None);

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn replays_overnight_charger_float_and_gentle_unplug_without_cycle_pollution() {
    // Replays the observed Dec 22-23 rover timeline where the 3S charger climbed slowly from
    // 11.97 V -> 12.21 V under ~6.3 W idle load, floated at 12.20-12.21 V for 1 h, saw a
    // +1.5 W camera load step while still on charger, and was then unplugged (12.21 -> 11.81 V).
    let mut tracker = PowerTracker::new(None);
    let unix0 = 1_798_007_350u64;
    let mut saw_attach = false;
    let mut saw_full = false;
    let mut saw_detach = false;

    // Phase 1 (0..45 min): slow CV climb 11.97 -> 12.16 V at 6.5 W with 0.01 V quantization.
    for step in 0..2_700u64 {
        let t_ms = step * 1_000;
        let raw_v = 11.97 + 0.19 * (step as f64 / 2_700.0);
        let q_v = (raw_v * 100.0).round() / 100.0;
        let w = if step % 30 < 3 { 7.4 } else { 6.3 };
        for ev in tracker.observe_with_bus(t_ms, unix0 + step, q_v, true, Some(w / q_v), Some(w)) {
            if ev.kind == PowerEventKind::ChargerAttached {
                saw_attach = true;
            }
        }
    }
    assert!(
        saw_attach,
        "slow CV climb under steady load must infer ChargerAttached, state={:?}",
        tracker.snapshot().state
    );
    assert_eq!(tracker.snapshot().state, PowerState::Charging);
    assert_eq!(tracker.snapshot().tether_state, TetherState::Connected);
    assert!(tracker.snapshot().remaining_minutes.is_none());
    assert!(tracker.snapshot().remaining_to_low_minutes.is_none());

    // Phase 2 (45..95 min): float plateau at 12.20-12.21 V (including a 10 min +1.5 W camera
    // load burst causing -0.04 V IR sag that must NOT trigger a false detach).
    for step in 2_700..5_700u64 {
        let t_ms = step * 1_000;
        let camera_on = (4_200..4_800).contains(&step);
        let (v, w) = if camera_on {
            (12.17, 7.6)
        } else {
            (12.21, 6.1)
        };
        for ev in tracker.observe_with_bus(t_ms, unix0 + step, v, true, Some(w / v), Some(w)) {
            if ev.kind == PowerEventKind::ChargeFull {
                saw_full = true;
            }
            assert_ne!(
                ev.kind,
                PowerEventKind::ChargerDetached,
                "camera load step during float plateau must not falsely detach: {ev:?}"
            );
        }
    }
    assert!(
        saw_full,
        "sustained 12.21 V float plateau must emit ChargeFull, state={:?}",
        tracker.snapshot().state
    );
    assert_eq!(tracker.snapshot().state, PowerState::Full);

    // Phase 3 (95..125 min): unplug from float (12.21 -> 12.04 V over first 5 min, then
    // -0.010 V/min down to 11.79 V with 0.01 V quantization and periodic CPU bursts).
    for i in 0..1_800u64 {
        let step = 5_700 + i;
        let t_ms = step * 1_000;
        let base_v = if i < 300 {
            12.21 - 0.17 * (i as f64 / 300.0)
        } else {
            12.04 - 0.25 * ((i - 300) as f64 / 1_500.0)
        };
        let (v_raw, w) = if i % 15 == 0 {
            (base_v - 0.02, 7.5)
        } else {
            (base_v, 6.6)
        };
        let q_v = (v_raw * 100.0).round() / 100.0;
        for ev in tracker.observe_with_bus(t_ms, unix0 + step, q_v, true, Some(w / q_v), Some(w)) {
            if ev.kind == PowerEventKind::ChargerDetached {
                saw_detach = true;
            }
        }
    }
    assert!(
        saw_detach,
        "gentle unplug from 12.21 V float must emit ChargerDetached, state={:?}",
        tracker.snapshot().state
    );
    let snap = tracker.snapshot();
    assert_eq!(snap.state, PowerState::Discharging);
    assert_eq!(snap.tether_state, TetherState::Unknown);
    // Overnight float energy (~10 Wh) must NOT contaminate the post-unplug discharge cycle.
    assert!(
        snap.cycle_wh < 4.0,
        "post-unplug cycle_wh should exclude overnight float energy, got {:.2} Wh",
        snap.cycle_wh
    );
    let rem_crit = snap.remaining_minutes.expect("critical runtime present");
    let rem_low = snap
        .remaining_to_low_minutes
        .expect("low-threshold runtime present");
    assert!(
        rem_low < rem_crit && rem_low > 40.0,
        "expected low-threshold runtime ({rem_low:.1}m) < critical ({rem_crit:.1}m)"
    );
}

#[test]
fn detects_unknown_to_discharging_under_quantized_centivolt_noise() {
    // Replays booting unplugged at 11.97 V with 0.01 V ADC quantization and periodic CPU load
    // spikes that previously bounced the 60 s raw-voltage slope positive and trapped state in Unknown.
    let mut tracker = PowerTracker::new(None);
    let unix0 = 1_798_020_000u64;
    for step in 0..1_200u64 {
        let t_ms = step * 1_000;
        let base_v = 11.97 - 0.21 * (step as f64 / 1_200.0); // -0.0105 V/min
        let (v_raw, w) = if step % 20 < 2 {
            (base_v - 0.03, 7.6)
        } else {
            (base_v, 6.5)
        };
        let q_v = (v_raw * 100.0).round() / 100.0;
        let _ = tracker.observe_with_bus(t_ms, unix0 + step, q_v, true, Some(w / q_v), Some(w));
    }
    assert_eq!(
        tracker.snapshot().state,
        PowerState::Discharging,
        "sustained discharge under centivolt noise must transition Unknown -> Discharging"
    );
}

#[test]
fn computes_remaining_to_low_margin_and_zeros_at_low_threshold() {
    let mut tracker = PowerTracker::new(None);
    tracker.observe_with_bus(0, 1_700_000_000, 11.81, true, Some(0.56), Some(6.7));
    let mid = tracker.snapshot();
    assert!(mid.remaining_to_low_wh > 0.0 && mid.remaining_to_low_wh < mid.remaining_wh);
    let mid_low = mid.remaining_to_low_minutes.unwrap();
    let mid_crit = mid.remaining_minutes.unwrap();
    assert!(
        mid_low < mid_crit && (mid_crit - mid_low) >= 8.0,
        "expected meaningful low-vs-critical gap: low={mid_low:.1}m crit={mid_crit:.1}m"
    );

    // At 10.30 V (already in Low band under 0.65 A load), remaining_to_low hits 0 while
    // critical shutdown still has a small positive margin above 10.30 V OCV.
    let mut low_tracker = PowerTracker::new(None);
    low_tracker.observe_with_bus(0, 1_700_000_000, 10.30, true, Some(0.65), Some(6.9));
    let low_snap = low_tracker.snapshot();
    assert_eq!(low_snap.remaining_to_low_wh, 0.0);
    assert_eq!(low_snap.remaining_to_low_minutes, Some(0.0));
    assert!(low_snap.remaining_wh > 0.0);
    assert!(low_snap.remaining_minutes.unwrap() > 0.0);
}

#[test]
fn detects_float_plateau_when_booting_already_charged_and_respects_gpio_unplugged() {
    // Booting already at a steady 12.20 V float under 6.1 W load for 11 min must infer
    // ChargerAttached -> Charging (then Full) because a 3S pack cannot hold flat under ~1.1 Wh load.
    let mut tracker = PowerTracker::new(None);
    let unix0 = 1_798_010_000u64;
    let mut saw_attach = false;
    let mut saw_full = false;
    for step in 0..1_050u64 {
        let t_ms = step * 1_000;
        let v = if step % 25 == 0 { 12.19 } else { 12.20 };
        let w = 6.1;
        for ev in tracker.observe_with_bus(t_ms, unix0 + step, v, true, Some(w / v), Some(w)) {
            saw_attach |= ev.kind == PowerEventKind::ChargerAttached;
            saw_full |= ev.kind == PowerEventKind::ChargeFull;
        }
    }
    assert!(
        saw_attach,
        "12.20 V steady float under load must infer ChargerAttached"
    );
    assert!(saw_full, "12.20 V steady float must advance to ChargeFull");
    assert_eq!(tracker.snapshot().state, PowerState::Full);

    // If a physical GPIO switch confirms Disconnected, float-plateau inference stays inhibited.
    let mut gpio_unplugged = PowerTracker::new(None);
    gpio_unplugged.set_tether_state(TetherState::Disconnected, "gpio_switch", 0, unix0);
    for step in 0..900u64 {
        let t_ms = step * 1_000;
        let evs =
            gpio_unplugged.observe_with_bus(t_ms, unix0 + step, 12.20, true, Some(0.50), Some(6.1));
        assert!(
            !evs.iter()
                .any(|e| e.kind == PowerEventKind::ChargerAttached),
            "gpio_switch Disconnected must inhibit float-plateau attach: {evs:?}"
        );
    }
    assert!(!gpio_unplugged.snapshot().state.is_on_charger());
}

#[test]
fn detects_unplug_drop_during_fan_spindown_and_quiet_high_soc_unplug() {
    let unix0 = 1_798_030_000u64;

    // Case A (#28 live incident): charging around 11.78 V with fan spinning (6.3 W), then
    // unplug drops 11.78 -> 11.38 V (-0.40 V) at the exact moment fan spins down (6.3 -> 5.4 W),
    // followed by a flat -0.01 V/min battery plateau. Must detach cleanly within seconds.
    let mut tracker = PowerTracker::new(None);
    let mut t = 0u64;
    // Establish inferred Charging state via +0.40 V attach jump, then settle at 11.78 V @ 6.3 W.
    tracker.observe_with_bus(t, unix0, 11.38, true, Some(0.55), Some(6.3));
    for _ in 0..20 {
        t += 500;
        tracker.observe_with_bus(t, unix0 + t / 1000, 11.38, true, Some(0.55), Some(6.3));
    }
    for _ in 0..24 {
        t += 500;
        tracker.observe_with_bus(t, unix0 + t / 1000, 11.78, true, Some(0.54), Some(6.3));
    }
    assert_eq!(tracker.snapshot().state, PowerState::Charging);
    assert_eq!(tracker.snapshot().tether_state, TetherState::Connected);

    for _ in 0..16 {
        t += 500;
        tracker.observe_with_bus(t, unix0 + t / 1000, 11.78, true, Some(0.54), Some(6.3));
    }
    let unplug_t = t;
    let mut detached_after_ms = None;
    for step in 0..40u64 {
        t += 500;
        let v = 11.38 - 0.01 * (step as f64 / 120.0);
        let evs = tracker.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.47), Some(5.4));
        if evs
            .iter()
            .any(|e| e.kind == PowerEventKind::ChargerDetached)
        {
            detached_after_ms = Some(t - unplug_t);
            break;
        }
    }
    assert!(
        detached_after_ms.is_some_and(|ms| ms <= 10_000),
        "unplug during fan spindown must emit ChargerDetached within 10 s, got {detached_after_ms:?}"
    );
    assert_eq!(tracker.snapshot().state, PowerState::Discharging);
    assert_eq!(tracker.snapshot().tether_state, TetherState::Unknown);

    // Case B (quiet 79% SoC unplug): charging at 11.90 V @ 5.40 W (fan=0 rpm), then unplug
    // drops 11.90 -> 11.67 V (-0.23 V raw / -0.22 V OCV) and settles flat. Must detach quickly
    // instead of stalling for 15 minutes until medium_detach_trigger.
    let mut quiet = PowerTracker::new(None);
    let mut qt = 0u64;
    quiet.observe_with_bus(qt, unix0, 11.55, true, Some(0.47), Some(5.4));
    for _ in 0..20 {
        qt += 500;
        quiet.observe_with_bus(qt, unix0 + qt / 1000, 11.55, true, Some(0.47), Some(5.4));
    }
    for _ in 0..24 {
        qt += 500;
        quiet.observe_with_bus(qt, unix0 + qt / 1000, 11.90, true, Some(0.45), Some(5.4));
    }
    assert_eq!(quiet.snapshot().state, PowerState::Charging);
    for _ in 0..16 {
        qt += 500;
        quiet.observe_with_bus(qt, unix0 + qt / 1000, 11.90, true, Some(0.45), Some(5.4));
    }
    let quiet_unplug_t = qt;
    let mut quiet_detached_ms = None;
    for _ in 0..40 {
        qt += 500;
        let evs =
            quiet.observe_with_bus(qt, unix0 + qt / 1000, 11.67, true, Some(0.49), Some(5.74));
        if evs
            .iter()
            .any(|e| e.kind == PowerEventKind::ChargerDetached)
        {
            quiet_detached_ms = Some(qt - quiet_unplug_t);
            break;
        }
    }
    assert!(
        quiet_detached_ms.is_some_and(|ms| ms <= 10_000),
        "quiet -0.23 V unplug must emit ChargerDetached within 10 s, got {quiet_detached_ms:?}"
    );
    assert_eq!(quiet.snapshot().state, PowerState::Discharging);
}

#[test]
fn operator_tether_disconnect_requires_affirmative_unplug_evidence() {
    let unix0 = 1_798_040_000u64;

    // Helper to feed fixed voltage/current at 20 Hz.
    let feed = |tr: &mut PowerTracker, t_start: u64, t_end: u64, v: f64, a: f64| {
        let mut t = t_start;
        while t < t_end {
            t += 50;
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
        }
    };

    // 1. Freshly attached charger at 11.78 V (and rising 11.78 -> 11.80 V): no drop below
    // peak, so operator disconnect MUST be blocked.
    let mut fresh = PowerTracker::new(None);
    fresh.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    feed(&mut fresh, 0, 10_000, 11.40, 0.50);
    feed(&mut fresh, 10_000, 15_000, 11.78, 0.50);
    assert_eq!(fresh.snapshot().state, PowerState::Charging);
    assert!(!fresh.can_operator_clear_inferred_charging());
    assert!(fresh.operator_disconnect_block_reason().is_some());
    let blk = fresh.motion_block_reason().unwrap();
    assert!(
        !blk.contains("POST /tether") && blk.contains("unplug AC cord first"),
        "active charging motion block must not recommend POST /tether: {blk}"
    );

    // 2. Confirmed Full float at 12.20 V: operator disconnect MUST be blocked.
    let mut float_tr = PowerTracker::new(None);
    for step in 0..=1_050u64 {
        let t = step * 1_000;
        float_tr.observe_with_bus(t, unix0 + step, 12.20, true, Some(0.50), Some(6.10));
    }
    assert_eq!(float_tr.snapshot().state, PowerState::Full);
    assert!(!float_tr.can_operator_clear_inferred_charging());
    assert!(float_tr.operator_disconnect_block_reason().is_some());

    // 3. High charger voltage (12.42 V) even during the 3 s attach debounce while state is
    // still Unknown: both operator disconnect and motion MUST be blocked immediately.
    let mut debounce = PowerTracker::new(None);
    debounce.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    feed(&mut debounce, 0, 10_000, 11.40, 0.50);
    feed(&mut debounce, 10_000, 11_500, 12.42, 0.45);
    assert_eq!(debounce.snapshot().state, PowerState::Unknown);
    assert!(debounce.operator_disconnect_block_reason().is_some());
    assert!(debounce.motion_block_reason().is_some());

    // 4. Camera load step on charger (11.80 V @ 0.45 A -> 11.71 V @ 0.81 A, -0.09 V raw,
    // 0.00 V OCV): OCV did not drop below peak, so operator disconnect stays blocked.
    let mut cam_load = PowerTracker::new(None);
    cam_load.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(5.13));
    feed(&mut cam_load, 0, 10_000, 11.40, 0.45);
    feed(&mut cam_load, 10_000, 90_000, 11.80, 0.45);
    feed(&mut cam_load, 90_000, 96_000, 11.71, 0.81);
    assert_eq!(cam_load.snapshot().state, PowerState::Charging);
    assert!(!cam_load.can_operator_clear_inferred_charging());
    assert!(cam_load.operator_disconnect_block_reason().is_some());

    // 5. Mild real unplug below float (11.80 -> 11.68 V, -0.12 V raw & OCV): affirmative
    // unplug drop allows operator confirmation to clear stale Charging -> Unknown, resets
    // cycle counters, unblocks motion, and still re-latches on later replug (+0.40 V).
    let mut mild = PowerTracker::new(None);
    mild.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    feed(&mut mild, 0, 10_000, 11.40, 0.50);
    feed(&mut mild, 10_000, 95_000, 11.80, 0.50);
    feed(&mut mild, 95_000, 101_000, 11.68, 0.50);
    assert_eq!(mild.snapshot().state, PowerState::Charging);
    assert!(mild.can_operator_clear_inferred_charging());
    assert!(mild.operator_disconnect_block_reason().is_none());
    let ev = mild
        .set_tether_state(TetherState::Disconnected, "operator", 101_000, unix0 + 101)
        .expect("expected TetherChanged event");
    assert_eq!(ev.kind, PowerEventKind::TetherChanged);
    assert_eq!(mild.snapshot().tether_state, TetherState::Disconnected);
    assert_eq!(mild.snapshot().state, PowerState::Unknown);
    assert_eq!(mild.snapshot().cycle_wh, 0.0);
    assert_eq!(mild.snapshot().cycle_ah, 0.0);
    assert_eq!(mild.snapshot().cycle_duration_s, 0);
    assert!(mild.motion_block_reason().is_none());

    // Replugging later (+0.40 V jump) automatically re-latches Charging + Connected.
    feed(&mut mild, 101_000, 111_000, 11.68, 0.50);
    feed(&mut mild, 111_000, 121_000, 12.08, 0.50);
    assert_eq!(mild.snapshot().state, PowerState::Charging);
    assert_eq!(mild.snapshot().tether_state, TetherState::Connected);
}

#[test]
fn fast_detach_rejects_cv_to_float_taper_spikes_split_refs_and_pure_ir_load_steps() {
    let unix0 = 1_798_050_000u64;
    let feed = |tr: &mut PowerTracker, t_start: u64, t_end: u64, v: f64, a: Option<f64>| {
        let mut t = t_start;
        while t < t_end {
            t += 50;
            let w = a.map(|cur| v * cur);
            let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, w);
            assert!(
                !evs.iter()
                    .any(|e| e.kind == PowerEventKind::ChargerDetached),
                "unexpected ChargerDetached at t={t}ms (v={v}, a={a:?}): {evs:?}"
            );
        }
    };

    // 1. 20 s CV-to-float taper (12.42 -> 12.20 V at 0.50 A) must stay Charging.
    let mut cv = PowerTracker::new(None);
    cv.observe_with_bus(0, unix0, 12.42, true, Some(0.50), Some(6.21));
    feed(&mut cv, 0, 10_000, 12.42, Some(0.50));
    for step in 1..=400u64 {
        let t = 10_000 + step * 50;
        let v = 12.42 - 0.22 * (step as f64 / 400.0);
        let evs = cv.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.50), Some(v * 0.50));
        assert!(
            !evs.iter()
                .any(|e| e.kind == PowerEventKind::ChargerDetached)
        );
    }
    feed(&mut cv, 30_000, 50_000, 12.20, Some(0.50));
    assert_eq!(cv.snapshot().state, PowerState::Charging);

    // 2. CV-to-float followed by camera load increase (12.42 -> 12.23 -> 12.18 V @ 7.0 W)
    // and without current telemetry (12.40 -> 12.17 V) must stay Charging.
    let mut cv_cam = PowerTracker::new(None);
    cv_cam.observe_with_bus(0, unix0, 12.42, true, Some(0.45), Some(5.59));
    feed(&mut cv_cam, 0, 10_000, 12.42, Some(0.45));
    feed(&mut cv_cam, 10_000, 20_000, 12.23, Some(0.45));
    feed(&mut cv_cam, 20_000, 45_000, 12.18, Some(7.0 / 12.18));
    assert_eq!(cv_cam.snapshot().state, PowerState::Charging);

    let mut no_cur = PowerTracker::new(None);
    no_cur.observe(0, unix0, 12.40, true);
    feed(&mut no_cur, 0, 10_000, 12.40, None);
    feed(&mut no_cur, 10_000, 20_000, 12.22, None);
    feed(&mut no_cur, 20_000, 45_000, 12.17, None);
    assert_eq!(no_cur.snapshot().state, PowerState::Charging);

    // 3. 800 ms upward voltage spike during steady charging (both float 12.20 V and sub-float
    // 11.80 V) must NOT poison the baseline or cause delayed ChargerDetached.
    for base_v in [12.20, 11.80] {
        let mut spike = PowerTracker::new(None);
        spike.observe_with_bus(
            0,
            unix0,
            base_v - 0.40,
            true,
            Some(0.50),
            Some((base_v - 0.40) * 0.50),
        );
        feed(&mut spike, 0, 10_000, base_v - 0.40, Some(0.50));
        feed(&mut spike, 10_000, 25_000, base_v, Some(0.50));
        assert_eq!(spike.snapshot().state, PowerState::Charging);
        feed(&mut spike, 25_000, 25_800, base_v + 0.30, Some(0.50));
        feed(&mut spike, 25_800, 60_000, base_v, Some(0.50));
        assert_eq!(spike.snapshot().state, PowerState::Charging);
    }

    // 4. Split-reference tuple attack (A: 12.42@0.45A, B: 12.38@0.76A, now: 12.21@0.55A)
    // must NOT combine separate timestamps into a false detach.
    let mut split = PowerTracker::new(None);
    split.observe_with_bus(0, unix0, 12.42, true, Some(0.45), Some(12.42 * 0.45));
    feed(&mut split, 0, 10_000, 12.42, Some(0.45));
    feed(&mut split, 10_000, 20_000, 12.38, Some(0.76));
    feed(&mut split, 20_000, 60_000, 12.21, Some(0.55));
    assert_eq!(split.snapshot().state, PowerState::Charging);

    // 5. Pure-IR heavy load step (constant OCV) above and below float must NEVER detach,
    // even after the 15 s load-transient suppression expires.
    for (v_hi, v_lo) in [(12.52, 12.25), (12.00, 11.73)] {
        let mut ir_chg = PowerTracker::new(None);
        ir_chg.observe_with_bus(
            0,
            unix0,
            v_hi - 0.40,
            true,
            Some(0.45),
            Some((v_hi - 0.40) * 0.45),
        );
        feed(&mut ir_chg, 0, 10_000, v_hi - 0.40, Some(0.45));
        feed(&mut ir_chg, 10_000, 30_000, v_hi, Some(0.45));
        assert_eq!(ir_chg.snapshot().state, PowerState::Charging);
        feed(&mut ir_chg, 30_000, 75_000, v_lo, Some(1.53));
        assert_eq!(ir_chg.snapshot().state, PowerState::Charging);
    }

    // 6. Pure-IR 2 s load sag & rebound off-charger (11.80@0.50A -> 11.53@1.58A -> 11.80@0.50A,
    // constant OCV) must NOT replay as ChargerAttached 20 s later.
    let mut ir_off = PowerTracker::new(None);
    ir_off.observe_with_bus(0, unix0, 11.80, true, Some(0.50), Some(5.90));
    for (t0, t1, v, a) in [
        (0u64, 10_000u64, 11.80, 0.50),
        (10_000, 12_000, 11.53, 1.58),
        (12_000, 55_000, 11.80, 0.50),
    ] {
        let mut t = t0;
        while t < t1 {
            t += 50;
            let evs = ir_off.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
            assert!(
                !evs.iter()
                    .any(|e| e.kind == PowerEventKind::ChargerAttached),
                "pure-IR load sag rebound must not emit ChargerAttached at t={t}ms: {evs:?}"
            );
        }
    }
    assert_eq!(ir_off.snapshot().state, PowerState::Unknown);
}

#[test]
fn gpio_switch_unplug_from_float_resets_docked_cycle_counters() {
    let unix0 = 1_798_060_000u64;
    let mut tracker = PowerTracker::new(None);
    // Float-charge at 12.20 V for 16 min so Full is reached and cycle accumulates >0.5 Wh.
    for step in 0..=1_000u64 {
        let t = step * 1_000;
        tracker.observe_with_bus(t, unix0 + step, 12.20, true, Some(0.50), Some(6.10));
    }
    assert_eq!(tracker.snapshot().state, PowerState::Full);
    assert_eq!(tracker.snapshot().tether_state, TetherState::Connected);
    assert!(tracker.snapshot().cycle_wh > 0.5);
    assert!(tracker.snapshot().cycle_duration_s > 300);

    let _ = tracker.set_tether_state(
        TetherState::Disconnected,
        "gpio_switch",
        1_001_000,
        unix0 + 1_001,
    );
    let snap = tracker.snapshot();
    assert_eq!(snap.tether_state, TetherState::Disconnected);
    assert_eq!(snap.state, PowerState::Discharging);
    assert_eq!(snap.cycle_wh, 0.0);
    assert_eq!(snap.cycle_ah, 0.0);
    assert_eq!(snap.cycle_duration_s, 0);
}

#[test]
fn extended_adversarial_probes_preserve_safety_invariants() {
    let unix0 = 1_798_070_000u64;
    let feed = |tr: &mut PowerTracker, t_start: u64, t_end: u64, v: f64, a: Option<f64>| {
        let mut t = t_start;
        while t < t_end {
            t += 50;
            let w = a.map(|cur| v * cur);
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, w);
        }
    };

    // 1. 500 ms voltage spike (11.78 -> 11.92 -> 11.78 V) must NOT poison sustained peak or
    // authorize operator disconnect.
    let mut spike_op = PowerTracker::new(None);
    spike_op.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    feed(&mut spike_op, 0, 10_000, 11.40, Some(0.50));
    feed(&mut spike_op, 10_000, 25_000, 11.78, Some(0.50));
    assert_eq!(spike_op.snapshot().state, PowerState::Charging);
    feed(&mut spike_op, 25_000, 25_500, 11.92, Some(0.50));
    feed(&mut spike_op, 25_500, 40_000, 11.78, Some(0.50));
    assert!(!spike_op.can_operator_clear_inferred_charging());
    assert!(spike_op.operator_disconnect_block_reason().is_some());

    // 2. Rapid replug 1 s after a valid operator clear at 11.68 V -> blocks motion immediately
    // and re-latches Charging + Connected within 9 s.
    let mut replug = PowerTracker::new(None);
    replug.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    feed(&mut replug, 0, 10_000, 11.40, Some(0.50));
    feed(&mut replug, 10_000, 95_000, 11.80, Some(0.50));
    feed(&mut replug, 95_000, 101_000, 11.68, Some(0.50));
    assert!(replug.can_operator_clear_inferred_charging());
    let _ = replug.set_tether_state(TetherState::Disconnected, "operator", 101_000, unix0 + 101);
    assert!(replug.motion_block_reason().is_none());
    feed(&mut replug, 101_000, 102_000, 11.68, Some(0.50));
    feed(&mut replug, 102_000, 103_000, 12.08, Some(0.50));
    assert!(
        replug.motion_block_reason().is_some(),
        "rapid replug 1 s after operator clear must block motion immediately"
    );
    feed(&mut replug, 103_000, 111_000, 12.08, Some(0.50));
    assert_eq!(replug.snapshot().state, PowerState::Charging);
    assert_eq!(replug.snapshot().tether_state, TetherState::Connected);

    // 3. Interrupted attach debounce: pending 11.40 -> 11.78 V attach plus camera load step
    // (11.74 V @ 0.66 A, constant OCV) must stay blocked and confirm Charging.
    let mut intr = PowerTracker::new(None);
    intr.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    let _ = intr.set_tether_state(TetherState::Disconnected, "operator", 50, unix0);
    feed(&mut intr, 50, 10_000, 11.40, Some(0.50));
    feed(&mut intr, 10_000, 11_500, 11.78, Some(0.50));
    assert!(intr.motion_block_reason().is_some());
    feed(&mut intr, 11_500, 13_000, 11.74, Some(0.66));
    assert!(
        intr.motion_block_reason().is_some(),
        "camera load step during attach debounce must not unlock motion"
    );
    feed(&mut intr, 13_000, 18_000, 11.74, Some(0.66));
    assert_eq!(intr.snapshot().state, PowerState::Charging);
    assert_eq!(intr.snapshot().tether_state, TetherState::Connected);

    // 4. Early startup attach 3.5 s after boot must block motion and attach cleanly.
    let mut early = PowerTracker::new(None);
    early.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    let _ = early.set_tether_state(TetherState::Disconnected, "operator", 50, unix0);
    feed(&mut early, 50, 3_500, 11.40, Some(0.50));
    feed(&mut early, 3_500, 4_500, 11.80, Some(0.50));
    assert!(early.motion_block_reason().is_some());
    feed(&mut early, 4_500, 12_000, 11.80, Some(0.50));
    assert_eq!(early.snapshot().state, PowerState::Charging);

    // 5. Exact IEEE-754 boundary rounding: 12.11 -> 12.35 V must trigger high-voltage guard,
    // and 12.35 -> 12.12 V must stay protected inside the float band.
    let mut exact_hi = PowerTracker::new(None);
    exact_hi.observe_with_bus(0, unix0, 12.11, true, Some(0.50), Some(6.055));
    feed(&mut exact_hi, 0, 10_000, 12.11, Some(0.50));
    feed(&mut exact_hi, 10_000, 15_000, 12.35, Some(0.50));
    assert!(exact_hi.operator_disconnect_block_reason().is_some());
    assert!(exact_hi.motion_block_reason().is_some());

    let mut exact_fl = PowerTracker::new(None);
    exact_fl.observe_with_bus(0, unix0, 12.35, true, Some(0.50), Some(6.175));
    feed(&mut exact_fl, 0, 10_000, 12.35, Some(0.50));
    feed(&mut exact_fl, 10_000, 40_000, 12.12, Some(0.50));
    assert_eq!(exact_fl.snapshot().state, PowerState::Charging);

    // 6. Pure-IR load step (11.80@0.45A -> 11.53@1.53A) followed by missing current telemetry
    // (or sparse 0.5 Hz current) must NEVER replay as a raw detach.
    let mut drop_cur = PowerTracker::new(None);
    drop_cur.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(5.13));
    feed(&mut drop_cur, 0, 10_000, 11.40, Some(0.45));
    feed(&mut drop_cur, 10_000, 30_000, 11.80, Some(0.45));
    assert_eq!(drop_cur.snapshot().state, PowerState::Charging);
    feed(&mut drop_cur, 30_000, 45_000, 11.53, Some(1.53));
    feed(&mut drop_cur, 45_000, 110_000, 11.53, None);
    assert_eq!(drop_cur.snapshot().state, PowerState::Charging);

    let mut sparse_cur = PowerTracker::new(None);
    sparse_cur.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(5.13));
    feed(&mut sparse_cur, 0, 10_000, 11.40, Some(0.45));
    feed(&mut sparse_cur, 10_000, 30_000, 11.80, Some(0.45));
    for step in 1..=800u64 {
        let t = 30_000 + step * 50;
        let a = (t % 2_000 == 0).then_some(1.53);
        let w = a.map(|cur| 11.53 * cur);
        sparse_cur.observe_with_bus(t, unix0 + t / 1000, 11.53, true, a, w);
    }
    assert_eq!(sparse_cur.snapshot().state, PowerState::Charging);

    // 7. Telemetry outage (4.5 s) right after a 500 ms dip (11.78 -> 11.46 V) must reset
    // pending detach and NOT confirm ChargerDetached upon recovery at 11.78 V.
    let mut gap_tr = PowerTracker::new(None);
    gap_tr.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    feed(&mut gap_tr, 0, 10_000, 11.40, Some(0.50));
    feed(&mut gap_tr, 10_000, 30_000, 11.78, Some(0.50));
    assert_eq!(gap_tr.snapshot().state, PowerState::Charging);
    feed(&mut gap_tr, 30_000, 30_500, 11.46, Some(0.50));
    // 4.5 s telemetry silence, then recover back at 11.78 V.
    gap_tr.observe_with_bus(35_000, unix0 + 35, 11.78, true, Some(0.50), Some(5.89));
    feed(&mut gap_tr, 35_000, 45_000, 11.78, Some(0.50));
    assert_eq!(gap_tr.snapshot().state, PowerState::Charging);

    // 8. Extended 4-minute CV-to-float taper and float camera step must stay Charging/Full.
    let mut long_cv = PowerTracker::new(None);
    long_cv.observe_with_bus(0, unix0, 12.42, true, Some(0.50), Some(6.21));
    feed(&mut long_cv, 0, 10_000, 12.42, Some(0.50));
    for step in 1..=400u64 {
        let t = 10_000 + step * 50;
        let v = 12.42 - 0.22 * (step as f64 / 400.0);
        long_cv.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.50), Some(v * 0.50));
    }
    for step in 31..=260u64 {
        let t = step * 1_000;
        long_cv.observe_with_bus(t, unix0 + step, 12.20, true, Some(0.50), Some(6.10));
    }
    assert!(long_cv.snapshot().state.is_on_charger());

    let mut long_cam = PowerTracker::new(None);
    long_cam.observe_with_bus(0, unix0, 12.42, true, Some(0.45), Some(5.59));
    feed(&mut long_cam, 0, 10_000, 12.42, Some(0.45));
    feed(&mut long_cam, 10_000, 20_000, 12.23, Some(0.45));
    for step in 21..=260u64 {
        let t = step * 1_000;
        long_cam.observe_with_bus(t, unix0 + step, 12.18, true, Some(7.0 / 12.18), Some(7.0));
    }
    assert!(long_cam.snapshot().state.is_on_charger());

    // 9. Sustained pure-IR rebound (11.75@0.65A -> 11.80@0.45A, constant OCV) must NOT
    // falsely infer slope-based attachment.
    let mut ir_slope = PowerTracker::new(None);
    ir_slope.observe_with_bus(0, unix0, 11.75, true, Some(0.65), Some(11.75 * 0.65));
    for step in 1..=60u64 {
        let t = step * 1_000;
        ir_slope.observe_with_bus(t, unix0 + step, 11.75, true, Some(0.65), Some(11.75 * 0.65));
    }
    for step in 61..=140u64 {
        let t = step * 1_000;
        ir_slope.observe_with_bus(t, unix0 + step, 11.80, true, Some(0.45), Some(11.80 * 0.45));
    }
    assert_eq!(ir_slope.snapshot().state, PowerState::Unknown);

    // 10. Hardware GPIO switch errors must give hardware-specific guidance, not POST /tether.
    let mut hw = PowerTracker::new(None);
    hw.observe(0, unix0, 11.40, true);
    let _ = hw.set_tether_state(TetherState::Connected, "gpio_switch", 50, unix0);
    let msg_conn = hw.motion_block_reason().unwrap();
    assert!(!msg_conn.contains("POST /tether") && msg_conn.contains("hardware tether switch"));
    let _ = hw.set_tether_state(TetherState::Unknown, "gpio_switch_error", 100, unix0);
    let msg_err = hw.motion_block_reason().unwrap();
    assert!(!msg_err.contains("POST /tether") && msg_err.contains("unreadable"));
}

#[test]
fn combined_condition_probes_preserve_motion_and_float_safety() {
    let unix0 = 1_798_080_000u64;
    let feed = |tr: &mut PowerTracker, t_start: u64, t_end: u64, v: f64, a: Option<f64>| {
        let mut t = t_start;
        while t < t_end {
            t += 50;
            let w = a.map(|cur| v * cur);
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, w);
        }
    };

    // 1. Intermittent current (1 frame omitted every 2 s) during 11.40 -> 11.78 V attachment
    // must confirm Charging rather than resetting debounce and unlocking motion at 32 s.
    let mut inter = PowerTracker::new(None);
    inter.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    let _ = inter.set_tether_state(TetherState::Disconnected, "operator", 50, unix0);
    feed(&mut inter, 50, 10_000, 11.40, Some(0.50));
    for step in 1..=700u64 {
        let t = 10_000 + step * 50;
        let drop_frame = step % 40 == 0;
        let a = (!drop_frame).then_some(0.50);
        let w = a.map(|cur| 11.78 * cur);
        inter.observe_with_bus(t, unix0 + t / 1000, 11.78, true, a, w);
        if t >= 10_500 {
            assert!(
                inter.motion_block_reason_at(t).is_some(),
                "motion unlocked at t={t}ms under intermittent current during attach"
            );
        }
    }
    assert_eq!(inter.snapshot().state, PowerState::Charging);
    assert_eq!(inter.snapshot().tether_state, TetherState::Connected);

    // Single missing/overflow frame right after camera load step during attach debounce
    // must keep motion blocked continuously.
    let mut intr_ovf = PowerTracker::new(None);
    intr_ovf.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    let _ = intr_ovf.set_tether_state(TetherState::Disconnected, "operator", 50, unix0);
    feed(&mut intr_ovf, 50, 10_000, 11.40, Some(0.50));
    feed(&mut intr_ovf, 10_000, 11_500, 11.78, Some(0.50));
    feed(&mut intr_ovf, 11_500, 12_000, 11.74, Some(0.66));
    intr_ovf.observe_with_bus(12_050, unix0 + 12, 11.74, true, None, None);
    assert!(intr_ovf.motion_block_reason_at(12_050).is_some());

    // 2a. Automatic detach at 11.40 V followed by rapid replug to 11.80 V re-latches.
    let mut auto_replug = PowerTracker::new(None);
    auto_replug.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    feed(&mut auto_replug, 0, 10_000, 11.40, Some(0.50));
    feed(&mut auto_replug, 10_000, 30_000, 11.80, Some(0.50));
    assert_eq!(auto_replug.snapshot().state, PowerState::Charging);
    feed(&mut auto_replug, 30_000, 36_000, 11.40, Some(0.50));
    assert_eq!(auto_replug.snapshot().state, PowerState::Discharging);
    let _ = auto_replug.set_tether_state(TetherState::Disconnected, "operator", 36_000, unix0 + 36);
    feed(&mut auto_replug, 36_000, 37_000, 11.40, Some(0.50));
    feed(&mut auto_replug, 37_000, 38_000, 11.80, Some(0.50));
    assert!(auto_replug.motion_block_reason_at(38_000).is_some());
    feed(&mut auto_replug, 38_000, 45_000, 11.80, Some(0.50));
    assert_eq!(auto_replug.snapshot().state, PowerState::Charging);
    assert_eq!(auto_replug.snapshot().tether_state, TetherState::Connected);

    // 2b. Operator clear at 11.68 V followed by return to prior 11.80 V plateau re-latches.
    let mut ret_op = PowerTracker::new(None);
    ret_op.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    feed(&mut ret_op, 0, 10_000, 11.40, Some(0.50));
    feed(&mut ret_op, 10_000, 95_000, 11.80, Some(0.50));
    feed(&mut ret_op, 95_000, 101_000, 11.68, Some(0.50));
    let _ = ret_op.set_tether_state(TetherState::Disconnected, "operator", 101_000, unix0 + 101);
    assert!(ret_op.motion_block_reason_at(101_000).is_none());
    feed(&mut ret_op, 101_000, 102_000, 11.68, Some(0.50));
    feed(&mut ret_op, 102_000, 103_000, 11.80, Some(0.50));
    assert!(ret_op.motion_block_reason_at(103_000).is_some());
    feed(&mut ret_op, 103_000, 111_000, 11.80, Some(0.50));
    assert_eq!(ret_op.snapshot().state, PowerState::Charging);
    assert_eq!(ret_op.snapshot().tether_state, TetherState::Connected);

    // 2c. Quiet unplug at 11.67 V followed by return to prior 11.90 V plateau re-latches.
    let mut ret_quiet = PowerTracker::new(None);
    ret_quiet.observe_with_bus(0, unix0, 11.55, true, Some(0.47), Some(5.43));
    feed(&mut ret_quiet, 0, 10_000, 11.55, Some(0.47));
    feed(&mut ret_quiet, 10_000, 30_000, 11.90, Some(0.45));
    assert_eq!(ret_quiet.snapshot().state, PowerState::Charging);
    feed(&mut ret_quiet, 30_000, 36_000, 11.67, Some(0.49));
    assert_eq!(ret_quiet.snapshot().state, PowerState::Discharging);
    let _ = ret_quiet.set_tether_state(TetherState::Disconnected, "operator", 36_000, unix0 + 36);
    feed(&mut ret_quiet, 36_000, 37_500, 11.90, Some(0.45));
    assert!(ret_quiet.motion_block_reason_at(37_500).is_some());
    feed(&mut ret_quiet, 37_500, 46_000, 11.90, Some(0.45));
    assert_eq!(ret_quiet.snapshot().state, PowerState::Charging);
    assert_eq!(ret_quiet.snapshot().tether_state, TetherState::Connected);

    // 3. INA219 overflow/loss coinciding with constant-OCV load step must neither allow
    // operator clear nor trigger raw detach.
    let mut ovf_op = PowerTracker::new(None);
    ovf_op.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(5.13));
    feed(&mut ovf_op, 0, 10_000, 11.40, Some(0.45));
    feed(&mut ovf_op, 10_000, 40_000, 11.80, Some(0.45));
    feed(&mut ovf_op, 40_000, 45_000, 11.71, None);
    assert!(!ovf_op.can_operator_clear_inferred_charging_at(45_000));
    feed(&mut ovf_op, 45_000, 50_000, 11.71, Some(0.81));
    assert!(!ovf_op.can_operator_clear_inferred_charging_at(50_000));

    let mut ovf_raw = PowerTracker::new(None);
    ovf_raw.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(5.13));
    feed(&mut ovf_raw, 0, 10_000, 11.40, Some(0.45));
    feed(&mut ovf_raw, 10_000, 40_000, 11.80, Some(0.45));
    feed(&mut ovf_raw, 40_000, 44_500, 11.53, None);
    feed(&mut ovf_raw, 44_500, 90_000, 11.53, Some(1.53));
    assert_eq!(ovf_raw.snapshot().state, PowerState::Charging);

    // 4. Stale operator confirmation during a 35 s telemetry outage MUST be rejected.
    let mut stale_op = PowerTracker::new(None);
    stale_op.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    feed(&mut stale_op, 0, 10_000, 11.40, Some(0.50));
    feed(&mut stale_op, 10_000, 95_000, 11.80, Some(0.50));
    feed(&mut stale_op, 95_000, 101_000, 11.68, Some(0.50));
    assert!(stale_op.can_operator_clear_inferred_charging_at(101_000));
    assert!(!stale_op.can_operator_clear_inferred_charging_at(136_000));
    assert!(
        stale_op
            .operator_disconnect_block_reason_at(136_000)
            .is_some()
    );

    // 5. Delayed CV-to-float taper starting at 180 s (after medium history matures) must
    // remain Charging/Full once settled at 12.20 V.
    let mut late_cv = PowerTracker::new(None);
    late_cv.observe_with_bus(0, unix0, 12.42, true, Some(0.50), Some(6.21));
    for step in 1..=180u64 {
        let t = step * 1_000;
        late_cv.observe_with_bus(t, unix0 + step, 12.42, true, Some(0.50), Some(6.21));
    }
    for step in 1..=400u64 {
        let t = 180_000 + step * 50;
        let v = 12.42 - 0.22 * (step as f64 / 400.0);
        late_cv.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.50), Some(v * 0.50));
    }
    for step in 201..=300u64 {
        let t = step * 1_000;
        late_cv.observe_with_bus(t, unix0 + step, 12.20, true, Some(0.50), Some(6.10));
    }
    assert!(late_cv.snapshot().state.is_on_charger());

    // 6. Exact 12.35 V with disconnected GPIO switch must not oscillate attach/clear.
    let mut gpio_hi = PowerTracker::new(None);
    gpio_hi.set_tether_state(TetherState::Disconnected, "gpio_switch", 0, unix0);
    gpio_hi.observe_with_bus(0, unix0, 12.11, true, Some(0.50), Some(6.055));
    feed(&mut gpio_hi, 0, 5_000, 12.11, Some(0.50));
    let mut attach_count = 0usize;
    for step in 1..=500u64 {
        let t = 5_000 + step * 50;
        let evs =
            gpio_hi.observe_with_bus(t, unix0 + t / 1000, 12.35, true, Some(0.50), Some(6.175));
        attach_count += evs
            .iter()
            .filter(|e| e.kind == PowerEventKind::ChargerAttached)
            .count();
        if step % 5 == 0 {
            let _ = gpio_hi.set_tether_state(
                TetherState::Disconnected,
                "gpio_switch",
                t,
                unix0 + t / 1000,
            );
        }
    }
    assert_eq!(
        attach_count, 1,
        "exact 12.35 V must not repeatedly re-attach"
    );
    assert_eq!(gpio_hi.snapshot().state, PowerState::Charging);
}

#[test]
fn guards_onset_current_loss_float_camera_replug_stale_and_baseline_age() {
    let unix0 = 1_799_000_000u64;
    let feed = |tr: &mut PowerTracker, t_start: u64, t_end: u64, v: f64, a: Option<f64>| {
        let mut t = t_start;
        while t < t_end {
            t += 50;
            let w = a.map(|cur| v * cur);
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, w);
        }
    };

    // B1: Missing/overflow current at or before attachment onset, or periodic 0.5 Hz missing
    // frames throughout baseline collection, must keep motion blocked and confirm Charging.
    for mode in ["onset_gap", "prior_continuous", "prior_gap", "onset_brief"] {
        let mut tr = PowerTracker::new(None);
        tr.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        for step in 1..=140u64 {
            let t = step * 50;
            let drop_cur = mode == "prior_gap" && t % 2_000 == 1_000;
            let a = (!drop_cur).then_some(0.50);
            tr.observe_with_bus(t, unix0 + t / 1000, 11.40, true, a, a.map(|c| 11.40 * c));
        }
        assert!(
            tr.operator_disconnect_block_reason_at(7_000).is_none(),
            "mode={mode}"
        );
        let _ = tr.set_tether_state(TetherState::Disconnected, "operator", 7_000, unix0 + 7);
        for step in 141..=360u64 {
            let t = step * 50;
            let v = if t < 10_000 { 11.40 } else { 11.78 };
            let drop_cur = match mode {
                "onset_gap" => t >= 10_000,
                "prior_continuous" => t >= 9_000,
                "prior_gap" => t % 2_000 == 1_000,
                "onset_brief" => (10_000..10_600).contains(&t),
                _ => false,
            };
            let a = (!drop_cur).then_some(0.50);
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
            if t >= 10_300 {
                assert!(
                    tr.motion_block_reason_at(t).is_some(),
                    "mode={mode} unlocked motion at t={t}ms"
                );
            }
        }
        assert_eq!(tr.snapshot().state, PowerState::Charging, "mode={mode}");
        assert_eq!(
            tr.snapshot().tether_state,
            TetherState::Connected,
            "mode={mode}"
        );
    }

    // B2: CV-to-float followed by an IR-only camera load step crossing below 12.12 V
    // (12.42@0.45A -> 12.15@0.45A -> 12.10@0.65A, zero OCV change) must stay Charging/Full
    // and reject operator clear across fast, short-float, medium, and heavy-camera variants.
    for (t_float_end, t_end, v_cam, a_cam, label) in [
        (220_000u64, 240_000u64, 12.10, 0.65, "medium_low_float"),
        (20_000, 27_000, 12.10, 0.65, "fast_float"),
        (11_500, 25_000, 12.10, 0.65, "short_1.5s_float"),
        (25_000, 40_000, 11.95, 1.25, "heavy_camera_float"),
    ] {
        let mut tr = PowerTracker::new(None);
        tr.observe_with_bus(0, unix0, 12.42, true, Some(0.45), Some(12.42 * 0.45));
        feed(&mut tr, 0, 10_000, 12.42, Some(0.45));
        feed(&mut tr, 10_000, t_float_end, 12.15, Some(0.45));
        feed(&mut tr, t_float_end, t_end, v_cam, Some(a_cam));
        assert!(
            tr.snapshot().state.is_on_charger(),
            "{label}: IR-only camera step on float must not detach"
        );
        assert!(
            !tr.can_operator_clear_inferred_charging_at(t_end),
            "{label}: IR-only camera step on float must reject operator clear"
        );
        assert!(
            tr.operator_disconnect_block_reason_at(t_end).is_some(),
            "{label}: operator disconnect must be rejected"
        );
    }

    // Control for B2: a real unplug right below the float floor (12.35 -> 12.11 V @ 0.50 A,
    // -0.24 V real OCV drop) must still detach cleanly.
    let mut real_below_float = PowerTracker::new(None);
    real_below_float.observe_with_bus(0, unix0, 12.35, true, Some(0.50), Some(12.35 * 0.50));
    feed(&mut real_below_float, 0, 15_000, 12.35, Some(0.50));
    assert_eq!(real_below_float.snapshot().state, PowerState::Charging);
    feed(&mut real_below_float, 15_000, 22_000, 12.11, Some(0.50));
    assert_eq!(real_below_float.snapshot().state, PowerState::Discharging);

    // B3: Departed charging plateau tracking (after CV-to-float taper, 4 cV sub-float dip,
    // and 9 cV operator-clear unplug) must re-latch and block motion immediately on return.
    for (peak, before, after, taper, label) in [
        (12.42, 12.20, 11.97, true, "replug_after_taper"),
        (11.90, 11.86, 11.63, false, "replug_after_4cv_dip"),
        (11.80, 11.80, 11.71, false, "replug_after_9cv_clear"),
    ] {
        let mut tr = PowerTracker::new(None);
        tr.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        feed(&mut tr, 0, 10_000, 11.40, Some(0.50));
        feed(&mut tr, 10_000, 180_000, peak, Some(0.50));
        if taper {
            for step in 1..=400u64 {
                let t = 180_000 + step * 50;
                let v = ((peak - (peak - before) * (step as f64 / 400.0)) * 100.0).round() / 100.0;
                tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.50), Some(v * 0.50));
            }
            feed(&mut tr, 200_000, 220_000, before, Some(0.50));
        } else {
            feed(&mut tr, 180_000, 220_000, before, Some(0.50));
        }
        feed(&mut tr, 220_000, 228_000, after, Some(0.50));
        assert!(
            tr.operator_disconnect_block_reason_at(228_000).is_none(),
            "{label}: unplug should allow confirmation"
        );
        let _ = tr.set_tether_state(TetherState::Disconnected, "operator", 228_000, unix0 + 228);
        feed(&mut tr, 228_000, 230_000, after, Some(0.50));
        feed(&mut tr, 230_000, 231_000, before, Some(0.50));
        assert!(
            tr.motion_block_reason_at(231_000).is_some(),
            "{label}: return to departed plateau must immediately veto motion"
        );
        feed(&mut tr, 231_000, 240_000, before, Some(0.50));
        assert_eq!(tr.snapshot().state, PowerState::Charging, "{label}");
        assert_eq!(
            tr.snapshot().tether_state,
            TetherState::Connected,
            "{label}"
        );
    }

    // Control for B3: gradual slow unplug below float (11.80 -> 11.71 V) must stay anchored
    // to sustained_peak rather than ratcheting down, so operator clear still works.
    let mut slow_unplug = PowerTracker::new(None);
    slow_unplug.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    feed(&mut slow_unplug, 0, 10_000, 11.40, Some(0.50));
    feed(&mut slow_unplug, 10_000, 40_000, 11.80, Some(0.50));
    for step in 1..=9u64 {
        let v = 11.80 - 0.01 * step as f64;
        let t0 = 40_000 + (step - 1) * 4_000;
        feed(&mut slow_unplug, t0, t0 + 4_000, v, Some(0.50));
    }
    assert!(
        slow_unplug.can_operator_clear_inferred_charging_at(76_000),
        "gradual sub-float unplug must still allow operator clear"
    );

    // B4: Stale telemetry (> 2 s) must reject operator confirmation even after automatic
    // detach, while preserving the hardware GPIO switch path; recovering onto a higher voltage
    // across a 36 s outage must also immediately block motion and confirm Charging.
    let mut stale_auto = PowerTracker::new(None);
    stale_auto.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    feed(&mut stale_auto, 0, 10_000, 11.40, Some(0.50));
    feed(&mut stale_auto, 10_000, 30_000, 11.80, Some(0.50));
    feed(&mut stale_auto, 30_000, 36_000, 11.40, Some(0.50));
    assert_eq!(stale_auto.snapshot().state, PowerState::Discharging);
    assert!(
        stale_auto
            .operator_disconnect_block_reason_at(72_000)
            .is_some(),
        "stale confirmation after automatic detach must be rejected"
    );
    // Hardware GPIO switch disconnected remains allowed during telemetry gap below 12.35 V.
    let mut gpio_stale = PowerTracker::new(None);
    gpio_stale.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    let _ = gpio_stale.set_tether_state(TetherState::Disconnected, "gpio_switch", 50, unix0);
    assert!(gpio_stale.motion_block_reason_at(10_000).is_none());

    // Pre-outage disconnected at 11.40 V, 36 s outage, resume at 11.80 V -> immediate veto
    // and confirmation onto Charging.
    let mut gap_jump = PowerTracker::new(None);
    gap_jump.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    feed(&mut gap_jump, 0, 10_000, 11.40, Some(0.50));
    let _ = gap_jump.set_tether_state(TetherState::Disconnected, "operator", 10_000, unix0 + 10);
    assert!(gap_jump.motion_block_reason_at(46_000).is_some());
    gap_jump.observe_with_bus(46_100, unix0 + 46, 11.80, true, Some(0.50), Some(5.90));
    assert!(
        gap_jump.motion_block_reason_at(46_100).is_some(),
        "voltage jump across 36 s outage must veto immediately on first recovered frame"
    );
    feed(&mut gap_jump, 46_100, 50_000, 11.80, Some(0.50));
    assert_eq!(gap_jump.snapshot().state, PowerState::Charging);

    // N1: Sticky attachment suspicion vetoes motion immediately while still enforcing the 4 s
    // minimum baseline age before committing ChargerAttached, and clears cleanly if voltage
    // falls back without reaching a prior charging plateau.
    let mut brief = PowerTracker::new(None);
    brief.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    feed(&mut brief, 0, 2_100, 11.40, Some(0.50));
    feed(&mut brief, 2_100, 5_550, 11.78, Some(0.50));
    assert!(
        brief.motion_block_reason_at(5_550).is_some(),
        "suspected rise must still veto motion while elevated"
    );
    assert!(
        !brief.snapshot().state.is_on_charger(),
        "must not commit Charging when newest baseline point is < 4 s old"
    );
    feed(&mut brief, 5_550, 40_000, 11.40, Some(0.50));
    assert!(brief.operator_disconnect_block_reason_at(40_000).is_none());

    // Control for N1: holding the rise long enough for baseline age >= 4 s + 3 s hold commits.
    let mut valid_short = PowerTracker::new(None);
    valid_short.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    feed(&mut valid_short, 0, 2_100, 11.40, Some(0.50));
    feed(&mut valid_short, 2_100, 10_000, 11.78, Some(0.50));
    assert_eq!(valid_short.snapshot().state, PowerState::Charging);

    // Brief 0.5 s spike dropping to +0.10 V (11.50 V) with no prior plateau clears sticky veto.
    let mut spike = PowerTracker::new(None);
    spike.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    feed(&mut spike, 0, 10_000, 11.40, Some(0.50));
    let _ = spike.set_tether_state(TetherState::Disconnected, "operator", 10_000, unix0 + 10);
    feed(&mut spike, 10_000, 10_500, 11.78, Some(0.50));
    assert!(spike.motion_block_reason_at(10_500).is_some());
    feed(&mut spike, 10_500, 12_000, 11.50, Some(0.50));
    assert!(
        spike.motion_block_reason_at(12_000).is_none(),
        "unexpected block: {:?}",
        spike.motion_block_reason_at(12_000)
    );
}

#[test]
fn guards_combined_overflow_spike_subfloat_load_and_multi_frame_outage_recovery() {
    let unix0 = 1_799_100_000u64;
    let feed = |tr: &mut PowerTracker, t_start: u64, t_end: u64, v: f64, a: Option<f64>| {
        let mut t = t_start;
        while t < t_end {
            t += 50;
            let w = a.map(|cur| v * cur);
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, w);
        }
    };

    // B1a: Single overflow frame after camera load reduces raw rise below +0.25 V
    // (11.40 -> 11.67 -> 11.62 @ 0.70 A -> 1 overflow frame -> 11.62 @ 0.70 A) must keep
    // motion continuously blocked and still confirm Charging.
    let mut cam_ovf = PowerTracker::new(None);
    cam_ovf.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    feed(&mut cam_ovf, 0, 7_000, 11.40, Some(0.50));
    let _ = cam_ovf.set_tether_state(TetherState::Disconnected, "operator", 7_000, unix0 + 7);
    feed(&mut cam_ovf, 7_000, 10_000, 11.40, Some(0.50));
    feed(&mut cam_ovf, 10_000, 11_500, 11.67, Some(0.50));
    assert!(cam_ovf.motion_block_reason_at(11_000).is_some());
    for step in 1..=70u64 {
        let t = 11_500 + step * 50;
        let a = if t == 12_300 { None } else { Some(0.70) };
        cam_ovf.observe_with_bus(t, unix0 + t / 1000, 11.62, true, a, a.map(|c| 11.62 * c));
        assert!(
            cam_ovf.motion_block_reason_at(t).is_some(),
            "single overflow at 12.3 s must not drop attachment veto (t={t}ms)"
        );
    }
    assert_eq!(cam_ovf.snapshot().state, PowerState::Charging);
    assert_eq!(cam_ovf.snapshot().tether_state, TetherState::Connected);

    // B1b: Camera load INCREASE (0.50 -> 0.70 A) two seconds before a +0.38 V attachment jump
    // with overflow at attachment onset must NOT disable raw upward attach detection.
    let mut load_then_ovf = PowerTracker::new(None);
    load_then_ovf.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    feed(&mut load_then_ovf, 0, 7_000, 11.40, Some(0.50));
    let _ = load_then_ovf.set_tether_state(TetherState::Disconnected, "operator", 7_000, unix0 + 7);
    feed(&mut load_then_ovf, 7_000, 8_000, 11.40, Some(0.50));
    feed(&mut load_then_ovf, 8_000, 10_000, 11.35, Some(0.70));
    feed(&mut load_then_ovf, 10_000, 15_000, 11.73, None);
    assert!(load_then_ovf.motion_block_reason_at(15_000).is_some());
    assert_eq!(load_then_ovf.snapshot().state, PowerState::Charging);

    // B2a: Short 1.5 s float dwell (12.42 -> 12.15 V) followed by camera step (12.10 @ 0.65 A,
    // zero OCV change) with overflow on the first camera frame must stay Charging and reject
    // operator disconnect.
    let mut short_fl_ovf = PowerTracker::new(None);
    short_fl_ovf.observe_with_bus(0, unix0, 12.42, true, Some(0.45), Some(12.42 * 0.45));
    feed(&mut short_fl_ovf, 0, 10_000, 12.42, Some(0.45));
    feed(&mut short_fl_ovf, 10_000, 11_450, 12.15, Some(0.45));
    short_fl_ovf.observe_with_bus(11_500, unix0 + 11, 12.10, true, None, None);
    feed(&mut short_fl_ovf, 11_500, 18_500, 12.10, Some(0.65));
    assert!(short_fl_ovf.snapshot().state.is_on_charger());
    assert!(
        short_fl_ovf
            .operator_disconnect_block_reason_at(18_500)
            .is_some()
    );

    // B2b: Brief 500 ms upward spike (12.10 -> 12.22 V) immediately before a camera load step
    // (12.05 @ 0.65 A, unchanged OCV) must NEVER become the charging reference or allow clear.
    let mut spike_load = PowerTracker::new(None);
    spike_load.observe_with_bus(0, unix0, 11.60, true, Some(0.45), Some(11.60 * 0.45));
    feed(&mut spike_load, 0, 7_000, 11.60, Some(0.45));
    feed(&mut spike_load, 7_000, 17_000, 12.10, Some(0.45));
    feed(&mut spike_load, 17_000, 17_500, 12.22, Some(0.45));
    feed(&mut spike_load, 17_500, 24_500, 12.05, Some(0.65));
    assert!(spike_load.snapshot().state.is_on_charger());
    assert!(
        !spike_load.can_operator_clear_inferred_charging_at(24_500),
        "500 ms upward spike before camera step must not enable operator clear"
    );

    // B3: Sub-float IR-compensated charging load dip > 0.06 V (11.90 @ 0.45 A -> 11.83 @ 0.73 A,
    // unchanged OCV 12.0125 V) must update departed plateau so replug to 11.83 V re-latches.
    let mut sub_fl = PowerTracker::new(None);
    sub_fl.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(11.40 * 0.45));
    feed(&mut sub_fl, 0, 7_000, 11.40, Some(0.45));
    feed(&mut sub_fl, 7_000, 17_000, 11.90, Some(0.45));
    feed(&mut sub_fl, 17_000, 41_000, 11.83, Some(0.73));
    feed(&mut sub_fl, 41_000, 46_000, 11.60, Some(0.73));
    assert_eq!(sub_fl.snapshot().state, PowerState::Discharging);
    assert!(sub_fl.operator_disconnect_block_reason_at(46_000).is_none());
    let _ = sub_fl.set_tether_state(TetherState::Disconnected, "operator", 46_000, unix0 + 46);
    feed(&mut sub_fl, 46_000, 48_000, 11.60, Some(0.73));
    feed(&mut sub_fl, 48_000, 56_000, 11.83, Some(0.73));
    assert!(sub_fl.motion_block_reason_at(56_000).is_some());
    assert_eq!(sub_fl.snapshot().state, PowerState::Charging);
    assert_eq!(sub_fl.snapshot().tether_state, TetherState::Connected);

    // B4: Multi-frame voltage ramp across a 36 s or 133 s telemetry outage (11.40 -> gap ->
    // first frame 11.60 -> subsequent frames 11.78) must veto motion immediately and confirm.
    for resume_ms in [43_000u64, 140_000u64] {
        let mut gap_ramp = PowerTracker::new(None);
        gap_ramp.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        feed(&mut gap_ramp, 0, 5_000, 11.40, Some(0.50));
        let _ = gap_ramp.set_tether_state(TetherState::Disconnected, "operator", 5_000, unix0 + 5);
        feed(&mut gap_ramp, 5_000, 7_000, 11.40, Some(0.50));
        gap_ramp.observe_with_bus(
            resume_ms,
            unix0 + resume_ms / 1000,
            11.60,
            true,
            Some(0.50),
            Some(5.80),
        );
        feed(
            &mut gap_ramp,
            resume_ms,
            resume_ms + 1_000,
            11.78,
            Some(0.50),
        );
        assert!(
            gap_ramp.motion_block_reason_at(resume_ms + 1_000).is_some(),
            "multi-frame recovery ramp after {}s outage must veto motion",
            (resume_ms - 7_000) / 1000
        );
        feed(
            &mut gap_ramp,
            resume_ms + 1_000,
            resume_ms + 4_500,
            11.78,
            Some(0.50),
        );
        assert_eq!(gap_ramp.snapshot().state, PowerState::Charging);
    }
}

#[test]
fn guards_ocv_lower_bound_float_interruptions_loaded_replug_and_chained_gaps() {
    let unix0 = 1_799_200_000u64;
    let feed = |tr: &mut PowerTracker, t_start: u64, t_end: u64, v: f64, a: Option<f64>| {
        let mut t = t_start;
        while t < t_end {
            t += 50;
            let w = a.map(|cur| v * cur);
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, w);
        }
    };

    // B1: Load decrease (11.35@0.70A -> 11.40@0.50A, base OCV=11.525 V) followed by
    // overflow attachment at 11.78 V (cur_v - base_ocv = +0.255 V >= 0.15 V) must veto
    // motion continuously and confirm Charging, while a pure IR rebound stays off charger.
    let mut dec_ovf = PowerTracker::new(None);
    dec_ovf.observe_with_bus(0, unix0, 11.35, true, Some(0.70), Some(11.35 * 0.70));
    feed(&mut dec_ovf, 0, 7_000, 11.35, Some(0.70));
    let _ = dec_ovf.set_tether_state(TetherState::Disconnected, "operator", 7_000, unix0 + 7);
    feed(&mut dec_ovf, 7_000, 8_000, 11.35, Some(0.70));
    feed(&mut dec_ovf, 8_000, 10_000, 11.40, Some(0.50));
    for step in 1..=100u64 {
        let t = 10_000 + step * 50;
        dec_ovf.observe_with_bus(t, unix0 + t / 1000, 11.78, true, None, None);
        if t >= 10_300 {
            assert!(
                dec_ovf.motion_block_reason_at(t).is_some(),
                "load decrease + overflow attach must keep motion vetoed at t={t}ms"
            );
        }
    }
    assert_eq!(dec_ovf.snapshot().state, PowerState::Charging);

    // B2: Float protection across mid-dwell overflow, prior load-transient blanking,
    // exact 20-frame (950 ms) dwell, AND a 500 ms upward spike after CV-to-float taper.
    for (ovf_t, prev_step, dwell_ms, spike_after_taper, label) in [
        (Some(10_750u64), false, 1_500u64, false, "mid_float_loss"),
        (None, true, 5_000, false, "mid_float_step"),
        (None, false, 1_000, false, "float_exact_second"),
        (None, false, 5_000, true, "spike_after_taper"),
    ] {
        let mut tr = PowerTracker::new(None);
        let at = 10_000 + dwell_ms;
        let end = at + 7_000;
        let mut t = 0u64;
        while t < end {
            let (v, a) = if t < 10_000 {
                if prev_step && t < 8_000 {
                    (12.47, Some(0.25))
                } else {
                    (12.42, Some(0.45))
                }
            } else if t < at {
                if spike_after_taper && t >= at - 500 {
                    (12.28, Some(0.45))
                } else {
                    (12.15, if ovf_t == Some(t) { None } else { Some(0.45) })
                }
            } else {
                (12.10, if ovf_t == Some(t) { None } else { Some(0.65) })
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
            t += 50;
        }
        assert!(
            tr.snapshot().state.is_on_charger(),
            "{label}: must remain on charger"
        );
        assert!(
            tr.operator_disconnect_block_reason_at(end - 50).is_some(),
            "{label}: operator disconnect must be rejected"
        );
    }

    // B3: Camera load before, during, or after replug (11.90@0.45A -> 11.67@0.45A ->
    // 11.85@0.65A, unchanged OCV 12.0125 V) must continuously block motion and confirm.
    for (when, label) in [
        (23_000u64, "before_replug"),
        (27_000, "during_replug"),
        (28_500, "after_replug"),
    ] {
        let mut tr = PowerTracker::new(None);
        tr.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(11.40 * 0.45));
        feed(&mut tr, 0, 7_000, 11.40, Some(0.45));
        feed(&mut tr, 7_000, 17_000, 11.90, Some(0.45));
        feed(&mut tr, 17_000, 22_000, 11.67, Some(0.45));
        assert!(tr.operator_disconnect_block_reason_at(22_000).is_none());
        let _ = tr.set_tether_state(TetherState::Disconnected, "operator", 22_000, unix0 + 22);
        let mut t = 22_050u64;
        while t <= 35_000 {
            let base_v = if t < 27_000 { 11.67 } else { 11.90 };
            let (v, a) = if t >= when {
                (base_v - 0.05, 0.65)
            } else {
                (base_v, 0.45)
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
            if t >= 27_500 {
                assert!(
                    tr.motion_block_reason_at(t).is_some(),
                    "{label}: motion unlocked at t={t}ms"
                );
            }
            t += 50;
        }
        assert_eq!(tr.snapshot().state, PowerState::Charging, "{label}");
    }

    // B4: Chained telemetry outages with an intermediate elevated plateau (11.40 -> gap1 ->
    // 11.60 for 3 s -> gap2 -> 11.78) must preserve the original 11.40 V recovery baseline.
    for (g1, g2, label) in [
        (31_000u64, 2_500u64, "two_gaps"),
        (133_000, 36_000, "two_long_gaps"),
    ] {
        let mut tr = PowerTracker::new(None);
        tr.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
        feed(&mut tr, 0, 5_000, 11.40, Some(0.50));
        let _ = tr.set_tether_state(TetherState::Disconnected, "operator", 5_000, unix0 + 5);
        feed(&mut tr, 5_000, 7_000, 11.40, Some(0.50));
        let t1 = 7_000 + g1;
        tr.observe_with_bus(t1, unix0 + t1 / 1000, 11.60, true, Some(0.50), Some(5.80));
        feed(&mut tr, t1, t1 + 3_000, 11.60, Some(0.50));
        let t2 = t1 + 3_000 + g2;
        tr.observe_with_bus(t2, unix0 + t2 / 1000, 11.78, true, Some(0.50), Some(5.89));
        feed(&mut tr, t2, t2 + 1_000, 11.78, Some(0.50));
        assert!(
            tr.motion_block_reason_at(t2 + 1_000).is_some(),
            "{label}: chained outage must keep original 11.40 V baseline and veto motion"
        );
        feed(&mut tr, t2 + 1_000, t2 + 4_500, 11.78, Some(0.50));
        assert_eq!(tr.snapshot().state, PowerState::Charging, "{label}");
    }

    // B5: Auto-detach coinciding with a load increase (11.90@0.45A -> 11.45@0.65A) followed
    // by a 36 s outage and recovery at 11.85@0.65A (+0.40 V raw & OCV) must veto immediately.
    let mut loaded_gap = PowerTracker::new(None);
    loaded_gap.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(11.40 * 0.45));
    feed(&mut loaded_gap, 0, 7_000, 11.40, Some(0.45));
    feed(&mut loaded_gap, 7_000, 17_000, 11.90, Some(0.45));
    feed(&mut loaded_gap, 17_000, 23_000, 11.45, Some(0.65));
    assert_eq!(loaded_gap.snapshot().state, PowerState::Discharging);
    let _ = loaded_gap.set_tether_state(TetherState::Disconnected, "operator", 23_000, unix0 + 23);
    loaded_gap.observe_with_bus(
        59_000,
        unix0 + 59,
        11.85,
        true,
        Some(0.65),
        Some(11.85 * 0.65),
    );
    feed(&mut loaded_gap, 59_000, 61_000, 11.85, Some(0.65));
    assert!(loaded_gap.motion_block_reason_at(61_000).is_some());
    feed(&mut loaded_gap, 61_000, 64_000, 11.85, Some(0.65));
    assert_eq!(loaded_gap.snapshot().state, PowerState::Charging);
}

#[test]
fn guards_partial_baseline_first_replug_frame_plateau_overflow_aligned_spike_and_gradual_ramp() {
    let unix0 = 1_799_300_000u64;
    let feed = |tr: &mut PowerTracker, t_start: u64, t_end: u64, v: f64, a: Option<f64>| {
        let mut t = t_start;
        while t < t_end {
            t += 50;
            let w = a.map(|cur| v * cur);
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, w);
        }
    };

    // B1: Periodic baseline overflow (every 2 s) + 11.40 -> 11.67 V attach + camera load
    // (11.62 @ 0.70 A, unchanged OCV) must keep motion blocked and confirm Charging.
    let mut partial = PowerTracker::new(None);
    for t in (0..7_000u64).step_by(50) {
        let a = (t % 2_000 != 1_000).then_some(0.50);
        partial.observe_with_bus(t, unix0 + t / 1000, 11.40, true, a, a.map(|c| 11.40 * c));
    }
    let _ = partial.set_tether_state(TetherState::Disconnected, "operator", 7_000, unix0 + 7);
    for t in (7_000..15_000u64).step_by(50) {
        let (v, a) = if t < 10_000 {
            (11.40, (t % 2_000 != 1_000).then_some(0.50))
        } else if t < 11_500 {
            (11.67, Some(0.50))
        } else {
            (11.62, Some(0.70))
        };
        partial.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
        if t >= 10_400 {
            assert!(
                partial.motion_block_reason_at(t).is_some(),
                "partial baseline + camera load unlocked at t={t}ms"
            );
        }
    }
    assert_eq!(partial.snapshot().state, PowerState::Charging);

    // B2: Operator confirmation on the very first replug frame (11.90 -> 11.75 -> 1st frame
    // 11.90) must be rejected immediately rather than clearing charging and losing history.
    let mut first_fr = PowerTracker::new(None);
    first_fr.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(11.40 * 0.45));
    feed(&mut first_fr, 0, 7_000, 11.40, Some(0.45));
    feed(&mut first_fr, 7_000, 17_000, 11.90, Some(0.45));
    feed(&mut first_fr, 17_000, 24_000, 11.75, Some(0.45));
    assert!(first_fr.can_operator_clear_inferred_charging_at(24_000));
    first_fr.observe_with_bus(
        24_050,
        unix0 + 24,
        11.90,
        true,
        Some(0.45),
        Some(11.90 * 0.45),
    );
    assert!(
        !first_fr.can_operator_clear_inferred_charging_at(24_050),
        "first replug frame must reject operator clear immediately"
    );
    assert!(
        first_fr
            .operator_disconnect_block_reason_at(24_050)
            .is_some()
    );

    // B3: Single overflow on the final charging-history tick (t=16_000 or 16_050) must NOT
    // downgrade the departed ChargePlateau's has_bus_current so loaded replug stays blocked.
    for loss_at in [16_000u64, 16_050u64] {
        let mut tr = PowerTracker::new(None);
        for t in (0..22_000u64).step_by(50) {
            let v = if t < 7_000 {
                11.40
            } else if t < 17_000 {
                11.90
            } else {
                11.67
            };
            let a = (t != loss_at).then_some(0.45);
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
        }
        assert!(tr.operator_disconnect_block_reason_at(21_950).is_none());
        let _ = tr.set_tether_state(TetherState::Disconnected, "operator", 22_000, unix0 + 22);
        feed(&mut tr, 22_000, 27_000, 11.67, Some(0.45));
        feed(&mut tr, 27_000, 28_500, 11.90, Some(0.45));
        for t in (28_550..=35_000u64).step_by(50) {
            tr.observe_with_bus(
                t,
                unix0 + t / 1000,
                11.85,
                true,
                Some(0.65),
                Some(11.85 * 0.65),
            );
            assert!(
                tr.motion_block_reason_at(t).is_some(),
                "loss_at={loss_at}: camera load after replug unlocked at t={t}ms"
            );
        }
        assert_eq!(tr.snapshot().state, PowerState::Charging);
    }

    // B4: Mild loaded replug (11.90 -> 11.78 clear -> 11.90 replug -> 11.85 @ 0.65 A -> 1
    // overflow frame at 11.85 V) must retain the corroborated veto across the overflow frame.
    let mut mild_ovf = PowerTracker::new(None);
    mild_ovf.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(11.40 * 0.45));
    feed(&mut mild_ovf, 0, 7_000, 11.40, Some(0.45));
    feed(&mut mild_ovf, 7_000, 17_000, 11.90, Some(0.45));
    feed(&mut mild_ovf, 17_000, 24_000, 11.78, Some(0.45));
    assert!(
        mild_ovf
            .operator_disconnect_block_reason_at(24_000)
            .is_none()
    );
    let _ = mild_ovf.set_tether_state(TetherState::Disconnected, "operator", 24_000, unix0 + 24);
    feed(&mut mild_ovf, 24_000, 27_000, 11.78, Some(0.45));
    feed(&mut mild_ovf, 27_000, 28_500, 11.90, Some(0.45));
    feed(&mut mild_ovf, 28_500, 29_300, 11.85, Some(0.65));
    assert!(mild_ovf.motion_block_reason_at(29_300).is_some());
    mild_ovf.observe_with_bus(29_350, unix0 + 29, 11.85, true, None, None);
    assert!(
        mild_ovf.motion_block_reason_at(29_350).is_some(),
        "single overflow during mild loaded replug must not release motion veto"
    );

    // B5: Short 400 ms upward spike aligned with the 1 Hz sampler after lowering float
    // (12.42 -> 12.26 -> 12.15 for 600 ms -> 12.26 for 400 ms -> 12.10 @ 0.65 A) stays locked.
    let mut spike_al = PowerTracker::new(None);
    for t in (0..19_050u64).step_by(50) {
        let (v, a) = if t < 6_000 {
            (12.42, 0.45)
        } else if t < 11_050 {
            (12.26, 0.45)
        } else if t < 11_650 {
            (12.15, 0.45)
        } else if t < 12_050 {
            (12.26, 0.45)
        } else {
            (12.10, 0.65)
        };
        spike_al.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
    }
    assert!(spike_al.snapshot().state.is_on_charger());
    assert!(
        spike_al
            .operator_disconnect_block_reason_at(19_000)
            .is_some()
    );

    // B6 + order invariance: 1.5 s overflow burst during 12.15 V float AND load_then_taper
    // (12.42@0.45A -> 12.37@0.65A -> 12.10@0.65A, OCV 12.2625 V >= 12.245 V) both stay locked.
    let mut burst = PowerTracker::new(None);
    for t in (0..18_500u64).step_by(50) {
        let (v, a) = if t < 10_000 {
            (12.42, Some(0.45))
        } else if t < 11_500 {
            (12.15, None)
        } else {
            (12.10, Some(0.65))
        };
        burst.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
    }
    assert!(burst.snapshot().state.is_on_charger());
    assert!(burst.operator_disconnect_block_reason_at(18_450).is_some());

    let mut load_then_tap = PowerTracker::new(None);
    for t in (0..22_000u64).step_by(50) {
        let (v, a) = if t < 10_000 {
            (12.42, 0.45)
        } else if t < 15_000 {
            (12.37, 0.65)
        } else {
            (12.10, 0.65)
        };
        load_then_tap.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
    }
    assert!(load_then_tap.snapshot().state.is_on_charger());
    assert!(
        load_then_tap
            .operator_disconnect_block_reason_at(21_950)
            .is_some()
    );

    // N1: Continuous 5 s genuine unplug ramp (12.42 -> 12.07 V @ 0.45 A) must NOT get
    // trapped by float-plateau tracking and must detach & allow operator confirmation.
    let mut ramp_unplug = PowerTracker::new(None);
    for t in (0..30_000u64).step_by(50) {
        let v = if t < 10_000 {
            12.42
        } else if t >= 15_000 {
            12.07
        } else {
            (1242 - ((t - 10_000) * 35 / 5_000) as i32) as f64 / 100.0
        };
        ramp_unplug.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.45), Some(v * 0.45));
    }
    assert_eq!(ramp_unplug.snapshot().state, PowerState::Discharging);
    assert!(
        ramp_unplug
            .operator_disconnect_block_reason_at(29_950)
            .is_none()
    );
}

#[test]
fn guards_first_frame_attach_same_frame_ocv_overflow_burst_replug_spike_and_ripple() {
    let unix0 = 1_799_400_000u64;
    let feed = |tr: &mut PowerTracker, t_start: u64, t_end: u64, v: f64, a: Option<f64>| {
        let mut t = t_start;
        while t < t_end {
            t += 50;
            let w = a.map(|cur| v * cur);
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, w);
        }
    };

    // B1: First-frame attachment veto (direct attach, mild replug, and auto-detach replug at
    // both 1 frame and 5 frames) must block immediately without waiting for EMA convergence.
    let mut dir1 = PowerTracker::new(None);
    dir1.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(5.70));
    feed(&mut dir1, 0, 7_000, 11.40, Some(0.50));
    let _ = dir1.set_tether_state(TetherState::Disconnected, "operator", 7_000, unix0 + 7);
    feed(&mut dir1, 7_000, 9_950, 11.40, Some(0.50));
    dir1.observe_with_bus(10_000, unix0 + 10, 11.90, true, Some(0.50), Some(5.95));
    assert!(
        dir1.motion_block_reason_at(10_000).is_some(),
        "first elevated frame of direct attach must block immediately"
    );

    let mut auto_rep = PowerTracker::new(None);
    auto_rep.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(11.40 * 0.45));
    feed(&mut auto_rep, 0, 7_000, 11.40, Some(0.45));
    feed(&mut auto_rep, 7_000, 17_000, 11.90, Some(0.45));
    feed(&mut auto_rep, 17_000, 23_950, 11.67, Some(0.45));
    assert_eq!(auto_rep.snapshot().state, PowerState::Discharging);
    for k in 0..5u64 {
        let t = 24_000 + k * 50;
        auto_rep.observe_with_bus(
            t,
            unix0 + t / 1000,
            11.90,
            true,
            Some(0.45),
            Some(11.90 * 0.45),
        );
        assert!(
            auto_rep.operator_disconnect_block_reason_at(t).is_some(),
            "auto-detach replug frame {} must reject /tether and /drive",
            k + 1
        );
    }

    // B2: Same-frame instantaneous OCV on operator clear rejects loaded replug (11.76@1.01A,
    // OCV 12.0125 V) while still permitting pure IR sag while unplugged (11.64@1.01A, 11.8925).
    for (v_last, expect_clear, label) in [
        (11.76, false, "op_loaded_first"),
        (11.64, true, "op_sag_only_first"),
    ] {
        let mut tr = PowerTracker::new(None);
        tr.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(11.40 * 0.45));
        feed(&mut tr, 0, 7_000, 11.40, Some(0.45));
        feed(&mut tr, 7_000, 17_000, 11.90, Some(0.45));
        feed(&mut tr, 17_000, 24_450, 11.78, Some(0.45));
        tr.observe_with_bus(
            24_500,
            unix0 + 24,
            v_last,
            true,
            Some(1.01),
            Some(v_last * 1.01),
        );
        assert_eq!(
            tr.can_operator_clear_inferred_charging_at(24_500),
            expect_clear,
            "{label}"
        );
    }

    // B3: Extended 5 s overflow at 12.15 V after 12.42 V CV must update departed plateau to
    // 12.15 V so replug from 11.95 -> 12.15 V re-latches cleanly.
    let mut fl_burst = PowerTracker::new(None);
    for t in (0..22_000u64).step_by(50) {
        let (v, a) = if t < 10_000 {
            (12.42, Some(0.45))
        } else if t < 15_000 {
            (12.15, None)
        } else {
            (11.95, Some(0.45))
        };
        fl_burst.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
    }
    assert!(
        fl_burst
            .operator_disconnect_block_reason_at(21_950)
            .is_none()
    );
    let _ = fl_burst.set_tether_state(TetherState::Disconnected, "operator", 22_000, unix0 + 22);
    feed(&mut fl_burst, 22_000, 25_000, 11.95, Some(0.45));
    feed(&mut fl_burst, 25_000, 32_500, 12.15, Some(0.45));
    assert!(fl_burst.motion_block_reason_at(32_500).is_some());
    assert_eq!(fl_burst.snapshot().state, PowerState::Charging);

    // B4: Single overflow coinciding with camera step during mild replug (11.90 -> 11.81 ->
    // 11.90 -> frame 570 ovf + 11.83@0.73A) keeps veto continuous through resynchronization.
    let mut step_ovf = PowerTracker::new(None);
    step_ovf.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(11.40 * 0.45));
    feed(&mut step_ovf, 0, 7_000, 11.40, Some(0.45));
    feed(&mut step_ovf, 7_000, 17_000, 11.90, Some(0.45));
    feed(&mut step_ovf, 17_000, 24_000, 11.81, Some(0.45));
    let _ = step_ovf.set_tether_state(TetherState::Disconnected, "operator", 24_000, unix0 + 24);
    feed(&mut step_ovf, 24_000, 27_000, 11.81, Some(0.45));
    feed(&mut step_ovf, 27_000, 28_450, 11.90, Some(0.45));
    for k in 0..6u64 {
        let t = 28_500 + k * 50;
        let a = (k > 0).then_some(0.73);
        step_ovf.observe_with_bus(t, unix0 + t / 1000, 11.83, true, a, a.map(|c| 11.83 * c));
        assert!(
            step_ovf.motion_block_reason_at(t).is_some(),
            "overflow + camera step released veto on resync frame {k}"
        );
    }

    // B5: Brief 400 ms upward excursion during partial-baseline attach (11.67 -> 11.73 ->
    // 11.67 -> 11.62 @ 0.70 A) must not raise the corroborated OCV floor.
    let mut part_spike = PowerTracker::new(None);
    for t in (0..7_000u64).step_by(50) {
        let a = (t % 2_000 != 0 || t == 0).then_some(0.50);
        part_spike.observe_with_bus(t, unix0 + t / 1000, 11.40, true, a, a.map(|c| 11.40 * c));
    }
    let _ = part_spike.set_tether_state(TetherState::Disconnected, "operator", 7_000, unix0 + 7);
    for t in (7_000..15_500u64).step_by(50) {
        let i = t / 50;
        let (v, a) = if i < 200 {
            (11.40, (i != 160).then_some(0.50))
        } else if i < 215 {
            (11.67, Some(0.50))
        } else if i < 223 {
            (11.73, Some(0.50))
        } else if i < 230 {
            (11.67, Some(0.50))
        } else {
            (11.62, Some(0.70))
        };
        part_spike.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
        if i >= 200 {
            assert!(
                part_spike.motion_block_reason_at(t).is_some(),
                "400 ms spike defeated partial-baseline retention at frame {i}"
            );
        }
    }
    assert_eq!(part_spike.snapshot().state, PowerState::Charging);

    // B6 + N1 + load-order invariance: ADC ripple (12.12 <-> 12.14 V, including 51 ms PTY
    // wall-clock cadence) and 12.13 V camera-first/taper-first both stay locked, while 10 s,
    // 15 s, and 20 s unplug ramps detach cleanly.
    for dt_ms in [50u64, 51u64] {
        let mut ripple = PowerTracker::new(None);
        let rip_seq = [12.12, 12.12, 12.13, 12.13, 12.14, 12.14, 12.13, 12.13];
        for i in 0..370u64 {
            let t = i * dt_ms;
            let (v, a) = if i < 200 {
                (12.42, 0.45)
            } else if i < 230 {
                (rip_seq[((i - 200) % 8) as usize], 0.45)
            } else {
                (12.08, 0.65)
            };
            ripple.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
        }
        assert!(ripple.snapshot().state.is_on_charger(), "dt_ms={dt_ms}");
        assert!(
            ripple
                .operator_disconnect_block_reason_at(369 * dt_ms)
                .is_some(),
            "dt_ms={dt_ms}"
        );
    }

    // B3 load-drop during overflow burst: CV @ 1.00 A -> 5 s overflow float @ 12.15 V ->
    // unplug -> return @ 12.15 V / 0.45 A must still re-latch without stale cached current
    // poisoning the currentless plateau OCV comparison.
    let mut burst_hi_load = PowerTracker::new(None);
    burst_hi_load.observe_with_bus(0, unix0, 12.42, true, Some(1.00), Some(12.42));
    feed(&mut burst_hi_load, 0, 10_000, 12.42, Some(1.00));
    feed(&mut burst_hi_load, 10_000, 15_000, 12.15, None);
    feed(&mut burst_hi_load, 15_000, 22_000, 11.95, Some(0.45));
    assert!(
        burst_hi_load
            .operator_disconnect_block_reason_at(22_000)
            .is_none()
    );
    let _ =
        burst_hi_load.set_tether_state(TetherState::Disconnected, "operator", 22_000, unix0 + 22);
    feed(&mut burst_hi_load, 22_000, 25_000, 11.95, Some(0.45));
    feed(&mut burst_hi_load, 25_000, 32_500, 12.15, Some(0.45));
    assert!(burst_hi_load.motion_block_reason_at(32_500).is_some());
    assert_eq!(burst_hi_load.snapshot().state, PowerState::Charging);

    let mut cam_first_low = PowerTracker::new(None);
    for i in 0..440u64 {
        let t = i * 50;
        let (v, a) = if i < 200 {
            (12.42, 0.45)
        } else if i < 300 {
            (12.37, 0.65)
        } else {
            (12.08, 0.65)
        };
        cam_first_low.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
    }
    assert!(cam_first_low.snapshot().state.is_on_charger());
    assert!(
        cam_first_low
            .operator_disconnect_block_reason_at(21_950)
            .is_some()
    );

    for ramp_frames in [200u64, 300u64, 400u64] {
        for dt_ms in [50u64, 51u64] {
            let mut slow_ramp = PowerTracker::new(None);
            let total = 500 + ramp_frames;
            for i in 0..total {
                let t = i * dt_ms;
                let v = if i < 200 {
                    12.42
                } else if i >= 200 + ramp_frames {
                    12.07
                } else {
                    (1242 - ((i - 200) * 35 / ramp_frames) as i32) as f64 / 100.0
                };
                slow_ramp.observe_with_bus(
                    t,
                    unix0 + t / 1000,
                    v,
                    true,
                    Some(0.45),
                    Some(v * 0.45),
                );
            }
            assert_eq!(
                slow_ramp.snapshot().state,
                PowerState::Discharging,
                "ramp_frames={ramp_frames} dt_ms={dt_ms} must detach rather than trap charging"
            );
            assert!(
                slow_ramp
                    .operator_disconnect_block_reason_at((total - 1) * dt_ms)
                    .is_none(),
                "ramp_frames={ramp_frames} dt_ms={dt_ms}"
            );
        }
    }
}

#[test]
fn guards_post_detach_ocv_pruning_frame_continuity_loaded_float_and_short_float_steps() {
    let unix0 = 1_799_500_000u64;

    // B1: Operator clear or automatic detach after an IR-only load step must retain OCV-matched
    // post-drop history so immediate replug (loaded or unloaded) stays blocked on every frame.
    for (rv, ra, label) in [(11.76, 1.01, "loaded"), (11.90, 0.45, "unloaded")] {
        let mut tr = PowerTracker::new(None);
        for i in 0..510u64 {
            let t = i * 50;
            let (v, a) = if i < 140 {
                (11.40, 0.45)
            } else if i < 340 {
                (11.90, 0.45)
            } else if i < 490 {
                (11.78, 0.45)
            } else {
                (11.64, 1.01)
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
        }
        assert!(
            tr.operator_disconnect_block_reason_at(509 * 50).is_none(),
            "{label}: operator clear should succeed"
        );
        let _ = tr.set_tether_state(TetherState::Disconnected, "operator", 509 * 50, unix0 + 25);
        for i in 510..660u64 {
            let t = i * 50;
            tr.observe_with_bus(t, unix0 + t / 1000, rv, true, Some(ra), Some(rv * ra));
            assert!(
                tr.motion_block_reason_at(t).is_some(),
                "{label}: motion veto dropped at frame {i}"
            );
        }
        assert_eq!(tr.snapshot().state, PowerState::Charging, "{label}");
    }

    // B1 (auto_late_load): automatic detach with a late camera load step + operator confirm
    // + rapid loaded replug.
    let mut auto_late = PowerTracker::new(None);
    for i in 0..420u64 {
        let t = i * 50;
        let (v, a) = if i < 140 {
            (11.40, 0.45)
        } else if i < 340 {
            (11.90, 0.45)
        } else if i < 390 {
            (11.67, 0.45)
        } else {
            (11.62, 0.65)
        };
        auto_late.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
    }
    assert!(
        auto_late
            .operator_disconnect_block_reason_at(419 * 50)
            .is_none()
    );
    let _ = auto_late.set_tether_state(TetherState::Disconnected, "operator", 419 * 50, unix0 + 21);
    for i in 420..570u64 {
        let t = i * 50;
        auto_late.observe_with_bus(t, unix0 + t / 1000, 11.85, true, Some(0.65), Some(7.7025));
        assert!(
            auto_late.motion_block_reason_at(t).is_some(),
            "auto_late_load: veto dropped at frame {i}"
        );
    }
    assert_eq!(auto_late.snapshot().state, PowerState::Charging);

    // B2: Instantaneous frame-1 attachment seeds persistent suspicion across frame-2 overflow
    // (`loaded_return_second_overflow`) and early camera step (`early_camera_partial`).
    let mut ret_ovf = PowerTracker::new(None);
    for i in 0..480u64 {
        let t = i * 50;
        let v = if i < 140 {
            11.40
        } else if i < 340 {
            11.90
        } else {
            11.78
        };
        ret_ovf.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.45), Some(v * 0.45));
    }
    let _ = ret_ovf.set_tether_state(TetherState::Disconnected, "operator", 479 * 50, unix0 + 24);
    for i in 480..540u64 {
        let t = i * 50;
        ret_ovf.observe_with_bus(t, unix0 + t / 1000, 11.78, true, Some(0.45), Some(5.301));
    }
    for i in 540..545u64 {
        let t = i * 50;
        let a = (i != 541).then_some(0.65);
        ret_ovf.observe_with_bus(t, unix0 + t / 1000, 11.85, true, a, a.map(|c| 11.85 * c));
        assert!(
            ret_ovf.motion_block_reason_at(t).is_some(),
            "loaded_return_second_overflow dropped veto at frame {i}"
        );
    }

    let mut early_cam = PowerTracker::new(None);
    for i in 0..140u64 {
        let t = i * 50;
        let a = (!matches!(i, 40 | 80 | 120)).then_some(0.50);
        early_cam.observe_with_bus(t, unix0 + t / 1000, 11.40, true, a, a.map(|c| 11.40 * c));
    }
    let _ = early_cam.set_tether_state(TetherState::Disconnected, "operator", 139 * 50, unix0 + 7);
    for i in 140..310u64 {
        let t = i * 50;
        let (v, a) = if i < 200 {
            (11.40, (i != 160).then_some(0.50))
        } else if i < 205 {
            (11.67, Some(0.50))
        } else {
            (11.62, Some(0.70))
        };
        early_cam.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
        if i >= 200 {
            assert!(
                early_cam.motion_block_reason_at(t).is_some(),
                "early_camera_partial dropped veto at frame {i}"
            );
        }
    }
    assert_eq!(early_cam.snapshot().state, PowerState::Charging);

    // B3 (`ovf_under`): single overflow while loaded replug terminal voltage (11.80 @ 0.85 A)
    // is below unloaded baseline (11.81 V) preserves the established veto.
    let mut ovf_under = PowerTracker::new(None);
    for i in 0..480u64 {
        let t = i * 50;
        let v = if i < 140 {
            11.40
        } else if i < 340 {
            11.90
        } else {
            11.81
        };
        ovf_under.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.45), Some(v * 0.45));
    }
    let _ = ovf_under.set_tether_state(TetherState::Disconnected, "operator", 479 * 50, unix0 + 24);
    for i in 480..590u64 {
        let t = i * 50;
        let (v, a) = if i < 540 {
            (11.81, Some(0.45))
        } else if i < 570 {
            (11.90, Some(0.45))
        } else {
            (11.80, (i != 586).then_some(0.85))
        };
        ovf_under.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
        if i >= 540 {
            assert!(
                ovf_under.motion_block_reason_at(t).is_some(),
                "ovf_under dropped veto at frame {i}"
            );
        }
    }

    // B4 (`loaded_float_burst`): 5 s overflow float at 12.15 V -> unplug 11.95 @ 0.45 A ->
    // loaded replug 12.10 @ 0.65 A (+0.20 V OCV) blocks immediately and re-latches Charging.
    let mut lfb = PowerTracker::new(None);
    for i in 0..440u64 {
        let t = i * 50;
        let (v, a) = if i < 200 {
            (12.42, Some(0.45))
        } else if i < 300 {
            (12.15, None)
        } else {
            (11.95, Some(0.45))
        };
        lfb.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
    }
    assert!(lfb.operator_disconnect_block_reason_at(439 * 50).is_none());
    let _ = lfb.set_tether_state(TetherState::Disconnected, "operator", 439 * 50, unix0 + 22);
    for i in 440..650u64 {
        let t = i * 50;
        let (v, a) = if i < 500 {
            (11.95, 0.45)
        } else {
            (12.10, 0.65)
        };
        lfb.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
        if i >= 500 {
            assert!(
                lfb.motion_block_reason_at(t).is_some(),
                "loaded_float_burst dropped veto at frame {i}"
            );
        }
    }
    assert_eq!(lfb.snapshot().state, PowerState::Charging);

    // B5: Short 600 ms float at 12.12 V (`float_floor_short`), ripple touching 12.11 V
    // (`float_exact_ripple`), and wider 12.12/12.14 ripple at 0.43 A (`float_low_ripple`)
    // followed by a 200 mA pure-IR camera load step must all remain locked on charger.
    let mut short_fl = PowerTracker::new(None);
    for i in 0..352u64 {
        let t = i * 50;
        let (v, a) = if i < 200 {
            (12.42, 0.45)
        } else if i < 212 {
            (12.12, 0.45)
        } else {
            (12.07, 0.65)
        };
        short_fl.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
    }
    assert!(short_fl.snapshot().state.is_on_charger());
    assert!(
        short_fl
            .operator_disconnect_block_reason_at(351 * 50)
            .is_some()
    );

    let mut exact_rip = PowerTracker::new(None);
    let exact_seq = [12.11, 12.12, 12.13, 12.12];
    for i in 0..440u64 {
        let t = i * 50;
        let (v, a) = if i < 200 {
            (12.42, 0.45)
        } else if i < 300 {
            (exact_seq[(((i - 200) / 2) % 4) as usize], 0.45)
        } else {
            (12.07, 0.65)
        };
        exact_rip.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
    }
    assert!(exact_rip.snapshot().state.is_on_charger());
    assert!(
        exact_rip
            .operator_disconnect_block_reason_at(439 * 50)
            .is_some()
    );

    let mut low_rip = PowerTracker::new(None);
    let low_seq = [12.12, 12.14];
    for i in 0..370u64 {
        let t = i * 50;
        let (v, a) = if i < 200 {
            (12.42, 0.43)
        } else if i < 230 {
            (low_seq[(((i - 200) / 6) % 2) as usize], 0.43)
        } else {
            (12.08, 0.63)
        };
        low_rip.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
    }
    assert!(low_rip.snapshot().state.is_on_charger());
    assert!(
        low_rip
            .operator_disconnect_block_reason_at(369 * 50)
            .is_some()
    );
}

#[test]
fn guards_motor_sag_post_drive_attach_tail_dip_overshoot_overflow_transition_and_float_floor() {
    let unix0 = 1_799_600_000u64;

    // N1 (`motor_sag` & `motor_mild`): Active wheel-drive sag after operator clear preserves
    // compensated OCV (11.81 @ 0.45 -> 11.66 @ 1.05 or 11.71 @ 0.85 while !motors_idle) and
    // must NEVER trigger phantom OCV attach or halt driving.
    for (mv, ma, label) in [(11.66, 1.05, "motor_sag"), (11.71, 0.85, "motor_mild")] {
        let mut tr = PowerTracker::new(None);
        for i in 0..480u64 {
            let t = i * 50;
            let v = if i < 140 {
                11.40
            } else if i < 340 {
                11.90
            } else {
                11.81
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.45), Some(v * 0.45));
        }
        assert!(
            tr.operator_disconnect_block_reason_at(479 * 50).is_none(),
            "{label}"
        );
        let _ = tr.set_tether_state(TetherState::Disconnected, "operator", 479 * 50, unix0 + 24);
        for i in 480..540u64 {
            let t = i * 50;
            tr.observe_with_bus(t, unix0 + t / 1000, 11.81, true, Some(0.45), Some(5.3145));
        }
        for i in 540..560u64 {
            let t = i * 50;
            tr.observe_with_bus(t, unix0 + t / 1000, mv, false, Some(ma), Some(mv * ma));
            assert!(
                tr.motion_block_reason_at(t).is_none(),
                "{label}: false charger veto halted drive at frame {i}"
            );
        }
    }

    // B6 (`park_long` & `settle_recent`): Post-drive attachment after 35 s motion + 1 s park
    // and loaded replug + frame-2 overflow during 3 s motor settling must both block on every frame.
    let mut park = PowerTracker::new(None);
    for i in 0..140u64 {
        let t = i * 50;
        park.observe_with_bus(t, unix0 + t / 1000, 11.40, true, Some(0.45), Some(5.13));
    }
    let _ = park.set_tether_state(TetherState::Disconnected, "operator", 139 * 50, unix0 + 7);
    for i in 140..935u64 {
        let t = i * 50;
        let (v, a, idle) = if i < 200 {
            (11.40, 0.45, true)
        } else if i < 900 {
            (11.35, 0.65, false)
        } else if i < 920 {
            (11.40, 0.45, true)
        } else {
            (11.90, 0.45, true)
        };
        park.observe_with_bus(t, unix0 + t / 1000, v, idle, Some(a), Some(v * a));
        if i >= 920 {
            assert!(
                park.motion_block_reason_at(t).is_some(),
                "park_long missed post-drive attach at frame {i}"
            );
        }
    }

    let mut settle = PowerTracker::new(None);
    for i in 0..480u64 {
        let t = i * 50;
        let v = if i < 140 {
            11.40
        } else if i < 340 {
            11.90
        } else {
            11.78
        };
        settle.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.45), Some(v * 0.45));
    }
    let _ = settle.set_tether_state(TetherState::Disconnected, "operator", 479 * 50, unix0 + 24);
    for i in 480..545u64 {
        let t = i * 50;
        let (v, a, idle) = if i < 510 {
            (11.78, Some(0.45), true)
        } else if i < 515 {
            (11.73, Some(0.65), false)
        } else if i < 540 {
            (11.78, Some(0.45), true)
        } else {
            (11.85, (i != 541).then_some(0.65), true)
        };
        settle.observe_with_bus(t, unix0 + t / 1000, v, idle, a, a.map(|c| v * c));
        if i >= 540 {
            assert!(
                settle.motion_block_reason_at(t).is_some(),
                "settle_recent dropped veto at frame {i}"
            );
        }
    }

    // B1 (`tail_dip`): Extra 50 mV decline before operator confirm still preserves >= 3 post-drop
    // baseline samples so immediate replug blocks on frame 1 and commits Charging.
    let mut tail_dip = PowerTracker::new(None);
    for i in 0..510u64 {
        let t = i * 50;
        let v = if i < 140 {
            11.40
        } else if i < 340 {
            11.90
        } else if i < 490 {
            11.78
        } else {
            11.73
        };
        tail_dip.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.45), Some(v * 0.45));
    }
    assert!(
        tail_dip
            .operator_disconnect_block_reason_at(509 * 50)
            .is_none()
    );
    let _ = tail_dip.set_tether_state(TetherState::Disconnected, "operator", 509 * 50, unix0 + 25);
    for i in 510..660u64 {
        let t = i * 50;
        tail_dip.observe_with_bus(t, unix0 + t / 1000, 11.90, true, Some(0.45), Some(5.355));
        assert!(
            tail_dip.motion_block_reason_at(t).is_some(),
            "tail_dip dropped veto at frame {i}"
        );
    }
    assert_eq!(tail_dip.snapshot().state, PowerState::Charging);

    // B2 (`front_peak` & `front_long`): 1-frame or 5-frame initial attach overshoot to 11.73 V
    // before settling to 11.67 V and loading to 11.62 V @ 0.70 A must not poison OCV floor.
    for overshoot_frames in [1u64, 5u64] {
        let mut tr = PowerTracker::new(None);
        for i in 0..140u64 {
            let t = i * 50;
            let a = (!matches!(i, 40 | 80 | 120)).then_some(0.50);
            tr.observe_with_bus(t, unix0 + t / 1000, 11.40, true, a, a.map(|c| 11.40 * c));
        }
        let _ = tr.set_tether_state(TetherState::Disconnected, "operator", 139 * 50, unix0 + 7);
        for i in 140..320u64 {
            let t = i * 50;
            let (v, a) = if i < 200 {
                (11.40, (i != 160).then_some(0.50))
            } else if i < 200 + overshoot_frames {
                (11.73, Some(0.50))
            } else if i < 230 {
                (11.67, Some(0.50))
            } else {
                (11.62, Some(0.70))
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
            if i >= 200 {
                assert!(
                    tr.motion_block_reason_at(t).is_some(),
                    "overshoot={overshoot_frames} dropped veto at frame {i}"
                );
            }
        }
        assert_eq!(tr.snapshot().state, PowerState::Charging);
    }

    // B3 (`loaded_two` & `loaded_heavy`): 1–2 overflow frames coinciding with a 100–200 mV
    // load sag during corroborated replug keep the motion veto intact.
    for (lv, la, ovf_end, label) in [
        (11.80, 0.85, 572u64, "loaded_two"),
        (11.70, 1.25, 571u64, "loaded_heavy"),
    ] {
        let mut tr = PowerTracker::new(None);
        for i in 0..480u64 {
            let t = i * 50;
            let v = if i < 140 {
                11.40
            } else if i < 340 {
                11.90
            } else {
                11.81
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.45), Some(v * 0.45));
        }
        let _ = tr.set_tether_state(TetherState::Disconnected, "operator", 479 * 50, unix0 + 24);
        for i in 480..580u64 {
            let t = i * 50;
            let (v, a) = if i < 540 {
                (11.81, Some(0.45))
            } else if i < 570 {
                (11.90, Some(0.45))
            } else {
                (lv, (i >= ovf_end).then_some(la))
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
            if i >= 540 {
                assert!(
                    tr.motion_block_reason_at(t).is_some(),
                    "{label}: dropped veto at frame {i}"
                );
            }
        }
    }

    // B4 (`departed_early` / `departed_older`): Currentless 12.15 V float -> unplug WITH
    // camera already on (11.90 @ 0.65 A) -> replug (12.10 @ 0.65 A, +0.20 V OCV) re-latches.
    let mut dep = PowerTracker::new(None);
    for i in 0..440u64 {
        let t = i * 50;
        let (v, a) = if i < 200 {
            (12.42, Some(0.45))
        } else if i < 300 {
            (12.15, None)
        } else {
            (11.90, Some(0.65))
        };
        dep.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
    }
    assert!(dep.operator_disconnect_block_reason_at(439 * 50).is_none());
    let _ = dep.set_tether_state(TetherState::Disconnected, "operator", 439 * 50, unix0 + 22);
    for i in 440..650u64 {
        let t = i * 50;
        let (v, a) = if i < 500 {
            (11.90, 0.65)
        } else {
            (12.10, 0.65)
        };
        dep.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
        if i >= 500 {
            assert!(
                dep.motion_block_reason_at(t).is_some(),
                "departed_early dropped veto at frame {i}"
            );
        }
    }
    assert_eq!(dep.snapshot().state, PowerState::Charging);

    // B5 + N2: `short_prev`, `short_at`, `short_load_ramp`, and `floor_camera_first` all stay
    // locked at 12.07 @ 0.65 A (OCV 12.2325 V == 12.12 @ 0.45 A), while `independent_unplug`
    // (12.42 -> 12.11 @ 0.45 A -> 12.06 @ 0.65 A, OCV 12.2225 V) cleanly detaches.
    for (loss, label) in [(Some(211u64), "short_prev"), (Some(212u64), "short_at")] {
        let mut tr = PowerTracker::new(None);
        for i in 0..352u64 {
            let t = i * 50;
            let (v, a) = if i < 200 {
                (12.42, Some(0.45))
            } else if i < 212 {
                (12.12, (loss != Some(i)).then_some(0.45))
            } else {
                (12.07, (loss != Some(i)).then_some(0.65))
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|c| v * c));
        }
        assert!(tr.snapshot().state.is_on_charger(), "{label}");
        assert!(
            tr.operator_disconnect_block_reason_at(351 * 50).is_some(),
            "{label}"
        );
    }

    let mut ramp_load = PowerTracker::new(None);
    for i in 0..352u64 {
        let t = i * 50;
        let (v, a) = if i < 200 {
            (12.42, 0.45)
        } else if i < 212 {
            (12.12, 0.45)
        } else if i == 212 {
            (12.10, 0.53)
        } else if i == 213 {
            (12.08, 0.61)
        } else {
            (12.07, 0.65)
        };
        ramp_load.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
    }
    assert!(ramp_load.snapshot().state.is_on_charger());
    assert!(
        ramp_load
            .operator_disconnect_block_reason_at(351 * 50)
            .is_some()
    );

    let mut fl_cam_first = PowerTracker::new(None);
    for i in 0..440u64 {
        let t = i * 50;
        let (v, a) = if i < 200 {
            (12.42, 0.45)
        } else if i < 300 {
            (12.37, 0.65)
        } else {
            (12.07, 0.65)
        };
        fl_cam_first.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
    }
    assert!(fl_cam_first.snapshot().state.is_on_charger());
    assert!(
        fl_cam_first
            .operator_disconnect_block_reason_at(439 * 50)
            .is_some()
    );

    let mut ind_unplug = PowerTracker::new(None);
    for i in 0..400u64 {
        let t = i * 50;
        let (v, a) = if i < 200 {
            (12.42, 0.45)
        } else if i < 240 {
            (12.11, 0.45)
        } else {
            (12.06, 0.65)
        };
        ind_unplug.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
    }
    assert_eq!(ind_unplug.snapshot().state, PowerState::Discharging);
    assert!(
        ind_unplug
            .operator_disconnect_block_reason_at(399 * 50)
            .is_none()
    );

    // Live hardware regression: high-SoC charger plug-in (11.84 -> 12.08 V, +0.24 V) and
    // slower slope attach (+0.15 V over 45 s) under routine Pi 5 idle jitter (5.12 <-> 6.66 W,
    // ~0.9 W swings every ~2 s) must both latch Charging promptly instead of getting blanked
    // indefinitely by `LOAD_STEP_W`.
    let mut live_hi_soc = PowerTracker::new(None);
    for i in 0..140u64 {
        let t = i * 50;
        let a = if (i / 20) % 2 == 0 { 0.43 } else { 0.51 };
        live_hi_soc.observe_with_bus(t, unix0 + t / 1000, 11.84, true, Some(a), Some(11.84 * a));
    }
    let _ =
        live_hi_soc.set_tether_state(TetherState::Disconnected, "operator", 139 * 50, unix0 + 7);
    for i in 140..340u64 {
        let t = i * 50;
        let v = if i < 200 { 11.84 } else { 12.08 };
        let a = if (i / 15) % 2 == 0 { 0.43 } else { 0.51 };
        live_hi_soc.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
        if i >= 200 {
            assert!(
                live_hi_soc.motion_block_reason_at(t).is_some(),
                "high-SoC +0.24 V plug-in must block motion immediately at frame {i}"
            );
        }
    }
    assert_eq!(live_hi_soc.snapshot().state, PowerState::Charging);
    assert_eq!(live_hi_soc.snapshot().tether_state, TetherState::Connected);

    // OCV-corroborated slope attach (+0.15 V ramp over 60 s) under larger 1.5 W CPU bursts
    // must still latch `Charging` via `AttachSlope` rather than resetting hold on every burst.
    let mut slope_jitter = PowerTracker::new(None);
    for i in 0..200u64 {
        let t = i * 50;
        slope_jitter.observe_with_bus(t, unix0 + t / 1000, 11.85, true, Some(0.45), Some(5.33));
    }
    let _ =
        slope_jitter.set_tether_state(TetherState::Disconnected, "operator", 199 * 50, unix0 + 10);
    for i in 200..1_700u64 {
        let t = i * 50;
        let prog = ((i - 200) as f64 / 1_200.0).min(1.0);
        let burst = (i % 100) < 10; // periodic +1.5 W / 0.13 A Pi CPU burst every 5 s
        let a = if burst { 0.58 } else { 0.45 };
        let ocv = 11.9625 + 0.15 * prog;
        let v = ocv - a * PACK_R_INT_OHM;
        slope_jitter.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
    }
    assert_eq!(slope_jitter.snapshot().state, PowerState::Charging);
    assert_eq!(slope_jitter.snapshot().tether_state, TetherState::Connected);

    // Live hardware regression: unplug from 12.13 V charging to 11.90..11.93 V with real Pi 5
    // idle raw ripple (0.030 V raw span, 0.445..0.534 A current jitter, 0.016 V OCV span)
    // must both permit `POST /tether disconnected` after 3 s AND auto-detach via OCV-backed
    // `DetachSlope` within 20 s even under periodic 1.5 W CPU bursts.
    let mut live_unplug_op = PowerTracker::new(None);
    for i in 0..140u64 {
        let t = i * 50;
        live_unplug_op.observe_with_bus(t, unix0 + t / 1000, 11.93, true, Some(0.46), Some(5.49));
    }
    for i in 140..1_340u64 {
        let t = i * 50;
        live_unplug_op.observe_with_bus(t, unix0 + t / 1000, 12.13, true, Some(0.46), Some(5.58));
    }
    assert_eq!(live_unplug_op.snapshot().state, PowerState::Charging);
    for i in 1_340..1_540u64 {
        let t = i * 50;
        // Real measured Pi 5 idle ripple: 11.90 V @ 0.53 A (OCV 12.0325) <-> 11.93 V @ 0.45 A (OCV 12.0425)
        let dip = (i / 10) % 2 == 0;
        let (v, a) = if dip { (11.90, 0.53) } else { (11.93, 0.45) };
        live_unplug_op.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
    }
    assert!(
        live_unplug_op
            .operator_disconnect_block_reason_at(1_539 * 50)
            .is_none(),
        "live unplugged ripple (11.90..11.93 V, constant OCV) must allow operator clear: {:?}",
        live_unplug_op.operator_disconnect_block_reason_at(1_539 * 50)
    );
    // Continuing with periodic 1.5 W CPU bursts must also auto-detach via OCV `DetachSlope`.
    for i in 1_540..1_840u64 {
        let t = i * 50;
        let burst = (i % 100) < 10;
        let a = if burst { 0.58 } else { 0.45 };
        let v = 12.04 - a * PACK_R_INT_OHM;
        live_unplug_op.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
    }
    assert_eq!(live_unplug_op.snapshot().state, PowerState::Discharging);
}

const STANDBY_TEST_UNIX0: u64 = 1_798_165_876;

fn feed_const_bus(
    tr: &mut PowerTracker,
    t_start: u64,
    t_end: u64,
    step_ms: u64,
    v: f64,
    a: Option<f64>,
) {
    let mut t = t_start;
    while t < t_end {
        t += step_ms;
        tr.observe_with_bus(
            t,
            STANDBY_TEST_UNIX0 + t / 1000,
            v,
            true,
            a,
            a.map(|c| v * c),
        );
    }
}

fn build_settled_standby_float() -> PowerTracker {
    let mut tr = PowerTracker::new(None);
    tr.observe_with_bus(
        0,
        STANDBY_TEST_UNIX0,
        12.23,
        true,
        Some(0.46),
        Some(12.23 * 0.46),
    );
    feed_const_bus(&mut tr, 0, 360_000, 1_000, 12.23, Some(0.46));
    tr.set_low_power_standby(true, 360_050);
    feed_const_bus(&mut tr, 360_000, 620_000, 1_000, 12.26, Some(0.35));
    feed_const_bus(&mut tr, 620_000, 680_000, 50, 12.26, Some(0.35));
    assert_eq!(tr.snapshot().state, PowerState::Charging);
    assert_eq!(tr.snapshot().tether_state, TetherState::Connected);
    tr
}

fn assert_frame_plugged_locked(tr: &PowerTracker, evs: &[PowerEvent], t: u64, label: &str) {
    assert!(
        !evs.iter()
            .any(|e| e.kind == PowerEventKind::ChargerDetached),
        "{label}: unexpected ChargerDetached at t={t}ms"
    );
    assert!(
        tr.snapshot().state.is_on_charger(),
        "{label}: left charger state at t={t}ms"
    );
    assert_eq!(
        tr.snapshot().tether_state,
        TetherState::Connected,
        "{label}: tether unlocked at t={t}ms"
    );
    assert!(
        tr.motion_block_reason_at(t).is_some(),
        "{label}: motion allowed while on AC at t={t}ms"
    );
    assert!(
        tr.operator_disconnect_block_reason_at(t).is_some(),
        "{label}: operator Confirm Unplugged allowed at t={t}ms"
    );
}

#[test]
fn standby_low_current_float_unplug_allows_confirm_replug_and_auto_detach() {
    let unix0 = STANDBY_TEST_UNIX0;

    // 1. Positive case (operator confirmation while still Charging + immediate replug re-latch):
    //    Reproduces real hardware trace: active 12.23 V @ 0.46 A -> low-power standby
    //    12.26 V @ 0.35 A latching float Charging -> wake + unplug under 0.59 A FPV load at
    //    12.07 V (OCV 12.2175 V, -0.13 V OCV drop across wake).
    let mut op_tr = build_settled_standby_float();
    op_tr.set_low_power_standby(false, 680_050);
    feed_const_bus(&mut op_tr, 680_000, 684_000, 50, 12.07, Some(0.59));
    assert_eq!(op_tr.snapshot().state, PowerState::Charging);
    assert!(
        op_tr.operator_disconnect_block_reason_at(684_000).is_none(),
        "standby wake unplug must allow Confirm Unplugged: {:?}",
        op_tr.operator_disconnect_block_reason_at(684_000)
    );
    let ev = op_tr.set_tether_state(TetherState::Disconnected, "operator", 684_000, unix0 + 684);
    assert!(ev.is_some());
    assert_eq!(op_tr.snapshot().tether_state, TetherState::Disconnected);
    assert_eq!(op_tr.snapshot().state, PowerState::Unknown);
    assert!(op_tr.motion_block_reason_at(684_000).is_none());

    // Replugging right after operator clear (12.07 -> 12.20 V @ 0.59 A, +0.13 V OCV returning
    // to the departed 12.26 V @ 0.35 A standby plateau) must block motion on frame 1 and
    // re-latch Charging/Connected.
    for t_replug in (684_050u64..=691_000).step_by(50) {
        op_tr.observe_with_bus(
            t_replug,
            unix0 + t_replug / 1000,
            12.20,
            true,
            Some(0.59),
            Some(12.20 * 0.59),
        );
        assert!(
            op_tr.motion_block_reason_at(t_replug).is_some(),
            "replug after standby clear must block motion on frame 1 (t={t_replug}ms)"
        );
    }
    assert_eq!(op_tr.snapshot().state, PowerState::Charging);
    assert_eq!(op_tr.snapshot().tether_state, TetherState::Connected);

    // 2. Positive case (automatic DetachSlope without operator click, both Charging and Full):
    for (standby_end_ms, expect_full, label) in [
        (680_000u64, false, "standby_charging_auto_detach"),
        (980_000u64, true, "standby_full_auto_detach"),
    ] {
        let mut auto_tr = PowerTracker::new(None);
        auto_tr.observe_with_bus(0, unix0, 12.23, true, Some(0.46), Some(12.23 * 0.46));
        feed_const_bus(&mut auto_tr, 0, 360_000, 1_000, 12.23, Some(0.46));
        auto_tr.set_low_power_standby(true, 360_000);
        feed_const_bus(&mut auto_tr, 360_000, 620_000, 1_000, 12.26, Some(0.35));
        feed_const_bus(
            &mut auto_tr,
            620_000,
            standby_end_ms - 5_000,
            1_000,
            12.26,
            Some(0.35),
        );
        feed_const_bus(
            &mut auto_tr,
            standby_end_ms - 5_000,
            standby_end_ms,
            50,
            12.26,
            Some(0.35),
        );
        if expect_full {
            assert_eq!(auto_tr.snapshot().state, PowerState::Full, "{label}");
        } else {
            assert_eq!(auto_tr.snapshot().state, PowerState::Charging, "{label}");
        }
        auto_tr.set_low_power_standby(false, standby_end_ms + 50);
        let mut first_detach_ms: Option<u64> = None;
        for t in (standby_end_ms + 50..=standby_end_ms + 25_000).step_by(50) {
            let evs = auto_tr.observe_with_bus(
                t,
                unix0 + t / 1000,
                12.07,
                true,
                Some(0.59),
                Some(12.07 * 0.59),
            );
            if first_detach_ms.is_none()
                && evs
                    .iter()
                    .any(|e| e.kind == PowerEventKind::ChargerDetached)
            {
                first_detach_ms = Some(t - standby_end_ms);
            }
        }
        assert_eq!(auto_tr.snapshot().state, PowerState::Discharging, "{label}");
        assert!(
            first_detach_ms.is_some_and(|dt| dt <= 25_000),
            "{label}: expected ChargerDetached within 25 s, got {first_detach_ms:?}"
        );
    }

    // 3. Negative controls: settled standby float (12.26 V and 12.12 V @ 0.35 A), pure-IR
    //    wake to 0.59 A (ΔOCV = 0) must stay locked on every frame.
    for (active_v, float_v, sag_v, label) in [
        (12.23, 12.26, 12.20, "nominal_standby_float_still_plugged"),
        (12.09, 12.12, 12.06, "low_standby_float_still_plugged"),
    ] {
        let mut ctrl = PowerTracker::new(None);
        ctrl.observe_with_bus(0, unix0, active_v, true, Some(0.46), Some(active_v * 0.46));
        feed_const_bus(&mut ctrl, 0, 360_000, 1_000, active_v, Some(0.46));
        ctrl.set_low_power_standby(true, 360_000);
        feed_const_bus(&mut ctrl, 360_000, 620_000, 1_000, float_v, Some(0.35));
        assert_eq!(ctrl.snapshot().state, PowerState::Charging, "{label}");
        feed_const_bus(&mut ctrl, 620_000, 680_000, 50, float_v, Some(0.35));
        ctrl.set_low_power_standby(false, 680_050);
        for t in (680_050u64..=710_000).step_by(50) {
            let evs = ctrl.observe_with_bus(
                t,
                unix0 + t / 1000,
                sag_v,
                true,
                Some(0.59),
                Some(sag_v * 0.59),
            );
            assert_frame_plugged_locked(&ctrl, &evs, t, label);
        }
    }
    // 4. Active-current exact boundary: parameterized over BOTH Charging and Full;
    //    0.439 A stays locked on every frame, while exact 0.440 A and 0.441 A corroborate
    //    unplug cleanly (confirm within 4 s when Charging + auto-detach <= 25 s from both).
    for (standby_end_ms, expect_full, state_tag) in
        [(680_000u64, false, "charging"), (980_000u64, true, "full")]
    {
        for (active_i, expect_unlock, i_tag) in [
            (0.439, false, "0439a_blocked"),
            (0.440, true, "0440a_unlocks"),
            (0.441, true, "0441a_unlocks"),
        ] {
            let label = format!("boundary_{state_tag}_{i_tag}");
            let mut tr = PowerTracker::new(None);
            tr.observe_with_bus(0, unix0, 12.23, true, Some(0.46), Some(12.23 * 0.46));
            feed_const_bus(&mut tr, 0, 360_000, 1_000, 12.23, Some(0.46));
            tr.set_low_power_standby(true, 360_050);
            feed_const_bus(&mut tr, 360_000, 620_000, 1_000, 12.26, Some(0.35));
            feed_const_bus(
                &mut tr,
                620_000,
                standby_end_ms - 5_000,
                1_000,
                12.26,
                Some(0.35),
            );
            feed_const_bus(
                &mut tr,
                standby_end_ms - 5_000,
                standby_end_ms,
                50,
                12.26,
                Some(0.35),
            );
            assert_eq!(
                tr.snapshot().state,
                if expect_full {
                    PowerState::Full
                } else {
                    PowerState::Charging
                },
                "{label}"
            );
            let wake = standby_end_ms + 50;
            tr.set_low_power_standby(false, wake);
            if expect_unlock {
                feed_const_bus(
                    &mut tr,
                    standby_end_ms,
                    standby_end_ms + 4_000,
                    50,
                    12.11,
                    Some(active_i),
                );
                assert!(
                    tr.operator_disconnect_block_reason_at(standby_end_ms + 4_000)
                        .is_none(),
                    "{label}: expected Confirm Unplugged to succeed: {:?}",
                    tr.operator_disconnect_block_reason_at(standby_end_ms + 4_000)
                );
                feed_const_bus(
                    &mut tr,
                    standby_end_ms + 4_000,
                    standby_end_ms + 25_000,
                    50,
                    12.11,
                    Some(active_i),
                );
                assert_eq!(tr.snapshot().state, PowerState::Discharging, "{label}");
            } else {
                for t in (wake..=standby_end_ms + 25_000).step_by(50) {
                    let evs = tr.observe_with_bus(
                        t,
                        unix0 + t / 1000,
                        12.11,
                        true,
                        Some(active_i),
                        Some(12.11 * active_i),
                    );
                    assert_frame_plugged_locked(&tr, &evs, t, &label);
                }
            }
        }
    }
}

#[test]
fn standby_wake_rejects_cv_tapers_prewake_instability_and_pure_ir_holds() {
    let unix0 = STANDBY_TEST_UNIX0;

    // 1. Short 600 ms CV-to-float dwell at 0.35/0.43 A -> pure-IR wake (ΔOCV = 0):
    for (use_standby, base_i, wake_v, wake_i, label) in [
        (true, 0.35, 12.06, 0.59, "b1_short_cv_float_standby_035a"),
        (false, 0.35, 12.06, 0.59, "b1_short_cv_float_active_035a"),
        (false, 0.43, 12.06, 0.67, "b1_short_cv_float_active_043a"),
    ] {
        let mut tr = PowerTracker::new(None);
        if use_standby {
            tr.set_low_power_standby(true, 0);
        }
        tr.observe_with_bus(0, unix0, 12.42, true, Some(base_i), Some(12.42 * base_i));
        feed_const_bus(&mut tr, 0, 10_000, 50, 12.42, Some(base_i));
        assert_eq!(tr.snapshot().state, PowerState::Charging, "{label}");
        feed_const_bus(&mut tr, 10_000, 10_600, 50, 12.12, Some(base_i));
        if use_standby {
            tr.set_low_power_standby(false, 10_650);
        }
        for t in (10_650u64..=25_000).step_by(50) {
            let evs = tr.observe_with_bus(
                t,
                unix0 + t / 1000,
                wake_v,
                true,
                Some(wake_i),
                Some(wake_v * wake_i),
            );
            assert_frame_plugged_locked(&tr, &evs, t, label);
        }
    }

    // 2. Camera/standby wakes BEFORE CV-to-float taper:
    for (use_standby, label) in [
        (true, "camera_first_taper_standby"),
        (false, "camera_first_taper_active"),
    ] {
        let mut tr = PowerTracker::new(None);
        if use_standby {
            tr.set_low_power_standby(true, 0);
        }
        tr.observe_with_bus(0, unix0, 12.42, true, Some(0.35), Some(12.42 * 0.35));
        feed_const_bus(&mut tr, 0, 10_000, 50, 12.42, Some(0.35));
        if use_standby {
            tr.set_low_power_standby(false, 10_050);
        }
        feed_const_bus(&mut tr, 10_000, 15_000, 50, 12.36, Some(0.59));
        for t in (15_050u64..=30_000).step_by(50) {
            let evs = tr.observe_with_bus(
                t,
                unix0 + t / 1000,
                12.06,
                true,
                Some(0.59),
                Some(12.06 * 0.59),
            );
            assert_frame_plugged_locked(&tr, &evs, t, label);
        }
    }

    // 3. Waking midway through a 20 s CV-to-float taper (zero instantaneous OCV change):
    {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..=115_000).step_by(50) {
            let unloaded = if t < 10_000 {
                12.37
            } else {
                12.42 - 0.30 * (t.saturating_sub(70_000) as f64 / 20_000.0).min(1.0)
            };
            let (sag, amps) = if t < 82_000 { (0.0, 0.35) } else { (6.0, 0.59) };
            let v = ((unloaded * 100.0).round() - sag) / 100.0;
            tr.set_low_power_standby((10_000..82_000).contains(&t), t);
            let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(amps), Some(v * amps));
            if t >= 82_000 {
                assert_frame_plugged_locked(&tr, &evs, t, "wake_mid_cv_taper");
            }
        }
    }

    // 4. Isolated pre-wake capture guards (each trace jumps straight to 12.06 @ 0.59 on wake
    //    so ONLY the targeted capture guard blocks qualification):
    //    (a) Tail span guard (> 15 mV drop in last 1 s, within 20 mV 10 s history & flat slope)
    {
        let mut tr = build_settled_standby_float();
        feed_const_bus(&mut tr, 680_000, 681_000, 50, 12.242, Some(0.35));
        tr.set_low_power_standby(false, 681_050);
        assert!(
            tr.standby_wake.is_none(),
            "18 mV tail drop must reject Pending capture"
        );
        for t in (681_050u64..=705_000).step_by(50) {
            let evs = tr.observe_with_bus(
                t,
                unix0 + t / 1000,
                12.06,
                true,
                Some(0.59),
                Some(12.06 * 0.59),
            );
            assert_frame_plugged_locked(&tr, &evs, t, "prewake_tail_span_guard");
        }
    }
    //    (b) 10 s history span guard (30 mV bump at -8..-5 s, last 5 s rock flat, slope 0)
    {
        let mut tr = build_settled_standby_float();
        feed_const_bus(&mut tr, 680_000, 683_000, 50, 12.29, Some(0.35));
        feed_const_bus(&mut tr, 683_000, 688_000, 50, 12.26, Some(0.35));
        tr.set_low_power_standby(false, 688_050);
        assert!(
            tr.standby_wake.is_none(),
            "30 mV excursion inside 10 s pre-wake window must reject Pending capture"
        );
        for t in (688_050u64..=712_000).step_by(50) {
            let evs = tr.observe_with_bus(
                t,
                unix0 + t / 1000,
                12.06,
                true,
                Some(0.59),
                Some(12.06 * 0.59),
            );
            assert_frame_plugged_locked(&tr, &evs, t, "prewake_10s_history_span_guard");
        }
    }
    //    (c) Pre-wake slope guard (slow 50 s drift 12.30 -> 12.26, then 11 s flat at 12.26 so
    //        tail span == 0 and 10 s history span == 0, while 60 s dv/dt < -0.02 V/min)
    {
        let mut tr = build_settled_standby_float();
        feed_const_bus(&mut tr, 680_000, 740_000, 1_000, 12.30, Some(0.35));
        for t in (740_050u64..=790_000).step_by(50) {
            let frac = (t - 740_000) as f64 / 50_000.0;
            let v = 12.30 - 0.04 * frac;
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.35), Some(v * 0.35));
        }
        feed_const_bus(&mut tr, 790_000, 801_000, 50, 12.26, Some(0.35));
        tr.set_low_power_standby(false, 801_050);
        assert!(
            tr.standby_wake.is_none(),
            "pre-wake negative 60 s slope must reject Pending capture"
        );
        for t in (801_050u64..=825_000).step_by(50) {
            let evs = tr.observe_with_bus(
                t,
                unix0 + t / 1000,
                12.06,
                true,
                Some(0.59),
                Some(12.06 * 0.59),
            );
            assert_frame_plugged_locked(&tr, &evs, t, "prewake_slope_guard");
        }
    }
    //    (d) Pre-wake 500 ms step-down (12.13 @ 0.35 before wake -> pure-IR 12.07 @ 0.59)
    {
        let mut tr = build_settled_standby_float();
        feed_const_bus(&mut tr, 680_000, 680_500, 50, 12.13, Some(0.35));
        tr.set_low_power_standby(false, 680_550);
        assert!(tr.standby_wake.is_none());
        for t in (680_550u64..=705_000).step_by(50) {
            let evs = tr.observe_with_bus(
                t,
                unix0 + t / 1000,
                12.07,
                true,
                Some(0.59),
                Some(12.07 * 0.59),
            );
            assert_frame_plugged_locked(&tr, &evs, t, "prewake_500ms_stepdown");
        }
    }

    // 5. Partial wake load (< 0.44 A) stepping below 12.12 V before FPV load arrives:
    //    12.26 @ 0.35 -> partial wake -> float step-down at same partial current
    //    (including 600 ms dwells shorter than `FLOAT_FLAT_MIN_MS` and dips below 12.12 V)
    //    -> pure-IR FPV load (ΔOCV=0).
    for (part_i, p1_ms, p1_v, p2_ms, p2_v, final_v, label) in [
        (
            0.43,
            1_000u64,
            12.24,
            2_000u64,
            12.11,
            12.07,
            "partial_wake_043a_below_1212",
        ),
        (
            0.43,
            1_000,
            12.24,
            2_000,
            12.12,
            12.08,
            "partial_wake_043a_at_1212",
        ),
        (
            0.39,
            1_000,
            12.25,
            2_000,
            12.11,
            12.06,
            "partial_wake_039a_below_1212",
        ),
        (
            0.43,
            0,
            12.11,
            600,
            12.11,
            12.07,
            "partial_wake_043a_600ms_below_1212",
        ),
        (
            0.35,
            0,
            12.13,
            600,
            12.13,
            12.07,
            "preload_float_stepdown_035a_600ms",
        ),
    ] {
        let mut tr = build_settled_standby_float();
        let wake = 680_050u64;
        tr.set_low_power_standby(false, wake);
        assert!(tr.standby_wake.is_some(), "{label} must capture Pending");
        for t in (wake..=705_000).step_by(50) {
            let elapsed = t - wake;
            let (v, a) = if elapsed < p1_ms {
                (p1_v, part_i)
            } else if elapsed < p2_ms {
                (p2_v, part_i)
            } else {
                (final_v, 0.59)
            };
            let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
            assert_frame_plugged_locked(&tr, &evs, t, label);
        }
    }

    // 6. Pure-IR wake invalidation boundary checks: timer starts on the first
    //    instantaneous active-current frame (>= 0.44 A), including currents right at or just
    //    above 0.44 A, oscillating 0.43/0.45 A, 400/450/500 ms holds, and 30 s Case B taper.
    for (hold_ms, hold_v, hold_i, drop_v, drop_i, label) in [
        (400u64, 12.20, 0.59, 12.06, 0.59, "pure_ir_cam_400ms"),
        (450, 12.20, 0.59, 12.06, 0.59, "pure_ir_cam_450ms"),
        (500, 12.20, 0.59, 12.06, 0.59, "pure_ir_cam_500ms"),
        (550, 12.23, 0.47, 12.10, 0.47, "pure_ir_usb_047a_550ms"),
        (600, 12.23, 0.45, 12.10, 0.45, "pure_ir_active_045a_600ms"),
        (
            2_500,
            12.24,
            0.44,
            12.10,
            0.46,
            "pure_ir_exact_threshold_044a",
        ),
    ] {
        let mut tr = build_settled_standby_float();
        let wake = 680_050u64;
        tr.set_low_power_standby(false, wake);
        assert!(tr.standby_wake.is_some(), "{label} must capture Pending");
        for t in (wake..=705_000).step_by(50) {
            let (v, a) = if t - wake < hold_ms {
                (hold_v, hold_i)
            } else {
                (drop_v, drop_i)
            };
            let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
            assert_frame_plugged_locked(&tr, &evs, t, label);
        }
    }
    //    Oscillating 0.43/0.45 A pure-IR hold (both 400 ms and sub-400 ms 250 ms periods)
    //    must not reset the sticky timer:
    for (period_ms, low_phase_ms, label) in [
        (400u64, 0u64, "pure_ir_oscillating_400ms"),
        (250, 200, "pure_ir_oscillating_250ms_short_low"),
    ] {
        let mut tr = build_settled_standby_float();
        let wake = 680_050u64;
        tr.set_low_power_standby(false, wake);
        assert!(tr.standby_wake.is_some());
        for t in (wake..=705_000).step_by(50) {
            let elapsed = t - wake;
            let (v, a) = if elapsed < 2_000 && elapsed % period_ms == low_phase_ms {
                (12.24, 0.43)
            } else if elapsed < 2_000 {
                (12.23, 0.45)
            } else {
                (12.10, 0.45)
            };
            let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
            assert_frame_plugged_locked(&tr, &evs, t, label);
        }
    }
    // 7. Two-step intermediate compensated drops below 12.12 V: an initial active drop
    //    that fails the full 80 mV / active-floor threshold (e.g. 50 mV at 12.11 @ 0.59 A, or
    //    60 mV at 12.11 @ 0.71 A) must start the sticky timer immediately instead of waiting
    //    2 s to combine with a later unrelated charger step.
    for (standby_v, is_fan, label) in [
        (12.22, false, "two_step_intermediate_camera_drop"),
        (12.26, true, "two_step_intermediate_fan_taper"),
    ] {
        let mut tr = PowerTracker::new(None);
        let wake = 680_050u64;
        for t in (0u64..=705_000).step_by(50) {
            let elapsed = t.saturating_sub(wake);
            let (v, a) = if t <= 360_000 {
                (standby_v - 0.03, 0.46)
            } else if t < wake {
                (standby_v, 0.35)
            } else if !is_fan {
                if elapsed < 2_000 {
                    (12.11, 0.59)
                } else {
                    (12.07, 0.59)
                }
            } else if elapsed < 2_000 {
                (12.11, 0.71)
            } else if elapsed < 3_000 {
                (
                    (1211.0 - ((elapsed - 2_000) as f64 * 0.007).round()) / 100.0,
                    0.71,
                )
            } else {
                (12.04, 0.71)
            };
            tr.set_low_power_standby((360_050..wake).contains(&t), t);
            let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
            if t >= wake {
                assert_frame_plugged_locked(&tr, &evs, t, label);
            }
        }
    }
    //    Case B: clean wake -> 30 s pure-IR hold -> 5 s taper to 12.06 @ 0.59:
    {
        let mut tr = build_settled_standby_float();
        tr.set_low_power_standby(false, 680_050);
        assert!(tr.standby_wake.is_some());
        for t in (680_050u64..=745_000).step_by(50) {
            let v = if t <= 710_000 {
                12.20
            } else {
                ((12.20 - 0.14 * ((t - 710_050) as f64 / 5_000.0).min(1.0)) * 100.0).round() / 100.0
            };
            let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.59), Some(v * 0.59));
            assert_frame_plugged_locked(&tr, &evs, t, "case_b_clean_wake_delayed_taper");
        }
    }
}

#[test]
fn standby_wake_enforces_expiry_rebound_gap_staleness_and_reentry_invalidation() {
    let unix0 = STANDBY_TEST_UNIX0;

    // 1. Pending qualification expiry (no load for 6 s > STANDBY_WAKE_QUALIFY_MS -> 12.06):
    {
        let mut tr = build_settled_standby_float();
        tr.set_low_power_standby(false, 680_050);
        assert!(tr.standby_wake.is_some());
        for t in (680_050u64..=710_000).step_by(50) {
            let (v, a) = if t < 686_050 {
                (12.26, 0.35)
            } else {
                (12.06, 0.59)
            };
            let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
            assert_frame_plugged_locked(&tr, &evs, t, "pending_qualify_expiry");
        }
    }

    // 2. Pending overflow invalidation:
    {
        let mut tr = build_settled_standby_float();
        tr.set_low_power_standby(false, 680_050);
        assert!(tr.standby_wake.is_some());
        for t in (680_050u64..681_550).step_by(50) {
            let evs = tr.observe_with_bus(t, unix0 + t / 1000, 12.06, true, None, None);
            assert_frame_plugged_locked(&tr, &evs, t, "pending_overflow_invalidation");
        }
        for t in (681_550u64..=710_000).step_by(50) {
            let evs = tr.observe_with_bus(
                t,
                unix0 + t / 1000,
                12.06,
                true,
                Some(0.59),
                Some(12.06 * 0.59),
            );
            assert_frame_plugged_locked(&tr, &evs, t, "pending_overflow_invalidation");
        }
    }

    // 3. Corroborated rebound invalidation (both rebound to 12.20 >= 12.12 V and a +100 mV
    //    low-plateau rebound 11.97 -> 12.07 V @ 0.59 A staying below 12.12 V):
    {
        let mut tr = build_settled_standby_float();
        tr.set_low_power_standby(false, 680_050);
        feed_const_bus(&mut tr, 680_000, 681_000, 50, 12.07, Some(0.59));
        assert!(matches!(
            tr.standby_wake,
            Some(StandbyWakeState::Corroborated { .. })
        ));
        feed_const_bus(&mut tr, 681_000, 682_000, 50, 12.20, Some(0.59));
        assert!(tr.standby_wake.is_none());
        for t in (682_050u64..=705_000).step_by(50) {
            let evs = tr.observe_with_bus(
                t,
                unix0 + t / 1000,
                12.06,
                true,
                Some(0.59),
                Some(12.06 * 0.59),
            );
            assert_frame_plugged_locked(&tr, &evs, t, "corroborated_rebound_invalidation");
        }
    }
    {
        let mut tr = build_settled_standby_float();
        let wake = 680_050u64;
        tr.set_low_power_standby(false, wake);
        feed_const_bus(&mut tr, 680_000, wake + 2_500, 50, 11.97, Some(0.59));
        assert!(matches!(
            tr.standby_wake,
            Some(StandbyWakeState::Corroborated { .. })
        ));
        for t in (wake + 2_500..=705_000).step_by(50) {
            let evs = tr.observe_with_bus(
                t,
                unix0 + t / 1000,
                12.07,
                true,
                Some(0.59),
                Some(12.07 * 0.59),
            );
            assert!(
                tr.standby_wake.is_none(),
                "low-plateau +100 mV rebound must invalidate Corroborated on frame 1 (t={t}ms)"
            );
            assert_frame_plugged_locked(&tr, &evs, t, "corroborated_low_plateau_rebound");
        }
    }

    // 3b. Short instantaneous low-plateau rebounds (150 ms 11.97->12.07, 200 ms
    //     11.99->12.07), pre-promotion Pending rebounds (800 ms 12.01->12.11 @ 0.440 A,
    //     500 ms @ 0.441 A, from both Charging and Full), and raw-only 12.12 V rebound (
    //     only +12.5 mV compensated rebound, independently exercising `ref_rebounded`):
    for (v1, v2, cur, hold_ms, expect_full, raw_1212_pulse, label) in [
        (
            11.97,
            12.07,
            0.59,
            150u64,
            false,
            false,
            "b2_short_150ms_rebound_charging",
        ),
        (
            11.97,
            12.07,
            0.59,
            150,
            true,
            false,
            "b2_short_150ms_rebound_full",
        ),
        (
            11.99,
            12.07,
            0.59,
            200,
            false,
            false,
            "b2_medium_200ms_rebound",
        ),
        (
            12.01,
            12.11,
            0.440,
            800,
            false,
            false,
            "b3_pending_0440a_rebound_charging",
        ),
        (
            12.01,
            12.11,
            0.440,
            800,
            true,
            false,
            "b3_pending_0440a_rebound_full",
        ),
        (
            12.01,
            12.11,
            0.441,
            500,
            false,
            false,
            "b3_pending_0441a_rebound",
        ),
        (
            12.07,
            12.07,
            0.59,
            1_000,
            false,
            true,
            "s1_raw_only_1212_rebound",
        ),
    ] {
        let mut tr = PowerTracker::new(None);
        let standby_end_ms = if expect_full { 980_000u64 } else { 680_000u64 };
        let wake = standby_end_ms + 50;
        tr.observe_with_bus(0, unix0, 12.23, true, Some(0.46), Some(12.23 * 0.46));
        feed_const_bus(&mut tr, 0, 360_000, 1_000, 12.23, Some(0.46));
        tr.set_low_power_standby(true, 360_050);
        feed_const_bus(&mut tr, 360_000, 620_000, 1_000, 12.26, Some(0.35));
        feed_const_bus(
            &mut tr,
            620_000,
            standby_end_ms - 5_000,
            1_000,
            12.26,
            Some(0.35),
        );
        feed_const_bus(
            &mut tr,
            standby_end_ms - 5_000,
            standby_end_ms,
            50,
            12.26,
            Some(0.35),
        );
        assert_eq!(
            tr.snapshot().state,
            if expect_full {
                PowerState::Full
            } else {
                PowerState::Charging
            },
            "{label}"
        );
        tr.set_low_power_standby(false, wake);
        for t in (wake..=wake + 25_000).step_by(50) {
            let elapsed = t - wake;
            let (v, a) = if elapsed < hold_ms {
                (v1, cur)
            } else if raw_1212_pulse && elapsed < hold_ms + 150 {
                (12.12, 0.44)
            } else {
                (v2, cur)
            };
            let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
            if elapsed >= hold_ms {
                assert!(
                    tr.standby_wake.is_none(),
                    "{label}: rebound must invalidate standby_wake (t={t}ms)"
                );
                assert_frame_plugged_locked(&tr, &evs, t, label);
            }
        }
    }

    // 3c. Pending raw float return before promotion: 800 ms @ 12.09/0.44 A -> 150 ms or
    //     350 ms pulse to 12.12/0.44 A (only +30 mV OCV rebound, crossing FLOAT_CHARGE_MIN_V)
    //     -> 12.07/0.64 A (ΔOCV=0) must invalidate Pending on frame 1 of 12.12 V.
    for (hold_ms, pulse_ms, expect_full, label) in [
        (
            800u64,
            150u64,
            false,
            "b3_pending_1212_pulse_150ms_charging",
        ),
        (800, 150, true, "b3_pending_1212_pulse_150ms_full"),
        (800, 350, false, "b3_pending_1212_pulse_350ms_charging"),
        (1_000, 150, false, "b3_corroborated_1212_pulse_control"),
    ] {
        let mut tr = PowerTracker::new(None);
        let standby_end_ms = if expect_full { 980_000u64 } else { 680_000u64 };
        let wake = standby_end_ms + 50;
        tr.observe_with_bus(0, unix0, 12.23, true, Some(0.46), Some(12.23 * 0.46));
        feed_const_bus(&mut tr, 0, 360_000, 1_000, 12.23, Some(0.46));
        tr.set_low_power_standby(true, 360_050);
        feed_const_bus(&mut tr, 360_000, 620_000, 1_000, 12.26, Some(0.35));
        feed_const_bus(
            &mut tr,
            620_000,
            standby_end_ms - 5_000,
            1_000,
            12.26,
            Some(0.35),
        );
        feed_const_bus(
            &mut tr,
            standby_end_ms - 5_000,
            standby_end_ms,
            50,
            12.26,
            Some(0.35),
        );
        tr.set_low_power_standby(false, wake);
        for t in (wake..=wake + 25_000).step_by(50) {
            let elapsed = t - wake;
            let (v, a) = if elapsed < hold_ms {
                (12.09, 0.44)
            } else if elapsed < hold_ms + pulse_ms {
                (12.12, 0.44)
            } else {
                (12.07, 0.64)
            };
            let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
            if elapsed >= hold_ms {
                assert!(
                    tr.standby_wake.is_none(),
                    "{label}: 12.12 V return must invalidate standby_wake (t={t}ms)"
                );
            }
            assert_frame_plugged_locked(&tr, &evs, t, label);
        }
    }

    // 4. Corroborated 60 s grace expiry (1 s @ 12.07 -> 60 s @ 12.10, +30 mV < 40 mV so it
    //    stays Corroborated through 60_000 ms and expires strictly at 60_050 ms):
    {
        let mut tr = build_settled_standby_float();
        let wake = 680_050u64;
        tr.set_low_power_standby(false, wake);
        // Pending on frame 0 must never be eligible for wake relaxation.
        tr.observe_with_bus(
            wake,
            unix0 + wake / 1000,
            12.07,
            true,
            Some(0.59),
            Some(12.07 * 0.59),
        );
        assert!(matches!(
            tr.standby_wake,
            Some(StandbyWakeState::Pending { .. })
        ));
        assert!(
            tr.standby_wake_relaxation_ref(wake, tr.idle_ema_v, tr.idle_ocv_v, None)
                .is_none()
        );
        feed_const_bus(&mut tr, wake, wake + 1_000, 50, 12.07, Some(0.59));
        assert!(matches!(
            tr.standby_wake,
            Some(StandbyWakeState::Corroborated { .. })
        ));
        feed_const_bus(&mut tr, wake + 1_000, wake + 60_000, 50, 12.10, Some(0.59));
        assert!(
            matches!(tr.standby_wake, Some(StandbyWakeState::Corroborated { .. })),
            "Corroborated must still be alive at exact STANDBY_WAKE_GRACE_MS (60_000 ms)"
        );
        tr.observe_with_bus(
            wake + 60_050,
            unix0 + (wake + 60_050) / 1000,
            12.10,
            true,
            Some(0.59),
            Some(12.10 * 0.59),
        );
        assert!(
            tr.standby_wake.is_none(),
            "Corroborated must expire at 60_050 ms"
        );
        for t in (wake + 60_100..=wake + 85_000).step_by(50) {
            let evs = tr.observe_with_bus(
                t,
                unix0 + t / 1000,
                12.06,
                true,
                Some(0.59),
                Some(12.06 * 0.59),
            );
            assert_frame_plugged_locked(&tr, &evs, t, "corroborated_grace_expiry");
        }
    }

    // 4b. Direct boundary checks for filtered-vs-instantaneous low tracking & Pending low
    //     retention/carry across promotion:
    //     (a) Filtered low rebound after 1 s overflow dip to 11.91 V (min_inst unchanged):
    {
        let mut tr = build_settled_standby_float();
        let wake = 680_050u64;
        tr.set_low_power_standby(false, wake);
        for dt in (0u64..=4_000).step_by(50) {
            let t = wake + dt;
            let (v, a) = if (1_000..2_000).contains(&dt) {
                (11.91, None)
            } else {
                (12.07, Some(0.59))
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
        }
        assert!(tr.standby_wake.is_none());
    }
    //     (b) Instantaneous low update after promotion (1 frame at 11.99 V -> 12.07 V):
    {
        let mut tr = build_settled_standby_float();
        let wake = 680_050u64;
        tr.set_low_power_standby(false, wake);
        for dt in (0u64..=4_000).step_by(50) {
            let t = wake + dt;
            let v = if dt == 1_000 { 11.99 } else { 12.07 };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.59), Some(v * 0.59));
        }
        assert!(tr.standby_wake.is_none());
        assert!(
            tr.operator_disconnect_block_reason_at(wake + 4_000)
                .is_some()
        );
    }
    //     (c) Second qualifying low while Pending (12.11 -> 12.01 -> 12.11 @ 0.44 A):
    {
        let mut tr = build_settled_standby_float();
        let wake = 680_050u64;
        tr.set_low_power_standby(false, wake);
        for dt in (0u64..=4_000).step_by(50) {
            let t = wake + dt;
            let v = if (200..600).contains(&dt) {
                12.01
            } else {
                12.11
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.44), Some(v * 0.44));
        }
        assert!(tr.standby_wake.is_none());
        assert!(
            tr.operator_disconnect_block_reason_at(wake + 4_000)
                .is_some()
        );
    }
    //     (d) Carry Pending low across promotion (12.04/0.44 -> 12.04/0.59 -> 12.07/0.59):
    {
        let mut tr = build_settled_standby_float();
        let wake = 680_050u64;
        tr.set_low_power_standby(false, wake);
        for dt in (0u64..=4_000).step_by(50) {
            let t = wake + dt;
            let (v, a) = if dt < 50 {
                (12.04, 0.44)
            } else if dt < 200 {
                (12.04, 0.59)
            } else {
                (12.07, 0.59)
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
        }
        assert!(tr.standby_wake.is_none());
        assert!(
            tr.operator_disconnect_block_reason_at(wake + 4_000)
                .is_some()
        );
    }

    // 5. Corroborated telemetry-gap invalidation (1 s @ 12.07 -> 3 s outage -> valid 12.06):
    {
        let mut tr = build_settled_standby_float();
        tr.set_low_power_standby(false, 680_050);
        feed_const_bus(&mut tr, 680_000, 681_000, 50, 12.07, Some(0.59));
        assert!(matches!(
            tr.standby_wake,
            Some(StandbyWakeState::Corroborated { .. })
        ));
        for t in (684_050u64..=710_000).step_by(50) {
            let evs = tr.observe_with_bus(
                t,
                unix0 + t / 1000,
                12.06,
                true,
                Some(0.59),
                Some(12.06 * 0.59),
            );
            assert_frame_plugged_locked(&tr, &evs, t, "corroborated_telemetry_gap_invalidation");
        }
    }

    // 6. Corroborated current-staleness invalidation (1 s @ 12.07 -> 2.5 s missing current at
    //    20 Hz without a telemetry gap -> valid 12.06):
    {
        let mut tr = build_settled_standby_float();
        tr.set_low_power_standby(false, 680_050);
        feed_const_bus(&mut tr, 680_000, 681_000, 50, 12.07, Some(0.59));
        assert!(matches!(
            tr.standby_wake,
            Some(StandbyWakeState::Corroborated { .. })
        ));
        for t in (681_050u64..683_550).step_by(50) {
            let evs = tr.observe_with_bus(t, unix0 + t / 1000, 12.07, true, None, None);
            assert_frame_plugged_locked(&tr, &evs, t, "corroborated_current_stale");
        }
        assert!(tr.standby_wake.is_none());
        for t in (683_550u64..=710_000).step_by(50) {
            let evs = tr.observe_with_bus(
                t,
                unix0 + t / 1000,
                12.06,
                true,
                Some(0.59),
                Some(12.06 * 0.59),
            );
            assert_frame_plugged_locked(&tr, &evs, t, "corroborated_current_stale");
        }
    }

    // 7. Corroborated standby re-entry invalidation (1 s @ 12.07 -> re-enter standby -> wake):
    {
        let mut tr = build_settled_standby_float();
        tr.set_low_power_standby(false, 680_050);
        feed_const_bus(&mut tr, 680_000, 681_000, 50, 12.07, Some(0.59));
        assert!(matches!(
            tr.standby_wake,
            Some(StandbyWakeState::Corroborated { .. })
        ));
        tr.set_low_power_standby(true, 681_050);
        feed_const_bus(&mut tr, 681_000, 681_250, 50, 12.07, Some(0.59));
        tr.set_low_power_standby(false, 681_300);
        assert!(tr.standby_wake.is_none());
        for t in (681_300u64..=710_000).step_by(50) {
            let evs = tr.observe_with_bus(
                t,
                unix0 + t / 1000,
                12.06,
                true,
                Some(0.59),
                Some(12.06 * 0.59),
            );
            assert_frame_plugged_locked(&tr, &evs, t, "corroborated_standby_reentry");
        }
    }
}

#[test]
fn overflowed_float_plateau_guards_cached_current_and_recovers_after_settled_window() {
    let unix0 = STANDBY_TEST_UNIX0;

    // 1. Overflowed float plateau never reuses cached high current to manufacture fake OCV
    //    decline (includes 0.71 A boot control where strict_float_min_ocv alone would allow
    //    12.03 @ 0.71 A, directly proving the zero-current lower-bound guard):
    for (use_standby, boot_i, ovf, label) in [
        (true, 0.35, true, "overflow_float_standby"),
        (false, 0.35, true, "overflow_float_active"),
        (true, 0.35, false, "valid_float_standby"),
        (false, 0.35, false, "valid_float_active"),
        (false, 0.71, true, "cached_current_overflow_guard"),
    ] {
        let mut tr = PowerTracker::new(None);
        if use_standby {
            tr.set_low_power_standby(true, 0);
        }
        tr.observe_with_bus(0, unix0, 12.42, true, Some(boot_i), Some(12.42 * boot_i));
        feed_const_bus(&mut tr, 0, 10_000, 50, 12.42, Some(boot_i));
        feed_const_bus(&mut tr, 10_000, 15_000, 50, 12.33, Some(0.71));
        let float_i = (!ovf).then_some(0.35);
        feed_const_bus(&mut tr, 15_000, 20_000, 50, 12.12, float_i);
        if use_standby {
            tr.set_low_power_standby(false, 20_050);
        }
        for t in (20_050u64..=35_000).step_by(50) {
            let evs = tr.observe_with_bus(
                t,
                unix0 + t / 1000,
                12.03,
                true,
                Some(0.71),
                Some(12.03 * 0.71),
            );
            assert_frame_plugged_locked(&tr, &evs, t, label);
        }
    }

    // 2. Fast-path validity upgrade guard: a brief 200 ms valid-current burst after a 5 s
    //    overflow must NOT upgrade `latest_float_plateau` to loosen detach/confirm:
    {
        let mut tr = PowerTracker::new(None);
        tr.observe_with_bus(0, unix0, 12.42, true, Some(0.71), Some(12.42 * 0.71));
        feed_const_bus(&mut tr, 0, 10_000, 50, 12.42, Some(0.71));
        feed_const_bus(&mut tr, 10_000, 15_000, 50, 12.12, None);
        feed_const_bus(&mut tr, 15_000, 15_200, 50, 12.12, Some(0.71));
        for t in (15_250u64..=30_000).step_by(50) {
            let evs = tr.observe_with_bus(
                t,
                unix0 + t / 1000,
                12.03,
                true,
                Some(0.71),
                Some(12.03 * 0.71),
            );
            assert_frame_plugged_locked(&tr, &evs, t, "fast_path_no_float_upgrade");
        }
    }

    // 3. Positive controls: genuine mild unplug (12.15 -> 12.02 @ 0.35 A) after
    //    overflow at the same voltage, 10 mV below (12.14), or 20 mV below (12.13) followed
    //    by settled valid current must allow Confirm Unplugged within 4 s and auto-detach.
    for (ovf_v, ovf_end_ms, label) in [
        (12.15, 11_000u64, "mild_unplug_same_v_recovery"),
        (12.14, 15_000, "mild_unplug_10mv_upward_recovery"),
        (12.13, 15_000, "mild_unplug_20mv_upward_recovery"),
    ] {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..70_000).step_by(50) {
            let (v, a) = if t < 10_000 {
                (12.42, Some(0.35))
            } else if t < ovf_end_ms {
                (ovf_v, None)
            } else {
                (12.15, Some(0.35))
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
        }
        if ovf_v == 12.13 {
            // Direct assertion on conservative monotonic clamp (detach) vs actual settled OCV
            // (rapid-replug): 12.13 + 0.35*0.25 = 12.2175 vs 12.15 + 0.35*0.25 = 12.2375.
            let det = tr.latest_float_plateau.expect("float plateau recovered");
            let ret = tr
                .latest_charging_plateau
                .expect("charging plateau recovered");
            assert!(det.has_bus_current && ret.has_bus_current);
            assert!((det.ocv_v - 12.2175).abs() < V_EPS, "{det:?}");
            assert!((ret.ocv_v - 12.2375).abs() < V_EPS, "{ret:?}");
        }
        feed_const_bus(&mut tr, 70_000, 74_000, 50, 12.02, Some(0.35));
        assert!(
            tr.operator_disconnect_block_reason_at(74_000).is_none(),
            "{label}: expected Confirm Unplugged to succeed: {:?}",
            tr.operator_disconnect_block_reason_at(74_000)
        );
        feed_const_bus(&mut tr, 74_000, 95_000, 50, 12.02, Some(0.35));
        assert_eq!(tr.snapshot().state, PowerState::Discharging, "{label}");
    }

    // 4. Positive control: booting at 12.35 V / 0.65 A with valid current from frame 0
    //    must upgrade the initial plateau once 3 synchronized 1 Hz samples settle, allowing
    //    prompt unplug detection at 12.11 @ 0.65 A.
    {
        let mut tr = PowerTracker::new(None);
        tr.observe_with_bus(0, unix0, 12.35, true, Some(0.65), Some(12.35 * 0.65));
        feed_const_bus(&mut tr, 0, 70_000, 50, 12.35, Some(0.65));
        feed_const_bus(&mut tr, 70_000, 75_000, 50, 12.11, Some(0.65));
        assert_eq!(tr.snapshot().state, PowerState::Discharging);
    }
}

#[test]
fn recovered_overflow_preserves_frame_one_rapid_replug_protection() {
    let unix0 = STANDBY_TEST_UNIX0;

    enum OvfPattern {
        None,
        LongRecovery,
        Short2s,
        Short250ms,
        ZeroRecovery,
        DownwardVoltageStep,
        DownwardCurrentStep,
        SecondOverflowAfterRecovery,
        PeriodicOverflowAfterValid,
        LongOvfShort2s,
        SparseEvery3s,
    }

    for (pattern, use_standby, base_i, slope_unplug, replug_v, label) in [
        (
            OvfPattern::LongRecovery,
            true,
            0.35,
            false,
            12.08,
            "replug_59s_recovery_standby",
        ),
        (
            OvfPattern::LongRecovery,
            false,
            0.35,
            false,
            12.08,
            "replug_59s_recovery_active",
        ),
        (
            OvfPattern::LongRecovery,
            true,
            0.31,
            false,
            12.09,
            "replug_59s_recovery_equal_ocv",
        ),
        (
            OvfPattern::None,
            true,
            0.35,
            false,
            12.08,
            "replug_no_overflow_control",
        ),
        (
            OvfPattern::Short2s,
            true,
            0.35,
            false,
            12.08,
            "replug_short_2s_flat_standby",
        ),
        (
            OvfPattern::Short2s,
            true,
            0.31,
            false,
            12.09,
            "replug_short_2s_flat_exact_ocv",
        ),
        (
            OvfPattern::Short2s,
            false,
            0.35,
            true,
            12.08,
            "replug_short_2s_ramp_active",
        ),
        (
            OvfPattern::Short2s,
            true,
            0.31,
            true,
            12.09,
            "replug_short_2s_ramp_exact_ocv",
        ),
        (
            OvfPattern::Short250ms,
            true,
            0.31,
            false,
            12.09,
            "replug_short_250ms_unresolved_recovery",
        ),
        (
            OvfPattern::ZeroRecovery,
            true,
            0.31,
            false,
            12.09,
            "replug_zero_recovery_overflow",
        ),
        (
            OvfPattern::DownwardVoltageStep,
            true,
            0.35,
            false,
            12.09,
            "replug_post_recovery_downward_voltage_step",
        ),
        (
            OvfPattern::DownwardCurrentStep,
            true,
            0.31,
            false,
            12.09,
            "replug_post_recovery_downward_current_step_standby",
        ),
        (
            OvfPattern::DownwardCurrentStep,
            false,
            0.31,
            false,
            12.09,
            "replug_post_recovery_downward_current_step_active",
        ),
        (
            OvfPattern::DownwardCurrentStep,
            true,
            0.31,
            true,
            12.09,
            "replug_post_recovery_downward_current_step_slope",
        ),
        (
            OvfPattern::SecondOverflowAfterRecovery,
            true,
            0.31,
            false,
            12.09,
            "replug_second_overflow_auto_standby",
        ),
        (
            OvfPattern::SecondOverflowAfterRecovery,
            true,
            0.31,
            true,
            12.09,
            "replug_second_overflow_manual_slope",
        ),
        (
            OvfPattern::SecondOverflowAfterRecovery,
            false,
            0.31,
            false,
            12.09,
            "replug_second_overflow_no_standby",
        ),
        (
            OvfPattern::PeriodicOverflowAfterValid,
            true,
            0.31,
            false,
            12.09,
            "replug_periodic_overflow_after_valid_float",
        ),
        (
            OvfPattern::LongOvfShort2s,
            true,
            0.35,
            true,
            12.08,
            "replug_58s_ovf_2s_recovery",
        ),
        (
            OvfPattern::SparseEvery3s,
            false,
            0.35,
            true,
            12.08,
            "replug_sparse_periodic_ovf",
        ),
    ] {
        let mut tr = PowerTracker::new(None);
        let loaded_i = base_i + 0.24;
        let low_v = if (base_i - 0.35f64).abs() < 1e-6 && slope_unplug {
            11.90
        } else {
            11.91
        };
        for t in (0u64..70_000).step_by(50) {
            let (v, a) = match pattern {
                OvfPattern::None => (if t < 10_000 { 12.42 } else { 12.15 }, Some(base_i)),
                OvfPattern::LongRecovery => (
                    if t < 10_000 { 12.42 } else { 12.15 },
                    (!(10_000..11_000).contains(&t)).then_some(base_i),
                ),
                OvfPattern::Short2s => (
                    if t < 67_000 { 12.42 } else { 12.15 },
                    (!(67_000..68_000).contains(&t)).then_some(base_i),
                ),
                OvfPattern::Short250ms => (
                    if t < 67_000 { 12.42 } else { 12.15 },
                    (!(67_000..69_750).contains(&t)).then_some(base_i),
                ),
                OvfPattern::ZeroRecovery => (
                    if t < 67_000 { 12.42 } else { 12.15 },
                    (t < 67_000).then_some(base_i),
                ),
                OvfPattern::DownwardVoltageStep => match t {
                    0..67_000 => (12.42, Some(base_i)),
                    67_000..68_000 => (12.19, None),
                    68_000..68_500 => (12.19, Some(base_i)),
                    _ => (12.15, Some(base_i)),
                },
                OvfPattern::DownwardCurrentStep => match t {
                    0..67_000 => (12.42, Some(base_i)),
                    67_000..68_000 => (12.15, None),
                    68_000..68_500 => (12.15, Some(0.55)),
                    _ => (12.15, Some(base_i)),
                },
                OvfPattern::SecondOverflowAfterRecovery => match t {
                    0..67_000 => (12.42, Some(base_i)),
                    67_000..68_000 => (12.15, None),
                    68_000..69_700 => (12.15, Some(0.55)),
                    69_700 => (12.15, None),
                    _ => (12.15, Some(base_i)),
                },
                OvfPattern::PeriodicOverflowAfterValid => match t {
                    0..60_000 => (12.42, Some(base_i)),
                    60_000..61_000 => (12.15, None),
                    61_000..64_000 => (12.15, Some(0.55)),
                    64_000..65_000 => (12.15, None),
                    _ => (12.15, (!t.is_multiple_of(250)).then_some(base_i)),
                },
                OvfPattern::LongOvfShort2s => (
                    if t < 10_000 { 12.42 } else { 12.15 },
                    (!(10_000..68_000).contains(&t)).then_some(base_i),
                ),
                OvfPattern::SparseEvery3s => (
                    if t < 10_000 { 12.42 } else { 12.15 },
                    (t < 10_000 || (t >= 11_000 && !t.is_multiple_of(3_000))).then_some(base_i),
                ),
            };
            tr.set_low_power_standby(use_standby && t >= 10_000, t);
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
        }
        assert_eq!(tr.snapshot().state, PowerState::Charging, "{label}");
        for t in (70_000u64..75_000).step_by(50) {
            tr.set_low_power_standby(false, t);
            let v = if slope_unplug {
                low_v + (74_000u64.saturating_sub(t) as f64 / 1_000.0).round() / 100.0
            } else {
                low_v
            };
            tr.observe_with_bus(
                t,
                unix0 + t / 1000,
                v,
                true,
                Some(loaded_i),
                Some(v * loaded_i),
            );
            if t == 74_000 {
                assert!(
                    tr.operator_disconnect_block_reason_at(t).is_none(),
                    "{label}: expected Confirm Unplugged to succeed"
                );
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + t / 1000);
                assert!(tr.motion_block_reason_at(t).is_none(), "{label}");
            }
        }
        for t in (75_000u64..=85_000).step_by(50) {
            tr.observe_with_bus(
                t,
                unix0 + t / 1000,
                replug_v,
                true,
                Some(loaded_i),
                Some(replug_v * loaded_i),
            );
            assert!(
                tr.motion_block_reason_at(t).is_some(),
                "{label}: replug permitted motion at t={t}ms"
            );
        }
        assert_eq!(
            tr.snapshot().tether_state,
            TetherState::Connected,
            "{label}"
        );
    }

    // Direct invariant assertions on fast replug recovery:
    //  (a) Requires full 300 ms continuous valid current and never loosens `latest_float_plateau`.
    //  (b) A single overflow frame inside the 300 ms window resets the valid-current streak.
    //  (c) A current outlier on the 300 ms boundary fails the instantaneous/EMA convergence guard.
    let build_250ms_recovery = || {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..=68_250).step_by(50) {
            let (v, a) = match t {
                0..67_000 => (12.42, Some(0.35)),
                67_000..68_000 => (12.15, None),
                _ => (12.15, Some(0.35)),
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
        }
        tr
    };
    {
        let mut tr = build_250ms_recovery();
        assert!(!tr.latest_charging_plateau.unwrap().has_bus_current);
        tr.observe_with_bus(
            68_300,
            unix0 + 68,
            12.15,
            true,
            Some(0.35),
            Some(12.15 * 0.35),
        );
        assert!(tr.latest_charging_plateau.unwrap().has_bus_current);
        assert!(!tr.latest_float_plateau.unwrap().has_bus_current);
    }
    {
        let mut tr = build_250ms_recovery();
        // Inject a current outlier right at the 300 ms boundary -> convergence guard rejects.
        tr.observe_with_bus(
            68_300,
            unix0 + 68,
            12.15,
            true,
            Some(0.71),
            Some(12.15 * 0.71),
        );
        assert!(!tr.latest_charging_plateau.unwrap().has_bus_current);
    }
    {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..=68_450).step_by(50) {
            let (v, a) = match t {
                0..67_000 => (12.42, Some(0.35)),
                67_000..68_000 => (12.15, None),
                68_150 => (12.15, None), // resets valid_current_since_ms
                _ => (12.15, Some(0.35)),
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
        }
        assert!(
            !tr.latest_charging_plateau.unwrap().has_bus_current,
            "overflow at 68_150 ms must reset the 300 ms valid-current streak"
        );
        tr.observe_with_bus(
            68_500,
            unix0 + 68,
            12.15,
            true,
            Some(0.35),
            Some(12.15 * 0.35),
        );
        assert!(tr.latest_charging_plateau.unwrap().has_bus_current);
    }

    // Post-overflow recovery must never raise an established measured replug plateau,
    // and a downward current step while EMA is still converging must preserve conservative
    // replug fallback:
    for (kind, use_standby, slope_unplug, label) in [
        (
            "burst",
            true,
            false,
            "b1_post_overflow_upward_current_burst",
        ),
        (
            "burst",
            false,
            false,
            "b1_post_overflow_upward_burst_active",
        ),
        (
            "burst_notail",
            true,
            false,
            "b1_post_overflow_upward_burst_immediate_unplug",
        ),
        ("high", true, false, "b1_post_overflow_upward_071a_burst"),
        (
            "voltage",
            true,
            false,
            "b1_post_overflow_upward_voltage_step",
        ),
        ("waves", false, false, "b1_post_overflow_upward_then_waves"),
        (
            "first150",
            false,
            false,
            "b2_downward_current_150ms_unconverged",
        ),
        (
            "first250",
            true,
            false,
            "b2_downward_current_250ms_unconverged",
        ),
        ("first250", false, true, "b2_downward_current_250ms_slope"),
        (
            "first_burst100",
            false,
            false,
            "b2_upward_burst_then_100ms_downward_step",
        ),
    ] {
        let mut tr = PowerTracker::new(None);
        let (v1, i1, hold, tail) = match kind {
            "burst_notail" => (12.15, 0.59, 500u64, 0u64),
            "high" => (12.15, 0.71, 500, 250),
            "voltage" => (12.19, 0.35, 1_000, 600),
            "waves" => (12.19, 0.35, 1_000, 5_000),
            "first150" => (12.15, 0.59, 1_850, 150),
            "first250" => (12.15, 0.75, 1_750, 250),
            "first_burst100" => (12.15, 0.75, 1_900, 100),
            _ => (12.15, 0.59, 500, 150),
        };
        let loss = 70_000 - tail - hold - 50;
        let replug = if slope_unplug { 77_000u64 } else { 75_000u64 };
        for t in (0u64..=replug + 10_000).step_by(50) {
            let (v, a) = if kind.starts_with("first") && t < 67_000 {
                (12.42, Some(0.35))
            } else if kind.starts_with("first") && t < 68_000 {
                (12.15, None)
            } else if t < 20_000 {
                (12.42, Some(0.35))
            } else if t < loss {
                (12.15, Some(0.35))
            } else if t == loss {
                (12.15, None)
            } else if kind == "first_burst100" && (68_900..69_900).contains(&t) {
                (12.15, Some(1.50))
            } else if t < 70_000 - tail {
                (v1, Some(i1))
            } else if t < 70_000 && kind == "waves" {
                (
                    if (t / 500).is_multiple_of(2) {
                        12.14
                    } else {
                        12.16
                    },
                    Some(0.35),
                )
            } else if t < 70_000 {
                (12.15, Some(0.35))
            } else if t < replug && slope_unplug {
                (
                    11.91 + (74_000u64.saturating_sub(t) as f64 / 1_000.0).round() / 100.0,
                    Some(0.59),
                )
            } else if t < replug {
                (11.91, Some(0.59))
            } else {
                (12.09, Some(0.59))
            };
            tr.set_low_power_standby(use_standby && (10_000..70_000).contains(&t), t);
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            if t == replug - 1_000 {
                assert!(
                    tr.operator_disconnect_block_reason_at(t).is_none(),
                    "{label}: expected Confirm Unplugged to succeed"
                );
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + t / 1000);
                assert!(tr.motion_block_reason_at(t).is_none(), "{label}");
            }
            if t >= replug {
                assert!(
                    tr.motion_block_reason_at(t).is_some(),
                    "{label}: replug permitted motion at t={t}ms"
                );
            }
        }
        assert_eq!(
            tr.snapshot().tether_state,
            TetherState::Connected,
            "{label}"
        );
    }

    // Combined overflow recovery + downward current step under ±10 mV voltage ripple (both
    // manual Confirm Unplugged while still Charging and confirmation after auto-detach, plus
    // sloped unplug and unplug-only control): non-flat ripple must still mark an elevated
    // replug reference stale without altering `latest_float_plateau`.
    for (hi_i, tail_ms, confirm_while_charging, slope_unplug, replug_enabled, use_standby, label) in [
        (
            0.59,
            2_000u64,
            true,
            false,
            true,
            true,
            "ripple_manual_charging_sb",
        ),
        (
            0.59,
            2_000,
            true,
            false,
            true,
            false,
            "ripple_manual_charging_active",
        ),
        (
            0.59,
            2_000,
            false,
            false,
            true,
            true,
            "ripple_auto_detach_sb",
        ),
        (
            0.59,
            250,
            false,
            false,
            true,
            false,
            "ripple_short_250ms_tail",
        ),
        (
            0.59,
            3_000,
            true,
            false,
            true,
            false,
            "ripple_long_3000ms_manual",
        ),
        (
            0.75,
            2_000,
            false,
            false,
            true,
            false,
            "ripple_high_075a_recovery",
        ),
        (
            0.59,
            2_000,
            false,
            true,
            true,
            false,
            "ripple_sloped_unplug",
        ),
        (
            0.59,
            2_000,
            true,
            false,
            false,
            true,
            "ripple_unplug_only_control",
        ),
    ] {
        let mut tr = PowerTracker::new(None);
        let first = 70_000 - tail_ms - 1_500;
        let replug = if slope_unplug {
            77_000u64
        } else if confirm_while_charging {
            74_000
        } else {
            75_000
        };
        let mut permitted_frames = 0usize;
        for t in (0u64..=replug + 10_000).step_by(50) {
            let (v, a) = if t < first - 1_000 {
                (12.42, Some(0.35))
            } else if t < first {
                (12.15, None)
            } else if t < first + 500 {
                (12.15, Some(hi_i))
            } else if t < 70_000 {
                (
                    if (t / 500).is_multiple_of(2) {
                        12.14
                    } else {
                        12.16
                    },
                    Some(if t < 70_000 - tail_ms { hi_i } else { 0.35 }),
                )
            } else if slope_unplug && t < replug {
                (
                    11.91 + (74_000u64.saturating_sub(t) as f64 / 1_000.0).round() / 100.0,
                    Some(0.59),
                )
            } else if t < replug || !replug_enabled {
                (11.91, Some(0.59))
            } else {
                (12.10, Some(0.59))
            };
            tr.set_low_power_standby(use_standby && (10_000..70_000).contains(&t), t);
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            if t == replug - 1_000 {
                if confirm_while_charging {
                    assert!(
                        tr.snapshot().state.is_on_charger(),
                        "{label}: expected Charging before early confirm"
                    );
                }
                assert!(
                    tr.operator_disconnect_block_reason_at(t).is_none(),
                    "{label}: expected Confirm Unplugged to succeed"
                );
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + t / 1000);
                assert!(tr.motion_block_reason_at(t).is_none(), "{label}");
            }
            if t >= replug {
                if replug_enabled {
                    assert!(
                        tr.motion_block_reason_at(t).is_some(),
                        "{label}: replug permitted motion at t={t}ms"
                    );
                } else if tr.motion_block_reason_at(t).is_none() {
                    permitted_frames += 1;
                }
            }
        }
        if replug_enabled {
            assert_eq!(
                tr.snapshot().tether_state,
                TetherState::Connected,
                "{label}"
            );
        } else {
            assert_eq!(permitted_frames, 201, "{label}");
        }
    }

    // Direct boundary assertions for post-loss clamp, equality, equal-current refresh, and
    // cycle reset:
    {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..=50_000).step_by(50) {
            let v = if t < 20_000 { 12.42 } else { 12.15 };
            let a = (t != 50_000).then_some(0.35);
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
        }
        assert_eq!(tr.last_charging_current_loss_ms, Some(50_000));
        for t in (50_050u64..=50_300).step_by(50) {
            tr.observe_with_bus(
                t,
                unix0 + t / 1000,
                12.15,
                true,
                Some(0.35),
                Some(12.15 * 0.35),
            );
        }
        let p = tr.latest_charging_plateau.unwrap();
        assert!(p.has_bus_current && p.mono_ms == 50_000);
        assert!(!tr.departed_charging_plateau(50_300).has_bus_current);
        tr.observe_with_bus(
            50_350,
            unix0 + 50,
            12.15,
            true,
            Some(0.35),
            Some(12.15 * 0.35),
        );
        assert!(tr.departed_charging_plateau(50_350).has_bus_current);
        tr.reset_cycle(50_400, 12.15);
        assert_eq!(tr.last_charging_current_loss_ms, None);
    }
    {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..=68_900).step_by(50) {
            let v = if t < 67_000 { 12.42 } else { 12.15 };
            let a = if (67_000..68_000).contains(&t) || t == 68_500 {
                None
            } else {
                Some(0.35)
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
        }
        assert!(!tr.latest_float_plateau.unwrap().has_bus_current);
        assert!(tr.latest_charging_plateau.unwrap().mono_ms > 68_500);
        assert!(tr.departed_charging_plateau(68_900).has_bus_current);
    }

    // Gradual current ramp under ±10 mV ripple without prior overflow: verifies the
    // 15 mV invalidation threshold, converged non-flat invalidation, and non-flat protection
    // of measured plateau updates.
    let run_gradual_ripple = |until_ms: u64, unplug_only: bool| -> PowerTracker {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..=until_ms).step_by(50) {
            let i = if (68_000..70_000).contains(&t) {
                (0.59 - 0.02 * ((t - 68_000) / 50) as f64).max(0.35)
            } else {
                0.59
            };
            let v = match t {
                0..10_000 => 12.42,
                10_000..67_000 => 12.15,
                67_000..70_000 => {
                    if (t / 500).is_multiple_of(2) {
                        12.14
                    } else {
                        12.16
                    }
                }
                70_000..75_000 => 11.91,
                _ if unplug_only => 11.91,
                _ => 12.10,
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(i), Some(v * i));
            if t == 74_000 {
                assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 74);
                assert!(tr.motion_block_reason_at(t).is_none());
            }
            if t >= 75_000 {
                assert_eq!(
                    tr.motion_block_reason_at(t).is_none(),
                    unplug_only,
                    "gradual_ripple unplug_only={unplug_only} t={t}ms"
                );
            }
        }
        tr
    };
    {
        let tr = run_gradual_ripple(68_100, false);
        let p = tr.latest_charging_plateau.unwrap();
        assert!(p.has_bus_current && p.mono_ms < 68_000);
        assert!((p.ocv_v - 12.2775).abs() < 0.015);
        assert!(tr.departed_charging_plateau(68_100).has_bus_current);
    }
    {
        let tr = run_gradual_ripple(68_200, false);
        let p = tr.latest_charging_plateau.unwrap();
        let fp = tr.latest_float_plateau.unwrap();
        assert!(p.has_bus_current && fp.has_bus_current);
        assert!(p.mono_ms < 68_000 && fp.mono_ms < 68_000);
        assert!(p.ocv_v - 12.2675 > 0.015 + V_EPS && p.ocv_v - 12.2675 < 0.030 - V_EPS);
        assert!((tr.idle_ocv_v - 12.2675).abs() < 0.015);
        assert!(!tr.departed_charging_plateau(68_200).has_bus_current);
    }
    {
        let tr = run_gradual_ripple(85_000, false);
        assert_eq!(tr.snapshot().tether_state, TetherState::Connected);
        run_gradual_ripple(85_000, true);
    }

    // First-frame and sustained INA219 overflow on loaded rapid replug: provisional
    // suspicion vetoes motion and operator disconnect immediately on frame 1 (across normal,
    // standby-wake, Full auto-detach, and post-motion baselines), keeps ChargerAttached
    // gated on valid current, and rejects quiet unplug / pure-IR negative controls.
    for (case, miss_ms, click_delay_ms) in [
        ("up20", 50u64, 3_000u64),
        ("up20", 250, 4_000),
        ("up20", 11_000, 4_000),
        ("up30", 500, 4_000),
        ("standby", 500, 4_000),
        ("full", 250, 25_000),
        ("unplug_control", 250, 4_000),
        ("ir_control", 250, 4_000),
        ("ir_high_base_control", 250, 4_000),
    ] {
        let mut tr = PowerTracker::new(None);
        let (first, settled, batt, loaded, back) = match case {
            "up30" => (12.15, 12.18, 11.91, 0.55, 12.13),
            "standby" | "full" => (12.26, 12.26, 12.07, 0.59, 12.20),
            "ir_high_base_control" => (12.15, 12.15, 12.00, 0.62, 12.06),
            _ => (12.13, 12.15, 11.92, 0.51, 12.11),
        };
        let standby = case == "standby" || case == "full";
        let control = case.ends_with("control");
        let wake = if case == "full" {
            980_050u64
        } else if standby {
            680_050
        } else {
            70_000
        };
        let click = if standby {
            wake - 50 + click_delay_ms
        } else {
            wake + click_delay_ms
        };
        let ret = click + 1_000;
        let mut permitted = 0usize;
        for t in (0u64..=ret + miss_ms + 7_000).step_by(50) {
            let (v, a) = match t {
                _ if standby && t <= 360_000 => (12.23, Some(0.46)),
                _ if standby && t < wake => (12.26, Some(0.35)),
                _ if t < 10_000 => (12.42, Some(0.35)),
                _ if t < 11_000 => (first, None),
                _ if t < 70_000 => (settled, Some(0.35)),
                _ if t < ret => (batt, Some(loaded)),
                _ if case == "ir_control" => {
                    (batt + 0.04, (t >= ret + miss_ms).then_some(loaded - 0.16))
                }
                _ if case == "ir_high_base_control" => {
                    (back, (t >= ret + miss_ms).then_some(loaded - 0.24))
                }
                _ if control => (batt, (t >= ret + miss_ms).then_some(loaded)),
                _ => (back, (t >= ret + miss_ms).then_some(loaded)),
            };
            tr.set_low_power_standby(standby && t > 360_000 && t < wake, t);
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            if t == click {
                assert!(
                    tr.operator_disconnect_block_reason_at(t).is_none(),
                    "b1_{case}_{miss_ms}: expected valid disconnect clear"
                );
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + t / 1000);
                assert!(tr.motion_block_reason_at(t).is_none());
                if case == "standby" {
                    // Genuine standby-wake unplug (12.07 @ 0.59 A, OCV 12.2175 >= 12.2075)
                    // must keep the measured 12.3475 V standby charging plateau intact.
                    assert_eq!(tr.last_charging_current_loss_ms, None);
                    let prior = tr.prior_charge_plateau.unwrap();
                    assert!(prior.has_bus_current);
                    assert!((prior.ocv_v - 12.3475).abs() < 0.005);
                }
            }
            if t >= ret {
                if control {
                    if tr.motion_block_reason_at(t).is_none() {
                        permitted += 1;
                    }
                } else {
                    assert!(
                        tr.motion_block_reason_at(t).is_some(),
                        "b1_{case}_{miss_ms}: permitted motion at t={t}ms (dt={}ms)",
                        t - ret
                    );
                    assert!(
                        tr.operator_disconnect_block_reason_at(t).is_some(),
                        "b1_{case}_{miss_ms}: permitted disconnect at t={t}ms"
                    );
                    if t < ret + miss_ms {
                        assert!(
                            !tr.snapshot().state.is_on_charger(),
                            "b1_{case}_{miss_ms}: must not commit Charging during missing current"
                        );
                    }
                }
            }
        }
        if control {
            assert_eq!(
                permitted,
                (miss_ms / 50 + 141) as usize,
                "b1_{case}_{miss_ms}"
            );
        } else {
            assert_eq!(
                tr.snapshot().tether_state,
                TetherState::Connected,
                "b1_{case}_{miss_ms}"
            );
        }
    }
    // Post-motion baseline (`pre_motion_baseline`) first-frame overflow replug after >30 s
    // of driving ages out `idle_history` so only `pre_motion_baseline` remains:
    {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..=115_000).step_by(50) {
            let moving = (74_500..106_500).contains(&t);
            let (v, a) = match t {
                0..10_000 => (12.42, Some(0.35)),
                10_000..11_000 => (12.13, None),
                11_000..70_000 => (12.15, Some(0.35)),
                70_000..74_500 => (11.92, Some(0.51)),
                74_500..106_500 => (11.70, Some(1.40)),
                106_500..107_000 => (12.11, None),
                _ => (12.11, Some(0.51)),
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, !moving, a, a.map(|x| x * v));
            if t == 74_000 {
                assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 74);
            }
            if t >= 106_500 {
                assert!(
                    tr.motion_block_reason_at(t).is_some(),
                    "b1_post_motion_overflow permitted motion at t={t}ms"
                );
            }
        }
        assert_eq!(tr.snapshot().tether_state, TetherState::Connected);
    }

    // Loaded float below 12.12 V raw: synchronized OCV still inside the measured float
    // band must invalidate or lower the elevated replug reference without perturbing clean
    // unplug drops below the float floor or standby-wake unplug candidates.
    for (
        case,
        pre_v,
        pre_i,
        tail_v,
        tail_i,
        low_v,
        back_v,
        loaded_i,
        hold_ms,
        tail_ms,
        ovf,
        click,
    ) in [
        (
            "near", 12.12, 0.59, 12.11, 0.39, 11.88, 12.06, 0.59, 1_500u64, 5_000u64, true,
            74_000u64,
        ),
        (
            "standby", 12.12, 0.59, 12.10, 0.43, 11.88, 12.06, 0.59, 1_500, 5_000, true, 74_000,
        ),
        (
            "manual", 12.12, 0.59, 12.10, 0.43, 11.88, 12.06, 0.59, 1_500, 5_000, true, 73_000,
        ),
        (
            "same", 12.15, 0.51, 12.11, 0.51, 11.92, 12.11, 0.51, 1_500, 5_000, true, 74_000,
        ),
        (
            "samestep", 12.15, 0.51, 12.11, 0.51, 11.92, 12.11, 0.51, 10_000, 30_000, true, 74_000,
        ),
        (
            "sameup", 12.15, 0.51, 12.06, 0.71, 11.88, 12.06, 0.71, 1_500, 5_000, true, 74_000,
        ),
        (
            "sameshort",
            12.15,
            0.51,
            12.11,
            0.51,
            11.92,
            12.11,
            0.51,
            1_500,
            500,
            true,
            74_000,
        ),
        (
            "nooverflow",
            12.15,
            0.51,
            12.11,
            0.51,
            11.92,
            12.11,
            0.51,
            1_500,
            5_000,
            false,
            74_000,
        ),
        (
            "high_prev_ema",
            12.26,
            0.35,
            12.06,
            0.71,
            11.88,
            12.06,
            0.71,
            1_500,
            5_000,
            false,
            74_000,
        ),
        (
            "samenoreturn",
            12.15,
            0.51,
            12.11,
            0.51,
            11.92,
            11.92,
            0.51,
            1_500,
            5_000,
            true,
            74_000,
        ),
    ] {
        let mut tr = PowerTracker::new(None);
        let ret = click + 1_000;
        let start = 70_000 - tail_ms;
        let use_sb = case == "standby";
        let mut permitted = 0usize;
        for t in (0u64..=ret + 10_000).step_by(50) {
            let (v, a) = if t < start - hold_ms - 1_000 {
                (12.42, Some(0.35))
            } else if t < start - hold_ms {
                (pre_v, (!ovf).then_some(0.35))
            } else if t < start {
                (pre_v, Some(pre_i))
            } else if t < 70_000 {
                (tail_v, Some(tail_i))
            } else if t < ret {
                (low_v, Some(loaded_i))
            } else {
                (back_v, Some(loaded_i))
            };
            tr.set_low_power_standby(use_sb && (10_000..70_000).contains(&t), t);
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            if (start..70_000).contains(&t) {
                assert!(
                    tr.snapshot().state.is_on_charger()
                        && tr.motion_block_reason_at(t).is_some()
                        && tr.operator_disconnect_block_reason_at(t).is_some(),
                    "b2_{case}: must remain latched on charger during loaded float at t={t}ms"
                );
            }
            if t == click {
                assert!(
                    tr.operator_disconnect_block_reason_at(t).is_none(),
                    "b2_{case}: expected Confirm Unplugged to succeed"
                );
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + t / 1000);
                assert!(tr.motion_block_reason_at(t).is_none(), "b2_{case}");
            }
            if t >= ret && tr.motion_block_reason_at(t).is_none() {
                permitted += 1;
            }
        }
        if case.ends_with("noreturn") {
            assert_eq!(permitted, 201, "b2_{case}");
        } else {
            assert_eq!(
                permitted, 0,
                "b2_{case}: replug permitted {permitted} frames"
            );
            assert_eq!(
                tr.snapshot().tether_state,
                TetherState::Connected,
                "b2_{case}"
            );
        }
    }
    // Clean unplug straight below the measured float floor must never mark the departed
    // measured charging plateau stale (preserves `has_bus_current == true`).
    {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..=74_000).step_by(50) {
            let (v, a) = match t {
                0..20_000 => (12.42, 0.35),
                20_000..70_000 => (12.15, 0.35),
                _ => (11.91, 0.59),
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(a), Some(v * a));
            if (70_000..=73_000).contains(&t) {
                assert!(
                    tr.departed_charging_plateau(t).has_bus_current,
                    "clean sub-floor unplug must not stale charging plateau at t={t}ms"
                );
            }
        }
        assert!(tr.operator_disconnect_block_reason_at(74_000).is_none());
        tr.set_tether_state(TetherState::Disconnected, "operator", 74_000, unix0 + 74);
        assert!(tr.prior_charge_plateau.unwrap().has_bus_current);
    }

    // Added load + mixed-load baseline during overflowed replug, high prior raw voltage +
    // short/periodic loaded float + quantized tolerance + cap lifecycle, provisional suspicion
    // release on disproving fresh current without false latch, and boundary guards:
    for (typ, click, missing_ms, tail_ms) in [
        ("up", 73_000u64, 50u64, 0u64),
        ("up", 73_000, 250, 0),
        ("up", 74_000, 11_000, 0),
        ("sb", 684_000, 500, 0),
        ("full", 1_005_000, 250, 0),
        ("mixed", 74_000, 250, 0),
        ("high", 74_000, 0, 500),
        ("high", 73_000, 0, 500),
        ("high_quant", 74_000, 0, 500),
        ("highperiodic", 74_000, 0, 30_000),
        ("highoff", 74_000, 0, 500),
        ("irstep", 74_000, 250, 0),
        ("irexact", 74_000, 250, 0),
        ("irfresh", 74_000, 0, 0),
    ] {
        let mut tr = PowerTracker::new(None);
        let ret = click + 1_000;
        let sb = matches!(typ, "sb" | "full");
        let high = typ.starts_with("high");
        let off = typ.ends_with("off") || typ.starts_with("ir");
        let wake = if typ == "full" {
            980_050u64
        } else if sb {
            680_050
        } else {
            70_000
        };
        let start = wake - tail_ms;
        let mut permits = 0usize;
        let mut clears = 0usize;
        let mut attaches = 0usize;
        let mut late_blocks = 0usize;
        for t in (0u64..=ret + 10_000u64.max(missing_ms + 7_000)).step_by(50) {
            let (v, ma, ovf) = match t {
                _ if sb && t <= 360_000 => (1223, 460, false),
                _ if sb && t < wake => (1226, 350, false),
                _ if sb && t < ret => (1207, 590, false),
                _ if sb => (1216, 750, t < ret + missing_ms),
                _ if high && t < start - 2_500 => (1242, 350, false),
                _ if high && t < start - 1_500 => (1215, 790, true),
                _ if high && t < start => (1226, 350, false),
                _ if high && t < wake => {
                    (1206, 710, typ == "highperiodic" && t.is_multiple_of(2_000))
                }
                _ if high && (t < ret || off) => (1188, 710, false),
                _ if typ == "high_quant" => (1204, 710, false),
                _ if high => (1206, 710, false),
                _ if t < 10_000 => (1242, 350, false),
                _ if t < 11_000 => (if typ == "mixed" { 1215 } else { 1213 }, 350, true),
                _ if t < 70_000 => (if typ == "mixed" { 1218 } else { 1215 }, 350, false),
                _ if typ == "mixed" && (71_600..72_300).contains(&t) => (1195, 390, false),
                _ if typ == "mixed" && t < ret => (1191, 550, false),
                _ if typ == "mixed" => (1213, 550, t < ret + missing_ms),
                _ if typ.starts_with("ir") && t < ret => (1195, 710, false),
                _ if typ == "irstep" || typ == "irfresh" => (1204, 360, t < ret + missing_ms),
                _ if typ == "irexact" => (1204, 350, t < ret + missing_ms),
                _ if t < ret => (1192, 350, false),
                _ => (1211, 510, t < ret + missing_ms),
            };
            let v = v as f64 / 100.0;
            let a = (!ovf).then_some(ma as f64 / 1000.0);
            tr.set_low_power_standby(sb && t > 360_000 && t < wake, t);
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            if (start..wake).contains(&t) && high {
                assert!(
                    tr.snapshot().state.is_on_charger()
                        && tr.motion_block_reason_at(t).is_some()
                        && tr.operator_disconnect_block_reason_at(t).is_some(),
                    "f8_{typ}: premature detach at t={t}ms"
                );
            }
            if t == click {
                assert!(
                    tr.operator_disconnect_block_reason_at(t).is_none(),
                    "f8_{typ}: expected valid clear at t={t}ms"
                );
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + t / 1000);
                assert!(tr.motion_block_reason_at(t).is_none(), "f8_{typ}");
            }
            if t >= ret {
                if tr.motion_block_reason_at(t).is_none() {
                    permits += 1;
                } else if t >= ret + missing_ms {
                    late_blocks += 1;
                }
                if tr.operator_disconnect_block_reason_at(t).is_none() {
                    clears += 1;
                }
                if tr.snapshot().state.is_on_charger() {
                    attaches += 1;
                }
            }
        }
        if off {
            assert_eq!(
                (attaches, late_blocks),
                (0, 0),
                "f8_{typ}: false attach/block after recovery (end={:?}, permits={permits})",
                tr.snapshot().state
            );
        } else {
            assert_eq!(
                (permits, clears),
                (0, 0),
                "f8_{typ}: unsafe authorization (end={:?})",
                tr.snapshot().state
            );
            assert_eq!(
                tr.snapshot().tether_state,
                TetherState::Connected,
                "f8_{typ}"
            );
        }
    }

    // Direct boundary assertions for provisional overflow replug, stale OCV cap lifecycle,
    // and steady loaded-float wake/floor/equal-vs-upward guards:
    {
        let mut tr = PowerTracker::new(None);
        tr.prior_charge_plateau = Some(ChargePlateau {
            ema_v: 12.15,
            ocv_v: 12.2375,
            has_bus_current: true,
            mono_ms: 5_000,
            allow_exact_float_return: false,
        });
        assert!(tr.matches_provisional_overflow_replug(12.11, 11.92, true, 605_000));
        assert!(!tr.matches_provisional_overflow_replug(12.11, 11.92, true, 605_001));
        assert!(!tr.matches_provisional_overflow_replug(12.11, 11.92, false, 5_400));
        assert!(tr.matches_provisional_overflow_replug(11.995, 11.92, true, 5_400));
        assert!(!tr.matches_provisional_overflow_replug(11.994, 11.92, true, 5_400));
    }
    // Stale OCV cap clears on valid replacement (>= 300 ms) and on reset_cycle():
    {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..=70_000).step_by(50) {
            let (v, a) = match t {
                0..67_000 => (12.42, Some(0.35)),
                67_000..68_000 => (12.15, None),
                68_000..69_500 => (12.26, Some(0.35)),
                _ => (12.06, Some(0.71)),
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
        }
        assert!(tr.stale_replug_ocv_cap_v.is_some());
        // Settled 1 Hz replacement clears the cap once a fresh valid plateau records:
        for t in (70_050u64..=75_000).step_by(50) {
            tr.observe_with_bus(
                t,
                unix0 + t / 1000,
                12.06,
                true,
                Some(0.71),
                Some(12.06 * 0.71),
            );
        }
        assert_eq!(tr.stale_replug_ocv_cap_v, None);
        // Re-arm cap via a lower valid sub-float sample, then verify reset_cycle clears it:
        tr.observe_with_bus(
            75_050,
            unix0 + 75,
            12.06,
            true,
            Some(0.60),
            Some(12.06 * 0.60),
        );
        assert!(tr.stale_replug_ocv_cap_v.is_some());
        tr.reset_cycle(75_100, 12.06);
        assert_eq!(tr.stale_replug_ocv_cap_v, None);
    }
    // Equal vs higher loaded-float recovery after overflow:
    for higher in [false, true] {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..=70_000).step_by(50) {
            let (v, a) = match t {
                0..10_000 => (12.42, Some(0.35)),
                10_000..20_000 => (12.15, Some(0.51)),
                20_000..50_000 => (12.06, Some(0.71)),
                50_000 => (12.06, None),
                _ => (12.06, Some(if higher { 0.79 } else { 0.71 })),
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            if t == 49_950 {
                let r = tr.departed_charging_plateau(t);
                assert!(r.has_bus_current && (r.ocv_v - 12.2375).abs() < 1e-4);
            }
            if t == 50_000 {
                assert!(!tr.departed_charging_plateau(t).has_bus_current);
            }
        }
        let r = tr.departed_charging_plateau(70_000);
        assert_eq!(
            r.has_bus_current, !higher,
            "loaded recovery higher={higher}"
        );
        assert!((tr.latest_charging_plateau.unwrap().ocv_v - 12.2375).abs() < 1e-4);
    }
    // Corroborated standby wake must never lower latest_charging_plateau on 1 Hz steady tick:
    {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..=684_000).step_by(50) {
            let (v, i) = match t {
                0..=360_000 => (12.23, 0.46),
                360_001..=680_000 => (12.26, 0.35),
                _ => (12.07, 0.59),
            };
            tr.set_low_power_standby(t > 360_000 && t <= 680_000, t);
            if t == 684_000 {
                tr.pending_transition = None;
            }
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(i), Some(v * i));
        }
        assert!(matches!(
            tr.standby_wake,
            Some(StandbyWakeState::Corroborated { .. })
        ));
        assert!((tr.latest_charging_plateau.unwrap().ocv_v - 12.3475).abs() < 0.001);
    }
    // Sub-floor steady 1 Hz window (below float_charge_min_ocv_v) must not lower plateau:
    {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..=74_000).step_by(50) {
            let (v, i) = match t {
                0..20_000 => (12.42, 0.35),
                20_000..70_000 => (12.15, 0.35),
                _ => (11.91, 0.59),
            };
            if t == 74_000 {
                tr.pending_transition = None;
            }
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(i), Some(v * i));
        }
        assert!((tr.latest_charging_plateau.unwrap().ocv_v - 12.2375).abs() < 0.001);
    }
}

#[test]
fn recovered_overflow_preserves_provisional_replug_settling_and_commit_guards() {
    let unix0 = 1_798_165_876u64;
    // Provisional suspicion retained while recovering charger settles with >= +40 mV OCV
    // hysteresis, 1- or 2-frame valid current after overflow still lowering stale replug cap,
    // and sustained 5–60 s overflow never committing raw plateau-return or slope
    // ChargerAttached without corroboration on current-equipped trackers:
    for (case, click, miss_ms, hold_ms) in [
        ("same", 74_000u64, 250u64, 250u64),
        ("same", 74_000, 250, 50),
        ("edge", 74_000, 250, 250),
        ("curr", 74_000, 250, 250),
        ("up", 74_000, 250, 250),
        ("standby", 684_000, 250, 250),
        ("full", 1_005_000, 250, 250),
        ("tail", 74_000, 100, 500),
        ("tail", 74_000, 50, 500),
        ("tail", 73_000, 100, 500),
        ("tailperiod", 74_000, 100, 30_000),
        ("tailsparse", 74_000, 100, 500),
        ("tailoff", 74_000, 100, 500),
        ("ir", 74_000, 5_050, 0),
        ("ir", 74_000, 11_000, 0),
        ("ir", 74_000, 60_000, 0),
        ("irnear", 74_000, 11_000, 0),
        ("irplug", 74_000, 11_000, 0),
        ("irplug2", 74_000, 11_000, 0),
    ] {
        let mut tr = PowerTracker::new(None);
        let sb = matches!(case, "standby" | "full");
        let wake = if case == "full" {
            980_050u64
        } else if sb {
            680_050
        } else {
            70_000
        };
        let ret = click + 1_000;
        let ir = case.starts_with("ir");
        let tail = case.starts_with("tail");
        let parked = matches!(case, "ir" | "irnear" | "tailoff");
        let start = wake - if tail { hold_ms } else { 0 };
        let mut unlocked = 0usize;
        let mut clear = 0usize;
        let mut bad_commit = None;
        let mut late = 0usize;
        let end = ret + if ir { miss_ms + 10_000 } else { 10_000 };
        let mut t = 0u64;
        while t <= end {
            let (v, ma, loss) = match t {
                _ if ir && t < 62_500 => (1242, 350, false),
                _ if ir && t < 63_500 => (1215, 350, false),
                _ if ir && t < 65_000 => (1215, 510, false),
                _ if ir && t < 70_000 => (1206, 710, false),
                _ if ir && t < ret => (1195, 710, false),
                _ if ir && case == "irplug" => (1206, 710, t < ret + miss_ms),
                _ if ir && case == "irplug2" => (1204, 790, t < ret + miss_ms),
                _ if ir => (
                    1204,
                    if case == "irnear" { 360 } else { 350 },
                    t < ret + miss_ms,
                ),
                _ if tail && t < start - 2_500 => (1242, 350, false),
                _ if tail && t < start - 1_500 => (1215, 790, true),
                _ if tail && t < start => (1226, 350, false),
                _ if tail && t < wake => (
                    1206,
                    710,
                    match case {
                        "tailperiod" => (t - start).is_multiple_of(miss_ms + 50),
                        "tailsparse" => t == start,
                        _ => t + miss_ms < wake,
                    },
                ),
                _ if tail && (t < ret || parked) => (1188, 710, false),
                _ if tail => (1206, 710, false),
                _ if sb && t <= 360_000 => (1223, 460, false),
                _ if sb && t < wake => (1226, 350, false),
                _ if sb && t < ret => (1207, 590, false),
                _ if sb && t >= ret + miss_ms && t < ret + miss_ms + hold_ms => (1216, 590, false),
                _ if sb => (1220, 590, t < ret + miss_ms),
                _ if t < 10_000 => (1242, 350, false),
                _ if t < 11_000 => (1213, 350, true),
                _ if t < 70_000 => (1215, 350, false),
                _ if t < ret => (1192, if case == "up" { 350 } else { 510 }, false),
                _ if t < ret + miss_ms => (1211, 510, true),
                _ if t < ret + miss_ms + hold_ms => match case {
                    "edge" => (1208, 500, false),
                    "curr" => (1211, 350, false),
                    _ => (1207, 510, false),
                },
                _ => (1211, 510, false),
            };
            let v = v as f64 / 100.0;
            let a = (!loss).then_some(ma as f64 / 1000.0);
            tr.set_low_power_standby(sb && t > 360_000 && t < wake, t);
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            if tail && (start..wake).contains(&t) {
                assert!(
                    tr.snapshot().state.is_on_charger()
                        && tr.motion_block_reason_at(t).is_some()
                        && tr.operator_disconnect_block_reason_at(t).is_some(),
                    "provisional_settling_{case}: lost charger at t={t}ms"
                );
            }
            if t == click {
                assert!(
                    tr.operator_disconnect_block_reason_at(t).is_none(),
                    "provisional_settling_{case}: legitimate click rejected"
                );
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + t / 1000);
                assert!(
                    tr.motion_block_reason_at(t).is_none(),
                    "provisional_settling_{case}"
                );
            }
            if t >= ret {
                if tr.motion_block_reason_at(t).is_none() {
                    unlocked += 1;
                } else if t >= ret + miss_ms {
                    late += 1;
                }
                if tr.operator_disconnect_block_reason_at(t).is_none() {
                    clear += 1;
                }
                if tr.snapshot().state.is_on_charger() && (parked || (ir && t < ret + miss_ms)) {
                    bad_commit.get_or_insert(t - ret);
                }
            }
            t += if case == "tailsparse" && (start..wake).contains(&t) {
                200.min(wake - t)
            } else {
                50
            };
        }
        if parked {
            assert!(
                bad_commit.is_none() && late == 0,
                "provisional_settling_{case}_{miss_ms}: battery lockout bad_commit={bad_commit:?} late={late}"
            );
        } else {
            assert_eq!(
                (unlocked, clear),
                (0, 0),
                "provisional_settling_{case}_{miss_ms}_{hold_ms}"
            );
            assert_eq!(
                bad_commit, None,
                "provisional_settling_{case}_{miss_ms}: premature commit"
            );
            assert_eq!(
                tr.snapshot().tether_state,
                TetherState::Connected,
                "provisional_settling_{case}_{miss_ms}_{hold_ms}"
            );
        }
    }

    // Direct boundary assertions (no-departure guard, 31 s history rollover recovery via
    // both return-only and full-jump-only, lowest cap across rebound, exact 30 mV tolerance,
    // cap inside raw band, lower prior raw bound winning, and clamped/invalid records keeping
    // the stale cap):
    {
        let tr = PowerTracker::new(None);
        assert!(!tr.matches_provisional_overflow_replug(12.10, 11.91, true, 10_000));
    }
    for full in [false, true] {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..=112_000).step_by(50) {
            let ret_v = if full { 12.02 } else { 12.11 };
            let ret_a = if full { 0.35 } else { 0.51 };
            let (v, a) = match t {
                0..10_000 => (12.42, Some(0.35)),
                10_000..70_000 => (if full { 12.26 } else { 12.15 }, Some(0.35)),
                70_000..75_000 => (if full { 11.81 } else { 11.92 }, Some(ret_a)),
                _ => (ret_v, (t >= 106_000).then_some(ret_a)),
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            if t == 74_000 {
                assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 74);
                assert!(tr.motion_block_reason_at(t).is_none());
            }
            if t >= 75_000 {
                assert!(
                    tr.motion_block_reason_at(t).is_some()
                        && tr.operator_disconnect_block_reason_at(t).is_some(),
                    "rollover full={full} released at t={t}ms"
                );
                if t < 106_000 {
                    assert!(!tr.snapshot().state.is_on_charger());
                }
                if t == 106_000 {
                    assert!(
                        tr.attach_suspected_baseline
                            .is_some_and(|s| s.corroborated.is_some())
                    );
                }
            }
        }
        assert!(tr.snapshot().state.is_on_charger());
    }
    let build_cap_state = |hi: bool, raw: bool| -> PowerTracker {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..70_000).step_by(50) {
            let (v, a) = match t {
                0..67_000 => (12.42, Some(0.35)),
                67_000..68_000 => (12.15, None),
                68_000..69_500 => {
                    if hi {
                        (12.26, Some(0.35))
                    } else {
                        (12.15, Some(0.59))
                    }
                }
                _ if raw => (12.15, Some(0.35)),
                _ if t < 69_750 => (12.06, Some(0.71)),
                _ => (12.11, Some(0.71)),
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
        }
        tr
    };
    {
        let tr = build_cap_state(true, false);
        assert!((tr.stale_replug_ocv_cap_v.unwrap() - 12.2375).abs() < V_EPS);
        let prior = tr.departed_charging_plateau(70_000);
        assert!(
            !prior.has_bus_current
                && (prior.ema_v - 12.2075).abs() < V_EPS
                && (prior.ocv_v - prior.ema_v).abs() < V_EPS
        );
    }
    {
        let mut tr = build_cap_state(true, false);
        for t in (70_000u64..=85_000).step_by(50) {
            let v = if t < 75_000 { 11.88 } else { 12.03 };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.71), Some(v * 0.71));
            if t == 74_000 {
                assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 74);
            }
            if t >= 75_000 {
                assert!(tr.motion_block_reason_at(t).is_some(), "exact_30mv t={t}");
            }
        }
        assert!(tr.snapshot().state.is_on_charger());
    }
    {
        let tr = build_cap_state(true, true);
        assert!((tr.stale_replug_ocv_cap_v.unwrap() - 12.2375).abs() < V_EPS);
    }
    {
        let tr = build_cap_state(false, false);
        let old = tr.latest_charging_plateau.unwrap();
        let prior = tr.departed_charging_plateau(70_000);
        assert!(old.ema_v < tr.stale_replug_ocv_cap_v.unwrap() - REPLUG_PLATEAU_TOL_V);
        assert!(!prior.has_bus_current && (prior.ema_v - old.ema_v).abs() < V_EPS);
    }
    {
        let mut tr = build_cap_state(true, false);
        let prev = tr.stale_replug_ocv_cap_v.unwrap();
        tr.valid_current_since_ms = Some(70_000);
        tr.record_charging_plateau(ChargePlateau {
            ema_v: 12.22,
            ocv_v: 12.31,
            has_bus_current: true,
            mono_ms: 70_100,
            allow_exact_float_return: false,
        });
        assert_eq!(
            tr.latest_charging_plateau.unwrap().mono_ms,
            tr.last_charging_current_loss_ms.unwrap()
        );
        assert_eq!(tr.stale_replug_ocv_cap_v, Some(prev));
    }
    {
        let mut tr = build_cap_state(true, false);
        let prev = tr.stale_replug_ocv_cap_v.unwrap();
        tr.record_charging_plateau(ChargePlateau {
            ema_v: 12.21,
            ocv_v: 12.21,
            has_bus_current: false,
            mono_ms: 70_100,
            allow_exact_float_return: false,
        });
        assert!(!tr.latest_charging_plateau.unwrap().has_bus_current);
        assert_eq!(tr.stale_replug_ocv_cap_v, Some(prev));
    }

    // Mid-overflow voltage sag keeping provisional suspicion alive through unresolved current
    // loss, synchronized baseline preference over older mixed-current windows, stale cap
    // lowering against currentless predecessors + 150 mV dual raw/OCV rise fallback when
    // loaded charging was wholly currentless, and 40 mV settling hysteresis below the 75 mV
    // arming threshold without delaying pure-IR release:
    for (kind, ret, miss, prior_loss, change) in [
        ("sag", 75_000u64, 11_000u64, false, 6_000u64),
        ("sagmanual", 74_000, 11_000, false, 6_000),
        ("sag", 75_000, 36_000, false, 31_000),
        ("sagripple", 75_000, 11_000, false, 6_000),
        ("sagir", 75_000, 11_000, false, 6_000),
        ("sagoff", 75_000, 11_000, false, 6_000),
        ("mixed", 103_000, 250, true, 75_000),
        ("mixedadded", 103_000, 250, true, 75_000),
        ("mixedlight", 103_000, 250, true, 75_000),
        ("mixedir", 103_000, 250, true, 75_000),
        ("cap", 75_000, 0, true, 500),
        ("cap", 75_000, 0, true, 50),
        ("capmanual", 74_000, 0, true, 500),
        ("capquick", 75_000, 0, true, 500),
        ("capperiod", 75_000, 0, true, 30_000),
        ("capraw", 75_000, 0, true, 500),
        ("cap110", 75_000, 0, true, 500),
        ("capoff", 75_000, 0, true, 500),
    ] {
        let mut tr = PowerTracker::new(None);
        let click = if kind.ends_with("manual") {
            73_000
        } else if kind.starts_with("mixed") {
            79_000
        } else {
            74_000
        };
        let off = kind.ends_with("off");
        let ir = kind.ends_with("ir");
        let tail = 70_000 - change.min(70_000);
        let mut unlocked = 0usize;
        let mut clear = 0usize;
        let mut attached = None;
        for t in (0u64..=ret + miss + 10_000).step_by(50) {
            let (v, ma, ovf) = match t {
                _ if kind.starts_with("cap") && t < tail - 2_000 => (1242, 350, false),
                _ if kind.starts_with("cap") && t < tail => {
                    (if kind == "capraw" { 1230 } else { 1226 }, 350, prior_loss)
                }
                _ if kind.starts_with("cap") && t < 70_000 => (
                    if kind == "capraw" { 1214 } else { 1206 },
                    if kind == "capraw" { 350 } else { 710 },
                    match kind {
                        "capperiod" => (t - tail).is_multiple_of(150),
                        "capquick" => t < 69_900,
                        _ => false,
                    },
                ),
                _ if kind == "capraw" => (if t < ret { 1196 } else { 1214 }, 350, false),
                _ if kind == "cap110" => (if t < ret { 1195 } else { 1206 }, 710, false),
                _ if kind.starts_with("cap") => {
                    (if t < ret || off { 1188 } else { 1206 }, 710, false)
                }
                _ if t < 60_000 => (1242, 350, false),
                _ if t < 65_000 => (1215, 350, false),
                _ if t < 70_000 => (
                    if kind == "sagir" { 1206 } else { 1215 },
                    if kind == "sagir" { 710 } else { 350 },
                    false,
                ),
                _ if kind.starts_with("sag") && (t < ret || off) => match kind {
                    "sagir" => (1195, 710, false),
                    "sagripple" => (1207, 350, false),
                    _ => (1203, 350, false),
                },
                _ if kind.starts_with("sag") && t < ret + change => {
                    (if ir { 1204 } else { 1215 }, 350, true)
                }
                _ if kind.starts_with("sag") => match kind {
                    "sagripple" => (1214, 390, t < ret + miss),
                    "sagir" => (1200, 510, t < ret + miss),
                    _ => (1206, 710, t < ret + miss),
                },
                _ if t < ret || off => match kind {
                    "mixedir" => (1195, 710, t == change),
                    "mixedlight" => (1192, 510, t == change),
                    _ => (1203, 350, t == change),
                },
                _ if kind == "mixedir" => (1204, 350, t < ret + miss),
                _ if t < ret + miss => (1215, 350, true),
                _ if t < ret + miss + 250 => match kind {
                    "mixedlight" => (1207, 510, false),
                    "mixedadded" => (1206, 550, false),
                    _ => (1211, 510, false),
                },
                _ => (1215, 350, false),
            };
            let v = v as f64 / 100.0;
            let a = (!ovf).then_some(ma as f64 / 1000.0);
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            if kind.starts_with("cap") && t >= tail && t < 70_000 {
                assert!(
                    tr.snapshot().state.is_on_charger()
                        && tr.motion_block_reason_at(t).is_some()
                        && tr.operator_disconnect_block_reason_at(t).is_some(),
                    "overflow_sag_{kind}: premature detach at t={t}ms"
                );
            }
            if t == click {
                assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + t / 1000);
                assert!(tr.motion_block_reason_at(t).is_none());
            }
            if t >= ret {
                let m = tr.motion_block_reason_at(t).is_none();
                let c = tr.operator_disconnect_block_reason_at(t).is_none();
                if m {
                    unlocked += 1;
                }
                if c {
                    clear += 1;
                }
                if tr.snapshot().state.is_on_charger() {
                    attached.get_or_insert(t);
                }
                if off || (ir && t >= ret + miss) {
                    assert!(m && c, "overflow_sag_{kind}: battery-only lock at t={t}ms");
                }
            }
        }
        if off || ir {
            assert!(
                attached.is_none(),
                "overflow_sag_{kind}: false attach {attached:?}"
            );
        } else {
            assert_eq!(
                (unlocked, clear),
                (0, 0),
                "overflow_sag_{kind}_{miss}_{change}"
            );
            assert_eq!(tr.snapshot().tether_state, TetherState::Connected);
        }
    }

    // Settling hysteresis (60/70/74 mV OCV with 250 ms & 5000 ms overflow) and
    // wholly-currentless loaded float (150 mV dual raw+OCV rise fallback):
    for (case, load_ma, miss_ms) in [
        ("s70", 510i32, 250u64),
        ("s74", 526, 250),
        ("s60", 470, 250),
        ("s70hold", 510, 5_000),
        ("ir", 350, 250),
        ("no_current", 0, 500),
        ("high_currentless", 0, 500),
        ("high_corrected", 0, 500),
        ("noreturn", 0, 500),
    ] {
        let mut tr = PowerTracker::new(None);
        let ret = 80_000u64;
        let mut drive = 0usize;
        let mut confirm = 0usize;
        for t in (0u64..=90_000).step_by(50) {
            let (v, ma, ovf) = match t {
                _ if !case.starts_with('s') && case != "ir" => match t {
                    _ if t < 67_500 => (1242, 350, false),
                    _ if t < 69_500 => (1226, 350, case != "no_current"),
                    _ if t < 70_000 => (1206, 710, case != "high_corrected" || t < 69_950),
                    _ if t < ret || case == "noreturn" => (1188, 710, false),
                    _ => (1206, 710, false),
                },
                _ if t < 60_000 => (1242, 350, false),
                _ if t < 70_000 => (1215, 350, false),
                _ if t < ret => (1195, 710, false),
                _ if case == "ir" => (1204, 350, t < ret + miss_ms),
                _ if t < ret + miss_ms => (1215, 350, true),
                _ if t < ret + miss_ms + 250 => (1207, load_ma, false),
                _ => (1215, 350, false),
            };
            let v = v as f64 / 100.0;
            let a = (!ovf).then_some(ma as f64 / 1000.0);
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            if t == 79_000 {
                assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 79);
                assert!(tr.motion_block_reason_at(t).is_none());
            }
            if t >= ret {
                let allowed = tr.motion_block_reason_at(t).is_none();
                let clear = tr.operator_disconnect_block_reason_at(t).is_none();
                if allowed {
                    drive += 1;
                }
                if clear {
                    confirm += 1;
                }
                if case == "noreturn" || (case == "ir" && t >= ret + miss_ms) {
                    assert!(
                        allowed && clear,
                        "settling_hysteresis_{case}: blocked at t={t}ms"
                    );
                }
            }
        }
        if case != "noreturn" && case != "ir" {
            assert_eq!((drive, confirm), (0, 0), "settling_hysteresis_{case}");
            assert_eq!(tr.snapshot().tether_state, TetherState::Connected);
        } else {
            assert!(
                !tr.snapshot().state.is_on_charger(),
                "settling_hysteresis_{case}"
            );
        }
    }

    // Direct boundary assertions for retention expiry/epsilon/threshold/non-promotion,
    // sparse 2-sample measured plateau gate, legacy currentless commit, corroborated-then-
    // missing commit, independent synced slope after settling, single-pair non-fresh gating,
    // and non-provisional slope attach:
    let settled_probe = |rise: f64, base_has_cur: bool, age: u64| -> Option<SuspectedAttach> {
        let mut tr = PowerTracker::new(None);
        tr.observe_with_bus(
            0,
            unix0,
            12.03 + rise,
            true,
            Some(0.35),
            Some((12.03 + rise) * 0.35),
        );
        tr.prior_charge_plateau = Some(ChargePlateau {
            ema_v: 12.15,
            ocv_v: 12.2375,
            mono_ms: 0,
            has_bus_current: true,
            allow_exact_float_return: false,
        });
        tr.attach_suspected_baseline = Some(SuspectedAttach {
            base_v: 12.03,
            base_ocv: 12.1175,
            settled_base: None,
            base_has_cur,
            p2_mono_ms: 1_000,
            from_plateau: true,
            corroborated: None,
            primary_corroborated_ocv: None,
        });
        tr.find_credible_attach_baseline(age)
    };
    assert!(settled_probe(0.08, true, 600_000).is_some());
    assert!(settled_probe(0.08, true, 600_001).is_none());
    assert!(settled_probe(0.08, false, 5_000).is_none());
    assert!(
        settled_probe(0.08, true, 5_000)
            .unwrap()
            .corroborated
            .is_none()
    );
    assert!(settled_probe(0.03995, true, 5_000).is_some());
    assert!(settled_probe(0.035, true, 5_000).is_none());
    // Mid-overflow sag retention expires cleanly past PRIOR_PLATEAU_WINDOW_MS:
    {
        let mut tr = PowerTracker::new(None);
        tr.observe_with_bus(0, unix0, 12.06, true, None, None);
        tr.prior_charge_plateau = Some(ChargePlateau {
            ema_v: 12.15,
            ocv_v: 12.2375,
            mono_ms: 0,
            has_bus_current: true,
            allow_exact_float_return: false,
        });
        tr.attach_suspected_baseline = Some(SuspectedAttach {
            base_v: 12.03,
            base_ocv: 12.1175,
            settled_base: None,
            base_has_cur: true,
            p2_mono_ms: 1_000,
            from_plateau: true,
            corroborated: None,
            primary_corroborated_ocv: None,
        });
        assert!(tr.find_credible_attach_baseline(600_000).is_some());
        assert!(tr.find_credible_attach_baseline(600_001).is_none());
    }
    // Sparse 2-sample valid current (>= 300 ms span, streak < 3) must not promote measured
    // replacement before `has_fresh_bus_current()`:
    {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..69_000).step_by(50) {
            let (v, a) = if t < 67_000 {
                (12.42, Some(0.35))
            } else {
                (12.26, None)
            };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
        }
        for t in [69_000u64, 69_400] {
            tr.observe_with_bus(
                t,
                unix0 + t / 1000,
                12.26,
                true,
                Some(0.35),
                Some(12.26 * 0.35),
            );
            assert!(!tr.has_fresh_bus_current());
            assert!(!tr.latest_charging_plateau.unwrap().has_bus_current);
        }
    }
    let run_commit_probe = |kind: &str| -> PowerTracker {
        let mut tr = PowerTracker::new(None);
        let stop = match kind {
            "settle" => 129_000u64,
            "pair" => 86_000,
            _ => 85_000,
        };
        for t in (0u64..=stop).step_by(50) {
            let (v, a) = match t {
                _ if kind == "pair" && t < 62_500 => (12.42, Some(0.35)),
                _ if kind == "pair" && t < 63_500 => (12.15, Some(0.35)),
                _ if kind == "pair" && t < 65_000 => (12.15, Some(0.51)),
                _ if t < 60_000 => (12.42, Some(0.35)),
                _ if t < 65_000 => (12.15, Some(0.35)),
                _ if kind == "pair" && t < 70_000 => (12.06, Some(0.71)),
                _ if t < 70_000 => (12.15, Some(0.35)),
                _ if kind == "pair" && t < 75_000 => (11.95, Some(0.71)),
                _ if t < 75_000 => (12.03, Some(0.35)),
                _ if kind == "pair" => (12.04, (t == 86_000).then_some(0.66)),
                _ if kind == "corr" && t == 75_000 => (12.15, Some(0.35)),
                _ if kind == "settle" && t >= 75_500 => (12.11, Some(0.35)),
                _ => (12.15, None),
            };
            let eff_a = if kind == "legacy" { None } else { a };
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, eff_a, eff_a.map(|x| x * v));
            if t == 74_000 {
                assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 74);
                assert!(tr.motion_block_reason_at(t).is_none());
            }
        }
        tr
    };
    assert!(run_commit_probe("legacy").snapshot().state.is_on_charger());
    assert!(run_commit_probe("corr").snapshot().state.is_on_charger());
    assert!(run_commit_probe("settle").snapshot().state.is_on_charger());
    {
        let tr = run_commit_probe("pair");
        assert!(tr.last_frame_current_a.is_some() && !tr.has_fresh_bus_current());
        assert!(
            tr.attach_suspected_baseline
                .is_some_and(|s| s.corroborated.is_none())
        );
        assert!(!tr.has_pending_attach());
    }
    // Non-provisional slope attach with missing current still commits when no provisional
    // suspicion is active:
    {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..=60_000).step_by(50) {
            let v = 11.30 + t as f64 * 0.08 / 60_000.0;
            let a = (t < 30_000).then_some(0.35);
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
        }
        assert!(tr.snapshot().state.is_on_charger());
    }
}

#[test]
fn recovered_overflow_preserves_monotonic_upgrades_corroborated_sag_wake_and_medium_guards() {
    let unix0 = 1_798_165_876u64;
    // Float validity upgrade & peak wiggle must never raise an established measured replug
    // plateau, one valid current frame during saturation must not defeat prolonged sag
    // retention, wheel movement clears Corroborated wake and sparse 2.2 s valid-current gap
    // invalidates before overwriting `last_valid_current_ms`, `slow_cv_trigger` is gated
    // against uncorroborated provisional overflow, frame-1 pure-IR release works after a
    // telemetry gap or wheel motion, and standby entry
    // timestamp rejecting a 50 ms standby blip:
    for name in [
        "recovery",
        "recovery2",
        "higher",
        "same",
        "one",
        "slow",
        "irgap",
        "irmove",
        "settle",
        "settle_auto",
        "sparse",
        "stale",
        "stale2",
        "short",
    ] {
        let mut tr = PowerTracker::new(None);
        let mut ret = 75_000u64;
        let mut click_at = 74_000u64;
        for t in (0u64..=705_000).step_by(50) {
            let mut idle = true;
            let mut standby = false;
            let (v, i) = match name {
                "one" => match t {
                    0..60_000 => (12.42, 0.35),
                    60_000..70_000 => (12.15, 0.35),
                    70_000..75_000 => (12.03, 0.35),
                    75_000..75_500 => (12.15, if t == 75_450 { 0.35 } else { 0.0 }),
                    75_500..78_000 => (12.06, 0.0),
                    _ => (12.06, 0.71),
                },
                "recovery" | "recovery2" => match t {
                    0..60_000 => (12.42, 0.35),
                    60_000..65_000 => (12.15, 0.35),
                    65_000..66_000 => (12.13, 0.0),
                    66_000..70_000 => (if name == "recovery" { 12.15 } else { 12.13 }, 0.59),
                    70_000..75_000 => (11.91, 0.59),
                    _ => (12.09, 0.59),
                },
                "higher" | "same" => match t {
                    0..10_000 => (11.75, 0.35),
                    10_000..65_000 => (12.15, 0.35),
                    65_000 => (12.15, 0.0),
                    65_050..70_000 => (12.15, if name == "higher" { 0.59 } else { 0.35 }),
                    70_000..75_000 => (11.91, 0.59),
                    _ => (12.09, 0.59),
                },
                "slow" | "irgap" | "irmove" => {
                    ret = match name {
                        "slow" => 400_000,
                        "irgap" => 83_000,
                        _ => 114_000,
                    };
                    if name == "irgap" && (80_000..ret).contains(&t) {
                        continue;
                    }
                    if name == "irmove" && (80_000..ret).contains(&t) {
                        idle = false;
                    }
                    match t {
                        0..62_500 => (12.42, 0.35),
                        62_500..63_500 => (12.15, 0.35),
                        63_500..65_000 => (12.15, 0.51),
                        65_000..70_000 => (12.06, 0.71),
                        _ if t < ret => (11.95, 0.71),
                        _ if t < ret + if name == "slow" { 15_000 } else { 500 } => (12.04, 0.0),
                        _ => (12.04, 0.35),
                    }
                }
                _ => {
                    ret = 680_050;
                    click_at = if name == "settle_auto" {
                        u64::MAX
                    } else {
                        688_000
                    };
                    standby = t >= if name == "short" { 680_000 } else { 360_050 } && t <= 680_000;
                    if matches!(name, "settle" | "settle_auto") && t == 681_050 {
                        idle = false;
                    }
                    if name == "sparse" && (681_800..683_250).contains(&t) {
                        continue;
                    }
                    match t {
                        0..=360_000 => (12.23, 0.46),
                        360_050..=680_000 => (12.26, 0.35),
                        681_100..681_300 if matches!(name, "settle" | "settle_auto") => {
                            (12.20, 0.59)
                        }
                        681_100..683_100 if matches!(name, "stale" | "sparse") => (12.07, 0.0),
                        681_100..683_150 if name == "stale2" => (12.07, 0.0),
                        _ => (12.07, 0.59),
                    }
                }
            };
            tr.set_low_power_standby(standby, t);
            let a = (i > 0.0).then_some(i);
            let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, idle, a, a.map(|x| x * v));
            if t == click_at {
                if matches!(name, "settle" | "sparse" | "stale" | "stale2" | "short") {
                    assert!(
                        tr.operator_disconnect_block_reason_at(t).is_some(),
                        "{name}: invalidated wake must reject operator clear at t={t}ms"
                    );
                } else {
                    assert!(
                        tr.operator_disconnect_block_reason_at(t).is_none(),
                        "{name}: expected legitimate clear at t={t}ms"
                    );
                    tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + t / 1000);
                    assert!(tr.motion_block_reason_at(t).is_none(), "{name}");
                }
            }
            match name {
                "recovery" | "recovery2" | "higher" | "same" | "one" if t >= ret => {
                    assert!(
                        tr.motion_block_reason_at(t).is_some()
                            && tr.operator_disconnect_block_reason_at(t).is_some(),
                        "{name}: replug authorized at t={t}ms"
                    );
                }
                "slow" | "irgap" | "irmove" if t >= ret => {
                    assert!(
                        !tr.snapshot().state.is_on_charger(),
                        "{name}: false ChargerAttached at t={t}ms"
                    );
                    let miss = if name == "slow" { 15_000 } else { 500 };
                    if t >= ret + miss {
                        assert!(
                            tr.motion_block_reason_at(t).is_none()
                                && tr.operator_disconnect_block_reason_at(t).is_none(),
                            "{name}: delayed pure-IR release at t={t}ms (dt={}ms)",
                            t - (ret + miss)
                        );
                    }
                }
                "settle" | "settle_auto" | "sparse" | "stale" | "stale2" | "short" if t >= ret => {
                    assert!(
                        !evs.iter()
                            .any(|e| e.kind == PowerEventKind::ChargerDetached),
                        "{name}: unexpected ChargerDetached at t={t}ms"
                    );
                    assert!(
                        tr.snapshot().state.is_on_charger()
                            && tr.motion_block_reason_at(t).is_some()
                            && tr.operator_disconnect_block_reason_at(t).is_some(),
                        "{name}: lost charger lock at t={t}ms"
                    );
                }
                _ => {}
            }
            if t >= ret + 22_000 {
                break;
            }
        }
        if matches!(name, "recovery" | "recovery2" | "higher" | "same" | "one") {
            assert_eq!(tr.snapshot().tether_state, TetherState::Connected, "{name}");
        }
    }
}

#[test]
fn post_recovery_plateau_ceiling_partial_sag_and_medium_attach_guards() {
    let unix0 = 1_798_165_876u64;

    // 1. Uniform `REPLUG_PLATEAU_TOL_V` upward-OCV guard in `record_charging_plateau`, and
    // 40 mV non-promoting settling hysteresis for previously corroborated plateau suspicion
    // with immediate pure-IR release:
    for name in [
        "one70", "sag70", "one60", "sag60", "oneIR", "sagIR", "single", "wiggle", "resolved",
        "near", "tail4", "tail5", "tail9",
    ] {
        let mut tr = PowerTracker::new(None);
        let ret = 75_000u64;
        for t in (0u64..=97_000).step_by(50) {
            let (v, i) = match name {
                _ if name.starts_with("one") || name.starts_with("sag") => match t {
                    0..60_000 => (12.42, 0.35),
                    60_000..70_000 => (12.15, 0.35),
                    70_000..75_000 => (12.03, 0.35),
                    75_000..75_500 => (
                        12.15,
                        if name.starts_with("one") && t == 75_450 {
                            0.35
                        } else {
                            0.0
                        },
                    ),
                    75_500..78_000 => (12.06, 0.0),
                    _ if name.ends_with("IR") => (12.03, 0.35),
                    78_000..79_500 => (12.06, if name.ends_with("60") { 0.47 } else { 0.51 }),
                    _ => (12.06, 0.71),
                },
                "single" | "wiggle" | "resolved" | "near" => match t {
                    0..10_000 => (11.75, 0.35),
                    10_000..65_000 => (12.15, 0.35),
                    65_000 if name != "single" => (12.15, 0.0),
                    65_000..66_000 => (12.15, 0.35),
                    66_000..70_000 => (
                        match name {
                            "resolved" => 12.15,
                            "near" => 12.155,
                            "wiggle" if t % 1_000 >= 400 => 12.15,
                            _ => 12.16,
                        },
                        0.59,
                    ),
                    70_000..75_000 => (11.91, 0.59),
                    _ => (12.09, 0.59),
                },
                _ => {
                    let tail_ms = name.strip_prefix("tail").unwrap().parse::<u64>().unwrap() * 100;
                    match t {
                        0..60_000 => (12.42, 0.35),
                        60_000..65_000 => (12.15, 0.35),
                        65_000..66_000 => (12.13, 0.0),
                        _ if t < 66_000 + tail_ms => (12.14, 0.35),
                        _ if t < 70_000 => (12.15, 0.59),
                        _ if t < 75_000 => (11.91, 0.59),
                        _ => (12.09, 0.59),
                    }
                }
            };
            tr.set_low_power_standby(false, t);
            let a = (i > 0.0).then_some(i);
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            if t == ret - 1_000 {
                if name == "tail9" {
                    // Conservative lockout when the 1 Hz float window cannot settle after
                    // a mid-window load step before unplug.
                    assert!(
                        tr.operator_disconnect_block_reason_at(t).is_some(),
                        "tail9: expected conservative lockout"
                    );
                    break;
                }
                assert!(
                    tr.operator_disconnect_block_reason_at(t).is_none(),
                    "{name}: expected operator clear at t={t}ms"
                );
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + t / 1000);
                assert!(tr.motion_block_reason_at(t).is_none(), "{name}");
            }
            if t >= ret {
                if name.ends_with("IR") {
                    assert!(
                        !tr.snapshot().state.is_on_charger(),
                        "{name}: false ChargerAttached at t={t}ms"
                    );
                    if t >= 78_000 {
                        assert!(
                            tr.motion_block_reason_at(t).is_none()
                                && tr.operator_disconnect_block_reason_at(t).is_none(),
                            "{name}: delayed pure-IR release at t={t}ms"
                        );
                    } else {
                        assert!(
                            tr.motion_block_reason_at(t).is_some(),
                            "{name}: lost saturation veto at t={t}ms"
                        );
                    }
                } else {
                    assert!(
                        tr.motion_block_reason_at(t).is_some()
                            && tr.operator_disconnect_block_reason_at(t).is_some(),
                        "{name}: replug authorized at t={t}ms"
                    );
                    if matches!(name, "one70" | "sag70" | "one60" | "sag60") && t < 79_500 {
                        assert!(
                            !tr.snapshot().state.is_on_charger(),
                            "{name}: prematurely committed during partial recovery at t={t}ms"
                        );
                    }
                }
            }
        }
        if !name.ends_with("IR") && name != "tail9" {
            assert_eq!(tr.snapshot().tether_state, TetherState::Connected, "{name}");
        }
    }

    // 2. Temporary or periodic missing current preserves an already-pending `AttachMedium`
    // veto (pausing its confirmation timer instead of clearing it or committing on stale
    // current), while allowing genuine confirmation once fresh current resumes:
    for mode in ["cv", "cv_cycle", "cv_fast_cycle", "float", "float_cycle"] {
        let mut tr = PowerTracker::new(None);
        let is_cv = mode.starts_with("cv");
        let (start_veto, loss, end) = if is_cv {
            (300_000u64, 308_000u64, 355_000u64)
        } else {
            (605_000, 608_000, 655_000)
        };
        let mut attached_at = None;
        for t in (0u64..=end).step_by(50) {
            let v = if is_cv {
                11.95 + ((t / 50_000).min(5) as f64) * 0.01
            } else {
                12.20
            };
            let missing = match mode {
                "cv_fast_cycle" => (302_000..=308_000).contains(&t) && (t - 302_000) % 2_000 == 0,
                _ if mode.ends_with("cycle") => t >= loss && (t - loss) % 5_000 == 0,
                _ => t == loss,
            };
            let a = (!missing).then_some(0.51);
            let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            if evs
                .iter()
                .any(|e| e.kind == PowerEventKind::ChargerAttached)
            {
                assert!(
                    tr.has_fresh_bus_current(),
                    "{mode}: committed AttachMedium without fresh current at t={t}ms"
                );
                attached_at.get_or_insert(t);
            }
            if t == 5_000 {
                assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 5);
            }
            if t >= start_veto {
                assert!(
                    tr.motion_block_reason_at(t).is_some()
                        && tr.operator_disconnect_block_reason_at(t).is_some(),
                    "{mode}: AttachMedium veto dropped at t={t}ms"
                );
            }
        }
        let expected_attach = match mode {
            "cv_fast_cycle" => 310_600,
            "float_cycle" => 615_300,
            _ if is_cv => 310_150,
            _ => 615_150,
        };
        assert_eq!(
            attached_at,
            Some(expected_attach),
            "{mode}: unexpected AttachMedium confirmation timestamp"
        );
        assert_eq!(tr.snapshot().tether_state, TetherState::Connected, "{mode}");
    }

    // Physical GPIO disconnect must still clear a preserved `AttachMedium` during missing
    // current:
    {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..=308_050).step_by(50) {
            let v = 11.95 + ((t / 50_000).min(5) as f64) * 0.01;
            let a = (t < 308_000).then_some(0.51);
            if t == 308_050 {
                tr.set_tether_state(
                    TetherState::Disconnected,
                    "gpio_switch",
                    t,
                    unix0 + t / 1000,
                );
            }
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            if t == 5_000 {
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 5);
            }
        }
        assert!(!tr.has_pending_attach());
        assert!(tr.motion_block_reason_at(308_050).is_none());
    }

    // 3. Non-blocking medium-history validity: unsynchronized OCV during missing current must
    // not poison `medium_history` on current-equipped trackers and cause a false attach once
    // the earlier valid sample ages out at 15 min:
    {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..=980_000).step_by(50) {
            let (v, i) = if t < 10_000 {
                (12.04, 0.35)
            } else {
                (11.95, 0.71)
            };
            let missing = (10_000..40_000).contains(&t);
            let a = (!missing).then_some(i);
            let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            assert!(
                !evs.iter()
                    .any(|e| e.kind == PowerEventKind::ChargerAttached),
                "false ChargerAttached from stale medium_history at t={t}ms"
            );
            if t == 5_000 {
                assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 5);
            }
            if t >= 5_000 {
                assert!(
                    tr.motion_block_reason_at(t).is_none(),
                    "unexpected motion block at t={t}ms"
                );
            }
        }
        // `reset_cycle` during missing current must not seed a stale OCV point:
        tr.observe_with_bus(980_050, unix0 + 980, 11.95, true, None, None);
        assert!(!tr.has_fresh_bus_current());
        tr.reset_cycle(980_050, 11.95);
        assert!(tr.medium_history.is_empty());
    }

    // 4. Raw voltage pulses or load steps during missing current must not replace a paused
    // `AttachMedium` with `AttachSlope` (nor open motion on 1-2 frame EMA
    // resync when same-frame OCV still supports the medium predicate):
    for name in [
        "cv_pulse",
        "cv_step",
        "cv_step_short",
        "cv_step_one",
        "cv_step_hold",
        "cv_bump",
        "float_pulse",
        "float_step",
        "float_step_one",
        "float_step_hold",
    ] {
        let mut tr = PowerTracker::new(None);
        let is_float = name.starts_with("float");
        let (start_veto, zero) = if is_float {
            (605_000u64, 608_000u64)
        } else {
            (300_000u64, 308_000u64)
        };
        let span = if name.ends_with("one") {
            50u64
        } else if name.ends_with("short") {
            100
        } else if name.ends_with("bump") {
            500
        } else if name.ends_with("hold") {
            12_000
        } else {
            1_500
        };
        for t in (0u64..=zero + 20_000).step_by(50) {
            let base_v = if is_float {
                12.20
            } else {
                11.95 + (t / 50_000).min(5) as f64 * 0.01
            };
            let rise = if t >= zero
                && (name.contains("step")
                    || (name.contains("pulse") && t < zero + 400)
                    || (name.ends_with("bump") && t < zero + 500))
            {
                0.06
            } else {
                0.0
            };
            let v = base_v + rise;
            let i = 0.51 - 4.0 * rise;
            let miss = t >= zero && t < zero + span;
            let a = (!miss).then_some(i);
            let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            if evs
                .iter()
                .any(|e| e.kind == PowerEventKind::ChargerAttached)
            {
                assert!(
                    tr.has_fresh_bus_current(),
                    "{name}: committed while current missing at t={t}ms"
                );
            }
            if t == 5_000 {
                assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 5);
            }
            if t >= start_veto {
                assert!(
                    tr.motion_block_reason_at(t).is_some()
                        && tr.operator_disconnect_block_reason_at(t).is_some(),
                    "{name}: AttachMedium veto dropped at t={t}ms"
                );
            }
        }
        assert_eq!(tr.snapshot().tether_state, TetherState::Connected, "{name}");
    }

    // 5. Same-frame recovery preference applies to previously corroborated suspicion so
    // partial recovery at 12.12 V / 0.27 A (+70 mV) downgrades immediately without committing
    // on raw fallback, and pure-IR recovery (11.95@0.71 -> 12.04@0.35) releases on frame 1:
    for ret in [78_000u64, 79_950, 80_000] {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..=81_000).step_by(50) {
            let (v, i) = match t {
                0..60_000 => (12.42, 0.35),
                60_000..70_000 => (12.15, 0.35),
                70_000..75_000 => (12.03, 0.35),
                75_000..75_500 => (12.15, if t == 75_450 { 0.35 } else { 0.0 }),
                _ if t < ret => (12.12, 0.0),
                _ => (12.12, 0.27),
            };
            let a = (i > 0.0).then_some(i);
            let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            if t == 74_000 {
                assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 74);
            }
            if t >= 75_000 {
                assert!(
                    !evs.iter()
                        .any(|e| e.kind == PowerEventKind::ChargerAttached),
                    "partial recovery ret={ret}: prematurely committed at t={t}ms"
                );
                assert!(
                    tr.motion_block_reason_at(t).is_some(),
                    "partial recovery ret={ret}: lost settling veto at t={t}ms"
                );
            }
            if t == ret {
                assert!(
                    tr.attach_suspected_baseline
                        .is_some_and(|s| s.corroborated.is_none()),
                    "partial recovery ret={ret}: did not downgrade corroborated on frame 1"
                );
            }
        }
    }
    {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..=80_000).step_by(50) {
            let (v, i) = match t {
                0..60_000 => (12.42, 0.35),
                60_000..65_000 => (12.15, 0.35),
                65_000..70_000 => (12.06, 0.71),
                70_000..75_000 => (11.95, 0.71),
                75_000..75_500 => (12.15, if t == 75_450 { 0.35 } else { 0.0 }),
                75_500..78_000 => (12.04, 0.0),
                _ => (12.04, 0.35),
            };
            let a = (i > 0.0).then_some(i);
            tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            if t == 74_000 {
                assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 74);
            }
            if t >= 78_000 {
                assert!(
                    tr.motion_block_reason_at(t).is_none()
                        && tr.operator_disconnect_block_reason_at(t).is_none(),
                    "oneIR_high: delayed pure-IR release at t={t}ms"
                );
            }
        }
    }

    // 6. A missing-current boot frame must not leave estimated-load OCV in
    // `medium_history` once measured current arrives:
    {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..=324_000).step_by(50) {
            let a = (t > 0).then_some(0.71);
            let evs =
                tr.observe_with_bus(t, unix0 + t / 1000, 11.95, true, a, a.map(|x| x * 11.95));
            assert!(
                !evs.iter()
                    .any(|e| e.kind == PowerEventKind::ChargerAttached),
                "boot_loss: false ChargerAttached at t={t}ms"
            );
            if t == 5_000 {
                assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 5);
            }
            if t >= 5_000 {
                assert!(
                    tr.motion_block_reason_at(t).is_none(),
                    "boot_loss: unexpected motion block at t={t}ms"
                );
            }
        }
    }
}

/// Replay a 12.42 -> 12.15 -> 12.03 V unplug shifted by `shift_ms` relative to the 1 Hz
/// `idle_history` sampler, clicking operator disconnect at `op_ms` and feeding `replug_frame(ph)`
/// for every tick `ph = dt - onset_ms >= 0` through `duration_ms`. Returns `(cleared, attached_phase)`.
fn run_phase_shifted_replug(
    shift_ms: u64,
    op_ms: i64,
    onset_ms: i64,
    duration_ms: u64,
    mut replug_frame: impl FnMut(i64) -> (f64, u32),
    mut expect_open: impl FnMut(i64) -> bool,
    label: &str,
) -> (bool, Option<i64>) {
    let unix0 = 1_798_165_876u64;
    let mut tr = PowerTracker::new(None);
    let zero = 18_000 - shift_ms;
    let mut cleared = false;
    let mut attached_phase = None;
    for t in (0u64..=zero + onset_ms as u64 + duration_ms).step_by(50) {
        let dt = t as i64 - zero as i64;
        let ph = dt - onset_ms;
        let (v, ma) = match dt {
            ..=-10_001 => (12.42, 350),
            -10_000..=-1 => (12.15, 350),
            _ if ph < 0 => (12.03, 350),
            _ => replug_frame(ph),
        };
        let a = (ma > 0).then_some(ma as f64 / 1000.0);
        let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
        if evs
            .iter()
            .any(|e| e.kind == PowerEventKind::ChargerAttached)
        {
            attached_phase.get_or_insert(ph);
        }
        if dt == op_ms {
            if tr.operator_disconnect_block_reason_at(t).is_some() {
                break;
            }
            cleared = true;
            tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + t / 1000);
        }
        if cleared && ph >= 0 {
            let open = expect_open(ph);
            assert_eq!(
                tr.motion_block_reason_at(t).is_none(),
                open,
                "{label} shift={shift_ms} ph={ph}: wrong motion authorization"
            );
            assert_eq!(
                tr.operator_disconnect_block_reason_at(t).is_none(),
                open,
                "{label} shift={shift_ms} ph={ph}: wrong confirm authorization"
            );
        }
    }
    (cleared, attached_phase)
}

#[test]
fn phase_shifted_replug_retains_partial_recovery_and_confirms_settled_returns() {
    // Distinct alignments relative to the 1 Hz `idle_history` sampler: on-grid (0), settling
    // post-unplug samples (150/200), mid-cycle (300/400), and late-cycle (700/800/950).
    let shifts = [0u64, 50, 100, 150, 200, 300, 400, 700, 800, 950];

    // 1. Settling-sample bias after unplug (op=4 s, replug=5 s): across missing-current,
    // first-frame-current, late-frame-current, 10-frame-current, and uninterrupted-current onsets,
    // +40/+44/+50/+60 mV partial recovery preserves the veto and reattaches, while +0 mV pure-IR
    // releases immediately once current returns:
    for mode in ["missing", "first", "last_onset", "ten", "all"] {
        for delta in [0i32, 40, 44, 60] {
            for shift in shifts {
                let release_ph = if mode == "all" { 500 } else { 3_000 };
                let (cleared, attached) = run_phase_shifted_replug(
                    shift,
                    4_000,
                    5_000,
                    9_000,
                    |ph| match ph {
                        0..=499 => (
                            12.15,
                            if (mode == "first" && ph == 0)
                                || (mode == "last_onset" && ph == 450)
                                || mode == "ten"
                                || mode == "all"
                            {
                                350
                            } else {
                                0
                            },
                        ),
                        500..=2_999 if mode != "all" => (12.06, 0),
                        _ if delta == 0 => (12.03, 350),
                        _ if ph < 4_500 => (12.06, (350 + 4 * (delta - 30)) as u32),
                        _ => (12.06, 710),
                    },
                    |ph| delta == 0 && ph >= release_ph,
                    &format!("settled_replug {mode} +{delta}mV"),
                );
                assert!(cleared, "settled_replug {mode} shift={shift}: refused");
                assert_eq!(
                    attached.is_some(),
                    delta >= 40,
                    "settled_replug {mode} +{delta}mV shift={shift}: attach mismatch"
                );
            }
        }
    }

    // 2. Secondary settled baseline confirmation: a genuine +90/+100 mV loaded plateau return
    // (12.06 V @ 590/630 mA) must confirm before a later 1 s voltage dip at phase 10 s even when
    // the oldest 3-sample window contains a post-unplug settling sample:
    for mode in ["first", "missing", "all"] {
        for delta in [90i32, 100] {
            let hi_ma = (350 + 4 * (delta - 30)) as u32;
            for shift in [150u64, 200, 400] {
                let (cleared, attached) = run_phase_shifted_replug(
                    shift,
                    4_000,
                    5_000,
                    17_000,
                    |ph| match ph {
                        0..=499 => (
                            12.15,
                            if (mode == "first" && ph == 0) || mode == "all" {
                                350
                            } else {
                                0
                            },
                        ),
                        500..=2_999 if mode != "all" => (12.06, 0),
                        500..=4_499 => (12.06, 390),
                        10_000 => (12.09 - delta as f64 / 1000.0, hi_ma),
                        10_050..=10_999 => (12.12 - delta as f64 / 1000.0, hi_ma),
                        _ => (12.06, hi_ma),
                    },
                    |_| false,
                    &format!("secondary_confirm {mode} +{delta}mV"),
                );
                assert!(cleared);
                assert!(
                    attached.is_some_and(|p| p < 10_000),
                    "secondary_confirm {mode} +{delta}mV shift={shift}: late/missing confirm ({attached:?})"
                );
            }
        }
    }

    // 3. Rapid replug from the earliest accepted operator disconnect (2.15 s..3.2 s) with
    // 50/100/250 ms delays—covering both on-grid 1 Hz ticks and one-frame-after-1 Hz ticks:
    for (op_ms, delay_ms) in [
        (2_150i64, 50i64),
        (2_150, 100),
        (2_150, 250),
        (2_200, 50),
        (2_400, 50),
        (2_400, 100),
        (2_800, 50),
        (3_000, 50),
        (3_000, 100),
        (3_200, 100),
    ] {
        let onset_ms = op_ms + delay_ms;
        for mode in ["first", "missing", "all"] {
            for delta in [0i32, 40, 60] {
                let release_ph = if mode == "all" { 500 } else { 3_000 };
                for shift in shifts {
                    let (cleared, attached) = run_phase_shifted_replug(
                        shift,
                        op_ms,
                        onset_ms,
                        9_500,
                        |ph| match ph {
                            0..=499 => (
                                12.15,
                                if (mode == "first" && ph == 0) || mode == "all" {
                                    350
                                } else {
                                    0
                                },
                            ),
                            500..=2_999 if mode != "all" => (12.06, 0),
                            _ if delta == 0 => (12.03, 350),
                            _ if ph < 4_500 => (12.06, (350 + 4 * (delta - 30)) as u32),
                            _ => (12.06, 710),
                        },
                        |ph| delta == 0 && ph >= release_ph,
                        &format!("early_replug op={op_ms} delay={delay_ms} {mode} +{delta}mV"),
                    );
                    if cleared {
                        assert_eq!(
                            attached.is_some(),
                            delta >= 40,
                            "early_replug op={op_ms} delay={delay_ms} {mode} +{delta}mV shift={shift}: attach mismatch"
                        );
                    }
                }
            }
        }
    }

    // 4. Lower-edge departed plateau rapid replug (12.12 V @ 350 mA with/without 500 ms initial
    // current loss, or loaded 12.06 V @ 590 mA) from the earliest accepted disconnect onward:
    for (v_ret, ma_ret, loss_ms) in [(12.12, 350u32, 0i64), (12.12, 350, 500), (12.06, 590, 0)] {
        for op_ms in [2_150i64, 2_400, 2_600, 3_000] {
            for delay_ms in [50i64, 100, 250] {
                for shift in [0u64, 150, 200, 300, 400, 950] {
                    let (cleared, attached) = run_phase_shifted_replug(
                        shift,
                        op_ms,
                        op_ms + delay_ms,
                        9_500,
                        |ph| (v_ret, if ph < loss_ms { 0 } else { ma_ret }),
                        |_| false,
                        &format!(
                            "lower_edge v={v_ret} ma={ma_ret} loss={loss_ms} op={op_ms} delay={delay_ms}"
                        ),
                    );
                    if cleared {
                        assert!(
                            attached.is_some(),
                            "lower_edge v={v_ret} ma={ma_ret} loss={loss_ms} op={op_ms} delay={delay_ms} shift={shift}: failed to attach"
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn corroborated_non_plateau_fast_attach_holds_across_resync_and_sag() {
    let unix0 = 1_798_165_876u64;

    // 1. Corroborated non-plateau fast attachment retains suspicion and pending hold across
    // 2-frame current resynchronization while synchronized OCV stays >= +150 mV, while releasing
    // immediately on a genuine return to battery voltage:
    for name in ["normal_jump", "normal_dip", "normal_replug", "fast_ir"] {
        let mut tr = PowerTracker::new(None);
        let mut attached_at = None;
        for t in (0u64..=17_000).step_by(50) {
            let (v, a) = match t {
                0..10_000 => (11.75, Some(0.35)),
                10_000..11_000 => (12.00, Some(0.35)),
                11_000 => (12.00, None),
                11_050..11_150 => match name {
                    "normal_dip" => (11.90, Some(0.35)),
                    "normal_replug" => (11.93, Some(0.43)),
                    "fast_ir" => (11.75, Some(0.35)),
                    _ => (11.94, Some(0.35)),
                },
                _ if name == "fast_ir" => (11.75, Some(0.35)),
                _ => (12.00, Some(0.35)),
            };
            let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            if evs
                .iter()
                .any(|e| e.kind == PowerEventKind::ChargerAttached)
            {
                attached_at.get_or_insert(t);
            }
            if t == 5_000 {
                assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 5);
            }
            if t >= 10_000 {
                let expect_open = name == "fast_ir" && t >= 11_050;
                assert_eq!(
                    tr.motion_block_reason_at(t).is_none(),
                    expect_open,
                    "{name} t={t}ms: wrong motion authorization"
                );
            }
        }
        if name == "fast_ir" {
            assert_eq!(attached_at, None, "fast_ir must not attach");
        } else {
            assert_eq!(
                attached_at,
                Some(13_200),
                "{name}: fast attach timer must not reset across resync"
            );
        }
    }

    // 2. Sustained +150..+190 mV intermediate sag (1–3 s, with or without an overflow frame)
    // preserves the motion veto while keeping stronger confirmation requirements:
    for (label, sag_cv, hold_ms, with_ovf) in [
        ("ovf_15cV_1s", 15, 1_000u64, true),
        ("ovf_19cV_1s", 19, 1_000, true),
        ("ovf_19cV_3s", 19, 3_000, true),
        ("clean_19cV_1s", 19, 1_000, false),
    ] {
        let mut tr = PowerTracker::new(None);
        let mut attached = false;
        for t in (0u64..=19_000).step_by(50) {
            let v = if t < 10_000 {
                11.75
            } else if (11_050..11_050 + hold_ms).contains(&t) {
                11.75 + sag_cv as f64 / 100.0
            } else {
                12.00
            };
            let a = (!(with_ovf && t == 11_000)).then_some(0.35);
            let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            if evs
                .iter()
                .any(|e| e.kind == PowerEventKind::ChargerAttached)
            {
                attached = true;
            }
            if t == 5_000 {
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 5);
            }
            if t >= 10_000 {
                assert!(
                    tr.motion_block_reason_at(t).is_some(),
                    "{label}: dropped motion veto at t={t}ms"
                );
            }
        }
        assert!(attached, "{label}: failed to attach after sag recovery");
    }

    // 3. Lagging raw EMA jump must not commit on a genuine battery-return frame once same-frame
    // synchronized current has already cleared `attach_suspected_baseline`:
    for gain_cv in [40, 50] {
        let mut tr = PowerTracker::new(None);
        for t in (0u64..=17_050).step_by(50) {
            let v = if (10_000..13_050).contains(&t) {
                11.75 + gain_cv as f64 / 100.0
            } else {
                11.75
            };
            let a = (t != 13_000).then_some(0.35);
            let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            assert!(
                !evs.iter()
                    .any(|e| e.kind == PowerEventKind::ChargerAttached),
                "return +{gain_cv}cV: false ChargerAttached at t={t}ms"
            );
            if t == 5_000 {
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 5);
            }
            if t >= 13_050 {
                assert!(
                    tr.motion_block_reason_at(t).is_none(),
                    "return +{gain_cv}cV: failed to release on battery return at t={t}ms"
                );
            }
        }
    }
}

#[test]
fn repeated_current_dropouts_preserve_pending_medium_attach() {
    let unix0 = 1_798_165_876u64;

    // Repeated current dropouts separated by 3 synchronized frames while a competing slope or
    // high-voltage pulse is present must not overwrite an already-supported `AttachMedium` veto:
    for name in ["cv_peak", "float_peak", "cv_flip2", "float_high_pulse"] {
        let mut tr = PowerTracker::new(None);
        let is_float = name.starts_with("float");
        let (start_veto, base) = if is_float {
            (605_000u64, 608_000u64)
        } else {
            (300_000u64, 308_000u64)
        };
        let mut attached_at = None;
        for t in (0u64..=base + 14_000).step_by(50) {
            let dt = t as i64 - base as i64;
            let v0 = if is_float {
                12.20
            } else {
                11.95 + (t / 50_000).min(5) as f64 * 0.01
            };
            let (dv, di, miss) = match name {
                "cv_flip2" => {
                    let dv = if dt < 0 {
                        0.0
                    } else if dt < 500 {
                        -0.06
                    } else {
                        0.06
                    };
                    let miss = (0..500).contains(&dt) || dt == 700;
                    (dv, -4.0 * dv, miss)
                }
                "float_high_pulse" => {
                    let dv = if (0..650).contains(&dt) { 0.16 } else { 0.0 };
                    let miss = (0..500).contains(&dt) || (650..1_200).contains(&dt);
                    (dv, 0.0, miss)
                }
                _ => {
                    let dv = if (0..650).contains(&dt) { 0.06 } else { 0.0 };
                    let miss = (0..500).contains(&dt) || dt == 650;
                    (dv, 0.0, miss)
                }
            };
            let v = v0 + dv;
            let i = 0.59 + di;
            let a = (!miss).then_some(i);
            let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            if evs
                .iter()
                .any(|e| e.kind == PowerEventKind::ChargerAttached)
            {
                assert!(
                    tr.has_fresh_bus_current(),
                    "{name}: attached without current"
                );
                attached_at.get_or_insert(t);
            }
            if t == 5_000 {
                assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + 5);
            }
            if t >= start_veto {
                assert!(
                    tr.motion_block_reason_at(t).is_some()
                        && tr.operator_disconnect_block_reason_at(t).is_some(),
                    "{name}: lost AttachMedium veto at t={t}ms"
                );
            }
        }
        assert!(
            attached_at.is_some(),
            "{name}: failed to confirm AttachMedium"
        );
        assert_eq!(tr.snapshot().tether_state, TetherState::Connected, "{name}");
    }
}

#[test]
fn secondary_only_corroboration_enforces_its_own_confirmation_age() {
    let unix0 = 1_798_165_876u64;

    // When the primary baseline (12.06 V, p2 = 21 s) is older than the secondary settled baseline
    // (12.03 V, sp2 = 26 s), a missing-current onset frame followed by 12.12 V (satisfying
    // secondary only) must not borrow primary's age to commit early or latch on a 3.5 s pulse,
    // while a strong 12.15 V return corroborating primary still confirms on primary's schedule:
    for mode in ["sustained_secondary", "pulse_3500ms", "strong_primary"] {
        let mut tr = PowerTracker::new(None);
        let mut attached_ms = None;
        for t in (0u64..=36_000).step_by(50) {
            let (v, ma) = match t {
                0..=7_999 => (12.42, 350),
                8_000..=17_999 => (12.15, 350),
                18_000..=22_999 => (12.06, 350),
                23_000..=26_000 => (12.03, 350),
                26_050 => (12.15, 0),
                26_100..=29_550 if mode == "pulse_3500ms" => (12.12, 350),
                29_600..=36_000 if mode == "pulse_3500ms" => (12.03, 350),
                _ if mode == "strong_primary" => (12.15, 350),
                _ => (12.12, 350),
            };
            let a = (ma > 0).then_some(ma as f64 / 1000.0);
            let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, a, a.map(|x| x * v));
            if evs
                .iter()
                .any(|e| e.kind == PowerEventKind::ChargerAttached)
            {
                attached_ms.get_or_insert(t);
            }
            if t == 26_000 {
                assert!(tr.operator_disconnect_block_reason_at(t).is_none());
                tr.set_tether_state(TetherState::Disconnected, "operator", t, unix0 + t / 1000);
            }
            if t >= 26_050 && (mode != "pulse_3500ms" || t <= 29_550) {
                assert!(
                    tr.motion_block_reason_at(t).is_some(),
                    "secondary_age {mode} t={t}: opened motion"
                );
            }
        }
        match mode {
            "sustained_secondary" => assert!(
                attached_ms.is_some_and(|ms| ms >= 33_000),
                "secondary_age sustained_secondary committed too early: {attached_ms:?}"
            ),
            "pulse_3500ms" => {
                assert_eq!(
                    attached_ms, None,
                    "secondary_age pulse_3500ms falsely latched charging"
                );
                assert_eq!(tr.snapshot().state, PowerState::Discharging);
            }
            "strong_primary" => assert!(
                attached_ms.is_some_and(|ms| ms < 30_000),
                "secondary_age strong_primary delayed primary confirmation: {attached_ms:?}"
            ),
            _ => unreachable!(),
        }
    }
}

#[test]
fn standby_1231v_float_and_gradual_awake_unplug_clear_without_breaking_plugged_locks() {
    let unix0 = STANDBY_TEST_UNIX0;

    // 1. Real hardware trace (both Charging and Full): low-power standby float at 12.31 V @ 0.20 A
    //    -> wake + unplug where a 100%-charged 3S pack starts at 12.18 V @ 0.47 A and gradually
    //    discharges over >3 min down to 12.08 V @ 0.47 A (OCV 12.1975 V < 12.2325 V, above the
    //    12.17 V standby floor). Both Confirm Unplugged and medium auto-detach must succeed from
    //    Charging AND Full once awake OCV drops >= 0.06 V over >= 180 s and clears the quantized
    //    12.12 V ramp step by >= 0.03 V.
    for (standby_end_ms, expect_full, label) in
        [(675_000u64, false, "charging"), (975_000u64, true, "full")]
    {
        let mut tr = PowerTracker::new(None);
        tr.observe_with_bus(0, unix0, 12.23, true, Some(0.46), Some(12.23 * 0.46));
        feed_const_bus(&mut tr, 0, 360_000, 1_000, 12.23, Some(0.46));
        tr.set_low_power_standby(true, 360_050);
        feed_const_bus(
            &mut tr,
            360_000,
            standby_end_ms - 15_000,
            1_000,
            12.31,
            Some(0.20),
        );
        feed_const_bus(
            &mut tr,
            standby_end_ms - 15_000,
            standby_end_ms,
            50,
            12.31,
            Some(0.20),
        );
        assert_eq!(
            tr.snapshot().state,
            if expect_full {
                PowerState::Full
            } else {
                PowerState::Charging
            },
            "{label}"
        );

        let wake = standby_end_ms + 50;
        tr.set_low_power_standby(false, wake);
        assert!(
            tr.standby_wake.is_some(),
            "{label}: real 12.31 V standby float (< 12.35 V CV) must capture Pending"
        );
        // Gradual discharge over 4 minutes: 12.18 V -> 12.08 V @ 0.47 A (5.7 W).
        let mut detached_at = None;
        let mut confirm_ok_at = None;
        for t in (wake..=wake + 250_000).step_by(50) {
            let elapsed_s = (t - wake) as f64 / 1000.0;
            let v = (12.18 - 0.10 * (elapsed_s / 210.0).min(1.0)).max(12.08);
            let v_q = (v * 100.0).round() / 100.0;
            let evs =
                tr.observe_with_bus(t, unix0 + t / 1000, v_q, true, Some(0.47), Some(v_q * 0.47));
            if confirm_ok_at.is_none()
                && tr.snapshot().state.is_on_charger()
                && tr.operator_disconnect_block_reason_at(t).is_none()
            {
                confirm_ok_at = Some(t - wake);
            }
            if detached_at.is_none()
                && evs
                    .iter()
                    .any(|e| e.kind == PowerEventKind::ChargerDetached)
            {
                detached_at = Some(t - wake);
            }
        }
        assert!(
            confirm_ok_at.is_some_and(|dt| dt <= 220_000),
            "{label}: expected Confirm Unplugged to unlock after >=180s awake discharge below 12.12V, got {confirm_ok_at:?}"
        );
        assert!(
            detached_at.is_some_and(|dt| dt <= 240_000),
            "{label}: expected medium auto-detach after >=180s awake discharge below 12.12V, got {detached_at:?}"
        );
        assert_eq!(tr.snapshot().state, PowerState::Discharging, "{label}");
    }

    // 2. Immediate wake + unplug from 12.31 V standby float directly to 12.07 V @ 0.50 A
    //    unlocks Confirm Unplugged within 4 s via standby-wake relaxation.
    let mut fast = PowerTracker::new(None);
    fast.observe_with_bus(0, unix0, 12.23, true, Some(0.46), Some(12.23 * 0.46));
    feed_const_bus(&mut fast, 0, 360_000, 1_000, 12.23, Some(0.46));
    fast.set_low_power_standby(true, 360_050);
    feed_const_bus(&mut fast, 360_000, 660_000, 1_000, 12.31, Some(0.20));
    feed_const_bus(&mut fast, 660_000, 675_000, 50, 12.31, Some(0.20));
    assert_eq!(fast.snapshot().state, PowerState::Charging);
    fast.set_low_power_standby(false, 675_050);
    feed_const_bus(&mut fast, 675_000, 679_000, 50, 12.07, Some(0.50));
    assert!(
        fast.operator_disconnect_block_reason_at(679_000).is_none(),
        "immediate wake+unplug from 12.31 V standby float must unlock Confirm Unplugged: {:?}",
        fast.operator_disconnect_block_reason_at(679_000)
    );

    // 3. Negative controls:
    //    (a) Staying plugged in awake after standby at low-float 12.06 V @ 0.59 A (ΔOCV = 0
    //        across the entire 5-minute awake dwell) MUST stay locked on every frame.
    let mut ctrl = PowerTracker::new(None);
    ctrl.observe_with_bus(0, unix0, 12.09, true, Some(0.46), Some(12.09 * 0.46));
    feed_const_bus(&mut ctrl, 0, 360_000, 1_000, 12.09, Some(0.46));
    ctrl.set_low_power_standby(true, 360_050);
    feed_const_bus(&mut ctrl, 360_000, 660_000, 1_000, 12.12, Some(0.35));
    feed_const_bus(&mut ctrl, 660_000, 675_000, 50, 12.12, Some(0.35));
    assert_eq!(ctrl.snapshot().state, PowerState::Charging);
    ctrl.set_low_power_standby(false, 675_050);
    for t in (675_050u64..=980_000).step_by(50) {
        let evs = ctrl.observe_with_bus(
            t,
            unix0 + t / 1000,
            12.06,
            true,
            Some(0.59),
            Some(12.06 * 0.59),
        );
        assert_frame_plugged_locked(&ctrl, &evs, t, "long_awake_still_plugged_ir_sag");
    }

    //    (b) Sub-CV taper (12.34 V -> settled 12.12 V float) followed by a camera IR sag with
    //        10 mV ADC noise (12.05 V @ 0.69 A, OCV 12.2225 V < 12.2325 V) for >3 min MUST stay
    //        locked because OCV dropped only 10 mV below the settled float plateau (< 30 mV).
    let mut taper = PowerTracker::new(None);
    taper.observe_with_bus(0, unix0, 12.42, true, Some(0.45), Some(12.42 * 0.45));
    feed_const_bus(&mut taper, 0, 10_000, 50, 12.42, Some(0.45));
    assert_eq!(taper.snapshot().state, PowerState::Charging);
    feed_const_bus(&mut taper, 10_000, 30_000, 50, 12.34, Some(0.45));
    feed_const_bus(&mut taper, 30_000, 60_000, 50, 12.12, Some(0.45));
    for t in (60_050u64..=270_000).step_by(50) {
        let evs = taper.observe_with_bus(
            t,
            unix0 + t / 1000,
            12.05,
            true,
            Some(0.69),
            Some(12.05 * 0.69),
        );
        assert_frame_plugged_locked(&taper, &evs, t, "sub_cv_taper_settled_float_camera_sag");
    }
}

#[test]
fn charging_soc_anchors_overpotential_without_plugin_jump_and_slews_realistically() {
    // 1. Round-trip inverse OCV lookup across the entire 3S curve.
    for v in [10.30, 10.53, 10.93, 11.11, 11.485, 11.75, 12.14, 12.31] {
        let soc = estimate_soc_from_ocv(v);
        let roundtrip_v = estimate_ocv_from_soc(soc);
        assert!(
            (roundtrip_v - v).abs() < 1e-6,
            "OCV round-trip mismatch at {v} V: soc={soc}, back={roundtrip_v}"
        );
    }
    assert_eq!(estimate_ocv_from_soc(f64::NAN), 10.30);
    assert_eq!(estimate_ocv_from_soc(-5.0), 10.30);
    assert_eq!(estimate_ocv_from_soc(120.0), 12.31);

    // 2. Real-world standby plug-in: 11.39 V @ 0.38 A (~57% SoC on empirical Molicel P28A curve)
    //    jumps +0.37 V to 11.76 V, then experiences a wake-up load sag and polarization rise.
    let unix0 = 1_798_674_000u64;
    let mut tr = PowerTracker::new(None);
    tr.observe_with_bus(0, unix0, 11.39, true, Some(0.38), Some(4.33));
    for t in (50u64..=10_000).step_by(50) {
        tr.observe_with_bus(t, unix0 + t / 1000, 11.39, true, Some(0.38), Some(4.33));
    }
    let pre_soc = tr.snapshot().soc_pct;
    assert!(
        (55.0..=59.0).contains(&pre_soc),
        "expected ~57% SoC at 11.39V/0.38A, got {pre_soc}"
    );

    // Plug in charger: +0.37 V jump to 11.76 V for 10 s (covers 4 s debounce + attach commit).
    let mut saw_attach = false;
    for t in (10_050u64..=20_000).step_by(50) {
        let evs = tr.observe_with_bus(t, unix0 + t / 1000, 11.76, true, Some(0.38), Some(4.47));
        if evs
            .iter()
            .any(|e| e.kind == PowerEventKind::ChargerAttached)
        {
            saw_attach = true;
            let attach_soc = tr.snapshot().soc_pct;
            assert!(
                (attach_soc - pre_soc).abs() <= 0.3,
                "SoC must not jump on charger attach: pre={pre_soc}, at_attach={attach_soc}"
            );
        }
        assert!(
            (tr.snapshot().soc_pct - pre_soc).abs() <= 0.5,
            "SoC drifted during plug-in at t={t}ms: pre={pre_soc}, cur={}",
            tr.snapshot().soc_pct
        );
    }
    assert!(saw_attach, "expected ChargerAttached on +0.37 V jump");
    assert_eq!(tr.snapshot().state, PowerState::Charging);

    // Waking USB load increases draw to 7.0 W and sags bus voltage slightly to 11.68 V:
    // SoC must not dip backward while charging.
    let before_wake_soc = tr.snapshot().soc_pct;
    for t in (20_050u64..=25_000).step_by(50) {
        tr.observe_with_bus(t, unix0 + t / 1000, 11.68, true, Some(0.60), Some(7.00));
        assert!(
            tr.snapshot().soc_pct >= before_wake_soc - 0.1,
            "SoC dipped on wake-up load while charging: {before_wake_soc} -> {}",
            tr.snapshot().soc_pct
        );
    }

    // Polarization climbs to 11.84 V over the next 60 s: rate limiter keeps climb <= ~1.5%/min.
    for t in (25_050u64..=85_000).step_by(50) {
        tr.observe_with_bus(t, unix0 + t / 1000, 11.84, true, Some(0.38), Some(4.50));
    }
    let after_1m_soc = tr.snapshot().soc_pct;
    assert!(
        after_1m_soc >= pre_soc && after_1m_soc <= pre_soc + 2.0,
        "1 min of charging should climb <=2%, not jump to ~70%: pre={pre_soc}, after_1m={after_1m_soc}"
    );

    // 45 minutes of CC/CV climb from 11.84 V -> 12.42 V reaches high SoC smoothly, capped <= 99%
    // until PowerState::Full confirms.
    let mut t = 85_000u64;
    let total_steps = 45 * 60u64; // 1 Hz steps over 45 min
    for i in 1..=total_steps {
        t += 1_000;
        let frac = i as f64 / total_steps as f64;
        let v = 11.84 + (12.42 - 11.84) * frac;
        tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.38), Some(v * 0.38));
    }
    let cc_cv_soc = tr.snapshot().soc_pct;
    assert!(
        (85.0..=99.0).contains(&cc_cv_soc),
        "expected realistic high SoC (85..=99%) after 45m charge to 12.42V, got {cc_cv_soc}"
    );

    // Steady at 12.52 V for 4 minutes confirms PowerState::Full and glides smoothly to 100%.
    let mut saw_full = false;
    for _ in 0..240u64 {
        t += 1_000;
        let evs = tr.observe_with_bus(t, unix0 + t / 1000, 12.52, true, Some(0.35), Some(4.38));
        saw_full |= evs.iter().any(|e| e.kind == PowerEventKind::ChargeFull);
    }
    assert!(saw_full, "expected ChargeFull after steady 12.52 V hold");
    assert_eq!(tr.snapshot().state, PowerState::Full);
    assert!(
        tr.snapshot().soc_pct >= 99.5,
        "expected Full to converge smoothly to ~100%, got {}",
        tr.snapshot().soc_pct
    );

    // 3. Short charge + unplug continuity: plug in at ~57%, charge 1 min, unplug to 11.42 V @ 0.38 A.
    let mut cycle = PowerTracker::new(None);
    cycle.observe_with_bus(0, unix0, 11.39, true, Some(0.38), Some(4.33));
    for s in (50u64..=10_000).step_by(50) {
        cycle.observe_with_bus(s, unix0 + s / 1000, 11.39, true, Some(0.38), Some(4.33));
    }
    for s in (10_050u64..=70_000).step_by(50) {
        cycle.observe_with_bus(s, unix0 + s / 1000, 11.82, true, Some(0.38), Some(4.49));
    }
    assert_eq!(cycle.snapshot().state, PowerState::Charging);
    let pre_unplug_soc = cycle.snapshot().soc_pct;
    assert!(
        (56.0..=60.0).contains(&pre_unplug_soc),
        "got {pre_unplug_soc}"
    );
    for s in (70_050u64..=80_000).step_by(50) {
        cycle.observe_with_bus(s, unix0 + s / 1000, 11.42, true, Some(0.38), Some(4.34));
    }
    assert_eq!(cycle.snapshot().state, PowerState::Discharging);
    assert!(
        (cycle.snapshot().soc_pct - pre_unplug_soc).abs() <= 2.5,
        "unplug should remain continuous: pre_unplug={pre_unplug_soc}, post_unplug={}",
        cycle.snapshot().soc_pct
    );

    // 4. Cold boot already charging at 12.40 V subtracts default overpotential (not snapped to 100%)
    //    and preserves persisted SoC across quick restart while charging; cold boot at 12.34 V
    //    (below CHARGER_HIGH_V) retains 100% when climbing onto charger without pulling downward.
    let mut cold = PowerTracker::new(None);
    cold.observe_with_bus(0, unix0, 12.40, true, Some(0.45), Some(5.58));
    assert_eq!(cold.snapshot().state, PowerState::Charging);
    assert!(
        (85.0..=98.5).contains(&cold.snapshot().soc_pct),
        "cold boot charging at 12.40V should subtract overpotential, got {}",
        cold.snapshot().soc_pct
    );

    let mut near_full = PowerTracker::new(None);
    near_full.observe_with_bus(0, unix0, 12.34, true, Some(0.45), Some(5.55));
    assert_eq!(near_full.snapshot().soc_pct, 100.0);
    for s in (50u64..=12_000).step_by(50) {
        near_full.observe_with_bus(s, unix0 + s / 1000, 12.40, true, Some(0.45), Some(5.58));
    }
    assert_eq!(near_full.snapshot().state, PowerState::Charging);
    assert_eq!(
        near_full.snapshot().soc_pct,
        100.0,
        "pre-Full 99% ceiling caps upward climb only and must not pull an existing 100% down"
    );

    let dir = std::env::temp_dir().join(format!("mouse-chg-persist-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    let state_path = dir.join("power_state.json");
    let persisted = PersistedPowerState {
        version: 2,
        saved_unix_s: unix0,
        soc_pct: 86.0,
        usable_wh: USABLE_PACK_WH,
        soc_calibrated: false,
        last_v_volts: 12.40,
        last_state: PowerState::Charging,
        cycle_wh: 0.5,
        cycle_ah: 0.04,
        cycle_duration_s: 300,
        cycle_start_v: 11.80,
        full_start_anchor: false,
        calib_eligible: false,
        calib_discharge_wh: 0.0,
        calib_start_v: 0.0,
        charging_estimator_active: true,
        charge_overpotential_v: 0.28,
        charge_anchor_v: 12.40,
        charge_alert_latched: false,
        charge_alert_latched_soc_pct: None,
    };
    fs::write(&state_path, serde_json::to_vec(&persisted).unwrap()).unwrap();
    let mut warm = PowerTracker::with_config(None, Some(state_path), 0);
    warm.observe_with_bus(0, unix0 + 15, 12.40, true, Some(0.45), Some(5.58));
    assert_eq!(warm.snapshot().state, PowerState::Charging);
    assert!(
        (warm.snapshot().soc_pct - 86.0).abs() <= 0.2,
        "warm restart while charging must preserve persisted SoC, got {}",
        warm.snapshot().soc_pct
    );
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn warm_restart_below_high_v_preserves_charging_soc_and_clears_on_unplug() {
    let dir = std::env::temp_dir().join(format!("mouse-warm-chg-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    let state_path = dir.join("power_state.json");
    let unix0 = 1_798_675_000u64;

    // 1. Charge attach at 11.39 V -> 11.76 V @ 0.38 A (~57% SoC) and save state.
    let mut tr = PowerTracker::with_config(None, Some(state_path.clone()), 0);
    tr.observe_with_bus(0, unix0, 11.39, true, Some(0.38), Some(4.33));
    for t in (50u64..=10_000).step_by(50) {
        tr.observe_with_bus(t, unix0 + t / 1000, 11.39, true, Some(0.38), Some(4.33));
    }
    for t in (10_050u64..=20_000).step_by(50) {
        tr.observe_with_bus(t, unix0 + t / 1000, 11.76, true, Some(0.38), Some(4.47));
    }
    assert_eq!(tr.snapshot().state, PowerState::Charging);
    let before_restart_soc = tr.snapshot().soc_pct;
    assert!(
        (55.0..=59.0).contains(&before_restart_soc),
        "got {before_restart_soc}"
    );
    tr.save_state();

    // 2. Three consecutive warm restarts at unchanged 11.76 V / 0.38 A must keep tether safe
    //    (Unknown) AND hold SoC anchored without climbing toward the elevated raw OCV.
    let mut now_unix = unix0 + 25;
    for restart_idx in 1..=3u64 {
        let mut restarted = PowerTracker::with_config(None, Some(state_path.clone()), 0);
        restarted.observe_with_bus(0, now_unix, 11.76, true, Some(0.38), Some(4.47));
        assert_eq!(
            restarted.snapshot().tether_state,
            TetherState::Unknown,
            "restart #{restart_idx}: motion safety must keep tether Unknown below 12.35V"
        );
        assert!(
            (restarted.snapshot().soc_pct - before_restart_soc).abs() <= 0.3,
            "restart #{restart_idx}: SoC jumped from {before_restart_soc} to {}",
            restarted.snapshot().soc_pct
        );
        for t in (50u64..=5_000).step_by(50) {
            restarted.observe_with_bus(t, now_unix + t / 1000, 11.76, true, Some(0.38), Some(4.47));
        }
        assert!(
            (restarted.snapshot().soc_pct - before_restart_soc).abs() <= 0.3,
            "restart #{restart_idx}: SoC drifted during 5s steady hold: {}",
            restarted.snapshot().soc_pct
        );
        restarted.save_state();
        now_unix += 10;
    }

    // 3. Running 10 minutes uninterrupted at flat 11.76 V after warm restart must also hold flat.
    let mut long_run = PowerTracker::with_config(None, Some(state_path.clone()), 0);
    long_run.observe_with_bus(0, now_unix, 11.76, true, Some(0.38), Some(4.47));
    for s in 1..=600u64 {
        long_run.observe_with_bus(s * 1_000, now_unix + s, 11.76, true, Some(0.38), Some(4.47));
    }
    assert!(
        (long_run.snapshot().soc_pct - before_restart_soc).abs() <= 0.5,
        "10m flat post-restart drifted from {before_restart_soc} to {}",
        long_run.snapshot().soc_pct
    );

    // 4. Unplugging after warm restart (11.76 -> 11.00 V @ 0.50 A, OCV 11.125 V ≈ 40.6% SoC)
    //    clears the restored anchor and tracks real discharge downward cleanly.
    let mut t = 600_000u64;
    for _ in 0..120u64 {
        t += 1_000;
        long_run.observe_with_bus(t, now_unix + t / 1000, 11.00, true, Some(0.50), Some(5.50));
    }
    assert!(
        long_run.snapshot().soc_pct < 43.0,
        "unplugging after warm restart must clear charging anchor and track downward, got {}",
        long_run.snapshot().soc_pct
    );

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn missing_current_and_falling_voltage_never_freeze_soc_and_load_cycles_stay_unbiased() {
    let unix0 = 1_798_676_000u64;

    // 1. B3a: AttachMedium paused by missing current while voltage falls to critical 10.09 V
    //    must NOT freeze SoC at high percentage.
    let mut med = PowerTracker::new(None);
    med.observe_with_bus(0, unix0, 12.02, true, Some(0.50), Some(6.01));
    for s in 1..=308u64 {
        let v = if s < 300 { 12.02 } else { 12.10 };
        med.observe_with_bus(s * 1_000, unix0 + s, v, true, Some(0.50), Some(v * 0.50));
    }
    // Current drops out at 308 s and pack discharges steadily down to 10.09 V.
    let mut t = 308_000u64;
    for step in 1..=201u64 {
        t += 1_000;
        let v = (12.10 - step as f64 * 0.01).max(10.09);
        med.observe_with_bus(t, unix0 + t / 1000, v, true, None, None);
    }
    for _ in 0..60u64 {
        t += 1_000;
        med.observe_with_bus(t, unix0 + t / 1000, 10.09, true, None, None);
    }
    assert!(
        med.snapshot().soc_pct < 10.0,
        "missing current during AttachMedium must not freeze SoC through critical discharge, got {}",
        med.snapshot().soc_pct
    );
    assert!(
        med.snapshot().remaining_minutes.is_none_or(|m| m < 20.0),
        "remaining_minutes must reflect critical discharge, got {:?}",
        med.snapshot().remaining_minutes
    );

    // 2. B3b: Confirmed Charging + prolonged current loss + slow voltage decline (-0.01 V / 30 s)
    //    to 10.09 V must pull SoC down out of latched 47% into low/critical range.
    let mut latched = PowerTracker::new(None);
    latched.observe_with_bus(0, unix0, 11.39, true, Some(0.38), Some(4.33));
    for ms in (50u64..=10_000).step_by(50) {
        latched.observe_with_bus(ms, unix0 + ms / 1000, 11.39, true, Some(0.38), Some(4.33));
    }
    for ms in (10_050u64..=20_000).step_by(50) {
        latched.observe_with_bus(ms, unix0 + ms / 1000, 11.76, true, Some(0.38), Some(4.47));
    }
    assert_eq!(latched.snapshot().state, PowerState::Charging);
    let mut lt = 20_000u64;
    let mut v = 11.76_f64;
    while v > 10.09 {
        v = (v - 0.01).max(10.09);
        for _ in 0..30u64 {
            lt += 1_000;
            latched.observe_with_bus(lt, unix0 + lt / 1000, v, true, None, None);
        }
    }
    for _ in 0..60u64 {
        lt += 1_000;
        latched.observe_with_bus(lt, unix0 + lt / 1000, 10.09, true, None, None);
    }
    assert!(
        latched.snapshot().soc_pct < 10.0,
        "confirmed Charging with missing current and falling voltage to 10.09V must not stay stuck at 47%, got {}",
        latched.snapshot().soc_pct
    );

    // 3. B4: Repeated alternating constant-OCV load cycles (11.40V@0.50A for 4s <-> 11.13V@1.58A
    //    for 2s, both OCV 11.525V) must stay unbiased and cadence-independent across 20Hz and 1Hz.
    let run_load_cycles = |step_ms: u64| -> (f64, f64) {
        let mut tr = PowerTracker::new(None);
        tr.observe_with_bus(0, unix0, 11.40, true, Some(0.50), Some(11.40 * 0.50));
        tr.set_tether_state(TetherState::Disconnected, "operator", 0, unix0);
        let init_soc = tr.snapshot().soc_pct;
        let mut ms = 0u64;
        for _ in 0..10 {
            let phase1_end = ms + 4_000;
            while ms < phase1_end {
                ms += step_ms;
                tr.observe_with_bus(
                    ms,
                    unix0 + ms / 1000,
                    11.40,
                    true,
                    Some(0.50),
                    Some(11.40 * 0.50),
                );
            }
            let phase2_end = ms + 2_000;
            while ms < phase2_end {
                ms += step_ms;
                tr.observe_with_bus(
                    ms,
                    unix0 + ms / 1000,
                    11.13,
                    true,
                    Some(1.58),
                    Some(11.13 * 1.58),
                );
            }
        }
        (init_soc, tr.snapshot().soc_pct)
    };
    let (init_20hz, end_20hz) = run_load_cycles(50);
    let (init_1hz, end_1hz) = run_load_cycles(1_000);
    assert!(
        (end_20hz - init_20hz).abs() <= 1.5,
        "20Hz alternating constant-OCV cycles biased SoC: {init_20hz} -> {end_20hz}"
    );
    assert!(
        (end_1hz - init_1hz).abs() <= 1.5,
        "1Hz alternating constant-OCV cycles biased SoC: {init_1hz} -> {end_1hz}"
    );
    assert!(
        (end_20hz - end_1hz).abs() <= 0.6,
        "20Hz vs 1Hz cadence mismatch: 20Hz={end_20hz}, 1Hz={end_1hz}"
    );

    // 4. N3: Telemetry outage during Full confirmation hold must reset the hold timer and never
    //    award retroactive 6%/min Full convergence credit across the gap.
    let mut gap_tr = PowerTracker::new(None);
    gap_tr.observe_with_bus(0, unix0, 11.39, true, Some(0.38), Some(4.33));
    for ms in (50u64..=10_000).step_by(50) {
        gap_tr.observe_with_bus(ms, unix0 + ms / 1000, 11.39, true, Some(0.38), Some(4.33));
    }
    let mut gt = 10_000u64;
    for i in 1..=1800u64 {
        gt += 1_000;
        let v = 11.76 + (12.52 - 11.76) * (i as f64 / 1800.0);
        gap_tr.observe_with_bus(gt, unix0 + gt / 1000, v, true, Some(0.38), Some(v * 0.38));
    }
    // Hold 25 s at 12.52 V (well short of FULL_HOLD_MS = 120 s).
    for _ in 0..25u64 {
        gt += 1_000;
        gap_tr.observe_with_bus(gt, unix0 + gt / 1000, 12.52, true, Some(0.35), Some(4.38));
    }
    assert_eq!(gap_tr.snapshot().state, PowerState::Charging);
    let pre_gap_soc = gap_tr.snapshot().soc_pct;
    // 120 s telemetry outage, then returning sample at 12.52 V.
    gt += 120_000;
    let evs = gap_tr.observe_with_bus(gt, unix0 + gt / 1000, 12.52, true, Some(0.35), Some(4.38));
    assert!(
        !evs.iter().any(|e| e.kind == PowerEventKind::ChargeFull),
        "telemetry outage must reset Full hold timer instead of committing ChargeFull immediately"
    );
    assert_eq!(gap_tr.snapshot().state, PowerState::Charging);
    assert!(
        gap_tr.snapshot().soc_pct - pre_gap_soc <= 2.6,
        "outage must not receive retroactive Full convergence credit: {pre_gap_soc} -> {}",
        gap_tr.snapshot().soc_pct
    );
}

#[test]
fn charge_target_alert_fires_once_persists_across_warm_restart_clears_on_detach_and_respects_config()
 {
    let unix0 = 1_799_800_000u64;
    let dir = std::env::temp_dir().join(format!(
        "mouse-charge-alert-test-{}-{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    std::fs::create_dir_all(&dir).unwrap();
    let log_path = dir.join("power.jsonl");
    let state_path = dir.join("power-state.json");

    // 1. Climb on charger from 11.39 V (~47%) past 90% -> fires ChargeTargetReached ONCE.
    let mut tr = PowerTracker::with_config(Some(log_path.clone()), Some(state_path.clone()), 0);
    tr.set_charge_alert_soc_pct(Some(90.0));
    tr.observe_with_bus(0, unix0, 11.39, true, Some(0.38), Some(4.33));
    for ms in (50u64..=10_000).step_by(50) {
        tr.observe_with_bus(ms, unix0 + ms / 1000, 11.39, true, Some(0.38), Some(4.33));
    }
    let mut t = 10_000u64;
    let mut alert_events = 0usize;
    let mut last_v = 11.76_f64;
    for i in 1..=2400u64 {
        t += 1_000;
        let v = (11.76 + (12.52 - 11.76) * (i as f64 / 2400.0)).min(12.52);
        last_v = v;
        let evs = tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.38), Some(v * 0.38));
        alert_events += evs
            .iter()
            .filter(|e| e.kind == PowerEventKind::ChargeTargetReached)
            .count();
    }
    // Hold at 12.52 V through Full confirmation: must NOT re-fire ChargeTargetReached.
    for _ in 0..160u64 {
        t += 1_000;
        let evs = tr.observe_with_bus(t, unix0 + t / 1000, 12.52, true, Some(0.35), Some(4.38));
        alert_events += evs
            .iter()
            .filter(|e| e.kind == PowerEventKind::ChargeTargetReached)
            .count();
    }
    assert_eq!(
        alert_events, 1,
        "ChargeTargetReached must fire once per cycle"
    );
    assert!(tr.snapshot().charge_alert_reached);
    assert_eq!(tr.snapshot().charge_alert_soc_pct, Some(90.0));
    tr.save_state();

    // 2. B2: Real state-file persistence on a stationary 12.23 V float plateau across warm
    //    restart must preserve the latch even when post-restart telemetry confirms Charging
    //    via `reset_cycle()` (never firing ChargeTargetReached a second time).
    let float_state = dir.join("float-state.json");
    let mut fl = PowerTracker::with_config(None, Some(float_state.clone()), 0);
    fl.set_charge_alert_soc_pct(Some(90.0));
    let mut fl_alerts = 0usize;
    let mut ft = 0u64;
    for _ in 0..=1050u64 {
        let evs = fl.observe_with_bus(ft, unix0 + ft / 1000, 12.23, true, Some(0.45), Some(5.50));
        fl_alerts += evs
            .iter()
            .filter(|e| e.kind == PowerEventKind::ChargeTargetReached)
            .count();
        ft += 1_000;
    }
    assert_eq!(fl_alerts, 1, "stationary 12.23 V float must fire once");
    assert!(fl.snapshot().charge_alert_reached);
    fl.save_state();

    let mut fl_warm = PowerTracker::with_config(None, Some(float_state.clone()), 0);
    fl_warm.set_charge_alert_soc_pct(Some(90.0));
    let mut fl_warm_alerts = 0usize;
    for step in 0..=700u64 {
        let evs = fl_warm.observe_with_bus(
            step * 1_000,
            unix0 + ft / 1000 + 5 + step,
            12.23,
            true,
            Some(0.45),
            Some(5.50),
        );
        fl_warm_alerts += evs
            .iter()
            .filter(|e| e.kind == PowerEventKind::ChargeTargetReached)
            .count();
    }
    assert_eq!(
        fl_warm_alerts, 0,
        "warm restart on persisted float state must not fire ChargeTargetReached a second time"
    );
    assert!(fl_warm.snapshot().charge_alert_reached);

    // 3. N7: Raising the configured target across a warm restart (90% -> 100% while at 95.8%)
    //    must NOT inherit the 90% latch; it re-arms cleanly until 100%.
    let raised_state = dir.join("raised-state.json");
    let persisted_90 = PersistedPowerState {
        version: 1,
        saved_unix_s: unix0 + 100,
        soc_pct: 95.8,
        usable_wh: 29.0,
        soc_calibrated: false,
        last_v_volts: 12.30,
        last_state: PowerState::Charging,
        cycle_wh: 2.0,
        cycle_ah: 0.16,
        cycle_duration_s: 600,
        cycle_start_v: 11.80,
        full_start_anchor: false,
        calib_eligible: false,
        calib_discharge_wh: 0.0,
        calib_start_v: 0.0,
        charging_estimator_active: true,
        charge_overpotential_v: 0.25,
        charge_anchor_v: 12.30,
        charge_alert_latched: true,
        charge_alert_latched_soc_pct: Some(90.0),
    };
    std::fs::write(&raised_state, serde_json::to_vec(&persisted_90).unwrap()).unwrap();
    let mut raised = PowerTracker::with_config(None, Some(raised_state), 0);
    raised.set_charge_alert_soc_pct(Some(100.0));
    raised.observe_with_bus(0, unix0 + 110, 12.30, true, Some(0.45), Some(5.53));
    assert!(
        !raised.snapshot().charge_alert_reached,
        "raising target 90% -> 100% at 95.8% must not inherit old 90% latch"
    );

    // 4. Warm restart with alert disabled (`None`) must expose charge_alert_reached=false from frame 0.
    let mut disabled = PowerTracker::with_config(None, Some(state_path.clone()), 0);
    disabled.set_charge_alert_soc_pct(None);
    let ev_dis = disabled.observe_with_bus(
        0,
        unix0 + t / 1000 + 5,
        last_v,
        true,
        Some(0.35),
        Some(4.38),
    );
    assert!(
        !ev_dis
            .iter()
            .any(|e| e.kind == PowerEventKind::ChargeTargetReached)
    );
    assert_eq!(disabled.snapshot().charge_alert_soc_pct, None);
    assert!(!disabled.snapshot().charge_alert_reached);

    // 5. B3: Physical GPIO switch reporting Disconnected at 12.40 V clears the latch and
    //    suppresses immediate re-triggering on subsequent telemetry frames.
    let mut gpio_tr = PowerTracker::new(None);
    gpio_tr.set_charge_alert_soc_pct(Some(90.0));
    gpio_tr.observe_with_bus(0, unix0, 12.40, true, Some(0.45), Some(5.58));
    assert!(gpio_tr.snapshot().charge_alert_reached);
    let _ = gpio_tr.set_tether_state(TetherState::Disconnected, "gpio_switch", 50, unix0);
    assert!(!gpio_tr.snapshot().charge_alert_reached);
    let ev_after_gpio = gpio_tr.observe_with_bus(150, unix0, 12.40, true, Some(0.45), Some(5.58));
    assert!(
        !ev_after_gpio
            .iter()
            .any(|e| e.kind == PowerEventKind::ChargeTargetReached),
        "GPIO switch Disconnected must suppress re-triggering ChargeTargetReached at 12.40 V"
    );
    assert!(!gpio_tr.snapshot().charge_alert_reached);

    // 4. Detach / unplug clears the latch; a fresh charge cycle crossing a custom 80% target fires again.
    let mut cycle2 = PowerTracker::new(None);
    cycle2.set_charge_alert_soc_pct(Some(80.0));
    cycle2.observe_with_bus(0, unix0, 11.40, true, Some(0.45), Some(5.13));
    for ms in (50u64..=10_000).step_by(50) {
        cycle2.observe_with_bus(ms, unix0 + ms / 1000, 11.40, true, Some(0.45), Some(5.13));
    }
    let mut c2t = 10_000u64;
    let mut first_fired = 0usize;
    for i in 1..=1800u64 {
        c2t += 1_000;
        let v = (11.78 + (12.40 - 11.78) * (i as f64 / 1800.0)).min(12.40);
        let evs =
            cycle2.observe_with_bus(c2t, unix0 + c2t / 1000, v, true, Some(0.45), Some(v * 0.45));
        first_fired += evs
            .iter()
            .filter(|e| e.kind == PowerEventKind::ChargeTargetReached)
            .count();
    }
    assert_eq!(first_fired, 1);
    assert!(cycle2.snapshot().charge_alert_reached);
    // Unplug drop (12.40 -> 11.45 V) detaches charger and clears charge_alert_reached.
    for _ in 0..200u64 {
        c2t += 50;
        cycle2.observe_with_bus(c2t, unix0 + c2t / 1000, 11.45, true, Some(0.45), Some(5.15));
    }
    assert_eq!(cycle2.snapshot().state, PowerState::Discharging);
    assert!(!cycle2.snapshot().charge_alert_reached);
    // Re-attach and climb past 80% again -> fires once more for the new cycle.
    let mut second_fired = 0usize;
    for i in 1..=1800u64 {
        c2t += 1_000;
        let v = (11.82 + (12.45 - 11.82) * (i as f64 / 1800.0)).min(12.45);
        let evs =
            cycle2.observe_with_bus(c2t, unix0 + c2t / 1000, v, true, Some(0.45), Some(v * 0.45));
        second_fired += evs
            .iter()
            .filter(|e| e.kind == PowerEventKind::ChargeTargetReached)
            .count();
    }
    assert_eq!(
        second_fired, 1,
        "new charge cycle after detach must fire ChargeTargetReached once again"
    );
    assert!(cycle2.snapshot().charge_alert_reached);

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn full_standby_unplug_under_camera_jitter_and_awake_subcv_detach_and_controls() {
    let unix0 = STANDBY_TEST_UNIX0;

    // 1. Hardware trace: standby Full at 12.33 V @ 0.36 A -> unplug in standby (12.23 V for 40 s)
    //    -> wake active + live camera load oscillating 0.59 <-> 0.77 A every 10 s (continuously
    //    tripping last_load_step_ms with zero INA219 overflows) while OCV drains smoothly from
    //    12.32 V -> 12.20 V (crossing 12.13 V where latest_float_plateau latches).
    //    Both Confirm Unplugged (while still Full) and automatic ChargerDetached must succeed
    //    as soon as awake OCV clears ACTIVE_FLOAT_MIN_OCV_V (12.2325 V) after >= 180 s, rather
    //    than being blocked by PowerState::Full or normal Pi 5 + camera load jitter.
    let build_full_standby = || {
        let mut tr = PowerTracker::new(None);
        tr.set_charge_alert_soc_pct(Some(90.0));
        tr.observe_with_bus(0, unix0, 12.25, true, Some(0.46), Some(12.25 * 0.46));
        feed_const_bus(&mut tr, 0, 360_000, 1_000, 12.25, Some(0.46));
        tr.set_low_power_standby(true, 360_050);
        feed_const_bus(&mut tr, 360_000, 960_000, 1_000, 12.33, Some(0.36));
        feed_const_bus(&mut tr, 960_000, 975_000, 50, 12.33, Some(0.36));
        assert_eq!(tr.snapshot().state, PowerState::Full);
        assert!(tr.snapshot().charge_alert_reached);
        tr
    };

    // 1a. Automatic detach path under continuous +-0.18 A camera load steps.
    let mut auto_tr = build_full_standby();
    // Unplug in standby: 12.33 -> 12.23 V @ 0.36 A for 40 s.
    feed_const_bus(&mut auto_tr, 975_000, 1_015_000, 200, 12.23, Some(0.36));
    let wake_ms = 1_015_200u64;
    auto_tr.set_low_power_standby(false, wake_ms);
    let mut confirm_ok_while_full_at: Option<u64> = None;
    let mut detached_at: Option<u64> = None;
    for t in (wake_ms..=wake_ms + 360_000).step_by(200) {
        let elapsed_s = (t - wake_ms) as f64 / 1000.0;
        let cur = if elapsed_s < 25.0 {
            0.54
        } else if ((elapsed_s as u64) / 10).is_multiple_of(2) {
            0.59
        } else {
            0.77
        };
        let ocv_target = (12.32 - 0.14 * (elapsed_s / 330.0).min(1.0)).max(12.18);
        let v_q = ((ocv_target - cur * PACK_R_INT_OHM) * 100.0).round() / 100.0;
        let evs =
            auto_tr.observe_with_bus(t, unix0 + t / 1000, v_q, true, Some(cur), Some(v_q * cur));
        if confirm_ok_while_full_at.is_none()
            && auto_tr.snapshot().state == PowerState::Full
            && auto_tr.operator_disconnect_block_reason_at(t).is_none()
        {
            confirm_ok_while_full_at = Some(t - wake_ms);
        }
        if detached_at.is_none()
            && evs
                .iter()
                .any(|e| e.kind == PowerEventKind::ChargerDetached)
        {
            detached_at = Some(t - wake_ms);
        }
    }
    assert!(
        confirm_ok_while_full_at.is_some_and(|dt| dt <= 260_000),
        "expected Confirm Unplugged to unlock while Full under camera jitter, got {confirm_ok_while_full_at:?}"
    );
    assert!(
        detached_at.is_some_and(|dt| dt <= 280_000),
        "expected automatic ChargerDetached under camera jitter well before 10 min, got {detached_at:?}"
    );
    assert_eq!(auto_tr.snapshot().state, PowerState::Discharging);
    assert!(!auto_tr.snapshot().charge_alert_reached);

    // 1b. Operator clicks Confirm Unplugged while still in PowerState::Full -> clears state,
    //     clears charge_alert_reached, and unblocks wheel motion immediately.
    let mut op_tr = build_full_standby();
    feed_const_bus(&mut op_tr, 975_000, 1_015_000, 200, 12.23, Some(0.36));
    op_tr.set_low_power_standby(false, wake_ms);
    let click_ms = wake_ms + confirm_ok_while_full_at.unwrap();
    for t in (wake_ms..=click_ms).step_by(200) {
        let elapsed_s = (t - wake_ms) as f64 / 1000.0;
        let cur = if elapsed_s < 25.0 {
            0.54
        } else if ((elapsed_s as u64) / 10).is_multiple_of(2) {
            0.59
        } else {
            0.77
        };
        let ocv_target = (12.32 - 0.14 * (elapsed_s / 330.0).min(1.0)).max(12.18);
        let v_q = ((ocv_target - cur * PACK_R_INT_OHM) * 100.0).round() / 100.0;
        op_tr.observe_with_bus(t, unix0 + t / 1000, v_q, true, Some(cur), Some(v_q * cur));
    }
    assert_eq!(op_tr.snapshot().state, PowerState::Full);
    assert!(
        op_tr
            .operator_disconnect_block_reason_at(click_ms)
            .is_none()
    );
    let ev = op_tr
        .set_tether_state(
            TetherState::Disconnected,
            "operator",
            click_ms,
            unix0 + click_ms / 1000,
        )
        .expect("Confirm Unplugged from Full must emit TetherChanged");
    assert_eq!(ev.kind, PowerEventKind::TetherChanged);
    assert_eq!(op_tr.snapshot().tether_state, TetherState::Disconnected);
    assert_eq!(op_tr.snapshot().state, PowerState::Unknown);
    assert!(!op_tr.snapshot().charge_alert_reached);
    assert!(op_tr.motion_block_reason_at(click_ms).is_none());

    // 2. Awake sub-CV charging (11.80 -> 12.32 V @ 0.50 A, never reaching CHARGER_HIGH_V = 12.35 V)
    //    followed by unplug + camera jitter: must detach within ~4 min of unplug instead of
    //    being trapped for 15 min by the older lower charging sample at medium_history.front().
    let mut subcv = PowerTracker::new(None);
    subcv.observe_with_bus(0, unix0, 11.45, true, Some(0.50), Some(11.45 * 0.50));
    feed_const_bus(&mut subcv, 0, 10_000, 200, 11.45, Some(0.50));
    // Attach jump to 11.80 V, then climb smoothly to 12.32 V over 8 min while continuously awake.
    feed_const_bus(&mut subcv, 10_000, 20_000, 200, 11.80, Some(0.50));
    assert_eq!(subcv.snapshot().state, PowerState::Charging);
    for t in (20_200u64..=500_000).step_by(200) {
        let frac = ((t - 20_000) as f64 / 480_000.0).min(1.0);
        let v = ((11.80 + 0.52 * frac) * 100.0).round() / 100.0;
        subcv.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.50), Some(v * 0.50));
    }
    assert_eq!(subcv.snapshot().state, PowerState::Charging);
    let unplug_ms = 500_200u64;
    let mut subcv_detached_at: Option<u64> = None;
    for t in (unplug_ms..=unplug_ms + 260_000).step_by(200) {
        let elapsed_s = (t - unplug_ms) as f64 / 1000.0;
        let cur = if ((elapsed_s as u64) / 10).is_multiple_of(2) {
            0.58
        } else {
            0.76
        };
        let ocv_target = (12.30 - 0.14 * (elapsed_s / 210.0).min(1.0)).max(12.16);
        let v_q = ((ocv_target - cur * PACK_R_INT_OHM) * 100.0).round() / 100.0;
        let evs =
            subcv.observe_with_bus(t, unix0 + t / 1000, v_q, true, Some(cur), Some(v_q * cur));
        if subcv_detached_at.is_none()
            && evs
                .iter()
                .any(|e| e.kind == PowerEventKind::ChargerDetached)
        {
            subcv_detached_at = Some(t - unplug_ms);
        }
    }
    assert!(
        subcv_detached_at.is_some_and(|dt| dt <= 240_000),
        "awake sub-CV unplug must detach within 4 min instead of stalling 15 min, got {subcv_detached_at:?}"
    );
    assert_eq!(subcv.snapshot().state, PowerState::Discharging);

    // 3. Negative controls:
    //    (a) Still plugged in Full at 12.20 V @ 0.45 A float tapering to low 12.12 V @ 0.45 A
    //        float, followed by repeated 0.45 <-> 0.78 A (12.12 <-> 12.0375 V, ΔOCV = 0) camera
    //        load steps for 5 min MUST stay Full and reject Confirm Unplugged on every frame.
    let mut plugged_jitter = PowerTracker::new(None);
    plugged_jitter.observe_with_bus(0, unix0, 12.20, true, Some(0.45), Some(12.20 * 0.45));
    feed_const_bus(&mut plugged_jitter, 0, 960_000, 1_000, 12.20, Some(0.45));
    feed_const_bus(&mut plugged_jitter, 960_000, 975_000, 50, 12.20, Some(0.45));
    assert_eq!(plugged_jitter.snapshot().state, PowerState::Full);
    // Settle onto a lower 12.12 V float plateau before camera jitter starts.
    feed_const_bus(
        &mut plugged_jitter,
        975_000,
        1_005_000,
        200,
        12.12,
        Some(0.45),
    );
    assert_eq!(plugged_jitter.snapshot().state, PowerState::Full);
    for t in (1_005_200u64..=1_305_000).step_by(200) {
        let cur = if (t / 10_000).is_multiple_of(2) {
            0.45
        } else {
            0.78
        };
        let v = 12.2325 - cur * PACK_R_INT_OHM;
        let evs =
            plugged_jitter.observe_with_bus(t, unix0 + t / 1000, v, true, Some(cur), Some(v * cur));
        assert_frame_plugged_locked(
            &plugged_jitter,
            &evs,
            t,
            "full_low_float_camera_jitter_still_plugged",
        );
    }

    //    (b) INA219 current loss (overflow = None) mid-awake window resets active_awake_since_ms
    //        and blocks sustained_active_awake_discharge until a fresh unbroken >= 180 s window
    //        elapses after current returns.
    let mut ovf_tr = build_full_standby();
    feed_const_bus(&mut ovf_tr, 975_000, 1_015_000, 200, 12.23, Some(0.36));
    ovf_tr.set_low_power_standby(false, wake_ms);
    let ovf_t = wake_ms + 150_000;
    for t in (wake_ms..ovf_t).step_by(200) {
        let elapsed_s = (t - wake_ms) as f64 / 1000.0;
        let ocv_target = 12.32 - 0.08 * (elapsed_s / 150.0);
        let cur = 0.62;
        let v_q = ((ocv_target - cur * PACK_R_INT_OHM) * 100.0).round() / 100.0;
        ovf_tr.observe_with_bus(t, unix0 + t / 1000, v_q, true, Some(cur), Some(v_q * cur));
    }
    // Brief 1 s INA219 dropout at t = wake + 150 s while voltage sits at 12.06 V (OCV 12.215 V).
    for t in (ovf_t..ovf_t + 1_000).step_by(200) {
        ovf_tr.observe_with_bus(t, unix0 + t / 1000, 12.06, true, None, None);
    }
    // 30 s after dropout (total awake 181 s, but only 30 s since current returned):
    // sustained_active_awake_discharge must still return None!
    for t in (ovf_t + 1_000..=ovf_t + 31_000).step_by(200) {
        ovf_tr.observe_with_bus(
            t,
            unix0 + t / 1000,
            12.06,
            true,
            Some(0.62),
            Some(12.06 * 0.62),
        );
    }
    assert!(
        ovf_tr
            .sustained_active_awake_discharge(
                ovf_t + 31_000,
                ovf_tr.idle_ema_v,
                ovf_tr.idle_ocv_v,
                None,
            )
            .is_none(),
        "sustained_active_awake_discharge must stay blocked across INA219 current loss"
    );
}

#[test]
fn b1_b3_n2_plateau_return_flat_taper_spike_and_early_full_confirm_calibration() {
    let unix0 = 1_798_750_000u64;

    // 1. B1 + N2: Establish Full at 12.20 V @ 0.45 A, descend to float plateau 12.12 V (30 s),
    //    then drop to 12.08 V (3 s) and operator-confirm disconnected.
    //    - N2: Confirming early from Full must preserve calibration eligibility (`calib_eligible`).
    //    - B1: Returning immediately to 12.12 V on the next frame must re-veto motion on frame 1!
    let mut tr = PowerTracker::new(None);
    for t in (0u64..975_000).step_by(200) {
        tr.observe_with_bus(
            t,
            unix0 + t / 1000,
            12.20,
            true,
            Some(0.45),
            Some(12.20 * 0.45),
        );
    }
    assert_eq!(tr.snapshot().state, PowerState::Full);
    for t in (975_000u64..1_005_000).step_by(200) {
        tr.observe_with_bus(
            t,
            unix0 + t / 1000,
            12.12,
            true,
            Some(0.45),
            Some(12.12 * 0.45),
        );
    }
    // Add continuing decline to 12.08 V across the second half so sustained_active_awake_discharge
    // genuinely qualifies, or test a real ramp 12.20 -> 12.12 -> 12.08 V.
    for t in (1_005_000u64..1_008_200).step_by(200) {
        tr.observe_with_bus(
            t,
            unix0 + t / 1000,
            12.08,
            true,
            Some(0.45),
            Some(12.08 * 0.45),
        );
    }
    // Even if operator confirms from Full once active-awake discharge qualifies:
    let mut b1_tr = PowerTracker::new(None);
    for t in (0u64..975_000).step_by(200) {
        b1_tr.observe_with_bus(
            t,
            unix0 + t / 1000,
            12.20,
            true,
            Some(0.45),
            Some(12.20 * 0.45),
        );
    }
    assert_eq!(b1_tr.snapshot().state, PowerState::Full);
    for step in 0..=1_100u64 {
        let t = 975_000 + step * 200;
        let v = if t < 1_075_000 {
            12.20 - 0.08 * ((t - 975_000) as f64 / 100_000.0)
        } else if t < 1_105_000 {
            12.12
        } else {
            12.12 - 0.04 * ((t - 1_105_000) as f64 / 90_000.0)
        };
        b1_tr.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.45), Some(v * 0.45));
    }
    let confirm_t = 975_000 + 1_100 * 200;
    assert!(
        b1_tr.can_operator_clear_inferred_charging_at(confirm_t),
        "continuing active-awake ramp below float plateau should allow operator confirmation"
    );
    b1_tr.set_tether_state(
        TetherState::Disconnected,
        "operator",
        confirm_t,
        unix0 + confirm_t / 1000,
    );
    assert_eq!(b1_tr.snapshot().tether_state, TetherState::Disconnected);
    assert!(
        b1_tr.calib_eligible,
        "N2: operator confirmation from Full must preserve pack calibration eligibility"
    );
    // Return to 12.12 V on the very next frame -> MUST immediately veto motion (B1)!
    let ret_t = confirm_t + 200;
    b1_tr.observe_with_bus(
        ret_t,
        unix0 + ret_t / 1000,
        12.12,
        true,
        Some(0.45),
        Some(12.12 * 0.45),
    );
    assert!(
        b1_tr.motion_block_reason_at(ret_t).is_some(),
        "B1: returning to departed 12.12 V float plateau must immediately re-veto motion"
    );

    // 2. B3a: Extending the plugged-in delayed-taper wake trace with alternating loads
    //    (12.06 V @ 0.59 A <-> 12.02 V @ 0.75 A, constant OCV 12.2075 V) for >210 s must stay
    //    locked and NEVER detach or permit operator confirmation (from both Charging and Full).
    for reach_full in [false, true] {
        let mut flat = build_settled_standby_float();
        let mut wake = 680_050u64;
        if reach_full {
            for t in (680_050u64..1_020_000).step_by(50) {
                flat.set_low_power_standby(true, t);
                flat.observe_with_bus(
                    t,
                    STANDBY_TEST_UNIX0 + t / 1000,
                    12.26,
                    true,
                    Some(0.35),
                    Some(12.26 * 0.35),
                );
            }
            assert_eq!(flat.snapshot().state, PowerState::Full);
            wake = 1_020_050;
        }
        flat.set_low_power_standby(false, wake);
        assert!(flat.standby_wake.is_some());
        for step in 0..=4_600u64 {
            let t = wake + step * 50;
            let elapsed = t - wake;
            let (v, cur) = if elapsed <= 30_000 {
                (12.20, 0.59)
            } else if elapsed <= 35_000 {
                (
                    ((12.20 - 0.14 * ((elapsed - 30_000) as f64 / 5_000.0)) * 100.0).round()
                        / 100.0,
                    0.59,
                )
            } else if ((elapsed - 35_000) / 5_000).is_multiple_of(2) {
                (12.06, 0.59)
            } else {
                (12.02, 0.75)
            };
            let evs = flat.observe_with_bus(
                t,
                STANDBY_TEST_UNIX0 + t / 1000,
                v,
                true,
                Some(cur),
                Some(v * cur),
            );
            assert_frame_plugged_locked(
                &flat,
                &evs,
                t,
                if reach_full {
                    "b3a_full_flat_delayed_taper"
                } else {
                    "b3a_charging_flat_delayed_taper"
                },
            );
        }
    }

    // 3. B3b: Steady 11.78 V charger trace with a single 500 ms spike to 11.92 V aligned with the
    //    10 s medium_history sampler must NEVER fire ChargerDetached later.
    let mut spike = PowerTracker::new(None);
    for t in (0u64..10_000).step_by(200) {
        spike.observe_with_bus(t, unix0 + t / 1000, 11.40, true, Some(0.50), Some(5.70));
    }
    for t in (10_000u64..30_000).step_by(200) {
        spike.observe_with_bus(t, unix0 + t / 1000, 11.78, true, Some(0.50), Some(5.89));
    }
    assert_eq!(spike.snapshot().state, PowerState::Charging);
    for step in 0..=1_200u64 {
        let t = 30_000 + step * 200;
        let v = if (40_000..40_600).contains(&t) {
            11.92
        } else {
            11.78
        };
        let evs = spike.observe_with_bus(t, unix0 + t / 1000, v, true, Some(0.50), Some(v * 0.50));
        assert!(
            !evs.iter()
                .any(|e| e.kind == PowerEventKind::ChargerDetached),
            "B3b: isolated 500 ms spike at 11.78 V must not trigger ChargerDetached at t={t}ms"
        );
    }
    assert_eq!(spike.snapshot().state, PowerState::Charging);
}
