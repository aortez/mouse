use mouse_brain::terrain::{
    Gravity, References,
    profiles::{Calibration, Detector, FlightRecorder, Models, Profile, Reason},
};
use serde_json::{Value, json};

fn references(z: f64) -> References {
    let g = |mean_counts| Gravity {
        mean_counts,
        samples: 40,
        rms_fraction: 0.01,
    };
    References {
        level: g([0., 0., z]),
        front_up: g([750., 0., z - 34.]),
        left_up: g([0., 640., z - 24.]),
    }
}
fn config(high: f64) -> Calibration {
    Calibration::V1 {
        reference: references(8200.),
        high: references(high),
        high_offset_counts: [0., 0., 700.],
    }
}
fn models() -> Models {
    config(8900.).fit().unwrap()
}
fn packet(i: u64, z: u64) -> Value {
    json!({"T":1001,"seq":i,"ms":50*i,"fw":7,"pl":0,"pr":0,"stall":0,
        "L":0.,"R":0.,"el":-4,"er":3,"gx":1,"gy":-2,"gz":-1,
        "ax":i%3,"ay":0,"az":z+i%2})
}
fn ready(n: u64) -> Detector {
    let mut d = Detector::new(models());
    for i in 0..n {
        d.observe(i * 50, Some(&packet(i, 8900).to_string()));
    }
    d
}

#[test]
fn profiles_must_be_separable_and_sane() {
    assert!(config(8200.).fit().is_err());
    assert!(config(8199.).fit().is_err());
    assert!(config(8390.).fit().is_err());
    let mut high = references(8900.);
    high.left_up = high.front_up;
    assert!(
        Calibration::V1 {
            reference: references(8200.),
            high,
            high_offset_counts: [0.; 3]
        }
        .fit()
        .is_err()
    );
    assert!(serde_json::from_str::<Calibration>(r#"{"schema":"unknown"}"#).is_err());
}

#[test]
fn two_quiet_windows_and_fresh_evidence_are_required() {
    for (z, profile) in [
        (8200, Profile::Reference),
        (8900, Profile::High),
        (9600, Profile::Outside),
    ] {
        let mut d = Detector::new(models());
        for i in 0..48 {
            // The host may batch consecutive reports into one receipt.
            let s = d.observe(i / 2 * 100, Some(&packet(i, z).to_string()));
            assert_eq!(s.profile, (i == 47).then_some(profile));
        }
        assert_eq!(d.status(2450).profile, Some(profile));
        assert_eq!(d.status(2451).reason, Some(Reason::Stale));
        assert_eq!(d.status(2300).device_seq, Some(47));
        assert_eq!(
            d.observe(2451, Some(&packet(48, z).to_string())).reason,
            Some(Reason::Interrupted)
        );
    }
}

#[test]
fn ambiguity_motion_or_an_epoch_break_withdraws_the_match_immediately() {
    for (k, v, reason) in [
        ("ax", Value::Null, Reason::Missing),
        ("gy", json!(-50), Reason::Motion),
        ("pr", json!(1), Reason::Motion),
        ("L", json!(0.1), Reason::Motion),
        ("stall", json!(2), Reason::Motion),
        ("er", json!(5), Reason::Interrupted),
        ("ms", json!(0), Reason::Interrupted),
        ("ms", json!(2501), Reason::Interrupted),
        ("seq", json!(47), Reason::Interrupted),
        ("fw", json!(6), Reason::Missing),
        ("imu_diag", json!({"reg":[0,0,8200]}), Reason::Ambiguous),
        ("az", json!(8200), Reason::Ambiguous),
    ] {
        let mut d = ready(48);
        let mut p = packet(48, 8900);
        p[k] = v;
        let s = d.observe(2400, Some(&p.to_string()));
        assert_eq!(s.profile, None, "{k}");
        assert_eq!(s.reason, Some(reason), "{k}");
        for i in 49..95 {
            assert_eq!(
                d.observe(i * 50, Some(&packet(i, 8900).to_string()))
                    .profile,
                None
            );
        }
    }
    let mut d = ready(48);
    assert_eq!(d.observe(2400, None).reason, Some(Reason::Missing));
}

#[test]
fn reject_gray_zone_frozen_unsteady_or_inconsistent_register_data() {
    for reason in [
        Reason::Ambiguous,
        Reason::Unsteady,
        Reason::RegisterDisagreement,
    ] {
        let mut d = Detector::new(models());
        for i in 0..48 {
            let mut p = packet(i, 8900);
            match reason {
                Reason::Ambiguous => p["az"] = json!(8370 + i % 2),
                Reason::Unsteady => {
                    p["ax"] = json!(0);
                    p["az"] = json!(8900);
                }
                _ => p["imu_diag"] = json!({"reg":[0,0,8200]}),
            }
            assert!(d.observe(i * 50, Some(&p.to_string())).profile.is_none());
        }
        assert_eq!(d.status(2350).reason, Some(reason));
    }
    let mut d = Detector::new(models());
    for i in 0..48 {
        let mut p = packet(i, 8900);
        p["ax"] = json!(if i % 2 == 0 { 500 } else { -500 });
        d.observe(i * 50, Some(&p.to_string()));
    }
    assert_eq!(d.status(2350).reason, Some(Reason::Unsteady));
}

#[test]
fn flight_preserves_both_sides_of_changes_and_coalesces_triggers() {
    let mut recorder = FlightRecorder::new(models());
    let mut clips = vec![];
    for i in 0..2300 {
        let z = if (800..1000).contains(&i) { 8200 } else { 8900 };
        let mut p = packet(i, z);
        if i == 1234 {
            p["imu_diag"] = json!({"reg":[0,0,8900],"bias":[42,43,44]});
        }
        if let Some(clip) = recorder.observe(i * 50, Some(&p.to_string())) {
            clips.push(clip);
        }
    }
    assert!(recorder.finish().is_none());
    assert_eq!(clips.len(), 1);
    let clip = &clips[0];
    assert!(!clip.truncated && !clip.history_limited);
    assert_eq!(clip.changes.len(), 2);
    let first = &clip.changes[0];
    assert_eq!(first.previous, Some(Profile::High));
    assert_eq!(first.previous_seen_ms, Some(799 * 50));
    assert_eq!(first.current, Profile::Reference);
    assert_eq!(first.confirmed_ms, 847 * 50);
    assert_eq!(clip.changes[1].current, Profile::High);
    assert_eq!(clip.records.len(), 1801);
    assert_eq!(clip.records[0].mono_ms, first.confirmed_ms - 30_000);
    assert_eq!(
        clip.records.last().unwrap().mono_ms,
        first.confirmed_ms + 60_000
    );
    assert!(
        clip.records[987]
            .raw_esp32
            .as_ref()
            .unwrap()
            .contains("[42,43,44]")
    );
}

#[test]
fn quiet_unknown_starts_a_bounded_clip_and_rewinds_split_streams() {
    let mut r = FlightRecorder::new(models());
    for i in 0..60 {
        assert!(
            r.observe(i * 50, Some(&packet(i, 9600).to_string()))
                .is_none()
        );
    }
    let partial = r.observe(1, None).unwrap();
    assert!(partial.truncated && partial.history_limited);
    assert_eq!(partial.changes[0].current, Profile::Outside);
    assert_eq!(partial.changes[0].previous, None);
    assert!(r.finish().is_none());
    let mut r = FlightRecorder::new(models());
    for i in 0..100 {
        r.observe(
            i * 50,
            Some(&packet(i, if i < 48 { 8900 } else { 8200 }).to_string()),
        );
    }
    let partial = r.finish().unwrap();
    assert_eq!(partial.records.len(), 100);
    assert!(partial.truncated && partial.history_limited);
}

#[test]
fn recorder_does_not_confuse_a_long_gap_with_a_full_minute() {
    let mut r = FlightRecorder::new(models());
    for i in 0..48 {
        r.observe(i * 50, Some(&packet(i, 9800).to_string()));
    }
    assert!(r.observe(90_000, None).unwrap().truncated);
    assert!(r.finish().is_none());
}

#[test]
fn missing_bodies_mark_partial_coverage_even_at_regular_receipt_times() {
    let mut r = FlightRecorder::new(models());
    let oversized = "x".repeat(FlightRecorder::MAX_PACKET_BYTES + 1);
    let clip = (0..2200)
        .find_map(|i| {
            let line = packet(i, if i < 800 { 8900 } else { 8200 }).to_string();
            let body = match i {
                660 => None,
                1000 => Some(oversized.as_str()),
                _ => Some(line.as_str()),
            };
            r.observe(i * 50, body)
        })
        .unwrap();
    assert!(clip.history_limited && clip.truncated);
    assert_eq!(clip.records.len(), 1801);
    assert_eq!(
        clip.records
            .iter()
            .filter(|v| v.raw_esp32.is_none())
            .count(),
        2
    );
    assert!(!r.is_pending());
}

#[test]
fn parked_scenes_separate_the_box_the_seam_and_a_downhill_floor() {
    use mouse_brain::{
        Config, Run, Source,
        sensors::{Imu, Wheels},
        terrain::Finding,
    };
    use mouse_sim::{
        runtime::SimRng,
        terrain::{Course, Scene, render},
    };
    for course in [
        Course::Carpet,
        Course::Hardwood,
        Course::Edge,
        Course::Box,
        Course::Descent,
    ] {
        let pos = if course == Course::Descent { 35 } else { 1 };
        let scene = Scene::new(course, pos, course.nominal_mm()).unwrap();
        let rays = scene.rays();
        let [right, front, top] = scene.attitude().up_body;
        let mut d = Detector::new(models());
        let mut run = Run::open(Source::Simulation, Config::default()).unwrap();
        let mut rng = SimRng::new(0);
        for i in 0..60 {
            let mut p = packet(i, 8900);
            p["ax"] = json!(front * 8900.);
            p["ay"] = json!(-right * 8900.);
            p["az"] = json!(top * 8900. + (i % 2) as f64);
            let line = p.to_string();
            let (imu, device_seq) = Imu::from_packet(-1, Some(&line)).unwrap();
            let wheels = Wheels {
                device_seq,
                el_ticks: Some(-4),
                er_ticks: Some(3),
                ..Default::default()
            };
            run.receive_telemetry(i * 50, imu, wheels).unwrap();
            d.observe(i * 50, Some(&line));
            if i >= 51 {
                run.receive_depth(i * 50, Some(render(&rays, &mut rng)))
                    .unwrap();
            }
        }
        let out = d.compare(run.point());
        assert_eq!(out.baseline.unwrap().finding, Finding::UntrustedTilt);
        let candidate = out.direction.unwrap();
        let count = out.raw_low.unwrap();
        assert_eq!(
            candidate.low_above_band,
            Some(if course == Course::Box { count } else { 0 })
        );
        match course {
            Course::Box => assert!(count > 0 && candidate.finding == Finding::Raised),
            Course::Descent => {
                assert!(count > 0 && candidate.tilt.unwrap().pitch_deg < -4.);
                assert_ne!(candidate.finding, Finding::Level);
            }
            Course::Edge => assert_eq!(candidate.finding, Finding::Lateral),
            _ => assert_eq!(count, 0),
        }
        assert_eq!(d.compare(run.point()).raw_low, Some(count));
    }
}
