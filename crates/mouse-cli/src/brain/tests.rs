use super::*;
use mouse_sim::{
    frontier::recommend_views,
    polar::{PolarObservation, drive_toward_view},
};
use moused::session::{SessionEvent, SessionRecord};

const GOAL: (f64, f64) = (0.8, 0.6);
const VIEW: PolarV1 = PolarV1 {
    goal_xy_m: Some(GOAL),
    max_age_ms: MAX_AGE_MS,
};

#[test]
fn each_decision_matches_the_original_session_reader_and_both_controllers() {
    let (sim, session) = demo::experiment().unwrap();
    let body = session.to_ndjson().unwrap();
    let mut points = Vec::new();
    replay::replay(body.as_bytes(), |p| {
        points.push(p);
        Ok(())
    })
    .unwrap();

    // Use the existing desktop replay on each prefix independently. This
    // catches a shared mistake in both new paths, including a reset that
    // only affects earlier cells and leaves the final map looking correct.
    let record = SessionRecord::from_ndjson(&body).unwrap();
    let net = NavNet::pretrained();
    let mut n = 0;
    for (index, event) in record.events.iter().enumerate() {
        if !matches!(event, SessionEvent::Scan { .. }) {
            continue;
        }
        let reference = SessionRecord {
            events: record.events[..=index].to_vec(),
        }
        .replay_final()
        .unwrap();
        let point = &points[n];
        check_pair(&sim[n], point, &net, VIEW).unwrap();
        let scan = point.scan().unwrap();
        assert_eq!(scan.pose, reference.pose);
        assert_eq!(scan.mount, reference.mount);
        assert_eq!(scan.samples, reference.last_samples);
        assert_eq!(scan.integrate_map, reference.integrate_map);
        let grid = &reference.grid;
        assert_eq!(point.map_revision(), grid.epoch());
        for row in 0..grid.rows() {
            for col in 0..grid.cols() {
                assert_eq!(point.grid().log_odds(col, row), grid.log_odds(col, row));
            }
        }
        let polar = point.observe(VIEW).unwrap();
        let old = PolarObservation::from_scan(
            reference.pose,
            &reference.mount,
            &reference.last_samples,
            Some(GOAL),
        );
        assert_eq!(polar.to_features(), old.to_features());
        assert_eq!(
            net.drive_toward_view(scan.pose, &polar, GOAL, 0.),
            net.drive_toward_view(reference.pose, &old, GOAL, 0.),
        );
        assert_eq!(
            drive_toward_view(scan.pose, &polar, GOAL, GOAL, 0.),
            drive_toward_view(reference.pose, &old, GOAL, GOAL, 0.),
        );
        for policy in [ExplorePolicy::Geometry, ExplorePolicy::Nearest] {
            let expected = recommend_views(grid, reference.pose, &reference.mount, policy);
            assert!(!expected.is_empty());
            assert_eq!(point.candidates(policy).unwrap(), expected);
        }
        n += 1;
    }
    assert_eq!((n, sim.len(), points.len()), (4, 4, 4));
}

#[test]
fn saved_order_cannot_backfill_predictions_and_trailing_clears_are_applied() {
    let (_, mut session) = demo::experiment().unwrap();
    session.events.truncate(3); // first scan at 100 ms
    session.events.insert(
        2,
        SessionEvent::Integration {
            mono_ms: 401,
            enabled: true,
        },
    );
    session.events.push(SessionEvent::ClearMap { mono_ms: 500 });
    session.events.push(SessionEvent::ClearMap { mono_ms: 501 });
    let mut out = Vec::new();
    let net = NavNet::pretrained();
    let final_state = replay::replay(session.to_ndjson().unwrap().as_bytes(), |point| {
        emit(&mut out, &point, predict(&net, &point, VIEW)?, GOAL, true)
    })
    .unwrap();
    let row: serde_json::Value = serde_json::from_slice(&out).unwrap();
    assert_eq!(row["status"], "stale");
    assert_eq!(row["map_epoch"], 0);
    assert_eq!(row["age_ms"], 301);
    for field in ["features", "nav_output", "candidates"] {
        assert_eq!(row.get(field), Some(&serde_json::Value::Null));
    }
    assert_eq!(final_state.map_epoch(), 2);
    assert!(final_state.scan().is_none());
    assert_eq!(final_state.map_revision(), 0);
}

#[test]
fn missing_or_corrupt_source_data_never_becomes_empty_space() {
    let (_, session) = demo::experiment().unwrap();
    let mut partial = SessionRecord {
        events: vec![session.events[0].clone()],
    };
    let check = |s: &SessionRecord| {
        replay::replay(s.to_ndjson().unwrap().as_bytes(), |_| {
            panic!("bad record emitted a snapshot")
        })
        .unwrap_err()
    };
    assert!(check(&partial).contains("no scans"));
    partial.events.push(session.events[0].clone());
    assert!(check(&partial).contains("duplicate"));
    partial.events[1] = SessionRecord::scan_event(1, 100, 1, &[0u8; 47]);
    assert!(check(&partial).contains("nonempty sweep"));
    if let SessionEvent::Scan { raw_hex, .. } = &mut partial.events[1] {
        *raw_hex = "xyz".to_string();
    }
    assert!(check(&partial).contains("raw_hex"));
}
