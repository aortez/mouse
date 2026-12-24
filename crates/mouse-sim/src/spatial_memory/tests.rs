use super::*;

fn scene(depth: u16) -> [Grid; 8] {
    let mut grid = [[4000; 8]; 8];
    grid[5][2..=4].fill(depth);
    grid[6][2..=4].fill(300);
    [grid; 8]
}

fn window(index: u64, depths: &[Grid]) -> Window<'_> {
    Window {
        pose: MapPose::default(),
        start_ms: index * 500,
        end_ms: index * 500 + 499,
        source: Source::Recorded,
        mount: Mount::MOUSE,
        depths,
        scans: &[],
    }
}

#[test]
fn pose_is_about_the_turn_center_and_keeps_height() {
    let pose = MapPose {
        position: Point::new(0.1, 0.25),
        heading_deg: 90.,
    };
    let [x, y, z] = world_mm(pose, Mount::MOUSE, [20., 300., 37.]);
    assert!((x - 498.).abs() < 1e-6 && (y - 230.).abs() < 1e-6);
    assert_eq!(z, 37.);
}

#[test]
fn sideways_return_with_one_zone_only_requests_a_recheck() {
    let mut pair = [[4000; 8]; 8];
    pair[4][2..=3].fill(590);
    let mut single = [[4000; 8]; 8];
    single[4][2] = 630;
    let up = [0., 0., 1.];
    let mut memory = Memory::default();
    let single_frames = [single; 9];
    let mut first = window(0, &single_frames);
    first.pose.position = Point::new(0.04, -0.04);
    assert!(memory.update_low(first, up).unwrap().tracks.is_empty());
    let start = memory.update_low(window(1, &[pair; 9]), up).unwrap();
    assert!(start.observed_low());
    let original = &start.tracks[0];
    let returned = memory
        .update_low(
            Window {
                pose: MapPose {
                    position: Point::new(0.04, -0.04),
                    heading_deg: 1.,
                },
                ..window(2, &[single; 9])
            },
            up,
        )
        .unwrap();
    let [track] = &returned.tracks[..] else {
        panic!("expected one track")
    };
    assert_eq!(track.evidence, Evidence::Isolated);
    assert_eq!(track.state, State::Recheck);
    assert_eq!(track.recorded_hits, 1);
    assert_eq!(track.last_seen_ms, original.last_seen_ms);
    assert_eq!(track.center_mm, original.center_mm);
    assert_eq!(track.footprint.bounds_mm(), original.footprint.bounds_mm());
    assert_eq!(track.beyond_windows, 0);
    let mut distant = single;
    distant[4][2] = 450;
    let miss = memory.update_low(window(3, &[distant; 9]), up).unwrap();
    assert_ne!(miss.tracks[0].evidence, Evidence::Isolated);
    let back = memory.update_low(window(4, &[pair; 9]), up).unwrap();
    assert_eq!(back.surface_ids, [original.id]);
    assert_eq!(back.tracks[0].recorded_hits, 2);
}

#[test]
fn downhill_floor_next_to_a_wall_cannot_create_a_track_or_retire_one() {
    let mut memory = Memory::default();
    let mut face = scene(350);
    for g in &mut face {
        g[2][5..=7].fill(500);
    }
    let pitch = -5_f64.to_radians();
    let up = [0., pitch.sin(), pitch.cos()];
    let raw = LocalMap::build(Mount::MOUSE, &face, &[]);
    assert!(raw.surfaces.iter().any(|s| s.kind == Kind::Low));
    assert!(raw.surfaces.iter().any(|s| s.kind == Kind::Raised));
    assert_eq!(
        memory.update_low(window(0, &face), up).unwrap_err(),
        "low surface conflicts with calibrated tilt"
    );
    assert!(memory.tracks().is_empty());
    memory
        .update_low(window(0, &scene(305)), [0., 0., 1.])
        .unwrap();
    for i in 1..=3 {
        let missing = memory.update_low(window(i, &scene(430)), up).unwrap();
        assert_eq!(missing.tracks[0].beyond_windows, 0);
    }
}

#[test]
fn patches_beyond_the_terrain_horizon_are_excluded() {
    let mut far = [[4000; 8]; 8];
    far[3][3..=4].fill(1000);
    let frames = [far; 9];
    assert_eq!(
        LocalMap::build(Mount::MOUSE, &frames, &[]).surfaces[0].kind,
        Kind::Low
    );
    let snapshot = Memory::default()
        .update_low(window(0, &frames), [0., 0., 1.])
        .unwrap();
    assert!(snapshot.tracks.is_empty());
}

#[test]
fn laser_overhead_or_elapsed_time_cannot_retire_a_low_object() {
    let mut memory = Memory::default();
    let first = memory.update(window(0, &scene(305))).unwrap();
    assert_eq!(first.tracks.len(), 1);
    let scans = vec![vec![[0., 800.], [13., 800.]]; 5];
    for i in 1..=30 {
        let snap = memory
            .update(Window {
                scans: &scans,
                ..window(i, &[])
            })
            .unwrap();
        let t = &snap.tracks[0];
        assert_eq!(t.center_mm, first.tracks[0].center_mm);
        assert_eq!(t.recorded_hits, 1);
        assert_eq!(t.beyond_windows, 0);
        assert_eq!(
            t.state,
            if i < 20 {
                State::Remembered
            } else {
                State::Recheck
            }
        );
    }
}

#[test]
fn invalid_partial_or_occluded_depth_never_counts_as_removal() {
    for d in [0, 4000, u16::MAX, 950, 240, 310, 352] {
        let mut memory = Memory::default();
        memory.update(window(0, &scene(305))).unwrap();
        let mut partial = scene(430);
        for g in &mut partial {
            g[5][2] = d;
        }
        for i in 1..=4 {
            let snap = memory.update(window(i, &partial)).unwrap();
            assert_eq!(snap.tracks[0].beyond_windows, 0, "depth {d}");
            assert_ne!(snap.tracks[0].state, State::Retired);
        }
    }
    let mut memory = Memory::default();
    memory.update(window(0, &scene(305))).unwrap();
    let mut unsupported = scene(430);
    for grid in &mut unsupported {
        grid[6].fill(0);
    }
    let mut mixed = scene(430);
    mixed[0][5][3] = 295;
    let mut sparse = scene(430);
    sparse[..2].fill([[0; 8]; 8]);
    let mut unphysical = scene(430);
    for grid in &mut unphysical[..4] {
        grid[5].fill(900);
    }
    for (i, depths) in [unsupported, mixed, sparse, unphysical].iter().enumerate() {
        let snap = memory.update(window(i as u64 + 1, depths)).unwrap();
        assert_eq!(snap.tracks[0].beyond_windows, 0);
    }
}

#[test]
fn only_consecutive_disjoint_windows_from_one_source_can_retire() {
    let mut memory = Memory::default();
    memory.update(window(0, &scene(305))).unwrap();
    let empty = scene(430);
    let first = memory.update(window(1, &empty)).unwrap();
    assert_eq!(first.tracks[0].beyond_windows, 1);
    assert!(memory.update(window(1, &empty)).is_err());
    assert!(
        memory
            .update(Window {
                start_ms: 999,
                ..window(2, &empty)
            })
            .is_err()
    );
    let invalid = MapPose {
        heading_deg: f64::NAN,
        ..Default::default()
    };
    assert!(
        memory
            .update(Window {
                pose: invalid,
                ..window(2, &empty)
            })
            .is_err()
    );
    let second = memory.update(window(2, &empty)).unwrap();
    assert_eq!(second.tracks[0].beyond_windows, 2);
    assert_eq!(second.tracks[0].state, State::Recheck);
    let lost = memory.update(window(3, &[])).unwrap();
    assert_eq!(lost.tracks[0].beyond_windows, 0);
    assert_eq!(lost.tracks[0].state, State::Recheck);
    memory.update(window(4, &empty)).unwrap();
    let seen = memory.update(window(5, &scene(306))).unwrap();
    assert_eq!(seen.tracks[0].beyond_windows, 0);
    assert_eq!(seen.tracks[0].recorded_hits, 2);
    for i in 6..=7 {
        let sim = memory
            .update(Window {
                source: Source::Simulated,
                ..window(i, &empty)
            })
            .unwrap();
        assert_eq!(sim.tracks[0].beyond_windows, 0);
    }
    for i in 8..=10 {
        let snap = memory.update(window(i, &empty)).unwrap();
        let track = &snap.tracks[0];
        assert_eq!(track.beyond_windows, i as usize - 7);
        assert_eq!(track.state == State::Retired, i == 10);
    }
    let again = memory.update(window(11, &scene(305))).unwrap();
    assert_eq!(again.tracks.len(), 2);
    assert_eq!(again.tracks[0].retired_ms, Some(5499));
    assert_eq!(again.tracks[1].id, 2);
}

#[test]
fn nearby_surfaces_cannot_share_one_track_or_a_hit_count() {
    let mut memory = Memory::default();
    memory.update(window(0, &scene(305))).unwrap();
    let mut split = scene(305);
    for grid in &mut split {
        grid[5][1..=5].fill(305);
        grid[5][3] = 0;
    }
    let snap = memory.update(window(1, &split)).unwrap();
    assert_eq!(snap.tracks.len(), 2);
    assert_eq!(snap.tracks[0].recorded_hits, 2);
    assert_eq!(snap.tracks[1].recorded_hits, 1);
}

#[test]
fn full_history_never_drops_an_id_or_retires_from_an_incomplete_footprint() {
    let mut memory = Memory::default();
    for i in 0..=footprint::MAX_SUPPORT / 3 {
        let mut w = window(i as u64, &[]);
        w.pose.position.x_m = i as f64 * 0.0001;
        memory
            .update(Window {
                depths: &scene(305),
                ..w
            })
            .unwrap();
    }
    let fp = &memory.tracks()[0].footprint;
    assert_eq!(fp.support_mm.len(), footprint::MAX_SUPPORT);
    assert!(fp.support_truncated);
    for i in 100..103 {
        let snap = memory.update(window(i, &scene(430))).unwrap();
        assert_eq!(snap.tracks[0].beyond_windows, 0);
    }
    for i in 1..=MAX_TRACKS {
        let result = memory.update(Window {
            pose: MapPose {
                position: Point::new(i as f64, 0.),
                ..MapPose::default()
            },
            ..window(i as u64 + 102, &scene(305))
        });
        assert_eq!(result.is_ok(), i < MAX_TRACKS);
    }
    assert_eq!(memory.tracks().len(), MAX_TRACKS);
    assert_eq!(memory.tracks()[0].id, 1);
    assert_ne!(memory.tracks()[0].state, State::Retired);
}

#[test]
fn footprint_growth_requires_evidence_at_every_new_location() {
    let mut memory = Memory::default();
    let first = memory.update(window(0, &scene(305))).unwrap();
    let before = first.tracks[0].footprint.bounds_mm();
    let mut wider = scene(305);
    for g in &mut wider {
        g[5][5] = 305;
    }
    let simulated = memory
        .update(Window {
            source: Source::Simulated,
            ..window(1, &wider)
        })
        .unwrap();
    assert_eq!(simulated.tracks[0].footprint.bounds_mm(), before);
    let second = memory.update(window(2, &wider)).unwrap();
    assert_eq!(second.tracks.len(), 1);
    assert!(second.tracks[0].footprint.bounds_mm().1[0] > before.1[0] + 30.);
    // The original three zones have floor support. The fourth does not.
    for i in 3..=6 {
        let partial = memory.update(window(i, &scene(430))).unwrap();
        assert_eq!(partial.tracks[0].beyond_windows, 0);
        assert_eq!(partial.active_footprints().count(), 1);
    }
}
