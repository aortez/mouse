//! One deterministic sensor experiment, with two independent input paths.
//! The simulator supplies angles and ranges directly. The replay adapter
//! receives ordinary session v1 events containing checksummed LD19 packets.

use mouse_brain::{Config, Mount, Pose, Run, Sample, Scan, Snapshot, Source};
use mouse_sim::{ld19, patrol::DynamicRoom};
use moused::session::{SESSION_VERSION, SessionEvent, SessionRecord};

/// 40 packets of 12 samples at 0.75 degree spacing. All endpoints are exact
/// hundredths of a degree. Avoid silently truncating a native 501-ray sweep
/// or comparing angles before and after a lossy packet conversion.
fn packets(samples: &[Sample]) -> Vec<u8> {
    let (groups, trailing) = samples.as_chunks::<12>();
    assert!(
        trailing.is_empty(),
        "the fixture must use complete LD19 packets"
    );
    let mut bytes = Vec::with_capacity(groups.len() * 47);
    for (i, chunk) in groups.iter().enumerate() {
        let mut packet = [0u8; 47];
        packet[..2].copy_from_slice(&[0x54, 0x2c]);
        packet[2..4].copy_from_slice(&3600u16.to_le_bytes());
        let hundredths = |s: Sample| ((s.angle_deg * 100.) as u16).to_le_bytes();
        packet[4..6].copy_from_slice(&hundredths(chunk[0]));
        let (slots, _) = packet[6..42].as_chunks_mut::<3>();
        for (s, dst) in chunk.iter().zip(slots) {
            let [lo, hi] = s.range_mm.to_le_bytes();
            *dst = [lo, hi, s.confidence];
        }
        packet[42..44].copy_from_slice(&hundredths(chunk[11]));
        packet[44..46].copy_from_slice(&((i * 100 / groups.len()) as u16).to_le_bytes());
        packet[46] = ld19::crc8(&packet[..46]);
        bytes.extend(packet);
    }
    bytes
}

pub(super) fn experiment() -> Result<(Vec<Snapshot>, SessionRecord), String> {
    let config = Config::default();
    let mut sim = Run::open(Source::Simulation, config).map_err(|e| e.to_string())?;
    let room = DynamicRoom::default();
    let physical = Mount::mouse();
    let mut estimate = physical.clone();
    let mut record = SessionRecord {
        events: vec![SessionEvent::Meta {
            version: SESSION_VERSION,
            source: "synthetic".into(),
            extent_m: config.half_extent_m,
            cell_m: config.cell_m,
            pose: Pose::default().into(),
            integrate_map: true,
            mount: (&estimate).into(),
        }],
    };
    let mut points = Vec::new();
    for (seq, heading_deg) in [(1, 0.), (2, 25.), (4, 45.), (5, 70.)] {
        let captured_ms = seq * 100;
        let pose = Pose {
            x_m: 0.,
            y_m: -0.35,
            heading_deg,
        };
        if seq == 5 {
            record.events.push(SessionEvent::ClearMap {
                mono_ms: captured_ms,
            });
            sim.reset_map(captured_ms).map_err(|e| e.to_string())?;
        }
        if seq == 4 {
            estimate.right_offset_m = 0.015625;
            record.events.push(SessionEvent::Calibration {
                mono_ms: captured_ms,
                mount: (&estimate).into(),
            });
        }
        record.events.push(SessionEvent::Pose {
            mono_ms: captured_ms,
            pose: pose.into(),
            label: None,
        });
        // Suppress one map update and drop sweep 3. Sweep 4 reaches the
        // recorder 40 ms after capture, behind the integration toggle.
        let available_ms = captured_ms + if seq == 4 { 40 } else { 0 };
        if matches!(seq, 2 | 4) {
            record.events.push(SessionEvent::Integration {
                mono_ms: available_ms,
                enabled: seq != 2,
            });
        }
        let samples = room.simulate_scan_at(pose, &physical, (0..480).map(|i| i as f64 * 0.75));
        record.events.push(SessionRecord::scan_event(
            seq,
            captured_ms,
            0,
            &packets(&samples),
        ));
        sim.ingest(
            available_ms,
            Scan {
                seq,
                captured_ms,
                pose,
                mount: estimate.clone(),
                samples,
                integrate_map: seq != 2,
            },
        )
        .map_err(|e| e.to_string())?;
        points.push(sim.snapshot());
    }
    Ok((points, record))
}
