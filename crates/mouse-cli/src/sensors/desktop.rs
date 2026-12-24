//! Read desktop session v1 in file order. Each scan freezes the calibration,
//! pose and integration mode in force immediately before that observation.

use std::io::BufRead;

use mouse_brain::{Config, LIDAR, Run, Scan, Source, Stamp, Timing};
use mouse_sim::ld19;
use moused::session::{SessionEvent, SessionRecord};

/// Session v1 has a single scan timestamp. The largest timestamp already
/// encountered is a lower bound on when that observation became available.
/// Do not sort by capture time or read ahead to the next pose.
pub(crate) fn read(
    input: impl BufRead,
    include_imu: bool,
    mut visit: impl FnMut(&Run) -> Result<(), String>,
) -> Result<Run, String> {
    let mut lines = input.lines().enumerate();
    let header = loop {
        let (_, line) = lines.next().ok_or("empty Mouse session")?;
        let line = line.map_err(|e| e.to_string())?;
        if !line.trim().is_empty() {
            break line;
        }
    };
    let mut meta = SessionRecord::from_ndjson(&header)?.meta()?;
    let mut run = Run::open(
        Source::Replay,
        Config {
            half_extent_m: meta.extent_m,
            cell_m: meta.cell_m,
            ..Config::default()
        },
    )
    .map_err(|e| e.to_string())?;
    let mut now = 0;
    let mut saw_scan = false;
    let mut imu = super::InertialInput::default();
    for (index, line) in lines {
        let line = line.map_err(|e| e.to_string())?;
        if line.trim().is_empty() {
            continue;
        }
        let event: SessionEvent =
            serde_json::from_str(&line).map_err(|e| format!("session line {}: {e}", index + 1))?;
        let time = match event {
            SessionEvent::Meta { .. } => return Err("duplicate session header".into()),
            SessionEvent::Calibration { mono_ms, mount } => {
                meta.mount = (&mount).into();
                mono_ms
            }
            SessionEvent::Pose { mono_ms, pose, .. } => {
                meta.pose = pose.into();
                mono_ms
            }
            SessionEvent::Integration { mono_ms, enabled } => {
                meta.integrate_map = enabled;
                mono_ms
            }
            SessionEvent::ClearMap { mono_ms } => {
                run.reset_map(now.max(mono_ms)).map_err(|e| e.to_string())?;
                visit(&run)?;
                mono_ms
            }
            SessionEvent::Telemetry(tel) => {
                if include_imu {
                    imu.add(
                        &mut run,
                        tel.mono_ms,
                        now.max(tel.mono_ms),
                        Timing::SessionHighWater,
                        tel.gz_raw,
                        tel.raw_esp32.as_deref(),
                    )?;
                    visit(&run)?;
                }
                tel.mono_ms
            }
            SessionEvent::Scan {
                seq,
                mono_ms,
                raw_hex,
                ..
            } => {
                let bytes = moused::hex_decode(&raw_hex)
                    .ok_or_else(|| format!("invalid raw_hex in scan {seq}"))?;
                let samples = ld19::decode(&bytes)
                    .frames
                    .into_iter()
                    .flat_map(|frame| frame.samples)
                    .collect();
                let mut stamp = Stamp::new(LIDAR, seq, mono_ms, "ld19", "inline");
                stamp.timing = Timing::SessionHighWater;
                stamp.available_ms = now.max(mono_ms);
                run.publish(
                    stamp,
                    Scan {
                        seq,
                        captured_ms: mono_ms,
                        pose: meta.pose,
                        mount: meta.mount.clone(),
                        integrate_map: meta.integrate_map,
                        samples,
                    },
                )
                .map_err(|e| format!("scan {seq}: {e}"))?;
                visit(&run)?;
                saw_scan = true;
                mono_ms
            }
        };
        now = now.max(time);
    }
    if !saw_scan && !imu.has_readings() {
        return Err("session contains no scans".into());
    }
    run.advance_to(now).map_err(|e| e.to_string())?;
    Ok(run)
}
