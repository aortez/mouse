//! First-class persistent NDJSON session recording and exact replay format.
//!
//! Captures the complete observation and operator-control timeline of a live or
//! recorded session: grid metadata, calibration (`Mount`) changes, chassis pose
//! updates, map-integration on/off decisions, explicit map clears, ESP32
//! telemetry timing, and raw LD19 scans.

use std::fs;
use std::path::Path;

use mouse_sim::{
    ld19::{self, Sample},
    occupancy::{Mount, OccupancyGrid, Pose},
};
use serde::{Deserialize, Serialize};

use crate::{hex_decode, hex_encode};

pub const SESSION_VERSION: u32 = 1;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SessionPose {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_deg: f64,
}

impl From<Pose> for SessionPose {
    fn from(p: Pose) -> Self {
        Self {
            x_m: p.x_m,
            y_m: p.y_m,
            heading_deg: p.heading_deg,
        }
    }
}

impl From<SessionPose> for Pose {
    fn from(p: SessionPose) -> Self {
        Self {
            x_m: p.x_m,
            y_m: p.y_m,
            heading_deg: p.heading_deg,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SessionMount {
    pub forward_deg: f64,
    pub forward_offset_m: f64,
    #[serde(default)]
    pub right_offset_m: f64,
    #[serde(default = "default_min_range_m")]
    pub min_range_m: f64,
    pub max_range_m: f64,
    pub masked_raw_deg: Vec<(f64, f64)>,
}

fn default_min_range_m() -> f64 {
    Mount::mouse().min_range_m
}

impl From<&Mount> for SessionMount {
    fn from(m: &Mount) -> Self {
        Self {
            forward_deg: m.forward_deg,
            forward_offset_m: m.forward_offset_m,
            right_offset_m: m.right_offset_m,
            min_range_m: m.min_range_m,
            max_range_m: m.max_range_m,
            masked_raw_deg: m.masked_raw_deg.clone(),
        }
    }
}

impl From<&SessionMount> for Mount {
    fn from(m: &SessionMount) -> Self {
        Self {
            forward_deg: m.forward_deg,
            forward_offset_m: m.forward_offset_m,
            right_offset_m: m.right_offset_m,
            min_range_m: m.min_range_m,
            max_range_m: m.max_range_m,
            masked_raw_deg: m.masked_raw_deg.clone(),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SessionTelemetry {
    pub mono_ms: u64,
    pub v_volts: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pan_deg: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tilt_deg: Option<f64>,
    pub odl_cm: f64,
    pub odr_cm: f64,
    pub l_mps: f64,
    pub r_mps: f64,
    pub gz_raw: i64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub raw_esp32: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum SessionEvent {
    Meta {
        version: u32,
        source: String,
        extent_m: f64,
        cell_m: f64,
        pose: SessionPose,
        integrate_map: bool,
        mount: SessionMount,
    },
    Calibration {
        mono_ms: u64,
        mount: SessionMount,
    },
    Pose {
        mono_ms: u64,
        pose: SessionPose,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        label: Option<String>,
    },
    Integration {
        mono_ms: u64,
        enabled: bool,
    },
    ClearMap {
        mono_ms: u64,
    },
    Telemetry(SessionTelemetry),
    Scan {
        seq: u64,
        mono_ms: u64,
        crc_errors: u64,
        raw_hex: String,
    },
}

#[derive(Clone, Debug)]
pub struct SessionMeta {
    pub source: String,
    pub extent_m: f64,
    pub cell_m: f64,
    pub pose: Pose,
    pub integrate_map: bool,
    pub mount: Mount,
}

#[derive(Clone, Debug)]
pub struct SessionFrame {
    pub seq: u64,
    pub mono_ms: u64,
    pub time_s: f64,
    pub phase: String,
    pub pose: Pose,
    pub mount: Mount,
    pub integrate_map: bool,
    pub clear_before: bool,
    pub crc_errors: u64,
    pub samples: Vec<Sample>,
    pub telemetry: Option<SessionTelemetry>,
}

#[derive(Clone, Debug)]
pub struct SessionReplayState {
    pub meta: SessionMeta,
    pub grid: OccupancyGrid,
    pub pose: Pose,
    pub mount: Mount,
    pub integrate_map: bool,
    pub last_samples: Vec<Sample>,
    pub telemetry: Option<SessionTelemetry>,
    pub frames: Vec<SessionFrame>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct SessionRecord {
    pub events: Vec<SessionEvent>,
}

impl SessionRecord {
    pub fn to_ndjson(&self) -> Result<String, String> {
        let mut out = String::new();
        for event in &self.events {
            let line = serde_json::to_string(event)
                .map_err(|e| format!("failed to serialize session event: {e}"))?;
            out.push_str(&line);
            out.push('\n');
        }
        Ok(out)
    }

    pub fn from_ndjson(text: &str) -> Result<Self, String> {
        let mut events = Vec::new();
        for (line_no, line) in text.lines().enumerate() {
            let trimmed = line.trim();
            if trimmed.is_empty() {
                continue;
            }
            let event: SessionEvent = serde_json::from_str(trimmed)
                .map_err(|e| format!("invalid session NDJSON at line {}: {e}", line_no + 1))?;
            events.push(event);
        }
        let record = Self { events };
        // Validate header & version eagerly.
        let _ = record.meta()?;
        Ok(record)
    }

    pub fn save(&self, path: &Path) -> Result<(), String> {
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent)
                .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
        }
        let body = self.to_ndjson()?;
        fs::write(path, body).map_err(|e| format!("cannot write {}: {e}", path.display()))
    }

    pub fn load(path: &Path) -> Result<Self, String> {
        let text =
            fs::read_to_string(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        Self::from_ndjson(&text)
    }

    pub fn meta(&self) -> Result<SessionMeta, String> {
        match self.events.first() {
            Some(SessionEvent::Meta {
                version,
                source,
                extent_m,
                cell_m,
                pose,
                integrate_map,
                mount,
            }) => {
                if *version != SESSION_VERSION {
                    return Err(format!(
                        "unsupported session version {version} (expected {SESSION_VERSION})"
                    ));
                }
                if !extent_m.is_finite()
                    || *extent_m <= 0.0
                    || !cell_m.is_finite()
                    || *cell_m <= 0.0
                {
                    return Err("session metadata has non-positive grid dimensions".into());
                }
                Ok(SessionMeta {
                    source: source.clone(),
                    extent_m: *extent_m,
                    cell_m: *cell_m,
                    pose: (*pose).into(),
                    integrate_map: *integrate_map,
                    mount: mount.into(),
                })
            }
            _ => Err("session recording must begin with a `meta` event".into()),
        }
    }

    /// Decode the event stream into chronological scan frames carrying exact
    /// pose, calibration, map-integration flag, clear-map marker, and telemetry.
    pub fn decode_frames(&self) -> Result<(SessionMeta, Vec<SessionFrame>), String> {
        let meta = self.meta()?;
        let mut pose = meta.pose;
        let mut mount = meta.mount.clone();
        let mut integrate_map = meta.integrate_map;
        let mut pose_idx = 1usize;
        let mut pose_label: Option<String> = None;
        let mut clear_pending = false;
        let mut latest_tel: Option<SessionTelemetry> = None;
        let mut first_mono_ms: Option<u64> = None;
        let mut frames = Vec::new();

        for event in self.events.iter().skip(1) {
            match event {
                SessionEvent::Meta { .. } => {
                    return Err("duplicate `meta` event in session recording".into());
                }
                SessionEvent::Calibration { mount: m, .. } => {
                    mount = m.into();
                }
                SessionEvent::Pose { pose: p, label, .. } => {
                    let next: Pose = (*p).into();
                    if next != pose || label.is_some() {
                        pose_idx += 1;
                    }
                    pose = next;
                    pose_label = label.clone();
                }
                SessionEvent::Integration { enabled, .. } => {
                    integrate_map = *enabled;
                }
                SessionEvent::ClearMap { .. } => {
                    clear_pending = true;
                }
                SessionEvent::Telemetry(tel) => {
                    latest_tel = Some(tel.clone());
                }
                SessionEvent::Scan {
                    seq,
                    mono_ms,
                    crc_errors,
                    raw_hex,
                } => {
                    let raw = hex_decode(raw_hex)
                        .ok_or_else(|| format!("invalid raw_hex in scan seq {seq}"))?;
                    let rec = ld19::decode(&raw);
                    let samples: Vec<Sample> =
                        rec.frames.into_iter().flat_map(|f| f.samples).collect();
                    if samples.is_empty() {
                        return Err(format!("scan seq {seq} decoded zero LD19 samples"));
                    }
                    let origin = *first_mono_ms.get_or_insert(*mono_ms);
                    let time_s = mono_ms.saturating_sub(origin) as f64 / 1000.0;
                    let base_phase = match &pose_label {
                        Some(label) => format!("{pose_idx} · {label}"),
                        None => format!(
                            "{pose_idx} · ({:+.2}, {:+.2}, {:+.0}°)",
                            pose.x_m, pose.y_m, pose.heading_deg
                        ),
                    };
                    let phase = if integrate_map {
                        base_phase
                    } else {
                        format!("{base_phase} [paused]")
                    };
                    frames.push(SessionFrame {
                        seq: *seq,
                        mono_ms: *mono_ms,
                        time_s,
                        phase,
                        pose,
                        mount: mount.clone(),
                        integrate_map,
                        clear_before: std::mem::take(&mut clear_pending),
                        crc_errors: *crc_errors,
                        samples,
                        telemetry: latest_tel.clone(),
                    });
                }
            }
        }

        Ok((meta, frames))
    }

    /// Replay every recorded event deterministically and return the final belief
    /// state, pose, active calibration, latest scan samples, and telemetry.
    pub fn replay_final(&self) -> Result<SessionReplayState, String> {
        let (meta, frames) = self.decode_frames()?;
        let mut grid = OccupancyGrid::centered(meta.extent_m, meta.cell_m);
        let mut pose = meta.pose;
        let mut mount = meta.mount.clone();
        let mut integrate_map = meta.integrate_map;
        let mut last_samples = Vec::new();
        let mut telemetry = None;

        for frame in &frames {
            if frame.clear_before {
                grid.reset();
            }
            if frame.integrate_map {
                grid.integrate_scan(frame.pose, &frame.mount, &frame.samples);
            }
            pose = frame.pose;
            mount = frame.mount.clone();
            integrate_map = frame.integrate_map;
            last_samples = frame.samples.clone();
            if frame.telemetry.is_some() {
                telemetry = frame.telemetry.clone();
            }
        }

        // Apply any trailing state changes recorded after the final scan.
        for event in self.events.iter().rev() {
            match event {
                SessionEvent::Scan { .. } => break,
                SessionEvent::ClearMap { .. } => {
                    grid.reset();
                    break;
                }
                _ => {}
            }
        }

        Ok(SessionReplayState {
            meta,
            grid,
            pose,
            mount,
            integrate_map,
            last_samples,
            telemetry,
            frames,
        })
    }

    /// Convenience helper to construct a `Scan` event directly from raw LD19 packet bytes.
    pub fn scan_event(seq: u64, mono_ms: u64, crc_errors: u64, raw_bytes: &[u8]) -> SessionEvent {
        SessionEvent::Scan {
            seq,
            mono_ms,
            crc_errors,
            raw_hex: hex_encode(raw_bytes),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mouse_sim::{
        frontier::{ExplorePolicy, recommend_views},
        learned_nav::NavNet,
        occupancy::DEFAULT_CELL_M,
        polar::{PolarObservation, drive_toward_view},
    };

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

    fn synthetic_revolution(range_mm: u16) -> Vec<u8> {
        let mut out = Vec::new();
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
                pkt[pos..pos + 2].copy_from_slice(&range_mm.to_le_bytes());
                pkt[pos + 2] = 210;
            }
            pkt[42..44].copy_from_slice(&((end_deg * 100.0).round() as u16).to_le_bytes());
            pkt[44..46].copy_from_slice(&(step as u16).to_le_bytes());
            pkt[46] = crc8(&pkt[..46]);
            out.extend_from_slice(&pkt);
        }
        out
    }

    #[test]
    fn ndjson_session_round_trip_reproduces_exact_grid_views_and_controllers() {
        let mount_a = Mount::mouse();
        let mount_b = Mount {
            forward_offset_m: 0.085,
            masked_raw_deg: Vec::new(),
            ..Mount::mouse()
        };
        let pose_a = Pose {
            x_m: 0.0,
            y_m: 0.0,
            heading_deg: 0.0,
        };
        let pose_b = Pose {
            x_m: 0.25,
            y_m: -0.15,
            heading_deg: 45.0,
        };

        let rev1 = synthetic_revolution(1200);
        let rev_paused = synthetic_revolution(450); // Would corrupt map if mistakenly integrated!
        let rev2 = synthetic_revolution(1350);

        // Build reference live state directly.
        let mut live_grid = OccupancyGrid::centered(2.5, DEFAULT_CELL_M);
        let samples1: Vec<Sample> = ld19::decode(&rev1)
            .frames
            .into_iter()
            .flat_map(|f| f.samples)
            .collect();
        let samples2: Vec<Sample> = ld19::decode(&rev2)
            .frames
            .into_iter()
            .flat_map(|f| f.samples)
            .collect();
        live_grid.integrate_scan(pose_a, &mount_a, &samples1);
        // rev_paused skipped while integrate_map == false!
        live_grid.integrate_scan(pose_b, &mount_b, &samples2);

        let record = SessionRecord {
            events: vec![
                SessionEvent::Meta {
                    version: SESSION_VERSION,
                    source: "live".into(),
                    extent_m: 2.5,
                    cell_m: DEFAULT_CELL_M,
                    pose: pose_a.into(),
                    integrate_map: true,
                    mount: (&mount_a).into(),
                },
                SessionEvent::Telemetry(SessionTelemetry {
                    mono_ms: 90,
                    v_volts: 12.24,
                    pan_deg: None,
                    tilt_deg: None,
                    odl_cm: 0.0,
                    odr_cm: 0.0,
                    l_mps: 0.0,
                    r_mps: 0.0,
                    gz_raw: -11,
                    raw_esp32: None,
                }),
                SessionRecord::scan_event(1, 100, 0, &rev1),
                SessionEvent::Integration {
                    mono_ms: 150,
                    enabled: false,
                },
                SessionRecord::scan_event(2, 200, 0, &rev_paused),
                SessionEvent::Pose {
                    mono_ms: 250,
                    pose: pose_b.into(),
                    label: Some("Station B".into()),
                },
                SessionEvent::Calibration {
                    mono_ms: 260,
                    mount: (&mount_b).into(),
                },
                SessionEvent::Integration {
                    mono_ms: 270,
                    enabled: true,
                },
                SessionEvent::Telemetry(SessionTelemetry {
                    mono_ms: 295,
                    v_volts: 12.21,
                    pan_deg: None,
                    tilt_deg: None,
                    odl_cm: 30.0,
                    odr_cm: 29.0,
                    l_mps: 0.0,
                    r_mps: 0.0,
                    gz_raw: -7,
                    raw_esp32: None,
                }),
                SessionRecord::scan_event(3, 300, 1, &rev2),
            ],
        };

        let ndjson = record.to_ndjson().unwrap();
        let parsed = SessionRecord::from_ndjson(&ndjson).unwrap();
        assert_eq!(parsed, record);

        let replayed = parsed.replay_final().unwrap();
        assert_eq!(replayed.frames.len(), 3);
        assert!(replayed.frames[0].integrate_map);
        assert!(!replayed.frames[1].integrate_map);
        assert!(replayed.frames[2].integrate_map);
        assert_eq!(replayed.frames[2].mount, mount_b);
        assert_eq!(replayed.frames[2].pose, pose_b);
        assert!((replayed.frames[2].time_s - 0.200).abs() < 1e-9);
        assert_eq!(
            replayed.telemetry.as_ref().map(|t| (t.mono_ms, t.gz_raw)),
            Some((295, -7))
        );

        // Bit-identical occupancy map log-odds and frontiers.
        assert_eq!(replayed.grid.counts(), live_grid.counts());
        assert_eq!(replayed.grid.frontiers(), live_grid.frontiers());
        for r in 0..live_grid.rows() {
            for c in 0..live_grid.cols() {
                assert_eq!(
                    replayed.grid.log_odds(c, r).to_bits(),
                    live_grid.log_odds(c, r).to_bits()
                );
            }
        }

        // Identical viewpoint recommendations and controller outputs.
        let live_views = recommend_views(&live_grid, pose_b, &mount_b, ExplorePolicy::Geometry);
        let replay_views = recommend_views(
            &replayed.grid,
            replayed.pose,
            &replayed.mount,
            ExplorePolicy::Geometry,
        );
        assert_eq!(live_views.len(), replay_views.len());
        for (a, b) in live_views.iter().zip(&replay_views) {
            assert_eq!(a.id, b.id);
            assert_eq!(a.kind, b.kind);
            assert_eq!(a.pose, b.pose);
            assert_eq!(a.travel_m.to_bits(), b.travel_m.to_bits());
            assert_eq!(a.predicted_unknown_cells, b.predicted_unknown_cells);
            assert_eq!(a.geometry_score.to_bits(), b.geometry_score.to_bits());
        }

        let goal = (0.85, 0.35);
        let live_polar = PolarObservation::from_scan(pose_b, &mount_b, &samples2, Some(goal));
        let replay_polar = PolarObservation::from_scan(
            replayed.pose,
            &replayed.mount,
            &replayed.last_samples,
            Some(goal),
        );
        assert_eq!(live_polar.to_features(), replay_polar.to_features());

        let live_scripted = drive_toward_view(pose_b, &live_polar, goal, goal, 0.0);
        let replay_scripted = drive_toward_view(replayed.pose, &replay_polar, goal, goal, 0.0);
        assert_eq!(live_scripted, replay_scripted);

        let net = NavNet::pretrained();
        let live_learned = net.drive_toward_view(pose_b, &live_polar, goal, 0.0);
        let replay_learned = net.drive_toward_view(replayed.pose, &replay_polar, goal, 0.0);
        assert_eq!(live_learned, replay_learned);
    }
}
