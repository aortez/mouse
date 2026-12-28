//! Persistent sparse surface tracks. Each update is a separate, stationary
//! window at a supplied chassis pose. Never use retirement as clearance.
mod footprint;
pub mod recheck;
use crate::{
    landmarks::{MapPose, Point},
    local_map::{FLOOR_BAND_MM, Kind, LOW_LIMIT_MM, LocalMap, NEAR_MM, Surface},
    tof::{Grid, Mount, ZONE_DEG},
};
pub use footprint::{Footprint, PAD_MM};
use serde::Serialize;

pub const REVISIT_MS: u64 = 10_000;
pub const RETIRE_WINDOWS: usize = 3;
/// Short offline experiments. Stop accepting new IDs instead of forgetting old ones.
pub const MAX_TRACKS: usize = 128;
const MATCH_MM: f64 = 90.;

#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Source {
    Recorded,
    Simulated,
}

#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum State {
    Observed,
    Remembered,
    Recheck,
    Retired,
}

#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Evidence {
    Hit,
    /// A stable unpaired low return near prior support. Never a new hit.
    Isolated,
    OutOfView,
    NoDepth,
    Inconclusive,
    BeyondSurface,
    Retired,
}

#[derive(Debug, Clone, Serialize)]
pub struct Track {
    pub id: usize,
    pub kind: Kind,
    pub state: State,
    pub evidence: Evidence,
    /// Millimetres right, forward and up in a fixed world frame.
    pub center_mm: [f64; 3],
    /// Independent estimate from physical hits only, when available.
    pub recorded_center_mm: Option<[f64; 3]>,
    /// Fraction of depth frames supporting the weakest zone in the latest hit.
    pub last_hit_support: f64,
    pub last_hit_source: Source,
    /// Locations of the original depth returns, independent of subsequent fits.
    pub anchors_mm: Vec<[f64; 3]>,
    pub footprint: Footprint,
    pub first_seen_ms: u64,
    pub last_seen_ms: u64,
    pub last_recorded_ms: Option<u64>,
    pub recorded_hits: usize,
    pub simulated_hits: usize,
    pub laser_supported_hits: usize,
    pub beyond_windows: usize,
    pub retired_ms: Option<u64>,
    last_vote_source: Option<Source>,
}

pub struct Window<'a> {
    pub pose: MapPose,
    pub start_ms: u64,
    pub end_ms: u64,
    pub source: Source,
    pub mount: Mount,
    pub depths: &'a [Grid],
    pub scans: &'a [Vec<[f64; 2]>],
}

#[derive(Debug, Serialize)]
pub struct Snapshot {
    pub pose: MapPose,
    pub start_ms: u64,
    pub end_ms: u64,
    pub source: Source,
    pub tracks: Vec<Track>,
    /// Stable ID per raw local surface.
    pub surface_ids: Vec<usize>,
    /// The original single-window map, including unsupported gaps.
    pub local: LocalMap,
}

impl Snapshot {
    pub fn observed_low(&self) -> bool {
        self.tracks
            .iter()
            .any(|t| t.kind == Kind::Low && t.state == State::Observed)
    }
}

#[derive(Default)]
pub struct Memory {
    tracks: Vec<Track>,
    end_ms: Option<u64>,
    scanner_offset_m: Option<(f64, f64)>,
}

pub fn sensor_origin(pose: MapPose, mount: Mount) -> Point {
    sensor_origin_with_scanner(pose, mount, None)
}

pub fn sensor_origin_with_scanner(
    pose: MapPose,
    mount: Mount,
    scanner_offset_m: Option<(f64, f64)>,
) -> Point {
    let (fwd, right) = scanner_offset_m.unwrap_or_else(|| {
        let lidar = crate::rig::SensorRig::from_depth(mount)
            .unwrap_or_default()
            .lidar();
        (lidar.forward_offset_m, lidar.right_offset_m)
    });
    pose.world(fwd + mount.forward_mm * 0.001, right)
}

pub fn world_mm(pose: MapPose, mount: Mount, p: [f64; 3]) -> [f64; 3] {
    world_mm_with_scanner(pose, mount, p, None)
}

pub fn world_mm_with_scanner(
    pose: MapPose,
    mount: Mount,
    [x, y, z]: [f64; 3],
    scanner_offset_m: Option<(f64, f64)>,
) -> [f64; 3] {
    let origin = sensor_origin_with_scanner(pose, mount, scanner_offset_m);
    let p = MapPose {
        position: origin,
        ..pose
    }
    .world(y * 0.001, x * 0.001);
    [p.x_m * 1000., p.y_m * 1000., z]
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

// The closest zone must actually cover the original surface, above the floor.
// Use axial depth along that ray, not 3D distance or horizontal range.
fn zone(mount: Mount, p: [f64; 3]) -> Option<(usize, usize, f64)> {
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let mut best = (ZONE_DEG * 0.5).to_radians().cos();
    let mut found = None;
    for row in 0..8 {
        for col in 0..8 {
            let r = mount.ray(col, row);
            let t = dot(p, r) / dot(r, r);
            let cosine = dot(p, r) / (dot(p, p) * dot(r, r)).sqrt();
            if cosine > best && mount.height_mm + r[2] * t > FLOOR_BAND_MM {
                found = Some((row, col, t));
                best = cosine;
            }
        }
    }
    found
}

fn window_forward_mm(mount: Mount, scanner_offset_m: Option<(f64, f64)>) -> f64 {
    let lidar_fwd_m = scanner_offset_m.map_or_else(
        || {
            crate::rig::SensorRig::from_depth(mount)
                .unwrap_or_default()
                .lidar()
                .forward_offset_m
        },
        |(fwd, _)| fwd,
    );
    lidar_fwd_m * 1000. + mount.forward_mm
}

fn height([x, y, z]: [f64; 3], up: [f64; 3], win_fwd_mm: f64) -> f64 {
    x * up[0] + (y + win_fwd_mm) * up[1] + z * up[2]
}

fn evidence(track: &Track, w: &Window, map: &LocalMap, up: [f64; 3]) -> Evidence {
    evidence_with_scanner(track, w, map, up, None)
}

fn evidence_with_scanner(
    track: &Track,
    w: &Window,
    map: &LocalMap,
    up: [f64; 3],
    scanner_offset_m: Option<(f64, f64)>,
) -> Evidence {
    if w.depths.len() < 5
        || w.depths
            .iter()
            .flatten()
            .flatten()
            .all(|d| !(1..4000).contains(d))
    {
        return Evidence::NoDepth;
    }
    // A small change in viewpoint can leave just one zone on a low face.
    // Compare measured return locations, even when the other anchors are
    // outside coverage. A nearby singleton only vetoes removal.
    if track.kind == Kind::Low
        && map.samples.iter().any(|s| {
            if s.kind != Kind::Isolated || s.tof_xyz_mm[2] >= LOW_LIMIT_MM {
                return false;
            }
            let p = world_mm_with_scanner(w.pose, w.mount, s.tof_xyz_mm, scanner_offset_m);
            track
                .footprint
                .support_mm
                .iter()
                .any(|&a| distance(a, p) <= 45.)
        })
    {
        return Evidence::Isolated;
    }
    if track.footprint.support_truncated {
        return Evidence::Inconclusive;
    }
    let sensor = MapPose {
        position: sensor_origin_with_scanner(w.pose, w.mount, scanner_offset_m),
        ..w.pose
    };
    let mut zones = [false; 64];
    let mut well_supported = false;
    let win_fwd_mm = window_forward_mm(w.mount, scanner_offset_m);
    for &[x, y, z] in &track.footprint.support_mm {
        let (f, r) = sensor.local(Point::new(x * 0.001, y * 0.001));
        let Some((row, col, t)) = zone(w.mount, [r * 1000., f * 1000., z - w.mount.height_mm])
        else {
            // Inside the horizontal field, an edge between rays or a zone
            // merging with the floor is ambiguous even when facing the box.
            let bearing = r.atan2(f).to_degrees() - w.mount.yaw_right_deg;
            return if bearing.abs() <= 4. * ZONE_DEG {
                Evidence::Inconclusive
            } else {
                Evidence::OutOfView
            };
        };
        // Only low surfaces support retirement. Require independent nearby
        // floor support and no remaining raised or isolated return in the way.
        let mut floor = false;
        for s in &map.samples {
            let d = distance(s.tof_xyz_mm, [r * 1000., f * 1000., z]);
            if s.kind == Kind::Floor {
                floor |= d <= 50. && height(s.tof_xyz_mm, up, win_fwd_mm).abs() <= FLOOR_BAND_MM;
            } else if d <= 45. {
                return Evidence::Inconclusive;
            }
        }
        if track.kind != Kind::Low || !floor {
            return Evidence::Inconclusive;
        }
        // Apparent ranges through the floor can be mixed-zone returns.
        // Require plausible samples in every zone and one well-supported zone.
        let mut valid = 0;
        let mut longer = 0;
        let slope = w.mount.ray(col, row)[2];
        for grid in w.depths {
            let d = grid[row][col];
            if (1..4000).contains(&d) {
                if f64::from(d) < t + 60. {
                    return Evidence::Inconclusive;
                }
                valid += 1;
                if w.mount.height_mm + slope * f64::from(d) >= -FLOOR_BAND_MM {
                    longer += 1;
                }
            }
        }
        if valid * 5 < w.depths.len() * 4 || longer < 3 {
            return Evidence::Inconclusive;
        }
        well_supported |= longer * 10 >= w.depths.len() * 7;
        zones[row * 8 + col] = true;
    }
    if well_supported && zones.iter().filter(|&&v| v).count() >= 2 {
        Evidence::BeyondSurface
    } else {
        Evidence::Inconclusive
    }
}

impl Track {
    fn match_distance(&self, kind: Kind, center: [f64; 3]) -> Option<f64> {
        let d = distance(self.center_mm, center);
        (self.state != State::Retired
            && kind == self.kind
            && d <= MATCH_MM
            && (self.center_mm[2] - center[2]).abs() <= 80.)
            .then_some(d)
    }

    fn new(
        id: usize,
        s: &Surface,
        w: &Window,
        map: &LocalMap,
        scanner_offset_m: Option<(f64, f64)>,
    ) -> Self {
        let anchors_mm = s
            .samples
            .iter()
            .map(|&i| {
                world_mm_with_scanner(w.pose, w.mount, map.samples[i].tof_xyz_mm, scanner_offset_m)
            })
            .collect();
        Self {
            id,
            kind: s.kind,
            center_mm: world_mm_with_scanner(w.pose, w.mount, s.center_mm, scanner_offset_m),
            recorded_center_mm: None,
            last_hit_support: 0.,
            last_hit_source: w.source,
            anchors_mm,
            footprint: Footprint::new(),
            state: State::Observed,
            evidence: Evidence::Hit,
            first_seen_ms: w.end_ms,
            last_seen_ms: w.end_ms,
            last_recorded_ms: None,
            recorded_hits: 0,
            simulated_hits: 0,
            laser_supported_hits: 0,
            beyond_windows: 0,
            retired_ms: None,
            last_vote_source: None,
        }
    }

    fn observe(
        &mut self,
        s: &Surface,
        w: &Window,
        map: &LocalMap,
        scanner_offset_m: Option<(f64, f64)>,
    ) {
        self.state = State::Observed;
        self.evidence = Evidence::Hit;
        self.beyond_windows = 0;
        self.last_vote_source = None;
        self.last_seen_ms = w.end_ms;
        self.last_hit_source = w.source;
        self.last_hit_support = s
            .samples
            .iter()
            .map(|&i| map.samples[i].frames)
            .min()
            .unwrap_or(0) as f64
            / w.depths.len() as f64;
        // Keep the physical collision layer independent of synthetic revisits.
        if w.source == Source::Recorded && self.recorded_hits == 0 && self.simulated_hits > 0 {
            self.footprint = Footprint::new();
            self.anchors_mm = s
                .samples
                .iter()
                .map(|&i| {
                    world_mm_with_scanner(
                        w.pose,
                        w.mount,
                        map.samples[i].tof_xyz_mm,
                        scanner_offset_m,
                    )
                })
                .collect();
        }
        if w.source == Source::Recorded || self.recorded_hits == 0 {
            self.footprint.add(w.pose, map, s, scanner_offset_m);
        }
        let center = world_mm_with_scanner(w.pose, w.mount, s.center_mm, scanner_offset_m);
        match w.source {
            Source::Recorded => {
                self.last_recorded_ms = Some(w.end_ms);
                self.recorded_hits += 1;
                for (value, new) in self
                    .recorded_center_mm
                    .get_or_insert(center)
                    .iter_mut()
                    .zip(center)
                {
                    *value += (new - *value) / self.recorded_hits as f64;
                }
            }
            Source::Simulated => self.simulated_hits += 1,
        }
        self.laser_supported_hits += usize::from(s.matched > 0);
        let n = (self.recorded_hits + self.simulated_hits) as f64;
        for (v, new) in self.center_mm.iter_mut().zip(center) {
            *v += (new - *v) / n;
        }
    }

    fn miss(
        &mut self,
        w: &Window,
        map: &LocalMap,
        up: [f64; 3],
        scanner_offset_m: Option<(f64, f64)>,
    ) {
        if self.state == State::Retired {
            self.evidence = Evidence::Retired;
            return;
        }
        self.evidence = evidence_with_scanner(self, w, map, up, scanner_offset_m);
        if self.last_vote_source != Some(w.source) {
            self.beyond_windows = 0;
        }
        self.last_vote_source = Some(w.source);
        // Synthetic counterfactuals cannot close a track that has a physical hit.
        if self.evidence == Evidence::BeyondSurface
            && (self.recorded_hits == 0 || w.source == Source::Recorded)
        {
            self.beyond_windows += 1;
        } else {
            self.beyond_windows = 0;
        }
        self.state = if self.beyond_windows >= RETIRE_WINDOWS {
            self.retired_ms = Some(w.end_ms);
            State::Retired
        } else if self.state == State::Recheck
            || matches!(self.evidence, Evidence::Isolated | Evidence::BeyondSurface)
            || w.end_ms - self.last_seen_ms >= REVISIT_MS
        {
            State::Recheck
        } else {
            State::Remembered
        };
    }
}

impl Memory {
    pub fn tracks(&self) -> &[Track] {
        &self.tracks
    }

    /// Record the LD19 scanner pivot offset `(forward_m, right_m)` so custom
    /// depth mounts (such as `--depth-profile`) project accurately into world
    /// coordinates instead of defaulting to `SensorRig::Original`.
    pub fn set_scanner_offset(&mut self, forward_m: f64, right_m: f64) {
        self.scanner_offset_m = Some((forward_m, right_m));
    }

    /// An outage breaks a series of removal observations without inventing
    /// a pose, a depth grid or a new sighting.
    pub fn interrupt(&mut self) {
        for track in &mut self.tracks {
            if track.state != State::Retired {
                track.beyond_windows = 0;
                track.evidence = Evidence::NoDepth;
                if track.state == State::Observed {
                    track.state = State::Remembered;
                }
            }
        }
    }

    /// Process a disjoint time window. An invalid window leaves state unchanged.
    pub fn update(&mut self, w: Window<'_>) -> Result<Snapshot, &'static str> {
        self.apply(w, None)
    }

    /// Parked terrain mode for any valid forward ToF mount. The calibrated up
    /// direction can veto raw evidence but cannot create additional hits.
    pub fn update_low(&mut self, w: Window<'_>, up: [f64; 3]) -> Result<Snapshot, &'static str> {
        let length = up[0].hypot(up[1]).hypot(up[2]);
        if !w.mount.is_valid() || !(0.999..=1.001).contains(&length) || up[2] <= 0. {
            return Err("expected valid mount and calibrated up direction");
        }
        self.apply(w, Some(up))
    }

    fn apply(
        &mut self,
        w: Window<'_>,
        near_up: Option<[f64; 3]>,
    ) -> Result<Snapshot, &'static str> {
        if w.end_ms < w.start_ms || self.end_ms.is_some_and(|last| last >= w.start_ms) {
            return Err("memory windows must be ordered and non-overlapping");
        }
        if !w.pose.position.finite() || !w.pose.heading_deg.is_finite() {
            return Err("invalid chassis pose");
        }
        let mut local = LocalMap::build(w.mount, w.depths, w.scans);
        let scanner_offset_m = self.scanner_offset_m;
        let win_fwd_mm = window_forward_mm(w.mount, scanner_offset_m);
        if let Some(up) = near_up {
            local.surfaces.retain(|s| {
                s.kind == Kind::Low
                    && s.samples
                        .iter()
                        .any(|&i| local.samples[i].tof_xyz_mm[1] <= NEAR_MM)
            });
            // Use each patch, not the overall terrain classification. A
            // nearby wall can still be raised when a low patch is just floor.
            for s in &local.surfaces {
                if !s.samples.iter().any(|&i| {
                    let p = local.samples[i].tof_xyz_mm;
                    p[1] <= NEAR_MM && height(p, up, win_fwd_mm) > FLOOR_BAND_MM
                }) {
                    return Err("low surface conflicts with calibrated tilt");
                }
            }
        }
        // Globally nearest pairs first, with at most one update per ID per window.
        let mut pairs = Vec::new();
        for (j, s) in local.surfaces.iter().enumerate() {
            let center = world_mm_with_scanner(w.pose, w.mount, s.center_mm, scanner_offset_m);
            for (i, track) in self.tracks.iter().enumerate() {
                if let Some(d) = track.match_distance(s.kind, center) {
                    pairs.push((d, i, j));
                }
            }
        }
        pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut hit = vec![false; self.tracks.len()];
        let mut surface_ids = vec![0; local.surfaces.len()];
        for (_, i, j) in pairs {
            if !hit[i] && surface_ids[j] == 0 {
                hit[i] = true;
                surface_ids[j] = self.tracks[i].id;
            }
        }
        let new_ids = surface_ids.iter().filter(|&&id| id == 0).count();
        if self.tracks.len() + new_ids > MAX_TRACKS {
            return Err("track capacity exceeded in this map epoch");
        }
        for (&id, surface) in surface_ids.iter().zip(&local.surfaces) {
            if id != 0 {
                self.tracks[id - 1].observe(surface, &w, &local, scanner_offset_m);
            }
        }
        for (track, seen) in self.tracks.iter_mut().zip(hit) {
            if !seen {
                track.miss(
                    &w,
                    &local,
                    near_up.unwrap_or([0., 0., 1.]),
                    scanner_offset_m,
                );
            }
        }
        for (s, id) in local.surfaces.iter().zip(&mut surface_ids) {
            if *id == 0 {
                let mut track = Track::new(self.tracks.len() + 1, s, &w, &local, scanner_offset_m);
                track.observe(s, &w, &local, scanner_offset_m);
                *id = track.id;
                self.tracks.push(track);
            }
        }
        self.end_ms = Some(w.end_ms);
        Ok(Snapshot {
            pose: w.pose,
            source: w.source,
            start_ms: w.start_ms,
            end_ms: w.end_ms,
            tracks: self.tracks.clone(),
            surface_ids,
            local,
        })
    }
}

#[cfg(test)]
mod tests;
