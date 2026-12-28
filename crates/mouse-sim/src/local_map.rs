//! Sparse 3D surface observations from one stationary pose. Output coordinates
//! are millimetres right, forward and up from the floor below the ToF window.
//! Missing data never contributes free space. No box model or camera required.
use crate::tof::{Grid, Mount, ZONE_DEG};
use serde::{Deserialize, Serialize};

pub const LASER_HEIGHT_MM: f64 = 165.;
pub const HALF_WIDTH_MM: f64 = 750.;
pub const LENGTH_MM: f64 = 1200.;
pub const FLOOR_BAND_MM: f64 = 20.;
pub const LOW_LIMIT_MM: f64 = 100.;
/// Forward range of the parked terrain summary, measured from the ToF window.
pub const NEAR_MM: f64 = 650.;
const MATCH_MM: f64 = 45.;
pub(crate) const DEPTH_BAND_MM: u16 = 30;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    Floor,
    /// Stable height without a neighbouring depth measurement.
    Isolated,
    /// The highest sampled return in this patch is below 100 mm.
    Low,
    Raised,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct LaserHit {
    pub xyz_mm: [f64; 3],
    pub sweeps: usize,
    pub bearing_bin_deg: i16,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct Sample {
    pub row: usize,
    pub col: usize,
    /// Axial median from the supported zone, before projection.
    pub depth_mm: u16,
    pub frames: usize,
    /// Projected median before association with the LD19.
    pub tof_xyz_mm: [f64; 3],
    /// Horizontal position of a nearby repeated laser return when corroborated.
    /// The vertical coordinate always comes from the ToF ray.
    pub xyz_mm: [f64; 3],
    pub laser_index: Option<usize>,
    pub kind: Kind,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct Surface {
    pub kind: Kind,
    /// Indices into LocalMap.samples, never a bounding volume.
    pub samples: Vec<usize>,
    pub matched: usize,
    pub center_mm: [f64; 3],
    pub height_span_mm: [f64; 2],
}

#[derive(Debug, Serialize, Deserialize)]
pub struct LocalMap {
    pub mount: Mount,
    pub lidar_origin_mm: [f64; 3],
    pub depth_frames: usize,
    pub sweeps: usize,
    pub lidar: Vec<LaserHit>,
    pub samples: Vec<Sample>,
    pub surfaces: Vec<Surface>,
}

fn in_view(x: f64, y: f64) -> bool {
    x.abs() <= HALF_WIDTH_MM && (0.0..=LENGTH_MM).contains(&y)
}

// Demand repeat observations and a clear majority across the window, including misses.
fn supported(n: usize, total: usize) -> bool {
    n >= 3 && n * 10 >= total * 7
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// One vote per revolution per degree. Preserve depth discontinuities by using
/// an actual return near the median, never interpolating across a gap.
fn laser_map(scans: &[Vec<[f64; 2]>], offset: f64, height: f64) -> Vec<LaserHit> {
    let mut bins: [Vec<_>; 181] = std::array::from_fn(|_| Vec::new());
    for scan in scans {
        let mut closest = [None; 181];
        for &[x, y] in scan {
            if y <= 0. || !in_view(x, y - offset) {
                continue;
            }
            let bin = (90. + x.atan2(y).to_degrees().round()) as usize;
            let range = x.hypot(y);
            let slot = &mut closest[bin];
            if slot.is_none_or(|(previous, _)| range < previous) {
                *slot = Some((range, [x, y - offset, height]));
            }
        }
        for (bin, vote) in bins.iter_mut().zip(closest) {
            bin.extend(vote);
        }
    }
    let mut hits = Vec::new();
    for (i, mut bin) in bins.into_iter().enumerate() {
        if !supported(bin.len(), scans.len()) {
            continue;
        }
        bin.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        let (mid, xyz_mm) = bin[bin.len() / 2];
        let sweeps = bin
            .iter()
            .filter(|(range, _)| (range - mid).abs() <= 25.)
            .count();
        if supported(sweeps, scans.len()) {
            hits.push(LaserHit {
                xyz_mm,
                sweeps,
                bearing_bin_deg: i as i16 - 90,
            });
        }
    }
    hits
}

/// Require two consecutive, spatially close laser bins inside the zone's
/// horizontal footprint. A distant wall never cancels a nearer low return.
fn anchor(xyz: [f64; 3], lidar: &[LaserHit]) -> Option<usize> {
    let bearing = xyz[0].atan2(xyz[1]);
    let near = |p: [f64; 3]| {
        distance(xyz, p) <= MATCH_MM
            && (p[0].atan2(p[1]) - bearing).to_degrees().abs() <= ZONE_DEG / 2.
    };
    let mut best = None;
    let mut error = f64::INFINITY;
    for (i, pair) in lidar.windows(2).enumerate() {
        if pair[1].bearing_bin_deg - pair[0].bearing_bin_deg != 1
            || !near(pair[0].xyz_mm)
            || !near(pair[1].xyz_mm)
            || distance(pair[0].xyz_mm, pair[1].xyz_mm) > 40.
        {
            continue;
        }
        for (k, hit) in pair.iter().enumerate() {
            let d = distance(xyz, hit.xyz_mm);
            if d < error {
                error = d;
                best = Some(i + k);
            }
        }
    }
    best
}

fn depth_sample(mount: Mount, frames: &[Grid], row: usize, col: usize) -> Option<Sample> {
    let mut depths: Vec<_> = frames
        .iter()
        .map(|grid| grid[row][col])
        .filter(|v| (1..4000).contains(v))
        .collect();
    if !supported(depths.len(), frames.len()) {
        return None;
    }
    let mid = depths.len() / 2;
    let depth = *depths.select_nth_unstable(mid).1;
    let [x, y, z] = mount.point(col, row, depth)?;
    let y = y - mount.forward_mm;
    if !in_view(x, y) || z < -FLOOR_BAND_MM {
        return None;
    }
    let floor = z <= FLOOR_BAND_MM;
    let n = depths
        .iter()
        .filter(|&&v| {
            v.abs_diff(depth) <= DEPTH_BAND_MM
                && mount
                    .point(col, row, v)
                    .is_some_and(|[_, _, h]| h >= -FLOOR_BAND_MM && (h <= FLOOR_BAND_MM) == floor)
        })
        .count();
    if !supported(n, frames.len()) {
        return None;
    }
    let raw = [x, y, z];
    Some(Sample {
        row,
        col,
        depth_mm: depth,
        frames: n,
        tof_xyz_mm: raw,
        xyz_mm: raw,
        laser_index: None,
        kind: if floor { Kind::Floor } else { Kind::Isolated },
    })
}

/// Only join consecutive samples of one surface. Test the unfused depths so
/// association cannot pull separated objects together.
pub fn neighbors(a: &Sample, b: &Sample) -> bool {
    if a.row.abs_diff(b.row) + a.col.abs_diff(b.col) != 1 {
        return false;
    }
    let p = a.tof_xyz_mm;
    let q = b.tof_xyz_mm;
    let spacing = 25. + 0.19 * p[1].min(q[1]);
    (p[1] - q[1]).abs() <= 65. && distance(p, q).hypot(p[2] - q[2]) <= spacing
}

/// Do not attach a short object to a wall or overhang based on XY alone.
/// In each column require two connected returns straddling the laser plane.
fn fuse(group: &[usize], samples: &mut [Sample], lidar: &[LaserHit], height: f64) {
    let mut crosses = [false; 8];
    for &i in group {
        let a = &samples[i];
        if a.tof_xyz_mm[2] >= height
            && group.iter().any(|&j| {
                let b = &samples[j];
                a.col == b.col && b.tof_xyz_mm[2] <= height && neighbors(a, b)
            })
        {
            crosses[a.col] = true;
        }
    }
    for &i in group {
        let s = &mut samples[i];
        if crosses[s.col]
            && let Some(k) = anchor(s.tof_xyz_mm, lidar)
        {
            let [x, y, _] = lidar[k].xyz_mm;
            s.xyz_mm = [x, y, s.tof_xyz_mm[2]];
            s.laser_index = Some(k);
        }
    }
}

fn surfaces(samples: &mut [Sample], lidar: &[LaserHit], height: f64) -> Vec<Surface> {
    let mut visited = [false; 64];
    let mut result = vec![];
    for i in 0..samples.len() {
        if visited[i] || samples[i].kind == Kind::Floor {
            continue;
        }
        let mut group = vec![i];
        visited[i] = true;
        let mut j = 0;
        while j < group.len() {
            for (k, b) in samples.iter().enumerate() {
                if !visited[k] && b.kind != Kind::Floor && neighbors(&samples[group[j]], b) {
                    group.push(k);
                    visited[k] = true;
                }
            }
            j += 1;
        }
        if group.len() < 2 {
            continue;
        }
        fuse(&group, samples, lidar, height);
        let surface = Surface::from_samples(group, samples);
        for &k in &surface.samples {
            samples[k].kind = surface.kind;
        }
        result.push(surface);
    }
    result.sort_by(|a, b| a.center_mm[1].total_cmp(&b.center_mm[1]));
    result
}

impl Surface {
    /// Summarise measured samples without inventing returns or laser matches.
    pub(crate) fn from_samples(group: Vec<usize>, samples: &[Sample]) -> Self {
        debug_assert!(group.len() >= 2);
        let mut min_z = f64::INFINITY;
        let mut max_z = 0_f64;
        let mut sum = [0.; 3];
        let mut matched = 0;
        for &k in &group {
            let sample = &samples[k];
            min_z = min_z.min(sample.xyz_mm[2]);
            max_z = max_z.max(sample.xyz_mm[2]);
            for (s, v) in sum.iter_mut().zip(sample.xyz_mm) {
                *s += v;
            }
            matched += usize::from(sample.laser_index.is_some());
        }
        let kind = if max_z < LOW_LIMIT_MM {
            Kind::Low
        } else {
            Kind::Raised
        };
        Self {
            kind,
            center_mm: sum.map(|s| s / group.len() as f64),
            height_span_mm: [min_z, max_z],
            samples: group,
            matched,
        }
    }
}

impl LocalMap {
    /// Depth and complete scanner-centred [right, forward] mm sweeps must come
    /// from the same stationary interval. This function has no pose integrator.
    pub fn build(mount: Mount, depths: &[Grid], scans: &[Vec<[f64; 2]>]) -> Self {
        let height = crate::rig::SensorRig::from_depth(mount)
            .unwrap_or_default()
            .laser_height_mm();
        Self::build_with_laser_height(mount, height, depths, scans)
    }

    /// Build a stationary local map with an explicit LiDAR plane height for
    /// custom front depth profiles that override the built-in rig ToF mount.
    pub fn build_with_laser_height(
        mount: Mount,
        laser_height_mm: f64,
        depths: &[Grid],
        scans: &[Vec<[f64; 2]>],
    ) -> Self {
        let lidar = laser_map(scans, mount.forward_mm, laser_height_mm);
        let mut samples = Vec::new();
        for row in 0..8 {
            for col in 0..8 {
                if let Some(sample) = depth_sample(mount, depths, row, col) {
                    samples.push(sample);
                }
            }
        }
        let surfaces = surfaces(&mut samples, &lidar, laser_height_mm);
        Self {
            mount,
            lidar_origin_mm: [0., -mount.forward_mm, laser_height_mm],
            depth_frames: depths.len(),
            sweeps: scans.len(),
            lidar,
            samples,
            surfaces,
        }
    }
}

#[cfg(test)]
mod tests;
