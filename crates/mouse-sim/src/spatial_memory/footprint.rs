//! Horizontal bounds on sampled surfaces, independent of laser free-space votes.
use super::{MapPose, Snapshot, State};
use crate::local_map::{LocalMap, Surface};
use serde::Serialize;

/// Experimental allowance for registration and cross-sensor disagreement.
/// Kept separate from the rover radius and the planner's own clearance.
pub const PAD_MM: f64 = 40.;
pub(super) const MAX_SUPPORT: usize = 256;

#[derive(Debug, Clone, Serialize)]
pub struct Footprint {
    /// Bounds of nominal depth zone corners and their associated laser hits.
    /// The space behind the measured face remains unobserved.
    pub min_mm: [f64; 2],
    pub max_mm: [f64; 2],
    pub pad_mm: f64,
    /// Positive samples whose coverage is required for removal. A later
    /// observation can enlarge a surface beyond its initial viewing angle.
    pub support_mm: Vec<[f64; 3]>,
    /// Never retire on a partial set of historical returns.
    pub support_truncated: bool,
}

impl Footprint {
    pub(super) fn new() -> Self {
        Self {
            min_mm: [f64::INFINITY; 2],
            max_mm: [f64::NEG_INFINITY; 2],
            pad_mm: PAD_MM,
            support_mm: vec![],
            support_truncated: false,
        }
    }

    fn include(&mut self, [x, y, _]: [f64; 3]) {
        for (i, v) in [x, y].into_iter().enumerate() {
            self.min_mm[i] = self.min_mm[i].min(v);
            self.max_mm[i] = self.max_mm[i].max(v);
        }
    }

    pub(super) fn add(
        &mut self,
        pose: MapPose,
        map: &LocalMap,
        surface: &Surface,
        scanner_offset_m: Option<(f64, f64)>,
    ) {
        let m = map.mount;
        for &i in &surface.samples {
            let sample = &map.samples[i];
            let anchor = super::world_mm_with_scanner(pose, m, sample.tof_xyz_mm, scanner_offset_m);
            if !self.support_truncated && !self.support_mm.contains(&anchor) {
                if self.support_mm.len() < MAX_SUPPORT {
                    self.support_mm.push(anchor);
                } else {
                    self.support_truncated = true;
                }
            }
            self.include(anchor);
            self.include(super::world_mm_with_scanner(
                pose,
                m,
                sample.xyz_mm,
                scanner_offset_m,
            ));
            let axial = sample.tof_xyz_mm[1] / m.ray(sample.col, sample.row)[1];
            for dx in [-0.5, 0.5] {
                for dy in [-0.5, 0.5] {
                    let [x, y, z] = m.ray_at(sample.col as f64 + dx, sample.row as f64 + dy);
                    self.include(super::world_mm_with_scanner(
                        pose,
                        m,
                        [x * axial, y * axial, m.height_mm + z * axial],
                        scanner_offset_m,
                    ));
                }
            }
        }
    }

    pub fn bounds_mm(&self) -> ([f64; 2], [f64; 2]) {
        (
            self.min_mm.map(|v| v - self.pad_mm),
            self.max_mm.map(|v| v + self.pad_mm),
        )
    }
}

impl Snapshot {
    pub fn active_footprints(&self) -> impl Iterator<Item = (usize, &Footprint)> {
        self.tracks
            .iter()
            .filter(|t| t.state != State::Retired)
            .map(|t| (t.id, &t.footprint))
    }
}
