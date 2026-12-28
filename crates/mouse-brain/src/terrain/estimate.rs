//! Stationary, sensor-only estimate. One common floor correction regardless
//! of which side is higher. No course labels, material tags or truth poses.
use super::Inertial;
use mouse_sim::tof::returns::FloorReturns;
use mouse_sim::{
    local_map::{FLOOR_BAND_MM, Kind, LocalMap, NEAR_MM},
    rig::SensorRig,
    terrain::window,
    tof::{Grid, Mount},
};
use serde::Serialize;

#[derive(Debug, Clone, Copy, Serialize, serde::Deserialize, PartialEq)]
pub struct Cell {
    /// Right, forward and up relative to the nominal floor under the pivot.
    pub xyz_mm: [f64; 3],
    pub frames: usize,
    pub depth_mm: u16,
    /// Median absolute vertical deviation across frames, not a systematic error bound.
    pub mad_mm: f64,
    pub correction_mm: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Finding {
    Raised,
    TiltConflict,
    BiasConflict,
    Below,
    Missing,
    Level,
    CrossSlope,
    UntrustedTilt,
    Lateral,
    Oblique,
    Transverse,
    Unresolved,
}

impl Finding {
    pub fn label(self) -> &'static str {
        match self {
            Self::Raised => "Raised returns",
            Self::TiltConflict => "Tilt disagreement",
            Self::BiasConflict => "Floor bias disagreement",
            Self::Below => "Lower returns",
            Self::Missing => "Missing support",
            Self::Level => "Near-level returns",
            Self::CrossSlope => "Continuous cross slope",
            Self::UntrustedTilt => "IMU unavailable",
            Self::Lateral => "Side-to-side edge",
            Self::Oblique => "Angled edge",
            Self::Transverse => "Change ahead",
            Self::Unresolved => "No distinct edge",
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct Split {
    /// Number of columns on the left of the best break.
    pub after: usize,
    /// Positive when the left is higher.
    pub left_minus_right_mm: f64,
    pub beats_slope: bool,
    pub slope_deg: f64,
    pub slope_rms_mm: f64,
}

/// Paired evidence for a zone in a raw obstacle cluster. Row and column are
/// zero based. Missing or differently supported cells cannot explain a hit.
#[derive(Debug, Clone, Copy, Serialize)]
pub struct Evidence {
    pub row: usize,
    pub col: usize,
    pub kind: Kind,
    pub raw_mm: f64,
    pub rotated_mm: f64,
    pub corrected_mm: Option<f64>,
}

/// The four samples bracketing a change, without extrapolating to the wheels.
/// Coordinates in the horizontal plane relative to the current body pivot.
#[derive(Debug, Clone, Copy, Serialize, PartialEq)]
pub struct Band {
    pub corners_mm: [[f64; 2]; 4],
    pub finding: Finding,
    pub delta_mm: f64,
}

impl Band {
    pub fn advanced(mut self, advance_mm: f64) -> Self {
        for p in &mut self.corners_mm {
            p[1] -= advance_mm;
        }
        self
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct Estimate {
    pub frames: usize,
    pub imu: Option<Inertial>,
    pub up_body: [f64; 3],
    pub cells: [[Option<Cell>; 8]; 3],
    /// Counts from the original, uncorrected obstacle map within 650 mm of the window.
    pub low: usize,
    pub raised: usize,
    /// Original obstacle samples still above the floor band after rotation.
    pub elevated_after_tilt: usize,
    pub evidence: Vec<Evidence>,
    /// Same-zone returns over the band after rotation but inside it after
    /// the nominal floor bias. These remain contradictions, never clearance.
    pub bias_conflicts: usize,
    pub supported: usize,
    pub finding: Finding,
    /// Shape in rows 7 and 8, even when more distant returns are raised.
    pub near: Finding,
    pub near_delta_mm: Option<f64>,
    pub splits: [Option<Split>; 2],
    /// Only for accepted lateral or transverse differences. Left minus right,
    /// or farther minus nearer, respectively.
    pub delta_mm: Option<f64>,
    pub band: Option<Band>,
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| a[i] * b[i]).sum()
}

fn zone(
    frames: &[Grid],
    mount: Mount,
    origin: [f64; 3],
    apply_floor_bias: bool,
    up: [f64; 3],
    i: usize,
    col: usize,
) -> Option<Cell> {
    let row = i + 5;
    let mut depths: Vec<_> = frames
        .iter()
        .map(|g| g[row][col])
        .filter(|d| (1..4000).contains(d))
        .collect();
    let mid = depths.len() / 2;
    if depths.len() < 5 {
        return None;
    }
    let depth_mm = *depths.select_nth_unstable(mid).1;
    let mut deviations: Vec<_> = depths.iter().map(|v| v.abs_diff(depth_mm)).collect();
    let count = deviations.iter().filter(|&&n| n <= 30).count();
    if count < 5 || count * 10 < frames.len() * 7 {
        return None;
    }
    let ray = mount.ray(col, row);
    let mad_mm = f64::from(*deviations.select_nth_unstable(mid).1) * dot(ray, up).abs();
    let raw_z = dot(origin, up) + dot(ray, up) * f64::from(depth_mm);
    // Only apply the legacy 130 mm / 5.9° floor-bias table to the mounts on
    // which it was measured, and never extrapolate it to walls or obvious hits.
    let correction_mm = if apply_floor_bias && raw_z.abs() <= 35. {
        let offset = |f: FloorReturns| f.response().unwrap().offset_mm(i, col, 0.);
        (offset(FloorReturns::Carpet) + offset(FloorReturns::Hardwood)) / 2.
    } else {
        0.
    };
    let d = f64::from(depth_mm) - correction_mm;
    let p = std::array::from_fn(|j| origin[j] + ray[j] * d);
    let [x, y, z] = up;
    let h = y.hypot(z);
    let xyz_mm = [
        dot(p, [h, -x * y / h, -x * z / h]),
        dot(p, [0., z / h, -y / h]),
        dot(p, up),
    ];
    Some(Cell {
        xyz_mm,
        frames: count,
        depth_mm,
        mad_mm,
        correction_mm,
    })
}

fn mean(xs: &[f64]) -> f64 {
    xs.iter().sum::<f64>() / xs.len() as f64
}
fn variance_sum(xs: &[f64]) -> f64 {
    let m = mean(xs);
    xs.iter().map(|v| (v - m).powi(2)).sum()
}

fn split(row: &[Option<Cell>; 8]) -> Option<Split> {
    let mut xs = [0.; 8];
    let mut heights = [0.; 8];
    for (j, c) in row.iter().enumerate() {
        let [x, _, z] = c.as_ref()?.xyz_mm;
        xs[j] = x;
        heights[j] = z;
    }
    let x0 = mean(&xs);
    let slope = (0..8).map(|i| (xs[i] - x0) * heights[i]).sum::<f64>() / variance_sum(&xs);
    let residual: [f64; 8] = std::array::from_fn(|i| heights[i] - slope * xs[i]);
    let score = |k: usize| variance_sum(&heights[..k]) + variance_sum(&heights[k..]);
    let after = (2..=6).min_by(|&i, &j| score(i).total_cmp(&score(j)))?;
    Some(Split {
        after,
        left_minus_right_mm: mean(&heights[..after]) - mean(&heights[after..]),
        beats_slope: score(after) < variance_sum(&residual),
        slope_deg: slope.atan().to_degrees(),
        slope_rms_mm: (variance_sum(&residual) / 8.).sqrt(),
    })
}

impl Estimate {
    pub fn parked(frames: &[Grid]) -> Self {
        Self::from_depth(frames, [0., 0., 1.])
    }

    /// Project one stationary burst. With tilt required, preserve the nominal
    /// evidence on IMU failure but suppress any inferred transition.
    pub fn observed(frames: &[Grid], imu: Inertial, require_tilt: bool) -> Self {
        let map = LocalMap::build(Mount::MOUSE, frames, &[]);
        Self::with_map(frames, &map, window(), imu, require_tilt)
    }

    pub(super) fn with_map(
        frames: &[Grid],
        map: &LocalMap,
        origin: [f64; 3],
        imu: Inertial,
        require_tilt: bool,
    ) -> Self {
        let up = imu.tilt.map_or([0., 0., 1.], |t| t.up_body);
        let mut result = Self::project(frames, map, origin, up);
        result.imu = Some(imu);
        if require_tilt && imu.tilt.is_none() {
            // Keep the raw, level projection for inspection only.
            result.finding = Finding::UntrustedTilt;
            result.near = Finding::UntrustedTilt;
            result.near_delta_mm = None;
            result.band = None;
            result.delta_mm = None;
        }
        result
    }

    /// Simulation with a known unit up vector in the body frame.
    pub fn from_depth(frames: &[Grid], up_body: [f64; 3]) -> Self {
        Self::project(
            frames,
            &LocalMap::build(Mount::MOUSE, frames, &[]),
            window(),
            up_body,
        )
    }

    fn project(frames: &[Grid], map: &LocalMap, origin: [f64; 3], up_body: [f64; 3]) -> Self {
        let apply_floor_bias = SensorRig::from_depth(map.mount).is_some();
        let cells: [[Option<Cell>; 8]; 3] = std::array::from_fn(|i| {
            std::array::from_fn(|col| {
                zone(frames, map.mount, origin, apply_floor_bias, up_body, i, col)
            })
        });
        let mut low = 0;
        let mut raised = 0;
        let mut elevated_after_tilt = 0;
        let mut evidence = vec![];
        let mut bias_conflicts = 0;
        for sample in &map.samples {
            let [x, y, z] = sample.tof_xyz_mm;
            if y > NEAR_MM {
                continue;
            }
            match sample.kind {
                Kind::Low => low += 1,
                Kind::Raised => raised += 1,
                _ => continue,
            }
            let rotated_mm = dot([x, y + origin[1], z], up_body);
            let corrected = sample
                .row
                .checked_sub(5)
                .and_then(|i| cells[i][sample.col])
                .filter(|c| c.depth_mm == sample.depth_mm);
            if rotated_mm > FLOOR_BAND_MM {
                elevated_after_tilt += 1;
                if sample.kind == Kind::Low
                    && corrected.is_some_and(|c| c.xyz_mm[2].abs() + 2. * c.mad_mm <= FLOOR_BAND_MM)
                {
                    bias_conflicts += 1;
                }
            }
            evidence.push(Evidence {
                row: sample.row,
                col: sample.col,
                kind: sample.kind,
                raw_mm: z,
                rotated_mm,
                corrected_mm: corrected.map(|c| c.xyz_mm[2]),
            });
        }
        let supported = cells.iter().flatten().flatten().count();
        let splits = [split(&cells[1]), split(&cells[2])];
        let mut result = Self {
            frames: frames.len(),
            imu: None,
            up_body,
            cells,
            low,
            raised,
            elevated_after_tilt,
            evidence,
            bias_conflicts,
            supported,
            splits,
            finding: Finding::Unresolved,
            near: Finding::Unresolved,
            near_delta_mm: None,
            delta_mm: None,
            band: None,
        };
        result.near = result.near_profile();
        result.finding = result.classify();
        if result.finding == result.near {
            result.delta_mm = result.near_delta_mm;
        }
        result.band = result.bracket();
        result
    }

    fn bracket(&self) -> Option<Band> {
        let delta_mm = self.delta_mm?;
        let (a, b, c, d) = match self.finding {
            Finding::Lateral | Finding::Oblique => {
                let far = self.splits[0]?.after;
                let near = self.splits[1]?.after;
                (far - 1, far, near, near - 1)
            }
            Finding::Transverse => {
                // Only draw a band over adjoining columns with the same change.
                let consistent = |i: usize| {
                    let dz = self.cells[1][i]?.xyz_mm[2] - self.cells[2][i]?.xyz_mm[2];
                    (dz * delta_mm.signum() >= 4.).then_some(i)
                };
                let mut best = 0..0;
                let mut start = 0;
                for i in 0..8 {
                    if consistent(i).is_none() {
                        start = i + 1;
                    } else if i + 1 - start > best.len() {
                        best = start..i + 1;
                    }
                }
                if best.len() < 3 {
                    return None;
                }
                (best.start, best.end - 1, best.end - 1, best.start)
            }
            _ => return None,
        };
        let corners_mm = [
            self.cells[1][a]?,
            self.cells[1][b]?,
            self.cells[2][c]?,
            self.cells[2][d]?,
        ]
        .map(|s| [s.xyz_mm[0], s.xyz_mm[1]]);
        Some(Band {
            corners_mm,
            finding: self.finding,
            delta_mm,
        })
    }

    fn classify(&self) -> Finding {
        let count = |sign: f64| {
            self.cells
                .iter()
                .flatten()
                .flatten()
                .filter(|c| sign * c.xyz_mm[2] > FLOOR_BAND_MM)
                .count()
        };
        if self.elevated_after_tilt > self.bias_conflicts
            || count(1.) >= 2
            || self.near == Finding::Raised
        {
            return Finding::Raised;
        }
        if self.bias_conflicts > 0 {
            return Finding::BiasConflict;
        }
        if self.low + self.raised > 0 {
            return Finding::TiltConflict;
        }
        if self.splits.iter().all(Option::is_some) && count(-1.) >= 2 {
            return Finding::Below;
        }
        if self
            .cells
            .iter()
            .any(|row| row.iter().flatten().count() < 5)
        {
            return Finding::Missing;
        }
        if self.near == Finding::Level && (self.supported < 24 || count(1.) + count(-1.) > 0) {
            return Finding::Unresolved;
        }
        self.near
    }

    fn near_profile(&mut self) -> Finding {
        let [Some(a), Some(b)] = self.splits else {
            return Finding::Missing;
        };
        let near = self.cells[1..].iter().flatten().flatten();
        if near.clone().any(|c| c.xyz_mm[2] > FLOOR_BAND_MM) {
            return Finding::Raised;
        }
        if near.clone().any(|c| c.xyz_mm[2] < -FLOOR_BAND_MM) {
            return Finding::Below;
        }
        if a.after.abs_diff(b.after) <= 3
            && a.beats_slope
            && b.beats_slope
            && a.left_minus_right_mm.abs() >= 4.
            && b.left_minus_right_mm.abs() >= 4.
            && a.left_minus_right_mm.signum() == b.left_minus_right_mm.signum()
        {
            self.near_delta_mm = Some((a.left_minus_right_mm + b.left_minus_right_mm) * 0.5);
            return if a.after.abs_diff(b.after) <= 1 {
                Finding::Lateral
            } else {
                Finding::Oblique
            };
        }
        let mut pairs = [0.; 8];
        for (i, d) in pairs.iter_mut().enumerate() {
            *d = self.cells[1][i].unwrap().xyz_mm[2] - self.cells[2][i].unwrap().xyz_mm[2];
        }
        let dz = mean(&pairs);
        if dz.abs() >= 6. && pairs.iter().filter(|&&d| d * dz.signum() >= 4.).count() >= 6 {
            self.near_delta_mm = Some(dz);
            return Finding::Transverse;
        }
        // A plane needs agreement across *both* near rows. Never call a
        // missing or isolated high zone a clear patch.
        if dz.abs() < 3. && a.slope_rms_mm.max(b.slope_rms_mm) < 2.5 {
            if !a.beats_slope
                && !b.beats_slope
                && a.slope_deg * b.slope_deg > 0.
                && (a.slope_deg - b.slope_deg).abs() < 1.2
                && a.slope_deg.abs().min(b.slope_deg.abs()) > 1.5
            {
                return Finding::CrossSlope;
            }
            if a.slope_deg.abs().max(b.slope_deg.abs()) < 1.
                && a.left_minus_right_mm.abs().max(b.left_minus_right_mm.abs()) < 4.
            {
                return Finding::Level;
            }
        }
        Finding::Unresolved
    }
}
