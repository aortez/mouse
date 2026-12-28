//! Stationary calibration diagnostics. A known patch of level ground is the
//! reference. Never feed fitted angles or an assumed floor back into perception.
use super::Cell;
use mouse_sim::{
    local_map::LocalMap,
    rig::SensorRig,
    tof::{Mount, returns::FloorReturns},
};
use serde::Serialize;

#[derive(Clone, Copy, Debug, Serialize)]
pub struct Scene {
    /// All distances along the centreline from the fixed depth window.
    pub edge_mm: f64,
    /// Positive for a step down. Provided by the operator.
    pub drop_mm: f64,
    pub backstop_mm: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Verdict {
    Consistent,
    Recheck,
    Insufficient,
}

#[derive(Debug, Serialize)]
pub struct Check {
    pub verdict: Verdict,
    pub floor: Option<Floor>,
    pub laser_mm: Option<f64>,
    pub depth_mm: Option<f64>,
    /// Centres in the known hardwood interval with a repeatable return near
    /// floor height. The wall, its base and a zone near the seam are excluded.
    pub hardwood_zones: Option<usize>,
}

#[derive(Debug, Serialize)]
pub struct Floor {
    pub supported: [usize; 3],
    /// Rows 5, 6 and 7, far to near, projected before any floor correction.
    pub row_forward_mm: [f64; 3],
    pub row_height_mm: [f64; 3],
    pub median_abs_error_mm: f64,
    pub p90_abs_error_mm: f64,
    /// Effective angle to the ground at fixed height, yaw and roll.
    pub pitch_down_deg: f64,
    /// The middle row was never used to estimate the angle.
    pub holdout_abs_error_mm: f64,
}

fn median(mut values: Vec<f64>) -> f64 {
    values.sort_unstable_by(f64::total_cmp);
    let n = values.len();
    (values[n / 2] + values[(n - 1) / 2]) / 2.
}

fn floor(mount: Mount, cells: &[[Option<Cell>; 8]; 3], scene: Option<Scene>) -> Option<Floor> {
    let apply_legacy_bias = SensorRig::from_depth(mount).is_some();
    let carpet = FloorReturns::Carpet.response()?;
    let wood = FloorReturns::Hardwood.response()?;
    let level = Mount {
        pitch_down_deg: 0.,
        ..mount
    };
    let mut supported = [0; 3];
    let mut row_forward_mm = [0.; 3];
    let mut row_height_mm = [0.; 3];
    let mut errors = Vec::new();
    let mut fit = Vec::new();
    let mut holdout = Vec::new();
    for (i, row) in cells.iter().enumerate() {
        let mut forward = Vec::new();
        let mut heights = Vec::new();
        let mut sides = [0; 2];
        for (col, cell) in row.iter().enumerate() {
            let Some(c) = cell else { continue };
            if !(7..=super::BURST).contains(&c.frames)
                || !(1..4000).contains(&c.depth_mm)
                || !(0.0..=9.0).contains(&c.mad_mm)
            {
                continue;
            }
            let [_, dy, dz] = mount.ray(col, i + 5);
            let observed = f64::from(c.depth_mm);
            // Gate on the expected footprint too. A high return beyond a seam
            // should not get to pull the fit into the nearer floor.
            if let Some(scene) = scene
                && (dy * observed).max(-mount.height_mm * dy / dz) + 25. >= scene.edge_mm
            {
                continue;
            }
            let bias = if !apply_legacy_bias {
                0.
            } else if scene.is_some() {
                carpet.offset_mm(i, col, 0.)
            } else {
                (carpet.offset_mm(i, col, 0.) + wood.offset_mm(i, col, 0.)) / 2.
            };
            let d = observed - bias;
            if d <= mount.height_mm {
                continue;
            }
            let z = mount.height_mm + d * dz;
            heights.push(z);
            errors.push(z.abs());
            forward.push(observed * dy);
            sides[col / 4] += 1;
            if i == 1 {
                holdout.push((col, d));
            } else {
                // At zero pitch the ray points forward by 1 and down by q.
                // h/d = sin(p) + q cos(p). Solve each zone before pooling.
                let q = -level.ray(col, i + 5)[2];
                let p = (mount.height_mm / (d * q.hypot(1.))).asin() - q.atan();
                fit.push(p.to_degrees());
            }
        }
        supported[i] = heights.len();
        if heights.len() < 5 || sides.contains(&0) {
            return None;
        }
        row_forward_mm[i] = median(forward);
        row_height_mm[i] = median(heights);
    }
    let pitch_down_deg = median(fit);
    let fitted = Mount {
        pitch_down_deg,
        ..mount
    };
    let holdout_abs_error_mm = median(
        holdout
            .iter()
            .map(|&(col, d)| (mount.height_mm + d * fitted.ray(col, 6)[2]).abs())
            .collect(),
    );
    errors.sort_unstable_by(f64::total_cmp);
    let p90_abs_error_mm = errors[(errors.len() * 9).div_ceil(10) - 1];
    Some(Floor {
        supported,
        row_forward_mm,
        row_height_mm,
        median_abs_error_mm: median(errors),
        p90_abs_error_mm,
        pitch_down_deg,
        holdout_abs_error_mm,
    })
}

// Look for a broad, repeatable face in each instrument separately. Fused
// coordinates would make the cross-check circular.
fn face(map: &LocalMap) -> (Option<f64>, Option<f64>) {
    let range = |points: Vec<[f64; 3]>, minimum: usize| {
        if points.len() < minimum {
            return None;
        }
        let mid = median(points.iter().map(|p| p[1]).collect());
        let inliers: Vec<_> = points
            .into_iter()
            .filter(|p| (p[1] - mid).abs() <= 30.)
            .collect();
        if inliers.len() < minimum
            || !inliers.iter().any(|p| p[0] < -20.)
            || !inliers.iter().any(|p| p[0] > 20.)
        {
            return None;
        }
        Some(median(inliers.iter().map(|p| p[1]).collect()))
    };
    let laser = range(
        map.lidar
            .iter()
            .filter(|h| h.sweeps >= 2 && h.xyz_mm[0].abs() < 135.)
            .map(|h| h.xyz_mm)
            .collect(),
        7,
    );
    let depth = range(
        map.samples
            .iter()
            .map(|s| s.tof_xyz_mm)
            .filter(|p| p[0].abs() < 135. && (55.0..=260.0).contains(&p[2]))
            .collect(),
        4,
    );
    (laser, depth)
}

/// Check the current projection against floor returns and, when requested,
/// the independently measured range to a broad vertical backstop.
pub fn assess(
    map: &LocalMap,
    cells: &[[Option<Cell>; 8]; 3],
    near_hits: usize,
    scene: Option<Scene>,
) -> Check {
    let floor = floor(map.mount, cells, scene);
    let (laser_mm, depth_mm) = face(map);
    let hardwood_zones = scene.map(|s| {
        let end = laser_mm.unwrap_or(s.backstop_mm).min(s.backstop_mm);
        map.samples
            .iter()
            .filter(|p| {
                let [x, y, z] = p.tof_xyz_mm;
                x.abs() <= 150.
                    && y > s.edge_mm + 40.
                    && y < end - 60.
                    && (z + s.drop_mm).abs() <= 20.
            })
            .count()
    });
    let verdict = match (&floor, scene, laser_mm, depth_mm) {
        (None, _, _, _) => Verdict::Insufficient,
        (Some(f), _, _, _)
            if near_hits > 0
                || f.median_abs_error_mm > 10.
                || f.p90_abs_error_mm > 15.
                || f.holdout_abs_error_mm > 10.
                || (f.pitch_down_deg - map.mount.pitch_down_deg).abs() > 1.5 =>
        {
            Verdict::Recheck
        }
        (_, Some(s), Some(l), Some(t))
            if (l - s.backstop_mm).abs() > 40.
                || (t - s.backstop_mm).abs() > 40.
                || (l - t).abs() > 30. =>
        {
            Verdict::Recheck
        }
        (_, Some(_), Some(_), Some(_)) | (_, None, _, _) => Verdict::Consistent,
        _ => Verdict::Insufficient,
    };
    Check {
        verdict,
        floor,
        laser_mm,
        depth_mm,
        hardwood_zones,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mouse_sim::{
        local_map::{Kind, LaserHit, Sample},
        rig::SensorRig,
    };

    fn setup(pitch: f64) -> (LocalMap, [[Option<Cell>; 8]; 3], Scene) {
        let nominal = SensorRig::Centered.depth();
        let truth = Mount {
            pitch_down_deg: pitch,
            ..nominal
        };
        let bias = FloorReturns::Carpet.response().unwrap();
        let cells = std::array::from_fn(|i| {
            std::array::from_fn(|col| {
                let depth =
                    -truth.height_mm / truth.ray(col, i + 5)[2] + bias.offset_mm(i, col, 0.);
                Some(Cell {
                    depth_mm: depth.round() as u16,
                    frames: 9,
                    mad_mm: 1.,
                    correction_mm: 0.,
                    xyz_mm: [0.; 3],
                })
            })
        });
        let mut map = LocalMap::build(nominal, &[], &[]);
        map.sweeps = 5;
        for i in -6..=6 {
            map.lidar.push(LaserHit {
                bearing_bin_deg: i,
                xyz_mm: [i as f64 * 18., 850., 150.],
                sweeps: 5,
            });
        }
        for x in [-50., 60.] {
            for z in [90., 200.] {
                map.samples.push(Sample {
                    row: 2,
                    col: 4,
                    frames: 9,
                    depth_mm: 860,
                    laser_index: None,
                    kind: Kind::Raised,
                    xyz_mm: [x, 850., z],
                    tof_xyz_mm: [x, 860., z],
                });
            }
        }
        (
            map,
            cells,
            Scene {
                edge_mm: 520.,
                drop_mm: 10.,
                backstop_mm: 860.,
            },
        )
    }

    #[test]
    fn keeps_laser_and_depth_independent_and_excludes_the_backstop_from_the_drop() {
        let (mut map, cells, scene) = setup(5.9);
        let result = assess(&map, &cells, 0, Some(scene));
        assert_eq!(result.verdict, Verdict::Consistent);
        assert_eq!(result.laser_mm, Some(850.));
        assert_eq!(result.depth_mm, Some(860.));
        assert_eq!(result.hardwood_zones, Some(0));
        assert!(result.floor.unwrap().median_abs_error_mm < 0.5);
        for s in &mut map.samples {
            s.tof_xyz_mm[1] = 930.;
        }
        assert_eq!(
            assess(&map, &cells, 0, Some(scene)).verdict,
            Verdict::Recheck
        );
        map.samples.clear();
        assert_eq!(
            assess(&map, &cells, 0, Some(scene)).verdict,
            Verdict::Insufficient
        );
    }

    #[test]
    fn detects_pitch_change_and_never_fits_away_an_obstacle() {
        let (map, cells, scene) = setup(11.);
        let changed = assess(&map, &cells, 0, Some(scene));
        assert_eq!(changed.verdict, Verdict::Recheck);
        assert!((changed.floor.unwrap().pitch_down_deg - 11.).abs() < 0.1);
        let (map, mut cells, scene) = setup(5.9);
        assert_eq!(
            assess(&map, &cells, 1, Some(scene)).verdict,
            Verdict::Recheck
        );
        for c in cells[1].iter_mut().flatten() {
            c.depth_mm -= 45;
        }
        let check = assess(&map, &cells, 0, Some(scene));
        let f = check.floor.unwrap();
        assert!((f.pitch_down_deg - 5.9).abs() < 0.1);
        assert!(f.holdout_abs_error_mm > 15.);
        assert_eq!(check.verdict, Verdict::Recheck);
    }

    #[test]
    fn missing_row_or_known_seam_inside_the_fit_is_inconclusive() {
        let (map, mut cells, mut scene) = setup(5.9);
        scene.edge_mm = 350.;
        assert_eq!(
            assess(&map, &cells, 0, Some(scene)).verdict,
            Verdict::Insufficient
        );
        cells[0] = [None; 8];
        assert_eq!(assess(&map, &cells, 0, None).verdict, Verdict::Insufficient);
    }
}
