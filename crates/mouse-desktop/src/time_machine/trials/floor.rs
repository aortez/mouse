//! A rolling depth median can span several slopes while the steady tilt
//! estimate is held. Reproject the original rays at their own IMU times.
//! The check only receives front depth, mounting calibration and gravity.
use mouse_brain::terrain::live::HazardPoint;
use mouse_sim::depth::Camera;

pub(super) struct Reading<'a> {
    pub camera: &'a Camera,
    pub up: [f64; 3],
}

impl Reading<'_> {
    fn column(&self, offset_mm: f64, row: usize, col: usize) -> bool {
        let camera = self.camera;
        let height = |r| {
            let [x, y, z] = camera.mount.point(col, r, camera.raw_mm[r][col])?;
            let [a, b, c] = self.up;
            Some(x * a + (y + offset_mm) * b + z * c)
        };
        let Some(base) = height(7) else {
            return false;
        };
        // A shallow ray can already see the wall beyond the front depth
        // gate's reach. Only discard valid far hits. Always check at least
        // the two steepest rows and reject missing or invalid returns.
        let mut top = row.min(5);
        while top < 6 && (551..4000).contains(&camera.raw_mm[top][col]) {
            top += 1;
        }
        // The outgoing floor can sit below the climbing chassis. Allow
        // that offset only on a nearly level patch, well inside the
        // observer's 70 mm fallback drop and 35 mm low obstacle thresholds.
        (top..=7).all(|r| {
            height(r).is_some_and(|z| (-35.0..=25.0).contains(&z) && (z - base).abs() <= 8.)
        })
    }
}

pub(super) fn confirmed(
    burst: &[Reading<'_>; 3],
    offset_mm: f64,
    fallback: [f64; 3],
    point: &HazardPoint,
) -> bool {
    let support = |reading: &Reading<'_>| {
        let column = |col| reading.column(offset_mm, point.row, col);
        column(point.col)
            && ((point.col > 0 && column(point.col - 1))
                || (point.col < 7 && column(point.col + 1)))
    };
    // At least ~3 degrees of pitch disagreement plus positive support in
    // the latest exposure and one earlier exposure in the same burst.
    burst.iter().any(|f| (f.up[1] - fallback[1]).abs() > 0.05)
        && support(&burst[2])
        && (support(&burst[1]) || support(&burst[0]))
}
