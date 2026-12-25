//! An annotated, rover-up snapshot of the occupancy belief. No ground truth is rendered.
use crate::landmarks;
use crate::{
    frontier::CandidateView,
    landmarks::{FREE, Landmark, MapPose, OCCUPIED, Point, SpatialMap, UNKNOWN, Viewpoint},
    occupancy::{CellState, OccupancyGrid, Pose},
};
mod draw;
pub use draw::{HEIGHT, WIDTH, render_png};

impl From<Pose> for MapPose {
    fn from(p: Pose) -> Self {
        Self {
            position: Point::new(p.x_m, p.y_m),
            heading_deg: p.heading_deg,
        }
    }
}

/// Pass `None` for unmeasured camera angles. The map remains useful without a view cone.
pub fn snapshot(
    grid: &OccupancyGrid,
    pose: Pose,
    pan_deg: impl Into<Option<f64>>,
    camera_fov_deg: impl Into<Option<f64>>,
    trail: &[Pose],
    candidates: &[CandidateView],
    landmarks: &[Landmark],
) -> SpatialMap {
    let cells = (0..grid.rows())
        .flat_map(|row| {
            (0..grid.cols()).map(move |col| match grid.state(col, row) {
                CellState::Unknown => UNKNOWN,
                CellState::Free => FREE,
                CellState::Occupied => OCCUPIED,
            })
        })
        .collect();
    let viewpoints = candidates
        .iter()
        .map(|c| Viewpoint {
            id: c.id.to_string(),
            pose: c.pose.into(),
            path: c.path.iter().map(|&(x, y)| Point::new(x, y)).collect(),
            predicted_new_m2: c.predicted_unknown_m2,
        })
        .collect();
    SpatialMap {
        revision: u64::from(grid.epoch()),
        pose: pose.into(),
        pan_deg: pan_deg.into(),
        camera_fov_deg: camera_fov_deg.into(),
        min_x_m: grid.min_x_m(),
        min_y_m: grid.min_y_m(),
        cell_m: grid.cell_m(),
        cols: grid.cols(),
        rows: grid.rows(),
        cells,
        viewpoints,
        trail: trail[trail.len().saturating_sub(4096)..]
            .iter()
            .map(|p| Point::new(p.x_m, p.y_m))
            .collect(),
        landmarks: landmarks.to_vec(),
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        frontier::{ExplorePolicy, recommend_views},
        occupancy::Mount,
        patrol::DynamicRoom,
    };
    #[test]
    fn render_partial_scan_without_filling_unknowns() {
        let mut grid = OccupancyGrid::centered(2.0, 0.05);
        let pose = Pose {
            x_m: 0.0,
            y_m: -0.5,
            heading_deg: 15.0,
        };
        let mount = Mount::mouse();
        grid.integrate_scan(
            pose,
            &mount,
            &DynamicRoom::default().simulate_scan(pose, &mount),
        );
        let candidates = recommend_views(&grid, pose, &mount, ExplorePolicy::Geometry);
        let m = snapshot(&grid, pose, -35., 66., &[pose], &candidates, &[]);
        assert_eq!(
            m.cells.iter().filter(|&&c| c == UNKNOWN).count(),
            grid.counts().unknown
        );
        assert_eq!(m.viewpoints.len(), candidates.len());
        let bytes = render_png(&m).unwrap();
        assert_eq!(&bytes[..8], b"\x89PNG\r\n\x1a\n");
        assert!(bytes.len() < 1024 * 1024);
        let uncalibrated = snapshot(&grid, pose, None, None, &[pose], &candidates, &[]);
        assert_ne!(render_png(&uncalibrated).unwrap(), bytes);
        let mut invalid = m;
        invalid.cells.pop();
        assert!(render_png(&invalid).is_err());
    }
}
