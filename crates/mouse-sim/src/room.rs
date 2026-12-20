//! Simulated 2D room with an occluding box and realistic rear-masked LD19 sweeps.

use rapier2d::prelude::{Ray, RayCast, Segment, Vector};

use crate::ld19::Sample;
use crate::occupancy::{Mount, Pose};

const RAY_COUNT: usize = 501;
const MASKED_SELF_HIT_MM: u16 = 30;

#[derive(Clone, Copy, Debug)]
pub struct StationPlan {
    pub label: &'static str,
    pub pose: Pose,
}

/// Three-station tour:
/// 1. Start facing north (+y): the rear gimbal mask leaves a blind wedge behind Mouse
///    and the central-right box hides the northeast wall behind it.
/// 2. Pivot 90° right in place: fills in the rear blind wedge without erasing the north wall.
/// 3. Step left of the box: reveals the hidden wall behind the box.
pub const DEMO_STATIONS: [StationPlan; 3] = [
    StationPlan {
        label: "Start",
        pose: Pose {
            x_m: 0.0,
            y_m: 0.0,
            heading_deg: 0.0,
        },
    },
    StationPlan {
        label: "Pivot 90° right",
        pose: Pose {
            x_m: 0.0,
            y_m: 0.0,
            heading_deg: 90.0,
        },
    },
    StationPlan {
        label: "Step left past box",
        pose: Pose {
            x_m: -0.75,
            y_m: 0.35,
            heading_deg: 20.0,
        },
    },
];

fn rect_segments(min_x: f32, min_y: f32, max_x: f32, max_y: f32) -> [Segment; 4] {
    let bl = Vector::new(min_x, min_y);
    let br = Vector::new(max_x, min_y);
    let tr = Vector::new(max_x, max_y);
    let tl = Vector::new(min_x, max_y);
    [
        Segment::new(bl, br),
        Segment::new(br, tr),
        Segment::new(tr, tl),
        Segment::new(tl, bl),
    ]
}

/// Enclosed 3.2 m × 2.8 m room (`x ∈ [-1.6, 1.6]`, `y ∈ [-1.2, 1.6]`)
/// with a 0.60 m × 0.30 m box at `x ∈ [-0.10, 0.50]`, `y ∈ [0.55, 0.85]`.
pub fn surfaces() -> [Segment; 8] {
    let outer = rect_segments(-1.60, -1.20, 1.60, 1.60);
    let obstacle = rect_segments(-0.10, 0.55, 0.50, 0.85);
    [
        outer[0],
        outer[1],
        outer[2],
        outer[3],
        obstacle[0],
        obstacle[1],
        obstacle[2],
        obstacle[3],
    ]
}

/// Cast one 501-sample LD19 revolution from `chassis_pose`.
/// Masked sensor bearings emit 30 mm chassis self-hits so downstream mapping
/// exercises the exact same mask handling as physical recordings.
pub fn simulate_scan(chassis_pose: Pose, mount: &Mount) -> Vec<Sample> {
    let scanner = mount.scanner_pose(chassis_pose);
    let origin = Vector::new(scanner.x_m as f32, scanner.y_m as f32);
    let walls = surfaces();

    (0..RAY_COUNT)
        .map(|i| {
            let angle_deg = 360.0 * i as f64 / RAY_COUNT as f64;
            if mount.is_masked(angle_deg) {
                return Sample {
                    angle_deg,
                    range_mm: MASKED_SELF_HIT_MM,
                    confidence: 220,
                };
            }
            let bearing = angle_deg - mount.forward_deg;
            let world_deg = scanner.heading_deg + bearing;
            let (sin, cos) = world_deg.to_radians().sin_cos();
            let ray = Ray::new(origin, Vector::new(sin as f32, cos as f32));
            let range_mm = walls
                .iter()
                .filter_map(|seg| seg.cast_local_ray(&ray, mount.max_range_m as f32, true))
                .min_by(f32::total_cmp)
                .map_or(0, |r| (r * 1000.0).round() as u16);
            Sample {
                angle_deg,
                range_mm,
                confidence: if range_mm == 0 { 0 } else { 220 },
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::occupancy::{CellState, DEFAULT_CELL_M, OccupancyGrid};

    #[test]
    fn three_station_tour_resolves_rear_blind_wedge_and_box_shadow() {
        let mount = Mount::mouse();
        let mut grid = OccupancyGrid::centered(2.0, DEFAULT_CELL_M);

        // Station 1: rear wedge (0.0, -0.60) and wall behind box (0.20, 1.25) start unknown.
        let s1 = simulate_scan(DEMO_STATIONS[0].pose, &mount);
        grid.integrate_scan(DEMO_STATIONS[0].pose, &mount, &s1);
        let c1 = grid.counts();
        assert_eq!(grid.state_at(0.0, -0.60), Some(CellState::Unknown));
        assert_eq!(grid.state_at(0.20, 1.25), Some(CellState::Unknown));
        assert_eq!(grid.state_at(0.20, 0.55), Some(CellState::Occupied));

        // Station 2 (pivot 90° right): resolves the rear wedge while behind-box stays unknown.
        let s2 = simulate_scan(DEMO_STATIONS[1].pose, &mount);
        grid.integrate_scan(DEMO_STATIONS[1].pose, &mount, &s2);
        let c2 = grid.counts();
        assert!(c2.free + c2.occupied > c1.free + c1.occupied);
        assert_eq!(grid.state_at(0.0, -0.60), Some(CellState::Free));
        assert_eq!(grid.state_at(0.0, -1.20), Some(CellState::Occupied));
        assert_eq!(grid.state_at(0.20, 1.25), Some(CellState::Unknown));

        // Station 3 (step left past box): reveals the free space and north wall behind the box.
        let s3 = simulate_scan(DEMO_STATIONS[2].pose, &mount);
        grid.integrate_scan(DEMO_STATIONS[2].pose, &mount, &s3);
        let c3 = grid.counts();
        assert!(c3.free + c3.occupied > c2.free + c2.occupied);
        assert_eq!(grid.state_at(0.20, 1.25), Some(CellState::Free));
        assert_eq!(grid.state_at(0.20, 1.59), Some(CellState::Occupied));
    }
}
