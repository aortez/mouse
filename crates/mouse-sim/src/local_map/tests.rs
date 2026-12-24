use super::*;

fn wall(forward_mm: f64) -> Vec<[f64; 2]> {
    let y = forward_mm + Mount::MOUSE.forward_mm;
    (-30..=30)
        .map(|deg| [y * f64::from(deg).to_radians().tan(), y])
        .collect()
}

fn scene() -> Grid {
    let mut grid = [[4000; 8]; 8];
    for (row, distance) in [(2, 720), (3, 720), (5, 305), (7, 220)] {
        grid[row][2..=4].fill(distance);
    }
    grid
}

#[test]
fn foreground_survives_a_laser_return_behind_it_and_the_same_floor_without_it() {
    let mut grid = scene();
    let scans = vec![wall(710.); 5];
    let map = LocalMap::build(Mount::MOUSE, &[grid; 8], &scans);
    assert_eq!(map.lidar_origin_mm, [0., -40., 165.]);
    assert!(map.lidar.iter().all(|hit| hit.xyz_mm[1..] == [710., 165.]));
    assert_eq!(map.surfaces.len(), 2);
    let low = &map.surfaces[0];
    assert_eq!(low.kind, Kind::Low);
    assert_eq!(low.matched, 0);
    assert_eq!(low.samples.len(), 3);
    assert!((low.center_mm[1] - 300.).abs() < 5.);
    assert!((low.center_mm[2] - 38.).abs() < 2.);
    let high = &map.surfaces[1];
    assert_eq!(high.kind, Kind::Raised);
    assert_eq!(high.matched, 6);
    for &i in &high.samples {
        let point = &map.samples[i];
        assert_eq!(point.xyz_mm[1], 710.);
        assert_eq!(point.xyz_mm[2], point.tof_xyz_mm[2]);
        assert!(point.laser_index.is_some());
    }
    // Mixed floor returns can project too far below zero. Do not mark them clear.
    grid[5] = [530; 8];
    let empty = LocalMap::build(Mount::MOUSE, &[grid; 8], &scans);
    assert_eq!(empty.surfaces.len(), 1);
    assert_eq!(empty.surfaces[0].kind, Kind::Raised);
    assert!(empty.samples.iter().all(|s| s.row != 5));
    assert_eq!(
        empty
            .samples
            .iter()
            .filter(|s| s.kind == Kind::Floor)
            .count(),
        3
    );
}

#[test]
fn low_and_isolated_samples_never_snap_onto_a_nearby_laser_slice() {
    let mut grid = [[0; 8]; 8];
    grid[5][2..=4].fill(305);
    grid[3][3] = 300;
    let map = LocalMap::build(Mount::MOUSE, &[grid; 4], &vec![wall(290.); 4]);
    assert_eq!(map.surfaces.len(), 1);
    assert_eq!(map.samples[0].kind, Kind::Isolated);
    assert!(
        map.samples
            .iter()
            .all(|s| s.laser_index.is_none() && s.xyz_mm == s.tof_xyz_mm)
    );
    assert!(anchor(map.samples[2].xyz_mm, &map.lidar).is_some());
}

#[test]
fn unknown_spikes_dropout_and_repeated_rays_in_one_scan_are_not_support() {
    let invalid = [[0; 8]; 8];
    let grid = scene();
    let mut scans = vec![vec![]; 6];
    scans[0] = wall(710.).repeat(20);
    let unstable = LocalMap::build(Mount::MOUSE, &[grid, grid, grid, invalid, invalid], &scans);
    assert!(unstable.samples.is_empty() && unstable.lidar.is_empty());
    assert!(
        LocalMap::build(Mount::MOUSE, &[grid; 2], &scans)
            .samples
            .is_empty()
    );
    let stable = LocalMap::build(Mount::MOUSE, &[grid, grid, grid, grid, invalid], &scans);
    assert_eq!(stable.surfaces.len(), 2);
    assert!(
        stable
            .samples
            .iter()
            .all(|s| s.frames == 4 && s.laser_index.is_none())
    );
    let laser_only = LocalMap::build(Mount::MOUSE, &[invalid; 5], &vec![wall(700.); 3]);
    assert!(laser_only.surfaces.is_empty() && !laser_only.lidar.is_empty());
    assert!(laser_only.samples.is_empty());
}

#[test]
fn adjacent_pixels_at_distinct_depths_and_diagonal_pixels_do_not_connect() {
    let mut grid = [[4000; 8]; 8];
    grid[2][2] = 330;
    grid[2][3] = 600;
    grid[3][4] = 600;
    let map = LocalMap::build(Mount::MOUSE, &[grid; 5], &[]);
    assert_eq!(map.samples.len(), 3);
    assert!(map.surfaces.is_empty());
    assert!(map.samples.iter().all(|s| s.kind == Kind::Isolated));
}

#[test]
fn low_patch_can_be_off_axis_and_in_another_row() {
    let mut grid = [[0; 8]; 8];
    grid[4][5..=6].fill(430);
    let map = LocalMap::build(Mount::MOUSE, &[grid; 5], &[]);
    assert_eq!(map.surfaces.len(), 1);
    assert_eq!(map.surfaces[0].kind, Kind::Low);
    assert!(map.surfaces[0].center_mm[0] > 100.);
}

#[test]
fn one_beam_or_separated_beams_cannot_anchor_a_depth_patch() {
    let a = [18., 710., LASER_HEIGHT_MM];
    let make = |bearing_bin_deg: i16| LaserHit {
        xyz_mm: [f64::from(bearing_bin_deg) * 13., 710., LASER_HEIGHT_MM],
        sweeps: 5,
        bearing_bin_deg,
    };
    assert!(anchor(a, &[make(1)]).is_none());
    assert!(anchor(a, &[make(0), make(2)]).is_none());
    assert_eq!(anchor(a, &[make(1), make(2)]), Some(0));
}
