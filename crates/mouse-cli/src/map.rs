use std::fmt::Write;
use std::fs;
use std::path::Path;

use mouse_sim::{
    comparison, ld19,
    occupancy::{
        CellCounts, CellState, DEFAULT_CELL_M, IntegrateStats, Mount, OccupancyGrid, Pose, RayKind,
    },
    room,
};

struct Options {
    stations: Vec<StationSpec>,
    scans: Option<(usize, usize)>,
    cell_m: f64,
    extent_m: Option<f64>,
    forward_deg: Option<f64>,
    offset_m: Option<f64>,
    mask: Option<Vec<(f64, f64)>>,
    html: bool,
}

#[derive(Clone, Debug, PartialEq)]
struct StationSpec {
    path: String,
    pose: Pose,
}

struct StationSnapshot {
    label: String,
    pose: Pose,
    scanner: Pose,
    rotations: usize,
    stats: IntegrateStats,
    counts: CellCounts,
    frontiers: usize,
    cells: String,
    hits: Vec<[f64; 2]>,
}

fn scan_range(value: &str) -> Option<(usize, usize)> {
    let (first, last) = value.split_once('-')?;
    let first = first.parse().ok()?;
    let last = last.parse().ok()?;
    (first > 0 && first <= last).then_some((first, last))
}

fn parse_station(spec: &str) -> Result<StationSpec, String> {
    if spec.is_empty() {
        return Err("--station requires FILE or FILE@X,Y,DEG".into());
    }
    if let Some((path, coords)) = spec.rsplit_once('@') {
        if path.is_empty() {
            return Err(format!("missing file path in --station {spec}"));
        }
        let parts: Vec<_> = coords.split(',').collect();
        if parts.len() != 3 {
            return Err(format!(
                "--station {spec} must use FILE@X,Y,DEG in metres and clockwise degrees"
            ));
        }
        let nums: Option<Vec<f64>> = parts
            .into_iter()
            .map(|s| s.parse::<f64>().ok().filter(|v| v.is_finite()))
            .collect();
        let Some(nums) = nums else {
            return Err(format!("--station {spec} requires finite X,Y,DEG numbers"));
        };
        Ok(StationSpec {
            path: path.to_owned(),
            pose: Pose {
                x_m: nums[0],
                y_m: nums[1],
                heading_deg: nums[2],
            },
        })
    } else {
        Ok(StationSpec {
            path: spec.to_owned(),
            pose: Pose::default(),
        })
    }
}

fn parse_mask(spec: &str) -> Result<Vec<(f64, f64)>, String> {
    if spec == "none" {
        return Ok(Vec::new());
    }
    let Some((a, b)) = spec.split_once('-') else {
        return Err("--mask requires START-END in [0, 360) or 'none'".into());
    };
    let start = a
        .parse::<f64>()
        .ok()
        .filter(|d| (0.0..360.0).contains(d))
        .ok_or("--mask START must be in [0, 360)")?;
    let end = b
        .parse::<f64>()
        .ok()
        .filter(|d| (0.0..=360.0).contains(d))
        .ok_or("--mask END must be in [0, 360]")?;
    if (start - end).abs() < f64::EPSILON {
        return Err("--mask START and END must differ".into());
    }
    Ok(vec![(start, end)])
}

fn next_arg<'a>(
    iter: &mut impl Iterator<Item = &'a str>,
    flag: &str,
    allow_leading_dash: bool,
) -> Result<&'a str, String> {
    iter.next()
        .filter(|v| !v.is_empty() && (allow_leading_dash || !v.starts_with("--")))
        .ok_or_else(|| format!("{flag} requires a value"))
}

fn parse(args: &[String]) -> Result<Options, String> {
    let mut opts = Options {
        stations: Vec::new(),
        scans: None,
        cell_m: DEFAULT_CELL_M,
        extent_m: None,
        forward_deg: None,
        offset_m: None,
        mask: None,
        html: false,
    };
    let mut seen_cell = false;
    let mut iter = args.iter().map(String::as_str);
    while let Some(flag) = iter.next() {
        match flag {
            "--html" if !opts.html => opts.html = true,
            "--station" => {
                opts.stations
                    .push(parse_station(next_arg(&mut iter, flag, false)?)?);
            }
            "--scans" if opts.scans.is_none() => {
                opts.scans = Some(
                    scan_range(next_arg(&mut iter, flag, false)?)
                        .ok_or("--scans requires FIRST-LAST with 1 <= FIRST <= LAST")?,
                );
            }
            "--cell-cm" if !seen_cell => {
                seen_cell = true;
                let cm = next_arg(&mut iter, flag, false)?
                    .parse::<f64>()
                    .ok()
                    .filter(|v| v.is_finite() && (1.0..=100.0).contains(v))
                    .ok_or("--cell-cm requires a size between 1 and 100 cm")?;
                opts.cell_m = cm / 100.0;
            }
            "--extent-m" if opts.extent_m.is_none() => {
                let m = next_arg(&mut iter, flag, false)?
                    .parse::<f64>()
                    .ok()
                    .filter(|v| v.is_finite() && (0.5..=25.0).contains(v))
                    .ok_or("--extent-m requires a half-extent between 0.5 and 25 m")?;
                opts.extent_m = Some(m);
            }
            "--forward-deg" if opts.forward_deg.is_none() => {
                let deg = next_arg(&mut iter, flag, false)?
                    .parse::<f64>()
                    .ok()
                    .filter(|v| (0.0..360.0).contains(v))
                    .ok_or("--forward-deg requires a finite angle in [0, 360)")?;
                opts.forward_deg = Some(deg);
            }
            "--offset-cm" if opts.offset_m.is_none() => {
                let cm = next_arg(&mut iter, flag, true)?
                    .parse::<f64>()
                    .ok()
                    .filter(|v| v.is_finite() && (-50.0..=50.0).contains(v))
                    .ok_or("--offset-cm requires a forward offset in [-50, 50] cm")?;
                opts.offset_m = Some(cm / 100.0);
            }
            "--mask" if opts.mask.is_none() => {
                opts.mask = Some(parse_mask(next_arg(&mut iter, flag, false)?)?);
            }
            "--html" | "--scans" | "--cell-cm" | "--extent-m" | "--forward-deg" | "--offset-cm"
            | "--mask" => {
                return Err(format!("duplicate option {flag}"));
            }
            _ => return Err(format!("unknown option {flag}")),
        }
    }
    Ok(opts)
}

fn encode_grid(grid: &OccupancyGrid, frontiers: &[(usize, usize)]) -> String {
    let cols = grid.cols();
    let rows = grid.rows();
    let mut is_frontier = vec![false; cols * rows];
    for &(c, r) in frontiers {
        is_frontier[r * cols + c] = true;
    }
    let mut out = String::with_capacity(cols * rows);
    for r in 0..rows {
        for c in 0..cols {
            let ch = match grid.state(c, r) {
                CellState::Unknown => '0',
                CellState::Free if is_frontier[r * cols + c] => '3',
                CellState::Free => '1',
                CellState::Occupied => '2',
            };
            out.push(ch);
        }
    }
    out
}

fn world_hits(pose: Pose, mount: &Mount, samples: &[ld19::Sample]) -> Vec<[f64; 2]> {
    let scanner = mount.scanner_pose(pose);
    samples
        .iter()
        .filter_map(|&s| match mount.classify(s) {
            RayKind::Hit {
                bearing_deg,
                range_m,
            } => {
                let (sin, cos) = (scanner.heading_deg + bearing_deg).to_radians().sin_cos();
                Some([scanner.x_m + range_m * sin, scanner.y_m + range_m * cos])
            }
            _ => None,
        })
        .collect()
}

fn station_label(index: usize, path: &str) -> String {
    let p = Path::new(path);
    let name = p
        .parent()
        .and_then(|d| d.file_name())
        .or_else(|| p.file_stem())
        .and_then(|s| s.to_str())
        .unwrap_or("capture");
    let short = name.split("-202").next().unwrap_or(name);
    format!("Station {} · {short}", index + 1)
}

pub fn run(args: &[String]) -> Result<(), String> {
    let opts = parse(args)?;
    let recorded = !opts.stations.is_empty();
    if opts.scans.is_some() && !recorded {
        return Err("--scans requires at least one --station FILE".into());
    }

    let mut mount = Mount::mouse();
    if let Some(deg) = opts.forward_deg {
        mount.forward_deg = deg;
    }
    if let Some(offset) = opts.offset_m {
        mount.forward_offset_m = offset;
    }
    if let Some(mask) = opts.mask {
        mount.masked_raw_deg = mask;
    }

    let extent_m = opts.extent_m.unwrap_or(if recorded { 3.5 } else { 2.0 });
    let mut grid = OccupancyGrid::centered(extent_m, opts.cell_m);
    let mut snapshots = Vec::new();

    if recorded {
        for (idx, spec) in opts.stations.iter().enumerate() {
            let bytes =
                fs::read(&spec.path).map_err(|err| format!("cannot read {}: {err}", spec.path))?;
            let decoded = ld19::decode(&bytes);
            let all_scans = comparison::revolutions(&decoded);
            if all_scans.is_empty() {
                return Err(format!("{} contains no complete scans", spec.path));
            }
            let count = all_scans.len();
            let (first, last) = opts.scans.unwrap_or((1, count));
            let selected = all_scans.get(first - 1..last).ok_or_else(|| {
                format!(
                    "--scans {first}-{last} exceeds available range 1-{count} in {}",
                    spec.path
                )
            })?;
            let samples = selected.concat();
            let stats = grid.integrate_scan(spec.pose, &mount, &samples);
            let frontiers = grid.frontiers();
            snapshots.push(StationSnapshot {
                label: station_label(idx, &spec.path),
                pose: spec.pose,
                scanner: mount.scanner_pose(spec.pose),
                rotations: selected.len(),
                stats,
                counts: grid.counts(),
                frontiers: frontiers.len(),
                cells: encode_grid(&grid, &frontiers),
                hits: world_hits(spec.pose, &mount, &selected[0]),
            });
        }
    } else {
        for (idx, plan) in room::DEMO_STATIONS.iter().enumerate() {
            let scan = room::simulate_scan(plan.pose, &mount);
            let stats = grid.integrate_scan(plan.pose, &mount, &scan);
            let frontiers = grid.frontiers();
            snapshots.push(StationSnapshot {
                label: format!("Station {} · {}", idx + 1, plan.label),
                pose: plan.pose,
                scanner: mount.scanner_pose(plan.pose),
                rotations: 1,
                stats,
                counts: grid.counts(),
                frontiers: frontiers.len(),
                cells: encode_grid(&grid, &frontiers),
                hits: world_hits(plan.pose, &mount, &scan),
            });
        }
    }

    if opts.html {
        print!("{}", render_html(&grid, &mount, &snapshots, recorded));
    } else {
        print_summary(&grid, &mount, &snapshots, recorded);
    }
    Ok(())
}

fn print_summary(
    grid: &OccupancyGrid,
    mount: &Mount,
    snapshots: &[StationSnapshot],
    recorded: bool,
) {
    println!(
        "Occupancy Map — {}",
        if recorded { "recording" } else { "simulation" }
    );
    println!(
        "Grid {}x{} cells at {:.1} cm ({:.2}..{:+.2} m)",
        grid.cols(),
        grid.rows(),
        grid.cell_m() * 100.0,
        grid.min_x_m(),
        grid.min_x_m() + grid.cols() as f64 * grid.cell_m()
    );
    let mask_desc = if mount.masked_raw_deg.is_empty() {
        "none".to_owned()
    } else {
        mount
            .masked_raw_deg
            .iter()
            .map(|(a, b)| format!("[{a:.0}°, {b:.0}°)"))
            .collect::<Vec<_>>()
            .join(", ")
    };
    println!(
        "Mount: raw forward {:.1}° · forward offset {:+.1} cm · masked raw {}",
        mount.forward_deg,
        mount.forward_offset_m * 100.0,
        mask_desc
    );
    println!(
        "{:<32}{:<24}{:<8}{:<22}{:<11}{:<11}Frontiers",
        "Station", "Pose (x, y, deg)", "Scans", "Hits/Masked/Missing", "Free m²", "Occupied"
    );
    let cell_area = grid.cell_m() * grid.cell_m();
    for snap in snapshots {
        let pose = format!(
            "({:+.2}, {:+.2}, {:+.1}°)",
            snap.pose.x_m, snap.pose.y_m, snap.pose.heading_deg
        );
        let rays = format!(
            "{}/{}/{}",
            snap.stats.hits, snap.stats.masked, snap.stats.missing
        );
        let free_m2 = format!("{:.2}", snap.counts.free as f64 * cell_area);
        println!(
            "{:<32}{:<24}{:<8}{:<22}{:<11}{:<11}{}",
            snap.label, pose, snap.rotations, rays, free_m2, snap.counts.occupied, snap.frontiers
        );
    }
}

fn render_html(
    grid: &OccupancyGrid,
    mount: &Mount,
    snapshots: &[StationSnapshot],
    recorded: bool,
) -> String {
    let mask_bearings: Vec<_> = mount
        .masked_raw_deg
        .iter()
        .map(|&(a, b)| {
            [
                comparison::bearing_deg(a, mount.forward_deg),
                comparison::bearing_deg(b, mount.forward_deg),
            ]
        })
        .collect();
    let mut walls_js = String::from("[");
    if !recorded {
        for seg in room::surfaces() {
            write!(
                walls_js,
                "[{:.3},{:.3},{:.3},{:.3}],",
                seg.a.x, seg.a.y, seg.b.x, seg.b.y
            )
            .unwrap();
        }
    }
    walls_js.push(']');

    let mut data = format!(
        "const recorded={recorded}, cols={}, rows={}, cellM={}, minX={}, minY={},
        forwardDeg={}, offsetM={}, maskBearings={mask_bearings:?}, trueWalls={walls_js}, stations=[",
        grid.cols(),
        grid.rows(),
        grid.cell_m(),
        grid.min_x_m(),
        grid.min_y_m(),
        mount.forward_deg,
        mount.forward_offset_m,
    );
    for s in snapshots {
        write!(
            data,
            "{{label:{:?},pose:[{:.4},{:.4},{:.3}],scanner:[{:.4},{:.4}],rotations:{},
            hits:{},masked:{},missing:{},free:{},occupied:{},unknown:{},frontiers:{},
            cells:{:?},points:[",
            s.label,
            s.pose.x_m,
            s.pose.y_m,
            s.pose.heading_deg,
            s.scanner.x_m,
            s.scanner.y_m,
            s.rotations,
            s.stats.hits,
            s.stats.masked,
            s.stats.missing,
            s.counts.free,
            s.counts.occupied,
            s.counts.unknown,
            s.frontiers,
            s.cells,
        )
        .unwrap();
        for &[hx, hy] in &s.hits {
            write!(data, "[{hx:.4},{hy:.4}],").unwrap();
        }
        data.push_str("]},");
    }
    data.push_str("];");
    include_str!("map.html").replace("/* MAP_DATA */", &data)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_station_pose_and_mask_variants() {
        let s = parse_station("recordings/wall/raw.bin@0.25,-0.5,86.7").unwrap();
        assert_eq!(s.path, "recordings/wall/raw.bin");
        assert_eq!(
            s.pose,
            Pose {
                x_m: 0.25,
                y_m: -0.5,
                heading_deg: 86.7
            }
        );
        let default_pose = parse_station("raw.bin").unwrap();
        assert_eq!(default_pose.pose, Pose::default());
        assert_eq!(parse_mask("none").unwrap(), Vec::<(f64, f64)>::new());
        assert_eq!(parse_mask("66-148").unwrap(), vec![(66.0, 148.0)]);

        for bad in ["", "@0,0,0", "a.bin@0,0", "a.bin@0,0,NaN"] {
            assert!(parse_station(bad).is_err(), "{bad}");
        }
        for bad in ["66", "66-66", "-1-90", "90-361"] {
            assert!(parse_mask(bad).is_err(), "{bad}");
        }
    }
}
