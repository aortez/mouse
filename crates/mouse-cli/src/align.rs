use std::fs;

use mouse_sim::{
    comparison::{self, bearing_deg},
    ld19,
    occupancy::{DEFAULT_CELL_M, Mount, OccupancyGrid, Pose},
    patrol::{DynamicRoom, RoomLayout},
    scan_match::{ScanMatchResult, SearchWindow, match_scan_to_grid},
};
use serde::Serialize;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum WindowKind {
    Local,
    Turn,
    Full,
}

impl WindowKind {
    fn to_window(self) -> SearchWindow {
        match self {
            Self::Local => SearchWindow::local_step(),
            Self::Turn => SearchWindow::wide_turn(),
            Self::Full => SearchWindow::full_yaw(0.40),
        }
    }
}

struct StationArg {
    path: String,
    prior: Option<Pose>,
}

struct Options {
    stations: Vec<StationArg>,
    window: WindowKind,
    cell_m: f64,
    extent_m: Option<f64>,
    mount: Mount,
    json: bool,
}

fn parse_station(spec: &str) -> Result<StationArg, String> {
    if spec.is_empty() {
        return Err("--station requires FILE or FILE@X,Y,DEG".into());
    }
    if let Some((path, coords)) = spec.rsplit_once('@') {
        if path.is_empty() {
            return Err(format!("missing file path in --station {spec}"));
        }
        let nums: Option<Vec<f64>> = coords
            .split(',')
            .map(|s| s.parse::<f64>().ok().filter(|v| v.is_finite()))
            .collect();
        let Some(nums) = nums.filter(|v| v.len() == 3) else {
            return Err(format!("--station {spec} must use FILE@X,Y,DEG"));
        };
        Ok(StationArg {
            path: path.to_owned(),
            prior: Some(Pose {
                x_m: nums[0],
                y_m: nums[1],
                heading_deg: nums[2],
            }),
        })
    } else {
        Ok(StationArg {
            path: spec.to_owned(),
            prior: None,
        })
    }
}

fn parse_mask(spec: &str) -> Result<Vec<(f64, f64)>, String> {
    if spec == "none" {
        return Ok(Vec::new());
    }
    let Some((a, b)) = spec.split_once('-') else {
        return Err("--mask requires START-END or 'none'".into());
    };
    let start = a
        .parse::<f64>()
        .ok()
        .filter(|v| (0.0..360.0).contains(v))
        .ok_or("--mask START must be in [0, 360)")?;
    let end = b
        .parse::<f64>()
        .ok()
        .filter(|v| (0.0..=360.0).contains(v))
        .ok_or("--mask END must be in [0, 360]")?;
    Ok(vec![(start, end)])
}

fn parse(args: &[String]) -> Result<Options, String> {
    let mut opts = Options {
        stations: Vec::new(),
        window: WindowKind::Turn,
        cell_m: DEFAULT_CELL_M,
        extent_m: None,
        mount: Mount::mouse(),
        json: false,
    };
    let mut iter = args.iter().map(String::as_str);
    while let Some(flag) = iter.next() {
        let mut val = || {
            iter.next()
                .filter(|v| !v.is_empty())
                .ok_or_else(|| format!("{flag} requires a value"))
        };
        match flag {
            "--station" => opts.stations.push(parse_station(val()?)?),
            "--window" => {
                opts.window = match val()? {
                    "local" => WindowKind::Local,
                    "turn" => WindowKind::Turn,
                    "full" => WindowKind::Full,
                    other => {
                        return Err(format!(
                            "unknown --window {other} (expected local, turn, or full)"
                        ));
                    }
                };
            }
            "--cell-cm" => {
                let cm = val()?
                    .parse::<f64>()
                    .ok()
                    .filter(|v| v.is_finite() && (1.0..=50.0).contains(v))
                    .ok_or("--cell-cm requires 1..=50")?;
                opts.cell_m = cm / 100.0;
            }
            "--extent-m" => {
                let m = val()?
                    .parse::<f64>()
                    .ok()
                    .filter(|v| v.is_finite() && (0.5..=25.0).contains(v))
                    .ok_or("--extent-m requires 0.5..=25")?;
                opts.extent_m = Some(m);
            }
            "--forward-deg" => {
                opts.mount.forward_deg = val()?
                    .parse::<f64>()
                    .ok()
                    .filter(|v| (0.0..360.0).contains(v))
                    .ok_or("--forward-deg requires [0, 360)")?;
            }
            "--offset-cm" => {
                let cm = val()?
                    .parse::<f64>()
                    .ok()
                    .filter(|v| v.is_finite() && (-50.0..=50.0).contains(v))
                    .ok_or("--offset-cm requires [-50, 50]")?;
                opts.mount.forward_offset_m = cm / 100.0;
            }
            "--mask" => opts.mount.masked_raw_deg = parse_mask(val()?)?,
            "--json" => opts.json = true,
            other => return Err(format!("unknown option {other}")),
        }
    }
    if opts.stations.len() == 1 {
        return Err("provide at least two --station recordings (or none for simulation)".into());
    }
    Ok(opts)
}

#[derive(Serialize)]
struct AlignRow {
    station: usize,
    label: String,
    prior: [f64; 3],
    aligned: [f64; 3],
    delta_xy_m: f64,
    delta_deg: f64,
    score: f64,
    inlier_ratio: f64,
    valid_hits: usize,
    accepted: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    truth_err_mm: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    truth_err_deg: Option<f64>,
}

fn row_from_match(
    station: usize,
    label: String,
    m: ScanMatchResult,
    truth: Option<Pose>,
) -> AlignRow {
    let truth_err_mm = truth.map(|t| (m.pose.x_m - t.x_m).hypot(m.pose.y_m - t.y_m) * 1000.0);
    let truth_err_deg = truth.map(|t| bearing_deg(m.pose.heading_deg, t.heading_deg).abs());
    AlignRow {
        station,
        label,
        prior: [m.prior.x_m, m.prior.y_m, m.prior.heading_deg],
        aligned: [m.pose.x_m, m.pose.y_m, m.pose.heading_deg],
        delta_xy_m: m.delta_xy_m,
        delta_deg: m.delta_deg,
        score: m.score,
        inlier_ratio: m.inlier_ratio,
        valid_hits: m.valid_hits,
        accepted: m.accepted,
        truth_err_mm,
        truth_err_deg,
    }
}

fn run_simulated(opts: &Options) -> Result<Vec<AlignRow>, String> {
    let room = DynamicRoom::from_layout(RoomLayout::TwoBoxes);
    let extent = opts.extent_m.unwrap_or(2.2);
    let mut grid = OccupancyGrid::centered(extent, opts.cell_m);
    let plan = [
        (
            "Start (reference)",
            Pose {
                x_m: 0.0,
                y_m: -0.35,
                heading_deg: 0.0,
            },
            Pose {
                x_m: 0.0,
                y_m: -0.35,
                heading_deg: 0.0,
            },
            SearchWindow::local_step(),
        ),
        (
            "Right turn (zero yaw prior)",
            Pose {
                x_m: 0.02,
                y_m: -0.33,
                heading_deg: 86.7,
            },
            Pose {
                x_m: 0.0,
                y_m: -0.35,
                heading_deg: 0.0,
            },
            SearchWindow::wide_turn(),
        ),
        (
            "Step forward + drift prior",
            Pose {
                x_m: 0.28,
                y_m: -0.31,
                heading_deg: 93.0,
            },
            Pose {
                x_m: 0.16,
                y_m: -0.22,
                heading_deg: 82.0,
            },
            SearchWindow::local_step(),
        ),
    ];

    let mut rows = Vec::new();
    for (idx, (label, truth, prior, win)) in plan.into_iter().enumerate() {
        let scan = room.simulate_scan(truth, &opts.mount);
        if idx == 0 {
            for _ in 0..3 {
                grid.integrate_scan(truth, &opts.mount, &scan);
            }
            rows.push(AlignRow {
                station: 1,
                label: label.to_owned(),
                prior: [truth.x_m, truth.y_m, truth.heading_deg],
                aligned: [truth.x_m, truth.y_m, truth.heading_deg],
                delta_xy_m: 0.0,
                delta_deg: 0.0,
                score: 1.0,
                inlier_ratio: 1.0,
                valid_hits: scan.len(),
                accepted: true,
                truth_err_mm: Some(0.0),
                truth_err_deg: Some(0.0),
            });
        } else {
            let m = match_scan_to_grid(&grid, &opts.mount, &scan, prior, win);
            for _ in 0..3 {
                grid.integrate_scan(m.pose, &opts.mount, &scan);
            }
            rows.push(row_from_match(idx + 1, label.to_owned(), m, Some(truth)));
        }
    }
    Ok(rows)
}

fn run_recordings(opts: &Options) -> Result<Vec<AlignRow>, String> {
    let extent = opts.extent_m.unwrap_or(4.0);
    let mut grid = OccupancyGrid::centered(extent, opts.cell_m);
    let mut rows = Vec::new();
    let mut prev_pose = Pose::default();

    for (idx, st) in opts.stations.iter().enumerate() {
        let bytes = fs::read(&st.path).map_err(|e| format!("cannot read {}: {e}", st.path))?;
        let decoded = ld19::decode(&bytes);
        let scans = comparison::revolutions(&decoded);
        let full_scans: Vec<_> = scans.into_iter().filter(|s| s.len() >= 100).collect();
        if full_scans.is_empty() {
            return Err(format!("{} contains no complete LiDAR rotations", st.path));
        }
        let prior = st.prior.unwrap_or(prev_pose);
        if idx == 0 {
            for samples in &full_scans {
                grid.integrate_scan(prior, &opts.mount, samples);
            }
            prev_pose = prior;
            rows.push(AlignRow {
                station: 1,
                label: st.path.clone(),
                prior: [prior.x_m, prior.y_m, prior.heading_deg],
                aligned: [prior.x_m, prior.y_m, prior.heading_deg],
                delta_xy_m: 0.0,
                delta_deg: 0.0,
                score: 1.0,
                inlier_ratio: 1.0,
                valid_hits: full_scans[0].len(),
                accepted: true,
                truth_err_mm: None,
                truth_err_deg: None,
            });
        } else {
            // Align the middle full revolution of the station, then fuse all scans at the aligned pose.
            let probe = &full_scans[full_scans.len() / 2];
            let m = match_scan_to_grid(&grid, &opts.mount, probe, prior, opts.window.to_window());
            for samples in &full_scans {
                grid.integrate_scan(m.pose, &opts.mount, samples);
            }
            prev_pose = m.pose;
            rows.push(row_from_match(idx + 1, st.path.clone(), m, None));
        }
    }
    Ok(rows)
}

pub fn run(args: &[String]) -> Result<(), String> {
    let opts = parse(args)?;
    let rows = if opts.stations.is_empty() {
        run_simulated(&opts)?
    } else {
        run_recordings(&opts)?
    };

    if opts.json {
        println!(
            "{}",
            serde_json::to_string_pretty(&rows).map_err(|e| e.to_string())?
        );
        return Ok(());
    }

    let mode = if opts.stations.is_empty() {
        "simulation"
    } else {
        "recording"
    };
    println!("2D Scan-to-Map Alignment ({mode})");
    println!(
        "{:<4}{:<24}{:<24}{:<10}{:<9}{:<8}{:<9}Status",
        "#", "Prior (x, y, deg)", "Aligned (x, y, deg)", "DeltaXY", "DeltaDeg", "Score", "Inliers"
    );
    for r in &rows {
        let status = if !r.accepted {
            "REJECTED".to_owned()
        } else if let (Some(mm), Some(deg)) = (r.truth_err_mm, r.truth_err_deg) {
            format!("OK (err {mm:.1} mm, {deg:.2}°)")
        } else {
            "OK".to_owned()
        };
        println!(
            "{:<4}{:<24}{:<24}{:<10}{:<9}{:<8}{:<9}{status}",
            r.station,
            format!(
                "({:+.2}, {:+.2}, {:+.1}°)",
                r.prior[0], r.prior[1], r.prior[2]
            ),
            format!(
                "({:+.2}, {:+.2}, {:+.1}°)",
                r.aligned[0], r.aligned[1], r.aligned[2]
            ),
            format!("{:.1} cm", r.delta_xy_m * 100.0),
            format!("{:+.2}°", r.delta_deg),
            format!("{:.2}", r.score),
            format!("{:.0}%", r.inlier_ratio * 100.0),
        );
    }
    Ok(())
}
