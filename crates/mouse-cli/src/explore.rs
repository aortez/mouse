use std::fs;

use mouse_sim::{
    comparison,
    frontier::{ExplorePolicy, recommend_views},
    ld19,
    occupancy::{DEFAULT_CELL_M, Mount, OccupancyGrid, Pose},
    patrol::DynamicRoom,
};

struct Options {
    stops: usize,
    stations: Vec<(String, Pose)>,
}

fn parse_station(spec: &str) -> Result<(String, Pose), String> {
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
        Ok((
            path.to_owned(),
            Pose {
                x_m: nums[0],
                y_m: nums[1],
                heading_deg: nums[2],
            },
        ))
    } else {
        Ok((spec.to_owned(), Pose::default()))
    }
}

fn parse(args: &[String]) -> Result<Options, String> {
    let mut opts = Options {
        stops: 3,
        stations: Vec::new(),
    };
    let mut seen_stops = false;
    let mut iter = args.iter().map(String::as_str);
    while let Some(flag) = iter.next() {
        let mut val = || {
            iter.next()
                .filter(|v| !v.is_empty())
                .ok_or_else(|| format!("{flag} requires a value"))
        };
        match flag {
            "--stops" if !seen_stops => {
                seen_stops = true;
                opts.stops = val()?
                    .parse::<usize>()
                    .ok()
                    .filter(|&n| (1..=12).contains(&n))
                    .ok_or("--stops requires an integer between 1 and 12")?;
            }
            "--station" => opts.stations.push(parse_station(val()?)?),
            "--stops" => return Err("duplicate option --stops".into()),
            other => return Err(format!("unknown option {other}")),
        }
    }
    if seen_stops && !opts.stations.is_empty() {
        return Err("--stops only applies to the simulated room benchmark".into());
    }
    Ok(opts)
}

pub fn run(args: &[String]) -> Result<(), String> {
    let opts = parse(args)?;
    let mount = Mount::mouse();

    if !opts.stations.is_empty() {
        let mut grid = OccupancyGrid::centered(3.5, DEFAULT_CELL_M);
        let mut last_pose = Pose::default();
        for (path, pose) in &opts.stations {
            let bytes = fs::read(path).map_err(|e| format!("cannot read {path}: {e}"))?;
            let rec = ld19::decode(&bytes);
            let scans = comparison::revolutions(&rec);
            if scans.is_empty() {
                return Err(format!("{path} contains no complete scans"));
            }
            grid.integrate_scan(*pose, &mount, &scans.concat());
            last_pose = *pose;
        }
        let views = recommend_views(&grid, last_pose, &mount, ExplorePolicy::Geometry);
        let counts = grid.counts();
        let area = grid.cell_m() * grid.cell_m();
        println!("Next-Best-View Recommendations — recording");
        println!(
            "Current pose ({:+.2} m, {:+.2} m, {:+.1}°) · Known free {:.2} m² · {} frontiers",
            last_pose.x_m,
            last_pose.y_m,
            last_pose.heading_deg,
            counts.free as f64 * area,
            grid.frontiers().len()
        );
        println!(
            "{:<5}{:<16}{:<24}{:<11}{:<10}{:<14}Score",
            "ID", "Action", "Pose (x, y, deg)", "Travel", "Turn", "Pred. gain"
        );
        for v in &views {
            let pose = format!(
                "({:+.2}, {:+.2}, {:+.1}°)",
                v.pose.x_m, v.pose.y_m, v.pose.heading_deg
            );
            println!(
                "{:<5}{:<16}{:<24}{:<11}{:<10}{:<14}{:.2}",
                v.id,
                v.kind,
                pose,
                format!("{:.2} m", v.travel_m),
                format!("{:.0}°", v.turn_deg),
                format!("+{:.2} m²", v.predicted_unknown_m2),
                v.geometry_score
            );
        }
        return Ok(());
    }

    let room = DynamicRoom::default();
    let start = Pose {
        x_m: 0.0,
        y_m: -0.35,
        heading_deg: 0.0,
    };
    println!(
        "Frontier Exploration Benchmark — {} stops from ({:+.2}, {:+.2}, {:+.1}°)",
        opts.stops, start.x_m, start.y_m, start.heading_deg
    );

    for (name, policy) in [
        ("Geometry (gain / cost)", ExplorePolicy::Geometry),
        ("Nearest (min travel + turn)", ExplorePolicy::Nearest),
    ] {
        println!("\nPolicy: {name}");
        println!(
            "{:<7}{:<16}{:<24}{:<10}{:<9}{:<13}{:<13}Known free",
            "Stop", "Action", "Pose (x, y, deg)", "Travel", "Turn", "Predicted", "Actual"
        );
        let mut grid = OccupancyGrid::centered(2.0, DEFAULT_CELL_M);
        let area = grid.cell_m() * grid.cell_m();
        let mut pose = start;
        let s0 = room.simulate_scan(pose, &mount);
        grid.integrate_scan(pose, &mount, &s0);
        let mut known_prev = grid.counts().free + grid.counts().occupied;
        println!(
            "{:<7}{:<16}{:<24}{:<10}{:<9}{:<13}{:<13}{:.2} m²",
            "Start",
            "Initial scan",
            format!(
                "({:+.2}, {:+.2}, {:+.1}°)",
                pose.x_m, pose.y_m, pose.heading_deg
            ),
            "0.00 m",
            "0°",
            "-",
            "-",
            grid.counts().free as f64 * area
        );

        let mut total_travel = 0.0;
        let mut total_turn = 0.0;
        for stop in 1..=opts.stops {
            let views = recommend_views(&grid, pose, &mount, policy);
            let Some(choice) = views.first() else {
                break;
            };
            pose = choice.pose;
            total_travel += choice.travel_m;
            total_turn += choice.turn_deg;
            let scan = room.simulate_scan(pose, &mount);
            grid.integrate_scan(pose, &mount, &scan);
            let counts = grid.counts();
            let known_now = counts.free + counts.occupied;
            let actual_m2 = known_now.saturating_sub(known_prev) as f64 * area;
            known_prev = known_now;
            println!(
                "{:<7}{:<16}{:<24}{:<10}{:<9}{:<13}{:<13}{:.2} m²",
                format!("#{stop} {}", choice.id),
                choice.kind,
                format!(
                    "({:+.2}, {:+.2}, {:+.1}°)",
                    pose.x_m, pose.y_m, pose.heading_deg
                ),
                format!("{:.2} m", choice.travel_m),
                format!("{:.0}°", choice.turn_deg),
                format!("+{:.2} m²", choice.predicted_unknown_m2),
                format!("+{:.2} m²", actual_m2),
                counts.free as f64 * area
            );
        }
        let end = grid.counts();
        println!(
            "Summary: {:.2} m² free · {} wall cells · {} frontiers remaining · {:.2} m travel · {:.0}° turning",
            end.free as f64 * area,
            end.occupied,
            grid.frontiers().len(),
            total_travel,
            total_turn
        );
    }
    Ok(())
}
