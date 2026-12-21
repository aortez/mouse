use std::fs;

use mouse_sim::{
    comparison,
    frontier::{ExplorePolicy, recommend_views},
    ld19,
    occupancy::{DEFAULT_CELL_M, Mount, OccupancyGrid, Pose},
    patrol::{DynamicRoom, RoomLayout},
    runtime::{
        ExperimentRuntime, GoalOutcome, NavControllerKind, RuntimeCommand, RuntimeConfig,
        score_against_room,
    },
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum BenchMode {
    Both,
    Stations,
    Drive,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ControllerChoice {
    Scripted,
    Learned,
    Both,
}

struct Options {
    layouts: Vec<RoomLayout>,
    mode: BenchMode,
    controller: ControllerChoice,
    stops: usize,
    budget_m: Option<f64>,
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
        layouts: vec![RoomLayout::TwoBoxes],
        mode: BenchMode::Both,
        controller: ControllerChoice::Scripted,
        stops: 3,
        budget_m: None,
        stations: Vec::new(),
    };
    let mut seen_layout = false;
    let mut seen_mode = false;
    let mut seen_controller = false;
    let mut seen_stops = false;
    let mut seen_budget = false;
    let mut iter = args.iter().map(String::as_str);
    while let Some(flag) = iter.next() {
        let mut val = || {
            iter.next()
                .filter(|v| !v.is_empty())
                .ok_or_else(|| format!("{flag} requires a value"))
        };
        match flag {
            "--layout" if !seen_layout => {
                seen_layout = true;
                let spec = val()?;
                opts.layouts = if spec == "all" {
                    RoomLayout::ALL.to_vec()
                } else if let Some(layout) = RoomLayout::parse(spec) {
                    vec![layout]
                } else {
                    return Err(format!(
                        "unknown --layout {spec} (expected two-boxes, two-rooms, l-corridor, slalom, crossroads, or all)"
                    ));
                };
            }
            "--layout" => return Err("duplicate option --layout".into()),
            "--mode" if !seen_mode => {
                seen_mode = true;
                opts.mode = match val()? {
                    "both" => BenchMode::Both,
                    "stations" => BenchMode::Stations,
                    "drive" => BenchMode::Drive,
                    other => {
                        return Err(format!(
                            "unknown --mode {other} (expected both, stations, or drive)"
                        ));
                    }
                };
            }
            "--mode" => return Err("duplicate option --mode".into()),
            "--controller" if !seen_controller => {
                seen_controller = true;
                opts.controller = match val()? {
                    "scripted" => ControllerChoice::Scripted,
                    "learned" => ControllerChoice::Learned,
                    "both" => ControllerChoice::Both,
                    other => {
                        return Err(format!(
                            "unknown --controller {other} (expected scripted, learned, or both)"
                        ));
                    }
                };
            }
            "--controller" => return Err("duplicate option --controller".into()),
            "--stops" if !seen_stops => {
                seen_stops = true;
                opts.stops = val()?
                    .parse::<usize>()
                    .ok()
                    .filter(|&n| (1..=12).contains(&n))
                    .ok_or("--stops requires an integer between 1 and 12")?;
            }
            "--stops" => return Err("duplicate option --stops".into()),
            "--budget-m" if !seen_budget => {
                seen_budget = true;
                opts.budget_m = Some(
                    val()?
                        .parse::<f64>()
                        .ok()
                        .filter(|v| v.is_finite() && (0.2..=30.0).contains(v))
                        .ok_or("--budget-m requires a number between 0.2 and 30.0")?,
                );
            }
            "--budget-m" => return Err("duplicate option --budget-m".into()),
            "--station" => opts.stations.push(parse_station(val()?)?),
            other => return Err(format!("unknown option {other}")),
        }
    }
    if (seen_layout || seen_stops || seen_mode || seen_controller || seen_budget)
        && !opts.stations.is_empty()
    {
        return Err(
            "--layout, --mode, --controller, --stops, and --budget-m only apply to the simulated room benchmark".into(),
        );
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

    let budget_note = opts
        .budget_m
        .map_or_else(String::new, |b| format!(" · travel budget {b:.2} m"));

    for (idx, &layout) in opts.layouts.iter().enumerate() {
        if idx > 0 {
            println!("\n{}", "=".repeat(86));
        }
        let start = layout.default_start_pose();
        let layout_note = if opts.layouts.len() > 1 || layout != RoomLayout::TwoBoxes {
            format!(" [{}]", layout.label())
        } else {
            String::new()
        };
        println!(
            "Frontier Exploration Benchmark{layout_note} — {} stops from ({:+.2}, {:+.2}, {:+.1}°){budget_note}",
            opts.stops, start.x_m, start.y_m, start.heading_deg
        );

        if matches!(opts.mode, BenchMode::Both | BenchMode::Stations) {
            run_stations_benchmark(&opts, layout, &mount, start);
        }
        if opts.mode == BenchMode::Both {
            println!();
        }
        if matches!(opts.mode, BenchMode::Both | BenchMode::Drive) {
            run_drive_benchmark(&opts, layout, &mount, start);
        }
    }

    Ok(())
}

fn run_stations_benchmark(opts: &Options, layout: RoomLayout, mount: &Mount, start: Pose) {
    let room = DynamicRoom::from_layout(layout);
    println!("\n=== Benchmark 1: Ideal Viewpoint Selection (discrete station jumps) ===");
    for (name, policy) in [
        ("Geometry (gain / cost)", ExplorePolicy::Geometry),
        ("Nearest (min travel + turn)", ExplorePolicy::Nearest),
    ] {
        println!("\nPolicy: {name}");
        println!(
            "{:<7}{:<16}{:<24}{:<10}{:<9}{:<13}{:<13}True floor",
            "Stop", "Action", "Pose (x, y, deg)", "Travel", "Turn", "Predicted", "Actual"
        );
        let mut grid = OccupancyGrid::centered(2.0, DEFAULT_CELL_M);
        let area = grid.cell_m() * grid.cell_m();
        let mut pose = start;
        let s0 = room.simulate_scan(pose, mount);
        grid.integrate_scan(pose, mount, &s0);
        let mut known_prev = grid.counts().free + grid.counts().occupied;
        let s0_truth = score_against_room(&room, &grid);
        println!(
            "{:<7}{:<16}{:<24}{:<10}{:<9}{:<13}{:<13}{:5.1}% ({:.2} m²)",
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
            s0_truth.free_coverage_ratio * 100.0,
            s0_truth.true_free_m2,
        );

        let mut total_travel = 0.0;
        let mut total_turn = 0.0;
        for stop in 1..=opts.stops {
            let views = recommend_views(&grid, pose, mount, policy);
            let Some(choice) = views.into_iter().find(|cand| {
                opts.budget_m
                    .is_none_or(|b| total_travel + cand.travel_m <= b + 1e-6)
            }) else {
                break;
            };
            pose = choice.pose;
            total_travel += choice.travel_m;
            total_turn += choice.turn_deg;
            let scan = room.simulate_scan(pose, mount);
            grid.integrate_scan(pose, mount, &scan);
            let counts = grid.counts();
            let known_now = counts.free + counts.occupied;
            let actual_m2 = known_now.saturating_sub(known_prev) as f64 * area;
            known_prev = known_now;
            let truth = score_against_room(&room, &grid);
            println!(
                "{:<7}{:<16}{:<24}{:<10}{:<9}{:<13}{:<13}{:5.1}% ({:.2} m²)",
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
                truth.free_coverage_ratio * 100.0,
                truth.true_free_m2,
            );
        }
        let truth = score_against_room(&room, &grid);
        println!(
            "Summary: {:.1}% true floor ({:.2} m²) · {:.1}% wall recall · {} false-free · {} frontiers · {:.2} m travel · {:.0}° turning",
            truth.free_coverage_ratio * 100.0,
            truth.true_free_m2,
            truth.wall_recall_ratio * 100.0,
            truth.false_free_obstacles,
            grid.frontiers().len(),
            total_travel,
            total_turn
        );
    }
}

fn run_drive_benchmark(opts: &Options, layout: RoomLayout, mount: &Mount, start: Pose) {
    let controllers: &[NavControllerKind] = match opts.controller {
        ControllerChoice::Scripted => &[NavControllerKind::Scripted],
        ControllerChoice::Learned => &[NavControllerKind::Learned],
        ControllerChoice::Both => &[NavControllerKind::Scripted, NavControllerKind::Learned],
    };

    println!("=== Benchmark 2: Closed-Loop Navigation (10 Hz LiDAR + controller + Reflex) ===");
    for &controller in controllers {
        for (name, policy) in [
            ("Geometry (gain / cost)", ExplorePolicy::Geometry),
            ("Nearest (min travel + turn)", ExplorePolicy::Nearest),
        ] {
            println!("\nPolicy: {name} · Controller: {}", controller.label());
            println!(
                "{:<7}{:<16}{:<24}{:<9}{:<8}{:<11}{:<11}{:<11}True floor",
                "Leg",
                "Action",
                "Pose (x, y, deg)",
                "Driven",
                "Turned",
                "Predicted",
                "True gain",
                "Outcome"
            );
            let mut rt = ExperimentRuntime::new(RuntimeConfig {
                room: DynamicRoom::from_layout(layout),
                start_pose: start,
                physical_mount: mount.clone(),
                estimated_mount: mount.clone(),
                policy,
                controller,
                ..RuntimeConfig::default()
            });
            let s0_truth = rt.score();
            println!(
                "{:<7}{:<16}{:<24}{:<9}{:<8}{:<11}{:<11}{:<11}{:5.1}% ({:.2} m²)",
                "Start",
                "Initial scan",
                format!(
                    "({:+.2}, {:+.2}, {:+.1}°)",
                    start.x_m, start.y_m, start.heading_deg
                ),
                "0.00 m",
                "0°",
                "-",
                "-",
                "-",
                s0_truth.free_coverage_ratio * 100.0,
                s0_truth.true_free_m2,
            );

            let mut failed_goals: Vec<(f64, f64)> = Vec::new();
            let mut arrived_legs = 0usize;
            let mut non_arrived_legs = 0usize;
            for leg in 1..=opts.stops {
                if opts
                    .budget_m
                    .is_some_and(|b| rt.snapshot().actual_travel_m >= b - 1e-6)
                {
                    break;
                }
                let Some(choice) = rt.candidates().into_iter().find(|cand| {
                    !failed_goals
                        .iter()
                        .any(|&(fx, fy)| (cand.pose.x_m - fx).hypot(cand.pose.y_m - fy) < 0.35)
                }) else {
                    break;
                };
                let prev_snap = rt.snapshot();
                let prev_truth = rt.score();

                rt.execute(RuntimeCommand::DispatchGoal(choice.clone()));
                let mut hit_budget = false;
                while rt.snapshot().has_active_goal {
                    if opts
                        .budget_m
                        .is_some_and(|b| rt.snapshot().actual_travel_m >= b)
                    {
                        rt.execute(RuntimeCommand::CancelGoal);
                        hit_budget = true;
                        break;
                    }
                    rt.step_ticks(1);
                }

                let snap = rt.snapshot();
                let truth = rt.score();
                let outcome = snap.last_goal_outcome.unwrap_or(GoalOutcome::Cancelled);
                let outcome_label = if hit_budget {
                    "Budget"
                } else {
                    outcome.label()
                };
                if outcome == GoalOutcome::Arrived {
                    arrived_legs += 1;
                } else if !hit_budget {
                    non_arrived_legs += 1;
                    failed_goals.push((choice.pose.x_m, choice.pose.y_m));
                }
                let leg_travel = (snap.actual_travel_m - prev_snap.actual_travel_m).max(0.0);
                let leg_turn = (snap.actual_turn_deg - prev_snap.actual_turn_deg).max(0.0);
                let true_gain = (truth.true_free_m2 - prev_truth.true_free_m2).max(0.0);
                println!(
                    "{:<7}{:<16}{:<24}{:<9}{:<8}{:<11}{:<11}{:<11}{:5.1}% ({:.2} m²)",
                    format!("#{leg} {}", choice.id),
                    choice.kind,
                    format!(
                        "({:+.2}, {:+.2}, {:+.1}°)",
                        snap.pose.x_m, snap.pose.y_m, snap.pose.heading_deg
                    ),
                    format!("{leg_travel:.2} m"),
                    format!("{leg_turn:.0}°"),
                    format!("+{:.2} m²", choice.predicted_unknown_m2),
                    format!("+{true_gain:.2} m²"),
                    outcome_label,
                    truth.free_coverage_ratio * 100.0,
                    truth.true_free_m2,
                );
            }

            let snap = rt.snapshot();
            let truth = rt.score();
            println!(
                "Summary: {:.1}% true floor ({:.2} m²) · {:.1}% wall recall · {} false-free · {} contacts · {arrived_legs} arrived / {non_arrived_legs} stalled-or-blocked · {:.1} s · {:.2} m driven · {:.0}° turned",
                truth.free_coverage_ratio * 100.0,
                truth.true_free_m2,
                truth.wall_recall_ratio * 100.0,
                truth.false_free_obstacles,
                snap.wall_contacts,
                snap.sim_time_s,
                snap.actual_travel_m,
                snap.actual_turn_deg
            );
        }
    }
}
