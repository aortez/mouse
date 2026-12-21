use mouse_motion::{
    Feedback, Prompt, Request,
    step::{
        LidarClearance, MAX_FORWARD_M, MAX_PIVOT_DEG, MIN_FORWARD_M, MIN_PIVOT_DEG,
        STEP_LINEAR_MPS, STEP_TRACK_WIDTH_M, StepDecision, StepInput, StepMove, StepStop,
        StepSupervisor,
    },
};
use mouse_sim::{
    comparison::bearing_deg,
    frontier::{CandidateView, ExplorePolicy, recommend_views},
    ld19::Sample,
    occupancy::{DEFAULT_CELL_M, Mount, OccupancyGrid, Pose},
    patrol::{DynamicRoom, RoomLayout},
    polar::PolarObservation,
    reflex,
    runtime::{FIXED_STEP_S, PerturbationModel, score_against_room},
    scan_match::{SearchWindow, match_scan_to_grid},
    stress::StressScenario,
};
use serde::Serialize;

struct Options {
    layout: RoomLayout,
    scenario: StressScenario,
    moves: Vec<StepMove>,
    steps: usize,
    seed: u64,
    align: bool,
    json: bool,
}

fn parse_move(spec: &str) -> Result<StepMove, String> {
    let Some((kind, val)) = spec.split_once(':') else {
        return Err(format!(
            "invalid --move {spec} (expected forward:METRES or pivot:DEG)"
        ));
    };
    let num: f64 = val
        .parse()
        .ok()
        .filter(|v: &f64| v.is_finite())
        .ok_or_else(|| format!("invalid number in --move {spec}"))?;
    let mv = match kind {
        "forward" | "fwd" => StepMove::Forward { distance_m: num },
        "pivot" | "turn" => StepMove::Pivot { angle_deg: num },
        _ => {
            return Err(format!(
                "unknown move kind '{kind}' (expected forward:METRES or pivot:DEG)"
            ));
        }
    };
    mv.validate().map_err(|_| {
        format!(
            "out-of-bounds --move {spec} (forward requires {MIN_FORWARD_M:.2}..={MAX_FORWARD_M:.2} m, pivot requires |deg| in {MIN_PIVOT_DEG:.0}..={MAX_PIVOT_DEG:.0}°)"
        )
    })?;
    Ok(mv)
}

fn parse(args: &[String]) -> Result<Options, String> {
    let mut opts = Options {
        layout: RoomLayout::TwoBoxes,
        scenario: StressScenario::DriveBias,
        moves: Vec::new(),
        steps: 8,
        seed: 1,
        align: true,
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
            "--layout" => {
                let s = val()?;
                opts.layout = RoomLayout::parse(s).ok_or_else(|| {
                    format!(
                        "unknown --layout {s} (expected two-boxes, two-rooms, l-corridor, slalom, or crossroads)"
                    )
                })?;
            }
            "--scenario" => {
                let s = val()?;
                opts.scenario = StressScenario::parse(s).ok_or_else(|| {
                    format!(
                        "unknown --scenario {s} (expected nominal, sensor-noise, latency-100ms, latency-200ms, drive-bias, miscalibrated, or sim-to-real)"
                    )
                })?;
            }
            "--move" => opts.moves.push(parse_move(val()?)?),
            "--steps" => {
                opts.steps = val()?
                    .parse::<usize>()
                    .ok()
                    .filter(|&n| (1..=60).contains(&n))
                    .ok_or("--steps requires 1..=60")?;
            }
            "--seed" => {
                opts.seed = val()?
                    .parse::<u64>()
                    .map_err(|_| "--seed requires an unsigned integer")?;
            }
            "--no-align" => opts.align = false,
            "--json" => opts.json = true,
            other => return Err(format!("unknown option {other}")),
        }
    }
    Ok(opts)
}

#[derive(Clone, Copy)]
struct LocalRng(u64);

impl LocalRng {
    fn new(seed: u64) -> Self {
        let x = seed ^ 0x517c_c1b7_2722_0a95;
        Self(if x == 0 { 1 } else { x })
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }

    fn next_f64(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64) * (1.0 / ((1_u64 << 53) as f64))
    }

    fn next_normal(&mut self) -> f64 {
        let u1 = self.next_f64().max(1e-12);
        let u2 = self.next_f64();
        (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()
    }
}

fn simulate_noisy_scan(
    room: &DynamicRoom,
    true_pose: Pose,
    physical_mount: &Mount,
    pert: PerturbationModel,
    rng: &mut LocalRng,
) -> Vec<Sample> {
    let mut samples = room.simulate_scan(true_pose, physical_mount);
    if pert.ray_dropout_prob > 0.0 || pert.range_noise_std_m > 0.0 {
        let max_mm = (physical_mount.max_range_m * 1000.0).round();
        for s in &mut samples {
            if s.range_mm == 0 || physical_mount.is_masked(s.angle_deg) {
                continue;
            }
            if pert.ray_dropout_prob > 0.0 && rng.next_f64() < pert.ray_dropout_prob {
                s.range_mm = 0;
                s.confidence = 0;
                continue;
            }
            if pert.range_noise_std_m > 0.0 {
                let noisy =
                    f64::from(s.range_mm) + rng.next_normal() * (pert.range_noise_std_m * 1000.0);
                s.range_mm = noisy.clamp(20.0, max_mm).round() as u16;
            }
        }
    }
    samples
}

fn lidar_clearance_from_scan(mount: &Mount, samples: &[Sample]) -> LidarClearance {
    let polar = PolarObservation::from_scan(Pose::default(), mount, samples, None);
    let sup = reflex::supervise(STEP_LINEAR_MPS, STEP_LINEAR_MPS, Some(&polar), 0.0);
    let forward_coverage_ok = !polar
        .bins
        .iter()
        .filter(|b| (-25.0..=25.0).contains(&b.bearing_deg))
        .any(|b| b.masked || b.missing || b.range_m.is_none());
    let forward_clearance_m = polar
        .bins
        .iter()
        .filter(|b| (-35.0..=35.0).contains(&b.bearing_deg))
        .filter_map(|b| b.range_m)
        .map(f64::from)
        .reduce(f64::min);
    LidarClearance {
        forward_clearance_m,
        forward_coverage_ok,
        reflex_veto: sup.veto.is_some(),
    }
}

fn next_step_for_goal(
    cand: &CandidateView,
    waypoint_idx: &mut usize,
    belief_pose: Pose,
) -> Option<StepMove> {
    let goal_dist = (cand.pose.x_m - belief_pose.x_m).hypot(cand.pose.y_m - belief_pose.y_m);
    if goal_dist <= 0.10 {
        let yaw_err = bearing_deg(cand.pose.heading_deg, belief_pose.heading_deg);
        if yaw_err.abs() < 8.0 {
            return None;
        }
        return Some(StepMove::Pivot {
            angle_deg: yaw_err.clamp(-MAX_PIVOT_DEG, MAX_PIVOT_DEG),
        });
    }

    // Advance monotonically along `cand.path` (never backtracking to passed waypoints).
    while *waypoint_idx + 1 < cand.path.len() {
        let (wx, wy) = cand.path[*waypoint_idx];
        if (wx - belief_pose.x_m).hypot(wy - belief_pose.y_m) < 0.14 {
            *waypoint_idx += 1;
        } else {
            break;
        }
    }
    let wp = cand
        .path
        .get(*waypoint_idx)
        .copied()
        .unwrap_or((cand.pose.x_m, cand.pose.y_m));
    let dx = wp.0 - belief_pose.x_m;
    let dy = wp.1 - belief_pose.y_m;
    let dist = dx.hypot(dy);
    let target_heading = dx.atan2(dy).to_degrees();
    let yaw_err = bearing_deg(target_heading, belief_pose.heading_deg);

    if yaw_err.abs() >= 14.0 {
        Some(StepMove::Pivot {
            angle_deg: yaw_err.clamp(-MAX_PIVOT_DEG, MAX_PIVOT_DEG),
        })
    } else {
        Some(StepMove::Forward {
            distance_m: dist.clamp(MIN_FORWARD_M, MAX_FORWARD_M),
        })
    }
}

fn pick_next_goal(
    grid: &OccupancyGrid,
    belief_pose: Pose,
    mount: &Mount,
    blocked_targets: &[(f64, f64)],
) -> Option<CandidateView> {
    recommend_views(grid, belief_pose, mount, ExplorePolicy::Geometry)
        .into_iter()
        .find(|v| {
            !blocked_targets
                .iter()
                .any(|&(bx, by)| (v.pose.x_m - bx).hypot(v.pose.y_m - by) < 0.35)
        })
}

fn integrate_odometry(prior: Pose, dl_cm: f64, dr_cm: f64) -> Pose {
    let dl_m = dl_cm / 100.0;
    let dr_m = dr_cm / 100.0;
    let ds = 0.5 * (dl_m + dr_m);
    let dtheta_rad = (dl_m - dr_m) / STEP_TRACK_WIDTH_M;
    let mid_rad = prior.heading_deg.to_radians() + 0.5 * dtheta_rad;
    let heading = (prior.heading_deg + dtheta_rad.to_degrees() + 180.0).rem_euclid(360.0) - 180.0;
    Pose {
        x_m: prior.x_m + ds * mid_rad.sin(),
        y_m: prior.y_m + ds * mid_rad.cos(),
        heading_deg: heading,
    }
}

#[derive(Serialize)]
struct StepRow {
    step: usize,
    command: String,
    stop_reason: StepStop,
    odom_err_mm: f64,
    odom_err_deg: f64,
    aligned_err_mm: f64,
    aligned_err_deg: f64,
    align_accepted: bool,
    align_inliers: f64,
    true_floor_pct: f64,
    false_free: usize,
    wall_contacts: u64,
}

#[derive(Serialize)]
struct StepSummary {
    layout: &'static str,
    scenario: &'static str,
    align_enabled: bool,
    steps_run: usize,
    nominal_completions: usize,
    vetoed_steps: usize,
    wall_contacts: u64,
    true_floor_pct: f64,
    wall_recall_pct: f64,
    false_free_obstacles: usize,
    final_pose_err_mm: f64,
    final_pose_err_deg: f64,
    steps: Vec<StepRow>,
}

pub fn run(args: &[String]) -> Result<(), String> {
    let opts = parse(args)?;
    let room = DynamicRoom::from_layout(opts.layout);
    let physical_mount = Mount::mouse();
    let estimated_mount = opts.scenario.estimated_mount();
    let pert = opts.scenario.perturbation(opts.seed);
    let mut rng = LocalRng::new(opts.seed);

    let start_pose = opts.layout.default_start_pose();
    let mut true_pose = start_pose;
    let mut belief_pose = start_pose;
    let mut belief_grid = OccupancyGrid::centered(2.2, DEFAULT_CELL_M);

    // Initial stationary scan establishes the reference map before any wheel motion.
    let init_scan = simulate_noisy_scan(&room, true_pose, &physical_mount, pert, &mut rng);
    for _ in 0..3 {
        belief_grid.integrate_scan(belief_pose, &estimated_mount, &init_scan);
    }

    let mut true_odl_cm = 0.0_f64;
    let mut true_odr_cm = 0.0_f64;
    let mut actual_wheels = (0.0_f64, 0.0_f64);
    let mut total_contacts = 0_u64;
    let mut clock_ms = 0_u64;
    let mut blocked_targets: Vec<(f64, f64)> = Vec::new();
    let mut active_goal: Option<CandidateView> = None;
    let mut waypoint_idx = 0usize;
    let mut rows = Vec::new();
    let mut nominal_completions = 0usize;
    let mut vetoed_steps = 0usize;

    let planned_count = if opts.moves.is_empty() {
        opts.steps
    } else {
        opts.moves.len()
    };

    for step_idx in 0..planned_count {
        let mv = if !opts.moves.is_empty() {
            opts.moves[step_idx]
        } else {
            let mut next_mv = None;
            for _ in 0..4 {
                if active_goal.is_none() {
                    active_goal = pick_next_goal(
                        &belief_grid,
                        belief_pose,
                        &estimated_mount,
                        &blocked_targets,
                    );
                    waypoint_idx = 0;
                }
                let Some(goal) = active_goal.as_ref() else {
                    break;
                };
                if let Some(step_mv) = next_step_for_goal(goal, &mut waypoint_idx, belief_pose) {
                    next_mv = Some(step_mv);
                    break;
                }
                // Reached active goal: clear it and select the next frontier viewpoint.
                active_goal = None;
                waypoint_idx = 0;
            }
            let Some(step_mv) = next_mv else {
                break;
            };
            step_mv
        };

        let start_q_odl = true_odl_cm.trunc();
        let start_q_odr = true_odr_cm.trunc();
        let mut sup = StepSupervisor::new(step_idx as u64 + 1, clock_ms, mv);
        let mut cmd_wheels = (0.0_f64, 0.0_f64);
        let mut cmd_expires_ms = 0_u64;
        let mut stop_reason = StepStop::DurationLimit;
        let mut imu_tick = 0_i16;

        // Execute one bounded supervised session at 50 Hz (20 ms ticks).
        for tick in 0..400_u64 {
            clock_ms += 20;
            // 10 Hz LiDAR clearance feed (every 5 ticks = 100 ms).
            if tick % 5 == 0 {
                let scan = simulate_noisy_scan(&room, true_pose, &physical_mount, pert, &mut rng);
                let clearance = lidar_clearance_from_scan(&estimated_mount, &scan);
                if let Some(StepDecision::Stop { reason }) =
                    sup.step(clock_ms, StepInput::Lidar(clearance))
                {
                    stop_reason = reason;
                    break;
                }
            }

            // 20 Hz quantized ESP32 feedback (every 2 ticks = 40 ms, matching module 0 cadence).
            if tick % 2 == 0 {
                imu_tick = imu_tick.wrapping_add(1);
                let omega_deg_s =
                    ((actual_wheels.0 - actual_wheels.1) / STEP_TRACK_WIDTH_M).to_degrees();
                // Match real ICM-20948 sign & scale: negative gz = clockwise right (-16.384 LSB/(deg/s)).
                let gz = (-omega_deg_s * 16.384).clamp(-8000.0, 8000.0).round() as i16;
                let fb = Feedback {
                    speeds_mps: [actual_wheels.0, actual_wheels.1],
                    odometers_cm: [true_odl_cm.trunc(), true_odr_cm.trunc()],
                    centivolts: 1215,
                    axes: [imu_tick, 2, 8710, -5, 4, gz, -500, -200, 1200],
                };
                if let Some(StepDecision::Stop { reason }) =
                    sup.step(clock_ms, StepInput::Feedback(fb))
                {
                    stop_reason = reason;
                    break;
                }
            }

            // Supervisor tick & simulated operator prompt reply (5 ms RTT).
            match sup.step(clock_ms, StepInput::Tick) {
                Some(StepDecision::Prompt { prompt }) => {
                    let reply = match prompt {
                        Prompt::Arm { ticket } => Request::Arm { ticket },
                        Prompt::Hold { ticket } => Request::Hold { ticket },
                    };
                    match sup.step(clock_ms + 5, StepInput::Request(reply)) {
                        Some(StepDecision::Drive {
                            left_mps,
                            right_mps,
                            expires_ms,
                            ..
                        }) => {
                            cmd_wheels = (left_mps, right_mps);
                            cmd_expires_ms = expires_ms;
                        }
                        Some(StepDecision::Stop { reason }) => {
                            stop_reason = reason;
                            break;
                        }
                        _ => {}
                    }
                }
                Some(StepDecision::Stop { reason }) => {
                    stop_reason = reason;
                    break;
                }
                _ => {}
            }

            if clock_ms >= cmd_expires_ms {
                cmd_wheels = (0.0, 0.0);
            }

            // Advance simulated physical rover with wheel asymmetry, lag, and slip.
            let target_l = cmd_wheels.0 * pert.left_wheel_scale;
            let target_r = cmd_wheels.1 * pert.right_wheel_scale;
            let (mut al, mut ar) = if pert.motor_lag_s > 1e-6 {
                let alpha = (FIXED_STEP_S / (pert.motor_lag_s + FIXED_STEP_S)).clamp(0.0, 1.0);
                (
                    actual_wheels.0 + alpha * (target_l - actual_wheels.0),
                    actual_wheels.1 + alpha * (target_r - actual_wheels.1),
                )
            } else {
                (target_l, target_r)
            };
            actual_wheels = (al, ar);
            if pert.wheel_slip_std_mps > 0.0 && (al.abs() > 1e-4 || ar.abs() > 1e-4) {
                al += rng.next_normal() * pert.wheel_slip_std_mps;
                ar += rng.next_normal() * pert.wheel_slip_std_mps;
            }
            if al.abs() > 1e-4 || ar.abs() > 1e-4 {
                let (next_pose, contact) = room.step_drive_checked(true_pose, al, ar, FIXED_STEP_S);
                if contact {
                    total_contacts += 1;
                }
                true_pose = next_pose;
                true_odl_cm += al * FIXED_STEP_S * 100.0;
                true_odr_cm += ar * FIXED_STEP_S * 100.0;
            }
        }

        // Settle deceleration after explicit zero stop (200 ms).
        for _ in 0..10 {
            clock_ms += 20;
            if pert.motor_lag_s > 1e-6 {
                let alpha = (FIXED_STEP_S / (pert.motor_lag_s + FIXED_STEP_S)).clamp(0.0, 1.0);
                actual_wheels.0 *= 1.0 - alpha;
                actual_wheels.1 *= 1.0 - alpha;
            } else {
                actual_wheels = (0.0, 0.0);
            }
            if actual_wheels.0.abs() > 1e-3 || actual_wheels.1.abs() > 1e-3 {
                let (next_pose, contact) = room.step_drive_checked(
                    true_pose,
                    actual_wheels.0,
                    actual_wheels.1,
                    FIXED_STEP_S,
                );
                if contact {
                    total_contacts += 1;
                }
                true_pose = next_pose;
                true_odl_cm += actual_wheels.0 * FIXED_STEP_S * 100.0;
                true_odr_cm += actual_wheels.1 * FIXED_STEP_S * 100.0;
            }
        }
        actual_wheels = (0.0, 0.0);

        if stop_reason.is_nominal_completion() {
            nominal_completions += 1;
        } else if matches!(stop_reason, StepStop::ObstacleVeto | StepStop::StaleLidar) {
            vetoed_steps += 1;
            if let Some(goal) = active_goal.take() {
                blocked_targets.push((goal.pose.x_m, goal.pose.y_m));
            }
        }

        // Robot belief update: predict via quantized 1 cm odometry, then refine via 2D scan matching.
        let dl_cm = true_odl_cm.trunc() - start_q_odl;
        let dr_cm = true_odr_cm.trunc() - start_q_odr;
        let odom_prior = integrate_odometry(belief_pose, dl_cm, dr_cm);
        let odom_err_mm =
            (odom_prior.x_m - true_pose.x_m).hypot(odom_prior.y_m - true_pose.y_m) * 1000.0;
        let odom_err_deg = bearing_deg(odom_prior.heading_deg, true_pose.heading_deg).abs();

        let settle_scan = simulate_noisy_scan(&room, true_pose, &physical_mount, pert, &mut rng);
        let (align_accepted, align_inliers) = if opts.align {
            let m = match_scan_to_grid(
                &belief_grid,
                &estimated_mount,
                &settle_scan,
                odom_prior,
                SearchWindow::local_step(),
            );
            belief_pose = m.pose;
            (m.accepted, m.inlier_ratio)
        } else {
            belief_pose = odom_prior;
            (false, 0.0)
        };

        // Fuse settle scan using ONLY `belief_pose` (never ground truth).
        for _ in 0..2 {
            belief_grid.integrate_scan(belief_pose, &estimated_mount, &settle_scan);
        }

        let aligned_err_mm =
            (belief_pose.x_m - true_pose.x_m).hypot(belief_pose.y_m - true_pose.y_m) * 1000.0;
        let aligned_err_deg = bearing_deg(belief_pose.heading_deg, true_pose.heading_deg).abs();
        let score = score_against_room(&room, &belief_grid);

        rows.push(StepRow {
            step: step_idx + 1,
            command: mv.label(),
            stop_reason,
            odom_err_mm,
            odom_err_deg,
            aligned_err_mm,
            aligned_err_deg,
            align_accepted,
            align_inliers,
            true_floor_pct: score.free_coverage_ratio * 100.0,
            false_free: score.false_free_obstacles,
            wall_contacts: total_contacts,
        });
    }

    let final_score = score_against_room(&room, &belief_grid);
    let final_pose_err_mm =
        (belief_pose.x_m - true_pose.x_m).hypot(belief_pose.y_m - true_pose.y_m) * 1000.0;
    let final_pose_err_deg = bearing_deg(belief_pose.heading_deg, true_pose.heading_deg).abs();
    let summary = StepSummary {
        layout: opts.layout.slug(),
        scenario: opts.scenario.slug(),
        align_enabled: opts.align,
        steps_run: rows.len(),
        nominal_completions,
        vetoed_steps,
        wall_contacts: total_contacts,
        true_floor_pct: final_score.free_coverage_ratio * 100.0,
        wall_recall_pct: final_score.wall_recall_ratio * 100.0,
        false_free_obstacles: final_score.false_free_obstacles,
        final_pose_err_mm,
        final_pose_err_deg,
        steps: rows,
    };

    if opts.json {
        println!(
            "{}",
            serde_json::to_string_pretty(&summary).map_err(|e| e.to_string())?
        );
        return Ok(());
    }

    println!(
        "Supervised Single-Step Navigation [{} · {} · scan-align {}]",
        opts.layout.label(),
        opts.scenario.label(),
        if opts.align { "ON" } else { "OFF (odom only)" }
    );
    println!(
        "{:<4}{:<16}{:<15}{:<17}{:<17}{:<9}{:<8}FF",
        "#", "Move", "Outcome", "Odom err", "Aligned err", "Inliers", "Floor%"
    );
    for r in &summary.steps {
        println!(
            "{:<4}{:<16}{:<15}{:<17}{:<17}{:<9}{:<8}{}",
            r.step,
            r.command,
            format!("{:?}", r.stop_reason),
            format!("{:5.1} mm / {:4.1}°", r.odom_err_mm, r.odom_err_deg),
            format!("{:5.1} mm / {:4.1}°", r.aligned_err_mm, r.aligned_err_deg),
            if opts.align {
                format!("{:.0}%", r.align_inliers * 100.0)
            } else {
                "-".to_owned()
            },
            format!("{:5.1}%", r.true_floor_pct),
            r.false_free,
        );
    }
    println!(
        "Summary: {:.1}% true floor · {:.1}% wall recall · {} false-free · {} contacts · {}/{} nominal steps ({} vetoed) · final pose err {:.1} mm / {:.2}°",
        summary.true_floor_pct,
        summary.wall_recall_pct,
        summary.false_free_obstacles,
        summary.wall_contacts,
        summary.nominal_completions,
        summary.steps_run,
        summary.vetoed_steps,
        summary.final_pose_err_mm,
        summary.final_pose_err_deg,
    );
    Ok(())
}
