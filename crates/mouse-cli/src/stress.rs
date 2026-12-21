use mouse_sim::{
    frontier::ExplorePolicy,
    patrol::RoomLayout,
    runtime::{FIXED_STEP_S, NavControllerKind},
    stress::{
        StressScenario, StressTrialConfig, StressTrialResult, aggregate_results, run_stress_trial,
    },
};
use serde::Serialize;

struct Options {
    scenarios: Vec<StressScenario>,
    layouts: Vec<RoomLayout>,
    controllers: Vec<NavControllerKind>,
    policy: ExplorePolicy,
    seeds: usize,
    max_ticks: u64,
    detail: bool,
    json: bool,
}

fn parse(args: &[String]) -> Result<Options, String> {
    let mut opts = Options {
        scenarios: StressScenario::ALL.to_vec(),
        layouts: RoomLayout::ALL.to_vec(),
        controllers: vec![NavControllerKind::Scripted, NavControllerKind::Learned],
        policy: ExplorePolicy::Geometry,
        seeds: 3,
        max_ticks: StressTrialConfig::DEFAULT_MAX_TICKS,
        detail: false,
        json: false,
    };
    let mut seen_scenario = false;
    let mut seen_layout = false;
    let mut seen_controller = false;
    let mut seen_policy = false;
    let mut seen_seeds = false;
    let mut seen_time = false;

    let mut iter = args.iter().map(String::as_str);
    while let Some(flag) = iter.next() {
        let mut val = || {
            iter.next()
                .filter(|v| !v.is_empty())
                .ok_or_else(|| format!("{flag} requires a value"))
        };
        match flag {
            "--scenario" if !seen_scenario => {
                seen_scenario = true;
                let spec = val()?;
                opts.scenarios = if spec == "all" {
                    StressScenario::ALL.to_vec()
                } else if let Some(s) = StressScenario::parse(spec) {
                    vec![s]
                } else {
                    return Err(format!(
                        "unknown --scenario {spec} (expected nominal, sensor-noise, latency-100ms, latency-200ms, drive-bias, miscalibrated, sim-to-real, or all)"
                    ));
                };
            }
            "--scenario" => return Err("duplicate option --scenario".into()),
            "--layout" if !seen_layout => {
                seen_layout = true;
                let spec = val()?;
                opts.layouts = if spec == "all" {
                    RoomLayout::ALL.to_vec()
                } else if let Some(l) = RoomLayout::parse(spec) {
                    vec![l]
                } else {
                    return Err(format!(
                        "unknown --layout {spec} (expected two-boxes, two-rooms, l-corridor, slalom, crossroads, or all)"
                    ));
                };
            }
            "--layout" => return Err("duplicate option --layout".into()),
            "--controller" if !seen_controller => {
                seen_controller = true;
                opts.controllers = match val()? {
                    "scripted" => vec![NavControllerKind::Scripted],
                    "learned" => vec![NavControllerKind::Learned],
                    "both" => vec![NavControllerKind::Scripted, NavControllerKind::Learned],
                    other => {
                        return Err(format!(
                            "unknown --controller {other} (expected scripted, learned, or both)"
                        ));
                    }
                };
            }
            "--controller" => return Err("duplicate option --controller".into()),
            "--policy" if !seen_policy => {
                seen_policy = true;
                opts.policy = match val()? {
                    "geometry" => ExplorePolicy::Geometry,
                    "nearest" => ExplorePolicy::Nearest,
                    other => {
                        return Err(format!(
                            "unknown --policy {other} (expected geometry or nearest)"
                        ));
                    }
                };
            }
            "--policy" => return Err("duplicate option --policy".into()),
            "--seeds" if !seen_seeds => {
                seen_seeds = true;
                opts.seeds = val()?
                    .parse::<usize>()
                    .ok()
                    .filter(|&n| (1..=50).contains(&n))
                    .ok_or("--seeds requires an integer in 1..=50")?;
            }
            "--seeds" => return Err("duplicate option --seeds".into()),
            "--time-s" if !seen_time => {
                seen_time = true;
                let secs = val()?
                    .parse::<f64>()
                    .ok()
                    .filter(|v| v.is_finite() && (2.0..=300.0).contains(v))
                    .ok_or("--time-s requires a number in 2..=300")?;
                opts.max_ticks = (secs / FIXED_STEP_S).round().max(1.0) as u64;
            }
            "--time-s" => return Err("duplicate option --time-s".into()),
            "--detail" => opts.detail = true,
            "--json" => opts.json = true,
            other => return Err(format!("unknown option {other}")),
        }
    }
    Ok(opts)
}

#[derive(Serialize)]
struct JsonTrial {
    scenario: &'static str,
    layout: &'static str,
    controller: &'static str,
    seed: u64,
    true_floor_pct: f64,
    wall_recall_pct: f64,
    false_free_obstacles: usize,
    wall_contacts: u64,
    reflex_veto_s: f64,
    completed_goals: usize,
    blocked_goals: usize,
    stalled_goals: usize,
    timed_out_goals: usize,
    sim_time_s: f64,
    actual_travel_m: f64,
    actual_turn_deg: f64,
    finished_cleanly: bool,
}

impl From<&StressTrialResult> for JsonTrial {
    fn from(r: &StressTrialResult) -> Self {
        Self {
            scenario: r.scenario.slug(),
            layout: r.layout.slug(),
            controller: r.controller.slug(),
            seed: r.seed,
            true_floor_pct: r.true_floor_pct,
            wall_recall_pct: r.wall_recall_pct,
            false_free_obstacles: r.false_free_obstacles,
            wall_contacts: r.wall_contacts,
            reflex_veto_s: r.reflex_veto_ticks as f64 * FIXED_STEP_S,
            completed_goals: r.completed_goals,
            blocked_goals: r.blocked_goals,
            stalled_goals: r.stalled_goals,
            timed_out_goals: r.timed_out_goals,
            sim_time_s: r.sim_time_s,
            actual_travel_m: r.actual_travel_m,
            actual_turn_deg: r.actual_turn_deg,
            finished_cleanly: r.finished_cleanly,
        }
    }
}

pub fn run(args: &[String]) -> Result<(), String> {
    let opts = parse(args)?;
    let mut all_results = Vec::new();

    for &scenario in &opts.scenarios {
        let seed_count = if scenario.is_stochastic() {
            opts.seeds
        } else {
            1
        };
        for &layout in &opts.layouts {
            for &controller in &opts.controllers {
                for seed in 1..=(seed_count as u64) {
                    let res = run_stress_trial(&StressTrialConfig {
                        scenario,
                        layout,
                        controller,
                        policy: opts.policy,
                        seed,
                        max_ticks: opts.max_ticks,
                    });
                    all_results.push(res);
                }
            }
        }
    }

    if opts.json {
        let rows: Vec<JsonTrial> = all_results.iter().map(JsonTrial::from).collect();
        let text = serde_json::to_string_pretty(&rows).map_err(|e| e.to_string())?;
        println!("{text}");
        return Ok(());
    }

    let max_s = opts.max_ticks as f64 * FIXED_STEP_S;
    println!(
        "Sim-to-Real Robustness Stress Suite — {} layouts · policy {:?} · up to {:.0} s/trial ({} seeds on stochastic scenarios)",
        opts.layouts.len(),
        opts.policy,
        max_s,
        opts.seeds
    );
    println!(
        "\n{:<22}{:<14}{:<7}{:<10}{:<9}{:<10}{:<11}{:<12}{:<8}Clean",
        "Scenario",
        "Controller",
        "Runs",
        "Floor%",
        "MinFlr%",
        "Contacts",
        "FalseFree",
        "Arr/Fail",
        "Veto s"
    );

    for &scenario in &opts.scenarios {
        for &controller in &opts.controllers {
            let slice: Vec<StressTrialResult> = all_results
                .iter()
                .copied()
                .filter(|r| r.scenario == scenario && r.controller == controller)
                .collect();
            let agg = aggregate_results(&slice);
            println!(
                "{:<22}{:<14}{:<7}{:<10}{:<9}{:<10}{:<11}{:<12}{:<8}{}/{}",
                scenario.label(),
                controller.label(),
                agg.trials,
                format!("{:5.1}%", agg.mean_floor_pct),
                format!("{:5.1}%", agg.min_floor_pct),
                format!("{} (max {})", agg.total_contacts, agg.max_contacts),
                agg.total_false_free,
                format!("{}/{}", agg.total_arrived, agg.total_failed),
                format!("{:.2}s", agg.mean_veto_s),
                agg.finished_cleanly,
                agg.trials,
            );
        }
    }

    if opts.detail {
        println!(
            "\nPer-layout breakdown:\n{:<16}{:<12}{:<14}{:<6}{:<9}{:<10}{:<6}{:<10}Veto s",
            "Scenario", "Layout", "Controller", "Seed", "Floor%", "Contacts", "FF", "Arr/Fail"
        );
        for r in &all_results {
            let failed = r.blocked_goals + r.stalled_goals + r.timed_out_goals;
            println!(
                "{:<16}{:<12}{:<14}{:<6}{:<9}{:<10}{:<6}{:<10}{:.2}s",
                r.scenario.slug(),
                r.layout.slug(),
                r.controller.label(),
                r.seed,
                format!("{:5.1}%", r.true_floor_pct),
                r.wall_contacts,
                r.false_free_obstacles,
                format!("{}/{}", r.completed_goals, failed),
                r.reflex_veto_ticks as f64 * FIXED_STEP_S,
            );
        }
    }

    Ok(())
}
