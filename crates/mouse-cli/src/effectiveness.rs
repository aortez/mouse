//! Offline replay and simulation benchmark for #19 continuous motion effectiveness monitoring.

use std::fs;
use std::path::{Path, PathBuf};

use mouse_sim::{
    drivetrain::{Contact, DriveModel, DriveState, TurnGrip},
    effectiveness::{Fix, Side, State},
    tracking::METERS_PER_TICK,
};
use moused::effectiveness::{
    DEFAULT_EFFECTIVE_TRACK_M, DEFAULT_PERSIST_MS, EffectivenessAction, EffectivenessFaultKind,
    EffectivenessPolicy, EffectivenessSample, EffectivenessTracker, TraceReplayReport,
    parse_slam_poses_jsonl, replay_trace_json_with_persist,
};
use serde::Serialize;
use serde_json::Value;

const HELP: &str = "Usage: mouse gym effectiveness [--sim] [--replay PATH ...] [--slam FILE.jsonl]
                               [--policy observe|protect] [--track-m M] [--persist-ms MS] [--json]

Options:
  --sim                 Run deterministic fault-injection & healthy-control simulation suite
  --replay PATH         Replay a recorded capture directory or last_trace.json (repeatable)
  --slam FILE.jsonl     Optional slam_poses.jsonl override for a single --replay file
  --policy MODE         Effectiveness policy: protect (default) or observe
  --track-m M           Effective rolling track width in metres (default: 0.28)
  --persist-ms MS       Required persistence after 500 ms window (default: 250)
  --json                Emit machine-readable JSON summary";

#[derive(Clone, Copy, PartialEq, Eq)]
enum SimCase {
    FrozenLeftEncoder,
    StalledLeftSide,
    BothSidesBlocked,
    WheelSpin,
    Understeer,
    UnintendedRotation,
    OscillatingYaw,
    OscillatorySteering,
    HighMotorEffort,
    StalePosition,
    StartAndBrake,
    StationaryInsideWheel,
    SlowInsideWheelArc,
    PlannedPivot,
    PlannedReversal,
    SurfaceCrossing,
    SelfCrossingFigureEight,
}

#[derive(Clone, Debug, Serialize)]
pub struct SimCaseResult {
    pub name: String,
    pub category: &'static str,
    pub maneuver: &'static str,
    pub surface: &'static str,
    pub expected_fault: Option<EffectivenessFaultKind>,
    pub expected_side: Option<Side>,
    pub expect_unknown: bool,
    pub observed_faults: Vec<EffectivenessFaultKind>,
    pub observed_side: Option<Side>,
    pub protective_stop_triggered: bool,
    pub detection_latency_ms: Option<u64>,
    pub unintended_displacement_cm: Option<f64>,
    pub unknown_reports: usize,
    pub possible_causes: Vec<String>,
    pub passed: bool,
}

#[derive(Clone, Debug, Serialize)]
pub struct SimSuiteSummary {
    pub policy: EffectivenessPolicy,
    pub track_m: f64,
    pub persist_ms: u64,
    pub cases_total: usize,
    pub faults_expected: usize,
    pub faults_detected: usize,
    pub missed_events: usize,
    pub false_alarms: usize,
    pub all_passed: bool,
    pub cases: Vec<SimCaseResult>,
}

#[derive(Clone, Debug, Serialize)]
pub struct ReplayEntry {
    pub label: String,
    pub path: String,
    pub slam_fixes_loaded: usize,
    pub report: TraceReplayReport,
}

#[derive(Clone, Debug, Serialize)]
struct CombinedOutput {
    #[serde(skip_serializing_if = "Option::is_none")]
    sim: Option<SimSuiteSummary>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    replays: Vec<ReplayEntry>,
}

pub fn run(args: &[String]) -> Result<(), String> {
    let mut run_sim = false;
    let mut replay_paths: Vec<PathBuf> = Vec::new();
    let mut slam_override: Option<PathBuf> = None;
    let mut policy = EffectivenessPolicy::default();
    let mut track_m = DEFAULT_EFFECTIVE_TRACK_M;
    let mut persist_ms = DEFAULT_PERSIST_MS;
    let mut as_json = false;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-h" | "--help" => {
                println!("{HELP}");
                return Ok(());
            }
            "--sim" => run_sim = true,
            "--replay" => {
                i += 1;
                let raw = args
                    .get(i)
                    .filter(|s| !s.is_empty())
                    .ok_or("--replay requires a file or directory path")?;
                replay_paths.push(PathBuf::from(raw));
            }
            "--slam" => {
                i += 1;
                let raw = args
                    .get(i)
                    .filter(|s| !s.is_empty())
                    .ok_or("--slam requires a path to slam_poses.jsonl")?;
                slam_override = Some(PathBuf::from(raw));
            }
            "--policy" => {
                i += 1;
                let raw = args.get(i).ok_or("--policy requires observe or protect")?;
                policy = EffectivenessPolicy::parse(raw)
                    .ok_or("--policy requires one of: observe, protect")?;
            }
            "--track-m" => {
                i += 1;
                let raw = args.get(i).ok_or("--track-m requires a number")?;
                track_m = raw
                    .parse::<f64>()
                    .ok()
                    .filter(|v| (0.10..=0.80).contains(v))
                    .ok_or("--track-m must be in [0.10, 0.80]")?;
            }
            "--persist-ms" => {
                i += 1;
                let raw = args.get(i).ok_or("--persist-ms requires an integer")?;
                persist_ms = raw
                    .parse::<u64>()
                    .map_err(|_| "--persist-ms requires a non-negative integer")?;
            }
            "--json" => as_json = true,
            other if !other.starts_with('-') => replay_paths.push(PathBuf::from(other)),
            other => return Err(format!("unknown effectiveness option: {other}")),
        }
        i += 1;
    }

    if !run_sim && replay_paths.is_empty() {
        run_sim = true;
    }

    let sim = run_sim.then(|| run_sim_suite(policy, track_m, persist_ms));
    let mut replays = Vec::with_capacity(replay_paths.len());
    for path in &replay_paths {
        let slam = if replay_paths.len() == 1 {
            slam_override.as_deref()
        } else {
            None
        };
        replays.push(replay_capture_path(
            path, slam, track_m, persist_ms, policy,
        )?);
    }

    if as_json {
        let payload = CombinedOutput {
            sim: sim.clone(),
            replays: replays.clone(),
        };
        println!(
            "{}",
            serde_json::to_string_pretty(&payload).map_err(|e| e.to_string())?
        );
    } else {
        if let Some(ref s) = sim {
            print_sim_table(s);
        }
        if !replays.is_empty() {
            if sim.is_some() {
                println!();
            }
            print_replay_table(&replays);
        }
    }

    if let Some(ref s) = sim
        && !s.all_passed
    {
        return Err(format!(
            "effectiveness simulation failed: missed={} false_alarms={}",
            s.missed_events, s.false_alarms
        ));
    }
    Ok(())
}

struct SimCaseSpec {
    case: SimCase,
    name: &'static str,
    category: &'static str,
    maneuver: &'static str,
    surface: &'static str,
    expected_fault: Option<EffectivenessFaultKind>,
    expected_side: Option<Side>,
    expect_unknown: bool,
}

pub fn run_sim_suite(
    policy: EffectivenessPolicy,
    track_m: f64,
    persist_ms: u64,
) -> SimSuiteSummary {
    use SimCase::*;
    let mk =
        |case, name, category, maneuver, surface, expected_fault, expected_side, expect_unknown| {
            SimCaseSpec {
                case,
                name,
                category,
                maneuver,
                surface,
                expected_fault,
                expected_side,
                expect_unknown,
            }
        };
    let specs = [
        mk(
            FrozenLeftEncoder,
            "Frozen left encoder",
            "fault",
            "straight",
            "carpet",
            Some(EffectivenessFaultKind::NoEncoderProgress),
            Some(Side::Left),
            false,
        ),
        mk(
            StalledLeftSide,
            "Stalled left side",
            "fault",
            "straight",
            "carpet",
            Some(EffectivenessFaultKind::NoEncoderProgress),
            Some(Side::Left),
            false,
        ),
        mk(
            BothSidesBlocked,
            "Both sides blocked",
            "fault",
            "straight",
            "carpet",
            Some(EffectivenessFaultKind::NoEncoderProgress),
            Some(Side::Both),
            false,
        ),
        mk(
            WheelSpin,
            "Wheel spin (low chassis motion)",
            "fault",
            "straight",
            "low-grip",
            Some(EffectivenessFaultKind::LowTranslation),
            None,
            false,
        ),
        mk(
            Understeer,
            "Understeer (low turn grip)",
            "fault",
            "rolling_arc",
            "low-grip",
            Some(EffectivenessFaultKind::WeakTurn),
            None,
            false,
        ),
        mk(
            UnintendedRotation,
            "Unintended rotation",
            "fault",
            "straight",
            "asymmetric",
            Some(EffectivenessFaultKind::UnexpectedYaw),
            None,
            false,
        ),
        mk(
            OscillatingYaw,
            "Oscillating chassis yaw",
            "fault",
            "straight",
            "carpet",
            Some(EffectivenessFaultKind::OscillatingYaw),
            None,
            false,
        ),
        mk(
            OscillatorySteering,
            "Oscillatory steering commands",
            "fault",
            "rolling_arc",
            "carpet",
            Some(EffectivenessFaultKind::OscillatorySteering),
            None,
            false,
        ),
        mk(
            HighMotorEffort,
            "Sustained high motor effort",
            "fault",
            "straight",
            "rug-lip",
            Some(EffectivenessFaultKind::HighEffort),
            Some(Side::Right),
            false,
        ),
        mk(
            StalePosition,
            "Stale / missing position fix",
            "degraded_sensor",
            "straight",
            "carpet",
            None,
            None,
            true,
        ),
        mk(
            StartAndBrake,
            "Healthy start and brake",
            "control",
            "start_brake",
            "carpet",
            None,
            None,
            false,
        ),
        mk(
            StationaryInsideWheel,
            "Stationary inside wheel",
            "control",
            "one_wheel_arc",
            "carpet",
            None,
            None,
            false,
        ),
        mk(
            SlowInsideWheelArc,
            "Slow inside wheel arc",
            "control",
            "rolling_arc",
            "carpet",
            None,
            None,
            false,
        ),
        mk(
            PlannedPivot,
            "Planned in-place pivot",
            "control",
            "pivot",
            "carpet",
            None,
            None,
            false,
        ),
        mk(
            PlannedReversal,
            "Planned reversal",
            "control",
            "reversal",
            "hard-floor",
            None,
            None,
            false,
        ),
        mk(
            SurfaceCrossing,
            "Staggered surface crossing",
            "control",
            "surface_crossing",
            "carpet-to-hard",
            None,
            None,
            false,
        ),
        mk(
            SelfCrossingFigureEight,
            "Self-crossing figure-eight",
            "control",
            "figure_eight",
            "carpet",
            None,
            None,
            false,
        ),
    ];

    let mut cases = Vec::with_capacity(specs.len());
    let mut faults_expected = 0usize;
    let mut faults_detected = 0usize;
    let mut missed_events = 0usize;
    let mut false_alarms = 0usize;

    for spec in specs {
        let res = run_sim_case(&spec, policy, track_m, persist_ms);
        if spec.expected_fault.is_some() {
            faults_expected += 1;
            if res.passed {
                faults_detected += 1;
            } else {
                missed_events += 1;
            }
        } else if !res.observed_faults.is_empty() {
            false_alarms += 1;
        }
        cases.push(res);
    }

    let all_passed = cases.iter().all(|c| c.passed);
    SimSuiteSummary {
        policy,
        track_m,
        persist_ms,
        cases_total: cases.len(),
        faults_expected,
        faults_detected,
        missed_events,
        false_alarms,
        all_passed,
        cases,
    }
}

fn run_sim_case(
    spec: &SimCaseSpec,
    policy: EffectivenessPolicy,
    track_m: f64,
    persist_ms: u64,
) -> SimCaseResult {
    let SimCaseSpec {
        case,
        name,
        category,
        maneuver,
        surface,
        expected_fault,
        expected_side,
        expect_unknown,
    } = *spec;
    use SimCase::*;
    let model = DriveModel {
        effective_track_m: track_m,
        ..DriveModel::IDEAL
    };
    let mut tracker = EffectivenessTracker::with_params(policy, track_m, persist_ms);
    tracker.begin_maneuver(Some(1), maneuver);

    let mut body = DriveState::default();
    let mut frozen_left_ticks = 0_i64;
    let mut fix: Option<Fix> = None;
    let inject_ms: u64 = 1_000;
    let end_ms: u64 = if case == SelfCrossingFigureEight {
        6_000
    } else {
        2_800
    };
    let mut onset_pose = body.pose;
    let mut first_detection_ms: Option<u64> = None;
    let mut first_displacement_cm: Option<f64> = None;
    let mut protective_stop_triggered = false;
    let mut saw_unknown_after_inject = false;

    for ms in (0..=end_ms).step_by(50) {
        let active = ms > inject_ms;
        let command = match case {
            Understeer => [0.025, 0.215],
            PlannedPivot => [-0.10, 0.10],
            StationaryInsideWheel => [0.0, 0.12],
            SlowInsideWheelArc => [0.025, 0.16],
            PlannedReversal if active => [-0.12, -0.12],
            StartAndBrake if ms < 200 => [0.07, 0.07],
            StartAndBrake if active => [0.0, 0.0],
            OscillatorySteering if active => {
                if ((ms - inject_ms) / 150).is_multiple_of(2) {
                    [0.18, 0.07]
                } else {
                    [0.07, 0.18]
                }
            }
            SelfCrossingFigureEight => {
                // Two smooth opposite-signed rolling lobes where distance to the origin
                // grows and then shrinks as the path crosses itself.
                if ms < 3_000 {
                    [0.16, 0.05]
                } else {
                    [0.05, 0.16]
                }
            }
            _ => [0.12, 0.12],
        };

        let mut shaft = command;
        let mut pwm = command.map(|v| {
            if v == 0.0 {
                0
            } else if v > 0.0 {
                95
            } else {
                -95
            }
        });
        let mut contact = Contact::default();
        let mut extra_yaw_dps = 0.0_f64;

        if active {
            match case {
                StalledLeftSide => {
                    shaft[0] = 0.0;
                    pwm[0] = 240;
                }
                BothSidesBlocked => {
                    shaft = [0.0, 0.0];
                    pwm = [245, 245];
                }
                WheelSpin => contact = Contact::new([0.05, 0.05], 0.0).unwrap(),
                Understeer => contact.turn_grip = TurnGrip::new(0.05).unwrap(),
                UnintendedRotation => extra_yaw_dps = 30.0,
                OscillatingYaw => {
                    extra_yaw_dps = if (ms / 100).is_multiple_of(2) {
                        38.0
                    } else {
                        -38.0
                    };
                }
                HighMotorEffort => pwm[1] = 240,
                SurfaceCrossing => {
                    // One side hits carpet (75% transfer) for 400 ms before the other follows.
                    contact =
                        Contact::new([0.75, if ms <= 1_400 { 1.0 } else { 0.75 }], 0.0).unwrap();
                }
                _ => {}
            }
        }

        let prev_yaw = body.pose.yaw_rad;
        body.advance_on(model, shaft, 0.05, contact);
        body.pose.yaw_rad += extra_yaw_dps.to_radians() * 0.05;
        let mut ticks = body
            .distance_m
            .map(|d| (d / METERS_PER_TICK).round() as i64);
        if case == FrozenLeftEncoder && active {
            ticks[0] = frozen_left_ticks;
        }
        frozen_left_ticks = ticks[0];

        if case != StalePosition || !active {
            fix = Some(Fix {
                at_ms: ms,
                xy_m: [body.pose.forward_m, body.pose.right_m],
            });
        }

        if ms == inject_ms {
            onset_pose = body.pose;
        }

        let upd = tracker.observe(EffectivenessSample {
            at_ms: ms,
            sample_ms: ms + 1_000,
            command_ms: ms,
            command_mps: command,
            ticks: Some(ticks),
            gyro_dps: Some((body.pose.yaw_rad - prev_yaw).to_degrees() / 0.05),
            pwm: Some(pwm),
            fix,
        });
        if active && upd.raw_state == Some(State::Unknown) {
            saw_unknown_after_inject = true;
        }
        if active && upd.emitted_event.is_some() && first_detection_ms.is_none() {
            first_detection_ms = Some(ms);
            let disp_cm = 100.0
                * (body.pose.forward_m - onset_pose.forward_m)
                    .hypot(body.pose.right_m - onset_pose.right_m);
            first_displacement_cm = Some((disp_cm * 100.0).round() / 100.0);
        }
        if upd.trigger_protective_stop {
            protective_stop_triggered = true;
            break;
        }
    }

    let events = tracker.finish_maneuver();
    let observed_faults: Vec<_> = events.iter().map(|e| e.kind).collect();
    let observed_side = events.first().and_then(|e| e.affected_side);
    let possible_causes = events
        .first()
        .map_or_else(Vec::new, |e| e.possible_causes.clone());
    let detection_latency_ms = first_detection_ms.map(|t| t.saturating_sub(inject_ms));

    let passed = match expected_fault {
        Some(want) => {
            let kind_ok = observed_faults.contains(&want);
            let side_ok = expected_side.is_none() || observed_side == expected_side;
            let stop_ok = if policy == EffectivenessPolicy::ProtectValidated {
                protective_stop_triggered == want.is_validated_protective()
            } else {
                !protective_stop_triggered
            };
            let latency_ok = detection_latency_ms.is_some_and(|d| d <= 1_100);
            kind_ok && side_ok && stop_ok && latency_ok
        }
        None if expect_unknown => {
            observed_faults.is_empty() && saw_unknown_after_inject && !protective_stop_triggered
        }
        None => observed_faults.is_empty() && !protective_stop_triggered,
    };

    SimCaseResult {
        name: name.to_owned(),
        category,
        maneuver,
        surface,
        expected_fault,
        expected_side,
        expect_unknown,
        observed_faults,
        observed_side,
        protective_stop_triggered,
        detection_latency_ms,
        unintended_displacement_cm: first_displacement_cm,
        unknown_reports: tracker.unknown_reports(),
        possible_causes,
        passed,
    }
}

pub fn replay_capture_path(
    path: &Path,
    slam_override: Option<&Path>,
    track_m: f64,
    persist_ms: u64,
    policy: EffectivenessPolicy,
) -> Result<ReplayEntry, String> {
    let (trace_path, default_slam, label) = if path.is_dir() {
        let trace = path.join("last_trace.json");
        let slam = path.join("slam_poses.jsonl");
        let label = path
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("capture")
            .to_owned();
        (trace, slam.exists().then_some(slam), label)
    } else {
        let sibling_slam = path
            .parent()
            .map(|p| p.join("slam_poses.jsonl"))
            .filter(|p| p.exists());
        let label = path
            .parent()
            .and_then(|p| p.file_name())
            .and_then(|s| s.to_str())
            .filter(|&_s| path.file_name().and_then(|n| n.to_str()) == Some("last_trace.json"))
            .or_else(|| path.file_stem().and_then(|s| s.to_str()))
            .unwrap_or("trace")
            .to_owned();
        (path.to_path_buf(), sibling_slam, label)
    };

    let raw_bytes =
        fs::read(&trace_path).map_err(|e| format!("cannot read {}: {e}", trace_path.display()))?;
    let trace_val: Value = serde_json::from_slice(&raw_bytes)
        .map_err(|e| format!("invalid trace JSON in {}: {e}", trace_path.display()))?;

    let slam_path = slam_override.map(Path::to_path_buf).or(default_slam);
    let fixes = if let Some(ref sp) = slam_path {
        let content =
            fs::read_to_string(sp).map_err(|e| format!("cannot read {}: {e}", sp.display()))?;
        let parsed = parse_slam_poses_jsonl(&content);
        if parsed.is_empty() {
            None
        } else {
            Some(parsed)
        }
    } else {
        None
    };

    let slam_fixes_loaded = fixes.as_ref().map_or(0, Vec::len);
    let report =
        replay_trace_json_with_persist(&trace_val, fixes.as_deref(), track_m, persist_ms, policy)?;

    Ok(ReplayEntry {
        label,
        path: trace_path.display().to_string(),
        slam_fixes_loaded,
        report,
    })
}

fn print_sim_table(summary: &SimSuiteSummary) {
    println!(
        "Motion Effectiveness Simulation Suite (policy={}, track={:.2}m, persist={}ms)",
        summary.policy.as_str(),
        summary.track_m,
        summary.persist_ms
    );
    println!(
        "{:<34} {:<15} {:<22} {:>7} {:>9} {:<9} Pass",
        "Case", "Surface", "Detected", "Lat(ms)", "Disp(cm)", "Action"
    );
    for c in &summary.cases {
        let det = if let Some(first) = c.observed_faults.first() {
            match c.observed_side {
                Some(s) => format!("{}({})", first.as_str(), s.as_str()),
                None => first.as_str().to_owned(),
            }
        } else if c.expect_unknown && c.unknown_reports > 0 {
            format!("unknown({})", c.unknown_reports)
        } else {
            "none".to_owned()
        };
        let lat = c
            .detection_latency_ms
            .map_or_else(|| "—".to_owned(), |v| format!("{v}"));
        let disp = c
            .unintended_displacement_cm
            .map_or_else(|| "—".to_owned(), |v| format!("{v:.2}"));
        let act = if c.protective_stop_triggered {
            EffectivenessAction::ProtectiveStop.as_str()
        } else if !c.observed_faults.is_empty() {
            EffectivenessAction::Observe.as_str()
        } else {
            "—"
        };
        println!(
            "{:<34} {:<15} {:<22} {:>7} {:>9} {:<9} {}",
            c.name,
            c.surface,
            det,
            lat,
            disp,
            act,
            if c.passed { "PASS" } else { "FAIL" }
        );
    }
    println!(
        "Summary: {}/{} faults detected · missed={} · false_alarms={} · overall={}",
        summary.faults_detected,
        summary.faults_expected,
        summary.missed_events,
        summary.false_alarms,
        if summary.all_passed { "PASS" } else { "FAIL" }
    );
}

fn print_replay_table(replays: &[ReplayEntry]) {
    println!("Motion Effectiveness Trace Replay");
    println!(
        "{:<26} {:<15} {:<24} {:>7} {:>9} {:>9} {:<15}",
        "Capture", "StopReason", "FirstEvent", "DelayMs", "Disp(cm)", "PivotLead", "Action"
    );
    for entry in replays {
        let r = &entry.report;
        let stop = r.stop_reason.as_deref().unwrap_or("?");
        if let Some(ev) = r
            .events
            .iter()
            .find(|e| e.action == EffectivenessAction::ProtectiveStop)
            .or_else(|| r.events.first())
        {
            let mut label = match ev.affected_side {
                Some(s) => format!("{}({})", ev.kind.as_str(), s.as_str()),
                None => ev.kind.as_str().to_owned(),
            };
            if r.events.len() > 1 {
                label.push_str(&format!(" +{}", r.events.len() - 1));
            }
            let disp = ev.estimated_displacement_cm.map_or_else(
                || "n/a".to_owned(),
                |d| format!("{d:.1}({})", &ev.displacement_source[..3]),
            );
            let lead = r
                .lead_before_pivot_ms
                .map_or_else(|| "—".to_owned(), |ms| format!("{ms:+}ms"));
            println!(
                "{:<26} {:<15} {:<24} {:>7} {:>9} {:>9} {:<15}",
                entry.label,
                stop,
                label,
                ev.detection_delay_ms,
                disp,
                lead,
                ev.action.as_str()
            );
        } else {
            println!(
                "{:<26} {:<15} {:<24} {:>7} {:>9} {:>9} {:<15}",
                entry.label,
                stop,
                if r.unknown_reports > 0 {
                    format!("none (unk={})", r.unknown_reports)
                } else {
                    "none".to_owned()
                },
                "—",
                "—",
                "—",
                "—"
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sim_suite_passes_under_both_observe_and_protect_policies() {
        for policy in [
            EffectivenessPolicy::ObserveOnly,
            EffectivenessPolicy::ProtectValidated,
        ] {
            let summary = run_sim_suite(policy, DEFAULT_EFFECTIVE_TRACK_M, DEFAULT_PERSIST_MS);
            assert!(
                summary.all_passed,
                "failed cases under {:?}: {:#?}",
                policy,
                summary
                    .cases
                    .iter()
                    .filter(|c| !c.passed)
                    .collect::<Vec<_>>()
            );
            assert_eq!(summary.missed_events, 0);
            assert_eq!(summary.false_alarms, 0);
        }
    }
}
