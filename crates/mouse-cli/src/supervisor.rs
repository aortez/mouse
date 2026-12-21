//! Run the same Pi gate under a virtual clock. No serial driver in this path.
mod network;
mod replay;

use mouse_motion::{
    Decision, Feedback, Input, MAX_DRIVE_MS, MIN_INTERVAL_MS, Prompt, Request, Stop, Supervisor,
};
use serde::Serialize;

#[derive(Clone, Copy, PartialEq, Debug, Serialize)]
#[serde(rename_all = "kebab-case")]
enum Scenario {
    Release,
    ControllerExit,
    LinkDown,
    SilentClient,
    Duplicate,
    OldSession,
    LateArm,
    FeedbackGap,
    FrozenImu,
    StuckEnable,
}

const CASES: [(Scenario, Stop); 10] = [
    (Scenario::Release, Stop::Released),
    (Scenario::ControllerExit, Stop::Disconnected),
    (Scenario::LinkDown, Stop::LinkDown),
    (Scenario::SilentClient, Stop::LeaseExpired),
    (Scenario::Duplicate, Stop::UnexpectedReply),
    (Scenario::OldSession, Stop::UnexpectedReply),
    (Scenario::LateArm, Stop::ExpiredReply),
    (Scenario::FeedbackGap, Stop::StaleFeedback),
    (Scenario::FrozenImu, Stop::FrozenImu),
    (Scenario::StuckEnable, Stop::DurationLimit),
];

#[derive(Serialize)]
struct Case {
    scenario: Scenario,
    expected: Stop,
    observed: Option<Stop>,
    forward_ms: Vec<u64>,
    stop_ms: Option<u64>,
    passed: bool,
}

fn run_case(scenario: Scenario, expected: Stop) -> Case {
    let mut gate = Supervisor::new(1234, 0);
    let mut forward_ms = Vec::new();
    let mut stop_ms = None;
    let mut pending = None;
    let mut previous = None;
    let mut outputs_after_stop = 0;

    // Model 20 Hz wheel reports and 5 ms controller response time. Continue
    // after each stop to exercise old replies arriving on a recovered link.
    for now in (0..=1300u64).step_by(5) {
        let mut inputs = Vec::new();
        let since = forward_ms.first().map(|&t| now - t);
        if now % 50 == 0 && !(scenario == Scenario::FeedbackGap && since.is_some()) {
            let time = if scenario == Scenario::FrozenImu {
                now.min(350)
            } else {
                now
            };
            let mut axes = [0; 9];
            axes[0] = time as i16;
            let moving = since.is_some() && stop_ms.is_none();
            inputs.push(Input::Feedback(Feedback {
                speeds_mps: [if moving { 0.07 } else { 0. }; 2],
                odometers_cm: [0.; 2],
                centivolts: 1210,
                axes,
            }));
        }
        if since == Some(200) {
            match scenario {
                Scenario::Release => inputs.push(Input::Request(Request::Release)),
                Scenario::ControllerExit => inputs.push(Input::Fault(Stop::Disconnected)),
                Scenario::LinkDown => inputs.push(Input::Fault(Stop::LinkDown)),
                _ => {}
            }
        }
        if let Some((time, request)) = pending
            && now >= time
        {
            pending = None;
            if scenario != Scenario::SilentClient || since.is_none_or(|elapsed| elapsed < 200) {
                inputs.push(Input::Request(request));
            }
            previous = Some(request);
        }
        if let Some(old) = previous
            && (scenario == Scenario::Duplicate && since == Some(10) || now == 950)
        {
            inputs.push(Input::Request(old));
        }
        inputs.push(Input::Tick);
        for input in inputs {
            let Some(action) = gate.step(now, input) else {
                continue;
            };
            if stop_ms.is_some() {
                outputs_after_stop += 1;
            }
            match action {
                Decision::Prompt { prompt } => {
                    let delay = if scenario == Scenario::LateArm {
                        110
                    } else {
                        5
                    };
                    let request = match prompt {
                        Prompt::Arm { mut ticket } => {
                            if scenario == Scenario::OldSession {
                                ticket.session -= 1;
                            }
                            Request::Arm { ticket }
                        }
                        Prompt::Hold { ticket } => Request::Hold { ticket },
                    };
                    pending = Some((now + delay, request));
                }
                Decision::Forward { .. } => forward_ms.push(now),
                Decision::Stop { .. } => stop_ms = Some(now),
            }
        }
    }
    let observed = gate.stopped();
    let should_move = !matches!(scenario, Scenario::OldSession | Scenario::LateArm);
    let passed = observed == Some(expected)
        && outputs_after_stop == 0
        && should_move != forward_ms.is_empty()
        && forward_ms
            .windows(2)
            .all(|p| p[1] - p[0] >= MIN_INTERVAL_MS)
        && forward_ms
            .first()
            .is_none_or(|start| stop_ms.is_some_and(|t| t - start <= MAX_DRIVE_MS));
    Case {
        scenario,
        expected,
        observed,
        forward_ms,
        stop_ms,
        passed,
    }
}

pub fn run(args: &[String]) -> Result<bool, String> {
    let json = match args {
        [] => false,
        [flag] if flag == "--json" => true,
        [opt, path] if opt == "--recording" => return replay::run(path, false),
        [opt, path, flag] if opt == "--recording" && flag == "--json" => {
            return replay::run(path, true);
        }
        [pairs @ .., flag]
            if flag == "--html"
                && !pairs.is_empty()
                && pairs.len().is_multiple_of(2)
                && pairs
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .all(|[k, _]| k == "--recording") =>
        {
            return replay::html(pairs.iter().skip(1).step_by(2));
        }
        _ => {
            return Err(
                "Usage: mouse gym supervisor [--recording TRIAL_DIR] [--json | --html]".into(),
            );
        }
    };
    let cases = CASES.map(|(s, reason)| run_case(s, reason));
    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&cases).map_err(|e| e.to_string())?
        );
    } else {
        println!("Virtual clock    wheel requests and stop times in ms from session start");
        for c in &cases {
            let outcome = if c.passed { "ok" } else { "FAIL" };
            let observed = c
                .observed
                .map_or_else(|| "missing".to_owned(), |s| format!("{s:?}"));
            let t = c
                .stop_ms
                .map_or_else(|| "missing".to_owned(), |t| t.to_string());
            println!(
                "{:<18} {:>2} requests    stop {t:>4}    {observed:<20} {outcome}",
                format!("{:?}", c.scenario),
                c.forward_ms.len()
            );
        }
    }
    Ok(cases.iter().all(|c| c.passed))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn every_virtual_fault_ends_the_session() {
        for (s, reason) in CASES {
            let result = run_case(s, reason);
            assert!(result.passed, "{s:?}: {:?}", result.observed);
        }
    }
}
