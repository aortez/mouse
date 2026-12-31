//! Offline inspection only. No rover, inference service or motion dispatcher.
mod demo;
#[cfg(test)]
mod tests;

use std::fs::File;
use std::io::{self, BufRead, BufReader, Write};

use mouse_brain::{
    CandidateView, Error, ExplorePolicy, PolarV1, Snapshot, Source, Timing, recording::Registry,
};
use mouse_sim::learned_nav::{NAV_INPUT_DIM, NavNet};
use serde_json::json;

const MAX_AGE_MS: u64 = 300;

#[derive(PartialEq)]
struct Prediction {
    features: [f32; NAV_INPUT_DIM],
    output: [f32; 2],
    candidates: Vec<CandidateView>,
}

fn predict(net: &NavNet, point: &Snapshot, spec: PolarV1) -> Result<Option<Prediction>, String> {
    let polar = match point.observe(spec) {
        Ok(polar) => polar,
        Err(Error::Stale { .. } | Error::InvalidReading) => return Ok(None),
        Err(e) => return Err(e.to_string()),
    };
    let features = polar.to_features();
    Ok(Some(Prediction {
        output: net.forward(&features),
        features,
        candidates: point
            .candidates(ExplorePolicy::Geometry)
            .map_err(|e| e.to_string())?,
    }))
}

fn check_pair(
    sim: &Snapshot,
    replay: &Snapshot,
    net: &NavNet,
    spec: PolarV1,
) -> Result<Prediction, String> {
    let a = sim.last_event().ok_or("missing simulator event")?;
    let b = replay.last_event().ok_or("missing replay event")?;
    let seq = sim.scan().ok_or("missing simulator scan")?.seq;
    if sim.scan() != replay.scan()
        || a.available_ms != b.available_ms
        || a.missing_before != b.missing_before
        || a.cursor.index() != b.cursor.index()
        || sim.decision_ms() != replay.decision_ms()
        || sim.map_epoch() != replay.map_epoch()
        || sim.map_revision() != replay.map_revision()
        || sim.grid().counts() != replay.grid().counts()
    {
        return Err(format!("scan {seq}: input or map history diverged"));
    }
    let reference = predict(net, sim, spec)?.ok_or("unexpected stale simulator scan")?;
    if predict(net, replay, spec)?.as_ref() != Some(&reference) {
        return Err(format!(
            "scan {seq}: polar features, network output or viewpoints diverged"
        ));
    }
    Ok(reference)
}

fn replay_scans(
    input: impl BufRead,
    mut visit: impl FnMut(Snapshot) -> Result<(), String>,
) -> Result<Snapshot, String> {
    // Preserve the original polar export's scan/reset cursor numbering.
    let run = crate::sensors::desktop::read(input, false, |run| {
        let point = run.snapshot();
        if point.last_event().is_some_and(|e| e.scan.is_some()) {
            visit(point)?;
        }
        Ok(())
    })?;
    Ok(run.snapshot())
}

fn checked_demo(net: &NavNet, spec: PolarV1) -> Result<Vec<(Snapshot, Prediction)>, String> {
    let (points, session) = demo::experiment()?;
    let mut expected = points.into_iter();
    let mut verified = Vec::new();
    replay_scans(session.to_ndjson()?.as_bytes(), |actual| {
        let sim = expected.next().ok_or("extra scan in replay")?;
        let prediction = check_pair(&sim, &actual, net, spec)?;
        verified.push((sim, prediction));
        Ok(())
    })?;
    if expected.next().is_some() {
        return Err("missing scan in replay".into());
    }
    Ok(verified)
}

fn emit(
    out: &mut impl Write,
    point: &Snapshot,
    prediction: Option<Prediction>,
    goal: (f64, f64),
    ndjson: bool,
    route: bool,
) -> Result<(), String> {
    let event = point.last_event().ok_or("missing scan event")?;
    let scan = point.scan().ok_or("missing scan")?;
    let age = point.age_ms().ok_or("missing scan age")?;
    let stamp = &event
        .observation
        .as_ref()
        .ok_or("missing scan stamp")?
        .stamp;
    let status = if !stamp.valid {
        "invalid"
    } else if prediction.is_some() {
        "ok"
    } else {
        "stale"
    };
    // Only the LiDAR evidence at this scan is available. No live terrain,
    // keep-outs, motion dispatch or feedback are implied by a replay plan.
    let quote = (route && prediction.is_some()).then(|| {
        // The rover's standoff and smoothing thresholds are in 50 mm cells.
        // A desktop session can specify a different resolution.
        if (point.grid().cell_m() - mouse_sim::occupancy::DEFAULT_CELL_M).abs() > 1e-9 {
            return Err("Go To requires a 50 mm grid".to_owned());
        }
        moused::planner::plan_clearance_path(point.grid(), scan.pose, goal.0, goal.1, 0.)
    });
    let route_status = |partial: bool| if partial { "partial" } else { "planned" };
    if ndjson {
        let p = prediction.as_ref();
        let candidates = p.map(|v| v.candidates.iter().map(candidate_json).collect::<Vec<_>>());
        let mut row = json!({
            "schema": "mouse.polar.v1",
            "source": match point.source() { Source::Live => "live", Source::Simulation => "simulation", Source::Replay => "replay" },
            "availability": match point.source() { Source::Simulation => "simulated", Source::Live | Source::Replay => match stamp.timing {
                Timing::Capture => "capture",
                Timing::SessionHighWater => "session_high_water",
                Timing::Receipt => "receipt",
                Timing::EstimatedReceipt => "estimated_receipt",
            } },
            "cursor": event.cursor.index(), "seq": scan.seq, "missing_before": event.missing_before,
            "captured_ms": scan.captured_ms, "available_ms": event.available_ms,
            "decision_ms": point.decision_ms(), "age_ms": age, "max_age_ms": MAX_AGE_MS,
            "map_epoch": point.map_epoch(), "map_revision": point.map_revision(), "cell_m": point.grid().cell_m(),
            "integrated": stamp.valid && scan.integrate_map, "samples": scan.samples.len(),
            "pose": moused::session::SessionPose::from(scan.pose),
            "mount": moused::session::SessionMount::from(&scan.mount),
            "goal_xy_m": goal, "status": status,
            "features": p.map(|p| p.features.as_slice()),
            "nav_output": p.map(|p| p.output), "candidates": candidates,
        });
        if route {
            row["route"] = match quote {
                Some(Ok(plan)) => json!({
                    "status":route_status(plan.truncated),
                    "goal_world":plan.goal_world,
                    "path_world":plan.world_waypoints,
                    "length_m":plan.total_length_m,
                    "map_clearance_m":plan.min_clearance_m,
                }),
                Some(Err(reason)) => json!({"status":"no_plan","reason":reason}),
                None => serde_json::Value::Null,
            };
        }
        writeln!(out, "{row}").map_err(|e| e.to_string())
    } else {
        let result = match prediction {
            Some(p) => format!(
                "net [{:+.4}, {:+.4}]  views {}",
                p.output[0],
                p.output[1],
                p.candidates.iter().map(|c| c.id).collect::<String>()
            ),
            None => format!("{status} scan, prediction skipped"),
        };
        let detail = match quote {
            Some(Ok(plan)) => format!(
                "  ·  {}  {:.3} m  ·  map clearance {:.2} m",
                route_status(plan.truncated),
                plan.total_length_m,
                plan.min_clearance_m
            ),
            Some(Err(reason)) => format!("  ·  {reason}"),
            None => String::new(),
        };
        writeln!(
            out,
            "scan {:>4}  gap {:>2}  age {:>3} ms  map {}.{}  {result}{detail}",
            scan.seq,
            event.missing_before,
            age,
            point.map_epoch(),
            point.map_revision()
        )
        .map_err(|e| e.to_string())
    }
}

fn candidate_json(c: &CandidateView) -> serde_json::Value {
    json!({
        "id": c.id, "kind": c.kind, "pose": moused::session::SessionPose::from(c.pose),
        "path_xy_m": c.path, "travel_m": c.travel_m, "turn_deg": c.turn_deg, "cost": c.cost,
        "predicted_unknown_m2": c.predicted_unknown_m2, "geometry_score": c.geometry_score,
    })
}

pub fn run(args: &[String]) -> Result<(), String> {
    let mut session = None;
    let mut recording = None;
    let mut goal = (0.8, 0.6);
    let mut ndjson = false;
    let mut route = false;
    let mut args = args.iter();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--session" if recording.is_none() && session.is_none() => {
                session = Some(args.next().ok_or("missing --session file")?)
            }
            "--replay" if session.is_none() && recording.is_none() => {
                recording = Some(args.next().ok_or("missing --replay file")?)
            }
            "--goal" => {
                let coord = |s: &str| {
                    s.parse::<f64>()
                        .ok()
                        .filter(|v| v.is_finite())
                        .ok_or("invalid --goal coordinate")
                };
                let (x, y) = args
                    .next()
                    .and_then(|s| s.split_once(','))
                    .ok_or("expected --goal X,Y")?;
                goal = (coord(x)?, coord(y)?);
            }
            "--ndjson" => ndjson = true,
            "--route" => route = true,
            other => return Err(format!("unknown mouse gym brain argument {other}")),
        }
    }

    let spec = PolarV1 {
        goal_xy_m: Some(goal),
        max_age_ms: MAX_AGE_MS,
    };
    let net = NavNet::pretrained();
    let mut out = io::stdout().lock();
    if !ndjson {
        writeln!(
            out,
            "Polar v1 · {NAV_INPUT_DIM} inputs · test goal ({}, {}) m · offline",
            goal.0, goal.1
        )
        .map_err(|e| e.to_string())?;
    }
    if let Some(path) = recording {
        let input = File::open(path).map_err(|e| format!("cannot open recording: {e}"))?;
        let mut scans = 0;
        let mut last_index = 0;
        Registry::default().replay(BufReader::new(input), |run| {
            let point = run.snapshot();
            if point.cursor().index() != last_index
                && point.last_event().is_some_and(|e| e.scan.is_some())
            {
                last_index = point.cursor().index();
                let prediction = predict(&net, &point, spec)?;
                emit(&mut out, &point, prediction, goal, ndjson, route)?;
                scans += 1;
            }
            Ok(())
        })?;
        if scans == 0 {
            return Err("recording contains no primary scans".into());
        }
    } else if let Some(path) = session {
        let input = File::open(path).map_err(|e| format!("cannot open session: {e}"))?;
        replay_scans(BufReader::new(input), |point| {
            emit(
                &mut out,
                &point,
                predict(&net, &point, spec)?,
                goal,
                ndjson,
                route,
            )
        })?;
    } else {
        let points = checked_demo(&net, spec)?;
        let count = points.len();
        for (point, prediction) in points {
            emit(&mut out, &point, Some(prediction), goal, ndjson, route)?;
        }
        if !ndjson {
            writeln!(
                out,
                "{} scans match session replay · inputs, network outputs and viewpoints",
                count
            )
            .map_err(|e| e.to_string())?;
        }
    }
    Ok(())
}
