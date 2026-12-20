//! A portable replay. Only numeric data and fixed labels enter the page.
use mouse_sim::{
    comparison::{FORWARD_DEG, compare, persistent_near, simulate},
    ld19::Sample,
    two_boxes::{DEPTH_M, HEIGHT_M, LEFT_FRONT_M, RIGHT_FRONT_M, WIDTH_M},
    wall::{self, TurnEstimate, WallFit},
};
use std::fmt::Write;

fn points(samples: &[Sample]) -> String {
    let mut out = String::from("[");
    for s in samples {
        write!(out, "[{},{},{}],", s.angle_deg, s.range_mm, s.confidence).unwrap();
    }
    out.push(']');
    out
}

#[allow(clippy::too_many_arguments)]
pub fn render(
    scans: &[Vec<Sample>],
    first_scan: usize,
    forward_deg: f64,
    wall_deg: f64,
    recorded: bool,
    fit: Option<WallFit>,
    turn: Option<(f64, TurnEstimate)>,
    before: Option<&[Sample]>,
) -> String {
    let [width, depth, height, left, right] =
        [WIDTH_M, DEPTH_M, HEIGHT_M, LEFT_FRONT_M, RIGHT_FRONT_M].map(|v| (v * 1000.).round());
    let near: Vec<_> = persistent_near(scans)
        .iter()
        .map(|s| [s.start, s.end])
        .collect();
    let turn_json = turn.map_or_else(
        || "null".to_owned(),
        |(nominal, est)| {
            format!(
                "{{nominal:{nominal},yaw:{},before:{},after:{},away:{}}}",
                est.yaw_deg, est.before_mm, est.after_mm, est.away_mm
            )
        },
    );
    let bearing = turn.map_or(0.0, |(nominal, _)| -nominal);
    let wall = fit.map_or_else(
        || "null".to_owned(),
        |f| {
            format!(
                "{{depth:{},angle:{},count:{},p95:{},bearing:{bearing},turn:{turn_json}}}",
                f.depth_mm, f.angle_deg, f.count, f.residual_p95_mm
            )
        },
    );
    let prior = points(before.unwrap_or_default());
    let mut data = format!(
        "const first={first_scan}, forward={forward_deg}, recorded={recorded}, near={near:?},
        modelForward={FORWARD_DEG}, wall={wall}, before={prior},
        boxWidth={width}, boxDepth={depth}, boxHeight={height}, fronts=[{left},{right}],
        model={}, scans=[",
        if fit.is_some() {
            "[]".into()
        } else {
            points(&simulate())
        }
    );
    for samples in scans {
        write!(data, "{{points:{},faces:[", points(samples)).unwrap();
        if fit.is_some() {
            let depth = wall::measure(samples, wall_deg)
                .map_or("null".into(), |f| format!("{:.3}", f.depth_mm));
            write!(data, "],depth:{depth}}},").unwrap();
            continue;
        }
        for face in compare(samples, forward_deg) {
            let median = face.median_mm.map_or("null".into(), |n| format!("{n:.3}"));
            write!(
                data,
                "{{median:{median},count:{},total:{},good:{}}},",
                face.valid, face.total, face.within_20mm
            )
            .unwrap();
        }
        data.push_str("]},");
    }
    data.push_str("];");
    include_str!("replay.html").replace("/* SCAN_DATA */", &data)
}
