use std::fs;

use mouse_sim::{comparison, ld19, two_boxes, wall};

#[derive(Default)]
struct Options<'a> {
    recording: Option<&'a str>,
    before: Option<&'a str>,
    turn_deg: Option<f64>,
    scans: Option<(usize, usize)>,
    forward_deg: Option<f64>,
    html: bool,
}

fn scan_range(value: &str) -> Option<(usize, usize)> {
    let (first, last) = value.split_once('-')?;
    let first = first.parse().ok()?;
    let last = last.parse().ok()?;
    (first > 0 && first <= last).then_some((first, last))
}

fn parse(args: &[String]) -> Result<Options<'_>, String> {
    let mut opts = Options::default();
    let mut args = args.iter().map(String::as_str);
    while let Some(flag) = args.next() {
        let mut value = || {
            args.next()
                .filter(|v| !v.is_empty() && !v.starts_with("--"))
                .ok_or_else(|| format!("{flag} requires a value"))
        };
        match flag {
            "--html" if !opts.html => opts.html = true,
            "--recording" if opts.recording.is_none() => opts.recording = Some(value()?),
            "--before" if opts.before.is_none() => opts.before = Some(value()?),
            "--turn-deg" if opts.turn_deg.is_none() => {
                let degrees = value()?.parse::<f64>().ok();
                opts.turn_deg = Some(
                    degrees
                        .filter(|d| d.is_finite())
                        .ok_or("--turn-deg requires a finite angle")?,
                );
            }
            "--scans" if opts.scans.is_none() => {
                opts.scans = Some(
                    scan_range(value()?)
                        .ok_or("--scans requires FIRST-LAST with 1 <= FIRST <= LAST")?,
                );
            }
            "--forward-deg" if opts.forward_deg.is_none() => {
                let degrees = value()?.parse::<f64>().ok();
                opts.forward_deg = Some(
                    degrees
                        .filter(|d| (0.0..360.0).contains(d))
                        .ok_or("--forward-deg requires a finite angle in [0, 360)")?,
                );
            }
            "--html" | "--recording" | "--before" | "--turn-deg" | "--scans" | "--forward-deg" => {
                return Err(format!("duplicate option {flag}"));
            }
            _ => return Err(format!("unknown option {flag}")),
        }
    }
    Ok(opts)
}

fn load(path: &str) -> Result<(Vec<Vec<ld19::Sample>>, String), String> {
    let bytes = fs::read(path).map_err(|err| format!("cannot read {path}: {err}"))?;
    let recording = ld19::decode(&bytes);
    let info = format!(
        "{} valid packets, {} CRC errors, {} skipped bytes, {} trailing bytes",
        recording.frames.len(),
        recording.crc_errors,
        recording.skipped_bytes,
        recording.trailing_bytes,
    );
    let scans = comparison::revolutions(&recording);
    if scans.is_empty() {
        return Err(format!("{path} contains no complete scans ({info})"));
    }
    Ok((scans, info))
}

pub fn run(gym: &str, args: &[String]) -> Result<(), String> {
    let opts = parse(args)?;
    let forward_deg = opts.forward_deg.unwrap_or(comparison::FORWARD_DEG);
    let is_wall = gym == "wall";
    if opts.before.is_some() && !is_wall {
        return Err("--before is only available for the wall comparison".into());
    }
    if opts.turn_deg.is_some() && (!is_wall || opts.before.is_none()) {
        return Err("--turn-deg requires wall --before FILE".into());
    }
    let (all_scans, diagnostics) = if let Some(path) = opts.recording {
        let (scans, info) = load(path)?;
        (scans, Some(info))
    } else if is_wall {
        return Err("wall requires --recording FILE".into());
    } else {
        (vec![comparison::simulate()], None)
    };
    let before = opts.before.map(load).transpose()?.map(|(scans, _)| scans);
    let count = all_scans.len();
    let (first, last) = opts.scans.unwrap_or((1, count));
    let scans = all_scans
        .get(first - 1..last)
        .ok_or_else(|| format!("--scans {first}-{last} exceeds available range 1-{count}"))?;
    let samples = scans.concat();
    let wall_deg = (forward_deg - opts.turn_deg.unwrap_or(0.0)).rem_euclid(360.0);
    let fit = if is_wall {
        Some(
            wall::measure(&samples, wall_deg)
                .ok_or("insufficient returns on both sides of the wall sector for a wall fit")?,
        )
    } else {
        None
    };
    let turn = match (fit, opts.turn_deg, before.as_deref()) {
        (Some(after_fit), Some(nominal_deg), Some(prior)) => {
            let before_fit = wall::measure(&prior.concat(), forward_deg)
                .ok_or("insufficient returns in --before for a wall fit")?;
            Some((
                nominal_deg,
                wall::compare_turn(before_fit, after_fit, nominal_deg),
            ))
        }
        _ => None,
    };
    if opts.html {
        print!(
            "{}",
            crate::report::render(
                scans,
                first,
                forward_deg,
                wall_deg,
                opts.recording.is_some(),
                fit,
                turn,
                before.as_ref().map(|v| v[0].as_slice())
            )
        );
        return Ok(());
    }

    if let Some(info) = diagnostics {
        println!("{} — recording", if is_wall { "Wall" } else { "Two Boxes" });
        println!("Full recording: {info}");
    } else {
        println!("Two Boxes — simulation");
    }
    println!(
        "Scans {first}-{last} of {count} ({} selected, {} samples)",
        scans.len(),
        samples.len()
    );
    println!("Raw forward {forward_deg}°");
    let near = comparison::persistent_near(scans);
    if !near.is_empty() {
        let sectors: Vec<_> = near
            .iter()
            .map(|s| format!("[{}°, {}°)", s.start, s.end))
            .collect();
        println!(
            "Persistent 1–60 mm returns at raw angles {} (unfiltered)",
            sectors.join(", ")
        );
    }
    if let Some(fit) = fit {
        print_wall(
            fit,
            scans,
            &samples,
            forward_deg,
            wall_deg,
            turn,
            before.as_deref(),
        );
    } else {
        print_boxes(&samples, forward_deg);
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn print_wall(
    fit: wall::WallFit,
    scans: &[Vec<ld19::Sample>],
    samples: &[ld19::Sample],
    forward_deg: f64,
    wall_deg: f64,
    turn: Option<(f64, wall::TurnEstimate)>,
    before: Option<&[Vec<ld19::Sample>]>,
) {
    if turn.is_some() {
        println!(
            "Wall sector raw {wall_deg}° ±10° · {} returns · median depth {:.1} mm",
            fit.count, fit.median_mm
        );
        println!(
            "Sector centre {:.1} mm · wall slope {:+.2}° (positive recedes clockwise)",
            fit.depth_mm, fit.angle_deg
        );
    } else {
        println!(
            "Central ±10° · {} returns · median depth {:.1} mm",
            fit.count, fit.median_mm
        );
        println!(
            "Straight ahead {:.1} mm · wall slope {:+.2}° (positive recedes right)",
            fit.depth_mm, fit.angle_deg
        );
    }
    println!(
        "95th percentile absolute residual {:.1} mm",
        fit.residual_p95_mm
    );
    let depths: Vec<_> = scans
        .iter()
        .filter_map(|s| wall::measure(s, wall_deg).map(|f| f.depth_mm))
        .collect();
    if let (Some(lo), Some(hi)) = (
        depths.iter().min_by(|a, b| a.total_cmp(b)),
        depths.iter().max_by(|a, b| a.total_cmp(b)),
    ) {
        println!(
            "Per-rotation depth {lo:.1}–{hi:.1} mm ({} of {} rotations fitted)",
            depths.len(),
            scans.len()
        );
    }
    if let Some((nominal_deg, est)) = turn {
        println!(
            "Estimated turn {:+.2}° clockwise (nominal {:+.1}°)",
            est.yaw_deg, nominal_deg
        );
        println!(
            "Perpendicular scanner-to-wall distance {:.1} -> {:.1} mm ({:+.1} mm)",
            est.before_mm, est.after_mm, est.away_mm
        );
        if let Some(prior) = before {
            let common = comparison::persistent_near(prior.iter().chain(scans));
            println!("Shared persistent close returns (raw degrees, end excluded) {common:?}");
        }
    } else if let Some(prior) = before {
        let old = comparison::compare(&prior.concat(), forward_deg);
        let new = comparison::compare(samples, forward_deg);
        for ((name, a), b) in ["Left", "Right"].into_iter().zip(old).zip(new) {
            println!(
                "{name} box sector within 20 mm of nominal · before {}/{} · now {}/{}",
                a.within_20mm, a.total, b.within_20mm, b.total
            );
        }
        let common = comparison::persistent_near(prior.iter().chain(scans));
        println!("Shared persistent close returns (raw degrees, end excluded) {common:?}");
    }
}

fn print_boxes(samples: &[ld19::Sample], forward_deg: f64) {
    println!(
        "Each box is {:.0} mm wide, {:.0} mm deep and {:.0} mm tall.",
        two_boxes::WIDTH_M * 1000.0,
        two_boxes::DEPTH_M * 1000.0,
        two_boxes::HEIGHT_M * 1000.0,
    );
    println!("Face     Expected    Median depth    Nonzero/total    Within 20 mm/total");
    let faces = [
        ("Left", two_boxes::LEFT_FRONT_M),
        ("Right", two_boxes::RIGHT_FRONT_M),
    ];
    for ((name, front), stats) in faces
        .into_iter()
        .zip(comparison::compare(samples, forward_deg))
    {
        let expected = format!("{:.0} mm", front * 1000.0);
        let median = stats
            .median_mm
            .map_or_else(|| "unknown".to_string(), |mm| format!("{mm:.1} mm"));
        let valid = format!("{}/{}", stats.valid, stats.total);
        println!(
            "{name:<9}{expected:<12}{median:<16}{valid:<17}{}/{}",
            stats.within_20mm, stats.total
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn accepts_one_based_inclusive_ranges() {
        assert_eq!(scan_range("1-1"), Some((1, 1)));
        assert_eq!(scan_range("2-10"), Some((2, 10)));
        for invalid in ["0-1", "3-2", "1", "1-", "1-2-3"] {
            assert_eq!(scan_range(invalid), None);
        }
    }

    #[test]
    fn rejects_missing_duplicate_and_invalid_options() {
        for args in [
            "--recording --html",
            "--scans",
            "--html --html",
            "--forward-deg 90 --forward-deg 270",
            "--forward-deg NaN",
            "--forward-deg -1",
            "--forward-deg 360",
            "--turn-deg",
            "--turn-deg NaN",
            "--turn-deg 90 --turn-deg 90",
            "--unknown",
        ] {
            let words: Vec<_> = args.split_whitespace().map(str::to_owned).collect();
            assert!(parse(&words).is_err(), "{args}");
        }
    }
}
