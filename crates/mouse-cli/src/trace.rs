//! `mouse gym trace` — Motion Lab analyzer for recorded supervised steps (`step_guard.py` JSON).
//!
//! Compares commanded vs. measured wheel velocities, breakaway asymmetry, coast, settling rest,
//! gyro yaw integration, and independent 2D LiDAR scan-matched displacement & rotation.

use std::path::PathBuf;

use mouse_motion::trace::{StepTrace, TraceMetrics};
use mouse_sim::{
    ld19,
    occupancy::{DEFAULT_CELL_M, OccupancyGrid, Pose},
    scan_match::{SearchWindow, match_scan_to_grid},
};
use serde::Serialize;

#[derive(Debug, Clone, Serialize)]
struct ScanTruth {
    delta_xy_cm: f64,
    delta_deg: f64,
    inlier_ratio: f64,
    score: f64,
    accepted: bool,
}

#[derive(Debug, Serialize)]
struct TraceSummary {
    label: String,
    metrics: TraceMetrics,
    lidar_truth: Option<ScanTruth>,
}

fn hex_decode(hex: &str) -> Option<Vec<u8>> {
    let bytes = hex.as_bytes();
    let (pairs, rem) = bytes.as_chunks::<2>();
    if !rem.is_empty() {
        return None;
    }
    let mut out = Vec::with_capacity(pairs.len());
    for &[hi_b, lo_b] in pairs {
        let hi = (hi_b as char).to_digit(16)?;
        let lo = (lo_b as char).to_digit(16)?;
        out.push(((hi << 4) | lo) as u8);
    }
    Some(out)
}

fn measure_scan_truth(trace: &StepTrace) -> Option<ScanTruth> {
    let pre_raw = hex_decode(trace.pre_scan_hex.as_deref()?)?;
    let post_raw = hex_decode(trace.post_scan_hex.as_deref()?)?;
    let pre_samples: Vec<_> = ld19::decode(&pre_raw)
        .frames
        .into_iter()
        .flat_map(|f| f.samples)
        .collect();
    let post_samples: Vec<_> = ld19::decode(&post_raw)
        .frames
        .into_iter()
        .flat_map(|f| f.samples)
        .collect();
    if pre_samples.len() < 100 || post_samples.len() < 100 {
        return None;
    }
    let mount = mouse_sim::rig::SensorRig::named(&trace.sensor_rig)?.lidar();
    let mut grid = OccupancyGrid::centered(4.0, DEFAULT_CELL_M);
    grid.integrate_scan(Pose::default(), &mount, &pre_samples);
    let window = if trace.metrics.move_spec.starts_with("pivot:")
        || trace.metrics.move_spec.starts_with("waypoint:")
        || trace.metrics.move_spec.starts_with("path:")
    {
        SearchWindow::wide_turn()
    } else {
        SearchWindow::local_step()
    };
    let res = match_scan_to_grid(&grid, &mount, &post_samples, Pose::default(), window);
    Some(ScanTruth {
        delta_xy_cm: res.delta_xy_m * 100.0,
        delta_deg: res.delta_deg,
        inlier_ratio: res.inlier_ratio,
        score: res.score,
        accepted: res.accepted,
    })
}

pub fn run(args: &[String]) -> Result<(), String> {
    let mut paths: Vec<PathBuf> = Vec::new();
    let mut json_out = false;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--json" => json_out = true,
            flag if flag.starts_with("--") => {
                return Err(format!("unknown gym trace option: {flag}"));
            }
            file => paths.push(PathBuf::from(file)),
        }
        i += 1;
    }
    if paths.is_empty() {
        return Err("provide at least one step_guard JSON recording file".into());
    }

    let mut summaries = Vec::with_capacity(paths.len());
    for path in &paths {
        let trace = StepTrace::load_file(path)?;
        let lidar_truth = measure_scan_truth(&trace);
        summaries.push(TraceSummary {
            label: trace.label,
            metrics: trace.metrics,
            lidar_truth,
        });
    }

    if json_out {
        let text = serde_json::to_string_pretty(&summaries)
            .map_err(|e| format!("failed to serialize trace report: {e}"))?;
        println!("{text}");
        return Ok(());
    }

    println!("Motion Lab — Supervised Step Trace Diagnostics");
    println!(
        "{:<22} {:<12} {:<14} {:>7} {:>7} {:>6} {:>7} {:>7} {:>16} {:>4}",
        "Trace",
        "Move",
        "Stop",
        "BrkL/R",
        "Asym",
        "Coast",
        "Settle",
        "Gyro°",
        "LiDAR (cm / °)",
        "Rest"
    );
    for s in &summaries {
        let m = &s.metrics;
        let brk = match (m.breakaway_odo_l_ms, m.breakaway_odo_r_ms) {
            (Some(l), Some(r)) => format!("{l:.0}/{r:.0}"),
            (Some(l), None) => format!("{l:.0}/-"),
            (None, Some(r)) => format!("-/{r:.0}"),
            (None, None) => "-/-".into(),
        };
        let asym = m
            .breakaway_asymmetry_ms
            .map_or_else(|| "-".into(), |a| format!("{a:.0}ms"));
        let coast = format!("{:.1}cm", m.coast_after_zero_cm);
        let settle = m
            .settle_to_rest_ms
            .map_or_else(|| "UNSET".into(), |ms| format!("{ms:.0}ms"));
        let lidar = match &s.lidar_truth {
            Some(lt) if lt.accepted => format!("{:4.1}cm / {:+6.1}°", lt.delta_xy_cm, lt.delta_deg),
            Some(_) => "rejected".into(),
            None => "-".into(),
        };
        let rest = if m.settled_at_rest { "OK" } else { "NO" };
        println!(
            "{:<22} {:<12} {:<14} {:>7} {:>7} {:>6} {:>7} {:>+6.1}° {:>16} {:>4}",
            s.label,
            m.move_spec,
            m.stop_reason,
            brk,
            asym,
            coast,
            settle,
            m.final_gyro_yaw_deg,
            lidar,
            rest
        );
    }
    Ok(())
}
