//! Three non-overlapping terrain observations, using the same input on the
//! wire and in a replay. No device access, actuation or calibration writes.
use crate::ops::{resolve_rover_mutating, resolve_rover_readonly};
use mouse_brain::{
    Stamp,
    terrain::{
        BURST, Cell,
        check::{self, Check, Scene, Verdict},
    },
};
use mouse_sim::{local_map::LocalMap, rig::SensorRig, tof};
use mouse_vlm::client::{rover_get_json, rover_post_json};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::{
    fs::{File, OpenOptions},
    io::{BufRead, BufReader, Write},
    thread,
    time::{Duration, Instant},
};

const COUNT: usize = 3;
const TIMEOUT: Duration = Duration::from_secs(2);
const HELP: &str = "mouse depth-check [HOST[:7421]] [--wake] [--save FILE] [--scene-cm CARPET,DROP,HARDWOOD] [--json]
mouse depth-check --replay FILE [--scene-cm CARPET,DROP,HARDWOOD] [--json]

Park with clear level floor ahead. With a known carpet edge and a broad upright
backstop, supply three distances in cm, e.g. --scene-cm 52,1,34. Measure from
the depth window. The drop is a supplied reference. --wake can wake
a sleeping daemon. No driving, camera requests or calibration changes.";

#[derive(Deserialize)]
struct Inspection {
    schema: String,
    decision_ms: u64,
    map_epoch: u64,
    stamp: Option<Stamp>,
    summary: Value,
    observation: Option<Observation>,
}
#[derive(Deserialize)]
struct Observation {
    first_seq: u64,
    last_seq: u64,
    first_ms: u64,
    last_ms: u64,
    estimate: Estimate,
    local_map: LocalMap,
}
#[derive(Deserialize)]
struct Estimate {
    low: usize,
    raised: usize,
    cells: [[Option<Cell>; 8]; 3],
}

#[derive(Serialize)]
struct Reading {
    first_seq: u64,
    last_seq: u64,
    low: usize,
    raised: usize,
    tilt_available: bool,
    #[serde(flatten)]
    check: Check,
}

#[derive(Default)]
struct Series {
    readings: Vec<Reading>,
    skipped: usize,
    setup: Option<(u64, Option<SensorRig>, tof::Mount, String)>,
    previous_ms: Option<u64>,
    end_ms: Option<u64>,
}

impl Series {
    fn push(&mut self, value: Value, scene: Option<Scene>) -> Result<(), String> {
        let event: Inspection =
            serde_json::from_value(value).map_err(|e| format!("invalid terrain response: {e}"))?;
        if event.schema != "mouse.terrain.v1" {
            return Err("expected mouse.terrain.v1".into());
        }
        if self.previous_ms.is_some_and(|ms| event.decision_ms < ms) {
            return Err("terrain clock went backwards".into());
        }
        self.previous_ms = Some(event.decision_ms);
        let Some(o) = event.observation else {
            self.skipped += 1;
            return Ok(());
        };
        let stamp = event.stamp.ok_or("missing depth stamp")?;
        let map = &o.local_map;
        if !map.mount.is_valid() {
            return Err("unknown depth geometry".into());
        }
        let rig = SensorRig::from_depth(map.mount);
        let cal_ok = match rig {
            Some(r) => stamp.calibration == r.depth_calibration(),
            None => !stamp.calibration.trim().is_empty(),
        };
        if event.summary["state"] != "observed"
            || !stamp.valid
            || stamp.sensor != "front_depth"
            || stamp.seq != o.last_seq
            || !cal_ok
            || event.summary["first_seq"].as_u64() != Some(o.first_seq)
            || event.summary["last_seq"].as_u64() != Some(o.last_seq)
            || event.summary["low"].as_u64() != Some(o.estimate.low as u64)
            || event.summary["raised"].as_u64() != Some(o.estimate.raised as u64)
            || stamp.captured_ms != o.last_ms
            || !(o.last_ms..=event.decision_ms).contains(&stamp.available_ms)
            || event.decision_ms.saturating_sub(o.last_ms) > 150
            || o.last_seq.checked_sub(o.first_seq) != Some(BURST as u64 - 1)
            || o.first_ms >= o.last_ms
            || map.depth_frames != BURST
        {
            return Err("inconsistent or stale terrain observation".into());
        }
        let next_setup = (event.map_epoch, rig, map.mount, stamp.calibration.clone());
        if self
            .setup
            .replace(next_setup.clone())
            .is_some_and(|p| p != next_setup)
        {
            return Err("map or sensor rig changed during the check".into());
        }
        if let Some(last) = self.readings.last() {
            if o.last_seq < last.last_seq {
                return Err("depth sequence reset".into());
            }
            if o.first_seq <= last.last_seq {
                return Ok(());
            }
        }
        if self
            .end_ms
            .is_some_and(|t| o.first_ms <= t || o.first_ms - t > 2000)
        {
            return Err("interrupted depth series".into());
        }
        self.end_ms = Some(o.last_ms);
        let est = &o.estimate;
        let check = check::assess(map, &est.cells, est.low.saturating_add(est.raised), scene);
        self.readings.push(Reading {
            first_seq: o.first_seq,
            last_seq: o.last_seq,
            low: est.low,
            raised: est.raised,
            tilt_available: event.summary["tilt"].is_object(),
            check,
        });
        Ok(())
    }

    fn verdict(&self) -> Verdict {
        if self.readings.len() != COUNT
            || self
                .readings
                .iter()
                .any(|r| r.check.verdict == Verdict::Insufficient)
        {
            return Verdict::Insufficient;
        }
        let mut min = f64::INFINITY;
        let mut max = f64::NEG_INFINITY;
        for r in &self.readings {
            if r.check.verdict != Verdict::Consistent {
                return Verdict::Recheck;
            }
            if let Some(f) = &r.check.floor {
                min = min.min(f.pitch_down_deg);
                max = max.max(f.pitch_down_deg);
            }
        }
        if max - min > 1. {
            Verdict::Recheck
        } else {
            Verdict::Consistent
        }
    }

    fn report(&self, scene: Option<Scene>, as_json: bool) {
        let verdict = self.verdict();
        let rig = self.setup.as_ref().and_then(|(_, rig, _, _)| *rig);
        let mount = self.setup.as_ref().map(|(_, _, m, _)| *m);
        let tilt = !self.readings.is_empty() && self.readings.iter().all(|r| r.tilt_available);
        if as_json {
            println!(
                "{}",
                json!({"schema":"mouse.depth_check.v1","floor_check":verdict,"sensor_rig":rig,
                "tilt_available":tilt,"scene":scene,"windows":self.readings,"unavailable_polls":self.skipped,
                "measured_drop_mm":null})
            );
            return;
        }
        let label = match verdict {
            Verdict::Consistent => "consistent with the saved geometry",
            Verdict::Recheck => "recheck the scene and mounting",
            Verdict::Insufficient => "insufficient evidence",
        };
        println!(
            "Parked depth check · {label} · {}/{} non-overlapping windows",
            self.readings.len(),
            COUNT
        );
        if let Some(m) = mount {
            println!(
                "Saved height {:.0} mm, pitch {:.1}° down",
                m.height_mm, m.pitch_down_deg
            );
        }
        for (i, r) in self.readings.iter().enumerate() {
            print!("  {}  {} low, {} raised", i + 1, r.low, r.raised);
            if let Some(f) = &r.check.floor {
                print!(
                    " · floor error {:.1} mm · pitch {:.1}° · held-out error {:.1} mm",
                    f.median_abs_error_mm, f.pitch_down_deg, f.holdout_abs_error_mm
                );
            }
            if let (Some(l), Some(t)) = (r.check.laser_mm, r.check.depth_mm) {
                print!(" · LiDAR {:.1} cm, ToF {:.1} cm", l / 10., t / 10.);
            }
            println!();
        }
        if let Some(s) = scene {
            let n = self
                .readings
                .iter()
                .filter_map(|r| r.check.hardwood_zones)
                .min()
                .unwrap_or(0);
            println!(
                "Reference edge {:.1} cm, backstop {:.1} cm. Supplied drop {:.1} cm remains unverified.",
                s.edge_mm / 10.,
                s.backstop_mm / 10.,
                s.drop_mm / 10.
            );
            if n == 0 {
                println!("No consistent depth sample isolated on the hardwood.");
            } else {
                println!("At least {n} possible hardwood samples per window.");
            }
        }
        if !tilt {
            println!("Tilt unavailable. Projection assumes a level chassis.");
        }
        println!("Diagnostic only. No clearance decision or calibration write.");
    }
}

fn idle(status: &Value) -> Result<(), String> {
    let m = &status["motion"];
    if m["mode"] != "idle"
        || m["cmd_left_mps"].as_f64() != Some(0.)
        || m["cmd_right_mps"].as_f64() != Some(0.)
    {
        return Err("depth check requires a parked rover".into());
    }
    Ok(())
}

fn live(
    host: Option<String>,
    wake: bool,
    mut file: Option<File>,
    scene: Option<Scene>,
) -> Result<Series, String> {
    let base = if wake {
        resolve_rover_mutating(host)?
    } else {
        resolve_rover_readonly(host)?.base_url
    };
    let status = || rover_get_json(&base, "/status", TIMEOUT);
    let before = status()?;
    idle(&before)?;
    let sleeping = before["standby"]["mode"] == "standby";
    if sleeping {
        if !wake {
            return Err("rover is in standby, add --wake to enable its sensors".into());
        }
        let (code, v) = rover_post_json(&base, "/wake", &json!({}), TIMEOUT)?;
        if code != 200 || v["ok"] != true {
            return Err("could not wake the sensors".into());
        }
    }
    let mut series = Series::default();
    let start = Instant::now();
    let limit = Duration::from_secs(if sleeping { 11 } else { 6 });
    while start.elapsed() < limit && series.readings.len() < COUNT {
        let raw = rover_get_json(&base, "/terrain", TIMEOUT)?;
        if let Some(out) = &mut file {
            writeln!(out, "{raw}").map_err(|e| e.to_string())?;
        }
        series.push(raw, scene)?;
        if series.readings.len() < COUNT {
            thread::sleep(Duration::from_millis(100));
        }
    }
    let after = status()?;
    idle(&after)?;
    if before["started_unix_s"].as_u64().is_none()
        || before["started_unix_s"] != after["started_unix_s"]
    {
        return Err("daemon restarted during depth check".into());
    }
    for key in ["el_ticks", "er_ticks"] {
        let ticks = before["last_telemetry"][key].as_i64();
        if ticks.is_none() || ticks != after["last_telemetry"][key].as_i64() {
            return Err("wheel feedback missing or changed during depth check".into());
        }
    }
    Ok(series)
}

fn parse_scene(s: &str) -> Result<Scene, String> {
    let bad = "expected --scene-cm CARPET,DROP,HARDWOOD in cm, e.g. 52,1,34";
    let values = s
        .split(',')
        .map(|v| v.parse::<f64>().map_err(|_| bad))
        .collect::<Result<Vec<_>, _>>()?;
    let &[carpet, drop, wood] = values.as_slice() else {
        return Err(bad.into());
    };
    if !((0.0..=10.).contains(&drop) && carpet > 0. && wood > 0. && carpet + wood <= 120.) {
        return Err(bad.into());
    }
    Ok(Scene {
        edge_mm: carpet * 10.,
        drop_mm: drop * 10.,
        backstop_mm: (carpet + wood) * 10.,
    })
}

pub fn run(args: &[String]) -> Result<(), String> {
    let (mut host, mut replay, mut save, mut scene) = (None, None, None, None);
    let (mut wake, mut as_json) = (false, false);
    let mut it = args.iter();
    while let Some(arg) = it.next() {
        let mut value = || {
            it.next()
                .filter(|s| !s.starts_with("--"))
                .ok_or_else(|| format!("missing value for {arg}"))
        };
        match arg.as_str() {
            "-h" | "--help" => {
                println!("{HELP}");
                return Ok(());
            }
            "--rover" if host.is_none() => host = Some(value()?.clone()),
            "--scene-cm" if scene.is_none() => scene = Some(parse_scene(value()?)?),
            "--wake" => wake = true,
            "--json" => as_json = true,
            "--replay" if replay.is_none() => replay = Some(value()?),
            "--save" if save.is_none() => save = Some(value()?),
            s if !s.starts_with('-') && host.is_none() => host = Some(arg.clone()),
            _ => return Err(HELP.into()),
        }
    }
    let series = if let Some(path) = replay {
        if host.is_some() || wake || save.is_some() {
            return Err(HELP.into());
        }
        let mut series = Series::default();
        for row in BufReader::new(File::open(path).map_err(|e| e.to_string())?).lines() {
            let row = row.map_err(|e| e.to_string())?;
            series.push(
                serde_json::from_str(&row).map_err(|e| e.to_string())?,
                scene,
            )?;
            if series.readings.len() == COUNT {
                break;
            }
        }
        series
    } else {
        let file = save
            .map(|path| {
                let mut opt = OpenOptions::new();
                #[cfg(unix)]
                {
                    use std::os::unix::fs::OpenOptionsExt;
                    opt.mode(0o600);
                }
                opt.write(true)
                    .create_new(true)
                    .open(path)
                    .map_err(|e| e.to_string())
            })
            .transpose()?;
        live(host, wake, file, scene)?
    };
    series.report(scene, as_json);
    Ok(())
}
