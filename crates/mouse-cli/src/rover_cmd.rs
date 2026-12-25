//! High-level operational CLI commands for Mouse's Pi-side spatial, landmark, gimbal,
//! tether, and motion HTTP API (`moused` on `:7421`):
//! `sectors`, `map`, `viewpoints`, `landmarks`, `go`, `stop`, `tether`, and `look`.

use std::fs;
use std::io::{Read, Write};
use std::net::TcpStream;
use std::path::PathBuf;
use std::thread;
use std::time::{Duration, Instant};

use mouse_vlm::client::{fetch_rover_snapshot, rover_get_json, rover_post_json};
use serde_json::{Value, json};

use crate::ops::{
    format_unix_utc, record_verified_rover_host, resolve_rover_mutating, resolve_rover_readonly,
};

pub(crate) fn url_encode_component(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    for b in raw.bytes() {
        if b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_' | b'.' | b'~') {
            out.push(b as char);
        } else {
            out.push_str(&format!("%{b:02X}"));
        }
    }
    out
}

/// Minimal HTTP `DELETE` helper returning `(status_code, json_body)` over plain TCP.
pub fn rover_delete_json(
    base_url: &str,
    path_and_query: &str,
    timeout: Duration,
) -> Result<(u16, Value), String> {
    let stripped = base_url
        .trim()
        .trim_end_matches('/')
        .strip_prefix("http://")
        .ok_or_else(|| format!("only plain http:// rover endpoints are supported: {base_url}"))?;
    let host_port = stripped.split('/').next().unwrap_or(stripped);
    let mut stream =
        TcpStream::connect(host_port).map_err(|e| format!("cannot connect to {host_port}: {e}"))?;
    let _ = stream.set_read_timeout(Some(timeout));
    let _ = stream.set_write_timeout(Some(timeout));

    let req = format!(
        "DELETE {path_and_query} HTTP/1.1\r\nHost: {host_port}\r\nConnection: close\r\n\r\n"
    );
    stream
        .write_all(req.as_bytes())
        .map_err(|e| format!("HTTP write failed: {e}"))?;
    let mut raw = Vec::new();
    stream
        .read_to_end(&mut raw)
        .map_err(|e| format!("HTTP read failed: {e}"))?;
    let split = raw
        .windows(4)
        .position(|w| w == b"\r\n\r\n")
        .ok_or_else(|| "malformed HTTP response from rover".to_owned())?;
    let head = String::from_utf8_lossy(&raw[..split]);
    let code = head
        .lines()
        .next()
        .and_then(|l| l.split_whitespace().nth(1))
        .and_then(|s| s.parse::<u16>().ok())
        .ok_or_else(|| format!("missing HTTP status code in: {head}"))?;
    let body = &raw[split + 4..];
    let val = serde_json::from_slice(body)
        .unwrap_or_else(|_| json!({"raw": String::from_utf8_lossy(body)}));
    Ok((code, val))
}

pub fn format_sectors_report(v: &Value) -> String {
    let mut out = String::new();
    let age = v["scan_age_ms"]
        .as_u64()
        .map_or("n/a".to_owned(), |ms| format!("{ms} ms"));
    let fwd = v["forward_clearance_m"]
        .as_f64()
        .map_or("n/a".to_owned(), |c| format!("{c:.2} m"));
    out.push_str(&format!(
        "360° LiDAR Sectors (0°=fwd, +90°=right, -90°=left · fwd_clr={fwd} · age={age}):\n"
    ));
    if let Some(sectors) = v["sectors"].as_array() {
        for s in sectors {
            let deg = s["bearing_deg"].as_i64().unwrap_or(0);
            let masked = s["masked"].as_bool().unwrap_or(false);
            let hits = s["hits"].as_u64().unwrap_or(0);
            if masked {
                out.push_str(&format!("  {deg:+4}°  [rear gimbal mask]\n"));
            } else if let Some(min_m) = s["min_m"].as_f64() {
                let med_m = s["median_m"].as_f64().unwrap_or(min_m);
                let bars = ((min_m * 18.0).round() as usize).clamp(1, 36);
                let bar = "#".repeat(bars);
                out.push_str(&format!(
                    "  {deg:+4}°  min={min_m:4.2}m  med={med_m:4.2}m (n={hits:2})  {bar}\n"
                ));
            } else {
                out.push_str(&format!("  {deg:+4}°  (no returns)\n"));
            }
        }
    }
    out
}

pub fn format_map_report(v: &Value, include_ascii: bool) -> String {
    let mut out = String::new();
    let rev = v["revision"].as_u64().unwrap_or(0);
    let x = v["pose"]["x_m"].as_f64().unwrap_or(0.0);
    let y = v["pose"]["y_m"].as_f64().unwrap_or(0.0);
    let hdg = v["pose"]["heading_deg"].as_f64().unwrap_or(0.0);
    let free = v["known_free_m2"].as_f64().unwrap_or(0.0);
    let occ = v["known_occupied_m2"].as_f64().unwrap_or(0.0);
    let front = v["frontier_cells"].as_u64().unwrap_or(0);
    let trail_len = v["trail"].as_array().map_or(0, Vec::len);
    let stat = v["stationary"].as_bool().unwrap_or(false);
    out.push_str(&format!(
        "Pi Live Map (rev={rev}, stationary={stat}):\n  Pose:      x={x:+.3}m  y={y:+.3}m  heading={hdg:.1}°\n  Coverage:  free={free:.3}m²  occupied={occ:.3}m²  frontiers={front} cells  trail={trail_len} pts\n"
    ));

    if let Some(lms) = v["landmarks"].as_array() {
        if lms.is_empty() {
            out.push_str("  Landmarks: none\n");
        } else {
            out.push_str(&format!("  Landmarks ({}):\n", lms.len()));
            for lm in lms {
                out.push_str(&format!("    {}\n", format_landmark_line(lm)));
            }
        }
    }

    if include_ascii && let Some(ascii) = render_ascii_map(v) {
        out.push('\n');
        out.push_str(&ascii);
    }
    out
}

fn render_ascii_map(v: &Value) -> Option<String> {
    let g = &v["grid"];
    let cols = g["cols"].as_u64()? as usize;
    let rows = g["rows"].as_u64()? as usize;
    let cell_m = g["cell_m"].as_f64()?;
    let min_x = g["min_x_m"].as_f64()?;
    let min_y = g["min_y_m"].as_f64()?;
    let cells = g["cells"].as_str()?;
    let bytes = cells.as_bytes();
    if bytes.len() != cols * rows {
        return None;
    }

    // Crop to bounding box of known cells (plus Mouse & landmarks) with a 2-cell border.
    let mut c_min = cols;
    let mut c_max = 0usize;
    let mut r_min = rows;
    let mut r_max = 0usize;
    for r in 0..rows {
        for c in 0..cols {
            if bytes[r * cols + c] != b'?' {
                c_min = c_min.min(c);
                c_max = c_max.max(c);
                r_min = r_min.min(r);
                r_max = r_max.max(r);
            }
        }
    }
    if c_min > c_max || r_min > r_max {
        return Some("(map is empty — no fused cells yet)\n".to_owned());
    }
    c_min = c_min.saturating_sub(2);
    r_min = r_min.saturating_sub(2);
    c_max = (c_max + 2).min(cols - 1);
    r_max = (r_max + 2).min(rows - 1);

    let mut canvas: Vec<Vec<char>> = (r_min..=r_max)
        .map(|r| {
            (c_min..=c_max)
                .map(|c| match bytes[r * cols + c] {
                    b'.' => '.',
                    b'#' => '#',
                    _ => ' ',
                })
                .collect()
        })
        .collect();

    let mut plot_world = |wx: f64, wy: f64, ch: char| {
        let c = ((wx - min_x) / cell_m).floor() as isize;
        let r = ((wy - min_y) / cell_m).floor() as isize;
        if c >= c_min as isize && c <= c_max as isize && r >= r_min as isize && r <= r_max as isize
        {
            canvas[(r as usize) - r_min][(c as usize) - c_min] = ch;
        }
    };

    if let Some(lms) = v["landmarks"].as_array() {
        for lm in lms {
            if let (Some(lx), Some(ly)) = (lm["x_m"].as_f64(), lm["y_m"].as_f64()) {
                let ch = if lm["low_obstacle"].as_bool().unwrap_or(false) {
                    '!'
                } else {
                    'L'
                };
                plot_world(lx, ly, ch);
            }
        }
    }
    let px = v["pose"]["x_m"].as_f64().unwrap_or(0.0);
    let py = v["pose"]["y_m"].as_f64().unwrap_or(0.0);
    let hdg = v["pose"]["heading_deg"].as_f64().unwrap_or(0.0);
    let rad = hdg.to_radians();
    plot_world(px + 0.12 * rad.sin(), py + 0.12 * rad.cos(), '*');
    plot_world(px, py, 'M');

    let mut out = format!(
        "ASCII Map ({:.0} cm/cell · M=Mouse *=heading .=free #=wall L=landmark !=low_obstacle):\n",
        cell_m * 100.0
    );
    // Print top-to-bottom (+y north at top).
    for row in canvas.iter().rev() {
        out.push('|');
        for &ch in row {
            out.push(ch);
        }
        out.push_str("|\n");
    }
    Some(out)
}

pub fn format_viewpoints_report(v: &Value) -> String {
    let mut out = String::new();
    let rev = v["revision"].as_u64().unwrap_or(0);
    let policy = v["policy"].as_str().unwrap_or("geometry");
    let x = v["pose"]["x_m"].as_f64().unwrap_or(0.0);
    let y = v["pose"]["y_m"].as_f64().unwrap_or(0.0);
    let hdg = v["pose"]["heading_deg"].as_f64().unwrap_or(0.0);
    out.push_str(&format!(
        "Frontier Viewpoints (policy={policy}, rev={rev}, pose=({x:+.2},{y:+.2},{hdg:.0}°)):\n"
    ));
    let Some(vps) = v["viewpoints"].as_array() else {
        out.push_str("  (none)\n");
        return out;
    };
    if vps.is_empty() {
        out.push_str("  (no reachable frontier viewpoints)\n");
        return out;
    }
    for vp in vps {
        let id = vp["id"].as_str().unwrap_or("?");
        let kind = vp["kind"].as_str().unwrap_or("");
        let brg = vp["bearing_deg"].as_f64().unwrap_or(0.0);
        let travel = vp["travel_m"].as_f64().unwrap_or(0.0);
        let turn = vp["turn_deg"].as_f64().unwrap_or(0.0);
        let gain = vp["predicted_unknown_m2"].as_f64().unwrap_or(0.0);
        let score = vp["score"].as_f64().unwrap_or(0.0);
        let hint = if let Some(rec) = vp["recommended_move"].as_str().filter(|s| !s.is_empty()) {
            rec.to_owned()
        } else if let Some(local) = vp["path_local"].as_array()
            && !local.is_empty()
        {
            let first_dx = local[0]["dx_m"].as_f64().unwrap_or(0.0);
            let first_dy = local[0]["dy_m"].as_f64().unwrap_or(0.0);
            let first_brg = first_dy.atan2(first_dx).to_degrees();
            if first_brg.abs() > 75.0 {
                format!("pivot:{:+.0}", first_brg.clamp(-90.0, 90.0))
            } else {
                let segs: Vec<String> = local
                    .iter()
                    .filter_map(|p| {
                        Some(format!(
                            "{:+.2},{:+.2}",
                            p["dx_m"].as_f64()?,
                            p["dy_m"].as_f64()?
                        ))
                    })
                    .collect();
                if segs.len() == 1 {
                    format!("waypoint:{}", segs[0])
                } else {
                    format!("path:{}", segs.join(";"))
                }
            }
        } else {
            format!("pivot:{:+.0}", turn.clamp(-90.0, 90.0))
        };
        out.push_str(&format!(
            "  [{id}] {kind:14} brg={brg:+5.1}°  travel={travel:.2}m  turn={turn:+5.1}°  new={gain:.2}m²  score={score:.2}  -> {hint}\n"
        ));
    }
    out
}

pub fn format_landmark_line(lm: &Value) -> String {
    let id = lm["id"].as_u64().unwrap_or(0);
    let name = lm["name"].as_str().unwrap_or("?");
    let kind = lm["kind"].as_str().unwrap_or("landmark");
    let x = lm["x_m"].as_f64().unwrap_or(0.0);
    let y = lm["y_m"].as_f64().unwrap_or(0.0);
    let r = lm["radius_m"].as_f64().unwrap_or(0.08);
    let low = lm["low_obstacle"].as_bool().unwrap_or(false);
    let note = lm["note"].as_str().unwrap_or("");
    let ts = lm["updated_unix_s"]
        .as_u64()
        .map_or(String::new(), |u| format!(" ({})", format_unix_utc(u)));
    let badge = if low { " [LOW-OBSTACLE KEEP-OUT]" } else { "" };
    let note_s = if note.is_empty() {
        String::new()
    } else {
        format!(" — {note}")
    };
    format!("#{id} {name} [{kind}] @ ({x:+.2}, {y:+.2}) r={r:.2}m{badge}{note_s}{ts}")
}

pub fn format_landmarks_report(v: &Value) -> String {
    let Some(lms) = v["landmarks"].as_array() else {
        return "Landmarks: none\n".to_owned();
    };
    if lms.is_empty() {
        return "Landmarks: none\n".to_owned();
    }
    let mut out = format!("Pinned Landmarks ({}):\n", lms.len());
    for lm in lms {
        out.push_str(&format!("  {}\n", format_landmark_line(lm)));
    }
    out
}

/// Inspect one pinned decision point.
pub fn run_perception(args: &[String]) -> Result<(), String> {
    let (rover_opt, as_json) = parse_simple_rover_args(args, "perception")?;
    let resolved = resolve_rover_readonly(rover_opt)?;
    let val = rover_get_json(&resolved.base_url, "/perception", Duration::from_secs(3))?;
    if val["schema"] != "mouse.perception.v1" {
        return Err("expected mouse.perception.v1".into());
    }
    record_verified_rover_host(&resolved);
    if as_json {
        println!(
            "{}",
            serde_json::to_string_pretty(&val).map_err(|e| e.to_string())?
        );
    } else {
        let pose = &val["pose"];
        println!(
            "Cursor {} · map {}.{} · ({}, {}) m · {}°",
            val["cursor"],
            val["map_epoch"],
            val["map_revision"],
            pose["x_m"],
            pose["y_m"],
            pose["heading_deg"]
        );
        if let Some(sensors) = val["sensors"].as_array() {
            for item in sensors {
                let stamp = &item["stamp"];
                println!(
                    "{} #{} · {} ms old ({}) · {} missing · {}",
                    stamp["sensor"].as_str().unwrap_or("?"),
                    stamp["seq"],
                    item["age_ms"],
                    stamp["timing"].as_str().unwrap_or("?"),
                    item["missing_before"],
                    if stamp["valid"] == true {
                        "valid"
                    } else {
                        "invalid"
                    }
                );
            }
        }
        if let Some(t) = val.get("terrain") {
            if let Some(finding) = t["finding"].as_str() {
                println!(
                    "Terrain · {finding} · {}/24 floor zones · {} low · {} raised · {} LiDAR sweeps",
                    t["supported"], t["low"], t["raised"], t["lidar_sweeps"]
                );
                if let Some(note) = t["tilt_error"].as_str() {
                    println!("Tilt unavailable · {note}");
                }
            } else if let Some(note) = t["reason"].as_str() {
                println!("Terrain unavailable · {note}");
            }
        }
        if let Some(ac) = val.get("acoustic").filter(|v| v.is_object()) {
            println!(
                "Acoustic ({}) · {:.1} dBFS · low {:.1} / mid {:.1} / hi {:.1} dB · peak {:.1} Hz (+{:.1} dB) · flux {:.2}",
                ac["analysis_channel"].as_str().unwrap_or("?"),
                ac["rms_dbfs"].as_f64().unwrap_or(0.0),
                ac["low_db"].as_f64().unwrap_or(0.0),
                ac["mid_db"].as_f64().unwrap_or(0.0),
                ac["hi_db"].as_f64().unwrap_or(0.0),
                ac["low_mid_peak_hz"].as_f64().unwrap_or(0.0),
                ac["low_mid_tonality_db"].as_f64().unwrap_or(0.0),
                ac["spectral_flux"].as_f64().unwrap_or(0.0),
            );
        }
    }
    Ok(())
}

/// `mouse sectors [HOST[:7421]] [--rover HOST[:7421]] [--json]`
pub fn run_sectors(args: &[String]) -> Result<(), String> {
    let (rover_opt, as_json) = parse_simple_rover_args(args, "sectors")?;
    let resolved = resolve_rover_readonly(rover_opt)?;
    let val = rover_get_json(&resolved.base_url, "/lidar/sectors", Duration::from_secs(3))?;
    record_verified_rover_host(&resolved);
    if as_json {
        println!(
            "{}",
            serde_json::to_string_pretty(&val).map_err(|e| e.to_string())?
        );
    } else {
        print!("{}", format_sectors_report(&val));
    }
    Ok(())
}

/// `mouse map [HOST[:7421]] [--rover HOST] [--ascii] [--reset [--wipe-landmarks]] [--json]`
pub fn run_map(args: &[String]) -> Result<(), String> {
    let mut rover: Option<String> = None;
    let mut ascii = false;
    let mut reset = false;
    let mut wipe_landmarks = false;
    let mut as_json = false;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--rover" => {
                i += 1;
                rover = Some(args.get(i).cloned().ok_or("--rover requires HOST[:7421]")?);
            }
            "--ascii" | "-a" => ascii = true,
            "--reset" => reset = true,
            "--wipe-landmarks" => wipe_landmarks = true,
            "--json" => as_json = true,
            "-h" | "--help" => {
                println!(
                    "Usage: mouse map [HOST[:7421]] [--rover HOST] [--ascii] [--reset [--wipe-landmarks]] [--json]"
                );
                return Ok(());
            }
            flag if flag.starts_with("--") => return Err(format!("unknown map option: {flag}")),
            pos if rover.is_none() => rover = Some(pos.to_owned()),
            other => return Err(format!("unexpected map argument: {other}")),
        }
        i += 1;
    }
    let val = if reset {
        let rover_http = resolve_rover_mutating(rover)?;
        let path = if wipe_landmarks {
            "/map/reset?keep_landmarks=0"
        } else {
            "/map/reset"
        };
        let (code, body) = rover_post_json(&rover_http, path, &json!({}), Duration::from_secs(3))?;
        if code != 200 {
            return Err(format!("map reset failed (HTTP {code}): {body}"));
        }
        body
    } else {
        let resolved = resolve_rover_readonly(rover)?;
        let path = if ascii { "/map?cells=1" } else { "/map" };
        let body = rover_get_json(&resolved.base_url, path, Duration::from_secs(4))?;
        if body.get("ok").is_some() {
            record_verified_rover_host(&resolved);
        }
        body
    };

    if as_json {
        println!(
            "{}",
            serde_json::to_string_pretty(&val).map_err(|e| e.to_string())?
        );
    } else {
        if reset {
            println!("Map reset complete.");
        }
        print!("{}", format_map_report(&val, ascii));
    }
    Ok(())
}

/// `mouse viewpoints [HOST[:7421]] [--rover HOST] [--policy geometry|nearest] [--json]`
pub fn run_viewpoints(args: &[String]) -> Result<(), String> {
    let mut rover: Option<String> = None;
    let mut policy = "geometry".to_owned();
    let mut as_json = false;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--rover" => {
                i += 1;
                rover = Some(args.get(i).cloned().ok_or("--rover requires HOST[:7421]")?);
            }
            "--policy" => {
                i += 1;
                let p = args
                    .get(i)
                    .ok_or("--policy requires geometry|nearest")?
                    .to_ascii_lowercase();
                if p != "geometry" && p != "nearest" {
                    return Err(format!(
                        "invalid policy '{p}': expected geometry or nearest"
                    ));
                }
                policy = p;
            }
            "--json" => as_json = true,
            "-h" | "--help" => {
                println!(
                    "Usage: mouse viewpoints [HOST[:7421]] [--rover HOST] [--policy geometry|nearest] [--json]"
                );
                return Ok(());
            }
            flag if flag.starts_with("--") => {
                return Err(format!("unknown viewpoints option: {flag}"));
            }
            pos if rover.is_none() => rover = Some(pos.to_owned()),
            other => return Err(format!("unexpected viewpoints argument: {other}")),
        }
        i += 1;
    }
    let resolved = resolve_rover_readonly(rover)?;
    let path = format!("/viewpoints?policy={policy}");
    let val = rover_get_json(&resolved.base_url, &path, Duration::from_secs(4))?;
    record_verified_rover_host(&resolved);
    if as_json {
        println!(
            "{}",
            serde_json::to_string_pretty(&val).map_err(|e| e.to_string())?
        );
    } else {
        print!("{}", format_viewpoints_report(&val));
    }
    Ok(())
}

/// `mouse landmarks [HOST[:7421]] [list | add NAME ... | rm NAME | clear] [--json]`
pub fn run_landmarks(args: &[String]) -> Result<(), String> {
    let mut rover: Option<String> = None;
    let mut positionals: Vec<String> = Vec::new();
    let mut x_m: Option<f64> = None;
    let mut y_m: Option<f64> = None;
    let mut dx_m: Option<f64> = None;
    let mut dy_m: Option<f64> = None;
    let mut bearing_deg: Option<f64> = None;
    let mut range_m: Option<f64> = None;
    let mut kind = String::new();
    let mut note = String::new();
    let mut radius_m = 0.08_f64;
    let mut low_obstacle = false;
    let mut as_json = false;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--rover" => {
                i += 1;
                rover = Some(args.get(i).cloned().ok_or("--rover requires HOST[:7421]")?);
            }
            "--x" => {
                i += 1;
                x_m = Some(parse_f64_arg(args.get(i), "--x")?);
            }
            "--y" => {
                i += 1;
                y_m = Some(parse_f64_arg(args.get(i), "--y")?);
            }
            "--dx" => {
                i += 1;
                dx_m = Some(parse_f64_arg(args.get(i), "--dx")?);
            }
            "--dy" => {
                i += 1;
                dy_m = Some(parse_f64_arg(args.get(i), "--dy")?);
            }
            "--bearing" => {
                i += 1;
                bearing_deg = Some(parse_f64_arg(args.get(i), "--bearing")?);
            }
            "--range" => {
                i += 1;
                range_m = Some(parse_f64_arg(args.get(i), "--range")?);
            }
            "--kind" => {
                i += 1;
                kind = args.get(i).cloned().ok_or("--kind requires a value")?;
            }
            "--note" => {
                i += 1;
                note = args.get(i).cloned().ok_or("--note requires text")?;
            }
            "--radius" => {
                i += 1;
                radius_m = parse_f64_arg(args.get(i), "--radius")?;
            }
            "--low-obstacle" | "--low" => low_obstacle = true,
            "--json" => as_json = true,
            "-h" | "--help" => {
                println!(
                    "Usage: mouse landmarks [HOST[:7421]] [list | add NAME (--dx M --dy M | --bearing DEG --range M | --x M --y M) [--kind K] [--note TEXT] [--radius M] [--low-obstacle] | rm NAME | clear] [--json]"
                );
                return Ok(());
            }
            flag if flag.starts_with("--") => {
                return Err(format!("unknown landmarks option: {flag}"));
            }
            pos => positionals.push(pos.to_owned()),
        }
        i += 1;
    }

    let is_action = |s: &str| {
        matches!(
            s.to_ascii_lowercase().as_str(),
            "list" | "add" | "pin" | "rm" | "remove" | "delete" | "clear"
        )
    };
    let mut pos_iter = positionals.into_iter().peekable();
    if rover.is_none()
        && let Some(first) = pos_iter.peek()
        && !is_action(first)
    {
        rover = pos_iter.next();
    }
    let action = pos_iter
        .next()
        .unwrap_or_else(|| "list".to_owned())
        .to_ascii_lowercase();
    let (rover_http, verified_ro) = if action == "list" {
        let r = resolve_rover_readonly(rover)?;
        (r.base_url.clone(), Some(r))
    } else {
        (resolve_rover_mutating(rover)?, None)
    };

    match action.as_str() {
        "list" => {
            let val = rover_get_json(&rover_http, "/landmarks", Duration::from_secs(3))?;
            if let Some(ref r) = verified_ro {
                record_verified_rover_host(r);
            }
            if as_json {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&val).map_err(|e| e.to_string())?
                );
            } else {
                print!("{}", format_landmarks_report(&val));
            }
        }
        "add" | "pin" => {
            let name = pos_iter.next().ok_or("landmarks add requires NAME")?;
            let mut payload = json!({
                "name": name,
                "radius_m": radius_m,
                "low_obstacle": low_obstacle,
            });
            if !kind.is_empty() {
                payload["kind"] = json!(kind);
            } else if low_obstacle {
                payload["kind"] = json!("low_obstacle");
            }
            if !note.is_empty() {
                payload["note"] = json!(note);
            }
            if let (Some(x), Some(y)) = (x_m, y_m) {
                payload["x_m"] = json!(x);
                payload["y_m"] = json!(y);
            } else if let (Some(dx), Some(dy)) = (dx_m, dy_m) {
                payload["dx_m"] = json!(dx);
                payload["dy_m"] = json!(dy);
            } else if let (Some(b), Some(r)) = (bearing_deg, range_m) {
                payload["bearing_deg"] = json!(b);
                payload["range_m"] = json!(r);
            } else {
                return Err(
                    "landmarks add requires (--dx M --dy M), (--bearing DEG --range M), or (--x M --y M)"
                        .to_owned(),
                );
            }
            let (code, val) =
                rover_post_json(&rover_http, "/landmarks", &payload, Duration::from_secs(3))?;
            if code != 200 {
                return Err(format!("landmarks add failed (HTTP {code}): {val}"));
            }
            if as_json {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&val).map_err(|e| e.to_string())?
                );
            } else {
                println!("Pinned: {}", format_landmark_line(&val["landmark"]));
            }
        }
        "rm" | "remove" | "delete" => {
            let name = pos_iter.next().ok_or("landmarks rm requires NAME")?;
            let path = format!("/landmarks?name={}", url_encode_component(&name));
            let (code, val) = rover_delete_json(&rover_http, &path, Duration::from_secs(3))?;
            if code != 200 {
                return Err(format!("landmarks rm failed (HTTP {code}): {val}"));
            }
            if as_json {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&val).map_err(|e| e.to_string())?
                );
            } else {
                let removed = val["removed"].as_u64().unwrap_or(0);
                println!("Removed {removed} landmark(s) matching '{name}'.");
            }
        }
        "clear" => {
            let (code, val) =
                rover_delete_json(&rover_http, "/landmarks?all=1", Duration::from_secs(3))?;
            if code != 200 {
                return Err(format!("landmarks clear failed (HTTP {code}): {val}"));
            }
            if as_json {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&val).map_err(|e| e.to_string())?
                );
            } else {
                let removed = val["removed"].as_u64().unwrap_or(0);
                println!("Cleared {removed} landmark(s).");
            }
        }
        other => {
            return Err(format!(
                "unknown landmarks action '{other}': expected list, add, rm, or clear"
            ));
        }
    }
    Ok(())
}

/// Poll `/status` until the submitted step completes and settles at rest (following at most one
/// 1-shot `replaced_by_step_id` handoff). Fails explicitly if an unrelated step takes over or
/// completes instead of the requested `step_id`.
fn wait_for_idle_step_with_timeout(
    rover_http: &str,
    started: Value,
    timeout: Duration,
) -> Result<Value, String> {
    let mut expected_step_id = started["step_id"].as_u64();
    let mut replanned = false;
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        thread::sleep(Duration::from_millis(120));
        let st = rover_get_json(rover_http, "/status", Duration::from_secs(3))?;
        let mode = st["motion"]["mode"].as_str();
        let active_id = st["motion"]["active_step_id"].as_u64();
        let last_step = &st["motion"]["last_step"];
        let last_id = last_step["step_id"].as_u64();

        if let Some(exp) = expected_step_id {
            if last_id == Some(exp) {
                if !replanned
                    && let Some(next_id) = last_step["replaced_by_step_id"].as_u64()
                    && next_id != exp
                    && active_id == Some(next_id)
                {
                    expected_step_id = Some(next_id);
                    replanned = true;
                    continue;
                }
                if mode == Some("idle") || active_id != Some(exp) {
                    let map = rover_get_json(rover_http, "/map", Duration::from_secs(2)).ok();
                    return Ok(json!({
                        "ok": true,
                        "started": started,
                        "plan": started.get("plan"),
                        "last_step": last_step,
                        "forward_clearance_m": st["motion"]["lidar"]["forward_clearance_m"],
                        "pose": map.as_ref().map(|m| &m["pose"]),
                    }));
                }
            } else if mode == Some("idle") {
                return Err(format!(
                    "step #{exp} did not match completed step (rover is idle with last_step={last_id:?})"
                ));
            } else if mode == Some("step") && active_id.is_some() && active_id != Some(exp) {
                return Err(format!(
                    "step #{exp} was superseded while waiting (active_step_id={active_id:?}, last_step_id={last_id:?})"
                ));
            }
        } else if mode == Some("idle") {
            let map = rover_get_json(rover_http, "/map", Duration::from_secs(2)).ok();
            return Ok(json!({
                "ok": true,
                "started": started,
                "plan": started.get("plan"),
                "last_step": last_step,
                "forward_clearance_m": st["motion"]["lidar"]["forward_clearance_m"],
                "pose": map.as_ref().map(|m| &m["pose"]),
            }));
        }
    }
    Err("timed out waiting for move to settle (send `mouse stop` if needed)".to_owned())
}

fn wait_for_idle_step(rover_http: &str, started: Value) -> Result<Value, String> {
    wait_for_idle_step_with_timeout(rover_http, started, Duration::from_secs(40))
}

/// Dispatch `forward:M`, `pivot:DEG`, `waypoint:DX,DY`, or `path:DX,DY;...` and optionally wait.
pub fn execute_go(rover_http: &str, move_spec: &str, wait: bool) -> Result<Value, String> {
    let (code, started) = rover_post_json(
        rover_http,
        "/step",
        &json!({ "move": move_spec }),
        Duration::from_secs(4),
    )?;
    if code != 202 && code != 200 {
        let msg = started["error"]
            .as_str()
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| started.to_string());
        return Err(format!("motion refused (HTTP {code}): {msg}"));
    }
    if !wait {
        return Ok(started);
    }
    wait_for_idle_step(rover_http, started)
}

pub fn format_planned_result(v: &Value) -> String {
    let mut out = String::new();
    if let Some(plan) = v.get("plan").filter(|p| p.is_object()) {
        let mv = plan["move_spec"].as_str().unwrap_or("?");
        let len = plan["total_length_m"].as_f64().unwrap_or(0.0);
        let clr = plan["min_clearance_m"].as_f64().unwrap_or(0.0);
        let n_wp = plan["local_waypoints"].as_array().map_or(0, Vec::len);
        let trunc = if plan["truncated"].as_bool().unwrap_or(false) {
            " [bounded first leg]"
        } else {
            ""
        };
        let dry = if v["dry_run"].as_bool().unwrap_or(false) {
            " (dry-run)"
        } else {
            ""
        };
        out.push_str(&format!(
            "Planned{dry}: {n_wp} wp  len={len:.2}m  min_clr={clr:.2}m{trunc}  move={mv}\n"
        ));
    }
    if !v["dry_run"].as_bool().unwrap_or(false) {
        out.push_str(&format_go_result(v));
    }
    out
}

/// `mouse goto [HOST[:7421]] (--x M --y M | --dx M --dy M | --landmark NAME) [--standoff M] [--no-replan] [--dry-run] [--no-wait] [--json]`
pub fn run_goto(args: &[String]) -> Result<(), String> {
    let mut rover: Option<String> = None;
    let mut x_m: Option<f64> = None;
    let mut y_m: Option<f64> = None;
    let mut dx_m: Option<f64> = None;
    let mut dy_m: Option<f64> = None;
    let mut landmark: Option<String> = None;
    let mut standoff_m: Option<f64> = None;
    let mut replan_on_veto = true;
    let mut dry_run = false;
    let mut wait = true;
    let mut as_json = false;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--rover" => {
                i += 1;
                rover = Some(args.get(i).cloned().ok_or("--rover requires HOST[:7421]")?);
            }
            "--x" => {
                i += 1;
                x_m = Some(parse_f64_arg(args.get(i), "--x")?);
            }
            "--y" => {
                i += 1;
                y_m = Some(parse_f64_arg(args.get(i), "--y")?);
            }
            "--dx" => {
                i += 1;
                dx_m = Some(parse_f64_arg(args.get(i), "--dx")?);
            }
            "--dy" => {
                i += 1;
                dy_m = Some(parse_f64_arg(args.get(i), "--dy")?);
            }
            "--landmark" | "-l" => {
                i += 1;
                landmark = Some(
                    args.get(i)
                        .filter(|s| !s.trim().is_empty())
                        .cloned()
                        .ok_or("--landmark requires NAME")?,
                );
            }
            "--standoff" => {
                i += 1;
                standoff_m = Some(parse_f64_arg(args.get(i), "--standoff")?);
            }
            "--no-replan" => replan_on_veto = false,
            "--dry-run" => dry_run = true,
            "--no-wait" => wait = false,
            "--json" => as_json = true,
            "-h" | "--help" => {
                println!(
                    "Usage: mouse goto [HOST[:7421]] (--x M --y M | --dx M --dy M | --landmark NAME) [--standoff M] [--no-replan] [--dry-run] [--no-wait] [--json]"
                );
                return Ok(());
            }
            flag if flag.starts_with("--") => return Err(format!("unknown goto option: {flag}")),
            pos if rover.is_none() => rover = Some(pos.to_owned()),
            other => return Err(format!("unexpected goto argument: {other}")),
        }
        i += 1;
    }

    let mut payload = json!({
        "replan_on_veto": replan_on_veto,
        "dry_run": dry_run,
    });
    if let Some(lm) = landmark {
        payload["landmark"] = json!(lm);
    } else if let (Some(x), Some(y)) = (x_m, y_m) {
        payload["x_m"] = json!(x);
        payload["y_m"] = json!(y);
    } else if let (Some(dx), Some(dy)) = (dx_m, dy_m) {
        payload["dx_m"] = json!(dx);
        payload["dy_m"] = json!(dy);
    } else {
        return Err("goto requires --x M --y M, --dx M --dy M, or --landmark NAME".to_owned());
    }
    if let Some(s) = standoff_m {
        payload["standoff_m"] = json!(s);
    }

    let (rover_http, verified_ro) = if dry_run {
        let r = resolve_rover_readonly(rover)?;
        (r.base_url.clone(), Some(r))
    } else {
        (resolve_rover_mutating(rover)?, None)
    };
    let (code, started) = rover_post_json(&rover_http, "/goto", &payload, Duration::from_secs(5))?;
    if code != 202 && code != 200 {
        let msg = started["error"]
            .as_str()
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| started.to_string());
        return Err(format!("goto refused (HTTP {code}): {msg}"));
    }
    if let Some(ref r) = verified_ro {
        record_verified_rover_host(r);
    }
    let result = if dry_run || !wait {
        started
    } else {
        wait_for_idle_step(&rover_http, started)?
    };
    if as_json {
        println!(
            "{}",
            serde_json::to_string_pretty(&result).map_err(|e| e.to_string())?
        );
    } else {
        print!("{}", format_planned_result(&result));
    }
    Ok(())
}

/// `mouse orbit [HOST[:7421]] (LANDMARK | --x M --y M) [--radius M] [--cw | --ccw] [--dry-run] [--no-wait] [--json]`
pub fn run_orbit(args: &[String]) -> Result<(), String> {
    let mut rover: Option<String> = None;
    let mut landmark: Option<String> = None;
    let mut x_m: Option<f64> = None;
    let mut y_m: Option<f64> = None;
    let mut radius_m: Option<f64> = None;
    let mut clockwise = true;
    let mut dry_run = false;
    let mut wait = true;
    let mut as_json = false;
    let mut positionals: Vec<String> = Vec::new();

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--rover" => {
                i += 1;
                rover = Some(args.get(i).cloned().ok_or("--rover requires HOST[:7421]")?);
            }
            "--landmark" | "-l" => {
                i += 1;
                landmark = Some(
                    args.get(i)
                        .filter(|s| !s.trim().is_empty())
                        .cloned()
                        .ok_or("--landmark requires NAME")?,
                );
            }
            "--x" => {
                i += 1;
                x_m = Some(parse_f64_arg(args.get(i), "--x")?);
            }
            "--y" => {
                i += 1;
                y_m = Some(parse_f64_arg(args.get(i), "--y")?);
            }
            "--radius" => {
                i += 1;
                radius_m = Some(parse_f64_arg(args.get(i), "--radius")?);
            }
            "--cw" => clockwise = true,
            "--ccw" => clockwise = false,
            "--dry-run" => dry_run = true,
            "--no-wait" => wait = false,
            "--json" => as_json = true,
            "-h" | "--help" => {
                println!(
                    "Usage: mouse orbit [HOST[:7421]] (LANDMARK | --x M --y M) [--radius M] [--cw | --ccw] [--dry-run] [--no-wait] [--json]"
                );
                return Ok(());
            }
            flag if flag.starts_with("--") => return Err(format!("unknown orbit option: {flag}")),
            pos => positionals.push(pos.to_owned()),
        }
        i += 1;
    }

    if x_m.is_none() && y_m.is_none() && landmark.is_none() {
        match positionals.as_slice() {
            [only] => landmark = Some(only.clone()),
            [host, lm] if rover.is_none() => {
                rover = Some(host.clone());
                landmark = Some(lm.clone());
            }
            [] => {}
            _ => {
                return Err("orbit accepts `[HOST[:7421]] LANDMARK` or `--x M --y M`".to_owned());
            }
        }
    } else if rover.is_none() && positionals.len() == 1 {
        rover = Some(positionals[0].clone());
    } else if !positionals.is_empty() {
        return Err(format!("unexpected orbit argument: {}", positionals[0]));
    }

    let mut payload = json!({
        "clockwise": clockwise,
        "dry_run": dry_run,
    });
    if let Some(lm) = landmark {
        payload["landmark"] = json!(lm);
    } else if let (Some(x), Some(y)) = (x_m, y_m) {
        payload["x_m"] = json!(x);
        payload["y_m"] = json!(y);
    } else {
        return Err("orbit requires a landmark name or --x M --y M".to_owned());
    }
    if let Some(r) = radius_m {
        payload["radius_m"] = json!(r);
    }

    let (rover_http, verified_ro) = if dry_run {
        let r = resolve_rover_readonly(rover)?;
        (r.base_url.clone(), Some(r))
    } else {
        (resolve_rover_mutating(rover)?, None)
    };
    let (code, started) = rover_post_json(&rover_http, "/orbit", &payload, Duration::from_secs(5))?;
    if code != 202 && code != 200 {
        let msg = started["error"]
            .as_str()
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| started.to_string());
        return Err(format!("orbit refused (HTTP {code}): {msg}"));
    }
    if let Some(ref r) = verified_ro {
        record_verified_rover_host(r);
    }
    let result = if dry_run || !wait {
        started
    } else {
        wait_for_idle_step(&rover_http, started)?
    };
    if as_json {
        println!(
            "{}",
            serde_json::to_string_pretty(&result).map_err(|e| e.to_string())?
        );
    } else {
        print!("{}", format_planned_result(&result));
    }
    Ok(())
}

pub fn format_go_result(v: &Value) -> String {
    if let Some(ls) = v.get("last_step").filter(|x| x.is_object()) {
        let mv = ls["move_spec"].as_str().unwrap_or("?");
        let reason = ls["stop_reason"].as_str().unwrap_or("?");
        let settled = ls["settled_at_rest"].as_bool().unwrap_or(false);
        let dur = ls["duration_ms"].as_u64().unwrap_or(0);
        let travel = ls["travel_cm"].as_f64().unwrap_or(0.0);
        let gyro = ls["gyro_deg"].as_f64().unwrap_or(0.0);
        let clr = v["forward_clearance_m"]
            .as_f64()
            .map_or("n/a".to_owned(), |c| format!("{c:.2}m"));
        let pose_s = if let Some(p) = v.get("pose").filter(|p| p.is_object()) {
            format!(
                "  pose=({:+.2},{:+.2},{:.1}°)",
                p["x_m"].as_f64().unwrap_or(0.0),
                p["y_m"].as_f64().unwrap_or(0.0),
                p["heading_deg"].as_f64().unwrap_or(0.0)
            )
        } else {
            String::new()
        };
        format!(
            "Done {mv}: reason={reason}  settled={settled}  dur={dur}ms  travel={travel:.1}cm  gyro={gyro:+.1}°  fwd_clr={clr}{pose_s}\n"
        )
    } else {
        let mv = v["move"].as_str().unwrap_or("?");
        let id = v["step_id"].as_u64().unwrap_or(0);
        format!("Started step #{id}: {mv}\n")
    }
}

pub fn parse_path_waypoint_pairs(raw: &str) -> Result<Vec<(f64, f64)>, String> {
    let trimmed = raw.trim();
    let body = trimmed
        .strip_prefix("path:")
        .or_else(|| trimmed.strip_prefix("PATH:"))
        .unwrap_or(trimmed);
    let mut pts = Vec::new();
    for seg in body.split(';') {
        let seg = seg.trim();
        if seg.is_empty() {
            continue;
        }
        let (a_str, b_str) = seg
            .split_once(',')
            .ok_or_else(|| format!("invalid waypoint `{seg}` (expected X,Y)"))?;
        let a: f64 = a_str
            .trim()
            .parse()
            .map_err(|_| format!("invalid coordinate `{a_str}` in `{seg}`"))?;
        let b: f64 = b_str
            .trim()
            .parse()
            .map_err(|_| format!("invalid coordinate `{b_str}` in `{seg}`"))?;
        if !a.is_finite() || !b.is_finite() {
            return Err(format!("non-finite waypoint `{seg}`"));
        }
        pts.push((a, b));
    }
    if pts.is_empty() {
        return Err("path requires at least one X,Y waypoint pair".to_owned());
    }
    Ok(pts)
}

pub fn format_path_queue_result(v: &Value) -> String {
    if let Some(q) = v.get("queue").filter(|x| x.is_object()) {
        let id = q["step_id"].as_u64().unwrap_or(0);
        let mode = q["mode"].as_str().unwrap_or("update");
        let rem_wp = q["waypoints_remaining"].as_u64().unwrap_or(0);
        let tot_wp = q["waypoints_total"].as_u64().unwrap_or(rem_wp);
        let seg = q["active_segment"].as_u64().unwrap_or(0);
        let rem_m = q["remaining_m"].as_f64().unwrap_or(0.0);
        let splices = q["splices"].as_u64().unwrap_or(0);
        let lease = q["lease_remaining_ms"]
            .as_u64()
            .map_or("none".to_owned(), |ms| format!("{ms}ms"));
        let mut out = format!(
            "Path #{id} {mode}: seg={seg}/{tot_wp}  rem={rem_wp}wp ({rem_m:.2}m)  splices={splices}  lease={lease}\n"
        );
        if v.get("last_step").is_some_and(|x| x.is_object()) {
            out.push_str(&format_go_result(v));
        }
        out
    } else {
        format_go_result(v)
    }
}

#[derive(Debug)]
struct ParsedPathCli {
    help: bool,
    rover: Option<String>,
    endpoint: &'static str,
    payload: Value,
    wait: bool,
    as_json: bool,
}

fn parse_path_cli_args(args: &[String]) -> Result<ParsedPathCli, String> {
    let mut rover: Option<String> = None;
    let mut mode: Option<&'static str> = None;
    let mut frame: Option<&'static str> = None;
    let mut lease_ms: Option<u64> = None;
    let mut expected_step_id: Option<u64> = None;
    let mut explicit_wait: Option<bool> = None;
    let mut as_json = false;
    let mut raw_points: Option<String> = None;

    let set_mode = |slot: &mut Option<&'static str>, val: &'static str| -> Result<(), String> {
        if let Some(prev) = *slot {
            return Err(format!(
                "conflicting path mode flags: cannot combine --{prev} with --{val}"
            ));
        }
        *slot = Some(val);
        Ok(())
    };
    let set_frame = |slot: &mut Option<&'static str>, val: &'static str| -> Result<(), String> {
        if let Some(prev) = *slot {
            return Err(format!(
                "conflicting path frame flags: cannot combine '{prev}' with '{val}'"
            ));
        }
        *slot = Some(val);
        Ok(())
    };

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--rover" => {
                i += 1;
                rover = Some(args.get(i).cloned().ok_or("--rover requires HOST[:7421]")?);
            }
            "--append" => set_mode(&mut mode, "append")?,
            "--splice" => set_mode(&mut mode, "splice")?,
            "--renew" => set_mode(&mut mode, "renew")?,
            "--replace" => set_mode(&mut mode, "replace")?,
            "--world" => set_frame(&mut frame, "world")?,
            "--tail" => set_frame(&mut frame, "tail")?,
            "--rover-frame" => set_frame(&mut frame, "rover")?,
            "--anchor" => set_frame(&mut frame, "anchor")?,
            "--lease-ms" => {
                i += 1;
                let s = args.get(i).ok_or("--lease-ms requires integer ms")?;
                lease_ms = Some(
                    s.parse::<u64>()
                        .map_err(|_| format!("invalid --lease-ms: {s}"))?,
                );
            }
            "--step-id" => {
                i += 1;
                let s = args.get(i).ok_or("--step-id requires integer step id")?;
                expected_step_id = Some(
                    s.parse::<u64>()
                        .map_err(|_| format!("invalid --step-id: {s}"))?,
                );
            }
            "--wait" => {
                if explicit_wait == Some(false) {
                    return Err("conflicting --wait and --no-wait flags".to_owned());
                }
                explicit_wait = Some(true);
            }
            "--no-wait" => {
                if explicit_wait == Some(true) {
                    return Err("conflicting --wait and --no-wait flags".to_owned());
                }
                explicit_wait = Some(false);
            }
            "--json" => as_json = true,
            "-h" | "--help" => {
                return Ok(ParsedPathCli {
                    help: true,
                    rover: None,
                    endpoint: "/path/queue",
                    payload: Value::Null,
                    wait: false,
                    as_json: false,
                });
            }
            flag if flag.starts_with("--") => return Err(format!("unknown path option: {flag}")),
            pos => {
                let looks_like_pts = pos.contains(',') || pos.starts_with("path:");
                if looks_like_pts && raw_points.is_none() {
                    raw_points = Some(pos.to_owned());
                } else if rover.is_none() {
                    rover = Some(pos.to_owned());
                } else if raw_points.is_none() {
                    raw_points = Some(pos.to_owned());
                } else {
                    return Err(format!("unexpected path argument: {pos}"));
                }
            }
        }
        i += 1;
    }

    let mode = mode.unwrap_or("replace");
    if mode == "replace" && expected_step_id.is_some() {
        return Err("--step-id is only valid with --append, --splice, or --renew".to_owned());
    }
    if mode == "renew" && frame.is_some() {
        return Err("--renew does not accept frame flags".to_owned());
    }

    let mut payload = json!({ "mode": mode });
    if let Some(f) = frame {
        payload["frame"] = json!(f);
    }
    if let Some(ms) = lease_ms {
        payload["lease_ms"] = json!(ms);
    }
    if let Some(step_id) = expected_step_id {
        payload["expected_step_id"] = json!(step_id);
    }

    if mode == "renew" {
        if raw_points.is_some() {
            return Err("--renew does not accept waypoint coordinates".to_owned());
        }
    } else {
        let raw = raw_points
            .as_deref()
            .ok_or("path requires semicolon-separated waypoints (e.g. 0.25,0.0;0.45,0.20)")?;
        let pts = parse_path_waypoint_pairs(raw)?;
        if frame == Some("world") {
            let arr: Vec<Value> = pts
                .into_iter()
                .map(|(x_m, y_m)| json!({ "x_m": x_m, "y_m": y_m }))
                .collect();
            payload["world_waypoints"] = json!(arr);
        } else {
            let arr: Vec<Value> = pts
                .into_iter()
                .map(|(dx_m, dy_m)| json!({ "dx_m": dx_m, "dy_m": dy_m }))
                .collect();
            payload["waypoints"] = json!(arr);
        }
    }

    // Always route `mouse path` through the dedicated `/path/queue` endpoint so rolling/leased/
    // framed operations fail closed with HTTP 404 against older daemons instead of starting
    // unintended unleased replacement motion on legacy `/path`.
    Ok(ParsedPathCli {
        help: false,
        rover,
        endpoint: "/path/queue",
        payload,
        wait: explicit_wait.unwrap_or(mode == "replace"),
        as_json,
    })
}

/// `mouse path [HOST[:7421]] [--append|--splice|--renew] [--world|--tail|--rover-frame|--anchor] [--lease-ms MS] [--step-id N] [--wait|--no-wait] [--json] [DX,DY;... | X,Y;...]`
pub fn run_path(args: &[String]) -> Result<(), String> {
    let parsed = parse_path_cli_args(args)?;
    if parsed.help {
        println!(
            "Usage: mouse path [HOST[:7421]] [--append|--splice|--renew] [--world|--tail|--rover-frame|--anchor] [--lease-ms MS] [--step-id N] [--wait|--no-wait] [--json] [DX,DY;... | X,Y;...]"
        );
        return Ok(());
    }

    let rover_http = resolve_rover_mutating(parsed.rover)?;
    let (code, started) = rover_post_json(
        &rover_http,
        parsed.endpoint,
        &parsed.payload,
        Duration::from_secs(4),
    )?;
    if code != 202 && code != 200 {
        let msg = started["error"]
            .as_str()
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| started.to_string());
        return Err(format!("path refused (HTTP {code}): {msg}"));
    }
    let result = if parsed.wait {
        // Rolling paths can run up to the 90 s daemon duration cap plus settle overhead.
        wait_for_idle_step_with_timeout(&rover_http, started, Duration::from_secs(95))?
    } else {
        started
    };
    if parsed.as_json {
        println!(
            "{}",
            serde_json::to_string_pretty(&result).map_err(|e| e.to_string())?
        );
    } else {
        print!("{}", format_path_queue_result(&result));
    }
    Ok(())
}

/// `mouse go [HOST[:7421]] <forward:M|pivot:DEG|waypoint:DX,DY|path:DX,DY;...> [--no-wait] [--json]`
pub fn run_go(args: &[String]) -> Result<(), String> {
    let mut rover: Option<String> = None;
    let mut move_spec: Option<String> = None;
    let mut wait = true;
    let mut as_json = false;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--rover" => {
                i += 1;
                rover = Some(args.get(i).cloned().ok_or("--rover requires HOST[:7421]")?);
            }
            "--no-wait" => wait = false,
            "--json" => as_json = true,
            "-h" | "--help" => {
                println!(
                    "Usage: mouse go [HOST[:7421]] <forward:M|pivot:DEG|waypoint:DX,DY|path:DX,DY;...> [--rover HOST] [--no-wait] [--json]"
                );
                return Ok(());
            }
            flag if flag.starts_with("--") => return Err(format!("unknown go option: {flag}")),
            pos => {
                let lower = pos.to_ascii_lowercase();
                let looks_like_move = lower.starts_with("forward:")
                    || lower.starts_with("fwd:")
                    || lower.starts_with("pivot:")
                    || lower.starts_with("turn:")
                    || lower.starts_with("waypoint:")
                    || lower.starts_with("wp:")
                    || lower.starts_with("path:");
                if looks_like_move && move_spec.is_none() {
                    move_spec = Some(pos.to_owned());
                } else if rover.is_none() {
                    rover = Some(pos.to_owned());
                } else if move_spec.is_none() {
                    move_spec = Some(pos.to_owned());
                } else {
                    return Err(format!("unexpected go argument: {pos}"));
                }
            }
        }
        i += 1;
    }
    let spec = move_spec.ok_or(
        "missing move spec (e.g. forward:0.15, pivot:45, waypoint:0.25,0.10, or path:0.22,0.09;0.42,0.00)",
    )?;
    let rover_http = resolve_rover_mutating(rover)?;
    let result = execute_go(&rover_http, &spec, wait)?;
    if as_json {
        println!(
            "{}",
            serde_json::to_string_pretty(&result).map_err(|e| e.to_string())?
        );
    } else {
        print!("{}", format_go_result(&result));
    }
    Ok(())
}

/// `mouse stop [HOST[:7421]] [--rover HOST[:7421]] [--json]`
pub fn run_stop(args: &[String]) -> Result<(), String> {
    let (rover_opt, as_json) = parse_simple_rover_args(args, "stop")?;
    let rover_http = resolve_rover_mutating(rover_opt)?;
    let (code, val) = rover_post_json(&rover_http, "/stop", &json!({}), Duration::from_secs(2))?;
    if code != 200 {
        return Err(format!("stop failed (HTTP {code}): {val}"));
    }
    if as_json {
        println!(
            "{}",
            serde_json::to_string_pretty(&val).map_err(|e| e.to_string())?
        );
    } else {
        println!("STOP acknowledged.");
    }
    Ok(())
}

/// `mouse tether [HOST[:7421]] [connected|disconnected|unknown] [--rover HOST] [--json]`
pub fn run_tether(args: &[String]) -> Result<(), String> {
    let mut rover: Option<String> = None;
    let mut state: Option<String> = None;
    let mut as_json = false;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--rover" => {
                i += 1;
                rover = Some(args.get(i).cloned().ok_or("--rover requires HOST[:7421]")?);
            }
            "--json" => as_json = true,
            "-h" | "--help" => {
                println!(
                    "Usage: mouse tether [HOST[:7421]] [connected|disconnected|unknown] [--rover HOST] [--json]"
                );
                return Ok(());
            }
            flag if flag.starts_with("--") => return Err(format!("unknown tether option: {flag}")),
            pos if matches!(pos, "connected" | "disconnected" | "unknown") && state.is_none() => {
                state = Some(pos.to_owned());
            }
            pos if rover.is_none() => rover = Some(pos.to_owned()),
            other => return Err(format!("unexpected tether argument: {other}")),
        }
        i += 1;
    }
    if let Some(st) = state {
        let rover_http = resolve_rover_mutating(rover)?;
        let (code, val) = rover_post_json(
            &rover_http,
            "/tether",
            &json!({ "state": st }),
            Duration::from_secs(3),
        )?;
        if code != 200 {
            return Err(format!("tether update failed (HTTP {code}): {val}"));
        }
        if as_json {
            println!(
                "{}",
                serde_json::to_string_pretty(&val).map_err(|e| e.to_string())?
            );
        } else {
            let p = &val["power"];
            println!(
                "Tether set to {} ({}) · charging_est={}",
                p["tether_state"].as_str().unwrap_or(&st),
                p["tether_source"].as_str().unwrap_or("operator"),
                p["state"].as_str().unwrap_or("?"),
            );
        }
    } else {
        let resolved = resolve_rover_readonly(rover)?;
        let status = rover_get_json(&resolved.base_url, "/status", Duration::from_secs(3))?;
        if status.get("version").is_some() {
            record_verified_rover_host(&resolved);
        }
        let p = &status["power"];
        if as_json {
            println!(
                "{}",
                serde_json::to_string_pretty(&json!({
                    "tether_state": p["tether_state"],
                    "tether_source": p["tether_source"],
                    "charging_estimate": p["state"],
                    "v_volts": p["v_volts"],
                }))
                .map_err(|e| e.to_string())?
            );
        } else {
            println!(
                "Tether: {} ({}) · charging_est={} · {:.2}V",
                p["tether_state"].as_str().unwrap_or("?"),
                p["tether_source"].as_str().unwrap_or("?"),
                p["state"].as_str().unwrap_or("?"),
                p["v_volts"].as_f64().unwrap_or(0.0),
            );
        }
    }
    Ok(())
}

/// `mouse look [HOST[:7421]] [PAN TILT | center] [--speed N] [--acc N] [--save FILE.jpg] [--no-wait] [--json]`
pub fn run_look(args: &[String]) -> Result<(), String> {
    let mut rover: Option<String> = None;
    let mut center = false;
    let mut nums: Vec<f64> = Vec::new();
    let mut speed: Option<u16> = None;
    let mut acc: Option<u16> = None;
    let mut save_path: Option<PathBuf> = None;
    let mut wait = true;
    let mut as_json = false;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--rover" => {
                i += 1;
                rover = Some(args.get(i).cloned().ok_or("--rover requires HOST[:7421]")?);
            }
            "--speed" => {
                i += 1;
                speed = Some(
                    args.get(i)
                        .ok_or("--speed requires integer")?
                        .parse::<u16>()
                        .map_err(|_| "invalid --speed")?,
                );
            }
            "--acc" => {
                i += 1;
                acc = Some(
                    args.get(i)
                        .ok_or("--acc requires integer")?
                        .parse::<u16>()
                        .map_err(|_| "invalid --acc")?,
                );
            }
            "--save" => {
                i += 1;
                save_path = Some(PathBuf::from(
                    args.get(i).ok_or("--save requires FILE.jpg")?,
                ));
            }
            "--no-wait" => wait = false,
            "--json" => as_json = true,
            "-h" | "--help" => {
                println!(
                    "Usage: mouse look [HOST[:7421]] [PAN TILT | center] [--rover HOST] [--speed N] [--acc N] [--save FILE.jpg] [--no-wait] [--json]"
                );
                return Ok(());
            }
            "center" => center = true,
            flag if flag.starts_with("--") => return Err(format!("unknown look option: {flag}")),
            pos => {
                if let Ok(v) = pos.parse::<f64>() {
                    nums.push(v);
                } else if rover.is_none() {
                    rover = Some(pos.to_owned());
                } else {
                    return Err(format!("unexpected look argument: {pos}"));
                }
            }
        }
        i += 1;
    }

    let mutates_gimbal = center || !nums.is_empty();
    let (rover_http, verified_ro) = if mutates_gimbal {
        (resolve_rover_mutating(rover)?, None)
    } else {
        let r = resolve_rover_readonly(rover)?;
        (r.base_url.clone(), Some(r))
    };
    let mut gimbal_resp: Option<Value> = None;
    if mutates_gimbal {
        let mut payload = if center {
            json!({ "center": true })
        } else if nums.len() == 2 {
            json!({ "pan_deg": nums[0], "tilt_deg": nums[1] })
        } else if nums.len() == 1 {
            json!({ "pan_deg": nums[0], "tilt_deg": 0.0 })
        } else {
            return Err("look accepts `center`, `PAN`, or `PAN TILT`".to_owned());
        };
        if let Some(s) = speed {
            payload["speed"] = json!(s);
        }
        if let Some(a) = acc {
            payload["acc"] = json!(a);
        }
        mouse_vlm::client::require_gimbal(&rover_http)?;
        let (code, val) =
            rover_post_json(&rover_http, "/gimbal", &payload, Duration::from_secs(3))?;
        if code != 200 {
            return Err(format!("gimbal command failed (HTTP {code}): {val}"));
        }
        if wait && let Some(ms) = val["estimated_settle_ms"].as_u64() {
            thread::sleep(Duration::from_millis(ms));
        }
        gimbal_resp = Some(val);
    }

    let mut saved_bytes: Option<usize> = None;
    if let Some(ref path) = save_path {
        let (_seq, jpeg) = fetch_rover_snapshot(&rover_http)?;
        if let Some(ref r) = verified_ro {
            record_verified_rover_host(r);
        }
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent)
                .map_err(|e| format!("cannot create directory {}: {e}", parent.display()))?;
        }
        fs::write(path, &jpeg).map_err(|e| format!("cannot write {}: {e}", path.display()))?;
        saved_bytes = Some(jpeg.len());
    }

    if as_json {
        println!(
            "{}",
            serde_json::to_string_pretty(&json!({
                "ok": true,
                "gimbal": gimbal_resp,
                "saved_path": save_path.as_ref().map(|p| p.display().to_string()),
                "saved_bytes": saved_bytes,
            }))
            .map_err(|e| e.to_string())?
        );
    } else {
        if let Some(ref g) = gimbal_resp {
            let pan = g["gimbal"]["pan_deg"].as_f64().unwrap_or(0.0);
            let tilt = g["gimbal"]["tilt_deg"].as_f64().unwrap_or(0.0);
            let settle = g["estimated_settle_ms"].as_u64().unwrap_or(0);
            let wait_s = if wait {
                format!(" (settled {settle}ms)")
            } else {
                format!(" (est settle {settle}ms)")
            };
            println!("Gimbal -> pan={pan:+.1}° tilt={tilt:+.1}°{wait_s}");
        }
        if let (Some(path), Some(nb)) = (&save_path, saved_bytes) {
            println!("Saved snapshot ({nb} bytes) -> {}", path.display());
        } else if gimbal_resp.is_none() {
            let status = rover_get_json(&rover_http, "/status", Duration::from_secs(3))?;
            match mouse_vlm::client::camera_mount_from_status(&status) {
                Some(mouse_sim::rig::CameraMount::PanTilt) => {}
                mount => {
                    let description = if mount.is_some() {
                        "Fixed front camera"
                    } else {
                        "Unknown camera mount"
                    };
                    println!("{description} (pass --save FILE.jpg to capture a snapshot)");
                    return Ok(());
                }
            }
            let g = &status["motion"]["gimbal"];
            println!(
                "Gimbal: pan={:+.1}° tilt={:+.1}° (pass PAN [TILT], center, or --save FILE.jpg)",
                g["pan_deg"].as_f64().unwrap_or(0.0),
                g["tilt_deg"].as_f64().unwrap_or(0.0),
            );
        }
    }
    Ok(())
}

fn parse_simple_rover_args(args: &[String], cmd: &str) -> Result<(Option<String>, bool), String> {
    let mut rover: Option<String> = None;
    let mut as_json = false;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--rover" => {
                i += 1;
                rover = Some(args.get(i).cloned().ok_or("--rover requires HOST[:7421]")?);
            }
            "--json" => as_json = true,
            "-h" | "--help" => {
                println!("Usage: mouse {cmd} [HOST[:7421]] [--rover HOST[:7421]] [--json]");
                std::process::exit(0);
            }
            flag if flag.starts_with("--") => return Err(format!("unknown {cmd} option: {flag}")),
            pos if rover.is_none() => rover = Some(pos.to_owned()),
            other => return Err(format!("unexpected {cmd} argument: {other}")),
        }
        i += 1;
    }
    Ok((rover, as_json))
}

fn parse_f64_arg(arg: Option<&String>, flag: &str) -> Result<f64, String> {
    let raw = arg.ok_or_else(|| format!("{flag} requires a number"))?;
    let val: f64 = raw
        .parse()
        .map_err(|_| format!("invalid number for {flag}: {raw}"))?;
    if !val.is_finite() {
        return Err(format!("{flag} must be finite"));
    }
    Ok(val)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn formats_sectors_map_viewpoints_and_landmarks() {
        let sec = json!({
            "scan_age_ms": 42,
            "forward_clearance_m": 0.61,
            "sectors": [
                {"bearing_deg": 0, "min_m": 0.61, "median_m": 0.65, "hits": 14, "masked": false},
                {"bearing_deg": 180, "hits": 0, "masked": true}
            ]
        });
        let s = format_sectors_report(&sec);
        assert!(s.contains("fwd_clr=0.61 m"));
        assert!(s.contains("[rear gimbal mask]"));

        let map = json!({
            "revision": 12,
            "stationary": true,
            "pose": {"x_m": 0.0, "y_m": 0.0, "heading_deg": 0.0},
            "known_free_m2": 1.25,
            "known_occupied_m2": 0.15,
            "frontier_cells": 24,
            "trail": [{"x_m": 0.0, "y_m": 0.0, "heading_deg": 0.0}],
            "landmarks": [{
                "id": 1, "name": "ldrobot_box", "kind": "low_obstacle",
                "x_m": 0.0, "y_m": 0.25, "radius_m": 0.08, "low_obstacle": true,
                "note": "below lidar", "updated_unix_s": 1_700_000_000
            }],
            "grid": {
                "cols": 5, "rows": 5, "cell_m": 0.10, "min_x_m": -0.25, "min_y_m": -0.25,
                "cells": "#####....##...##...######"
            }
        });
        let m = format_map_report(&map, true);
        assert!(m.contains("[LOW-OBSTACLE KEEP-OUT]"));
        assert!(m.contains("ASCII Map"));
        assert!(m.contains('M'));

        let vps = json!({
            "revision": 12,
            "policy": "geometry",
            "pose": {"x_m": 0.0, "y_m": 0.0, "heading_deg": 0.0},
            "viewpoints": [{
                "id": "A", "kind": "Frontier", "bearing_deg": 25.0,
                "travel_m": 0.45, "turn_deg": 20.0, "predicted_unknown_m2": 1.8, "score": 3.4,
                "path_local": [{"dx_m": 0.22, "dy_m": 0.09}, {"dx_m": 0.42, "dy_m": 0.0}]
            }]
        });
        let vp_str = format_viewpoints_report(&vps);
        assert!(vp_str.contains("path:+0.22,+0.09;+0.42,+0.00"));
    }

    #[test]
    fn url_encodes_landmark_names() {
        assert_eq!(url_encode_component("ldrobot box"), "ldrobot%20box");
        assert_eq!(url_encode_component("nuka_cola-1.0"), "nuka_cola-1.0");
    }

    #[test]
    fn formats_planned_goto_and_orbit_results() {
        let dry = json!({
            "ok": true,
            "dry_run": true,
            "plan": {
                "move_spec": "path:+0.30,+0.15;+0.60,+0.00",
                "total_length_m": 0.67,
                "min_clearance_m": 0.25,
                "truncated": false,
                "local_waypoints": [{"dx_m": 0.30, "dy_m": 0.15}, {"dx_m": 0.60, "dy_m": 0.0}]
            }
        });
        let text = format_planned_result(&dry);
        assert!(text.contains("Planned (dry-run): 2 wp"));
        assert!(text.contains("min_clr=0.25m"));
        assert!(text.contains("path:+0.30,+0.15;+0.60,+0.00"));
        assert!(!text.contains("Started step"));

        let pts = parse_path_waypoint_pairs("0.25,0.0; 0.45,-0.20").unwrap();
        assert_eq!(pts, vec![(0.25, 0.0), (0.45, -0.20)]);
        let q = json!({
            "ok": true,
            "queue": {
                "step_id": 4,
                "mode": "append",
                "waypoints_remaining": 6,
                "waypoints_total": 7,
                "active_segment": 1,
                "remaining_m": 1.32,
                "splices": 2,
                "lease_remaining_ms": 4000
            }
        });
        let q_text = format_path_queue_result(&q);
        assert!(q_text.contains("Path #4 append"));
        assert!(q_text.contains("rem=6wp (1.32m)"));
        assert!(q_text.contains("splices=2"));
        assert!(q_text.contains("lease=4000ms"));
    }

    #[test]
    fn path_cli_rejects_conflicting_flags_and_targets_queue_endpoint() {
        let s = |v: &[&str]| v.iter().map(|x| (*x).to_owned()).collect::<Vec<_>>();
        assert!(parse_path_cli_args(&s(&["--append", "--replace", "0.2,0"])).is_err());
        assert!(parse_path_cli_args(&s(&["--world", "--tail", "0.2,0"])).is_err());
        assert!(parse_path_cli_args(&s(&["--wait", "--no-wait", "0.2,0"])).is_err());
        assert!(parse_path_cli_args(&s(&["--step-id", "5", "0.2,0"])).is_err());
        assert!(parse_path_cli_args(&s(&["--renew", "--tail"])).is_err());

        let parsed = parse_path_cli_args(&s(&[
            "127.0.0.1:7421",
            "--append",
            "--tail",
            "--lease-ms",
            "1500",
            "--step-id",
            "7",
            "0.25,0;0.5,0",
        ]))
        .expect("valid append args");
        assert_eq!(parsed.endpoint, "/path/queue");
        assert_eq!(parsed.payload["mode"], "append");
        assert_eq!(parsed.payload["frame"], "tail");
        assert_eq!(parsed.payload["lease_ms"], 1500);
        assert_eq!(parsed.payload["expected_step_id"], 7);
        assert!(!parsed.wait);
    }

    #[test]
    fn wait_for_idle_step_rejects_mismatched_completed_step_id() {
        use std::io::{Read, Write};
        use std::net::TcpListener;

        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let handle = thread::spawn(move || {
            if let Ok((mut stream, _)) = listener.accept() {
                let mut buf = [0u8; 1024];
                let _ = stream.read(&mut buf);
                let body = r#"{"motion":{"mode":"idle","last_step":{"step_id":18,"move_spec":"pivot:45","stop_reason":"target_reached","settled_at_rest":true}}}"#;
                let resp = format!(
                    "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
                    body.len(),
                    body
                );
                let _ = stream.write_all(resp.as_bytes());
            }
        });

        let err = wait_for_idle_step_with_timeout(
            &format!("http://{addr}"),
            json!({"ok": true, "step_id": 17, "move": "path:1(+0.40,+0.00)"}),
            Duration::from_secs(2),
        )
        .expect_err("must reject idle completion for unrelated step #18");
        assert!(
            err.contains("step #17") && err.contains("18"),
            "unexpected error message: {err}"
        );
        handle.join().unwrap();
    }
}
