//! Operational robot CLI commands: `mouse status`, `mouse logs`, and `mouse attach`.
//!
//! Communicates directly with a running `moused` HTTP endpoint (`HOST:7421`) so operators
//! can inspect live telemetry, tail daemon/power/chat logs, control gimbal/tether state,
//! and chat with Mouse via an OpenAI-compatible VLM without manual SSH boilerplate.

use std::collections::BTreeMap;
use std::fs;
use std::io::{self, BufRead, Write};
use std::net::{IpAddr, ToSocketAddrs};
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use crate::rover_cmd::{
    execute_go, format_go_result, format_landmark_line, format_landmarks_report, format_map_report,
    format_sectors_report, format_viewpoints_report, rover_delete_json, url_encode_component,
};
use mouse_sim::occupancy::Pose;
use mouse_vlm::{
    VlmAdvisorRequest, VlmFrame,
    client::{
        DEFAULT_PANORAMA_VIEWS, VlmEndpoint, capture_gimbal_panorama, fetch_rover_clearance,
        fetch_rover_snapshot, fetch_rover_vitals, post_rover_chat, request_advice, rover_get_json,
        rover_post_json,
    },
};
use serde_json::{Value, json};

const DEFAULT_ROVER_PORT: u16 = 7421;
/// Cached hostname -> IPv4 fallback entries expire after 24 hours.
const HOST_CACHE_TTL_SECS: u64 = 24 * 3_600;

fn now_unix_s() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs())
}

/// Normalize a user-supplied rover address (`host`, `host:7421`, or `http://host:7421`)
/// into a clean `http://host:port` base URL.
pub fn normalize_rover_http(raw: &str) -> Result<String, String> {
    let trimmed = raw.trim().trim_end_matches('/');
    if trimmed.is_empty() {
        return Err("rover address is empty".to_owned());
    }
    let without_scheme = trimmed
        .strip_prefix("http://")
        .or_else(|| trimmed.strip_prefix("https://"))
        .unwrap_or(trimmed);
    let scheme = if trimmed.starts_with("https://") {
        "https://"
    } else {
        "http://"
    };
    let host_part = without_scheme.split('/').next().unwrap_or(without_scheme);
    if host_part.is_empty() {
        return Err(format!("invalid rover address: {raw}"));
    }
    // Append default moused HTTP port if none was given (handling bracketed IPv6).
    let has_port = if let Some(rest) = host_part.strip_prefix('[') {
        rest.contains("]:")
    } else {
        host_part.contains(':')
    };
    if has_port {
        Ok(format!("{scheme}{host_part}"))
    } else {
        Ok(format!("{scheme}{host_part}:{DEFAULT_ROVER_PORT}"))
    }
}

fn default_host_cache_path() -> Option<PathBuf> {
    if let Ok(xdg) = std::env::var("XDG_CACHE_HOME")
        && !xdg.trim().is_empty()
    {
        return Some(PathBuf::from(xdg).join("mouse").join("hosts.json"));
    }
    let home = std::env::var("HOME").ok()?;
    if home.trim().is_empty() {
        return None;
    }
    Some(
        PathBuf::from(home)
            .join(".cache")
            .join("mouse")
            .join("hosts.json"),
    )
}

fn split_http_host_port(url: &str) -> Option<(&str, &str, u16)> {
    let (scheme, rest) = if let Some(r) = url.strip_prefix("https://") {
        ("https://", r)
    } else {
        ("http://", url.strip_prefix("http://")?)
    };
    let authority = rest.split('/').next().unwrap_or(rest);
    if authority.starts_with('[') {
        return None;
    }
    let (host, port_str) = authority.rsplit_once(':')?;
    let port = port_str.parse::<u16>().ok()?;
    Some((scheme, host, port))
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct ResolvedRover {
    pub base_url: String,
    /// `(hostname, ipv4)` captured from live DNS resolution so callers persist the cache
    /// entry only after receiving a verified `moused` HTTP response.
    pub verified_host_ipv4: Option<(String, String)>,
    pub fallback_note: Option<String>,
}

fn load_host_cache_raw(path: &Path) -> BTreeMap<String, Value> {
    fs::read_to_string(path)
        .ok()
        .and_then(|raw| serde_json::from_str(&raw).ok())
        .unwrap_or_default()
}

fn lookup_fresh_cached_ipv4(path: &Path, host: &str, now_s: u64) -> Option<String> {
    let map = load_host_cache_raw(path);
    let entry = map.get(host)?;
    let ipv4 = entry.get("ipv4").and_then(Value::as_str)?;
    let updated_s = entry.get("updated_unix_s").and_then(Value::as_u64)?;
    if now_s.saturating_sub(updated_s) > HOST_CACHE_TTL_SECS {
        return None;
    }
    ipv4.parse::<std::net::Ipv4Addr>().ok()?;
    Some(ipv4.to_owned())
}

fn save_host_cache_entry_at(path: &Path, host: &str, ipv4: &str, now_s: u64) {
    let mut map = load_host_cache_raw(path);
    map.insert(
        host.to_owned(),
        json!({
            "ipv4": ipv4,
            "updated_unix_s": now_s,
        }),
    );
    if let Some(parent) = path.parent() {
        let _ = fs::create_dir_all(parent);
    }
    if let Ok(body) = serde_json::to_string_pretty(&map) {
        let tmp = path.with_extension("json.tmp");
        if fs::write(&tmp, format!("{body}\n")).is_ok() {
            let _ = fs::rename(&tmp, path);
        }
    }
}

/// Persist a resolved hostname -> IPv4 mapping only after a verified `moused` HTTP response.
pub(crate) fn record_verified_rover_host(resolved: &ResolvedRover) {
    if let Some((ref host, ref ipv4)) = resolved.verified_host_ipv4
        && let Some(path) = default_host_cache_path()
    {
        save_host_cache_entry_at(&path, host, ipv4, now_unix_s());
    }
}

/// Resolve a rover HTTP base URL with optional TTL-bounded IPv4 cache fallback.
///
/// - Never writes to the cache on DNS resolution alone; callers must invoke
///   [`record_verified_rover_host`] only after a verified `moused` response.
/// - Only allows cached IPv4 fallback when `allow_cached_fallback` is true (read-only
///   queries). Mutating and actuator commands refuse stale/cached IP fallback when live
///   DNS fails so reassigned DHCP addresses can never receive unintended motion commands.
pub(crate) fn resolve_rover_with_policy(
    raw: &str,
    allow_cached_fallback: bool,
    cache_path: Option<&Path>,
    now_s: u64,
) -> Result<ResolvedRover, String> {
    let url = normalize_rover_http(raw)?;
    let Some((scheme, host, port)) = split_http_host_port(&url) else {
        return Ok(ResolvedRover {
            base_url: url,
            verified_host_ipv4: None,
            fallback_note: None,
        });
    };
    if host.parse::<IpAddr>().is_ok() || host.eq_ignore_ascii_case("localhost") {
        return Ok(ResolvedRover {
            base_url: url,
            verified_host_ipv4: None,
            fallback_note: None,
        });
    }
    if let Ok(addrs) = (host, port).to_socket_addrs()
        && let Some(v4) = addrs
            .filter_map(|a| match a.ip() {
                IpAddr::V4(ip) => Some(ip.to_string()),
                IpAddr::V6(_) => None,
            })
            .next()
    {
        let host_owned = host.to_owned();
        return Ok(ResolvedRover {
            base_url: url,
            verified_host_ipv4: Some((host_owned, v4)),
            fallback_note: None,
        });
    }
    if let Some(p) = cache_path
        && let Some(cached_ip) = lookup_fresh_cached_ipv4(p, host, now_s)
    {
        if allow_cached_fallback {
            let fallback_url = format!("{scheme}{cached_ip}:{port}");
            let note = format!(
                "note: DNS/mDNS lookup for {host} failed; using cached IPv4 {cached_ip} (read-only)"
            );
            return Ok(ResolvedRover {
                base_url: fallback_url,
                verified_host_ipv4: None,
                fallback_note: Some(note),
            });
        }
        return Err(format!(
            "DNS/mDNS lookup for {host} failed; refusing cached IPv4 fallback ({cached_ip}) for mutating/actuator command (verify rover with `mouse doctor` or pass the IPv4 explicitly)"
        ));
    }
    if !allow_cached_fallback {
        return Err(format!(
            "DNS/mDNS lookup for {host} failed; pass an explicit IPv4 address for mutating/actuator commands"
        ));
    }
    Ok(ResolvedRover {
        base_url: url,
        verified_host_ipv4: None,
        fallback_note: None,
    })
}

fn rover_arg_or_env(explicit: Option<String>) -> Result<String, String> {
    explicit
        .or_else(|| std::env::var("MOUSE_ROVER").ok())
        .filter(|s| !s.trim().is_empty())
        .ok_or_else(|| {
            "missing rover address: pass HOST[:7421] or --rover HOST[:7421] (or set MOUSE_ROVER)"
                .to_owned()
        })
}

/// Resolve rover for read-only inspection commands (permits non-expired cached IPv4 fallback).
pub(crate) fn resolve_rover_readonly(explicit: Option<String>) -> Result<ResolvedRover, String> {
    let raw = rover_arg_or_env(explicit)?;
    let cache = default_host_cache_path();
    let resolved = resolve_rover_with_policy(&raw, true, cache.as_deref(), now_unix_s())?;
    if let Some(ref msg) = resolved.fallback_note {
        eprintln!("{msg}");
    }
    Ok(resolved)
}

/// Resolve rover for mutating or actuator commands (requires live resolution or explicit IP;
/// never falls back to a cached IPv4 address).
pub(crate) fn resolve_rover_mutating(explicit: Option<String>) -> Result<String, String> {
    let raw = rover_arg_or_env(explicit)?;
    let cache = default_host_cache_path();
    let resolved = resolve_rover_with_policy(&raw, false, cache.as_deref(), now_unix_s())?;
    Ok(resolved.base_url)
}

/// Format a Unix epoch second as `YYYY-MM-DD HH:MM:SSZ` (pure std, no external deps).
pub fn format_unix_utc(unix_s: u64) -> String {
    let secs = unix_s % 86_400;
    let days = (unix_s / 86_400) as i64;
    let h = secs / 3_600;
    let m = (secs % 3_600) / 60;
    let s = secs % 60;

    // Howard Hinnant's civil-from-days algorithm (days since 1970-01-01).
    let z = days + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1_460 + doe / 36_524 - doe / 146_096) / 365;
    let y = (yoe as i64) + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let mo = if mp < 10 { mp + 3 } else { mp - 9 };
    let yr = if mo <= 2 { y + 1 } else { y };
    format!("{yr:04}-{mo:02}-{d:02} {h:02}:{m:02}:{s:02}Z")
}

fn format_uptime(secs: f64) -> String {
    let total = secs.max(0.0).round() as u64;
    let d = total / 86_400;
    let h = (total % 86_400) / 3_600;
    let m = (total % 3_600) / 60;
    let s = total % 60;
    if d > 0 {
        format!("{d}d{h:02}h{m:02}m")
    } else if h > 0 {
        format!("{h}h{m:02}m")
    } else if m > 0 {
        format!("{m}m{s:02}s")
    } else {
        format!("{s}s")
    }
}

pub fn format_status_report(rover: &str, v: &Value) -> String {
    let mut out = String::new();
    let up = v["uptime_s"].as_f64().map_or("?".into(), format_uptime);
    let src = v["source"].as_str().unwrap_or("?");
    let clients = v["clients"].as_u64().unwrap_or(0);
    let ver = v["version"].as_u64().unwrap_or(0);
    out.push_str(&format!(
        "Mouse @ {rover}  (v{ver}, source={src}, up={up}, clients={clients})\n"
    ));

    let p = &v["power"];
    let samples = p["samples"].as_u64().unwrap_or(0);
    if samples > 0 {
        let volts = p["v_volts"].as_f64().unwrap_or(0.0);
        let ema = p["ema_v"].as_f64().unwrap_or(volts);
        let dv_dt = p["dv_dt_v_per_min"].as_f64().unwrap_or(0.0);
        let level = p["level"].as_str().unwrap_or("?");
        let chg = p["state"].as_str().unwrap_or("?");
        let tether = p["tether_state"].as_str().unwrap_or("?");
        let tsrc = p["tether_source"].as_str().unwrap_or("?");
        let soc = p["soc_pct"].as_f64();
        let rem_wh = p["remaining_wh"].as_f64();
        let rem_min = p["remaining_minutes"].as_f64();
        let rem_low_min = p["remaining_to_low_minutes"].as_f64();
        let cal = p["soc_calibrated"].as_bool().unwrap_or(false);
        if let Some(pct) = soc {
            let filled = ((pct / 10.0).round() as usize).clamp(0, 10);
            let bar: String = (0..10)
                .map(|idx| if idx < filled { '█' } else { '░' })
                .collect();
            let fmt_mins = |m: f64| {
                let tot = m.max(0.0).round() as u64;
                if tot >= 60 {
                    format!("{}h{:02}m", tot / 60, tot % 60)
                } else {
                    format!("{tot}m")
                }
            };
            let rt_str = if chg == "charging" || chg == "full" {
                chg.to_owned()
            } else if let (Some(ml), Some(mc)) = (rem_low_min, rem_min) {
                format!("~{} to low ({} cutoff)", fmt_mins(ml), fmt_mins(mc))
            } else if let Some(m) = rem_min {
                format!("~{} left", fmt_mins(m))
            } else {
                "n/a".to_owned()
            };
            let wh_str = rem_wh.map_or(String::new(), |w| format!(" · ~{w:.1}Wh"));
            let tag = if cal { "" } else { " (est.)" };
            out.push_str(&format!(
                "  Battery: [{bar}] {pct:3.0}%  {rt_str}{wh_str}{tag}\n"
            ));
        }
        out.push_str(&format!(
            "  Power:   {volts:.2}V (ema {ema:.2}V, {dv_dt:+.3} V/min)  level={level}  charging_est={chg}  tether={tether} ({tsrc})\n"
        ));
        let cur = v["esp32"]["current_a"].as_f64();
        let w = v["esp32"]["power_w"].as_f64();
        let dur = p["cycle_duration_s"].as_u64().unwrap_or(0);
        let start_v = p["cycle_start_v"].as_f64().unwrap_or(volts);
        let wh = p["cycle_wh"].as_f64().unwrap_or(0.0);
        let load_str = match (cur, w) {
            (Some(a), Some(pw)) => format!("{a:.2}A / {pw:.2}W (5V-bus INA219)"),
            _ => "n/a".to_owned(),
        };
        out.push_str(&format!(
            "  Load:    {load_str}  cycle={} ({start_v:.2}V -> {volts:.2}V, {wh:.2}Wh)\n",
            format_uptime(dur as f64)
        ));
    } else {
        out.push_str("  Power:   waiting for telemetry\n");
    }

    let scans = v["scans_total"].as_u64().unwrap_or(0);
    let crc = v["crc_errors_total"].as_u64().unwrap_or(0);
    let tel = v["telemetry_total"].as_u64().unwrap_or(0);
    let esp = &v["esp32"];
    let fw = esp["fw"]
        .as_u64()
        .map_or("stock".to_owned(), |n| format!("v{n}"));
    let dt = esp["ctrl_max_dt_us"]
        .as_u64()
        .map_or(String::new(), |d| format!("  dt={d}us"));
    let miss = esp["ctrl_missed_deadlines"]
        .as_u64()
        .map_or(String::new(), |m| format!("(miss={m})"));
    let esp_ms = esp["esp32_ms"]
        .as_u64()
        .map_or(String::new(), |ms| format!("  esp_ms={ms}"));
    let esp_seq = esp["esp32_seq"]
        .as_u64()
        .map_or(String::new(), |sq| format!(" seq={sq}"));
    out.push_str(&format!(
        "  Sensors: scans={scans} (crc={crc})  tel={tel}  esp32={fw}{dt}{miss}{esp_ms}{esp_seq}\n"
    ));

    let mot = &v["motion"];
    let mode = mot["mode"].as_str().unwrap_or("?");
    let enabled = mot["motion_enabled"].as_bool().unwrap_or(false);
    let camera = match mouse_vlm::client::camera_mount_from_status(v) {
        Some(mouse_sim::rig::CameraMount::Fixed) => "camera=fixed front".to_owned(),
        Some(mouse_sim::rig::CameraMount::PanTilt) => {
            match (
                mot["gimbal"]["pan_deg"].as_f64(),
                mot["gimbal"]["tilt_deg"].as_f64(),
            ) {
                (Some(pan), Some(tilt)) => format!("gimbal=(pan={pan:+.1}°, tilt={tilt:+.1}°)"),
                _ => "gimbal=unknown".to_owned(),
            }
        }
        None => "camera=unknown".to_owned(),
    };
    let clr = mot["lidar"]["forward_clearance_m"]
        .as_f64()
        .map_or("n/a".to_owned(), |c| format!("{c:.2}m"));
    out.push_str(&format!(
        "  Motion:  mode={mode}  enabled={enabled}  {camera}  fwd_clr={clr}\n"
    ));
    if let Some(rem_wps) = mot["path_waypoints_remaining"].as_u64() {
        let tot_wps = mot["path_waypoints_total"].as_u64().unwrap_or(rem_wps);
        let seg = mot["path_active_segment"].as_u64().unwrap_or(0);
        let rem_m = mot["path_remaining_m"].as_f64().unwrap_or(0.0);
        let splices = mot["path_splices"].as_u64().unwrap_or(0);
        let lease = mot["path_lease_remaining_ms"]
            .as_u64()
            .map_or("none".to_owned(), |ms| format!("{ms}ms"));
        out.push_str(&format!(
            "  Queue:   seg={seg}/{tot_wps}  rem={rem_wps}wp ({rem_m:.2}m)  splices={splices}  lease={lease}\n"
        ));
    }
    if let Some(fault) = v["motion"]["motion_fault"].as_object() {
        let detail = fault
            .get("detail")
            .and_then(Value::as_str)
            .unwrap_or("latched motion fault");
        out.push_str(&format!("  Fault:   LATCHED ({detail})\n"));
    } else if let Some(events) = v["motion"]["recent_effectiveness_events"].as_array()
        && let Some(last) = events.last()
    {
        let kind = last["kind"].as_str().unwrap_or("?");
        let action = last["action"].as_str().unwrap_or("?");
        let delay = last["detection_delay_ms"].as_u64().unwrap_or(0);
        out.push_str(&format!(
            "  Monitor: {} recent (latest: {kind}, {action}, delay={delay}ms)\n",
            events.len()
        ));
    }

    let host = &v["host"];
    if host.is_object() {
        let cpu = host["cpu_usage_ratio"].as_f64().unwrap_or(0.0) * 100.0;
        let mem_used = host["mem_used_bytes"].as_f64().unwrap_or(0.0) / (1024.0 * 1024.0);
        let mem_tot = host["mem_total_bytes"].as_f64().unwrap_or(0.0) / (1024.0 * 1024.0);
        let temp = host["cpu_temp_c"]
            .as_f64()
            .map_or("n/a".to_owned(), |t| format!("{t:.1}C"));
        let wifi = host["wifi"]
            .as_array()
            .and_then(|arr| arr.first())
            .map(|w| {
                format!(
                    "{} {:.0}dBm",
                    w["iface"].as_str().unwrap_or("wifi"),
                    w["signal_dbm"].as_f64().unwrap_or(0.0)
                )
            })
            .unwrap_or_else(|| "n/a".to_owned());
        let ip_str = host["ipv4"]
            .as_str()
            .map_or(String::new(), |ip| format!("  ip={ip}"));
        let disk_str = host["disk"]["used_ratio"]
            .as_f64()
            .map_or(String::new(), |r| format!("  disk={:.0}%", r * 100.0));
        let freq_str = host["cpu_freq_mhz"].as_f64().map_or(String::new(), |mhz| {
            let max_pct = host["cpu_max_freq_ratio"]
                .as_f64()
                .map_or(String::new(), |r| format!(" ({:.0}% max)", r * 100.0));
            format!("  freq={mhz:.0}MHz{max_pct}")
        });
        let fan_str = host["fan"]["rpm"]
            .as_u64()
            .map_or(String::new(), |rpm| format!("  fan={rpm}rpm"));
        let pmic_str = host["pmic_power"]["total_watts"]
            .as_f64()
            .map_or(String::new(), |w| format!("  pmic={w:.2}W"));
        let throttle_str = host["throttled"]["raw"]
            .as_u64()
            .filter(|&raw| raw != 0)
            .map_or(String::new(), |raw| format!("  THROTTLED=0x{raw:x}"));
        out.push_str(&format!(
            "  Host:    cpu={cpu:.1}%  ram={mem_used:.0}/{mem_tot:.0}MiB  temp={temp}{freq_str}{fan_str}{pmic_str}  wifi={wifi}{ip_str}{disk_str}{throttle_str}\n"
        ));
    }

    if let Some(sb) = v["standby"].as_object() {
        out.push_str(&format!("  Standby: {}\n", format_standby_summary(sb)));
    }

    if let Some(events) = v["recent_power_events"].as_array()
        && !events.is_empty()
    {
        out.push_str("  Recent power events:\n");
        for ev in events.iter().rev().take(5) {
            let ts = ev["unix_s"].as_u64().map_or("?".into(), format_unix_utc);
            let kind = ev["kind"].as_str().unwrap_or("?");
            let detail = ev["detail"].as_str().unwrap_or("");
            out.push_str(&format!("    {ts}  {kind}: {detail}\n"));
        }
    }
    out
}

pub fn format_doctor_report(rover: &str, v: &Value) -> String {
    let mut out = String::new();
    let healthy = v["healthy"].as_bool().unwrap_or(false);
    let src = v["source"].as_str().unwrap_or("?");
    let verdict = if healthy { "HEALTHY" } else { "UNHEALTHY" };
    out.push_str(&format!(
        "Mouse Doctor @ {rover}  [{verdict}] (source={src})\n"
    ));
    if let Some(checks) = v["checks"].as_array() {
        for chk in checks {
            let tag = match chk["status"].as_str().unwrap_or("?") {
                "ok" => " OK ",
                "warn" => "WARN",
                "err" => "ERR ",
                _ => " ?? ",
            };
            let sub = chk["subsystem"].as_str().unwrap_or("?");
            let summary = chk["summary"].as_str().unwrap_or("");
            out.push_str(&format!("  [{tag}] {sub:<9} {summary}\n"));
        }
    }
    if let Some(warns) = v["warnings"].as_array()
        && !warns.is_empty()
    {
        out.push_str(&format!("  Warnings: {}\n", warns.len()));
    }
    if let Some(errs) = v["errors"].as_array()
        && !errs.is_empty()
    {
        out.push_str(&format!("  Errors:   {}\n", errs.len()));
    }
    out
}

pub fn run_doctor(args: &[String]) -> Result<(), String> {
    let mut rover_arg: Option<String> = None;
    let mut as_json = false;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--rover" => {
                i += 1;
                rover_arg = Some(
                    args.get(i)
                        .filter(|s| !s.is_empty())
                        .cloned()
                        .ok_or("--rover requires HOST[:7421]")?,
                );
            }
            "--json" => as_json = true,
            "-h" | "--help" => {
                println!("Usage: mouse doctor [HOST[:7421]] [--rover HOST[:7421]] [--json]");
                return Ok(());
            }
            other if !other.starts_with('-') && rover_arg.is_none() => {
                rover_arg = Some(other.to_owned());
            }
            other => return Err(format!("unknown doctor option: {other}")),
        }
        i += 1;
    }

    let resolved = resolve_rover_readonly(rover_arg)?;
    let rover = &resolved.base_url;
    let devices = rover_get_json(rover, "/devices", Duration::from_secs(5))?;
    if devices.get("healthy").is_some() {
        record_verified_rover_host(&resolved);
    }
    if as_json {
        println!(
            "{}",
            serde_json::to_string_pretty(&devices).map_err(|e| e.to_string())?
        );
    } else {
        print!("{}", format_doctor_report(rover, &devices));
    }
    if !devices["healthy"].as_bool().unwrap_or(false) {
        return Err("mouse doctor found one or more errors".to_owned());
    }
    Ok(())
}

fn format_standby_summary(sb: &serde_json::Map<String, Value>) -> String {
    let mode = sb.get("mode").and_then(Value::as_str).unwrap_or("active");
    let vbus_off = sb
        .get("usb_vbus_off")
        .and_then(Value::as_bool)
        .unwrap_or(false);
    let ports = sb
        .get("usb_ports_controlled")
        .and_then(Value::as_u64)
        .unwrap_or(0);
    let timeout = sb
        .get("idle_standby_secs")
        .and_then(Value::as_u64)
        .unwrap_or(0);
    let entries = sb.get("entries_total").and_then(Value::as_u64).unwrap_or(0);
    let reason = sb
        .get("last_reason")
        .and_then(Value::as_str)
        .map_or_else(String::new, |r| format!("  reason={r}"));
    if mode == "standby" {
        let dur = sb
            .get("standby_for_s")
            .and_then(Value::as_f64)
            .map_or_else(|| "?".to_owned(), format_uptime);
        let usb = if vbus_off {
            format!("USB VBUS off ({ports} ports)")
        } else {
            "software pause".to_owned()
        };
        format!("STANDBY for {dur} ({usb}, entries={entries}){reason}")
    } else {
        let timer = if timeout == 0 {
            "auto=off".to_owned()
        } else if let Some(rem) = sb.get("idle_remaining_s").and_then(Value::as_f64) {
            format!("auto in {} (timeout={}s)", format_uptime(rem), timeout)
        } else {
            format!("busy (timeout={}s)", timeout)
        };
        let usb = if ports > 0 {
            format!(", {ports} USB ports armed")
        } else {
            String::new()
        };
        format!("active ({timer}{usb}, entries={entries}){reason}")
    }
}

pub fn run_standby(args: &[String]) -> Result<(), String> {
    let mut rover: Option<String> = None;
    let mut action: Option<String> = None;
    let mut as_json = false;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--rover" => {
                i += 1;
                rover = Some(
                    args.get(i)
                        .filter(|s| !s.is_empty())
                        .cloned()
                        .ok_or("--rover requires HOST[:7421]")?,
                );
            }
            "--json" => as_json = true,
            "-h" | "--help" => {
                println!(
                    "Usage: mouse standby [on|off|status] [HOST[:7421]] [--rover HOST[:7421]] [--json]"
                );
                return Ok(());
            }
            tok @ ("on" | "off" | "status" | "enter" | "wake") if action.is_none() => {
                action = Some(tok.to_owned());
            }
            other if !other.starts_with('-') && rover.is_none() => rover = Some(other.to_owned()),
            other if !other.starts_with('-') && action.is_none() => action = Some(other.to_owned()),
            other => return Err(format!("unknown standby option: {other}")),
        }
        i += 1;
    }

    let mode = action.as_deref().unwrap_or("status");
    match mode {
        "status" => {
            let resolved = resolve_rover_readonly(rover)?;
            let rover_http = &resolved.base_url;
            let val = rover_get_json(rover_http, "/status", Duration::from_secs(3))?;
            if val.get("version").is_some() {
                record_verified_rover_host(&resolved);
            }
            let sb = &val["standby"];
            if as_json {
                println!(
                    "{}",
                    serde_json::to_string_pretty(sb).map_err(|e| e.to_string())?
                );
            } else if let Some(obj) = sb.as_object() {
                println!("Mouse @ {rover_http}  {}", format_standby_summary(obj));
            } else {
                println!("Mouse @ {rover_http}  standby not reported by daemon");
            }
            Ok(())
        }
        "on" | "enter" | "off" | "wake" => {
            let enabled = matches!(mode, "on" | "enter");
            let rover_http = resolve_rover_mutating(rover)?;
            let (code, resp) = rover_post_json(
                &rover_http,
                "/standby",
                &json!({ "enabled": enabled }),
                Duration::from_secs(5),
            )?;
            if code != 200 {
                let err = resp["error"]
                    .as_str()
                    .map_or_else(|| format!("HTTP {code}: {resp}"), ToOwned::to_owned);
                return Err(err);
            }
            if as_json {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&resp).map_err(|e| e.to_string())?
                );
            } else if let Some(obj) = resp["standby"].as_object() {
                println!("Mouse @ {rover_http}  {}", format_standby_summary(obj));
            } else {
                println!(
                    "Mouse @ {rover_http}  standby {}",
                    if enabled { "enabled" } else { "disabled" }
                );
            }
            Ok(())
        }
        other => Err(format!(
            "invalid standby action '{other}': expected on, off, or status"
        )),
    }
}

pub fn run_wake(args: &[String]) -> Result<(), String> {
    let mut rover: Option<String> = None;
    let mut as_json = false;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--rover" => {
                i += 1;
                rover = Some(
                    args.get(i)
                        .filter(|s| !s.is_empty())
                        .cloned()
                        .ok_or("--rover requires HOST[:7421]")?,
                );
            }
            "--json" => as_json = true,
            "-h" | "--help" => {
                println!("Usage: mouse wake [HOST[:7421]] [--rover HOST[:7421]] [--json]");
                return Ok(());
            }
            other if !other.starts_with('-') && rover.is_none() => rover = Some(other.to_owned()),
            other => return Err(format!("unknown wake option: {other}")),
        }
        i += 1;
    }

    let rover_http = resolve_rover_mutating(rover)?;
    let (code, resp) = rover_post_json(&rover_http, "/wake", &json!({}), Duration::from_secs(5))?;
    if code != 200 {
        let err = resp["error"]
            .as_str()
            .map_or_else(|| format!("HTTP {code}: {resp}"), ToOwned::to_owned);
        return Err(err);
    }
    if as_json {
        println!(
            "{}",
            serde_json::to_string_pretty(&resp).map_err(|e| e.to_string())?
        );
    } else if let Some(obj) = resp["standby"].as_object() {
        let tag = if resp["woke"].as_bool() == Some(true) {
            "woke -> "
        } else {
            ""
        };
        println!("Mouse @ {rover_http}  {tag}{}", format_standby_summary(obj));
    } else {
        println!("Mouse @ {rover_http}  awake");
    }
    Ok(())
}

pub fn run_status(args: &[String]) -> Result<(), String> {
    let mut rover: Option<String> = None;
    let mut as_json = false;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--rover" => {
                i += 1;
                rover = Some(
                    args.get(i)
                        .filter(|s| !s.is_empty())
                        .cloned()
                        .ok_or("--rover requires HOST[:7421]")?,
                );
            }
            "--json" => as_json = true,
            other if !other.starts_with('-') && rover.is_none() => rover = Some(other.to_owned()),
            other => return Err(format!("unknown status option: {other}")),
        }
        i += 1;
    }

    let resolved = resolve_rover_readonly(rover)?;
    let rover_http = &resolved.base_url;
    let val = rover_get_json(rover_http, "/status", Duration::from_secs(3))?;
    if val.get("version").is_some() {
        record_verified_rover_host(&resolved);
    }
    if as_json {
        println!(
            "{}",
            serde_json::to_string_pretty(&val).map_err(|e| e.to_string())?
        );
    } else {
        print!("{}", format_status_report(rover_http, &val));
        if let Ok(m) = rover_get_json(rover_http, "/map", Duration::from_secs(2))
            && m["ok"].as_bool() == Some(true)
        {
            let x = m["pose"]["x_m"].as_f64().unwrap_or(0.0);
            let y = m["pose"]["y_m"].as_f64().unwrap_or(0.0);
            let hdg = m["pose"]["heading_deg"].as_f64().unwrap_or(0.0);
            let free = m["known_free_m2"].as_f64().unwrap_or(0.0);
            let rev = m["revision"].as_u64().unwrap_or(0);
            let lms = m["landmarks"].as_array().map_or(0, Vec::len);
            println!(
                "  Map:     pose=({x:+.2}m, {y:+.2}m, {hdg:.1}°)  free={free:.2}m²  rev={rev}  landmarks={lms}"
            );
        }
    }
    Ok(())
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum LogKind {
    Daemon,
    Power,
    Chat,
}

impl LogKind {
    fn as_str(self) -> &'static str {
        match self {
            Self::Daemon => "daemon",
            Self::Power => "power",
            Self::Chat => "chat",
        }
    }
}

fn format_log_entry(kind: LogKind, entry: &Value) -> String {
    let seq = entry["seq"].as_u64().unwrap_or(0);
    let ts = entry["unix_s"].as_u64().map_or("?".into(), format_unix_utc);
    match kind {
        LogKind::Daemon => {
            let lvl = entry["level"].as_str().unwrap_or("info").to_uppercase();
            let sub = entry["subsystem"].as_str().unwrap_or("?");
            let msg = entry["message"].as_str().unwrap_or("");
            format!("{ts} #{seq} [{lvl}][{sub}] {msg}")
        }
        LogKind::Power => {
            let k = entry["kind"].as_str().unwrap_or("?");
            let v = entry["v_volts"].as_f64().unwrap_or(0.0);
            let detail = entry["detail"].as_str().unwrap_or("");
            format!("{ts} #{seq} {k:<17} {v:.2}V  {detail}")
        }
        LogKind::Chat => {
            let src = entry["source"].as_str().unwrap_or("?");
            let model = entry["model"].as_str().unwrap_or("?");
            let ms = entry["latency_ms"]
                .as_u64()
                .map_or(String::new(), |m| format!(", {m} ms"));
            let q = entry["mission"].as_str().unwrap_or("");
            let ans = entry["answer"].as_str();
            let scene = entry["scene_summary"].as_str();
            let mut s = format!("{ts} #{seq} [{src}] ({model}{ms})\n  Q: {q}");
            if let Some(a) = ans {
                s.push_str(&format!("\n  A: {a}"));
            }
            if let Some(sc) = scene
                && !sc.is_empty()
                && ans != Some(sc)
            {
                s.push_str(&format!("\n  Scene: {sc}"));
            }
            if let Some(b) = entry["suggested_bearing_deg"].as_f64() {
                s.push_str(&format!("\n  Bearing: {b:+.0}°"));
            }
            s
        }
    }
}

fn fetch_and_print_logs(
    rover_http: &str,
    kind: LogKind,
    limit: usize,
    since: Option<u64>,
    as_json: bool,
) -> Result<Option<u64>, String> {
    let mut path = format!("/logs?kind={}&limit={limit}", kind.as_str());
    if let Some(seq) = since {
        path.push_str(&format!("&since={seq}"));
    }
    let val = rover_get_json(rover_http, &path, Duration::from_secs(3))?;
    let entries = val["entries"].as_array().cloned().unwrap_or_default();
    let mut max_seq = since;
    for entry in &entries {
        if let Some(s) = entry["seq"].as_u64() {
            max_seq = Some(max_seq.map_or(s, |prev| prev.max(s)));
        }
        if as_json {
            println!(
                "{}",
                serde_json::to_string(entry).map_err(|e| e.to_string())?
            );
        } else {
            println!("{}", format_log_entry(kind, entry));
        }
    }
    if entries.is_empty() && since.is_none() && !as_json {
        println!("(no {} entries recorded yet)", kind.as_str());
    }
    Ok(max_seq)
}

pub fn run_logs(args: &[String]) -> Result<(), String> {
    let mut rover: Option<String> = None;
    let mut kind = LogKind::Daemon;
    let mut limit = 30usize;
    let mut follow = false;
    let mut as_json = false;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--rover" => {
                i += 1;
                rover = Some(
                    args.get(i)
                        .filter(|s| !s.is_empty())
                        .cloned()
                        .ok_or("--rover requires HOST[:7421]")?,
                );
            }
            "--daemon" => kind = LogKind::Daemon,
            "--power" => kind = LogKind::Power,
            "--chat" => kind = LogKind::Chat,
            "--follow" | "-f" => follow = true,
            "--json" => as_json = true,
            "--lines" | "-n" => {
                i += 1;
                let raw = args.get(i).ok_or("--lines requires a positive integer")?;
                limit = raw
                    .parse::<usize>()
                    .ok()
                    .filter(|&n| n >= 1)
                    .ok_or("--lines requires a positive integer")?;
            }
            other if !other.starts_with('-') && rover.is_none() => rover = Some(other.to_owned()),
            other => return Err(format!("unknown logs option: {other}")),
        }
        i += 1;
    }

    let resolved = resolve_rover_readonly(rover)?;
    let rover_http = &resolved.base_url;
    let mut cursor = fetch_and_print_logs(rover_http, kind, limit, None, as_json)?;
    record_verified_rover_host(&resolved);
    if follow {
        loop {
            thread::sleep(Duration::from_millis(500));
            match fetch_and_print_logs(rover_http, kind, 100, cursor, as_json) {
                Ok(next) => cursor = next,
                Err(err) => {
                    eprintln!("[logs] poll warning: {err}");
                    thread::sleep(Duration::from_secs(1));
                }
            }
        }
    }
    Ok(())
}

fn ask_attach_vlm(
    rover_http: &str,
    endpoint: &VlmEndpoint,
    mission: &str,
    panorama: bool,
) -> Result<(), String> {
    let clr = fetch_rover_clearance(rover_http);
    let vitals = fetch_rover_vitals(rover_http);
    let frames = if panorama {
        println!("Sweeping gimbal (-60° / 0° / +60°) & querying VLM...");
        capture_gimbal_panorama(rover_http, &DEFAULT_PANORAMA_VIEWS)?
    } else {
        let (_, bytes) = fetch_rover_snapshot(rover_http)?;
        vec![VlmFrame {
            label: "current".to_owned(),
            pan_deg: vitals
                .as_ref()
                .and_then(|v| v.gimbal_pan_deg)
                .unwrap_or(0.0),
            tilt_deg: vitals
                .as_ref()
                .and_then(|v| v.gimbal_tilt_deg)
                .unwrap_or(0.0),
            jpeg_bytes: bytes,
        }]
    };
    let req = VlmAdvisorRequest {
        map_revision: 0,
        mission: mission.to_owned(),
        pose: Pose::default(),
        forward_clearance_m: clr,
        vitals: vitals.clone(),
        candidates: Vec::new(),
        frames,
    };
    let dec = request_advice(endpoint, &req)?;
    let _ = post_rover_chat(rover_http, "attach", mission, vitals.as_ref(), &dec);

    println!(
        "\n[{} · {} ms · {:.0}%]",
        dec.model,
        dec.latency_ms,
        dec.confidence * 100.0
    );
    if let Some(ans) = &dec.answer {
        println!("  Answer:    {ans}");
    }
    println!("  Scene:     {}", dec.scene_summary);
    if !dec.landmarks.is_empty() {
        println!("  Landmarks: {}", dec.landmarks.join(", "));
    }
    if let Some(b) = dec.suggested_bearing_deg {
        println!("  Bearing:   {b:+.0}°");
    }
    if !dec.reason.is_empty() {
        println!("  Reason:    {}", dec.reason);
    }
    println!();
    Ok(())
}

pub fn run_attach(args: &[String]) -> Result<(), String> {
    let mut rover: Option<String> = None;
    let mut vlm_url = std::env::var("MOUSE_VLM_URL").ok();
    let mut vlm_model = std::env::var("MOUSE_VLM_MODEL").ok();
    let mut api_key = std::env::var("MOUSE_VLM_API_KEY").ok();

    let mut i = 0;
    while i < args.len() {
        let flag = args[i].as_str();
        let next_val = |idx: &mut usize| -> Result<String, String> {
            *idx += 1;
            args.get(*idx)
                .filter(|v| !v.is_empty())
                .cloned()
                .ok_or_else(|| format!("{flag} requires a value"))
        };
        match flag {
            "--rover" => rover = Some(next_val(&mut i)?),
            "--vlm-url" => vlm_url = Some(next_val(&mut i)?),
            "--vlm-model" => vlm_model = Some(next_val(&mut i)?),
            "--api-key" => api_key = Some(next_val(&mut i)?),
            other if !other.starts_with('-') && rover.is_none() => rover = Some(other.to_owned()),
            other => return Err(format!("unknown attach option: {other}")),
        }
        i += 1;
    }

    let rover_http = resolve_rover_mutating(rover)?;
    let endpoint = vlm_url
        .filter(|s| !s.trim().is_empty())
        .map(|base_url| VlmEndpoint {
            base_url,
            model: vlm_model.filter(|s| !s.trim().is_empty()),
            api_key: api_key.filter(|s| !s.trim().is_empty()),
            session_id: std::env::var("MOUSE_VLM_SESSION_ID").ok(),
        });

    let status = rover_get_json(&rover_http, "/status", Duration::from_secs(3))?;
    print!("{}", format_status_report(&rover_http, &status));
    if let Ok(chat) = rover_get_json(&rover_http, "/chat?limit=3", Duration::from_secs(2))
        && let Some(entries) = chat["entries"].as_array()
        && !entries.is_empty()
    {
        println!("\nRecent chat history:");
        for e in entries {
            println!("{}", format_log_entry(LogKind::Chat, e));
        }
    }
    println!(
        "\nAttached. Type a question to ask Mouse (needs --vlm-url or MOUSE_VLM_URL), or /help for commands."
    );

    let stdin = io::stdin();
    let mut reader = stdin.lock();
    let mut stdout = io::stdout();
    let mut raw = String::new();
    loop {
        print!("mouse> ");
        let _ = stdout.flush();
        raw.clear();
        let Ok(n) = reader.read_line(&mut raw) else {
            break;
        };
        if n == 0 {
            println!();
            break;
        }
        let line = raw.trim();
        if line.is_empty() {
            continue;
        }
        if line == "/quit" || line == "/exit" {
            break;
        }
        if line == "/help" {
            println!(
                "Commands:
  /status                              Refresh live rover vitals & telemetry
  /sectors                             Show 360° 15°-bin LiDAR clearances
  /map [--ascii]                       Show Pi live SLAM pose, coverage & landmarks
  /viewpoints [geometry|nearest]       Show ranked frontier viewpoints & paths
  /landmarks                           List pinned semantic & low-obstacle landmarks
  /pin NAME DX DY [--low]              Pin rover-local landmark (+DX fwd, +DY right)
  /unpin NAME                          Remove a pinned landmark
  /go <forward:M|pivot:DEG|waypoint:DX,DY|path:DX,DY;...>
                                       Execute bounded move/path and wait for rest
  /logs [N]                            Show last N daemon log lines (default 20)
  /power [N]                           Show last N power events (default 15)
  /chat [N]                            Show last N saved VLM chat turns (default 10)
  /look PAN TILT                       Move gimbal (waits calibrated settle time)
  /center                              Center gimbal to (0°, 0°)
  /tether connected|disconnected|unknown
                                       Set physical charger tether state
  /standby [on|off|status]             Enter/exit or inspect low-power standby
  /wake                                Wake rover from low-power standby
  /stop                                Send immediate POST /stop
  /pano <question>                     3-view gimbal panorama + VLM question
  /quit                                Detach
  <any text>                           Capture current view + vitals and ask VLM"
            );
            continue;
        }
        if line == "/sectors" {
            match rover_get_json(&rover_http, "/lidar/sectors", Duration::from_secs(3)) {
                Ok(v) => print!("{}", format_sectors_report(&v)),
                Err(e) => eprintln!("error: {e}"),
            }
            continue;
        }
        if let Some(rest) = line.strip_prefix("/map") {
            let ascii = rest.trim() == "--ascii" || rest.trim() == "ascii";
            let path = if ascii { "/map?cells=1" } else { "/map" };
            match rover_get_json(&rover_http, path, Duration::from_secs(4)) {
                Ok(v) => print!("{}", format_map_report(&v, ascii)),
                Err(e) => eprintln!("error: {e}"),
            }
            continue;
        }
        if let Some(rest) = line.strip_prefix("/viewpoints") {
            let policy = if rest.trim().eq_ignore_ascii_case("nearest") {
                "nearest"
            } else {
                "geometry"
            };
            match rover_get_json(
                &rover_http,
                &format!("/viewpoints?policy={policy}"),
                Duration::from_secs(4),
            ) {
                Ok(v) => print!("{}", format_viewpoints_report(&v)),
                Err(e) => eprintln!("error: {e}"),
            }
            continue;
        }
        if line == "/landmarks" {
            match rover_get_json(&rover_http, "/landmarks", Duration::from_secs(3)) {
                Ok(v) => print!("{}", format_landmarks_report(&v)),
                Err(e) => eprintln!("error: {e}"),
            }
            continue;
        }
        if let Some(rest) = line.strip_prefix("/pin") {
            let parts: Vec<&str> = rest.split_whitespace().collect();
            if parts.len() < 3 {
                eprintln!("usage: /pin NAME DX_M DY_M [--low]");
                continue;
            }
            let (Ok(dx), Ok(dy)) = (parts[1].parse::<f64>(), parts[2].parse::<f64>()) else {
                eprintln!("usage: /pin NAME DX_M DY_M [--low]");
                continue;
            };
            let low = parts[3..]
                .iter()
                .any(|&p| p == "--low" || p == "--low-obstacle");
            let payload = json!({
                "name": parts[0],
                "dx_m": dx,
                "dy_m": dy,
                "kind": if low { "low_obstacle" } else { "landmark" },
                "low_obstacle": low,
            });
            match rover_post_json(&rover_http, "/landmarks", &payload, Duration::from_secs(3)) {
                Ok((200, v)) => println!("Pinned: {}", format_landmark_line(&v["landmark"])),
                Ok((code, v)) => eprintln!("pin error (HTTP {code}): {v}"),
                Err(e) => eprintln!("error: {e}"),
            }
            continue;
        }
        if let Some(rest) = line.strip_prefix("/unpin") {
            let name = rest.trim();
            if name.is_empty() {
                eprintln!("usage: /unpin NAME");
                continue;
            }
            match rover_delete_json(
                &rover_http,
                &format!("/landmarks?name={}", url_encode_component(name)),
                Duration::from_secs(3),
            ) {
                Ok((200, v)) => {
                    println!(
                        "Removed {} landmark(s).",
                        v["removed"].as_u64().unwrap_or(0)
                    );
                }
                Ok((code, v)) => eprintln!("unpin error (HTTP {code}): {v}"),
                Err(e) => eprintln!("error: {e}"),
            }
            continue;
        }
        if let Some(rest) = line.strip_prefix("/go") {
            let spec = rest.trim();
            if spec.is_empty() {
                eprintln!("usage: /go <forward:M|pivot:DEG|waypoint:DX,DY|path:DX,DY;...>");
                continue;
            }
            match execute_go(&rover_http, spec, true) {
                Ok(v) => print!("{}", format_go_result(&v)),
                Err(e) => eprintln!("error: {e}"),
            }
            continue;
        }
        if line == "/status" {
            match rover_get_json(&rover_http, "/status", Duration::from_secs(3)) {
                Ok(v) => print!("{}", format_status_report(&rover_http, &v)),
                Err(e) => eprintln!("error: {e}"),
            }
            continue;
        }
        if let Some(rest) = line.strip_prefix("/logs") {
            let n = rest.trim().parse::<usize>().unwrap_or(20).max(1);
            if let Err(e) = fetch_and_print_logs(&rover_http, LogKind::Daemon, n, None, false) {
                eprintln!("error: {e}");
            }
            continue;
        }
        if let Some(rest) = line.strip_prefix("/power") {
            let n = rest.trim().parse::<usize>().unwrap_or(15).max(1);
            if let Err(e) = fetch_and_print_logs(&rover_http, LogKind::Power, n, None, false) {
                eprintln!("error: {e}");
            }
            continue;
        }
        if let Some(rest) = line.strip_prefix("/chat") {
            let n = rest.trim().parse::<usize>().unwrap_or(10).max(1);
            if let Err(e) = fetch_and_print_logs(&rover_http, LogKind::Chat, n, None, false) {
                eprintln!("error: {e}");
            }
            continue;
        }
        if (line == "/center" || line.starts_with("/look"))
            && let Err(error) = mouse_vlm::client::require_gimbal(&rover_http)
        {
            eprintln!("{error}");
            continue;
        }
        if line == "/center" {
            match rover_post_json(
                &rover_http,
                "/gimbal",
                &json!({"center": true}),
                Duration::from_secs(3),
            ) {
                Ok((200, v)) => {
                    if let Some(ms) = v["estimated_settle_ms"].as_u64() {
                        thread::sleep(Duration::from_millis(ms));
                        println!("Gimbal centered (settled {ms}ms).");
                    } else {
                        println!("Gimbal centered.");
                    }
                }
                Ok((code, v)) => eprintln!("gimbal error (HTTP {code}): {v}"),
                Err(e) => eprintln!("error: {e}"),
            }
            continue;
        }
        if let Some(rest) = line.strip_prefix("/look") {
            let nums: Vec<f64> = rest
                .split_whitespace()
                .filter_map(|s| s.parse::<f64>().ok())
                .collect();
            if nums.len() != 2 {
                eprintln!("usage: /look PAN_DEG TILT_DEG");
                continue;
            }
            match rover_post_json(
                &rover_http,
                "/gimbal",
                &json!({"pan_deg": nums[0], "tilt_deg": nums[1]}),
                Duration::from_secs(3),
            ) {
                Ok((200, v)) => {
                    if let Some(ms) = v["estimated_settle_ms"].as_u64() {
                        thread::sleep(Duration::from_millis(ms));
                        println!(
                            "Gimbal -> pan={:+.1}° tilt={:+.1}° (settled {ms}ms)",
                            nums[0], nums[1]
                        );
                    } else {
                        println!("Gimbal -> pan={:+.1}° tilt={:+.1}°", nums[0], nums[1]);
                    }
                }
                Ok((code, v)) => eprintln!("gimbal error (HTTP {code}): {v}"),
                Err(e) => eprintln!("error: {e}"),
            }
            continue;
        }
        if let Some(rest) = line.strip_prefix("/tether") {
            let state = rest.trim();
            if !matches!(state, "connected" | "disconnected" | "unknown") {
                eprintln!("usage: /tether connected|disconnected|unknown");
                continue;
            }
            match rover_post_json(
                &rover_http,
                "/tether",
                &json!({"state": state}),
                Duration::from_secs(3),
            ) {
                Ok((200, _)) => println!("Tether state set to {state} (operator)."),
                Ok((code, v)) => eprintln!("tether error (HTTP {code}): {v}"),
                Err(e) => eprintln!("error: {e}"),
            }
            continue;
        }
        if line == "/stop" {
            match rover_post_json(&rover_http, "/stop", &json!({}), Duration::from_secs(2)) {
                Ok((200, _)) => println!("STOP acknowledged."),
                Ok((code, v)) => eprintln!("stop error (HTTP {code}): {v}"),
                Err(e) => eprintln!("error: {e}"),
            }
            continue;
        }
        if let Some(rest) = line.strip_prefix("/standby") {
            let arg = rest.trim();
            match arg {
                "" | "status" => {
                    match rover_get_json(&rover_http, "/status", Duration::from_secs(3)) {
                        Ok(v) => {
                            if let Some(obj) = v["standby"].as_object() {
                                println!("Standby: {}", format_standby_summary(obj));
                            } else {
                                println!("Standby status unavailable.");
                            }
                        }
                        Err(e) => eprintln!("error: {e}"),
                    }
                }
                "on" | "off" => {
                    let enabled = arg == "on";
                    match rover_post_json(
                        &rover_http,
                        "/standby",
                        &json!({"enabled": enabled}),
                        Duration::from_secs(5),
                    ) {
                        Ok((200, v)) => {
                            if let Some(obj) = v["standby"].as_object() {
                                println!("Standby: {}", format_standby_summary(obj));
                            } else {
                                println!("Standby set to {arg}.");
                            }
                        }
                        Ok((code, v)) => eprintln!("standby error (HTTP {code}): {v}"),
                        Err(e) => eprintln!("error: {e}"),
                    }
                }
                _ => eprintln!("usage: /standby [on|off|status]"),
            }
            continue;
        }
        if line == "/wake" {
            match rover_post_json(&rover_http, "/wake", &json!({}), Duration::from_secs(5)) {
                Ok((200, v)) => {
                    if let Some(obj) = v["standby"].as_object() {
                        println!("Wake: {}", format_standby_summary(obj));
                    } else {
                        println!("Rover awake.");
                    }
                }
                Ok((code, v)) => eprintln!("wake error (HTTP {code}): {v}"),
                Err(e) => eprintln!("error: {e}"),
            }
            continue;
        }
        if let Some(rest) = line.strip_prefix("/pano") {
            let q = rest.trim();
            let question = if q.is_empty() {
                "Survey the room across all three views and describe doorways, obstacles, and vitals."
            } else {
                q
            };
            let Some(ep) = &endpoint else {
                eprintln!(
                    "no VLM configured: restart attach with --vlm-url URL (or MOUSE_VLM_URL)"
                );
                continue;
            };
            if let Err(e) = ask_attach_vlm(&rover_http, ep, question, true) {
                eprintln!("VLM error: {e}");
            }
            continue;
        }
        if line.starts_with('/') {
            eprintln!("unknown command: {line} (try /help)");
            continue;
        }
        let Some(ep) = &endpoint else {
            eprintln!("no VLM configured: restart attach with --vlm-url URL (or MOUSE_VLM_URL)");
            continue;
        };
        if let Err(e) = ask_attach_vlm(&rover_http, ep, line, false) {
            eprintln!("VLM error: {e}");
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn normalizes_rover_http_addresses() {
        assert_eq!(
            normalize_rover_http("rover-host").unwrap(),
            "http://rover-host:7421"
        );
        assert_eq!(
            normalize_rover_http("rover-host:8080").unwrap(),
            "http://rover-host:8080"
        );
        assert_eq!(
            normalize_rover_http("http://127.0.0.1:7421/").unwrap(),
            "http://127.0.0.1:7421"
        );
        assert!(normalize_rover_http("   ").is_err());
    }

    #[test]
    fn formats_utc_timestamps_and_chat_entries() {
        assert_eq!(format_unix_utc(0), "1970-01-01 00:00:00Z");
        assert_eq!(format_unix_utc(1_700_000_000), "2023-11-14 22:13:20Z");
        let chat = json!({
            "seq": 3,
            "unix_s": 1_700_000_000,
            "source": "desktop",
            "model": "vlm-test",
            "mission": "Are you charging?",
            "answer": "Cannot directly tell.",
            "scene_summary": "hallway",
            "latency_ms": 512,
        });
        let rendered = format_log_entry(LogKind::Chat, &chat);
        assert!(rendered.contains("2023-11-14 22:13:20Z #3 [desktop]"));
        assert!(rendered.contains("Q: Are you charging?"));
        assert!(rendered.contains("A: Cannot directly tell."));
    }

    #[test]
    fn formats_doctor_report_and_falls_back_to_cached_ipv4_when_dns_fails() {
        let report = json!({
            "ok": true,
            "healthy": false,
            "source": "live",
            "warnings": ["disk: / 88.0% full"],
            "errors": ["pi_power: 5V UNDER-VOLTAGE ACTIVE (0x50001)"],
            "checks": [
                {"subsystem": "lidar", "status": "ok", "summary": "online (120 scans)"},
                {"subsystem": "disk", "status": "warn", "summary": "/ 88.0% full"},
                {"subsystem": "pi_power", "status": "err", "summary": "5V UNDER-VOLTAGE ACTIVE (0x50001)"}
            ]
        });
        let text = format_doctor_report("http://rover-host:7421", &report);
        assert!(text.contains("[UNHEALTHY]"), "{text}");
        assert!(text.contains("[ OK ] lidar"), "{text}");
        assert!(text.contains("[WARN] disk"), "{text}");
        assert!(text.contains("[ERR ] pi_power"), "{text}");

        let dir = std::env::temp_dir().join(format!("mouse-cli-cache-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        let cache = dir.join("hosts.json");
        let now_s = 1_750_000_000u64;
        save_host_cache_entry_at(
            &cache,
            "nonexistent-rover-test.invalid",
            "10.20.30.40",
            now_s,
        );

        // Fresh cached IPv4 works for read-only resolution.
        let ro = resolve_rover_with_policy(
            "nonexistent-rover-test.invalid",
            true,
            Some(&cache),
            now_s + 60,
        )
        .unwrap();
        assert_eq!(ro.base_url, "http://10.20.30.40:7421");
        assert!(ro.fallback_note.is_some());

        // Actuator/mutating resolution MUST refuse cached IPv4 fallback when DNS fails.
        let mut_err = resolve_rover_with_policy(
            "nonexistent-rover-test.invalid",
            false,
            Some(&cache),
            now_s + 60,
        )
        .unwrap_err();
        assert!(
            mut_err.contains("refusing cached IPv4 fallback"),
            "{mut_err}"
        );

        // Expired cached entries (> 24 h) are ignored even for read-only resolution.
        let expired = resolve_rover_with_policy(
            "nonexistent-rover-test.invalid",
            true,
            Some(&cache),
            now_s + HOST_CACHE_TTL_SECS + 10,
        )
        .unwrap();
        assert_eq!(
            expired.base_url,
            "http://nonexistent-rover-test.invalid:7421"
        );
        assert!(expired.fallback_note.is_none());

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn formats_status_power_margin_and_host_power_telemetry() {
        let status = json!({
            "version": 1,
            "source": "live",
            "uptime_s": 3600.0,
            "clients": 0,
            "scans_total": 36000,
            "crc_errors_total": 0,
            "telemetry_total": 72000,
            "power": {
                "samples": 72000,
                "v_volts": 11.81,
                "ema_v": 11.81,
                "dv_dt_v_per_min": -0.010,
                "level": "ok",
                "state": "discharging",
                "tether_state": "disconnected",
                "tether_source": "operator",
                "soc_pct": 75.7,
                "remaining_wh": 12.11,
                "remaining_minutes": 107.6,
                "remaining_to_low_minutes": 93.7,
                "soc_calibrated": false,
                "cycle_duration_s": 1800,
                "cycle_start_v": 12.04,
                "cycle_wh": 3.30
            },
            "esp32": {
                "fw": 7,
                "current_a": 0.56,
                "power_w": 6.65
            },
            "motion": {
                "mode": "idle",
                "motion_enabled": true,
                "gimbal": {"pan_deg": 0.0, "tilt_deg": 0.0},
                "lidar": {"forward_clearance_m": 0.71}
            },
            "host": {
                "cpu_usage_ratio": 0.02,
                "mem_used_bytes": 190_000_000u64,
                "mem_total_bytes": 4_200_000_000u64,
                "cpu_temp_c": 47.4,
                "cpu_freq_mhz": 2400.0,
                "cpu_max_freq_ratio": 0.826,
                "fan": {"rpm": 3586, "pwm": 75, "pwm_ratio": 0.294},
                "pmic_power": {"total_watts": 2.24, "vdd_core_watts": 0.865, "wifi_watts": 0.179, "ext5v_volts": 5.38},
                "wifi": [{"iface": "wlan0", "signal_dbm": -47.0}]
            },
            "standby": {
                "mode": "active",
                "usb_vbus_off": false,
                "usb_ports_controlled": 6,
                "idle_standby_secs": 300,
                "idle_for_s": 60.0,
                "idle_remaining_s": 240.0,
                "entries_total": 2,
                "last_reason": "wake:operator"
            }
        });
        let rendered = format_status_report("http://rover-host:7421", &status);
        assert!(
            rendered.contains("~1h34m to low (1h48m cutoff)"),
            "{rendered}"
        );
        assert!(rendered.contains("5V-bus INA219"), "{rendered}");
        assert!(rendered.contains("freq=2400MHz (83% max)"), "{rendered}");
        assert!(rendered.contains("fan=3586rpm"), "{rendered}");
        assert!(rendered.contains("pmic=2.24W"), "{rendered}");
        assert!(
            rendered.contains("Standby: active (auto in 4m00s (timeout=300s), 6 USB ports armed"),
            "{rendered}"
        );

        let nap_summary = format_standby_summary(
            json!({
                "mode": "standby",
                "usb_vbus_off": true,
                "usb_ports_controlled": 6,
                "idle_standby_secs": 300,
                "standby_for_s": 135.0,
                "entries_total": 3,
                "last_reason": "idle_timeout"
            })
            .as_object()
            .unwrap(),
        );
        assert!(
            nap_summary.contains("STANDBY for 2m15s (USB VBUS off (6 ports), entries=3)"),
            "{nap_summary}"
        );
    }
}
