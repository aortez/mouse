//! Minimal stdlib HTTP/1.1 client for OpenAI-compatible VLM endpoints
//! (`/v1/models`, `/v1/chat/completions`, including chunked transfer decoding)
//! and Stage 2 `moused` gimbal panorama capture (`/gimbal`, `/snapshot.jpg`, `/motion`).

use std::io::{Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::thread;
use std::time::{Duration, Instant};

use mouse_sim::{landmarks::SpatialMap, rig::CameraMount};
use serde_json::{Value, json};

use crate::{
    VlmAdvisorRequest, VlmDecision, VlmFrame, VlmVitals, build_chat_completion_payload,
    extract_completion_text, parse_vlm_decision,
};

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct VlmEndpoint {
    /// Base URL such as `http://127.0.0.1:8080` or `http://127.0.0.1:8080/v1`.
    pub base_url: String,
    /// Optional explicit model ID; if `None` or empty, auto-discovers via `GET /v1/models`.
    pub model: Option<String>,
    /// Optional bearer token (`Authorization: Bearer ...`).
    pub api_key: Option<String>,
    /// Optional sticky session ID sent in the `session-id` HTTP header (defaults to `mouse-vlm`).
    pub session_id: Option<String>,
}

impl VlmEndpoint {
    pub fn from_env() -> Option<Self> {
        let base_url = std::env::var("MOUSE_VLM_URL")
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty())?;
        let model = std::env::var("MOUSE_VLM_MODEL")
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty());
        let api_key = std::env::var("MOUSE_VLM_API_KEY")
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty());
        let session_id = std::env::var("MOUSE_VLM_SESSION_ID")
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty());
        Some(Self {
            base_url,
            model,
            api_key,
            session_id,
        })
    }
}

struct ParsedUrl {
    host_port: String,
    host_header: String,
    base_path: String,
}

fn parse_http_url(raw: &str) -> Result<ParsedUrl, String> {
    let trimmed = raw.trim().trim_end_matches('/');
    let rest = if let Some(r) = trimmed.strip_prefix("http://") {
        r
    } else if trimmed.starts_with("https://") {
        return Err("https:// endpoints are not supported by the built-in plain-HTTP client; use a local http:// endpoint or reverse proxy".to_owned());
    } else {
        trimmed
    };
    let (authority, path_part) = match rest.find('/') {
        Some(i) => (&rest[..i], &rest[i..]),
        None => (rest, ""),
    };
    if authority.is_empty() {
        return Err(format!("invalid URL '{raw}': missing host"));
    }
    let host_port = if authority.contains(':') {
        authority.to_owned()
    } else {
        format!("{authority}:80")
    };
    Ok(ParsedUrl {
        host_port,
        host_header: authority.to_owned(),
        base_path: path_part.trim_end_matches('/').to_owned(),
    })
}

fn join_api_path(base_path: &str, suffix: &str) -> String {
    if base_path.ends_with("/v1")
        && let Some(stripped) = suffix.strip_prefix("/v1")
    {
        return format!("{base_path}{stripped}");
    }
    format!("{base_path}{suffix}")
}

struct HttpResponse {
    status: u16,
    frame_seq: Option<u64>,
    body: Vec<u8>,
}

#[allow(clippy::too_many_arguments)]
fn http_exchange(
    host_port: &str,
    host_header: &str,
    method: &str,
    path: &str,
    bearer: Option<&str>,
    session_id: Option<&str>,
    json_body: Option<&[u8]>,
    timeout: Duration,
) -> Result<HttpResponse, String> {
    let sock = host_port
        .to_socket_addrs()
        .ok()
        .and_then(|mut it| it.next())
        .ok_or_else(|| format!("cannot resolve {host_port}"))?;
    let mut stream = TcpStream::connect_timeout(&sock, Duration::from_secs(3))
        .map_err(|e| format!("connect {host_port}: {e}"))?;
    let _ = stream.set_read_timeout(Some(timeout));
    let _ = stream.set_write_timeout(Some(Duration::from_secs(10)));

    let mut req =
        format!("{method} {path} HTTP/1.1\r\nHost: {host_header}\r\nConnection: close\r\n");
    if let Some(key) = bearer {
        req.push_str(&format!("Authorization: Bearer {key}\r\n"));
    }
    if let Some(sid) = session_id {
        req.push_str(&format!("session-id: {sid}\r\n"));
    }
    if let Some(body) = json_body {
        req.push_str(&format!(
            "Content-Type: application/json\r\nContent-Length: {}\r\n\r\n",
            body.len()
        ));
        stream
            .write_all(req.as_bytes())
            .and_then(|()| stream.write_all(body))
            .map_err(|e| format!("HTTP write to {host_port}: {e}"))?;
    } else {
        req.push_str("\r\n");
        stream
            .write_all(req.as_bytes())
            .map_err(|e| format!("HTTP write to {host_port}: {e}"))?;
    }
    let _ = stream.flush();

    let mut raw = Vec::with_capacity(16 * 1024);
    stream
        .read_to_end(&mut raw)
        .map_err(|e| format!("HTTP read from {host_port}: {e}"))?;

    let hdr_end = raw
        .windows(4)
        .position(|w| w == b"\r\n\r\n")
        .ok_or_else(|| "malformed HTTP response (missing header terminator)".to_owned())?;
    let header_str = String::from_utf8_lossy(&raw[..hdr_end]);
    let status = header_str
        .lines()
        .next()
        .and_then(|l| l.split_whitespace().nth(1))
        .and_then(|c| c.parse::<u16>().ok())
        .ok_or_else(|| "malformed HTTP status line".to_owned())?;

    let mut chunked = false;
    let mut frame_seq = None;
    for line in header_str.lines().skip(1) {
        if let Some((k, v)) = line.split_once(':') {
            if k.trim().eq_ignore_ascii_case("transfer-encoding")
                && v.to_ascii_lowercase().contains("chunked")
            {
                chunked = true;
            } else if k.trim().eq_ignore_ascii_case("x-frame-seq")
                && let Ok(seq) = v.trim().parse::<u64>()
            {
                frame_seq = Some(seq);
            }
        }
    }

    let raw_body = &raw[hdr_end + 4..];
    let body = if chunked {
        decode_chunked_body(raw_body)?
    } else {
        raw_body.to_vec()
    };
    Ok(HttpResponse {
        status,
        frame_seq,
        body,
    })
}

fn decode_chunked_body(mut data: &[u8]) -> Result<Vec<u8>, String> {
    let mut out = Vec::new();
    while let Some(crlf) = data.windows(2).position(|w| w == b"\r\n") {
        let size_str = std::str::from_utf8(&data[..crlf])
            .map_err(|_| "invalid UTF-8 in chunk size".to_owned())?
            .split(';')
            .next()
            .unwrap_or("")
            .trim();
        let size = usize::from_str_radix(size_str, 16)
            .map_err(|_| format!("invalid hex chunk size '{size_str}'"))?;
        data = &data[crlf + 2..];
        if size == 0 {
            break;
        }
        if data.len() < size {
            return Err("truncated chunked HTTP body".to_owned());
        }
        out.extend_from_slice(&data[..size]);
        data = &data[size..];
        if let Some(rest) = data.strip_prefix(b"\r\n") {
            data = rest;
        }
    }
    Ok(out)
}

/// Query `GET /v1/models` on an OpenAI-compatible inference server.
pub fn list_models(endpoint: &VlmEndpoint) -> Result<Vec<String>, String> {
    let url = parse_http_url(&endpoint.base_url)?;
    let path = join_api_path(&url.base_path, "/v1/models");
    let resp = http_exchange(
        &url.host_port,
        &url.host_header,
        "GET",
        &path,
        endpoint.api_key.as_deref(),
        None,
        None,
        Duration::from_secs(5),
    )?;
    if resp.status != 200 {
        return Err(format!(
            "GET {path} returned HTTP {}: {}",
            resp.status,
            String::from_utf8_lossy(&resp.body)
        ));
    }
    let root: Value =
        serde_json::from_slice(&resp.body).map_err(|e| format!("invalid /v1/models JSON: {e}"))?;
    let ids = root
        .get("data")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(|item| {
                    item.get("id")
                        .and_then(Value::as_str)
                        .map(ToOwned::to_owned)
                })
                .collect::<Vec<_>>()
        })
        .unwrap_or_default();
    Ok(ids)
}

/// Request a structured vision & exploration decision from an OpenAI-compatible VLM server.
pub fn request_advice(
    endpoint: &VlmEndpoint,
    req: &VlmAdvisorRequest,
) -> Result<VlmDecision, String> {
    request_inner(endpoint, req, None)
}

/// Pair camera frames with an annotated snapshot frozen at the same map revision.
pub fn request_advice_with_map(
    endpoint: &VlmEndpoint,
    req: &VlmAdvisorRequest,
    map: &SpatialMap,
) -> Result<VlmDecision, String> {
    request_inner(endpoint, req, Some(map))
}

fn request_inner(
    endpoint: &VlmEndpoint,
    req: &VlmAdvisorRequest,
    map: Option<&SpatialMap>,
) -> Result<VlmDecision, String> {
    if req.frames.is_empty() {
        return Err("at least one camera frame is required for VLM advice".to_owned());
    }
    let model = match endpoint
        .model
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
    {
        Some(m) => m.to_owned(),
        None => list_models(endpoint)?
            .into_iter()
            .next()
            .ok_or_else(|| "VLM server reported no models on /v1/models".to_owned())?,
    };
    let url = parse_http_url(&endpoint.base_url)?;
    let path = join_api_path(&url.base_path, "/v1/chat/completions");
    let payload = match map {
        Some(map) => crate::build_chat_completion_payload_with_map(&model, req, map)?,
        None => build_chat_completion_payload(&model, req),
    };
    let body_bytes = serde_json::to_vec(&payload).map_err(|e| format!("serialize payload: {e}"))?;

    let sid = endpoint
        .session_id
        .as_deref()
        .filter(|s| !s.trim().is_empty())
        .unwrap_or("mouse-vlm");
    let t0 = Instant::now();
    let resp = http_exchange(
        &url.host_port,
        &url.host_header,
        "POST",
        &path,
        endpoint.api_key.as_deref(),
        Some(sid),
        Some(&body_bytes),
        Duration::from_secs(60),
    )?;
    let latency_ms = t0.elapsed().as_millis() as u64;
    let resp_text = String::from_utf8_lossy(&resp.body).into_owned();
    if resp.status != 200 {
        return Err(format!(
            "VLM HTTP {} ({} ms): {}",
            resp.status,
            latency_ms,
            resp_text.chars().take(300).collect::<String>()
        ));
    }
    let (raw_text, resp_model) = extract_completion_text(&resp_text)?;
    Ok(parse_vlm_decision(
        &raw_text,
        req.map_revision,
        resp_model.unwrap_or(model),
        latency_ms,
        &req.candidates,
    ))
}

/// Fetch one current JPEG snapshot from a Stage 2 `moused` HTTP endpoint (`HOST:7421`).
pub fn fetch_rover_snapshot(rover_http: &str) -> Result<(Option<u64>, Vec<u8>), String> {
    let url = parse_http_url(rover_http)?;
    let resp = http_exchange(
        &url.host_port,
        &url.host_header,
        "GET",
        "/snapshot.jpg",
        None,
        None,
        None,
        Duration::from_secs(6),
    )?;
    if resp.status != 200 {
        return Err(format!("rover /snapshot.jpg returned HTTP {}", resp.status));
    }
    if resp.body.len() < 4 || resp.body[0] != 0xff || resp.body[1] != 0xd8 {
        return Err("rover /snapshot.jpg did not return a JPEG frame".to_owned());
    }
    Ok((resp.frame_seq, resp.body))
}

/// Never infer whether a camera moves from the scanner, video source or angles.
pub fn camera_mount_from_status(v: &Value) -> Option<CameraMount> {
    serde_json::from_value(v.pointer("/hardware/camera/mount")?.clone()).ok()
}

/// Fetch current onboard vitals (battery, charging state, bus draw, gimbal, temp) from `GET /status`.
pub fn fetch_rover_vitals(rover_http: &str) -> Option<VlmVitals> {
    let url = parse_http_url(rover_http).ok()?;
    let resp = http_exchange(
        &url.host_port,
        &url.host_header,
        "GET",
        "/status",
        None,
        None,
        None,
        Duration::from_secs(2),
    )
    .ok()?;
    if resp.status != 200 {
        return None;
    }
    let v: Value = serde_json::from_slice(&resp.body).ok()?;
    let p = &v["power"];
    let has_power = p["samples"].as_u64().unwrap_or(0) > 0;
    let camera_mount = camera_mount_from_status(&v);
    let gimbal = (camera_mount == Some(CameraMount::PanTilt)).then_some(&v["motion"]["gimbal"]);
    Some(VlmVitals {
        camera_mount,
        battery_v: has_power.then(|| p["v_volts"].as_f64()).flatten(),
        power_state: has_power
            .then(|| p["state"].as_str().map(ToOwned::to_owned))
            .flatten(),
        tether_state: p["tether_state"].as_str().map(ToOwned::to_owned),
        tether_source: p["tether_source"]
            .as_str()
            .filter(|s| !s.is_empty())
            .map(ToOwned::to_owned),
        battery_level: has_power
            .then(|| p["level"].as_str().map(ToOwned::to_owned))
            .flatten(),
        soc_pct: has_power.then(|| p["soc_pct"].as_f64()).flatten(),
        remaining_minutes: has_power.then(|| p["remaining_minutes"].as_f64()).flatten(),
        power_w: v["esp32"]["power_w"].as_f64(),
        cycle_duration_s: has_power.then(|| p["cycle_duration_s"].as_u64()).flatten(),
        gimbal_pan_deg: gimbal.and_then(|g| g["pan_deg"].as_f64()),
        gimbal_tilt_deg: gimbal.and_then(|g| g["tilt_deg"].as_f64()),
        motion_enabled: v["motion"]["motion_enabled"].as_bool(),
        cpu_temp_c: v["host"]["cpu_temp_c"].as_f64(),
    })
}

/// Fetch current forward LiDAR clearance (metres) from Stage 2 `GET /motion`.
pub fn fetch_rover_clearance(rover_http: &str) -> Option<f64> {
    let url = parse_http_url(rover_http).ok()?;
    let resp = http_exchange(
        &url.host_port,
        &url.host_header,
        "GET",
        "/motion",
        None,
        None,
        None,
        Duration::from_secs(2),
    )
    .ok()?;
    if resp.status != 200 {
        return None;
    }
    let v: Value = serde_json::from_slice(&resp.body).ok()?;
    v["lidar"]["forward_clearance_m"].as_f64()
}

/// Perform a lightweight `GET` against a `moused` HTTP endpoint and decode JSON.
pub fn rover_get_json(rover_http: &str, path: &str, timeout: Duration) -> Result<Value, String> {
    let url = parse_http_url(rover_http)?;
    let resp = http_exchange(
        &url.host_port,
        &url.host_header,
        "GET",
        path,
        None,
        None,
        None,
        timeout,
    )?;
    if resp.status != 200 {
        let preview = String::from_utf8_lossy(&resp.body);
        return Err(format!(
            "rover GET {path} returned HTTP {}: {}",
            resp.status,
            preview.trim()
        ));
    }
    serde_json::from_slice(&resp.body)
        .map_err(|e| format!("invalid JSON from rover GET {path}: {e}"))
}

/// Perform a lightweight `POST` with a JSON body against a `moused` HTTP endpoint.
pub fn rover_post_json(
    rover_http: &str,
    path: &str,
    body: &Value,
    timeout: Duration,
) -> Result<(u16, Value), String> {
    let url = parse_http_url(rover_http)?;
    let bytes = serde_json::to_vec(body).map_err(|e| e.to_string())?;
    let resp = http_exchange(
        &url.host_port,
        &url.host_header,
        "POST",
        path,
        None,
        None,
        Some(&bytes),
        timeout,
    )?;
    let val = serde_json::from_slice(&resp.body).unwrap_or_else(|_| {
        serde_json::json!({
            "raw": String::from_utf8_lossy(&resp.body).trim().to_owned()
        })
    });
    Ok((resp.status, val))
}

/// Record a completed VLM Q&A turn on the rover via `POST /chat` (best-effort audit log).
pub fn post_rover_chat(
    rover_http: &str,
    source: &str,
    mission: &str,
    vitals: Option<&VlmVitals>,
    decision: &VlmDecision,
) -> Result<(), String> {
    let url = parse_http_url(rover_http)?;
    let vitals_json = vitals.map(|v| {
        serde_json::json!({
            "battery_v": v.battery_v,
            "charging_estimate": v.power_state,
            "tether_state": v.tether_state,
            "tether_source": v.tether_source,
            "battery_level": v.battery_level,
            "bus_load_w": v.power_w,
            "camera_mount": v.camera_mount,
            "gimbal_pan_deg": v.gimbal_pan_deg,
            "gimbal_tilt_deg": v.gimbal_tilt_deg,
            "cpu_temp_c": v.cpu_temp_c,
        })
    });
    let payload = serde_json::json!({
        "source": source,
        "model": decision.model,
        "mission": mission,
        "answer": decision.answer,
        "scene_summary": decision.scene_summary,
        "landmarks": decision.landmarks,
        "suggested_bearing_deg": decision.suggested_bearing_deg,
        "reason": decision.reason,
        "confidence": decision.confidence,
        "latency_ms": decision.latency_ms,
        "vitals": vitals_json,
    });
    let body = serde_json::to_vec(&payload).map_err(|e| e.to_string())?;
    let resp = http_exchange(
        &url.host_port,
        &url.host_header,
        "POST",
        "/chat",
        None,
        None,
        Some(&body),
        Duration::from_secs(2),
    )?;
    if resp.status != 200 {
        return Err(format!("rover /chat returned HTTP {}", resp.status));
    }
    Ok(())
}

fn post_rover_gimbal(rover_http: &str, body: Value) -> Result<Value, String> {
    let (status, reply) = rover_post_json(rover_http, "/gimbal", &body, Duration::from_secs(3))?;
    if status != 200 {
        return Err(format!("rover /gimbal returned HTTP {status}: {reply}"));
    }
    Ok(reply)
}

fn settle_delay(
    old: Option<(f64, f64)>,
    target: (f64, f64),
    response: &Value,
) -> Result<Duration, String> {
    // Older servers have no estimate. Allow travel on both axes or the worst
    // full stroke on the first move when the previous pose is unavailable.
    let ms = response["estimated_settle_ms"]
        .as_u64()
        .filter(|v| *v > 0)
        .unwrap_or_else(|| {
            let travel = old.map_or(425., |(x, y)| (target.0 - x).abs() + (target.1 - y).abs());
            if travel < 1. {
                150
            } else {
                (720. + 6.5 * travel).ceil() as u64
            }
        });
    if ms > 10000 {
        return Err("invalid gimbal settle estimate".into());
    }
    Ok(Duration::from_millis(ms))
}

/// Default 3-view panoramic sweep angles `(label, pan_deg, tilt_deg)`.
pub const DEFAULT_PANORAMA_VIEWS: [(&str, f64, f64); 3] = [
    ("left", -60.0, 5.0),
    ("center", 0.0, 5.0),
    ("right", 60.0, 5.0),
];

/// Only an explicit, enabled gimbal may be aimed. This includes recentering.
pub fn require_gimbal(rover_http: &str) -> Result<VlmVitals, String> {
    let vitals = fetch_rover_vitals(rover_http).ok_or("camera capabilities unavailable")?;
    if vitals.camera_mount != Some(CameraMount::PanTilt) || vitals.motion_enabled != Some(true) {
        return Err("an enabled pan-tilt camera is required, use a forward snapshot".into());
    }
    Ok(vitals)
}

/// Pan Mouse's gimbal across `views`, wait for servo settling, capture one fresh JPEG per
/// orientation, and unconditionally recenter the gimbal (`center: true`) afterward.
pub fn capture_gimbal_panorama(
    rover_http: &str,
    views: &[(&str, f64, f64)],
) -> Result<Vec<VlmFrame>, String> {
    let vitals = require_gimbal(rover_http)?;
    let mut prior = vitals.gimbal_pan_deg.zip(vitals.gimbal_tilt_deg);
    let mut frames = Vec::with_capacity(views.len());

    let sweep_res = (|| -> Result<(), String> {
        for &(label, pan_deg, tilt_deg) in views {
            let reply = post_rover_gimbal(
                rover_http,
                json!({ "pan_deg": pan_deg, "tilt_deg": tilt_deg, "speed": 450, "acc": 30 }),
            )?;
            let pan_deg = reply["gimbal"]["pan_deg"].as_f64().unwrap_or(pan_deg);
            let tilt_deg = reply["gimbal"]["tilt_deg"].as_f64().unwrap_or(tilt_deg);
            let target = (pan_deg, tilt_deg);
            thread::sleep(settle_delay(prior, target, &reply)?);
            prior = Some(target);
            // The most recent cached exposure could still have been mid-pan.
            let (cached, _) = fetch_rover_snapshot(rover_http)?;
            let mut captured = None;
            for _ in 0..4 {
                thread::sleep(Duration::from_millis(90));
                let (seq, bytes) = fetch_rover_snapshot(rover_http)?;
                if cached.is_none() || seq.zip(cached).is_some_and(|(new, old)| new > old) {
                    captured = Some(bytes);
                    break;
                }
            }
            let jpeg_bytes = captured.ok_or("camera returned a stale frame after settling")?;
            frames.push(VlmFrame {
                label: label.to_owned(),
                pan_deg,
                tilt_deg,
                jpeg_bytes,
            });
        }
        Ok(())
    })();

    // Always recenter gimbal cleanly even if one frame failed.
    let reset = post_rover_gimbal(rover_http, json!({ "center": true }));
    sweep_res?;
    reset?;
    Ok(frames)
}

#[cfg(test)]
mod tests {
    use super::*;
    use mouse_sim::occupancy::Pose;
    use std::net::TcpListener;
    use std::sync::Arc;
    use std::sync::atomic::{AtomicBool, Ordering};

    #[test]
    fn only_explicit_hardware_can_identify_a_movable_camera() {
        let mut reply =
            json!({"sensor_rig":"centered","motion":{"gimbal":{"pan_deg":45,"tilt_deg":0}}});
        assert_eq!(camera_mount_from_status(&reply), None);
        reply["hardware"] = json!({"camera":{"mount":"fixed"}});
        assert_eq!(camera_mount_from_status(&reply), Some(CameraMount::Fixed));
        reply["hardware"]["camera"]["mount"] = json!("pan_tilt");
        assert_eq!(camera_mount_from_status(&reply), Some(CameraMount::PanTilt));
        reply["hardware"]["camera"]["mount"] = json!("unknown");
        assert_eq!(camera_mount_from_status(&reply), None);
    }

    #[test]
    fn settle_delay_prefers_pi_estimate_and_accounts_for_both_axes() {
        let old = Some((-60., 0.));
        let new = (60., 10.);
        assert_eq!(
            settle_delay(old, new, &json!({})).unwrap().as_millis(),
            1565
        );
        assert_eq!(
            settle_delay(old, new, &json!({"estimated_settle_ms":1400}))
                .unwrap()
                .as_millis(),
            1400
        );
        assert!(settle_delay(old, new, &json!({"estimated_settle_ms":u64::MAX})).is_err());
    }

    #[test]
    fn lists_models_and_parses_chunked_chat_completion_from_mock_server() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);

        let srv = thread::spawn(move || {
            let _ = listener.set_nonblocking(true);
            while !stop_bg.load(Ordering::Relaxed) {
                let Ok((mut s, _)) = listener.accept() else {
                    thread::sleep(Duration::from_millis(10));
                    continue;
                };
                let _ = s.set_read_timeout(Some(Duration::from_secs(2)));
                let mut buf = vec![0u8; 4096];
                let n = s.read(&mut buf).unwrap_or(0);
                let head = String::from_utf8_lossy(&buf[..n]);
                let req_line = head.lines().next().unwrap_or("");
                if req_line.starts_with("GET /v1/models") {
                    let body = r#"{"object":"list","data":[{"id":"mock-vlm-1"}]}"#;
                    let resp = format!(
                        "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
                        body.len()
                    );
                    let _ = s.write_all(resp.as_bytes());
                } else if req_line.starts_with("POST /v1/chat/completions") {
                    let body = r#"{"id":"1","model":"mock-vlm-1","choices":[{"message":{"role":"assistant","content":"{\"scene_summary\":\"Open doorway ahead.\",\"landmarks\":[\"doorway\"],\"chosen_candidate\":\"A\",\"suggested_bearing_deg\":0,\"confidence\":0.92,\"reason\":\"Clear path\"}"}}]}"#;
                    let chunk = format!("{:x}\r\n{body}\r\n0\r\n\r\n", body.len());
                    let resp = format!(
                        "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nTransfer-Encoding: chunked\r\nConnection: close\r\n\r\n{chunk}"
                    );
                    let _ = s.write_all(resp.as_bytes());
                }
                let _ = s.flush();
            }
        });

        let ep = VlmEndpoint {
            base_url: format!("http://{addr}"),
            model: None,
            api_key: None,
            session_id: None,
        };
        let models = list_models(&ep).unwrap();
        assert_eq!(models, vec!["mock-vlm-1"]);

        let req = VlmAdvisorRequest {
            map_revision: 9,
            mission: "Find doorway".into(),
            pose: Pose::default(),
            forward_clearance_m: Some(1.1),
            vitals: None,
            candidates: vec![crate::VlmCandidateSummary {
                id: "A".into(),
                kind: "Frontier".into(),
                rel_bearing_deg: 0.0,
                travel_m: 0.6,
                predicted_new_m2: 1.2,
            }],
            frames: vec![VlmFrame {
                label: "center".into(),
                pan_deg: 0.0,
                tilt_deg: 0.0,
                jpeg_bytes: vec![0xff, 0xd8, 0xff, 0xd9],
            }],
        };
        let dec = request_advice(&ep, &req).unwrap();
        assert_eq!(dec.model, "mock-vlm-1");
        assert_eq!(dec.chosen_candidate.as_deref(), Some("A"));
        assert_eq!(dec.scene_summary, "Open doorway ahead.");

        stop.store(true, Ordering::Relaxed);
        let _ = srv.join();
    }
}
