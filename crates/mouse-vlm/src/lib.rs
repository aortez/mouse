//! OpenAI-compatible VLM vision & exploration advisor for Mouse.
//!
//! Splits cleanly into:
//! - Pure prompt construction, RFC 4648 base64 encoding, and strict JSON decision
//!   validation against frozen candidate IDs and map revisions (zero I/O).
//! - Lightweight stdlib HTTP client (`client`) talking to any OpenAI-compatible
//!   `/v1/models` & `/v1/chat/completions` endpoint plus Stage 2 rover gimbal panorama capture.

pub mod client;

use std::fmt::Write as _;

use mouse_sim::{
    comparison::bearing_deg, frontier::CandidateView, landmarks::SpatialMap, map_render,
    occupancy::Pose,
};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

/// One camera frame paired with the gimbal pan/tilt angle at capture time.
#[derive(Clone, Debug, PartialEq)]
pub struct VlmFrame {
    pub label: String,
    pub pan_deg: f64,
    pub tilt_deg: f64,
    pub jpeg_bytes: Vec<u8>,
}

/// Compact summary of one candidate frontier viewpoint presented to the VLM.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct VlmCandidateSummary {
    pub id: String,
    pub kind: String,
    /// Relative clockwise bearing from rover forward (`°`, negative = left, positive = right).
    pub rel_bearing_deg: f64,
    pub travel_m: f64,
    pub predicted_new_m2: f64,
}

impl VlmCandidateSummary {
    pub fn from_candidate(pose: Pose, cand: &CandidateView, cell_m: f64) -> Self {
        let dx = cand.pose.x_m - pose.x_m;
        let dy = cand.pose.y_m - pose.y_m;
        let bearing_world = if dx.hypot(dy) > 0.05 {
            dx.atan2(dy).to_degrees()
        } else {
            cand.pose.heading_deg
        };
        let rel = bearing_deg(bearing_world, pose.heading_deg);
        Self {
            id: cand.id.to_string(),
            kind: format!("{:?}", cand.kind),
            rel_bearing_deg: (rel * 10.0).round() / 10.0,
            travel_m: (cand.travel_m * 100.0).round() / 100.0,
            predicted_new_m2: (cand.predicted_unknown_cells.len() as f64 * cell_m * cell_m * 100.0)
                .round()
                / 100.0,
        }
    }
}

/// Live onboard rover vitals (proprioception) supplied to the VLM alongside camera views.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct VlmVitals {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub camera_mount: Option<mouse_sim::rig::CameraMount>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub battery_v: Option<f64>,
    /// Heuristic charging state estimated from voltage trend (`charging`, `discharging`, `full`,
    /// `unknown`). Not a direct charger-current or plug-detect sensor.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub power_state: Option<String>,
    /// Separate physical cord state (`connected`, `disconnected`, `unknown`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tether_state: Option<String>,
    /// Provenance of `tether_state` (e.g., `boot_unknown`, `inferred_charging`, `operator`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tether_source: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub battery_level: Option<String>,
    /// Estimated state-of-charge percentage (initial uncalibrated 3S OCV model).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub soc_pct: Option<f64>,
    /// Estimated remaining runtime in minutes at smoothed bus load (`None` while charging).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub remaining_minutes: Option<f64>,
    /// Measured INA219 electrical load consumption (watts) on the DC-DC branch, not charging current.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub power_w: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cycle_duration_s: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gimbal_pan_deg: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gimbal_tilt_deg: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub motion_enabled: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cpu_temp_c: Option<f64>,
}

/// Complete frozen observation bundle sent to a VLM advisor at one map revision.
#[derive(Clone, Debug)]
pub struct VlmAdvisorRequest {
    pub map_revision: u64,
    pub mission: String,
    pub pose: Pose,
    pub forward_clearance_m: Option<f64>,
    pub vitals: Option<VlmVitals>,
    pub candidates: Vec<VlmCandidateSummary>,
    pub frames: Vec<VlmFrame>,
}

/// Parsed, validated advisor reply tied to a specific `map_revision` and model ID.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct VlmDecision {
    pub map_revision: u64,
    pub model: String,
    pub latency_ms: u64,
    /// Direct answer when the user's mission/prompt asks a question.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub answer: Option<String>,
    pub scene_summary: String,
    pub landmarks: Vec<String>,
    /// Validated candidate ID matching one of the frozen request candidates (or `None`).
    pub chosen_candidate: Option<String>,
    /// Suggested camera/rover bearing to investigate if no candidate list was supplied.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub suggested_bearing_deg: Option<f64>,
    pub confidence: f64,
    pub reason: String,
    pub raw_content: String,
}

/// Standard RFC 4648 base64 encoder (zero extra dependencies).
pub fn base64_encode(bytes: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(bytes.len().div_ceil(3) * 4);
    let (chunks, rem) = bytes.as_chunks::<3>();
    for &[a, b, c] in chunks {
        let n = ((a as u32) << 16) | ((b as u32) << 8) | (c as u32);
        out.push(TABLE[((n >> 18) & 0x3f) as usize] as char);
        out.push(TABLE[((n >> 12) & 0x3f) as usize] as char);
        out.push(TABLE[((n >> 6) & 0x3f) as usize] as char);
        out.push(TABLE[(n & 0x3f) as usize] as char);
    }
    match *rem {
        [a] => {
            let n = (a as u32) << 16;
            out.push(TABLE[((n >> 18) & 0x3f) as usize] as char);
            out.push(TABLE[((n >> 12) & 0x3f) as usize] as char);
            out.push('=');
            out.push('=');
        }
        [a, b] => {
            let n = ((a as u32) << 16) | ((b as u32) << 8);
            out.push(TABLE[((n >> 18) & 0x3f) as usize] as char);
            out.push(TABLE[((n >> 12) & 0x3f) as usize] as char);
            out.push(TABLE[((n >> 6) & 0x3f) as usize] as char);
            out.push('=');
        }
        _ => {}
    }
    out
}

/// Add the same frozen rover-up map used to describe the available camera viewpoints.
/// Callers using a scan counter instead of the occupancy epoch must stamp both
/// snapshots with that counter when they freeze the observation.
pub fn build_chat_completion_payload_with_map(
    model: &str,
    req: &VlmAdvisorRequest,
    map: &SpatialMap,
) -> Result<Value, String> {
    if map.revision != req.map_revision
        || map.pose != req.pose.into()
        || map.viewpoints.len() != req.candidates.len()
        || !map.viewpoints.iter().zip(&req.candidates).all(|(v, c)| {
            let (f, r) = map.pose.local(v.pose.position);
            let angle = if f.hypot(r) > 0.05 {
                r.atan2(f).to_degrees()
            } else {
                bearing_deg(v.pose.heading_deg, map.pose.heading_deg)
            };
            let distance: f64 = v.path.windows(2).map(|w| w[0].distance(w[1])).sum();
            v.id == c.id
                && bearing_deg(angle, c.rel_bearing_deg).abs() <= 0.1
                && (distance - c.travel_m).abs() <= 0.01
        })
    {
        return Err(
            "map and advisor must describe the same revision, pose and candidate routes".into(),
        );
    }
    // The fixed front camera has no measured projection yet. A caller may
    // still have supplied the old synthetic lens when freezing its map.
    let mut uncalibrated;
    let map = if req.vitals.as_ref().and_then(|v| v.camera_mount)
        == Some(mouse_sim::rig::CameraMount::Fixed)
    {
        uncalibrated = map.clone();
        uncalibrated.pan_deg = None;
        uncalibrated.camera_fov_deg = None;
        &uncalibrated
    } else {
        map
    };
    let image = base64_encode(&map_render::render_png(map)?);
    let mut payload = build_chat_completion_payload(model, req);
    let parts = payload["messages"][1]["content"]
        .as_array_mut()
        .expect("user parts");
    parts.push(json!({"type":"text","text":"Local map, rover forward up. White is LiDAR free, dark is occupied, blue-gray is unknown. An amber cone, when shown, estimates camera direction. Red pins mark keep-outs that LiDAR can miss. Avoid routes crossing them. Labels are observations only."}));
    parts.push(
        json!({"type":"image_url","image_url":{"url":format!("data:image/png;base64,{image}")}}),
    );
    Ok(payload)
}

/// Build an OpenAI-compatible `/v1/chat/completions` multimodal JSON request body.
pub fn build_chat_completion_payload(model: &str, req: &VlmAdvisorRequest) -> Value {
    let system_prompt = concat!(
        "You are Mouse, a small wheeled indoor rover equipped with a camera, 2D LiDAR, ",
        "and onboard battery/load telemetry. Camera pan angles are clockwise from rover forward ",
        "(negative = left, 0 = straight ahead, positive = right). Distinguish direct sensor ",
        "measurements (battery voltage, electrical load watts on the DC-DC branch, LiDAR range) ",
        "from inferred estimates (charging_estimate comes from voltage trends, not a charger-input ",
        "current sensor). Report tether_state honestly: only claim the charger cord is unplugged if ",
        "tether_state is explicitly 'disconnected'; if 'unknown', say you cannot directly tell whether ",
        "the cord is connected; if 'connected', note you must stay parked on the cord. You advise ",
        "exploration only; a separate hardware safety reflex controls wheels.\n",
        "Respond ONLY with a single compact JSON object matching this exact schema (no markdown fences):\n",
        "{\"answer\": \"direct 1-2 sentence answer if the user asked a question, else null\", ",
        "\"scene_summary\": \"1-2 sentence description of what is visible\", ",
        "\"landmarks\": [\"short noun phrase\", ...], ",
        "\"chosen_candidate\": \"A\" or null, ",
        "\"suggested_bearing_deg\": number or null, ",
        "\"confidence\": 0.0..1.0, ",
        "\"reason\": \"concise explanation tied to visible doorways, obstacles, vitals, or mission goal\"}"
    );

    let mut prompt = String::with_capacity(640);
    let fixed = req.vitals.as_ref().and_then(|v| v.camera_mount)
        == Some(mouse_sim::rig::CameraMount::Fixed);
    if fixed {
        prompt.push_str("The camera is fixed facing forward. It cannot pan or tilt. Its exact view angles are uncalibrated. Only describe visible coverage.\n");
    }
    let mission = if req.mission.trim().is_empty() {
        "Explore the room efficiently, prioritizing doorways, open floor, and unseen areas."
    } else {
        req.mission.trim()
    };
    let _ = writeln!(prompt, "User prompt / mission: {mission}");
    let _ = writeln!(
        prompt,
        "Rover pose: x={:+.2}m, y={:+.2}m, heading={:.1} deg (map rev {}).",
        req.pose.x_m, req.pose.y_m, req.pose.heading_deg, req.map_revision
    );
    if let Some(clr) = req.forward_clearance_m {
        let _ = writeln!(prompt, "Forward LiDAR clearance: {clr:.2} m.");
    }
    if let Some(v) = &req.vitals {
        let mut parts = Vec::new();
        if let Some(volts) = v.battery_v {
            parts.push(format!("measured_battery={volts:.2}V"));
        }
        if let Some(lvl) = &v.battery_level {
            parts.push(format!("battery_level={lvl}"));
        }
        if let Some(soc) = v.soc_pct {
            let rt = v
                .remaining_minutes
                .map(|m| {
                    let tot = m.max(0.0).round() as u64;
                    format!(", ~{}h{:02}m remaining", tot / 60, tot % 60)
                })
                .unwrap_or_default();
            parts.push(format!(
                "estimated_battery={soc:.0}%{rt} (uncalibrated 3S model)"
            ));
        }
        if let Some(w) = v.power_w {
            parts.push(format!("measured_bus_load={w:.1}W (system consumption)"));
        }
        if let Some(st) = &v.power_state {
            parts.push(format!(
                "charging_estimate={st} (inferred from voltage trend)"
            ));
        }
        if let Some(ts) = &v.tether_state {
            let src = v
                .tether_source
                .as_deref()
                .map(|s| format!(" source={s}"))
                .unwrap_or_default();
            parts.push(format!("tether_state={ts}{src}"));
        }
        if let Some(s) = v.cycle_duration_s {
            parts.push(format!("cycle={}m{}s", s / 60, s % 60));
        }
        if !fixed && let (Some(p), Some(t)) = (v.gimbal_pan_deg, v.gimbal_tilt_deg) {
            parts.push(format!("gimbal=pan {p:+.0}deg/tilt {t:+.0}deg"));
        }
        if let Some(temp) = v.cpu_temp_c {
            parts.push(format!("cpu_temp={temp:.1}C"));
        }
        if !parts.is_empty() {
            let _ = writeln!(prompt, "Onboard vitals: {}.", parts.join(", "));
        }
    }
    if req.candidates.is_empty() {
        let _ = writeln!(
            prompt,
            "No frontier candidate list was supplied; set chosen_candidate to null and suggest a relative bearing_deg (-180..+180) worth investigating."
        );
    } else {
        let _ = writeln!(
            prompt,
            "Candidate viewpoints from 2D occupancy map (choose one ID for chosen_candidate):"
        );
        for c in &req.candidates {
            let dir = if c.rel_bearing_deg < -15.0 {
                "left"
            } else if c.rel_bearing_deg > 15.0 {
                "right"
            } else {
                "ahead"
            };
            let _ = writeln!(
                prompt,
                "- {} ({}): {:+.0} deg ({dir}), travel {:.2} m, predicted new area {:.2} m^2",
                c.id, c.kind, c.rel_bearing_deg, c.travel_m, c.predicted_new_m2
            );
        }
    }

    let mut content_parts = Vec::with_capacity(1 + req.frames.len() * 2);
    content_parts.push(json!({ "type": "text", "text": prompt }));
    for frame in &req.frames {
        content_parts.push(json!({
            "type": "text",
            "text": if fixed {
                "Fixed forward view".to_owned()
            } else {
                format!("Camera view '{}' (pan {:+.0} deg, tilt {:+.0} deg):",
                    frame.label, frame.pan_deg, frame.tilt_deg)
            },
        }));
        let b64 = base64_encode(&frame.jpeg_bytes);
        content_parts.push(json!({
            "type": "image_url",
            "image_url": { "url": format!("data:image/jpeg;base64,{b64}") },
        }));
    }

    json!({
        "model": model,
        "temperature": 0.2,
        "max_tokens": 512,
        "reasoning_effort": "low",
        "messages": [
            { "role": "system", "content": system_prompt },
            { "role": "user", "content": content_parts }
        ]
    })
}

/// Extract assistant text content from an OpenAI-compatible `/v1/chat/completions` JSON response.
pub fn extract_completion_text(response_json: &str) -> Result<(String, Option<String>), String> {
    let root: Value = serde_json::from_str(response_json)
        .map_err(|e| format!("invalid VLM JSON response: {e}"))?;
    if let Some(err) = root.get("error") {
        let msg = err
            .get("message")
            .and_then(Value::as_str)
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| err.to_string());
        return Err(format!("VLM server error: {msg}"));
    }
    let model = root
        .get("model")
        .and_then(Value::as_str)
        .map(ToOwned::to_owned);
    let msg = root
        .get("choices")
        .and_then(Value::as_array)
        .and_then(|arr| arr.first())
        .and_then(|c| c.get("message"))
        .ok_or_else(|| "missing choices[0].message in VLM response".to_owned())?;

    let text = match msg.get("content") {
        Some(Value::String(s)) if !s.trim().is_empty() => s.clone(),
        Some(Value::Array(parts)) => parts
            .iter()
            .filter_map(|p| p.get("text").and_then(Value::as_str))
            .collect::<Vec<_>>()
            .join("\n"),
        _ => msg
            .get("reasoning_content")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_owned(),
    };
    if text.trim().is_empty() {
        return Err("VLM returned empty message content".to_owned());
    }
    Ok((text, model))
}

/// Parse raw assistant text into a validated `VlmDecision`, stripping `<think>` blocks
/// or markdown code fences and rejecting any hallucinated candidate ID not in `allowed_candidates`.
pub fn parse_vlm_decision(
    raw_content: &str,
    map_revision: u64,
    model: String,
    latency_ms: u64,
    allowed_candidates: &[VlmCandidateSummary],
) -> VlmDecision {
    let cleaned = strip_thinking_and_fences(raw_content);
    let parsed_obj = extract_first_json_object(&cleaned)
        .and_then(|slice| serde_json::from_str::<Value>(slice).ok());

    if let Some(v) = parsed_obj {
        let answer = v
            .get("answer")
            .and_then(Value::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty() && !s.eq_ignore_ascii_case("null"))
            .map(ToOwned::to_owned);
        let scene_summary = v
            .get("scene_summary")
            .and_then(Value::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| cleaned.trim())
            .to_owned();
        let landmarks = v
            .get("landmarks")
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .take(8)
                    .map(ToOwned::to_owned)
                    .collect::<Vec<_>>()
            })
            .unwrap_or_default();
        let raw_choice = v
            .get("chosen_candidate")
            .and_then(Value::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty() && !s.eq_ignore_ascii_case("null"));
        // Reject hallucinated candidate IDs not present in the frozen candidate list.
        let chosen_candidate = raw_choice.and_then(|id| {
            allowed_candidates
                .iter()
                .find(|c| c.id.eq_ignore_ascii_case(id))
                .map(|c| c.id.clone())
        });
        let suggested_bearing_deg = v
            .get("suggested_bearing_deg")
            .and_then(Value::as_f64)
            .filter(|b| b.is_finite())
            .map(|b| b.clamp(-180.0, 180.0));
        let confidence = v
            .get("confidence")
            .and_then(Value::as_f64)
            .filter(|c| c.is_finite())
            .map_or(0.5, |c| c.clamp(0.0, 1.0));
        let reason = v
            .get("reason")
            .and_then(Value::as_str)
            .map(str::trim)
            .unwrap_or("")
            .to_owned();

        return VlmDecision {
            map_revision,
            model,
            latency_ms,
            answer,
            scene_summary,
            landmarks,
            chosen_candidate,
            suggested_bearing_deg,
            confidence,
            reason,
            raw_content: raw_content.to_owned(),
        };
    }

    VlmDecision {
        map_revision,
        model,
        latency_ms,
        answer: None,
        scene_summary: cleaned.trim().to_owned(),
        landmarks: Vec::new(),
        chosen_candidate: None,
        suggested_bearing_deg: None,
        confidence: 0.3,
        reason: "plain-text VLM reply (no JSON object found)".to_owned(),
        raw_content: raw_content.to_owned(),
    }
}

fn strip_thinking_and_fences(raw: &str) -> String {
    let mut s = raw.trim().to_owned();
    while let (Some(a), Some(b)) = (s.find("<think>"), s.find("</think>")) {
        if b > a {
            s.replace_range(a..b + "</think>".len(), "");
        } else {
            break;
        }
    }
    let trimmed = s.trim();
    if let Some(rest) = trimmed.strip_prefix("```") {
        let after_lang = rest.find('\n').map_or(rest, |i| &rest[i + 1..]);
        if let Some(body) = after_lang.strip_suffix("```") {
            return body.trim().to_owned();
        }
    }
    trimmed.to_owned()
}

fn extract_first_json_object(s: &str) -> Option<&str> {
    let start = s.find('{')?;
    let mut depth = 0usize;
    let mut in_str = false;
    let mut escape = false;
    for (idx, ch) in s[start..].char_indices() {
        if in_str {
            if escape {
                escape = false;
            } else if ch == '\\' {
                escape = true;
            } else if ch == '"' {
                in_str = false;
            }
            continue;
        }
        match ch {
            '"' => in_str = true,
            '{' => depth += 1,
            '}' => {
                depth = depth.saturating_sub(1);
                if depth == 0 {
                    return Some(&s[start..=start + idx]);
                }
            }
            _ => {}
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn base64_encodes_rfc4648_test_vectors() {
        assert_eq!(base64_encode(b""), "");
        assert_eq!(base64_encode(b"f"), "Zg==");
        assert_eq!(base64_encode(b"fo"), "Zm8=");
        assert_eq!(base64_encode(b"foo"), "Zm9v");
        assert_eq!(base64_encode(b"foobar"), "Zm9vYmFy");
    }

    #[test]
    fn frozen_map_appends_png_and_rejects_a_stale_revision_or_wrong_label() {
        use mouse_sim::{
            frontier::{ExplorePolicy, recommend_views},
            occupancy::{Mount, OccupancyGrid},
            patrol::DynamicRoom,
        };
        let mut grid = OccupancyGrid::centered(2.5, 0.05);
        let pose = Pose::default();
        let mount = Mount::mouse();
        grid.integrate_scan(
            pose,
            &mount,
            &DynamicRoom::default().simulate_scan(pose, &mount),
        );
        let views = recommend_views(&grid, pose, &mount, ExplorePolicy::Geometry);
        assert!(!views.is_empty());
        let mut map = map_render::snapshot(&grid, pose, 0., 68., &[], &views, &[]);
        let req = VlmAdvisorRequest {
            pose,
            map_revision: map.revision,
            mission: "explore".into(),
            forward_clearance_m: None,
            vitals: None,
            candidates: views
                .iter()
                .map(|v| VlmCandidateSummary::from_candidate(pose, v, grid.cell_m()))
                .collect(),
            frames: vec![],
        };
        let payload = build_chat_completion_payload_with_map("vision", &req, &map).unwrap();
        assert!(
            payload["messages"][1]["content"][2]["image_url"]["url"]
                .as_str()
                .unwrap()
                .starts_with("data:image/png;base64,iVBOR")
        );
        let mut fixed = req.clone();
        fixed.vitals = Some(VlmVitals {
            camera_mount: Some(mouse_sim::rig::CameraMount::Fixed),
            ..Default::default()
        });
        let fixed_payload = build_chat_completion_payload_with_map("vision", &fixed, &map).unwrap();
        let mut without_cone = map.clone();
        without_cone.pan_deg = None;
        without_cone.camera_fov_deg = None;
        assert_eq!(
            fixed_payload["messages"][1]["content"][2]["image_url"]["url"],
            format!(
                "data:image/png;base64,{}",
                base64_encode(&map_render::render_png(&without_cone).unwrap())
            )
        );
        map.revision += 1;
        assert!(build_chat_completion_payload_with_map("vision", &req, &map).is_err());
        map.revision -= 1;
        map.viewpoints[0].id = "Z".into();
        assert!(build_chat_completion_payload_with_map("vision", &req, &map).is_err());
    }

    #[test]
    fn builds_multimodal_payload_and_validates_decision_against_candidates() {
        let cands = vec![
            VlmCandidateSummary {
                id: "A".into(),
                kind: "Frontier".into(),
                rel_bearing_deg: -40.0,
                travel_m: 0.75,
                predicted_new_m2: 1.4,
            },
            VlmCandidateSummary {
                id: "B".into(),
                kind: "Frontier".into(),
                rel_bearing_deg: 35.0,
                travel_m: 0.90,
                predicted_new_m2: 0.8,
            },
        ];
        let req = VlmAdvisorRequest {
            map_revision: 42,
            mission: "Find the open doorway".into(),
            pose: Pose::default(),
            forward_clearance_m: Some(0.85),
            vitals: Some(VlmVitals {
                battery_v: Some(12.15),
                power_state: Some("charging".into()),
                tether_state: Some("connected".into()),
                tether_source: Some("inferred_charging".into()),
                ..VlmVitals::default()
            }),
            candidates: cands.clone(),
            frames: vec![VlmFrame {
                label: "center".into(),
                pan_deg: 0.0,
                tilt_deg: 5.0,
                jpeg_bytes: vec![0xff, 0xd8, 0xff, 0xd9],
            }],
        };

        let payload = build_chat_completion_payload("vision-model", &req);
        assert_eq!(payload["model"], "vision-model");
        let user_content = payload["messages"][1]["content"].as_array().unwrap();
        assert_eq!(user_content.len(), 3);
        let text = user_content[0]["text"].as_str().unwrap();
        assert!(text.contains("charging_estimate=charging (inferred from voltage trend)"));
        assert!(text.contains("tether_state=connected source=inferred_charging"));
        assert!(!text.contains("untethered"));
        assert!(
            user_content[2]["image_url"]["url"]
                .as_str()
                .unwrap()
                .starts_with("data:image/jpeg;base64,/9j/")
        );

        let mut fixed = req.clone();
        let vitals = fixed.vitals.as_mut().unwrap();
        vitals.camera_mount = Some(mouse_sim::rig::CameraMount::Fixed);
        vitals.gimbal_pan_deg = Some(-45.);
        vitals.gimbal_tilt_deg = Some(20.);
        let payload = build_chat_completion_payload("vision-model", &fixed);
        let content = &payload["messages"][1]["content"];
        assert!(content[0]["text"].as_str().unwrap().contains("cannot pan"));
        assert!(!content[0]["text"].as_str().unwrap().contains("gimbal="));
        assert_eq!(content[1]["text"], "Fixed forward view");

        let reply = "<think>Doorway on left matches A</think>\n```json\n{\"answer\":\"Yes, I am charging at 12.15 V.\",\"scene_summary\":\"A doorway is open on the left.\",\"landmarks\":[\"doorway\",\"chair\"],\"chosen_candidate\":\"a\",\"suggested_bearing_deg\":-40,\"confidence\":0.88,\"reason\":\"Open hallway visible left\"}\n```";
        let dec = parse_vlm_decision(reply, 42, "vision-model".into(), 310, &cands);
        assert_eq!(
            dec.answer.as_deref(),
            Some("Yes, I am charging at 12.15 V.")
        );
        assert_eq!(dec.chosen_candidate.as_deref(), Some("A"));
        assert_eq!(dec.landmarks, vec!["doorway", "chair"]);
        assert!((dec.confidence - 0.88).abs() < 1e-6);

        let bad = r#"{"scene_summary":"Wall","landmarks":[],"chosen_candidate":"Z","confidence":0.9,"reason":"Hallucinated"}"#;
        let dec_bad = parse_vlm_decision(bad, 42, "vision-model".into(), 200, &cands);
        assert_eq!(dec_bad.chosen_candidate, None);
    }
}
