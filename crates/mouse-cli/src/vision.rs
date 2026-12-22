//! CLI driver for `mouse gym vision`: captures a live frame or 3-view gimbal panorama
//! from Stage 2 `moused` (or loads a local JPEG) and queries any OpenAI-compatible VLM server.

use std::fs;
use std::path::PathBuf;

use mouse_sim::occupancy::Pose;
use mouse_vlm::{
    VlmAdvisorRequest, VlmFrame,
    client::{
        DEFAULT_PANORAMA_VIEWS, VlmEndpoint, capture_gimbal_panorama, fetch_rover_clearance,
        fetch_rover_snapshot, fetch_rover_vitals, list_models, post_rover_chat, request_advice,
    },
};

pub fn run(args: &[String]) -> Result<(), String> {
    let mut rover_http: Option<String> = None;
    let mut image_path: Option<PathBuf> = None;
    let mut vlm_url = std::env::var("MOUSE_VLM_URL").ok();
    let mut vlm_model = std::env::var("MOUSE_VLM_MODEL").ok();
    let mut api_key = std::env::var("MOUSE_VLM_API_KEY").ok();
    let mut mission =
        String::from("Describe what is visible and suggest the best direction to explore.");
    let mut panorama = false;
    let mut list_only = false;
    let mut as_json = false;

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
            "--rover" => rover_http = Some(next_val(&mut i)?),
            "--image" => image_path = Some(PathBuf::from(next_val(&mut i)?)),
            "--vlm-url" => vlm_url = Some(next_val(&mut i)?),
            "--vlm-model" => vlm_model = Some(next_val(&mut i)?),
            "--api-key" => api_key = Some(next_val(&mut i)?),
            "--mission" => mission = next_val(&mut i)?,
            "--panorama" => panorama = true,
            "--list-models" => list_only = true,
            "--json" => as_json = true,
            other => return Err(format!("unknown gym vision option: {other}")),
        }
        i += 1;
    }

    let base_url = vlm_url
        .filter(|s| !s.trim().is_empty())
        .ok_or_else(|| "missing --vlm-url (or MOUSE_VLM_URL env var)".to_owned())?;
    let endpoint = VlmEndpoint {
        base_url,
        model: vlm_model.filter(|s| !s.trim().is_empty()),
        api_key: api_key.filter(|s| !s.trim().is_empty()),
        session_id: std::env::var("MOUSE_VLM_SESSION_ID").ok(),
    };

    if list_only {
        let models = list_models(&endpoint)?;
        if as_json {
            println!(
                "{}",
                serde_json::to_string_pretty(&models).map_err(|e| e.to_string())?
            );
        } else {
            for m in models {
                println!("{m}");
            }
        }
        return Ok(());
    }

    let rover_for_log = rover_http.clone();
    let (frames, clearance_m, vitals) = if let Some(path) = image_path {
        let bytes = fs::read(&path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        (
            vec![VlmFrame {
                label: path
                    .file_name()
                    .and_then(|n| n.to_str())
                    .unwrap_or("image")
                    .to_owned(),
                pan_deg: 0.0,
                tilt_deg: 0.0,
                jpeg_bytes: bytes,
            }],
            None,
            None,
        )
    } else if let Some(rover) = rover_http {
        let clr = fetch_rover_clearance(&rover);
        let vitals = fetch_rover_vitals(&rover);
        let frames = if panorama {
            capture_gimbal_panorama(&rover, &DEFAULT_PANORAMA_VIEWS)?
        } else {
            let (_, bytes) = fetch_rover_snapshot(&rover)?;
            vec![VlmFrame {
                label: "forward".to_owned(),
                pan_deg: 0.0,
                tilt_deg: 0.0,
                jpeg_bytes: bytes,
            }]
        };
        (frames, clr, vitals)
    } else {
        return Err("provide --rover HOST:7421 or --image FILE.jpg (or --list-models)".to_owned());
    };

    let mission_for_log = mission.clone();
    let vitals_for_log = vitals.clone();
    let req = VlmAdvisorRequest {
        map_revision: 0,
        mission,
        pose: Pose::default(),
        forward_clearance_m: clearance_m,
        vitals,
        candidates: Vec::new(),
        frames,
    };
    let decision = request_advice(&endpoint, &req)?;
    if let Some(rover) = rover_for_log.as_deref() {
        let _ = post_rover_chat(
            rover,
            "vision-cli",
            &mission_for_log,
            vitals_for_log.as_ref(),
            &decision,
        );
    }

    if as_json {
        println!(
            "{}",
            serde_json::to_string_pretty(&decision).map_err(|e| e.to_string())?
        );
    } else {
        println!(
            "VLM Vision ({}, {} ms, conf {:.0}%)",
            decision.model,
            decision.latency_ms,
            decision.confidence * 100.0
        );
        if let Some(ans) = &decision.answer {
            println!("Answer:    {ans}");
        }
        println!("Scene:     {}", decision.scene_summary);
        if !decision.landmarks.is_empty() {
            println!("Landmarks: {}", decision.landmarks.join(", "));
        }
        if let Some(b) = decision.suggested_bearing_deg {
            println!("Bearing:   {b:+.0} deg (clockwise from forward)");
        }
        if !decision.reason.is_empty() {
            println!("Reason:    {}", decision.reason);
        }
    }
    Ok(())
}
