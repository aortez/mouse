//! Check the actual service template and CLI without connecting to a rover.
use std::{path::Path, process::Command};

fn script(name: &str) -> std::path::PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../scripts")
        .join(name)
}

#[test]
fn both_service_profiles_pin_geometry_and_matching_devices() {
    for (profile, camera, mic, tof) in [
        ("original", "/dev/mouse-camera", "Camera", "none"),
        ("centered", "rpicam", "Device", "auto"),
    ] {
        let out = Command::new("bash")
            .arg(script("deploy-moused.sh"))
            .args(["--print-unit", "--profile", profile])
            .output()
            .unwrap();
        assert!(out.status.success(), "{out:?}");
        let text = String::from_utf8(out.stdout).unwrap();
        assert!(!text.contains("__MOUSE_"));
        assert!(text.contains(&format!(
            "Environment=MOUSE_EXPECTED_SENSOR_RIG={profile}\n"
        )));
        let argv: Vec<_> = text
            .split_once("ExecStart=")
            .unwrap()
            .1
            .split_once("\n#")
            .unwrap()
            .0
            .split_whitespace()
            .filter(|s| *s != "\\")
            .collect();
        assert!(argv.contains(&"--enable-motion"));
        for (flag, value) in [
            ("--sensor-rig", profile),
            ("--camera", camera),
            ("--tof", tof),
            ("--acoustic-device", &format!("hw:CARD={mic},DEV=0")),
            ("--lidar", "/dev/mouse-lidar"),
        ] {
            assert_eq!(argv.iter().filter(|s| **s == flag).count(), 1);
            assert!(
                argv.windows(2).any(|pair| pair == [flag, value]),
                "{flag} {value}"
            );
        }
    }
    for args in [
        vec!["--print-unit"],
        vec!["--print-unit", "--profile", "unknown"],
    ] {
        let out = Command::new("bash")
            .arg(script("deploy-moused.sh"))
            .args(args)
            .output()
            .unwrap();
        assert_eq!(out.status.code(), Some(2));
    }
}

#[test]
fn ambiguous_live_motion_is_rejected_before_device_access() {
    for (flags, expected, message) in [
        (vec![], None, "requires an explicit"),
        (
            vec!["--sensor-rig", "original"],
            Some("centered"),
            "disagrees",
        ),
        (
            vec!["--sensor-rig", "centered"],
            Some("original"),
            "disagrees",
        ),
        (
            vec!["--sensor-rig", "original", "--sensor-rig", "centered"],
            None,
            "exactly once",
        ),
    ] {
        let mut cmd = Command::new(env!("CARGO_BIN_EXE_moused"));
        cmd.env_remove("MOUSE_EXPECTED_SENSOR_RIG");
        if let Some(e) = expected {
            cmd.env("MOUSE_EXPECTED_SENSOR_RIG", e);
        }
        let out = cmd
            .args([
                "--enable-motion",
                "--lidar",
                "none",
                "--uart",
                "none",
                "--terrain-calibration",
                "missing",
            ])
            .args(flags)
            .output()
            .unwrap();
        assert_eq!(out.status.code(), Some(2));
        assert!(
            String::from_utf8_lossy(&out.stderr).contains(message),
            "{out:?}"
        );
    }
}

#[test]
fn legacy_step_script_does_not_accept_centered_or_implicit_rigs() {
    for args in [vec![], vec!["--sensor-rig", "centered"]] {
        let out = Command::new("python3")
            .arg("-B")
            .arg(script("step_guard.py"))
            .args(["--worker", "missing", "--move", "forward:0.1"])
            .args(args)
            .output()
            .unwrap();
        assert_eq!(out.status.code(), Some(2));
        assert!(String::from_utf8_lossy(&out.stderr).contains("--sensor-rig"));
    }
}
