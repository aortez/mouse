use std::process::Command;

fn brain() -> Command {
    let mut command = Command::new(env!("CARGO_BIN_EXE_mouse"));
    command.args(["gym", "brain"]);
    command
}

#[test]
fn the_offline_experiment_checks_replay_before_emitting_training_inputs() {
    let summary = brain().output().unwrap();
    assert!(summary.status.success());
    let text = String::from_utf8(summary.stdout).unwrap();
    assert!(text.contains("4 scans match session replay"));
    let run = || {
        brain()
            .args(["--goal", "-0.2,0.5", "--ndjson"])
            .output()
            .unwrap()
    };
    let output = run();
    assert!(output.status.success());
    assert_eq!(output.stdout, run().stdout);
    let rows: Vec<serde_json::Value> = std::str::from_utf8(&output.stdout)
        .unwrap()
        .lines()
        .map(|s| serde_json::from_str(s).unwrap())
        .collect();
    assert_eq!(rows.len(), 4);
    for row in &rows {
        assert_eq!(row["schema"], "mouse.polar.v1");
        assert_eq!(row["source"], "simulation");
        assert_eq!(row["status"], "ok");
        assert_eq!(row["features"].as_array().unwrap().len(), 111);
        assert_eq!(row["nav_output"].as_array().unwrap().len(), 2);
        assert_eq!(row["goal_xy_m"], serde_json::json!([-0.2, 0.5]));
        assert_eq!(row["candidates"][0]["id"], "A");
        assert!(row.get("world_segments").is_none());
    }
    assert_eq!(rows[1]["integrated"], false);
    assert_eq!(rows[1]["map_revision"], 1);
    assert_eq!(rows[2]["seq"], 4);
    assert_eq!(rows[2]["missing_before"], 1);
    assert_eq!(rows[2]["age_ms"], 40);
    assert_eq!(rows[3]["map_epoch"], 1);
    assert_eq!(rows[3]["map_revision"], 1);
}

#[test]
fn malformed_requests_cannot_fall_back_to_the_demo() {
    for args in [["--goal", "NaN,1"], ["--goal", "2"], ["--rover", "sim"]] {
        let output = brain().args(args).output().unwrap();
        assert_eq!(output.status.code(), Some(2));
        assert!(output.stdout.is_empty());
    }
}
