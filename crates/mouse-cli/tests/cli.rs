use std::process::Command;

#[test]
fn reports_both_possible_results_for_each_screen_position() {
    let run = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args(["gym", "one-more-scan"])
        .output()
        .unwrap();
    assert!(run.status.success());
    let table = String::from_utf8(run.stdout).unwrap();
    let rows: Vec<_> = table
        .lines()
        .skip(2)
        .map(|line| line.split_whitespace().collect::<Vec<_>>().join(" "))
        .collect();
    assert_eq!(
        rows,
        [
            "Left Present 0.60 m Unknown 0.72 m Unknown 1.44 m Occupied",
            "Left Absent 0.60 m Unknown 0.72 m Unknown 2.16 m Clear",
            "Right Present 0.60 m Unknown 1.44 m Occupied 0.72 m Unknown",
            "Right Absent 0.60 m Unknown 2.16 m Clear 0.72 m Unknown",
        ]
    );
}

#[test]
fn rejects_an_unknown_gym() {
    let run = Command::new(env!("CARGO_BIN_EXE_mouse"))
        .args(["gym", "no-such-gym"])
        .output()
        .unwrap();
    assert_eq!(run.status.code(), Some(2));
    assert!(String::from_utf8(run.stderr).unwrap().contains("Usage:"));
}
