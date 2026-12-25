use super::pseudo_terminal;
use moused::daemon::{DaemonConfig, ImuFlightConfig, run_daemon_with_listeners};
use serde_json::{Value, json};
use std::{
    fs,
    io::{Read, Write},
    net::{SocketAddr, TcpListener, TcpStream},
    process::Command,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

fn status(addr: SocketAddr) -> Value {
    let mut s = TcpStream::connect(addr).unwrap();
    s.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
    write!(s, "GET /status HTTP/1.1\r\nHost: localhost\r\n\r\n").unwrap();
    let mut response = String::new();
    s.read_to_string(&mut response).unwrap();
    serde_json::from_str(response.split_once("\r\n\r\n").unwrap().1).unwrap()
}

#[test]
fn imu_recorder_rejects_missing_arguments_and_non_live_modes() {
    for args in [
        &["--daemon", "--imu-flight", "study"][..],
        &["--imu-flight", "study", "dir"],
        &["--daemon", "--imu-flight", "study", "--camera", "none"],
        &["--daemon", "--imu-flight", "study", "dir", "--uart", "none"],
        &[
            "--daemon",
            "--imu-flight",
            "study",
            "dir",
            "--replay",
            "stream",
        ],
        &["--daemon", "--imu-flight", "study", "dir", "--stdio"],
        &[
            "--daemon",
            "--imu-flight",
            "study",
            "dir",
            "--max-clients",
            "1",
        ],
    ] {
        let out = Command::new(env!("CARGO_BIN_EXE_moused"))
            .args(args)
            .output()
            .unwrap();
        assert_eq!(out.status.code(), Some(2), "{args:?}");
        assert!(String::from_utf8_lossy(&out.stderr).contains("--imu-flight"));
    }
}

#[test]
fn standby_keeps_recording_uart_and_shutdown_flushes_one_partial_clip() {
    let dir = std::env::temp_dir().join(format!("mouse-flight-pty-{}", std::process::id()));
    fs::create_dir(&dir).unwrap();
    let study = dir.join("study.json");
    let g = |v: [i32; 3]| json!({"mean_counts":v,"samples":60,"rms_fraction":0.01});
    let refs = |z| json!({"level":g([0,0,z]),"front_up":g([800,0,z-35]),"left_up":g([0,625,z-24])});
    fs::write(
        &study,
        json!({
            "schema":"mouse.imu.study.v1","reference":refs(8200),"high":refs(8900),
            "high_offset_counts":[0,0,700]
        })
        .to_string(),
    )
    .unwrap();

    let (_lidar, lidar_path) = pseudo_terminal();
    let (mut uart, uart_path) = pseudo_terminal();
    let tcp = TcpListener::bind("127.0.0.1:0").unwrap();
    let http = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = http.local_addr().unwrap();
    let stop = Arc::new(AtomicBool::new(false));
    let stop_bg = stop.clone();
    let cfg = DaemonConfig {
        lidar_dev: lidar_path,
        uart_dev: Some(uart_path),
        camera_dev: None,
        usb_power_control: false,
        status_interval_secs: 0,
        idle_standby_secs: 1,
        enable_motion: false,
        imu_flight: Some(ImuFlightConfig {
            study,
            directory: dir.clone(),
        }),
        ..Default::default()
    };
    let daemon = thread::spawn(move || run_daemon_with_listeners(cfg, tcp, Some(http), stop_bg));
    let deadline = Instant::now() + Duration::from_secs(5);
    while status(addr)["standby"]["mode"] != "standby" {
        assert!(Instant::now() < deadline, "recorder prevented idle standby");
        thread::sleep(Duration::from_millis(50));
    }
    // The UART reader discards the first fragment on each open.
    writeln!(uart).unwrap();
    for i in 0..120 {
        let z = if i < 60 { 8900 } else { 8200 };
        let p = json!({"T":1001,"seq":i,"ms":50*i,"fw":7,"pl":0,"pr":0,"stall":0,
            "stalls":0,"rec_l":0,"rec_r":0,
            "L":0,"R":0,"el":-4,"er":3,"gx":1,"gy":-2,"gz":-1,
            "ax":i%3,"ay":0,"az":z+i%2,"v":1150,"pan":0,"tilt":0,"odl":0,"odr":0});
        writeln!(uart, "{p}").unwrap();
        if i % 8 == 7 {
            thread::sleep(Duration::from_millis(10));
        }
    }
    let deadline = Instant::now() + Duration::from_secs(3);
    let last = loop {
        let s = status(addr);
        if s["imu_flight"]["processed_total"] == 120 || Instant::now() >= deadline {
            break s;
        }
        thread::sleep(Duration::from_millis(20));
    };
    stop.store(true, Ordering::Relaxed);
    daemon.join().unwrap().unwrap();
    assert_eq!(last["clients"], 0);
    assert_eq!(last["standby"]["mode"], "standby");
    assert_eq!(last["telemetry_total"], 120);
    assert_eq!(
        last["imu_flight"],
        json!({
            "processed_total":120,"pending":true,"dropped_total":0,"missing_raw_total":0,
            "saved_total":0,"storage_errors_total":0
        })
    );
    let clips = dir.join("imu-flight-v1");
    assert_eq!(fs::read_dir(&clips).unwrap().count(), 1);
    let saved: Value =
        serde_json::from_slice(&fs::read(clips.join("clip-00.json")).unwrap()).unwrap();
    assert_eq!(saved["schema"], "mouse.imu.flight.v1");
    assert_eq!(saved["started_unix_s"], last["started_unix_s"]);
    assert_eq!(saved["truncated"], true);
    assert_eq!(saved["records"].as_array().unwrap().len(), 120);
    assert_eq!(saved["changes"].as_array().unwrap().len(), 1);
    assert_eq!(saved["changes"][0]["previous"], "high");
    assert_eq!(saved["changes"][0]["current"], "reference");
    fs::remove_dir_all(dir).unwrap();
}
