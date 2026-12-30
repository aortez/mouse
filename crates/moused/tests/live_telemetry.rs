#![cfg(target_os = "linux")]

use std::fs::File;
use std::io::{self, BufRead, BufReader, Write};
use std::os::fd::{AsRawFd, FromRawFd};
use std::process::{Command, Stdio};
use std::ptr;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, mpsc};
use std::thread;
use std::time::{Duration, Instant};

use moused::{ServicePauseGuard, StreamEvent, stream_live_session};

fn pseudo_terminal() -> (File, String) {
    let (mut master, mut slave) = (-1, -1);
    // SAFETY: Both outputs are writable, and null requests the default PTY settings.
    let rc = unsafe {
        libc::openpty(
            &mut master,
            &mut slave,
            ptr::null_mut(),
            ptr::null(),
            ptr::null(),
        )
    };
    assert_eq!(rc, 0, "openpty: {}", io::Error::last_os_error());
    // SAFETY: openpty returned two fresh descriptors, each transferred exactly once.
    let (master, slave) = unsafe { (File::from_raw_fd(master), File::from_raw_fd(slave)) };
    let path = std::fs::read_link(format!("/proc/self/fd/{}", slave.as_raw_fd())).unwrap();
    (master, path.into_os_string().into_string().unwrap())
}

#[test]
fn pico_stream_reopens_and_delivers_padded_frames_without_motion_or_feedback() {
    use std::io::Read;
    use std::net::{TcpListener, TcpStream};

    let (_lidar, lidar_path) = pseudo_terminal();
    let (mut pico, pico_path) = pseudo_terminal();
    for distance in [300, 600] {
        let tcp = TcpListener::bind("127.0.0.1:0").unwrap();
        let http = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = http.local_addr().unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = stop.clone();
        let cfg = moused::daemon::DaemonConfig {
            lidar_dev: lidar_path.clone(),
            uart_dev: None,
            tof_dev: Some(pico_path.clone()),
            camera_dev: None,
            status_interval_secs: 0,
            enable_motion: false,
            ..Default::default()
        };
        let daemon = thread::spawn(move || {
            moused::daemon::run_daemon_with_listeners(cfg, tcp, Some(http), stop_bg)
        });
        let deadline = Instant::now() + Duration::from_secs(3);
        let mut received = false;
        while Instant::now() < deadline {
            for i in 0..8 {
                write!(pico, "y{i}:0,1,2,3,4,5,6,{distance}, \r\n").unwrap();
            }
            thread::sleep(Duration::from_millis(65));
            let mut s = TcpStream::connect(addr).unwrap();
            s.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
            write!(s, "GET /terrain HTTP/1.1\r\nHost: localhost\r\n\r\n").unwrap();
            let mut response = String::new();
            s.read_to_string(&mut response).unwrap();
            let (_, body) = response.split_once("\r\n\r\n").unwrap();
            let data: serde_json::Value = serde_json::from_str(body).unwrap();
            assert!(data["observation"].is_null());
            if data["depth"]["raw_mm"][7][7] == distance {
                received = true;
                break;
            }
        }
        stop.store(true, Ordering::Relaxed);
        daemon.join().unwrap().unwrap();
        assert!(received, "missing Pico frame at {distance} mm");
    }
}

struct Events {
    line: Vec<u8>,
    sender: mpsc::Sender<StreamEvent>,
}

impl Write for Events {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.line.write(bytes)
    }

    fn flush(&mut self) -> io::Result<()> {
        let event = serde_json::from_slice(&self.line)?;
        self.line.clear();
        self.sender.send(event).map_err(io::Error::other)
    }
}

#[test]
fn live_uart_skips_incomplete_feedback_and_preserves_the_full_imu_line() {
    const TIMEOUT: Duration = Duration::from_secs(3);
    let (_lidar, lidar_path) = pseudo_terminal();
    let (mut uart, uart_path) = pseudo_terminal();
    let stop = Arc::new(AtomicBool::new(false));
    let session_stop = Arc::clone(&stop);
    let (sender, events) = mpsc::channel();
    let session = thread::spawn(move || {
        let mut output = Events {
            line: Vec::new(),
            sender,
        };
        stream_live_session(
            &mut output,
            &lidar_path,
            Some(&uart_path),
            None,
            &session_stop,
            false,
        )
    });

    // Hello is emitted only after both devices have been opened and drained.
    assert!(
        matches!(events.recv_timeout(TIMEOUT).unwrap(), StreamEvent::Hello { source, .. } if source == "live")
    );
    let incomplete = r#"{"T":1001,"R":0,"v":1100,"odl":0,"odr":0,"pan":0,"tilt":0,"gz":0}"#;
    let complete = concat!(
        r#"{"T":1001,"L":0.125,"R":0,"v":1115,"odl":1,"odr":0,"pan":0,"tilt":0,"#,
        r#""ax":7,"ay":8,"az":9,"gx":10,"gy":11,"gz":-231,"mx":12,"my":13,"mz":14}"#,
        "\r\n"
    );
    write!(uart, "{incomplete}\n{complete}").unwrap();
    let event = events.recv_timeout(TIMEOUT).unwrap();
    stop.store(true, Ordering::Relaxed);
    assert!(matches!(
        events.recv_timeout(TIMEOUT),
        Err(mpsc::RecvTimeoutError::Disconnected)
    ));
    session.join().unwrap().unwrap();

    let StreamEvent::Telemetry {
        l_mps,
        gz_raw,
        raw_esp32,
        ..
    } = event
    else {
        panic!("expected telemetry, got {event:?}");
    };
    assert_eq!(l_mps, 0.125);
    assert_eq!(gz_raw, -231);
    assert_eq!(raw_esp32.as_deref(), Some(complete));
}

fn feed_uart_until_pipe_fills(
    mut uart: File,
    stop_feed: Arc<AtomicBool>,
) -> thread::JoinHandle<()> {
    let line = concat!(
        r#"{"T":1001,"L":0,"R":0,"v":1180,"odl":0,"odr":0,"#,
        r#""ax":0,"ay":0,"az":8700,"gx":0,"gy":0,"gz":-5,"mx":0,"my":0,"mz":0}"#,
        "\r\n"
    );
    // Keep the PTY master nonblocking so the test feeder never blocks in kernel write()
    // once moused stops draining the slave side.
    unsafe {
        let flags = libc::fcntl(uart.as_raw_fd(), libc::F_GETFL);
        if flags >= 0 {
            let _ = libc::fcntl(uart.as_raw_fd(), libc::F_SETFL, flags | libc::O_NONBLOCK);
        }
    }
    thread::spawn(move || {
        // Send enough telemetry to overflow a 64 KiB Linux stdout pipe while keeping the writer
        // alive until the test ends.
        while !stop_feed.load(Ordering::Relaxed) {
            match uart.write(line.as_bytes()) {
                Ok(_) => {}
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => {}
                Err(_) => break,
            }
            thread::sleep(Duration::from_millis(1));
        }
    })
}

fn wait_exit(child: &mut std::process::Child, max_wait: Duration) -> std::process::ExitStatus {
    let deadline = Instant::now() + max_wait;
    loop {
        if let Some(status) = child.try_wait().unwrap() {
            return status;
        }
        assert!(
            Instant::now() < deadline,
            "moused remained blocked past {max_wait:?}"
        );
        thread::sleep(Duration::from_millis(15));
    }
}

#[test]
fn stalled_stdout_exits_promptly_on_stdin_close_sigterm_and_write_timeout() {
    let bin = env!("CARGO_BIN_EXE_moused");

    // Case 1: stalled stdout reader + stdin closed -> clean exit well under 1.5 s.
    {
        let (_lidar, lidar_path) = pseudo_terminal();
        let (uart, uart_path) = pseudo_terminal();
        let stop_feed = Arc::new(AtomicBool::new(false));
        let mut child = Command::new(bin)
            .args(["--stdio", "--lidar", &lidar_path, "--uart", &uart_path])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped()) // Intentionally never read!
            .stderr(Stdio::piped())
            .spawn()
            .unwrap();
        let stdin = child.stdin.take().unwrap();
        let feeder = feed_uart_until_pipe_fills(uart, Arc::clone(&stop_feed));
        thread::sleep(Duration::from_millis(250));
        drop(stdin);
        let status = wait_exit(&mut child, Duration::from_millis(1500));
        stop_feed.store(true, Ordering::Relaxed);
        let _ = feeder.join();
        assert!(
            status.success(),
            "expected clean exit on stdin EOF, got {status:?}"
        );
    }

    // Case 2: stalled stdout reader + SIGTERM while stdin stays open -> clean exit under 1.5 s.
    {
        let (_lidar, lidar_path) = pseudo_terminal();
        let (uart, uart_path) = pseudo_terminal();
        let stop_feed = Arc::new(AtomicBool::new(false));
        let mut child = Command::new(bin)
            .args(["--stdio", "--lidar", &lidar_path, "--uart", &uart_path])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped()) // Intentionally never read!
            .stderr(Stdio::piped())
            .spawn()
            .unwrap();
        let _stdin = child.stdin.take().unwrap();
        let feeder = feed_uart_until_pipe_fills(uart, Arc::clone(&stop_feed));
        thread::sleep(Duration::from_millis(250));
        // SAFETY: sending SIGTERM to our own spawned child process.
        assert_eq!(
            unsafe { libc::kill(child.id() as libc::pid_t, libc::SIGTERM) },
            0
        );
        let status = wait_exit(&mut child, Duration::from_millis(1500));
        stop_feed.store(true, Ordering::Relaxed);
        let _ = feeder.join();
        assert!(
            status.success(),
            "expected clean exit on SIGTERM, got {status:?}"
        );
    }

    // Case 3: stalled stdout reader with open stdin and no signal -> bounded write timeout exits under 2 s.
    {
        let (_lidar, lidar_path) = pseudo_terminal();
        let (uart, uart_path) = pseudo_terminal();
        let stop_feed = Arc::new(AtomicBool::new(false));
        let mut child = Command::new(bin)
            .args(["--stdio", "--lidar", &lidar_path, "--uart", &uart_path])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped()) // Intentionally never read!
            .stderr(Stdio::piped())
            .spawn()
            .unwrap();
        let _stdin = child.stdin.take().unwrap();
        let feeder = feed_uart_until_pipe_fills(uart, Arc::clone(&stop_feed));
        let status = wait_exit(&mut child, Duration::from_secs(3));
        stop_feed.store(true, Ordering::Relaxed);
        let _ = feeder.join();
        assert_eq!(
            status.code(),
            Some(1),
            "expected non-zero stalled-client timeout exit, got {status:?}"
        );
    }
}

fn proc_state(pid: u32) -> Option<char> {
    let stat = std::fs::read_to_string(format!("/proc/{pid}/stat")).ok()?;
    let after_comm = stat.rsplit_once(')')?.1;
    after_comm.split_whitespace().next()?.chars().next()
}

fn wait_proc_state(pid: u32, want_stopped: bool, timeout: Duration) -> bool {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if let Some(st) = proc_state(pid) {
            let is_stopped = st == 'T' || st == 't';
            if is_stopped == want_stopped {
                return true;
            }
        }
        thread::sleep(Duration::from_millis(15));
    }
    false
}

#[test]
#[ignore = "helper subprocess invoked by service_pause_guard_recovers_target_process_even_after_sigkill"]
fn pause_target_until_killed() {
    let pid: i32 = std::env::var("MOUSED_TEST_PAUSE_PID")
        .unwrap()
        .parse()
        .unwrap();
    let _guard = ServicePauseGuard::acquire_pid(pid).unwrap();
    println!("PAUSED");
    let _ = io::stdout().flush();
    thread::sleep(Duration::from_secs(30));
}

#[test]
fn service_pause_guard_recovers_target_process_even_after_sigkill() {
    let mut target = Command::new("/bin/sleep")
        .arg("60")
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let target_pid = target.id();

    // First verify normal RAII pause and resume.
    {
        let _guard = ServicePauseGuard::acquire_pid(target_pid as i32).unwrap();
        assert!(
            wait_proc_state(target_pid, true, Duration::from_secs(1)),
            "target did not enter stopped state T"
        );
    }
    assert!(
        wait_proc_state(target_pid, false, Duration::from_secs(1)),
        "target did not resume on normal Drop"
    );

    // Next verify independent out-of-process recovery when the holder is killed with SIGKILL.
    let exe = std::env::current_exe().unwrap();
    let mut holder = Command::new(exe)
        .args([
            "--exact",
            "pause_target_until_killed",
            "--ignored",
            "--nocapture",
        ])
        .env("MOUSED_TEST_PAUSE_PID", target_pid.to_string())
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let mut reader = BufReader::new(holder.stdout.take().unwrap());
    let mut line = String::new();
    let deadline = Instant::now() + Duration::from_secs(3);
    loop {
        line.clear();
        let n = reader.read_line(&mut line).unwrap();
        assert!(n > 0, "helper exited before printing PAUSED");
        if line.trim() == "PAUSED" {
            break;
        }
        assert!(Instant::now() < deadline);
    }
    assert!(
        wait_proc_state(target_pid, true, Duration::from_secs(1)),
        "target did not enter stopped state T under helper"
    );

    // Send uncatchable SIGKILL to holder so its Drop cannot execute.
    // SAFETY: sending SIGKILL to our spawned test helper process.
    assert_eq!(
        unsafe { libc::kill(holder.id() as libc::pid_t, libc::SIGKILL) },
        0
    );
    let _ = holder.wait();

    assert!(
        wait_proc_state(target_pid, false, Duration::from_millis(1500)),
        "independent recovery watchdog failed to SIGCONT target after SIGKILL"
    );

    let _ = target.kill();
    let _ = target.wait();
}

#[test]
fn stage2_daemon_writes_init_gimbal_drive_and_shutdown_stop_to_pty() {
    use std::io::Read;
    use std::net::{TcpListener, TcpStream};

    let (_lidar, lidar_path) = pseudo_terminal();
    let (mut uart_master, uart_path) = pseudo_terminal();

    // Nonblocking master read so we can feed telemetry while draining every UART write.
    unsafe {
        let flags = libc::fcntl(uart_master.as_raw_fd(), libc::F_GETFL);
        if flags >= 0 {
            let _ = libc::fcntl(
                uart_master.as_raw_fd(),
                libc::F_SETFL,
                flags | libc::O_NONBLOCK,
            );
        }
    }

    let tcp_l = TcpListener::bind("127.0.0.1:0").unwrap();
    let http_l = TcpListener::bind("127.0.0.1:0").unwrap();
    let http_addr = http_l.local_addr().unwrap();
    let stop = Arc::new(AtomicBool::new(false));
    let stop_bg = Arc::clone(&stop);

    let cfg = moused::daemon::DaemonConfig {
        listen_addr: tcp_l.local_addr().unwrap().to_string(),
        http_addr: Some(http_addr.to_string()),
        lidar_dev: lidar_path,
        uart_dev: Some(uart_path),
        camera_dev: None,
        replay_bytes: None,
        status_interval_secs: 0,
        enable_motion: true,
        ..moused::daemon::DaemonConfig::default()
    };
    let daemon = thread::spawn(move || {
        moused::daemon::run_daemon_with_listeners(cfg, tcp_l, Some(http_l), stop_bg).unwrap();
    });

    let mut captured = String::new();
    let mut buf = [0u8; 2048];
    let mut drain = |master: &mut File, out: &mut String| {
        loop {
            match master.read(&mut buf) {
                Ok(n) if n > 0 => out.push_str(&String::from_utf8_lossy(&buf[..n])),
                _ => break,
            }
        }
    };

    // Wait for ESP32 init sequence (T=4 cmd=0, T=136 cmd=300, T=2 P=360 I=1600).
    let deadline = Instant::now() + Duration::from_secs(3);
    while Instant::now() < deadline && !captured.contains("\"T\":2") {
        drain(&mut uart_master, &mut captured);
        thread::sleep(Duration::from_millis(20));
    }
    assert!(
        captured.contains("\"T\":4,\"cmd\":0"),
        "captured: {captured}"
    );
    assert!(
        captured.contains("\"T\":136,\"cmd\":300"),
        "captured: {captured}"
    );
    assert!(
        captured.contains("\"T\":2,\"P\":360,\"I\":1600"),
        "captured: {captured}"
    );

    // Feed live telemetry lines so /drive preflight sees fresh ESP32 data, then send /gimbal & /drive.
    let tel_line = concat!(
        r#"{"T":1001,"L":0,"R":0,"odl":0,"odr":0,"el":0,"er":0,"v":1180,"#,
        r#""ax":0,"ay":0,"az":8700,"gx":0,"gy":0,"gz":-8,"mx":0,"my":0,"mz":0,"fw":3}"#,
        "\r\n"
    );
    let _ = uart_master.write_all(tel_line.as_bytes());
    let _ = uart_master.write_all(tel_line.as_bytes());
    thread::sleep(Duration::from_millis(50));

    let post = |path: &str, body: &str| {
        let mut s = TcpStream::connect(http_addr).unwrap();
        let _ = s.set_read_timeout(Some(Duration::from_secs(2)));
        write!(
            s,
            "POST {path} HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",
            body.len()
        )
        .unwrap();
        let mut r = String::new();
        let _ = s.read_to_string(&mut r);
        r
    };

    let gimbal_resp = post("/gimbal", r#"{"pan_deg":15,"tilt_deg":10}"#);
    assert!(gimbal_resp.starts_with("HTTP/1.1 200 OK"), "{gimbal_resp}");

    // Drive is blocked with 409 until operator confirms cord is disconnected.
    let blocked = post("/drive", r#"{"v_mps":0.0,"omega_rps":0.8,"lease_ms":150}"#);
    assert!(blocked.starts_with("HTTP/1.1 409 Conflict"), "{blocked}");

    let tether_resp = post("/tether", r#"{"state":"disconnected"}"#);
    assert!(tether_resp.starts_with("HTTP/1.1 200 OK"), "{tether_resp}");

    // Pure in-place pivot drive works without forward LiDAR once untethered.
    let drive_resp = post("/drive", r#"{"v_mps":0.0,"omega_rps":0.8,"lease_ms":150}"#);
    assert!(drive_resp.starts_with("HTTP/1.1 200 OK"), "{drive_resp}");

    thread::sleep(Duration::from_millis(60));
    drain(&mut uart_master, &mut captured);
    assert!(captured.contains("\"T\":133"), "captured: {captured}");

    // Stop daemon and verify fail-safe zero-stop + watchdog restore (T=136 cmd=3000) on UART.
    stop.store(true, Ordering::Relaxed);
    daemon.join().unwrap();
    drain(&mut uart_master, &mut captured);
    assert!(
        captured.contains("\"T\":136,\"cmd\":3000"),
        "expected watchdog restore on shutdown, got: {captured}"
    );
}

#[test]
fn acoustic_device_cli_flag_derives_daemon_mode_from_final_value() {
    let empty_replay =
        std::env::temp_dir().join(format!("moused-empty-replay-{}.bin", std::process::id()));
    std::fs::write(&empty_replay, b"").unwrap();
    let bin = env!("CARGO_BIN_EXE_moused");

    // Baseline: plain --stdio --replay exits promptly (not persistent daemon mode).
    let baseline = Command::new(bin)
        .args(["--stdio", "--replay", empty_replay.to_str().unwrap()])
        .output()
        .unwrap();

    // Repeated --acoustic-device ending in "none" must match plain --stdio --replay
    // and NOT stay in persistent daemon mode.
    let mut child = Command::new(bin)
        .args([
            "--acoustic-device",
            "fake",
            "--acoustic-device",
            "none",
            "--stdio",
            "--replay",
            empty_replay.to_str().unwrap(),
        ])
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let deadline = Instant::now() + Duration::from_secs(3);
    let status = loop {
        if let Some(st) = child.try_wait().unwrap() {
            break st;
        }
        if Instant::now() >= deadline {
            let _ = child.kill();
            let _ = child.wait();
            let _ = std::fs::remove_file(&empty_replay);
            panic!(
                "--acoustic-device fake --acoustic-device none --stdio must exit promptly instead of starting daemon"
            );
        }
        thread::sleep(Duration::from_millis(20));
    };
    let output = child.wait_with_output().unwrap();
    assert_eq!(status.code(), baseline.status.code());
    assert_eq!(output.stderr, baseline.stderr);

    // Active --acoustic-device (including after an earlier "none") with --stdio must fail with exit code 2.
    let bad = Command::new(bin)
        .args([
            "--acoustic-device",
            "none",
            "--acoustic-device",
            "fake",
            "--stdio",
        ])
        .output()
        .unwrap();
    assert_eq!(bad.status.code(), Some(2));
    let stderr = String::from_utf8_lossy(&bad.stderr);
    assert!(
        stderr.contains("--acoustic-device requires persistent --daemon mode"),
        "unexpected stderr: {stderr}"
    );

    let _ = std::fs::remove_file(&empty_replay);
}

#[test]
fn console_cli_flag_derives_daemon_mode_from_final_value() {
    let empty_replay = std::env::temp_dir().join(format!(
        "moused-console-empty-replay-{}.bin",
        std::process::id()
    ));
    std::fs::write(&empty_replay, b"").unwrap();
    let bin = env!("CARGO_BIN_EXE_moused");

    let baseline = Command::new(bin)
        .args(["--stdio", "--replay", empty_replay.to_str().unwrap()])
        .output()
        .unwrap();

    // Repeated --console ending in "none" must match plain --stdio --replay
    // and NOT remain stuck in persistent daemon mode.
    let mut child = Command::new(bin)
        .args([
            "--console",
            "auto",
            "--console",
            "none",
            "--stdio",
            "--replay",
            empty_replay.to_str().unwrap(),
        ])
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let deadline = Instant::now() + Duration::from_secs(3);
    let status = loop {
        if let Some(st) = child.try_wait().unwrap() {
            break st;
        }
        if Instant::now() >= deadline {
            let _ = child.kill();
            let _ = child.wait();
            let _ = std::fs::remove_file(&empty_replay);
            panic!(
                "--console auto --console none --stdio must exit promptly instead of starting daemon"
            );
        }
        thread::sleep(Duration::from_millis(20));
    };
    let output = child.wait_with_output().unwrap();
    assert_eq!(status.code(), baseline.status.code());
    assert_eq!(output.stderr, baseline.stderr);

    // Active --console (after an earlier "none") with --stdio must fail with exit code 2.
    let bad = Command::new(bin)
        .args(["--console", "none", "--console", "auto", "--stdio"])
        .output()
        .unwrap();
    assert_eq!(bad.status.code(), Some(2));
    let stderr = String::from_utf8_lossy(&bad.stderr);
    assert!(
        stderr.contains("--console requires persistent --daemon mode"),
        "unexpected stderr: {stderr}"
    );

    let _ = std::fs::remove_file(&empty_replay);
}

#[test]
fn live_standby_physical_wake_over_pty_handles_negative_guards_and_wakes_on_wheel_nudge() {
    use moused::daemon::{DaemonConfig, run_daemon_with_listeners};
    use std::io::Read;
    use std::net::{SocketAddr, TcpListener, TcpStream};

    let fetch_status = |addr: SocketAddr| -> serde_json::Value {
        let mut s = TcpStream::connect(addr).unwrap();
        s.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
        write!(s, "GET /status HTTP/1.1\r\nHost: localhost\r\n\r\n").unwrap();
        let mut response = String::new();
        s.read_to_string(&mut response).unwrap();
        serde_json::from_str(response.split_once("\r\n\r\n").unwrap().1).unwrap()
    };
    let post_json = |addr: SocketAddr, path: &str, body: &str| -> String {
        let mut s = TcpStream::connect(addr).unwrap();
        s.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
        write!(
            s,
            "POST {path} HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",
            body.len()
        )
        .unwrap();
        let mut response = String::new();
        s.read_to_string(&mut response).unwrap();
        response
    };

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
        ..Default::default()
    };
    let daemon = thread::spawn(move || run_daemon_with_listeners(cfg, tcp, Some(http), stop_bg));

    let deadline = Instant::now() + Duration::from_secs(5);
    while fetch_status(addr)["standby"]["mode"] != "standby" {
        assert!(Instant::now() < deadline, "daemon did not enter standby");
        thread::sleep(Duration::from_millis(40));
    }

    // Discard-sync line plus settled parked frames across the 600 ms arming delay.
    writeln!(uart).unwrap();
    let mut state = (1u64, 4_000u64, 100u64); // (seq, dev_ms, gn)
    let mut send_frame =
        |st: &mut (u64, u64, u64), el: i64, er: i64, ax: i64, az: i64, bump_gn: bool, dup: bool| {
            if !dup {
                st.0 += 1;
                st.1 += 50;
                if bump_gn {
                    st.2 += 3;
                }
            }
            let p = serde_json::json!({
                "T": 1001, "seq": st.0, "ms": st.1, "fw": 8,
                "pl": 0, "pr": 0, "stall": 0, "stalls": 0, "rec_l": 0, "rec_r": 0,
                "L": 0, "R": 0, "el": el, "er": er, "gn": st.2,
                "ax": ax, "ay": 0, "az": az, "gx": 0, "gy": 0, "gz": 0,
                "v": 1200, "ma": 360, "mw": 4320, "odl": 0, "odr": 0
            });
            writeln!(uart, "{p}").unwrap();
            thread::sleep(Duration::from_millis(50));
        };

    for _ in 0..18 {
        send_frame(&mut state, 500, 500, 0, 8800, true, false);
    }
    assert_eq!(fetch_status(addr)["standby"]["mode"], "standby");

    // B2 negative: repeated tilted accel with frozen `gn` must NOT wake.
    for _ in 0..12 {
        send_frame(&mut state, 500, 500, 4400, 7620, false, false);
    }
    assert_eq!(
        fetch_status(addr)["standby"]["mode"],
        "standby",
        "frozen gn must not trigger pickup_tilt over live PTY"
    );

    // B2 negative: duplicate seq/ms wheel nudge must NOT confirm wake.
    send_frame(&mut state, 680, 500, 0, 8800, true, false);
    send_frame(&mut state, 680, 500, 0, 8800, true, true);
    send_frame(&mut state, 500, 500, 0, 8800, true, false);
    assert_eq!(
        fetch_status(addr)["standby"]["mode"],
        "standby",
        "duplicate seq/ms report must not trigger wheel_nudge over live PTY"
    );

    // B1 negative: >500 ms silence + encoder reset 500 -> 0 with small ms regression must NOT wake.
    thread::sleep(Duration::from_millis(650));
    state = (1, 4_000, 10);
    for _ in 0..18 {
        send_frame(&mut state, 0, 0, 0, 8800, true, false);
    }
    assert_eq!(
        fetch_status(addr)["standby"]["mode"],
        "standby",
        "post-gap silent ESP32 reset must not trigger wheel_nudge over live PTY"
    );

    // N2 negative: repeated POST /standby {"enabled":true} must NOT disarm the already-armed detector.
    let rep = post_json(addr, "/standby", r#"{"enabled":true}"#);
    assert!(rep.starts_with("HTTP/1.1 200"), "{rep}");

    // Roll front left wheel >= 1.5 cm (~170 ticks) for 2 distinct frames -> wakes cleanly!
    send_frame(&mut state, 170, 0, 0, 8800, true, false);
    send_frame(&mut state, 190, 0, 0, 8800, true, false);

    let wake_deadline = Instant::now() + Duration::from_secs(3);
    let final_st = loop {
        let st = fetch_status(addr);
        if st["standby"]["mode"] == "active" || Instant::now() >= wake_deadline {
            break st;
        }
        thread::sleep(Duration::from_millis(40));
    };
    assert_eq!(final_st["standby"]["mode"], "active");
    assert_eq!(final_st["standby"]["last_reason"], "wake:wheel_nudge");

    stop.store(true, Ordering::Relaxed);
    daemon.join().unwrap().unwrap();
}

#[path = "live_telemetry/imu_flight.rs"]
mod imu_flight;
