#![cfg(target_os = "linux")]

use std::fs::File;
use std::io::{self, Write};
use std::os::fd::{AsRawFd, FromRawFd};
use std::ptr;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, mpsc};
use std::thread;
use std::time::Duration;

use moused::{StreamEvent, stream_live_session};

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
