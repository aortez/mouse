//! Core streaming session logic for `moused` (live read-only serial and mock replay).

pub mod acoustic;
pub mod daemon;
pub mod devices;
pub mod effectiveness;
pub mod host;
pub mod log;
pub mod motion;
pub mod oled_pixel;
pub mod planner;
pub mod power;
pub mod session;
pub mod standby;
pub mod teleop;
pub mod world;

use std::fmt::Write as _;
use std::fs;
use std::io::{self, Write};
use std::net::TcpListener;
#[cfg(unix)]
use std::os::fd::AsRawFd;
#[cfg(unix)]
use std::os::unix::process::CommandExt;
#[cfg(unix)]
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant};

use mouse_sim::{comparison, ld19};
use serde::{Deserialize, Serialize};
use serde_json::Value;

pub const PROTOCOL_VERSION: u32 = 1;
pub const DEFAULT_WRITE_TIMEOUT: Duration = Duration::from_millis(500);
const FRAME_LEN: usize = 47;
const HEADER: [u8; 2] = [0x54, 0x2c];

/// The Pi's decision for exactly the sweep carried by a stream event.
/// Older producers and raw, on-demand serial sessions omit this field.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ScanEstimate {
    pub started_unix_s: u64,
    pub cursor: u64,
    pub map_epoch: u64,
    pub map_revision: u32,
    pub pose: mouse_brain::Pose,
    pub integrated: bool,
}

fn is_false(b: &bool) -> bool {
    !*b
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum StreamEvent {
    Hello {
        version: u32,
        source: String,
    },
    Scan {
        /// Geometry for the raw angles. Untagged v1 recordings used the front scanner.
        #[serde(
            default,
            skip_serializing_if = "mouse_sim::rig::SensorRig::is_original"
        )]
        rig: mouse_sim::rig::SensorRig,
        seq: u64,
        mono_ms: u64,
        crc_errors: u64,
        raw_hex: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        perception: Option<ScanEstimate>,
        /// True when emitted while the rover is airborne after a lift cutout so downstream
        /// clients never integrate tilted mid-air rays into local maps or clearance checks.
        #[serde(default, skip_serializing_if = "is_false")]
        airborne: bool,
    },
    ServoError {
        mono_ms: u64,
        id: u8,
        raw_esp32: String,
    },
    Telemetry {
        mono_ms: u64,
        v_volts: f64,
        /// The ESP32 omits both angles when the gimbal module is off.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        pan_deg: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tilt_deg: Option<f64>,
        odl_cm: f64,
        odr_cm: f64,
        /// Optional raw signed cumulative encoder ticks (`0.12 mm/tick` on Mouse v2/v3 firmware).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        el_ticks: Option<i64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        er_ticks: Option<i64>,
        l_mps: f64,
        r_mps: f64,
        gz_raw: i64,
        /// Original T=1001 line, absent in replay and older v1 streams.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        raw_esp32: Option<String>,
    },
    Power {
        mono_ms: u64,
        state: power::PowerState,
        level: power::BatteryLevel,
        #[serde(default)]
        tether_state: power::TetherState,
        v_volts: f64,
        ema_v: f64,
        dv_dt_v_per_min: f64,
        #[serde(default)]
        soc_pct: f64,
        #[serde(default)]
        remaining_wh: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        remaining_minutes: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        remaining_to_low_minutes: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        ema_load_w: Option<f64>,
        #[serde(default)]
        soc_calibrated: bool,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        charge_alert_soc_pct: Option<f64>,
        #[serde(default)]
        charge_alert_reached: bool,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        recent_event: Option<String>,
    },
    Motion {
        mono_ms: u64,
        step: motion::CompletedStep,
    },
    Effectiveness {
        mono_ms: u64,
        event: effectiveness::EffectivenessEvent,
    },
    Acoustic {
        mono_ms: u64,
        sensor: String,
        seq: u64,
        captured_ms: u64,
        valid: bool,
        features: mouse_brain::sensors::AcousticFeatures,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        delta_rms_db: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        delta_low_db: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        delta_mid_db: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        delta_hi_db: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        transient: Option<bool>,
    },
    Console {
        mono_ms: u64,
        event: daemon::ConsoleEventRecord,
    },
}

pub fn hex_encode(bytes: &[u8]) -> String {
    let mut out = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        let _ = write!(out, "{b:02x}");
    }
    out
}

pub fn hex_decode(hex: &str) -> Option<Vec<u8>> {
    if !hex.len().is_multiple_of(2) {
        return None;
    }
    let mut out = Vec::with_capacity(hex.len() / 2);
    let (pairs, _) = hex.as_bytes().as_chunks::<2>();
    for &[a, b] in pairs {
        let hi = (a as char).to_digit(16)?;
        let lo = (b as char).to_digit(16)?;
        out.push(((hi << 4) | lo) as u8);
    }
    Some(out)
}

/// Keep bus servo read failures separate from wheel and IMU observations.
pub fn parse_esp32_telemetry(line: &str, mono_ms: u64) -> Option<StreamEvent> {
    let v: Value = serde_json::from_str(line.trim()).ok()?;
    match v.get("T")?.as_i64()? {
        1005 if v.get("status")?.as_i64()? == 0 => {
            return Some(StreamEvent::ServoError {
                mono_ms,
                id: v.get("id")?.as_u64()?.try_into().ok()?,
                raw_esp32: line.to_owned(),
            });
        }
        1001 => {}
        _ => return None,
    }
    // A partial v7 report must never refresh the supervisor as a healthy wheel sample.
    if v.get("fw")
        .and_then(Value::as_u64)
        .is_some_and(|fw| fw >= 7)
    {
        motion::MotorProgress::parse(&v)?;
    }
    // Module 0 still reports the wheels and IMU. Reject a partial or malformed pose.
    let (pan_deg, tilt_deg) = match (v.get("pan"), v.get("tilt")) {
        (None, None) => (None, None),
        (Some(pan), Some(tilt)) => (Some(pan.as_f64()?), Some(tilt.as_f64()?)),
        _ => return None,
    };
    // A missing or invalid measurement is never evidence of zero wheel speed.
    let num = |k: &str| v.get(k)?.as_f64();
    let raw_v = num("v")?;
    // Waveshare ESP32 reports `v` in centivolts (e.g. 967 -> 9.67 V) or volts if already < 30.
    let v_volts = if raw_v > 40.0 { raw_v / 100.0 } else { raw_v };
    Some(StreamEvent::Telemetry {
        mono_ms,
        v_volts,
        pan_deg,
        tilt_deg,
        odl_cm: num("odl")?,
        odr_cm: num("odr")?,
        el_ticks: v.get("el").and_then(Value::as_i64),
        er_ticks: v.get("er").and_then(Value::as_i64),
        l_mps: num("L")?,
        r_mps: num("R")?,
        gz_raw: v.get("gz")?.as_i64()?,
        raw_esp32: Some(line.to_owned()),
    })
}

/// Incremental framer turning an arbitrary byte stream of LD19 serial chunks into
/// complete wrap-bounded revolutions of raw 47-byte packets.
#[derive(Default)]
pub struct RevolutionFramer {
    buf: Vec<u8>,
    current_rev_raw: Vec<u8>,
    prev_end_angle: Option<f64>,
    started: bool,
    pub crc_errors: u64,
}

impl RevolutionFramer {
    pub fn push_bytes(&mut self, chunk: &[u8]) -> Vec<Vec<u8>> {
        self.buf.extend_from_slice(chunk);
        let mut completed = Vec::new();
        let mut offset = 0;

        while offset < self.buf.len() {
            let rest = &self.buf[offset..];
            if rest.starts_with(&HEADER) || rest == &HEADER[..1] {
                let Some(packet) = rest.get(..FRAME_LEN) else {
                    break;
                };
                let rec = ld19::decode(packet);
                if let Some(frame) = rec.frames.first() {
                    let first_angle = frame.samples[0].angle_deg;
                    let last_angle = frame.samples[11].angle_deg;
                    let wrapped_before = self
                        .prev_end_angle
                        .is_some_and(|prev| prev - first_angle > 180.0);
                    let wrapped_inside = first_angle - last_angle > 180.0;

                    if wrapped_before {
                        if self.started && !self.current_rev_raw.is_empty() {
                            completed.push(std::mem::take(&mut self.current_rev_raw));
                        }
                        self.started = true;
                    }

                    if self.started {
                        self.current_rev_raw.extend_from_slice(packet);
                    }

                    if wrapped_inside && !wrapped_before {
                        if self.started && !self.current_rev_raw.is_empty() {
                            completed.push(std::mem::take(&mut self.current_rev_raw));
                        } else {
                            self.started = true;
                            self.current_rev_raw.extend_from_slice(packet);
                        }
                    }

                    self.prev_end_angle = Some(last_angle);
                    offset += FRAME_LEN;
                    continue;
                }
                self.crc_errors += 1;
            }
            offset += 1;
        }

        if offset > 0 {
            self.buf.drain(..offset);
        }
        completed
    }
}

fn write_event(writer: &mut impl Write, event: &StreamEvent) -> io::Result<()> {
    let mut line = serde_json::to_string(event).map_err(io::Error::other)?;
    line.push('\n');
    writer.write_all(line.as_bytes())?;
    writer.flush()
}

/// Nonblocking, time-bounded Unix descriptor writer that aborts promptly on
/// `stop` (`SIGTERM`/`SIGINT`), `stdin` EOF (when streaming over SSH stdio), or
/// a stalled downstream reader so a wedged client can never block `moused` or
/// leave a paused systemd service stuck in `SIGSTOP`.
#[cfg(unix)]
pub struct BoundedFdWriter<'a> {
    fd: libc::c_int,
    stop: &'a AtomicBool,
    check_stdin_eof: bool,
    timeout: Duration,
    orig_flags: Option<libc::c_int>,
}

#[cfg(unix)]
impl<'a> BoundedFdWriter<'a> {
    pub fn new(
        fd: libc::c_int,
        stop: &'a AtomicBool,
        check_stdin_eof: bool,
        timeout: Duration,
    ) -> io::Result<Self> {
        // SAFETY: querying and setting O_NONBLOCK on a valid open file descriptor.
        let flags = unsafe { libc::fcntl(fd, libc::F_GETFL) };
        let orig_flags = if flags >= 0 {
            if (flags & libc::O_NONBLOCK) == 0 {
                let rc = unsafe { libc::fcntl(fd, libc::F_SETFL, flags | libc::O_NONBLOCK) };
                if rc < 0 {
                    return Err(io::Error::last_os_error());
                }
            }
            Some(flags)
        } else {
            return Err(io::Error::last_os_error());
        };
        Ok(Self {
            fd,
            stop,
            check_stdin_eof,
            timeout,
            orig_flags,
        })
    }
}

#[cfg(unix)]
impl Drop for BoundedFdWriter<'_> {
    fn drop(&mut self) {
        if let Some(flags) = self.orig_flags {
            // SAFETY: restoring original descriptor status flags on drop.
            unsafe {
                let _ = libc::fcntl(self.fd, libc::F_SETFL, flags);
            }
        }
    }
}

#[cfg(unix)]
impl Write for BoundedFdWriter<'_> {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        if buf.is_empty() {
            return Ok(0);
        }
        let deadline = Instant::now() + self.timeout;
        loop {
            if self.stop.load(Ordering::Relaxed) {
                // Never return ErrorKind::Interrupted here: std::io::Write::write_all retries
                // Interrupted in an infinite loop!
                return Err(io::Error::new(
                    io::ErrorKind::ConnectionAborted,
                    "stop requested",
                ));
            }
            if self.check_stdin_eof && stdin_closed() {
                return Err(io::Error::new(io::ErrorKind::BrokenPipe, "stdin closed"));
            }
            // SAFETY: nonblocking write from caller slice into valid descriptor.
            let n = unsafe { libc::write(self.fd, buf.as_ptr().cast(), buf.len()) };
            if n > 0 {
                return Ok(n as usize);
            }
            if n == 0 {
                return Err(io::Error::new(io::ErrorKind::WriteZero, "zero write"));
            }
            let err = io::Error::last_os_error();
            if err.kind() == io::ErrorKind::Interrupted {
                continue;
            }
            if err.kind() != io::ErrorKind::WouldBlock {
                return Err(err);
            }
            let now = Instant::now();
            if now >= deadline {
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "output client stalled",
                ));
            }
            let rem_ms = (deadline - now).as_millis().clamp(1, 25) as libc::c_int;
            let mut pfds = [
                libc::pollfd {
                    fd: self.fd,
                    events: libc::POLLOUT,
                    revents: 0,
                },
                libc::pollfd {
                    fd: if self.check_stdin_eof {
                        libc::STDIN_FILENO
                    } else {
                        -1
                    },
                    events: libc::POLLIN,
                    revents: 0,
                },
            ];
            // SAFETY: polling valid output descriptor (and stdin when requested) with bounded timeout.
            let rc = unsafe { libc::poll(pfds.as_mut_ptr(), pfds.len() as libc::nfds_t, rem_ms) };
            if rc > 0 && (pfds[0].revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL)) != 0 {
                return Err(io::Error::new(
                    io::ErrorKind::BrokenPipe,
                    "output peer closed",
                ));
            }
        }
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

/// Stream a recorded `.bin` file repeatedly at 10 Hz for testing and offline simulation.
pub fn stream_replay_session(
    writer: &mut impl Write,
    raw_bytes: &[u8],
    stop: &AtomicBool,
    check_stdin_eof: bool,
) -> io::Result<()> {
    let mut framer = RevolutionFramer::default();
    // Duplicate bytes once so even a 1-revolution capture wraps cleanly on loop.
    let mut doubled = Vec::with_capacity(raw_bytes.len() * 2);
    doubled.extend_from_slice(raw_bytes);
    doubled.extend_from_slice(raw_bytes);
    let revs = framer.push_bytes(&doubled);
    if revs.is_empty() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "replay file contains no complete LD19 revolutions",
        ));
    }
    // double-check each rev decodes cleanly
    let valid_revs: Vec<Vec<u8>> = revs
        .into_iter()
        .filter(|r| {
            !comparison::revolutions(&ld19::decode(r)).is_empty()
                || !ld19::decode(r).frames.is_empty()
        })
        .collect();

    let start = Instant::now();
    write_event(
        writer,
        &StreamEvent::Hello {
            version: PROTOCOL_VERSION,
            source: "replay".to_owned(),
        },
    )?;

    for (idx, rev) in valid_revs.iter().cycle().enumerate() {
        if stop.load(Ordering::Relaxed) || (check_stdin_eof && stdin_closed()) {
            break;
        }
        let seq = idx as u64 + 1;
        let mono_ms = start.elapsed().as_millis() as u64;
        write_event(
            writer,
            &StreamEvent::Scan {
                rig: Default::default(),
                seq,
                mono_ms,
                crc_errors: 0,
                raw_hex: hex_encode(rev),
                perception: None,
                airborne: false,
            },
        )?;
        write_event(
            writer,
            &StreamEvent::Telemetry {
                mono_ms,
                v_volts: 11.40,
                pan_deg: Some(0.0),
                tilt_deg: Some(0.0),
                odl_cm: 0.0,
                odr_cm: 0.0,
                el_ticks: None,
                er_ticks: None,
                l_mps: 0.0,
                r_mps: 0.0,
                gz_raw: 0,
                raw_esp32: None,
            },
        )?;
        for _ in 0..10 {
            if stop.load(Ordering::Relaxed) || (check_stdin_eof && stdin_closed()) {
                return Ok(());
            }
            thread::sleep(Duration::from_millis(10));
        }
    }
    Ok(())
}

/// Run a replay TCP server (used by `moused --replay` and automated integration tests).
pub fn serve_replay_tcp(
    listener: TcpListener,
    raw_bytes: Vec<u8>,
    max_clients: Option<usize>,
    stop: Arc<AtomicBool>,
) -> io::Result<()> {
    listener.set_nonblocking(true)?;
    let mut served = 0usize;
    while !stop.load(Ordering::Relaxed) {
        if let Some(limit) = max_clients
            && served >= limit
        {
            break;
        }
        match listener.accept() {
            Ok((stream, _peer)) => {
                let _ = stream.set_nodelay(true);
                #[cfg(unix)]
                {
                    if let Ok(mut bounded) = BoundedFdWriter::new(
                        stream.as_raw_fd(),
                        &stop,
                        false,
                        DEFAULT_WRITE_TIMEOUT,
                    ) {
                        let _ = stream_replay_session(&mut bounded, &raw_bytes, &stop, false);
                    }
                }
                #[cfg(not(unix))]
                {
                    let mut stream = stream;
                    let _ = stream_replay_session(&mut stream, &raw_bytes, &stop, false);
                }
                served += 1;
            }
            Err(err) if err.kind() == io::ErrorKind::WouldBlock => {
                thread::sleep(Duration::from_millis(15));
            }
            Err(err) => return Err(err),
        }
    }
    Ok(())
}

#[cfg(unix)]
pub fn stdin_closed() -> bool {
    let mut pfd = libc::pollfd {
        fd: libc::STDIN_FILENO,
        events: libc::POLLIN,
        revents: 0,
    };
    // SAFETY: polling STDIN_FILENO with zero timeout only inspects descriptor readiness.
    let rc = unsafe { libc::poll(&mut pfd, 1, 0) };
    if rc <= 0 {
        return false;
    }
    if (pfd.revents & (libc::POLLHUP | libc::POLLERR | libc::POLLNVAL)) != 0 {
        return true;
    }
    if (pfd.revents & libc::POLLIN) != 0 {
        let mut byte = [0u8; 64];
        // SAFETY: reading into stack buffer from STDIN_FILENO.
        let n = unsafe { libc::read(libc::STDIN_FILENO, byte.as_mut_ptr().cast(), byte.len()) };
        return n == 0;
    }
    false
}

#[cfg(not(unix))]
pub fn stdin_closed() -> bool {
    false
}

/// Crash-safe RAII guard that pauses a systemd service (`SIGSTOP`) while `moused`
/// streams a live session and unconditionally resumes it (`SIGCONT`) on `Drop`.
///
/// An independent out-of-process watchdog inherits the read end of a pipe held
/// open by this guard: if `moused` is killed with `SIGKILL` or otherwise exits
/// without running `Drop`, the kernel closes the pipe and the watchdog issues
/// `kill -CONT <pid>` automatically.
#[cfg(unix)]
pub struct ServicePauseGuard {
    pid: Option<i32>,
    watchdog_stdin: Option<ChildStdin>,
    watchdog: Option<Child>,
}

#[cfg(unix)]
impl ServicePauseGuard {
    pub fn acquire(service_name: Option<&str>) -> io::Result<Self> {
        let Some(unit) = service_name else {
            return Ok(Self {
                pid: None,
                watchdog_stdin: None,
                watchdog: None,
            });
        };
        let output = Command::new("systemctl")
            .args(["show", "-p", "MainPID", "--value", unit])
            .output()?;
        let text = String::from_utf8_lossy(&output.stdout);
        let pid = text.trim().parse::<i32>().unwrap_or(0);
        if pid <= 1 {
            return Ok(Self {
                pid: None,
                watchdog_stdin: None,
                watchdog: None,
            });
        }
        Self::acquire_pid(pid)
    }

    pub fn acquire_pid(pid: i32) -> io::Result<Self> {
        if pid <= 1 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "refusing to pause invalid pid",
            ));
        }
        // Start independent recovery watchdog in its own process group BEFORE sending SIGSTOP,
        // so even an uncatchable SIGKILL of moused immediately closes the pipe and resumes `pid`.
        let mut watchdog = Command::new("/bin/sh")
            .args([
                "-c",
                "trap '' HUP INT TERM; IFS= read -r status; [ \"$status\" = \"ok\" ] || kill -CONT \"$1\" 2>/dev/null || true",
                "moused-resume-guard",
                &pid.to_string(),
            ])
            .stdin(Stdio::piped())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .process_group(0)
            .spawn()
            .ok();
        let watchdog_stdin = watchdog.as_mut().and_then(|c| c.stdin.take());

        // SAFETY: sending SIGSTOP to a verified target process owned by the same user.
        let rc = unsafe { libc::kill(pid, libc::SIGSTOP) };
        if rc != 0 {
            let err = io::Error::last_os_error();
            if let Some(mut stdin) = watchdog_stdin {
                let _ = stdin.write_all(b"ok\n");
            }
            if let Some(mut child) = watchdog {
                let _ = child.wait();
            }
            return Err(err);
        }
        thread::sleep(Duration::from_millis(35));
        Ok(Self {
            pid: Some(pid),
            watchdog_stdin,
            watchdog,
        })
    }
}

#[cfg(unix)]
impl Drop for ServicePauseGuard {
    fn drop(&mut self) {
        if let Some(pid) = self.pid.take() {
            // SAFETY: resuming the previously paused service process.
            unsafe {
                let _ = libc::kill(pid, libc::SIGCONT);
            }
        }
        if let Some(mut stdin) = self.watchdog_stdin.take() {
            let _ = stdin.write_all(b"ok\n");
        }
        if let Some(mut child) = self.watchdog.take() {
            let _ = child.wait();
        }
    }
}

#[cfg(unix)]
pub(crate) struct ReadOnlySerial {
    pub(crate) fd: i32,
}

#[cfg(unix)]
impl ReadOnlySerial {
    pub(crate) fn open(path: &str, expected_baud: libc::speed_t) -> io::Result<Self> {
        let c_path = std::ffi::CString::new(path)
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "invalid device path"))?;
        // SAFETY: opening serial device strictly read-only (`O_RDONLY`), non-controlling, non-blocking.
        let fd = unsafe {
            libc::open(
                c_path.as_ptr(),
                libc::O_RDONLY | libc::O_NOCTTY | libc::O_NONBLOCK,
            )
        };
        if fd < 0 {
            return Err(io::Error::last_os_error());
        }

        // Configure raw 8N1 baud rate when not already initialized in raw mode.
        unsafe {
            let mut tio: libc::termios = std::mem::zeroed();
            if libc::tcgetattr(fd, &mut tio) == 0
                && (libc::cfgetispeed(&tio) != expected_baud || (tio.c_lflag & libc::ICANON) != 0)
            {
                libc::cfmakeraw(&mut tio);
                tio.c_cflag |= libc::CREAD | libc::CLOCAL | libc::CS8;
                let _ = libc::cfsetispeed(&mut tio, expected_baud);
                let _ = libc::cfsetospeed(&mut tio, expected_baud);
                let _ = libc::tcsetattr(fd, libc::TCSANOW, &tio);
            }
        }

        let dev = Self { fd };
        dev.drain();
        Ok(dev)
    }

    pub(crate) fn drain(&self) {
        let mut scratch = [0u8; 4096];
        loop {
            // SAFETY: non-blocking read into stack buffer.
            let n = unsafe { libc::read(self.fd, scratch.as_mut_ptr().cast(), scratch.len()) };
            if n <= 0 {
                break;
            }
        }
    }

    pub(crate) fn read_chunk(&self, buf: &mut [u8]) -> io::Result<usize> {
        // SAFETY: non-blocking read into caller slice.
        let n = unsafe { libc::read(self.fd, buf.as_mut_ptr().cast(), buf.len()) };
        if n >= 0 {
            Ok(n as usize)
        } else {
            let err = io::Error::last_os_error();
            if err.kind() == io::ErrorKind::WouldBlock {
                Ok(0)
            } else {
                Err(err)
            }
        }
    }
}

#[cfg(unix)]
impl Drop for ReadOnlySerial {
    fn drop(&mut self) {
        // SAFETY: closing owned descriptor once.
        unsafe {
            let _ = libc::close(self.fd);
        }
    }
}

/// Explicitly opt-in read-write serial descriptor (`O_RDWR`) used ONLY when `moused`
/// is launched with `--enable-motion` to supervise ESP32 wheel, gimbal, and OLED commands.
#[cfg(unix)]
pub(crate) struct ReadWriteSerial {
    pub(crate) fd: i32,
}

#[cfg(unix)]
impl ReadWriteSerial {
    pub(crate) fn open(path: &str, expected_baud: libc::speed_t) -> io::Result<Self> {
        let c_path = std::ffi::CString::new(path)
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "invalid device path"))?;
        // SAFETY: opening serial device read-write (`O_RDWR`), non-controlling, non-blocking.
        let fd = unsafe {
            libc::open(
                c_path.as_ptr(),
                libc::O_RDWR | libc::O_NOCTTY | libc::O_NONBLOCK,
            )
        };
        if fd < 0 {
            return Err(io::Error::last_os_error());
        }

        unsafe {
            let mut tio: libc::termios = std::mem::zeroed();
            if libc::tcgetattr(fd, &mut tio) == 0 {
                libc::cfmakeraw(&mut tio);
                tio.c_cflag |= libc::CREAD | libc::CLOCAL | libc::CS8;
                let _ = libc::cfsetispeed(&mut tio, expected_baud);
                let _ = libc::cfsetospeed(&mut tio, expected_baud);
                let _ = libc::tcsetattr(fd, libc::TCSANOW, &tio);
            }
        }

        let dev = Self { fd };
        dev.drain();
        Ok(dev)
    }

    pub(crate) fn drain(&self) {
        let mut scratch = [0u8; 4096];
        loop {
            // SAFETY: non-blocking read into stack buffer.
            let n = unsafe { libc::read(self.fd, scratch.as_mut_ptr().cast(), scratch.len()) };
            if n <= 0 {
                break;
            }
        }
    }

    pub(crate) fn read_chunk(&self, buf: &mut [u8]) -> io::Result<usize> {
        // SAFETY: non-blocking read into caller slice.
        let n = unsafe { libc::read(self.fd, buf.as_mut_ptr().cast(), buf.len()) };
        if n >= 0 {
            Ok(n as usize)
        } else {
            let err = io::Error::last_os_error();
            if err.kind() == io::ErrorKind::WouldBlock {
                Ok(0)
            } else {
                Err(err)
            }
        }
    }

    pub(crate) fn write_all_bounded(&self, data: &[u8], timeout: Duration) -> io::Result<()> {
        let mut written = 0usize;
        let deadline = Instant::now() + timeout;
        while written < data.len() {
            // SAFETY: non-blocking write from valid slice into owned serial fd.
            let n = unsafe {
                libc::write(
                    self.fd,
                    data[written..].as_ptr().cast(),
                    data.len() - written,
                )
            };
            if n > 0 {
                written += n as usize;
                continue;
            }
            if n == 0 {
                return Err(io::Error::new(
                    io::ErrorKind::WriteZero,
                    "serial zero write",
                ));
            }
            let err = io::Error::last_os_error();
            if err.kind() == io::ErrorKind::Interrupted {
                continue;
            }
            if err.kind() != io::ErrorKind::WouldBlock {
                return Err(err);
            }
            let now = Instant::now();
            if now >= deadline {
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "serial write timed out",
                ));
            }
            let rem_ms = (deadline - now).as_millis().clamp(1, 15) as libc::c_int;
            let mut pfd = libc::pollfd {
                fd: self.fd,
                events: libc::POLLOUT,
                revents: 0,
            };
            // SAFETY: polling owned serial descriptor for write readiness.
            let _ = unsafe { libc::poll(&mut pfd, 1, rem_ms) };
        }
        Ok(())
    }
}

#[cfg(unix)]
impl Drop for ReadWriteSerial {
    fn drop(&mut self) {
        // SAFETY: closing owned descriptor once.
        unsafe {
            let _ = libc::close(self.fd);
        }
    }
}

#[cfg(unix)]
pub fn stream_live_session(
    writer: &mut impl Write,
    lidar_dev: &str,
    uart_dev: Option<&str>,
    pause_service: Option<&str>,
    stop: &AtomicBool,
    check_stdin_eof: bool,
) -> io::Result<()> {
    let _pause_guard = ServicePauseGuard::acquire(pause_service)?;
    let lidar = ReadOnlySerial::open(lidar_dev, libc::B230400)?;
    let uart = match uart_dev {
        Some(path) if path != "none" && fs::metadata(path).is_ok() => {
            ReadOnlySerial::open(path, libc::B115200).ok()
        }
        _ => None,
    };

    let start = Instant::now();
    write_event(
        writer,
        &StreamEvent::Hello {
            version: PROTOCOL_VERSION,
            source: "live".to_owned(),
        },
    )?;

    let mut framer = RevolutionFramer::default();
    let mut uart_buf = Vec::with_capacity(2048);
    let mut scratch = [0u8; 4096];
    let mut seq = 0u64;

    while !stop.load(Ordering::Relaxed) {
        if check_stdin_eof && stdin_closed() {
            break;
        }
        let mut pfds = [
            libc::pollfd {
                fd: lidar.fd,
                events: libc::POLLIN,
                revents: 0,
            },
            libc::pollfd {
                fd: uart.as_ref().map_or(-1, |u| u.fd),
                events: libc::POLLIN,
                revents: 0,
            },
            libc::pollfd {
                fd: if check_stdin_eof {
                    libc::STDIN_FILENO
                } else {
                    -1
                },
                events: libc::POLLIN,
                revents: 0,
            },
        ];
        // SAFETY: polling owned serial descriptors (and stdin when requested) with 25 ms timeout.
        let _ = unsafe { libc::poll(pfds.as_mut_ptr(), pfds.len() as libc::nfds_t, 25) };
        if stop.load(Ordering::Relaxed) || (check_stdin_eof && stdin_closed()) {
            break;
        }

        if (pfds[0].revents & libc::POLLIN) != 0 {
            let n = lidar.read_chunk(&mut scratch)?;
            if n > 0 {
                for rev in framer.push_bytes(&scratch[..n]) {
                    seq += 1;
                    let mono_ms = start.elapsed().as_millis() as u64;
                    write_event(
                        writer,
                        &StreamEvent::Scan {
                            rig: Default::default(),
                            seq,
                            mono_ms,
                            crc_errors: framer.crc_errors,
                            raw_hex: hex_encode(&rev),
                            perception: None,
                            airborne: false,
                        },
                    )?;
                }
            }
        }

        if let Some(u) = &uart
            && (pfds[1].revents & libc::POLLIN) != 0
        {
            let n = u.read_chunk(&mut scratch)?;
            if n > 0 {
                uart_buf.extend_from_slice(&scratch[..n]);
                while let Some(nl) = uart_buf.iter().position(|&b| b == b'\n') {
                    let line_bytes: Vec<u8> = uart_buf.drain(..=nl).collect();
                    if let Ok(line) = std::str::from_utf8(&line_bytes) {
                        let mono_ms = start.elapsed().as_millis() as u64;
                        if let Some(tel) = parse_esp32_telemetry(line, mono_ms) {
                            write_event(writer, &tel)?;
                        }
                    }
                }
                if uart_buf.len() > 8192 {
                    uart_buf.clear();
                }
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_esp32_telemetry_centivolts_and_angles() {
        let line = r#"{"T":1001,"L":0,"R":0,"odl":100,"odr":-87,"v":967,"pan":-1.25,"tilt":14.5,"gz":-231}"#;
        let ev = parse_esp32_telemetry(line, 420).unwrap();
        assert_eq!(
            ev,
            StreamEvent::Telemetry {
                mono_ms: 420,
                v_volts: 9.67,
                pan_deg: Some(-1.25),
                tilt_deg: Some(14.5),
                odl_cm: 100.0,
                odr_cm: -87.0,
                el_ticks: None,
                er_ticks: None,
                l_mps: 0.0,
                r_mps: 0.0,
                gz_raw: -231,
                raw_esp32: Some(line.into()),
            }
        );
        assert!(parse_esp32_telemetry(r#"{"T":1003}"#, 0).is_none());
        for key in ["L", "R", "odl", "odr", "v", "gz", "pan", "tilt"] {
            let mut v: Value = serde_json::from_str(line).unwrap();
            v.as_object_mut().unwrap().remove(key);
            assert!(parse_esp32_telemetry(&v.to_string(), 0).is_none());
            v[key] = Value::String("unknown".into());
            assert!(parse_esp32_telemetry(&v.to_string(), 0).is_none());
        }
    }

    #[test]
    fn telemetry_without_a_gimbal_preserves_wheels_and_imu() {
        let line = r#"{"T":1001,"L":0.125,"R":0,"odl":12,"odr":3,"v":1180,"gz":-92}"#;
        let event = parse_esp32_telemetry(line, 50).unwrap();
        assert!(matches!(
            event,
            StreamEvent::Telemetry {
                pan_deg: None,
                tilt_deg: None,
                l_mps: 0.125,
                gz_raw: -92,
                ..
            }
        ));
        let json = serde_json::to_value(&event).unwrap();
        assert!(json.get("pan_deg").is_none() && json.get("tilt_deg").is_none());
        assert_eq!(json["raw_esp32"], line);
        assert_eq!(serde_json::from_value::<StreamEvent>(json).unwrap(), event);
        let mut damaged: Value = serde_json::from_str(line).unwrap();
        damaged["pan"] = Value::Null;
        damaged["tilt"] = Value::Null;
        assert!(parse_esp32_telemetry(&damaged.to_string(), 50).is_none());
    }

    #[test]
    fn v1_numeric_gimbal_angles_round_trip() {
        let json = serde_json::json!({
            "type": "telemetry", "mono_ms": 25, "v_volts": 11.8,
            "pan_deg": 0.0, "tilt_deg": -1.25, "odl_cm": 0.0, "odr_cm": 0.0,
            "l_mps": 0.0, "r_mps": 0.0, "gz_raw": 0
        });
        let event: StreamEvent = serde_json::from_value(json.clone()).unwrap();
        assert_eq!(serde_json::to_value(event).unwrap(), json);
    }

    #[test]
    fn hex_roundtrip_preserves_packet_bytes() {
        let raw = [0x54_u8, 0x2c, 0x00, 0xff, 0x41];
        let hex = hex_encode(&raw);
        assert_eq!(hex, "542c00ff41");
        assert_eq!(hex_decode(&hex).as_deref(), Some(&raw[..]));
    }
}
