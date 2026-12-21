//! Pi-local single-step worker. Inherits two `AF_UNIX SOCK_SEQPACKET` sockets
//! (`CTRL_FD` for operator deadman lease, `GUARD_FD` for feedback/LiDAR/drive).
//! Never opens any motor or LiDAR device directly.

use std::fs::File;
use std::io::{self, Read};
use std::os::fd::RawFd;

use mouse_motion::{
    Feedback, Request,
    step::{LidarClearance, StepDecision, StepInput, StepMove, StepStop, StepSupervisor},
};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

fn boot_us() -> io::Result<u64> {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: ts is writable. CLOCK_BOOTTIME includes time suspended.
    if unsafe { libc::clock_gettime(libc::CLOCK_BOOTTIME, &mut ts) } != 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(ts.tv_sec as u64 * 1_000_000 + ts.tv_nsec as u64 / 1000)
}

#[derive(Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
enum GuardPacket {
    Feedback { data: Feedback },
    Lidar { data: LidarClearance },
}

struct Port(RawFd);

impl Port {
    fn local(fd: RawFd) -> io::Result<Self> {
        if fd < 3 {
            return Err(io::Error::other("expected inherited socket"));
        }
        for (opt, expected) in [
            (libc::SO_TYPE, libc::SOCK_SEQPACKET),
            (libc::SO_DOMAIN, libc::AF_UNIX),
        ] {
            let mut val = 0i32;
            let mut len = size_of_val(&val) as libc::socklen_t;
            // SAFETY: val and len are correctly sized for integer socket options.
            if unsafe {
                libc::getsockopt(
                    fd,
                    libc::SOL_SOCKET,
                    opt,
                    (&mut val as *mut i32).cast(),
                    &mut len,
                )
            } != 0
                || val != expected
            {
                return Err(io::Error::other("expected AF_UNIX SOCK_SEQPACKET"));
            }
        }
        Ok(Self(fd))
    }

    fn send(&self, value: &impl Serialize) -> io::Result<()> {
        let data = serde_json::to_vec(value)?;
        // SAFETY: send reads only the live data slice without blocking.
        let n = unsafe {
            libc::send(
                self.0,
                data.as_ptr().cast(),
                data.len(),
                libc::MSG_DONTWAIT | libc::MSG_NOSIGNAL,
            )
        };
        if n != data.len() as isize {
            return Err(io::Error::other("packet write failed"));
        }
        Ok(())
    }

    fn receive<T: for<'a> Deserialize<'a>>(&self) -> Option<T> {
        let mut buf = [0u8; 1024];
        // SAFETY: recv writes at most buf.len() bytes; MSG_TRUNC flags oversized packets.
        let n = unsafe {
            libc::recv(
                self.0,
                buf.as_mut_ptr().cast(),
                buf.len(),
                libc::MSG_DONTWAIT | libc::MSG_TRUNC,
            )
        };
        if n <= 0 {
            return None;
        }
        serde_json::from_slice(buf.get(..n as usize)?).ok()
    }

    fn poll_fd(&self) -> libc::pollfd {
        libc::pollfd {
            fd: self.0,
            events: libc::POLLIN | libc::POLLRDHUP,
            revents: 0,
        }
    }
}

fn poll(fds: &mut [libc::pollfd], timeout_ms: i32) -> io::Result<bool> {
    // SAFETY: poll receives a valid mutable array for the full call.
    let rc = unsafe { libc::poll(fds.as_mut_ptr(), fds.len() as libc::nfds_t, timeout_ms) };
    if rc < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(rc > 0)
    }
}

pub fn parse_move_arg(spec: &str) -> Result<StepMove, String> {
    let Some((kind, raw)) = spec.split_once(':') else {
        return Err(format!(
            "invalid move '{spec}' (expected forward:METRES or pivot:DEG)"
        ));
    };
    let val: f64 = raw
        .parse()
        .ok()
        .filter(|v: &f64| v.is_finite())
        .ok_or_else(|| format!("invalid number in move '{spec}'"))?;
    let mv = match kind {
        "forward" => StepMove::Forward { distance_m: val },
        "pivot" => StepMove::Pivot { angle_deg: val },
        _ => return Err(format!("unknown move kind '{kind}'")),
    };
    mv.validate()
        .map_err(|_| format!("move '{spec}' outside safe bounds"))?;
    Ok(mv)
}

struct StepSession {
    ctrl: Port,
    guard: Port,
    gate: StepSupervisor,
    watch_wlan: bool,
    events: Vec<Value>,
}

impl StepSession {
    fn step(&mut self, input: StepInput) -> io::Result<Option<StepStop>> {
        let now = boot_us()?;
        if let StepInput::Request(request) = input {
            self.events.push(json!({"us": now, "request": request}));
        }
        let Some(action) = self.gate.step(now / 1000, input) else {
            return Ok(None);
        };
        match action {
            StepDecision::Stop { reason } => return Ok(Some(reason)),
            StepDecision::Prompt { prompt } => {
                if self.ctrl.send(&prompt).is_err() {
                    return Ok(Some(StepStop::Disconnected));
                }
            }
            StepDecision::Drive { expires_ms, .. } => {
                if boot_us()? / 1000 >= expires_ms {
                    return Ok(Some(StepStop::LeaseExpired));
                }
                self.guard.send(&action)?;
            }
        }
        self.events.push(json!({"us": now, "decision": action}));
        Ok(None)
    }

    fn serve(&mut self) -> io::Result<StepStop> {
        loop {
            let mut fds = [self.ctrl.poll_fd(), self.guard.poll_fd()];
            poll(&mut fds, 3)?;
            if self.watch_wlan
                && std::fs::read("/sys/class/net/wlan0/carrier")
                    .as_deref()
                    .ok()
                    != Some(b"1\n")
            {
                return Ok(StepStop::LinkDown);
            }
            if fds[0].revents & !libc::POLLIN != 0 {
                return Ok(StepStop::Disconnected);
            }
            if fds[1].revents & !libc::POLLIN != 0 {
                return Ok(StepStop::InvalidFeedback);
            }
            // Drain up to 4 guard packets per iteration (feedback + lidar can arrive together).
            for _ in 0..4 {
                if !poll(&mut [self.guard.poll_fd()], 0)? {
                    break;
                }
                let Some(pkt) = self.guard.receive::<GuardPacket>() else {
                    return Ok(StepStop::InvalidFeedback);
                };
                let input = match pkt {
                    GuardPacket::Feedback { data } => StepInput::Feedback(data),
                    GuardPacket::Lidar { data } => StepInput::Lidar(data),
                };
                if let Some(reason) = self.step(input)? {
                    return Ok(reason);
                }
            }
            if fds[0].revents != 0 {
                let Some(r) = self.ctrl.receive::<Request>() else {
                    return Ok(StepStop::InvalidInput);
                };
                if poll(&mut [self.ctrl.poll_fd()], 0)? {
                    return Ok(StepStop::UnexpectedReply);
                }
                if let Some(reason) = self.step(StepInput::Request(r))? {
                    return Ok(reason);
                }
            }
            if let Some(reason) = self.step(StepInput::Tick)? {
                return Ok(reason);
            }
        }
    }
}

pub fn run(ctrl: RawFd, guard: RawFd, mv: StepMove, watch_wlan: bool) -> io::Result<()> {
    if ctrl == guard {
        return Err(io::Error::other("distinct sockets required"));
    }
    let ctrl = Port::local(ctrl)?;
    let guard = Port::local(guard)?;
    let mut id = [0u8; 8];
    File::open("/dev/urandom")?.read_exact(&mut id)?;
    let mut session = StepSession {
        ctrl,
        guard,
        gate: StepSupervisor::new(u64::from_ne_bytes(id), boot_us()? / 1000, mv),
        watch_wlan,
        events: Vec::with_capacity(64),
    };
    let result = session.serve();
    let reason = result.as_ref().copied().unwrap_or(StepStop::OutputFailed);
    let end = StepDecision::Stop { reason };
    let stop_sent = session.guard.send(&end);
    let at = boot_us()?;
    let _ = session.ctrl.send(&end);
    // Drain any unread inbound packets on `guard` and `ctrl` before closing so Linux AF_UNIX
    // SOCK_SEQPACKET delivers our final Stop message cleanly without ECONNRESET.
    let mut discard = [0u8; 1024];
    for fd in [session.guard.0, session.ctrl.0] {
        unsafe {
            let _ = libc::shutdown(fd, libc::SHUT_WR);
            while libc::recv(
                fd,
                discard.as_mut_ptr().cast(),
                discard.len(),
                libc::MSG_DONTWAIT,
            ) > 0
            {}
        }
    }
    session
        .events
        .push(json!({"us": at, "decision": end, "delivered": stop_sent.is_ok()}));
    for event in session.events {
        eprintln!("{event}");
    }
    stop_sent?;
    result.map(|_| ())
}
