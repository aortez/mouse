//! Pi-local adapter. No listener. All socket operations have bounded work
//! and use packet boundaries, so partial or buffered commands never queue up.
use std::fs::File;
use std::io::{self, Read};
use std::os::fd::RawFd;

use mouse_motion::{Decision, Feedback, Input, Request, Stop, Supervisor};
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
            // SAFETY: val and len are correctly sized for these integer socket options.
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
        // SAFETY: send reads only the live data slice. Never wait for a reader.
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
        let mut buf = [0u8; 512];
        // SAFETY: recv writes at most buf.len() bytes. MSG_TRUNC also reports
        // the full size of an oversized packet, which the slice check rejects.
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

struct Session {
    ctrl: Port,
    guard: Port,
    gate: Supervisor,
    watch_wlan: bool,
    events: Vec<Value>,
}

impl Session {
    fn step(&mut self, input: Input) -> io::Result<Option<Stop>> {
        let now = boot_us()?;
        if let Input::Request(request) = input {
            self.events.push(json!({"us":now,"request":request}));
        }
        let Some(action) = self.gate.step(now / 1000, input) else {
            return Ok(None);
        };
        match action {
            Decision::Stop { reason } => return Ok(Some(reason)),
            Decision::Prompt { prompt } => {
                if self.ctrl.send(&prompt).is_err() {
                    return Ok(Some(Stop::Disconnected));
                }
            }
            Decision::Forward { expires_ms, .. } => {
                if boot_us()? / 1000 >= expires_ms {
                    return Ok(Some(Stop::LeaseExpired));
                }
                self.guard.send(&action)?;
            }
        }
        self.events.push(json!({"us":now,"decision":action}));
        Ok(None)
    }

    fn serve(&mut self) -> io::Result<Stop> {
        loop {
            let mut fds = [self.ctrl.poll_fd(), self.guard.poll_fd()];
            poll(&mut fds, 3)?;
            if self.watch_wlan
                && std::fs::read("/sys/class/net/wlan0/carrier")
                    .as_deref()
                    .ok()
                    != Some(b"1\n")
            {
                return Ok(Stop::LinkDown);
            }
            // HUP takes precedence over buffered input on disconnect.
            if fds[0].revents & !libc::POLLIN != 0 {
                return Ok(Stop::Disconnected);
            }
            if fds[1].revents & !libc::POLLIN != 0 {
                return Ok(Stop::InvalidFeedback);
            }
            if fds[1].revents != 0 {
                let Some(f) = self.guard.receive::<Feedback>() else {
                    return Ok(Stop::InvalidFeedback);
                };
                if poll(&mut [self.guard.poll_fd()], 0)? {
                    return Ok(Stop::StaleFeedback);
                }
                if let Some(reason) = self.step(Input::Feedback(f))? {
                    return Ok(reason);
                }
            }
            if fds[0].revents != 0 {
                let Some(r) = self.ctrl.receive::<Request>() else {
                    return Ok(Stop::InvalidInput);
                };
                if poll(&mut [self.ctrl.poll_fd()], 0)? {
                    return Ok(Stop::UnexpectedReply);
                }
                if let Some(reason) = self.step(Input::Request(r))? {
                    return Ok(reason);
                }
            }
            if let Some(reason) = self.step(Input::Tick)? {
                return Ok(reason);
            }
        }
    }
}

pub fn run(ctrl: RawFd, guard: RawFd, watch_wlan: bool) -> io::Result<()> {
    if ctrl == guard {
        return Err(io::Error::other("distinct sockets required"));
    }
    let ctrl = Port::local(ctrl)?;
    let guard = Port::local(guard)?;
    let mut id = [0u8; 8];
    File::open("/dev/urandom")?.read_exact(&mut id)?;
    let mut session = Session {
        ctrl,
        guard,
        watch_wlan,
        gate: Supervisor::new(u64::from_ne_bytes(id), boot_us()? / 1000),
        events: Vec::with_capacity(20),
    };
    let result = session.serve();
    let reason = result.as_ref().copied().unwrap_or(Stop::OutputFailed);
    let end = Decision::Stop { reason };
    // The local actuator always hears the stop before any potentially slow
    // logging. A dead peer independently triggers the guard's stop path.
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
        .push(json!({"us":at,"decision":end,"delivered":stop_sent.is_ok()}));
    for event in session.events {
        eprintln!("{event}");
    }
    stop_sent?;
    result.map(|_| ())
}
