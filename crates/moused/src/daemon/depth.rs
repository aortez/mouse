//! Optional DFRobot VL53L7CX Pico bridge. Nothing here writes to a serial
//! port or runs on the motion thread. Only complete frames reach the run.
use super::{DaemonConfig, HubState};
use crate::log;
use mouse_sim::tof::Grid;
use std::{
    fs::{self, File},
    io::{self, Read},
    os::{
        fd::AsRawFd,
        unix::fs::{MetadataExt, OpenOptionsExt},
    },
    path::{Component, Path, PathBuf},
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

const PORTS: &str = "/dev/serial/by-id";
const ROW_LIMIT: usize = 56;

/// Lexically normalize an absolute device path by collapsing `.` and duplicate
/// separators while rejecting relative paths or `..` traversal components.
fn normalize_device_path(raw: &str) -> Option<PathBuf> {
    let p = Path::new(raw);
    if !p.is_absolute() {
        return None;
    }
    let mut out = PathBuf::new();
    for c in p.components() {
        match c {
            Component::RootDir => out.push("/"),
            Component::Normal(seg) => out.push(seg),
            Component::CurDir => {}
            Component::ParentDir | Component::Prefix(_) => return None,
        }
    }
    Some(out)
}

fn same_device_identity(a: &str, b: &str) -> bool {
    if a == b {
        return true;
    }
    let (Some(na), Some(nb)) = (normalize_device_path(a), normalize_device_path(b)) else {
        return false;
    };
    if na == nb {
        return true;
    }
    match (fs::canonicalize(&na), fs::canonicalize(&nb)) {
        (Ok(ca), Ok(cb)) => ca == cb,
        _ => false,
    }
}

fn pico(path: &Path) -> bool {
    path.parent() == Some(Path::new(PORTS))
        && path
            .file_name()
            .and_then(|s| s.to_str())
            .is_some_and(|s| s.starts_with("usb-Raspberry_Pi_Pico_") && s.ends_with("-if00"))
}

fn simulated(path: &Path) -> bool {
    path.to_str()
        .and_then(|s| s.strip_prefix("/dev/pts/"))
        .is_some_and(|n| n.parse::<u32>().is_ok())
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum DepthRole {
    Front,
    Rear,
}

impl DepthRole {
    fn log_tag(self) -> &'static str {
        match self {
            Self::Front => "tof",
            Self::Rear => "rear_tof",
        }
    }
}

pub(super) fn validate_config(c: &DaemonConfig) -> io::Result<()> {
    let lidar_norm = normalize_device_path(&c.lidar_dev);
    let uart_norm = c.uart_dev.as_deref().and_then(normalize_device_path);
    let check_dev = |path: &str, allow_auto: bool| -> io::Result<()> {
        if allow_auto && path == "auto" {
            return Ok(());
        }
        let Some(norm) = normalize_device_path(path) else {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                if allow_auto {
                    "expected a dedicated Pico by-id device or auto"
                } else {
                    "expected a dedicated Pico by-id device (auto disallowed when pairing rear ToF)"
                },
            ));
        };
        // A pseudoterminal is for an entirely synthetic read-only bench.
        let mock = simulated(&norm)
            && !c.enable_motion
            && lidar_norm.as_deref().is_some_and(simulated)
            && c.uart_dev
                .as_deref()
                .is_none_or(|_| uart_norm.as_deref().is_some_and(simulated));
        let valid_path = mock || pico(&norm);
        if same_device_identity(path, &c.lidar_dev)
            || c.uart_dev
                .as_deref()
                .is_some_and(|u| same_device_identity(path, u))
            || !valid_path
        {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                if allow_auto {
                    "expected a dedicated Pico by-id device or auto"
                } else {
                    "expected a dedicated Pico by-id device (auto disallowed when pairing rear ToF)"
                },
            ));
        }
        Ok(())
    };
    let dual = c.tof_dev.is_some() && c.rear_tof_dev.is_some();
    if let Some(front) = c.tof_dev.as_deref() {
        check_dev(front, !dual)?;
    }
    if let Some(rear) = c.rear_tof_dev.as_deref() {
        check_dev(rear, false)?;
        if c.tof_dev
            .as_deref()
            .is_some_and(|front| same_device_identity(front, rear))
        {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "front and rear ToF devices must be distinct",
            ));
        }
    }
    Ok(())
}

fn resolve(name: &str) -> io::Result<PathBuf> {
    if name != "auto" {
        return Ok(name.into());
    }
    let mut ports = fs::read_dir(PORTS)?
        .filter_map(Result::ok)
        .map(|d| d.path())
        .filter(|p| pico(p));
    let path = ports
        .next()
        .ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, "no Pico depth bridge"))?;
    if ports.next().is_some() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "multiple Pico bridges, specify the depth device",
        ));
    }
    Ok(path)
}

struct Port {
    file: File,
    old: libc::termios,
}

impl Port {
    fn open(name: &str) -> io::Result<Self> {
        let file = File::options()
            .read(true)
            .custom_flags(libc::O_NONBLOCK | libc::O_NOCTTY)
            .open(resolve(name)?)?;
        if !normalize_device_path(name)
            .as_deref()
            .is_some_and(simulated)
        {
            // Check the open file, not just its symlink, before configuring it.
            let dev = file.metadata()?.rdev();
            let sys = fs::canonicalize(format!(
                "/sys/dev/char/{}:{}/device",
                libc::major(dev),
                libc::minor(dev)
            ))?;
            let usb = sys
                .ancestors()
                .find(|p| p.join("idVendor").is_file())
                .ok_or_else(|| io::Error::other("expected USB serial bridge"))?;
            if fs::read_to_string(usb.join("idVendor"))?.trim() != "2e8a"
                || fs::read_to_string(usb.join("idProduct"))?.trim() != "000a"
            {
                return Err(io::Error::other("unexpected Pico USB identifier"));
            }
        }
        let fd = file.as_raw_fd();
        // SAFETY: fd belongs to file. tcgetattr initializes old on success.
        // Both termios buffers live until the kernel copies their contents.
        unsafe {
            let mut old: libc::termios = std::mem::zeroed();
            if libc::flock(fd, libc::LOCK_EX | libc::LOCK_NB) < 0
                || libc::tcgetattr(fd, &mut old) < 0
                || libc::ioctl(fd, libc::TIOCEXCL) < 0
            {
                return Err(io::Error::last_os_error());
            }
            let port = Self { file, old };
            let mut raw = old;
            libc::cfmakeraw(&mut raw);
            raw.c_cflag &= !(libc::CSTOPB | libc::CRTSCTS);
            raw.c_cflag |= libc::CREAD | libc::CLOCAL;
            raw.c_cc[libc::VMIN] = 1;
            raw.c_cc[libc::VTIME] = 0;
            // TCSAFLUSH waits for queued output (including tty echo), which
            // can hang on a streaming Pico. Switch to raw mode first, then
            // discard stale input and any echo queued before the switch.
            if libc::cfsetspeed(&mut raw, libc::B115200) < 0
                || libc::tcsetattr(fd, libc::TCSANOW, &raw) < 0
                || libc::tcflush(fd, libc::TCIOFLUSH) < 0
            {
                return Err(io::Error::last_os_error());
            }
            Ok(port)
        }
    }
}

impl Drop for Port {
    fn drop(&mut self) {
        // SAFETY: the descriptor remains open and old was read from this tty.
        unsafe {
            let fd = self.file.as_raw_fd();
            libc::tcsetattr(fd, libc::TCSANOW, &self.old);
            // Restoring echo can race the next incoming row. A last close
            // must not wait for an output drain on this read-only bridge.
            libc::tcflush(fd, libc::TCOFLUSH);
            libc::ioctl(fd, libc::TIOCNXCL);
        }
    }
}

fn row(bytes: &[u8]) -> Option<(usize, [u16; 8])> {
    // The Pico pads the final comma with an ASCII space before CRLF.
    // Keep the comma and every field mandatory, including the eighth.
    let line = std::str::from_utf8(bytes)
        .ok()?
        .trim_end_matches([' ', '\r']);
    let (n, data) = line.strip_prefix('y')?.split_once(':')?;
    if n.len() != 1 {
        return None;
    }
    let y: usize = n.parse().ok()?;
    if y >= 8 {
        return None;
    }
    let mut fields = data.strip_suffix(',')?.split(',');
    let mut values = [0; 8];
    for v in &mut values {
        let s = fields.next()?;
        if !s.bytes().all(|c| c.is_ascii_digit()) {
            return None;
        }
        *v = s.parse().ok()?;
    }
    fields.next().is_none().then_some((y, values))
}

#[derive(Default)]
struct Decoder {
    line: Vec<u8>,
    next: usize,
    frame: Grid,
    broken: bool,
}

impl Decoder {
    fn send(&mut self, data: &[u8], mut emit: impl FnMut(Option<Grid>)) {
        for &c in data {
            if c != b'\n' {
                if self.line.len() <= ROW_LIMIT {
                    self.line.push(c);
                }
                continue;
            }
            let parsed = if self.line.len() <= ROW_LIMIT {
                row(&self.line)
            } else {
                None
            };
            self.line.clear();
            if parsed.as_ref().map(|(y, _)| *y) != Some(self.next) {
                self.next = 0;
                if !self.broken {
                    emit(None);
                }
                self.broken = true;
            }
            if let Some((y, values)) = parsed
                && y == self.next
            {
                self.frame[y] = values;
                self.next += 1;
                if self.next == 8 {
                    self.next = 0;
                    self.broken = false;
                    emit(Some(self.frame));
                }
            }
        }
    }
}

// Scan matching can hold the hub for longer than one 15 Hz frame. Keep
// reading the tty, preserving receipt times independently of publication.
const MAX_PENDING: usize = 4;

#[derive(Default)]
struct Pending(Vec<(u64, Option<Grid>)>);

impl Pending {
    fn push(&mut self, receipt_ms: u64, frame: Option<Grid>) {
        if self.0.len() == MAX_PENDING {
            // Never bridge an overrun, even if it happened within one read.
            self.0.clear();
            self.0.push((receipt_ms, None));
        } else {
            self.0.push((receipt_ms, frame));
        }
    }

    fn flush(&mut self, role: DepthRole, hub: &Mutex<HubState>) {
        if self.0.is_empty() {
            return;
        }
        if let Ok(mut g) = hub.try_lock() {
            match role {
                DepthRole::Front => g.front_tof_configured = true,
                DepthRole::Rear => g.rear_tof_configured = true,
            }
            let available_ms = g.mono_ms();
            let mut updated = false;
            for (receipt_ms, frame) in self.0.drain(..) {
                let res = match role {
                    DepthRole::Front => g.world.depth(receipt_ms, available_ms, frame),
                    DepthRole::Rear => g.world.rear_depth(receipt_ms, available_ms, frame),
                };
                if let Err(e) = res {
                    log::warn(role.log_tag(), &e.to_string());
                } else {
                    updated = true;
                }
            }
            if updated {
                g.sync_world_to_motion();
                g.check_dual_tof_lift(available_ms);
            }
        }
    }
}

fn listen(
    port: &mut Port,
    role: DepthRole,
    rotate_180: bool,
    started_at: Instant,
    stop: &AtomicBool,
    standby: Option<&crate::standby::StandbyCoordinator>,
    hub: &Mutex<HubState>,
) -> io::Result<()> {
    let mut decoder = Decoder::default();
    let mut pending = Pending::default();
    let mut data = [0u8; 2048];
    let mut last = Instant::now();
    while !stop.load(Ordering::Relaxed) && !standby.is_some_and(|s| s.is_standby()) {
        pending.flush(role, hub);
        match port.file.read(&mut data) {
            Ok(0) => return Err(io::Error::other("depth port disconnected")),
            Ok(n) => {
                let now = Instant::now();
                let ms = now.duration_since(started_at).as_millis() as u64;
                // Do not assemble a grid across an extended pause. If frames
                // arrive in a batch, their identical receipt times veto fusion.
                if now.duration_since(last) > Duration::from_millis(150) {
                    decoder = Decoder::default();
                    pending.push(ms, None);
                }
                last = now;
                decoder.send(&data[..n], |frame| {
                    let oriented = frame.map(|g| {
                        if rotate_180 {
                            mouse_sim::tof::Mount::rotate_grid_180(g)
                        } else {
                            g
                        }
                    });
                    pending.push(ms, oriented);
                });
            }
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                thread::sleep(Duration::from_millis(3))
            }
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(e),
        }
    }
    Ok(())
}

pub(super) fn run(
    name: &str,
    role: DepthRole,
    rotate_180: bool,
    started_at: Instant,
    hub: Arc<Mutex<HubState>>,
    stop: Arc<AtomicBool>,
    standby: Arc<crate::standby::StandbyCoordinator>,
) {
    let set_paused = |paused: bool| match role {
        DepthRole::Front => standby.set_depth_paused(paused),
        DepthRole::Rear => standby.set_rear_depth_paused(paused),
    };
    let mut warned = false;
    while !stop.load(Ordering::Relaxed) {
        if standby.is_standby() {
            set_paused(true);
            while !stop.load(Ordering::Relaxed) && standby.is_standby() {
                thread::sleep(Duration::from_millis(50));
            }
            set_paused(false);
            warned = false;
            continue;
        }
        let result = Port::open(name).and_then(|mut port| {
            warned = false;
            log::info(
                role.log_tag(),
                if rotate_180 {
                    "opened 8x8 depth bridge read-only (rotate_180=true)"
                } else {
                    "opened 8x8 depth bridge read-only"
                },
            );
            listen(
                &mut port,
                role,
                rotate_180,
                started_at,
                &stop,
                Some(&standby),
                &hub,
            )
        });
        if standby.is_standby() || stop.load(Ordering::Relaxed) {
            continue;
        }
        if let Err(e) = result {
            if standby.in_wake_grace() {
                thread::sleep(Duration::from_millis(250));
                continue;
            }
            if !warned {
                if let Ok(mut g) = hub.lock() {
                    let ms = g.mono_ms();
                    let res = match role {
                        DepthRole::Front => g.world.depth(ms, ms, None),
                        DepthRole::Rear => g.world.rear_depth(ms, ms, None),
                    };
                    if let Err(e) = res {
                        log::warn(role.log_tag(), &e.to_string());
                    }
                }
                log::warn(role.log_tag(), &format!("depth unavailable, retrying: {e}"));
                warned = true;
            }
            for _ in 0..20 {
                if stop.load(Ordering::Relaxed) || standby.is_standby() {
                    break;
                }
                thread::sleep(Duration::from_millis(100));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame() -> String {
        (0..8)
            .map(|i| format!("y{i}:0,1,2,3,4,5,6,{i},\r\n"))
            .collect()
    }

    #[test]
    fn busy_hub_delays_delivery_without_retiming_or_refreshing_frames() {
        use mouse_brain::sensors::{DepthFrame, FRONT_DEPTH};
        let hub = Mutex::new(HubState::new(
            "replay".into(),
            Instant::now() - Duration::from_secs(1),
            None,
            None,
            5,
            None,
            false,
            None,
            false,
            None,
        ));
        let mut pending = Pending::default();
        let held = hub.lock().unwrap();
        for ms in [600, 667, 734] {
            pending.push(ms, Some([[300; 8]; 8]));
            pending.flush(DepthRole::Front, &hub);
        }
        drop(held);
        pending.flush(DepthRole::Front, &hub);
        let g = hub.lock().unwrap();
        let point = g.world.point();
        let rows = point
            .between::<DepthFrame>(FRONT_DEPTH, 0, point.decision_ms())
            .unwrap();
        assert_eq!(
            rows.iter().map(|r| r.stamp.captured_ms).collect::<Vec<_>>(),
            [600, 667, 734]
        );
        assert!(
            rows.iter()
                .all(|r| r.stamp.available_ms == point.decision_ms())
        );
        assert!(point.fresh::<DepthFrame>(FRONT_DEPTH, 150).is_err());
    }

    #[test]
    fn overrun_marks_the_depth_window_invalid() {
        let mut pending = Pending::default();
        for _ in 0..=MAX_PENDING {
            pending.push(200, Some([[300; 8]; 8]));
        }
        assert_eq!(pending.0, [(200, None)]);
    }

    #[test]
    fn pico_padding_after_the_last_comma_preserves_all_eight_rows() {
        let mut decoder = Decoder::default();
        let mut events = vec![];
        let padded = frame().replace(",\r\n", ", \r\n");
        for chunk in padded.as_bytes().chunks(3) {
            decoder.send(chunk, |v| events.push(v));
        }
        let expected: Grid = std::array::from_fn(|i| [0, 1, 2, 3, 4, 5, 6, i as u16]);
        assert_eq!(events, [Some(expected)]);
        assert!(row(b"y0:0,1,2,3,4,5,6,7 \r").is_none());
        assert!(row(b"y0:0,1,2,3,4,5,6, \r").is_none());
        assert!(row(b"y0:0,1,2,3,4,5,6, 7, \r").is_none());
    }

    #[test]
    fn fragmented_rows_preserve_orientation_and_restart_cleanly() {
        let mut d = Decoder::default();
        let mut results = vec![];
        let grid: Grid = std::array::from_fn(|i| [0, 1, 2, 3, 4, 5, 6, i as u16]);
        for piece in frame().as_bytes().chunks(7) {
            d.send(piece, |v| results.push(v));
        }
        let damaged = frame().replace("y3:", "y4:");
        for bad in [
            damaged,
            frame().replace("6,2,", "2,"),
            "x".repeat(1024) + "\n",
            frame().replace("6,1,", "6,65536,"),
        ] {
            d.send(bad.as_bytes(), |v| results.push(v));
            assert_eq!(results.last(), Some(&None));
            d.send(frame().as_bytes(), |v| results.push(v));
            assert_eq!(results.last(), Some(&Some(grid)));
        }
        assert_eq!(results.len(), 9);
        assert_eq!(results[0], Some(grid));
    }

    #[test]
    fn simulated_port_requires_a_separate_read_only_bench() {
        let mut c = DaemonConfig {
            tof_dev: Some("/dev/pts/123".into()),
            ..Default::default()
        };
        assert!(validate_config(&c).is_err());
        c.lidar_dev = "/dev/pts/42".into();
        c.uart_dev = None;
        validate_config(&c).unwrap();
        c.enable_motion = true;
        assert!(validate_config(&c).is_err());
        c.tof_dev = Some("/dev/ttyACM0".into());
        assert!(validate_config(&c).is_err());
        c.tof_dev = Some("auto".into());
        validate_config(&c).unwrap();
        // Pairing rear ToF disallows `auto` on either sensor and requires distinct normalized by-id paths.
        c.rear_tof_dev = Some("/dev/serial/by-id/usb-Raspberry_Pi_Pico_TEST_REAR-if00".into());
        assert!(validate_config(&c).is_err());
        c.tof_dev = Some("/dev/serial/by-id/usb-Raspberry_Pi_Pico_TEST_REAR-if00".into());
        assert!(validate_config(&c).is_err());
        // Path alias with `/./` or `//` must still be rejected as the same physical device.
        c.tof_dev = Some("/dev/serial/by-id/./usb-Raspberry_Pi_Pico_TEST_REAR-if00".into());
        assert!(validate_config(&c).is_err());
        c.tof_dev = Some("/dev/serial//by-id/usb-Raspberry_Pi_Pico_TEST_REAR-if00".into());
        assert!(validate_config(&c).is_err());
        c.tof_dev = Some("/dev/serial/by-id/usb-Raspberry_Pi_Pico_TEST_FRONT-if00".into());
        validate_config(&c).unwrap();
    }
}
