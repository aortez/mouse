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
    path::{Path, PathBuf},
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

const PORTS: &str = "/dev/serial/by-id";
const ROW_LIMIT: usize = 56;

fn pico(path: &Path) -> bool {
    path.parent() == Some(Path::new(PORTS))
        && path
            .file_name()
            .and_then(|s| s.to_str())
            .is_some_and(|s| s.starts_with("usb-Raspberry_Pi_Pico_") && s.ends_with("-if00"))
}

fn simulated(path: &str) -> bool {
    path.strip_prefix("/dev/pts/")
        .is_some_and(|n| n.parse::<u32>().is_ok())
}

pub(super) fn validate_config(c: &DaemonConfig) -> io::Result<()> {
    let Some(path) = c.tof_dev.as_deref() else {
        return Ok(());
    };
    // A pseudoterminal is for an entirely synthetic read-only bench.
    let mock = simulated(path)
        && !c.enable_motion
        && simulated(&c.lidar_dev)
        && c.uart_dev.as_deref().is_none_or(simulated);
    if path == c.lidar_dev
        || c.uart_dev.as_deref() == Some(path)
        || (!mock && path != "auto" && !pico(Path::new(path)))
    {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "expected a dedicated Pico by-id device or auto",
        ));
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
        if !simulated(name) {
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
            if libc::cfsetspeed(&mut raw, libc::B115200) < 0
                || libc::tcsetattr(fd, libc::TCSAFLUSH, &raw) < 0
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

fn listen(
    port: &mut Port,
    stop: &AtomicBool,
    mut emit: impl FnMut(Option<Grid>),
) -> io::Result<()> {
    let mut decoder = Decoder::default();
    let mut data = [0u8; 2048];
    let mut last = Instant::now();
    while !stop.load(Ordering::Relaxed) {
        match port.file.read(&mut data) {
            Ok(0) => return Err(io::Error::other("depth port disconnected")),
            Ok(n) => {
                // Do not assemble a grid across an extended pause. If frames
                // arrive in a batch, their identical receipt times veto fusion.
                if last.elapsed() > Duration::from_millis(150) {
                    decoder = Decoder::default();
                    emit(None);
                }
                last = Instant::now();
                decoder.send(&data[..n], &mut emit);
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

pub(super) fn run(name: &str, hub: Arc<Mutex<HubState>>, stop: Arc<AtomicBool>) {
    let publish = |frame| {
        if let Ok(mut g) = hub.lock() {
            let ms = g.mono_ms();
            if let Err(e) = g.world.depth(ms, frame) {
                log::warn("tof", &e.to_string());
            }
        }
    };
    let mut warned = false;
    while !stop.load(Ordering::Relaxed) {
        let result = Port::open(name).and_then(|mut port| {
            warned = false;
            log::info("tof", "opened 8x8 depth bridge read-only");
            listen(&mut port, &stop, publish)
        });
        if let Err(e) = result {
            if !warned {
                publish(None);
                log::warn("tof", &format!("depth unavailable, retrying: {e}"));
                warned = true;
            }
            for _ in 0..20 {
                if stop.load(Ordering::Relaxed) {
                    return;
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
    }
}
