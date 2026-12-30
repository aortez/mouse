//! Low-power standby coordinator and Raspberry Pi 5 USB root-hub VBUS power gating.
//!
//! When Mouse sits idle (no active TCP clients, motion supervisor idle, camera inactive,
//! and inactivity timer expired — or on explicit `POST /standby`), `moused` pauses its
//! USB-backed sensor workers (`lidar`, `front_depth`, `acoustic`, `camera`) cleanly so
//! zero xruns or disconnect errors are recorded, and optionally disables all Pi 5 root-hub
//! USB-A ports via Linux sysfs (`usb*-port*/disable`) to cut USB VBUS power (~1.5-2.0 W)
//! while keeping the Pi 5, Wi-Fi, HTTP/TCP wake listeners, and GPIO UART ESP32 battery
//! monitor 100% live.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

/// Grace period after waking from standby during which USB re-enumeration errors
/// are treated as normal startup settling rather than hardware faults.
pub const WAKE_GRACE_DURATION: Duration = Duration::from_secs(6);
/// Maximum time `enter_standby` waits for USB workers to close file descriptors
/// before cutting USB VBUS power.
const WORKER_PAUSE_WAIT_TIMEOUT: Duration = Duration::from_millis(1_500);

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PowerMode {
    #[default]
    Active,
    Standby,
}

impl PowerMode {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Active => "active",
            Self::Standby => "standby",
        }
    }
}

/// JSON status snapshot exposed in `/status`, `/standby`, and `/wake`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct StandbySnapshot {
    pub mode: PowerMode,
    pub usb_vbus_off: bool,
    pub usb_ports_controlled: usize,
    pub idle_standby_secs: u64,
    pub idle_for_s: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub idle_remaining_s: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub standby_for_s: Option<f64>,
    pub entries_total: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub last_reason: Option<String>,
}

/// Controls Pi 5 root-hub USB port `disable` sysfs files to gate ganged USB-A VBUS power.
///
/// RAII `Drop` always re-enables (`0`) every port if the controller is dropped while
/// VBUS is off, complementing systemd's `ExecStopPost=+` safety hook.
#[derive(Debug)]
pub struct UsbPortPowerControl {
    paths: Vec<PathBuf>,
    vbus_off: bool,
}

impl UsbPortPowerControl {
    pub fn disabled() -> Self {
        Self {
            paths: Vec::new(),
            vbus_off: false,
        }
    }

    pub fn from_paths(mut paths: Vec<PathBuf>) -> Self {
        paths.sort();
        paths.dedup();
        Self {
            paths,
            vbus_off: false,
        }
    }

    /// Discover Linux root-hub USB port `disable` attributes under `/sys/bus/usb/devices`.
    pub fn discover_linux_root_ports() -> Self {
        Self::discover_in(Path::new("/sys/bus/usb/devices"))
    }

    pub fn discover_in(usb_devices_dir: &Path) -> Self {
        let mut paths = Vec::new();
        let Ok(entries) = fs::read_dir(usb_devices_dir) else {
            return Self::disabled();
        };
        for entry in entries.flatten() {
            let hub_name = entry.file_name();
            let Some(hub_str) = hub_name.to_str() else {
                continue;
            };
            // Match root-hub interface dirs like `1-0:1.0`, `2-0:1.0`, `3-0:1.0`, `4-0:1.0`.
            if !is_root_hub_iface(hub_str) {
                continue;
            }
            let Ok(ports) = fs::read_dir(entry.path()) else {
                continue;
            };
            for port in ports.flatten() {
                let pname = port.file_name();
                let Some(pstr) = pname.to_str() else {
                    continue;
                };
                if !is_root_hub_port_name(pstr) {
                    continue;
                }
                let disable_path = port.path().join("disable");
                if disable_path.is_file() && is_writable_path(&disable_path) {
                    paths.push(disable_path);
                }
            }
        }
        Self::from_paths(paths)
    }

    pub fn port_count(&self) -> usize {
        self.paths.len()
    }

    pub fn is_vbus_off(&self) -> bool {
        self.vbus_off
    }

    /// Set every managed root-hub port's `disable` attribute (`true` -> `"1\n"`, `false` -> `"0\n"`).
    ///
    /// When turning VBUS off (`disable == true`), if any port fails to write (e.g., missing
    /// permissions), any ports already written are rolled back to `"0\n"` immediately so we
    /// never leave USB in a half-disabled state.
    pub fn set_disabled(&mut self, disable: bool) -> Result<usize, String> {
        if self.paths.is_empty() {
            self.vbus_off = false;
            return Ok(0);
        }
        let payload = if disable { b"1\n" } else { b"0\n" };
        let mut written = 0usize;
        for (idx, path) in self.paths.iter().enumerate() {
            if let Err(err) = fs::write(path, payload) {
                if disable {
                    for rollback in &self.paths[..idx] {
                        let _ = fs::write(rollback, b"0\n");
                    }
                    self.vbus_off = false;
                }
                return Err(format!("failed writing {}: {err}", path.display()));
            }
            written += 1;
        }
        self.vbus_off = disable;
        Ok(written)
    }

    /// Best-effort unconditional restore of all managed USB ports to enabled (`0`).
    pub fn restore_all(&mut self) {
        if self.paths.is_empty() {
            self.vbus_off = false;
            return;
        }
        for path in &self.paths {
            let _ = fs::write(path, b"0\n");
        }
        self.vbus_off = false;
    }
}

impl Drop for UsbPortPowerControl {
    fn drop(&mut self) {
        if self.vbus_off {
            self.restore_all();
        }
    }
}

fn is_root_hub_iface(name: &str) -> bool {
    let Some((bus, rest)) = name.split_once("-0:") else {
        return false;
    };
    !bus.is_empty() && bus.bytes().all(|b| b.is_ascii_digit()) && rest == "1.0"
}

fn is_root_hub_port_name(name: &str) -> bool {
    let Some(after_usb) = name.strip_prefix("usb") else {
        return false;
    };
    let Some((bus, port)) = after_usb.split_once("-port") else {
        return false;
    };
    !bus.is_empty()
        && bus.bytes().all(|b| b.is_ascii_digit())
        && !port.is_empty()
        && port.bytes().all(|b| b.is_ascii_digit())
}

#[cfg(unix)]
fn is_writable_path(path: &Path) -> bool {
    use std::ffi::CString;
    use std::os::unix::ffi::OsStrExt;
    let Ok(c_path) = CString::new(path.as_os_str().as_bytes()) else {
        return false;
    };
    // SAFETY: NUL-terminated C string passed to access(2) for DAC write-permission check only.
    unsafe { libc::access(c_path.as_ptr(), libc::W_OK) == 0 }
}

#[cfg(not(unix))]
fn is_writable_path(path: &Path) -> bool {
    fs::metadata(path).is_ok_and(|m| !m.permissions().readonly())
}

struct StandbyInner {
    mode: PowerMode,
    usb_control: UsbPortPowerControl,
    idle_standby_secs: u64,
    last_activity: Instant,
    entered_at: Option<Instant>,
    wake_grace_until: Option<Instant>,
    entries_total: u64,
    last_reason: Option<String>,
    usb_warned_once: bool,
}

/// Thread-safe low-power standby coordinator shared by `HubState`, sensor workers,
/// HTTP endpoints, and the TCP accept loop.
pub struct StandbyCoordinator {
    standby_requested: Arc<AtomicBool>,
    lidar_paused: Arc<AtomicBool>,
    depth_paused: Arc<AtomicBool>,
    rear_depth_paused: Arc<AtomicBool>,
    console_paused: Arc<AtomicBool>,
    acoustic_paused: Arc<AtomicBool>,
    has_lidar: bool,
    has_depth: bool,
    has_rear_depth: bool,
    has_console: bool,
    has_acoustic: bool,
    transition_lock: Mutex<()>,
    inner: Mutex<StandbyInner>,
}

impl StandbyCoordinator {
    pub fn new(
        idle_standby_secs: u64,
        usb_control: UsbPortPowerControl,
        has_lidar: bool,
        has_depth: bool,
        has_acoustic: bool,
    ) -> Self {
        Self {
            standby_requested: Arc::new(AtomicBool::new(false)),
            lidar_paused: Arc::new(AtomicBool::new(!has_lidar)),
            depth_paused: Arc::new(AtomicBool::new(!has_depth)),
            rear_depth_paused: Arc::new(AtomicBool::new(true)),
            console_paused: Arc::new(AtomicBool::new(true)),
            acoustic_paused: Arc::new(AtomicBool::new(!has_acoustic)),
            has_lidar,
            has_depth,
            has_rear_depth: false,
            has_console: false,
            has_acoustic,
            transition_lock: Mutex::new(()),
            inner: Mutex::new(StandbyInner {
                mode: PowerMode::Active,
                usb_control,
                idle_standby_secs,
                last_activity: Instant::now(),
                entered_at: None,
                wake_grace_until: None,
                entries_total: 0,
                last_reason: None,
                usb_warned_once: false,
            }),
        }
    }

    pub fn is_standby(&self) -> bool {
        self.standby_requested.load(Ordering::Acquire)
    }

    pub fn standby_flag(&self) -> Arc<AtomicBool> {
        Arc::clone(&self.standby_requested)
    }

    pub fn set_lidar_paused(&self, paused: bool) {
        self.lidar_paused.store(paused, Ordering::Release);
    }

    pub fn with_rear_depth(mut self, has_rear_depth: bool) -> Self {
        self.has_rear_depth = has_rear_depth;
        self.rear_depth_paused = Arc::new(AtomicBool::new(!has_rear_depth));
        self
    }

    pub fn with_console(mut self, has_console: bool) -> Self {
        self.has_console = has_console;
        self.console_paused = Arc::new(AtomicBool::new(!has_console));
        self
    }

    pub fn set_depth_paused(&self, paused: bool) {
        self.depth_paused.store(paused, Ordering::Release);
    }

    pub fn set_rear_depth_paused(&self, paused: bool) {
        self.rear_depth_paused.store(paused, Ordering::Release);
    }

    pub fn set_console_paused(&self, paused: bool) {
        self.console_paused.store(paused, Ordering::Release);
    }

    pub fn set_acoustic_paused(&self, paused: bool) {
        self.acoustic_paused.store(paused, Ordering::Release);
    }

    pub fn acoustic_paused_flag(&self) -> Arc<AtomicBool> {
        Arc::clone(&self.acoustic_paused)
    }

    pub fn in_wake_grace(&self) -> bool {
        self.inner
            .lock()
            .ok()
            .and_then(|g| g.wake_grace_until)
            .is_some_and(|until| Instant::now() < until)
    }

    pub fn note_activity(&self) {
        if let Ok(mut g) = self.inner.lock() {
            g.last_activity = Instant::now();
        }
    }

    pub fn idle_standby_secs(&self) -> u64 {
        self.inner.lock().map(|g| g.idle_standby_secs).unwrap_or(0)
    }

    /// Evaluate whether the automatic inactivity timer has expired.
    /// When `busy` is true (active clients, motion, or camera), resets the inactivity timer.
    pub fn should_auto_standby(&self, busy: bool) -> bool {
        let Ok(mut g) = self.inner.lock() else {
            return false;
        };
        if busy {
            g.last_activity = Instant::now();
            return false;
        }
        g.idle_standby_secs > 0
            && g.mode == PowerMode::Active
            && g.last_activity.elapsed() >= Duration::from_secs(g.idle_standby_secs)
    }

    /// Cleanly enter low-power standby:
    /// 1. Signals all USB workers to close handles & stop capture (`standby_requested = true`)
    ///    and invokes `stop_camera()`.
    /// 2. Waits up to 1.5 s for active USB workers and camera to acknowledge pause.
    /// 3. Disables Pi 5 root-hub USB ports via sysfs (if available & writable).
    pub fn enter_standby(
        &self,
        reason: &str,
        stop_camera: impl Fn(),
        is_camera_active: impl Fn() -> bool,
        stop: &AtomicBool,
    ) -> Result<StandbySnapshot, String> {
        let _tx = self
            .transition_lock
            .lock()
            .map_err(|_| "standby lock poisoned".to_owned())?;
        if self.is_standby() {
            return Ok(self.snapshot(false));
        }

        // 1. Signal all USB workers + camera to pause cleanly BEFORE cutting USB power.
        self.standby_requested.store(true, Ordering::Release);
        stop_camera();

        // 2. Wait for enabled USB workers to release FDs / reap subprocesses cleanly.
        let deadline = Instant::now() + WORKER_PAUSE_WAIT_TIMEOUT;
        let mut all_paused = false;
        while Instant::now() < deadline {
            if stop.load(Ordering::Relaxed) || !self.standby_requested.load(Ordering::Acquire) {
                return Ok(self.snapshot(false));
            }
            let lidar_ok = !self.has_lidar || self.lidar_paused.load(Ordering::Acquire);
            let depth_ok = !self.has_depth || self.depth_paused.load(Ordering::Acquire);
            let rear_depth_ok =
                !self.has_rear_depth || self.rear_depth_paused.load(Ordering::Acquire);
            let console_ok = !self.has_console || self.console_paused.load(Ordering::Acquire);
            let acoustic_ok = !self.has_acoustic || self.acoustic_paused.load(Ordering::Acquire);
            let cam_ok = !is_camera_active();
            if lidar_ok && depth_ok && rear_depth_ok && console_ok && acoustic_ok && cam_ok {
                all_paused = true;
                break;
            }
            thread::sleep(Duration::from_millis(15));
        }

        if stop.load(Ordering::Relaxed) || !self.standby_requested.load(Ordering::Acquire) {
            return Ok(self.snapshot(false));
        }

        if !all_paused {
            // Never cut USB VBUS out from under a live worker FD.
            self.standby_requested.store(false, Ordering::Release);
            crate::log::warn(
                "power",
                "aborted standby entry: timed out waiting for USB workers to pause",
            );
            return Err("timed out waiting for USB workers to pause before standby".to_owned());
        }

        // 3. Cut USB VBUS via Pi 5 root-hub sysfs (best-effort; degrades gracefully to software standby).
        let (usb_off, ports_n) = if let Ok(mut g) = self.inner.lock() {
            let ports_n = g.usb_control.port_count();
            let usb_off = if ports_n > 0 {
                match g.usb_control.set_disabled(true) {
                    Ok(n) => n > 0,
                    Err(err) => {
                        if !g.usb_warned_once {
                            g.usb_warned_once = true;
                            crate::log::info(
                                "power",
                                &format!(
                                    "USB VBUS power gating unavailable ({err}); using software sensor standby"
                                ),
                            );
                        }
                        false
                    }
                }
            } else {
                false
            };
            g.mode = PowerMode::Standby;
            g.entered_at = Some(Instant::now());
            g.entries_total += 1;
            g.last_reason = Some(reason.to_owned());
            (usb_off, ports_n)
        } else {
            return Err("standby state lock poisoned".to_owned());
        };

        crate::log::info(
            "power",
            &format!(
                "entered low-power standby (reason={reason}, usb_vbus={}, ports={ports_n})",
                if usb_off { "off" } else { "unchanged" }
            ),
        );
        Ok(self.snapshot(false))
    }

    /// Wake immediately from low-power standby (idempotent; also resets inactivity timer when active).
    /// Returns `(woke_from_standby, snapshot)`.
    pub fn wake(&self, reason: &str) -> (bool, StandbySnapshot) {
        let Ok(_tx) = self.transition_lock.lock() else {
            return (false, self.snapshot(false));
        };
        let was_standby = self.standby_requested.load(Ordering::Acquire);
        if !was_standby {
            self.note_activity();
            return (false, self.snapshot(false));
        }

        let (standby_s, usb_was_off) = if let Ok(mut g) = self.inner.lock() {
            let usb_was_off = g.usb_control.is_vbus_off();
            if usb_was_off {
                g.usb_control.restore_all();
            }
            let standby_s = g
                .entered_at
                .take()
                .map_or(0.0, |t| t.elapsed().as_secs_f64());
            g.mode = PowerMode::Active;
            g.last_activity = Instant::now();
            g.wake_grace_until = Some(Instant::now() + WAKE_GRACE_DURATION);
            g.last_reason = Some(format!("wake:{reason}"));
            (standby_s, usb_was_off)
        } else {
            (0.0, false)
        };

        // Release USB workers AFTER VBUS has been restored.
        self.standby_requested.store(false, Ordering::Release);

        crate::log::info(
            "power",
            &format!(
                "woke from low-power standby (reason={reason}, standby={standby_s:.1}s, usb_vbus={})",
                if usb_was_off { "restored" } else { "unchanged" }
            ),
        );
        (true, self.snapshot(false))
    }

    /// Unconditionally restore USB VBUS on daemon shutdown.
    pub fn restore_on_shutdown(&self) {
        if let Ok(mut g) = self.inner.lock()
            && g.usb_control.is_vbus_off()
        {
            g.usb_control.restore_all();
        }
    }

    pub fn snapshot(&self, busy: bool) -> StandbySnapshot {
        let Ok(g) = self.inner.lock() else {
            return StandbySnapshot {
                mode: PowerMode::Active,
                usb_vbus_off: false,
                usb_ports_controlled: 0,
                idle_standby_secs: 0,
                idle_for_s: 0.0,
                idle_remaining_s: None,
                standby_for_s: None,
                entries_total: 0,
                last_reason: None,
            };
        };
        let idle_for_s = if busy || g.mode == PowerMode::Standby {
            0.0
        } else {
            (g.last_activity.elapsed().as_secs_f64() * 10.0).round() / 10.0
        };
        let idle_remaining_s = if g.mode == PowerMode::Active && g.idle_standby_secs > 0 && !busy {
            let rem =
                (g.idle_standby_secs as f64 - g.last_activity.elapsed().as_secs_f64()).max(0.0);
            Some((rem * 10.0).round() / 10.0)
        } else {
            None
        };
        let standby_for_s = g
            .entered_at
            .map(|t| (t.elapsed().as_secs_f64() * 10.0).round() / 10.0);
        StandbySnapshot {
            mode: g.mode,
            usb_vbus_off: g.usb_control.is_vbus_off(),
            usb_ports_controlled: g.usb_control.port_count(),
            idle_standby_secs: g.idle_standby_secs,
            idle_for_s,
            idle_remaining_s,
            standby_for_s,
            entries_total: g.entries_total,
            last_reason: g.last_reason.clone(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn discovers_only_root_hub_port_disable_files_not_external_hubs() {
        let dir = std::env::temp_dir().join(format!(
            "moused-usb-disc-{}-{}",
            std::process::id(),
            Instant::now().elapsed().as_nanos()
        ));
        let root1 = dir.join("1-0:1.0").join("usb1-port1");
        let root3 = dir.join("3-0:1.0").join("usb3-port2");
        let ext_hub = dir.join("3-1:1.0").join("3-1-port1");
        fs::create_dir_all(&root1).unwrap();
        fs::create_dir_all(&root3).unwrap();
        fs::create_dir_all(&ext_hub).unwrap();
        fs::write(root1.join("disable"), "0\n").unwrap();
        fs::write(root3.join("disable"), "0\n").unwrap();
        fs::write(ext_hub.join("disable"), "0\n").unwrap();

        let ctrl = UsbPortPowerControl::discover_in(&dir);
        assert_eq!(ctrl.port_count(), 2);
        assert!(ctrl.paths.contains(&root1.join("disable")));
        assert!(ctrl.paths.contains(&root3.join("disable")));
        assert!(!ctrl.paths.contains(&ext_hub.join("disable")));

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn usb_power_control_rolls_back_on_error_and_restores_on_drop() {
        let dir = std::env::temp_dir().join(format!(
            "moused-usb-ctrl-{}-{}",
            std::process::id(),
            Instant::now().elapsed().as_nanos()
        ));
        fs::create_dir_all(&dir).unwrap();
        let p1 = dir.join("port1_disable");
        let p2 = dir.join("port2_disable");
        let missing = dir.join("missing_dir").join("disable");
        fs::write(&p1, "0\n").unwrap();
        fs::write(&p2, "0\n").unwrap();

        // Failing on a later port must roll p1 back to "0\n".
        let mut failing = UsbPortPowerControl::from_paths(vec![p1.clone(), missing]);
        assert!(failing.set_disabled(true).is_err());
        assert!(!failing.is_vbus_off());
        assert_eq!(fs::read_to_string(&p1).unwrap(), "0\n");

        // Dropping a controller while VBUS is off must automatically write "0\n" to every port.
        {
            let mut ctrl = UsbPortPowerControl::from_paths(vec![p1.clone(), p2.clone()]);
            assert_eq!(ctrl.set_disabled(true).unwrap(), 2);
            assert!(ctrl.is_vbus_off());
            assert_eq!(fs::read_to_string(&p1).unwrap(), "1\n");
            assert_eq!(fs::read_to_string(&p2).unwrap(), "1\n");
        }
        assert_eq!(fs::read_to_string(&p1).unwrap(), "0\n");
        assert_eq!(fs::read_to_string(&p2).unwrap(), "0\n");

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn standby_coordinator_waits_for_worker_pause_toggles_usb_and_wakes_cleanly() {
        let dir = std::env::temp_dir().join(format!(
            "moused-standby-coord-{}-{}",
            std::process::id(),
            Instant::now().elapsed().as_nanos()
        ));
        fs::create_dir_all(&dir).unwrap();
        let p1 = dir.join("usb1_disable");
        fs::write(&p1, "0\n").unwrap();

        let ctrl = UsbPortPowerControl::from_paths(vec![p1.clone()]);
        let coord = Arc::new(StandbyCoordinator::new(1, ctrl, true, false, true));
        let stop = Arc::new(AtomicBool::new(false));

        // Busy activity resets idle timer.
        assert!(!coord.should_auto_standby(true));
        let snap0 = coord.snapshot(false);
        assert_eq!(snap0.mode, PowerMode::Active);
        assert!(!snap0.usb_vbus_off);
        assert_eq!(snap0.usb_ports_controlled, 1);

        // Simulate workers acknowledging standby 40 ms after standby_requested flips true.
        let c_bg = Arc::clone(&coord);
        let worker_sim = thread::spawn(move || {
            while !c_bg.is_standby() {
                thread::sleep(Duration::from_millis(5));
            }
            // Before workers ack, USB port must still be powered on ("0\n").
            thread::sleep(Duration::from_millis(40));
            c_bg.set_lidar_paused(true);
            c_bg.set_acoustic_paused(true);
        });

        let cam_stopped = Arc::new(AtomicBool::new(false));
        let cam_stopped_c = Arc::clone(&cam_stopped);
        let snap1 = coord
            .enter_standby(
                "operator",
                move || cam_stopped_c.store(true, Ordering::Relaxed),
                || false,
                &stop,
            )
            .unwrap();
        worker_sim.join().unwrap();

        assert!(cam_stopped.load(Ordering::Relaxed));
        assert_eq!(snap1.mode, PowerMode::Standby);
        assert!(snap1.usb_vbus_off);
        assert_eq!(snap1.entries_total, 1);
        assert_eq!(fs::read_to_string(&p1).unwrap(), "1\n");

        // Wake restores USB VBUS to "0\n" BEFORE clearing standby_requested and enters grace window.
        let (woke, snap2) = coord.wake("tcp_client");
        assert!(woke);
        assert_eq!(snap2.mode, PowerMode::Active);
        assert!(!snap2.usb_vbus_off);
        assert!(!coord.is_standby());
        assert!(coord.in_wake_grace());
        assert_eq!(fs::read_to_string(&p1).unwrap(), "0\n");

        // Second wake while already active is a clean no-op.
        let (woke2, _) = coord.wake("operator");
        assert!(!woke2);

        let _ = fs::remove_dir_all(&dir);
    }
}
