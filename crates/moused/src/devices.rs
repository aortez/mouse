//! Unified hardware device health, reconnect tracking, ESP32 reboot detection, and
//! self-diagnostics (`GET /devices`) for `moused`.

use serde::Serialize;

use crate::acoustic::AcousticStatusSnapshot;
use crate::host::HostSnapshot;
use crate::power::{BatteryLevel, PowerSnapshot};

/// Threshold beyond which live LiDAR / ESP32 frames are flagged stale in diagnostics.
pub const SENSOR_STALE_WARN_MS: u64 = 2_000;
/// Root filesystem usage warning & error thresholds.
pub const DISK_WARN_RATIO: f64 = 0.85;
pub const DISK_ERR_RATIO: f64 = 0.95;
/// Backwards jump in ESP32 `millis()` that indicates a microcontroller reset.
const ESP32_REBOOT_BACKSTEP_MS: u64 = 2_000;

#[derive(Clone, Debug, Default, Serialize)]
pub struct SerialLinkHealth {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub device: Option<String>,
    pub state: &'static str,
    pub connected: bool,
    pub opens_total: u64,
    pub disconnects_total: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub last_error: Option<String>,
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct CameraHealth {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub device: Option<String>,
    pub state: &'static str,
    pub active: bool,
    pub frames_total: u64,
    pub errors_total: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub last_error: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct DoctorCheck {
    pub subsystem: &'static str,
    pub status: &'static str,
    pub summary: String,
}

#[derive(Clone, Debug, Serialize)]
pub struct DevicesReport {
    pub ok: bool,
    pub healthy: bool,
    pub source: String,
    pub warnings: Vec<String>,
    pub errors: Vec<String>,
    pub checks: Vec<DoctorCheck>,
    pub lidar: LidarDeviceReport,
    pub esp32: Esp32DeviceReport,
    pub camera: CameraHealth,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub acoustic: Option<AcousticStatusSnapshot>,
    pub gimbal: GimbalDeviceReport,
    pub host_health: HostDeviceReport,
}

#[derive(Clone, Debug, Serialize)]
pub struct LidarDeviceReport {
    #[serde(flatten)]
    pub link: SerialLinkHealth,
    pub scans_total: u64,
    pub crc_errors_total: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub age_ms: Option<u64>,
}

#[derive(Clone, Debug, Serialize)]
pub struct Esp32DeviceReport {
    #[serde(flatten)]
    pub link: SerialLinkHealth,
    pub frames_total: u64,
    pub reboots_total: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub fw: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub uptime_s: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ctrl_max_dt_us: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ctrl_missed_deadlines: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ina219_overflow: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub age_ms: Option<u64>,
}

#[derive(Clone, Debug, Serialize)]
pub struct GimbalDeviceReport {
    pub enabled: bool,
    pub pan_deg: Option<f64>,
    pub tilt_deg: Option<f64>,
    pub servo_errors_total: u64,
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct HostDeviceReport {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ipv4: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub wifi_rssi_dbm: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cpu_temp_c: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub disk_used_ratio: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub disk_available_bytes: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub under_voltage_now: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub under_voltage_occurred: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub throttled_now: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub throttled_raw: Option<u32>,
}

/// Runtime inputs assembled from `HubState` to generate a full `DevicesReport`.
pub struct DeviceEvalInput<'a> {
    pub source: &'a str,
    pub now_ms: u64,
    pub scans_total: u64,
    pub crc_errors_total: u64,
    pub last_scan_mono_ms: Option<u64>,
    pub telemetry_total: u64,
    pub last_tel_mono_ms: Option<u64>,
    pub fw: Option<u64>,
    pub esp32_ms: Option<u64>,
    pub ctrl_max_dt_us: Option<u64>,
    pub ctrl_missed_deadlines: Option<u64>,
    pub ina219_overflow: Option<bool>,
    pub camera: CameraHealth,
    pub acoustic: Option<AcousticStatusSnapshot>,
    pub gimbal_enabled: bool,
    pub pan_deg: Option<f64>,
    pub tilt_deg: Option<f64>,
    pub servo_errors_total: u64,
    pub power: &'a PowerSnapshot,
    pub host: Option<&'a HostSnapshot>,
}

/// Stateful tracker for serial link opens/disconnects and ESP32 unexpected resets.
#[derive(Clone, Debug, Default)]
pub struct DeviceHealthTracker {
    pub lidar: SerialLinkHealth,
    pub uart: SerialLinkHealth,
    last_esp32_ms: Option<u64>,
    pub esp32_reboots_total: u64,
}

impl DeviceHealthTracker {
    pub fn new(lidar_dev: Option<String>, uart_dev: Option<String>, is_replay: bool) -> Self {
        let initial_lidar_state = if is_replay {
            "replay"
        } else if lidar_dev.as_deref().is_none_or(str::is_empty) {
            "disabled"
        } else {
            "disconnected"
        };
        let initial_uart_state = if is_replay {
            "replay"
        } else if uart_dev.is_none() {
            "disabled"
        } else {
            "disconnected"
        };
        Self {
            lidar: SerialLinkHealth {
                device: lidar_dev.filter(|s| !s.is_empty()),
                state: initial_lidar_state,
                connected: is_replay,
                opens_total: 0,
                disconnects_total: 0,
                last_error: None,
            },
            uart: SerialLinkHealth {
                device: uart_dev,
                state: initial_uart_state,
                connected: is_replay,
                opens_total: 0,
                disconnects_total: 0,
                last_error: None,
            },
            last_esp32_ms: None,
            esp32_reboots_total: 0,
        }
    }

    pub fn record_lidar_open(&mut self) {
        self.lidar.connected = true;
        self.lidar.state = "online";
        self.lidar.opens_total += 1;
        self.lidar.last_error = None;
    }

    pub fn record_lidar_standby(&mut self) {
        self.lidar.connected = false;
        self.lidar.state = "standby";
        self.lidar.last_error = None;
    }

    pub fn record_lidar_error(&mut self, err: String, was_connected: bool) {
        if was_connected {
            self.lidar.disconnects_total += 1;
        }
        self.lidar.connected = false;
        self.lidar.state = "disconnected";
        self.lidar.last_error = Some(err);
    }

    pub fn record_uart_open(&mut self) {
        self.uart.connected = true;
        self.uart.state = "online";
        self.uart.opens_total += 1;
        self.uart.last_error = None;
    }

    pub fn record_uart_error(&mut self, err: String, was_connected: bool) {
        if was_connected {
            self.uart.disconnects_total += 1;
        }
        self.uart.connected = false;
        self.uart.state = "disconnected";
        self.uart.last_error = Some(err);
    }

    /// Track ESP32 monotonic uptime (`ms` field in `T=1001`); returns `true` if a reboot was detected.
    pub fn observe_esp32_ms(&mut self, esp32_ms: u64) -> bool {
        let rebooted = self
            .last_esp32_ms
            .is_some_and(|prev| esp32_ms + ESP32_REBOOT_BACKSTEP_MS < prev);
        if rebooted {
            self.esp32_reboots_total += 1;
        }
        self.last_esp32_ms = Some(esp32_ms);
        rebooted
    }

    pub fn evaluate(&self, input: &DeviceEvalInput<'_>) -> DevicesReport {
        let mut checks = Vec::new();
        let mut warnings = Vec::new();
        let mut errors = Vec::new();
        let is_live = input.source == "live";

        let mut push_check = |subsystem: &'static str, status: &'static str, summary: String| {
            if status == "warn" {
                warnings.push(format!("{subsystem}: {summary}"));
            } else if status == "err" {
                errors.push(format!("{subsystem}: {summary}"));
            }
            checks.push(DoctorCheck {
                subsystem,
                status,
                summary,
            });
        };

        // 1. LiDAR
        let lidar_age = input
            .last_scan_mono_ms
            .map(|t| input.now_ms.saturating_sub(t));
        let mut lidar_link = self.lidar.clone();
        if lidar_link.connected && lidar_age.is_some_and(|a| a > SENSOR_STALE_WARN_MS) {
            lidar_link.state = "stale";
        }
        let (lidar_status, lidar_msg) = if !is_live {
            (
                "ok",
                format!(
                    "replay ({} scans, {} crc)",
                    input.scans_total, input.crc_errors_total
                ),
            )
        } else if lidar_link.state == "standby" {
            ("ok", "standby (low-power mode)".to_owned())
        } else if !lidar_link.connected {
            (
                "err",
                format!(
                    "disconnected ({})",
                    lidar_link
                        .last_error
                        .as_deref()
                        .unwrap_or("device unavailable")
                ),
            )
        } else if lidar_age.is_none_or(|a| a > SENSOR_STALE_WARN_MS) {
            (
                "err",
                format!(
                    "stale (age={}ms, scans={})",
                    lidar_age.unwrap_or(input.now_ms),
                    input.scans_total
                ),
            )
        } else if lidar_link.disconnects_total > 0 {
            (
                "warn",
                format!(
                    "online ({} scans, {} reconnects, {} crc)",
                    input.scans_total, lidar_link.disconnects_total, input.crc_errors_total
                ),
            )
        } else {
            (
                "ok",
                format!(
                    "online ({} scans, age={}ms, {} crc)",
                    input.scans_total,
                    lidar_age.unwrap_or(0),
                    input.crc_errors_total
                ),
            )
        };
        push_check("lidar", lidar_status, lidar_msg);

        // 2. ESP32 UART / MotorCore / INA219
        let tel_age = input
            .last_tel_mono_ms
            .map(|t| input.now_ms.saturating_sub(t));
        let mut uart_link = self.uart.clone();
        if uart_link.connected && tel_age.is_some_and(|a| a > SENSOR_STALE_WARN_MS) {
            uart_link.state = "stale";
        }
        let fw_label = input
            .fw
            .map_or_else(|| "stock".to_owned(), |v| format!("v{v}"));
        let (esp_status, esp_msg) = if uart_link.state == "disabled" {
            ("warn", "disabled (--uart none)".to_owned())
        } else if is_live && !uart_link.connected {
            (
                "err",
                format!(
                    "disconnected ({})",
                    uart_link
                        .last_error
                        .as_deref()
                        .unwrap_or("serial unavailable")
                ),
            )
        } else if is_live && tel_age.is_none_or(|a| a > SENSOR_STALE_WARN_MS) {
            (
                "err",
                format!(
                    "telemetry stale (age={}ms, frames={})",
                    tel_age.unwrap_or(input.now_ms),
                    input.telemetry_total
                ),
            )
        } else if input.ina219_overflow == Some(true) {
            (
                "warn",
                format!("fw={fw_label} INA219 current/power ADC overflow"),
            )
        } else if input.ctrl_missed_deadlines.is_some_and(|m| m > 0) {
            (
                "warn",
                format!(
                    "fw={fw_label} missed={} max_dt={}us",
                    input.ctrl_missed_deadlines.unwrap_or(0),
                    input.ctrl_max_dt_us.unwrap_or(0)
                ),
            )
        } else if self.esp32_reboots_total > 0 {
            (
                "warn",
                format!(
                    "fw={fw_label} online ({} unexpected reboot(s), dt={}us)",
                    self.esp32_reboots_total,
                    input.ctrl_max_dt_us.unwrap_or(0)
                ),
            )
        } else {
            (
                "ok",
                format!(
                    "fw={fw_label} online ({} frames, dt={}us, miss={})",
                    input.telemetry_total,
                    input.ctrl_max_dt_us.unwrap_or(0),
                    input.ctrl_missed_deadlines.unwrap_or(0)
                ),
            )
        };
        push_check("esp32", esp_status, esp_msg);

        // 3. Camera
        let (cam_status, cam_msg) = match input.camera.state {
            "disabled" => ("ok", "disabled (--camera none)".to_owned()),
            "error" => (
                "warn",
                format!(
                    "error: {} (errors={})",
                    input
                        .camera
                        .last_error
                        .as_deref()
                        .unwrap_or("capture failed"),
                    input.camera.errors_total
                ),
            ),
            "online" => (
                "ok",
                format!(
                    "streaming on {} ({} frames)",
                    input.camera.device.as_deref().unwrap_or("?"),
                    input.camera.frames_total
                ),
            ),
            _ => (
                "ok",
                format!(
                    "standby on {} ({} frames served)",
                    input.camera.device.as_deref().unwrap_or("?"),
                    input.camera.frames_total
                ),
            ),
        };
        push_check("camera", cam_status, cam_msg);

        // 4. Power & Tether
        let p = input.power;
        let (pwr_status, pwr_msg) = if p.samples == 0 {
            ("warn", "waiting for battery telemetry".to_owned())
        } else if p.level == BatteryLevel::Critical {
            let cd = p
                .critical_shutdown_in_s
                .map_or(String::new(), |s| format!(" · poweroff in {s}s"));
            (
                "err",
                format!("{:.2}V ({:.0}%) CRITICAL{cd}", p.v_volts, p.soc_pct),
            )
        } else if p.level == BatteryLevel::Low {
            (
                "warn",
                format!(
                    "{:.2}V ({:.0}%) LOW · tether={} ({})",
                    p.v_volts,
                    p.soc_pct,
                    p.tether_state.as_str(),
                    p.tether_source
                ),
            )
        } else {
            (
                "ok",
                format!(
                    "{:.2}V ({:.0}%{}) · {} · tether={} ({})",
                    p.v_volts,
                    p.soc_pct,
                    if p.soc_calibrated { " cal" } else { " est" },
                    p.state.as_str(),
                    p.tether_state.as_str(),
                    p.tether_source
                ),
            )
        };
        push_check("power", pwr_status, pwr_msg);

        // 5. Pi host hardware (under-voltage / throttling / thermal / disk / network)
        let mut host_dev = HostDeviceReport::default();
        if let Some(h) = input.host {
            host_dev.ipv4 = h.ipv4.clone();
            host_dev.wifi_rssi_dbm = h.wifi.first().map(|w| w.signal_dbm);
            host_dev.cpu_temp_c = h.cpu_temp_c;
            if let Some(d) = &h.disk {
                host_dev.disk_used_ratio = Some(d.used_ratio);
                host_dev.disk_available_bytes = Some(d.available_bytes);
                let pct = d.used_ratio * 100.0;
                let avail_gb = d.available_bytes as f64 / (1024.0 * 1024.0 * 1024.0);
                let (ds, dm) = if d.used_ratio >= DISK_ERR_RATIO {
                    (
                        "err",
                        format!("{} {:.1}% full ({avail_gb:.2} GiB free)", d.mount, pct),
                    )
                } else if d.used_ratio >= DISK_WARN_RATIO {
                    (
                        "warn",
                        format!("{} {:.1}% full ({avail_gb:.2} GiB free)", d.mount, pct),
                    )
                } else {
                    (
                        "ok",
                        format!("{} {:.1}% used ({avail_gb:.2} GiB free)", d.mount, pct),
                    )
                };
                push_check("disk", ds, dm);
            }
            if let Some(th) = &h.throttled {
                host_dev.under_voltage_now = Some(th.under_voltage_now);
                host_dev.under_voltage_occurred = Some(th.under_voltage_occurred);
                host_dev.throttled_now = Some(th.throttled_now);
                host_dev.throttled_raw = Some(th.raw);
                let (ts, tm) = if th.under_voltage_now {
                    ("err", format!("5V UNDER-VOLTAGE ACTIVE ({})", th.raw_hex))
                } else if th.throttled_now || th.soft_temp_limit_now {
                    (
                        "warn",
                        format!("CPU thermal throttling active ({})", th.raw_hex),
                    )
                } else if th.under_voltage_occurred || th.throttled_occurred {
                    (
                        "warn",
                        format!(
                            "historical under-voltage/throttle since boot ({})",
                            th.raw_hex
                        ),
                    )
                } else {
                    (
                        "ok",
                        format!("no under-voltage or throttling ({})", th.raw_hex),
                    )
                };
                push_check("pi_power", ts, tm);
            }
            let net_msg = match (&h.ipv4, h.wifi.first()) {
                (Some(ip), Some(w)) => format!("{ip} ({} {:.0} dBm)", w.iface, w.signal_dbm),
                (Some(ip), None) => ip.clone(),
                (None, Some(w)) => format!("{} {:.0} dBm (no IPv4)", w.iface, w.signal_dbm),
                (None, None) => "no IPv4 / Wi-Fi detected".to_owned(),
            };
            let net_status = if h.ipv4.is_none() && is_live {
                "warn"
            } else {
                "ok"
            };
            push_check("network", net_status, net_msg);
        }

        // 6. Optional live USB acoustic stream
        if let Some(ref ac) = input.acoustic {
            let (ac_status, ac_msg) = if ac.state == "standby" {
                (
                    "ok",
                    format!("{} ({}) · standby (low-power mode)", ac.sensor, ac.device),
                )
            } else if !ac.connected {
                (
                    "warn",
                    ac.last_error
                        .clone()
                        .unwrap_or_else(|| format!("{} ({})", ac.device, ac.state)),
                )
            } else if ac.frames_total == 0 {
                (
                    "warn",
                    format!(
                        "{} ({}) waiting for first acoustic frame",
                        ac.sensor, ac.device
                    ),
                )
            } else if ac.age_ms.is_none_or(|age| age > SENSOR_STALE_WARN_MS) {
                (
                    "warn",
                    format!(
                        "{} stale ({} ms) · {} frames · {} xruns",
                        ac.sensor,
                        ac.age_ms.unwrap_or(0),
                        ac.frames_total,
                        ac.xruns_total
                    ),
                )
            } else if ac.xruns_total > 0 {
                (
                    "warn",
                    format!(
                        "{} ({}) · {} frames · {} xruns · dsp {:.0}us",
                        ac.sensor, ac.device, ac.frames_total, ac.xruns_total, ac.dsp_us_ema
                    ),
                )
            } else {
                (
                    "ok",
                    format!(
                        "{} ({}) · {} frames · 0 xruns · dsp {:.0}us",
                        ac.sensor, ac.device, ac.frames_total, ac.dsp_us_ema
                    ),
                )
            };
            push_check("acoustic", ac_status, ac_msg);
        }

        DevicesReport {
            ok: true,
            healthy: errors.is_empty(),
            source: input.source.to_owned(),
            warnings,
            errors,
            checks,
            lidar: LidarDeviceReport {
                link: lidar_link,
                scans_total: input.scans_total,
                crc_errors_total: input.crc_errors_total,
                age_ms: lidar_age,
            },
            esp32: Esp32DeviceReport {
                link: uart_link,
                frames_total: input.telemetry_total,
                reboots_total: self.esp32_reboots_total,
                fw: input.fw,
                uptime_s: input.esp32_ms.map(|ms| ms as f64 / 1000.0),
                ctrl_max_dt_us: input.ctrl_max_dt_us,
                ctrl_missed_deadlines: input.ctrl_missed_deadlines,
                ina219_overflow: input.ina219_overflow,
                age_ms: tel_age,
            },
            camera: input.camera.clone(),
            acoustic: input.acoustic.clone(),
            gimbal: GimbalDeviceReport {
                enabled: input.gimbal_enabled,
                pan_deg: input.pan_deg,
                tilt_deg: input.tilt_deg,
                servo_errors_total: input.servo_errors_total,
            },
            host_health: host_dev,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::host::{DiskStats, PiThrottleFlags};

    #[test]
    fn detects_esp32_reboots_and_flags_undervoltage_and_disk_warnings() {
        let mut tracker = DeviceHealthTracker::new(
            Some("/dev/mouse-lidar".to_owned()),
            Some("/dev/ttyAMA0".to_owned()),
            false,
        );
        tracker.record_lidar_open();
        tracker.record_uart_open();

        assert!(!tracker.observe_esp32_ms(10_000));
        assert!(!tracker.observe_esp32_ms(15_000));
        // ESP32 millis() jumping backwards > 2 s counts as a reboot.
        assert!(tracker.observe_esp32_ms(1_200));
        assert_eq!(tracker.esp32_reboots_total, 1);

        let power = PowerSnapshot {
            samples: 10,
            v_volts: 11.65,
            soc_pct: 62.0,
            ..PowerSnapshot::default()
        };
        let host = HostSnapshot {
            cpu_cores: 4,
            cpu_usage_ratio: 0.1,
            cpu_user_seconds: 1.0,
            cpu_system_seconds: 1.0,
            cpu_idle_seconds: 8.0,
            cpu_iowait_seconds: 0.0,
            cpu_other_seconds: 0.0,
            load1: 0.1,
            load5: 0.1,
            load15: 0.1,
            mem_total_bytes: 4_000_000_000,
            mem_available_bytes: 3_000_000_000,
            mem_used_bytes: 1_000_000_000,
            mem_used_ratio: 0.25,
            cpu_temp_c: Some(45.0),
            cpu_freq_mhz: Some(2400.0),
            cpu_governor: Some("ondemand".to_owned()),
            cpu_max_freq_ratio: Some(0.82),
            fan: None,
            pmic_power: None,
            net: Vec::new(),
            wifi: Vec::new(),
            ipv4: Some("10.0.0.42".to_owned()),
            disk: Some(DiskStats {
                mount: "/".to_owned(),
                total_bytes: 32_000_000_000,
                available_bytes: 3_000_000_000,
                used_bytes: 29_000_000_000,
                used_ratio: 0.906,
            }),
            throttled: Some(PiThrottleFlags::from_raw(0x50001)),
        };
        let report = tracker.evaluate(&DeviceEvalInput {
            source: "live",
            now_ms: 5_000,
            scans_total: 40,
            crc_errors_total: 0,
            last_scan_mono_ms: Some(4_950),
            telemetry_total: 80,
            last_tel_mono_ms: Some(4_960),
            fw: Some(5),
            esp32_ms: Some(1_200),
            ctrl_max_dt_us: Some(10_050),
            ctrl_missed_deadlines: Some(0),
            ina219_overflow: Some(false),
            camera: CameraHealth {
                device: Some("/dev/mouse-camera".to_owned()),
                state: "standby",
                active: false,
                frames_total: 3,
                errors_total: 0,
                last_error: None,
            },
            acoustic: None,
            gimbal_enabled: true,
            pan_deg: Some(0.0),
            tilt_deg: Some(0.0),
            servo_errors_total: 0,
            power: &power,
            host: Some(&host),
        });
        assert!(!report.healthy, "active under-voltage must mark unhealthy");
        assert!(report.errors.iter().any(|e| e.contains("UNDER-VOLTAGE")));
        assert!(report.warnings.iter().any(|w| w.contains("reboot")));
        assert!(report.warnings.iter().any(|w| w.contains("90.6%")));
        assert_eq!(report.esp32.reboots_total, 1);
    }
}
