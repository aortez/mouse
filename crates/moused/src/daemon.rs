//! Persistent multi-client `moused` daemon hub with continuous power monitoring
//! and lightweight built-in HTTP endpoints (`/health`, `/status`, `/events`,
//! `/metrics`, and `/snapshot.jpg`).

use std::fmt::Write as _;
use std::io::{self, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::PathBuf;
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, SyncSender, TrySendError};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use mouse_sim::{comparison, ld19};
use serde::Serialize;
use serde_json::{Value, json};

use crate::host::HostMetricsTracker;
use crate::log::{self, LogLevel, RateLimitedCounter};
use crate::power::{PowerEvent, PowerEventKind, PowerSnapshot, PowerTracker};
use crate::{PROTOCOL_VERSION, RevolutionFramer, StreamEvent, hex_encode};
#[cfg(unix)]
use crate::{ReadOnlySerial, parse_esp32_telemetry};

const CLIENT_QUEUE_CAP: usize = 128;
const CLIENT_WRITE_TIMEOUT: Duration = Duration::from_millis(500);
const POWER_HEARTBEAT_MS: u64 = 5_000;
const FAULT_LOG_COOLDOWN: Duration = Duration::from_secs(60);
pub const DEFAULT_STATUS_INTERVAL_SECS: u64 = 900;

pub struct DaemonConfig {
    pub listen_addr: String,
    pub http_addr: Option<String>,
    pub lidar_dev: String,
    pub uart_dev: Option<String>,
    pub camera_dev: Option<String>,
    pub power_log: Option<PathBuf>,
    pub replay_bytes: Option<Vec<u8>>,
    pub status_interval_secs: u64,
}

struct ClientSink {
    id: u64,
    tx: SyncSender<Arc<String>>,
}

#[derive(Clone, Debug, Default, Serialize)]
struct Esp32Diag {
    #[serde(skip_serializing_if = "Option::is_none")]
    fw: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    current_a: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    power_w: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    ctrl_max_dt_us: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    ctrl_missed_deadlines: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    ticks_l: Option<i64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    ticks_r: Option<i64>,
}

fn parse_esp32_diag(raw: &str) -> Option<Esp32Diag> {
    let v: Value = serde_json::from_str(raw.trim()).ok()?;
    let diag = Esp32Diag {
        fw: v.get("fw").and_then(Value::as_u64),
        current_a: v.get("ma").and_then(Value::as_f64).map(|ma| ma / 1000.0),
        power_w: v.get("mw").and_then(Value::as_f64).map(|mw| mw / 1000.0),
        ctrl_max_dt_us: v.get("dt").and_then(Value::as_u64),
        ctrl_missed_deadlines: v.get("miss").and_then(Value::as_u64),
        ticks_l: v.get("el").and_then(Value::as_i64),
        ticks_r: v.get("er").and_then(Value::as_i64),
    };
    if diag.fw.is_some()
        || diag.current_a.is_some()
        || diag.power_w.is_some()
        || diag.ctrl_max_dt_us.is_some()
    {
        Some(diag)
    } else {
        None
    }
}

struct HubState {
    source: String,
    started_at: Instant,
    started_unix_s: u64,
    power: PowerTracker,
    host: HostMetricsTracker,
    last_power_broadcast_ms: Option<u64>,
    last_telemetry: Option<StreamEvent>,
    esp32_diag: Option<Esp32Diag>,
    last_scan_mono_ms: Option<u64>,
    scans_total: u64,
    crc_errors_total: u64,
    telemetry_total: u64,
    servo_errors_total: u64,
    next_client_id: u64,
    clients: Vec<ClientSink>,
    esp32_seen: bool,
    crc_warn_limiter: RateLimitedCounter,
    miss_warn_limiter: RateLimitedCounter,
    prev_status_scans: u64,
    prev_status_tel: u64,
    prev_status_crc: u64,
}

impl HubState {
    fn new(source: String, power_log: Option<PathBuf>) -> Self {
        Self {
            source,
            started_at: Instant::now(),
            started_unix_s: now_unix_s(),
            power: PowerTracker::new(power_log),
            host: HostMetricsTracker::new(),
            last_power_broadcast_ms: None,
            last_telemetry: None,
            esp32_diag: None,
            last_scan_mono_ms: None,
            scans_total: 0,
            crc_errors_total: 0,
            telemetry_total: 0,
            servo_errors_total: 0,
            next_client_id: 1,
            clients: Vec::new(),
            esp32_seen: false,
            crc_warn_limiter: RateLimitedCounter::new(FAULT_LOG_COOLDOWN),
            miss_warn_limiter: RateLimitedCounter::new(FAULT_LOG_COOLDOWN),
            prev_status_scans: 0,
            prev_status_tel: 0,
            prev_status_crc: 0,
        }
    }

    fn broadcast_event(&mut self, event: &StreamEvent) {
        let Ok(mut line) = serde_json::to_string(event) else {
            return;
        };
        line.push('\n');
        let shared = Arc::new(line);
        // Non-blocking fan-out: drop disconnected or wedged clients without ever stalling sensors.
        self.clients
            .retain(|c| match c.tx.try_send(Arc::clone(&shared)) {
                Ok(()) => true,
                Err(TrySendError::Full(_)) => false,
                Err(TrySendError::Disconnected(_)) => false,
            });
    }

    fn observe_event(&mut self, event: StreamEvent) {
        match &event {
            StreamEvent::Scan {
                mono_ms,
                crc_errors,
                ..
            } => {
                self.scans_total += 1;
                self.crc_errors_total = *crc_errors;
                self.last_scan_mono_ms = Some(*mono_ms);
                if let Some(delta) = self.crc_warn_limiter.check(Instant::now(), *crc_errors) {
                    log::warn(
                        "lidar",
                        &format!("+{delta} LD19 CRC errors (total={crc_errors})"),
                    );
                }
            }
            StreamEvent::ServoError { .. } => {
                self.servo_errors_total += 1;
            }
            StreamEvent::Telemetry {
                mono_ms,
                v_volts,
                l_mps,
                r_mps,
                raw_esp32,
                ..
            } => {
                self.telemetry_total += 1;
                if let Some(raw) = raw_esp32
                    && let Some(diag) = parse_esp32_diag(raw)
                {
                    if let Some(miss) = diag.ctrl_missed_deadlines
                        && let Some(delta) = self.miss_warn_limiter.check(Instant::now(), miss)
                    {
                        log::warn(
                            "esp32",
                            &format!(
                                "+{delta} missed 100Hz control deadlines (total={miss}, max_dt={}us)",
                                diag.ctrl_max_dt_us.unwrap_or(0)
                            ),
                        );
                    }
                    self.esp32_diag = Some(diag);
                }
                self.last_telemetry = Some(event.clone());
                let motors_idle = *l_mps == 0.0 && *r_mps == 0.0;
                let emitted = self
                    .power
                    .observe(*mono_ms, now_unix_s(), *v_volts, motors_idle);
                if !self.esp32_seen {
                    self.esp32_seen = true;
                    let fw_tag = self
                        .esp32_diag
                        .as_ref()
                        .and_then(|d| d.fw)
                        .map_or_else(|| "stock".to_owned(), |v| format!("v{v}"));
                    let snap = self.power.snapshot();
                    log::info(
                        "esp32",
                        &format!(
                            "telemetry online fw={fw_tag} v={:.2}V ({}, {})",
                            snap.v_volts,
                            snap.state.as_str(),
                            snap.level.as_str()
                        ),
                    );
                }
                for ev in &emitted {
                    if ev.kind == PowerEventKind::Boot {
                        continue;
                    }
                    let lvl = match ev.kind {
                        PowerEventKind::BatteryLow | PowerEventKind::BatteryCritical => {
                            LogLevel::Warn
                        }
                        _ => LogLevel::Info,
                    };
                    log::log(
                        lvl,
                        "power",
                        &format!("{}: {}", ev.kind.as_str(), ev.detail),
                    );
                }
                let due_heartbeat = self
                    .last_power_broadcast_ms
                    .is_none_or(|prev| mono_ms.saturating_sub(prev) >= POWER_HEARTBEAT_MS);
                if !emitted.is_empty() || due_heartbeat {
                    self.last_power_broadcast_ms = Some(*mono_ms);
                    let power_ev = build_power_stream_event(
                        *mono_ms,
                        &self.power.snapshot(),
                        emitted.last().or_else(|| self.power.latest_event()),
                    );
                    self.broadcast_event(&power_ev);
                }
            }
            StreamEvent::Hello { .. } | StreamEvent::Power { .. } => {}
        }
        self.broadcast_event(&event);
    }

    fn add_client(&mut self) -> (u64, mpsc::Receiver<Arc<String>>, Vec<StreamEvent>) {
        let id = self.next_client_id;
        self.next_client_id += 1;
        let (tx, rx) = mpsc::sync_channel(CLIENT_QUEUE_CAP);
        self.clients.push(ClientSink { id, tx });
        let mut init = vec![StreamEvent::Hello {
            version: PROTOCOL_VERSION,
            source: self.source.clone(),
        }];
        let p = self.power.snapshot();
        if p.samples > 0 {
            init.push(build_power_stream_event(
                p.last_mono_ms,
                &p,
                self.power.latest_event(),
            ));
        }
        if let Some(tel) = &self.last_telemetry {
            init.push(tel.clone());
        }
        (id, rx, init)
    }

    fn remove_client(&mut self, id: u64) {
        self.clients.retain(|c| c.id != id);
    }

    fn format_status_line(&mut self) -> String {
        let up_s = self.started_at.elapsed().as_secs();
        let up_str = format_uptime_compact(up_s);
        let p = self.power.snapshot();
        let host = self.host.sample();

        let d_scans = self.scans_total.saturating_sub(self.prev_status_scans);
        let d_tel = self.telemetry_total.saturating_sub(self.prev_status_tel);
        let d_crc = self.crc_errors_total.saturating_sub(self.prev_status_crc);
        self.prev_status_scans = self.scans_total;
        self.prev_status_tel = self.telemetry_total;
        self.prev_status_crc = self.crc_errors_total;

        let mut line = String::with_capacity(256);
        let _ = write!(line, "up={up_str}");
        if p.samples > 0 {
            let _ = write!(line, " v={:.2}V ({}", p.v_volts, p.state.as_str());
            if let Some(d) = &self.esp32_diag
                && let (Some(a), Some(w)) = (d.current_a, d.power_w)
            {
                let _ = write!(line, ", {a:.2}A/{w:.1}W");
            }
            let _ = write!(line, ")");
        } else {
            let _ = write!(line, " v=n/a");
        }
        if let Some(h) = host {
            let ram_mib = h.mem_used_bytes / (1024 * 1024);
            let _ = write!(
                line,
                " cpu={:.1}% ram={}MiB({:.1}%)",
                h.cpu_usage_ratio * 100.0,
                ram_mib,
                h.mem_used_ratio * 100.0
            );
            if let Some(t) = h.cpu_temp_c {
                let _ = write!(line, " temp={t:.1}C");
            }
            if let Some(w) = h.wifi.first() {
                let _ = write!(line, " {}={:.0}dBm", w.iface, w.signal_dbm);
            }
        }
        let _ = write!(
            line,
            " scans=+{d_scans}(+{d_crc}crc) tel=+{d_tel} clients={}",
            self.clients.len()
        );
        if let Some(d) = &self.esp32_diag
            && let Some(dt) = d.ctrl_max_dt_us
        {
            let _ = write!(
                line,
                " esp32_dt={dt}us(miss={})",
                d.ctrl_missed_deadlines.unwrap_or(0)
            );
        }
        line
    }

    fn health_json(&self) -> serde_json::Value {
        let p = self.power.snapshot();
        let uptime_s = self.started_at.elapsed().as_secs_f64();
        let now_ms = self.started_at.elapsed().as_millis() as u64;
        let scan_age_ms = self.last_scan_mono_ms.map(|m| now_ms.saturating_sub(m));
        let tel_age_ms = (p.samples > 0).then(|| now_ms.saturating_sub(p.last_mono_ms));
        json!({
            "ok": true,
            "version": PROTOCOL_VERSION,
            "source": self.source,
            "uptime_s": (uptime_s * 10.0).round() / 10.0,
            "clients": self.clients.len(),
            "scans_total": self.scans_total,
            "telemetry_total": self.telemetry_total,
            "scan_age_ms": scan_age_ms,
            "telemetry_age_ms": tel_age_ms,
            "battery_volts": (p.samples > 0).then_some((p.v_volts * 100.0).round() / 100.0),
            "power_state": p.state,
            "battery_level": p.level,
        })
    }

    fn status_json(&mut self) -> serde_json::Value {
        let p = self.power.snapshot();
        let host = self.host.sample();
        let uptime_s = self.started_at.elapsed().as_secs_f64();
        let recent_events: Vec<PowerEvent> =
            self.power.events().into_iter().rev().take(20).collect();
        json!({
            "version": PROTOCOL_VERSION,
            "source": self.source,
            "started_unix_s": self.started_unix_s,
            "uptime_s": (uptime_s * 10.0).round() / 10.0,
            "clients": self.clients.len(),
            "scans_total": self.scans_total,
            "crc_errors_total": self.crc_errors_total,
            "telemetry_total": self.telemetry_total,
            "servo_errors_total": self.servo_errors_total,
            "power": p,
            "host": host,
            "esp32": self.esp32_diag,
            "recent_power_events": recent_events,
            "last_telemetry": self.last_telemetry,
        })
    }

    fn metrics_text(&mut self) -> String {
        let p = self.power.snapshot();
        let host = self.host.sample();
        let uptime_s = self.started_at.elapsed().as_secs_f64();
        let mut out = String::with_capacity(4096);
        let _ = writeln!(out, "# HELP mouse_info Static daemon metadata.");
        let _ = writeln!(out, "# TYPE mouse_info gauge");
        let _ = writeln!(
            out,
            "mouse_info{{version=\"{}\",source=\"{}\"}} 1",
            PROTOCOL_VERSION, self.source
        );
        let _ = writeln!(
            out,
            "# HELP mouse_uptime_seconds Seconds since moused started."
        );
        let _ = writeln!(out, "# TYPE mouse_uptime_seconds gauge");
        let _ = writeln!(out, "mouse_uptime_seconds {uptime_s:.2}");
        let _ = writeln!(
            out,
            "# HELP mouse_connected_clients Connected live stream TCP clients."
        );
        let _ = writeln!(out, "# TYPE mouse_connected_clients gauge");
        let _ = writeln!(out, "mouse_connected_clients {}", self.clients.len());
        let _ = writeln!(
            out,
            "# HELP mouse_lidar_scans_total Total LiDAR revolutions received."
        );
        let _ = writeln!(out, "# TYPE mouse_lidar_scans_total counter");
        let _ = writeln!(out, "mouse_lidar_scans_total {}", self.scans_total);
        let _ = writeln!(
            out,
            "# HELP mouse_lidar_crc_errors_total Total LD19 CRC errors."
        );
        let _ = writeln!(out, "# TYPE mouse_lidar_crc_errors_total counter");
        let _ = writeln!(
            out,
            "mouse_lidar_crc_errors_total {}",
            self.crc_errors_total
        );
        let _ = writeln!(
            out,
            "# HELP mouse_telemetry_frames_total Total ESP32 T=1001 frames received."
        );
        let _ = writeln!(out, "# TYPE mouse_telemetry_frames_total counter");
        let _ = writeln!(out, "mouse_telemetry_frames_total {}", self.telemetry_total);
        if let Some(StreamEvent::Telemetry { odl_cm, odr_cm, .. }) = &self.last_telemetry {
            let _ = writeln!(
                out,
                "# HELP mouse_odometer_cm Cumulative wheel odometer in centimetres."
            );
            let _ = writeln!(out, "# TYPE mouse_odometer_cm gauge");
            let _ = writeln!(out, "mouse_odometer_cm{{wheel=\"left\"}} {odl_cm:.1}");
            let _ = writeln!(out, "mouse_odometer_cm{{wheel=\"right\"}} {odr_cm:.1}");
        }
        if p.samples > 0 {
            let _ = writeln!(
                out,
                "# HELP mouse_battery_volts Instantaneous 3S pack voltage."
            );
            let _ = writeln!(out, "# TYPE mouse_battery_volts gauge");
            let _ = writeln!(out, "mouse_battery_volts {:.3}", p.v_volts);
            let _ = writeln!(
                out,
                "# HELP mouse_battery_ema_volts Smoothed 3S pack voltage."
            );
            let _ = writeln!(out, "# TYPE mouse_battery_ema_volts gauge");
            let _ = writeln!(out, "mouse_battery_ema_volts {:.3}", p.ema_v);
            let _ = writeln!(
                out,
                "# HELP mouse_battery_min_volts Minimum 3S pack voltage since daemon start."
            );
            let _ = writeln!(out, "# TYPE mouse_battery_min_volts gauge");
            let _ = writeln!(out, "mouse_battery_min_volts {:.3}", p.min_v);
            let _ = writeln!(
                out,
                "# HELP mouse_battery_max_volts Maximum 3S pack voltage since daemon start."
            );
            let _ = writeln!(out, "# TYPE mouse_battery_max_volts gauge");
            let _ = writeln!(out, "mouse_battery_max_volts {:.3}", p.max_v);
            let _ = writeln!(
                out,
                "# HELP mouse_battery_dv_dt_volts_per_minute Rolling idle voltage slope."
            );
            let _ = writeln!(out, "# TYPE mouse_battery_dv_dt_volts_per_minute gauge");
            let _ = writeln!(
                out,
                "mouse_battery_dv_dt_volts_per_minute {:.4}",
                p.dv_dt_v_per_min
            );
            let _ = writeln!(
                out,
                "# HELP mouse_battery_charging 1 when charger detected (charging or full), 0 otherwise."
            );
            let _ = writeln!(out, "# TYPE mouse_battery_charging gauge");
            let _ = writeln!(
                out,
                "mouse_battery_charging {}",
                if p.state.is_on_charger() { 1 } else { 0 }
            );
            let _ = writeln!(out, "# HELP mouse_battery_level 0=ok, 1=low, 2=critical.");
            let _ = writeln!(out, "# TYPE mouse_battery_level gauge");
            let _ = writeln!(out, "mouse_battery_level {}", p.level.as_metric_value());
            let _ = writeln!(
                out,
                "# HELP mouse_power_events_total Total power and charger state transitions."
            );
            let _ = writeln!(out, "# TYPE mouse_power_events_total counter");
            for (kind, count) in self.power.event_counts() {
                let _ = writeln!(
                    out,
                    "mouse_power_events_total{{kind=\"{}\"}} {count}",
                    kind.as_str()
                );
            }
        }
        if let Some(diag) = &self.esp32_diag {
            if let Some(a) = diag.current_a {
                let _ = writeln!(
                    out,
                    "# HELP mouse_battery_current_amps Live INA219 DC bus current in amperes."
                );
                let _ = writeln!(out, "# TYPE mouse_battery_current_amps gauge");
                let _ = writeln!(out, "mouse_battery_current_amps {a:.3}");
            }
            if let Some(w) = diag.power_w {
                let _ = writeln!(
                    out,
                    "# HELP mouse_battery_power_watts Live INA219 DC bus power in watts."
                );
                let _ = writeln!(out, "# TYPE mouse_battery_power_watts gauge");
                let _ = writeln!(out, "mouse_battery_power_watts {w:.3}");
            }
            if let Some(fw) = diag.fw {
                let _ = writeln!(
                    out,
                    "# HELP mouse_esp32_fw_version Running ESP32 motor controller firmware revision."
                );
                let _ = writeln!(out, "# TYPE mouse_esp32_fw_version gauge");
                let _ = writeln!(out, "mouse_esp32_fw_version {fw}");
            }
            if let Some(dt) = diag.ctrl_max_dt_us {
                let _ = writeln!(
                    out,
                    "# HELP mouse_esp32_ctrl_max_dt_us Worst-case 100 Hz control loop interval in microseconds."
                );
                let _ = writeln!(out, "# TYPE mouse_esp32_ctrl_max_dt_us gauge");
                let _ = writeln!(out, "mouse_esp32_ctrl_max_dt_us {dt}");
            }
            if let Some(miss) = diag.ctrl_missed_deadlines {
                let _ = writeln!(
                    out,
                    "# HELP mouse_esp32_ctrl_missed_deadlines_total Cumulative missed 100 Hz control deadlines."
                );
                let _ = writeln!(
                    out,
                    "# TYPE mouse_esp32_ctrl_missed_deadlines_total counter"
                );
                let _ = writeln!(out, "mouse_esp32_ctrl_missed_deadlines_total {miss}");
            }
        }
        if let Some(h) = host {
            let _ = writeln!(
                out,
                "# HELP mouse_host_cpu_cores Number of logical CPU cores on the rover host."
            );
            let _ = writeln!(out, "# TYPE mouse_host_cpu_cores gauge");
            let _ = writeln!(out, "mouse_host_cpu_cores {}", h.cpu_cores);
            let _ = writeln!(
                out,
                "# HELP mouse_host_cpu_usage_ratio Rover host CPU utilization ratio (0.0 to 1.0)."
            );
            let _ = writeln!(out, "# TYPE mouse_host_cpu_usage_ratio gauge");
            let _ = writeln!(out, "mouse_host_cpu_usage_ratio {:.4}", h.cpu_usage_ratio);
            let _ = writeln!(
                out,
                "# HELP mouse_host_cpu_seconds_total Cumulative rover host CPU seconds by mode."
            );
            let _ = writeln!(out, "# TYPE mouse_host_cpu_seconds_total counter");
            let _ = writeln!(
                out,
                "mouse_host_cpu_seconds_total{{mode=\"user\"}} {:.2}",
                h.cpu_user_seconds
            );
            let _ = writeln!(
                out,
                "mouse_host_cpu_seconds_total{{mode=\"system\"}} {:.2}",
                h.cpu_system_seconds
            );
            let _ = writeln!(
                out,
                "mouse_host_cpu_seconds_total{{mode=\"idle\"}} {:.2}",
                h.cpu_idle_seconds
            );
            let _ = writeln!(
                out,
                "mouse_host_cpu_seconds_total{{mode=\"iowait\"}} {:.2}",
                h.cpu_iowait_seconds
            );
            let _ = writeln!(
                out,
                "mouse_host_cpu_seconds_total{{mode=\"other\"}} {:.2}",
                h.cpu_other_seconds
            );
            let _ = writeln!(
                out,
                "# HELP mouse_host_load1 Rover host 1-minute load average."
            );
            let _ = writeln!(out, "# TYPE mouse_host_load1 gauge");
            let _ = writeln!(out, "mouse_host_load1 {:.2}", h.load1);
            let _ = writeln!(
                out,
                "# HELP mouse_host_load5 Rover host 5-minute load average."
            );
            let _ = writeln!(out, "# TYPE mouse_host_load5 gauge");
            let _ = writeln!(out, "mouse_host_load5 {:.2}", h.load5);
            let _ = writeln!(
                out,
                "# HELP mouse_host_load15 Rover host 15-minute load average."
            );
            let _ = writeln!(out, "# TYPE mouse_host_load15 gauge");
            let _ = writeln!(out, "mouse_host_load15 {:.2}", h.load15);
            let _ = writeln!(
                out,
                "# HELP mouse_host_memory_total_bytes Total physical RAM in bytes."
            );
            let _ = writeln!(out, "# TYPE mouse_host_memory_total_bytes gauge");
            let _ = writeln!(out, "mouse_host_memory_total_bytes {}", h.mem_total_bytes);
            let _ = writeln!(
                out,
                "# HELP mouse_host_memory_available_bytes Available RAM in bytes (MemAvailable)."
            );
            let _ = writeln!(out, "# TYPE mouse_host_memory_available_bytes gauge");
            let _ = writeln!(
                out,
                "mouse_host_memory_available_bytes {}",
                h.mem_available_bytes
            );
            let _ = writeln!(
                out,
                "# HELP mouse_host_memory_used_bytes Used RAM in bytes (MemTotal - MemAvailable)."
            );
            let _ = writeln!(out, "# TYPE mouse_host_memory_used_bytes gauge");
            let _ = writeln!(out, "mouse_host_memory_used_bytes {}", h.mem_used_bytes);
            let _ = writeln!(
                out,
                "# HELP mouse_host_memory_used_ratio Used RAM fraction (0.0 to 1.0)."
            );
            let _ = writeln!(out, "# TYPE mouse_host_memory_used_ratio gauge");
            let _ = writeln!(out, "mouse_host_memory_used_ratio {:.4}", h.mem_used_ratio);
            if let Some(temp_c) = h.cpu_temp_c {
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_cpu_temp_celsius Rover host SoC temperature in degrees Celsius."
                );
                let _ = writeln!(out, "# TYPE mouse_host_cpu_temp_celsius gauge");
                let _ = writeln!(out, "mouse_host_cpu_temp_celsius {temp_c:.2}");
            }
            if !h.net.is_empty() {
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_net_receive_bytes_total Total network bytes received per interface."
                );
                let _ = writeln!(out, "# TYPE mouse_host_net_receive_bytes_total counter");
                for n in &h.net {
                    let _ = writeln!(
                        out,
                        "mouse_host_net_receive_bytes_total{{iface=\"{}\"}} {}",
                        n.iface, n.rx_bytes
                    );
                }
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_net_transmit_bytes_total Total network bytes transmitted per interface."
                );
                let _ = writeln!(out, "# TYPE mouse_host_net_transmit_bytes_total counter");
                for n in &h.net {
                    let _ = writeln!(
                        out,
                        "mouse_host_net_transmit_bytes_total{{iface=\"{}\"}} {}",
                        n.iface, n.tx_bytes
                    );
                }
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_net_receive_packets_total Total network packets received per interface."
                );
                let _ = writeln!(out, "# TYPE mouse_host_net_receive_packets_total counter");
                for n in &h.net {
                    let _ = writeln!(
                        out,
                        "mouse_host_net_receive_packets_total{{iface=\"{}\"}} {}",
                        n.iface, n.rx_packets
                    );
                }
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_net_transmit_packets_total Total network packets transmitted per interface."
                );
                let _ = writeln!(out, "# TYPE mouse_host_net_transmit_packets_total counter");
                for n in &h.net {
                    let _ = writeln!(
                        out,
                        "mouse_host_net_transmit_packets_total{{iface=\"{}\"}} {}",
                        n.iface, n.tx_packets
                    );
                }
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_net_receive_errors_total Total network receive errors and drops per interface."
                );
                let _ = writeln!(out, "# TYPE mouse_host_net_receive_errors_total counter");
                for n in &h.net {
                    let _ = writeln!(
                        out,
                        "mouse_host_net_receive_errors_total{{iface=\"{}\"}} {}",
                        n.iface, n.rx_errors
                    );
                }
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_net_transmit_errors_total Total network transmit errors and drops per interface."
                );
                let _ = writeln!(out, "# TYPE mouse_host_net_transmit_errors_total counter");
                for n in &h.net {
                    let _ = writeln!(
                        out,
                        "mouse_host_net_transmit_errors_total{{iface=\"{}\"}} {}",
                        n.iface, n.tx_errors
                    );
                }
                let has_carrier = h.net.iter().any(|n| n.carrier.is_some());
                if has_carrier {
                    let _ = writeln!(
                        out,
                        "# HELP mouse_host_net_carrier 1 when link carrier is up on the interface, 0 otherwise."
                    );
                    let _ = writeln!(out, "# TYPE mouse_host_net_carrier gauge");
                    for n in &h.net {
                        if let Some(up) = n.carrier {
                            let _ = writeln!(
                                out,
                                "mouse_host_net_carrier{{iface=\"{}\"}} {}",
                                n.iface,
                                if up { 1 } else { 0 }
                            );
                        }
                    }
                }
            }
            if !h.wifi.is_empty() {
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_wifi_signal_dbm Wi-Fi receive signal level (RSSI) in dBm."
                );
                let _ = writeln!(out, "# TYPE mouse_host_wifi_signal_dbm gauge");
                for w in &h.wifi {
                    let _ = writeln!(
                        out,
                        "mouse_host_wifi_signal_dbm{{iface=\"{}\"}} {:.1}",
                        w.iface, w.signal_dbm
                    );
                }
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_wifi_link_quality Wi-Fi link quality reported by kernel wireless stats."
                );
                let _ = writeln!(out, "# TYPE mouse_host_wifi_link_quality gauge");
                for w in &h.wifi {
                    let _ = writeln!(
                        out,
                        "mouse_host_wifi_link_quality{{iface=\"{}\"}} {:.1}",
                        w.iface, w.link_quality
                    );
                }
                let _ = writeln!(
                    out,
                    "# HELP mouse_host_wifi_retries_total Cumulative Wi-Fi excessive-retry discarded packets."
                );
                let _ = writeln!(out, "# TYPE mouse_host_wifi_retries_total counter");
                for w in &h.wifi {
                    let _ = writeln!(
                        out,
                        "mouse_host_wifi_retries_total{{iface=\"{}\"}} {}",
                        w.iface, w.retries
                    );
                }
            }
        }
        out
    }
}

fn build_power_stream_event(
    mono_ms: u64,
    snap: &PowerSnapshot,
    recent: Option<&PowerEvent>,
) -> StreamEvent {
    StreamEvent::Power {
        mono_ms,
        state: snap.state,
        level: snap.level,
        v_volts: snap.v_volts,
        ema_v: snap.ema_v,
        dv_dt_v_per_min: snap.dv_dt_v_per_min,
        recent_event: recent.map(|e| format!("{}: {}", e.kind.as_str(), e.detail)),
    }
}

fn format_uptime_compact(secs: u64) -> String {
    let days = secs / 86_400;
    let hours = (secs % 86_400) / 3_600;
    let mins = (secs % 3_600) / 60;
    if days > 0 {
        format!("{days}d{hours}h{mins}m")
    } else if hours > 0 {
        format!("{hours}h{mins}m")
    } else if mins > 0 {
        format!("{mins}m")
    } else {
        format!("{secs}s")
    }
}

fn now_unix_s() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs())
}

/// If a local persistent `moused --daemon` is already listening at `addr`, relay its
/// NDJSON stream to `stdout` until `stop` or `stdin` EOF and return `Ok(true)`.
/// Returns `Ok(false)` immediately if nothing is listening at `addr`.
#[cfg(unix)]
pub fn try_relay_tcp_to_stdio(addr: &str, stop: &AtomicBool) -> io::Result<bool> {
    use std::net::ToSocketAddrs;
    let Some(sock) = addr.to_socket_addrs().ok().and_then(|mut it| it.next()) else {
        return Ok(false);
    };
    let Ok(mut stream) = TcpStream::connect_timeout(&sock, Duration::from_millis(250)) else {
        return Ok(false);
    };
    let _ = stream.set_read_timeout(Some(Duration::from_millis(50)));
    let mut out = crate::BoundedFdWriter::new(
        libc::STDOUT_FILENO,
        stop,
        true,
        crate::DEFAULT_WRITE_TIMEOUT,
    )?;
    let mut buf = [0u8; 4096];
    while !stop.load(Ordering::Relaxed) && !crate::stdin_closed() {
        match stream.read(&mut buf) {
            Ok(0) => break,
            Ok(n) => {
                if out.write_all(&buf[..n]).is_err() {
                    break;
                }
            }
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                ) => {}
            Err(_) => break,
        }
    }
    Ok(true)
}

/// Run the persistent multi-client `moused` daemon until `stop` becomes true.
pub fn run_daemon(config: DaemonConfig, stop: Arc<AtomicBool>) -> io::Result<()> {
    let tcp_listener = TcpListener::bind(&config.listen_addr)?;
    let http_listener = match &config.http_addr {
        Some(addr) => Some(TcpListener::bind(addr)?),
        None => None,
    };
    run_daemon_with_listeners(config, tcp_listener, http_listener, stop)
}

/// Same as `run_daemon`, accepting pre-bound listeners (for ephemeral port testing).
pub fn run_daemon_with_listeners(
    config: DaemonConfig,
    tcp_listener: TcpListener,
    http_listener: Option<TcpListener>,
    stop: Arc<AtomicBool>,
) -> io::Result<()> {
    let source = if config.replay_bytes.is_some() {
        "replay".to_owned()
    } else {
        "live".to_owned()
    };
    let listen_desc = tcp_listener
        .local_addr()
        .map_or_else(|_| config.listen_addr.clone(), |a| a.to_string());
    let http_desc = http_listener
        .as_ref()
        .and_then(|l| l.local_addr().ok())
        .map_or_else(|| "off".to_owned(), |a| a.to_string());
    log::info(
        "boot",
        &format!(
            "moused v{PROTOCOL_VERSION} starting source={source} tcp={listen_desc} http={http_desc} lidar={} uart={} status_every={}s log={}",
            config.lidar_dev,
            config.uart_dev.as_deref().unwrap_or("none"),
            config.status_interval_secs,
            log::max_level().as_str()
        ),
    );
    let hub = Arc::new(Mutex::new(HubState::new(source, config.power_log)));
    let camera_lock = Arc::new(Mutex::new(()));

    // 1. Sensor reader thread (continuous even when 0 TCP clients are attached).
    let hub_sensor = Arc::clone(&hub);
    let stop_sensor = Arc::clone(&stop);
    let lidar_dev = config.lidar_dev;
    let uart_dev = config.uart_dev;
    let replay_bytes = config.replay_bytes;
    let sensor_handle = thread::spawn(move || {
        if let Some(bytes) = replay_bytes {
            run_replay_feed(&hub_sensor, &bytes, &stop_sensor);
        } else {
            #[cfg(unix)]
            run_live_serial_feed(&hub_sensor, &lidar_dev, uart_dev.as_deref(), &stop_sensor);
            #[cfg(not(unix))]
            {
                let _ = (lidar_dev, uart_dev);
            }
        }
    });

    // 2. Optional periodic ship's-log status heartbeat thread (default every 15 minutes).
    let status_handle = (config.status_interval_secs > 0).then(|| {
        let hub_status = Arc::clone(&hub);
        let stop_status = Arc::clone(&stop);
        let interval = Duration::from_secs(config.status_interval_secs);
        thread::spawn(move || {
            let mut last_emit = Instant::now();
            while !stop_status.load(Ordering::Relaxed) {
                thread::sleep(Duration::from_millis(250));
                if last_emit.elapsed() >= interval {
                    last_emit = Instant::now();
                    if let Ok(mut guard) = hub_status.lock() {
                        let summary = guard.format_status_line();
                        log::info("status", &summary);
                    }
                }
            }
        })
    });

    // 3. Optional HTTP status/metrics/snapshot server thread.
    let http_handle = http_listener.map(|listener| {
        let hub_http = Arc::clone(&hub);
        let stop_http = Arc::clone(&stop);
        let cam_dev = config.camera_dev.clone();
        let cam_lock = Arc::clone(&camera_lock);
        thread::spawn(move || {
            let _ = serve_http(listener, hub_http, cam_dev, cam_lock, stop_http);
        })
    });

    // 4. Multi-client NDJSON TCP accept loop on the current thread.
    tcp_listener.set_nonblocking(true)?;
    while !stop.load(Ordering::Relaxed) {
        match tcp_listener.accept() {
            Ok((stream, _peer)) => {
                let _ = stream.set_nodelay(true);
                let _ = stream.set_write_timeout(Some(CLIENT_WRITE_TIMEOUT));
                let hub_c = Arc::clone(&hub);
                let stop_c = Arc::clone(&stop);
                thread::spawn(move || handle_stream_client(stream, hub_c, stop_c));
            }
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                thread::sleep(Duration::from_millis(20));
            }
            Err(e) => return Err(e),
        }
    }

    let _ = sensor_handle.join();
    if let Some(h) = status_handle {
        let _ = h.join();
    }
    if let Some(h) = http_handle {
        let _ = h.join();
    }
    if let Ok(mut guard) = hub.lock() {
        let summary = guard.format_status_line();
        log::info("boot", &format!("moused stopping ({summary})"));
    }
    Ok(())
}

fn handle_stream_client(mut stream: TcpStream, hub: Arc<Mutex<HubState>>, stop: Arc<AtomicBool>) {
    let peer_desc = stream
        .peer_addr()
        .map_or_else(|_| "unknown".to_owned(), |a| a.to_string());
    let (id, rx, init_events) = match hub.lock() {
        Ok(mut guard) => guard.add_client(),
        Err(_) => return,
    };
    log::debug(
        "stream",
        &format!("client #{id} connected from {peer_desc}"),
    );
    for ev in init_events {
        let Ok(mut line) = serde_json::to_string(&ev) else {
            continue;
        };
        line.push('\n');
        if stream.write_all(line.as_bytes()).is_err() {
            if let Ok(mut guard) = hub.lock() {
                guard.remove_client(id);
            }
            log::debug("stream", &format!("client #{id} write failed during init"));
            return;
        }
    }
    let _ = stream.flush();

    while !stop.load(Ordering::Relaxed) {
        match rx.recv_timeout(Duration::from_millis(100)) {
            Ok(line) => {
                if stream.write_all(line.as_bytes()).is_err() {
                    break;
                }
            }
            Err(mpsc::RecvTimeoutError::Timeout) => {}
            Err(mpsc::RecvTimeoutError::Disconnected) => break,
        }
    }
    if let Ok(mut guard) = hub.lock() {
        guard.remove_client(id);
    }
    log::debug("stream", &format!("client #{id} disconnected"));
}

fn run_replay_feed(hub: &Arc<Mutex<HubState>>, raw_bytes: &[u8], stop: &AtomicBool) {
    let mut framer = RevolutionFramer::default();
    let mut doubled = Vec::with_capacity(raw_bytes.len() * 2);
    doubled.extend_from_slice(raw_bytes);
    doubled.extend_from_slice(raw_bytes);
    let valid_revs: Vec<Vec<u8>> = framer
        .push_bytes(&doubled)
        .into_iter()
        .filter(|r| {
            !comparison::revolutions(&ld19::decode(r)).is_empty()
                || !ld19::decode(r).frames.is_empty()
        })
        .collect();
    if valid_revs.is_empty() {
        return;
    }

    let start = Instant::now();
    for (idx, rev) in valid_revs.iter().cycle().enumerate() {
        if stop.load(Ordering::Relaxed) {
            break;
        }
        let seq = idx as u64 + 1;
        let mono_ms = start.elapsed().as_millis() as u64;
        if let Ok(mut guard) = hub.lock() {
            guard.observe_event(StreamEvent::Scan {
                seq,
                mono_ms,
                crc_errors: 0,
                raw_hex: hex_encode(rev),
            });
            guard.observe_event(StreamEvent::Telemetry {
                mono_ms,
                v_volts: 11.40,
                pan_deg: Some(0.0),
                tilt_deg: Some(0.0),
                odl_cm: 0.0,
                odr_cm: 0.0,
                l_mps: 0.0,
                r_mps: 0.0,
                gz_raw: 0,
                raw_esp32: None,
            });
        }
        for _ in 0..10 {
            if stop.load(Ordering::Relaxed) {
                return;
            }
            thread::sleep(Duration::from_millis(10));
        }
    }
}

#[cfg(unix)]
fn run_live_serial_feed(
    hub: &Arc<Mutex<HubState>>,
    lidar_dev: &str,
    uart_dev: Option<&str>,
    stop: &AtomicBool,
) {
    let start = Instant::now();
    let mut lidar: Option<ReadOnlySerial> = None;
    let mut uart: Option<ReadOnlySerial> = None;
    let mut last_lidar_retry = Instant::now() - Duration::from_secs(10);
    let mut last_uart_retry = Instant::now() - Duration::from_secs(10);
    let mut framer = RevolutionFramer::default();
    let mut uart_buf = Vec::with_capacity(1024);
    let mut uart_synced = false;
    let mut scratch = [0u8; 4096];
    let mut seq = 0u64;

    while !stop.load(Ordering::Relaxed) {
        // Lazily open / auto-reconnect serial ports strictly O_RDONLY.
        if lidar.is_none() && last_lidar_retry.elapsed() >= Duration::from_secs(2) {
            last_lidar_retry = Instant::now();
            if let Ok(dev) = ReadOnlySerial::open(lidar_dev, libc::B230400) {
                log::info(
                    "serial",
                    &format!("opened lidar {lidar_dev} @ 230400 (O_RDONLY)"),
                );
                lidar = Some(dev);
                framer = RevolutionFramer::default();
            }
        }
        if uart.is_none()
            && let Some(path) = uart_dev
            && last_uart_retry.elapsed() >= Duration::from_secs(2)
        {
            last_uart_retry = Instant::now();
            if let Ok(dev) = ReadOnlySerial::open(path, libc::B115200) {
                log::info("serial", &format!("opened uart {path} @ 115200 (O_RDONLY)"));
                uart = Some(dev);
                uart_buf.clear();
                uart_synced = false;
            }
        }

        let mut pfds = [
            libc::pollfd {
                fd: lidar.as_ref().map_or(-1, |d| d.fd),
                events: libc::POLLIN,
                revents: 0,
            },
            libc::pollfd {
                fd: uart.as_ref().map_or(-1, |d| d.fd),
                events: libc::POLLIN,
                revents: 0,
            },
        ];
        if pfds[0].fd < 0 && pfds[1].fd < 0 {
            thread::sleep(Duration::from_millis(100));
            continue;
        }
        // SAFETY: polling valid open FDs (or -1) with bounded 50 ms timeout.
        let rc = unsafe { libc::poll(pfds.as_mut_ptr(), pfds.len() as libc::nfds_t, 50) };
        if rc <= 0 {
            continue;
        }

        let mono_ms = start.elapsed().as_millis() as u64;

        if pfds[0].revents != 0 {
            let mut drop_lidar =
                (pfds[0].revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL)) != 0;
            if let Some(dev) = &lidar
                && (pfds[0].revents & libc::POLLIN) != 0
            {
                match dev.read_chunk(&mut scratch) {
                    Ok(n) if n > 0 => {
                        for rev in framer.push_bytes(&scratch[..n]) {
                            seq += 1;
                            let ev = StreamEvent::Scan {
                                seq,
                                mono_ms,
                                crc_errors: framer.crc_errors,
                                raw_hex: hex_encode(&rev),
                            };
                            if let Ok(mut guard) = hub.lock() {
                                guard.observe_event(ev);
                            }
                        }
                    }
                    Ok(_) => {}
                    Err(_) => drop_lidar = true,
                }
            }
            if drop_lidar {
                log::warn(
                    "serial",
                    &format!("lidar {lidar_dev} disconnected, will retry"),
                );
                lidar = None;
            }
        }

        if pfds[1].revents != 0 {
            let mut drop_uart =
                (pfds[1].revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL)) != 0;
            if let Some(dev) = &uart
                && (pfds[1].revents & libc::POLLIN) != 0
            {
                match dev.read_chunk(&mut scratch) {
                    Ok(n) if n > 0 => {
                        uart_buf.extend_from_slice(&scratch[..n]);
                        while let Some(pos) = uart_buf.iter().position(|&b| b == b'\n') {
                            let line_bytes: Vec<u8> = uart_buf.drain(..=pos).collect();
                            if !uart_synced {
                                uart_synced = true;
                                continue;
                            }
                            if let Ok(line) = std::str::from_utf8(&line_bytes)
                                && let Some(ev) = parse_esp32_telemetry(line, mono_ms)
                                && let Ok(mut guard) = hub.lock()
                            {
                                guard.observe_event(ev);
                            }
                        }
                        if uart_buf.len() > 4096 {
                            uart_buf.clear();
                            uart_synced = false;
                        }
                    }
                    Ok(_) => {}
                    Err(_) => drop_uart = true,
                }
            }
            if drop_uart {
                log::warn(
                    "serial",
                    &format!(
                        "uart {} disconnected, will retry",
                        uart_dev.unwrap_or("unknown")
                    ),
                );
                uart = None;
            }
        }
    }
}

fn serve_http(
    listener: TcpListener,
    hub: Arc<Mutex<HubState>>,
    camera_dev: Option<String>,
    camera_lock: Arc<Mutex<()>>,
    stop: Arc<AtomicBool>,
) -> io::Result<()> {
    listener.set_nonblocking(true)?;
    while !stop.load(Ordering::Relaxed) {
        match listener.accept() {
            Ok((stream, _peer)) => {
                let hub_h = Arc::clone(&hub);
                let cam_h = camera_dev.clone();
                let lock_h = Arc::clone(&camera_lock);
                thread::spawn(move || handle_http_conn(stream, &hub_h, cam_h.as_deref(), &lock_h));
            }
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                thread::sleep(Duration::from_millis(20));
            }
            Err(e) => return Err(e),
        }
    }
    Ok(())
}

fn handle_http_conn(
    mut stream: TcpStream,
    hub: &Arc<Mutex<HubState>>,
    camera_dev: Option<&str>,
    camera_lock: &Arc<Mutex<()>>,
) {
    let _ = stream.set_read_timeout(Some(Duration::from_secs(2)));
    let _ = stream.set_write_timeout(Some(Duration::from_secs(4)));
    let mut req_buf = [0u8; 2048];
    let Ok(n) = stream.read(&mut req_buf) else {
        return;
    };
    if n == 0 {
        return;
    }
    let req_line = String::from_utf8_lossy(&req_buf[..n]);
    let mut parts = req_line.lines().next().unwrap_or("").split_whitespace();
    let method = parts.next().unwrap_or("");
    let raw_path = parts.next().unwrap_or("/");
    let path = raw_path.split('?').next().unwrap_or(raw_path);

    if method != "GET" && method != "HEAD" {
        let _ = write_http(
            &mut stream,
            "405 Method Not Allowed",
            "application/json",
            br#"{"error":"method not allowed"}"#,
            false,
        );
        return;
    }
    let head_only = method == "HEAD";

    match path {
        "/health" => {
            let body = hub
                .lock()
                .map(|g| serde_json::to_vec(&g.health_json()).unwrap_or_default())
                .unwrap_or_else(|_| b"{}".to_vec());
            let _ = write_http(&mut stream, "200 OK", "application/json", &body, head_only);
        }
        "/status" | "/" => {
            let body = hub
                .lock()
                .map(|mut g| serde_json::to_vec_pretty(&g.status_json()).unwrap_or_default())
                .unwrap_or_else(|_| b"{}".to_vec());
            let _ = write_http(&mut stream, "200 OK", "application/json", &body, head_only);
        }
        "/events" => {
            let body = hub
                .lock()
                .map(|g| serde_json::to_vec_pretty(&g.power.events()).unwrap_or_default())
                .unwrap_or_else(|_| b"[]".to_vec());
            let _ = write_http(&mut stream, "200 OK", "application/json", &body, head_only);
        }
        "/metrics" => {
            let body = hub
                .lock()
                .map(|mut g| g.metrics_text().into_bytes())
                .unwrap_or_default();
            let _ = write_http(
                &mut stream,
                "200 OK",
                "text/plain; version=0.0.4; charset=utf-8",
                &body,
                head_only,
            );
        }
        "/snapshot.jpg" => match capture_jpeg_snapshot(camera_dev, camera_lock) {
            Ok(jpeg) => {
                let _ = write_http(&mut stream, "200 OK", "image/jpeg", &jpeg, head_only);
            }
            Err(err) => {
                let body = json!({"error": err}).to_string().into_bytes();
                let _ = write_http(
                    &mut stream,
                    "503 Service Unavailable",
                    "application/json",
                    &body,
                    head_only,
                );
            }
        },
        _ => {
            let _ = write_http(
                &mut stream,
                "404 Not Found",
                "application/json",
                br#"{"error":"not found"}"#,
                head_only,
            );
        }
    }
}

fn write_http(
    stream: &mut TcpStream,
    status: &str,
    content_type: &str,
    body: &[u8],
    head_only: bool,
) -> io::Result<()> {
    let header = format!(
        "HTTP/1.1 {status}\r\nContent-Type: {content_type}\r\nContent-Length: {}\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n",
        body.len()
    );
    stream.write_all(header.as_bytes())?;
    if !head_only {
        stream.write_all(body)?;
    }
    stream.flush()
}

/// Capture one 640x480 hardware-MJPEG frame on demand from a V4L2 camera device.
fn capture_jpeg_snapshot(
    camera_dev: Option<&str>,
    camera_lock: &Arc<Mutex<()>>,
) -> Result<Vec<u8>, String> {
    let dev = camera_dev.ok_or_else(|| "camera disabled (--camera none)".to_owned())?;
    if !std::path::Path::new(dev).exists() {
        return Err(format!("camera device not found: {dev}"));
    }
    let _guard = camera_lock
        .lock()
        .map_err(|_| "camera lock poisoned".to_owned())?;

    // Fast path: ffmpeg single-frame MJPEG stream copy (zero software re-encoding, ~120 ms).
    let output = Command::new("ffmpeg")
        .args([
            "-hide_banner",
            "-loglevel",
            "error",
            "-f",
            "v4l2",
            "-input_format",
            "mjpeg",
            "-video_size",
            "640x480",
            "-i",
            dev,
            "-frames:v",
            "1",
            "-f",
            "image2pipe",
            "-vcodec",
            "copy",
            "-",
        ])
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .output()
        .map_err(|e| format!("failed to run ffmpeg: {e}"))?;

    if !output.status.success() {
        let err = String::from_utf8_lossy(&output.stderr).trim().to_owned();
        return Err(if err.is_empty() {
            format!("ffmpeg exited with {}", output.status)
        } else {
            err
        });
    }
    if output.stdout.len() < 2 || output.stdout[0] != 0xff || output.stdout[1] != 0xd8 {
        return Err("camera capture did not produce a valid JPEG frame".into());
    }
    Ok(output.stdout)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::BufRead;

    fn crc8(bytes: &[u8]) -> u8 {
        let mut crc = 0u8;
        for &byte in bytes {
            crc ^= byte;
            for _ in 0..8 {
                crc = if crc & 0x80 != 0 {
                    (crc << 1) ^ 0x4d
                } else {
                    crc << 1
                };
            }
        }
        crc
    }

    fn synthetic_ld19() -> Vec<u8> {
        let mut out = Vec::new();
        for turn in 0..2 {
            for step in 0..36 {
                let start_deg = (step * 10) as f64;
                let end_deg = start_deg + 9.1667;
                let mut pkt = [0u8; 47];
                pkt[0] = 0x54;
                pkt[1] = 0x2c;
                pkt[2..4].copy_from_slice(&3600u16.to_le_bytes());
                pkt[4..6].copy_from_slice(&((start_deg * 100.0).round() as u16).to_le_bytes());
                for i in 0..12 {
                    let pos = 6 + i * 3;
                    pkt[pos..pos + 2].copy_from_slice(&1100u16.to_le_bytes());
                    pkt[pos + 2] = 200;
                }
                pkt[42..44].copy_from_slice(&((end_deg * 100.0).round() as u16).to_le_bytes());
                pkt[44..46].copy_from_slice(&((turn * 100 + step) as u16).to_le_bytes());
                pkt[46] = crc8(&pkt[..46]);
                out.extend_from_slice(&pkt);
            }
        }
        out
    }

    fn http_get(addr: std::net::SocketAddr, path: &str) -> String {
        let mut s = TcpStream::connect(addr).unwrap();
        let _ = s.set_read_timeout(Some(Duration::from_secs(2)));
        write!(s, "GET {path} HTTP/1.1\r\nHost: localhost\r\n\r\n").unwrap();
        let mut resp = String::new();
        s.read_to_string(&mut resp).unwrap();
        resp
    }

    #[test]
    fn persistent_daemon_fans_out_to_multiple_clients_and_serves_http_status_and_metrics() {
        let tcp_l = TcpListener::bind("127.0.0.1:0").unwrap();
        let tcp_addr = tcp_l.local_addr().unwrap();
        let http_l = TcpListener::bind("127.0.0.1:0").unwrap();
        let http_addr = http_l.local_addr().unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);

        let cfg = DaemonConfig {
            listen_addr: tcp_addr.to_string(),
            http_addr: Some(http_addr.to_string()),
            lidar_dev: String::new(),
            uart_dev: None,
            camera_dev: None,
            power_log: None,
            replay_bytes: Some(synthetic_ld19()),
            status_interval_secs: 0,
        };
        let handle = thread::spawn(move || {
            run_daemon_with_listeners(cfg, tcp_l, Some(http_l), stop_bg).unwrap();
        });

        // Connect two concurrent TCP stream clients and verify both receive Hello + Scan + Telemetry.
        let mut c1 = io::BufReader::new(TcpStream::connect(tcp_addr).unwrap());
        let mut c2 = io::BufReader::new(TcpStream::connect(tcp_addr).unwrap());
        for client in [&mut c1, &mut c2] {
            let mut saw_hello = false;
            let mut saw_scan = false;
            let mut saw_power = false;
            for _ in 0..8 {
                let mut line = String::new();
                client.read_line(&mut line).unwrap();
                let ev: StreamEvent = serde_json::from_str(line.trim()).unwrap();
                match ev {
                    StreamEvent::Hello { .. } => saw_hello = true,
                    StreamEvent::Scan { .. } => saw_scan = true,
                    StreamEvent::Power { .. } => saw_power = true,
                    _ => {}
                }
                if saw_hello && saw_scan && saw_power {
                    break;
                }
            }
            assert!(saw_hello && saw_scan && saw_power);
        }

        // Verify HTTP /health, /status, /events, /metrics, and /snapshot.jpg (503 when camera=None).
        let health = http_get(http_addr, "/health");
        assert!(health.starts_with("HTTP/1.1 200 OK"), "{health}");
        assert!(health.contains("\"ok\":true"), "{health}");

        let status = http_get(http_addr, "/status");
        assert!(status.contains("\"scans_total\""), "{status}");
        assert!(status.contains("\"power\""), "{status}");

        let events = http_get(http_addr, "/events");
        assert!(events.contains("\"boot\""), "{events}");

        let metrics = http_get(http_addr, "/metrics");
        assert!(metrics.contains("mouse_battery_volts 11.400"), "{metrics}");
        assert!(metrics.contains("mouse_connected_clients 2"), "{metrics}");
        assert!(
            metrics.contains("mouse_power_events_total{kind=\"boot\"} 1"),
            "{metrics}"
        );
        assert!(
            metrics.contains("mouse_odometer_cm{wheel=\"left\"} 0.0"),
            "{metrics}"
        );
        assert!(metrics.contains("mouse_host_cpu_usage_ratio "), "{metrics}");
        assert!(
            metrics.contains("mouse_host_memory_used_bytes "),
            "{metrics}"
        );

        let snap = http_get(http_addr, "/snapshot.jpg");
        assert!(snap.starts_with("HTTP/1.1 503"), "{snap}");

        stop.store(true, Ordering::Relaxed);
        drop(c1);
        drop(c2);
        handle.join().unwrap();
    }
}
