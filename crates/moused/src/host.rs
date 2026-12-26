//! Lightweight Linux host CPU, memory, load, thermal, network, and Wi-Fi metrics reader for `moused`.
//!
//! Uses only `/proc` and `/sys` via `std::fs` so the battery-powered rover exposes
//! host resource metrics directly on its existing `/metrics` endpoint without extra daemons.

use std::collections::BTreeMap;
use std::fs;
use std::net::{IpAddr, UdpSocket};
use std::process::Command;
use std::time::{Duration, Instant};

use serde::Serialize;

const MIN_CPU_DELTA_INTERVAL: Duration = Duration::from_millis(500);
/// Rate-limit `vcgencmd pmic_read_adc` subprocess calls on Pi 5 so fast scrapes stay cheap.
const PMIC_SAMPLE_INTERVAL: Duration = Duration::from_secs(15);

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct RawCpuJiffies {
    user: u64,
    nice: u64,
    system: u64,
    idle: u64,
    iowait: u64,
    irq: u64,
    softirq: u64,
    steal: u64,
}

impl RawCpuJiffies {
    fn total(self) -> u64 {
        self.user
            .saturating_add(self.nice)
            .saturating_add(self.system)
            .saturating_add(self.idle)
            .saturating_add(self.iowait)
            .saturating_add(self.irq)
            .saturating_add(self.softirq)
            .saturating_add(self.steal)
    }

    fn idle_total(self) -> u64 {
        self.idle.saturating_add(self.iowait)
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct NetIfaceStats {
    pub iface: String,
    pub rx_bytes: u64,
    pub rx_packets: u64,
    pub rx_errors: u64,
    pub tx_bytes: u64,
    pub tx_packets: u64,
    pub tx_errors: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub carrier: Option<bool>,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct WifiIfaceStats {
    pub iface: String,
    pub link_quality: f64,
    pub signal_dbm: f64,
    pub retries: u64,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct DiskStats {
    pub mount: String,
    pub total_bytes: u64,
    pub available_bytes: u64,
    pub used_bytes: u64,
    pub used_ratio: f64,
}

/// Decoded Raspberry Pi firmware `get_throttled` bitmask (under-voltage & thermal flags).
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct PiThrottleFlags {
    pub raw: u32,
    pub raw_hex: String,
    pub under_voltage_now: bool,
    pub freq_capped_now: bool,
    pub throttled_now: bool,
    pub soft_temp_limit_now: bool,
    pub under_voltage_occurred: bool,
    pub freq_capped_occurred: bool,
    pub throttled_occurred: bool,
    pub soft_temp_limit_occurred: bool,
}

impl PiThrottleFlags {
    pub fn from_raw(raw: u32) -> Self {
        Self {
            raw,
            raw_hex: format!("0x{raw:x}"),
            under_voltage_now: (raw & 0x00001) != 0,
            freq_capped_now: (raw & 0x00002) != 0,
            throttled_now: (raw & 0x00004) != 0,
            soft_temp_limit_now: (raw & 0x00008) != 0,
            under_voltage_occurred: (raw & 0x10000) != 0,
            freq_capped_occurred: (raw & 0x20000) != 0,
            throttled_occurred: (raw & 0x40000) != 0,
            soft_temp_limit_occurred: (raw & 0x80000) != 0,
        }
    }
}

pub fn parse_throttled_hex(raw: &str) -> Option<PiThrottleFlags> {
    let trimmed = raw.trim();
    let hex_part = trimmed
        .strip_prefix("throttled=")
        .unwrap_or(trimmed)
        .trim_start_matches("0x")
        .trim_start_matches("0X");
    if hex_part.is_empty() {
        return None;
    }
    u32::from_str_radix(hex_part, 16)
        .ok()
        .map(PiThrottleFlags::from_raw)
}

/// Cooling fan telemetry parsed from Linux `/sys/class/hwmon` (e.g., Pi 5 `pwmfan`).
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct FanStats {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rpm: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pwm: Option<u8>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pwm_ratio: Option<f64>,
}

/// Summary of Raspberry Pi 5 DA9091 PMIC ADC output rails (`vcgencmd pmic_read_adc`).
/// Covers Pi SoC/RAM/Wi-Fi regulated rails only; excludes 5V USB peripherals and cooling fan.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct PmicPowerStats {
    pub total_watts: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vdd_core_watts: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wifi_watts: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ext5v_volts: Option<f64>,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct HostSnapshot {
    pub cpu_cores: u32,
    pub cpu_usage_ratio: f64,
    pub cpu_user_seconds: f64,
    pub cpu_system_seconds: f64,
    pub cpu_idle_seconds: f64,
    pub cpu_iowait_seconds: f64,
    pub cpu_other_seconds: f64,
    pub load1: f64,
    pub load5: f64,
    pub load15: f64,
    pub mem_total_bytes: u64,
    pub mem_available_bytes: u64,
    pub mem_used_bytes: u64,
    pub mem_used_ratio: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cpu_temp_c: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cpu_freq_mhz: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cpu_governor: Option<String>,
    /// Fraction of time spent at the highest CPU frequency step (`0.0..=1.0`, window delta).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cpu_max_freq_ratio: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fan: Option<FanStats>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pmic_power: Option<PmicPowerStats>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub net: Vec<NetIfaceStats>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub wifi: Vec<WifiIfaceStats>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ipv4: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub disk: Option<DiskStats>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub throttled: Option<PiThrottleFlags>,
}

pub struct HostMetricsTracker {
    clk_tck: f64,
    prev_cpu: Option<(Instant, RawCpuJiffies)>,
    last_cpu_usage_ratio: f64,
    prev_cpufreq: Option<(Instant, u64, u64)>,
    last_cpu_max_freq_ratio: Option<f64>,
    pmic_probe_disabled: bool,
    last_pmic_sample: Option<(Instant, Option<PmicPowerStats>)>,
}

impl Default for HostMetricsTracker {
    fn default() -> Self {
        Self::new()
    }
}

impl HostMetricsTracker {
    pub fn new() -> Self {
        let mut tracker = Self {
            clk_tck: clock_ticks_per_second(),
            prev_cpu: None,
            last_cpu_usage_ratio: 0.0,
            prev_cpufreq: None,
            last_cpu_max_freq_ratio: None,
            pmic_probe_disabled: false,
            last_pmic_sample: None,
        };
        // Seed baseline CPU counters at startup so the first /metrics scrape already has a valid delta.
        if let Ok(stat) = fs::read_to_string("/proc/stat")
            && let Some((jiffies, _)) = parse_proc_stat(&stat)
        {
            tracker.prev_cpu = Some((Instant::now(), jiffies));
        }
        if let Some(tis) = read_cpufreq_time_in_state_text()
            && let Some((max_ticks, total_ticks)) = parse_cpufreq_time_in_state(&tis)
            && total_ticks > 0
        {
            tracker.last_cpu_max_freq_ratio =
                Some((max_ticks as f64 / total_ticks as f64).clamp(0.0, 1.0));
            tracker.prev_cpufreq = Some((Instant::now(), max_ticks, total_ticks));
        }
        tracker
    }

    pub fn sample(&mut self) -> Option<HostSnapshot> {
        self.sample_inner(true)
    }

    /// Lightweight `/proc` + `/sys` host sample that reuses any cached PMIC reading and never
    /// spawns `vcgencmd` (safe to call from latency-sensitive paths).
    pub fn sample_fast(&mut self) -> Option<HostSnapshot> {
        self.sample_inner(false)
    }

    fn sample_inner(&mut self, allow_pmic_probe: bool) -> Option<HostSnapshot> {
        let now = Instant::now();
        let stat_text = fs::read_to_string("/proc/stat").ok()?;
        let mem_text = fs::read_to_string("/proc/meminfo").ok()?;
        let load_text = fs::read_to_string("/proc/loadavg").ok()?;
        let temp_text = fs::read_to_string("/sys/class/thermal/thermal_zone0/temp").ok();
        let net_text = fs::read_to_string("/proc/net/dev").ok();
        let wifi_text = fs::read_to_string("/proc/net/wireless").ok();
        let mut snap = self.sample_from_texts(
            now,
            &stat_text,
            &mem_text,
            &load_text,
            temp_text.as_deref(),
            net_text.as_deref(),
            wifi_text.as_deref(),
        )?;
        for iface in &mut snap.net {
            let carrier_path = format!("/sys/class/net/{}/carrier", iface.iface);
            if let Ok(raw) = fs::read_to_string(&carrier_path) {
                iface.carrier = match raw.trim() {
                    "1" => Some(true),
                    "0" => Some(false),
                    _ => None,
                };
            }
        }
        snap.cpu_freq_mhz = read_cpu_freq_mhz();
        snap.cpu_governor = read_cpu_governor();
        if let Some(tis) = read_cpufreq_time_in_state_text() {
            snap.cpu_max_freq_ratio = self.update_cpufreq_max_ratio(now, &tis);
        }
        snap.fan = read_hwmon_fan_stats();
        snap.pmic_power = if allow_pmic_probe {
            self.sample_pmic_cached(now)
        } else {
            self.last_pmic_sample
                .as_ref()
                .and_then(|(_, cached)| cached.clone())
        };
        snap.ipv4 = detect_primary_ipv4();
        snap.disk = sample_disk_stats("/");
        snap.throttled = read_pi_throttled_flags();
        Some(snap)
    }

    fn update_cpufreq_max_ratio(&mut self, now: Instant, text: &str) -> Option<f64> {
        let (max_ticks, total_ticks) = parse_cpufreq_time_in_state(text)?;
        if total_ticks == 0 {
            return self.last_cpu_max_freq_ratio;
        }
        match self.prev_cpufreq {
            Some((prev_t, prev_max, prev_tot))
                if now.saturating_duration_since(prev_t) >= MIN_CPU_DELTA_INTERVAL =>
            {
                let d_tot = total_ticks.saturating_sub(prev_tot);
                let d_max = max_ticks.saturating_sub(prev_max);
                if d_tot > 0 {
                    self.last_cpu_max_freq_ratio =
                        Some((d_max as f64 / d_tot as f64).clamp(0.0, 1.0));
                }
                self.prev_cpufreq = Some((now, max_ticks, total_ticks));
            }
            None => {
                self.last_cpu_max_freq_ratio =
                    Some((max_ticks as f64 / total_ticks as f64).clamp(0.0, 1.0));
                self.prev_cpufreq = Some((now, max_ticks, total_ticks));
            }
            Some(_) => {}
        }
        self.last_cpu_max_freq_ratio
    }

    fn sample_pmic_cached(&mut self, now: Instant) -> Option<PmicPowerStats> {
        if self.pmic_probe_disabled {
            return None;
        }
        if let Some((prev_t, ref cached)) = self.last_pmic_sample
            && now.saturating_duration_since(prev_t) < PMIC_SAMPLE_INTERVAL
        {
            return cached.clone();
        }
        let sampled = match Command::new("vcgencmd").arg("pmic_read_adc").output() {
            Ok(out) if out.status.success() => {
                let text = String::from_utf8_lossy(&out.stdout);
                let parsed = parse_pmic_read_adc(&text);
                if parsed.is_none() {
                    self.pmic_probe_disabled = true;
                }
                parsed
            }
            Ok(_) | Err(_) => {
                self.pmic_probe_disabled = true;
                None
            }
        };
        self.last_pmic_sample = Some((now, sampled.clone()));
        sampled
    }

    #[allow(clippy::too_many_arguments)]
    fn sample_from_texts(
        &mut self,
        now: Instant,
        stat_text: &str,
        mem_text: &str,
        load_text: &str,
        temp_text: Option<&str>,
        net_text: Option<&str>,
        wifi_text: Option<&str>,
    ) -> Option<HostSnapshot> {
        let (cpu, cpu_cores) = parse_proc_stat(stat_text)?;
        let (mem_total_bytes, mem_available_bytes) = parse_proc_meminfo(mem_text)?;
        let (load1, load5, load15) = parse_proc_loadavg(load_text)?;
        let cpu_temp_c = temp_text.and_then(parse_thermal_temp_c);
        let net = net_text.map(parse_proc_net_dev).unwrap_or_default();
        let wifi = wifi_text.map(parse_proc_net_wireless).unwrap_or_default();

        match self.prev_cpu {
            Some((prev_t, prev_j))
                if now.saturating_duration_since(prev_t) >= MIN_CPU_DELTA_INTERVAL =>
            {
                let dt = cpu.total().saturating_sub(prev_j.total());
                let di = cpu.idle_total().saturating_sub(prev_j.idle_total());
                if dt > 0 {
                    let busy = dt.saturating_sub(di);
                    self.last_cpu_usage_ratio = (busy as f64 / dt as f64).clamp(0.0, 1.0);
                }
                self.prev_cpu = Some((now, cpu));
            }
            None => {
                self.prev_cpu = Some((now, cpu));
            }
            Some(_) => {}
        }

        let mem_used_bytes = mem_total_bytes.saturating_sub(mem_available_bytes);
        let mem_used_ratio = if mem_total_bytes > 0 {
            (mem_used_bytes as f64 / mem_total_bytes as f64).clamp(0.0, 1.0)
        } else {
            0.0
        };

        let inv_hz = 1.0 / self.clk_tck.max(1.0);
        Some(HostSnapshot {
            cpu_cores,
            cpu_usage_ratio: self.last_cpu_usage_ratio,
            cpu_user_seconds: cpu.user.saturating_add(cpu.nice) as f64 * inv_hz,
            cpu_system_seconds: cpu.system as f64 * inv_hz,
            cpu_idle_seconds: cpu.idle as f64 * inv_hz,
            cpu_iowait_seconds: cpu.iowait as f64 * inv_hz,
            cpu_other_seconds: cpu
                .irq
                .saturating_add(cpu.softirq)
                .saturating_add(cpu.steal) as f64
                * inv_hz,
            load1,
            load5,
            load15,
            mem_total_bytes,
            mem_available_bytes,
            mem_used_bytes,
            mem_used_ratio,
            cpu_temp_c,
            cpu_freq_mhz: None,
            cpu_governor: None,
            cpu_max_freq_ratio: None,
            fan: None,
            pmic_power: None,
            net,
            wifi,
            ipv4: None,
            disk: None,
            throttled: None,
        })
    }
}

pub fn parse_khz_to_mhz(text: &str) -> Option<f64> {
    let khz: f64 = text.trim().parse().ok()?;
    if !khz.is_finite() || khz <= 0.0 {
        return None;
    }
    Some((khz / 1000.0 * 10.0).round() / 10.0)
}

/// Parse `/sys/devices/system/cpu/cpufreq/policy0/stats/time_in_state` into
/// `(ticks_at_max_freq, total_ticks)`.
pub fn parse_cpufreq_time_in_state(text: &str) -> Option<(u64, u64)> {
    let mut max_freq = 0u64;
    let mut max_freq_ticks = 0u64;
    let mut total_ticks = 0u64;
    let mut seen = false;
    for line in text.lines() {
        let mut parts = line.split_whitespace();
        let (Some(f_str), Some(t_str)) = (parts.next(), parts.next()) else {
            continue;
        };
        let (Ok(freq), Ok(ticks)) = (f_str.parse::<u64>(), t_str.parse::<u64>()) else {
            continue;
        };
        seen = true;
        total_ticks = total_ticks.saturating_add(ticks);
        if freq >= max_freq {
            max_freq = freq;
            max_freq_ticks = ticks;
        }
    }
    seen.then_some((max_freq_ticks, total_ticks))
}

pub fn parse_fan_stats(rpm_text: Option<&str>, pwm_text: Option<&str>) -> Option<FanStats> {
    let rpm = rpm_text.and_then(|s| s.trim().parse::<u32>().ok());
    let pwm = pwm_text.and_then(|s| s.trim().parse::<u8>().ok());
    if rpm.is_none() && pwm.is_none() {
        return None;
    }
    let pwm_ratio = pwm.map(|p| ((p as f64 / 255.0) * 1000.0).round() / 1000.0);
    Some(FanStats {
        rpm,
        pwm,
        pwm_ratio,
    })
}

/// Parse `vcgencmd pmic_read_adc` text output into total regulated rail power and key rails.
pub fn parse_pmic_read_adc(text: &str) -> Option<PmicPowerStats> {
    let mut amps: BTreeMap<String, f64> = BTreeMap::new();
    let mut volts: BTreeMap<String, f64> = BTreeMap::new();
    for line in text.lines() {
        let mut parts = line.split_whitespace();
        let (Some(label), Some(reading)) = (parts.next(), parts.next()) else {
            continue;
        };
        let Some((_, rhs)) = reading.split_once('=') else {
            continue;
        };
        if let Some(rail) = label.strip_suffix("_A") {
            if let Some(num_str) = rhs.strip_suffix('A')
                && let Ok(val) = num_str.parse::<f64>()
                && val.is_finite()
                && val >= 0.0
            {
                amps.insert(rail.to_owned(), val);
            }
        } else if let Some(rail) = label.strip_suffix("_V")
            && let Some(num_str) = rhs.strip_suffix('V')
            && let Ok(val) = num_str.parse::<f64>()
            && val.is_finite()
            && val >= 0.0
        {
            volts.insert(rail.to_owned(), val);
        }
    }
    let mut total_w = 0.0;
    let mut matched = 0usize;
    let mut vdd_core_w = None;
    let mut wifi_w = None;
    for (rail, &a) in &amps {
        if let Some(&v) = volts.get(rail) {
            let w = a * v;
            total_w += w;
            matched += 1;
            if rail == "VDD_CORE" {
                vdd_core_w = Some((w * 1000.0).round() / 1000.0);
            } else if rail == "3V7_WL_SW" {
                wifi_w = Some((w * 1000.0).round() / 1000.0);
            }
        }
    }
    if matched == 0 {
        return None;
    }
    let ext5v_volts = volts.get("EXT5V").map(|&v| (v * 1000.0).round() / 1000.0);
    Some(PmicPowerStats {
        total_watts: (total_w * 1000.0).round() / 1000.0,
        vdd_core_watts: vdd_core_w,
        wifi_watts: wifi_w,
        ext5v_volts,
    })
}

fn read_cpu_freq_mhz() -> Option<f64> {
    const PATHS: &[&str] = &[
        "/sys/devices/system/cpu/cpufreq/policy0/scaling_cur_freq",
        "/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq",
    ];
    for path in PATHS {
        if let Ok(raw) = fs::read_to_string(path)
            && let Some(mhz) = parse_khz_to_mhz(&raw)
        {
            return Some(mhz);
        }
    }
    None
}

fn read_cpu_governor() -> Option<String> {
    const PATHS: &[&str] = &[
        "/sys/devices/system/cpu/cpufreq/policy0/scaling_governor",
        "/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor",
    ];
    for path in PATHS {
        if let Ok(raw) = fs::read_to_string(path) {
            let trimmed = raw.trim();
            if !trimmed.is_empty() {
                return Some(trimmed.to_owned());
            }
        }
    }
    None
}

fn read_cpufreq_time_in_state_text() -> Option<String> {
    const PATHS: &[&str] = &[
        "/sys/devices/system/cpu/cpufreq/policy0/stats/time_in_state",
        "/sys/devices/system/cpu/cpu0/cpufreq/stats/time_in_state",
    ];
    for path in PATHS {
        if let Ok(raw) = fs::read_to_string(path) {
            return Some(raw);
        }
    }
    None
}

fn read_hwmon_fan_stats() -> Option<FanStats> {
    let entries = fs::read_dir("/sys/class/hwmon").ok()?;
    let mut fallback = None;
    for entry in entries.flatten() {
        let dir = entry.path();
        let name = fs::read_to_string(dir.join("name"))
            .unwrap_or_default()
            .trim()
            .to_ascii_lowercase();
        let rpm_txt = fs::read_to_string(dir.join("fan1_input")).ok();
        let pwm_txt = fs::read_to_string(dir.join("pwm1")).ok();
        let Some(stats) = parse_fan_stats(rpm_txt.as_deref(), pwm_txt.as_deref()) else {
            continue;
        };
        if name.contains("fan") {
            return Some(stats);
        }
        if fallback.is_none() {
            fallback = Some(stats);
        }
    }
    fallback
}

fn read_pi_throttled_flags() -> Option<PiThrottleFlags> {
    const PATHS: &[&str] = &[
        "/sys/devices/platform/soc/soc:firmware/get_throttled",
        "/sys/devices/platform/soc/soc:firmware/raspberrypi-hwmon/hwmon/hwmon0/in0_lcrit_alarm",
    ];
    for path in PATHS {
        if let Ok(raw) = fs::read_to_string(path)
            && let Some(flags) = parse_throttled_hex(&raw)
        {
            return Some(flags);
        }
    }
    None
}

#[cfg(unix)]
fn sample_disk_stats(mount: &str) -> Option<DiskStats> {
    let c_path = std::ffi::CString::new(mount).ok()?;
    let mut stat: libc::statvfs = unsafe { std::mem::zeroed() };
    let rc = unsafe { libc::statvfs(c_path.as_ptr(), &mut stat) };
    if rc != 0 {
        return None;
    }
    let frsize = if stat.f_frsize > 0 {
        stat.f_frsize
    } else {
        stat.f_bsize
    };
    let total_bytes = stat.f_blocks.saturating_mul(frsize);
    let available_bytes = stat.f_bavail.saturating_mul(frsize);
    let free_bytes = stat.f_bfree.saturating_mul(frsize);
    let used_bytes = total_bytes.saturating_sub(free_bytes);
    let used_ratio = if total_bytes > 0 {
        (used_bytes as f64 / total_bytes as f64).clamp(0.0, 1.0)
    } else {
        0.0
    };
    Some(DiskStats {
        mount: mount.to_owned(),
        total_bytes,
        available_bytes,
        used_bytes,
        used_ratio,
    })
}

#[cfg(not(unix))]
fn sample_disk_stats(_mount: &str) -> Option<DiskStats> {
    None
}

/// Discover the primary non-loopback LAN IPv4 address without sending network traffic.
fn detect_primary_ipv4() -> Option<String> {
    let sock = UdpSocket::bind("0.0.0.0:0").ok()?;
    sock.connect("192.0.2.1:80").ok()?;
    match sock.local_addr().ok()?.ip() {
        IpAddr::V4(ip) if !ip.is_loopback() && !ip.is_unspecified() => Some(ip.to_string()),
        _ => None,
    }
}

fn clock_ticks_per_second() -> f64 {
    #[cfg(unix)]
    {
        // SAFETY: `sysconf(_SC_CLK_TCK)` is a pure POSIX query with no pointer arguments.
        let hz = unsafe { libc::sysconf(libc::_SC_CLK_TCK) };
        if hz > 0 {
            return hz as f64;
        }
    }
    100.0
}

fn parse_proc_stat(text: &str) -> Option<(RawCpuJiffies, u32)> {
    let mut agg = None;
    let mut cores = 0u32;
    for line in text.lines() {
        let mut parts = line.split_whitespace();
        let Some(tag) = parts.next() else { continue };
        if tag == "cpu" {
            let nums: Vec<u64> = parts.filter_map(|p| p.parse::<u64>().ok()).collect();
            if nums.len() >= 4 {
                agg = Some(RawCpuJiffies {
                    user: nums[0],
                    nice: nums[1],
                    system: nums[2],
                    idle: nums[3],
                    iowait: *nums.get(4).unwrap_or(&0),
                    irq: *nums.get(5).unwrap_or(&0),
                    softirq: *nums.get(6).unwrap_or(&0),
                    steal: *nums.get(7).unwrap_or(&0),
                });
            }
        } else if let Some(rest) = tag.strip_prefix("cpu")
            && !rest.is_empty()
            && rest.bytes().all(|b| b.is_ascii_digit())
        {
            cores += 1;
        }
    }
    Some((agg?, cores.max(1)))
}

fn parse_proc_meminfo(text: &str) -> Option<(u64, u64)> {
    let mut total_kib = None;
    let mut avail_kib = None;
    let mut free_kib = 0u64;
    let mut buffers_kib = 0u64;
    let mut cached_kib = 0u64;

    for line in text.lines() {
        let mut parts = line.split_whitespace();
        let (Some(key), Some(val_str)) = (parts.next(), parts.next()) else {
            continue;
        };
        let Ok(val) = val_str.parse::<u64>() else {
            continue;
        };
        match key {
            "MemTotal:" => total_kib = Some(val),
            "MemAvailable:" => avail_kib = Some(val),
            "MemFree:" => free_kib = val,
            "Buffers:" => buffers_kib = val,
            "Cached:" => cached_kib = val,
            _ => {}
        }
    }
    let total = total_kib?.saturating_mul(1024);
    let avail = avail_kib
        .unwrap_or_else(|| {
            free_kib
                .saturating_add(buffers_kib)
                .saturating_add(cached_kib)
        })
        .saturating_mul(1024)
        .min(total);
    Some((total, avail))
}

fn parse_proc_loadavg(text: &str) -> Option<(f64, f64, f64)> {
    let mut parts = text.split_whitespace();
    let l1: f64 = parts.next()?.parse().ok()?;
    let l5: f64 = parts.next()?.parse().ok()?;
    let l15: f64 = parts.next()?.parse().ok()?;
    if l1.is_finite() && l5.is_finite() && l15.is_finite() {
        Some((l1, l5, l15))
    } else {
        None
    }
}

fn parse_thermal_temp_c(text: &str) -> Option<f64> {
    let raw: f64 = text.trim().parse().ok()?;
    if !raw.is_finite() {
        return None;
    }
    // Linux thermal zones report millidegrees Celsius (e.g. 46200 -> 46.2 C).
    let deg_c = if raw > 200.0 { raw / 1000.0 } else { raw };
    ((-40.0..=150.0).contains(&deg_c)).then_some(deg_c)
}

fn parse_proc_net_dev(text: &str) -> Vec<NetIfaceStats> {
    let mut out = Vec::new();
    for line in text.lines().skip(2) {
        let Some((raw_iface, rest)) = line.split_once(':') else {
            continue;
        };
        let iface = raw_iface.trim();
        if iface.is_empty() || iface == "lo" {
            continue;
        }
        let nums: Vec<u64> = rest
            .split_whitespace()
            .filter_map(|p| p.parse::<u64>().ok())
            .collect();
        if nums.len() < 12 {
            continue;
        }
        out.push(NetIfaceStats {
            iface: iface.to_owned(),
            rx_bytes: nums[0],
            rx_packets: nums[1],
            rx_errors: nums[2].saturating_add(nums[3]),
            tx_bytes: nums[8],
            tx_packets: nums[9],
            tx_errors: nums[10].saturating_add(nums[11]),
            carrier: None,
        });
    }
    out.sort_by(|a, b| a.iface.cmp(&b.iface));
    out
}

fn parse_proc_net_wireless(text: &str) -> Vec<WifiIfaceStats> {
    let mut out = Vec::new();
    for line in text.lines().skip(2) {
        let Some((raw_iface, rest)) = line.split_once(':') else {
            continue;
        };
        let iface = raw_iface.trim();
        if iface.is_empty() {
            continue;
        }
        let cols: Vec<&str> = rest.split_whitespace().collect();
        // Columns after iface: status, link, level, noise, nwid, crypt, frag, retry, misc, beacon
        if cols.len() < 8 {
            continue;
        }
        let Ok(link_quality) = cols[1].trim_end_matches('.').parse::<f64>() else {
            continue;
        };
        let Ok(signal_dbm) = cols[2].trim_end_matches('.').parse::<f64>() else {
            continue;
        };
        let retries = cols[7].parse::<u64>().unwrap_or(0);
        if link_quality.is_finite() && signal_dbm.is_finite() {
            out.push(WifiIfaceStats {
                iface: iface.to_owned(),
                link_quality,
                signal_dbm,
                retries,
            });
        }
    }
    out.sort_by(|a, b| a.iface.cmp(&b.iface));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_proc_stat_meminfo_loadavg_net_and_wifi() {
        let mut tracker = HostMetricsTracker {
            clk_tck: 100.0,
            prev_cpu: None,
            last_cpu_usage_ratio: 0.0,
            prev_cpufreq: None,
            last_cpu_max_freq_ratio: None,
            pmic_probe_disabled: true,
            last_pmic_sample: None,
        };
        let stat1 = "\
cpu  1000 100 500 8000 200 50 150 0 0 0
cpu0 250 25 125 2000 50 12 38 0 0 0
cpu1 250 25 125 2000 50 12 38 0 0 0
cpu2 250 25 125 2000 50 13 37 0 0 0
cpu3 250 25 125 2000 50 13 37 0 0 0
";
        let stat2 = "\
cpu  1150 100 550 8750 250 50 150 0 0 0
cpu0 288 25 138 2188 62 12 38 0 0 0
cpu1 288 25 138 2188 62 12 38 0 0 0
cpu2 287 25 137 2187 63 13 37 0 0 0
cpu3 287 25 137 2187 63 13 37 0 0 0
";
        let mem = "\
MemTotal:        8000000 kB
MemFree:         2000000 kB
MemAvailable:    6000000 kB
Buffers:          500000 kB
Cached:          3500000 kB
";
        let load = "0.24 0.18 0.12 1/234 5678\n";
        let net = "\
Inter-|   Receive                                                |  Transmit
 face |bytes    packets errs drop fifo frame compressed multicast|bytes    packets errs drop fifo colls carrier compressed
    lo:   24451     172    0    0    0     0          0         0    24451     172    0    0    0     0       0          0
 wlan0: 7097020    7836    1    2    0     0          0       460  1445018    4883    3    4    0     0       0          0
";
        let wifi = "\
Inter-| sta-|   Quality        |   Discarded packets               | Missed | WE
 face | tus | link level noise |  nwid  crypt   frag  retry   misc | beacon | 22
 wlan0: 0000   60.  -50.  -256        0      0      0      5      0        0
";
        let t0 = Instant::now();

        let s1 = tracker
            .sample_from_texts(t0, stat1, mem, load, Some("48750\n"), Some(net), Some(wifi))
            .expect("first sample parses");
        assert_eq!(s1.cpu_cores, 4);
        assert_eq!(s1.mem_total_bytes, 8_000_000 * 1024);
        assert_eq!(s1.mem_available_bytes, 6_000_000 * 1024);
        assert_eq!(s1.mem_used_bytes, 2_000_000 * 1024);
        assert!((s1.mem_used_ratio - 0.25).abs() < 1e-6);
        assert!((s1.load1 - 0.24).abs() < 1e-6);
        assert_eq!(s1.cpu_temp_c, Some(48.75));
        assert_eq!(s1.net.len(), 1);
        assert_eq!(s1.net[0].iface, "wlan0");
        assert_eq!(s1.net[0].rx_bytes, 7_097_020);
        assert_eq!(s1.net[0].tx_bytes, 1_445_018);
        assert_eq!(s1.net[0].rx_errors, 3);
        assert_eq!(s1.net[0].tx_errors, 7);
        assert_eq!(s1.wifi.len(), 1);
        assert_eq!(s1.wifi[0].iface, "wlan0");
        assert!((s1.wifi[0].link_quality - 60.0).abs() < 1e-6);
        assert!((s1.wifi[0].signal_dbm - (-50.0)).abs() < 1e-6);
        assert_eq!(s1.wifi[0].retries, 5);

        // Second sample 1 s later: delta total = 150 + 50 + 750 + 50 = 1000; delta idle+iowait = 800 -> busy = 200 -> 20%.
        let s2 = tracker
            .sample_from_texts(
                t0 + Duration::from_secs(1),
                stat2,
                mem,
                load,
                Some("49100\n"),
                Some(net),
                Some(wifi),
            )
            .expect("second sample parses");
        assert!((s2.cpu_usage_ratio - 0.20).abs() < 1e-6);
        assert!((s2.cpu_user_seconds - 12.50).abs() < 1e-6);
        assert!((s2.cpu_system_seconds - 5.50).abs() < 1e-6);
        assert!((s2.cpu_idle_seconds - 87.50).abs() < 1e-6);
    }

    #[test]
    fn parses_pi_throttled_flags_and_samples_root_disk() {
        let ok = parse_throttled_hex("0x0\n").unwrap();
        assert!(!ok.under_voltage_now && !ok.under_voltage_occurred && !ok.throttled_now);

        let brownout = parse_throttled_hex("throttled=0x50005\n").unwrap();
        assert_eq!(brownout.raw, 0x50005);
        assert!(brownout.under_voltage_now);
        assert!(brownout.throttled_now);
        assert!(brownout.under_voltage_occurred);
        assert!(brownout.throttled_occurred);
        assert!(!brownout.freq_capped_now);

        assert!(parse_throttled_hex("").is_none());
        assert!(parse_throttled_hex("not-hex").is_none());

        #[cfg(unix)]
        {
            let disk = sample_disk_stats("/").expect("root statvfs should succeed");
            assert!(disk.total_bytes > 0);
            assert!((0.0..=1.0).contains(&disk.used_ratio));
        }
    }

    #[test]
    fn parses_cpufreq_fan_and_pi5_pmic_adc_telemetry() {
        assert_eq!(parse_khz_to_mhz("2400000\n"), Some(2400.0));
        assert_eq!(parse_khz_to_mhz("1500000"), Some(1500.0));
        assert_eq!(parse_khz_to_mhz("0"), None);

        let tis1 = "\
1500000 150000
1600000 30000
2400000 820000
";
        assert_eq!(
            parse_cpufreq_time_in_state(tis1),
            Some((820_000, 1_000_000))
        );
        let tis2 = "\
1500000 160000
1600000 30000
2400000 830000
";
        let mut tracker = HostMetricsTracker {
            clk_tck: 100.0,
            prev_cpu: None,
            last_cpu_usage_ratio: 0.0,
            prev_cpufreq: None,
            last_cpu_max_freq_ratio: None,
            pmic_probe_disabled: true,
            last_pmic_sample: None,
        };
        let t0 = Instant::now();
        let r1 = tracker.update_cpufreq_max_ratio(t0, tis1).unwrap();
        assert!((r1 - 0.82).abs() < 1e-6);
        // Delta over next second: +10_000 at 1.5 GHz and +10_000 at 2.4 GHz => 50%.
        let r2 = tracker
            .update_cpufreq_max_ratio(t0 + Duration::from_secs(1), tis2)
            .unwrap();
        assert!((r2 - 0.50).abs() < 1e-6);

        let fan = parse_fan_stats(Some("3588\n"), Some("75\n")).unwrap();
        assert_eq!(fan.rpm, Some(3588));
        assert_eq!(fan.pwm, Some(75));
        assert!((fan.pwm_ratio.unwrap() - 0.294).abs() < 0.002);
        assert!(parse_fan_stats(None, None).is_none());

        let pmic_raw = "\
 3V7_WL_SW_A current(0)=0.05270022A
   3V3_SYS_A current(1)=0.11320790A
   1V8_SYS_A current(2)=0.20104160A
  VDD_CORE_A current(7)=0.95551000A
      HDMI_A current(22)=0.02551890A
 3V7_WL_SW_V volt(8)=3.69699300V
   3V3_SYS_V volt(9)=3.30260900V
   1V8_SYS_V volt(10)=1.79487000V
  VDD_CORE_V volt(15)=0.88107370V
      HDMI_V volt(23)=5.37072000V
     EXT5V_V volt(24)=5.37876000V
";
        let pmic = parse_pmic_read_adc(pmic_raw).unwrap();
        assert!((pmic.vdd_core_watts.unwrap() - 0.842).abs() < 0.002);
        assert!((pmic.wifi_watts.unwrap() - 0.195).abs() < 0.002);
        assert!((pmic.ext5v_volts.unwrap() - 5.379).abs() < 0.002);
        assert!((pmic.total_watts - 1.909).abs() < 0.005);
        assert!(parse_pmic_read_adc("not supported\n").is_none());
    }
}
