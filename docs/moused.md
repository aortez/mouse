# Persistent Rover Daemon (`moused.service`)

`moused` can run either on demand (`--stdio`) or as a **persistent systemd
service** (`--daemon`) that owns Mouse's sensors continuously without pausing
and resuming a stock background service on every connection.

## Architecture (Stage 1 Read-Only + Opt-In Stage 2 Motion & Gimbal Supervisor)

- **Default `O_RDONLY` serial access (opt-in `--enable-motion`):** Opens
  `/dev/ttyUSB0` (`230400` LD19 LiDAR) strictly read-only at all times, and opens
  `/dev/ttyAMA0` (`115200` ESP32) read-only unless `--enable-motion` is passed.
  Auto-recovers if a serial link reconnects.
- **Stage 2 Persistent Motion & Gimbal Supervisor (`--enable-motion`):**
  - On UART open/reconnect, automatically configures the ESP32 (`T=1 0/0`,
    `T=4 cmd=0` to disable blocking gimbal polling, `T=136 cmd=300` 300 ms
    hardware watchdog, and `T=2 P=360 I=1600` floor-tuned v3 wheel gains).
    On shutdown, issues double zero-stop and restores `T=136 cmd=3000`.
  - Runs 10 Hz LD19 swept-shoulder Reflex, `0.12 mm` raw encoder tick (`el`/`er`)
    & calibrated gyro-Z closed-loop bounded steps (`POST /step`) with S-curve
    starts, 5-sample verified-rest settling, Motion Lab trace capture
    (`GET /motion/last-trace`), and instant `StreamEvent::Motion` broadcast on
    `:7420` without ever interrupting telemetry or Grafana metrics.
  - Supports smooth leased continuous velocity/arc driving (`POST /drive`,
    `lease_ms ∈ [50, 250]`, `<= 0.215 m/s` wheel cap, explicit `allow_reverse`
    gate) with instant unsmoothed stop on `POST /stop`, lease expiry, obstacle
    veto, stale sensors (`> 300 ms` LiDAR / `> 200 ms` telemetry), or `< 10.50 V`
    battery.
  - Supports safe pan/tilt gimbal control (`POST /gimbal` → `T=133`, clamped to
    `pan ∈ [-160°, 160°]`, `tilt ∈ [-25°, 80°]`) while keeping `module 0` active,
    plus idle-only OLED status updates (`T=3` every 10 s).
- **Multi-client NDJSON stream (`--listen 0.0.0.0:7420`):** Broadcasts live
  10 Hz `scan`, 20 Hz `telemetry`, `servo_error`, `power`, and `motion` events to
  any number of simultaneous TCP clients using bounded non-blocking queues (a
  slow client is dropped without stalling sensor acquisition or other clients).
- **Continuous 3S battery & power-event tracker (`--power-log FILE.jsonl`):**
  Monitors pack voltage continuously even with zero UI clients connected,
  ignores voltage bounce immediately following wheel load, detects charger
  attach/detach (`charger_attached`, `charger_detached`, `charge_full`) and
  low/critical bands (`battery_low` `< 10.60 V`, `battery_critical` `< 10.10 V`
  with `+0.15 V` hysteresis), and appends events to a size-rotated JSONL log
  (`1 MiB` × 3 backups, capped at `4 MiB`).
- **Quiet, level-filtered operational logging (`journald`):**
  Emits systemd priority-prefixed (`<3>`/`<4>`/`<6>`/`<7>`) subsystem lines
  (`[boot]`, `[power]`, `[serial]`, `[esp32]`, `[lidar]`, `[motion]`, `[gimbal]`,
  `[status]`, `[stream]`), controlled by `--log-level` / `MOUSE_LOG`
  (`error|warn|info|debug`, default `info`). Logs startup/shutdown, discrete
  power/serial/motion transitions, rate-limited CRC/deadline warnings, and one
  compact `[status]` summary line every `--status-interval-secs` (default `900` s
  = 15 minutes). High-rate sensor frames and `/metrics` scrapes are never logged.
  `deploy-moused.sh` also installs `deploy/mouse-journald.conf`
  (`SystemMaxUse=100M`, `30day` retention, burst rate limit) to protect the Pi SD card.
- **Built-in HTTP endpoints (`--http 0.0.0.0:7421`):**
  - `GET /health` — compact JSON health, motion mode, & sensor freshness summary
  - `GET /status` — full JSON status (uptime, motion, power snapshot, host CPU/RAM/net/Wi-Fi, ESP32 diagnostics, recent events, latest telemetry)
  - `GET /motion` — Stage 2 motion & gimbal state, active step, LiDAR clearance, last stop reason
  - `GET /motion/last-trace` — Motion Lab JSON trace of the most recent completed step
  - `POST /step` — start one bounded step (`{"move":"forward:0.15"}` or `{"move":"pivot:45"}`) → `202 Accepted`
  - `POST /drive` — start/renew a leased smooth arc drive (`{"v_mps":0.12,"omega_rps":0.3,"lease_ms":200}`)
  - `POST /stop` — global immediate unsmoothed zero-stop
  - `POST /gimbal` — safe pan/tilt orientation (`{"pan_deg":0,"tilt_deg":0}` or `{"center":true}`)
  - `GET /events` — JSON array of recorded power events
  - `GET /metrics` — Prometheus exposition format (`mouse_battery_*`, `mouse_host_cpu_*`,
    `mouse_host_memory_*`, `mouse_host_net_*`, `mouse_host_wifi_*`, `mouse_esp32_*`,
    `mouse_motion_*`, `mouse_forward_clearance_meters`, `mouse_lidar_scans_total`, etc.)
  - `GET /snapshot.jpg` — on-demand 640×480 hardware-MJPEG stream cache (`X-Frame-Seq` header, ~2 ms cached response, releases `--camera /dev/video0` automatically after 10 s idle)

## Deploy & Rollback

```sh
# Cross-compile static ARM64 moused + mouse-motion and switch from stock service to moused.service
scripts/deploy-moused.sh USER@ROVER_HOST

# Connect mouse-desktop directly over LAN TCP (instant, no SSH pause/resume churn)
cargo run --release --locked -p mouse-desktop -- --connect ROVER_HOST:7420

# Or over SSH (automatically attaches to local moused.service on 127.0.0.1:7420 when running)
cargo run --release --locked -p mouse-desktop -- --connect ssh://USER@ROVER_HOST

# Instant rollback to stock web UI if ever needed:
ssh USER@ROVER_HOST 'sudo systemctl disable --now moused.service && sudo systemctl enable --now rasprover.service'
```
