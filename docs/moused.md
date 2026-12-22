# Persistent Rover Daemon (`moused.service`)

`moused` can run either on demand (`--stdio`) or as a **persistent systemd
service** (`--daemon`) that owns Mouse's sensors continuously without pausing
and resuming a stock background service on every connection.

## Architecture (Stage 1: Read-Only Sensor Hub + Power Monitor)

- **Strictly `O_RDONLY` serial access:** Opens `/dev/ttyUSB0` (`230400` LD19
  LiDAR) and `/dev/ttyAMA0` (`115200` ESP32 telemetry) read-only and auto-recovers
  if a USB cable reconnects. No motor or gimbal commands are written by Stage 1.
- **Multi-client NDJSON stream (`--listen 0.0.0.0:7420`):** Broadcasts live
  10 Hz `scan`, 20 Hz `telemetry`, `servo_error`, and `power` events to any
  number of simultaneous TCP clients using bounded non-blocking queues (a slow
  client is dropped without stalling sensor acquisition or other clients).
- **Continuous 3S battery & power-event tracker (`--power-log FILE.jsonl`):**
  Monitors pack voltage continuously even with zero UI clients connected,
  ignores voltage bounce immediately following wheel load, detects charger
  attach/detach (`charger_attached`, `charger_detached`, `charge_full`) and
  low/critical bands (`battery_low` `< 10.60 V`, `battery_critical` `< 10.10 V`
  with `+0.15 V` hysteresis), and appends events to a JSONL log.
- **Built-in HTTP endpoints (`--http 0.0.0.0:7421`):**
  - `GET /health` — compact JSON health & sensor freshness summary
  - `GET /status` — full JSON status (uptime, power snapshot, recent events, latest telemetry)
  - `GET /events` — JSON array of recorded power events
  - `GET /metrics` — Prometheus exposition format (`mouse_battery_volts`,
    `mouse_battery_charging`, `mouse_battery_level`, `mouse_lidar_scans_total`, etc.)
  - `GET /snapshot.jpg` — on-demand 640×480 JPEG frame from `--camera /dev/video0`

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
