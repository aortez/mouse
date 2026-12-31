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
    gate, optional proportional `soft_wall` Reflex speed tapering) plus a
    low-latency 50 Hz UDP teleop control socket (`--teleop 0.0.0.0:7422`,
    sequence-numbered packets, 180 ms deadman lease, standby auto-wake, and
    compact Reflex/clearance feedback) with instant unsmoothed stop on
    `POST /stop` / UDP `stop`, lease expiry, obstacle veto, stale sensors
    (`> 300 ms` LiDAR / `> 200 ms` telemetry), or low battery (`< 10.25 V` start
    floor, `< 10.25 V` sustained `>= 1.5 s` while moving, or `< 9.90 V`
    instantaneous sag floor).
  - With ESP32 v7, `GET /status` exposes `esp32.stall_mask` (1 left, 2 right,
    3 both), `stalls_total`, `recoveries_left` and `recoveries_right`. Recovery
    counts indicate that the PI controller cleared a braking correction. They
    do not establish that the wheel moved.
  - A nonzero stall mask or a change in the stop count within a boot ends
    the move with `motor_stall`. A zero mask on a new stop count means the
    side is unknown. The Pi retains the triggering report in `motion.motor_stall`
    after its zero command clears the ESP32 latch. A stall revokes the active
    path lease and cancels any pending automatic replan. A new move, append,
    splice or renewal returns HTTP 409 while the Pi has a pending stall.
    Acknowledging the stall leaves the rover idle. Start a new path to move
    again. The latch is in memory.
    A Pi service restart takes the first count as the baseline.
  - Inspect the wheels and encoder connection after a stall. Once idle with
    fresh zero speeds and `esp32.stall_mask` clear, use `POST /stop` to
    acknowledge. Confirm `status.motor_stall` is absent in the reply before
    issuing a new request. Neither a normal zero-speed lease nor an early
    stop while the wheels are still moving acknowledges the stall.
  - **Continuous motion effectiveness monitor (#19):** Runs deterministically
    alongside `MotionSupervisor` (`--effectiveness-mode protect|observe`,
    default `protect`; see [motion-effectiveness.md](motion-effectiveness.md)).
    Evaluates a 500 ms trailing window + 250 ms persistence gate across wheel
    encoders, calibrated gyro, ESP32 PWM effort, and fresh SLAM fixes. Under
    `protect`, only validated persistent `no_encoder_progress` triggers a
    `StopReason::MotionFault` stop and HTTP `409` latch (cleared via stationary
    `POST /stop`, cancelling pending replans and refusing auto-resume); all
    other detections (`weak_turn`, `low_translation`, `unexpected_yaw`,
    `oscillating_yaw`, `oscillatory_steering`, `high_effort`) remain strictly
    observational.
  - Supports safe pan/tilt gimbal control (`POST /gimbal` → `T=133`, clamped to
    `pan ∈ [-90°, 90°]`, `tilt ∈ [-25°, 80°]`) while keeping `module 0` active,
    plus an always-on single-row instrument display on the 0.91" `128×32`
    SSD1306 OLED (ESP32 fw v8+ `T=31` RLE pixel canvas, reported as
    `"layout": "instrument_single_row"` in `GET /oled`). It displays a vertical
    battery gauge, bold 20 px `%` remaining, live power draw in watts, and a
    bold state icon for idle, standby `Zz` with gentle `±2 px` minute-scale
    burn-in shifting, tethered plug, charging bolt (switching to the checkmark
    once the charge-target alert is reached), full check, driving `>>`,
    active star (shown when text/mood `/oled` overrides are active rather than
    cramped speech bubbles), or low-battery `!`, plus full-width inverted
    `! LIFTED !`, critical-battery, and `OFF...` alerts. Explicit raw bitmap or
    frame-animation uploads (`bitmap_b64` / `bitmap_rle_b64` / `frames`,
    `"layout": "custom_bitmap"`) still render pixel-for-pixel; ESP32 fw ≤ v7
    falls back to 4-line `T=3` ASCII text (`"layout": "text_4line"`).
- **Low-power standby & automatic inactivity timer (`--idle-standby-secs N`, #22):**
  Enabled by default in `deploy/moused.service` (`--idle-standby-secs 300` =
  5 minutes; standalone `moused` CLI defaults to `0`/disabled). When no TCP
  stream clients are connected, the motion supervisor is idle, and the on-demand
  camera stream is inactive for the configured timeout—or on explicit
  `POST /standby {"enabled": true}`—`moused` cleanly pauses all USB-backed
  sensor workers (`lidar`, `front_depth`, `acoustic`, `camera`) before disabling
  all Pi 5 root-hub USB-A ports (`usb*-port*/disable` under `/sys/bus/usb/devices`,
  gated via `--usb-power-control auto|none`). This cuts USB VBUS power (~1.5–2.0 W)
  with zero ALSA xruns or serial disconnect errors while keeping the Pi 5, Wi-Fi,
  HTTP/TCP listeners, and GPIO UART ESP32 battery monitor (`/dev/ttyAMA0`,
  including critical-battery safe shutdown) 100% live. `deploy/moused.service`
  grants `plugdev` write permission to root-hub `disable` files via
  `ExecStartPre=+` (so `moused` never runs as root); `ExecStopPost=+` and
  `moused` shutdown restore USB VBUS (`0`) on normal stops, restarts, reboots,
  or crashes, while cutting USB VBUS (`1`) during host `poweroff`/`halt` so the
  LD19 LiDAR and touch console power down with the Pi.
  - **Auto-wake:** New TCP `:7420` stream clients, `POST /wake`,
    `POST /standby {"enabled": false}`, active motion `POST` routes (`/step`,
    `/waypoint`, `/path`, `/path/queue`, `/goto`, `/orbit`, `/drive`, `/gimbal`),
    on-demand camera routes (`GET /snapshot.jpg`, `GET /stream.mjpg`), and
    physical/power wake events (`wheel_nudge`, `pickup_tilt`,
    `charger_attached` once voltage is non-critical, and one-shot
    `charge_target_reached` so the 1.69" console can chime and show `CHARGED`)
    immediately restore USB
    VBUS and resume workers (motion and camera routes return `503 Service
    Unavailable` with `{"waking": true}` so the rover never moves or captures
    before USB re-enumerates in ~2–3 s; after a `charger_attached` or
    `charge_target_reached` wake the
    normal `--idle-standby-secs` timer still returns the rover to low-power
    standby if idle so the pack charges faster with LiDAR off).
  - **Passive routes never wake standby:** `GET /health`, `/status`, `/metrics`,
    `/devices`, `/events`, `/logs`, `/chat`, `/perception`, `/terrain`,
    `/motion`, `/lidar/sectors`, `/map`, `/viewpoints`, `/landmarks`, and
    `POST /stop` never reset the idle timer or wake a sleeping rover.
  - Control from CLI via `mouse standby [on|off|status]` and `mouse wake`.
- **Live USB acoustic DSP (`--acoustic-device DEV`, #25 Phase 2):**
  The deployment profile selects the chassis microphones for centered
  and the camera microphone for original. Streams raw `S16_LE` PCM from ALSA (`arecord`, 20 ms
  periods, zero C library dependencies so static musl cross-compiles stay
  intact) on a dedicated worker thread, runs the shared preallocated
  `1024`-sample Hann STFT extractor (`mouse_brain::acoustic::AcousticExtractor`)
  outside the hub lock, publishes `AcousticFeatures`
  (`mouse.acoustic.features.v1`) into the rover's `mouse-brain` run, maintains
  a strictly causal stationary/gimbal-idle linear-power baseline, broadcasts
  `StreamEvent::Acoustic`, and exports `mouse_acoustic_*` Prometheus metrics
  (standalone `moused` CLI invocations keep acoustic off unless
  `--acoustic-device DEV` is passed, and `--acoustic-device none` disables it;
  passing an active `--acoustic-device` implies `--daemon` and is rejected with
  `--stdio` or `--max-clients`; companion flags `--acoustic-rate`,
  `--acoustic-channels`, `--acoustic-channel`, `--acoustic-gain-pct`,
  `--acoustic-discard-ms`).
- **Multi-client NDJSON stream (`--listen 0.0.0.0:7420`):** Broadcasts live
  10 Hz `scan`, 20 Hz `telemetry`, `servo_error`, `power`, `motion`,
  `effectiveness`, and (when enabled) `acoustic` events to
  any number of simultaneous TCP clients using bounded non-blocking queues (a
  slow client is dropped without stalling sensor acquisition or other clients).
- **Continuous 3S battery & power-event tracker (`--power-log FILE.jsonl`):**
  Monitors pack voltage continuously even with zero UI clients connected,
  ignores voltage bounce immediately following wheel load, detects charger
  attach/detach (`charger_attached`, `charger_detached`, `charge_full`—including
  slow CV climb and `12.18–12.23 V` float plateaus under steady load, plus
  gentle OCV-compensated unplugs), emits a one-shot `"I'm charged!"` alert
  (`charge_target_reached`, default `90%`, configurable via
  `--charge-alert-soc-pct PCT` with `50..=100` or `0` to disable; persists the
  per-cycle latch across warm restarts when `--power-state FILE.json` is
  configured, switches the OLED icon to a checkmark,
  and chimes/displays `CHARGED` on the 1.69" console) and low/critical bands (`battery_low`
  `< 10.35 V`, `battery_critical` `< 10.10 V` with `+0.15 V` hysteresis, fitted to
  Mouse's empirical `21.6 Wh` 3S Molicel P28A discharge curve),
  reports both low/motion-cutoff runtime (`remaining_to_low_minutes`) and
  critical-cutoff runtime (`remaining_minutes`), and appends events to a
  size-rotated JSONL log (`1 MiB` × 3 backups, capped at `4 MiB`). Note that
  the ESP32 board's `0.01 Ω` INA219 shunt measures the **5V DC-DC buck branch**
  (Pi 5, USB peripherals, ESP32 logic) and excludes direct `DC_IN` wheel motors
  and gimbal servos.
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
  - `GET /health` — compact JSON health, `power_mode` (`active`|`standby`), motion mode, & sensor freshness summary
  - `GET /status` — full JSON status (uptime, `standby` state/countdown, motion, power snapshot, host CPU/RAM/net/Wi-Fi, ESP32 diagnostics, recent events, latest telemetry)
  - `POST /standby` — enter or exit low-power standby (`{"enabled": true|false}`; returns `409 Conflict` while motion is active)
  - `POST /wake` — immediately wake from low-power standby and restore USB VBUS
  - `POST /shutdown` — stop active motion, display a shutdown notice on the OLED, flush persisted state, cut Pi 5 root-hub USB VBUS on daemon exit, and invoke clean Pi poweroff (`{"confirm": true, "reason": "..."}` → `202 Accepted`; refuses `confirm!=true` with `400` and non-live instances with `409`)
  - `GET /motion` — Stage 2 motion & gimbal state, active step, LiDAR clearance, last stop reason, latched `motion_fault`, and active/recent `effectiveness` events
  - `GET /motion/last-trace` — Motion Lab JSON trace of the most recent completed step (including `moused_version`, `esp32_fw`, `requested_distance_m`, `requested_speed_mps`, `effectiveness_policy`, `effectiveness_events`, and `stop_request`/`tx`/`uart_tx` microsecond timestamps)
  - `POST /step` — start one bounded step (`{"move":"forward:0.15"}`, `{"move":"forward:0.40@0.12"}` or `{"move":"forward:0.40","speed_mps":0.12}` in `0.08..=0.20 m/s` up to `0.60 m`, or `{"move":"pivot:45"}`) → `202 Accepted`
  - `POST /path` or `POST /path/queue` — follow blended waypoints with an [optional final approach heading](#final-approach-heading)
  - `POST /drive` — start/renew a leased smooth arc drive (`{"v_mps":0.12,"omega_rps":0.3,"lease_ms":200,"soft_wall":false}`)
  - `POST /roam` — start a bounded onboard autonomous cruise or frontier exploration (`{"mode":"cruise"|"explore","duration_s":30,"max_distance_m":6.0,"speed_mps":0.16,"home_radius_m":2.5}`) routed through the 20 Hz soft-wall Reflex, tether, battery, stall, and motion-effectiveness gates; canceled immediately by `POST /stop`, manual `/drive`, UDP teleop, or `/map/reset`
  - `UDP --teleop 0.0.0.0:7422` — low-latency 50 Hz teleop channel (`drive` with soft-wall Reflex, `gimbal`, `stop`, `ping`; exposes `teleop_port` in `/health` and `/status`)
  - `POST /stop` — global immediate unsmoothed zero-stop (wakes the UART writer immediately and returns `stop_request_us`)
  - `POST /gimbal` — safe pan/tilt orientation (`{"pan_deg":0,"tilt_deg":0}` or `{"center":true}`)
  - `GET /events` — JSON array of recorded power events
  - `GET /oled` & `POST /oled` — live 0.91" `128×32` SSD1306 framebuffer (`bitmap_b64`, 4-line fallback, layout/override status) and display/LED override control
  - `GET /console` & `POST /console` — 1.69" `240×280` touch-LCD console bridge status including live `display` telemetry, `standby_usb_off`, IMU summary, and active `104×104` 16-color `canvas` (`palette_rgb565`, `pixels_b64`), plus page/backlight/mood/canvas commands
  - `GET /metrics` — Prometheus exposition format (`mouse_battery_*` including
    `mouse_battery_remaining_to_low_minutes`,
    `mouse_battery_charge_alert_soc_pct`,
    `mouse_battery_charge_alert_reached`, and 5V-branch INA219 metrics,
    `mouse_power_standby`, `mouse_power_usb_vbus_off`,
    `mouse_power_standby_entries_total`,
    `mouse_host_cpu_*`, `mouse_host_cpu_freq_mhz`, `mouse_host_cpu_max_freq_ratio`,
    `mouse_host_fan_*`, `mouse_host_pmic_*`, `mouse_host_ext5v_volts`,
    `mouse_host_memory_*`, `mouse_host_net_*`, `mouse_host_wifi_*`, `mouse_esp32_*`,
    `mouse_motion_*` (including `mouse_motion_fault_latched` and `mouse_motion_effectiveness_events_total`), `mouse_forward_clearance_meters`, `mouse_lidar_scans_total`, etc.)
  - `GET /snapshot.jpg` — on-demand MJPEG stream cache (`768×432` full-sensor 16:9 on CSI `rpicam`, `640×480` on UVC; `X-Frame-Seq` header, ~2 ms cached response, releases the camera automatically after 10 s idle)

## Inspect perception

The daemon owns one [`mouse-brain` run](observations.md) for its wheel,
IMU and LiDAR inputs. It supplies the pose and grid used by navigation,
landmarks, `/map`, `/viewpoints` and `/lidar/sectors`. Reflex independently
checks raw scans and wheel feedback. Reading a snapshot has no motion
authority.

With a daemon running on the local host, inspect one snapshot with either
command.

```sh
cargo run --locked -- perception 127.0.0.1:7421
cargo run --locked -- perception 127.0.0.1:7421 --json
```

The JSON comes from `GET /perception`. The daemon pins the decision under
the sensor lock, then computes sectors and serializes after releasing it.

| Field in `mouse.perception.v1` | Meaning |
| --- | --- |
| `source`, `run_id`, `cursor`, `decision_ms` | Run source, process-local run identity, event index and read time on the daemon clock. Treat a daemon restart as a new run. |
| `map_epoch`, `map_revision` | Coordinate frame and number of fused sweeps since reset. A new sensor event need not change the map. |
| `pose`, `stationary`, `yaw_rate_dps` | Latest estimate in metres and clockwise degrees. Check input ages before relying on it. |
| `last_lidar_fix` | Accepted laser match with time and position. Null until a match is accepted. Wheel prediction never refreshes this fix. |
| `sensors` | Last stamp, cursor, age and sequence gap per observed sensor. Receipt age excludes unknown physical acquisition latency. |
| `terrain` | Optional [front depth summary](live-terrain.md). The read-only ToF worker is off by default. Use `GET /terrain` for the latest grid, timing and evidence. |
| `imu`, `wheels`, `acoustic`, `sectors` | Latest valid packet values (with `acoustic` omitted unless `--acoustic-device` is enabled) and 24 clearance sectors when available. Old data can still appear. Apply application-specific freshness limits. |

The v1 stream adds an optional `perception` field to a scan. It contains
the daemon start time, event cursor, map epoch, revision, pose and whether
this sweep was integrated. [Desktop](desktop.md#live-perception) follows
these decisions. Clients reading the original raw fields can ignore it.
The short-lived serial reader still sends raw data alone.

## Optional IMU flight recorder

Use [`--imu-flight STUDY DIR`](imu-study.md#collect-a-transition-on-the-pi)
to save bounded, private UART clips around changes in stationary gravity.
The recorder is disabled by default. Its worker continues in standby without
holding a stream connection open. Inspect `GET /status` → `imu_flight`
for packet loss, pending capture, saved clips and storage errors. The
diagnostic profiles never select a live calibration.

## Scanner and fixed depth geometry

Set `--sensor-rig centered` on the **daemon** for the centre-mounted LD19.
Select the camera and microphones separately. Check the effective systemd
command after any install. A drop-in that overrides `ExecStart` needs the
flag too. Live motion requires
one explicit rig. Untagged recordings and read-only tools retain the
original default.

| Rig | Raw angle forward | LD19 ahead of turn centre | Rear mask in raw angles | ToF ahead of LD19 | Approx. scan height |
| --- | --- | --- | --- | --- | --- |
| `original` | 270° | 58 mm | [66°, 148°) | 40 mm | 165 mm |
| `centered` | 90° | 3 mm inferred | none | 95 mm | 150 mm |

The fixed depth window remains on the centreline about 98 mm forward
and 130 mm above the floor. The 3 mm offset follows from the measured
95 mm separation and the earlier window position. It is provisional.
The scan heights are approximate. The old gimbal mask would remove
straight-ahead returns on the centred scanner.

- Check `GET /status` → `sensor_rig` and the mount in `GET /terrain`.
  With the robot parked, place a tall flat target ahead, then shift it
  to the right. In `GET /lidar/sectors`, the occupied sector should move
  from 0° to positive bearings. Check the front sector is unmasked.
- Sector ranges are distances from the scanner. The separate
  `forward_clearance_m` is used for braking. The centred rig deducts
  55 mm from forward ranges to retain the original stop margin. For
  example, 240 mm ahead reads as 185 mm for the 210 mm stop threshold.
  Shoulder and curved-path checks use the actual chassis coordinates.
  Missing forward coverage still vetoes forward travel.
- New stream scans carry `rig` for the centred layout. Desktop follows it
  and saves the mount with recordings. Step traces carry `sensor_rig`.
  Untagged recordings use the original geometry. For raw LD19 binary
  replay, pass the correct rig explicitly to `moused --daemon --replay`.
  Use an updated Desktop with this daemon. Older clients and standalone
  serial tools such as `step_guard.py` assume the original mounting.
- Changing the rig requires restarting the service and starting a fresh
  map. The depth reader and IMU flight recorder remain optional. A recorder
  profile cannot authorize motion or override the terrain tilt check.

## Hardware capabilities

Read `hardware` in `GET /status` or `GET /perception`. Both expose
`mouse.hardware.v1` without waking a sleeping rover.

| Field | Meaning |
| --- | --- |
| `sensor_rig`, `lidar` | LD19 orientation, raw mask, offset from the turn center in meters and approximate height in mm. The centered offset is inferred. |
| `front_depth` | Configured reader, ToF mount, calibration ID and whether an IMU alignment was loaded. Pass `--depth-profile FILE.json` (with `--tof`) to override the built-in rig ToF mount/calibration label without changing older rig recordings. Check the current terrain result before using tilt. |
| `camera.mount`, `camera.source` | `fixed` or `pan_tilt`, independent of `rpicam`, `v4l2` or null when capture is disabled. |
| `camera.projection_calibrated` | False until the lens pose and horizontal field of view are measured (pass `--camera-profile FILE.json` to publish mount pose and FOV in `hardware.camera`). A display estimate cannot establish coverage. |
| `encoder_wheels` | The two measured wheels are front left and front right. The rear motors are driven without independent feedback. |
| `microphone` | Configured acoustic sensor ID or null. |

Configuration describes the assembly. Check sensor ages and `/devices`
for current availability. Use measured usable energy for battery estimates.
The 3S P28A pack's 2.8 Ah cell rating alone cannot establish usable runtime.

The centered profile defaults to a fixed front camera. Original defaults to
pan-tilt. For a different combination pass `--camera-mount fixed` or
`--camera-mount pan-tilt`. `GET /motion` includes `camera_mount`. With a fixed
camera, `gimbal` is null and the device is disabled. A motion-enabled daemon
rejects both HTTP and UDP gimbal commands with 409 before waking or queuing
a servo command. Taking a snapshot never turns the chassis. Use
`mouse look HOST --save view.jpg` for the current view. CLI and VLM clients
require an explicit `hardware.camera.mount` of `pan_tilt` before aiming.
Update the daemon first. Gimbal angles or scanner type alone prove nothing
about which camera is mounted.

## Camera & low-latency FPV stream (`GET /snapshot.jpg`, `GET /stream.mjpg`)

Choose the installed camera in the active daemon command. A systemd drop-in
that replaces `ExecStart` takes precedence over the packaged unit.

| Hardware | Options | Camera process |
| --- | --- | --- |
| Front IMX708 on CSI and onboard microphones | `--camera rpicam --acoustic-device hw:CARD=Device,DEV=0` | `rpicam-vid` on camera 0, MJPEG quality 80 |
| USB UVC camera with its own microphone | `--camera /dev/mouse-camera --acoustic-device hw:CARD=Camera,DEV=0` | `ffmpeg` copying MJPEG from V4L2 |
| Camera disabled | `--camera none` | No camera process |

For CSI, check `rpicam-hello --list-cameras` and `arecord -l` on the awake Pi.
The CSI capture device needs libcamera. The V4L2 path remains for USB MJPEG
cameras. The chassis audio source reports `chassis_mic` and follows USB
standby independently of the camera. Use `GET /devices` for device errors
and `GET /status` for audio frame counts and clipping.

Both camera sources share a single on-demand 640×480 producer at up to 30 fps.
It stops after 10 seconds without a viewer, on standby or on shutdown.
On the Pi a stalled producer is released if no complete JPEG arrives for
four seconds. New requests can then start a fresh process.

- `GET /snapshot.jpg` returns the freshest single JPEG frame with `X-Frame-Seq`.
- `GET /stream.mjpg` (optional `?fps=N`, `1..=30`, default `30`) pushes
  `multipart/x-mixed-replace; boundary=mouseframe` frames straight off the
  camera condvar as each frame arrives, exiting cleanly on client disconnect,
  standby, or daemon shutdown.

The fixed CSI camera has no pan or tilt. For the original USB gimbal,
keep the camera centered by default while the mount and cable harness are fragile.
Use the LiDAR and a stationary `GET /snapshot.jpg` first. If a specific blind spot
matters, take one targeted view while parked, staying in the front 180° arc
(−90° left to +90° right). Avoid routine sweeps, repeated centering commands
and redundant requests at the pan limits. The daemon clamps pan to this range
before sending the servo command.

## Final approach heading

Use `final_heading_deg` to request a rolling approach relative to the heading at path launch. Positive angles turn clockwise. This example approaches a point 40 cm ahead and 4 cm right with the original forward heading.

```json
{
  "waypoints": [
    {"dx_m": 0.20, "dy_m": 0.04},
    {"dx_m": 0.40, "dy_m": 0.04}
  ],
  "final_heading_deg": 0
}
```

Use a finite value from −180° to +180° and at least two waypoints on the initial request. The requested heading must be less than 90° from the last segment's direction. Omitting it selects ordinary point following.

For rolling paths the heading always uses the **original launch frame**, including for world, rover, anchor and tail waypoints.

- `append` and `splice` replace the endpoint. Supply a new heading in that request or omit it to clear the old one. Validation uses the final segment after projecting the points and removing duplicates. Invalid headings leave the route and lease unchanged.
- `renew` preserves the endpoint and heading. Supplying a heading on a renewal returns HTTP 400.
- Include `expected_step_id` on updates to avoid editing a different path after a stop.

The controller blends toward the requested heading over the final 30 cm of the last segment. Position still determines `target_reached`. No alignment pivot follows arrival, and a short approach or high tire slip can leave a residual heading error.

Read `motion.last_step.final_heading_error_deg` or the same field in `GET /motion/last-trace` for the signed, wrapped difference between the estimated heading and the target. Live SLAM corrections contribute to this estimate. Check the stop reason and settled state separately.

## Deploy & Rollback

`scripts/deploy-moused.sh` also installs `deploy/mouse-wifi-powersave.service`
(keeps `wlan0` power save off for reliable mDNS/teleop) and
`deploy/mouse-cpu-governor.service` (switches Pi 5 cpufreq from `ondemand` to
`schedutil`, cutting idle 2.4 GHz residency from ~86% to <1% and reducing idle
INA219 5V-bus draw by ~0.9 W without hurting LiDAR, UART, or HTTP latency).

```sh
# Preview without a build or network access
scripts/deploy-moused.sh --print-unit --profile centered

# Choose the actual layout. This installs and restarts a motion-enabled service.
scripts/deploy-moused.sh USER@ROVER_HOST --profile centered

# Connect mouse-desktop directly over LAN TCP (instant, no SSH pause/resume churn)
cargo run --release --locked -p mouse-desktop -- --connect ROVER_HOST:7420

# Or over SSH (automatically attaches to local moused.service on 127.0.0.1:7420 when running)
cargo run --release --locked -p mouse-desktop -- --connect ssh://USER@ROVER_HOST

# Inspect local service overrides and the actual rig while parked
ssh USER@ROVER_HOST 'systemctl cat moused.service'
curl -fsS http://ROVER_HOST:7421/status | jq .sensor_rig
```

Select `--profile centered` for the centered LD19, fixed CSI camera,
chassis microphones and Pico (`--tof auto`). Use `--profile original` for
the front-mounted LD19 and USB camera with its own microphone. The original
profile leaves depth off. Add private IMU alignment and recorder paths
locally. The installer leaves systemd drop-ins in place. Inspect them before
updating. If an override replaces `ExecStart`, keep the matching rig and devices.

The unit sets `MOUSE_EXPECTED_SENSOR_RIG` independently of the command line.
A missing or conflicting rig stops startup before opening the ports. This
only checks the configuration. Check the forward sector
with a stationary target after hardware changes. Roll back with the previous
matching binary and unit, keeping the rig and calibration together.
