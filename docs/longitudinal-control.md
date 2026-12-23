# Longitudinal Control & Stopping Catalog (#11)

Straight-line motion characterization and control for `moused`'s bounded
`StepMove::Forward` primitive (`forward:DIST[@SPEED]`) and immediate global
`POST /stop`.

## Control loop & safety envelope

- **Supported straight-step range**: `0.02..=0.60 m` at `0.08..=0.20 m/s`
  (default cruise `0.16 m/s`; specify via `forward:0.30@0.12` or JSON
  `{"move":"forward:0.30","speed_mps":0.12}`). Out-of-range distances or speeds
  are rejected with HTTP `400`.
- **Gentle start**: Launches at `0.07 m/s` (above gearbox stiction) and ramps
  at `0.45 m/s²` under rate-limited gyro heading-hold PD (`kp=0.014`,
  `kd=0.0015`).
- **Precision stop**: Uses a constant-deceleration kinematic braking envelope
  `v(d) = sqrt(v_min² + 2·a·max(d - d_lag, 0))` (`a = 0.28 m/s²`,
  `v_min = 0.06 m/s`, `d_lag = 1.5 cm`) paired with a velocity-adaptive stop
  lead (`0.15 cm + 0.072 s × v_meas`, clamped to `0.45..=2.20 cm`) calibrated
  for ESP32 v7 active TB6612 short-brake coast, followed by 5-sample verified
  rest (`L == 0, R == 0` with fixed encoders).
- **Emergency stop (`POST /stop`)**: Bypasses all acceleration/deceleration
  smoothing, wakes the serial writer thread immediately over a non-blocking
  pipe, and records distinct monotonic microsecond trace timestamps:
  `stop_request` (HTTP handler receipt) → `tx` (supervisor zero command) →
  `uart_tx` (serial port write completion) → `post_rx` (verified physical rest).
- **Safety gates**: 10 Hz swept-shoulder LD19 Reflex, 200 ms ESP32 telemetry
  timeout, 300 ms ESP32 hardware watchdog, tether gate, and v7 motor-stall
  latch remain active on every run.

## Offline simulator & CLI replay

Run the deterministic offline simulator for all three cases across simulated
carpet and hard-floor surface plants:

```sh
cargo run --release --locked -- gym longitudinal --sim --catalog
cargo run --release --locked -- gym longitudinal --sim emergency-stop --json
```

Replay recorded `/motion/last-trace` JSON files (optionally with an independent
marked-tape reference `--marked-cm N`) into a catalog summary:

```sh
cargo run --release --locked -- gym longitudinal --surface carpet --catalog --trace runs/*.json
```

Every trace is cross-checked against independent 2D LiDAR scan matching
(`pre_scan_hex` → `post_scan_hex` on an unbiased 2 cm grid with zero encoder
prior weight).

## Floor verification (carpet, `moused` `0.1.0`, ESP32 `fw=v7`)

Trials were recorded on flat living-room carpet (`11.53–11.82 V`, camera
centered at `pan=0°, tilt=0°`, 0 LiDAR CRC errors, 0 ESP32 control deadline
misses).

### Before vs. after kinematic braking & velocity-adaptive stop lead

Baseline used a linear `rem_cm / 5.5` taper to `0.08 m/s` and a fixed `1.0 cm`
stop lead (`N = 19` precision-stop trials). Tuned uses the kinematic envelope
and velocity-adaptive lead (`N = 16` precision-stop trials).

| Speed | Controller | `N` | Signed Error med (range) | Max `\|Error\|` | Max Overshoot | Median Coast |
|---:|---|---:|---:|---:|---:|---:|
| `0.08 m/s` | Baseline | 4 | −0.15 cm (−0.26..+0.65) | 0.65 cm | 0.65 cm | 0.50 cm |
| `0.08 m/s` | **Tuned** | 4 | **−0.18 cm** (−0.32..+0.29) | **0.32 cm** | **0.29 cm** | **0.29 cm** |
| `0.12 m/s` | Baseline | 4 | −0.06 cm (−0.27..+0.39) | 0.39 cm | 0.39 cm | 0.59 cm |
| `0.12 m/s` | **Tuned** | 3 | **−0.11 cm** (−0.35..+0.09) | **0.35 cm** | **0.10 cm** | **0.57 cm** |
| `0.16 m/s` | Baseline | 7 | +0.00 cm (−0.20..+0.64) | 0.64 cm | 0.66 cm | 0.70 cm |
| `0.16 m/s` | **Tuned** | 5 | **−0.07 cm** (−0.31..+0.12) | **0.31 cm** | **0.12 cm** | **0.38 cm** |
| `0.20 m/s` | Baseline | 4 | +0.58 cm (+0.14..+0.93) | 0.93 cm | 0.93 cm | 1.00 cm |
| `0.20 m/s` | **Tuned** | 4 | **+0.05 cm** (−0.18..+0.24) | **0.24 cm** | **0.24 cm** | **0.43 cm** |

### Measured catalog (tuned `moused` + mid-cruise `POST /stop`)

#### 1. Gentle start (carpet, `N = 16` launches from rest, `0` aborted)

| Dist | Speed | `N` | Sustained Motion (min/med/max) | L/R Breakaway Asym (med/max) | Init Yaw (min/med/max) | Peak Accel (med) | Worst Run |
|---:|---:|---:|---:|---:|---:|---:|---|
| 10 cm | `0.08` | 2 | 157 / 162 / 167 ms | 22 / 43 ms | +0.28 / +0.57 / +0.86° | 0.26 m/s² | `pstop-10cm-0.08-r2` (167 ms) |
| 10 cm | `0.16` | 2 | 139 / 157 / 174 ms | 3 / 5 ms | −0.10 / −0.01 / +0.09° | 0.93 m/s² | `pstop-10cm-0.16-r2` (174 ms) |
| 20 cm | `0.08` | 2 | 89 / 96 / 103 ms | 86 / 117 ms | −0.35 / −0.12 / +0.10° | 1.01 m/s² | `pstop-20cm-0.08-r1` (103 ms) |
| 20 cm | `0.12` | 2 | 90 / 133 / 176 ms | 80 / 160 ms | +0.25 / +0.30 / +0.35° | 0.82 m/s² | `pstop-20cm-0.12-r1` (176 ms) |
| 20 cm | `0.16` | 2 | 96 / 105 / 114 ms | 80 / 108 ms | −0.54 / +0.24 / +1.02° | 0.92 m/s² | `pstop-20cm-0.16-r1` (114 ms) |
| 20 cm | `0.20` | 2 | 59 / 64 / 69 ms | 78 / 136 ms | +0.11 / +0.99 / +1.86° | 0.73 m/s² | `pstop-20cm-0.20-r1` (69 ms) |
| 30 cm | `0.12` | 1 | 119 ms | 95 ms | +2.52° | 0.90 m/s² | `pstop-30cm-0.12-r1` (119 ms) |
| 30 cm | `0.16` | 1 | 118 ms | 49 ms | 0.00° | 0.73 m/s² | `pstop-30cm-0.16-r1` (118 ms) |
| 30 cm | `0.20` | 2 | 74 / 85 / 96 ms | 108 / 109 ms | −0.52 / +0.87 / +2.25° | 0.83 m/s² | `pstop-30cm-0.20-r2` (96 ms) |

Across all carpet launches, the right wheel typically breaks away earlier than
the left wheel (median `R − L = −31 ms`, worst `−141 ms` in baseline runs),
while heading-hold keeps initial heading within `−0.54°..+2.52°`.

#### 2. Precision stop (carpet, `N = 16`, `0` aborted)

| Dist | Speed | `N` | Signed Error (min/med/max) | Overshoot (max) | Coast (med) | Settle (med) | LiDAR Error (med) | Worst Run |
|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 10 cm | `0.08` | 2 | −0.27 / −0.19 / −0.10 cm | 0.00 cm | 0.34 cm | 186 ms | −0.50 cm | `pstop-10cm-0.08-r2` (−0.27 cm) |
| 10 cm | `0.16` | 2 | −0.10 / −0.07 / −0.04 cm | 0.00 cm | 0.64 cm | 157 ms | −1.00 cm | `pstop-10cm-0.16-r2` (−0.10 cm) |
| 20 cm | `0.08` | 2 | −0.32 / −0.02 / +0.29 cm | 0.29 cm | 0.28 cm | 129 ms | −1.25 cm | `pstop-20cm-0.08-r2` (−0.32 cm) |
| 20 cm | `0.12` | 2 | −0.35 / −0.23 / −0.11 cm | 0.00 cm | 0.58 cm | 184 ms | −2.00 cm | `pstop-20cm-0.12-r1` (−0.35 cm) |
| 20 cm | `0.16` | 2 | −0.31 / −0.10 / +0.12 cm | 0.12 cm | 0.38 cm | 152 ms | −1.00 cm | `pstop-20cm-0.16-r2` (−0.31 cm) |
| 20 cm | `0.20` | 2 | −0.18 / +0.01 / +0.19 cm | 0.19 cm | 0.43 cm | 175 ms | −0.25 cm | `pstop-20cm-0.20-r1` (+0.19 cm) |
| 30 cm | `0.12` | 1 | +0.09 cm | 0.10 cm | 0.28 cm | 199 ms | −1.50 cm | `pstop-30cm-0.12-r1` (+0.09 cm) |
| 30 cm | `0.16` | 1 | −0.07 cm | 0.00 cm | 0.33 cm | 103 ms | −1.00 cm | `pstop-30cm-0.16-r1` (−0.07 cm) |
| 30 cm | `0.20` | 2 | −0.09 / +0.08 / +0.24 cm | 0.24 cm | 0.46 cm | 177 ms | −1.75 cm | `pstop-30cm-0.20-r2` (+0.24 cm) |

#### 3. Emergency stop (`POST /stop` mid-cruise on clear 0.40 m carpet lane, `N = 7`, `0` aborted)

All 7 emergency stops fired well ahead of normal deceleration
(`triggered_before_normal_decel = true`), emitted **0** non-zero wheel commands
after `stop_request`, and verified `smoothing_delayed_estop = false`.

| Req Speed | Meas Entry | `N` | `req → cmd` | `req → uart` (min/med/max) | `req → rest` (med) | Stop Distance (min/med/max) | Worst Run |
|---:|---:|---:|---:|---:|---:|---:|---|
| `0.12 m/s` | 0.11–0.13 m/s | 3 | 0.00 ms | 0.05 / 0.07 / 0.08 ms | 202 ms | 0.74 / 1.13 / 1.40 cm | `estop-40cm-0.12-r1` (1.40 cm) |
| `0.16 m/s` | 0.15–0.16 m/s | 2 | 0.00 ms | 0.04 / 0.05 / 0.05 ms | 250 ms | 1.06 / 1.16 / 1.26 cm | `estop-40cm-0.16-r2` (1.26 cm) |
| `0.20 m/s` | 0.18 m/s | 2 | 0.00 ms | 0.06 / 0.06 / 0.06 ms | 274 ms | 1.37 / 1.40 / 1.43 cm | `estop-40cm-0.20-r1` (1.43 cm) |

### Aborted runs & untested / unsupported matrix

- **Aborted straight trials**: `0` during both the 25-trial baseline and 17-trial
  tuned runs.
- **Aborted turnaround pivots**: Two separate in-place turnaround pivots
  triggered ESP32 v7 right-side motor-stall protection (`stalls_total`
  incremented safely, motion halted and latched HTTP `409` until operator
  inspection and `POST /stop`): once when an early baseline shuttle script
  drifted against a box, and once on open carpet at `11.53 V` after 17
  consecutive trials during a `pivot:45` turnaround.
- **Marked `unknown` (unmeasured on hardware)**:
  - `emergency-stop` at `0.08 m/s` on carpet.
  - All `gentle-start`, `precision-stop`, and `emergency-stop` combinations on
    `hard-floor` (`0.08`, `0.12`, `0.16`, `0.20 m/s`). Offline simulation models
    longer active-brake coast on hard floor (`~1.9 cm` at `0.20 m/s`), pending
    physical hardwood trials.
- **Marked `unsupported` (rejected with HTTP `400`)**:
  - Straight speeds below `0.08 m/s` (e.g. `0.04 m/s`) or above `0.20 m/s`
    (e.g. `0.25 m/s`), and straight steps beyond `0.60 m`.
