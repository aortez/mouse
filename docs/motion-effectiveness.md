# Continuous Motion Effectiveness Monitoring (#19)

`moused` runs a deterministic motion effectiveness monitor alongside
`MotionSupervisor` on the Raspberry Pi so local control can detect sustained
discrepancies between requested motion and actual wheel, gyro, effort, and
LiDAR/SLAM progress — even when the host or LLM is offline.

## Staged Architecture

1. **Observe (`mouse_sim::effectiveness::Monitor` + `moused::effectiveness::EffectivenessTracker`)**
   - Evaluates a continuous **500 ms** trailing window on every telemetry frame
     during active `Step` (driving phase) and `Drive` maneuvers.
   - Compares commanded left/right speeds against raw `0.12 mm` encoder ticks,
     commanded/encoder differential turn rate against calibrated boxcar gyro Z,
     straight-line wheel travel against fresh LiDAR/SLAM fixes (`<= 175 ms` old),
     ESP32 motor PWM effort (`pl`/`pr`), and commanded steering reversal rate.
   - Requires **250 ms** of consecutive persistence after the initial 500 ms
     window (`>= 750 ms` sustained discrepancy) before confirming an event,
     eliminating transient carpet/turn blips.
   - Evaluates progress along the **active maneuver** (per-wheel travel, yaw
     rate, and local translation), never assuming distance to the final goal
     decreases monotonically (preserving self-crossing figure-8s, orbits,
     pivots, and planned reversals).
   - Treats missing, stale, or corrupted telemetry/gyro/SLAM evidence as
     `unknown` and resets the window across gaps (`> 125 ms` ESP32 clock gap or
     `> 200 ms` host gap).
   - Under `--effectiveness-mode observe` (`EffectivenessPolicy::ObserveOnly`),
     the monitor emits all structured events while leaving the motor command
     stream byte-for-byte unchanged.

2. **Protect (`--effectiveness-mode protect`, default `EffectivenessPolicy::ProtectValidated`)**
   - Routes **only empirically validated, high-confidence persistent faults**
     through `MotionSupervisor`'s existing stop and verified-rest settle path
     with `StopReason::MotionFault`, preserving the reason through settling.
   - **Currently allowed to trigger protective stops:**
     - `no_encoder_progress` (`>= 500 ms` zero-tick window + `>= 250 ms`
       persistence while commanded `>= 0.020 m/s` in a consistent direction).
   - **Kept strictly observational (until validated across additional surfaces):**
     - `weak_turn`, `low_translation`, `unexpected_yaw`, `oscillating_yaw`,
       `oscillatory_steering`, and `high_effort`.
   - **Latch & no auto-resume:** A protective `MotionFault` revokes any active
     path lease, cancels pending automatic obstacle replanning, retains the
     triggering `EffectivenessEvent` in `motion.motion_fault`, and rejects new
     `/step`, `/waypoint`, `/path` (`append`/`splice`/`renew`), and `/drive`
     requests with HTTP `409 Conflict` until an explicit stationary `POST /stop`
     acknowledges and clears the latch.
   - All existing Reflex, freshness, ESP32 watchdog, v7 `motor_stall`, tether,
     and battery guards remain active.

3. **Inform (Local API, Stream, Trace, Metrics)**
   - Every confirmed `EffectivenessEvent` includes: `id`, `step_id`, `maneuver`,
     `kind`, `affected_side`, `severity`, `action`, `onset_ms`, `detected_ms`,
     `confirmed_ms`, `last_seen_ms`, `duration_ms`, `detection_delay_ms`,
     `estimated_displacement_cm` + `displacement_source` (`lidar_slam`,
     `encoders`, or `unavailable`), full measured-vs-expected `evidence`,
     explicit `possible_causes` (keeping ambiguous physical causes visible),
     `sensor_freshness`, `outcome`, and human-readable `detail`.
   - Surfaced via `GET /motion`, `GET /status`, `GET /motion/last-trace`
     (`effectiveness_events` + `"kind": "effectiveness"` trace entries), live
     `StreamEvent::Effectiveness` on `:7420`, `mouse status`, and Prometheus
     `/metrics` (`mouse_motion_fault_latched`,
     `mouse_motion_effectiveness_events_total`).

## Thresholds & Validation Evidence

### Default Parameters

| Parameter | Value | Rationale |
|---|---:|---|
| `WINDOW_MS` | `500 ms` | Trailing continuity window over fresh ESP32 samples (`<= 125 ms` ESP32 gap, `<= 200 ms` host gap) |
| `DEFAULT_PERSIST_MS` | `250 ms` | Eliminates sub-200 ms / single-packet blips seen on completed v5 mirror laps while preserving `> 1.6 s` lead time on trial 14 |
| `DEFAULT_EFFECTIVE_TRACK_M` | `0.28 m` | Matches `MotionSupervisor` rolling effective track prior |
| `ROLL_MPS` (driven side threshold) | `0.020 m/s` | Catches `0.025 m/s` inner-wheel minimum (`INNER_WHEEL_ROLL_MIN_MPS`) while ignoring intentionally stationary (`0.000 m/s`) or sub-creep inside wheels |
| `MIN_SPLIT_MPS` / `MIN_RESPONSE` (`weak_turn`) | `0.15 m/s` / `0.25` | Flags `< 25%` of encoder-predicted yaw rate during sustained forward rolling turns |
| `HIGH_PWM` (`high_effort`) | `220 / 255` | Sustained near-saturated bridge effort across the full window |
| `MAX_FIX_AGE_MS` (`low_translation`) | `175 ms` | Requires fresh LiDAR/SLAM pose fixes at both window endpoints; stale/missing fixes report `unknown` |
| `STEERING_OSC` (`oscillatory_steering`) | `>= 4` reversals (`\|L-R\| >= 0.06 m/s`) in `1500 ms` | Detects rapid steering chatter without tripping on smooth figure-8 lobe transitions |

### Simulation Suite (`mouse gym effectiveness --sim`)

Run offline against `mouse_sim::drivetrain` (`DriveModel`, `Contact`, `TurnGrip`)
and `moused::effectiveness::EffectivenessTracker` (17/17 passing, `0` missed
events, `0` false alarms under both `observe` and `protect`):

| Case | Category | Surface | Detected | Latency (ms) | Disp (cm) | Action (`protect`) |
|---|---|---|---|---:|---:|---|
| Frozen left encoder | fault | carpet | `no_encoder_progress(left)` | 750 | 9.00 | `protective_stop` |
| Stalled left side | fault | carpet | `no_encoder_progress(left)` | 750 | 4.48 | `protective_stop` |
| Both sides blocked | fault | carpet | `no_encoder_progress(both)` | 750 | 0.00 | `protective_stop` |
| Wheel spin (low chassis motion) | fault | low-grip | `low_translation` | 650 | 0.39 | `observe` |
| Understeer (low turn grip) | fault | low-grip | `weak_turn` | 650 | 1.93 | `observe` |
| Unintended rotation | fault | asymmetric | `unexpected_yaw` | 650 | 7.76 | `observe` |
| Oscillating chassis yaw | fault | carpet | `oscillating_yaw` | 550 | 6.60 | `observe` |
| Oscillatory steering commands | fault | carpet | `oscillatory_steering` | 600 | 7.50 | `observe` |
| Sustained high motor effort | fault | rug-lip | `high_effort(right)` | 750 | 9.00 | `observe` |
| Stale / missing position fix | degraded | carpet | `unknown` (0 faults) | — | — | — |
| Healthy controls (7 cases: start/brake, stationary inside wheel, slow inside wheel, pivot, reversal, staggered surface crossing, self-crossing figure-8) | control | carpet / hard-floor | `none` | — | — | — |

### Held-Out Recorded Floor Trials (29 Captures)

Replayed offline through `mouse gym effectiveness --replay` with `track=0.28 m`
and `persist=250 ms`:

- **v6 `14_watch_nominal` (trial 14, `duration_limit`):**
  - Detected `no_encoder_progress(left)` — onset `19.296 s`, first window
    `19.814 s`, confirmed `20.120 s` (**`824 ms`** onset-to-confirmation delay),
    estimated chassis displacement **`9.94 cm`** (`lidar_slam`), **`+1606 ms`
    before** the first opposing corrective pivot command at `21.726 s`.
  - Reported ambiguous causes: `["stalled_drive_side", "frozen_encoder", "zero_bridge_effort"]`.
  - Action: `protective_stop`.
- **v6 `12_watch_mirror` (mirrored trial 12 control, `target_reached`):**
  - `0` events, `0` false alarms.
- **v7 `10_mirror` (`duration_limit`):**
  - Detected `weak_turn` (`846 ms` delay, `6.1 cm` `lidar_slam` displacement) → `observe`.
- **v5 `01_b_baseline` (`duration_limit`, rug-edge stall):**
  - Early observational `high_effort(left)` at `21.086 s` (`0.41 cm` displacement),
    followed 417 ms later by `no_encoder_progress(left)` at `21.503 s` (`830 ms`
    delay, `1.00 cm` `lidar_slam` displacement, `causes=["stalled_drive_side",
    "frozen_encoder", "saturated_bridge_effort"]`) → `protective_stop`.
- **All 15 completed healthy drives (`target_reached`)** across v5/v6/v7 nominal,
  mirrored, narrow, short-arc, and S-turn courses (including `v5 17_mirror` and
  `v5 18_mirror`, whose brief `< 200 ms` blips are filtered by the `250 ms`
  persistence gate): **`0 / 15` false alarms** (`0` protective stops, `0`
  observational warnings).
- **Pre-fix rug-edge `duration_limit` / `obstacle_veto` diagnostic runs**
  (`03_b`, `04_b`, `05_b`, `08_b`, `09_b`, `10_b`, `12_b`): flagged observational
  `weak_turn` only (zero unwanted protective stops), confirming why `weak_turn`
  stays observational until further surface-crossing validation (#18).

## CLI Usage

```sh
# Run the 17-case fault-injection and healthy-control simulation suite
cargo run --locked -- gym effectiveness --sim

# Replay recorded capture directories or last_trace.json files
cargo run --locked -- gym effectiveness --replay PATH_TO_TRIAL_DIR [--policy observe|protect] [--json]
```
