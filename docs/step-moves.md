# Supervised Single-Step Moves (`StepSupervisor`)

Before attempting continuous autonomous driving on real hardware, Mouse can
execute **bounded single-step primitives** — one discrete move at a time,
followed by a stationary settle scan and 2D scan-to-map pose alignment.

## Bounded primitives

`mouse_motion::step::StepSupervisor` authorizes only two explicit move shapes
(no arbitrary velocity streaming and no blind reverse into the rear gimbal
occlusion zone):

- **`forward:DIST`** — `0.02..=0.25 m` straight ahead launching cleanly at
  `0.16 m/s` cruise (above low-speed gearbox stiction), with critically-damped
  PD gyro heading-hold trim (`±0.14 m/s`, clamped to `[0.01, 0.21] m/s` so a
  leading wheel pauses while a lagging side unwinds), and smooth final
  deceleration taper to `0.10 m/s`. Requires fresh LiDAR (`< 300 ms`) with
  unobstructed swept-corridor forward clearance (`>= 0.26 m` plus braking
  margin) both before arming and on every tick while moving.
- **`pivot:DEG`** — `|DEG|` in `5°..=90°` in place launching cleanly at
  `±0.15 m/s`, smoothly tapering over the final `28°` down to `±0.08 m/s`, and
  stopping closed-loop on calibrated ICM-20948 gyro Z (`-16.384 LSB/(°/s)` with
  per-step stationary bias removal and velocity-predictive coast lead
  `1.5° + 0.12 s × |ω|`; positive = clockwise right).

Every single step runs as its own isolated session:

1. **Quiet preflight:** `>= 7` stationary ESP32 `T=1001` reports over `>= 350 ms`
   with fixed odometers, `>= 3` IMU axis changes (averaging stationary `gz`
   bias), battery in `10.50–12.80 V`, and (for `forward`) fresh clear LiDAR.
2. **Deadman hold lease:** `Arm` followed by `Hold` prompts every `50 ms` with
   `90 ms` reply limit and `125 ms` lease expiry. Any release, disconnect,
   expired lease, stale feedback (`125 ms`), frozen IMU (`300 ms`), stale LiDAR
   (`300 ms`), or obstacle entry terminates the session immediately.
3. **Closed-loop completion + hard cap:** Stops cleanly (`TargetReached`) as
   soon as the gyro-integrated angle (for `pivot`, with `1.25×` skid-steer
   encoder fallback) or odometer arc (for `forward`) reaches the requested step,
   or unconditionally at `nominal_ms + 900 ms` (`<= 3,500 ms`), whichever
   happens first.

## Offline closed-loop gym (without ground-truth pose)

`mouse gym step` exercises `StepSupervisor` in simulation with 1 cm quantized
wheel odometers, wheel bias/slip (`--scenario drive-bias`), and 2D scan-to-map
alignment after each step (building the occupancy map strictly from Mouse's own
aligned belief pose):

```sh
# Autonomous single-step exploration under 10% wheel asymmetry & slip
cargo run --release --locked -- gym step --layout two-boxes --scenario drive-bias --steps 10

# Compare against odometry-only mapping (--no-align)
cargo run --release --locked -- gym step --layout two-boxes --scenario drive-bias --steps 10 --no-align

# Execute an explicit step sequence
cargo run --release --locked -- gym step --move pivot:85 --move forward:0.20 --move forward:0.20
```

Physical floor moves execute through `scripts/step_guard.py --live --enable-motors`
(either directly over SSH or from the armed **Live Rover** toolbar in
`mouse-desktop`), keeping every move gated by the `300 ms` ESP32 watchdog,
`125 ms` deadman lease, `<= 0.215 m/s` wheel cap, live 10 Hz LD19 Reflex, and
post-stop verified rest (`5` consecutive zero-speed, fixed-odometer reports
before capturing the stationary post-step scan).

Analyze recorded step traces offline (comparing breakaway asymmetry, coast,
settle time, gyro heading, and 2D LiDAR ground truth):

```sh
cargo run --release --locked -- gym trace work/floor-test/step*.json
cargo run --release --locked -p mouse-desktop -- --mode motion-lab
```
