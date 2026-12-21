# Supervised Single-Step Moves (`StepSupervisor`)

Before attempting continuous autonomous driving on real hardware, Mouse can
execute **bounded single-step primitives** — one discrete move at a time,
followed by a stationary settle scan and 2D scan-to-map pose alignment.

## Bounded primitives

`mouse_motion::step::StepSupervisor` authorizes only two explicit move shapes
(no arbitrary velocity streaming and no blind reverse into the rear gimbal
occlusion zone):

- **`forward:DIST`** — `0.02..=0.25 m` straight ahead at fixed `0.10 m/s`.
  Requires fresh LiDAR (`< 300 ms`) with unobstructed swept-corridor forward
  clearance (`>= 0.26 m` plus braking margin) both before arming and on every
  tick while moving.
- **`pivot:DEG`** — `|DEG|` in `5°..=90°` in place (`±0.10 m/s` opposite wheel
  speeds, positive = clockwise right).

Every single step runs as its own isolated session:

1. **Quiet preflight:** `>= 7` stationary ESP32 `T=1001` reports over `>= 350 ms`
   with fixed odometers, `>= 3` IMU axis changes, battery in `10.50–12.80 V`,
   and (for `forward`) fresh clear LiDAR.
2. **Deadman hold lease:** `Arm` followed by `Hold` prompts every `50 ms` with
   `90 ms` reply limit and `125 ms` lease expiry. Any release, disconnect,
   expired lease, stale feedback (`125 ms`), frozen IMU (`300 ms`), stale LiDAR
   (`300 ms`), or obstacle entry terminates the session immediately.
3. **Closed-loop completion + hard cap:** Stops cleanly (`TargetReached`) as
   soon as the wheel odometer arc reaches the requested step, or unconditionally
   at `nominal_ms + 350 ms` (`<= 3,200 ms`), whichever happens first.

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

Physical floor execution stays gated until the wheels-clear stand check from
[docs/supervisor.md](supervisor.md) is resolved.
