# Mouse

Mouse is a Rust robotics project for studying how a rover perceives a room,
chooses where to look and learns to navigate. Each gym poses a small question
that we can investigate in a 2D simulation and repeat with cardboard walls
and a physical rover.

The [observation API](docs/observations.md) powers live state estimation,
simulation and replay. Use [`mouse perception`](docs/moused.md#inspect-perception)
to inspect one decision point on a running daemon. The [Mouse brain
design](docs/brain.md) and [agent memory](docs/agent-memory.md) describe
how future clients can share evidence across decisions and conversations.

To [add a sensor or processor](docs/adding-a-sensor.md), start with
`cargo run --locked -- gym sensors`. It simulates a low box in front of
Mouse and lets you replay LiDAR, depth and IMU readings on one timeline.
Try `cargo run --locked -- gym sensors --terrain --scene box` to examine
the [parked terrain view](docs/live-terrain.md) used by the optional live
depth reader.

## Try One More Scan

A cardboard screen hides a spot where someone might have placed a second
panel. Mouse can take one more scan from the left or the right. Which view
will settle the question?

With a current stable Rust toolchain, run the first experiment locally.
It needs no robot, GPU or model server.

```sh
git clone https://github.com/aortez/mouse.git
cd mouse
cargo run --locked -- gym one-more-scan
```

```text
One More Scan — range and target state by station
Screen   Panel     Start               Left                Right
Left     Present   0.60 m Unknown      0.72 m Unknown      1.44 m Occupied
Left     Absent    0.60 m Unknown      0.72 m Unknown      2.16 m Clear
Right    Present   0.60 m Unknown      1.44 m Occupied     0.72 m Unknown
Right    Absent    0.60 m Unknown      2.16 m Clear        0.72 m Unknown
```

Compare the first two rows. Removing the panel changes only the right-hand
reading. The return from the back wall shows that the ray passed through the
target. The other two rays hit the screen, so the target stays unknown.

The CLI shows all outcomes for inspection. It uses Rapier 2D to cast one
ideal ray per stationary viewpoint. This checks the geometry before we give
a controller a full scan and ask it to choose a side.

[Build the cardboard layout](docs/one-more-scan.md) · [Read the project plan](docs/design.md)

## Compare a real LiDAR scan with a simulation

[Two Boxes](docs/two-boxes.md) puts two cardboard faces 30 cm and 60 cm
ahead of the scanner. Use the simulated view on its own or supply a raw
LD19 recording. Open the resulting HTML file locally to scrub through
rotations and inspect the individual returns.

```sh
cargo run --locked -- gym two-boxes
mkdir -p work
cargo run --locked -- gym two-boxes --html > work/two-boxes.html
# With your own local capture
cargo run --locked -- gym two-boxes --recording recordings/raw.bin --html > work/replay.html
```

## Build a multi-pose 2D occupancy map

[Occupancy Map](docs/occupancy-map.md) fuses simulated or recorded LD19
stations into a 5 cm log-odds grid using the front scanner offset and rear
gimbal occlusion mask, highlighting frontier cells bordering unknown space.

```sh
cargo run --locked -- gym map
cargo run --locked -- gym map --html > work/sim-map.html
# Fuse two local captures across an in-place right turn
cargo run --locked -- gym map \
  --station recordings/wall.bin@0,0,0 \
  --station recordings/right-turn.bin@0,0,86.7 \
  --html > work/fused-map.html
# Or recover station poses automatically via 2D scan-to-map alignment
cargo run --locked -- gym align \
  --station recordings/wall.bin@0,0,0 \
  --station recordings/right-turn.bin --window turn
```

## Native desktop workbench

[World Belief Workbench](docs/desktop.md) (`mouse-desktop`) opens a native
`egui` desktop app to play, scrub, or manually drive (`WASD`) through a 10 Hz
LiDAR belief timeline—including dynamic `Occupied -> Free` obstacle updates
when objects move or are removed.

```sh
cargo run --locked -p mouse-desktop
cargo run --locked -p mouse-desktop -- --mode playground --layout two-rooms --controller learned
cargo run --locked -p mouse-desktop -- --session work/session.ndjson
# Dual exploration benchmark across layouts and controllers (Scripted vs 111-float MLP)
cargo run --locked -- gym explore
cargo run --locked -- gym explore --layout two-rooms --mode drive --controller both --stops 4 --budget-m 2.4
# Sim-to-real robustness stress suite (noise, dropouts, latency, drive bias, miscalibration)
cargo run --release --locked -- gym stress --layout all --controller both
# Retrain the pure-Rust 111->32->16->2 polar navigation MLP via multi-layout DAgger
cargo run --release --locked -- gym train-nav
# Analyze recorded step_guard traces in Motion Lab
cargo run --release --locked -- gym trace work/floor-test/step*.json
cargo run --release --locked -p mouse-desktop -- --mode motion-lab
```

## Persistent rover daemon (`moused.service`)

[moused](docs/moused.md#deploy--rollback) owns sensors, the status API and
supervised motion. Choose the physical setup explicitly when deploying.
Preview the centered LiDAR and CSI camera unit without contacting a rover
with `scripts/deploy-moused.sh --print-unit --profile centered`.

## Measure a parked rover

The [motion baseline](docs/motion-baseline.md) records a 15-second, read-only
session on the Pi. Analyze wheel motion, gyro variation and timing gaps offline.

```sh
cargo run --locked -- gym motion-baseline --recording recordings/RUN/stream.ndjson
```

The [gimbal timing experiment](docs/gimbal-timing.md) measures whether
polling the camera servos delays telemetry and serial command handling.
The comparison runs offline on a separate three-phase recording.

```sh
cargo run --locked -- gym gimbal-timing --recording recordings/RUN/raw.ndjson
```

The [bench stop replay](docs/motion-baseline.md#replay-a-wheels-clear-stop)
checks when wheel motion appeared, when both speeds first read zero and
when both odometers stopped changing. It only reads a recorded log.

```sh
cargo run --locked -- gym bench-stop --recording recordings/RUN/log.ndjson
```

The [watchdog experiment](docs/watchdog.md) compares loss of wheel requests
with and without continuing serial traffic. Its synthetic tests exercise
both outcomes without a robot.

```sh
cargo test --locked -p mouse bench::watchdog
cargo run --locked -- gym watchdog --recording recordings/RUN/log.ndjson
```

## Test the motion supervisor offline

The [supervisor gym](docs/supervisor.md) runs the same Rust decision code
used on the Pi. A virtual controller releases enable, disappears, goes
silent or tries to reuse a command. Other cases interrupt sensor feedback
or hold enable indefinitely. The gym never opens a device.

```sh
cargo run --locked -- gym supervisor
cargo run --locked -- gym supervisor --json
# Review local recordings together in one offline page
mkdir -p work
cargo run --locked -- gym supervisor --recording recordings/RUN/release \
  --recording recordings/RUN/death --html > work/stops.html
# Run bounded supervised single-step moves with 2D scan-to-map alignment
cargo run --release --locked -- gym step --layout two-boxes --scenario drive-bias --steps 10
```

[Supervised single-step moves](docs/step-moves.md) extend the deadman-lease
supervisor to discrete `forward <= 0.25 m` and `pivot <= 90°` primitives with
LiDAR clearance gating and post-step pose alignment.

A flagged recording still produces a report and returns exit code 1. The
viewer shows the stop writes, reported wheel speeds and raw gyro readings.

## Rehearse a surface crossing offline

The [surface crossing example](crates/mouse-sim/examples/surface_crossing.rs)
compares straight runs on two uniform surfaces with simultaneous, left-first
and right-first crossings in both directions at 0.10 and 0.18 m/s.

```sh
cargo run --locked -p mouse-sim --example surface_crossing
mkdir -p work
cargo run --locked -p mouse-sim --example surface_crossing -- --csv > work/crossing.csv
```

Surface A transmits 100% of wheel travel and B transmits 75%. The first side
changes at 1 s and the trailing side follows immediately or 0.5 s later.
Braking starts at 3 s. These synthetic settings test the simulator. Real
surface coefficients and stopping distances still need measurements.

Each CSV row ends a 50 ms interval. Compare cumulative left and right
encoder distances with chassis position, mean speed and yaw rate. The
encoders agree even when the chassis turns. Rightward displacement and
clockwise yaw are positive. The [drivetrain model](crates/mouse-sim/src/drivetrain.rs)
also supports reduced turn response and lateral motion on rolling turns.
This example runs without a rover connection.

## Development

- [mouse-brain](crates/mouse-brain) pins read-only observations for a decision. Run `cargo run --locked -- gym brain` for the offline replay check.
- [mouse-sim](crates/mouse-sim) contains the deterministic `ExperimentRuntime`, Reflex supervisor, swept-footprint frontier planner, LD19 decoder and occupancy grid.
- [mouse](crates/mouse-cli) runs headless experiments from the command line.
- [mouse-desktop](crates/mouse-desktop) provides the interactive native GUI workbench.
- [moused](crates/moused) streams read-only live LiDAR revolutions and telemetry from the rover.
- [mouse-motion](crates/mouse-motion) contains the wheels-clear supervisor and its single-session Linux worker.

```sh
cargo fmt --all --check
cargo clippy --locked --workspace --all-targets -- -D warnings
cargo test --locked --workspace
```

Keep local experiments in `work/`, `runs/` or `recordings/`. Only publish
synthetic or reviewed examples that are safe to share.

## License

[MIT](LICENSE) © 2026 Allan Ortiz
