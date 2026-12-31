# Observe Mouse live and offline

Give a policy the scan, pose, calibration and map that were available at
one decision. The [Rust library](../crates/mouse-brain/src/lib.rs) takes
decoded measurements on a shared timeline. Use [Adding a sensor](adding-a-sensor.md)
to supply additional inputs, inspect raw windows and build a processor.
The offline commands leave the rover, model servers and agent memory alone.

For a running daemon use [`mouse perception`](moused.md#inspect-perception).
The same `Run` type owns the estimator in live, replay and simulation modes.
Use `run.point()` to borrow its current state or `run.snapshot()` to keep
that state across writes. A pinned point's `at(ms)` ages its evidence without
advancing the writer or admitting later observations.

## Compare simulation with replay

```sh
cargo run --locked -- gym brain
```

The simulator supplies four sweeps directly to the library. Independently,
the CLI packs those readings into checksummed LD19 packets, writes a
desktop v1 session in memory, and feeds it back in file order. The command
fails if the observations, map counts, 111 features, pretrained network
outputs or ranked viewpoints differ. The final line reports the comparison.

| Scan | Gap before | Age | Map epoch.revision | What changed |
| ---: | ---: | ---: | ---: | --- |
| 1 | 0 | 0 ms | 0.1 | Seed the map. |
| 2 | 0 | 0 ms | 0.1 | Turn. Read the new scan with map integration paused. |
| 4 | 1 | 40 ms | 0.2 | Skip scan 3, adjust the estimated mount, resume integration and deliver scan 4 late. |
| 5 | 0 | 0 ms | 1.1 | Clear the map and start a new coordinate frame. |

The demo uses 480 rays at 0.75° spacing. These angles round-trip exactly
through 40 packets of 12 samples each. The [native simulator test](../crates/mouse-brain/tests/observations.rs)
also checks its usual 501-ray sweeps without packet conversion. The
[session tests](../crates/mouse-cli/src/brain/tests.rs) compare the original
desktop replay, cell by cell, at each decision.

## Inspect a desktop recording

```sh
cargo run --locked -- gym brain --session work/session.ndjson --goal 0.8,0.6
cargo run --quiet --locked -- gym brain --session work/session.ndjson --ndjson > work/inputs.ndjson
```

Use a [desktop session](desktop.md) with a `meta` header. A daemon stream
or a motion trace has a different schema. To include IMU events in the
timeline, first convert the session to `mouse.observations.v1`.

```sh
cargo run --quiet --locked -- gym sensors --session work/session.ndjson --record > work/events.ndjson
cargo run --quiet --locked -- gym brain --replay work/events.ndjson --ndjson > work/replayed-inputs.ndjson
```

Omit both inputs to run the synthetic comparison. JSON parsing preserves
floating-point round trips. The last decimal of a pose in a legacy export
may change by one representable step. Keep exports private with the recording.
The reader streams one line at a time. Check the exit status before using
the output. A malformed record can leave an incomplete export.

`--goal X,Y` supplies a hypothetical point in map metres for each epoch,
defaulting to `0.8,0.6`. At zero heading, +X is right and +Y is forward.
Headings increase clockwise. A reset changes the physical meaning of those
coordinates. No recorded intent or action label is inferred.

Add `--route` to check the rover's Go To planner independently at each
usable scan. It uses the recorded pose and the LiDAR map available at that
point, with zero standoff. No live terrain, keep-outs or motion commands
are involved.

```sh
cargo run --locked -- gym brain --session work/session.ndjson --goal 0.8,0.6 --route --ndjson
```

With this flag, the extra `route` field reports `planned` or `partial` with
the chosen map goal, waypoints, length and minimum map clearance. A
`partial` path covers only the first bounded segment. Clearance measures
distance from the path centre to mapped obstacles. Allow for the body
width when interpreting it. A refusal reports `no_plan` and a reason,
including when the recording uses a different cell size from the rover's
50 mm grid. Invalid or stale scans have a null route. Omitting `--route`
keeps the original export format.

### One NDJSON row per scan

* `schema` is `mouse.polar.v1`. The file defines one run. With `--session`,
  `cursor` counts scans and resets. With `--replay` it counts all sensor
  events and resets, so consecutive laser rows may have nonconsecutive
  cursors. `seq` is the laser sequence. `missing_before`
  counts gaps after the first observed sequence. `integrated` distinguishes
  a sensor update from a map update.
* `captured_ms` uses the recorded scan timestamp. Desktop v1 lacks a separate
  arrival timestamp. For replay, `available_ms` is the largest timestamp
  encountered so far, including the current event. This is a lower bound
  on arrival time. Zero age cannot establish zero hardware latency.
* `pose`, `mount` and `goal_xy_m` explain the features. `features` holds 36
  triples of proximity, masked and missing, starting straight ahead and
  proceeding clockwise in 10° increments, followed by the relative goal's
  sine, cosine and `tanh(distance_m / 2.5)`. See the [encoder](../crates/mouse-sim/src/polar.rs).
* `nav_output` holds the [network's](../crates/mouse-sim/src/learned_nav.rs)
  two normalized outputs for forward speed and yaw rate. These predictions
  precede Reflex and have no authority to move Mouse. `candidates` gives
  geometry-ranked routes and scores. Letters only identify choices in that row.
* A flagged scan has `status = invalid`. A valid scan older than 300 ms has
  `status = stale`. Both yield null features, outputs and candidates.
  Only valid primary scans with integration enabled update the map.
  A timely scan can still have missing sectors. Preserve their flags when training.

## Use the library

The adapter owns a `Run` and supplies its clock in monotonic milliseconds.
Pass `run.snapshot()` to an observer. For a network that should see only
local features, pass `point.observe(spec)?.to_features()`. The [crate example](../crates/mouse-brain/src/lib.rs)
shows the complete call sequence.

| Call | Contract |
| --- | --- |
| `run.publish(stamp, value)` | Accept a typed payload in delivery order. A duplicate sequence, reversed clock or future capture fails before any state changes. |
| `run.receive_depth(ms, frame)` | Publish a fixed 8×8 depth frame. A damaged frame arrives as `None` and invalidates the burst. |
| `point.process(&terrain)` | Combine a [stationary depth window](live-terrain.md) with paired wheel and IMU samples and optional laser anchors. |
| `run.receive_telemetry(ms, imu, wheels)` | Publish a matched packet under two IDs, then predict the next pose using the wheel counters and gyro. |
| `run.track_scan(stamp, mount, samples, policy)` | Use the shared scan matcher and record the resulting pose and actual integration decision. |
| `run.ingest(available_ms, scan)` | Publish a primary laser sweep with a known capture time. |
| `point.report()` | Inspect the same versioned view served by the Pi. Check each input's age and validity before use. |
| `point.pose()`, `point.last_lidar_fix()` | The current pose can advance on wheels. Only an accepted laser match supplies an independent fix. |
| `run.advance_to(ms)` | Age all inputs while the event cursor stays fixed. |
| `run.events(cursor, limit)` | Read the next events. Save the final cursor or use a fresh snapshot after `Expired`. The default buffer holds 32 events. |
| `run.reset_map(ms)` | Start a new epoch, clear the map and all sensor windows and keep the source sequences. A restarted sensor needs a new run. |
| `point.latest::<T>(id)`, `point.fresh::<T>(id, max_age_ms)` | Inspect the latest reading or require a valid, recent one. |
| `point.window::<T>(id, ms)`, `point.between::<T>(id, start, end)` | Select delivered readings by inclusive capture time. Gaps and validity are visible on each row. |
| `point.process(&processor)` | Derive a typed result from this snapshot without publishing events. |
| `point.scan()`, `point.grid()` | Inspect the original decoded sweep and pinned occupancy grid. A reset leaves no current scan. |
| `point.observe(PolarV1 { goal_xy_m, max_age_ms })` | Use the capture pose and calibration. The caller chooses the age limit. `None` for the goal yields three zero goal inputs. |
| `point.candidates(policy)` | Compute geometry or nearest viewpoints from this snapshot. Callers decide whether the map is fresh enough to use. |

Snapshots share the map until the next write. Holding a snapshot keeps
that version alive even after its cursor expires. Release old snapshots
when processing long recordings. The library accepts grids up to 1,024 cells
per side with cells at least 1 mm wide. See the [brain design](brain.md)
for the wider system and planned interfaces.

## Track a sweep or replay a known pose

Use `Tracking::Rover { driving }` for a moving rover. The estimator seeds
the map from a sweep with at least 40 samples, checks every sweep during
motion or a drive command and every tenth sweep at rest. A command while
stationary can refresh an accepted fix without forcing integration. The
[tracker](../crates/mouse-sim/src/tracking.rs) applies scan matching, motion
and spin gates before updating the grid. A reset clears the scan fix and
rebases the pose, retaining gyro calibration and encoder baselines.

Use `Tracking::Session` for a session with an explicit pose prior and
an integration switch. The recorder includes the tracking policy on those
sweeps so replay runs the estimator again. For a scan whose pose and
integration decision are already known, publish a `Scan` directly. It
applies that exact decision once. This is how Desktop consumes Pi sweeps
and how historical desktop v1 sessions reproduce their original map.
