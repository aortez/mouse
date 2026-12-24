# Observe Mouse offline

Give a policy the scan, pose, calibration and map that were available at
one decision. The [Rust library](../crates/mouse-brain/src/lib.rs) takes
decoded measurements. The CLI supplies either a synthetic experiment or
a desktop session. Neither mode opens a rover connection, sends commands,
calls a model server or stores agent memories.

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
or a motion trace has a different schema. Omit `--session` to export the
synthetic comparison instead. Keep the export private with the recording.
The reader streams one line at a time. Check the exit status before using
the output. A malformed record can leave an incomplete export.

`--goal X,Y` supplies a hypothetical point in map metres for each epoch,
defaulting to `0.8,0.6`. At zero heading, +X is right and +Y is forward.
Headings increase clockwise. A reset changes the physical meaning of those
coordinates. No recorded intent or action label is inferred.

### One NDJSON row per scan

* `schema` is `mouse.polar.v1`. The file defines one run. `cursor` counts
  applied scans and resets. `seq` is the laser sequence. `missing_before`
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
* Above 300 ms the CLI emits `status = stale` with null features, outputs
  and candidates. This age check applies to the offline prediction. A timely
  scan can still have missing sectors. Preserve their flags when training.

## Use the library

The adapter owns a `Run` and supplies its clock in monotonic milliseconds.
Pass `run.snapshot()` to an observer. For a network that should see only
local features, pass `point.observe(spec)?.to_features()`. The [crate example](../crates/mouse-brain/src/lib.rs)
shows the complete call sequence.

| Call | Contract |
| --- | --- |
| `run.ingest(available_ms, scan)` | Accept one complete sweep in increasing sequence order. A duplicate, reversed clock or future capture fails before any state changes. |
| `run.advance_to(ms)` | Let a scan age while input is quiet. |
| `run.events(cursor, limit)` | Read the next events. Save the final cursor or use a fresh snapshot after `Expired`. The default buffer holds 32 events. |
| `run.reset_map(ms)` | Start a new epoch, discard the current sweep and keep the source sequence. A restarted sensor needs a new run. |
| `point.scan()`, `point.grid()` | Inspect the original decoded sweep and pinned occupancy grid. A reset leaves no current scan. |
| `point.observe(PolarV1 { goal_xy_m, max_age_ms })` | Use the capture pose and calibration. The caller chooses the age limit. `None` for the goal yields three zero goal inputs. |
| `point.candidates(policy)` | Compute geometry or nearest viewpoints from this snapshot. Callers decide whether the map is fresh enough to use. |

Snapshots share the map until the next write. Holding a snapshot keeps
that version alive even after its cursor expires. Release old snapshots
when processing long recordings. The library accepts grids up to 1,024 cells
per side with cells at least 1 mm wide. See the [brain design](brain.md)
for the wider system and planned interfaces.
