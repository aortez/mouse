# Adding a sensor or processor

Start with [the working example](../crates/mouse-brain/examples/add_sensor.rs).
It adds a left motor temperature sensor and a rolling mean entirely in the
consumer. It records three readings, registers a decoder, replays them and
checks that both runs yield **25, 26, 27 °C**.

```sh
cargo run --locked -p mouse-brain --example add_sensor
```

## Pick the smallest change

| What you want to add | Where to start |
| --- | --- |
| A second device measuring the same thing | Publish the existing payload under a new sensor ID with its own frame and calibration. |
| A new measurement | Define a [`Payload`](../crates/mouse-brain/src/channel.rs) in your experiment. Put decoding, clock conversion and I/O in the source adapter. |
| A derived feature or model input | Implement [`Processor`](../crates/mouse-brain/src/processing.rs) over a read-only `Snapshot`. Multiple processors can use the same reading. |
| A new recording source | Follow the [simulation](../crates/mouse-cli/src/sensors/simulation.rs) or [parked import](../crates/mouse-cli/src/sensors/capture.rs). Both feed one `Run` and call the observer after each change. |
| A live input on the Pi | Decode it in [the daemon](../crates/moused/src/daemon.rs) and publish through [the rover's run](../crates/moused/src/world.rs). Use [the shared estimator](../crates/mouse-brain/src/perception.rs) for rules that update pose or the grid. |
| A type everyone should be able to replay in the CLI | Add the shared [payload](../crates/mouse-brain/src/sensors.rs), its decoder in [`Registry::default`](../crates/mouse-brain/src/recording.rs) and a [CLI view](../crates/mouse-cli/src/sensors.rs) if needed. |

The adapter owns the mutable run. Give callers a snapshot, or only
the result of a processor if a policy needs a restricted view. The library
does no device discovery, scheduling, actuation or persistent agent memory.

## Publish a reading

1. Define a serializable owned Rust type. Give it a unique, versioned
   `SCHEMA`, explicit units and a `validate` method for shapes, ranges and
   finite values. Use a representation that round-trips through JSON.
   Change the schema when the meaning or representation changes.
2. Create a `Stamp` for the device. Choose a stable ID such as `left_motor`,
   name the physical frame and identify the calibration. Include any
   parameters needed for replay in the payload. The depth frame carries its
   mount so a later recalibration cannot alter an earlier projection.
3. Call `run.publish(stamp, value)?` in delivery order. A second motor uses
   `right_motor` with its own sequence, even if both use `Temperature`.
   Keep the type fixed per ID. The primary IDs `lidar`, `imu`, `wheels`
   and `pose` have defined types. Only valid `lidar` sweeps with integration
   enabled update the occupancy grid.

Use monotonic milliseconds in the run clock. `Stamp::new` assumes synchronous
capture. For a delayed reading, pass its capture time and set `available_ms`
to when the adapter could first use it. Keep device ticks separately.
Availability must never decrease. Capture time must never decrease **within
one ID** and cannot follow availability. If only receipt is known, use that
time for both and set `Timing::Receipt` or `Timing::EstimatedReceipt`.
Leave `uncertainty_ms` unknown unless measured.

Sequences must increase per device. The first establishes the baseline,
then `missing_before` counts skipped sequence numbers. A known bad reading
can still carry a well-formed payload with `valid = false`. It supersedes
the old success. Malformed input fails before changing the run. A map
reset clears all windows and keeps the sequence counters. Start a new run
if a device restarts its counter. For live ESP32 feedback use
`run.receive_telemetry(ms, imu, wheels)`. Both readings share a host packet
sequence, with the optional hardware sequence on `Wheels::device_seq`.
A gap in the hardware sequence is distinct from a gap in the host journal.

## Compute a view

The [temperature example](../crates/mouse-brain/examples/add_sensor.rs)
requires a valid reading within 100 ms and averages the available samples
from the last 500 ms. It rejects gaps inside the window and changes to
frame, calibration or timing. Choose those rules explicitly for each view.

* `latest` includes invalid and stale readings. `fresh` applies the validity
  flag and age limit to that same reading.
* `window` ends at decision time. `between` selects an earlier interval.
  Both include their endpoints and see only data delivered by this cursor.
  An empty interval gives `Unavailable`. Evicted data gives `Expired`.
* By default the journal holds 32 events and each device separately keeps
  32 readings, across up to 64 device IDs per run. Size `Config::history_len`
  for the fastest sensor and the longest window, including delivery delay.
  Release snapshots as you go. Holding one pins its history and map.

For a worked two-sensor example, `DepthWithImu` ends the IMU window at
the depth capture time. In the demo, a frame captured at 125 ms arrives
at 160 ms. The packet at 150 ms is already in the run, but it describes
later motion. The last eligible packet is the one at 100 ms.

## Record once and try several views

```sh
mkdir -p work
cargo run --locked -- gym sensors
cargo run --quiet --locked -- gym sensors --record > work/events.ndjson
cargo run --quiet --locked -- gym sensors --replay work/events.ndjson --ndjson > work/views.ndjson
cargo run --locked -- gym brain --replay work/events.ndjson
```

The synthetic scene has a 7 cm box below the laser. Expect six LiDAR
sweeps, eleven IMU packets, four depth frames and one sequence gap.
`--record` writes the **inputs**. `--ndjson` writes derived views, one
per event. [The polar exporter](observations.md) produces a separate
111-feature vector per usable primary laser scan.

* Depth views contain an 8×8 grid of `xyz_mm` points, right, forward and
  up from the scanner axis at nominal floor level. Axial depths of zero
  or at least 4,000 mm give null points. [The mount](../crates/mouse-sim/src/tof.rs)
  uses provisional angles. Points include floors and walls. They have no
  tilt correction or obstacle classification.
* The CLI accepts depth up to 150 ms old. It pairs it with up to 250 ms of
  IMU data ending within 100 ms of capture. Look for `imu_unavailable`
  when alignment fails. The depth view remains usable independently.
  Gyro Z is a clockwise-positive sample mean in degrees per second before
  bias correction. Acceleration stays in raw counts.

### Recording contract

Use `Recorder::new(writer, &run)` and call `flush_run(&run)` before the
journal rolls over, after any quiet clock advance you want to preserve,
and at the end. The NDJSON header has schema `mouse.observations.v1` and
the run config. Indexed `sample` rows carry a stamp, payload schema and
value. A tracked sweep also carries its `tracking` policy. Indexed
`reset` rows start a map epoch. An `advance` row changes
decision time while keeping the cursor fixed.

Register your own decoder with `registry.register::<Temperature>()?`
on a default registry. `registry.replay(reader, visit)` validates the
input and calls the observer after every row following the header. Check
the cursor if you want one result per event. Unknown schemas, skipped
event indices and expired recorder cursors fail explicitly. Discard
partial output on failure.

The built-in payloads cover decoded scans, IMU and wheel readings, pose corrections, depth frames,
acoustic feature frames (`mouse.acoustic.features.v1`) and `MediaRef`. JPEG references
carry a relative filename. WAV references also specify a start frame, frame
count, sample rate and channel count. Keep assets beside the recording. Replay
never opens them. Keep the original source files, including any raw packets,
for later reprocessing.

### Import existing recordings

* `gym sensors --session FILE` reads [desktop v1](../crates/mouse-cli/src/sensors/desktop.rs)
  in file order. The highest
  time seen so far gives a lower bound on availability. IMU data includes
  gyro Z and any recorded X/Y pair, acceleration and device time. Where
  hardware sequences are absent, ordinal numbering cannot reveal loss.
* `gym sensors --capture DIR` loads a short parked recording with
  `stream.ndjson`, `tof.ndjson` and optionally `photos.json`. It assumes
  a fixed pose and requires stationary wheel feedback. It merges daemon
  receipt times with rounded-up depth and photo receipt estimates.
  Ties process depth first, then photos, then daemon events. This estimates
  order across files. Actual exposure times remain unknown. Both IMU and
  wheel readings are published from each validated packet. The
  [terrain processor](live-terrain.md) shows how to use them for
  a cross-sensor stationary window.
* `gym sensors --acoustic DIR` imports a `mouse.acoustic.recording.v1`
  trial directory (`manifest.json`, `audio.wav`, `telemetry.ndjson`) in the
  `pi_clock_monotonic` clock domain (with a daemon epoch, audio start time,
  and at least one complete 1024-sample frame on or after the epoch) into one
  `Run` with `history_len = 256`. It merges non-overlapping 1024-sample Hann
  STFT `AcousticFeatures` frames (`mouse.acoustic.features.v1`), a raw PCM
  `MediaRef::Wav` asset reference (truncated to the aligned prefix on
  positioned loss once cutoff arrival is known, or omitted if unpositioned or
  unbounded), and separate IMU and unposed LiDAR (`integrate_map = false`)
  streams in Pi monotonic receipt order. `AcousticWithImu` joins acoustic and
  IMU observations strictly causally while LiDAR stays an independent stream;
  channel selection calibrates from the initial window only; recovered chunk
  delays bound frame availability; and ties publish acoustic frames first while
  preserving daemon event order.

## Before sharing a change

Run the example and the [library](../crates/mouse-brain/tests) and
[CLI tests](../crates/mouse-cli/tests/sensors.rs). Use synthetic fixtures.
Check direct versus replayed outputs, missing and invalid readings, delays,
reset boundaries and an unrelated sensor that must stay unchanged.

```sh
cargo test --locked -p mouse-brain
cargo test --locked -p mouse --test sensors
```
