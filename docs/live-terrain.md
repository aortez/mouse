# Front depth and terrain

Mouse can inspect the floor and low obstacles in front of its fixed
DFRobot VL53L7CX. The [terrain processor](../crates/mouse-brain/src/terrain.rs)
reads a single snapshot. The daemon and offline CLI call it on demand.
Reading terrain has no effect on pose, occupancy, landmarks, motion or
Reflex. A level reading does **not** establish a safe path.

## Try it without hardware

Run these commands from the repository root. Each scene samples one
parked pose with synthetic wheel feedback, IMU and depth. The simulated
IMU has a known alignment. The estimator receives no scene labels,
material names or ground truth. There is no synthetic laser in this example.

```sh
cargo run --locked -- gym sensors --terrain --scene box | jq .summary
cargo run --locked -- gym sensors --terrain --scene edge | jq .summary
cargo run --locked -- gym sensors --terrain --scene crossing --position 35 | jq .summary
cargo run --locked -- gym sensors --terrain --scene drop | jq .summary
```

The box is 70 mm tall with its front face 300 mm from the window. It
produces six low zones. The lateral edge rises 10 mm on the left. This
seed estimates about 7 mm. A drop returns missing support. A missing
reading can also mean poor reflectance, range limits or sensor failure.

Try `carpet`, `hardwood`, `edge`, `crossing`, `descent`, `diagonal`,
`diagonal-down`, `slope`, `step`, `box`, `box-beyond`, `diagonal-box`
or `drop`. Crossing positions are one-based, 10 mm apart. Wheel support
is a geometric estimate. The experiment does not model traction.

## Fit a local IMU alignment

Use three stationary capture directories from the same mounting and
IMU configuration, each with `tof.ndjson` and `stream.ndjson` as described
in [the capture importer](adding-a-sensor.md). Use at least two seconds
of undisturbed measurements in each pose.

1. Put all four wheels on level ground.
2. Raise both front wheels on a stable surface, rear wheels still on the ground.
3. Raise both left wheels, keeping both right wheels on the ground.

The fit uses gravity directions and requires 2–15° of tilt at each raised
pose. It checks sign, separation of the axes, magnitude, variation and
packet coverage. A separate diagonal or rear-up pose can check the result.
Keep the reference file and recordings private.

```sh
mouse gym sensors --calibrate-terrain LEVEL FRONT_UP LEFT_UP > imu.json
mouse gym sensors --capture TEST --terrain --calibration imu.json | jq .summary
mouse gym sensors --capture TEST --record > events.ndjson
mouse gym sensors --replay events.ndjson --terrain --calibration imu.json --ndjson \
  | jq -c .summary
```

Without `--ndjson` the CLI inspects the final decision point. With it, each
depth receipt gets its own view, including startup and failures. Use the
same IMU reference file for direct and replay comparisons. Ordinary parked
imports now publish both IMU and wheels. Older journals without wheel
feedback still replay, but cannot establish a parked terrain window.

## Enable a live reader

The default is off. On Linux add `--tof auto --terrain-calibration FILE`
to the existing daemon configuration, with the file available locally on
the Pi. Use only one owner of the depth port. Stop any independent capture
reader first. Auto-selection requires exactly one Pico bridge under
`/dev/serial/by-id`. To select among several, pass the full
`usb-Raspberry_Pi_Pico_…-if00` by-id path instead of `auto`. Check that the
bridge belongs to the forward sensor. USB ID `2e8a:000a` identifies the
bridge family. The reader uses 115200 baud and waits for rows y0 through
y7 in order. It retries after a disconnect. Replay mode rejects live depth.

* `mouse perception HOST` prints a summary. `--json` includes the optional
  `terrain` field of `GET /perception` alongside sensor ages.
* `GET /terrain` returns `mouse.terrain.v1` with a cursor, frame stamp,
  latest raw grid, summary and detailed observation. Separate requests
  may see different cursors. The TCP v1 scan stream is unchanged.
* Inspect `summary.state` first. When unavailable, read `reason` and expect
  a null observation. The raw frame may be stale. An invalid frame has
  a stamp but no usable depth payload. With no alignment or unreliable
  gravity, `finding` is `untrusted_tilt`. The nominal obstacle samples
  remain available and no transition band is emitted.

## Interpret the evidence

A burst requires nine consecutive frames from the fixed mount with 1–100 ms
spacing, the last at most 150 ms old. Wheel and IMU packets must match,
with unchanged ticks, zero wheel speeds, quiet gyro and at most 150 ms
between receipts. Motion arriving after the depth window can veto the
result. It cannot influence the tilt fit. A motion command in progress
also vetoes the daemon view. Serial timestamps measure receipt time.
Physical acquisition latency is unknown.

The tilt estimator uses up to 500 ms of preceding IMU timestamps to
align the ESP32 clock. This keeps two samples received together during
map updates distinct when the device clock supports it. Only samples in
the depth window contribute acceleration. Missing or evicted history
leaves the estimator to align from the burst alone. A delayed or missing
packet can still invalidate a result.

The nearest three rows provide 24 candidate floor zones. Each requires
at least five returns and 70% support within 30 mm of the median. A pooled
[per-zone correction](../crates/mouse-sim/src/tof/returns.rs) near the
floor uses the first 42 frames of two clear-floor runs after removal of
the protective film. Recheck these offsets after a mount or sensor change.

* `low` and `raised` count raw clustered zones within 650 mm forward.
  Height classification describes the sampled points, not the object's
  maximum height. `nearest_low_mm` is the nearest such low return by
  horizontal range. Local map points are right, forward, up in mm from
  the floor below the ToF window. The nearest point and the cluster
  center can be at different distances.
* The laser plane is 165 mm above the nominal floor. At least three
  compatible sweeps in the window can anchor a tall surface. A distant
  wall cannot erase a low object. Missing laser support leaves depth
  evidence unanchored.
* Tilt-corrected cells and transition bands use the chassis pivot as
  their horizontal origin. Positive `delta_mm` means higher on the left
  for lateral and oblique edges, or higher farther ahead for transverse
  changes. A slope can look like a step. Tilt and bias disagreements keep
  raw obstacle evidence visible.

The [stock geometry](../crates/mouse-sim/src/terrain.rs) uses the
[RaspRover PT dimensions](https://www.waveshare.com/rasprover.htm) and
[PT model](https://files.waveshare.com/wiki/RaspRover/RaspRover_PT_PI4B_AI_Kit_step.zip)
for 97 mm wheelbase and 129.9 mm track. Mouse's ToF window is 40 mm
ahead of the scanner, 98 mm ahead of the pivot and 130 mm above the floor.
