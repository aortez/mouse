# Front depth and terrain

Mouse can inspect the floor and low obstacles in front of its fixed
DFRobot VL53L7CX. The [terrain processor](../crates/mouse-brain/src/terrain.rs)
reads a single snapshot. The daemon and offline CLI call it on demand.
Reading terrain has no effect on pose, occupancy, landmarks, motion or
Reflex. A level reading does **not** establish a safe path.

## Quick parked depth check

Park all four wheels on a flat, clear patch with at least 50 cm of the same
surface ahead. Use the fixed ToF window as the origin for distances. Running
the check without scene measurements uses the average of the carpet and
hardwood range corrections. It needs no reference box.

```sh
mouse depth-check HOST --wake
mouse depth-check HOST --wake --scene-cm 52,1,34 --save check.ndjson
mouse depth-check --replay check.ndjson --scene-cm 52,1,34 --json
```

The optional scene argument is the carpet length, positive drop and hardwood
length in centimetres. The example places a broad upright face 86 cm ahead.
The scene selects the carpet correction and excludes the edge from the fit.
It also checks the backstop distance against the two sensors separately.
The drop is supplied by the operator. Only the count of candidate zones in
the hardwood interval is reported. A return near the base of the box cannot
establish the height of the hardwood.

The CLI reads `/status` and `/terrain`. Only `--wake` permits waking a
sleeping rover. The usual standby timer applies. There are no camera,
gimbal, wheel or configuration commands. `--save` creates a new private
file of terrain responses. `--replay` also accepts the terrain NDJSON from
`mouse gym sensors --capture DIR --terrain --ndjson`. It works offline.

### Interpreting the result

- The check uses three non-overlapping, nine-frame observations accepted by
  the existing parked estimator. Overlapping windows and unavailable polls
  add no votes. Missing rows, a short recording or a missing reference face
  in a measured scene yield `insufficient`.
- Floor error is the median absolute vertical residual after the per-zone
  floor correction, using the **saved** pitch. Rows 5 and 7 estimate effective
  pitch relative to the floor at the saved sensor height and roll. Row 6
  tests that estimate independently. Each row needs at least five stable
  zones including support on both sides. Chassis tilt, floor slope and a
  shifted bracket can all affect this estimate.
- A near low or raised return, a median or held-out error over 10 mm, a
  90th percentile error over 15 mm, a pitch change over 1.5° or a spread
  over 1° across windows calls for a recheck. For a measured scene the
  permitted backstop deviations are 40 mm from the reference and 30 mm
  between instruments. These are provisional diagnostic tolerances.
- Inspect `floor_check` in JSON for `consistent`, `recheck` or
  `insufficient`. A successful command means the report was produced.
  The check assumes level ground even if IMU tilt is unavailable. It
  never updates the calibration or grants clearance for motion.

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

For recordings with two observed gravity magnitudes, the [parked IMU study](imu-study.md)
compares alignments and replays a bounded telemetry flight recorder offline.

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

## Follow a low obstacle across views

The offline [tracker](../crates/mouse-brain/src/terrain/tracks.rs)
keeps the position of a low surface when Mouse turns away or a change
of viewpoint leaves just one depth zone on it. Try the eight simulated
stations, then compare a parked recording with its journal replay.

```sh
cargo run --quiet --locked -- gym sensors --tracks --ndjson \
  | jq -c 'select(.window.cursor == .cursor) | .tracks[] |
      [.id, .state, .evidence, .hits, .age_ms, .beyond_windows]'
mouse gym sensors --capture TEST --tracks --calibration imu.json --ndjson
mouse gym sensors --replay events.ndjson --tracks --calibration imu.json --ndjson
```

The demo sees a box, turns right, loses depth and returns to a single
stable zone. That zone requests a recheck. The next full sighting updates
the original ID. Three separate views of the floor after removal retire
it. The demo supplies poses and synthetic sensor readings, with no
object labels in the observer input.

Use the same IMU calibration as the recording. A parked capture has
its own origin. To follow a track across positions, replay **one** run
with poses in a common frame. Each accepted burst needs a valid primary
sweep with a pose or an explicit map correction during the burst. The
tracker trusts that registration. A sweep alone cannot certify its accuracy.
The API accepts one run per instance and clears all IDs on a map reset.
It never writes the navigation grid or supplies motion authorization.

```rust
let mut tracker = mouse_brain::terrain::tracks::Tracker::new(run.point(), alignment);
// After each event delivered to the run
let updated = tracker.advance(run.point())?;
let report = tracker.report(run.point())?;
```

The `mouse.low_obstacles.v1` report describes the final decision unless
`--ndjson` requests every depth delivery and reset. `window` identifies
the last accepted burst and its pose source cursor. Its cursor equals
the report cursor only when the current event contributed a new vote.
A non-null `unavailable` explains a veto or stale input. Old tracks may
still be present. Inspect `state`, `evidence` and `age_ms` together.

* `observed` requires a recent hit. `remembered` keeps a prior hit during
  a turn or a loss of coverage. `recheck` marks a nearby isolated return,
  conflicting evidence or ten seconds without a hit. An isolated return
  within 45 mm of a prior support point cannot create, move or refresh a track.
* `center_mm` is the mean sampled surface position in the map frame,
  right, forward and nominal height. `body_mm` is right and forward from
  the current chassis pivot. These describe the visible face. The tracker
  has no measurement of the hidden extent. `last_hit_support` is the fraction
  of frames supporting the weakest zone in the last hit, not a probability
  that the object is still there.
* `retired` keeps a historical ID. A later sighting starts a new one.
  Removal requires three consecutive disjoint windows. Every stored
  support point must project into a measurable zone, spanning at least
  two zones in total. They need repeated plausible depth at least 60 mm
  beyond the old surface and nearby floor support consistent with gravity.
  An outage or incompatible observation breaks the streak. Age, a laser
  return over the box and a single clear-looking frame cannot erase it.
  Retirement never establishes clearance.

The [association code](../crates/mouse-sim/src/spatial_memory.rs)
uses the same nine-frame parked checks and 650 mm forward range as the
terrain summary. Only connected low patches qualify. If gravity places
an entire candidate within or below the floor band, the burst is withheld.
Raw evidence is still available via `--terrain`. Nearest compatible
patches match once per window within 90 mm horizontally and 80 mm
vertically. Nearby objects can be confused, and registration drift can
split one object across IDs. The offline limit is 128 IDs per epoch,
including retired ones. An update exceeding it is withheld. After 256
distinct support points on one track, further points can extend its
bounds but `support_truncated` prevents retirement. There is no persistence
between runs and no connection to agent memory.

## Choose a second look in simulation

When a low box disappears, two of its five stored points can land on
unreliable depth cells. Repeating the same view keeps the track open.
Compare four parked viewpoints and inspect the three votes for each.

```sh
mkdir -p work
cargo run --release --locked -- gym sensors --recheck --trials 128 --html > work/recheck.html
mouse gym sensors --recheck --seed 3000 --trials 128 | jq '.search.selected, (.results[] | {world, action, first, turned_again, total})'
```

Open the HTML locally. Select **Stay put** and **Chosen view** to see
where the gold cells move on the 8×8 depth grid. **Inspect retry** shows
an inconclusive placement when one is available. **Show adjustment**
reveals the second observation and its new votes. Omit `--html` for
`mouse.recheck.v1` JSON. The default is 16 trials from seed zero.

1. Each branch starts with the same five-zone sighting and an ambiguous
   follow-up 12 seconds later. Before generating test scenes,
   [the scorer](../crates/mouse-sim/src/spatial_memory/recheck.rs) projects
   the stored patch at 1,885 poses from 0–140 mm forward and −16° to +16°.
   The exposed floor would need to support a removal vote under both carpet
   and hardwood models. Only rows 5–7 have calibrated floor returns.
2. Eligible poses compete on coverage across 125 nearby placements. Ties
   favor less travel and rotation. A forecast contributes zero votes.
   The simulation compares staying put, turning alone, advancing alone and
   the selected combination. Here the combination moves the two uncertain
   points from row 4 to row 5.
3. The simulator casts rays into bare carpet, bare hardwood or a scene
   with the 70 mm box still present. A fourth scene loses all depth.
   Row 4 floor returns alternate between missing and implausibly far.
   The observer sees sensor readings and the achieved pose. It applies
   the usual removal rule across three disjoint nine-frame windows.
   Unresolved trials get three more windows. Only the selected policy
   may request a further turn of up to 6° after inconclusive evidence.
   Missing depth and partial removal votes keep the same pose.

Use `--trials 1` for the nominal pose or up to 128 for a batch. Subsequent
placements vary by up to 5 mm per axis and 1° in heading. The branches
share seeds for paired comparisons. The experiment assumes accurate
registration, level floors and a fixed sensor mount. It compares parked
poses without simulating travel between them. A coarse overlap check
rejects poses near remembered patches. Neither a prediction nor a retired
track establishes a clear route. This command has no robot connection.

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
* The laser plane is about 150 mm above the nominal floor on the centered
  rig and 165 mm on the original rig. At least three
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
for 97 mm wheelbase and 129.9 mm track. Mouse's fixed ToF window
is 98 mm ahead of the pivot and 130 mm above the floor. It is 95 mm ahead
of the centered scanner and 40 mm ahead of the original scanner. See the
[paired mount settings](moused.md#scanner-and-fixed-depth-geometry).
