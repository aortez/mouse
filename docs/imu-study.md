# Parked IMU study

Compare two calibration hypotheses on a saved Sensor Lab capture. The
[detector and recorder](../crates/mouse-brain/src/terrain/profiles.rs)
are shared by the offline commands and the optional daemon recorder. The
offline commands do not open devices or connect to Mouse. Neither path
changes the active calibration or grants permission to move.

## Inputs

Use two independently collected sets of the [three stationary
references](live-terrain.md#fit-a-local-imu-alignment) for the same device and
mount. Each set consists of a level pose, front tires raised and left tires
raised. Group the two sets by the observed gravity magnitude. These are
empirical profiles. They need not correspond to discrete IMU hardware modes.
Keep the original references, the high readings and all raw recordings private.

The JSON input has four fields.

| Field | Meaning |
| --- | --- |
| `schema` | `mouse.imu.study.v1` |
| `reference` | Original three poses, in the format from `--calibrate-terrain` |
| `high` | Three more poses measured in the higher cluster |
| `high_offset_counts` | Three previously estimated offsets in native X, Y, Z counts |

Build a study file from local inputs. The offset file is a JSON array of
three numbers. Use `[0,0,0]` as a control to check that both branches agree.
Fit any nonzero offsets independently of the scenes used to evaluate them.
The loader rechecks each three-pose alignment, including the fit after offset
subtraction, and rejects overlapping level profiles.

```sh
umask 077
jq -n --slurpfile r reference.json --slurpfile h high.json --slurpfile b offset.json \
  '{schema:"mouse.imu.study.v1",reference:$r[0],high:$h[0],high_offset_counts:$b[0]}' > study.json

cargo run --quiet --locked -- gym sensors --imu-study study.json --capture CAPTURE > study.ndjson
jq -c '[.decision_ms,.status.profile,.raw_low,.direction.low_above_band,.withheld]' study.ndjson
```

## Reading a comparison

The [parked importer](../crates/mouse-cli/src/sensors/capture.rs) checks
the entire recording for motion and corrupt data before interpreting it as
one station. The detector sees original v7 telemetry only as it arrives.
Motor outputs, stall flags and optional register probes are absent from
the generic observation journal, so a capture directory is required. A
depth receipt tied with telemetry is processed first.

Each `mouse.imu.comparison.v1` line describes one depth receipt. Keep the
startup rows in coverage counts. Overlapping nine-frame windows are
correlated. An entire recording is one physical placement.

* `baseline` uses only the original alignment and the existing terrain
  processor. The detector cannot suppress this comparison.
* `direction` uses the higher profile's measured gravity magnitude and axes
  directly when matched. `offset` first subtracts the supplied three counts
  from the **vectors** of both the high reference poses and the observation.
  It recomputes relative scatter and fits the axes separately. Both retain
  the original alignment for the reference profile.
* `withheld` explains why the experimental projections were skipped. A
  populated projection with null tilt carries its own error. Absence of
  evidence must never count as a negative detection.
* `raw_low` and `raw_raised` preserve the original clusters. For a valid tilt,
  `low_above_band` and `low_below_band` count those same raw low zones above
  +20 mm or below −20 mm after rotation, before surface bias correction.
  Subtract both from `raw_low` to count low samples inside the floor band.
  Check `finding` and `near` separately. A wall may dominate the full view.
  A patch inside the floor band is **not** a clearance decision.

## Matching a profile

Each trial starts unconfirmed. The detector needs two consecutive,
disjoint windows of 24 stationary v7 reports, each spanning at least one
second on the ESP32. A window requires changing, finite sensor readings
with RMS scatter at most 2% of the mean magnitude. All gyro components
must remain within 49 counts of zero. Wheel speeds, PWM and stall flags
must be zero, and encoder counts must hold. The original parked terrain
checks still apply independently.

A match requires a mean magnitude within 1.5% of its reference and more
than 3% from the competing one. The high family must agree both before
and after offset subtraction. Available register probes must corroborate
the classification. Two quiet windows more than 3% from all predictions
give `outside`, which supplies no tilt. Gray areas are left unclassified.
These thresholds are experimental. A quiet accelerometer alone cannot
establish level ground.

Motion, missing inputs, an interrupted device sequence, a restarted clock,
a receipt reversal or a gap above 150 ms breaks confirmation. Consecutive
packets may share a host receipt time. Reported magnitude is for the most
recent completed window. A new inconsistent sample can withdraw a match
before the next window ends. The detector also checks the actual gravity
window associated with each depth burst.

## Replay a flight recorder

```sh
cargo run --quiet --locked -- gym sensors --imu-flight study.json CAPTURE/stream.ndjson > clips.ndjson
jq -c '{changes,history_limited,truncated,count:(.records|length)}' clips.ndjson
```

One stream per invocation. Only telemetry enters the recorder. A change
between confirmed profiles or the first confirmed outside reading starts
a clip. A uniform known profile produces no clips. The trigger timestamp
is confirmation time. The physical change may have occurred earlier,
including during motion, missing data or a reboot. `previous_seen_ms`
identifies the last observation of the prior match. It never holds a
calibration valid across such a gap.

A `mouse.imu.flight.v1` clip requests 30 seconds before the trigger and
60 seconds after it on the host receipt clock. It preserves the raw packet,
including optional diagnostics only when sent by firmware. More changes
in the same minute are marked without extending the clip. Check
`history_limited`, `truncated`, packet sequences and individual status fields.
The recorder limits history to 1,024 packets and a clip to 3,072. A missing
packet body or one over 2,048 bytes becomes null and breaks the match.
A host time reversal closes any active clip and starts a new stream.
Ending the file early returns a partial clip.

## Collect a transition on the Pi

The [daemon](moused.md) recorder is off by default. To enable it, append
`--imu-flight STUDY DIR` to the **existing** daemon command. Use an absolute
path to the private study JSON described above and a trusted local directory
writable by the service user. Use just one daemon per UART. No changes to
the service unit, active terrain alignment or firmware are required by the
offline tools.

The option requires Unix, a live daemon with UART telemetry and a regular
study file of at most 64 KiB. An invalid study stops startup before device
workers open. A storage failure leaves the daemon running. The observer
uses the existing parsed telemetry stream, including during idle standby.
It has no camera, USB or motion dependencies and adds no stream clients.
It never changes the calibration used by navigation or Reflex.

The hub copies at most 2,048 bytes per packet into a 128-entry queue.
A separate worker runs the same detector as offline replay and handles all
clip writes. If the queue fills, the hub discards incoming recorder samples.
The worker marks the gap with a null packet at the next accepted receipt,
then requires two fresh quiet windows. A null packet also marks incomplete
coverage in the lead-in or post-trigger interval. The UART parser may reject
malformed reports before this point. Check device sequences as well.

`GET /status` includes `imu_flight` only when enabled. The counters reset
at daemon startup.

| Field | Meaning |
| --- | --- |
| `processed_total` | Telemetry packets the worker has consumed |
| `dropped_total` | Packets rejected by the queue, including a stopped worker |
| `missing_raw_total` | Incoming packets with missing or oversized bodies |
| `pending` | A trigger is awaiting the end of the recording window |
| `saved_total` | Clips written successfully during this process |
| `storage_errors_total` | Failed directory checks or clip writes |

The daemon keeps private files in `DIR/imu-flight-v1/` (mode 0700). Use a
dedicated directory. It reserves `.pending` while writing, then atomically
renames it into one of eight slots, `clip-00.json` through `clip-07.json`
(mode 0600). It replaces the oldest clip by modification time when full,
including across restarts. Each file is limited to 4 MiB, for at most
32 MiB of saved clips and 4 MiB in progress. A write that exceeds the
limit fails before replacement. Storage errors are counted and logged.
There is no retry of a lost clip. An orderly shutdown allows up to one
second for draining and saving a partial clip after hardware shutdown.

The saved JSON has the same clip fields as offline replay plus the
daemon's `started_unix_s` and cumulative `dropped_total` through the clip.
Read the local files directly. Keep raw telemetry private.

```sh
jq -c '{started_unix_s,changes,history_limited,truncated,dropped_total,packets:(.records|length)}' \
  "$DIR"/imu-flight-v1/clip-*.json
```

A confirmed change brackets an interval to investigate. Check for motion,
restarts, missing reports and register readings in that interval before
drawing conclusions about the accelerometer.
