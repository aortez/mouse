# Does gimbal polling delay the rover controller?

Measure the same parked rover with gimbal polling on, temporarily disabled,
then restored. The final phase checks whether the original behavior returns.
Serial echoes let us measure command handling without moving the wheels.

## Analyze a recording offline

```sh
cargo run --locked -- gym gimbal-timing --recording recordings/RUN/raw.ndjson
cargo run --locked -- gym gimbal-timing --recording recordings/RUN/raw.ndjson --json
```

The input is the Pi timing log described below. For a standard read-only
`moused` capture use [motion-baseline](motion-baseline.md) instead.

Each phase excludes its first 1.5 seconds from the timing summaries. Speed
and odometer checks cover the entire recording, including transitions.
The analyzer rejects out-of-order phases, unexpected angle fields after
settling, missing wheel fields and motion reported during the experiment.

- **Wheel reports** use arrival times of complete `T=1001` messages. Rates
  count intervals divided by elapsed time. Check the maximum gap as well.
- **Servo errors** count failed feedback messages (`T=1005`, status 0).
  With module 0, polling stops and the ESP32 omits pan and tilt.
- **Gyro Z** gives the raw range, median and median absolute deviation.
  A tight distribution at rest does not establish scale, sign or yaw accuracy.
  The [IMU change counts](motion-baseline.md#interpret-the-result) check for
  repeated nine-axis readings within each settled phase.
- **UART echo** measures elapsed Pi time between writing a numbered
  non-motion message and receiving its complete echo. The analyzer matches
  replies by ID and reports the matched and sent counts separately. Timings
  include serial transmission in both directions. They cannot establish
  wheel stopping time, stopping distance or watchdog behavior.

## Using module 0

With polling disabled we verified manual `T=133` pan and tilt by comparing
camera frames at opposite positions and after returning to center. The
controller omits both measured angles in this mode. Treat the last commanded
angles as requests only. Leave **Steady** off. In the
[reference loop](https://github.com/waveshareteam/ugv_base_ros/blob/2e7df97c331ff63e1481afb34feec52014a3632a/ROS_Driver/ROS_Driver.ino#L89-L92)
stabilization runs with the module 2 feedback code. Some
[`T=141` paths](https://github.com/waveshareteam/ugv_base_ros/blob/2e7df97c331ff63e1481afb34feec52014a3632a/ROS_Driver/gimbal_module.h#L178-L198)
still request servo feedback directly.

For a rover already using module 0, run the read-only
[parked baseline](motion-baseline.md) to check telemetry and IMU changes.
The three-phase recorder below expects to start in module 2 and ends in
module 2. Its preflight rejects missing angles before changing settings.

## Record on the Pi

This separate diagnostic script **writes temporary settings**. The ordinary
`moused` reader and desktop remain read-only. Use a stationary RaspRover
with the stock app controlling the UART, gimbal module 2 selected, echo off
and stabilization off. Close live sessions and browser controls. Leave
the rover parked throughout. Video and controls pause for about 42 seconds.

The [reference command definitions](https://github.com/waveshareteam/ugv_base_ros/blob/2e7df97c331ff63e1481afb34feec52014a3632a/ROS_Driver/json_cmd.h#L104-L142)
use `T=4` for the runtime module and `T=143` for UART echo. Verify those
meanings for a different controller. The script sends only those commands.
It restores module 2 and echo off, checks the angle fields and verifies
that the stock app responds. A separate Pi process attempts recovery if
the recorder exits prematurely. Check the service before using the controls
after any failed run.

```sh
umask 077
mkdir -p recordings
run=$(mktemp -d recordings/gimbal-timing-XXXXXX)
ssh -4 -T user@rover-host 'python3 - --parked' \
  < scripts/record-gimbal-timing.py > "$run/raw.ndjson" &&
  cargo run --locked -- gym gimbal-timing --recording "$run/raw.ndjson"
```

The Pi sends 24 probes in each 12-second measurement window on an identical
irregular schedule. Reapplying echo mode provides a numbered command without
issuing a drive or servo position request. In the
[reference firmware](https://github.com/waveshareteam/ugv_base_ros/blob/2e7df97c331ff63e1481afb34feec52014a3632a/ROS_Driver/uart_ctrl.h#L503-L523)
echo happens just before dispatch. The
[main loop](https://github.com/waveshareteam/ugv_base_ros/blob/2e7df97c331ff63e1481afb34feec52014a3632a/ROS_Driver/ROS_Driver.ino#L344-L379)
also processes the gimbal, wheel control, feedback and heartbeat. A stalled
gimbal read could delay the next pass through that loop.

## Log format

Each NDJSON line contains monotonic microseconds `us`, a `kind` and a string
`raw`. The three `phase` markers are `original`, `without_gimbal` and
`restored`. Optional checks add `preflight` before and `reset`, `verified`
after. The `rx` and `tx` records preserve serial lines. Negative probe IDs
belong to setup and teardown. A final `end` record contains `app resumed`.
Keep the raw file intact and store generated summaries alongside it.
