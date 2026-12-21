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

## Firmware root cause

Comparing the `T=1001` schema (`ax..mz`, `odl`/`odr` in cm, integer centivolt
`v`) against Waveshare's published repositories identifies the base controller
as the `ugv_base_ros` (`ROS_Driver`) firmware family rather than
`ugv_base_general`. Two firmware defects combine to produce both the ~100 ms
telemetry stalls and the stationary gyro spikes whenever `module = 2` is active:

1. **Half-duplex TX echo & bus collisions (`T=1005` + 100 ms timeouts):**
   The ST3215 pan/tilt servos share a single-wire half-duplex 1 Mbaud UART
   (`S_RXD`/`S_TXD`). In Waveshare's bundled `SCServo/SCSerial.cpp`
   (`waveshareteam/ugv_base_general#4`), `SCSerial::wFlushSCS()` has an empty
   body, so `SCS::Read()` consumes the `0xFF 0xFF` header of the ESP32's own
   8-byte TX echo ahead of the servo's 21-byte reply. Checksum validation fails
   fast (~2.8 ms) while the trailing reply bytes are still on the wire; the
   unthrottled next `st.FeedBack()` poll in `getGimbalFeedback()` collides on
   the shared wire, suppresses the servo reply, and blocks `SCSerial::readSCS()`
   for the full `IOTimeOut = 100 ms` per servo.
2. **ICM-20948 DMP FIFO overflow (stationary IMU word shift):**
   `ROS_Driver.ino:setup()` enables ~110 DMP packets/s into the ICM-20948
   hardware FIFO, while `loop()` calls `myICM.readDMPdataFromFIFO()` once per
   pass. Under `module = 0` (`loop()` > 500 Hz) the FIFO stays drained; under
   `module = 2` (`loop()` slowed to ~5.7 Hz by servo timeouts) the FIFO
   overflows mid-packet, shifting magnetometer readings and DMP header bitmaps
   (`0x1010 = 4112`, `0x0440 = 1088`, `0xE000 = -8192`) into `az`, `gx`, `gy`,
   and `gz`.

Additionally, `movtion_module.h` computes wheel speed from per-loop encoder
deltas (~2 ms in `module = 0`), giving `π × 0.08 m / 2100 / 0.002 s ≈ 0.05984 m/s`
per single Hall tick (`0.12 mm`), and leaves the PID integral state unreset
across stops (`waveshareteam/ugv_base_ros#10/#11`).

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
