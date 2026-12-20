# Parked motion baseline

A stationary recording tells us how often we can observe the wheels and how
much the gyro varies while the rover is still. Repeat this check across boots
before using the gyro for heading or fitting a drive model.

## Record for 15 seconds

Park Mouse, leave the gimbal alone, release the controls and close other live
sessions. The video and browser controls will pause briefly. The host needs
SSH access, the Rust `aarch64-unknown-linux-musl` target and the
`aarch64-linux-gnu-gcc` linker.

```sh
scripts/record-baseline.sh user@rover-host
```

The script runs a temporary build of `moused` on the Pi. Both serial devices
are opened read-only. The Pi times the capture and writes to a local file so
an SSH stall cannot prolong the recording. The script checks the stock
service PID and HTTP response before and after capture. It leaves any
installed daemon in place.

Each run gets a private directory under `recordings/`. Keep the NDJSON and
checksums local. The stream includes raw LiDAR packets and the original
ESP32 line for each accepted telemetry sample. Incomplete feedback is
skipped, so inspect the timing gaps. The report can be regenerated offline.

```sh
cargo run --locked -- gym motion-baseline --recording recordings/RUN/stream.ndjson
cargo run --locked -- gym motion-baseline --recording recordings/RUN/stream.ndjson --json
```

## Interpret the result

- **Timing** uses arrival times on the Pi. Rate is the number of intervals
  divided by the elapsed time. Samples read together can share a timestamp.
  A long gap identifies an interval with missing observations. The CRC count
  is cumulative through the final LiDAR scan.
- **Servo feedback** errors (`T=1005`, `status=0`) have their own timestamps
  and counts by servo ID. They do not count as fresh wheel samples. Older
  recordings may omit these messages entirely.
- **Wheels** should show zero speed and no change in either odometer. The
  report uses the full range for each wheel to catch movement that cancels
  out. The units follow the current decoder and still need a measured run.
- **Gyro Z** stays in raw units. Median absolute deviation (MAD) describes
  typical variation. Check the extremes too. A few bad readings can dominate
  integrated heading even when the median is stable.
- **IMU** compares all nine raw accelerometer, gyro and magnetometer values
  between adjacent reports. A missing axis breaks the run. The report counts
  complete samples, changes and the longest run of identical samples. A few
  repeats can happen when telemetry is faster than the sensor. In one trial
  all nine values stayed identical for 192 reports at 19.63 Hz. Treat a
  frozen window as unusable for heading even if the message rate looks good.

The analyzer exits with 0 for quiet wheel samples, 1 for observed wheel speed
or odometer changes and 2 for unusable input. It rejects mock replay, older
telemetry without the source line, and mixed sessions. Exit 0 by itself says
nothing about missing intervals, chassis movement by hand or stopping ability.

## Replay a wheels-clear stop

This offline check reads the Pi's log of one supervised forward pulse with
the wheels clear. It never connects to a rover or writes a command.

```sh
cargo run --locked -- gym bench-stop --recording recordings/RUN/log.ndjson
cargo run --locked -- gym bench-stop --recording recordings/RUN/log.ndjson --json
```

Each NDJSON row has a monotonic `at_ms`, a `kind` of `tx` or `rx`, and a
string `raw` containing the serial JSON line. The parser allows an initial
partial receive line and module 0/2 selection outside the pulse. It requires
one equal positive left/right `T=1` write followed by an explicit zero.
The first such zero defines the stop time. Backup writes in a separate log
are outside this analysis.

The check requires at least five pre-pulse wheel samples, all quiet with
fixed odometers. Each side must report positive speed during the pulse.
The last five or more reports after the stop must show zero speeds and
unchanged odometers. Exit codes are 0 for a match, 1 for incomplete evidence
and 2 for invalid input. Servo errors are counted separately. The largest
feedback gap includes the interval from the last pre-pulse report onward.

| Pi observation | Polling on | Polling off |
| --- | ---: | ---: |
| First motion after pulse start | 551 ms | 86 ms |
| First zero speeds after stop write | 1,364 ms | 193 ms |
| Start of final quiet run after stop write | 1,364 ms | 244 ms |
| Consecutive quiet reports at end | 3 | 38 |
| Largest feedback gap | 233 ms | 56 ms |
| Feedback check | Incomplete | Passed |

These are two individual trials with a nominal 350 ms pulse. In the second
trial the left odometer advanced one more count after the first zero-speed
report. UART arrival times cannot establish mechanical stopping time or
which stop write took effect. Wheel rotation in air gives no measurement
of floor travel. Measure wheel motion independently and verify stopping on
lost control before starting floor trials.
