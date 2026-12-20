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

The analyzer exits with 0 for quiet wheel samples, 1 for observed wheel speed
or odometer changes and 2 for unusable input. It rejects mock replay, older
telemetry without the source line, and mixed sessions. Exit 0 by itself says
nothing about missing intervals, chassis movement by hand or stopping ability.

The next experiment is a separate supervised wheels-clear stop test. Leave
floor measurements of acceleration, braking and slip until stopping has been
verified under loss of control as well as a normal stop.
