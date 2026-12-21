# Does Mouse stop when wheel requests cease?

The [explicit stop experiment](motion-baseline.md#replay-a-wheels-clear-stop)
measures feedback after a zero command. Here the useful evidence must arrive
**before the first zero command**, including any intervention by the backup
process.

## Run offline

```sh
cargo test --locked -p mouse bench::watchdog
cargo run --locked -- gym watchdog --recording recordings/RUN/log.ndjson
cargo run --locked -- gym watchdog --recording recordings/RUN/log.ndjson --json
```

The tests generate two synthetic traces. In the first, only wheel requests
refresh the timer. In the second, each diagnostic message also refreshes
it. The second trace must fail even though an explicit backup command
eventually stops the wheels. The CLI only reads recordings.

## What the two trials compare

The bench plan uses a secured rover with all wheels clear, an operator at the
power switch, no competing controls and a Pi-local backup process. Neither
the timing nor the backup depends on the SSH connection. The two trials use
one equal forward wheel request each, with a requested timeout of 300 ms.

| Trial | Serial writes after the wheel request and before any stop |
| --- | --- |
| Silence | None |
| Traffic | 15 numbered non-motion echo requests spaced 50 ms apart |

The analysis uses Pi monotonic timestamps. Each side must report forward
speed before the requested timeout. Once the timer has had time to expire,
both speeds must reach zero and both odometers must stay fixed for at least
five reports spanning at least 150 ms before any explicit stop. The check
also requires quiet samples before the pulse and after the stop writes.
A feedback gap of 125 ms or longer invalidates a trial. The traffic trial
requires all 15 matching echoes before the first stop write. A quiet tail
after an intervention cannot rescue a failed trial.

Exit 0 means the recorded feedback meets the criteria, 1 means insufficient
evidence, and 2 means the file cannot be used as a complete paired trial.
Check the raw log separately after an aborted trial. Any actual recovery
action takes priority over collecting a complete recording.

## First wheels-clear results

Both runs used module 0. Times start when the Pi finished writing the
single wheel request. A quiet report has zero speed on both sides and the
same odometers as the subsequent reports.

| Observation | Silence | Traffic |
| --- | ---: | ---: |
| First nonzero speed on either side | 73 ms | 72 ms |
| Last nonzero speed on either side | 538 ms | 478 ms |
| Start of sustained quiet reports | 586 ms | 528 ms |
| Quiet reports before the first stop write | 5 | 6 |
| First explicit zero write | 815 ms | 815 ms |
| Largest wheel report gap | 57 ms | 56 ms |

All 15 numbered probes returned. Five echoes arrived after the first
sustained zero-speed report. In both runs, the odometers stayed fixed
through 19 more reports after the first stop write. This supports stopping
on loss of wheel requests even with this particular serial traffic. One
trial per condition cannot establish a worst-case delay or a timing
difference between conditions.

## Evidence and limits

In the [reference UART handler](https://github.com/waveshareteam/ugv_base_ros/blob/2e7df97c331ff63e1481afb34feec52014a3632a/ROS_Driver/uart_ctrl.h#L9-L29)
wheel commands refresh the timestamp. The twist branch calls a different
function. The [heartbeat check](https://github.com/waveshareteam/ugv_base_ros/blob/2e7df97c331ff63e1481afb34feec52014a3632a/ROS_Driver/movtion_module.h#L327-L344)
runs in the controller loop. This experiment covers the wheel-speed path
(`T=1`) and the selected echo traffic (`T=143`) only. The exact installed
firmware revision is unknown.

The [reference timeout](https://github.com/waveshareteam/ugv_base_ros/blob/2e7df97c331ff63e1481afb34feec52014a3632a/ROS_Driver/ugv_config.h#L365-L366)
is 3,000 ms. The stock browser can wait two seconds between wheel requests.
Keep the short test timeout separate from stock operation. An echo of
`T=136` establishes receipt of a setting request. The firmware echoes input
[before dispatch](https://github.com/waveshareteam/ugv_base_ros/blob/2e7df97c331ff63e1481afb34feec52014a3632a/ROS_Driver/uart_ctrl.h#L503-L523),
so the echo alone cannot verify the effective timeout.

Wheel reports cannot identify the instant the motor controller cut power
or measure stopping distance. A process resending cached wheel requests
can keep the heartbeat alive. The [motion supervisor](supervisor.md)
tests enable release, controller failure, Wi-Fi loss and stale requests
separately.

## Paired log format

Each NDJSON row has monotonic microseconds `us`, a `kind` and a string
`raw`. The four `phase` markers in order are `preflight`, `silence`,
`traffic`, `recovery`. The `tx`, `backup` and `rx` rows preserve serial
lines. Both writers share the same clock and file. Optional `pass` markers
carry no weight in the replay. The analyzer expects the 300 ms request and
its echo in preflight, a 3,000 ms request and echo in recovery, and a final
`end` marker with `app resumed`. Keep original device data private.
