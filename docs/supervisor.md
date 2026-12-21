# When does Mouse stop accepting wheel requests?

The [watchdog experiment](watchdog.md) tested the ESP32 after wheel
requests ceased. A controller that keeps repeating an old request can
defeat that assumption. Here the Pi decides whether each individual
request is still authorized. A stop ends the session, even if the
connection recovers.

## Run the gym

```sh
cargo run --locked -- gym supervisor
cargo run --locked -- gym supervisor --json
cargo test --locked -p mouse-motion
```

The virtual clock starts at zero. The gym injects wheel reports at 20 Hz
and normally replies to a prompt after 5 ms. It checks the reason for
each stop and keeps sending input after the stop to catch an accidental
restart. All times in the output are relative to session start.

| Condition | Expected outcome |
| --- | --- |
| Release, controller exit or lost Wi-Fi carrier | End the session on that event |
| Controller silent with connection open | Let the last authorization expire |
| Repeated reply | Stop without a second write for that reply |
| Old session or late arming reply | Never issue a forward command |
| Lost wheel reports or unchanged IMU | Stop even with fresh controller replies |
| Enable held indefinitely | End at the duration limit |

On Linux, a second test runs the worker as a real process. A pseudo-terminal
stands in for the UART. The tests read back the bytes, stop and kill the
worker in separate cases, and check that the guard still writes zero.
They require Python 3.10 or later and use only the standard library.

```sh
cargo build --locked -p mouse-motion
python3 -B scripts/test-motion-guard.py target/debug/mouse-motion
```

## One wheels-clear session

1. The Pi waits for at least seven stationary wheel reports spanning
   350 ms, fixed odometers and at least three changes in the nine IMU
   fields. It expects module 0 feedback. The preflight expires at 1.5 s.
2. The Pi issues a fresh session identifier and a numbered arm prompt.
   A matching reply only arms the session. Each forward request must
   answer a separate hold prompt. The client cannot set a speed or supply
   its own clock.
3. A reply must arrive within 90 ms. Its authority ends 125 ms after the
   **prompt**, so transport delay consumes the available time. The next
   prompt comes at least 50 ms after the previous grant. There is no
   automatic renewal, queue or catch-up burst.
4. A release, connection loss, carrier loss when monitored, invalid reply
   or feedback fault ends the session. Deadlines are evaluated before new
   input. A gap of 125 ms in wheel reports or 300 ms with all nine IMU
   fields unchanged also ends it. These are bench thresholds.
5. The only positive request is equal wheel speed of 0.08 m/s. The
   duration limit is 350 ms from the first grant. These are software
   limits on requests. Scheduling, serial transmission, controller
   response and wheel deceleration all take additional time.

The [Rust worker](../crates/mouse-motion/src/worker.rs) uses two inherited
local packet sockets and the Pi's boot clock. It sends the stop to the
[actuator guard](../scripts/motion_guard.py) before logging. The guard
owns a supplied nonblocking descriptor. It defaults to forward output
disabled, rejects grants at least 15 ms old, enforces a separate deadline
and writes zero on exit. A disconnected worker triggers the same path.
Session tickets distinguish replies. The transport still needs its own
access control.

The device-specific launcher stays with the private recordings. It
isolates the stock app, checks for quiet wheels, requests a temporary
300 ms ESP32 watchdog and starts an independent backup process on the Pi.
The backup can write stops without the controller, worker or SSH.
Recovery requests the stock 3,000 ms timeout, turns echo off and resumes
the original app. A serial echo establishes receipt of the request.
There is no independent readback of the effective timeout in this test.

This is a supervised bench experiment with all four wheels clear and
an operator at the power switch. It adds no background service or
motion interface to `moused`, the desktop workbench or replay.

## Replay a bench session

Pass a trial directory to check a recording. Repeat the option to compare
trials on a single offline page.

```sh
cargo run --locked -- gym supervisor --recording recordings/RUN/release --json
mkdir -p work
cargo run --locked -- gym supervisor \
  --recording recordings/RUN/release \
  --recording recordings/RUN/death --html > work/stops.html
```

Open the HTML file locally. Select a trial and click a point or use the
slider. Time zero is the Pi's first stop write during that trial. The
chart spans 400 ms before to 800 ms after the write. The summary uses the
whole recording. The page contains measured values, so review it before
sharing. Session identifiers, paths and free-form operator notes stay out
of the page.

Replay checks the Pi's prompts and replies against the same Rust supervisor
using recorded UART arrival times. Each grant must match exactly one
forward write within its lifetime. The first primary stop must precede
both backup stops. A zero write observed 15 ms or more past the last
expiry fails the replay. This allowance for polling and scheduling only
affects the offline check. The Pi never grants extra drive time.

The first report of zero speeds can be misleading. Replay scans backwards
from the end for the uninterrupted interval with both speeds at zero and
both odometers fixed. It counts any nonzero readings after the first pair
of zero speeds. The `stop_verified` field describes the recorded commands
and feedback. The overall `passed` field also considers the logger result,
the gyro limit, the independent link monitor and operator observations.
Neither field certifies physical stopping time.

Exit status 0 means the checks passed. Status 1 means the report was
produced with a finding to review. Status 2 means the requested check
could not be performed, for example with incomplete or contradictory
records.

### Private recording inputs

| File | Content |
| --- | --- |
| `events.ndjson` | Pi boot time in microseconds (`us`), event `kind` and `raw` data. Includes serial lines, worker decisions, nested worker trace, phases and recovery. |
| `backup.ndjson` | Independent zero writes on the same clock. |
| `process.json` | Exit status of the synthetic controller and SSH transport. Workstation timestamps are never subtracted from Pi timestamps. |
| `observation.json` | Optional operator observation with a boolean `rover_shifted`. Absence leaves the observation unknown. |
| `link.ndjson` | Network helper observations for `wifi`. The UART and the network can be independently real or simulated. |
| `journal-nm.txt` | When the carrier check fails, a clock comparison followed by NetworkManager journal records can establish disassociation and reconnection independently. The monitor failure stays flagged. |
| `../wifi/client.ndjson` | For `stale`, the previous controller's last hold must match the rejected request from a different session. |

### First observations on Mouse

Each trial used a scripted controller on the workstation. Each real burst
had four equal forward writes. The Pi sent zero before either backup
intervened. The release trial measured 0.051 ms from processing the
release on the Pi to the UART zero write. This excludes network latency.

| Trial | Motor port | Last forward to zero | First zero speeds after stop | Sustained quiet after stop |
| --- | --- | ---: | ---: | ---: |
| Enable release | Physical | 57.9 ms | 66.1 ms | 66.1 ms |
| Controller killed | Physical | 58.1 ms | 164.2 ms | 164.2 ms |
| Controller killed again | Physical | 53.8 ms | 218.1 ms | 469.8 ms |
| Wi-Fi disassociated | Simulated | 117.9 ms | — | — |
| Previous hold on reconnect | Simulated | No forward writes | — | — |

**The stand check failed.** The first controller-exit trial recorded a
single raw gyro Z value of 216 after the stop, above the bench limit of
180 in magnitude. The operator rechecked the stand for the repeat and
observed Mouse move forward relative to a fixed reference. Four quiet
reports were followed by a single right-wheel reading near 0.060 m/s at
421 ms after zero. The recorded odometers remained fixed. Another 43
quiet reports followed. No further positive command was sent. The logs
cannot distinguish wheel contact, support movement and other causes.

Physical testing ended there. For the remaining trials the Pi ran with
the physical serial devices hidden and a pseudo-terminal in their place.
The stock app retained the actual UART. NetworkManager recorded a real
Wi-Fi disassociation lasting about six seconds. The kernel carrier flag
stayed high, so the command deadline stopped the simulated output, about
74 ms after the recorded disassociation. Carrier alone would have missed
the outage. On a fresh SSH connection the worker rejected the previous
session's last hold. The guard also had forward output disabled.

Repeat physical testing only after resolving the support movement.
Independent wheel and chassis observation is needed to measure coast,
contact and motion after the first zero-speed sample. Floor travel and
a Wi-Fi outage while driving real wheels remain untested.
