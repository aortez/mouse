# World Belief Workbench (`mouse-desktop`)

`mouse-desktop` is a native Rust (`eframe`/`egui`) application for watching
Mouse's 5 cm log-odds occupancy belief evolve over time—both in continuous
Rapier 2D room simulations and across multi-recording LD19 timelines.

## Launch the workbench

```sh
# 16-second (160-scan at 10 Hz) simulated patrol with mid-run box removal
cargo run --locked -p mouse-desktop

# Start directly in the interactive playground with 3D forward-facing FPV (or Split FPV + 2D Map)
cargo run --locked -p mouse-desktop -- --mode playground --layout two-rooms --view fpv
cargo run --locked -p mouse-desktop -- --mode playground --layout two-rooms --view split

# Start directly in the interactive playground with a multi-room layout and learned MLP controller
cargo run --locked -p mouse-desktop -- --mode playground --layout two-rooms --controller learned

# Replay a saved first-class live session recording (preserving pose, calibration, integration pauses, and telemetry)
cargo run --locked -p mouse-desktop -- --session work/session.ndjson

# Replay a chronological sequence of raw LD19 captures at 10 Hz
cargo run --locked -p mouse-desktop -- \
  --station "Two boxes=recordings/two-boxes.bin@0,0,0" \
  --station "Boxes removed=recordings/wall.bin@0,0,0" \
  --station "Right turn=recordings/right-turn.bin@0,0,86.7"

# Open step_guard.py recordings in Motion Lab for synchronized velocity/encoder/gyro analysis
cargo run --locked -p mouse-desktop -- --trace work/floor-test/step9-fwd15.json

# Stream live 10 Hz LiDAR and ESP32 telemetry from moused over SSH or TCP
cargo run --locked -p mouse-desktop -- --connect ssh://rover-host
cargo run --locked -p mouse-desktop -- --connect 127.0.0.1:7420
```

## Live streaming (`moused` -> `Live Rover`)

`moused` runs on the Raspberry Pi (build a static ARM64 binary with
`CARGO_TARGET_AARCH64_UNKNOWN_LINUX_MUSL_LINKER=aarch64-linux-gnu-gcc cargo build --locked --release --target aarch64-unknown-linux-musl -p moused`
and install at `~/.local/bin/moused`) or locally in `--replay FILE.bin` mock mode:

- Opens `/dev/ttyUSB0` (`230400` LD19) and `/dev/ttyAMA0` (`115200` ESP32 telemetry)
  strictly **`O_RDONLY`**—no wheel or gimbal commands can ever be written.
- With `--pause-service`, briefly pauses a stock background service (`SIGSTOP`)
  **only while a live stream is connected**, uses bounded nonblocking writes so
  a stalled client cannot wedge the stream, and pairs RAII `SIGCONT` with an
  independent out-of-process recovery watchdog so the service resumes even on
  `SIGKILL`.
- In **`Live Rover`**, uncheck **Integrate into map** while moving or rotating
  the rover by hand, update **Pose** (or click **Align pose** / **Align turn**
  to snap the new scan onto the occupancy grid automatically, or **Set pose = A**),
  re-enable integration to fuse the new station live, and click **Save session .ndjson**
  to write a self-contained replayable recording (`work/session-*.ndjson`)
  preserving pose changes, integration decisions, calibration history,
  telemetry timing, and raw scans.
- **Arm motion** is available only after Desktop connects to a motion-enabled
  `moused` API. An SSH connection may still carry sensor data. Desktop never
  launches a serial motor worker over SSH. Steps, Auto-Step and Stop use the
  Pi supervisor. Each Auto-Step continuation requires the previous target,
  verified rest, a post-step scan and a valid alignment when a map exists.
  **Space** and **Esc** stop the tour. Reconnecting clears arming.

## Live perception

Live Rover uses a [`mouse-brain` run](observations.md) for its session.
With **Live SLAM** and the standard mount, Desktop takes the pose and
integration decision directly from each annotated Pi scan. This includes
sweeps queued while the window was busy. A missing decision while following
the Pi cannot refresh scan freshness. A new daemon or map epoch invalidates
the old map and route.

The session grid covers sweeps received since connection. It can have fewer
cells observed and a different revision than the Pi. **Integrate into map**
can pause local updates. Use [`GET /perception`](moused.md#inspect-perception)
for the rover's own revision and current pose.

Editing the pose leaves Pi tracking. A custom mount or a raw stream without
Pi estimates can use the shared estimator locally. Recorded sessions keep
the selected poses, mounts and actual fusion decisions. On reconnect the
session rebases restarted counters to preserve delivery order, with a clock
gap to prevent extrapolating wheel travel across a lost connection.

## Modes and controls

- **Simulated Patrol:** Scrub or play (`Space`, `←`/`→`, `0.5x`–`5x`) through
  160 10-Hz LiDAR sweeps as Mouse starts parked, pivots 90° right to clear
  its rear gimbal blind wedge, arcs around the east box to reveal the hidden
  north corner, and re-observes the west side after the west box is removed.
- **Live Playground:** Thin UI client over `mouse_sim::runtime::ExperimentRuntime`
  (fixed `20 ms` virtual clock, `Checkpoint` / `Restore`, runtime sensor
  overrides, ground-truth floor/wall scoring, and the controller-independent
  `Reflex` motion supervisor). Use **Test lane** for clearance and depth
  checks or explore **Two Boxes**, **Two Rooms**, **L-Corridor**, **Slalom**
  and held-out **Crossroads**. Toggle between the **Scripted** polar follower and the
  **Learned (MLP)** `111 -> 32 -> 16 -> 2` neural navigation controller. Drive
  manually with `WASD` or arrow keys, click any lettered frontier viewpoint
  (**`A`, `B`, `C`**) or enable **Auto-Explore** (`Geometry` vs `Nearest`), or
  drag/remove the amber movable box live. Physical sensor-mount truth stays
  separate from the sidebar's estimated calibration so toggling the rear mask
  or forward offset tests real miscalibration without altering simulated
  hardware returns.
- **Real-time gamepad & cockpit HUD (#44):** In both **Live Playground**
  (desk simulation) and **Live Rover** (50 Hz UDP `:7422` with HTTP `/drive`
  fallback), `mouse-desktop` auto-detects Linux `evdev` gamepads through a
  unified `CockpitInput` model (`throttle`, `brake`, `steer`, `clutch`
  feather/tank-pivot or gimbal decouple, `P`/`R`/`1`/`2`/`3` gears, gimbal
  pan/tilt, and E-Stop). Defaults to **Twin-Stick** (Left Stick X steer, Right
  Stick Y variable throttle/brake—ideal for digital-trigger pads like 8BitDo
  SN30 Pro) with a one-click **Triggers** layout toggle for analog-trigger
  pads. A full-width bottom cockpit HUD bar renders live throttle/brake/clutch/
  steering gauges, gear badge, UDP RTT, and Soft-Wall Reflex tapering
  (`SOFT WALL %` / `REFLEX STOP`).
- **FPV cockpit (`2D Map | Split | FPV`, shortcut `V`, `--view map|fpv|split`, #46):**
  Switch between the top-down **2D Map**, **Split** (FPV windshield over the
  interactive 2D map), or full **FPV** windshield in both **Live Playground**
  and **Live Rover**:
  - **3D simulation FPV (Live Playground):** Pure-Rust perspective 3D
    driver's-eye view rendering room walls, doorways, fixed crates, the amber
    movable box, 0.25 m floor grid, depth-buffered live 3D LiDAR hit ring, and
    floating frontier viewpoint pins (`A`/`B`/`C`), with virtual gimbal
    look-around via gamepad, drag-on-windshield, or `Q`/`E`/`C`.
  - **Low-latency live FPV (Live Rover):** Persistent `GET /stream.mjpg`
    hardware-MJPEG stream (`30 fps` in `FPV`/`Split`, `5 fps` in `2D Map`
    sidebar preview, automatic `404` fallback to `/snapshot.jpg`, pauses
    automatically while Mouse is in low-power standby).
  - **Shared AR windshield overlay:** Dynamic curved 210 mm steering
    trajectory ribbon (color-coded green/amber/red by Soft-Wall Reflex),
    in-place pivot indicator, top compass heading tape with gimbal pan/tilt
    readout, clearance callout, and gear/speed/clutch badge.
- **Rover Displays, Live Acoustic & Front Terrain inspector cards:** When
  connected to `moused`, the **Rover Displays** card (`live_displays`) polls
  `GET /oled` and `GET /console` at 2 Hz while open and renders both physical
  rover screens side-by-side: a pixel-exact nearest-neighbor mirror of the
  0.91" `128×32` monochrome SSD1306 OLED plus a rounded-corner bezel mirror of
  the 1.69" `240×280` color touch console across all six pages (`Face`,
  `Radar`, `Ctrl`, `Note`, `IMU`, and pixel-exact `104×104` 16-color `Art`
  canvas, or `USB STANDBY` / `SCREEN OFF` when VBUS is gated) with clickable page-switch
  pills (`POST /console`). In **Rover status**, the battery gauge highlights
  `Ready to unplug (≥90%)` once `moused`'s charge-target alert triggers.
  The **Live Acoustic** card renders the live `StreamEvent::Acoustic` 5-band
  spectrum (`SUB`/`LOW`/`MID`/`HI`/`ULTRA`), stationary-idle baseline deltas,
  transient/clip/gap indicators, rolling ~4 s RMS sparkline, and DSP/xrun health.
  The **Front Terrain (8x8 ToF)** card polls `GET /terrain` at ~2 Hz while open
  (pausing automatically when folded or collapsed) and draws the 8×8 depth
  heatmap with per-cell `floor` / `low` / `raised` / `drop` classification
  borders and IMU pitch/roll tilt.
- **Fault latches, effectiveness feed, low-power standby & Pi 5 health:**
  **Rover status** surfaces latched Stage 2 `motion_fault` (`#19`) and ESP32 v7
  `motor_stall` (`#20`) banners with a one-click **Acknowledge & Clear
  (`POST /stop`)** action, recent `StreamEvent::Effectiveness` detections,
  low-power standby status with a **Standby** / **Wake** control (`POST /standby`),
  Pi 5 `schedutil` frequency / CPU / temperature / fan / PMIC + 5V INA219 power
  telemetry, and the `/devices` subsystem health summary.
- **Motion Lab:** Inspect recorded `step_guard.py` or `GET /motion/last-trace`
  JSON traces (loaded from `work/floor-test`, passed via `--trace FILE.json`, or
  captured live from **Live Rover**) across three time-synchronized plots—commanded
  vs. measured wheel velocities, encoder travel + steering trim, and gyro yaw
  rate / integrated heading against independent 2D LiDAR ground truth—alongside
  quantitative breakaway asymmetry, coast, settling time, verified-rest metrics,
  and shaded `effectiveness_events` detection windows (`onset` → `confirmed`).
- **Recorded Captures:** Enabled automatically when `--session FILE.ndjson` or
  one or more `--station` captures are supplied. First-class `.ndjson` sessions
  replay recorded pose updates, calibration history, map-integration pauses,
  and ESP32 telemetry verbatim; phase buttons jump straight to each capture
  while live calibration controls (**Mask rear gimbal `[66°, 148°)`** and
  **Forward offset**) let you re-interpret the timeline under alternative mounts.

## Inspect Mouse in the map, Chase and Orbit

Open **Live Playground → FPV → Orbit** for a desktop inspection. Drag to
rotate and change elevation, scroll to zoom, or use `Q` and `E` to rotate.
Double-click or press `C` to reset. Use `Z` for the full cockpit. The virtual
camera also works in **Recorded Captures** and **Live Rover → Sensors 3D**.
Moving it leaves the physical gimbal alone. `T` switches between first person
and Chase.

All three views use the assembled D03 display console. The CAD measures
**172.39 mm wide, 203.75 mm long and 166.52 mm high**, including the front
USB elbow, rear antenna and LiDAR lid. Its origin is on the floor midway
between the axles. The front depth carrier sits one row (12 mm) higher than
in the fitting guide and the rear board faces USB down. The guide models
only short cable ends.

### Pick a Playground rig

Playground defaults to **D03** with the centered LD19 calibration. Raw 90°
faces forward, the axis is 3 mm ahead of the turning center and the scan
plane is 150 mm above the floor. All 360° are available. **Original** places
the laser 58 mm forward with raw 270° facing forward and a rear gimbal mask
from raw 66° to 148°. The selector changes the sensor setup on the same CAD
body. For overhead clearance the simulator also checks the forward scanner
position on Original. Switching rigs restarts the room and clears the Playground checkpoint.

The calibration slider changes the Playground estimate. **Use physical
calibration** restores the selected rig. The pink map dot and cyan Chase
ring follow the estimate. The coverage guides stay on the simulated hardware.
Patrol and recordings keep their own calibrations. Live coverage and Reflex
matches use the mounts reported by Mouse. Editing the desktop calibration can
move the mapped scan dots away from those hardware positions. Older sessions
with only a rig identifier use its default optics and omit unrecorded rear sensors.

### Click to drive Mouse C in the Playground

```sh
cargo run --release --locked -p mouse-desktop -- --mode playground --layout two-rooms --view map
```

1. Choose **Click to drive** and click in the upper left room, just above
   the amber box. A good first goal is **(−1.15, +1.26) m**. The map is
   north up. The **Mouse C** panel keeps the nose pointing up.
2. Watch Mouse line up with the doorway and turn left. **Split** shows
   the same decision in 3D. A second click replaces the goal. Dragging
   still moves the box or pans the map. Shift-click still pins a chat point.
3. Press **Space** to inspect **My drive**. Jump to **Route**, **Detour**
   or **Result** when available. Scrubbing shows the plan at that instant.
   Resume to continue, or use **Checkpoint** and **Restore** in the
   Playground to repeat a maneuver with the original controller state.
4. **Esc** or **Stop drive** cancels. Keyboard and gamepad driving take
   over immediately. Choosing Cruise, Auto-Explore, another mode or rig,
   changing calibration, or turning off continuous scanning ends the drive.

For a moving obstacle, try **Two Boxes**. Click to the right of Mouse at
**(+1.21, −0.33) m** and drag the west box across to **(+0.72, −0.35) m**
while Mouse turns. It replans when sensors detect the change. Dropping
the box directly on the rover can still create a physical overlap.

| Mark | Meaning |
| --- | --- |
| Green ring and line | Destination and route through observed floor |
| Pale dots | Proposed route beyond the first unobserved cell |
| Green dot | Short-range steering target |
| Violet | Selected steering arc and predicted body positions |
| Gold rings | Depth hazards remembered for this drive or mission |
| Blue circles and red crosses | Clear and shortened alternatives, toggled with **C arcs** |

**Click to drive** requires the D03 calibration, both depth cameras and
**Live 10 Hz LiDAR**. Mouse starts at a known pose. From then on the selected
estimate places LiDAR returns and remembered depth hazards, guides A* and
determines arrival. A* prefers observed space and wide passages. Mouse C
checks the rotated CAD body against sensor returns before moving, including
turns in place. It updates at 10 Hz and can stop between updates. The
global planner reserves turning space plus a grid allowance, so it may
reject a narrow gap that a straight drive could clear.

Mouse measures the steering target up to 340 mm along the route, shortening
the distance if a bend would cut across an obstacle. When the planner refines
a tight passage, steering and subsequent route checks use that same grid
resolution. If full fusion rejects a scan match, local braking still sees
the raw sensor returns. Mouse waits for a trusted pose before adding new
hazards to the map or confirming an arrival. Remembered depth points are
kept at least 25 mm apart inside the map and last for the drive or mission.

Arrival requires observed floor and an estimated distance of at most 30 mm.
That leaves 10 mm for drift and motor coast inside the 40 mm scoring tolerance.
The inspector shows both estimated and actual distances to the goal. Mouse holds
when the goal is blocked or no route remains. Coverage loss stops motion
immediately and ends the attempt after 1.5 s. Four seconds without 40 mm
of displacement or 45 seconds overall also ends the attempt. Click again
to retry. These controls operate entirely in simulation.

With the Playground running, the desktop control socket accepts the same
destination in map metres. Check `playground.drive` in the state response.

```sh
mouse-desktop ctl playground drive-to -1.15 1.26
mouse-desktop ctl state
mouse-desktop ctl playground stop-drive
```

### Compare localization on the same drive

In **Two Rooms → Click to drive**, select **Slip + delay + bias** and
**A · Wheels**. Click **(0.00, +1.20) m** beyond the doorway. Watch the
solid trail of the actual rover separate from the dashed trail of its
translucent estimate. Check **Actual to goal** even if Mouse reports arrival.
Select **B · Wheels + IMU** and press **Run again**, then repeat with C.
Changing the pose source or conditions resets the room, sensors, map and
history. The last goal stays available for **Run again**. These settings
apply to the simulated D03 Playground until changed or the rig is replaced.

| Pose source | Measurements used to estimate pose |
| --- | --- |
| A · Wheels | Wheel encoders for both distance and heading |
| B · Wheels + IMU | Wheel distance and gyroscope heading |
| C · Full fusion (default) | B plus LiDAR scan matching |

All three estimates run on each drive. The highlighted row controls navigation.
All modes still use LiDAR and depth to detect obstacles. **All ghosts** shows
where the other estimators would place Mouse on that same trajectory.
The ring visualizes an approximate error budget based on wheel travel and
heading drift. Its statistical coverage has not been calibrated.

The chart shows position error against simulator truth for up to ten seconds.
Pink ticks mark corrections to C. The magnified circle shows the latest
correction, north up, with its scale and scan time. Press **Space** and use
**Previous fix** or **Next fix** to inspect the moment each correction arrived.
The estimator matches a sweep against an earlier reference sweep using
point-to-line distances. It applies corrections at capture time and carries
forward subsequent motion. Sparse, ambiguous or excessive adjustments are
rejected. C continues on encoders and gyro until a match succeeds. This is
local tracking from a known start, with no global relocalization.

The socket accepts `localization wheels|inertial|fused ideal|slip|drift`.
Check `playground.localization` for all three estimates and the last correction.

```sh
mouse-desktop ctl playground localization fused drift
mouse-desktop ctl playground drive-to 0 1.20
mouse-desktop ctl state
```

Run the headless comparison from the repository root.

```sh
cargo run --release --locked -p mouse-sim --example localization > drives.csv
```

Each pose source drives independently to the same 156 goals across five
rooms. **Ideal** uses nominal sensors. **Slip + delay** uses seed 42, 25 mm/s
wheel-slip standard deviation, 40 ms motor lag and 120 ms LiDAR delay.
**Slip + delay + bias** adds +3.5% left and −0.5% right encoder errors and
+0.35°/s gyro bias while moving. These are simulation settings. The benchmark
uses instantaneous sweeps with millimetre range rounding and no extra range noise.
The CSV separates the controller's status from the physical result.
`within_40mm` requires arrival, zero contacts and a true goal distance of
at most 40 mm both at the stop tick and 0.5 s later. `pose_error_mm` measures
the distance between the estimate and the actual rover at the stop tick.

### Run a mission and return home

In **Live Playground → Two Rooms**, choose **D03**, enable **Live 10 Hz LiDAR**
and select **Mission**. This runs only in simulation. For a first trip, use
**C · Full fusion** and **Slip + delay + bias**.

1. Click the map at about **(−0.4, +0.8)**, **(+1.2, +1.2)** and
   **(+1.2, −0.8) m**. Mouse visits the numbered stops in click order.
   You can add up to 32 stops, undo the last one or switch off **Return home**.
   Changing the sensor settings resets the room but keeps your draft.
2. Press **Start mission**. **H** marks the estimated position at launch.
   Returning targets that position, with no requirement to match the launch
   heading. Mouse plans one leg at a time and carries the map and remembered
   depth hazards across legs. At each stop it waits at least half a second,
   then verifies the estimated distance, observed floor and stopped wheels
   before it counts the visit.
3. Try dragging the amber box into the doorway before Mouse enters. Watch
   **Mission · Stops and steering** for the active stop and any detours.
   Use **Remove West Box** to open the door again. If Mouse is already
   **Held**, choose **Retry leg**. A held mission stays stopped until you act.
4. **Pause mission** stops motion while sensing continues. **Resume mission**
   replans from the current estimate. **Return now** marks remaining stops
   skipped and routes to H. **Skip stop** is available for a held route or
   progress failure. It cannot skip home or bypass a sensor fault. **Esc**
   or taking manual control cancels the queue.
5. Press **Space** for a frozen replay. **Recovery**, **Held**, **Home leg**
   and **Result** jump to the first recorded event of each kind. **Previous
   leg** and **Next leg** move between leg starts. **Checkpoint** and
   **Restore** in the Playground also preserve the queue and retry state.

Each leg gets up to two automatic retries. Mouse waits at least 0.8 s and
requires two new usable sweeps while stationary. After 3 s without enough
evidence it holds. Three consecutive rejected LiDAR matches in full fusion
trigger a stop and a local search near the last estimate. Corrections are
limited to 50 mm and 3° and ambiguous matches are rejected. An estimated
uncertainty radius above 120 mm puts the mission on hold immediately.
This threshold uses the heuristic error budget shown by the ghost ring.

With the same room open, the control socket accepts map coordinates in metres.

```sh
mouse-desktop ctl playground localization fused drift
mouse-desktop ctl playground mission new
mouse-desktop ctl playground mission add -0.4 0.8
mouse-desktop ctl playground mission add 1.2 1.2
mouse-desktop ctl playground mission add 1.2 -0.8
mouse-desktop ctl playground mission start
mouse-desktop ctl state
```

Inspect `playground.mission` for stops, visits, phase, issue and retries.
Use `mission undo` or `mission return off` before starting. During the run,
use `mission pause`, `resume`, `skip`, `home` or `cancel`. The `resume`
command also retries a held leg.

Run the headless round trips from the repository root.

```sh
cargo run --release --locked -p mouse-sim --example missions > missions.csv
```

The benchmark drives a three-stop route in both orders in each of five rooms
under all three sensor presets with full fusion. Success requires completing
every stop and returning within 40 mm of the true launch point, with no
contacts and at most 40 mm of actual error at each confirmed stop.

### Explore and return

In **Live Playground → Crossroads**, choose **D03**, **Live 10 Hz LiDAR**
and **Mission**. With the stop list empty, leave **Lookahead** and **60 s**
selected and click **Explore & return**. Try **C · Full fusion** with
**Slip + delay + bias**. This is a simulated mission. The existing
**Auto-Explore** toggle and the Playtime Explorer behavior are separate.

Mouse proposes viewpoints on observed floor. Each needs a route out and
a route back to **H**. **Nearest** and **Geometry** use their usual
ordering among feasible candidates. **Lookahead** also checks pairs of
viewpoints, discounts cells visible from both and accounts for turns,
clearance and pose uncertainty. Mouse commits to just the first stop.
After arrival it chooses again using the updated map. In **Two Boxes**,
the first visit can reveal enough to drop the proposed second stop.

- Gold cells show what Mouse expects to learn at the chosen stop. Blue
  dashes show a possible next leg. Violet dashes show the route home from
  the chosen stop at departure. The green route updates as Mouse drives.
- **Mission · Stops and steering** lists the alternatives and why any were
  rejected. Hover over a candidate for its map coordinates and, when a
  round trip exists, clearance and estimated return time. **Seen at stops**
  counts forecast cells classified as floor or obstacle by each confirmed
  arrival. Press **Space** and use **Previous leg** and **Next leg** to
  inspect the decisions in up to 90 seconds of retained history.
- The budget is 10–180 seconds of active simulation time, including
  rescans and the return trip. Pauses and holds do not count. The estimate
  uses 0.28 m/s, 85°/s and 1.3 s per leg. Mouse rechecks the trip home every
  half second and reserves an extra 20% plus 2 s. This is a planning target.
  Running out of time never interrupts the return or overrides a stop.
  If the route home disappears during exploration, Mouse stops for a
  rescan when retries remain and checks again before moving.
- If a route or progress problem persists after two retries, Mouse can
  skip a self-selected stop and choose again. Hover over the skipped row
  for the cause. Explicit stops still need an operator decision. Sensor
  and localization failures and a blocked trip home can put the mission
  on hold. **Return now** ends exploration early.

With the Playground open, inspect `playground.mission.exploration` in the
control response. The strategy argument also accepts `nearest` or `geometry`.

```sh
mouse-desktop ctl playground mission new
mouse-desktop ctl playground mission explore 60 lookahead
mouse-desktop ctl state
```

Run the same timed mission with all three strategies in five layouts and
three sensor presets with full fusion.

```sh
cargo run --release --locked -p mouse-sim --example explore > explore.csv
```

The scorer uses world truth to measure floor coverage, contacts and
distance to home. Success requires at least one confirmed viewpoint,
finishing within 60 seconds, zero contacts and a final position within
40 mm of launch. The CSV counts skipped stops separately.

### Reuse a route calculation

Build a [`Navigator`](../crates/mouse-sim/src/navigation.rs) for one
occupancy map and set of remembered obstacles. Call `plan` for a route
or `round_trip` to compare destinations with separate checks in each
direction. Rebuild after observations change. The planner has no access
to simulator truth or motor commands.

- `Observed` keeps D03 exploration on mapped floor with depth hazards.
- `Tentative` lets simulated clicks and explicit missions price paths
  through unknown cells. Local steering still checks sensor evidence.
- `Navigator::onboard` requires the rover's 50 mm grid and uses its
  known-floor search. The
  [Go To adapter](../crates/moused/src/planner.rs) handles goal selection,
  standoff, smoothing and bounded motion segments. Try it against
  [recorded scans](observations.md#inspect-a-desktop-recording) offline.

### Try the test lane

Choose **Live Playground → Test lane → FPV** or launch it directly.

```sh
cargo run --release --locked -p mouse-desktop -- --mode playground --layout test-lane --view fpv
```

At the starting pose the laser looks over an 80 mm box and through a 240 mm
door. After three frames the front depth observer picks up the box and the
rear observer sees a 95 mm step down. Amber diamonds show corroborated low
returns. Red crosses mark the estimated brink where the rays would have met
a level floor. The dots beyond the brink are the actual depth samples.

- Change **Front** or **Rear** to try a rug, threshold, ramp, table leg or
  overhead shelf. Selecting a new test piece or doorway width restarts the
  lane and clears its checkpoint. **Clear lane** removes both test pieces.
- Open **Rover status** with **Clearance** enabled. Hold A or D to see the
  body rotate between the jambs in the fit diagram. The diagram projects
  the current lateral offset and yaw into the opening. The gaps are about
  34 mm per side when centered and facing straight ahead. Try 195 mm and
  turn 45° to see overlap. Geometric fit alone does not authorize a drive.
- The four dots mark the tire support centers. FL, FR, RL and RR give their
  heights in millimetres. Amber indicates a raised surface and red indicates
  proximity to a drop. The four samples determine a fitted support plane.
  The planar drive stops at loss of wheel support. It does not model falling,
  suspension travel, traction, or the ability to climb a step.
- The D03 rig samples both 8 × 8 depth cameras every 100 ms of scan time.
  Original samples the front only. Rays return the nearest surface in axial
  millimetres. A missing return is 4000. These ideal samples omit optical
  noise and material effects. The desktop uses the rover's three-frame
  terrain observer with simulated gravity, wheel speeds and yaw rate. A fast
  turn or a change in wheel speed can suppress a tilt update. The occupancy
  grid uses LiDAR. Depth warnings are observational during manual drives.
  Mouse C checks depth directly during click-to-drive.
  The ground-truth score counts the low box, table leg, shelf and drop as
  blocked. A false-free cell can reveal a gap in LiDAR coverage.

### Inspect a drive in the Sensor time machine

In **Live Playground**, press **Space** or click **Time machine** to freeze
the simulation. Choose **Rear drop** to start at the first shadow stop. Click
**Rear drop 0.20 s** to jump back to the first confirmed brink. In **Map**,
toggle **Truth** and **Belief**. The hatching marks whole cells the laser
mapped free over the drop. With the default 50 mm grid, there are 112.

- **My drive** holds up to 30 seconds of virtual time in memory, or 90 seconds
  while a mission is open. Large
  custom grids shorten that window to keep the stored maps within 48 MiB.
  A reset, layout or fixture change, rig change or checkpoint restore starts
  a new history. The examples use separate simulations.
- Drag either timeline track to scrub. **Space** plays or pauses replay.
  Use **←** and **→** to move one frame, **Shift** for five, and **Home**
  or **End** for the edges. The buttons below the tracks jump to the
  first event of each kind in the retained window. **Depth stop** jumps
  to the first extra stop proposed by depth, even after an earlier LiDAR
  stop. Teal means translation, blue means pivot, red means a veto and
  grey means idle or no command. Red dots mark physical contacts.
- Drag in **Orbit** to look around the frozen rover. Scroll to zoom.
  Enable **Path** to see the arc evaluated by the controller. **Map**
  centers on the rover with north up. Destination frames show the full map.
  Blue cells are occupied, dark teal cells are free
  and the darkest cells are unknown. White lines show physical walls.
- Hover a depth cell for its raw axial distance and any confirmed hazard.
  Amber marks low objects and red marks brinks. The white outline identifies
  the point limiting the shadow decision. Hover the LiDAR chart for the
  nearest bearing or click to pin a ray. Enter a ray number to inspect an
  exact sample. IMU and wheel telemetry share the depth capture time.
- **Esc** or **Resume Playground** continues at the original paused pose.
  Seeking never changes the controller, map, simulation clock or checkpoint.
  The control API reports `time_machine_open` and rejects `playground.action`
  while inspecting a drive. Switching modes closes the viewer.

#### Compare the two policies

Each 20 ms decision records the request, controller output and sensor data
available before that movement. A new 100 ms scan may arrive after a command.
The paused endpoint shows the latest sensors and links to the last decision.
The examples send constant wheel requests directly to simulated Reflex after
300 ms at rest. In **My drive**, manual requests also include the effect of
the cockpit's LiDAR soft wall. The request shows the original input. The
path and CAD probe follow the reduced speed through a turn. At a stop they
use the command immediately before the veto. Hover either output for wheel
speeds. A manual forward request still overrides simulated cruise and
exploration if the soft wall brings it to zero. The stop stays visible
even with continuous scanning off and the clock stationary.

**Shadow** keeps every controller veto. For translation it checks confirmed
low objects and drops from the camera facing the direction of motion. It
would stop both wheels if the predicted margin along the curved path falls
below 35 mm. The calculation uses the motion supervisor's swept body box,
scan age and braking allowance. Missing, stale (over 350 ms) or unconfirmed
depth leaves the controller output unchanged. A shadow stop appears on the
Playground HUD but never commands the simulator or physical rover.
Click-to-drive and missions use Mouse C's own depth checks. During these
segments the shadow track stays blank and replay shows the steering decision.

**First stop** gives the first veto for each policy on the recorded
trajectory. Click the reading to jump there. **Gap** measures how far the
rover center could travel along the evaluated arc before CAD contact or loss
of wheel support. The probe stops at 500 mm or half a turn, whichever comes
first. A greater-than sign indicates no contact within that distance.
An in-place pivot has no linear gap. This independent measurement uses
the simulated world and never feeds the shadow policy. After a disagreement
both rows still describe the same recorded path. They do not predict a
separate drive after braking.

### Run paired obstacle trials

In **Live Playground**, click **Trials**. You can also choose **Obstacle
trials** inside the Sensor time machine. **Braking** opens the original
48 pairs. **Navigation** compares three controllers on six steering courses.
The suite pauses the Playground and runs in the background.
Pick a pair under **Braking** to open two synchronized replays.
For example, select **Low box** under **Baseline** to see the first
contact. Click **Split** on the timeline to return to the first different
motor command. **Mouse A** and **Mouse B** switch the sensor inspector.
Clear **Split view** to enlarge the selected scene. **Esc** returns to the
results. **Resume Playground** continues the original drive.

Each cell shows A on the left and B on the right. Hover for the seed, input
settings, travel, stop and contact times, and measurable settled gap. Filters
limit the visible cells. The totals always cover all completed pairs.
A replay regenerates one pair from its seed and settings.

- **A** runs the simulator's standard LiDAR Reflex. **B** also applies
  depth braking and the two checks below. Both use the centered D03 rig, a
  300 ms warmup, identical scripted wheel requests, 40 ms motor lag and
  400 ms to settle. Each has its own physics, sensors, map and observer.
  The scripts feed Reflex directly, as in the examples. The cockpit speed
  taper, cruise and route planner are outside this comparison.
- The baseline requests 0.30 m/s. The other profiles test 0.48 m/s, +5°
  yaw, 160 ms LiDAR latency, 0.025 m/s wheel slip standard deviation, or a
  mix of 0.44 m/s, −4°, 140 ms and 0.020 m/s. Depth continues at 10 Hz.
- **Success** requires no contact and meeting the scenario goal. For the
  box, rear drop, table leg and wall turn, Mouse must move and finish the
  requested drive with translation vetoed. **Contact** counts each run once,
  including loss of wheel support. A **miss** is contact before the first
  veto on these four approaches. A collision after braking still fails.
  **Min gap** is the smallest measurable CAD travel left after settling
  on successful stops, along the last requested arc. The replay's **First
  stop** gap is measured earlier, at the veto.
- The 280 mm doorway, rug and ramp require the whole rover to clear the
  far edge without a veto. A veto on these passable routes counts as a
  **false stop**. **Missing scans** drops six LiDAR sweeps from 600 through
  1100 ms. Mouse must command zero on stale data (over 350 ms) and resume
  driving when fresh scans arrive.

#### Inspect the two extra checks on Mouse B

- **Narrow doorway** — Click **B side gaps** to jump to the closest
  measured side clearance. For straight forward motion, B checks the
  individual LiDAR rays against the lateral bounds of the D03 CAD outline.
  It requires fresh returns in every degree from −135° to +135°, surfaces
  on both sides and at least 25 mm of clearance per side. The check
  includes scan age and braking distance. Low depth points outside that
  same buffered path can pass. Drop points still apply. With incomplete
  evidence or on turns and reverse moves, the standard LiDAR rules apply.
- **Ramp** — Click **B floor** to see when pitch changes made the last
  steady tilt unreliable. B reprojects the original front depth rays using
  each exposure's own simulated accelerometer sample. The newest and one
  earlier frame must show a level patch across neighboring columns.
  The heatmaps keep the original classification so you can see why the
  extra check mattered.

Both checks run only in B's isolated simulation. The Playground shadow
and live rover keep their existing policies. B's controller cannot see
fixture labels, the rover's true pose, contact flags or ground-truth scores.

Run the same suite without a window or rover connection.

```sh
cargo run --release --locked -p mouse-desktop -- trials
cargo run --release --locked -p mouse-desktop -- trials --json > trials.json
```

The JSON lists policies, totals and each pair's settings, scores and first
command difference (`split_ms`). Arrays follow A, B order. B's scores include
the first floor confirmation (`floor_confirmed_ms`) and the left and right
gaps at the tightest measured passage (`closest_sides`) when available.
A null stopping gap means there was no applicable stop or no contact
within the probe horizon. A
successful command exit means the suite ran to completion. Individual failures
are benchmark results. These fixed simulated cases don't estimate how often
Mouse will encounter hazards on a real drive.

### Compare local steering in simulation

In **Trials → Navigation**, select **Slalom** under **Baseline**. The three
cells in each result run from A through C. All three simulations start from
the same position and use the same profile, clock, seed and drive duration.
A and B get the same straight drive request. C treats the requested speed
as a limit and can turn, slow down, stop and back out. The trials give C
no route or destination. Click-to-drive uses the same sensor checks with
a target from the simulated map. The physical rover keeps its own controls.

The replay opens at C's first steering correction or reverse maneuver.
Use **Split view** to compare all three, or pick **Mouse A**, **Mouse B**
or **Mouse C** to inspect its sensor frames. **C closest** jumps to the
smallest measured gap over the entire run, including settling. **C goal**
marks the first time Mouse reached the objective. Later contact still
fails the run.

With **C arcs** enabled, violet shows the selected path. The map outlines
the predicted D03 body along it, including the tires and plugs. A blue
circle marks a clear alternative. A red cross marks the last clear sample
on a shortened path. C can choose a shorter path at reduced speed when
it has room to brake. The gold line traces the drive so far. Gold rings
mark recent depth returns retained by C as it turns.

| Course | What counts as success |
| --- | --- |
| Offset doorway | Start 100 mm off center and clear a 280 mm opening. |
| Slalom | Pass left of the 80 mm high box and right of the 68 mm wide post. |
| Blind corner | Turn right into the hidden corridor and cross its finish line. |
| Narrow passage | Clear the full 620 mm length of a 280 mm wide channel. |
| Dead end | Enter the alley, stop, then reverse until the whole body is outside. |
| Blocked ramp | Climb onto the ramp and finish stopped before the barrier. |

Each course requires zero contacts and at least **25 mm** between the
CAD outline and solids at every recorded 20 ms tick. **Under 25 mm**
includes contact. The scorer uses the true pose and room geometry after
the drive. The controller sees only simulated ranges, calibrated sensor
mounts, wheel speeds, gyro and gravity.

C checks 37 directions at each 10 Hz depth exposure. It samples each
turn and its straight exit every 8 mm for up to 616 mm. It accounts for
motion since the LiDAR scan, checks the rotated CAD hull and slows down
when room is limited. A missing degree of LiDAR coverage, a scan older
than 350 ms or missing near-floor depth coverage stops motion. On a forward
descent C accepts a sampled miss directly behind it (within 25° of aft)
only when the matching IMU sample shows that ray pointed upward. Reversing
requires hits all around. When three sides stay blocked, C can reverse
along a separately checked path until
both side walls clear the nose, with a 1.2 m reverse limit.

The simulated depth model keeps returns more than 42 mm above or 60 mm
below the estimated floor for up to 2.2 seconds. Smaller steps and real
sensor noise need separate validation. These results apply to the test
courses only.

```sh
cargo run --release --locked -p mouse-desktop -- trials --navigation
cargo run --release --locked -p mouse-desktop -- trials --navigation --json > navigation.json
cargo run --release --locked -p mouse-desktop -- trials --navigation --stress --json > stress.json
```

The standard sweep covers 36 cases. The headless stress sweep runs 144
additional cases with speeds of 0.18–0.50 m/s, initial headings from
−6° to +6°, 60 or 120 ms of LiDAR delay and optional wheel slip.
JSON scores follow A, B, C order. Each score's `navigation` section
includes clearance in millimeters and the times of the first steering
correction, reverse command, closest approach and goal in milliseconds.

### Compare a parked depth frame

Open **Depth bench** in Playground or Live Rover. Choose **Front** or **Rear**.
For an offline capture, expand **Open a parked capture** and load a
`terrain.ndjson` or `tof.ndjson` path. Use the frame slider to inspect a
different sample. The bench skips missing, invalid and unavailable frames.
A recorded mount identifies the sensor when the tag is missing. For files
with neither, choose the end before loading.

Live comparisons require fresh wheel and gyro readings with Mouse at rest
and the lift interlock clear. The front sensor also needs a parked terrain
observation. A missing or stale reading leaves the preview unavailable.

1. Select **Level floor** with a clear, flat floor in view. In Playground
   press **Clear lane** first. The highlighted bottom two rows provide the
   floor residual. **Square wall** uses all valid cells and requires a
   perpendicular wall filling the view. Enter its distance from the axle midpoint.
2. Compare the blue D03 projection and green trial projection. Drag the
   height, forward offset, pitch, yaw and roll values. Forward is measured
   from the axle midpoint, with negative values aft. **Rotate input 180°**
   checks a possible upside-down module. Live software may already correct it.
3. **Range** shows the trial grid in axial millimetres. **Error** shows
   signed distances to the reference plane. Hover a cell to inspect it.
   MAE is the mean absolute residual and bias is the signed mean. Missing
   returns count toward neither. A floor alone cannot resolve every angle
   and offset. Check a second reference before drawing conclusions.

All edits stay in the comparison window. **Use source mount** copies the
simulated, live or recorded mount into the trial. For recordings with a mount
and an unknown calibration tag, select the recorded LiDAR position first. The
bench uses that axis to convert forward offsets to the axle frame. Files with
only raw grids still support manual trials. **Reset to D03** restores the
nominal drawing. The bench never writes a calibration or drive command.

### Read the overlays

Orbit turns on the geometry layers the first time you select it. Toggle them
in the Chase or Orbit toolbar or in **Layers** on the map.

- **LiDAR** shows the scan plane in cyan, the inner minimum range and any
  masked bearings in red. The guide extends 40 cm from the scanner.
- **ToF** shows configured depth fields in orange. **Camera FOV** shows the
  physical lens in violet. Shading shows where the lower rays meet a flat
  floor. These guides extend 36 cm and 48 cm respectively for legibility.
  The fields show nominal coverage. Playground draws the measured depth
  samples separately, including returns outside the short guide outlines.
- **Clearance** draws the projected CAD hull in white, the 210 × 250 mm
  padded box used for curved Reflex checks in yellow, and the corners of
  that box moving along the current forward, reverse or pivot command in
  green. The path previews the command, even when blocked. The simulator
  resolves wall contact against the rotated hull. Planning and Reflex retain
  their own margins, including the 145 mm planning radius.
- **Reflex** marks the simulated return that triggered a stop or slowdown.
  The card gives its range, bearing and scan age. A missing scan or blind
  sector gets an explanation without a pin. After release, the last stop
  stays readable for up to three seconds. Live status and sensor samples
  arrive separately. A **Possible** marker identifies a single matching
  cluster of fresh observations. Stale or ambiguous data gets no marker.
  **FRONT BLOCKED** describes the forward corridor alone.

The desktop embeds `crates/mouse-sim/assets/mouse-d03.mesh`. To regenerate
it, use the D03 console guide's `Mouse.glb` and `geometry.json` with the CAD
Python environment (NumPy 2.5.5, trimesh 5.2.6 and VTK 9.3.1).

```sh
python3 scripts/export-mouse-d03.py work/cad/mouse-deck-d03-console \
  crates/mouse-sim/assets/mouse-d03.mesh
```

## Next-best viewpoints and polar brain input

- **Candidate viewpoints (`A`, `B`, `C`, ...):** Clusters 8-connected frontier
  cells, steps back into safe known-free space (`rover radius + margin`),
  verifies shortest-path reachability without crossing unknown or occupied
  cells, and scores predicted newly visible unknown area using only the
  partial occupancy grid and rear mask. Selecting a candidate highlights its
  planned route and predicted unknown-area reveal in translucent gold.
- **Ego-centric polar brain input:** The sidebar displays Mouse's 36-sector
  (`10°`) body-relative polar sensor ring (`[proximity, masked, missing]` per
  sector plus seam-free `(goal_sin, goal_cos, tanh_dist)` target direction =
  111 floats), keeping chassis-masked directions distinct from open space.

## Visual encoding

- **Deep slate:** Unknown space (never observed, or inside the rear mask).
- **Teal-blue gradient:** Known free floor, shaded by log-odds confidence.
- **Ice-white gradient:** Occupied walls and box faces, shaded by confidence
  with a brief warm flash on newly discovered cells.
- **Emerald:** Cells that were previously confirmed `Occupied` and have since
  been cleared to `Free` after an object moved or was removed.
- **Amber:** Frontier cells (known free cells 4-connected to unknown space).

## Live UI Control API and CLI (`mouse-desktop ctl`)

When running interactively, `mouse-desktop` binds a user-private (`0600`) Unix
domain socket at `$MOUSE_DESKTOP_CONTROL_SOCKET`,
`$XDG_STATE_HOME/mouse-desktop/control.sock`, or
`$HOME/.local/state/mouse-desktop/control.sock` (override with
`--control-socket PATH`, or disable with `--no-control-socket`). Headless
`--screenshot` runs and unit tests keep the socket disabled by default unless
`--control-socket` is passed explicitly. If the default socket is already served
by another active process, a second interactive instance leaves the primary
socket untouched and skips binding its own. Stale-socket recovery only replaces
owned sockets whose connect returns `ECONNREFUSED`.

The wire protocol is one newline-delimited JSON request object per connection
followed by one JSON response envelope (`{"ok": true, "result": ...}` or
`{"ok": false, "error": "..."}`). Non-rendering control commands are serviced
during `eframe::App::logic`, so the API remains responsive even while the window
is occluded. Each queued request carries a deadline and atomic claim guard: if
the server times out before execution starts, the request is cancelled
(`"cancelled": true`) and will not execute later; if execution already started,
the timeout explicitly reports `"indeterminate": true`. Mutating control
requests enforce the same readiness/session/proposal/motion guards as the
interactive UI and log `control_api` events to `desktop.jsonl`. Asynchronous
actions distinguish queued dispatch from completion (`live.stop` disarms local
motion controls immediately and reports queued transport status; `chat.send`
returns the dispatched `(session_id, turn_id)` and `ctl chat send --wait` polls
`chat.turn` against one monotonic deadline, returning non-zero exit codes on
stopped, failed, or session-switched turns).

Use the built-in `ctl` subcommand to inspect or drive a running window:

```sh
# Query full workbench, viewport, layer, inspector, rover, and chat state
mouse-desktop ctl state

# Switch modes, viewports, 3D camera views, layers, and inspector cards
mouse-desktop ctl mode playground
mouse-desktop ctl view split
mouse-desktop ctl fpv --source sensors_3d --camera-view chase --pip off
mouse-desktop ctl layer rays on
mouse-desktop ctl inspector --secondary off --collapse rover_status
mouse-desktop ctl playground single-scan

# Inspect Live Rover displays and overhead Arena Camera
mouse-desktop ctl mode live
mouse-desktop ctl live console-page canvas
mouse-desktop ctl fpv --source arena
mouse-desktop ctl arena status
mouse-desktop ctl arena stream on
mouse-desktop ctl arena allow-mouse on
mouse-desktop ctl arena mock-frame 640 360 36 72 92
mouse-desktop ctl arena mock-frame clear

# Drive the docked Operator Chat live inside the open desktop window
mouse-desktop ctl chat open
mouse-desktop ctl chat connect --profile <verified-vl-profile> --wait
mouse-desktop ctl chat motion-mode armed
mouse-desktop ctl chat send "Survey the arena, pin landmarks, and sketch the room." --wait
mouse-desktop ctl chat behavior start explorer --max-stops 3

# Capture a live PNG screenshot of the open window without closing it
mouse-desktop ctl screenshot /tmp/mouse-desktop-live.png

# Close the window cleanly (useful for scripted functional tests)
mouse-desktop ctl quit
```

Run `mouse-desktop ctl --help` for the complete subcommand reference, or pass
`mouse-desktop ctl raw '{"cmd":"..."}'` to send any raw JSON request directly.

## Persistent logs and screenshots

The desktop app writes structured JSONL diagnostic events to
`work/desktop-logs/desktop.jsonl` (override with `--log-dir DIR`). To render
a specific step to a PNG file and exit:

```sh
cargo run --locked -p mouse-desktop -- --step 140 --screenshot work/patrol.png
```

## Integrated overhead Arena Camera (`mouse-arena`)

When running interactively and a local `mouse-arena` helper executable is found
(`--arena-cam-bin PATH`, `MOUSE_ARENA_BIN`, `PATH`, or `~/.local/bin/mouse-arena`),
`mouse-desktop` starts streaming the external overhead arena camera automatically
(`--no-arena-cam` starts paused) and keeps RTSP credentials strictly inside the
local helper process:

- **Right-side `Arena Camera` card & main `Arena` viewport tab (`FPV: Camera | Sensors 3D | Arena`)**:
  Both show the live overhead stream (`mouse-arena --frames`) with inline **Stream**
  and **Allow Mouse** toggles (both default on when `mouse-arena` is detected).
- **Shared loopback bridge for Mouse Chat (`look_arena`)**:
  `mouse-desktop` binds an ephemeral loopback-only HTTP bridge (`127.0.0.1:<port>`)
  serving `GET /status` and `GET /arena.jpg?fresh=1` and forwards it to docked
  `playtime-chat` via `--arena-cam`. While streaming, `look_arena` waits for the next
  live frame without opening a competing RTSP connection; when paused (with **Allow
  Mouse** still on), it falls back to a one-shot `mouse-arena --snap`. Toggling
  **Allow Mouse** off immediately returns HTTP 403 and reports
  `arena_camera_available: false` in `get_vitals` mid-session.
- **Runtime mocking**: `mouse-desktop ctl arena mock-frame ...` (or the `arena.set_mock_frame`
  UI API command) injects a deterministic synthetic arena frame for offline UI and
  bridge functional testing without a live RTSP camera.
