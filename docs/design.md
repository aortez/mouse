# Research direction

Mouse starts with a simulated room on a workstation. The first experiment
checks one line of sight at a time. [Two Boxes](two-boxes.md) compares a
simulated sweep with a real LD19 recording. The following milestones describe
the intended design.

## A physics playground

Build a top-down room in Rapier 2D with editable walls, boxes and a rover
with a measured footprint. Use a fixed physics step, a virtual clock and
seeded trials. Run the same simulation through a headless API, the CLI
and an egui desktop client. Support manual driving, pause, single-step
and faster-than-real-time evaluation.

Model the left and right drive commands separately. Measure acceleration,
stopping distance, turn response and lateral slip on the physical rover.
Use those measurements to tune a replaceable drive model. Test straight
runs, pivots and arcs on held-out trials.

Simulate a rotating LiDAR at its front mounting offset. Include the rear
gimbal-mount occlusion and per-sample timing. Preserve the distinction between
a measured hit, a masked direction and a missing return. Use the first
stationary cardboard survey to check the simulated geometry.

## What a brain can know

The [Mouse brain design](brain.md) defines the proposed observation API
for live runs, simulation and replay. [Agent memory](agent-memory.md)
covers conversation compaction, a shared knowledge base and on-demand
perception. Both distinguish existing behavior from the next experiments.

Keep world truth, sensor observations and the robot's belief separate.
Only the simulator and scorer see the full layout. Derive a brain's inputs
from the same timestamped observations available on the rover. Keep
polar encoders, recurrent memory and occupancy grids replaceable.

Start with reaching and stopping at a goal. Compare scripted and learned
controllers from identical initial states. Add narrow passages, occlusions
and exploration as each new question calls for a gym. Track collisions,
stopping error and completion time alongside success.

## Reproduce a failure

Keep the original inputs, timestamps, event order, calibration, configuration
and seed. A saved test case should identify its source interval, the state
needed at the start, any overrides and a checkable outcome.

- **Replay** reconstructs a run in the recorded order.
- **Experimentation** changes how the same observations are interpreted.
- **Simulation** generates new observations after a different action.
  A survey of fixed stations can also reveal a chosen recorded viewpoint,
  without inventing the journey between stations.

The first hardware integration reads stationary LiDAR recordings. The
[motion supervisor](supervisor.md) shares its decision code between a
virtual clock on the host and a short wheels-clear session on the Pi.
The Pi owns command expiry and the stop path. Replay, offline workbench
modes and the read-only recorder have no path to the wheel controller.
