# Mouse brain

**Design decision** · Give every client one way to ask “What did Mouse
know when it made this decision?” A controller, a training example and
a conversation can use the same evidence. Mouse keeps its knowledge when
we replace a model. The Pi keeps operating when the host goes away.

The [observation API](observations.md) implements a shared timeline.
The daemon publishes LiDAR, IMU, wheel feedback and optional front
depth. Offline adapters also support acoustic features and media references. [Adding a sensor](adding-a-sensor.md)
shows how to extend it. The rest of this document describes the intended design.
See [Agent memory](agent-memory.md) for the proposed context an LLM could
receive and the knowledge it could contribute.

## A box below the laser

Suppose the fixed time-of-flight sensor sees a 7 cm box 30 cm ahead.
The LiDAR beam passes above it and hits a wall. After Mouse turns, the
box leaves the depth sensor's field of view. Four clients can ask
different questions about the same moment.

| Client | Question | Answer |
| --- | --- | --- |
| Perception experiment | What did each sensor return? | Depth samples at the earlier pose and a laser return from the wall. |
| Local planner | What might intersect the wheels? | A remembered low surface, with age and position uncertainty. A ray above it cannot clear it. |
| Exploration policy | Where should I look next? | Candidate viewpoints with the cost of getting there and what each might reveal. |
| Conversational agent | Is the box still there? | “I saw it before turning. I haven't checked it since.” It can request the supporting observation. |

The observation stays tied to its capture pose. The estimate can change.
A later report that someone moved the box gives Mouse a reason to look
again. Only appropriate physical evidence can clear an obstacle in the map.

## Start with the existing pieces

| Available today | Reuse it for |
| --- | --- |
| [`mouse-brain`](../crates/mouse-brain) | Own the run, sensor windows, odometry, LiDAR localization, grid, sectors and independent scan fix. Record and replay typed observations. |
| [`StreamEvent`](../crates/moused/src/lib.rs) and [`SessionRecord`](../crates/moused/src/session.rs) | Live scan and telemetry events, recorded scan order, pose and calibration changes. The formats carry different fields. |
| [`Navigation`](../crates/moused/src/world.rs) | Adapt the Pi's run for planning, landmark persistence, virtual obstacles, the trail and HTTP responses. |
| [`ExperimentRuntime`](../crates/mouse-sim/src/runtime.rs) | Virtual time, commands, checkpoints, perturbations and scoring. |
| [`PolarObservation`](../crates/mouse-sim/src/polar.rs) and [`NavNet`](../crates/mouse-sim/src/learned_nav.rs) | An existing 111-float feature vector and a trained simulator controller. |

[`GET /perception`](moused.md#inspect-perception) reads the pose, map revision,
laser sectors and sensor ages at one cursor. The existing spatial endpoints
use the same run. Their separate responses can still span several decisions.
The [parked terrain view](live-terrain.md) combines low box returns,
wheel feedback, laser support and tilt from the same snapshot. Tracking it after a turn, planning around
it and remembering it across conversations are separate steps.

## Where the state lives

```text
 Pi sensors       saved session       simulated sensors
      |                 |                     |
      +-------- one adapter per run ----------+
                        |
            ordered events and gaps
        +---------------+
        |               |
        |       estimates over time
        |               +-----------------+
        |               |                 |
   raw windows    features and maps    agent context <--> knowledge base
        |               |                 |
        +--------- policy proposals ------+
                        |
               run-specific executor
```

Use the Rust library (`mouse-brain`) for event ordering, bounded
history and read-only views. The caller supplies time and inputs. Keep device
handles, storage, inference and execution in adapters. A policy receives
only its declared view. The simulator's full room and scorer remain separate.

* **Pi** — The daemon owns live estimates, a short sensor history and the
  [motion supervisor](moused.md). Ingestion never waits for a database,
  network client or model. A slow reader sees a gap.
* **Host** — Keep selected recordings, experiment results and private
  knowledge here. The host can reconstruct views from events and checkpoint
  long runs. Reconnect from a cursor or start with a fresh snapshot and an
  explicit gap. Never queue motion for later delivery.
* **Offline** — Use an isolated run and knowledge namespace for each
  simulation or replay. Seed it with an explicit, versioned selection of
  prior knowledge if the experiment needs it. Writes stay in that namespace.

The daemon owns the authoritative rover run. Desktop follows the pose and
fusion decision carried by each Pi sweep when using Live SLAM and the
standard mount. It retains a session grid for the sweeps it actually saw.
Custom calibration and streams without Pi estimates use a separate session
in the same library. See [Live Rover](desktop.md#live-perception).

Add tracking rules in [`mouse-brain`](../crates/mouse-brain/src/perception.rs).
Keep the device loop, landmarks, user controls and motion authority in their
adapters. Reflex reads the original sensor input independently, including
when localization rejects a sweep.

## Observation API

Each run declares its source, clock, schema and calibration versions, available
channels and operations. The names are illustrative Rust calls.

| Operation | Result |
| --- | --- |
| `open(source, config)` | A run ID and capabilities. Live, replay and simulation have distinct executors. |
| `events(after, limit)` | Ordered input or outcome events and a continuation cursor. Report gaps and expired cursors explicitly. |
| `snapshot()` | A fixed decision point with run ID, last applied cursor, decision time, map epoch and revision, and optional knowledge revision. |
| `observe(point, spec)` | A bounded view plus units, frames, sample ages, validity, uncertainty where known and source references. |
| `candidates(point)` | Viewpoints, routes and costs bound to this decision point. An ID such as A is local to this set. |
| `propose(point, request_id, action)` | A proposed choice. Execution requires a separate capability. Record the proposal even if vetoed. |

A view specification names its version, channels, time window, shape, units,
maximum age and missing-data rule. Examples include a 500 ms encoder and
gyro window, the existing polar vector, a rover-relative map crop and a
list of candidate features. The same specification can feed a Rust policy
or an exported training set. A required channel that the source lacks yields
`unavailable`. Preserve missing and masked samples separately from free
space. Return `expired` when a historical view can no longer be reconstructed.

For example, a policy can first run against the same input as the existing
neural controller. The runner supplies the decision point and executes any
proposal separately.

```text
point = run.snapshot()
view = run.observe(point, PolarV1(goal))
if view.is_usable():
    run.propose(point, request_id, policy.predict(view.features))
```

### Time and place

* Assign a cursor when the runner applies each event. Preserve source
  sequence, capture time and arrival time with their clock domains when
  available. Store the original payload or a reference with a retention
  limit. Duplicates do not count as additional evidence.
* A scan captured before decision 40 but received at cursor 43 is invisible
  at 40. At 43 it can update the estimate using its capture pose. It cannot
  rewrite the input used at 40. Apply this rule to model replies and
  corrections too. Retrieve knowledge at the recorded revision or mark it
  unavailable. A run without that revision gets no later memories.
* Select samples in the requested interval ending at the decision time,
  subject to that cursor. Declare the clock conversion and its uncertainty.
  Without a usable time relationship, return unaligned streams or decline
  the fused view. Never fill a hole with a future sample.
* Record the frame and transform version. Mouse's map uses metres, +X right
  and +Y forward at heading zero, with clockwise headings in degrees.
  The path API uses `dx_m` forward and `dy_m` right. Convert at the boundary.
  A reset or restart creates a new map epoch even if revision numbers repeat.
  Use old coordinates only with a known transform or after relocalization.

## From decisions to training examples

Store the decision point, observation specification and inputs, policy
version, proposed action, accepted or vetoed action and reason, commands
actually sent, measured response, outcome and next decision point. Keep
unknown fields explicit. An accepted request alone cannot establish movement.
Keep future labels, reward functions and simulator truth on the scoring side.

| Experiment | Inputs at decision time | Target or score |
| --- | --- | --- |
| Predict slip | Recent encoder ticks, gyro and past commands | Difference between wheel travel and independently measured chassis travel, with quality flags |
| Learn to steer | 36 sectors × 3 values plus relative goal direction and distance | Proposed speed and yaw rate, compared with the scripted controller |
| Pick a viewpoint | Current map, remembered objects, candidate routes and costs | Newly observed area, travel and vetoes after the choice |

Replay can compare predictions and proposed actions against a recorded
trajectory. For a different action, branch a simulator from a checkpoint
and generate new observations. Split training and evaluation by run or
layout before drawing overlapping windows. Record seeds, versions, input
selection and exclusions so the comparison can be repeated.

Simulation can step a virtual actuator. Replay can log a proposal only.
In live mode, compare new policies in shadow mode first. A separately
authorized dispatcher selects one proposal, checks freshness, validates
its goal against the current map and hands it to the Pi. Reject expired
or incompatible proposals. Deduplicate retries by run and request ID.
The Pi retains final control over motion, Reflex, expiry and stopping.
Memory writes, model availability and host latency stay off that path.

## Grow one experiment at a time

1. **Prove the read path offline.** Run [the comparison](observations.md).
   Its [regression test](../crates/mouse-cli/src/brain/tests.rs) checks the
   existing session reader at each decision, including a gap, a delayed
   scan and a map reset.
2. **Discuss bounded agent memory before implementation.** Review the
   [two-chat exercise](agent-memory.md#two-chats-and-a-reset) and decide
   which information can persist, who can change it and how to forget it.
3. **Add evidence as needed.** Extend the parked terrain view with depth tracks through
   new view specifications. Replay the box example with a turn, a sensor
   outage and a return visit. Require the right evidence before retiring a
   track. Compare policies on identical checkpoints.
4. **Observe live before acting.** Measure lost events, memory use, view
   latency and disagreement with the existing controller under load and
   host disconnect. Review actuation separately.
