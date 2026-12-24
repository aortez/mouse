# Agent memory

**Proposed harness behavior** · Each turn should feel like another visit
with the same Mouse. A new model can learn what Mouse has experienced.
A new conversation can start without rereading every previous one.

Today Playtime can resume a compacted conversation, read and replace a
16 KiB notes file, and request a map with **Body**, **Space**, **Experience**
and **Purpose**. Recent action outcomes live in the process. Mouse keeps
landmarks separately on the Pi. This design connects those pieces to the
[brain's observation API](brain.md#observation-api). It introduces no new
tools or storage on its own.

## Three sources of context

| Source | What belongs here | Lifetime and owner |
| --- | --- | --- |
| Conversation | What the user asked, choices made, open questions and the latest complete exchanges | Playtime owns a bounded summary and recent turns for this conversation. |
| Knowledge base | Names, preferences, useful episodes, hypotheses and corrections, with evidence | A private host store scoped to the operator and robot. Selected entries can span chats and model changes. |
| Perception and action history | Current body state, pose, map, sensor ages, last actions and vetoes | Mouse supplies a fresh view for this run. Retained recordings support historical questions. |

An agent may remember “I saw a box near the rug” long after the raw scan
expires. It must be able to tell the user that the scan is gone and the
present location is unknown. The note cannot establish current clearance.

## Assemble the next turn

1. **Resume the conversation.** Keep the current user request intact.
   Compact older complete exchanges into one replacement summary covering
   decisions, unresolved tasks, corrections and references to important
   evidence. Keep tool calls paired with their results. A summary can say
   that a move was requested even when its outcome is unknown.
2. **Refresh automatically.** Read the latest passive snapshot and changes
   since the last cursor. Include motion state, missing or stale sensors,
   relevant map changes and recent outcomes. On a gap, fetch a new snapshot
   and flag the missing interval. If disconnected, label the last known
   state with its age. Never replay a tool call on resume.
3. **Retrieve selectively.** Use the current purpose, named objects and
   location when registered. Read at the decision's knowledge revision.
   Filter by scope and access before ranking. Prefer explicit corrections,
   relevant evidence and recency. Deduplicate repeated references and
   include unresolved conflicts. Record the selected entry versions and
   omitted counts with the decision.
4. **Compose the four existing sections.** Body and Space reflect current
   observations. Experience includes the summary, recalled entries and
   outcomes with their sources. Purpose comes from the current request.
   Mark historical material as data. It cannot grant access, resume an old
   mission or override current instructions.

### Spend a finite budget

The harness first reserves room for instructions, tools, the user request,
retained exchanges, a reply and a safety margin. Use the model's accounting
for text and images. Recheck the budget after each tool result. For
example, with **4,096 tokens remaining for memory**, we could try this split.

| Allocation | Tokens |
| --- | ---: |
| Current body, map summary and sensor health | 1,024 |
| Conversation summary | 1,024 |
| Recent outcomes | 512 |
| Recalled knowledge | 512 |
| Reserve for requested evidence | 1,024 |

These are adjustable ceilings. Count each part once, including any summary
already in the harness context. Bound tool rounds and total retrieval per
turn. An oversized map can return a small crop or a reference. Trim optional
history and low-ranked recall first. Preserve uncertainty, warnings and
the current request. If the minimum context cannot fit, return an explicit
limit and withhold action proposals.

## Read more on demand

* `recall(point, query, scope, limit)` returns matches with stable IDs,
  versions, source, age and evidence availability. Follow a reference for a
  bounded excerpt, observation window or map crop at the original decision.
* `observe(point, spec)` reads data already available at that point. An
  expired reference stays expired. A current image cannot silently replace
  a missing historical one.
* `request_observation(kind, max_age, deadline)` can ask a capable source
  for fresher evidence. Return a qualifying cached observation, wait for
  the next passive sample, or take an explicitly permitted stationary
  snapshot. Return the actual capture time and a new decision point, or a
  reason such as offline, unavailable or timed out. Replay cannot acquire
  new data. Reading memory never pans the camera or drives Mouse.

## Contribute knowledge

The model can save something worth carrying into the next chat without
waiting for compaction. Keep summaries local to their conversation and
the existing notes file as a scratchpad. Import selected notes with their
origin recorded.

| Proposed operation | Effect |
| --- | --- |
| `remember(request_id, entry)` | Save a small, scoped claim or episode and return its ID and version. A retry of the same request returns the same result. |
| `revise(id, expected_version, change)` | Add a correction with its author and evidence. Reject a stale edit and return the current version for review. |
| `forget(id)` | On an authorized deletion, remove the content from retrieval and derived indexes and invalidate cached summaries that quote it. |

Each entry records its subject, claim, kind, author, scope, creation time,
time of observation if known, references and review or expiry rule.
Spatial references include a map epoch. For example, a model could write
this synthetic entry after the [box observation](brain.md#a-box-below-the-laser).

```json
{
  "subject": "box near the rug",
  "claim": "A low surface was visible before the turn. It may still be there.",
  "kind": "hypothesis",
  "evidence": [{"run": "demo", "cursor": 40, "map_epoch": 2}],
  "review": "next observation covering the same patch"
}
```

The harness records the actual author, scope and time and checks access to
the cited evidence. Each committed change advances the store revision.
Distinguish direct observations, user reports and model inferences.
A model can revise its own hypothesis and link a user's correction.
Repetition through compaction adds no independent support. Preserve
evidence for competing interpretations. A memory write cannot change
calibration, remove a keep-out, edit a sensor event or command a motor.

### Bound stored knowledge too

Choose limits for entry size, total bytes and entry count per scope, including
old revisions. For a first test, try 1 KiB per entry, 128 entries and 64 KiB
total. Keep images and scans under separate recording retention limits.
Expire temporary entries first, then remove superseded versions and the
least recently used unpinned entries. Report evictions. Only the operator
can pin entries. If protected entries consume the budget, return `full`.
Never turn a failed write into a claim that Mouse will remember.

On correction, update retrieval and mark dependent summaries for refresh.
On deletion, prevent old summaries from repopulating the entry. State the
scope of deletion. Independently retained chat transcripts and recordings
have their own controls. Keep private content out of published fixtures.
Simulated memories cannot enter a live conversation by default.

## Two chats and a reset

Use a scripted caller and synthetic events. Run the same sequence with
a full allowance and a deliberately small one.

1. **First chat.** At cursor 40 Mouse sees the low box. Turn away. Save the
   hypothesis above twice with the same request ID. Expect one entry.
   Compact and resume. The agent should report a past observation and
   current uncertainty. No tool action repeats.
2. **Second chat.** Start a fresh conversation after a map reset. Recall
   the hypothesis by name. Without a transform, its old coordinates cannot
   be a navigation goal. Ask for a closer look while disconnected. Expect
   an explicit unavailable result and no camera or drive commands.
3. **Correction.** The user reports removing the box. Link that report,
   refresh the summary and reject a competing edit based on the prior
   version. Only a later observation covering the patch can update current
   occupancy. The original decision at 40 still uses the earlier inputs.
4. **Limits.** Fill the store with protected entries. A further write
   reports `full`. Shrink the context until optional memories drop out,
   then below the minimum. Check the omission counts and absence of action
   proposals. Forget the entry and verify that neither recall nor a
   resumed summary brings it back.
