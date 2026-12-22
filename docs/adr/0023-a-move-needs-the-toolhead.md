# 0023. A move needs the toolhead

Status: Accepted
Date: 2026-12-22
Related: #209, [ADR 0019](0019-toolhead-hello-carries-its-state.md),
[ADR 0012](0012-host-policies.md), [link messages](../architecture/link.md)

## Context

The main board sees the link fall after 300 ms without an answer of the toolhead, measured on the
bench at 240 to 250 ms from the stall of its loop (#208), and holds the state the toolhead reports.
Point 4 of ADR 0019 left open what it does with them. From phase 6 the toolhead drives the extruder,
and a move without it is of no use.

## Decision

The toolhead is unavailable with the link `DOWN` or with `ESTOP` or `ERROR` as its last reported
state. An unavailable toolhead stops the main board with an e-stop when a move, a paused move or a
homing exists, and has a new move or homing refused when the board is at rest. This replaces point 4
of ADR 0019.

## Alternatives

- **The queued moves finish.** The smallest change, and one to be undone with the extruder.
  Rejected.
- **Brake, hold and resume.** Keeps the position. A toolhead with its heater on and no link latches
  by itself, and its `ESTOP` reaches the main board when the bus returns, so the held move could not
  be resumed in the case that matters. Rejected.

## Consequences

- A loss of 300 ms during a move loses the position, and both boards need a reset.
- At rest the loss latches nothing: the toolhead can be powered off or updated.
- A toolhead that resets and answers again within 300 ms is not seen. Phase 6 has to close this.
- False stops at 300 ms were not looked for under load.
