# 0019. The toolhead hello carries its state, and the main board repeats its hello

Status: Accepted; point 4 superseded by [0023](0023-a-move-needs-the-toolhead.md)
Date: 2026-12-15
Related: #98, [ADR 0012](0012-host-policies.md), [ADR 0013](0013-link-messages.md),
[link messages](../architecture/link.md)

## Context

The main board sent `HELLO_MAIN` only in its own `INIT`, and the answer of the toolhead carried
the identifier of its build and nothing else. Two cases followed:

- A toolhead restarted by the reset command (`M999`) under a main board in `IDLE` was in `INIT`,
  where it neither heats nor moves the extruder, and waited for a `HELLO_MAIN` that never came
  again until the main board restarted.
- A main board that restarted with the toolhead in `ESTOP` took the answer, equal in identifier, for
  a toolhead that was ready.

## Decision

1. `HELLO_TOOLHEAD` is five bytes: the four of the identifier and the top-level state of the toolhead
   (`TopState`, one byte). A frame of four bytes, or with a state past `ESTOP`, is of no message.
   The toolhead answers with the state it is in once the hello is handled, so a toolhead in `INIT`
   that takes an equal identifier answers `IDLE`.
2. The main board sends `HELLO_MAIN` after each `SYNC`, in `IDLE` and `ACTIVE`, at the same period
   (100 ms), once and with no retry: the next period asks again.
3. The main board keeps the last state reported by a toolhead of its own build and exposes it
   (`toolheadKnown()`, `toolheadState()`). It leaves `INIT` for an equal identifier whatever the state
   reported: a toolhead in `ESTOP` must not keep `M999` out of reach.
4. The main board does not act on the state reported. What it refuses while the toolhead is in
   `ESTOP` or `ERROR` (a heating command, the start of a job) is not decided here.

## Alternatives

- **The periodic hello alone**, with no state: heals the restarted toolhead and leaves the latched
  one looking ready. Rejected.
- **A periodic status frame of the toolhead**, in an identifier of its own: gives the main board a
  base for the link going `DOWN`, which `link` §5 leaves open, but it needs a decision on what the
  main board does when the link falls (ADR 0012) that is not asked for here. Left for then.
- **The toolhead repeating its hello in `INIT`** until answered: no load in steady state, but a
  state machine on the toolhead, and a frame lost to a bus-off leaves the stall as it was.
  Rejected.

## Consequences

- One frame more every 100 ms in each direction: two frames of about 100 bits each with the stuffing,
  about 0.2 % of the bus at 1 Mbit/s, computed and not measured.
- A silence of the toolhead does not clear the state the main board holds, and the link facet of the
  main board is not changed by this ([link messages](../architecture/link.md) §5).
- The wire form of `HELLO_TOOLHEAD` changed. The boards version together, so a mismatch of forms is
  the mismatch of builds that the handshake already refuses.
- Not run on a board.
