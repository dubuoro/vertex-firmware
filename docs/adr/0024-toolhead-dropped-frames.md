# 0024. The dropped frames of the toolhead have a message of their own

Status: Accepted
Date: 2026-12-23
Related: #110, [ADR 0019](0019-toolhead-hello-carries-its-state.md),
[link messages](../architecture/link.md)

## Context

The receive ring of the toolhead holds 8 frames and counts what it refuses. The toolhead has no
console, and the count was read by a bench command alone, so a production image lost frames with
nothing to show it.

## Decision

The toolhead sends `TOOLHEAD_DROPPED` (`0x020`, the count in 4 bytes) when its count changes, at
most once a second, and the main board says it on its consoles.

## Alternatives

- **The bench command alone.** No code, and production stays silent. Rejected.
- **A byte more in `HELLO_TOOLHEAD`.** Repeated every 100 ms, so it cannot be lost. It changes the
  length of the handshake: a main board of the new build ignores the hello of an older toolhead and
  stays in `INIT` instead of going to `ERROR`. Rejected.

## Consequences

- A report lost at a bus-off comes back only with the next drop.
- A report that arrives during an update of the toolhead is ignored, and is not sent again.
- A main board that restarts is not told an unchanged count again.
