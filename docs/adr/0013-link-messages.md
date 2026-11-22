# 0013. Link messages: an identifier for each message and direction, and a handshake that requires equal builds

Status: Accepted
Date: 2026-11-22
Related: #30, #70, [ADR 0004](0004-global-state-model.md), [ADR 0006](0006-extruder-step-delivery.md),
[ADR 0012](0012-host-policies.md), [link messages](../architecture/link.md)

## Context

The walking skeleton (#30) is the first code that sends a frame other than the extruder stream of
the spike. No document fixed an identifier, and `update.md` listed the check of the version of the
other board at the handshake as not decided. The boards version together, so a mismatch is a boot
failure ([conventions](../architecture/conventions.md) §9), and the toolhead must protect itself
whatever the main board runs ([state](../architecture/state.md) §5).

Alternatives considered:

- **One identifier for each message and the direction in a field of the payload:** fewer
  identifiers, but a filter in hardware cannot separate the two directions and the field costs a
  byte of an 8-byte frame.
- **Only a protocol version at the handshake, with a compatible range:** accepts builds that differ,
  but opens the case of a board with an old meaning of a safety message.

## Decision

One 11-bit identifier for each message and each direction, in order of arbitration priority: `ESTOP`,
`RESET`, `SYNC`, `HELLO_MAIN`, `HELLO_TOOLHEAD`. The handshake is an exact match of one 32-bit
identifier of the firmware build; any difference leaves both boards in `ERROR`. The toolhead answers
every hello with its own identifier, so that a mismatch is told from silence.

## Consequences

- A stop is the frame of highest priority on the bus, and a board that receives it sends none back,
  so two boards cannot echo one another.
- A build of one board cannot run with a build of the other, also not for a harmless change. The
  update of the toolhead ([update](../architecture/update.md)) is the way to make them equal.
- The identifier of the build is a parameter of each composition root; how a target produces it is
  not decided (#73).
- Revisit if the exact match makes the update of one board without the other necessary, in which
  case a protocol version with a compatible range replaces it.
