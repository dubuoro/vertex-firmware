# 0025. The toolhead leaves the ERROR of a mismatch on a hello of its own build

Status: Accepted
Date: 2026-12-23
Related: #178, [ADR 0013](0013-link-messages.md), [link messages](../architecture/link.md)

## Context

A toolhead reset while the main board ran another build refused its hello and went to `ERROR`, with
no exit but an e-stop or the loss of its power. A main board that then came up with the matching
build reached `IDLE` and refused every move with `toolhead in error`.

## Decision

A toolhead in `ERROR` for a mismatch applies `clear` on a `HELLO_MAIN` carrying its own identifier.
The cause is resolved, which is what `clear` asks for ([state](../architecture/state.md) §3). An
`ERROR` with another cause is not cleared by it.

## Alternatives

- **No `ERROR` for a mismatch, the toolhead stays in `INIT`.** Less code, and the status LED no
  longer shows the mismatch. Rejected.
- **A documented order of the update.** No code, and a reset in another order still leaves the
  toolhead refused. Rejected.

## Consequences

- The wire form does not change.
- The main board in `ERROR` for a mismatch sends no hello: it still needs a reset of its own.
