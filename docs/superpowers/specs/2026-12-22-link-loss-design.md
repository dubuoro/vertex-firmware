# The main board learns that the toolhead is gone (#208)

## Intent

The link facet of the main board goes `UP` at the handshake and never falls, and the last state the
toolhead reported is kept as if it were current. The refusals of #209, the e-stop across the link
(#210) and the pulled cable (#211) need the loss to be seen.

The toolhead already answers every `HELLO_MAIN` with `HELLO_TOOLHEAD`, sent every 100 ms in `IDLE`
and `ACTIVE` ([ADR 0019](../../adr/0019-toolhead-hello-carries-its-state.md)). Only the main board
changes.

## Approaches

| Approach                                        | Detects                           | Cost                          |
| ----------------------------------------------- | --------------------------------- | ----------------------------- |
| A time limit on the answer that exists (chosen) | Cable, hung or unpowered toolhead | The main board alone          |
| A periodic frame of the toolhead                | The same                          | A new identifier, both boards |
| The error states of the CAN controller          | The cable; a hung toolhead passes | Small, and incomplete         |

## Behaviour

- The link is `UP` while a `HELLO_TOOLHEAD` of the same build arrived in the last 300 ms, three periods,
  the limit the toolhead uses for the main board. Two answers lost in a row are tolerated.
- After 300 ms the link is `DOWN` and the state the toolhead reported is forgotten. The next answer
  sets the link `UP` again.
- In `IDLE` and `ACTIVE` each change is said on both consoles: `toolhead link lost`,
  `toolhead link up`. In the other states no hello is sent, so the link falls without a line.
- During `UPDATE_TOOLHEAD` no hello is sent either: the loss is not said.
- Nothing else changes. No move is refused or stopped here: that is #209.

## Verification

Host, on the virtual bus:

- `DOWN` at 300 ms of silence and not before, and `UP` again on the next answer.
- The toolhead state is forgotten with the link.
- A hello of another build does not keep the link `UP`.
- No line in `ESTOP` or during an update.

Bench, after approval, `-bench` images, nothing moving or heating: `!th stall 800` stops the toolhead's
loop. Expected on the console: `toolhead link lost` within 400 ms of the command (300 ms and one period
of hello), then `toolhead link up`. The limit is written in #208 before it is measured.

## Documents

`link` sections 2, 3 and 5 are corrected.
