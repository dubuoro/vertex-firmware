# The CAN cable pulled and put back (#211, #51)

## Intent

With CANH and CANL open, or shorted to each other, at rest and during a move, both boards do what
`link.md` says, neither blocks, and the link returns without a power cycle.

## Behaviour expected

| Case                       | Main board                                           | Toolhead                             |
| -------------------------- | ---------------------------------------------------- | ------------------------------------ |
| Wires open, at rest        | `toolhead link lost` within 1 s; a move is refused   | Link `DOWN`, state unchanged         |
| Wires back, at rest        | `toolhead link up` within 1 s; a move is accepted    | Link `UP`                            |
| Wires open, during a move  | E-stop, `LinkLost`; the console answers              | Link `DOWN`                          |
| Wires back, after the stop | Stays in `ESTOP`; restart, then `M999`               | Takes the queued `ESTOP` and latches |
| CANH shorted to CANL       | Bus-off, recovered at each pass; the link as above   | As with the wires open               |
| Short removed              | The node transmits again (#51); `link up` within 1 s | Link `UP`                            |

A frame queued before the cut leaves late. It is accepted: a late `ESTOP` only stops, `RESET` is
covered by `link §4`, and a late hello or `SYNC` is replaced by the next one.

## Approaches

- A: describe, test on the host, pull the wires on the bench. A pulled wire does not give a bus-off
  (phase 0, #51), so #51 stays unverified.
- B: A, plus a short of CANH and CANL on the bench and a count of bus-offs in the `-bench` image.
  **Chosen.**
- C: B, plus the transmit queue emptied when the link falls. It changes the TWAI driver use and no
  late frame does harm.

## Changes

- `link.md`: a section on an open or shorted bus, from the table above.
- Host: `VirtualCanBus` gets a cut that holds frames until the wires are back; tests in
  `test_skeleton` for the rows at rest and during a move.
- Bench image of the main board: the bus-offs are counted in the state-change callback and printed
  by a console command. Production images do not change.

## Bench, after approval

The wires are opened and shorted at the terminals of the SN65HVD230 module, away from the 24 V: the
module takes at most 16 V on a bus pin. The short lasts about 1 s, with the machine at rest. The
count of bus-offs is above zero after it, or the run does not verify #51.
