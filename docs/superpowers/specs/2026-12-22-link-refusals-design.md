# The main board acts on a toolhead that is gone or stopped (#209)

## Intent

Since #208 the main board sees the link fall, and it holds the state the toolhead reports in its
hello. Neither refuses or stops anything. A move without the toolhead has no use once there is
extrusion, so the behaviour is chosen for that machine now and not changed again in phase 6.

## Approaches

For a move under way when the toolhead is lost:

| Approach                       | Gains                        | Costs                                                       |
| ------------------------------ | ---------------------------- | ----------------------------------------------------------- |
| The queued moves finish        | Small                        | Motion without extrusion; changed in phase 6                |
| Brake, hold, resume with `M24` | Keeps the position           | New rules; with a heater on the toolhead latches and undoes |
| E-stop (chosen)                | One rule, kept in the phases | The position is lost; both boards need a reset              |

A toolhead with the heater on and no link latches by itself ([state](../../architecture/state.md) §5),
and its `ESTOP` reaches the main board when the bus returns, so a held move could not be resumed in
the case that matters.

## Behaviour

The toolhead is unavailable when the link is `DOWN`, or when its last hello reported `ESTOP` or
`ERROR`.

| Main board                               | On an unavailable toolhead                              |
| ---------------------------------------- | ------------------------------------------------------- |
| A move, a paused move or a homing exists | E-stop                                                  |
| At rest                                  | No effect until a `G0`, `G1` or `G28`, which is refused |

- The refusals are `!! toolhead link down`, `!! toolhead in estop` and `!! toolhead in error`, on the
  console of the line. A latched main board answers as it does today.
- `M112`, `M999`, `M998` and `UPDATE_TOOLHEAD` are not refused for this: they are the way out, or
  they move nothing. `M24` needs no check, since a loss under a pause has already latched.
- The e-stop for a fallen link has the reason `LinkLost` and sends its `ESTOP` frame. With the cable
  out the frame stays with the controller and reaches the toolhead when the cable returns.
- The e-stop for a reported state has the reason `Remote` and sends no frame: the toolhead is stopped.
- Both consoles say why: `toolhead link lost` as today, `toolhead in estop` or `toolhead in error`.
- A silence shorter than the limit does nothing. The hardware of the CAN retransmits a frame that
  failed and each board recovers its controller from bus-off.

The limit stays at 300 ms (`proto::LINK_TIMEOUT`), three periods of the hello. A move at 30 mm/s
goes on for about 9 mm before the stop.

## Limits

- A toolhead that resets and answers again within 300 ms is not seen: it takes the next hello as its
  handshake and reports `IDLE`. It has no extruder and no heater yet; phase 6 has to close this.
- False stops at 300 ms were not looked for under load. The bench run below does it.

## Verification

Host, on the virtual bus:

- Each refusal, for `G1` and `G28`, and the move accepted again when the toolhead answers.
- `M999`, `M998` and `UPDATE_TOOLHEAD` are not refused.
- E-stop on a fallen link during a move, a pause and a homing; none at 299 ms, none at rest.
- E-stop on a reported `ESTOP` and `ERROR` during a move, with no frame back.
- The existing tests that advance time during a move answer the hello.

Bench, after approval, with the limits written in #209 before measuring:

- A long move and `!th stall 800`: the e-stop within 400 ms of the command.
- 30 minutes of long moves with the web interface connected: no `toolhead link lost`.

## Documents

- ADR 0023: the e-stop on a lost or stopped toolhead. It replaces point 4 of ADR 0019, by which the
  main board does not act on the state reported.
- `link` sections 2, 3 and 5, `state` section 5 and `safety` sections 2 and 3 are corrected.
