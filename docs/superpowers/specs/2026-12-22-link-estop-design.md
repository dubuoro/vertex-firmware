# The e-stop across the link, timed on the machine (#210)

## Intent

An e-stop of either board stops the other. Phase 0 timed it on the spike images; the figure is taken
again with the product on the wiring of this machine.

## Approaches

Main to toolhead needs no code: the mark of `M112` on GPIO 2, and the LED of the toolhead on PB3,
which the bench image lights in the receive interrupt.

Nothing raises a stop of the toolhead today: a failed assertion sends no frame, and the toolhead has
no heater to protect. A bench command, `!th estop`, latches the toolhead as a protection of its own
would, after lighting the LED. From there the path is the product's.

## Method and limit

Written in #210 before measuring: ten runs in each direction, each during a move of X, and 1 ms from
the first mark to the effect on the other board. Phase 0 had 20 ms and measured 0.08 to 0.14 ms; 20 ms
would also pass a stop that went through the loop of the state task.

| Analyser | Signal                   |
| -------- | ------------------------ |
| D0       | GPIO 2, mark of `M112`   |
| D1       | GPIO 8, `DRIVER_ENABLE`  |
| D2       | PB3, LED of the toolhead |
| D3       | `STEP` of X              |

## Limits

The toolhead has no output that can be on in this phase: its latch is timed, not an output cut.
