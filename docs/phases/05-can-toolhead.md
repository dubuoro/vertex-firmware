# Phase 5: CAN and toolhead

Status: DONE

## Scope

The link between the two boards as it is used: the loss of the toolhead, the e-stop across the link,
the resets of either board and the update of the toolhead. The exit criteria are in
[the plan](README.md).

## Built

- The main image carries the toolhead image of the same sources, and `UPDATE_TOOLHEAD` writes it over
  Katapult from `INIT`, `IDLE` or `ERROR` (#212, [ADR 0022](../adr/0022-toolhead-image-in-the-main-image.md)).
- The toolhead is built before the main board, in the same CI job; a toolhead image of other sources
  fails the build of the main board.
- A bootloader faked on the virtual bus covers the update on the host, with interruptions and faults.
- The main board marks the link `DOWN` after 300 ms without an answer of the toolhead to its hello,
  forgets the state the toolhead had reported, and says `toolhead link lost` and `toolhead link up`
  (#208). The protocol and the toolhead did not change.
- With the link `DOWN`, or the toolhead reporting `ESTOP` or `ERROR`, the main board stops with an
  e-stop under a move, a pause or a homing, and refuses a move or a homing at rest
  (#209, [ADR 0023](../adr/0023-a-move-needs-the-toolhead.md)).
- The bench command `!th estop` latches the toolhead as a protection of its own would (#210).
- The toolhead sends the count of the frames its full receive ring refused when it changes, and the
  main board says `toolhead can rx dropped N` (#110,
  [ADR 0024](../adr/0024-toolhead-dropped-frames.md)).
- A toolhead in `ERROR` for another build returns to `IDLE` on a hello of its own build (#178,
  [ADR 0025](../adr/0025-toolhead-leaves-a-mismatch.md)).
- The watchdog of the toolhead is 100 ms. The bench command `!th pass` reads the longest interval
  between two passes of its loop (#167).

## Measurements

Bench, 2026-12-22, `-bench` images, build `c5711c39`, toolhead image of 9,248 bytes. Times are those
of the lines on the serial console.

| What                                                                   | Result                                          |
| ---------------------------------------------------------------------- | ----------------------------------------------- |
| Update from a mismatch (`ERROR`), from `enter` to `ok`                 | 1.2 s; the main board resets and reaches `IDLE` |
| Configuration page of the main board, before and after that update     | identical, byte for byte                        |
| Main board reset 0.4 s after `update: write`                           | it restarts in `INIT`                           |
| The command typed again, toolhead not power cycled                     | `connect`, then no reply after 2.5 s            |
| The command typed after the power of the toolhead was cut, from `INIT` | `ok` in 0.8 s, then `IDLE`                      |

Loss of the toolhead, the same day, `-bench` images, build `2a25ac70`, with `!th stall 800`, which
stops the loop of the toolhead for 800 ms. The limit of 400 ms was written in #208 before the runs.
Three runs, times from the command as sent by the PC, read in steps of 10 ms.

| What                 | Result        |
| -------------------- | ------------- |
| `toolhead link lost` | 240 to 250 ms |
| `toolhead link up`   | 810 ms        |

A first run read the serial port in steps of 200 ms and is not counted. The loss comes before 300 ms
from the command because the limit runs from the last answer, up to a period of hello earlier.

A toolhead gone under the main board, the same day, `-bench` images, build `781cc36b`. The limits, a
stop within 400 ms and no false stop in 30 minutes, were written in #209 before the runs.

| What                                                                     | Result                   |
| ------------------------------------------------------------------------ | ------------------------ |
| `!th stall 800` during a move of X, from the command to `ESTOP`, one run | 263 ms                   |
| `G1` after a reset of the main board, the toolhead still latched         | `!! toolhead in estop`   |
| 30 minutes of moves of X and Y at 100 mm/s, Mainsail open                | 932 moves, no link lost  |
| `M999` from `IDLE`: the link while the toolhead restarts                 | lost and up 250 ms apart |

The e-stop across the link, the same day, `-bench` images, build `a59857bc`, on the wiring of the
machine, analyser at 8 MHz, ten runs in each direction, each during a move of X at 50 mm/s. The limit
of 1 ms was written in #210 before the runs.

| What                                                            | Result        |
| --------------------------------------------------------------- | ------------- |
| Mark of `M112` of the main board to the latch of the toolhead   | 212 to 222 us |
| The same mark to `DRIVER_ENABLE` high                           | 103 to 105 us |
| Latch of the toolhead to `DRIVER_ENABLE` high                   | 661 to 752 us |
| Last `STEP` edge of X, from the first mark, in either direction | At most 83 us |

The latch of the toolhead is read from its LED. From the toolhead the time holds a pass of its loop,
the frame and the receive interrupt of the main board; the share of each was not measured.

CANH and CANL opened and shorted by hand at the terminals of the SN65HVD230 module, 2026-12-23,
`-bench` images, build `f608a962`, one run of each. The limits were written in #211 before the runs.

| What                                                                        | Result                                       |
| --------------------------------------------------------------------------- | -------------------------------------------- |
| Wires open at rest, about 13 s, and back                                    | `link lost`, then `link up` alone            |
| Bus-offs counted with the wires open                                        | 0                                            |
| `M115`, `G1` and `G28` with the wires open at rest                          | answered; both moves `!! toolhead link down` |
| Wires open during a move of X: first repeated frame to `DRIVER_ENABLE` high | 202 ms                                       |
| `G28 X` after the wires were back and only the main board was reset         | `!! toolhead in estop`; `M999` cleared it    |
| CANH shorted to CANL about 1 s at rest: bus-offs counted                    | 26                                           |
| The same short: `link lost` to `link up`                                    | 1.0 s, then `G28 X` ran                      |
| Frames the toolhead's receive ring refused, read after the short            | 2 (#110)                                     |

The analyser read `CAN_RX` and `DRIVER_ENABLE` at 4 MHz. The instant a wire opens is not recorded, so
the loss at rest was not timed, and `link up` after a wire or the short is removed was not timed
apart from the removal. The 2 refused frames were not traced to their cause.

The dropped frames of the toolhead, 2026-12-23, `-bench` images, build `da8e4bb7`, at rest, the
toolhead updated with `UPDATE_TOOLHEAD`, one run of `!th stall 800`. The expected result was written
in the design before the run. Times are those of the serial console.

| What                                   | Result                   |
| -------------------------------------- | ------------------------ |
| `!th rx` before the stall              | 0                        |
| Command to `toolhead can rx dropped 8` | 0.81 s, one line in 12 s |
| `!th rx` after it                      | 8                        |

Bench, 2026-12-23, `-bench` images, toolhead on build `5dc35c2c` with the fix, main board changed
between that build and `da8e4bb7` of before it. The state of the toolhead was read from its status
LED.

| What                                                                  | Result                                       |
| --------------------------------------------------------------------- | -------------------------------------------- |
| Toolhead power cycled, then the main board `da8e4bb7` reset           | main board `ERROR`, LED of the toolhead 8 Hz |
| Main board `5dc35c2c` flashed, toolhead neither flashed nor restarted | main board `IDLE`, LED of the toolhead dark  |

Bench, 2026-12-23, `-bench` images, main board in `IDLE` unless said. The limit of 10 ms for the
longest pass was written in #167 before the measurement.

| What                                                                               | Result                                        |
| ---------------------------------------------------------------------------------- | --------------------------------------------- |
| Longest pass: at rest for 60 s, in bursts of bench and console lines, after `M112` | 53 to 54 us                                   |
| The meter with a stall of 5 ms and of 80 ms                                        | 4,419 us; 79,742 and 79,401 us                |
| Stall of 80 ms with the watchdog at 100 ms                                         | no reset                                      |
| Stall of 200 ms, six resets                                                        | reset; link lost, and up about 0.6 s after it |
| Frames refused by the receive ring of the toolhead after five of those resets      | 1 or 2                                        |

## Bugs found

In the review, before the bench:

- The bench image took the answer of the bootloader for its own `!th query` and never passed it on.
- A command half sent was started again after its time limit, which leaves the bootloader deaf.
- A restart asked over the web reset the main board during an update.
- The design sent zeros to complete a cut command; the phase 0 report had measured that this does not
  help, and none are sent.
- A line read in the pass where the link ran out was accepted and then stopped by an e-stop, with the
  board at rest (#209).

After the phase was closed:

- The toolhead refused one or two frames at each boot (#221). The CAN was started before the
  watchdog, and the burst queued in the main board arrived while the start of the watchdog was
  waited for. The CAN is now started last. Bench, 2026-12-23, `-bench` images, build `2c41ddff`:
  no frame refused in five resets by `!th stall 200`.

## Architecture changes (deltas applied to docs/architecture/)

- `link.md`: the toolhead hello, the link facet of the main board, the toolhead unavailable, the
  report of dropped frames and the exit of a mismatch.
- `update.md`: the update from the main board, its order and the rules for the host.
- `safety.md`: the stop across the link and its times, and the watchdog of the toolhead at 100 ms.

## Carried forward

- Questions of the toolhead spike that are not exit criteria: where the configuration of the
  toolhead is stored, the option bytes, a loss of power inside the write of the stub and the
  footprint with the thermal and extrusion code (#24).
- The longest pass is measured again with the extruder and the heaters in the loop (phases 6 and 7).
- A reset of the main board inside a command leaves the bootloader deaf until the power of the
  toolhead is cut, as accepted in [ADR 0010](../adr/0010-toolhead-update.md). One run was made.
- A toolhead that resets and answers again within 300 ms is not seen (#209, phase 6).
