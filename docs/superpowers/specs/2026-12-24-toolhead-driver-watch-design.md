# Watch of the toolhead driver (#241)

## Intent

A TMC2209 of the toolhead that resets or shuts itself down while the MCU stays up keeps running with
its reset current and microstep, and the print goes on. The loss is to be noticed, the driver
disabled and the print stopped.

## Approaches

The toolhead side is the same in both. They differ in how the main board stops.

- **1, chosen:** as a lost driver of the main board. The move is dropped with no e-stop, the drivers
  are disabled and moves are refused until `M998`. Recovers without a reset; the axes lose their
  mark although only the extruder failed.
- **2:** as the other stops of the extruder. An e-stop if the move under way carries E, otherwise a
  message only. It needs a reset, and a print at rest is stopped only by its next move with E.

## Design

**Toolhead.** With the driver set up and the latch not tripped, `GSTAT` is read every 100 ms, with a
step armed or not. A set reset or error bit is a loss at once; no good reply is a loss after three
tries, one a pass, so that the state task is never held for more than one transfer (the stream has a
deadline of 20 ms). A loss disables the driver, stops the player and owes `STREAM_STOPPED` with the
new reason `DriverLost` (6). The driver is not set up again while `DRIVER` says that the drivers of
the main board are enabled.

**Main board.** `DriverLost` does what a lost driver of its own does, whether the move under way
carries E or not, and at rest too: it says `!! toolhead driver lost`.

## Verification

- Host: a reset, a shutdown and a silent driver during a move; line noise; no new setup while the
  drivers are enabled; recovery with `M998`.
- Bench, after approval: the loop with the read during an extrusion (no false loss, no deadline).

## Not in this work

- What happens to a hot nozzle after a print stops with no e-stop (phase 7).
