# 0015. A failed assertion halts the board with the watchdogs fed, and does not reset it

Status: Accepted
Date: 2026-12-04
Related: #93, #26, [conventions](../architecture/conventions.md) §4, [hardware](../architecture/hardware.md) §1.2

## Context

A failed assertion cuts the outputs, records the failure and halts (conventions §4). The handlers
looped with the watchdogs on, so a board reset after their timeout and restarted at `INIT`. During
a reset of the main board `DRIVER_ENABLE` floats for about 0.95 s and read low, which is enabled
(hardware §1.2, #26), so each assertion would have enabled the drivers again.

Alternatives considered:

- **Keep the reset:** the board comes back, reports the record at boot and takes commands. Every
  assertion enables the drivers for about 0.95 s, and a fault that repeats resets the board in a loop.
- **Stay halted with the outputs cut:** only a power cycle or the reset button leaves. The board
  does not come back by itself.

## Decision

Both boards stay halted. The halt loop feeds the watchdogs, so they stay on and a reset is not the
way out. Watchdogs are not disabled (non-negotiable 1): what leaves the halt is the reset button or
a power cycle.

- **Main board:** the loop feeds the two hardware watchdogs that a halt would otherwise trip, the
  task watchdog and the interrupt watchdog, by register writes. The assertion can come from an
  interrupt, where no task can feed anything. The other core keeps running. The latch is tripped:
  a state task that still runs moves to `ESTOP`, and a halted one is stood in for by a task of the
  other core that sends the `ESTOP` to the toolhead (link §4).
- **Toolhead:** the loop feeds the independent watchdog. The extruder enable is cut and the status
  LED is lit, as in `ESTOP`.

## Consequences

- No assertion enables the drivers through a reset, and a repeating fault stops at the first one.
- The board stays down until someone resets it, and the watchdog no longer protects against a hang
  inside the halt loop itself, which is a few register writes.
- The record of the failure is read after the reset or the power cycle, as before.
- Not measured on a board: that the main board stays halted for longer than the timeout of both
  watchdogs, with the assertion forced in a task and in an interrupt, and the state of the driver
  pins after it (#93).
