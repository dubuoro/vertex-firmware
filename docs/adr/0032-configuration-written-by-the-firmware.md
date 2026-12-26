# 0032. The firmware writes the configuration on SAVE_CONFIG

Status: Accepted
Date: 2026-12-26
Related: #263, [ADR 0014](0014-flash-write-gate.md), [ADR 0031](0031-hotend-target-over-the-link.md)

## Context

The gains a calibration finds have to outlast a reset. The configuration blob was written only from
a PC.

## Decision

Each heater is tuned on the board that drives it, and the toolhead reports its gains over the link.
`SAVE_CONFIG` writes the blob from the main board, through the flash gate, into the copy that was not
read, verifies it and resets the board.

The alternatives were to report the gains for the PC to write, which leaves the calibration
unfinished, to run the relay of the hotend from the main board, a second way to drive that heater
through the link, and to apply the gains without a reset, which breaks the rule that a
configuration takes effect at `init()`.

## Consequences

- A save costs a reset of the main board, and the positions are lost with it.
- A power cut during a save leaves the copy in use whole.
- A blob written by hand with a sequence under the saved one loses to it.
- The toolhead writes no flash.
