# Refusal of a move of an axis that is not homed (#126)

## Intent

The travel limits hold only if the position is true. A move of an axis whose position is not known is
refused, and until homing exists (#124), and on a bench without switches, the position is declared by
the operator.

## Today

A target outside `min_mm` to `max_mm` is already refused and tested on the host. The position starts
at zero and every axis moves from boot. The homed mask exists, is cleared by an e-stop and is never
set.

## Approaches

| Approach                              | Trade-off                                                                   |
| ------------------------------------- | --------------------------------------------------------------------------- |
| A command that declares the position  | Works on every image, explicit; a wrong position can be declared            |
| Unhomed moves in `-bench` images only | Simplest; the image tested behaves unlike the one in use                    |
| A key for each axis in the blob       | Wipes the stored configuration; a wrong value removes the protection unseen |

The first was chosen.

## Design

`M998 X.. Y.. Z..` declares the position of the named axes, in mm, and marks them homed. No step is
put out. It is not `G92`: print files send `G92` to set an offset.

| Line                                          | Answer                        |
| --------------------------------------------- | ----------------------------- |
| `M998` from `IDLE`, every value in the travel | `ok`                          |
| `M998` with a value outside the travel        | `!! travel`, nothing changes  |
| `M998` with no axis, or with a feed           | refused by the parser         |
| `M998` outside `IDLE`, a paused move included | `!! rejected`                 |
| `G0`, `G1` naming an axis that is not homed   | `!! not homed`, nothing moves |

The motion queue takes the declared position before any later move. The mark of an axis is lost by an
e-stop and by a reset, as `state.md` states. Homing (#124) marks the axes it homes and moves them
without this check.

## Not in scope

Homing, relative moves, `G92`, and clearing a mark from the console.

## Verification

Host: both refusals, the declared position followed by a move with its exact step count, `M998`
refused while moving and paused, the marks lost on an e-stop. The machine check of the issue, a move
past the travel, waits for the assembled machine.

## Documents

`docs/architecture/state.md`; the phase 2 report.
