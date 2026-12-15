# Asking the drivers while moving (#133)

## Intent

The checks around a move do not see a loss and return inside it, and a job that keeps the queue fed
is checked at its first move only. The drivers are also asked while a move is under way.

It builds on `2026-12-14-motor-supply-loss-design.md`, which chose the checks around a move and left
this one out. It was taken up because the board has no sense of the 24 V.

## Approaches

| Approach                                  | Trade-off                                                           |
| ----------------------------------------- | ------------------------------------------------------------------- |
| The state task reads one driver at a time | Small; a remote driver disable may wait for a read                  |
| A task of its own for the drivers         | The state task never waits; two users of one wire, and more to sync |
| The three drivers at once, less often     | Longer pauses of the state task for the same period                 |

The first was chosen. The state task is the one user of the driver UART, the step fill runs on the
other core, and a remote stop ends the steps from the CAN interrupt, without that task.

## Design

While the activity is `MOVING`, held included, one driver is asked every 100 ms, in turn: each one
every 300 ms. Nothing is asked in other states.

| Reading                                         | What follows                           |
| ----------------------------------------------- | -------------------------------------- |
| `reset` or `drv_err` in a reply with a good CRC | lost at once                           |
| No reply, or a bad one                          | asked again; lost after three in a row |

The three tries apply to the checks around a move too, so line noise does not take the marks.

A driver lost during a move ends it as a lost driver on `M24` does: the step output is stopped
without braking, the queue and what is held are dropped, the marks are dropped, `IDLE`, `!! driver`.
It is not an e-stop: no reset of the board is needed, `M998` recovers. The position is already lost,
so braking would not keep it. Lines that follow are refused as not homed.

The period and the number of tries are constants of the firmware.

## Cost

A reading is about 1.1 ms at 115200 baud, computed and not measured: about 1% of the state task's
time, waiting. A silent driver takes up to 40 ms a try, up to about 120 ms once.

## Limits

- A loss and return shorter than the period leaves the driver at a coarser microstep until it is
  asked, up to 300 ms: at 50 mm/s, up to 15 mm more on X.
- A console `M112` waits for a reading under way.

## Verification

Host: a power cycle inside a move and inside a fed queue stops the output within 300 ms; a silent
driver stops it; one and two failed transfers do not; a held move is dropped.

Bench, after approval: the rate of failed readings over long moves, before the three tries are relied
on, and the longest fill unchanged. With the 24 V cut by hand during a move, the output stops.

## Documents

`docs/architecture/state.md` §3, the phase 2 report.
