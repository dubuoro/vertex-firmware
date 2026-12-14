# Detection of a driver that lost power (#133)

## Intent

A TMC2209 that lost its supply comes back at the microstep of its pins and without its currents, and
the board keeps the axes homed. No move starts or ends unnoticed on such a driver.

## Approaches

| Approach                                 | Trade-off                                                               |
| ---------------------------------------- | ----------------------------------------------------------------------- |
| Ask the drivers before and after a move  | No wiring; a loss and return inside one move is seen only at its end    |
| Ask them periodically, moving included   | Seen within a second; reads keep busy the task that takes a remote stop |
| A sense of the 24 V on an input of a pin | Immediate; wiring and parts on the machine                              |

The first was chosen. The third can be added to it on the assembled machine.

## Design

`GSTAT` of a TMC2209 latches `reset` after a power-on and `drv_err` after a shutdown of the driver,
until they are written back. `configure` clears them as its last write. A driver is **lost** when it
does not answer or either bit is set.

The three drivers are asked at these points, never while steps are put out:

| Point                      | A driver lost                                                       |
| -------------------------- | ------------------------------------------------------------------- |
| `G0` or `G1` from `IDLE`   | the marks of all axes are dropped, `!! driver`, nothing moves       |
| End of a move              | the marks are dropped and `!! driver` is written; `IDLE` as usual   |
| `M24`, the move being held | the held move is dropped, `IDLE`, the marks dropped, `!! driver`    |
| `M998`                     | the marks are dropped; the drivers are configured again in any case |

`M998` is the recovery: it configures the three drivers, then marks the named axes. An axis it does
not name stays unhomed if a driver was lost. A driver that does not take the setup leaves the line
answered with an error and no axis marked by it.

A check takes a few milliseconds of the state task, and at most about 40 ms when a driver is silent.

## Limits

- A loss and return inside one move is seen when the move ends. Until then the driver may run at a
  coarser microstep, and X may travel twice as far.
- A move queued behind the one under way is not checked on its own. A job that keeps the queue fed is
  checked at its first move only, until it drains or is paused; closing this takes the reading while
  moving or the sense of the 24 V.

## Verification

Host: each point of the table, with a simulated power cycle and a silent driver. Bench, after
approval and with the 24 V cut by hand: the drivers do not answer without the supply, report `reset`
after it, and `M998` recovers. The behaviour of `GSTAT` is from the datasheet and is not measured.

## Documents

`docs/architecture/state.md`, the section of `hardware.md` on the driver setup, the phase 2 report.
