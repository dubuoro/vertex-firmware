# Disabling a driver that lost power (#155)

## Intent

A TMC2209 that lost the 24 V comes back with `IRUN` 31 (datasheet rev 1.09, section 5.2). Its
standstill reduction is chosen by the level of `PDN_UART`, which idles high as a UART, so it is
expected to hold the motor at the run current. This was not measured. Such a driver must not be left
energised, moving or at rest, and the configured current must be the one the motor gets.

It builds on `2026-12-14-driver-poll-design.md` and changes its choice to leave `DRIVER_ENABLE` as
it is and to ask nothing at rest.

## Approaches

| Approach                                 | Trade-off                                                                    |
| ---------------------------------------- | ---------------------------------------------------------------------------- |
| Disable, and ask at rest too             | The three axes are free until the next move                                  |
| Configure again at once and stay enabled | Re-arms a driver that may have shut itself down; the position is lost anyway |

The first was chosen. Z does not drop by its own weight on this machine.

## Design

- A lost driver, however found, disables the drivers. `M998` configures them, and the next move
  enables them.
- The poll of one driver every 100 ms runs whenever the drivers were configured and the latch is not
  set, not only while moving. At rest a loss drops the homed mask and prints `!! driver`; nothing
  else changes.
- After a loss the poll stops until the drivers are configured again: one report, and no 60 ms wait
  on a silent driver at every period.
- A driver that is only asked and does not answer is a lost driver, as today.
- `configure` clears `GCONF.i_scale_analog`: the current follows `IRUN`, `IHOLD` and the sense
  resistor, not the potentiometer of the module.

The toolhead does not use `configure` and is not changed.

## Limits

- Between the return of the supply and the next read, up to 300 ms, the motor gets the reset
  current. A cut shorter than that also leaves the driver enabled until it is asked.
- The conversion to milliamps assumes 0.11 ohm sense resistors. Without VREF scaling the real current
  may be higher than today's: the marking on a module (`R110`) is read before this is merged.

## Verification

Host, on the fake drivers: a loss at rest, around a move and during a move leaves the drivers
disabled; it is reported once; `M998` and a move enable them again; `configure` clears
`i_scale_analog`.

Bench, after approval: `M998 X0 Y0 Z0`, `G1 X10 F600`, cut and restore the 24 V with no further
command, then `DRIVER_ENABLE` reads high.

## Documents

`docs/architecture/state.md` §3 and §4, `docs/architecture/safety.md` §2 and §4,
`docs/architecture/hardware.md` (current scaling).
