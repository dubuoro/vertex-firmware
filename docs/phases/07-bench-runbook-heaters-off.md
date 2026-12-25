# Phase 7 bench runbook: heaters off on a stop, a lost link and a reset

Verifies #259. Flashing needs approval. **The hotend heater is disconnected for the whole run**, and
its thermistor too: 99 kOhm between PA3 and ground at the thermistor connector stands in for it.

## Setup

- Both boards on the `-bench` images of the same commit. No filament in the extruder.
- Analyser D0: PD3 on the RGB header of the toolhead, the mirror of the gate. D1: `STEP` of X. D2:
  `DRIVER_ENABLE`. Ground to the boards. Nothing of the analyser on the heater terminal.

## Levels

D0 is high while the gate is on. `STEP` reads high from a reset of the main board until the firmware
configures it ([safety](../architecture/safety.md) §4), which marks the reset.

## Steps

After a step that ends in a stop both boards are reset: the main board first, then `M999` for the
toolhead. `!th heat 100` gives 20 s before the runaway stop, and the fault is made within them.

| Step | Command          | Action                    | Expected                                        |
| ---- | ---------------- | ------------------------- | ----------------------------------------------- |
| 1    | `!th heat 100`   | `M112`                    | D0 falls                                        |
| 2    | `!th heat 100`   | pull the CAN cable        | D0 falls                                        |
| 3    | `!th heat 100`   | reset the main board      | D0 falls within 310 ms of the rise of D1        |
| 4    | `!th heat 100`   | `!th stall 200`           | the toolhead resets and D0 is low once it is up |
| 5    | `!th heat 100`   | reset the toolhead (NRST) | D0 is low once it is up                         |
| 6    | see the sequence | none                      | `!th pass` under 10 ms                          |

Step 3 meets 310 ms by the link timeout alone, so the time from D1 to D0 is written down. Under
200 ms the cut is that of `MAIN_BOOT`, since the timeout cannot fire before 300 ms less one `SYNC`
period. From 200 ms up, `MAIN_BOOT` was not exercised on the bench and rests on the host test.

Sequence of step 6, after a fresh reset of both boards: `!th pass` once, which clears the passes of
the boot and of the driver setup, then `!th heat 100`, `M998 X0 Y0 Z0`,
`G1 X20 E20 F300`, then `!th pass` before the 20 s end.

## Not covered

The level of the gate during a reset of the toolhead: D0 shows only what the firmware writes. It
rests on the 10 kOhm pull-down of the board ([hardware](../architecture/hardware.md)).
