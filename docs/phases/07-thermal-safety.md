# Phase 7: Thermal and safety

Status: DONE

## Scope

Both heaters driven, each behind its protection, with the fans of the toolhead, the calibration of the
gains and the temperature commands. The exit criteria are in [the plan](README.md). The SD card, the
jobs and a print with filament were not part of the phase.

## Built

- The toolhead cuts the hotend on a bad sensor, an over-temperature, no rise and a lost link (#258).
- A stop, a lost link, a hung loop and a reset leave both heaters off. The main board says it is
  starting, so that the toolhead cuts the hotend at once (#259,
  [ADR 0029](../adr/0029-main-board-says-it-is-starting.md)).
- The fans of the toolhead: the part cooler follows the moves, with a minimum duty and a start kick,
  and the hotend fan follows the temperature (#260, [ADR 0030](../adr/0030-fan-follows-the-move.md)).
- The main board sends the hotend target and gains, and the toolhead holds it by PID (#261,
  [ADR 0031](../adr/0031-hotend-target-over-the-link.md)).
- The bed is driven by the main board at 1 Hz, under the protections of the hotend, and its integral
  waits while it rises fast (#262, #168).
- `PID_CALIBRATE` and `SAVE_CONFIG` (#263,
  [ADR 0032](../adr/0032-configuration-written-by-the-firmware.md),
  [ADR 0033](../adr/0033-gains-of-the-bed.md)).
- `M104`, `M105`, `M109`, `M140`, `M190` and the temperatures in the web interface (#264). The
  temperature reported is a mean (#280).

## Measurements

All runs on the bench machine, 2026-12-25 and 26. Builds are named in each issue.

### Protection of the hotend (#258)

`-bench` images of `82de354`, heater disconnected, 99 kOhm on PA3.

| Fault          | Result                                        |
| -------------- | --------------------------------------------- |
| No rise        | `hotend runaway` after 20.01 s                |
| Open sensor    | `hotend sensor`, count 4095                   |
| Short          | `hotend sensor`, count 4                      |
| 300 Ohm across | `hotend over temperature`, count 254          |
| `M112`         | Gate low                                      |
| CAN unplugged  | Gate low with the toolhead powered, not timed |

- The limit of 100 ms from a fault to the gate off was not measured. It stands on the code: the sensor
  is read every 10 ms, one bad reading trips and the gate goes off in the same call.
- With the ground end of the resistor open and the analyser on it, the count stayed at 4050 to 4059,
  under the open limit of 4076. A leak of some tens of kOhm on an open sensor can read as a very cold
  hotend.
- The time of the ADC conversion was not measured, and no capture of the faults was kept (#68, not
  planned).

### Stops and resets (#259, #269, #262, #168)

- Reset of the main board with the hotend heating: gate low after 240.6 ms, by the timeout of the
  link. `MAIN_BOOT` was not exercised on the board.
- A hung loop (`!th stall 200`) and the reset pin of the toolhead: gate low once the toolhead was up.
  Its level during the reset was not measured.
- Longest pass of the toolhead loop while heating and moving: 1,292 us, limit 10 ms. After ten
  resets: 1,373 to 1,390 us.
- Bed: `M112` with the gate on, gate low 100 us after the line left the console; hung state task, low
  after 100 ms and through the reset of the watchdog at 5 s.
- Bed, open and shorted sensor: e-stop. Over-temperature: e-stop, with a limit set under the room
  temperature. CAN unplugged at 40 degC: the bed target was cleared, with no e-stop.
- Gate of the bed at reset: never high through a watchdog reset; over USB and at power-up, only pulses
  of one sample inside the boot. A supply of the logic from 24 V was not tried.

### Fans (#260)

- The part cooler starts from rest at 10% with no kick and at 4% with a kick of 100 ms or 50 ms, ten
  starts of ten each. The machine runs a minimum of 5% and a kick of 80 ms, not repeated ten times.
- Not run on the board: the thresholds of 50 and 45 degC of the hotend fan in the run of #260, and
  `M106` between moves. Both have host tests.

### Hold of the targets (#261, #262, #263, #280)

| Heater                    | Gains (Kp, Ki, Kd)  | Peak (degC) | Band (degC)    |
| ------------------------- | ------------------- | ----------- | -------------- |
| Hotend, 60 degC           | 20.4, 1.53, 76.5    | 65.5        | 59.9 to 60.3   |
| Hotend, 200 degC          | 20.4, 1.53, 76.5    | 204.5       | 199.7 to 200.4 |
| Hotend, 230 degC          | 20.4, 1.53, 76.5    | 233.6       | 229.4 to 230.5 |
| Hotend, 200 degC          | 14.109, 0.719, 69.4 | 204.6       | 199.7 to 201.2 |
| Bed, 60 degC, part fan on | 22.948, 0.829, 0    | 61.9        | 58.9 to 60.9   |
| Bed, 60 degC, fan off     | 22.948, 0.829, 0    | 60.9        | 59.4 to 60.9   |

- The limits were 198 to 202 degC with a peak of 205 for the hotend at 200 degC, and 59 to 61 degC with
  a peak of 63 for the bed. With the fan at full, one reading of 332 was under 59 degC.
- The plain formula of the relay left the bed at 58.9 to 61.0 degC, which decided ADR 0033.
- The machine keeps the earlier gains on the hotend and the calibrated ones on the bed.
- No target over 230 degC was run, and the thermistors were not checked against another thermometer.
- The mean of 500 ms read 199.9 to 200.1 degC over one minute, against 199.8 to 200.2 with single
  readings.

## Bugs found

On the bench:

- The setup of the driver blocked the toolhead for about 19 ms at its boot and dropped frames (#269).
- The part cooler and the hotend fan were on each other's pin (#272).
- The chart of Mainsail flickered at each status update (#278).
- The bed peaked at 63.3 degC for a target of 60 degC, until its integral waited (#262).
- A fault of the bed was also printed as one of the hotend on the bench image (#262); the fix is
  checked on the host alone.

## Architecture changes (deltas applied to docs/architecture/)

- `safety.md`: the protections of both heaters, the gate of the bed and what was not measured.
- `link.md`: the frames of the target, the gains, the fan, the calibration and the start of the main
  board.
- `gcode.md`: the temperature, fan and calibration commands.
- `configuration.md`: the fan and heater values and the write by the firmware.
- `hardware.md`, `state.md`: the pins of the heaters and fans and the stops.

## Carried forward

- The flash gate of the toolhead, with its first writer (#118,
  [ADR 0034](../adr/0034-toolhead-flash-gate-deferred.md)).
- The outputs of both boards in a brown-out (#166).
- A line passed to the board can take the answer of the script line (#276).
- A target over 230 degC, a second thermometer and a run with filament are not measured.
