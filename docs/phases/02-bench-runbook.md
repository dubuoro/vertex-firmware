# Phase 2 bench runbook: what is merged and not run on a board

The checks of #95, #98, #110, #124, #126, #133 and #26 on the bench, with one motor loose on X and no
assembled machine. Nothing here was tried yet. Each step that flashes, powers or moves needs approval
for that run.

## 1. What this run cannot show

- The machine criteria (#123, #124, #125 and #126 on the machine): they need the assembled machine.
- The minimum block time (#130): no configuration within 50 mm/s reaches it, and a console does not
  deliver one-step moves fast enough. It waits for G-code streaming (phase 3).
- The flash gate of the toolhead (#118), which `tools/check_toolhead_flash.py` covers in the build.
- A brown-out: it needs a supply that can be dipped.

## 2. Safety and supply

- Both heaters and their cartridges disconnected. X: one motor, loose, with a mark on the shaft.
- The motor supply is 12 V, except in section 9, which uses 24 V. It is changed with every board
  unpowered, USB included.
- **Before the first 24 V:** check on the built boards what the supply input feeds besides VM, and
  that the parts on it are rated for 24 V. [hardware](../architecture/hardware.md) does not state it.
- A switch within reach cuts the motor supply.
- The end stop inputs are 3.3 V. They are wired to ground only, never to a supply.

## 3. Wiring

| Analyser | Signal                  |
| -------- | ----------------------- |
| D0       | STEP_X, GPIO 15         |
| D1       | DIR_X, GPIO 16          |
| D2       | STEP_Y, GPIO 6          |
| D3       | X_MIN, GPIO 11          |
| D4       | STEP_Z, GPIO 4          |
| D6       | `DRIVER_ENABLE`, GPIO 8 |
| GND      | common ground           |

A normally closed switch between X_MIN and ground stands for the end stop: pressing it is the
trigger. It is connected with the main board unpowered. Capture at 4 MHz or more.

## 4. Build and flash

Both boards take the `-bench` images of one clean checkout of `main`. Note the commit and the build
identifier.

```powershell
pio run -e esp32s3-bench
pio run -e stm32g0-bench
Get-Content .pio\generated\vertex_build_id.h
```

- Backups first: [phase 1 runbook](01-bench-runbook.md) section 5.
- Toolhead: over DFU, section 6 of that runbook, with `.pio\build\stm32g0-bench` in place of
  `.pio\build\stm32g0` and the stub made from that image. The image it holds now does not take the
  boot request.
- Main board: `pio run -e esp32s3-bench -t upload --upload-port COM5`. The configuration blob is kept:
  its format did not change since `8846427`.
- Boot with the motor supply on. Expected: `vertex <identifier> bench`, `init status 0`, `IDLE`.
  Wait 20 s before the first command.

## 5. Toolhead: bootloader, restart and dropped frames

| Step | Do                                     | Expected                                                         | Issue |
| ---- | -------------------------------------- | ---------------------------------------------------------------- | ----- |
| 5.1  | `!th rx dropped`                       | `th rx dropped 0`                                                | #110  |
| 5.2  | `!th stall 600`, then `!th rx dropped` | A count above 0. Note the states of both boards                  | #110  |
| 5.3  | `M999`, wait 2 s, `M999`               | `ok` twice; the toolhead LED blinks and goes dark each time      | #98   |
| 5.4  | `M112`, then reset the main board only | Main board `IDLE`, toolhead LED still lit                        | #98   |
| 5.5  | Power cycle both boards                | Both `IDLE`                                                      |       |
| 5.6  | `!th boot`, then `!th query`           | `th uuid` ending in `429e349a711a`                               | #95   |
| 5.7  | Power cycle both boards                | Both `IDLE`: the application is still there after the bootloader |       |

## 6. End stops (#124), 12 V

### 6.1 Nothing connected

With the switch disconnected, `G28 X`. Expected: the X motor moves 4 mm away from the minimum (320
STEP pulses), then `!! homing` and `IDLE`. **Stop the run if it moves the other way first.**

### 6.2 With the switch

A retract of 4 mm leaves 0.2 s to release the switch. A copy of `tools/config_bench.json` with, on
the three axes, `homing_retract_mm` 20 and `homing_slow_mm_s` 2 gives 1 s of retract and about 12 s
of slow approach. It is written as in section 7 of the phase 1 runbook, and the original is written
back after section 8.

| Step | Do                                                                                | Expected                                                   |
| ---- | --------------------------------------------------------------------------------- | ---------------------------------------------------------- |
| a    | `G28 X`; press and release during the fast approach and again during the slow one | Stops at each press; `IDLE`; `G1 X10 F600` accepted        |
| b    | `G28 X`; press during the fast approach and hold                                  | Retract of 20 mm, then `!! homing`; no move toward minimum |
| c    | `G28 X`; `M112` during the fast approach                                          | `ESTOP`, `DRIVER_ENABLE` high                              |
| d    | Power cycle both boards, then a, five times                                       | Five passes, never `ESTOP`                                 |
| e    | a, with the switch on GPIO 12 and `G28 Y`, then 13 and `G28 Z`                    | The same, read on STEP_Y and STEP_Z (no motor)             |

On the captures: the time from the edge on D3 to the last STEP edge (the spike measured 11 us at
most), and any level change on D3 other than the presses.

### 6.3 Noise

With the switch closed and not touched, long moves of X (`G1 X100 F3000` and back, ten times), with
the switch wires beside the motor wires. Count the pulses on D3 and their widths. This decides whether
a time filter is added.

## 7. Travel (#126), 12 V

`M998 X0 Y0 Z0`, then `G1 X250 F600`. Expected: `!! travel`, no STEP edge. The same with `X-1`.

## 8. Put the configuration back

Write the blob of `tools/config_bench.json` again, and boot.

## 9. At 24 V

Power everything off, change the supply, power on. `init status 0` and `IDLE` again.

| Step | Do                                                                | Expected                                             | Issue |
| ---- | ----------------------------------------------------------------- | ---------------------------------------------------- | ----- |
| 9.1  | `M998 X0 Y0 Z0`, `G1 X10 F600`, `G1 X0 F600`                      | 800 STEP pulses each way; the mark returns           | #126  |
| 9.2  | Cut the motor supply at rest, restore, `G1 X10 F600`              | `!! driver`; after `M998` the count is exact again   | #133  |
| 9.3  | Cut it during `G1 X100 F1800`                                     | `!! driver`, `IDLE`                                  | #133  |
| 9.4  | Cut and restore as briefly as the switch allows, during a move    | `!! driver`. Note the length of the cut from STEP    | #133  |
| 9.5  | Reset the main board ten times, STEP X, Y, Z and D6 captured      | Note every STEP pulse, its width and D6 at that time | #26   |
| 9.6  | Unplug and plug the USB of the main board with 24 V on, ten times | The same, and whether the shaft mark moved           | #26   |

## 10. After the run

- Power off. Write in each issue: commit, build identifier, supply, what each row gave, and what was
  not run.
- Add the measurements to [02-motion-xyz](02-motion-xyz.md).
- An issue is closed only if every part of its own verification ran.
