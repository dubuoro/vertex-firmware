# Phase 6: bench runbook

The bench check of #229: the steps of the extruder on the toolhead against the steps of the main
board. Flashing and moving need approval.

The scripts, the configuration blob and the captures are in the session folder of the bench PC, not
in the repository.

## 1. Safety, before any power

- Both heaters and their cartridges disconnected. No filament.
- The extruder driver stays disabled by the firmware (#228).
- X moves 167.4 mm from its MIN switch. The other axes do not move.
- A switch within reach cuts the motor supply.

## 2. Wiring

| Analyser | Signal                           |
| -------- | -------------------------------- |
| D0       | STEP_X, GPIO 15 of the main      |
| D1       | STEP mirror, PB4 of the toolhead |
| GND      | common ground                    |

PulseView closed. Main board on USB (COM5), CAN to the toolhead, motor supply on.

## 3. Images and configuration

The stored configuration is of an older version, so it is saved and written again.

```powershell
pio run -e stm32g0-bench
pio run -e esp32s3-bench
pio pkg exec -p tool-esptoolpy -- esptool.py --chip esp32s3 -p COM5 read_flash 0x24000 0x2000 <session>\config_before.bin
pio run -e esp32s3-bench -t upload --upload-port COM5
pio pkg exec -p tool-esptoolpy -- esptool.py --chip esp32s3 -p COM5 write_flash 0x24000 <session>\config_v3.bin
```

Then, on the console, `UPDATE_TOOLHEAD`. The blob is `tools/config_bench.json` with sequence 1000.

## 4. Moves and capture

`G28 X` first, before the capture: it steps X alone.

X has 80 steps/mm and E 418.5, so 41.85 mm of X and 8 mm of E are both 3348 steps: step k of one is
step k of the other.

```powershell
C:\Python313\python.exe spikes\can-link\tools\capture.py 40 8000000 skew <session>
```

While it records, each line after the move of the one before has ended:

```gcode
G92 E0
G1 X41.85 E8 F600
G1 X0 E0 F600
G1 X167.4 E32 F9000
G1 X0 E0 F9000
```

The last two run at 12,000 steps/s, near the design rate of 13,000.

```powershell
C:\Python313\python.exe <session>\analyze.py <session>\skew-<stamp>-8000kHz.bin 8000000
```

Passes when the four moves have equal counts and every pair of edges is within the limit written in
#229 (100 us). Then `!th pass` for the longest pass of the state task, against the 20 ms deadline.

## 5. Stop

`G1 X167.4 E32 F600`, and `M112` at about half way: STEP on D1 stops with STEP_X, and the console
reports no `toolhead stopped the extruder`. The other stop paths are #231.

## 6. After

Both boards are left on the `-bench` images. The results go in #229.

## 7. Every stop (#231) and the longest pass (#232)

Wiring of §2, plus D2 on PB3 of the toolhead, the mirror of its LED. The extruder motor is
connected, with no filament and no heater. A marked point on its shaft shows that it turns.

The limits are written in the issues before the run. "Last edge" is the last STEP edge of a channel.

| Case                  | How it is made                      | Passes when                                                        |
| --------------------- | ----------------------------------- | ------------------------------------------------------------------ |
| Pause                 | `M25` in a move, then `M24`         | D0 and D1 end within 100 us of each other; equal counts at the end |
| E-stop of the main    | `M112` in a move                    | Last edges of D0 and D1 within 100 us                              |
| E-stop of the tool    | `!th estop` in a move               | D1 ends at most 1 ms after D2 rises, D0 at most 10 ms after it     |
| CAN wires pulled      | CANH and CANL only, the power stays | D1 ends at least 150 ms before D0 and has no later edge            |
| Reset of the main     | Its reset in a move                 | D1 ends from 0 to 25 ms after D0                                   |
| Reset of the toolhead | Its reset button in a move          | No step of D1 after the reset; D0 ends at most 400 ms after D1     |

The move is `G1 X146.475 E28 F600`, after `G28 X`, and `F150` in the cases made by hand. It puts
11,718 steps on each channel, which the limit of 100 us needs: with unequal counts the steps of the
two axes are rounded at different places, and E stands up to one of its steps from X. After each case both boards are brought back to
`IDLE` and X is homed again. The pin of a board in reset is not driven: an edge of D1 or D2 while
the toolhead restarts is told from a step by its width.

The analyser has no channel on the bus: the 20 ms deadline is seen as such in the reset of the main
board alone, and with the wires pulled only as the lead of D1 over D0, which ends at the link
timeout of 300 ms.

The pass of #232: `!th pass` once to clear the value of the boot, which holds the setup of the
driver, then `G1 E300 F1800` (30 mm/s, 12,555 steps/s, the most the configuration allows), then
`!th pass`. It passes at 10 ms or less, a tenth of the watchdog of 100 ms.
