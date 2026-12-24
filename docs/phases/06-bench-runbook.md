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
