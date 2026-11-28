# Phase 1 bench runbook: the walking skeleton

The run of #30, #74 and #75 on the bench: flash both boards, boot to `IDLE`, one long move on X from
the serial console, then `M112` during another. It also observes the fix of #89.

Written for the firmware with the console command `M999` and the status LED of the toolhead. Note
the commit that is flashed. Nothing here was tried yet, the flashing steps included. Each step that
flashes, powers or moves the machine needs approval for that run.

## 1. What this run cannot show

- **The driver of the extruder.** PD2 is disabled from the start, since the skeleton never enables the
  extruder, and it reaches no header: the stop of the toolhead is seen in its state, not at the pin.
- The state of the toolhead is read by eye on its status LED, with no timing: a blink of about 1 Hz in
  `INIT`, a fast one in `ERROR`, lit in `ESTOP` and after a failed assertion, dark in `IDLE`. The `ok` of `M999` says only that the
  controller of the main board took the frame; the LED says whether the toolhead restarted.
- **A main board that restarts goes to `IDLE`** with a toolhead still in `ESTOP`, and a toolhead that
  restarts stays in `INIT` under a main board in `IDLE` (#98).
- The steps are counted by the logic analyser. The firmware does not use the PCNT.
- Not in this run: the forced underrun of #90, the flash writes of #38 and #91, a bus-off (#51).

## 2. Safety, before any power

- Both heaters and their cartridges disconnected. PB13 (#97) and GPIO 38 float.
- X: one motor, loose on the bench, with a mark on the shaft. Y and Z: no motor. A motor is not
  connected or disconnected with the board powered.
- `DRIVER_ENABLE` floats for about 0.95 s at each reset and stays low (enabled) after a move until the
  next reset or stop, with X at 440 mA.
- A switch within reach cuts the motor supply.
- With the power off, measure: between CAN_H and CAN_L (about 60 Ohm with both terminations), and
  from PB13 to ground (the measurement of #97). Note both values.

## 3. Wiring

| Analyser | Signal                  |
| -------- | ----------------------- |
| D0       | STEP_X, GPIO 15         |
| D1       | DIR_X, GPIO 16          |
| D2       | STEP_Y, GPIO 6          |
| D4       | STEP_Z, GPIO 4          |
| D6       | `DRIVER_ENABLE`, GPIO 8 |
| GND      | common ground           |

- Main board on USB (console and flashing, COM5 on the bench PC). CAN to the toolhead.
- Toolhead on USB for DFU, and powered as in the phase 0 link spikes. Whether USB alone powers its
  CAN transceiver was not checked.
- Motor supply (VM) 12 V. The drivers do not answer on the UART without it.
- PulseView closed: it holds the analyser.

## 4. Build, on the PC (no hardware)

In PowerShell, in the repository, with a clean tree at the commit above:

```powershell
pio run -e esp32s3
pio run -e stm32g0
C:\Python313\python.exe tools\make_config_blob.py tools\config_bench.json build\config.bin
C:\Python313\python.exe -c "open('build/stub.bin','wb').write(open('.pio/build/stm32g0/firmware.bin','rb').read(8))"
Get-Content .pio\generated\vertex_build_id.h
```

- Both images come from one checkout, so the identifier is one. Note the value printed: section 8
  expects it.
- Check `tools\config_bench.json` against the bench before building the blob. For this run the values of
  X count: 80 steps/mm (a motor of 200 steps at 1/16, 40 mm for each turn), inverted, 880 mA to run.
- `pio run -t upload` is not used for the toolhead: it is refused.

## 5. Backups (reads the flash, writes nothing)

Each run has a folder of its own, so that a second attempt does not write over the backup of the
first: **the oldest folder holds what the boards had before this firmware.** The sections below use
`$run`, `$py`, `$esp` and `$dfu`, so they are typed in one PowerShell window.

```powershell
$run = "D:\vertex-backups\" + (Get-Date -Format "yyyyMMdd-HHmmss")
New-Item -ItemType Directory $run | Out-Null
$py = "$HOME\.platformio\penv\Scripts\python.exe"
$esp = "$HOME\.platformio\packages\tool-esptoolpy\esptool.py"
$dfu = "$HOME\.platformio\packages\tool-dfuutil\bin\dfu-util.exe"
& $py $esp --chip esp32s3 --port COM5 --baud 921600 read_flash 0 0x1000000 $run\main.bin
```

Toolhead in DFU: hold BOOT, press and release RESET, release BOOT.

```powershell
& $dfu -l
& $dfu -a 0 -d 0483:df11 -s 0x08000000:131072 -U $run\toolhead.bin
```

Check that Katapult is there, the first 3,772 bytes being the build that was installed:

```powershell
C:\Python313\python.exe -c "import sys; a=open(sys.argv[1],'rb').read(3772); b=open(r'D:\katapult\out\katapult.bin','rb').read(); print(a==b)" $run\toolhead.bin
```

**Stop if it prints `False`.** Without Katapult the image does not start.

## 6. Flash the toolhead

In the order of [update](../architecture/update.md) §3: the launch stub erased first, the image
written and read back, the stub written last. With no valid stub the toolhead stays in the
bootloader, so a run that stops half way is repeated from the start of this section. Without
`:leave`, which ends in an error on this board. **Each read back is compared before the next step.**

Erase the stub, with 8 bytes of `0xFF` at its address:

```powershell
C:\Python313\python.exe -c "open('build/blank.bin','wb').write(bytes([255])*8)"
& $dfu -a 0 -d 0483:df11 -s 0x08002000 -D build\blank.bin
& $dfu -a 0 -d 0483:df11 -s 0x08002000:8 -U $run\stub-erased.bin
C:\Python313\python.exe -c "import sys; print(open(sys.argv[1],'rb').read()==bytes([255])*8)" $run\stub-erased.bin
```

The image, and its read back:

```powershell
$size = (Get-Item .pio\build\stm32g0\firmware.bin).Length
& $dfu -a 0 -d 0483:df11 -s 0x08002800 -D .pio\build\stm32g0\firmware.bin
& $dfu -a 0 -d 0483:df11 -s "0x08002800:$size" -U $run\image-read.bin
C:\Python313\python.exe -c "import sys; print(open(sys.argv[1],'rb').read()==open(sys.argv[2],'rb').read())" .pio\build\stm32g0\firmware.bin $run\image-read.bin
```

The stub, its read back, and Katapult once more:

```powershell
& $dfu -a 0 -d 0483:df11 -s 0x08002000 -D build\stub.bin
& $dfu -a 0 -d 0483:df11 -s 0x08002000:8 -U $run\stub-read.bin
C:\Python313\python.exe -c "import sys; print(open(sys.argv[1],'rb').read()==open(sys.argv[2],'rb').read())" build\stub.bin $run\stub-read.bin
& $dfu -a 0 -d 0483:df11 -s 0x08000000:8192 -U $run\bootloader-after.bin
C:\Python313\python.exe -c "import sys; a=open(sys.argv[1],'rb').read(3772); b=open(r'D:\katapult\out\katapult.bin','rb').read(); print(a==b)" $run\bootloader-after.bin
```

- **All four comparisons print `True`.** Otherwise do not press RESET: repeat this section, or restore
  (section 12).
- Press RESET once. Twice in a row enters the bootloader.
- `& $dfu -l` lists no device afterwards, and the LED blinks about once a second (`INIT`). The pin of
  the LED reads high from the reset until the image takes it. A LED lit and not blinking is a failed
  assertion.

## 7. Flash the main board and its configuration

```powershell
pio run -e esp32s3 -t upload --upload-port COM5
& $py $esp --chip esp32s3 --port COM5 erase_region 0x24000 0x2000
& $py $esp --chip esp32s3 --port COM5 write_flash 0x24000 build\config.bin
```

The upload writes the bootloader, the partition table, `otadata` and the application at `0x40000`.
The erase clears both copies, so that nothing left from before is chosen.

## 8. Boot and handshake (no motion)

Motor supply on first. Open the console, then reset the main board:

```powershell
pio device monitor -p COM5 -b 115200 --echo
```

Expected: `vertex <identifier>` (section 4), `init status 0`, `INIT`, `IDLE`.

| Seen                          | Meaning                                                                                        |
| ----------------------------- | ---------------------------------------------------------------------------------------------- |
| `init status 7`               | No valid configuration copy (section 7)                                                        |
| `init status 25` or `27`      | A driver does not answer on the UART (VM off, wiring); 27 is also a missing `config` partition |
| `init status 26`              | A driver did not take a write                                                                  |
| `INIT` and no `IDLE`          | No answer of the toolhead: CAN, its power, or it did not start                                 |
| `ERROR` after `init status 0` | The two images are of different builds                                                         |
| `last assert <id> line <n>`   | An assertion failed before this boot: stop and report it                                       |

The LED of the toolhead goes dark with the `IDLE` of the main board; a fast blink is `ERROR`.

Also read on the analyser: `DRIVER_ENABLE` high, no STEP edge.

## 9. One long move, there and back

Capture first (it records 40 s at 4 MHz), then type the line:

```powershell
C:\Python313\python.exe spikes\step-generation\tools\capture.py 40 4000000 skeleton-move
```

```text
G1 X40 F600
```

Wait for `IDLE`, look at the mark, then:

```text
G1 X0 F600
```

| Check                      | Expected                                          |
| -------------------------- | ------------------------------------------------- |
| Console                    | `ok`, `ACTIVE`, `IDLE` for each line, no `assert` |
| Motion                     | One turn in about 4 s, then one turn back         |
| Mark                       | Where it started after each move                  |
| STEP_X rising edges        | 6,400 in the capture (3,200 each way)             |
| STEP_Y and STEP_Z          | None                                              |
| DIR_X                      | Low going to 40, high coming back                 |
| Reset or watchdog messages | None (#89: the fill runs in the interrupt)        |

Count the edges, with `0`, `2` or `4` for the channel:

```powershell
C:\Python313\python.exe -c "import sys; d=open(sys.argv[1],'rb').read(); c=int(sys.argv[2]); print(d.translate(bytes((i>>c)&1 for i in range(256))).count(b'\x00\x01'))" <capture.bin> 0
```

**Stop here** if the count differs, the mark does not return or the board resets. Cut the motor supply.

## 10. `M112` during a move

A new capture, then `G1 X200 F600` (20 s, five turns), and `M112` about 5 s into it.

| Check                          | Expected                                          |
| ------------------------------ | ------------------------------------------------- |
| Console                        | `ok` for each line, then `ESTOP`                  |
| Motion                         | Stops at once                                     |
| `DRIVER_ENABLE`                | High, and stays high                              |
| STEP_X                         | Fewer than 16,000 edges, none after the stop, low |
| Time from last edge to disable | Note it: the firmware aborts first, then disables |

The LED of the toolhead is lit and stays lit.

Then type `G1 X10 F600`: expected `!! rejected` and no edge.

## 11. `M999`

After section 10, with the main board in `ESTOP`:

1. Type `M999`: expected `!! rejected`, the board not being in `IDLE`. LED lit.
2. Reset the main board alone, the toolhead staying powered: expected `IDLE` (section 1). LED still
   lit.
3. Type `M999`: expected `ok`, and the LED blinks about once a second.
4. Reset the main board again: expected `IDLE`, and the LED dark.

Both boards are powered off before any other attempt.

## 12. After the run

- Power off both boards.
- Write in the threads of #30, #74, #75 and #89: the commit, the build identifier, the supply, what
  each table gave, the edge counts, the capture rate and what was not run. Add the two measurements of
  section 2 to #97.
- Add the measurements to [01-foundations](01-foundations.md).
- To restore a board, from the oldest folder of section 5: `write_flash 0 <folder>\main.bin`, and for
  the toolhead `dfu-util -a 0 -s 0x08000000 -D <folder>\toolhead.bin`.
