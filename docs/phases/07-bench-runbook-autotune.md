# Phase 7 bench runbook: calibration of the heaters and `SAVE_CONFIG`

Verifies #263. Flashing, heating and writing the configuration need approval. **Both heaters are
connected and reach their targets**: the machine is attended for the whole run, and `M112` is the
way out of every step. No step moves an axis.

## Setup

- Hotend and bed with their thermistors in place, no filament loaded, nothing on the bed, nozzle
  clear of the plate.
- Both boards on the **production** images of the same commit: `!th heat` of the bench images drives
  a heater at full power and is not needed here.
- One logger holds COM5. A second one reports `Access is denied`, which is not a dead board.

## Save the configuration first

With the logger closed:

```powershell
esptool --chip esp32s3 --port COM5 read_flash 0x24000 0x2000 config_before.bin
```

The gains and the sequence of each copy, at the offsets of the layout of
`tools/make_config_blob.py` (format 5):

```powershell
python -c "import struct,sys; d=open(sys.argv[1],'rb').read(); [print(o//4096, struct.unpack_from('<I',d,o+8)[0], struct.unpack_from('<3f',d,o+131), struct.unpack_from('<3f',d,o+155)) for o in range(0,len(d),4096) if d[o:o+4]==b'VTXC']" config_before.bin
```

Each line is the copy, its sequence, the gains of the bed and the gains of the hotend. The copy of
the higher sequence is the one in use. **Going back** to it is, with the logger closed:

```powershell
esptool --chip esp32s3 --port COM5 write_flash 0x24000 config_before.bin
```

## Flash

`HEAT` changed its length, so the boards go together. `net_secrets.hpp` has to be present, or the
image has no network.

1. `pio run -e stm32g0`, then `pio run -e esp32s3 -t upload --upload-port COM5`.
2. The main board boots into `ERROR`, the toolhead being of another build. `UPDATE_TOOLHEAD`
   answers `ok`, both boards reset, and `M105` shows both temperatures.

## Refusals, cold

| Step | Command                                      | Expected                    |
| ---- | -------------------------------------------- | --------------------------- |
| 1    | `PID_CALIBRATE HEATER=extruder TARGET=300`   | `!! hotend target over 245` |
| 2    | `PID_CALIBRATE HEATER=heater_bed TARGET=200` | `!! bed target too high`    |
| 3    | `SAVE_CONFIG`                                | `!! rejected`               |

## Start and stop

Both steps switch the bed on for a moment.

| Step | Command                                     | Expected                                                    |
| ---- | ------------------------------------------- | ----------------------------------------------------------- |
| 4    | `PID_CALIBRATE HEATER=heater_bed TARGET=60` | no answer yet; `M105` shows `B: /60.0`                      |
| 5    | `TURN_OFF_HEATERS`                          | `ok`, then `!! calibration stopped`; `M105` shows `B: /0.0` |

## Calibration

`M105` every 10 s through each run; the highest and the lowest of each swing are written down.
Stop with `M112` if the hotend passes 240 °C or the bed 75 °C.

| Step | Command                                     | Expected                                          |
| ---- | ------------------------------------------- | ------------------------------------------------- |
| 6    | `PID_CALIBRATE HEATER=extruder TARGET=200`  | `// PID_CALIBRATE: kp= ki= kd=`, `ok`, hotend off |
| 7    | `PID_CALIBRATE HEATER=heater_bed TARGET=60` | the same for the bed, within 20 minutes           |
| 8    | `SAVE_CONFIG`                               | `ok`, the board resets and comes up in `IDLE`     |

For each calibration: the gains, the time it took and the highest temperature are written down.
`!! calibration timeout` or `!! calibration out of range` is a result: it is written down with the
swings, and the run goes on with the other heater.

After step 8 the configuration is read again, to `config_after.bin`: the copy that was not in use
has the next sequence and the gains of the answers, and the other copy is unchanged.

## The gains held

The limits are those of #261 and #262. Each run starts with its heater under 35 °C.

| Step | Command     | Expected                                                        |
| ---- | ----------- | --------------------------------------------------------------- |
| 9    | `M104 S200` | never over 205 °C; after 2 minutes, 198 to 202 °C for 5 minutes |
| 10   | `M104 S0`   | `ok`                                                            |
| 11   | `M140 S60`  | never over 63 °C; after 5 minutes, 59 to 61 °C for 10 minutes   |
| 12   | `M140 S0`   | `ok`                                                            |

A heater that misses its limit keeps the old gains: the configuration is written back from
`config_before.bin` and the figures go to #263. With one heater passing and the other not, the
calibration of the one that passed is run and saved again after the write back.

## Not covered

- A power cut during the save rests on the two copies ([configuration](../architecture/configuration.md)
  §2) and is not made here.
- A failed write and a failed read back rest on the host tests.
