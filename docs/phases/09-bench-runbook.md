# Phase 9: bench runbook

The bench checks of #333, #334, #290, #335 and #336 in one session, on the assembled machine. #330 is
put off and is not part of it. It was run on 2026-12-28 and 29; the results are in
[09-bed-mesh](09-bed-mesh.md), with where the run was not as written here.

**Each part of §4 to §10 needs its own approval before it starts.** They run in this order, and a part that
fails stops the session. The limits are written in the issues before the part is run.

## 1. Safety

- Bed clear, no filament. A hand on the switch of the 24 V supply in every homing and probing.
- The 24 V and the USB are on before the first command: with USB alone the board goes to `ERROR`.
- §4 and §5 move nothing and heat nothing. Only §8 heats.
- `M112` latches the toolhead too: after it, `M999`, and the axes are homed again.
- Opening COM5 resets the main board. Wait 20 s after each boot before a command.

## 2. Wiring

Connected with both supplies off. Capture at 2 MHz or more: a step pulse is 2 us.

| Analyser | Signal              | For        |
| -------- | ------------------- | ---------- |
| D0       | STEP_Z, GPIO 4      | §7, §9     |
| D1       | DIR_Z, GPIO 5       | §7, §9     |
| D2       | CAN_TX, GPIO 14     | §5, §8     |
| D3       | BED_HEATER, GPIO 38 | §8         |
| GND      | common ground       | every part |

## 3. Images and backup

Both `-bench` images come from one clean checkout of `main`, the toolhead one first, since the main
image carries it.

```powershell
pio run -e stm32g0-bench
pio run -e esp32s3-bench
Get-Content .pio\generated\vertex_build_id.h
pio pkg exec -p tool-esptoolpy -- esptool.py --chip esp32s3 -p COM5 read_flash 0x24000 0x2000 <session>\config.bin
pio pkg exec -p tool-esptoolpy -- esptool.py --chip esp32s3 -p COM5 read_flash 0xA40000 0x2000 <session>\mesh_before.bin
```

The two reads write nothing. `mesh_before.bin` is all 0xFF, or the boot says that the stored mesh is not valid,
which the first save ends.

## 4. Flash (#334)

```powershell
pio run -e esp32s3-bench -t upload --upload-port COM5
```

It writes the bootloader, the partition table and the application. The configuration, the page of Mainsail
and the mesh are not in it.

| Step | Do                | Passes when                                                             |
| ---- | ----------------- | ----------------------------------------------------------------------- |
| 4.1  | Read the boot     | The new identifier, `init status 0`, and no `// bed mesh: no storage`   |
| 4.2  | `UPDATE_TOOLHEAD` | `ok`, the board resets itself, then `IDLE`                              |
| 4.3  | `M115`, `M105`    | The same identifier, and both temperatures near that of the room        |
| 4.4  | Open Mainsail     | It connects, with the bed mesh page and the panel of the Z offset in it |

To go back: the images of the commit before, by the same command. The partition `mesh` does no harm to them.

## 5. The time of a save, cold (#334)

No motion, heaters off. The silence that the toolhead sees is read on CAN_TX, as the longest time between two
frames of the main board. An acknowledgement of a frame of the toolhead is one short pulse, and is not
counted. `!beat` does not serve: it does not follow the state task with the output at rest.

Ten times, 2 s apart, with the capture running, the sign of the step changing each time so that the last
save leaves 0:

```gcode
SET_GCODE_OFFSET Z_ADJUST=0.01
Z_OFFSET_APPLY_ENDSTOP
SAVE_CONFIG
```

Passes when:

- each save answers `// z offset saved:` and `ok`, with no reset;
- the longest silence is at most 200 ms. The toolhead cuts its heater at 300 ms, and a `SYNC` is sent
  each 100 ms, so that this leaves 100 ms for the save and 100 ms to spare;
- the toolhead link does not fall.

**Over 200 ms §8 is not run**, and the save with the hotend on goes back to be decided.

## 6. A mesh by hand, from Mainsail (#333, #334)

Cold. `G28`, and Z zero checked first with the paper at the centre of the bed: with the nozzle at
`G1 Z0.5 F300` the paper passes freely. **If the nozzle touches there, the session stops.**

| Step | Do                                                                     | Passes when                                                           |
| ---- | ---------------------------------------------------------------------- | --------------------------------------------------------------------- |
| 6.1  | Calibrate in Mainsail, two `TESTZ` steps, then abort                   | The dialog opens, Z follows, the nozzle lifts, `// bed mesh: aborted` |
| 6.2  | On the serial console `BED_MESH_CALIBRATE`, `TESTZ Z=-0.1`, `ABORT`    | The same, and the dialog of Mainsail follows                          |
| 6.3  | Calibrate in Mainsail, 4x4: paper drag and accept at each of 16 points | `// bed mesh: done`, and the map is drawn                             |
| 6.4  | Read `probed_matrix` over the web, then `SAVE_CONFIG` from Mainsail    | `ok`, no reset, and the save button goes away                         |
| 6.5  | Reset the board and read `probed_matrix` again                         | `// bed mesh: loaded`, the same 16 values, and the same map           |
| 6.6  | Cut 24 V and USB for 10 s, and read it again                           | The same                                                              |
| 6.7  | `BED_MESH_CLEAR`, then `BED_MESH_PROFILE LOAD=default`                 | The map goes away and comes back                                      |

If a height is out of reach within 1 mm, the bed is levelled by its screws and the part starts again.

## 7. The steps of Z at the probed points (#290)

Cold, the mesh of §6 in use, the Z offset at 0. Z has 400 steps/mm. `G28`, `G1 Z10 F300`, and the capture
starts. At each of the 16 points: X and Y at Z 10, `G1 Z0 F300`, 0.5 s of rest, `G1 Z10 F300`.

At Z 10 there is no correction, so that the way down has 4,000 steps less the offset of that point times
400. The steps are counted by the direction on D1, down and up apart.

Passes when each of the 16 counts is within 1 step of the one of `probed_matrix`, and the way up has as many as
the way down. The paper under the nozzle at the four corners is noted too, with no limit: it holds the
repeatability of the homing of Z.

## 8. A save with the heaters on (#334)

Only with §5 passed. The nozzle at Z 50. `M140 S50` and `M104 S150`, and 60 s at temperature. Then the three
lines of §5 ten times, 5 s apart, with the capture running.

Passes when:

- each save answers `ok`, with no reset and both targets kept;
- D3 is low for the whole of each save, and the bed heats again after it;
- the longest silence is at most 200 ms, and the toolhead does not cut the hotend;
- neither temperature moves by more than 2 degrees C.

It ends with `TURN_OFF_HEATERS`, and the rest of the session waits until the hotend is under 50 degrees C.

## 9. The Z offset (#335)

Cold, with `BED_MESH_CLEAR`, so that the only steps of Z are those of the offset. The job is 40 lines of
180 mm along X at 50 mm/s and Z 5 mm, 144 s, with no extrusion.

| Step | Do                                                                 | Passes when                                             |
| ---- | ------------------------------------------------------------------ | ------------------------------------------------------- |
| 9.1  | At rest, homed, Z 5: +0.05 and then -0.05 in Mainsail              | 20 steps up and 20 down, and `M114` still says Z 5      |
| 9.2  | In the job, after 30 s: `SET_GCODE_OFFSET Z_ADJUST=0.05 MOVE=1`    | 20 steps up in one line, and X does not stop            |
| 9.3  | In the job, after 80 s: -0.05 pressed twice in Mainsail            | 40 steps down                                           |
| 9.4  | After the job, the save button of the panel, then `SAVE_CONFIG`    | `// z offset saved: -0.050`, and Mainsail shows 0       |
| 9.5  | Reset the board                                                    | `// z offset: -0.050`                                   |
| 9.6  | `SET_GCODE_OFFSET Z=0.05`, `Z_OFFSET_APPLY_ENDSTOP`, `SAVE_CONFIG` | `// z offset saved: 0.000`: the board is left with none |

The time from the line of 9.2 to the first step on D0 is measured and written in #335 and in
`09-bed-mesh.md`. It is estimated at 25 s in this job, and has no limit: whether it is too long is decided with the
number ([ADR 0042](../adr/0042-z-offset-ahead-of-the-queue.md)).

## 10. The budgets with the correction on (#336)

The idle time of each core needs a measuring image: the one of the soak of #170, the lines
`diag idle` and the run-time statistics, on the same sources. It is not committed. Its identifier is another,
so both boards are updated as in §4, and again after the part with the images of §3.

The mesh of §6 in use, Mainsail connected, the dry cube of phase 8 from the card, once. It prints in the air
at Z 0.2 mm over the paper, where the correction is whole. `!fill` clears the figures 10 s after the
start and is read before 17 s more have passed, and then each 15 s: its sums wrap at 17.9 s.

| Resource                             | Limit, from [resources](../architecture/resources.md) §3 | Phase 8, no correction |
| ------------------------------------ | -------------------------------------------------------- | ---------------------- |
| Internal RAM free, lowest since boot | at least 56 KB                                           | 67,472 B               |
| Core 0 idle, in every second         | at least 30%                                             | 77.8%                  |
| Core 1, the fill                     | at most 30%                                              | 10%                    |
| Core 1, the whole core               | at most 60%                                              | 17.3%                  |
| Worst gap between fill interrupts    | at most 15 ms                                            | 521 us                 |

## 11. After

Both boards are on the images of §3, the mesh is stored, the Z offset is 0 and the heaters are off. The
results go in each issue and in `09-bed-mesh.md`, the figures of §10 in `resources.md`, and the silence of §5
and §8 in [ADR 0041](../adr/0041-bed-mesh-saved-with-the-heaters-on.md). An issue is closed only then.
