# Phase 9: Bed mesh

Status: IN PROGRESS

## Scope

A mesh probed by hand, stored and compensated in Z. The exit criteria are in [the plan](README.md).

## Built

- The correction of Z in the planner, bicubic, with fade, and the travel limit on the Z asked for
  (#290, #331, #332, [ADR 0040](../adr/0040-bed-mesh-in-the-planner.md)).

- The mesh probed by hand, on the host: `BED_MESH_CALIBRATE`, `TESTZ`, `ACCEPT`, `ABORT` and the object
  `manual_probe` that the dialog of Mainsail reads (#333). The board stays in `PROBING` from the
  first move to the last.

- The mesh kept across restarts, on the host: `SAVE_CONFIG` with the heaters on, a partition `mesh`,
  `BED_MESH_CLEAR`, `BED_MESH_PROFILE` and the objects that the page of Mainsail reads (#334,
  [ADR 0041](../adr/0041-bed-mesh-saved-with-the-heaters-on.md)). A main board needs the partition table written once, by cable.

- The Z offset, on the host: `SET_GCODE_OFFSET`, `Z_OFFSET_APPLY_ENDSTOP`, the panel of Mainsail and its
  save button, kept with the mesh (#335, [ADR 0042](../adr/0042-z-offset-ahead-of-the-queue.md)).

## Measurements

Host, 400 steps/mm on Z, 16 places along each block, on diagonals and sides of the bed.

| Bed                                           | Largest distance from the surface |
| --------------------------------------------- | --------------------------------- |
| 0.4 mm between extremes, 4x4 points, Z 0.2 mm | 0.82 steps                        |
| 0.4 mm between extremes, 7x7 points, Z 0.2 mm | 0.81 steps                        |
| 0.2 mm up and down at every point, 7x7, Z 0   | 3.62 steps                        |

### On the machine, 2026-12-28 and 29

The [runbook](09-bench-runbook.md), with the `-bench` images 3a59160c of `90a710b` on both boards. Everything was
cold but the hot saves.

| Check                            | Result                                                                                  | Limit              | Issue |
| -------------------------------- | --------------------------------------------------------------------------------------- | ------------------ | ----- |
| Probing from Mainsail            | 16 points and an abort, with the dialog of Mainsail                                     | works              | #333  |
| Probing from the serial console  | 16 points and an abort                                                                  | works              | #333  |
| Mesh after a reset, a power cut  | The same 16 heights, and the same surface                                               | equal              | #334  |
| Save, cold                       | 10 of 10, answered in 31 to 32 ms; longest silence between two `SYNC` 115.5 ms          | 200 ms             | #334  |
| Save, bed 50 and hotend 150 degC | 14 of 14, no reset; longest silence 114.6 ms; the hotend moved 0.2 degC and the bed 1.1 | 200 ms, 2 degC     | #334  |
| Gate of the bed in a save        | Low for 17.3 to 18.5 ms in each of 4 saves made with it always high                     | low in the save    | #334  |
| Z steps at the 16 points         | 0 steps from the stored offset at every point, down and up                              | 1 step             | #290  |
| Z offset at rest                 | 0.05 mm: 20 steps up and 20 down                                                        | 20                 | #335  |
| Z offset in a job, by console    | 0.05 mm: 20 steps in one line, 24.3 s after it was sent                                 | 20, time with none | #335  |
| Z offset in a job, by Mainsail   | Two clicks of -0.05 mm: 40 steps down, 21.9 s after the first                           | 40, time with none | #335  |
| Z offset saved from Mainsail     | 0.050 saved, shown as 0, in use after a reset; one that was not saved was lost          | kept               | #335  |
| Budgets, a job of 276 s          | All held, in [resources](../architecture/resources.md) §3                               | those of resources | #336  |

What limits these results:

- **The mesh was not of the bed.** The points probed from Mainsail were all accepted at Z 0, on a bed that is not
  levelled yet. The mesh of the other checks had 16 made-up heights from 0.10 to 0.85 mm, probed from
  the console with no paper. The two ways of probing work, and a mesh by paper drag is still to be made.
- The times in a job are for lines of 180 mm at 50 mm/s, where the 256 blocks that are planned last the longest.
- The job of the budgets ran at Z 1 mm and not at 0.2 mm. The map of Mainsail was open in it.
- The limits were in the runbook before each part was run, and were not in the issues, as the plan asks.

## What broke on the bench

- The leads of the analyser did not make contact in two runs. A lead that floats reads high: the levels at rest are now
  read before a capture, with nothing moving.
- The SD card did not mount while its wires went through the breadboard, and did in every boot after they
  were made again, as in #305.
- The map of Mainsail was drawn, but flickered and lost its rotation: the limits of the axes were sent again each
  second (#348).

## Open

- A mesh by paper drag, on a levelled bed (#333).

- The smallest Z adjustment (#330) was not measured before the correction was built: it was put off,
  and the correction does not depend on it.
