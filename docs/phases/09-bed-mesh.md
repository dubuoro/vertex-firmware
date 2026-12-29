# Phase 9: Bed mesh

Status: IN PROGRESS

## Scope

A mesh probed by hand, stored and compensated in Z. The exit criteria are in [the plan](README.md).

## Built

- The correction of Z in the planner, bicubic, with fade, and the travel limit on the Z asked for
  (#290, #331, #332, [ADR 0040](../adr/0040-bed-mesh-in-the-planner.md)).

- The mesh probed by hand, on the host: `BED_MESH_CALIBRATE`, `TESTZ`, `ACCEPT`, `ABORT` and the object
  `manual_probe` that the dialog of Mainsail reads (#333). The board stays in `PROBING` from the
  first move to the last. It was not run on the machine.

- The mesh kept across restarts, on the host: `SAVE_CONFIG` with the heaters on, a partition `mesh`,
  `BED_MESH_CLEAR`, `BED_MESH_PROFILE` and the objects that the page of Mainsail reads (#334,
  [ADR 0041](../adr/0041-bed-mesh-saved-with-the-heaters-on.md)). It was not run on the machine nor with
  Mainsail. The next flash of the main board has to include the partition table.

- The Z offset, on the host: `SET_GCODE_OFFSET`, `Z_OFFSET_APPLY_ENDSTOP`, the panel of Mainsail and its
  save button, kept with the mesh (#335, [ADR 0042](../adr/0042-z-offset-ahead-of-the-queue.md)).
  It was not run on the machine nor with Mainsail.

## Measurements

Host, 400 steps/mm on Z, 16 places along each block, on diagonals and sides of the bed.

| Bed                                           | Largest distance from the surface |
| --------------------------------------------- | --------------------------------- |
| 0.4 mm between extremes, 4x4 points, Z 0.2 mm | 0.82 steps                        |
| 0.4 mm between extremes, 7x7 points, Z 0.2 mm | 0.81 steps                        |
| 0.2 mm up and down at every point, 7x7, Z 0   | 3.62 steps                        |

## Open

- The time from a click to the offset at the nozzle, in a job, is estimated and not measured (#335).

- The time of a save on the board, and the silence that the toolhead sees in it, are not measured
  (#334).

- The smallest Z adjustment (#330) was not measured before the correction was built: it was put off,
  and the correction does not depend on it.
