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

## Measurements

Host, 400 steps/mm on Z, 16 places along each block, on diagonals and sides of the bed.

| Bed                                           | Largest distance from the surface |
| --------------------------------------------- | --------------------------------- |
| 0.4 mm between extremes, 4x4 points, Z 0.2 mm | 0.82 steps                        |
| 0.4 mm between extremes, 7x7 points, Z 0.2 mm | 0.81 steps                        |
| 0.2 mm up and down at every point, 7x7, Z 0   | 3.62 steps                        |

## Open

- The smallest Z adjustment (#330) was not measured before the correction was built: it was put off,
  and the correction does not depend on it.
