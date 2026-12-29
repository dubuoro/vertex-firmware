# Bed mesh

How Z follows a bed that is not flat. This document is the design as it is now; the reasoning is in
[ADR 0040](../adr/0040-bed-mesh-in-the-planner.md).

## 1. The mesh

`motion::BedMesh` holds the height of the bed at a grid of 2 to 7 points a side, mm from Z zero, and
where the grid starts and ends. A mesh with an offset over 1 mm is not valid. Between the points the
surface is bicubic and goes through each of them. Outside the grid the height is that of the nearest
edge.

## 2. The correction

- The planner adds it to Z at the end of each block, of at most 5 mm. X, Y and E are as without it.
- It is whole at Z 0 and under it, shrinks in a line, and is none from Z 10 mm up.
- Every Z above the planner is the one asked for: that of `M114`, of the web interface, of `G92` and
  of the travel limits. The motor may go under the minimum of the travel by the correction.
- A line that names no axis does not move Z. Setting or removing a mesh does not either: the next
  line that names an axis takes Z to its place.
- A homing is not corrected, and neither is a move with an axis not homed. A homing leaves the axes it does not
  search where they are.
- `M998` declares the Z asked for, once the three axes are homed with it. Before that, and at the
  switch of a homing, it is the Z of the motor.
- A mesh is set or removed only with no move under way or held.
- A job that is cancelled leaves as its position the Z that the steps put out stand for.

## 3. Probing by hand

`BED_MESH_CALIBRATE` takes the nozzle to each point, and the operator finds the height of the bed
there with a sheet of paper. The commands are in [G-code](gcode.md) §3.8 and what the board is
meanwhile in [state](state.md) §3.

- The grid is 4x4, or what `PROBE_COUNT` says, and starts and ends 20 mm inside the travel of X and Y.
  Every other row is taken backwards.
- Between points the nozzle is at Z 5 mm. None of these moves is corrected by the mesh in use.
- `TESTZ` alone goes under Z zero, down to -1 mm, the lowest offset of a mesh, and up to 5 mm. A step
  down of more than 0.2 mm that ends under Z 1 mm is refused: a button of the web interface is 1 mm.
- A height above is passed by 0.5 mm and come back to, so that each one is reached from over it.
- `ACCEPT` keeps the height as it is, the paper included, and goes to the next point. After the last
  one the new mesh is in use.
- `ABORT`, a lost driver and an e-stop before the last `ACCEPT` end the probing, and the mesh before it
  stays in use.

## 4. The mesh of the board

There is one mesh, named `default` whatever `PROFILE` says. It is in use from the end of the probing, and lost at a
reset unless `SAVE_CONFIG` stores it ([storage](storage.md) §9). A stored mesh is in use from the
boot, and the console says `// bed mesh: loaded`.

- `BED_MESH_CLEAR` stops using it until a reset or `BED_MESH_PROFILE LOAD=default`.
- `BED_MESH_PROFILE REMOVE=default` forgets it at once, and in the flash at the next `SAVE_CONFIG`.
- `SAVE_CONFIG` stores it with the heaters on and with no reset, in `IDLE` and with nothing moving.
  Gains calibrated and not saved are stored in the same command if both heaters are off; if not they wait,
  and the board says so.

The web interface gets the object `bed_mesh`, with the probed points and the surface between them, two
or three steps from a point to the next, and `configfile` with what is left to save. Both are sent when
they change and not each second.

## 5. The Z offset

How far the motor of Z stands from the Z asked for, beside the mesh and with or without one
([ADR 0042](../adr/0042-z-offset-ahead-of-the-queue.md)). The heights of a mesh include the thickness
of the paper, which the offset takes away: there is no parameter for it.

- It is the saved offset and an adjustment over it, within 1 mm in all on each side. The web interface
  shows the adjustment, and `SET_GCODE_OFFSET Z=0` goes back to the saved one.
- It is the same at every height, and takes the motor no higher than the top of the travel. Every Z
  above the planner stays the one asked for, as with the mesh (§2).
- During a job it passes the lines that wait, and acts after the blocks that are planned. The change is spread along
  one move.
- Moves of a probing or a homing, and those with an axis not homed, do not have it.
- `Z_OFFSET_APPLY_ENDSTOP` marks the present offset, and `SAVE_CONFIG` writes it with the mesh, under the same
  conditions (§4). The adjustment is then zero. Unsaved, it is lost at a reset.
- A stored offset is in use from the boot, and the console says `// z offset: -0.100`.
