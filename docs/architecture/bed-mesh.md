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

## 3. Not decided

- The commands that probe the mesh (#333), where it is stored (#334) and the Z offset (#335).
- No command sets a mesh yet: the correction is reached by the tests alone.
