# 0042. The Z offset enters at the planner, ahead of the queued lines

Status: Accepted
Date: 2026-12-28
Related: #335, [ADR 0040](0040-bed-mesh-in-the-planner.md),
[ADR 0041](0041-bed-mesh-saved-with-the-heaters-on.md), [bed mesh](../architecture/bed-mesh.md)

## Context

The first layer is corrected by small steps of Z while it is printed, by an operator who looks at the
result of each. In front of the motors are up to 32 lines that wait and 256 blocks of at most 5 mm that
are planned. With lines of 200 mm at 50 mm/s that is an estimated 150 s, of which 25 s are the blocks.

Alternatives considered:

- **On the lines read after the command:** the simplest, with the whole wait, in which the operator
  clicks again and goes too far.
- **On the blocks already planned, at the output:** a wait of 1 or 2 s, with steps added to blocks whose
  speeds are fixed, in the path with the least time.

## Decision

The state task stores the offset in an atomic of `Motion`, outside the queue, and the planner reads it for each
move it takes.

- The change is spread along the first move that takes it, whose speed the limits of Z hold.
- It is added at every height, after the mesh, and does not fade. It takes the motor no higher than the
  top of the travel.
- A raw move, of a probing or of a homing, has none.
- At rest an empty move of Z takes the motor there. A `SET_GCODE_OFFSET` in a file waits for the moves before
  it, since there it belongs to a place in the file.

## Consequences

- The offset acts after the blocks that are planned: 24.3 s, measured with lines of 180 mm at 50 mm/s. With
  blocks of 1 mm it is estimated at 5 s.
- A move of a pause that is held is planned already, and keeps the old offset.
- Revisit, toward the blocks already planned, if the wait is found to be too long in a print.
