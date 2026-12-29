# 0040. The planner corrects Z for the bed mesh

Status: Accepted
Date: 2026-12-28
Related: #290, #331, #332, [ADR 0007](0007-motion-architecture.md),
[bed mesh](../architecture/bed-mesh.md), [phase 9 report](../phases/09-bed-mesh.md)

## Context

A bed that is not flat needs a Z that follows it along each move, not only at its ends. The planner
already cuts a line in blocks of at most 5 mm, all of them or none. `MainBoard`, above it, sends
one request a line to a queue of 32.

Alternatives considered:

- **Cut the line in `MainBoard`:** the planner stays as it is, but a line becomes tens of requests,
  and a queue that fills takes half of it.
- **Correct each step in the generator:** the closest to the surface, at a cost for each step in the
  path with the least time, and with the pause and the pressure advance to change.

## Decision

`Planner::addMove` takes the Z asked for and puts the correction in the steps at the end of each
block. Everything above it keeps the Z asked for, the travel limits too. The surface is a
Catmull-Rom bicubic through the points, the correction fades in a line from Z 0 to none at Z 10 mm,
and past the points that of the nearest edge counts. An offset over 1 mm is not a valid mesh.

## Consequences

- Between the ends of a block Z is a straight line. On the host, at 400 steps/mm, the worst distance
  to the surface was 0.82 steps on a bed with 0.4 mm between its extremes, with 4x4 and with 7x7 points. On
  a 7x7 mesh that alternates 0.2 mm up and down at every point it was 3.6 steps, 0.009 mm. Shorter
  blocks would follow it closer and hold less path in the queue.
- The Z asked for and the Z of the motor differ, so a homing names its own axis alone, its moves are
  not corrected, and a line leaves the axes it does not name to the planner.
- After a cancelled job the Z asked for is worked out from the steps where the axes stopped.
- E is what the file asks for: the filament does not follow the gap that the fade leaves.
- The cost on the board is in [resources](../architecture/resources.md) §3: 1.5% of core 1 for the fill.
