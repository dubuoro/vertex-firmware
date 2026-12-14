# 0016. A pause cuts the stream a few buffers ahead and brakes at the acceleration of the move

Status: Accepted
Date: 2026-12-14
Related: #122, [ADR 0007](0007-motion-architecture.md), [ADR 0002](0002-step-generation.md)

## Context

[ADR 0007](0007-motion-architecture.md) starts the deceleration of a pause at the end of the
committed ring at `pause_decel`, 5,000 mm/s^2. Two things were found when the pause was designed.

- The limits of the axes are below that figure: the bench configuration has 500 mm/s^2 on X and Y and
  100 mm/s^2 on Z. A brake above the limit of an axis can lose steps, which a pause must not.
- The motion task prepares parts up to one ring past the one being written. A brake after the parts
  already prepared waits for them and for the rest of the last one: 5 mm at 5 mm/s is 1 s.

## Decision

A pause brakes each block it crosses at the acceleration of that block, and there is no
`pause_decel`. This supersedes that point of ADR 0007.

The motion task picks a cut four buffers ahead of the one being written. The step interrupt puts out
the parts prepared before up to that tick only, and the task prepares the brake from the position and
speed there, computed from the same integer step times the interrupt reads.

## Consequences

- The last step comes within the committed ring (32.8 ms), the cut (2 ms) and `v / a` of the request,
  whatever the speed of the move. At 150 mm/s and 500 mm/s^2 the brake alone is 0.3 s and 22.5 mm;
  a higher limit in the configuration shortens it.
- The step interrupt compares each step of a cut part with the tick of the cut.
- The planner keeps the blocks it has popped until the interrupt drops their parts, and the part
  queue keeps room for the brake.
- A cut that the task makes too late loses the count and is treated as a starved stream, an e-stop.
- The same cut serves a cancelled job, and a homing with a deceleration if the dead stop of ADR 0007
  proves too hard on the mechanics.
