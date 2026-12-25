# 0030. The part cooler follows the move it is written before

## Status

Accepted

## Context

A sliced file changes the fan between moves: off for a bridge, full for an overhang. The planner
holds up to 256 blocks ahead of the one that plays, so the moment a line is read may be seconds
before the moment it is printed.

## Decision

`M106` and `M107` are requests of `motion`, in the order of the moves, as the pressure advance is.
The planner tags each block with the duty. The motion context publishes the duty of a part when the
stream reaches its start, and the state task sends it to the toolhead. With nothing left to play the
last duty asked is published, and a duty asked while a move is held by a pause is published at once.

Not taken: sending the duty when the line is read, which changes the fan ahead of the print; and
holding the line until the moves have ended, which stops the nozzle on the part at each change.

## Consequences

- The fan changes within the lead of the stream over the pins and the delay of one CAN frame. Neither
  was measured on the bench.
- A block holds one more byte.
- A change asked from the web interface during a print takes effect after the moves already queued.
