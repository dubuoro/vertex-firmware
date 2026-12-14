# Pause and resume of a move (#122)

## Intent

A move under way is paused from the console and resumed later with the exact step count: the stream
brakes along the programmed path, the rest is held, and `M24` finishes it. It is the pause of a
print, not a safety stop: `M112` stays the stop.

## Goals

- The last STEP edge of a paused move comes within the committed ring plus `v / a` of the request.
- The resumed move ends with the step count and position of a move that was not paused.
- The same cut can later serve a cancelled job and, with another brake, homing.

## Not in scope

The job facet and its `PAUSED` value, parking the head, heaters, the extruder, cancel, and homing.

## Approaches

| Approach                                    | Delay before braking                                     | Cost                                |
| ------------------------------------------- | -------------------------------------------------------- | ----------------------------------- |
| Brake after the parts already prepared      | Ring, up to 32 ms of parts and the rest of the last part | No change to the interrupt          |
| Cut the prepared parts ahead of the writing | Ring and about 2 ms                                      | A change to the interrupt, some RAM |

The second was chosen: in the first, a slow part delays the stop without bound (5 mm at 5 mm/s is
1 s), and the criterion of phase 2 does not hold.

## Decided

- The brake uses the acceleration of each block it crosses, which the axis limits already bound. It
  was decided to have no `pause_decel`: 5,000 mm/s^2 of ADR 0007 is above the limits of the axes, and
  a brake above them loses steps. A new ADR supersedes that point of 0007. The configuration blob
  does not change.
- The cut is made as described under the second approach.

## Design

**Commands.** `M25` pauses, `M24` resumes. The board stays `ACTIVE` with activity `MOVING`, the
drivers on, the flash interlock held.

**Cut.** The motion task picks a buffer a few ahead of the one being written and tells the
interrupt. The interrupt emits every step whose ideal tick is before the start of that buffer, and
nothing of the old parts after it, DIR changes included. A step pushed later by the minimum low time
still counts as before the cut, so that the task, with the same integer step times, knows the exact
count at the cut without an answer from the interrupt.

**Brake.** The task computes the position and speed at the cut from the part in course and prepares
brake parts from there, along the following blocks, down to speed zero. The stop may fall inside a
block: the block is split at whole steps. The queue of parts keeps room for the brake parts, so that
a full queue does not delay them. A path that ends before the brake distance is left as planned: it
already ends at rest.

**Hold and resume.** The task keeps the blocks of the parts until the interrupt has passed them.
At the stop, the rest of the split block and the blocks after it are held in order. `M24` plans them
again from speed zero. The stream keeps running with empty buffers while paused: stopping it would
reset the time base and the queue.

**Commands in other states.**

| Line received                      | Answer                                  |
| ---------------------------------- | --------------------------------------- |
| `M25` with no move under way       | rejected                                |
| `M25` while braking or paused      | ok, nothing changes                     |
| `M24` while braking                | rejected, the sender repeats the line   |
| `M24` with no pause                | rejected                                |
| `G0`, `G1` while braking or paused | queued behind the held blocks, as usual |
| `M112`                             | the e-stop, as in any state             |

A paused move is not a finished one: the board does not go to `IDLE` while blocks are held.

## Verification

- Host: pauses at every part of a set of paths and at random ticks, with resume: edge count and final
  position as commanded, every edge within 1 tick of its ideal, no DIR change under the setup and
  hold times, the brake within the acceleration of each block.
- Bench, after approval: the square and a long move paused and resumed, edge counts from the
  analyser. The request leaves no mark on the analyser, so the `-bench` image prints the ticks from
  the request to the last step, from the counters of the fill.
- The longest fill on three axes is measured again, the cut being in the interrupt.

## Documents

A new ADR for the brake acceleration and the cut; `docs/architecture/state.md` for `M25` and `M24`;
the phase 2 report.

## Left to the builder

The number of buffers between the writing and the cut, the room kept in the queue, and how the
blocks of the prepared parts are kept.
