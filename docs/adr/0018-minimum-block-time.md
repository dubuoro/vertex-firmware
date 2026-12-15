# 0018. A block lasts at least 71 us at its nominal speed

Status: Accepted
Date: 2026-12-15
Related: #130, [ADR 0007](0007-motion-architecture.md), [ADR 0016](0016-pause-brake.md)

## Context

The motion task prepares parts of the stream ahead of the step interrupt, at most one ring (32.8 ms)
past the buffer being written and at most 56 parts (the 64 of the queue less 8 kept free for the
brake). A part is the stretch of a block between two changes of the step lanes. Over a long block
the ring bounds the lead; over blocks of one step at a high speed the 56 parts are all there is. A
block of 0.0125 mm (one step at 80 steps/mm) at 500 mm/s lasts 25 us, so the 56 parts cover 1.4 ms,
and a pass of the motion task that comes later than that finds the stream dry and the stop of
`StepStream` follows. The task wakes every 1 ms; the longest gap between two passes seen on the
bench was 2.0 ms, with no load on the network and no job streaming.

A host test (`test_motion`) reproduces it: 4000 blocks of one step at 500 mm/s, a pass every 2 ms,
starve the stream.

## Decision

The planner takes the nominal speed of a block no higher than its length over `MIN_BLOCK_S`, 71 us:
4 ms of lead over 56 parts. A block that lasts longer than that at its speed is unchanged, which is
every block of 0.036 mm and more at 500 mm/s. A block of one step is taken at 175 mm/s at most.

The same cap is applied before the junctions and the passes of the planner, so the speeds it plans
across blocks stay consistent with it.

## Alternatives

- **A larger queue of parts.** The timing record of a part is 296 bytes; doubling the queue
  takes about 19 KB of internal RAM for that record alone, against a free minimum of 56 KB. Rejected.
- **Merging short collinear blocks.** Keeps the speed, but changes the block boundaries that the
  pause (ADR 0016) and the exactness of ADR 0007 rest on. Rejected.
- **Leaving it to the `StepStream` stop.** Safe, but a print is cancelled for a file the slicer
  wrote. Rejected.

## Consequences

- With the cap, the host test survives a pass 3.6 ms after the last one (seven buffers) and starves
  at 4.1 ms (eight). The 4 ms is twice the longest gap measured without network load; it is to be
  reviewed once the gaps are measured with the network and a streamed job.
- A path of segments under 0.036 mm is run slower than the feed at 500 mm/s, and the lower the feed
  the shorter the segment that is not touched: at 100 mm/s the limit is 0.007 mm.
- The limit is in the planner, not in the generator, so the generator and the step interrupt
  are unchanged.
