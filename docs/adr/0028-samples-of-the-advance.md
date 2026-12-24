# 0028. The smoothed E is sampled every 4 ms, in whole samples

Status: Accepted
Date: 2026-12-24
Related: #248, [ADR 0027](0027-pressure-advance-window.md), [ADR 0006](0006-extruder-step-delivery.md)

## Context

With pressure advance the steps of E are where the smoothed curve crosses them, on samples joined by
straight lines. The samples were cut at the horizon, about 1 ms further at each pass of the motion
task, and each cut was a change of speed that a segment had to follow within 5 us. While the speed of
E changed the stream carried about one segment a millisecond: 30 of the 32 entries of the toolhead
queue on the host, and a full queue on the bench.

## Decision

A sample is 4 ms and is taken whole. Only the last one of a run is shorter.

The alternatives were a tolerance of 20 us in the encoder, which left 18 entries at the cost of skew,
and a longer queue on the toolhead, which leaves the number of frames as it was.

## Consequences

- The queue comes to 15 entries on the host with `K=0.1`, against 16 with no advance.
- E follows the curve in straight lines of 4 ms under a window of 40 ms.
- E is handed over up to 4 ms later than before, so the lead of the sink is about 30 ms at least.
- ADR 0027 stands but for its samples of 1 ms.
