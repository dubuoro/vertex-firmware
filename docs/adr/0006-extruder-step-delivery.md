# 0006. Extruder steps: timestamped segments over CAN, stopped by a deadline on the toolhead

Status: Accepted
Date: 2026-11-20
Related: #19, #33, #20, [ADR 0005](0005-time-base.md), [phase 0 report](../phases/00-spikes.md)

## Context

The extruder is on the toolhead and its steps must stay in step with the XYZ steps of the main
board, pressure advance included, over a CAN link of 1 Mbit/s where a frame of 8 bytes costs
about 143 us (7,009 frames/s measured at saturation). The design rate is 13,000 steps/s (1/16
microstep); one frame a step would saturate the bus. Question 3 of #19 compared two ways to
deliver steps:

- **A, timestamped segments:** the main board plans the step times and sends segments (an
  interval, its change per step and a count, in one frame), placed on the toolhead's clock by the
  map of [time](../architecture/time.md).
- **B, rate updates:** the main board sends the mean rate of each interval and the toolhead
  integrates it, with its phase reset periodically.

Measured on the bench (phase 0 report, L1, L2, L3, L3a): the link carried 4.2 million frames
with none lost and no bus-off; the offset between a pin of each board stays within 4.75 us, its
jitter within 4.9 us peak to peak and the skew is +24 ppm. With A at 13,000 steps/s the step of
the toolhead is at most 6.7 us from the main board's plan, the step interrupt takes 3.6% to 5.4% of
the CPU and the FDCAN interrupt 0.2% to 0.7%, and the bus load of the heaviest profile is about
7.6% (computed). When the stream stops, by silence, by a pulled cable or by a restart of the
main board, the toolhead stops 19.95 ms after the last frame it received and plays nothing of the
queue afterwards. B was modelled on the host and not run on the bench: in its best form it is 3 us
from the plan with updates every 1 ms (14% of the bus) and 17 to 74 us with updates every 5 ms (3%).

## Decision

The main board computes the extruder step times, pressure advance included, and delivers them as
timestamped segments of one 8-byte frame each, with an anchor that gives the main board's time of a
virtual previous step; the toolhead places the anchors on its clock and plays the segments. While
a run is on the stream carries a heartbeat, and the toolhead stops pulsing, throws its queue away
and waits for a RESUME when `L4_TIMEOUT_MS` (20 ms) passes without a frame of the stream. The
design is in [extrusion](../architecture/extrusion.md).

## Consequences

- The extruder follows the plan of the main board step for step, so pressure advance, a pause at a
  block boundary and an e-stop need no extruder state on the toolhead beyond its queue.
- The toolhead needs a queue (32 segments in the spike), the segment generator and the heartbeat
  deadline; the main board needs the encoder. The bus load follows the profile and was at most
  about 7.6% against 50% proposed.
- The skew is bounded by the map and the encoder's tolerance (5 us in the tables), well inside the
  100 us proposed. B would be as accurate only with updates every 1 ms, at about twice the bus load
  of A, and it was not measured on the bench.
- The 20 ms deadline is both the stop time and the limit proposed for criterion 4, so the result is
  decided by microseconds (19.95 ms); the criterion is expected to be restated as the timeout plus
  one step pulse period, which is not decided.
- Not decided, from the bench: the unit of a segment (ticks of 1 us in the spike, because the
  estimate is in us; [time](../architecture/time.md) fixes 0.5 us); the length of the queue against
  the 60 ms lead and the 5 ms heartbeat, chosen without a measurement; a resynchronising anchor
  within a long segment; a run longer than 11 s; and a step pulse made by the timer in hardware (the
  pulse of the spike is 4 us, not 2 us, because the interrupt that makes the rise outlasts the
  compare for the fall).
- Revisit if the footprint of the toolhead (#24) leaves no room for the queue, if a skew above
  100 us is measured, or if the bus load above 50% is reached by a profile not in the phase 0 set.
