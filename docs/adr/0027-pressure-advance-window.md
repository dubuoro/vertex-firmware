# 0027. Pressure advance is smoothed, from parts already prepared

Status: Accepted
Date: 2026-12-24
Related: #230, #151, [ADR 0012](0012-host-policies.md), [ADR 0026](0026-e-follows-the-block.md)

## Context

With pressure advance the extruder follows `E + K * dE/dt`. The speed of E changes at once where a
move with XY meets one of another flow, and the term would ask for a burst of steps there.

## Decision

The extruder follows the mean of that curve over a window of 40 ms centred on each instant, weighted
linearly from the centre to zero, as Klipper does, so that a `K` tuned there carries over. The window
is a constant of the firmware.

The alternative was the term straight from the profile, with a ramp at the extruder's speed where it
jumps: less code, but a harder extruder and a `K` of its own.

## Consequences

- The window looks 20 ms ahead. The parts are prepared a ring (32 ms) past the buffer being written
  and E is handed over 2 ms past it, so the lead of the sink and the latency of a pause are as before.
- Steps handed over before a pause were computed with the move going on. From the cut E goes to the
  curve of the brake: hundredths of a millimetre of filament for about 40 ms, and the count at rest
  is exact.
- With an advance the steps of E are computed in the motion context from samples 1 ms apart. The
  cost is measured on the board (#151).
