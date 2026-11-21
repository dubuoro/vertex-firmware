# 0005. Time base: a fixed 2 MHz tick on both boards, converted at the link

Status: Accepted
Date: 2026-11-17
Related: #33, #19, #12, #20, #50, [phase 0 report](../phases/00-spikes.md)

## Context

The tick type is the first one written in `core` and every layer includes it, so a change later
touches all of them. The step spike used the step clock (1, 2 and 4 MHz candidates) with a
segment-relative float on an integer tick base, and the toolhead has an 8 MHz HSE and its own
timers. Measured in the phase 0 report: a float absolute tick is wrong by up to 4,096 ticks after
8 hours, and a cap of 5 mm per block restored 0.44 tick. A 32-bit tick at 2 MHz wraps after 35.8
minutes.

Alternatives considered:

- **The tick is the period of the step clock:** no conversion in the generator, but the type
  changes if the clock decision of #12 changes, and the type is in every layer.
- **One unit for each board, converted at the link:** no division on either board, but two units
  in the code and a conversion, with its error, on the CAN path.
- **Correcting the timers of one board to the other:** it breaks the time of a step in progress.

## Decision

The tick is a fixed 0.5 us (2 MHz) on both boards, independent of the step clock. An absolute time
is a 64-bit `Tick` and a duration a 32-bit `Ticks`, as distinct types; the width is provisional
until its cost is measured on both boards. Each board counts free-running. The main board is the
reference and the toolhead holds a linear map to it (offset and skew in fixed point), estimated
from timestamps over CAN and applied in `proto` once for each batch of steps. The design is in
[time](../architecture/time.md).

## Consequences

- A change of the step clock does not touch the tick type; the generator converts in one place.
- The 2 MHz divides the 8 MHz of the toolhead by an integer (4).
- 64-bit arithmetic is paid only where an absolute time is handled, and the conversion is by batch,
  not by step, which keeps it off the critical path of the Cortex-M0+.
- The map bounds the error and does not remove it. If #19 measures more than its criterion, the
  ladder in [time](../architecture/time.md) §4 is the way forward: hardware timestamps, a sync
  pulse, then a shared clock line.
- The host tests are those of the issue and are in `test/test_tick`: arithmetic across 32 bits,
  conversion between the boards without accumulated error over ten hours of simulated time (at
  most one tick from the integer ideal at 24 ppm), a monotonic map for either sign of the skew, and
  a `static_assert` that the strong type costs nothing and that two absolute times do not add. The
  types are in `lib/core/include/vertex/core/Tick.hpp` and the map in
  `lib/proto/include/vertex/proto/TimeMap.hpp`.
- Open: the width (measurement on both boards), the error, the rate and the precision of the
  synchronisation (#19), and the bound of the estimator re-lock, which is 8 outliers and not measured (#50). Revisit the width if the
  measured cost of 64-bit arithmetic on the STM32G0 is too high.
