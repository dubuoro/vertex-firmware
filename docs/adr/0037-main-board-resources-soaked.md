# 0037. Main-board resources: the print path on core 1, budgets measured on the product

Status: Accepted
Date: 2026-12-28
Related: #170, #315, [phase 8 report](../phases/08-storage-jobs.md),
[ADR 0008](0008-main-board-resources.md), [ADR 0036](0036-psram-for-network-and-planner-queue.md),
[resources](../architecture/resources.md)

## Context

ADR 0008 was proposed from experiment 8 of #22, with stand-ins for the planner and the card, until a
soak of the product could accept or replace it (#170). The product differs from it: the instruction
cache is 16 KB and not 32 KB, the flash is read in QIO, the network and the planner queue take PSRAM
(ADR 0036), and an upload is refused while a job runs.

Measured on 2026-12-28 (#170), a job from the card of 1,896 s with Mainsail connected, both axes at
the speeds of a sliced file, heaters off: internal RAM free at least 67,472 B, core 0 at least 77.8%
idle in every second, the fill at most 10% of core 1, the whole of core 1 at most 17.3%, the worst gap
between fill interrupts 521 us.

## Decision

The card, the planner and the fill of the step ring run on core 1, the network, the CAN node and the
parsing of lines on core 0, and the e-stop interrupt is on core 1 at level 2. The budgets of ADR 0008
stand: 56 KB of internal RAM free at its lowest, core 0 at least 30% idle, the fill at most 30% of
core 1 and the whole of core 1 at most 60%. The image has the 16 KB instruction cache, lwIP in flash
and the flash in QIO, and uploads and downloads are held to 150 KB/s.

## Consequences

- ADR 0008 is superseded. Its reasoning on the split between the cores and on the level of the e-stop
  interrupt holds.
- A job leaves a wide margin. The load that does not fit is the web: the whole page loading during an
  upload or a download leaves core 0 under 30% idle (#317).
- 16 KB of cache keeps 16 KB of internal RAM, and the code of the network pushes out that of the state
  and motion tasks.
- The soak does not cover 40,000 steps/s on three axes. Revisit before the product runs at such a
  rate, and with input shaping.
