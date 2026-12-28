# 0008. Main-board resources: the whole print path on core 1, and budgets measured by a soak

Status: Superseded by 0037
Date: 2026-11-21
Related: #22, #12, [ADR 0002](0002-step-generation.md), [ADR 0007](0007-motion-architecture.md),
[phase 0 report](../phases/00-spikes.md)

## Context

The step stream of ADR 0002 shares the ESP32-S3 with the network, the SD card, the CAN node and the
TMC UART. Experiment 8 of #22 ran every subsystem together with three axes at 40,000 steps/s. The
load fixed in the issue (an upload of 1 MB/s) did not fit: no configuration kept 30% of core 0 idle.
Measured (phase 0 report, experiment 8):

- The step stream was not affected in any run: PCNT equal to the command, no descriptor error, no
  late pulse, a lookahead floor of 60 to 63 of 64. The soak of 1,800 s at 200 KB/s had 36,601 HTTP
  requests, 13.4 million CAN frames and no failure.
- With every task on core 0 and 200 KB/s of upload, core 0 was 20.6% idle; with the print path on
  core 1 it was 43.5%. Internal RAM was at least 63,175 B, against 67,879 B.
- Only the parser and the planner on core 1 gave 27.7 to 28.9% idle on core 0 and no gain in the gap
  between fill interrupts.
- The delay of up to 1.5 ms of the fill interrupt came from the statistics task of the experiment and
  not from the tasks on core 1.
- The delay of an e-stop interrupt on core 1 at level 1 follows the fill (up to 50 us); at level 2 it
  does not (a mean of 1.7 us and a longest of 57.9 us).

Alternatives considered:

- **Every task on core 0:** the network and the print compete for one core, and the SD reads reach 22
  ms.
- **Only the computation on core 1:** the SD read and the TMC poll stay on core 0, which then misses the
  30% idle and the RAM budget, and the gap between fill interrupts is no shorter.
- **The load fixed in the issue (1 MB/s of upload):** no configuration holds the idle criterion.

## Decision

The whole print path (the SD read, the parser, the planner, the block consumer and the TMC poll) runs
on core 1 beside the fill interrupt, and the network and the CAN node on core 0. The e-stop interrupt
is on core 1 at level 2, one above the fill. Upload while the machine moves is limited to 200 KB/s.
The budgets are 56 KB of internal RAM free at its lowest, core 0 at least 30% idle, the fill at most
30% of core 1 and the whole of core 1 at most 60%. The build is the one with the 32 KB instruction
cache and lwIP in flash. Task priorities and stack sizes are not fixed. The design is in
[resources](../architecture/resources.md).

## Consequences

- The e-stop does not wait for the fill, and its delay does not grow with the step rate.
- Core 0 has 12 points of margin at 200 KB/s and 2 at 300 KB/s: the upload limit is a tuned figure,
  not a design property.
- The RAM budget is 56 KB, not the 64 KB of the issue, and the lowest value reached 63 KB with a build
  that is not the final one; the largest free block (31 KB) is a risk that the budget does not
  measure.
- A call that walks the task list is not made while the machine moves.
- Every figure is of one run, and the whole of core 1 rests on an estimate. The cost of the real
  planner and generator ([ADR 0007](0007-motion-architecture.md)) is not in it.
- Open: the priorities and stacks, the source of the 57 us tail, 80,000 steps/s, and the cause of the
  SD card that did not mount, the TMC drivers that stayed silent after a watchdog reset and the TMC read
  errors. Revisit if the real planner and generator take the whole of core 1 over its budget, or if
  the SD mount failure is a hardware fault.
