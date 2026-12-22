# 0021. The state task runs above the tasks of the network

Status: Accepted
Date: 2026-12-22
Related: #200, [resources](../architecture/resources.md), [phase 4 report](../phases/04-web.md)

## Context

The state task and the two web servers ran on core 0 at priority 1, below `tcpip` (18) and `wifi`
(23). On the board, loading the page at rest delayed passes of the state task by up to 110 ms: of the
late passes, 61% of the time ran in `tcpip` and 37% in `wifi` (#200). The motion task cuts the
outputs when the state task has not passed for 100 ms, and a page load stopped a move.

Alternatives considered:

- **The state task on core 1,** below the motion task: the network cannot delay it, but it takes the
  core of the step interrupt, whose headroom would have to be measured again.
- **A limit on the rate of the file server:** it does not cover other traffic of the network.

## Decision

It was decided on 2026-12-22 that the state task runs at priority `configMAX_PRIORITIES - 1` (24),
above every task of core 0, and that the web servers stay at priority 1.

## Consequences

- The network waits while the state task works. A pass sleeps one tick at its end, and a read of a
  driver that does not answer sleeps while it waits.
- A halt of the state task, after a failed assertion, leaves no time on core 0 to the network. The
  `ESTOP` is sent by the task of core 1 and does not depend on it.
- It would be revisited if the passes of the state task grow long enough to disturb the network, or
  if it moves to core 1.
