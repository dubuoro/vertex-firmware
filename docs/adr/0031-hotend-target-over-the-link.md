# 0031. The hotend target repeats over the link, and its duty is made in software

Status: Accepted
Date: 2026-12-25
Related: #261, [ADR 0029](0029-main-board-says-it-is-starting.md)

## Context

The toolhead controls the hotend and the main board owns the target and the configuration. A
toolhead that resets and answers again within 300 ms is not seen by the main board, so a target
that is repeated would heat it again. The output of the heater has no timer in use.

## Decision

A frame, `HEAT`, carries the target and the three gains after each `SYNC`. A toolhead takes a
target above 0 only after it has received one of 0 since its own start.

The duty is made by the state task, which decides at each 10 ms pass whether the output is on. The
PID runs every 100 ms.

The alternatives were a target sent once and acknowledged, which needs a second frame and a state
on both boards for what a repeated frame gives, and a hardware PWM on TIM1, which needs a new seam
and a timer that every stop also clears, and keeps its duty while the loop hangs.

## Consequences

- A lost `HEAT` is replaced 100 ms later.
- A toolhead that reset under a target stays off, and the main board clears the target when it sees
  the time map lost.
- A hung loop with the output on leaves it on until the watchdog, at most 100 ms.
- The mean duty has a resolution of one slot in the time it is taken over.
