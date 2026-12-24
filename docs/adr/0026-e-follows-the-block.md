# 0026. E follows each block of the plan

Status: Accepted
Date: 2026-12-23
Related: #227, #229, [ADR 0006](0006-extruder-step-delivery.md), [ADR 0007](0007-motion-architecture.md)

## Context

`motion` plans three axes. The extruder has to move in step with them, pause and brake with them,
and retract with them at rest, while its steps are made on the other board and the step interrupt
of the main board has no pin for it.

## Decision

A block carries the signed steps of E as a fourth lane beside the three axes, outside the length
and the junction geometry of a move with XYZ; a move of E alone has the length of its filament.
The motion context computes the step times of E from each prepared part and hands them to
`motion::IExtrusionSink` no further than a pause asked at that moment would cut.

Alternatives: E as a fourth axis reaches homing, configuration, web and the step lanes, and would
change the length of a path; E computed by a module of its own keeps the planner as it is, but the
timing of a part would exist twice and could diverge.

## Consequences

- A pause and a brake apply to E with the arithmetic of an axis, and nothing sent is recalled.
- The step interrupt computes no step of E.
- The lead of the sink over the play is the committed ring and a few buffers, about 34 ms computed
  from the constants, against 60 ms in the spike; it is to be measured (#65).
- A change of flow between blocks is held by a jump speed, as the junction geometry does not see E.
- A sink that stays full holds the motion, which starves a moving stream, rather than losing steps
  of E.
- Each prepared part with E is copied for the motion context, which costs RAM.
