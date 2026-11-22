# 0004. Global state: one top-level state and orthogonal facets, with a lock-free e-stop latch

Status: Accepted
Date: 2026-11-17
Related: #28, #26, #20, #24, #29, #32, [ADR 0002](0002-step-generation.md)

## Context

`motion`, `thermal`, `gcode` and `web` all depend on the state of the machine, and the e-stop path
is a non-negotiable (1 and 3). Measured in ADR 0002: an abort raised from an IRAM-safe interrupt
begins 7 us after the request (17 us at most), and from a task it takes 80 to 190 ms. The state
task cannot be on the path of the stop.

Alternatives considered:

- **One flat enum:** simple, but it multiplies states (printing while homing, paused with the
  heater on) and each new combination is a new value.
- **Full hierarchical state machines:** expressive, but heavy for firmware without a heap.
- **`ESTOP` as an event in the owner queue:** one writer and one table, but the reaction is as slow
  as a task.
- **The interrupt writes the whole state with a compare-and-swap:** fast, but two writers break the
  single owner and the transition table stops being the only rule.
- **Heater states as substates of `ACTIVE`:** pre-heating happens in `IDLE`, so the heater is a
  facet of its own.

## Decision

A small set of top-level states (`INIT`, `IDLE`, `ACTIVE`, `ERROR`, `ESTOP`) with orthogonal facets
(activity, homed axes, job, heater with `AUTOTUNING`, toolhead link). One state task owns and
writes the state, published as an atomic 32-bit snapshot. `ESTOP` is raised through an atomic latch
set by the interrupt, the watchdog or the other board, and the state task follows it. Each board
runs its own machine and protects itself alone. `web` maps the model to Klipper and Moonraker
states and the model does not take its shape from them. The design, the transition table and the
mapping are in [state](../architecture/state.md).

## Consequences

- The transition table covers the top-level state only and is a host test: every state and event
  pair moves to a defined state or is rejected. The facet invariants are host tests as well. The
  table is in `lib/app/include/vertex/app/state_table.hpp` and the test restates it from
  [state](../architecture/state.md) §3 in `test/test_state`.
- The toolhead has a table of its own in `lib/toolhead/include/vertex/toolhead/state_table.hpp`,
  and the rule that cuts its heater when the link is lost, tested in `test/test_toolhead_state`.
  Two tables can diverge, and the test of the safety rows is what keeps them apart. A shared table
  in `core` was set aside because `core` holds types and constants, and because it would couple
  the two boards to one set of events.
- The stop does not wait for the state task, at the cost of a second path into `ESTOP` (the latch)
  beside the queue. The latch can only be set, so it cannot disagree with the state task for long.
- A cross-facet combination can be invalid, so each invariant is an assertion and a test.
- The main board can restart by a command from `web`, because a chip reset clears the latch.
- Open: the reset of the toolhead, the e-stop input that [hardware](../architecture/hardware.md) does
  not list, the timeout of the toolhead link (#26), the layout of the snapshot, and the job state
  that [ADR 0003](0003-machine-configuration.md) leaves to this decision and to #20. Revisit if a
  state is needed that no combination of facets can express.
