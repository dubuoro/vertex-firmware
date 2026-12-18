# 0017. Homing is a sequence of legs run by the state task, with the reference at the trigger

Status: Accepted
Date: 2026-12-15
Related: #32, #124, [ADR 0007](0007-motion-architecture.md), [ADR 0016](0016-pause-brake.md)

## Context

The decision of 2026-11-21 on homing and probing (`00-spikes.md`, "Decision on homing and probing")
fixed two passes, a stop by the same abort as the e-stop, mechanical switches and the values of each
axis in the configuration. It left the layer of the sequence open, and how the position at the stop
is known. Homing is not built: `M998` stands in for it.

## Decision

1. **The sequence lives in `app`, in a class that the state task polls.** It runs each pass of the
   homing as legs: it sets the position of the axis, submits one move to `motion`, and asks for the
   next leg when the stream of the last one has ended. `motion` and the step interrupt know nothing
   of switches.
2. **The switches are a hal seam, `IEndStops`.** The platform aborts the step output from the
   interrupt of the switch edge, as the e-stop does, while the stop of an axis is armed. The state
   task reads whether it fired.
3. **The reference is the trigger of the slow pass.** The position of the axis is set to `min_mm`
   when the slow pass fires, and the position at which the stream stopped is not read back. The
   machine is then at most the overshoot past the switch, 1 step in the measurements of the decision
   of 2026-11-21, and that error is the one of the reference. The fast pass only brings the axis near,
   so its position is not needed either. This leaves `ticksPut()` and a count of the steps put out
   unbuilt: they are added if a use for the position at the stop is found.
4. **The legs of one axis**, toward the minimum switch, the only one the hardware has:
   1. if the switch is pressed, a back-off of `homing_retract_mm`, and a failure if it is still pressed;
   2. the fast approach, from a presumed position at `max_mm`, to a margin past `min_mm`, at
      `homing_fast_mm_s` capped by `max_speed_mm_s`; a failure if it ends without firing;
   3. a retract of `homing_retract_mm`, and a failure if the switch is still pressed;
   4. the slow approach at `homing_slow_mm_s`, over the retract and the margin; a failure if it ends
      without firing.
5. **The axes are homed in the order X, Y, Z**, those named by `G28` or all of them. An axis is
   marked homed when its slow pass fires and is unmarked when its homing begins, so a failure leaves
   the earlier axes homed and the failed one not.
6. **`G28` answers `ok` when it is accepted**, as `G1` does. The activity is `HOMING`, the board is
   `ACTIVE`, and the end is `IDLE`, or `!! homing` and `IDLE` after a failure. An e-stop, a lost
   driver and the watchdogs end it as they end a move. A pause is refused, and so is a move.
7. **A board without wired switches refuses `G28`** (`!! unsupported`): a search with no switch
   would drive the axis into its stop.
8. **The search of one leg is at most the longest line the planner takes.** A configuration whose
   travel plus the margin is longer is refused by `G28` with `!! travel`.

## Consequences

- The sequence is a host test with a simulated switch in the machine's coordinates, and the
  criterion of phase 2 for homing is measured there: the reported position within 1 step of the
  edge, from any starting position.
- The dead stop, with no deceleration, is the one decided on 2026-11-21. Its effect on the mechanics
  is checked on the machine (#124); if it is too hard, a leg stops through the cut of
  [ADR 0016](0016-pause-brake.md).
- On the ESP32-S3 the switches are read with the internal pull-up and their interrupt is in IRAM, so
  an unwired input reads as pressed: a homing backs off `homing_retract_mm` and fails, without
  moving toward the minimum. Not run on a board (#124).
- The probe on Z, and the probe on the toolhead over CAN, are not part of this decision.
