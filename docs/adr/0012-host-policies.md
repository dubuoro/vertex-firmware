# 0012. Host-side policies: the job values, the report of a limit, the toolhead's exit from ESTOP and the tick width

Status: Accepted
Date: 2026-11-22
Related: #34, #28, #33, #26, #24, [ADR 0003](0003-machine-configuration.md), [ADR 0004](0004-global-state-model.md),
[ADR 0005](0005-time-base.md), [configuration](../architecture/configuration.md), [state](../architecture/state.md)

## Context

ADR 0003, ADR 0004 and ADR 0005 are accepted and each left points open that no spike could settle. These have an
answer now:

- ADR 0003 proposed which values a job may set (acceleration, speed, jerk and pressure advance) and left open
  whether a request above the ceiling is limited silently or limited and reported.
- ADR 0004 left open whether a reset of the main board restarts the toolhead or a CAN command does. The fail-safe
  spike (#26) measured that the toolhead cuts its heater alone 300 ms after the last SYNC, and that a heater cut
  or an e-stop of either board reaches the other within 0.15 ms; the update spike (#24) showed that the toolhead
  application can be asked over CAN to reset itself (the request to enter the bootloader).
- ADR 0005 kept the width of the tick provisional until its cost was measured. On the Cortex-M0+ a 64-bit schedule of
  the next step costs 26 cycles more than a 32-bit one (0.53% of the core at 13,000 steps/s) and on the ESP32-S3
  5 cycles more (the phase 0 report, "Cost of the tick types").

## Decision

It was decided on 2026-11-22 that:

1. **A job may set acceleration, speed, jerk and pressure advance**, each held at the lesser of the request and
   the configured value. Steps per millimetre, polarity, current and the travel limits are in the blob only.
2. **A request above the ceiling is limited and reported.** The value applied is the ceiling, the setter returns a
   status that `web` shows, and the job goes on.
3. **The toolhead leaves `ESTOP` only by a reset, and the reset is a CAN command.** A reset of the main board does
   not restart the toolhead, which stays in the safe state it reached (the heater cut after 300 ms of silence). The
   main board sends the command only from its own `IDLE`, after the operator confirms, and the toolhead keeps its own
   protection when it restarts.
4. **The tick stays 64-bit absolute with 32-bit durations**, as in ADR 0005, the measured cost being small on both
   boards.

## Consequences

- The ceiling of the blob stays the one place where a limit is set, and a slicer profile above it is neither
  silent nor fatal: the print goes on at the ceiling and the interface says so.
- The toolhead needs a reset command in `proto`, which is a phase 5 message; until then a reset of the toolhead is
  its power or a double reset. The command is the only message that leaves a latched `ESTOP`, so it is rejected from
  anything but the main board's confirmed request.
- The rule that each board protects itself alone is not weakened: a toolhead that lost the main board stays safe, and
  the restart gives the main board no way to switch the heater back on without the toolhead's own checks.
- The strong types of `core` stay as they are, and the 32-bit alternative with a wrap-safe comparison is not built.
- Not decided here: the format of the reset command and of the status of a limited request, and the e-stop input (#29).
