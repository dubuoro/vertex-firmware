# Phase 2: Motion XYZ

Status: IN PROGRESS

## Scope

Coordinated motion of X, Y and Z on the machine: the planner and the step generator of ADR 0007 in
place of the single-axis trapezoid of the walking skeleton, with pause and resume, homing, and the
e-stop and watchdog of the main board under a real planner. It is what phase 3 sends G-code to.

The exit criteria are in `README.md`, in two blocks. The bench block needs the boards and the
analyser. The machine block needs the machine assembled, with its three axes, a switch at one end
of each wired to the main board (X_MIN, Y_MIN, Z_MIN) and 24 V motor supply.

In scope:

- The planner queue, junctions, lookahead and the generator on three axes (#72).
- Pause and resume, homing in two passes, soft travel limits.
- The motion limits of the configuration (steps per millimetre, direction, travel, speed,
  acceleration, currents, homing speeds), with values verified on the machine.
- Console commands enough to drive it: `G0`/`G1` with X, Y, Z and F, `G28`, pause, resume, `M112`.

Out of scope:

- The G-code parser and the extended commands (phase 3), the web interface (phase 4).
- The extruder and pressure advance (phases 5 and 6), input shaping (phase 10). The structure of
  ADR 0007 leaves room for them.
- The toolhead and the CAN link: no change. A probe on Z, on either board, is not part of it.
- Heaters, which stay disconnected.
- The soak with the network and the SD card (#22): ADR 0008 stays proposed until both exist.
- Brown-out and power-up with the motor supply on (#26), which need a switchable supply.

A move outside the travel of an axis is refused. A move of an axis that is not homed is refused on
the machine; how the bench drives such an axis is left to the implementation.

## Approaches

- **Measure first (chosen).** `spikes/motion-cycles` runs the planner and the generator of the
  host model on the ESP32-S3 and counts cycles. It decides the integer fill in the interrupt or
  the `float` fill in a task before production code is written. It measures the code of the model,
  so the figure is measured again on the production code.
- **Thin slice:** the three-axis generator in production, straight lines, measured in place and
  then grown. It measures the real code early; a structure that does not fit is written twice.
- **Host first:** the whole of motion on the host, the board at the end. It does not wait for the
  bench; the cost is known last.

The order is: the measurement and the choice of fill; the generator and then the planner, tested on
the host; pause, homing, e-stop and watchdog on the bench; the machine.

## Built

## Measurements

## Bugs found

## Architecture changes

## Carried forward
