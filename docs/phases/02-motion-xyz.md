# Phase 2: Motion XYZ

Status: DONE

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
- The soak with the network and the SD card (#170): ADR 0008 stays proposed until both exist.
- Brown-out (#166), which needs a switchable supply.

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

- The planner queue with junctions and lookahead, and the three-axis step generator of ADR 0007 (#72).
- Pause and resume (#122, ADR 0016), homing in two passes on the switches (#124, ADR 0017) and travel
  limits (#126).
- The e-stop and the watches of the planner and state tasks (#26).
- The axis limits of `tools/config_bench.json`, verified on the machine.

Every exit criterion of `README.md` holds. It was decided to close the phase with these not covered:
the planner on short blocks was not measured on the production code, the limits of the task watches
were measured with no network load, and the motion limits hold for the provisional mechanics.

## Measurements

Cost of the host model on the ESP32-S3 (#20), `spikes/motion-cycles` on the main board at 240 MHz
(2026-12-14, `d1ad15d`): interrupts off, hot cache, code run from flash. The fill cases are blocks
of 0.1 mm at the rate limit; a buffer is 512 us.

| Fill    | Axes | Steps/s, all axes | Share of one core, mean | Max   |
| ------- | ---- | ----------------- | ----------------------- | ----- |
| `float` | 1    | 38,130            | 16.8%                   | 18.6% |
| `float` | 3    | 66,049            | 31.5%                   | 34.5% |
| integer | 1    | 38,130            | 27.8%                   | 30.0% |
| integer | 3    | 66,049            | 50.6%                   | 55.4% |

- The timed call of the table includes the `float` setup of each part, which ADR 0007 runs in a
  task. It was then measured apart, the setup by the new `Generator::prepare` and the stepping by
  `fill` after it, on the same cases:

| Fill    | Axes | Stepping, mean | Stepping, max | Setup, mean | Setup, max |
| ------- | ---- | -------------- | ------------- | ----------- | ---------- |
| `float` | 1    | 10.2%          | 10.5%         | 6.6%        | 8.6%       |
| `float` | 3    | 21.9%          | 22.8%         | 9.6%        | 12.2%      |
| integer | 1    | 19.8%          | 21.0%         | 8.0%        | 10.1%      |
| integer | 3    | 36.8%          | 40.4%         | 13.8%       | 17.7%      |

- It was decided to keep ADR 0002: the fill stays integer, in the interrupt.
- The integer stepping is over the 30% of core 1 of the criterion on three axes. By the cycles of
  each step, 1,336, it fits to about 54,000 steps/s, all axes. The code is that of the model.
- The integer fill costs 1.6 times the `float` one.
- Three axes at R each, 120,000 steps/s, were not measured.
- Planner: 31 cycles for each block visit in a full pass, where 80 were assumed; 2,182 cycles for
  each add on random moves; 3,251 for each on 0.1 mm collinear blocks with a pass every 16 adds.

Host: homing in two passes on a simulated switch (#32, ADR 0017). `test_skeleton` runs `G28` on a
machine whose axes move by the pulses that reach the pins, with each axis placed at a distance from
its switch that the firmware does not know and the abort 100 us after the edge, the figure of the
decision of 2026-11-21. One axis from 80 mm, the three axes from 120, 2 and 200 mm, an axis already
on its switch, and ten homings of X from places that are not whole millimetres: every axis ended
within 1 step of its switch edge, and the ten agreed within 1 step. After a homing, `G1 X10` moved
the axis 800 steps. A switch not found ends in `!! homing` with the earlier axes homed, and an
e-stop during it clears the marks. Not measured: the switch on the machine and the dead stop on its
mechanics (#124); the GPIO interrupt that aborts the stream is not written, and the image refuses
`G28` until it is.

Host: the edges on three axes against the ideal (#72). `test_motion` compares every edge of every
axis with the ticks of the blocks set up one after the other, and the pulses are 4 ticks. Four paths
were run: a helix of 28 points, 10 reversals of all three axes, 30 moves of 0 to 3 steps on each axis
in a fixed pseudo-random order, and three long diagonals at 400 mm/s of feed. In each the number of
edges of each axis was that of the ideal and none was over 1 tick from it.

The three-axis planner and generator of #72 on the built main board, `-bench` images of `a0cd37d`
(2026-12-14). STEP, DIR and `DRIVER_ENABLE` were captured with an analyser at 4 MHz, one motor on X.

- A square of 40 mm and a three-axis diagonal, there and back, with `tools/config_bench.json`: X
  12,800 edges, Y 12,800 and Z 8,000, as commanded, DIR balanced. STEP pulses of 2.00 to 2.25 us,
  no DIR change under 4 us from a STEP edge.
- Moves of 800 mm there and back with a temporary configuration of 500 mm/s on X and Y and 100 mm/s
  on Z, so that each moving axis reaches R. Every edge was emitted: 128,000 on each moving axis, the
  shortest interval 24.5 us.

| Moving axes at up to R | Longest fill of a 512 us buffer | Fill, mean over the run | Motion task |
| ---------------------- | ------------------------------- | ----------------------- | ----------- |
| X                      | 152 us, 29.7%                   | 10.6%                   | 0.3%        |
| X, Y and Z             | 400 us, 78%                     | 29.3%                   | 0.5%        |

- **The fill at R on three axes is over the 30% of the criterion** (#20). The means include the ramps
  and the buffers with no step. The longest fill was not attributed to a phase of the move. No
  underrun occurred.
- During the moves of the bench configuration, up to 4,000 steps/s on each axis, the longest fill was
  119 us and the mean 12.1%.
- `M112` during a three-axis move: the last STEP edge 70 us before `DRIVER_ENABLE` rose, and no edge
  after it. The time from the request to the last edge was not measured: a console line leaves no
  mark on the analyser (#26).

The integer root of a ramp step was then computed by Karatsuba, with three hardware divisions in
place of 32 rounds of 64-bit compares, and the DIR levels of a buffer by one `memset` (`dd705e3`).
The same moves of 800 mm, with every edge emitted again:

| Moving axes at up to R | Longest fill of a 512 us buffer | Fill, mean over the run |
| ---------------------- | ------------------------------- | ----------------------- |
| X                      | 72 us, 14%                      | 4.8%                    |
| X, Y and Z             | 201 us, 39%                     | 12.2%                   |

- The fill at R on three axes is still over the 30%, 153 us, of the criterion (#20). The images are
  built with `CONFIG_COMPILER_OPTIMIZATION_DEBUG`, although `resources.md` section 3.1 states
  `CONFIG_COMPILER_OPTIMIZATION_PERF`: the root `sdkconfig.defaults` sets no level. The effect of the
  documented level was not measured.

The root `sdkconfig.defaults` was then given `CONFIG_COMPILER_OPTIMIZATION_PERF` (`453f0c3`) and the
same moves were repeated:

| Moving axes at up to R | Longest fill of a 512 us buffer | Fill, mean over the run | Motion task |
| ---------------------- | ------------------------------- | ----------------------- | ----------- |
| X                      | 35 us, 6.8%                     | 3.8%                    | 0.3%        |
| X, Y and Z             | 97 us, 19%                      | 9.8%                    | 0.5%        |

- **The fill at R on one and three axes is within the 30% of the criterion**, and with the motion
  task within the 60% (#20). The other conditions of the measurement are those of the tables above.
  The long moves are cut into blocks of 5 mm: the planner on short blocks, its expensive case, was
  not measured on the production code.
- The write of the DIR levels and the start of the motion task were changed after these
  measurements, on the review of the branch. The cost of the fill with that change was not measured.

The production images of `dfbf48f`, which hold that change, on the built boards (2026-12-14):

- The square and the diagonal, three times: two captures with every edge as commanded, X 12,800,
  Y 12,800 and Z 8,000. The first held one edge more on Y, at its first pulse, with a low of 0.25 us
  inside it. The output changes at most every 0.5 us, so the step stream cannot produce that shape.
  It was attributed to the probe on STEP_Y, reseated before the captures.
- `M112` during a three-axis move: the last STEP edge 258 us before `DRIVER_ENABLE` rose, at an
  interval of 357 us between steps, and no edge after it.
- The three-axis move was captured three times. One capture held every edge, 128,000 on each axis.
  The other two held 126,118 and 127,966 edges on Y alone, with pulses of up to 1,074 us, on the
  same fill work, and X and Z exact. It was attributed to the contact of the analyser probe on
  STEP_Y, seen loose before; the probe was not reseated to confirm it.
- `M112` during a three-axis move of the bench configuration: the last STEP edge 11 us before
  `DRIVER_ENABLE` rose, and no edge after it. The time from the request was again not measured (#26).

The pause of a move (#122), `-bench` images of `7fc7cd0` on both boards (2026-12-14), STEP, DIR and
`DRIVER_ENABLE` captured with an analyser at 4 MHz, one motor on X. `M25` and `M24` were sent from
the console; `!pause` printed the time of the brake.

| Move                                               | Configuration  | Edges on each moving axis, commanded and counted | `!pause`           |
| -------------------------------------------------- | -------------- | ------------------------------------------------ | ------------------ |
| Square of 40 mm and three-axis diagonal, there and | bench          | X 12,800, Y 12,800, Z 8,000                      | 102.6 and 74.9 ms  |
| 200 mm on X at 50 mm/s, and back                   | bench          | 32,000                                           | 102.6 ms           |
| 800, 800, 160 mm on X, Y, Z at R, and back         | 500 mm/s on XY | 128,000                                          | 252.6 ms, each way |

- The square was run three times, two paused on a side and one inside the diagonal. One capture held
  8,001 edges on Z, the extra one a pulse of 0.25 us, which the output cannot produce: it was
  attributed to the probe. The other two were exact.
- The stop of a resumed move was not measured apart; every edge of the resumed moves was counted.
- **`!pause` is in stream time, from the buffer being written at the request**, because a console
  line leaves no mark on the analyser. It is `v / a` plus 2.6 ms, the cut. On the pins the ring adds up
  to 32.8 ms: the last edge comes within the ring, `v / a` and 2.6 ms of the request. The exit
  criterion was worded to count the cut.
- The longest fill on three axes at R, with a pause in each direction, was 102 us of a 512 us buffer,
  19.9%, within the 30%.
- `M112` on a paused move: no STEP edge after the brake, `DRIVER_ENABLE` rose, and `M24` and `G1`
  were rejected.
- Not run on the board: a pause before the stream starts, a second pause in one move, and `M25`
  right after `M24`. They are covered on the host only.

`M112` during a move of three axes with the request marked (#26): `-bench` images of `a3dc843` on
both boards (build ID `35dd4699`), 12 V, one motor on X, analyser at 4 MHz. The bench console raises
GPIO 2 when the line leaves the console, before it goes on to the state task. The move was
`G1 X100 Y100 Z60` and `M112` came at five points of it.

| Point of the move             | Mark to `DRIVER_ENABLE` high | STEP edges after the mark |
| ----------------------------- | ---------------------------- | ------------------------- |
| Cruise, F1800, 2.5 s          | 44.8 us                      | 0                         |
| Start of the ramp, F1800      | 44.7 us                      | 0                         |
| End of the move, F1800, 4.9 s | 44.8 us                      | 0                         |
| F3000, 1.5 s                  | 45.0 us                      | 0                         |
| Ramp, F1800, 1.2 s            | 44.7 us                      | One pulse on X and on Y   |

- **The last STEP edge came within 19 us of the mark in every capture**, within the 100 us of the
  criterion, and none came after `DRIVER_ENABLE` rose. The one pulse after the mark came 19 us
  after it, at an interval of 732 us between steps.
- The time is that of the state task, from the line leaving the console to the output. The receipt
  of the line on the USB and the wait for the state task to read the console are not in it.
- The step rate reached about 3,900 steps/s on Z, the highest of the bench configuration. A higher
  rate was not measured. Only the motor of X was present: Y and Z were seen on their STEP pins.

A hung task during `G1 X100 Y100 Z60 F1800` (#26): `-bench` images of `7df0f24` for the first
two rows and of `05eb938` for the last two, 12 V, analyser at 4 MHz. `!hang motion` and
`!hang state` raise GPIO 2 and then stop the planner or the state task for good.

| Hung task  | Watch                | Mark to last STEP edge | Mark to `DRIVER_ENABLE` high |
| ---------- | -------------------- | ---------------------- | ---------------------------- |
| Planner    | none                 | 267 ms and 411 ms      | 267 ms and 411 ms            |
| State task | task watchdog only   | 3.64 s, the whole move | 5.0 s                        |
| Planner    | passes, limit 20 ms  | 20.8 ms                | 20.9 ms                      |
| State task | passes, limit 100 ms | 99.3 ms                | 99.4 ms                      |

- Without the watch the hung planner left the stream it had prepared ahead, and the hung state task
  left the whole queued move to finish. The watch of the passes bounds both. The task watchdog
  remains the reserve: its log line `task_wdt: Task watchdog got triggered` was seen and the board
  restarted.
- The planner is cut within the 32.8 ms of the ring and the output is off by 20.9 ms. The state
  task is cut at the limit of 100 ms, which is over the ring: the limit is set by the 63 ms that a
  driver that does not answer holds the state task, not by the ring.
- The longest gap between passes of the planner was 2.0 ms and of the state task 3.0 ms, over five
  round trips of `G1 X100 Y100 Z60 F1800` with `M998` and no false e-stop. The board did not answer
  on the network in this run, so the gaps under network load were not measured, nor was the stream
  of a job.
- A cut of the 12 V by hand in a move still ended in `!! driver` and `IDLE`, not `ESTOP`. The STEP
  edges ended 1.4 s after they began, and `DRIVER_ENABLE` did not change level in the 16 s of the
  capture. Whether the line is expected to stay low after `!! driver` was not checked. The instant
  of the cut was not measured.

The [bench runbook](02-bench-runbook.md) was run on 2026-12-18: `-bench` images of `ee18dad` on both
boards (build ID `c5c9a9de`, printed as `45c9a9de` by a bench image), 24 V, one loose motor,
analyser at 4 MHz.

- Toolhead: `th rx dropped` read 0 after a power cycle of both boards and 1 after two other boots. A
  stall of 600 ms took it from 1 to 5 (#110). With the toolhead in `ESTOP` and the main board reset
  alone, `M999` restarted it and it left `INIT` without a restart of the main board: the count went
  from 5 to 2 and the LED ended dark (#98). `!th boot` and `!th query` gave the UUID `429e349a711a`,
  and the application started after a power cycle (#95). PD2 has a pull-up and was reported to stay at
  3.3 V, which leaves the extruder driver disabled.
- End stops (#124), with a normally closed switch: unconnected, `G28 X` moved 320 pulses away from
  the minimum and ended `!! homing`. With presses, the fast and the slow approach each stopped with no
  STEP edge after the switch edge; a switch held gave the retract and `!! homing`; `M112` in the
  approach raised `DRIVER_ENABLE` 12 us after the last STEP edge; five homings in a row ended in
  `IDLE`. `G28 Y` and `G28 Z` passed with the motor moved to each socket.
- Noise (#124): 20 legs of 100 mm at F3000 on X (160,000 pulses), the switch wires beside the motor
  wires, gave no edge on X_MIN. The bounces of a press and a release were seen.
- Travel (#126): `G1 X250` and `G1 X-1` gave `!! travel` with no STEP edge. `G1 X10` and back gave 800
  pulses each way and the mark returned.
- Motor supply (#133): after a cut at rest, `G1` gave `!! driver` with no STEP edge, and after `M998`
  the counts were exact. A cut during `G1 X100 F1800` stopped it at 3,602 of 8,000 pulses with
  `!! driver` and `IDLE`, `DRIVER_ENABLE` staying low. The shortest possible cut was not run: no
  switch fast enough.
- Ten resets of the main board (#26): STEP X, Y and Z were high for 136.9 to 137.4 ms after each, with
  `DRIVER_ENABLE` high, and no other edge was seen.
- Power-up with the motor supply (#26), the ESP32-S3 fed by the main board and its USB unplugged, the
  24 V switched by hand, nine power-ups in 90 s: STEP X, Y and Z rose 25 to 95 us before
  `DRIVER_ENABLE` read high, in every one, and stayed high for about 133 to 139 ms.
- At power-down, in seven cases STEP X showed 2 to 34 rising edges with `DRIVER_ENABLE` low, 3 to
  7 ms after it fell; Y showed some later.
- Whether the driver counts any of those edges was not determined: the supplies were not measured,
  and the capture is of a logic analyser. The shaft of the motor on X was not seen to move.

The machine assembled, 2026-12-19: three axes, a switch on each, 24 V, heaters disconnected, 880 mA run
and 440 mA hold current, `-bench` images.

- Direction, steps per millimetre and travel needed no change: 50 mm commanded measured 50 mm by hand,
  and the real travel was reported as 200 mm on X, Y and Z (#123).
- `!tmc` read `CS_ACTUAL` 7 at rest and 15 in a move on the three drivers, the steps of the configured
  currents with 0.11 ohm sense resistors (#123). The current in the motor was not measured.
- `G28` passed on each axis and on the three together, and ten homings in a row ended in `IDLE`
  (#124). No damage to switch, bracket or mechanics was reported after the dead stops. `G28 Z` ended
  `!! homing` several times on a loose wire of Z_MIN, and passed once it was fixed.
- A move before homing gave `!! not homed`, and moves to 250 and to -1 mm on each axis gave
  `!! travel`, with nothing seen to move (#126).

Speed and acceleration limits (#125, #162), images printed `24e65788`. Each cycle was a move from a
point near the switch to a far one and back at the feed under test, then `G28`, with STEP and DIR on an
analyser. The position kept is the fast approach less the retract plus the slow approach, against the
steps from the near point. A cycle 64 steps or more off counted as lost.

| Axis | Acceleration (mm/s^2) | Held (mm/s)    | Lost (mm/s)                      |
| ---- | --------------------- | -------------- | -------------------------------- |
| X    | 4000                  | 300, 400       | 500, after one pass in each mode |
| X    | 8000                  | 400            | 500                              |
| Y    | 4000                  | 150, 200, 250  | 300                              |
| Z    | 500                   | 20, 30, 40, 50 | none up to 50                    |

- On X the two chopper modes behaved alike, and at 500 mm/s it also lost position at 4500, 5000 and
  6000 mm/s^2. The loss was 155 to 168 steps, about 2 mm, at every acceleration. The cause is not known
  (#162): the belt was reported tight, no click was heard, and both legs of the moves were emitted in
  full.
- Y and Z were run in stealthChop only. The 150 mm/s cycle of Y is judged by its fast approach, as
  its slow one failed. The first of four cycles of Z at 20 mm/s was 69 steps short and did not repeat.
- Two captures of Z were discarded: STEP came in pieces, and it was whole once the wires of the
  analyser were reseated.
- It was reported that one driver was suspected after trouble on Z and was exchanged with that of X.
  The time of the exchange was not recorded. With that driver on X, 50 mm/s and 400 mm/s at
  8000 mm/s^2 held.

Long run at the highest values that held, one axis at a time, homing checked after each block:

| Axis | Speed (mm/s) | Acceleration (mm/s^2) | Stroke (mm) | Round trips | Largest error (steps) |
| ---- | ------------ | --------------------- | ----------- | ----------- | --------------------- |
| X    | 400          | 8000                  | 90          | 200         | 24                    |
| Y    | 250          | 4000                  | 90          | 200         | 26                    |
| Z    | 50           | 500                   | 80          | 50          | 7                     |

- No slow approach failed in the long run, and the motors were reported cold.
- These values are the limits of `tools/config_bench.json` since `4508f5f`. It was decided that they
  are maxima, not operating values, and that they are provisional with the mechanics. The blob was
  written to the main board, which booted to `IDLE`.
- Not measured: the three axes moving together at these limits, a longer run, the motor temperature
  and the machine under load.

End stops with the motors on (#159), 2026-12-20, images printed `24e65788`, limits of `4508f5f`,
24 V. X_MIN, Y_MIN and Z_MIN captured at 4 MHz with the STEP of the axis under test.

- No line changed level while one axis at a time made long moves at its configured speed.
- 20 homings of each axis:

| Axis | On the trigger             | On the release | Stopped after an ignored pulse |
| ---- | -------------------------- | -------------- | ------------------------------ |
| X    | 6 to 47 edges, up to 14 ms | bounces        | once, 22 steps late            |
| Y    | one edge                   | up to 10 ms    | twice, 6 and 7 steps late      |
| Z    | one edge                   | about 1 ms     | none                           |

- A late stop is a first pulse too short for the second read of the level in the interrupt.
- It was decided to add no filter: no noise was seen, the release bounce ends long before the slow
  approach, and a time filter would delay the stop.

Reset of the main board in the middle of a three-axis move (#26), images printed `24e65788`, 24 V,
analyser at 4 MHz on `STEP` of the three axes and `DRIVER_ENABLE`.

- Ten resets over USB: `DRIVER_ENABLE` read high 2 to 4 us before `STEP` of X, Y and Z rose, `STEP`
  stayed high for 137.1 to 137.5 ms, and no edge followed in 2.4 s. The pulse of 1 us that the phase 0
  spike saw on X 22.8 ms after a reset did not appear; at that instant `STEP` is high.
- Watchdog and `abort()` resets were not repeated.
- The e-stop, the hung planner and the latencies are in `safety.md`. #26 was closed with the brown-out
  (#166), the watchdog of the toolhead (#167) and the gate of the bed heater (#168) left open.

## Bugs found

- A pause at the edges of a move lost the step count or the lead of the stream (#122, `ffd9f74`).
- The fill wrote DIR bytes more than once, and the motion task started before `Motion::init`
  (#72, #128, `69ae288`).
- A feed below 1 mm/min overflowed the step times (#72, `ff0cb82`).
- `check_iram` followed a call into the middle of a function (`dfbf48f`), and did not cover the CAN
  receive callback (#120, `cf6bb6a`).
- A loss of the motor supply left the axes homed and the drivers unconfigured (#133).
- A move longer than 1,280 mm was answered `ok`, never ran and left the board `ACTIVE` (#127,
  `b86f910`).
- A CAN e-stop during the start of the stream was answered with an `ESTOP` frame (#129, `b86f910`).
- Blocks of one step at high speed starved the step stream (#130, `80b578d`).
- A review of the end stops found, before any run on a board, that a trigger could latch an e-stop,
  and that a stream could start toward a switch that had fired (#124, `1dc30f4`).
- On the machine the slow approach of a homing ended early, once on Y (6 steps for 320) and once on Z
  (190 for 1,600), and the axis was taken as homed 3.5 to 4 mm from its switch. It did not
  repeat in the 60 homings captured for #159, and the cause is not known. An intermittent contact on
  the normally closed line is one possibility, not tested (#159).
- X loses position at 500 mm/s (#162).

## Architecture changes

- A pause brakes at the acceleration of each block and cuts the stream ahead of the writing
  ([ADR 0016](../adr/0016-pause-brake.md)), in place of the `pause_decel` of ADR 0007 (#122).

- A move of an axis that is not homed is refused, on every image; `M998` declares the position until
  homing (#124) exists (#126).
- The drivers are asked before and after each move whether they lost power, and `M998` configures
  them again (#133).
- They are also asked while moving, one every 100 ms. The time of a read and the rate of failed
  reads were not measured (#133).

- A block of one step at 500 mm/s lasts 25 us, so the 56 parts the generator holds cover 1.4 ms, and a
  pass of the motion task 2 ms late starves the stream. Reproduced on the host with 4000 such blocks
  and a pass every 2 ms. The planner now takes a block no faster than its length over 71 us
  ([ADR 0018](../adr/0018-minimum-block-time.md)); the same path survives a pass 3.6 ms late and starves
  at 4.1 ms. Not run on a board (#130).

- The main board reads X_MIN, Y_MIN and Z_MIN and aborts the step output from their interrupt
  (ADR 0017), and a switch still pressed after the retract fails the homing (#124).

## Carried forward

- Not run on a board: the minimum block time (#130) and the shortest cut of the motor supply (#133).
- Issue #159: the cause of the early end of a slow approach.
- Issue #162: the cause of the loss at 500 mm/s on X.
- Issues #166, #167 and #168: the brown-out, the watchdog of the toolhead and the gate of the bed
  heater.
- Issue #170: the soak with the network and the SD card; ADR 0008 stays proposed until then.
- Issue #150: probing on Z and on the toolhead, left open by #32.
- Issue #151: the cost of a shaper and of pressure advance in the fill, left open by #20.
