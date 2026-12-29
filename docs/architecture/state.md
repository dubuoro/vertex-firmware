# State

The global state of a board is one top-level state plus orthogonal facets. This document is the
design as it is now; the reasoning is in [ADR 0004](../adr/0004-global-state-model.md).

## 1. Top-level states

| State    | Meaning                                                                  | Moves |
| -------- | ------------------------------------------------------------------------ | ----- |
| `INIT`   | Boot: the configuration is read and validated, the toolhead handshake    | no    |
| `IDLE`   | Ready and stopped                                                        | no    |
| `ACTIVE` | Running a command or a job                                               | yes   |
| `ERROR`  | A recoverable fault: motion stopped, safe outputs kept, `clear` accepted | no    |
| `ESTOP`  | Latched stop: only a reset of the board leaves it                        | no    |

`PRINTING` and `PAUSED` are not top-level states; they are values of the job facet.

## 2. Facets

| Facet                 | Values                                       | Owner                  |
| --------------------- | -------------------------------------------- | ---------------------- |
| Activity              | `NONE`, `HOMING`, `PROBING`, `MOVING`, `JOB` | the state task         |
| Homed axes            | bit mask                                     | the state task         |
| Job                   | `NONE`, `RUNNING`, `PAUSED`                  | the state task         |
| Heater (one for each) | `OFF`, `HEATING`, `HOLDING`, `AUTOTUNING`    | `thermal` of the board |
| Toolhead link         | `DOWN`, `UP`                                 | `proto`                |

Invariants, checked on the host and with `VERTEX_ASSERT`:

- The activity is `NONE` in every top-level state except `ACTIVE`.
- The homed mask is zero after `ESTOP`, and after an abort that loses the position.
- A job that is `RUNNING` or `PAUSED` is not combined with `ESTOP`.
- `AUTOTUNING` starts only from `OFF` and ends in `OFF`. It is refused while the job is `RUNNING` or
  `PAUSED`, and while the other heater is `AUTOTUNING`. The thermal protection limits stay active
  during it.
- Waiting for a temperature (`M109`, `M190`) is a step of the job, not a state.

## 3. Transitions

Events: `init_ok`, `init_fail`, `start`, `done`, `fault`, `clear`, `estop`. An event not listed for a
state is rejected and changes nothing. A reset of the board is not an event: it restarts at `INIT`.

| State    | `init_ok` | `init_fail` | `start`  | `done`   | `fault`  | `clear`  | `estop` |
| -------- | --------- | ----------- | -------- | -------- | -------- | -------- | ------- |
| `INIT`   | `IDLE`    | `ERROR`     | rejected | rejected | rejected | rejected | `ESTOP` |
| `IDLE`   | rejected  | rejected    | `ACTIVE` | rejected | `ERROR`  | rejected | `ESTOP` |
| `ACTIVE` | rejected  | rejected    | rejected | `IDLE`   | `ERROR`  | rejected | `ESTOP` |
| `ERROR`  | rejected  | rejected    | rejected | rejected | rejected | `IDLE`   | `ESTOP` |
| `ESTOP`  | rejected  | rejected    | rejected | rejected | rejected | rejected | `ESTOP` |

`clear` is accepted only with motion stopped and the cause resolved. An `init_fail` from an invalid
configuration (see [configuration](configuration.md) §3) leaves `ERROR`.

A pause of a move from the console is not a transition and not the job facet
([ADR 0016](../adr/0016-pause-brake.md)). `M25` brakes the move along its path and holds the rest,
and `M24` plays it: the board stays `ACTIVE` with activity `MOVING`, the drivers on and the flash
interlock held. Both lines are rejected outside a move, and `M24` also until the brake has left the
prepared parts. A move sent meanwhile is queued behind what is held. A brake that leaves nothing to
hold ends the pause by itself. `M112` stops as in any state.

A move of an axis that is not homed is refused. `G28`, from `IDLE`, homes the axes it names, or all
three, one after the other in the order X, Y, Z ([ADR 0017](../adr/0017-homing-sequence.md)). It is
answered `ok` when accepted, the board is `ACTIVE` with activity `HOMING`, and it ends in `IDLE`, or
in `!! homing` and `IDLE` when a switch is not found. A pause is refused meanwhile, any other line
waits for the end, a lost driver or an e-stop ends it as it ends a move, and the axes named lose their mark
while they are searched. A board with no switches wired refuses `G28`. `M998 X Y Z`, from `IDLE` and
within the travel, declares where the named axes are and marks them homed, without a step: it
stands in for homing where the switches are not wired.

`BED_MESH_CALIBRATE`, from `IDLE` with the three axes homed, makes the board `ACTIVE` with activity
`PROBING` until the last point is accepted or `ABORT` is given and the nozzle has been lifted
([bed mesh](bed-mesh.md) §3). Between its moves the board is at rest in that same state, with the
drivers on and the flash interlock held. `TESTZ`, `ACCEPT` and `ABORT` wait for the move before them, and
are refused outside a probing. Besides them it takes `M112`, `M104`, `M140`, `TURN_OFF_HEATERS`,
`M105`, `M114`, `M115` and the lines that change only the modes of a console; any other is `!! busy`. A
lost driver ends it, at rest too. A toolhead lost during one of its moves is a stop, as in any
move; at rest `TESTZ` and `ACCEPT` are refused until it is back, and `ABORT` ends the probing with the nozzle
where it is.

A driver that lost its supply takes the marks of all axes with it and disables the drivers. The
three drivers are asked for `GSTAT` before a move from `IDLE` and each one of a probing, when a `G1` move ends, on `M24` with
the move held and on `M998`, and one every 100 ms in turn whenever they are set up and the latch is
not set, at rest or moving. One that restarted or shut itself down is lost at once, one that does not
answer after three reads in a row. It is reported with `!! driver`: a move from rest is refused, and
a move under way or held is stopped without braking and dropped, with no e-stop. Nothing is asked
again until `M998` configures the drivers, and the next move enables them. A loss first found by
`M998` is not reported: the line sets the drivers up again, and the axes it does not name lose their
marks. A driver back from a lost supply starts at its reset current, and gets it until it is asked,
up to 300 ms; a loss and return shorter than that also moves its axis at a coarser microstep.

The driver of the extruder is watched by the toolhead ([configuration](configuration.md) §5). Its
loss is handled as one of these, at rest too, and reported with `!! toolhead driver lost`.

Lines come from two consoles, the serial one and the one of the web, and each is answered on the
console it came from; a line that answers no command, such as a failed homing, goes to both. The
distance mode (`G90`, `G91`) and the feed belong to the console, with one slot each for
`SAVE_GCODE_STATE` and `RESTORE_GCODE_STATE`; the offset of `G92` and the factors of `M220` and `M221`
are of the machine.

The console answers a line with `ok` when it is taken. One line at a time waits ([ADR
0020](../adr/0020-console-flow-control.md)): a move for room in the queue, `M400`, `G4`, `M84`,
`G28`, `BED_MESH_CALIBRATE`, `BED_MESH_CLEAR`, `BED_MESH_PROFILE` and `M109` for the moves to end, and `M109` then for the temperature. Meanwhile `M112`, `M25`,
`M24`, `M105` and `TURN_OFF_HEATERS` act at once and any other line is answered `!! busy`, except
the lines that change only the modes of the other console. An e-stop, a lost driver or a failed
homing drops the line that waits. A driver lost while `M109` waits for the temperature also clears
the target. `M84` and `M18` turn the drivers off and drop the homed marks. `M106` and `M107` take
their place in the order of the moves and are answered at once. Slicer lines move nothing and are
answered `// ignored:` and `ok`. The commands are in [G-code](gcode.md).

## 4. Owner and snapshot

- One state task owns the state and is the only writer. Events reach it through a queue.
- The top-level state, activity, homed mask, job and toolhead link fit in one 32-bit word published
  as a `std::atomic<uint32_t>`. Any task reads it without a lock. Each heater facet is read from
  its `thermal` module.
- `ESTOP` is raised through a latch, not through the queue. The latch is a `std::atomic<bool>` in
  DRAM, never in `.rodata`, that goes from false to true only. The e-stop input interrupt, the
  watchdog and the receipt of an `ESTOP` frame from the other board set it directly. The abort of
  the step generator reads it or is called by the same interrupt, so the stop does not wait for the
  state task. The state task sees the latch, moves to `ESTOP` and publishes the snapshot.
- A failed assertion sets the latch too. So does the state task when the step output stops by itself
  during a move: steps were lost and the position is no longer true.
- The task watchdog of the main board is 5 s and is fed by the state task. Its interrupt trips the
  latch, disables the drivers and aborts the step output at once, because the reset after it leaves
  `DRIVER_ENABLE` floating for about 0.95 s.
- The two tasks that keep a move going watch each other by a count of their passes. The state task
  trips the latch when the planner has not run for 20 ms with a move under way; without it the
  output goes on for the parts prepared ahead, 0.27 to 0.41 s at 30 mm/s. The planner cuts the
  outputs, as the watchdog does, when the state task has not passed for 100 ms with the output
  running; without it the queued move finishes. The second limit is over the 63 ms that a driver
  that does not answer holds the state task (three reads of 20 ms), which is a lost driver to
  report, not a hung task.

## 5. One machine for each board

- The main board runs the machine above.
- The toolhead runs its own, with the same top-level states, no job and no axes. Its facets are the
  heater (with `AUTOTUNING`), the extruder and the link to the main board. Its transition table is
  its own, in `toolhead`, not shared with the main board, so that it needs nothing of it; a host test
  compares the rows that matter for safety (`estop` from every state, and nothing leaving `ESTOP`).
- Without the configuration handshake the toolhead stays in `INIT`: it neither heats nor moves the
  extruder.
- The target of the hotend is the main board's and reaches the toolhead in `HEAT`
  ([link messages](link.md) §1), up to 245 °C. The toolhead holds it by a PID every 100 ms, on the
  mean of the readings, and switches the output at each 10 ms pass for the mean duty. The main board
  clears it at a stop, a lost link, a toolhead in `ESTOP` or `ERROR`, an update and a time map no
  longer locked, says so, and takes no target before the map is locked ([ADR 0031](../adr/0031-hotend-target-over-the-link.md)).
- A fault of the hotend's sensor or temperature ([safety](safety.md) §2) is an `estop` of the
  toolhead, whatever the heater was doing.
- With the heater on and the link `DOWN` for 300 ms (three SYNC periods of 100 ms) the toolhead cuts
  the heater alone and moves to `ESTOP`; without a run the SYNC is the only periodic frame. Only a reset of the toolhead leaves its `ESTOP`.
  A main board that restarts within that time is told by its `MAIN_BOOT`, on which a toolhead with its
  heater on stops the same way ([ADR 0029](../adr/0029-main-board-says-it-is-starting.md)).
  The reset is a CAN command, sent by the main board from its own `IDLE` after the operator confirms; a reset
  of the main board does not restart the toolhead, which stays in the safe state it reached, and the toolhead
  keeps its own protection when it restarts ([ADR 0012](../adr/0012-host-policies.md)).
- The boards exchange events over CAN (`ESTOP`, the heater state). Neither depends on the other to
  protect itself.
- A move needs the toolhead: without its link, or with it in `ESTOP` or `ERROR`, the main board
  stops a move under way and refuses a new one ([link messages](link.md) §3).
- The toolhead shows its state on its status LED: a blink of about 1 Hz in `INIT`, of about 8 Hz in
  `ERROR`, lit in `ESTOP`, dark in `IDLE` and `ACTIVE`. A failed assertion lights it too.

## 6. Reset

The main board restarts on a command from `web`, with a chip reset (`esp_restart()`), which clears
the latch and restarts at `INIT`. It is not a `clear`.

## 7. Moonraker mapping

`web` translates; the internal model does not take its shape from Klipper.

| Internal                       | `webhooks.state` | `print_stats.state` |
| ------------------------------ | ---------------- | ------------------- |
| `INIT`                         | `startup`        | `standby`           |
| `IDLE` or `ACTIVE`, job `NONE` | `ready`          | `standby`           |
| `ACTIVE`, job `RUNNING`        | `ready`          | `printing`          |
| job `PAUSED`                   | `ready`          | `paused`            |
| `ERROR`                        | `error`          | `error`             |
| `ESTOP`                        | `shutdown`       | `error`             |

`complete`, `cancelled` and the `error` of a job are not internal states; `web` derives them from
the result of the last job, which the board keeps until the next start or `SDCARD_RESET_FILE`. With
them it shows the file, the bytes taken of its size, the total time, the time without the pauses and
the message of an error. `printer.print.pause`, `resume` and `cancel` are each one line of the
console of the web: `M25`, `M24` and `CANCEL_PRINT`. `printer.print.start` hands the path to the
board, which answers it on that console as a `SDCARD_PRINT_FILE`: a line holds no path of the 95
characters that one may have. A path with `..`, a backslash, a quote or a control character is
refused. `clear` is offered as `RESTART`, and the reset of the board as `FIRMWARE_RESTART`.

## 8. A job

The job facet is `RUNNING` or `PAUSED` while the top state goes between `IDLE` and `ACTIVE` as each
line of the file asks. It starts from `IDLE`, and ends in one of three results, kept until the next
start:

| Result      | When                                                                       | Heaters and part cooler |
| ----------- | -------------------------------------------------------------------------- | ----------------------- |
| `complete`  | The file ended and its last move reached the pins                          | As the file left them   |
| `cancelled` | `CANCEL_PRINT`                                                             | Off                     |
| `error`     | A refused line, a lost driver, a card that failed, a line too long, a stop | Off                     |

A cancel or an error brakes the move under way along its path and drops what is queued once the
brake is held, so the axes stay homed at a known position. The move ends when the brake has reached
the pins. A homing under way stops at once. A pause takes no new line of the file; a move under way
is braked and held, and a wait under way goes on.

## 9. Not decided

- A main board whose toolhead never answers the handshake stays in `INIT` and asks again; whether it gives
  up is not decided ([link messages](link.md) §2).
- The e-stop input: it is not in [hardware](hardware.md). If it exists and stays asserted, `INIT`
  reads it and does not leave `ESTOP` (#26, #29).
- The 32-bit layout of the snapshot.
