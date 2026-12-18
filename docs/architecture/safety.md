# Safety

The safe state of each board, the paths that lead to it, how long each takes as measured, and what
is not covered. The rules that bind the code (safety is structural, each board protects itself
alone) are in [CLAUDE.md](../../CLAUDE.md); the states are in [state](state.md), the frames in
[link messages](link.md) §4 and the pins in [hardware](hardware.md). The measurements are in the reports of
phases 0 and 2; a figure from the phase 0 spikes is marked as such, since it was taken on another
image.

## 1. Safe states

| Board      | Safe state                                                                            |
| ---------- | ------------------------------------------------------------------------------------- |
| Main board | `DRIVER_ENABLE` high (drivers off), `STEP` low on the three axes, bed heater gate low |
| Toolhead   | Hotend heater off, extruder driver disabled                                           |

The bed heater is not connected until phase 7, and the firmware does not configure its output
before then. The hotend heater output of the toolhead has a 10 kOhm pull-down on the board, so it is
off from reset.

Once a board is in `ESTOP` only a reset of the board leaves it ([state](state.md) §3). The latch that
holds it only goes from false to true, lives in DRAM and is set from interrupts, so the stop does not
wait for a task.

## 2. Paths to a stop

Every path ends in the same three effects on the main board, in this order and before any frame is
sent: the step output aborted with `STEP` forced low, `DRIVER_ENABLE` high, the latch set with the
reason. The functions that do it run from IRAM and read no flash (`tools/iram_symbols.txt`, checked
by `tools/check_iram.py`, the CAN receive callback among them), because an interrupt may reach them
while a flash write has the cache off.

| Path                               | Detected by                                                       | Acts                                                                                                  |
| ---------------------------------- | ----------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------- |
| `M112`                             | The state task, when it reads the console line                    | Latch, abort, drivers, then frame                                                                     |
| `ESTOP` frame from the other board | The CAN receive callback                                          | The same, and no frame back                                                                           |
| Task watchdog, 5 s                 | The watchdog interrupt, before the panic                          | The same, from the interrupt                                                                          |
| The planner not running            | The state task: no pass of the planner for 20 ms                  | `estop(Watchdog)` with a move under way                                                               |
| The state task not running         | The planner task: no pass of it for 100 ms                        | The same, from the planner task                                                                       |
| The stream lost                    | The state task: the ring starved, or the output stopped by itself | `estop(StepStream)`                                                                                   |
| A failed assertion                 | The assertion handler                                             | Drivers, latch, abort, then a halt with the watchdogs fed ([ADR 0015](../adr/0015-assertion-halt.md)) |

A lost driver is not an e-stop: the move, if there is one, is stopped without braking and dropped,
the axes lose their mark, and `DRIVER_ENABLE` goes high until a move is taken after `M998`
([state](state.md) §3). There is no physical e-stop input
on the built board ([hardware](hardware.md)).

The toolhead acts on its own, without asking ([CLAUDE.md](../../CLAUDE.md) rule 3): the `ESTOP` frame
sets its latch and stops its outputs, and with the heater on and no `SYNC` for 300 ms it cuts the
heater alone and goes to `ESTOP` ([state](state.md) §5). A board that stops sends one `ESTOP` with its
reason, again at each pass until the controller takes it ([link messages](link.md) §4).

A flash write suspends both cores, so none is made while the machine moves: the motion claim and
the flash claim exclude each other ([ADR 0014](../adr/0014-flash-write-gate.md)).

## 3. Latencies

| Event                                                         | Time measured                                 | Source                 |
| ------------------------------------------------------------- | --------------------------------------------- | ---------------------- |
| `M112` to `DRIVER_ENABLE` high                                | 44.7 to 45.0 us                               | Phase 2, five captures |
| `M112` to the last `STEP` edge                                | Within 19 us, none after `DRIVER_ENABLE` rose | Phase 2, five captures |
| `ESTOP` frame to its effect on the other board                | 0.14 ms and 0.08 ms                           | Phase 0 spike          |
| Planner hung to the last `STEP` edge                          | 20.8 ms, `DRIVER_ENABLE` high at 20.9 ms      | Phase 2                |
| State task hung to the last `STEP` edge                       | 99.3 ms, `DRIVER_ENABLE` high at 99.4 ms      | Phase 2                |
| State task hung to `DRIVER_ENABLE` high, by the watchdog only | 5.0008 s                                      | Phase 2                |
| Silence on the link to the heater cut                         | 300.1 ms                                      | Phase 0 spike          |

- The `M112` times start when the line leaves the console. The receipt on the USB and the wait for
  the state task to read it are not in them.
- The limits of 20 ms and 100 ms are not chosen from the longest pass under load. The longest gaps
  measured were 2.0 ms for the planner and 3.0 ms for the state task, with no network load and no job
  streaming. The 100 ms is over the 63 ms that a driver that does not answer holds the state task.
- The step rate reached 3,900 steps/s, and only the motor of X was present. A higher rate was not
  measured.
- The planner prepares parts ahead of the ring, so a hung planner with no watch would leave 0.27 to
  0.41 s of stream at 30 mm/s.

## 4. Limits that are known

- **`DRIVER_ENABLE` has no pull resistor and reads low, drivers armed, for about 0.95 s after any
  reset.** The watchdog interrupt drives it high at the expiry, and the reset that follows lets it
  float. The 0.95 s is from the phase 0 spike and was not repeated on the production image. It was
  decided that no resistor is added for now.
- **One `STEP` pulse of 1 us on X was seen about 22.8 ms after a reset**, in 5 of 7 runs of the
  spike, and not in others. The cause is not isolated and a TMC2209 accepts a pulse of 1 us, so the X
  motor may take one microstep after a reset. It was not looked for on the production image (#26).
- **The heater gate floats high after a reset, and a hardware PWM on it survives the reset.** The
  heaters are disconnected until phase 7, where the gate is designed: it has to be in a defined state
  at reset and no PWM may survive one.
- **A hang of both tasks with the interrupts running** plays what was prepared and leaves the
  drivers armed until the watchdog at 5 s. It was not measured.
- **The brown-out and the power-up with the motor supply on** are not covered: they need a
  switchable supply.
- **The watchdog of the toolhead** has no chosen timeout: it runs with the 1 s of the spikes (#26).
- **A driver back from a cut of the motor supply stays enabled at its reset current until it is
  asked**, up to 300 ms. Neither this nor the disabling that follows was run on the board
  ([state](state.md) §3, #133, #155).

## 5. How it is checked

- Host: the table of transitions has `estop` from every state and nothing leaves `ESTOP`; the
  skeleton tests cover each path of §2, the remote stop that cancels the start of the stream, and
  the two heartbeats (`test_skeleton`, `test_heartbeat`).
- Build: `check_iram` on both main-board images, and the ISR-safe, `double` and heap checks of
  `check_all`.
- Bench: the captures of §3, taken with an analyser on `STEP`, `DRIVER_ENABLE` and a mark pin that
  the bench console raises when `M112` leaves it.
