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
| Toolhead   | Hotend heater off, extruder driver disabled, part cooler off                          |

The gate of the bed is made an output, low, right after the drivers at boot. At a reset it is held
off by the pull-down of the MOSFET module, which was not measured (#168); the heater stays
disconnected until it is. The hotend heater output of the toolhead has a 10 kOhm pull-down on the board, so it is
off from reset.

The hotend fan is not part of the safe state: it runs above 50 °C until the hotend is under 45 °C,
and whenever the thermistor gives no temperature, latched or not and with or without the main
board. Both fan outputs are set low at `init()`; their level while the board is in reset was not
measured.

Once a board is in `ESTOP` only a reset of the board leaves it ([state](state.md) §3). The latch that
holds it only goes from false to true, lives in DRAM and is set from interrupts, so the stop does not
wait for a task.

## 2. Paths to a stop

Every path turns the bed gate off, at once or at the next pass of the state task, and ends in the same three effects on the main board, in this order and before any frame is
sent: the step output aborted with `STEP` forced low, `DRIVER_ENABLE` high, the latch set with the
reason. The functions that do it run from IRAM and read no flash (`tools/iram_symbols.txt`, checked
by `tools/check_iram.py`, the CAN receive callback among them), because an interrupt may reach them
while a flash write has the cache off.

| Path                               | Detected by                                                       | Acts                                                                                                  |
| ---------------------------------- | ----------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------- |
| `M112`                             | The state task, when it reads the console line                    | Latch, abort, drivers, then frame                                                                     |
| E-stop or `M112` of the browser    | The web server task, when it reads the message                    | Latch, abort, drivers; the state task sends the frame                                                 |
| `ESTOP` frame from the other board | The CAN receive callback                                          | The same, and no frame back                                                                           |
| Task watchdog, 5 s                 | The watchdog interrupt, before the panic                          | The same, from the interrupt                                                                          |
| The planner not running            | The state task: no pass of the planner for 20 ms                  | `estop(Watchdog)` with a move under way                                                               |
| The state task not running         | The planner task: no pass of it for 100 ms                        | The same, from the planner task                                                                       |
| The stream lost                    | The state task: the ring starved, or the output stopped by itself | `estop(StepStream)`                                                                                   |
| The toolhead gone or stopped       | The state task: link `DOWN`, or `ESTOP` or `ERROR` reported       | With a move or a homing: `estop(LinkLost)`, or `estop(Remote)` for a reported state                   |
| The hotend sensor or temperature   | The state task of the toolhead, a reading each 10 ms              | Heater off, latch, `ESTOP` frame; the main board stops as for any and names the fault                 |
| The bed sensor or temperature      | The state task of the main board, a reading each 10 ms            | As `M112`, with the fault named                                                                       |
| The main board restarted           | The toolhead: `MAIN_BOOT` with the heater on                      | As a lost link: heater off, latch, `ESTOP` frame                                                      |
| A failed assertion                 | The assertion handler                                             | Drivers, latch, abort, then a halt with the watchdogs fed ([ADR 0015](../adr/0015-assertion-halt.md)) |

A lost driver, of either board, is not an e-stop: the move, if there is one, is stopped without braking and dropped,
the axes lose their mark, and `DRIVER_ENABLE` goes high until a move is taken after `M998`
([state](state.md) §3). There is no physical e-stop input
on the built board ([hardware](hardware.md)).

The toolhead acts on its own, without asking ([CLAUDE.md](../../CLAUDE.md) rule 3): the `ESTOP` frame
sets its latch and stops its outputs, and with the heater on and no `SYNC` for 300 ms it cuts the
heater alone and goes to `ESTOP` ([state](state.md) §5). Every stop of the toolhead turns the hotend
gate off. The faults of the hotend are these, on the raw count where no conversion is needed. Three
readings with a fault in a row, 30 ms, stop the board, and the gate is low from the first
([ADR 0039](../adr/0039-hotend-fault-three-samples.md)):

- an open sensor, a short or a failed read, and 255 °C or more, watched whether or not it heats;
- more than 5 °C under the target and no gain of 2 °C in 20 s;
- once the target was reached, 120 °C·s of shortfall below that 5 °C.

A board that stops sends one `ESTOP` with its
reason, again at each pass until the controller takes it ([link messages](link.md) §4).

The faults of the bed are these:

- a reading under 0 °C, which an open sensor gives, a short or a failed read, and `max_temp_c` or
  more, watched whether or not it heats. Three such readings in a row, 30 ms, are the fault, and
  the gate is low from the first ([ADR 0035](../adr/0035-bed-fault-three-samples.md));
- more than 5 °C under the target and no gain of 2 °C in 60 s;
- once the target was reached, 120 °C·s of shortfall below that 5 °C.

The bed target is cleared, and said, at every stop and when the toolhead is lost, latched, in error
or being updated. While the gate is on, the planner task watches the state task as during a move: no
pass for 100 ms is `estop(Watchdog)`. The temperature of the bed, for its PID and for `M105`, is the mean of
the last 1 s, the window of its PWM; the protection takes each reading.

A calibration (`PID_CALIBRATE`) replaces the PID of one heater by a relay and changes nothing else:
the faults above act during it, its target is cleared as any other, and the main board ends it
after 20 minutes.

A flash write suspends both cores, so none is made while the machine moves or the gate of the bed can
be on: the motion claim, which a bed target holds too, and the flash claim exclude each other
([ADR 0014](../adr/0014-flash-write-gate.md)). To save the bed mesh, the state task holds the gate low
and gives the claim back until the write ends, with the target kept. The hotend stays on meanwhile,
under the protection of the toolhead ([ADR 0041](../adr/0041-bed-mesh-saved-with-the-heaters-on.md)).

## 3. Latencies

| Event                                                         | Time measured                                 | Source                 |
| ------------------------------------------------------------- | --------------------------------------------- | ---------------------- |
| `M112` to `DRIVER_ENABLE` high                                | 44.7 to 45.0 us                               | Phase 2, five captures |
| `M112` to the last `STEP` edge                                | Within 19 us, none after `DRIVER_ENABLE` rose | Phase 2, five captures |
| `M112` of the main board to the latch of the toolhead         | 212 to 222 us, during a move                  | Phase 5, ten runs      |
| A stop of the toolhead to `DRIVER_ENABLE` high                | 661 to 752 us, during a move                  | Phase 5, ten runs      |
| Planner hung to the last `STEP` edge                          | 20.8 ms, `DRIVER_ENABLE` high at 20.9 ms      | Phase 2                |
| State task hung to the last `STEP` edge                       | 99.3 ms, `DRIVER_ENABLE` high at 99.4 ms      | Phase 2                |
| State task hung to `DRIVER_ENABLE` high, by the watchdog only | 5.0008 s                                      | Phase 2                |
| Silence on the link to the heater cut                         | 300.1 ms                                      | Phase 0 spike          |
| Toolhead loop stalled to the main board seeing the loss       | 240 to 250 ms                                 | Phase 5                |

- The path of the browser does not wait for the queue of lines. A message under way to a client
  that does not take it holds it up to 100 ms for each part, after which that client is closed. A
  client that sends a message a few bytes at a time holds it for as long as it goes on, which the
  server of the IDF does not limit. None of these times is measured (#186).
- The `M112` times start when the line leaves the console. The receipt on the USB and the wait for
  the state task to read it are not in them.
- The limits of 20 ms and 100 ms are not chosen from the longest pass under load. With the network
  loaded and a job streamed over serial, the longest gaps measured were 2.2 ms for the planner and
  4.6 ms for the state task. The 100 ms is over the 63 ms that a driver that does not answer holds
  the state task.
- The step rate reached 3,900 steps/s, and only the motor of X was present. A higher rate was not
  measured.
- The planner prepares parts ahead of the ring, so a hung planner with no watch would leave 0.27 to
  0.41 s of stream at 30 mm/s.

## 4. Limits that are known

- **`STEP` reads high for about 0.4 s after a reset**, until the firmware configures the pins: `STEP`
  of Y read high for 286 to 333 ms in ten resets over USB with the machine at rest, with one pulse and
  `DRIVER_ENABLE` high, drivers off, all along. The IDF memory test of the PSRAM is off: with it the
  same time was 699 to 751 ms. The copy of the code to the PSRAM, added since, starts the firmware 61 ms
  later by its log ([ADR 0038](../adr/0038-code-read-from-psram.md)); the pins were not captured again. In ten resets in the middle of a move, on an earlier firmware,
  `DRIVER_ENABLE`, which has no pull resistor, read high from 2 to 4 us before `STEP` rose. That both pins float in that time, and that the analyser reads a floating input as high,
  is inferred; the voltage was not measured. An axis loses its mark at a reset, so a step taken then
  does not move a position that is in use.
- **`DRIVER_ENABLE` can read low, drivers armed, after a reset.** In the phase 0 spike, with the motor
  supply off, it read low for about 0.95 s after a watchdog reset. A watchdog reset was not repeated
  with the supply on. The watchdog interrupt drives the line high at the expiry, and the reset that
  follows lets it float. It was decided that no resistor is added for now.
- **At power-up with the motor supply on**, `STEP` rose 25 to 95 us before `DRIVER_ENABLE` read high
  and stayed high for 133 to 139 ms, in nine power-ups of an earlier firmware; the time at power-up
  was not measured since. **At power-down**, `STEP` of X showed 2 to 34
  rising edges with `DRIVER_ENABLE` low, 3 to 7 ms after it fell, in seven cases; Y showed some later.
  Whether a driver counts any of these edges was not determined, and the shaft on X was not seen to
  move.
- **The gate of the bed stayed low with the MOSFET module connected** (#168), which has a pull-down
  of its own; the main board has none. GPIO 38 never rose across a reset by the task watchdog, and
  across a reset over USB showed only pulses of one sample (42 ns) during the boot. With the 24 V on
  and the logic unpowered, the analyser read the same 28 kHz signal on GPIO 38 and on GPIO 2, and
  the LED of the module stayed off. The duty of the bed is made in software, one on and one off in
  each second, so no PWM survives a reset.
- **At 60 °C the bed peaked at 61.5 °C** and after 5 minutes held 59.4 to 60.6 °C, in one run from
  28.6 °C (#262). Its integral waits while it rises faster than 0.1 °C/s; without that it peaked at
  63.3 °C, over the 3 °C asked for. With the
  gains of its calibration (25.5, 0.97 and 0) it held 59.2 to 60.7 °C for 10 minutes after 5, with
  a peak of 60.8 °C, in one run (#263).
- **The protection of the hotend ran on the board with a resistor for the sensor** (#258); its 100 ms
  were not measured. With the hotend connected the control (#261) held 200 °C between 199.7 and
  200.4 °C for over 5 minutes after a peak of 204.5 °C, and peaked at 233.6 °C for a target of
  230 °C. It peaked at 65.5 °C for a target of 60 °C. No target over 230 °C was run, and the reading
  of the thermistor was not checked against another thermometer. Only the bench command `!th heat`
  sets a target.
- **A hang of both tasks with the interrupts running** plays what was prepared and leaves the
  drivers armed until the watchdog at 5 s. It was not measured.
- **The brown-out** is not covered: it needs a switchable supply (#166).
- **The watchdog of the toolhead is 100 ms**, chosen from a longest pass of 54 us under CAN traffic,
  with a loop that has no heater, ADC or extruder work yet. The pass is measured again in phases 6
  and 7: 1.6 ms while heating at 200 °C (#261). That the heater is off at that reset rests on the
  pull-down of its gate, and was not measured with heat.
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
