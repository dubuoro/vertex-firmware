# Phase plan and reports

Phases are ordered by the risk they retire, not by how visible the output is. A report is
append-only history: what was built, measured, and broke, and which architecture text changed.

| Phase | Name                | Goal                                                 | Report                                    |
| ----- | ------------------- | ---------------------------------------------------- | ----------------------------------------- |
| 0     | Spikes              | Retire the largest risks with measured experiments   | [00-spikes](00-spikes.md)                 |
| 1     | Foundations and CI  | The base every later phase builds on, and its checks | [01-foundations](01-foundations.md)       |
| 2     | Motion XYZ          | Coordinated, pausable, homed motion on the machine   | [02-motion-xyz](02-motion-xyz.md)         |
| 3     | G-code and commands | Sliced files run from the serial console             | [03-gcode](03-gcode.md)                   |
| 4     | Web interface       | HTTP and WebSocket with motion running               | [04-web](04-web.md)                       |
| 5     | CAN and toolhead    | The link between the boards, its faults and update   | [05-can-toolhead](05-can-toolhead.md)     |
| 6     | Extrusion           | Extruder steps over CAN and pressure advance         | [06-extrusion](06-extrusion.md)           |
| 7     | Thermal and safety  | Both heaters, each behind its protection             | [07-thermal-safety](07-thermal-safety.md) |
| 8     | Storage and jobs    | SD card, files from the web and jobs                 | [08-storage-jobs](08-storage-jobs.md)     |
| 9     | Bed mesh            | Mesh probed by hand, stored and compensated in Z     | [09-bed-mesh](09-bed-mesh.md)             |

## Plan

Phases after 0 are revised as the spikes report. Each phase opens with its exit criteria
written here before work starts. The spikes are chosen from the [risk register](risk-register.md). The order follows two rules: a vertical slice is testable on
its own (host first, then the bench), and nothing that can heat exists before the protection
for it.

| Phase | Name                    | Goal                                                                                          | Status   |
| ----- | ----------------------- | --------------------------------------------------------------------------------------------- | -------- |
| 0     | Spikes                  | Retire the largest risks with measured experiments                                            | Done     |
| 1     | Foundations and CI      | `core` types, `Status`, assertions, `hal` seams, host build, green CI, walking skeleton (#30) | Done     |
| 2     | Motion XYZ              | Planner, lookahead, pause and resume, homing, e-stop and watchdog                             | Done     |
| 3     | G-code and commands     | Parser for G-code and Klipper-style extended commands, serial console                         | Done     |
| 4     | Web interface           | HTTP and WebSocket: status, jog, command console, with motion running                         | Done     |
| 5     | CAN and toolhead        | `proto`, TWAI to EBB42 link, toolhead image, its watchdog and e-stop                          | Done     |
| 6     | Extrusion               | Extruder steps over CAN, synchronised with XYZ, pressure advance                              | Done     |
| 7     | Thermal and safety      | Thermal protection and control on both boards, heaters enabled                                | Done     |
| 8     | Storage and jobs        | SD card, upload from the web, job execution                                                   | Done     |
| 9     | Bed mesh                | Mesh probed by hand, stored and compensated in Z                                              | Open     |
| 10    | Integration and release | First print end to end, soak tests, safety issues closed                                      | Proposed |
| 11    | Input shaping           | Per-axis shaper in the step generator, calibration                                            | Deferred |

Notes on the order:

- Heaters stay physically disconnected through phase 6 and the firmware does not configure
  their outputs. Phase 7 is where the first code that can heat is written, protection first
  and the toolhead before the main board (`CLAUDE.md` rule 3).
- The e-stop path and watchdog arrive with the first motion that moves a motor (phases 2 and
  5), not with thermal. Thermal protection arrives with the first heater (phase 7).
- Web (phase 4) runs while motion is running, so WiFi load on step generation is exercised
  from the start. Phase 0 measures it first.
- Phases 2 to 4 are all testable on the host, so they can overlap.
- Bed mesh (phase 9) follows storage, which keeps the mesh, and precedes the first print. It is
  probed by hand; the inductive probe (#150) is not part of it.
- Input shaping is deferred, but phase 0 has to show the step generator can host it (below).

### Phase 0 exit criteria

Phase 0 is DONE when each risk below has a verdict in `00-spikes.md` and, where it decides the
architecture, an ADR.

| Spike                 | Question                                                                                      | Issue      |
| --------------------- | --------------------------------------------------------------------------------------------- | ---------- |
| Build system          | Does one library per layer build for host, esp32s3 and stm32g0? Done, ADR 0001                | #2, #3, #5 |
| Step generation       | Clock, ring size and lookahead at 40,000 steps/s; experiment 3 adds WiFi and HTTP traffic     | #12        |
| CAN on the main board | Why TWAI goes bus-off with no toolhead; transmit at saturation                                | #17        |
| TWAI to EBB42 link    | Frames both ways at 1 Mbit/s; how extruder steps and clock reach the toolhead. Done, ADR 0006 | #19        |
| Motion architecture   | See below                                                                                     | #20        |
| Hotend control cost   | Float cost and loop timing on the Cortex-M0+ without FPU                                      | #21        |
| Resource budget       | RAM, CPU, DMA and interrupts with every main-board subsystem running                          | #22        |
| SD feed under motion  | G-code from the SD card at R with an upload running; read-ahead size                          | #23        |
| Toolhead footprint    | Image, bootloader and update path in 128 KB of flash                                          | #24        |
| Partitions and OTA    | Flash layout, rollback, resume after power loss against rule 2                                | #25        |
| Fail-safe             | Safe state and latencies on both boards, e-stop across the link                               | #26        |
| Moonraker subset      | Mainsail against a minimal compatible API, its cost and the state it needs                    | #27        |
| Decision: state model | Global states, transitions, owners, mapping to Moonraker's                                    | #28        |
| Hardware gaps         | Signals missing from `hardware.md`, verified and documented                                   | #29        |

Phase 0 was closed on 2026-11-22: every row has a verdict in `00-spikes.md`, and the architecture
it decides is in ADRs 0001 to 0012. ADR 0007 (motion) and ADR 0008 (main-board resources) are
proposed and are accepted at the start of phase 2. The work that the spikes left open is in
"Carried forward" of the report and in the issues of the phases that pick it up.

**Motion architecture spike.** Mostly on the host, then the cost on the ESP32-S3. It fixes the
shape of `motion` before phase 2 builds it. Questions, each with pass criteria written in the
issue before measuring:

- **Lookahead.** Planner queue depth and junction handling, and how far ahead of the ring the
  generator may be filled, given the lookahead the step spike measures.
- **Pause and resume.** Where a pause stops (at a block boundary or after a controlled
  deceleration), what state resume restores, and how the ring is drained and refilled without
  an extra or missing step.
- **Input shaping (later).** The generator evaluates position as a function of time per axis,
  so a shaper is a convolution of that function; it extends the lookahead by the shaper
  duration. The spike checks this against the CPU budget at R, and does not implement a shaper.
- **Pressure advance.** The extruder position is a function of the XY velocity profile, so the
  extrusion sink needs the profile and not only the E steps. Where that function runs (main
  board or toolhead) is decided together with how the link delivers extruder steps.
- **Extrusion sink.** The shape of `motion::IExtrusionSink` follows from the link spike.

The motion spike and the link spike depend on each other. Proposed order inside phase 0: #17,
experiment 3, then the link spike, then the motion spike (its host part can start now).

### Phase 1 exit criteria

Phase 1 is DONE when each row below holds and is written in `01-foundations.md`.

| Criterion                                                                                          | Issue         |
| -------------------------------------------------------------------------------------------------- | ------------- |
| `core` provides `Status`, `VERTEX_ASSERT`, `VERTEX_ALWAYS_ASSERT`, `Tick` and `Ticks`, with tests  | #69           |
| `hal` seams exist as `I`-prefixed interfaces with host fakes; nothing above `hal/` includes vendor | #70           |
| `python tools/check_all.py` and `pio test -e native-test` run in CI and pass                       | #71           |
| Warnings are errors in `lib/` and `targets/`; `double`, forbidden headers and late heap fail CI    | #36           |
| `// ISR-SAFE` is tied to its placement attribute; `check_iram` runs in CI and covers data          | #38           |
| One gate owns every flash write and refuses it during motion; bypasses trip a trap                 | #35           |
| Walking skeleton passes on the host with the virtual CAN bus, a fake step sink and the e-stop      | #30           |
| Walking skeleton on the bench, after approval: one long move from the serial console, then `M112`  | #30, #74, #75 |

Phase 1 was closed on 2026-12-14: every row holds, as written in `01-foundations.md`.

### Phase 2 exit criteria

Phase 2 is DONE when each row below holds and is written in `02-motion-xyz.md`. R is 40,000
steps/s per axis.

| Bench criterion                                                                                                 | Issue |
| --------------------------------------------------------------------------------------------------------------- | ----- |
| The fill is chosen, integer or `float`, from cycles measured on the ESP32-S3                                    | #20   |
| Host: on a set of paths, three axes, every step is emitted and no edge is over 1 tick from the ideal            | #72   |
| Fill at R on three axes at most 30% of core 1, and with the planner at most 60%, on the production code         | #20   |
| Pause stops within the committed ring, the cut (under 3 ms) and v / a; the resumed run has the exact step count | #122  |
| Homing in two passes on a simulated switch of each axis: the reported position is within 1 step of the edges    | #32   |
| E-stop during a move of three axes: last STEP edge within 100 us, `DRIVER_ENABLE` high                          | #26   |
| Watchdog timeout chosen; with the planner hung, STEP stops within the ring and ENABLE rises by it plus 50 ms    | #26   |
| The STEP pulse after a reset is explained or gone; `docs/architecture/safety.md` states safe states and latency | #26   |
| ADR 0007 accepted or replaced                                                                                   | #20   |

| Machine criterion                                                                                   | Issue |
| --------------------------------------------------------------------------------------------------- | ----- |
| Direction, steps per mm, travel and currents (by TMC2209 registers) verified and in the blob        | #123  |
| `G28` homes X, Y and Z on their switches; ten homings in a row end without failure                  | #124  |
| The dead stop at the homing speeds leaves no damage                                                 | #124  |
| Speed and acceleration limits found at 24 V: after long moves, homing again finds the same position | #125  |
| A move outside the travel is refused                                                                | #126  |

### Phase 3 exit criteria

Phase 3 is DONE when each row below holds and is written in `03-gcode.md`.

| Criterion                                                                                          | Where | Issue |
| -------------------------------------------------------------------------------------------------- | ----- | ----- |
| Every command of the phase has a test, including its refusals                                      | host  | #172  |
| A real sliced file runs to the end: exact final position and step count, no refused line           | host  | #172  |
| Job limits reach the planner in order with the moves, held at the configured ceiling               | host  | #174  |
| With the queue full and during a wait, no line is lost, and `M112` and `M25` act in the same pass  | host  | #173  |
| Short segments do not starve the step stream                                                       | host  | #130  |
| The same file is sent by `tools/send_gcode.py` and ends; homing afterwards finds the same position | bench | #173  |
| Lines per second reached over USB are measured and compared with what the file asks for            | bench | #173  |

### Phase 4 exit criteria

Phase 4 is DONE when each row below holds and is written in `04-web.md`. Running a file from
the browser is not part of the phase.

| Criterion                                                                                      | Where          | Issue |
| ---------------------------------------------------------------------------------------------- | -------------- | ----- |
| No flash write during motion with the network up                                               | bench          | #117  |
| Every API call of the phase has a test, including its refusals                                 | host           | #182  |
| Wi-Fi joins with credentials kept out of the repository; no login, trusted local network       | bench          | #183  |
| Mainsail, served by the board, connects and shows the state and position                       | bench          | #184  |
| Home, jog and console work from the browser, with the refusals of the serial console           | host and bench | #185  |
| E-stop from the browser stops within a limit written before measuring, also during a page load | bench          | #186  |
| Loss of Wi-Fi or a closed browser neither stops a move nor blocks the board                    | bench          | #187  |
| The margin of 4 ms of ADR 0018 holds with the network up and a job streamed over serial        | bench          | #176  |

Phase 4 was closed on 2026-12-22: every row holds, as written in `04-web.md`.

### Phase 5 exit criteria

Phase 5 is DONE when each row below holds and is written in `05-can-toolhead.md`. A limit is
written in its issue before it is measured. The extruder stream and pressure advance (phase 6),
the heaters (phase 7) and the gate of the toolhead's flash writes (#118), which has nothing to guard
until the toolhead writes, are not part of the phase.

| Criterion                                                                                       | Where          | Issue |
| ----------------------------------------------------------------------------------------------- | -------------- | ----- |
| The main board detects the loss of the toolhead within a limit                                  | host and bench | #208  |
| With the link down or the toolhead stopped, a new move is refused with a message that says why  | host           | #209  |
| An e-stop on either board stops the other during a move, timed on the wiring of the machine     | bench          | #210  |
| With the CAN cable pulled and put back, both boards behave as written and neither blocks        | bench          | #211  |
| The watchdog of the toolhead is chosen from the longest pass measured                           | bench          | #167  |
| Frames lost to a full queue are counted and reported                                            | host and bench | #110  |
| Every order of resets ends with both boards ready                                               | host and bench | #178  |
| The main board updates the toolhead, the configuration untouched; an interrupted update repeats | bench          | #212  |

### Phase 6 exit criteria

Phase 6 is DONE when each row below holds and is written in `06-extrusion.md`. A limit is written
in its issue before it is measured. The heaters are not part of the phase, so every bench row runs
with no filament loaded. The input shaper (phase 11), a step pulse made by the timer in hardware
(#66) and the gate of the toolhead's flash writes (#118) are not part of it either.

| Criterion                                                                                       | Where          | Issue |
| ----------------------------------------------------------------------------------------------- | -------------- | ----- |
| `E` moves the extruder (`M82`, `M83`, `G92 E`, a move of the extruder alone) with no step lost  | host           | #227  |
| The toolhead configures the extruder driver with the values of the main board                   | host and bench | #228  |
| E stays with XYZ within a limit, in the production images, with the segment tick decided        | host and bench | #229  |
| A run of ten minutes at the design rate leaves the queue of the toolhead neither full nor empty | bench          | #65   |
| A pause, an e-stop, a pulled cable and a reset of either board stop the extruder                | host and bench | #231  |
| A job sets the pressure advance, held at a ceiling                                              | host           | #230  |
| The cost of pressure advance on the main board is measured                                      | bench          | #151  |
| The longest pass of the toolhead is measured with the extruder, and its watchdog confirmed      | bench          | #232  |

### Phase 7 exit criteria

Phase 7 is DONE when each row below holds and is written in `07-thermal-safety.md`. A limit is
written in its issue before it is measured. Protection comes before heating and the toolhead before
the main board. No heater is connected until its protection holds on the bench. The SD card and jobs
(phase 8) are not part of it.

| Criterion                                                                                        | Where          | Issue |
| ------------------------------------------------------------------------------------------------ | -------------- | ----- |
| The toolhead cuts the hotend on a bad sensor, over-temperature, no rise and a lost target        | host and bench | #258  |
| A stop, a lost link, a hung loop and a reset leave both heaters off; toolhead watchdog confirmed | host and bench | #259  |
| The hotend fan follows the temperature, and the part cooler starts at its lowest duty            | host and bench | #260  |
| The hotend holds its target within the limit                                                     | host and bench | #261  |
| The gate of the bed heater is off from reset and no PWM survives one                             | bench          | #168  |
| The bed has the protections of the hotend and holds its target within the limit                  | host and bench | #262  |
| `PID_CALIBRATE` tunes the hotend and the bed, and stores only on command                         | host and bench | #263  |
| `M104`, `M105`, `M109`, `M140` and `M190` act, and the web interface shows the temperatures      | host and bench | #264  |
| The toolhead writes no flash, and a check of its sources holds it                                | host           | #118  |

### Phase 8 exit criteria

Phase 8 is DONE when each row below holds and is written in `08-storage-jobs.md`. A limit is written
in its issue before it is measured. An upload is refused while a job runs, so the soak of #170 runs
with no upload. Resuming a job after a power cut (#298) is not part of the phase. The bed mesh
(phase 9) is not part of it either.

| Criterion                                                                                         | Where          | Issue |
| ------------------------------------------------------------------------------------------------- | -------------- | ----- |
| The card mounts at boot, and a board with no card, or one that does not mount, works              | host and bench | #292  |
| Mainsail manages files and folders of the card; a change to the card during a job is refused      | host and bench | #293  |
| A file started from Mainsail or the serial console ends with the exact step count, browser closed | host and bench | #294  |
| A job is paused, resumed and cancelled; a cancel stops the motion and clears the heaters          | host and bench | #295  |
| Mainsail shows the file, state, progress and time of a job                                        | host and bench | #296  |
| Mainsail shows the thumbnail and the estimated time the slicer wrote                              | host and bench | #300  |
| A removed card or a failed read ends the job, stops the motion and clears the heaters             | host and bench | #297  |
| The budgets of `resources.md` hold over 30 minutes of a job from the card with the network up     | bench          | #170  |

### Phase 9 exit criteria

Phase 9 is DONE when each row below holds and is written in `09-bed-mesh.md`. A limit is written in
its issue before it is measured. The smallest step of Z (#330) is measured first. The mesh is 4x4
points by default and up to 7x7, interpolated bicubically, with fade. The inductive probe (#150),
more than one stored mesh, compensation by temperature and print quality (phase 10) are not part of
the phase.

| Criterion                                                                                     | Where          | Issue |
| --------------------------------------------------------------------------------------------- | -------------- | ----- |
| Small Z moves add up with no loss that can be seen, and set the smallest adjustment offered   | bench          | #330  |
| On a known mesh, Z follows the bicubic surface within 1 step, and X, Y and E are unchanged    | host           | #290  |
| The correction shrinks with height and is zero from the fade height up                        | host           | #331  |
| A corrected Z under zero is not refused as out of travel, and the travel limit still holds    | host           | #332  |
| `BED_MESH_CALIBRATE`, `TESTZ`, `ACCEPT` and `ABORT` work from Mainsail and the serial console | host and bench | #333  |
| The mesh is still there after a restart, and Mainsail shows it                                | host and bench | #334  |
| The Z offset is adjusted from Mainsail, during a job too, and is kept when saved              | host and bench | #335  |
| The Z steps at the probed points match the stored offsets                                     | bench          | #290  |
| The budgets of `resources.md` hold with the correction on                                     | bench          | #336  |

## Report skeleton

```none
# Phase N: <name>
Status: IN PROGRESS | DONE | BLOCKED        Verdict: (spike phases only)

## Scope
## Built
## Measurements (value, conditions, source; never inherited from another phase)
## Bugs found
## Architecture changes (deltas applied to docs/architecture/)
## Carried forward (issue numbers)
```

Bullets, not essays. A report records numbers and what they decided; the reasoning that
outlives the phase belongs in `docs/adr/`.
