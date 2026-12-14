# Motion Planner and Generator Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or
> superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`)
> syntax for tracking.

**Goal:** Replace the single-axis `motion::AxisMove` with a three-axis planner and step generator
with lookahead (issue 72).

**Architecture:** The state task submits moves through a single-producer ring. A motion context (a
task on core 1 on the board, a call of the test on the host) owns the planner, sets up each part in
`float` and publishes it, with its DIR changes, through two single-producer rings. The step
interrupt consumes them with integers alone (ADR 0002). The logic is that of
`spikes/motion-architecture`, ported and split at the point where `Generator::prepare` splits it.

**Tech Stack:** C++17, PlatformIO, ESP-IDF 6.0.1 (LCD_CAM and GDMA), Unity host tests.

**Spec:** `docs/phases/02-motion-xyz.md`, `docs/phases/README.md` (phase 2 exit criteria),
`docs/adr/0007-motion-architecture.md`, `docs/adr/0002-step-generation.md`.

## Global Constraints

- One byte per 0.5 us tick; STEP of X, Y, Z on bits 0 to 2, DIR on bits 3 to 5; STEP pulse 4 ticks;
  DIR setup and hold 4 ticks each.
- R = 40,000 steps/s per axis. Ring: 64 buffers of 1,024 bytes (`hal::STEP_BUFFER_COUNT`,
  `STEP_BUFFER_BYTES`), 65,536 ticks.
- Planner queue 256 blocks, junction deviation 0.05 mm, a block at most 5 mm, passes every 16 adds.
- Prepared parts: a ring of 64. A starved ring during a move is an e-stop
  (`core::EstopReason::StepStream`).
- Interrupt code: integers only, no 64-bit division, `VERTEX_RAM_CODE`, `// ISR-SAFE`, data in
  internal RAM. No `double`, no heap after initialisation, no exceptions.
- A position on a path: no edge over 1 tick from the ideal; every commanded step is emitted.
- A speed or acceleration above an axis limit is limited to it, not refused
  (`configuration.md`).
- Before each commit: `C:\Python313\python.exe tools/check_all.py` and `pio test -e native-test`,
  both from PowerShell. Conventional Commits, no co-author, `Fixes` only after verification.
- Flashing the boards needs approval each time.

Not in this plan: pause and resume (issue 122), homing (issue 124), travel of an unhomed axis
(issue 126), the watchdog timeout (issue 26). Each has its own plan.

## Review Focus

- A `G1` that arrives while the move before it is decelerating or draining: it must run whole, from
  the position the first one ends at (task 4).
- A move shorter than one step, repeated many times: `ok`, no stream left running, and no drift of
  the position (task 2).
- More lines than the queue takes: `!! rejected`, and the same line accepted later, with no step
  lost (task 4).
- An e-stop in the pass that accepted a move and before the stream started: the stream never starts
  (task 4).
- A diagonal whose path speed is under each axis limit while F is over one of them: limited along
  the path, the shape kept (task 2).

## File Structure

| File                                                | Holds                                         |
| --------------------------------------------------- | --------------------------------------------- |
| `lib/motion/include/vertex/motion/StepLanes.hpp`    | Lanes and tick constants                      |
| `lib/motion/{include,src}/.../PartTiming.{hpp,cpp}` | Part setup (`float`) and step times (integer) |
| `lib/motion/{include,src}/.../Planner.{hpp,cpp}`    | Queue, junctions, passes                      |
| `lib/motion/{include,src}/.../Motion.{hpp,cpp}`     | The three contexts: submit, service, fill     |
| `lib/core/include/vertex/core/SpscRing.hpp`         | Gains `peek` and `drop` for the consumer      |
| `lib/app/{include,src}/.../MainBoard.{hpp,cpp}`     | Uses `Motion`                                 |
| `targets/esp32s3/platform/MotionTask.{hpp,cpp}`     | The task of core 1                            |
| `lib/motion/.../AxisMove.*`, `test/test_axis_move/` | Deleted in task 4                             |

---

### Task 1: Part timing

**Files:**

- Create: `lib/motion/include/vertex/motion/StepLanes.hpp`, `PartTiming.hpp`,
  `lib/motion/src/PartTiming.cpp`
- Port from: `spikes/motion-architecture/src/part_timing.{h,cpp}`, the integer path only
- Test: `test/test_part_timing/test_main.cpp`

**Interfaces:**

- Produces, in `vertex::motion`: `stepLane(axis)`, `dirLane(axis)` (move them here from
  `AxisMove.hpp`, which includes this header); `PULSE_TICKS = 4`, `DIR_SETUP_TICKS = 4`,
  `DIR_HOLD_TICKS = 4`, `LEAD_TICKS = 8`, `TICK_HZ = 2'000'000`;
  `struct Block { int32_t steps[3], k_first[3], k_last[3]; float u_begin, u_end, length_mm, unit[3], nominal_v, accel, max_entry_v2, entry_v2; }`;
  `struct PlannedBlock { Block block; float v_in; float v_out; }`;
  `struct PartTiming` with integer fields only, among them `uint64_t start_tick, end_tick, total_q`
  and `int32_t k_first[3], k_last[3]`;
  `void setupPart(PartTiming&, const PlannedBlock&, uint64_t start_tick, int64_t frac_q)`;
  `uint64_t stepTick(const PartTiming&, uint8_t axis, int32_t k)` (ISR-SAFE);
  `void advanceCursor(uint64_t& tick, int64_t& frac_q, uint64_t total_q)`.
- `end_tick` is not set by `setupPart`; the caller sets it from `advanceCursor`.

- [ ] **Step 1: Write the failing tests**

`test_cruise_part_steps_are_evenly_spaced`: one axis, 400 steps, 5 mm, `v_in = v_out = 100`,
`nominal_v = 100`: 400 step times, each interval 250 ticks, each within 1 tick of `k * 250`.

`test_trapezoid_matches_the_closed_form`: three axes (400, 200, 100 steps), 5 mm, 0 to 0 mm/s,
`nominal_v = 100`, `accel = 1000`: for every axis and k, `stepTick` is within 1 tick of the ideal
computed in the test from the trapezoid in `float` on segment-relative time; times strictly
increase.

`test_triangle_part`: a length too short to reach the nominal speed: same assertions.

`test_part_that_starts_mid_tick`: `frac_q = 1 << 31`: every time is within 1 tick of the ideal
plus one half.

- [ ] **Step 2: Run** `pio test -e native-test -f test_part_timing`. Expected: FAIL, headers
  missing.
- [ ] **Step 3: Port the code.** Drop `FillMode`, `OpCounts`, every `float` member of
  `PartTiming` and `profileAt`; `makeProfile` becomes a local of the `.cpp`. `stepTick` and its
  integer square root are `VERTEX_RAM_CODE`.
- [ ] **Step 4: Run the tests.** Expected: PASS.
- [ ] **Step 5: Commit** `feat(motion): port the part setup and the integer step times (#72)`.

### Task 2: Planner

**Files:**

- Create: `lib/motion/include/vertex/motion/Planner.hpp`, `lib/motion/src/Planner.cpp`
- Port from: `spikes/motion-architecture/src/planner.{h,cpp}`
- Test: `test/test_planner/test_main.cpp`

**Interfaces:**

- Consumes: `Block`, `PlannedBlock` of task 1; `core::MachineConfig`.
- Produces: `class Planner` with `static constexpr uint32_t CAPACITY = 256`;
  `void init(const core::MachineConfig&)`;
  `core::Status addMove(const float target_mm[3], float feed_mm_s)` (`Ok` with nothing queued for a
  move under one step; `Rejected`, nothing queued, when the whole split move does not fit);
  `bool pop(PlannedBlock& out)`; `uint32_t size() const`.
- The position is kept in steps, from the absolute target, so that short moves do not drift.
- Limits: speed and acceleration along the path are the smallest of `limit_a / |unit_a|` over the
  moving axes, with `max_speed_mm_s`, `max_accel_mm_s2` and `R / steps_per_mm` as limits.
- The passes run on every 16th add, and on every add while fewer than 32 blocks are queued.
- No extruder, no `pushFront`, no held reserve: the pause plan adds what it needs.

- [ ] **Step 1: Write the failing tests**

`test_collinear_blocks_keep_the_speed`: two 5 mm moves on X at 100 mm/s: the first block pops with
`v_in = 0`, `v_out = 100` (tolerance 0.1).

`test_reversal_stops`: X +5 then X -5: the first pops with `v_out = 0`.

`test_corner_speed_follows_the_junction_deviation`: X then Y, 0.05 mm, 1,000 mm/s^2:
`v_out = sqrt(a * d * s / (1 - s))` with `s = sin(45 deg)`, about 10.99 mm/s (tolerance 0.1).

`test_long_move_is_split_at_5_mm`: 23 mm gives 5 blocks whose `k_last - k_first` add to the whole.

`test_limits_apply_along_the_path`: X limited to 100 mm/s, Y to 300: a 45 degree move at F 300 mm/s
has `nominal_v` 141.4 (tolerance 0.1) and equal step counts.

`test_move_under_one_step_queues_nothing_and_does_not_drift`: 1,000 moves of +0.004 mm at
80 steps/mm end with 320 steps in total.

`test_incremental_passes_match_full_passes`: 2,000 random moves, popping when full: entry speeds
equal to those of a full backward pass written in the test.

`test_full_queue_rejects_the_whole_move`: after the queue is filled, `addMove` returns `Rejected`
and `size()` is unchanged; after a `pop`, a move that fits is accepted.

- [ ] **Step 2: Run** `pio test -e native-test -f test_planner`. Expected: FAIL.
- [ ] **Step 3: Port the code.**
- [ ] **Step 4: Run the tests.** Expected: PASS.
- [ ] **Step 5: Commit** `feat(motion): add the planner with junction deviation (#72)`.

### Task 3: The generator split in three contexts

**Files:**

- Create: `lib/motion/include/vertex/motion/Motion.hpp`, `lib/motion/src/Motion.cpp`
- Modify: `lib/core/include/vertex/core/SpscRing.hpp`
- Port from: `spikes/motion-architecture/src/generator.{h,cpp}` (`loadOne` and `scheduleDir` go to
  `service`, the body of `fill` stays in the interrupt)
- Test: `test/test_motion/test_main.cpp`, `test/test_isr_queues/test_main.cpp`

**Interfaces:**

- `SpscRing` gains, for the consumer and `always_inline` as `pop` becomes:
  `T* peek(uint32_t i)` (nullptr past the last item) and `void drop()`.
- Produces `class Motion`:
  - `void init(const core::MachineConfig&)`: stream stopped.
  - State task: `core::Status submit(const float target_mm[3], float feed_mm_s)` (`Rejected` when
    the request ring of 32 is full); `void restart()` (queued after the moves submitted before it:
    the stream was stopped and starts again at tick 0, the position is kept);
    `bool ready() const` (a prepared part is waiting); `bool idle() const`; `bool starved() const`.
  - Motion context: `void service()`.
  - Interrupt: `void fill(uint8_t* buffer)`, `hal::StepFiller filler()`.

Rules the signatures do not give:

- After `init` or `restart` the first part starts at tick `65536 + LEAD_TICKS`: `start()` fills the
  whole ring at once, so those fills are empty.
- `service` prepares while fewer than 64 parts are queued and the last one starts before the tick
  of the next fill plus 65,536. When a part is added with nothing queued and its start is behind
  the next fill, it starts at that tick plus `LEAD_TICKS`.
- The tick of the next fill is published by `fill` as a `uint32_t` count of buffers.
- The DIR events of a part are pushed before the part.
- A move that the planner rejects stays at the head of the request ring.
- `starved` is set by `fill` when the last part retired leaves at a speed above zero and no part
  follows it in that buffer.
- `idle` is true with no request, an empty planner, no prepared part and
  `hal::STEP_DRAIN_FILLS` fills since the last pulse. `service` marks the planner as not empty
  before it drops a request.

- [ ] **Step 1: Write the failing tests** (a helper runs `service` then `fill` and collects the
  bytes)

`test_three_axis_move_emits_every_step`: rising edges per lane equal the commanded steps; each pulse
is 4 ticks, one that crosses a buffer included.

`test_edges_follow_the_ideal_over_a_path`: a square and a 100-segment circle: no edge over 1 tick
from the ideal of task 1.

`test_dir_changes_4_ticks_before_and_after`: a reversal: DIR changes at least 4 ticks after the
last step one way and before the first the other way.

`test_first_64_buffers_are_empty`.

`test_starved_when_service_stops_mid_move`: stop calling `service` during a long move: `starved()`
becomes true; a move that ends normally never sets it.

`test_idle_after_drain_only`: false until `STEP_DRAIN_FILLS` fills after the last pulse.

`test_no_allocation_in_service_or_fill`: with `heap_trap` armed.

In `test_isr_queues`: `test_spsc_peek_and_drop`.

- [ ] **Step 2: Run** `pio test -e native-test -f test_motion`. Expected: FAIL.
- [ ] **Step 3: Port the code.** Keep the model's handling of late and too-close steps; drop pause,
  injection, hooks and counters that no test reads.
- [ ] **Step 4: Run the tests.** Expected: PASS.
- [ ] **Step 5: Commit** `feat(motion): generate the step stream from prepared parts (#72)`.

### Task 4: The main board uses it

**Files:**

- Modify: `lib/app/include/vertex/app/MainBoard.hpp`, `lib/app/src/MainBoard.cpp`,
  `targets/host/platform/Fakes.hpp` (only if the fake step output needs it),
  `test/test_skeleton/test_main.cpp`
- Delete: `lib/motion/include/vertex/motion/AxisMove.hpp`, `lib/motion/src/AxisMove.cpp`,
  `test/test_axis_move/`

**Interfaces:**

- Consumes: `Motion` of task 3.
- `MainBoardPorts` gains `motion::Motion& motion`, owned by the composition root, which also calls
  `service`. `init` calls `motion.init(config_)`.

Behaviour:

- A `G0`/`G1` names one to three axes, each with its travel checked, and needs F. F is limited, not
  refused; F of zero or less is `!! speed`.
- From `IDLE`: claim the interlock, submit, `ACTIVE`. While `ACTIVE` and `MOVING`: submit.
- `poll` starts the stream and enables the drivers once `motion.ready()`, the latch is clear and
  the stream is not started.
- Done: `motion.idle()`: abort, `motion.restart()`, `IDLE`. A stopped output before that, or
  `motion.starved()`, is an e-stop with `StepStream`.
- `position(axis)` is the target of the last accepted move.

- [ ] **Step 1: Write the failing tests** in `test_skeleton`: `test_move_of_three_axes`,
  `test_second_line_while_moving_runs_after_the_first`,
  `test_line_while_draining_is_not_lost`, `test_full_queue_answers_rejected_then_accepts`,
  `test_estop_before_the_stream_starts_keeps_it_stopped`, `test_feed_over_the_limit_is_limited`,
  `test_starved_motion_is_an_estop`. Each counts the step edges of the fake. The existing one-axis
  and e-stop tests stay, with `service` called by the harness each tick.
- [ ] **Step 2: Run** `pio test -e native-test -f test_skeleton`. Expected: FAIL.
- [ ] **Step 3: Implement** and delete `AxisMove`.
- [ ] **Step 4: Run** `pio test -e native-test` and `pio run -e native`. Expected: PASS.
- [ ] **Step 5: Commit** `feat(app): move three axes through the planner (#72)`.

### Task 5: The motion task of the board

**Files:**

- Create: `targets/esp32s3/platform/MotionTask.hpp`, `MotionTask.cpp`
- Modify: `targets/esp32s3/main.cpp`, `platform/StepOutput.{hpp,cpp}`, `platform/Bench.{hpp,cpp}`,
  `tools/iram_symbols.txt`, `docs/architecture/resources.md`

**Interfaces:**

- Consumes: `Motion::service()`.
- Produces: `core::Status startMotionTask(motion::Motion&, StepOutput&)`: a static task pinned to
  core 1, priority `configMAX_PRIORITIES - 2`, stack 4,096, that waits on a notification for at
  most one tick and calls `service`.
- `StepOutput::setFillListener(TaskHandle_t)`: `onBufferSent` notifies it with
  `vTaskNotifyGiveFromISR` and returns true when a switch is due.
- Under `VERTEX_BENCH`, `FillStats` gains `uint32_t longest_us`, the longest fill, and the console
  command `!fill` prints the statistics and resets them. The statistics include the time spent in `service`
  since the reset, for the 60% of core 1 of the criterion.

- [ ] **Step 1:** List in `tools/iram_symbols.txt`, in place of the two `AxisMove` lines,
  `vertex::motion::Motion::fill`, `vertex::motion::Motion::fillThunk`, `vertex::motion::stepTick`
  and the integer square root.
- [ ] **Step 2:** Implement the task and wire it in `main.cpp` (the `Motion` is static).
- [ ] **Step 3: Run** `pio run -e esp32s3 -e esp32s3-bench`, then `tools/check_iram.py`,
  `check_no_double.py` and `check_no_heap.py` on each image. Expected: PASS.
- [ ] **Step 4:** State in `resources.md` the motion task, its core and priority, and the RAM of
  the prepared parts and the planner from the linker map.
- [ ] **Step 5: Commit** `feat(esp32s3): prepare the motion parts in a task on core 1 (#72)`.

### Task 6: On the bench

Needs approval to flash, the analyser on STEP and DIR of X, Y and Z, and one motor on X.

**Files:** Modify: `docs/phases/02-motion-xyz.md`, `docs/adr/0007-motion-architecture.md`

- [ ] **Step 1:** Flash the `-bench` images. A square and a diagonal of three axes by the console:
  the edge count of each lane equals the command.
- [ ] **Step 2:** `!fill` after long moves at the highest rate the configuration allows on one
  and on three axes. Record the longest fill against 512 us: at most 30% is 153 us. Record the share of core 1 of fill
  and `service` together: at most 60%.
- [ ] **Step 3:** `M112` during a three-axis move: last STEP edge within 100 us, `DRIVER_ENABLE`
  high.
- [ ] **Step 4:** Write the numbers in the phase report and in the issues 20 and 72. If the fill is
  over 30%, stop and bring the numbers: it is not decided here.
- [ ] **Step 5:** If every criterion holds, set ADR 0007 to `Accepted`, with the split of this plan
  in its Decision. Flash the production images back.
- [ ] **Step 6: Commit** `docs(phases): record the three-axis generator on the bench (#72)`.
