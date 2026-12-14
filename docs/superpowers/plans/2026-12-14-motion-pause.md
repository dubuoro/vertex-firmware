# Pause and Resume of a Move Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `M25` brakes a move along its path and holds the rest; `M24` finishes it with the exact step count.

**Architecture:** The motion task picks a cut a few buffers ahead of the one being written. The planner keeps the blocks it has popped, so that the block in course can be trimmed at the cut and planned again as a brake. Parts carry an epoch: the interrupt emits the old ones up to the cut only and then takes the brake parts.

**Tech Stack:** C++17, PlatformIO, Unity host tests (`native-test`).

**Spec:** `docs/superpowers/specs/2026-12-14-motion-pause-design.md`

## Global Constraints

- The step interrupt works with integers only and reaches nothing in flash (`check_iram.py` passes on both ESP32-S3 images).
- No `double`, no heap after initialisation, no exceptions.
- The longest fill on three axes stays within 30% of a 512 us buffer.
- The brake uses the acceleration of each block; there is no `pause_decel` and `CONFIG_VERSION` does not change.
- Repository text in English and impersonal; commits in Conventional Commits form with no co-author.
- Before each commit: `C:\Python313\python.exe tools/check_all.py` and `pio test -e native-test`, from PowerShell.
- Flashing and moving the bench need approval.

## Review Focus

- A pause in the first buffers, before or just as the output starts: the move is held whole and resumes.
- A pause during the last block, where the planned brake is already under way: it ends as planned and the board goes to `IDLE`.
- A pause beside a reversal, where a DIR change sits near the cut: no STEP edge with the wrong direction.
- A cut that falls on a tick where a step was pushed later by the minimum low time: counted once.
- `M112` while braking or paused: stops as in any state, and nothing held comes out after a restart.

---

### Task 1: Planner keeps popped blocks, brakes and resumes

**Files:** `lib/motion/include/vertex/motion/Planner.hpp`, `lib/motion/src/Planner.cpp`, `test/test_planner/test_main.cpp`, `lib/motion/src/Motion.cpp` (release after pop, to keep the tests of task 3 green).

**Interfaces, produces:**

```cpp
bool pop(PlannedBlock& out);              // the block stays in the queue, as popped
void release(uint32_t n);                 // frees the n oldest popped blocks
uint32_t poppedCount() const;
const Block& popped(uint32_t i) const;    // 0 is the oldest
// The queue goes back to popped block `from` (poppedCount() for the next one to pop). With `u` above
// the u_begin of that block, it starts there and at the step counts `k`. pop() then brakes from `v`.
void brake(uint32_t from, float u, const int32_t k[core::AXIS_COUNT], float v);
bool stopped() const;                     // braking, and the brake has reached speed zero
void resume();                            // leaves the brake; plans the queue again from zero
```

`size()` and `empty()` count the blocks not popped. `addMove` rejects by the slots in use, popped ones included.

- [ ] **Step 1: Failing tests** in `test_planner`, on moves of 80 steps/mm, 2000 mm/s^2:
  - `test_popped_blocks_hold_their_slots_until_released`: fill to `Rejected`, pop 4, still `Rejected`; `release(4)`, accepted.
  - `test_brake_stops_within_the_acceleration`: move of 100 mm at 100 mm/s, pop 3 (15 mm), release 0, `brake(3, u_begin, k_first, 100.0F)`; every popped `v_out^2 >= v_in^2 - 2 a L - 1e-3`, `v_in` of each equals `v_out` of the one before, the last `v_out == 0`, `stopped()` true, `pop` false, and the braked lengths sum to 2.5 mm within 0.01.
  - `test_brake_splits_the_block_at_whole_steps`: after the same brake, the `k_last` of the last part equals the `k_first` of the next block popped after `resume()`, on every axis.
  - `test_resume_starts_from_rest_and_covers_the_move`: after `resume()`, the first `v_in == 0` and the step ranges of all popped parts, before and after, join without a gap or an overlap to the commanded count.
  - `test_brake_from_a_trimmed_block`: `brake(from, u, k, v)` with `u` inside the block: the next part has `u_begin == u` and `k_first == k`.
  - `test_a_path_shorter_than_the_brake_ends_as_planned`: 3 mm left at 100 mm/s with `v` as planned: all popped, last `v_out == 0`.
- [ ] **Step 2:** `pio test -e native-test -f test_planner`; fails to compile.
- [ ] **Step 3: Implement.** One ring with `head_` (oldest popped), `popped_` and `count_` (not popped). `recalculate` works on the blocks not popped only. A brake part is a copy with `nominal_v = v_in`, `v_out = sqrt(max(0, v_in^2 - 2 a L))`; where it reaches zero, `u_stop = u_begin + (v_in^2 / 2a) / length_mm`, `k_last = floor(n u_stop)` clamped to the range of the block, and the slot keeps the rest. `resume` releases all popped, sets the front lock to zero and runs a full pass.
- [ ] **Step 4:** Tests pass, the existing ones too.
- [ ] **Step 5:** Commit `feat(motion): let the planner brake from a popped block and resume (#122)`.

### Task 2: The point of a part at a tick

**Files:** `lib/motion/include/vertex/motion/PartTiming.hpp`, `lib/motion/src/PartTiming.cpp`, `test/test_part_timing/test_main.cpp`.

**Interfaces, produces** (task context, float allowed):

```cpp
struct CutPoint
{
    int32_t k[core::AXIS_COUNT]; // steps of the block whose tick is before the cut
    float u;                     // fraction of the whole move reached
    float v;                     // speed there, mm/s
};
CutPoint cutPart(const PartTiming& part, const PlannedBlock& planned, uint64_t cut_tick);
```

- [ ] **Step 1: Failing test** `test_cut_of_a_part`: a trapezoid of 5 mm, 0 to 80 to 0 mm/s; for cut ticks before the start, on every 97th tick of the part and after its end: `k[a]` equals the count of `stepTick(part, a, k) < cut_tick` by brute force; `u` within `1/n` of `k/n`; `v` within 1% of the closed form; before the start `k = k_first`, `v = v_in`.
- [ ] **Step 2:** Fails to compile.
- [ ] **Step 3: Implement.** `k` by binary search with `stepTick`. `u` and `v` from the trapezoid in float at `cut_tick - start_tick`.
- [ ] **Step 4:** Passes.
- [ ] **Step 5:** Commit `feat(motion): give the steps, position and speed of a part at a tick (#122)`.

### Task 3: Cut, hold and resume in `Motion`

**Files:** `lib/motion/include/vertex/motion/Motion.hpp`, `lib/motion/src/Motion.cpp`, `test/test_motion/test_main.cpp`.

**Interfaces:** consumes tasks 1 and 2. Produces:

```cpp
enum class PauseState : uint8_t { None, Braking, Held };
void pause();                          // state context; nothing when braking or held
[[nodiscard]] core::Status resume();   // state context; Ok from Held, Rejected otherwise
PauseState pauseState() const;
uint32_t lastPauseTicks() const;       // request to the last step of the brake, 0 before one
static constexpr uint32_t CUT_FILLS = 4;   // buffers between the one being written and the cut
static constexpr uint32_t BRAKE_ROOM = 8;  // slots of the part queue kept for the brake
```

- Requests travel in atomics, not in the request ring, which a full planner can hold back.
- `Prepared` and `DirEvent` carry `epoch`. The cut publishes `cut_fill_`, then `cut_epoch_` with release, after the first brake parts are in the queue.
- Interrupt rules for an item of an older epoch: a step is emitted while its ideal tick is before the cut; the part is dropped once the buffer reaches the cut and no such step is left; a DIR event at or after the cut is dropped unapplied.
- For each issued part the task keeps `start_tick`, `frac_q`, `v_in`, `v_out` and the DIR tick and level of each axis; `setupPart` gives the same integers again at the cut. `release` follows the parts the interrupt has dropped. After the cut, `plan_dir_` is the level of the last DIR event before it.
- With no issued part ending after the cut, the brake starts at the next block to pop, at the `v_out` of the last one.
- `idle()` is false unless `pauseState()` is `None`. A brake that leaves nothing held returns to `None`.

- [ ] **Step 1: Failing tests** in `test_motion`, with the `Stream` harness:
  - `test_pause_holds_and_resume_keeps_the_count`: 100 mm at 100 mm/s; pause after N fills, for N in {0, 1, 70, 200, 900, 1900}; run to `Held`; no edge in 200 further fills; resume; run to idle: edges 8000, position exact, no pulse other than 4 ticks, `starved()` false.
  - `test_pause_brakes_within_the_ring_and_the_acceleration`: request at fill N: last edge before `Held` is under `(N + CUT_FILLS + 2) * 1024 + v / a` ticks; over windows of 20 edges the acceleration implied is at most 1.05 a.
  - `test_pause_at_random_points_of_a_path`: the path of `test_edges_follow_the_ideal_over_a_path`, a reversal included, 200 pseudo-random fills with a fixed seed: counts of each axis as commanded, no DIR change under setup or hold, direction right at every edge (net position returns to zero).
  - `test_pause_near_the_end_finishes`: pause during the last 2 mm: `None`, idle, full count.
  - `test_moves_queued_while_paused_follow`: submit while `Held`, resume: both done in order.
  - `test_restart_drops_a_held_move`: `restart()` while `Held`: `None`, and a new move gives only its own edges.
  - `test_no_allocation_in_service_or_fill` covers a pause and resume too.
- [ ] **Step 2:** Fails to compile.
- [ ] **Step 3: Implement** as above. Normal preparation stops at `PARTS - BRAKE_ROOM`. `resetStream` clears the pause.
- [ ] **Step 4:** All tests pass. Build `esp32s3` and `esp32s3-bench`; run `check_iram.py` on both.
- [ ] **Step 5:** Commit `feat(motion): pause a move and resume it with the exact step count (#122)`.

### Task 4: `M25` and `M24`

**Files:** `lib/gcode/include/vertex/gcode/Parser.hpp`, `lib/gcode/src/Parser.cpp`, `lib/app/include/vertex/app/MainBoard.hpp`, `lib/app/src/MainBoard.cpp`, `test/test_gcode/test_main.cpp`, `test/test_skeleton/test_main.cpp`.

**Interfaces:** `CommandType::Pause` (`M25`), `CommandType::Resume` (`M24`); a word on either line is refused as on `M112`.

- [ ] **Step 1: Failing tests.** `test_m25_and_m24_parse` (both cases, comments, `M25 X1` refused). In `test_skeleton`: `M25` and `M24` in `IDLE` answer rejected; during a move `M25` answers `ok`, the board stays `ACTIVE` with the drivers on past the drain, `M24` answers `ok`, the board reaches `IDLE` with the full count; `G1` while paused answers `ok` and runs after; `M112` while paused gives `ESTOP` with the drivers off.
- [ ] **Step 2:** Fails.
- [ ] **Step 3: Implement.** `M25`: rejected unless `moving()`; else `motion.pause()`. `M24`: `motion.resume()`.
- [ ] **Step 4:** Passes.
- [ ] **Step 5:** Commit `feat(app): pause and resume a move from the console (#122)`.

### Task 5: Bench readout

**Files:** `lib/proto/include/vertex/proto/Bench.hpp`, `targets/esp32s3/platform/Bench.{hpp,cpp}`, `targets/esp32s3/main.cpp`, `test/test_proto/test_main.cpp`.

**Interfaces:** `!pause` → `BenchCommand::Pause`; `BenchPorts` gains `const motion::Motion&`; the line is `pause %u us` from `lastPauseTicks()`.

- [ ] **Step 1:** Failing assertion for `!pause` in the `parseBenchLine` test of `test_proto`.
- [ ] **Step 2:** Fails.
- [ ] **Step 3:** Implement.
- [ ] **Step 4:** Passes; the four board environments build.
- [ ] **Step 5:** Commit `feat(esp32s3): print the time a pause took on the bench (#122)`.

### Task 6: Documents and bench

**Files:** `docs/adr/0016-pause-brake.md`, `docs/adr/README.md`, `docs/architecture/state.md`, `docs/phases/02-motion-xyz.md`.

- [ ] **Step 1:** ADR 0016 (brake at the acceleration of the blocks, the cut ahead of the writing), superseding the `pause_decel` of 0007; the status of 0007 says so. `state.md`: a paused move stays `ACTIVE` and `MOVING`. Commit `docs(adr): decide how a pause brakes (#122)`.
- [ ] **Step 2: Ask for approval**, then flash both boards with the `-bench` images. Square and a long move, each paused and resumed: edge counts from the analyser as commanded; `!pause` within the ring (32.8 ms), the cut (2 ms) and `v / a`; `!fill` on the three-axis moves at R with a pause within 153 us; `M112` while paused.
- [ ] **Step 3:** Numbers in the phase 2 report and on #122 and #20; production images back. Commit `docs(phases): record the pause on the bench (#122)`.
