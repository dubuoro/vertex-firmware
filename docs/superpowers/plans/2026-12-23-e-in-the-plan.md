# E in the Plan Implementation Plan (#227)

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The `E` word of a line reaches the plan and leaves `motion` as exact step times, on the host.

**Architecture:** A block carries E as a fourth lane beside the three axes, so pause and brake apply to it with the arithmetic of an axis. The step interrupt does not compute E steps: the motion context computes their times from each prepared part and pushes them to `motion::IExtrusionSink`, no further than a pause can cut.

**Tech Stack:** C++17, PlatformIO, Unity host tests, Python for the blob tool.

**Spec:** `docs/superpowers/specs/2026-12-23-extrusion-e-design.md`, section "Design of #227".

## Global Constraints

- No `double`, no heap after initialisation, no exceptions; errors return `Status`.
- The motion path never blocks. `IExtrusionSink::push` returns `Status::Rejected` when full.
- `lib/` depends downward only; `motion` knows nothing of CAN or of a segment.
- The E steps of a move are emitted exactly: none lost, none added, over any file.
- No pressure advance, no CAN frame, no driver: #230, #229, #228.
- Comments and documents are in English and impersonal; a marker names a real open issue.
- Commits are Conventional Commits, reference `(#227)`, with no co-author and no mention of Claude.
- Checks: `C:\Python313\python.exe tools/check_all.py` and, from PowerShell, `pio test -e native-test`.

## Review Focus

- A line refused or held for a full queue and performed again in `M82`: its E is extruded once (Task 5).
- A retraction before any homing: accepted, and it moves no axis (Task 5).
- `G92 E0`, `M82`/`M83` and `G91` changes in the middle of a file: the total stays exact (Tasks 2, 5).
- Thousands of moves of a fraction of an E step each: no drift (Task 3).
- An e-stop or a restart with E prepared and not yet pushed: nothing of it is pushed afterwards (Task 4).

---

### Task 1: The three extruder limits in the configuration

**Files:**

- Modify: `lib/core/include/vertex/core/MachineConfig.hpp`, `lib/storage/include/vertex/storage/MachineConfigBlob.hpp`, `lib/app/include/vertex/app/config_validation.hpp`, `tools/make_config_blob.py`, `tools/config_bench.json`, `docs/architecture/configuration.md`
- Test: `test/test_blob/test_main.cpp`, `test/test_config/test_main.cpp`, `test/test_skeleton/test_main.cpp` (its config), `tools/tests/test_make_config_blob.py`

**Interfaces:**

- Produces: `core::MachineConfig::extruder_max_speed_mm_s`, `extruder_max_accel_mm_s2`, `extruder_max_jump_mm_s` (all `float`, mm of filament), in this order after `extruder_hold_current_ma`. `FORMAT_VERSION = 3`, `PAYLOAD_SIZE == 175`, `BLOB_SIZE == 191`. JSON keys under `extruder`: `max_speed_mm_s`, `max_accel_mm_s2`, `max_jump_mm_s`.

- [ ] **Step 1: Create the branch and commit the design and this plan**

```bash
git switch -c feat/e-in-plan
git add docs/superpowers/specs/2026-12-23-extrusion-e-design.md docs/superpowers/plans/2026-12-23-e-in-the-plan.md
git commit -m "docs(extrusion): design of E and plan of the first part (#227)"
```

- [ ] **Step 2: Write the failing tests.** In `test_config`, the valid configuration gets 30, 1000, 5 and:

```cpp
void test_the_extruder_limits_are_checked()
{
    core::MachineConfig c = valid();
    c.extruder_max_speed_mm_s = 0.0F;
    TEST_ASSERT_EQUAL(Status::SpeedRange, app::validate(c));
    c = valid();
    c.extruder_max_accel_mm_s2 = 0.0F;
    TEST_ASSERT_EQUAL(Status::AccelRange, app::validate(c));
    c = valid();
    c.extruder_max_jump_mm_s = c.extruder_max_speed_mm_s + 1.0F;
    TEST_ASSERT_EQUAL(Status::SpeedRange, app::validate(c));
}
```

(match the names the file already uses for the valid configuration). In `test_blob` add the three fields to the filled configuration and update the golden hex; in the Python test use `max_speed_mm_s` 30.0, `max_accel_mm_s2` 1000.0, `max_jump_mm_s` 5.0, the length 191 and the same new hex.

- [ ] **Step 3: Run** `pio test -e native-test -f test_config -f test_blob`. Expected: build fails, no member `extruder_max_speed_mm_s`.
- [ ] **Step 4: Implement.** Validation: speed `positiveUpTo(SPEED_MM_S_MAX)`, acceleration `positiveUpTo(ACCEL_MM_S2_MAX)`, jump `positiveUpTo(extruder_max_speed_mm_s)`. `config_bench.json`: 30.0, 1000.0, 5.0 (chosen, not measured: 30 mm/s is under the design rate of 13,000 steps/s at 418.5 steps/mm). `configuration.md`: name the three values with the toolhead values.
- [ ] **Step 5: Run** the two Unity suites, `test_skeleton` and `tools/check_all.py` (it runs the Python tests). Expected: PASS.
- [ ] **Step 6: Commit** `feat(config): limits of the extruder, blob version 3 (#227)`

### Task 2: The E word, the modes and the delta

**Files:**

- Modify: `lib/gcode/include/vertex/gcode/Parser.hpp`, `lib/gcode/src/Parser.cpp`, `Interpreter.hpp`, `Interpreter.cpp`, `lib/app/src/MainBoard.cpp` (the calls of `apply`)
- Test: `test/test_gcode/test_main.cpp`

**Interfaces:**

- Produces: `Command::value_e` (`float`, the word as read), `Command::e_delta_mm` (`float`, set by `apply` on a `Move`), `CommandType::ExtrudeAbsolute`, `ExtrudeRelative`.
- Produces: `Interpreter::apply` gains a third parameter, `float e_mm`, after the position. It is the E the file reads where the last accepted line ends; the interpreter keeps no E position.

- [ ] **Step 1: Write the failing tests** (`parsed` stands for the helper the file uses to parse a line that must succeed)

```cpp
void test_e_is_read_with_its_value()
{
    const Command c = parsed("G1 X1 E2.5 F600");
    TEST_ASSERT_TRUE(c.has_e);
    TEST_ASSERT_EQUAL_FLOAT(2.5F, c.value_e);
}

void test_the_delta_of_e_follows_m82_m83_and_g91()
{
    Interpreter in;
    const float at[gcode::AXES] = {};
    const auto delta = [&](const char* line, float e_mm) {
        Command c = parsed(line);
        TEST_ASSERT_EQUAL(Status::Ok, in.apply(c, at, e_mm));
        return c.e_delta_mm;
    };
    TEST_ASSERT_EQUAL_FLOAT(2.0F, delta("G1 E12", 10.0F)); // absolute from the start
    (void)delta("M83", 0.0F);
    TEST_ASSERT_EQUAL_FLOAT(12.0F, delta("G1 E12", 10.0F));
    (void)delta("M82", 0.0F);
    (void)delta("G91", 0.0F); // relative coordinates take E with them
    TEST_ASSERT_EQUAL_FLOAT(12.0F, delta("G1 E12", 10.0F));
    (void)delta("G90", 0.0F);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, delta("G1 X1", 10.0F)); // no E word
}
```

Also: `SAVE_GCODE_STATE` then `M83` then `RESTORE_GCODE_STATE` is absolute again. Update the table that expects `M82`/`M83` as `Accepted`, and `test_e_is_read_and_dropped`.

- [ ] **Step 2: Run** `pio test -e native-test -f test_gcode`. Expected: build fails.
- [ ] **Step 3: Implement.** `Modes` gains `bool e_relative`. The delta is `modes.relative || modes.e_relative ? value_e : value_e - e_mm`, and 0 without `has_e`. `MainBoard` passes `0.0F` until Task 5.
- [ ] **Step 4: Run** `test_gcode` and `test_skeleton`. Expected: PASS.
- [ ] **Step 5: Commit** `feat(gcode): read E with M82, M83 and the delta of a move (#227)`

### Task 3: The E lane in the planner and the part

**Files:**

- Modify: `lib/motion/include/vertex/motion/PartTiming.hpp`, `Planner.hpp`, `lib/motion/src/PartTiming.cpp`, `Planner.cpp`, `Motion.cpp` (only the call of `addMove`, with `0.0F`)
- Test: `test/test_planner/test_main.cpp`, `test/test_part_timing/test_main.cpp`, `test/test_motion/test_main.cpp` (its reference planner calls)

**Interfaces:**

- Consumes: the three limits of Task 1.
- Produces: in `PartTiming.hpp`, `constexpr uint8_t E_LANE = core::AXIS_COUNT;` and `constexpr uint8_t LANES = core::AXIS_COUNT + 1;`. The arrays of `Block`, `PartTiming` and `CutPoint::k` have `LANES` entries (`Block::unit` stays `AXIS_COUNT`). `Motion::Prepared` stays `AXIS_COUNT`.
- Produces: `core::Status Planner::addMove(const float target_mm[core::AXIS_COUNT], float e_delta_mm, float feed_mm_s)` and `brake(uint32_t from, float u, const int32_t k[LANES], float v)`.

- [ ] **Step 1: Write the failing tests.** `config()` gets `extruder_steps_per_mm = 400`, speed 30, acceleration 1000, jump 5. The helper becomes `add(x, y, z, e = 0.0F, feed = 100.0F)`; existing calls that pass a feed gain the `e`.

```cpp
void test_e_alone_is_a_move_with_the_limits_of_the_extruder()
{
    planner.init(config());
    TEST_ASSERT_EQUAL(Status::Ok, add(0.0F, 0.0F, 0.0F, -2.0F));
    const PlannedBlock pb = popped();
    TEST_ASSERT_EQUAL_INT32(-800, pb.block.steps[motion::E_LANE]);
    TEST_ASSERT_EQUAL_FLOAT(2.0F, pb.block.length_mm);
    TEST_ASSERT_EQUAL_FLOAT(30.0F, pb.block.nominal_v);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, pb.v_in);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, pb.v_out);
}

void test_the_moves_around_an_e_move_stop()
{
    planner.init(config());
    (void)add(5.0F, 0.0F, 0.0F);
    (void)add(5.0F, 0.0F, 0.0F, -2.0F);
    (void)add(10.0F, 0.0F, 0.0F);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, popped().v_out);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, popped().v_out);
}

void test_e_lowers_the_speed_of_a_mixed_move_by_its_share()
{
    planner.init(config());
    (void)add(5.0F, 0.0F, 0.0F, 2.5F); // half a mm of E for each mm
    const PlannedBlock pb = popped();
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 60.0F, pb.block.nominal_v);
    TEST_ASSERT_FLOAT_WITHIN(0.1F, 1000.0F, pb.block.accel); // X still bounds it
}

void test_a_change_of_flow_holds_the_junction_by_the_jump()
{
    planner.init(config());
    (void)add(5.0F, 0.0F, 0.0F);
    (void)add(10.0F, 0.0F, 0.0F, 1.0F); // the ratio goes from 0 to 0.2: 5 / 0.2 = 25 mm/s
    TEST_ASSERT_FLOAT_WITHIN(0.1F, 25.0F, popped().v_out);
}

void test_fractions_of_an_e_step_do_not_drift()
{
    planner.init(config());
    int32_t steps = 0;
    for (int i = 1; i <= 1000; ++i) {
        TEST_ASSERT_EQUAL(Status::Ok, add(0.1F * static_cast<float>(i), 0.0F, 0.0F, 0.001F));
        PlannedBlock pb;
        while (planner.pop(pb)) {
            steps += pb.block.k_last[motion::E_LANE] - pb.block.k_first[motion::E_LANE];
        }
        planner.release(planner.poppedCount());
    }
    TEST_ASSERT_INT32_WITHIN(1, 400, steps);
}
```

Also: a long mixed move split at 5 mm sums to the exact E count (extend `test_long_move_is_split_at_5_mm`); a rejected move leaves the carried fraction as it was; a brake inside a mixed block splits E so that the two pieces sum to the block; in `test_part_timing`, the last E step of a part is at or before `end_tick`, and `cutPart` returns `k[E_LANE]` equal to the number of E steps with `stepTick < cut`.

- [ ] **Step 2: Run** `pio test -e native-test -f test_planner -f test_part_timing`. Expected: build fails.
- [ ] **Step 3: Implement.** Loops over steps, `k` and the timing go over `LANES`; loops over geometry stay over `AXIS_COUNT`. In `addMove`: the E steps are `lround(e_delta_mm * spm + e_rem_)`, and `e_rem_` is committed only once the capacity check has passed. A move with no axis step has length `|e_delta_mm|`, zero `unit`, the extruder speed and acceleration, no job limit, and leaves `have_last_ = false`, so that it and the next start from rest. A mixed move has the ratio `r = e_delta_mm / path length`, the same for all its chunks; speed and acceleration are held to `extruder limit / |r|`; `max_entry_v2` is held to `(jump / |r - last_r_|)^2`.
- [ ] **Step 4: Run** `test_planner`, `test_part_timing`, `test_motion`. Expected: PASS.
- [ ] **Step 5: Commit** `feat(motion): E follows each block of the plan (#227)`

### Task 4: The sink, the horizon and the pause

**Files:**

- Create: `lib/motion/include/vertex/motion/IExtrusionSink.hpp`
- Modify: `lib/motion/include/vertex/motion/Motion.hpp`, `lib/motion/src/Motion.cpp`, `lib/app/src/MainBoard.cpp` and `Homing.cpp` if it calls `submit` (a delta of `0.0F`)
- Test: `test/test_motion/test_main.cpp`

**Interfaces:**

- Consumes: `E_LANE` and `Planner::addMove` of Task 3.
- Produces:

```cpp
class IExtrusionSink
{
  public:
    // Step times of E in ticks of the stream, rising, all in the direction `dir` (1 or -1).
    // Rejected, and nothing taken, when there is no room. Never blocks.
    [[nodiscard]] virtual core::Status push(const uint64_t* ticks, uint32_t count, int8_t dir) = 0;
    // The run is over: a pause, a restart or nothing left to play.
    virtual void endRun() = 0;

  protected:
    ~IExtrusionSink() = default;
};
```

- Produces: `void Motion::init(const core::MachineConfig&, IExtrusionSink* sink = nullptr)` and `core::Status Motion::submit(const float target_mm[core::AXIS_COUNT], float e_delta_mm, float feed_mm_s)`.

`abort()` of `extrusion §5` comes with its first caller, in #229.

- [ ] **Step 1: Write the failing tests** with a `Recorder : IExtrusionSink` that keeps the ticks, their direction and the count of `endRun`, and can answer `Rejected`. After each `service()`, every test checks that no recorded tick is at or past `(fills + Motion::CUT_FILLS) * hal::STEP_BUFFER_BYTES`, where `fills` counts the calls of `fill`.

| Test                                                     | Assertion                                                                                                |
| -------------------------------------------------------- | -------------------------------------------------------------------------------------------------------- |
| `test_e_of_a_move_reaches_the_sink_with_its_exact_count` | X 20 mm, E 1 mm at 80 steps/mm of E: 80 ticks, rising, one `endRun`                                      |
| `test_e_alone_keeps_the_stream_busy_until_it_is_played`  | no STEP edge; `idle()` false until the fill past the last tick plus `STEP_DRAIN_FILLS`                   |
| `test_a_pause_and_resume_keep_the_e_count`               | pause mid-move: ticks stop before the cut, `endRun`; after resume the total is exact and no tick repeats |
| `test_a_full_sink_loses_no_step`                         | `Rejected` for 20 services: the total is still exact                                                     |
| `test_a_restart_drops_what_was_not_pushed`               | `restart()` mid-move: no tick pushed afterwards, one `endRun`                                            |
| `test_no_sink_still_moves`                               | `init(config)` with E: the XYZ edges are those of the same move without E                                |

- [ ] **Step 2: Run** `pio test -e native-test -f test_motion`. Expected: build fails.
- [ ] **Step 3: Implement** in the motion context only, apart from one condition in `fill`:
  - a fixed ring of `PARTS` entries `{PartTiming timing; int32_t k_next; uint64_t limit;}`, filled by `prepare()` for a part with E steps; `prepare` stops when it is full;
  - after the loop of `service()`, push batches of at most 32 ticks while `stepTick(timing, E_LANE, k_next)` is under both the horizon and `limit`; `k_next` advances only on `Ok`; an entry past its `limit` is dropped;
  - `cut()` sets `limit = at` on the entries it holds, before the brake is prepared;
  - `resetStream()` empties the ring; `endRun()` once per run, when the ring is empty and nothing is planned or requested, at a finished brake and at a restart;
  - in `fill`, a part with E steps that overlaps the buffer counts as a pulse for `quiet_fills_`.
- [ ] **Step 4: Run** `test_motion`, `test_homing`, `test_skeleton`. Expected: PASS.
- [ ] **Step 5: Commit** `feat(motion): E step times to the extrusion sink, within what a pause keeps (#227)`

### Task 5: E from the line to the sink on the host

**Files:**

- Modify: `lib/app/include/vertex/app/MainBoard.hpp`, `lib/app/src/MainBoard.cpp`, `docs/architecture/extrusion.md`
- Create: `docs/adr/0026-e-follows-the-block.md` and its row in `docs/adr/README.md`
- Test: `test/test_skeleton/test_main.cpp`

**Interfaces:**

- Consumes: `apply(command, position_mm, e_mm)` of Task 2, `submit` and the sink of Task 4.
- Produces: `MainBoard::e_mm_` (`float`, the E the file reads). `reportE` and `e_reported_` are removed.

- [ ] **Step 1: Write the failing tests** (the `Rig` gives its `Motion` a recorder)

| Test                                                        | Assertion                                                                                                 |
| ----------------------------------------------------------- | --------------------------------------------------------------------------------------------------------- |
| `test_a_retraction_before_homing_moves_only_e`              | `G1 E-2 F1800` is `ok`, `2 * steps_per_mm` ticks of direction -1, no STEP edge                            |
| `test_a_held_line_extrudes_once`                            | `M82`, fill the queue, one more `G1 X.. E..` held and performed later: the total E equals the last E word |
| `test_a_refused_line_leaves_e_where_it_was`                 | a move out of travel with E, then a good one: only the good delta, measured from the old E                |
| `test_g92_e0_and_the_modes_keep_the_total_exact`            | `M82`, `G1 E1`, `G92 E0`, `G1 E1`, `M83`, `G1 E1`: 3 mm of steps                                          |
| `test_an_e_move_longer_than_a_line_is_refused`              | `G1 E2000` answers the travel refusal and nothing is queued                                               |
| `test_a_sliced_file_runs_to_its_end_and_puts_out_its_steps` | extended: the signed E ticks equal the sum of the E of the file times the steps per mm, within 1          |

Remove the assertion of `// ignored: E`.

- [ ] **Step 2: Run** `pio test -e native-test -f test_skeleton`. Expected: the new tests fail.
- [ ] **Step 3: Implement.** `perform` passes `e_mm_` to `apply`; `startMove` takes a line with an axis **or** a non-zero `e_delta_mm`, counts the length of an E-only line as `|e_delta_mm|` against `MAX_LINE_MM`, and adds the delta to `e_mm_` only after `submit` returns `Ok`. A `Move` with no axis and a zero delta moves nothing. `G92 E` sets `e_mm_`.
- [ ] **Step 4: Write ADR 0026** from the table of approaches of the spec, and correct `extrusion.md` §5 and §6: the status is `Rejected`, the batch and the signature are decided, the horizon is stated, the host recorder is written.
- [ ] **Step 5: Run** `tools/check_all.py`, `pio test -e native-test`, `pio run -e esp32s3 -e esp32s3-bench -e stm32g0`. Expected: all pass.
- [ ] **Step 6: Commit** `feat(app): E moves the extruder in the plan (#227)`
