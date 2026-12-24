# Extruder player Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The toolhead plays the extruder stream, and a stop it makes by itself stops the print (#229, slice 3).

**Architecture:** `toolhead::ExtruderPlayer` holds the queue, the playback (`proto::Replay`) and the deadline, behind a new `hal::IStepTimer`. The state task feeds it frames; the timer interrupt asks it for the next step. A new frame reports a stop to the main board.

**Tech Stack:** C++17, PlatformIO, Unity on the host, STM32 TIM2.

**Spec:** `docs/superpowers/specs/2026-12-24-extruder-player-design.md`

## Global Constraints

- Ticks of 0.5 us. Deadline 40,000 ticks (20 ms). Late step: more than 200 ticks (100 us) in the past. Queue of 32.
- No `double`, no heap, no exceptions; nothing above `hal/` includes a vendor header.
- The extruder driver stays disabled (#228). Nothing is flashed or moved without approval.
- Repository text is impersonal English. Commits: Conventional Commits, `(#229)`, no co-author.
- Tests: `pio test -e native-test` from PowerShell; checks: `C:\Python313\python.exe tools\check_all.py`.

## One change to the design

A `RESUME` does not empty the queue of a running stream: only a stop empties it. The main board
starts a new run while the steps of the last one, sent up to 34 ms ahead, are not yet played, and
emptying would lose them. The design doc and `extrusion` are corrected in Task 2.

## Review Focus

- A second run that starts within the lead of the first: every step of the first is still played.
- Frames handled late, after a stall of the state task: the extruder stops, it does not burst.
- A reversal (retraction): DIR changes before the first step of the new direction, none is lost.
- The deadline fires between the check and the arming of a step: no pulse after the stop.
- A stop reported while the main board is already in `ESTOP`: nothing more is said or done.

---

### Task 1: the report on the wire

**Files:** Modify `lib/proto/include/vertex/proto/Messages.hpp`; test `test/test_proto/test_main.cpp`.

**Produces:** `MessageId::StreamStopped = 0x009`; `MessageType::StreamStopped`;
`enum class StreamStop : uint8_t { Deadline = 1, LateStep, QueueFull, MapNotLocked }`;
`hal::CanFrame makeStreamStopped(StreamStop)`; `StreamStop streamStopOf(const hal::CanFrame&)`.

- [ ] Failing test `test_a_stream_stop_carries_its_reason`: for each of the four reasons,
  `classify(makeStreamStopped(r)) == MessageType::StreamStopped` and `streamStopOf(..) == r`; with
  `dlc = 0`, or `data[0]` of 0 or 5, `classify` gives `Unknown`.
- [ ] Run `pio test -e native-test -f test_proto`: fails to compile.
- [ ] Implement, `dlc = 1`. Run again: passes. Commit `feat(proto): the toolhead reports a stop of the stream (#229)`.

### Task 2: the player

**Files:**

- Create `lib/hal/include/vertex/hal/IStepTimer.hpp`, `lib/toolhead/include/vertex/toolhead/ExtruderPlayer.hpp`, `lib/toolhead/src/ExtruderPlayer.cpp`, `test/test_extruder_player/test_main.cpp`
- Modify `targets/host/platform/Fakes.hpp` (`FakeStepTimer`), the design doc, `docs/architecture/extrusion.md` §2 and §4

**Produces:**

```cpp
namespace vertex::hal {
struct StepAt { uint32_t tick; bool reverse; };
class IStepClient {           // called by the timer's interrupt
  public:
    // The armed step was just made. False: no step is armed.
    virtual bool nextStep(uint32_t now, StepAt& out) = 0;
    virtual void deadline() = 0;
};
class IStepTimer {            // a tick not ahead of the counter fires at once
  public:
    virtual void attach(IStepClient& client) = 0;
    virtual void step(const StepAt& at) = 0;   // DIR, then the compare
    virtual void stopSteps() = 0;
    virtual void setDeadline(uint32_t tick) = 0;
    virtual void clearDeadline() = 0;
};
}
namespace vertex::toolhead {
class ExtruderPlayer final : public hal::IStepClient {
  public:
    static constexpr uint32_t QUEUE = 32;
    static constexpr uint32_t DEADLINE = 40'000;
    static constexpr uint32_t LATE = 200;
    ExtruderPlayer(hal::IStepTimer& timer, const core::EstopLatch& latch);
    // A frame of the stream, from the state task.
    void frame(const hal::CanFrame& f, const proto::ClockEstimator& map, core::Tick now);
    void halt();                                   // stop without a report
    bool owed(proto::StreamStop& reason) const;    // a stop not yet reported
    void reported();
    bool nextStep(uint32_t now, hal::StepAt& out) override;
    void deadline() override;
};
}
```

Rules not in the signatures: the player starts stopped and only `RESUME` accepts the stream; the
deadline is `f.rx_tick + DEADLINE`, and one already past at `now` stops at once; the end anchor
clears it and is not queued; an anchor is queued as
`map.map().toToolhead(map.extend(anchorTick(f), now))`; after arming a step from `frame()`, a stop
that landed meanwhile calls `stopSteps()` again; comparisons of 32-bit ticks are
`static_cast<int32_t>(a - b)`; `nextStep` gives nothing with the latch tripped.

`FakeStepTimer`: `runUntil(uint32_t now)` fires the step and the deadline in tick order, keeps
`std::vector<hal::StepAt> made`, and enforces the "fires at once" rule.

- [ ] Failing tests. Each builds frames with `proto::make*` and a `ClockEstimator` locked on an
  identity map (16 pairs), and drives the fake:
  - `test_the_steps_are_those_of_the_segments`: anchor at 100,000, segment `{interval = 100 << 12, count = 10}`: `made` has ticks 100,100 to 101,000, all forward.
  - `test_a_reversal_changes_direction_at_its_first_step`: forward segment, anchor, reverse segment: the `reverse` of each of `made`.
  - `test_a_resume_of_a_running_stream_keeps_the_queue`: RESUME, anchor, segment, RESUME, anchor, segment: all steps of both.
  - `test_silence_stops_at_the_deadline`: no step after `rx_tick + 40'000`, `owed` gives `Deadline`; later frames make nothing until a RESUME.
  - `test_a_frame_handled_after_its_deadline_stops_at_once`: `now = rx_tick + 40'001`: `Deadline`.
  - `test_a_heartbeat_moves_the_deadline`, `test_the_end_of_a_run_takes_the_deadline_off`: all steps of a 100 ms segment, nothing owed.
  - `test_a_step_late_by_more_than_100_us_stops`: `now` 201 ticks past the first step: `LateStep`; 200 past: made.
  - `test_the_queue_holds_32`: 33 entries queued with no step fired: `QueueFull`.
  - `test_an_anchor_without_a_locked_map_stops`: `MapNotLocked`.
  - `test_a_halt_or_a_latch_stops_with_no_report`: no further step, `owed` false.
  - `test_a_deadline_before_the_arming_leaves_no_step`: the fake fires `deadline()` from inside `step()`: `made` stays empty.
- [ ] Run `pio test -e native-test -f test_extruder_player`: fails to compile.
- [ ] Implement. The queue is `core::SpscRing<Entry, QUEUE>`, `Entry { uint64_t anchor; proto::Segment segment; bool is_anchor; }`; only the interrupt (or the state task with no step armed) takes from it, and a `RESUME` of a stopped player drains it.
- [ ] Run again: passes. Correct the design doc and `extrusion` §2, §4 (RESUME, the report).
  Commit `feat(toolhead): the player of the extruder stream (#229)`.

### Task 3: the toolhead plays it

**Files:** Modify `lib/toolhead/include/vertex/toolhead/Toolhead.hpp`, `lib/toolhead/src/Toolhead.cpp`, `test/test_skeleton/test_main.cpp`, and every other constructor of `ToolheadPorts` (grep; `targets/host/main.cpp`, `test/test_toolhead_*`, `test/test_heap_trap`).

**Consumes:** Tasks 1 and 2. **Produces:** `ToolheadPorts::step_timer` (`hal::IStepTimer&`, last member).

Stream frames go to the player unless the latch is tripped; every e-stop path and `BootRequest` call
`halt()`; `poll()` sends an owed report as it does an owed `ESTOP`.

- [ ] Failing tests in the skeleton, the rig's `pass()` also calling `tool_steps.runUntil(...)`:
  - `test_the_toolhead_steps_at_the_times_of_the_plan`: `test/data/extrusion.gcode`; forward minus reverse of `made` is 2000 within 1; each `made[i]`, mapped to main time, is within 20 ticks of start tick plus the i-th pushed tick (`ERecorder` keeps them).
  - `test_two_runs_close_together_lose_no_step`: `G1 E1 F600`, the next typed as the planner empties: 800 steps.
  - `test_a_stalled_toolhead_stops_and_reports`: during `G1 E50 F600` skip `tool.poll()` for 30 ms (timer still run): no further step, one `StreamStopped{Deadline}` on the bus.
  - `test_an_estop_stops_the_steps`: `M112`: nothing more in `made`, no `StreamStopped`.
- [ ] Run `pio test -e native-test -f test_skeleton`: fails.
- [ ] Implement; run all of `pio test -e native-test`: passes.
  Commit `feat(toolhead): the toolhead plays the extruder stream (#229)`.

### Task 4: the main board acts on the report

**Files:** Modify `lib/app/src/MainBoard.cpp`, `lib/app/src/ExtrusionStream.cpp`, its header, `test/test_skeleton/test_main.cpp`, `test/test_extrusion_stream/test_main.cpp`, `docs/architecture/link.md`, `docs/architecture/extrusion.md` §5.

With the latch tripped the report is ignored. With `underway() && extruding_`:
`notify("!! toolhead stopped the extruder: <reason>")` then `estop(core::EstopReason::LinkLost)`,
else `notify("toolhead stopped the extruder: <reason>")`. Reasons: `deadline`, `late step`,
`queue full`, `not synced`.

A run dropped by `start()` or by an abort owes its end anchor (`end_owed_`), sent before anything
else; `halt()` clears the debt, being part of a stop.

- [ ] Failing tests: `test_a_stopped_extruder_stops_a_move_that_extrudes` (state `Estop`, the
  console wrote the `!!` line); `test_a_stopped_extruder_outside_a_move_is_only_said` (state
  `Idle`); `test_a_report_after_an_estop_says_nothing`;
  `test_an_aborted_run_sends_its_end` and `test_a_start_with_the_end_waiting_sends_it`
  (`got.back()` is an end anchor); `test_a_halt_sends_nothing` (no frame after `halt()`).
- [ ] Run `pio test -e native-test -f test_skeleton -f test_extrusion_stream`: fails.
- [ ] Implement; run all tests: passes. Commit `feat(app): a stopped extruder stops the print (#229)`.

### Task 5: TIM2 and the pins

**Files:** Create `targets/stm32g0/platform/StepTimer.hpp` and `.cpp`; modify `targets/stm32g0/main.cpp`, `targets/stm32g0/platform/CanBus.cpp` (FDCAN priority 1), `targets/CMakeLists.txt` if it lists sources, `docs/architecture/hardware.md` (PB4 mirror of the bench image).

**Produces:** `platform::StepTimer final : hal::IStepTimer`, `core::Status init()` after `TickSource::init()`.

Compare 1 is the step, compare 3 the deadline; `TIM2_IRQn` at priority 0. The handler takes the
deadline first; for a step it raises PD0, calls `nextStep`, arms the answer and lowers PD0. A tick
less than 2 ahead is forced by `TIM2->EGR`. DIR is PD1, set in `step()`. With `VERTEX_BENCH`, PD0 is
repeated on PB4.

- [ ] Implement and wire in `main.cpp`.
- [ ] Run `pio run -e stm32g0 -e stm32g0-bench -e esp32s3` and `check_all.py`: all pass, flash size
  of the toolhead within its limit.
- [ ] Commit `feat(toolhead): the step timer of the extruder on TIM2 (#229)`.

### After the tasks

One review of the branch (Sonnet), then approval to push and open the pull request. The bench run of
the design is a separate approval; #229 stays open until its result is written there.
