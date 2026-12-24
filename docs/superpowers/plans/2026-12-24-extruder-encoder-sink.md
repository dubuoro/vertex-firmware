# Extruder Encoder and Sink Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The main board turns the E steps of `motion` into the frames of the extruder stream and sends them over CAN.

**Architecture:** `proto` holds the frames, the integer replay of a segment and a pure encoder. `motion` hands batches of step times to the sink, which only queues them. The state task, the one context that may send on the CAN controller (its core), encodes, sends and keeps the heartbeat. The toolhead ignores the frames until slice 3.

**Tech Stack:** C++17, PlatformIO, Unity host tests (`pio test -e native-test`, from PowerShell).

**Spec:** `docs/superpowers/specs/2026-12-23-extruder-stream-design.md`

## Global Constraints

- No `double`, no heap after init, no exceptions, no RTTI; the motion context never blocks and never sends.
- Segment and anchor times in ticks of 0.5 us; interval 16.12 (28 bits), add in 2^-16 tick per step (signed 16), count 1 to 4,095.
- A played step is within 5 us (10 ticks) of the planned one.
- An anchor at a change of direction, at the start of a run, when the next step is more than 65,535 or fewer than 4 ticks after the previous one, and at the first segment 100 ms after the last anchor.
- Heartbeat every 5 ms while a run is on; `RESUME` before the first anchor of a run.
- Before each commit: `C:\Python313\python.exe tools/check_all.py` and the tests of the task.

## Departures from the spec (approved with this plan)

- The sink does not send from `push`: the CAN driver refuses a send from the core of the motion task. `push` returns `Rejected` when its queue is full.
- `hal::IStepOutput` gains `startTick()`, the main board tick at which stream tick 0 left.
- A map with no pair for 1 s (10 `SYNC` periods) is dropped: the toolhead reads as not synced and locks again (1.6 s of pairs).

## Review Focus

- A move aborted (e-stop, `M410`, end of a homing leg) with steps still queued: none of them is sent afterwards, nor taken into the next stream.
- Steps pushed before the output has started: none is lost, and the anchor is computed from the start tick of this stream, not of the last.
- A full transmit window in the middle of a run: frames leave later, in order, none twice.
- A long, very slow extrusion (steps more than 32 ms apart) and a retraction right after an extrusion: anchors, no interval out of its field.
- A toolhead that stops being synced during a print: the next move with `E` is refused and said.

---

### Task 1: Frames of the stream

**Files:** Modify `lib/proto/include/vertex/proto/Messages.hpp`; Test `test/test_proto/test_main.cpp`.

**Interfaces — Produces:** `MessageId`/`MessageType` `Resume = 0x005`, `StepAnchor = 0x006`, `StepSegment = 0x007`, `StepBeat = 0x008`; `struct Segment { uint32_t interval; int16_t add; uint16_t count; bool reverse; };`; `makeResume()`, `makeStepBeat()` (dlc 0); `makeStepAnchor(uint32_t main_tick, bool end)` (dlc 5: tick, flags bit 0 = end); `makeStepSegment(const Segment&)` (dlc 8: interval u32, add s16, count u16 with bit 15 = reverse); `anchorTick`, `anchorEnd`, `segmentOf`.

- [ ] Failing tests: each frame round-trips through `classify` and its reader, with `interval = 0x0FFFFFFF`, `add = -32767`, `count = 4095`, `reverse = true`; a wrong length is `Unknown`.
- [ ] Run `pio test -e native-test -f test_proto`; expected: does not compile.
- [ ] Implement; run again; expected: pass.
- [ ] Commit `feat(proto): frames of the extruder stream (#229)`.

### Task 2: Replay and encoder

**Files:** Create `lib/proto/include/vertex/proto/StepSegments.hpp`; Test `test/test_step_segments/test_main.cpp`.

**Interfaces — Consumes:** `Segment`. **Produces:**

```cpp
// Phase in 2^-16 tick; next() gives the tick of the next step of the segment.
struct Replay { uint64_t phase; int64_t step; uint32_t left;
    void anchor(uint64_t tick); void load(const Segment&); uint64_t next(); };
// The longest segment from `replay` that plays ticks[0..n) within STEP_TOLERANCE (10) ticks.
// Returns the steps it covers, at least 1; `replay` ends after the last of them.
// Precondition: ticks[0] is 4 to 65,535 ticks after the phase of `replay`.
uint32_t encodeSegment(Replay& replay, const uint64_t* ticks, uint32_t n, bool reverse, Segment& out);
```

The search is the one of `spikes/can-link/sim/l3_sim.cpp` (`encodeA`), in `int64_t`: interval from the first step, add from the last of `m`, `m` found by doubling then bisection, each candidate replayed and checked.

- [ ] Failing tests, each replaying what was encoded and asserting `abs(played - planned) <= 10` for every step and the step count: constant rate (1,000 steps, 154 ticks apart: one segment); acceleration from 100 to 13,000 steps/s; a rate rippling 10% at 50 Hz; a single step; 4,095 and 5,000 steps (two segments).
- [ ] Run `-f test_step_segments`; expected: does not compile.
- [ ] Implement; run; expected: pass.
- [ ] Commit `feat(proto): encode step times into segments (#229)`.

### Task 3: The sink contract and the start tick

**Files:** Modify `lib/motion/include/vertex/motion/IExtrusionSink.hpp`, `lib/motion/src/Motion.cpp`, `lib/hal/include/vertex/hal/IStepOutput.hpp`, `targets/host/platform/Fakes.hpp`, `targets/esp32s3/platform/StepOutput.{hpp,cpp}`, `targets/esp32s3/main.cpp`; Test `test/test_motion/test_main.cpp`, `test/test_hal_contract/test_main.cpp`.

**Interfaces — Produces:** `virtual void IExtrusionSink::abort() = 0;` (the stream restarted: what was taken is not to be played; called by `Motion` from the motion context, never waits). `virtual core::Tick IStepOutput::startTick() const = 0;` (the tick at which the last `start()` put out its first byte). ESP32: read with `TickSource` (`setClock`, as `CanBus`) next to the enable of the output.

- [ ] Failing tests: `test_a_restart_aborts_the_sink` (submit E, `restart()`, `service()`: one `abort`, and it comes before any later push); `test_the_start_tick_is_the_instant_of_start` on the fake output.
- [ ] Run both suites; expected: fail.
- [ ] Implement; run; expected: pass. Build `-e esp32s3` after `-e stm32g0`.
- [ ] Commit `feat(motion): abort of the extrusion sink, start tick of the output (#229)`.

### Task 4: The stream of the main board

**Files:** Create `lib/app/include/vertex/app/ExtrusionStream.hpp`, `lib/app/src/ExtrusionStream.cpp`; Test `test/test_extrusion_stream/test_main.cpp`.

**Interfaces — Consumes:** Tasks 1 to 3. **Produces:**

```cpp
class ExtrusionStream final : public motion::IExtrusionSink {
  public:
    // Motion context: queue only. Rejected when the queue (32 batches) is full.
    core::Status push(const uint64_t* ticks, uint32_t count, int8_t dir) override;
    void endRun() override;  // a marker in the queue
    void abort() override;   // a marker: what is before it is dropped
    // State context.
    void start(core::Tick at);  // stream tick 0 of the output just started
    void halt();                // send nothing until the next start(), and drop what is held
    void poll(core::Tick now, hal::ICanBus& can);
};
```

`poll` moves batches into a buffer of 256 steps and encodes a segment when the buffer is full, the direction turns, the run ends, or its oldest step has waited 10 ms. A frame refused stays first and is tried again; no other is built meanwhile.

- [ ] Failing tests over `VirtualCanBus`, decoding the frames of node b with `Replay`: `test_the_frames_play_the_pushed_steps` (within 10 ticks, `RESUME` then anchor first, `endRun` gives an anchor with `end`); `test_nothing_is_sent_before_start`; `test_a_turn_of_direction_takes_an_anchor`; `test_steps_far_apart_take_anchors` (100 ms apart); `test_a_long_run_is_re_anchored_every_100_ms`; `test_the_heartbeat_keeps_a_quiet_run` (no gap between frames above 5 ms; none after the end); `test_a_refused_frame_leaves_in_order` (bus cut, then restored); `test_abort_and_halt_drop_the_rest`.
- [ ] Run `-f test_extrusion_stream`; expected: does not compile.
- [ ] Implement; run; expected: pass.
- [ ] Commit `feat(app): the extruder stream of the main board (#229)`.

### Task 5: The board, the refusal and the age of the map

**Files:** Modify `lib/app/include/vertex/app/MainBoard.hpp`, `lib/app/src/MainBoard.cpp`, `lib/toolhead/src/Toolhead.cpp`, `targets/esp32s3/main.cpp`; docs `extrusion.md` §2, §5, §6, `link.md` §1, `time.md` §3; Test `test/test_skeleton/test_main.cpp`.

**Interfaces — Consumes:** `ExtrusionStream`. **Produces:** `Ports::extrusion` becomes `ExtrusionStream*`. `MainBoard` calls `start(steps.startTick())` once the output started, `halt()` on every abort of the output, `poll()` in each pass while not updating. A move with `E` and `!toolheadSynced()` is refused: `!! toolhead not synced`.

- [ ] Failing tests: `test_a_move_with_e_waits_for_the_map` (refused after boot, accepted once synced, `G1 X` accepted before); `test_the_stream_of_a_file_is_the_filament_it_asks_for` (run `test/data/extrusion.gcode`, decode the frames at the toolhead node: net steps within 1 of 5 mm, each anchor `startTick + stream tick`); `test_an_estop_stops_the_stream`; `test_a_map_with_no_follow_up_is_dropped` (toolhead alone: synced, then 1.1 s of `SYNC` only: not synced).
- [ ] Run `-f test_skeleton`; expected: fail. The existing tests that move E wait for the sync.
- [ ] Implement; whole suite; expected: pass.
- [ ] `check_all`, build the four environments (stm32g0 first), `check_iram` on both ESP32 images.
- [ ] Commit `feat(app): send the extruder steps to the toolhead (#229)`.
