# Refusal of an Unhomed Move Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `M998` declares the position of axes, and a move of an axis without one is refused.

**Architecture:** The parser takes `M998`; `MainBoard` keeps the marks in the homed facet and sends the position to the motion task as a request, in order with the moves.

**Tech Stack:** C++17, PlatformIO, Unity host tests (`native-test`).

**Spec:** `docs/superpowers/specs/2026-12-14-travel-homed-design.md`

## Global Constraints

- No `double`, no heap after initialisation, no exceptions.
- New `Status` values go at the end: their numbers appear on the console.
- `CONFIG_VERSION` does not change.
- Nothing is flashed or moved.

## Review Focus

- `M998` while the last move drains: rejected, the board is not yet `IDLE`.
- `M998` and `G1` in the same pass: the move starts from the declared position.
- A `G1` naming one homed and one unhomed axis: refused whole.

---

### Task 1: `M998` and the refusal

**Files:** `lib/core/include/vertex/core/Status.hpp`, `lib/gcode`, `lib/motion` (`Planner`, `Motion`), `lib/app` (`MainBoard`), the tests of `test_gcode`, `test_planner`, `test_skeleton`, `docs/architecture/state.md`, `docs/phases/02-motion-xyz.md`.

**Interfaces, produces:**

```cpp
core::Status::NotHomed
gcode::CommandType::SetPosition                                    // M998
void Planner::setPosition(const float mm[core::AXIS_COUNT], uint8_t mask);
core::Status Motion::setPosition(const float mm[core::AXIS_COUNT], uint8_t mask);
```

- [ ] **Step 1: Failing tests.** `M998 X1 Y2 Z3` parses; `M998`, `M998 F100` refused. `Planner::setPosition` then `addMove` gives the steps of the difference. On the skeleton: a `G1` before `M998` answers `!! not homed`; a mask with one unhomed axis refuses the whole line; `M998 X100` then `G1 X110` gives 800 edges; `M998` outside the travel answers `!! travel`; `M998` while moving and paused answers `!! rejected`; an e-stop clears the mask. `Rig::boot` declares all three axes.
- [ ] **Step 2:** `pio test -e native-test`; fails to compile.
- [ ] **Step 3:** Implement.
- [ ] **Step 4:** All tests, `check_all.py`, the four board environments, `check_iram.py` on both ESP32-S3 images.
- [ ] **Step 5:** `state.md` and the phase 2 report. Commit `feat(app): refuse a move of an axis that is not homed (#126)`.
