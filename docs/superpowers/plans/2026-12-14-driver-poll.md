# Asking the Drivers While Moving Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** a driver lost during a move stops it within 300 ms, and line noise does not.

**Architecture:** `proto::tmc2209::checkPowered` retries a failed read; `MainBoard::poll` asks one driver every 100 ms while moving and ends the move on a lost one.

**Tech Stack:** C++17, PlatformIO, Unity host tests (`native-test`).

**Spec:** `docs/superpowers/specs/2026-12-14-driver-poll-design.md`

## Global Constraints

- No `double`, no heap after initialisation, no exceptions.
- No UART transfer on the motion path or in the step interrupt.
- Nothing is flashed or moved.

## Review Focus

- A queue kept fed: the drivers are still asked.
- A held move: asked, and dropped without `M24`.
- A tripped latch: no read, and the e-stop is not turned into `IDLE`.

---

### Task 1: ask while moving

**Files:** `lib/proto` (`Tmc2209`), `lib/app` (`MainBoard`), `targets/host/platform/Fakes.hpp`, `test/test_skeleton`, `docs/architecture/state.md`, `docs/phases/02-motion-xyz.md`.

**Interfaces, produces:**

```cpp
void host::FakeTmc2209Bus::failTransfers(uint32_t count);
void MainBoard::pollDrivers();
```

- [ ] **Step 1: Failing tests** on the skeleton: a power cycle inside a move with queued lines stops it within 310 ms with no step after; a silent driver does the same; a held move is dropped without `M24`; two failed transfers, before a move and inside one, change nothing, three refuse.
- [ ] **Step 2:** `pio test -e native-test`; fails.
- [ ] **Step 3:** Implement, as the table of the spec.
- [ ] **Step 4:** All tests, `check_all.py`, the four board environments, `check_iram.py` on both ESP32-S3 images.
- [ ] **Step 5:** Documents. Commit `fix(app): ask the drivers while moving (#133)`.
