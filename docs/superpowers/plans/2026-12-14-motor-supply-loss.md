# Detection of a Lost Driver Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** no move starts or ends unnoticed on a TMC2209 that lost its supply.

**Architecture:** `proto::tmc2209` reads `GSTAT`; `MainBoard` asks the three drivers around each move, drops the homed mask on a lost one and configures them again on `M998`.

**Tech Stack:** C++17, PlatformIO, Unity host tests (`native-test`).

**Spec:** `docs/superpowers/specs/2026-12-14-motor-supply-loss-design.md`

## Global Constraints

- No `double`, no heap after initialisation, no exceptions.
- New `Status` values go at the end.
- No UART transfer on the motion path or in the step interrupt.
- Nothing is flashed or moved.

## Review Focus

- `M998` naming one axis after a driver was lost: the marks of the others are gone.
- `M24` on a lost driver: the held move is gone, the interlock is released, a later `G1` runs.
- A `G1` queued behind a move is not checked, and must not start a blocking transfer.

---

### Task 1: detect and recover

**Files:** `lib/core/include/vertex/core/Status.hpp`, `lib/proto` (`Tmc2209`), `lib/app` (`MainBoard`), `targets/host/platform/Fakes.hpp`, `test/test_skeleton`, `docs/architecture/state.md`, `docs/architecture/hardware.md`, `docs/phases/02-motion-xyz.md`.

**Interfaces, produces:**

```cpp
core::Status::DriverReset
[[nodiscard]] core::Status proto::tmc2209::checkPowered(hal::IDriverBus& bus, uint8_t address);
void host::FakeTmc2209Bus::powerCycle(size_t address);
void host::FakeTmc2209Bus::fault(size_t address);
```

- [ ] **Step 1: Failing tests** on the skeleton: a power cycle, a silent driver and a driver fault each refuse a `G1` with `!! driver` and drop the mask; `M998 X0` after a power cycle restores 1/16 and marks X alone; `M998` with a silent driver marks nothing; a power cycle inside a move gives `!! driver` at its end, in `IDLE`; a power cycle while held, then `M24`, leaves `IDLE` with no step put out after.
- [ ] **Step 2:** `pio test -e native-test`; fails.
- [ ] **Step 3:** Implement, as the table of the spec.
- [ ] **Step 4:** All tests, `check_all.py`, the four board environments, `check_iram.py` on both ESP32-S3 images.
- [ ] **Step 5:** Documents. Commit `fix(app): notice a driver that lost power (#133)`.
