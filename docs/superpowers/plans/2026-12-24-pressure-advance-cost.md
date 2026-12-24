# Cost of Pressure Advance Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The cost of pressure advance on core 1 is measured on the main board and written down.

**Architecture:** `!fill` of the `-bench` image also prints the longest pass of the motion task. Four
runs on the board, two paths with `K=0` and `K=0.1`, give the cost as the difference.

**Tech Stack:** C++17, ESP-IDF through PlatformIO, bench console over serial.

**Spec:** `docs/superpowers/specs/2026-12-24-pressure-advance-cost-design.md`

## Global Constraints

- The code change is in the `-bench` image only, under `VERTEX_BENCH`.
- No log, lock or allocation in the motion task.
- Flashing, writing the configuration and moving the machine need explicit approval.
- The X, Y and Z motors are unplugged and plugged back with the power off.
- Budgets: fill at most 30% of core 1, the whole core at most 60%.
- The issue stays open: the shaper part belongs to phase 10.

## Review Focus

- A `!fill` after a reset with no move prints a small `pass`, not the value of the last run.
- The `pass` does not include the fills that interrupted the pass.
- The line of `!fill` with ten-digit values fits its 128-byte buffer.
- The production image holds none of the new code.
- A run over 17 s wraps the cycle sums: every run is shorter than that.

---

### Task 1: The longest pass in `!fill`

**Files:**

- Modify: `targets/esp32s3/platform/StepOutput.hpp`
- Modify: `targets/esp32s3/platform/StepOutput.cpp`
- Modify: `targets/esp32s3/platform/Bench.cpp`

**Interfaces:**

- Consumes: `StepOutput::countService(uint32_t cycles)`, called by the motion task with the cycles of
  one pass less those of its fills.
- Produces: `FillStats::pass_us`, and `!fill` answering
  `fills %u longest %u us fill %u us service %u us gap %u us pass %u us`.

No host test: the code is target only and holds one comparison. The build and the first `!fill` on
the board check it.

- [ ] **Step 1:** Add `uint32_t pass_us` as the last member of `FillStats`, and a
  `std::atomic<uint32_t> longest_pass_cycles_` beside `service_cycles_`. `countService` keeps the
  maximum with a load and a store, `resetFillStats` clears it, `fillStats` converts it to us.
- [ ] **Step 2:** Print `pass %u us` at the end of the `BenchCommand::Fill` line.
- [ ] **Step 3:** In PowerShell, run `pio run -e esp32s3 -e esp32s3-bench`,
  `C:\Python313\python.exe tools/check_all.py` and `pio test -e native-test`. Expected: all pass.
- [ ] **Step 4:** Commit: `feat(bench): the longest pass of the motion task in !fill (#151)`.

### Task 2: The four runs on the board

Needs approval before the first step. Scripts and logs go in `D:\vertex-backups\20261224-pa-cost\`,
outside the repository.

- [ ] **Step 1:** Save the stored configuration. With the power off, unplug the X, Y and Z motors.
- [ ] **Step 2:** Flash `esp32s3-bench`. Write `tools/config_bench.json` changed to `max_speed_mm_s`
  500 on X and Y, 100 on Z and 60 on the extruder, and `max_mm` 1100 on X and Y and 200 on Z.
- [ ] **Step 3:** Run `!fill` twice at rest. Expected: the second line holds `pass` of the idle task.
- [ ] **Step 4:** Long path, for `K` in 0 and 0.1: `M998 X0 Y0 Z0`, `M83`, `M900 K<K>`, `!fill`,
  `G1 X800 Y800 Z160 E45 F60000`, `M400`, `!fill` as soon as it answers.
- [ ] **Step 5:** Short path, for `K` in 0 and 0.1: `M998 X0 Y0 Z0`, `M83`, `M900 K<K>`, `!fill`,
  2,000 lines `G1 X<0.5*n> E0.025 F12000` sent as each `ok` arrives, `M400`, `!fill` as soon as it answers.
- [ ] **Step 6:** Check in the log that no run ended in `!!`, that no run took over 17 s, and that the
  short path did not slow for lack of lines: its duration is near 5 s.
- [ ] **Step 7:** Restore the saved configuration. With the power off, plug the motors back.

### Task 3: The record

**Files:**

- Create or modify: the report of phase 6 in `docs/phases/`
- Modify: `docs/architecture/resources.md`, only if a figure of section 3 is no longer true

- [ ] **Step 1:** Write the table of the four runs: longest fill, fill share, motion task share,
  longest pass, e-stops (an underrun raises one), and the build ID. A share is the time over `fills` times 512 us.
- [ ] **Step 2:** Run `C:\Python313\python.exe tools/check_all.py`. Expected: pass. Commit:
  `docs(phases): the cost of pressure advance on the board (#151)`.
- [ ] **Step 3:** After approval, post the table as a comment on #151. The issue stays open.
