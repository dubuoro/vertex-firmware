# Driver Loss Disable Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan
> task by task.

**Goal:** A lost TMC2209 disables the drivers, at rest or moving, and the configured current is the
one the motor gets.

**Architecture:** One `MainBoard::driverLost()` used by every path that finds a loss. The existing
round-robin poll runs at rest too. `tmc2209::configure` clears `GCONF.i_scale_analog`.

**Tech Stack:** C++17, Unity host tests (`pio test -e native-test`, from PowerShell).

**Spec:** `docs/superpowers/specs/2026-12-18-driver-loss-disable-design.md`

## Global Constraints

- The motion path is not touched; the UART is read by the state task only.
- `Status` errors, no exceptions, no heap, `.clang-format`.

## Review Focus

- M24 supply off at rest: one `!! driver`, not one per 100 ms.
- A driver that answers again after a loss: it stays disabled until `M998` and a move.
- `M998` whose configuration fails partway: the drivers end disabled.
- Line noise at rest (two failed reads): the marks stay.
- A latched e-stop: no driver is asked.

---

### Task 1: A lost driver is disabled, and asked for at rest

**Files:**

- Modify: `lib/app/include/vertex/app/MainBoard.hpp`, `lib/app/src/MainBoard.cpp`
- Test: `test/test_skeleton/test_main.cpp`

**Interfaces:**

- Produces: `void MainBoard::driverLost()`: homed mask 0, `drivers.disable()`, `driver_lost_ = true`.

- [ ] Write the failing tests:
  - `test_a_driver_lost_at_rest_is_disabled_and_reported_once`: boot, `G1 X1 F600`, run to IDLE,
    `enabled()` true; `tmc.powerCycle(0)`, run 31: `enabled()` false, homed mask 0, last output
    `!! driver`; type `M105`, run 100: the last output is not `!! driver`, `enabled()` false.
  - `test_m998_and_a_move_enable_a_lost_driver_again`: after the loss, `M998 X0`: `ok`, still
    disabled; `G1 X10 F600`: enabled.
  - `test_a_failed_configuration_leaves_the_drivers_disabled`: after a move, `tmc.silence(2)`,
    `M998 X0`: `!! driver`, disabled.
  - `test_noise_at_rest_is_not_a_lost_driver`: boot, `tmc.failTransfers(2)`, run 40: mask 7.
  - In `test_a_driver_lost_inside_a_move_stops_it`, `test_a_held_move_is_dropped_when_a_driver_is_lost`,
    `test_a_paused_move_is_dropped_when_a_driver_was_lost` and
    `test_a_driver_lost_during_a_move_is_reported_at_its_end`: assert `enabled()` false.
- [ ] Run `pio test -e native-test -f test_skeleton`: the new assertions fail.
- [ ] Implement. `driverLost()` is called on failure by `configureDrivers()`, `checkDrivers()` and
  `pollDrivers()`; `configureDrivers()` clears `driver_lost_` on success. `pollDrivers()` returns
  early on `!config_ok_ || driver_lost_ || latch.tripped()`; it calls `endMove()` only if
  `underway()`, and writes the error in both cases.
- [ ] Run the tests: PASS.
- [ ] Commit `fix(motion): disable the drivers when one lost power (#155)`.

### Task 2: The configured current is the motor's

**Files:**

- Modify: `lib/proto/include/vertex/proto/Tmc2209.hpp`, `lib/proto/src/Tmc2209.cpp`
- Test: `test/test_tmc2209/test_main.cpp` (and the fake's `GCONF` reset value, if bit 0 is not set)

**Interfaces:**

- Produces: `constexpr uint32_t GCONF_I_SCALE_ANALOG = 1U << 0;`

- [ ] In `test_configure_sets_1_16_and_the_current_and_keeps_the_other_bits`, assert that
  `gconf_before` has `GCONF_I_SCALE_ANALOG` set and that the result is
  `(gconf_before & ~GCONF_I_SCALE_ANALOG) | GCONF_PDN_DISABLE | GCONF_MSTEP_REG_SELECT`.
- [ ] Run `pio test -e native-test -f test_tmc2209`: FAIL.
- [ ] Clear the bit in `configure`.
- [ ] Run `pio test -e native-test`: PASS.
- [ ] Commit `fix(motion): take the driver current from the sense resistor (#155)`.

### Task 3: Architecture documents and checks

**Files:** `docs/architecture/state.md` §3 and §4, `safety.md` §2 and §4, `hardware.md`.

- [ ] Rewrite the sentences on `DRIVER_ENABLE`, on the states that are polled and on the current
  scaling, in the present tense. State that no bench run has been made.
- [ ] `C:\Python313\python.exe tools/check_all.py`, `pio test -e native-test`, `pio run -e esp32s3`
  and `-e esp32s3-bench`, `tools/check_iram.py` on both ELFs: all pass.
- [ ] Commit `docs(architecture): record the handling of a lost driver (#155)`.
- [ ] One Sonnet review of the branch; fix what holds. Ask before push.
