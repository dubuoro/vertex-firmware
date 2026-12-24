# Toolhead time map Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or
> superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`)
> syntax for tracking.

**Goal:** the toolhead holds a map between the main board clock and its own, and says when it is
locked. Slice 1 of #229.

**Architecture:** the main board sends `SYNC` with a sequence number and then `FOLLOW_UP` with the
tick of its transmit-done. The toolhead pairs that with the tick at which it received the `SYNC` and
feeds an integer alpha-beta estimator in `proto`.

**Tech Stack:** C++17, Unity on the host, ESP-IDF (TWAI), STM32 HAL (FDCAN).

**Spec:** `docs/superpowers/specs/2026-12-23-extruder-stream-design.md`

## Global Constraints

- Ticks of 0.5 us; no `double`, no `float` in the estimator; no heap; no exceptions.
- `lib/` includes no vendor header. Interrupt code of the main board is in RAM (`ISR-SAFE`).
- Comments and documents are impersonal; commits are Conventional Commits, `(#229)`.
- Before each commit: `tools/check_all.py`; tests with `pio test -e native-test` from PowerShell.

## Review Focus

- A `FOLLOW_UP` lost, late or of another `SYNC`: no pair is made of it.
- A main board that restarts, its clock back at zero: the toolhead locks again.
- A toolhead clock about to pass 2^32 ticks (35.8 minutes): the map does not jump.
- A `SYNC` refused by a full transmit queue: the next one carries a new number and is paired.
- A bus-off between `SYNC` and `FOLLOW_UP`: a stale transmit tick is not sent.

---

### Task 1: the estimator and the inverse of the map

**Files:**

- Create: `lib/proto/include/vertex/proto/ClockEstimator.hpp`, `test/test_clock_estimator/test_main.cpp`
- Modify: `lib/proto/include/vertex/proto/TimeMap.hpp`, `test/test_tick/test_main.cpp`

**Interfaces:**

- Produces: `core::Tick TimeMap::toToolhead(core::Tick main) const` (main may be before the
  reference); `class proto::ClockEstimator { void add(core::Tick local, uint32_t main_low);
  bool locked() const; TimeMap map() const; }`.

- [ ] **Step 1: tests.** `toToolhead(toMain(t))` is within 1 tick of `t` for skews of 24'000,
  -24'000 and `MAX_SKEW_PPB` over an hour. Estimator, pairs every 200'000 ticks: not locked after 15
  pairs, locked after 16 exact ones; with a skew of 24 ppm and an offset, `toToolhead` errs by at
  most 2 ticks after 200 pairs; one pair 1 ms off once locked changes nothing; 8 such pairs in a row
  start over, unlocked; the same results with `local` and `main_low` crossing 2^32.
- [ ] **Step 2:** run, expected: build fails, `ClockEstimator` unknown.
- [ ] **Step 3:** port `SyncEstimator` of `spikes/can-link/shared/sync_estimator.hpp` to ticks:
  offset in 1/1000 tick, skew in ppb, `ALPHA_DIV` 8, `BETA_DIV` 128, `LOCK_PAIRS` 16, lock residual
  10'000 (5 us), outlier 400'000 (200 us), relock after 8. `main_low` is extended next to the
  predicted main time. The skew given to `TimeMap` is held within `MAX_SKEW_PPB`.
- [ ] **Step 4:** run `-f test_clock_estimator -f test_tick`, expected: pass.
- [ ] **Step 5:** commit `feat(proto): estimate of the main board clock (#229)`.

### Task 2: stamps of the bus and the frames

**Files:**

- Modify: `lib/hal/include/vertex/hal/ICanBus.hpp`, `targets/host/platform/Fakes.hpp`,
  `lib/proto/include/vertex/proto/Messages.hpp`, `test/test_proto/test_main.cpp`,
  `test/test_hal_contract/test_main.cpp`

**Interfaces:**

- Produces: `CanFrame` gains `uint32_t rx_tick` (set by `receive()`, low 32 bits of the local
  clock, 0 where the board does not stamp) and `bool stamp_tx`; `ICanBus` gains
  `[[nodiscard]] virtual bool takeTxTick(uint32_t& tick)`: true once for the last frame sent with
  `stamp_tx`, false after a bus-off lost it. `VirtualCanBus::Node::setClock(const ITickSource&)`.
- Produces: `MessageId::FollowUp = 0x004`; `makeSync(core::Tick, uint8_t seq)` (dlc 5);
  `makeFollowUp(uint32_t tx_tick, uint8_t seq)` (dlc 5); `syncSeq(f)`, `followUpTick(f)`,
  `followUpSeq(f)`; `makeHelloToolhead(version, state, bool synced)`, `helloSynced(f)`, bit 7 of the
  state byte.

- [ ] **Step 1: tests.** The new frames round-trip and a wrong length is `Unknown`; a hello with
  the bit keeps its state and one with state 0x7F is `Unknown`; on the virtual bus a received frame
  carries the receiver's tick, `takeTxTick` gives the sender's tick once, nothing for a frame not
  asked for and nothing for a frame lost to `loseNextFrame()`.
- [ ] **Step 2:** run, expected: build fails.
- [ ] **Step 3:** implement. The two targets return false from `takeTxTick` until Task 4.
- [ ] **Step 4:** run `-f test_proto -f test_hal_contract -f test_skeleton`, expected: pass.
- [ ] **Step 5:** commit `feat(proto): FOLLOW_UP and the stamps of the bus (#229)`.

### Task 3: both boards

**Files:**

- Modify: `lib/app/src/MainBoard.cpp`, `lib/app/include/vertex/app/MainBoard.hpp`,
  `lib/toolhead/src/Toolhead.cpp`, `lib/toolhead/include/vertex/toolhead/Toolhead.hpp`,
  `test/test_skeleton/test_main.cpp`

**Interfaces:**

- Produces: `bool MainBoard::toolheadSynced() const` (the last hello, false with the link down);
  `bool Toolhead::synced() const`. Slice 2 refuses a move with E on the first.

- [ ] **Step 1: tests.** The rig gives the toolhead a clock of its own, ahead of the main board's
  by 1'000'000 ticks. Both boards: not synced at boot, synced within 2 s. Toolhead alone: a
  `FOLLOW_UP` of another number, or with no `SYNC` before it, adds no pair; 16 good pairs lock.
  Both: after `restartToolhead()` it is unsynced and syncs again; with the frames cut, the link down
  reads unsynced.
- [ ] **Step 2:** run, expected: build fails, `synced` unknown.
- [ ] **Step 3:** the main board numbers each `SYNC` it sends with `stamp_tx`, and in a later pass
  sends the `FOLLOW_UP` of the tick taken, once; a tick not taken before the next `SYNC` is
  dropped. The toolhead keeps number and `rx_tick` of the last `SYNC`, extends the tick next to
  `clock.now()`, and feeds the estimator on the matching `FOLLOW_UP`.
- [ ] **Step 4:** run the whole suite, expected: pass.
- [ ] **Step 5:** commit `feat(link): the toolhead follows the main board clock (#229)`.

### Task 4: the two targets and the documents

**Files:**

- Modify: `targets/esp32s3/platform/CanBus.hpp`, `CanBus.cpp`, the root that wires it,
  `targets/stm32g0/platform/CanBus.cpp`, `docs/architecture/link.md`, `docs/architecture/time.md`

- [ ] **Step 1:** ESP32: a slot keeps `stamp_tx`; `onSent` reads the tick of the tick source of
  the board for it (the read is in RAM or the ISR check fails); `recover()` drops a tick not taken.
- [ ] **Step 2:** STM32: `onInterrupt` puts `TIM2->CNT`, read at its entry, in `rx_tick`.
- [ ] **Step 3:** `link.md` §1: `SYNC` of 5 bytes, `FOLLOW_UP`, the bit of the hello. `time.md` §3
  and §5: the estimator in production, ticks of 0.5 us, not yet measured.
- [ ] **Step 4:** `tools/check_all.py`, the whole suite, and
  `pio run -e stm32g0 -e stm32g0-bench` then `-e esp32s3 -e esp32s3-bench`, expected: all pass.
- [ ] **Step 5:** commit `feat(link): stamps of the bus on both boards (#229)`.

The offset between a pin of each board is not measured in this slice: it needs a pin made for it in
both bench images, and slice 3 measures STEP against STEP, which is what #229 asks.
