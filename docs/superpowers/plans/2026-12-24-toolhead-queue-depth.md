# Depth of the Toolhead Queue Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** `!th queue` reads how full the segment queue of the toolhead came, and how often it ran dry.

**Architecture:** `ExtruderPlayer` counts in the state context; the bench frame of `!th pass` carries
the two figures to the main board.

**Spec:** `docs/superpowers/specs/2026-12-24-toolhead-queue-depth-design.md`

## Global Constraints

- The command is in the `-bench` images only.
- Flashing and moving the machine need explicit approval.

## Review Focus

- The start of one run counts one `dry`, not one for the anchor and one for the segment.
- The counters are read and cleared in the context that writes them.
- A figure over 16 bits saturates in the reply.

### Task 1: Count and read

**Files:**

- Modify: `lib/proto/include/vertex/proto/Bench.hpp`
- Modify: `lib/toolhead/include/vertex/toolhead/ExtruderPlayer.hpp`, `src/ExtruderPlayer.cpp`,
  `Toolhead.hpp`
- Modify: `targets/stm32g0/platform/CanBus.hpp`, `CanBus.cpp`, `targets/stm32g0/main.cpp`
- Modify: `targets/esp32s3/platform/Bench.cpp`
- Test: `test/test_extruder_player/test_main.cpp`, `test/test_proto/test_main.cpp`

**Interfaces:**

- `proto::QueueStats { uint32_t max; uint32_t dry; }`, `BenchCommand::ThQueue`,
  `BenchToolheadCommand::Queue = 7`, reply `max << 16 | dry`.
- `ExtruderPlayer::queueStats()` and `Toolhead::queueStats()`, both returning `proto::QueueStats&`.

- [ ] Write the failing tests: one anchor and five segments give `max` 4 and `dry` 1; a segment after
  the run has drained gives `dry` 2; `!th queue` parses and `!th queue 5` does not.
- [ ] Implement, with `dry` counted on segments alone.
- [ ] Run the four builds, `check_all.py` and `pio test -e native-test`. Commit.

### Task 2: The two runs on the board

After approval, as in the spec. Scripts and logs in `D:\vertex-backups\20261224-queue\`.

### Task 3: The record

The figures in `docs/phases/06-extrusion.md` and, after approval, in a comment on #65.
