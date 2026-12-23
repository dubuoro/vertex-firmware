# Toolhead Dropped Frames Implementation Plan

**Goal:** a frame refused by the receive ring of the toolhead is said on the consoles of the main
board.

**Spec:** [design](../specs/2026-12-23-toolhead-drops-design.md)

## Review Focus

- A report refused by the controller (bus-off, full queue) is offered again, not marked as sent.
- A sustained overrun says at most one line a second, with the latest count.
- No line while nothing was dropped.

## Task 1: the message

- [ ] `test_proto`: `TOOLHEAD_DROPPED` round trip, wrong length is `Unknown`.
- [ ] `Messages.hpp`: `MessageId::ToolheadDropped = 0x020`, `makeToolheadDropped(uint32_t)`,
  `droppedCount(const hal::CanFrame&)`.

## Task 2: from the ring to the console

- [ ] `test_skeleton`: the three rows of Review Focus, from a full ring of the toolhead.
- [ ] `hal::ICanBus::droppedFrames()`; `VirtualCanBus` counts its full queue.
- [ ] `Toolhead::poll()` sends on a changed count, once a second at most; `MainBoard` says it.

## Task 3: documents

- [ ] `link.md` §1 and §3, ADR 0024 and its index line.
- [ ] `check_all.py`, `pio test -e native-test`, both target builds.
