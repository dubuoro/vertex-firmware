# CAN Wires Open and Shorted Implementation Plan

**Goal:** show on the host what both boards do with the CAN wires open, and give the bench a count
of bus-offs.

**Spec:** `docs/superpowers/specs/2026-12-23-link-cable-design.md`

## Global constraints

Production images do not change. No first person and no roles in any text. No co-author in commits.

## Task 1: the cut of the virtual bus

- `targets/host/platform/Fakes.hpp`: `VirtualCanBus::cut()` and `restore()`. While cut, each node
  holds up to 8 frames it was given, then returns `TxFull`; `restore()` delivers them in order.
- `test/test_hal_contract/test_main.cpp`: held, refused when full, delivered in order.
- `test/test_skeleton/test_main.cpp`: cut and restore at rest; cut during a move, then restore and
  `M999`; `M112` with a full queue reaches the toolhead after the restore.

## Task 2: `!can`

- `lib/proto/include/vertex/proto/Bench.hpp`: `BenchCommand::Can`, the line `!can`.
- `targets/esp32s3/platform/CanBus.{hpp,cpp}`: `uint32_t busOffs() const`, counted in
  `onStateChange` under `VERTEX_BENCH`.
- `targets/esp32s3/platform/Bench.cpp`: prints `can busoff <n>`.
- `test/test_proto/test_main.cpp`: the line parses.

## Task 3: the documents

`link.md` gets a section on an open or shorted bus, before "Not decided"; `conventions.md` §9 gets
`!can`.
