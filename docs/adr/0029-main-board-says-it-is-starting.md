# 0029. The main board says it is starting

Status: Accepted
Date: 2026-12-25
Related: #259, [ADR 0019](0019-toolhead-hello-carries-its-state.md)

## Context

A toolhead cuts the hotend after 300 ms without `SYNC`. A main board that reset and sent `SYNC`
again within that time was not seen: its `HELLO_MAIN` is the one it sends in operation, so the
toolhead kept its target. The time from a reset to the first `SYNC` was not measured.

## Decision

A new frame, `MAIN_BOOT`, sent in `INIT` before each `HELLO_MAIN`. A toolhead with a target set
stops on it as for a lost link. The main board takes no answer in `INIT` before it has sent both.

The alternatives were to measure the boot of the main board and rely on the 300 ms, which makes the
guarantee depend on how long a boot takes, and a byte in `HELLO_MAIN`, which a toolhead of an older
build would not take, so that its mismatch would not be told from silence.

## Consequences

- A heating toolhead is stopped by a restart of the main board however short, and both boards then
  wait in `ESTOP` for a reset, as after a lost link.
- A toolhead of an older build ignores the frame.
- The main board passes `INIT` one period later when an answer is already waiting at its first pass.
