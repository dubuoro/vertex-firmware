# 0034. The flash gate of the toolhead waits for the first writer

Status: Accepted
Date: 2026-12-26
Related: #118, #35, [ADR 0014](0014-flash-write-gate.md), [update](../architecture/update.md) §4

## Context

The application of the toolhead writes no flash, and `tools/check_toolhead_flash.py` fails on a
write in its sources. The first writer would be the page of the configuration, which is not decided
([update](../architecture/update.md) §6). The exit criteria of phase 7 asked for a write refused
while the heater is on.

## Decision

The gate and the placement in RAM are built with the first writer, not in phase 7. The criterion of
phase 7 is that the toolhead writes no flash and that the check holds it. #118 stays open, out of the
milestone.

The alternatives were to build the gate, the flash driver and the placement in RAM with no writer,
or only the rule of refusal on the host, which meets neither the bench check nor the placement.

## Consequences

- No code of the toolhead waits for a use, and the placement in RAM is designed with the data to be
  written and with the choice of dual bank, both open.
- The check reads the sources: a write through a raw address is not found. None exists.
- A change that adds a writer brings the gate with it, or the check fails.
