# Phase 1: Foundations and CI

Status: IN PROGRESS

## Scope

Production foundations that every later phase builds on, and the checks that keep them true.
Unlike phase 0, the code is production code and follows `docs/architecture/conventions.md`.

- `core` types: `Status`, assertions, `Tick` and `Ticks` (ADR 0005).
- `hal` seams as pure abstract interfaces, with host fakes.
- Host build and green CI.
- Mechanical enforcement of the language subset (#36), of ISR-safe placement (#38) and of rule 2,
  no flash write while the machine moves (#35).
- Walking skeleton (#30): boot into IDLE, CAN heartbeat with the version handshake, one G-code
  line moving one XYZ axis, e-stop on both boards.

The exit criteria are in `README.md`.

## Built

## Measurements

## Bugs found

## Architecture changes

## Carried forward
