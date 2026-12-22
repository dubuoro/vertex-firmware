# Phase 5: CAN and toolhead

Status: IN PROGRESS

## Scope

The link between the two boards as it is used: the loss of the toolhead, the e-stop across the link,
the resets of either board and the update of the toolhead. The exit criteria are in
[the plan](README.md).

## Built

- The main image carries the toolhead image of the same sources, and `UPDATE_TOOLHEAD` writes it over
  Katapult from `INIT`, `IDLE` or `ERROR` (#212, [ADR 0022](../adr/0022-toolhead-image-in-the-main-image.md)).
- The toolhead is built before the main board, in the same CI job; a toolhead image of other sources
  fails the build of the main board.
- A bootloader faked on the virtual bus covers the update on the host, with interruptions and faults.

## Measurements

Bench, 2026-12-22, `-bench` images, build `c5711c39`, toolhead image of 9,248 bytes. Times are those
of the lines on the serial console.

| What                                                                   | Result                                          |
| ---------------------------------------------------------------------- | ----------------------------------------------- |
| Update from a mismatch (`ERROR`), from `enter` to `ok`                 | 1.2 s; the main board resets and reaches `IDLE` |
| Configuration page of the main board, before and after that update     | identical, byte for byte                        |
| Main board reset 0.4 s after `update: write`                           | it restarts in `INIT`                           |
| The command typed again, toolhead not power cycled                     | `connect`, then no reply after 2.5 s            |
| The command typed after the power of the toolhead was cut, from `INIT` | `ok` in 0.8 s, then `IDLE`                      |

## Bugs found

In the review, before the bench:

- The bench image took the answer of the bootloader for its own `!th query` and never passed it on.
- A command half sent was started again after its time limit, which leaves the bootloader deaf.
- A restart asked over the web reset the main board during an update.
- The design sent zeros to complete a cut command; the phase 0 report had measured that this does not
  help, and none are sent.

## Deferred

- A reset of the main board inside a command leaves the bootloader deaf until the power of the
  toolhead is cut, as accepted in [ADR 0010](../adr/0010-toolhead-update.md). One run was made.
