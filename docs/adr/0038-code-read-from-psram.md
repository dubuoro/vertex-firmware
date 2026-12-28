# 0038. The code and the constants are read from PSRAM

Status: Accepted
Date: 2026-12-28
Related: #317, #310, #315, [resources](../architecture/resources.md) §3.1,
[ADR 0036](0036-psram-for-network-and-planner-queue.md),
[ADR 0037](0037-main-board-resources-soaked.md)

## Context

With the whole page loading during an upload, core 0 was under its budget of 30% idle (#317). The
instruction cache is 16 KB, shared by the cores, and the code of the network pushes out that of the
other tasks. A pass of the state task took 17,800 cycles at rest and 35,400 with a page loading, for
the same work: the time goes to misses of the cache, served by the flash.

Measured on the built board on 2026-12-28, two `-bench` images with the same diagnostics, uploads of
2 MB at 150 KB/s, two with the page loading and two without on each image:

| Measured                                           | Flash    | PSRAM    |
| -------------------------------------------------- | -------- | -------- |
| Core 0 idle, upload and page, mean / lowest second | 33 / 4%  | 53 / 32% |
| Core 0 idle, upload alone, mean / lowest second    | 58 / 53% | 77 / 75% |
| Core 0 idle, page alone, no card, mean             | 31%      | 64%      |
| Longest answer to a call in the four uploads       | 212 ms   | 125 ms   |
| Internal RAM free, lowest since boot               | 64,004 B | 62,976 B |
| Start of `app_main` after a reset, five resets     | 253 ms   | 329 ms   |

In the runs with the page alone, the image in PSRAM served 84 files and the other 97.

## Decision

The code and the constants are copied from the flash to the PSRAM at boot and run from there
(`CONFIG_SPIRAM_FETCH_INSTRUCTIONS` and `CONFIG_SPIRAM_RODATA`). What an interrupt of the steps or of
the e-stop reaches stays in IRAM and internal RAM.

Not taken: a cache of 32 KB, or lwIP in IRAM, each about 15 KB of internal RAM that the budget does not
have; and a limit on the rate of the page, which hides the cost and does not lower it.

## Consequences

- Core 0 meets its budget with the page loading during an upload. Five stops from the browser under
  that load were answered in 3 to 43 ms, against a limit of 200 ms.
- The firmware starts 76 ms later, and the driver pins float for that much longer after a reset
  ([safety](../architecture/safety.md) §4).
- A fault of the PSRAM in use can corrupt code, and not data alone. It is not tested at boot
  (ADR 0036).
- About 1 MB of the 8 MB of PSRAM is taken.
- The rules on the flash stand: no write while the machine moves, and nothing that an interrupt
  reaches outside internal RAM. The IDF says that code in PSRAM runs on through a flash write; that was
  not measured and nothing relies on it.
