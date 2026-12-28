# 0038. The code is read from PSRAM, the constants from the flash

Status: Accepted
Date: 2026-12-28
Related: #317, #310, #305, #315, [resources](../architecture/resources.md) §3.1,
[ADR 0014](0014-flash-write-gate.md), [ADR 0036](0036-psram-for-network-and-planner-queue.md),
[ADR 0037](0037-main-board-resources-soaked.md)

## Context

With the whole page loading during an upload, core 0 was under its budget of 30% idle (#317). The
instruction cache is 16 KB, shared by the cores, and the code of the network pushes out that of the
other tasks. A pass of the state task took 17,800 cycles at rest and 35,400 with a page loading, for
the same work: the time goes to misses of the cache, served by the flash.

Measured on the built board on 2026-12-28, `-bench` images with the same diagnostics, uploads of 2 MB
at 150 KB/s with the page loading. Core 0 idle is the mean and the lowest second:

| Condition                               | Code in flash     | Code in PSRAM          |
| --------------------------------------- | ----------------- | ---------------------- |
| Network with little loss                | 33%, 4% (8.8 MB)  | 42%, 34% (22 to 23 MB) |
| Network losing frames, four loaders     | 61%, 20% (0.9 MB) | 73%, 48% (1.9 MB)      |
| Start of `app_main` after a reset, five | 253 ms            | 314 ms                 |
| Internal RAM free, lowest since boot    | 63,488 B          | 63,104 B               |

In brackets, what the page took in the uploads of a run. In the first row the card did not answer in the
runs with the code in PSRAM (#305), so what was received was not written; an upload alone left core 0 78%
idle with the card out and 79 to 82% with it writing.

## Decision

The code is copied from the flash to the PSRAM at boot and runs from there
(`CONFIG_SPIRAM_FETCH_INSTRUCTIONS`). The constants stay in the flash. What an interrupt of the steps or
of the e-stop reaches stays in IRAM and internal RAM.

Not taken:

- The constants in PSRAM too (`CONFIG_SPIRAM_RODATA`). Core 0 is then 53% idle, 32% at the lowest. But with
  both options ESP-IDF 6.0.1 no longer turns the cache off for a flash write (`spi1_start` in
  `spi_flash_os_func_app.c` takes a mutex alone), and the files of `www` are read from the flash through the
  cache: a page loading during a save could be read wrong, and a browser keeps an asset for a year. It was
  found by reading the source and was not reproduced.
- A cache of 32 KB, or lwIP in IRAM: each takes about 15 KB of internal RAM that the budget does not have.
- A limit on the rate of the page: it hides the cost and does not lower it.

## Consequences

- Core 0 meets its budget with the page loading during an upload.
- The step stream is not made worse. The same job from the card, 277 s on X and Y with no heat, gave every
  step expected with the code in either place; the longest fill was 50 us in both, and the longest pass
  824 us against 988 us, one run each. 40,000 steps/s on three axes was not measured.
- Thirteen stops from the browser under that load, with the network losing frames: twelve were answered in
  7 to 138 ms and one in 1,045 ms, against a limit of 200 ms. In that one the board said `ESTOP` as late, so
  the request reached it late. A frame lost on the way from the PC fits; its retransmissions were recorded
  only in the eight stops that followed, which had none.
- A flash write suspends both cores as before, and the rules on it stand.
- The firmware starts 61 ms later, and the driver pins float for that much longer after a reset
  ([safety](../architecture/safety.md) §4).
- A fault of the PSRAM in use can corrupt code, and not data alone. It is not tested at boot
  (ADR 0036).
- `CONFIG_SPIRAM_RODATA` is not turned on while anything is read from the flash through the cache.
