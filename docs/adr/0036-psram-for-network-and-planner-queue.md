# 0036. The network and the planner queue take PSRAM

Status: Accepted
Date: 2026-12-26
Related: #302, [resources](../architecture/resources.md) §3, [ADR 0008](0008-main-board-resources.md)

## Context

The budget is 56 KB of internal RAM free, the lowest since boot. Measured on the built board on
2026-12-26, `-bench` images, card mounted: `main` idled at 39,404 to 41,004 B, under the budget
before the job from the SD card, and the branch of that job at 9,068 B, and 908 B under web load,
where the web server failed. The module has 8 MB of octal PSRAM, not used until then.

## Decision

- WiFi and lwIP try PSRAM first (`CONFIG_SPIRAM_TRY_ALLOCATE_WIFI_LWIP`). The project's `malloc`
  stays internal: PSRAM is asked for by capability.
- The queue of the planner and the E parts are given to `Motion` by its caller, and the main board
  allocates them in PSRAM at boot. The motion task reads and writes them; the fill interrupt does
  not.
- The SPI master runs from flash, as the card is not read during a flash write.
- The memory test of the PSRAM at boot is off (`CONFIG_SPIRAM_MEMTEST=n`): the driver pins float
  until the firmware takes them, 699 to 751 ms after a reset with the test and 286 to 333 ms without
  it. A faulty PSRAM is then not found at boot.
- The WiFi buffers are pinned: with PSRAM the IDF raises them, and they stay internal.

Measured alternatives, idle and under 20 `GET /` a second with one WebSocket client:

| Image                                  | Idle     | Under load |
| -------------------------------------- | -------- | ---------- |
| SPI master in flash only               | 16,608 B | 3,860 B    |
| and WiFi and lwIP in PSRAM             | 14,872 B | 14,656 B   |
| and the queue and the E parts in PSRAM | 64,544 B | 64,460 B   |

Lowering the budget was not taken: what is still to be added, input shaping among it, needs RAM.

## Consequences

- The planner reaches its queue through the data cache. With it, moves of up to 400 mm/s and
  circles of 0.5 mm segments at 150 mm/s ran with the longest pass of the motion task at 1.4 ms
  or less and the longest fill at 41 us. 40,000 steps/s was not measured again.
- The motion path allocates once, at boot. A board without working PSRAM does not start: the IDF
  aborts before `app_main`, with the driver pins not yet configured.
- Nothing an interrupt or a cache-off window reads can go where the queue is.
- Readings of the bed input past the fault limit were seen more often on the PSRAM image, one run
  of each; the source is not known (#303).
