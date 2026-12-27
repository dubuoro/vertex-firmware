# 0036. The network and the planner queue take PSRAM

Status: Accepted
Date: 2026-12-26
Related: #302, #311, #300, [resources](../architecture/resources.md) §3, [ADR 0008](0008-main-board-resources.md)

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
- Added on 2026-12-27 (#311): the object of the WebSocket server, 9,384 B, and the stacks of the two
  web servers, 8,192 and 4,096 B, are in PSRAM. With the files of the card served to the web, the
  lowest free fell to 44,312 B. The stack and the write buffer of the card task stay internal: the SD
  driver gives both to DMA, and would take internal RAM from the heap at each command. Measured on the
  bench over the same runs of page loads, uploads, a job of dwells and e-stops: 43,492 B at the lowest
  before and 65,128 B after.
- Added on 2026-12-27 (#300): the copies that the web server makes of the requests it hands to the card
  task, up to six with the pictures of a list, are in PSRAM. The server takes them with `malloc`, so
  PSRAM is allowed to `malloc` for blocks over 128 B while a copy is made. A block that another task
  takes in that time may go there too; small ones, locks among them, stay internal. With a page, a
  download and five pictures at once the lowest free was 53,520 B before and 58,864 B after.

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
- The e-stop of the browser is read by a task whose stack is reached through the data cache. From the
  request to the answer, during an upload and a page load, it took 89 to 248 ms in four stops, against
  54 to 219 ms in three with the stack in internal RAM; both runs had the stalls of #310. Twenty erases
  of a flash sector, 28 to 33 ms each where timed, under a page load and an upload, gave no reset, and
  each call after one was answered within 153 ms.
- In the runs with no stall, core 0 was 58 to 60% idle in an upload on both images. With a page load
  too it was 26 to 27% before and 19% after, in one run that served more pages; both are under the 30%
  of resources §3.
- Nothing an interrupt or a cache-off window reads can go where the queue is.
- Readings of the bed input past the fault limit were seen more often on the PSRAM image, one run
  of each; the source is not known (#303).
