# Resources

How the main board's two cores, internal RAM, DMA channels and interrupts are shared between the
step stream and everything else. This document is the design as it is now; the reasoning and the
measurements are in [ADR 0037](../adr/0037-main-board-resources-soaked.md), the
[phase 8 report](../phases/08-storage-jobs.md) and the [phase 0 report](../phases/00-spikes.md)
(experiment 8 of #22). Every figure is of one run.

## 1. Cores

- **Core 1 runs the print path**: the fill of the step ring in the GDMA end-of-buffer interrupt, the
  task that reads the SD card ahead of a job (priority 5, 4 KB kept in internal RAM), the planner,
  and the task that sends the `ESTOP` of a halted state task (link §4).
- The lines of a job are parsed by the state task, on core 0, as those of a console are.
- The planner and the preparation of the parts run in one task on core 1, the motion task: priority
  `configMAX_PRIORITIES - 2`, a stack of 4,096 B, woken every 1 ms tick. It prepares up to 64
  parts and up to 32 ms ahead of the buffer being written, and the fill reads them with integers
  only. Its state and the prepared parts take 47,768 B of internal RAM, from the linker map; the
  queue of the planner and the E parts, 146,880 B, are in PSRAM (§3.2). The list of the E parts holds
  312: the 56 of a stream whose sink takes nothing, and a brake over all that the planner holds.
- **Core 0 runs the network and the rest**: WiFi, lwIP, the HTTP and WebSocket server,
  and the CAN node (TWAI). WiFi and lwIP allocate from the heap while they run; rule 5 of
  `CLAUDE.md` holds for the code of the project, not for theirs.
- The state task runs at priority `configMAX_PRIORITIES - 1`, above the tasks of WiFi and lwIP, so
  that traffic does not delay it past the 100 ms after which the motion task cuts the outputs
  ([ADR 0021](../adr/0021-state-task-priority.md)).
- The WebSocket server is `esp_http_server`: one task on core 0, at priority 1,
  with a stack of 8,192 B and six sockets, woken every 20 ms to carry the session on. The state task hands it a snapshot every 10 ms, and at
  once after an answer or a change of the job. A client
  that does not take a message within 100 ms is closed. Its sockets have `TCP_NODELAY`, and the TCP
  timer of lwIP is 50 ms, so that a lost frame is sent again after about 0.3 s, doubled at each
  loss that follows (#310). It
  allocates from the heap while it runs, as WiFi and lwIP do.
- What the web asks of the card, file calls, uploads and downloads, is done by one task on core 1, at
  priority 4, below the reader of a job, with a stack of 6,144 B and a write buffer of 4 KB in
  internal RAM ([storage](storage.md) §8). The file calls that wait, up to 64, are in PSRAM.
- A second `esp_http_server` on port 80 serves the files of `www`, mapped and read through the
  cache: core 0, the same priority, four sockets. A client that is slow to take a file holds only
  this server. lwIP has 20 sockets: those of the two servers, three more that each takes for itself, and four to
  spare.
- The fill takes 9.8% of core 1 over moves of 800 mm at 40,000 steps/s on three axes, and at most
  97 us for a 512 us buffer. The tasks on core 1 take about 37% under the load of experiment 8, so
  the whole core is about 47%, an estimate: the run-time statistics do not separate interrupt time.

## 2. Interrupts

| Core | Interrupt                                                  | Level |
| ---- | ---------------------------------------------------------- | ----- |
| 1    | `DMA_OUT_CH0` (the ring), PCNT, GPTimer (halt notifier)    | 1     |
| 1    | The e-stop interrupt (GPTimer, allocated cache-safe)       | 2     |
| 0    | TWAI, SPI2 (SD), UART1 (TMC), RMT, AES, system timers, WDT | 1     |
| 0    | GPIO (the end stops, allocated cache-safe)                 | 1     |

The e-stop interrupt is one level above the fill, so that its delay does not follow the length of
the fill. At level 1 on core 1 the delay is up to the length of the fill; at level 2 or 3 the
alarms between 20 and 50 us fall from 1,359 to 32 or fewer in 22,700 and the mean from 4.1 to
1.7 us. The longest was 57.9 us at levels 2 and 3 on both cores. Added to the 4.2 us of the abort and
the 2.6 us to the last STEP edge, the request to the last edge is at most about 65 us, a sum of
separate measurements. 18 interrupts are free, and 3 of the 5 AHB DMA channels.

## 3. Budgets

| Resource                             | Budget                               | Measured, job of 1,896 s from the card |
| ------------------------------------ | ------------------------------------ | -------------------------------------- |
| Internal RAM free, lowest since boot | at least 56 KB                       | 67,472 B                               |
| Core 0 idle                          | at least 30%                         | at least 77.8% in every second         |
| Core 1, the fill                     | at most 30%                          | at most 10%                            |
| Core 1, the whole core               | at most 60%                          | at most 17.3%                          |
| Worst gap between fill interrupts    | at most half of the lookahead, 15 ms | 521 us                                 |
| Upload                               | at most 150 KB/s                     | 117 KB/s, 10 files of 2 MB, no job     |

The job ran X and Y at the speeds of a sliced file, with Mainsail connected. The two figures of core 1
are bounds, from the longest fill, 51 us, in every 512 us buffer.

With the correction of a [bed mesh](bed-mesh.md) of 4x4 points, in a job of 276 s from the card: 62,000 B of
internal RAM, core 0 at least 86.1% idle in every second, 1.5% of core 1 for the fill, 72 us at the longest,
under 6% for the whole core in its worst second, and a gap of 518 us. Here the fill is the mean of 12 s, not a bound.

The largest free block is 31 KB and is not covered by the RAM budget. The ring and its descriptors
take about 65 KB of internal RAM. An upload held to 150 KB/s leaves core 0 at
least 78% idle. With the whole page of Mainsail loading it is 42%, its lowest second 34%, with the card not
answering, and 73% and 48% with the card and a network that lost frames
([ADR 0038](../adr/0038-code-read-from-psram.md)). The
card task takes 48% of core 1 at 150 KB/s and 67% at 300 KB/s.

The figures of core 0 in this paragraph and the next are of the code read from the flash (§3.1), and
were not measured again. A download at the same limit (1 MB, 144 KB/s) leaves core 0 71% idle, 59% with a job of dwells, and
32% with the scripts of Mainsail loading, whose lowest second is 19%. A job of dwells that reads the
card at about 32 KB/s takes the same 11 s with a download and without one. The stack of the card
task has 1,532 B never used after transfers, moves and the delete of a folder during a download.

Pictures count as 15 KB each at the least in the same limit, 10 a second. Asked for without a pause they
leave core 0 66% idle alone, and 17 to 27% with the scripts of Mainsail loading, which alone leave 29 to
43%: under the budget, as a download is (19%). Without that count core 0 had nothing left and the
watchdog reset the board. Reading what the slicer wrote in the 146 files of a card takes about 20 s
after a boot.

### 3.1 The build

The image is built with the 16 KB instruction cache and lwIP out of IRAM, `CONFIG_COMPILER_OPTIMIZATION_PERF`
and the task watchdog on the idle tasks of both cores, with panic. Putting lwIP in IRAM gives about 10
points of core 0 and costs about 15 KB; a cache of 32 KB costs about 16 KB, which the RAM budget does
not have.

The code is copied from the flash to the PSRAM at boot and run from there
([ADR 0038](../adr/0038-code-read-from-psram.md)). Both cores share the instruction cache, and the code
of the network pushes out that of the state and motion tasks, so the time of a miss is paid at every
pass; it is shorter from the PSRAM. Core 0 is 90% idle at rest, and 85% with the code in the flash. The copy
delays the start of the firmware by 61 ms. The constants stay in the flash: with them in PSRAM too, a flash
write would not turn the cache off, and the files of the page are read through it.

The flash is read in QIO at 80 MHz: by the copy at boot, for the constants and for the files of the page.

### 3.2 PSRAM

The module has 8 MB of octal PSRAM. It holds the code (§3.1), what WiFi and lwIP allocate, which try it first, and
the queue of the planner and the E parts, and the buffers of the files of the web (32 KB of answer and 8 KB of
upload), the catalog of the card, 176 KB, and three buffers of 32 KB for the settings, at boot. The object of the
WebSocket server, with its answer and its message, and the stacks of the two `esp_http_server` tasks, 8,192 and 4,096
B, are there too: neither task writes the flash. The stack and the write buffer of the card task stay internal, since
the SD driver gives both to DMA and would copy them through internal RAM taken from the heap at each command. The
project's `malloc` stays internal, but for the copies of the requests that the web server hands to the card task. The
SPI master of the SD card is not in IRAM, and the WiFi buffers, internal, are pinned at 10 static RX, 6 static TX and
an RX block ack window of 6 ([ADR 0036](../adr/0036-psram-for-network-and-planner-queue.md)).

The internal RAM free, lowest since boot, is 58,996 B over page loads, uploads and downloads of 1 MB,
five or six pictures at once and a job of dwells from the web, with the card mounted, on a build with
diagnostics that take RAM of their own.

## 4. Rules

- A call that walks the task list (`uxTaskGetSystemState`, the run-time statistics) is not made while
  the machine moves: a snapshot delayed the fill interrupt by 1.5 ms and cost a buffer of lookahead.
- Everything reachable from the step interrupts, the e-stop included, is in IRAM and internal RAM
  ([conventions](conventions.md) §6). Nothing of it is in PSRAM.

## 5. Not decided

- Task priorities and stack sizes other than those of the motion task: this document fixes the core
  of each piece of work and the budgets, and the priorities wait for the tasks of the product.
- The source of the 57 us tail of the e-stop delay, and what an abort at a higher level does to a
  fill it interrupts.
- 80,000 steps/s and above with the print path on core 1, a soak with the parser as a task of its own
  and the statistics off, a direct measurement of the whole of core 1, and the real planner and
  generator in place of the stand-in ([motion](../adr/0007-motion-architecture.md), #20).
- The TMC drivers that stayed silent after a watchdog reset until VM was cycled, and the TMC read
  errors of about 0.08%: neither has a cause.
