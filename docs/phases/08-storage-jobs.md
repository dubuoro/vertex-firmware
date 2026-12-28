# Phase 8: Storage and jobs

Status: DONE

## Scope

The SD card, the files of the card in Mainsail and the job run from a file: start, pause, resume,
cancel and the end on a failed read. The exit criteria are in [the plan](README.md). Resume after a
power cut (#298), the park of a paused job (#299) and the bed mesh were not part of the phase.

## Built

- The card is mounted at boot, in three tries, and the board runs without one (#292, #305).
- A job from a file of the card, from Mainsail or `SDCARD_PRINT_FILE`, with `M25`, `M24` and
  `CANCEL_PRINT` (#294, #295). A failed read ends it, stops the motion and clears the heaters (#297).
- State, progress and time of a job in Mainsail (#296).
- List, folders, upload, download, delete, rename, move and "upload and print" of the card. A change
  of the card during a job is refused (#293).
- The pictures and the estimated time of the slicer, read from the file when asked for (#300).
- WiFi, lwIP, the planner queue, the E parts and the objects of the web servers in PSRAM (#302, #311,
  [ADR 0036](../adr/0036-psram-for-network-and-planner-queue.md)).

## Measurements

Bench machine, 2026-12-27 and 28. Builds and conditions are in each issue.

| What                                                   | Result                                    | Source |
| ------------------------------------------------------ | ----------------------------------------- | ------ |
| Boots with a card, after a power cut                   | 20 of 20 mounted on the first try         | #292   |
| Boots with no card                                     | 5 of 5 reached `IDLE` with the web up     | #292   |
| Job from the web, browser closed, X and Y at the pins  | 290,190 and 292,711 steps each way, exact | #294   |
| Pause and resume from Mainsail, twice                  | 288,000 and 144,000 steps each way, exact | #295   |
| Cancel in motion                                       | job ended in about 0.1 s, targets 0       | #295   |
| Card pulled during a job, first failed read to the end | 16.4 s, about 4,200 bytes, targets 0      | #297   |
| Uploads of 2 MB held to 150 KB/s, a page loading       | 117 KB/s on average, 10 of 10, no reset   | #315   |

The homing of Y within 8 steps, a limit of #294 and #295, was not met: it varied by up to 70 steps
with no job between (#322). It was decided that this comes from the bench, which is still improvised,
and not to work on it. The cause was not measured.

### Soak (#170)

`-bench` images of `15f86e5` with a probe of the idle tasks, one job of 1,896 s from the card with
Mainsail connected, heaters off.

| Budget                               | Limit            | Measured                 |
| ------------------------------------ | ---------------- | ------------------------ |
| Internal RAM free, lowest since boot | at least 56 KB   | 67,472 B                 |
| Core 0 idle, each second             | at least 30%     | lowest 77.8%, mean 82.2% |
| Core 1, the fill                     | at most 30%      | at most 10%              |
| Core 1, the whole core               | at most 60%      | at most 17.3%            |
| Worst gap between fill interrupts    | at most 15.35 ms | 521 us                   |

- The two figures of core 1 are bounds: the longest fill, 51 us, in every 512 us buffer. The sum of
  fill time of `!fill` wraps every 17.9 s and is of no use over a soak.
- Not covered: 40,000 steps/s on three axes, a reload of the page during the job.

## Bugs found

- The end of a long queue of moves stopped and started at every block of 5 mm (#304, fixed).
- Internal RAM under the budget, twice (#302, #311, fixed).
- The task watchdog reset the board during an upload under web load (#312, #315, fixed).
- A card removed after boot was listed as empty (#323, fixed).
- Open: the card that does not mount until a power cut (#305), the noise of the bed input (#303),
  uploads that stall (#310), an upload with `Expect: 100-continue` answered 408 (#309), core 0 and the
  time of a stop with the whole page loading during an upload (#317).

## Architecture changes (deltas applied to docs/architecture/)

- `storage.md`: the card and its files.
- `resources.md`: the tasks of the card, PSRAM, the limits of the web and the soak.
- `gcode.md`, `state.md`: the commands and states of a job.
- `safety.md`: the end of a job on a failed read and the three readings of a bed fault
  ([ADR 0035](../adr/0035-bed-fault-three-samples.md)).
- `scope.md`: the card.
- [ADR 0037](../adr/0037-main-board-resources-soaked.md) supersedes ADR 0008.

## Carried forward

- Issues #298, #299, #303, #305, #309, #310, #317.
