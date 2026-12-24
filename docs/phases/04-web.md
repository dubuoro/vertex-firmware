# Phase 4: Web interface

Status: DONE

## Scope

HTTP and WebSocket on the main board: status, jog and command console from Mainsail, with motion
running. Running a file from the browser is not part of the phase. The exit criteria are in
[the plan](README.md).

## Built

- The main board joins a Wi-Fi network at boot, with credentials from a header that git ignores;
  an image built without it starts no network (#183, PR #191).
- A join that failed, or a network that went away, is tried again every 5 s; the console prints
  `net <address>`, `net join failed` or `net lost`, with the reason code (#190).
- ESP-IDF stores neither the Wi-Fi settings nor the DHCP address, and `tools/check_sdkconfig.py`
  fails if either is turned on (#117).
- A boot reset while the radio starts is followed by one that starts no network.
- `!counters` of the bench image prints the flash writes that pass, with the time of the last one,
  beside the refused ones.
- The main board takes command lines from two consoles, the serial one and the one of the web, each
  with its own distance mode and feed (#182).
- `lib/web` answers the Moonraker subset of Mainsail over those lines, tested on the host (#182).
  JSON is read with `jsmn`.
- The main-board image serves it on a WebSocket, port 7125, to two clients that share the console
  of the web; `web::Bridge` crosses to the state task (#185).
- `tools/web_client.py` commands the board over that socket from the PC.
- The board serves Mainsail on port 80 from the `www` partition, whose image `tools/pack_www.py`
  makes from the release zip (#184). The v2.20.0 release is 190 files and an image of 3,195,519
  bytes, 76% of the partition.

## Status of the exit criteria

| Criterion                                              | Where          | State                                                 |
| ------------------------------------------------------ | -------------- | ----------------------------------------------------- |
| No flash write during motion with the network up       | bench          | holds (#117): none after the boot                     |
| Every API call has a test, with refusals               | host           | holds (#182)                                          |
| Wi-Fi joins, credentials out of the repository         | bench          | holds (#183); the first join of a boot can fail, #202 |
| Mainsail connects and shows the state and position     | bench          | holds (#184)                                          |
| Home, jog and console from the browser, with refusals  | host and bench | holds (#185)                                          |
| E-stop from the browser within the limit, also in load | bench          | holds (#186): limit of 200 ms                         |
| Loss of Wi-Fi or a closed browser stops no move        | bench          | holds (#187); a loss by the router was not tried      |
| Margin of 4 ms with the network and a streamed job     | bench          | holds (#176): 2.2 ms at most                          |

## Measurements

All on 2026-12-21, main board `-bench` images of the branch of PR #191, at commit `f6fca47`
(build `0x73EDE1E3`) unless another is named.

| Value                                    | Result                | Conditions                                        |
| ---------------------------------------- | --------------------- | ------------------------------------------------- |
| Flash writes over 30 min of motion       | none after the boot   | 78 loops of long moves on X, Y and Z, serial feed |
| Flash writes refused                     | 0                     | the same run and every boot read                  |
| Longest gap of the motion task           | 2.006 ms              | the same run; the margin of ADR 0018 is 4 ms      |
| Boots with a flash write                 | 1 of 25, 17 writes    | resets with no motion; ended at 65 ms             |
| Boots that joined, build `0xF93804D3`    | 22 of 22              | first attempt refused with reason 208             |
| Boots with an address within 22 s        | 22 of 24              | the other two were not read later                 |
| Time from a reset to the address         | about 15 s            | about 2 s on the first boot after a flash         |
| Image, without and with the network      | 12% and 30% of a slot | build of 2026-12-21, `esp32s3`                    |
| Static internal RAM, without and with it | 43% and 50%           | the same                                          |

The boot of the soak made 26 writes, ended by 113 ms. Nothing was written after it.

### The WebSocket server on the board

Run on 2026-12-21 with both boards on the `-bench` images of `ab1a696` (build `0x6E65CCAA`), from
`tools/web_client.py` on the PC. The motion was confirmed by eye; positions are the commanded ones.

| Value                             | Result                                | Conditions                         |
| --------------------------------- | ------------------------------------- | ---------------------------------- |
| Two clients at once               | both answered                         | `server.info`                      |
| A third client                    | taken, the oldest closed              | the same                           |
| An `Origin` of another site       | refused                               | that of the board is accepted      |
| Request to answer, 30 in a row    | median 57 ms, worst 63 ms             | `server.info`, idle, Wi-Fi         |
| `G28` of the three axes           | answered in 7.4 s, `xyz` homed        | one run, with `M400`               |
| Jog of X and Y by 100 mm, Z by 20 | each answered `ok`, position as asked | 50 mm/s for X and Y, 10 mm/s for Z |
| `G1 X500`                         | `!! travel`, position unchanged       | X at 100                           |

### E-stop over the WebSocket

The same images, 2026-12-21: five stops of a move to X150 Y150 Z60 at 30 mm/s, 2 s after it was
sent, with `STEP` of X, Y and Z and `DRIVER_ENABLE` on a logic analyser at 4 MHz. The limit of
200 ms was written in #186 first. The time is from the request to the answer on the PC, over
Wi-Fi; the outputs are cut before the answer is sent, so it bounds the time to the last pulse.

| Value                               | Result                    | Conditions          |
| ----------------------------------- | ------------------------- | ------------------- |
| Request to answer                   | 46.8 to 62.9 ms           | five stops, no load |
| Last `STEP` to `DRIVER_ENABLE` high | 49 to 283 us after it     | the same            |
| `STEP` edges after `DRIVER_ENABLE`  | none                      | the same            |
| `printer.firmware_restart` after it | back `ready`, `M999` `ok` | five times          |

In the first capture `STEP` of Z has 78 edges fewer than twice that of X, in gaps of up to 15 ms
about 0.3 s after the start, while X is regular. To settle it, five whole moves to the same point
were captured with no stop: X and Y had 12,000 edges in each, and Z had 24,000 in four and 24,002
in one, where the two extra are pulses of 0.25 us, one sample, and the pulses of the firmware are
2 us or more. A contact of the analyser channel of Z is the likely cause of both, and is not
confirmed.

### A client closed in the middle of a move

The same images and analyser, at 2 MHz, 2026-12-21: a script that saves the modes, sets `G91`,
moves X150 Y150 Z60 at 5 mm/s, waits with `M400` and restores, with the client closed 2 s into the
move.

| Value                           | Result                         |
| ------------------------------- | ------------------------------ |
| `STEP` edges of X, Y and Z      | 12,000, 12,000 and 24,000: all |
| Serial console during the move  | answers, `!! busy` to `M114`   |
| A second client during the move | the same                       |
| The modes after the move        | absolute again                 |
| Resets                          | none after the one of the open |

`!! busy` is the answer of any line while another waits, here the `M400` that the closed client
left.

### Mainsail served by the board

The main board on a `-bench` image of `e980957`, the toolhead on one of `ab1a696`, 2026-12-21, no
motion. The top state was `ERROR` from the boot, as expected of two boards on different builds.

| Value                                  | Result                | Conditions                        |
| -------------------------------------- | --------------------- | --------------------------------- |
| The files of the image, four at a time | 190 of 190, CRC equal | twice, 5.8 and 5.7 s, from the PC |
| Lowest free internal heap              | 95,164 B, then 69,192 | before and after the two loads    |
| Mainsail in Chrome                     | loads and connects    | `M115` answered in its console    |

A missing asset is answered 404, and the server logs `error calling setsockopt : 22` once.

With the toolhead on an image of `e980957` as well, sent by the path of #24, and the same
configuration written back, the board is `ready` and the page shows the panels of the toolhead, the
machine and the console, with no error in the console of the browser.

### E-stop from the page and during a load

Both boards on `-bench` images of `e980957`, 2026-12-21, the analyser at 2 MHz, the limit of
200 ms written in #186 first. During a load, the 190 files of port 80 were fetched by the PC, four
at a time, and the stop was sent with 60 of them received, in a move at 30 mm/s. From the page, the
move at 10 mm/s was typed in the console and stopped with the button of Mainsail; the time is taken
in the page, from the send of the request to its answer.

| Value                               | Result                | Conditions                   |
| ----------------------------------- | --------------------- | ---------------------------- |
| Request to answer during a load     | 57.9 to 88.3 ms       | five stops, from the PC      |
| Click to the send of the request    | 0.3 to 1.3 ms         | three stops of the page      |
| Request to answer from the page     | 13 to 54 ms           | the same                     |
| Last `STEP` to `DRIVER_ENABLE` high | 37 to 767 us after it | the eight stops              |
| `STEP` edges after `DRIVER_ENABLE`  | none                  | the eight stops              |
| `Firmware Restart` of the page      | back `ready`          | the page recovers on its own |

Home all and a jog of each axis from the page were run first: the board reported X 10, Y 10 and
Z 25.

The device view of OrcaSlicer shows the page served by the board.

The page and `M114` of the serial console gave the same position before and after a jog of +10 mm
on X and on Y, after a homing from the page: 0, 0, 0 and then 10, 10, 0, on both boards at
`072a821`, 2026-12-22. The page showed `Standby` and the console `IDLE` (#184).

### A move past a limit, and a move during a load

Both boards on `-bench` images of `072a821`, 2026-12-22. A jog of -10 mm on X from the page, at
zero, was refused: the console showed `travel` and the position stayed (#185).

A move to X150 Y150 Z60 at 30 mm/s, with the page reloaded and the files of port 80 fetched by the
PC, was stopped by the board, latch reason `Watchdog`: see the bug below. The lowest free internal
heap was 59,360 B, against the 56 KB of resources §3.

### A page load during motion, with the state task above the network

Both boards on `-bench` images of `283103f`, 2026-12-22, with Mainsail open in a browser. Five
round trips between X10 Y10 Z10 and X150 Y150 Z60 at 30 mm/s, while the PC fetched 2,850 files of
port 80: every move reached its target and the latch stayed clear (#200). An e-stop sent over the
WebSocket during a further move and load was answered in 126 ms, the connection included, and the
page showed the shutdown. The stop at the pins was not measured. The lowest free internal heap was
60,536 B.

### Host tests of the API calls

2026-12-22: every call that `lib/web` answers has a host test (#182). The refusals that had none,
or whose message was not checked, now have it: a request with no method, a restart during motion,
a script in a batch, a missing script and a line too long. `pio test -e native-test`: 384 passed,
1 skipped. The handlers in `targets/esp32s3`, such as the check of `Origin` and the 404 of port 80,
have no host test; `originAllowed` and `web::Files`, which they call, do.

### The motion task with the network loaded and a job streamed

2026-12-22, both boards on `-bench` images of `283103f`, Mainsail open in a browser, the 190 files
of port 80 fetched in a loop, four at a time, while a file was sent over the serial console (#176).
The limit of 3.6 ms was written in #176 first: in `test_motion` a pass that late survives, and one
4.1 ms late starves the stream. STEP and DIR at the pins, against the host reference.

| Value                          | 800 one-step segments | Sliced cone of phase 3 |
| ------------------------------ | --------------------- | ---------------------- |
| Lines and time to send them    | 1,201 in 1.4 s        | 20,499 in 802.5 s      |
| Longest gap of the motion task | 2.15 ms               | 2.20 ms                |
| Longest gap of the state task  | 4.1 ms                | 4.6 ms                 |
| Step counts of X, Y and Z      | difference 0          | difference 0           |
| Files fetched during the job   | 190 of 190            | 17,290 of 17,290       |
| Lowest free internal heap      | 67,180 B              | 60,920 B               |

- The margin of ADR 0018 holds, and the feed needs no further bound. No line was refused, the latch
  stayed clear and no flash write was made.
- The capture of the cone is at 4 MHz. One at 8 MHz lost samples after 190 s, with the PC also making
  the load, and its counts were not used.
- The analyser channel of E was on `DRIVER_ENABLE`, and its one edge is the drivers being released at
  the end of the job.

### The network lost in the middle of a move

2026-12-22, both boards on `-bench` images of `1dbb8bb`: the move of 44 s of the closed client, sent
over the WebSocket, with `!wifi drop` typed on the serial console 2 s into it (#187). The command,
added for this, makes the board leave the network; the retry of #190 brings it back. A network that
goes away on the side of the router was not tried.

| Value                          | Result                                           |
| ------------------------------ | ------------------------------------------------ |
| `STEP` edges of X, Y and Z     | 12,000, 12,000 and 24,000: all                   |
| Out of the network             | 6.4 s, `net lost, reason 8` and then the address |
| Serial console in the outage   | answers, `!! busy` to `M114`                     |
| A new client after the rejoin  | answered, `!! busy` while the move runs          |
| The connection open before it  | no answer to its script, and no close seen       |
| The modes after the move       | absolute again                                   |
| Latch, flash writes and resets | clear, none and none                             |

The move does not need the client that sent it, and that client has to connect again: its answer is
lost. Where it is lost was not investigated. Its place is not stuck, since a new client takes that of
the oldest, and three connections in a row were answered.

## Bugs found

- After a reset the first join fails with reason 208, the access point asking to come back later.
  With one attempt the board stayed off the network in 2 of 5 boots; the retry joins.
- The toolhead updater of `spikes/can-link` has another partition table and overwrites `config`:
  the configuration has to be written again after an update of the toolhead.

- A stop from the web that lands inside a pass of the state task answers the line that waits
  `!! rejected` instead of `!! estop`: seen in one of five. The latch is looked at before the
  held line is retried, and the retry refused it. The line is now left for the next pass, which
  answers it as stopped (#195, host test; not run on the board).
- The page was not told of a shutdown: its panels changed only when loaded again. The board now
  sends `notify_klippy_shutdown` and `notify_klippy_ready` (#196). On both boards at `072a821` the
  shutdown panel showed without loading the page again, after a stop at rest.
- A page load during a move stopped it: the 100 ms watchdog over the state task (#200). The tasks
  of the network, above it on core 0, delayed its passes by up to 110 ms with the machine at rest
  (61% of the late passes in `tcpip`, 37% in `wifi`). The state task now runs above them
  ([ADR 0021](../adr/0021-state-task-priority.md)), and the same load no longer stops a move.

## Architecture changes (deltas applied to docs/architecture/)

- [storage](../architecture/storage.md): what the network writes to flash, and when; the radio
  calibration is in `nvs`, not in `phy_init`.
- [resources](../architecture/resources.md): Wi-Fi and lwIP allocate from the heap while they run.

## Carried forward

- Not run on a board: a network that goes away on the side of the router (#187).
- A client whose connection was open when the board left the network gets no answer to its script.
- The view of OrcaSlicer takes one of the two places of the WebSocket, so with a tab of a browser a
  script of the PC has none left.
- The time of a request, about 55 ms on the local network, is not explained. The answer is sent as
  a header and a payload, and the delayed acknowledgement of TCP is a suspect, not measured.
- A third client takes the place of the oldest, so three views that reconnect by themselves keep
  taking one another's place, and a script of the one that loses it stops there.
- An answer of the web console that does not fit the queue of 16 is dropped, counted and printed as
  `web answers lost`; a script may then wait until a restart (#185).
- An `id` of 48 characters or more is answered as `null`, and a script with one is not answered; a
  message of more than 128 JSON values is refused, without a look for a stop in it. What Mainsail sends is not measured (#184).
- An error that answers no line, such as a lost driver, can leave the answer of the line under way
  to be taken for one of the next script.
- A restore of the modes that the board refuses is not tried again. It takes a homing started from
  the serial console at that moment.
- A second script while one is under way, such as a quick second jog, is refused as busy (#185).
- Which component writes on the boots that show writes is not confirmed.
- The soak had little network traffic after its first 80 s, and no step count at the pins. Traffic
  of HTTP during motion and short segments were measured later (#176); a job from storage was not.
- Run after the phase (#190), 2026-12-23, `-bench` images, a second access point: off at boot, one
  `net join failed, reason 201` and the board in `IDLE`; turned on later, `net 192.168.0.100` with no
  reset. With a wrong password, one `net join failed, reason 15`, the board in `IDLE` and answering.
- The first join after a reset can fail with reason 208, and the web side waits for the retry: #202
  is open.
