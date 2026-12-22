# Phase 4: Web interface

Status: IN PROGRESS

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
  of the web; `web::Bridge` crosses to the state task (#185). Built, and not yet run on a board.
- `tools/web_client.py` commands the board over that socket from the PC.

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

## Bugs found

- After a reset the first join fails with reason 208, the access point asking to come back later.
  With one attempt the board stayed off the network in 2 of 5 boots; the retry joins.
- The toolhead updater of `spikes/can-link` has another partition table and overwrites `config`:
  the configuration has to be written again after an update of the toolhead.

## Architecture changes (deltas applied to docs/architecture/)

- [storage](../architecture/storage.md): what the network writes to flash, and when; the radio
  calibration is in `nvs`, not in `phy_init`.
- [resources](../architecture/resources.md): Wi-Fi and lwIP allocate from the heap while they run.

## Carried forward

- Nothing of the WebSocket server ran on a board: the handshake, two clients, the e-stop, the
  restart, a lost network and the heap it takes (#185, #186, #187).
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
  of HTTP during motion, short segments and a job from storage are left to #176.
- A network that is off at boot and turned on later, and a wrong password, were not tried (#190).
