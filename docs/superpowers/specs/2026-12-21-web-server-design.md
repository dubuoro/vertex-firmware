# Design: HTTP, WebSocket and Mainsail on the main board (#182, #184, #185, #186, #187)

## Intent

Show the machine and command it from a browser while it moves: status, homing, jog, console and
e-stop, with Mainsail served by the board. The interface is for the operator on the local network.

## Goals, non-goals and anti-goals

- Goals: the exit criteria of phase 4 in [the plan](../../phases/README.md).
- Non-goals: upload, print and job from the browser; heaters, extruder and fan; settings and
  updates; login; a change of the Wi-Fi network.
- Anti-goals: a second path of commands with its own refusals; a web request that delays the motion
  path or an e-stop; a page of another site that moves the machine.

## Constraints

`CLAUDE.md` rules 1 to 8: no heap after initialisation in the code of the project, nothing blocks
the motion path, no flash write during motion, vendor headers only under `targets/`. A Klipper or
Moonraker concept lives in `web` (scope §3).

## Approaches

1. A portable `lib/web` that translates Moonraker and hands each command over as the line that the
   serial console would send; only the sockets are board code.
2. `web` calls the machine through a typed interface: richer answers, and a second path of commands.
3. Everything in the platform code, as in the spike: fastest, not testable on a host.

It was decided on 2026-12-21 to take approach 1, and that the serial console and the browser both
command the machine.

## Design

### Commands of two sources

- `app::MainBoard` takes two consoles, the serial one and the one of the web, and answers each line
  on the console it came from. A line that waits keeps the console that is owed its answer.
- While a line waits, a line from either console is answered `!! busy`, except those that stop or
  restart the motion, as today.
- The distance mode (`G90`, `G91`) and the feed rate belong to the console: a jog of the browser
  does not change what the next line of the serial means.
- `SAVE_GCODE_STATE` and `RESTORE_GCODE_STATE` save and restore those two, one slot per console.
- Lines that answer no command go to both consoles.

### The layer `web`

- `web` owns `IMachine`: read a snapshot, submit a line, take the answer of the last line, stop. The
  composition root implements it.
- A session takes the text of one WebSocket message and writes the answers and notifications into
  fixed buffers. It knows no socket.
- Methods: the 17 of connection and state of `spikes/moonraker-subset`, `printer.gcode.script`,
  `printer.emergency_stop`, `printer.firmware_restart` and `printer.restart`; a batch is answered as
  a batch; any other method is answered with an error.
- A script is run line by line, the next after the answer of the one before. The first error ends
  it, and its text goes as `notify_gcode_response` and as the error of the call. A state saved by
  the script is restored also then.
- Status is pushed once a second to a subscribed client, with the state mapping of state §7. The
  position is the commanded one. Heaters are listed as absent, the fan and the print as idle.

### The board

- Two servers of ESP-IDF on core 0: the files of Mainsail on port 80, the API and the WebSocket on
  port 7125, so that a page load does not hold a command. A fixed number of clients on each.
- The e-stop does not wait in the line queue: `printer.emergency_stop`, and a script with `M112`,
  trip the latch and abort the step stream from the server task, with the reason of the console.
- A line crosses to the state task through a queue of one producer and one consumer; the snapshot
  crosses back without a lock that the state task could wait on.
- A WebSocket is accepted only when its `Origin`, if it sends one, is the address of the board.
  A message over the size of the buffer closes the connection.
- A closed client or a lost network drops what was not yet handed over; a move already accepted
  goes on (#187).

## Deliveries

1. `lib/web` and the two consoles in `app`, with host tests (#182).
2. The servers on the board: status, jog, console and e-stop (#185, #186, #187), tried with a small
   client on the PC.
3. The `www` partition and Mainsail (#184): the index and packing of ADR 0011, loaded from the PC.

Each delivery has its own plan. The first starts after this design is approved.

## Calls made, open to change

- JSON is read with `jsmn` (MIT, one header, no allocation), copied into `lib/web`; the answers are
  written with bounded formatting. A hand-written reader at a network boundary was not preferred.
- Port 80 and port 7125, the origin check and the modes per console are proposals of this design.
- `M84` and the other commands that the firmware does not have are refused as they are today.
