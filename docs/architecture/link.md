# Link

The messages the two boards exchange apart from the extruder stream ([extrusion](extrusion.md)),
and how a board treats them. This document is the design as it is now; the reasoning is in
[ADR 0013](../adr/0013-link-messages.md). The types are in `lib/proto/include/vertex/proto/Messages.hpp`.

## 1. Messages

Classic CAN 2.0B frames with 11-bit identifiers ([hardware](hardware.md) §1.3). One identifier for
each message and each direction, in order of arbitration priority: a lower value wins the bus. A
frame whose identifier is known but whose length is not the message's is ignored.

| Identifier | Message            | From     | Length | Payload                                                                                                                 |
| ---------- | ------------------ | -------- | ------ | ----------------------------------------------------------------------------------------------------------------------- |
| `0x001`    | `ESTOP`            | either   | 1      | The reason, one byte of `EstopReason`                                                                                   |
| `0x002`    | `RESET`            | main     | 0      | None                                                                                                                    |
| `0x003`    | `SYNC`             | main     | 5      | Low 32 bits of the main board time, ticks, and a sequence number                                                        |
| `0x004`    | `FOLLOW_UP`        | main     | 5      | The main board tick at the transmit-done of the `SYNC` of the sequence number that follows it                           |
| `0x00F`    | `MAIN_BOOT`        | main     | 0      | None                                                                                                                    |
| `0x010`    | `HELLO_MAIN`       | main     | 4      | The identifier of the firmware build                                                                                    |
| `0x011`    | `HELLO_TOOLHEAD`   | toolhead | 5      | The identifier of the firmware build, the state of the toolhead (one byte of `TopState`; bit 7: the time map is locked) |
| `0x012`    | `DRIVER`           | main     | 5      | Run and hold current of the extruder driver, mA RMS; bit 0 of the last byte: the drivers are enabled                    |
| `0x013`    | `FAN`              | main     | 4      | Part cooler: duty and minimum duty, of 255, one byte each; kick time, ms                                                |
| `0x014`    | `HEAT`             | main     | 8      | Hotend: target in °C, one byte, 0 is off; Kp, Ki and Kd, two bytes each, in steps of 1/64; bit 0: calibrate at it       |
| `0x015`    | `TEMP`             | toolhead | 3      | Hotend: temperature, two bytes, in steps of 0.1 °C, signed; heater duty, of 255                                         |
| `0x016`    | `PID_RESULT`       | toolhead | 6      | Hotend: Kp, Ki and Kd of a calibration, two bytes each, in steps of 1/64                                                |
| `0x020`    | `TOOLHEAD_DROPPED` | toolhead | 4      | Frames the receive ring of the toolhead refused since boot (§3)                                                         |
| `0x3F0`    | `BOOT_REQUEST`     | main     | 1      | The byte `0x02`: enter the bootloader ([update](update.md) §2)                                                          |

`0x3F0` is also the admin identifier of Katapult and carries, in the bench images alone, the bench
commands to the toolhead, three bytes long ([conventions](conventions.md) §9). While the main board
updates the toolhead, the two also exchange the frames of Katapult ([update](update.md) §3) and no
message of this table but `BOOT_REQUEST` and `ESTOP`.

Integers are little-endian. The extruder stream has identifiers of its own, below `SYNC`
and `FOLLOW_UP`: `0x005` `RESUME`, `0x006` the anchor, `0x007` the segment, `0x008` the heartbeat
and `0x009` `STREAM_STOPPED`, from the toolhead ([extrusion](extrusion.md) §2).

## 2. Handshake

Each board is built with an identifier of its firmware, and the boards version together (a mismatch
is a boot failure, [conventions](conventions.md) §9). The identifier is a hash of the firmware sources,
equal in the two images of one checkout; it does not change with a document, a test or a check
([ADR 0013](../adr/0013-link-messages.md)).

- The main board, in `INIT` with a valid configuration, sends `HELLO_MAIN` every `SYNC` period
  (100 ms) until the toolhead answers, each one after a `MAIN_BOOT`, and takes no answer before it has
  sent both ([ADR 0029](../adr/0029-main-board-says-it-is-starting.md)). A toolhead with its heater on
  that receives `MAIN_BOOT` stops as for a lost link: a restart within 300 ms is seen by this. In `IDLE` and `ACTIVE` it sends one after each `SYNC`, at the
  same period, with no retry ([ADR 0019](../adr/0019-toolhead-hello-carries-its-state.md)).
- The toolhead answers every `HELLO_MAIN` with `HELLO_TOOLHEAD` carrying its own identifier, equal
  or not, so that the main board can tell a mismatch from silence, and its state once the hello is
  handled. In `INIT` it compares: equal identifiers are `init_ok`, different ones `init_fail`. A
  toolhead that restarted under a main board in `IDLE` takes the next `HELLO_MAIN` as its own
  handshake.
- The main board compares the identifier in the answer in the same way. Equal: `init_ok` and the
  link is `UP`, whatever state the toolhead reports. Different: `init_fail`, and the board leaves
  for `ERROR`. It keeps the last state reported by a toolhead of its own build while the link is `UP`
  and acts on it (§3).
- A mismatch leaves both boards in `ERROR`: neither moves nor heats. A toolhead in `ERROR` for a
  mismatch applies `clear` on a `HELLO_MAIN` of its own build and goes to `IDLE`
  ([ADR 0025](../adr/0025-toolhead-leaves-a-mismatch.md)). Otherwise the states past `INIT` only
  answer a `HELLO`.
- `STREAM_STOPPED` carries the reason in one byte: 1 deadline, 2 late step, 3 queue full, 4 map not
  locked, 5 driver not set up, 6 driver lost.
- Of the values of the toolhead configuration ([configuration](configuration.md) §5), the currents of
  the extruder driver travel in `DRIVER`, which the main board sends in `IDLE` and `ACTIVE` after
  each `SYNC` and at once when it enables or disables its drivers. The toolhead enables its own with
  them ([configuration](configuration.md) §5). The minimum duty and the kick time of the part cooler
  travel in `FAN`, which is sent after each `SYNC` and at once when the duty changes. The gains of
  the hotend travel in `HEAT` with its target, sent after each `SYNC` and at once when the target
  changes. A toolhead takes a target above 0 only after one of 0 since its own start, so one that
  reset unseen stays off ([ADR 0031](../adr/0031-hotend-target-over-the-link.md)). The others are
  not in the messages above yet.
- A `HEAT` with the calibration bit is taken under the same rule. The toolhead runs the relay
  instead of its PID, turns the heater off when it ends and sends `PID_RESULT` after each `TEMP`
  until a `HEAT` of 0. The main board takes the first one of the calibration it asked for.
- The toolhead sends `TEMP` each 500 ms after the handshake, latched or not, with the mean of the
  readings since the period before. A reading that cannot be a temperature sends none. The main
  board takes the value as unknown after 2 s without one.

## 3. SYNC

The main board sends `SYNC` every 100 ms in `IDLE` and `ACTIVE`. The toolhead keeps the time of the
last one and the link facet: `UP` on receipt, `DOWN` when 300 ms (three periods) pass without one
([state](state.md) §5).

The map of [time](time.md) §3 is estimated from the pairs of timestamps: the toolhead takes the tick
at which it received a `SYNC`, and the `FOLLOW_UP` gives the main board tick at which that `SYNC`
left. A `FOLLOW_UP` of another number makes no pair, and a link that falls drops the estimate. Each
hello of the toolhead says whether the map is locked.

The link facet of the main board follows the answers to its hello: `UP` while a `HELLO_TOOLHEAD` of
its own build arrived in the last 300 ms, `DOWN` after that, with the state the toolhead had reported
forgotten. An unpowered or hung toolhead and a cut cable look the same. In `IDLE` and `ACTIVE` both
consoles say `toolhead link lost`, and `toolhead link up` when the answers return. In the other
states no hello is sent, and the link falls without a line, as during an update of the toolhead.

The toolhead is unavailable with the link `DOWN` or with `ESTOP` or `ERROR` as its last reported
state ([ADR 0023](../adr/0023-a-move-needs-the-toolhead.md)):

- With a move, a paused move or a homing, the main board stops with an e-stop. A fallen link gives
  the reason `LinkLost` and sends `ESTOP` (§4). A reported state gives `Remote`, sends no frame and
  is said on both consoles: `toolhead in estop` or `toolhead in error`.
- With a move that carries `E` and a toolhead that says its time map is not locked, the main board
  stops the same way, with the reason `LinkLost`, and says `toolhead not synced` on both consoles.
- At rest nothing is latched. `G28`, and a `G0` or `G1` that moves an axis, are refused with `!! toolhead link down`,
  `!! toolhead in estop` or `!! toolhead in error`. `M998`, `M999` and `UPDATE_TOOLHEAD` are not.

A toolhead that resets and answers again within 300 ms is not seen: it takes the next hello as its
handshake and answers `IDLE`.

Each board counts the received frames that its receive ring had no room for; an overflow of the
FIFO of the controller is not counted. The main board says `can rx dropped N` for its own on the
serial console, and `toolhead can rx dropped N` for each `TOOLHEAD_DROPPED` on both. The toolhead sends one when its count differs from the last one its controller accepted,
at most once a second ([ADR 0024](../adr/0024-toolhead-dropped-frames.md)). Neither stops anything.
An `ESTOP` is not lost in a full ring: the receive interrupt acts on it first.

## 4. ESTOP and RESET

- A board that stops for any reason other than the other board's `ESTOP` sends one `ESTOP` with the
  reason. It is sent again at each pass of the state task until the controller accepts it, and a
  bus-off controller is recovered at each pass first. The frame on the wire at a bus-off may be lost
  without a report, so a board that sees its controller bus-off sends the `ESTOP` again, and a stop
  is not lost on a faulty bus. The receiver may get it more than once.
- The main board latches `Remote` for any reason received, and writes the hotend fault to the
  consoles when the reason is one of the three thermal ones.
- A failed assertion sends no frame from its handler. While the state task still passes, it sends
  the `ESTOP` as for any stop. When the assertion has left it halted, a task of the main board on the
  other core sends it, only once the passes have stopped, since two senders at once trip an assertion
  in the CAN driver. The frame may still not leave, after an assertion in an interrupt of the CAN core
  with a frame on the wire, or with the controller bus-off. The toolhead has one core and sends none.
  In those cases the other board is left to its own protection ([CLAUDE.md](../../CLAUDE.md) rule 3).
- A board that receives `ESTOP` sets its own latch, stops its outputs and sends nothing back.
- The local effects of a stop (the step stream aborted, the drivers disabled) happen before the
  frame is sent and do not wait for the bus.
- `RESET` is acted on only by a toolhead in `ESTOP`, which restarts; in any other state it is
  ignored ([ADR 0012](../adr/0012-host-policies.md)). The main board sends it once for the console
  command `M999`, from `IDLE` with its latch not set, and answers an error if the controller does not
  take it. A frame the controller took is retransmitted until a node acknowledges it, so with the bus
  broken the `RESET` may arrive when the cable is back, whatever the state of the main board by then.
  It still acts only on a toolhead in `ESTOP`, which restarts in `INIT`.
- The restarted toolhead is in `INIT` and passes the handshake again with the next `HELLO_MAIN`
  (§2).

## 5. Open or shorted bus

With CANH and CANL open the main board's controller gets no acknowledge: it stays error passive,
without a bus-off, and its transmit queue fills. Both boards drop the link after 300 ms (§3), and the
main board stops a move with `LinkLost`. With the wires back the frames still queued leave, so the
toolhead may take the `ESTOP` of that stop long after it. At rest the link then returns by itself.
After a stop the main board is in `ESTOP` and sends no hello and no `SYNC`, so both links stay `DOWN`
until it restarts.

With CANH shorted to CANL the controller goes bus-off and is recovered at each pass until the short
is removed (§4). The recovery can end with the short still there, and each bus-off may lose the frame
on the wire, so a long short can lose many of the queued frames. An `ESTOP` is sent again (§4) and a
hello or a `SYNC` is replaced by the next one, but a lost `RESET` has to be asked for again with
`M999`.

A late frame is accepted. A late `ESTOP` only stops, a late `RESET` is as in §4, and a late hello or
`SYNC` is replaced by the next one. The queue is not emptied when the link falls.

## 6. Not decided

- The identifiers of the extruder stream and of the configuration page of the toolhead.
- Whether a main board whose toolhead never answers gives up: it stays in `INIT` and asks again.
