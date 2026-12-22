# Toolhead update

How the toolhead is updated from the main board. This document is the design as it is now; the
reasoning and the measurements are in [ADR 0010](../adr/0010-toolhead-update.md) and the
[phase 0 report](../phases/00-spikes.md).

## 1. Layout of the toolhead's flash

The STM32G0B1CB has 128 KB in pages of 2 KB.

| Range                    | Holds                                                                 |
| ------------------------ | --------------------------------------------------------------------- |
| 0x08000000 to 0x08001FFF | Katapult, the CAN bootloader (3,772 bytes used of the 8 KiB reserved) |
| 0x08002000 to 0x080027FF | The launch stub: one page, of which the first 8 bytes are used        |
| 0x08002800 to the end    | The application, linked from 0x08002800                               |

The stub is the first two words of the application's vector table: the initial stack pointer and the
reset handler. Katapult takes the application as valid when the first word of the stub is neither 0
nor 0xFFFFFFFF, and jumps through the two words. The configuration page of the toolhead is not decided.

## 2. What the application does

- It sets `SCB->VTOR` to the start of its own vector table in `main`, before anything is enabled.
- Its stack ends below the 8-byte slot at the top of the RAM that Katapult reads: the slot is at the
  address in the first word of Katapult's vector table.
- To enter the bootloader it disables the extruder driver, writes the request code
  `0x5984E3FA6CA1589B` in that slot and resets. The main board asks for it with an admin frame
  (0x3F0, one byte, command 0x02, with no UUID). The toolhead takes it in every state except
  `ACTIVE`, where the reset would lose the run. The main board sends it when it updates the toolhead
  (§3), and so does the bench command `!th boot`.

## 3. The order of an update

The host side runs on the main board and speaks the protocol of Katapult (identifier 0x3F0 for the
admin frames, 0x100 + 2 x node for the commands and the next identifier for the replies, a command in
frames of 8 bytes, a block of 64 bytes). The frames are in `proto` and the sequence is
`app::ToolheadUpdate` ([ADR 0022](../adr/0022-toolhead-image-in-the-main-image.md)).

The command `UPDATE_TOOLHEAD`, on either console, starts it:

- It is taken in `INIT`, `IDLE` and `ERROR`: a toolhead of another build leaves the main board in
  `ERROR`, and one left in its bootloader leaves it in `INIT`.
- It is refused with the latch set, with a move, a homing or a held line under way, and by a main
  image that carries no toolhead image.
- While it runs the console answers `!! busy` to every line but `M112`, and the main board sends no
  `SYNC` and no `HELLO_MAIN`.
- The sequence advances at each pass of the state task and never waits inside one. A line says which
  step starts: enter, connect, erase, write, verify, commit.
- After `COMPLETE` the main board answers `ok` and resets itself, so that both boards pass a normal
  handshake.

The steps:

1. Ask the application to enter the bootloader, and query for a bootloader with no node id; assign it
   one.
2. `CONNECT`, and read the block size and the launch address.
3. Erase the stub: a block of 0xFF at the launch address. From here the bootloader has no application.
4. Send the image from the launch address plus 0x800, one acknowledgement per block, then `EOF`.
5. Read every block back and compare. A difference stops the update with the stub still erased.
6. Write the stub, the first two words of the image, and read it back.
7. `COMPLETE`. The bootloader resets and jumps to the application.

The image the main board writes is the one it carries. The build of `esp32s3` takes `firmware.bin`
of `stm32g0`, and that of `esp32s3-bench` the one of `stm32g0-bench`, so the toolhead is built first.
The build of the toolhead writes its build identifier beside the image, and the build of the main
board fails when the image is missing or is not of the sources being built.

## 4. Rules for the host

- The bootloader is given 5 s to answer. A command is sent again when its reply does not arrive in
  500 ms or refuses it, up to 5 times. A command error ends the update. A failure is said on the
  console with `!!`, and the command can be typed again.
- A command half sent is finished before anything else: it is not started again, and a stop waits
  for it. It is given up only when the controller takes no frame of it for 5 s.
- While an update runs, a restart asked over the web is not made. A bootloader left deaf, by a reset
  of the main board inside a command (phase 0 report), answers the query and no command: the update
  ends with no reply until the power of the toolhead is cut.
- An update that fails or is stopped under a main board in `IDLE` leaves it in `ERROR`, since the
  toolhead may be in its bootloader: no move is taken, and `UPDATE_TOOLHEAD` is. A reset of the main
  board is the other way out.
- A `COMPLETE` that stays unanswered counts as done: the bootloader has jumped and answers no more,
  and the handshake after the reset tells whether the toolhead started.
- An image built for another layout is not written: the launch address and the block size that
  `CONNECT` reports, and the size of the image, are checked before the first write.
- `M112`, or a stop of either board, ends the update after the frames of the command under way.
- `COMPLETE` is sent only after step 6: with no valid stub the jump goes to 0xFFFFFFFF and the toolhead
  hangs until its power is cut.
- The host does not stop between the frames of a command. A command cut short leaves the bootloader deaf
  to commands until its power is cut. An update that fails is repeated from step 1.
- The stub is the last write, so that an update that stops before it leaves the toolhead in the bootloader,
  where it can be updated again.
- A flash write is made while the machine is stopped.
- The application of the toolhead writes no flash: a write or erase suspends its only core, and with
  it the step interrupt of the extruder, the heater loop and the receipt of an `ESTOP`.
  `tools/check_toolhead_flash.py` fails on a HAL write call or a write to the flash controller
  registers in the sources of the toolhead. The first writer, the page of the configuration (§6),
  comes with a gate that refuses the write while the extruder runs or the heater is on, and with the
  interrupts that must run during it placed in RAM (#118).

## 5. Recovery

An update that stopped before step 6 leaves the toolhead in the bootloader, with its heater pin low at
start, and is repeated. An image that was committed and crashes at start has no second slot to return to:
a double reset enters the bootloader, and DFU is the last way.

## 6. Not decided

The page of the toolhead's configuration and when it may be written, and the option bytes (dual
bank).
