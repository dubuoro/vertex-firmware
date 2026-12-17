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
  `ACTIVE`, where the reset would lose the run. In the production images nothing sends it yet (§6);
  the bench command `!th boot` does.

## 3. The order of an update

The host side runs on the main board and speaks the protocol of Katapult (identifier 0x3F0 for the
admin frames, 0x100 + 2 x node for the commands and the next identifier for the replies, a command in
frames of 8 bytes, a block of 64 bytes).

1. Ask the application to enter the bootloader, and query for a bootloader with no node id; assign it one.
2. `CONNECT`, and read the block size and the launch address.
3. Erase the stub: a block of 0xFF at the launch address. From here the bootloader has no application.
4. Send the image from the launch address plus 0x800, one acknowledgement per block, then `EOF`.
5. Read every block back and compare. A difference stops the update with the stub still erased.
6. Write the stub, the first two words of the image, and read it back.
7. `COMPLETE`. The bootloader resets and jumps to the application.

## 4. Rules for the host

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

The page of the toolhead's configuration and when it may be written, the layer and the production form of the host side, and the option bytes
(dual bank).
