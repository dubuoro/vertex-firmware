# 0010. Toolhead update: Katapult behind a launch stub that is written last

Status: Proposed
Date: 2026-11-22
Related: #24, #19, [ADR 0006](0006-extruder-step-delivery.md), [update](../architecture/update.md),
[phase 0 report](../phases/00-spikes.md)

## Context

The toolhead is an STM32G0B1CB with 128 KB of flash in pages of 2 KB. Its image has to be updated from
the main board over CAN, since no PC is attached to the machine, and an update that is interrupted must
leave a toolhead that can be updated again. A flash write is made while the machine is stopped (rule 2).
Measured on the bench toolhead (the phase 0 report, "Toolhead footprint and CAN update path"):

- Katapult, as built for the EBB42, is 3,772 bytes and reserves 8 KiB; the application starts at
  0x08002000. An update of 7,572 bytes took 0.42 to 0.44 s over CAN and its read back 0.24 s, with no
  retry and no difference.
- Katapult takes the application as valid when the first word at the launch address is neither 0 nor
  0xFFFFFFFF, and writes the first block first. An update interrupted after the first block then left a
  toolhead that sent nothing until a double reset (two observations). The criterion of the issue was not met.
- It only refuses a block below the launch address; it asks for no order. With the page at the launch
  address made a stub of two words, erased first and written last, a power cut after 60 blocks and one after
  the whole image was verified both left the toolhead in the bootloader, and a completed update started the
  application by itself.
- Katapult's own behaviour limits the host: `COMPLETE` with no valid stub jumps to 0xFFFFFFFF and hangs the
  toolhead; a host that stops in the middle of a command leaves the bootloader deaf to commands until its
  power is cut; a committed image that crashes at start has no way back but a double reset or DFU.

Alternatives considered:

- **Katapult with the image at the launch address, as built:** the stock order. Rejected by the measurement
  above: it does not meet the criterion.
- **A patched Katapult:** a commit record written at EOF, or a parser that skips the broken header, would
  close the criterion and the deaf bootloader from the inside, at the cost of a fork of GPLv3 code to maintain
  and to revalidate with each release.
- **An own bootloader with a staging area and a verified copy:** it survives a loss of power in the middle of
  the copy and can return to the old image, but it is about a thousand lines of code and bench time, and
  takes flash for the staging area. It is not needed for the criterion once the stub is used.

## Decision

It was decided on 2026-11-22 that the toolhead uses the Katapult binary unchanged, with the application behind
a launch stub: the page at 0x08002000 holds the first two words of the application's vector table and is
written last, after the image from 0x08002800 has been read back, and `COMPLETE` is sent only after the stub
has been read back. The host side of the protocol runs on the main board.

## Consequences

- The bootloader is a stock binary, and the host side is small (a CRC, the framing in frames of 8 bytes and
  six commands; the spike is 428 lines with its console and its test variants).
- The cost is 2 KB of flash for the stub and 8 KiB for the bootloader, 10 KB of the 128 KB, and an
  application linked at 0x08002800 that sets its vector table and ends its stack below the request slot of the
  bootloader.
- The host must never stop between the frames of a command, nor send `COMPLETE` before the stub is written. A
  restart of the main board in the middle of an update, about 40% of the time of an update being spent in
  commands, can leave the bootloader deaf until the power of the toolhead is cut. A parser that searches for the
  header byte from the second byte of its buffer would remove it, in a fork; this is not tested and not adopted.
- There is no second slot: an image that was committed and crashes at start is recovered by a double reset or
  DFU. The write of the stub, about 85 us of one double word, was not cut by a loss of power.
- Not decided here: the check of the version of the other board at the handshake (criterion 3 of #24), the
  page that holds the toolhead's configuration and when it may be written, the layer of the host side and its
  production form, and the option bytes (dual bank).
- It would be revisited if the deaf bootloader is met in use, if a bad image has to be rolled back (an own
  bootloader with two slots), or if the stub write is found to fail when power is lost.
