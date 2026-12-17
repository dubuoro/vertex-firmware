# The toolhead enters Katapult on a CAN request (#95)

## Intent

The toolhead is updated without a double reset or DFU. This change covers the entry into the
bootloader only; the host side that writes an image is not decided (`update` §6).

## Approaches

- **Accept the request in every state except `ACTIVE` (chosen).** A request during an extruder run
  is ignored and the machine is stopped first. `INIT` and `ERROR`, where a toolhead of another
  build is, accept it, and so does `ESTOP`, since the entry is a reset.
- **Accept it always,** as the spike image did: one frame during a print loses the job.

## Design

- Request: identifier `0x3F0`, one byte, `0x02`, no UUID (one toolhead). The bench frames on the
  same identifier have three bytes, where `0x02` is `stall`.
- `hal::IBootloader::enter()` is a seam of its own: the main board implements `IBoardReset` and has
  no such bootloader.
- The toolhead disables the extruder driver and calls `enter()`.
- The STM32 writes the request code in the slot named by the first word of the vector table of
  Katapult and resets. Nothing writes the flash.
- Bench images only: `!th boot` sends the request and `!th query` asks the bootloader for its UUID.

## Verification

Host tests of the frame, of the states and of the two bench lines. On the bench, after approval,
`!th boot` followed by `!th query` prints the UUID of the bootloader.
