# Update of the toolhead from the main board (#212)

## Intent

A change under `lib/` needs both boards flashed. Today the toolhead is updated by flashing a spike on
the main board, which overwrites the configuration. After this work one flash of the main board and one
console command update both boards, and the configuration is not touched.

The protocol and the order of the writes are decided ([ADR 0010](../../adr/0010-toolhead-update.md),
[update](../../architecture/update.md)) and do not change.

## Approaches

| Question           | Chosen                                           | Not chosen                                                                      |
| ------------------ | ------------------------------------------------ | ------------------------------------------------------------------------------- |
| The toolhead image | Embedded in the main image                       | A partition of its own (versions can differ); an upload over the web (phase 8)  |
| The code           | Frames and CRC in `proto`, the sequence in `app` | In the platform code of the ESP32-S3, as the spike: nothing is testable on host |
| The trigger        | A console command                                | By itself at boot on a mismatch: writes unasked and can repeat with a bad image |

## Behaviour

- `UPDATE_TOOLHEAD` on either console starts the update. It is taken in `INIT`, `IDLE` and `ERROR`:
  `ERROR` is where a mismatch leaves the board, and `INIT` where a main board stays when the toolhead
  is in its bootloader after an interrupted update.
- It is refused with the latch set, with a move, a homing or a held line under way, with an update
  already under way, and by an image built without a toolhead image.
- While it runs the main board takes no move and sends no `SYNC` and no `HELLO_MAIN`. The console
  still answers, and `M112` still acts.
- The sequence advances at each pass of the state task and never waits inside one. A frame the
  controller does not take is sent at a later pass.
- Before its first command the host completes a command cut short by a restart of the main board, with
  the zeros that the spike sends.
- Each step has a time limit. A failure prints `!!` with the step, and the command can be typed again.
- A stop during the update ends it after the frames of the command under way, so that the bootloader
  is not left deaf.
- One line is printed at the start of each step (enter, connect, erase, write, verify, commit).
- After `COMPLETE` the main board answers `ok` and resets itself: `ERROR` has no other exit, and a
  reset gives both boards a normal handshake.

## The image in the main board

The build of `esp32s3` takes `firmware.bin` of `stm32g0`, and that of `esp32s3-bench` the one of
`stm32g0-bench`. The build of the toolhead writes its build identifier beside the image, and the build
of the main board fails when the file is missing or the identifier is not that of the sources being
built. A stale toolhead image is then a build error and not an `ERROR` on the machine. CI builds the
toolhead before the main board in the same job. The host tests use an image of their own.

## Constraints

- No heap after initialisation, no `double`, no blocking in the state task.
- The toolhead takes `BOOT_REQUEST` in every state but `ACTIVE`: nothing changes in its code.
- `0x3F0` also carries the bench commands of the toolhead, told apart by length.
- A restart of the main board in the middle of a command can leave the bootloader deaf until the power
  of the toolhead is cut (accepted in ADR 0010). Whether the zeros remove this is measured on the bench.

## Verification

Host, with a bootloader faked on the virtual bus:

- A whole update, in the order of `update` section 3, with the image read back.
- An interruption at each step, followed by a second command that completes.
- A lost reply, a refused block and a block that reads back different.
- Each refusal of the command, and a stop during the update.

Bench, after approval: a whole update from a mismatch to `IDLE` with the configuration unchanged; the
main board reset in the middle of an update and the update repeated.

## Documents

`update` sections 2 to 6 and `link` section 1 are corrected. The decision on the image and on the layer
is recorded in ADR 0022.

## Left to the plan

The names of the types, the time limits of each step, and how the header of the image is generated.
