# 0009. Flash layout: two OTA slots without a factory image, a log for the print state

Status: Proposed
Date: 2026-11-21
Related: #25, #34, #35, #27, [ADR 0003](0003-machine-configuration.md),
[phase 0 report](../phases/00-spikes.md)

## Context

The main board has 16 MB of flash. An update must never leave a board that does not boot, the machine
configuration must survive a cut of the supply, and a print must be resumable, all under rule 2: no
internal flash write while the machine moves, because a write suspends both cores. Measured in the
spike (`spikes/flash-storage`, 2026-11-14), with the chip reset from an IRAM-safe timer inside a flash
erase or write, which is not a loss of power:

- OTA: 37 of 37 trials booted a valid image, 29 of them cut during the copy, the image check and the
  boot slot write, and 6 of 6 images that failed without confirming returned to the old slot. A copy
  takes 2.65 s into a blank slot and 3.2 to 5.3 s into a used one.
- Persisted data: a blob of version, size and CRC-32 is read across versions, and a newer version, a
  flipped bit, a wrong size and version 0 are refused with a status (10 host cases).
- Print state: a record of 64 bytes in a log of 1,024 slots takes 176 us (10.2 ms at most) to write
  and 18.7 ms (26.5 ms) to erase a sector, about 37 ms for the worst save; 30 of 30 cuts at random
  moments left the newest acknowledged record or the one in flight, with no torn record.
- The Mainsail release of the web spike is 3.1 MB with each file compressed.

Alternatives considered:

- **A factory image beside two OTA slots:** a third image that is never updated, at the cost of its
  size and of an update path of its own; the second OTA slot already is the way back.
- **The configuration in `nvs`:** no format of our own, but a blob of this size and its two copies are
  simpler to reason about when a power cut can fall in a write ([ADR 0003](0003-machine-configuration.md)),
  and `nvs` is shared with other settings.
- **One copy of the configuration:** half the space, but a cut during its write loses the machine.

## Decision

The flash has two OTA slots of 3 MB and no factory image, the rollback being the other slot, with a
new image confirming itself after it boots. The machine configuration is two copies, one in each of
the two sectors of a `config` partition, written to the sector that does not hold the newer copy. The
print state is a log of records of 64 bytes with a CRC in a `resume` partition of 64 KB, the newest
valid record winning. Both are written only while the machine is stopped. The layout is in
[storage](../architecture/storage.md).

## Consequences

- A cut during an update, or during a save, leaves a bootable image and a whole configuration; the
  tests of the host cover the configuration at every byte of a write.
- A save takes at most about 37 ms and happens at a pause or a change of layer, not while the machine
  moves.
- The `www` partition of 2 MB does not hold the 3.1 MB of the interface, and 7.75 MB are unassigned:
  either `www` is enlarged or the files are on the SD card. This is not decided.
- Secure boot and flash encryption are not decided and each changes the bootloader and the partition
  table offset; they burn eFuses and cannot be undone.
- None of the measurements is a loss of power, an image different from the running one, or a state
  written while the planner runs. Revisit if a real cut tears a write, or if the single flash write
  gate (#35) needs a different place for the records.
