# 0041. The bed mesh is saved with the heaters on

Status: Accepted
Date: 2026-12-28
Related: #334, [ADR 0014](0014-flash-write-gate.md),
[ADR 0032](0032-configuration-written-by-the-firmware.md), [bed mesh](../architecture/bed-mesh.md),
[safety](../architecture/safety.md)

## Context

A mesh is probed on a hot bed, and is to be kept without cooling the machine. A flash write suspends
both cores, so a bed that is on would be watched by no task meanwhile. For that reason the target of the
bed holds the motion claim, and every write is refused with it. The save of the gains needs both
heaters off and resets the board.

Alternatives considered:

- **Save only with the heaters off,** as the gains: no new rule, but the bed and the hotend cool and
  heat again for each mesh.
- **Save by itself after the last `ACCEPT`:** no command to give, but a mesh probed by mistake
  replaces the good one.
- **The mesh in the blob of the configuration:** one place, but a new format of the configuration, and
  a mesh that is written often beside values that are not.

## Decision

`SAVE_CONFIG` writes the mesh to a partition of its own, `mesh`, with the heaters on and with no reset.

- **The gate of the bed is low for the whole write.** The state task turns it off, gives the motion claim back,
  writes through `storage::FlashGate`, and claims again. The target stays, and the control sets the gate
  at its next sample. If the claim is refused, since another writer holds the flash, the targets are
  cleared and it is said.
- **The hotend stays on.** The toolhead controls and protects it alone, and cuts it when the main board
  is silent for 300 ms. A save is an erase and a write, and a second erase when it fails.
- **Nothing moves.** A save is refused outside `IDLE`, in a job and in a probing, as before.
- **The gains** still need both heaters off and the reset. With both to save on a hot machine the mesh
  is written, and the gains wait.
- **Two copies,** with a sequence and a CRC-32, as the configuration. A removed mesh is a newer copy with no
  points. A board with no valid copy works without a mesh and says so.

## Consequences

- The bed is off for the length of the write, 17.3 to 18.5 ms, which its temperature does not show.
- The longest time between two `SYNC` was 115.5 ms in 24 saves, cold and hot, against the 300 ms of the
  toolhead. The period is 100 ms, so that with one erase it stays under about 120 ms wherever the save falls. A
  save that fails, with its second erase, was not measured.
- The partition table changes: a board needs it written once, by cable. With the old one the board
  works and does not store a mesh.
- Revisit if a save is found to come near 300 ms, or if another writer needs the heaters on.
