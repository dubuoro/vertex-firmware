# 0003. Machine configuration: a validated binary blob that is the ceiling for the job

Status: Accepted
Date: 2026-11-17
Related: #34, #24, #25, #28, #20, #35

## Context

`motion`, `thermal` and `gcode` all read the machine configuration, so its shape reaches every
rank 2 module. The steps per millimetre differ per axis as wired (microstep 8, 32 and 64), so the
values cannot be compiled in for every build ([ADR 0002](0002-step-generation.md)).
Constraints: no internal flash write while the machine moves (non-negotiable 2), no Klipper concept
below `web` ([scope](../architecture/scope.md) §3), no global read by a module, and each board
protects itself alone (non-negotiable 3).

Alternatives considered:

- **Text file on the SD card:** editable without a tool, but it needs a parser and a mounted card
  at boot and brings Klipper concepts below `web`.
- **Compiled constants:** no flash write, but every adjustment of steps per millimetre, current or
  PID needs a reflash. Suitable only as defaults.
- **Hot parameters through a separate lock-free queue:** more flexible, but a second channel into
  the motion path for what the ordered command stream already carries.
- **Toolhead keeps its own values:** works with the main board offline, but doubles the source of
  truth and needs a configuration update path over CAN.

## Decision

The configuration is one versioned binary blob in flash with a CRC, validated at `init()` and
passed by reference to the modules. A text form is the import and export format only. The blob is
the ceiling of the machine: it changes only while stopped, and job G-code restricts values
within it as non-persisted job state carried in the command stream. The main board sends the
toolhead values at the CAN handshake; the thermal protection limits stay compiled into the
toolhead. The design is in [configuration](../architecture/configuration.md).

## Consequences

- Boot is fast and deterministic, with no parser or SD card in the init path, and round-trip and
  range checks are direct host tests.
- The blob format needs versioning and a migration for a changed field, and an export to text is
  part of the minimum, since the blob cannot be read by eye.
- The range checks are in `lib/app/include/vertex/app/config_validation.hpp` and are tested in
  `test/test_config`, one distinct `Status` for each refused field. The stored form is in
  `lib/storage/include/vertex/storage/MachineConfigBlob.hpp` and is tested in `test/test_blob`: the
  round trip, a distinct `Status` for each kind of damage, the choice between two copies and a power
  cut at every byte of a write.
- A job cannot exceed the machine, and a mistaken slicer value is limited.
- One source of truth for both boards, at the cost of a configuration message in `proto` and a
  toolhead that does nothing until the handshake.
- Open: which values a job may set, whether a request above the ceiling is reported, where the job
  state lives (#28, #20), the toolhead defaults and flash layout (#24), and the partition and copy
  policy of the blob (#25). Revisit if a value must change while the machine moves.
