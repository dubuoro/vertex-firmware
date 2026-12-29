# Configuration

The machine configuration is the set of values that describe the machine: what it can do and how
its parts are wired. This document is the design as it is now; the reasoning is in
[ADR 0003](../adr/0003-machine-configuration.md).

## 1. What it holds

One `MachineConfig` for the whole machine, main board and toolhead:

- per axis: steps per millimetre, direction polarity, travel limits, maximum speed and
  acceleration, driver run and hold current (RMS, the hold at most the run), and the homing speeds
  (fast and slow) and retract distance;
- thermal: thermistor parameters, PID parameters and the temperature limits of the bed;
- toolhead: thermistor and PID parameters, extruder steps per millimetre, run and hold current,
  the maximum speed, acceleration and speed change at a junction of the extruder, and the most
  pressure advance a job may set, up to 1 s; the minimum duty of the part cooler, 0 to 1, and its
  kick time, up to 5 s.

The steps per millimetre are those of the 1/16 microstep on every axis: `INIT` sets it on each driver
over its UART ([hardware](hardware.md) §1.2), and `IRUN` and `IHOLD` are converted from the two
currents.

The values are the ceiling of the machine. A job can restrict them (§4) and never exceed them.

## 2. Storage

The main board keeps `MachineConfig` as a binary blob in flash. The blob is little-endian fields one
after the other, never the struct, whose padding and layout are the compiler's: magic, format
version, payload size, sequence, the payload, and a CRC-32 over everything before it. The size is a
`static_assert`, and a changed layout is a new format version.

Two copies are kept. The newer valid one is used, and a write goes to the other copy with the next
sequence, so a power cut during a write leaves the other copy whole. A blob of another format
version, size or CRC is refused with a status of its own. A copy of a format that the firmware does
not know does not hide an older valid copy. A migration between versions is written when a field
changes, not before. The partition that holds the copies is decided in #25.

`tools/make_config_blob.py` makes a blob from a JSON file for the bench, and the flash tool writes
it into a sector of `config`. The firmware writes one for `SAVE_CONFIG` alone: the configuration it
booted with and the calibrated gains, into the copy it did not read, read back before the board
resets ([ADR 0032](../adr/0032-configuration-written-by-the-firmware.md)).

The blob is not edited by hand. A text form is the import and export format only. Its parser lives
at or beside `web`, converts to `MachineConfig`, validates, and writes the blob. Nothing below
`web` sees text or a Klipper concept ([scope](scope.md) §3).

## 3. Ownership and validation

- The composition root reads the blob, checks magic, version and CRC, and range-checks every
  field. A failure returns a distinct `Status` from `init()` and the machine does not move.
- A missing or corrupt blob leaves the machine in that same non-moving state; the defaults compiled
  into the image are offered for import and are never applied silently.
- The valid configuration is one `const MachineConfig` that the composition root passes by
  reference to `motion`, `thermal` and `gcode` at `init()`. No module reads a global.

## 4. Change

- The bed mesh is not in the configuration: it has a blob of its own ([storage](storage.md) §9).
- The blob changes only while the machine is stopped, behind the single flash-write gate
  (non-negotiable 2, #35). A change replaces the whole blob, never a field.
- A new configuration takes effect at the next `init()`. Modules never see it change.
- G-code that sets limits for a job (`M204`, `SET_VELOCITY_LIMIT`) does not touch the blob. Its values are
  job state, never persisted, set to the configured values at job start and at reset, and held at
  `min(requested, configured)`. They reach the planner in the ordered command stream with the
  moves, so the motion path takes no lock and no second channel.
- A job may set acceleration, speed, jerk and pressure advance. Steps per millimetre, polarity, current
  and the travel limits are in the blob only. A request above the configured value is limited to it and
  reported: the console answers `// limited:`, and the job goes on. A job acceleration under
  50 mm/s² is raised to it and reported too
  ([ADR 0012](../adr/0012-host-policies.md)).
- Pressure advance is the exception to the start at the configured value: it is 0 from boot, and
  `M900 K` or `SET_PRESSURE_ADVANCE ADVANCE=` sets it until another line or a reset, as the other
  job limits are held.

## 5. Toolhead

The main board sends the toolhead values to the toolhead over CAN. The toolhead keeps safe defaults
only; without them it neither heats nor moves the extruder. The toolhead range-checks what it
receives.

The extruder driver is set up with the currents of `DRIVER` ([link messages](link.md) §1): 1/16 microstep, the
sense resistor of the board and the currents, proved as on the main board. It is set up again when a
current differs or the last setup failed, and only while no step is armed, one UART transfer at each
pass of the loop, so that the setup never holds it. It is enabled while
`DRIVER` says that the drivers of the main board are, and never without a setup that succeeded or
with the link down. An e-stop, a reset, the request for the bootloader and a link that goes down
disable it. The main board refuses at boot a current that the sense resistor cannot give. A stream
that reaches a driver that is not set up is refused ([extrusion](extrusion.md) §4).

While it is set up and the latch is not set, the toolhead asks the driver for `GSTAT` every 100 ms,
moving or at rest. One that restarted or shut itself down is lost at once, one that does not answer
after three tries, one a pass of the state task. A lost driver is disabled, stops the stream and is
told to the main board, which treats it as one of its own ([state](state.md) §3). It is not set up
again while `DRIVER` says that the drivers of the main board are enabled.

The gains of the hotend travel with its target in `HEAT`, on the scale of Klipper (an output of 255
is the full duty). The thermistor of the hotend is compiled into the toolhead: the values of its
parameters in the blob are not sent.

The thermistor parameters and the gains of the bed are used by the main board; its pull-up is
compiled in. `max_temp_c` of the bed is the temperature that stops the board, and the highest target
accepted is 10 °C under it.

The limits of the thermal protection of the hotend (maximum temperature, runaway time) are compiled into the
toolhead and the handshake cannot relax them (non-negotiable 3).

## 6. Not decided

- Where the toolhead keeps its safe defaults and the layout of its flash (#24).
- The messages that carry the toolhead values other than the currents of the extruder driver, the
  values of the part cooler and the gains of the hotend.
