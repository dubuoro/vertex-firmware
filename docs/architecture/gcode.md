# G-code

The commands the main board takes, from the serial console and from the web interface. This
document is the design as it is now. The parser and the modes are in `lib/gcode/`; what each
command does to the machine is in `lib/app/src/MainBoard.cpp`. When a line is answered and which
one waits is in [state](state.md) §3.

## 1. Lines

- A line holds one command. Letters are of either case, `;` starts a comment, and a blank line or
  a comment is not answered.
- The leading zeros of a `G` or `M` code are dropped, and the first word needs no space after it:
  `G01X10` is `G1 X10`.
- A number is a sign, up to 9 digits and an optional fraction, with no exponent. Line numbers and
  checksums are not read.
- The serial console takes 95 characters of a line. What is past them is cut when it is a comment
  whose `;` starts the line or follows a blank, as a file name may hold a `;`; otherwise the line is not run and is answered `!! line too long`.

## 2. Answers

A line is answered `ok` or with one of the errors below. Lines that start with `//` inform and
come before the `ok`.

| Answer                      | Meaning                                                                                                        |
| --------------------------- | -------------------------------------------------------------------------------------------------------------- |
| `!! parse`                  | Malformed line, value out of range, a move with no feed given yet, or an unknown word with no `_`              |
| `!! unsupported`            | A `G` or `M` code or a word with `_` outside §3, a letter the command does not take, or `G28` with no switches |
| `!! rejected`               | The command is not allowed in the present state                                                                |
| `!! busy`                   | A line waits, or an update runs                                                                                |
| `!! travel`                 | A target outside the travel, or a move longer than the planner holds                                           |
| `!! not homed`              | A move of an axis that is not homed                                                                            |
| `!! descent over 0.2 mm`    | A `TESTZ` that goes down too far at once near the bed                                                          |
| `!! speed`                  | A feed that is not positive                                                                                    |
| `!! driver`                 | A motor driver does not answer or lost its supply ([state](state.md) §3)                                       |
| `!! toolhead link down`     | No answer from the toolhead                                                                                    |
| `!! toolhead in estop`      | The toolhead is latched                                                                                        |
| `!! toolhead in error`      | The toolhead is in `ERROR`                                                                                     |
| `!! toolhead not synced`    | A move with `E` before the toolhead has the time of the main board                                             |
| `!! hotend target over 245` | A hotend target above the highest accepted                                                                     |
| `!! hotend target changed`  | The target `M109` waited for was changed or dropped                                                            |
| `!! bed target too high`    | A bed target above the highest accepted                                                                        |
| `!! bed target changed`     | The target `M190` waited for was changed or dropped                                                            |
| `!! estop`                  | The line that waited was dropped by an e-stop                                                                  |
| `!! error`                  | Any other failure                                                                                              |

A failure that answers no line is reported on both consoles: `!! homing`, `!! driver`,
`!! toolhead driver lost` and `!! toolhead stopped the extruder:` followed by the reason. The
errors of `UPDATE_TOOLHEAD` start with `!! update` ([update](update.md)).

## 3. Commands

A command takes only the words listed for it, except `M112`, whose words are not read.

### 3.1 Motion

| Command      | Words         | Behaviour                                                                                                      |
| ------------ | ------------- | -------------------------------------------------------------------------------------------------------------- |
| `G0`, `G1`   | `X Y Z E F`   | Straight move. `F` is in mm/min and stays for the following lines. A line of `F` alone only sets it            |
| `G4`         | `P` ms, `S` s | Wait after the moves end, at most 600 s                                                                        |
| `G28`        | `X Y Z`       | Home the axes named, or all three. A value after a letter is ignored. Answered when the homing starts          |
| `M24`        | none          | Resume a paused move                                                                                           |
| `M25`        | none          | Pause the move under way                                                                                       |
| `M84`, `M18` | any, ignored  | Turn all drivers off after the moves end. The axes lose their homed marks                                      |
| `M400`       | none          | Answered when the moves have ended                                                                             |
| `M998`       | `X Y Z`       | Declare the position of the axes named, at least one, within the travel; they count as homed. Only from `IDLE` |

A move needs the toolhead up and out of `ESTOP` and `ERROR`, with or without `E`.

### 3.2 Modes and positions

| Command               | Words     | Behaviour                                                                                                |
| --------------------- | --------- | -------------------------------------------------------------------------------------------------------- |
| `G21`                 | none      | Millimetres, the only unit: nothing to do                                                                |
| `G90`, `G91`          | none      | Absolute or relative distances. `G91` makes `E` relative too                                             |
| `M82`, `M83`          | none      | Absolute or relative `E` under `G90`                                                                     |
| `G92`                 | `X Y Z E` | Read the present position as these values, at least one. No motion. `G28` and `M998` end the axis offset |
| `SAVE_GCODE_STATE`    | not read  | Keep the distance modes and the feed. One slot for each console                                          |
| `RESTORE_GCODE_STATE` | not read  | Take them back. Refused with nothing saved. No motion                                                    |

The distance modes and the feed belong to the console that sent them. The offset of `G92` and the
factors of `M220` and `M221` are of the machine.

### 3.3 Limits of a job

| Command                | Words                 | Behaviour                                                                                        |
| ---------------------- | --------------------- | ------------------------------------------------------------------------------------------------ |
| `M204`                 | `S P T R`             | Acceleration in mm/s², the least of `S`, `P` and `T`. `R` is ignored, and alone it is `!! parse` |
| `SET_VELOCITY_LIMIT`   | `VELOCITY=`, `ACCEL=` | Speed and acceleration. Other keys with a numeric value are ignored                              |
| `M220`                 | `S`                   | Speed factor in percent, above 0, required                                                       |
| `M221`                 | `T0 S`                | Flow factor in percent, above 0, required. It scales the filament of every move, retractions too |
| `M900`                 | `K`                   | Pressure advance in seconds. Without `K` the line is ignored                                     |
| `SET_PRESSURE_ADVANCE` | `ADVANCE=`            | The same. Other keys are ignored                                                                 |
| `M106`                 | `S P`                 | Part cooler at `S` of 255, full without it. A `P` other than 0 is ignored                        |
| `M107`                 | `P`                   | Part cooler off                                                                                  |

The limits and the advance apply to the moves that follow the line. An acceleration below
50 mm/s² is raised to it. A speed or an acceleration above the higher of the configured limits of
X and Y, an acceleration below 50 mm/s² and an advance above the configured maximum are answered
`// limited:` with `VELOCITY`, `ACCEL` or `ADVANCE`, and then `ok`
([configuration](configuration.md)).

### 3.4 Machine

| Command           | Words | Behaviour                                                                                             |
| ----------------- | ----- | ----------------------------------------------------------------------------------------------------- |
| `M112`            | any   | E-stop                                                                                                |
| `M114`            | none  | Answers `X:` `Y:` `Z:` as the file reads them, where the last accepted line ends                      |
| `M115`            | none  | Answers `FIRMWARE_NAME:Vertex FIRMWARE_VERSION:` and the build identifier                             |
| `M999`            | none  | Restart a toolhead latched in `ESTOP`. Only from `IDLE`                                               |
| `UPDATE_TOOLHEAD` | none  | Write the toolhead image the main board carries, from `INIT`, `IDLE` or `ERROR` ([update](update.md)) |

### 3.5 Temperature

| Command                  | Words                | Behaviour                                                                                |
| ------------------------ | -------------------- | ---------------------------------------------------------------------------------------- |
| `M104`                   | `T0 S`               | Set the hotend target, 0 without `S`. It acts when read, ahead of the moves still queued |
| `M109`                   | `T0 S`               | Set it after the moves end; answered within 2 °C of it, at once under 50 °C              |
| `M105`                   | `T0`                 | `ok T:200.1 /200.0 B:60.0 /60.0`, without the part of a heater with no reading           |
| `M140`                   | `S R`                | Set the bed target, 0 without a value. It acts when read                                 |
| `M190`                   | `S R`                | Set it after the moves end; answered within 2 °C of it, at once under 35 °C              |
| `SET_HEATER_TEMPERATURE` | `HEATER=`, `TARGET=` | As `M104` with `HEATER=extruder`, as `M140` with `heater_bed`                            |
| `TURN_OFF_HEATERS`       | not read             | Both targets 0                                                                           |
| `PID_CALIBRATE`          | `HEATER=`, `TARGET=` | Tune a heater, both words required. Answered with the gains when the relay ends          |
| `SAVE_CONFIG`            | not read             | Write the bed mesh, or the calibrated gains, which resets the board                      |

`PID_CALIBRATE` is taken in `IDLE` with nothing under way and both heaters off, and holds the line
as `M109` does. The heater is at full power under the target and off over it, 1 °C each side; the
first cycle is dropped and the next three give the gains by Ziegler and Nichols, on the scale of
Klipper. The bed takes no derivative and three times the integral of that formula
([ADR 0033](../adr/0033-gains-of-the-bed.md)). The answer is `// PID_CALIBRATE: kp= ki= kd=` and `ok`, with the heater off.
`TURN_OFF_HEATERS`, a stop, a lost target or 20 minutes end it. A gain over 1000 is refused and
not kept.

`SAVE_CONFIG` writes a bed mesh that is not stored yet, with the heaters on and no reset
([bed mesh](bed-mesh.md) §4). For the gains it is taken in `IDLE` with one calibrated since boot, nothing under way and both
heaters off. It changes the gains and no other value, and the board reads them after its reset
([configuration](configuration.md) §4).

A target above 0 needs the toolhead up and out of `ESTOP` and `ERROR`, and that of the hotend needs
it synchronised too. A bed target above 0 is `!! rejected` while flash is being written. A tool other
than `T0` and a heater other than `extruder` and `heater_bed` are `!! unsupported`.

### 3.6 Ignored

These are answered `// ignored:` with the word, then `ok`, and their words are not read: `M73`,
`EXCLUDE_OBJECT_DEFINE`, `EXCLUDE_OBJECT_START` and `EXCLUDE_OBJECT_END`.

### 3.7 Jobs from the SD card

| Command             | Words       | Behaviour                                                                        |
| ------------------- | ----------- | -------------------------------------------------------------------------------- |
| `SDCARD_PRINT_FILE` | `FILENAME=` | Start the file, from the root of the card. Quotes allow spaces. Only from `IDLE` |
| `CANCEL_PRINT`      | not read    | End the job: the move under way is braked and what is queued is dropped          |
| `SDCARD_RESET_FILE` | not read    | Forget the file and the result of the job that ended                             |

A name with `..` or a backslash is `!! parse`. The file is read line by line as a third console, with
its own distance modes and feed; comments are dropped before the limit of 95 characters. `M25` and
`M24` pause and resume it, with the head where it stops. What the job becomes is in
[state](state.md) §8.

- `M0`, `M600` and `PAUSE` in a file pause it, and their words are not read. A pause in a file, `M25`
  included, waits for the moves before it; `M25` of a console brakes at once.
- `G2`, `G3`, `G10`, `G11` and `G20` in a file end the job.
- Any other command of the file that is not in this document is said as
  `// unknown command at line N: NAME`, and the file goes on.
- Any other `!!` answer to a line of the file, or a `!!` notice, ends the job. So do `SAVE_CONFIG`,
  `PID_CALIBRATE`, `BED_MESH_CALIBRATE`, `BED_MESH_PROFILE REMOVE=`, `Z_OFFSET_APPLY_ENDSTOP`,
  `UPDATE_TOOLHEAD`, `M998` and
  `M999` in a file.
- A console takes, while a job runs: `M112`, `M25`, `M24`, `CANCEL_PRINT`, `M104`, `M140`, `M106`,
  `M107`, `M220`, `M221`, `M204`, `SET_VELOCITY_LIMIT`, `M900`, `SET_PRESSURE_ADVANCE`, `SET_GCODE_OFFSET`,
  `Z_OFFSET_APPLY_ENDSTOP`, `M105`, `M114`,
  `M115`, `TURN_OFF_HEATERS` and the ignored lines. Any other line is `!! busy`. One that needs room
  in the queue waits ahead of the next line of the file.
- An `M104` or `M140` of a console replaces the target that an `M109` or `M190` of the file waits for.

### 3.8 Bed mesh

| Command              | Words                      | Behaviour                                                                                              |
| -------------------- | -------------------------- | ------------------------------------------------------------------------------------------------------ |
| `BED_MESH_CALIBRATE` | `PROBE_COUNT=`, `PROFILE=` | Start probing a mesh by hand, of 4x4 points, or of 2 to 7 a side as `5` or `5,4`. `PROFILE` is ignored |
| `TESTZ`              | `Z=`                       | Move Z by this many mm, or by a sign                                                                   |
| `ACCEPT`             | not read                   | Keep the height of this point and go to the next                                                       |
| `ABORT`              | not read                   | Lift the nozzle and end without a mesh                                                                 |
| `BED_MESH_CLEAR`     | not read                   | Stop using the mesh                                                                                    |
| `BED_MESH_PROFILE`   | `LOAD=`, `REMOVE=`         | Use the mesh again, or forget it. The name is `default`; another, and `SAVE=`, are `!! unsupported`    |

`TESTZ Z=-` goes half way down to the nearest height tried at this point, and `Z=--` all of it; `+`
and `++` do the same upwards. None goes more than 0.2 mm, which is also the step with nothing tried on that
side. Each is answered `ok` when its move starts, and `// Z position: 0.000 --> 0.100 <-- 0.200`
follows at the end of it, with the nearest heights tried on each side. The start of a point is said as
`// bed mesh: point 1 of 16`, and the end as `// bed mesh: done` or `// bed mesh: aborted`. The heights are
in [bed mesh](bed-mesh.md) §3.

`BED_MESH_CLEAR` and `BED_MESH_PROFILE` wait for the moves before them. With no mesh, `LOAD` and
`REMOVE` are `!! no bed mesh`, and `BED_MESH_CLEAR` is `ok`.

### 3.9 Z offset

| Command                  | Words                       | Behaviour                                                                                       |
| ------------------------ | --------------------------- | ----------------------------------------------------------------------------------------------- |
| `SET_GCODE_OFFSET`       | `Z=`, `Z_ADJUST=`, `MOVE=1` | Set the adjustment of Z over the saved offset, or add to the present one, in mm. One of the two |
| `Z_OFFSET_APPLY_ENDSTOP` | not read                    | Mark the offset in use for the next `SAVE_CONFIG`                                               |

With `MOVE=1` Z goes there at once, which needs the three axes homed; without it the next line that names an axis
does. During a job the lines of the file do, `MOVE=1` or not. In a file `SET_GCODE_OFFSET` waits for
the moves before it. An offset over 1 mm is `!! travel`, and a refused line leaves it as it was. Any
other word is `!! unsupported`. What it does is in [bed mesh](bed-mesh.md) §5.

## 4. Scripts of the web interface

A script of `printer.gcode.script` is sent line by line, each after the `ok` of the one before,
and the first error ends it.

- A script with `M112` in any line is an e-stop, and none of its other lines is run.
- A script holds at most 511 bytes and a line 95 characters. A longer line is refused unless it
  has a comment.
- While a script runs another is answered `!! busy`, except a script of `M24`, `M25`, `M105` or
  `TURN_OFF_HEATERS` alone.
