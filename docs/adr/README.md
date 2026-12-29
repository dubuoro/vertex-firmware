# Architecture decision records

One short file per significant decision, numbered `NNNN-title.md`, written from
[0000-template.md](0000-template.md). A record is not edited after it is accepted; a later
decision supersedes it and says so in its `Status`.

| ADR                                                   | Title                                                                                       | Status             |
| ----------------------------------------------------- | ------------------------------------------------------------------------------------------- | ------------------ |
| [0001](0001-repository-layout.md)                     | Repository layout: one library per layer, one directory per image                           | Accepted           |
| [0002](0002-step-generation.md)                       | Step generation: a DMA-fed byte ring on the LCD_CAM peripheral                              | Accepted           |
| [0003](0003-machine-configuration.md)                 | Machine configuration: a validated binary blob that is the ceiling for the job              | Accepted           |
| [0004](0004-global-state-model.md)                    | Global state: one top-level state and orthogonal facets, with a lock-free e-stop latch      | Accepted           |
| [0005](0005-time-base.md)                             | Time base: a fixed 2 MHz tick on both boards, converted at the link                         | Accepted           |
| [0006](0006-extruder-step-delivery.md)                | Extruder steps: timestamped segments over CAN, stopped by a deadline on the toolhead        | Accepted           |
| [0007](0007-motion-architecture.md)                   | Motion: an incremental planner, a generator fed by a window of parts, and a mid-block pause | Accepted           |
| [0008](0008-main-board-resources.md)                  | Main-board resources: the whole print path on core 1, and budgets measured by a soak        | Superseded by 0037 |
| [0009](0009-flash-layout.md)                          | Flash layout: two OTA slots without a factory image, a log for the print state              | Accepted           |
| [0010](0010-toolhead-update.md)                       | Toolhead update: Katapult behind a launch stub that is written last                         | Accepted           |
| [0011](0011-web-interface-files.md)                   | Web interface files: a 4 MB partition, gzipped one by one, read through the cache           | Accepted           |
| [0012](0012-host-policies.md)                         | Host-side policies: the job values, the report of a limit, the toolhead's exit from ESTOP   | Accepted           |
| [0013](0013-link-messages.md)                         | Link messages: an identifier for each message and direction, equal builds at the handshake  | Accepted           |
| [0014](0014-flash-write-gate.md)                      | Flash writes: a lock shared with motion, at one gate and at the ESP-IDF write functions     | Accepted           |
| [0015](0015-assertion-halt.md)                        | A failed assertion halts the board with the watchdogs fed, and does not reset it            | Accepted           |
| [0016](0016-pause-brake.md)                           | A pause cuts the stream a few buffers ahead and brakes at the acceleration of the move      | Accepted           |
| [0017](0017-homing-sequence.md)                       | Homing is a sequence of legs run by the state task, with the reference at the trigger       | Accepted           |
| [0018](0018-minimum-block-time.md)                    | A block lasts at least 71 us at its nominal speed, so the parts ahead outlast a late pass   | Accepted           |
| [0019](0019-toolhead-hello-carries-its-state.md)      | The toolhead hello carries its state, and the main board repeats its hello                  | Accepted           |
| [0020](0020-console-flow-control.md)                  | The console takes one line at a time and answers when it is taken                           | Accepted           |
| [0021](0021-state-task-priority.md)                   | The state task runs above the tasks of the network                                          | Accepted           |
| [0022](0022-toolhead-image-in-the-main-image.md)      | The main image carries the toolhead image and writes it, for a console command              | Accepted           |
| [0023](0023-a-move-needs-the-toolhead.md)             | A move needs the toolhead: stopped with it gone, refused at rest                            | Accepted           |
| [0024](0024-toolhead-dropped-frames.md)               | The dropped frames of the toolhead have a message of their own                              | Accepted           |
| [0025](0025-toolhead-leaves-a-mismatch.md)            | The toolhead leaves the ERROR of a mismatch on a hello of its own build                     | Accepted           |
| [0026](0026-e-follows-the-block.md)                   | E follows each block of the plan, and leaves `motion` as step times                         | Accepted           |
| [0027](0027-pressure-advance-window.md)               | Pressure advance is smoothed, from parts already prepared                                   | Accepted           |
| [0028](0028-samples-of-the-advance.md)                | The smoothed E is sampled every 4 ms, in whole samples                                      | Accepted           |
| [0029](0029-main-board-says-it-is-starting.md)        | The main board says it is starting, and a heating toolhead stops on it                      | Accepted           |
| [0030](0030-fan-follows-the-move.md)                  | The part cooler follows the move it is written before                                       | Accepted           |
| [0031](0031-hotend-target-over-the-link.md)           | The hotend target repeats over the link, and its duty is made in software                   | Accepted           |
| [0032](0032-configuration-written-by-the-firmware.md) | The firmware writes the configuration on SAVE_CONFIG                                        | Accepted           |
| [0033](0033-gains-of-the-bed.md)                      | The bed takes no derivative and three times the integral of the relay formula               | Accepted           |
| [0034](0034-toolhead-flash-gate-deferred.md)          | The flash gate of the toolhead waits for the first writer                                   | Accepted           |
| [0035](0035-bed-fault-three-samples.md)               | A fault of the bed is three bad readings in a row                                           | Accepted           |
| [0036](0036-psram-for-network-and-planner-queue.md)   | The network and the planner queue take PSRAM                                                | Accepted           |
| [0037](0037-main-board-resources-soaked.md)           | Main-board resources: the print path on core 1, budgets measured on the product             | Accepted           |
| [0038](0038-code-read-from-psram.md)                  | The code is read from PSRAM, the constants from the flash                                   | Accepted           |
| [0039](0039-hotend-fault-three-samples.md)            | A fault of the hotend is three bad readings in a row                                        | Accepted           |
| [0040](0040-bed-mesh-in-the-planner.md)               | The planner corrects Z for the bed mesh                                                     | Accepted           |
| [0041](0041-bed-mesh-saved-with-the-heaters-on.md)    | The bed mesh is saved with the heaters on                                                   | Accepted           |
| [0042](0042-z-offset-ahead-of-the-queue.md)           | The Z offset enters at the planner, ahead of the queued lines                               | Accepted           |
