# Phase 1: Foundations and CI

Status: DONE (2026-12-14)

Closed on 2026-12-14: every row of the exit criteria holds, as listed in "Exit criteria". What was
left open is in "Carried forward".

## Scope

Production foundations that every later phase builds on, and the checks that keep them true.
Unlike phase 0, the code is production code and follows `docs/architecture/conventions.md`.

- `core` types: `Status`, assertions, `Tick` and `Ticks` (ADR 0005).
- `hal` seams as pure abstract interfaces, with host fakes.
- Host build and green CI.
- Mechanical enforcement of the language subset (#36), of ISR-safe placement (#38) and of rule 2,
  no flash write while the machine moves (#35).
- Walking skeleton (#30): boot into IDLE, CAN heartbeat with the version handshake, one G-code
  line moving one XYZ axis, e-stop on both boards.

The exit criteria are in `README.md`.

## Exit criteria

| Criterion            | How it holds                                                                  |
| -------------------- | ----------------------------------------------------------------------------- |
| `core` types (#69)   | `Status`, the assertions, `Tick` and `Ticks`, with `test_tick` among others   |
| `hal` seams (#70)    | Host fakes and contract tests; `check_layering` keeps vendor headers below    |
| CI (#71)             | `check_all.py`, `pio test -e native-test` and each image built, on every push |
| Language (#36)       | `-Werror`; `double`, forbidden headers and heap calls fail the checks         |
| ISR-safe (#38)       | `check_isr_safe` and `check_iram` in CI; the regression on the bench, below   |
| Flash gate (#35)     | ADR 0014; a write during a move refused and a wrapped call trapped, below     |
| Skeleton, host (#30) | `test/test_skeleton`                                                          |
| Skeleton, bench      | The runs of 2026-12-13 and 2026-12-14, below (#30, #74, #75)                  |

## Built

- `core`: `VERTEX_ASSERT` and `VERTEX_ALWAYS_ASSERT` with a failure hook that each image defines (#69),
  `EstopLatch` (a load and a store, since the Cortex-M0+ has no compare-exchange), and the `Status`
  values the seams and the skeleton need.
- `hal`: seven seams for the skeleton and the serial console, with host fakes and contract tests
  (#70): `ITickSource`, `ICanBus`, `IDriverEnable`, `IWatchdog`, `IBoardReset`, `IStepOutput`,
  `IBlobStore`, `IConsole`.
- Language subset (#36): `tools/check_heap_token.py` for `new`, `delete` and the `malloc` family in
  `lib/` and `targets/`, and `test/heap_trap.hpp`, a host trap on the global `operator new` that a
  test arms once the composition root has finished.
- Walking skeleton on the host (#30): `proto` messages and the handshake of equal builds (ADR 0013),
  `gcode` for `G0`/`G1` and `M112`, `motion::AxisMove` (one axis, one trapezoid, to be replaced in #72),
  `toolhead::Toolhead` and `app::MainBoard`. `test/test_skeleton` runs both boards on the virtual bus:
  boot to IDLE, a move counted in step edges, the e-stop from the console and from the toolhead, a
  stop through a bus-off, the reset of a latched toolhead, and no allocation after initialisation.
- The build identifier (#73): `tools/build_id.py` hashes the firmware sources, `tools/pio_build_id.py`
  writes it under `.pio/generated/` for every environment, and `core/BuildId.hpp` exposes it. A
  change of a lib file recompiles the ESP32-S3 image in 4.4 s.
- The stepper drivers over the UART (#74): the `hal::IDriverBus` seam is bytes only, and the protocol
  and the setup of a TMC2209 are `proto::Tmc2209`, integer only and the same on both boards, tested
  against a fake of three drivers that start in the microstep of the board. `MainBoard::init` sets 1/16
  and the current on X, Y and Z and refuses to leave `INIT` if one does not take it. The lanes of the
  step bytes follow the routing that the step spike measured (STEP on bits 0 to 2, DIR on 3 to 5).
- First part of the ESP32-S3 platform code (#74), built and not run on the board: `DRIVER_ENABLE`,
  the tick source, the USB serial console over `core::LineBuffer`, the task watchdog, the reset, the
  read of the two configuration copies and `vertex_assert_failed`, with `partitions.csv`,
  `sdkconfig.defaults` and `VERTEX_RAM_CODE`. `check_iram` reports the disable path and the assert
  handler in IRAM with no flash read; a call through `hal::IDriverEnable` reads its table in flash,
  which `check_iram` does not follow (#38).
- The driver UART of the main board (#74), built and not run on the board: UART1 at 115,200 baud on
  GPIO 18 and 17, with the echo of the single wire compared and discarded.
- CAN of the main board (#74), built and not run on the board: the TWAI node at 1 Mbit/s on GPIO 14
  and 21 with its interrupt safe with the cache off, `core::SpscRing` for the frames received and
  `core::TxWindow` for the transmit buffers, which frees the frame a bus-off loses without a report
  (the case of #51, tested on the host and not reproduced on the bench). `hal::ICanBus` states that a
  recovery takes time. The receive interrupt sets the latch and aborts the step stream on an `ESTOP`
  before the frame goes into the ring (state §4, #87), so a full ring cannot lose it; the drivers are
  disabled by the state task on its next pass. Any other frame into a full ring is dropped without a
  count (#88).
- The step output of the main board (#74), built and not run on the board: the ring of ADR 0002 on
  the LCD_CAM and GDMA, one descriptor for each buffer, the fill in the interrupt on core 1, an abort
  that forces the STEP pads low first, and a stream that runs dry stopped and counted (#90). The ring
  and its descriptors are 65 KB of internal RAM. `check_iram`, run by hand on an image linked only
  for the check, reports `abort`, the two callbacks and `AxisMove::fill` in IRAM with no flash read;
  `tools/iram_symbols.txt` stays empty until the composition root links them (#74). It does not
  follow the call of the filler, which is a function pointer and a context in DRAM and no longer a
  virtual call (#91). The cost of the fill with the
  integer square root is not measured. The steps are not counted by the PCNT, and the position after an
  abort is not recovered (#32).
- The composition root of the main board (#74), built and not run on the board: `app_main` makes
  the platform of each seam and runs `MainBoard` on core 0 once each millisecond, with the boot lines,
  the last assertion record and each change of state on the console. The watchdog timeout is the 5 s
  default of ESP-IDF until it is measured (#26). A step output that stops by itself during a move
  raises the e-stop (#90), and a failed assertion aborts the stream, sets the latch and stays halted
  with the two timer-group watchdogs fed by the halt loop, on both boards: a reset would float
  `DRIVER_ENABLE` for about 0.95 s (ADR 0015, #93). Not run on a board.
- `tools/check_iram.py` runs in CI on the ESP32-S3 image with ten functions of the step path, the
  stop and the CAN interrupt (#38). The CAN receive callback is not listed.
- `tools/make_config_blob.py` makes the configuration blob of the bench from
  `tools/config_bench.json`, whose values are not verified on the machine; a test on each side holds
  the same bytes.
- The configuration holds a run and a hold current for each axis and for the extruder, in place of
  one current with the hold at half of it: format version 2, 179 bytes, with no migration since no
  board holds a blob.
- The image of the composition root is 304 KB of flash and 84 KB of static RAM.
- The platform code and the composition root of the toolhead (#75), built and not run on the board:
  64 MHz from the crystal, the tick on TIM2 extended to 64 bits (`core::TickExtender`), the extruder
  enable on PD2, FDCAN2 at 1 Mbit/s, whose receive interrupt empties the FIFO into a ring, trips the
  latch and cuts the extruder on an `ESTOP` (#87), the independent watchdog at the 1 s of the spikes (#26), the reset and `vertex_assert_failed` (#93). The image is
  linked behind the bootloader and its upload by PlatformIO is refused. It does not read the request
  for the bootloader (#95), and the heater pin is not configured.
- The toolhead image is 8,656 bytes of flash and 408 bytes of static RAM, with no double-precision
  routine and no allocator linked.
- The console command `M999` sends the `RESET` of the toolhead from the `IDLE` of the main board
  (#75), tested on the host. The handshake after that restart is not repeated (#98).
- The toolhead shows its state on its status LED (`toolhead::statusLedLit`, tested on the host), the
  bench having no SWD probe, so that its stop and its restart can be seen (#75).
- The runbook of the bench run is [01-bench-runbook](01-bench-runbook.md). The checks of #35, #87, #90, #91 and #93 are
  in [01-bench-runbook-safety](01-bench-runbook-safety.md) and need the bench environments of #106.
- A review of these found that the runbook wrote the toolhead's image with the old launch stub still
  valid and read little of it back, and that a second run would have written over the backup of the
  first; both are changed. A toolhead halted by an assertion now lights its LED, and the test that
  `M999` sends nothing during a move now has a latched toolhead to restart (#75).
- The bench run of the skeleton passed on 2026-12-13 at `58bdaf6` (#30, #74, #75, #89); its numbers
  are in "Measurements". The stop of the extruder driver was seen in the state of the toolhead, not
  at PD2, which reaches no header.
- The bench environments `esp32s3-bench` and `stm32g0-bench` (#106), run on the boards on 2026-12-13:
  the fault commands of the safety runbook, a decorator of the console on the main board and a bench
  frame on the toolhead, with the TWAI loopback to send an `ESTOP` into the node's own receive
  interrupt. The production images hold no symbol of it, and CI builds both.

## Measurements

- What the ESP32-S3 image writes to flash on its own (#35), read from the `sdkconfig` and the symbols
  of the linked `esp32s3` image, not observed on the board. The image links no `esp_flash` write or
  erase, no `esp_partition` write, and nothing of NVS, WiFi, radio calibration or core dump: the
  application writes no flash, and the link-time wrap has no caller to cover. The brownout handler
  sends a reset command to the flash chip, which is not a write. What the bootloader and the start-up
  of the flash driver write before `app_main`, such as a status register of the chip, was not checked.
- `sdkconfig` keeps the WiFi settings in NVS and the storage of the radio calibration enabled, so both
  are expected to write once the network starts; they are decided with the network.
- The paths that escape the wrap (ADR 0014) were read from the `esp32s3-bench` image, the one that
  links a writer (`esp_flash_write` and `esp_flash_erase_region`). The direct references to them are
  the two wrappers and the `!erase raw` command, which bypasses the wrap on purpose: no call inside
  the object file that defines them escapes it. Calls through a pointer are not followed, and the
  list is read again when the network adds writers.

- Walking skeleton on the bench (2026-12-13, `58bdaf6`, motor supply 12 V, one unloaded motor on X,
  analyser at 4 MHz): a move of one turn there and one back gave 3,200 STEP_X edges each, with no
  reset. `M112` about 5 s into a move stopped it after 3,986 edges, with `DRIVER_ENABLE` high 1.2 ms
  after the last one. At a reset of the main board, STEP and DIR show one pulse of about 120 ms with
  `DRIVER_ENABLE` high.
- PB13 of the toolhead: 10 kOhm to ground with the power off, 0 V with the image running (#97). The
  level during a reset was not measured.
- Safety runbook on the bench (2026-12-13, `865bbb4`, `-bench` images, D7 on PB3). The toolhead lit
  its LED 0.11 ms after `DRIVER_ENABLE` rose with its state task stalled, and the main board took an
  `ESTOP` in its receive interrupt with its state task stalled for 50 ms (#87). A write during a move
  was refused at the gate and at the wrapped ESP-IDF call (#35). An erase with no lock during a move
  left the cruise intervals between 1.25 and 1.25025 ms (#91). A toolhead halted by an assertion
  stayed lit for 56 s, and a main board stayed halted for about 51 s with `DRIVER_ENABLE` high (#93).
- Not met: with a dry step ring `DRIVER_ENABLE` rose 29 ms after the last step, not within one pass
  (#90); a main board halted by an assertion sent no `ESTOP` (#114).
- Checks C and F again, on the bench (2026-12-14, `-bench` images). On `56e31a2` a stall of 15 ms
  stopped nothing, and with a dry ring `DRIVER_ENABLE` rose 1.5 ms after the last step (#90). On
  `04bc517` the toolhead LED lit 37 ms after the last step of an assertion in the state task and 33 ms
  after that of one in an interrupt, with `DRIVER_ENABLE` high to the end of each 60 s capture
  (#114, #93). In one of these runs the LED went dark for 14 us right after it lit; not
  investigated.
- The flash regression (#38), on the bench (2026-12-14, `21b8c1b`, `-bench` images, a move of 16,000
  steps). Three erases of a written sector took 25.8 to 27.2 ms, the fill interrupt ran 55 to 58
  times during each with no gap over 512 us, and the cruise intervals stayed between 1.25 and
  1.25025 ms. With the fill left in flash, the control, the interrupt watchdog reset the board at the
  first erase, after about 4,100 steps; the control carried the build identifier of the other image,
  so that the toolhead was not flashed again.
- The erase of check E of 2026-12-13 was of a blank sector, which this flash erases in under 0.4 ms:
  it did not test the fill through an erase (#91). The run above does.

## Bugs found

- A main board halted by a failed assertion does not tell the toolhead, which stays in `IDLE`,
  against ADR 0015. Found by check F of the safety runbook; a task of the other core now sends the
  `ESTOP` (#114). Its first wait was `vTaskDelay`, and check F showed that it never ended after an
  assertion in an interrupt of core 0, the core that alone advances the tick count; a hardware timer
  wakes it now.

- `AxisMove::fill` computed the step times in `float`, in what is the step interrupt on hardware,
  where the ESP32-S3 cannot use the FPU (ADR 0002). It was found by reading the code, before the
  step output existed. `plan` now leaves integer constants and `fill` uses those alone, checked on
  the host against the former formula within 3 ticks (#89).
- The `float` step times also crowded the steps of a long move: in one of 150 s at 8,000 steps/s
  two steps came 188 ticks apart where the period is 250. The deceleration now mirrors the
  acceleration about the line of the cruise, and a move of 2,000 s or more is rejected (#89).
- A review of the step output found three more. A move was ended 64 fills after its last pulse,
  with that pulse still in the ring, which the fake did not model; it now waits for
  `STEP_DRAIN_FILLS` and the fake runs a buffer behind (#30). The end of the cruise, in `float`,
  put the last two steps of some moves on one tick and lost one; it is counted in integers (#89).
  A move read in the same pass as an e-stop started the stream and enabled the drivers until the
  end of the pass; it is refused while the latch is set (#30).
- The sources of the ESP32-S3 image compiled as gnu++26 and not as C++17: ESP-IDF adds its own `-std`
  and PlatformIO dropped the second copy of the project's, which left ESP-IDF's last. It showed when
  `esp_twai.h` failed on `hal/assert.h`. `core/Status.hpp` now asserts the standard (#85).
- A review found that an `ESTOP` accepted by the controller and lost in a bus-off was not sent again,
  by either board: the fake bus lost no frame, so no test saw it. A board that sees its controller
  bus-off now sends it again, tested on the host in both directions.

- A review of the composition root found that `check_iram` read a name only up to its first `>`, so
  it passed over a template in flash, and used the generic Xtensa `objdump`; the one of the ESP32-S3
  also reads across the padding after a jump, with 9 branch targets not decoded in the 22 functions
  walked, and the check now decodes again from each (#38); that a current
  above the full scale of the drivers, about 1.77 A with 0.11 ohm, was cut to it in silence, now
  refused; that an assertion before the state task started its watchdog left the board halted, with
  no panic in the build (#93); that a drained move whose stream then ran dry was an e-stop (#90);
  and that a number too large for the blob ended the script in a traceback (#74).

- A review of the toolhead's platform code found that the record of a failed assertion was in the RAM
  that Katapult clears on a reset, now in a region of its own at 0x20000400 (#75), and that the
  toolhead read its clock only with the link up, which would lose a wrap of the counter each 35.8
  minutes, now read at every pass and tested on the host (#75). The handler now masks the interrupts.
- The heater gate of the toolhead, PB13, floats while the application runs. It was decided to leave
  it so until phase 7, with the heater disconnected (#97).

## Architecture changes

- `time` and `hardware` gave 8 MHz as the system clock of the toolhead, which is its crystal. The
  firmware runs it at 64 MHz, the clock of every measurement of the phase 0 spikes on the toolhead.

## Carried forward

- Issue #72: the planner and generator of ADR 0007 in place of `AxisMove`. The cost of the fill with the
  integer square root was not measured.
- Issue #32: the position after an abort, with homing and probing.
- Issue #26: the watchdog timeouts, which are the 5 s of ESP-IDF on the main board and the 1 s of the
  spikes on the toolhead.
- Issues #88 and #110: a CAN frame dropped on a full ring is not counted, on either board.
- Issue #95: the toolhead application does not enter the bootloader on request.
- Issue #98: a toolhead restarted by `M999` stays in `INIT` until the main board restarts.
- Issue #117: what ESP-IDF writes to flash with the network up, and what runs before `app_main`.
- Issue #118: the flash gate of the toolhead.
- Issue #120: `check_iram` does not cover the CAN receive callback.
- No issue: the heater gate of the toolhead floats, to be designed in phase 7 with the heater
  disconnected until then (#97, closed); the 14 us for which the LED went dark in one run.
