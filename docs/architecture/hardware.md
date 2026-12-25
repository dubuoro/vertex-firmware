# Hardware

What is on the two boards, how they are wired, and what the silicon allows. Pin assignments
here are the authority for the firmware; a header that disagrees with a table is fixed before
anything is built on it.

Each table row carries a status. **Verified**: checked on the built board.
**Previous codebase**: taken from the earlier firmware and not yet checked on this hardware.

## 1. Main board

Home-built, around an ESP32-S3 module marked `ESP32-S3-N16R8`. There is no schematic; the
board as wired is the reference, and its pinout was verified on the working board.
The module was read with `esptool flash_id`: ESP32-S3 (QFN56) revision v0.2, 16 MB quad flash
at 3.3 V, 8 MB embedded PSRAM. The marking gives no module family (for example WROOM-1), so
none is recorded.

| Item       | Value                                         | Status   |
| ---------- | --------------------------------------------- | -------- |
| MCU module | ESP32-S3-N16R8: 16 MB flash, 8 MB octal PSRAM | Verified |
| Drivers    | 3 x TMC2209 (X, Y, Z), one shared enable line | Verified |
| Driver bus | Single-wire UART shared by the three drivers  | Verified |
| Bed heater | AOD4184 MOSFET module, gate on GPIO 38        | Verified |
| CAN        | SN65HVD230 transceiver module on GPIO 14 / 21 | Verified |

### 1.1 Pinout

| Signal                    | GPIO              | Notes                                                                 |
| ------------------------- | ----------------- | --------------------------------------------------------------------- |
| STEP_X / DIR_X            | 15 / 16           | Grouped per driver                                                    |
| STEP_Y / DIR_Y            | 6 / 7             |                                                                       |
| STEP_Z / DIR_Z            | 4 / 5             |                                                                       |
| DRIVER_ENABLE             | 8                 | One line for all three drivers, active low, no pull-up                |
| TMC_UART_TX               | 18                | To `PDN_UART` through 1 kOhm                                          |
| TMC_UART_RX               | 17                | To `PDN_UART` directly                                                |
| TOOLHEAD_CONSOLE_RX       | 9                 | Receives the toolhead's debug console line                            |
| TOOLHEAD_CONSOLE_TX_PARK  | 10                | Parks the unused transmitter of that UART off the shared line         |
| X_MIN / Y_MIN             | 11 / 12           | Normally closed to ground; DIAG is not used for homing                |
| Z_MIN                     | 13                | Normally closed to ground, or a probe                                 |
| CAN_TX / CAN_RX           | 14 / 21           | To the SN65HVD230 transceiver module                                  |
| BED_HEATER                | 38                | Gate of the MOSFET module, high is on; no pull-down on the main board |
| BED_THERM                 | 1                 | ADC1: NTC 100 kOhm B3950 to ground, 33 kOhm pull-up to 3.3 V          |
| NEOPIXEL                  | 48                | Status indicator                                                      |
| SD SCK / MISO / MOSI / CS | 39 / 40 / 41 / 42 | SPI                                                                   |
| USB D- / D+               | 19 / 20           | Console, flashing                                                     |

Status of the whole table: Verified. Free: GPIO 2 (ADC1), 43, 44. GPIO 43 and 44 are UART0 and
stay free so a serial fallback exists. GPIO 2 is the marker output of the phase 0 spikes. GPIO 9 and
10 are listed above for a toolhead console that the firmware does not use; they can serve as a UART
and are free for another purpose if one is needed.

### 1.2 Wiring facts

- No strapping pin (0, 3, 45, 46) carries a signal, so boot never depends on wiring.
- GPIO 39 to 42 are the external JTAG pins; the SD card uses them, so debugging goes through
  the built-in USB Serial/JTAG.
- Neither the heater gate nor DRIVER_ENABLE has a pull resistor on the built board (measured on 2026-11-22 with the
  power off): both float before initialisation and after a reset. With nothing driving it the gate read high on the
  logic analyser and DRIVER_ENABLE read low. It was decided that neither resistor is added for now; both can be
  added later.
- The MOSFET module of the bed has a pull-down of its own on its input. The level of GPIO 38 at reset
  with the module connected was not measured (#168).
- The driver UART has a 1 kOhm series resistor on TX and RX on the node directly. A single
  open-drain wire does not work: the ESP32's pull-up loses to three `PDN_UART` pull-downs.
- The three drivers start in the microstep their MS1 and MS2 pins give, which is X 1/8, Y 1/32 and Z
  1/64 on the built board (phase 0 report, experiment 7A). The firmware sets 1/16 on every driver
  over the UART at `INIT`, before the enable line is ever driven low, and the steps per millimetre of
  the configuration are those of 1/16 ([configuration](configuration.md) §1). A driver that does not
  answer or does not take the setup leaves the board in `ERROR`. The setup ends by clearing `GSTAT`,
  which the firmware reads afterwards to know that a driver lost it ([state](state.md) §3). The
  setup also selects the internal current reference (`GCONF.i_scale_analog` cleared), so the VREF
  potentiometer of a module does not scale the current. The sense resistors of the drivers of both
  boards are 0.11 ohm (confirmed on the built boards), which is what the conversion of the current
  into `IRUN` assumes. The motor current itself was not measured (#123).
- Direction polarity is per axis because reversed coils reverse the axis: X is inverted, Y and Z
  are not (Previous codebase).
- End stops are normally closed with the internal pull-up on, so a cut wire reads as pressed.
- The board has no physical e-stop input, fan outputs, probe input or power control pin; they may
  come later.

### 1.3 Silicon constraints

- ADC2 is unusable while WiFi is active, so the bed thermistor is on an ADC1 channel.
- GPIO 33 to 37 go to the octal PSRAM, 26 to 32 to flash, and 22 to 25 do not exist on this
  package. Usable: GPIO 0 to 21 and 38 to 48, minus the strapping pins and the USB data lines.
- The TWAI controller reads its own bits back on RX, even in self-test mode. With GPIO 14 and 21
  unconnected (no transceiver on the bench board) the node reaches bus-off after about 32 frames;
  a jumper from 14 to 21 stands in for the transceiver.
- The TWAI controller is CAN 2.0B without FD, so the toolhead's FDCAN runs in classic mode with
  8-byte payloads.

## 2. Toolhead board

A BTT EBB42 CAN v1.2. The vendor's schematic is identified in [references](../references/README.md),
and the pinout was tested on the board. The MCU is an STM32G0B1CBT6, the CB suffix (128 KB flash, LQFP48), not RE; the
pins that exist follow the package.

| Signal           | Pin                                                    | Status            |
| ---------------- | ------------------------------------------------------ | ----------------- |
| CAN              | FDCAN2, PB0 RX / PB1 TX                                | Verified          |
| Status LED       | PA13, also SWDIO                                       | Verified          |
| System clock     | 64 MHz through the PLL, from the 8 MHz HSE             | Verified          |
| CAN transceiver  | No enable or standby line                              | Verified          |
| Extruder driver  | PD0 STEP / PD1 DIR / PD2 EN                            | Verified          |
| Driver UART      | PA15, single wire: USART2, half duplex, pins swapped   | Verified          |
| Driver address   | TMC2209 UART address 0                                 | Verified          |
| Extruder steps   | 418.5 steps/mm at 1/16 microstep (209.25 at 1/8)       | Verified          |
| Extruder current | IRUN 600 mA RMS, IHOLD 300 mA RMS, not yet tested      | Previous codebase |
| Hotend heater    | PB13, PWM; 10 kOhm pull-down to ground on the board    | Verified          |
| Hotend sensor    | PA3, NTC 100 kOhm B3950 with a 4.7 kOhm pull-up        | Verified          |
| Fan 1 / fan 2    | PA0 / PA1, PWM                                         | Verified          |
| Accelerometer    | ADXL345 on SPI: PB2 MISO, PB10 CLK, PB11 MOSI, PB12 CS | Verified          |
| Probe header     | PB8 probe input, PB9 servo output                      | Verified          |
| I2C header       | PB3 SCL, PB4 SDA                                       | Verified          |
| RGB header       | PD3                                                    | Verified          |
| Endstop socket   | PB7, PB6, PB5                                          | Verified          |

- The fans are driven at 100 Hz, PA0 by LPTIM1_OUT and PA1 by TIM15_CH1N, both AF5 (DS13560
  table 13): TIM2, which the two pins also reach, is the time base. On the built machine PA0 drives
  the part cooler and PA1 the hotend fan (verified). The part cooler starts from rest at a duty of
  10% with no kick, and at 4% after 50 ms of full duty or 100 ms (ten starts of ten each); at 2% it
  stops after the kick. It was decided to run with a minimum of 5% and a kick of 80 ms (#260).
- The board has two CAN peripherals and uses the second. FDCAN1 is what most documents show; the
  wrong peripheral looks like a dead bus with every voltage correct.
- The LED shares PA13 with SWDIO: free over DFU, a conflict with a probe attached. It lights with the
  pin high. The firmware drives it with the state of the toolhead ([state](state.md) §5), so a probe
  attaches only under reset while the image runs.
- The analyser reaches the pins of the probe, I2C and RGB headers: PB8, PB9, PB3, PB4 and PD3. The
  phase 0 spikes drove PB3, PB4 and PB9 as outputs and read them on the analyser (Verified as
  outputs; the pinout of the board gives them no other function). PA13, the LED, and PD0, the real
  STEP, reach no header, so a mirror on one of those pins stands in for them. The socket of PB7, PB6
  and PB5 is unused and poor for the analyser.
- The pins of the headers have no function in the firmware. The bench image drives PB3 as a mirror
  of the LED, PB4 as a mirror of the extruder STEP and PD3 as a mirror of the
  hotend gate PB13. The heater terminal is at the supply voltage: an analyser is not put on it.
- At 418.5 steps/mm the design rate of the extruder, 13,000 steps/s at 1/16 microstep, is 31 mm/s of
  filament; 1/8 microstep gives the same speed at half the step rate.
- The Cortex-M0+ has no FPU; every float operation is emulated in software.

## 3. TMC2209 STEP and DIR timing

From the TMC2209 datasheet, rev 1.09 (2023-02-16), section 13.1, page 63; the file is identified in
[references](../references/README.md). Only rising STEP edges are active (`DEDGE` = 0).

| Parameter         | Datasheet                                         |
| ----------------- | ------------------------------------------------- |
| STEP minimum high | max(t_FILTSD, t_CLK + 20), typical 100 ns         |
| STEP minimum low  | max(t_FILTSD, t_CLK + 20), typical 100 ns         |
| DIR to STEP setup | 20 ns                                             |
| DIR hold          | 20 ns                                             |
| Spike filter      | 13 ns minimum, 20 ns typical, 30 ns maximum       |
| STEP frequency    | At most f_CLK / 2 at maximum microstep resolution |
| Full-step rate    | At most f_CLK / 512                               |

- t_CLK is the driver's clock period. The internal oscillator is factory-trimmed to 12 MHz
  (page 74), which gives a minimum of about 103 ns; an external clock of 8 to 13.4 MHz changes
  it.
- The driver, not the step generator, bounds the step rate: at 12 MHz, 23.4 kHz at full step
  and 375 k microsteps/s at 1/16.
