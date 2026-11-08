# Hardware

What is on the two boards, how they are wired, and what the silicon allows. Pin assignments
here are the authority for the firmware; a header that disagrees with a table is fixed before
anything is built on it.

Each table row carries a status. **Verified**: the owner has checked it on the built board.
**Previous codebase**: taken from the earlier firmware and not yet checked on this hardware.

## 1. Main board

Home-built, around an ESP32-S3 module. There is no schematic; the board as wired is the
reference, and the owner has verified its pinout on the working board.

| Item       | Value                                         | Status            |
| ---------- | --------------------------------------------- | ----------------- |
| MCU module | ESP32-S3, 16 MB flash, 8 MB octal PSRAM       | Previous codebase |
| Drivers    | 3 x TMC2209 (X, Y, Z), one shared enable line | Verified          |
| Driver bus | Single-wire UART shared by the three drivers  | Verified          |
| Bed heater | External MOSFET, gate on GPIO 38              | Verified          |

### 1.1 Pinout

| Signal                    | GPIO              | Notes                                                         |
| ------------------------- | ----------------- | ------------------------------------------------------------- |
| STEP_X / DIR_X            | 15 / 16           | Grouped per driver                                            |
| STEP_Y / DIR_Y            | 6 / 7             |                                                               |
| STEP_Z / DIR_Z            | 4 / 5             |                                                               |
| DRIVER_ENABLE             | 8                 | One line for all three drivers, active low, external pull-up  |
| TMC_UART_TX               | 18                | To `PDN_UART` through 1 kOhm                                  |
| TMC_UART_RX               | 17                | To `PDN_UART` directly                                        |
| TOOLHEAD_CONSOLE_RX       | 9                 | Receives the toolhead's debug console line                    |
| TOOLHEAD_CONSOLE_TX_PARK  | 10                | Parks the unused transmitter of that UART off the shared line |
| X_MIN / Y_MIN             | 11 / 12           | Normally closed to ground, or DIAG                            |
| Z_MIN                     | 13                | Normally closed to ground, or a probe                         |
| CAN_TX / CAN_RX           | 14 / 21           | To the transceiver                                            |
| BED_HEATER                | 38                | External MOSFET gate, pull-down mandatory                     |
| BED_THERM                 | 1                 | ADC1                                                          |
| NEOPIXEL                  | 48                | Status indicator                                              |
| SD SCK / MISO / MOSI / CS | 39 / 40 / 41 / 42 | SPI                                                           |
| USB D- / D+               | 19 / 20           | Console, flashing                                             |

Status of the whole table: Verified. Free: GPIO 2 (ADC1), 43, 44. GPIO 43 and 44 are UART0 and
stay free so a serial fallback exists.

### 1.2 Wiring facts

- No strapping pin (0, 3, 45, 46) carries a signal, so boot never depends on wiring.
- GPIO 39 to 42 are the external JTAG pins; the SD card uses them, so debugging goes through
  the built-in USB Serial/JTAG.
- The heater gate needs an external pull-down: GPIOs float before initialisation.
- The driver UART has a 1 kOhm series resistor on TX and RX on the node directly. A single
  open-drain wire does not work: the ESP32's pull-up loses to three `PDN_UART` pull-downs.
- Direction polarity is per axis because reversed coils reverse the axis: X is inverted, Y and Z
  are not (Previous codebase).
- End stops are normally closed with the internal pull-up on, so a cut wire reads as pressed.

### 1.3 Silicon constraints

- ADC2 is unusable while WiFi is active, so the bed thermistor is on an ADC1 channel.
- GPIO 33 to 37 go to the octal PSRAM, 26 to 32 to flash, and 22 to 25 do not exist on this
  package. Usable: GPIO 0 to 21 and 38 to 48, minus the strapping pins and the USB data lines.
- The TWAI controller is CAN 2.0B without FD, so the toolhead's FDCAN runs in classic mode with
  8-byte payloads.

## 2. Toolhead board

A BTT EBB42 CAN v1.2 (owner). The MCU is an STM32G0B1CBT6, the CB suffix (128 KB flash, LQFP48),
not RE; the previous codebase got that wrong once and the pin availability follows the package.

| Signal          | Pin                         | Status                                       |
| --------------- | --------------------------- | -------------------------------------------- |
| CAN             | FDCAN2, PB0 RX / PB1 TX     | Previous codebase, measured on a v1.1        |
| Status LED      | PA13, also SWDIO            | Previous codebase                            |
| System clock    | 8 MHz HSE                   | Previous codebase, measured                  |
| CAN transceiver | No enable or standby line   | Previous codebase                            |
| Extruder driver | PD0 STEP / PD1 DIR / PD2 EN | Previous codebase, never verified on a motor |
| Driver UART     | PA15                        | Previous codebase, never verified            |

- The board has two CAN peripherals and uses the second. FDCAN1 is what most documents show; the
  wrong peripheral looks like a dead bus with every voltage correct.
- The LED shares PA13 with SWDIO: free over DFU, a conflict with a probe attached.
- The Cortex-M0+ has no FPU; every float operation is emulated in software.

## 3. TMC2209 STEP and DIR timing

From the datasheet (rev 1.09, as cited by the previous codebase; re-read before relying on it):

| Parameter         | Datasheet                          |
| ----------------- | ---------------------------------- |
| STEP minimum high | max(t_FILTSD, t_CLK + 20) ~ 103 ns |
| STEP minimum low  | as above                           |
| DIR to STEP setup | 20 ns                              |
| DIR hold          | 20 ns                              |
| Spike filter      | 30 ns maximum                      |

- The STEP bound depends on the driver's own clock; 103 ns assumes the internal 12 MHz
  oscillator, and an externally clocked driver changes it.
- The driver, not the step generator, bounds the step rate: f_CLK/512, about 23.4 kHz at full
  step and 375 k microsteps/s at 1/16.
