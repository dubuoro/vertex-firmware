# Extruder driver on the toolhead (#228)

## Intent

The toolhead sets up its TMC2209 with the currents of the configuration of the main board and
enables it together with the drivers of the main board, so that the extruder motor turns with a
move. Without that setup the driver is never enabled.

## Approaches

- **A, chosen:** one message carries the currents and the enable state of the main board.
- **B:** only the currents are sent and the toolhead enables by itself at the first steps. After
  `M84` the extruder would stay energised.
- **C:** the driver is configured and never enabled. The motor cannot turn and the DIR cannot be
  checked.

## Design

**Message.** `DRIVER`, identifier `0x012`, main to toolhead, 5 bytes: run current in mA
(`uint16_t`), hold current in mA (`uint16_t`), flags (bit 0: the drivers are enabled). The main
board sends it in `IDLE` and `ACTIVE` after each `SYNC`, and at once when it enables or disables
its drivers. A toolhead that restarts is set up again within one period.

**Setup on the toolhead.** `proto::tmc2209::configure`, address 0, 1/16 microstep, sense resistor
0.11 ohm as a constant of the board. It runs when the currents differ from those applied or none
were applied, and never while the player has steps to make. A failure leaves the driver not
configured and disabled; the next message tries again. One transfer on the UART times out well
inside the watchdog of 100 ms, and the setup ends at the first failed one.

**Enable.** The toolhead enables when the flag is set and the driver is configured, and disables
when the flag is clear. It also disables on an e-stop, a reset, the request for the bootloader and
a link that goes down.

**Refusal.** A stream that reaches a driver that is not configured stops the player with a new
reason of `STREAM_STOPPED`, `NoDriver` (5), and the main board stops the print as for the other
reasons. The refusal does not depend on the enable flag: `DRIVER` has a lower bus priority than the
stream and may arrive after the anchor, well before the first step.

**UART.** A `hal::IDriverBus` of the toolhead on USART2, single wire and half duplex, with the TX
and RX pins swapped so that the peripheral drives PA15 (AF1, `USART2_RX`: datasheet DS13560 Rev 6,
table 13). There is no echo to discard.

## Verification

- Host: the message on the virtual bus; setup, enable and disable of the toolhead against a fake
  driver bus; a failed and an absent setup never enable; `NoDriver` stops the print.
- Bench, after approval: registers of the TMC2209 read back through a bench command; with the motor
  connected and no filament, the motor turns with a move, in the direction of positive E, and stops
  being energised on `M84`.

## Not in this work

- Watching the toolhead driver for a loss of power during a print, as the main board does with its
  own. To be opened as an issue.
- The other stop paths (#231).
