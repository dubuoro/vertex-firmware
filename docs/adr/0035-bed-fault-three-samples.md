# 0035. A fault of the bed is three bad readings in a row

Status: Accepted
Date: 2026-12-26
Related: #303, [safety](../architecture/safety.md) §2

## Context

With the sensor in place and the bed cold, single readings of the input jump from about 2,475 mV to
2,900 to 3,090 mV, past the limit of an open sensor at about 3,000 mV. Measured on the built board
on 2026-12-26, on `main` and on a branch of phase 8, most with the drivers energised or the WiFi
joining. The readings printed were hundreds of milliseconds apart or more. The source is not
determined. The protection stopped the board on one such reading.

## Decision

The main board reports a fault of the bed at the third bad reading in a row, of the ten
millisecond samples. The gate is low from the first. Every fault of the bed is counted so: open,
short, failed read, over temperature and runaway.

The alternatives were to filter the value, which moves the temperature the control reads, or to
leave the protection and look for the source in the hardware alone.

## Consequences

- A real fault stops the board 20 ms later than before, with no power on the bed meanwhile.
- Noise that lasts three readings still stops the board, as a broken sensor does.
- A sensor that gives two bad readings and a good one, over and over, is not reported. The gate is
  low on every bad reading, and the checks run on the good ones.
- The source of the noise stays to be found: #303 stays open for it. The hotend, read by the
  toolhead, is unchanged.
