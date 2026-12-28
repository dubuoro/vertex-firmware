# 0039. A fault of the hotend is three bad readings in a row

Status: Accepted
Date: 2026-12-28
Related: #340, #303, [ADR 0035](0035-bed-fault-three-samples.md),
[safety](../architecture/safety.md) §2

## Context

The toolhead stopped the machine on one bad reading of the hotend sensor. On the built board, on
2026-12-28, homings with the hotend cold stopped 0.3 to 0.8 s after they started, as the motors were
energised, with a reading of 4095 kept by the toolhead. At rest 1,277 readings in 40 s stayed
between 3911 and 3917. A cold hotend reads some 160 counts, 130 mV, under the limit of an open
sensor, 4076. The carriage was seen not to move, which points to electrical noise; its source was
not measured.

## Decision

The toolhead reports a fault of the hotend at the third bad reading in a row, of the ten
millisecond samples, as the main board does for the bed. The gate is low from the first. Every
fault of the hotend is counted so: open, short, failed read, over temperature and runaway.

The alternatives were to filter the value, which moves the temperature the control reads, or to
leave the protection and remove the noise in the hardware alone, with a capacitor at the input or
another route of the cable.

## Consequences

- A real fault stops the board 20 ms later than before, with no power on the hotend meanwhile.
- Noise that lasts three readings still stops the board, as a broken sensor does.
- A sensor that gives two bad readings and a good one, over and over, is not reported. The gate is
  low on every bad reading, and the checks run on the good ones.
- The hotend fan runs from the first reading that is no temperature.
- A contact that opens for less than 30 ms is hidden. The bench image keeps the last bad reading
  (`!th adc`).
