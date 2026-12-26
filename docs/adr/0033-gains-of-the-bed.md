# 0033. The bed takes no derivative and three times the integral of the relay formula

Status: Accepted
Date: 2026-12-26
Related: #263, [ADR 0032](0032-configuration-written-by-the-firmware.md)

## Context

The relay gave the bed Kp 25.514, Ki 0.322 and Kd 505.4 at 60 degC. With them it held 58.9 to
61.0 degC for 10 minutes, under the band of 59 to 61. With Kd 0 and Ki 0.966, the rule used on the
previous firmware of this plate, it held 59.2 to 60.7 degC with a peak of 60.8. One run of each.

## Decision

`PID_CALIBRATE` gives the bed the Kp of the formula, three times its Ki and no Kd. The hotend keeps
the plain formula, with which it met its limits.

The alternative was the plain formula on both heaters, with the gains of the bed corrected by hand.

## Consequences

- A calibration of the bed gives gains that held on the bench, with no hand work.
- The factor is from one plate at one temperature. Another bed revisits it.
