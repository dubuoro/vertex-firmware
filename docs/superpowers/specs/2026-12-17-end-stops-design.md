# End stops of the main board (#124)

Implements the platform side of [ADR 0017](../../adr/0017-homing-sequence.md).

- `EndStops` in the ESP32-S3 platform: GPIO 11, 12 and 13 with the internal pull-up, pressed at the
  high level.
- A rising edge of the armed switch calls `StepOutput::abort` from an IRAM interrupt on core 0
  (the service allocated with
  `ESP_INTR_FLAG_IRAM`). The handler reads the level again before it acts.
- A switch already pressed when it is armed fires at once.
- The switches are always available: an unwired input reads as pressed, so a homing fails after the
  back-off.
- A switch still pressed after the retract fails the homing (host test).

Verification: host test, both `esp32s3` builds, `check_iram`, `check_all.py`. The reading of the
switches and the interrupt are verified on the bench, after approval.
