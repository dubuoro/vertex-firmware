# Spike: build system layout

Throwaway. The question, the pass criteria and the verdict are in issue #2 and in
`docs/phases/00-spikes.md`; nothing here is promoted to production code.

A sample of the layer table (`core`, `hal`, `thermal`, `motion`, `toolhead`, `app`) as one
PlatformIO library per layer under `lib/`, built for the host, the ESP32-S3 (ESP-IDF) and the
STM32G0 (stm32cube), plus a Unity test.

Run from this directory, with `pio` from PowerShell:

```none
pio run -e native
pio run -e stm32g0
pio run -e esp32s3
pio test -e native-test
```
