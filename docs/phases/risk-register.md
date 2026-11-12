# Risk register

The phase 0 spikes are chosen from this table. A risk is rated by how likely the assumption is
to be wrong and by what it costs to redo the work built on it if it is found late. The ratings
are the author's proposals and are revised as spikes report. The status column is history only
in the sense that it points at the issue; the numbers are in [00-spikes](00-spikes.md).

| Risk                                                                      | Likelihood | Cost if found late | Retired by | Status                  |
| ------------------------------------------------------------------------- | ---------- | ------------------ | ---------- | ----------------------- |
| Layered libraries do not build on the three images or do not hold layers  | Low        | High               | #2         | Done, ADR 0001          |
| Step generation: mechanism, clock, ring size, interrupt or task fill      | Medium     | High               | #12        | Experiments 1 to 3 done |
| TWAI on the main board                                                    | Medium     | Medium             | #17        | Cause found             |
| CAN link: clock sharing, extruder step delivery, protocol shape           | High       | High               | #19        | Open                    |
| Motion architecture: lookahead, pause and resume, PA, shaping, kinematics | High       | High               | #20        | Open                    |
| Hotend loop cost and local cut-off on the Cortex-M0+                      | Medium     | Medium             | #21        | Open                    |
| Main-board RAM, CPU, DMA and interrupt budget with everything running     | High       | High               | #22        | Open                    |
| G-code feed from the SD card under motion, with an upload                 | Medium     | Medium             | #23        | Open                    |
| Toolhead flash and RAM fit (128 KB), bootloader, update over CAN          | High       | High               | #24        | Open                    |
| Flash partitions, OTA rollback, resume after power loss against rule 2    | Medium     | High               | #25        | Open                    |
| Fail-safe and e-stop on both boards                                       | Medium     | High (safety)      | #26, #12   | Open                    |
| Moonraker subset for Mainsail: cost and required internal state           | Medium     | Medium             | #27        | Open                    |
| Global state model                                                        | Medium     | High               | #28        | Open                    |
| Signals not listed in `hardware.md`                                       | Medium     | Medium             | #29        | Open                    |

## Candidates without an issue yet

Opened when the phase that needs them is near, or earlier if a spike above points at them:

- TMC2209 single-wire UART with the motors running (error rate, latency) and sensorless
  homing (DIAG).
- ADC noise on the bed thermistor with WiFi and the heater PWM active.
- Float accumulation over a ten-hour print (host test).
- Logging and crash dumps that never block the motion path.
- Web assets: size, storage, HTTPS cost and several WebSocket clients under motion.
- Network security: who may send G-code to a printer on the LAN.
- A bench harness that checks step counts without the analyser (PCNT self-test), so spikes can
  become regression tests.
