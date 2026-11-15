# Print from SD with an upload running (issue #23)

Throwaway spike for the main board (ESP32-S3). The questions, the pass criteria and the measured
results are in issue #23 and in `docs/phases/00-spikes.md`. No motors and no step stream: it
measures the SD card and a G-code parser.

## Before you flash

Flashing needs approval for each run. The SD card is on GPIO 39 (SCK), 40 (MISO), 41 (MOSI) and 42
(CS) in SPI mode (`docs/architecture/hardware.md`); it must be FAT and have at least 110 MB free.
The environments that use the card leave a 48 MB `test.gco` on it.

## Environments

| Environment | What                                                                                 |
| ----------- | ------------------------------------------------------------------------------------ |
| `latency`   | Card info, sequential write, sequential read, and the paced reader with a writer     |
| `mixed`     | The paced reader and a writer back to back only; needs the `test.gco` of a prior run |
| `mixed_gap` | The same with a 2 ms pause after each written block                                  |
| `parse`     | G-code parse throughput, no card                                                     |

```text
pio run -e latency -t erase --upload-port COM5
pio run -e latency -t upload --upload-port COM5
python ../flash-storage/tools/log.py COM5 700 latency_log.txt SUMMARY
```

The logger is the one of `spikes/flash-storage`. Opening the port resets the board, so start it
right after the upload and not again.

## Limits

One card, 20 MHz SPI, FatFS with 16 KB clusters. The upload is simulated by a writer to a second
file, not by WiFi. The latency figures are upper bounds of power-of-two buckets, except the maxima.
