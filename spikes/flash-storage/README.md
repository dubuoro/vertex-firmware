# Flash layout, OTA rollback and resume (issue #25)

Throwaway spike for the main board (ESP32-S3, 16 MB flash). The questions, pass criteria and the
measured results are in issue #25 and in `docs/phases/00-spikes.md`.

## Before you flash

Flashing needs approval for each run. Both environments erase the whole flash first
(`pio run -e <env> -t erase --upload-port COM5`), because the partition table differs from the
other spikes. Use the PC that has the board on COM5.

## Layout

| File                 | What                                                                 |
| -------------------- | -------------------------------------------------------------------- |
| `partitions.csv`     | The 16 MB layout proposed by the spike                               |
| `src/main.cpp`       | Both experiments, chosen by `FS_MODE` (environment)                  |
| `tools/log.py`       | Console logger that survives the resets (the USB port re-enumerates) |
| `tools/check_log.py` | Judges the log of the `ota` environment                              |
| `host/`              | Versioned blob and its host test (question 3), no board needed       |

## Experiments

- `ota` (`FS_MODE=1`): copies the image it runs into the other OTA slot and resets itself from an
  IRAM-safe timer at a random moment of the copy. Trials 0 and 1 are copies without a cut (the second one calibrates the duration on a slot that already holds an image), 2 to 25 cut anywhere in the copy, 26 to 36
  cut between the start of the image check and the end, trials 6, 12, 18, 24, 30 and 36 boot the new
  image and make it fail without confirming itself (reset or abort), to exercise the rollback.

  ```text
  pio run -e ota -t erase --upload-port COM5
  pio run -e ota -t upload --upload-port COM5
  python tools/log.py COM5 900 ota_log.txt SUMMARY
  python tools/check_log.py ota_log.txt
  ```

- `resume` (`FS_MODE=2`): cost of a 64-byte resume record, a 4 KB sector erase and an NVS blob
  commit; then 30 resets at random moments of the record log, each checked on the next boot.

  ```text
  pio run -e resume -t upload --upload-port COM5
  python tools/log.py COM5 240 resume_log.txt SUMMARY
  ```

- Host test of the versioned blob, any C++17 compiler:

  ```text
  g++ -std=c++17 -Wall -Wextra -Wconversion -Werror host/test_config_blob.cpp -o test_config_blob
  ```

## Limits

A reset is not a power cut: the flash chip keeps its supply and finishes the operation it was
running, so a write or erase torn by a real loss of power is not reproduced. The image copied is
the running one, so a different image is not exercised.
