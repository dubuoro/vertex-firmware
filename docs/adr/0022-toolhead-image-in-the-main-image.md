# 0022. The main image carries the toolhead image and writes it

Status: Accepted
Date: 2026-12-22
Related: #212, [ADR 0010](0010-toolhead-update.md), [update](../architecture/update.md)

## Context

A change under `lib/` needs both boards flashed. The toolhead was updated by flashing a spike on the
main board, which overwrites the stored configuration. The protocol and the order of the writes were
decided in ADR 0010; where the image comes from, where the host side lives and what starts it were
not.

Alternatives considered:

- **A flash partition for the toolhead image:** the two versions could differ, and a mismatch is a
  boot failure.
- **An upload over the web:** the web interface has no file upload before phase 8.
- **The sequence in the platform code of the ESP32-S3,** as the spike: nothing of it is testable on
  the host.
- **An update started by the board itself on a mismatch:** it writes unasked, and can repeat without
  end with a bad image.

## Decision

It was decided on 2026-12-22 that the main image embeds the toolhead image of the same sources, that
the frames are built in `proto` and the sequence runs in `app`, and that the console command
`UPDATE_TOOLHEAD` starts it.

## Consequences

- One flash of the main board and one command update both boards, and the configuration is kept.
- The toolhead image is built before the main image, and a stale one fails the build.
- The main image grows by the size of the toolhead image.
- It would be revisited when the web interface uploads firmware, or if the toolhead image grows to
  matter in the size of an OTA slot.
