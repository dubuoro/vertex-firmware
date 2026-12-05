# 0014. Flash writes: a lock shared with motion, taken at one gate and at the ESP-IDF write functions

Status: Accepted
Date: 2026-11-29
Related: #35, #38, #91, [ADR 0002](0002-step-generation.md), [ADR 0004](0004-global-state-model.md),
[ADR 0009](0009-flash-layout.md), [storage](../architecture/storage.md)

## Context

Non-negotiable 2 forbids an internal flash write while the machine moves, since a write suspends both
cores, and only convention holds it. The step spike measured a lookahead floor of 14 of 64 buffers
and a gap of 25.7 ms through a write when something was not safe with the cache off, and a sector
erase takes 18.7 ms ([storage](../architecture/storage.md) §3).

The firmware of phase 1 reads the flash and does not write it. The core dump to flash is disabled,
and no initialisation of NVS or of WiFi was found in the sources. `sdkconfig` leaves the storage of
the WiFi settings in NVS and of the radio calibration enabled, so ESP-IDF is expected to write on
its own once the network starts. Writes are expected later from the configuration, the print state,
the web files and the update, some of them from tasks other than the state task.

Alternatives considered:

- **The gate asks whether the machine moves,** through an interface that `app` implements: the
  smallest, but a move can start between the question and the write unless every write runs in the
  state task, which nothing enforces.
- **A check inside the platform code of the main board:** little code, but the rule is out of reach
  of the host tests and each new writer repeats it.
- **A refused write kept and made later:** needs a queue and a buffer for the data, with no writer
  yet to size them.
- **A trap that only watches for writes outside the gate:** a write made while stopped would pass
  with no hold on the lock, and a move could start under it.

## Decision

A lock in `core`, `FlashInterlock`, is held either by motion or by flash writes, never by both, and
neither side waits for it: a claim that cannot be taken returns `Status::Rejected`. Every flash write
goes through `storage::FlashGate`, over a new seam `hal::IFlash`, and on the main board the ESP-IDF
write and erase functions are wrapped at link time to take the same lock.

- **Motion** is a running step stream, not the state `ACTIVE`. The state task claims the lock before
  it starts the stream and releases it only after it reads the stream as not running. An interrupt
  that aborts the stream releases nothing.
- **Flash claims are counted,** so the claim of the wrapper nests inside that of the gate, and two
  writers do not refuse one another. ESP-IDF serialises the operations themselves.
- **The gate** holds the lock for one operation at a time: the erase of one sector, or one write of
  at most a sector. A longer job is a series of operations, and a move may start between two of them.
- **The wrapper** refuses a write while motion holds the lock, returns an error to its caller, counts
  it and fails a `VERTEX_ASSERT`. It covers the writes that bypass the gate and those of ESP-IDF.
  Before the composition root hands it the lock, at boot, it lets writes pass.
- **ESP-IDF's own writes** are listed in the phase report. The two settings of the network are decided
  with the network.
- **Verification in phase 1** is the host tests, with a fake flash, and on the bench one deliberate
  bypass during a move. The soak with the network up waits for the network.

## Consequences

- The rule holds for any task that writes, with no order between the tasks to keep.
- A move is refused while a sector is erased, a few tens of milliseconds, and its sender repeats it.
  A writer is refused for as long as the stream runs. A save at a pause or at a change of layer needs
  the stream stopped ([storage](../architecture/storage.md) §5).
- Every path that starts motion claims the lock. There is one, in `app::MainBoard`; the planner of
  phase 2 (#72) keeps that single place. A test asserts that the stream never runs without the claim.
- The lock needs a compare-exchange, which the Cortex-M0+ of the toolhead does not have. The
  toolhead firmware writes no flash, and its gate is decided with its first writer.
- The link-time wrap does not reach a call made inside the object file that defines the function, nor
  the ROM functions. Which paths of the linked image escape it was not checked; the implementation
  lists them, and revisits this decision if one of them can run during motion.
- The extruder steps queued on the toolhead run behind the stream of the main board. Whether the
  release of the lock has to wait for them is decided in phase 6.
- Revisit if a writer cannot take a refusal, such as a component of ESP-IDF that fails for good on
  one, or if a write has to be made during motion.
