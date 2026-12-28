# Conventions

`.clang-format` is authoritative for layout. The rest is here.

## 1. Naming

| Kind                               | Convention       | Example                        |
| ---------------------------------- | ---------------- | ------------------------------ |
| Types (class, struct, enum, alias) | PascalCase       | `MotionPlanner`, `EStopReason` |
| Functions and methods              | camelCase        | `positionAt`, `beginHoming`    |
| Variables and parameters           | snake_case       | `start_time`, `axis_index`     |
| Private/protected members          | `snake_case_`    | `block_count_`                 |
| Constants (incl. `constexpr`)      | UPPER_SNAKE_CASE | `MAX_HOTEND_TEMP_C`            |
| Macros                             | UPPER_SNAKE_CASE | `VERTEX_ASSERT`                |
| Namespaces                         | lower_snake_case | `vertex::motion`               |

Files: PascalCase for a class, snake_case for free functions. Digit separators on large
literals (`48'000'000`). Namespaces mirror layers (`vertex::hal`, `motion`, `thermal`, `gcode`,
`app`, `storage`, `proto`, `web`), with `vertex::toolhead` for toolhead-specific code. The
layers and their ranks are in [overview](overview.md) §2.

## 2. Language subset

- C++17; exceptions and RTTI off everywhere.
- No heap after init. No `std::string`, `std::vector`, `std::function`, iostreams. The
  composition root may allocate at startup, before any task runs.
- `float` only in motion and thermal code (explicit single-precision maths); time is integer
  ticks.
- `enum class` everywhere, with an explicit underlying type on anything crossing the bus or
  reaching storage.
- `constexpr` over macros (macros only for assertions and vendor SDK bridges).
- `[[nodiscard]]` on anything returning a status.
- `static_assert` on size and alignment of every wire struct and persisted blob.

## 3. Errors

Fallible functions return `Status`, one project-wide enum (uniform call sites, small code on
the constrained target). A value comes back through an output parameter:

```cpp
[[nodiscard]] Status readTemperature(float& out_celsius);
```

## 4. Assertions

- **`VERTEX_ASSERT`**: compiled out in release; for invariants that hold unless the code is
  wrong (index past capacity, negative duration, pop after non-empty).
- **`VERTEX_ALWAYS_ASSERT`**: never compiled out; a few safety-critical single comparisons
  off the motion path (heater duty range, thermal state consistency, e-stop pin mask).
- A failing assertion **cuts the hardware, then records, then halts** (halting first leaves
  heaters at duty with no controller): trigger e-stop, store id and location, latch error. The halt
  is final: the loop feeds the watchdogs and only the reset button or a power cycle leaves it, since
  a reset of the main board floats `DRIVER_ENABLE` for about 0.95 s
  ([ADR 0015](../adr/0015-assertion-halt.md)).
- Never inside the step interrupt or per-step inner loop, even in dev builds (a branch
  perturbs the timing measured). Check at the producer instead.

## 5. Strong types and structure

- **Strong types** for ticks, mm, steps, °C, mm/s: single member, `constexpr` ops, explicit
  constructor, no implicit conversion, `static_assert`ed zero-cost. They make mixing mm with
  steps or seconds with ticks unwritable across two boards. Dimensionless values (counters,
  indices, ratios, gains) are not wrapped.
- **Interfaces** are `I`-prefixed, pure abstract, protected non-virtual destructor. Hardware
  interfaces live in `hal/`; a module seam lives with its owner (`app::IMotionControl`,
  `motion::IExtrusionSink`, `gcode::IJobCommandSink`).
- **Two-phase init**: constructors cannot fail; `init()` returns `Status`.
- **No singletons or global objects with constructors**; the root wires by reference. Sole
  exceptions: the e-stop flag and pin masks (interrupt-reachable).
- **Virtual dispatch at module and hardware seams, concrete types in the per-step loop**
  (the solver binds its sink at compile time).
- Members initialise in declaration order; reordering is a build error.

## 6. Concurrency and interrupts

- Cross-task state moves only by `core::SpscRing` (hand work to the owner) or `core::Snapshot`
  (read a copy of what it knows). One implementation each: a boundary that grows its own is
  reasoned about rather than exercised.
- `std::atomic` with explicit ordering on hot paths.
- No blocking call, logging or flash access on any path feeding a step output.
- Interrupt-reachable code is placed in RAM by the portable attribute `VERTEX_RAM_CODE` and
  carries `// ISR-SAFE` on the declaration or just above it; `tools/check_isr_safe.py` fails
  when one appears without the other. Such functions do not allocate, log, block or touch
  flash.
- Data on the motion path (what an interrupt or the buffer fill reads or writes) is in internal
  RAM, never PSRAM and never flash: a `constexpr` or `const` table, a string and a `switch` jump
  table are `.rodata`, copied from the flash to PSRAM at boot, and PSRAM is as unreachable as flash while the cache is off. A
  table the path reads is `DRAM_ATTR` (`VERTEX_RAM_DATA` once the portable macro exists).
  `tools/check_iram.py`, run in CI on the ESP32-S3 image, walks the call tree from the
  functions in `tools/iram_symbols.txt` and reports a read of cached data and a call into flash;
  it does not follow indirect calls or a read through a pointer it was given.
- An interrupt does not call through a virtual table, which is `.rodata` too. What it calls
  through a seam is a function pointer and a context held in DRAM, as `hal::StepFiller`, or a
  concrete `final` type.

## 7. Comments

Short; **why, never what** (if code needs a what-comment, rename first). Structural cases:
the `// ISR-SAFE` marker, and **every hardware workaround cites the erratum, measurement or
failure mode** that justifies it, or someone will delete it. Doc comments on public interface
headers only. Every `TODO`/`FIXME`/`BUG`/`RESEARCH` marker carries a GitHub issue number,
`TODO(#123): why`; CI checks the form offline, `tools/check_issues.py` checks the issue exists
and is open.

## 8. Include order

Own header; C/C++ standard; vendor and RTOS; project. Vendor includes are legal only in
`targets/<image>/platform/`.

A file in a layer includes only `vertex/<layer>/...`, its own layer's private headers by
relative path, and the standard headers listed in `ALLOWED_STD_HEADERS` in
`tools/check_layering.py`. Anything else fails the check, so a new standard header is a
reviewed change to that list, and the headers §2 rules out are refused by name.

## 9. Repository layout

One repository builds both firmwares and the host tests; the boards version together (a
mismatch is a boot failure), so splitting would create skew. Why this shape:
[ADR 0001](../adr/0001-repository-layout.md).

```none
.
├── platformio.ini        # envs: esp32s3, stm32g0, native, native-test
├── sdkconfig.defaults    # deliberate ESP-IDF settings, created with the first one
│                         # (sdkconfig.<env> is generated)
├── CLAUDE.md  README.md
├── lib/<layer>/          # one PlatformIO library per layer of overview §2
│   ├── library.json      # name and this layer's strict-warning flags
│   ├── include/vertex/<layer>/
│   └── src/
├── targets/              # src_dir: one directory per image
│   ├── CMakeLists.txt    # names the esp32s3 entry point for ESP-IDF
│   ├── esp32s3/          # main.cpp, platform/
│   ├── stm32g0/          # main.cpp, platform/
│   └── host/             # main.cpp, platform/ (fakes, virtual bus)
├── test/                 # Unity tests (native-test)
├── spikes/               # throwaway experiments, outside every check
├── tools/                # CI checks and shared build scripts
└── docs/                 # architecture/, adr/, phases/
```

**The module is the unit.** A layer's headers and sources sit under one `lib/<layer>/`, and
its public headers are included as `vertex/<layer>/...`. `targets/<image>/` holds that image's
composition root and its `platform/` directory, the only place vendor headers are legal.

**What an image compiles** is stated once, in `platformio.ini`: each firmware environment lists
in `lib_ignore` the layers outside its row of the table in [overview](overview.md) §2, so an
include of an absent layer fails the build of that image. Its own sources come from
`targets/<image>/`. ESP-IDF ignores `build_src_filter`, so `targets/CMakeLists.txt` names the
ESP32-S3 entry point; the other targets use `build_src_filter`. `tools/check_layering.py` fails
when an environment's `lib_ignore` differs from the complement of its row in the table, and
when a host environment ignores any layer.

**The bench environments** `esp32s3-bench` and `stm32g0-bench` extend the production ones and add
`-DVERTEX_BENCH`: fault commands for the checks of the bench runbooks (`!assert`, `!dry`, `!erase`
and the rest). The commands are parsed by `proto::parseBenchLine`, which the host tests; what
acts on them sits behind `VERTEX_BENCH` in `platform/` and in the composition roots, so the
production images run none of it. A bench image has a build identifier of its own, set in
`core/BuildId.hpp`, the one use of `VERTEX_BENCH` in a layer, and pairs only with the bench image of
the other board. CI builds and checks both. A bench image is not flashed
for normal use.

**After a flash of either board** `M115` is sent on the console and its `FIRMWARE_VERSION` compared
with the identifier of the build: `FIRMWARE_NAME:Vertex FIRMWARE_VERSION:<8 digits>`. A production
image prints the value of `.pio/generated/vertex_build_id.h`, a bench image that value with the top
bit inverted (`dcad3d96` is printed `5cad3d96`). `M115` answers for the main board; `IDLE` after the
reset says that the toolhead runs the same build ([link messages](link.md) §2).

**What `library.json` does not do:** its `dependencies` do not isolate layers, since all
libraries share one include path. Rank and the forbidden edges are enforced by
`tools/check_layering.py`.

**Compiler flags.** The language subset (`-fno-exceptions`, `-fno-rtti`) comes from
`tools/pio_language_subset.py` for every environment. Strict warnings apply to a layer through
`build.flags` in its `library.json`, because `tools/pio_warnings.py` reaches only `targets/`.
Warnings are errors in project code: `-Werror` sits beside the warnings in each of those
places, on C++ only in `pio_warnings.py` so that the C file PlatformIO generates for Unity
stays a warning. `tools/check_no_double.py` reads the linked toolhead image and fails on any
double-precision routine, which a warning cannot see. Heap use is checked at three levels:
`tools/check_heap_token.py` reads `lib/` and `targets/` for `new`, `delete` and the `malloc`
family (placement new passes; a line that may allocate at startup carries `// heap-init: <why>`),
`tools/check_no_heap.py` reads the linked toolhead image, and a host test includes
`test/heap_trap.hpp`, arms it once the composition root has finished and asserts that no
allocation went through the global `operator new` (a direct `malloc` and over-aligned new are
not seen).
`tools/check_toolhead_flash.py` reads the sources of the toolhead for the HAL calls that write
or erase the flash and for writes to the flash controller registers ([update](update.md) §4).
The identifier of the build that the boards compare at the handshake is a header that
`tools/pio_build_id.py` writes under `.pio/generated/` from `tools/build_id.py`; `core/BuildId.hpp`
includes it ([link messages](link.md)).
On the ESP32-S3 ESP-IDF adds its own `-std`, and PlatformIO drops a second copy of a flag and
keeps the earlier one. So `tools/pio_language_subset.py` adds no `-std` to that image:
`targets/CMakeLists.txt` states `-std=gnu++17`, which lands after ESP-IDF's, and a layer's flags
carry `-std=c++17`, a spelling that is not dropped as a duplicate of it. `core/Status.hpp` fails a
build whose standard is not C++17.

## 10. Documentation and tracking

- **`docs/architecture/`** is present tense and always correct: no history, no superseded
  decisions. When a decision changes the file is edited, not appended to.
- **`docs/adr/`** records *why* a significant decision was made, once, with consequences.
- **`docs/phases/`** is append-only history per phase: what was built, measured, broke, and
  what architecture changed.
- **GitHub Issues** are the single tracker for both boards; there is no `TODO.md`. Markers in
  code carry the issue number (`// TODO(#123): ...`); one issue per bug or open piece of work,
  labelled as in `CLAUDE.md`. History is `git log` and closed issues.
- **`CLAUDE.md`** is short: pointers, the non-negotiables and working rules.

## 11. Design principles

SOLID as the project applies it. The constraints (no heap, no exceptions, no virtual call in
the per-step loop) decide how, so each principle is stated as a rule that can be reviewed or
tested, not as a slogan.

- **Single responsibility.** A module, class or file has one reason to change, written as one
  sentence in its header comment; a sentence that needs "and" is two things. Review signals,
  not CI gates: a class with more than about seven public functions, or a file over about 400
  lines, needs a stated reason or a split. Both numbers are starting values to revise after
  the first phase.
- **Open for extension at seams.** New behaviour arrives as a new implementation of an
  interface (module and hardware seams) or as a template parameter bound at the composition
  root (per-step code). Adding a variant does not edit a `switch` on a type tag in several
  files.
- **Substitutability is a contract.** Every `hal/` interface states its contract in its header:
  preconditions, postconditions, whether it blocks, whether it is interrupt-safe, and its
  timing. A contract test suite is instantiated against the simulator's fake and, on the bench,
  against the real driver. A fake more forgiving than the hardware is a bug in the fake.
- **Small interfaces.** An interface carries what one consumer needs. A consumer that uses two
  of eight functions gets a narrower interface from its owner (§5), not the wide one.
- **Depend on abstractions, wired at the root.** Layers and their direction are in
  [overview](overview.md) §2; a module receives its collaborators by reference from the
  composition root (§5) and never constructs them.
- **Composition over inheritance.** Inheritance models "is a" at a seam only, from a pure
  interface. It is never used to share code; shared code is a free function or a member.
