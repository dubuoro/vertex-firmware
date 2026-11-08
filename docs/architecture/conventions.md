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
  heaters at duty with no controller): trigger e-stop, store id and location, latch error.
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
- Interrupt-reachable code is placed in RAM by a portable attribute and carries `// ISR-SAFE`
  (a CI grep target). Such functions do not allocate, log, block or touch flash.

## 7. Comments

Short; **why, never what** (if code needs a what-comment, rename first). Structural cases:
the `// ISR-SAFE` marker, and **every hardware workaround cites the erratum, measurement or
failure mode** that justifies it, or someone will delete it. Doc comments on public interface
headers only. Every `TODO`/`FIXME`/`BUG`/`RESEARCH` marker carries a GitHub issue number,
`TODO(#123): why`; CI checks the form offline, `tools/check_issues.py` checks the issue exists
and is open.

## 8. Include order

Own header; C/C++ standard; vendor and RTOS; project. Vendor includes are legal only in
`platform/`.

## 9. Repository layout

One repository builds both firmwares and the host tests; the boards version together (a
mismatch is a boot failure), so splitting would create skew.

```none
.
├── platformio.ini        # envs: esp32s3, esp32s3-dev, stm32g0, native, native-test
├── CMakeLists.txt        # ESP-IDF entry point
├── sdkconfig.defaults    # deliberate ESP-IDF settings (sdkconfig.<env> is generated)
├── CLAUDE.md  README.md
├── include/vertex/       # core (depends on nothing), hal (interfaces), motion, thermal,
│                         # gcode, proto, app, toolhead, storage, web
├── src/                  # motion thermal gcode proto app storage web; platform/{esp32s3,stm32g0,sim}
├── main/                 # main_esp32s3.cpp, main_stm32g0.cpp
├── sim/                  # host composition roots, virtual bus
├── test/                 # native unit tests
├── tools/                # CI checks and shared build scripts
└── docs/                 # architecture/, adr/, phases/
```

**Each image compiles the portable layers, one `platform/` directory and one composition
root**, expressed twice because the toolchains disagree: `build_src_filter` in
`platformio.ini` for toolhead and host, `src/CMakeLists.txt` for the main board (ESP-IDF
ignores `build_src_filter`). Nothing checks they agree; the layering check reads includes,
not build config. A wrongly included file fails to compile (missing vendor header), a wrongly
excluded one fails to link: loud, not early. The language subset and warnings are applied by
`tools/` scripts, since `build_flags` cannot tell C from C++ or our code from a vendor SDK's.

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
