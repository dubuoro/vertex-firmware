# Vertex

Firmware for a two-board 3D printer: ESP32-S3 main board and a CAN-connected STM32G0B1
toolhead. One repository, two firmware images, one host build used for testing and simulation.

## Where things are

| Path                 | What                                                |
| -------------------- | --------------------------------------------------- |
| `docs/architecture/` | The design as it is now. Start at `overview.md`     |
| `docs/adr/`          | Why significant decisions were made                 |
| `docs/phases/`       | History per phase: built, measured, broke, deferred |
| `tools/`             | CI checks, run locally the same way                 |

In source comments, cite architecture as `<file> §N` (`motion §5` is
`docs/architecture/motion.md` section 5).

**Phase 3 (G-code and commands) is done; phase 4 (Web interface) is next, with no code and no
exit criteria written yet.** Status and exit criteria:
`docs/phases/README.md`.

**When an issue and a commit disagree, the commit is the record.**

## Non-negotiables

A change that violates one is wrong regardless of what else it achieves.

1. **Safety is structural.** Thermal protection, watchdogs and the e-stop path are never behind
   a flag and never disabled by development mode.
2. **The motion path never blocks**, and nothing else blocks it: no allocation, mutex, flash
   access or logging there, and **no internal flash write anywhere while the machine moves**
   (a write suspends both cores).
3. **Each board protects itself alone.** The toolhead cuts its own heater without asking.
4. **No `double`.** `float` for maths, integer ticks for time.
5. **No heap after initialisation.**
6. **No exceptions, no RTTI.** Errors return `Status`; programmer errors assert.
7. **Dependencies point downward.** Nothing above `hal/` includes a vendor header.
8. **Anything testable on a host is**, including CAN over the virtual bus.

## Working rules

- **Ask before deciding anything architectural.** Surface the trade-offs and stop; do not pick
  an approach and build on it.
- **Architecture docs are corrected, never appended to.** Present tense only. Reasoning that
  must outlive a phase goes in an ADR; history goes in the phase report.
- **Measurements are not inherited.** A number from other hardware or another phase is
  re-measured before it is relied on.
- **Pins and part numbers come from `docs/architecture/hardware.md`**, whose main-board table
  was verified on the built board. Anything not listed there is checked before
  anything is built on it. A wrong one looks like a dead peripheral with every voltage correct.
- **Confirm before touching the physical machine.** Flashing, heating and moving the bench
  printer need explicit approval. Size motion tests for the mechanics, not only for
  detecting the fault: few long moves, not thousands of short reversals.
- **Comments say why, not what.** Hardware workarounds cite the measurement or erratum that
  justifies them.
- **Write everything impersonally.** Phase reports, ADRs, architecture documents, every `.md`
  file, issues and their comments, and code comments use no first person and name no role (owner,
  user, assistant). A decision reads "it was decided that ...", a result "was measured" or "is
  fixed in `<commit>`", an open point "is not decided". Commit messages keep the Conventional
  Commits form.

## Conventions

Detail in `docs/architecture/conventions.md`.

- C++17. Types `PascalCase`, functions `camelCase`, variables `snake_case`, private members
  `snake_case_`, constants and macros `UPPER_SNAKE_CASE`, namespaces `lower_snake_case`.
  No tool enforces naming, so check it in review.
- `.clang-format` is authoritative; do not hand-format.
- Interfaces are `I`-prefixed and pure abstract; hardware ones live in `hal/`, a module seam
  lives with its owner.
- Two-phase init: constructors cannot fail, `init()` returns `Status`.
- `static_assert` every wire struct and persisted blob.
- `VERTEX_ASSERT` for invariants (compiled out in release), `VERTEX_ALWAYS_ASSERT` for the few
  safety-critical ones. Neither in the step interrupt.

## Tracking work

GitHub Issues are the only tracker. There is no `TODO.md` and no identifier scheme.

- **One issue per bug or open piece of work.** Bugs state the symptom, how to reproduce it
  (host test or bench steps) and what was expected. Features and tasks state the outcome and
  the way it is verified. Diagnosis goes in the issue thread.
- **Milestone:** an issue that belongs to a phase gets that phase's milestone when it is opened
  (`gh issue create --milestone "Phase 0: Spikes"`). An issue that belongs to no phase gets none;
  the milestone is not guessed.
- **Labels:** `bug`, `task`, `safety`, `hardware` (needs the bench), and one of `main-board`,
  `toolhead`, `host`. A `safety` issue blocks the next release.
- **Code markers** are `TODO(#123)`, `FIXME(#123)`, `BUG(#123)`, `RESEARCH(#123)`. The number
  is a real issue. A marker without a number is not allowed, and neither is a number you made
  up: create the issue first with `gh issue create`.
- **Commits** reference the issue: `fix(motion): ... (#123)`. A commit closes an issue with
  `Fixes #123` only after the fix is verified: the host test passes, and for a `hardware`
  issue the bench check was run and its result is written in the issue.
- **Do not track what is done.** History is `git log` and closed issues.
- **Deferring work** means opening an issue and linking it from the marker, never leaving a
  bare comment.
- Use `gh issue list`, `gh issue view` and `gh issue create` yourself. Do not close or
  re-label issues you did not work on without asking.

## Before committing

- `python tools/check_all.py` and `pio test -e native-test`. The first runs format, layering,
  libraries, markers, ISR-safe, the `double` token, markdown, table alignment and sdkconfig,
  then the checks' own tests. Run it with the interpreter
  that has `requirements-dev.txt` installed; on the Windows PC `python` on PATH can
  be another program's bundled one, so use `C:\Python313\python.exe` or the project venv, and
  run `pio` from PowerShell.
- Markers must match `\(#\d+\)`; this is checked offline. `python tools/check_issues.py`
  separately checks with `gh` that each referenced issue exists and is open, and is not part of
  `check_all.py`.
- Fix markdown violations instead of disabling rules. A rule is turned off only in
  `.pymarkdown.json`, with the reason in the commit that does it.
- If the design changed, update `docs/architecture/` in the same commit.
- Commit messages follow Conventional Commits (`type(scope): summary`, e.g.
  `docs(adr): add decision records`, `fix(motion): ... (#123)`), with no co-author, no mention
  of Claude, and a short, direct description.
