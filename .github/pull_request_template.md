# What and why

<!-- What changed and why. The issue holds the diagnosis; link it. -->

Refs #

## Checked

- [ ] `python tools/check_all.py` passes
- [ ] `pio test -e native-test` passes
- [ ] `docs/architecture/` updated in this change if the design changed
- [ ] Every work marker in the code carries a real issue number
- [ ] Title is a Conventional Commit, `type(scope): summary (#123)`

## Closing issues

Use `Fixes #123` only once the fix is verified: the host test passes, and for a `hardware`
issue the bench check was run and its result is written in the issue. Otherwise use `Refs`.

## Bench (hardware or safety changes only)

<!-- What was run on the machine, the result, and who approved touching it. -->
