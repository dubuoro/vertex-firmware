# Phase plan and reports

Phases are ordered by the risk they retire, not by how visible the output is. A report is
append-only history: what was built, measured, and broke, and which architecture text changed.

| Phase | Name   | Goal                                               | Report                    |
| ----- | ------ | -------------------------------------------------- | ------------------------- |
| 0     | Spikes | Retire the largest risks with measured experiments | [00-spikes](00-spikes.md) |

## Report skeleton

```none
# Phase N: <name>
Status: IN PROGRESS | DONE | BLOCKED        Verdict: (spike phases only)

## Scope
## Built
## Measurements (value, conditions, source; never inherited from another phase)
## Bugs found
## Architecture changes (deltas applied to docs/architecture/)
## Carried forward (issue numbers)
```

Bullets, not essays. A report records numbers and what they decided; the reasoning that
outlives the phase belongs in `docs/adr/`.
