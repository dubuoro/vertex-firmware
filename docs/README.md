# Documentation

| Where                                     | What                                                     |
| ----------------------------------------- | -------------------------------------------------------- |
| [architecture/](architecture/overview.md) | The design as it is now. Present tense, always correct   |
| [adr/](adr/README.md)                     | Why significant decisions were made. One short file each |
| [phases/](phases/README.md)               | History per phase: built, measured, broke, deferred      |
| [references/](references/README.md)       | Unmodified vendor schematics and datasheets, with hashes |

Rules: history goes in the phase report, rationale that must outlive a phase goes in an ADR.
In source comments, refer to architecture as `<file> §N` (e.g. `motion §5` is
`docs/architecture/motion.md` section 5).
