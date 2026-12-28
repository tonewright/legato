This repository's guide for every agent is [CLAUDE.md](CLAUDE.md). It applies throughout Legato.

## Numeric literals

Leave obvious numbers inline, including arithmetic identities, component indices and ordinary loop bounds. Give non-obvious thresholds, limits, flags and layout offsets meaningful names. For a one-off value, a short comment explaining the reason or units is enough. Derive related values where practical and keep shared CPU and GPU constants in sync. Avoid comments that merely repeat a number.
