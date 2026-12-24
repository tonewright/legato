# Working in Legato

Read [DECISIONS.md](DECISIONS.md) and the [boundaries](docs/BOUNDARIES.md) before changing an interface. Preserve other work in the checkout. Use separate Git worktrees for concurrent jobs.

## Ownership

- Keep the Cargo workspace self-contained. Consumers supply pose data, scene units, time, storage and rendering.
- Keep skeletal motion in the root crate. Place reusable geometry and affine types in `legato-math`. Keep unsafe instructions confined to the audited four-lane module.
- Keep host-specific examples and asset captures in the consuming project. Use synthetic motion and small, reproducible tests here.
- Pin shader layouts to the Rust constants. Any change to a word, slot, timing rule or formula needs a matching review of both implementations.
- Document accepted inputs, units and reset behavior. Preserve the separation between immutable definitions and mutable instance state.

## Changes

Follow [CONTRIBUTING.md](CONTRIBUTING.md). Use one focused commit per change and keep the lockfile current. Review numerical error, frame-rate behavior, allocations and GPU bounds before a release. Record which checks ran and which remain pending. A host maintains its own dependency pin and shader compilation.
