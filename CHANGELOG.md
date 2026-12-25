# Changelog

## Unreleased

- **GPU migration required** — The cloth table header grew from 15 to 18 words. Repack tables and recompile the matching headers together. See [GPU integration](docs/GPU.md).
- Added `Timestamp`, shared by both CPU solvers. Existing wrapping and floating-point clock APIs remain available.
- Added CPU constructors for larger sets, reusable spring pose storage and checked GPU packing. Oversized slots no longer truncate.
- Generalized draping to articulated colliders with configurable segment counts and checked contact preparation. Existing leg inputs use the same solver.
- Made the fallback direction configurable through `Gravity::with_down`. Fitting now rejects malformed input before indexing the joint list.

## Initial extraction

- Extracted independent Rust spring, chain, collision and drape simulation with a shared math crate.
- Added HLSL kernels with caller-defined storage, Rust layout checks and a hook for observing fresh spring steps.
- Added rejection of conflicting palette writes and guards for incompatible cloth history.
- Included synthetic stop and hanging-chain examples. The first release is pending validation.
