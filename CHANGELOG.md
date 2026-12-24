# Changelog

## Unreleased

- Extracted independent Rust spring, chain, collision and drape simulation with a shared math crate.
- Added HLSL kernels with caller-defined storage, Rust layout checks and a hook for observing fresh spring steps.
- Added rejection of conflicting palette writes and guards for incompatible cloth history.
- Included synthetic stop and hanging-chain examples. The first release is pending validation.
