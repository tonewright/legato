# Changelog

## 0.2.0 — Unreleased

- Freeze the [integration contract](API.md) and check the [source declarations](docs/api-0.2.0.txt) during verification.
- Round fractional seconds directly to microseconds to avoid rounding twice at a timestamp boundary.
- Add an [offline motion lab](tools/lab/README.md), [performance measurements](docs/PERFORMANCE.md) and a [reproducible shader replay](docs/REPLAY.md#shader-replay).
- Keep the 120 Hz cloth clock steady across rounded frame timestamps on the CPU and in HLSL. This fixes excess tip error at 30 Hz.
- Expose palette planning queries and reusable spring evaluation storage.
- Preserve the previous spring sample on dropout and fill late rows once per timestamp on CPU and GPU.
- Follow animated segment lengths and scaled capsule radii. Allow per-frame exclusion of stale articulated colliders.
- Validate both packed tables after f32 conversion, including slot ownership, chain continuity and ring membership.

- **Breaking Rust API**. Both solvers use configuration structs, `create_state`, `step`, `evaluate` and optional `prepare_gpu`. The [migration guide](API.md#migrating-from-01) lists removed entry points.
- Use `Timestamp`, `Pose`, `Frame` and `Step` across both solvers. Reject mismatched definitions and incomplete frame inputs before mutation.
- Use native indices for CPU simulation and check slot widths, capacity, reset interval and numeric packing during GPU preparation.
- **GPU migration required**. The cloth header grew from 15 to 18 words. Repack tables and recompile the matching headers together. See [GPU integration](docs/GPU.md).
- Move fitting and collision geometry into separate modules. Use variable-length articulated colliders and configurable fallback directions. The host decides whether a whole collider has detached from its intended anchor.
- Add four spring presets, explicit Classic and Directional responses, opt-in isolation and displacement measurements.

## Initial extraction

- Extracted independent Rust spring, chain, collision and drape simulation with a shared math crate.
- Added HLSL kernels with caller-defined storage, Rust layout checks and a hook for observing fresh spring steps.
- Added rejection of conflicting palette writes and guards for incompatible cloth history.
- Included synthetic stop and hanging-chain examples. The first release is pending validation.
