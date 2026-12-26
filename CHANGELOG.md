# Changelog

## 0.3.0 — Unreleased

- Set spring and cloth influence in definition order. Existing definitions retain full response.
- Spring jump detection now includes root travel once, matching velocity.
- Rebuild packed GPU definitions. Spring and cloth records now use 14 and 20 words.
- Replay multiple independent chains and springs with synthetic fixtures in the lab.

## 0.2.0

- Both solvers share the [frame API](API.md). The Rust and shader contracts are frozen for integration.
- Springs support Classic and Directional responses, four presets, additive output and per-bone diagnostics.
- Cloth supports linked chains, scaled capsules, configurable gravity and CPU draping over articulated colliders.
- Callers can query palette slots, reuse spring storage and skip stale colliders.
- Late spring rows initialize without advancing time twice. Missing rows retain the previous displacement for one frame.
- Timestamps round once to microseconds. The 120 Hz cloth clock carries rounding errors across frames.
- [GPU preparation](docs/GPU.md) checks capacity, slot ownership, chain layout and numeric precision after packing.
- Added the [motion lab](tools/lab/README.md), [CPU benchmarks](docs/PERFORMANCE.md) and [shader replay](docs/REPLAY.md#shader-replay).
