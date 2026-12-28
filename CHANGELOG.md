# Changelog

## 0.3.0 — 2026-12-28

- Set [per-bone influence](API.md#optional-influence) on springs and cloth. The default remains full motion.
- Spring jump detection counts root travel once. GPU hosts can observe jumps when a pose arrives in parts.
- Cloth reuses segment lengths and skips distant capsules and unnecessary ring synchronization.
- Replay [timestamped poses](tools/lab/README.md#replay-a-hierarchy) across independent spring and cloth groups.

### Upgrading from 0.2

- **GPU** — Recompile both kernels, repack definitions and clear history. Spring records grew from 13 to 14 words and cloth records from 19 to 20. See the [GPU layout](docs/GPU.md#display-influence-in-03).
- **Rust** — Handle `DrapeError::Influence` in exhaustive matches. Articulated draping requires full influence.

## 0.2.0

- Both solvers share the [frame API](API.md). The Rust and shader contracts are frozen for integration.
- Springs support Classic and Directional responses, four presets, additive output and per-bone diagnostics.
- Cloth supports linked chains, scaled capsules, configurable gravity and CPU draping over articulated colliders.
- Callers can query palette slots, reuse spring storage and skip stale colliders.
- Late spring rows initialize without advancing time twice. Missing rows retain the previous displacement for one frame.
- Timestamps round once to microseconds. The 120 Hz cloth clock carries rounding errors across frames.
- [GPU preparation](docs/GPU.md) checks capacity, slot ownership, chain layout and numeric precision after packing.
- Added the [motion lab](tools/lab/README.md), [CPU benchmarks](docs/PERFORMANCE.md) and [shader replay](docs/REPLAY.md#shader-replay).
