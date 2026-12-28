# Changelog

## 0.4.0 — 2026-12-28

- Add opt-in [driven motion](docs/DRIVEN.md) on CPU and GPU. A direction or a three-point bend can translate or scale a joint. Directions also support lag and a gate that opens with speed.
- Add [four driven GPU kernels](docs/GPU.md#driven-groups) that share one table and history. Legato recommends a kernel for each definition and names the macro to define.
- Spring steps reuse damping factors across neighbors with the same settling time.
- The [API snapshot](docs/api-0.4.0.txt) now includes shader macros and the structs passed to host hooks.
- GPU checks run on Windows PowerShell 5.1 and compile every host hook. The [timing checks](docs/PERFORMANCE.md#driven-groups) enforce a GPU time budget.

### Upgrading from 0.3

- **Rust** — No change is needed. Existing definitions, states and results stay the same.
- **GPU** — `soft_step.hlsli` now includes `soft_common.hlsli`. Take the full set from `gpu::HEADERS` and recompile. Spring and cloth tables and histories keep their 0.3 layout.

## 0.3.0 — 2026-12-28

- Set [per-bone influence](API.md#optional-influence) on springs and cloth. The default remains full motion.
- Spring jump detection counts root travel once. GPU hosts can observe jumps when a pose arrives in parts.
- Cloth reuses segment lengths and skips distant capsules and unnecessary ring synchronization.
- Replay [timestamped poses](tools/lab/README.md#replay-a-hierarchy) across independent spring and cloth groups.

### Upgrading from 0.2

- **GPU** — Recompile both kernels, repack definitions and clear history. Spring records grew from 13 to 14 words and cloth records from 19 to 20. See the [GPU layout](docs/GPU.md#display-influence).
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
