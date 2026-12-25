# Roadmap

## Verify the extraction

- Compile the workspace and run the synthetic suite on Linux, Windows and macOS.
- Validate the HLSL adapters with a consumer and replay identical pose inputs on the CPU and GPU.
- Compare a hard stop and a landing across 30, 60 and 120 Hz. Record peak offset, return time and any persistent energy.
- Measure steady-state allocations, including temporary spring evaluation storage above 32 bones and long chains.

## Before stabilizing the API

- Run the [portability cases](tests/portability.rs) with the full suite. Check two-segment and longer colliders spanning multiple SIMD groups.
- Replay the zero-gravity and collapsed-axis cases through a real GPU adapter with the 18-word cloth header.
- Measure large CPU sets and the dense drape preparation cost on a second consumer.
- Extend GPU coverage for articulated draping only with a matching CPU reference.
- Document tolerance budgets for large world coordinates and packed palettes.

Changes to response curves need separate reference measurements. The extraction preserves the existing tuning for valid inputs.
