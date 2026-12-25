# Roadmap

## Verify the extraction

- Repeat the [Windows standalone checks](docs/REPLAY.md#standalone-verification) on Linux and macOS for both Rust crates.
- Validate the HLSL adapters with a consumer and replay identical pose inputs on the CPU and GPU.
- Compare a hard stop and a landing across 30, 60 and 120 Hz. Record peak offset, return time and any persistent energy.
- Measure steady-state allocations, including repeated workspace evaluation above 32 springs and long chains.

## Verify the frozen 0.2.0 contract

- Repeat the [portability cases](tests/portability.rs) on other CPU architectures, including colliders spanning multiple SIMD groups.
- Confirm the software replay of spring dropout, late rows, scaled joints and moving capsules on physical GPUs.
- Replay the zero-gravity and collapsed-axis cases through a real GPU adapter with the 18-word cloth header.
- Measure large CPU sets and the dense drape preparation cost on a second consumer.
- Extend GPU coverage for articulated draping only with a matching CPU reference.
- Document tolerance budgets for large world coordinates and packed palettes.

Changes to response curves need separate reference measurements. The extraction preserves the existing tuning for valid inputs.
