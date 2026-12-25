# Roadmap

## Verify the extraction

- Repeat the [Windows and Linux standalone checks](docs/REPLAY.md#standalone-verification) on native macOS for both Rust crates.
- Validate the HLSL adapters with a consumer and replay identical pose inputs on the CPU and GPU.
- Compare a hard stop and a landing across 30, 60 and 120 Hz. Record peak offset, return time and any persistent energy.
- Extend the [allocation measurements](docs/PERFORMANCE.md) to articulated draping and irregular frame intervals.

## Verify the frozen 0.2.0 contract

- Repeat the [portability cases](tests/portability.rs) on other CPU architectures, including colliders spanning multiple SIMD groups.
- Repeat the [RTX 4090 replay](docs/REPLAY.md#shader-replay) on additional vendors and a DXIL runtime.
- Measure large CPU sets and the dense drape preparation cost on a second consumer.
- Extend GPU coverage for articulated draping only with a matching CPU reference.
- Document tolerance budgets for large world coordinates and packed palettes.

Changes to response curves need separate reference measurements. The extraction preserves the existing tuning for valid inputs.
