# Roadmap

## Integration

- Use [pose-driven motion](docs/DRIVEN.md) in a consumer. No released host runs it yet.
- Compare CPU and GPU poses in a consumer using the same inputs.
- Measure peak offset, return time and residual motion after stops and landings at 30, 60 and 120 Hz.
- Check [allocations](docs/PERFORMANCE.md) during articulated draping and irregular frame intervals.
- Set error tolerances for large coordinates and packed palettes.

## Further testing

- Run [portability tests](tests/portability.rs) on more CPU architectures, including contacts across SIMD groups.
- Repeat the [GPU replay](docs/REPLAY.md#shader-replay) on other vendors' hardware and a DXIL runtime.
- Measure large rigs and drape setup costs in a second consumer.
- Verify any GPU draping implementation against a CPU reference.

Record new reference measurements whenever a response curve changes.
