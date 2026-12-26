# Legato

Legato adds spring and cloth motion to animated skeletons in Rust. Supply a pose and a timestamp. Legato writes updated bone transforms into your output buffer.

**0.3.0 · In development** · Rust 1.95 · No external crate dependencies · [GPL-3.0-or-later](LICENSE)

[Install](docs/DEPENDENCIES.md) · [API](API.md) · [Motion lab](tools/lab/README.md) · [GPU guide](docs/GPU.md)

## Try it locally

Run either example from the repository root with the pinned Rust toolchain installed.

```sh
cargo run --locked --offline --example stop
cargo run --locked --offline --example chain
```

| Example | What to look for | Solver |
| --- | --- | --- |
| [Stop](examples/stop.rs) | An 80 mm pendant keeps moving after its attachment stops. Peak offset is about 10.4 mm. | `soft::Soft` |
| [Chain](examples/chain.rs) | A hanging segment swings back after an 80 mm sideways move. | `cloth::Cloth` |

Both print CSV. For a visual comparison, [build the offline motion lab](tools/lab/README.md).

[![Motion lab comparing Off, Classic and Directional during a landing](docs/motion-lab.png)](tools/lab/README.md)

## Tuning a spring

Start with `Preset::Soft`. Choose **Classic** for the full impulse or **Directional** to reduce lengthwise motion and soften impacts. Compare them on a hard stop or landing.

```rust
use legato::{presets::Preset, soft::SpringResponse};

let mut spring = Preset::Soft.spring(SpringResponse::Directional);
spring.limit = 10_f64.to_radians();
```

| Preset | Period | Settle to 5% | Angle limit | Stretch |
| --- | ---: | ---: | ---: | ---: |
| Firm | 0.20 s | 0.23 s | 8° | 0% |
| Soft | 0.26 s | 0.30 s | 22° | 0% |
| Elastic | 0.22 s | 0.60 s | 18° | 12% |
| Heavy | 0.42 s | 0.48 s | 14° | 0% |

Elastic and Heavy are provisional. See [tuning and troubleshooting](docs/SIMULATION.md) or [compare the measured responses](docs/REPLAY.md).

## Integrate Legato

1. [Add the Git dependency](docs/DEPENDENCIES.md) and [prepare your rig](docs/BOUNDARIES.md).
2. [Build the solver and run the frame loop](API.md). Keep one state per instance.
3. For GPU execution, [compile the HLSL kernels](docs/GPU.md). CPU use requires no graphics SDK.

[Benchmarks](docs/PERFORMANCE.md) · [Verification](docs/REPLAY.md#standalone-verification) · [Contributing](CONTRIBUTING.md) · [Roadmap](ROADMAP.md) · [Changelog](CHANGELOG.md) · [Provenance](docs/PROVENANCE.md) · [Security](SECURITY.md)
