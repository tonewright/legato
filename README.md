# Legato

[![Check Legato](https://github.com/tonewright/legato/actions/workflows/check.yml/badge.svg?branch=main&event=push)](https://github.com/tonewright/legato/actions/workflows/check.yml)
[![License GPL-3.0-or-later](https://img.shields.io/badge/license-GPL--3.0--or--later-blue)](LICENSE)

Add secondary motion to animated skeletons in Rust. Let a pendant swing after a stop,
a braid follow a turn or a skirt move around a limb. You supply bone transforms and
timestamps. Legato writes the result into your pose buffer.

Run on the CPU with no third-party dependencies, or compile the [HLSL kernels](docs/GPU.md)
for your renderer. Try both solvers in the [offline motion lab](tools/lab/README.md).

## Install

Use Rust 1.95 or later. This Git revision pins the **0.3.0 development build**.
For the stable 0.2.0 revision, see [dependencies](docs/DEPENDENCIES.md).

```toml
[dependencies]
legato = { git = "https://github.com/tonewright/legato", rev = "7558bc0610720e07d7b41db989e51066527a2db3" }
```

## Swing a pendant

Move an 80 mm pendant 10 mm sideways, then stop. The pivot stays in place on the
third frame while the tip keeps moving. Paste this into `src/main.rs` and run `cargo run`.

```rust
use legato::math::Affine;
use legato::presets::Preset;
use legato::soft::{Bone, Config, Soft, SpringResponse};
use legato::{Frame, Limits, Pose, Timestamp};

fn main() {
    let pendant = Bone {
        slot: 0, after: None, adds: None,
        joint: [0.0; 3], tip: [0.0, -0.08, 0.0],
        spring: Some(Preset::Soft.spring(SpringResponse::Directional)),
    };
    let config = Config {
        bones: &[pendant],
        limits: Limits { gap: 0.1, jump: 1.0 },
    };
    let solver = Soft::new(config).unwrap().with_influence(&[0.5]).unwrap();
    let mut state = solver.create_state();

    for (us, x) in [(0, 0.0), (16_667, 0.01), (33_333, 0.01)] {
        let pose = [Affine { t: [x, 0.0, 0.0], ..Affine::IDENTITY }];
        solver.step(&mut state, Pose::new(&pose), Timestamp::from_micros(us)).unwrap();
        let mut output = pose;
        solver.evaluate(&state, &mut output, Frame::Current).unwrap();
        println!("{:.1} mm", output[0].apply(pendant.tip)[0] * 1000.0);
    }
}
```

With half influence, the tip reaches **14.0 mm**. Change `0.5` to `0.0` for the
animated pose alone (10.0 mm) or `1.0` for the full response (18.0 mm).

Build the solver once and keep one state per instance. In the [frame loop](API.md#one-simulation-frame),
step once and evaluate on a fresh copy of the animation.

## Choose a solver

| Motion | Solver | Entries per GPU group | Example |
| --- | --- | ---: | --- |
| Jiggle and accessory swing | `soft::Soft` | 32 | [Measure a stop](examples/stop.rs) |
| Hair, tails or hems with linked segments and capsule contacts | `cloth::Cloth` | 128 | [Swing a chain](examples/chain.rs) |

The host can schedule multiple [GPU groups](docs/GPU.md#limits) on one mesh.
For example, 384 independent cloth bones fit in three groups of 128.
Each spring group counts passive descendants toward its 32 entries.
The CPU can handle larger connected sets.

Both solvers accept [per-bone influence](API.md#optional-influence). On a three-bone
braid, `with_influence(&[0.0, 0.5, 1.0])` keeps the root on the animation and gives
the tip full response. Set weights when you build the rig. Articulated draping requires full influence.

## Tuning a spring

Start with `Preset::Soft`. **Classic** applies the full impulse. **Directional**
softens large impacts and reduces motion along the bone. In an 80 mm test rig,
both modes peaked at 3.92 mm during a walk. On landing, Directional reduced the
peak from 13.75 mm to 10.70 mm.

[![Peak tip displacement across five motions and rebound after landing at 60 Hz](docs/response.svg)](docs/REPLAY.md)

[Spring presets](docs/SIMULATION.md#springs) · [Replay the measurements](docs/REPLAY.md) · [CPU benchmarks](docs/PERFORMANCE.md)

## Project

[API](API.md) · [Rig setup](docs/BOUNDARIES.md) · [Changelog](CHANGELOG.md) · [Roadmap](ROADMAP.md) · [Contributing](CONTRIBUTING.md) · [Security](SECURITY.md) · [Source credits](docs/PROVENANCE.md)
