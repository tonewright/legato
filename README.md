<h1 align="center">Legato</h1>

<p align="center">Secondary motion for animated skeletons in Rust.</p>

<p align="center">
  <a href="https://github.com/tonewright/legato/actions/workflows/check.yml"><img src="https://github.com/tonewright/legato/actions/workflows/check.yml/badge.svg?branch=main&amp;event=push" alt="Check Legato"></a>
  <img src="https://img.shields.io/badge/Rust-1.95%2B-d9c08a?labelColor=161920" alt="Rust 1.95 or later">
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-GPL--3.0--or--later-d9c08a?labelColor=161920" alt="GPL-3.0-or-later"></a>
</p>

<p align="center">
  <a href="#install">Install</a> ·
  <a href="tools/lab/README.md">Motion lab</a> ·
  <a href="API.md">API</a> ·
  <a href="docs/GPU.md">GPU setup</a> ·
  <a href="#performance">Performance</a>
</p>

Make a pendant swing after a stop, a braid follow a turn or a hem move around a limb.
Supply bone transforms and timestamps. Legato writes the result into your pose buffer.
Run on the CPU without third-party dependencies or compile the HLSL kernels for your renderer.

## Choose a solver

| Motion | Solver | Limit per GPU group |
| :--- | :--- | :--- |
| [Jiggle and accessory swing](examples/stop.rs) | `soft::Soft` | **32 entries**, including passive descendants |
| [Joints that slide, stretch or wake with another bone](docs/DRIVEN.md) | `soft::driven::Driven` | **32 bones**, including passive descendants |
| [Hair, tails and cloth](examples/chain.rs) | `cloth::Cloth` | **128 bones**, 64 capsules and 64 ring rows |

**One mesh can use multiple independent groups.** Split the rig in your application.
Build one [solver definition per group](docs/GPU.md#limits) and keep separate history
for each instance. Groups can share read-only colliders. Each group needs exclusive
access to its output slots during simulation.

- **Springs** — 64 independent entries fit in two groups of 32. Keep parents and descendants together.
- **Cloth** — 96 independent four-bone strands fit in three groups of 128 bones. Keep whole chains and rings together.

Use the CPU for larger connected sets or [articulated draping](docs/SIMULATION.md#articulated-draping).

## Install

Add **Legato 0.4.0** to `Cargo.toml`. If you use 0.3, see the [upgrade notes](CHANGELOG.md#upgrading-from-03).

```toml
[dependencies]
legato = { git = "https://github.com/tonewright/legato", tag = "v0.4.0" }
```

Build the solver once and set [per-bone influence](API.md#optional-influence) if needed.
Each frame, [step the simulation](API.md#one-simulation-frame) and evaluate on a fresh copy of the animated pose.

<details>
<summary><strong>Try it in Rust</strong> · Swing an 80 mm pendant</summary>

Paste this into `src/main.rs` and run `cargo run`. The pivot moves 10 mm sideways
and stops. On the third frame, the tip keeps moving.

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

The tip reaches **14.0 mm** at half [influence](API.md#optional-influence).
Change `0.5` to `0.0` for animation alone (10.0 mm) or `1.0` for full motion (18.0 mm).

</details>

## Tune a spring

Start with [`Preset::Soft`](docs/SIMULATION.md#springs). **Classic** applies the full impulse.
**Directional** softens large impacts and reduces motion along the bone.
In the [60 Hz replay](docs/REPLAY.md), both peaked at 3.92 mm during a walk.
On landing, Directional reduced the peak from 13.75 mm to 10.70 mm.

[![Peak tip displacement across five motions and rebound after landing at 60 Hz](docs/response.svg)](docs/REPLAY.md)

## Performance

| Synthetic workload at 60 Hz | Median time |
| :--- | ---: |
| CPU · 32 directional springs | 11.46 µs |
| CPU · 1,024 directional springs | 332.48 µs |
| CPU · 128 cloth segments and one capsule | 37.62 µs |
| GPU · 384 spring entries in 12 groups | 10.11–27.46 µs |
| GPU · 384 cloth bones in 3 groups | 29.66–29.89 µs |

**CPU** · Times include pose preparation, simulation and evaluation on one i9-13900KF thread.
[All 24 cases](docs/PERFORMANCE.md) ran without heap allocations after warm-up.

**GPU** · Ranges show [run medians](docs/PERFORMANCE.md#gpu-timings) on an RTX 4090
for a step and a previous-frame read. They exclude scheduling, transfers and rendering.
In a separate D3D11 run, 384 [driven bones](docs/PERFORMANCE.md#driven-groups) took 4.99–6.59 µs, against 5.43–5.86 µs for plain springs.

## Project

[Rig setup](docs/BOUNDARIES.md) · [Changelog](CHANGELOG.md) · [Roadmap](ROADMAP.md) · [Contributing](CONTRIBUTING.md) · [Security](SECURITY.md) · [Source credits](docs/PROVENANCE.md)
