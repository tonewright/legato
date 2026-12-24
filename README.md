# Legato

**Private development preview · 0.1.0**

Legato adds secondary motion to animated skeletons. Supply the current pose and time, advance the simulation once, and read the resulting transforms for each draw. The same definition can drive many instances, each with its own history.

| Use | Module | Example |
| --- | --- | --- |
| A joint that follows through after a stop | [soft](src/soft.rs) | [Stop and measure tip travel](examples/stop.rs) |
| Hair, hems, straps and hanging chains | [cloth](src/cloth.rs) | [Hang a segment under gravity](examples/chain.rs) |
| Affine transforms or packed 3×4 rows | [slot](src/slot.rs) | [Sparse poses and instance isolation](tests/pose.rs) |
| GPU integration | [shaders](src/shaders.rs) | [Kernel contract](docs/GPU.md) |

## Try a synthetic stop

With Rust 1.95 and the repository checked out, run

```sh
cargo run --locked --offline --example stop
```

The example writes CSV with time in microseconds and the tip's distance from the animated pose in millimetres. It uses a bone 80 mm long. Change `directional` to compare how much velocity the spring accepts at a hard stop.

## Integrate a rig

1. Map your joints to palette slots. Use the same length units for joints, tips, translations and reset distances.
2. Build a `Soft` set or a `Cloth` chain. Keep its definition and allocate one state per instance.
3. Step from the animated pose. Read into a fresh copy for each draw. Pass the previous pose when reading previous-frame motion.
4. Reset the instance after replacing its definition. Apply mesh weights and present the result in the host.

The [simulation contract](docs/SIMULATION.md) covers clocks, units, missing rows, limits and resets. The [workspace](docs/DEPENDENCIES.md) contains only Legato and its math crate. A renderer, asset loader and network access are optional in a consuming application.

## Project

[Boundaries](docs/BOUNDARIES.md) · [Decisions](DECISIONS.md) · [Roadmap](ROADMAP.md) · [Contributing](CONTRIBUTING.md) · [Provenance](docs/PROVENANCE.md) · [GPL-3.0-or-later](LICENSE)

The initial extraction has source-level checks only. Compilation, shader validation and in-game comparison are pending.
