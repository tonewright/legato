# Legato

Legato adds secondary motion to animated skeletons. It takes the animated transforms for a frame and computes how a pendant, a soft region, a strand of hair or a hem follows through. You supply the rig, clock and renderer.

**[0.2.0 API frozen for integration](API.md) · Rust 1.95 · No external crate dependencies.** The workspace contains `legato` and [`legato-math`](crates/legato-math). CPU simulation works without a graphics device. The [HLSL kernels](docs/GPU.md) are optional.

| What should move? | Start here | Example |
| --- | --- | --- |
| A tip that lags, swings and settles after a stop | [`soft::Soft`](src/soft.rs) | [Measure a stop](examples/stop.rs) |
| Chains that bend, collide or move together around a hem | [`cloth::Cloth`](src/cloth.rs) | [Move a hanging segment](examples/chain.rs) |
| An existing rig with sparse or packed transforms | [`Slot` and `Pose`](src/slot.rs) | [Two independent instances](tests/pose.rs) |

## Interactive motion lab

[Build the offline demo](tools/lab/README.md) to compare three synchronized poses. Change the frame rate, tune a spring, scrub through a landing or see how a capsule deflects a linked hem. The page runs the Rust solvers compiled to WebAssembly.

[![Motion lab showing a landing with Classic and Directional displacement curves](docs/motion-lab.png)](tools/lab/README.md)

## Choosing a response

**Try a hard stop or a landing first.** A gentle walk can look identical in Classic and Directional. Keep the animation, spring settings and weights identical when comparing them.

| Choice | How to use it | What to expect |
| --- | --- | --- |
| **Off** | Use the original animated pose. Clear any additive outputs. | A baseline that still includes motion already in the animation. |
| **Classic** | Choose `SpringResponse::Classic`. | The full change in tip velocity drives the spring. Sudden stops can produce a large rebound. |
| **Directional** | Choose `SpringResponse::Directional`. | Keeps sideways motion, resists motion along the bone and softens large impacts. Free decay uses the same spring as Classic. |
| **Diagnostic** | Use `diagnostics::isolate` on a copy of the input bones. | Exaggerates motion so you can check joint selection and skin weights. Restore the normal settings before comparing responses. |

Classic and Directional are the two responses in the library. The host decides when to bypass simulation or enable diagnostic settings. A bone with `spring: None` can still inherit motion from its parent.

![Peak tip travel for five motions and the first 500 ms of vertical rebound after landing. Walking peaks match at 3.92 mm. Landing peaks are 13.75 mm for Classic and 10.70 mm for Directional.](docs/response.svg)

In this synthetic landing, the last sample more than 0.5 mm from the animated tip came **450 ms** after impact with Classic and **317 ms** with Directional. The bars measure distance in 3D. The curve shows signed vertical motion, so crossing zero means the tip passed through its animated height.

[Replay conditions, accessible table and CSV](docs/REPLAY.md) · The standalone CPU replay matches the archived samples. See the [cloth and shader results](docs/REPLAY.md#standalone-verification) for error measurements and test coverage.

## Tuning a spring

Pick a `Preset` and a `SpringResponse` separately. The returned `Spring` is editable. Firm and Soft use earlier integration values. Elastic and Heavy are provisional tuning suggestions. The archived replay above uses its own settings.

| Setting | Swing period | Settle to 5% | Angle limit | Stretch | Use |
| --- | ---: | ---: | ---: | ---: | --- |
| `Preset::Firm` | 0.20 s | 0.23 s | 8° | 0% | Short, quick follow-through |
| `Preset::Soft` | 0.26 s | 0.30 s | 22° | 0% | More room to turn after a stop |
| `Preset::Elastic` | 0.22 s | 0.60 s | 18° | 12% | Repeated rebound with length changes |
| `Preset::Heavy` | 0.42 s | 0.48 s | 14° | 0% | Slower swing with a restrained arc |
| `diagnostics::exaggerated()` | 0.50 s | 1.20 s | 30° | 0% | Verify joint selection with Directional |

Shorten `swing` for faster oscillations. Reduce `settle` for less lingering motion. Lower `limit` to constrain the arc. A rig can override the angle independently, and mesh clearance can reduce it further. The replay above uses **10°** for both modes.

```rust
use legato::{presets::Preset, soft::SpringResponse};

let mut spring = Preset::Soft.spring(SpringResponse::Directional);
spring.limit = 10_f64.to_radians();
```

`stretch` is a fraction of length. Use `0.1` for up to 10% extension or compression of the animated length. Directional accepts half of the lengthwise impulse when stretching is enabled and none at fixed length. Cloth has separate controls for frequency, damping and cone angle.

## Performance

[CPU timings, memory measurements and benchmark instructions](docs/PERFORMANCE.md) cover eight workloads at three frame rates, from 8 to 10,000 springs. The measured cases reused their storage after warm-up.

## Try it locally

Run from the checkout with the pinned Rust toolchain installed.

```sh
cargo run --locked --offline --example stop
cargo run --locked --offline --example chain
```

The [stop example](examples/stop.rs) prints time in microseconds and tip displacement in millimetres. It uses a fixed-length 80 mm bone moving at 1 m/s. It reports the peak and last sample above 0.5 mm on standard error. Change the `SpringResponse` to compare the same input. The [chain example](examples/chain.rs) moves the attachment 80 mm sideways over 0.25 s, then holds it still. Watch the tip continue to move after the attachment stops.

## Integrate a rig

Start with the [API contract and frame example](API.md). Both solvers follow the same lifecycle.

1. Supply bind-to-current transforms in a common space. Convert local joint transforms first.
2. Build the definition once with `Soft::new` or `Cloth::new`. Call `create_state()` per instance.
3. Call `step(&mut state, Pose::new(&animated), time)` once per [timestamp](src/time.rs).
4. Call `evaluate(&state, &mut output, Frame::Current)` for each draw. Start each output from the matching animated pose to avoid applying motion twice.
5. For comparisons, pass the animated and evaluated tip positions to [`diagnostics::Probe`](src/diagnostics.rs). Keep the input animation and measurement point identical.

Use [palette planning](API.md#palette-planning) to gather compact input rows and reserve additive destinations. [Active contacts and scale](API.md#active-contacts-and-scale) covers stale colliders and scaled chains.

### Porting to a new engine

| Requirement | API |
| --- | --- |
| Different up axis, including zero gravity | [`Gravity::with_down`](src/cloth.rs) accepts acceleration and a fallback direction. |
| More than 32 springs or 128 cloth bones | Keep the connected group intact on the CPU. For repeated spring reads use [a reusable workspace](API.md#reusable-evaluation-storage). |
| Cloth around a tail, moving cable or multiple limbs | [`Cloth::with_drape`](src/cloth.rs) accepts articulated colliders with one or more segments each. |
| Optional GPU acceleration | `prepare_gpu()` checks capacities and packing. Route unsupported definitions to the CPU. |

[Portability examples](tests/portability.rs) cover different scales, clock rollover, large sets, malformed fits and contact across multiple groups of segments. The current [cloth GPU layout](docs/GPU.md) requires matching headers and newly packed tables.

If nothing moves, check the [startup and reset rules](docs/SIMULATION.md), then compare the animated and simulated tip before skinning. If the tip moves but the mesh stays still, check the destination slot, vertex weights and additive blending.

[Portability and limits](docs/BOUNDARIES.md) · [GPU integration](docs/GPU.md) · [Dependencies](docs/DEPENDENCIES.md) · [Decisions](DECISIONS.md) · [Roadmap](ROADMAP.md) · [Contributing](CONTRIBUTING.md) · [Provenance](docs/PROVENANCE.md) · [GPL-3.0-or-later](LICENSE)
