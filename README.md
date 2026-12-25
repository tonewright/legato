# Legato

Legato adds secondary motion to animated skeletons. It takes the animated transforms for a frame and computes how a pendant, a soft region, a strand of hair or a hem follows through. You supply the rig, clock and renderer.

**Private preview · Rust 1.95 · No external crate dependencies.** The workspace contains `legato` and [`legato-math`](crates/legato-math). CPU simulation works without a graphics device. The [HLSL kernels](docs/GPU.md) are optional.

| What should move? | Start here | Example |
| --- | --- | --- |
| A tip that lags, swings and settles after a stop | [`soft::Soft`](src/soft.rs) | [Measure a stop](examples/stop.rs) |
| Chains that bend, collide or move together around a hem | [`cloth::Cloth`](src/cloth.rs) | [Move a hanging segment](examples/chain.rs) |
| An existing rig with sparse or packed transforms | [`slot::Slot` and `Held`](src/slot.rs) | [Two independent instances](tests/pose.rs) |

## Choosing a response

**Try a hard stop or a landing first.** A gentle walk can look identical in Classic and Directional. Keep the animation, spring settings and weights identical when comparing them.

| Choice | How to use it | What to expect |
| --- | --- | --- |
| **Off** | Use the original animated pose. Clear any additive outputs. | A baseline that still includes motion already in the animation. |
| **Classic** | Set `Spring.directional = false`. | The full change in tip velocity drives the spring. Sudden stops can produce a large rebound. |
| **Directional** | Set `Spring.directional = true`. | Keeps sideways motion, resists motion along the bone and softens large impacts. Free decay uses the same spring as Classic. |
| **Diagnostic** | Use Directional on one group at a time with a slower swing, longer settling time and larger limit. | Exaggerates motion so you can check joint selection and skin weights. Restore the normal settings before comparing responses. |

Classic and Directional are the two responses in the library. Off and Diagnostic are conventions a caller can implement. A bone with `spring: None` can still inherit motion from its parent.

![Peak tip travel for five motions and the first 500 ms of vertical rebound after landing. Walking peaks match at 3.92 mm. Landing peaks are 13.75 mm for Classic and 10.70 mm for Directional.](docs/response.svg)

In this synthetic landing, the last sample more than 0.5 mm from the animated tip came **450 ms** after impact with Classic and **317 ms** with Directional. The bars measure distance in 3D. The curve shows signed vertical motion, so crossing zero means the tip passed through its animated height.

[Replay conditions, accessible table and CSV](docs/REPLAY.md) · These are archived CPU samples from before the extraction. The standalone crates and GPU kernels still need verification.

## Tuning a spring

These starting points come from an existing integration. The crate takes explicit values. Choose the response independently of the timing.

| Preset | Swing period | Settle to 5% | Angle limit | Use |
| --- | ---: | ---: | ---: | --- |
| Firm | 0.20 s | 0.23 s | 8° | Short, quick follow-through |
| Soft | 0.26 s | 0.30 s | 22° | Slower follow-through with more room to turn |
| Diagnostic range | 0.38–0.56 s | 1.20 s | 22–32° | Check that motion reaches the intended vertices |

Shorten `swing` for faster oscillations. Reduce `settle` for less lingering motion. Lower `limit` to constrain the arc. A rig can override the angle independently, and mesh clearance can reduce it further. The replay above uses **10°** for both modes.

```rust
use legato::soft::Spring;

let spring = Spring {
    directional: true,
    swing: 0.26,
    settle: 0.30,
    limit: 10_f64.to_radians(),
    stretch: 0.0, // keep the length fixed
};
```

`stretch` is a fraction of length. Use `0.1` for up to 10% extension or compression of the animated length. Directional accepts half of the lengthwise impulse when stretching is enabled and none at fixed length. Cloth has separate controls for frequency, damping and cone angle.

## Try it locally

Run from the checkout with the pinned Rust toolchain installed.

```sh
cargo run --locked --offline --example stop
cargo run --locked --offline --example chain
```

The [stop example](examples/stop.rs) prints time in microseconds and tip displacement in millimetres. It uses a fixed-length 80 mm bone moving at 1 m/s. Change `directional` to compare responses. The [chain example](examples/chain.rs) moves the attachment 80 mm sideways over 0.25 s, then holds it still. Watch the tip continue to move after the attachment stops.

## Integrate a rig

1. Supply bind-to-current transforms in a common space. Convert local joint transforms first. Keep lengths, translations and reset distances in the same units.
2. Build the definition once. Call `.state()` for each instance and again when replacing its definition or resetting the clock.
3. Create one [`Timestamp`](src/time.rs) per frame. Pass it to `Soft::step_at` and `Cloth::advance_at`. Both ignore repeated and older timestamps.
4. Read with `Soft::pose` or `Cloth::read` into a fresh copy of the animated input for each draw. Reusing the previous output applies motion twice.

### Porting to a new engine

| Requirement | API |
| --- | --- |
| Different up axis, including zero gravity | [`Gravity::with_down`](src/cloth.rs) accepts acceleration and a fallback direction. |
| More than 32 springs or 128 cloth bones | `Soft::new_cpu` and `Cloth::new_cpu` keep connected groups intact. Reuse `PoseScratch` for repeated large spring reads. |
| Cloth around a tail, moving cable or multiple limbs | [`Cloth::try_drape`](src/cloth.rs) accepts articulated colliders with one or more segments each. |
| Optional GPU acceleration | `try_table()` checks capacities and packing. Route unsupported definitions to the CPU. |

[Portability examples](tests/portability.rs) cover different scales, clock rollover, large sets, malformed fits and contact across multiple groups of segments. The current [cloth GPU layout](docs/GPU.md) requires matching headers and newly packed tables.

If nothing moves, check the [startup and reset rules](docs/SIMULATION.md), then compare the animated and simulated tip before skinning. If the tip moves but the mesh stays still, check the destination slot, vertex weights and additive blending.

[Portability and limits](docs/BOUNDARIES.md) · [GPU integration](docs/GPU.md) · [Dependencies](docs/DEPENDENCIES.md) · [Decisions](DECISIONS.md) · [Roadmap](ROADMAP.md) · [Contributing](CONTRIBUTING.md) · [Provenance](docs/PROVENANCE.md) · [GPL-3.0-or-later](LICENSE)
