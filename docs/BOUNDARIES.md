# Prepare a rig

Legato simulates bones. Your engine supplies animation, skinning, time and rendering. Cloth uses chains of bones to move a weighted mesh. It does not simulate individual triangles.

## Porting a rig

1. Resolve bone names and compose the local transforms through the skeleton hierarchy.
2. For each bone, multiply its current global transform by its inverse global bind transform. At rest, this should give the identity.
3. Store the transforms in a [palette](../API.md#palette-planning). Assign each bone a slot and list parents before children.
4. Define joints, tips and collision geometry in the same bind space.
5. [Step and evaluate](../API.md#one-simulation-frame) before skinning. Check the tip position before debugging mesh weights.

## Units and time

Pick one length unit for positions, radii, translations, root travel and jump thresholds. Supply acceleration in scene units per second squared.

| Rig | Gravity | Reset after a 1 m jump |
| --- | --- | --- |
| Y up, centimetres | `Gravity::earth([0.0, 1.0, 0.0], 0.01)` | `jump: 100.0` |
| Z up, metres | `Gravity::earth([0.0, 0.0, 1.0], 1.0)` | `jump: 1.0` |

`Gravity::earth` requires a nonzero up vector and positive metres per unit. To supply acceleration directly, use `.into()`. A zero vector defaults to negative Z for fitting, ring order and collapsed segments.

For zero gravity with Y up, set the fallback explicitly.

```rust
use legato::cloth::Gravity;

let gravity = Gravity::with_down([0.0; 3], [0.0, -1.0, 0.0]).unwrap();
```

Use one [timestamp](../API.md#units-time-and-failure) per frame. Cloth targets 120 Hz and takes at most four steps per update. If five or more ticks are due, it divides the elapsed time into four longer steps.

## Choose a backend

- **CPU** supports large connected sets and [articulated draping](SIMULATION.md#articulated-draping). Reuse [spring storage](../API.md#reusable-evaluation-storage) for sets above 32 bones.
- **GPU** requires a [supported definition](GPU.md#limits) and host-provided bindings. Map sparse IDs to dense slots before packing. Split only independent groups.

[Portability tests](../tests/portability.rs) cover scale, rollover and contact across multiple groups of segments.
