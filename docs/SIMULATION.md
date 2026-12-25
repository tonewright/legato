# Simulation contract

Use finite transforms in one coordinate system. A slot supplies a row-major affine transform that maps a bind-space point to the current pose. `Slot` supports an `Affine` or twelve packed f32 values, and consumers can implement it for their own types. The library treats the bind-space units consistently across geometry, translations, radii, acceleration and jump distance.

## Springs

Define each bone with a joint, a distinct tip, a source slot and an optional spring. A parent index in `after` must precede the child. A bone with no spring only follows its parent. There are at most 32 entries.

| Parameter | Meaning |
| --- | --- |
| `swing` | Duration of a small oscillation in seconds |
| `settle` | Seconds for the small-motion envelope to reach 5% |
| `limit` | Maximum rotation in radians, positive and at most π/2 |
| `stretch` | Fractional length change in [0, 1). Zero keeps length fixed. |
| `directional` | Suppress axial impulses for a fixed length, halve them for a stretching bone, and ease newly injected energy during hard stops |

The response stiffens near the limit. Set `adds` to a separate destination to leave the animated row intact and output a delta. Each destination is unique. Additive bones can share a read-only source. Keep additive outputs disjoint from inputs. The all-ones u32 value is reserved.

`Soft::step` takes a wrapping u32 microsecond clock. Supply elapsed root translation in `travel` only when the input pose omits it. The first step establishes a pose, the second estimates velocity, and later changes of velocity drive motion. Repeating a timestamp leaves the state alone. A gap or a jump resets it. A missing row in `Held` loses its history. Read with `Soft::pose` against a copy of the input.

## Chains

`Cloth::advance` takes a monotonic time in seconds. A chain is unbranched, parents precede children, and each last segment declares a tip. The maximum is 128 bones. Use `gravity(up, metres_per_unit)` with a unit direction and positive scale. The solver targets 120 Hz, with up to four integration steps per update. A stationary identity pose preserves the authored sag. See [porting a rig](BOUNDARIES.md) for gravity, units and axis assumptions. Give related chains a common ring identifier to share motion.

Use positive finite lengths, radii, scale and reset thresholds. Pass matching, nonempty joint and slot slices to `cloth::fit::fit`. With no joints, a nonempty slot slice and a vertex dominated by its first slot can cause the fitter to index a missing joint.

Capsules ride other slots. The optional leg drape follows the chain solution on the CPU. Enable or disable it on an instance with `State::set_drapes`. Use `Cloth::read` with the animated input for the requested frame. An output palette from the previous call would apply motion twice.

Create the state from the exact definition in use. Recreate it for a changed topology, collision set, spring configuration or clock reset. A dimension check cannot detect two different rigs with equal counts.
