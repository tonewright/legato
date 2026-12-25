# Simulation contract

Use finite transforms in one coordinate system. A slot supplies a row-major affine transform that maps a bind-space point to the current pose. `Slot` supports an `Affine` or twelve packed f32 values, and consumers can implement it for their own types. The library treats the bind-space units consistently across geometry, translations, radii, acceleration and jump distance.

## Time

Build a [`Timestamp`](../src/time.rs) from whole microseconds, a `Duration` or nonnegative finite seconds. The latter two conversions return `None` on overflow and round to microseconds. Use the same timestamp for every instance in a frame.

| Input | Call |
| --- | --- |
| Spring palette | `Soft::step_at` |
| Spring rows already gathered in definition order | `Soft::step_rows_at` |
| Cloth palette and optional saved rows | `Cloth::advance_at` |

Repeating or rewinding this clock returns `Still` and preserves history. Recreate state to seek. Integer subtraction precedes conversion to seconds. The compatibility entry points still take wrapping u32 microseconds for springs and f64 seconds for cloth. Switching between clock representations within an instance resets it with `Gap`.

## Springs

Define each bone with a joint, a distinct tip, a source slot and an optional spring. A parent index in `after` must precede the child. A bone with no spring only follows its parent. `Soft::new` accepts up to 32 entries. `Soft::new_cpu` removes the workgroup limit while retaining u32 IDs. For large sets, `pose` allocates temporary parent transforms. Use `pose_with_scratch` and reuse a `PoseScratch::default()` between draws to amortize that allocation.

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

`Cloth::advance` takes a monotonic time in seconds. A chain is unbranched, parents precede children, and each last segment declares a tip. `Cloth::new` accepts up to 128 bones. `Cloth::new_cpu` uses native indices and allows longer chains. Use `gravity(up, metres_per_unit)` with a unit direction and positive scale. The solver targets 120 Hz, with up to four integration steps per update. A stationary identity pose preserves the authored sag. See [porting a rig](BOUNDARIES.md) for gravity, units and axis assumptions. Give related chains a common ring identifier to share motion.

Use positive finite lengths, radii, scale and reset thresholds. [`fit`](../src/cloth/fit.rs) returns `None` for empty or unequal joint and slot slices, duplicate slots, nonfinite positions or degenerate links. It can infer the last tip from vertices or the previous segment length.

## Choosing down

Pass an acceleration vector to the cloth constructor and fitter for the usual case. Use `Gravity::with_down` to choose a separate direction for collapsed segments and for fitting or ordering hoops in zero gravity. A finite, nonzero direction is normalized. For example, a weightless Y-up rig can use

```rust
use legato::cloth::Gravity;

let field = Gravity::with_down([0.0; 3], [0.0, -1.0, 0.0]).unwrap();
```

## Articulated draping

Capsules provide simple push-out. To spread corrections across neighboring cloth points, call `try_drape` on a mutable cloth definition with a slice of colliders and root **indices in the bone list**. Each collider has one palette slot per segment, one more rest joint than slots, and radii at each joint and midpoint.

```rust
use legato::cloth::Collider;

let guide = Collider {
    slots: vec![4, 5, 6],
    at: vec![[0.0, 0.0, 0.0], [0.0, -0.2, 0.0], [0.0, -0.4, 0.0], [0.0, -0.5, 0.0]],
    radii: vec![0.05, 0.05, 0.04, 0.04, 0.03, 0.025, 0.02],
};
```

Preparation returns a [`DrapeError`](../src/cloth.rs) for bad inputs, an empty selection or no contact candidates. Failure preserves the previous field. Use `has_drape` to inspect it and `clear_drape` to remove it. The field uses a dense matrix over selected bones, so setup uses quadratic storage and cubic inversion time. Limit the selection to chains that need contact.

The CPU ignores a collider for a frame if its transforms are singular or adjacent segments separate beyond their joint radius. The `Leg` and `laid_over` adapter additionally checks whether the base still follows the selected roots and clears the field on invalid input. It accepts any number of two-segment legs.

Enable or disable the final pass per instance with `State::set_drapes`. Use `Cloth::read` with a fresh copy of the animated pose for the requested frame. An output palette from the previous call would apply motion twice.

Create the state from the exact definition in use. Recreate it for a changed topology, collision set, spring configuration or clock reset. A dimension check cannot detect two different rigs with equal counts.
