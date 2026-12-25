# Simulation contract

Use finite transforms in one coordinate system. A slot supplies a row-major affine transform that maps a bind-space point to the current pose. `Slot` supports an `Affine` or twelve packed f32 values, and consumers can implement it for their own types. The library treats the bind-space units consistently across geometry, translations, radii, acceleration and jump distance.

## Time

Build a [`Timestamp`](../src/time.rs) from whole microseconds, a `Duration` or nonnegative finite seconds. The latter two conversions return `None` on overflow and round to microseconds. Use the same timestamp for every instance in a frame.

Follow the [shared lifecycle](../API.md). Pass a palette via `Pose::new(&palette)` or supply compact transforms in definition order with `with_rows(&rows)`. The palette can be empty in the latter case if no collision inputs are required. Evaluating a frame always uses a full output palette.

Repeated or older timestamps return `Step::Unchanged` after input validation, except that a repeated spring sample can fill previously missing rows with `Step::Filled`. Recreate state to seek. Integer subtraction precedes conversion to seconds. A gap or jump resets both history samples to the new baseline.

## Springs

Define each bone with a joint, a distinct tip, a source slot and an optional spring. A parent index in `after` must precede the child. A bone with no spring only follows its parent. CPU slots and parent indices use `usize`. For sets above 32 bones use [reusable evaluation storage](../API.md#reusable-evaluation-storage) to avoid temporary allocations.

| Parameter | Meaning |
| --- | --- |
| `swing` | Duration of a small oscillation in seconds |
| `settle` | Seconds for the small-motion envelope to reach 5% |
| `limit` | Maximum rotation in radians, positive and at most π/2 |
| `stretch` | Fractional length change in [0, 1). Zero keeps length fixed. |
| `SpringResponse::Directional` | Suppress axial impulses for a fixed length, halve them for a stretching bone, and ease newly injected energy during hard stops |

The response stiffens near the limit. Set `adds` to a separate destination to leave the animated row intact and output a delta. Each destination is unique. Additive bones can share a read-only source. Keep additive outputs disjoint from inputs. GPU packing reserves the all-ones u32 value.

Supply elapsed root translation in `Pose::with_travel` only when the input pose omits it. The first step establishes a pose, the second estimates velocity, and later changes of velocity drive motion. A slot absent from `Pose::with_mask` loses current motion while the prior displacement remains readable for one frame. The mask addresses original slots even with compact rows. Missing mask words mean absent slots. Keep storage for every specified row.

## Chains

A chain is unbranched, parents precede children, and each last segment declares a tip. Use `Gravity::earth(up, metres_per_unit)` with a finite nonzero direction and positive scale. The solver targets 120 Hz, with up to four integration steps per update. A stationary identity pose preserves the authored sag. Substeps interpolate animated segment lengths separately from direction. Final evaluation uses each transformed segment length. See [active contacts and scale](../API.md#active-contacts-and-scale). See [porting a rig](BOUNDARIES.md) for gravity, units and axis assumptions. Give related chains a common ring identifier to share motion.

Use positive finite lengths, radii, scale and reset thresholds. [`fit`](../src/fit.rs) returns `None` for empty or unequal joint and slot slices, duplicate slots, nonfinite positions or degenerate links. It can infer the last tip from vertices or the previous segment length.

## Choosing down

Convert an acceleration vector with `.into()` for the cloth configuration or pass it directly to the fitter for the usual case. Use `Gravity::with_down` to choose a separate direction for collapsed segments and for fitting or ordering hoops in zero gravity. A finite, nonzero direction is normalized. For example, a weightless Y-up rig can use

```rust
use legato::cloth::Gravity;

let field = Gravity::with_down([0.0; 3], [0.0, -1.0, 0.0]).unwrap();
```

## Articulated draping

Capsules provide simple push-out. To spread corrections across neighboring cloth points, call `with_drape` on an owned cloth definition with a slice of colliders and root **indices in the bone list**. Each collider has one palette slot per segment, one more rest joint than slots, and radii at each joint and midpoint.

```rust
use legato::collision::Collider;

let guide = Collider {
    slots: vec![4, 5, 6],
    at: vec![[0.0, 0.0, 0.0], [0.0, -0.2, 0.0], [0.0, -0.4, 0.0], [0.0, -0.5, 0.0]],
    radii: vec![0.05, 0.05, 0.04, 0.04, 0.03, 0.025, 0.02],
};
```

Preparation returns a [`DrapeError`](../src/collision.rs) for bad inputs, an empty selection or no contact candidates. The method consumes the definition. Keep the original and prepare a clone if you need a fallback. Use `has_drape` to inspect the result. The field uses a dense matrix over selected bones, so setup uses quadratic storage and cubic inversion time. Limit the selection to chains that need contact.

Use `Pose::with_active_colliders` to omit stale chains before reading their slots. The CPU also ignores a collider for a frame if its transforms are singular or adjacent segments separate beyond their joint radius.

Use `State::set_drapes` to enable or disable the final pass for subsequent steps. A definition with a contact field always requires CPU evaluation. Create fresh state for a changed topology, collision set, spring configuration or clock reset. A mismatched definition returns `FrameError::WrongDefinition` even for identical dimensions.
