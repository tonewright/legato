# Tune and troubleshoot motion

Start with the [frame loop](../API.md#one-simulation-frame). To compare settings without a rig, use the [motion lab](../tools/lab/README.md).

## Springs

A spring reacts to **changes in tip velocity**. The first sample sets the position. The second estimates velocity. A sudden stop on the third sample produces a visible rebound.

Start with `Preset::Soft` for a fixed-length spring. Choose a [preset](../src/presets.rs)
for the motion you want, then change one value at a time.

| Preset | Motion | Period | Settle to 5% | Angle limit | Stretch |
| --- | --- | ---: | ---: | ---: | ---: |
| Firm | Short, narrow swing | 0.20 s | 0.23 s | 8° | 0% |
| Soft | Wider swing | 0.26 s | 0.30 s | 22° | 0% |
| Elastic | Longer rebound with stretch | 0.22 s | 0.60 s | 18° | 12% |
| Heavy | Slow swing | 0.42 s | 0.48 s | 14° | 0% |

Elastic and Heavy are provisional.

| Goal | Change |
| --- | --- |
| Faster oscillation | Shorten `swing`, the period in seconds. |
| Less lingering motion | Reduce `settle`, the time for small oscillations to decay to 5%. |
| Smaller arc | Lower `limit` in radians. The spring stiffens near the limit. |
| Fixed length | Set `stretch` to zero. A value of 0.1 allows up to 10% extension or compression. |

**Classic** applies the full velocity change. **Directional** softens large impacts while preserving sideways motion. Along the bone it accepts half the impulse when stretch is enabled and none at fixed length. Both use the same free decay.

For an **Off** comparison, use the animated pose and clear any additive destinations. Keep settings, weights and input motion identical across runs.

## Measure one bone

1. Copy the bone list. Call `diagnostics::isolate(&mut bones, index)` before building the solver. An invalid index returns `false` without changing the list.
2. Run a hard stop. The selected bone uses an exaggerated Directional spring (0.50 s period, 1.20 s settling time, 30° limit, fixed length). Its children still inherit motion.
3. Restore the original settings and create fresh state. Create one [`Probe::new(threshold)`](../src/diagnostics.rs) per point and replay. Use scene units for the threshold.

Call `observe(time, animated_tip, evaluated_tip)` in a common space. It returns `false` for nonfinite distances and repeated or older timestamps.

| Query | Result |
| --- | --- |
| `samples()` | Accepted sample count |
| `peak()` | Earliest peak time and distance, if measured |
| `last_above()` | Last time strictly above the threshold, if any. Subtract the stop time to measure the rebound duration. |

The [stop example](../examples/stop.rs) uses a 0.5 mm threshold. See [measured responses](REPLAY.md) for a comparison.

## Chains

- Build each strand in parent-first order without branches. Give only the last segment a tip.
- Set `stiff` in hertz, `damp` as a ratio of critical damping and `cone` in radians.
- Give roots the same `Ring` ID to share motion across strands.
- Set [gravity and scale](BOUNDARIES.md#units-and-time) for the rig. The rest shape already includes sag.

To estimate settings from mesh vertices, call `fit::fit(joints, slots, seen, gravity)`. Supply one unique slot per joint and a `Seen` per bind-space vertex. The fitter can infer the last tip from vertices or the previous segment length. Empty, mismatched, nonfinite or degenerate inputs return `None`. Use `fit::cone` for a per-segment angle.

## Articulated draping

Use a `Capsule` for simple contact. For an obstacle with moving joints, CPU draping spreads the correction across nearby cloth points.

1. Supply one slot per segment, one more rest joint than slots, and radii at alternating joints and midpoints.
2. Call `cloth.with_drape(&colliders, &roots)` with **root indices in the bone list**. The call consumes the definition. Clone it first if you need a fallback.
3. Create state from the returned definition. Check `has_drape()` and toggle the pass with `state.set_drapes(bool)`.

```rust
use legato::collision::Collider;

let guide = Collider {
    slots: vec![4, 5],
    at: vec![[0.0, 0.0, 0.0], [0.0, -0.2, 0.0], [0.0, -0.4, 0.0]],
    radii: vec![0.05, 0.05, 0.04, 0.04, 0.03],
};
```

Preparation can return [`DrapeError`](../src/collision.rs) for invalid inputs or no contact candidates. Limit the selected chains. For n selected bones, setup needs O(n²) storage and O(n³) inversion time.

[Mask stale colliders](../API.md#active-contacts-and-scale) before stepping. The CPU skips singular transforms and segments that separate beyond the joint radius.

## Troubleshooting

| Symptom | Check |
| --- | --- |
| No motion | Verify increasing timestamps and changing velocity. Repeated `Gap` or `Jump` results indicate resets. |
| Tip moves but the mesh stays still | Check the output slot, skin weights and additive blending. |
| Motion doubles | Start each evaluation from the animated pose. Supply `with_travel` only if the pose omits root motion. |
| A spring reappears at rest | Masked springs lose their current motion. The prior displacement remains available for one frame. |
| Cloth ignores a collider | Check its mask bit, transform and joint continuity. Ordinary capsules always remain active. |
