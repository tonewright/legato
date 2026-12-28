# Pose-driven motion

[API](../API.md#pose-driven-groups) · [GPU kernels](GPU.md#driven-groups) · [Measurements](PERFORMANCE.md#driven-groups)

Use a relative pose to translate a joint, scale it along independent axes or fade its local response with motion speed. All three are optional. A folding bracket, for example, can slide a hinge as its arm rotates and compress a pad only during fast movement.

| Control | Input | Output |
| --- | --- | --- |
| Translation | Relative direction and optional recent change | Offset in bind-space scene units |
| Scale | Same inputs, separate coefficients | Three positive scale factors about the joint |
| Activation | Filtered rate of direction change | Display weight from zero to one |

The host selects slots, axes, coefficients and limits. Keep fitting, naming, units conversion and asset storage outside Legato.

## Opt in at construction

Build `soft::driven::Driven` for groups that need these controls. Use `Soft` for ordinary springs. Both share the integrator. Only driven groups allocate driver history.

```rust
use legato::{Frame, Limits, Pose, Timestamp, math::Affine, soft::{Bone, driven::*}};
# fn main() -> Result<(), Box<dyn std::error::Error>> {
let bones = [Bone {
    slot: 2, joint: [0.; 3], tip: [0., 0.1, 0.],
    after: None, spring: None, adds: None,
}];
let arm = Direction {
    reference: 0,
    first: Axis { slot: 1, bind: [0., 1., 0.] },
    second: None,
    lag_seconds: None,
    activation: None,
};
let slide = Map {
    pose: &[[[0.02, 0., 0.], [0.; 3], [0.; 3]]],
    lag: &[],
    limit: [0.01, 0., 0.],
};
let target = Target {
    bone: 0, driver: Driver::Direction(0), translation: Some(slide), scale: None,
};
let rig = Driven::new(Config {
    bones: &bones,
    limits: Limits { gap: 0.1, jump: 1. },
    directions: &[arm],
    bends: &[],
    targets: &[target],
})?;
let mut state = rig.create_state();
let mut pose = [Affine::IDENTITY; 3];
pose[1].m[0][1] = 0.25;
pose[1].m[1][1] = (1.0_f64 - 0.25_f64.powi(2)).sqrt();
rig.step(&mut state, Pose::new(&pose), Timestamp::from_micros(1))?;
rig.evaluate(&state, &mut pose, Frame::Current)?;
assert!((pose[2].t[0] - 0.005).abs() < 1e-10);
# Ok(())
# }
```

A relative X component of 0.25 moves the joint 0.005 scene units along bind X. At 0.8 the limit holds it at 0.01. Set `spring: None` for a correction alone.

## Drive a hinge

Use three points in chain order. Each point has a palette slot and a bind position in scene units. The angle is zero when straight and increases toward π as the chain folds in either direction.

```rust
use legato::{Frame, Limits, Pose, Timestamp, math::Affine, soft::{Bone, driven::*}};
# fn main() -> Result<(), Box<dyn std::error::Error>> {
let bend = Bend {
    points: [
        Point { slot: 0, bind: [-1., 0., 0.] },
        Point { slot: 1, bind: [0.; 3] },
        Point { slot: 2, bind: [1., 0., 0.] },
    ],
    onset_radians: 90_f64.to_radians(),
};
let slide = Map {
    pose: &[Bend::coefficients([0.02, 0., 0.])],
    lag: &[],
    limit: [0.02, 0., 0.],
};
let bones = [Bone {
    slot: 3, joint: [0.; 3], tip: [0., 0.1, 0.],
    after: None, spring: None, adds: None,
}];
let target = Target { bone: 0, driver: Driver::Bend(0), translation: Some(slide), scale: None };
let rig = Driven::new(Config {
    bones: &bones,
    limits: Limits { gap: 0.1, jump: 1. },
    directions: &[],
    bends: &[bend],
    targets: &[target],
})?;
let mut state = rig.create_state();
let mut pose = [Affine::IDENTITY; 4];
pose[2].t[0] = -2.; // Fold the end back onto the start.
rig.step(&mut state, Pose::new(&pose), Timestamp::from_micros(1))?;
rig.evaluate(&state, &mut pose, Frame::Current)?;
assert!((pose[3].t[0] - 0.02).abs() < 1e-10);
# Ok(())
# }
```

Set onset in radians from zero up to, excluding, π. The signal is `max(0, cos(onset) − cos(angle))`. With a 90° onset, 120° gives half the gain and 180° gives the full gain. Other onsets change the maximum to `1 + cos(onset)`.

Use one `Bend::coefficients` matrix per enabled map. The signal occupies X and the other components stay zero. A bend responds immediately, with no lag or activation. Missing points or either segment at most 1e-6 scene units long give zero correction. Keep palette origins near the rig to preserve small differences in f32.

## Configure a group

- **Direction** measures one or two axes against the same animated reference. Choose a transverse axis to detect twist.
- **Bend** measures the angle at the middle of three points.
- **Target** joins a bone to its `Driver::Direction(i)` or `Driver::Bend(i)`. Any number of targets can share a driver. Assign at most one target per bone. A target needs translation, scale or an activation gate on a spring.
- **Map** takes one 3×3 matrix per driver axis for each enabled term. Use an empty slice to omit a term. Enable at least one. Lag requires a positive `lag_seconds`. Each output row has a nonnegative symmetric limit.
- **Scale** uses an orthonormal basis with axes as columns. Fractional limits must stay below one to keep scale positive.
- **Activation** takes finite chord speeds `0 ≤ low < high` and a positive smoothing time in seconds. A new gate starts closed.

Construction copies the settings. A `ConfigError` names the slice and index of the first invalid entry. Use the [spring lifecycle](../API.md#one-simulation-frame) with dedicated state. Call `with_influence` before creating state. For CPU groups over 32 bones, reuse `create_workspace()` with `evaluate_with_workspace()`. It stays empty for groups that need no parent storage.

## Sample once

Each step reads the original animation. For unit bind axis `a`, reference matrix `R` and source matrix `A`, the signal is

```text
u = normalize(inverse(R) × A × a)
pose = u − a
alpha(tau) = 1 − exp(−dt / tau)
mean += alpha(lag_seconds) × (u − mean)
lag = u − mean
```

Common motion cancels. Only the spring receives travel. Activation averages `length(u − previous_u) / dt` across the axes and smooths that speed with `alpha(seconds)`.

```text
z = clamp((speed − low) / (high − low), 0, 1)
gate = z² × (3 − 2z)
```

Without activation, the gate is one. The gate multiplies static influence on local translation, scale, spring angle and stretch. Inherited motion keeps its full weight. A closed gate leaves history running.

## Compose once

Sum the matrix-vector products over the enabled terms and axes for each map. Clamp each component, then multiply by `influence × gate`. Call the results translation `d` and fractional scale `s`.

For bind pivot `j`, scale basis `B` and animated affine `P`, the result is

```text
Q = B × diag(1 + s) × transpose(B)
C(x) = j + d + Q × (x − j)
output = parent_delta ∘ spring_delta ∘ P ∘ C
```

The spring uses the original animated joint and lever. Corrections never feed back into integration. Scale keeps the pivot fixed and has no volume constraint. Translation follows the animated basis. Children inherit the full delta once.

## History and missing inputs

`input_slots()` lists bone sources first, then each direction driver's reference and axes, then each bend's three points. Duplicates are retained. Compact rows cover the bone prefix. Keep driver slots in the original palette, even when masked. Masks index palette slots. Use matching animated rows for each evaluation.

| Event | Driver behavior |
| --- | --- |
| New, gap or jump | Clear previous correction. Seed direction and mean from the valid pose. Lag and speed start at zero. Ungated pose maps apply immediately. |
| Advance | Save the previous response. Update each shared driver once. |
| Older or duplicate | Older samples do nothing. At the same timestamp, a late driver can return `Filled` and change current output even for an already sampled bone. Previous output stays intact. |
| Masked or degenerate driver | Neutral correction. Close an enabled gate. Preserve the previous sample for one advance. Reseed when complete. |
| Missing target | A narrower duplicate mask preserves previously accepted rows. Missing additive targets emit zero for that dispatch. |

Provide finite transforms. For directions, both backends reject zero reference magnitude, absolute determinant ≤ 1e-6 after scaling by the largest absolute component, or relative axis length ≤ 1e-6. A singular target suppresses its scale only.

## CPU and GPU storage

Groups without springs or parents skip integration. The CPU checks jumps and saves tips in one pass. Evaluation needs no parent workspace, even above 32 bones. Both backends apply the correction directly in bind space while retaining the singular scale check.

The CPU batches adjacent direction drivers with the same reference slot, first source slot, second axis and filter settings. Their first bind directions can differ. The batch shares input reads and a reference inverse. It reuses exact smoothing factors while the step interval stays constant. Each driver keeps independent history.

The CPU shares coefficient arrays even across channels with different limits or bases. Targets with the same maps and driver share one response. Each target retains its own pivot and influence. For springs with an identity linear transform, even a rotated scale basis applies directly in bind space. Translation can still vary. The CPU selects storage from the definition.

| Rig | Cached data and evaluation |
| --- | --- |
| Independent, every bone a targeted spring | Store input and final output per spring. Recompute only changed rows. No parent workspace. |
| Independent, no springs | Expand each shared correction once. No per-bone output cache. |
| Other groups, including parented bones | Store local motion per targeted spring. Reapply parents at read time. Changing one parent preserves its children's local results. |

Both frames use exact input comparisons. Missing or late samples invalidate affected rows. On x64, both frames together use 400 bytes per completed row or 448 per local spring, plus 112 per binding. Independent springless groups use 160 bytes per binding. Smoothing factors cost 24 bytes per direction batch. See [CPU timings and storage](PERFORMANCE.md#cpu-spring-history).

The [GPU entry point](GPU.md#driven-groups) projects source axes before jump detection completes, then samples drivers alongside spring integration. Each bone reserves two composed rows and one input row for incomplete steps. Previous reads reuse the saved linear transform and relative translation. Bend-only batches can use a scalar shader without changing the table or history. GPU packing reuses compatible translation and scale channels independently across the group.

GPU groups support 32 bones. Drivers never outnumber bones, as each needs its own target. CPU groups have no fixed bone limit. Split independent trees only. Keep outputs disjoint from other groups' inputs. Duplicated drivers need matching clocks and availability.

## Constants

| Value | Meaning |
| --- | --- |
| `1e-6` | Separate tolerances for the normalized determinant, relative axis length and basis validation. |
| `1e-6` scene units / `1e-9` ratio | Minimum spring lever length and minimum transverse offset as a fraction of that length. |
| `0.05` / `1.5` | Remaining amplitude at settle time and the existing directional energy limit in swing radii. |
| `32` | Coefficient headroom. Up to 12 terms per component have magnitude at most two before multiplication. |
| `0.001` | Below this ratio of elapsed time to smoothing time, HLSL uses the quadratic expansion of `1 − exp(−r)`. |
| `LGD4` | Tag of the packed GPU table. |

See the [packed layout](../src/gpu/driven.rs) and [benchmark settings](PERFORMANCE.md#driven-groups).

## Release checks

| Gate | Required result |
| --- | --- |
| Ordinary groups | Springs and cloth keep their layouts, state sizes and replay outputs. |
| Motion | Replay fixed and uneven frame intervals. Review any change in reference motion before release. |
| Hot path | Zero warm allocations with prepared storage. No new locks, blocking readbacks or per-group dispatches. |
| Numerical | Each CPU/GPU component differs by <0.0005 on identical f32 inputs. Retain all [existing replay checks](REPLAY.md). |
| GPU time | Each workload at 384 bones and one instance must complete the current step and previous read together in ≤50 µs at both median and p90. |

**Optimization targets.** Aim for ≤5% median and ≤10% p90 overhead per CPU and GPU path against plain springs or passive rows in the same build. Report misses separately. They do not block release.

**Regression checks.** Compare the same workload across release builds on the same machine. Alternate builds and report median and p90 changes separately from feature overhead. See [paired timings](PERFORMANCE.md#driven-groups).
