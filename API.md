# Legato 0.4.0 API

[Add the dependency](docs/DEPENDENCIES.md) · [Prepare a rig](docs/BOUNDARIES.md) · [GPU setup](docs/GPU.md) · [Upgrading from 0.3](CHANGELOG.md#upgrading-from-03)

## One simulation frame

Build a definition once. Call `create_state()` for each instance. Every frame, call `step` once, then `evaluate` on a fresh copy of the animated pose.

This example moves a pendant 10 mm sideways, then stops. Three samples establish its position, measure its velocity and trigger the rebound.

```rust
use legato::{Frame, Limits, Pose, Timestamp};
use legato::math::Affine;
use legato::presets::Preset;
use legato::soft::{Bone, Config, Soft, SpringResponse};

let bone = Bone {
    slot: 0,
    after: None,
    joint: [0.0; 3],
    tip: [0.0, -0.08, 0.0], // 80 mm in a metre-based rig
    spring: Some(Preset::Soft.spring(SpringResponse::Directional)),
    adds: None,
};
let solver = Soft::new(Config {
    bones: &[bone],
    limits: Limits { gap: 0.1, jump: 1.0 },
}).unwrap();
let mut state = solver.create_state();

for (us, x) in [(0, 0.0), (16_667, 0.01), (33_333, 0.01)] {
    let animated = [Affine { t: [x, 0.0, 0.0], ..Affine::IDENTITY }];
    let time = Timestamp::from_micros(us);
    solver.step(&mut state, Pose::new(&animated), time).unwrap();

    let mut output = animated;
    solver.evaluate(&state, &mut output, Frame::Current).unwrap();
    let tip = output[0].apply(bone.tip);
    println!("{us} µs, tip x = {} m", tip[0]);
}
```

At the stop, the pivot stays at 10 mm while the simulated tip reaches about 18 mm.

Use `Frame::Previous` with the **previous animated pose**. You can evaluate either frame repeatedly. Reusing the last output as input applies the motion twice.

[Complete spring example](examples/stop.rs) · [Cloth example](examples/chain.rs) · [Contract tests](tests/api.rs)

## Building a definition

| Solver | Constructor | Bone setup |
| --- | --- | --- |
| Springs | `Soft::new(soft::Config { bones, limits })` | Give each `Bone` a joint and tip. Use `spring: None` to inherit parent motion only. |
| Pose-driven | `Driven::new(soft::driven::Config { bones, limits, directions, bends, targets })` | The same `Bone` list as springs. A spring is optional. |
| Chains | `Cloth::new(cloth::Config { bones, capsules, gravity, limits })` | Use one `Hung` per segment. Only the last segment specifies a tip. Give related roots the same `Ring` ID. |

- List parents before children. `after` and drape roots index the bone list. `slot` indexes the transform palette. Both use `usize`.
- Constructors borrow their slices and own the validated data. Cloth takes ownership of `capsules`.
- Share definitions across threads (`Send + Sync`). Each step needs exclusive access to its state. Concurrent evaluations need separate output buffers.
- Cloning a definition preserves its identity. Cloning state copies its history. Rebuilding a definition or adding [articulated draping](docs/SIMULATION.md#articulated-draping) requires new state.

### Accepted configuration ranges

Use finite values in one coordinate system. Constructors reject settings that overflow solver coefficients.

| Input | Range and units |
| --- | --- |
| Rest length | Greater than 0.000001 scene units |
| `Limits` | `gap` ≥ 1 µs in seconds, `jump` > 0 in scene units. Cloth caps the gap at 0.25 s. |
| `soft::Spring` | `swing` and `settle` > 0 seconds, `limit` in (0, π/2] radians, `stretch` in [0, 1) |
| `cloth::Swing` | `stiff` ≥ 0 Hz, `damp` ≥ 0, `cone` in [0, π] radians |
| `collision::Capsule` | Positive radius in scene units. Its slot must be separate from cloth outputs. |

## Pose-driven groups

[Driven motion](docs/DRIVEN.md) moves or scales a joint from another bone's pose, or fades a spring in as that pose moves faster. Build a `Driven` for the groups that need it. It has its own state and GPU table. `Soft` and `Cloth` definitions stay as they are.

- `directions` measure one or two axes against a reference bone. `bends` measure the angle of [three points](docs/DRIVEN.md#drive-a-hinge).
- Each `Target` names its bone and its driver, `Driver::Direction(i)` or `Driver::Bend(i)`. Each index counts its own slice.
- Give a bone at most one target and every driver at least one.

Every driver reads the palette you pass to `step`, before any output is written. A driver can read an animated bone source, but not an additive destination.

## Optional influence

Apply `with_influence(&[0.0, 0.5, 1.0])` to a three-bone `Soft`, `Driven` or `Cloth` before creating state.
Supply one finite `f32` from zero to one per definition entry. Invalid inputs return `None`.
Omit the call for full motion. A changed definition needs fresh history.

- Springs scale the bounded angle and length change. A zero-weight child still follows a moving parent. Driven weights also scale local translation and fractional scale.
- Cloth blends the predicted tip toward the animated segment before contact and length projection.
  A passive prefix keeps its input. Capsules or the cone limit can dominate intermediate weights.
  Articulated draping requires full weights. A mixed definition returns `DrapeError::Influence` from `with_drape`.
- Weights control the visible response. They do not change the simulation clock, stiffness or damping.
  Both history frames use the same static weights. Recreate state on re-entry after disabling a set.

## Palette planning

A palette is an array of transforms from bind space to the animated pose. Use `math::Affine`, row-major `[f32; 12]` or a custom `Slot: Copy` with `affine` and `of`. Supply finite transforms. Legato does not check every matrix.

Query the definition once at setup. Slot iterators borrow the definition and allocate nothing.

| Query | Result |
| --- | --- |
| `bone_count()` | Number of compact input rows |
| `input_slots()` | Bone sources in definition order, including duplicates. Cloth appends capsule slots, then articulated segment slots. Driven appends direction sources, then bend points. |
| `output_slots()` | One destination per bone, including additive outputs |
| `additive_slots()` | Spring destinations that receive deltas |
| `required_slots()` | Largest referenced index plus one, including all contacts. Returns `Some(0)` for an empty set or `None` on overflow. |

For additive motion, set `Bone::adds` to a separate destination. Legato leaves the source intact and writes a delta. Additive bones can share sources. Keep destinations unique and separate from all additive sources.

## Ownership and input

`Pose::new(&palette)` borrows the animated transforms for one step. Add options only as needed.

| Option | Applies to | Input |
| --- | --- | --- |
| `with_rows` | All | Gather the first `bone_count()` entries of `input_slots()` in order. Contacts and drivers still read the palette. |
| `with_mask` | Springs and driven | Available **source slots**, drivers included, even with compact rows. Keep storage for masked rows. |
| `with_travel` | Springs and driven | Root displacement missing from the pose. Velocity and jump detection use the combined tip displacement. |
| `with_active_colliders` | Cloth | Active **collider indices** in `with_drape` order |

Masks use `u64` words, low bit first. Omit a mask to enable all entries. Missing words disable entries. Always evaluate into a full output palette.

### Reusable evaluation storage

Spring and driven `evaluate` use inline storage for up to 32 bones. For larger sets, avoid a temporary vector on each call.

1. Allocate one `solver.create_workspace()` per concurrent reader.
2. Call `solver.evaluate_with_workspace(&state, &mut output, frame, &mut workspace)`.

Reuse the workspace across frames and instances. It grows only for larger definitions. Cloth uses its own state storage.

### Active contacts and scale

Disable stale articulated colliders until their transforms are current. Inactive colliders need no palette rows. Ordinary capsules always need theirs. Selection affects the next accepted step and preserves previous output.

Cloth follows each transformed segment length. A collapsed axis falls back to the configured down direction and rest length. Capsule radii use the longest transformed basis vector. The cross section stays circular under nonuniform scale.

## Units, time and failure

Use the same `Timestamp` for all instances in a frame. `from_micros` takes a `u64`. `from_seconds` and `from_duration` round to microseconds and return `None` on overflow. Seconds must be finite and nonnegative.

| `step` result | Meaning |
| --- | --- |
| `New` | First sample establishes the pose |
| `Advanced` | Integrated the elapsed time |
| `Gap` or `Jump` | Reset both samples after a time gap or large displacement. Springs check available tips. Cloth checks root joints. |
| `Unchanged` | Older timestamp or duplicate with no new inputs. Create fresh state to seek. |
| `Filled` | A same-time sample supplied missing bones or drivers. Read current output again. Previous history stays unchanged. |

Invalid definitions return the `ConfigError` of `soft`, `soft::driven` or `cloth`. Wrong state, missing rows, unsupported pose options or invalid travel return `FrameError` before changing history or output.

## Comparing responses

Use [the same preset](docs/SIMULATION.md#springs) and fresh state for each replay. See [diagnostics and measurements](docs/SIMULATION.md#measure-one-bone) for `isolate` and `Probe`.

## GPU and version policy

`prepare_gpu()` packs and validates one definition. `Soft` and `Cloth` return `gpu::Prepared`. `Driven` returns `gpu::driven::Prepared`, which also [recommends a shader variant](docs/GPU.md#driven-groups). All use `gpu::GpuError` on failure. The host [compiles and dispatches the kernels](docs/GPU.md).

The 0.4 contract is frozen. It covers both crates' public signatures, fields and variants, frame semantics, shader callbacks, macros, entry points and packed layouts. Every 0.4 patch preserves it. Breaking changes require a new minor version and migration notes. Rust binary compatibility is not guaranteed.

`python tools/check.py` compares source declarations with the [0.4 snapshot](docs/api-0.4.0.txt). Use [contract tests](tests/api.rs) and [replays](docs/REPLAY.md) to verify behavior.
