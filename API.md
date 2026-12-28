# Legato 0.3.0 API

[Add the dependency](docs/DEPENDENCIES.md) · [Prepare a rig](docs/BOUNDARIES.md) · [GPU setup](docs/GPU.md) · [Upgrading from 0.2](CHANGELOG.md#upgrading-from-02)

## Optional influence

Apply `with_influence(&[0.0, 0.5, 1.0])` to a three-bone `Soft` or `Cloth` before creating state.
Supply one finite `f32` from zero to one per definition entry. Invalid inputs return `None`.
Omit the call for full motion. A changed definition needs fresh history.

- Springs scale the bounded angle and length change. A zero-weight child still follows a moving parent.
- Cloth blends the predicted tip toward the animated segment before contact and length projection.
  A passive prefix keeps its input. Capsules or the cone limit can dominate intermediate weights.
  Articulated draping requires full weights. A mixed definition returns `DrapeError::Influence` from `with_drape`.
- Weights control the visible response. They do not change the simulation clock, stiffness or damping.
  Both history frames use the same static weights. Recreate state on re-entry after disabling a set.

Rebuild GPU tables and compile both kernels together. Version 0.2 tables are incompatible.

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
| Chains | `Cloth::new(cloth::Config { bones, capsules, gravity, limits })` | Use one `Hung` per segment. Only the last segment specifies a tip. Give related roots the same `Ring` ID. |

- List parents before children. `after` and drape roots index the bone list. `slot` indexes the transform palette. Both use `usize`.
- Constructors borrow the bone slice and own the validated data. Cloth takes ownership of `capsules`.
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

## Palette planning

A palette is an array of transforms from bind space to the animated pose. Use `math::Affine`, row-major `[f32; 12]` or a custom `Slot: Copy` with `affine` and `of`. Supply finite transforms. Legato does not check every matrix.

Query the definition once at setup. Slot iterators borrow the definition and allocate nothing.

| Query | Result |
| --- | --- |
| `bone_count()` | Number of compact input rows |
| `input_slots()` | Bone sources in definition order, including duplicates. Cloth appends capsule slots, then articulated segment slots. |
| `output_slots()` | One destination per bone, including additive outputs |
| `additive_slots()` | Spring destinations that receive deltas |
| `required_slots()` | Largest referenced index plus one, including all contacts. Returns `Some(0)` for an empty set or `None` on overflow. |

For additive motion, set `Bone::adds` to a separate destination. Legato leaves the source intact and writes a delta. Additive bones can share sources. Keep destinations unique and separate from all additive sources.

## Ownership and input

`Pose::new(&palette)` borrows the animated transforms for one step. Add options only as needed.

| Option | Applies to | Input |
| --- | --- | --- |
| `with_rows` | Both | Compact transforms in bone order. Gather the first `bone_count()` entries of `input_slots()`. Cloth still reads contacts from the palette. |
| `with_mask` | Springs | Available **source slots**, even with compact rows. Keep storage for masked rows. |
| `with_travel` | Springs | Root displacement missing from the pose. Velocity and jump detection use the combined tip displacement. |
| `with_active_colliders` | Cloth | Active **collider indices** in `with_drape` order |

Masks use `u64` words, low bit first. Omit a mask to enable all entries. Missing words disable entries. Always evaluate into a full output palette.

### Reusable evaluation storage

Spring `evaluate` uses inline storage for up to 32 bones. For larger sets, avoid a temporary vector on each call.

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
| `Unchanged` | Older or duplicate timestamp. Create fresh state to seek. |
| `Filled` | A repeated spring sample initialized missing rows at rest. Existing rows and previous history stay unchanged. |

Invalid definitions return the solver's `ConfigError`. Wrong state, missing rows, unsupported pose options or invalid travel return `FrameError` before changing history or output.

## Comparing responses

Use [the same preset](docs/SIMULATION.md#springs) and fresh state for each replay. See [diagnostics and measurements](docs/SIMULATION.md#measure-one-bone) for `isolate` and `Probe`.

## GPU and version policy

`prepare_gpu()` packs and validates one definition. It returns `gpu::Prepared` or `gpu::GpuError`. The host [compiles and dispatches the kernels](docs/GPU.md).

For released versions the freeze covers both crates' public signatures, fields, variants, frame semantics, shader callbacks, entry points and packed layouts. Patches preserve this contract. Breaking changes require a new minor version and migration notes. Rust binary compatibility is not guaranteed.

`python tools/check.py` compares source declarations with the [snapshot](docs/api-0.3.0.txt). Use [contract tests](tests/api.rs) and [replays](docs/REPLAY.md) to verify behavior.
