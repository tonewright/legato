# Legato 0.2.0 API

**Frozen for integration · 0.2.0 unreleased.** This document defines the Rust and compute contracts for new consumers. The [declaration snapshot](docs/api-0.2.0.txt) records both crates, packed layouts and shader callbacks. [Standalone verification](docs/REPLAY.md#standalone-verification) covers Windows CPU builds, software shader execution and an RTX 4090 replay. Consumer integration remains open. The 0.1 API is retired.

## One simulation frame

Build an immutable definition from a configuration. The constructor borrows the bones and takes ownership of any cloth capsules. Keep it across frames. Create one state per instance. Both solvers use the following order.

```rust
use legato::{Frame, Limits, Pose, Timestamp};
use legato::math::Affine;
use legato::soft::{Bone, Config, Soft, SpringResponse};
use legato::presets::Preset;

let bones = [Bone {
    slot: 0, after: None, joint: [0.0; 3], tip: [0.0, -0.08, 0.0],
    spring: Some(Preset::Soft.spring(SpringResponse::Directional)), adds: None,
}];
let simulation = Soft::new(Config { bones: &bones, limits: Limits { gap: 0.1, jump: 1.0 } }).unwrap();
let mut state = simulation.create_state();
let animated = [Affine::IDENTITY];
let time = Timestamp::from_micros(16_667);
let status = simulation.step(&mut state, Pose::new(&animated), time).unwrap();
assert_eq!(status, legato::Step::New);
let mut output = animated;
simulation.evaluate(&state, &mut output, Frame::Current).unwrap();
```

[Spring example](examples/stop.rs) · [Cloth example](examples/chain.rs) · [Public contract tests](tests/api.rs)

| Operation | Contract |
| --- | --- |
| `Soft::new(soft::Config)`, `Cloth::new(cloth::Config)` | Validate and own the definition. CPU capacity is independent of GPU limits. |
| `Cloth::with_drape(colliders, roots)` | Consume a definition and prepare a new one with articulated contact. Supply root indices in the bone list. Failure returns `collision::DrapeError`. |
| `create_state()` | Allocate independent history. A definition clone shares its identity. Rebuilding even an identical definition requires new state. |
| `step(&mut state, pose, time)` | Advance at most once per instant. Returns `Result<Step, FrameError>`. |
| `evaluate(&state, &mut rows, frame)` | Apply motion to a fresh copy of the matching animated pose. Read as many times as needed without advancing. |
| `prepare_gpu()` | Check GPU constraints and return `Result<gpu::Prepared, gpu::GpuError>`. No device access or dispatch occurs. |

## Building a definition

- **Springs** use `soft::Config { bones: &[Bone], limits: Limits }`. Each bone specifies a palette slot, bind-space joint and tip, optional parent index, optional spring and optional additive destination. A bone without a spring can still follow its parent. Inputs may be shared by additive bones. Every output must be unique and separate from any additive source.
- **Chains** use `cloth::Config { bones: &[Hung], capsules: Vec<Capsule>, gravity: Gravity, limits: Limits }`. Each unbranched chain ends in an explicit tip. Group roots with `Ring` to couple neighboring chains. Construct gravity with `Gravity::earth(up, metres_per_unit)`, `Gravity::with_down(acceleration, down)` or a vector converted with `.into()`. See the [chain example](examples/chain.rs).
- **Indices** use `usize`. A slot addresses a palette. A parent or drape root addresses a bone in the definition. Parents precede children. Rest segments must be longer than 0.000001 scene units.
- **Optional contact** uses `collision::Capsule` for simple push-out or `collision::Collider` for articulated CPU draping. Prepare the latter before creating state. Inspect `Cloth::has_drape()` and toggle the prepared pass per instance with `cloth::State::set_drapes(bool)`. Keep a clone of the original definition to recover it after failed preparation.
- **Optional fitting** uses `fit::fit(joints, slots, seen, gravity) -> Option<Fitted>` for chain parameters. One `fit::Seen` describes a vertex in bind space. `fit::cone(rows, length, width)` returns a per-segment angle in radians.

[Simulation details and input constraints](docs/SIMULATION.md) · [Porting a rig](docs/BOUNDARIES.md)

## Palette planning

Inspect the immutable definition once when binding it to a rig. All returned slot iterators borrow the definition and yield `usize` indices without allocating.

| Query | Springs | Cloth |
| --- | --- | --- |
| `bone_count() -> usize` | Number of compact input rows | Number of compact input rows |
| `input_slots()` | Source slot per bone, including duplicates | Bone slots, then capsule slots, then articulated segment slots, including duplicates |
| `output_slots()` | One destination per bone, including deltas | One destination per bone |
| `required_slots() -> Option<usize>` | Full palette length including additive destinations | Full palette length including every configured contact |
| `additive_slots()` | Only destinations that receive deltas | Not applicable |

The first `bone_count()` input slots and all output slots follow bone definition order. Gather those input slots for `with_rows`. Full palette length is one past the largest input or output slot. An empty set needs `Some(0)`. `None` indicates index overflow. Allow for sparse indices when allocating host memory.

## Ownership and input

- Definitions own their data, implement `Send + Sync` and may be shared across threads. Step with exclusive access to one state. Read with shared access and independent output buffers. State clones fork history.
- Implement `Slot: Copy` with `affine(&self) -> Affine` and `of(Affine) -> Self` for custom transforms. The built-in formats are `math::Affine` and row-major `[f32; 12]`. Each maps a bind-space point into the current pose. The host resolves skeleton names, parent transforms, skinning, asset formats and draw scheduling.
- `Pose::new` borrows a palette. `with_rows` overrides bone transforms in definition order. Cloth still reads collider slots from the palette. For springs, `with_mask` supplies a bitset indexed by source slot and `with_travel` supplies root displacement omitted by the pose. Cloth rejects a mask or nonzero travel. A mask uses u64 words with the low bit first. Missing words mean absent slots. Provide storage for every referenced row.
- `Frame::Current` and `Frame::Previous` select simulation history. Start each evaluation with the matching animated transforms. Spring visibility comes from the step. Masked springs reset their current motion and retain the last visible displacement for the immediately preceding frame. Additive outputs are deltas and require separate destinations.
- Construction, state creation, drape preparation and GPU packing may allocate. Normal stepping uses instance storage. The convenience spring evaluation uses inline storage through 32 bones and a temporary vector for larger sets. CPU draping precomputes a dense field over selected bones.

### Reusable evaluation storage

For repeated spring reads, allocate one `soft::Workspace` per simultaneous reader with `simulation.create_workspace()`. Pass it last to `simulation.evaluate_with_workspace(&state, &mut output, frame, &mut workspace)`. This has the same output and errors as `evaluate`. Storage may grow for a larger definition. Once sized, it can serve either frame and other instances without allocating. Cloth evaluation uses the history already stored in the instance.

### Active contacts and scale

`Pose::with_active_colliders(&[u64])` selects whole articulated colliders in the order supplied to `with_drape`. Bit zero selects the first collider. Omit the mask for all, pass an empty mask for none. Missing words mean inactive. Disable a stale collider for each frame until its transforms are fresh. This mask is for cloth only. Inactive colliders and a disabled drape pass require no articulated palette rows. Ordinary capsules still require their rows. The selection affects the next accepted step and leaves previous-frame output intact.

Use invertible bind-to-current transforms. Cloth follows animated segment lengths, including uniform scale. With nonuniform scale, each segment uses the length of its own transformed bind axis. Capsule radii use the longest transformed basis vector, so a scaled capsule keeps a circular section. This approximation does not model an elliptical surface or general shear. A collapsed direction uses the configured down axis and rest length as a fallback.

## Units, time and failure

Use finite values in one coordinate system. Distances use scene units. Acceleration uses scene units per second squared. Angles use radians. Periods, settling times and `Limits.gap` use seconds. Cloth stiffness uses hertz. `Limits.jump` is a distance.

Set a positive finite jump distance and a finite gap of at least one microsecond. Both solvers round the gap to a representable microsecond count. Cloth first caps it at `cloth::LONGEST_GAP` (0.25 s). Spring jumps compare available animated tips. Cloth jumps compare root joints.

`Timestamp` holds monotonic u64 microseconds. Use `from_micros`, `from_seconds` or `from_duration`. Older timestamps return `Step::Unchanged`. Repeating a timestamp also returns `Unchanged` unless a spring sample provides newly available rows. In that case `Step::Filled` initializes just those rows at rest, preserving all previously accepted rows and the prior frame. No integration or second travel impulse occurs. Supply the complete frame pose for evaluation. Recreate state to seek. `New`, `Gap` and `Jump` establish a baseline. `Advanced` integrates a frame. Only GPU adapters use the low 32 bits.

Invalid definitions return solver-specific `ConfigError` values. A state from another definition, insufficient rows or unsupported pose options return `FrameError` before updating history or writing output. Do not retry an invalid GPU configuration with a partially packed table. Route it to the CPU or partition independent groups.

## Module boundaries

| Public path | Responsibility |
| --- | --- |
| `soft` | `Soft`, `Config`, `Bone`, `Spring`, `SpringResponse`, `State`, `Workspace` and configuration errors |
| `cloth` | `Cloth`, `Config`, `Hung`, `Swing`, `Ring`, `Gravity`, `State` and configuration errors |
| `collision` | Capsules, articulated colliders and drape errors |
| `fit` | Infer chain tips, timing, cones and capsule geometry from caller data |
| `math` | `Affine`, `Mat3`, `Quat`, `Vec3`, `IDENTITY3` and the vector helpers `add`, `dot`, `norm`, `scale`, `sub`, `unit` |
| `presets` | Named spring timing and angular limits. Choose the response separately. |
| `diagnostics` | Opt-in measurements and isolation. The host chooses the target point and bone index. |
| `gpu` | Checked preparation, kernel metadata, embedded HLSL, word layouts and table validation |

Keep game-specific controls, region mapping and visual acceptance in the consumer. Integration functions, scratch buffers and per-step numerical methods remain implementation details.

### Accepted configuration ranges

Spring period and settling time must be positive and finite. The limit lies in (0, π/2] and stretch in [0, 1). Chain stiffness and damping are finite and nonnegative. Cone angles range from zero to π. Extreme parameters that overflow the solver coefficients are invalid. Capsule radii must be finite and positive. Capsule slots cannot double as chain outputs.

For frame inputs the caller is responsible for finite transforms. A frame error covers storage, state identity, unsupported pose options or invalid travel. The solver does not scan every matrix for bad numbers.

## Comparing responses

Choose `Preset::Firm`, `Soft`, `Elastic` or `Heavy` and call `spring(SpringResponse::Classic)` or `spring(SpringResponse::Directional)`. The [preset table](README.md#tuning-a-spring) gives the values. Rebuild the definition and start with fresh state for each replay. To bypass simulation, use the animated pose and clear any additive destinations.

For a rig check, call `diagnostics::isolate(&mut bones, index)` on a copy before construction. It enables `exaggerated()` on that bone and removes the other springs. Parent motion still reaches children. An invalid index returns `false` without changes.

Use one `diagnostics::Probe::new(threshold)` per measured point and replay. Feed `observe(time, animated_point, evaluated_point)` matching positions in the same space. It returns `false` on a nonfinite distance or a repeated or older time. `samples()` counts accepted observations. `peak()` returns the earliest maximum as `Option<(Timestamp, f64)>`. `last_above()` returns the last timestamp strictly above the threshold, if any. Subtract the stop time to measure the tail of a rebound. See [the stop example](examples/stop.rs).

## GPU and version policy

A successful call returns `gpu::Prepared`. Upload `words()`, allocate `state_words()` zeroed words per instance and use `kernel()` and `threads()` to select the compute pass. `gpu::HEADERS` embeds the sources. Validate cached words with `gpu::soft::holds(words, slots)` or `gpu::cloth::holds(words, slots)`. Both accept `&[u32]` and a u32 palette count, check one table starting at word zero and allow trailing storage. Preparation runs these checks after conversion to f32. A collapsed rest segment or stretch rounded to one returns `GpuError::Number`. An empty set, excessive counts, unrepresentable slots, gap or numeric parameters, and articulated draping return `gpu::GpuError`.

Pin both crates and the embedded headers to a single revision. Use the [GPU contract](docs/GPU.md) for storage, limits and synchronization. Repack cached data when changing revisions. The 0.2.0 cloth header contains 18 words. Kernel state is local to a definition and instance.

The 0.2.0 freeze covers exported Rust signatures, fields, variants, frame semantics, shader entry points, callbacks and packed layouts. Keep these unchanged during integration. Breaking changes require a new minor version and migration notes. Patches preserve the public contract. Run `python tools/check.py` to compare declarations to the snapshot. Its source checks complement the [contract tests](tests/api.rs) and GPU replays. They cannot verify numerical behavior or infer all changes to Rust types. The [changelog](CHANGELOG.md) records changes. No stable Rust binary ABI is promised.

## Migrating from 0.1

The preview removes the old entry points without compatibility wrappers.

| Previous use | 0.2 replacement |
| --- | --- |
| Positional constructors or `new_cpu` | `new(Config { ... })` for any CPU set, then optional `prepare_gpu()` |
| `state()`, solver-specific advance calls and clocks | `create_state()`, `step(&mut state, pose, time)`, `Timestamp` and `Step` |
| Slot and bone bookkeeping | `bone_count`, `input_slots`, `output_slots`, `required_slots` and spring `additive_slots` |
| `Held`, compact input methods, loose travel vector | `Pose::new` with `with_mask`, `with_rows` or `with_travel` |
| `pose`, `read`, public scratch and a previous-frame flag | `evaluate(&state, &mut output, frame)` or `evaluate_with_workspace` for repeated spring reads |
| `Spring.directional` | `Spring.response` with an explicit `SpringResponse` |
| `Leg` and mutable drape adapters | `collision::Collider` and consuming `Cloth::with_drape` |
| `linear`, `slot::Slot`, `cloth::fit` | `math`, `Slot`, `fit` |
| `on_gpu`, `table`, `try_table`, `shaders` | `prepare_gpu()` and `gpu` |
