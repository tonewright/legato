# Decisions

| Decision | Owner | Rationale |
| --- | --- | --- |
| [Keep simulation independent of its host](docs/BOUNDARIES.md) | Library boundary | The same pose sequence can run in a game, an editor or a headless check. |
| [Keep definitions separate from instance history](docs/SIMULATION.md) | CPU solvers | Draws can read one completed step repeatedly, with independent history for each instance. |
| [Share affine types through one small crate](docs/DEPENDENCIES.md) | Math | A consumer can reuse the same transforms without linking the simulation into every geometry tool. |
| [Ship shader source with the CPU implementation](docs/GPU.md) | GPU kernels | Layouts and algorithms can change together while the host selects storage, registers and scheduling. |
| [Give both solvers a common time source](docs/SIMULATION.md) | CPU timeline | Subtract monotonic u64 ticks before converting to seconds. Use wrapping time only at the GPU boundary. |
| [Keep workgroup size out of CPU construction](docs/BOUNDARIES.md) | Capacity | Large connected sets can run on the CPU. Check GPU capacity only when preparing a dispatch. |
| [Use variable-length articulated colliders](docs/SIMULATION.md) | CPU draping | Four-wide arithmetic limits the work per batch. A joint can connect segments in different batches. |
| [Store the fallback direction in the cloth definition](docs/GPU.md) | Coordinates | An explicit normalized direction survives zero gravity and travels with the definition to both CPU and GPU. |
| [Check inputs before fitting and packing](docs/BOUNDARIES.md) | Data boundaries | Prevent out-of-bounds indexing and preserve slot identity across the native-to-u32 conversion. |
| [Budget the GPU step and previous read together](docs/DRIVEN.md#release-checks) | Performance | A small baseline can exaggerate percentage changes. Track overhead per path and check frame cost in microseconds. |
| [Opt in by definition](docs/DRIVEN.md) | Driven motion | Share the spring integrator while keeping driver state and GPU cache storage out of ordinary groups. |
| [Measure bends from three points](docs/DRIVEN.md#drive-a-hinge) | Driven motion | Animated positions include joint translation. A dot product and a precomputed cosine avoid per-frame trigonometry and extra palette slots. |
| [Choose driven kernels at preparation](docs/GPU.md#driven-groups) | Driven GPU | Select from immutable parents and maps. Reuse the same table, state and previous read so a mixed batch can use the general kernel. |
| [Share corrections by driver and mapping](src/soft/driven/definition.rs) | Driven motion | Validate in input order. Share identical coefficient arrays even when limits differ. Each driver retains its own history. |
| [Use one frame transition](src/soft.rs) | Spring history | Resolve stale updates, elapsed time, resets and late fills once. Drivers and springs consume the same transition. |
| [Keep accepted inputs for late fills](shaders/driven_step.hlsli) | Driven GPU | A read shows only what an update accepted. Reserve one input per bone. Write it only while the group is incomplete. A late driver or parent can refresh a masked descendant without another dispatch. |
| [Reuse spring motion](docs/DRIVEN.md#cpu-and-gpu-storage) | Driven CPU | Fully targeted independent springs cache their output. Trees retain local motion so a changed parent can be reapplied without solving every spring again. |
| [Keep additive displacement relative](shaders/driven_compose.hlsli) | Driven GPU | Compose pivot differences and local shifts before adding the output origin. Preserve small corrections at large coordinates. |
| [Compose independent rows directly](docs/GPU.md#driven-groups) | Driven motion | Without parents, bind-space scale can act on the animated row directly. Without springs, the group can also skip integration while retaining reset and dropout history. |
| [Specialize bend-only batches](docs/GPU.md#driven-groups) | Driven GPU | Bends use only pose X. The scalar shader shares the existing layout with the general fallback and omits lag and gate work. |
| [Separate GPU sampling lanes](docs/GPU.md#driven-groups) | Driven GPU | Sample drivers during bone work in one dispatch. Store each field across lanes for adjacent reads and writes. |
| [Use one lifecycle for both solvers](API.md) | Public API | Keep configuration and state types specific to the solver. Share frame inputs, clock, step outcomes and evaluation rules. |
| [Bind state to immutable definitions](tests/api.rs) | History | A private identity shared by definition clones detects accidental reuse across rigs with the same dimensions. |
| [Keep response and timing separate](src/presets.rs) | Tuning | Callers can compare the two impulse responses with identical timing and limits. Rig mapping and acceptance remain with the host. |
| [Keep influence in the definition](API.md#optional-influence) | CPU and GPU display | Scale the bounded spring rotation and apply cloth constraints after blending. This preserves simulation history across repeated reads. |
| [Freeze a contract for each minor version](docs/api-0.4.0.txt) | Public API | Expose read-only slot planning and reusable evaluation storage while keeping numerical state private. Track source declarations, shader macros and hook types alongside tests. |
| [Name a driver by its kind](API.md#pose-driven-groups) | Driven motion | Directions and bends have separate indices, so adding one never renumbers the other. The packed table joins them internally. |
| [Keep packed layouts under `gpu`](src/gpu/driven.rs) | GPU layouts | Every solver has its layout, validator and kernel choice in one module. Packing stays beside the solver that owns the data. |
| [Preserve motion across partial samples](docs/GPU.md) | Both backends | A late spring row initializes once. Missing rows keep the previous displacement for one frame. |
| [Use animated lengths and explicit contact selection](docs/SIMULATION.md) | Cloth | Scaled joints stay connected. Hosts can exclude stale articulated transforms independently of the rig or coordinate convention. |
