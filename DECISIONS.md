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
| [Use one lifecycle for both solvers](API.md) | Public API | Keep configuration and state types specific to the solver. Share frame inputs, clock, step outcomes and evaluation rules. |
| [Bind state to immutable definitions](tests/api.rs) | History | A private identity shared by definition clones detects accidental reuse across rigs with the same dimensions. |
| [Keep response and timing separate](src/presets.rs) | Tuning | Callers can compare the two impulse responses with identical timing and limits. Rig mapping and acceptance remain with the host. |
| [Keep influence in the definition](API.md#optional-influence) | CPU and GPU display | Scale the bounded spring rotation and apply cloth constraints after blending. This preserves simulation history across repeated reads. |
| [Freeze the 0.2.0 contract](docs/api-0.2.0.txt) | Public API | Expose read-only slot planning and reusable evaluation storage while keeping numerical state private. Track source declarations alongside tests. |
| [Preserve motion across partial samples](docs/GPU.md) | Both backends | A late spring row initializes once. Missing rows keep the previous displacement for one frame. |
| [Use animated lengths and explicit contact selection](docs/SIMULATION.md) | Cloth | Scaled joints stay connected. Hosts can exclude stale articulated transforms independently of the rig or coordinate convention. |
