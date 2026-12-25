# Decisions

| Decision | Owner | Rationale |
| --- | --- | --- |
| [Keep simulation independent of its host](docs/BOUNDARIES.md) | Library boundary | The same pose sequence can run in a game, an editor or a headless check. |
| [Keep definitions separate from instance history](docs/SIMULATION.md) | CPU solvers | Draws can read one completed step repeatedly, with independent history for each instance. |
| [Share affine types through one small crate](docs/DEPENDENCIES.md) | Math | A consumer can reuse the same transforms without linking the simulation into every geometry tool. |
| [Ship shader source with the CPU implementation](docs/GPU.md) | GPU kernels | Layouts and algorithms can change together while the host selects storage, registers and scheduling. |
| [Give both solvers a common time source](docs/SIMULATION.md) | CPU timeline | Subtract monotonic u64 ticks before converting to seconds. Legacy clocks retain their original units. |
| [Keep workgroup size out of CPU construction](docs/BOUNDARIES.md) | Capacity | Large connected sets can run on the CPU. The original constructors keep their size checks for callers that assume one workgroup. |
| [Use variable-length articulated colliders](docs/SIMULATION.md) | CPU draping | Four-wide arithmetic limits the work per batch. A joint can connect segments in different batches. |
| [Store the fallback direction in the cloth definition](docs/GPU.md) | Coordinates | An explicit normalized direction survives zero gravity and travels with the definition to both CPU and GPU. |
| [Check inputs before fitting and packing](docs/BOUNDARIES.md) | Data boundaries | Prevent out-of-bounds indexing and preserve slot identity across the native-to-u32 conversion. |
