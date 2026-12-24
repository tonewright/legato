# Decisions

| Decision | Owner | Rationale |
| --- | --- | --- |
| [Keep simulation independent of its host](docs/BOUNDARIES.md) | Library boundary | The same pose sequence can run in a game, an editor or a headless check. |
| [Keep definitions separate from instance history](docs/SIMULATION.md) | CPU solvers | Draws can read one completed step repeatedly, with independent history for each instance. |
| [Share affine types through one small crate](docs/DEPENDENCIES.md) | Math | A consumer can reuse the same transforms without linking the simulation into every geometry tool. |
| [Ship shader source with the CPU implementation](docs/GPU.md) | GPU kernels | Layouts and algorithms can change together while the host selects storage, registers and scheduling. |
