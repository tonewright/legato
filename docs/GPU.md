# GPU contract

The [shader sources](../shaders) are embedded in `legato::shaders::HEADERS` as include names and UTF-8 text. Supply them to the host compiler. Compile each solver in a separate translation unit. Both include the shared transform functions and their own table constants.

## Tables and storage

Use `Soft::table` or `Cloth::table` from the revision that supplies the headers. Offsets in the tables are counted in 32-bit words. GPU times are wrapping microseconds. Use a distinct zero-initialized state range per instance, clear it on reassignment and order writes before subsequent reads. Allocate one group per set. Every lane in the group enters the kernel, including lanes with no bone.

| Kernel | Threads per group | Host supplies |
| --- | --- | --- |
| `soft_swing` in [soft_step.hlsli](../shaders/soft_step.hlsli) | 32 | Table and state word access, source rows, output rows and root travel |
| `cloth_swing` in [cloth_step.hlsli](../shaders/cloth_step.hlsli) | 128 | Table and state access, the current palette, translations relative to the first row and output writes |

The prototypes at the start of each header define the required callbacks. Cloth callback `row_of(slot, origin)` subtracts the supplied origin from the translation. `cloth_put` receives the final translation with the origin restored. `cloth_clock` writes the three consecutive words beginning at `KEPT_STOOD`.

Use `Cloth::on_gpu` to route work. Leg draping, excessive capsule counts or excessive ring rows need the CPU. A nonempty table alone does not establish support. Validate slot counts and available table and state storage before dispatch. The host chooses buffer layouts, resource transitions and fences.

## Optional observations

A host can define the function-like macro `LEGATO_OBSERVE_STEP(lane, spring, lever, own, added)` before including the soft kernel. The hook runs on fresh steps of held, active springs with a nonzero lever. It sees the local transform before parent composition and skin weights. It must not synchronize the group or mutate simulation state. Leave it undefined to omit observation.

The [layout tests](../tests/shaders.rs) compare HLSL constants to the Rust layouts. Source checks alone cannot prove numerical agreement. Keep matched CPU and GPU pose cases in each rendering integration.
