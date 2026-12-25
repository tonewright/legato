# GPU contract

The [shader sources](../shaders) are embedded in `legato::shaders::HEADERS` as include names and UTF-8 text. Supply them to the host compiler. Compile each solver in a separate translation unit. Both include the shared transform functions and their own table constants.

## Tables and storage

Use `Soft::try_table()` or `Cloth::try_table()` from the revision that supplies the headers. Both report a [`GpuError`](../src/lib.rs) for an unsupported dispatch.

**Layout change** — The cloth header now has 18 words. `CLOTH_DOWN` at word 15 holds three f32 values for the normalized fallback direction. Repack cached tables, clear instance history and recompile the matching headers together. [`cloth::table::holds`](../src/cloth/table.rs) checks the header offsets, fallback direction and slot bounds. Spring layout is unchanged.

Offsets in the tables are counted in 32-bit words. GPU times are wrapping microseconds. Use a distinct zero-initialized state range per instance, clear it on reassignment and order writes before subsequent reads. Allocate one group per set. Every lane in the group enters the kernel, including lanes with no bone.

| Kernel | Threads per group | Host supplies |
| --- | --- | --- |
| `soft_swing` in [soft_step.hlsli](../shaders/soft_step.hlsli) | 32 | Table and state word access, source rows, output rows and root travel |
| `cloth_swing` in [cloth_step.hlsli](../shaders/cloth_step.hlsli) | 128 | Table and state access, the current palette, translations relative to the first row and output writes |

The prototypes at the start of each header define the required callbacks. Cloth callback `row_of(slot, origin)` subtracts the supplied origin from the translation. `cloth_put` receives the final translation with the origin restored. `cloth_clock` writes the three consecutive words beginning at `KEPT_STOOD`.

Use `on_gpu()` to route work before packing. A nonempty spring set fits up to 32 bones. Cloth supports 128 bones, 64 capsules and 64 shared rows. Articulated draping requires CPU evaluation. The compatibility `Cloth::table()` can still return a base table without draping, and returns an empty vector for unsupported sizes or slots. `Soft::table()` is empty for CPU-only sizes.

Validate available palette, table and state storage before dispatch. The host chooses buffer layouts, resource transitions and fences. Supply `Timestamp::wrapping_micros()` to either shader and discard stale history after a clock discontinuity.

## Optional observations

A host can define the function-like macro `LEGATO_OBSERVE_STEP(lane, spring, lever, own, added)` before including the soft kernel. The hook runs on fresh steps of held, active springs with a nonzero lever. It sees the local transform before parent composition and skin weights. It must not synchronize the group or mutate simulation state. Leave it undefined to omit observation.

The [layout tests](../tests/shaders.rs) compare HLSL constants to the Rust layouts. Source checks alone cannot prove numerical agreement. Keep matched CPU and GPU pose cases in each rendering integration.
