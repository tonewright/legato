# GPU contract

The [shader sources](../shaders) are embedded in `legato::gpu::HEADERS` as include names and UTF-8 text. Supply them to the host compiler. Compile each solver in a separate translation unit. Both include the shared transform functions and their own table constants.

## Tables and storage

Use `Soft::prepare_gpu()` or `Cloth::prepare_gpu()` from the revision that supplies the headers. Both report a [`GpuError`](../src/gpu.rs) for an unsupported dispatch.

**Layout change** — The cloth header now has 18 words. `CLOTH_DOWN` at word 15 holds three f32 values for the normalized fallback direction. Repack cached tables, clear instance history and recompile the matching headers together. The [packed validators](../src/gpu/validation.rs) check both layouts. Use `gpu::soft::holds` for springs and `gpu::cloth::holds` for chains. Pass a slice starting at the table header and the available palette count. Trailing words are allowed. Spring layout is unchanged.

Offsets in the tables are counted in 32-bit words. GPU times are wrapping microseconds. Use a distinct zero-initialized state range per instance, clear it on reassignment and order writes before subsequent reads. Allocate one group per set. Every lane in the group enters the kernel, including lanes with no bone.

| Kernel | Threads per group | Host supplies |
| --- | --- | --- |
| `soft_swing` in [soft_step.hlsli](../shaders/soft_step.hlsli) | 32 | Table and state word access, source rows, output rows and root travel |
| `cloth_swing` in [cloth_step.hlsli](../shaders/cloth_step.hlsli) | 128 | Table and state access, the current palette, translations relative to the first row and output writes |

The prototypes at the start of each header define the required callbacks. Cloth callback `row_of(slot, origin)` subtracts the supplied origin from the translation. `cloth_put` receives the final translation with the origin restored. `cloth_clock` writes the three consecutive words beginning at `KEPT_STOOD`. Store the `KEPT_OWED` word unchanged. It carries a signed remainder in thirds of a microsecond. The value `0xffffffff` represents a one-unit deficit after timestamp rounding. Clear history when reassigning an instance.

Read `Prepared::kernel()` and `threads()` to select the entry point and group size. Upload `words()` once per definition and allocate `state_words()` zeroed words per instance. The layouts are in `gpu::soft` and `gpu::cloth`.

Spring sets require 1–32 bones and a gap that fits in u32 microseconds. Cloth supports 1–128 bones, 64 capsules and 64 shared rows. Slots must be below `u32::MAX`. Articulated draping requires CPU evaluation. On preparation failure, keep the full definition on the CPU or partition independent groups. Packing rejects nonfinite f32 values and nonzero parameters that round to zero. Hosts must check their own per-frame palette conversions.

Validate available palette, table and state storage before dispatch. The host chooses buffer layouts, resource transitions and fences. Supply `Timestamp::wrapping_micros()` to either shader and discard stale history after a clock discontinuity.

## Frame parity

For a spring that disappears, the shader keeps the prior displacement for the previous-frame pass. Supply the availability and animated rows of the requested frame via `soft_row`. Resubmitting the same instant can fill missing rows at rest. Existing rows must not integrate twice. The host tracks full timestamps and filters older samples before converting to the wrapping clock.

Cloth uses the animated segment length for display, interpolating the previous and current lengths at each substep. Capsule radii use the largest basis length from the current transform. The CPU-only articulated mask has no effect on a compute dispatch.

Include dropout, same-instant return, scaled chains, moving capsules and the previous-frame pass in adapter comparisons. Recompile both kernels with the frozen headers even if a cached table has the right size.

## Optional observations

A host can define the function-like macro `LEGATO_OBSERVE_STEP(lane, spring, lever, own, added)` before including the soft kernel. The hook runs on fresh steps of held, active springs with a nonzero lever. It sees the local transform before parent composition and skin weights. It must not synchronize the group or mutate simulation state. Leave it undefined to omit observation.

Run the [standalone D3D11 comparison](REPLAY.md#shader-replay) to exercise both kernels against the CPU. The [layout tests](../tests/shaders.rs) compare HLSL constants to the Rust layouts. Source checks alone cannot prove numerical agreement. Keep matched CPU and GPU pose cases in each rendering integration.
