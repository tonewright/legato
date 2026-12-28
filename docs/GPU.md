# Run Legato on the GPU

The host compiles HLSL, binds buffers, schedules compute work and synchronizes reads. Start with the [CPU example](../API.md#one-simulation-frame) as your reference.

## Limits

| Kernel | Bones per group | Threads | Other limits |
| --- | ---: | ---: | --- |
| [`soft_swing`](../shaders/soft_step.hlsli) | 1–32 | 32 | Gap must fit in `u32` microseconds |
| [`driven_swing`](../shaders/driven_step.hlsli) | 1–32 | 64 | A driver can serve multiple bones |
| [`cloth_swing`](../shaders/cloth_step.hlsli) | 1–128 | 128 | 64 capsules, 64 shared rows, no articulated draping |

Slots must be below `u32::MAX`. If `prepare_gpu()` returns [`GpuError`](../src/gpu.rs), the host can use the CPU.

For springs, count every `soft::Bone` in the definition, including children that inherit motion
without a spring of their own. Keep parents and descendants together. Two independent sets of 24
entries fit in separate groups. A single connected set of 48 requires the CPU.

For larger rigs the host can partition independent chains before packing. For example, 96 independent
four-bone strands fit in three groups of 32 strands each. Build one `Cloth` definition per group,
remap parent indices within that group and keep one state per instance of each group.
Keep a chain and all roots linked by a ring in the same group. Groups can read the same animated
colliders. Give each group distinct output slots and keep those slots out of other groups' inputs.

## Driven groups

Use `Driven::prepare_gpu()` and [`gpu::driven::Prepared`](../src/gpu/driven.rs) for [driven motion](DRIVEN.md). Include `driven_step.hlsli` in a separate compilation unit. Implement the existing `soft_*` storage callbacks. The versioned table starts at word zero. Validate the exact table slice with `gpu::driven::holds(words, slots)`. Never dispatch a driven table through `soft_swing`.

Choose an update shader once using `prepared.kernel()`. `Kernel::define()` returns the macro to define before including `driven_step.hlsli`. The unmodified shader handles all groups.

| `gpu::driven::Kernel` | Compile define | Eligible definitions |
| --- | --- | --- |
| `General` | None | Any driven group, including parent chains |
| `Independent` | `LEGATO_DRIVEN_INDEPENDENT` | All bones have `after: None` |
| `Springless` | `LEGATO_DRIVEN_SPRINGLESS` | All bones have `after: None` and `spring: None` |
| `Matched` | `LEGATO_DRIVEN_MATCHED` | Independent bones and every bound target has both maps with identical pose matrices, lag matrices and limits |

Independent updates compose corrections directly in bind space. Each lane owns its history. Keep each animated row stable through the dispatch. The general kernel composes relative displacements through parents. This preserves small additive offsets even at large origins. A step observation hook receives the full local transform.

`Springless` takes priority over `Matched`. It keeps tip, status and time for jump detection and late samples. `Matched` evaluates each map once and applies the scale basis separately. Unbound bones are allowed. Animation, masks and current influence never determine eligibility.

When every group in the batch returns `prepared.bend_only() == true`, optionally define `gpu::driven::BENDS_DEFINE` (`LEGATO_DRIVEN_BENDS`) alongside the chosen variant. This shares one scalar per driver and reads only the first coefficient column. Omit the define if any driver measures directions. Both paths use the same table, state and previous read.

Keep one dispatch for a mixed batch by using the most general shader it needs. A batch with any parent chain requires `General`. Use `Independent` for any mix of parentless groups. Cached words alone carry no specialization tag. Use `General` if you lack the original preparation result. All variants use the same dedicated previous read.

Call `driven_swing(lane, now, steps, earlier, fresh, travel)` once per lane. Use `[numthreads(DRIVEN_THREADS, 1, 1)]` and pass `SV_GroupIndex`. All 64 lanes use the same flags and time. Lanes 0–31 solve bones while lanes 32–63 sample drivers. A dedicated previous-read shader can use 32 lanes. Set `steps` for a current update, including late arrivals. Set `earlier` alone for a previous read. Clear both flags for a current read. It shows the last update, so a row that arrived since needs another update first. Supply the matching unmodified palette and availability. Keep row sources stable through the dispatch.

Bound targets can reuse any earlier compatible translation or scale channel in the group. Scale sharing requires the same basis too. Reuse requires compatible axis counts and lag support.

The header holds the `LGD4` tag, the driver count, the starts of the driver and target records and the index of the first bend. Each following bend driver reuses the 13-word record for three slots, three bind points and the cosine cutoff.

An incomplete step retains the original transform of each available bone. A same-time fill recomposes saved outputs, including masked descendants. Only available rows are emitted. Complete steps skip the extra input writes. No fill advances an accepted spring twice.

The layout groups each field across lanes. An instance uses 51 words per bone and 16 per driver. A 32-bone group with 32 drivers uses 8,576 bytes of state. Clear all history when assigning a new instance or changing a definition. Disabled driver terms and springless motion fields rely on that initial zero. A previous read uses the saved result and accepts a common origin shift. Changes to the animated pose require a new step. No additional dispatch or CPU simulation is required.

## Tables and storage

1. **Compile** each solver separately. `gpu::HEADERS` provides the include names and source text. Spring and driven callbacks are declared in [soft_common.hlsli](../shaders/soft_common.hlsli). Cloth declares its own callbacks.
2. **Pack** the definition with `Soft::prepare_gpu()`, `Driven::prepare_gpu()` or `Cloth::prepare_gpu()`. Upload `Prepared::words()` once. All offsets and sizes count 32-bit words.
3. **Allocate** `state_words()` zeroed words per instance. Clear history when reassigning storage.
4. **Dispatch** one group per set. Use `threads()` for the width. Select `driven_swing` for driven tables and `kernel()` for ordinary spring and cloth tables. Every lane must enter the kernel, including idle lanes. Order writes before later reads.

Keep both crates, shaders and packed data on the same revision. Recompile the kernels, repack tables and clear history when updating. The 18-word cloth header stores the three-component fallback direction at `CLOTH_DOWN` (word 15).

### Validation

Packing checks the converted `f32` values. A collapsed rest segment, a stretch rounded to one, a nonfinite value or a nonzero parameter rounded to zero can cause `GpuError::Number`.

For cached tables, call `gpu::soft::holds(words, slots)` or `gpu::cloth::holds(words, slots)`. Start the slice at the header and pass the available palette count as `u32`. These two checks allow trailing words. `gpu::driven::holds` requires the exact slice. Check per-frame transforms and buffer capacities separately.

## Frame parity

Track full timestamps on the host. Filter older samples before passing `Timestamp::wrapping_micros()` to the shader. Reset history after a rewind or a full 32-bit clock cycle without a step.

| Callback | Required behavior |
| --- | --- |
| `soft_row` | Supply the requested frame's transform and availability. Preserve prior displacement for one frame after dropout. Late rows can initialize at the same timestamp. A narrower duplicate mask preserves cached rows. |
| `row_of(slot, origin)` | Subtract the origin from the translation. |
| `cloth_put` | Write the final transform. The kernel has already restored the origin. |
| `cloth_clock` | Store three consecutive words starting at `KEPT_STOOD`. Preserve `KEPT_OWED` bit for bit. |

The cloth clock counts thirds of a microsecond. A tick spans 25,000 units. When rounding leaves the clock one unit short, it completes the tick and carries a signed deficit of one (`0xffffffff`).

Compare current and previous poses against the CPU. Include late rows, scaled segments and moving capsules. See the [D3D11 test bindings](../tools/lab/gpu) and [replay instructions](REPLAY.md#shader-replay).

## Optional observations

Define `LEGATO_OBSERVE_JUMP(now)` to record a jump for later submissions at the same timestamp.
Lane zero calls it once per dispatch that detects a jump. Write only to separate host metadata.
Keep the reset active for late rows and clear it on the next timestamp.

Define `LEGATO_OBSERVE_STEP(lane, spring, lever, own, added)` before including the spring kernel. It reports local motion before parent transforms and skinning. It runs only on new steps for active springs with a nonzero lever. The hook must neither synchronize the group nor modify simulation state.

## Display influence

Each bone ends with an extra float word, at index 13 for springs and 19 for cloth. A cloth weight of -1 marks an entirely passive prefix. A zero weight below an active parent keeps its attachment.

A host that transforms the input palette may define `LEGATO_COPY_INPUT(lane, slot)` before including the spring kernel to copy the original untransformed row to a passive output. Otherwise the kernel writes the input through `soft_put`. Additive output always receives a zero delta for a passive path.
