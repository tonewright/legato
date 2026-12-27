# Run Legato on the GPU

The host compiles HLSL, binds buffers, schedules compute work and synchronizes reads. Start with the [CPU example](../API.md#one-simulation-frame) as your reference.

## Limits

| Kernel | Bones per group | Threads | Other limits |
| --- | ---: | ---: | --- |
| [`soft_swing`](../shaders/soft_step.hlsli) | 1–32 | 32 | Gap must fit in `u32` microseconds |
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

## Tables and storage

1. **Compile** each solver separately. `gpu::HEADERS` provides the include names and source text. Implement the callbacks declared at the top of each kernel.
2. **Pack** the definition with `Soft::prepare_gpu()` or `Cloth::prepare_gpu()`. Upload `Prepared::words()` once. All offsets and sizes count 32-bit words.
3. **Allocate** `state_words()` zeroed words per instance. Clear history when reassigning storage.
4. **Dispatch** one group per set. Use `kernel()` and `threads()` to select the pass. Every lane must enter the kernel, including idle lanes. Order writes before later reads.

Keep both crates, shaders and packed data on the same revision. Recompile both kernels, repack tables and clear history when updating. The 18-word cloth header stores the three-component fallback direction at `CLOTH_DOWN` (word 15).

### Validation

Packing checks the converted `f32` values. A collapsed rest segment, a stretch rounded to one, a nonfinite value or a nonzero parameter rounded to zero can cause `GpuError::Number`.

For cached tables, call `gpu::soft::holds(words, slots)` or `gpu::cloth::holds(words, slots)`. Start the slice at the header and pass the available palette count as `u32`. Trailing words are allowed. Check per-frame transforms and buffer capacities separately.

## Frame parity

Track full timestamps on the host. Filter older samples before passing `Timestamp::wrapping_micros()` to the shader. Reset history after a rewind or a full 32-bit clock cycle without a step.

| Callback | Required behavior |
| --- | --- |
| `soft_row` | Supply the requested frame's transform and availability. Preserve prior displacement for one frame after dropout. Late rows can initialize at the same timestamp without advancing existing rows. |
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

## Display influence in 0.3

Repack definitions when upgrading. Each bone ends with an extra float word, at index 13 for springs and 19 for cloth. A cloth weight of -1 marks an entirely passive prefix. A zero weight below an active parent keeps its attachment. History sizes are unchanged.

A host that transforms the input palette may define `LEGATO_COPY_INPUT(lane, slot)` before including the spring kernel to copy the original untransformed row to a passive output. Otherwise the kernel writes the input through `soft_put`. Additive output always receives a zero delta for a passive path.
