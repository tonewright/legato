# Motion measurements

On a 3 m/s landing, Directional reduced peak displacement from **13.75 mm to 10.70 mm**. Both responses produced the same 3.92 mm peak during a walk.

![Peak displacement for five motions and vertical rebound after landing](response.svg)

[Replay a hierarchy](../tools/lab/README.md#replay-a-hierarchy) to compare multiple spring and cloth groups, including influence, contacts and resets.

## Measurements

The [60 Hz replay](data/response-60hz.csv) measures one bone before skinning. Peak is the largest distance from the animated tip. Last is the time after the motion stopped when the offset last exceeded 0.5 mm. Samples are 16.7 ms apart.

| Input | Classic peak (mm) | Directional peak (mm) | Classic last (ms) | Directional last (ms) |
| --- | ---: | ---: | ---: | ---: |
| Walk | 3.92 | 3.92 | 167 | 167 |
| Run | 10.86 | 10.83 | 300 | 300 |
| Stop at 2 m/s | 13.21 | 10.66 | 383 | 317 |
| Land at 3 m/s | 13.75 | 10.70 | 450 | 317 |
| Half turn | 9.26 | 8.89 | 317 | 317 |

To measure your own motion, [replay one bone offline](../tools/lab/README.md#replay-one-bone-offline).

## Replay the inputs

Run from the repository root.

```sh
cargo test -p legato --lib --locked --offline -- cloth::rate_tests archived_60 --nocapture --test-threads=1
cargo run --release --quiet --locked --offline --example chain
```

The [test](../src/response.rs) starts each run from rest, drives the bone for one second, then holds the pose for one second. Only the response changes.

| Setting | Value |
| --- | --- |
| Bone | 80 mm along negative Y |
| Period / settling time | 0.26 s / 0.30 s |
| Limit / stretch fraction | 10° / 0.17453 (π/18) |
| Reset gap / jump | 0.1 s / 1 m |
| Extra root travel | None |

The CSV records 3D distances in millimetres. Columns ending in `_z_mm` record signed vertical displacement. The graph shows frames 60–90, starting at impact.

The [stop example](../examples/stop.rs) uses a different speed and stretch. The [motion lab](../tools/lab/README.md) uses a longer bone.

## Standalone verification

The [0.3.0 checks](https://github.com/tonewright/legato/actions/runs/52077673093) at `3a0cb56` passed on Rust 1.95.0.

| Target | Result |
| --- | --- |
| Windows x64, Ubuntu x64, macOS ARM64 | Workspace tests and doctests passed in debug and release |
| WebAssembly | 24 replays passed |
| Windows CPU | All 600 archived rows matched within 0.0001 mm. Maximum error was 0.000000109 mm. |

### Cloth accuracy

The [cloth tests](../src/cloth/rate_tests.rs) compare two seconds of motion against a 1,440 Hz reference after a one-second warm-up. Divide the 95th percentile of tip position error by the 95th percentile of reference tip displacement. The result must stay below 10%.

| Synthetic motion | 30 Hz | 60 Hz | 144 Hz |
| --- | ---: | ---: | ---: |
| Six linked strands over a moving capsule, before the clock fix | 13.4424% | 3.4393% | 0.4463% |
| Same strands, corrected clock | 6.2120% | 1.2822% | 0.4467% |
| Single bone on a bobbing attachment, corrected clock | 8.4528% | 1.7342% | 0.3766% |

The [clock](GPU.md#frame-parity) carries timestamp rounding errors forward. At 30 Hz this keeps four fixed ticks per frame.

In the [chain example](../examples/chain.rs), the attachment moves 80 mm in 0.25 s. At 60 Hz the tip offset peaked at 10.335 mm, 100 ms after the stop. The last sample above 0.5 mm came 517 ms after the stop.

### Shader replay

Use Windows PowerShell, Visual Studio C++ x64 tools and a Windows SDK with FXC and DXC. Omit `-Hardware` to run only the WARP software renderer.

```powershell
powershell -ExecutionPolicy Bypass -File tools/lab/gpu/check.ps1 -Hardware
```

The [runner](../tools/lab/gpu/check.ps1) compiles the spring and cloth shaders plus four driven variants with and without `LEGATO_DRIVEN_BENDS` with FXC (cs_5_0) and DXC (cs_6_0). It also compiles every [host hook](GPU.md#optional-observations). D3D11 executes the FXC binaries. With identical f32 inputs, each transform component must differ from the [CPU result](../tools/lab/src/bin/fixtures.rs) by less than 0.0005.

The local 0.4.0 run used D3D11. Timestamps start 100 ms before the 32-bit microsecond clock wraps. Springs advance by 16,667 µs. Cloth uses rounded frame times and a 150 ms gap at 1.8 s.

| Device | Kernel | Dispatches | Largest absolute difference | Outside tolerance |
| --- | --- | ---: | ---: | ---: |
| Windows WARP | Springs | 488 | 2.01 × 10⁻⁶ | 0 |
| Windows WARP | Driven | 28,080 | 8.74 × 10⁻⁷ | 0 |
| Windows WARP | Cloth | 1,184 | 4.52 × 10⁻⁶ | 0 |
| NVIDIA GeForce RTX 4090 | Springs | 488 | 1.78 × 10⁻⁶ | 0 |
| NVIDIA GeForce RTX 4090 | Driven | 28,080 | 1.21 × 10⁻⁶ | 0 |
| NVIDIA GeForce RTX 4090 | Cloth | 1,184 | 4.02 × 10⁻⁶ | 0 |

Each device runs seven paths with directions alone and seven with mixed drivers. Four bend-only variants each run directly and through the general fallback. Each path uses 1,275 dispatches. They include split submissions where a driver or parent arrives while an accepted target and its descendant are masked. The next previous-frame read must include the correction. Three paths also run ten checks each for large origins, inherited additive offsets, duplicate submissions with fewer available rows, and reads that see a row the update missed. Read-only passes and duplicates without new rows preserved history.

Driven groups run at 30, 60, 120 and 144 Hz and uneven intervals. They combine both spring responses, shared coefficients, translation, scale, activation and lag. The replay covers one-axis pose plus lag, two-axis pose, lag-only maps, independent channels sharing a scale map, a collapsed axis on a shared source, a collapsed bend segment, missing and late inputs, singular and mirrored transforms, additive output, jumps and gaps. It repeats reads before and after a step and shifts the origin after the step.

These local runs covered both spring responses, root travel, missing and late rows, both frame histories, scaled chains, moving capsules, clock rollover and resets. Cloth ran at 30, 60 and 144 Hz, plus a 60 Hz case with independent chains, zero gravity and a collapsed segment. Test your own [GPU bindings](GPU.md) separately.
