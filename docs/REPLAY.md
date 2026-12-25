# Spring response at 60 Hz

The [archived samples](data/response-60hz.csv) come from the synthetic CPU replay recorded before the library was extracted. They describe a single bone, before skin weights or rendering. The standalone regression test uses them as its reference. No game animation or character data is included.

![Classic and Directional peak displacement and vertical landing response](response.svg)

## Measurements

Peaks include all 120 samples. The last two columns show how long after the input stopped the tip was last measured more than 0.5 mm from its animated position. A smaller value means the motion stays below that threshold sooner. At 60 Hz, adjacent samples are about 16.7 ms apart.

| Input | Classic peak (mm) | Directional peak (mm) | Classic last (ms) | Directional last (ms) |
| --- | ---: | ---: | ---: | ---: |
| Walk | 3.92 | 3.92 | 167 | 167 |
| Run | 10.86 | 10.83 | 300 | 300 |
| Stop at 2 m/s | 13.21 | 10.66 | 383 | 317 |
| Land at 3 m/s | 13.75 | 10.70 | 450 | 317 |
| Half turn | 9.26 | 8.89 | 317 | 317 |

A walk stays within the range where both responses accept the same transverse input. A hard landing gives Directional enough energy to soften the impulse. The higher Classic peak also makes the spring stiffen more as it approaches its limit. This changes the timing of the rebound even at the same configured period.

## Replay the inputs

The [response cases](../src/response.rs) use the [single-bone fixture](../src/soft_tests.rs). Both responses use an 80 mm bone pointing along negative Y, a 0.26 s period, a 0.30 s settling time and a 10° limit. The fixture sets the stretch fraction to the numerical value of the limit in radians, about 0.17453. It uses a 0.1 s reset gap, a 1 m jump threshold and zero extra root travel.

Each input starts from fresh state, runs for one second and holds the last animated pose for the rest of the two-second window. The walk oscillates vertically at 2 Hz. The run combines vertical motion with rotation. The stop translates along X, the landing descends along Z and the half turn rotates about Z. Only the `SpringResponse` value changes between each pair.

For each frame, subtract the animated tip from the simulated tip in the same coordinate system. In the CSV, `classic_mm` and `directional_mm` are the lengths of those vectors. The `_z_mm` columns retain the signed vertical components. The figure uses each input's maximum length and the landing's vertical components from frames 60 through 90 inclusive. Frame 60 is the instant of impact.

The [stop example](../examples/stop.rs) demonstrates the API with a different speed and stretch.

## Standalone verification

The [hosted verification run](https://github.com/tonewright/legato/actions/runs/51800869383) at `fe26865` passed on Windows x64 (MSVC), Ubuntu x64 (GNU) and macOS ARM64. Each native job ran 94 tests and one doctest in both debug and release with Rust 1.95.0 and the locked, offline workspace. The web job verified 24 WebAssembly replays. The Windows job also ran the WARP comparison. Physical GPU results below come from a separate local run.

The Windows 60 Hz replay compared all four measurements in each of 600 archived rows. The largest absolute difference was 0.000000109 mm against a tolerance of 0.0001 mm.

The [cloth tests](../src/cloth/rate_tests.rs) measure the 95th percentile of tip position error divided by the 95th percentile of reference tip displacement. The reference samples the animation at 1,440 Hz. Each run discards the first second and compares the next two seconds at matching timestamps. The limit stays at 10%.

| Synthetic motion | 30 Hz | 60 Hz | 144 Hz |
| --- | ---: | ---: | ---: |
| Six linked strands over a moving capsule, before the clock fix | 13.4424% | 3.4393% | 0.4463% |
| Same strands, corrected clock | 6.2120% | 1.2822% | 0.4467% |
| Single bone on a bobbing attachment, corrected clock | 8.4528% | 1.7342% | 0.3766% |

At 30 Hz, rounding timestamps to microseconds could leave three ticks due in one frame and five in the next. The four-step cap then stretched the second frame's steps. The [clock](BOUNDARIES.md) now carries the rounding difference, keeping four fixed ticks per frame at this rate.

In the [chain example](../examples/chain.rs), the attachment moves 80 mm along X at 0.32 m/s and stops at 0.25 s. At 60 Hz the tip offset peaked at 10.335 mm at 0.350 s. Its last sample above 0.5 mm came 517 ms after the stop.

To repeat the numerical CPU checks, run the following from the workspace root.

```sh
cargo test -p legato --lib --locked --offline -- cloth::rate_tests archived_60 --nocapture --test-threads=1
cargo run --release --quiet --locked --offline --example chain
```

### Shader replay

Run the [D3D11 comparison](../tools/lab/gpu/check.ps1) from the root with PowerShell 7, Visual Studio C++ x64 tools and a Windows SDK containing both shader compilers.

```powershell
pwsh -File tools/lab/gpu/check.ps1 -Hardware
```

Omit `-Hardware` for WARP only. Both kernels compile with warnings as errors under FXC (cs_5_0) and DXC (cs_6_0). D3D11 executes the FXC binaries. The [fixture generator](../tools/lab/src/bin/fixtures.rs) evaluates identical f32 pose rows on the Rust CPU solver. Each output matrix and translation component must differ by less than 0.0005. Nonfinite differences, truncated records and missing signed clock carry also fail the run.

| Device | Kernel | Dispatches | Largest absolute difference | Outside tolerance |
| --- | --- | ---: | ---: | ---: |
| Windows WARP | Springs | 244 | 8.20 × 10⁻⁷ | 0 |
| Windows WARP | Cloth | 1,184 | 4.24 × 10⁻⁶ | 0 |
| NVIDIA GeForce RTX 4090 | Springs | 244 | 2.84 × 10⁻⁷ | 0 |
| NVIDIA GeForce RTX 4090 | Cloth | 1,184 | 4.08 × 10⁻⁶ | 0 |

Each device saw both responses, missing and late spring rows, current and previous poses, scaled chains, moving capsules, clock rollover and history resets. Cloth runs at 30, 60 and 144 Hz, with an additional 60 Hz case for zero gravity and a collapsed segment. The table rounds maxima up. The test bindings live outside the library. Real integrations still need to validate their own storage, synchronization and pose conversion.
