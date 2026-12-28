# Motion lab

Compare spring and cloth settings in a browser. The demo runs Legato's Rust solvers through WebAssembly.

## Driven allocation check

Run `cargo run --release --locked --offline --manifest-path tools/lab/Cargo.toml --bin driven_bench -- --check-allocations` from the repository root. CI checks all driven workloads with prepared storage. This check needs no GPU.

## Driven groups on Windows

Run from the root with Windows PowerShell, Python 3.11+, Visual Studio x64 C++ tools and a Windows SDK with FXC and DXC.

```powershell
powershell -ExecutionPolicy Bypass -File tools/lab/gpu/check.ps1 -Hardware
powershell -ExecutionPolicy Bypass -File tools/lab/gpu/measure.ps1
python -B tools/lab/driven_report.py target/driven-bench --require-gates
```

The [parity run](../../docs/REPLAY.md#shader-replay) checks WARP and hardware. The replay checks all four update variants with and without the bend-only define, including general fallback runs. The [timing run](../../docs/PERFORMANCE.md#driven-groups) needs hardware. With `--require-gates`, the reporter requires a full run. It exits with code 1 if any 384-bone, single-instance GPU pair exceeds 50 µs at the median or p90. Invalid or incomplete input exits with code 2. Omit the flag for reporting only.

`gate` is blank outside the reference GPU pairs. `target` reports `MET` or `MISS` against the [relative targets](../../docs/DRIVEN.md#release-checks). Misses are advisory. Setup and kernel comparisons use `SETUP` and `COMPARE`.

Rust generates the workload matrix, shader list and shared timing constants. `run.json` records the source fingerprint, CPU, GPU, compilers and file digests. The reporter rejects incomplete runs, changed inputs and replaced timing files. Rerun after changing solver or benchmark code.

`measure.ps1 -GpuOnly` writes to `target/driven-bench-gpu`. Report that directory without `--require-gates`. Only a full run qualifies for release checks.

Add `-CountWrites` to `check.ps1` to count 32-bit history words written per driven replay. The runner checks that read-only dispatches issue no writes. The timing shaders exclude this instrumentation.

The timing matrix covers 13 configurations, five bone counts and one or 16 instances. `rotated` uses rotating targets and matching maps. `independent` varies scale gains and limits. `hierarchy` adds four-bone chains. Each uses distinct animated driver slots, lag times and a rotated scale basis. `bend` compares a shared springless bend with passive rows. `bend-rotated` also rotates the targets and scale basis around an offset pivot. `bend-distinct` adds a different bend to each spring.

For 384 bones and one instance, `kernels.csv` pairs the general driven kernel with the Rust-selected variant on identical tables. The runner checks both output frames against CPU results outside the timestamps.

## Build and open

From the repository root, use Python 3.11+ and the pinned Rust toolchain.

```sh
rustup target add wasm32-unknown-unknown
python tools/lab/web/build.py
```

Open **`target/web/legato.html`** in a browser. The file works offline without a server.

![Landing at 60 Hz with the pendant simulation off, Classic and Directional](../../docs/motion-lab.png)

## Try two comparisons

1. **Pendant** — Select Landing at 60 Hz. Pause at 0.60 s. With the default settings, Classic moves the tip about 17.3 mm and Directional about 10.6 mm. Switch to Hard stop to see a smaller difference.
2. **Linked cloth** — Compare Free and Capsule. The same nine strands move past a fixed obstacle in the Capsule view. The graph shows the largest offset across the nine tips.

Drag the timeline or graph to pause. Use the arrows to step one frame. Playback speed changes how fast you watch. Simulation rate changes the samples Legato computes.

The [Rust driver](src/lib.rs) uses a 180 mm pendant or strand. The [reference replay](../../docs/REPLAY.md) uses an 80 mm bone and different settings, so its peaks differ.

## Replay one bone offline

Run the CPU solver on a track of [skin transforms](../../docs/BOUNDARIES.md#porting-a-rig). Use one process per independent track. Keep recordings and results outside the checkout.

From the repository root, this synthetic example moves a 100 mm probe sideways.

```sh
cargo run --quiet --locked --offline --manifest-path tools/lab/Cargo.toml --bin replay -- soft 0 0 0 0 0.1 0 <<'CSV'
time_us,m00,m01,m02,m03,m10,m11,m12,m13,m20,m21,m22,m23
0,1,0,0,0,0,1,0,0,0,0,1,0
16667,1,0,0,0,0,1,0,0,0,0,1,0
33333,1,0,0,0.05,0,1,0,0,0,0,1,0
50000,1,0,0,0.05,0,1,0,0,0,0,1,0
CSV
```

- Choose `firm`, `soft`, `elastic` or `heavy`, then give the bind joint and tip as two XYZ triples in metres.
- Send the exact header and one row per sample on stdin. Use increasing unsigned microseconds and an invertible, finite 3×4 row-major f32 matrix. Translations are in metres. Include any root motion in the input.
- Read stdout as CSV. Off gives the animated tip in metres. Classic and Directional give signed XYZ offsets from Off in millimetres. Compute the length of their vector difference to measure separation.
- The first row initializes history. A gap over 100 ms or animated tip travel over 1 m resets it. Check the `step` column. On error, discard partial output.

The runner uses the supplied times. Resample before replay if needed. To test settling, repeat the final pose at increasing times and track those extra samples separately.

## Verify the build

Run these checks after building the page. The last two use Node 22.

```sh
cargo test --manifest-path tools/lab/Cargo.toml --locked --offline
node --check tools/lab/web/lab.js
node tools/lab/web/check.mjs
```

The lab has a separate Cargo workspace. Its [allocation counter](../../docs/PERFORMANCE.md) and [D3D11 bindings](../../docs/REPLAY.md#shader-replay) stay out of both libraries and the browser build.

## Replay a hierarchy

From the repository root, build the release binary and generate nine synthetic motions. On Windows append `.exe` to the binary path.

```sh
cargo build --manifest-path tools/lab/Cargo.toml --release --locked --offline --bin hierarchy
python tools/lab/compare.py tools/lab/target/release/hierarchy target/comparison 0.5
tools/lab/target/release/hierarchy rig.csv 0.5 < poses.csv > motion.csv
```

The optional last argument is static influence, default 1. See `compare.py` for both CSV headers. Rows in the rig assign consecutive slots from zero. Each row defines a spring, cloth segment or capsule in metres. Parents use earlier indices, roots use `-`. Groups have independent histories. Capsules affect cloth in the same group. The lab uses the Soft preset and 2 Hz chains with 0.4 damping and a 0.6 radian cone.

Supply one complete palette per increasing microsecond timestamp, in slot order. Use world-space skin transforms with travel included once. Repeat the same reset bit on every row. Use 1 for a new instance and 0 otherwise.

The script writes 60 Hz traces, a chart and a summary at four fixed rates and uneven timing (0). Lag is the phase difference at 2 Hz for the loop. Settling is the last sample above 0.5 mm after one second, capped by clip length. Penetration measures tip depth inside the synthetic capsule. The orbit case holds the world pose fixed. It cannot verify camera extraction.
