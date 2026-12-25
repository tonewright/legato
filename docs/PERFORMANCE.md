# CPU performance

The [single-threaded benchmark](../tools/lab/src/bin/measure.rs) runs on synthetic poses with no renderer. This sample used an Intel Core i9-13900KF on Windows x64, Rust 1.95.0 MSVC, Cargo release defaults. Timings depend on the machine, power policy and background work.

![Median CPU frame time at 30, 60 and 144 Hz on a logarithmic scale](performance.svg)

| Workload at 60 Hz | Setup (µs) | Frame (µs) | Live heap (bytes) |
| --- | ---: | ---: | ---: |
| 8 springs | 1.5 | 3.26 | 3,840 |
| 32 springs | 2.7 | 12.37 | 15,168 |
| 128 springs | 27.5 | 49.45 | 60,480 |
| 1,024 springs | 303.8 | 400.68 | 483,392 |
| 10,000 springs | 2,974.5 | 3,990.41 | 5,537,216 |
| 100 instances of 8 springs | 60.1 | 308.19 | 109,968 |
| 16 cloth segments | 5.3 | 6.69 | 13,488 |
| 128 cloth segments with a capsule | 40.8 | 59.66 | 104,984 |

[All 24 measurements](data/windows-x64.csv) recorded zero allocations or reallocations over 1,080 measured frames each. The executable checks this after 60 warm-up frames. It uses a counting system allocator confined to the benchmark binary. Live bytes count requested heap space above the baseline for the definition, history, workspace and pose buffers. This excludes stack space, allocator overhead and temporary setup peaks.

Each frame fills a translated palette, calls `step` and evaluates the current pose. Independent fixed-length springs use Soft with Directional and reuse one evaluation workspace. The 100 instances share the definition and sequentially reuse the pose buffer. Cloth uses linked eight-bone strands. At 30 Hz cloth typically advances four ticks, so the cost per displayed frame exceeds that at 144 Hz. See [rate accuracy](REPLAY.md#standalone-verification) for the corresponding numerical checks.

Setup is the median of nine constructions including buffer creation. Frame cost is the median of nine 120-frame batch means. Use the same hardware and build settings for comparisons. The numbers are observations, with no absolute timing requirement in CI.

## Repeat the measurement

Run from the root with a release build. The chart accepts a new CSV so the checked-in reference can stay intact.

```sh
cargo run --manifest-path tools/lab/Cargo.toml --release --locked --offline --bin measure > measurements.csv
python tools/lab/chart.py measurements.csv > measurements.svg
```
