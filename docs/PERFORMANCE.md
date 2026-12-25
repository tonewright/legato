# CPU performance

The [benchmark](../tools/lab/src/bin/measure.rs) recorded **zero heap allocations after warm-up** in [all 24 cases](data/windows-x64.csv). At 60 Hz, 1,024 springs took 0.40 ms per frame on one CPU thread.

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

## Repeat the measurement

```sh
cargo run --manifest-path tools/lab/Cargo.toml --release --locked --offline --bin measure > measurements.csv
python tools/lab/chart.py measurements.csv > measurements.svg
```

Use the same hardware and build settings for comparisons. This run used Windows x64, an Intel Core i9-13900KF and Rust 1.95.0 MSVC with Cargo release defaults.

## What the numbers include

- **Setup** is the median of nine builds of the definition, history and buffers.
- **Frame time** includes filling the pose, stepping and evaluating the current frame. The table reports the median of nine 120-frame batch averages.
- **Live heap** counts requested bytes above baseline after 60 warm-up frames. It excludes stack space, allocator overhead and temporary setup peaks.
- **Allocations** include reallocations across 1,080 measured frames. CI checks the count and imposes no timing threshold.

Springs use Soft with Directional and reuse one workspace. The 100 instances share a definition and use the pose buffer sequentially. Cloth uses linked eight-bone strands. Lower frame rates require more ticks per frame. See [cloth accuracy](REPLAY.md#cloth-accuracy).
