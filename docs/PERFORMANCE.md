# Performance

## CPU timings

The [benchmark](../tools/lab/src/bin/measure.rs) recorded **zero heap allocations after warm-up** in [all 24 cases](data/windows-x64.csv). At 60 Hz, 1,024 springs took 0.33 ms per frame on one CPU thread.

![Median CPU frame time at 30, 60 and 144 Hz on a logarithmic scale](performance.svg)

| Workload at 60 Hz | Setup (µs) | Frame (µs) | Live heap (bytes) |
| --- | ---: | ---: | ---: |
| 8 springs | 1.4 | 2.50 | 3,840 |
| 32 springs | 2.9 | 11.46 | 15,168 |
| 128 springs | 21.3 | 41.22 | 60,480 |
| 1,024 springs | 299.3 | 332.48 | 483,392 |
| 10,000 springs | 3,456.6 | 3,278.78 | 5,537,216 |
| 100 instances of 8 springs | 30.8 | 253.69 | 109,968 |
| 16 cloth segments | 6.4 | 4.89 | 13,744 |
| 128 cloth segments with a capsule | 47.3 | 37.62 | 107,176 |

## Repeat the measurement

```sh
cargo run --manifest-path tools/lab/Cargo.toml --release --locked --offline --bin measure > measurements.csv
python tools/lab/chart.py measurements.csv > measurements.svg
```

Use the same hardware and build settings for comparisons. This run used [Legato 0.3.0 in development](https://github.com/tonewright/legato/commit/7558bc0610720e07d7b41db989e51066527a2db3), Windows x64, an Intel Core i9-13900KF and Rust 1.95.0 MSVC with Cargo release defaults.

## What the numbers include

- **Setup** is the median of nine builds of the definition, history and buffers.
- **Frame time** includes filling the pose, stepping and evaluating the current frame. The table reports the median of nine 120-frame batch averages.
- **Live heap** counts requested bytes above baseline after 60 warm-up frames. It excludes stack space, allocator overhead and temporary setup peaks.
- **Allocations** include reallocations across 1,080 measured frames. CI checks the count and imposes no timing threshold.

Springs use Soft with Directional and reuse one workspace. The 100 instances share a definition and use the pose buffer sequentially. Cloth uses linked eight-bone strands. Lower frame rates require more ticks per frame. See [cloth accuracy](REPLAY.md#cloth-accuracy).

## GPU timings

A separate D3D12 benchmark timed the [HLSL kernels](GPU.md) for one synthetic rig at 60 Hz
on an RTX 4090. Each sample covers a simulation step and a previous-frame read.
The tables were already on the GPU. Host scheduling, transfers and rendering are excluded.

| Rig | Groups | Runs | Range of run medians (µs) |
| :--- | ---: | ---: | ---: |
| 32 directional springs | 1 | 6 | 8.19–22.53 |
| 384 directional springs | 12 | 6 | 10.11–27.46 |
| 128 weighted cloth bones | 1 | 7 | 27.46–27.65 |
| 384 weighted cloth bones | 3 | 7 | 29.66–29.89 |

Each run used 50 samples. The first five 384-spring runs measured 10.11–10.50 µs.
A later run reached 27.46 µs. Cloth used four-bone chains with weights from 0.25 to 1.0
and six capsules. Measure the complete frame in your renderer before choosing a backend.
