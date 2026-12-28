# Performance

## Driven groups

All 13 GPU workloads met the 50 µs budget on an RTX 4090. [Full timing matrix](data/driven-qualification-windows-x64.csv) · [Parity results](REPLAY.md#shader-replay) · [Run locally](../tools/lab/README.md#driven-groups-on-windows)

### Release gate

At 384 bones and one instance, the current step and previous read together must finish within 50 µs at both median and p90. The slowest workload measured **6.59 µs** median and 6.64 µs p90.

### Cost against plain groups

| 384 bones, one instance | Plain (µs) | Driven (µs) | Median change | p90 change |
| --- | ---: | ---: | ---: | ---: |
| CPU shared bend, step | 9.50 | 7.90 | −16.8% | −13.2% |
| CPU shared bend, read | 0.90 | 2.20 | +144.4% | +130.0% |
| CPU shared bend, pair | 10.30 | 10.05 | −2.4% | −0.9% |
| CPU rotated bend, step | 9.40 | 11.00 | +17.0% | +12.5% |
| CPU rotated bend, read | 0.80 | 5.10 | +537.5% | +477.8% |
| CPU rotated bend, pair | 10.30 | 16.10 | +56.3% | +49.6% |
| CPU distinct bends, step | 101.60 | 101.35 | −0.2% | +0.1% |
| CPU distinct bends, read | 40.25 | 2.60 | −93.5% | −91.3% |
| CPU distinct bends, pair | 142.30 | 104.35 | −26.7% | −25.5% |
| CPU independent maps, step | 101.90 | 123.35 | +21.1% | +29.5% |
| CPU independent maps, read | 40.45 | 2.45 | −93.9% | −90.9% |
| CPU independent maps, pair | 142.65 | 126.15 | −11.6% | −6.4% |
| CPU hierarchy, step | 103.80 | 131.70 | +26.9% | +28.7% |
| CPU hierarchy, read | 41.75 | 8.75 | −79.0% | −79.4% |
| CPU hierarchy, pair | 147.70 | 140.95 | −4.6% | −3.4% |
| GPU shared bend, step | 2.62 | 3.14 | +19.5% | +19.1% |
| GPU shared bend, pair | 4.78 | 5.06 | +5.8% | +6.2% |
| GPU rotated bend, step | 2.62 | 3.14 | +19.5% | +19.5% |
| GPU rotated bend, pair | 4.74 | 4.99 | +5.4% | +5.6% |
| GPU distinct bends, step | 3.07 | 3.58 | +16.7% | +16.7% |
| GPU distinct bends, pair | 5.43 | 5.50 | +1.3% | +1.9% |
| GPU independent maps, step | 3.07 | 4.16 | +35.4% | +37.5% |
| GPU independent maps, pair | 5.47 | 6.14 | +12.3% | +11.8% |
| GPU hierarchy, step | 3.26 | 4.67 | +43.1% | +43.1% |
| GPU hierarchy, pair | 5.86 | 6.59 | +12.5% | +12.7% |

The shared and rotated bends drive springless translation and scale against passive rows. The rotated case adds animated target rotations, a rotated scale basis and an offset pivot. The other cases compare against plain springs.

Every path aims for at most 5% median and 10% p90 overhead. This target is advisory. [Release checks](DRIVEN.md#release-checks) report misses without blocking.

- CPU met 306/390 (88 steps, 100 reads, 118 pairs).
- GPU met 192/390 (5 steps, 130 reads, 57 pairs).

A driven step does more work than a plain one. Its reads are cheaper for springs, as they reuse saved rows. Other programs were running during these measurements, so compare values within a row only.

### CPU spring history

| Instance state for 32 bones, x64 | Bytes |
| --- | ---: |
| Independent, distinct drivers | 24,992 |
| Hierarchy, distinct drivers | 26,528 |
| Independent, shared driver | 17,304 |
| Shared springless bend | 4,528 |

Figures include the state value and live heap allocations. Independent groups in which every bone is a targeted spring store finished rows. Trees store local motion so a changed parent can be reapplied. The frame loop allocates nothing.

### GPU instruction counts

A 32-bone group with 32 drivers keeps 8,576 bytes of history on the GPU. Only incomplete steps write the extra input rows.

| Timing shader | FXC instruction slots | Input loads | UAV loads | UAV stores | Barriers |
| --- | ---: | ---: | ---: | ---: | ---: |
| Plain springs | 648 | 16 | 8 | 19 | 4 |
| Driven with parents | 1,368 | 72 | 18 | 43 | 5 |
| Independent maps | 1,222 | 69 | 18 | 43 | 4 |
| Matched maps | 1,165 | 56 | 18 | 43 | 4 |
| Springless | 845 | 65 | 15 | 40 | 4 |
| Springless bends | 562 | 40 | 11 | 36 | 4 |

These are static counts from `fxc /dumpbin` on the timing shaders. Loads are raw loads from `t0` and `u0`. Barriers are `sync_*` instructions, one of them from the timing wrapper. Actual traffic and stall time depend on branches, caching and hardware.

**Method.** Windows x64, Core i9-13900KF, Rust 1.95.0 release, MSVC 14.44.35207, FXC 10.0.26100.4654, D3D11 on an RTX 4090. Timing tests use synthetic 60 Hz poses and ordinary springs in the same build. Both paths benefit from reusing damping factors.

- Shared and distinct configurations use identical translation and scale maps. Distinct drivers vary the first bind direction. Rotated targets add per-driver sources, lag times and a rotated scale basis. Independent maps vary scale gains and limits. Hierarchies add four-bone chains.
- Springless corrections run against springs (`replace`) and zero-influence passive rows (`passive`). The 39 `COMPARE` rows and 78 setup rows are separate from release checks.
- Test 8, 32, 128, 256 and 384 bones, one and 16 instances. Alternate baseline and candidate. Report the median of seven 50-sample medians and the median of seven nearest-rank p90s.
- CPU timings include pose copies and use one thread. Batch small cases to at least 256 bones and divide by the batch size. Warm 30 frames. Zero heap calls during warm-up and measurement. Definition, state and GPU table preparation are measured separately per 8- or 32-bone group.
- GPU timestamps cover batches of 16 operations. Discard four warm batches and seed eight steps per sample. The runner compares each group’s final current and previous outputs against the CPU outside the timestamps. Measure the pair directly. Each dispatch covers all groups. Exclude uploads, readbacks, rendering and host scheduling. These tests establish kernel costs only.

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

Use the same hardware and build settings for comparisons. This run used [Legato commit `7558bc0`](https://github.com/tonewright/legato/commit/7558bc0610720e07d7b41db989e51066527a2db3), Windows x64, an Intel Core i9-13900KF and Rust 1.95.0 MSVC with Cargo release defaults.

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
