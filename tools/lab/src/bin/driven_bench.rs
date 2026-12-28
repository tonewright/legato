// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Paired CPU timings and identical synthetic input tables for GPU timings.
mod common;
use common::CALLS;
use legato::{Frame, Pose, Slot, Timestamp, math::Affine};
use std::{fs, hint::black_box, sync::atomic::Ordering::Relaxed, time::Instant};
#[path = "common/kernels.rs"]
mod kernels;
#[path = "driven_bench/workload.rs"]
mod workload;
use workload::{CASES, definition, poses};

const SIZES: [usize; 5] = [8, BONES, 128, 256, 384];
const INSTANCES: [usize; 2] = [1, 16];
const SETUP_SIZES: [usize; 2] = [SIZES[0], BONES];
const REFERENCE_SIZE: usize = SIZES[SIZES.len() - 1];
const FRAMES: usize = 64;
// Reserve the last three palette rows for the reference and the two sources.
const BONES: usize = legato::gpu::soft::MOST_BONES as usize;
const REFERENCE: usize = BONES;
const FIRST: usize = REFERENCE + 1;
const SECOND: usize = FIRST + 1;
const WIDTH: usize = SECOND + 1;
const STEP_US: u64 = 16_667; // rounded 60 Hz
const WARMUP: usize = 30;
const RUNS: usize = 7;
const SAMPLES: usize = 50;
const BATCH_BONES: usize = 256;
const GPU_WARMUP: usize = 8;
const GPU_BATCH: usize = 16;
const TABLE: usize = 4096; // Fixed input offset in words, verified before padding.
// Give the counter its own 128-byte cache line after the largest group.
const LINE_WORDS: usize = 128 / size_of::<u32>();
const COUNTER: usize = {
    use legato::gpu::driven::{DRIVEN_SPRING_STATE, DRIVER_STATE, SAVED_WORDS};
    (BONES * (DRIVEN_SPRING_STATE + DRIVER_STATE + SAVED_WORDS) as usize).next_multiple_of(LINE_WORDS)
};
fn measure_setup(n: usize, case: &str) {
    workload::with_definition(n, case, |base, trial| {
        for frame in 0..WARMUP + RUNS * SAMPLES {
            for j in 0..2 {
                let k = (frame + j) % 2;
                macro_rules! prepare {
                    ($build:expr) => {{
                        let start = Instant::now();
                        let rig = black_box($build);
                        let built = Instant::now();
                        let state = black_box(rig.create_state());
                        let ready = Instant::now();
                        let table = black_box(rig.prepare_gpu().unwrap());
                        let end = Instant::now();
                        black_box((state, table));
                        [(built - start), (ready - built), (end - ready)].map(|d| d.as_secs_f64() * 1e6)
                    }};
                }
                let [build, state, pack] = if k == 0 { prepare!(base()) } else { prepare!(trial()) };
                if frame >= WARMUP {
                    println!(
                        "{n},{},{},{},{k},{build},{state},{pack}",
                        case,
                        (frame - WARMUP) / SAMPLES,
                        (frame - WARMUP) % SAMPLES
                    );
                }
            }
        }
    });
}

// Append CPU results for the final timed pair. The runner compares them after
// the timestamps, including every lane of the 32-driver case.
macro_rules! reference {
    ($rig:expr, $input:expr, $n:expr) => {{
        let rig = $rig;
        let mut state = rig.create_state();
        let frames = GPU_WARMUP + 2 * GPU_BATCH;
        let rows = |i: usize| $input[i % FRAMES].map(<[f32; 12] as Slot>::of);
        for i in 0..frames {
            rig.step(&mut state, Pose::new(&rows(i)), Timestamp::from_micros((i + 1) as u64 * STEP_US)).unwrap();
        }
        let mut expected = Vec::new();
        for (frame, i) in [(Frame::Current, frames - 1), (Frame::Previous, frames - 2)] {
            let mut out = rows(i);
            rig.evaluate(&state, &mut out, frame).unwrap();
            expected.extend(out[..$n].iter().flatten().map(|x| x.to_bits()));
        }
        expected
    }};
}

fn table(n: usize, case: &str, input: &[[Affine; WIDTH]]) -> String {
    let (a, b) = definition(n, case);
    let baseline = a.prepare_gpu().unwrap();
    let trial = b.prepare_gpu().unwrap();
    assert!(baseline.state_words() as usize <= COUNTER && trial.state_words() as usize <= COUNTER);
    write_table(n, &format!("{case}-base"), baseline.words().to_vec(), input, reference!(&a, input, n));
    write_table(n, case, trial.words().to_vec(), input, reference!(&b, input, n));
    kernels::name(trial.kernel(), trial.bend_only())
}

fn write_table(n: usize, name: &str, mut w: Vec<u32>, input: &[[Affine; WIDTH]], expected: Vec<u32>) {
    assert!(w.len() <= TABLE);
    w.resize(TABLE, 0);
    for row in input.iter().flatten() {
        w.extend(<[f32; 12] as Slot>::of(*row).map(f32::to_bits));
    }
    w.extend(expected);
    fs::write(format!("{n}-{name}.dat"), w.into_iter().flat_map(u32::to_le_bytes).collect::<Vec<_>>()).unwrap();
}

// Exercise every storage layout in CI without timing thresholds or a GPU.
fn check_allocations() {
    for case in CASES {
        let (_, rig) = definition(BONES, case);
        let mut state = rig.create_state();
        let mut scratch = rig.create_workspace();
        let frames = poses(case);
        let calls = CALLS.load(Relaxed);
        for (i, rows) in frames.iter().enumerate() {
            rig.step(&mut state, Pose::new(rows), Timestamp::from_micros(i as u64 * STEP_US)).unwrap();
            for (frame, input) in [(Frame::Current, rows), (Frame::Previous, &frames[i.saturating_sub(1)])] {
                let mut out = *input;
                rig.evaluate_with_workspace(&state, &mut out, frame, &mut scratch).unwrap();
                black_box(&out);
            }
        }
        assert_eq!(calls, CALLS.load(Relaxed), "allocation during {case}");
    }
    println!("{} driven workloads passed without frame allocations", CASES.len());
}

fn main() {
    if std::env::args().any(|a| a == "--check-allocations") {
        check_allocations();
        return;
    }
    if std::env::args().any(|a| a == "--setup") {
        println!("bones,mode,run,sample,variant,build_us,state_us,pack_us");
        for n in SETUP_SIZES {
            for case in CASES {
                measure_setup(n, case);
            }
        }
        return;
    }
    // One source of truth for the producer, timestamp runner and shader.
    let layout = format!(
        "static const uint TABLE_WORDS={TABLE}, SLOTS={WIDTH}, FRAMES={FRAMES}, COUNTER={COUNTER}, LINE_WORDS={LINE_WORDS},\n\
         GROUP_BONES={BONES}, STEP_US={STEP_US}, GPU_WARMUP={GPU_WARMUP}, GPU_BATCH={GPU_BATCH},\n\
         RUNS={RUNS}, SAMPLES={SAMPLES};\n"
    );
    let array = |a: &[usize]| a.iter().map(usize::to_string).collect::<Vec<_>>().join(",");
    let max_groups = INSTANCES.iter().max().unwrap() * REFERENCE_SIZE.div_ceil(BONES);
    let cpp = format!(
        "#ifdef __cplusplus\nconstexpr unsigned sizes[] = {{{}}}, instances[] = {{{}}};\nconstexpr unsigned maxGroups = {max_groups}, referenceSize = {REFERENCE_SIZE};\n#endif\n",
        array(&SIZES),
        array(&INSTANCES)
    );
    fs::write("fixture.h", layout + &cpp).unwrap();
    kernels::write_variants();
    let matrix = format!(
        "sizes = {SIZES:?}\ninstances = {INSTANCES:?}\nsetup_sizes = {SETUP_SIZES:?}\nreference = {REFERENCE_SIZE}\nmodels = {CASES:?}\nruns = {RUNS}\nsamples = {SAMPLES}\n"
    );
    fs::write("matrix.toml", matrix).unwrap();
    for n in SETUP_SIZES {
        let mut manifest = String::new();
        for case in CASES {
            let kernel = table(n, case, &poses(case));
            manifest.push_str(&format!("{case} {kernel}\n"));
        }
        fs::write(format!("{n}-cases.txt"), manifest).unwrap();
    }
    if std::env::args().any(|a| a == "--tables") {
        return;
    }
    println!("bones,bodies,mode,run,sample,variant,step,read,pair");
    for n in SIZES {
        for bodies in INSTANCES {
            // The smallest passive read can take less than one timer tick.
            // Batch independent states and report time per workload.
            let batch = BATCH_BONES.div_ceil(n * bodies);
            let groups = batch * bodies * n.div_ceil(BONES);
            for case in CASES {
                let input = poses(case);
                let (base, trial) = definition(n.min(BONES), case);
                let mut a = vec![base.create_state(); groups];
                let mut b = vec![trial.create_state(); groups];
                let mut scratch = base.create_workspace();
                let mut out = input[0];
                for frame in 0..WARMUP + RUNS * SAMPLES {
                    let i = frame % FRAMES;
                    let now = Timestamp::from_micros(frame as u64 * STEP_US);
                    let mut results = [[0.; 3]; 2];
                    let alloc = CALLS.load(Relaxed);
                    macro_rules! time {
                        ($def:ident,$states:ident) => {{
                            let start = Instant::now();
                            for state in &mut $states {
                                $def.step(state, Pose::new(&input[i]), now).unwrap();
                                out.copy_from_slice(&input[i]);
                                $def.evaluate_with_workspace(state, &mut out, Frame::Current, &mut scratch).unwrap();
                                black_box(&out);
                            }
                            let mid = Instant::now();
                            for state in &$states {
                                out.copy_from_slice(&input[(i + FRAMES - 1) % FRAMES]);
                                $def.evaluate_with_workspace(state, &mut out, Frame::Previous, &mut scratch).unwrap();
                                black_box(&out);
                            }
                            let end = Instant::now();
                            [
                                (mid - start).as_secs_f64() * 1e6 / batch as f64,
                                (end - mid).as_secs_f64() * 1e6 / batch as f64,
                                (end - start).as_secs_f64() * 1e6 / batch as f64,
                            ]
                        }};
                    }
                    for j in 0..2 {
                        let k = (frame + j) % 2;
                        results[k] = if k == 0 { time!(base, a) } else { time!(trial, b) };
                    }
                    assert_eq!(alloc, CALLS.load(Relaxed));
                    if frame >= WARMUP {
                        for (k, [step, read, pair]) in results.iter().enumerate() {
                            println!(
                                "{n},{bodies},{case},{},{},{k},{step},{read},{pair}",
                                (frame - WARMUP) / SAMPLES,
                                (frame - WARMUP) % SAMPLES
                            );
                        }
                    }
                }
            }
        }
    }
}
