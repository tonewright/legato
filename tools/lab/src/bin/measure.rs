// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Single-threaded CPU workload. Compile in release mode. CSV goes to stdout.
use legato::{Frame, Limits, Pose, Timestamp, cloth, collision::Capsule, math::Affine, presets::Preset, soft};
use std::alloc::{GlobalAlloc, Layout, System};
use std::hint::black_box;
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
use std::time::Instant;

struct Count;
static CALLS: AtomicUsize = AtomicUsize::new(0);
static LIVE: AtomicUsize = AtomicUsize::new(0);
#[global_allocator]
static ALLOC: Count = Count;

// SAFETY: this test binary delegates every request with the original pointer and
// layout to System. The counters neither allocate nor touch the returned storage.
unsafe impl GlobalAlloc for Count {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let p = unsafe { System.alloc(layout) };
        if !p.is_null() {
            CALLS.fetch_add(1, Relaxed);
            LIVE.fetch_add(layout.size(), Relaxed);
        }
        p
    }
    unsafe fn dealloc(&self, p: *mut u8, layout: Layout) {
        LIVE.fetch_sub(layout.size(), Relaxed);
        unsafe { System.dealloc(p, layout) }
    }
    unsafe fn realloc(&self, p: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        let result = unsafe { System.realloc(p, layout, size) };
        if !result.is_null() {
            CALLS.fetch_add(1, Relaxed);
            LIVE.fetch_add(size, Relaxed);
            LIVE.fetch_sub(layout.size(), Relaxed);
        }
        result
    }
}

const LIMITS: Limits = Limits { gap: 0.1, jump: 1.0 };
fn springs(n: usize, instances: usize) -> impl FnMut(Timestamp, Affine) {
    let bones: Vec<_> = (0..n)
        .map(|slot| soft::Bone {
            slot,
            after: None,
            joint: [0.; 3],
            tip: [0., -0.08, 0.],
            spring: Some(Preset::Soft.spring(soft::SpringResponse::Directional)),
            adds: None,
        })
        .collect();
    let def = soft::Soft::new(soft::Config { bones: &bones, limits: LIMITS }).unwrap();
    let mut states: Vec<_> = (0..instances).map(|_| def.create_state()).collect();
    let mut scratch = def.create_workspace();
    let mut rows = vec![Affine::IDENTITY; n];
    move |now, a| {
        for s in &mut states {
            rows.fill(a);
            def.step(s, Pose::new(&rows), now).unwrap();
            def.evaluate_with_workspace(s, &mut rows, Frame::Current, &mut scratch).unwrap();
            black_box(&rows);
        }
    }
}

fn chains(n: usize) -> impl FnMut(Timestamp, Affine) {
    let bones: Vec<_> = (0..n)
        .map(|slot| {
            let level = slot % 8;
            let x = (slot / 8) as f64 * 0.02;
            cloth::Hung {
                slot,
                after: if level == 0 { None } else { Some(slot - 1) },
                joint: [x, 0., -0.05 * level as f64],
                swing: cloth::Swing {
                    stiff: 1.5,
                    damp: 0.7,
                    cone: 0.6,
                    tip: (level == 7).then_some([x, 0., -0.4]),
                    ring: (level == 0).then_some(cloth::Ring { id: 0 }),
                },
            }
        })
        .collect();
    let capsules = if n == 128 {
        vec![Capsule { slot: n, from: [0.1, 0., 0.], to: [0.1, 0., -0.4], radius: 0.05 }]
    } else {
        vec![]
    };
    let def = cloth::Cloth::new(cloth::Config {
        bones: &bones,
        gravity: [0., 0., -9.80665].into(),
        capsules,
        limits: LIMITS,
    })
    .unwrap();
    let mut state = def.create_state();
    let mut rows = vec![Affine::IDENTITY; n + 1];
    move |now, a| {
        rows[..n].fill(a);
        def.step(&mut state, Pose::new(&rows), now).unwrap();
        def.evaluate(&state, &mut rows, Frame::Current).unwrap();
        black_box(&rows);
    }
}

fn measure<F: FnMut(Timestamp, Affine)>(label: &str, build: impl Fn() -> F) {
    for rate in [30u64, 60, 144] {
        let mut setup = [0.; 9];
        for time in &mut setup {
            let start = Instant::now();
            let rig = black_box(build());
            *time = start.elapsed().as_secs_f64() * 1e6;
            drop(rig);
        }
        setup.sort_by(f64::total_cmp);
        let baseline = LIVE.load(Relaxed);
        let mut run = build();
        let mut frame = 0u64;
        let mut tick = || {
            let t = frame as f64 / rate as f64;
            let a = Affine { t: [0.08 * (t * 4.).sin(), 0.02 * (t * 6.).cos(), 0.], ..Affine::IDENTITY };
            run(Timestamp::from_micros((frame * 1_000_000 + rate / 2) / rate), a);
            frame += 1;
        };
        for _ in 0..60 {
            tick();
        }
        let bytes = LIVE.load(Relaxed) - baseline;
        let before = CALLS.load(Relaxed);
        let mut batches = [0.; 9];
        for batch in &mut batches {
            let start = Instant::now();
            for _ in 0..120 {
                tick();
            }
            *batch = start.elapsed().as_secs_f64() * 1e6 / 120.;
        }
        let count = CALLS.load(Relaxed) - before;
        batches.sort_by(f64::total_cmp);
        println!("{label},{rate},{:.3},{:.3},{bytes},{count}", setup[4], batches[4]);
        assert_eq!(count, 0, "unexpected steady-state heap activity for {label}");
    }
}

fn main() {
    println!("case,hz,setup_us,frame_us,live_bytes,allocations_1080_frames");
    for n in [8, 32, 128, 1024, 10_000] {
        measure(&format!("spring-{n}"), || springs(n, 1));
    }
    measure("instances-100x8", || springs(8, 100));
    for n in [16, 128] {
        measure(&format!("cloth-{n}"), || chains(n));
    }
}
