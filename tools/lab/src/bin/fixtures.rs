// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use legato::{
    Frame, Limits, Pose, Timestamp, cloth, collision::Capsule, gpu::Prepared, math::Affine, presets::Preset, soft,
};
use std::fs::File;
use std::io::Write;
type Row = [f32; 12];
fn row(a: Affine) -> Row {
    <Row as legato::Slot>::of(a)
}
// One 8 KiB record per dispatch. Word offsets are shared with gpu/rows.hlsli and replay.cpp.
// 0 controls, 8 packed definition, 512 persistent history, 1024 input, 1536 CPU reference.
#[allow(clippy::too_many_arguments)]
fn record(
    f: &mut File,
    p: &Prepared,
    now: Timestamp,
    m: u64,
    travel_x: f32,
    which: Frame,
    rows: &[Row],
    out: &[Row],
    reset: bool,
) {
    let mut w = [0u32; 2048];
    assert_eq!(rows.len(), out.len());
    assert!((1..=32).contains(&rows.len()));
    assert!(p.words().len() < 504 && p.state_words() < 512);
    w[0] = now.wrapping_micros();
    w[1] = (which == Frame::Current) as u32;
    w[2] = 1 - w[1];
    w[3] = m as u32;
    w[4] = rows.len() as u32;
    w[5] = reset as u32;
    w[6] = travel_x.to_bits();
    w[8..8 + p.words().len()].copy_from_slice(p.words());
    for (offset, pose) in [(1024, rows), (1536, out)] {
        for (i, v) in pose.iter().flatten().enumerate() {
            w[offset + i] = v.to_bits();
        }
    }
    f.write_all(&w.into_iter().flat_map(u32::to_le_bytes).collect::<Vec<_>>()).unwrap();
}
fn main() {
    let limits = Limits { gap: 0.1, jump: 1.0 };
    let mut f = File::create("soft.bin").unwrap();
    for (response, w) in [
        (soft::SpringResponse::Classic, 1.),
        (soft::SpringResponse::Directional, 1.),
        (soft::SpringResponse::Directional, 0.5),
        (soft::SpringResponse::Classic, 0.),
    ] {
        let bones = [soft::Bone {
            slot: 0,
            after: None,
            joint: [0.; 3],
            tip: [0., -0.08, 0.],
            spring: Some(Preset::Soft.spring(response)),
            adds: Some(1),
        }];
        let d = soft::Soft::new(soft::Config { bones: &bones, limits }).unwrap();
        let d = d.with_influence(&[w]).unwrap();
        let p = d.prepare_gpu().unwrap();
        let mut s = d.create_state();
        let mut prev = [row(Affine::IDENTITY); 2];
        let mut last = 1;
        for k in 0..60 {
            let now = Timestamp::from_micros((1u64 << 32) - 100_000 + k * 16667);
            let x = (k.min(8) as f64) * 0.01 + if k >= 34 { 1.125 } else { 0. };
            let travel = match k {
                34 => -1.0,
                44 => 2.0,
                _ => 0.0,
            };
            let input = [row(Affine { t: [x, 0., 0.], ..Affine::IDENTITY }), row(Affine::IDENTITY)];
            let mask = if k == 12 || k == 18 { 0 } else { 1 };
            for m in if k == 12 { vec![0, 1] } else { vec![mask] } {
                d.step(&mut s, Pose::new(&input).with_mask(&[m]).with_travel([travel, 0., 0.]), now).unwrap();
                for (which, rows, bits) in [(Frame::Current, input, m), (Frame::Previous, prev, last)] {
                    let mut out = rows;
                    d.evaluate(&s, &mut out, which).unwrap();
                    record(&mut f, &p, now, bits, travel as f32, which, &rows, &out, k == 0 && which == Frame::Current);
                }
            }
            prev = input;
            last = if k == 12 { 1 } else { mask };
        }
    }
    let mut f = File::create("cloth.bin").unwrap();
    for (rate, zero) in [(30u64, false), (60, false), (144, false), (60, true)] {
        let mut bones = vec![];
        for i in 0..3 {
            let x = i as f64 * 0.25;
            for j in 0..2 {
                bones.push(cloth::Hung {
                    slot: 2 * i + j,
                    after: if j == 0 { None } else { Some(2 * i) },
                    joint: [x, 0., -0.3 * j as f64],
                    swing: cloth::Swing {
                        stiff: 1.5,
                        damp: 0.7,
                        cone: 0.8,
                        tip: (j == 1).then_some([x, 0., -0.6]),
                        ring: (j == 0 && !zero).then_some(cloth::Ring { id: 0 }),
                    },
                });
            }
        }
        let c = Capsule { slot: 6, from: [0., 0., -0.1], to: [0., 0., -0.65], radius: 0.06 };
        let d = cloth::Cloth::new(cloth::Config {
            bones: &bones,
            gravity: if zero {
                cloth::Gravity::with_down([0.; 3], [0., -1., 0.]).unwrap()
            } else {
                [0., 0., -9.8].into()
            },
            capsules: vec![c],
            limits,
        })
        .unwrap();
        let d = if zero { d.with_influence(&[0., 0.5, 0.25, 0.75, 1., 0.]).unwrap() } else { d };
        let p = d.prepare_gpu().unwrap();
        let mut s = d.create_state();
        let mut prev = [row(Affine::IDENTITY); 7];
        for k in 0..=rate * 2 {
            let t = k as f64 / rate as f64;
            let now = Timestamp::from_micros(
                (1u64 << 32) - 100_000 + (k * 1_000_000 + rate / 2) / rate + if t >= 1.8 { 150_000 } else { 0 },
            );
            let mut a = Affine::scaled(1.2 + 0.03 * (t * 3.).sin(), [0.; 3]);
            a.t = [0.1 * (t * 4.).sin(), 0.05 * (t * 5.).sin(), 0.];
            let mut input = [row(a); 7];
            a.t[1] += 0.09 + 0.04 * (t * 6.).cos();
            input[6] = row(a);
            if zero && (30..40).contains(&k) {
                a.m[2][2] = 0.;
                input[1] = row(a);
            }
            d.step(&mut s, Pose::new(&input), now).unwrap();
            if k == 0 {
                prev = input;
            }
            for (which, rows) in [(Frame::Current, input), (Frame::Previous, prev)] {
                let mut out = rows;
                d.evaluate(&s, &mut out, which).unwrap();
                record(&mut f, &p, now, 0, 0., which, &rows, &out, k == 0 && which == Frame::Current);
            }
            prev = input;
        }
    }
}
