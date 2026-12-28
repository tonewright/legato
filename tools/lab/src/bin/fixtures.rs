// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

#[path = "common/kernels.rs"]
mod kernels;
#[path = "common/replay.rs"]
mod replay;
use legato::{
    Frame, Limits, Pose, Timestamp, cloth, collision::Capsule, gpu::driven::Kernel, math::Affine, presets::Preset, soft,
};
use replay::*;
use std::fs::File;
use std::io::Write;
type Row = [f32; ROW_WORDS];
fn row(a: Affine) -> Row {
    <Row as legato::Slot>::of(a)
}
enum Pass {
    Duplicate,
    Step,
    Current,
    Previous,
}
impl From<Frame> for Pass {
    fn from(frame: Frame) -> Self {
        match frame {
            Frame::Current => Self::Step,
            Frame::Previous => Self::Previous,
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn record(
    f: &mut File,
    p: (&[u32], u32),
    now: Timestamp,
    m: u64,
    travel_x: f32,
    which: impl Into<Pass>,
    rows: &[Row],
    out: &[Row],
    reset: bool,
) {
    let mut w = [0u32; RECORD_WORDS];
    assert_eq!(rows.len(), out.len());
    assert!((1..=MAX_SLOTS).contains(&rows.len()));
    assert!(TABLE_WORD + p.0.len() <= HISTORY_WORD && p.1 as usize <= BLOCK_WORDS);
    w[TIME_WORD] = now.wrapping_micros();
    let pass = which.into();
    // Both nonzero modes submit an update. A duplicate with no new rows must leave history untouched.
    w[STEP_WORD] = match pass {
        Pass::Step => PASS_UPDATE as u32,
        Pass::Duplicate => PASS_DUPLICATE as u32,
        _ => 0,
    };
    w[PREVIOUS_WORD] = matches!(pass, Pass::Previous) as u32;
    w[MASK_WORD] = m as u32;
    w[SLOTS_WORD] = rows.len() as u32;
    w[RESET_WORD] = reset as u32;
    w[TRAVEL_WORD] = travel_x.to_bits();
    w[TABLE_WORD..TABLE_WORD + p.0.len()].copy_from_slice(p.0);
    for (offset, pose) in [(POSE_WORD, rows), (REFERENCE_WORD, out)] {
        for (i, v) in pose.iter().flatten().enumerate() {
            w[offset + i] = v.to_bits();
        }
    }
    f.write_all(&w.into_iter().flat_map(u32::to_le_bytes).collect::<Vec<_>>()).unwrap();
}
fn main() {
    let limits = Limits { gap: 0.1, jump: 1.0 };
    driven_fixtures(limits);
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
                    record(
                        &mut f,
                        (p.words(), p.state_words()),
                        now,
                        bits,
                        travel as f32,
                        which,
                        &rows,
                        &out,
                        k == 0 && which == Frame::Current,
                    );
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
                record(
                    &mut f,
                    (p.words(), p.state_words()),
                    now,
                    0,
                    0.,
                    which,
                    &rows,
                    &out,
                    k == 0 && which == Frame::Current,
                );
            }
            prev = input;
        }
    }
    replay::write_layout();
}

fn driven_fixtures(limits: Limits) {
    kernels::write_variants();
    for (kernel, name) in kernels::UPDATES {
        driven_case(limits, name, kernel);
    }
}
fn driven_case(limits: Limits, name: &str, kernel: Kernel) {
    use soft::driven::*;
    let mut file = File::create(format!("{name}.bin")).unwrap();
    let axis = Axis { slot: 1, bind: [0., 1., 0.] };
    let primary = Direction {
        reference: 0,
        first: axis,
        second: Some(Axis { slot: 2, bind: [1., 0., 0.] }),
        activation: Some(Activation { low: 0.1, high: 3., seconds: 0.1 }),
        lag_seconds: Some(0.06),
    };
    let mut drivers = [
        primary,
        Direction { first: Axis { bind: [1., 0., 0.], ..axis }, ..primary },
        Direction { reference: 0, first: axis, second: None, activation: None, lag_seconds: None },
    ];
    let bone =
        soft::Bone { slot: 3, joint: [0.02, 0., 0.], tip: [0., 0.12, 0.], spring: None, after: None, adds: None };
    let mut bones = [
        soft::Bone { spring: Some(Preset::Soft.spring(soft::SpringResponse::Directional)), ..bone },
        soft::Bone { slot: 4, after: Some(0), ..bone },
        soft::Bone { slot: 5, adds: Some(6), ..bone },
        soft::Bone { slot: 7, after: Some(1), ..bone },
        soft::Bone { slot: 8, spring: Some(Preset::Soft.spring(soft::SpringResponse::Classic)), ..bone },
        soft::Bone { slot: 9, ..bone },
    ];
    let m = [[0.13, 0.04, 0.], [-0.09, 0., 0.05], [0., 0.01, 0.05]];
    let maps = [m, [[0.02, 0., 0.], [0.12, 0.1, 0.], [0., 0., 0.05]]];
    let map = Map { pose: &maps, lag: &maps, limit: [0.08; 3] };
    let scale = Scale { basis: [[0.6, -0.8, 0.], [0.8, 0.6, 0.], [0., 0., 1.]], map };
    let mut targets = [
        Target { bone: 0, driver: Driver::Direction(0), translation: Some(map), scale: Some(scale) },
        Target {
            bone: 1,
            driver: Driver::Direction(2),
            translation: Some(Map { pose: &[m], lag: &[], limit: [0.02; 3] }),
            scale: None,
        },
        Target { bone: 2, driver: Driver::Direction(0), translation: None, scale: Some(scale) },
        Target { bone: 4, driver: Driver::Direction(0), translation: None, scale: Some(scale) },
        Target { bone: 5, driver: Driver::Direction(1), translation: Some(Map { pose: &[], ..map }), scale: None },
    ];
    if kernel != Kernel::General {
        for b in &mut bones {
            b.after = None;
            if kernel == Kernel::Springless {
                b.spring = None;
            }
        }
    }
    if matches!(kernel, Kernel::Independent | Kernel::Springless) {
        // With one axis, matrix two is lag. With two axes, it is the second direction.
        drivers[2].lag_seconds = primary.lag_seconds;
        let single = Map { pose: &maps[..1], lag: &maps[1..], limit: [0.02; 3] };
        targets[1].translation = Some(single);
        targets[1].scale = Some(Scale { map: Map { pose: &[], ..single }, ..scale });
        // Share only the scale channel across adjacent bound targets.
        targets[3].translation = Some(Map { lag: &[], ..map });
    }
    if kernel == Kernel::Matched {
        // Exercise matching maps with a nonidentity scale basis.
        for t in &mut targets {
            let channel = match t.driver {
                Driver::Direction(2) => t.translation.unwrap(),
                Driver::Direction(1) => Map { pose: &[], ..map },
                _ => map,
            };
            t.translation = Some(channel);
            t.scale = Some(Scale { map: channel, ..scale });
        }
    }
    // Use all three translations as well as the linear rows. Slot 1 collapses at frame 31.
    let bend = Bend {
        points: [
            Point { slot: 1, bind: [1., 0., 0.] },
            Point { slot: 0, bind: [0.; 3] },
            Point { slot: 2, bind: [0., 1., 0.] },
        ],
        onset_radians: 1.6,
    };
    let gain = [Bend::coefficients([0.03, -0.05, 0.07])];
    let slide = Map { pose: &gain, lag: &[], limit: [0.02; 3] };
    let build = |directions: &[Direction], bends: &[Bend], targets: &[Target<'_>]| {
        Driven::new(Config { bones: &bones, limits, directions, bends, targets }).unwrap()
    };
    let directions = build(&drivers, &[], &targets);
    // Replace the single-axis source in a second replay. Keep the same target slots.
    targets[1] = Target {
        bone: 1,
        driver: Driver::Bend(0),
        translation: Some(slide),
        scale: Some(Scale {
            map: if kernel == Kernel::Matched { slide } else { Map { limit: [0.1; 3], ..slide } },
            ..scale
        }),
    };
    let mixed = build(&drivers[..2], &[bend], &targets);
    let bends = [1.2, 1.4, 1.6].map(|onset_radians| Bend { onset_radians, ..bend });
    // Exercise both maps separately and reuse a bend across several targets.
    for t in &mut targets {
        t.driver = match t.driver {
            Driver::Direction(i) => Driver::Bend(i),
            Driver::Bend(_) => Driver::Bend(2),
        };
        t.translation = t.translation.map(|_| slide);
        if let Some(scale) = &mut t.scale {
            scale.map = if kernel == Kernel::Matched { slide } else { Map { limit: [0.1; 3], ..slide } };
        }
    }
    let scalar = build(&[], &bends, &targets);
    let mut bend_file = File::create(format!("bend_{name}.bin")).unwrap();
    for (def, is_bend) in [(directions, false), (mixed, false), (scalar, true)] {
        let file = if is_bend { &mut bend_file } else { &mut file };
        let def = def.with_influence(&[0.75, 1., 1., 0., 0.6, 1.]).unwrap();
        let packed = def.prepare_gpu().unwrap();
        assert_eq!(packed.kernel(), kernel);
        assert_eq!(packed.bend_only(), is_bend);
        const SLOTS: usize = 10;
        const ALL: u64 = (1 << SLOTS) - 1;
        const UNEVEN_US: [u64; 4] = [8_000, 20_000, 16_000, 11_000];
        // Rate zero exercises uneven steps. Start 100 ms before the u32 clock wraps.
        for rate in [30u64, 60, 120, 144, 0] {
            let mut state = def.create_state();
            let mut previous = [row(Affine::IDENTITY); SLOTS];
            let mut bits = ALL;
            let mut us = (1u64 << 32) - 100_000;
            for i in 0..120 {
                us += 1_000_000u64.checked_div(rate).unwrap_or(UNEVEN_US[i % UNEVEN_US.len()]);
                if i == 86 {
                    us += 200_000; // Force a gap reset after the singular inputs.
                }
                let now = Timestamp::from_micros(us);
                let mut input = [row(Affine::IDENTITY); SLOTS];
                // Jump at 51, collapse reference and target at 66 and 74, stop at 96.
                let angle = (i.min(96) as f64 * 0.12).sin() * 0.45;
                let (s, c) = angle.sin_cos();
                input[1] = row(Affine { m: [[c, -s, 0.], [s, c, 0.], [0., 0., 1.]], t: [0.; 3] });
                input[2][8] = s as f32;
                input[2][3] = 0.2 * s as f32;
                input[0][7] = if i == 31 { 0. } else { 0.1 * c as f32 };
                input[3][0] = -1.3;
                input[3][5] = 0.8;
                input[3][3] = (angle * 0.11) as f32 + if i >= 51 { 2. } else { 0. };
                input[8][7] = angle as f32 * 0.18;
                // Only the second driver's X direction collapses. The shared Y input stays valid.
                if i == 31 {
                    input[1][0] = 0.;
                    input[1][4] = 0.;
                }
                if i == 66 {
                    input[0][0] = 0.;
                }
                if i == 74 {
                    input[5][0] = 0.;
                }
                let mask = match i {
                    14 | 26 | 27 => ALL & !(1 << 1), // first axis
                    38 => ALL & !(1 << 3),           // spring target
                    40 => ALL & !(1 << 2),           // second axis
                    _ => ALL,
                };
                // Read the last pose both before and after the next step. A common
                // origin shift must preserve additive deltas and parent inheritance.
                let repeat = matches!(i, 22 | 54 | 90); // steady, after jump, after gap
                let table = (packed.words(), packed.state_words());
                if repeat {
                    let mut out = previous;
                    def.evaluate(&state, &mut out, Frame::Current).unwrap();
                    record(file, table, now, bits, 0., Pass::Previous, &previous, &out, false);
                }
                let mut current = mask;
                for pass in 0..=usize::from(matches!(i, 14 | 38 | 40)) {
                    if pass == 1 {
                        // Complete a driver or parent while its previously accepted
                        // target and a dependent are absent. Next frame reads both.
                        current = if i == 40 { ALL } else { ALL & !(1 << 4) & !(1 << 7) };
                    }
                    def.step(&mut state, Pose::new(&input).with_mask(&[current]), now).unwrap();
                    for (frame, rows, available) in
                        [(Frame::Current, input, current), (Frame::Previous, previous, bits)]
                    {
                        let mut out = rows;
                        def.evaluate(&state, &mut out, frame).unwrap();
                        if frame == Frame::Current && pass == 1 && i != 40 {
                            for slot in [4, 7] {
                                out[slot] = rows[slot];
                            }
                        }
                        record(
                            file,
                            (packed.words(), packed.state_words()),
                            now,
                            available,
                            0.,
                            frame,
                            &rows,
                            &out,
                            i == 0 && frame == Frame::Current,
                        );
                    }
                }
                if repeat {
                    let mut out = input;
                    def.evaluate(&state, &mut out, Frame::Current).unwrap();
                    record(file, table, now, current, 0., Pass::Current, &input, &out, false);
                    for r in &mut previous {
                        r[3] += 5.;
                    }
                    out = previous;
                    def.evaluate(&state, &mut out, Frame::Previous).unwrap();
                    record(file, table, now, bits, 0., Pass::Previous, &previous, &out, false);
                }
                previous = input;
                bits = mask | current;
            }
        }
    }
    if matches!(kernel, Kernel::General | Kernel::Springless) {
        additive_regressions(&mut file, limits, kernel);
    }
}

// One additive target plus an optional dependent. Large origins expose
// loss of local offsets. A duplicate with fewer rows must preserve history.
fn additive_regressions(file: &mut File, limits: Limits, kernel: Kernel) {
    use soft::driven::*;
    let root = soft::Bone { slot: 2, joint: [0.; 3], tip: [0., 0.1, 0.], adds: Some(3), after: None, spring: None };
    let child = soft::Bone { slot: 4, adds: Some(5), after: (kernel == Kernel::General).then_some(0), ..root };
    let driver = Direction {
        reference: 0,
        first: Axis { slot: 1, bind: [0., 1., 0.] },
        second: None,
        activation: None,
        lag_seconds: None,
    };
    let map = Map { pose: &[[[0.001, 0., 0.], [0.; 3], [0.; 3]]], lag: &[], limit: [0.01; 3] };
    let target = Target { bone: 0, driver: Driver::Direction(0), translation: Some(map), scale: None };
    let config = Config { bones: &[root, child], limits, directions: &[driver], bends: &[], targets: &[target] };
    let def = Driven::new(config).unwrap();
    let packed = def.prepare_gpu().unwrap();
    assert_eq!(packed.kernel(), kernel);
    let table = (packed.words(), packed.state_words());
    let mut rows = [row(Affine::IDENTITY); 6];
    rows[1] = row(Affine { m: [[0., 1., 0.], [-1., 0., 0.], [0., 0., 1.]], ..Affine::IDENTITY });
    let all = (1 << rows.len()) - 1;
    let first = Timestamp::from_micros(16000);
    for origin in [0., 1024., 16384., 32768.] {
        rows[2][3] = origin;
        rows[4][3] = origin;
        let mut state = def.create_state();
        def.step(&mut state, Pose::new(&rows), first).unwrap();
        let mut out = rows;
        def.evaluate(&state, &mut out, Frame::Current).unwrap();
        record(file, table, first, all, 0., Pass::Step, &rows, &out, true);
    }
    rows[2][3] = 0.;
    rows[4][3] = 0.;
    let mut state = def.create_state();
    let next = Timestamp::from_micros(32000);
    let sources_only = 0b11;
    for (time, mask, reset) in [(first, all, true), (first, sources_only, false), (next, all, false)] {
        def.step(&mut state, Pose::new(&rows).with_mask(&[mask]), time).unwrap();
        let mut out = rows;
        def.evaluate(&state, &mut out, Frame::Current).unwrap();
        if mask == sources_only {
            // Unavailable targets emit zero additive rows for this dispatch only.
            out[3] = [0.; 12];
            out[5] = [0.; 12];
        }
        let pass = if mask == sources_only { Pass::Duplicate } else { Pass::Step };
        record(file, table, time, mask, 0., pass, &rows, &out, reset);
    }
    let mut out = rows;
    def.evaluate(&state, &mut out, Frame::Previous).unwrap();
    record(file, table, next, all, 0., Pass::Previous, &rows, &out, false);
    // An update without the target accepts no row for it. A wider read at the same
    // timestamp must leave that target alone, even though its driver is active.
    let mut state = def.create_state();
    let without_target = all & !(1 << root.slot);
    for (mask, pass) in [(without_target, Pass::Step), (all, Pass::Current)] {
        let reset = matches!(pass, Pass::Step);
        if reset {
            def.step(&mut state, Pose::new(&rows).with_mask(&[mask]), first).unwrap();
        }
        let mut out = rows;
        def.evaluate(&state, &mut out, Frame::Current).unwrap();
        record(file, table, first, mask, 0., pass, &rows, &out, reset);
    }
}
