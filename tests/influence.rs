// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use legato::{
    Frame, Limits, Pose, Step, Timestamp, cloth,
    math::{Affine, norm, sub},
    presets::Preset,
    soft,
};

const LIMITS: Limits = Limits { gap: 0.1, jump: 1.0 };

fn strand() -> cloth::Cloth {
    let bones = [0, 1].map(|i| cloth::Hung {
        slot: i,
        after: i.checked_sub(1),
        joint: [0., 0., -0.1 * i as f64],
        swing: cloth::Swing { stiff: 2., damp: 0.4, cone: 0.6, tip: (i == 1).then_some([0., 0., -0.2]), ring: None },
    });
    cloth::Cloth::new(cloth::Config {
        bones: &bones,
        capsules: vec![],
        gravity: [0., 0., -9.81].into(),
        limits: LIMITS,
    })
    .unwrap()
}

fn spring(adds: Option<usize>) -> soft::Soft {
    let b = soft::Bone {
        slot: 0,
        after: None,
        joint: [0.; 3],
        tip: [0., 0., -0.1],
        spring: Some(Preset::Soft.spring(soft::SpringResponse::Classic)),
        adds,
    };
    soft::Soft::new(soft::Config { bones: &[b], limits: LIMITS }).unwrap()
}

#[test]
fn weight_validation_and_history_identity() {
    for w in [-0.1, 1.01, f32::NAN, f32::INFINITY] {
        assert!(spring(None).with_influence(&[w]).is_none());
        assert!(strand().with_influence(&[1., w]).is_none());
    }
    assert!(strand().with_influence(&[1.]).is_none());
    let c = strand();
    let state = c.create_state();
    let c = c.with_influence(&[0., 0.5]).unwrap();
    assert!(c.evaluate(&state, &mut [Affine::IDENTITY; 2], Frame::Current).is_err());
    let packed = c.prepare_gpu().unwrap();
    let mut words = packed.words().to_vec();
    use legato::gpu::cloth::*;
    assert!(holds(&words, 2));
    for invalid in [f32::NAN, 0.0] {
        words[(CLOTH_HEADER + BONE_INFLUENCE) as usize] = invalid.to_bits();
        assert!(!holds(&words, 2));
    }
}

#[test]
fn cloth_keeps_attachment_and_length_and_reads_the_previous_frame() {
    let joint = [0., 0., -0.1];
    let mut peaks = vec![];
    for w in [0., 0.25, 0.5, 0.75, 1.] {
        let c = strand().with_influence(&[0., w]).unwrap();
        let mut state = c.create_state();
        let mut last = [Affine::IDENTITY; 2];
        let mut peak: f64 = 0.;
        let mut previous = last;
        for i in 0..15 {
            let frame = [Affine { t: [i.min(6) as f64 * 0.01, 0., 0.], ..Affine::IDENTITY }; 2];
            let t = Timestamp::from_micros(i * 16667);
            c.step(&mut state, Pose::new(&frame), t).unwrap();
            assert_eq!(c.step(&mut state, Pose::new(&frame), t).unwrap(), Step::Unchanged);
            c.evaluate(&state, &mut previous, Frame::Previous).unwrap();
            assert_eq!(previous, last);
            previous = frame;
            last = frame;
            c.evaluate(&state, &mut last, Frame::Current).unwrap();
            assert_eq!(last[0], frame[0]);
            let p = last[1].apply(joint);
            assert!(norm(sub(last[0].apply(joint), p)) < 1e-10);
            let q = last[1].apply([0., 0., -0.2]);
            assert!((norm(sub(q, p)) - 0.1).abs() < 1e-10);
            peak = peak.max((q[0] - p[0]).abs());
            if w == 0. {
                assert_eq!(last, frame);
            }
        }
        peaks.push(peak);
    }
    assert!(peaks.windows(2).all(|p| p[0] < p[1]));
}

#[test]
fn root_travel_matches_world_motion_and_zero_adds_no_delta() {
    let t = [0., 0., -0.1];
    let mut peaks = Vec::new();
    for w in [0., 0.25, 0.5, 0.75, 1.] {
        let s = spring(None).with_influence(&[w]).unwrap();
        let d = spring(Some(1)).with_influence(&[w]).unwrap();
        let (mut a, mut b, mut delta) = (s.create_state(), s.create_state(), d.create_state());
        let mut previous = 0.;
        let mut peak: f64 = 0.;
        for i in 0..20 {
            let x = i.min(9) as f64 * 0.015;
            let now = Timestamp::from_micros(i * 16667);
            let world = Affine { t: [x, 0., 0.], ..Affine::IDENTITY };
            let mut first = [world];
            let mut other = [Affine::IDENTITY];
            let mut added = [world, Affine::IDENTITY];
            s.step(&mut a, Pose::new(&first), now).unwrap();
            s.step(&mut b, Pose::new(&other).with_travel([x - previous, 0., 0.]), now).unwrap();
            d.step(&mut delta, Pose::new(&added), now).unwrap();
            previous = x;
            s.evaluate(&a, &mut first, Frame::Current).unwrap();
            s.evaluate(&b, &mut other, Frame::Current).unwrap();
            d.evaluate(&delta, &mut added, Frame::Current).unwrap();
            let off = sub(first[0].apply(t), world.apply(t));
            assert!(norm(sub(off, sub(other[0].apply(t), t))) < 1e-10);
            assert!(norm(sub(off, added[1].apply(t))) < 1e-10);
            if w == 0. {
                assert_eq!(added[1], Affine { m: [[0.; 3]; 3], t: [0.; 3] });
            }
            peak = peak.max(norm(off));
        }
        peaks.push(peak);
    }
    assert!(peaks.windows(2).all(|p| p[0] < p[1]));
}

#[test]
fn travel_and_local_motion_share_one_jump_threshold() {
    let d = spring(None);
    let mut state = d.create_state();
    let mut step = |i, x, dx| {
        let input = [Affine { t: [x, 0., 0.], ..Affine::IDENTITY }];
        d.step(&mut state, Pose::new(&input).with_travel([dx, 0., 0.]), Timestamp::from_micros(i)).unwrap()
    };
    assert_eq!(step(0, 0., 0.), Step::New);
    assert_eq!(step(16667, 1.1, -0.2), Step::Advanced);
    assert_eq!(step(33334, 1.7, 0.6), Step::Jump);
    assert_eq!(step(50001, 1.7, 2.), Step::Jump);
}

#[test]
fn a_disabled_branch_preserves_unsprung_descendants_until_the_next_spring() {
    let bones = [0usize, 1, 2, 3].map(|i| soft::Bone {
        slot: i,
        after: i.checked_sub(1),
        joint: [10_000., 0., 0.],
        tip: [10_000., 0., -0.1],
        spring: (i % 2 == 0).then(|| Preset::Soft.spring(soft::SpringResponse::Classic)),
        adds: None,
    });
    let d = soft::Soft::new(soft::Config { bones: &bones, limits: LIMITS })
        .unwrap()
        .with_influence(&[0., 1., 1., 0.])
        .unwrap();
    let mut state = d.create_state();
    let mut out = [Affine::IDENTITY; 4];
    for i in 0..4 {
        let pose = [Affine { t: [0.01 * i.min(2) as f64, 0., 0.], ..Affine::IDENTITY }; 4];
        d.step(&mut state, Pose::new(&pose), Timestamp::from_micros(i * 16667)).unwrap();
        out = pose;
        d.evaluate(&state, &mut out, Frame::Current).unwrap();
        assert_eq!(out[..2], pose[..2]);
    }
    assert_ne!(out[2], out[1]);
    assert_eq!(out[3], out[2]);
}

#[test]
fn sampled_fade_reads_each_weight_from_its_own_frame_and_restarts_cold() {
    let mut tracks = [0., 0.25, 0.5, 0.75, 1.].map(|w| {
        let s = spring(None).with_influence(&[w]).unwrap();
        let state = s.create_state();
        (s, state)
    });
    let mut previous: usize = 0;
    let mut last = [Affine::IDENTITY];
    let mut old_input = last;
    for (i, selected) in [0, 1, 2, 3, 4, 3, 2, 1, 0, 0, 4].into_iter().enumerate() {
        let input = [Affine { t: [i.min(3) as f64 * 0.02, 0., 0.], ..Affine::IDENTITY }];
        let time = Timestamp::from_micros(i as u64 * 16667);
        for (s, state) in &mut tracks {
            if previous == 0 && selected > 0 {
                *state = s.create_state();
            }
            s.step(state, Pose::new(&input), time).unwrap();
        }
        if previous != 0 {
            let (s, state) = &tracks[previous];
            s.evaluate(state, &mut old_input, Frame::Previous).unwrap();
            assert_eq!(old_input, last);
        }
        let (s, state) = &tracks[selected];
        let mut repeated = input;
        last = input;
        s.evaluate(state, &mut last, Frame::Current).unwrap();
        s.evaluate(state, &mut repeated, Frame::Current).unwrap();
        assert_eq!(last, repeated);
        if selected == 0 || previous == 0 {
            assert_eq!(last, input);
        }
        if i == 4 {
            assert_ne!(last, input);
        }
        old_input = input;
        previous = selected;
    }
}
