// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use legato::cloth::{Cloth, Gravity, Hung, Swing};
use legato::collision::{Capsule, Collider, DrapeError};
use legato::gpu::{GpuError, cloth as table};
use legato::math::{Affine, norm, sub};
use legato::soft::{Bone, Soft, Spring, SpringResponse};
use legato::{Frame, Limits, Pose, Step, Timestamp, fit};

const LIMITS: Limits = Limits { gap: 0.1, jump: 1.0 };
const ZERO: [f64; 3] = [0.0; 3];

fn segment(slot: usize) -> Hung {
    Hung {
        slot,
        after: None,
        joint: [0.2, 0.0, 0.0],
        swing: Swing { stiff: 2.0, damp: 0.5, cone: 0.8, tip: Some([0.2, 0.0, -1.0]), ring: None },
    }
}

fn bone(slot: usize) -> Bone {
    let spring = Spring { response: SpringResponse::Directional, swing: 0.26, settle: 0.3, limit: 0.2, stretch: 0.0 };
    Bone { slot, after: None, joint: ZERO, tip: [0.0, -0.08, 0.0], spring: Some(spring), adds: None }
}

#[test]
fn the_shared_clock_distinguishes_a_wrap_from_a_rewind_or_a_full_cycle() {
    let springs =
        Soft::new(legato::soft::Config { bones: &[bone(0)], limits: Limits { gap: 0.1, jump: 1.0 } }).unwrap();
    let cloth = Cloth::new(legato::cloth::Config {
        bones: &[segment(0)],
        capsules: vec![],
        gravity: ZERO.into(),
        limits: LIMITS,
    })
    .unwrap();
    let (mut spring_state, mut cloth_state) = (springs.create_state(), cloth.create_state());
    let pose = [Affine::IDENTITY];
    let cycle = 1u64 << 32;
    for (us, s, c) in [
        (cycle - 8_000, Step::New, Step::New),
        (cycle + 8_000, Step::Advanced, Step::Advanced),
        (cycle + 8_000, Step::Unchanged, Step::Unchanged),
        (cycle - 8_000, Step::Unchanged, Step::Unchanged),
        (2 * cycle + 8_000, Step::Gap, Step::Gap),
        (2 * cycle + 8_001, Step::Advanced, Step::Advanced),
    ] {
        let t = Timestamp::from_micros(us);
        assert_eq!(springs.step(&mut spring_state, Pose::new(&pose), t).unwrap(), s);
        assert_eq!(cloth.step(&mut cloth_state, Pose::new(&pose), t).unwrap(), c);
    }
    assert_eq!(Timestamp::from_micros(cycle + 42).wrapping_micros(), 42);
}

#[test]
fn clock_conversion_is_checked_and_subtraction_precedes_float_conversion() {
    use std::time::Duration;
    // Do not round to nanoseconds before rounding to microseconds.
    for (us, expected) in [(0.4996, 0), (0.5, 1), (1.4996, 1), (16_666.499_6, 16_666), (16_666.500_1, 16_667)] {
        assert_eq!(Timestamp::from_seconds(us * 1e-6), Some(Timestamp::from_micros(expected)));
    }
    assert_eq!(Timestamp::from_seconds(u64::MAX as f64 / 1e6), None);
    assert_eq!(Timestamp::from_seconds(-1e-12), None);
    assert_eq!(Timestamp::from_seconds(1.0 / 60.0).unwrap().as_micros(), 16_667);
    assert_eq!(Timestamp::from_duration(Duration::from_nanos(1_500)), Some(Timestamp::from_micros(2)));
    assert_eq!(Timestamp::from_duration(Duration::MAX), None);
    for value in [-1.0, f64::NAN, f64::INFINITY, f64::MAX] {
        assert_eq!(Timestamp::from_seconds(value), None);
    }
    let cloth = Cloth::new(legato::cloth::Config {
        bones: &[segment(0)],
        capsules: vec![],
        gravity: ZERO.into(),
        limits: LIMITS,
    })
    .unwrap();
    let mut state = cloth.create_state();
    for (us, expected) in [(u64::MAX - 1, Step::New), (u64::MAX, Step::Advanced)] {
        assert_eq!(
            cloth.step(&mut state, Pose::new(&[Affine::IDENTITY]), Timestamp::from_micros(us)).unwrap(),
            expected
        );
    }
}

#[test]
fn cpu_springs_propagate_a_parent_across_the_workgroup_boundary() {
    let mut bones: Vec<_> = (0..65).map(bone).collect();
    for b in &mut bones[1..] {
        b.after = Some(b.slot - 1);
        b.spring = None;
    }
    let set = Soft::new(legato::soft::Config { bones: &bones, limits: Limits { gap: 0.1, jump: 1.0 } }).unwrap();
    assert_eq!(set.prepare_gpu(), Err(GpuError::Bones));
    let mut state = set.create_state();
    let mut input = vec![Affine::IDENTITY; bones.len()];
    for (us, z) in [(0, 0.0), (16_667, 0.01), (33_333, 0.01)] {
        input[0].t[2] = z;
        set.step(&mut state, Pose::new(&[]).with_rows(&input), Timestamp::from_micros(us)).unwrap();
    }
    let mut a = input.clone();
    set.evaluate(&state, &mut a, Frame::Current).unwrap();
    assert_ne!(a[64], Affine::IDENTITY);
    let mut b = input.clone();
    let mut workspace = set.create_workspace();
    set.evaluate_with_workspace(&state, &mut b, Frame::Current, &mut workspace).unwrap();
    assert_eq!(a, b);
    set.step(&mut state, Pose::new(&input).with_mask(&[!1u64, 1]), Timestamp::from_micros(50_000)).unwrap();
    set.evaluate(&state, &mut input, Frame::Current).unwrap();
    assert_eq!(input[64], Affine::IDENTITY);
}

#[test]
fn a_long_cpu_chain_stays_connected_and_never_produces_a_partial_gpu_table() {
    let n = 150;
    let bones: Vec<_> = (0..n)
        .map(|i: usize| {
            let mut b = segment(i);
            b.after = i.checked_sub(1);
            b.joint = [0.0, 0.0, -(i as f64)];
            b.swing.tip = (i + 1 == n).then_some([0.0, 0.0, -(n as f64)]);
            b
        })
        .collect();
    let cloth =
        Cloth::new(legato::cloth::Config { bones: &bones, capsules: vec![], gravity: ZERO.into(), limits: LIMITS })
            .unwrap();
    assert_eq!(cloth.prepare_gpu(), Err(GpuError::Bones));
    let mut state = cloth.create_state();
    let mut pose = vec![Affine::IDENTITY; n];
    cloth.step(&mut state, Pose::new(&pose), Timestamp::default()).unwrap();
    pose.fill(Affine { t: [0.01, 0.0, 0.0], ..Affine::IDENTITY });
    assert_eq!(
        cloth.step(&mut state, Pose::new(&pose), Timestamp::from_seconds(0.01).unwrap()).unwrap(),
        Step::Advanced
    );
    cloth.evaluate(&state, &mut pose, Frame::Current).unwrap();
    for i in 1..n {
        let p = bones[i].joint;
        assert!(norm(sub(pose[i].apply(p), pose[i - 1].apply(p))) < 1e-8);
    }
}

#[test]
fn reserved_or_wide_slots_never_alias_a_smaller_gpu_slot() {
    let mut ids = vec![u32::MAX as usize];
    if let Some(wide) = (u32::MAX as usize).checked_add(1) {
        ids.push(wide);
    }
    for id in ids {
        for b in [bone(id), Bone { adds: Some(id), ..bone(0) }] {
            let springs = Soft::new(legato::soft::Config { bones: &[b], limits: LIMITS }).unwrap();
            assert_eq!(springs.prepare_gpu(), Err(GpuError::Slot(id)));
        }
        let capsule = Capsule { slot: id, from: ZERO, to: [0.0, 1.0, 0.0], radius: 0.1 };
        for cloth in [
            Cloth::new(legato::cloth::Config {
                bones: &[segment(id)],
                capsules: vec![],
                gravity: ZERO.into(),
                limits: LIMITS,
            })
            .unwrap(),
            Cloth::new(legato::cloth::Config {
                bones: &[segment(0)],
                capsules: vec![capsule],
                gravity: ZERO.into(),
                limits: LIMITS,
            })
            .unwrap(),
        ] {
            assert_eq!(cloth.prepare_gpu(), Err(GpuError::Slot(id)));
        }
    }
    let valid = Cloth::new(legato::cloth::Config {
        bones: &[segment((u32::MAX - 1) as usize)],
        capsules: vec![],
        gravity: ZERO.into(),
        limits: LIMITS,
    })
    .unwrap();
    assert!(table::holds(valid.prepare_gpu().unwrap().words(), u32::MAX));
}

#[test]
fn fitting_refuses_invalid_geometry_before_indexing_the_last_joint() {
    let point = fit::Seen { dominant: Some(0), on_chain: true, at: [0.0, -1.0, 0.0] };
    assert!(fit::fit(&[], &[0], &[point], ZERO).is_none());
    assert!(fit::fit(&[ZERO], &[], &[point], ZERO).is_none());
    assert!(fit::fit(&[ZERO], &[0, 1], &[point], ZERO).is_none());
    assert!(fit::fit(&[ZERO, ZERO], &[0, 1], &[point], ZERO).is_none());
    assert!(fit::fit(&[ZERO, point.at], &[0, 0], &[point], ZERO).is_none());
    assert!(fit::fit(&[ZERO], &[0], &[fit::Seen { at: [f64::NAN; 3], ..point }], ZERO).is_none());
}

#[test]
fn zero_gravity_uses_the_same_configured_direction_for_fitting_and_gpu_packing() {
    assert!(Gravity::with_down(ZERO, ZERO).is_none());
    assert!(Gravity::with_down(ZERO, [f64::NAN; 3]).is_none());
    let gravity = Gravity::with_down(ZERO, [0.0, -3.0, 0.0]).unwrap();
    let point = fit::Seen { dominant: Some(0), on_chain: true, at: [0.0, -1.0, 0.0] };
    let fitted = fit::fit(&[ZERO], &[0], &[point], gravity).unwrap();
    assert_eq!(fitted.tip, point.at);
    let cloth =
        Cloth::new(legato::cloth::Config { bones: &[segment(0)], capsules: vec![], gravity, limits: LIMITS }).unwrap();
    let mut words = cloth.prepare_gpu().unwrap().words().to_vec();
    let at = table::CLOTH_DOWN as usize;
    assert_eq!(std::array::from_fn::<_, 3, _>(|i| f32::from_bits(words[at + i])), [0.0, -1.0, 0.0]);
    assert!(table::holds(&words, 1));
    words[at + 1] = 0;
    assert!(!table::holds(&words, 1));
}

fn collider(slot: usize, n: usize) -> Collider {
    Collider {
        slots: (slot..slot + n).collect(),
        at: (0..=n).map(|i| [0.0, 0.0, -2.0 * i as f64 / n as f64]).collect(),
        radii: vec![0.18; 2 * n + 1],
    }
}

#[test]
fn failed_drape_edits_are_atomic_and_dispatch_requires_the_complete_model() {
    let cloth = Cloth::new(legato::cloth::Config {
        bones: &[segment(0)],
        capsules: vec![],
        gravity: ZERO.into(),
        limits: LIMITS,
    })
    .unwrap();
    let one = collider(1, 1);
    assert_eq!(cloth.clone().with_drape(&[], &[0]).unwrap_err(), DrapeError::Empty);
    assert_eq!(cloth.clone().with_drape(std::slice::from_ref(&one), &[7]).unwrap_err(), DrapeError::InvalidRoot(7));
    let laid = cloth.clone().with_drape(std::slice::from_ref(&one), &[0]).unwrap();
    assert!(laid.has_drape());
    assert_eq!(laid.prepare_gpu(), Err(GpuError::Drape));
    assert!(cloth.prepare_gpu().is_ok());
    let mut bad = one.clone();
    bad.radii.pop();
    assert_eq!(laid.clone().with_drape(&[bad], &[0]).unwrap_err(), DrapeError::InvalidCollider(0));
    let mut far = one;
    for joint in &mut far.at {
        joint[2] += 10.0;
    }
    assert_eq!(laid.clone().with_drape(&[far], &[0]).unwrap_err(), DrapeError::NoContacts);
    assert!(laid.has_drape());
}

#[test]
fn a_third_collider_moves_cloth_across_a_four_lane_boundary() {
    let cloth = Cloth::new(legato::cloth::Config {
        bones: &[segment(0)],
        capsules: vec![],
        gravity: ZERO.into(),
        limits: LIMITS,
    })
    .unwrap();
    let cloth = cloth.with_drape(&[collider(1, 1), collider(2, 1), collider(3, 4)], &[0]).unwrap();
    let mut state = cloth.create_state();
    let mut palette = [Affine::IDENTITY; 7];
    for pose in &mut palette[3..] {
        pose.t[0] = 0.1;
    }
    assert_eq!(cloth.step(&mut state, Pose::new(&palette), Timestamp::default()).unwrap(), Step::New);
    cloth.evaluate(&state, &mut palette, Frame::Current).unwrap();
    let tip = segment(0).swing.tip.unwrap();
    let moved = palette[0].apply(tip);
    assert!(moved[0] > tip[0] + 0.01 && norm(moved).is_finite());
}

#[test]
fn rotated_axes_and_centimetres_preserve_the_same_tip_trajectory() {
    let run = |factor: f64, rotate: bool| {
        let map = |[x, y, z]: [f64; 3]| {
            let v = if rotate { [x, z, -y] } else { [x, y, z] };
            v.map(|c| c * factor)
        };
        let mut b = segment(0);
        b.joint = map(b.joint);
        let tip = map(b.swing.tip.unwrap());
        b.swing.tip = Some(tip);
        let gravity = map([0.0, 0.0, -9.80665]);
        let cloth = Cloth::new(legato::cloth::Config {
            bones: &[b],
            capsules: vec![],
            gravity: gravity.into(),
            limits: Limits { jump: factor, ..LIMITS },
        })
        .unwrap();
        let mut state = cloth.create_state();
        (0..60)
            .map(|i| {
                let t = f64::from(i) / 60.0;
                let mut pose = [Affine { t: map([t.min(0.25), 0.0, 0.0]), ..Affine::IDENTITY }];
                cloth.step(&mut state, Pose::new(&pose), Timestamp::from_seconds(t).unwrap()).unwrap();
                cloth.evaluate(&state, &mut pose, Frame::Current).unwrap();
                let [x, y, z] = pose[0].apply(tip).map(|c| c / factor);
                if rotate { [x, -z, y] } else { [x, y, z] }
            })
            .collect::<Vec<_>>()
    };
    for (a, b) in run(1.0, false).into_iter().zip(run(100.0, true)) {
        assert!(norm(sub(a, b)) < 1e-8);
    }
}

#[test]
fn a_link_entirely_in_the_second_batch_contributes_even_with_four_idle_links() {
    let cloth = Cloth::new(legato::cloth::Config {
        bones: &[segment(0)],
        capsules: vec![],
        gravity: ZERO.into(),
        limits: LIMITS,
    })
    .unwrap();
    let colliders: Vec<_> = (1..=5).map(|slot| collider(slot, 1)).collect();
    let cloth = cloth.with_drape(&colliders, &[0]).unwrap();
    let mut state = cloth.create_state();
    let mut pose = [Affine::IDENTITY; 6];
    pose[5].t[0] = 0.1;
    cloth.step(&mut state, Pose::new(&pose), Timestamp::default()).unwrap();
    cloth.evaluate(&state, &mut pose, Frame::Current).unwrap();
    assert!(pose[0].apply([0.2, 0.0, -1.0])[0] > 0.21);
}

#[test]
fn disabled_and_stale_colliders_need_no_palette_entries() {
    let base = Cloth::new(legato::cloth::Config {
        bones: &[segment(0)],
        capsules: vec![],
        gravity: ZERO.into(),
        limits: LIMITS,
    })
    .unwrap();
    let def = base.with_drape(&[collider(1, 1), collider(2, 4)], &[0]).unwrap();
    assert_eq!(def.input_slots().collect::<Vec<_>>(), [0, 1, 2, 3, 4, 5]);
    assert_eq!(def.required_slots(), Some(6));
    let mut state = def.create_state();
    let mut palette = [Affine::IDENTITY; 6];
    for entry in &mut palette[2..] {
        entry.t[0] = 0.1;
    }
    let t = Timestamp::from_micros;
    let tip = segment(0).swing.tip.unwrap();
    let show = |s: &legato::cloth::State| {
        let mut out = [Affine::IDENTITY];
        def.evaluate(s, &mut out, Frame::Current).unwrap();
        out[0].apply(tip)
    };
    def.step(&mut state, Pose::new(&palette).with_active_colliders(&[2]), t(0)).unwrap();
    assert!(show(&state)[0] > tip[0] + 0.01);
    let short = Pose::new(&palette[..2]);
    assert_eq!(def.step(&mut state, short, t(1)), Err(legato::FrameError::MissingSlot(2)));
    def.step(&mut state, short.with_active_colliders(&[1]), t(1)).unwrap();
    assert!(norm(sub(show(&state), tip)) < 1e-8);
    def.step(&mut state, Pose::new(&palette[..1]).with_active_colliders(&[]), t(2)).unwrap();
    state.set_drapes(false);
    def.step(&mut state, Pose::new(&[]).with_rows(&palette[..1]), t(3)).unwrap();
    state.set_drapes(true);
    def.step(&mut state, Pose::new(&palette), t(4)).unwrap();
    assert!(show(&state)[0] > tip[0] + 0.01);
}

#[test]
fn scaled_chains_keep_their_joints_and_animated_lengths() {
    let joint = [0.0, 0.0, -1.0];
    let end = [0.0, 0.0, -2.0];
    let mut bones = [segment(0), segment(1)];
    bones[0].joint = ZERO;
    bones[0].swing.tip = None;
    bones[1].joint = joint;
    bones[1].after = Some(0);
    bones[1].swing.tip = Some(end);
    let def =
        Cloth::new(legato::cloth::Config { bones: &bones, capsules: vec![], gravity: ZERO.into(), limits: LIMITS })
            .unwrap();
    for (scale, ratio) in [(0.5, 1.0), (1.2, 1.0), (2.0, 0.8)] {
        let mut state = def.create_state();
        let mut previous = None;
        for (frame, x) in [0.0, 0.0, 0.1, 0.1].into_iter().enumerate() {
            let mut rows = [Affine::scaled(scale, ZERO); 2];
            rows[1].m[2][2] *= ratio;
            rows[1].t[2] = scale * (ratio - 1.0);
            for row in &mut rows {
                row.t[0] = x;
            }
            def.step(&mut state, Pose::new(&rows), Timestamp::from_micros(frame as u64 * 16_667)).unwrap();
            let check = |mut out: [Affine; 2], sample| {
                def.evaluate(&state, &mut out, sample).unwrap();
                assert!(norm(sub(out[0].apply(joint), out[1].apply(joint))) < 1e-8);
                assert!((norm(sub(out[1].apply(end), out[1].apply(joint))) - scale * ratio).abs() < 1e-8);
            };
            check(rows, Frame::Current);
            if let Some(last) = previous {
                check(last, Frame::Previous);
            }
            previous = Some(rows);
        }
    }
}

#[test]
fn cloth_rejects_an_axis_lost_to_float_rounding() {
    let mut b = segment(0);
    b.joint = [1e6, 0.0, 0.0];
    b.swing.tip = Some([1e6 + 0.01, 0.0, 0.0]);
    let def = Cloth::new(legato::cloth::Config { bones: &[b], capsules: vec![], gravity: ZERO.into(), limits: LIMITS })
        .unwrap();
    assert_eq!(def.prepare_gpu(), Err(GpuError::Number));
}
