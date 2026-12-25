// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use legato::cloth::{Advanced, Capsule, Cloth, Collider, DrapeError, Gravity, Hung, Limits, Swing, fit, table};
use legato::linear::{Affine, norm, sub};
use legato::slot::Held;
use legato::soft::{Bone, PoseScratch, Soft, Spring, Stepped, Unsoft};
use legato::{GpuError, Timestamp};

const LIMITS: Limits = Limits { gap: 0.1, jump: 1.0 };
const ZERO: [f64; 3] = [0.0; 3];

fn segment(slot: usize) -> Hung {
    Hung {
        slot, after: None, joint: [0.2, 0.0, 0.0],
        swing: Swing { stiff: 2.0, damp: 0.5, cone: 0.8, tip: Some([0.2, 0.0, -1.0]), ring: None },
    }
}

fn bone(slot: u32) -> Bone {
    let spring = Spring { directional: true, swing: 0.26, settle: 0.3, limit: 0.2, stretch: 0.0 };
    Bone { slot, after: None, joint: ZERO, tip: [0.0, -0.08, 0.0], spring: Some(spring), adds: None }
}

#[test]
fn the_shared_clock_distinguishes_a_wrap_from_a_rewind_or_a_full_cycle() {
    let springs = Soft::new(&[bone(0)], 0.1, 1.0).unwrap();
    let cloth = Cloth::new(&[segment(0)], vec![], ZERO, LIMITS).unwrap();
    let (mut spring_state, mut cloth_state) = (springs.state(), cloth.state());
    let pose = [Affine::IDENTITY];
    let cycle = 1u64 << 32;
    for (us, s, c) in [
        (cycle - 8_000, Stepped::New, Advanced::New),
        (cycle + 8_000, Stepped::Swung, Advanced::Swung),
        (cycle + 8_000, Stepped::Still, Advanced::Still),
        (cycle - 8_000, Stepped::Still, Advanced::Still),
        (2 * cycle + 8_000, Stepped::Gap, Advanced::Gap),
        (2 * cycle + 8_001, Stepped::Swung, Advanced::Swung),
    ] {
        let t = Timestamp::from_micros(us);
        assert_eq!(springs.step_at(&pose, Held::Every, ZERO, &mut spring_state, t), s);
        assert_eq!(cloth.advance_at(&pose, None, &mut cloth_state, t), c);
    }
    assert_eq!(Timestamp::from_micros(cycle + 42).wrapping_micros(), 42);
    assert_eq!(springs.step(&pose, Held::Every, ZERO, &mut spring_state, 8_002), Stepped::Gap);
    assert_eq!(cloth.advance(&pose, None, &mut cloth_state, 1.0), Advanced::Gap);
}

#[test]
fn clock_conversion_is_checked_and_subtraction_precedes_float_conversion() {
    use std::time::Duration;
    assert_eq!(Timestamp::from_seconds(1.0 / 60.0).unwrap().as_micros(), 16_667);
    assert_eq!(Timestamp::from_duration(Duration::from_nanos(1_500)), Some(Timestamp::from_micros(2)));
    assert_eq!(Timestamp::from_duration(Duration::MAX), None);
    for value in [-1.0, f64::NAN, f64::INFINITY, f64::MAX] {
        assert_eq!(Timestamp::from_seconds(value), None);
    }
    let cloth = Cloth::new(&[segment(0)], vec![], ZERO, LIMITS).unwrap();
    let mut state = cloth.state();
    for (us, expected) in [(u64::MAX - 1, Advanced::New), (u64::MAX, Advanced::Swung)] {
        assert_eq!(cloth.advance_at(&[Affine::IDENTITY], None, &mut state, Timestamp::from_micros(us)), expected);
    }
}

#[test]
fn cpu_springs_propagate_a_parent_across_the_workgroup_boundary() {
    let mut bones: Vec<_> = (0..65).map(bone).collect();
    for b in &mut bones[1..] {
        b.after = Some(b.slot - 1);
        b.spring = None;
    }
    assert_eq!(Soft::new(&bones, 0.1, 1.0).unwrap_err(), Unsoft::Long);
    let set = Soft::new_cpu(&bones, 0.1, 1.0).unwrap();
    assert_eq!(set.try_table(), Err(GpuError::Bones));
    assert!(!set.on_gpu() && set.table().is_empty() && set.state_words() == 0);
    let mut state = set.state();
    let mut input = vec![Affine::IDENTITY; bones.len()];
    for (us, z) in [(0, 0.0), (16_667, 0.01), (33_333, 0.01)] {
        input[0].t[2] = z;
        set.step_rows_at(&input, Held::Every, ZERO, &mut state, Timestamp::from_micros(us));
    }
    let mut scratch = PoseScratch::default();
    let mut a = input.clone();
    set.pose_with_scratch(&mut a, Held::Every, &state, false, &mut scratch);
    assert_ne!(a[64], Affine::IDENTITY);
    let mut b = input.clone();
    set.pose(&mut b, Held::Every, &state, false);
    assert_eq!(a, b);
    set.pose_with_scratch(&mut input, Held::Bits(&[!1u64, 1]), &state, false, &mut scratch);
    assert_eq!(input[64], Affine::IDENTITY);
}

#[test]
fn a_long_cpu_chain_stays_connected_and_never_produces_a_partial_gpu_table() {
    let n = 150;
    let bones: Vec<_> = (0..n).map(|i: usize| {
        let mut b = segment(i);
        b.after = i.checked_sub(1);
        b.joint = [0.0, 0.0, -(i as f64)];
        b.swing.tip = (i + 1 == n).then_some([0.0, 0.0, -(n as f64)]);
        b
    }).collect();
    let cloth = Cloth::new_cpu(&bones, vec![], ZERO, LIMITS).unwrap();
    assert_eq!(cloth.try_table(), Err(GpuError::Bones));
    assert!(!cloth.on_gpu() && cloth.table().is_empty());
    let mut state = cloth.state();
    let mut pose = vec![Affine::IDENTITY; n];
    cloth.advance(&pose, None, &mut state, 0.0);
    pose.fill(Affine { t: [0.01, 0.0, 0.0], ..Affine::IDENTITY });
    assert_eq!(cloth.advance(&pose, None, &mut state, 0.01), Advanced::Swung);
    cloth.read(&mut pose, &state, false);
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
        let capsule = Capsule { slot: id, from: ZERO, to: [0.0, 1.0, 0.0], radius: 0.1 };
        for cloth in [
            Cloth::new(&[segment(id)], vec![], ZERO, LIMITS).unwrap(),
            Cloth::new(&[segment(0)], vec![capsule], ZERO, LIMITS).unwrap(),
        ] {
            assert_eq!(cloth.try_table(), Err(GpuError::Slot(id)));
            assert!(!cloth.on_gpu() && cloth.table().is_empty());
        }
    }
    let valid = Cloth::new(&[segment((u32::MAX - 1) as usize)], vec![], ZERO, LIMITS).unwrap();
    assert!(table::holds(&valid.try_table().unwrap(), u32::MAX));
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
    let cloth = Cloth::new(&[segment(0)], vec![], gravity, LIMITS).unwrap();
    let mut words = cloth.try_table().unwrap();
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
    let mut cloth = Cloth::new(&[segment(0)], vec![], ZERO, LIMITS).unwrap();
    let one = collider(1, 1);
    assert_eq!(cloth.try_drape(&[], &[0]), Err(DrapeError::Empty));
    assert_eq!(cloth.try_drape(std::slice::from_ref(&one), &[7]), Err(DrapeError::InvalidRoot(7)));
    cloth.try_drape(std::slice::from_ref(&one), &[0]).unwrap();
    assert!(cloth.has_drape());
    assert_eq!(cloth.try_table(), Err(GpuError::Drape));
    let mut bad = one.clone();
    bad.radii.pop();
    assert_eq!(cloth.try_drape(&[bad], &[0]), Err(DrapeError::InvalidCollider(0)));
    let mut far = one;
    for joint in &mut far.at {
        joint[2] += 10.0;
    }
    assert_eq!(cloth.try_drape(&[far], &[0]), Err(DrapeError::NoContacts));
    assert!(cloth.has_drape());
    cloth.clear_drape();
    assert!(cloth.on_gpu());
}

#[test]
fn a_third_collider_moves_cloth_across_a_four_lane_boundary() {
    let mut cloth = Cloth::new(&[segment(0)], vec![], ZERO, LIMITS).unwrap();
    cloth.try_drape(&[collider(1, 1), collider(2, 1), collider(3, 4)], &[0]).unwrap();
    let mut state = cloth.state();
    let mut palette = [Affine::IDENTITY; 7];
    for pose in &mut palette[3..] {
        pose.t[0] = 0.1;
    }
    assert_eq!(cloth.advance(&palette, None, &mut state, 0.0), Advanced::New);
    cloth.read(&mut palette, &state, false);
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
        let cloth = Cloth::new(&[b], vec![], gravity, Limits { jump: factor, ..LIMITS }).unwrap();
        let mut state = cloth.state();
        (0..60).map(|i| {
            let t = f64::from(i) / 60.0;
            let mut pose = [Affine { t: map([t.min(0.25), 0.0, 0.0]), ..Affine::IDENTITY }];
            cloth.advance_at(&pose, None, &mut state, Timestamp::from_seconds(t).unwrap());
            cloth.read(&mut pose, &state, false);
            let [x, y, z] = pose[0].apply(tip).map(|c| c / factor);
            if rotate { [x, -z, y] } else { [x, y, z] }
        }).collect::<Vec<_>>()
    };
    for (a, b) in run(1.0, false).into_iter().zip(run(100.0, true)) {
        assert!(norm(sub(a, b)) < 1e-8);
    }
}

#[test]
fn a_link_entirely_in_the_second_batch_contributes_even_with_four_idle_links() {
    let mut cloth = Cloth::new(&[segment(0)], vec![], ZERO, LIMITS).unwrap();
    let colliders: Vec<_> = (1..=5).map(|slot| collider(slot, 1)).collect();
    cloth.try_drape(&colliders, &[0]).unwrap();
    let mut state = cloth.state();
    let mut pose = [Affine::IDENTITY; 6];
    pose[5].t[0] = 0.1;
    cloth.advance(&pose, None, &mut state, 0.0);
    cloth.read(&mut pose, &state, false);
    assert!(pose[0].apply([0.2, 0.0, -1.0])[0] > 0.21);
}
