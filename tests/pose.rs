// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use legato::linear::{Affine, norm};
use legato::slot::{Held, Slot};
use legato::soft::{Bone, Soft, Spring, Stepped, NOTHING};

#[test]
fn two_instances_can_share_a_definition_without_sharing_motion() {
    let tip = [0.0, -0.08, 0.0];
    let spring = Spring { directional: true, swing: 0.26, settle: 0.3, limit: 0.2, stretch: 0.0 };
    let bone = Bone { joint: [0.0; 3], tip, slot: 0, after: None, spring: Some(spring), adds: Some(1) };
    let set = Soft::new(&[bone], 0.1, 1.0).unwrap();
    let (mut moving, mut still) = (set.state(), set.state());
    let rest = [Affine::IDENTITY; 2];
    let mut input = rest;
    for (time, height) in [(0, 0.02), (16_667, 0.01), (33_333, 0.0), (50_000, 0.0)] {
        input[0].t[2] = height;
        set.step(&input, Held::Every, [0.0; 3], &mut moving, time);
        set.step(&rest, Held::Every, [0.0; 3], &mut still, time);
    }
    let mut active = input;
    set.pose(&mut active, Held::Every, &moving, false);
    assert_eq!(active[0], input[0]);
    assert!(norm(active[1].apply(tip)) > 1e-5);
    let mut other = rest;
    set.pose(&mut other, Held::Every, &still, false);
    assert_eq!(other[1], NOTHING);
    assert_eq!(set.step(&input, Held::Every, [0.0; 3], &mut moving, 50_000), Stepped::Still);
}

#[test]
fn a_packed_palette_and_a_sparse_mask_need_no_renderer() {
    let pose = Affine { t: [1.0, 2.0, 3.0], ..Affine::IDENTITY };
    let packed = <[f32; 12] as Slot>::of(pose);
    assert_eq!(packed.affine(), pose);
    let held = Held::Bits(&[1, 2]);
    assert!(held.has(0) && held.has(65));
    assert!(!held.has(1) && !held.has(128));
}

#[test]
fn additive_slots_can_share_a_source_but_must_own_their_outputs() {
    use legato::soft::Unsoft;
    let a = Bone { joint: [0.0; 3], tip: [1.0, 0.0, 0.0], slot: 0, after: None, spring: None, adds: Some(1) };
    assert!(Soft::new(&[a, Bone { adds: Some(2), ..a }], 0.1, 1.0).is_ok());
    for slot in [0, 1, u32::MAX] {
        let b = Bone { adds: Some(slot), ..a };
        assert_eq!(Soft::new(&[a, b], 0.1, 1.0).unwrap_err(), Unsoft::Conflict { slot });
    }
}
