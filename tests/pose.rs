// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use legato::math::{Affine, norm};
use legato::soft::{Bone, Soft, Spring, SpringResponse};
use legato::{Frame, Limits, Pose, Slot, Step, Timestamp};

#[test]
fn two_instances_can_share_a_definition_without_sharing_motion() {
    let tip = [0.0, -0.08, 0.0];
    let spring = Spring { response: SpringResponse::Directional, swing: 0.26, settle: 0.3, limit: 0.2, stretch: 0.0 };
    let bone = Bone { joint: [0.0; 3], tip, slot: 0, after: None, spring: Some(spring), adds: Some(1) };
    let set = Soft::new(legato::soft::Config { bones: &[bone], limits: Limits { gap: 0.1, jump: 1.0 } }).unwrap();
    let (mut moving, mut still) = (set.create_state(), set.create_state());
    let rest = [Affine::IDENTITY; 2];
    let mut input = rest;
    for (time, height) in [(0, 0.02), (16_667, 0.01), (33_333, 0.0), (50_000, 0.0)] {
        input[0].t[2] = height;
        set.step(&mut moving, Pose::new(&input), Timestamp::from_micros(time)).unwrap();
        set.step(&mut still, Pose::new(&rest), Timestamp::from_micros(time)).unwrap();
    }
    let mut active = input;
    set.evaluate(&moving, &mut active, Frame::Current).unwrap();
    assert_eq!(active[0], input[0]);
    assert!(norm(active[1].apply(tip)) > 1e-5);
    let mut other = rest;
    set.evaluate(&still, &mut other, Frame::Current).unwrap();
    assert_eq!(other[1].rows(), [[0.0; 4]; 3]);
    assert_eq!(set.step(&mut moving, Pose::new(&input), Timestamp::from_micros(50_000)).unwrap(), Step::Unchanged);
}

#[test]
fn a_packed_palette_and_a_sparse_mask_need_no_renderer() {
    let pose = Affine { t: [1.0, 2.0, 3.0], ..Affine::IDENTITY };
    let packed = <[f32; 12] as Slot>::of(pose);
    assert_eq!(packed.affine(), pose);
    let bone = Bone { joint: [0.0; 3], tip: [1.0, 0.0, 0.0], slot: 65, after: None, spring: None, adds: Some(66) };
    let set = Soft::new(legato::soft::Config { bones: &[bone], limits: Limits { gap: 0.1, jump: 1.0 } }).unwrap();
    let mut state = set.create_state();
    let mut rows = [packed; 67];
    set.step(&mut state, Pose::new(&rows).with_mask(&[1, 0]), Timestamp::default()).unwrap();
    set.evaluate(&state, &mut rows, Frame::Current).unwrap();
    assert_eq!(rows[66], [0.0; 12]);
}

#[test]
fn additive_slots_can_share_a_source_but_must_own_their_outputs() {
    use legato::soft::ConfigError;
    let a = Bone { joint: [0.0; 3], tip: [1.0, 0.0, 0.0], slot: 0, after: None, spring: None, adds: Some(1) };
    assert!(
        Soft::new(legato::soft::Config {
            bones: &[a, Bone { adds: Some(2), ..a }],
            limits: Limits { gap: 0.1, jump: 1.0 }
        })
        .is_ok()
    );
    for slot in [0, 1] {
        let b = Bone { adds: Some(slot), ..a };
        assert_eq!(
            Soft::new(legato::soft::Config { bones: &[a, b], limits: Limits { gap: 0.1, jump: 1.0 } }).unwrap_err(),
            ConfigError::Conflict { slot }
        );
    }
}
