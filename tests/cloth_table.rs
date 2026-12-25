// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use legato::cloth::{Cloth, Hung, Ring, Swing};
use legato::gpu::{
    GpuError,
    cloth::{self as table, holds},
};
use legato::{
    FrameError, Limits, Pose, Step, Timestamp,
    collision::{Capsule, Collider},
};

const STRANDS: usize = 5;
const FIRST: usize = 2;
const ROWS: usize = FIRST + STRANDS * 2 + 4;

fn hung() -> Vec<Hung> {
    let swing = |stiff, damp, cone: f64, tip, ring| Swing { stiff, damp, cone: cone.to_radians(), tip, ring };
    let at = |strand: usize, down: f64| {
        let (sin, cos) = (std::f64::consts::TAU * strand as f64 / STRANDS as f64 + 0.3).sin_cos();
        [(12.0 + 0.3 * down) * cos, (12.0 + 0.3 * down) * sin, 95.0 - down]
    };
    let ring = Some(Ring { id: 0 });
    let mut bones: Vec<Hung> = (0..STRANDS)
        .map(|s| Hung { slot: FIRST + s * 2, after: None, joint: at(s, 0.0), swing: swing(1.6, 0.5, 20.0, None, ring) })
        .collect();
    bones.extend((0..STRANDS).map(|s| Hung {
        slot: FIRST + s * 2 + 1,
        after: Some(s),
        joint: at(s, 14.0),
        swing: swing(2.2, 0.4, 25.0, (s > 0).then(|| at(s, 26.0)), None),
    }));
    bones.push(Hung {
        slot: ROWS - 4,
        after: Some(STRANDS),
        joint: at(0, 26.0),
        swing: swing(1.1, 0.3, 35.0, None, None),
    });
    bones.push(Hung {
        slot: ROWS - 3,
        after: Some(STRANDS * 2),
        joint: [18.0, 9.0, 60.0],
        swing: swing(0.9, 0.3, 45.0, Some([12.0, 20.0, 52.0]), None),
    });
    bones.push(Hung {
        slot: ROWS - 2,
        after: None,
        joint: [4.0, -9.0, 130.0],
        swing: swing(3.5, 0.2, 30.0, Some([4.0, -10.0, 124.0]), None),
    });
    bones.push(Hung {
        slot: ROWS - 1,
        after: None,
        joint: [-4.0, -9.0, 130.0],
        swing: swing(0.3, 1.4, 40.0, Some([-4.0, -10.0, 122.0]), None),
    });
    bones
}

fn cloth() -> Cloth {
    let leg = Capsule { slot: 1, from: [7.0, 0.0, 92.0], to: [7.0, 0.0, 50.0], radius: 7.5 };
    Cloth::new(legato::cloth::Config {
        bones: &hung(),
        capsules: vec![leg],
        gravity: [0.0, 0.0, -980.665].into(),
        limits: Limits { gap: 0.1, jump: 100.0 },
    })
    .expect("the cloth")
}

#[test]
fn a_cloth_table_naming_a_slot_bone_chain_or_row_it_does_not_hold_is_refused() {
    let whole = cloth().prepare_gpu().unwrap().words().to_vec();
    let h = |k: u32| whole[k as usize];
    let slots = ROWS as u32;
    assert!(
        holds(&whole, slots)
            && !holds(&whole, slots - 1)
            && !holds(&whole[..whole.len() - 1], slots)
            && !holds(&[], slots)
    );
    let bone = |k: u32| table::CLOTH_HEADER + table::CLOTH_BONE_WORDS + k;
    for (word, value) in [
        (table::CLOTH_TICK, 0),
        (table::CLOTH_MOST, 0),
        (table::CLOTH_GAP, table::CLOTH_LONGEST_GAP + 1),
        (table::CLOTH_JUMP, f32::NAN.to_bits()),
        (bone(table::BONE_ROOT), 1),
        (bone(table::BONE_LENGTH), 0),
        (bone(table::BONE_SLOT), h(table::CLOTH_HEADER + table::BONE_SLOT)),
        (table::CLOTH_HEADER + table::BONE_ROW, table::CLOTH_NONE),
        (h(table::CLOTH_CAPSULE_AT) + table::CAPSULE_RADIUS, 0),
        (h(table::CLOTH_ROW_AT) + table::ROW_AT, 0),
        (table::CLOTH_BONES, 0),
        (table::CLOTH_BONES, table::MOST_BONES + 1),
        (table::CLOTH_CHAINS, h(table::CLOTH_CHAINS) - 1),
        (table::CLOTH_CAPSULES, table::MOST_CAPSULES + 1),
        (table::CLOTH_ROWS, table::MOST_ROWS + 1),
        (table::CLOTH_CHAIN_AT, u32::MAX),
        (table::CLOTH_CHAIN_AT, h(table::CLOTH_CHAIN_AT) - 3),
        (table::CLOTH_DOWN, f32::NAN.to_bits()),
        (bone(table::BONE_SLOT), slots),
        (bone(table::BONE_ROW), h(table::CLOTH_ROWS)),
        (bone(table::BONE_ROOT), 2),
        (h(table::CLOTH_CHAIN_AT) + table::CHAIN_FIRST, 1),
        (h(table::CLOTH_CHAIN_AT) + table::CHAIN_COUNT, 0),
        (h(table::CLOTH_CAPSULE_AT) + table::CAPSULE_SLOT, slots),
        (h(table::CLOTH_ROW_AT) + table::ROW_COUNT, 0),
        (h(table::CLOTH_ROW_AT) + table::ROW_AT, whole.len() as u32),
        (h(h(table::CLOTH_ROW_AT) + table::ROW_AT), h(table::CLOTH_BONES)),
    ] {
        let mut broken = whole.clone();
        broken[word as usize] = value;
        assert!(!holds(&broken, slots), "word {word} at {value}");
    }
}

#[test]
fn a_cloth_laid_over_legs_or_past_the_capsules_the_pass_holds_is_not_the_gpus() {
    let leg = Collider {
        slots: vec![0, 1],
        at: vec![[7.0, 0.0, 92.0], [7.0, 0.0, 50.0], [7.0, 0.0, 10.0]],
        radii: vec![7.0; 5],
    };
    let round = |n: u32| {
        Cloth::new(legato::cloth::Config {
            bones: &hung(),
            capsules: vec![Capsule { slot: 0, from: [0.0; 3], to: [0.0, 0.0, 1.0], radius: 1.0 }; n as usize],
            gravity: [0.0; 3].into(),
            limits: Limits { gap: 0.1, jump: 1.0 },
        })
        .unwrap()
    };
    assert!(cloth().prepare_gpu().is_ok() && round(table::MOST_CAPSULES).prepare_gpu().is_ok());
    let laid = cloth().with_drape(&[leg], &[0, 1, 2, 3, 4]).unwrap();
    assert_eq!(laid.prepare_gpu(), Err(GpuError::Drape));
    assert_eq!(round(table::MOST_CAPSULES + 1).prepare_gpu(), Err(GpuError::Capsules));
}

#[test]
fn a_state_with_other_dimensions_does_not_advance() {
    use legato::cloth::ConfigError;
    use legato::math::Affine;
    let bone = hung()[ROWS - FIRST - 1];
    let make = |bones: &[Hung]| {
        Cloth::new(legato::cloth::Config {
            bones,
            capsules: vec![],
            gravity: [0.0; 3].into(),
            limits: Limits { gap: 0.1, jump: 1.0 },
        })
    };
    assert_eq!(make(&[bone, bone]).unwrap_err(), ConfigError::Duplicate { bone: 1 });
    let one = make(&[bone]).unwrap();
    let mut state = one.create_state();
    let pose = [Affine::IDENTITY; ROWS];
    assert_eq!(one.step(&mut state, Pose::new(&pose), Timestamp::default()).unwrap(), Step::New);
    assert_eq!(
        cloth().step(&mut state, Pose::new(&pose), Timestamp::from_micros(10_000)),
        Err(FrameError::WrongDefinition)
    );
    assert_eq!(one.step(&mut state, Pose::new(&pose), Timestamp::from_seconds(0.01).unwrap()).unwrap(), Step::Advanced);
}
