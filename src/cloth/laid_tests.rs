// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use crate::cloth::{Cloth, Hung, Ring, Swing};
use crate::{Frame, Limits, Pose, Timestamp, collision::Collider};
use legato_math::{Affine, IDENTITY3, Mat3, Vec3, add, norm, scale, sub};

const STRANDS: usize = 12;
const ROWS: usize = 5;
const WIDE: f64 = 16.0;
const RADIUS: f64 = 7.0;
const HIP: Vec3 = [8.0, 0.0, 90.0];

fn leg() -> Collider {
    Collider { slots: vec![1, 2], at: vec![HIP, [8.0, 0.0, 50.0], [8.0, 0.0, 10.0]], radii: vec![RADIUS; 5] }
}

fn skirt() -> Vec<Hung> {
    let mut bones = Vec::new();
    for s in 0..STRANDS {
        let (sin, cos) = (std::f64::consts::TAU * s as f64 / STRANDS as f64).sin_cos();
        let first = bones.len();
        let down = |k: usize| [WIDE * cos, WIDE * sin, 95.0 - 12.0 * k as f64];
        for k in 0..ROWS {
            let swing = Swing {
                stiff: 1.0,
                damp: 1.0,
                cone: 1.0,
                tip: (k + 1 == ROWS).then(|| down(ROWS)),
                ring: (k == 0).then_some(Ring { id: 0 }),
            };
            bones.push(Hung {
                slot: 3 + bones.len(),
                after: k.checked_sub(1).map(|k| first + k),
                joint: down(k),
                swing,
            });
        }
    }
    bones
}

fn cloth(legs: &[Collider]) -> Cloth {
    let roots: Vec<usize> = (0..STRANDS).map(|s| s * ROWS).collect();
    if legs.is_empty() { free() } else { free().with_drape(legs, &roots).unwrap() }
}

fn free() -> Cloth {
    Cloth::new(crate::cloth::Config {
        bones: &skirt(),
        capsules: Vec::new(),
        gravity: [0.0, 0.0, -980.0].into(),
        limits: Limits { gap: 0.12, jump: 100.0 },
    })
    .unwrap()
}

fn turned(degrees: f64) -> Mat3 {
    let (sin, cos) = degrees.to_radians().sin_cos();
    [[1.0, 0.0, 0.0], [0.0, cos, -sin], [0.0, sin, cos]]
}

fn lifted(degrees: f64, fold: f64) -> [Affine; 2] {
    let thigh = Affine::about(turned(degrees), HIP, HIP);
    let knee = leg().at[1];
    [thigh, thigh.then_after(&Affine::about(turned(-fold), knee, knee))]
}

fn posed(cloth: &Cloth, legs: [Affine; 2]) -> Vec<Affine> {
    let mut out = vec![Affine::IDENTITY; 3 + STRANDS * ROWS];
    out[1..3].copy_from_slice(&legs);
    let mut state = cloth.create_state();
    cloth.step(&mut state, Pose::new(&out), Timestamp::default()).unwrap();
    cloth.evaluate(&state, &mut out, Frame::Current).unwrap();
    out
}

fn tips(out: &[Affine]) -> Vec<Vec3> {
    skirt()
        .iter()
        .enumerate()
        .map(|(k, b)| out[b.slot].apply([b.joint[0], b.joint[1], 95.0 - 12.0 * (k % ROWS + 1) as f64]))
        .collect()
}

#[test]
fn a_skirt_lies_out_past_a_lifted_leg_at_its_strands_and_between_them_and_hangs_as_it_swung_on_the_other_side() {
    for fold in [0.0, 70.0] {
        let legs = lifted(70.0, fold);
        let (away, through) = (tips(&posed(&cloth(&[leg()]), legs)), tips(&posed(&cloth(&[]), legs)));
        let backs = legs.map(|l| l.inverse().unwrap());
        let inside = |tips: &[Vec3]| {
            let of = |k: usize, p: Vec3| {
                let p = backs[k].apply(p);
                (p[0] - 8.0).hypot(p[1]) < 0.7 * RADIUS && (leg().at[k + 1][2]..leg().at[k][2]).contains(&p[2])
            };
            (0..tips.len())
                .filter(|&k| {
                    let beside = tips[(k + ROWS) % tips.len()];
                    [tips[k], scale(add(tips[k], beside), 0.5)].iter().any(|&p| of(0, p) || of(1, p))
                })
                .count()
        };
        assert!(inside(&through) > 0 && inside(&away) == 0, "{fold}: {} {}", inside(&through), inside(&away));
        let moved: Vec<f64> = away.iter().zip(&through).map(|(a, b)| norm(sub(*a, *b))).collect();
        let most = moved.iter().copied().fold(0.0, f64::max);
        assert!(moved[8 * ROWS + 4] < 0.5 * most, "{fold}: {moved:.0?}");
    }
}

#[test]
fn a_leg_that_moves_by_a_hair_moves_no_strand_by_more_than_a_few() {
    let cloth = cloth(&[leg()]);
    for (far, fold) in [(90.0, 0.0), (90.0, 1.0), (-45.0, 0.0), (-25.0, 4.0)] {
        let mut was: Option<(Vec<Vec3>, Vec3)> = None;
        for step in 0..=600 {
            let degrees = far * f64::from(step) / 600.0;
            let legs = lifted(degrees, fold * degrees.abs());
            let now = (tips(&posed(&cloth, legs)), legs[1].apply(leg().at[2]));
            if let Some(was) = &was {
                let most = now.0.iter().zip(&was.0).map(|(a, b)| norm(sub(*a, *b))).fold(0.0, f64::max);
                assert!(most < 12.0 * norm(sub(now.1, was.1)).max(0.05), "{far} {fold} at {degrees}: {most}");
            }
            was = Some(now);
        }
    }
}

#[test]
fn a_bone_reaches_the_next_one_s_joint_where_a_leg_spreads_them() {
    let out = posed(&cloth(&[leg()]), lifted(50.0, 0.0));
    let bones = skirt();
    for (k, bone) in bones.iter().enumerate().filter(|(k, _)| k % ROWS != 0) {
        assert!(norm(sub(out[bone.slot].apply(bone.joint), out[bones[k - 1].slot].apply(bone.joint))) < 1e-6, "{k}");
    }
}

#[test]
fn a_resting_or_disconnected_collider_leaves_the_tips_unchanged() {
    let (over, bare) = (cloth(&[leg()]), cloth(&[]));
    let still = Affine::IDENTITY;
    for legs in [[still; 2], [lifted(50.0, 0.0)[0], still]] {
        assert!(posed(&over, legs) == posed(&bare, legs));
    }
}

#[test]
fn a_strand_left_behind_leaves_the_rest_over_the_leg() {
    let mut out = vec![Affine::IDENTITY; 3 + STRANDS * ROWS];
    out[1..3].copy_from_slice(&lifted(50.0, 0.0));
    out[3 + 8 * ROWS..3 + 9 * ROWS].fill(Affine { m: IDENTITY3, t: [0.0, 300.0, 0.0] });
    let [over, bare] = [&[leg()][..], &[]].map(|legs| {
        let (cloth, mut out) = (cloth(legs), out.clone());
        let mut state = cloth.create_state();
        cloth.step(&mut state, Pose::new(&out), Timestamp::default()).unwrap();
        cloth.evaluate(&state, &mut out, Frame::Current).unwrap();
        tips(&out)
    });
    assert!(over.iter().zip(&bare).any(|(a, b)| norm(sub(*a, *b)) > RADIUS));
}

#[test]
fn cloth_told_not_to_drape_lies_as_cloth_of_no_legs_on_a_scaled_mesh_too_and_its_frame_before_as_it_was_shown() {
    let mut palette =
        vec![Affine { m: [[1.1, 0.0, 0.0], [0.0, 1.1, 0.0], [0.0, 0.0, 1.1]], t: [0.0; 3] }; 3 + STRANDS * ROWS];
    palette[1..3].copy_from_slice(&lifted(70.0, 0.0));
    let read = |cloth: &Cloth, state: &crate::cloth::State, earlier| {
        let mut out = palette.clone();
        cloth.evaluate(state, &mut out, if earlier { Frame::Previous } else { Frame::Current }).unwrap();
        tips(&out)
    };
    let (over, free) = (cloth(&[leg()]), free());
    let (mut one, mut other) = (over.create_state(), free.create_state());
    over.step(&mut one, Pose::new(&palette), Timestamp::default()).unwrap();
    free.step(&mut other, Pose::new(&palette), Timestamp::default()).unwrap();
    let shown = read(&over, &one, false);
    one.set_drapes(false);
    over.step(&mut one, Pose::new(&palette), Timestamp::from_seconds(1.0 / 60.0).unwrap()).unwrap();
    free.step(&mut other, Pose::new(&palette), Timestamp::from_seconds(1.0 / 60.0).unwrap()).unwrap();
    assert_eq!(read(&over, &one, true), shown);
    assert_eq!(read(&over, &one, false), read(&free, &other, false));
    assert_ne!(read(&over, &one, false), shown);
}
