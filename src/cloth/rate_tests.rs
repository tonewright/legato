// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use std::f64::consts::TAU;

use crate::cloth::{Cloth, Hung, Ring, Swing};
use crate::{Frame, Limits, Pose, Timestamp, collision::Capsule};
use legato_math::{Affine, IDENTITY3, Vec3, norm, sub, to_matrix};

const GRAVITY: Vec3 = [0.0, 0.0, -980.0];
const LIMITS: Limits = Limits { gap: 0.1, jump: 100.0 };
const FINE: u32 = 1440;
const SECONDS: u32 = 3;

fn swung(cloth: &Cloth, rate: u32, pose: &dyn Fn(f64) -> Vec<Affine>, tips: &[Vec3]) -> Vec<Vec<Vec3>> {
    let mut state = cloth.create_state();
    let mut out = Vec::new();
    for frame in 0..=rate * SECONDS {
        let now = f64::from(frame) / f64::from(rate);
        let driven = pose(now);
        let mut drawn = driven.clone();
        cloth.step(&mut state, Pose::new(&driven), Timestamp::from_seconds(now).unwrap()).unwrap();
        cloth.evaluate(&state, &mut drawn, Frame::Current).unwrap();
        out.push(tips.iter().enumerate().map(|(k, &t)| sub(drawn[k].apply(t), driven[k].apply(t))).collect());
    }
    out.split_off(rate as usize)
}

fn most(mut lengths: Vec<f64>) -> f64 {
    lengths.sort_by(f64::total_cmp);
    lengths[lengths.len() * 95 / 100]
}

fn apart(cloth: &Cloth, pose: &dyn Fn(f64) -> Vec<Affine>, tips: &[Vec3]) -> [f64; 3] {
    let fine = swung(cloth, FINE, pose, tips);
    let size = most(fine.iter().flatten().map(|&off| norm(off)).collect());
    [30, 60, 144].map(|rate| {
        let step = (FINE / rate) as usize;
        let run = swung(cloth, rate, pose, tips);
        let off = run
            .iter()
            .zip(fine.iter().step_by(step))
            .flat_map(|(a, b)| a.iter().zip(b))
            .map(|(&a, &b)| norm(sub(a, b)));
        let error = most(off.collect()) / size;
        eprintln!("{rate} Hz, 95th percentile relative tip error {:.4}%", 100.0 * error);
        error
    })
}

fn settling(stiff: f64, within: f64, cone: f64) -> Swing {
    Swing { stiff, damp: 20f64.ln() / (TAU * stiff * within), cone, tip: None, ring: None }
}

// Between two frames at 30 a second a 3.5 Hz sway leaves the line drawn between them by a fifteenth of itself, and the
// corners those lines meet at shake a bone half as much again. A bone thrown against its cone answers far more: when it
// meets the cone turns on what a slow frame missed.
const SAMPLED: f64 = 0.1;

#[test]
fn a_bone_on_a_bobbing_body_swings_alike_at_30_60_and_144_frames_a_second() {
    let tip = [0.0, -8.0, 130.0];
    let bone = Hung {
        slot: 0,
        after: None,
        joint: [0.0, 0.0, 130.0],
        swing: Swing { tip: Some(tip), ..settling(5.0, 0.8, 20f64.to_radians()) },
    };
    let cloth = Cloth::new(crate::cloth::Config {
        bones: &[bone],
        capsules: Vec::new(),
        gravity: GRAVITY.into(),
        limits: LIMITS,
    })
    .unwrap();
    let bobs = |now: f64| vec![Affine { m: IDENTITY3, t: [0.0, 0.0, 2.5 * (TAU * 3.5 * now).sin()] }];
    let apart = apart(&cloth, &bobs, &[tip]);
    assert!(apart.iter().all(|&a| a < SAMPLED), "{apart:?}");
}

fn ring() -> (Cloth, Vec<Vec3>) {
    let mut bones: Vec<Hung> = Vec::new();
    for strand in 0..6 {
        let (sin, cos) = (f64::from(strand) * TAU / 6.0 + 0.3).sin_cos();
        let at = |down: f64| [(15.0 + 0.35 * down) * cos, (15.0 + 0.35 * down) * sin, 100.0 - down];
        let first = bones.len();
        let swing = settling(0.8, 1.0, 0.2);
        bones.push(Hung {
            slot: first,
            after: None,
            joint: at(0.0),
            swing: Swing { ring: Some(Ring { id: 0 }), ..swing },
        });
        bones.push(Hung {
            slot: first + 1,
            after: Some(first),
            joint: at(30.0),
            swing: Swing { tip: Some(at(60.0)), ..swing },
        });
    }
    let tips: Vec<Vec3> =
        bones.iter().enumerate().map(|(k, b)| b.swing.tip.unwrap_or_else(|| bones[k + 1].joint)).collect();
    let leg = Capsule { slot: bones.len(), from: [8.0, 0.0, 95.0], to: [8.0, 0.0, 45.0], radius: 9.0 };
    (
        Cloth::new(crate::cloth::Config {
            bones: &bones,
            capsules: vec![leg],
            gravity: GRAVITY.into(),
            limits: LIMITS,
        })
        .unwrap(),
        tips,
    )
}

fn walks(now: f64) -> Vec<Affine> {
    let step = TAU * now;
    let turned = to_matrix([(0.05 * step.sin()).cos(), 0.0, 0.0, (0.05 * step.sin()).sin()]);
    let hips = Affine { m: turned, t: [2.0 * step.sin(), (2.0 * step).cos(), 1.5 * (2.0 * step).sin()] };
    let lifted = to_matrix([(0.2 * step.sin()).cos(), (0.2 * step.sin()).sin(), 0.0, 0.0]);
    let mut pose = vec![hips; 12];
    pose.push(hips.then_after(&Affine::about(lifted, [8.0, 0.0, 95.0], [8.0, 0.0, 95.0])));
    pose
}

#[test]
fn a_flared_ring_of_chains_over_a_swinging_leg_swings_alike_at_30_60_and_144_frames_a_second() {
    let (cloth, tips) = ring();
    let apart = apart(&cloth, &walks, &tips);
    assert!(apart.iter().all(|&a| a < SAMPLED), "{apart:?}");
}

#[test]
fn a_ring_drawn_between_its_ticks_moves_on_smoothly() {
    let (cloth, tips) = ring();
    let run = swung(&cloth, 360, &walks, &tips);
    let size = most(run.iter().flatten().map(|&off| norm(off)).collect());
    let bent = |w: &[Vec<Vec3>]| {
        (0..tips.len()).map(|k| norm(sub(sub(w[2][k], w[1][k]), sub(w[1][k], w[0][k])))).fold(0.0, f64::max)
    };
    let worst = most(run.windows(3).map(bent).collect());
    assert!(worst < 0.05 * size, "{worst} of {size}");
}
