// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Synthetic configurations and animation inputs shared by CPU and GPU timing.
use super::{BONES, FIRST, FRAMES, REFERENCE, SECOND, WIDTH};
use legato::{
    Limits,
    math::{Affine, IDENTITY3},
    presets::Preset,
    soft::{self, driven::*},
};

const TRANSLATION: &str = "translation";
const SCALE: &str = "scale";
const GATE: &str = "gate";
const COMBINED: &str = "combined";
const DISTINCT: &str = "distinct";
const REPLACE: &str = "replace";
const PASSIVE: &str = "passive";
const ROTATED: &str = "rotated";
const INDEPENDENT: &str = "independent";
const HIERARCHY: &str = "hierarchy";
const BEND: &str = "bend";
const BEND_DISTINCT: &str = "bend-distinct";
const BEND_ROTATED: &str = "bend-rotated";
pub(super) const CASES: [&str; 13] = [
    TRANSLATION,
    SCALE,
    GATE,
    COMBINED,
    DISTINCT,
    REPLACE,
    PASSIVE,
    ROTATED,
    INDEPENDENT,
    HIERARCHY,
    BEND,
    BEND_DISTINCT,
    BEND_ROTATED,
];
const CHAIN: usize = 4; // Four-bone trees, including their roots.
fn varied(case: &str) -> bool {
    matches!(case, ROTATED | INDEPENDENT | HIERARCHY)
}
pub(super) fn with_definition<R>(
    n: usize,
    case: &str,
    use_rig: impl FnOnce(&dyn Fn() -> soft::Soft, &dyn Fn() -> Driven) -> R,
) -> R {
    let combined = varied(case) || matches!(case, COMBINED | DISTINCT | REPLACE | PASSIVE);
    let bones = (0..n)
        .map(|slot| soft::Bone {
            slot,
            // A nonzero pivot makes the rotated correction affect translation too.
            joint: if case == BEND_ROTATED { [0.02, 0., 0.] } else { [0.; 3] },
            tip: [0., 0.1, 0.],
            after: (case == HIERARCHY && slot % CHAIN != 0).then(|| slot - 1),
            adds: None,
            spring: Some(Preset::Soft.spring(soft::SpringResponse::Directional)),
        })
        .collect::<Vec<_>>();
    let config = soft::Config { bones: &bones, limits: Limits { gap: 0.1, jump: 1. } };
    let axis = Axis { slot: FIRST, bind: [0., 1., 0.] };
    let d = Direction {
        reference: REFERENCE,
        first: axis,
        second: combined.then_some(Axis { slot: SECOND, ..axis }),
        lag_seconds: combined.then_some(0.06),
        activation: (case == GATE || combined).then_some(Activation { low: 0.25, high: 2., seconds: 0.1 }),
    };
    let mut drivers = vec![d; if case == DISTINCT || varied(case) { n } else { 1 }];
    for (i, driver) in drivers.iter_mut().enumerate() {
        driver.first.bind[0] = i as f64 / BONES as f64;
        if varied(case) {
            // Animated input slots are sampled before any output is written.
            driver.reference = i;
            driver.first.slot = (i + 1) % n;
            driver.second.as_mut().unwrap().slot = (i + CHAIN - 1) % n;
            driver.lag_seconds = Some(0.06 + i as f64 * 0.001);
        }
    }
    let maps =
        [[[0.13, 0.04, 0.], [-0.09, 0., 0.05], [0., 0.01, 0.05]], [[0.02, 0., 0.], [0.12, 0.1, 0.], [0., 0., 0.05]]];
    let map =
        Map { pose: &maps[..if combined { 2 } else { 1 }], lag: if combined { &maps } else { &[] }, limit: [0.05; 3] };
    let basis =
        if varied(case) || case == BEND_ROTATED { [[0.6, -0.8, 0.], [0.8, 0.6, 0.], [0., 0., 1.]] } else { IDENTITY3 };
    // Vary both scale gains and limits independently of translation.
    let gains =
        (0..n).map(|i| maps.map(|m| m.map(|row| row.map(|v| v * (0.5 + i as f64 / BONES as f64))))).collect::<Vec<_>>();
    let targets = (0..n)
        .map(|bone| Target {
            bone,
            driver: Driver::Direction(bone % drivers.len()),
            translation: (case == TRANSLATION || combined).then_some(map),
            scale: (case == SCALE || combined).then_some(Scale {
                basis,
                map: if matches!(case, INDEPENDENT | HIERARCHY) {
                    Map { pose: &gains[bone], lag: &gains[bone], limit: [0.01 + bone as f64 * 0.001; 3] }
                } else {
                    map
                },
            }),
        })
        .collect::<Vec<_>>();
    // Replace and passive apply the same corrections without any spring.
    let passive: Vec<_> = bones.iter().map(|b| soft::Bone { spring: None, ..*b }).collect();
    let bare = soft::Config { bones: &passive, ..config };
    // One springless shared hinge or one distinct hinge per spring.
    let bends = (0..if case == BEND_DISTINCT { n } else { 1 })
        .map(|i| Bend {
            points: [
                Point { slot: FIRST, bind: [-1., 0., 0.] },
                Point { slot: REFERENCE, bind: [0.; 3] },
                Point { slot: SECOND, bind: [i as f64 / BONES as f64, 1., 0.] },
            ],
            onset_radians: 1.2,
        })
        .collect::<Vec<_>>();
    let offset = [Bend::coefficients([0.02, -0.01, 0.03])];
    let growth = [Bend::coefficients([0.06, 0.04, -0.02])];
    let bend_targets = (0..n)
        .map(|bone| Target {
            bone,
            driver: Driver::Bend(bone % bends.len()),
            translation: Some(Map { pose: &offset, lag: &[], limit: [0.03; 3] }),
            scale: Some(Scale { basis, map: Map { pose: &growth, lag: &[], limit: [0.1; 3] } }),
        })
        .collect::<Vec<_>>();
    let base = || {
        if matches!(case, PASSIVE | BEND | BEND_ROTATED) {
            soft::Soft::new(bare).unwrap().with_influence(&[0.; BONES][..n]).unwrap()
        } else {
            soft::Soft::new(config).unwrap()
        }
    };
    let trial = || {
        let sprung = !matches!(case, REPLACE | PASSIVE | BEND | BEND_ROTATED);
        let soft::Config { bones, limits } = if sprung { config } else { bare };
        let bent = matches!(case, BEND | BEND_DISTINCT | BEND_ROTATED);
        let (directions, bends, targets): (&[_], &[_], _) =
            if bent { (&[], &bends, &bend_targets) } else { (&drivers, &[], &targets) };
        Driven::new(Config { bones, limits, directions, bends, targets }).unwrap()
    };
    use_rig(&base, &trial)
}

pub(super) fn definition(n: usize, case: &str) -> (soft::Soft, Driven) {
    with_definition(n, case, |base, trial| (base(), trial()))
}
pub(super) fn poses(case: &str) -> Vec<[Affine; WIDTH]> {
    (0..FRAMES)
        .map(|i| {
            let t = i as f64 * std::f64::consts::TAU / FRAMES as f64;
            let mut rows = [Affine { t: [t.sin() * 0.1, t.cos() * 0.1, 0.], ..Affine::IDENTITY }; WIDTH];
            if varied(case) || case == BEND_ROTATED {
                for (j, p) in rows[..BONES].iter_mut().enumerate() {
                    let (s, c) = (t + j as f64 * 0.48).sin().sin_cos();
                    p.m = [[c, -s, 0.], [s, c, 0.], [0., 0., 1.]];
                }
            }
            for (index, angle) in [(FIRST, 0.5 * (2. * t).sin()), (SECOND, t.cos() * 0.3)] {
                let (s, c) = angle.sin_cos();
                rows[index].m = [[c, -s, 0.], [s, c, 0.], [0., 0., 1.]];
            }
            rows
        })
        .collect()
}
