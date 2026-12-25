// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use super::{Seen, cone, fit};
use legato_math::{Vec3, norm, sub};

const GRAVITY: Vec3 = [0.0, 0.0, -980.0];

fn on(slot: usize, at: Vec3) -> Seen {
    Seen { at, dominant: Some(slot), on_chain: slot == 2 || slot == 3 }
}

fn ring(slot: usize, centre: [f64; 2], radius: f64, heights: std::ops::Range<i32>) -> Vec<Seen> {
    heights
        .flat_map(|z| (0..8).map(move |k| (z, k)))
        .map(|(z, k)| {
            let a = f64::from(k) * std::f64::consts::TAU / 8.0;
            on(slot, [centre[0] + radius * a.cos(), centre[1] + radius * a.sin(), f64::from(z)])
        })
        .collect()
}

#[test]
fn a_chain_ends_at_its_last_bones_farthest_vertex_and_swings_as_a_pendulum_of_what_hangs_below_each_joint() {
    let joints = [[0.0, 0.0, 10.0], [0.0, 0.0, 6.0]];
    let seen = [
        on(3, [0.0, 0.0, 4.0]),
        on(3, [0.5, 0.0, 1.0]),
        Seen { at: [0.0, 0.0, -9.0], dominant: Some(7), on_chain: true },
    ];
    let fitted = fit(&joints, &[2, 3], &seen, GRAVITY).unwrap();
    assert!(norm(sub(fitted.tip, [0.0, 0.0, 1.0])) < 1e-9, "{:?}", fitted.tip);
    let pendulum = |length: f64| (980.0 / length).sqrt() / std::f64::consts::TAU;
    assert!(
        (fitted.swings[0].0 - pendulum(9.0)).abs() < 1e-9 && (fitted.swings[1].0 - pendulum(5.0)).abs() < 1e-9,
        "{:?}",
        fitted.swings
    );
    for (stiff, damp) in fitted.swings {
        assert!((damp * stiff * std::f64::consts::TAU - 20.0f64.ln()).abs() < 1e-9 || damp == 1.0, "{stiff} {damp}");
    }
    assert!(norm(sub(fit(&joints, &[2, 3], &[], GRAVITY).unwrap().tip, [0.0, 0.0, 2.0])) < 1e-9);
    assert!(fit(&joints[..1], &[2], &[], GRAVITY).is_none());
}

#[test]
fn a_capsule_fits_each_nearby_limb_or_band_of_one_about_its_round_axis_and_narrows_until_the_tips_at_rest_lie_outside_it()
 {
    let joints = [[0.0, 0.0, 10.0], [0.0, 0.0, 6.0]];
    let mut seen = vec![on(3, [0.0, 0.0, 2.0])];
    seen.extend(ring(5, [4.0, 0.0], 2.0, 0..12));
    seen.extend(ring(6, [-3.0, 0.0], 4.0, 0..12));
    seen.extend(ring(7, [90.0, 0.0], 2.0, 0..12));
    seen.extend(ring(8, [0.0, 4.0], 2.0, 0..1).into_iter().take(7));
    seen.extend(ring(9, [0.0, -4.0], 2.0, 0..12).into_iter().map(|v| Seen { on_chain: true, ..v }));
    seen.extend(ring(10, [0.0, -6.0], 3.0, 4..6));
    let fitted = fit(&joints, &[2, 3], &seen, GRAVITY).unwrap();
    let slots: Vec<usize> = fitted.capsules.iter().map(|c| c.slot).collect();
    assert_eq!(slots, [5, 6, 10]);
    let band = fitted.capsules[2];
    assert!((band.to[2] - band.from[2]).abs() <= 1.0 + 1e-6 && (band.radius - 3.0).abs() < 1e-6, "{band:?}");
    let (limb, wide) = (fitted.capsules[0], fitted.capsules[1]);
    assert!(
        (limb.from[0] - 4.0).abs() < 1e-6
            && (limb.to[2] - limb.from[2]).abs() > 9.0
            && (limb.radius - 2.0).abs() < 1e-6,
        "{limb:?}"
    );
    assert!((wide.radius - 3.0).abs() < 1e-6, "{wide:?}");
}

#[test]
fn a_strand_in_a_ring_swings_its_rings_width_over_all_its_bones_and_a_lone_one_a_half_right_angle() {
    assert!((cone(6, 70.0, Some(24.0)) * 6.0 - (24.0f64 / 70.0).atan()).abs() < 1e-12);
    assert!((cone(3, 70.0, None) * 3.0 - std::f64::consts::FRAC_PI_4).abs() < 1e-12);
}
