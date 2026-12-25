// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use std::f64::consts::TAU;

use super::Spring;
use legato_math::{Vec3, norm, sub};

const START: (Vec3, Vec3) = ([2.0, 0.0, -1.0], [0.0, 30.0, 5.0]);
const PUSH: Vec3 = [0.0, 0.0, -980.0];

#[test]
fn a_time_cut_into_steps_of_any_length_ends_where_one_step_of_it_does_however_the_spring_is_damped() {
    for (omega, damp) in
        [(0.0, 0.0), (1e-3, 0.5), (12.0, 0.1), (12.0, 1.0), (12.0, 1.0 + 1e-12), (12.0, 4.0), (6000.0, 90.0)]
    {
        let (whole, wholly) = Spring::over(omega, damp, 0.1).moved(START.0, START.1, PUSH);
        let cut = [0.05, 0.03, 0.02]
            .into_iter()
            .fold(START, |(off, speed), time| Spring::over(omega, damp, time).moved(off, speed, PUSH));
        assert!(
            norm(sub(cut.0, whole)) < 1e-6 && norm(sub(cut.1, wholly)) < 1e-4,
            "{omega} {damp}: {cut:?} {whole:?} {wholly:?}"
        );
    }
}

#[test]
fn an_undamped_spring_is_back_after_its_period_and_a_damped_one_rests_where_its_push_and_pull_balance() {
    let back = Spring::over(TAU * 5.0, 0.0, 0.2).moved(START.0, START.1, [0.0; 3]);
    assert!(norm(sub(back.0, START.0)) < 1e-9 && norm(sub(back.1, START.1)) < 1e-9, "{back:?}");
    let rest = Spring::over(TAU * 5.0, 0.5, 5.0).moved(START.0, START.1, PUSH);
    assert!(norm(sub(rest.0, [0.0, 0.0, -980.0 / (TAU * 5.0).powi(2)])) < 1e-9 && norm(rest.1) < 1e-9, "{rest:?}");
}
