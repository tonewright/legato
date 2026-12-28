// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use super::*;

fn pose(input: &str, t: f64) -> Affine {
    let t = t.min(1.0);
    match input {
        "walk" => at([0.0, 0.0, 0.015 * (std::f64::consts::TAU * 2.0 * t).cos()]),
        "run" => running(t),
        "stop" => at([2.0 * t, 0.0, 0.0]),
        "land" => at([0.0, 0.0, 3.0 * (1.0 - t)]),
        "turn" => Affine {
            m: to_matrix(around([0.0, 0.0, 1.0], std::f64::consts::PI * (2.0 * t - 1.0).max(0.0))),
            ..at([0.0; 3])
        },
        _ => unreachable!(),
    }
}

fn response(input: &str, rate: usize, response: SpringResponse) -> Vec<Vec3> {
    let limit = 10f64.to_radians();
    let soft = one(Spring { response, swing: 0.26, settle: 0.3, limit, stretch: limit });
    ran(&soft, rate as f64, 2.0, |t| pose(input, t))
}

#[test]
fn the_same_run_stop_and_turn_across_frame_rates() {
    for input in ["walk", "run", "stop", "land", "turn"] {
        let reference = response(input, 480, SpringResponse::Directional);
        for rate in [30, 60, 120] {
            let ways = response(input, rate, SpringResponse::Directional);
            let classic = response(input, rate, SpringResponse::Classic);
            let peak = |v: &[Vec3]| v.iter().copied().map(norm).fold(0.0, f64::max);
            let error = ways
                .iter()
                .zip(reference.iter().step_by(480 / rate))
                .map(|(&a, &b)| norm(sub(a, b)).powi(2))
                .sum::<f64>();
            let rms = (error / ways.len() as f64).sqrt();
            assert!(rms < 0.001 && peak(&ways) > 0.003, "{input} at {rate}: {rms}");
            if input == "walk" {
                assert_eq!(ways, classic);
            }
            if matches!(input, "stop" | "land") {
                let last = |v: &[Vec3]| v.iter().rposition(|&w| norm(w) > 0.0005).unwrap();
                assert!(peak(&ways) < peak(&classic) && last(&ways) < last(&classic));
            }
        }
    }
}

#[test]
fn directional_springs_resist_axial_impulses_and_leave_free_motion_alone() {
    let along = [0.0, -1.0, 0.0];
    for (stretch, share) in [(0.0, 0.0), (0.2, 0.5)] {
        let soft = one(Spring { response: SpringResponse::Directional, stretch, ..SPRING });
        let b = &soft.bones[0];
        let h = Moving::default();
        assert_eq!(driven_speed(b, along, LONG, &h, [0.1, 0.2, 0.0]), [-0.1, -0.2 * share, 0.0]);
        let struck = |v| driven_speed(b, along, LONG, &h, [v, 0.0, 0.0]);
        let hard = struck(3.0);
        assert!(norm(hard) > norm(struck(2.0)) && norm(hard) < 3.0);
        let hit = Moving { speed: hard, ..h };
        assert_eq!(driven_speed(b, along, LONG, &hit, [0.0; 3]), hard);
        assert_eq!(driven_speed(b, along, LONG, &hit, hard), [0.0; 3]);
    }
}

#[test]
fn archived_60_hz_replay_matches_both_responses() {
    // All four measurements are in millimetres. Allow 0.1 micrometre for platform math.
    let mut samples = include_str!("../docs/data/response-60hz.csv").lines().skip(1);
    let mut worst = 0.0_f64;
    for input in ["walk", "run", "stop", "land", "turn"] {
        let classic = response(input, 60, SpringResponse::Classic);
        let directional = response(input, 60, SpringResponse::Directional);
        assert_eq!((classic.len(), directional.len()), (120, 120));
        for (frame, (a, b)) in classic.into_iter().zip(directional).enumerate() {
            let mut fields = samples.next().expect("missing replay sample").split(',');
            assert_eq!(fields.next(), Some(input));
            assert_eq!(fields.next().unwrap().parse::<usize>().unwrap(), frame);
            for measured in [norm(a), norm(b), a[2], b[2]] {
                let expected = fields.next().unwrap().parse::<f64>().unwrap();
                let error = (measured * 1000.0 - expected).abs();
                assert!(error <= 0.0001, "{input} frame {frame}: {error} mm");
                worst = worst.max(error);
            }
            assert!(fields.next().is_none());
        }
    }
    assert!(samples.next().is_none());
    eprintln!("Largest absolute replay difference: {worst:.9} mm");
}
