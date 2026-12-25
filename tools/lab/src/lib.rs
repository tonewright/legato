// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Offline browser demonstration. Coordinates are metres, positive Y points down.
//! Each two-second clip stores 3 poses per frame. Each pose has a displacement
//! in mm followed by x/y pairs, one column per strand, root first.
use legato::{
    Frame, Limits, Pose, Timestamp, cloth,
    collision::Capsule,
    math::{Affine, norm, sub},
    soft,
};
use std::cell::RefCell;

const LIMITS: Limits = Limits { gap: 0.1, jump: 1.0 };
const COLUMNS: usize = 9;
const SEGMENTS: usize = 6;
const LENGTH: f64 = 0.18;
const TIP: [f64; 3] = [0., LENGTH, 0.];

thread_local! {
    static CLIP: RefCell<Vec<f64>> = const { RefCell::new(Vec::new()) };
}

fn drive(t: f64, motion: u32, amplitude: f64) -> Affine {
    let (x, y, angle) = match motion {
        1 => {
            let u = ((t - 0.18) / 0.38).clamp(0., 1.);
            (0.04 * (u * u - 0.5), 0.15 * (u * u - 0.5), 0.12 * u)
        }
        2 => {
            let u = (t * std::f64::consts::TAU).sin();
            (0.09 * u, 0.024 * (2. * t * std::f64::consts::TAU).sin(), 0.20 * u)
        }
        _ => {
            let u = ((t - 0.18) / 0.36).clamp(0., 1.);
            (0.18 * (u * u - 0.5), 0., 0.24 * (u * u - 0.5))
        }
    };
    let (s, c) = (angle * amplitude).sin_cos();
    Affine { m: [[c, -s, 0.], [s, c, 0.], [0., 0., 1.]], t: [x * amplitude, y * amplitude, 0.] }
}

fn pendant(out: &mut Vec<f64>, rate: u32, motion: u32, settings: soft::Spring) {
    let mut sets = [soft::SpringResponse::Classic, soft::SpringResponse::Directional].map(|response| {
        let bone = soft::Bone {
            slot: 0,
            after: None,
            joint: [0.; 3],
            tip: TIP,
            spring: Some(soft::Spring { response, ..settings }),
            adds: None,
        };
        let set = soft::Soft::new(soft::Config { bones: &[bone], limits: LIMITS }).unwrap();
        let state = set.create_state();
        (set, state)
    });
    for f in 0..=2 * rate {
        let t = f64::from(f) / f64::from(rate);
        let a = drive(t, motion, 1.0);
        let animated = a.apply(TIP);
        let mut emit = |tip| out.extend([1000. * norm(sub(tip, animated)), a.t[0], a.t[1], tip[0], tip[1]]);
        emit(animated);
        for (set, state) in &mut sets {
            let mut rows = [a];
            set.step(state, Pose::new(&rows), Timestamp::from_seconds(t).unwrap()).unwrap();
            set.evaluate(state, &mut rows, Frame::Current).unwrap();
            emit(rows[0].apply(TIP));
        }
    }
}

fn point(column: usize, row: usize) -> [f64; 3] {
    [(column as f64 - 4.) * 0.03, row as f64 * LENGTH / SEGMENTS as f64, 0.]
}

fn fabric(out: &mut Vec<f64>, rate: u32, motion: u32, stiff: f64, damp: f64, down: u32) {
    const N: usize = COLUMNS * SEGMENTS;
    let bones: Vec<_> = (0..N)
        .map(|slot| {
            let (col, j) = (slot / SEGMENTS, slot % SEGMENTS);
            cloth::Hung {
                slot,
                after: if j == 0 { None } else { Some(slot - 1) },
                joint: point(col, j),
                swing: cloth::Swing {
                    stiff,
                    damp,
                    cone: 0.16,
                    tip: (j + 1 == SEGMENTS).then_some(point(col, j + 1)),
                    ring: (j == 0).then_some(cloth::Ring { id: 1 }),
                },
            }
        })
        .collect();
    let gravity = match down {
        1 => [9.80665, 0., 0.],
        2 => [0.; 3],
        _ => [0., 9.80665, 0.],
    };
    let mut sets = [false, true].map(|contact| {
        let capsules = if contact {
            vec![Capsule { slot: N, from: [0.082, 0.164, -0.05], to: [0.082, 0.164, 0.05], radius: 0.043 }]
        } else {
            vec![]
        };
        let set = cloth::Cloth::new(cloth::Config {
            bones: &bones,
            capsules,
            gravity: cloth::Gravity::with_down(gravity, [0., 1., 0.]).unwrap(),
            limits: LIMITS,
        })
        .unwrap();
        let state = set.create_state();
        (set, state)
    });
    for f in 0..=2 * rate {
        let t = f64::from(f) / f64::from(rate);
        let a = drive(t, motion, 0.42);
        let mut emit = |rows: &[Affine]| {
            let mark = out.len();
            out.push(0.);
            let mut peak = 0.0_f64;
            for i in 0..COLUMNS {
                out.extend_from_slice(&a.apply(point(i, 0))[..2]);
                for j in 0..SEGMENTS {
                    let p = point(i, j + 1);
                    let tip = rows[i * SEGMENTS + j].apply(p);
                    out.extend_from_slice(&tip[..2]);
                    if j + 1 == SEGMENTS {
                        peak = peak.max(norm(sub(tip, a.apply(p))));
                    }
                }
            }
            out[mark] = peak * 1000.;
        };
        let mut rows = [a; N + 1];
        rows[N] = Affine::IDENTITY;
        emit(&rows);
        for (set, state) in &mut sets {
            rows[..N].fill(a);
            set.step(state, Pose::new(&rows), Timestamp::from_seconds(t).unwrap()).unwrap();
            set.evaluate(state, &mut rows, Frame::Current).unwrap();
            emit(&rows);
        }
    }
}

// SAFETY: this standalone module owns the export name. JS copies the result
// immediately from linear memory, before any subsequent call can replace it.
#[cfg_attr(target_arch = "wasm32", unsafe(no_mangle))]
pub extern "C" fn simulate(
    scene: u32,
    motion: u32,
    rate: u32,
    hz: f64,
    settle: f64,
    stretch: f64,
    down: u32,
) -> *const f64 {
    if !matches!(rate, 30 | 60 | 120 | 144)
        || !(0.5..=8.).contains(&hz)
        || !(0.05..=2.).contains(&settle)
        || !(0.0..=0.5).contains(&stretch)
        || scene > 1
        || motion > 2
        || down > 2
    {
        return std::ptr::null();
    }
    CLIP.with_borrow_mut(|out| {
        out.clear();
        if scene == 0 {
            pendant(
                out,
                rate,
                motion,
                soft::Spring { response: soft::SpringResponse::Classic, swing: 1. / hz, settle, limit: 0.42, stretch },
            );
        } else {
            fabric(out, rate, motion, hz, settle, down);
        }
        out.as_ptr()
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn clips_are_finite_and_modes_diverge() {
        for scene in 0..=1 {
            let stride = if scene == 0 { 5 } else { 127 };
            for motion in 0..=2 {
                assert!(!simulate(scene, motion, 60, 2.5, 0.65, 0.16, motion).is_null());
                CLIP.with_borrow(|out| {
                    assert_eq!(out.len(), 121 * 3 * stride);
                    assert!(out.iter().all(|v| v.is_finite()));
                    assert!(out.chunks_exact(3 * stride).all(|row| row[0] < 1e-8));
                    assert!(out.chunks_exact(3 * stride).any(|row| (row[stride] - row[2 * stride]).abs() > 0.01));
                });
            }
        }
        assert!(simulate(0, 0, 0, 0., 0., 0., 0).is_null());
    }
}
