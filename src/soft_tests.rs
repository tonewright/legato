// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use super::*;
use crate::linear::around;

#[path = "response.rs"]
mod response;

const LONG: f64 = 0.08;
const SPRING: Spring = Spring { directional: false, swing: 0.2, settle: 0.8, limit: 0.26, stretch: 0.0 };

fn bone(spring: Spring) -> Bone {
    Bone { slot: 0, after: None, joint: [0.0; 3], tip: [0.0, -LONG, 0.0], spring: Some(spring), adds: None }
}

fn one(spring: Spring) -> Soft {
    Soft::new(&[bone(spring)], 0.1, 1.0).expect("a set")
}

fn at(p: Vec3) -> Affine {
    Affine { m: IDENTITY3, t: p }
}

fn micros(seconds: f64) -> u32 {
    (seconds * 1e6).round() as u32
}

fn tip_way(soft: &Soft, state: &State, pose: &Affine) -> Vec3 {
    let mut palette = [*pose];
    soft.pose(&mut palette, Held::Every, state, false);
    sub(palette[0].apply(soft.bones[0].tip), pose.apply(soft.bones[0].tip))
}

fn ran(soft: &Soft, rate: f64, seconds: f64, pose: impl Fn(f64) -> Affine) -> Vec<Vec3> {
    let mut state = soft.state();
    (0..(rate * seconds) as usize)
        .map(|f| {
            let t = f as f64 / rate;
            soft.step(&[pose(t)], Held::Every, [0.0; 3], &mut state, micros(t));
            tip_way(soft, &state, &pose(t))
        })
        .collect()
}

fn running(t: f64) -> Affine {
    let step = std::f64::consts::TAU * 3.5;
    Affine { m: to_matrix(around([0.0, 0.0, 1.0], 0.14 * (step * t / 2.0).sin())), t: [0.0, 0.0, 0.025 * (step * t).cos()] }
}

fn struck(soft: &Soft, speed: f64) -> State {
    let mut state = soft.state();
    for f in 0..3 {
        soft.step(&[at([0.0, 0.0, speed * f64::from(f.min(1)) * 1e-3])], Held::Every, [0.0; 3], &mut state, f * 1000);
    }
    state
}

#[test]
fn a_swing_takes_the_time_it_states_and_has_a_twentieth_left_once_settled() {
    let soft = one(SPRING);
    let mut state = struck(&soft, 0.1);
    let mut ups = Vec::new();
    let mut last = state.bones[0];
    for f in 3..1300 {
        soft.step(&[at([0.0, 0.0, 1e-4])], Held::Every, [0.0; 3], &mut state, f * 1000);
        let now = state.bones[0];
        if last.way[2] <= 0.0 && now.way[2] > 0.0 {
            ups.push((f, now.speed[2]));
        }
        last = now;
    }
    let (first, fifth) = (ups[0], ups[4]);
    assert!((f64::from(fifth.0 - first.0) / 4.0 - 200.0).abs() <= 1.0, "{ups:?}");
    assert!((fifth.1 / first.1 - 0.05).abs() < 0.003, "{ups:?}");
}

#[test]
fn a_run_swings_alike_at_any_frame_rate_once_begun() {
    let soft = one(SPRING);
    let run = |rate: f64| ran(&soft, rate, 4.0, running).split_off(rate as usize);
    let fine = run(480.0);
    let most = fine.iter().map(|w| norm(*w)).fold(0.0, f64::max);
    assert!(most > 0.01, "the run swings it");
    for (rate, every, share) in [(30.0, 16, 0.1), (60.0, 8, 0.025), (120.0, 4, 0.006)] {
        let off = run(rate).iter().zip(fine.iter().step_by(every)).map(|(a, b)| norm(sub(*a, *b))).fold(0.0, f64::max);
        assert!(off < share * most, "{rate} a second: {off} of {most}");
    }
}

#[test]
fn a_harder_strike_turns_it_further_and_none_past_its_limit() {
    let soft = one(SPRING);
    let turned = |speed| {
        let way = tip_way(&soft, &struck(&soft, speed), &at([0.0, 0.0, speed * 1e-3]));
        2.0 * (norm(way) / 2.0 / LONG).asin()
    };
    let turns = [10.0, 40.0, 160.0, 900.0].map(turned);
    assert!(turns.windows(2).all(|w| w[1] > w[0]) && turns[3] <= SPRING.limit + 1e-9 && turns[3] > 0.95 * SPRING.limit, "{turns:?}");
}

#[test]
fn a_landing_past_its_limit_throws_it_back_and_does_not_hold_it_there() {
    let spring = Spring { directional: false, swing: 0.26, settle: 0.6, limit: 0.166, stretch: 0.0 };
    let down = |t: f64| -0.25 * (std::f64::consts::PI * ((t - 0.4) / 0.45).clamp(0.0, 1.0)).sin().powi(2);
    let across = Bone { tip: [LONG, 0.0, 0.0], ..bone(spring) };
    let ways = ran(&Soft::new(&[across], 0.1, 1.0).expect("a set"), 60.0, 1.5, |t| at([0.0, 0.0, down(t)]));
    let turns: Vec<f64> = ways.iter().map(|&way| 2.0 * (norm(way) / 2.0 / LONG).asin() / spring.limit).collect();
    let held = turns.split(|&turn| turn < 0.9).map(<[f64]>::len).max();
    assert!(turns.iter().any(|&turn| turn > 0.8) && held <= Some(2), "{turns:.2?}");
}

#[test]
fn a_motion_throws_a_bone_alike_whichever_way_it_points() {
    let spring = Spring { directional: false, swing: 0.2, settle: 0.8, limit: 0.14, stretch: 0.0 };
    let thrown = |tip: Vec3| {
        let soft = Soft::new(&[Bone { tip, ..bone(spring) }], 0.1, 1.0).expect("a set");
        let mut state = soft.state();
        for f in 0..60u32 {
            let t = f64::from(f) / 60.0;
            soft.step(&[at([0.05 * (9.0 * t).sin(), 0.06 * (14.0 * t).cos(), 0.0])], Held::Every, [0.0; 3], &mut state, micros(t));
        }
        state.bones[0].way
    };
    let [along, across] = [[LONG, 0.0, 0.0], [0.0, 0.0, LONG]].map(thrown);
    assert!(norm(sub(along, across)) < 1e-9 && norm(across) > 1e-3, "{along:?} {across:?}");
}

#[test]
fn no_swing_an_author_may_state_feeds_itself_at_a_low_frame_rate() {
    for (swing, settle, limit) in [(0.05, 10.0, 0.0175), (0.05, 1.0, 0.0175), (0.08, 10.0, 0.05), (0.2, 10.0, 0.0175)] {
        for rate in [12u32, 20, 30, 60] {
            let soft = one(Spring { directional: false, swing, settle, limit, stretch: 0.0 });
            let mut state = struck(&soft, 40.0);
            let most = norm(state.bones[0].speed) * swing / std::f64::consts::TAU;
            for f in 1..=rate * 20 {
                soft.step(&[at([0.0, 0.0, 0.04])], Held::Every, [0.0; 3], &mut state, 2000 + f * 1_000_000 / rate);
                let way = norm(state.bones[0].way);
                let left = 0.05f64.powf(f64::from(f) / f64::from(rate) / settle);
                assert!(way <= 1.1 * most * left + 1e-9, "{swing} {settle} at {rate}, step {f}: {way} of {most}");
            }
        }
    }
}

#[test]
fn a_bone_lengthens_only_where_it_states_a_stretch_and_keeps_its_volume() {
    let pulled = |stretch| {
        let soft = one(Spring { stretch, ..SPRING });
        let mut state = soft.state();
        state.bones[0].way = [0.0, -0.02, 0.005];
        let mut palette = [Affine::IDENTITY];
        soft.pose(&mut palette, Held::Every, &state, false);
        let m = palette[0].m;
        (norm(palette[0].apply([0.0, -LONG, 0.0])) / LONG, dot(m[0], crate::linear::cross(m[1], m[2])))
    };
    let (rigid, long) = (pulled(0.0), pulled(0.15));
    assert!((rigid.0 - 1.0).abs() < 1e-9 && (rigid.1 - 1.0).abs() < 1e-9, "{rigid:?}");
    assert!(long.0 > 1.1 && long.0 < 1.15 && (long.1 - 1.0).abs() < 1e-9, "{long:?}");
}

#[test]
fn a_carried_bone_moves_whole_with_the_one_before_it_and_a_swinging_one_swings_on_it() {
    let joint = [0.0, -LONG, 0.0];
    let after = |spring| Bone { slot: 1, after: Some(0), joint, tip: [0.0, -2.0 * LONG, 0.0], spring, adds: None };
    let posed = |spring| {
        let soft = Soft::new(&[bone(SPRING), after(spring)], 0.1, 1.0).expect("a chain");
        let mut state = soft.state();
        for h in &mut state.bones {
            h.way = [0.0, 0.0, 0.01];
        }
        let mut palette = [Affine::IDENTITY; 2];
        soft.pose(&mut palette, Held::Every, &state, false);
        palette
    };
    let [first, carried] = posed(None);
    assert!(norm(sub(first.apply([0.01, 0.02, 0.03]), carried.apply([0.01, 0.02, 0.03]))) < 1e-12);
    let [first, second] = posed(Some(SPRING));
    assert!(norm(sub(first.apply(joint), second.apply(joint))) < 1e-12, "it stays joined");
    let bend = |a: &Affine| dot(mat_vec(&a.m, [0.0, -1.0, 0.0]), [0.0, -1.0, 0.0]).acos();
    assert!((bend(&second) / bend(&first) - 2.0).abs() < 1e-6, "its own turn over the first's");
}

#[test]
fn it_stands_at_its_pose_when_new_after_a_gap_or_a_jump_and_is_stepped_once_a_frame() {
    let soft = one(SPRING);
    let mut state = struck(&soft, 1.0);
    let place = at([0.0, 0.0, 1e-3]);
    let way = state.bones[0].way;
    assert_eq!(soft.step(&[at([0.0, 0.0, 0.5])], Held::Every, [0.0; 3], &mut state, 2000), Stepped::Still);
    assert!(state.bones[0].way == way && norm(way) > 0.0);
    let moved = |to, now| {
        let mut state = state.clone();
        (soft.step(&[to], Held::Every, [0.0; 3], &mut state, now), tip_way(&soft, &state, &to))
    };
    assert_eq!(moved(place, 99_000).0, Stepped::Swung);
    assert_eq!(moved(place, 110_000), (Stepped::Gap, [0.0; 3]));
    assert_eq!(moved(at([3.0, 0.0, 0.0]), 3000), (Stepped::Jump, [0.0; 3]));
    assert_eq!(soft.step(&[place], Held::Every, [0.0; 3], &mut soft.state(), 0), Stepped::New);
    let mut wrapped = soft.state();
    soft.step(&[place], Held::Every, [0.0; 3], &mut wrapped, u32::MAX - 500);
    assert_eq!(soft.step(&[place], Held::Every, [0.0; 3], &mut wrapped, 499), Stepped::Swung, "the clock wraps");
}

#[test]
fn a_bone_whose_part_comes_late_starts_at_its_pose_and_the_others_swing_on() {
    let soft = Soft::new(&[bone(SPRING), Bone { slot: 1, ..bone(SPRING) }], 0.1, 1.0).expect("a set");
    let mut state = soft.state();
    let stood = at([0.0, 0.3, 0.0]);
    let mut ways = Vec::new();
    for f in 0..8u32 {
        let (first, held) = (running(f64::from(f) / 60.0), [if f < 3 { 0b01 } else { 0b11 }]);
        let mut palette = [first, if f < 3 { Affine::IDENTITY } else { stood }];
        soft.step(&palette, Held::Bits(&held), [0.0; 3], &mut state, f * 16_667);
        let was = palette;
        soft.pose(&mut palette, Held::Bits(&held), &state, false);
        assert_eq!(palette[1], was[1], "frame {f}");
        ways.push(norm(state.bones[0].way));
    }
    assert!(ways[2..].iter().all(|&way| way > 0.0), "{ways:?}");
}

#[test]
fn the_frame_before_is_posed_as_it_was_shown() {
    let soft = one(SPRING);
    let mut state = soft.state();
    let mut shown = Vec::new();
    for f in 0..20u32 {
        let pose = running(f64::from(f) / 60.0);
        soft.step(&[pose], Held::Every, [0.0; 3], &mut state, f * 16_667);
        let (mut now, mut before) = ([pose], [running((f64::from(f) - 1.0) / 60.0)]);
        soft.pose(&mut now, Held::Every, &state, false);
        soft.pose(&mut before, Held::Every, &state, true);
        if let Some(last) = shown.last() {
            assert_eq!(before[0], *last);
        }
        shown.push(now[0]);
    }
}

#[test]
fn a_steady_travel_leaves_it_still_and_a_stop_throws_it_the_way_the_figure_went() {
    let soft = one(SPRING);
    let mut state = soft.state();
    let step = |state: &mut State, f: u32, travel| {
        soft.step(&[Affine::IDENTITY], Held::Every, [travel, 0.0, 0.0], state, f * 10_000);
        tip_way(&soft, state, &Affine::IDENTITY)[0]
    };
    let ran = (0..30).map(|f| step(&mut state, f, 0.05)).fold(0.0, |a: f64, w| a.max(w.abs()));
    assert_eq!(ran, 0.0);
    assert!(step(&mut state, 30, 0.0) > 0.01);
}

#[test]
fn a_set_that_cannot_swing_is_refused_by_its_bone() {
    let with = |change: fn(&mut Bone)| {
        let mut second = Bone { slot: 1, after: Some(0), ..bone(SPRING) };
        change(&mut second);
        Soft::new(&[bone(SPRING), second], 0.1, 1.0).err()
    };
    assert_eq!(with(|_| ()), None);
    assert_eq!(with(|b| b.after = Some(1)), Some(Unsoft::AfterLater { bone: 1 }));
    assert_eq!(with(|b| b.tip = b.joint), Some(Unsoft::NoTip { bone: 1 }));
    let still = Spring { directional: false, swing: 0.0, ..SPRING };
    for spring in [still, Spring { settle: 0.0, ..SPRING }, Spring { limit: 0.0, ..SPRING }, Spring { limit: 1.6, ..SPRING }, Spring { stretch: 1.0, ..SPRING }, Spring { stretch: -0.1, ..SPRING }] {
        assert_eq!(Soft::new(&[bone(spring)], 0.1, 1.0).err(), Some(Unsoft::NoSpring { bone: 0 }), "{spring:?}");
    }
    assert_eq!(Soft::new(&[bone(SPRING); MOST_BONES as usize + 1], 0.1, 1.0).err(), Some(Unsoft::Long));
}

#[test]
fn a_bone_that_adds_leaves_its_own_row_and_writes_how_far_it_swung_it_and_nothing_at_rest_or_undrawn() {
    let adds = Soft::new(&[Bone { adds: Some(1), ..bone(SPRING) }], 0.1, 1.0).unwrap();
    let pose = Affine { m: to_matrix(around([0.3, 0.0, 1.0], 0.7)), t: [3.0, -2.0, 1.0] };
    let laid = |state: &State, held| {
        let mut palette = [pose, Affine::IDENTITY];
        adds.pose(&mut palette, held, state, false);
        palette
    };
    let swinging = struck(&adds, 0.4);
    let [own, added] = laid(&swinging, Held::Every);
    let mut whole = [pose];
    one(SPRING).pose(&mut whole, Held::Every, &swinging, false);
    let p = [0.01, -0.05, 0.02];
    let summed = add(own.apply(p), added.apply(p));
    assert!(own == pose && norm(sub(summed, whole[0].apply(p))) < 1e-12 && norm(added.apply(p)) > 1e-5);
    assert_eq!([laid(&swinging, Held::Bits(&[0]))[1], laid(&adds.state(), Held::Every)[1]].map(|row| row.apply(p)), [[0.0; 3]; 2]);
}
