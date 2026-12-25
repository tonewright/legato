// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use super::{ticks, Advanced, Capsule, Cloth, Hung, Limits, Ring, State, Swing, Unswung};
use crate::linear::{norm, sub, Affine, Mat3, Vec3, IDENTITY3};

const GRAVITY: Vec3 = [0.0, 0.0, -980.0];
const LIMITS: Limits = Limits { gap: 0.12, jump: 100.0 };
const FRAME: f64 = 1.0 / 60.0;
const QUARTER: Mat3 = [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]];

fn swing(tip: Option<Vec3>) -> Swing {
    Swing { stiff: 1.5, damp: 0.7, cone: 1.0, tip, ring: None }
}

fn chain(capsules: Vec<Capsule>, gravity: Vec3) -> Cloth {
    let bones = [Hung { slot: 2, after: None, joint: [0.0, 0.0, 10.0], swing: swing(None) }, Hung { slot: 3, after: Some(0), joint: [0.0, 0.0, 6.0], swing: swing(Some([0.0, 0.0, 2.0])) }];
    Cloth::new(&bones, capsules, gravity, LIMITS).unwrap()
}

fn at(t: Vec3) -> Affine {
    Affine { m: IDENTITY3, t }
}

fn step(cloth: &Cloth, state: &mut State, anchor: Affine, capsule: Affine, now: f64) -> (Vec<Affine>, Advanced) {
    let mut out = vec![anchor, capsule, anchor, anchor];
    let reset = cloth.advance(&out, None, state, now);
    cloth.read(&mut out, state, false);
    (out, reset)
}

fn tip(out: &[Affine]) -> Vec3 {
    out[3].apply([0.0, 0.0, 2.0])
}

fn walk(cloth: &Cloth, state: &mut State, frames: u32, from: f64, anchor: impl Fn(u32) -> Affine) -> Vec<Affine> {
    let mut out = Vec::new();
    for f in 0..frames {
        out = step(cloth, state, anchor(f), Affine::IDENTITY, from + f64::from(f) * FRAME).0;
    }
    out
}

#[test]
fn a_new_body_unread_and_a_frame_later_without_motion_stand_where_their_drivers_put_them() {
    let cloth = chain(Vec::new(), GRAVITY);
    let mut state = cloth.state();
    let anchor = at([3.0, 0.0, 0.0]);
    let mut out = vec![anchor, Affine::IDENTITY, anchor, anchor];
    cloth.read(&mut out, &state, false);
    assert_eq!(out, vec![anchor, Affine::IDENTITY, anchor, anchor]);
    for (now, reset) in [(0.0, Advanced::New), (FRAME, Advanced::Swung), (FRAME, Advanced::Still)] {
        let (out, was) = step(&cloth, &mut state, anchor, Affine::IDENTITY, now);
        assert_eq!(was, reset);
        assert!(norm(sub(tip(&out), [3.0, 0.0, 2.0])) < 1e-9);
    }
}

#[test]
fn a_chain_lags_its_moving_root_the_frame_before_reads_one_frame_back_and_it_settles_within_a_second_of_stopping() {
    let cloth = chain(Vec::new(), GRAVITY);
    let mut state = cloth.state();
    let moving = walk(&cloth, &mut state, 10, 0.0, |f| at([f64::from(f) * 0.5, 0.0, 0.0]));
    assert!(tip(&moving)[0] < 4.5 - 0.1, "{:?}", tip(&moving));
    let (last, _) = step(&cloth, &mut state, at([4.5, 0.0, 0.0]), Affine::IDENTITY, 10.0 * FRAME);
    let mut before = vec![at([4.5, 0.0, 0.0]); 4];
    cloth.read(&mut before, &state, true);
    assert!(norm(sub(tip(&before), tip(&moving))) < 1e-9 && norm(sub(tip(&last), tip(&moving))) > 1e-3, "{:?} {:?}", tip(&before), tip(&moving));
    let still = walk(&cloth, &mut state, 61, 11.0 * FRAME, |_| at([4.5, 0.0, 0.0]));
    assert!(norm(sub(tip(&still), [4.5, 0.0, 2.0])) < 0.08, "{:?}", tip(&still));
}

#[test]
fn every_bone_of_a_swung_chain_is_drawn_where_its_frame_swung_its_tip_and_from_rows_its_drivers_gave_it_alike() {
    let cloth = chain(Vec::new(), [0.0; 3]);
    let mut state = cloth.state();
    walk(&cloth, &mut state, 3, 0.0, |f| at([f64::from(f) * 3.0, 0.0, 0.0]));
    let anchor = at([9.0, 0.0, 0.0]);
    let mut out = vec![anchor; 4];
    assert_eq!(cloth.advance(&out, None, &mut state, 3.0 * FRAME), Advanced::Swung);
    cloth.read(&mut out, &state, false);
    assert!(norm(sub(out[2].apply([0.0, 0.0, 6.0]), state.tips[0])) < 1e-9 && norm(sub(tip(&out), state.tips[1])) < 1e-9, "{:?} {:?}", tip(&out), state.tips);
    let (mut again, mut swung) = (cloth.state(), vec![anchor; 4]);
    walk(&cloth, &mut again, 3, 0.0, |f| at([f64::from(f) * 3.0, 0.0, 0.0]));
    swung[2] = at([50.0, 0.0, 0.0]);
    swung[3] = at([50.0, 0.0, 0.0]);
    assert_eq!(cloth.advance(&swung, Some(&[anchor, anchor]), &mut again, 3.0 * FRAME), Advanced::Swung);
    assert_eq!(again.tips, state.tips);
}

#[test]
fn a_root_turned_away_from_how_it_hung_hangs_toward_gravity_and_without_gravity_holds_its_turn() {
    for (gravity, sags) in [(GRAVITY, true), ([0.0; 3], false)] {
        let cloth = chain(Vec::new(), gravity);
        let mut state = cloth.state();
        let turned = Affine::about(QUARTER, [0.0, 0.0, 10.0], [0.0, 0.0, 10.0]);
        let out = walk(&cloth, &mut state, 120, 0.0, |f| if f == 0 { Affine::IDENTITY } else { turned });
        let driven = turned.apply([0.0, 0.0, 2.0]);
        assert_eq!(tip(&out)[2] < driven[2] - 0.5, sags, "{:?} {driven:?}", tip(&out));
    }
}

#[test]
fn a_tip_stays_out_of_a_capsule_that_moves_onto_it_and_within_its_cone_of_a_root_jerked_away() {
    let capsule = Capsule { slot: 1, from: [-10.0, 0.0, 2.0], to: [10.0, 0.0, 2.0], radius: 1.5 };
    let cloth = chain(vec![capsule], [0.0; 3]);
    let mut state = cloth.state();
    step(&cloth, &mut state, Affine::IDENTITY, at([0.0, 5.0, 0.0]), 0.0);
    let (out, _) = step(&cloth, &mut state, Affine::IDENTITY, at([0.0, 0.5, 0.0]), FRAME);
    assert!(norm(sub(tip(&out), [tip(&out)[0], 0.5, 2.0])) >= 1.5 - 1e-3, "{:?}", tip(&out));
    let cloth = chain(Vec::new(), [0.0; 3]);
    let mut state = cloth.state();
    let out = walk(&cloth, &mut state, 2, 0.0, |f| at([f64::from(f) * 60.0, 0.0, 0.0]));
    let way = sub(out[2].apply([0.0, 0.0, 6.0]), [60.0, 0.0, 10.0]);
    assert!(way[0].abs() / norm(way) <= 1.0f64.sin() + 1e-9, "{way:?}");
}

#[test]
fn a_frame_after_a_gap_or_a_root_jump_stands_where_its_drivers_put_it_and_says_why() {
    let cloth = chain(Vec::new(), GRAVITY);
    for (now, root, why) in [(5.0 * FRAME + 0.13, [3.0, 0.0, 0.0], Advanced::Gap), (5.0 * FRAME, [3.0 + 101.0, 0.0, 0.0], Advanced::Jump)] {
        let mut state = cloth.state();
        walk(&cloth, &mut state, 5, 0.0, |f| at([f64::from(f) * 0.6, 0.0, 0.0]));
        let (out, was) = step(&cloth, &mut state, at(root), Affine::IDENTITY, now);
        assert_eq!(was, why);
        assert!(norm(sub(tip(&out), [root[0], 0.0, 2.0])) < 1e-9, "{:?}", tip(&out));
        for later in [FRAME / 6.0, FRAME, 3.0 * FRAME] {
            let (out, _) = step(&cloth, &mut state, at(root), Affine::IDENTITY, now + later);
            assert!(norm(sub(tip(&out), [root[0], 0.0, 2.0])) < 1e-9, "{later}: {:?}", tip(&out));
        }
    }
}

#[test]
fn a_chain_that_hangs_from_a_later_bone_ends_nowhere_branches_states_a_tip_inside_or_has_a_capsule_on_its_own_bone_is_refused() {
    let bone = |slot, after, tip| Hung { slot, after, joint: [0.0; 3], swing: swing(tip) };
    let capsule = Capsule { slot: 2, from: [0.0; 3], to: [0.0, 0.0, 1.0], radius: 1.0 };
    assert_eq!(Cloth::new(&[bone(2, Some(0), Some([0.0, 0.0, 1.0]))], Vec::new(), GRAVITY, LIMITS).err(), Some(Unswung::AfterLater { bone: 0 }));
    assert_eq!(Cloth::new(&[bone(2, None, None)], Vec::new(), GRAVITY, LIMITS).err(), Some(Unswung::NoTip { bone: 0 }));
    assert_eq!(Cloth::new(&[bone(2, None, Some([0.0, 0.0, 1.0]))], vec![capsule], GRAVITY, LIMITS).err(), Some(Unswung::OnCloth { capsule: 0 }));
    let hung = |slot, joint: Vec3, tip| Hung { slot, after: Some(0), joint, swing: swing(tip) };
    let root = Hung { slot: 2, after: None, joint: [0.0, 0.0, 9.0], swing: swing(None) };
    assert_eq!(Cloth::new(&[root, hung(3, [0.0; 3], Some([0.0, 0.0, -1.0])), hung(4, [1.0, 0.0, 0.0], Some([1.0, 0.0, -1.0]))], Vec::new(), GRAVITY, LIMITS).err(), Some(Unswung::Branch { bone: 0 }));
    let stated = Hung { swing: swing(Some([0.0, 0.0, 1.0])), ..root };
    assert_eq!(Cloth::new(&[stated, hung(3, [0.0; 3], Some([0.0, 0.0, -1.0]))], Vec::new(), GRAVITY, LIMITS).err(), Some(Unswung::TipInside { bone: 0 }));
}

#[test]
fn a_slanted_bone_turned_about_gravity_stands_where_its_driver_puts_it() {
    let bones = [Hung { slot: 0, after: None, joint: [0.0, 0.0, 10.0], swing: swing(Some([3.0, 0.0, 0.0])) }];
    let cloth = Cloth::new(&bones, Vec::new(), GRAVITY, LIMITS).unwrap();
    let mut state = cloth.state();
    let turned = Affine::about([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]], [0.0, 0.0, 10.0], [0.0, 0.0, 10.0]);
    let mut out = vec![turned];
    for f in 0..120 {
        out = vec![turned];
        cloth.advance(&out, None, &mut state, f64::from(f) * FRAME);
        cloth.read(&mut out, &state, false);
    }
    assert!(norm(sub(out[0].apply([3.0, 0.0, 0.0]), [0.0, 3.0, 0.0])) < 1e-6, "{:?}", out[0].apply([3.0, 0.0, 0.0]));
}

fn ringed(hit: f64) -> (Cloth, State, Vec<Affine>) {
    let bone = |at: usize, x: f64, y: f64| Hung { slot: at, after: None, joint: [x, y, 10.0], swing: Swing { ring: Some(Ring { id: 0 }), ..swing(Some([x, y, 0.0])) } };
    let bones = [bone(0, 5.0, 0.0), bone(1, 0.0, 5.0), bone(2, -5.0, 0.0), bone(3, 0.0, -5.0)];
    let cloth = Cloth::new(&bones, Vec::new(), [0.0; 3], LIMITS).unwrap();
    let mut state = cloth.state();
    let rest = vec![Affine::IDENTITY; 4];
    cloth.advance(&rest, None, &mut state, 0.0);
    state.speeds[0] = [hit, 0.0, 0.0];
    (cloth, state, rest)
}

#[test]
fn a_ring_parted_by_one_chains_kick_shares_it_with_its_neighbours() {
    let (cloth, mut state, rest) = ringed(30.0);
    cloth.advance(&rest, None, &mut state, FRAME);
    let off = |k: usize, at: Vec3| norm(sub(state.tips[k], at));
    assert!(off(1, [0.0, 5.0, 0.0]) > 0.001 && off(0, [5.0, 0.0, 0.0]) < 0.5, "{:?}", state.tips);
    assert!(off(2, [-5.0, 0.0, 0.0]) > 0.5 * off(1, [0.0, 5.0, 0.0]), "{:?}", state.tips);
    let swung = state.speeds.iter().fold([0.0; 3], |all, s| [all[0] + s[0], all[1] + s[1], all[2] + s[2]]);
    assert!(swung[0] < 30.0, "{swung:?}");
}

#[test]
fn a_ring_swinging_as_one_swings_as_chains_with_no_ring_do() {
    let at = |x: f64, y: f64, ring| Hung { slot: 0, after: None, joint: [x, y, 10.0], swing: Swing { ring, ..swing(Some([x, y, 0.0])) } };
    let tied = Some(Ring { id: 0 });
    let bones = |ring| [at(5.0, 0.0, ring), Hung { slot: 1, ..at(0.0, 5.0, ring) }, Hung { slot: 2, ..at(-5.0, 0.0, ring) }];
    let moved = |ring| {
        let cloth = Cloth::new(&bones(ring), Vec::new(), GRAVITY, LIMITS).unwrap();
        let mut state = cloth.state();
        for f in 0..30 {
            cloth.advance(&vec![at_x(f); 3], None, &mut state, f64::from(f) * FRAME);
        }
        state.tips[0]
    };
    assert!(norm(sub(moved(tied), moved(None))) < 1e-9);
}

fn at_x(f: i32) -> Affine {
    at([f64::from(f) * 0.5, 0.0, 0.0])
}

#[test]
fn a_frame_takes_at_most_four_ticks_and_leaves_less_than_one_of_its_time_owed() {
    for thousandths in 1..=200 {
        let due = f64::from(thousandths) / 1000.0;
        let (count, time) = ticks(due);
        let left = due - f64::from(count) * time;
        assert!(count <= 4 && (-1e-8..1.0 / 120.0).contains(&left), "{due}: {count} of {time}");
    }
}

#[test]
fn a_chain_drawn_ten_times_a_second_stays_where_it_settles() {
    let cloth = chain(Vec::new(), GRAVITY);
    let mut state = cloth.state();
    for f in 0..80 {
        step(&cloth, &mut state, at([4.5, 0.0, 0.0]), Affine::IDENTITY, f64::from(f) * 0.1);
    }
    assert!(norm(sub(state.tips[1], [4.5, 0.0, 2.0])) < 0.01, "{:?}", state.tips);
}

#[test]
fn a_chain_on_a_body_that_stands_still_comes_to_rest_at_no_speed_at_all() {
    let cloth = chain(Vec::new(), GRAVITY);
    let mut state = cloth.state();
    walk(&cloth, &mut state, 10, 0.0, |f| at([f64::from(f) * 0.5, 0.0, 0.0]));
    walk(&cloth, &mut state, 600, 10.0 * FRAME, |_| at([4.5, 0.0, 0.0]));
    assert_eq!(state.speeds, [[0.0; 3]; 2]);
}

#[test]
fn a_refusal_names_the_bone_it_is_about_where_it_is_about_one() {
    assert_eq!([Unswung::AfterLater { bone: 3 }, Unswung::NoTip { bone: 4 }, Unswung::TipInside { bone: 5 }, Unswung::Branch { bone: 6 }].map(|u| u.bone()), [3, 4, 5, 6].map(Some));
    assert_eq!((Unswung::Long.bone(), Unswung::OnCloth { capsule: 1 }.bone()), (None, None));
}

#[test]
fn collapsed_targets_use_the_configured_direction_in_zero_gravity() {
    let gravity = super::Gravity::with_down([0.0; 3], [0.0, -2.0, 0.0]).unwrap();
    let b = Hung { slot: 0, after: None, joint: [0.0; 3], swing: swing(Some([0.0, 0.0, -1.0])) };
    let cloth = Cloth::new(&[b], vec![], gravity, LIMITS).unwrap();
    let (tip, aim, way) = cloth.held(&cloth.bones[0], b.joint, b.joint, b.joint, &[]);
    assert_eq!([tip, aim, way], [[0.0, -1.0, 0.0]; 3]);
}
