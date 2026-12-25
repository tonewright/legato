// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use super::{hoops, rows};
use crate::cloth::{Hung, Ring, Swing};

fn strand(bones: &mut Vec<Hung>, at: [f64; 2], rows: usize, ring: Ring) {
    let first = bones.len();
    let step = 30.0 / rows as f64;
    for k in 0..rows {
        let joint = [at[0], at[1], 60.0 - k as f64 * step];
        let swing = Swing {
            stiff: 1.0,
            damp: 1.0,
            cone: 1.0,
            tip: (k + 1 == rows).then_some([at[0], at[1], 30.0]),
            ring: (k == 0).then_some(ring),
        };
        bones.push(Hung { slot: bones.len() + 10, after: k.checked_sub(1).map(|p| first + p), joint, swing });
    }
}

#[test]
fn a_ring_shares_each_row_across_all_its_chains_in_the_order_they_were_stated() {
    let mut bones = Vec::new();
    for at in [[10.0, 0.0], [0.0, 10.0], [-10.0, 0.0]] {
        strand(&mut bones, at, 2, Ring { id: 3 });
    }
    assert_eq!(rows(&bones), [[0, 2, 4], [1, 3, 5]]);
}

#[test]
fn chains_of_different_rows_share_at_the_same_share_of_their_length() {
    let mut bones = Vec::new();
    strand(&mut bones, [10.0, 0.0], 3, Ring { id: 0 });
    strand(&mut bones, [0.0, 10.0], 5, Ring { id: 0 });
    assert_eq!(rows(&bones), [[0, 3], [1, 5], [2, 7]]);
}

#[test]
fn two_rings_share_apart_and_a_chain_no_ring_names_shares_with_nothing() {
    let mut bones = Vec::new();
    for at in [[10.0, 0.0], [0.0, 10.0]] {
        strand(&mut bones, at, 1, Ring { id: 1 });
    }
    for at in [[10.0, 5.0], [0.0, 5.0]] {
        strand(&mut bones, at, 1, Ring { id: 2 });
    }
    let lone = Hung { swing: Swing { ring: None, ..bones[0].swing }, ..bones[0] };
    bones.push(lone);
    assert_eq!(rows(&bones), [[0, 1], [2, 3]]);
}

#[test]
fn a_row_is_joined_around_in_order_whatever_order_its_chains_were_stated_in_and_not_across_an_opening() {
    let around =
        |degrees: &[f64]| degrees.iter().map(|d| [d.to_radians().cos(), d.to_radians().sin(), 0.0]).collect::<Vec<_>>();
    let joined = |degrees: &[f64]| {
        let mut hoops = hoops(&[(0..degrees.len()).collect()], &around(degrees), [0.0, 0.0, -1.0]);
        hoops.iter_mut().for_each(|h| *h = (h.0.min(h.1), h.0.max(h.1)));
        hoops.sort_unstable();
        hoops
    };
    assert_eq!(joined(&[0.0, 180.0, 90.0, 270.0]), [(0, 2), (0, 3), (1, 2), (1, 3)]);
    assert_eq!(joined(&[60.0, 90.0, 120.0, 150.0]), [(0, 1), (1, 2), (2, 3)]);
    assert_eq!(joined(&[10.0, 20.0]), [(0, 1)]);
}
