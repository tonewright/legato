// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Which bones of a cloth share their swing: the chains a ring names, row by row at the same share of their length.

use std::collections::BTreeMap;

use super::Hung;
use legato_math::{Vec3, add, cross, dot, norm, scale, sub, unit};

struct Chain {
    rows: Vec<(usize, f64)>,
}

fn down(bones: &[Hung], child: &[Option<usize>], root: usize) -> Chain {
    let (mut rows, mut far, mut at) = (vec![(root, 0.0)], 0.0, root);
    while let Some(next) = child[at] {
        far += norm(sub(bones[next].joint, bones[at].joint));
        rows.push((next, far));
        at = next;
    }
    Chain { rows: rows.into_iter().map(|(b, d)| (b, d / f64::max(far, 1e-9))).collect() }
}

pub(super) fn rows(bones: &[Hung]) -> Vec<Vec<usize>> {
    if !bones.iter().any(|b| b.after.is_none() && b.swing.ring.is_some()) {
        return Vec::new();
    }
    let mut child = vec![None; bones.len()];
    for (index, b) in bones.iter().enumerate() {
        if let Some(parent) = b.after {
            child[parent] = Some(index);
        }
    }
    let mut rings: BTreeMap<u32, Vec<Chain>> = BTreeMap::new();
    for (at, b) in bones.iter().enumerate().filter(|(_, b)| b.after.is_none()) {
        if let Some(ring) = b.swing.ring {
            rings.entry(ring.id).or_default().push(down(bones, &child, at));
        }
    }
    let mut rows = Vec::new();
    for chains in rings.values() {
        let Some(longest) = chains.iter().max_by_key(|c| c.rows.len()) else { continue };
        let mut sharing: Vec<Vec<usize>> = vec![Vec::new(); longest.rows.len()];
        for &(bone, share) in chains.iter().flat_map(|c| &c.rows) {
            let high = longest.rows.partition_point(|&(_, fraction)| fraction < share);
            let low = high.saturating_sub(1);
            let row = if high == longest.rows.len() || share - longest.rows[low].1 <= longest.rows[high].1 - share {
                low
            } else {
                high
            };
            sharing[row].push(bone);
        }
        rows.extend(sharing.into_iter().filter(|row| row.len() > 1));
    }
    rows
}

/// Two bones of a row whose strands hang side by side.
pub(super) type Hoop = (usize, usize);

// A gap this many times the row's middle one is an opening, a coat's front, that no cloth spans.
const OPEN: f64 = 2.5;

/// The bones beside each other around each of `rows`, whose bones end at `tips` and hang along `down`.
pub(super) fn hoops(rows: &[Vec<usize>], tips: &[Vec3], down: Vec3) -> Vec<Hoop> {
    let across = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]
        .into_iter()
        .filter_map(|a| unit(cross(down, a)))
        .next()
        .unwrap_or([1.0, 0.0, 0.0]);
    let beside = cross(down, across);
    let mut hoops = Vec::new();
    for row in rows {
        let middle = scale(row.iter().fold([0.0; 3], |at, &k| add(at, tips[k])), 1.0 / row.len() as f64);
        let around = |k: usize| {
            let off = sub(tips[k], middle);
            dot(off, beside).atan2(dot(off, across))
        };
        let mut on: Vec<usize> = row.clone();
        on.sort_by(|&a, &b| around(a).total_cmp(&around(b)));
        let last = if on.len() > 2 { on.len() } else { 1 };
        let each: Vec<(Hoop, f64)> =
            (0..last).map(|i| (on[i], on[(i + 1) % on.len()])).map(|h| (h, norm(sub(tips[h.0], tips[h.1])))).collect();
        let mut wide: Vec<f64> = each.iter().map(|e| e.1).collect();
        wide.sort_by(f64::total_cmp);
        let open = OPEN * wide[wide.len() / 2];
        hoops.extend(each.into_iter().filter(|e| e.1 <= open).map(|e| e.0));
    }
    hoops
}

#[cfg(test)]
#[path = "ring_tests.rs"]
mod tests;
