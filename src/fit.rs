// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! A chain's cloth inferred from its joints at rest and the mesh's vertices: where it ends, how it swings, and the
//! capsules it is pushed out of.

use crate::{cloth::Gravity, collision::Capsule};
use legato_math::{Mat3, Vec3, add, dot, norm, on_segment, scale, sub, symmetric_eigen, unit};

/// One vertex at rest: the palette slot holding half or more of its weight, where one does, and whether it weighs any
/// bone of the chain.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Seen {
    /// Bind-space vertex position in scene units.
    pub at: Vec3,
    /// Slot carrying at least half the weight, if present.
    pub dominant: Option<usize>,
    /// Whether any chain bone influences the vertex.
    pub on_chain: bool,
}

/// What a chain swings by: its last bone's tip, each bone's stiffness in hertz and damping, and its capsules.
#[derive(Clone, Debug, PartialEq)]
pub struct Fitted {
    /// Estimated terminal endpoint in bind space.
    pub tip: Vec3,
    /// Frequency in hertz and damping ratio for each bone in input order.
    pub swings: Vec<(f64, f64)>,
    /// Estimated rest-space obstacles attached to the surrounding rig.
    pub capsules: Vec<Capsule>,
}

const FEWEST: usize = 8;
const SETTLED: f64 = 1.0;

// A strand in no ring has no neighbour to part from; past a half right angle it folds up over what it hangs from.
const LONE: f64 = std::f64::consts::FRAC_PI_4;

/// Per-segment cone angle in radians. A ring limits the total angle by its width relative to the
/// chain length. A free strand shares a total angle of 45 degrees across its segments.
pub fn cone(rows: usize, length: f64, width: Option<f64>) -> f64 {
    width.map_or(LONE, |w| (w / length.max(1e-6)).atan()) / rows.max(1) as f64
}

/// Infer a chain from one unique slot per joint. Empty, mismatched, nonfinite or degenerate inputs
/// return `None`. Without a measured tip, the last segment repeats the previous length if available.
pub fn fit(joints: &[Vec3], slots: &[usize], seen: &[Seen], gravity: impl Into<Gravity>) -> Option<Fitted> {
    if joints.is_empty()
        || joints.len() != slots.len()
        || joints.iter().chain(seen.iter().map(|v| &v.at)).any(|p| !norm(*p).is_finite())
        || joints.windows(2).any(|p| norm(sub(p[1], p[0])) <= 1e-6)
    {
        return None;
    }
    let Gravity { acceleration, down } = gravity.into();
    let pull = norm(acceleration);
    if !pull.is_finite() {
        return None;
    }
    let down = unit(acceleration).unwrap_or(down);
    let last = joints.len() - 1;
    let way = last.checked_sub(1).and_then(|p| unit(sub(joints[last], joints[p]))).unwrap_or(down);
    let reach = seen
        .iter()
        .filter(|v| v.dominant == Some(slots[last]))
        .map(|v| dot(sub(v.at, joints[last]), way))
        .fold(0.0f64, f64::max);
    let before = last.checked_sub(1).map_or(0.0, |p| norm(sub(joints[last], joints[p])));
    let tip = add(*joints.get(last)?, scale(way, if reach > 0.0 { reach } else { before }));
    if !norm(tip).is_finite() || norm(sub(tip, joints[last])) <= 1e-6 {
        return None;
    }
    let mut ids = std::collections::BTreeSet::new();
    if !slots.iter().all(|slot| ids.insert(*slot)) {
        return None;
    }
    let swings = joints
        .iter()
        .map(|j| {
            let omega = (pull / norm(sub(tip, *j)).max(1e-6)).sqrt();
            (omega / std::f64::consts::TAU, (20.0f64.ln() / (omega * SETTLED)).min(1.0))
        })
        .collect();
    let tips: Vec<Vec3> = joints.iter().skip(1).copied().chain([tip]).collect();
    let length: f64 = joints.iter().zip(&tips).map(|(j, t)| norm(sub(*t, *j))).sum();
    let mut by_slot: std::collections::BTreeMap<usize, Vec<Vec3>> = std::collections::BTreeMap::new();
    for v in seen.iter().filter(|v| !v.on_chain) {
        if let Some(slot) = v.dominant.filter(|id| !ids.contains(id)) {
            by_slot.entry(slot).or_default().push(v.at);
        }
    }
    let mut capsules = Vec::new();
    for (slot, points) in by_slot {
        let near = |p: &Vec3| {
            joints.iter().zip(&tips).map(|(j, t)| norm(sub(*p, on_segment(*j, *t, *p)))).fold(f64::INFINITY, f64::min)
        };
        if points.len() < FEWEST || !points.iter().any(|p| near(p) <= length) {
            continue;
        }
        let Some((from, to, radius)) = axis(&points) else { continue };
        let clear = tips.iter().map(|t| norm(sub(*t, on_segment(from, to, *t)))).fold(f64::INFINITY, f64::min);
        if radius.min(clear) > 0.0 {
            capsules.push(Capsule { slot, from, to, radius: radius.min(clear) });
        }
    }
    Some(Fitted { tip, swings, capsules })
}

fn axis(points: &[Vec3]) -> Option<(Vec3, Vec3, f64)> {
    let n = points.len() as f64;
    let mean = scale(points.iter().fold([0.0; 3], |a, p| add(a, *p)), 1.0 / n);
    let mut spread: Mat3 = [[0.0; 3]; 3];
    for p in points {
        let d = sub(*p, mean);
        for (i, row) in spread.iter_mut().enumerate() {
            for (j, cell) in row.iter_mut().enumerate() {
                *cell += d[i] * d[j] / n;
            }
        }
    }
    let (values, vectors) = symmetric_eigen(&spread);
    if values[0].is_nan() || values[0] <= 0.0 {
        return None;
    }
    let uneven = |axis: Vec3| {
        let off: Vec<f64> =
            points.iter().map(|p| norm(sub(sub(*p, mean), scale(axis, dot(sub(*p, mean), axis))))).collect();
        let middle = off.iter().sum::<f64>() / n;
        off.iter().map(|d| (d - middle) * (d - middle)).sum::<f64>()
    };
    let axis = vectors.into_iter().filter_map(unit).min_by(|a, b| uneven(*a).total_cmp(&uneven(*b)))?;
    let mut along: Vec<f64> = points.iter().map(|p| dot(sub(*p, mean), axis)).collect();
    along.sort_by(f64::total_cmp);
    let share = |q: f64| along[((along.len() - 1) as f64 * q).round() as usize];
    let (from, to) = (add(mean, scale(axis, share(0.05))), add(mean, scale(axis, share(0.95))));
    let mut off: Vec<f64> = points.iter().map(|p| norm(sub(*p, on_segment(from, to, *p)))).collect();
    off.sort_by(f64::total_cmp);
    Some((from, to, off[off.len() / 2]))
}

#[cfg(test)]
#[path = "fit_tests.rs"]
mod tests;
