// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use crate::{Vec3, add, dot, scale, sub};

/// The point of the segment from `a` to `z` nearest `p`.
pub fn on_segment(a: Vec3, z: Vec3, p: Vec3) -> Vec3 {
    let ab = sub(z, a);
    let len = dot(ab, ab);
    let t = if len > 0.0 { (dot(sub(p, a), ab) / len).clamp(0.0, 1.0) } else { 0.0 };
    add(a, scale(ab, t))
}

/// The point of the triangle `t` nearest `p`, and its barycentric weights there.
pub fn closest(p: Vec3, t: [Vec3; 3]) -> (Vec3, [f64; 3]) {
    let (ab, ac, ap) = (sub(t[1], t[0]), sub(t[2], t[0]), sub(p, t[0]));
    let (d1, d2) = (dot(ab, ap), dot(ac, ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return (t[0], [1.0, 0.0, 0.0]);
    }
    let bp = sub(p, t[1]);
    let (d3, d4) = (dot(ab, bp), dot(ac, bp));
    if d3 >= 0.0 && d4 <= d3 {
        return (t[1], [0.0, 1.0, 0.0]);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return (add(t[0], scale(ab, v)), [1.0 - v, v, 0.0]);
    }
    let cp = sub(p, t[2]);
    let (d5, d6) = (dot(ab, cp), dot(ac, cp));
    if d6 >= 0.0 && d5 <= d6 {
        return (t[2], [0.0, 0.0, 1.0]);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return (add(t[0], scale(ac, w)), [1.0 - w, 0.0, w]);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (add(t[1], scale(sub(t[2], t[1]), w)), [0.0, 1.0 - w, w]);
    }
    let denom = 1.0 / (va + vb + vc);
    let (v, w) = (vb * denom, vc * denom);
    (add(t[0], add(scale(ab, v), scale(ac, w))), [1.0 - v - w, v, w])
}
