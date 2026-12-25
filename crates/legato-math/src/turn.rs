// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Turns as unit quaternions, `w, x, y, z` with `w` at least zero where a matrix gives one.

use crate::{Mat3, Vec3, cross, dot, mat_mul, mat_vec, scale, sub, transpose, unit};

/// A turn: `w, x, y, z`, unit.
pub type Quat = [f64; 4];

/// Identity rotation in scalar-first order.
pub const NO_TURN: Quat = [1.0, 0.0, 0.0, 0.0];

/// Hamilton product. For unit rotations, apply b first and then a.
pub fn mul(a: Quat, b: Quat) -> Quat {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
}

/// Negate the vector part. For a unit quaternion this reverses the turn.
pub fn conjugate(q: Quat) -> Quat {
    [q[0], -q[1], -q[2], -q[3]]
}

/// Scale to unit length, falling back to identity below a norm of 1e-12.
pub fn normalised(q: Quat) -> Quat {
    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if n < 1e-12 { NO_TURN } else { q.map(|c| c / n) }
}

/// Convert a unit quaternion to a row-major rotation matrix.
pub fn to_matrix(q: Quat) -> Mat3 {
    let [w, x, y, z] = normalised(q);
    [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ]
}

/// The turn of `m`, a turn times a scale along its own axes (a bone's, a node's): its columns made square to the first
/// in order, a mirror taken as the first column's scale turned negative. Exact for such a matrix and cheap enough for a
/// frame; [`nearest`](crate::nearest) is the turn nearest any matrix.
pub fn from_matrix(m: &Mat3) -> Quat {
    let mut columns = [0, 1, 2].map(|c| [m[0][c], m[1][c], m[2][c]]);
    if dot(columns[0], cross(columns[1], columns[2])) < 0.0 {
        columns[0] = scale(columns[0], -1.0);
    }
    let x = unit(columns[0]).unwrap_or([1.0, 0.0, 0.0]);
    let y = unit(sub(columns[1], scale(x, dot(x, columns[1])))).unwrap_or([0.0, 1.0, 0.0]);
    let z = cross(x, y);
    let r = [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]];
    let trace = r[0][0] + r[1][1] + r[2][2];
    let q = if trace > 0.0 {
        let s = (trace + 1.0).sqrt() * 2.0;
        [0.25 * s, (r[2][1] - r[1][2]) / s, (r[0][2] - r[2][0]) / s, (r[1][0] - r[0][1]) / s]
    } else if r[0][0] > r[1][1] && r[0][0] > r[2][2] {
        let s = (1.0 + r[0][0] - r[1][1] - r[2][2]).sqrt() * 2.0;
        [(r[2][1] - r[1][2]) / s, 0.25 * s, (r[0][1] + r[1][0]) / s, (r[0][2] + r[2][0]) / s]
    } else if r[1][1] > r[2][2] {
        let s = (1.0 + r[1][1] - r[0][0] - r[2][2]).sqrt() * 2.0;
        [(r[0][2] - r[2][0]) / s, (r[0][1] + r[1][0]) / s, 0.25 * s, (r[1][2] + r[2][1]) / s]
    } else {
        let s = (1.0 + r[2][2] - r[0][0] - r[1][1]).sqrt() * 2.0;
        [(r[1][0] - r[0][1]) / s, (r[0][2] + r[2][0]) / s, (r[1][2] + r[2][1]) / s, 0.25 * s]
    };
    let q = normalised(q);
    if q[0] < 0.0 { q.map(|c| -c) } else { q }
}

/// The turn nearest `m` in least squares, by its singular vectors: a direction `m` flattens is completed from the others,
/// and a mirror is undone on its weakest direction, as a turn never mirrors; none where `m` moves nothing.
pub fn nearest(m: &Mat3) -> Option<Mat3> {
    let (_, v) = crate::symmetric_eigen(&mat_mul(&transpose(m), m));
    let (v0, v1) = (v[0], v[1]);
    let u0 = unit(mat_vec(m, v0))?;
    let along = mat_vec(m, v1);
    let side = if u0[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
    let u1 = unit(sub(along, scale(u0, dot(along, u0)))).or_else(|| unit(cross(u0, side)))?;
    let (v2, u2) = (cross(v0, v1), cross(u0, u1));
    Some(std::array::from_fn(|i| std::array::from_fn(|j| u0[i] * v0[j] + u1[i] * v1[j] + u2[i] * v2[j])))
}

/// The turn by `angle` radians about the unit `axis`.
pub fn around(axis: Vec3, angle: f64) -> Quat {
    let (s, c) = (angle / 2.0).sin_cos();
    [c, axis[0] * s, axis[1] * s, axis[2] * s]
}

/// The least turn taking direction `a` onto direction `b`.
pub fn between(a: Vec3, b: Vec3) -> Quat {
    let (Some(a), Some(b)) = (unit(a), unit(b)) else { return NO_TURN };
    let d = dot(a, b);
    if d < -1.0 + 1e-9 {
        let side = if a[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
        let axis = unit(cross(a, side)).unwrap_or([0.0, 0.0, 1.0]);
        return [0.0, axis[0], axis[1], axis[2]];
    }
    let c = cross(a, b);
    normalised([1.0 + d, c[0], c[1], c[2]])
}

/// The matrix of `between`, for an `a` and a `b` already of unit length.
pub fn turning(a: Vec3, b: Vec3) -> Mat3 {
    let d = dot(a, b);
    if d < -1.0 + 1e-9 {
        return to_matrix(between(a, b));
    }
    let c = cross(a, b);
    let [x, y, z] = scale(c, 1.0 / (1.0 + d));
    [
        [d + x * c[0], x * c[1] - c[2], x * c[2] + c[1]],
        [y * c[0] + c[2], d + y * c[1], y * c[2] - c[0]],
        [z * c[0] - c[1], z * c[1] + c[0], d + z * c[2]],
    ]
}

/// The turn a share `t` of the way from `a` to `b`, the short way round.
pub fn slerp(a: Quat, b: Quat, t: f64) -> Quat {
    let mut b = b;
    let mut d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    if d < 0.0 {
        b = b.map(|c| -c);
        d = -d;
    }
    if d > 0.9995 {
        return normalised([0, 1, 2, 3].map(|i| a[i] + t * (b[i] - a[i])));
    }
    let theta = d.min(1.0).acos();
    let (sa, sb) = (((1.0 - t) * theta).sin() / theta.sin(), (t * theta).sin() / theta.sin());
    normalised([0, 1, 2, 3].map(|i| sa * a[i] + sb * b[i]))
}

/// `q`'s roll about `axis` alone.
pub fn twist(q: Quat, axis: Vec3) -> Quat {
    let Some(a) = unit(axis) else { return NO_TURN };
    let along = scale(a, dot([q[1], q[2], q[3]], a));
    normalised([q[0], along[0], along[1], along[2]])
}

/// `q` less its roll about `axis`.
pub fn swing(q: Quat, axis: Vec3) -> Quat {
    let Some(a) = unit(axis) else { return q };
    let along = scale(a, dot([q[1], q[2], q[3]], a));
    let twist = [q[0], along[0], along[1], along[2]];
    let n = (twist.iter().map(|c| c * c).sum::<f64>()).sqrt();
    if n < 1e-9 {
        return q;
    }
    mul(q, conjugate(twist.map(|c| c / n)))
}

/// The turn that best takes each of `from` onto its pair in `to`, by least squares (Kabsch), with no mirror; none where
/// the pairs give no direction to turn.
pub fn fitted(from: &[Vec3], to: &[Vec3]) -> Option<Mat3> {
    let mut h = [[0.0; 3]; 3];
    for (a, b) in from.iter().zip(to) {
        for (i, row) in h.iter_mut().enumerate() {
            for (j, cell) in row.iter_mut().enumerate() {
                *cell += b[i] * a[j];
            }
        }
    }
    nearest(&h)
}
