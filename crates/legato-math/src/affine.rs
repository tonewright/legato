// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use crate::{IDENTITY3, Mat3, Quat, Vec3, add, inverse, mat_mul, mat_vec, scale, sub, to_matrix};

/// An affine transform that maps a point `p` to `m * p + t`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Affine {
    /// Linear part in row-major order.
    pub m: Mat3,
    /// Translation in scene units, applied after the linear part.
    pub t: Vec3,
}

impl Affine {
    /// Transform that leaves all points unchanged.
    pub const IDENTITY: Affine = Affine { m: IDENTITY3, t: [0.0; 3] };

    /// Decode three rows with translation in the last column.
    pub fn from_rows(rows: &[[f32; 4]; 3]) -> Affine {
        let r = |i: usize| rows[i].map(f64::from);
        let (a, b, c) = (r(0), r(1), r(2));
        Affine { m: [[a[0], a[1], a[2]], [b[0], b[1], b[2]], [c[0], c[1], c[2]]], t: [a[3], b[3], c[3]] }
    }

    /// Pack three f32 rows with translation in the last column. Conversion may lose precision.
    pub fn rows(&self) -> [[f32; 4]; 3] {
        let row = |i: usize| [self.m[i][0] as f32, self.m[i][1] as f32, self.m[i][2] as f32, self.t[i] as f32];
        [row(0), row(1), row(2)]
    }

    /// Transform a point by the linear part and then add the translation.
    pub fn apply(&self, p: Vec3) -> Vec3 {
        add(mat_vec(&self.m, p), self.t)
    }

    /// Compose two transforms. Apply `other` first, then `self`.
    pub fn then_after(&self, other: &Affine) -> Affine {
        Affine { m: mat_mul(&self.m, &other.m), t: self.apply(other.t) }
    }

    /// Scale along local axes, rotate, then translate by `to`.
    pub fn posed(turn: Quat, to: Vec3, scale: Vec3) -> Affine {
        let m = to_matrix(turn);
        Affine { m: [0, 1, 2].map(|i| [m[i][0] * scale[0], m[i][1] * scale[1], m[i][2] * scale[2]]), t: to }
    }

    /// Apply the linear transform `m` around `pivot` and map that pivot to `to`.
    pub fn about(m: Mat3, pivot: Vec3, to: Vec3) -> Affine {
        Affine { m, t: sub(to, mat_vec(&m, pivot)) }
    }

    /// Scale uniformly around the fixed point `about`.
    pub fn scaled(factor: f64, about: Vec3) -> Affine {
        let m = [[factor, 0.0, 0.0], [0.0, factor, 0.0], [0.0, 0.0, factor]];
        Affine::about(m, about, about)
    }

    /// Invert the transform. Return `None` for a singular or nearly singular matrix or a nonfinite determinant.
    pub fn inverse(&self) -> Option<Affine> {
        let m = inverse(&self.m)?;
        Some(Affine { m, t: scale(mat_vec(&m, self.t), -1.0) })
    }
}
