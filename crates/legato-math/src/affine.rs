// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use crate::{inverse, mat_mul, mat_vec, scale, sub, add, to_matrix, Mat3, Quat, Vec3, IDENTITY3};

/// `x ↦ m·x + t`: what one bone's palette entry does to a vertex in the bind pose.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Affine {
    pub m: Mat3,
    pub t: Vec3,
}

impl Affine {
    pub const IDENTITY: Affine = Affine { m: IDENTITY3, t: [0.0; 3] };

    /// From three rows of four floats representing `p' = row · (p, 1)`.
    pub fn from_rows(rows: &[[f32; 4]; 3]) -> Affine {
        let r = |i: usize| rows[i].map(f64::from);
        let (a, b, c) = (r(0), r(1), r(2));
        Affine { m: [[a[0], a[1], a[2]], [b[0], b[1], b[2]], [c[0], c[1], c[2]]], t: [a[3], b[3], c[3]] }
    }

    pub fn rows(&self) -> [[f32; 4]; 3] {
        let row = |i: usize| [self.m[i][0] as f32, self.m[i][1] as f32, self.m[i][2] as f32, self.t[i] as f32];
        [row(0), row(1), row(2)]
    }

    pub fn apply(&self, p: Vec3) -> Vec3 {
        add(mat_vec(&self.m, p), self.t)
    }

    /// `self ∘ other`: `other` first.
    pub fn then_after(&self, other: &Affine) -> Affine {
        Affine { m: mat_mul(&self.m, &other.m), t: self.apply(other.t) }
    }

    /// A bone's pose as a skeleton states one: a scale along its own axes, then a turn, then a move by `to`.
    pub fn posed(turn: Quat, to: Vec3, scale: Vec3) -> Affine {
        let m = to_matrix(turn);
        Affine { m: [0, 1, 2].map(|i| [m[i][0] * scale[0], m[i][1] * scale[1], m[i][2] * scale[2]]), t: to }
    }

    /// Turn `m` about `pivot`, then move `pivot` to `to`.
    pub fn about(m: Mat3, pivot: Vec3, to: Vec3) -> Affine {
        Affine { m, t: sub(to, mat_vec(&m, pivot)) }
    }

    /// An even scale by `factor` that leaves `about` where it is.
    pub fn scaled(factor: f64, about: Vec3) -> Affine {
        let m = [[factor, 0.0, 0.0], [0.0, factor, 0.0], [0.0, 0.0, factor]];
        Affine::about(m, about, about)
    }

    /// The transform undoing this one; none for one that flattens space or is not finite.
    pub fn inverse(&self) -> Option<Affine> {
        let m = inverse(&self.m)?;
        Some(Affine { m, t: scale(mat_vec(&m, self.t), -1.0) })
    }
}
