// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use crate::{IDENTITY3, Mat3, Vec3, column};

/// The largest eigenvalue of the symmetric matrix `a`, in closed form (Smith 1961): within a ten-millionth of the
/// matrix's size, where [`symmetric_eigen`] turns the matrix until it is diagonal.
pub fn largest_eigenvalue(a: &Mat3) -> f64 {
    let middle = (a[0][0] + a[1][1] + a[2][2]) / 3.0;
    let off = a[0][1] * a[0][1] + a[0][2] * a[0][2] + a[1][2] * a[1][2];
    let on = [a[0][0] - middle, a[1][1] - middle, a[2][2] - middle];
    let spread = ((on.iter().map(|x| x * x).sum::<f64>() + 2.0 * off) / 6.0).sqrt();
    if spread == 0.0 {
        return middle;
    }
    let [x, y, z] = on;
    let det = x * (y * z - a[1][2] * a[1][2]) - a[0][1] * (a[0][1] * z - a[1][2] * a[0][2])
        + a[0][2] * (a[0][1] * a[1][2] - y * a[0][2]);
    let turn = (det / (2.0 * spread * spread * spread)).clamp(-1.0, 1.0).acos() / 3.0;
    middle + 2.0 * spread * turn.cos()
}

/// Eigenvalues of a symmetric matrix, largest first, and their unit eigenvectors, by cyclic Jacobi rotations.
pub fn symmetric_eigen(a: &Mat3) -> ([f64; 3], [Vec3; 3]) {
    let mut a = *a;
    let mut v = IDENTITY3;
    for _ in 0..64 {
        let off = a[0][1] * a[0][1] + a[0][2] * a[0][2] + a[1][2] * a[1][2];
        if off < 1e-30 {
            break;
        }
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            if a[p][q].abs() < 1e-300 {
                continue;
            }
            let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
            let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
            let t = if theta == 0.0 { 1.0 } else { t };
            let c = 1.0 / (t * t + 1.0).sqrt();
            let s = t * c;
            for row in a.iter_mut() {
                let (akp, akq) = (row[p], row[q]);
                row[p] = c * akp - s * akq;
                row[q] = s * akp + c * akq;
            }
            let (top, bottom) = a.split_at_mut(q);
            for (x, y) in top[p].iter_mut().zip(&mut bottom[0]) {
                let (apk, aqk) = (*x, *y);
                *x = c * apk - s * aqk;
                *y = s * apk + c * aqk;
            }
            for row in v.iter_mut() {
                let (vp, vq) = (row[p], row[q]);
                row[p] = c * vp - s * vq;
                row[q] = s * vp + c * vq;
            }
        }
    }
    let mut order = [0, 1, 2];
    order.sort_by(|&i, &j| a[j][j].total_cmp(&a[i][i]));
    (order.map(|i| a[i][i]), order.map(|i| column(&v, i)))
}
