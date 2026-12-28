// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Convert sampled signals into bind-space corrections and compose with spring motion.
use super::{
    Channel, Mapping,
    signal::{Signal, inverse},
};
use crate::soft::{Made, Moved, NOTHING, shown_weighted};
use legato_math::{Affine, Mat3, Vec3, add, dot, mat_mul, mat_vec, scale, sub};

impl Channel {
    #[inline]
    fn output(&self, s: &Signal) -> Vec3 {
        let (pose, lag) = self.terms.split_at(self.pose_len);
        let mut v = [0.; 3];
        let mut accumulate = |maps: &[Mat3], inputs: &[Vec3; 2]| {
            if let Some(m) = maps.first() {
                v = add(v, mat_vec(m, inputs[0]));
                if let Some(m) = maps.get(1) {
                    v = add(v, mat_vec(m, inputs[1]));
                }
            }
        };
        accumulate(pose, &s.pose);
        accumulate(lag, &s.lag);
        std::array::from_fn(|i| v[i].clamp(-self.limit[i], self.limit[i]))
    }
}

// B diag(growth) Bᵀ is symmetric. Keep the six distinct entries in bind
// space so every target can still apply its own weight, pivot and animation.
#[derive(Default, Debug, Clone, Copy)]
struct Growth {
    diagonal: Vec3,
    cross_terms: Vec3,
}

impl Growth {
    #[inline]
    fn rotated(basis: &Mat3, growth: Vec3) -> Self {
        let entry = |i: usize, j: usize| {
            let v = std::array::from_fn(|k| basis[i][k] * growth[k]);
            dot(v, basis[j])
        };
        Self { diagonal: std::array::from_fn(|i| entry(i, i)), cross_terms: [entry(0, 1), entry(0, 2), entry(1, 2)] }
    }

    #[inline]
    fn matrix(&self, weight: f64) -> Mat3 {
        let [x, y, z] = scale(self.diagonal, weight);
        let [xy, xz, yz] = scale(self.cross_terms, weight);
        [[x, xy, xz], [xy, y, yz], [xz, yz, z]]
    }
}

#[derive(Default, Debug, Clone, Copy)]
pub(super) struct Correction {
    offset: Vec3,
    growth: Growth,
    aligned: bool,
    scaled: bool,
    gate: f32,
    translated: bool,
}

// A completed row normally bypasses its fallback. Keep just the original
// scale components so a changed input can recreate the exact same correction.
#[derive(Default, Debug, Clone, Copy)]
pub(super) struct Response {
    offset: Vec3,
    size: Vec3,
    gate: f32,
}

impl Mapping {
    #[inline]
    pub(super) fn sample(&self, s: &Signal, gated: bool) -> Response {
        let gate = if gated { s.gate } else { 1. };
        if !s.valid || gate == 0. {
            return Response { gate, ..Response::default() };
        }
        let offset = self.translation.as_ref().map_or([0.; 3], |m| m.output(s));
        let size =
            if self.same_map { offset } else { self.scale.as_ref().map_or([0.; 3], |(_, channel)| channel.output(s)) };
        Response { offset, size, gate }
    }

    #[inline]
    pub(super) fn correction(&self, response: Response) -> Correction {
        let Response { offset, size, gate } = response;
        let scaled = size != [0.; 3];
        let aligned = self.aligned || !scaled;
        let growth = match &self.scale {
            Some((basis, _)) if !aligned => Growth::rotated(basis, size),
            _ => Growth { diagonal: size, ..Growth::default() },
        };
        Correction { offset, growth, gate, aligned, scaled, translated: offset != [0.; 3] }
    }
}

impl Correction {
    // Without a parent or spring the output is P composed with the bind
    // correction. Compute its delta directly, including for additive rows.
    #[inline]
    pub(super) fn direct(&self, b: &Made, p: &Affine) -> Option<Affine> {
        let w = f64::from(self.gate * b.influence);
        if w == 0. || !(self.translated || self.scaled) {
            return None;
        }
        // Aligned scale about the pivot only changes the diagonal and translation.
        if self.aligned && p.m == legato_math::IDENTITY3 {
            let mut row = if b.adds.is_some() { NOTHING } else { *p };
            for i in 0..3 {
                let growth = self.growth.diagonal[i] * w;
                row.m[i][i] += growth;
                row.t[i] += self.offset[i] * w - growth * b.joint[i];
            }
            return Some(row);
        }
        let mut delta = Affine { t: mat_vec(&p.m, scale(self.offset, w)), ..NOTHING };
        if self.scaled && inverse(&p.m).is_some() {
            if self.aligned {
                let amount = scale(self.growth.diagonal, w);
                for (dst, src) in delta.m.iter_mut().zip(p.m) {
                    *dst = std::array::from_fn(|j| src[j] * amount[j]);
                }
            } else {
                delta.m = mat_mul(&p.m, &self.growth.matrix(w));
            }
            delta.t = sub(delta.t, mat_vec(&delta.m, b.joint));
        }
        if b.adds.is_none() {
            for (r, src) in delta.m.iter_mut().zip(p.m) {
                *r = add(*r, src);
            }
            delta.t = add(delta.t, p.t);
        }
        Some(delta)
    }

    #[inline]
    pub(super) fn apply(&self, b: &Made, p: &Affine, way: Vec3) -> Moved {
        let weight = b.influence * self.gate;
        if weight == 0. {
            return Moved::IDENTITY;
        }
        let mut own = shown_weighted::<true>(b, p, way, weight);
        let weight = f64::from(weight);
        if self.translated {
            own.to = add(own.from, mat_vec(&own.m, mat_vec(&p.m, scale(self.offset, weight))));
        }
        if !self.scaled {
            return own;
        }
        let delta = if p.m == legato_math::IDENTITY3 {
            if self.aligned {
                let amount = scale(self.growth.diagonal, weight);
                for row in &mut own.m {
                    for (element, size) in row.iter_mut().zip(amount) {
                        *element *= 1. + size;
                    }
                }
                return own;
            }
            mat_mul(&own.m, &self.growth.matrix(weight))
        } else {
            let Some(inv) = inverse(&p.m) else { return own };
            let posed = mat_mul(&own.m, &p.m);
            mat_mul(&mat_mul(&posed, &self.growth.matrix(weight)), &inv)
        };
        for (r, v) in own.m.iter_mut().zip(delta) {
            *r = add(*r, v);
        }
        own
    }
}
