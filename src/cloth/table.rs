// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! A cloth laid out as the 32-bit words the GPU kernel swings it from: a
//! header, its bones chain by chain, its chains, capsules and rings' rows, every place counted from the set's start. Its
//! tick is in `CLOTH_UNITS` of a microsecond, which it is a whole count of, so no frame's time is rounded.

use super::{Cloth, MOST, OWN, TICK};
use crate::gpu::{GpuError, Kernel, Prepared, cloth::*, float_word, slot_word};

impl Cloth {
    /// Require all features and slots to fit the compute kernel before packing.
    pub fn prepare_gpu(&self) -> Result<Prepared, GpuError> {
        if self.laid.is_some() {
            return Err(GpuError::Drape);
        }
        if self.bones.is_empty() {
            return Err(GpuError::Empty);
        }
        if self.bones.len() > MOST_BONES as usize {
            return Err(GpuError::Bones);
        }
        if self.capsules.len() > MOST_CAPSULES as usize {
            return Err(GpuError::Capsules);
        }
        if self.rows.len() > MOST_ROWS as usize {
            return Err(GpuError::Rows);
        }
        let order: Vec<usize> = (0..self.bones.len())
            .filter(|&k| self.bones[k].after.is_none())
            .flat_map(|root| self.chain(root))
            .collect();
        let place = |bone: usize| order.iter().position(|&k| k == bone).expect("every bone hangs in one chain") as u32;
        let mut w = vec![0; CLOTH_HEADER as usize];
        for &k in &order {
            let (b, s) = (&self.bones[k], &self.springs[k]);
            let row = self.rows.iter().position(|r| r.contains(&k)).map_or(CLOTH_NONE, |r| r as u32);
            w.extend([slot_word(b.slot)?, row]);
            for &value in
                b.joint.iter().chain(&b.tip).chain(&[b.length, b.omega, b.damp, b.cone.0, b.cone.1]).chain(&s.gains())
            {
                w.push(float_word(value)?);
            }
            w.push(place(b.root));
        }
        w[CLOTH_CHAIN_AT as usize] = w.len() as u32;
        let roots: Vec<usize> = (0..order.len()).filter(|&at| self.bones[order[at]].after.is_none()).collect();
        for (n, &first) in roots.iter().enumerate() {
            w.extend([first as u32, (roots.get(n + 1).copied().unwrap_or(order.len()) - first) as u32]);
        }
        w[CLOTH_CAPSULE_AT as usize] = w.len() as u32;
        for c in &self.capsules {
            w.push(slot_word(c.slot)?);
            for &value in c.from.iter().chain(&c.to).chain(&[c.radius]) {
                w.push(float_word(value)?);
            }
        }
        let rows = w.len();
        w[CLOTH_ROW_AT as usize] = rows as u32;
        w.resize(rows + self.rows.len() * RING_ROW_WORDS as usize, 0);
        for (r, row) in self.rows.iter().enumerate() {
            let at = rows + r * RING_ROW_WORDS as usize;
            (w[at + ROW_AT as usize], w[at + ROW_COUNT as usize]) = (w.len() as u32, row.len() as u32);
            w.extend(row.iter().map(|&k| place(k)));
        }
        let head = [
            (CLOTH_BONES, order.len()),
            (CLOTH_CHAINS, roots.len()),
            (CLOTH_CAPSULES, self.capsules.len()),
            (CLOTH_ROWS, self.rows.len()),
        ];
        head.iter().for_each(|&(at, n)| w[at as usize] = n as u32);
        w[CLOTH_GAP as usize] = self.gap_us;
        w[CLOTH_TICK as usize] = (TICK * 1e6 * f64::from(CLOTH_UNITS)).round() as u32;
        w[CLOTH_MOST as usize] = MOST;
        let [x, y, z] = self.gravity;
        let numbers = [
            (CLOTH_JUMP, self.jump),
            (CLOTH_GRAVITY, x),
            (CLOTH_GRAVITY + 1, y),
            (CLOTH_GRAVITY + 2, z),
            (CLOTH_OWN, OWN),
        ];
        for (at, value) in numbers {
            w[at as usize] = float_word(value)?;
        }
        for (i, value) in self.down.iter().enumerate() {
            w[CLOTH_DOWN as usize + i] = float_word(*value)?;
        }
        let state_words =
            KEPT_HEADER + self.bones.len() as u32 * KEPT_BONE_WORDS + self.capsules.len() as u32 * KEPT_CAPSULE_WORDS;
        Ok(Prepared { kernel: Kernel::Cloth, words: w, state_words })
    }

    fn chain(&self, root: usize) -> Vec<usize> {
        std::iter::successors(Some(root), |&at| self.bones.iter().position(|b| b.after == Some(at))).collect()
    }
}

/// Whether every word the pass reads of the set `t` begins with lies in it, its bones' and capsules' slots below
/// `slots`, and every chain and row names bones it holds, a chain whole and after the one before it.
pub fn holds(t: &[u32], slots: u32) -> bool {
    if t.len() < CLOTH_HEADER as usize {
        return false;
    }
    let h = |k: u32| t[k as usize];
    let list = |at: u32, count: u32, size: u32| {
        t.get(at as usize..(at as usize).checked_add((count as usize).checked_mul(size as usize)?)?)
    };
    let bones = h(CLOTH_BONES);
    if bones == 0
        || bones > MOST_BONES
        || h(CLOTH_CHAINS) > bones
        || h(CLOTH_CAPSULES) > MOST_CAPSULES
        || h(CLOTH_ROWS) > MOST_ROWS
    {
        return false;
    }
    // A unit vector packed from f64 should stay within a few f32 ulps of unit length.
    let down_squared: f32 = (0..3).map(|i| f32::from_bits(h(CLOTH_DOWN + i)).powi(2)).sum();
    if !down_squared.is_finite()
        || (down_squared - 1.0).abs() > 8.0 * f32::EPSILON
        || h(CLOTH_CHAIN_AT) != CLOTH_HEADER + bones * CLOTH_BONE_WORDS
        || h(CLOTH_CAPSULE_AT) != h(CLOTH_CHAIN_AT) + h(CLOTH_CHAINS) * CHAIN_WORDS
        || h(CLOTH_ROW_AT) != h(CLOTH_CAPSULE_AT) + h(CLOTH_CAPSULES) * CAPSULE_WORDS
    {
        return false;
    }
    let (Some(all), Some(chains), Some(capsules), Some(rows)) = (
        list(CLOTH_HEADER, bones, CLOTH_BONE_WORDS),
        list(h(CLOTH_CHAIN_AT), h(CLOTH_CHAINS), CHAIN_WORDS),
        list(h(CLOTH_CAPSULE_AT), h(CLOTH_CAPSULES), CAPSULE_WORDS),
        list(h(CLOTH_ROW_AT), h(CLOTH_ROWS), RING_ROW_WORDS),
    ) else {
        return false;
    };
    let follows = chains.chunks(CHAIN_WORDS as usize).try_fold(0u32, |next, c| {
        (c[CHAIN_FIRST as usize] == next && c[CHAIN_COUNT as usize] != 0)
            .then(|| next.checked_add(c[CHAIN_COUNT as usize]))?
    });
    let named = |r: &[u32]| {
        r[ROW_COUNT as usize] != 0
            && r[ROW_COUNT as usize] <= bones
            && list(r[ROW_AT as usize], r[ROW_COUNT as usize], 1).is_some_and(|of| of.iter().all(|&b| b < bones))
    };
    follows == Some(bones)
        && all.chunks(CLOTH_BONE_WORDS as usize).zip(0u32..).all(|(b, at)| {
            b[BONE_SLOT as usize] < slots
                && b[BONE_ROOT as usize] <= at
                && (b[BONE_ROW as usize] == CLOTH_NONE || b[BONE_ROW as usize] < h(CLOTH_ROWS))
        })
        && capsules.chunks(CAPSULE_WORDS as usize).all(|c| c[CAPSULE_SLOT as usize] < slots)
        && rows.chunks(RING_ROW_WORDS as usize).all(named)
}
