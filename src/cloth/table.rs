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
            if c.from != c.to && c.from.map(|x| x as f32) == c.to.map(|x| x as f32) {
                return Err(GpuError::Number);
            }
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
        if !holds(&w, u32::MAX) {
            return Err(GpuError::Number);
        }
        Ok(Prepared { kernel: Kernel::Cloth, words: w, state_words })
    }

    fn chain(&self, root: usize) -> Vec<usize> {
        std::iter::successors(Some(root), |&at| self.bones.iter().position(|b| b.after == Some(at))).collect()
    }
}
