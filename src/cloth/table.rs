// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! A cloth laid out as the 32-bit words the GPU kernel swings it from: a
//! header, its bones chain by chain, its chains, capsules and rings' rows, every place counted from the set's start. Its
//! tick is in `CLOTH_UNITS` of a microsecond, which it is a whole count of, so no frame's time is rounded.

use super::{Cloth, BONES, LONGEST_GAP, MOST, OWN, TICK};

layout! {
    CLOTH_BONES = 0;
    CLOTH_CHAINS = 1;
    CLOTH_CAPSULES = 2;
    CLOTH_ROWS = 3;
    CLOTH_CHAIN_AT = 4;
    CLOTH_CAPSULE_AT = 5;
    CLOTH_ROW_AT = 6;
    CLOTH_GAP = 7;
    CLOTH_JUMP = 8;
    CLOTH_GRAVITY = 9;
    CLOTH_TICK = 12;
    CLOTH_MOST = 13;
    CLOTH_OWN = 14;
    CLOTH_HEADER = 15;
    BONE_SLOT = 0;
    BONE_ROW = 1;
    BONE_JOINT = 2;
    BONE_TIP = 5;
    BONE_LENGTH = 8;
    BONE_OMEGA = 9;
    BONE_DAMP = 10;
    BONE_WIDE = 11;
    BONE_ALONG = 12;
    BONE_SPRING = 13;
    BONE_ROOT = 18;
    CLOTH_BONE_WORDS = 19;
    CHAIN_FIRST = 0;
    CHAIN_COUNT = 1;
    CHAIN_WORDS = 2;
    CAPSULE_SLOT = 0;
    CAPSULE_FROM = 1;
    CAPSULE_TO = 4;
    CAPSULE_RADIUS = 7;
    CAPSULE_WORDS = 8;
    ROW_AT = 0;
    ROW_COUNT = 1;
    RING_ROW_WORDS = 2;
    KEPT_STOOD = 0;
    KEPT_TIME = 1;
    KEPT_OWED = 2;
    KEPT_ORIGIN = 3;
    KEPT_HEADER = 6;
    KEPT_TIP = 0;
    KEPT_SPEED = 3;
    KEPT_SHARE = 6;
    KEPT_AIM = 9;
    KEPT_TARGET = 12;
    KEPT_TURN = 15;
    KEPT_JOINT = 24;
    KEPT_DRIVEN = 27;
    KEPT_PULL = 30;
    KEPT_SHOWN = 33;
    KEPT_BEFORE = 36;
    KEPT_BONE_WORDS = 39;
    KEPT_CAPSULE_WORDS = 6;
    CLOTH_NONE = u32::MAX;
    MOST_BONES = BONES as u32;
    MOST_CAPSULES = 64;
    MOST_ROWS = 64;
    CLOTH_UNITS = 3;
    CLOTH_LONGEST_GAP = (LONGEST_GAP * 1e6) as u32;
}

impl Cloth {
    /// Whether this nonempty definition fits the kernel's capsule and ring limits and needs no CPU drape.
    pub fn on_gpu(&self) -> bool {
        self.laid.is_none() && self.fits()
    }

    fn fits(&self) -> bool {
        !self.bones.is_empty() && self.capsules.len() <= MOST_CAPSULES as usize && self.rows.len() <= MOST_ROWS as usize
    }

    /// Pack the definition according to [`LAYOUT`]. Empty or oversized sets yield an empty table.
    /// The table omits leg draping. Check [`Cloth::on_gpu`] before dispatch.
    pub fn table(&self) -> Vec<u32> {
        if !self.fits() {
            return Vec::new();
        }
        let order: Vec<usize> = (0..self.bones.len()).filter(|&k| self.bones[k].after.is_none()).flat_map(|root| self.chain(root)).collect();
        let place = |bone: usize| order.iter().position(|&k| k == bone).expect("every bone hangs in one chain") as u32;
        let bits = |x: f64| (x as f32).to_bits();
        let mut w = vec![0; CLOTH_HEADER as usize];
        for &k in &order {
            let (b, s) = (&self.bones[k], &self.springs[k]);
            let row = self.rows.iter().position(|r| r.contains(&(k as u32))).map_or(CLOTH_NONE, |r| r as u32);
            w.extend([b.slot as u32, row]);
            w.extend(b.joint.iter().chain(&b.tip).chain(&[b.length, b.omega, b.damp, b.cone.0, b.cone.1]).chain(&s.gains()).map(|&x| bits(x)));
            w.push(place(b.root));
        }
        w[CLOTH_CHAIN_AT as usize] = w.len() as u32;
        let roots: Vec<usize> = (0..order.len()).filter(|&at| self.bones[order[at]].after.is_none()).collect();
        for (n, &first) in roots.iter().enumerate() {
            w.extend([first as u32, (roots.get(n + 1).copied().unwrap_or(order.len()) - first) as u32]);
        }
        w[CLOTH_CAPSULE_AT as usize] = w.len() as u32;
        for c in &self.capsules {
            w.push(c.slot as u32);
            w.extend(c.from.iter().chain(&c.to).chain(&[c.radius]).map(|&x| bits(x)));
        }
        let rows = w.len();
        w[CLOTH_ROW_AT as usize] = rows as u32;
        w.resize(rows + self.rows.len() * RING_ROW_WORDS as usize, 0);
        for (r, row) in self.rows.iter().enumerate() {
            let at = rows + r * RING_ROW_WORDS as usize;
            (w[at + ROW_AT as usize], w[at + ROW_COUNT as usize]) = (w.len() as u32, row.len() as u32);
            w.extend(row.iter().map(|&k| place(k as usize)));
        }
        let head = [(CLOTH_BONES, order.len()), (CLOTH_CHAINS, roots.len()), (CLOTH_CAPSULES, self.capsules.len()), (CLOTH_ROWS, self.rows.len())];
        head.iter().for_each(|&(at, n)| w[at as usize] = n as u32);
        w[CLOTH_GAP as usize] = (self.limits.gap * 1e6) as u32;
        w[CLOTH_TICK as usize] = (TICK * 1e6 * f64::from(CLOTH_UNITS)).round() as u32;
        w[CLOTH_MOST as usize] = MOST;
        let [x, y, z] = self.gravity;
        let numbers = [(CLOTH_JUMP, self.limits.jump), (CLOTH_GRAVITY, x), (CLOTH_GRAVITY + 1, y), (CLOTH_GRAVITY + 2, z), (CLOTH_OWN, OWN)];
        numbers.iter().for_each(|&(at, v)| w[at as usize] = bits(v));
        w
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
    let list = |at: u32, count: u32, size: u32| t.get(at as usize..(at as usize).checked_add(count as usize * size as usize)?);
    let bones = h(CLOTH_BONES);
    if bones == 0 || bones > MOST_BONES || h(CLOTH_CHAINS) > bones || h(CLOTH_CAPSULES) > MOST_CAPSULES || h(CLOTH_ROWS) > MOST_ROWS {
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
    let follows = chains.chunks(CHAIN_WORDS as usize).try_fold(0u32, |next, c| (c[CHAIN_FIRST as usize] == next && c[CHAIN_COUNT as usize] != 0).then(|| next.checked_add(c[CHAIN_COUNT as usize]))?);
    let named = |r: &[u32]| r[ROW_COUNT as usize] != 0 && r[ROW_COUNT as usize] <= bones && list(r[ROW_AT as usize], r[ROW_COUNT as usize], 1).is_some_and(|of| of.iter().all(|&b| b < bones));
    follows == Some(bones)
        && all.chunks(CLOTH_BONE_WORDS as usize).zip(0u32..).all(|(b, at)| b[BONE_SLOT as usize] < slots && b[BONE_ROOT as usize] <= at && (b[BONE_ROW as usize] == CLOTH_NONE || b[BONE_ROW as usize] < h(CLOTH_ROWS)))
        && capsules.chunks(CAPSULE_WORDS as usize).all(|c| c[CAPSULE_SLOT as usize] < slots)
        && rows.chunks(RING_ROW_WORDS as usize).all(named)
}
