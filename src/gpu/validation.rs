// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Validate the representation consumed by a kernel, including externally cached tables.
//! Fixed workgroup limits bound all loops and offset arithmetic before indexing.

use std::f32::consts::FRAC_PI_2;

fn finite(words: &[u32]) -> bool {
    words.iter().all(|&word| f32::from_bits(word).is_finite())
}

fn positive(word: u32) -> bool {
    let n = f32::from_bits(word);
    n > 0.0 && n.is_finite()
}

fn segment(words: &[u32], joint: u32, tip: u32) -> bool {
    let squared: f32 = (0..3)
        .map(|i| {
            let delta = f32::from_bits(words[(tip + i) as usize]) - f32::from_bits(words[(joint + i) as usize]);
            delta * delta
        })
        .sum();
    squared.is_finite() && squared > 1e-12
}

fn normalized(squared: f32) -> bool {
    (squared - 1.0).abs() <= 8.0 * f32::EPSILON
}

/// Validate a spring table at the start of a word slice for a palette of `slots` rows.
/// Trailing storage is allowed. The check covers ownership, hierarchy and packed parameters.
pub fn soft_holds(words: &[u32], slots: u32) -> bool {
    use super::soft::*;
    if words.len() < SOFT_HEADER as usize {
        return false;
    }
    let count = words[SOFT_BONES as usize];
    if !(1..=MOST_BONES).contains(&count) || words[SOFT_GAP as usize] == 0 || !positive(words[SOFT_JUMP as usize]) {
        return false;
    }
    let end = (SOFT_HEADER + count * SOFT_BONE_WORDS) as usize;
    let Some(bones) = words.get(SOFT_HEADER as usize..end) else { return false };
    let records = || bones.chunks_exact(SOFT_BONE_WORDS as usize);
    let output = |b: &[u32]| match b[BONE_ADDS as usize] {
        SOFT_NONE => b[BONE_SLOT as usize],
        slot => slot,
    };
    for (i, b) in records().enumerate() {
        let parent = b[BONE_AFTER as usize];
        if !(0.0..=1.0).contains(&f32::from_bits(b[BONE_INFLUENCE as usize]))
            || b[BONE_SLOT as usize] >= slots
            || output(b) >= slots
            || (parent != SOFT_NONE && parent as usize >= i)
            || records().take(i).any(|p| output(p) == output(b))
            || records().any(|p| p[BONE_ADDS as usize] != SOFT_NONE && p[BONE_SLOT as usize] == output(b))
            || !finite(&b[BONE_JOINT as usize..BONE_ADDS as usize])
            || !segment(b, BONE_JOINT, BONE_TIP)
        {
            return false;
        }
        let decay = f32::from_bits(b[BONE_DECAY as usize]);
        let beat = f32::from_bits(b[BONE_BEAT as usize]);
        let angle = f32::from_bits(b[BONE_LIMIT as usize]);
        let stretch = f32::from_bits(b[BONE_STRETCH as usize]);
        if beat == 0.0 {
            if decay != 0.0 || angle != 0.0 || stretch != 0.0 {
                return false;
            }
        } else if decay <= 0.0
            || !(decay * decay + beat * beat).is_finite()
            || angle <= 0.0
            || angle > FRAC_PI_2
            || !(0.0..1.0).contains(&stretch)
        {
            return false;
        }
    }
    true
}

/// Validate a cloth table at the start of a word slice for a palette of `slots` rows.
/// Checks the timing, geometry, chain partition and both directions of ring membership.
/// Trailing storage is allowed.
pub fn cloth_holds(words: &[u32], slots: u32) -> bool {
    use super::cloth::*;
    use crate::cloth::{MOST, OWN, TICK_UNITS};
    if words.len() < CLOTH_HEADER as usize {
        return false;
    }
    let h = |at: u32| words[at as usize];
    let (n, chains, capsules, rows) = (h(CLOTH_BONES), h(CLOTH_CHAINS), h(CLOTH_CAPSULES), h(CLOTH_ROWS));
    if !(1..=MOST_BONES).contains(&n)
        || !(1..=n).contains(&chains)
        || capsules > MOST_CAPSULES
        || rows > MOST_ROWS
        || !(1..=CLOTH_LONGEST_GAP).contains(&h(CLOTH_GAP))
        || !positive(h(CLOTH_JUMP))
        || h(CLOTH_MOST) != MOST
        || h(CLOTH_TICK) != TICK_UNITS
        || h(CLOTH_OWN) != (OWN as f32).to_bits()
        || !finite(&words[CLOTH_GRAVITY as usize..CLOTH_TICK as usize])
        || !normalized((0..3).map(|i| f32::from_bits(h(CLOTH_DOWN + i)).powi(2)).sum())
    {
        return false;
    }
    let chain_at = CLOTH_HEADER + n * CLOTH_BONE_WORDS;
    let capsule_at = chain_at + chains * CHAIN_WORDS;
    let row_at = capsule_at + capsules * CAPSULE_WORDS;
    let mut members = row_at + rows * RING_ROW_WORDS;
    if h(CLOTH_CHAIN_AT) != chain_at
        || h(CLOTH_CAPSULE_AT) != capsule_at
        || h(CLOTH_ROW_AT) != row_at
        || words.len() < members as usize
    {
        return false;
    }

    let bone = |i: u32| {
        let start = (CLOTH_HEADER + i * CLOTH_BONE_WORDS) as usize;
        &words[start..start + CLOTH_BONE_WORDS as usize]
    };
    let mut next = 0;
    for chain in 0..chains {
        let at = chain_at + chain * CHAIN_WORDS;
        let (first, count) = (h(at + CHAIN_FIRST), h(at + CHAIN_COUNT));
        if first != next || count == 0 || count > n - next {
            return false;
        }
        next += count;
        for i in first..next {
            let b = bone(i);
            let weight = f32::from_bits(b[BONE_INFLUENCE as usize]);
            let passive = i == first || f32::from_bits(bone(i - 1)[BONE_INFLUENCE as usize]) == -1.0;
            if weight == -1.0 {
                if !passive {
                    return false;
                }
            } else if !(0.0..=1.0).contains(&weight) || (weight == 0.0 && passive) {
                return false;
            }
            let slot = b[BONE_SLOT as usize];
            if slot >= slots
                || (0..i).any(|j| bone(j)[BONE_SLOT as usize] == slot)
                || b[BONE_ROOT as usize] != first
                || !finite(&b[BONE_JOINT as usize..BONE_ROOT as usize])
                || !segment(b, BONE_JOINT, BONE_TIP)
                || !positive(b[BONE_LENGTH as usize])
            {
                return false;
            }
            if i > first
                && (0..3).any(|axis| b[(BONE_JOINT + axis) as usize] != bone(i - 1)[(BONE_TIP + axis) as usize])
            {
                return false;
            }
            let omega = f32::from_bits(b[BONE_OMEGA as usize]);
            let damp = f32::from_bits(b[BONE_DAMP as usize]);
            let wide = f32::from_bits(b[BONE_WIDE as usize]);
            let along = f32::from_bits(b[BONE_ALONG as usize]);
            if omega < 0.0
                || damp < 0.0
                || !(omega * omega).is_finite()
                || !(omega * damp).powi(2).is_finite()
                || wide < 0.0
                || !normalized(wide * wide + along * along)
            {
                return false;
            }
        }
    }
    if next != n {
        return false;
    }
    for i in 0..capsules {
        let at = capsule_at + i * CAPSULE_WORDS;
        let slot = h(at + CAPSULE_SLOT);
        if slot >= slots
            || (0..n).any(|j| bone(j)[BONE_SLOT as usize] == slot)
            || !finite(&words[(at + CAPSULE_FROM) as usize..(at + CAPSULE_RADIUS) as usize])
            || !positive(h(at + CAPSULE_RADIUS))
        {
            return false;
        }
    }
    let mut membership = [CLOTH_NONE; MOST_BONES as usize];
    for row in 0..rows {
        let at = row_at + row * RING_ROW_WORDS;
        let count = h(at + ROW_COUNT);
        if h(at + ROW_AT) != members || !(2..=n).contains(&count) || (members + count) as usize > words.len() {
            return false;
        }
        for word in members..members + count {
            let i = h(word);
            if i >= n || membership[i as usize] != CLOTH_NONE {
                return false;
            }
            membership[i as usize] = row;
        }
        members += count;
    }
    (0..n).all(|i| bone(i)[BONE_ROW as usize] == membership[i as usize])
}
