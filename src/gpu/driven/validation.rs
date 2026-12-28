// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Validate cached words without relying on the serializer or a live definition.
use super::*;
use crate::soft::driven::{BASIS_TOLERANCE, MAP_HEADROOM, orthogonal};

const MATRIX_WORDS: usize = 3 * 3;

fn number(w: u32) -> f32 {
    f32::from_bits(w)
}
fn valid_axis(a: &[u32]) -> bool {
    let n = a.iter().map(|&x| number(x).powi(2)).sum::<f32>();
    (n - 1.).abs() <= BASIS_TOLERANCE as f32
}

struct Table<'a> {
    bones: &'a [u32],
    drivers: &'a [u32],
    targets: &'a [u32],
    directions: usize,
    maps: usize,
}

impl<'a> Table<'a> {
    fn parse(w: &'a [u32], slots: u32) -> Option<Self> {
        let [DRIVEN_MAGIC, n, drivers, targets, directions, soft @ ..] = w else { return None };
        if !crate::gpu::soft::holds(soft, slots) {
            return None;
        }
        let count = soft[SOFT_BONES as usize];
        if *n == 0
            || *n > count
            || directions > n
            || *drivers != DRIVEN_HEADER + SOFT_HEADER + count * SOFT_BONE_WORDS
            || *targets != *drivers + *n * DRIVER_WORDS
        {
            return None;
        }
        let maps = (*targets + count * TARGET_WORDS) as usize;
        Some(Self {
            bones: w.get((DRIVEN_HEADER + SOFT_HEADER) as usize..*drivers as usize)?,
            drivers: w.get(*drivers as usize..*targets as usize)?,
            targets: w.get(*targets as usize..maps)?,
            directions: *directions as usize,
            maps,
        })
    }

    fn valid_drivers(&self, slots: u32) -> bool {
        let slot_ok =
            |s| s < slots && self.bones.chunks_exact(SOFT_BONE_WORDS as usize).all(|b| b[BONE_ADDS as usize] != s);
        self.drivers
            .chunks_exact(DRIVER_WORDS as usize)
            .enumerate()
            .all(|(i, d)| if i < self.directions { valid_direction(d, slot_ok) } else { valid_bend(d, slot_ok) })
    }

    fn valid_targets(&self, w: &[u32]) -> bool {
        let mut used = 0u32;
        let mut at = self.maps;
        // An alias must match a previously validated channel boundary, kind and driver shape.
        let mut seen = [[None; MOST_BONES as usize]; 2];
        let count = self.drivers.len() / DRIVER_WORDS as usize;
        for (i, t) in self.targets.chunks_exact(TARGET_WORDS as usize).enumerate() {
            if t == [SOFT_NONE; 3] {
                continue;
            }
            let driver = t[0] as usize;
            if driver >= count {
                return false;
            }
            used |= 1 << driver;
            let d = &self.drivers[driver * DRIVER_WORDS as usize..];
            let direction = driver < self.directions;
            let beat = self.bones[i * SOFT_BONE_WORDS as usize + BONE_BEAT as usize];
            if t[1] == SOFT_NONE
                && t[2] == SOFT_NONE
                && (!direction || number(d[GATE_SECONDS as usize]) == 0. || number(beat) == 0.)
            {
                return false;
            }
            let two = direction && d[DRIVER_SECOND as usize] != SOFT_NONE;
            let lag = direction && number(d[DRIVER_LAG as usize]) > 0.;
            for (index, &offset) in t[1..].iter().enumerate() {
                if offset == SOFT_NONE {
                    continue;
                }
                let signature = Some((offset, two, lag));
                if (offset as usize) < at && seen[index][..i].contains(&signature) {
                    continue;
                }
                if offset as usize != at {
                    return false;
                }
                let Some(end) = channel_end(w, at, index == 1, two, lag) else { return false };
                seen[index][i] = signature;
                at = end;
            }
        }
        at == w.len() && used.count_ones() as usize == count
    }
}

fn valid_bend(d: &[u32], slot_ok: impl Fn(u32) -> bool) -> bool {
    let first = DRIVER_FIRST as usize;
    let second = DRIVER_SECOND as usize;
    [0, first, second].into_iter().all(|k| slot_ok(d[k]))
        && [first + 1, second + 1, BEND_JOINT as usize]
            .into_iter()
            .all(|start| d[start..start + 3].iter().all(|&x| number(x).is_finite()))
        && (-1.0..=1.0).contains(&number(d[BEND_CUTOFF as usize]))
}

fn valid_direction(d: &[u32], slot_ok: impl Fn(u32) -> bool) -> bool {
    let first = DRIVER_FIRST as usize;
    let second = DRIVER_SECOND as usize;
    let second_bind = &d[second + 1..DRIVER_LAG as usize];
    let valid_second =
        if d[second] == SOFT_NONE { second_bind == [0; 3] } else { slot_ok(d[second]) && valid_axis(second_bind) };
    let [lag, lo, hi, tau] = [DRIVER_LAG, GATE_LOW, GATE_HIGH, GATE_SECONDS].map(|i| number(d[i as usize]));
    slot_ok(d[0])
        && slot_ok(d[first])
        && valid_axis(&d[first + 1..second])
        && valid_second
        && [lag, lo, hi, tau].into_iter().all(f32::is_finite)
        && lag >= 0.
        && (lo == 0. && hi == 0. && tau == 0. || lo >= 0. && hi > lo && tau > 0.)
}

fn channel_end(w: &[u32], mut at: usize, scale: bool, two: bool, lag: bool) -> Option<usize> {
    if scale {
        let rows = w.get(at..at + MATRIX_WORDS)?;
        let basis = std::array::from_fn(|r| std::array::from_fn(|c| f64::from(number(rows[3 * r + c]))));
        if !orthogonal(&basis) {
            return None;
        }
        at += MATRIX_WORDS;
    }
    let header = w.get(at..at + MAP_HEADER as usize)?;
    if !header[..3].iter().all(|&v| number(v).is_finite() && number(v) >= 0. && (!scale || number(v) < 1.)) {
        return None;
    }
    let flags = header[3];
    if flags == 0 || flags & !(POSE_TERM | LAG_TERM) != 0 || flags & LAG_TERM != 0 && !lag {
        return None;
    }
    at += MAP_HEADER as usize;
    let end = at + MATRIX_WORDS * flags.count_ones() as usize * if two { 2 } else { 1 };
    w.get(at..end)?.iter().all(|&v| number(v).abs() <= f32::MAX / MAP_HEADROOM as f32).then_some(end)
}

pub(super) fn holds(w: &[u32], slots: u32) -> bool {
    Table::parse(w, slots).is_some_and(|t| t.valid_drivers(slots) && t.valid_targets(w))
}
