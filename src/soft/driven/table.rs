// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Pack the driven header, spring table, driver records, target records and shared channels.
use super::{Axis, Channel, Driven};
use crate::gpu::{GpuError, driven::*, float_word, slot_word, soft::SOFT_NONE};

fn floats(words: &mut Vec<u32>, values: impl IntoIterator<Item = f64>) -> Result<(), GpuError> {
    for v in values {
        words.push(float_word(v)?);
    }
    Ok(())
}
fn channel(words: &mut Vec<u32>, c: &Channel) -> Result<(), GpuError> {
    floats(words, c.limit)?;
    words.push((u32::from(c.pose_len != 0) * POSE_TERM) | (u32::from(c.pose_len < c.terms.len()) * LAG_TERM));
    floats(words, c.terms.iter().flatten().flatten().copied())
}
impl Driven {
    /// Pack this definition with a validated spring prefix and sparse target maps.
    pub fn prepare_gpu(&self) -> Result<Prepared, GpuError> {
        let soft = self.soft.prepare_gpu()?;
        // Every driver has a target and every target its own bone, so drivers never outnumber lanes.
        let n = (self.directions.len() + self.bends.len()) as u32;
        let drivers = DRIVEN_HEADER + soft.words().len() as u32;
        let targets = drivers + n * DRIVER_WORDS;
        let mut words = vec![DRIVEN_MAGIC, n, drivers, targets, self.directions.len() as u32];
        words.extend_from_slice(soft.words());
        for d in &self.directions {
            words.push(slot_word(d.reference)?);
            let mut axis = |a: Axis| -> Result<(), GpuError> {
                words.push(slot_word(a.slot)?);
                floats(&mut words, a.bind)
            };
            axis(d.first)?;
            if let Some(a) = d.second {
                axis(a)?;
            } else {
                words.extend([SOFT_NONE, 0, 0, 0]);
            }
            words.push(float_word(d.lag_seconds.unwrap_or(0.))?);
            floats(&mut words, d.activation.map_or([0.; 3], |a| [a.low, a.high, a.seconds]))?;
        }
        for b in &self.bends {
            let [a, joint, c] = b.points;
            words.push(slot_word(joint.slot)?);
            for p in [a, c] {
                words.push(slot_word(p.slot)?);
                floats(&mut words, p.bind)?;
            }
            floats(&mut words, joint.bind)?;
            words.push(float_word(b.cutoff)?);
        }
        words.resize(words.len() + TARGET_WORDS as usize * self.bone_count(), SOFT_NONE);
        // A group has at most MOST_BONES targets. Reuse earlier channels
        // independently, including across intervening targets.
        let mut prior: Vec<(usize, bool, usize)> = Vec::with_capacity(self.bone_count());
        for (i, target) in self.plan.indices.iter().enumerate() {
            let Some(index) = *target else { continue };
            let b = &self.plan.bindings[index.binding];
            let at = targets as usize + i * TARGET_WORDS as usize;
            words[at] = b.driver as u32;
            let mapping = &self.plan.mappings[b.mapping];
            let lag = self.directions.get(b.driver).is_some_and(|d| d.lag_seconds.is_some());
            let compatible = |scale: bool| {
                prior.iter().rev().find_map(|&(id, enabled, start)| {
                    let m = &self.plan.mappings[id];
                    let equal = id == b.mapping
                        || if scale { m.scale == mapping.scale } else { m.translation == mapping.translation };
                    (enabled == lag && equal).then_some(start)
                })
            };
            if let Some(c) = &mapping.translation {
                if let Some(start) = compatible(false) {
                    words[at + 1] = words[start + 1];
                } else {
                    words[at + 1] = words.len() as u32;
                    channel(&mut words, c)?;
                }
            }
            if let Some((basis, c)) = &mapping.scale {
                if let Some(start) = compatible(true) {
                    words[at + 2] = words[start + 2];
                } else {
                    words[at + 2] = words.len() as u32;
                    floats(&mut words, basis.iter().flatten().copied())?;
                    channel(&mut words, c)?;
                }
            }
            prior.push((b.mapping, lag, at));
        }
        if !holds(&words, u32::MAX) {
            return Err(GpuError::Number);
        }
        // Classification belongs to the validated definition, never to the animated pose.
        let kernel = if self.soft.has_parents() {
            Kernel::General
        } else if !self.soft.has_springs() {
            Kernel::Springless
        } else if self.plan.mappings.iter().all(|m| m.same_map) {
            Kernel::Matched
        } else {
            Kernel::Independent
        };
        Ok(Prepared {
            kernel,
            words,
            state_words: n * DRIVER_STATE + self.bone_count() as u32 * (DRIVEN_SPRING_STATE + SAVED_WORDS),
        })
    }
}
