// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Opt-in tools for checking joint selection and measuring a replay.
use crate::Timestamp;
use crate::soft::{Bone, Spring, SpringResponse};
use legato_math::{Vec3, norm, sub};

/// A deliberately visible fixed-length response for checking a rig.
pub fn exaggerated() -> Spring {
    Spring {
        response: SpringResponse::Directional,
        swing: 0.50,
        settle: 1.20,
        limit: 30_f64.to_radians(),
        stretch: 0.0,
    }
}

/// Keep only the selected spring active in a copy of the input bones. Parent links
/// still carry descendants. An invalid bone index returns false and leaves the slice intact.
pub fn isolate(bones: &mut [Bone], index: usize) -> bool {
    if index >= bones.len() {
        return false;
    }
    for (i, bone) in bones.iter_mut().enumerate() {
        bone.spring = (i == index).then(exaggerated);
    }
    true
}

/// Displacement of one point over a single replay, measured in scene units.
#[derive(Clone, Debug)]
pub struct Probe {
    threshold: f64,
    samples: u64,
    last: Option<Timestamp>,
    peak: Option<(Timestamp, f64)>,
    last_above: Option<Timestamp>,
}

impl Probe {
    /// Start a measurement with a finite, nonnegative displacement threshold.
    pub fn new(threshold: f64) -> Option<Self> {
        (threshold.is_finite() && threshold >= 0.0).then_some(Self {
            threshold,
            samples: 0,
            last: None,
            peak: None,
            last_above: None,
        })
    }

    /// Compare the same point in two poses. Reject nonfinite distances and
    /// timestamps that fail to advance, leaving all measurements unchanged.
    pub fn observe(&mut self, time: Timestamp, animated: Vec3, simulated: Vec3) -> bool {
        let distance = norm(sub(simulated, animated));
        if !distance.is_finite() || self.last.is_some_and(|last| time <= last) {
            return false;
        }
        self.samples = self.samples.saturating_add(1);
        self.last = Some(time);
        if self.peak.is_none_or(|(_, peak)| distance > peak) {
            self.peak = Some((time, distance));
        }
        if distance > self.threshold {
            self.last_above = Some(time);
        }
        true
    }

    /// Number of accepted observations.
    pub fn samples(&self) -> u64 {
        self.samples
    }

    /// Earliest timestamp of the largest displacement and its distance.
    pub fn peak(&self) -> Option<(Timestamp, f64)> {
        self.peak
    }

    /// Most recent sample strictly over the selected threshold.
    pub fn last_above(&self) -> Option<Timestamp> {
        self.last_above
    }
}
