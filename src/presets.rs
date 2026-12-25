// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Starting points for spring tuning. The caller chooses the response and rig mapping.
use crate::soft::{Spring, SpringResponse};

/// Timing and travel limits independent of the selected response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Preset {
    /// Short, tightly limited motion.
    Firm,
    /// Wider, slower follow-through at fixed length.
    Soft,
    /// Longer rebound with some axial travel.
    Elastic,
    /// Slow oscillation at fixed length.
    Heavy,
}

impl Preset {
    /// Return editable parameters. Durations are in seconds and angles are in radians.
    pub fn spring(self, response: SpringResponse) -> Spring {
        let (swing, settle, degrees, stretch) = match self {
            Self::Firm => (0.20, 0.23, 8.0_f64, 0.0),
            Self::Soft => (0.26, 0.30, 22.0, 0.0),
            Self::Elastic => (0.22, 0.60, 18.0, 0.12),
            Self::Heavy => (0.42, 0.48, 14.0, 0.0),
        };
        Spring { response, swing, settle, limit: degrees.to_radians(), stretch }
    }
}
