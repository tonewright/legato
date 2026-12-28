// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Driven layout shared with the shader. Include driven_step.hlsli and call driven_swing.
//! The soft callbacks index words from the start of this table.
use super::soft::{BONE_ADDS, BONE_BEAT, MOST_BONES, SOFT_BONE_WORDS, SOFT_BONES, SOFT_HEADER, SOFT_NONE};

mod validation;

layout! {
    /// Packed tag "LGD4", the first word of every driven table.
    DRIVEN_MAGIC = 1279738932;
    /// One lane per possible bone plus one per possible driver.
    DRIVEN_THREADS = 64;
    /// Four three-word vectors, a status and a timestamp per spring.
    DRIVEN_SPRING_STATE = 14;
    /// Words preceding the ordinary spring table.
    DRIVEN_HEADER = 5;
    /// Header word for the number of drivers.
    DRIVER_COUNT = 1;
    /// Header word for the start of driver records.
    DRIVER_AT = 2;
    /// Header word for the start of target records.
    TARGET_AT = 3;
    /// Header word for the index of the first bend. Directions come before it.
    BEND_START = 4;
    /// Joint bind position in a bend record. Outer points use the axis fields.
    BEND_JOINT = 9;
    /// Cosine of the unsigned onset angle.
    BEND_CUTOFF = 12;
    /// One direction or bend record.
    DRIVER_WORDS = 13;
    /// First slot followed by its three bind components.
    DRIVER_FIRST = 1;
    /// Optional second slot followed by its bind components.
    DRIVER_SECOND = 5;
    /// Lag time in seconds.
    DRIVER_LAG = 9;
    /// Lower chord speed threshold.
    GATE_LOW = 10;
    /// Upper chord speed threshold.
    GATE_HIGH = 11;
    /// Gate smoothing time in seconds.
    GATE_SECONDS = 12;
    /// Driver index and offsets of the two optional maps.
    TARGET_WORDS = 3;
    /// Limit and term flags before the map matrices.
    MAP_HEADER = 4;
    /// Pose matrix bit.
    POSE_TERM = 1;
    /// Lag matrix bit.
    LAG_TERM = 2;
    /// Timestamp, validity, speed, four three-word vectors and a gate per driver.
    DRIVER_STATE = 16;
    /// Per bone, two alternating outputs, one accepted input and one flags word.
    SAVED_WORDS = 37;
}

/// Most specific compatible update kernel. The general kernel accepts every driven table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kernel {
    /// Allow parent composition and arbitrary maps.
    General,
    /// No parent composition.
    Independent,
    /// Independent bones. Each target has identical translation and scale maps.
    /// Scale bases may differ.
    Matched,
    /// Independent bones with no springs.
    Springless,
}
impl Kernel {
    /// The macro to define before including driven_step.hlsli. None for the unmodified shader.
    pub fn define(self) -> Option<&'static str> {
        match self {
            Self::General => None,
            Self::Independent => Some("LEGATO_DRIVEN_INDEPENDENT"),
            Self::Matched => Some("LEGATO_DRIVEN_MATCHED"),
            Self::Springless => Some("LEGATO_DRIVEN_SPRINGLESS"),
        }
    }
}

/// An optional second macro for a batch in which every table is [`Prepared::bend_only`].
pub const BENDS_DEFINE: &str = "LEGATO_DRIVEN_BENDS";

/// A validated table for one driven workgroup.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Prepared {
    pub(crate) kernel: Kernel,
    pub(crate) words: Vec<u32>,
    pub(crate) state_words: u32,
}
impl Prepared {
    /// Select once when batching definitions. Mixed batches can always use [`Kernel::General`].
    pub fn kernel(&self) -> Kernel {
        self.kernel
    }

    /// All drivers measure bends. An update shader compiled with [`BENDS_DEFINE`]
    /// can use the scalar signal path. Omit the define for mixed batches.
    pub fn bend_only(&self) -> bool {
        self.words[BEND_START as usize] == 0
    }

    /// Upload once per definition.
    pub fn words(&self) -> &[u32] {
        &self.words
    }
    /// Zero this many words per instance before first use.
    pub fn state_words(&self) -> u32 {
        self.state_words
    }
    /// Every lane enters the kernel, including idle lanes.
    pub fn threads(&self) -> u32 {
        DRIVEN_THREADS
    }
}
/// Check a cached table, including offsets, numeric ranges and slot ownership.
/// Pass exactly the table slice returned by [`Prepared::words`].
pub fn holds(words: &[u32], slots: u32) -> bool {
    validation::holds(words, slots)
}
