// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! HLSL source files with flat, relative includes. Bind storage in the consuming shader.
//! Each entry uses a separate compilation unit. See the GPU contract in the repository.

mod validation;

/// The include name and contents of every file needed by the two solver kernels.
pub const HEADERS: &[(&str, &str)] = &[
    ("drive_math.hlsli", include_str!("../shaders/drive_math.hlsli")),
    ("soft_table.hlsli", include_str!("../shaders/soft_table.hlsli")),
    ("soft_step.hlsli", include_str!("../shaders/soft_step.hlsli")),
    ("cloth_table.hlsli", include_str!("../shaders/cloth_table.hlsli")),
    ("cloth_step.hlsli", include_str!("../shaders/cloth_step.hlsli")),
];

/// Why a definition cannot be submitted to a compute kernel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GpuError {
    /// At least one bone is required.
    Empty,
    /// The kernel has fewer lanes than the set has bones.
    Bones,
    /// The capsule count exceeds shared memory capacity.
    Capsules,
    /// The ring row count exceeds shared memory capacity.
    Rows,
    /// The slot cannot be named by a 32-bit palette count.
    Slot(usize),
    /// A numeric parameter or segment loses validity in the packed representation.
    Number,
    /// The reset interval exceeds the GPU clock range.
    Gap,
    /// Articulated draping requires CPU evaluation.
    Drape,
}

pub(crate) fn float_word(value: f64) -> Result<u32, GpuError> {
    let packed = value as f32;
    if !packed.is_finite() || (packed == 0.0 && value != 0.0) {
        return Err(GpuError::Number);
    }
    Ok(packed.to_bits())
}

pub(crate) fn slot_word(slot: usize) -> Result<u32, GpuError> {
    u32::try_from(slot).ok().filter(|&word| word != u32::MAX).ok_or(GpuError::Slot(slot))
}

/// Compute entry point for one prepared definition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kernel {
    Soft,
    Cloth,
}

/// Packed input and per-instance storage requirements in 32-bit words.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Prepared {
    pub(crate) kernel: Kernel,
    pub(crate) words: Vec<u32>,
    pub(crate) state_words: u32,
}

impl Prepared {
    /// Which kernel interprets these words.
    pub fn kernel(&self) -> Kernel {
        self.kernel
    }
    /// Read-only packed definition, shared by all instances.
    pub fn words(&self) -> &[u32] {
        &self.words
    }
    /// Number of words to zero for each new instance.
    pub fn state_words(&self) -> u32 {
        self.state_words
    }
    /// Every lane enters the kernel, including lanes without a bone.
    pub fn threads(&self) -> u32 {
        match self.kernel {
            Kernel::Soft => soft::MOST_BONES,
            Kernel::Cloth => cloth::MOST_BONES,
        }
    }
}

/// Spring layout shared with the shader.
pub mod soft {
    pub use super::validation::soft_holds as holds;

    layout! {
        SOFT_BONES = 0;
        SOFT_GAP = 1;
        SOFT_JUMP = 2;
        SOFT_HEADER = 3;
        BONE_SLOT = 0;
        BONE_AFTER = 1;
        BONE_JOINT = 2;
        BONE_TIP = 5;
        BONE_DECAY = 8;
        BONE_BEAT = 9;
        BONE_LIMIT = 10;
        BONE_STRETCH = 11;
        BONE_ADDS = 12;
        SOFT_BONE_WORDS = 13;
        KEPT_WAY = 0;
        KEPT_SPEED = 3;
        KEPT_BEFORE = 6;
        KEPT_TIP = 9;
        KEPT_GOES = 12;
        KEPT_STOOD = 15;
        KEPT_TIME = 16;
        KEPT_WORDS = 17;
        SOFT_NONE = u32::MAX;
        MOST_BONES = 32;
        STEP_PARTS = 2;
    }
}

/// Cloth layout and validation shared with the shader.
pub mod cloth {
    pub use super::validation::cloth_holds as holds;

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
        CLOTH_DOWN = 15;
        CLOTH_HEADER = 18;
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
        MOST_BONES = 128;
        MOST_CAPSULES = 64;
        MOST_ROWS = 64;
        CLOTH_UNITS = 3;
        CLOTH_LONGEST_GAP = (crate::cloth::LONGEST_GAP * 1e6) as u32;
    }
}
