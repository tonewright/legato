// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! HLSL source files with flat, relative includes. Bind storage in the consuming shader.
//! Each entry uses a separate compilation unit. See the GPU contract in the repository.

pub mod driven;
mod validation;

/// Shader source and include names. Compile each entry point separately.
pub const HEADERS: &[(&str, &str)] = &[
    ("drive_math.hlsli", include_str!("../shaders/drive_math.hlsli")),
    ("soft_table.hlsli", include_str!("../shaders/soft_table.hlsli")),
    ("soft_common.hlsli", include_str!("../shaders/soft_common.hlsli")),
    ("driven_history.hlsli", include_str!("../shaders/driven_history.hlsli")),
    ("driven_compose.hlsli", include_str!("../shaders/driven_compose.hlsli")),
    ("driven_table.hlsli", include_str!("../shaders/driven_table.hlsli")),
    ("driven_step.hlsli", include_str!("../shaders/driven_step.hlsli")),
    ("driven_signal.hlsli", include_str!("../shaders/driven_signal.hlsli")),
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
    /// The slot index exceeds the range of a 32-bit palette count.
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
    /// Spring dispatch using the soft shader.
    Soft,
    /// Chain dispatch using the cloth shader.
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
        /// Word offset for bone count.
        SOFT_BONES = 0;
        /// Word offset for reset gap in microseconds.
        SOFT_GAP = 1;
        /// Word offset for jump threshold in scene units.
        SOFT_JUMP = 2;
        /// Words in the spring header.
        SOFT_HEADER = 3;
        /// Word offset for animated palette index.
        BONE_SLOT = 0;
        /// Word offset for parent bone index or SOFT_NONE.
        BONE_AFTER = 1;
        /// Word offset for rest joint vector.
        BONE_JOINT = 2;
        /// Word offset for rest tip vector.
        BONE_TIP = 5;
        /// Word offset for exponential decay rate.
        BONE_DECAY = 8;
        /// Word offset for signed angular frequency, negative for Directional.
        BONE_BEAT = 9;
        /// Word offset for angle limit in radians.
        BONE_LIMIT = 10;
        /// Word offset for maximum fractional length change.
        BONE_STRETCH = 11;
        /// Word offset for additive destination or SOFT_NONE.
        BONE_ADDS = 12;
        /// Word offset for display influence.
        BONE_INFLUENCE = 13;
        /// Words per spring record.
        SOFT_BONE_WORDS = 14;
        /// Word offset for current displacement.
        KEPT_WAY = 0;
        /// Word offset for spring velocity.
        KEPT_SPEED = 3;
        /// Word offset for previous displacement.
        KEPT_BEFORE = 6;
        /// Word offset for animated tip position.
        KEPT_TIP = 9;
        /// Word offset for animated tip velocity.
        KEPT_GOES = 12;
        /// Word offset for sample status.
        KEPT_STOOD = 15;
        /// Word offset for wrapping timestamp in microseconds.
        KEPT_TIME = 16;
        /// State words per spring.
        KEPT_WORDS = 17;
        /// Sentinel for an absent parent or destination.
        SOFT_NONE = u32::MAX;
        /// Maximum bones per group.
        MOST_BONES = 32;
        /// Integration subdivisions per spring step.
        STEP_PARTS = 2;
    }
}

/// Cloth layout and validation shared with the shader.
pub mod cloth {
    pub use super::validation::cloth_holds as holds;

    layout! {
        /// Word offset for bone count.
        CLOTH_BONES = 0;
        /// Word offset for chain count.
        CLOTH_CHAINS = 1;
        /// Word offset for capsule count.
        CLOTH_CAPSULES = 2;
        /// Word offset for coupled row count.
        CLOTH_ROWS = 3;
        /// Word offset for start of chain records.
        CLOTH_CHAIN_AT = 4;
        /// Word offset for start of capsule records.
        CLOTH_CAPSULE_AT = 5;
        /// Word offset for start of ring row records.
        CLOTH_ROW_AT = 6;
        /// Word offset for reset gap in microseconds.
        CLOTH_GAP = 7;
        /// Word offset for jump threshold in scene units.
        CLOTH_JUMP = 8;
        /// Word offset for acceleration vector in scene units per second squared.
        CLOTH_GRAVITY = 9;
        /// Word offset for fixed step in cloth clock units.
        CLOTH_TICK = 12;
        /// Word offset for step budget per update.
        CLOTH_MOST = 13;
        /// Word offset for fraction of independent swing retained per tick.
        CLOTH_OWN = 14;
        /// Word offset for unit fallback direction.
        CLOTH_DOWN = 15;
        /// Words in the cloth header.
        CLOTH_HEADER = 18;
        /// Word offset for animated palette index.
        BONE_SLOT = 0;
        /// Word offset for coupled row index or CLOTH_NONE.
        BONE_ROW = 1;
        /// Word offset for rest joint vector.
        BONE_JOINT = 2;
        /// Word offset for rest endpoint vector.
        BONE_TIP = 5;
        /// Word offset for rest length in scene units.
        BONE_LENGTH = 8;
        /// Word offset for angular frequency in radians per second.
        BONE_OMEGA = 9;
        /// Word offset for damping ratio.
        BONE_DAMP = 10;
        /// Word offset for sine of the cone angle.
        BONE_WIDE = 11;
        /// Word offset for cosine of the cone angle.
        BONE_ALONG = 12;
        /// Word offset for first integration coefficient.
        BONE_SPRING = 13;
        /// Word offset for root of this chain.
        BONE_ROOT = 18;
        /// Word offset for display influence, minus one for an untouched prefix.
        BONE_INFLUENCE = 19;
        /// Words per cloth bone.
        CLOTH_BONE_WORDS = 20;
        /// Word offset for first bone in the chain.
        CHAIN_FIRST = 0;
        /// Word offset for bones in the chain.
        CHAIN_COUNT = 1;
        /// Words per chain.
        CHAIN_WORDS = 2;
        /// Word offset for animated palette index.
        CAPSULE_SLOT = 0;
        /// Word offset for first rest endpoint.
        CAPSULE_FROM = 1;
        /// Word offset for second rest endpoint.
        CAPSULE_TO = 4;
        /// Word offset for rest radius in scene units.
        CAPSULE_RADIUS = 7;
        /// Words per capsule.
        CAPSULE_WORDS = 8;
        /// Word offset for start of member indices.
        ROW_AT = 0;
        /// Word offset for number of members.
        ROW_COUNT = 1;
        /// Words per ring row descriptor.
        RING_ROW_WORDS = 2;
        /// Word offset for history initialization flag.
        KEPT_STOOD = 0;
        /// Word offset for wrapping timestamp in microseconds.
        KEPT_TIME = 1;
        /// Word offset for signed clock remainder in thirds of a microsecond.
        KEPT_OWED = 2;
        /// Word offset for translation origin vector.
        KEPT_ORIGIN = 3;
        /// Words in the state header.
        KEPT_HEADER = 6;
        /// Word offset for integrated tip.
        KEPT_TIP = 0;
        /// Word offset for tip velocity.
        KEPT_SPEED = 3;
        /// Word offset for shared ring velocity.
        KEPT_SHARE = 6;
        /// Word offset for integrated aim.
        KEPT_AIM = 9;
        /// Word offset for integrated target.
        KEPT_TARGET = 12;
        /// Word offset for turn matrix.
        KEPT_TURN = 15;
        /// Word offset for animated pivot.
        KEPT_JOINT = 24;
        /// Word offset for animated endpoint.
        KEPT_DRIVEN = 27;
        /// Word offset for gravity contribution.
        KEPT_PULL = 30;
        /// Word offset for current displayed endpoint.
        KEPT_SHOWN = 33;
        /// Word offset for previous displayed endpoint.
        KEPT_BEFORE = 36;
        /// State words per cloth bone.
        KEPT_BONE_WORDS = 39;
        /// State words per capsule.
        KEPT_CAPSULE_WORDS = 6;
        /// Sentinel for missing ring membership.
        CLOTH_NONE = u32::MAX;
        /// Maximum bones per group.
        MOST_BONES = 128;
        /// Maximum capsules per group.
        MOST_CAPSULES = 64;
        /// Maximum coupled rows per group.
        MOST_ROWS = 64;
        /// Clock units per microsecond.
        CLOTH_UNITS = 3;
        /// Maximum reset gap in microseconds.
        CLOTH_LONGEST_GAP = (crate::cloth::LONGEST_GAP * 1e6) as u32;
    }
}
