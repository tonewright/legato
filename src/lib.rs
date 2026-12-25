// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Secondary motion over caller-provided transforms. Build a [soft::Soft] or [cloth::Cloth]
//! once, then keep one state per instance. The caller supplies a clock and owns the output.
#![forbid(unsafe_code)]

macro_rules! layout {
    ($($name:ident = $value:expr;)*) => {
        $(#[allow(missing_docs)] pub const $name: u32 = $value;)*
        /// Every constant of the layout by name, as the HLSL that reads it states them.
        pub const LAYOUT: &[(&str, u32)] = &[$((stringify!($name), $name)),*];
    };
}

pub mod cloth;
pub mod shaders;
pub mod slot;
pub mod soft;
mod time;
pub use time::Timestamp;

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
    /// Articulated draping requires CPU evaluation.
    Drape,
}
pub use legato_math as linear;
