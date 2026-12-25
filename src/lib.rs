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
pub mod collision;
pub mod diagnostics;
pub mod fit;
pub mod gpu;
pub mod presets;
mod slot;
pub mod soft;
mod time;

/// Transform types and common vector operations for pose adapters and measurements.
pub mod math {
    pub use legato_math::{Affine, IDENTITY3, Mat3, Quat, Vec3, add, dot, norm, scale, sub, unit};
}

// Exercise the integration guide in the normal doctest suite.
#[cfg(doctest)]
#[doc = include_str!("../API.md")]
mod api_examples {}

pub use slot::{Pose, Slot};
pub use time::Timestamp;

fn palette_size(slots: impl Iterator<Item = usize>) -> Option<usize> {
    slots.max().map_or(Some(0), |last| last.checked_add(1))
}

/// Reset thresholds in seconds and scene units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limits {
    pub gap: f64,
    pub jump: f64,
}

impl Limits {
    fn valid(self) -> bool {
        self.gap.is_finite() && self.gap >= 1e-6 && self.jump.is_finite() && self.jump > 0.0
    }
}

/// A history sample to apply to matching animated transforms.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Frame {
    Current,
    Previous,
}

/// Outcome of an accepted simulation call.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    New,
    Advanced,
    /// A repeated spring sample supplied previously absent rows without advancing time.
    Filled,
    Gap,
    Jump,
    Unchanged,
}

/// An input error detected before modifying history or output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameError {
    WrongDefinition,
    MissingSlot(usize),
    MissingRows,
    UnsupportedPose,
    InvalidTravel,
}

#[derive(Clone, Debug, Default)]
struct Identity(std::sync::Arc<()>);

impl Identity {
    fn check(&self, other: &Self) -> Result<(), FrameError> {
        if std::sync::Arc::ptr_eq(&self.0, &other.0) { Ok(()) } else { Err(FrameError::WrongDefinition) }
    }
}

macro_rules! impl_error {
    ($($err:ty),+) => {$(
        impl std::fmt::Display for $err {
            fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                write!(f, "{}: {self:?}", stringify!($err))
            }
        }
        impl std::error::Error for $err {}
    )+};
}

impl_error!(FrameError, soft::ConfigError, cloth::ConfigError, collision::DrapeError, gpu::GpuError);
