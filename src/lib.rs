// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Secondary motion for animated skeletons.
//!
//! Use [`soft::Soft`] for springs, [`soft::driven::Driven`] for pose-driven corrections
//! or [`cloth::Cloth`] for linked chains.
//! Build the definition once and create one state per instance.
//!
//! Each frame, call `step` with a [`Pose`] and a [`Timestamp`]. Then call `evaluate`
//! on a fresh copy of the matching animated pose. Select [`Frame::Current`] or [`Frame::Previous`].
#![forbid(unsafe_code)]

macro_rules! layout {
    ($(#[doc = $doc:literal] $name:ident = $value:expr;)*) => {
        $(#[doc = $doc] pub const $name: u32 = $value;)*
        /// Layout constants in HLSL declaration order.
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

#[cfg(doctest)]
#[doc = include_str!("../docs/DRIVEN.md")]
mod driven_examples {}

pub use slot::{Pose, Slot};
pub use time::Timestamp;

fn valid_influence(weights: &[f32], bones: usize) -> bool {
    weights.len() == bones && weights.iter().all(|w| (0.0..=1.0).contains(w))
}

fn palette_size(slots: impl Iterator<Item = usize>) -> Option<usize> {
    slots.max().map_or(Some(0), |last| last.checked_add(1))
}

/// Reset thresholds in seconds and scene units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limits {
    /// Reset after a longer interval in seconds. Minimum 1 microsecond.
    pub gap: f64,
    /// Positive reset distance in scene units.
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
    /// Use the latest accepted sample with the current animated pose.
    Current,
    /// Pair the preceding sample with the preceding animated pose.
    Previous,
}

/// Outcome of an accepted simulation call.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// The first sample established a baseline.
    New,
    /// Integrated the elapsed interval.
    Advanced,
    /// A repeated sample supplied previously absent bones or drivers without advancing time.
    Filled,
    /// The time gap exceeded the configured limit and reset history.
    Gap,
    /// A displacement exceeded the jump limit and reset history.
    Jump,
    /// An older or repeated sample left history untouched.
    Unchanged,
}

/// An input error detected before modifying history or output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameError {
    /// State belongs to a different definition.
    WrongDefinition,
    /// Index of a required palette row outside the supplied slice.
    MissingSlot(usize),
    /// Compact input has fewer rows than the definition has bones.
    MissingRows,
    /// Cloth received travel or a slot mask, or springs received a collider mask.
    UnsupportedPose,
    /// Extra spring displacement contains a nonfinite component.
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

impl_error!(
    soft::driven::ConfigError,
    FrameError,
    soft::ConfigError,
    cloth::ConfigError,
    collision::DrapeError,
    gpu::GpuError
);
